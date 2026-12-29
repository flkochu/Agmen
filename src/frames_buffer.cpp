#include "frames_buffer.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <limits>

#include "frames_text.hpp"

namespace agmen::frames {

namespace {

constexpr std::size_t kMaxSamples = 20'000;           // tope por marco: 10 s a 2 kHz
constexpr std::int64_t kGapNs = 1 * kSec;             // entre dos muestras más separadas que esto no se interpola
constexpr std::int64_t kSilenceNs = 1 * kSec;         // el dueño de un topic lo pierde si calla más de 3 periodos: al menos esto…
constexpr std::int64_t kSilenceMaxNs = 3 * kSec;      // …y a lo más esto
constexpr std::int64_t kDoubtNs = 100'000'000;        // callado menos que esto, otro con una hora de antes no hace dudar
constexpr std::int64_t kSettleNs = 5 * kSec;          // tramos: cuánto tardan todos en volver a empezar
constexpr std::size_t kRateSamples = 50;              // con cuántas de las últimas se calcula a qué ritmo llega
constexpr std::int64_t kStoppedNs = 1 * kSec;         // sin llegar más que esto (y que 5 periodos): se detuvo
constexpr double kSlowHz = 5.0;                       // a este ritmo o menos, el texto sugiere hold_ms
constexpr std::size_t kErrorsMax = 256;               // caminos que no existen: de cuántos se recuerda por qué

constexpr std::string_view kNoTree = "NO_TREE", kUnknownFrame = "UNKNOWN_FRAME", kNoPath = "NO_PATH", kNoData = "NO_DATA",
                           kOtherClock = "OTHER_CLOCK", kTooOld = "TOO_OLD", kNotYet = "NOT_YET";

constexpr int kRealClock = 0;
constexpr std::int64_t kClockBadNs = 10'000'000;     // como en relojes.py: el reloj de otra computadora va mal al pasar de 10 ms…
constexpr std::int64_t kClockGoodNs = 8'000'000;     // …y bien otra vez por debajo de 8
constexpr std::int64_t kClockMemoryNs = 60 * kSec;    // cuánto vale la última medida que alcanzó para saber, si las que siguen no
constexpr std::int64_t kClockNoticeNs = 30 * kSec;    // de los relojes de una computadora, a lo más un aviso cada tanto
constexpr std::int64_t kSureNs = 500'000'000;        // con cuánto margen se compara cuándo se midió con cuándo llegó una muestra
constexpr std::string_view kCounted = " Los que sigan se cuentan sin repetirlo (frames.topics())";
constexpr std::string_view kWait = ". Usa @frames.on, que espera lo justo";
constexpr std::string_view kWaitNew = ". Pregunta otra vez en un momento, o usa @frames.on, que espera";
constexpr std::string_view kWaitSlow = ". Usa @frames.on, que espera; o si cambia despacio, ponle hold_ms en su [[frame]]";

using text::seconds;

std::int64_t magnitude(std::int64_t t) { return t < 0 ? -t : t; }

/// Una duración sin signo, como relojes.fmt_ms: "2.1 ms", "3.40 s", "2.5 h".
std::string duration(std::int64_t ns) {
    const double size = static_cast<double>(magnitude(ns));
    if (size < 1e9) return text::fixed(size / 1e6, 1) + " ms";
    if (size < 3600e9) return text::fixed(size / 1e9, 2) + " s";
    return text::fixed(size / 3.6e12, 1) + " h";
}

/// Con cuántos decimales escribir dos instantes que se distinguen en `gap` ns, para que se vean distintos.
int digits(std::int64_t gap) { return gap >= 1'000'000 ? 3 : gap >= 1000 ? 6 : 9; }

std::string str(std::string_view s) { return std::string(s); }

/// El motivo de un FrameError del árbol, como texto fijo.
std::string_view fixed_reason(const std::string& reason) {
    return reason == kUnknownFrame ? kUnknownFrame : reason == kNoData ? kNoData : kNoPath;
}

Rigid pose_from(const double* v) { return {{v[0], v[1], v[2]}, {v[3], v[4], v[5], v[6]}}; }

std::string quiet_text(const std::string& topic, std::int64_t quiet) {
    return "quien publica " + topic + " lleva " + seconds(quiet, 1) + " callado y ya lo publica otro nodo";
}

}  // namespace

FrameResult failed(std::string_view reason, std::string what, bool waits) {
    FrameResult r;
    r.reason = reason;
    r.text = std::move(what);
    Access::waits(r, waits);
    return r;
}

std::string needs(std::size_t count) {
    return count == 0 ? "Odometry, Pose o Transform" : "JointState[" + std::to_string(count) + "]";
}

std::string_view clock_name(int clock) {
    return clock == 0 ? "real" : clock == 1 ? "de simulación" : clock == 2 ? "de reproducción" : "?";
}

std::string without_wait(std::string text) {
    for (const std::string_view hint : {kWait, kWaitNew, kWaitSlow}) {
        if (text.ends_with(hint)) text.resize(text.size() - hint.size());
    }
    return text;
}

// --- Un topic, un dueño -----------------------------------------------------------------------------------------

void Owner::hear(std::int64_t now, std::int64_t real) {
    heard_[next_] = {now, real};
    next_ = (next_ + 1) % kHeard;
    count_ = std::min(count_ + 1, kHeard);
}

std::int64_t Owner::period(std::size_t which) const {
    if (count_ < 2) return 0;
    std::array<std::int64_t, kHeard - 1> gaps{};
    const std::size_t first = next_ + kHeard - count_, n = count_ - 1;
    // Ordenados al entrar. (Con std::sort, GCC 15 no ve que n no pasa de 8 y avisa de un acceso fuera, -Warray-bounds.)
    for (std::size_t i = 0; i < std::min(n, gaps.size()); ++i) {
        const std::int64_t gap = heard_[(first + i + 1) % kHeard][which] - heard_[(first + i) % kHeard][which];
        std::size_t at = i;
        for (; at > 0 && gaps[at - 1] > gap; --at) gaps[at] = gaps[at - 1];
        gaps[at] = gap;
    }
    return gaps[n / 2];
}

std::int64_t Owner::silence(std::size_t which) const {
    if (count_ < 2) return kSilenceMaxNs;
    const std::int64_t p = std::clamp<std::int64_t>(period(which), 0, kSilenceMaxNs);   // (así 3 periodos caben)
    return std::clamp(3 * p, kSilenceNs, kSilenceMaxNs);
}

/// Más que esto sin él (tiempo real) ya no es lo de siempre: 1.5 periodos, y al menos kDoubtNs.
std::int64_t Owner::patience() const {
    const std::int64_t p = std::min(period(1), kSec * kSec);
    return std::max(kDoubtNs, p + p / 2);
}

std::int64_t Owner::silent(std::int64_t real) const {
    return count_ == 0 ? 0 : real - heard_[(next_ + kHeard - 1) % kHeard][1];
}

bool Owner::speaks(std::uint64_t who, std::int64_t now, std::int64_t real, bool frozen, std::int64_t limit) const {
    if (!source || who == *source) return false;
    const auto& [heard, seen] = heard_[(next_ + kHeard - 1) % kHeard];
    // Un salto hacia atrás también es un silencio.
    return std::abs(real - seen) <= (limit != 0 ? limit : silence(1)) ||
           (!frozen && std::abs(now - heard) <= (limit != 0 ? limit : silence(0)));
}

Owner::Take Owner::takes(std::uint64_t who, std::int64_t now, std::int64_t real, bool back, std::int64_t limit, bool gone) {
    if (back && who != source) {
        if (later != 0) talked += std::min(real - later, patience());   // una pausa suma a lo más patience
        later = real;
    }
    const bool frozen = talked > 0 && talked > 2 * patience();
    if (!gone && speaks(who, now, real, frozen, limit)) {
        rival = true;
        const auto& [heard, seen] = heard_[(next_ + kHeard - 1) % kHeard];
        const std::int64_t gap = std::abs(now - heard), really = std::abs(real - seen);
        if (really > silence(1) / 2 && (back || gap > silence(0) / 2)) quiet = really;   // a la mitad ya no es normal
        doubt = doubt || (back && really > patience());
        return Take::Other;
    }
    const bool changed = source && who != *source;
    if (changed || (count_ > 0 && now < heard_[(next_ + kHeard - 1) % kHeard][0])) count_ = 0;
    source = who;
    quiet = later = talked = 0;
    doubt = false;
    hear(now, real);
    if (!changed) return Take::Mine;
    rival = false;
    return Take::Changed;
}

bool Owner::heir(std::uint64_t who, std::size_t row, std::int64_t t, std::int64_t now,
                 const std::map<std::uint64_t, End>& ends, std::int64_t limit, bool sure) const {
    if (const auto it = ends.find(*source); it != ends.end() && it->second.row > row) return false;
    const End& last = ends.at(who);
    return sure || std::max(last.t - t, last.seen - now) > std::max(limit != 0 ? limit : silence(1), 2 * patience());
}

// --- El historial -----------------------------------------------------------------------------------------------

std::unique_ptr<History::Block> History::block() const {
    std::unique_ptr<Block> b(new Block);   // sin ponerlo en ceros: solo se lee lo que se escribió
    b->values.reset(new double[kBlock * width_]);
    return b;
}

void History::clear() {
    for (auto& b : blocks_) {
        if (b) spare_ = std::move(b);
    }
    head_ = shift_, count_ = 0;
    breaks_.clear();
}

void History::new_owner() {
    if (keep_) {
        clear();
    } else if (count_ > 0) {
        breaks_.push_back(time(count_ - 1) + 1);
    }
}

void History::add(std::int64_t t, const double* v, std::uint64_t order) {
    if (count_ == 0 || t != time(count_ - 1)) {
        if ((head_ % kBlock + count_) / kBlock >= blocks_.size()) {   // más bloques: se mueven los punteros, no las muestras
            std::vector<std::unique_ptr<Block>> more(std::max<std::size_t>(4, 2 * blocks_.size()));
            for (std::size_t i = 0; i < blocks_.size(); ++i) more[i] = std::move(blocks_[(head_ / kBlock + i) % blocks_.size()]);
            blocks_.swap(more);
            head_ %= kBlock;
        }
        if (auto& b = blocks_[where(count_)]; !b) b = spare_ ? std::move(spare_) : block();
        ++count_;
    }
    Block& b = *blocks_[where(count_ - 1)];
    const std::size_t i = (head_ + count_ - 1) % kBlock;
    b.times[i] = t;
    b.orders[i] = order;
    std::copy_n(v, width_, b.values.get() + i * width_);
    while (keep_ && count_ > 1 && (time(1) <= t - *keep_ || count_ > kMaxSamples)) {
        const std::size_t old = where(0);
        head_ = (head_ + 1) % (blocks_.size() * kBlock);
        --count_;
        if (head_ % kBlock == 0) spare_ = std::move(blocks_[old]);
    }
}

std::size_t History::after(std::int64_t t, std::size_t from) const {
    std::size_t lo = from, hi = count_;
    while (lo < hi) {
        const std::size_t mid = lo + (hi - lo) / 2;
        if (time(mid) > t) {
            hi = mid;
        } else {
            lo = mid + 1;
        }
    }
    return lo;
}

std::size_t History::since(std::uint64_t first) const {
    std::size_t lo = 0, hi = count_;
    while (lo < hi) {
        const std::size_t mid = lo + (hi - lo) / 2;
        if (order(mid) >= first) {
            hi = mid;
        } else {
            lo = mid + 1;
        }
    }
    return lo;
}

bool History::breaks_between(std::int64_t before, std::int64_t after) const {
    const auto it = std::upper_bound(breaks_.begin(), breaks_.end(), before);
    return it != breaks_.end() && *it <= after;
}

bool Track::same(const Track& o) const {
    return frame->kind == o.frame->kind && frame->name == o.frame->name && index == o.index && joints == o.joints &&
           (frame->kind == msgs::FrameKind::TOPIC ? frame->parent == o.frame->parent : frame->joint == o.frame->joint);
}

std::string Feed::moves() const {
    std::string out;
    for (std::size_t i = 0; i < std::min<std::size_t>(4, tracks.size()); ++i) out += (i == 0 ? "" : ", ") + tracks[i].frame->name;
    return tracks.size() > 4 ? out + "…" : out;
}

void Feed::follow(Feed& was, std::uint64_t next) {
    restarted = was.restarted;   // lo de los demás topics sigue siendo de antes de eso
    if (was.count != count) return;
    note = std::move(was.note), detail = std::move(was.detail), wrong = std::move(was.wrong), clock = was.clock;
    last = was.last, owner = was.owner, began = was.began, ahead = std::move(was.ahead);
    received = was.received, used = was.used, discarded = std::move(was.discarded);
    host = std::move(was.host), early = was.early, streak = was.streak;
    skew = was.skew, skew_err = was.skew_err, skew_who = std::move(was.skew_who), skew_cause = was.skew_cause;
    warning = std::move(was.warning);
    std::size_t k = 0;
    for (auto& s : sources) {   // los dos en orden de index
        while (k < was.sources.size() && was.sources[k]->index < s->index) ++k;
        if (k < was.sources.size() && was.sources[k]->index == s->index) s.swap(was.sources[k]);
    }
    for (auto& t : tracks) {
        t.source = std::lower_bound(sources.begin(), sources.end(), t.index, [](const auto& s, std::size_t i) { return s->index < i; })->get();
        const auto it = was.by_name.find(t.frame->name);
        t.since = it != was.by_name.end() && t.same(*it->second) ? it->second->since : next;
    }
}

// --- El árbol y lo que se escucha con él ------------------------------------------------------------------------

/// Un camino ya resuelto, o por qué no lo hay. Nada de aquí cambia: se usa sin el candado.
struct Buffer::Plan {
    std::shared_ptr<const Failure> error;
    std::vector<Step> up, down;
    std::vector<const Track*> tracks;  // los que se mueven, primero los de `up`
    std::vector<Feed*> feeds;          // sus topics
};

/// Un camino que se está armando. `feeds`: los topics que pide y nadie escuchaba.
struct Buffer::Draft {
    std::optional<Failure> error;
    std::vector<Step> up, down;
    std::vector<std::string> topics;
    std::vector<std::pair<std::string, std::string>> moved;   // los marcos que se mueven, y de qué topic sale cada uno
    std::map<std::string, std::unique_ptr<Feed>, std::less<>> feeds;
};

/// Con un árbol nuevo se cambia entero: quien está haciendo su cuenta sigue con el suyo.
struct Buffer::State {
    explicit State(msgs::FrameTree message) : tree(std::move(message)) {
        for (const auto& t : tree.message().topics) where[t.topic] = t.frame;
        for (const msgs::Frame& f : tree.message().frames) {
            if (&tree.find(f.name) != &f) continue;   // repetido en un árbol mal armado: vale el último
            if (f.kind == msgs::FrameKind::TOPIC) {
                movers[f.topic].push_back({&f, 0, 0});
            } else if (const Tree::Joint* joint = f.kind == msgs::FrameKind::JOINT ? tree.joint(f.joint) : nullptr) {
                movers[joint->group->state].push_back({&f, joint->index, joint->group->names.size()});
            }
        }
    }

    struct Mover {
        const msgs::Frame* frame;
        std::size_t index, joints;
    };

    /// Para buscar con std::string_view, sin armar textos.
    struct Less {
        using is_transparent = void;
        template <class A, class B>
        bool operator()(const A& a, const B& b) const {
            const std::string_view a1(a.first), b1(b.first), a2(a.second), b2(b.second);
            return a1 != b1 ? a1 < b1 : a2 < b2;
        }
    };

    [[nodiscard]] Feed* feed(std::string_view topic) const {
        const auto it = by_topic.find(topic);
        return it == by_topic.end() ? nullptr : it->second;
    }

    const Tree tree;
    std::map<std::string, std::string, std::less<>> where;            // topic → en qué marco se mide
    std::map<std::string, std::vector<Mover>, std::less<>> movers;    // topic → los marcos que mueve
    std::vector<std::unique_ptr<Feed>> feeds;                         // en el orden en que se pidieron
    std::map<std::string, Feed*, std::less<>> by_topic;
    std::map<std::pair<std::string, std::string>, Plan, Less> plans;  // (un std::map no mueve lo que guarda)
    std::size_t errors = 0;
};

struct Buffer::Notices {
    std::vector<std::pair<std::string, std::string>> list;

    void send(const Say& say) const {
        if (!say) return;
        for (const auto& [key, what] : list) say(key, what);
    }
};

/// Lo que rodea al instante en un marco: se copia con el candado y se calcula sin él.
struct Snap {
    std::array<double, 7> before, after;
    double u;                          // dónde está entre los dos
    bool mix;                          // ¿se interpola?
    std::size_t own, start;            // la primera muestra de este marco, y la primera que vale
};

/// Un camino y su instante; dos en una consulta de dos instantes.
struct Buffer::Leg {
    std::string_view source, target;
    Instant at;
    const Plan* plan = nullptr;
    std::size_t first = 0;             // dónde empiezan sus Snap
    double age = 0.0;
    bool held = false;
    std::int64_t when = 0;             // el instante que salió, con LATEST
};

/// Por qué no se pudo: se copia con el candado, y el texto se arma sin él.
struct Buffer::Why {
    enum class Kind { NoTree, Path, Doubt, NoData, Gap, TooOld, NotYet };
    Kind kind = Kind::NoTree;
    std::shared_ptr<State> state;      // mantiene vivo lo de abajo
    std::shared_ptr<const Failure> error;            // Path
    const Track* track = nullptr;
    const Feed* feed = nullptr;
    std::string note, detail, wrong, bad;            // lo que cambia de los dos, copiado
    std::optional<int> clock;
    int ours = 0;
    std::int64_t quiet = 0, silent = 0, period = 0;
    const Feed *restarted = nullptr, *ahead = nullptr;   // qué volvió a empezar, y si fue por empezar tarde, antes que cuál
    const Feed* slowest = nullptr;                   // con LATEST, el que decidió el instante…
    std::int64_t slowest_last = 0;                   // …y lo último suyo
    std::shared_ptr<const std::string> warning;      // lo que haya que decir de los relojes (también si se pudo contestar)
    std::int64_t at = 0, first = 0, last = 0, before = 0, after = 0;
    bool broke = false;
    double hz = 0.0;

    void blame(Kind why, const Track& t) {
        kind = why;
        track = &t;
        if (t.source->bad_order >= t.since) bad = t.source->bad;
        blame(why, *t.feed);
    }
    void blame(Kind why, const Feed& f) {
        kind = why;
        feed = &f;
        note = f.note, detail = f.detail, wrong = f.wrong, clock = f.clock;
        quiet = f.owner.quiet;
    }
    [[nodiscard]] bool waits() const {
        switch (kind) {
            case Kind::NoTree:
            case Kind::Doubt: return true;
            case Kind::Path: return error->first == kNoData;
            case Kind::NoData:
            case Kind::NotYet: return !clock;
            case Kind::Gap:
            case Kind::TooOld: break;
        }
        return false;
    }
    /// "/odom volvió a empezar", o "" si nada.
    [[nodiscard]] std::string who() const {
        if (restarted == nullptr) return {};
        if (ahead == nullptr) return restarted->topic + " volvió a empezar";
        return restarted->topic + ", que se empezó a escuchar después, trae una hora de antes que la de " + ahead->topic;
    }
};

Buffer::Buffer(std::optional<std::int64_t> keep, Say say, std::function<void()> on_topics, bool recorded)
    : keep_(keep), recorded_(recorded), say_(std::move(say)), on_topics_(std::move(on_topics)) {}

void Buffer::set_clock(int clock) {
    std::lock_guard lock(mu_);
    clock_ = clock;
}

void Buffer::set_tree_note(std::string note) {
    std::lock_guard lock(mu_);
    tree_note_ = std::move(note);
}

std::string Buffer::tree_note() const {
    std::lock_guard lock(mu_);
    return tree_note_;
}

bool Buffer::has_tree() const {
    std::lock_guard lock(mu_);
    return state_ != nullptr;
}

std::string Buffer::frame_of(std::string_view topic) const {
    std::lock_guard lock(mu_);
    if (!state_) return {};
    const auto it = state_->where.find(topic);
    return it == state_->where.end() ? std::string() : it->second;
}

/// Tarda (busca nombres parecidos): va sin el candado.
Buffer::Draft Buffer::draft(const State& state, const Pair& pair) {
    Draft out;
    try {
        const Path p = state.tree.path(pair.first, pair.second);
        for (const auto* list : {&p.up, &p.down}) {   // lo fijo, revisado una vez: la cuenta ya no puede fallar
            for (const msgs::Frame* f : *list) {
                try {
                    (list == &p.up ? out.up : out.down).emplace_back(*f);
                } catch (const BadSample& e) {
                    out.error.emplace(kNoPath, "el árbol de /frames está mal armado: la parte fija de '" + f->name + "' no sirve (" +
                                                   e.what() + "). Revisa a quien lo publica");
                    return out;
                }
            }
        }
        out.topics = p.topics();
        for (const auto& [frame, topic] : p.sources) out.moved.emplace_back(frame->name, topic);
    } catch (const FrameError& e) {
        out.error.emplace(fixed_reason(e.reason), e.text);
    }
    return out;
}

/// El topic con TODOS los marcos que mueve, no solo los del camino: el mensaje ya llega entero, y así otra consulta que
/// use otra articulación encuentra su historial.
std::unique_ptr<Feed> Buffer::new_feed(const State& state, const std::string& topic) const {
    const auto& movers = state.movers.find(topic)->second;
    auto feed = std::make_unique<Feed>();
    feed->topic = topic;
    feed->count = movers.front().joints;   // un topic con una pose y articulaciones a la vez: gana el primero
    std::vector<Source*> sources(std::max<std::size_t>(1, feed->count));
    std::vector<bool> used(sources.size());
    for (const auto& m : movers) {
        if (m.joints == feed->count) used[m.index] = true;
    }
    for (std::size_t i = 0; i < used.size(); ++i) {
        if (!used[i]) continue;
        feed->sources.push_back(std::unique_ptr<Source>(new Source{i, History(feed->count > 0 ? 1 : 7, keep_, i), {}}));
        sources[i] = feed->sources.back().get();
    }
    feed->tracks.reserve(movers.size());
    for (const auto& m : movers) {
        if (m.joints != feed->count) continue;
        const std::int64_t hold = m.frame->kind == msgs::FrameKind::TOPIC ? std::int64_t{m.frame->hold_ms} * 1'000'000 : 0;
        feed->tracks.push_back({m.frame, m.index, m.joints, hold, feed.get(), sources[m.index]});
    }
    for (const auto& t : feed->tracks) feed->by_name.emplace(t.frame->name, &t);
    return feed;
}

void Buffer::link(State& state, const Pair& pair, Draft& draft) {
    Plan plan;
    for (const auto& topic : draft.topics) {
        Feed* feed = state.feed(topic);
        if (feed == nullptr) {
            state.feeds.push_back(std::move(draft.feeds.find(topic)->second));
            feed = state.feeds.back().get();
            state.by_topic[topic] = feed;
        }
        plan.feeds.push_back(feed);
    }
    for (const auto& [frame, topic] : draft.moved) {
        const auto& tracks = state.feed(topic)->by_name;
        const auto it = tracks.find(frame);
        if (it == tracks.end()) {
            draft.error.emplace(kNoPath, "el árbol de /frames está mal armado: del mismo topic de donde sale '" + frame +
                                             "' salen poses y articulaciones. Revisa a quien lo publica");
            break;
        }
        plan.tracks.push_back(it->second);
    }
    if (draft.error) {
        if (++state.errors > kErrorsMax) {   // nombres sin fin no llenan la memoria
            std::erase_if(state.plans, [](const auto& kv) { return kv.second.error != nullptr; });
            state.errors = 1;
        }
        plan = {};
        plan.error = std::make_shared<const Failure>(std::move(*draft.error));
    } else {
        plan.up = std::move(draft.up), plan.down = std::move(draft.down);
    }
    state.plans.insert_or_assign(pair, std::move(plan));
}

void Buffer::set_tree(msgs::FrameTree message) {
    auto next = std::make_shared<State>(std::move(message));
    std::set<Pair> done;
    for (bool ready = false; !ready;) {
        std::set<Pair> pairs;
        {
            std::lock_guard lock(mu_);
            pairs = pairs_;
        }
        for (const auto& pair : pairs) {
            if (!done.insert(pair).second) continue;
            Draft d = draft(*next, pair);
            for (const auto& topic : d.topics) {
                if (next->feed(topic) == nullptr) d.feeds.emplace(topic, new_feed(*next, topic));
            }
            link(*next, pair, d);
        }
        std::lock_guard lock(mu_);
        ready = pairs_.size() <= done.size();   // si no, alguien pidió otro camino en medio (y ninguno se quita)
        if (!ready) continue;
        for (auto& feed : next->feeds) {
            if (Feed* was = state_ ? state_->feed(feed->topic) : nullptr) feed->follow(*was, order_ + 1);
        }
        state_.swap(next);
    }
    if (on_topics_) on_topics_();
}

// --- Lo que llega -----------------------------------------------------------------------------------------------

Feed* Buffer::find(std::string_view topic) const { return state_ ? state_->feed(topic) : nullptr; }

std::vector<std::string> Buffer::topics() const {
    std::lock_guard lock(mu_);
    std::vector<std::string> out;
    if (state_) {
        for (const auto& f : state_->feeds) out.push_back(f->topic);
    }
    return out;
}

std::vector<FrameTopicStats> Buffer::stats() const {
    std::lock_guard lock(mu_);
    std::vector<FrameTopicStats> out;
    if (!state_) return out;
    for (const auto& f : state_->feeds) {
        FrameTopicStats s{f->topic, {}, f->received, f->used, f->discarded};
        for (const auto& t : f->tracks) s.frames.push_back(t.frame->name);
        out.push_back(std::move(s));
    }
    return out;
}

std::optional<std::size_t> Buffer::joints_of(std::string_view topic) const {
    std::lock_guard lock(mu_);
    const Feed* f = find(topic);
    return f == nullptr ? std::nullopt : std::optional(f->count);
}

std::string Buffer::note(std::string_view topic) const {
    std::lock_guard lock(mu_);
    const Feed* f = find(topic);
    return f == nullptr ? std::string() : f->note;
}

void Buffer::set_note(std::string_view topic, std::string note, std::string detail) {
    std::lock_guard lock(mu_);
    if (Feed* f = find(topic)) f->note = std::move(note), f->detail = std::move(detail);
}

std::size_t Buffer::errors() const {
    std::lock_guard lock(mu_);
    if (!state_) return 0;
    return static_cast<std::size_t>(std::count_if(state_->plans.begin(), state_->plans.end(), [](const auto& kv) { return kv.second.error != nullptr; }));
}

std::string Buffer::moves(std::string_view topic) const {
    std::lock_guard lock(mu_);
    const Feed* f = find(topic);
    return f == nullptr ? "?" : f->moves();
}

std::string Buffer::other_clock(const std::string& topic, int theirs, int ours, const char* who) const {
    return topic + " llega " + who + "con reloj " + str(clock_name(theirs)) + " y " +
           (recorded_ ? "el /frames de esta grabación" : "este nodo") + " usa el " + str(clock_name(ours));
}

template <class Text>
bool Buffer::discard(Feed& feed, const char* why, Notices& notices, Text what, const char* then) {
    ++feed.discarded[why];
    if (const std::string key = feed.topic + "\n" + why; told_.first(key)) {
        notices.list.emplace_back(key, "⚠ " + what() + ": " + then + "." + str(kCounted));
    }
    return false;
}

/// ¿Es del dueño del topic? Que otro hable una vez puede ser un nodo que se reinició; que se alternen, no.
bool Buffer::mine(Feed& feed, std::uint64_t source, std::int64_t now, std::int64_t real, bool back, Notices& notices) {
    Owner& owner = feed.owner;
    const bool rival = owner.rival;
    const std::int64_t silent = std::abs(owner.silent(real));
    const auto say = [&](const char* what, std::string text) {
        if (const std::string key = feed.topic + "\n" + what; told_.first(key)) {
            notices.list.emplace_back(key, "⚠ " + std::move(text));
        }
    };
    switch (owner.takes(source, now, real, back)) {
        case Owner::Take::Other:
            ++feed.discarded["OTHER_SOURCE"];
            if (owner.quiet != 0) {
                say("callado", quiet_text(feed.topic, owner.quiet) + ". Si no vuelve, en un momento uso al otro y vacío el "
                                                                     "historial de " + feed.moves());
            }
            return false;
        case Owner::Take::Changed:
            for (auto& s : feed.sources) s->history.new_owner();
            if (keep_) {
                feed.last.reset();
            } else if (feed.last) {
                ++*feed.last;   // la misma hora, ya no
            }
            say("dueño", "quien publicaba " + feed.topic + " calló " + seconds(silent, 1) + " y ahora lo publica otro: " +
                             (keep_ ? "vacié el historial de " + feed.moves() : "no uno lo de los dos en " + feed.moves()));
            return true;
        case Owner::Take::Mine: break;
    }
    if (rival) {
        owner.rival = false;
        say("dos", "dos nodos publican " + feed.topic + ", de donde sale " + feed.moves() +
                       ": uso el primero que llegó y tiro lo del otro. Un marco, un dueño: deja uno, o declara un [[mux]] en "
                       "ese topic." + str(kCounted));
    }
    return true;
}

template <class Put>
bool Buffer::take(std::string_view topic, std::int64_t t, int clock, std::uint64_t source, bool joints, std::int64_t now,
                  std::int64_t real, const Arrival& from, Put put) {
    t = sane(t), now = sane(now), real = sane(real);
    Notices notices;
    const bool entered = [&] {
        std::lock_guard lock(mu_);
        Feed* const found = find(topic);
        if (found == nullptr || (found->count > 0) != joints) return false;
        Feed& feed = *found;
        ++feed.received;
        ++order_;
        if (clock != clock_) {
            if (feed.owner.speaks(source, now, real)) {   // lo de otro nodo no cambia lo que se sabe del dueño
                ++feed.discarded["OTHER_CLOCK"];
                if (const std::string key = feed.topic + "\nintruso"; told_.first(key)) {
                    notices.list.emplace_back(key, "⚠ " + other_clock(feed.topic, clock, clock_, "de otro nodo, ") +
                                                       ": no uso esos datos, y lo del primero sigue valiendo." + str(kCounted));
                }
                return false;
            }
            feed.clock = clock;
            return discard(feed, "OTHER_CLOCK", notices, [&] { return other_clock(feed.topic, clock, clock_); });
        }
        bool back = feed.last && t < *feed.last - kRestartNs;
        const bool again = feed.owner.later != 0;   // ¿el otro empezó con una hora de antes, aunque ya la alcanzó?
        if (!mine(feed, source, now, real, back, notices)) return false;
        back = back || (again && !feed.last);
        feed.clock.reset();
        feed.wrong.clear();
        const std::int64_t early = from.wall && clock == kRealClock ? t - sane(*from.wall) : 0;
        if (const bool moved = from.host != feed.host, now_early = early > kClockBadNs; moved || now_early || feed.streak) {
            if (moved) feed.host = from.host, feed.early = {}, feed.warning.reset();
            const bool other = now_early && (!feed.streak || early > feed.early.most + kClockBadNs);
            if (other) feed.early = {early, real, real, early, false};   // otra racha: de pronto llega todavía antes
            if (now_early) feed.early.by = early, feed.early.at = real, feed.early.most = std::max(feed.early.most, early);
            feed.streak = now_early;
            if (moved || other || (now_early && !feed.warning)) judge(feed, real, notices);
        }
        if (keep_) {
            if (back) {
                feed.restarted = order_;
            } else if (feed.began == 0) {
                feed.began = order_;
                feed.ahead.clear();
                for (const auto& f : state_->feeds) {
                    if (f->last && *f->last > t + kRestartNs) feed.ahead.insert(f->topic);
                }
            }
        }
        if (feed.last && t < *feed.last) {
            const std::int64_t late = *feed.last - t;
            if (late <= kRestartNs) {
                return discard(feed, "OUT_OF_ORDER", notices, [&] {
                    return feed.topic + " trae muestras en desorden (una de " + seconds(late, digits(late)) +
                           " antes que la última)";
                });
            }
            for (auto& s : feed.sources) s->history.clear();
            if (const std::string key = feed.topic + "\nreinicio"; told_.first(key)) {
                notices.list.emplace_back(key, "⚠ " + feed.topic + " retrocedió " + seconds(late) +
                                                   ": se reinició quien lo publica. Vacié el historial de " + feed.moves() +
                                                   ", y con eso solo uso lo que los demás topics manden desde ahora");
            }
        }
        feed.last = t;
        return put(feed, t, notices);
    }();
    notices.send(say_);
    return entered;
}

bool Buffer::add(std::string_view topic, std::int64_t t, int clock, std::uint64_t source, const msgs::Vector3& translation,
                 const msgs::Quaternion& rotation, std::int64_t now, std::int64_t real, const Arrival& from) {
    return take(topic, t, clock, source, false, now, real, from, [&](Feed& feed, std::int64_t when, Notices& notices) {
        try {
            const auto [p, q] = rigid(translation, rotation);
            const std::array<double, 7> v{p[0], p[1], p[2], q[0], q[1], q[2], q[3]};
            feed.sources[0]->bad.clear();
            feed.sources[0]->history.add(when, v.data(), order_);
        } catch (const BadSample& e) {
            feed.sources[0]->bad = e.what(), feed.sources[0]->bad_order = order_;
            return discard(feed, "BAD_SAMPLE", notices,
                           [&] { return feed.topic + " trae una pose que no sirve (" + e.what() + ")"; });
        }
        ++feed.used;
        return true;
    });
}

bool Buffer::add(std::string_view topic, std::int64_t t, int clock, std::uint64_t source, std::span<const double> positions,
                 std::int64_t now, std::int64_t real, const Arrival& from) {
    return take(topic, t, clock, source, true, now, real, from, [&](Feed& feed, std::int64_t when, Notices& notices) {
        std::vector<std::string> bad;
        const auto position = [&](std::size_t i) {
            return i < positions.size() ? positions[i] : std::numeric_limits<double>::quiet_NaN();
        };
        for (auto& s : feed.sources) {
            if (const double value = position(s->index); std::isfinite(value)) {
                s->bad.clear();
                s->history.add(when, &value, order_);
            } else {
                s->bad_order = order_;   // y lo demás, abajo
            }
        }
        for (const auto& track : feed.tracks) {
            const double value = position(track.index);
            if (std::isfinite(value)) continue;
            track.source->bad = "la posición de '" + track.frame->joint + "' es " + text::number(value);
            bad.push_back(text::show(track.frame->joint));
        }
        if (!bad.empty()) {
            discard(feed, "BAD_SAMPLE", notices,
                    [&] { return feed.topic + " trae posiciones que no son un número (" + text::some(bad, 8) + ")"; },
                    "sus marcos se quedan con lo anterior y los demás siguen");
        }
        if (bad.size() == feed.tracks.size()) return false;
        ++feed.used;
        return true;
    });
}

// --- Los relojes de otras computadoras --------------------------------------------------------------------------

bool Buffer::from_elsewhere() const {
    std::lock_guard lock(mu_);
    return state_ && std::any_of(state_->feeds.begin(), state_->feeds.end(), [](const auto& f) { return !is_here(f->host); });
}

/// La última medida de su reloj que alcanzó para saber si va mal, mientras se siga midiendo.
const MachineClock* Buffer::measured(const std::string& host) const {
    const auto it = known_.find(host);
    return it != known_.end() ? &it->second.clock : nullptr;
}

/// ¿Ya es otra diferencia, y no la que se dijo? Al revés, más del doble o menos de la mitad; y no por el ± de las medidas.
bool another(const std::array<std::int64_t, 2>& told, std::int64_t skew, std::int64_t err) {
    const auto [was, was_err] = told;
    const std::int64_t a = magnitude(skew), b = magnitude(was);
    return magnitude(skew - was) > err + was_err && ((skew < 0) != (was < 0) || a > 2 * b || 2 * a < b);
}

void Buffer::set_clocks(std::map<std::string, MachineClock, std::less<>> clocks, std::int64_t real) {
    real = sane(real);
    Notices notices;
    {
        std::lock_guard lock(mu_);
        clocks_ = std::move(clocks);
        std::map<std::string, Known, std::less<>> known;
        for (const auto& [host, r] : clocks_) {
            if (!r.ahead) continue;
            if (r.err <= kClockBadNs || magnitude(*r.ahead) - r.err > kClockBadNs) {
                known[host] = {r, real};
            } else if (const auto was = known_.find(host); was != known_.end() && real - was->second.at <= kClockMemoryNs) {
                (known[host] = std::move(was->second)).clock.name = r.name;
            }
        }
        known_ = std::move(known);
        if (!state_) return;
        std::set<std::string, std::less<>> skewed;
        for (const auto& f : state_->feeds) {   // sin medida, como estaba
            const MachineClock* const r = measured(f->host);
            const bool was = skewed_.contains(f->host);
            if (r != nullptr ? magnitude(*r->ahead) > (was ? kClockGoodNs - 1 : kClockBadNs) : was) skewed.insert(f->host);
        }
        skewed_ = std::move(skewed);
        std::set<std::string, std::less<>> wrong = skewed_;
        for (const auto& [topic, f] : state_->by_topic) {   // en orden: de los topics de una computadora, el aviso nombra el primero
            if (real - f->early.at > kHistoryNs) f->early = {};   // ya no queda en el historial
            judge(*f, real, notices);
            if (f->early.by != 0) wrong.insert(f->host);
        }
        std::erase_if(warned_, [&](const auto& kv) { return !wrong.contains(kv.first); });   // si vuelve a pasar, se repite
        std::erase_if(said_, [&](const auto& kv) { return real - kv.second >= kClockNoticeNs; });
    }
    notices.send(say_);
}

/// ¿Es de fiar la hora de este topic? Deja en el Feed lo que dirán las consultas, y avisa una vez por computadora y por causa; o
/// más, si la diferencia ya es otra.
void Buffer::judge(Feed& feed, std::int64_t real, Notices& notices) {
    const MachineClock* const r = measured(feed.host);
    const bool skewed = r != nullptr && skewed_.contains(feed.host);
    if (clock_ != kRealClock ||         // en simulación y en reproducción la hora es una para todos
        (!skewed && feed.early.by <= kClockBadNs + (r != nullptr ? std::max<std::int64_t>(*r->ahead, 0) + r->err : 0))) {
        feed.warning.reset();
        return;
    }
    const auto it = clocks_.find(feed.host);
    const std::string_view who = it != clocks_.end() ? std::string_view(it->second.name) : std::string_view();
    const std::int64_t skew = skewed ? *r->ahead : feed.early.by, err = r != nullptr ? r->err : -1;
    if (!skewed && r != nullptr && r->at && feed.early.since + kSureNs <= *r->at && *r->at <= feed.early.at - kSureNs) {
        feed.early.sure = true;
    }
    const std::string_view cause = skewed ? "reloj" : (r != nullptr && feed.early.sure) || is_here(feed.host) ? "nodo" : "";
    auto& told = warned_[feed.host];
    const auto was = told.find(cause);
    // Que ya no se sepa la causa no es una noticia; y si no toca todavía, se dirá en otro set_clocks.
    const auto last = said_.find(feed.host);
    const bool news = (was != told.end() ? skewed && another(was->second, skew, err) : !cause.empty() || told.empty()) &&
                      (last == said_.end() || real - last->second >= kClockNoticeNs);
    if (news) told[cause] = {skew, r != nullptr ? r->err : 0}, said_[feed.host] = real;
    const auto say = [&](const std::string& text) {
        if (news) notices.list.emplace_back("relojes\n" + feed.host + "\n" + std::to_string(++warnings_), "⚠ " + text);
    };
    // Quien consulta espera al candado: el texto no se vuelve a armar si dice lo mismo.
    if (feed.warning && feed.skew == skew && feed.skew_err == err && feed.skew_who == who && feed.skew_cause == cause) return say(*feed.warning);
    feed.skew = skew, feed.skew_err = err, feed.skew_who = who, feed.skew_cause = cause;
    const std::string wrong = "las poses que salen de " + feed.topic + " no son del instante que dicen";
    const std::string check = "evisa la hora de las dos (Linux/Raspberry Pi: chrony; Windows: w32tm /resync)";
    std::string what;
    if (skewed) {
        what = feed.topic + " viene de " + r->name + ", y su reloj va " + duration(feed.skew) +
               (feed.skew > 0 ? " adelantado" : " atrasado") + " respecto al de esta computadora (±" + duration(r->err) + "): " + wrong +
               ". No se sabe cuál de los dos relojes está mal: r" + check;
    } else {
        const std::string then = "revisa su t_data, que es la hora de Agmen a la que se midió";
        what = feed.topic + " llega " + duration(feed.early.by) + " antes de la hora que trae, y nada se mide antes de que pase: " + wrong + ". ";
        if (r != nullptr && feed.early.sure) {
            what += "Lo publica un nodo de " + r->name + ", y su reloj sí coincide con el de aquí: " + then;
        } else if (is_here(feed.host)) {
            what += "Lo publica un nodo de esta computadora: " + then;
        } else {
            what += "Viene de " + (who.empty() ? feed.host : feed.skew_who) +
                    ": su reloj va adelantado, el de aquí va atrasado, o su nodo pone mal el t_data. Primero r" + check;
        }
    }
    say(what);
    feed.warning = std::make_shared<const std::string>(std::move(what));
}

void Buffer::wrong_type(std::string_view topic, const std::string& name, std::optional<std::uint64_t> source,
                        std::int64_t now, std::int64_t real) {
    Notices notices;
    {
        std::lock_guard lock(mu_);
        Feed* feed = find(topic);
        if (feed == nullptr) return;
        ++feed->received;
        if (!source || !feed->owner.speaks(*source, sane(now), sane(real))) feed->wrong = name;
        discard(*feed, "WRONG_TYPE", notices, [&] {
            return feed->topic + ", de donde sale " + feed->moves() + ", trae " + name + " y ahí va " + needs(feed->count);
        });
    }
    notices.send(say_);
}

void Buffer::unreadable(std::string_view topic, const std::string& problem) {
    Notices notices;
    {
        std::lock_guard lock(mu_);
        Feed* feed = find(topic);
        if (feed == nullptr) return;
        ++feed->received;
        ++order_;
        for (auto& s : feed->sources) s->bad = problem, s->bad_order = order_;
        discard(*feed, "BAD_SAMPLE", notices,
                [&] { return feed->topic + " trae un mensaje que no se puede leer (" + problem + ")"; });
    }
    notices.send(say_);
}

// --- Consultar --------------------------------------------------------------------------------------------------

namespace {

/// Lo que cada hilo copia en una consulta: su memoria se aprovecha en la siguiente.
std::vector<Snap>& snaps() {
    thread_local std::vector<Snap> own;
    return own;
}

}  // namespace

bool Buffer::ask(std::span<Leg> legs, std::optional<std::int64_t> now, std::int64_t real, Why& why) {
    for (;;) {
        std::shared_ptr<State> state;
        const Leg* missing = nullptr;
        {
            std::lock_guard lock(mu_);
            if (!state_) {
                why.kind = Why::Kind::NoTree;
                why.note = tree_note_;
                return false;
            }
            state = why.state = state_;
            for (Leg& leg : legs) {
                const auto it = state->plans.find(std::pair{leg.source, leg.target});
                if (it == state->plans.end()) {
                    missing = &leg;
                    break;
                }
                leg.plan = &it->second;
                if (leg.plan->error) {
                    why.kind = Why::Kind::Path;
                    why.error = leg.plan->error;
                    return false;
                }
            }
            if (missing == nullptr) return locate(legs, now, real, why);
        }
        const Pair pair{std::string(missing->source), std::string(missing->target)};
        Draft d = draft(*state, pair);
        std::vector<std::string> topics;   // los que nadie escuchaba
        {
            std::lock_guard lock(mu_);
            std::copy_if(d.topics.begin(), d.topics.end(), std::back_inserter(topics),
                         [&](const auto& topic) { return state->feed(topic) == nullptr; });
        }
        for (const auto& topic : topics) d.feeds.emplace(topic, new_feed(*state, topic));
        bool more = false;
        {
            std::lock_guard lock(mu_);
            const std::size_t known = state->feeds.size();   // (si en medio llegó otro árbol, la vuelta que sigue lo arma en ese)
            if (!state->plans.contains(pair)) link(*state, pair, d);
            if (!state->plans.find(pair)->second.error) pairs_.insert(pair);
            more = state->feeds.size() > known;
        }
        if (more && on_topics_) on_topics_();
    }
}

/// Con el candado. Qué hay de cada marco que se mueve; si uno de sus topics volvió a empezar, de los demás solo vale lo que
/// llegó después.
bool Buffer::locate(std::span<Leg> legs, std::optional<std::int64_t> now, std::int64_t real, Why& why) const {
    std::uint64_t restart = 0;   // desde qué orden vale lo de los demás
    why.ours = clock_;
    std::int64_t skew = 0;
    for (const Leg& leg : legs) {
        for (const Feed* feed : leg.plan->feeds) {   // del topic que más difiere
            if (feed->warning && magnitude(feed->skew) > skew) skew = magnitude(feed->skew), why.warning = feed->warning;
        }
    }
    for (const Leg& leg : legs) {
        for (const Feed* feed : leg.plan->feeds) {
            if (keep_ && feed->owner.doubt) {
                why.blame(Why::Kind::Doubt, *feed);
                return false;
            }
            if (feed->restarted > restart) restart = feed->restarted, why.restarted = feed, why.ahead = nullptr;
            if (feed->ahead.empty() || feed->began <= restart) continue;
            for (const Leg& other : legs) {
                const auto& feeds = other.plan->feeds;
                const auto it = std::find_if(feeds.begin(), feeds.end(),
                                             [&](const Feed* f) { return feed->ahead.contains(f->topic); });
                if (it == feeds.end()) continue;
                restart = feed->began, why.restarted = feed, why.ahead = *it;
                break;
            }
        }
    }
    auto& all = snaps();
    all.clear();
    for (Leg& leg : legs) {
        leg.first = all.size();
        for (const Track* track : leg.plan->tracks) {
            const History& h = track->source->history;
            Snap& snap = all.emplace_back();
            const auto first = [&](std::uint64_t order) { return h.size() > 0 && h.order(0) < order ? h.since(order) : 0; };
            snap.own = first(track->since);
            snap.start = std::max(snap.own, first(restart));
            if (snap.start == h.size()) {
                why.blame(Why::Kind::NoData, *track);
                if (snap.own == h.size()) why.restarted = nullptr;
                return false;
            }
        }
    }
    return std::all_of(legs.begin(), legs.end(), [&](Leg& leg) { return locate_leg(leg, now, real, why); });
}

/// Con el candado. Copia lo que rodea al instante en cada marco.
bool Buffer::locate_leg(Leg& leg, std::optional<std::int64_t> now, std::int64_t real, Why& why) const {
    const auto& tracks = leg.plan->tracks;
    if (tracks.empty()) return true;
    const std::span<Snap> own(snaps().data() + leg.first, tracks.size());
    const auto newest = [&](std::size_t i) { return tracks[i]->source->history.time(tracks[i]->source->history.size() - 1); };

    std::int64_t at = sane(leg.at.ns()), latest = newest(0);
    for (std::size_t i = 1; i < tracks.size(); ++i) latest = std::max(latest, newest(i));
    const Track* slowest = nullptr;
    std::optional<std::int64_t> asked = at;
    if (leg.at.latest()) {   // el último instante que todos pueden contestar
        std::int64_t until = 0;
        for (std::size_t i = 0; i < tracks.size(); ++i) {
            const std::int64_t reach = newest(i) + tracks[i]->hold;
            if (slowest != nullptr && reach >= until) continue;
            until = reach, slowest = tracks[i];
            why.slowest_last = newest(i);
        }
        at = std::min(latest, until);
        asked = recorded_ ? std::optional(latest) : now;
    }
    std::size_t late = 0;
    for (std::size_t i = 0; i < tracks.size(); ++i) {
        const History& h = tracks[i]->source->history;
        const std::int64_t last = newest(i);
        if (at < h.time(own[i].start) || (keep_ && at < last - *keep_)) {
            why.blame(Why::Kind::TooOld, *tracks[i]);
            why.at = at, why.first = h.time(own[i].start), why.last = last;
            why.slowest = slowest != nullptr ? slowest->feed : nullptr;
            if (own[i].start == own[i].own) why.restarted = nullptr;
            return false;
        }
        if (last + tracks[i]->hold < newest(late) + tracks[late]->hold) late = i;
    }
    std::int64_t oldest = at;
    for (std::size_t i = 0; i < tracks.size(); ++i) {
        const Track& track = *tracks[i];
        const History& h = track.source->history;
        const std::size_t k = h.after(at, own[i].start) - 1;
        const std::int64_t before = h.time(k);
        own[i].mix = false;
        std::copy_n(h.value(k), h.width(), own[i].before.begin());
        if (before == at) continue;
        if (k + 1 < h.size()) {
            const std::int64_t after = h.time(k + 1);
            const bool broke = h.breaks_between(before, after);
            if (!broke && (after - before <= kGapNs || after - before <= track.hold)) {
                own[i].mix = true;
                own[i].u = static_cast<double>(at - before) / static_cast<double>(after - before);
                std::copy_n(h.value(k + 1), h.width(), own[i].after.begin());
                continue;
            }
            if (at - before > track.hold) {
                why.blame(Why::Kind::Gap, track);
                why.at = at, why.before = before, why.after = after, why.broke = broke;
                return false;
            }
        }
        oldest = std::min(oldest, before);
        leg.held = true;
    }
    const Track& slow = *tracks[late];
    if (at > newest(late) + slow.hold) {   // después de los huecos: esos no se arreglan esperando
        why.blame(Why::Kind::NotYet, slow);
        const History& h = slow.source->history;
        const std::size_t n = h.size(), first = std::max(own[late].start, n > kRateSamples ? n - kRateSamples : 0);
        why.at = at, why.last = newest(late);
        why.hz = n - 1 > first ? static_cast<double>(n - 1 - first) * 1e9 / static_cast<double>(why.last - h.time(first)) : 0.0;
        why.silent = slow.feed->owner.silent(real);
        why.period = slow.feed->owner.period(1);
        return false;
    }
    leg.age = asked ? static_cast<double>(*asked - oldest) / 1e9 : std::numeric_limits<double>::quiet_NaN();
    return true;
}

namespace {

/// Lo que mueve a un marco, ya calculado: visto desde su padre.
Rigid moved(const Step& step, const Snap*& next) {
    if (step.kind == msgs::FrameKind::FIXED) return step.fixed;
    const Snap& s = *next++;
    if (step.kind == msgs::FrameKind::TOPIC) {
        const Rigid before = pose_from(s.before.data());
        return s.mix ? interpolate(before, pose_from(s.after.data()), s.u) : before;
    }
    return step.moved_by(s.mix ? line(s.before[0], s.after[0], s.u) : s.before[0]);
}

Rigid climb(const std::vector<Step>& steps, const Snap*& next) {
    Rigid total;
    for (const Step& step : steps) total = compose(moved(step, next), total);
    return total;
}

FrameResult answer(const Rigid& t, double age, bool held, std::shared_ptr<const std::string> warning) {
    FrameResult r;
    if (!std::all_of(t.translation.begin(), t.translation.end(), [](double x) { return std::isfinite(x); })) {
        r = failed(kNoData, "las posiciones del camino son tan grandes que la cuenta no da un número. Revisa que sus "
                               "topics las manden en metros");
        Access::warning(r, std::move(warning));
        return r;
    }
    const Rotation q = unit(t.rotation);   // miles de productos: que siga midiendo 1
    r.transform = msgs::Transform{{t.translation[0], t.translation[1], t.translation[2]}, {q[0], q[1], q[2], q[3]}};
    r.age = age;
    r.held = held;
    Access::warning(r, std::move(warning));
    return r;
}

}  // namespace

FrameResult Buffer::lookup(std::string_view source, std::string_view target, Instant at, std::optional<std::int64_t> now,
                           std::int64_t real) {
    if (now) now = sane(*now);
    Leg leg{source, target, at};
    Why why;
    if (!ask({&leg, 1}, now, sane(real), why)) return explain(why, now);
    const Snap* next = snaps().data();
    const Rigid up = climb(leg.plan->up, next);
    const bool alone = leg.plan->down.empty();
    return answer(alone ? up : compose(inverse(climb(leg.plan->down, next)), up), leg.age, leg.held, std::move(why.warning));
}

FrameResult Buffer::lookup_two(std::string_view source, Instant source_at, std::string_view target, Instant target_at,
                               std::string_view fixed, std::optional<std::int64_t> now, std::int64_t real) {
    if (now) now = sane(*now);
    std::array<Leg, 2> legs{Leg{source, fixed, source_at}, Leg{fixed, target, target_at}};
    Why why;
    if (!ask(legs, now, sane(real), why)) return explain(why, now);
    const Snap* next = snaps().data();
    std::array<Rigid, 2> parts;
    for (std::size_t i = 0; i < 2; ++i) {
        const Rigid up = climb(legs[i].plan->up, next);
        const Rigid down = climb(legs[i].plan->down, next);
        parts[i] = compose(inverse(down), up);
    }
    const double a = legs[0].age, b = legs[1].age;
    return answer(compose(parts[1], parts[0]), std::isnan(a) ? a : std::isnan(b) ? b : std::max(a, b),
                  legs[0].held || legs[1].held, std::move(why.warning));
}

bool Buffer::decided(std::string_view source, std::string_view target, Instant at) {
    Leg leg{source, target, at};
    Why why;
    return ask({&leg, 1}, std::nullopt, 0, why) || !why.waits();
}

// --- Por qué no -------------------------------------------------------------------------------------------------

FrameResult Buffer::no_tree() const {
    Why why;
    why.note = tree_note();
    return explain(why, std::nullopt);
}

FrameResult Buffer::explain(const Why& why, std::optional<std::int64_t> now) const {
    FrameResult r;
    switch (why.kind) {
        case Why::Kind::NoTree:
            r = failed(kNoTree, why.note == "new" ? "todavía no llega /frames, que sale una vez por segundo. Si nadie lo publica: " +
                                                        str(kPublishTree)
                                : why.note == "nobody" ? "nadie publica /frames: " + str(kPublishTree)
                                                       : why.note);
            break;
        case Why::Kind::Path: r = failed(why.error->first, why.error->second); break;
        case Why::Kind::Doubt:
            r = failed(kNoData, "quien publica " + why.feed->topic + ", de donde sale " + why.feed->moves() +
                                    ", calló, y otro nodo lo publica con una hora de antes: parece que volvió a empezar. "
                                    "Espero a ver cuál de los dos sigue");
            break;
        case Why::Kind::NoData: r = no_data(why); break;
        case Why::Kind::Gap: r = gap(why); break;
        case Why::Kind::TooOld: r = too_old(why, now); break;
        case Why::Kind::NotYet: r = not_yet(why, now); break;
    }
    Access::waits(r, why.waits());
    Access::warning(r, why.warning);
    return r;
}

FrameResult Buffer::no_data(const Why& why) const {
    const std::string &topic = why.feed->topic, &name = why.track->frame->name;
    if (why.clock) {
        return failed(kOtherClock, other_clock(topic, *why.clock, why.ours) +
                                       (recorded_ ? "" : ". Con agmen run, todos los nodos usan el mismo"));
    }
    if (!why.wrong.empty()) {
        return failed(kNoData, topic + ", de donde sale " + name + ", trae " + why.wrong + " y ahí va " + needs(why.feed->count));
    }
    if (!why.bad.empty()) {
        return failed(kNoData, "lo que llega por " + topic + ", de donde sale " + name + ", no sirve: " + why.bad);
    }
    if (why.restarted != nullptr) {
        return failed(kNoData, why.who() + ", y de " + topic + ", de donde sale " + name +
                                   ", no ha llegado nada desde entonces: lo de antes no se junta con lo nuevo. Si " + topic +
                                   " se publica una sola vez, declara " + name +
                                   " como marco fijo, o repítelo, por ejemplo una vez por segundo");
    }
    if (why.quiet != 0) {
        return failed(kNoData, "no hay nada de " + topic + ", de donde sale " + name + ": " + quiet_text(topic, why.quiet));
    }
    const std::string where = topic + ", de donde sale " + name;
    return failed(kNoData, why.note == "nobody"    ? "nadie publica " + where + ": arranca el nodo que lo publica"
                           : why.note == "silent"  ? "hay quien publique " + where + ", pero no ha llegado nada"
                           : why.note == "missing" ? "la grabación no trae " + where
                           : why.note == "error"   ? "no puedo escuchar " + where + ": " + why.detail
                                                   : "acabo de empezar a escuchar " + where + ", y todavía no llega nada" +
                                                         str(kWaitNew));
}

FrameResult Buffer::gap(const Why& why) const {
    const std::string &topic = why.feed->topic, &name = why.track->frame->name;
    const int d = digits(std::min(why.at - why.before, why.after - why.at));
    const std::string where = "entre t = " + seconds(why.before, d) + " y t = " + seconds(why.after, d);
    if (why.broke) {
        return failed(kNoData, where + " cambió quien publica " + topic +
                                   ", y no se une lo de uno con lo del otro: no se sabe dónde estuvo " + name + " en t = " +
                                   seconds(why.at, d));
    }
    const std::int64_t gap = why.after - why.before;
    std::string out = where + " no llegó nada que sirva de " + topic + " (" + seconds(gap, 1) + ")" +
                      (why.track->hold != 0 ? ", y su hold_ms, " + std::to_string(why.track->frame->hold_ms) + ", ya pasó" : "") +
                      ": no se sabe dónde estuvo " + name + " en t = " + seconds(why.at, d);
    if (why.track->frame->kind == msgs::FrameKind::TOPIC && gap <= kHistoryNs) {
        out += ". Si cambia despacio, ponle hold_ms = " + std::to_string((gap + 999'999) / 1'000'000) + " o más en su [[frame]]";
    }
    return failed(kNoData, std::move(out));
}

FrameResult Buffer::too_old(const Why& why, std::optional<std::int64_t> now) const {
    const std::string& topic = why.feed->topic;
    const std::string kept = keep_ ? "solo se guardan " + text::general(static_cast<double>(*keep_) / 1e9) + " s" : "";
    const int d = digits(why.first - why.at);
    if (why.restarted != nullptr) {   // nadie dejó de llegar
        return failed(kTooOld, (why.slowest == nullptr ? "pediste t = " + seconds(why.at, d)
                                                       : "lo último que todos pueden contestar es t = " + seconds(why.at, d) +
                                                             ", por " + why.slowest->topic + ",") +
                                   " y de " + topic + " solo sirve lo que hay desde t = " + seconds(why.first, d) +
                                   ": lo de antes ya no, porque " + why.who() + ". Pregunta otra vez en un momento");
    }
    if (why.slowest != nullptr) {
        const std::string& slow = why.slowest->topic;
        return failed(kTooOld, "lo último de " + slow + " es " + seconds(why.last - why.slowest_last, 1) +
                                   " más viejo que lo último de " + topic + ", del que " +
                                   (kept.empty() ? "no hay nada tan viejo" : kept) + ": " + slow +
                                   " dejó de llegar. Revisa a quien lo publica");
    }
    if (keep_ && why.at < why.last - *keep_) {
        if (now && *now - why.at > *keep_) {
            return failed(kTooOld, "pediste hace " + seconds(*now - why.at, 1) + " y " + kept + " (de " + topic + ")");
        }
        return failed(kTooOld, "pediste " + seconds(why.last - why.at, 1) + " antes de lo último de " + topic + " y " + kept);
    }
    return failed(kTooOld, "pediste t = " + seconds(why.at, d) + " y lo primero que " +
                               (recorded_ ? "trae la grabación" : "tengo") + " de " + topic + " es de " +
                               seconds(why.first, d) + (recorded_ ? "" : ": empecé a escucharlo después"));
}

FrameResult Buffer::not_yet(const Why& why, std::optional<std::int64_t> now) const {
    if (why.clock) return no_data(why);   // OTHER_CLOCK
    const msgs::Frame& frame = *why.track->frame;
    const bool topic = frame.kind == msgs::FrameKind::TOPIC;
    const int d = digits(why.at - why.last);
    std::string notes = why.hz > 0 ? "llega a " + text::general(why.hz, 3) + " Hz" : "";
    if (topic && frame.hold_ms != 0) {
        notes += std::string(notes.empty() ? "" : " ") + "y su hold_ms, " + std::to_string(frame.hold_ms) + ", ya pasó";
    }
    const std::string text = frame.parent + " → " + frame.name + ": pediste t = " + seconds(why.at, d) + " y lo último de " +
                             why.feed->topic + " es de " + seconds(why.last, d) + (notes.empty() ? "" : " (" + notes + ")");
    if (recorded_) return failed(kNotYet, text + ". La grabación no trae más");
    if (!why.wrong.empty() || !why.bad.empty()) {
        return failed(kNotYet, text + ". Lo que llegó después no sirve: " +
                                   (!why.bad.empty() ? why.bad : "es " + why.wrong + ", y ahí va " + needs(why.feed->count)));
    }
    if (why.quiet != 0) {
        return failed(kNotYet, text + "; " + quiet_text(why.feed->topic, why.quiet) + ". Si el primero no vuelve, uso al otro");
    }
    const double silence = now ? static_cast<double>(*now - why.last) : 0.0;
    if (now && silence > std::max({static_cast<double>(kStoppedNs), why.hz > 0 ? 5e9 / why.hz : 0.0,
                                   static_cast<double>(why.track->hold)})) {
        // De verdad: la hora de Agmen puede ir por otro lado.
        if (why.silent > std::max(kStoppedNs, 5 * std::min(why.period, kHistoryNs * 100))) {
            return failed(kNotYet, text + ". Dejó de llegar hace " + seconds(why.silent, 1) + ": revisa a quien lo publica");
        }
        return failed(kNotYet, text + ". Sí llega, pero con una hora " + seconds(*now - why.last, 1) +
                                   " atrás de la de este nodo: quien lo publica volvió a empezar, o los relojes no coinciden");
    }
    if (now && why.at - *now > kStoppedNs) {
        return failed(kNotYet, text + ". Ese instante es " + seconds(why.at - *now, 1) + " después de ahora");
    }
    return failed(kNotYet, text + str(why.hz > 0 && why.hz <= kSlowHz && topic && frame.hold_ms == 0 ? kWaitSlow : kWait));
}

// --- Los tramos de una grabación --------------------------------------------------------------------------------

std::vector<Segment> split_restarts(std::span<const Entry> entries, const std::map<std::string, std::int64_t>& silence) {
    struct Seen {
        Owner owner;
        std::size_t count = 0;
        std::optional<std::int64_t> first, last;   // sus t_data en el tramo de ahora
        std::optional<std::int64_t> before;        // el último t_data del tramo anterior
        std::optional<std::int64_t> newest;        // el último del dueño
        std::map<std::uint64_t, Owner::End> ends;
        bool ahead = false;                        // ¿ya volvió a empezar en este tramo?
    };
    const auto saw = [](Segment& segment, const Seen& s) {
        if (!s.first) return;
        segment.first = std::min(segment.first.value_or(*s.first), *s.first);
        segment.last = std::max(segment.last.value_or(*s.last), *s.last);
    };
    std::map<std::string, Seen> seen;
    for (std::size_t row = 0; row < entries.size(); ++row) {
        const Entry& e = entries[row];
        if (e.t) seen[e.topic].ends[e.source] = {row, sane(*e.t), sane(e.now)};
    }
    std::vector<Segment> segments(1);
    std::int64_t began = 0, clock = 0;             // del tramo de ahora: con qué hora empezó, y por cuál va
    for (std::size_t row = 0; row < entries.size(); ++row) {
        const Entry& e = entries[row];
        Seen& s = seen[e.topic];
        const std::size_t i = s.count++;
        segments.back().ranges.try_emplace(e.topic, std::array{i, i}).first->second[1] = i + 1;
        if (!e.t) continue;
        const std::int64_t t = sane(*e.t), now = sane(e.now);
        const auto own = silence.find(e.topic);
        const std::int64_t limit = own == silence.end() ? 0 : own->second;
        const bool back = s.newest && t < *s.newest - kRestartNs;
        const bool late = segments.size() > 1 && !s.ahead && clock - began <= kSettleNs;   // le toca volver a empezar
        const bool gone = back && s.owner.heir(e.source, row, t, now, s.ends, limit, late);
        if (s.owner.takes(e.source, now, now, back, limit, gone) == Owner::Take::Other) continue;
        s.newest = t;
        if (s.last && t < *s.last - kRestartNs) {
            const std::size_t start = segments.back().ranges[e.topic][0];
            segments.back().ranges.erase(e.topic);
            if (late) {
                Segment& old = segments[segments.size() - 2];   // lo suyo de este tramo era todavía del anterior
                old.ranges.try_emplace(e.topic, std::array{start, i}).first->second[1] = i;
                saw(old, s);
            } else {
                if (i > start) segments.back().ranges[e.topic] = {start, i};
                for (auto& [name, other] : seen) {
                    saw(segments.back(), other);
                    other.before = other.last;
                    other.first.reset(), other.last.reset();
                    other.ahead = false;
                }
                segments.emplace_back();
                began = clock = t;
            }
            segments.back().ranges[e.topic] = {i, i + 1};
            s.first.reset(), s.last.reset();
            s.ahead = true;
        }
        if (!s.first) {
            s.first = s.last = t;
            if (!s.before || t < *s.before - kRestartNs) s.ahead = true;
        }
        s.first = std::min(*s.first, t), s.last = std::max(*s.last, t);
        if (s.ahead) clock = std::max(clock, t);
    }
    for (const auto& [name, s] : seen) saw(segments.back(), s);
    return segments;
}

}  // namespace agmen::frames
