#include "frames_buffer.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <limits>

#include "frames_text.hpp"
#include "frames_tree.hpp"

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
constexpr std::size_t kTfNotices = 5;                 // de cuántos marcos de /tf se dice cada aviso
constexpr std::size_t kTfPlans = 256;                 // caminos con marcos de /tf que se recuerdan
constexpr std::size_t kTfBits = 4;                    // sus historiales, en bloques de 16: son muchos, y cada uno trae pocas
constexpr std::size_t kErrorsMax = 256;               // caminos que no existen: de cuántos se recuerda por qué

constexpr std::string_view kNoTree = "NO_TREE", kUnknownFrame = "UNKNOWN_FRAME", kNoPath = "NO_PATH", kNoData = "NO_DATA",
                           kOtherClock = "OTHER_CLOCK", kTooOld = "TOO_OLD", kNotYet = "NOT_YET";

constexpr int kRealClock = 0;
constexpr std::int64_t kClockBadNs = 10'000'000;     // como en relojes.py: el reloj de otra computadora va mal al pasar de 10 ms…
constexpr std::int64_t kClockGoodNs = 8'000'000;     // …y bien otra vez por debajo de 8
constexpr std::int64_t kClockMemoryNs = 60 * kSec;    // cuánto vale la última medida que alcanzó para saber, si las que siguen no
constexpr std::int64_t kClockNoticeNs = 30 * kSec;    // de los relojes, a lo más un aviso cada tanto por cada computadora (no en total)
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

std::pair<std::string_view, std::string> mixed(const std::string& frame) {
    return {kNoPath, "el árbol de /frames está mal armado: del mismo topic de donde sale '" + frame +
                         "' salen poses y articulaciones. Revisa a quien lo publica"};
}

Rigid pose_from(const double* v) { return {{v[0], v[1], v[2]}, {v[3], v[4], v[5], v[6]}}; }

std::string quiet_text(const Feed& feed, std::int64_t quiet) {
    return "quien publica " + feed.what() + " lleva " + seconds(quiet, 1) + " callado y ya lo publica otro nodo";
}

}  // namespace

FrameResult failed(std::string_view reason, std::string what, bool waits) {
    FrameResult r;
    r.reason = reason;
    r.text = std::move(what);
    Access::waits(r, waits);
    return r;
}

std::string needs(std::string_view topic, std::size_t count) {
    return count != 0 ? "JointState[" + std::to_string(count) + "]" : topic == kTfTopic ? "FrameTransforms" : "Odometry, Pose o Transform";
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

History::Block History::block() const {   // sin ponerlo en ceros: solo se lee lo que se escribió
    const std::size_t n = mask_ + 1;
    Block b;
    b.times.reset(new std::int64_t[n]), b.orders.reset(new std::uint64_t[n]), b.values.reset(new double[n * width_]);
    return b;
}

void History::clear() {
    for (auto& b : blocks_) {
        if (b.times) spare_ = std::move(b);
    }
    head_ = shift_, count_ = 0;
    breaks_.clear();
    lost_.reset();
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
        if (((head_ & mask_) + count_) >> bits_ >= blocks_.size()) {   // más bloques: se mueven los punteros, no las muestras
            std::vector<Block> more(std::max<std::size_t>(4, 2 * blocks_.size()));
            for (std::size_t i = 0; i < blocks_.size(); ++i) more[i] = std::move(blocks_[((head_ >> bits_) + i) % blocks_.size()]);
            blocks_.swap(more);
            head_ &= mask_;
        }
        if (Block& b = blocks_[where(count_)]; !b.times) b = spare_.times ? std::move(spare_) : block();
        ++count_;
    }
    Block& b = blocks_[where(count_ - 1)];
    const std::size_t i = (head_ + count_ - 1) & mask_;
    b.times[i] = t;
    b.orders[i] = order;
    std::copy_n(v, width_, b.values.get() + i * width_);
    while (keep_ && count_ > 1) {
        if (time(1) > t - *keep_) {
            if (count_ <= kMaxSamples) break;
            lost_ = time(0);
        }
        pop();
    }
}

void History::pop() {
    const std::size_t old = where(0);
    head_ = (head_ + 1) % (blocks_.size() << bits_);
    --count_;
    if ((head_ & mask_) == 0) spare_ = std::move(blocks_[old]);
}

void History::shrink(std::size_t most) {
    if (count_ > most) lost_ = time(count_ - most - 1);
    while (count_ > most) pop();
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

std::string Feed::what() const { return name.empty() ? topic : text::show(name) + " en " + topic; }

void Feed::carry(Feed& was) {
    restarted = was.restarted;
    note = std::move(was.note), detail = std::move(was.detail), wrong = std::move(was.wrong), clock = was.clock;
    last = was.last, owner = was.owner, began = was.began, ahead = std::move(was.ahead);
    received = was.received, used = was.used, discarded = std::move(was.discarded);
    host = std::move(was.host), early = was.early, streak = was.streak;
    skew = was.skew, skew_err = was.skew_err, skew_who = std::move(was.skew_who), skew_cause = was.skew_cause;
    warning = std::move(was.warning);
    born = was.born, seen = was.seen, good = was.good, turns = std::move(was.turns);
}

void Feed::follow(Feed& was, std::uint64_t next) {
    restarted = was.restarted;   // lo de los demás topics sigue siendo de antes de eso
    if (was.count != count) return;
    carry(was);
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
    std::vector<Feed*> feeds;          // sus topics, y sus marcos de /tf
    std::vector<std::shared_ptr<Feed>> named;        // los de /tf que hay hasta llegar a uno de /frames
    std::uint64_t version = 0;         // Tf::version con la que se revisó (con el candado)
};

/// Un camino que se está armando.
struct Buffer::Draft {
    std::optional<Failure> error;
    std::vector<Step> up, down;
    std::vector<std::string> topics;
    std::vector<std::pair<std::string, std::string>> moved;   // los marcos que se mueven, y de qué topic sale cada uno
};

/// Los marcos que llegan por /tf. No dependen del árbol: siguen con uno nuevo.
struct Buffer::Tf {
    std::unique_ptr<Feed> topic;                     // vacío mientras ninguna consulta lo necesite
    std::map<std::string, std::shared_ptr<Feed>, std::less<>> frames;
    std::set<std::string, std::less<>> gone;         // los que dejaron de llegar
    std::uint64_t version = 0;                       // cambia si aparece o se va uno, o cambia de padre
    std::uint64_t born = 0;                          // cuántos han aparecido
    std::size_t total = 0;                           // cuántas muestras guardan entre todos
    std::int64_t swept = 0;                          // cuándo se buscaron los que ya no llegan
    std::set<std::string> topics;                    // los topics que piden los caminos con marcos de /tf
    std::map<std::string_view, std::set<std::string>> told;   // aviso → los marcos de los que ya se dijo
};

/// Un marco de /tf, y de cuáles cuelga hasta llegar a uno de /frames, `end`. Si no llega: por qué.
struct Buffer::Chain {
    std::vector<std::shared_ptr<Feed>> feeds;
    std::string end;                                 // con cycle o lost, dónde se quedó
    bool cycle = false, lost = false, gone = false;  // cuelga de sí mismo; no se sabe qué es; dejó de llegar
    std::string note, detail, wrong;                 // lo que se sabe de /tf, copiado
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
    std::map<std::pair<std::string, std::string>, std::shared_ptr<Plan>, Less> named;   // los que tienen marcos de /tf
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
    std::shared_ptr<const Plan> own = {};            // si tiene marcos de /tf, lo mantiene vivo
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
    bool broke = false, lost = false;                // lost: en /tf ya no cabía lo de antes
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
        if (ahead == nullptr) return restarted->what() + " volvió a empezar";
        return restarted->what() + ", que se empezó a escuchar después, trae una hora de antes que la de " + ahead->what();
    }
};

Buffer::Buffer(std::optional<std::int64_t> keep, Say say, std::function<void()> on_topics, bool recorded, bool tf)
    : keep_(keep), recorded_(recorded), say_(std::move(say)), on_topics_(std::move(on_topics)),
      tf_(tf ? std::make_unique<Tf>() : nullptr) {}

Buffer::~Buffer() = default;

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
    try {
        return draft(state.tree.path(pair.first, pair.second));
    } catch (const FrameError& e) {
        Draft out;
        out.error.emplace(fixed_reason(e.reason), e.text);
        return out;
    }
}

Buffer::Draft Buffer::draft(const Path& p) {
    Draft out;
    {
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
    }
    return out;
}

/// El topic con TODOS los marcos que mueve, no solo los del camino: el mensaje ya llega entero, y así otra consulta que
/// use otra articulación encuentra su historial.
std::unique_ptr<Feed> Buffer::new_feed(const State& state, const std::string& topic) const {
    const auto& movers = state.movers.find(topic)->second;
    auto feed = std::make_unique<Feed>();
    feed->topic = feed->key = topic;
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

bool Buffer::listen(State& state, const std::vector<std::string>& topics) {
    std::vector<std::string> missing;
    {
        std::lock_guard lock(mu_);
        std::copy_if(topics.begin(), topics.end(), std::back_inserter(missing),
                     [&](const auto& topic) { return state.feed(topic) == nullptr && state.movers.contains(topic); });
    }
    std::vector<std::unique_ptr<Feed>> made;   // hacerlos tarda: va sin el candado
    for (const auto& topic : missing) made.push_back(new_feed(state, topic));
    std::lock_guard lock(mu_);
    const std::size_t known = state.feeds.size();
    for (auto& feed : made) {
        if (state.by_topic.emplace(feed->topic, feed.get()).second) state.feeds.push_back(std::move(feed));
    }
    return state.feeds.size() > known;
}

void Buffer::link(State& state, const Pair& pair, Draft& draft) {
    Plan plan;
    for (const auto& topic : draft.topics) plan.feeds.push_back(state.feed(topic));
    for (const auto& [frame, topic] : draft.moved) {
        const auto& tracks = state.feed(topic)->by_name;
        const auto it = tracks.find(frame);
        if (it == tracks.end()) {
            draft.error.emplace(mixed(frame));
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
        std::vector<std::string> topics;
        {
            std::lock_guard lock(mu_);
            pairs = pairs_;
            if (tf_) topics.assign(tf_->topics.begin(), tf_->topics.end());
        }
        for (const auto& pair : pairs) {
            if (!done.insert(pair).second || (tf_ && !(next->tree.has(pair.first) && next->tree.has(pair.second)))) continue;
            Draft d = draft(*next, pair);
            listen(*next, d.topics);
            link(*next, pair, d);
        }
        listen(*next, topics);
        std::lock_guard lock(mu_);
        // Si no, alguien pidió otro camino en medio (y ninguno se quita).
        ready = pairs_.size() <= done.size() && (!tf_ || tf_->topics.size() <= topics.size());
        if (!ready) continue;
        for (auto& feed : next->feeds) {
            if (Feed* was = state_ ? state_->feed(feed->topic) : nullptr) feed->follow(*was, order_ + 1);
        }
        state_.swap(next);
        if (!tf_) continue;
        for (const auto& name : tf_names()) {
            if (!state_->tree.has(name)) continue;
            forget(name);   // ahora lo dice /frames
            tf_->gone.erase(name);
        }
    }
    if (on_topics_) on_topics_();
}

// --- Los caminos con marcos de /tf ------------------------------------------------------------------------------

std::vector<std::string> Buffer::tf_names() const {
    std::vector<std::pair<std::uint64_t, std::string>> all;
    for (const auto& [name, feed] : tf_->frames) all.emplace_back(feed->born, name);
    std::sort(all.begin(), all.end());
    std::vector<std::string> out;
    for (auto& [born, name] : all) out.push_back(std::move(name));
    return out;
}

bool Buffer::late(std::int64_t at, std::optional<std::int64_t> mono) const {
    return keep_ && mono && magnitude(*mono - at) >= kHistoryNs;
}

void Buffer::forget(const std::string& name) {
    const auto it = tf_->frames.find(name);
    tf_->total -= it->second->sources[0]->history.size();
    if (tf_->gone.size() >= kListMax) tf_->gone.clear();
    tf_->gone.insert(name);
    ++tf_->version;
    tf_->frames.erase(it);
}

std::shared_ptr<const Buffer::Plan> Buffer::named_plan(State& state, std::string_view source, std::string_view target,
                                                       std::optional<std::int64_t> mono) {
    const auto it = state.named.find(std::pair{source, target});
    if (it == state.named.end()) return nullptr;
    Plan& plan = *it->second;
    for (const auto& f : plan.named) {
        if (plan.version != tf_->version) {   // cambió alguno: ¿uno de estos?
            const auto now = tf_->frames.find(f->name);
            if (now == tf_->frames.end() || now->second != f) return nullptr;
        }
        if (late(f->seen, mono)) return nullptr;
    }
    for (const auto& f : plan.named) {
        if (History& h = f->sources[0]->history; h.size() > 0 && late(f->good, mono)) {   // sigue llegando, pero nada que sirva
            tf_->total -= h.size();
            h.clear();
        }
    }
    plan.version = tf_->version;
    return it->second;
}

Buffer::Chain Buffer::chain(const State& state, const std::string& name, std::optional<std::int64_t> mono) {
    Chain out;
    for (out.end = name; !state.tree.has(out.end); out.end = out.feeds.back()->own->parent) {
        out.cycle = std::any_of(out.feeds.begin(), out.feeds.end(), [&](const auto& f) { return f->name == out.end; });
        if (out.cycle) return out;
        auto it = tf_->frames.find(out.end);
        if (it != tf_->frames.end() && late(it->second->seen, mono)) forget(out.end), it = tf_->frames.end();
        if (it == tf_->frames.end()) {
            const Feed& f = *tf_->topic;
            out.lost = true, out.gone = tf_->gone.contains(out.end);
            out.note = f.note, out.detail = f.detail, out.wrong = f.wrong;
            return out;
        }
        out.feeds.push_back(it->second);
    }
    return out;
}

/// El nombre parecido, para el final de una frase; y para el medio.
std::array<std::string, 2> suggestion(const Tree& tree, const std::string& name, const std::vector<std::string>& names) {
    const std::string near = tree.meant(name, names);
    if (near.empty()) return {"", ". "};
    return {". " + near, ". " + near + (near.ends_with('?') ? " " : ". ")};
}

/// Por qué no llega. `names`: los marcos de /tf que hay.
Buffer::Failure Buffer::broken(const State& state, const Chain& chain, const std::vector<std::string>& names) {
    const std::string name = "'" + text::show(chain.end) + "'";
    const std::string below = chain.feeds.empty() ? "" : "'" + text::show(chain.feeds[0]->name) + "'";   // el que se pidió
    if (chain.cycle) {
        return {kNoPath, below + ", que llega por /tf, no cuelga de ningún marco de /frames: " + name +
                             " cuelga de sí mismo (un ciclo). Revisa a quien lo publica"};
    }
    const auto [near, then] = suggestion(state.tree, chain.end, names);
    std::string who = below.empty() ? name : below + " llega por /tf y cuelga de " + name + ", que";
    if (chain.gone) {
        who += " no está en /frames, y hace más de 10 s que no llega por /tf";
        if (below.empty()) return {kUnknownFrame, who + ": quien lo publica dejó de verlo, o se detuvo"};
    } else if (chain.note == "new") {
        return {kNoData, who + " no está en /frames" + then + "Acabo de empezar a escuchar /tf, por si llega por ahí" + str(kWaitNew)};
    } else if (chain.note == "error") {
        return {kNoData, who + " no está en /frames, y no puedo escuchar /tf, por donde podría llegar: " + chain.detail};
    } else if (chain.note == "missing") {
        who += " no está en /frames, y la grabación no trae /tf";
    } else {
        who += " no está en /frames ni llega por /tf" +
               (chain.wrong.empty() ? "" : ", que trae " + chain.wrong + " y ahí va " + needs(kTfTopic, 0));
    }
    if (!below.empty()) {
        return {kNoPath, who + ". Todo lo de /tf tiene que colgar, directo o por otros de /tf, de un marco de /frames" + near};
    }
    return {kUnknownFrame, who + (near.empty() ? ". " + state.tree.names() : near)};
}

bool Buffer::prepare(const std::shared_ptr<State>& state, const Pair& pair, std::optional<std::int64_t> mono, Why& why) {
    const Tree& tree = state->tree;
    const auto fail = [&](Failure failure) {
        why.kind = Why::Kind::Path;
        why.error = std::make_shared<const Failure>(std::move(failure));
        return false;
    };
    try {
        std::vector<std::string> topics;   // lo que mueve al que sí está, aunque del otro no se sepa nada
        for (const auto& name : {pair.first, pair.second}) {
            if (!tree.has(name)) continue;
            for (const msgs::Frame* f : tree.ancestry(name)) {
                if (f->kind == msgs::FrameKind::FIXED) continue;
                try {
                    topics.push_back(tree.topic_of(*f));
                } catch (const FrameError&) {   // lo dirá el camino
                }
            }
        }
        bool opened = false;
        {
            std::lock_guard lock(mu_);
            if (state != state_) return true;   // llegó otro árbol: quien llama vuelve a empezar
            if (!tf_->topic) {
                tf_->topic = std::make_unique<Feed>();
                tf_->topic->topic = tf_->topic->key = kTfTopic;
                opened = true;
            }
            tf_->topics.insert(topics.begin(), topics.end());
        }
        if (opened && !recorded_ && say_) {
            const std::string& name = tree.has(pair.first) ? pair.second : pair.first;
            say_(kTfNotice, "'" + text::show(name) + "' no está en /frames" + suggestion(tree, name, {})[1] +
                                    "Desde ahora escucho también /tf, por si llega por ahí");
        }
        if ((listen(*state, topics) || opened) && on_topics_) on_topics_();   // (una grabación lo lee ahí)

        std::array<Chain, 2> chains;
        std::vector<std::string> names;
        {
            std::lock_guard lock(mu_);
            if (state != state_) return true;
            chains[0] = chain(*state, pair.first, mono);
            if (!chains[0].lost && !chains[0].cycle) chains[1] = chain(*state, pair.second, mono);
            if (chains[0].lost || chains[1].lost) names = tf_names();
        }
        std::array<std::vector<const msgs::Frame*>, 2> lists;
        for (std::size_t i = 0; i < 2; ++i) {
            if (chains[i].lost || chains[i].cycle) return fail(broken(*state, chains[i], names));
            for (const auto& f : chains[i].feeds) lists[i].push_back(f->own.get());
            const auto rest = tree.ancestry(chains[i].end);
            lists[i].insert(lists[i].end(), rest.begin(), rest.end());
        }
        Draft d = draft(tree.between(pair.first, pair.second, std::move(lists[0]), std::move(lists[1])));
        if (d.error) return fail(std::move(*d.error));
        const bool more = listen(*state, d.topics);
        {
            std::lock_guard lock(mu_);
            if (state != state_) return true;
            auto plan = std::make_shared<Plan>();
            plan->up = std::move(d.up), plan->down = std::move(d.down), plan->version = tf_->version;
            for (auto& c : chains) {
                for (auto& f : c.feeds) {
                    const auto it = tf_->frames.find(f->name);
                    if (it == tf_->frames.end() || it->second != f) return true;   // cambió en medio
                    plan->named.push_back(std::move(f));
                }
            }
            for (const auto& [frame, topic] : d.moved) {
                Feed* const feed = tree.has(frame) ? state->feed(topic) : tf_->frames.find(frame)->second.get();
                const auto& tracks = feed->by_name;
                const auto it = tracks.find(frame);
                if (it == tracks.end()) return fail(mixed(frame));
                plan->tracks.push_back(it->second);
                if (std::find(plan->feeds.begin(), plan->feeds.end(), feed) == plan->feeds.end()) plan->feeds.push_back(feed);
                if (feed->name.empty()) tf_->topics.insert(topic);
            }
            if (state->named.size() >= kTfPlans) state->named.clear();
            state->named.insert_or_assign(pair, std::move(plan));
        }
        if (more && on_topics_) on_topics_();
        return true;
    } catch (const FrameError& e) {
        return fail({fixed_reason(e.reason), e.text});
    }
}

// --- Lo que llega -----------------------------------------------------------------------------------------------

Feed* Buffer::find(std::string_view topic) const {
    if (tf_ && topic == kTfTopic) return tf_->topic.get();
    return state_ ? state_->feed(topic) : nullptr;
}

/// De quién es cada cosa: los topics de /frames, y cada marco de /tf.
std::vector<Feed*> Buffer::everyone() const {
    std::vector<Feed*> out;
    if (state_) {
        for (const auto& f : state_->feeds) out.push_back(f.get());
    }
    if (tf_) {
        for (const auto& [name, f] : tf_->frames) out.push_back(f.get());
    }
    return out;
}

std::vector<std::string> Buffer::topics() const {
    std::lock_guard lock(mu_);
    std::vector<std::string> out;
    if (state_) {
        for (const auto& f : state_->feeds) out.push_back(f->topic);
    }
    if (tf_ && tf_->topic) out.push_back(tf_->topic->topic);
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
    if (tf_ && tf_->topic) out.push_back({tf_->topic->topic, tf_names(), tf_->topic->received, tf_->topic->used, tf_->topic->discarded});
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

/// Los marcos de /tf se cuentan juntos.
void Buffer::count(Feed& feed, const char* why, std::uint64_t n) { (feed.name.empty() ? feed : *tf_->topic).discarded[why] += n; }

template <class Text>
void Buffer::notice(const Feed& feed, const char* why, Notices& notices, Text what) {
    if (!feed.name.empty()) return tell(why, feed.name, notices, what);
    if (const std::string key = feed.topic + "\n" + why; told_.first(key)) notices.list.emplace_back(key, "⚠ " + what());
}

/// Los avisos de kTfNotices marcos de /tf por motivo: quien inventa nombres no se lleva los de los demás.
template <class Text>
void Buffer::tell(const char* why, const std::string& name, Notices& notices, Text what) {
    auto& told = tf_->told[why];
    if (told.size() >= kTfNotices || !told.insert(name).second) return;
    notices.list.emplace_back("tf\n" + std::string(why) + "\n" + name,
                              "⚠ " + what() + (told.size() == kTfNotices ? " Si hay más marcos así, ya no los digo." : ""));
}

template <class Text>
bool Buffer::discard(Feed& feed, const char* why, Notices& notices, Text what, const char* then) {
    count(feed, why);
    notice(feed, why, notices, [&] { return what() + ": " + then + "." + str(kCounted); });
    return false;
}

/// ¿Es del dueño del topic? Que otro hable una vez puede ser un nodo que se reinició; que se alternen, no.
bool Buffer::mine(Feed& feed, std::uint64_t source, std::int64_t now, std::int64_t real, bool back, Notices& notices) {
    Owner& owner = feed.owner;
    const bool rival = owner.rival;
    const std::int64_t silent = std::abs(owner.silent(real));
    switch (owner.takes(source, now, real, back)) {
        case Owner::Take::Other:
            count(feed, "OTHER_SOURCE");
            if (owner.quiet != 0) {
                notice(feed, "callado", notices, [&] {
                    return quiet_text(feed, owner.quiet) + ". Si no vuelve, en un momento uso al otro y vacío el historial de " + feed.moves();
                });
            }
            return false;
        case Owner::Take::Changed:
            for (auto& s : feed.sources) s->history.new_owner();
            if (keep_) {
                feed.last.reset();
            } else if (feed.last) {
                ++*feed.last;   // la misma hora, ya no
                newest_ = std::max(newest_.value_or(*feed.last), *feed.last);
            }
            notice(feed, "dueño", notices, [&] {
                return "quien publicaba " + feed.what() + " calló " + seconds(silent, 1) + " y ahora lo publica otro: " +
                       (keep_ ? "vacié el historial de " : "no uno lo de los dos en ") + feed.moves();
            });
            return true;
        case Owner::Take::Mine: break;
    }
    if (rival) {
        owner.rival = false;
        notice(feed, "dos", notices, [&] {
            const bool named = !feed.name.empty();
            return "dos nodos publican " + feed.what() + (named ? "" : ", de donde sale " + feed.moves()) +
                   ": uso el primero que llegó y tiro lo del otro. Un marco, un dueño: " +
                   (named ? "quita uno, o dales nombres distintos." : "deja uno, o declara un [[mux]] en ese topic.") + str(kCounted);
        });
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
        return enter(feed, t, {t, clock, source, now, real, from}, notices) && put(feed, t, notices);
    }();
    notices.send(say_);
    return entered;
}

bool Buffer::enter(Feed& feed, std::int64_t t, const Header& h, Notices& notices) {
    const auto& [sent, clock, source, now, real, from] = h;
    if (clock != clock_) {
        if (feed.owner.speaks(source, now, real)) {   // lo de otro nodo no cambia lo que se sabe del dueño
            count(feed, "OTHER_CLOCK");
            notice(feed, "intruso", notices, [&] {
                return other_clock(feed.what(), h.clock, clock_, "de otro nodo, ") + ": no uso esos datos, y lo del primero sigue valiendo." +
                       str(kCounted);
            });
            return false;
        }
        feed.clock = clock, feed.seen = now;
        return discard(feed, "OTHER_CLOCK", notices, [&] { return other_clock(feed.what(), h.clock, clock_); });
    }
    if (t > sent + kRestartNs) {   // con esa hora no se sabría ni si volvió a empezar
        if (feed.owner.speaks(source, now, real)) {
            count(feed, "OTHER_SOURCE");
            return false;
        }
        feed.seen = now;
        const std::string after = seconds(t - sent, 1) + " después de la hora a la que se mandó";
        for (auto& s : feed.sources) s->bad = "su timestamp es de " + after, s->bad_order = order_;
        return discard(feed, "BAD_SAMPLE", notices,
                       [&] { return feed.what() + " trae un timestamp de " + after + ", y nada se mide antes de que pase"; });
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
            feed.ahead = who_is_ahead(t);
        }
    }
    if (feed.last && t < *feed.last) {
        const std::int64_t gap = *feed.last - t;
        if (gap <= kRestartNs) {
            return discard(feed, "OUT_OF_ORDER", notices, [&] {
                return feed.what() + " trae muestras en desorden (una de " + seconds(gap, digits(gap)) + " antes que la última)";
            });
        }
        for (auto& s : feed.sources) s->history.clear();
        notice(feed, "reinicio", notices, [&] {
            return feed.what() + " retrocedió " + seconds(gap) + ": se reinició quien lo publica. Vacié el historial de " + feed.moves() +
                   ", y con eso solo uso lo que los demás topics manden desde ahora";
        });
    }
    feed.last = t, feed.seen = now;
    newest_ = std::max(newest_.value_or(t), t);
    return true;
}

/// Los que ya van por una hora de más de kRestartNs después de `t` (vacío: nadie). No cuentan los que llegaron en el mismo mensaje.
std::shared_ptr<const Feed::Keys> Buffer::who_is_ahead(std::int64_t t) {
    if (!newest_ || *newest_ <= t + kRestartNs) return nullptr;
    if (ahead_.order != order_ || ahead_.t != t) {   // en un mensaje de /tf, casi todos traen la misma hora
        Feed::Keys keys;
        newest_.reset();
        for (const Feed* f : everyone()) {
            if (!f->last) continue;
            newest_ = std::max(newest_.value_or(*f->last), *f->last);
            if (*f->last > t + kRestartNs && f->began != order_) keys.insert(f->key);
        }
        ahead_ = {order_, t, keys.empty() ? nullptr : std::make_shared<const Feed::Keys>(std::move(keys))};
    }
    return ahead_.keys;
}

// --- Los marcos que llegan por /tf ------------------------------------------------------------------------------

bool Buffer::add_tf(std::int64_t t, int clock, std::uint64_t source, std::span<const msgs::FrameTransform> transforms,
                    std::int64_t now, std::int64_t real, const Arrival& from) {
    const Header h{sane(t), clock, source, sane(now), sane(real), from};
    const std::size_t more = transforms.size() > kListMax ? transforms.size() - kListMax : 0;
    std::vector<const msgs::FrameTransform*> last;   // si viene dos veces en el mismo mensaje, vale la última
    std::vector<std::pair<const msgs::FrameTransform*, const msgs::FrameTransform*>> twice;   // con dos padres: antes y después
    std::unordered_map<std::string_view, std::size_t> where;
    for (const auto& x : transforms.first(transforms.size() - more)) {
        const auto [it, first] = where.emplace(x.child_frame_id, last.size());
        if (first) {
            last.push_back(&x);
            continue;
        }
        if (last[it->second]->parent_frame_id != x.parent_frame_id) twice.emplace_back(last[it->second], &x);
        last[it->second] = &x;
    }
    Notices notices;
    std::uint64_t used = 0;
    {
        std::lock_guard lock(mu_);
        if (!tf_ || !tf_->topic) return false;
        ++order_;
        tf_->topic->wrong.clear();
        if (keep_ && magnitude(h.now - tf_->swept) >= kSec) sweep(h.now);
        for (const auto& [was, x] : twice) {
            tell("dos padres", x->child_frame_id, notices, [&, &one = *x] {
                return "/tf trae el marco '" + text::show(one.child_frame_id) + "' con dos padres en el mismo mensaje: vale el último, '" +
                       text::show(one.parent_frame_id) + "'.";
            });
        }
        for (const auto* x : last) used += add_one(*x, h, notices) ? 1U : 0U;
        if (more > 0) full(more, notices);
        tf_->topic->received += last.size() + more;
        tf_->topic->used += used;
        if (keep_ && tf_->total > kTfSamples) shrink();
    }
    notices.send(say_);
    return used > 0;
}

namespace {

/// Un marco de /tf, sin nada todavía.
std::shared_ptr<Feed> named_feed(const std::string& name, const std::string& parent, std::optional<std::int64_t> keep) {
    auto frame = std::make_unique<msgs::Frame>();
    frame->name = name, frame->parent = parent, frame->kind = msgs::FrameKind::TOPIC, frame->topic = kTfTopic;
    auto feed = std::make_shared<Feed>();
    feed->topic = kTfTopic, feed->name = name, feed->key = feed->topic + "\n" + name;
    feed->own = std::move(frame);
    feed->sources.push_back(std::unique_ptr<Source>(new Source{0, History(7, keep, 0, kTfBits), {}}));
    feed->tracks.push_back({feed->own.get(), 0, 0, 0, feed.get(), feed->sources[0].get()});
    feed->by_name.emplace(feed->own->name, &feed->tracks[0]);
    return feed;
}

}  // namespace

bool Buffer::add_one(const msgs::FrameTransform& x, const Header& h, Notices& notices) {
    const std::string &name = x.child_frame_id, &parent = x.parent_frame_id;
    const auto refuse = [&](const char* why, const char* counted, const std::string& what) {
        count(*tf_->topic, counted);
        tell(why, name, notices, [&] { return "/tf trae " + what + "." + str(kCounted); });
        return false;
    };
    if (state_->tree.has(name)) {
        return refuse("declarado", "OTHER_SOURCE", "el marco '" + text::show(name) + "', que ya está en /frames: vale el de /frames, y el de "
                                                   "/tf no lo uso (un marco, un dueño). Ponle otro nombre, o quita su [[frame]] de robot.toml");
    }
    auto it = tf_->frames.find(name);
    if (it != tf_->frames.end() && late(it->second->seen, h.now)) forget(name), it = tf_->frames.end();
    const bool fresh = it == tf_->frames.end();
    if (fresh) {
        if (const std::string problem = text::name_problem(name); !problem.empty()) {
            return refuse("nombre", "BAD_SAMPLE", "un marco que no uso" + text::clip(": " + problem, 400));
        }
    }
    if (fresh || parent != it->second->own->parent) {
        if (const std::string problem = text::name_problem(parent); !problem.empty()) {
            return refuse("nombre", "BAD_SAMPLE", "el marco '" + text::show(name) + "', y no lo uso por su padre" + text::clip(": " + problem, 400));
        }
    }
    std::shared_ptr<Feed> feed;
    if (fresh) {
        if (tf_->frames.size() >= kListMax) sweep(h.now);
        if (tf_->frames.size() >= kListMax) return full(1, notices);
        feed = named_feed(name, parent, keep_);
        feed->born = ++tf_->born, feed->seen = feed->good = h.now;
    } else {
        feed = it->second;
    }
    const std::size_t before = feed->sources[0]->history.size();
    std::int64_t t = sane(x.timestamp);
    if (t <= 0) {
        tell("t-cero", name, notices, [&] {
            return "/tf trae el marco '" + text::show(name) + "' con timestamp = " + std::to_string(x.timestamp) +
                   ", o sea sin hora: uso la de su mensaje. Llénalo con la hora a la que se midió (node.now(), si es de ahora).";
        });
        t = h.t;
    }
    bool used = enter(*feed, t, h, notices);
    if (used) {
        try {
            const auto [p, q] = rigid(x.translation, x.rotation);
            const std::array<double, 7> v{p[0], p[1], p[2], q[0], q[1], q[2], q[3]};
            if (parent != feed->own->parent) feed = new_parent(feed, parent, t, h.now, notices);
            feed->sources[0]->bad.clear();
            feed->sources[0]->history.add(t, v.data(), order_);
            feed->good = h.now;
        } catch (const BadSample& e) {
            feed->sources[0]->bad = e.what(), feed->sources[0]->bad_order = order_;
            used = discard(*feed, "BAD_SAMPLE", notices, [&] { return feed->what() + " trae una pose que no sirve (" + e.what() + ")"; });
        }
    }
    tf_->total += feed->sources[0]->history.size() - before;
    if (fresh) {
        tf_->frames.emplace(name, std::move(feed));
        if (const auto gone = tf_->gone.find(name); gone != tf_->gone.end()) tf_->gone.erase(gone);
        ++tf_->version;
    }
    return used;
}

/// Cambió de padre: su historial vuelve a empezar. Es otro Feed: quien consulta con el camino de antes no los revuelve.
std::shared_ptr<Feed> Buffer::new_parent(const std::shared_ptr<Feed>& was, const std::string& parent, std::int64_t t, std::int64_t now,
                                         Notices& notices) {
    auto feed = named_feed(was->name, parent, keep_);
    const std::string& old = feed->was_parent = was->own->parent;
    feed->parent_since = t;
    feed->carry(*was);
    std::erase_if(feed->turns, [&](std::int64_t x) { return magnitude(now - x) >= kHistoryNs; });
    if (feed->turns.size() > 2) feed->turns.erase(feed->turns.begin(), feed->turns.end() - 2);
    feed->turns.push_back(now);
    if (recorded_) {
        tell("padre", feed->name, notices, [&] {
            return "en la grabación, " + feed->what() + " cambia de padre, de '" + text::show(old) + "' a '" + text::show(parent) +
                   "': vale el último, y lo de antes del cambio no se puede consultar.";
        });
    } else if (feed->turns.size() == 3) {   // va y viene: no es algo que el robot tomó y soltó
        tell("padre", feed->name, notices, [&] {
            return feed->what() + " cambia de padre a cada rato, entre '" + text::show(old) + "' y '" + text::show(parent) +
                   "', y cada vez se vacía su historial. Un marco cuelga de uno solo: publícalo siempre desde el mismo.";
        });
    }
    ++tf_->version;
    if (const auto it = tf_->frames.find(feed->name); it != tf_->frames.end()) it->second = feed;
    return feed;
}

/// Olvida los que ya no llegan.
void Buffer::sweep(std::int64_t now) {
    tf_->swept = now;
    std::vector<std::string> gone;
    for (const auto& [name, f] : tf_->frames) {
        if (late(f->seen, now)) gone.push_back(name);
    }
    for (const auto& name : gone) forget(name);
}

bool Buffer::full(std::size_t n, Notices& notices) {
    count(*tf_->topic, "TOO_MANY", n);
    if (const std::string key = "tf\nlleno"; told_.first(key)) {
        notices.list.emplace_back(key, "⚠ /tf trae más de " + std::to_string(kListMax) + " marcos a la vez: no uso los que pasan de ahí. ¿Un "
                                       "nodo inventa un nombre nuevo en cada mensaje?" + str(kCounted));
    }
    return false;
}

/// Ya no caben: recorta lo más viejo de los que más tienen, todos hasta el mismo largo. Deja un hueco, para no hacerlo en cada
/// muestra.
void Buffer::shrink() {
    std::vector<std::size_t> sizes;
    for (const auto& [name, f] : tf_->frames) sizes.push_back(f->sources[0]->history.size());
    std::sort(sizes.begin(), sizes.end());
    std::size_t left = kTfSamples - kTfSamples / 16;
    for (std::size_t i = 0; i < sizes.size(); ++i) {
        const std::size_t rest = sizes.size() - i;
        if (sizes[i] * rest > left) {
            for (const auto& [name, f] : tf_->frames) f->sources[0]->history.shrink(std::max<std::size_t>(1, left / rest));
            break;
        }
        left -= sizes[i];
    }
    tf_->total = 0;
    for (const auto& [name, f] : tf_->frames) tf_->total += f->sources[0]->history.size();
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
    const auto all = everyone();
    return std::any_of(all.begin(), all.end(), [](const Feed* f) { return !is_here(f->host); });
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
        auto all = everyone();   // en orden: de los topics de una computadora, el aviso nombra el primero
        std::sort(all.begin(), all.end(), [](const Feed* a, const Feed* b) { return a->topic != b->topic ? a->topic < b->topic : a->name < b->name; });
        std::set<std::string, std::less<>> skewed;
        for (const Feed* f : all) {   // sin medida, como estaba
            const MachineClock* const r = measured(f->host);
            const bool was = skewed_.contains(f->host);
            if (r != nullptr ? magnitude(*r->ahead) > (was ? kClockGoodNs - 1 : kClockBadNs) : was) skewed.insert(f->host);
        }
        skewed_ = std::move(skewed);
        std::set<std::string, std::less<>> wrong = skewed_;
        for (Feed* const f : all) {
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
    const std::string wrong = "las poses que salen de " + feed.what() + " no son del instante que dicen";
    const std::string check = "evisa la hora de las dos (Linux/Raspberry Pi: chrony; Windows: w32tm /resync)";
    std::string what;
    if (skewed) {
        what = feed.what() + " viene de " + r->name + ", y su reloj va " + duration(feed.skew) +
               (feed.skew > 0 ? " adelantado" : " atrasado") + " respecto al de esta computadora (±" + duration(r->err) + "): " + wrong +
               ". No se sabe cuál de los dos relojes está mal: r" + check;
    } else {
        const std::string then = "revisa su t_data, que es la hora de Agmen a la que se midió";
        what = feed.what() + " llega " + duration(feed.early.by) + " antes de la hora que trae, y nada se mide antes de que pase: " + wrong + ". ";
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
            const std::string moves = feed->moves();
            return feed->topic + (moves.empty() ? "" : ", de donde sale " + moves + ",") + " trae " + name + " y ahí va " +
                   needs(feed->topic, feed->count);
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

bool Buffer::ask(std::span<Leg> legs, std::optional<std::int64_t> now, std::int64_t real, std::optional<std::int64_t> mono, Why& why) {
    for (;;) {
        std::shared_ptr<State> state;
        const Leg* missing = nullptr;
        bool named = false;   // ¿es de los que tienen marcos de /tf?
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
                    named = tf_ && !(state->tree.has(leg.source) && state->tree.has(leg.target));
                    if (named) leg.own = named_plan(*state, leg.source, leg.target, mono);
                    if (named && leg.own) {
                        leg.plan = leg.own.get();
                        continue;
                    }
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
        if (named) {
            if (!prepare(state, pair, mono, why)) return false;
            continue;
        }
        Draft d = draft(*state, pair);
        const bool more = listen(*state, d.topics);
        {
            std::lock_guard lock(mu_);   // (si en medio llegó otro árbol, la vuelta que sigue lo arma en ese)
            if (!state->plans.contains(pair)) link(*state, pair, d);
            if (!state->plans.find(pair)->second.error) pairs_.insert(pair);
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
            if (!feed->ahead || feed->began <= restart) continue;
            for (const Leg& other : legs) {
                const auto& feeds = other.plan->feeds;
                const auto it = std::find_if(feeds.begin(), feeds.end(),
                                             [&](const Feed* f) { return feed->ahead->contains(f->key); });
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
            why.lost = !why.feed->name.empty() && h.lost() && *h.lost() >= last - *keep_;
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
                           std::int64_t real, std::optional<std::int64_t> mono) {
    if (now) now = sane(*now);
    mono = mono ? sane(*mono) : now;
    Leg leg{source, target, at};
    Why why;
    if (!ask({&leg, 1}, now, sane(real), mono, why)) return explain(why, now);
    const Snap* next = snaps().data();
    const Rigid up = climb(leg.plan->up, next);
    const bool alone = leg.plan->down.empty();
    return answer(alone ? up : compose(inverse(climb(leg.plan->down, next)), up), leg.age, leg.held, std::move(why.warning));
}

FrameResult Buffer::lookup_two(std::string_view source, Instant source_at, std::string_view target, Instant target_at,
                               std::string_view fixed, std::optional<std::int64_t> now, std::int64_t real, std::optional<std::int64_t> mono) {
    if (now) now = sane(*now);
    mono = mono ? sane(*mono) : now;
    std::array<Leg, 2> legs{Leg{source, fixed, source_at}, Leg{fixed, target, target_at}};
    Why why;
    if (!ask(legs, now, sane(real), mono, why)) return explain(why, now);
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

bool Buffer::decided(std::string_view source, std::string_view target, Instant at, std::optional<std::int64_t> mono) {
    Leg leg{source, target, at};
    Why why;
    return ask({&leg, 1}, std::nullopt, 0, mono ? std::optional(sane(*mono)) : mono, why) || !why.waits();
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
            r = failed(kNoData, "quien publica " + why.feed->what() + (why.feed->name.empty() ? ", de donde sale " + why.feed->moves() + "," : "") +
                                    " calló, y otro nodo lo publica con una hora de antes: parece que volvió a empezar. "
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
        return failed(kOtherClock, other_clock(why.feed->what(), *why.clock, why.ours) +
                                       (recorded_ ? "" : ". Con agmen run, todos los nodos usan el mismo"));
    }
    if (!why.wrong.empty()) {
        return failed(kNoData, topic + ", de donde sale " + name + ", trae " + why.wrong + " y ahí va " + needs(topic, why.feed->count));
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
        return failed(kNoData, "no hay nada de " + topic + ", de donde sale " + name + ": " + quiet_text(*why.feed, why.quiet));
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
    const std::string topic = why.feed->what(), &name = why.track->frame->name;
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
    if (why.track->frame->kind == msgs::FrameKind::TOPIC && why.feed->name.empty() && gap <= kHistoryNs) {
        out += ". Si cambia despacio, ponle hold_ms = " + std::to_string((gap + 999'999) / 1'000'000) + " o más en su [[frame]]";
    }
    return failed(kNoData, std::move(out));
}

FrameResult Buffer::too_old(const Why& why, std::optional<std::int64_t> now) const {
    const Feed& feed = *why.feed;
    const std::string topic = feed.what();
    const std::string kept = keep_ ? "solo se guardan " + text::general(static_cast<double>(*keep_) / 1e9) + " s" : "";
    const int d = digits(why.first - why.at);
    const std::string what = why.slowest == nullptr ? "pediste t = " + seconds(why.at, d)
                                                    : "lo último que todos pueden contestar es t = " + seconds(why.at, d) + ", por " +
                                                          why.slowest->what() + ",";
    if (why.restarted != nullptr) {   // nadie dejó de llegar
        return failed(kTooOld, what + " y de " + topic + " solo sirve lo que hay desde t = " + seconds(why.first, d) +
                                   ": lo de antes ya no, porque " + why.who() + ". Pregunta otra vez en un momento");
    }
    if (!feed.was_parent.empty() && why.first == feed.parent_since) {
        return failed(kTooOld, what + " y " + topic + " cuelga de '" + text::show(feed.own->parent) + "' desde t = " + seconds(why.first, d) +
                                   "; antes, de '" + text::show(feed.was_parent) + "'. No se une lo de un padre con lo del otro: solo sirve "
                                   "lo de después del cambio");
    }
    if (why.lost) {
        return failed(kTooOld, what + " y de " + topic + " solo tengo " + seconds(why.last - why.first, 1) + ", desde t = " +
                                   seconds(why.first, d) + ": llegan tantas muestras por /tf que no caben " +
                                   text::general(static_cast<double>(*keep_) / 1e9) + " s. Publica menos marcos, o a menos Hz");
    }
    if (why.slowest != nullptr) {
        const std::string slow = why.slowest->what();
        if (keep_ && why.at >= why.last - *keep_) {   // quizá nadie dejó de llegar
            return failed(kTooOld, what + " y lo primero que tengo de " + topic + " es de " + seconds(why.first, d) +
                                       ". Al empezar es normal: pregunta otra vez en un momento. Si sigue igual, " + slow +
                                       " dejó de llegar: revisa a quien lo publica");
        }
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
                             why.feed->what() + " es de " + seconds(why.last, d) + (notes.empty() ? "" : " (" + notes + ")");
    if (recorded_) return failed(kNotYet, text + ". La grabación no trae más");
    if (!why.wrong.empty() || !why.bad.empty()) {
        return failed(kNotYet, text + ". Lo que llegó después no sirve: " +
                                   (!why.bad.empty() ? why.bad : "es " + why.wrong + ", y ahí va " + needs(why.feed->topic, why.feed->count)));
    }
    if (why.quiet != 0) {
        return failed(kNotYet, text + "; " + quiet_text(*why.feed, why.quiet) + ". Si el primero no vuelve, uso al otro");
    }
    const double silence = now ? static_cast<double>(*now - why.last) : 0.0;
    if (now && silence > std::max({static_cast<double>(kStoppedNs), why.hz > 0 ? 5e9 / why.hz : 0.0,
                                   static_cast<double>(why.track->hold)})) {
        // De verdad: la hora de Agmen puede ir por otro lado.
        if (why.silent > std::max(kStoppedNs, 5 * std::min(why.period, kHistoryNs * 100))) {
            return failed(kNotYet, text + ". Dejó de llegar hace " + seconds(why.silent, 1) + ": " +
                                       (why.feed->name.empty() ? "revisa a quien lo publica" : "quien lo publica dejó de verlo, o se detuvo"));
        }
        return failed(kNotYet, text + ". Sí llega, pero con una hora " + seconds(*now - why.last, 1) +
                                   " atrás de la de este nodo: quien lo publica volvió a empezar, o los relojes no coinciden");
    }
    if (now && why.at - *now > kStoppedNs) {
        return failed(kNotYet, text + ". Ese instante es " + seconds(why.at - *now, 1) + " después de ahora");
    }
    return failed(kNotYet, text + str(why.hz > 0 && why.hz <= kSlowHz && topic && frame.hold_ms == 0 && why.feed->name.empty() ? kWaitSlow : kWait));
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
