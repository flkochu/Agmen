#include "agmen/frames.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <cstdio>
#include <charconv>
#include <cstdlib>
#include <mutex>
#include <set>
#include <thread>

#include "agmen/clock.hpp"
#include "agmen/hubproto.hpp"
#include "agmen/log.hpp"
#include "agmen/net.hpp"
#include "frames_buffer.hpp"
#include "frames_math.hpp"
#include "frames_text.hpp"
#include "frames_tree.hpp"

namespace agmen {

// --- El resultado -----------------------------------------------------------------------------------------------

FrameError::FrameError(std::string_view why, std::string what_to_do)
    : std::runtime_error(std::string(why) + ": " + what_to_do), reason(why), text(std::move(what_to_do)) {}

namespace {

frames::Rigid solved(const FrameResult& r) {
    if (!r) throw FrameError(r.reason, r.text);
    const auto& [t, q] = *r.transform;
    return {{t.x, t.y, t.z}, {q.x, q.y, q.z, q.w}};
}

msgs::Vector3 put(const frames::Vector& v) { return {v[0], v[1], v[2]}; }

std::vector<msgs::Vector3> each(const frames::Rigid& t, std::span<const msgs::Vector3> points) {
    std::vector<msgs::Vector3> out;
    out.reserve(points.size());
    for (const auto& p : points) out.push_back(put(frames::apply(t, {p.x, p.y, p.z})));
    return out;
}

/// Solo el giro.
frames::Rigid turn(const FrameResult& r) { return {{0.0, 0.0, 0.0}, solved(r).rotation}; }

}  // namespace

msgs::Vector3 FrameResult::apply(const msgs::Vector3& p) const { return put(frames::apply(solved(*this), {p.x, p.y, p.z})); }
std::vector<msgs::Vector3> FrameResult::apply(std::span<const msgs::Vector3> points) const { return each(solved(*this), points); }
msgs::Vector3 FrameResult::apply_vector(const msgs::Vector3& v) const { return put(frames::apply(turn(*this), {v.x, v.y, v.z})); }
std::vector<msgs::Vector3> FrameResult::apply_vector(std::span<const msgs::Vector3> vectors) const {
    return each(turn(*this), vectors);
}

msgs::Pose FrameResult::apply_pose(const msgs::Pose& pose) const {
    const frames::Rigid t = frames::compose(solved(*this), frames::rigid(pose.position, pose.orientation));
    const frames::Rotation q = frames::unit(t.rotation);
    return {put(t.translation), {q[0], q[1], q[2], q[3]}};
}
msgs::Pose FrameResult::apply_pose(const msgs::Transform& pose) const { return apply_pose(msgs::Pose{pose.translation, pose.rotation}); }
msgs::Pose FrameResult::apply_pose(const msgs::Odometry& odometry) const { return apply_pose(odometry.pose); }

// --- Lo que llega por la red ------------------------------------------------------------------------------------

namespace frames {

namespace {

using std::chrono::milliseconds;
using detail::steady_now_ns;   // el tiempo real, que no se detiene

constexpr std::int64_t kMs = 1'000'000;
constexpr std::int64_t kSilentNs = 1500 * kMs;       // sin nada de un topic (o de /frames) más que esto: nadie lo publica
constexpr std::int64_t kIdleNs = 100 * kMs;          // cada cuánto se revisa todo aunque no llegue nada
constexpr std::int64_t kAskNs = 4000 * kMs;          // cada cuánto se le pregunta al hub por los relojes (como en relojes.py)
constexpr std::int64_t kClockLifeNs = 10'000 * kMs;  // si el hub calla más que esto, ya no se sabe
constexpr std::int64_t kBetweenNs = 3'000 * kMs;     // lo que puede envejecer una medición en el hub (RELOJ_ENTRE_RED_S)
constexpr std::int64_t kErrMaxNs = 2'000 * kMs;      // un ± mayor no es creíble
constexpr std::size_t kMachinesMax = 256;            // computadoras que se recuerdan
constexpr std::int64_t kPausedNs = 20 * kMs;         // con mensajes guardados y el reloj en pausa, cada cuánto se mira
constexpr std::int64_t kSteppedNs = 2 * kMs;         // lo mismo, con un simulador que avanza paso a paso
constexpr std::int64_t kWakeAgainNs = 50 * kMs;      // si un aviso al grupo se perdió, se repite
constexpr int kBurst = 256;                          // paquetes de un topic que se leen por vuelta
constexpr std::int64_t kStampNs = 1 * kMs;           // timestamp y t_data difieren más que esto: se avisa (§3.2)
constexpr std::int64_t kFarNs = 3600 * kSec;         // de aquí en adelante da lo mismo cuánto falte
constexpr int kPortTries = 50;

constexpr std::int64_t kTreePeriodNs = 500 * kMs;    // un /frames que cambia sin parar: 2 veces por segundo, como mucho
constexpr std::int64_t kDrainNs = 100 * kMs;         // cuánto se lee de una vez lo que haya llegado por /frames
constexpr std::int64_t kSourceGoneNs = 3000 * kMs;   // quien publica /frames calló más que esto: ya no está
constexpr std::size_t kSourcesMax = 16;              // de cuántos publicadores de /frames se guarda algo por revisar
constexpr std::size_t kNoticesMax = 40;              // avisos distintos sobre /frames, como mucho

using Handles = std::vector<std::intptr_t>;

TypeInfo any_type() {
    TypeInfo t;
    t.any = true;
    return t;
}

bool any_of(const Handles& ready, const Handles& mine) {
    return std::any_of(mine.begin(), mine.end(),
                       [&](std::intptr_t h) { return std::find(ready.begin(), ready.end(), h) != ready.end(); });
}

bool same_bytes(wire::ByteView a, wire::ByteView b) { return std::equal(a.begin(), a.end(), b.begin(), b.end()); }

/// Lo que manda el hilo de Frames a un grupo del nodo: "ya se puede entregar algo". Sale por 127.0.0.1 a un socket de ese
/// grupo, porque Node no tiene otra forma de correr algo en uno de sus grupos desde fuera (y no cambia, D12).
struct Wake {
    static constexpr std::string_view kName = "AgmenInterno";   // así sale en las cuentas del nodo
    static constexpr std::string_view kSchema = "AgmenInterno{u8 nada}";
    void encode_payload(wire::Bytes& out) const { out.push_back(0); }
    static Wake decode_payload(wire::ByteView) { return {}; }
};

/// Lo que llega por /frames, ya revisado (TreeFeed de python/agmen/frames_cmd.py): `tree` solo trae lo que sirve, y lo que
/// quedó fuera se dice, cada cosa una vez. Se queda con el primero que lo publica: si otro manda un árbol distinto, lo dice
/// una vez y no lo usa mientras el primero siga vivo. Un árbol que no se puede usar no cambia nada: sigue el anterior.
class TreeFeed {
public:
    explicit TreeFeed(std::function<void(const std::string&)> say) : say_(std::move(say)) {}

    [[nodiscard]] Handles handles() const { return rx_.native_handles(); }

    /// Lee lo que haya y revisa un árbol, como mucho. true si hay uno nuevo en `tree`.
    bool poll() {
        drain();
        const auto who = due();
        if (!who) return false;
        const RawSample s = new_.take(*who);
        const bool changed = check(s);
        const std::int64_t now = steady_now_ns();
        std::erase_if(next_, [&](const auto& kv) { return kv.second <= now; });
        next_[*who] = now + kTreePeriodNs;
        return changed;
    }

    msgs::FrameTree tree;

private:
    void say_once(const std::string& key, const std::string& what) {
        if (told_.size() >= kNoticesMax || !told_.insert(key).second) return;
        say_(what);
        if (told_.size() == kNoticesMax) {
            say_("⚠ van " + std::to_string(kNoticesMax) + " avisos distintos sobre /frames: ya no digo más. Mira quién lo "
                 "publica con agmen topic info /frames");
        }
    }

    /// Guarda lo más nuevo de cada publicador. Con plazo: puede llegar más rápido de lo que se lee.
    void drain() {
        const std::int64_t end = steady_now_ns() + kDrainNs;
        do {
            try {
                auto s = rx_.receive_raw(milliseconds(0));
                if (!s) return;
                keep(std::move(*s));
            } catch (const wire::WireError& e) {
                if (e.kind() == wire::WireError::Kind::HubRejected) throw;
                say_once("malo\n" + rx_.last_from(), std::string("⚠ no uso un /frames que llegó: ") + e.what());
            }
        } while (steady_now_ns() < end);
    }

    void keep(RawSample s) {
        const std::uint64_t who = s.envelope.source_id;
        if (source_ == who) {
            heard_ = steady_now_ns();
            const RawSample* const before = new_.find(who);
            if (same_bytes(s.payload.view(), before != nullptr ? before->payload.view() : payload_.view())) return;   // el de siempre
        }
        new_.put(who, std::move(s), source_);
    }

    /// De quién toca revisar algo: primero quien se usa.
    [[nodiscard]] std::optional<std::uint64_t> due() const {
        const std::int64_t now = steady_now_ns();
        std::optional<std::uint64_t> out;
        for (const auto& [who, s] : new_.list()) {
            const auto it = next_.find(who);
            if (it != next_.end() && it->second > now) continue;
            if (source_ == who) return who;
            if (!out) out = who;
        }
        return out;
    }

    bool check(const RawSample& s) {
        const std::uint64_t who = s.envelope.source_id;
        const std::string other_key = "otro\n" + std::to_string(who);
        const bool other = source_ && *source_ != who && steady_now_ns() - heard_ < kSourceGoneNs;   // se usa el primero
        if (other && told_.contains(other_key)) return false;
        if (source_ == who) {
            if (same_bytes(s.payload.view(), payload_.view())) return false;   // cambió y volvió al de antes
            payload_ = s.payload;
        }
        CheckedTree got;
        try {
            if (s.envelope.schema_id != wire::schema_id_v<msgs::FrameTree>) {
                throw BadTree("no es el FrameTree de esta versión de Agmen. ¿Hay nodos con otra versión?");
            }
            got = checked_tree(s.payload.view());
        } catch (const BadTree& e) {
            say_once("malo\n" + s.from, std::string("⚠ no uso un /frames que llegó: ") + e.what());
            return false;
        }
        const bool same = has_ && same_tree(got.tree, tree);
        if (other) {
            if (!same) {
                say_once(other_key, "⚠ hay dos publicadores de /frames con árboles distintos: uso el primero que llegó. Mira "
                                    "quiénes son con agmen topic info /frames y deja uno solo");
            }
            return false;
        }
        if (source_ != who) source_ = who, heard_ = steady_now_ns(), payload_ = s.payload;
        if (same) return false;
        tree = std::move(got.tree);
        has_ = true;
        for (const auto& problem : got.problems) say_once("problema\n" + problem, "⚠ /frames: " + problem);
        return true;
    }

    SubscriberCore rx_{"/frames", any_type()};
    std::function<void(const std::string&)> say_;
    bool has_ = false;
    std::optional<std::uint64_t> source_;
    std::int64_t heard_ = 0;
    Payload payload_;
    std::set<std::string> told_;
    Newest<RawSample> new_{kSourcesMax};          // sin revisar
    std::map<std::uint64_t, std::int64_t> next_;  // publicador → cuándo se le puede revisar otro
};

/// La diferencia de reloj de cada computadora, por su IP, preguntada al hub sin esperar nunca: DelHub en relojes.py, con las
/// mismas reglas. De la respuesta solo cuentan las líneas `maq`, enteras en cualquiera de sus partes: no hace falta juntarlas,
/// y una respuesta que se pierde se vuelve a pedir. Una medición no caduca aquí por su edad: vale mientras el hub conteste y
/// siga teniendo una (allá se explica).
class HubClocks {
public:
    HubClocks()
        : hub_(net::Address::resolve(reachable(hub::hub_address()))), hub_text_(hub_.to_string()),
          socket_(net::UdpSocket::bind(hub_text_.starts_with("127.0.0.1:") ? "127.0.0.1:0" : "0.0.0.0:0")), buffer_(65536) {}

    void ask() {
        const std::string query = hub::line("query", {});
        try {
            (void)socket_.send_to({reinterpret_cast<const std::uint8_t*>(query.data()), query.size()}, hub_);
        } catch (const net::NetError&) {   // no hay hub ahora: la siguiente vez
        }
    }

    [[nodiscard]] std::intptr_t handle() const { return socket_.native_handle(); }

    void read(std::int64_t now) {
        for (int i = 0; i < 64; ++i) {
            const auto got = socket_.recv_from(buffer_, milliseconds(0));
            if (!got) return;
            if (got->from != hub_text_) continue;
            std::string_view rest(reinterpret_cast<const char*>(buffer_.data()), got->size);
            while (!rest.empty()) {
                const std::string_view one = rest.substr(0, rest.find('\n'));
                rest.remove_prefix(std::min(rest.size(), one.size() + 1));
                if (one.starts_with("agmen-hub/1 maq ")) machine(one, now);
            }
        }
    }

    /// Por IP, de lo que el hub dijo en los últimos kClockLifeNs.
    [[nodiscard]] std::map<std::string, MachineClock, std::less<>> clocks(std::int64_t now) {
        std::erase_if(seen_, [&](const auto& kv) { return now - kv.second.at > kClockLifeNs; });
        std::map<std::string, MachineClock, std::less<>> out;
        for (const auto& [ip, s] : seen_) out[ip] = s.clock;
        return out;
    }

private:
    struct Seen {
        MachineClock clock;
        std::int64_t at = 0;     // cuándo lo dijo el hub
    };

    /// Un hub en 0.0.0.0 contesta desde 127.0.0.1.
    static std::string reachable(std::string address) {
        return address.starts_with("0.0.0.0:") ? "127.0.0.1" + address.substr(7) : address;
    }

    static std::optional<std::int64_t> integer(const std::string& s) {
        std::int64_t v = 0;
        const auto [end, error] = std::from_chars(s.data(), s.data() + s.size(), v);
        return error == std::errc() && end == s.data() + s.size() ? std::optional(v) : std::nullopt;
    }

    void machine(std::string_view one, std::int64_t now) {
        try {
            const auto lines = hub::parse({reinterpret_cast<const std::uint8_t*>(one.data()), one.size()});
            if (lines.empty()) return;
            const std::string name = lines[0].get("name"), ip = lines[0].get("ip");
            if (name.empty() || ip.empty() || (!seen_.contains(ip) && seen_.size() >= kMachinesMax)) return;
            Seen s{{name, std::nullopt, 0, std::nullopt}, now};
            const auto ahead = integer(lines[0].get("reloj")), err = integer(lines[0].get("err"));
            const std::string age = lines[0].get("edad");   // "0.4"; sin strtod, que depende del idioma del programa
            const auto dot = std::min(age.find('.'), age.size());
            const auto whole = integer(age.substr(0, dot)), tenths = integer(age.substr(std::min(dot + 1, age.size()), 1));
            std::optional<std::int64_t> old;   // hace cuánto se midió (ns)
            if (whole && *whole >= 0 && *whole <= kSec) old = *whole * kSec + tenths.value_or(0) * (kSec / 10);
            const auto before = seen_.find(ip);
            if (ahead && *ahead != std::numeric_limits<std::int64_t>::min() && err && *err >= 0 && *err <= kErrMaxNs) {
                s.clock.ahead = sane(*ahead), s.clock.err = *err;
                if (old) s.clock.at = now - *old;
            } else if (before != seen_.end() && lines[0].get("sin") == "vieja" && old && *old <= kClockLifeNs + kBetweenNs) {
                s.clock = before->second.clock;   // la que se eligió cumplió 10 s antes de que llegara la siguiente
                s.clock.name = name;
            }
            seen_[ip] = std::move(s);
        } catch (const std::invalid_argument&) {   // una línea mal escrita: no se sabe
        }
    }

    const net::Address hub_;
    const std::string hub_text_;
    net::UdpSocket socket_;
    std::vector<std::uint8_t> buffer_;
    std::map<std::string, Seen> seen_;
};

/// Un topic que mueve marcos, escuchado.
struct Sub {
    std::unique_ptr<SubscriberCore> core;   // nullptr si no se pudo
    std::int64_t since = 0;                 // desde cuándo se escucha (tiempo real)
    std::size_t joints = 0;                 // de cuántas articulaciones es `state_id`
    std::uint64_t state_id = 0;
};

/// Cómo despertar a un grupo del nodo.
struct Waker {
    std::unique_ptr<Publisher<Wake>> publisher;   // solo lo usa el hilo de Frames
    std::atomic<std::int64_t> sent{0};            // cuándo se mandó el último aviso que el grupo todavía no atiende
};

/// Un Frames::on. Lo de abajo de `mu`, con él: lo cambia el grupo del usuario, y lo miran el hilo de Frames y las cuentas. A
/// tu función se le llama sin el candado.
struct On {
    std::string topic, type, target, group;
    std::shared_ptr<Waker> waker;
    mutable std::mutex mu;
    std::optional<Waiting<OnMessage>> waiting;
    std::uint64_t received = 0, delivered = 0;
    std::map<std::string, std::uint64_t> dropped, warnings;
};

}  // namespace

struct Live {
    explicit Live(Node& n)
        : node(n),
          who(n.name()),
          buffer(kHistoryNs, [this](const std::string& key, const std::string& what) { say(key, what); },
                 [this] {
                     topics_changed = true;
                     poke();
                 }, false, true),
          bell(net::UdpSocket::bind("127.0.0.1:0")),
          bell_address(net::Address::resolve("127.0.0.1:" + std::to_string(bell.local_port()))),
          tree(std::make_unique<TreeFeed>([this](const std::string& what) { say_once(what, what); })) {
        buffer.set_clock(static_cast<int>(clock::domain()));
    }

    /// Los avisos de Buffer. El de que se empieza a escuchar /tf sale en una consulta, que puede ser la de un Frames::on con su
    /// candado: lo dice el hilo de Frames antes de escucharlo, para que quien recibe los avisos pueda pedir las cuentas.
    void say(const std::string& key, const std::string& what) {
        if (key != kTfNotice) return say_once(key, what);
        std::lock_guard lock(told_mu);
        opened_tf = what;
    }

    /// Desde que empieza close() no se dice ninguno más: los que faltaban se tiran.
    void say_once(const std::string& key, const std::string& what) {
        {
            std::lock_guard lock(told_mu);
            if (closed || !told.first(key)) return;
        }
        log::write("[" + who + "] " + what);
    }

    /// Despierta al hilo de Frames. No espera nunca.
    void poke() {
        static constexpr std::array<std::uint8_t, 1> kNudge{0};
        try {
            (void)bell.send_to(kNudge, bell_address);
        } catch (const net::NetError&) {   // ya hay avisos sin leer: basta con uno
        }
    }

    /// La hora de Agmen; vacía si todavía no se sabe (simulación sin ningún /clock).
    [[nodiscard]] static std::optional<std::int64_t> now() {
        const std::int64_t t = clock::now_ns();
        return t == 0 ? std::nullopt : std::optional(t);
    }

    // --- En el grupo del usuario ---
    void receive(On& o, OnMessage m, bool stamped) {
        std::int64_t at = m.envelope.t_data, apart = 0;
        if (stamped && m.timestamp != 0) {
            apart = std::abs(sane(m.timestamp) - sane(at));
            at = m.timestamp;
        }
        {
            std::lock_guard lock(o.mu);
            if (closed) return;
            ++o.received;
            if (apart > kStampNs) ++o.warnings["TIMESTAMP"];
            o.waiting->add(std::move(m), at, clock::mono_ns());
        }
        if (apart > kStampNs) {
            say_once(o.topic + "\ntimestamp", "⚠ " + o.topic + ": su timestamp y su t_data difieren " +
                                                  text::fixed(static_cast<double>(apart) / 1e6, 1) +
                                                  " ms. Uso timestamp, que es el del dato. Al publicar, usa t_data = timestamp");
        }
        pump(o);
    }

    void pump_group(const std::string& group, Waker& waker) {
        waker.sent = 0;
        for (const auto& o : all_ons()) {
            if (o->group == group) pump(*o);
        }
    }

    /// Entrega, en orden, lo que ya se puede; tira lo que ya no.
    void pump(On& o) {
        std::unique_lock lock(o.mu);
        if (closed) return;
        o.waiting->pump(clock::mono_ns, [&](const Waiting<OnMessage>::Held& held, const FrameResult& r) {
            Notices notices;
            check_frame_id(o, held.item, notices);
            if (r) {
                ++o.delivered;
            } else {
                drop(o, r, notices);
            }
            if (!r && notices.empty()) return;
            lock.unlock();   // tu función, y quien recibe los avisos (log::set_sink), pueden pedir las cuentas o consultar
            for (const auto& [key, what] : notices) say_once(key, what);
            if (r) held.item.deliver(r);
            lock.lock();
        });
        if (!o.waiting->pending().empty()) poke();
    }

    [[nodiscard]] FrameResult result(const On& o, const Waiting<OnMessage>::Held& held) {
        std::string source;
        if (auto why = source_of(o, held.item, source)) return std::move(*why);
        return buffer.lookup(source, o.target, held.at, now(), steady_now_ns(), clock::mono_ns());
    }

    /// En qué marco está medido el mensaje. Si no se sabe, o si es de otro reloj, por qué.
    [[nodiscard]] std::optional<FrameResult> source_of(const On& o, const OnMessage& m, std::string& source) const {
        if (const auto ours = clock::domain(); m.envelope.clock != ours) {
            return failed("OTHER_CLOCK", o.topic + " llega con reloj " + std::string(clock_name(static_cast<int>(m.envelope.clock))) +
                                             " y este nodo usa el " + std::string(clock_name(static_cast<int>(ours))));
        }
        if (!buffer.has_tree()) return buffer.no_tree();
        source = m.frame_id.empty() ? buffer.frame_of(o.topic) : m.frame_id;
        if (!source.empty()) return std::nullopt;
        return failed("UNKNOWN_FRAME", "/frames no dice en qué marco están medidos los datos de " + o.topic +
                                           ": ponle frame = \"…\" a su [[topic]] en robot.toml");
    }

    using Notices = std::vector<std::pair<std::string, std::string>>;   // (clave, texto): se dicen ya sin el candado de On

    /// Gana el frame_id del mensaje; si robot.toml dice otro, se cuenta y se avisa una vez.
    void check_frame_id(On& o, const OnMessage& m, Notices& notices) {
        const std::string declared = buffer.frame_of(o.topic);
        if (m.frame_id.empty() || declared.empty() || m.frame_id == declared) return;
        ++o.warnings["FRAME_ID"];
        notices.emplace_back(o.topic + "\nframe_id", "⚠ " + o.topic + ": el mensaje dice frame_id = '" + text::show(m.frame_id) +
                                             "' y robot.toml dice frame = '" + declared +
                                             "'. Uso el del mensaje: corrige uno de los dos. Se cuentan en "
                                             "frames.subscriptions()");
    }

    void drop(On& o, const FrameResult& r, Notices& notices) {
        ++o.dropped[std::string(r.reason)];
        std::string why = without_wait(r.text);
        while (!why.empty() && (why.back() == '.' || why.back() == ' ')) why.pop_back();
        if (Access::waits(r)) {
            why += ". Esperé " + text::general(static_cast<double>(o.waiting->max_wait()) / 1e9) + " s (max_wait)";
        }
        if (r.reason == "TOO_OLD" && o.delivered == 0) why += ". Al arrancar es normal perder los primeros";
        notices.emplace_back(o.topic + "\n" + o.target + "\n" + std::string(r.reason),
                 "⚠ @frames.on('" + o.topic + "', target='" + o.target + "') tiró un mensaje. " + std::string(r.reason) + ": " +
                     why + ". Los que sigan se cuentan sin repetirlo (frames.subscriptions())");
    }

    [[nodiscard]] std::vector<std::shared_ptr<On>> all_ons() const {
        std::lock_guard lock(ons_mu);
        return ons;
    }

    /// Que el camino de un Frames::on se escuche desde que hay árbol, y no desde su primer mensaje.
    void listen_early(const On& o) {
        const std::string source = buffer.frame_of(o.topic);
        if (!source.empty()) (void)buffer.lookup(source, o.target, LATEST, std::nullopt, 0);
    }

    // --- En el hilo que recibe ---
    void run() {
        receiver = std::this_thread::get_id();
        const std::int64_t started = steady_now_ns();
        std::int64_t housekeeping = 0;
        Handles ready;
        while (!stop) {
            try {
                buffer.set_clock(static_cast<int>(clock::domain()));
                const std::int64_t now = steady_now_ns();
                const bool everything = now >= housekeeping;   // por turnos: cada receptor también tiene que latir
                if (everything) housekeeping = now + kIdleNs;
                if ((everything || any_of(ready, tree->handles())) && tree->poll()) {
                    buffer.set_tree(tree->tree);
                    for (const auto& o : all_ons()) listen_early(*o);
                }
                const bool changed = topics_changed.exchange(false);
                if (changed) {
                    std::string what;
                    {
                        std::lock_guard lock(told_mu);
                        what.swap(opened_tf);
                    }
                    if (!what.empty()) say_once(kTfNotice, what);
                    listen();
                }
                const bool more = read_topics(ready, everything);
                if (everything || changed) notes(now - started);
                if (everything || (hub_clocks && any_of(ready, {hub_clocks->handle()}))) look_at_clocks(now);
                serve();
                ready = wait(more || topics_changed ? 0 : patience());
            } catch (const std::exception& e) {
                if (stop) break;
                say_once(std::string("hilo\n") + e.what(), std::string("⚠ marcos: ") + e.what() + ". Lo sigo intentando");
                std::this_thread::sleep_for(std::chrono::nanoseconds(kIdleNs));
                ready.clear();
            }
        }
        subs.clear();   // y el hub deja de mandar
        tree.reset();
        receiver = std::thread::id();   // su número lo puede tener después otro hilo
    }

    Handles wait(std::int64_t timeout) {
        Handles handles{bell.native_handle()};
        const auto add = [&](const Handles& more) { handles.insert(handles.end(), more.begin(), more.end()); };
        add(tree->handles());
        for (const auto& [topic, sub] : subs) {
            if (sub.core) add(sub.core->native_handles());
        }
        if (hub_clocks) handles.push_back(hub_clocks->handle());   // su lista puede venir en muchas partes: se lee como llega
        const std::unique_ptr<bool[]> flags(new bool[handles.size()]());
        (void)net::wait_readable(handles, milliseconds((timeout + kMs - 1) / kMs), std::span<bool>(flags.get(), handles.size()));
        if (flags[0]) {
            std::array<std::uint8_t, 16> nudge{};
            for (int i = 0; i < kBurst && bell.recv_from(nudge, milliseconds(0)); ++i) {
            }
        }
        Handles out;
        for (std::size_t i = 1; i < handles.size(); ++i) {
            if (flags[i]) out.push_back(handles[i]);
        }
        return out;
    }

    /// Escucha los topics de los caminos consultados, y deja los que ya no.
    void listen() {
        const std::vector<std::string> wanted = buffer.topics();
        std::erase_if(subs, [&](const auto& kv) { return std::find(wanted.begin(), wanted.end(), kv.first) == wanted.end(); });
        for (const auto& topic : wanted) {
            if (subs.contains(topic)) continue;
            Sub& sub = subs[topic];
            sub.since = steady_now_ns();
            try {
                // El topic lo dijo un /frames que pudo mandar cualquiera: solo un nombre de topic, nunca una dirección ni "*".
                hub::check_topic(topic);
                sub.core = std::make_unique<SubscriberCore>(topic, any_type());
            } catch (const std::exception& e) {   // ProtocolError, WireError, NetError
                trouble(topic, e.what());
            }
        }
    }

    void trouble(const std::string& topic, const std::string& problem) {
        buffer.set_note(topic, "error", problem);
        say_once(topic + "\n" + problem, "⚠ no puedo escuchar " + topic +
                                             (topic == kTfTopic ? "" : ", de donde sale " + buffer.moves(topic)) + ": " + problem);
    }

    /// Lee lo que llegó. true si quedó más.
    bool read_topics(const Handles& ready, bool everything) {
        bool more = false;
        for (auto& [topic, sub] : subs) {
            if (!sub.core || !(everything || any_of(ready, sub.core->native_handles()))) continue;
            int n = 0;
            for (; n < kBurst; ++n) {
                try {
                    const auto s = sub.core->receive_raw(milliseconds(0));
                    if (!s) break;
                    take(topic, sub, *s);
                } catch (const wire::WireError& e) {
                    if (e.kind() == wire::WireError::Kind::HubRejected) {
                        trouble(topic, e.what());
                        break;
                    }
                    buffer.unreadable(topic, first_line(e.what()));
                }
            }
            more = more || n == kBurst;
            if (topic == kTfTopic) continue;   // ahí la nota dice si ya se esperó lo suficiente
            if (const std::string note = buffer.note(topic); (note == "new" || note == "nobody") && !sub.core->announced().empty()) {
                buffer.set_note(topic, "silent");
            }
        }
        return more;
    }

    static std::string first_line(std::string what) {
        if (const auto i = what.find('\n'); i != std::string::npos) what.resize(i);
        return what;
    }

    /// Un paquete de un topic que mueve marcos → el historial.
    void take(const std::string& topic, Sub& sub, const RawSample& s) {
        const auto count = buffer.joints_of(topic);
        if (!count) return;
        if (*count != 0 && sub.joints != *count) {   // el esquema de JointState<N>, con N de robot.toml
            const std::string n = std::to_string(*count);
            sub.joints = *count;
            sub.state_id = wire::fnv1a64(std::string(wire::kSchemaPrefix) + "JointState{f32[" + n + "] position;f32[" + n +
                                         "] velocity;f32[" + n + "] effort}");
        }
        const wire::Envelope& env = s.envelope;
        const std::int64_t now = clock::mono_ns(), real = steady_now_ns();
        const Arrival from{std::string_view(s.from).substr(0, s.from.rfind(':')), wire::wall_ns()};
        const int its_clock = static_cast<int>(env.clock);
        // Un paquete con varias filas: vale la última (todas, el mismo t_data).
        const auto last = [&](std::string_view name, std::size_t size) {
            const wire::ByteView all = s.payload.view();
            if (all.empty() || all.size() % size != 0) {
                throw wire::WireError(wire::WireError::Kind::BadPayloadSize, wire::payload_size_text(name, size, all.size()));
            }
            return all.subspan(all.size() - size);
        };
        const bool tf = topic == kTfTopic;
        const auto is = [&](std::uint64_t pose_id) { return *count == 0 && !tf && env.schema_id == pose_id; };
        const auto add = [&](const msgs::Vector3& translation, const msgs::Quaternion& rotation) {
            buffer.add(topic, env.t_data, its_clock, env.source_id, translation, rotation, now, real, from);
        };
        if (tf && env.schema_id == wire::schema_id_v<msgs::FrameTransforms>) {
            if (const std::size_t size = s.payload.view().size(); size > kTfBytesMax) {
                throw wire::WireError(wire::WireError::Kind::BadPayloadSize,
                                      "mide " + std::to_string(size) + " bytes y el máximo es " + std::to_string(kTfBytesMax));
            }
            buffer.add_tf(env.t_data, its_clock, env.source_id, msgs::FrameTransforms::decode_payload(s.payload.view()).transforms, now, real, from);
        } else if (*count != 0 && env.schema_id == sub.state_id) {
            const wire::ByteView row = last("JointState", 12 * *count);
            std::vector<double> positions(*count);
            for (std::size_t i = 0; i < *count; ++i) positions[i] = static_cast<double>(wire::get_f32(row, 4 * i));
            buffer.add(topic, env.t_data, its_clock, env.source_id, positions, now, real, from);
        } else if (is(wire::schema_id_v<msgs::Odometry>)) {
            const auto m = msgs::Odometry::decode_payload(last("Odometry", wire::compact_size_v<msgs::Odometry>));
            add(m.pose.position, m.pose.orientation);
        } else if (is(wire::schema_id_v<msgs::Pose>)) {
            const auto m = msgs::Pose::decode_payload(last("Pose", wire::compact_size_v<msgs::Pose>));
            add(m.position, m.orientation);
        } else if (is(wire::schema_id_v<msgs::Transform>)) {
            const auto m = msgs::Transform::decode_payload(last("Transform", wire::compact_size_v<msgs::Transform>));
            add(m.translation, m.rotation);
        } else {
            buffer.wrong_type(topic, type_name(sub, env.schema_id, needs(topic, *count)), env.source_id, now, real);
        }
    }

    /// El nombre del tipo que llegó, de su anuncio.
    static std::string type_name(const Sub& sub, std::uint64_t id, const std::string& wanted) {
        const auto all = sub.core->announced();
        const auto it = all.find(id);
        if (it == all.end()) return "un tipo que no conozco (" + hub::hex16(id) + ")";
        std::string_view schema = it->second.schema;
        if (schema.starts_with(wire::kSchemaPrefix)) schema.remove_prefix(wire::kSchemaPrefix.size());
        const std::string name = text::show(schema.substr(0, schema.find('{')));
        return wanted.find(name) != std::string::npos ? name + " con otra forma" : name;
    }

    /// Pasado un rato sin nada, "acabo de empezar" pasa a "nadie publica". En /tf, un nombre que no ha llegado ya no se espera,
    /// aunque lleguen otros.
    void notes(std::int64_t age) {
        if (age > kSilentNs && buffer.tree_note() == "new") buffer.set_tree_note("nobody");
        const std::int64_t now = steady_now_ns();
        for (const auto& [topic, sub] : subs) {
            if (now - sub.since > kSilentNs && buffer.note(topic) == "new") buffer.set_note(topic, "nobody");
        }
    }

    /// La diferencia de reloj con las computadoras de donde llegan marcos: la mide agmen run y la sabe el hub (RFC 0011 §3.6).
    /// Si todo es de aquí, o el reloj no es el real, no se le pregunta.
    void look_at_clocks(std::int64_t now) {
        if (clock::domain() == wire::Clock::Real && buffer.from_elsewhere()) {
            if (!hub_clocks) hub_clocks.emplace();
            if (now >= ask_at) {
                ask_at = now + kAskNs;
                hub_clocks->ask();
            }
        }
        if (hub_clocks) hub_clocks->read(now);
        buffer.set_clocks(hub_clocks ? hub_clocks->clocks(now) : std::map<std::string, MachineClock, std::less<>>{}, now);
    }

    /// Cuánto esperar (ns): hasta que al más viejo de los guardados se le acabe el tiempo, o kIdleNs.
    std::int64_t patience() {
        std::int64_t out = kIdleNs;
        for (const auto& o : all_ons()) {
            std::int64_t deadline = 0;
            {
                std::lock_guard lock(o->mu);
                if (o->waiting->pending().empty()) continue;
                deadline = o->waiting->pending().front().deadline;
            }
            const auto until = clock::wall_until(std::min(deadline, clock::mono_ns() + kFarNs));
            std::int64_t left = until != clock::kUnknown ? until.count() : clock::state().paused ? kPausedNs : kSteppedNs;
            if (o->waker->sent != 0) left = std::max(left, kWakeAgainNs);   // ya se le avisó y su grupo está ocupado
            out = std::min(out, std::max(left, kMs));
        }
        return out;
    }

    /// Despierta a los grupos que ya pueden entregar (o tirar) algo.
    void serve() {
        const std::int64_t now = steady_now_ns();
        for (const auto& o : all_ons()) {
            const std::int64_t sent = o->waker->sent;
            if ((sent != 0 && now - sent <= kWakeAgainNs) || !due(*o)) continue;
            o->waker->sent = now;
            (void)o->waker->publisher->publish(Wake{});
        }
    }

    bool due(const On& o) {
        std::int64_t at = 0;
        std::string source;
        {
            std::lock_guard lock(o.mu);
            if (o.waiting->pending().empty()) return false;
            const auto& held = o.waiting->pending().front();
            if (clock::mono_ns() >= held.deadline) return true;
            at = held.at;
            if (const auto why = source_of(o, held.item, source)) return !Access::waits(*why);
        }
        return buffer.decided(source, o.target, at, clock::mono_ns());
    }

    void close() {
        if (closed.exchange(true)) return join();
        for (const auto& o : all_ons()) {   // los que esperaban ya no se entregan
            std::lock_guard lock(o->mu);
            while (!o->waiting->pending().empty()) {
                const auto held = o->waiting->pop();
                const FrameResult r = result(*o, held);
                ++o->dropped[std::string(r ? held.reason : r.reason)];
            }
        }
        stop = true;
        poke();
        join();
    }

    /// Destruir Frames desde su propio hilo no tiene arreglo: seguiría usando lo que ya no existe. Se dice, y se termina. A
    /// stderr directo: aquí se está adentro de quien recibe los avisos.
    void not_from_its_own_thread() const {
        if (receiver != std::this_thread::get_id()) return;
        std::fprintf(stderr, "[%s] ⚠ marcos: destruiste Frames en su propio hilo (en tu función de log::set_sink, al recibir un "
                             "aviso suyo), y un hilo no puede esperar a que termine él mismo: termino el programa. Ahí usa "
                             "close(), y destruye Frames después, desde otro hilo.\n", who.c_str());
        std::fflush(stderr);
        std::abort();
    }

    /// Espera a que termine su hilo. Desde él mismo (quien recibe un aviso puede cerrar) no: lo espera el destructor.
    void join() {
        if (receiver == std::this_thread::get_id()) return;
        std::lock_guard lock(join_mu);
        if (!thread.joinable()) return;
        thread.join();
        for (const auto& [group, waker] : wakers) waker->publisher.reset();
    }

    Node& node;   // solo en Frames::on: puede terminar antes que esto
    const std::string who;
    std::atomic<bool> closed{false}, stop{false}, topics_changed{false};
    std::mutex told_mu;
    Told told{256};
    std::string opened_tf;   // el aviso de que se empieza a escuchar /tf, si falta decirlo
    Buffer buffer;
    net::UdpSocket bell;                 // se manda a sí mismo: así despierta al hilo quien le habla
    const net::Address bell_address;
    mutable std::mutex ons_mu;
    std::vector<std::shared_ptr<On>> ons;
    std::map<std::string, std::shared_ptr<Waker>> wakers;   // solo en Frames::on y al cerrar
    std::atomic<std::thread::id> receiver;   // el hilo que recibe
    std::mutex join_mu;
    std::thread thread;
    // Solo del hilo de Frames:
    std::unique_ptr<TreeFeed> tree;
    std::map<std::string, Sub> subs;
    std::optional<HubClocks> hub_clocks;   // solo si llega algo de otra computadora
    std::int64_t ask_at = 0;               // cuándo se le vuelve a preguntar
};

}  // namespace frames

// --- Frames -----------------------------------------------------------------------------------------------------

Frames::Frames(Node& node) : live_(std::make_shared<frames::Live>(node)) {
    live_->thread = std::thread([live = live_.get()] { live->run(); });
}

Frames::~Frames() {
    live_->not_from_its_own_thread();
    close();
}

void Frames::close() { live_->close(); }

FrameResult Frames::lookup(const FrameQuery& q) const {
    if (live_->closed) throw std::logic_error("estos Frames ya se cerraron");
    const std::int64_t real = detail::steady_now_ns();
    if (!q.source_time && !q.target_time && q.fixed.empty()) {
        if (!q.at) {
            throw std::invalid_argument("lookup necesita .at: el instante en ns (ej. s.envelope.t_data), o agmen::LATEST para lo "
                                        "último que haya");
        }
        return live_->buffer.lookup(q.source, q.target, *q.at, frames::Live::now(), real, clock::mono_ns());
    }
    if (q.at || !q.source_time || !q.target_time || q.fixed.empty()) {
        throw std::invalid_argument("lookup con dos instantes lleva .source_time, .target_time y .fixed (los tres, y sin .at)");
    }
    return live_->buffer.lookup_two(q.source, *q.source_time, q.target, *q.target_time, q.fixed, frames::Live::now(), real, clock::mono_ns());
}

void Frames::subscribe(const std::string& topic, const TypeInfo& type, bool stamped, const FrameOnOptions& options,
                       std::function<frames::OnMessage(const RawSample&)> read) {
    frames::Live& live = *live_;
    if (live.closed) throw std::logic_error("estos Frames ya se cerraron");
    if (options.target.empty()) throw std::invalid_argument("frames.on: .target es el nombre de un marco; llegó vacío");
    if (options.max_wait.count() < 0) throw std::invalid_argument("frames.on: .max_wait es cuánto se espera, 0 o más");
    if (options.queue < 1) throw std::invalid_argument("frames.on: .queue es cuántos mensajes se guardan, 1 o más; llegó 0");

    auto& waker = live.wakers[options.group.name];
    if (!waker) waker = std::make_shared<frames::Waker>();
    for (int i = 1; !waker->publisher; ++i) {
        const std::string where = "127.0.0.1:" + std::to_string(net::UdpSocket::bind("127.0.0.1:0").local_port());   // uno libre
        try {
            live.node.subscribe_raw(where, TypeInfo::of<frames::Wake>(),
                                    [keep = live_, group = options.group.name, waker](const RawSample&) {
                                        keep->pump_group(group, *waker);
                                    },
                                    {.queue = 1, .group = options.group});
        } catch (const net::NetError& e) {   // otro programa lo tomó en medio
            if (i < frames::kPortTries) continue;
            throw net::NetError(e.code().value(), std::string("frames.on: no encontré un puerto libre en 127.0.0.1 (") + e.what() + ")");
        }
        waker->publisher = std::make_unique<Publisher<frames::Wake>>(where);
    }
    auto o = std::make_shared<frames::On>();
    o->topic = topic, o->type = type.name, o->target = options.target, o->group = options.group.name, o->waker = waker;
    o->waiting.emplace(options.max_wait.count(), options.queue,
                       [l = &live, on = o.get()](const auto& held) { return l->result(*on, held); });
    live.node.subscribe_raw(topic, type, [keep = live_, o, stamped, read = std::move(read)](const RawSample& s) {
        if (!keep->closed) keep->receive(*o, read(s), stamped);
    }, {.queue = options.queue, .group = options.group});
    {
        std::lock_guard lock(live.ons_mu);
        live.ons.push_back(o);
    }
    live.listen_early(*o);
}

std::vector<OnStats> Frames::subscriptions() const {
    std::vector<OnStats> out;
    for (const auto& o : live_->all_ons()) {
        std::lock_guard lock(o->mu);
        out.push_back({o->topic, o->type, o->target, o->group, o->received, o->delivered, o->waiting->pending().size(), o->dropped,
                       o->warnings});
    }
    return out;
}

std::vector<FrameTopicStats> Frames::topics() const { return live_->buffer.stats(); }

}  // namespace agmen
