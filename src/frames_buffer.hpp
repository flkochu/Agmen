// frames_buffer.hpp — el historial de los marcos y las consultas en el tiempo (RFC 0013 §3.8; interno), sin red, sin
// hilos y sin reloj: todo entra por argumentos. Es python/agmen/frames_buffer.py, con los mismos nombres y las mismas
// reglas (están escritas allá, y en el RFC §5.4), y los dos se comparan con tests/vectors/marcos_consulta.json.
//
// Seguro entre hilos: un hilo mete muestras y cualquiera consulta. add y lookup toman el mismo candado, corto: solo lo
// que tarda en decidir y copiar las muestras que rodean el instante, dos por marco del camino. La cuenta y los textos
// van fuera de él, y los avisos también; y armar un camino o un árbol nuevo.
#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <span>
#include <string>
#include <string_view>
#include <unordered_map>
#include <utility>
#include <vector>

#include "agmen/frames.hpp"
#include "frames_math.hpp"

namespace agmen::frames {

inline constexpr std::int64_t kSec = 1'000'000'000;
inline constexpr std::int64_t kHistoryNs = 10 * kSec;        // cuánto se guarda de cada marco (como tf2)
inline constexpr std::int64_t kRestartNs = 1 * kSec;         // retroceder más que esto es un reinicio (§3.9)
inline constexpr std::int64_t kTreeSilenceNs = 2'500'000'000;   // cuánto puede callar quien publica /frames
inline constexpr std::int64_t kForeverNs = 5'000'000'000'000'000'000;   // 158 años: con sane(), la suma cabe en 64 bits
inline constexpr std::string_view kTfTopic = "/tf";
inline constexpr const char* kTfNotice = "tf\nescucho";   // la clave del único aviso que sale en una consulta, y no al recibir
inline constexpr std::size_t kTfSamples = 100'000;           // tope de muestras entre todos los marcos de /tf (unos 8 MB)
inline constexpr std::string_view kPublishTree = "arranca con agmen run, o corre agmen frame publish robot.toml";

/// Los tiempos vienen de la red y del usuario: se acotan (de 1843 a 2096) para que ninguna resta se salga de 64 bits.
[[nodiscard]] constexpr std::int64_t sane(std::int64_t t) {
    constexpr std::int64_t kMax = 4'000'000'000'000'000'000;
    return t > kMax ? kMax : t < -kMax ? -kMax : t;
}

/// Lo que FrameResult no muestra.
struct Access {
    [[nodiscard]] static bool waits(const FrameResult& r) { return r.waits_; }
    static void waits(FrameResult& r, bool value) { r.waits_ = value; }
    static void warning(FrameResult& r, std::shared_ptr<const std::string> text) {
        r.warning_ = std::move(text);
        r.clock_warning = r.warning_ ? std::string_view(*r.warning_) : std::string_view();
    }
};

/// El reloj de otra computadora: cómo se llama, y su diferencia con el de aquí (vacía: sin medir) ± err, en ns.
struct MachineClock {
    std::string name;
    std::optional<std::int64_t> ahead;
    std::int64_t err = 0;
    std::optional<std::int64_t> at = {};   // cuándo se midió (tiempo real, como `real` en add); vacía: no se sabe
};

/// De dónde llegó una muestra: su IP ("" = no se sabe), y la hora de esta computadora al llegar, para comparar con su t_data
/// (vacía: no se compara).
struct Arrival {
    std::string_view host{};
    std::optional<std::int64_t> wall{};
};

/// ¿Es de aquí mismo (o no se sabe de dónde)?
[[nodiscard]] inline bool is_here(std::string_view host) { return host.empty() || host == "127.0.0.1"; }

/// Un resultado falso. `reason` tiene que vivir siempre (un texto fijo): FrameResult::reason no es dueño del suyo.
[[nodiscard]] FrameResult failed(std::string_view reason, std::string text, bool waits = false);
/// Qué va en un topic que mueve marcos: `count` articulaciones, o una pose; en /tf, varias con su nombre.
[[nodiscard]] std::string needs(std::string_view topic, std::size_t count);
/// "real", "de simulación", "de reproducción"
[[nodiscard]] std::string_view clock_name(int clock);
/// El texto sin "Usa @frames.on…": para quien ya está ahí.
[[nodiscard]] std::string without_wait(std::string text);

/// De quién es un topic: el primer source_id que llegó, mientras siga hablando (ver Owner en frames_buffer.py).
class Owner {
public:
    enum class Take { Mine, Other, Changed };   // True, False y None en Python

    /// Lo último que se vio de alguien en una grabación: en qué fila, su t_data, y cuándo llegó.
    struct End {
        std::size_t row = 0;
        std::int64_t t = 0, seen = 0;
    };

    /// `silence`: cuánto puede callar, si no se mide (0 = se mide).
    [[nodiscard]] bool speaks(std::uint64_t source, std::int64_t now, std::int64_t real, bool frozen = false,
                              std::int64_t silence = 0) const;
    Take takes(std::uint64_t source, std::int64_t now, std::int64_t real, bool back = false, std::int64_t silence = 0,
               bool gone = false);
    [[nodiscard]] bool heir(std::uint64_t source, std::size_t row, std::int64_t t, std::int64_t now,
                            const std::map<std::uint64_t, End>& ends, std::int64_t silence, bool sure) const;

    /// La mediana de sus últimos periodos (0: con el reloj de Agmen; 1: con el real), o 0 si no se sabe.
    [[nodiscard]] std::int64_t period(std::size_t which) const;
    [[nodiscard]] std::int64_t silence(std::size_t which) const;
    /// Cuánto hace de lo último del dueño, en tiempo real (0 si no hay).
    [[nodiscard]] std::int64_t silent(std::int64_t real) const;
    [[nodiscard]] bool heard() const { return count_ > 0; }

    bool rival = false;        // ¿llegó algo de otro desde lo último del dueño?
    std::int64_t quiet = 0;    // cuánto llevaba callado, de más, cuando llegó lo de ese otro
    bool doubt = false;        // calla, y otro publica con una hora de antes: ¿volvió a empezar?
    std::int64_t later = 0;    // de ese otro, en tiempo real: su último…
    std::int64_t talked = 0;   // …y cuánto lleva hablando
    std::optional<std::uint64_t> source;

private:
    [[nodiscard]] std::int64_t patience() const;
    void hear(std::int64_t now, std::int64_t real);

    static constexpr std::size_t kHeard = 9;   // 8 periodos
    std::array<std::array<std::int64_t, 2>, kHeard> heard_{};   // cuándo llegó lo último: (Agmen, real); en anillo
    std::size_t next_ = 0, count_ = 0;
};

/// Lo que ya se dijo, para decirlo una vez. Con `max` claves empieza de nuevo: unas que cambian sin fin no llenan la memoria.
class Told {
public:
    explicit Told(std::size_t max) : max_(max) {}

    /// true si toca decirlo.
    bool first(const std::string& key) {
        if (keys_.contains(key)) return false;
        if (keys_.size() >= max_) keys_.clear();
        keys_.insert(key);
        return true;
    }

private:
    std::size_t max_;
    std::set<std::string> keys_;
};

/// Lo más nuevo de cada publicador, en el orden en que llegó el primero de cada uno. De `max` a lo más: el que sigue saca al
/// más viejo, que nunca es el que se usa.
template <class Item>
class Newest {
public:
    explicit Newest(std::size_t max) : max_(max) {}

    void put(std::uint64_t who, Item item, std::optional<std::uint64_t> used) {
        if (Item* const old = find(who)) {
            *old = std::move(item);
            return;
        }
        if (list_.size() >= max_) {
            list_.erase(std::find_if(list_.begin(), list_.end(), [&](const auto& x) { return x.first != used; }));
        }
        list_.emplace_back(who, std::move(item));
    }
    [[nodiscard]] Item* find(std::uint64_t who) {
        const auto it = std::find_if(list_.begin(), list_.end(), [&](const auto& x) { return x.first == who; });
        return it == list_.end() ? nullptr : &it->second;
    }
    [[nodiscard]] Item take(std::uint64_t who) {
        Item out = std::move(*find(who));
        std::erase_if(list_, [&](const auto& x) { return x.first == who; });
        return out;
    }
    [[nodiscard]] const std::vector<std::pair<std::uint64_t, Item>>& list() const { return list_; }

private:
    std::size_t max_;
    std::vector<std::pair<std::uint64_t, Item>> list_;
};

/// Las muestras de una pose, o de una articulación, en orden de tiempo. En bloques de tamaño fijo: crecer no copia lo que ya
/// había, porque pasa con el candado tomado y quien consulta espera.
class History {
public:
    /// `width`: 7 números si es una pose, 1 si es una articulación. `keep`: cuántos ns se guardan (vacío = todo). `shift`:
    /// en qué lugar de su bloque empieza; con uno distinto por articulación, no piden memoria todas a la vez. `bits`: caben
    /// 2^bits en un bloque.
    History(std::size_t width, std::optional<std::int64_t> keep, std::size_t shift = 0, std::size_t bits = 8)
        : width_(width), bits_(bits), mask_((std::size_t{1} << bits) - 1), keep_(keep), shift_(shift & mask_), head_(shift_),
          spare_(block()) {}

    void clear();
    /// Se queda con las últimas `most`.
    void shrink(std::size_t most);
    /// Lo que siga es de otro: en vivo se vacía; en una grabación, queda una marca.
    void new_owner();
    /// `t` nunca es menor que el último (lo cuida Buffer).
    void add(std::int64_t t, const double* value, std::uint64_t order);

    [[nodiscard]] std::size_t size() const { return count_; }
    [[nodiscard]] std::int64_t time(std::size_t i) const { return in(i).times[(head_ + i) & mask_]; }
    [[nodiscard]] std::uint64_t order(std::size_t i) const { return in(i).orders[(head_ + i) & mask_]; }
    [[nodiscard]] const double* value(std::size_t i) const { return in(i).values.get() + ((head_ + i) & mask_) * width_; }
    /// La hora de lo último que se tiró por no caber, y no por viejo (vacía: nada).
    [[nodiscard]] std::optional<std::int64_t> lost() const { return lost_; }
    [[nodiscard]] std::size_t width() const { return width_; }
    /// La primera, desde `from`, con time > t; y con order >= order.
    [[nodiscard]] std::size_t after(std::int64_t t, std::size_t from) const;
    [[nodiscard]] std::size_t since(std::uint64_t order) const;
    /// ¿Cambió el dueño entre esos dos instantes? (Solo en una grabación.)
    [[nodiscard]] bool breaks_between(std::int64_t before, std::int64_t after) const;

private:
    struct Block {
        std::unique_ptr<std::int64_t[]> times;
        std::unique_ptr<std::uint64_t[]> orders;
        std::unique_ptr<double[]> values;
    };

    [[nodiscard]] Block block() const;
    void pop();
    [[nodiscard]] std::size_t where(std::size_t i) const { return ((head_ + i) >> bits_) & (blocks_.size() - 1); }
    [[nodiscard]] const Block& in(std::size_t i) const { return blocks_[where(i)]; }

    std::size_t width_, bits_, mask_;
    std::optional<std::int64_t> keep_;
    std::size_t shift_;
    std::size_t head_, count_ = 0;                  // la primera: en qué lugar está
    std::vector<Block> blocks_;                     // en anillo, y siempre una potencia de 2; los que no se usan, vacíos
    Block spare_;                                   // el siguiente, ya listo
    std::optional<std::int64_t> lost_;
    std::vector<std::int64_t> breaks_;              // la hora de la primera muestra de cada dueño nuevo
};

/// Lo que llega de una pose, o de una articulación. Lo comparten todos los marcos que salen de ahí: mil marcos sobre el mismo
/// topic no guardan mil veces lo mismo.
struct Source {
    std::size_t index;            // su lugar en el JointState (0 si es una pose)
    History history;
    std::string bad;              // por qué no sirvió lo último que llegó ("" si sirvió)…
    std::uint64_t bad_order = 0;  // …y en qué orden llegó eso
};

struct Feed;

/// Un marco que se mueve: de qué topic sale, en qué lugar del mensaje va, y desde cuándo.
struct Track {
    const msgs::Frame* frame;     // del árbol
    std::size_t index, joints;    // JOINT: su lugar en el JointState, y de cuántos es
    std::int64_t hold;            // hold_ms, en ns
    const Feed* feed;
    Source* source;
    std::uint64_t since = 0;      // desde qué orden de llegada vale lo de `source`: antes, este marco era otro

    /// ¿Es el mismo que en el árbol anterior? Entonces su historial sirve.
    [[nodiscard]] bool same(const Track& o) const;
};

/// Un topic que se escucha, y sus cuentas. O un marco de los que llegan por /tf (`name`): cada uno va por su lado, y si cambia de
/// padre se hace otro. Lo de aquí hasta `sources` no cambia; lo demás, con el candado.
struct Feed {
    std::string topic, name;      // name: el marco, si es uno de /tf ("" = un topic)
    std::string key;              // el topic, y el marco: para buscarlo en `ahead`
    std::unique_ptr<const msgs::Frame> own;          // de /tf: su marco…
    std::string was_parent;                          // …de quién colgaba antes ("" = de nadie más)…
    std::int64_t parent_since = 0;                   // …y desde qué hora cuelga del de ahora
    std::size_t count = 0;        // cuántas articulaciones trae su JointState (0: es una pose)
    std::vector<Track> tracks;
    std::unordered_map<std::string_view, const Track*> by_name;
    std::vector<std::unique_ptr<Source>> sources;
    std::string note = "new";     // sin datos: "new", "nobody", "silent" (hay quien publica), "missing" (grabación), "error"
    std::string detail;           // con "error", qué pasó
    std::string wrong;            // el tipo que trae, si no es el que va
    std::optional<int> clock;     // el reloj de lo último, si no es el de este nodo
    std::optional<std::int64_t> last;   // el t_data de lo último que entró
    Owner owner;
    std::uint64_t restarted = 0;  // el orden de llegada de la muestra con la que volvió a empezar (0: nunca)
    std::uint64_t began = 0;      // el de la primera de todas
    using Keys = std::set<std::string, std::less<>>;
    std::shared_ptr<const Keys> ahead;   // los demás (su `key`) que entonces ya iban por una hora de más de kRestartNs después
    std::uint64_t received = 0, used = 0;
    std::map<std::string, std::uint64_t> discarded;
    std::string host;             // de qué IP llega lo del dueño ("" = no se sabe)
    /// Las muestras que llegan antes de su t_data: por cuánto y cuándo (tiempo real) la última; y de la racha, sin una sola que
    /// llegue bien, cuándo empezó, por cuánto la que más, y si los relojes se midieron en medio, y coincidían.
    struct Early {
        std::int64_t by = 0, at = 0, since = 0, most = 0;
        bool sure = false;
    } early;
    bool streak = false;          // ¿la última llegó antes de su t_data?
    std::int64_t skew = 0, skew_err = 0;             // cuánto difiere el reloj de donde viene, y ±…
    std::string skew_who;         // …y de quién es ("" = no se sabe, o es de aquí)
    std::string_view skew_cause;  // "reloj", "nodo", o "" si no se sabe cuál de los dos
    std::shared_ptr<const std::string> warning;      // …y lo que dirán las consultas (vacío = nada)
    std::uint64_t born = 0;       // de /tf: en qué lugar apareció…
    std::int64_t seen = 0, good = 0;                 // …cuándo llegó lo último de su dueño (reloj de Agmen), y lo último que entró…
    std::vector<std::int64_t> turns;                 // …y cuándo cambió de padre, las últimas veces

    [[nodiscard]] std::string moves() const;
    /// Cómo se dice en un texto.
    [[nodiscard]] std::string what() const;
    /// Lo que se sabe del otro, sin sus muestras.
    void carry(Feed& was);
    /// Sigue donde iba el del árbol anterior. `next`: el orden de lo que llegue desde ahora.
    void follow(Feed& was, std::uint64_t next);
};

class Buffer {
public:
    using Say = std::function<void(const std::string& key, const std::string& text)>;

    /// `keep`: cuánto historial (vacío = todo: una grabación). `say`: a dónde van los avisos, uno por clave.
    /// `on_topics`: se llama cuando una consulta pide topics nuevos. Los dos se llaman sin el candado. `tf`: ¿quien lo usa
    /// escucha /tf si topics() lo pide? Si no, un marco que no está en /frames es UNKNOWN_FRAME.
    explicit Buffer(std::optional<std::int64_t> keep = kHistoryNs, Say say = {}, std::function<void()> on_topics = {},
                    bool recorded = false, bool tf = false);

    void set_clock(int clock);
    /// Sin árbol: "new", "nobody", o el motivo en palabras.
    void set_tree_note(std::string note);
    [[nodiscard]] std::string tree_note() const;

    /// Aplica un /frames. El historial de lo que no cambió se conserva.
    void set_tree(msgs::FrameTree message);
    [[nodiscard]] bool has_tree() const;
    /// NO_TREE, con su texto.
    [[nodiscard]] FrameResult no_tree() const;
    /// En qué marco se mide lo que llega por `topic`, según /frames ("" si no lo dice).
    [[nodiscard]] std::string frame_of(std::string_view topic) const;

    /// Los topics que hay que escuchar: los de los caminos que se han consultado.
    [[nodiscard]] std::vector<std::string> topics() const;
    [[nodiscard]] std::vector<FrameTopicStats> stats() const;
    /// Cuántas articulaciones trae su JointState (0: es una pose); vacío si no se escucha.
    [[nodiscard]] std::optional<std::size_t> joints_of(std::string_view topic) const;
    [[nodiscard]] std::string note(std::string_view topic) const;
    void set_note(std::string_view topic, std::string note, std::string detail = {});
    [[nodiscard]] std::string moves(std::string_view topic) const;
    /// De cuántos caminos que no existen se recuerda por qué (para las pruebas: hay un tope).
    [[nodiscard]] std::size_t errors() const;

    /// Una muestra. `t`: su t_data; `now`: la hora de aquí a la que llegó; `real`: lo mismo en tiempo real, que no se
    /// detiene. true si entró.
    bool add(std::string_view topic, std::int64_t t, int clock, std::uint64_t source, const msgs::Vector3& translation,
             const msgs::Quaternion& rotation, std::int64_t now, std::int64_t real, const Arrival& from = {});
    bool add(std::string_view topic, std::int64_t t, int clock, std::uint64_t source, std::span<const double> positions,
             std::int64_t now, std::int64_t real, const Arrival& from = {});
    /// Lo que llega por /tf: varios marcos, y cada uno trae su hora. `t`: la de su mensaje. true si entró alguno.
    bool add_tf(std::int64_t t, int clock, std::uint64_t source, std::span<const msgs::FrameTransform> transforms,
                std::int64_t now, std::int64_t real, const Arrival& from = {});
    /// Lo que se sabe del reloj de cada computadora, por su IP. Se llama cada rato, aunque no haya nada nuevo: también caduca
    /// lo que se vio en las muestras.
    void set_clocks(std::map<std::string, MachineClock, std::less<>> clocks, std::int64_t real);
    /// ¿Llega algo de otra computadora?
    [[nodiscard]] bool from_elsewhere() const;
    ~Buffer();
    Buffer(const Buffer&) = delete;
    Buffer& operator=(const Buffer&) = delete;
    /// Llegó un mensaje de otro tipo, `name`.
    void wrong_type(std::string_view topic, const std::string& name, std::optional<std::uint64_t> source,
                    std::int64_t now, std::int64_t real);
    /// Llegó un mensaje que no se pudo leer.
    void unreadable(std::string_view topic, const std::string& problem);

    /// `now`: la hora de Agmen, para la edad y los textos; vacía si no se sabe. `real`: el tiempo real, como en add. `mono`: la
    /// hora que va como `now` en add, para saber qué marcos de /tf ya no llegan (vacía: no se olvidan).
    [[nodiscard]] FrameResult lookup(std::string_view source, std::string_view target, Instant at,
                                     std::optional<std::int64_t> now, std::int64_t real, std::optional<std::int64_t> mono = {});
    [[nodiscard]] FrameResult lookup_two(std::string_view source, Instant source_at, std::string_view target,
                                         Instant target_at, std::string_view fixed, std::optional<std::int64_t> now,
                                         std::int64_t real, std::optional<std::int64_t> mono = {});
    /// ¿Se contestaría algo ya decidido (sirva o no)? false = conviene esperar.
    [[nodiscard]] bool decided(std::string_view source, std::string_view target, Instant at, std::optional<std::int64_t> mono = {});

private:
    struct Plan;
    struct Draft;
    struct State;
    struct Leg;
    struct Why;
    struct Notices;
    struct Tf;
    struct Chain;
    using Failure = std::pair<std::string_view, std::string>;   // motivo, texto

    /// El sobre de un mensaje, y cómo llegó.
    struct Header {
        std::int64_t t;
        int clock;
        std::uint64_t source;
        std::int64_t now, real;
        const Arrival& from;
    };

    template <class Put>
    bool take(std::string_view topic, std::int64_t t, int clock, std::uint64_t source, bool joints, std::int64_t now,
              std::int64_t real, const Arrival& from, Put put);
    // Lo que sigue, hasta discard, con el candado.
    /// ¿Entra lo de la hora `t`? Es lo mismo para un topic y para un marco de /tf.
    bool enter(Feed& feed, std::int64_t t, const Header& h, Notices& notices);
    [[nodiscard]] std::vector<Feed*> everyone() const;
    [[nodiscard]] std::shared_ptr<const Feed::Keys> who_is_ahead(std::int64_t t);
    void count(Feed& feed, const char* why, std::uint64_t n = 1);
    bool add_one(const msgs::FrameTransform& x, const Header& h, Notices& notices);
    [[nodiscard]] std::shared_ptr<Feed> new_parent(const std::shared_ptr<Feed>& was, const std::string& parent, std::int64_t t,
                                                   std::int64_t now, Notices& notices);
    bool full(std::size_t n, Notices& notices);
    void shrink();
    void sweep(std::int64_t now);
    void forget(const std::string& name);
    [[nodiscard]] bool late(std::int64_t at, std::optional<std::int64_t> mono) const;
    [[nodiscard]] std::vector<std::string> tf_names() const;
    template <class Text>
    void notice(const Feed& feed, const char* why, Notices& notices, Text text);
    template <class Text>
    void tell(const char* why, const std::string& name, Notices& notices, Text text);
    // Los relojes, con el candado.
    [[nodiscard]] const MachineClock* measured(const std::string& host) const;
    void judge(Feed& feed, std::int64_t real, Notices& notices);
    [[nodiscard]] Feed* find(std::string_view topic) const;
    bool mine(Feed& feed, std::uint64_t source, std::int64_t now, std::int64_t real, bool back, Notices& notices);
    template <class Text>
    bool discard(Feed& feed, const char* why, Notices& notices, Text text, const char* then = "no uso esos datos");

    using Pair = std::pair<std::string, std::string>;   // source, target

    // Sin el candado: el camino, y sus topics.
    [[nodiscard]] static Draft draft(const State& state, const Pair& pair);
    [[nodiscard]] static Draft draft(const Path& path);
    [[nodiscard]] std::unique_ptr<Feed> new_feed(const State& state, const std::string& topic) const;
    /// Empieza a escuchar los topics que falten. true si faltaba alguno.
    bool listen(State& state, const std::vector<std::string>& topics);
    /// Con el candado, si `state` ya se usa: el camino queda listo.
    static void link(State& state, const Pair& pair, Draft& draft);

    // Los caminos con marcos de /tf. Con el candado: el que ya se tiene, si sigue siendo ese; y hasta dónde llega uno.
    [[nodiscard]] std::shared_ptr<const Plan> named_plan(State& state, std::string_view source, std::string_view target,
                                                         std::optional<std::int64_t> mono);
    [[nodiscard]] Chain chain(const State& state, const std::string& name, std::optional<std::int64_t> mono);
    /// Sin el candado: arma uno. false si no se puede, con el motivo en `why`.
    [[nodiscard]] bool prepare(const std::shared_ptr<State>& state, const Pair& pair, std::optional<std::int64_t> mono, Why& why);
    [[nodiscard]] static Failure broken(const State& state, const Chain& chain, const std::vector<std::string>& names);

    /// Con el candado: ¿se puede contestar? Si no, por qué. Si falta un camino, lo arma (sin el candado) y vuelve.
    [[nodiscard]] bool ask(std::span<Leg> legs, std::optional<std::int64_t> now, std::int64_t real, std::optional<std::int64_t> mono,
                           Why& why);
    [[nodiscard]] bool locate(std::span<Leg> legs, std::optional<std::int64_t> now, std::int64_t real, Why& why) const;
    [[nodiscard]] bool locate_leg(Leg& leg, std::optional<std::int64_t> now, std::int64_t real, Why& why) const;
    // Lo que sigue, sin el candado.
    [[nodiscard]] FrameResult explain(const Why& why, std::optional<std::int64_t> now) const;
    [[nodiscard]] FrameResult no_data(const Why& why) const;
    [[nodiscard]] FrameResult gap(const Why& why) const;
    [[nodiscard]] FrameResult too_old(const Why& why, std::optional<std::int64_t> now) const;
    [[nodiscard]] FrameResult not_yet(const Why& why, std::optional<std::int64_t> now) const;
    [[nodiscard]] std::string other_clock(const std::string& topic, int theirs, int ours, const char* who = "") const;

    const std::optional<std::int64_t> keep_;
    const bool recorded_;
    const Say say_;
    const std::function<void()> on_topics_;

    mutable std::mutex mu_;                          // todo lo de abajo
    int clock_ = 0;
    std::string tree_note_ = "new";
    std::shared_ptr<State> state_;
    std::set<Pair> pairs_;   // los caminos que alguien consultó
    std::uint64_t order_ = 0;                        // cuántas muestras han llegado, de todos los topics
    std::map<std::string, MachineClock, std::less<>> clocks_;   // IP → el reloj de esa computadora
    std::set<std::string, std::less<>> skewed_;      // las IP con el reloj mal, según esa medida
    struct Known { MachineClock clock; std::int64_t at = 0; };
    std::map<std::string, Known, std::less<>> known_;   // IP → su última medida que alcanzó para saber, y hasta cuándo se repitió
    /// De las IP que siguen mal, qué causas ya se dijeron, y con cuánto ±.
    std::map<std::string, std::map<std::string_view, std::array<std::int64_t, 2>>, std::less<>> warned_;
    std::map<std::string, std::int64_t, std::less<>> said_;   // IP → cuándo se dijo algo de ella
    std::uint64_t warnings_ = 0;                     // cuántos de esos avisos van
    std::optional<std::int64_t> newest_;             // ningún topic va por una hora de después de esta
    struct {
        std::uint64_t order = 0;
        std::int64_t t = 0;
        std::shared_ptr<const Feed::Keys> keys;
    } ahead_;                                        // lo último que contestó who_is_ahead, y de qué
    const std::unique_ptr<Tf> tf_;                   // vacío: no se escucha /tf
    Told told_{1024};                                // no se vuelve a armar el texto de lo ya dicho
};

/// La lista de espera de un Frames::on. `answer(held)` hace su consulta.
template <class Item>
class Waiting {
public:
    struct Held {
        Item item;
        std::int64_t at;         // su instante
        std::int64_t deadline;   // hasta cuándo se espera
        std::string_view reason;
    };

    /// `max_wait` se recorta a kForeverNs: nanoseconds::max() es "espera siempre", y la suma no se desborda.
    Waiting(std::int64_t max_wait, std::size_t queue, std::function<FrameResult(const Held&)> answer)
        : max_wait_(std::min(max_wait, kForeverNs)), queue_(queue), answer_(std::move(answer)) {}

    void add(Item item, std::int64_t at, std::int64_t now) {
        pending_.push_back(Held{std::move(item), at, sane(now) + max_wait_, "NOT_YET"});
    }

    /// Llama a `out(held, result)` con los que ya se deciden, en el orden en que llegaron: si el resultado es verdadero,
    /// se entrega; si no, se tira. El primero que todavía puede esperar detiene a los demás. Si ya se puede contestar se
    /// entrega, aunque haya vencido.
    template <class Now, class Out>
    void pump(Now now, Out out) {
        while (!pending_.empty()) {
            const FrameResult r = answer_(pending_.front());
            if (!r && Access::waits(r) && now() < pending_.front().deadline) {
                pending_.front().reason = r.reason;
                break;
            }
            out(pop(), r);
        }
        while (pending_.size() > queue_) {
            const Held held = pop();
            const FrameResult r = failed("QUEUE_FULL", "se juntaron más de " + std::to_string(queue_) +
                                                           " mensajes esperando (el más viejo, por " +
                                                           std::string(held.reason) + "): sube queue=");
            out(held, r);
        }
    }

    [[nodiscard]] Held pop() {
        Held held = std::move(pending_.front());
        pending_.pop_front();
        return held;
    }
    [[nodiscard]] const std::deque<Held>& pending() const { return pending_; }
    [[nodiscard]] std::int64_t max_wait() const { return max_wait_; }

private:
    std::int64_t max_wait_;
    std::size_t queue_;
    std::function<FrameResult(const Held&)> answer_;
    std::deque<Held> pending_;
};

/// Un tramo de una grabación: entre que el tiempo empieza y vuelve a empezar. `ranges`: por topic, qué mensajes son
/// suyos, contados en el orden en que se grabaron: [primero, después del último).
struct Segment {
    std::map<std::string, std::array<std::size_t, 2>> ranges;
    std::optional<std::int64_t> first, last;   // el t_data más viejo y el más nuevo
};

struct Entry {
    std::string topic;
    std::optional<std::int64_t> t;   // vacío = no cuenta (un anuncio, otro reloj)
    std::uint64_t source = 0;
    std::int64_t now = 0;            // cuándo llegó
};

/// Parte una grabación donde el tiempo vuelve a empezar (ver split_restarts en frames_buffer.py, y sus límites).
[[nodiscard]] std::vector<Segment> split_restarts(std::span<const Entry> entries,
                                                  const std::map<std::string, std::int64_t>& silence = {});

}  // namespace agmen::frames
