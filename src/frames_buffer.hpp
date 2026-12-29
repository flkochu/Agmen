// frames_buffer.hpp — el historial de los marcos y las consultas en el tiempo (RFC 0013 §3.8; interno), sin red, sin
// hilos y sin reloj: todo entra por argumentos. Es python/agmen/frames_buffer.py, con los mismos nombres y las mismas
// reglas (están escritas allá, y en el RFC §5.4), y los dos se comparan con tests/vectors/marcos_consulta.json.
//
// Seguro entre hilos: un hilo mete muestras y cualquiera consulta. add y lookup toman el mismo candado, corto: solo lo
// que tarda en decidir y copiar las muestras que rodean el instante, dos por marco del camino. La cuenta y los textos
// van fuera de él, y los avisos también.
#pragma once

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
#include <tuple>
#include <utility>
#include <variant>
#include <vector>

#include "agmen/frames.hpp"
#include "frames_math.hpp"

namespace agmen::frames {

inline constexpr std::int64_t kSec = 1'000'000'000;
inline constexpr std::int64_t kHistoryNs = 10 * kSec;        // cuánto se guarda de cada marco (como tf2)
inline constexpr std::int64_t kRestartNs = 1 * kSec;         // retroceder más que esto es un reinicio (§3.9)
inline constexpr std::int64_t kTreeSilenceNs = 2'500'000'000;   // cuánto puede callar quien publica /frames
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
};

/// Un resultado falso. `reason` tiene que vivir siempre (un texto fijo): FrameResult::reason no es dueño del suyo.
[[nodiscard]] FrameResult failed(std::string_view reason, std::string text, bool waits = false);
/// Qué va en un topic que mueve marcos: `count` articulaciones, o una pose.
[[nodiscard]] std::string needs(std::size_t count);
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

/// Las muestras de un marco, en orden de tiempo, en un anillo que crece al doble.
class History {
public:
    /// `width`: 7 números si es una pose, 1 si es una articulación. `keep`: cuántos ns se guardan (vacío = todo).
    History(std::size_t width, std::optional<std::int64_t> keep) : width_(width), keep_(keep) {}

    void clear();
    /// Lo que siga es de otro: en vivo se vacía; en una grabación, queda una marca.
    void new_owner();
    /// `t` nunca es menor que el último (lo cuida Buffer).
    void add(std::int64_t t, const double* value, std::uint64_t order);

    [[nodiscard]] std::size_t size() const { return count_; }
    [[nodiscard]] std::int64_t time(std::size_t i) const { return times_[at(i)]; }
    [[nodiscard]] std::uint64_t order(std::size_t i) const { return orders_[at(i)]; }
    [[nodiscard]] const double* value(std::size_t i) const { return values_.data() + at(i) * width_; }
    [[nodiscard]] std::size_t width() const { return width_; }
    /// La primera, desde `from`, con time > t; y con order >= order.
    [[nodiscard]] std::size_t after(std::int64_t t, std::size_t from) const;
    [[nodiscard]] std::size_t since(std::uint64_t order) const;
    /// ¿Cambió el dueño entre esos dos instantes? (Solo en una grabación.)
    [[nodiscard]] bool breaks_between(std::int64_t before, std::int64_t after) const;

private:
    [[nodiscard]] std::size_t at(std::size_t i) const { return (head_ + i) & (times_.size() - 1); }
    void grow();

    std::size_t width_;
    std::optional<std::int64_t> keep_;
    std::vector<std::int64_t> times_;     // su tamaño es una potencia de 2
    std::vector<std::uint64_t> orders_;
    std::vector<double> values_;
    std::vector<std::int64_t> breaks_;    // la hora de la primera muestra de cada dueño nuevo
    std::size_t head_ = 0, count_ = 0;
};

struct Feed;

/// Un marco que se mueve: de qué topic sale, en qué lugar del mensaje va, y su historial.
struct Track {
    const msgs::Frame* frame;     // del árbol
    std::tuple<int, std::string, std::string, std::size_t, std::size_t> key;   // si no cambia, el historial sirve
    std::size_t index;            // JOINT: su lugar en el JointState
    std::int64_t hold;            // hold_ms, en ns
    const Feed* feed;
    History history;
    std::string bad;              // por qué no sirvió lo último que llegó ("" si sirvió)
};

/// Un topic que se escucha, y sus cuentas. `topic`, `count` y los marcos de `tracks` no cambian; lo demás, con el candado.
struct Feed {
    std::string topic;
    std::size_t count = 0;        // cuántas articulaciones trae su JointState (0: es una pose)
    std::vector<std::unique_ptr<Track>> tracks;
    std::string note = "new";     // sin datos: "new", "nobody", "silent" (hay quien publica), "missing" (grabación), "error"
    std::string detail;           // con "error", qué pasó
    std::string wrong;            // el tipo que trae, si no es el que va
    std::optional<int> clock;     // el reloj de lo último, si no es el de este nodo
    std::optional<std::int64_t> last;   // el t_data de lo último que entró
    Owner owner;
    std::uint64_t restarted = 0;  // el orden de llegada de la muestra con la que volvió a empezar (0: nunca)
    std::uint64_t began = 0;      // el de la primera de todas
    std::set<std::string> ahead;  // los topics que entonces ya iban por una hora de más de kRestartNs después
    std::uint64_t received = 0, used = 0;
    std::map<std::string, std::uint64_t> discarded;

    [[nodiscard]] std::string moves() const;
};

class Buffer {
public:
    using Say = std::function<void(const std::string& key, const std::string& text)>;

    /// `keep`: cuánto historial (vacío = todo: una grabación). `say`: a dónde van los avisos, uno por clave.
    /// `on_topics`: se llama cuando una consulta pide topics nuevos. Los dos se llaman sin el candado.
    explicit Buffer(std::optional<std::int64_t> keep = kHistoryNs, Say say = {}, std::function<void()> on_topics = {},
                    bool recorded = false);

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

    /// Una muestra. `t`: su t_data; `now`: la hora de aquí a la que llegó; `real`: lo mismo en tiempo real, que no se
    /// detiene. true si entró.
    bool add(std::string_view topic, std::int64_t t, int clock, std::uint64_t source, const msgs::Vector3& translation,
             const msgs::Quaternion& rotation, std::int64_t now, std::int64_t real);
    bool add(std::string_view topic, std::int64_t t, int clock, std::uint64_t source, std::span<const double> positions,
             std::int64_t now, std::int64_t real);
    /// Llegó un mensaje de otro tipo, `name`.
    void wrong_type(std::string_view topic, const std::string& name, std::optional<std::uint64_t> source,
                    std::int64_t now, std::int64_t real);
    /// Llegó un mensaje que no se pudo leer.
    void unreadable(std::string_view topic, const std::string& problem);

    /// `now`: la hora de Agmen, para la edad y los textos; vacía si no se sabe. `real`: el tiempo real, como en add.
    [[nodiscard]] FrameResult lookup(std::string_view source, std::string_view target, Instant at,
                                     std::optional<std::int64_t> now, std::int64_t real);
    [[nodiscard]] FrameResult lookup_two(std::string_view source, Instant source_at, std::string_view target,
                                         Instant target_at, std::string_view fixed, std::optional<std::int64_t> now,
                                         std::int64_t real);
    /// ¿Se contestaría algo ya decidido (sirva o no)? false = conviene esperar.
    [[nodiscard]] bool decided(std::string_view source, std::string_view target, Instant at);

private:
    struct Plan;
    struct State;
    struct Leg;
    struct Why;
    struct Notices;
    using Failure = std::pair<std::string_view, std::string>;   // motivo, texto

    template <class Put>
    bool take(std::string_view topic, std::int64_t t, int clock, std::uint64_t source, bool joints, std::int64_t now,
              std::int64_t real, Put put);
    [[nodiscard]] Feed* find(std::string_view topic) const;
    bool mine(Feed& feed, std::uint64_t source, std::int64_t now, std::int64_t real, bool back, Notices& notices);
    template <class Text>
    bool discard(Feed& feed, const char* why, Notices& notices, Text text, const char* then = "no uso esos datos");

    void make_plan(State& state, State* old, const std::pair<std::string, std::string>& pair,
                   const std::variant<Path, Failure>& path);
    Feed& feed_of(State& state, State* old, const std::string& topic);

    /// Con el candado: ¿se puede contestar? Si no, por qué. Si falta un camino, lo arma (sin el candado) y vuelve.
    [[nodiscard]] bool ask(std::span<Leg> legs, std::optional<std::int64_t> now, std::int64_t real, Why& why);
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
    std::set<std::pair<std::string, std::string>> pairs_;   // los caminos que alguien consultó
    std::uint64_t order_ = 0;                        // cuántas muestras han llegado, de todos los topics
    std::set<std::string> told_;                     // los avisos ya dichos: no se vuelve a armar el texto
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

    Waiting(std::int64_t max_wait, std::size_t queue, std::function<FrameResult(const Held&)> answer)
        : max_wait_(max_wait), queue_(queue), answer_(std::move(answer)) {}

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
