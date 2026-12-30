// agmen/frames.hpp — dónde está cada cosa, y cuándo (RFC 0013 §3.8). Aparte del núcleo: Node no cambia (D12).
// En CMake es otra biblioteca: target_link_libraries(tu_nodo PRIVATE agmen::frames).
//
//   #include <agmen/frames.hpp>
//
//   agmen::Node node("vision");
//   agmen::Frames frames(node);                        // lee /frames; todavía no escucha ningún marco
//
//   // te lo entrega cuando ya se puede transformar
//   frames.on<Lidar>("/laser", [&](const agmen::Sample<Lidar>& s, const agmen::FrameResult& r) {
//       auto puntos_en_odom = r.apply(puntos(s.message));
//   }, {.target = "odom"});
//
//   auto r = frames.lookup({.source = "laser", .target = "odom", .at = t});   // contesta ya; nunca espera
//   if (!r) std::puts(r.text.c_str());                                        // por qué no, y qué hacer
//
//   r = frames.lookup({.source = "camara", .source_time = t1,                 // dos instantes
//                      .target = "base_link", .target_time = t2, .fixed = "odom"});
//   node.spin();
//
// Contesta lo mismo que agmen.frames de Python, con los mismos motivos y los mismos textos:
//
// - Los tiempos van en ns del reloj de Agmen (s.envelope.t_data, node.now()), o agmen::LATEST: lo último que
//   haya; r.age dice de cuándo es.
// - Solo escucha los topics de los caminos que consultas, desde la primera vez: esa primera consulta contesta
//   NO_DATA.
// - Recibe en un hilo suyo. Tu función de frames.on corre en el grupo de tu nodo, de una en una con las demás:
//   sin candados.
// - Un topic, un dueño: vale el primero que lo publica mientras siga hablando. Nunca se interpola entre dos
//   publicadores, ni sobre un hueco de más de 1 s (o de hold_ms, si es mayor): eso contesta NO_DATA.
// - Un marco que no está en /frames se busca en /tf (FrameTransforms), que se escucha desde la primera vez que pides
//   uno así y ya no se deja. Tiene que colgar, directo o por otros de /tf, de uno de /frames, y se olvida a los 10 s
//   de no llegar. No le pongas el nombre de uno de /frames: ese es el que vale (RFC 0013 §5.5).
// - r.apply() es para puntos; r.apply_vector(), para velocidades y normales; r.apply_pose(), para una Pose.
// - Lo que se tira se cuenta (frames.subscriptions(), frames.topics()) y se dice una vez por motivo.
//
// En un lazo de control: lookup() toma un candado corto (lo que tarda en copiar dos muestras por marco, o quien
// recibe en guardar una), y si puede contestar no reserva memoria, salvo la primera vez de cada camino y de cada
// hilo: haz esa antes del lazo. Si no puede, sí: arma el texto. Cuando cambia el árbol, espera además a que se
// ponga el nuevo: unas decenas de microsegundos con un robot normal, 1 o 2 ms con uno de 2000 topics.
// Si pides marcos de /tf, también lo que tarde en entrar un mensaje suyo: con 2000 marcos, unos 0.6 ms, y 4 ms la primera vez.
//
// Decláralo después del nodo, así se destruye antes. Se puede consultar desde varios hilos.
#pragma once

#include <chrono>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>
#include <vector>

#include "agmen/msgs.hpp"
#include "agmen/node.hpp"

namespace agmen {

namespace frames {
struct Access;
struct Live;
}  // namespace frames

/// at = LATEST: lo último que haya. El resultado dice de cuándo es (r.age).
struct LatestInstant {};   // (agmen::Latest<T> es otra cosa: node.hpp)
inline constexpr LatestInstant LATEST{};

/// Un instante: ns enteros del reloj de Agmen, o LATEST. Un número con decimales no compila: los segundos se
/// confundirían con ns.
class Instant {
public:
    template <std::integral T>
        requires(!std::same_as<T, bool>)
    constexpr Instant(T ns) : ns_(static_cast<std::int64_t>(ns)) {}   // NOLINT: implícito a propósito
    constexpr Instant(LatestInstant) : latest_(true) {}               // NOLINT: implícito a propósito

    [[nodiscard]] constexpr bool latest() const { return latest_; }
    [[nodiscard]] constexpr std::int64_t ns() const { return ns_; }

private:
    std::int64_t ns_ = 0;
    bool latest_ = false;
};

/// Un FrameResult que no se pudo contestar y se usó como si sí: `reason` es el motivo y `text` dice qué hacer.
class FrameError : public std::runtime_error {
public:
    FrameError(std::string_view why, std::string what_to_do);

    std::string reason;
    std::string text;
};

/// Lo que contesta una consulta. Es verdadero si se pudo contestar.
class FrameResult {
public:
    /// Lleva los puntos de source a target; vacío si no se pudo.
    std::optional<msgs::Transform> transform;
    /// Segundos entre el instante pedido (con LATEST, ahora) y el dato más viejo que se usó. 0 si se interpoló o
    /// todo el camino es fijo; NaN si no se pudo contestar o no se sabe qué hora es.
    double age = std::numeric_limits<double>::quiet_NaN();
    /// true si un marco con hold_ms usó una muestra anterior al instante, sin interpolar.
    bool held = false;
    /// "" o el motivo: "NOT_YET", "TOO_OLD", "NO_DATA", "NO_PATH", "UNKNOWN_FRAME", "NO_TREE", "OTHER_CLOCK".
    /// Es texto, como en Python, y no un enum: NO_DATA ya es un macro de Windows (winsock2.h).
    std::string_view reason;
    /// El motivo en palabras, y qué hacer.
    std::string text;
    /// "" o por qué la hora de un topic del camino no es de fiar: el reloj de la computadora de donde viene no coincide con el
    /// de esta. No se corrige: la pose y la edad pueden ser de otro instante. Vive lo que vive el resultado (o una copia).
    std::string_view clock_warning;

    [[nodiscard]] explicit operator bool() const { return transform.has_value(); }

    /// PUNTOS de source, vistos desde target: los gira y los mueve. Para velocidades, fuerzas o normales usa
    /// apply_vector; para una pose, apply_pose. Los tres lanzan FrameError si la consulta no se pudo contestar.
    [[nodiscard]] msgs::Vector3 apply(const msgs::Vector3& point) const;
    [[nodiscard]] std::vector<msgs::Vector3> apply(std::span<const msgs::Vector3> points) const;
    /// VECTORES medidos en los ejes de source (velocidades, fuerzas, normales), en los de target: solo los gira.
    /// No suma el movimiento de un marco respecto al otro.
    [[nodiscard]] msgs::Vector3 apply_vector(const msgs::Vector3& vector) const;
    [[nodiscard]] std::vector<msgs::Vector3> apply_vector(std::span<const msgs::Vector3> vectors) const;
    /// Una POSE medida en source, vista desde target. std::invalid_argument si trae NaN o su cuaternión no mide 1.
    [[nodiscard]] msgs::Pose apply_pose(const msgs::Pose& pose) const;
    [[nodiscard]] msgs::Pose apply_pose(const msgs::Transform& pose) const;
    [[nodiscard]] msgs::Pose apply_pose(const msgs::Odometry& odometry) const;

private:
    friend struct frames::Access;
    std::shared_ptr<const std::string> warning_;   // el dueño de clock_warning: copiarlo no reserva memoria
    bool waits_ = false;   // ¿se puede arreglar esperando? NO_TREE, NO_DATA (menos un hueco) y NOT_YET
};

/// Una consulta. Se escribe con el nombre de cada campo, y va en este orden:
///   {.source = "laser", .target = "odom", .at = t}
///   {.source = "camara", .source_time = t1, .target = "base_link", .target_time = t2, .fixed = "odom"}
struct FrameQuery {
    std::string_view source{};
    std::optional<Instant> source_time{};
    std::string_view target{};
    std::optional<Instant> target_time{};
    std::string_view fixed{};
    std::optional<Instant> at{};
};

/// Opciones de Frames::on.
struct FrameOnOptions {
    std::string target{};                          ///< a qué marco llevarlo (obligatorio)
    std::chrono::nanoseconds max_wait{200'000'000};   ///< cuánto espera cada mensaje (reloj de Agmen: en pausa no corre)
    std::size_t queue = 8;                         ///< cuántos se guardan
    Group group{};                                 ///< en qué grupo del nodo corre tu función
};

/// Las cuentas de un Frames::on.
struct OnStats {
    std::string topic;
    std::string type;
    std::string target;
    std::string group;
    std::uint64_t received = 0;
    std::uint64_t delivered = 0;
    std::size_t waiting = 0;                          ///< guardados ahora
    std::map<std::string, std::uint64_t> dropped;     ///< motivo (o QUEUE_FULL) → cuántos se tiraron
    std::map<std::string, std::uint64_t> warnings;    ///< FRAME_ID, TIMESTAMP → cuántos no coinciden con lo declarado
};

/// Las cuentas de un topic que mueve marcos.
struct FrameTopicStats {
    std::string topic;
    std::vector<std::string> frames;
    std::uint64_t received = 0;
    std::uint64_t used = 0;
    std::map<std::string, std::uint64_t> discarded;   ///< OTHER_SOURCE, OUT_OF_ORDER, BAD_SAMPLE… → cuántos
};

namespace frames {

/// Un mensaje de Frames::on, sin su tipo (interno).
struct OnMessage {
    wire::Envelope envelope;
    std::string frame_id;                             ///< "" si el tipo no lo trae
    std::int64_t timestamp = 0;                       ///< 0 si el tipo no lo trae
    std::function<void(const FrameResult&)> deliver;
};

template <class M>
concept HasFrameId = requires(const M& m) {
    { m.frame_id } -> std::convertible_to<std::string_view>;
};
template <class M>
concept HasTimestamp = requires(const M& m) {
    { m.timestamp } -> std::same_as<const std::int64_t&>;
} && std::string_view(M::kSchema).find("time timestamp") != std::string_view::npos;

}  // namespace frames

/// Los marcos de un nodo. Se crea antes de node.spin(), como sus suscripciones.
class Frames {
public:
    explicit Frames(Node& node);
    ~Frames();
    Frames(const Frames&) = delete;
    Frames& operator=(const Frames&) = delete;

    /// Lo que lleva los puntos de `source` a `target` en el instante `at` (ns, o LATEST). Contesta ya, con lo que
    /// hay; si no se puede, el resultado es falso y trae `reason` y `text`.
    ///
    /// Con dos instantes: `source` como estaba en `source_time`, visto desde `target` como está en `target_time`;
    /// `fixed` es un marco que no se movió entre los dos (casi siempre "odom").
    ///
    /// std::invalid_argument si no trae `at`, o los tres de dos instantes: es un error del programa.
    [[nodiscard]] FrameResult lookup(const FrameQuery& query) const;

    /// Llama a `fn(sample, result)` con cada M de `topic` cuando ya se puede llevar a `options.target`, en el orden
    /// en que llegaron. Antes de node.spin(), como node.subscribe().
    ///
    /// El instante es el `timestamp` del mensaje si lo trae, o su t_data; el marco, su `frame_id`, o el `frame` de
    /// su [[topic]]. Guarda hasta `queue` mensajes, cada uno hasta `max_wait`. Lo que no se pudo entregar se tira,
    /// se cuenta con su motivo (QUEUE_FULL, si no cupo) y se dice una vez por motivo.
    template <wire::Message M, class F>
        requires std::is_invocable_v<F&, const Sample<M>&, const FrameResult&>
    void on(const std::string& topic, F&& fn, const FrameOnOptions& options) {
        AGMEN_CHECK_SCHEMA(M);
        auto call = std::make_shared<std::decay_t<F>>(std::forward<F>(fn));
        subscribe(topic, TypeInfo::of<M>(), frames::HasTimestamp<M>, options, [call](const RawSample& raw) {
            auto s = std::make_shared<Sample<M>>(
                Sample<M>{raw.envelope, detail::decode_or_invalid<M>(raw.payload), raw.from});
            frames::OnMessage m;
            m.envelope = raw.envelope;
            if constexpr (frames::HasFrameId<M>) m.frame_id = std::string(std::string_view(s->message.frame_id));
            if constexpr (frames::HasTimestamp<M>) m.timestamp = s->message.timestamp;
            m.deliver = [call, s](const FrameResult& r) { (*call)(*s, r); };
            return m;
        });
    }

    /// Las cuentas de cada on().
    [[nodiscard]] std::vector<OnStats> subscriptions() const;
    /// Los topics que se escuchan por los marcos, con sus cuentas.
    [[nodiscard]] std::vector<FrameTopicStats> topics() const;

    /// Deja de escuchar y termina su hilo; consultar después es std::logic_error. Lo hace el destructor.
    /// Se puede desde cualquier hilo, también desde tu función de log::set_sink al recibir un aviso. Destruir Frames ahí
    /// no: los avisos de los marcos salen en su propio hilo, así que se dice y el programa termina (std::abort).
    void close();

private:
    void subscribe(const std::string& topic, const TypeInfo& type, bool stamped, const FrameOnOptions& options,
                   std::function<frames::OnMessage(const RawSample&)> read);

    std::shared_ptr<frames::Live> live_;   // lo comparten las funciones que quedan en el nodo
};

}  // namespace agmen
