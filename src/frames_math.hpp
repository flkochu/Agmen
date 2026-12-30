// frames_math.hpp — las cuentas de los marcos de referencia (RFC 0013 §3.6 a §3.8; interno). Funciones puras: ni red,
// ni hilos, ni reloj. Es python/agmen/frames_math.py, con los mismos nombres.
//
// Metros y radianes, ejes de mano derecha, y una rotación es (x, y, z, w), con w al final. `Rigid` es la pose de un
// marco (el hijo) visto desde otro (el padre), y también lo que lleva los puntos del hijo al padre.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <map>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include "agmen/frames.hpp"

namespace agmen::frames {

using Vector = std::array<double, 3>;
using Rotation = std::array<double, 4>;   // x, y, z, w

struct Rigid {
    Vector translation{0.0, 0.0, 0.0};
    Rotation rotation{0.0, 0.0, 0.0, 1.0};

    friend bool operator==(const Rigid&, const Rigid&) = default;
};

/// Una pose, una articulación o un marco con números que no valen (NaN, un cuaternión que no mide 1...).
class BadSample : public std::invalid_argument {
public:
    using std::invalid_argument::invalid_argument;
};

/// El mismo vector, con longitud 1. BadSample si es cero o no es finito.
[[nodiscard]] Vector unit(const Vector& v);
[[nodiscard]] Rotation unit(const Rotation& v);
[[nodiscard]] Vector rotate(const Rotation& q, const Vector& v);
/// a · b. Con a = abuelo ← padre y b = padre ← hijo, da abuelo ← hijo.
[[nodiscard]] Rigid compose(const Rigid& a, const Rigid& b);
[[nodiscard]] Rigid inverse(const Rigid& t);
[[nodiscard]] Vector apply(const Rigid& t, const Vector& point);
/// El giro que está a `u` (0 a 1) del camino más corto de `a` a `b`, a velocidad constante.
[[nodiscard]] Rotation slerp(const Rotation& a, const Rotation& b, double u);
/// Lo que hay a `u` (0 a 1) entre dos números, en línea recta.
[[nodiscard]] double line(double a, double b, double u);
[[nodiscard]] Rigid interpolate(const Rigid& a, const Rigid& b, double u);
/// Un Rigid desde los campos de un mensaje. BadSample con números que no valen (§3.7).
[[nodiscard]] Rigid rigid(const msgs::Vector3& translation, const msgs::Quaternion& rotation);

/// Un marco del camino, con lo fijo ya revisado: cómo se ve desde su padre cuando se sabe qué lo mueve.
struct Step {
    msgs::FrameKind kind = msgs::FrameKind::FIXED;
    msgs::JointType joint_type = msgs::JointType::REVOLUTE;
    Rigid fixed;
    Vector axis{};   // mide 1

    explicit Step(const msgs::Frame& frame);
    [[nodiscard]] Rigid moved_by(double position) const;   // JOINT
};

/// El camino entre dos marcos: los que hay que subir desde el origen (`up`) y desde el destino (`down`) hasta el
/// antepasado común, que no está en ninguna de las dos listas.
struct Path {
    std::vector<const msgs::Frame*> up, down;
    /// Por cada marco que se mueve, primero los de `up`: el marco y el topic del que sale su pose.
    std::vector<std::pair<const msgs::Frame*, std::string>> sources;

    /// Los topics que hay que escuchar, sin repetir.
    [[nodiscard]] std::vector<std::string> topics() const;
};

/// Un FrameTree listo para consultarlo. El que llega por la red pasa antes por checked_tree. Uno mal armado da un
/// FrameError, nunca un bucle.
class Tree {
public:
    explicit Tree(msgs::FrameTree message);
    Tree(const Tree&) = delete;   // sus índices apuntan a su mensaje
    Tree& operator=(const Tree&) = delete;

    struct Joint {
        const msgs::JointGroup* group;
        std::size_t index;   // en qué lugar de names está
    };

    /// El camino de `source` a `target`. FrameError: UNKNOWN_FRAME, NO_PATH, o NO_DATA si lo mueve una articulación
    /// sin quien diga dónde está.
    [[nodiscard]] Path path(std::string_view source, std::string_view target) const;
    /// El camino, si ya se tiene lo que hay de cada uno hasta su raíz (ancestry).
    [[nodiscard]] Path between(std::string_view source, std::string_view target, std::vector<const msgs::Frame*> ups,
                               std::vector<const msgs::Frame*> downs) const;
    [[nodiscard]] bool has(std::string_view name) const { return frames_.contains(name); }
    [[nodiscard]] const msgs::Frame& find(std::string_view name) const;
    /// El marco, su padre, el padre de su padre... hasta la raíz. FrameError si no llega a una raíz.
    [[nodiscard]] std::vector<const msgs::Frame*> ancestry(std::string_view name) const;
    /// De qué topic sale la posición de un marco que se mueve. FrameError si nadie la dice.
    [[nodiscard]] std::string topic_of(const msgs::Frame& frame) const;
    /// El marco más parecido a ese nombre, en palabras; "" si ninguno se parece. `others`: más nombres donde buscar.
    [[nodiscard]] std::string meant(std::string_view name, const std::vector<std::string>& others = {}) const;
    [[nodiscard]] std::string names() const;
    [[nodiscard]] const Joint* joint(std::string_view name) const;
    [[nodiscard]] const msgs::FrameTree& message() const { return message_; }

private:
    msgs::FrameTree message_;
    std::map<std::string_view, const msgs::Frame*> frames_;
    std::map<std::string_view, Joint> joints_;
};

}  // namespace agmen::frames
