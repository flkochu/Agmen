// agmen/trajectory.hpp — ¿es coherente esta trayectoria? (RFC 0013 §3.5, D16).
//
// Quien mueve el robot la revisa antes de usarla: una trayectoria incoherente
// da un error claro, nunca un movimiento inventado.
//
//     #include <agmen/trajectory.hpp>
//
//     void mover(const agmen::msgs::JointTrajectory& t) {
//         agmen::msgs::check(t);          // WireError si no es coherente: dice por qué
//         const std::size_t T = t.time_from_start.size();
//         const std::size_t N = static_cast<std::size_t>(t.positions.shape[1]);
//         // positions.data[k * N + j]: la articulación j en el instante k
//     }
//
// Las mismas reglas y los mismos textos que JointTrajectory.check() en Python
// (agmen/_arrays.py); se prueban con los mismos casos (tests/vectors/grandes.txt).
#pragma once

#include <agmen/msgs.hpp>

#include <bit>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <string>
#include <string_view>
#include <vector>

namespace agmen::msgs {

namespace trajectory_detail {

[[noreturn]] inline void fail(const std::string& why) {
    throw wire::WireError(wire::WireError::Kind::BadValue, "JointTrajectory: " + why);
}

/// "[4, 3]"
[[nodiscard]] inline std::string show(const std::vector<std::int32_t>& shape) {
    std::string out = "[";
    for (std::size_t k = 0; k < shape.size(); ++k) out += (k == 0 ? "" : ", ") + std::to_string(shape[k]);
    return out + "]";
}

/// Error si el tensor no tiene dos dimensiones o sus datos no son los de su forma.
inline void check_shape(std::string_view name, const Tensor<float>& m) {
    const std::string tiene = std::string(name) + " tiene forma " + show(m.shape);
    if (m.shape.size() != 2 || m.shape[0] < 0 || m.shape[1] < 0) fail(tiene + ": debe ser [T, N]");
    if (static_cast<std::uint64_t>(m.shape[0]) * static_cast<std::uint64_t>(m.shape[1]) != m.data.size()) {
        fail(tiene + " y trae " + std::to_string(m.data.size()) + " datos");
    }
}

/// Se mira por bits: con -ffast-math, std::isnan y std::isinf no sirven (ver <agmen/gains.hpp>).
inline void check_finite(std::string_view name, const Tensor<float>& m, bool nan_ok) {
    const auto find = [&](bool nan) {
        const std::size_t columns = static_cast<std::size_t>(m.shape[1]);
        for (std::size_t k = 0; k < m.data.size(); ++k) {
            const std::uint32_t bits = std::bit_cast<std::uint32_t>(m.data[k]) & 0x7FFFFFFFU;
            if (nan ? bits > 0x7F800000U : bits == 0x7F800000U) {
                fail(std::string(name) + "[" + std::to_string(k / columns) + ", " + std::to_string(k % columns) +
                     "] es " + (nan ? "NaN" : "infinito"));
            }
        }
    };
    if (!nan_ok) find(true);
    find(false);
}

}  // namespace trajectory_detail

/// Revisa que la trayectoria sea coherente; si no, WireError (BadValue) dice por qué. Quien mueve el robot la llama
/// con cada trayectoria que recibe, antes de moverlo: decodificar no la revisa.
///   - joints dice de qué grupo de [[joints]] es;
///   - positions es [T, N], con T instantes en time_from_start y al menos uno;
///   - velocities, accelerations y effort son [T, N] o están vacíos;
///   - los instantes van en orden, sin repetirse, desde 0 o después, y sumados a timestamp caben en un time
///     (así timestamp + time_from_start[k] nunca se desborda);
///   - ninguna posición es NaN ni infinita; en los demás, NaN es "no lo mando" e infinito es un error.
/// No revisa que N ni los límites sean los de tu robot: eso lo sabe quien lo mueve.
inline void check(const JointTrajectory& t) {
    using trajectory_detail::fail;
    using trajectory_detail::show;
    if (t.joints.empty()) {
        fail("no dice qué articulaciones mueve (joints está vacío): pon el nombre de su grupo de [[joints]]");
    }
    const std::string instantes = std::to_string(t.time_from_start.size());
    if (t.time_from_start.empty()) fail("no trae ningún instante (time_from_start está vacío)");
    trajectory_detail::check_shape("positions", t.positions);
    const auto& shape = t.positions.shape;
    if (static_cast<std::size_t>(shape[0]) != t.time_from_start.size()) {
        fail("positions tiene forma " + show(shape) + " y time_from_start trae " + instantes + " instantes: debe ser [" +
             instantes + ", N], un renglón por instante");
    }
    if (shape[1] == 0) fail("positions tiene forma " + show(shape) + ": no trae ninguna articulación");
    std::int64_t before = -1;
    for (std::size_t k = 0; k < t.time_from_start.size(); ++k) {
        const std::int64_t now = t.time_from_start[k];
        const auto es = [&] { return "time_from_start[" + std::to_string(k) + "] es " + std::to_string(now) + " ns"; };
        if (now < 0) fail(es() + ": no puede ser negativo");
        if (now <= before) {
            fail(es() + " y el anterior " + std::to_string(before) + " ns: cada instante va después del anterior");
        }
        constexpr std::int64_t max = std::numeric_limits<std::int64_t>::max();
        if (t.timestamp > 0 && now > max - t.timestamp) {
            fail(es() + " y sumado a timestamp (" + std::to_string(t.timestamp) + ") no cabe en un time (hasta " +
                 std::to_string(max) + " ns)");
        }
        before = now;
    }
    trajectory_detail::check_finite("positions", t.positions, false);
    const auto other = [&](std::string_view name, const Tensor<float>& m) {
        trajectory_detail::check_shape(name, m);
        if (m.data.empty()) return;   // vacío: no se manda
        if (m.shape != shape) {
            fail(std::string(name) + " tiene forma " + show(m.shape) + " y positions " + show(shape) +
                 ": debe ser igual, o estar vacío");
        }
        trajectory_detail::check_finite(name, m, true);
    };
    other("velocities", t.velocities);
    other("accelerations", t.accelerations);
    other("effort", t.effort);
}

}  // namespace agmen::msgs
