// <agmen/trajectory.hpp> compilado como lo haría un driver con -ffast-math: un NaN o un infinito en la trayectoria
// no debe pasar la revisión (con -ffast-math, std::isnan y std::isinf contestan que no).
#include <agmen/trajectory.hpp>

#include <bit>
#include <cstdint>
#include <cstdio>

int main(int argc, char**) {
    int failures = 0;
    const auto sign = static_cast<std::uint32_t>(argc > 5);   // que no se pueda calcular al compilar
    for (const std::uint32_t bits : {0x7FC00000U, 0x7F800001U, 0xFFC00000U, 0x7F800000U, 0xFF800000U}) {
        for (const bool en_velocidad : {false, true}) {
            agmen::msgs::JointTrajectory t;
            t.joints = "brazo";
            t.time_from_start = {0, 1};
            t.positions = {{2, 1}, {0.5f, 1.0f}};
            t.velocities = {{2, 1}, {0.5f, 1.0f}};
            agmen::msgs::check(t);
            (en_velocidad ? t.velocities : t.positions).data[1] = std::bit_cast<float>(bits ^ sign);
            bool rechazada = false;
            try {
                agmen::msgs::check(t);
            } catch (const agmen::wire::WireError&) {
                rechazada = true;
            }
            const bool es_nan = (bits & 0x7FFFFFFFU) > 0x7F800000U;
            if (rechazada == (en_velocidad && es_nan)) {   // en velocities, NaN es "no lo mando"
                std::fprintf(stderr, "  FALLA con 0x%08x (velocidad: %d)\n", bits, en_velocidad);
                ++failures;
            }
        }
    }
    if (failures == 0) std::puts("todo bien");
    return failures == 0 ? 0 : 1;
}
