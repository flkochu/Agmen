// donde_caja.cpp — ¿dónde está la caja que vio la cámara? En C++ (capítulo 22).
#include <cstdio>

#include <agmen/frames.hpp>

int main() {
    agmen::Node node("donde_caja_cpp");
    agmen::Frames frames(node);   // después del nodo, y antes de node.spin()
    int cuenta = 0;

    // Te entrega cada mensaje cuando ya se puede llevar a odom, en el instante de su foto.
    frames.on<agmen::msgs::Pose>("/caja", [&](const agmen::Sample<agmen::msgs::Pose>& s, const agmen::FrameResult& r) {
        if (cuenta++ % 20 != 0) return;   // llegan 20 por segundo: con una basta
        const auto ahora = frames.lookup({.source = "camara_optical", .source_time = s.envelope.t_data,
                                          .target = "robot", .target_time = agmen::LATEST, .fixed = "odom"});
        if (!ahora) {
            std::printf("%s: %s\n", std::string(ahora.reason).c_str(), ahora.text.c_str());
        } else {
            const auto caja = s.message.position;
            std::printf("en odom: x = %.3f m, desde el robot de ahora: x = %.3f m\n", r.apply(caja).x,
                        ahora.apply(caja).x);
        }
        std::fflush(stdout);
    }, {.target = "odom"});

    node.spin();
}
