// El compañero de C++ de scripts/marcos_interop.py: consulta marcos con agmen::Frames, lo mismo que el script con
// agmen.frames de Python.
//   marcos_peer     escucha /laser (Pose) con frames.on y lee consultas de la entrada, una por línea:
//                     "C source target at"                    → "R motivo|x y z qx qy qz qw|held|texto"
//                     "D source t1 target t2 fixed"           → igual, con dos instantes
//                     "O"                                     → "O t_data:x t_data:x ..." (lo que entregó frames.on)
//                     "U topic"                               → "U n": cuántas muestras de ese topic usa
//                     "B topic"                               → "B n": cuántas no se pudieron usar (BAD_SAMPLE)
//                   at, t1 y t2 son ns, o LATEST. Termina al cerrarse la entrada.
#include <agmen/frames.hpp>

#include <cstdio>
#include <exception>
#include <iostream>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>

namespace {

agmen::Instant instant(const std::string& s) {
    if (s == "LATEST") return agmen::LATEST;
    return std::stoll(s);
}

void show(const agmen::FrameResult& r) {
    const agmen::msgs::Transform t = r.transform.value_or(agmen::msgs::Transform{});
    std::printf("R %s|%.17g %.17g %.17g %.17g %.17g %.17g %.17g|%d|%s\n", std::string(r.reason).c_str(), t.translation.x,
                t.translation.y, t.translation.z, t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w, r.held ? 1 : 0,
                r.text.c_str());
}

int run() {
    agmen::Node node("marcos_cpp");
    agmen::Frames frames(node);
    std::mutex mu;
    std::ostringstream delivered;
    delivered.precision(17);
    frames.on<agmen::msgs::Pose>("/laser", [&](const agmen::Sample<agmen::msgs::Pose>& s, const agmen::FrameResult& r) {
        std::lock_guard lock(mu);
        delivered << ' ' << s.envelope.t_data << ':' << r.apply_pose(s.message).position.x;
    }, {.target = "odom", .max_wait = std::chrono::seconds(20), .queue = 1000});
    std::thread spinning([&] { node.spin(); });
    std::puts("listo");
    std::fflush(stdout);
    std::string line;
    while (std::getline(std::cin, line)) {
        std::istringstream in(line);
        std::string op, a, b, c, d, e;
        in >> op >> a >> b >> c >> d >> e;
        if (op == "C") {
            show(frames.lookup({.source = a, .target = b, .at = instant(c)}));
        } else if (op == "D") {
            show(frames.lookup({.source = a, .source_time = instant(b), .target = c, .target_time = instant(d), .fixed = e}));
        } else if (op == "O") {
            std::lock_guard lock(mu);
            std::printf("O%s\n", delivered.str().c_str());
        } else if (op == "U") {
            unsigned long long used = 0;
            for (const auto& t : frames.topics()) {
                if (t.topic == a) used = t.used;
            }
            std::printf("U %llu\n", used);
        } else if (op == "B") {
            unsigned long long bad = 0;
            for (const auto& t : frames.topics()) {
                if (const auto it = t.discarded.find("BAD_SAMPLE"); t.topic == a && it != t.discarded.end()) bad = it->second;
            }
            std::printf("B %llu\n", bad);
        }
        std::fflush(stdout);
    }
    node.stop();
    spinning.join();
    return 0;
}

}  // namespace

int main() {
    try {
        return run();
    } catch (const std::exception& e) {
        std::fprintf(stderr, "marcos_peer: %s\n", e.what());
        return 1;
    }
}
