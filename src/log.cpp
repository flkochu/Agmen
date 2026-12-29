#include "agmen/log.hpp"

#include <cstdio>
#include <memory>
#include <mutex>
#include <string>

namespace agmen::log {
namespace {

struct Sink {
    std::mutex mu;
    std::shared_ptr<std::function<void(std::string_view)>> fn;
};

Sink& sink() {
    static Sink* s = new Sink();   // nunca se destruye: hilos de fondo pueden avisar al salir
    return *s;
}

}  // namespace

void write(std::string_view line) {
    std::shared_ptr<std::function<void(std::string_view)>> fn;
    {
        std::lock_guard lock(sink().mu);
        fn = sink().fn;
    }
    if (fn && *fn) {
        (*fn)(line);
        return;
    }
    // La línea y su salto en una sola escritura: con agmen run, stdout y stderr van al mismo tubo, y lo que escriba
    // otro hilo entre las dos quedaría pegado a esta línea.
    std::string whole;
    whole.reserve(line.size() + 1);
    whole.append(line).push_back('\n');
    std::fwrite(whole.data(), 1, whole.size(), stderr);
    std::fflush(stderr);
}

void set_sink(std::function<void(std::string_view)> fn) {
    std::lock_guard lock(sink().mu);
    sink().fn = fn ? std::make_shared<std::function<void(std::string_view)>>(std::move(fn)) : nullptr;
}

}  // namespace agmen::log
