// agmen::log::write — cada aviso sale en una sola escritura.
//
// agmen run junta la salida de un nodo en un mismo tubo. Si el salto de línea saliera aparte, lo que escribe otro hilo
// quedaría pegado al aviso: "…vacié el historial de robotNO_DATA: hay quien…" y luego una línea vacía.
#include <agmen/log.hpp>

#include <cstddef>
#include <cstdio>
#include <set>
#include <string>
#include <thread>

#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#else
#include <unistd.h>
#endif

namespace {

#ifdef _WIN32
int open_pipe(int* ends) { return _pipe(ends, 65536, _O_BINARY); }
int read_some(int fd, char* to, std::size_t n) { return _read(fd, to, static_cast<unsigned>(n)); }
int write_all(int fd, const std::string& s) { return _write(fd, s.data(), static_cast<unsigned>(s.size())); }
int copy_fd(int fd) { return _dup(fd); }
int replace_fd(int from, int to) { return _dup2(from, to); }
int close_fd(int fd) { return _close(fd); }
int stderr_fd() { return _fileno(stderr); }
#else
int open_pipe(int* ends) { return ::pipe(ends); }
int read_some(int fd, char* to, std::size_t n) { return static_cast<int>(::read(fd, to, n)); }
int write_all(int fd, const std::string& s) { return static_cast<int>(::write(fd, s.data(), s.size())); }
int copy_fd(int fd) { return ::dup(fd); }
int replace_fd(int from, int to) { return ::dup2(from, to); }
int close_fd(int fd) { return ::close(fd); }
int stderr_fd() { return ::fileno(stderr); }
#endif

// Lo que sale por stderr mientras dos hilos avisan y otro escribe en el mismo tubo por su cuenta (como stdout).
std::string capture(int lines) {
    int ends[2] = {-1, -1};
    if (open_pipe(ends) != 0) return "no se pudo abrir el tubo\n";
    std::fflush(stderr);
    const int saved = copy_fd(stderr_fd());
    if (replace_fd(ends[1], stderr_fd()) < 0) return "no se pudo cambiar stderr\n";

    std::string got;
    std::thread reader([&] {
        char buf[4096];
        for (int n = 0; (n = read_some(ends[0], buf, sizeof buf)) > 0;) got.append(buf, static_cast<std::size_t>(n));
    });
    auto warn = [lines](const char* text) {
        for (int i = 0; i < lines; ++i) agmen::log::write(text);
    };
    std::thread a(warn, "aviso uno");
    std::thread b(warn, "aviso dos");
    std::thread other([lines, fd = ends[1]] {
        for (int i = 0; i < lines; ++i) {
            if (write_all(fd, "otra salida\n") != 12) return;
        }
    });
    a.join();
    b.join();
    other.join();
    std::fflush(stderr);
    replace_fd(saved, stderr_fd());
    close_fd(saved);
    close_fd(ends[1]);
    reader.join();
    close_fd(ends[0]);
    return got;
}

}  // namespace

int main() {
    constexpr int kLines = 20000;
    const std::string got = capture(kLines);
    const std::set<std::string> good = {"aviso uno", "aviso dos", "otra salida"};
    int total = 0;
    int bad = 0;
    for (std::size_t at = 0; at < got.size();) {
        std::size_t end = got.find('\n', at);
        if (end == std::string::npos) end = got.size();
        const std::string line = got.substr(at, end - at);
        if (good.count(line) == 0 && ++bad <= 3) std::fprintf(stderr, "  FALLA: línea rota [%s]\n", line.c_str());
        ++total;
        at = end + 1;
    }
    if (bad != 0 || total != 3 * kLines) {
        std::fprintf(stderr, "test_log: %d líneas rotas de %d (se esperaban %d)\n", bad, total, 3 * kLines);
        return 1;
    }
    std::printf("test_log: todo bien\n");
    return 0;
}
