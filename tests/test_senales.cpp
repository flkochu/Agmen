// Las señales y spin() (src/node.cpp): un segundo Ctrl+C solo mata al nodo si llega al menos 1 s después del
// primero, y la orden de detener los motores, que va después de spin(), siempre alcanza a salir.
// Con procesos de verdad: cada caso corre en otro proceso (este mismo programa con el nombre del caso), que dice
// "listo" al girar, "orden" al empezar a detener y "detenido" al terminar. Las esperas de la prueba son pisos o
// tienen de sobra; si la segunda señal salió más tarde de lo que pide el caso, el intento no cuenta y se repite.
#include <cerrno>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <utility>

#include "agmen/clock.hpp"
#include "agmen/node.hpp"
#include "agmen/platform.hpp"

#ifndef _WIN32
#  include <fcntl.h>
#  include <poll.h>
#  include <sys/wait.h>
#  include <unistd.h>
#endif

namespace {

using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;

int g_failures = 0;

#define CHECK(cond)                                                                 \
    do {                                                                            \
        if (!(cond)) {                                                              \
            std::fprintf(stderr, "FALLA %s:%d: %s\n", __FILE__, __LINE__, #cond); \
            ++g_failures;                                                           \
        }                                                                           \
    } while (0)

#ifdef _WIN32

extern "C" void mio(int) {}

// Aquí solo raise(), que pasa por el mismo manejador: Ctrl+Break entre procesos lo prueba python/test_signals.py.
void en_windows() {
    CHECK(std::signal(SIGBREAK, mio) != SIG_ERR);
    for (int vuelta = 0; vuelta < 2; ++vuelta) {
        agmen::Node node("senales");
        node.every(5ms, [] {});
        std::thread t([] {
            std::this_thread::sleep_for(100ms);
            std::raise(SIGBREAK);
            std::raise(SIGBREAK);   // sin el plazo, saldría con 3
        });
        node.spin();
        t.join();
        std::raise(SIGBREAK);       // después de spin(), antes de 1 s
        std::this_thread::sleep_for(1100ms);
        std::raise(SIGBREAK);       // repone el de antes de spin() y se la entrega
        CHECK(std::signal(SIGBREAK, mio) == SIG_DFL);   // el CRT repone SIG_DFL antes de llamar a mio
    }
    std::puts("  en Windows solo se prueba raise(): lo demás usa kill(), fork() y sigaction()");
}

#else

extern "C" void otro(int) {}

void di(const char* s) {
    std::puts(s);
    std::fflush(stdout);
}

// Un ciclo que no vuelve. Con ThreadSanitizer las señales se entregan al llamar al sistema: ahí, sueños cortos.
[[noreturn]] void trabado() {
    volatile unsigned n = 0;
    for (;;) {
        const unsigned v = n;
        n = v + 1;
#if defined(__SANITIZE_THREAD__)
        std::this_thread::sleep_for(1ms);
#endif
    }
}

void duerme(std::chrono::nanoseconds d) {
    const auto fin = Clock::now() + d;
    while (Clock::now() < fin) std::this_thread::sleep_for(5ms);
}

struct sigaction actual(int sig) {
    struct sigaction a{};
    sigaction(sig, nullptr, &a);
    return a;
}

void info(int, siginfo_t*, void*) {}

volatile std::sig_atomic_t g_mias = 0;
extern "C" void cuenta(int) { g_mias = g_mias + 1; }

void gira(agmen::Node& node) {
    node.every(5ms, [dicho = false]() mutable {   // por valor: el nodo puede volver a girar después
        if (!dicho) di("listo");
        dicho = true;
    });
    node.spin();
}

// ---- los casos (el proceso hijo) ----
int caso(const std::string& c) {
    alarm(60);   // si quien lo lanzó se muere, que un caso trabado no se quede para siempre
    if (c == "rapido" || c == "despues") {   // la orden de detener va después de spin(): 1.5 s, o nunca acaba
        {
            agmen::Node node("senales");
            gira(node);
        }
        di("orden");       // el Node ya se destruyó
        if (c == "despues") trabado();
        duerme(1500ms);
        di("detenido");
        return 0;
    }
    if (c == "dentro" || c == "trabado" || c == "lento") {   // las señales llegan con una función del nodo corriendo
        agmen::Node node("senales");
        node.every(5ms, [&] {
            di("listo");
            if (c == "trabado") trabado();
            duerme(c == "lento" ? 4300ms : 1500ms);
        });
        node.spin();
        di("orden");
        di("detenido");
        return 0;
    }
    if (c == "dos_a_la_vez") {   // otro spin() empieza y termina mientras este gira: este sigue protegido
        agmen::Node corto("corto");
        {
            agmen::Node node("senales");
            node.every(5ms, [&, hecho = false]() mutable {
                if (hecho) return;
                hecho = true;
                std::thread([&] { corto.spin_for(20ms); }).join();
                di("listo");
            });
            node.spin();
        }
        di("orden");
        duerme(1500ms);
        di("detenido");
        return 0;
    }
    if (c == "pausa" || c == "pausa_despues") {   // el reloj de Agmen detenido
        namespace ck = agmen::clock;
        ck::configure(ck::Mode::Sim, /*stepped=*/false, /*listen=*/false);
        ck::update(agmen::ClockMsg{.t = 1'000'000'000, .speed = 1.0, .paused = true});
        agmen::Node node("senales");
        node.every(5ms, [] { di("NO: el reloj está en pausa"); });
        std::thread t([] {
            duerme(200ms);
            di("listo");
        });
        node.spin();
        t.join();
        di("orden");
        if (c == "pausa_despues") trabado();
        duerme(1500ms);
        di("detenido");
        return 0;
    }
    if (c == "dos_spin" || c == "otro_hilo") {
        std::signal(SIGINT, cuenta);
        const auto corre = [] {
            agmen::Node node("senales");
            for (int i = 0; i < 2; ++i) {
                di("listo");
                node.every(5ms, [] {});
                node.spin();
                di("orden");
            }
        };
        if (c == "otro_hilo") std::thread(corre).join();
        else corre();
        while (g_mias == 0) std::this_thread::sleep_for(5ms);
        // El anterior es el original, no el que se quedó del primer spin().
        const bool bien = g_mias == 1 && actual(SIGINT).sa_handler == cuenta;
        di(bien ? "detenido" : "NO: no se repuso el manejador original");
        return 0;
    }
    if (c == "manejador_propio") {   // el que el programa pone después de spin() no se pisa
        agmen::Node node("senales");
        gira(node);
        std::signal(SIGINT, cuenta);
        di("orden");
        while (g_mias < 2) std::this_thread::sleep_for(5ms);
        node.spin_for(20ms);
        di(actual(SIGINT).sa_handler == cuenta ? "detenido" : "NO: se pisó el manejador del programa");
        return 0;
    }
    if (c == "hijos") {   // en el segundo de gracia, un hijo muere con su primer SIGINT, como siempre
        agmen::Node node("senales");
        gira(node);
        const pid_t con_fork = fork();
        if (con_fork == 0) {
            raise(SIGINT);
            _exit(0);
        }
        const pid_t con_exec = fork();
        if (con_exec == 0) {
            execlp("sh", "sh", "-c", "kill -INT $$; exit 0", static_cast<char*>(nullptr));
            _exit(9);
        }
        bool bien = true;
        for (const pid_t p : {con_fork, con_exec}) {
            int st = 0;
            while (waitpid(p, &st, 0) < 0 && errno == EINTR) {}
            bien = bien && WIFSIGNALED(st) && WTERMSIG(st) == SIGINT;
        }
        di("orden");
        di(bien ? "detenido" : "NO: un hijo ignoró SIGINT");
        return 0;
    }
    std::fprintf(stderr, "caso desconocido: %s\n", c.c_str());
    return 9;
}

// ---- el proceso que manda las señales ----
// TODA señal a otro proceso sale por manda_senal(), y solo si es un hijo directo de esta prueba que aún no se ha
// recogido. Un pid equivocado no es una falla cualquiera: kill(-1) le llega a todos los procesos de la máquina, y
// kill(0) a los de quien corre la prueba. Nunca se manda a un grupo.
int (*g_kill)(pid_t, int) = kill;   // la prueba del ayudante la sustituye

// Regresa por qué no la mandó ("" = la mandó).
std::string manda_senal(pid_t pid, int sig) {
    if (pid <= 1) return "no es el pid de un hijo vivo";
    siginfo_t info{};
    // WNOWAIT: solo pregunta, no lo recoge. Falla si no es hijo de este proceso o si ya se recogió.
    if (waitid(P_PID, static_cast<id_t>(pid), &info, WEXITED | WNOHANG | WNOWAIT) != 0) {
        return "no es hijo de esta prueba, o ya se recogió";
    }
    return g_kill(pid, sig) == 0 ? "" : "kill() falló";
}

struct Hijo {
    pid_t pid = -1;
    int fd = -1;
    std::string texto;

    Hijo(const char* yo, const std::string& c, bool con_timeout = false) {
        int p[2];
        if (pipe(p) != 0) std::abort();
        pid = fork();
        if (pid < 0) std::abort();
        if (pid == 0) {
            // `timeout` también le manda la señal a su grupo: que sea uno nuevo, nunca el de quien corre la prueba.
            if (setsid() < 0) _exit(126);
            dup2(p[1], 1);
            close(p[0]);
            close(p[1]);
            if (con_timeout) execlp("timeout", "timeout", "-s", "INT", "1", yo, c.c_str(), static_cast<char*>(nullptr));
            else execl(yo, yo, c.c_str(), static_cast<char*>(nullptr));
            _exit(127);
        }
        close(p[1]);
        fd = p[0];
    }
    ~Hijo() {
        if (pid > 0) {
            manda(SIGKILL);
            waitpid(pid, nullptr, 0);
        }
        close(fd);
    }
    Hijo(const Hijo&) = delete;
    Hijo& operator=(const Hijo&) = delete;

    // Espera a que diga `que` por vez número `veces`.
    bool dice(const char* que, int veces = 1) {
        const auto fin = Clock::now() + 30s;
        for (;;) {
            int n = 0;
            for (std::size_t at = 0; (at = texto.find(que, at)) != std::string::npos; ++at) ++n;
            if (n >= veces) return true;
            pollfd f{fd, POLLIN, 0};
            char buf[256];
            if (Clock::now() > fin || poll(&f, 1, 1000) < 0) return false;
            if (f.revents == 0) continue;
            const ssize_t r = read(fd, buf, sizeof buf);
            if (r <= 0) return false;
            texto.append(buf, static_cast<std::size_t>(r));
        }
    }
    void manda(int sig) const {
        const std::string por_que = manda_senal(pid, sig);
        if (por_que.empty()) return;
        std::fprintf(stderr, "FALLA: no mandé la señal %d al pid %d: %s\n", sig, static_cast<int>(pid), por_que.c_str());
        ++g_failures;
    }
    // Cómo terminó: el código, o -señal. nullopt = sigue vivo después de `limite`.
    std::optional<int> termina(std::chrono::milliseconds limite = 30s) {
        const auto fin = Clock::now() + limite;
        do {
            int st = 0;
            if (waitpid(pid, &st, WNOHANG) == pid) {
                pid = -1;
                (void)dice("\x01");   // lo que faltaba por leer
                return WIFSIGNALED(st) ? -WTERMSIG(st) : WEXITSTATUS(st);
            }
            std::this_thread::sleep_for(5ms);
        } while (Clock::now() < fin);
        return std::nullopt;
    }
};

const char* g_yo = nullptr;

void resultado(const char* que, std::optional<int> codigo, int esperado, const Hijo& h, bool detenido) {
    const bool bien = codigo == esperado && (h.texto.find("detenido") != std::string::npos) == detenido &&
                      h.texto.find("NO:") == std::string::npos;
    std::printf("  %s: %s\n", que, bien ? "bien" : "MAL");
    if (!bien) {
        std::fprintf(stderr, "FALLA %s: terminó con %s (esperaba %d); dijo:\n%s\n", que,
                     codigo ? std::to_string(*codigo).c_str() : "nada, sigue vivo", esperado, h.texto.c_str());
        ++g_failures;
    }
}

// La misma señal dos veces, separadas `espera` (< 1 s): cierra en orden.
void dos_seguidas(const std::string& c, int sig, std::chrono::milliseconds espera) {
    const std::string que = c + ", dos señales a " + std::to_string(espera.count()) + " ms";
    for (int intento = 0; intento < 20; ++intento) {
        Hijo h(g_yo, c);
        CHECK(h.dice("listo"));
        std::this_thread::sleep_for(20ms);
        const auto t0 = Clock::now();
        h.manda(sig);
        std::this_thread::sleep_until(t0 + espera);
        h.manda(sig);
        if (Clock::now() - t0 > espera + 50ms) continue;   // salió tarde: no prueba lo que dice
        resultado(que.c_str(), h.termina(), 0, h, true);
        return;
    }
    std::fprintf(stderr, "FALLA %s: la máquina está demasiado cargada para mandarlas a tiempo\n", que.c_str());
    ++g_failures;
}

// Trabado: a los 50 ms no muere; una sola señal 1.1 s después de la primera, sí.
void trabado_muere(const std::string& c, int sig) {
    Hijo h(g_yo, c);
    CHECK(h.dice("listo"));
    std::this_thread::sleep_for(20ms);
    h.manda(sig);
    if (c.find("despues") != std::string::npos) CHECK(h.dice("orden"));
    std::this_thread::sleep_for(1100ms);
    CHECK(!h.termina(0ms));
    h.manda(sig);
    resultado((c + ", una señal a 1.1 s").c_str(), h.termina(), -sig, h, false);
}

// El ayudante, sin mandar ninguna señal de verdad.
void test_manda_senal() {
    static int mandadas = 0;
    static pid_t a_quien = 0;
    g_kill = [](pid_t p, int) {
        ++mandadas;
        a_quien = p;
        return 0;
    };
    int p[2];
    if (pipe(p) != 0) std::abort();
    const pid_t hijo = fork();
    if (hijo < 0) std::abort();
    if (hijo == 0) {   // termina solo, cuando se cierra el pipe
        char c = 0;
        close(p[1]);
        while (read(p[0], &c, 1) < 0) {}
        _exit(0);
    }
    close(p[0]);
    for (const pid_t malo : {-1, 0, 1, -hijo, static_cast<int>(getpid()), static_cast<int>(getppid())}) {
        CHECK(!manda_senal(malo, SIGKILL).empty());
    }
    CHECK(mandadas == 0);
    CHECK(manda_senal(hijo, SIGKILL).empty());
    CHECK(mandadas == 1 && a_quien == hijo);
    close(p[1]);
    while (waitpid(hijo, nullptr, 0) < 0 && errno == EINTR) {}
    CHECK(!manda_senal(hijo, SIGKILL).empty());   // ya se recogió: ese pid puede ser de otro
    CHECK(mandadas == 1);
    g_kill = kill;
}

void en_posix() {
    for (const auto espera : {0ms, 50ms, 900ms}) {
        dos_seguidas("rapido", SIGINT, espera);
        dos_seguidas("dentro", SIGINT, espera);
    }
    dos_seguidas("rapido", SIGTERM, 50ms);
    dos_seguidas("pausa", SIGINT, 50ms);
    dos_seguidas("dos_a_la_vez", SIGINT, 50ms);
    trabado_muere("trabado", SIGINT);
    trabado_muere("trabado", SIGTERM);
    trabado_muere("despues", SIGINT);
    trabado_muere("pausa_despues", SIGINT);

    for (const auto& [una, otra] : {std::pair{SIGINT, SIGTERM}, std::pair{SIGTERM, SIGINT}}) {
        {   // dos distintas antes de 1 s (systemd y agmen run): tampoco cortan la orden de detener
            Hijo h(g_yo, "rapido");
            CHECK(h.dice("listo"));
            h.manda(una);
            CHECK(h.dice("orden"));
            std::this_thread::sleep_for(200ms);
            h.manda(otra);
            resultado("dos señales distintas a 0.2 s", h.termina(), 0, h, true);
        }
        {   // pasado 1 s, a media orden, una distinta mata, como siempre
            Hijo h(g_yo, "despues");
            CHECK(h.dice("listo"));
            h.manda(una);
            CHECK(h.dice("orden"));
            std::this_thread::sleep_for(1100ms);
            h.manda(otra);
            resultado("una distinta a 1.1 s, a media orden", h.termina(), -otra, h, false);
        }
    }
    {   // lo que hace agmen run: SIGINT, y SIGTERM a los 3 s. Un nodo que tarda 4.3 s alcanza a cerrar.
        Hijo h(g_yo, "lento");
        CHECK(h.dice("listo"));
        h.manda(SIGINT);
        std::this_thread::sleep_for(3s);
        h.manda(SIGTERM);
        resultado("SIGTERM 3 s después, con un nodo lento", h.termina(), 0, h, true);
    }
    {   // y con el nodo trabado dentro de spin(): la primera pide cerrar; ya pasado 1 s del Ctrl+C, la segunda mata
        Hijo h(g_yo, "trabado");
        CHECK(h.dice("listo"));
        h.manda(SIGINT);
        std::this_thread::sleep_for(1100ms);
        h.manda(SIGTERM);
        CHECK(!h.termina(200ms));
        h.manda(SIGTERM);
        resultado("dos SIGTERM juntos, 1.1 s después de un Ctrl+C", h.termina(), -SIGTERM, h, false);
    }
    for (const char* c : {"dos_spin", "otro_hilo"}) {   // cada spin() se detiene con la suya; luego, la original
        Hijo h(g_yo, c);
        for (int i = 1; i <= 2; ++i) {
            CHECK(h.dice("listo", i));
            std::this_thread::sleep_for(100ms);   // "listo" sale justo antes de spin()
            h.manda(SIGINT);
            CHECK(h.dice("orden", i));
        }
        h.manda(SIGINT);                          // antes de 1 s: se ignora
        std::this_thread::sleep_for(1100ms);
        h.manda(SIGINT);
        resultado(c, h.termina(), 0, h, true);
    }
    {
        Hijo h(g_yo, "manejador_propio");
        CHECK(h.dice("listo"));
        h.manda(SIGINT);
        CHECK(h.dice("orden"));
        h.manda(SIGINT);
        std::this_thread::sleep_for(1100ms);
        h.manda(SIGINT);
        resultado("manejador propio después de spin()", h.termina(), 0, h, true);
    }
    {
        Hijo h(g_yo, "hijos");
        CHECK(h.dice("listo"));
        h.manda(SIGINT);
        resultado("hijos de fork() y exec() en el segundo de gracia", h.termina(), 0, h, true);
    }
    {   // timeout manda la señal al proceso y a su grupo; al cumplirse el tiempo sale con 124
        Hijo h(g_yo, "rapido", true);
        const auto codigo = h.termina();
        if (codigo == 127) std::puts("  timeout -s INT: no hay `timeout`, se salta");
        else resultado("timeout -s INT", codigo, 124, h, true);
    }
}

// Sin señales, spin() deja las tres exactamente como estaban, también con dos nodos a la vez en dos hilos.
void repuestos() {
    struct sigaction a{};
    a.sa_sigaction = info;
    a.sa_flags = SA_SIGINFO | SA_NODEFER;
    sigaction(SIGINT, &a, nullptr);
    std::signal(SIGTERM, SIG_IGN);
    agmen::Node uno("uno"), dos("dos");
    uno.spin_for(10ms);
    std::thread t([&] { uno.spin_for(100ms); });
    std::this_thread::sleep_for(50ms);
    dos.spin_for(150ms);   // empieza después y termina después
    t.join();
    CHECK(actual(SIGINT).sa_sigaction == info);
    CHECK((actual(SIGINT).sa_flags & SA_SIGINFO) != 0);
    CHECK(actual(SIGTERM).sa_handler == SIG_IGN);
    // Lo que el programa pone mientras gira tampoco se pisa.
    uno.every(5ms, [&] {
        std::signal(SIGINT, otro);
        uno.stop();
    });
    uno.spin();
    CHECK(actual(SIGINT).sa_handler == otro);
    std::signal(SIGINT, SIG_DFL);
    std::signal(SIGTERM, SIG_DFL);
}

#endif

}  // namespace

int main(int argc, char** argv) {
#ifdef _WIN32
    agmen::platform::init_console();
    (void)argc;
    (void)argv;
    en_windows();
#else
    if (argc > 1) return caso(argv[1]);
    g_yo = argv[0];
    std::puts("test_senales");
    std::signal(SIGINT, SIG_DFL);   // si quien nos corre lo ignora, exec lo heredaría a los casos
    std::signal(SIGTERM, SIG_DFL);
    test_manda_senal();
    if (g_failures == 0) {   // si el ayudante falla, no se manda ninguna
        repuestos();
        en_posix();
    }
#endif
    if (g_failures != 0) {
        std::fprintf(stderr, "test_senales: %d fallas\n", g_failures);
        return 1;
    }
    std::puts("test_senales: todo bien");
    return 0;
}
