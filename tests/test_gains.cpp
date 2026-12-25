// Las ganancias de [[joints]] en C++ (<agmen/gains.hpp>, RFC 0013 §5.1, B2):
//   - contra los casos compartidos con Python (tests/vectors/ganancias.txt): los mismos bits de f32, la misma línea
//     y los mismos errores, palabra por palabra;
//   - la misma línea no se repite, y si las ganancias de un topic cambian, se dice;
//   - fill(): cambia los NaN de kp y kd, por articulación, y nada más;
//   - las formas de escribir el respaldo, y un programa con otro locale (coma decimal).
#include <agmen/gains.hpp>

#include <algorithm>
#include <array>
#include <bit>
#include <clocale>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <functional>
#include <limits>
#include <locale>
#include <map>
#include <string>
#include <thread>
#include <vector>

#ifndef AGMEN_GAINS_FILE
#error "CMake debe definir AGMEN_GAINS_FILE"
#endif

agmen::JointGains<2> gains_solo(std::string_view topic);   // test_gains_solo.cpp

namespace {

int g_failures = 0;

#define CHECK(cond)                                                                 \
    do {                                                                            \
        if (!(cond)) {                                                              \
            std::fprintf(stderr, "  FALLA %s:%d: %s\n", __FILE__, __LINE__, #cond); \
            ++g_failures;                                                           \
        }                                                                           \
    } while (0)

void check_eq(const std::string& what, const std::string& got, const std::string& want) {
    if (got == want) return;
    std::fprintf(stderr, "  FALLA %s:\n    salió    %s\n    esperado %s\n", what.c_str(), got.c_str(), want.c_str());
    ++g_failures;
}

void set_env(const std::string& value) {   // "" = sin la variable (en Windows, vacía es quitarla)
#ifdef _WIN32
    CHECK(_putenv_s("AGMEN_JOINT_GAINS", value.c_str()) == 0);
#else
    CHECK((value.empty() ? unsetenv("AGMEN_JOINT_GAINS") : setenv("AGMEN_JOINT_GAINS", value.c_str(), 1)) == 0);
#endif
}

std::vector<std::string> split(const std::string& text, char sep) {
    std::vector<std::string> out{""};
    for (const char c : text) {
        if (c == sep) {
            out.emplace_back();
        } else {
            out.back() += c;
        }
    }
    return out;
}

double number(const std::string& text) {
    if (text == "nan") return std::numeric_limits<double>::quiet_NaN();
    if (text == "inf") return std::numeric_limits<double>::infinity();
    if (text == "-inf") return -std::numeric_limits<double>::infinity();
    return std::strtod(text.c_str(), nullptr);
}

agmen::GainFallback fallback(const std::string& text) {
    if (text == "-") return {};
    if (text.find(',') == std::string::npos) return number(text);
    std::vector<double> list;
    for (const std::string& part : split(text, ',')) list.push_back(number(part));
    return list;
}

template <std::size_t N>
std::string bits(const std::array<float, N>& values) {
    std::string out;
    for (const float v : values) {
        char buf[16];
        std::snprintf(buf, sizeof buf, "%08x", static_cast<unsigned>(std::bit_cast<std::uint32_t>(v)));
        out += (out.empty() ? "" : ",") + std::string(buf);
    }
    return out;
}

/// "a" → "a,a,a" con n = 3; una lista queda igual.
std::string each(const std::string& text, std::size_t n) {
    if (text.empty() || text.find(',') != std::string::npos) return text;
    std::string out = text;
    for (std::size_t i = 1; i < n; ++i) out += "," + text;
    return out;
}

std::vector<std::string> g_lines;   // lo que dice agmen::log

struct Result {
    std::string error, kp, kd;
};

template <std::size_t N>
Result call(const std::string& topic, const std::string& kp, const std::string& kd) {
    try {
        const agmen::JointGains<N> g = agmen::joint_gains<N>(topic, fallback(kp), fallback(kd));
        return {"", bits(g.kp), bits(g.kd)};
    } catch (const agmen::GainsError& e) {
        return {e.what(), "", ""};
    }
}

/// Los casos de tests/vectors/ganancias.txt. La misma línea no se repite y casi todos usan /patas/cmd: aquí cada
/// caso cambia ese topic por uno suyo, también en el texto esperado.
void test_vectors() {
    std::ifstream file(AGMEN_GAINS_FILE, std::ios::binary);
    CHECK(file.good());
    int cases = 0;
    std::string line;
    while (std::getline(file, line)) {
        if (!line.empty() && line.back() == '\r') line.pop_back();
        if (line.empty() || line.front() == '#') continue;
        const std::vector<std::string> c = split(line, '\t');
        CHECK(c.size() == 10);
        if (c.size() != 10) continue;
        ++cases;
        std::string env = c[2], topic = c[3], want = c[9];
        const std::string fresh = "/caso" + std::to_string(cases) + "/cmd";
        for (std::string* text : {&env, &topic, &want}) {
            for (std::size_t at = 0; (at = text->find("/patas/cmd", at)) != std::string::npos; at += fresh.size()) {
                text->replace(at, 10, fresh);
            }
        }
        const std::map<std::string, std::function<Result()>> sizes{
            {"1", [&] { return call<1>(topic, c[5], c[6]); }},
            {"2", [&] { return call<2>(topic, c[5], c[6]); }},
            {"3", [&] { return call<3>(topic, c[5], c[6]); }},
            {"12", [&] { return call<12>(topic, c[5], c[6]); }},
        };
        CHECK(sizes.count(c[4]) == 1);
        set_env(env);
        g_lines.clear();
        const Result got = sizes.at(c[4])();
        const std::size_t n = static_cast<std::size_t>(std::atoi(c[4].c_str()));
        if (c[0] == "ok") {
            check_eq(c[1] + " (error)", got.error, "");
            check_eq(c[1] + " (kp)", got.kp, each(c[7], n));
            check_eq(c[1] + " (kd)", got.kd, each(c[8], n));
            CHECK(g_lines.size() == 1);
            check_eq(c[1] + " (línea)", g_lines.empty() ? "" : g_lines.front(), want);
            (void)sizes.at(c[4])();
            CHECK(g_lines.size() == 1);   // la misma línea no se repite
        } else {
            CHECK(c[0] == "error");
            check_eq(c[1] + " (error)", got.error, want);
            CHECK(g_lines.empty());       // un error no dice nada más
        }
    }
    CHECK(cases >= 60);
}

void test_fill() {
    set_env("/fill/cmd=3:41a00000,41c80000,42200000:3f000000");   // kp 20, 25, 40; kd 0.5
    const auto g = agmen::joint_gains<3>("/fill/cmd");
    CHECK((g.kp == std::array{20.0f, 25.0f, 40.0f} && g.kd == std::array{0.5f, 0.5f, 0.5f}));
    agmen::msgs::JointCommand<3> cmd;       // position, kp y kd en NaN
    cmd.position[1] = 1.5f;
    cmd.velocity[0] = std::numeric_limits<float>::quiet_NaN();
    cmd.effort[2] = -2.0f;
    cmd.kp[1] = 0.0f;                       // un cero que mandó alguien se respeta
    cmd.kd[2] = std::bit_cast<float>(std::uint32_t{0xFFC00001U});   // otro NaN: con signo y con otros bits
    const auto out = g.fill(cmd);
    CHECK((out.kp == std::array{20.0f, 0.0f, 40.0f} && out.kd == std::array{0.5f, 0.5f, 0.5f}));
    CHECK(bits(out.position) == bits(cmd.position) && std::isnan(out.position[0]));
    CHECK(bits(out.velocity) == bits(cmd.velocity) && bits(out.effort) == bits(cmd.effort));
    CHECK(std::isnan(cmd.kp[0]));           // el que llegó no cambia
}

/// Las constantes de un driver escritas dentro de su clase: sin constexpr, por referencia no enlazarían.
struct DriverConstants {
    static const int kKp = 20;
};

void test_fallback_forms() {
    set_env("-");
    const std::array<float, 2> array{1.5f, 2.5f};
    const std::vector<double> vector{1.5, 2.5};
    const std::array want{1.5f, 2.5f};
    CHECK(agmen::joint_gains<2>("/formas/a", array, vector).kp == want);
    CHECK(agmen::joint_gains<2>("/formas/a", array, vector).kd == want);
    CHECK(agmen::joint_gains<2>("/formas/a", {1.5, 2.5}, 3).kp == want);
    CHECK((agmen::joint_gains<2>("/formas/a", 1.5f, 3).kd == std::array{3.0f, 3.0f}));
    CHECK((gains_solo("/formas/b").kd == std::array{0.25f, 0.5f}));
    CHECK((agmen::joint_gains<2>("/formas/a", DriverConstants::kKp, 3).kp == std::array{20.0f, 20.0f}));
    static constexpr float kArray[2] = {1.5f, 2.5f};   // un arreglo de C
    const int ints[2] = {3, 4};
    CHECK(agmen::joint_gains<2>("/formas/a", kArray, ints).kp == want);
    CHECK((agmen::joint_gains<2>("/formas/a", kArray, ints).kd == std::array{3.0f, 4.0f}));
    static constexpr float kThree[3] = {1.0f, 2.0f, 3.0f};
    std::string error;
    try {
        (void)agmen::joint_gains<2>("/formas/a", kThree, 1);
    } catch (const agmen::GainsError& e) {
        error = e.what();
    }
    check_eq("arreglo de C de otro largo", error,
             "ganancias de '/formas/a': el kp del driver no vale: la lista tiene 3 y las articulaciones son 2. Es un "
             "número ≥ 0 para todas las articulaciones o una lista con uno por articulación (2 en total)");
    // `{}` es "no doy esa": si falta, es un error.
    set_env("/formas/c=2:3f800000:");
    CHECK((agmen::joint_gains<2>("/formas/c", {}, 3).kp == std::array{1.0f, 1.0f}));
    bool threw = false;
    try {
        (void)agmen::joint_gains<2>("/formas/c", 3, {});
    } catch (const agmen::GainsError&) {
        threw = true;
    }
    CHECK(threw);
}

void test_lines() {
    set_env("-");
    g_lines.clear();
    const auto say = [](const std::string& topic, int kp) { (void)agmen::joint_gains<1>(topic, kp, 1); };
    say("/lineas/a", 1);
    say("/lineas/a", 1);
    CHECK(g_lines.size() == 1);
    say("/lineas/a", 2);   // otras ganancias en el mismo topic: se dice
    say("/lineas/b", 1);
    say("/lineas/a", 1);
    CHECK(g_lines.size() == 3);
    CHECK(g_lines.size() == 3 && g_lines[1].find("ganancias de '/lineas/a': kp 2, kd 1 (") != std::string::npos);
    // Con el tope se olvidan las viejas: una línea se puede repetir, nunca callar.
    g_lines.clear();
    const int many = static_cast<int>(agmen::gains_detail::kSaidMax) * 2;
    for (int i = 0; i < many; ++i) say("/lineas/tope", i);
    CHECK(g_lines.size() == static_cast<std::size_t>(many));
    say("/lineas/tope", 0);
    CHECK(g_lines.size() == static_cast<std::size_t>(many) + 1);
    say("/lineas/tope", 0);
    CHECK(g_lines.size() == static_cast<std::size_t>(many) + 1);
}

/// El topic con un salto de línea al final no es válido (tampoco en Python).
void test_newline() {
    set_env("-");
    check_eq("salto de línea", call<2>("/a\n", "1", "1").error,
             "nombre de topic inválido '/a\n': empieza con '/' y usa letras, dígitos y '_' separados por '/', ej. /imu "
             "o /arca9/articulaciones");
}

/// Una coma decimal y puntos de millares, sin depender de los locales que tenga instalados el sistema.
struct Comma : std::numpunct<char> {
    char do_decimal_point() const override { return ','; }
    char do_thousands_sep() const override { return '.'; }
    std::string do_grouping() const override { return "\3"; }
};

void test_locale() {
    const std::locale before = std::locale::global(std::locale(std::locale::classic(), new Comma));
    const bool c_locale = std::setlocale(LC_NUMERIC, "de_DE.UTF-8") != nullptr;   // si está instalado
    set_env("/locale/cmd=12:447a2000:3f000000");   // 1000.5 y 0.5
    g_lines.clear();
    const auto g = agmen::joint_gains<12>("/locale/cmd");
    CHECK(g.kp[11] == 1000.5f && g.kd[0] == 0.5f);
    check_eq("con otro locale", g_lines.empty() ? "" : g_lines.front(),
             "[agmen] ganancias de '/locale/cmd': kp 1000.5, kd 0.5 (de [[joints]] en robot.toml)");
    std::locale::global(before);
    if (c_locale) (void)std::setlocale(LC_NUMERIC, "C");
}

void test_threads() {
    set_env("/hilos/cmd=2:3f800000:3f800000");
    g_lines.clear();
    std::vector<std::thread> threads;
    std::array<bool, 8> good{};
    for (std::size_t i = 0; i < good.size(); ++i) {
        threads.emplace_back([&good, i] { good[i] = agmen::joint_gains<2>("/hilos/cmd").kp[1] == 1.0f; });
    }
    for (std::thread& t : threads) t.join();
    CHECK(std::all_of(good.begin(), good.end(), [](bool b) { return b; }));
    CHECK(g_lines.size() == 1);   // solo un hilo escribe: el que la dijo
}

}  // namespace

int main() {
    agmen::platform::init_console();
    agmen::log::set_sink([](std::string_view line) { g_lines.emplace_back(line); });
    test_vectors();
    test_fill();
    test_fallback_forms();
    test_lines();
    test_newline();
    test_locale();
    test_threads();
    agmen::log::set_sink({});
    if (g_failures == 0) std::printf("ganancias: todo bien\n");
    return g_failures == 0 ? 0 : 1;
}
