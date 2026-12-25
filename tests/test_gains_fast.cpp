// <agmen/gains.hpp> en un programa compilado con -ffast-math (GCC y clang) o /fp:fast (MSVC), como puede estarlo un
// driver: ahí el compilador supone que no hay NaN ni infinitos y std::isnan da siempre false. El respaldo se rechaza
// igual, con los mismos textos, y fill() sigue cambiando los NaN: ninguno llega al motor.
//
// Aquí tampoco se puede usar std::isnan ni pasar un NaN por valor: todo se revisa por sus bits. Cada valor se prueba
// como constante y leído al correr, porque el compilador trata distinto uno y otro.
#include <agmen/gains.hpp>

#include <array>
#include <bit>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#if !defined(__FAST_MATH__) && !defined(_M_FP_FAST)
#error "esta prueba se compila con -ffast-math o /fp:fast (CMakeLists.txt)"
#endif

namespace {

int g_failures = 0;

#define CHECK(cond)                                                                 \
    do {                                                                            \
        if (!(cond)) {                                                              \
            std::fprintf(stderr, "  FALLA %s:%d: %s\n", __FILE__, __LINE__, #cond); \
            ++g_failures;                                                           \
        }                                                                           \
    } while (0)

void check_eq(const std::string& got, const std::string& want) {
    if (got == want) return;
    std::fprintf(stderr, "  FALLA:\n    salió    %s\n    esperado %s\n", got.c_str(), want.c_str());
    ++g_failures;
}

template <std::size_t N>
std::array<std::uint32_t, N> bits(const std::array<float, N>& values) {
    std::array<std::uint32_t, N> out{};
    std::memcpy(out.data(), values.data(), sizeof out);
    return out;
}

/// El error de pedir las ganancias con ese respaldo, o "" si no hubo.
std::string error_of(const agmen::GainFallback& kp, const agmen::GainFallback& kd) {
    try {
        (void)agmen::joint_gains<2>("/a", kp, kd);
    } catch (const agmen::GainsError& e) {
        return e.what();
    }
    return "";
}

std::string bad(const std::string& key, const std::string& problem) {
    return "ganancias de '/a': el " + key + " del driver no vale: " + problem +
           ". Es un número ≥ 0 para todas las articulaciones o una lista con uno por articulación (2 en total)";
}

constexpr std::uint64_t kNaN64 = 0x7FF8000000000000U, kInf64 = 0x7FF0000000000000U, kSign64 = 0x8000000000000000U;
constexpr std::uint32_t kNaN32 = 0x7FC00000U, kInf32 = 0x7F800000U, kSign32 = 0x80000000U;

/// Un número con esos bits que el compilador no conoce.
template <class F, class U>
void load(F& out, U pattern) {
    volatile U hidden = pattern;
    const U seen = hidden;
    std::memcpy(&out, &seen, sizeof out);
}

struct Case {
    std::uint64_t f64;
    std::uint32_t f32;
    const char* shown;   // cómo termina el error: "= nan no es un número finito"
};

constexpr std::array<Case, 6> kBad{{
    {kNaN64, kNaN32, " = nan no es un número finito"},
    {kNaN64 | kSign64 | 1U, kNaN32 | kSign32 | 1U, " = nan no es un número finito"},
    {kInf64, kInf32, " = inf no es un número finito"},
    {kInf64 | kSign64, kInf32 | kSign32, " = -inf no es un número finito"},
    {0xBFE0000000000000U, 0xBF000000U, " = -0.5 es negativo"},
    {0xC034000000000000U, 0xC1A00000U, " = -20 es negativo"},
}};

void test_bad_at_runtime() {
    for (const Case& c : kBad) {
        const std::string shown = c.shown;
        double d = 0;
        float f = 0;
        load(d, c.f64);
        load(f, c.f32);
        check_eq(error_of(d, 0.5), bad("kp", "kp" + shown));
        check_eq(error_of(f, 0.5), bad("kp", "kp" + shown));
        check_eq(error_of(20, f), bad("kd", "kd" + shown));
        std::array<float, 2> array{1.0f, 1.0f};
        std::vector<double> vector{1.0, 1.0};
        double c_array[2] = {1.0, 1.0};
        load(array[1], c.f32);
        load(vector[0], c.f64);
        load(c_array[1], c.f64);
        check_eq(error_of(array, 0.5), bad("kp", "kp[1]" + shown));
        check_eq(error_of(vector, 0.5), bad("kp", "kp[0]" + shown));
        check_eq(error_of(20, c_array), bad("kd", "kd[1]" + shown));
        check_eq(error_of({1.0, d}, 0.5), bad("kp", "kp[1]" + shown));
    }
}

template <std::size_t I>
void test_bad_constant() {
    static constexpr double kD = std::bit_cast<double>(kBad[I].f64);
    static constexpr float kF = std::bit_cast<float>(kBad[I].f32);
    static constexpr float kList[2] = {1.0f, std::bit_cast<float>(kBad[I].f32)};
    const std::string shown = kBad[I].shown;
    check_eq(error_of(kD, 0.5), bad("kp", "kp" + shown));
    check_eq(error_of(kF, 0.5), bad("kp", "kp" + shown));
    check_eq(error_of(20, kList), bad("kd", "kd[1]" + shown));
}

void test_good() {
    double minus_zero = 0;
    float minus_zero_f = 0;
    load(minus_zero, kSign64);
    load(minus_zero_f, kSign32);
    const std::array<std::uint32_t, 2> zeros{0U, 0U};
    const auto a = agmen::joint_gains<2>("/a", minus_zero, minus_zero_f);
    CHECK(bits(a.kp) == zeros && bits(a.kd) == zeros);
    const auto b = agmen::joint_gains<2>("/a", -0.0, {-0.0, 0.5});
    CHECK(bits(b.kp) == zeros);
    CHECK((bits(b.kd) == std::array<std::uint32_t, 2>{0U, 0x3F000000U}));
    check_eq(error_of(1e39, 1), bad("kp", "kp = 1e+39 no cabe en un f32 (máximo 3.40282e+38)"));
}

void test_fill() {
    const auto g = agmen::joint_gains<2>("/a", {20.0, 25.0}, 0.5);
    agmen::msgs::JointCommand<2> cmd;
    for (float& v : cmd.kp) load(v, kNaN32);
    load(cmd.kd[0], kNaN32 | kSign32 | 1U);   // otro NaN: con signo y con otros bits
    load(cmd.kd[1], 0U);                      // un cero que mandó alguien se respeta
    load(cmd.position[0], kNaN32);
    load(cmd.position[1], 0x3F800000U);
    const auto out = g.fill(cmd);
    CHECK((bits(out.kp) == std::array<std::uint32_t, 2>{0x41A00000U, 0x41C80000U}));
    CHECK((bits(out.kd) == std::array<std::uint32_t, 2>{0x3F000000U, 0U}));
    CHECK(bits(out.position) == bits(cmd.position));
}

}  // namespace

int main() {
    agmen::platform::init_console();
    agmen::log::set_sink([](std::string_view) {});
#ifdef _WIN32
    CHECK(_putenv_s("AGMEN_JOINT_GAINS", "-") == 0);
#else
    CHECK(setenv("AGMEN_JOINT_GAINS", "-", 1) == 0);
#endif
    test_bad_at_runtime();
    test_bad_constant<0>();
    test_bad_constant<1>();
    test_bad_constant<2>();
    test_bad_constant<3>();
    test_bad_constant<4>();
    test_bad_constant<5>();
    test_good();
    test_fill();
    agmen::log::set_sink({});
    if (g_failures == 0) std::printf("ganancias con -ffast-math: todo bien\n");
    return g_failures == 0 ? 0 : 1;
}
