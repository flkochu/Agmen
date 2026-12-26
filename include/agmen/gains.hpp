// agmen/gains.hpp — las ganancias de [[joints]] para quien aplica un JointCommand<N> (RFC 0013 §5.1, B2).
//
// En un JointCommand<N>, un NaN en kp o kd quiere decir "usa las ganancias de [[joints]]" (robot.toml). El
// driver o el puente del simulador las pide una vez y rellena cada comando:
//
//     #include <agmen/gains.hpp>
//
//     const auto g = agmen::joint_gains<12>("/patas/cmd");              // las de [[joints]]
//     const auto g = agmen::joint_gains<12>("/patas/cmd", 20.0, 0.5);   // con las del driver de respaldo
//     agmen::msgs::JointCommand<12> cmd = g.fill(recibido);             // sin NaN en kp ni en kd
//
// Primero, las de [[joints]]; la que [[joints]] no declara sale del respaldo. kp y kd se resuelven por separado.
// Dice una línea con las que aplica y de dónde salen; la misma no se repite, pero si otra llamada aplica otras en
// ese topic, también se dice. Sin [[joints]] ni respaldo lanza GainsError: nunca ceros (kp = kd = 0 es par puro, y
// un robot de patas se cae). En Python es agmen.msgs.gains(topic, n, kp=…, kd=…), con las mismas reglas y los
// mismos textos, palabra por palabra.
//
// Va aparte de <agmen/joints.hpp> para que quien solo usa los mensajes no arrastre el resto del núcleo.
//
// Cómo llegan: agmen run (y agmen agent) pone en cada nodo que lanza la variable de entorno AGMEN_JOINT_GAINS, con
// los [[joints]] con `command` del perfil activo. Es interna, entre agmen run y la biblioteca: no es un formato de
// la red. La misma gramática está en python/agmen/joints.py, y las dos se prueban con los mismos textos
// (tests/vectors/ganancias.txt):
//
//   valor  = "-"                          ; lo lanzó agmen run y no hay ningún [[joints]] con command
//          / grupo *( ";" grupo )
//   grupo  = topic "=" n ":" lista ":" lista     ; el command, cuántas articulaciones, kp y kd
//   topic  = un topic válido (hub::check_topic): solo letras, dígitos, "_" y "/", que en las líneas del hub
//            tampoco llevan "%XX"
//   n      = de 1 a 3272, en decimal y sin ceros a la izquierda
//   lista  = ""                           ; robot.toml no declara esa ganancia
//          / f32                          ; la misma para todas
//          / f32 *( "," f32 )             ; una por articulación (n números)
//   f32    = 8 dígitos hexadecimales en minúsculas: los bits del f32 (finito y ≥ 0)
//
// Los bits y no "0.5": los dos lenguajes leen el mismo f32, sin redondeos ni locale. Ejemplo, 20 y 0.5 para 12:
//
//   /patas/cmd=12:41a00000:3f000000
//
// Sin la variable (o vacía: en Windows es lo mismo), al nodo no lo lanzó agmen run.
//
// Este header se compila con las opciones del driver. Con -ffast-math (o /fp:fast) el compilador supone que no hay
// NaN ni infinitos: std::isnan y std::isfinite no sirven, y en clang tampoco pasar un NaN por valor a una función.
// Por eso aquí los números que pueden ser NaN se toman por referencia y se clasifican por sus bits
// (tests/test_gains_fast.cpp).
#pragma once

#include <agmen/hubproto.hpp>
#include <agmen/joints.hpp>
#include <agmen/log.hpp>
#include <agmen/platform.hpp>

#include <algorithm>
#include <array>
#include <bit>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <limits>
#include <locale>
#include <map>
#include <mutex>
#include <optional>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <type_traits>
#include <vector>

namespace agmen {

/// No se pueden dar las ganancias de un topic: what() dice por qué y qué hacer.
class GainsError : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};

namespace gains_detail {

/// Un número con el que se escribe una ganancia: float, double o entero; un bool o una letra, no.
template <class T>
concept Number = std::same_as<T, float> || std::same_as<T, double> ||
                 (std::integral<T> && !std::same_as<T, bool> && !std::same_as<T, char> &&
                  !std::same_as<T, signed char> && !std::same_as<T, unsigned char> && !std::same_as<T, wchar_t> &&
                  !std::same_as<T, char8_t> && !std::same_as<T, char16_t> && !std::same_as<T, char32_t>);

/// Una lista de números: std::array, std::vector, std::span...
template <class T>
concept NumberList = requires(const T& _t) {
    typename T::value_type;
    { _t.begin() != _t.end() } -> std::convertible_to<bool>;
} && Number<typename T::value_type>;

inline constexpr std::uint64_t kSign64 = std::uint64_t{1} << 63U;
inline constexpr std::uint64_t kInf64 = std::uint64_t{0x7FF} << 52U;   // los bits de +inf; mayor que esto, NaN

/// Los bits del double que vale `_v`, sin operar con él si es NaN o infinito.
template <Number T>
[[nodiscard]] constexpr std::uint64_t double_bits(const T& _v) noexcept {
    if constexpr (std::same_as<T, double>) {
        return std::bit_cast<std::uint64_t>(_v);
    } else {
        if constexpr (std::same_as<T, float>) {
            const std::uint32_t _bits = std::bit_cast<std::uint32_t>(_v);
            if ((_bits & 0x7F800000U) == 0x7F800000U) {
                return (std::uint64_t{_bits & 0x80000000U} << 32U) | kInf64 | (std::uint64_t{_bits & 0x7FFFFFU} << 29U);
            }
        }
        return std::bit_cast<std::uint64_t>(static_cast<double>(_v));
    }
}

}  // namespace gains_detail

/// Las ganancias del driver, por si [[joints]] no las declara: nada (`{}`), un número ≥ 0 para todas las
/// articulaciones, o una lista con uno por articulación (std::array, std::vector, un arreglo de C o {20.0, 25.0}).
class GainFallback {
public:
    GainFallback() = default;

    /// Un entero va por valor: así sirve un `static const int` de una clase, que por referencia no enlaza.
    template <gains_detail::Number T>
        requires std::integral<T>
    GainFallback(T _value) : kind_(Kind::Same), bits_{gains_detail::double_bits(_value)} {}

    /// float y double, por referencia: con -ffast-math el compilador puede suponer que por valor no llega un NaN.
    template <gains_detail::Number T>
        requires std::floating_point<T>
    GainFallback(const T& _value) : kind_(Kind::Same), bits_{gains_detail::double_bits(_value)} {}

    template <gains_detail::NumberList T>
    GainFallback(const T& _list) : kind_(Kind::Each) {
        add(_list);
    }

    template <gains_detail::Number T, std::size_t M>
    GainFallback(const T (&_list)[M]) : kind_(Kind::Each) {
        add(_list);
    }

    GainFallback(std::initializer_list<double> _list) : kind_(Kind::Each) { add(_list); }

    /// Las n ganancias como quedan en el comando (f32), o nada. GainsError si alguna no vale; `_key` es "kp" o
    /// "kd" y `_where`, el principio del error.
    [[nodiscard]] std::optional<std::vector<float>> resolve(std::string_view _key, std::size_t _n,
                                                            const std::string& _where) const;

private:
    template <class List>
    void add(const List& _list) {
        for (const auto& _v : _list) bits_.push_back(gains_detail::double_bits(_v));
    }

    enum class Kind { None, Same, Each };
    Kind kind_ = Kind::None;
    std::vector<std::uint64_t> bits_;   // los números, como los bits de un double (pueden no ser finitos)
};

namespace gains_detail {

inline constexpr const char* kEnv = "AGMEN_JOINT_GAINS";
inline constexpr std::array<std::string_view, 2> kKeys{"kp", "kd"};

/// Un número (los bits de un double) como lo escribe Python con "{:g}", sin depender del locale del programa.
inline std::string show(std::uint64_t _bits) {
    if ((_bits & ~kSign64) > kInf64) return "nan";
    if ((_bits & ~kSign64) == kInf64) return (_bits & kSign64) != 0 ? "-inf" : "inf";
    std::ostringstream _s;
    _s.imbue(std::locale::classic());
    _s << std::bit_cast<double>(_bits);   // el formato por defecto es el de %g, con 6 cifras
    return _s.str();
}

using Values = std::optional<std::vector<float>>;

/// Un grupo de la variable: cuántas articulaciones, kp y kd (n números, o nada si no se declaró).
struct Group {
    std::size_t n = 0;
    std::array<Values, 2> gains;
};

[[noreturn]] inline void bad_env(const std::string& _problem) {
    throw GainsError("la variable de entorno " + std::string(kEnv) + " está mal escrita: " + _problem +
                     ". La pone agmen run en cada nodo que lanza: no la escribas a mano. Arreglo: quítala de tu "
                     "entorno, o lanza el nodo con agmen run (con la misma versión de Agmen que usa el nodo)");
}

/// Parte `_text` en cada `_sep`: "a;;b" → {"a", "", "b"}; "" → {""}.
inline std::vector<std::string_view> split(std::string_view _text, char _sep) {
    std::vector<std::string_view> _out;
    for (;;) {
        const std::size_t _at = _text.find(_sep);
        _out.push_back(_text.substr(0, _at));
        if (_at == std::string_view::npos) return _out;
        _text.remove_prefix(_at + 1);
    }
}

/// 8 dígitos hexadecimales en minúsculas → el f32 de esos bits, si es finito y ≥ 0.
inline std::optional<float> read_bits(std::string_view _text) {
    if (_text.size() != 8) return std::nullopt;
    std::uint32_t _bits = 0;
    for (const char _c : _text) {
        std::uint32_t _digit = 0;
        if (_c >= '0' && _c <= '9') {
            _digit = static_cast<std::uint32_t>(_c - '0');
        } else if (_c >= 'a' && _c <= 'f') {
            _digit = static_cast<std::uint32_t>(_c - 'a') + 10U;
        } else {
            return std::nullopt;
        }
        _bits = (_bits << 4U) | _digit;
    }
    if (_bits >= 0x7F800000U) return std::nullopt;   // inf, NaN o con signo menos
    return std::bit_cast<float>(_bits);
}

/// La n de un grupo: de 1 a 3272, sin ceros a la izquierda. 0 si no lo es.
inline std::size_t read_count(std::string_view _text) {
    if (_text.empty() || _text.size() > 4 || _text.front() == '0') return 0;
    std::size_t _n = 0;
    for (const char _c : _text) {
        if (_c < '0' || _c > '9') return 0;
        _n = _n * 10 + static_cast<std::size_t>(_c - '0');
    }
    return _n <= msgs::joints_detail::kMaxCommandJoints ? _n : 0;
}

/// El valor de AGMEN_JOINT_GAINS → {topic: grupo}. GainsError si está mal escrito (se revisa entero).
inline std::map<std::string, Group, std::less<>> parse(std::string_view _text) {
    std::map<std::string, Group, std::less<>> _out;
    if (_text == "-") return _out;
    std::size_t _i = 0;
    for (const std::string_view _raw_group : split(_text, ';')) {
        const std::string _num = std::to_string(++_i);
        const std::size_t _eq = _raw_group.find('=');
        const std::vector<std::string_view> _parts =
            split(_eq == std::string_view::npos ? std::string_view() : _raw_group.substr(_eq + 1), ':');
        if (_parts.size() != 3) bad_env("el grupo " + _num + " no es topic=n:kp:kd");
        std::string _topic(_raw_group.substr(0, _eq));
        try {
            hub::check_topic(_topic);
        } catch (const std::invalid_argument&) {
            bad_env("el topic del grupo " + _num + " no es válido");
        }
        if (_out.find(_topic) != _out.end()) bad_env("el topic del grupo " + _num + " está repetido");
        Group _g;
        _g.n = read_count(_parts[0]);
        if (_g.n == 0) {
            bad_env("la n del grupo " + _num + " no es un entero de 1 a " +
                    std::to_string(msgs::joints_detail::kMaxCommandJoints));
        }
        for (std::size_t _k = 0; _k < 2; ++_k) {
            if (_parts[_k + 1].empty()) continue;   // robot.toml no la declara
            const std::string _what = "el " + std::string(kKeys[_k]) + " del grupo " + _num;
            std::vector<float> _values;
            for (const std::string_view _bits : split(_parts[_k + 1], ',')) {
                const std::optional<float> _v = read_bits(_bits);
                if (!_v) {
                    bad_env(_what + " no es válido (cada número son los 8 dígitos hexadecimales de un f32 finito y "
                                    "≥ 0)");
                }
                _values.push_back(*_v);
            }
            if (_values.size() != 1 && _values.size() != _g.n) {
                bad_env(_what + " trae " + std::to_string(_values.size()) + " números y su n es " +
                        std::to_string(_g.n));
            }
            if (_values.size() == 1) _values.assign(_g.n, float{_values.front()});
            _g.gains[_k] = std::move(_values);
        }
        _out.emplace(std::move(_topic), std::move(_g));
    }
    return _out;
}

/// "kp 20" si todas son iguales; si no, "kp por articulación (10 a 40)".
inline std::string show_gain(std::string_view _key, const std::vector<float>& _values) {
    const auto [_lo, _hi] = std::minmax_element(_values.begin(), _values.end());
    const std::string _name(_key);
    if (*_lo == *_hi) return _name + " " + show(double_bits(*_lo));
    return _name + " por articulación (" + show(double_bits(*_lo)) + " a " + show(double_bits(*_hi)) + ")";
}

/// ¿Es NaN? Por referencia y con los bits (ver arriba, -ffast-math).
[[nodiscard]] constexpr bool is_nan(const float& _v) noexcept {
    return (std::bit_cast<std::uint32_t>(_v) & 0x7FFFFFFFU) > 0x7F800000U;
}

/// Líneas que se recuerdan. Al llenarse se olvidan: una se puede repetir, nunca callar.
inline constexpr std::size_t kSaidMax = 256;

/// ¿Es la primera vez que este proceso dice `_line`?
inline bool first_time(const std::string& _line) {
    static std::mutex* _mu = new std::mutex();                         // nunca se destruyen: un hilo puede
    static std::set<std::string>* _said = new std::set<std::string>();   // seguir vivo al salir
    const std::lock_guard<std::mutex> _lock(*_mu);
    if (_said->size() >= kSaidMax) _said->clear();
    return _said->insert(hub::process_id() + " " + _line).second;
}

/// "kp ni kd" (o "kp y kd") de las que cumplen `_pick`.
inline std::string join(const std::array<bool, 2>& _pick, std::string_view _sep) {
    std::string _out;
    for (std::size_t _k = 0; _k < 2; ++_k) {
        if (!_pick[_k]) continue;
        if (!_out.empty()) _out += _sep;
        _out += kKeys[_k];
    }
    return _out;
}

/// kp y kd de `_n` articulaciones: de [[joints]] o del respaldo (ver joint_gains). Dice la línea.
inline std::array<std::vector<float>, 2> resolve(std::string_view _topic_text, std::size_t _n,
                                                 const GainFallback& _kp, const GainFallback& _kd) {
    const std::string _topic(_topic_text);
    try {
        hub::check_topic(_topic);
    } catch (const std::invalid_argument& _e) {
        throw GainsError(_e.what());
    }
    const std::string _where = "ganancias de '" + _topic + "'";
    // El respaldo se revisa aunque no se use.
    const std::array<Values, 2> _backup{_kp.resolve(kKeys[0], _n, _where), _kd.resolve(kKeys[1], _n, _where)};

    const std::string _text = platform::env(kEnv);
    std::array<Values, 2> _declared;
    std::string _why;   // por qué no hay ganancias de [[joints]]...
    std::string _fix;   // ... y qué hacer para que las haya
    if (_text.empty()) {
        _why = "a este nodo no lo lanzó agmen run, que es quien le pasa las de [[joints]]";
        _fix = "lánzalo con agmen run y declara kp y kd en el [[joints]] de ese topic";
    } else {
        auto _groups = parse(_text);
        const auto _it = _groups.find(_topic);
        if (_it == _groups.end()) {
            _why = "ningún [[joints]] de este perfil de robot.toml tiene command = \"" + _topic + "\"";
            _fix = "declara kp y kd en un [[joints]] con ese command";
        } else {
            if (_it->second.n != _n) {
                throw GainsError(_where + ": el número de articulaciones no coincide: este nodo usa " +
                                 std::to_string(_n) + " y el [[joints]] de ese topic en robot.toml nombra " +
                                 std::to_string(_it->second.n) +
                                 ". Corrige el número en el nodo, o names en robot.toml");
            }
            _declared = std::move(_it->second.gains);
            const std::array<bool, 2> _absent{!_declared[0], !_declared[1]};
            _why = "el [[joints]] de ese topic no declara " + join(_absent, " ni ");
            _fix = "declara " + join(_absent, " y ") + " en ese [[joints]]";
        }
    }

    const std::array<bool, 2> _mine{!_declared[0], !_declared[1]};   // las que salen del driver
    const std::array<bool, 2> _missing{_mine[0] && !_backup[0], _mine[1] && !_backup[1]};
    if (_missing[0] || _missing[1]) {
        throw GainsError(_where + ": no hay " + join(_missing, " ni ") + ": " + _why +
                         ", y el driver no dio respaldo para " + join(_missing, " ni ") + ". Arreglo: " + _fix +
                         ", o pasa a esta función lo que usa el driver (" + join(_missing, " y ") +
                         "). Agmen no pone ceros: kp = kd = 0 es par puro, y un robot de patas se cae");
    }
    std::array<std::vector<float>, 2> _used;
    std::array<std::string, 2> _shown;
    for (std::size_t _k = 0; _k < 2; ++_k) {
        _used[_k] = _mine[_k] ? *_backup[_k] : *_declared[_k];
        _shown[_k] = show_gain(kKeys[_k], _used[_k]);
    }
    const std::string _source = " (de [[joints]] en robot.toml)";
    const std::string _driver = " (del driver: " + _why + ")";
    std::string _line = _where + ": " + _shown[0];
    if (_mine[0] != _mine[1]) _line += _mine[0] ? _driver : _source;   // cada una, de un lado
    _line += ", " + _shown[1] + (_mine[1] ? _driver : _source);
    if (_mine[0] || _mine[1]) {
        _line = "[agmen] ⚠ " + _line + ". Para que el simulador y el robot usen las mismas, " + _fix;
    } else {
        _line = "[agmen] " + _line;
    }
    if (first_time(_line)) log::write(_line);
    return _used;
}

}  // namespace gains_detail

inline std::optional<std::vector<float>> GainFallback::resolve(std::string_view _key, std::size_t _n,
                                                               const std::string& _where) const {
    if (kind_ == Kind::None) return std::nullopt;
    const std::string _name(_key);
    const auto _bad = [&](const std::string& _problem) {
        return GainsError(_where + ": el " + _name + " del driver no vale: " + _problem +
                          ". Es un número ≥ 0 para todas las articulaciones o una lista con uno por articulación (" +
                          std::to_string(_n) + " en total)");
    };
    if (kind_ == Kind::Each && bits_.size() != _n) {
        throw _bad("la lista tiene " + std::to_string(bits_.size()) + " y las articulaciones son " +
                   std::to_string(_n));
    }
    constexpr double kMax = static_cast<double>(std::numeric_limits<float>::max());
    std::vector<float> _out;
    for (std::size_t _i = 0; _i < bits_.size(); ++_i) {
        const std::uint64_t _bits = bits_[_i];
        const std::uint64_t _size = _bits & ~gains_detail::kSign64;   // sin el signo
        const std::string _label =
            (kind_ == Kind::Each ? _name + "[" + std::to_string(_i) + "]" : _name) + " = " + gains_detail::show(_bits);
        if (_size >= gains_detail::kInf64) throw _bad(_label + " no es un número finito");
        if (_size != _bits && _size != 0) throw _bad(_label + " es negativo");
        const double _v = std::bit_cast<double>(_size);   // finito y ≥ 0; -0.0 queda en 0.0
        if (_v > kMax) {
            throw _bad(_label + " no cabe en un f32 (máximo " + gains_detail::show(gains_detail::double_bits(kMax)) +
                       ")");
        }
        _out.push_back(static_cast<float>(_v));
    }
    if (kind_ == Kind::Same) _out.assign(_n, float{_out.front()});
    return _out;
}

/// Las ganancias de N articulaciones, una por articulación (ver joint_gains).
template <std::size_t N>
struct JointGains {
    using Command = msgs::JointCommand<N>;

    std::array<float, Command::kN> kp{};   ///< N·m/rad (o N/m)
    std::array<float, Command::kN> kd{};   ///< N·m·s/rad (o N·s/m)

    /// Una copia de `_cmd` con cada NaN de kp y kd cambiado por la ganancia de esa articulación. Lo demás queda
    /// igual (un NaN en position quiere decir "sin objetivo de posición").
    [[nodiscard]] Command fill(const Command& _cmd) const noexcept {
        Command _out = _cmd;
        for (std::size_t _i = 0; _i < Command::kN; ++_i) {
            if (gains_detail::is_nan(_out.kp[_i])) _out.kp[_i] = kp[_i];
            if (gains_detail::is_nan(_out.kd[_i])) _out.kd[_i] = kd[_i];
        }
        return _out;
    }
};

/// Las ganancias de las N articulaciones que reciben sus comandos en `_topic`: las de [[joints]] (las pasa agmen
/// run) y, si no las declara, las del driver (`_kp`, `_kd`: nada, un número para todas, o una lista de N). Dice
/// una línea con las que aplica (la misma no se repite). Lanza GainsError si no hay ni unas ni otras, si N no es el
/// número de articulaciones del grupo, o si el respaldo o la variable de entorno no valen.
template <std::size_t N>
[[nodiscard]] JointGains<N> joint_gains(std::string_view _topic, const GainFallback& _kp = {},
                                        const GainFallback& _kd = {}) {
    const auto _values = gains_detail::resolve(_topic, JointGains<N>::Command::kN, _kp, _kd);
    JointGains<N> _g;
    std::copy_n(_values[0].begin(), _g.kp.size(), _g.kp.begin());
    std::copy_n(_values[1].begin(), _g.kd.size(), _g.kd.begin());
    return _g;
}

}  // namespace agmen
