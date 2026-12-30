// msgs.agmen
// Generado por `agmen gen` (Agmen 0.14.0) desde msgs.agmen.
// No lo edites: cambia msgs.agmen y vuelve a generar.
#pragma once

#include <agmen/agmen.hpp>

#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace agmen::msgs {

/// Cómo se mueve un marco respecto a su padre.
enum class FrameKind : std::uint8_t {
    FIXED = 0,  ///< no se mueve: solo la parte fija
    TOPIC = 1,  ///< su pose llega por un topic
    JOINT = 2,  ///< lo mueve una articulación
};

/// El nombre de cada valor de FrameKind (para logs). "" si no es ninguno.
[[nodiscard]] constexpr std::string_view to_string(FrameKind v) {
    switch (v) { case FrameKind::FIXED: return "FIXED"; case FrameKind::TOPIC: return "TOPIC"; case FrameKind::JOINT: return "JOINT"; }
    return {};
}

/// El entero que llegó en los bytes → FrameKind. Si no es ninguno de sus valores, error claro.
[[nodiscard]] inline FrameKind FrameKind_from_raw(std::uint8_t raw, std::string_view campo) {
    switch (raw) {
        case 0: case 1: case 2:
            return static_cast<FrameKind>(raw);
        default:
            break;
    }
    throw agmen::wire::WireError(agmen::wire::WireError::Kind::BadValue,
                                 "'" + std::string(campo) + "' llegó con " + std::to_string(raw) +
                                     ", que no es un FrameKind (FIXED, TOPIC, JOINT)");
}

/// Cómo se mueve una articulación.
enum class JointType : std::uint8_t {
    REVOLUTE = 0,  ///< gira alrededor de su eje (rad)
    PRISMATIC = 1,  ///< se desliza a lo largo de su eje (m)
};

/// El nombre de cada valor de JointType (para logs). "" si no es ninguno.
[[nodiscard]] constexpr std::string_view to_string(JointType v) {
    switch (v) { case JointType::REVOLUTE: return "REVOLUTE"; case JointType::PRISMATIC: return "PRISMATIC"; }
    return {};
}

/// El entero que llegó en los bytes → JointType. Si no es ninguno de sus valores, error claro.
[[nodiscard]] inline JointType JointType_from_raw(std::uint8_t raw, std::string_view campo) {
    switch (raw) {
        case 0: case 1:
            return static_cast<JointType>(raw);
        default:
            break;
    }
    throw agmen::wire::WireError(agmen::wire::WireError::Kind::BadValue,
                                 "'" + std::string(campo) + "' llegó con " + std::to_string(raw) +
                                     ", que no es un JointType (REVOLUTE, PRISMATIC)");
}

/// El tipo de un número dentro de `data` (foxglove.NumericType), en little-endian.
/// Ojo con ROS 2: sus números son otros (en sensor_msgs/PointField el 9 es INT64,
/// aquí es FLOAT16). Un puente traduce por nombre, nunca por número.
enum class NumericType : std::uint8_t {
    UNKNOWN = 0,  ///< no se sabe: no se puede leer
    UINT8 = 1,
    INT8 = 2,
    UINT16 = 3,
    INT16 = 4,
    UINT32 = 5,
    INT32 = 6,
    FLOAT32 = 7,
    FLOAT64 = 8,
    FLOAT16 = 9,  ///< media precisión (IEEE 754)
};

/// El nombre de cada valor de NumericType (para logs). "" si no es ninguno.
[[nodiscard]] constexpr std::string_view to_string(NumericType v) {
    switch (v) { case NumericType::UNKNOWN: return "UNKNOWN"; case NumericType::UINT8: return "UINT8"; case NumericType::INT8: return "INT8"; case NumericType::UINT16: return "UINT16"; case NumericType::INT16: return "INT16"; case NumericType::UINT32: return "UINT32"; case NumericType::INT32: return "INT32"; case NumericType::FLOAT32: return "FLOAT32"; case NumericType::FLOAT64: return "FLOAT64"; case NumericType::FLOAT16: return "FLOAT16"; }
    return {};
}

/// El entero que llegó en los bytes → NumericType. Si no es ninguno de sus valores, error claro.
[[nodiscard]] inline NumericType NumericType_from_raw(std::uint8_t raw, std::string_view campo) {
    switch (raw) {
        case 0: case 1: case 2: case 3: case 4: case 5: case 6: case 7: case 8: case 9:
            return static_cast<NumericType>(raw);
        default:
            break;
    }
    throw agmen::wire::WireError(agmen::wire::WireError::Kind::BadValue,
                                 "'" + std::string(campo) + "' llegó con " + std::to_string(raw) +
                                     ", que no es un NumericType (UNKNOWN, UINT8, INT8, UINT16, INT16, UINT32, INT32, FLOAT32, FLOAT64, FLOAT16)");
}

/// Una imagen sin comprimir, renglón por renglón. En Python, as_array() la da
/// como numpy.ndarray (alto, ancho, canales) sin copiar, y from_array() la arma
/// desde uno.
/// Imagen · tamaño variable (arrow, por TCP) · Un mensaje: se puede publicar.
/// agmen/1 Imagen{time timestamp;string frame_id;u32 width;u32 height;string encoding;u32 step;bytes data}
struct Imagen {
    static constexpr std::string_view kName = "Imagen";
    static constexpr std::string_view kSchema = "Imagen{time timestamp;string frame_id;u32 width;u32 height;string encoding;u32 step;bytes data}";
    static constexpr std::size_t kPayloadLen = 0;  // arrow: no es fijo

    std::int64_t timestamp{};  ///< cuándo se capturó
    std::string frame_id{};  ///< el marco de referencia (ej. "camara")
    std::uint32_t width{};  ///< ancho en píxeles
    std::uint32_t height{};  ///< alto en píxeles
    std::string encoding = "rgb8";  ///< rgb8, bgr8, rgba8, bgra8, mono8, mono16, 16UC1, 32FC1, bayer_rggb8...
    std::uint32_t step{};  ///< bytes por renglón (0 = ancho × bytes por píxel)
    std::vector<std::uint8_t> data{};  ///< los píxeles

    /// El struct como valor arrow. Presta los textos, bytes y arreglos: úsalo de inmediato.
    [[nodiscard]] agmen::arrow::Value to_value() const {
        return agmen::arrow::Value::structure({
            agmen::arrow::Value::integer(timestamp),
            agmen::arrow::Value::text(frame_id),
            agmen::arrow::Value::uinteger(width),
            agmen::arrow::Value::uinteger(height),
            agmen::arrow::Value::text(encoding),
            agmen::arrow::Value::uinteger(step),
            agmen::arrow::Value::blob(agmen::wire::ByteView(data)),
        });
    }

    /// De un valor arrow (lo que decodifica agmen::arrow::Codec) a Imagen.
    [[nodiscard]] static Imagen from_value(const agmen::arrow::Value& _v) {
        if (_v.kind != agmen::arrow::Value::Kind::Struct || _v.items.size() != 7) {
            throw agmen::wire::WireError(agmen::wire::WireError::Kind::BadArrow,
                                         "'Imagen' debía traer 7 campos");
        }
        Imagen _m;
        _m.timestamp = _v.items[0].as<std::int64_t>();
        _m.frame_id = std::string(_v.items[1].text());
        _m.width = _v.items[2].as<std::uint32_t>();
        _m.height = _v.items[3].as<std::uint32_t>();
        _m.encoding = std::string(_v.items[4].text());
        _m.step = _v.items[5].as<std::uint32_t>();
        _m.data.assign(_v.items[6].bytes().begin(), _v.items[6].bytes().end());
        return _m;
    }

    /// El codificador arrow de este tipo (se arma una vez).
    static const agmen::arrow::Codec& codec() {
        static const agmen::schema::Layout _layout(kSchema);
        static const agmen::arrow::Codec _codec(_layout);
        return _codec;
    }

    void encode_payload(agmen::wire::Bytes& _out) const { codec().encode(to_value(), _out); }

    [[nodiscard]] static Imagen decode_payload(agmen::wire::ByteView _p) {
        return from_value(codec().decode(_p));
    }

    friend bool operator==(const Imagen&, const Imagen&) = default;
};

static_assert(agmen::wire::Message<Imagen>);
static_assert(agmen::wire::is_arrow_v<Imagen>);
static_assert(agmen::wire::schema_id_v<Imagen> == 0x693be29050ec5d1bULL,
              "el schema_id de C++ no coincide con el de agmen gen");

/// Una imagen comprimida (JPEG, PNG o WebP): el navegador y OpenCV la decodifican.
/// ImagenComprimida · tamaño variable (arrow, por TCP) · Un mensaje: se puede publicar.
/// agmen/1 ImagenComprimida{time timestamp;string frame_id;string format;bytes data}
struct ImagenComprimida {
    static constexpr std::string_view kName = "ImagenComprimida";
    static constexpr std::string_view kSchema = "ImagenComprimida{time timestamp;string frame_id;string format;bytes data}";
    static constexpr std::size_t kPayloadLen = 0;  // arrow: no es fijo

    std::int64_t timestamp{};  ///< cuándo se capturó
    std::string frame_id{};  ///< el marco de referencia (ej. "camara")
    std::string format = "jpeg";  ///< jpeg, png, webp
    std::vector<std::uint8_t> data{};  ///< el archivo comprimido, tal cual

    /// El struct como valor arrow. Presta los textos, bytes y arreglos: úsalo de inmediato.
    [[nodiscard]] agmen::arrow::Value to_value() const {
        return agmen::arrow::Value::structure({
            agmen::arrow::Value::integer(timestamp),
            agmen::arrow::Value::text(frame_id),
            agmen::arrow::Value::text(format),
            agmen::arrow::Value::blob(agmen::wire::ByteView(data)),
        });
    }

    /// De un valor arrow (lo que decodifica agmen::arrow::Codec) a ImagenComprimida.
    [[nodiscard]] static ImagenComprimida from_value(const agmen::arrow::Value& _v) {
        if (_v.kind != agmen::arrow::Value::Kind::Struct || _v.items.size() != 4) {
            throw agmen::wire::WireError(agmen::wire::WireError::Kind::BadArrow,
                                         "'ImagenComprimida' debía traer 4 campos");
        }
        ImagenComprimida _m;
        _m.timestamp = _v.items[0].as<std::int64_t>();
        _m.frame_id = std::string(_v.items[1].text());
        _m.format = std::string(_v.items[2].text());
        _m.data.assign(_v.items[3].bytes().begin(), _v.items[3].bytes().end());
        return _m;
    }

    /// El codificador arrow de este tipo (se arma una vez).
    static const agmen::arrow::Codec& codec() {
        static const agmen::schema::Layout _layout(kSchema);
        static const agmen::arrow::Codec _codec(_layout);
        return _codec;
    }

    void encode_payload(agmen::wire::Bytes& _out) const { codec().encode(to_value(), _out); }

    [[nodiscard]] static ImagenComprimida decode_payload(agmen::wire::ByteView _p) {
        return from_value(codec().decode(_p));
    }

    friend bool operator==(const ImagenComprimida&, const ImagenComprimida&) = default;
};

static_assert(agmen::wire::Message<ImagenComprimida>);
static_assert(agmen::wire::is_arrow_v<ImagenComprimida>);
static_assert(agmen::wire::schema_id_v<ImagenComprimida> == 0xaa4de10b3019dd92ULL,
              "el schema_id de C++ no coincide con el de agmen gen");

/// Quién tiene el mando de un [[mux]] (RFC 0012). El mux lo publica en
/// /mux/<nombre> cada vez que cambia y una vez por segundo. Un nodo que cede el
/// mando (como un modo autónomo) lo lee para saber cuándo retomar.
/// MuxEstado · tamaño variable (arrow, por TCP) · Un mensaje: se puede publicar.
/// agmen/1 MuxEstado{string mux;string entrada;string topic;i32 prioridad;time desde;string antes;bool callada;u64 fuente;u32 cambios}
struct MuxEstado {
    static constexpr std::string_view kName = "MuxEstado";
    static constexpr std::string_view kSchema = "MuxEstado{string mux;string entrada;string topic;i32 prioridad;time desde;string antes;bool callada;u64 fuente;u32 cambios}";
    static constexpr std::size_t kPayloadLen = 0;  // arrow: no es fijo

    std::string mux{};  ///< el nombre del [[mux]] (ej. "ruedas")
    std::string entrada{};  ///< la entrada que manda (ej. "teleop"), o "" si nadie manda
    std::string topic{};  ///< el topic de esa entrada (ej. "/cmd/teleop") o su dirección
    std::int32_t prioridad{};  ///< su prioridad (0 si nadie manda)
    std::int64_t desde{};  ///< desde cuándo manda (o desde cuándo nadie manda), con el reloj de Agmen
    std::string antes{};  ///< la que mandaba antes ("" si nadie)
    bool callada{};  ///< el cambio fue porque 'antes' dejó de hablar (pasaron hold_ms sin mensajes)
    std::uint64_t fuente{};  ///< source_id del publicador que manda (0 si nadie manda)
    std::uint32_t cambios{};  ///< cuántas veces cambió el mando desde que arrancó el mux

    /// El struct como valor arrow. Presta los textos, bytes y arreglos: úsalo de inmediato.
    [[nodiscard]] agmen::arrow::Value to_value() const {
        return agmen::arrow::Value::structure({
            agmen::arrow::Value::text(mux),
            agmen::arrow::Value::text(entrada),
            agmen::arrow::Value::text(topic),
            agmen::arrow::Value::integer(prioridad),
            agmen::arrow::Value::integer(desde),
            agmen::arrow::Value::text(antes),
            agmen::arrow::Value::boolean(callada),
            agmen::arrow::Value::uinteger(fuente),
            agmen::arrow::Value::uinteger(cambios),
        });
    }

    /// De un valor arrow (lo que decodifica agmen::arrow::Codec) a MuxEstado.
    [[nodiscard]] static MuxEstado from_value(const agmen::arrow::Value& _v) {
        if (_v.kind != agmen::arrow::Value::Kind::Struct || _v.items.size() != 9) {
            throw agmen::wire::WireError(agmen::wire::WireError::Kind::BadArrow,
                                         "'MuxEstado' debía traer 9 campos");
        }
        MuxEstado _m;
        _m.mux = std::string(_v.items[0].text());
        _m.entrada = std::string(_v.items[1].text());
        _m.topic = std::string(_v.items[2].text());
        _m.prioridad = _v.items[3].as<std::int32_t>();
        _m.desde = _v.items[4].as<std::int64_t>();
        _m.antes = std::string(_v.items[5].text());
        _m.callada = _v.items[6].as<bool>();
        _m.fuente = _v.items[7].as<std::uint64_t>();
        _m.cambios = _v.items[8].as<std::uint32_t>();
        return _m;
    }

    /// El codificador arrow de este tipo (se arma una vez).
    static const agmen::arrow::Codec& codec() {
        static const agmen::schema::Layout _layout(kSchema);
        static const agmen::arrow::Codec _codec(_layout);
        return _codec;
    }

    void encode_payload(agmen::wire::Bytes& _out) const { codec().encode(to_value(), _out); }

    [[nodiscard]] static MuxEstado decode_payload(agmen::wire::ByteView _p) {
        return from_value(codec().decode(_p));
    }

    friend bool operator==(const MuxEstado&, const MuxEstado&) = default;
};

static_assert(agmen::wire::Message<MuxEstado>);
static_assert(agmen::wire::is_arrow_v<MuxEstado>);
static_assert(agmen::wire::schema_id_v<MuxEstado> == 0x3697f7c84d120900ULL,
              "el schema_id de C++ no coincide con el de agmen gen");

/// Un vector en el plano (los campos de foxglove.Vector2). Las unidades son las
/// del campo que lo usa.
/// Vector2 · 16 bytes · Tipo auxiliar: va dentro de otros.
/// agmen/1 Vector2{f64 x;f64 y}
struct Vector2 {
    static constexpr std::string_view kName = "Vector2";
    static constexpr std::string_view kSchema = "Vector2{f64 x;f64 y}";
    static constexpr std::size_t kPayloadLen = 16;

    double x{};
    double y{};

    /// Escribe los bytes (layout compact: alineación y relleno en 0) al final de `_out`.
    void encode_into(agmen::wire::Bytes& _out) const {
        agmen::wire::put_f64(_out, x);
        agmen::wire::put_f64(_out, y);
    }

    /// Lee un Vector2 que empieza en el byte `_at` (el tamaño ya se revisó).
    [[nodiscard]] static Vector2 decode_at(agmen::wire::ByteView _p, std::size_t _at) {
        Vector2 _m;
        _m.x = agmen::wire::get_f64(_p, _at + 0);
        _m.y = agmen::wire::get_f64(_p, _at + 8);
        return _m;
    }

    /// El struct como valor arrow. Presta los textos, bytes y arreglos: úsalo de inmediato.
    [[nodiscard]] agmen::arrow::Value to_value() const {
        return agmen::arrow::Value::structure({
            agmen::arrow::Value::real(x),
            agmen::arrow::Value::real(y),
        });
    }

    /// De un valor arrow (lo que decodifica agmen::arrow::Codec) a Vector2.
    [[nodiscard]] static Vector2 from_value(const agmen::arrow::Value& _v) {
        if (_v.kind != agmen::arrow::Value::Kind::Struct || _v.items.size() != 2) {
            throw agmen::wire::WireError(agmen::wire::WireError::Kind::BadArrow,
                                         "'Vector2' debía traer 2 campos");
        }
        Vector2 _m;
        _m.x = _v.items[0].as<double>();
        _m.y = _v.items[1].as<double>();
        return _m;
    }

    friend bool operator==(const Vector2&, const Vector2&) = default;
};

/// Un vector en el espacio (los campos de foxglove.Vector3). Las unidades son
/// las del campo que lo usa (m, m/s, rad/s...).
/// Vector3 · 24 bytes · Tipo auxiliar: va dentro de otros.
/// agmen/1 Vector3{f64 x;f64 y;f64 z}
struct Vector3 {
    static constexpr std::string_view kName = "Vector3";
    static constexpr std::string_view kSchema = "Vector3{f64 x;f64 y;f64 z}";
    static constexpr std::size_t kPayloadLen = 24;

    double x{};
    double y{};
    double z{};

    /// Escribe los bytes (layout compact: alineación y relleno en 0) al final de `_out`.
    void encode_into(agmen::wire::Bytes& _out) const {
        agmen::wire::put_f64(_out, x);
        agmen::wire::put_f64(_out, y);
        agmen::wire::put_f64(_out, z);
    }

    /// Lee un Vector3 que empieza en el byte `_at` (el tamaño ya se revisó).
    [[nodiscard]] static Vector3 decode_at(agmen::wire::ByteView _p, std::size_t _at) {
        Vector3 _m;
        _m.x = agmen::wire::get_f64(_p, _at + 0);
        _m.y = agmen::wire::get_f64(_p, _at + 8);
        _m.z = agmen::wire::get_f64(_p, _at + 16);
        return _m;
    }

    /// El struct como valor arrow. Presta los textos, bytes y arreglos: úsalo de inmediato.
    [[nodiscard]] agmen::arrow::Value to_value() const {
        return agmen::arrow::Value::structure({
            agmen::arrow::Value::real(x),
            agmen::arrow::Value::real(y),
            agmen::arrow::Value::real(z),
        });
    }

    /// De un valor arrow (lo que decodifica agmen::arrow::Codec) a Vector3.
    [[nodiscard]] static Vector3 from_value(const agmen::arrow::Value& _v) {
        if (_v.kind != agmen::arrow::Value::Kind::Struct || _v.items.size() != 3) {
            throw agmen::wire::WireError(agmen::wire::WireError::Kind::BadArrow,
                                         "'Vector3' debía traer 3 campos");
        }
        Vector3 _m;
        _m.x = _v.items[0].as<double>();
        _m.y = _v.items[1].as<double>();
        _m.z = _v.items[2].as<double>();
        return _m;
    }

    friend bool operator==(const Vector3&, const Vector3&) = default;
};

/// Una rotación (los campos de foxglove.Quaternion): x, y, z, w, con w al final.
/// Empieza en "sin rotación" (w = 1) porque se calcula. En Python, wxyz() y
/// from_wxyz(); en C++, agmen::msgs::wxyz() y from_wxyz() (<agmen/geometry.hpp>).
/// Quaternion · 32 bytes · Tipo auxiliar: va dentro de otros.
/// agmen/1 Quaternion{f64 x;f64 y;f64 z;f64 w}
struct Quaternion {
    static constexpr std::string_view kName = "Quaternion";
    static constexpr std::string_view kSchema = "Quaternion{f64 x;f64 y;f64 z;f64 w}";
    static constexpr std::size_t kPayloadLen = 32;

    double x{};
    double y{};
    double z{};
    double w = 1.0;  ///< w = 1, x = y = z = 0: sin rotación

    /// Escribe los bytes (layout compact: alineación y relleno en 0) al final de `_out`.
    void encode_into(agmen::wire::Bytes& _out) const {
        agmen::wire::put_f64(_out, x);
        agmen::wire::put_f64(_out, y);
        agmen::wire::put_f64(_out, z);
        agmen::wire::put_f64(_out, w);
    }

    /// Lee un Quaternion que empieza en el byte `_at` (el tamaño ya se revisó).
    [[nodiscard]] static Quaternion decode_at(agmen::wire::ByteView _p, std::size_t _at) {
        Quaternion _m;
        _m.x = agmen::wire::get_f64(_p, _at + 0);
        _m.y = agmen::wire::get_f64(_p, _at + 8);
        _m.z = agmen::wire::get_f64(_p, _at + 16);
        _m.w = agmen::wire::get_f64(_p, _at + 24);
        return _m;
    }

    /// El struct como valor arrow. Presta los textos, bytes y arreglos: úsalo de inmediato.
    [[nodiscard]] agmen::arrow::Value to_value() const {
        return agmen::arrow::Value::structure({
            agmen::arrow::Value::real(x),
            agmen::arrow::Value::real(y),
            agmen::arrow::Value::real(z),
            agmen::arrow::Value::real(w),
        });
    }

    /// De un valor arrow (lo que decodifica agmen::arrow::Codec) a Quaternion.
    [[nodiscard]] static Quaternion from_value(const agmen::arrow::Value& _v) {
        if (_v.kind != agmen::arrow::Value::Kind::Struct || _v.items.size() != 4) {
            throw agmen::wire::WireError(agmen::wire::WireError::Kind::BadArrow,
                                         "'Quaternion' debía traer 4 campos");
        }
        Quaternion _m;
        _m.x = _v.items[0].as<double>();
        _m.y = _v.items[1].as<double>();
        _m.z = _v.items[2].as<double>();
        _m.w = _v.items[3].as<double>();
        return _m;
    }

    friend bool operator==(const Quaternion&, const Quaternion&) = default;
};

/// Una pose (los campos de foxglove.Pose): dónde está y cómo está girado algo,
/// en el marco del topic.
/// Pose · 56 bytes · Un mensaje: se puede publicar.
/// agmen/1 Pose{Vector3{f64 x;f64 y;f64 z} position;Quaternion{f64 x;f64 y;f64 z;f64 w} orientation}
struct Pose {
    static constexpr std::string_view kName = "Pose";
    static constexpr std::string_view kSchema = "Pose{Vector3{f64 x;f64 y;f64 z} position;Quaternion{f64 x;f64 y;f64 z;f64 w} orientation}";
    static constexpr std::size_t kPayloadLen = 56;

    Vector3 position{};  ///< m
    Quaternion orientation{};

    /// Escribe los bytes (layout compact: alineación y relleno en 0) al final de `_out`.
    void encode_into(agmen::wire::Bytes& _out) const {
        position.encode_into(_out);
        orientation.encode_into(_out);
    }

    /// Lee un Pose que empieza en el byte `_at` (el tamaño ya se revisó).
    [[nodiscard]] static Pose decode_at(agmen::wire::ByteView _p, std::size_t _at) {
        Pose _m;
        _m.position = Vector3::decode_at(_p, _at + 0);
        _m.orientation = Quaternion::decode_at(_p, _at + 24);
        return _m;
    }

    /// El struct como valor arrow. Presta los textos, bytes y arreglos: úsalo de inmediato.
    [[nodiscard]] agmen::arrow::Value to_value() const {
        return agmen::arrow::Value::structure({
            position.to_value(),
            orientation.to_value(),
        });
    }

    /// De un valor arrow (lo que decodifica agmen::arrow::Codec) a Pose.
    [[nodiscard]] static Pose from_value(const agmen::arrow::Value& _v) {
        if (_v.kind != agmen::arrow::Value::Kind::Struct || _v.items.size() != 2) {
            throw agmen::wire::WireError(agmen::wire::WireError::Kind::BadArrow,
                                         "'Pose' debía traer 2 campos");
        }
        Pose _m;
        _m.position = Vector3::from_value(_v.items[0]);
        _m.orientation = Quaternion::from_value(_v.items[1]);
        return _m;
    }

    void encode_payload(agmen::wire::Bytes& _out) const { encode_into(_out); }

    [[nodiscard]] static Pose decode_payload(agmen::wire::ByteView _p) {
        if (_p.size() != kPayloadLen) {
            throw agmen::wire::WireError(agmen::wire::WireError::Kind::BadPayloadSize,
                                         agmen::wire::payload_size_text(kName, kPayloadLen, _p.size()));
        }
        return decode_at(_p, 0);
    }

    friend bool operator==(const Pose&, const Pose&) = default;
};

static_assert(agmen::wire::Message<Pose>);
static_assert(agmen::wire::compact_size_v<Pose> == Pose::kPayloadLen);
static_assert(agmen::wire::schema_id_v<Pose> == 0x0ddd001323c61ac4ULL,
              "el schema_id de C++ no coincide con el de agmen gen");

/// Una transformación entre dos marcos (los campos de foxglove.FrameTransform,
/// sin los nombres): los marcos padre e hijo los dice robot.toml.
/// Transform · 56 bytes · Un mensaje: se puede publicar.
/// agmen/1 Transform{Vector3{f64 x;f64 y;f64 z} translation;Quaternion{f64 x;f64 y;f64 z;f64 w} rotation}
struct Transform {
    static constexpr std::string_view kName = "Transform";
    static constexpr std::string_view kSchema = "Transform{Vector3{f64 x;f64 y;f64 z} translation;Quaternion{f64 x;f64 y;f64 z;f64 w} rotation}";
    static constexpr std::size_t kPayloadLen = 56;

    Vector3 translation{};  ///< dónde está el origen del hijo, visto desde el padre (m)
    Quaternion rotation{};  ///< cómo está girado el hijo, visto desde el padre

    /// Escribe los bytes (layout compact: alineación y relleno en 0) al final de `_out`.
    void encode_into(agmen::wire::Bytes& _out) const {
        translation.encode_into(_out);
        rotation.encode_into(_out);
    }

    /// Lee un Transform que empieza en el byte `_at` (el tamaño ya se revisó).
    [[nodiscard]] static Transform decode_at(agmen::wire::ByteView _p, std::size_t _at) {
        Transform _m;
        _m.translation = Vector3::decode_at(_p, _at + 0);
        _m.rotation = Quaternion::decode_at(_p, _at + 24);
        return _m;
    }

    /// El struct como valor arrow. Presta los textos, bytes y arreglos: úsalo de inmediato.
    [[nodiscard]] agmen::arrow::Value to_value() const {
        return agmen::arrow::Value::structure({
            translation.to_value(),
            rotation.to_value(),
        });
    }

    /// De un valor arrow (lo que decodifica agmen::arrow::Codec) a Transform.
    [[nodiscard]] static Transform from_value(const agmen::arrow::Value& _v) {
        if (_v.kind != agmen::arrow::Value::Kind::Struct || _v.items.size() != 2) {
            throw agmen::wire::WireError(agmen::wire::WireError::Kind::BadArrow,
                                         "'Transform' debía traer 2 campos");
        }
        Transform _m;
        _m.translation = Vector3::from_value(_v.items[0]);
        _m.rotation = Quaternion::from_value(_v.items[1]);
        return _m;
    }

    void encode_payload(agmen::wire::Bytes& _out) const { encode_into(_out); }

    [[nodiscard]] static Transform decode_payload(agmen::wire::ByteView _p) {
        if (_p.size() != kPayloadLen) {
            throw agmen::wire::WireError(agmen::wire::WireError::Kind::BadPayloadSize,
                                         agmen::wire::payload_size_text(kName, kPayloadLen, _p.size()));
        }
        return decode_at(_p, 0);
    }

    friend bool operator==(const Transform&, const Transform&) = default;
};

static_assert(agmen::wire::Message<Transform>);
static_assert(agmen::wire::compact_size_v<Transform> == Transform::kPayloadLen);
static_assert(agmen::wire::schema_id_v<Transform> == 0x6d70abe3cd89424fULL,
              "el schema_id de C++ no coincide con el de agmen gen");

/// Una velocidad (los campos de geometry_msgs/Twist): para mover un robot, en
/// el marco de su base (base_link).
/// Twist · 48 bytes · Un mensaje: se puede publicar.
/// agmen/1 Twist{Vector3{f64 x;f64 y;f64 z} linear;Vector3{f64 x;f64 y;f64 z} angular}
struct Twist {
    static constexpr std::string_view kName = "Twist";
    static constexpr std::string_view kSchema = "Twist{Vector3{f64 x;f64 y;f64 z} linear;Vector3{f64 x;f64 y;f64 z} angular}";
    static constexpr std::size_t kPayloadLen = 48;

    Vector3 linear{};  ///< m/s, en el marco del topic (para mover un robot: su base_link)
    Vector3 angular{};  ///< rad/s, en el mismo marco

    /// Escribe los bytes (layout compact: alineación y relleno en 0) al final de `_out`.
    void encode_into(agmen::wire::Bytes& _out) const {
        linear.encode_into(_out);
        angular.encode_into(_out);
    }

    /// Lee un Twist que empieza en el byte `_at` (el tamaño ya se revisó).
    [[nodiscard]] static Twist decode_at(agmen::wire::ByteView _p, std::size_t _at) {
        Twist _m;
        _m.linear = Vector3::decode_at(_p, _at + 0);
        _m.angular = Vector3::decode_at(_p, _at + 24);
        return _m;
    }

    /// El struct como valor arrow. Presta los textos, bytes y arreglos: úsalo de inmediato.
    [[nodiscard]] agmen::arrow::Value to_value() const {
        return agmen::arrow::Value::structure({
            linear.to_value(),
            angular.to_value(),
        });
    }

    /// De un valor arrow (lo que decodifica agmen::arrow::Codec) a Twist.
    [[nodiscard]] static Twist from_value(const agmen::arrow::Value& _v) {
        if (_v.kind != agmen::arrow::Value::Kind::Struct || _v.items.size() != 2) {
            throw agmen::wire::WireError(agmen::wire::WireError::Kind::BadArrow,
                                         "'Twist' debía traer 2 campos");
        }
        Twist _m;
        _m.linear = Vector3::from_value(_v.items[0]);
        _m.angular = Vector3::from_value(_v.items[1]);
        return _m;
    }

    void encode_payload(agmen::wire::Bytes& _out) const { encode_into(_out); }

    [[nodiscard]] static Twist decode_payload(agmen::wire::ByteView _p) {
        if (_p.size() != kPayloadLen) {
            throw agmen::wire::WireError(agmen::wire::WireError::Kind::BadPayloadSize,
                                         agmen::wire::payload_size_text(kName, kPayloadLen, _p.size()));
        }
        return decode_at(_p, 0);
    }

    friend bool operator==(const Twist&, const Twist&) = default;
};

static_assert(agmen::wire::Message<Twist>);
static_assert(agmen::wire::compact_size_v<Twist> == Twist::kPayloadLen);
static_assert(agmen::wire::schema_id_v<Twist> == 0xd20d1470e78f60acULL,
              "el schema_id de C++ no coincide con el de agmen gen");

/// Odometría (los campos de foxglove.Odometry, sin texto ni covarianzas): el
/// hijo (ej. base_link) visto desde el padre (ej. odom); los dos marcos los dice
/// el [[frame]] de robot.toml cuyo topic es este.
/// Odometry · 104 bytes · Un mensaje: se puede publicar.
/// agmen/1 Odometry{Pose{Vector3{f64 x;f64 y;f64 z} position;Quaternion{f64 x;f64 y;f64 z;f64 w} orientation} pose;Vector3{f64 x;f64 y;f64 z} linear_velocity;Vector3{f64 x;f64 y;f64 z} angular_velocity}
struct Odometry {
    static constexpr std::string_view kName = "Odometry";
    static constexpr std::string_view kSchema = "Odometry{Pose{Vector3{f64 x;f64 y;f64 z} position;Quaternion{f64 x;f64 y;f64 z;f64 w} orientation} pose;Vector3{f64 x;f64 y;f64 z} linear_velocity;Vector3{f64 x;f64 y;f64 z} angular_velocity}";
    static constexpr std::size_t kPayloadLen = 104;

    Pose pose{};  ///< el hijo visto desde el padre (ej. base_link en odom)
    Vector3 linear_velocity{};  ///< m/s, medida en el hijo (como body_frame_id en Foxglove)
    Vector3 angular_velocity{};  ///< rad/s, medida en el hijo

    /// Escribe los bytes (layout compact: alineación y relleno en 0) al final de `_out`.
    void encode_into(agmen::wire::Bytes& _out) const {
        pose.encode_into(_out);
        linear_velocity.encode_into(_out);
        angular_velocity.encode_into(_out);
    }

    /// Lee un Odometry que empieza en el byte `_at` (el tamaño ya se revisó).
    [[nodiscard]] static Odometry decode_at(agmen::wire::ByteView _p, std::size_t _at) {
        Odometry _m;
        _m.pose = Pose::decode_at(_p, _at + 0);
        _m.linear_velocity = Vector3::decode_at(_p, _at + 56);
        _m.angular_velocity = Vector3::decode_at(_p, _at + 80);
        return _m;
    }

    /// El struct como valor arrow. Presta los textos, bytes y arreglos: úsalo de inmediato.
    [[nodiscard]] agmen::arrow::Value to_value() const {
        return agmen::arrow::Value::structure({
            pose.to_value(),
            linear_velocity.to_value(),
            angular_velocity.to_value(),
        });
    }

    /// De un valor arrow (lo que decodifica agmen::arrow::Codec) a Odometry.
    [[nodiscard]] static Odometry from_value(const agmen::arrow::Value& _v) {
        if (_v.kind != agmen::arrow::Value::Kind::Struct || _v.items.size() != 3) {
            throw agmen::wire::WireError(agmen::wire::WireError::Kind::BadArrow,
                                         "'Odometry' debía traer 3 campos");
        }
        Odometry _m;
        _m.pose = Pose::from_value(_v.items[0]);
        _m.linear_velocity = Vector3::from_value(_v.items[1]);
        _m.angular_velocity = Vector3::from_value(_v.items[2]);
        return _m;
    }

    void encode_payload(agmen::wire::Bytes& _out) const { encode_into(_out); }

    [[nodiscard]] static Odometry decode_payload(agmen::wire::ByteView _p) {
        if (_p.size() != kPayloadLen) {
            throw agmen::wire::WireError(agmen::wire::WireError::Kind::BadPayloadSize,
                                         agmen::wire::payload_size_text(kName, kPayloadLen, _p.size()));
        }
        return decode_at(_p, 0);
    }

    friend bool operator==(const Odometry&, const Odometry&) = default;
};

static_assert(agmen::wire::Message<Odometry>);
static_assert(agmen::wire::compact_size_v<Odometry> == Odometry::kPayloadLen);
static_assert(agmen::wire::schema_id_v<Odometry> == 0x284dc2a8b388e10fULL,
              "el schema_id de C++ no coincide con el de agmen gen");

/// Un vector en el espacio en f32, para lo que sale de un microcontrolador (la
/// IMU). Las unidades son las del campo que lo usa.
/// Vector3f · 12 bytes · Tipo auxiliar: va dentro de otros.
/// agmen/1 Vector3f{f32 x;f32 y;f32 z}
struct Vector3f {
    static constexpr std::string_view kName = "Vector3f";
    static constexpr std::string_view kSchema = "Vector3f{f32 x;f32 y;f32 z}";
    static constexpr std::size_t kPayloadLen = 12;

    float x{};
    float y{};
    float z{};

    /// Escribe los bytes (layout compact: alineación y relleno en 0) al final de `_out`.
    void encode_into(agmen::wire::Bytes& _out) const {
        agmen::wire::put_f32(_out, x);
        agmen::wire::put_f32(_out, y);
        agmen::wire::put_f32(_out, z);
    }

    /// Lee un Vector3f que empieza en el byte `_at` (el tamaño ya se revisó).
    [[nodiscard]] static Vector3f decode_at(agmen::wire::ByteView _p, std::size_t _at) {
        Vector3f _m;
        _m.x = agmen::wire::get_f32(_p, _at + 0);
        _m.y = agmen::wire::get_f32(_p, _at + 4);
        _m.z = agmen::wire::get_f32(_p, _at + 8);
        return _m;
    }

    /// El struct como valor arrow. Presta los textos, bytes y arreglos: úsalo de inmediato.
    [[nodiscard]] agmen::arrow::Value to_value() const {
        return agmen::arrow::Value::structure({
            agmen::arrow::Value::real(x),
            agmen::arrow::Value::real(y),
            agmen::arrow::Value::real(z),
        });
    }

    /// De un valor arrow (lo que decodifica agmen::arrow::Codec) a Vector3f.
    [[nodiscard]] static Vector3f from_value(const agmen::arrow::Value& _v) {
        if (_v.kind != agmen::arrow::Value::Kind::Struct || _v.items.size() != 3) {
            throw agmen::wire::WireError(agmen::wire::WireError::Kind::BadArrow,
                                         "'Vector3f' debía traer 3 campos");
        }
        Vector3f _m;
        _m.x = _v.items[0].as<float>();
        _m.y = _v.items[1].as<float>();
        _m.z = _v.items[2].as<float>();
        return _m;
    }

    friend bool operator==(const Vector3f&, const Vector3f&) = default;
};

/// Una rotación en f32: x, y, z, w, con w al final. Empieza en NaN porque se
/// mide: vacía hasta que la llenes (lo que no se mide no se inventa). En Python,
/// wxyz() y from_wxyz(); en C++, agmen::msgs::wxyz() y from_wxyz()
/// (<agmen/geometry.hpp>).
/// Quaternionf · 16 bytes · Tipo auxiliar: va dentro de otros.
/// agmen/1 Quaternionf{f32 x;f32 y;f32 z;f32 w}
struct Quaternionf {
    static constexpr std::string_view kName = "Quaternionf";
    static constexpr std::string_view kSchema = "Quaternionf{f32 x;f32 y;f32 z;f32 w}";
    static constexpr std::size_t kPayloadLen = 16;

    float x = std::bit_cast<float>(0x7FC00000U);
    float y = std::bit_cast<float>(0x7FC00000U);
    float z = std::bit_cast<float>(0x7FC00000U);
    float w = std::bit_cast<float>(0x7FC00000U);

    /// Escribe los bytes (layout compact: alineación y relleno en 0) al final de `_out`.
    void encode_into(agmen::wire::Bytes& _out) const {
        agmen::wire::put_f32(_out, x);
        agmen::wire::put_f32(_out, y);
        agmen::wire::put_f32(_out, z);
        agmen::wire::put_f32(_out, w);
    }

    /// Lee un Quaternionf que empieza en el byte `_at` (el tamaño ya se revisó).
    [[nodiscard]] static Quaternionf decode_at(agmen::wire::ByteView _p, std::size_t _at) {
        Quaternionf _m;
        _m.x = agmen::wire::get_f32(_p, _at + 0);
        _m.y = agmen::wire::get_f32(_p, _at + 4);
        _m.z = agmen::wire::get_f32(_p, _at + 8);
        _m.w = agmen::wire::get_f32(_p, _at + 12);
        return _m;
    }

    /// El struct como valor arrow. Presta los textos, bytes y arreglos: úsalo de inmediato.
    [[nodiscard]] agmen::arrow::Value to_value() const {
        return agmen::arrow::Value::structure({
            agmen::arrow::Value::real(x),
            agmen::arrow::Value::real(y),
            agmen::arrow::Value::real(z),
            agmen::arrow::Value::real(w),
        });
    }

    /// De un valor arrow (lo que decodifica agmen::arrow::Codec) a Quaternionf.
    [[nodiscard]] static Quaternionf from_value(const agmen::arrow::Value& _v) {
        if (_v.kind != agmen::arrow::Value::Kind::Struct || _v.items.size() != 4) {
            throw agmen::wire::WireError(agmen::wire::WireError::Kind::BadArrow,
                                         "'Quaternionf' debía traer 4 campos");
        }
        Quaternionf _m;
        _m.x = _v.items[0].as<float>();
        _m.y = _v.items[1].as<float>();
        _m.z = _v.items[2].as<float>();
        _m.w = _v.items[3].as<float>();
        return _m;
    }

    friend bool operator==(const Quaternionf&, const Quaternionf&) = default;
};

/// Una IMU (los campos de sensor_msgs/Imu, sin covarianzas, en f32). La
/// orientación es respecto a un marco quieto con z hacia arriba (alineado con la
/// gravedad); hacia dónde apunta x es arbitrario (donde quedó al encender),
/// salvo que tenga magnetómetro. ImuSample, la del tutorial, no cambia.
/// Imu · 40 bytes · Un mensaje: se puede publicar.
/// agmen/1 Imu{Quaternionf{f32 x;f32 y;f32 z;f32 w} orientation;Vector3f{f32 x;f32 y;f32 z} angular_velocity;Vector3f{f32 x;f32 y;f32 z} linear_acceleration}
struct Imu {
    static constexpr std::string_view kName = "Imu";
    static constexpr std::string_view kSchema = "Imu{Quaternionf{f32 x;f32 y;f32 z;f32 w} orientation;Vector3f{f32 x;f32 y;f32 z} angular_velocity;Vector3f{f32 x;f32 y;f32 z} linear_acceleration}";
    static constexpr std::size_t kPayloadLen = 40;

    Quaternionf orientation{};  ///< la IMU vista desde un marco quieto con z arriba; NaN si no la estima
    Vector3f angular_velocity{};  ///< rad/s, en el marco de la IMU
    Vector3f linear_acceleration{};  ///< m/s², en el marco de la IMU (quieta y con z arriba marca +9.81 en z)

    /// Escribe los bytes (layout compact: alineación y relleno en 0) al final de `_out`.
    void encode_into(agmen::wire::Bytes& _out) const {
        orientation.encode_into(_out);
        angular_velocity.encode_into(_out);
        linear_acceleration.encode_into(_out);
    }

    /// Lee un Imu que empieza en el byte `_at` (el tamaño ya se revisó).
    [[nodiscard]] static Imu decode_at(agmen::wire::ByteView _p, std::size_t _at) {
        Imu _m;
        _m.orientation = Quaternionf::decode_at(_p, _at + 0);
        _m.angular_velocity = Vector3f::decode_at(_p, _at + 16);
        _m.linear_acceleration = Vector3f::decode_at(_p, _at + 28);
        return _m;
    }

    /// El struct como valor arrow. Presta los textos, bytes y arreglos: úsalo de inmediato.
    [[nodiscard]] agmen::arrow::Value to_value() const {
        return agmen::arrow::Value::structure({
            orientation.to_value(),
            angular_velocity.to_value(),
            linear_acceleration.to_value(),
        });
    }

    /// De un valor arrow (lo que decodifica agmen::arrow::Codec) a Imu.
    [[nodiscard]] static Imu from_value(const agmen::arrow::Value& _v) {
        if (_v.kind != agmen::arrow::Value::Kind::Struct || _v.items.size() != 3) {
            throw agmen::wire::WireError(agmen::wire::WireError::Kind::BadArrow,
                                         "'Imu' debía traer 3 campos");
        }
        Imu _m;
        _m.orientation = Quaternionf::from_value(_v.items[0]);
        _m.angular_velocity = Vector3f::from_value(_v.items[1]);
        _m.linear_acceleration = Vector3f::from_value(_v.items[2]);
        return _m;
    }

    void encode_payload(agmen::wire::Bytes& _out) const { encode_into(_out); }

    [[nodiscard]] static Imu decode_payload(agmen::wire::ByteView _p) {
        if (_p.size() != kPayloadLen) {
            throw agmen::wire::WireError(agmen::wire::WireError::Kind::BadPayloadSize,
                                         agmen::wire::payload_size_text(kName, kPayloadLen, _p.size()));
        }
        return decode_at(_p, 0);
    }

    friend bool operator==(const Imu&, const Imu&) = default;
};

static_assert(agmen::wire::Message<Imu>);
static_assert(agmen::wire::compact_size_v<Imu> == Imu::kPayloadLen);
static_assert(agmen::wire::schema_id_v<Imu> == 0xb656f8a397bcbc97ULL,
              "el schema_id de C++ no coincide con el de agmen gen");

/// Un marco del árbol: dónde está respecto a su padre y qué lo mueve.
/// Frame · tamaño variable (arrow, por TCP) · Tipo auxiliar: va dentro de otros.
/// agmen/1 Frame{string name;string parent;u8 kind;Vector3{f64 x;f64 y;f64 z} translation;Quaternion{f64 x;f64 y;f64 z;f64 w} rotation;string topic;u32 hold_ms;string joint;u8 joint_type;Vector3{f64 x;f64 y;f64 z} axis}
struct Frame {
    static constexpr std::string_view kName = "Frame";
    static constexpr std::string_view kSchema = "Frame{string name;string parent;u8 kind;Vector3{f64 x;f64 y;f64 z} translation;Quaternion{f64 x;f64 y;f64 z;f64 w} rotation;string topic;u32 hold_ms;string joint;u8 joint_type;Vector3{f64 x;f64 y;f64 z} axis}";
    static constexpr std::size_t kPayloadLen = 0;  // arrow: no es fijo

    std::string name{};  ///< cómo se llama (ej. "imu")
    std::string parent{};  ///< su padre (ej. "base_link"); "" en la raíz
    FrameKind kind = FrameKind::FIXED;  ///< qué lo mueve: nada, un topic o una articulación
    Vector3 translation{};  ///< la parte fija: dónde está, visto desde el padre (m)
    Quaternion rotation{};  ///< la parte fija: cómo está girado, visto desde el padre
    std::string topic{};  ///< TOPIC: de dónde llega su pose
    std::uint32_t hold_ms{};  ///< TOPIC: cuánto sigue valiendo la última muestra (0 = nada)
    std::string joint{};  ///< JOINT: el nombre de la articulación
    JointType joint_type = JointType::REVOLUTE;  ///< JOINT: si gira o se desliza
    Vector3 axis{};  ///< JOINT: el eje, después de la parte fija

    /// El struct como valor arrow. Presta los textos, bytes y arreglos: úsalo de inmediato.
    [[nodiscard]] agmen::arrow::Value to_value() const {
        return agmen::arrow::Value::structure({
            agmen::arrow::Value::text(name),
            agmen::arrow::Value::text(parent),
            agmen::arrow::Value::integer(static_cast<std::int64_t>(kind)),
            translation.to_value(),
            rotation.to_value(),
            agmen::arrow::Value::text(topic),
            agmen::arrow::Value::uinteger(hold_ms),
            agmen::arrow::Value::text(joint),
            agmen::arrow::Value::integer(static_cast<std::int64_t>(joint_type)),
            axis.to_value(),
        });
    }

    /// De un valor arrow (lo que decodifica agmen::arrow::Codec) a Frame.
    [[nodiscard]] static Frame from_value(const agmen::arrow::Value& _v) {
        if (_v.kind != agmen::arrow::Value::Kind::Struct || _v.items.size() != 10) {
            throw agmen::wire::WireError(agmen::wire::WireError::Kind::BadArrow,
                                         "'Frame' debía traer 10 campos");
        }
        Frame _m;
        _m.name = std::string(_v.items[0].text());
        _m.parent = std::string(_v.items[1].text());
        _m.kind = FrameKind_from_raw(_v.items[2].as<std::uint8_t>(), "kind");
        _m.translation = Vector3::from_value(_v.items[3]);
        _m.rotation = Quaternion::from_value(_v.items[4]);
        _m.topic = std::string(_v.items[5].text());
        _m.hold_ms = _v.items[6].as<std::uint32_t>();
        _m.joint = std::string(_v.items[7].text());
        _m.joint_type = JointType_from_raw(_v.items[8].as<std::uint8_t>(), "joint_type");
        _m.axis = Vector3::from_value(_v.items[9]);
        return _m;
    }

    friend bool operator==(const Frame&, const Frame&) = default;
};

/// Un grupo de articulaciones ([[joints]] en robot.toml): sus topics y sus nombres.
/// JointGroup · tamaño variable (arrow, por TCP) · Tipo auxiliar: va dentro de otros.
/// agmen/1 JointGroup{string name;string state;string command;string[] names;f32[] kp;f32[] kd}
struct JointGroup {
    static constexpr std::string_view kName = "JointGroup";
    static constexpr std::string_view kSchema = "JointGroup{string name;string state;string command;string[] names;f32[] kp;f32[] kd}";
    static constexpr std::size_t kPayloadLen = 0;  // arrow: no es fijo

    std::string name{};  ///< el nombre del grupo (ej. "patas")
    std::string state{};  ///< el topic del estado
    std::string command{};  ///< el topic del comando ("" si no hay)
    std::vector<std::string> names{};  ///< EL orden: names[i] es la articulación i del estado y del comando
    std::vector<float> kp{};  ///< ganancias por defecto, una por articulación (vacío si no se declaran)
    std::vector<float> kd{};  ///< lo mismo, para kd

    /// El struct como valor arrow. Presta los textos, bytes y arreglos: úsalo de inmediato.
    [[nodiscard]] agmen::arrow::Value to_value() const {
        return agmen::arrow::Value::structure({
            agmen::arrow::Value::text(name),
            agmen::arrow::Value::text(state),
            agmen::arrow::Value::text(command),
            agmen::arrow::list_of(names, [&](const auto& _e) { return agmen::arrow::Value::text(_e); }),
            agmen::arrow::Value::raw<float>(std::span<const float>(kp)),
            agmen::arrow::Value::raw<float>(std::span<const float>(kd)),
        });
    }

    /// De un valor arrow (lo que decodifica agmen::arrow::Codec) a JointGroup.
    [[nodiscard]] static JointGroup from_value(const agmen::arrow::Value& _v) {
        if (_v.kind != agmen::arrow::Value::Kind::Struct || _v.items.size() != 6) {
            throw agmen::wire::WireError(agmen::wire::WireError::Kind::BadArrow,
                                         "'JointGroup' debía traer 6 campos");
        }
        JointGroup _m;
        _m.name = std::string(_v.items[0].text());
        _m.state = std::string(_v.items[1].text());
        _m.command = std::string(_v.items[2].text());
        _m.names.clear();
        for (const auto& _e0 : agmen::arrow::items_of(_v.items[3], "names")) {
            std::string _t0{};
            _t0 = std::string(_e0.text());
            _m.names.push_back(std::move(_t0));
        }
        _m.kp = _v.items[4].numbers<float>();
        _m.kd = _v.items[5].numbers<float>();
        return _m;
    }

    friend bool operator==(const JointGroup&, const JointGroup&) = default;
};

/// En qué marco se mide lo que llega por un topic.
/// TopicFrame · tamaño variable (arrow, por TCP) · Tipo auxiliar: va dentro de otros.
/// agmen/1 TopicFrame{string topic;string frame}
struct TopicFrame {
    static constexpr std::string_view kName = "TopicFrame";
    static constexpr std::string_view kSchema = "TopicFrame{string topic;string frame}";
    static constexpr std::size_t kPayloadLen = 0;  // arrow: no es fijo

    std::string topic{};  ///< el topic (ej. "/imu")
    std::string frame{};  ///< su marco (ej. "imu")

    /// El struct como valor arrow. Presta los textos, bytes y arreglos: úsalo de inmediato.
    [[nodiscard]] agmen::arrow::Value to_value() const {
        return agmen::arrow::Value::structure({
            agmen::arrow::Value::text(topic),
            agmen::arrow::Value::text(frame),
        });
    }

    /// De un valor arrow (lo que decodifica agmen::arrow::Codec) a TopicFrame.
    [[nodiscard]] static TopicFrame from_value(const agmen::arrow::Value& _v) {
        if (_v.kind != agmen::arrow::Value::Kind::Struct || _v.items.size() != 2) {
            throw agmen::wire::WireError(agmen::wire::WireError::Kind::BadArrow,
                                         "'TopicFrame' debía traer 2 campos");
        }
        TopicFrame _m;
        _m.topic = std::string(_v.items[0].text());
        _m.frame = std::string(_v.items[1].text());
        return _m;
    }

    friend bool operator==(const TopicFrame&, const TopicFrame&) = default;
};

/// El árbol completo de un robot: sus marcos, los nombres de sus articulaciones
/// y el marco de cada topic. Va en /frames.
/// FrameTree · tamaño variable (arrow, por TCP) · Un mensaje: se puede publicar.
/// agmen/1 FrameTree{string robot;string profile;u64 version;Frame{string name;string parent;u8 kind;Vector3{f64 x;f64 y;f64 z} translation;Quaternion{f64 x;f64 y;f64 z;f64 w} rotation;string topic;u32 hold_ms;string joint;u8 joint_type;Vector3{f64 x;f64 y;f64 z} axis}[] frames;JointGroup{string name;string state;string command;string[] names;f32[] kp;f32[] kd}[] joints;TopicFrame{string topic;string frame}[] topics}
struct FrameTree {
    static constexpr std::string_view kName = "FrameTree";
    static constexpr std::string_view kSchema = "FrameTree{string robot;string profile;u64 version;Frame{string name;string parent;u8 kind;Vector3{f64 x;f64 y;f64 z} translation;Quaternion{f64 x;f64 y;f64 z;f64 w} rotation;string topic;u32 hold_ms;string joint;u8 joint_type;Vector3{f64 x;f64 y;f64 z} axis}[] frames;JointGroup{string name;string state;string command;string[] names;f32[] kp;f32[] kd}[] joints;TopicFrame{string topic;string frame}[] topics}";
    static constexpr std::size_t kPayloadLen = 0;  // arrow: no es fijo

    std::string robot{};  ///< [robot] name
    std::string profile{};  ///< el perfil activo (RFC 0011)
    std::uint64_t version{};  ///< cambia si cambia cualquier cosa de abajo
    std::vector<Frame> frames{};  ///< los marcos
    std::vector<JointGroup> joints{};  ///< los grupos de articulaciones
    std::vector<TopicFrame> topics{};  ///< el marco de cada topic

    /// El struct como valor arrow. Presta los textos, bytes y arreglos: úsalo de inmediato.
    [[nodiscard]] agmen::arrow::Value to_value() const {
        return agmen::arrow::Value::structure({
            agmen::arrow::Value::text(robot),
            agmen::arrow::Value::text(profile),
            agmen::arrow::Value::uinteger(version),
            agmen::arrow::list_of(frames, [&](const auto& _e) { return _e.to_value(); }),
            agmen::arrow::list_of(joints, [&](const auto& _e) { return _e.to_value(); }),
            agmen::arrow::list_of(topics, [&](const auto& _e) { return _e.to_value(); }),
        });
    }

    /// De un valor arrow (lo que decodifica agmen::arrow::Codec) a FrameTree.
    [[nodiscard]] static FrameTree from_value(const agmen::arrow::Value& _v) {
        if (_v.kind != agmen::arrow::Value::Kind::Struct || _v.items.size() != 6) {
            throw agmen::wire::WireError(agmen::wire::WireError::Kind::BadArrow,
                                         "'FrameTree' debía traer 6 campos");
        }
        FrameTree _m;
        _m.robot = std::string(_v.items[0].text());
        _m.profile = std::string(_v.items[1].text());
        _m.version = _v.items[2].as<std::uint64_t>();
        _m.frames.clear();
        for (const auto& _e0 : agmen::arrow::items_of(_v.items[3], "frames")) {
            Frame _t0{};
            _t0 = Frame::from_value(_e0);
            _m.frames.push_back(std::move(_t0));
        }
        _m.joints.clear();
        for (const auto& _e0 : agmen::arrow::items_of(_v.items[4], "joints")) {
            JointGroup _t0{};
            _t0 = JointGroup::from_value(_e0);
            _m.joints.push_back(std::move(_t0));
        }
        _m.topics.clear();
        for (const auto& _e0 : agmen::arrow::items_of(_v.items[5], "topics")) {
            TopicFrame _t0{};
            _t0 = TopicFrame::from_value(_e0);
            _m.topics.push_back(std::move(_t0));
        }
        return _m;
    }

    /// El codificador arrow de este tipo (se arma una vez).
    static const agmen::arrow::Codec& codec() {
        static const agmen::schema::Layout _layout(kSchema);
        static const agmen::arrow::Codec _codec(_layout);
        return _codec;
    }

    void encode_payload(agmen::wire::Bytes& _out) const { codec().encode(to_value(), _out); }

    [[nodiscard]] static FrameTree decode_payload(agmen::wire::ByteView _p) {
        return from_value(codec().decode(_p));
    }

    friend bool operator==(const FrameTree&, const FrameTree&) = default;
};

static_assert(agmen::wire::Message<FrameTree>);
static_assert(agmen::wire::is_arrow_v<FrameTree>);
static_assert(agmen::wire::schema_id_v<FrameTree> == 0xd97346b4541ac88eULL,
              "el schema_id de C++ no coincide con el de agmen gen");

/// Una vuelta de un láser plano (los campos de foxglove.LaserScan). Un rayo sin
/// eco (muy lejos) es +inf, uno demasiado cerca es -inf y una lectura mala es NaN.
/// LaserScan · tamaño variable (arrow, por TCP) · Un mensaje: se puede publicar.
/// agmen/1 LaserScan{time timestamp;string frame_id;Pose{Vector3{f64 x;f64 y;f64 z} position;Quaternion{f64 x;f64 y;f64 z;f64 w} orientation} pose;f64 start_angle;f64 end_angle;f64[] ranges;f64[] intensities}
struct LaserScan {
    static constexpr std::string_view kName = "LaserScan";
    static constexpr std::string_view kSchema = "LaserScan{time timestamp;string frame_id;Pose{Vector3{f64 x;f64 y;f64 z} position;Quaternion{f64 x;f64 y;f64 z;f64 w} orientation} pose;f64 start_angle;f64 end_angle;f64[] ranges;f64[] intensities}";
    static constexpr std::size_t kPayloadLen = 0;  // arrow: no es fijo

    std::int64_t timestamp{};  ///< cuándo se midió
    std::string frame_id{};  ///< el marco de referencia (ej. "laser")
    Pose pose{};  ///< el origen del láser en su marco (casi siempre, sin mover)
    double start_angle{};  ///< el ángulo del primer rayo (rad): 0 = eje +x, positivo hacia la izquierda
    double end_angle{};  ///< el ángulo del último rayo (rad)
    std::vector<double> ranges{};  ///< distancias (m), a ángulos iguales entre start_angle y end_angle
    std::vector<double> intensities{};  ///< una por rayo, o vacío si el láser no las da

    /// El struct como valor arrow. Presta los textos, bytes y arreglos: úsalo de inmediato.
    [[nodiscard]] agmen::arrow::Value to_value() const {
        return agmen::arrow::Value::structure({
            agmen::arrow::Value::integer(timestamp),
            agmen::arrow::Value::text(frame_id),
            pose.to_value(),
            agmen::arrow::Value::real(start_angle),
            agmen::arrow::Value::real(end_angle),
            agmen::arrow::Value::raw<double>(std::span<const double>(ranges)),
            agmen::arrow::Value::raw<double>(std::span<const double>(intensities)),
        });
    }

    /// De un valor arrow (lo que decodifica agmen::arrow::Codec) a LaserScan.
    [[nodiscard]] static LaserScan from_value(const agmen::arrow::Value& _v) {
        if (_v.kind != agmen::arrow::Value::Kind::Struct || _v.items.size() != 7) {
            throw agmen::wire::WireError(agmen::wire::WireError::Kind::BadArrow,
                                         "'LaserScan' debía traer 7 campos");
        }
        LaserScan _m;
        _m.timestamp = _v.items[0].as<std::int64_t>();
        _m.frame_id = std::string(_v.items[1].text());
        _m.pose = Pose::from_value(_v.items[2]);
        _m.start_angle = _v.items[3].as<double>();
        _m.end_angle = _v.items[4].as<double>();
        _m.ranges = _v.items[5].numbers<double>();
        _m.intensities = _v.items[6].numbers<double>();
        return _m;
    }

    /// El codificador arrow de este tipo (se arma una vez).
    static const agmen::arrow::Codec& codec() {
        static const agmen::schema::Layout _layout(kSchema);
        static const agmen::arrow::Codec _codec(_layout);
        return _codec;
    }

    void encode_payload(agmen::wire::Bytes& _out) const { codec().encode(to_value(), _out); }

    [[nodiscard]] static LaserScan decode_payload(agmen::wire::ByteView _p) {
        return from_value(codec().decode(_p));
    }

    friend bool operator==(const LaserScan&, const LaserScan&) = default;
};

static_assert(agmen::wire::Message<LaserScan>);
static_assert(agmen::wire::is_arrow_v<LaserScan>);
static_assert(agmen::wire::schema_id_v<LaserScan> == 0xde0034a32f1e5e0cULL,
              "el schema_id de C++ no coincide con el de agmen gen");

/// Un campo de cada punto o de cada celda (los campos de foxglove.PackedElementField).
/// PackedElementField · tamaño variable (arrow, por TCP) · Tipo auxiliar: va dentro de otros.
/// agmen/1 PackedElementField{string name;u32 offset;u8 type}
struct PackedElementField {
    static constexpr std::string_view kName = "PackedElementField";
    static constexpr std::string_view kSchema = "PackedElementField{string name;u32 offset;u8 type}";
    static constexpr std::size_t kPayloadLen = 0;  // arrow: no es fijo

    std::string name{};  ///< "x", "y", "z", "intensity", "red"...
    std::uint32_t offset{};  ///< en qué byte empieza, dentro de cada punto o celda
    NumericType type = NumericType::UNKNOWN;  ///< el tipo de su número

    /// El struct como valor arrow. Presta los textos, bytes y arreglos: úsalo de inmediato.
    [[nodiscard]] agmen::arrow::Value to_value() const {
        return agmen::arrow::Value::structure({
            agmen::arrow::Value::text(name),
            agmen::arrow::Value::uinteger(offset),
            agmen::arrow::Value::integer(static_cast<std::int64_t>(type)),
        });
    }

    /// De un valor arrow (lo que decodifica agmen::arrow::Codec) a PackedElementField.
    [[nodiscard]] static PackedElementField from_value(const agmen::arrow::Value& _v) {
        if (_v.kind != agmen::arrow::Value::Kind::Struct || _v.items.size() != 3) {
            throw agmen::wire::WireError(agmen::wire::WireError::Kind::BadArrow,
                                         "'PackedElementField' debía traer 3 campos");
        }
        PackedElementField _m;
        _m.name = std::string(_v.items[0].text());
        _m.offset = _v.items[1].as<std::uint32_t>();
        _m.type = NumericType_from_raw(_v.items[2].as<std::uint8_t>(), "type");
        return _m;
    }

    friend bool operator==(const PackedElementField&, const PackedElementField&) = default;
};

/// Una nube de puntos (los campos de foxglove.PointCloud).
/// PointCloud · tamaño variable (arrow, por TCP) · Un mensaje: se puede publicar.
/// agmen/1 PointCloud{time timestamp;string frame_id;Pose{Vector3{f64 x;f64 y;f64 z} position;Quaternion{f64 x;f64 y;f64 z;f64 w} orientation} pose;u32 point_stride;PackedElementField{string name;u32 offset;u8 type}[] fields;bytes data}
struct PointCloud {
    static constexpr std::string_view kName = "PointCloud";
    static constexpr std::string_view kSchema = "PointCloud{time timestamp;string frame_id;Pose{Vector3{f64 x;f64 y;f64 z} position;Quaternion{f64 x;f64 y;f64 z;f64 w} orientation} pose;u32 point_stride;PackedElementField{string name;u32 offset;u8 type}[] fields;bytes data}";
    static constexpr std::size_t kPayloadLen = 0;  // arrow: no es fijo

    std::int64_t timestamp{};  ///< cuándo se midió
    std::string frame_id{};  ///< el marco de referencia (ej. "lidar")
    Pose pose{};  ///< el origen de la nube en su marco (casi siempre, sin mover)
    std::uint32_t point_stride{};  ///< bytes por punto
    std::vector<PackedElementField> fields{};  ///< qué trae cada punto; para dibujarla, al menos dos de x, y, z (m)
    std::vector<std::uint8_t> data{};  ///< los puntos, uno tras otro

    /// El struct como valor arrow. Presta los textos, bytes y arreglos: úsalo de inmediato.
    [[nodiscard]] agmen::arrow::Value to_value() const {
        return agmen::arrow::Value::structure({
            agmen::arrow::Value::integer(timestamp),
            agmen::arrow::Value::text(frame_id),
            pose.to_value(),
            agmen::arrow::Value::uinteger(point_stride),
            agmen::arrow::list_of(fields, [&](const auto& _e) { return _e.to_value(); }),
            agmen::arrow::Value::blob(agmen::wire::ByteView(data)),
        });
    }

    /// De un valor arrow (lo que decodifica agmen::arrow::Codec) a PointCloud.
    [[nodiscard]] static PointCloud from_value(const agmen::arrow::Value& _v) {
        if (_v.kind != agmen::arrow::Value::Kind::Struct || _v.items.size() != 6) {
            throw agmen::wire::WireError(agmen::wire::WireError::Kind::BadArrow,
                                         "'PointCloud' debía traer 6 campos");
        }
        PointCloud _m;
        _m.timestamp = _v.items[0].as<std::int64_t>();
        _m.frame_id = std::string(_v.items[1].text());
        _m.pose = Pose::from_value(_v.items[2]);
        _m.point_stride = _v.items[3].as<std::uint32_t>();
        _m.fields.clear();
        for (const auto& _e0 : agmen::arrow::items_of(_v.items[4], "fields")) {
            PackedElementField _t0{};
            _t0 = PackedElementField::from_value(_e0);
            _m.fields.push_back(std::move(_t0));
        }
        _m.data.assign(_v.items[5].bytes().begin(), _v.items[5].bytes().end());
        return _m;
    }

    /// El codificador arrow de este tipo (se arma una vez).
    static const agmen::arrow::Codec& codec() {
        static const agmen::schema::Layout _layout(kSchema);
        static const agmen::arrow::Codec _codec(_layout);
        return _codec;
    }

    void encode_payload(agmen::wire::Bytes& _out) const { codec().encode(to_value(), _out); }

    [[nodiscard]] static PointCloud decode_payload(agmen::wire::ByteView _p) {
        return from_value(codec().decode(_p));
    }

    friend bool operator==(const PointCloud&, const PointCloud&) = default;
};

static_assert(agmen::wire::Message<PointCloud>);
static_assert(agmen::wire::is_arrow_v<PointCloud>);
static_assert(agmen::wire::schema_id_v<PointCloud> == 0x09ac145efc4b2b42ULL,
              "el schema_id de C++ no coincide con el de agmen gen");

/// Un mapa 2D (los campos de foxglove.Grid). Un mapa de ocupación es una Grid con
/// un solo campo "occupancy" de tipo INT8: -1 no se sabe, 0 libre, 100 ocupado, y
/// lo de en medio es qué tan probable es que esté ocupado, en por ciento.
/// Grid · tamaño variable (arrow, por TCP) · Un mensaje: se puede publicar.
/// agmen/1 Grid{time timestamp;string frame_id;Pose{Vector3{f64 x;f64 y;f64 z} position;Quaternion{f64 x;f64 y;f64 z;f64 w} orientation} pose;u32 column_count;Vector2{f64 x;f64 y} cell_size;u32 row_stride;u32 cell_stride;PackedElementField{string name;u32 offset;u8 type}[] fields;bytes data}
struct Grid {
    static constexpr std::string_view kName = "Grid";
    static constexpr std::string_view kSchema = "Grid{time timestamp;string frame_id;Pose{Vector3{f64 x;f64 y;f64 z} position;Quaternion{f64 x;f64 y;f64 z;f64 w} orientation} pose;u32 column_count;Vector2{f64 x;f64 y} cell_size;u32 row_stride;u32 cell_stride;PackedElementField{string name;u32 offset;u8 type}[] fields;bytes data}";
    static constexpr std::size_t kPayloadLen = 0;  // arrow: no es fijo

    std::int64_t timestamp{};  ///< cuándo se hizo
    std::string frame_id{};  ///< el marco de referencia (ej. "map")
    Pose pose{};  ///< la esquina de la celda (0, 0)
    std::uint32_t column_count{};  ///< cuántas columnas (a lo largo de x)
    Vector2 cell_size{};  ///< m por celda, en x y en y
    std::uint32_t row_stride{};  ///< bytes por renglón
    std::uint32_t cell_stride{};  ///< bytes por celda
    std::vector<PackedElementField> fields{};  ///< qué trae cada celda
    std::vector<std::uint8_t> data{};  ///< renglón por renglón; el primero es el de y = 0

    /// El struct como valor arrow. Presta los textos, bytes y arreglos: úsalo de inmediato.
    [[nodiscard]] agmen::arrow::Value to_value() const {
        return agmen::arrow::Value::structure({
            agmen::arrow::Value::integer(timestamp),
            agmen::arrow::Value::text(frame_id),
            pose.to_value(),
            agmen::arrow::Value::uinteger(column_count),
            cell_size.to_value(),
            agmen::arrow::Value::uinteger(row_stride),
            agmen::arrow::Value::uinteger(cell_stride),
            agmen::arrow::list_of(fields, [&](const auto& _e) { return _e.to_value(); }),
            agmen::arrow::Value::blob(agmen::wire::ByteView(data)),
        });
    }

    /// De un valor arrow (lo que decodifica agmen::arrow::Codec) a Grid.
    [[nodiscard]] static Grid from_value(const agmen::arrow::Value& _v) {
        if (_v.kind != agmen::arrow::Value::Kind::Struct || _v.items.size() != 9) {
            throw agmen::wire::WireError(agmen::wire::WireError::Kind::BadArrow,
                                         "'Grid' debía traer 9 campos");
        }
        Grid _m;
        _m.timestamp = _v.items[0].as<std::int64_t>();
        _m.frame_id = std::string(_v.items[1].text());
        _m.pose = Pose::from_value(_v.items[2]);
        _m.column_count = _v.items[3].as<std::uint32_t>();
        _m.cell_size = Vector2::from_value(_v.items[4]);
        _m.row_stride = _v.items[5].as<std::uint32_t>();
        _m.cell_stride = _v.items[6].as<std::uint32_t>();
        _m.fields.clear();
        for (const auto& _e0 : agmen::arrow::items_of(_v.items[7], "fields")) {
            PackedElementField _t0{};
            _t0 = PackedElementField::from_value(_e0);
            _m.fields.push_back(std::move(_t0));
        }
        _m.data.assign(_v.items[8].bytes().begin(), _v.items[8].bytes().end());
        return _m;
    }

    /// El codificador arrow de este tipo (se arma una vez).
    static const agmen::arrow::Codec& codec() {
        static const agmen::schema::Layout _layout(kSchema);
        static const agmen::arrow::Codec _codec(_layout);
        return _codec;
    }

    void encode_payload(agmen::wire::Bytes& _out) const { codec().encode(to_value(), _out); }

    [[nodiscard]] static Grid decode_payload(agmen::wire::ByteView _p) {
        return from_value(codec().decode(_p));
    }

    friend bool operator==(const Grid&, const Grid&) = default;
};

static_assert(agmen::wire::Message<Grid>);
static_assert(agmen::wire::is_arrow_v<Grid>);
static_assert(agmen::wire::schema_id_v<Grid> == 0xbb40b4446256d96fULL,
              "el schema_id de C++ no coincide con el de agmen gen");

/// Varias poses en un mismo marco (los campos de foxglove.PosesInFrame): un camino.
/// PosesInFrame · tamaño variable (arrow, por TCP) · Un mensaje: se puede publicar.
/// agmen/1 PosesInFrame{time timestamp;string frame_id;Pose{Vector3{f64 x;f64 y;f64 z} position;Quaternion{f64 x;f64 y;f64 z;f64 w} orientation}[] poses}
struct PosesInFrame {
    static constexpr std::string_view kName = "PosesInFrame";
    static constexpr std::string_view kSchema = "PosesInFrame{time timestamp;string frame_id;Pose{Vector3{f64 x;f64 y;f64 z} position;Quaternion{f64 x;f64 y;f64 z;f64 w} orientation}[] poses}";
    static constexpr std::size_t kPayloadLen = 0;  // arrow: no es fijo

    std::int64_t timestamp{};  ///< cuándo se calculó
    std::string frame_id{};  ///< el marco de referencia (ej. "map")
    std::vector<Pose> poses{};  ///< las poses, en orden

    /// El struct como valor arrow. Presta los textos, bytes y arreglos: úsalo de inmediato.
    [[nodiscard]] agmen::arrow::Value to_value() const {
        return agmen::arrow::Value::structure({
            agmen::arrow::Value::integer(timestamp),
            agmen::arrow::Value::text(frame_id),
            agmen::arrow::list_of(poses, [&](const auto& _e) { return _e.to_value(); }),
        });
    }

    /// De un valor arrow (lo que decodifica agmen::arrow::Codec) a PosesInFrame.
    [[nodiscard]] static PosesInFrame from_value(const agmen::arrow::Value& _v) {
        if (_v.kind != agmen::arrow::Value::Kind::Struct || _v.items.size() != 3) {
            throw agmen::wire::WireError(agmen::wire::WireError::Kind::BadArrow,
                                         "'PosesInFrame' debía traer 3 campos");
        }
        PosesInFrame _m;
        _m.timestamp = _v.items[0].as<std::int64_t>();
        _m.frame_id = std::string(_v.items[1].text());
        _m.poses.clear();
        for (const auto& _e0 : agmen::arrow::items_of(_v.items[2], "poses")) {
            Pose _t0{};
            _t0 = Pose::from_value(_e0);
            _m.poses.push_back(std::move(_t0));
        }
        return _m;
    }

    /// El codificador arrow de este tipo (se arma una vez).
    static const agmen::arrow::Codec& codec() {
        static const agmen::schema::Layout _layout(kSchema);
        static const agmen::arrow::Codec _codec(_layout);
        return _codec;
    }

    void encode_payload(agmen::wire::Bytes& _out) const { codec().encode(to_value(), _out); }

    [[nodiscard]] static PosesInFrame decode_payload(agmen::wire::ByteView _p) {
        return from_value(codec().decode(_p));
    }

    friend bool operator==(const PosesInFrame&, const PosesInFrame&) = default;
};

static_assert(agmen::wire::Message<PosesInFrame>);
static_assert(agmen::wire::is_arrow_v<PosesInFrame>);
static_assert(agmen::wire::schema_id_v<PosesInFrame> == 0x1828de147188788bULL,
              "el schema_id de C++ no coincide con el de agmen gen");

/// Una transformación con los nombres de sus marcos (los campos de foxglove.FrameTransform).
/// FrameTransform · tamaño variable (arrow, por TCP) · Tipo auxiliar: va dentro de otros.
/// agmen/1 FrameTransform{time timestamp;string parent_frame_id;string child_frame_id;Vector3{f64 x;f64 y;f64 z} translation;Quaternion{f64 x;f64 y;f64 z;f64 w} rotation}
struct FrameTransform {
    static constexpr std::string_view kName = "FrameTransform";
    static constexpr std::string_view kSchema = "FrameTransform{time timestamp;string parent_frame_id;string child_frame_id;Vector3{f64 x;f64 y;f64 z} translation;Quaternion{f64 x;f64 y;f64 z;f64 w} rotation}";
    static constexpr std::size_t kPayloadLen = 0;  // arrow: no es fijo

    std::int64_t timestamp{};  ///< de cuándo es
    std::string parent_frame_id{};  ///< el marco padre
    std::string child_frame_id{};  ///< el marco hijo
    Vector3 translation{};  ///< dónde está el origen del hijo, visto desde el padre (m)
    Quaternion rotation{};  ///< cómo está girado el hijo, visto desde el padre

    /// El struct como valor arrow. Presta los textos, bytes y arreglos: úsalo de inmediato.
    [[nodiscard]] agmen::arrow::Value to_value() const {
        return agmen::arrow::Value::structure({
            agmen::arrow::Value::integer(timestamp),
            agmen::arrow::Value::text(parent_frame_id),
            agmen::arrow::Value::text(child_frame_id),
            translation.to_value(),
            rotation.to_value(),
        });
    }

    /// De un valor arrow (lo que decodifica agmen::arrow::Codec) a FrameTransform.
    [[nodiscard]] static FrameTransform from_value(const agmen::arrow::Value& _v) {
        if (_v.kind != agmen::arrow::Value::Kind::Struct || _v.items.size() != 5) {
            throw agmen::wire::WireError(agmen::wire::WireError::Kind::BadArrow,
                                         "'FrameTransform' debía traer 5 campos");
        }
        FrameTransform _m;
        _m.timestamp = _v.items[0].as<std::int64_t>();
        _m.parent_frame_id = std::string(_v.items[1].text());
        _m.child_frame_id = std::string(_v.items[2].text());
        _m.translation = Vector3::from_value(_v.items[3]);
        _m.rotation = Quaternion::from_value(_v.items[4]);
        return _m;
    }

    friend bool operator==(const FrameTransform&, const FrameTransform&) = default;
};

/// Varias transformaciones (los campos de foxglove.FrameTransforms), para marcos
/// que no se conocen de antemano. Los demás se declaran en robot.toml.
/// FrameTransforms · tamaño variable (arrow, por TCP) · Un mensaje: se puede publicar.
/// agmen/1 FrameTransforms{FrameTransform{time timestamp;string parent_frame_id;string child_frame_id;Vector3{f64 x;f64 y;f64 z} translation;Quaternion{f64 x;f64 y;f64 z;f64 w} rotation}[] transforms}
struct FrameTransforms {
    static constexpr std::string_view kName = "FrameTransforms";
    static constexpr std::string_view kSchema = "FrameTransforms{FrameTransform{time timestamp;string parent_frame_id;string child_frame_id;Vector3{f64 x;f64 y;f64 z} translation;Quaternion{f64 x;f64 y;f64 z;f64 w} rotation}[] transforms}";
    static constexpr std::size_t kPayloadLen = 0;  // arrow: no es fijo

    std::vector<FrameTransform> transforms{};

    /// El struct como valor arrow. Presta los textos, bytes y arreglos: úsalo de inmediato.
    [[nodiscard]] agmen::arrow::Value to_value() const {
        return agmen::arrow::Value::structure({
            agmen::arrow::list_of(transforms, [&](const auto& _e) { return _e.to_value(); }),
        });
    }

    /// De un valor arrow (lo que decodifica agmen::arrow::Codec) a FrameTransforms.
    [[nodiscard]] static FrameTransforms from_value(const agmen::arrow::Value& _v) {
        if (_v.kind != agmen::arrow::Value::Kind::Struct || _v.items.size() != 1) {
            throw agmen::wire::WireError(agmen::wire::WireError::Kind::BadArrow,
                                         "'FrameTransforms' debía traer 1 campos");
        }
        FrameTransforms _m;
        _m.transforms.clear();
        for (const auto& _e0 : agmen::arrow::items_of(_v.items[0], "transforms")) {
            FrameTransform _t0{};
            _t0 = FrameTransform::from_value(_e0);
            _m.transforms.push_back(std::move(_t0));
        }
        return _m;
    }

    /// El codificador arrow de este tipo (se arma una vez).
    static const agmen::arrow::Codec& codec() {
        static const agmen::schema::Layout _layout(kSchema);
        static const agmen::arrow::Codec _codec(_layout);
        return _codec;
    }

    void encode_payload(agmen::wire::Bytes& _out) const { codec().encode(to_value(), _out); }

    [[nodiscard]] static FrameTransforms decode_payload(agmen::wire::ByteView _p) {
        return from_value(codec().decode(_p));
    }

    friend bool operator==(const FrameTransforms&, const FrameTransforms&) = default;
};

static_assert(agmen::wire::Message<FrameTransforms>);
static_assert(agmen::wire::is_arrow_v<FrameTransforms>);
static_assert(agmen::wire::schema_id_v<FrameTransforms> == 0x288813c49b0df461ULL,
              "el schema_id de C++ no coincide con el de agmen gen");

/// Una trayectoria de N articulaciones en T instantes. Quien mueve el robot la
/// revisa antes de usarla: check() en Python y agmen::msgs::check() en C++
/// (<agmen/trajectory.hpp>).
/// JointTrajectory · tamaño variable (arrow, por TCP) · Un mensaje: se puede publicar.
/// agmen/1 JointTrajectory{time timestamp;string joints;duration[] time_from_start;tensor<f32,2> positions;tensor<f32,2> velocities;tensor<f32,2> accelerations;tensor<f32,2> effort}
struct JointTrajectory {
    static constexpr std::string_view kName = "JointTrajectory";
    static constexpr std::string_view kSchema = "JointTrajectory{time timestamp;string joints;duration[] time_from_start;tensor<f32,2> positions;tensor<f32,2> velocities;tensor<f32,2> accelerations;tensor<f32,2> effort}";
    static constexpr std::size_t kPayloadLen = 0;  // arrow: no es fijo

    std::int64_t timestamp{};  ///< cuándo empieza
    std::string joints{};  ///< el grupo de [[joints]] (ej. "brazo")
    std::vector<std::int64_t> time_from_start{};  ///< T instantes, desde timestamp
    agmen::Tensor<float> positions{{0, 0}, {}};  ///< [T, N] (rad, o m si se desliza)
    agmen::Tensor<float> velocities{{0, 0}, {}};  ///< [T, N] (rad/s o m/s), o vacío
    agmen::Tensor<float> accelerations{{0, 0}, {}};  ///< [T, N] (rad/s² o m/s²), o vacío
    agmen::Tensor<float> effort{{0, 0}, {}};  ///< [T, N] (N·m o N), o vacío

    /// El struct como valor arrow. Presta los textos, bytes y arreglos: úsalo de inmediato.
    [[nodiscard]] agmen::arrow::Value to_value() const {
        return agmen::arrow::Value::structure({
            agmen::arrow::Value::integer(timestamp),
            agmen::arrow::Value::text(joints),
            agmen::arrow::Value::raw<std::int64_t>(std::span<const std::int64_t>(time_from_start)),
            agmen::arrow::Value::tensor<float>(positions.shape, std::span<const float>(positions.data)),
            agmen::arrow::Value::tensor<float>(velocities.shape, std::span<const float>(velocities.data)),
            agmen::arrow::Value::tensor<float>(accelerations.shape, std::span<const float>(accelerations.data)),
            agmen::arrow::Value::tensor<float>(effort.shape, std::span<const float>(effort.data)),
        });
    }

    /// De un valor arrow (lo que decodifica agmen::arrow::Codec) a JointTrajectory.
    [[nodiscard]] static JointTrajectory from_value(const agmen::arrow::Value& _v) {
        if (_v.kind != agmen::arrow::Value::Kind::Struct || _v.items.size() != 7) {
            throw agmen::wire::WireError(agmen::wire::WireError::Kind::BadArrow,
                                         "'JointTrajectory' debía traer 7 campos");
        }
        JointTrajectory _m;
        _m.timestamp = _v.items[0].as<std::int64_t>();
        _m.joints = std::string(_v.items[1].text());
        _m.time_from_start = _v.items[2].numbers<std::int64_t>();
        _m.positions.shape = _v.items[3].shape;
        _m.positions.data = _v.items[3].numbers<float>();
        _m.velocities.shape = _v.items[4].shape;
        _m.velocities.data = _v.items[4].numbers<float>();
        _m.accelerations.shape = _v.items[5].shape;
        _m.accelerations.data = _v.items[5].numbers<float>();
        _m.effort.shape = _v.items[6].shape;
        _m.effort.data = _v.items[6].numbers<float>();
        return _m;
    }

    /// El codificador arrow de este tipo (se arma una vez).
    static const agmen::arrow::Codec& codec() {
        static const agmen::schema::Layout _layout(kSchema);
        static const agmen::arrow::Codec _codec(_layout);
        return _codec;
    }

    void encode_payload(agmen::wire::Bytes& _out) const { codec().encode(to_value(), _out); }

    [[nodiscard]] static JointTrajectory decode_payload(agmen::wire::ByteView _p) {
        return from_value(codec().decode(_p));
    }

    friend bool operator==(const JointTrajectory&, const JointTrajectory&) = default;
};

static_assert(agmen::wire::Message<JointTrajectory>);
static_assert(agmen::wire::is_arrow_v<JointTrajectory>);
static_assert(agmen::wire::schema_id_v<JointTrajectory> == 0x5138fada51a98b70ULL,
              "el schema_id de C++ no coincide con el de agmen gen");

}  // namespace agmen::msgs
