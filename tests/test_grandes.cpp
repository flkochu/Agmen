// Los mensajes estándar grandes de <agmen/msgs.hpp> (RFC 0013 §3.5) contra los vectores de prueba compartidos
// (tests/vectors/grandes.txt), los mismos que revisan Python (python/test_msgs_grandes.py) y JavaScript:
//   - el texto canónico y el schema_id son los del vector;
//   - T{} de C++ da EXACTAMENTE los bytes del valor por defecto de Python (también con tensores sin llenar);
//   - decodificar cada payload y volver a codificar da los mismos bytes (NaN incluidos);
//   - armados a mano en C++ dan los bytes que armó Python;
//   - agmen::msgs::check() (<agmen/trajectory.hpp>) da el mismo error que JointTrajectory.check() en Python;
//   - tensores sin llenar en un .agmen cualquiera (tests/grandes_usuario.agmen), también en structs y listas.
#include "grandes_usuario.hpp"   // generado por agmen_add_messages(grandes_usuario_msgs tests/grandes_usuario.agmen)

#include <agmen/trajectory.hpp>

#include <cmath>
#include <cstdio>
#include <fstream>
#include <limits>
#include <map>
#include <sstream>
#include <string>
#include <vector>

#ifndef AGMEN_GRANDES_FILE
#error "CMake debe definir AGMEN_GRANDES_FILE"
#endif

namespace {

using agmen::wire::Bytes;
namespace m = agmen::msgs;

int g_failures = 0;

#define CHECK(cond)                                                                 \
    do {                                                                            \
        if (!(cond)) {                                                              \
            std::fprintf(stderr, "  FALLA %s:%d: %s\n", __FILE__, __LINE__, #cond); \
            ++g_failures;                                                           \
        }                                                                           \
    } while (0)

struct Tipo {
    std::string kind, text, id;
    std::map<std::string, Bytes> valores;   // etiqueta → payload
};
struct Caso {
    std::string etiqueta, error;
    Bytes payload;
};

std::map<std::string, Tipo> g_tipos;
std::vector<Caso> g_trayectorias;

Bytes from_hex(const std::string& h) {
    Bytes b;
    for (std::size_t i = 0; i + 1 < h.size(); i += 2) {
        b.push_back(static_cast<std::uint8_t>(std::stoul(h.substr(i, 2), nullptr, 16)));
    }
    return b;
}

void load_vectors() {
    std::ifstream in(AGMEN_GRANDES_FILE);
    std::string line;
    while (std::getline(in, line)) {
        if (!line.empty() && line.back() == '\r') line.pop_back();   // por si git lo cambió a CRLF
        std::vector<std::string> c;
        std::stringstream ss(line);
        for (std::string col; std::getline(ss, col, '\t');) c.push_back(col);
        if (c.empty()) continue;
        if (c[0] == "tipo") {
            Tipo& t = g_tipos[c.at(1)];
            t.kind = c.at(2);
            t.text = c.at(3);
            t.id = c.at(4);
        } else if (c[0] == "valor") {
            g_tipos[c.at(1)].valores[c.at(2)] = from_hex(c.at(4));
        } else if (c[0] == "trayectoria") {
            g_trayectorias.push_back({c.at(1), c.at(3) == "-" ? std::string() : c.at(3), from_hex(c.at(2))});
        }
    }
}

/// Un struct con campos variables no se publica solo, pero se codifica con su esquema.
template <class T>
const agmen::arrow::Codec& codec_of() {
    static const agmen::schema::Layout layout(T::kSchema);
    static const agmen::arrow::Codec codec(layout);
    return codec;
}
template <class T>
Bytes bytes_of(const T& v) {
    if constexpr (agmen::wire::Message<T>) {
        Bytes out;
        v.encode_payload(out);
        return out;
    } else {
        return codec_of<T>().encode(v.to_value());
    }
}
template <class T>
T read(const Bytes& payload) {
    if constexpr (agmen::wire::Message<T>) {
        return T::decode_payload(payload);
    } else {
        return T::from_value(codec_of<T>().decode(payload));
    }
}

template <class T>
std::map<std::string, T> check_type() {
    std::map<std::string, T> decoded;
    const std::string name(T::kName);
    if (g_tipos.count(name) == 0) {
        std::fprintf(stderr, "  FALLA: no hay vector para %s\n", name.c_str());
        ++g_failures;
        return decoded;
    }
    const Tipo& v = g_tipos.at(name);
    char id[32];
    std::snprintf(id, sizeof id, "0x%016llx",
                  static_cast<unsigned long long>(
                      agmen::wire::fnv1a64(T::kSchema, agmen::wire::fnv1a64(agmen::wire::kSchemaPrefix))));
    CHECK(std::string(agmen::wire::kSchemaPrefix) + std::string(T::kSchema) == v.text);
    CHECK(id == v.id);
    CHECK((v.kind == "message") == agmen::wire::Message<T>);
    CHECK(v.valores.size() >= 2);
    for (const auto& [etiqueta, payload] : v.valores) {
        decoded[etiqueta] = read<T>(payload);
        if (bytes_of(decoded[etiqueta]) != payload) {
            std::fprintf(stderr, "  FALLA %s %s: volver a codificar no da los mismos bytes\n", name.c_str(),
                         etiqueta.c_str());
            ++g_failures;
        }
    }
    CHECK(bytes_of(T{}) == v.valores.at("por_defecto"));
    CHECK(T{} == decoded.at("por_defecto"));
    std::printf("  ok %-19s %s  (%zu valores)\n", name.c_str(), v.id.c_str(), v.valores.size());
    return decoded;
}

template <class F>
std::string error_of(F&& f) {
    try {
        f();
    } catch (const std::exception& e) {
        return e.what();
    }
    return {};
}

template <class T>
void put(std::vector<std::uint8_t>& out, T v) {
    const auto* p = reinterpret_cast<const std::uint8_t*>(&v);
    out.insert(out.end(), p, p + sizeof v);
}

/// Armados a mano en C++: los mismos bytes que armó Python (generar_grandes.py).
void check_a_mano() {
    constexpr std::int64_t t0 = 1'700'000'000'123'456'789;
    constexpr float nan = std::numeric_limits<float>::quiet_NaN();
    const m::Pose pose1{{1.5, -2.25, 0.125},
                        {0.0916432938695913, 0.1832865877391826, 0.2749298816087739, 0.9393727128473789}};

    m::LaserScan laser;
    laser.timestamp = t0;
    laser.frame_id = "láser";
    laser.end_angle = 3.0;
    laser.ranges = {0.5, 1.5, 2.5, 3.5};
    CHECK(bytes_of(laser) == g_tipos.at("LaserScan").valores.at("sin_intensidades"));

    m::PointCloud nube;
    nube.timestamp = t0;
    nube.frame_id = "lidar";
    nube.pose = pose1;
    nube.point_stride = 16;
    nube.fields = {{"x", 0, m::NumericType::FLOAT32},
                   {"y", 4, m::NumericType::FLOAT32},
                   {"z", 8, m::NumericType::FLOAT32},
                   {"intensity", 12, m::NumericType::FLOAT32}};
    for (const float v : {1.0f, 2.0f, 3.0f, 0.5f, -1.5f, 0.25f, 8.0f, 0.75f, nan, nan, nan, 0.0f}) put(nube.data, v);
    CHECK(bytes_of(nube) == g_tipos.at("PointCloud").valores.at("xyz_intensity"));

    m::Grid mapa;
    mapa.timestamp = t0;
    mapa.frame_id = "map";
    mapa.pose = {{-0.5, 4.0, 0.75}, {-0.24643017856379415, 0.12321508928189707, 0.4928603571275883, 0.8253356149096783}};
    mapa.column_count = 3;
    mapa.cell_size = {0.05, 0.1};
    mapa.row_stride = 3;
    mapa.cell_stride = 1;
    mapa.fields = {{"occupancy", 0, m::NumericType::INT8}};
    for (const int v : {-1, 0, 100, 50, -1, 1}) put(mapa.data, static_cast<std::int8_t>(v));
    CHECK(bytes_of(mapa) == g_tipos.at("Grid").valores.at("ocupacion"));

    // Solo positions: lo que no se llena queda vacío y se publica (antes había que darle la forma a mano).
    m::JointTrajectory t;
    t.timestamp = t0;
    t.joints = "brazo";
    t.time_from_start = {0, 20'000'000, 40'000'000};
    t.positions = {{3, 2}, {0.1f, -0.2f, 0.3f, -0.4f, 0.5f, -0.6f}};
    CHECK(bytes_of(t) == g_tipos.at("JointTrajectory").valores.at("posiciones"));
    m::check(t);
}

void check_trayectorias() {
    CHECK(g_trayectorias.size() >= 24);
    for (const Caso& c : g_trayectorias) {
        const auto t = m::JointTrajectory::decode_payload(c.payload);
        const std::string got = error_of([&] { m::check(t); });
        if (got != c.error) {
            std::fprintf(stderr, "  FALLA trayectoria %s:\n    esperaba: %s\n    llegó:    %s\n", c.etiqueta.c_str(),
                         c.error.c_str(), got.c_str());
            ++g_failures;
        }
    }
    // Lo que no puede llegar por la red, pero sí armarse mal en C++.
    m::JointTrajectory t;
    t.joints = "brazo";
    t.time_from_start = {0};
    t.positions = {{1, 3}, {1.0f, 2.0f}};
    CHECK(error_of([&] { m::check(t); }) == "JointTrajectory: positions tiene forma [1, 3] y trae 2 datos");
    t.positions = {{1, 1}, {1.0f, 2.0f}};
    CHECK(error_of([&] { m::check(t); }) == "JointTrajectory: positions tiene forma [1, 1] y trae 2 datos");
    t.positions = {{1, 1}, {1.0f}};
    t.velocities = {{1, 0}, {1.0f}};                       // una columna de menos no es "vacío" si trae datos
    CHECK(error_of([&] { m::check(t); }) == "JointTrajectory: velocities tiene forma [1, 0] y trae 1 datos");
    t.velocities = {{0, 0}, {}};
    t.positions = {{2}, {1.0f, 2.0f}};
    CHECK(error_of([&] { m::check(t); }) == "JointTrajectory: positions tiene forma [2]: debe ser [T, N]");
    t.positions = {{-1, -2}, {1.0f, 2.0f}};
    CHECK(error_of([&] { m::check(t); }) == "JointTrajectory: positions tiene forma [-1, -2]: debe ser [T, N]");
    t.positions = {{1, 2}, {1.0f, 2.0f}};
    t.effort = {{}, {}};
    CHECK(error_of([&] { m::check(t); }) == "JointTrajectory: effort tiene forma []: debe ser [T, N]");
    try {
        m::check(m::JointTrajectory{});
        CHECK(false);
    } catch (const agmen::wire::WireError& e) {
        CHECK(e.kind() == agmen::wire::WireError::Kind::BadValue);
    }
    std::printf("  ok check(): %zu trayectorias, los mismos errores que Python\n", g_trayectorias.size());
}

void check_tensores_sin_llenar() {
    namespace u = pruebas_grandes;
    u::Red r;
    CHECK(r.una.shape == (std::vector<std::int32_t>{0}) && r.cuatro.shape == (std::vector<std::int32_t>{0, 0, 0, 0}));
    CHECK(r.suelta.pesos.shape.size() == 3 && r.par[1].pesos.shape.size() == 3 && r.plan.effort.shape.size() == 2);
    r.capas.resize(2);                                     // los que nacen dentro de una lista también
    CHECK(r.capas[1].pesos.shape.size() == 3);
    r.capas[0].nombre = "a";
    r.malla[1][0].nombre = "m10";
    r.nombres[1][2][0] = "n120";
    const Bytes b = bytes_of(r);
    const u::Red otra = u::Red::decode_payload(b);
    CHECK(otra == r && otra.malla[1][0].nombre == "m10" && otra.nombres[1][2][0] == "n120");
    // El codificador sigue estricto: sin forma no se publica, y el error dice cómo dejarlo vacío.
    r.capas[1].pesos = {};
    CHECK(error_of([&] { (void)bytes_of(r); }).find("'capas[].pesos[1]' es tensor<f32,3> y llegó con 0 dimensiones: para "
                                                     "dejarlo vacío, shape = {0, 0, 0}") != std::string::npos);
    r.capas[1].pesos = {{1, 2}, {1.0f, 2.0f}};             // con datos no es que lo quisiera vacío: sin pista
    CHECK(error_of([&] { (void)bytes_of(r); }).ends_with("y llegó con 2 dimensiones"));
}

}  // namespace

static_assert(static_cast<int>(m::NumericType::UNKNOWN) == 0 && static_cast<int>(m::NumericType::FLOAT32) == 7 &&
              static_cast<int>(m::NumericType::FLOAT64) == 8 && static_cast<int>(m::NumericType::FLOAT16) == 9);

int main() {
    load_vectors();
    std::printf("Mensajes grandes de <agmen/msgs.hpp> contra %zu tipos de %s:\n", g_tipos.size(), AGMEN_GRANDES_FILE);
    CHECK(g_tipos.size() == 8);

    const auto laser = check_type<m::LaserScan>();
    const auto campo = check_type<m::PackedElementField>();
    const auto nube = check_type<m::PointCloud>();
    const auto mapa = check_type<m::Grid>();
    const auto camino = check_type<m::PosesInFrame>();
    const auto ft = check_type<m::FrameTransform>();
    const auto fts = check_type<m::FrameTransforms>();
    const auto tray = check_type<m::JointTrajectory>();
    if (g_failures) return 1;   // sin los valores, lo de abajo no se puede revisar

    // Cada número en su campo (un campo cambiado de lugar daría los mismos bytes de ida y vuelta).
    const m::LaserScan& l = laser.at("ejemplo");
    CHECK(l.start_angle == -1.5 && l.end_angle == 1.5 && l.ranges.size() == 5 && l.intensities.at(4) == 47.5);
    CHECK(std::isinf(l.ranges.at(1)) && l.ranges.at(2) < 0 && std::isnan(l.ranges.at(3)));
    CHECK(campo.at("float16").type == m::NumericType::FLOAT16 && campo.at("float16").offset == 2);
    CHECK(nube.at("todos_los_tipos").fields.size() == 10 && nube.at("todos_los_tipos").point_stride == 32);
    CHECK(mapa.at("con_relleno").row_stride == 12 && mapa.at("con_relleno").cell_stride == 5);
    CHECK(camino.at("camino").poses.size() == 3 && camino.at("camino").poses.at(2).position.y == 4.0);
    CHECK(ft.at("ejemplo").parent_frame_id == "map" && ft.at("ejemplo").child_frame_id == "etiqueta_7");
    CHECK(fts.at("dos").transforms.at(1).parent_frame_id == "cámara" && fts.at("dos").transforms.at(1).rotation.w > 0.9);
    const m::JointTrajectory& t = tray.at("completa");
    CHECK(t.velocities.data.at(0) == 1.0f && t.accelerations.data.at(0) == 7.0f && t.effort.data.at(1) == 0.5f);

    check_a_mano();
    check_trayectorias();
    check_tensores_sin_llenar();

    if (g_failures) {
        std::fprintf(stderr, "%d fallas\n", g_failures);
        return 1;
    }
    std::puts("todo bien");
    return 0;
}
