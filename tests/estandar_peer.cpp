// El compañero de C++ de scripts/estandar_smoke.py: publica o recibe mensajes estándar por un topic con el hub.
// TIPO es odometry, imu (UDP), pointcloud o trajectory (arrow: por TCP o memoria compartida).
//   estandar_peer pub TIPO /topic N    publica N mensajes a 100 Hz; t_data = 5e9 + 1000*i
//   estandar_peer sub TIPO /topic N    recibe N mensajes y por cada uno imprime "RX t_data payload_hex"
// Los valores de cada mensaje i salen de i (los mismos que arma el script en Python).
#include <agmen/agmen.hpp>
#include <agmen/geometry.hpp>
#include <agmen/msgs.hpp>
#include <agmen/trajectory.hpp>

#include <array>
#include <bit>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <string>
#include <thread>
#include <type_traits>

namespace {
namespace m = agmen::msgs;

std::string hex(const agmen::wire::Bytes& b) {
    static const char* d = "0123456789abcdef";
    std::string s;
    for (auto x : b) {
        s += d[x >> 4];
        s += d[x & 15];
    }
    return s;
}

m::Odometry odometry(int i) {
    m::Odometry o;
    o.pose.position = {i + 0.5, -static_cast<double>(i), 0.25};
    o.pose.orientation = m::from_wxyz(std::array<double, 4>{0.5, 0.5, -0.5, 0.5});
    o.linear_velocity = {0.1 * i, 0.2, 0.3};
    o.angular_velocity = {0.0, 0.0, -0.25};
    return o;
}

m::Imu imu(int i) {
    m::Imu u;   // la orientación se queda en NaN en los pares; en los impares se llena
    if (i % 2 == 1) u.orientation = m::from_wxyz(std::array<float, 4>{0.5f, 0.5f, -0.5f, 0.5f});
    u.angular_velocity = {0.5f * static_cast<float>(i), -0.02f, 0.03f};
    u.linear_acceleration = {0.0f, 0.0f, 9.81f};
    return u;
}

/// 1000 puntos de x, y, z, intensity en f32 (16 kB).
m::PointCloud pointcloud(int i) {
    m::PointCloud n;
    n.timestamp = 1000 + i;
    n.frame_id = "lidar";
    n.pose.position.z = 0.25;
    n.point_stride = 16;
    n.fields = {{"x", 0, m::NumericType::FLOAT32},
                {"y", 4, m::NumericType::FLOAT32},
                {"z", 8, m::NumericType::FLOAT32},
                {"intensity", 12, m::NumericType::FLOAT32}};
    for (int k = 0; k < 1000; ++k) {
        for (const int v : {k, -k, i, 7}) {
            const auto b = std::bit_cast<std::array<std::uint8_t, 4>>(0.5f * static_cast<float>(v));
            n.data.insert(n.data.end(), b.begin(), b.end());
        }
    }
    return n;
}

/// 3 instantes de 2 articulaciones; effort y accelerations se quedan sin llenar.
m::JointTrajectory trajectory(int i) {
    const auto x = static_cast<float>(i);
    m::JointTrajectory t;
    t.timestamp = 1000 + i;
    t.joints = "brazo";
    t.time_from_start = {0, 20'000'000, 40'000'000};
    t.positions = {{3, 2}, {x, 0.5f, x, 0.25f, x, -0.5f}};
    t.velocities = {{3, 2}, {1.0f, 2.0f, 3.0f, 4.0f, 5.0f, 6.0f}};
    m::check(t);
    return t;
}

template <class M, class F>
int pub(const std::string& topic, int n, F make) {
    agmen::Publisher<M> p(topic);
    for (int i = 0; i < n; ++i) {
        (void)p.publish(make(i), 5'000'000'000LL + 1000LL * i);
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return 0;
}

template <class M>
int sub(const std::string& topic, int n) {
    agmen::Subscriber<M> s(topic);
    std::printf("LISTO\n");
    std::fflush(stdout);
    int got = 0;
    const auto limit = std::chrono::steady_clock::now() + std::chrono::seconds(20);
    while (got < n && std::chrono::steady_clock::now() < limit) {
        if (auto r = s.receive(std::chrono::milliseconds(100))) {
            agmen::wire::Bytes b;
            if constexpr (std::is_same_v<M, m::JointTrajectory>) m::check(r->message);
            r->message.encode_payload(b);
            std::printf("RX %lld %s\n", static_cast<long long>(r->envelope.t_data), hex(b).c_str());
            std::fflush(stdout);
            ++got;
        }
    }
    return got >= 1 ? 0 : 2;
}
}  // namespace

int main(int argc, char** argv) try {
    if (argc != 5) {
        std::fprintf(stderr, "uso: estandar_peer pub|sub odometry|imu|pointcloud|trajectory /topic N\n");
        return 64;
    }
    const std::string mode = argv[1], type = argv[2], topic = argv[3];
    const int n = std::atoi(argv[4]);
    const auto run = [&]<class M>(M (*make)(int)) { return mode == "pub" ? pub<M>(topic, n, make) : sub<M>(topic, n); };
    if (type == "odometry") return run(odometry);
    if (type == "imu") return run(imu);
    if (type == "pointcloud") return run(pointcloud);
    if (type == "trajectory") return run(trajectory);
    std::fprintf(stderr, "estandar_peer: tipo desconocido '%s'\n", type.c_str());
    return 64;
} catch (const std::exception& e) {
    std::fprintf(stderr, "estandar_peer: error: %s\n", e.what());
    return 1;
}
