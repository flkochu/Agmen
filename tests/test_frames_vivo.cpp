// agmen::Frames con un nodo (<agmen/frames.hpp>, RFC 0013 §3.8), por la red y con un hub de mentira en la prueba:
//   - lookup: la primera vez contesta NO_DATA y empieza a escuchar; después, lo que hay. Poses y articulaciones;
//   - on: cada mensaje cuando ya se puede transformar, en orden y en el grupo del nodo; lo que se tira se cuenta;
//   - un topic con otro tipo, dos árboles distintos y los errores del programa se dicen claro;
//   - varios hilos consultando mientras llegan datos (con ThreadSanitizer en el CI);
//   - en un lazo de control: lookup no reserva memoria, y cuánto tarda con 12 articulaciones a 1 kHz.
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

#include <agmen/frames.hpp>
#include <agmen/hubproto.hpp>
#include <agmen/joints.hpp>
#include <agmen/log.hpp>

#include "frames_buffer.hpp"

// Cuántas veces reservó memoria este hilo (tests/cuenta_memoria.cpp).
std::size_t allocations_here() noexcept;

namespace {

using namespace std::chrono_literals;
namespace m = agmen::msgs;
namespace hub = agmen::hub;
namespace wire = agmen::wire;
using agmen::FrameResult;
using agmen::Frames;
using agmen::LATEST;

std::atomic<int> g_failures{0};

#define CHECK(cond)                                                                 \
    do {                                                                            \
        if (!(cond)) {                                                              \
            std::fprintf(stderr, "  FALLA %s:%d: %s\n", __FILE__, __LINE__, #cond); \
            ++g_failures;                                                           \
        }                                                                           \
    } while (0)

/// Un mensaje con su marco y su hora.
using Foto = m::ImagenComprimida;
static_assert(agmen::frames::HasFrameId<Foto> && agmen::frames::HasTimestamp<Foto>);
Foto foto(std::int64_t timestamp, const std::string& frame_id, std::uint8_t id) {
    Foto f;
    f.timestamp = timestamp, f.frame_id = frame_id, f.format = "jpeg", f.data = {id};
    return f;
}

/// Uno sin nada de eso.
struct Simple {
    static constexpr std::string_view kName = "Simple";
    static constexpr std::string_view kSchema = "Simple{u32 id}";
    std::uint32_t id = 0;
    void encode_payload(wire::Bytes& out) const { wire::put_le(out, id); }
    static Simple decode_payload(wire::ByteView p) { return {wire::get_le<std::uint32_t>(p, 0)}; }
};
static_assert(!agmen::frames::HasFrameId<Simple> && !agmen::frames::HasTimestamp<Simple>);

void set_env(const char* name, const std::string& value) {
#ifdef _WIN32
    _putenv_s(name, value.c_str());   // vacía: la quita
#else
    if (value.empty()) {
        unsetenv(name);
    } else {
        setenv(name, value.c_str(), 1);
    }
#endif
}

/// Un hub de mentira: a cada publicador le dice a quién mandarle. En modo red, con `peers` (IP de otras computadoras) y `clocks`
/// (las líneas maq de su respuesta a query); esta es entonces 127.0.0.3.
class FakeHub {
public:
    explicit FakeHub(std::string peers = {}, std::string clocks = {})
        : peers_(std::move(peers)), clocks_(std::move(clocks)), here_(peers_.empty() ? "127.0.0.1:" : "127.0.0.3:"),
          sock_(agmen::net::UdpSocket::bind("127.0.0.1:0")), stranger_(agmen::net::UdpSocket::bind("127.0.0.1:0")) {
        set_env("AGMEN_HUB", "127.0.0.1:" + std::to_string(sock_.local_port()));
        thread_ = std::thread([this] { loop(); });
    }
    ~FakeHub() {
        stop_ = true;
        thread_.join();
    }
    bool listened(const std::string& topic) {
        std::lock_guard lock(mu_);
        return std::any_of(subs_.begin(), subs_.end(), [&](const auto& s) { return s.second.get("topic") == topic; });
    }

    /// Manda un paquete desde otra computadora, `from`.
    void send_from(agmen::net::UdpSocket& from, const std::string& topic, const wire::Bytes& packet) {
        std::lock_guard lock(mu_);
        for (const auto& [id, s] : subs_) {
            if (s.get("topic") == topic) (void)from.send_to(packet, agmen::net::Address::resolve(here_ + s.get("port")));
        }
    }
    int asked() const { return asked_; }
    void set_clocks(std::string clocks) {
        std::lock_guard lock(mu_);
        clocks_ = std::move(clocks);
    }

    /// Manda un paquete tal cual a quien escuche `topic`.
    void send(const std::string& topic, const wire::Bytes& packet) {
        std::lock_guard lock(mu_);
        for (const auto& [id, s] : subs_) {
            if (s.get("topic") == topic) (void)sock_.send_to(packet, agmen::net::Address::resolve(here_ + s.get("port")));
        }
    }

private:
    void loop() {
        std::vector<std::uint8_t> buf(65536);
        while (!stop_) {
            const auto rx = sock_.recv_from(buf, 20ms);
            if (!rx) continue;
            for (const auto& l : hub::parse(wire::ByteView(buf.data(), rx->size))) {
                std::string reply;
                if (l.op == "bye") {
                    std::lock_guard lock(mu_);
                    subs_.erase(l.get("id"));
                } else if (l.op == "sub") {
                    std::lock_guard lock(mu_);
                    subs_.insert_or_assign(l.get("id"), l);
                    reply = peers_.empty() ? hub::line("ok", {{"id", l.get("id")}}) : hub::line("ok", {{"id", l.get("id")}, {"peers", peers_}});
                } else if (l.op == "query") {
                    std::lock_guard lock(mu_);
                    ++asked_;
                    reply = hub::line("state", {{"version", "0"}}) + "\n" + clocks_;
                } else if (l.op == "pub") {
                    std::string to, tcp;
                    std::lock_guard lock(mu_);
                    for (const auto& [id, s] : subs_) {
                        if (s.get("topic") != l.get("topic")) continue;
                        to += (to.empty() ? "" : ",") + (here_ + s.get("port"));
                        if (!s.get("tcp").empty()) tcp += (tcp.empty() ? "" : ",") + (here_ + s.get("tcp"));
                    }
                    reply = hub::line("subs", {{"id", l.get("id")}, {"to", to}, {"tcp", tcp}});
                }
                if (reply.empty()) continue;
                const auto answer = [&](agmen::net::UdpSocket& from, const std::string& text) {
                    (void)from.send_to(wire::ByteView(reinterpret_cast<const std::uint8_t*>(text.data()), text.size()),
                                       agmen::net::Address::resolve(rx->from));
                };
                answer(sock_, reply);
                if (l.op == "query") answer(stranger_, "agmen-hub/1 maq name=falso ip=127.0.0.2 reloj=99000000 err=1 edad=0.1");
            }
        }
    }

    const std::string peers_;
    std::string clocks_;
    const std::string here_;
    agmen::net::UdpSocket sock_, stranger_;   // `stranger_`: otro programa de esta computadora, que no es el hub
    std::atomic<bool> stop_{false};
    std::atomic<int> asked_{0};
    std::mutex mu_;
    std::map<std::string, hub::Line> subs_;
    std::thread thread_;
};

struct Logs {
    std::mutex mu;
    std::vector<std::string> lines;
    Logs() {
        agmen::log::set_sink([this](std::string_view l) {
            std::lock_guard lock(mu);
            lines.emplace_back(l);
        });
    }
    ~Logs() { agmen::log::set_sink({}); }
    std::size_t count(const std::string& part) {
        std::lock_guard lock(mu);
        return static_cast<std::size_t>(
            std::count_if(lines.begin(), lines.end(), [&](const auto& l) { return l.find(part) != std::string::npos; }));
    }
};

/// Repite `every` hasta que se cumpla `cond`; false si se acabó el tope.
bool until(const std::function<bool()>& cond, const std::function<void()>& every = {}, std::chrono::milliseconds limit = 15'000ms) {
    const auto end = std::chrono::steady_clock::now() + limit;
    while (!cond()) {
        if (std::chrono::steady_clock::now() > end) return false;
        if (every) every();
        std::this_thread::sleep_for(2ms);
    }
    return true;
}

m::Frame frame(const std::string& name, const std::string& parent = "", m::Vector3 xyz = {}) {
    m::Frame f;
    f.name = name, f.parent = parent, f.translation = xyz;
    return f;
}
m::Frame by_topic(const std::string& name, const std::string& parent, const std::string& topic) {
    m::Frame f = frame(name, parent);
    f.kind = m::FrameKind::TOPIC, f.topic = topic;
    return f;
}
m::Frame by_joint(const std::string& name, const std::string& parent, const std::string& joint, m::Vector3 xyz = {}) {
    m::Frame f = frame(name, parent, xyz);
    f.kind = m::FrameKind::JOINT, f.joint = joint, f.axis = {0.0, 0.0, 1.0};
    return f;
}

m::FrameTree robot() {
    m::FrameTree t;
    t.robot = "r", t.version = 1;
    t.frames = {frame("odom"), by_topic("base", "odom", "/odom"), frame("laser", "base", {0.5, 0.0, 0.25}),
                by_joint("brazo", "base", "hombro", {0.0, 0.0, 1.0}), by_topic("raro", "odom", "/raro")};
    m::JointGroup g;
    g.name = "brazo", g.state = "/brazo/estado", g.names = {"codo", "hombro"};
    t.joints = {g};
    t.topics = {{"/laser", "laser"}};
    return t;
}

m::Odometry odometry(double x) {
    m::Odometry o;
    o.pose.position.x = x;
    o.pose.orientation.w = 1.0;
    return o;
}

void test_lookup() {
    Logs logs;
    FakeHub h;
    agmen::Node node("prueba");
    Frames frames(node);
    const auto ask = [&](std::string_view source, agmen::Instant at = LATEST) {
        return frames.lookup({.source = source, .target = "odom", .at = at});
    };
    CHECK(ask("base").reason == "NO_TREE");
    CHECK(until([&] { return ask("base").text.starts_with("nadie publica /frames: "); }));

    agmen::Publisher<m::FrameTree> tree("/frames");
    CHECK(until([&] { return ask("base").reason != "NO_TREE"; }, [&] { (void)tree.publish(robot()); }));
    CHECK(until([&] { return h.listened("/odom"); }));
    CHECK(!h.listened("/brazo/estado") && !h.listened("/raro"));   // solo lo de los caminos que se consultan

    agmen::Publisher<m::Odometry> odom("/odom");
    const std::int64_t t0 = agmen::clock::now_ns() - 100'000'000;
    CHECK(until([&] { return static_cast<bool>(ask("base")); }, [&] { (void)odom.publish(odometry(1.0), t0); }));
    (void)odom.publish(odometry(2.0), t0 + 10'000'000);
    CHECK(until([&] { return static_cast<bool>(ask("laser", t0 + 10'000'000)); }));
    const FrameResult r = ask("laser", t0 + 5'000'000);
    CHECK(r && std::abs(r.transform->translation.x - 2.0) < 1e-9 && std::abs(r.transform->translation.z - 0.25) < 1e-9);
    CHECK(r.age == 0.0 && !r.held && r.reason.empty());
    CHECK(std::abs(r.apply(m::Vector3{1.0, 0.0, 0.0}).x - 3.0) < 1e-9);
    CHECK(ask("base").age > 0.0);
    CHECK(ask("laser", t0 + 3'000'000'000).reason == "NOT_YET");

    // La articulación, por su lugar en la lista; y un paquete de otro N dice qué llegó y qué va ahí
    CHECK(ask("brazo").reason == "NO_DATA");
    agmen::Publisher<m::JointState<2>> joints("/brazo/estado");
    m::JointState<2> state{};
    state.position = {9.0f, 0.5f};
    CHECK(until([&] { return static_cast<bool>(ask("brazo", t0 + 10'000'000)); }, [&] { (void)joints.publish(state, t0 + 10'000'000); }));
    CHECK(std::abs(ask("brazo", t0 + 10'000'000).transform->rotation.z - std::sin(0.25)) < 1e-9);
    agmen::Publisher<m::JointState<3>> three("/brazo/estado");
    CHECK(until([&] { return logs.count("trae JointState con otra forma y ahí va JointState[2]") == 1; }, [&] { (void)three.publish({}); }));

    CHECK(ask("raro").reason == "NO_DATA");
    agmen::Publisher<Simple> odd("/raro");
    CHECK(until([&] { return ask("raro").text == "/raro, de donde sale raro, trae Simple y ahí va Odometry, Pose o Transform"; },
                [&] { (void)odd.publish({}); }));

    // Dos instantes
    const auto two = frames.lookup({.source = "base", .source_time = t0, .target = "base", .target_time = t0 + 10'000'000, .fixed = "odom"});
    CHECK(two && std::abs(two.transform->translation.x + 1.0) < 1e-9);

    // Otro publica un árbol distinto: se dice, y vale el primero
    agmen::Publisher<m::FrameTree> other("/frames");
    m::FrameTree wrong = robot();
    wrong.frames[2].translation.x = 7.0;
    CHECK(until([&] { return logs.count("hay dos publicadores de /frames con árboles distintos") == 1; }, [&] {
        (void)tree.publish(robot());
        (void)other.publish(wrong);
    }));
    CHECK(std::abs(ask("laser", t0).transform->translation.x - 1.5) < 1e-9);

    const auto topics = frames.topics();
    const auto it = std::find_if(topics.begin(), topics.end(), [](const auto& t) { return t.topic == "/odom"; });
    CHECK(topics.size() == 3 && it != topics.end() && it->used >= 2 && it->frames == std::vector<std::string>{"base"});

    // Los errores del programa
    const auto wrong_use = [](const std::function<void()>& f) {
        try {
            f();
        } catch (const std::logic_error& e) {   // invalid_argument es uno
            return std::string(e.what());
        }
        return std::string();
    };
    CHECK(wrong_use([&] { (void)frames.lookup({.source = "a", .target = "b"}); }).starts_with("lookup necesita .at"));
    CHECK(wrong_use([&] { (void)frames.lookup({.source = "a", .source_time = 1, .target = "b"}); }).starts_with("lookup con dos instantes"));
    CHECK(wrong_use([&] { frames.on<Simple>("/x", [](const auto&, const auto&) {}, {}); }).starts_with("frames.on: .target"));
    CHECK(wrong_use([&] { frames.on<Simple>("/x", [](const auto&, const auto&) {}, {.target = "odom", .queue = 0}); }).starts_with("frames.on: .queue"));
    frames.close();
    frames.close();
    CHECK(wrong_use([&] { (void)ask("base"); }) == "estos Frames ya se cerraron");
    CHECK(until([&] { return !h.listened("/odom") && !h.listened("/frames"); }));
    CHECK(logs.count("Lo sigo intentando") == 0);
}

void test_on() {
    Logs logs;
    FakeHub h;
    agmen::Node node("prueba");
    Frames frames(node);
    const agmen::Group side = node.group("lado");
    std::vector<std::uint32_t> got, simple;
    std::vector<double> where;
    std::set<std::thread::id> main_thread, side_thread;   // en qué hilos corrió cada grupo
    frames.on<Foto>("/laser", [&](const agmen::Sample<Foto>& s, const FrameResult& r) {
        got.push_back(s.message.data.at(0));
        where.push_back(r.apply(m::Vector3{}).x);
        CHECK(frames.subscriptions().at(0).delivered == got.size());   // las cuentas, desde la función
        const std::int64_t t = s.message.timestamp != 0 ? s.message.timestamp : s.envelope.t_data;
        CHECK(static_cast<bool>(frames.lookup({.source = "laser", .target = "odom", .at = t})));
        main_thread.insert(std::this_thread::get_id());
    }, {.target = "odom", .max_wait = std::chrono::nanoseconds::max()});   // siempre
    frames.on<Simple>("/simple", [&](const agmen::Sample<Simple>& s, const FrameResult&) {
        simple.push_back(s.message.id);
        side_thread.insert(std::this_thread::get_id());
    }, {.target = "odom", .max_wait = 50ms, .queue = 2, .group = side});
    frames.on<Foto>("/laser", [&](const auto&, const auto&) { side_thread.insert(std::this_thread::get_id()); },
                    {.target = "odom", .max_wait = 5s, .group = side});

    agmen::Publisher<m::FrameTree> tree("/frames");
    agmen::Publisher<m::Odometry> odom("/odom");
    agmen::Publisher<Foto> laser("/laser");
    agmen::Publisher<Simple> plain("/simple");
    m::FrameTree doc = robot();
    doc.topics.push_back({"/simple", "base"});
    const std::int64_t t0 = agmen::clock::now_ns();
    const auto delivered = [&](std::size_t i) { return frames.subscriptions().at(i).delivered; };

    std::thread script([&] {
        CHECK(until([&] { return h.listened("/odom"); }, [&] { (void)tree.publish(doc); }));   // desde que hay árbol
        CHECK(until([&] { return laser.subscribers() == 2 && plain.subscribers() == 1 && odom.subscribers() == 1; }, [&] {
            laser.heartbeat();
            plain.heartbeat();
            odom.heartbeat();
            std::this_thread::sleep_for(50ms);
        }));
        // Llegan antes que su pose: esperan. El 3 dice otro marco que robot.toml, y gana.
        (void)laser.publish(foto(t0 + 1'000'000, "", 1), t0 + 1'000'000);
        (void)laser.publish(foto(t0 + 2'000'000, "laser", 2), t0 + 50'000'000);
        (void)laser.publish(foto(t0 + 3'000'000, "base", 3), t0 + 3'000'000);
        CHECK(until([&] { return frames.subscriptions().at(0).waiting == 3; }));
        (void)odom.publish(odometry(1.0), t0);
        (void)odom.publish(odometry(2.0), t0 + 2'000'000);
        CHECK(until([&] { return delivered(0) == 2; }));
        CHECK(frames.subscriptions().at(0).waiting == 1);
        (void)odom.publish(odometry(3.0), t0 + 4'000'000);
        CHECK(until([&] { return delivered(0) == 3 && delivered(2) == 3; }));
        (void)laser.publish(foto(0, "", 4), t0 + 3'000'000);   // sin timestamp vale su t_data
        CHECK(until([&] { return delivered(0) == 4 && delivered(2) == 4; }));

        // Sin pose a tiempo: se tira y se dice
        (void)plain.publish({1}, t0 + 1'000'000'000);
        CHECK(until([&] { return frames.subscriptions().at(1).dropped["NOT_YET"] == 1; }));
        (void)plain.publish({2}, t0 + 4'000'000);
        CHECK(until([&] { return delivered(1) == 1; }));
        for (std::uint32_t i = 3; i < 9; ++i) (void)plain.publish({i}, t0 + 9'000'000'000);
        CHECK(until([&] { return frames.subscriptions().at(1).waiting == 0 && frames.subscriptions().at(1).received > 3; }));
        node.stop();
    });
    node.spin_for(60s);
    script.join();
    CHECK((got == std::vector<std::uint32_t>{1, 2, 3, 4}));
    CHECK(where.size() == 4 && std::abs(where[3] - 3.0) < 1e-6 && std::abs(where[0] - 2.0) < 1e-6 && std::abs(where[1] - 2.5) < 1e-6 && std::abs(where[2] - 2.5) < 1e-6);
    CHECK(simple == std::vector<std::uint32_t>{2});
    CHECK(main_thread == std::set{std::this_thread::get_id()} && side_thread.size() == 1 && !main_thread.contains(*side_thread.begin()));
    const auto stats = frames.subscriptions();
    CHECK(stats.at(0).type == "ImagenComprimida" && stats.at(0).target == "odom" && stats.at(0).group.empty() && stats.at(1).group == "lado");
    CHECK(stats.at(0).warnings.at("FRAME_ID") == 1 && stats.at(0).warnings.at("TIMESTAMP") == 1 && stats.at(0).dropped.empty());
    CHECK(logs.count("[prueba] ⚠ /laser: el mensaje dice frame_id = 'base' y robot.toml dice frame = 'laser'.") == 1);
    CHECK(logs.count("[prueba] ⚠ /laser: su timestamp y su t_data difieren 48.0 ms.") == 1);
    CHECK(logs.count("[prueba] ⚠ @frames.on('/simple', target='odom') tiró un mensaje. NOT_YET: odom → base: ") == 1);
    CHECK(logs.count(". Esperé 0.05 s (max_wait). Los que sigan se cuentan sin repetirlo (frames.subscriptions())") == 1);
}

/// Quien recibe los avisos (log::set_sink) puede pedir las cuentas, consultar y cerrar: ningún aviso sale con un candado tomado.
void test_who_reads_the_notices() {
    FakeHub h;
    agmen::Node node("prueba");
    Frames frames(node);
    std::atomic<int> dropped{0}, other{0}, closed{0};
    agmen::log::set_sink([&](std::string_view line) {
        const auto s = frames.subscriptions();
        (void)frames.topics();
        if (closed == 0) (void)frames.lookup({.source = "laser", .target = "odom", .at = LATEST});
        if (line.find("tiró un mensaje. UNKNOWN_FRAME") != std::string_view::npos) dropped += static_cast<int>(s.at(0).dropped.at("UNKNOWN_FRAME"));
        if (line.find("dice frame_id = 'base'") != std::string_view::npos) ++other;
        if (line.find("no uso un /frames") != std::string_view::npos) {   // este llega en el hilo de Frames
            closed = 1;
            frames.close();
            ++closed;
        }
    });
    frames.on<Foto>("/laser", [](const auto&, const auto&) {}, {.target = "nadie"});
    agmen::Publisher<m::FrameTree> tree("/frames");
    agmen::Publisher<Foto> laser("/laser");
    agmen::Publisher<Simple> bad("/frames");
    std::thread script([&] {
        CHECK(until([&] { return dropped > 0; }, [&] {
            (void)tree.publish(robot());
            (void)laser.publish(foto(1, "base", 1), 1);
        }));
        CHECK(until([&] { return closed == 2; }, [&] { (void)bad.publish({}); }));
        node.stop();
    });
    node.spin_for(60s);
    script.join();
    CHECK(dropped == 1 && other == 1);
    frames.close();
    agmen::log::set_sink({});
}

/// Quien recibe el aviso de que se empieza a escuchar /tf también puede pedir las cuentas. Aquí el primero que pregunta por un
/// marco que no está es frames.on: su topic no dice su marco en /frames, así que no se sabe antes del mensaje.
void test_who_reads_the_notice_of_tf() {
    FakeHub h;
    agmen::Node node("prueba");
    Frames frames(node);
    std::atomic<int> opened{0};
    agmen::log::set_sink([&](std::string_view line) {
        const auto s = frames.subscriptions();
        (void)frames.topics();
        (void)frames.lookup({.source = "nadie", .target = "odom", .at = LATEST});
        if (line.find("Desde ahora escucho también /tf") != std::string_view::npos) opened += static_cast<int>(s.size());
    });
    frames.on<Foto>("/otra", [](const auto&, const auto&) {}, {.target = "nadie"});
    agmen::Publisher<m::FrameTree> tree("/frames");
    agmen::Publisher<Foto> other("/otra");
    std::thread script([&] {
        CHECK(until([&] { return opened > 0; }, [&] {
            (void)tree.publish(robot());
            (void)other.publish(foto(1, "base", 1), 1);
        }));
        node.stop();
    });
    node.spin_for(60s);
    script.join();
    CHECK(opened == 1);
    frames.close();
    agmen::log::set_sink({});
}

/// En cuanto se puede entregar algo se despierta al grupo, aunque se le acabe de despertar por otro mensaje.
void test_wakes_soon() {
    FakeHub h;
    agmen::Node node("prueba");
    Frames frames(node);
    std::atomic<int> got{0};
    frames.on<m::Pose>("/laser", [&](const auto&, const auto&) { ++got; }, {.target = "odom", .max_wait = 30s});
    agmen::Publisher<m::FrameTree> tree("/frames");
    agmen::Publisher<m::Odometry> odom("/odom");
    agmen::Publisher<m::Pose> laser("/laser");
    std::thread script([&] {
        CHECK(until([&] { return h.listened("/odom"); }, [&] { (void)tree.publish(robot()); }));
        CHECK(until([&] { return laser.subscribers() == 1 && odom.subscribers() == 1; }, [&] {
            laser.heartbeat();
            odom.heartbeat();
            std::this_thread::sleep_for(50ms);
        }));
        const std::int64_t t0 = agmen::clock::now_ns();
        (void)odom.publish(odometry(0.0), t0);
        auto best = std::chrono::steady_clock::duration::max();
        for (int i = 1; i <= 20; ++i) {
            (void)laser.publish(odometry(0.0).pose, t0 + i * 1'000'000);
            CHECK(until([&] { return frames.subscriptions().at(0).waiting == 1; }));
            const auto start = std::chrono::steady_clock::now();
            (void)odom.publish(odometry(i), t0 + i * 1'000'000);
            CHECK(until([&] { return got == i; }));
            if (i > 1) best = std::min(best, std::chrono::steady_clock::now() - start);
        }
        CHECK(best < 25ms);   // el mejor de 19: si solo se repitiera el aviso, ninguno bajaría de unos 45
        node.stop();
    });
    node.spin_for(60s);
    script.join();
}

/// Un paquete de `topic` armado a mano: de otro reloj, o con varias filas.
template <class M>
wire::Bytes packet(const std::string& topic, std::vector<M> rows, std::int64_t t, wire::Clock clock, std::uint64_t source = 42) {
    wire::Bytes payload;
    for (const auto& m : rows) m.encode_payload(payload);
    wire::Envelope env;
    env.schema_id = wire::schema_id_v<M>, env.topic_id = wire::topic_id(topic), env.source_id = source, env.encoding = wire::encoding_v<M>, env.t_data = env.t_pub = t;
    env.payload_len = static_cast<std::uint32_t>(payload.size()), env.clock = clock;
    wire::Bytes out;
    env.write_to(out);
    out.insert(out.end(), payload.begin(), payload.end());
    return out;
}

/// Lo que se tira y lo que se dice.
void test_what_is_dropped() {
    Logs logs;
    FakeHub h;
    agmen::Node node("prueba");
    Frames frames(node);
    agmen::Publisher<m::FrameTree> tree("/frames");
    agmen::Publisher<Simple> bad("/frames");
    const auto ask = [&](std::string_view source) { return frames.lookup({.source = source, .target = "odom", .at = LATEST}); };
    CHECK(until([&] { return ask("mesa").reason == "UNKNOWN_FRAME"; }, [&] { (void)tree.publish(robot()); }));
    CHECK(!h.listened("/odom"));
    // Con el árbol ya leído, frames.on escucha su camino desde antes del primer mensaje
    frames.on<m::Pose>("/laser", [](const auto&, const auto&) {}, {.target = "odom", .max_wait = 60s});
    CHECK(until([&] { return h.listened("/odom"); }));
    CHECK(until([&] { return ask("base").text.starts_with("nadie publica /odom, de donde sale base"); }));
    {
        agmen::Publisher<m::Odometry> odom("/odom");
        CHECK(until([&] { return ask("base").text.starts_with("hay quien publique /odom, de donde sale base, pero no ha llegado nada"); },
                    [&] { odom.announce(); }));
    }
    CHECK(until([&] { return logs.count("no uso un /frames que llegó: no es el FrameTree de esta versión de Agmen") == 1; },
                [&] { (void)bad.publish({}); }));

    // De un paquete con varias filas vale la última
    const std::int64_t t0 = agmen::clock::now_ns() - 1'000'000'000;
    h.send("/odom", packet<m::Odometry>("/odom", {odometry(1.0), odometry(2.0), odometry(3.0)}, t0, wire::Clock::Real));
    CHECK(until([&] { return static_cast<bool>(ask("base")); }));
    CHECK(ask("base").transform->translation.x == 3.0);
    // Uno mal hecho se cuenta, se dice una vez y se sigue escuchando
    wire::Bytes broken = packet<m::Odometry>("/odom", {odometry(4.0)}, t0 + 1, wire::Clock::Real);
    broken.pop_back();
    broken[56] = static_cast<std::uint8_t>(broken[56] - 1);   // payload_len
    CHECK(until([&] { return frames.topics().at(0).discarded["BAD_SAMPLE"] >= 2; }, [&] { h.send("/odom", broken); }));
    CHECK(logs.count("⚠ /odom trae un mensaje que no se puede leer (") == 1);

    std::thread script([&] {
        const auto send = [&](std::int64_t t, wire::Clock clock) {
            CHECK(until([&] { return h.listened("/laser"); }));
            h.send("/laser", packet<m::Pose>("/laser", {odometry(0.0).pose}, t, clock));
        };
        const auto stats = [&] { return frames.subscriptions().at(0); };
        send(t0 - 1'000'000, wire::Clock::Real);   // de antes que todo
        CHECK(until([&] { return stats().dropped["TOO_OLD"] == 1; }));
        CHECK(logs.count(". Al arrancar es normal perder los primeros. Los que sigan") == 1);
        send(t0, wire::Clock::Sim);
        CHECK(until([&] { return stats().dropped["OTHER_CLOCK"] == 1; }));
        CHECK(logs.count("OTHER_CLOCK: /laser llega con reloj de simulación y este nodo usa el real") == 1);
        send(t0 + 10'000'000, wire::Clock::Real);   // espera, y al cerrar se cuenta con su motivo
        CHECK(until([&] { return stats().waiting == 1; }));
        frames.close();
        CHECK(stats().waiting == 0 && stats().dropped["NOT_YET"] == 1 && stats().received == 3 && stats().delivered == 0);
        send(t0, wire::Clock::Real);   // ya cerrado: ni se cuenta
        std::this_thread::sleep_for(50ms);
        CHECK(stats().received == 3);
        node.stop();
    });
    node.spin_for(60s);
    script.join();
}

/// Quien publica /frames: vale el primero mientras siga vivo, y un árbol que cambia deja de escuchar lo que ya no hace falta.
void test_who_publishes_the_tree() {
    Logs logs;
    FakeHub h;
    agmen::Node node("prueba");
    Frames frames(node);
    auto first = std::make_unique<agmen::Publisher<m::FrameTree>>("/frames");
    agmen::Publisher<m::FrameTree> second("/frames");
    m::FrameTree other;
    other.frames = {frame("odom"), frame("laser", "odom", {9.0, 0.0, 0.0})};
    const auto fixed = [&] { return static_cast<bool>(frames.lookup({.source = "laser", .target = "odom", .at = LATEST})); };
    CHECK(until([&] { return !fixed() && h.listened("/odom"); }, [&] { (void)first->publish(robot()); }));
    // 4 s: más de lo que tarda en darse por ido el que calla
    CHECK(!until(fixed, [&] {
        (void)first->publish(robot());
        (void)second.publish(other);
        std::this_thread::sleep_for(50ms);
    }, 4s));
    CHECK(logs.count("hay dos publicadores de /frames con árboles distintos") == 1);
    // Uno de una versión que todavía no existe no se usa, y se queda el de antes
    m::FrameTree newer = other;
    newer.frames[1].kind = static_cast<m::FrameKind>(9);
    CHECK(until([&] { return logs.count("no uso un /frames que llegó: no se puede leer: 'kind' llegó con 9") == 1; },
                [&] { (void)first->publish(newer); }));
    CHECK(frames.lookup({.source = "laser", .target = "base", .at = LATEST}).transform.has_value());
    first.reset();
    CHECK(until(fixed, [&] { (void)second.publish(other); }));
    CHECK(until([&] { return !h.listened("/odom"); }));   // ya nada sale de ahí
}

/// Un /frames que cambia sin parar se revisa 2 veces por segundo, como mucho.
void test_a_tree_that_never_stops_changing() {
    FakeHub h;
    agmen::Node node("prueba");
    Frames frames(node);
    agmen::Publisher<m::FrameTree> tree("/frames");
    std::set<double> seen;
    double x = 0.0;
    const auto next = [&] {
        m::FrameTree t;
        t.frames = {frame("odom"), frame("laser", "odom", {x += 1.0, 0.0, 0.0})};
        (void)tree.publish(t);
        const FrameResult r = frames.lookup({.source = "laser", .target = "odom", .at = LATEST});
        if (r) seen.insert(r.transform->translation.x);
    };
    CHECK(until([&] { return seen.size() == 1; }, next));
    const auto start = std::chrono::steady_clock::now();
    CHECK(until([&] { return seen.size() == 4; }, next));
    CHECK(std::chrono::steady_clock::now() - start > 900ms);   // tres más, cada uno 500 ms después del otro
}

/// Varios publicadores de /frames mandan a la vez, y el que se usa, uno nuevo en medio de los demás. Da qué árbol valía al
/// revisar el primero de los otros: 1 el de antes, 2 el nuevo.
double tree_when_others_are_checked(std::uint64_t before, std::uint64_t after) {
    FakeHub h;
    agmen::Node node("prueba");
    Frames frames(node);
    const auto send = [&](std::uint64_t who, double x) {
        m::FrameTree t;
        t.frames = {frame("odom"), frame("laser", "odom", {x, 0.0, 0.0})};
        h.send("/frames", packet<m::FrameTree>("/frames", {t}, 1, wire::Clock::Real, who));
    };
    const auto x = [&] {
        const FrameResult r = frames.lookup({.source = "laser", .target = "odom", .at = LATEST});
        return r ? r.transform->translation.x : 0.0;
    };
    CHECK(until([&] { return h.listened("/frames"); }));
    CHECK(until([&] { return x() == 1.0; }, [&] { send(1, 1.0); }));

    std::atomic<bool> held{false}, sent{false};
    std::atomic<double> at_the_notice{0.0};
    agmen::log::set_sink([&](std::string_view line) {   // en el hilo que recibe: lo detiene mientras llega todo
        if (line.find("no uso un /frames") != std::string_view::npos) {
            held = true;
            CHECK(until([&] { return sent.load(); }));
        }
        if (line.find("hay dos publicadores de /frames") != std::string_view::npos) at_the_notice = x();
    });
    h.send("/frames", packet<Simple>("/frames", {{}}, 1, wire::Clock::Real, 99));
    CHECK(until([&] { return held.load(); }));
    std::this_thread::sleep_for(600ms);   // al que se usa ya le toca otra revisión
    for (std::uint64_t i = 0; i < before; ++i) send(100 + i, 3.0);
    send(1, 2.0);   // una sola vez
    for (std::uint64_t i = 0; i < after; ++i) send(200 + i, 3.0);
    sent = true;
    CHECK(until([&] { return at_the_notice != 0.0; }));
    CHECK(until([&] { return x() == 2.0; }));   // y lo suyo no se pierde
    frames.close();
    agmen::log::set_sink({});
    return at_the_notice;
}

void test_the_one_in_use_goes_first() {
    bool first = false;   // si la máquina se detiene a media lectura, los otros pueden adelantarse: hasta 3 intentos
    for (int i = 0; i < 3 && !first; ++i) first = tree_when_others_are_checked(10, 0) == 2.0;
    CHECK(first);
    (void)tree_when_others_are_checked(2, 40);   // de más de 16 se tira lo que esperaba, pero no lo del que se usa
}

/// Destruir Frames desde su propio hilo no se puede: el programa lo dice y termina. En otro proceso (CMakeLists.txt).
int destroy_from_its_own_thread() {
    std::signal(SIGABRT, [](int) { std::_Exit(0); });
    FakeHub h;
    agmen::Node node("prueba");
    auto frames = std::make_unique<Frames>(node);
    agmen::log::set_sink([&](std::string_view line) {
        if (line.find("no uso un /frames") != std::string_view::npos) frames.reset();
    });
    agmen::Publisher<Simple> bad("/frames");
    CHECK(until([] { return false; }, [&] { (void)bad.publish({}); }));
    return 1;
}

/// Ya cerrado, se puede destruir en cualquier hilo: también en uno nuevo que recibe el número del suyo, que ya terminó (en
/// Linux es lo común). Si lo confunde con el suyo, termina el programa.
void test_destroyed_later_in_another_thread() {
    FakeHub h;
    agmen::Node node("prueba");
    for (int i = 0; i < 20; ++i) {
        auto frames = std::make_unique<Frames>(node);
        frames->close();
        std::thread([&] { frames.reset(); }).join();
        CHECK(frames == nullptr);
    }
}

/// Mil marcos sobre un mismo topic comparten su historial, que crece sin copiarse.
void test_one_history_per_topic() {
    namespace fr = agmen::frames;
    fr::Buffer b;
    m::FrameTree t;
    t.frames = {frame("odom")};
    for (int i = 0; i < 1000; ++i) t.frames.push_back(by_topic("f" + std::to_string(i), "odom", "/odom"));
    b.set_tree(t);
    (void)b.lookup("f0", "odom", LATEST, 0, 0);
    const std::size_t before = allocations_here();
    for (std::int64_t i = 0; i < 10'000; ++i) {
        CHECK(b.add("/odom", i * 1'000'000, 0, 1, {static_cast<double>(i), 0.0, 0.0}, {0.0, 0.0, 0.0, 1.0}, i, i));
    }
    CHECK(allocations_here() - before < 200);   // 40 bloques de 256
    for (const std::int64_t i : {0, 255, 256, 5'000, 9'999}) {
        CHECK(b.lookup("f999", "odom", i * 1'000'000, 0, 0).transform->translation.x == static_cast<double>(i));
    }
}

/// Un brazo de 12 articulaciones sobre una base que se mueve: 13 marcos en un camino.
m::FrameTree arm() {
    m::FrameTree t;
    t.frames = {frame("odom"), by_topic("base", "odom", "/odom")};
    m::JointGroup g;
    g.name = "brazo", g.state = "/estado";
    for (int i = 1; i <= 12; ++i) {
        const std::string n = "j" + std::to_string(i);
        g.names.push_back(n);
        t.frames.push_back(by_joint(n, i == 1 ? "base" : "j" + std::to_string(i - 1), n, {0.1, 0.0, 0.0}));
    }
    t.joints = {g};
    return t;
}

/// RFC 0013 §3.9: la odometría sale de otra computadora (127.0.0.2) con otra hora, y esta es 127.0.0.3 (AGMEN_NET_IP).
void test_the_clock_of_another_computer() {
    set_env("AGMEN_NET_IP", "127.0.0.3");
    {
        const auto start = std::chrono::steady_clock::now();
        Logs logs;
        FakeHub h("127.0.0.2", "agmen-hub/1 maq name=%ZZ ip=127.0.0.9 reloj=1 err=1\n"
                               "agmen-hub/1 maq name=robot ip=127.0.0.2 reloj=30000000 err=600000 edad=0.4");
        agmen::Node node("lazo");
        Frames frames(node);
        agmen::Publisher<m::FrameTree> tree("/frames");
        auto robot_side = agmen::net::UdpSocket::bind("127.0.0.2:0");
        FrameResult r;
        const auto ask = [&](const char* target) { return frames.lookup({.source = "laser", .target = target, .at = LATEST}); };
        const auto move = [&] {
            (void)tree.publish(robot());
            const std::int64_t t = agmen::clock::now_ns();
            h.send_from(robot_side, "/odom",
                        wire::encode(odometry(1.0), {.topic_id = wire::topic_id("/odom"), .source_id = 7, .t_data = t, .t_pub = t}));
        };
        CHECK(until([&] { return !(r = ask("odom")).clock_warning.empty(); }, move));
        CHECK(r && r.clock_warning.find("/odom viene de robot, y su reloj va 30.0 ms adelantado") == 0);
        CHECK(ask("base") && ask("base").clock_warning.empty());   // ese camino no usa nada del robot
        const FrameResult copy = r;
        r = {};
        CHECK(copy.clock_warning.find("/odom viene de robot") == 0);   // el texto vive lo que vive la copia
        CHECK(until([&] { return logs.count("⚠ /odom viene de robot") > 0; }, move));
        for (int i = 0; i < 100; ++i) {
            move();
            const std::size_t before = allocations_here();
            const FrameResult again = ask("odom");
            if (again) CHECK(allocations_here() == before && !again.clock_warning.empty());
        }
        CHECK(logs.count("⚠ /odom viene de robot") == 1);
        std::this_thread::sleep_for(300ms);
        CHECK(logs.count("falso") == 0 && ask("odom").clock_warning.find("falso") == std::string_view::npos);
        const auto lived = std::chrono::steady_clock::now() - start;
        CHECK(h.asked() > 0 && h.asked() <= 1 + lived / 4s);   // cada 4 s, no en cada vuelta
    }
    set_env("AGMEN_NET_IP", "");
}

/// Lo que dice el hub y no alcanza para afirmar nada.
void test_a_clock_that_is_not_known() {
    std::string many;
    for (int i = 0; i < 256; ++i) {
        many += "agmen-hub/1 maq name=m ip=10.0.0." + std::to_string(i) + " reloj=1 err=1 edad=0.1\n";
    }
    const std::string robot_is = "agmen-hub/1 maq name=robot ip=127.0.0.2 ";
    set_env("AGMEN_NET_IP", "127.0.0.3");
    for (const std::string& clocks : {robot_is + "sin=vieja edad=10.5",   // sin otra de antes
                                      robot_is + "reloj=30000000 err=-600000 edad=0.4", robot_is + "sin=anterior",
                                      many + robot_is + "reloj=30000000 err=600000 edad=0.4"}) {   // ya son 256
        Logs logs;
        FakeHub h("127.0.0.2", clocks);
        agmen::Node node("lazo");
        Frames frames(node);
        agmen::Publisher<m::FrameTree> tree("/frames");
        auto robot_side = agmen::net::UdpSocket::bind("127.0.0.2:0");
        FrameResult r;
        const auto move = [&] {
            (void)tree.publish(robot());
            const std::int64_t t = agmen::clock::now_ns();
            h.send_from(robot_side, "/odom",
                        wire::encode(odometry(1.0), {.topic_id = wire::topic_id("/odom"), .source_id = 7, .t_data = t, .t_pub = t}));
            r = frames.lookup({.source = "laser", .target = "odom", .at = LATEST});
        };
        CHECK(until([&] { return r && h.asked() > 0; }, move));
        for (int i = 0; i < 60; ++i, std::this_thread::sleep_for(5ms)) move();
        CHECK(r && r.clock_warning.empty());
        CHECK(logs.count("adelantado") == 0);
    }
    set_env("AGMEN_NET_IP", "");
}

/// La medición llega con cualquier edad: vale mientras el hub siga teniendo una. Y de quién es la culpa, dentro de frames.on.
void test_when_a_clock_is_known() {
    set_env("AGMEN_NET_IP", "127.0.0.3");
    const std::string robot_is = "agmen-hub/1 maq name=robot ip=127.0.0.2 ";
    for (const std::int64_t node_adds : {std::int64_t{0}, std::int64_t{50'000'000}}) {
        Logs logs;
        FakeHub h("127.0.0.2", robot_is + (node_adds == 0 ? "reloj=-30000000 err=600000 edad=9.9" : "reloj=0 err=600000 edad=9.9"));
        agmen::Node node("lazo");
        Frames frames(node);
        agmen::Publisher<m::FrameTree> tree("/frames");
        agmen::Publisher<Foto> laser("/laser");
        auto robot_side = agmen::net::UdpSocket::bind("127.0.0.2:0");
        std::mutex mu;
        std::vector<std::string> seen;   // el aviso de cada mensaje
        frames.on<Foto>("/laser", [&](const auto&, const FrameResult& r) {
            std::lock_guard lock(mu);
            seen.emplace_back(r.clock_warning);
        }, {.target = "odom"});
        const auto last = [&] {
            std::lock_guard lock(mu);
            return seen.empty() ? std::string() : seen.back();
        };
        const auto move = [&] {
            (void)tree.publish(robot());
            const std::int64_t t = agmen::clock::now_ns(), said = t + node_adds;
            h.send_from(robot_side, "/odom",
                        wire::encode(odometry(1.0), {.topic_id = wire::topic_id("/odom"), .source_id = 7, .t_data = said, .t_pub = t}));
            (void)laser.publish(Foto{}, t);
            (void)node.spin_for(5ms);
        };
        if (node_adds == 0) {
            CHECK(until([&] { return last().find("30.0 ms atrasado") != std::string::npos; }, move));
            const auto from = [&] {
                std::lock_guard lock(mu);
                return seen.size();
            }();
            h.set_clocks("agmen-hub/1 maq name=go2 ip=127.0.0.2 sin=vieja edad=12.9");
            CHECK(until([&] { return h.asked() == 2; }, move));
            for (int i = 0; i < 50; ++i) move();
            CHECK(last().find("/odom viene de go2, y su reloj va 30.0 ms atrasado") == 0);
            {
                std::lock_guard lock(mu);
                CHECK(seen.size() > from + 100);
                CHECK(std::none_of(seen.begin() + static_cast<std::ptrdiff_t>(from), seen.end(), [](const auto& x) { return x.empty(); }));
            }
            h.set_clocks(robot_is + "sin=vieja edad=13.1");
            CHECK(until([&] { return last().empty(); }, move));
            CHECK(h.asked() == 3 && logs.count("⚠ /odom viene de robot") == 1);
        } else {
            const auto the_node = [&] { return last().find("su reloj sí coincide con el de aquí") != std::string::npos; };
            CHECK(until([&] { return h.asked() == 2; }, move));
            for (int i = 0; i < 200; ++i) move();   // se midió antes de que empezara a llegar así: no prueba nada
            CHECK(!the_node());
            h.set_clocks(robot_is + "reloj=0 err=600000 edad=1.0");
            CHECK(until(the_node, move));
            CHECK(h.asked() == 3);
            std::lock_guard lock(mu);
            CHECK(std::count_if(seen.begin(), seen.end(), [](const auto& x) { return x.find("Viene de robot: su reloj va") != x.npos; }) > 50);
            CHECK(logs.count("⚠ /odom llega ") == 1);   // el otro toca a los 30 s. (Cuánto dice: 50 ms, menos lo que tardó en llegar)
        }
    }
    set_env("AGMEN_NET_IP", "");
}

/// Sin modo red: una muestra que llega antes de su hora. Y si todo es de aquí, al hub no se le pregunta nada.
void test_a_time_in_the_future() {
    for (const std::int64_t ahead : {std::int64_t{0}, std::int64_t{2'000'000'000}}) {
        Logs logs;
        FakeHub h;
        agmen::Node node("lazo");
        Frames frames(node);
        agmen::Publisher<m::FrameTree> tree("/frames");
        agmen::Publisher<m::Odometry> odom("/odom");
        FrameResult r;
        CHECK(until([&] { return static_cast<bool>(r = frames.lookup({.source = "laser", .target = "odom", .at = LATEST})); }, [&] {
            (void)tree.publish(robot());
            (void)odom.publish(odometry(1.0), agmen::clock::now_ns() + ahead);
        }));
        std::this_thread::sleep_for(200ms);
        CHECK((r.clock_warning.find("Lo publica un nodo de esta computadora") != std::string_view::npos) == (ahead != 0));
        CHECK(logs.count("⚠ /odom llega") == (ahead != 0 ? 1U : 0U));
        CHECK(h.asked() == 0);
    }
}

m::FrameTransform in_tf(const std::string& child, const std::string& parent, m::Vector3 xyz, std::int64_t t) {
    m::FrameTransform x;
    x.child_frame_id = child, x.parent_frame_id = parent, x.timestamp = t, x.translation = xyz, x.rotation.w = 1.0;
    return x;
}

/// Un mensaje deja tres avisos en cola, y quien recibe el primero cierra: los otros dos ya no salen.
void test_no_notices_after_close() {
    FakeHub h;
    agmen::Node node("prueba");
    Frames frames(node);
    agmen::Publisher<m::FrameTree> tree("/frames");
    agmen::Publisher<m::FrameTransforms> tf("/tf");
    std::atomic<int> said{0};
    std::atomic<bool> closed{false};
    agmen::log::set_sink([&](std::string_view line) {
        if (line.find("no sirve") == std::string_view::npos) return;
        ++said;
        frames.close();
        closed = true;
    });
    m::FrameTransforms msg;
    for (const char* name : {"a", "b", "c"}) {
        msg.transforms.push_back(in_tf(name, "odom", {}, agmen::clock::now_ns()));
        msg.transforms.back().rotation = {0.0, 0.0, 0.0, 0.0};
    }
    CHECK(until([&] { return closed.load(); }, [&] {
        if (!closed) {
            (void)tree.publish(robot());
            try {
                (void)frames.lookup({.source = "a", .target = "odom", .at = LATEST});
            } catch (const std::logic_error&) {   // se acaba de cerrar
            }
            (void)tf.publish(msg, agmen::clock::now_ns());
        }
    }));
    frames.close();
    std::this_thread::sleep_for(300ms);
    CHECK(said == 1);
    agmen::log::set_sink({});
}

/// Lo típico: una cámara en el robot, que avanza, y un detector a 10 Hz que tarda 60 ms en encontrar una etiqueta que no se mueve.
/// A la mitad se reinicia. La etiqueta siempre sale donde está.
void test_a_tag_detector() {
    Logs logs;
    FakeHub h;
    agmen::Node node("lazo");
    Frames frames(node);
    agmen::Publisher<m::FrameTree> tree("/frames");
    agmen::Publisher<m::Odometry> odom("/odom");
    agmen::Publisher<Foto> laser("/laser");
    const auto ask = [&](std::string_view source) { return frames.lookup({.source = source, .target = "odom", .at = LATEST}); };
    CHECK(until([&] { return ask("laser").reason != "NO_TREE"; }, [&] { (void)tree.publish(robot()); }));
    std::this_thread::sleep_for(300ms);
    CHECK(!h.listened("/tf") && frames.topics().size() == 1);   // quien no lo pide, no lo escucha
    const FrameResult lost = ask("tag");
    CHECK(lost.reason == "NO_DATA" && lost.text.find("Acabo de empezar a escuchar /tf") != std::string::npos);
    CHECK(until([&] { return h.listened("/tf"); }));
    CHECK(until([&] { return ask("lasr").reason == "UNKNOWN_FRAME"; }));
    CHECK(ask("lasr").text.find("ni llega por /tf. ¿Quisiste decir 'laser'?") != std::string::npos);

    std::vector<std::pair<std::int64_t, double>> seen;   // lo que entrega frames.on: el láser, desde la etiqueta
    frames.on<Foto>("/laser", [&](const auto& s, const FrameResult& r) { seen.emplace_back(s.envelope.t_data, r.transform->translation.x); },
                    {.target = "tag"});
    auto tf = std::make_unique<agmen::Publisher<m::FrameTransforms>>("/tf");
    const std::int64_t t0 = agmen::clock::now_ns();
    const auto where = [&](std::int64_t t) { return 0.8 * static_cast<double>(t - t0) / 1e9; };
    std::vector<int> answered;
    double worst = 0.0;
    int sent = 0;
    for (int k = 0; k < 300; ++k) {   // 6 s, a 50 Hz
        const std::int64_t now = t0 + std::int64_t{k} * 20'000'000;
        while (agmen::clock::now_ns() < now) (void)node.spin_for(1ms);
        (void)odom.publish(odometry(where(now)), now);
        if (k == 150) tf.reset();     // de 3.0 a 3.4 s está apagado
        if (k == 170) {
            tf = std::make_unique<agmen::Publisher<m::FrameTransforms>>("/tf");
            CHECK(until([&] { return tf->subscribers() > 0; }));
        }
        if (tf && k % 5 == 3) {
            const std::int64_t t = now - 60'000'000;
            m::FrameTransforms msg;
            msg.transforms = {in_tf("tag", "laser", {3.0 - where(t) - 0.5, 1.0, 0.0}, t)};
            (void)tf->publish(msg, now);
            (void)laser.publish(Foto{}, t);
            ++sent;
        }
        if (const FrameResult r = ask("tag")) {
            answered.push_back(k);
            worst = std::max(worst, std::abs(r.transform->translation.x - 3.0));
        }
    }
    (void)node.spin_for(300ms);
    CHECK(!answered.empty() && answered.front() < 60 && answered.back() == 299);
    for (int k = answered.front(); k < 300; ++k) {
        CHECK(std::find(answered.begin(), answered.end(), k) != answered.end() || (k >= 150 && k < 260));
    }
    CHECK(worst < 0.01);
    CHECK(static_cast<int>(seen.size()) > sent - 20);
    for (const auto& [t, x] : seen) CHECK(std::abs(x - (where(t) + 0.5 - 3.0)) < 0.01);
    CHECK(logs.count("Desde ahora escucho también /tf") == 1);

    m::FrameTransforms many;
    for (int i = 0; i < 14'000; ++i) many.transforms.push_back(in_tf("m" + std::to_string(i), "odom", {}, agmen::clock::now_ns()));
    (void)tf->publish(many);
    CHECK(until([&] { return logs.count("y el máximo es 1048576") == 1; }));
    const auto all = frames.topics();
    const auto it = std::find_if(all.begin(), all.end(), [](const auto& t) { return t.topic == "/tf"; });
    CHECK(it != all.end() && it->frames == std::vector<std::string>{"tag"} && it->used > 0);
}

/// Un nombre que no ha llegado se espera 1.5 s desde que se escucha /tf, aunque por ahí ya lleguen otros.
void test_a_name_is_waited_for() {
    FakeHub h;
    agmen::Node node("prueba");
    Frames frames(node);
    agmen::Publisher<m::FrameTree> tree("/frames");
    agmen::Publisher<m::FrameTransforms> tf("/tf");
    const auto why = [&](const char* name) {
        const FrameResult r = frames.lookup({.source = name, .target = "odom", .at = LATEST});
        return std::string(r ? "bien" : r.reason);
    };
    CHECK(until([&] { return why("tag") == "NO_DATA"; }, [&] { (void)tree.publish(robot()); }));
    const auto start = std::chrono::steady_clock::now();   // desde aquí, o poco antes, se escucha /tf
    bool came = false;
    std::string other;
    CHECK(until([&] {
        came = came || why("tag") == "bien";
        return (other = why("otro")) != "NO_DATA";
    }, [&] {
        const std::int64_t t = agmen::clock::now_ns();
        m::FrameTransforms msg;
        msg.transforms = {in_tf("tag", "odom", {1.0, 0.0, 0.0}, t)};
        (void)tf.publish(msg, t);
    }));
    CHECK(came);
    CHECK(other == "UNKNOWN_FRAME");
    CHECK(std::chrono::steady_clock::now() - start > 1200ms);
}

/// Un hilo cambia de padre a la etiqueta y trae marcos nuevos sin parar; otros consultan. Nunca sale lo de un padre con lo de otro.
void test_tf_and_threads() {
    Logs logs;
    FakeHub h;
    agmen::Node node("lazo");
    Frames frames(node);
    agmen::Publisher<m::FrameTree> tree("/frames");
    agmen::Publisher<m::Odometry> odom("/odom");
    agmen::Publisher<m::FrameTransforms> tf("/tf");
    const auto ask = [&](const std::string& source) { return frames.lookup({.source = source, .target = "odom", .at = LATEST}); };
    const std::int64_t t0 = agmen::clock::now_ns();
    int k = 0;
    const auto publish = [&] {
        const std::int64_t t = t0 + std::int64_t{++k} * 1'000'000;
        (void)odom.publish(odometry(10.0), t);
        m::FrameTransforms msg;   // desde odom, tag está en 1; desde base (que está en 10), en 2: o 1, o 12
        msg.transforms = {k / 7 % 2 == 0 ? in_tf("tag", "odom", {1.0, 0.0, 0.0}, t) : in_tf("tag", "base", {2.0, 0.0, 0.0}, t),
                          in_tf("mano", "tag", {0.5, 0.0, 0.0}, t), in_tf("otro" + std::to_string(k % 50), "base", {}, t)};
        (void)tf.publish(msg, t);
    };
    CHECK(until([&] { return static_cast<bool>(ask("mano")); }, [&] {
        if (k % 20 == 0) (void)tree.publish(robot());
        publish();
    }));
    std::atomic<bool> stop{false};
    std::atomic<int> answers{0};
    std::vector<std::thread> readers;
    for (int i = 0; i < 2; ++i) {
        readers.emplace_back([&, i] {
            for (int n = 0; !stop; ++n) {
                const FrameResult r = ask(i == 0 ? "mano" : n % 3 == 0 ? "otro" + std::to_string(n % 50) : "tag");
                if (!r) continue;
                const double x = r.transform->translation.x - (i == 0 ? 0.5 : 0.0);
                CHECK(std::abs(x - 1.0) < 1e-9 || std::abs(x - 12.0) < 1e-9 || (i == 1 && std::abs(x - 10.0) < 1e-9));
                ++answers;
            }
        });
    }
    const auto end = std::chrono::steady_clock::now() + 2s;
    while (std::chrono::steady_clock::now() < end) {
        publish();
        if (k % 200 == 0) (void)tree.publish(robot());
        std::this_thread::sleep_for(500us);
    }
    stop = true;
    for (auto& r : readers) r.join();
    CHECK(answers > 100);
}

/// Un lazo de control: 13 marcos por la red a 1 kHz, y lookup en el hilo del lazo.
void test_control_loop() {
    FakeHub h;
    agmen::Node node("lazo");
    Frames frames(node);
    agmen::Publisher<m::FrameTree> tree("/frames");
    agmen::Publisher<m::Odometry> odom("/odom");
    agmen::Publisher<m::JointState<12>> joints("/estado");
    const auto ask = [&](agmen::Instant at) { return frames.lookup({.source = "j12", .target = "odom", .at = at}); };
    CHECK(until([&] { return ask(LATEST).reason != "NO_TREE"; }, [&] { (void)tree.publish(arm()); }));
    std::atomic<bool> stop{false};
    std::atomic<std::int64_t> sent{0};
    std::thread robot_thread([&] {
        m::JointState<12> state{};
        double x = 0.0;
        for (auto next = std::chrono::steady_clock::now(); !stop; std::this_thread::sleep_until(next += 1ms)) {
            const std::int64_t t = agmen::clock::now_ns();
            state.position.fill(static_cast<float>(std::sin(x += 0.001)));
            (void)odom.publish(odometry(x), t);
            (void)joints.publish(state, t);
            sent = t;
        }
    });
    CHECK(until([&] { return static_cast<bool>(ask(LATEST)) && static_cast<bool>(ask(sent - 50'000'000)); }));
    std::vector<double> took;
    took.reserve(4000);
    std::size_t allocations = 0, failures = 0;
    for (auto next = std::chrono::steady_clock::now(); took.size() < 4000; std::this_thread::sleep_until(next += 500us)) {
        const agmen::Instant at = took.size() % 2 == 0 ? agmen::Instant(LATEST) : agmen::Instant(sent - 50'000'000);
        const std::size_t before = allocations_here();
        const auto start = std::chrono::steady_clock::now();
        const FrameResult r = ask(at);
        took.push_back(std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - start).count());
        if (r) {
            allocations += allocations_here() - before;
        } else {
            ++failures;   // una computadora cargada se puede atrasar más de 50 ms
        }
    }
    stop = true;
    robot_thread.join();
    std::sort(took.begin(), took.end());
    std::printf("  lookup, 12 articulaciones y una pose a 1 kHz: p50 %.1f µs, p99 %.1f µs, máximo %.1f µs; %zu reservas de memoria\n",
                took[2000], took[3960], took.back(), allocations);
    CHECK(allocations == 0);
    CHECK(failures < 400);
    CHECK(took[2000] < 1000.0);   // el p99 se mide, pero no se exige: en el CI dependería de los demás procesos (y de TSan)
}

/// Muchos hilos sobre el mismo Buffer: consultas, muestras, árboles y cuentas a la vez.
void test_threads() {
    namespace fr = agmen::frames;
    std::atomic<std::size_t> said{0};
    fr::Buffer b(fr::kHistoryNs, [&](const std::string&, const std::string&) { ++said; }, [&] { ++said; });
    b.set_tree(arm());
    (void)b.lookup("j12", "odom", LATEST, std::nullopt, 0);
    std::atomic<bool> stop{false};
    std::atomic<std::int64_t> now{fr::kSec};
    std::atomic<std::size_t> answered{0};
    std::vector<std::thread> threads;
    for (int i = 0; i < 3; ++i) {
        threads.emplace_back([&, i] {
            while (!stop) {
                const std::int64_t t = now - (i * 3 + 1) * 5'000'000;
                const FrameResult r = i == 2 ? b.lookup_two("j12", t, "j3", t, "odom", t, t) : b.lookup("j12", "odom", t, t, t);
                if (!r) {
                    CHECK(!r.text.empty());
                    continue;
                }
                ++answered;
                if (!r.clock_warning.empty()) CHECK(r.clock_warning.starts_with("/odom ") && r.clock_warning.ends_with(')'));
                // Todas las articulaciones y la pose van con la misma hora: x nunca mezcla dos
                const double x = static_cast<double>(t) / 1e9;
                if (i < 2) CHECK(std::abs(r.transform->translation.x - (x + 0.1 * 12)) < 1e-6);
            }
        });
    }
    threads.emplace_back([&] {
        while (!stop) {
            CHECK(b.stats().size() == 2);
            CHECK(b.frame_of("/nada").empty());
            b.set_note("/odom", "silent");
            (void)b.decided("j1", "nadie", LATEST);
            std::this_thread::sleep_for(1ms);
        }
    });
    std::vector<double> straight(12, 0.0);
    for (int i = 0; i < 4000 || answered < 100; ++i) {
        const std::int64_t t = now + 5'000'000;
        (void)b.add("/estado", t, 0, 1, straight, t, t);
        (void)b.add("/odom", t, 0, 1, {static_cast<double>(t) / 1e9, 0.0, 0.0}, {0.0, 0.0, 0.0, 1.0}, t, t,
                    {i % 3000 < 1500 ? "10.0.0.2" : "10.0.0.3", t - i % 3 * 10'000'000});
        if (i % 10 == 0) b.set_clocks({{"10.0.0.2", {"robot", 30'000'000 + i, 600'000}}}, t);
        now = t;
        if (i % 500 == 499) b.set_tree(arm());   // el mismo: el historial sigue
        if (i > 100'000) break;
    }
    stop = true;
    for (auto& t : threads) t.join();
    CHECK(answered >= 100);
}

}  // namespace

int main(int argc, char** argv) {
    if (argc == 2 && std::string_view(argv[1]) == "destruir_en_su_hilo") return destroy_from_its_own_thread();
    std::puts("test_frames_vivo");
    std::fflush(stdout);
    test_lookup();
    test_on();
    test_what_is_dropped();
    test_who_reads_the_notices();
    test_who_reads_the_notice_of_tf();
    test_no_notices_after_close();
    test_wakes_soon();
    test_destroyed_later_in_another_thread();
    test_a_tree_that_never_stops_changing();
    test_the_one_in_use_goes_first();
    test_one_history_per_topic();
    test_who_publishes_the_tree();
    test_the_clock_of_another_computer();
    test_a_clock_that_is_not_known();
    test_when_a_clock_is_known();
    test_a_time_in_the_future();
    test_a_tag_detector();
    test_a_name_is_waited_for();
    test_tf_and_threads();
    test_control_loop();
    test_threads();
    if (g_failures > 0) {
        std::fprintf(stderr, "test_frames_vivo: %d fallas\n", g_failures.load());
        return 1;
    }
    std::puts("test_frames_vivo: ok");
    return 0;
}
