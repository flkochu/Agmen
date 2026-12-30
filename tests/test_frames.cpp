// Los marcos en C++ (<agmen/frames.hpp>, RFC 0013 §3.8), sin red: los casos que comparten Python, C++ y JavaScript
// (tests/vectors/marcos_consulta.json; el formato está en tests/vectors/generar_marcos.py), con sus motivos y sus textos
// palabra por palabra; los tramos de una grabación; y qué se usa de un /frames que pudo mandar cualquiera
// (tests/vectors/marcos_arbol.json).
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <thread>
#include <vector>

#include <agmen/frames.hpp>

#include "frames_buffer.hpp"
#include "frames_tree.hpp"
#include "json.hpp"

#if !defined(AGMEN_MARCOS_FILE) || !defined(AGMEN_ARBOL_FILE)
#error "CMake debe definir AGMEN_MARCOS_FILE y AGMEN_ARBOL_FILE"
#endif

namespace {

namespace fr = agmen::frames;
namespace m = agmen::msgs;

int g_failures = 0;

#define CHECK(cond)                                                                 \
    do {                                                                            \
        if (!(cond)) {                                                              \
            std::fprintf(stderr, "  FALLA %s:%d: %s\n", __FILE__, __LINE__, #cond); \
            ++g_failures;                                                           \
        }                                                                           \
    } while (0)

void fail(const std::string& where, const std::string& got, const std::string& want) {
    std::fprintf(stderr, "  FALLA %s:\n    salió    %s\n    esperado %s\n", where.c_str(), got.c_str(), want.c_str());
    ++g_failures;
}

void equal(const std::string& where, const std::string& got, const std::string& want) {
    if (got != want) fail(where, got, want);
}

double number(const json::Value& v) {
    if (v.kind == json::Value::Kind::Null) return std::numeric_limits<double>::quiet_NaN();
    if (v.kind == json::Value::Kind::Text) return v.text == "inf" ? std::numeric_limits<double>::infinity() : std::stod(v.text);
    return v.number;
}

std::int64_t ns(const json::Value& v) {
    return v.kind == json::Value::Kind::Text ? std::stoll(v.text) : static_cast<std::int64_t>(v.number);
}

std::optional<std::int64_t> maybe_ns(const json::Value* v) {
    return v == nullptr || v->kind == json::Value::Kind::Null ? std::nullopt : std::optional(ns(*v));
}

std::string text_or(const json::Value& v, std::string_view key) { return v.has(key) ? v[key].text : std::string(); }

std::vector<double> numbers(const json::Value& v) {
    std::vector<double> out;
    for (const auto& x : v.items) out.push_back(number(x));
    return out;
}

m::Vector3 vector3(const std::vector<double>& v) { return {v.at(0), v.at(1), v.at(2)}; }
m::Quaternion quaternion(const std::vector<double>& v, std::size_t i = 0) { return {v.at(i), v.at(i + 1), v.at(i + 2), v.at(i + 3)}; }

std::vector<float> floats(const json::Value& v) {
    std::vector<float> out;
    for (const double x : numbers(v)) out.push_back(static_cast<float>(x));
    return out;
}

m::FrameTree tree(const json::Value& d) {
    m::FrameTree out;
    out.robot = "r", out.profile = "real";
    for (const auto& f : d["frames"].items) {
        m::Frame x;
        x.name = f["name"].text, x.parent = text_or(f, "parent"), x.topic = text_or(f, "topic"), x.joint = text_or(f, "joint");
        x.kind = static_cast<m::FrameKind>(ns(f["kind"]));
        if (f.has("translation")) x.translation = vector3(numbers(f["translation"]));
        if (f.has("rotation")) x.rotation = quaternion(numbers(f["rotation"]));
        if (f.has("hold_ms")) x.hold_ms = static_cast<std::uint32_t>(f["hold_ms"].number);
        if (f.has("joint_type")) x.joint_type = static_cast<m::JointType>(ns(f["joint_type"]));
        if (f.has("axis")) x.axis = vector3(numbers(f["axis"]));
        out.frames.push_back(x);
    }
    if (d.has("joints")) {
        for (const auto& g : d["joints"].items) {
            m::JointGroup x;
            x.name = g["name"].text, x.state = text_or(g, "state"), x.command = text_or(g, "command");
            for (const auto& n : g["names"].items) x.names.push_back(n.text);
            if (g.has("kp")) x.kp = floats(g["kp"]);
            if (g.has("kd")) x.kd = floats(g["kd"]);
            out.joints.push_back(x);
        }
    }
    if (d.has("topics")) {
        for (const auto& t : d["topics"].items) out.topics.push_back({t["topic"].text, t["frame"].text});
    }
    return out;
}

bool near(double a, double b, double tolerance) { return std::abs(a - b) <= tolerance; }

void near_all(const std::string& where, const std::vector<double>& got, const std::vector<double>& want, double tolerance) {
    bool ok = got.size() == want.size();
    for (std::size_t i = 0; ok && i < got.size(); ++i) ok = near(got[i], want[i], tolerance);
    if (ok) return;
    const auto show = [](const std::vector<double>& v) {
        std::string out;
        for (const double x : v) out += std::to_string(x) + " ";
        return out;
    };
    fail(where, show(got), show(want));
}

std::vector<double> list(const m::Vector3& v) { return {v.x, v.y, v.z}; }

/// La rotación con el signo de `like`: q y −q son la misma.
std::vector<double> list(const m::Quaternion& q, const std::vector<double>& like) {
    std::vector<double> out{q.x, q.y, q.z, q.w};
    double dot = 0.0;
    for (std::size_t i = 0; i < 4; ++i) dot += out[i] * like[i];
    if (dot < 0) {
        for (double& x : out) x = -x;
    }
    return out;
}

agmen::Instant instant(const json::Value& v) { return v.text == "LATEST" ? agmen::Instant(agmen::LATEST) : agmen::Instant(ns(v)); }

agmen::FrameResult ask(fr::Buffer& b, const json::Value& q) {
    const auto now = maybe_ns(q.find("now"));
    const std::int64_t real = maybe_ns(q.find("real")).value_or(now.value_or(0));
    if (q.has("fixed")) {
        return b.lookup_two(q["source"].text, instant(q["source_time"]), q["target"].text, instant(q["target_time"]),
                            q["fixed"].text, now, real);
    }
    return b.lookup(q["source"].text, q["target"].text, instant(q["at"]), now, real);
}

void check_answer(const std::string& where, const agmen::FrameResult& r, const json::Value& p, double tolerance) {
    if (p.has("reason")) {
        equal(where, std::string(r.reason), p["reason"].text);
        CHECK(!r && std::isnan(r.age) && !r.held);
        if (p.has("text")) equal(where, r.text, p["text"].text);
        if (p.has("starts")) equal(where, r.text.substr(0, p["starts"].text.size()), p["starts"].text);
        try {
            (void)r.apply(m::Vector3{});
            fail(where, "apply contestó", "FrameError");
        } catch (const agmen::FrameError& e) {
            CHECK(e.reason == r.reason && e.text == r.text);
        }
        return;
    }
    if (!p.has("translation")) return;
    if (!r) return fail(where, std::string(r.reason) + ": " + r.text, "una respuesta");
    const auto q = numbers(p["rotation"]);
    near_all(where + " (translation)", list(r.transform->translation), numbers(p["translation"]), tolerance);
    near_all(where + " (rotation)", list(r.transform->rotation, q), q, tolerance);
    const auto [x, y, z, w] = r.transform->rotation;
    CHECK(near(std::sqrt(x * x + y * y + z * z + w * w), 1.0, 1e-12));
    CHECK(r.held == p["held"].truth && r.reason.empty() && r.text.empty());
    const double age = number(p["age"]);
    if (!(std::isnan(age) ? std::isnan(r.age) : near(r.age, age, 1e-9))) {
        fail(where + " (age)", std::to_string(r.age), std::to_string(age));
    }
    if (p.has("apply")) {
        const auto& io = p["apply"].items;
        near_all(where + " (apply)", list(r.apply(vector3(numbers(io[0])))), numbers(io[1]), tolerance);
        const std::vector<m::Vector3> many(3, vector3(numbers(io[0])));
        near_all(where + " (apply)", list(r.apply(many).at(2)), numbers(io[1]), tolerance);
    }
    if (p.has("apply_vector")) {
        const auto& io = p["apply_vector"].items;
        near_all(where + " (apply_vector)", list(r.apply_vector(vector3(numbers(io[0])))), numbers(io[1]), tolerance);
        const std::vector<m::Vector3> many(2, vector3(numbers(io[0])));
        near_all(where + " (apply_vector)", list(r.apply_vector(many).at(1)), numbers(io[1]), tolerance);
    }
    if (p.has("apply_pose")) {
        const auto in = numbers(p["apply_pose"].items[0]), out = numbers(p["apply_pose"].items[1]);
        const m::Pose pose{vector3(in), quaternion(in, 3)};
        m::Odometry odometry;
        odometry.pose = pose;
        for (const m::Pose& got : {r.apply_pose(pose), r.apply_pose(m::Transform{pose.position, pose.orientation}),
                                   r.apply_pose(odometry)}) {
            const std::vector<double> want(out.begin() + 3, out.end());
            near_all(where + " (apply_pose)", list(got.position), {out[0], out[1], out[2]}, tolerance);
            near_all(where + " (apply_pose)", list(got.orientation, want), want, tolerance);
        }
    }
}

/// Un caso; los motivos que salieron, en `reasons`.
/// Los marcos de un paso con "tf". Con "fill": n, cada uno se repite n veces con otro nombre: '#' es 0, 1, 2…
std::vector<agmen::msgs::FrameTransform> transforms(const json::Value& p, std::int64_t more) {
    std::vector<agmen::msgs::FrameTransform> out;
    for (const auto& x : p["tf"].items) {
        const std::string& name = x.items[0].text;
        const std::int64_t t = ns(x.items[2]);
        const auto v = numbers(x.items[3]);
        const std::int64_t fill = maybe_ns(p.find("fill")).value_or(1);
        for (std::int64_t i = 0; i < fill; ++i) {
            std::string child = name;
            if (const auto at = child.find('#'); at != std::string::npos) child.replace(at, 1, std::to_string(i));
            out.push_back({t == 0 ? 0 : t + more, x.items[1].text, child, vector3(v), quaternion(v, 3)});
        }
    }
    return out;
}

void run(const json::Value& c, double tolerance, std::set<std::string>& reasons) {
    using Waiting = fr::Waiting<int>;
    const bool recorded = c["grabacion"].truth;
    std::vector<std::string> said;
    std::set<std::string> keys;
    fr::Buffer b(recorded ? std::nullopt : std::optional(fr::kHistoryNs),
                 [&](const std::string& key, const std::string& text) {
                     if (keys.insert(key).second) said.push_back(text);
                 },
                 {}, recorded, c.has("tf"));
    b.set_clock(static_cast<int>(c["clock"].number));
    std::optional<Waiting> waiting;
    std::size_t i = 0;
    for (const auto& p : c["pasos"].items) {
        const std::string where = c["nombre"].text + ", paso " + std::to_string(i++);
        if (p.has("tree")) {
            b.set_tree(tree(p["tree"]));
        } else if (p.has("tree_note")) {
            b.set_tree_note(p["tree_note"].text);
        } else if (p.has("note")) {
            b.set_note(p["topic"].text, p["note"].text);
        } else if (p.has("wrong_type")) {
            const auto source = maybe_ns(p.find("source"));
            const std::int64_t now = maybe_ns(p.find("now")).value_or(0);
            b.wrong_type(p["topic"].text, p["wrong_type"].text,
                         source ? std::optional(static_cast<std::uint64_t>(*source)) : std::nullopt, now,
                         maybe_ns(p.find("real")).value_or(now));
        } else if (p.has("sample")) {
            const std::int64_t t = ns(p["t"]), now = maybe_ns(p.find("now")).value_or(t);
            const std::int64_t real = maybe_ns(p.find("real")).value_or(now);
            const std::int64_t every = maybe_ns(p.find("every")).value_or(0), repeat = maybe_ns(p.find("repeat")).value_or(1);
            const int clock = static_cast<int>(p["clock"].number);
            const auto source = static_cast<std::uint64_t>(p["source"].number);
            const auto values = p.has("tf") ? std::vector<double>() : numbers(p.has("pose") ? p["pose"] : p["position"]);
            for (std::int64_t k = 0; k < repeat; ++k) {
                const std::int64_t more = k * every;
                const auto wall = maybe_ns(p.find("wall"));
                const std::string host = p.has("host") ? p["host"].text : "";
                const fr::Arrival from{host, wall ? std::optional(*wall + more) : std::nullopt};
                if (p.has("tf")) {
                    b.add_tf(t + more, clock, source, transforms(p, more), now + more, real + more, from);
                } else if (p.has("pose")) {
                    b.add(p["sample"].text, t + more, clock, source, vector3(values), quaternion(values, 3), now + more, real + more, from);
                } else {
                    b.add(p["sample"].text, t + more, clock, source, values, now + more, real + more, from);
                }
            }
        } else if (p.has("clocks")) {
            std::map<std::string, fr::MachineClock, std::less<>> clocks;
            for (const auto& [ip, v] : p["clocks"].fields) {
                clocks[ip] = {v.items[0].text, maybe_ns(&v.items[1]), ns(v.items[2]),
                              v.items.size() > 3 ? maybe_ns(&v.items[3]) : std::nullopt};
            }
            b.set_clocks(std::move(clocks), ns(p["real"]));
        } else if (p.has("on")) {
            const json::Value& on = p["on"];
            waiting.emplace(ns(on["max_wait"]), static_cast<std::size_t>(on["queue"].number), [&b, &on](const Waiting::Held& held) {
                return b.lookup(on["source"].text, on["target"].text, held.at, std::nullopt, 0);
            });
        } else if (p.has("out")) {
            const std::int64_t now = ns(p.has("pump") ? p["pump"] : p["now"]);
            if (p.has("message")) waiting->add(static_cast<int>(p["message"].number), ns(p["at"]), now);
            std::size_t n = 0;
            const auto& want = p["out"].items;
            waiting->pump([&] { return now; }, [&](const Waiting::Held& held, const agmen::FrameResult& r) {
                if (n >= want.size()) return fail(where, "salió de más el " + std::to_string(held.item), "nada");
                const json::Value& w = want[n++];
                CHECK(held.item == static_cast<int>(w["id"].number));
                equal(where, std::string(r.reason), w["reason"].text);
                if (w.has("text")) equal(where, r.text, w["text"].text);
            });
            if (n != want.size()) fail(where, std::to_string(n) + " mensajes", std::to_string(want.size()));
        } else if (p.has("counts")) {
            const auto all = b.stats();
            const auto it = std::find_if(all.begin(), all.end(), [&](const auto& s) { return s.topic == p["counts"].text; });
            if (it == all.end()) return fail(where, "no se escucha", p["counts"].text);
            std::map<std::string, std::uint64_t> discarded;
            for (const auto& [why, n] : p["discarded"].fields) discarded[why] = static_cast<std::uint64_t>(n.number);
            CHECK(it->received == static_cast<std::uint64_t>(p["received"].number));
            CHECK(it->used == static_cast<std::uint64_t>(p["used"].number));
            if (it->discarded != discarded) fail(where, "otras cuentas de lo que se tiró", "las del caso");
        } else if (p.has("said")) {
            std::vector<std::string> want;
            for (const auto& s : p["said"].items) want.push_back(s.text);
            for (std::size_t k = 0; k < std::max(want.size(), said.size()); ++k) {
                equal(where + " (avisos)", k < said.size() ? said[k] : "nada", k < want.size() ? want[k] : "nada");
            }
        } else {
            const auto r = ask(b, p["lookup"]);
            reasons.insert(std::string(r.reason));
            equal(where + " (clock_warning)", std::string(r.clock_warning), p.has("clock_warning") ? p["clock_warning"].text : "");
            check_answer(where, r, p, tolerance);
        }
    }
}

void test_cases(const json::Value& data) {
    std::set<std::string> reasons;
    CHECK(data["casos"].items.size() > 70);
    for (const auto& c : data["casos"].items) run(c, data["tolerancia"].number, reasons);
    CHECK((reasons == std::set<std::string>{"", "NOT_YET", "TOO_OLD", "NO_DATA", "NO_PATH", "UNKNOWN_FRAME", "NO_TREE",
                                            "OTHER_CLOCK"}));
}

void test_segments(const json::Value& data) {
    CHECK(data["tramos"].items.size() > 8);
    for (const auto& c : data["tramos"].items) {
        std::vector<fr::Entry> entries;
        for (const auto& e : c["mensajes"].items) {
            entries.push_back({e.items[0].text, maybe_ns(&e.items[1]), static_cast<std::uint64_t>(e.items[2].number), ns(e.items[3])});
        }
        std::map<std::string, std::int64_t> silence;
        for (const auto& [topic, value] : c["silence"].fields) silence[topic] = ns(value);
        const auto show = [](const auto& ranges, std::int64_t first, std::int64_t last) {
            std::string out;
            for (const auto& [topic, r] : ranges) out += topic + " " + std::to_string(r[0]) + "-" + std::to_string(r[1]) + ", ";
            return out + std::to_string(first) + " a " + std::to_string(last) + "; ";
        };
        std::string got, want;
        for (const auto& s : fr::split_restarts(entries, silence)) got += show(s.ranges, s.first.value_or(-1), s.last.value_or(-1));
        for (const auto& s : c["tramos"].items) {
            std::map<std::string, std::array<std::size_t, 2>> ranges;
            for (const auto& [topic, r] : s["ranges"].fields) {
                ranges[topic] = {static_cast<std::size_t>(r.items[0].number), static_cast<std::size_t>(r.items[1].number)};
            }
            want += show(ranges, ns(s["first"]), ns(s["last"]));
        }
        equal("tramos: " + c["nombre"].text, got, want);
    }
}

std::string lines(const std::vector<std::string>& list) {
    std::string out;
    for (const auto& x : list) out += "\n      " + x;
    return out;
}

agmen::wire::Bytes bytes(const std::vector<m::Frame>& frames) {
    m::FrameTree t;
    t.frames = frames;
    agmen::wire::Bytes out;
    t.encode_payload(out);
    return out;
}

/// Qué se usa de cada árbol: los mismos marcos, grupos, topics y problemas que en Python, tal como llega por la red.
void test_trees(const json::Value& data) {
    CHECK(data["casos"].items.size() > 50);
    for (const auto& c : data["casos"].items) {
        const std::string where = "árbol: " + c["nombre"].text;
        m::FrameTree received = tree(c["tree"]);
        if (c.has("veces")) {
            for (const auto& [list, times] : c["veces"].fields) {
                const auto n = static_cast<std::size_t>(times.number);
                if (list == "frames") received.frames.assign(n, m::Frame(received.frames.at(0)));
                if (list == "joints") received.joints.assign(n, m::JointGroup(received.joints.at(0)));
                if (list == "topics") received.topics.assign(n, m::TopicFrame(received.topics.at(0)));
            }
        }
        received.version = 7;
        agmen::wire::Bytes payload;
        received.encode_payload(payload);
        fr::CheckedTree got;
        try {
            got = fr::checked_tree(payload);
        } catch (const fr::BadTree& e) {
            equal(where, e.what(), text_or(c, "error"));
            continue;
        }
        if (c.has("error")) {
            fail(where, "se usa", c["error"].text);
            continue;
        }
        const auto names = [](const json::Value& v) {
            std::vector<std::string> out;
            for (const auto& x : v.items) {
                out.push_back(x.kind == json::Value::Kind::Text ? x.text
                                                                : x.items[0].text + " " + std::to_string(static_cast<int>(x.items[1].number)) +
                                                                      " " + std::to_string(static_cast<int>(x.items[2].number)));
            }
            return lines(out);
        };
        std::vector<std::string> frames, joints, topics;
        for (const auto& f : got.tree.frames) {
            frames.push_back(f.name);
            const auto& all = received.frames;   // un marco que queda no cambia (en bytes: puede traer NaN donde no se usa)
            CHECK(std::any_of(all.begin(), all.end(), [&](const m::Frame& x) { return bytes({x}) == bytes({f}); }));
        }
        for (const auto& g : got.tree.joints) joints.push_back(g.name + " " + std::to_string(g.kp.size()) + " " + std::to_string(g.kd.size()));
        for (const auto& t : got.tree.topics) topics.push_back(t.topic);
        equal(where + " (frames)", lines(frames), names(c["frames"]));
        equal(where + " (joints)", lines(joints), names(c["joints"]));
        equal(where + " (topics)", lines(topics), names(c["topics"]));
        equal(where + " (problems)", lines(got.problems), names(c["problems"]));
        CHECK(got.tree.version == 7);

        // Lo que queda es un árbol que se puede usar, y ya no le falta nada
        const auto again = fr::checked_tree(got.tree);
        CHECK(again.problems.empty() && bytes(again.tree.frames) == bytes(got.tree.frames) && fr::same_tree(again.tree, got.tree));
        fr::Buffer(std::nullopt).set_tree(got.tree);
    }

    const auto one = [](double x) {
        m::FrameTree t;
        t.frames.resize(2);
        t.frames[0].name = "a", t.frames[1].name = "b", t.frames[1].parent = "a", t.frames[1].translation.x = x;
        return t;
    };
    m::FrameTree other = one(1.0);
    std::swap(other.frames[0], other.frames[1]);
    other.robot = "otro", other.version = 3;
    CHECK(fr::same_tree(one(1.0), other));             // no cuentan el orden, el robot ni la versión
    CHECK(fr::same_tree(one(1.0), one(1.0 + 1e-12)));   // ni el último bit de un seno
    CHECK(!fr::same_tree(one(1.0), one(1.0001)));
    other.frames.pop_back();
    CHECK(!fr::same_tree(one(1.0), other));

    // Bytes que no son un árbol
    for (const auto& [junk, why] : {std::pair{agmen::wire::Bytes{}, "arrow mal formado: el payload mide 0 bytes"},
                                    std::pair{agmen::wire::Bytes(64, 0xFF), "arrow mal formado: metadatos de -1 bytes en un payload de 64"}}) {
        try {
            (void)fr::checked_tree(junk);
            fail("un /frames que no se puede leer", "se usa", "BadTree");
        } catch (const fr::BadTree& e) {
            equal(std::string("un /frames que no se puede leer"), e.what(), std::string("no se puede leer: ") + why + ". ¿Lo publica otra versión de Agmen?");
        }
    }
}

/// Los topes: lo que alguien manda sin fin no llena la memoria.
void test_limits() {
    fr::Told told(3);
    CHECK(told.first("a") && !told.first("a") && told.first("b") && told.first("c") && !told.first("a"));
    CHECK(told.first("d") && told.first("a") && !told.first("d"));   // se llenó y empezó de nuevo

    fr::Newest<int> newest(3);
    for (int i = 1; i <= 3; ++i) newest.put(static_cast<std::uint64_t>(i), i, 1);
    newest.put(2, 20, 1);
    newest.put(4, 4, 1);   // sale el 2, y no el 1: es el que se usa
    using List = std::vector<std::pair<std::uint64_t, int>>;
    CHECK((newest.list() == List{{1, 1}, {3, 3}, {4, 4}}));
    CHECK(newest.take(3) == 3 && newest.find(3) == nullptr && *newest.find(4) == 4);

    const auto fixed = [](const std::string& name, const std::string& parent, const std::string& topic = "") {
        m::Frame f;
        f.name = name, f.parent = parent, f.topic = topic;
        if (!topic.empty()) f.kind = m::FrameKind::TOPIC;
        return f;
    };
    std::vector<std::string> said;
    fr::Buffer b(fr::kHistoryNs, [&](const std::string& key, const std::string&) { said.push_back(key); });
    m::FrameTree t;
    t.frames = {fixed("o", "")};
    b.set_tree(t);
    for (int i = 0; i < 1000; ++i) CHECK(b.lookup("x" + std::to_string(i), "o", 0, 0, 0).reason == "UNKNOWN_FRAME");
    CHECK(b.errors() > 100 && b.errors() <= 256);

    // Un aviso por topic: con el 1025 se empieza de nuevo
    for (int i = 0; i < 1100; ++i) t.frames.push_back(fixed("f" + std::to_string(i), "o", "/t" + std::to_string(i)));
    b.set_tree(t);
    const auto bad = [&](int i) {
        const std::string n = std::to_string(i);
        (void)b.lookup("f" + n, "o", 0, 0, 0);
        CHECK(!b.add("/t" + n, 1, 0, 1, m::Vector3{}, m::Quaternion{0.0, 0.0, 0.0, 0.0}, 1, 1));   // un cuaternión de ceros
    };
    for (int i = 0; i < 1024; ++i) bad(i);
    bad(0);
    CHECK(said.size() == 1024);
    bad(1024), bad(0);
    CHECK(said.size() == 1026);
}

/// Un topic que acelera después de recortar: los bloques crecen con la primera muestra en cualquiera de ellos.
void test_history_grows_after_trimming() {
    constexpr std::int64_t kMs = 1'000'000;
    for (int slow = 0; slow < 2048; slow += 100) {
        fr::History h(1, 10'000 * kMs, static_cast<std::size_t>(slow));
        std::int64_t t = 0;
        std::uint64_t n = 0;
        const auto add = [&](std::int64_t step) {
            const double v = static_cast<double>(++n);
            h.add(t += step, &v, n);
        };
        for (int i = 0; i < slow; ++i) add(20 * kMs);   // 50 Hz: caben 500, en 2 o 3 de sus 4 bloques
        for (int i = 0; i < 3'000; ++i) add(kMs);
        bool right = h.size() >= 3'000 && h.order(h.size() - 1) == n && h.time(h.size() - 1) == t;
        for (std::size_t i = 0; right && i < h.size(); ++i) {
            const std::uint64_t order = n - (h.size() - 1 - i);
            const std::int64_t back = static_cast<std::int64_t>(n - order);
            right = h.order(i) == order && h.value(i)[0] == static_cast<double>(order) &&
                    h.time(i) == t - (back < 3'000 ? back * kMs : 2'999 * kMs + kMs + (back - 3'000) * 20 * kMs);
        }
        if (!right) fail("un topic que acelera", "se perdió el orden con " + std::to_string(slow) + " muestras lentas", "todas en su lugar");
    }
}

/// Un camino que se pide mientras se arma el árbol nuevo no se pierde.
void test_paths_asked_while_the_tree_changes() {
    constexpr int kFrames = 2'000;
    m::Frame o;
    o.name = "o";
    m::FrameTree t;
    t.frames = {o};
    for (int i = 0; i < kFrames; ++i) {
        m::Frame f;
        f.name = "f" + std::to_string(i), f.parent = "o", f.kind = m::FrameKind::TOPIC, f.topic = "/t" + std::to_string(i);
        t.frames.push_back(f);
    }
    fr::Buffer b;
    b.set_tree(t);
    const auto ask = [&](int i) { (void)b.lookup("f" + std::to_string(i), "o", 0, 0, 0); };
    int next = 0;
    for (; next < kFrames / 2; ++next) ask(next);   // para que armarlo tarde
    std::atomic<bool> done{false};
    std::thread changes([&] {
        for (int i = 0; i < 3; ++i) b.set_tree(t);
        done = true;
    });
    while (!done && next < kFrames) {
        ask(next++);
        std::this_thread::sleep_for(std::chrono::microseconds(20));
    }
    changes.join();
    equal("los topics pedidos mientras cambiaba el árbol", std::to_string(b.topics().size()), std::to_string(next));
}

/// Horas de los extremos de int64, que ningún reloj de verdad da: ninguna resta se desborda (en el CI, con UBSan).
void test_far_times() {
    constexpr std::int64_t kMin = std::numeric_limits<std::int64_t>::min(), kMax = std::numeric_limits<std::int64_t>::max();
    m::Frame o, a;
    o.name = "o", a.name = "a", a.parent = "o", a.kind = m::FrameKind::TOPIC, a.topic = "/a";
    a.hold_ms = std::numeric_limits<std::uint32_t>::max();
    m::FrameTree t;
    t.frames = {o, a};
    for (const std::int64_t when : {kMin, kMax}) {
        fr::Buffer b;
        b.set_tree(t);
        (void)b.lookup("a", "o", 0, 0, 0);
        CHECK(b.add("/a", when, 0, 1, m::Vector3{1.0, 0.0, 0.0}, m::Quaternion{0.0, 0.0, 0.0, 1.0}, when, when));
        const auto r = b.lookup("a", "o", agmen::LATEST, when, when);
        CHECK(r && r.age == 0.0 && !r.held);
        CHECK(static_cast<bool>(b.lookup("a", "o", when, when, when)));
        const std::int64_t other = when == kMin ? kMax : kMin;
        const auto far = b.lookup("a", "o", other, other, when);
        equal("pedir el otro extremo", std::string(far.reason), when == kMin ? "NOT_YET" : "TOO_OLD");
        const std::string asked = when == kMin ? "pediste t = 4000000000.000 s" : "pediste 8000000000.0 s antes de lo último de /a";
        if (far.text.find(asked) == std::string::npos) fail("pedir el otro extremo", far.text, asked);
    }
}

}  // namespace

/// Una posición que no sirve, después de un árbol donde ese lugar de la lista es otra articulación: se dice cuál y por qué.
/// (Lo mismo en Python: test_frames_consulta.py.)
void test_a_bad_position_after_the_tree_changes() {
    const auto with = [](const std::string& joint) {
        m::FrameTree t;
        t.frames.resize(2);
        t.frames[0].name = "o";
        t.frames[1].name = "a", t.frames[1].parent = "o", t.frames[1].kind = m::FrameKind::JOINT, t.frames[1].joint = joint;
        t.frames[1].axis = {0.0, 0.0, 1.0};
        t.joints.resize(1);
        t.joints[0].name = "g", t.joints[0].state = "/estado", t.joints[0].names = {joint};
        return t;
    };
    fr::Buffer b;
    b.set_tree(with("hombro"));
    (void)b.lookup("a", "o", agmen::LATEST, 0, 0);
    CHECK(b.add("/estado", 1, 0, 1, std::vector<double>{0.5}, 1, 1));
    CHECK(b.lookup("a", "o", agmen::LATEST, 1, 1).transform.has_value());
    b.set_tree(with("codo"));
    CHECK(!b.add("/estado", 2, 0, 1, std::vector<double>{std::numeric_limits<double>::quiet_NaN()}, 2, 2));
    const auto r = b.lookup("a", "o", agmen::LATEST, 2, 2);
    CHECK(!r && r.text.find("la posición de 'codo' es nan") != std::string::npos);
}

int main(int argc, char** argv) {   // test_frames [consulta.json arbol.json]: otros casos, con el mismo formato
    std::puts("test_frames");
    try {
        const json::Value data = json::load(argc == 3 ? argv[1] : AGMEN_MARCOS_FILE);
        test_cases(data);
        test_segments(data);
        test_trees(json::load(argc == 3 ? argv[2] : AGMEN_ARBOL_FILE));
        test_limits();
        test_far_times();
        test_history_grows_after_trimming();
        test_paths_asked_while_the_tree_changes();
        test_a_bad_position_after_the_tree_changes();
    } catch (const std::exception& e) {
        std::fprintf(stderr, "  FALLA: %s\n", e.what());
        ++g_failures;
    }
    if (g_failures > 0) {
        std::fprintf(stderr, "test_frames: %d fallas\n", g_failures);
        return 1;
    }
    std::puts("test_frames: ok");
    return 0;
}
