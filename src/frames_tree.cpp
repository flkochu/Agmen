#include "frames_tree.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <optional>
#include <set>
#include <string_view>
#include <utility>

#include "agmen/hubproto.hpp"
#include "agmen/joints.hpp"
#include "frames_math.hpp"
#include "frames_text.hpp"

namespace agmen::frames {

namespace {

constexpr std::size_t kListMax = 2000;    // marcos, grupos o topics de un árbol, como mucho (§5.2)
constexpr std::size_t kProblemsMax = 12;  // cuántos problemas se dicen, como mucho

using Count = std::map<std::string_view, int>;
using text::clip;

int count(const Count& all, std::string_view name) {
    const auto it = all.find(name);
    return it == all.end() ? 0 : it->second;
}

std::string some(const std::vector<std::string_view>& names) {
    std::vector<std::string> shown;
    for (const std::string_view n : names) shown.push_back(clip(n));
    return text::some(shown, 6);
}

/// Como FrameTree::decode_payload, pero un `kind` o un `joint_type` que esta versión no conoce se queda con su número: así
/// queda fuera ese marco y no el árbol entero (como en Python).
msgs::FrameTree decode(wire::ByteView payload) {
    arrow::Value v = msgs::FrameTree::codec().decode(payload);
    std::vector<std::pair<std::uint8_t, std::uint8_t>> raw;
    if (v.items.size() == 6) {
        for (auto& f : v.items[3].items) {
            if (f.items.size() != 10) break;   // from_value lo dice
            raw.emplace_back(f.items[2].as<std::uint8_t>(), f.items[8].as<std::uint8_t>());
            f.items[2] = f.items[8] = arrow::Value::uinteger(0);
        }
    }
    msgs::FrameTree tree = msgs::FrameTree::from_value(v);
    for (std::size_t i = 0; i < std::min(raw.size(), tree.frames.size()); ++i) {
        tree.frames[i].kind = static_cast<msgs::FrameKind>(raw[i].first);
        tree.frames[i].joint_type = static_cast<msgs::JointType>(raw[i].second);
    }
    return tree;
}

bool group_name(std::string_view name) {
    return !name.empty() && std::all_of(name.begin(), name.end(), [](char c) {
        return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '_' || c == '-';
    });
}

std::vector<msgs::JointGroup> good_groups(const msgs::FrameTree& tree, std::vector<std::string>& problems) {
    Count names, topics;
    for (const auto& g : tree.joints) {
        ++names[g.name];
        ++topics[g.state];
        if (g.command != g.state) ++topics[g.command];
    }
    const auto why = [&](const msgs::JointGroup& g) -> std::string {
        if (!group_name(g.name)) return "ese nombre no vale: letras sin acentos, dígitos, '_' o '-'";
        if (count(names, g.name) > 1) return "está " + std::to_string(count(names, g.name)) + " veces";
        try {
            hub::check_joint_names(g.names);
        } catch (const std::invalid_argument& e) {
            return clip(e.what(), 300);
        }
        if (g.state.empty() && g.command.empty()) return "no tiene state ni command";
        if (g.state == g.command) return "state y command son el mismo topic";
        const auto topic_why = [&](const std::string& topic, const char* kind, std::size_t most) -> std::string {
            if (topic.empty()) return {};
            if (std::string problem = topic_problem(topic); !problem.empty()) return problem;
            if (count(topics, topic) > 1) return "otro grupo también usa '" + clip(topic) + "'";
            if (g.names.size() <= most) return {};
            return "tiene " + std::to_string(g.names.size()) + " articulaciones y en " + kind + " caben " + std::to_string(most);
        };
        std::string state = topic_why(g.state, "JointState", msgs::joints_detail::kMaxStateJoints);
        return !state.empty() ? state : topic_why(g.command, "JointCommand", msgs::joints_detail::kMaxCommandJoints);
    };
    std::vector<msgs::JointGroup> good;
    for (const auto& received : tree.joints) {
        if (const std::string problem = why(received); !problem.empty()) {
            problems.push_back("no uso el [[joints]] '" + clip(received.name) + "': " + problem);
            continue;
        }
        msgs::JointGroup g = received;
        for (const auto& [key, gains] : {std::pair{"kp", &g.kp}, std::pair{"kd", &g.kd}}) {
            if ((gains->empty() || gains->size() == g.names.size()) &&
                std::all_of(gains->begin(), gains->end(), [](float x) { return std::isfinite(x); })) {
                continue;
            }
            problems.push_back(std::string("no uso el ") + key + " del [[joints]] '" + g.name +
                               "': no es un número por articulación");
            gains->clear();
        }
        good.push_back(std::move(g));
    }
    return good;
}

std::vector<msgs::Frame> good_frames(const msgs::FrameTree& tree, const std::vector<msgs::JointGroup>& joints,
                                     std::vector<std::string>& problems) {
    Count names, owners;
    std::map<std::string_view, std::string_view> carried;   // topic → el grupo de articulaciones que lo usa
    for (const auto& f : tree.frames) ++names[f.name];
    for (const auto& g : joints) {
        for (const auto& n : g.names) ++owners[n];
    }
    for (const auto& g : tree.joints) {
        if (!g.state.empty()) carried[g.state] = g.name;
        if (!g.command.empty()) carried[g.command] = g.name;
    }
    const auto why = [&](const msgs::Frame& f) -> std::string {
        if (std::string problem = text::name_problem(f.name); !problem.empty()) return problem;
        if (count(names, f.name) > 1) return "está " + std::to_string(count(names, f.name)) + " veces";
        if (msgs::to_string(f.kind).empty()) {
            return "kind = " + std::to_string(static_cast<int>(f.kind)) + " no existe en esta versión de Agmen";
        }
        Rigid fixed;
        try {
            fixed = rigid(f.translation, f.rotation);
            if (f.kind == msgs::FrameKind::JOINT) (void)unit(Vector{f.axis.x, f.axis.y, f.axis.z});
        } catch (const BadSample& e) {
            return std::string("su parte fija o su eje no sirve: ") + e.what();
        }
        if (f.parent.empty() && (f.kind != msgs::FrameKind::FIXED || fixed != Rigid{})) {
            return "no tiene padre y dice dónde está: no hay respecto a qué ponerlo";
        }
        if (!f.parent.empty() && count(names, f.parent) == 0) return "cuelga de '" + clip(f.parent) + "', que no está";
        if (f.kind == msgs::FrameKind::TOPIC) {
            if (fixed != Rigid{}) return "lo mueve un topic y además trae una parte fija";
            if (std::string problem = topic_problem(f.topic); !problem.empty()) return problem;
            if (const auto it = carried.find(f.topic); it != carried.end()) {
                return "su topic, '" + clip(f.topic) + "', es de las articulaciones de '" + clip(it->second) + "'";
            }
        }
        if (f.kind == msgs::FrameKind::JOINT) {
            if (msgs::to_string(f.joint_type).empty()) {
                return "joint_type = " + std::to_string(static_cast<int>(f.joint_type)) + " no existe en esta versión de Agmen";
            }
            if (const std::string problem = hub::joint_name_problem(f.joint); !problem.empty()) {
                return "el nombre de su articulación " + problem;
            }
            if (const int n = count(owners, f.joint); n > 1) {
                return "su articulación, '" + f.joint + "', está en " + std::to_string(n) + " [[joints]]";
            }
        }
        return {};
    };

    std::map<std::string_view, std::vector<std::string_view>> below;
    std::map<std::string_view, std::string> bad;
    std::vector<std::string_view> in_order;   // los de `bad`, como llegaron
    for (const auto& f : tree.frames) {
        if (!f.parent.empty()) below[f.parent].push_back(f.name);
        if (bad.contains(f.name)) continue;
        if (std::string problem = why(f); !problem.empty()) {
            bad.emplace(f.name, std::move(problem));
            in_order.push_back(f.name);
        }
    }
    // Los que cuelgan de `start`, a cualquier profundidad, sin pasar por los que no sirven.
    const auto fall = [&](std::vector<std::string_view> stack) {
        std::vector<std::string_view> out;
        std::set<std::string_view> seen(stack.begin(), stack.end());
        while (!stack.empty()) {
            const auto it = below.find(stack.back());
            stack.pop_back();
            if (it == below.end()) continue;
            for (const std::string_view name : it->second) {
                if (bad.contains(name) || !seen.insert(name).second) continue;
                out.push_back(name);
                stack.push_back(name);
            }
        }
        return out;
    };
    std::vector<std::string_view> roots;
    for (const auto& f : tree.frames) {
        if (f.parent.empty() && !bad.contains(f.name)) roots.push_back(f.name);
    }
    std::set<std::string_view> good(roots.begin(), roots.end()), lost;
    for (const std::string_view n : fall(roots)) good.insert(n);
    for (const auto& [n, times] : names) {
        if (!good.contains(n) && !bad.contains(n)) lost.insert(n);
    }
    for (const std::string_view name : in_order) {
        std::vector<std::string_view> with_it;
        for (const std::string_view n : fall({name})) {
            if (lost.erase(n) != 0) with_it.push_back(n);
        }
        problems.push_back("no uso el marco '" + clip(name) + "': " + bad[name] +
                           (with_it.empty() ? "" : ". Tampoco lo que cuelga de él: " + some(with_it)));
    }
    if (!lost.empty()) {
        std::vector<std::string_view> left;
        for (const auto& f : tree.frames) {
            if (lost.erase(f.name) != 0) left.push_back(f.name);
        }
        problems.push_back("no uso los marcos " + some(left) + ": cuelgan unos de otros en un ciclo, sin raíz");
    }
    std::vector<msgs::Frame> out;
    for (const auto& f : tree.frames) {
        if (good.contains(f.name)) out.push_back(f);
    }
    return out;
}

std::vector<msgs::TopicFrame> good_topics(const msgs::FrameTree& tree, const std::vector<msgs::Frame>& frames,
                                          std::vector<std::string>& problems) {
    Count times;
    std::set<std::string_view> there, told;
    std::map<std::string_view, std::string_view> moves;
    for (const auto& t : tree.topics) ++times[t.topic];
    for (const auto& f : frames) {
        there.insert(f.name);
        if (f.kind == msgs::FrameKind::TOPIC) moves[f.topic] = f.name;
    }
    std::vector<msgs::TopicFrame> good;
    for (const auto& t : tree.topics) {
        std::string problem = topic_problem(t.topic);
        if (problem.empty() && times[t.topic] > 1) problem = "está " + std::to_string(times[t.topic]) + " veces";
        if (problem.empty() && !there.contains(t.frame)) problem = "'" + clip(t.frame) + "' no está en el árbol";
        if (const auto it = moves.find(t.topic); problem.empty() && it != moves.end()) {
            problem = "ese topic mueve al marco '" + clip(it->second) + "'";
        }
        if (problem.empty()) {
            good.push_back(t);
        } else if (told.insert(t.topic).second) {
            problems.push_back("no uso el frame del topic '" + clip(t.topic) + "': " + problem);
        }
    }
    return good;
}

/// (Un número que no se usa, como el eje de un marco fijo, puede ser NaN.)
bool near(double a, double b, double tolerance) {
    return a == b || std::abs(a - b) <= tolerance || (std::isnan(a) && std::isnan(b));
}

bool same_frame(const msgs::Frame& a, const msgs::Frame& b) {
    const auto &t = a.translation, &u = b.translation, &x = a.axis, &y = b.axis;
    const auto &p = a.rotation, &q = b.rotation;
    return a.parent == b.parent && a.kind == b.kind && a.topic == b.topic && a.hold_ms == b.hold_ms && a.joint == b.joint &&
           a.joint_type == b.joint_type && near(t.x, u.x, 1e-9) && near(t.y, u.y, 1e-9) && near(t.z, u.z, 1e-9) &&
           near(p.x, q.x, 1e-6) && near(p.y, q.y, 1e-6) && near(p.z, q.z, 1e-6) && near(p.w, q.w, 1e-6) &&
           near(x.x, y.x, 1e-6) && near(x.y, y.y, 1e-6) && near(x.z, y.z, 1e-6);
}

/// ¿Las dos listas traen lo mismo, en cualquier orden? Los nombres no se repiten: ya se revisaron.
template <class T, class Name, class Same>
bool same_list(const std::vector<T>& a, const std::vector<T>& b, Name name, Same same) {
    if (a.size() != b.size()) return false;
    std::map<std::string_view, const T*> other;
    for (const T& x : b) other[name(x)] = &x;
    return std::all_of(a.begin(), a.end(), [&](const T& x) {
        const auto it = other.find(name(x));
        return it != other.end() && same(x, *it->second);
    });
}

}  // namespace

std::string topic_problem(const std::string& topic) {
    try {
        hub::check_topic(topic);
    } catch (const std::invalid_argument& e) {
        return clip(e.what(), 300);
    }
    // Los de Agmen (builtin_type de python/agmen/hub.py).
    const bool ours = topic == "/clock" || topic == "/frames" || topic == "/tf" || topic.starts_with("/mux/");
    return ours ? "'" + topic + "' es un topic de Agmen" : "";
}

CheckedTree checked_tree(wire::ByteView payload) {
    msgs::FrameTree tree;
    try {
        tree = decode(payload);
    } catch (const std::runtime_error& e) {   // wire::WireError
        throw BadTree("no se puede leer: " + clip(e.what(), 300) + ". ¿Lo publica otra versión de Agmen?");
    } catch (const std::invalid_argument& e) {   // schema::SchemaError
        throw BadTree("no se puede leer: " + clip(e.what(), 300) + ". ¿Lo publica otra versión de Agmen?");
    }
    return checked_tree(std::move(tree));
}

CheckedTree checked_tree(msgs::FrameTree received) {
    for (const auto& [what, size] : {std::pair{"marcos", received.frames.size()},
                                     std::pair{"grupos de articulaciones", received.joints.size()},
                                     std::pair{"topics", received.topics.size()}}) {
        if (size > kListMax) {
            throw BadTree("trae " + std::to_string(size) + " " + what + " y el máximo es " + std::to_string(kListMax));
        }
    }
    CheckedTree out;
    auto joints = good_groups(received, out.problems);
    auto frames = good_frames(received, joints, out.problems);
    auto topics = good_topics(received, frames, out.problems);
    if (out.problems.size() > kProblemsMax) {
        const std::string more = "y " + std::to_string(out.problems.size() - kProblemsMax) + " problemas más";
        out.problems.resize(kProblemsMax);
        out.problems.push_back(more);
    }
    out.tree = msgs::FrameTree{std::move(received.robot), std::move(received.profile), received.version,
                               std::move(frames), std::move(joints), std::move(topics)};
    return out;
}

bool same_tree(const msgs::FrameTree& a, const msgs::FrameTree& b) {
    const auto name = [](const auto& x) -> std::string_view { return x.name; };
    return same_list(a.frames, b.frames, name, same_frame) &&
           same_list(a.joints, b.joints, name, [](const auto& x, const auto& y) { return x == y; }) &&
           same_list(a.topics, b.topics, [](const auto& x) -> std::string_view { return x.topic; },
                     [](const auto& x, const auto& y) { return x.frame == y.frame; });
}

}  // namespace agmen::frames
