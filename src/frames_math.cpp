#include "frames_math.hpp"

#include <algorithm>
#include <cmath>
#include <set>
#include <utility>

#include "frames_text.hpp"

namespace agmen::frames {

namespace {

constexpr double kQuatTolerance = 1e-3;   // cuánto puede apartarse de 1 la longitud de un cuaternión (§3.7)

template <std::size_t N>
double length(const std::array<double, N>& v) {
    double sum = 0.0;
    for (const double x : v) sum += x * x;
    if (sum > 1e-200 && sum < 1e200) return std::sqrt(sum);
    double top = 0.0;   // muy grandes o muy chicos: sus cuadrados no caben (como math.hypot)
    for (const double x : v) top = std::max(top, std::abs(x));
    if (top == 0.0 || !std::isfinite(top)) return sum;
    sum = 0.0;
    for (const double x : v) sum += (x / top) * (x / top);
    return top * std::sqrt(sum);
}

template <std::size_t N>
bool finite(const std::array<double, N>& v) {
    return std::all_of(v.begin(), v.end(), [](double x) { return std::isfinite(x); });
}

template <std::size_t N>
std::array<double, N> to_unit(std::array<double, N> v) {
    double size = length(v);
    if (!(size > 1e-100 && size < 1e100)) {   // lo de siempre no entra aquí
        double top = 0.0;
        for (const double x : v) top = std::max(top, std::abs(x));
        if (!finite(v) || top == 0.0) {
            std::string shown;
            for (const double x : v) shown += (shown.empty() ? "(" : ", ") + text::number(x);
            throw BadSample(shown + ") no se puede llevar a longitud 1");
        }
        for (double& x : v) x /= top;
        size = length(v);
    }
    for (double& x : v) x /= size;
    return v;
}

Rotation multiply(const Rotation& a, const Rotation& b) {
    const auto [ax, ay, az, aw] = a;
    const auto [bx, by, bz, bw] = b;
    return {aw * bx + ax * bw + ay * bz - az * by, aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw, aw * bw - ax * bx - ay * by - az * bz};
}

}  // namespace

Vector unit(const Vector& v) { return to_unit(v); }
Rotation unit(const Rotation& v) { return to_unit(v); }

Vector rotate(const Rotation& q, const Vector& v) {
    const auto [x, y, z, w] = q;
    const double tx = 2 * (y * v[2] - z * v[1]), ty = 2 * (z * v[0] - x * v[2]), tz = 2 * (x * v[1] - y * v[0]);
    return {v[0] + w * tx + y * tz - z * ty, v[1] + w * ty + z * tx - x * tz, v[2] + w * tz + x * ty - y * tx};
}

Rigid compose(const Rigid& a, const Rigid& b) { return {apply(a, b.translation), multiply(a.rotation, b.rotation)}; }

Rigid inverse(const Rigid& t) {
    const auto [x, y, z, w] = t.rotation;
    const Rotation back{-x, -y, -z, w};
    const Vector p = rotate(back, t.translation);
    return {{-p[0], -p[1], -p[2]}, back};
}

Vector apply(const Rigid& t, const Vector& point) {
    const Vector p = rotate(t.rotation, point);
    return {t.translation[0] + p[0], t.translation[1] + p[1], t.translation[2] + p[2]};
}

Rotation slerp(const Rotation& a, const Rotation& b, double u) {
    double dot = 0.0;
    for (std::size_t i = 0; i < 4; ++i) dot += a[i] * b[i];
    const double sign = dot < 0.0 ? -1.0 : 1.0;   // q y −q son la misma rotación
    Rotation minus{}, plus{};
    for (std::size_t i = 0; i < 4; ++i) {
        minus[i] = sign * b[i] - a[i];
        plus[i] = sign * b[i] + a[i];
    }
    // El ángulo sale de la suma y la resta, no de un arco coseno: así no pierde cifras con dos giros casi iguales.
    const double angle = 2.0 * std::atan2(length(minus), length(plus));
    const double s = std::sin(angle);
    if (s < 1e-12) return a;   // el mismo giro
    const double ka = std::sin((1.0 - u) * angle) / s, kb = sign * std::sin(u * angle) / s;
    Rotation out{};
    for (std::size_t i = 0; i < 4; ++i) out[i] = ka * a[i] + kb * b[i];
    return unit(out);
}

double line(double a, double b, double u) {
    const double d = b - a;
    return std::isfinite(d) ? a + d * u : a * (1.0 - u) + b * u;   // la resta de dos muy grandes no cabe
}

Rigid interpolate(const Rigid& a, const Rigid& b, double u) {
    Rigid out;
    for (std::size_t i = 0; i < 3; ++i) out.translation[i] = line(a.translation[i], b.translation[i], u);
    out.rotation = slerp(a.rotation, b.rotation, u);
    return out;
}

Rigid rigid(const msgs::Vector3& translation, const msgs::Quaternion& rotation) {
    const Vector t{translation.x, translation.y, translation.z};
    const Rotation q{rotation.x, rotation.y, rotation.z, rotation.w};
    if (!finite(t) || !finite(q)) throw BadSample("trae NaN o infinito");
    const double size = length(q);
    if (std::abs(size - 1.0) > kQuatTolerance) {
        throw BadSample("su cuaternión mide " + text::general(size) + " y una rotación mide 1");
    }
    return {t, unit(q)};
}

Step::Step(const msgs::Frame& frame) : kind(frame.kind), joint_type(frame.joint_type) {
    if (kind == msgs::FrameKind::TOPIC) return;
    fixed = rigid(frame.translation, frame.rotation);
    if (kind == msgs::FrameKind::JOINT) axis = unit(Vector{frame.axis.x, frame.axis.y, frame.axis.z});
}

Rigid Step::moved_by(double position) const {
    Rigid motion;
    if (joint_type == msgs::JointType::PRISMATIC) {
        for (std::size_t i = 0; i < 3; ++i) motion.translation[i] = axis[i] * position;
    } else {
        const double s = std::sin(position / 2);
        motion.rotation = {axis[0] * s, axis[1] * s, axis[2] * s, std::cos(position / 2)};
    }
    return compose(fixed, motion);
}

// --- El árbol ---------------------------------------------------------------------------------------------------

std::vector<std::string> Path::topics() const {
    std::vector<std::string> out;
    std::set<std::string_view> seen;
    for (const auto& [frame, topic] : sources) {
        if (seen.insert(topic).second) out.push_back(topic);
    }
    return out;
}

Tree::Tree(msgs::FrameTree message) : message_(std::move(message)) {
    for (const auto& f : message_.frames) frames_[f.name] = &f;
    for (const auto& g : message_.joints) {
        for (std::size_t i = 0; i < g.names.size(); ++i) joints_[g.names[i]] = {&g, i};
    }
}

const Tree::Joint* Tree::joint(std::string_view name) const {
    const auto it = joints_.find(name);
    return it == joints_.end() ? nullptr : &it->second;
}

const msgs::Frame& Tree::find(std::string_view name) const {
    if (const auto it = frames_.find(name); it != frames_.end()) return *it->second;
    const std::string near = meant(name);
    throw FrameError("UNKNOWN_FRAME", "'" + text::show(name) + "' no está en /frames. " + (near.empty() ? names() : near));
}

std::string Tree::meant(std::string_view name, const std::vector<std::string>& others) const {
    std::vector<std::string_view> all;
    for (const auto& f : message_.frames) all.push_back(f.name);
    all.insert(all.end(), others.begin(), others.end());
    const std::string near = text::similar(name, all);
    return near.empty() ? near : text::meant(name, near);
}

std::string Tree::names() const {
    if (message_.frames.empty()) return "Ese árbol no tiene ningún marco";
    std::vector<std::string> shown;
    for (std::size_t i = 0; i < std::min<std::size_t>(9, message_.frames.size()); ++i) shown.push_back(text::show(message_.frames[i].name));
    shown.resize(message_.frames.size());   // los que pasan de 8 solo se cuentan
    return "Marcos: " + text::some(shown, 8);
}

std::vector<const msgs::Frame*> Tree::ancestry(std::string_view name) const {
    std::vector<const msgs::Frame*> out{&find(name)};
    std::set<std::string_view> seen{out.back()->name};
    while (!out.back()->parent.empty()) {
        const std::string& parent = out.back()->parent;
        const auto it = frames_.find(parent);
        if (it == frames_.end() || !seen.insert(parent).second) {
            throw FrameError("NO_PATH", "el árbol de /frames está mal armado: '" + text::show(out.back()->name) + "' " +
                                            (it == frames_.end() ? "cuelga de '" + text::show(parent) + "', que no está"
                                                                 : "cuelga de sí mismo (un ciclo)") +
                                            ". Revisa a quien lo publica");
        }
        out.push_back(it->second);
    }
    return out;
}

std::string Tree::topic_of(const msgs::Frame& frame) const {
    if (frame.kind == msgs::FrameKind::TOPIC) return frame.topic;
    const Joint* joint = this->joint(frame.joint);
    if (joint == nullptr || joint->group->state.empty()) {
        throw FrameError("NO_DATA", "nadie dice dónde está la articulación '" + text::show(frame.joint) +
                                        "', de donde sale '" + text::show(frame.name) + "': " +
                                        (joint != nullptr ? "[[joints]] '" + text::show(joint->group->name) + "' no tiene state"
                                                          : "no está en ningún [[joints]]"));
    }
    return joint->group->state;
}

Path Tree::path(std::string_view source, std::string_view target) const {
    auto ups = ancestry(source), downs = ancestry(target);
    return between(source, target, std::move(ups), std::move(downs));
}

Path Tree::between(std::string_view source, std::string_view target, std::vector<const msgs::Frame*> ups,
                   std::vector<const msgs::Frame*> downs) const {
    Path out;
    if (ups.back() != downs.back()) {
        const std::string a = text::show(ups.back()->name), b = text::show(downs.back()->name);
        // Cómo unirlas en robot.toml. De las dos, cuelga la que no es la de afuera (map, luego odom, luego world).
        const auto outer = [](std::string_view n) { return n == "map" ? 0 : n == "odom" ? 1 : n == "world" ? 2 : 3; };
        const bool swap = outer(b) < outer(a);
        throw FrameError("NO_PATH", "'" + text::show(source) + "' y '" + text::show(target) +
                                        "' no están en el mismo árbol: uno llega a la raíz '" + a + "' y el otro a '" + b +
                                        "'. Para unirlas, dile a robot.toml de dónde cuelga una: [[frame]] con name = \"" +
                                        (swap ? a : b) + "\", parent = \"" + (swap ? b : a) +
                                        "\" y topic = \"/…\" si se mueve, o xyz si no");
    }
    while (ups.size() > 1 && downs.size() > 1 && ups[ups.size() - 2] == downs[downs.size() - 2]) {
        ups.pop_back();
        downs.pop_back();
    }
    ups.pop_back();
    downs.pop_back();
    out.up = std::move(ups);
    out.down = std::move(downs);
    for (const auto* list : {&out.up, &out.down}) {
        for (const msgs::Frame* f : *list) {
            if (f->kind != msgs::FrameKind::FIXED) out.sources.emplace_back(f, topic_of(*f));
        }
    }
    return out;
}

}  // namespace agmen::frames
