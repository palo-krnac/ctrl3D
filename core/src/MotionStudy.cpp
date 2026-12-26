// A motion study: the joints of an assembly driven over time by a drive train's move, or through
// its poses, as frames.

#include "ctrl3d/core/MotionStudy.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <sstream>

namespace ctrl3d::core::study {

namespace {

std::string num(double v) {
    char buffer[40];
    std::snprintf(buffer, sizeof buffer, "%.9g", v);
    return buffer;
}

std::vector<std::string> split(const std::string& text, char by) {
    std::vector<std::string> out;
    std::istringstream in(text);
    for (std::string part; std::getline(in, part, by);) out.push_back(part);
    if (!text.empty() && text.back() == by) out.push_back(std::string());
    return out;
}

}  // namespace

namespace {
using V3 = std::array<double, 3>;
V3 sub3(const V3& a, const V3& b) { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }
V3 add3(const V3& a, const V3& b) { return {a[0] + b[0], a[1] + b[1], a[2] + b[2]}; }
V3 mul3(const V3& a, double k) { return {a[0] * k, a[1] * k, a[2] * k}; }
double dot3(const V3& a, const V3& b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
V3 cross3(const V3& a, const V3& b) { return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]}; }
V3 unit3(const V3& a) {
    const double l = std::sqrt(dot3(a, a));
    return l > 1e-12 ? mul3(a, 1.0 / l) : V3{0, 0, 1};
}
// The loop's own directions: u from a to b, v out of the top side, n its axis.
void beltFrame(const Belt& b, V3& u, V3& v, V3& n, double& straight) {
    n = unit3(b.normal);
    V3 ab = sub3(b.b, b.a);
    ab = sub3(ab, mul3(n, dot3(ab, n)));  // in the loop's plane
    straight = std::sqrt(dot3(ab, ab));
    u = unit3(ab);
    v = cross3(n, u);
}
// Turning about an axis through a point by an angle (radians).
Transform turnAbout(const V3& point, const V3& axis, double angle) {
    const V3 k = unit3(axis);
    const double c = std::cos(angle), s = std::sin(angle), t = 1 - c;
    Transform r;
    r.m[0] = t * k[0] * k[0] + c, r.m[1] = t * k[0] * k[1] - s * k[2], r.m[2] = t * k[0] * k[2] + s * k[1];
    r.m[4] = t * k[0] * k[1] + s * k[2], r.m[5] = t * k[1] * k[1] + c, r.m[6] = t * k[1] * k[2] - s * k[0];
    r.m[8] = t * k[0] * k[2] - s * k[1], r.m[9] = t * k[1] * k[2] + s * k[0], r.m[10] = t * k[2] * k[2] + c;
    return Transform::translation(point[0], point[1], point[2]) * r * Transform::translation(-point[0], -point[1], -point[2]);
}
// Scaling across an axis by k (along it, none).
Transform scaleAcross(const V3& point, const V3& axis, double k) {
    const V3 d = unit3(axis);
    Transform m;
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) m.m[static_cast<std::size_t>(i * 4 + j)] = (i == j ? k : 0.0) + (1.0 - k) * d[static_cast<std::size_t>(i)] * d[static_cast<std::size_t>(j)];
    }
    return Transform::translation(point[0], point[1], point[2]) * m * Transform::translation(-point[0], -point[1], -point[2]);
}
}  // namespace

double beltLength(const Belt& b) {
    V3 u, v, n;
    double straight = 0.0;
    beltFrame(b, u, v, n, straight);
    return 2.0 * straight + 2.0 * 3.14159265358979323846 * b.radius;
}

std::array<double, 3> beltPoint(const Belt& b, double s, double* turn) {
    V3 u, v, n;
    double L0 = 0.0;
    beltFrame(b, u, v, n, L0);
    const double pi = 3.14159265358979323846, r = b.radius, arc = pi * r;
    const double total = 2.0 * L0 + 2.0 * arc;
    s = std::fmod(s, total);
    if (s < 0) s += total;
    V3 p;
    double angle = 0.0;
    if (s < L0) {  // the top, a to b
        p = add3(add3(b.a, mul3(u, s)), mul3(v, r));
        angle = 0.0;
    } else if (s < L0 + arc) {  // round b
        const double phi = (s - L0) / std::max(r, 1e-9);
        p = add3(b.a, add3(mul3(u, L0), add3(mul3(v, r * std::cos(phi)), mul3(u, r * std::sin(phi)))));
        angle = phi;
    } else if (s < 2 * L0 + arc) {  // the bottom, b to a
        p = add3(add3(b.a, mul3(u, L0 - (s - L0 - arc))), mul3(v, -r));
        angle = pi;
    } else {  // round a
        const double psi = (s - 2 * L0 - arc) / std::max(r, 1e-9);
        p = add3(b.a, add3(mul3(v, -r * std::cos(psi)), mul3(u, -r * std::sin(psi))));
        angle = pi + psi;
    }
    if (turn) *turn = angle;
    return p;
}

double beltPlace(const Belt& b, const std::array<double, 3>& point) {
    const double total = beltLength(b);
    double best = 0.0, bestD = 1e300;
    const int n = 2000;
    for (int i = 0; i < n; ++i) {
        const double s = total * i / n;
        const V3 d = sub3(beltPoint(b, s), point);
        const double dd = dot3(d, d);
        if (dd < bestD) bestD = dd, best = s;
    }
    // Refined round the best.
    const double step = total / n;
    for (int i = -50; i <= 50; ++i) {
        const double s = best + step * i / 50.0;
        const V3 d = sub3(beltPoint(b, s), point);
        const double dd = dot3(d, d);
        if (dd < bestD) bestD = dd, best = s;
    }
    return std::fmod(best + total, total);
}

Timeline timeline(const Study& study, const motion::Model& model) {
    Timeline out;
    const double fps = std::clamp(study.fps, 1.0, 240.0);
    const motion::Sizing sized = motion::size(model, study.profile, std::min(0.001, 0.25 / fps));
    if (!sized.problems.empty()) {
        out.problems = sized.problems;
        return out;
    }
    out.warnings = sized.warnings;
    out.element = sized.element;
    out.linear = sized.linear;
    const auto& s = sized.samples;
    if (s.empty()) {
        out.problems.push_back("the move has no samples");
        return out;
    }
    out.duration = s.back().t;
    // The motor's turning so far, in revolutions, at each sample.
    std::vector<double> turned(s.size(), 0.0);
    for (std::size_t i = 1; i < s.size(); ++i) {
        turned[i] = turned[i - 1] + (s[i - 1].motorSpeed + s[i].motorSpeed) / 2.0 / 60.0 * (s[i].t - s[i - 1].t);
    }
    // Each element's ratios to the motor, at its nominal speed.
    std::map<std::string, std::pair<const motion::Element*, std::size_t>> byTag;
    for (std::size_t i = 0; i < model.elements.size(); ++i) byTag[model.elements[i].tag] = {&model.elements[i], i};
    const motion::Result nominal = motion::solve(model);
    double nMotor = 0.0;
    for (std::size_t i = 0; i < model.elements.size() && i < nominal.elements.size(); ++i) {
        if (model.elements[i].type == motion::ElementType::Motor) {
            nMotor = nominal.elements[i].out.speed;
            break;
        }
    }
    for (const Binding& b : study.bindings) {
        if (!byTag.count(b.element)) out.warnings.push_back("no element " + b.element + " in the drive train");
    }
    // A bound element's quantity from the samples: its travel (mm) or turning (degrees).
    const auto quantity = [&](const Binding& b, std::size_t i) -> double {
        const auto found = byTag.find(b.element);
        if (found == byTag.end() || nMotor == 0.0) return 0.0;
        const std::size_t k = found->second.second;
        if (b.element == sized.element && b.quantity == "position") return sized.linear ? s[i].position : s[i].position * 360.0;
        const motion::AxisState& state = b.quantity == "angle" ? nominal.elements[k].in : nominal.elements[k].out;
        const double r = state.speed / nMotor;
        if (model.elements[k].type == motion::ElementType::Motor && b.quantity == "angle") return turned[i] * 360.0;
        return state.linear ? r * turned[i] * 60.0 * 1000.0 : r * turned[i] * 360.0;
    };
    const int count = static_cast<int>(std::floor(out.duration * fps + 1e-9)) + 1;
    std::size_t j = 0;
    for (int f = 0; f < count; ++f) {
        const double t = std::min(out.duration, f / fps);
        while (j + 1 < s.size() && s[j + 1].t < t) ++j;
        const std::size_t k = std::min(j + 1, s.size() - 1);
        const double span = s[k].t - s[j].t, w = span > 1e-12 ? std::clamp((t - s[j].t) / span, 0.0, 1.0) : 0.0;
        const auto mix = [&](double a, double b) { return a + (b - a) * w; };
        Frame frame;
        frame.t = t;
        frame.position = mix(s[j].position, s[k].position);
        frame.speed = mix(s[j].speed, s[k].speed);
        frame.motorSpeed = mix(s[j].motorSpeed, s[k].motorSpeed);
        frame.motorTorque = mix(s[j].motorTorque, s[k].motorTorque);
        frame.motorPower = mix(s[j].motorPower, s[k].motorPower);
        frame.diameter = mix(s[j].diameter, s[k].diameter);
        frame.tension = mix(s[j].tension, s[k].tension);
        for (const Binding& b : study.bindings) frame.values.push_back({b.joint, b.offset + b.scale * mix(quantity(b, j), quantity(b, k))});
        // A growing roll, scaled across its axis to the winder's diameter.
        for (const Roll& r : study.rolls) {
            if (frame.diameter > 0.0 && r.diameter > 0.0) frame.moved.push_back({r.component, scaleAcross(r.point, r.direction, frame.diameter / r.diameter)});
        }
        // A running belt's marks, carried round its loop.
        for (const Belt& belt : study.belts) {
            Binding along;
            along.element = belt.element;
            const double ds = belt.scale * mix(quantity(along, j), quantity(along, k));
            const V3 axis = mul3(unit3(belt.normal), -1.0);
            for (const auto& [mark, s0] : belt.marks) {
                double t0 = 0.0, t1 = 0.0;
                const V3 p0 = beltPoint(belt, s0, &t0), p1 = beltPoint(belt, s0 + ds, &t1);
                // Turned at its place as drawn, then moved to where it is now.
                const Transform turned = turnAbout(p0, axis, t1 - t0);
                frame.moved.push_back({mark, Transform::translation(p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]) * turned});
            }
        }
        out.frames.push_back(std::move(frame));
    }
    return out;
}

Timeline posesTimeline(const std::vector<Joint>& joints, const std::vector<Pose>& poses, double fps, const std::vector<Component>* components) {
    Timeline out;
    fps = std::clamp(fps, 1.0, 240.0);
    if (poses.size() < 2) {
        out.problems.push_back("a motion through poses needs two poses at least");
        return out;
    }
    out.duration = motionSeconds(poses);
    const int count = static_cast<int>(std::floor(out.duration * fps + 1e-9)) + 1;
    for (int f = 0; f < count; ++f) {
        Frame frame;
        frame.t = std::min(out.duration, f / fps);
        for (const Joint& joint : core::jointsAt(joints, poses, frame.t, components)) {
            if (joint.driver == 0) frame.values.push_back({joint.id, joint.value});  // the driven ones follow
        }
        out.frames.push_back(std::move(frame));
    }
    return out;
}

std::vector<Joint> jointsAt(const std::vector<Joint>& joints, const Frame& frame) {
    std::vector<Joint> out = joints;
    for (const auto& [id, value] : frame.values) {
        for (const Joint& joint : out) {
            if (joint.id == id) {
                driveJoint(out, id, value);
                break;
            }
        }
    }
    resolveDrivenJoints(out);
    return out;
}

std::vector<Component> componentsAt(const std::vector<Component>& components, const std::vector<Joint>& joints, const Frame& frame) {
    std::vector<Component> out = components;
    applyJoints(out, jointsAt(joints, frame));
    for (const Carry& c : frame.carried) {
        const Component* holder = nullptr;
        for (const auto& x : out) {
            if (x.id == c.holder) holder = &x;
        }
        if (!holder && c.holder != 0) continue;
        const Transform placed = holder ? holder->placement * c.offset : c.offset;  // no holder: put down there
        for (auto& x : out) {
            if (x.id == c.part) x.placement = placed;
        }
    }
    for (const auto& [id, move] : frame.moved) {
        for (auto& x : out) {
            if (x.id == id) x.placement = move * x.placement;
        }
    }
    for (ComponentId id : frame.hidden) {
        for (auto& x : out) {
            if (x.id == id) x.hidden = true;
        }
    }
    return out;
}

void putAwayHidden(std::vector<Component>& now, const std::vector<Component>& original) {
    for (std::size_t i = 0; i < now.size() && i < original.size(); ++i) {
        if (now[i].hidden && !original[i].hidden) now[i].placement = Transform::translation(0, -1.0e7, 0) * now[i].placement;
    }
}

std::size_t frameAt(const Timeline& timeline, double t) {
    if (timeline.frames.empty()) return 0;
    std::size_t i = 0;
    while (i + 1 < timeline.frames.size() && timeline.frames[i + 1].t <= t + 1e-9) ++i;
    return i;
}

std::string studyText(const Study& s) {
    const motion::MoveProfile& p = s.profile;
    std::ostringstream out;
    out << "study|" << s.name << "\ndrive|" << s.drive << "\nprofile|" << p.element << "|" << num(p.distance) << "|" << num(p.speed) << "|"
        << num(p.accel) << "|" << num(p.ramp) << "|" << num(p.jerk) << "|" << num(p.dwell) << "|" << (p.back ? 1 : 0) << "|" << p.cycles << "|"
        << num(p.run) << "\nfps|" << num(s.fps) << "\n";
    if (!s.program.empty()) out << "program|" << s.program << "\n";
    if (!s.gcode.empty()) out << "gcode|" << s.gcode << "\n";
    for (const Binding& b : s.bindings) {
        out << "bind|" << b.joint << "|" << b.element << "|" << b.quantity << "|" << num(b.scale) << "|" << num(b.offset) << "\n";
    }
    for (const Roll& r : s.rolls) {
        out << "roll|" << r.component << "|" << num(r.point[0]) << " " << num(r.point[1]) << " " << num(r.point[2]) << "|" << num(r.direction[0]) << " "
            << num(r.direction[1]) << " " << num(r.direction[2]) << "|" << num(r.diameter) << "\n";
    }
    for (const Belt& b : s.belts) {
        out << "belt|" << b.element << "|" << num(b.a[0]) << " " << num(b.a[1]) << " " << num(b.a[2]) << "|" << num(b.b[0]) << " " << num(b.b[1]) << " "
            << num(b.b[2]) << "|" << num(b.normal[0]) << " " << num(b.normal[1]) << " " << num(b.normal[2]) << "|" << num(b.radius) << "|" << num(b.scale) << "|";
        for (std::size_t i = 0; i < b.marks.size(); ++i) out << (i ? " " : "") << b.marks[i].first << ":" << num(b.marks[i].second);
        out << "\n";
    }
    return out.str();
}

std::optional<Study> studyFromText(const std::string& text) {
    Study s;
    bool named = false;
    std::istringstream in(text);
    for (std::string line; std::getline(in, line);) {
        const auto f = split(line, '|');
        if (f.empty()) continue;
        const auto d = [&](std::size_t i) { return i < f.size() ? std::atof(f[i].c_str()) : 0.0; };
        if (f[0] == "study" && f.size() >= 2) s.name = f[1], named = true;
        else if (f[0] == "drive" && f.size() >= 2) s.drive = f[1];
        else if (f[0] == "fps") s.fps = d(1);
        else if (f[0] == "program" && f.size() >= 2) s.program = f[1];
        else if (f[0] == "gcode" && f.size() >= 2) s.gcode = f[1];
        else if (f[0] == "profile" && f.size() >= 11) {
            motion::MoveProfile& p = s.profile;
            p.element = f[1];
            p.distance = d(2), p.speed = d(3), p.accel = d(4), p.ramp = d(5), p.jerk = d(6), p.dwell = d(7);
            p.back = f[8] == "1";
            p.cycles = std::max(1, std::atoi(f[9].c_str()));
            p.run = d(10);
        } else if (f[0] == "bind" && f.size() >= 6) {
            Binding b;
            b.joint = static_cast<JointId>(std::strtoull(f[1].c_str(), nullptr, 10));
            b.element = f[2];
            b.quantity = f[3] == "angle" ? "angle" : "position";
            b.scale = d(4);
            b.offset = d(5);
            s.bindings.push_back(b);
        } else if (f[0] == "roll" && f.size() >= 5) {
            Roll r;
            r.component = static_cast<ComponentId>(std::strtoull(f[1].c_str(), nullptr, 10));
            std::istringstream p(f[2]), dd(f[3]);
            p >> r.point[0] >> r.point[1] >> r.point[2];
            dd >> r.direction[0] >> r.direction[1] >> r.direction[2];
            r.diameter = d(4);
            s.rolls.push_back(r);
        } else if (f[0] == "belt" && f.size() >= 8) {
            Belt b;
            b.element = f[1];
            std::istringstream pa(f[2]), pb(f[3]), pn(f[4]);
            pa >> b.a[0] >> b.a[1] >> b.a[2];
            pb >> b.b[0] >> b.b[1] >> b.b[2];
            pn >> b.normal[0] >> b.normal[1] >> b.normal[2];
            b.radius = d(5);
            b.scale = d(6);
            std::istringstream marks(f[7]);
            for (std::string m; marks >> m;) {
                const auto colon = m.find(':');
                if (colon == std::string::npos) continue;
                b.marks.push_back({static_cast<ComponentId>(std::strtoull(m.substr(0, colon).c_str(), nullptr, 10)), std::atof(m.c_str() + colon + 1)});
            }
            s.belts.push_back(b);
        }
    }
    if (!named) return std::nullopt;
    return s;
}

}  // namespace ctrl3d::core::study
