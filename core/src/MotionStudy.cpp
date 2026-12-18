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
        out.frames.push_back(std::move(frame));
    }
    return out;
}

Timeline posesTimeline(const std::vector<Joint>& joints, const std::vector<Pose>& poses, double fps) {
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
        for (const Joint& joint : core::jointsAt(joints, poses, frame.t)) {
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
    for (const Binding& b : s.bindings) {
        out << "bind|" << b.joint << "|" << b.element << "|" << b.quantity << "|" << num(b.scale) << "|" << num(b.offset) << "\n";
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
        }
    }
    if (!named) return std::nullopt;
    return s;
}

}  // namespace ctrl3d::core::study
