// The motion through an assembly's poses: where every joint is at a moment, how fast it gets, and
// what editing its timeline does to the poses.
#include <algorithm>
#include <cmath>
#include <map>

#include "ctrl3d/core/Assembly.h"

namespace ctrl3d::core {

namespace {

constexpr double kPi = 3.14159265358979323846;

double wayOf(const Pose& pose) { return std::max(pose.seconds, 0.0); }
double holdOf(const Pose& pose) { return std::max(pose.hold, 0.0); }
double within(const Joint& joint, double value) {
    return std::clamp(value, std::min(joint.low, joint.high), std::max(joint.low, joint.high));
}

// A joint's value at one pose, from when it is reached to when it is left.
struct Key {
    double in = 0.0, out = 0.0, value = 0.0;
    Pose::Arrive arrive = Pose::Arrive::Stop;
};

std::vector<Key> keysOf(const Joint& joint, const std::vector<Pose>& poses, const std::vector<double>& times) {
    std::vector<Key> keys;
    for (std::size_t i = 0; i < poses.size(); ++i) {
        for (const auto& [id, value] : poses[i].values) {
            if (id == joint.id) {
                keys.push_back({times[i], times[i] + holdOf(poses[i]), within(joint, value), poses[i].arrive});
                break;
            }
        }
    }
    return keys;
}

// The speed a key is run through with: none where the motion stops or turns back, otherwise between
// the speeds before and after it, so that the value never overshoots.
double speedThrough(const std::vector<Key>& keys, std::size_t i) {
    if (i == 0 || i + 1 >= keys.size() || keys[i].arrive != Pose::Arrive::Through || keys[i].out > keys[i].in) return 0.0;
    const double h0 = keys[i].in - keys[i - 1].out, h1 = keys[i + 1].in - keys[i].out;
    if (h0 <= 0.0 || h1 <= 0.0) return 0.0;
    const double d0 = (keys[i].value - keys[i - 1].value) / h0, d1 = (keys[i + 1].value - keys[i].value) / h1;
    if (d0 * d1 <= 0.0) return 0.0;
    if (keys[i + 1].arrive == Pose::Arrive::Even) return std::copysign(std::min(std::abs(d1), 3.0 * std::abs(d0)), d1);
    const double w0 = 2.0 * h1 + h0, w1 = h1 + 2.0 * h0;
    return (w0 + w1) / (w0 / d0 + w1 / d1);
}

double hermite(double a, double b, double va, double vb, double span, double part) {
    const double p2 = part * part, p3 = p2 * part;
    return a * (2.0 * p3 - 3.0 * p2 + 1.0) + va * span * (p3 - 2.0 * p2 + part) + b * (3.0 * p2 - 2.0 * p3) + vb * span * (p3 - p2);
}

double valueAt(const std::vector<Key>& keys, double time) {
    if (time <= keys.front().out) return keys.front().value;
    for (std::size_t i = 1; i < keys.size(); ++i) {
        if (time >= keys[i].in) {
            if (time <= keys[i].out) return keys[i].value;
            continue;
        }
        const Key& from = keys[i - 1];
        const Key& to = keys[i];
        const double span = to.in - from.out;
        const double part = span > 0.0 ? std::clamp((time - from.out) / span, 0.0, 1.0) : 1.0;
        if (to.arrive == Pose::Arrive::Even) return from.value + (to.value - from.value) * part;
        return hermite(from.value, to.value, speedThrough(keys, i - 1), speedThrough(keys, i), span, part);
    }
    return keys.back().value;
}

// Every joint by itself.
std::vector<Joint> eachAt(const std::vector<Joint>& joints, const std::vector<Pose>& poses, const std::vector<double>& times, double time) {
    std::vector<Joint> result = joints;
    for (Joint& joint : result) {
        const std::vector<Key> keys = keysOf(joint, poses, times);
        if (!keys.empty()) joint.value = within(joint, valueAt(keys, time));
    }
    resolveDrivenJoints(result);
    return result;
}

// Between two frames: the place in a straight line, the directions turning evenly.
Transform between(const Transform& a, const Transform& b, double part) {
    const Transform step = a.inverse() * b;
    const auto& m = step.m;
    const double x = m[9] - m[6], y = m[2] - m[8], z = m[4] - m[1];
    const double sine = std::sqrt(x * x + y * y + z * z) / 2.0, cosine = (m[0] + m[5] + m[10] - 1.0) / 2.0;
    const double angle = std::atan2(sine, cosine);
    Transform turn;
    if (sine > 1e-9) {
        turn = Transform::rotation(x, y, z, angle * part);
    } else if (cosine < 0.0) {
        const std::array<double, 3> d{m[0], m[5], m[10]};
        const std::size_t k = static_cast<std::size_t>(std::max_element(d.begin(), d.end()) - d.begin());
        std::array<double, 3> axis{m[k], m[4 + k], m[8 + k]};
        axis[k] += 1.0;
        turn = Transform::rotation(axis[0], axis[1], axis[2], kPi * part);
    }
    Transform out = Transform{{a.m[0], a.m[1], a.m[2], 0, a.m[4], a.m[5], a.m[6], 0, a.m[8], a.m[9], a.m[10], 0}} * turn;
    for (const std::size_t i : {std::size_t{3}, std::size_t{7}, std::size_t{11}}) out.m[i] = a.m[i] + (b.m[i] - a.m[i]) * part;
    return out;
}

std::vector<Joint> stand(const std::vector<Joint>& joints, const std::vector<Pose>& poses, const std::vector<double>& times, double time,
                         const std::vector<Component>* components, ReachResult* left) {
    std::vector<Joint> result = eachAt(joints, poses, times, time);
    if (left != nullptr) *left = ReachResult{0.0, 0.0, true};
    if (components == nullptr) return result;
    std::size_t to = 1;
    while (to < poses.size() && time >= times[to]) ++to;
    if (to >= poses.size() || !poses[to].straight || poses[to].tip == 0) return result;
    const double start = times[to - 1] + holdOf(poses[to - 1]), span = times[to] - start;
    if (time <= start || span <= 0.0) return result;
    const Pose& pose = poses[to];
    const Transform a = carriedFrame(eachAt(joints, poses, times, start), *components, pose.tip, pose.tool);
    const Transform b = carriedFrame(eachAt(joints, poses, times, times[to]), *components, pose.tip, pose.tool);
    double part = (time - start) / span;
    if (pose.arrive != Pose::Arrive::Even) {
        const bool runsIn = to >= 2 && poses[to - 1].arrive == Pose::Arrive::Through && holdOf(poses[to - 1]) <= 0.0;
        const bool runsOut = to + 1 < poses.size() && pose.arrive == Pose::Arrive::Through && holdOf(pose) <= 0.0;
        part = hermite(0.0, 1.0, runsIn ? 1.0 / span : 0.0, runsOut ? 1.0 / span : 0.0, span, part);
    }
    ReachOptions options;
    options.elsewhere = false;
    options.tolerance = 0.001;
    options.angleTolerance = 0.001;
    const ReachResult r = reachFrame(result, *components, pose.tip, pose.tool, between(a, b, part), options);
    if (left != nullptr) *left = r;
    return result;
}

}  // namespace

ReachResult reachStraight(std::vector<Joint>& joints, const std::vector<Component>& components, ComponentId tip, const Transform& tool,
                          const Transform& target) {
    const Transform start = carriedFrame(joints, components, tip, tool);
    ReachOptions options;
    options.elsewhere = false;
    options.tolerance = 0.001;
    options.angleTolerance = 0.001;
    constexpr int kSteps = 100;
    for (int k = 1; k <= kSteps; ++k) {
        std::vector<Joint> next = joints;
        const ReachResult step = reachFrame(next, components, tip, tool, k == kSteps ? target : between(start, target, static_cast<double>(k) / kSteps), options);
        double turned = 0.0;
        for (std::size_t i = 0; i < next.size(); ++i) {
            if (next[i].type == Joint::Type::Revolute) turned = std::max(turned, std::abs(next[i].value - joints[i].value));
        }
        // Off the line, or a joint whirled round where the arm loses a direction.
        if (step.distance > 0.01 || step.angle > 0.01 || turned > 45.0) {
            ReachResult left = reachFrame(next = joints, components, tip, tool, target, ReachOptions{.rounds = 0, .elsewhere = false});
            left.reached = false;
            return left;
        }
        joints = std::move(next);
    }
    return {0.0, 0.0, true};
}

const char* toString(Pose::Arrive arrive) {
    switch (arrive) {
        case Pose::Arrive::Through: return "through";
        case Pose::Arrive::Even: return "even";
        case Pose::Arrive::Stop: break;
    }
    return "stop";
}

bool arriveFromString(const std::string& text, Pose::Arrive& arrive) {
    for (const Pose::Arrive each : {Pose::Arrive::Stop, Pose::Arrive::Through, Pose::Arrive::Even}) {
        if (text == toString(each)) {
            arrive = each;
            return true;
        }
    }
    return false;
}

double motionSeconds(const std::vector<Pose>& poses) {
    double total = 0.0;
    for (std::size_t i = 0; i < poses.size(); ++i) total += (i > 0 ? wayOf(poses[i]) : 0.0) + holdOf(poses[i]);
    return total;
}

std::vector<double> poseTimes(const std::vector<Pose>& poses) {
    std::vector<double> times;
    double at = 0.0;
    for (std::size_t i = 0; i < poses.size(); ++i) {
        if (i > 0) at += wayOf(poses[i]);
        times.push_back(at);
        at += holdOf(poses[i]);
    }
    return times;
}

std::vector<Joint> jointsInPose(const std::vector<Joint>& joints, const Pose& pose) {
    std::vector<Joint> result = joints;
    for (Joint& joint : result) {
        for (const auto& [id, value] : pose.values) {
            if (id == joint.id) joint.value = within(joint, value);
        }
    }
    return result;
}

std::vector<Joint> jointsAt(const std::vector<Joint>& joints, const std::vector<Pose>& poses, double time,
                            const std::vector<Component>* components) {
    if (poses.empty()) return joints;
    return stand(joints, poses, poseTimes(poses), time, components, nullptr);
}

namespace {

// The motion walked through way by way: 'see' gets the pose it goes to, the moment, the joints then
// and what a straight way leaves.
template <typename See>
void walk(const std::vector<Joint>& joints, const std::vector<Pose>& poses, const std::vector<Component>& components, See see) {
    const std::vector<double> times = poseTimes(poses);
    for (std::size_t i = 1; i < poses.size(); ++i) {
        const double start = times[i - 1] + holdOf(poses[i - 1]), span = times[i] - start;
        if (span <= 0.0) continue;
        constexpr int kSteps = 100;
        for (int k = 0; k <= kSteps; ++k) {
            const double time = k == kSteps ? times[i] : start + span * k / kSteps;
            ReachResult left;
            const std::vector<Joint> now = stand(joints, poses, times, time, &components, &left);
            see(i, k, span / kSteps, time, now, left);
        }
    }
}

}  // namespace

MotionReport checkMotion(const std::vector<Joint>& joints, const std::vector<Pose>& poses, const std::vector<Component>& components) {
    MotionReport report;
    report.seconds = motionSeconds(poses);
    for (const Joint& joint : joints) report.peaks.push_back({joint.id, 0.0, 0.0, false});
    std::vector<Joint> before;
    std::map<PoseId, MotionReport::Stray> strays;
    walk(joints, poses, components, [&](std::size_t to, int k, double step, double time, const std::vector<Joint>& now, const ReachResult& left) {
        for (std::size_t j = 0; k > 0 && j < now.size(); ++j) {
            const double speed = std::abs(now[j].value - before[j].value) / step;
            if (speed > report.peaks[j].speed * (1.0 + 1e-9)) {
                report.peaks[j].speed = speed;
                report.peaks[j].time = time - step / 2.0;
            }
        }
        before = now;
        if (left.distance > 0.05 || left.angle > 0.05) {
            MotionReport::Stray& worst = strays[poses[to].id];
            if (left.distance + left.angle > worst.distance + worst.angle) worst = {poses[to].id, time, left.distance, left.angle};
        }
    });
    for (std::size_t j = 0; j < joints.size(); ++j) report.peaks[j].over = joints[j].speed > 0.0 && report.peaks[j].speed > joints[j].speed * 1.001;
    for (const Pose& pose : poses) {
        if (const auto found = strays.find(pose.id); found != strays.end()) report.strays.push_back(found->second);
    }
    return report;
}

std::vector<Pose> fitPoseTimes(const std::vector<Joint>& joints, std::vector<Pose> poses, const std::vector<Component>& components) {
    // Ways run through without a stop share their speed with their neighbours: a few rounds settle it.
    for (int round = 0; round < 8; ++round) {
        std::vector<double> most(poses.size(), 0.0);
        std::vector<Joint> before;
        walk(joints, poses, components, [&](std::size_t to, int k, double step, double, const std::vector<Joint>& now, const ReachResult&) {
            for (std::size_t j = 0; k > 0 && j < now.size(); ++j) {
                if (joints[j].speed > 0.0) most[to] = std::max(most[to], std::abs(now[j].value - before[j].value) / step / joints[j].speed);
            }
            before = now;
        });
        bool changed = false;
        for (std::size_t i = 1; i < poses.size(); ++i) {
            if (most[i] <= 1e-9) continue;
            const double seconds = std::max(poses[i].seconds * most[i], 0.05);
            changed = changed || std::abs(seconds - poses[i].seconds) > 1e-4 * seconds;
            poses[i].seconds = seconds;
        }
        if (!changed) break;
    }
    // To the hundredth, on the slow side.
    for (std::size_t i = 1; i < poses.size(); ++i) poses[i].seconds = std::ceil(poses[i].seconds * 100.0 - 0.01) / 100.0;
    return poses;
}

void movePose(std::vector<Pose>& poses, PoseId id, double time, bool keepNext) {
    const std::vector<double> times = poseTimes(poses);
    constexpr double kLeast = 0.05;
    for (std::size_t i = 1; i < poses.size(); ++i) {
        if (poses[i].id != id) continue;
        double shift = time - times[i];
        shift = std::max(shift, std::min(kLeast - poses[i].seconds, 0.0));
        if (keepNext && i + 1 < poses.size()) {
            shift = std::min(shift, std::max(poses[i + 1].seconds - kLeast, 0.0));
            poses[i + 1].seconds -= shift;
        }
        poses[i].seconds += shift;
        return;
    }
}

std::size_t insertPose(std::vector<Pose>& poses, const std::vector<Joint>& joints, double time, const std::vector<Component>* components) {
    Pose pose;
    const std::vector<double> times = poseTimes(poses);
    for (const Joint& joint : jointsAt(joints, poses, time, components)) pose.values.emplace_back(joint.id, joint.value);
    std::size_t to = 1;
    while (to < poses.size() && time >= times[to]) ++to;
    if (poses.empty() || to >= poses.size()) {
        const double end = motionSeconds(poses);
        pose.seconds = poses.empty() || time <= end + 0.05 ? 1.0 : time - end;
        poses.push_back(std::move(pose));
        return poses.size() - 1;
    }
    // Between two poses: the way is parted. A moment the one before still stands in goes to its end.
    const double start = times[to - 1] + holdOf(poses[to - 1]);
    const double span = poses[to].seconds;
    pose.seconds = std::clamp(time - start, std::min(0.05, span / 2.0), std::max(span - 0.05, span / 2.0));
    pose.arrive = poses[to].arrive == Pose::Arrive::Even ? Pose::Arrive::Even : Pose::Arrive::Through;
    pose.straight = poses[to].straight;
    pose.tip = poses[to].tip;
    pose.tool = poses[to].tool;
    poses[to].seconds = span - pose.seconds;
    poses.insert(poses.begin() + static_cast<std::ptrdiff_t>(to), std::move(pose));
    return to;
}

}  // namespace ctrl3d::core
