// A robot's program: its moves run over time, its reach, and the controllers' own languages.

#include "ctrl3d/core/RobotProgram.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <sstream>

namespace ctrl3d::core::robot {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg = kPi / 180.0;

std::vector<std::string> split(const std::string& line, char sep) {
    std::vector<std::string> out;
    std::string item;
    std::istringstream in(line);
    while (std::getline(in, item, sep)) out.push_back(item);
    if (!line.empty() && line.back() == sep) out.emplace_back();
    return out;
}

std::string num(double v, int digits = 10) {
    if (std::fabs(v) < 1e-12) v = 0.0;
    char b[40];
    std::snprintf(b, sizeof b, "%.*g", digits, v);
    return b;
}

std::string fixed(double v, int decimals = 3) {
    if (std::fabs(v) < 0.5 * std::pow(10.0, -decimals)) v = 0.0;
    char b[40];
    std::snprintf(b, sizeof b, "%.*f", decimals, v);
    return b;
}

std::string clean(std::string s) {
    for (char& c : s) {
        if (c == '|' || c == '\n' || c == '\r') c = ' ';
    }
    return s;
}

// Quaternions (w, x, y, z) of a transform's rotation, and back.
std::array<double, 4> quaternionOf(const Transform& t) {
    const auto& m = t.m;
    const double r00 = m[0], r01 = m[1], r02 = m[2], r10 = m[4], r11 = m[5], r12 = m[6], r20 = m[8], r21 = m[9], r22 = m[10];
    const double tr = r00 + r11 + r22;
    std::array<double, 4> q;
    if (tr > 0) {
        const double s = std::sqrt(tr + 1.0) * 2;
        q = {0.25 * s, (r21 - r12) / s, (r02 - r20) / s, (r10 - r01) / s};
    } else if (r00 > r11 && r00 > r22) {
        const double s = std::sqrt(1.0 + r00 - r11 - r22) * 2;
        q = {(r21 - r12) / s, 0.25 * s, (r01 + r10) / s, (r02 + r20) / s};
    } else if (r11 > r22) {
        const double s = std::sqrt(1.0 + r11 - r00 - r22) * 2;
        q = {(r02 - r20) / s, (r01 + r10) / s, 0.25 * s, (r12 + r21) / s};
    } else {
        const double s = std::sqrt(1.0 + r22 - r00 - r11) * 2;
        q = {(r10 - r01) / s, (r02 + r20) / s, (r12 + r21) / s, 0.25 * s};
    }
    const double n = std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
    for (double& x : q) x /= n;
    if (q[0] < 0) {
        for (double& x : q) x = -x;
    }
    return q;
}

Transform fromQuaternion(const std::array<double, 4>& q, const std::array<double, 3>& p) {
    const double w = q[0], x = q[1], y = q[2], z = q[3];
    Transform t;
    t.m = {1 - 2 * (y * y + z * z), 2 * (x * y - z * w),     2 * (x * z + y * w),     p[0],
           2 * (x * y + z * w),     1 - 2 * (x * x + z * z), 2 * (y * z - x * w),     p[1],
           2 * (x * z - y * w),     2 * (y * z + x * w),     1 - 2 * (x * x + y * y), p[2]};
    return t;
}

std::array<double, 4> slerp(std::array<double, 4> a, std::array<double, 4> b, double s) {
    double d = a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3];
    if (d < 0) {
        for (double& x : b) x = -x;
        d = -d;
    }
    std::array<double, 4> q;
    if (d > 0.9995) {
        for (int k = 0; k < 4; ++k) q[k] = a[k] + s * (b[k] - a[k]);
    } else {
        const double th = std::acos(d), sa = std::sin((1 - s) * th) / std::sin(th), sb = std::sin(s * th) / std::sin(th);
        for (int k = 0; k < 4; ++k) q[k] = sa * a[k] + sb * b[k];
    }
    const double n = std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
    for (double& x : q) x /= n;
    return q;
}

double angleBetween(const std::array<double, 4>& a, const std::array<double, 4>& b) {
    const double d = std::fabs(a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3]);
    return 2.0 * std::acos(std::min(1.0, d)) / kDeg;
}

std::array<double, 3> position(const Transform& t) { return {t.m[3], t.m[7], t.m[11]}; }

double distance(const std::array<double, 3>& a, const std::array<double, 3>& b) {
    return std::sqrt((a[0] - b[0]) * (a[0] - b[0]) + (a[1] - b[1]) * (a[1] - b[1]) + (a[2] - b[2]) * (a[2] - b[2]));
}

// A move of 'dist' at top speed v with acceleration a: its time and its ramp's.
struct Trapezoid {
    double total = 0.0, ramp = 0.0;
};
Trapezoid trapezoid(double dist, double v, double a) {
    dist = std::fabs(dist);
    if (dist < 1e-12 || v <= 0 || a <= 0) return {};
    const double tRamp = v / a;
    if (dist >= v * tRamp) return {dist / v + tRamp, tRamp};
    const double t = std::sqrt(dist / a);
    return {2 * t, t};
}
// Where a trapezoid of that time and ramp is, 0..1, at t.
double profile(double t, double total, double ramp) {
    if (total <= 0) return 1.0;
    t = std::clamp(t, 0.0, total);
    ramp = std::clamp(ramp, 1e-9, total / 2.0);
    const double vp = 1.0 / (total - ramp);
    if (t < ramp) return 0.5 * vp / ramp * t * t;
    if (t > total - ramp) {
        const double r = total - t;
        return 1.0 - 0.5 * vp / ramp * r * r;
    }
    return vp * (t - ramp / 2.0);
}

double topSpeed(const RobotJoint& j) { return j.speed > 0 ? j.speed : (j.revolute ? 180.0 : 1000.0); }

// A move sampled: the axes every dt from its start to its end.
struct Segment {
    int step = 0;
    double start = 0.0, ramp = 0.0;
    std::vector<std::vector<double>> path;
    double duration(double dt) const { return path.empty() ? 0.0 : (static_cast<double>(path.size()) - 1) * dt; }
};

}  // namespace

const char* toString(StepType type) {
    switch (type) {
        case StepType::PTP: return "PTP";
        case StepType::LIN: return "LIN";
        case StepType::CIRC: return "CIRC";
        case StepType::Wait: return "WAIT";
        case StepType::Grip: return "GRIP";
        case StepType::Release: return "RELEASE";
        case StepType::Output: return "OUT";
    }
    return "PTP";
}

bool stepTypeFromString(const std::string& text, StepType& type) {
    for (StepType t : {StepType::PTP, StepType::LIN, StepType::CIRC, StepType::Wait, StepType::Grip, StepType::Release, StepType::Output}) {
        if (text == toString(t)) {
            type = t;
            return true;
        }
    }
    return false;
}

const ProgramPoint* Program::find(const std::string& wanted) const {
    for (const auto& p : points) {
        if (p.name == wanted) return &p;
    }
    return nullptr;
}

std::vector<double> ProgramRun::axesAt(double t) const {
    if (samples.empty()) return {};
    if (t <= samples.front().t) return samples.front().axes;
    if (t >= samples.back().t) return samples.back().axes;
    const auto it = std::upper_bound(samples.begin(), samples.end(), t, [](double v, const ProgramSample& s) { return v < s.t; });
    const ProgramSample& b = *it;
    const ProgramSample& a = *(it - 1);
    const double f = b.t > a.t ? (t - a.t) / (b.t - a.t) : 0.0;
    std::vector<double> out(a.axes.size());
    for (std::size_t k = 0; k < out.size(); ++k) out[k] = a.axes[k] + f * (b.axes[k] - a.axes[k]);
    return out;
}

ProgramRun runProgram(const RobotModel& robot, const Program& program, const std::vector<double>& start, double dt) {
    ProgramRun run;
    dt = std::clamp(dt, 0.001, 0.1);
    const auto main = robot.axes();
    const std::size_t n = main.size();
    std::vector<double> q = start;
    q.resize(n, 0.0);
    const double accelShare = std::clamp(program.accel, 1.0, 100.0) / 100.0;
    const double rampBase = 0.25 / accelShare;  // s for an axis to reach its top speed at 100 %
    std::vector<Segment> segments;
    struct Hold {
        double at = 0.0, seconds = 0.0;
    };
    double clock = 0.0;     // when the last segment ends
    double lastRamp = 0.0;  // the last move's ramp, for approximation
    double pendingBlend = 0.0;
    bool stopped = false;
    const auto pose = [&](const std::vector<double>& axes) { return flangePose(robot, axes) * program.tool; };
    const auto pointAxes = [&](const std::string& name, int stepIndex, std::vector<double>& out) {
        const ProgramPoint* p = program.find(name);
        if (!p) {
            run.problems.push_back("step " + std::to_string(stepIndex + 1) + ": no point " + name);
            return false;
        }
        out = p->axes;
        out.resize(n, 0.0);
        for (std::size_t k = 0; k < n; ++k) {
            const RobotJoint& j = robot.joints[static_cast<std::size_t>(main[k])];
            if (out[k] < j.low - 1e-6 || out[k] > j.high + 1e-6) {
                run.problems.push_back("step " + std::to_string(stepIndex + 1) + ": " + name + " has " + j.name + " at " + fixed(out[k], 1) +
                                       ", outside its " + fixed(j.low, 0) + " .. " + fixed(j.high, 0));
                return false;
            }
        }
        return true;
    };
    // Adds a sampled move; it starts early by the approximation the step before asked for.
    const auto addSegment = [&](Segment s) {
        double overlap = 0.0;
        if (pendingBlend > 0.0 && !segments.empty()) overlap = std::min({lastRamp, s.ramp, s.duration(dt) / 2.0, segments.back().duration(dt) / 2.0}) * std::min(1.0, pendingBlend / 20.0);
        s.start = std::max(0.0, clock - overlap);
        clock = s.start + s.duration(dt);
        lastRamp = s.ramp;
        segments.push_back(std::move(s));
    };
    for (std::size_t i = 0; i < program.steps.size() && !stopped; ++i) {
        const ProgramStep& step = program.steps[i];
        const int si = static_cast<int>(i);
        run.stepStart.push_back(clock);
        if (step.type == StepType::PTP) {
            std::vector<double> target;
            if (!pointAxes(step.point, si, target)) {
                stopped = true;
                break;
            }
            const double share = std::clamp(step.speed, 0.1, 100.0) / 100.0;
            Trapezoid slowest;
            for (std::size_t k = 0; k < n; ++k) {
                const double v = topSpeed(robot.joints[static_cast<std::size_t>(main[k])]) * share;
                const Trapezoid t = trapezoid(target[k] - q[k], v, v / rampBase);
                if (t.total > slowest.total) slowest = t;
            }
            Segment s;
            s.step = si;
            s.ramp = slowest.ramp;
            const int count = std::max(1, static_cast<int>(std::ceil(slowest.total / dt)));
            for (int f = 0; f <= count; ++f) {
                const double a = profile(f * dt, count * dt, slowest.ramp * count * dt / std::max(slowest.total, 1e-9));
                std::vector<double> x(n);
                for (std::size_t k = 0; k < n; ++k) x[k] = q[k] + a * (target[k] - q[k]);
                s.path.push_back(std::move(x));
            }
            if (slowest.total <= 0) s.path.resize(1);
            addSegment(std::move(s));
            q = target;
            pendingBlend = step.blend;
        } else if (step.type == StepType::LIN || step.type == StepType::CIRC) {
            std::vector<double> target, via;
            if (!pointAxes(step.point, si, target) || (step.type == StepType::CIRC && !pointAxes(step.via, si, via))) {
                stopped = true;
                break;
            }
            const Transform from = pose(q), to = pose(target);
            const auto p0 = position(from), p1 = position(to);
            const auto q0 = quaternionOf(from), q1 = quaternionOf(to);
            // The path: a line, or the arc through the via point.
            double length = distance(p0, p1);
            std::array<double, 3> centre{}, u{}, w{};
            double radius = 0.0, sweep = 0.0;
            bool arc = false;
            if (step.type == StepType::CIRC) {
                const auto pv = position(pose(via));
                const std::array<double, 3> a{pv[0] - p0[0], pv[1] - p0[1], pv[2] - p0[2]}, b{p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]};
                const std::array<double, 3> nrm{a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
                const double nn = nrm[0] * nrm[0] + nrm[1] * nrm[1] + nrm[2] * nrm[2];
                if (nn > 1e-6 * (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]) * (b[0] * b[0] + b[1] * b[1] + b[2] * b[2])) {
                    // Circumcentre of p0, pv, p1.
                    const double aa = a[0] * a[0] + a[1] * a[1] + a[2] * a[2], bb = b[0] * b[0] + b[1] * b[1] + b[2] * b[2];
                    const std::array<double, 3> t1{nrm[1] * a[2] - nrm[2] * a[1], nrm[2] * a[0] - nrm[0] * a[2], nrm[0] * a[1] - nrm[1] * a[0]};  // n x a
                    const std::array<double, 3> t2{b[1] * nrm[2] - b[2] * nrm[1], b[2] * nrm[0] - b[0] * nrm[2], b[0] * nrm[1] - b[1] * nrm[0]};  // b x n
                    for (int k = 0; k < 3; ++k) centre[k] = p0[k] + (bb * t1[k] + aa * t2[k]) / (2.0 * nn);
                    radius = distance(centre, p0);
                    const double nl = std::sqrt(nn);
                    for (int k = 0; k < 3; ++k) {
                        u[k] = (p0[k] - centre[k]) / radius;
                        w[k] = nrm[k] / nl;
                    }
                    const std::array<double, 3> v{w[1] * u[2] - w[2] * u[1], w[2] * u[0] - w[0] * u[2], w[0] * u[1] - w[1] * u[0]};
                    const auto angleOf = [&](const std::array<double, 3>& p) {
                        const double x = (p[0] - centre[0]) * u[0] + (p[1] - centre[1]) * u[1] + (p[2] - centre[2]) * u[2];
                        const double y = (p[0] - centre[0]) * v[0] + (p[1] - centre[1]) * v[1] + (p[2] - centre[2]) * v[2];
                        double ang = std::atan2(y, x);
                        if (ang < 0) ang += 2 * kPi;
                        return ang;
                    };
                    sweep = angleOf(p1);
                    w = v;  // the arc: centre + r (cos u + sin v)
                    length = radius * sweep;
                    arc = true;
                } else {
                    run.warnings.push_back("step " + std::to_string(i + 1) + ": the arc's three points are on a line; it goes straight");
                }
            }
            const double v = std::max(0.1, step.speed);
            const Trapezoid tl = trapezoid(length, v, program.linearAccel * accelShare);
            const Trapezoid tr = trapezoid(angleBetween(q0, q1), 180.0, 720.0 * accelShare);
            const Trapezoid t = tl.total >= tr.total ? tl : tr;
            Segment s;
            s.step = si;
            s.ramp = t.ramp;
            const int count = std::max(1, static_cast<int>(std::ceil(t.total / dt)));
            std::vector<double> seed = q;
            bool warnedSpeed = false;
            for (int f = 0; f <= count; ++f) {
                const double a = t.total > 0 ? profile(f * dt, count * dt, t.ramp * count * dt / t.total) : 1.0;
                std::array<double, 3> p;
                if (arc) {
                    const double ang = a * sweep;
                    for (int k = 0; k < 3; ++k) p[k] = centre[k] + radius * (std::cos(ang) * u[k] + std::sin(ang) * w[k]);
                } else {
                    for (int k = 0; k < 3; ++k) p[k] = p0[k] + a * (p1[k] - p0[k]);
                }
                const Transform goal = fromQuaternion(slerp(q0, q1, a), p);
                std::vector<double> x;
                if (f == 0) {
                    x = q;
                } else {
                    const IkResult ik = inverse(robot, goal, seed, program.tool);
                    if (!ik.reached) {
                        run.problems.push_back("step " + std::to_string(i + 1) + ": " + toString(step.type) + " to " + step.point +
                                               " leaves the robot's reach (or meets an axis limit) at " + fixed(100.0 * a, 0) + " % of the way");
                        stopped = true;
                        break;
                    }
                    x = ik.axes;
                    for (std::size_t k = 0; k < n && !warnedSpeed; ++k) {
                        const RobotJoint& j = robot.joints[static_cast<std::size_t>(main[k])];
                        const double speed = std::fabs(x[k] - seed[k]) / dt;
                        if (speed > topSpeed(j) * 1.05) {
                            run.warnings.push_back("step " + std::to_string(i + 1) + ": " + j.name + " would turn at " + fixed(speed, 0) + "/s, over its " +
                                                   fixed(topSpeed(j), 0) + "/s (near a singularity: slow the move or go PTP)");
                            warnedSpeed = true;
                        }
                    }
                }
                seed = x;
                s.path.push_back(std::move(x));
            }
            if (stopped) {
                if (s.path.size() > 1) addSegment(std::move(s));
                break;
            }
            q = s.path.back();
            double off = 0.0;
            for (std::size_t k = 0; k < n; ++k) off = std::max(off, std::fabs(q[k] - target[k]));
            if (off > 1.0) {
                run.warnings.push_back("step " + std::to_string(i + 1) + ": the robot ends at " + step.point +
                                       " turned otherwise than taught (another arm or wrist configuration); its axes there are not the point's");
            }
            addSegment(std::move(s));
            pendingBlend = step.blend;
        } else {
            // Not a move: the robot stops (no approximation over it).
            pendingBlend = 0.0;
            double seconds = 0.0;
            ProgramEvent e;
            e.t = clock;
            e.step = si;
            e.type = step.type;
            e.part = step.part;
            e.output = step.output;
            e.value = step.type == StepType::Output ? step.value : step.type == StepType::Grip;
            if (step.type == StepType::Wait) {
                seconds = std::max(0.0, step.seconds);
            } else {
                seconds = step.type == StepType::Output ? 0.0 : std::max(0.0, step.seconds > 0 ? step.seconds : 0.3);
                run.events.push_back(e);
            }
            if (seconds > 0) {
                Segment s;
                s.step = si;
                const int count = std::max(1, static_cast<int>(std::ceil(seconds / dt)));
                s.path.assign(static_cast<std::size_t>(count) + 1, q);
                s.start = clock;
                clock += count * dt;
                lastRamp = 0.0;
                segments.push_back(std::move(s));
            }
        }
        run.stepEnd.push_back(clock);
    }
    run.ok = run.problems.empty();
    while (run.stepEnd.size() < run.stepStart.size()) run.stepEnd.push_back(clock);
    // The samples: each segment's change added on from where the robot stood.
    run.duration = clock;
    const int count = static_cast<int>(std::ceil(clock / dt - 1e-9));
    std::vector<double> origin = start;
    origin.resize(n, 0.0);
    for (int f = 0; f <= count; ++f) {
        const double t = std::min(clock, f * dt);
        ProgramSample sample;
        sample.t = t;
        sample.axes = origin;
        for (const Segment& s : segments) {
            if (s.path.empty() || t < s.start - 1e-9) continue;
            const double local = t - s.start;
            const std::size_t at = std::min(s.path.size() - 1, static_cast<std::size_t>(std::llround(local / dt)));
            for (std::size_t k = 0; k < n; ++k) sample.axes[k] += s.path[at][k] - s.path.front()[k];
            if (local <= s.duration(dt) + 1e-9) sample.step = s.step;
        }
        run.samples.push_back(std::move(sample));
    }
    return run;
}

ReachEnvelope reachEnvelope(const RobotModel& robot, const Transform& tool, int steps) {
    ReachEnvelope out;
    const auto main = robot.axes();
    if (main.size() < 3) return out;
    steps = std::clamp(steps, 10, 400);
    const RobotJoint& j2 = robot.joints[static_cast<std::size_t>(main[1])];
    const RobotJoint& j3 = robot.joints[static_cast<std::size_t>(main[2])];
    std::vector<double> axes(main.size(), 0.0);
    const auto zero = linkPoses(robot, axes);
    const auto c = zero[static_cast<std::size_t>(j2.child)].m;
    const double cx = c[3], cz = c[11];
    constexpr int bins = 360;
    std::vector<double> rmax(bins, -1.0), rmin(bins, 1e300);
    std::vector<std::array<double, 2>> atMax(bins), atMin(bins);
    for (int a = 0; a <= steps; ++a) {
        for (int b = 0; b <= steps; ++b) {
            axes[1] = j2.low + (j2.high - j2.low) * a / steps;
            axes[2] = j3.low + (j3.high - j3.low) * b / steps;
            const Transform p = flangePose(robot, axes) * tool;
            const double x = p.m[3], z = p.m[11];
            out.reach = std::max(out.reach, std::sqrt(p.m[3] * p.m[3] + p.m[7] * p.m[7]));
            const double r = std::hypot(x - cx, z - cz);
            double ang = std::atan2(z - cz, x - cx);
            if (ang < 0) ang += 2 * kPi;
            const int k = std::min(bins - 1, static_cast<int>(ang / (2 * kPi) * bins));
            if (r > rmax[k]) {
                rmax[k] = r;
                atMax[k] = {x, z};
            }
            if (r < rmin[k]) {
                rmin[k] = r;
                atMin[k] = {x, z};
            }
        }
    }
    for (int k = 0; k < bins; ++k) {
        if (rmax[k] >= 0) {
            out.outer.push_back(atMax[k]);
            out.inner.push_back(atMin[k]);
        }
    }
    if (!out.outer.empty()) {
        out.outer.push_back(out.outer.front());
        out.inner.push_back(out.inner.front());
    }
    return out;
}

std::string programText(const Program& p) {
    std::ostringstream out;
    out << "program|" << clean(p.name) << "|" << clean(p.robot) << "\ntool|";
    for (std::size_t i = 0; i < 12; ++i) out << (i ? " " : "") << num(p.tool.m[i], 12);
    out << "\naccel|" << num(p.accel) << "|" << num(p.linearAccel) << "\n";
    for (const auto& pt : p.points) {
        out << "point|" << clean(pt.name) << "|";
        for (std::size_t i = 0; i < pt.axes.size(); ++i) out << (i ? " " : "") << num(pt.axes[i], 12);
        out << "\n";
    }
    for (const auto& s : p.steps) {
        out << "step|" << toString(s.type) << "|" << clean(s.point) << "|" << clean(s.via) << "|" << num(s.speed) << "|" << num(s.blend) << "|"
            << num(s.seconds) << "|" << clean(s.part) << "|" << s.output << "|" << (s.value ? 1 : 0) << "|" << clean(s.comment) << "\n";
    }
    return out.str();
}

std::optional<Program> programFromText(const std::string& text) {
    Program p;
    bool named = false;
    std::istringstream in(text);
    for (std::string line; std::getline(in, line);) {
        const auto f = split(line, '|');
        if (f.empty()) continue;
        const auto d = [&](std::size_t i, double fallback = 0.0) { return i < f.size() && !f[i].empty() ? std::atof(f[i].c_str()) : fallback; };
        if (f[0] == "program" && f.size() >= 2) {
            p.name = f[1];
            if (f.size() >= 3) p.robot = f[2];
            named = true;
        } else if (f[0] == "tool" && f.size() >= 2) {
            std::istringstream v(f[1]);
            for (std::size_t i = 0; i < 12; ++i) v >> p.tool.m[i];
        } else if (f[0] == "accel") {
            p.accel = d(1, 100.0);
            p.linearAccel = d(2, 2000.0);
        } else if (f[0] == "point" && f.size() >= 3) {
            ProgramPoint pt;
            pt.name = f[1];
            std::istringstream v(f[2]);
            for (double x; v >> x;) pt.axes.push_back(x);
            p.points.push_back(pt);
        } else if (f[0] == "step" && f.size() >= 2) {
            ProgramStep s;
            if (!stepTypeFromString(f[1], s.type)) continue;
            s.point = f.size() > 2 ? f[2] : std::string();
            s.via = f.size() > 3 ? f[3] : std::string();
            s.speed = d(4, 100.0);
            s.blend = d(5);
            s.seconds = d(6);
            s.part = f.size() > 7 ? f[7] : std::string();
            s.output = static_cast<int>(d(8, 1.0));
            s.value = f.size() > 9 ? f[9] != "0" : true;
            s.comment = f.size() > 10 ? f[10] : std::string();
            p.steps.push_back(s);
        }
    }
    if (!named) return std::nullopt;
    return p;
}

// ---------------------------------------------------------------------------------------------
// The controllers' languages.

namespace {

std::string identifier(const std::string& name, const std::string& prefix) {
    std::string out;
    for (unsigned char c : name) out.push_back(std::isalnum(c) ? static_cast<char>(c) : '_');
    if (out.empty() || std::isdigit(static_cast<unsigned char>(out[0]))) out = prefix + out;
    return out;
}

std::string upper(std::string s) {
    for (char& c : s) c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
    return s;
}

// The points LIN and CIRC go to (or through): their poses are written as well.
std::vector<std::string> cartesianPoints(const Program& p) {
    std::vector<std::string> out;
    for (const auto& s : p.steps) {
        if (s.type == StepType::LIN || s.type == StepType::CIRC) {
            if (std::find(out.begin(), out.end(), s.point) == out.end()) out.push_back(s.point);
            if (s.type == StepType::CIRC && std::find(out.begin(), out.end(), s.via) == out.end()) out.push_back(s.via);
        }
    }
    return out;
}

std::vector<double> axesOf(const RobotModel& robot, const ProgramPoint& pt) {
    std::vector<double> a = pt.axes;
    a.resize(robot.axes().size(), 0.0);
    return a;
}

}  // namespace

ControllerFiles krlProgram(const RobotModel& robot, const Program& p) {
    ControllerFiles out;
    const std::string name = identifier(p.name, "P");
    const auto lin = cartesianPoints(p);
    std::ostringstream src, dat;
    const auto abc = [](const Transform& t) {
        const auto rpy = toRpy(t);
        return "X " + fixed(t.m[3]) + ",Y " + fixed(t.m[7]) + ",Z " + fixed(t.m[11]) + ",A " + fixed(rpy[2]) + ",B " + fixed(rpy[1]) + ",C " + fixed(rpy[0]);
    };
    src << "&ACCESS RVP\n&REL 1\nDEF " << name << "( )\n; Written by ctrl3D for " << robot.name << ". Check it in T1 at reduced speed first.\n"
        << ";FOLD INI\n  BAS (#INITMOV,0 )\n;ENDFOLD (INI)\n\n"
        << "$BASE = $NULLFRAME\n$TOOL = {" << abc(p.tool) << "}\n$ACC.CP = " << fixed(p.linearAccel / 1000.0, 2) << "\nBAS (#ACC_PTP, " << fixed(p.accel, 0) << ")\n\n";
    dat << "&ACCESS RVP\n&REL 1\nDEFDAT " << name << "\n; The points of " << name << " (ctrl3D)\n";
    for (const auto& pt : p.points) {
        const auto a = axesOf(robot, pt);
        dat << "DECL E6AXIS X" << identifier(pt.name, "P") << "={";
        for (std::size_t k = 0; k < 6; ++k) dat << (k ? "," : "") << "A" << k + 1 << " " << fixed(k < a.size() ? a[k] : 0.0);
        dat << ",E1 0.0,E2 0.0,E3 0.0,E4 0.0,E5 0.0,E6 0.0}\n";
    }
    for (const auto& n : lin) {
        const ProgramPoint* pt = p.find(n);
        if (!pt) continue;
        dat << "DECL E6POS XL" << identifier(n, "P") << "={" << abc(flangePose(robot, axesOf(robot, *pt)) * p.tool) << ",E1 0.0,E2 0.0,E3 0.0,E4 0.0,E5 0.0,E6 0.0}\n";
    }
    dat << "ENDDAT\n";
    for (std::size_t i = 0; i < p.steps.size(); ++i) {
        const ProgramStep& s = p.steps[i];
        if (!s.comment.empty()) src << "; " << s.comment << "\n";
        const std::string approx = s.blend > 0 ? " C_DIS" : "";
        if (s.blend > 0) src << "$APO.CDIS = " << fixed(s.blend, 1) << "\n";
        switch (s.type) {
            case StepType::PTP:
                src << "BAS (#VEL_PTP, " << fixed(s.speed, 0) << ")\nPTP X" << identifier(s.point, "P") << approx << "\n";
                break;
            case StepType::LIN:
                src << "$VEL.CP = " << fixed(s.speed / 1000.0, 4) << "\nLIN XL" << identifier(s.point, "P") << approx << "\n";
                break;
            case StepType::CIRC:
                src << "$VEL.CP = " << fixed(s.speed / 1000.0, 4) << "\nCIRC XL" << identifier(s.via, "P") << ", XL" << identifier(s.point, "P") << approx << "\n";
                break;
            case StepType::Wait: src << "WAIT SEC " << fixed(s.seconds, 2) << "\n"; break;
            case StepType::Grip:
                src << "; grip " << s.part << "\n$OUT[" << s.output << "] = TRUE\nWAIT SEC " << fixed(s.seconds > 0 ? s.seconds : 0.3, 2) << "\n";
                break;
            case StepType::Release:
                src << "; release\n$OUT[" << s.output << "] = FALSE\nWAIT SEC " << fixed(s.seconds > 0 ? s.seconds : 0.3, 2) << "\n";
                break;
            case StepType::Output: src << "$OUT[" << s.output << "] = " << (s.value ? "TRUE" : "FALSE") << "\n"; break;
        }
    }
    src << "END\n";
    out.files.push_back({upper(name) == name ? name + ".src" : name + ".src", src.str()});
    out.files.push_back({name + ".dat", dat.str()});
    out.notes.push_back("PTP points as axes (E6AXIS), LIN and CIRC targets as the tool's pose in the robot's base (E6POS, $BASE = $NULLFRAME).");
    out.notes.push_back("$TOOL is set from the program's tool; on a real cell use the controller's TOOL_DATA instead.");
    return out;
}

ControllerFiles rapidProgram(const RobotModel& robot, const Program& p) {
    ControllerFiles out;
    const std::string name = identifier(p.name, "P");
    const auto lin = cartesianPoints(p);
    std::ostringstream mod;
    const auto quat = [](const Transform& t) {
        const auto q = quaternionOf(t);
        return "[" + fixed(q[0], 6) + "," + fixed(q[1], 6) + "," + fixed(q[2], 6) + "," + fixed(q[3], 6) + "]";
    };
    const auto xyz = [](const Transform& t) { return "[" + fixed(t.m[3]) + "," + fixed(t.m[7]) + "," + fixed(t.m[11]) + "]"; };
    mod << "MODULE " << name << "\n    ! Written by ctrl3D for " << robot.name << ". Check it at reduced speed first.\n";
    mod << "    PERS tooldata tCtrl3D := [TRUE," << "[" << xyz(p.tool) << "," << quat(p.tool) << "],[1,[0,0,1],[1,0,0,0],0,0,0]];\n";
    for (const auto& pt : p.points) {
        const auto a = axesOf(robot, pt);
        mod << "    CONST jointtarget j" << identifier(pt.name, "P") << " := [[";
        for (std::size_t k = 0; k < 6; ++k) mod << (k ? "," : "") << fixed(k < a.size() ? a[k] : 0.0);
        mod << "],[9E9,9E9,9E9,9E9,9E9,9E9]];\n";
    }
    for (const auto& n : lin) {
        const ProgramPoint* pt = p.find(n);
        if (!pt) continue;
        const auto a = axesOf(robot, *pt);
        const auto quadrant = [&](std::size_t k) { return k < a.size() ? static_cast<int>(std::floor(a[k] / 90.0)) : 0; };
        const Transform t = flangePose(robot, a) * p.tool;
        mod << "    CONST robtarget p" << identifier(n, "P") << " := [" << xyz(t) << "," << quat(t) << ",[" << quadrant(0) << "," << quadrant(3) << ","
            << quadrant(5) << ",0],[9E9,9E9,9E9,9E9,9E9,9E9]];\n";
    }
    std::ostringstream body;
    for (std::size_t i = 0; i < p.steps.size(); ++i) {
        const ProgramStep& s = p.steps[i];
        const std::string id = std::to_string(i + 1);
        if (!s.comment.empty()) body << "        ! " << s.comment << "\n";
        std::string zone = "fine";
        if (s.blend > 0 && (s.type == StepType::PTP || s.type == StepType::LIN || s.type == StepType::CIRC)) {
            const double b = s.blend;
            mod << "    CONST zonedata z" << id << " := [FALSE," << fixed(b, 1) << "," << fixed(1.5 * b, 1) << "," << fixed(1.5 * b, 1) << "," << fixed(0.15 * b, 2)
                << "," << fixed(1.5 * b, 1) << "," << fixed(0.15 * b, 2) << "];\n";
            zone = "z" + id;
        }
        switch (s.type) {
            case StepType::PTP:
                body << "        VelSet " << fixed(s.speed, 0) << ", 5000;\n        MoveAbsJ j" << identifier(s.point, "P") << "\\NoEOffs, vmax, " << zone
                     << ", tCtrl3D;\n        VelSet 100, 5000;\n";
                break;
            case StepType::LIN:
            case StepType::CIRC:
                mod << "    CONST speeddata v" << id << " := [" << fixed(s.speed, 1) << ",500,5000,1000];\n";
                if (s.type == StepType::LIN) body << "        MoveL p" << identifier(s.point, "P") << ", v" << id << ", " << zone << ", tCtrl3D;\n";
                else body << "        MoveC p" << identifier(s.via, "P") << ", p" << identifier(s.point, "P") << ", v" << id << ", " << zone << ", tCtrl3D;\n";
                break;
            case StepType::Wait: body << "        WaitTime " << fixed(s.seconds, 2) << ";\n"; break;
            case StepType::Grip:
                body << "        ! grip " << s.part << "\n        SetDO doGrip" << s.output << ", 1;\n        WaitTime " << fixed(s.seconds > 0 ? s.seconds : 0.3, 2) << ";\n";
                break;
            case StepType::Release:
                body << "        ! release\n        SetDO doGrip" << s.output << ", 0;\n        WaitTime " << fixed(s.seconds > 0 ? s.seconds : 0.3, 2) << ";\n";
                break;
            case StepType::Output: body << "        SetDO do" << s.output << ", " << (s.value ? 1 : 0) << ";\n"; break;
        }
    }
    mod << "\n    PROC main()\n        ConfL \\Off;\n        AccSet " << fixed(p.accel, 0) << ", 100;\n" << body.str() << "    ENDPROC\nENDMODULE\n";
    out.files.push_back({name + ".mod", mod.str()});
    out.notes.push_back("PTP as MoveAbsJ to the taught axes; LIN and CIRC targets in the robot's base (wobj0), ConfL off.");
    out.notes.push_back("The digital outputs (doGrip1, do1...) must exist in the controller's I/O configuration.");
    return out;
}

ControllerFiles tpProgram(const RobotModel& robot, const Program& p, double j23) {
    ControllerFiles out;
    const std::string name = upper(identifier(p.name, "P")).substr(0, 36);
    const auto lin = cartesianPoints(p);
    // Position registers: one per point as used (P[n]); LIN/CIRC ones in X Y Z W P R.
    std::map<std::string, int> joint, cart;
    int next = 1;
    std::ostringstream mn, pos;
    int line = 0;
    const auto add = [&](const std::string& text) {
        char b[16];
        std::snprintf(b, sizeof b, "%4d:", ++line);
        mn << b << text << " ;\n";
    };
    const auto term = [](double blend) {
        if (blend <= 0) return std::string("FINE");
        return "CNT" + std::to_string(std::clamp(static_cast<int>(std::lround(blend)), 1, 100));
    };
    const auto jointRegister = [&](const std::string& n) {
        auto it = joint.find(n);
        if (it != joint.end()) return it->second;
        const int k = next++;
        joint[n] = k;
        const ProgramPoint* pt = p.find(n);
        auto a = pt ? axesOf(robot, *pt) : std::vector<double>(6, 0.0);
        a.resize(6, 0.0);
        a[2] += j23 * a[1];
        pos << "P[" << k << ":\"" << n << "\"]{\n   GP1:\n\tUF : 0, UT : 1,\n";
        for (std::size_t i = 0; i < 6; ++i) pos << "\tJ" << i + 1 << "=" << fixed(a[i]) << " deg" << (i == 5 ? "\n" : (i % 3 == 2 ? ",\n" : ",\t"));
        pos << "};\n";
        return k;
    };
    const auto cartRegister = [&](const std::string& n) {
        auto it = cart.find(n);
        if (it != cart.end()) return it->second;
        const int k = next++;
        cart[n] = k;
        const ProgramPoint* pt = p.find(n);
        const Transform t = pt ? flangePose(robot, axesOf(robot, *pt)) * p.tool : Transform{};
        const auto wpr = toRpy(t);
        const auto a = pt ? axesOf(robot, *pt) : std::vector<double>(6, 0.0);
        const bool flip = a.size() > 4 && a[4] < 0;
        pos << "P[" << k << ":\"" << n << "\"]{\n   GP1:\n\tUF : 0, UT : 1,\t\tCONFIG : '" << (flip ? "F" : "N") << " U T, 0, 0, 0',\n"
            << "\tX = " << fixed(t.m[3]) << "  mm,\tY = " << fixed(t.m[7]) << "  mm,\tZ = " << fixed(t.m[11]) << "  mm,\n"
            << "\tW = " << fixed(wpr[0]) << " deg,\tP = " << fixed(wpr[1]) << " deg,\tR = " << fixed(wpr[2]) << " deg\n};\n";
        return k;
    };
    for (const auto& s : p.steps) {
        if (!s.comment.empty()) add("  !" + s.comment.substr(0, 30));
        switch (s.type) {
            case StepType::PTP:
                add("J P[" + std::to_string(jointRegister(s.point)) + "] " + std::to_string(std::clamp(static_cast<int>(std::lround(s.speed)), 1, 100)) + "% " +
                    term(s.blend));
                break;
            case StepType::LIN:
                add("L P[" + std::to_string(cartRegister(s.point)) + "] " + std::to_string(static_cast<int>(std::lround(s.speed))) + "mm/sec " + term(s.blend));
                break;
            case StepType::CIRC: {
                const int v = cartRegister(s.via), t = cartRegister(s.point);
                add("C P[" + std::to_string(v) + "] ");
                mn << "    :  P[" << t << "] " << static_cast<int>(std::lround(s.speed)) << "mm/sec " << term(s.blend) << " ;\n";
                break;
            }
            case StepType::Wait: add("WAIT " + fixed(s.seconds, 2) + "(sec)"); break;
            case StepType::Grip:
                add("  !grip " + s.part.substr(0, 24));
                add("DO[" + std::to_string(s.output) + "]=ON");
                add("WAIT " + fixed(s.seconds > 0 ? s.seconds : 0.3, 2) + "(sec)");
                break;
            case StepType::Release:
                add("DO[" + std::to_string(s.output) + "]=OFF");
                add("WAIT " + fixed(s.seconds > 0 ? s.seconds : 0.3, 2) + "(sec)");
                break;
            case StepType::Output: add("DO[" + std::to_string(s.output) + "]=" + (s.value ? "ON" : "OFF")); break;
        }
    }
    std::ostringstream ls;
    ls << "/PROG  " << name << "\n/ATTR\nOWNER\t\t= MNEDITOR;\nCOMMENT\t\t= \"ctrl3D\";\nPROTECT\t\t= READ_WRITE;\nTCD:  STACK_SIZE\t= 0,\n"
       << "      TASK_PRIORITY\t= 50,\n      TIME_SLICE\t= 0,\n      BUSY_LAMP_OFF\t= 0,\n      ABORT_REQUEST\t= 0,\n      PAUSE_REQUEST\t= 0;\n"
       << "DEFAULT_GROUP\t= 1,*,*,*,*;\n/MN\n" << mn.str() << "/POS\n" << pos.str() << "/END\n";
    out.files.push_back({name + ".LS", ls.str()});
    out.notes.push_back("Joint positions with J3 against the horizontal (J3 + " + fixed(j23, 0) + " x J2), FANUC's way; tool frame UT 1 and user frame UF 0 must be set on the controller.");
    out.notes.push_back("Load the .LS on the controller (ASCII upload option) or convert it with ROBOGUIDE / maketp.");
    (void)lin;
    return out;
}

}  // namespace ctrl3d::core::robot
