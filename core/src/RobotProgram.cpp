// A robot's program: its moves run over time, its reach, and the controllers' own languages.

#include "ctrl3d/core/RobotProgram.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <chrono>
#include <map>
#include <random>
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
        case StepType::Message: return "MESSAGE";
        case StepType::Pause: return "PAUSE";
        case StepType::WaitInput: return "WAITIN";
        case StepType::Call: return "CALL";
        case StepType::Show: return "SHOW";
        case StepType::Hide: return "HIDE";
        case StepType::Place: return "PLACE";
        case StepType::Home: return "HOME";
    }
    return "PTP";
}

bool stepTypeFromString(const std::string& text, StepType& type) {
    for (StepType t : {StepType::PTP, StepType::LIN, StepType::CIRC, StepType::Wait, StepType::Grip, StepType::Release, StepType::Output,
                       StepType::Message, StepType::Pause, StepType::WaitInput, StepType::Call, StepType::Show, StepType::Hide, StepType::Place, StepType::Home}) {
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

const Transform& Program::toolOf(const ProgramStep& step) const {
    for (const auto& t : tools) {
        if (!step.tool.empty() && t.name == step.tool) return t.frame;
    }
    return tool;
}

const Transform& Program::baseOf(const ProgramStep& step) const {
    for (const auto& b : bases) {
        if (!step.base.empty() && b.name == step.base) return b.frame;
    }
    return base;
}

const Transform& Program::pointTool(const std::string& point) const {
    for (const auto& s : steps) {
        if ((s.type == StepType::LIN || s.type == StepType::CIRC) && (s.point == point || (s.type == StepType::CIRC && s.via == point))) return toolOf(s);
    }
    return tool;
}

const Transform& Program::pointBase(const std::string& point) const {
    for (const auto& s : steps) {
        if ((s.type == StepType::LIN || s.type == StepType::CIRC) && (s.point == point || (s.type == StepType::CIRC && s.via == point))) return baseOf(s);
    }
    return base;
}

const Transform& frameOf(const Program& p, const std::string& frame) {
    for (const auto& b : p.bases) {
        if (b.name == frame) return b.frame;
    }
    return p.base;
}

std::vector<std::string> solveFramedPoints(const RobotModel& robot, Program& p) {
    std::vector<std::string> lost;
    const std::size_t n = robot.axes().size();
    for (auto& pt : p.points) {
        if (!pt.cartesian) continue;
        std::vector<double> seed = pt.axes;
        seed.resize(n, 0.0);
        const Transform target = frameOf(p, pt.frame) * pt.pose;
        const Transform& tool = p.pointTool(pt.name);
        std::optional<IkResult> ik;
        if (!robot.delta && n >= 6) {
            ik = inverseIn(robot, target, seed, armConfig(robot, seed), tool);
        } else {
            const auto r = inverse(robot, target, seed, tool);
            if (r.reached) ik = r;
        }
        if (!ik) {
            lost.push_back(pt.name);
            continue;
        }
        for (std::size_t k = 0; k < n && k < pt.axes.size(); ++k) pt.axes[k] = ik->axes[k];
        if (pt.axes.size() < n) pt.axes = ik->axes;
    }
    return lost;
}

std::string nextPointWorkPrefix(const Program& program) {
    for (int n = 1;; ++n) {
        const std::string prefix = "H" + std::to_string(n) + "_";
        if (std::none_of(program.points.begin(), program.points.end(), [&](const ProgramPoint& p) { return p.name.rfind(prefix, 0) == 0; })) return prefix;
    }
}

CurveAdded addPointWork(const RobotModel& robot, Program& program, std::vector<std::array<double, 3>> positions, std::vector<std::array<double, 3>> normals,
                        const std::vector<double>& seed, const PointWorkSettings& s) {
    CurveAdded out;
    if (positions.empty()) {
        out.problems.push_back("no points");
        return out;
    }
    normals.resize(positions.size(), normals.empty() ? std::array<double, 3>{0, 0, 1} : normals.back());
    if (s.nearest && positions.size() > 2) {
        // Nearest next, from the first.
        std::vector<std::size_t> order{0};
        std::vector<bool> done(positions.size(), false);
        done[0] = true;
        for (std::size_t k = 1; k < positions.size(); ++k) {
            const auto& at = positions[order.back()];
            std::size_t best = 0;
            double bestD = 1e300;
            for (std::size_t j = 0; j < positions.size(); ++j) {
                if (done[j]) continue;
                const double d = std::pow(positions[j][0] - at[0], 2) + std::pow(positions[j][1] - at[1], 2) + std::pow(positions[j][2] - at[2], 2);
                if (d < bestD) bestD = d, best = j;
            }
            done[best] = true;
            order.push_back(best);
        }
        std::vector<std::array<double, 3>> p2, n2;
        for (const auto i : order) p2.push_back(positions[i]), n2.push_back(normals[i]);
        positions = p2, normals = n2;
    }
    const std::size_t n = robot.axes().size();
    std::vector<double> q(seed.begin(), seed.begin() + static_cast<std::ptrdiff_t>(std::min(seed.size(), n)));
    q.resize(n, 0.0);
    const auto offset = [](const Transform& t, double d) {
        Transform o = t;
        for (int k = 0; k < 3; ++k) o.m[static_cast<std::size_t>(k * 4 + 3)] -= t.m[static_cast<std::size_t>(k * 4 + 2)] * d;
        return o;
    };
    std::vector<ProgramPoint> points;
    std::vector<ProgramStep> steps;
    out.manipulability = 1e300;
    const std::string tag = s.prefix.substr(0, s.prefix.size() - 1);
    for (std::size_t i = 0; i < positions.size(); ++i) {
        // The tool's X along a fixed direction across the surface, so the wrist turns little between points.
        const Transform at = surfacePose(positions[i], normals[i], {1, 0, 0}, 0.0, 0.0, s.spin);
        const std::string name = s.prefix + std::to_string(i + 1);
        const std::pair<std::string, Transform> wanted[2] = {{name + "_UP", offset(at, s.approach)}, {name, offset(at, -s.depth)}};
        for (const auto& [pn, pose] : wanted) {
            const IkResult ik = inverse(robot, pose, q, program.tool);
            if (!ik.reached) {
                out.problems.push_back(pn + ": out of the robot's reach (" + fixed(ik.positionError, 1) + " mm off)");
                return out;
            }
            q = ik.axes;
            out.manipulability = std::min(out.manipulability, manipulability(robot, q, program.tool));
            std::vector<double> full = q;
            full.insert(full.end(), s.externals.begin(), s.externals.end());
            points.push_back({pn, full});
        }
        ProgramStep over;
        over.type = i == 0 ? StepType::PTP : StepType::LIN;
        over.point = name + "_UP";
        over.speed = i == 0 ? 50.0 : s.travelSpeed;
        over.comment = tag + " point " + std::to_string(i + 1);
        steps.push_back(over);
        ProgramStep in;
        in.type = StepType::LIN;
        in.point = name;
        in.speed = s.speed;
        steps.push_back(in);
        if (s.output > 0) {
            ProgramStep on;
            on.type = StepType::Output;
            on.output = s.output;
            on.value = true;
            steps.push_back(on);
        }
        if (s.dwell > 0) {
            ProgramStep w;
            w.type = StepType::Wait;
            w.seconds = s.dwell;
            steps.push_back(w);
        }
        if (s.output > 0) {
            ProgramStep off;
            off.type = StepType::Output;
            off.output = s.output;
            off.value = false;
            steps.push_back(off);
        }
        ProgramStep back;
        back.type = StepType::LIN;
        back.point = name + "_UP";
        back.speed = s.speed;
        steps.push_back(back);
    }
    for (auto& p : points) {
        bool replaced = false;
        for (auto& existing : program.points) {
            if (existing.name == p.name) existing.axes = p.axes, replaced = true;
        }
        if (!replaced) program.points.push_back(p);
    }
    program.steps.insert(program.steps.end(), steps.begin(), steps.end());
    out.points = static_cast<int>(points.size());
    out.steps = static_cast<int>(steps.size());
    return out;
}

std::vector<GcodeMove> parseGcode(const std::string& text, std::string* error, double arcPiece) {
    std::vector<GcodeMove> out;
    std::array<double, 3> at{0, 0, 0};
    double feed = 0.0, unit = 1.0, e = 0.0;
    bool absolute = true, absoluteE = true, spindle = false, any = false;
    int motion = 0;
    std::istringstream in(text);
    int lineNo = 0;
    for (std::string line; std::getline(in, line);) {
        ++lineNo;
        // Comments: ( ... ) and ; to the end.
        std::string t;
        int depth = 0;
        for (const char ch : line) {
            if (ch == ';') break;
            if (ch == '(') ++depth;
            else if (ch == ')') depth = std::max(0, depth - 1);
            else if (depth == 0) t += static_cast<char>(std::toupper(static_cast<unsigned char>(ch)));
        }
        std::map<char, double> w;
        std::vector<int> g, m;
        for (std::size_t i = 0; i < t.size();) {
            const char c = t[i];
            if (!std::isalpha(static_cast<unsigned char>(c))) {
                ++i;
                continue;
            }
            char* end = nullptr;
            const double v = std::strtod(t.c_str() + i + 1, &end);
            if (end == t.c_str() + i + 1) {
                ++i;
                continue;
            }
            if (c == 'G') g.push_back(static_cast<int>(std::lround(v * 10)));
            else if (c == 'M') m.push_back(static_cast<int>(v));
            else w[c] = v;
            i = static_cast<std::size_t>(end - t.c_str());
        }
        for (const int k : g) {
            if (k == 0 || k == 10 || k == 20 || k == 30) motion = k / 10;
            else if (k == 900) absolute = true;
            else if (k == 910) absolute = false;
            else if (k == 200) unit = 25.4;
            else if (k == 210) unit = 1.0;
            else if (k == 920 && w.count('E')) e = w['E'];
        }
        for (const int k : m) {
            if (k == 3 || k == 4) spindle = true;
            else if (k == 5) spindle = false;
            else if (k == 82) absoluteE = true;
            else if (k == 83) absoluteE = false;
        }
        if (w.count('F')) feed = w['F'] * unit / 60.0;
        const bool moves = w.count('X') || w.count('Y') || w.count('Z');
        if (!moves || std::find(g.begin(), g.end(), 920) != g.end()) {
            if (w.count('E') && std::find(g.begin(), g.end(), 920) == g.end()) e = absoluteE ? w['E'] : e + w['E'];
            continue;
        }
        std::array<double, 3> to = at;
        const char axes[3] = {'X', 'Y', 'Z'};
        for (int k = 0; k < 3; ++k) {
            if (!w.count(axes[k])) continue;
            to[static_cast<std::size_t>(k)] = absolute ? w[axes[k]] * unit : at[static_cast<std::size_t>(k)] + w[axes[k]] * unit;
        }
        bool extrude = false;
        if (w.count('E')) {
            const double next = absoluteE ? w['E'] : e + w['E'];
            extrude = next > e + 1e-9;
            e = next;
        }
        const bool working = spindle || extrude;
        if (motion == 2 || motion == 3) {
            // An arc in XY round I J from the start (or of radius R), Z going straight.
            double cx, cy;
            if (w.count('I') || w.count('J')) {
                cx = at[0] + w['I'] * unit;
                cy = at[1] + w['J'] * unit;
            } else if (w.count('R')) {
                const double r = w['R'] * unit, dx = to[0] - at[0], dy = to[1] - at[1], d = std::hypot(dx, dy);
                if (d < 1e-9 || d > 2 * std::fabs(r) + 1e-6) {
                    if (error) *error = "Line " + std::to_string(lineNo) + ": an arc with a radius too small";
                    return {};
                }
                const double h = std::sqrt(std::max(0.0, r * r - d * d / 4)) * ((motion == 2) == (r > 0) ? -1.0 : 1.0);
                cx = at[0] + dx / 2 - h * dy / d;
                cy = at[1] + dy / 2 + h * dx / d;
            } else {
                if (error) *error = "Line " + std::to_string(lineNo) + ": an arc without I J or R";
                return {};
            }
            const double r = std::hypot(at[0] - cx, at[1] - cy);
            double a0 = std::atan2(at[1] - cy, at[0] - cx), a1 = std::atan2(to[1] - cy, to[0] - cx);
            const double twoPi = 2 * 3.14159265358979323846;
            double sweep = motion == 3 ? a1 - a0 : a0 - a1;
            while (sweep <= 1e-9) sweep += twoPi;
            if (std::hypot(to[0] - at[0], to[1] - at[1]) < 1e-9) sweep = twoPi;  // a whole circle
            const int pieces = std::max(1, static_cast<int>(std::ceil(sweep * r / std::max(0.01, arcPiece))));
            for (int k = 1; k <= pieces; ++k) {
                const double f = static_cast<double>(k) / pieces;
                const double a = a0 + (motion == 3 ? 1.0 : -1.0) * sweep * f;
                GcodeMove mv;
                mv.position = k == pieces ? to : std::array<double, 3>{cx + r * std::cos(a), cy + r * std::sin(a), at[2] + (to[2] - at[2]) * f};
                mv.speed = feed;
                mv.working = working;
                out.push_back(mv);
            }
        } else {
            GcodeMove mv;
            mv.position = to;
            mv.rapid = motion == 0;
            mv.speed = motion == 0 ? 0.0 : feed;
            mv.working = working && motion != 0;
            out.push_back(mv);
        }
        at = to;
        any = true;
    }
    if (!any && error) *error = "No moves in the G-code";
    return out;
}

std::string nextGcodePrefix(const Program& program) {
    for (int n = 1;; ++n) {
        const std::string prefix = "G" + std::to_string(n) + "_";
        if (std::none_of(program.points.begin(), program.points.end(), [&](const ProgramPoint& p) { return p.name.rfind(prefix, 0) == 0; })) return prefix;
    }
}

CurveAdded addGcode(const RobotModel& robot, Program& program, const std::vector<GcodeMove>& movesIn, const std::vector<double>& seed, const GcodeSettings& s) {
    CurveAdded out;
    // Short moves merged (a slicer's tiny segments): kept where the kind of move changes.
    std::vector<GcodeMove> moves;
    for (const auto& m : movesIn) {
        if (!moves.empty() && moves.back().rapid == m.rapid && moves.back().working == m.working && std::fabs(moves.back().speed - m.speed) < 1e-9) {
            const auto& p = moves.back().position;
            if (std::sqrt(std::pow(m.position[0] - p[0], 2) + std::pow(m.position[1] - p[1], 2) + std::pow(m.position[2] - p[2], 2)) < s.minimumStep) {
                moves.back().position = m.position;
                continue;
            }
        }
        moves.push_back(m);
    }
    if (moves.empty()) {
        out.problems.push_back("no moves");
        return out;
    }
    const Transform frame = frameOf(program, s.frame);
    // The tool's Z down the frame's Z: turned half round about the frame's X, then by 'spin'.
    const Transform down = fromRpy(0, 0, 0, 180.0, 0.0, s.spin);
    const std::size_t n = robot.axes().size();
    std::vector<double> q(seed.begin(), seed.begin() + static_cast<std::ptrdiff_t>(std::min(seed.size(), n)));
    q.resize(n, 0.0);
    bool on = false;
    out.manipulability = 1e300;
    for (std::size_t i = 0; i < moves.size(); ++i) {
        const auto& mv = moves[i];
        Transform pose = frame * Transform::translation(mv.position[0], mv.position[1], mv.position[2]) * down;
        const IkResult ik = inverse(robot, pose, q, program.tool);
        const std::string name = s.prefix + std::to_string(i + 1);
        if (!ik.reached) {
            out.problems.push_back(name + ": out of the robot's reach (" + fixed(ik.positionError, 1) + " mm off) - G-code move " + std::to_string(i + 1));
            return out;
        }
        q = ik.axes;
        out.manipulability = std::min(out.manipulability, manipulability(robot, q, program.tool));
        std::vector<double> full = q;
        full.insert(full.end(), s.externals.begin(), s.externals.end());
        bool replaced = false;
        for (auto& p : program.points) {
            if (p.name == name) p.axes = full, replaced = true;
        }
        if (!replaced) program.points.push_back({name, full});
        ++out.points;
        if (s.output > 0 && mv.working != on) {
            ProgramStep io;
            io.type = StepType::Output;
            io.output = s.output;
            io.value = mv.working;
            program.steps.push_back(io);
            ++out.steps;
            on = mv.working;
        }
        ProgramStep st;
        st.type = i == 0 ? StepType::PTP : StepType::LIN;
        st.point = name;
        st.speed = i == 0 ? 50.0 : (mv.rapid || mv.speed <= 0 ? s.rapidSpeed : mv.speed);
        st.blend = i + 1 < moves.size() ? s.blend : 0.0;
        st.base = s.frame;
        if (i == 0) st.comment = "G-code " + s.prefix.substr(0, s.prefix.size() - 1) + ": " + std::to_string(moves.size()) + " moves";
        program.steps.push_back(st);
        ++out.steps;
    }
    if (s.output > 0 && on) {
        ProgramStep io;
        io.type = StepType::Output;
        io.output = s.output;
        io.value = false;
        program.steps.push_back(io);
        ++out.steps;
    }
    return out;
}

std::optional<CsvCurve> curveFromCsv(const std::string& text, std::string* error) {
    CsvCurve out;
    std::istringstream in(text);
    int lineNo = 0;
    bool sawData = false;
    for (std::string line; std::getline(in, line);) {
        ++lineNo;
        std::string t = line;
        for (char& ch : t) {
            if (ch == ',' || ch == ';' || ch == '\t' || ch == '\r') ch = ' ';
        }
        const auto first = t.find_first_not_of(' ');
        if (first == std::string::npos || t[first] == '#') continue;
        std::istringstream v(t);
        std::vector<double> nums;
        std::string word;
        bool words = false;
        while (v >> word) {
            char* end = nullptr;
            const double x = std::strtod(word.c_str(), &end);
            if (end == word.c_str() || *end != '\0') {
                words = true;
                break;
            }
            nums.push_back(x);
        }
        if (words) {
            if (!sawData) continue;  // a header
            if (error) *error = "Line " + std::to_string(lineNo) + ": not a number";
            return std::nullopt;
        }
        if (nums.size() < 3) {
            if (error) *error = "Line " + std::to_string(lineNo) + ": x, y, z wanted";
            return std::nullopt;
        }
        sawData = true;
        out.positions.push_back({nums[0], nums[1], nums[2]});
        if (nums.size() >= 6) {
            const double l = std::sqrt(nums[3] * nums[3] + nums[4] * nums[4] + nums[5] * nums[5]);
            if (l < 1e-12) {
                if (error) *error = "Line " + std::to_string(lineNo) + ": the normal is 0";
                return std::nullopt;
            }
            out.normals.push_back({nums[3] / l, nums[4] / l, nums[5] / l});
        }
    }
    if (out.positions.empty()) {
        if (error) *error = "No points in the file";
        return std::nullopt;
    }
    if (!out.normals.empty() && out.normals.size() != out.positions.size()) {
        if (error) *error = "Give the normal (i, j, k) for every point or for none";
        return std::nullopt;
    }
    return out;
}

std::string conveyorText(const Conveyor& c) {
    std::ostringstream out;
    out.precision(10);
    out << "conveyor|" << c.name << "\ndirection|" << c.direction[0] << " " << c.direction[1] << " " << c.direction[2] << "\nspeed|" << c.speed
        << "\ntravel|" << c.travel << "\npitch|" << c.pitch << "\noutput|" << c.output << "\nsensor|" << c.sensor << "\n";
    if (c.feed > 0) out << "feed|" << c.feed << "\n";
    if (c.hasStart) out << "start|" << c.start[0] << " " << c.start[1] << " " << c.start[2] << "\n";
    for (const auto& p : c.parts) out << "part|" << p << "\n";
    return out.str();
}

std::string cameraText(const CellCamera& c) {
    std::ostringstream out;
    out.precision(10);
    out << "camera|" << c.name << "\nposition|" << c.position[0] << " " << c.position[1] << " " << c.position[2] << "\ntarget|" << c.target[0] << " "
        << c.target[1] << " " << c.target[2] << "\nup|" << c.up[0] << " " << c.up[1] << " " << c.up[2] << "\nfov|" << c.fieldOfView << "\nsize|" << c.width << " "
        << c.height << "\nrange|" << c.nearest << " " << c.farthest << "\nmount|" << c.mount << "\ndepth|" << (c.depth ? 1 : 0) << "\n";
    return out.str();
}

std::optional<CellCamera> cameraFromText(const std::string& text) {
    CellCamera c;
    std::istringstream in(text);
    std::string line;
    bool any = false;
    while (std::getline(in, line)) {
        const auto bar = line.find('|');
        if (bar == std::string::npos) continue;
        const std::string key = line.substr(0, bar), value = line.substr(bar + 1);
        std::istringstream v(value);
        if (key == "camera") c.name = value, any = true;
        else if (key == "position") v >> c.position[0] >> c.position[1] >> c.position[2];
        else if (key == "target") v >> c.target[0] >> c.target[1] >> c.target[2];
        else if (key == "up") v >> c.up[0] >> c.up[1] >> c.up[2];
        else if (key == "fov") v >> c.fieldOfView;
        else if (key == "size") v >> c.width >> c.height;
        else if (key == "range") v >> c.nearest >> c.farthest;
        else if (key == "mount") c.mount = value;
        else if (key == "depth") c.depth = value == "1";
    }
    if (!any) return std::nullopt;
    c.fieldOfView = std::clamp(c.fieldOfView, 1.0, 170.0);
    c.width = std::clamp(c.width, 8, 8192);
    c.height = std::clamp(c.height, 8, 8192);
    return c;
}

std::optional<Conveyor> conveyorFromText(const std::string& text) {
    Conveyor c;
    std::istringstream in(text);
    std::string line;
    bool any = false;
    while (std::getline(in, line)) {
        const auto bar = line.find('|');
        if (bar == std::string::npos) continue;
        const std::string key = line.substr(0, bar), value = line.substr(bar + 1);
        std::istringstream v(value);
        if (key == "conveyor") c.name = value, any = true;
        else if (key == "direction") v >> c.direction[0] >> c.direction[1] >> c.direction[2];
        else if (key == "speed") v >> c.speed;
        else if (key == "travel") v >> c.travel;
        else if (key == "pitch") v >> c.pitch;
        else if (key == "output") v >> c.output;
        else if (key == "sensor") v >> c.sensor;
        else if (key == "part") c.parts.push_back(value);
        else if (key == "feed") v >> c.feed;
        else if (key == "start") c.hasStart = static_cast<bool>(v >> c.start[0] >> c.start[1] >> c.start[2]);
    }
    const double l = std::sqrt(c.direction[0] * c.direction[0] + c.direction[1] * c.direction[1] + c.direction[2] * c.direction[2]);
    if (!any || l < 1e-9) return std::nullopt;
    for (double& d : c.direction) d /= l;
    return c;
}

double ConveyorTrack::at(double t) const {
    if (keys.empty()) return s0;
    if (t <= keys.front().first) return keys.front().second;
    for (std::size_t k = 1; k < keys.size(); ++k) {
        if (t <= keys[k].first) {
            const auto& [t0, a] = keys[k - 1];
            const auto& [t1, b] = keys[k];
            return t1 > t0 ? a + (b - a) * (t - t0) / (t1 - t0) : b;
        }
    }
    return keys.back().second;
}

ConveyorSim::ConveyorSim(std::vector<ConveyorSetup> conveyors) {
    for (auto& c : conveyors) {
        Belt b;
        b.setup = c;
        b.running = c.output == 0;
        for (const auto& p : c.parts) {
            Part part{p.name, p.s, p.s, true, {{0.0, p.s}}, {}, false, -1.0, 0.0};
            if (c.feed > 0) {
                // A feeder's parts wait off the belt; the first goes on at once.
                part.on = false;
                part.waiting = true;
                part.shown.push_back({0.0, false});
            }
            b.parts.push_back(std::move(part));
        }
        m_belts.push_back(std::move(b));
    }
}

void ConveyorSim::advance(double t) {
    const double dt = 0.01;
    while (m_t < t - 1e-12) {
        const double step = std::min(dt, t - m_t);
        m_t += step;
        for (auto& b : m_belts) {
            // A feeder puts its next part on when it is time and the place where it goes on is clear.
            if (b.setup.feed > 0 && (b.running || m_t <= step + 1e-12) && m_t - step >= b.nextFeed - 1e-12) {
                Part* next = nullptr;
                double nearest = 1e300;
                for (auto& p : b.parts) {
                    if (p.waiting && !next) next = &p;
                    if (p.on) nearest = std::min(nearest, std::abs(p.s - (next ? next->s0 : p.s0)));
                }
                if (next && nearest >= b.setup.pitch - 1e-6) {
                    next->waiting = false;
                    next->on = true;
                    next->s = next->s0;
                    next->keys.push_back({m_t - step, next->s});
                    next->shown.push_back({m_t - step, true});
                    b.nextFeed = m_t - step + b.setup.feed;
                }
            }
            if (!b.running || b.setup.speed <= 0) continue;
            // From the front: each goes on as far as the end, or the one before it less the pitch.
            std::vector<Part*> on;
            for (auto& p : b.parts) {
                if (p.on) on.push_back(&p);
            }
            std::sort(on.begin(), on.end(), [](const Part* x, const Part* y) { return x->s > y->s; });
            double limit = 0.0;
            for (Part* p : on) {
                const double next = std::min(p->s + b.setup.speed * step, limit);
                if (next > p->s + 1e-9) {
                    if (p->keys.empty() || p->keys.back().first < m_t - step - 1e-9 || std::abs(p->keys.back().second - p->s) > 1e-9) p->keys.push_back({m_t - step, p->s});
                    p->s = next;
                    p->keys.push_back({m_t, p->s});
                }
                limit = std::min(limit, p->s) - b.setup.pitch;
            }
        }
    }
    // Keys every step are many: keep those where the speed changes.
    for (auto& b : m_belts) {
        for (auto& p : b.parts) {
            auto& k = p.keys;
            if (k.size() < 3) continue;
            std::vector<std::pair<double, double>> kept{k.front()};
            for (std::size_t i = 1; i + 1 < k.size(); ++i) {
                const auto& a = kept.back();
                const auto& c = k[i + 1];
                const double expected = c.first > a.first ? a.second + (c.second - a.second) * (k[i].first - a.first) / (c.first - a.first) : c.second;
                if (std::abs(expected - k[i].second) > 1e-6) kept.push_back(k[i]);
            }
            kept.push_back(k.back());
            k = std::move(kept);
        }
    }
}

void ConveyorSim::setOutput(int output, bool on, double t) {
    advance(t);
    if (output >= 0 && static_cast<std::size_t>(output) < m_outputs.size()) m_outputs[static_cast<std::size_t>(output)] = on;
    for (auto& b : m_belts) {
        if (b.setup.output == output) b.running = on;
    }
}

void ConveyorSim::take(const std::string& part, double t) {
    advance(t);
    for (auto& b : m_belts) {
        for (auto& p : b.parts) {
            if (p.name == part) p.on = false;
        }
    }
}

void ConveyorSim::drop(const std::string& part, std::size_t belt, double s, double t) {
    advance(t);
    if (belt >= m_belts.size()) return;
    take(part, t);
    for (auto& b : m_belts) {
        auto it = std::find_if(b.parts.begin(), b.parts.end(), [&](const Part& p) { return p.name == part; });
        if (&b == &m_belts[belt]) {
            if (it == b.parts.end()) {
                b.parts.push_back({part, s, s, true, {{t, s}}, {}, false, t, s});
            } else {
                it->on = true;
                it->waiting = false;
                it->s = s;
                it->keys.push_back({t, s});
                it->dropT = t;
                it->dropS = s;
            }
        }
    }
}

void ConveyorSim::show(const std::string& part, bool shown, double t) {
    advance(t);
    for (auto& b : m_belts) {
        for (auto& p : b.parts) {
            if (p.name != part) continue;
            if (shown && !p.on) {
                // Fed in again where it first stood.
                p.s = p.s0;
                p.keys.push_back({t, p.s});
            }
            p.on = shown;
        }
    }
}

bool ConveyorSim::hasSensor(int n) const {
    return std::any_of(m_belts.begin(), m_belts.end(), [&](const Belt& b) { return b.setup.sensor == n && n > 0; });
}

bool ConveyorSim::input(int n) const {
    for (const auto& b : m_belts) {
        if (b.setup.sensor != n || n <= 0) continue;
        for (const auto& p : b.parts) {
            if (p.on && p.s > -0.5) return true;
        }
    }
    return false;
}

std::optional<double> ConveyorSim::whenInput(int n, bool value, double t, double limit) const {
    ConveyorSim ahead = *this;
    ahead.advance(t);
    for (double waited = 0.0; waited <= limit + 1e-9; waited += 0.01) {
        if (ahead.input(n) == value) return t + waited;
        ahead.advance(t + waited + 0.01);
    }
    return std::nullopt;
}

std::vector<ConveyorTrack> ConveyorSim::tracks() const {
    std::vector<ConveyorTrack> out;
    for (const auto& b : m_belts) {
        for (const auto& p : b.parts) {
            ConveyorTrack track{p.name, b.setup.direction, p.s0, p.keys, p.shown, p.dropT, p.dropS};
            out.push_back(std::move(track));
        }
    }
    return out;
}

namespace {

void expandInto(const Program& program, const std::vector<Program>& library, const std::string& prefix, int depth, int originStep, Program& out,
                std::vector<int>& origin, std::vector<std::string>& problems, std::vector<std::string>& stack) {
    // This program's own tool and frame, and its named ones, under its prefix (the main one keeps its names).
    const std::string ownTool = prefix.empty() ? std::string() : prefix + "#tool";
    const std::string ownBase = prefix.empty() ? std::string() : prefix + "#base";
    if (!prefix.empty()) {
        out.tools.push_back({ownTool, program.tool});
        out.bases.push_back({ownBase, program.base});
        for (const auto& t : program.tools) out.tools.push_back({prefix + t.name, t.frame});
        for (const auto& b : program.bases) out.bases.push_back({prefix + b.name, b.frame});
        for (const auto& pt : program.points) out.points.push_back({prefix + pt.name, pt.axes});
    }
    for (std::size_t i = 0; i < program.steps.size(); ++i) {
        const ProgramStep& st = program.steps[i];
        const int from = depth == 0 ? static_cast<int>(i) : originStep;
        if (st.type != StepType::Call) {
            ProgramStep copy = st;
            if (!prefix.empty()) {
                if (!copy.point.empty()) copy.point = prefix + copy.point;
                if (!copy.via.empty()) copy.via = prefix + copy.via;
                copy.tool = copy.tool.empty() ? ownTool : prefix + copy.tool;
                copy.base = copy.base.empty() ? ownBase : prefix + copy.base;
            }
            out.steps.push_back(copy);
            origin.push_back(from);
            continue;
        }
        const Program* called = nullptr;
        for (const auto& p : library) {
            if (p.name == st.text && p.robot == program.robot) called = &p;
        }
        if (!called) {
            problems.push_back("step " + std::to_string(from + 1) + ": no program " + st.text + " of robot " + program.robot + " to call");
            continue;
        }
        if (std::find(stack.begin(), stack.end(), called->name) != stack.end() || depth >= 8) {
            problems.push_back("step " + std::to_string(from + 1) + ": " + st.text + " calls itself (round and round)");
            continue;
        }
        if (called->externals.size() != out.externals.size()) {
            problems.push_back("step " + std::to_string(from + 1) + ": " + st.text + " has other external axes than " + out.name);
            continue;
        }
        stack.push_back(called->name);
        expandInto(*called, library, prefix + called->name + ".", depth + 1, from, out, origin, problems, stack);
        stack.pop_back();
    }
}

}  // namespace

Program expandCalls(const Program& program, const std::vector<Program>& library, std::vector<int>* origin, std::vector<std::string>* problems) {
    Program out = program;
    out.steps.clear();
    std::vector<int> from;
    std::vector<std::string> found;
    std::vector<std::string> stack{program.name};
    expandInto(program, library, std::string(), 0, 0, out, from, found, stack);
    if (origin) *origin = from;
    if (problems) problems->insert(problems->end(), found.begin(), found.end());
    return out;
}

Program withHome(const Program& program, std::size_t axes) {
    const bool any = std::any_of(program.steps.begin(), program.steps.end(), [](const ProgramStep& s) { return s.type == StepType::Home; });
    if (!any) return program;
    Program out = program;
    if (!out.find("HOME")) {
        std::vector<double> zero(axes, 0.0);
        for (std::size_t k = 0; k < out.externals.size(); ++k) zero.push_back(0.0);
        out.points.push_back({"HOME", zero});
    }
    for (auto& s : out.steps) {
        if (s.type != StepType::Home) continue;
        s.type = StepType::PTP;
        s.point = "HOME";
        if (s.speed <= 0) s.speed = 100;
    }
    return out;
}

ProgramRun runProgram(const RobotModel& robot, const Program& program, const std::vector<Program>& library, const std::vector<double>& start, double dt,
                      const std::vector<ExternalAxis>& externals, const std::vector<ConveyorSetup>& conveyors, const DropOnto& drop) {
    const bool calls = std::any_of(program.steps.begin(), program.steps.end(), [](const ProgramStep& s) { return s.type == StepType::Call; });
    if (!calls) return runProgram(robot, program, start, dt, externals, conveyors, drop);
    std::vector<int> origin;
    std::vector<std::string> problems;
    const Program whole = expandCalls(program, library, &origin, &problems);
    ProgramRun run = runProgram(robot, whole, start, dt, externals, conveyors, drop);
    const auto mainStep = [&](int k) { return k >= 0 && static_cast<std::size_t>(k) < origin.size() ? origin[static_cast<std::size_t>(k)] : k; };
    for (auto& sample : run.samples) sample.step = mainStep(sample.step);
    for (auto& e : run.events) e.step = mainStep(e.step);
    std::vector<double> begin(program.steps.size(), -1.0), end(program.steps.size(), -1.0);
    for (std::size_t k = 0; k < run.stepStart.size() && k < origin.size(); ++k) {
        const auto m = static_cast<std::size_t>(origin[k]);
        if (begin[m] < 0) begin[m] = run.stepStart[k];
        end[m] = std::max(end[m], k < run.stepEnd.size() ? run.stepEnd[k] : run.stepStart[k]);
    }
    // A call that found nothing takes no time, where the step before it ended.
    double last = 0.0;
    for (std::size_t m = 0; m < begin.size(); ++m) {
        if (begin[m] < 0) begin[m] = end[m] = last;
        last = end[m];
    }
    run.stepStart = begin;
    run.stepEnd = end;
    run.problems.insert(run.problems.begin(), problems.begin(), problems.end());
    run.ok = run.problems.empty();
    return run;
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

namespace {

Transform axisMotion(const ExternalAxis& e, double value) {
    const auto& p = e.point;
    const auto& d = e.direction;
    const double l = std::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
    if (l < 1e-12) return {};
    if (!e.revolute) return Transform::translation(d[0] / l * value, d[1] / l * value, d[2] / l * value);
    return Transform::translation(p[0], p[1], p[2]) * Transform::rotation(d[0], d[1], d[2], value * kDeg) * Transform::translation(-p[0], -p[1], -p[2]);
}

// The rails' motion of the robot's base, and the positioners' of the work, for the external values
// (after 'n' robot axes in 'axes').
Transform railsAt(const std::vector<ExternalAxis>& externals, const std::vector<double>& axes, std::size_t n) {
    Transform t;
    for (std::size_t k = 0; k < externals.size(); ++k) {
        if (externals[k].carriesRobot) t = t * axisMotion(externals[k], n + k < axes.size() ? axes[n + k] : 0.0);
    }
    return t;
}
Transform positionersAt(const std::vector<ExternalAxis>& externals, const std::vector<double>& axes, std::size_t n) {
    Transform t;
    for (std::size_t k = 0; k < externals.size(); ++k) {
        if (!externals[k].carriesRobot) t = t * axisMotion(externals[k], n + k < axes.size() ? axes[n + k] : 0.0);
    }
    return t;
}

}  // namespace

Transform toolInWork(const RobotModel& robot, const Transform& tool, const std::vector<double>& axes, const std::vector<ExternalAxis>& externals) {
    const std::size_t n = robot.axes().size();
    std::vector<double> arm(axes.begin(), axes.begin() + static_cast<std::ptrdiff_t>(std::min(n, axes.size())));
    return positionersAt(externals, axes, n).inverse() * railsAt(externals, axes, n) * flangePose(robot, arm) * tool;
}

Transform toolInWork(const RobotModel& robot, const Program& program, const std::vector<double>& axes, const std::vector<ExternalAxis>& externals) {
    return toolInWork(robot, program.tool, axes, externals);
}

ProgramRun runProgram(const RobotModel& robot, const Program& programIn, const std::vector<double>& start, double dt,
                      const std::vector<ExternalAxis>& externals, const std::vector<ConveyorSetup>& conveyors, const DropOnto& drop) {
    const Program program = withHome(programIn, robot.axes().size());
    ProgramRun run;
    ConveyorSim belts(conveyors);
    std::vector<std::string> takenOff;  // gripped, still where the belt has them
    std::vector<std::string> heldNow;   // what the robot holds
    // A part first shown is not on its belt until then.
    {
        std::vector<std::string> seen;
        for (const auto& st : program.steps) {
            if ((st.type != StepType::Show && st.type != StepType::Hide) || std::find(seen.begin(), seen.end(), st.part) != seen.end()) continue;
            seen.push_back(st.part);
            if (st.type == StepType::Show) belts.show(st.part, false, 0.0);
        }
    }
    dt = std::clamp(dt, 0.001, 0.1);
    const auto main = robot.axes();
    const std::size_t n = main.size();
    const std::size_t m = externals.size();
    const std::size_t N = n + m;
    std::vector<double> q = start;
    q.resize(N, 0.0);
    const auto externalSpeed = [](const ExternalAxis& e) { return e.speed > 0 ? e.speed : (e.revolute ? 90.0 : 500.0); };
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
    const auto pointAxes = [&](const std::string& name, int stepIndex, std::vector<double>& out) {
        const ProgramPoint* p = program.find(name);
        if (!p) {
            run.problems.push_back("step " + std::to_string(stepIndex + 1) + ": no point " + name);
            return false;
        }
        out = p->axes;
        out.resize(N, 0.0);
        for (std::size_t k = 0; k < m; ++k) {
            const ExternalAxis& e = externals[k];
            if (out[n + k] < e.low - 1e-6 || out[n + k] > e.high + 1e-6) {
                run.problems.push_back("step " + std::to_string(stepIndex + 1) + ": " + name + " has " + e.name + " at " + fixed(out[n + k], 1) + ", outside its " +
                                       fixed(e.low, 0) + " .. " + fixed(e.high, 0));
                return false;
            }
        }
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
            for (std::size_t k = 0; k < m; ++k) {
                const double v = externalSpeed(externals[k]) * share;
                const Trapezoid t = trapezoid(target[n + k] - q[n + k], v, v / rampBase);
                if (t.total > slowest.total) slowest = t;
            }
            Segment s;
            s.step = si;
            s.ramp = slowest.ramp;
            const int count = std::max(1, static_cast<int>(std::ceil(slowest.total / dt)));
            for (int f = 0; f <= count; ++f) {
                const double a = profile(f * dt, count * dt, slowest.ramp * count * dt / std::max(slowest.total, 1e-9));
                std::vector<double> x(N);
                for (std::size_t k = 0; k < N; ++k) x[k] = q[k] + a * (target[k] - q[k]);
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
            const Transform& stepTool = program.toolOf(step);
            const auto poseWith = [&](const std::vector<double>& axes) { return toolInWork(robot, stepTool, axes, externals); };
            const Transform from = poseWith(q), to = poseWith(target);
            const auto p0 = position(from), p1 = position(to);
            const auto q0 = quaternionOf(from), q1 = quaternionOf(to);
            // The path: a line, or the arc through the via point.
            double length = distance(p0, p1);
            std::array<double, 3> centre{}, u{}, w{};
            double radius = 0.0, sweep = 0.0;
            bool arc = false;
            if (step.type == StepType::CIRC) {
                const auto pv = position(poseWith(via));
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
            Trapezoid t = tl.total >= tr.total ? tl : tr;
            for (std::size_t k = 0; k < m; ++k) {
                const double ve = externalSpeed(externals[k]);
                const Trapezoid te = trapezoid(target[n + k] - q[n + k], ve, ve / rampBase);
                if (te.total > t.total) t = te;
            }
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
                Transform goal = fromQuaternion(slerp(q0, q1, a), p);
                // The external axes going over together; the robot's flange where the work wants it.
                std::vector<double> e(N, 0.0);
                for (std::size_t k = 0; k < m; ++k) e[n + k] = q[n + k] + a * (target[n + k] - q[n + k]);
                if (m > 0) goal = railsAt(externals, e, n).inverse() * positionersAt(externals, e, n) * goal;
                std::vector<double> x;
                if (f == 0) {
                    x = q;
                } else {
                    std::vector<double> arm(seed.begin(), seed.begin() + static_cast<std::ptrdiff_t>(n));
                    const IkResult ik = inverse(robot, goal, arm, stepTool);
                    if (!ik.reached) {
                        run.problems.push_back("step " + std::to_string(i + 1) + ": " + toString(step.type) + " to " + step.point +
                                               " leaves the robot's reach (or meets an axis limit) at " + fixed(100.0 * a, 0) + " % of the way");
                        stopped = true;
                        break;
                    }
                    x = ik.axes;
                    x.resize(N, 0.0);
                    for (std::size_t k = 0; k < m; ++k) x[n + k] = e[n + k];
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
            e.value = step.type == StepType::Output || step.type == StepType::WaitInput || step.type == StepType::Place ? step.value : step.type == StepType::Grip;
            e.text = step.text;
            if (step.type == StepType::Wait) {
                seconds = std::max(0.0, step.seconds);
            } else if (step.type == StepType::Show || step.type == StepType::Hide) {
                belts.show(step.part, step.type == StepType::Show, clock);
                run.events.push_back(e);
            } else if (step.type == StepType::Place) {
                belts.take(step.part, clock);  // put somewhere else: off any belt, out of the robot's hand
                std::erase(heldNow, step.part);
                run.events.push_back(e);
            } else if (step.type == StepType::WaitInput && belts.hasSensor(step.output)) {
                // A conveyor's sensor: until a part gets there (or leaves).
                const auto when = belts.whenInput(step.output, step.value, clock, 600.0);
                if (!when) run.problems.push_back("step " + std::to_string(i + 1) + ": input " + std::to_string(step.output) + " never comes " + (step.value ? "on" : "off"));
                seconds = when ? *when - clock : 0.0;
                run.events.push_back(e);
            } else if (step.type == StepType::Message || step.type == StepType::Pause || step.type == StepType::WaitInput || step.type == StepType::Call) {
                // The operator or the signal: as long as the step says (0: at once).
                seconds = std::max(0.0, step.seconds);
                if (step.type == StepType::Call) {
                    run.warnings.push_back("step " + std::to_string(i + 1) + ": calls " + step.text + ", not run here (run with the robot's programs)");
                }
                run.events.push_back(e);
            } else {
                seconds = step.type == StepType::Output ? 0.0 : std::max(0.0, step.seconds > 0 ? step.seconds : 0.3);
                if (step.type == StepType::Output) belts.setOutput(step.output, step.value, clock);
                if (step.type == StepType::Grip) takenOff.push_back(step.part);  // off its belt once the robot moves it away
                if (step.type == StepType::Release && drop) {
                    // Let go over a belt: it goes on with it.
                    for (const auto& part : heldNow) {
                        if (const auto onto = drop(part, q)) belts.drop(part, onto->first, onto->second, clock + seconds);
                    }
                }
                if (step.type == StepType::Grip) heldNow.push_back(step.part);
                if (step.type == StepType::Release) {
                    if (step.part.empty()) heldNow.clear();
                    else std::erase(heldNow, step.part);
                }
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
        if ((step.type == StepType::PTP || step.type == StepType::LIN || step.type == StepType::CIRC) && !takenOff.empty()) {
            // Lifted away: the belt goes on without it.
            for (const auto& part : takenOff) belts.take(part, clock);
            takenOff.clear();
        }
    }
    run.ok = run.problems.empty();
    while (run.stepEnd.size() < run.stepStart.size()) run.stepEnd.push_back(clock);
    belts.advance(clock);
    run.conveyed = belts.tracks();
    // The samples: each segment's change added on from where the robot stood.
    run.duration = clock;
    const int count = static_cast<int>(std::ceil(clock / dt - 1e-9));
    std::vector<double> origin = start;
    origin.resize(N, 0.0);
    for (int f = 0; f <= count; ++f) {
        const double t = std::min(clock, f * dt);
        ProgramSample sample;
        sample.t = t;
        sample.axes = origin;
        for (const Segment& s : segments) {
            if (s.path.empty() || t < s.start - 1e-9) continue;
            const double local = t - s.start;
            const std::size_t at = std::min(s.path.size() - 1, static_cast<std::size_t>(std::llround(local / dt)));
            for (std::size_t k = 0; k < N; ++k) sample.axes[k] += s.path[at][k] - s.path.front()[k];
            if (local <= s.duration(dt) + 1e-9) sample.step = s.step;
        }
        run.samples.push_back(std::move(sample));
    }
    return run;
}

Transform surfacePose(const std::array<double, 3>& p, const std::array<double, 3>& n, const std::array<double, 3>& along, double lead, double work, double spin) {
    const auto norm = [](std::array<double, 3> v) {
        const double l = std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
        if (l > 1e-12) {
            for (double& x : v) x /= l;
        }
        return v;
    };
    const auto z = norm({-n[0], -n[1], -n[2]});
    std::array<double, 3> x = along;
    const double d = x[0] * z[0] + x[1] * z[1] + x[2] * z[2];
    for (int k = 0; k < 3; ++k) x[k] -= d * z[k];
    if (std::sqrt(x[0] * x[0] + x[1] * x[1] + x[2] * x[2]) < 1e-9) {
        // No direction along: any square to Z.
        x = std::fabs(z[0]) < 0.9 ? std::array<double, 3>{1, 0, 0} : std::array<double, 3>{0, 1, 0};
        const double e = x[0] * z[0] + x[1] * z[1] + x[2] * z[2];
        for (int k = 0; k < 3; ++k) x[k] -= e * z[k];
    }
    x = norm(x);
    const std::array<double, 3> y{z[1] * x[2] - z[2] * x[1], z[2] * x[0] - z[0] * x[2], z[0] * x[1] - z[1] * x[0]};
    Transform t;
    t.m = {x[0], y[0], z[0], p[0], x[1], y[1], z[1], p[1], x[2], y[2], z[2], p[2]};
    return t * Transform::rotation(0, 1, 0, lead * kDeg) * Transform::rotation(1, 0, 0, work * kDeg) * Transform::rotation(0, 0, 1, spin * kDeg);
}

std::string nextCurvePrefix(const Program& program) {
    for (int k = 1;; ++k) {
        const std::string prefix = "C" + std::to_string(k) + "_";
        bool used = false;
        for (const auto& pt : program.points) used = used || pt.name.rfind(prefix, 0) == 0;
        if (!used) return prefix;
    }
}

CurveAdded addCurve(const RobotModel& robot, Program& program, const std::vector<std::array<double, 3>>& positions,
                    const std::vector<std::array<double, 3>>& normals, const std::vector<double>& seed, const CurveSettings& s) {
    CurveAdded out;
    if (positions.empty()) {
        out.problems.push_back("the path has no points");
        return out;
    }
    const auto offset = [&](const Transform& t, double d) {
        Transform o = t;
        for (int k = 0; k < 3; ++k) o.m[static_cast<std::size_t>(k * 4 + 3)] -= t.m[static_cast<std::size_t>(k * 4 + 2)] * d;
        return o;
    };
    // The points' axes for a turn about the tool's Z, each from the one before; the least
    // manipulability along them.
    struct Solution {
        bool ok = false;
        std::vector<ProgramPoint> points;
        double worst = 0.0;
        std::string problem;
        std::size_t poses = 0;
    };
    const auto solve = [&](double spin) {
        Solution sol;
        std::vector<Transform> poses;
        for (std::size_t i = 0; i < positions.size(); ++i) {
            const auto& a = positions[i == 0 ? 0 : i - 1];
            const auto& b = positions[i + 1 < positions.size() ? i + 1 : i];
            std::array<double, 3> along{b[0] - a[0], b[1] - a[1], b[2] - a[2]};
            if (positions.size() == 1) along = {0, 0, 0};
            if (s.along.size() == positions.size()) along = s.along[i];
            poses.push_back(offset(surfacePose(positions[i], i < normals.size() ? normals[i] : std::array<double, 3>{0, 0, 1}, along, s.lead, s.work, spin), s.standoff));
        }
        sol.poses = poses.size();
        std::vector<std::pair<std::string, Transform>> wanted;
        if (s.approach > 0) wanted.push_back({s.prefix + "UP", offset(poses.front(), s.approach)});
        for (std::size_t i = 0; i < poses.size(); ++i) wanted.push_back({s.prefix + std::to_string(i + 1), poses[i]});
        if (s.approach > 0) wanted.push_back({s.prefix + "OUT", offset(poses.back(), s.approach)});
        std::vector<double> q(seed.begin(), seed.begin() + static_cast<std::ptrdiff_t>(std::min(seed.size(), robot.axes().size())));
        q.resize(robot.axes().size(), 0.0);
        sol.worst = 1e300;
        for (const auto& [name, pose] : wanted) {
            IkResult ik = inverse(robot, pose, q, program.tool);
            // A big turn from the last point (a corner): there in steps, each solved from the one before.
            for (int parts = 2; !ik.reached && parts <= 32; parts *= 2) {
                const Transform from = flangePose(robot, q) * program.tool;
                const auto q0 = quaternionOf(from), q1 = quaternionOf(pose);
                std::vector<double> step = q;
                bool ok = true;
                for (int k = 1; k <= parts && ok; ++k) {
                    const double f = static_cast<double>(k) / parts;
                    const std::array<double, 3> p{from.m[3] + f * (pose.m[3] - from.m[3]), from.m[7] + f * (pose.m[7] - from.m[7]), from.m[11] + f * (pose.m[11] - from.m[11])};
                    const IkResult part = inverse(robot, fromQuaternion(slerp(q0, q1, f), p), step, program.tool);
                    ok = part.reached;
                    if (ok) step = part.axes;
                    if (k == parts) ik = part;
                }
            }
            if (!ik.reached) {
                sol.problem = name + ": out of the robot's reach (" + fixed(ik.positionError, 1) + " mm, " + fixed(ik.angleError, 1) + " degrees off)";
                return sol;
            }
            // Its wrist must not turn round between neighbouring points (a flip on the way).
            double jump = 0.0;
            for (std::size_t k = 0; k < q.size() && !sol.points.empty(); ++k) jump = std::max(jump, std::fabs(ik.axes[k] - q[k]));
            q = ik.axes;
            sol.worst = std::min(sol.worst, manipulability(robot, q, program.tool) / (1.0 + std::max(0.0, jump - 45.0) / 10.0));
            std::vector<double> full = q;
            full.insert(full.end(), s.externals.begin(), s.externals.end());
            sol.points.push_back({name, full});
        }
        sol.ok = true;
        return sol;
    };
    Solution best = solve(s.spin);
    out.spin = s.spin;
    if (s.optimiseSpin) {
        for (int k = 1; k < 12; ++k) {
            const double spin = s.spin + 30.0 * k;
            Solution other = solve(spin);
            if (other.ok && (!best.ok || other.worst > best.worst * 1.05)) {
                best = std::move(other);
                out.spin = std::fmod(spin, 360.0);
            }
        }
    }
    if (!best.ok) {
        out.problems.push_back(best.problem);
        return out;
    }
    out.manipulability = best.worst;
    std::vector<ProgramPoint>& points = best.points;
    const std::size_t poseCount = best.poses;
    for (auto& p : points) {
        bool replaced = false;
        for (auto& existing : program.points) {
            if (existing.name == p.name) {
                existing.axes = p.axes;
                replaced = true;
            }
        }
        if (!replaced) program.points.push_back(p);
        ++out.points;
    }
    std::size_t i = 0;
    if (s.approach > 0) {
        ProgramStep st;
        st.type = StepType::PTP;
        st.point = points[i++].name;
        st.speed = s.approachSpeed;
        st.comment = "path " + s.prefix.substr(0, s.prefix.size() - 1) + ": approach";
        program.steps.push_back(st);
        ++out.steps;
    }
    for (std::size_t k = 0; k < poseCount; ++k) {
        ProgramStep st;
        st.type = StepType::LIN;
        st.point = points[i++].name;
        st.speed = k == 0 ? std::min(s.speed, 250.0) : s.speed;
        st.blend = k + 1 < poseCount ? s.blend : 0.0;
        program.steps.push_back(st);
        ++out.steps;
    }
    if (s.approach > 0) {
        ProgramStep st;
        st.type = StepType::LIN;
        st.point = points[i++].name;
        st.speed = 250.0;
        st.comment = "retract";
        program.steps.push_back(st);
        ++out.steps;
    }
    return out;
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

TcpCalibration calibrateTcp(const std::vector<Transform>& flanges) {
    TcpCalibration out;
    if (flanges.size() < 4) {
        out.problem = "needs at least 4 poses";
        return out;
    }
    // R_i t - P = -p_i, least squares over the 6 unknowns (t on the flange, P in the base).
    double a[6][6] = {};
    double b[6] = {};
    for (const auto& f : flanges) {
        for (int r = 0; r < 3; ++r) {
            double row[6];
            for (int c = 0; c < 3; ++c) row[c] = f.m[r * 4 + c];
            for (int c = 0; c < 3; ++c) row[3 + c] = r == c ? -1.0 : 0.0;
            const double rhs = -f.m[r * 4 + 3];
            for (int i = 0; i < 6; ++i) {
                for (int j = 0; j < 6; ++j) a[i][j] += row[i] * row[j];
                b[i] += row[i] * rhs;
            }
        }
    }
    // The turns between the poses: too alike and the tip is not determined.
    for (std::size_t i = 0; i < flanges.size(); ++i) {
        for (std::size_t j = i + 1; j < flanges.size(); ++j) {
            double tr = 0;
            for (int k = 0; k < 3; ++k) {
                for (int c = 0; c < 3; ++c) tr += flanges[i].m[k * 4 + c] * flanges[j].m[k * 4 + c];
            }
            out.spread = std::max(out.spread, std::acos(std::clamp((tr - 1.0) / 2.0, -1.0, 1.0)) * 57.29577951308232);
        }
    }
    // Gauss-Jordan with partial pivoting.
    double x[6];
    int idx[6] = {0, 1, 2, 3, 4, 5};
    (void)idx;
    double m[6][7];
    for (int i = 0; i < 6; ++i) {
        for (int j = 0; j < 6; ++j) m[i][j] = a[i][j];
        m[i][6] = b[i];
    }
    for (int c = 0; c < 6; ++c) {
        int piv = c;
        for (int r = c + 1; r < 6; ++r) {
            if (std::abs(m[r][c]) > std::abs(m[piv][c])) piv = r;
        }
        if (std::abs(m[piv][c]) < 1e-9) {
            out.problem = "the poses are too alike: turn the tool more between them";
            return out;
        }
        for (int j = 0; j < 7; ++j) std::swap(m[c][j], m[piv][j]);
        for (int r = 0; r < 6; ++r) {
            if (r == c) continue;
            const double k = m[r][c] / m[c][c];
            for (int j = c; j < 7; ++j) m[r][j] -= k * m[c][j];
        }
    }
    for (int i = 0; i < 6; ++i) x[i] = m[i][6] / m[i][i];
    out.tcp = {x[0], x[1], x[2]};
    out.point = {x[3], x[4], x[5]};
    for (const auto& f : flanges) {
        double e = 0;
        for (int r = 0; r < 3; ++r) {
            const double v = f.m[r * 4] * x[0] + f.m[r * 4 + 1] * x[1] + f.m[r * 4 + 2] * x[2] + f.m[r * 4 + 3] - x[3 + r];
            e += v * v;
        }
        out.errors.push_back(std::sqrt(e));
        out.maxError = std::max(out.maxError, out.errors.back());
    }
    if (out.spread < 20.0) {
        out.problem = "the poses turn less than 20 degrees from each other: the tip is not reliable";
        return out;
    }
    out.ok = true;
    return out;
}

std::optional<Transform> frameFrom3Points(const std::array<double, 3>& o, const std::array<double, 3>& px, const std::array<double, 3>& py) {
    const auto sub = [](const std::array<double, 3>& a, const std::array<double, 3>& b) { return std::array<double, 3>{a[0] - b[0], a[1] - b[1], a[2] - b[2]}; };
    const auto cross = [](const std::array<double, 3>& a, const std::array<double, 3>& b) {
        return std::array<double, 3>{a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
    };
    const auto unit = [](std::array<double, 3> v) -> std::optional<std::array<double, 3>> {
        const double l = std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
        if (l < 1e-6) return std::nullopt;
        return std::array<double, 3>{v[0] / l, v[1] / l, v[2] / l};
    };
    const auto x = unit(sub(px, o));
    if (!x) return std::nullopt;
    const auto z = unit(cross(*x, sub(py, o)));
    if (!z) return std::nullopt;
    const auto y = cross(*z, *x);
    Transform t;
    for (int r = 0; r < 3; ++r) {
        t.m[r * 4 + 0] = (*x)[r];
        t.m[r * 4 + 1] = y[r];
        t.m[r * 4 + 2] = (*z)[r];
        t.m[r * 4 + 3] = o[r];
    }
    return t;
}

bool freeMove(const std::vector<double>& from, const std::vector<double>& to, const std::function<bool(const std::vector<double>&)>& free,
              double resolution, int* checks) {
    double longest = 0.0;
    for (std::size_t k = 0; k < from.size() && k < to.size(); ++k) longest = std::max(longest, std::abs(to[k] - from[k]));
    const int n = std::max(1, static_cast<int>(std::ceil(longest / std::max(0.01, resolution))));
    // Halving order: a hit in the middle is found before the ends are walked.
    std::vector<int> order;
    for (int step = n; step >= 1; step /= 2) {
        for (int i = step; i < n; i += step) {
            if (std::find(order.begin(), order.end(), i) == order.end()) order.push_back(i);
        }
        if (step == 1) break;
    }
    order.push_back(n);
    std::vector<double> q(from.size());
    for (int i : order) {
        const double f = static_cast<double>(i) / n;
        for (std::size_t k = 0; k < q.size(); ++k) q[k] = from[k] + (k < to.size() ? (to[k] - from[k]) * f : 0.0);
        if (checks) ++*checks;
        if (!free(q)) return false;
    }
    return true;
}

PlannedPath planFreePath(const RobotModel& robot, const std::vector<double>& start, const std::vector<double>& goal,
                         const std::function<bool(const std::vector<double>&)>& isFree, const PlanOptions& o) {
    PlannedPath out;
    const auto begun = std::chrono::steady_clock::now();
    const auto elapsed = [&] { return std::chrono::duration<double>(std::chrono::steady_clock::now() - begun).count(); };
    const std::size_t dims = std::min(start.size(), goal.size());
    if (dims == 0) {
        out.problem = "no axes";
        return out;
    }
    const auto free = [&](const std::vector<double>& q) {
        ++out.checks;
        return isFree(q);
    };
    if (!free(start)) {
        out.problem = "the start already touches something";
        return out;
    }
    if (!free(goal)) {
        out.problem = "the goal touches something";
        return out;
    }
    if (freeMove(start, goal, free, o.resolution)) {
        out.ok = true;
        out.seconds = elapsed();
        return out;
    }
    std::vector<double> low(dims), high(dims);
    const auto axes = robot.axes();
    for (std::size_t k = 0; k < dims; ++k) {
        if (k < axes.size()) {
            low[k] = robot.joints[static_cast<std::size_t>(axes[k])].low;
            high[k] = robot.joints[static_cast<std::size_t>(axes[k])].high;
        } else {
            low[k] = std::min(start[k], goal[k]);
            high[k] = std::max(start[k], goal[k]);
        }
    }
    struct Tree {
        std::vector<std::vector<double>> q;
        std::vector<int> parent;
    };
    Tree a{{start}, {-1}}, b{{goal}, {-1}};
    std::mt19937 rng(o.seed);
    const double stepSize = 15.0;  // degrees: how far a branch grows at once
    const auto distance = [&](const std::vector<double>& x, const std::vector<double>& y) {
        double d = 0;
        for (std::size_t k = 0; k < dims; ++k) d += (x[k] - y[k]) * (x[k] - y[k]);
        return std::sqrt(d);
    };
    const auto nearest = [&](const Tree& t, const std::vector<double>& q) {
        int best = 0;
        double bd = 1e300;
        for (std::size_t i = 0; i < t.q.size(); ++i) {
            const double d = distance(t.q[i], q);
            if (d < bd) bd = d, best = static_cast<int>(i);
        }
        return best;
    };
    // Grows 't' towards 'q' step by step while clear; the last node reached (or -1).
    const auto connect = [&](Tree& t, const std::vector<double>& q, bool whole) {
        int at = nearest(t, q);
        int added = -1;
        for (;;) {
            const auto& from = t.q[static_cast<std::size_t>(at)];
            const double d = distance(from, q);
            std::vector<double> next = q;
            const bool last = d <= stepSize;
            if (!last) {
                for (std::size_t k = 0; k < dims; ++k) next[k] = from[k] + (q[k] - from[k]) * stepSize / d;
            }
            if (!freeMove(from, next, free, o.resolution)) return std::pair{added, false};
            t.q.push_back(next);
            t.parent.push_back(at);
            at = added = static_cast<int>(t.q.size() - 1);
            if (last) return std::pair{added, true};
            if (!whole) return std::pair{added, false};
        }
    };
    std::vector<std::vector<double>> path;
    bool found = false;
    while (!found) {
        if (out.samples >= o.maxSamples || elapsed() > o.maxSeconds) {
            out.problem = "no clear way found in " + std::to_string(out.samples) + " tries";
            out.seconds = elapsed();
            return out;
        }
        ++out.samples;
        std::vector<double> q(dims);
        for (std::size_t k = 0; k < dims; ++k) q[k] = std::uniform_real_distribution<double>(low[k], high[k])(rng);
        const auto [reached, done] = connect(a, q, false);
        (void)done;
        if (reached >= 0) {
            const auto target = a.q[static_cast<std::size_t>(reached)];
            const auto [met, joined] = connect(b, target, true);
            if (joined) {
                // a: start .. reached, b: met .. goal
                std::vector<std::vector<double>> first, second;
                for (int i = reached; i >= 0; i = a.parent[static_cast<std::size_t>(i)]) first.push_back(a.q[static_cast<std::size_t>(i)]);
                std::reverse(first.begin(), first.end());
                for (int i = b.parent[static_cast<std::size_t>(met)]; i >= 0; i = b.parent[static_cast<std::size_t>(i)]) second.push_back(b.q[static_cast<std::size_t>(i)]);
                path = first;
                path.insert(path.end(), second.begin(), second.end());
                found = true;
                break;
            }
            (void)met;
        }
        std::swap(a, b);
        // keep 'a' rooted at whichever tree; the path is put in order below
    }
    if (distance(path.front(), start) > 1e-9) std::reverse(path.begin(), path.end());
    // Shorten: jump straight wherever the way is clear, from the far end back.
    std::vector<std::vector<double>> shortened{path.front()};
    std::size_t i = 0;
    while (i + 1 < path.size()) {
        std::size_t j = path.size() - 1;
        while (j > i + 1 && !freeMove(path[i], path[j], free, o.resolution)) --j;
        shortened.push_back(path[j]);
        i = j;
    }
    // Then a few random shortcuts between points on the segments.
    for (int round = 0; round < 60 && shortened.size() > 2; ++round) {
        std::uniform_int_distribution<std::size_t> pick(0, shortened.size() - 2);
        std::size_t s0 = pick(rng), s1 = pick(rng);
        if (s0 == s1) continue;
        if (s0 > s1) std::swap(s0, s1);
        const double f0 = std::uniform_real_distribution<double>(0, 1)(rng), f1 = std::uniform_real_distribution<double>(0, 1)(rng);
        std::vector<double> p0(dims), p1(dims);
        for (std::size_t k = 0; k < dims; ++k) {
            p0[k] = shortened[s0][k] + (shortened[s0 + 1][k] - shortened[s0][k]) * f0;
            p1[k] = shortened[s1][k] + (shortened[s1 + 1][k] - shortened[s1][k]) * f1;
        }
        // Each new piece checked as it will be moved, the pieces of the old segments too.
        if (!freeMove(shortened[s0], p0, free, o.resolution) || !freeMove(p0, p1, free, o.resolution) ||
            !freeMove(p1, shortened[s1 + 1], free, o.resolution))
            continue;
        std::vector<std::vector<double>> next(shortened.begin(), shortened.begin() + static_cast<std::ptrdiff_t>(s0 + 1));
        next.push_back(p0);
        next.push_back(p1);
        next.insert(next.end(), shortened.begin() + static_cast<std::ptrdiff_t>(s1 + 1), shortened.end());
        // Only keep it when it is shorter.
        const auto length = [&](const std::vector<std::vector<double>>& w) {
            double l = 0;
            for (std::size_t k = 1; k < w.size(); ++k) l += distance(w[k - 1], w[k]);
            return l;
        };
        if (length(next) < length(shortened) - 1e-6) shortened = next;
    }
    // Drop waypoints that the straight way skips anyway.
    for (std::size_t k = 1; k + 1 < shortened.size();) {
        if (freeMove(shortened[k - 1], shortened[k + 1], free, o.resolution)) shortened.erase(shortened.begin() + static_cast<std::ptrdiff_t>(k));
        else ++k;
    }
    out.waypoints.assign(shortened.begin() + 1, shortened.end() - 1);
    out.ok = true;
    out.seconds = elapsed();
    return out;
}

std::string programText(const Program& p) {
    std::ostringstream out;
    out << "program|" << clean(p.name) << "|" << clean(p.robot) << "\ntool|";
    for (std::size_t i = 0; i < 12; ++i) out << (i ? " " : "") << num(p.tool.m[i], 12);
    if (!(p.base == Transform{})) {
        out << "\nbase|";
        for (std::size_t i = 0; i < 12; ++i) out << (i ? " " : "") << num(p.base.m[i], 12);
    }
    out << "\naccel|" << num(p.accel) << "|" << num(p.linearAccel) << "\n";
    for (const auto& t : p.tools) {
        out << "toolframe|" << clean(t.name) << "|";
        for (std::size_t i = 0; i < 12; ++i) out << (i ? " " : "") << num(t.frame.m[i], 12);
        out << "\n";
    }
    for (const auto& b : p.bases) {
        out << "baseframe|" << clean(b.name) << "|";
        for (std::size_t i = 0; i < 12; ++i) out << (i ? " " : "") << num(b.frame.m[i], 12);
        out << "\n";
    }
    for (const auto& e : p.externals) out << "external|" << clean(e.joint) << "|" << (e.rail ? "rail" : "positioner") << "\n";
    for (const auto& pt : p.points) {
        out << "point|" << clean(pt.name) << "|";
        for (std::size_t i = 0; i < pt.axes.size(); ++i) out << (i ? " " : "") << num(pt.axes[i], 12);
        out << "\n";
        if (pt.cartesian) {
            out << "pointpose|" << clean(pt.name) << "|" << clean(pt.frame) << "|";
            for (std::size_t i = 0; i < 12; ++i) out << (i ? " " : "") << num(pt.pose.m[i], 12);
            out << "\n";
        }
    }
    for (const auto& s : p.steps) {
        out << "step|" << toString(s.type) << "|" << clean(s.point) << "|" << clean(s.via) << "|" << num(s.speed) << "|" << num(s.blend) << "|"
            << num(s.seconds) << "|" << clean(s.part) << "|" << s.output << "|" << (s.value ? 1 : 0) << "|" << clean(s.comment);
        if (!s.tool.empty() || !s.base.empty() || !s.text.empty()) out << "|" << clean(s.tool) << "|" << clean(s.base);
        if (!s.text.empty()) out << "|" << clean(s.text);
        out << "\n";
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
        } else if (f[0] == "base" && f.size() >= 2) {
            std::istringstream v(f[1]);
            for (std::size_t i = 0; i < 12; ++i) v >> p.base.m[i];
        } else if ((f[0] == "toolframe" || f[0] == "baseframe") && f.size() >= 3) {
            NamedFrame nf;
            nf.name = f[1];
            std::istringstream v(f[2]);
            for (std::size_t i = 0; i < 12; ++i) v >> nf.frame.m[i];
            (f[0] == "toolframe" ? p.tools : p.bases).push_back(nf);
        } else if (f[0] == "accel") {
            p.accel = d(1, 100.0);
            p.linearAccel = d(2, 2000.0);
        } else if (f[0] == "external" && f.size() >= 2) {
            p.externals.push_back({f[1], f.size() < 3 || f[2] != "positioner"});
        } else if (f[0] == "point" && f.size() >= 3) {
            ProgramPoint pt;
            pt.name = f[1];
            std::istringstream v(f[2]);
            for (double x; v >> x;) pt.axes.push_back(x);
            p.points.push_back(pt);
        } else if (f[0] == "pointpose" && f.size() >= 4) {
            for (auto& pt : p.points) {
                if (pt.name != f[1]) continue;
                pt.cartesian = true;
                pt.frame = f[2];
                std::istringstream v(f[3]);
                for (std::size_t i = 0; i < 12; ++i) v >> pt.pose.m[i];
            }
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
            s.tool = f.size() > 11 ? f[11] : std::string();
            s.base = f.size() > 12 ? f[12] : std::string();
            s.text = f.size() > 13 ? f[13] : std::string();
            p.steps.push_back(s);
        }
    }
    if (!named) return std::nullopt;
    return p;
}

// ---------------------------------------------------------------------------------------------
// The controllers' languages.

namespace {

// A simulation-only step's word in a controller program's comment.
const char* simWord(StepType t) { return t == StepType::Show ? "show " : t == StepType::Hide ? "hide " : "place "; }

// Text for a controller's string: no quotes or line breaks, at most 'most' characters.
std::string plainText(const std::string& text, std::size_t most) {
    std::string out;
    for (char c : text) out.push_back(c == '"' || c == '\'' || c == '\n' || c == '\r' ? ' ' : c);
    return out.substr(0, most);
}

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
// A tool's or frame's number on the controller: 1 the program's own, 2... the named ones in order.
int toolNumber(const Program& p, const std::string& name) {
    for (std::size_t k = 0; k < p.tools.size(); ++k) {
        if (!name.empty() && p.tools[k].name == name) return static_cast<int>(k) + 2;
    }
    return 1;
}
int baseNumber(const Program& p, const std::string& name) {
    for (std::size_t k = 0; k < p.bases.size(); ++k) {
        if (!name.empty() && p.bases[k].name == name) return static_cast<int>(k) + 2;
    }
    return 1;
}
bool moves(const ProgramStep& s) { return s.type == StepType::PTP || s.type == StepType::LIN || s.type == StepType::CIRC; }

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

// A point's external axes' values (E1...), six of them.
std::string externalText(const RobotModel& robot, const ProgramPoint& pt, const char* format) {
    const std::size_t n = robot.axes().size();
    std::string out;
    for (std::size_t k = 0; k < 6; ++k) {
        const double v = n + k < pt.axes.size() ? pt.axes[n + k] : 0.0;
        char b[64];
        std::snprintf(b, sizeof b, format, static_cast<int>(k + 1), v);
        out += b;
    }
    return out;
}

std::vector<double> axesOf(const RobotModel& robot, const ProgramPoint& pt) {
    std::vector<double> a = pt.axes;
    a.resize(robot.axes().size(), 0.0);
    return a;
}

// KUKA's Status and Turn of a pose: S bit 0 the wrist behind axis 1, bit 1 the elbow up, bit 2 axis 5 negative; T bit k axis k+1 negative.
std::string kukaStatusTurn(const RobotModel& robot, const std::vector<double>& a) {
    if (robot.delta || a.size() < 6) return "";
    const ArmConfig c = armConfig(robot, a);
    const int status = (c.front ? 0 : 1) | (c.elbowUp ? 2 : 0) | (c.flip ? 4 : 0);
    int turn = 0;
    for (std::size_t k = 0; k < 6; ++k) turn |= a[k] < 0 ? (1 << k) : 0;
    return ",S " + std::to_string(status) + ",T " + std::to_string(turn);
}

// ABB's cfx: 4 the wrist behind axis 1, 2 the elbow down, 1 axis 5 negative.
int cfx(const RobotModel& robot, const std::vector<double>& a) {
    if (robot.delta || a.size() < 6) return 0;
    const ArmConfig c = armConfig(robot, a);
    return (c.front ? 0 : 4) + (c.elbowUp ? 0 : 2) + (c.flip ? 1 : 0);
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
    src << "&ACCESS RVP\n&REL 1\nDEF " << name << "( )\n; Written by ctrl3CAD for " << robot.name << ". Check it in T1 at reduced speed first.\n"
        << ";FOLD INI\n  BAS (#INITMOV,0 )\n;ENDFOLD (INI)\n\n"
        << "$BASE = " << (p.base == Transform{} ? std::string("$NULLFRAME") : "{" + abc(p.base) + "}") << "\n$TOOL = {" << abc(p.tool) << "}\n$ACC.CP = " << fixed(p.linearAccel / 1000.0, 2) << "\nBAS (#ACC_PTP, " << fixed(p.accel, 0) << ")\n\n";
    dat << "&ACCESS RVP\n&REL 1\nDEFDAT " << name << "\n; The points of " << name << " (ctrl3CAD)\n";
    for (const auto& pt : p.points) {
        const auto a = axesOf(robot, pt);
        dat << "DECL E6AXIS X" << identifier(pt.name, "P") << "={";
        for (std::size_t k = 0; k < 6; ++k) dat << (k ? "," : "") << "A" << k + 1 << " " << fixed(k < a.size() ? a[k] : 0.0);
        dat << externalText(robot, pt, ",E%d %.3f") << "}\n";
    }
    for (const auto& n : lin) {
        const ProgramPoint* pt = p.find(n);
        if (!pt) continue;
        const auto a = axesOf(robot, *pt);
        dat << "DECL E6POS XL" << identifier(n, "P") << "={" << abc(p.pointBase(n).inverse() * flangePose(robot, a) * p.pointTool(n)) << kukaStatusTurn(robot, a)
            << externalText(robot, *pt, ",E%d %.3f") << "}\n";
    }
    dat << "ENDDAT\n";
    const Transform* toolNow = &p.tool;
    const Transform* baseNow = &p.base;
    for (std::size_t i = 0; i < p.steps.size(); ++i) {
        const ProgramStep& s = p.steps[i];
        if (!s.comment.empty()) src << "; " << s.comment << "\n";
        if (moves(s)) {
            // Another tool or work frame for this move (TOOL_DATA[n], BASE_DATA[n] on a real cell).
            if (&p.toolOf(s) != toolNow) {
                toolNow = &p.toolOf(s);
                src << "$TOOL = {" << abc(*toolNow) << "} ; tool " << toolNumber(p, s.tool) << (s.tool.empty() ? std::string() : " " + s.tool) << "\n";
            }
            if (&p.baseOf(s) != baseNow) {
                baseNow = &p.baseOf(s);
                src << "$BASE = " << (*baseNow == Transform{} ? std::string("$NULLFRAME") : "{" + abc(*baseNow) + "}") << " ; base " << baseNumber(p, s.base)
                    << (s.base.empty() ? std::string() : " " + s.base) << "\n";
            }
        }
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
            case StepType::Message: src << "MsgNotify(\"" << plainText(s.text, 80) << "\")\n"; break;
            case StepType::Pause: src << (s.text.empty() ? std::string() : "MsgNotify(\"" + plainText(s.text, 80) + "\")\n") << "HALT\n"; break;
            case StepType::WaitInput: src << "WAIT FOR " << (s.value ? "" : "NOT ") << "$IN[" << s.output << "]\n"; break;
            case StepType::Call: src << identifier(s.text, "P") << "( )\n"; break;
            case StepType::Show:
            case StepType::Hide:
            case StepType::Place:
            case StepType::Home: src << "; simulation: " << simWord(s.type) << s.part << "\n"; break;
        }
    }
    src << "END\n";
    out.files.push_back({upper(name) == name ? name + ".src" : name + ".src", src.str()});
    out.files.push_back({name + ".dat", dat.str()});
    out.notes.push_back(p.base == Transform{} ? "PTP points as axes (E6AXIS), LIN and CIRC targets as the tool's pose in the robot's base (E6POS, $BASE = $NULLFRAME)."
                                              : "PTP points as axes (E6AXIS), LIN and CIRC targets as the tool's pose in the work frame ($BASE, set in the program; on a real cell use BASE_DATA).");
    out.notes.push_back("$TOOL is set from the program's tool; on a real cell use the controller's TOOL_DATA instead.");
    if (!p.externals.empty()) out.notes.push_back("External axes as E1..E6 (mm or degrees); the controller's coupled kinematics ($ROBROOT on a rail, $BASE on a positioner) must match the cell.");
    return out;
}

ControllerFiles rapidProgram(const RobotModel& robot, const Program& p, bool entry) {
    ControllerFiles out;
    const std::string name = identifier(p.name, "P");
    const auto lin = cartesianPoints(p);
    std::ostringstream mod;
    const auto quat = [](const Transform& t) {
        const auto q = quaternionOf(t);
        return "[" + fixed(q[0], 6) + "," + fixed(q[1], 6) + "," + fixed(q[2], 6) + "," + fixed(q[3], 6) + "]";
    };
    const auto xyz = [](const Transform& t) { return "[" + fixed(t.m[3]) + "," + fixed(t.m[7]) + "," + fixed(t.m[11]) + "]"; };
    mod << "MODULE " << name << "\n    ! Written by ctrl3CAD for " << robot.name << ". Check it at reduced speed first.\n";
    mod << "    LOCAL PERS wobjdata wCtrl3D := [FALSE,TRUE,\"\",[" << xyz(p.base) << "," << quat(p.base) << "],[[0,0,0],[1,0,0,0]]];\n";
    mod << "    LOCAL PERS tooldata tCtrl3D := [TRUE," << "[" << xyz(p.tool) << "," << quat(p.tool) << "],[1,[0,0,1],[1,0,0,0],0,0,0]];\n";
    for (const auto& b : p.bases) mod << "    LOCAL PERS wobjdata w" << identifier(b.name, "W") << " := [FALSE,TRUE,\"\",[" << xyz(b.frame) << "," << quat(b.frame) << "],[[0,0,0],[1,0,0,0]]];\n";
    for (const auto& t : p.tools) mod << "    LOCAL PERS tooldata t" << identifier(t.name, "T") << " := [TRUE," << "[" << xyz(t.frame) << "," << quat(t.frame) << "],[1,[0,0,1],[1,0,0,0],0,0,0]];\n";
    const auto toolName = [&](const ProgramStep& st) {
        for (const auto& t : p.tools) {
            if (!st.tool.empty() && t.name == st.tool) return "t" + identifier(t.name, "T");
        }
        return std::string("tCtrl3D");
    };
    const auto wobjName = [&](const ProgramStep& st) {
        for (const auto& b : p.bases) {
            if (!st.base.empty() && b.name == st.base) return "w" + identifier(b.name, "W");
        }
        return std::string("wCtrl3D");
    };
    for (const auto& pt : p.points) {
        const auto a = axesOf(robot, pt);
        mod << "    LOCAL CONST jointtarget j" << identifier(pt.name, "P") << " := [[";
        for (std::size_t k = 0; k < 6; ++k) mod << (k ? "," : "") << fixed(k < a.size() ? a[k] : 0.0);
        std::string ext = externalText(robot, pt, ",%.3f");
        // RAPID: an unused external axis is 9E9.
        const std::size_t used = pt.axes.size() > robot.axes().size() ? pt.axes.size() - robot.axes().size() : 0;
        std::string extax;
        for (std::size_t k = 0; k < 6; ++k) extax += (k ? "," : "") + (k < used ? fixed(pt.axes[robot.axes().size() + k]) : std::string("9E9"));
        (void)ext;
        mod << "],[" << extax << "]];\n";
    }
    for (const auto& n : lin) {
        const ProgramPoint* pt = p.find(n);
        if (!pt) continue;
        const auto a = axesOf(robot, *pt);
        const auto quadrant = [&](std::size_t k) { return k < a.size() ? static_cast<int>(std::floor(a[k] / 90.0)) : 0; };
        const Transform t = p.pointBase(n).inverse() * flangePose(robot, a) * p.pointTool(n);
        const std::size_t used = pt->axes.size() > robot.axes().size() ? pt->axes.size() - robot.axes().size() : 0;
        std::string extax;
        for (std::size_t k = 0; k < 6; ++k) extax += (k ? "," : "") + (k < used ? fixed(pt->axes[robot.axes().size() + k]) : std::string("9E9"));
        mod << "    LOCAL CONST robtarget p" << identifier(n, "P") << " := [" << xyz(t) << "," << quat(t) << ",[" << quadrant(0) << "," << quadrant(3) << ","
            << quadrant(5) << "," << cfx(robot, a) << "],[" << extax << "]];\n";
    }
    std::ostringstream body;
    for (std::size_t i = 0; i < p.steps.size(); ++i) {
        const ProgramStep& s = p.steps[i];
        const std::string id = std::to_string(i + 1);
        if (!s.comment.empty()) body << "        ! " << s.comment << "\n";
        std::string zone = "fine";
        if (s.blend > 0 && (s.type == StepType::PTP || s.type == StepType::LIN || s.type == StepType::CIRC)) {
            const double b = s.blend;
            mod << "    LOCAL CONST zonedata z" << id << " := [FALSE," << fixed(b, 1) << "," << fixed(1.5 * b, 1) << "," << fixed(1.5 * b, 1) << "," << fixed(0.15 * b, 2)
                << "," << fixed(1.5 * b, 1) << "," << fixed(0.15 * b, 2) << "];\n";
            zone = "z" + id;
        }
        switch (s.type) {
            case StepType::PTP:
                body << "        VelSet " << fixed(s.speed, 0) << ", 5000;\n        MoveAbsJ j" << identifier(s.point, "P") << "\\NoEOffs, vmax, " << zone
                     << ", " << toolName(s) << ";\n        VelSet 100, 5000;\n";
                break;
            case StepType::LIN:
            case StepType::CIRC:
                mod << "    LOCAL CONST speeddata v" << id << " := [" << fixed(s.speed, 1) << ",500,5000,1000];\n";
                if (s.type == StepType::LIN) body << "        MoveL p" << identifier(s.point, "P") << ", v" << id << ", " << zone << ", " << toolName(s) << "\\WObj:=" << wobjName(s) << ";\n";
                else body << "        MoveC p" << identifier(s.via, "P") << ", p" << identifier(s.point, "P") << ", v" << id << ", " << zone << ", " << toolName(s) << "\\WObj:=" << wobjName(s) << ";\n";
                break;
            case StepType::Wait: body << "        WaitTime " << fixed(s.seconds, 2) << ";\n"; break;
            case StepType::Grip:
                body << "        ! grip " << s.part << "\n        SetDO doGrip" << s.output << ", 1;\n        WaitTime " << fixed(s.seconds > 0 ? s.seconds : 0.3, 2) << ";\n";
                break;
            case StepType::Release:
                body << "        ! release\n        SetDO doGrip" << s.output << ", 0;\n        WaitTime " << fixed(s.seconds > 0 ? s.seconds : 0.3, 2) << ";\n";
                break;
            case StepType::Output: body << "        SetDO do" << s.output << ", " << (s.value ? 1 : 0) << ";\n"; break;
            case StepType::Message: body << "        TPWrite \"" << plainText(s.text, 80) << "\";\n"; break;
            case StepType::Pause: body << (s.text.empty() ? std::string() : "        TPWrite \"" + plainText(s.text, 80) + "\";\n") << "        Stop;\n"; break;
            case StepType::WaitInput: body << "        WaitDI di" << s.output << ", " << (s.value ? 1 : 0) << ";\n"; break;
            case StepType::Call: body << "        " << identifier(s.text, "P") << ";\n"; break;
            case StepType::Show:
            case StepType::Hide:
            case StepType::Place:
            case StepType::Home: body << "        ! simulation: " << simWord(s.type) << s.part << "\n"; break;
        }
    }
    mod << "\n    PROC " << (entry ? std::string("main") : identifier(p.name, "P")) << "()\n        ConfL \\Off;\n        AccSet " << fixed(p.accel, 0) << ", 100;\n" << body.str() << "    ENDPROC\nENDMODULE\n";
    out.files.push_back({name + ".mod", mod.str()});
    out.notes.push_back("PTP as MoveAbsJ to the taught axes; LIN and CIRC targets in the work object wCtrl3D (the program's work frame), ConfL off.");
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
        if (pt && pt->axes.size() > robot.axes().size()) {
            for (std::size_t k = robot.axes().size(); k < pt->axes.size(); ++k) pos << "\tE" << k - robot.axes().size() + 1 << "=" << fixed(pt->axes[k]) << "\n";
        }
        pos << "};\n";
        return k;
    };
    const auto cartRegister = [&](const std::string& n) {
        auto it = cart.find(n);
        if (it != cart.end()) return it->second;
        const int k = next++;
        cart[n] = k;
        const ProgramPoint* pt = p.find(n);
        const Transform t = pt ? flangePose(robot, axesOf(robot, *pt)) * p.pointTool(n) : Transform{};
        const auto wpr = toRpy(t);
        int ut = 1;
        for (const auto& st : p.steps) {
            if ((st.type == StepType::LIN || st.type == StepType::CIRC) && (st.point == n || st.via == n)) {
                ut = toolNumber(p, st.tool);
                break;
            }
        }
        const auto a = pt ? axesOf(robot, *pt) : std::vector<double>(6, 0.0);
        const ArmConfig cf = armConfig(robot, a);
        pos << "P[" << k << ":\"" << n << "\"]{\n   GP1:\n\tUF : 0, UT : " << ut << ",\t\tCONFIG : '" << (cf.flip ? "F" : "N") << " " << (cf.elbowUp ? "U" : "D") << " "
            << (cf.front ? "T" : "B") << ", 0, 0, 0',\n"
            << "\tX = " << fixed(t.m[3]) << "  mm,\tY = " << fixed(t.m[7]) << "  mm,\tZ = " << fixed(t.m[11]) << "  mm,\n"
            << "\tW = " << fixed(wpr[0]) << " deg,\tP = " << fixed(wpr[1]) << " deg,\tR = " << fixed(wpr[2]) << " deg\n};\n";
        return k;
    };
    int utNow = 1;
    for (const auto& s : p.steps) {
        if (!s.comment.empty()) add("  !" + s.comment.substr(0, 30));
        if (s.type == StepType::LIN || s.type == StepType::CIRC) {
            const int ut = toolNumber(p, s.tool);
            if (ut != utNow) add("UTOOL_NUM=" + std::to_string(utNow = ut));
        }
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
            case StepType::Message: add("MESSAGE[" + plainText(s.text, 24) + "]"); break;
            case StepType::Pause:
                if (!s.text.empty()) add("MESSAGE[" + plainText(s.text, 24) + "]");
                add("PAUSE");
                break;
            case StepType::WaitInput: add("WAIT DI[" + std::to_string(s.output) + "]=" + (s.value ? "ON" : "OFF")); break;
            case StepType::Call: add("CALL " + upper(identifier(s.text, "P"))); break;
            case StepType::Show:
            case StepType::Hide:
            case StepType::Place:
            case StepType::Home: add("  !sim " + std::string(simWord(s.type)) + plainText(s.part, 20)); break;
        }
    }
    std::ostringstream ls;
    ls << "/PROG  " << name << "\n/ATTR\nOWNER\t\t= MNEDITOR;\nCOMMENT\t\t= \"ctrl3CAD\";\nPROTECT\t\t= READ_WRITE;\nTCD:  STACK_SIZE\t= 0,\n"
       << "      TASK_PRIORITY\t= 50,\n      TIME_SLICE\t= 0,\n      BUSY_LAMP_OFF\t= 0,\n      ABORT_REQUEST\t= 0,\n      PAUSE_REQUEST\t= 0;\n"
       << "DEFAULT_GROUP\t= 1,*,*,*,*;\n/MN\n" << mn.str() << "/POS\n" << pos.str() << "/END\n";
    out.files.push_back({name + ".LS", ls.str()});
    out.notes.push_back("Joint positions with J3 against the horizontal (J3 + " + fixed(j23, 0) + " x J2), FANUC's way; tool frame UT 1 (UT 2... the program's named tools) and user frame UF 0 must be set on the controller.");
    out.notes.push_back("Load the .LS on the controller (ASCII upload option) or convert it with ROBOGUIDE / maketp.");
    (void)lin;
    return out;
}

namespace {

// Rotation vector (axis x angle, radians) of a rotation.
std::array<double, 3> rotationVector(const Transform& t) {
    const auto q = quaternionOf(t);
    const double s = std::sqrt(std::max(0.0, 1.0 - q[0] * q[0]));
    const double angle = 2.0 * std::acos(std::clamp(q[0], -1.0, 1.0));
    if (s < 1e-9) return {0, 0, 0};
    return {q[1] / s * angle, q[2] / s * angle, q[3] / s * angle};
}

// R = Rx(a) Ry(b) Rz(c) (Staubli's rx, ry, rz), degrees.
std::array<double, 3> xyzMoving(const Transform& t) {
    const auto& m = t.m;
    const double b = std::asin(std::clamp(m[2], -1.0, 1.0));
    double a, c;
    if (std::fabs(std::cos(b)) > 1e-9) {
        a = std::atan2(-m[6], m[10]);
        c = std::atan2(-m[1], m[0]);
    } else {
        a = std::atan2(m[9], m[5]);
        c = 0.0;
    }
    return {a / kDeg, b / kDeg, c / kDeg};
}

// R = Rz(o) Ry(a) Rz(t) (Kawasaki's O, A, T), degrees.
std::array<double, 3> zyz(const Transform& tr) {
    const auto& m = tr.m;
    const double a = std::acos(std::clamp(m[10], -1.0, 1.0));
    double o, t;
    if (std::fabs(std::sin(a)) > 1e-9) {
        o = std::atan2(m[6], m[2]);
        t = std::atan2(m[9], -m[8]);
    } else {
        o = 0.0;
        t = std::atan2(m[4], m[0]) * (m[10] > 0 ? 1.0 : -1.0);
    }
    return {o / kDeg, a / kDeg, t / kDeg};
}

Transform toolPose(const RobotModel& robot, const Program& p, const std::string& name) {
    const ProgramPoint* pt = p.find(name);
    return pt ? flangePose(robot, axesOf(robot, *pt)) * p.pointTool(name) : Transform{};
}

}  // namespace

ControllerFiles urProgram(const RobotModel& robot, const Program& p) {
    ControllerFiles out;
    const std::string name = identifier(p.name, "P");
    // UR's base frame is ROS's base_link turned half round about Z.
    const Transform base = Transform::rotation(0, 0, 1, kPi);
    const auto pose = [&](const Transform& t) {
        const Transform u = base * t;
        const auto r = rotationVector(u);
        return "p[" + fixed(u.m[3] / 1000.0, 5) + ", " + fixed(u.m[7] / 1000.0, 5) + ", " + fixed(u.m[11] / 1000.0, 5) + ", " + fixed(r[0], 5) + ", " + fixed(r[1], 5) +
               ", " + fixed(r[2], 5) + "]";
    };
    const auto tcp = [&](const Transform& t) {
        const auto r = rotationVector(t);
        return "p[" + fixed(t.m[3] / 1000.0, 5) + ", " + fixed(t.m[7] / 1000.0, 5) + ", " + fixed(t.m[11] / 1000.0, 5) + ", " + fixed(r[0], 5) + ", " + fixed(r[1], 5) + ", " +
               fixed(r[2], 5) + "]";
    };
    std::ostringstream s;
    s << "# Written by ctrl3CAD for " << robot.name << ". Run it slowly first (speed slider down).\ndef " << name << "():\n  set_tcp(" << tcp(p.tool) << ")\n";
    const double a = std::clamp(p.accel, 1.0, 100.0) / 100.0;
    const Transform* tcpNow = &p.tool;
    for (const auto& st : p.steps) {
        if (!st.comment.empty()) s << "  # " << st.comment << "\n";
        if ((st.type == StepType::LIN || st.type == StepType::CIRC) && &p.toolOf(st) != tcpNow) {
            tcpNow = &p.toolOf(st);
            s << "  set_tcp(" << tcp(*tcpNow) << ")" << (st.tool.empty() ? std::string() : "  # " + st.tool) << "\n";
        }
        const std::string r = ", r=" + fixed(st.blend / 1000.0, 4);
        switch (st.type) {
            case StepType::PTP: {
                const ProgramPoint* pt = p.find(st.point);
                std::string q = "[";
                if (pt) {
                    const auto ax = axesOf(robot, *pt);
                    for (std::size_t k = 0; k < ax.size(); ++k) q += (k ? ", " : "") + fixed(ax[k] * kDeg, 5);
                }
                q += "]";
                s << "  movej(" << q << ", a=" << fixed(1.4 * a, 3) << ", v=" << fixed(3.14 * st.speed / 100.0, 3) << r << ")  # " << st.point << "\n";
                break;
            }
            case StepType::LIN:
                s << "  movel(" << pose(toolPose(robot, p, st.point)) << ", a=" << fixed(p.linearAccel * a / 1000.0, 3) << ", v=" << fixed(st.speed / 1000.0, 4) << r
                  << ")  # " << st.point << "\n";
                break;
            case StepType::CIRC:
                s << "  movec(" << pose(toolPose(robot, p, st.via)) << ", " << pose(toolPose(robot, p, st.point)) << ", a=" << fixed(p.linearAccel * a / 1000.0, 3)
                  << ", v=" << fixed(st.speed / 1000.0, 4) << r << ", mode=0)\n";
                break;
            case StepType::Wait: s << "  sleep(" << fixed(st.seconds, 2) << ")\n"; break;
            case StepType::Grip:
                s << "  # grip " << st.part << "\n  set_digital_out(" << st.output - 1 << ", True)\n  sleep(" << fixed(st.seconds > 0 ? st.seconds : 0.3, 2) << ")\n";
                break;
            case StepType::Release:
                s << "  set_digital_out(" << st.output - 1 << ", False)\n  sleep(" << fixed(st.seconds > 0 ? st.seconds : 0.3, 2) << ")\n";
                break;
            case StepType::Output: s << "  set_digital_out(" << st.output - 1 << ", " << (st.value ? "True" : "False") << ")\n"; break;
            case StepType::Message: s << "  textmsg(\"" << plainText(st.text, 80) << "\")\n"; break;
            case StepType::Pause: s << "  popup(\"" << plainText(st.text.empty() ? std::string("Paused") : st.text, 80) << "\", blocking=True)\n"; break;
            case StepType::WaitInput:
                s << "  while get_standard_digital_in(" << st.output - 1 << ") != " << (st.value ? "True" : "False") << ":\n    sync()\n  end\n";
                break;
            case StepType::Call: s << "  " << identifier(st.text, "P") << "()\n"; break;
            case StepType::Show:
            case StepType::Hide:
            case StepType::Place:
            case StepType::Home: s << "  # simulation: " << simWord(st.type) << st.part << "\n"; break;
        }
    }
    s << "end\n" << name << "()\n";
    out.files.push_back({name + ".script", s.str()});
    out.notes.push_back("Poses in UR's base frame (ROS's base_link turned 180 degrees about Z), metres and rotation vectors; outputs from 0 (output 1 = DO 0).");
    return out;
}

ControllerFiles informProgram(const RobotModel& robot, const Program& p) {
    ControllerFiles out;
    std::string name = upper(identifier(p.name, "P"));
    if (name.size() > 32) name.resize(32);
    std::vector<std::string> order;  // C00000... in the order the moves use them
    std::ostringstream inst;
    const auto index = [&](const std::string& n) {
        auto it = std::find(order.begin(), order.end(), n);
        if (it == order.end()) {
            order.push_back(n);
            return static_cast<int>(order.size()) - 1;
        }
        return static_cast<int>(it - order.begin());
    };
    const auto c = [](int k) {
        char b[16];
        std::snprintf(b, sizeof b, "C%05d", k);
        return std::string(b);
    };
    const auto pl = [](double blend) { return blend <= 0 ? std::string() : " PL=" + std::to_string(std::clamp(static_cast<int>(std::lround(blend / 25.0)), 1, 8)); };
    int lines = 0;
    std::string last;  // where the robot is
    for (const auto& st : p.steps) {
        if (!st.comment.empty()) inst << "'" << st.comment.substr(0, 32) << "\n", ++lines;
        const std::string target = st.type == StepType::PTP || st.type == StepType::LIN || st.type == StepType::CIRC ? st.point : last;
        switch (st.type) {
            case StepType::PTP: inst << "MOVJ " << c(index(st.point)) << " VJ=" << fixed(st.speed, 2) << pl(st.blend) << "\n"; break;
            case StepType::LIN: inst << "MOVL " << c(index(st.point)) << " V=" << fixed(st.speed, 1) << pl(st.blend) << "\n"; break;
            case StepType::CIRC:
                // INFORM's arc: three MOVC in a row, the first where the arc starts.
                if (!last.empty()) inst << "MOVC " << c(index(last)) << " V=" << fixed(st.speed, 1) << "\n", ++lines;
                inst << "MOVC " << c(index(st.via)) << " V=" << fixed(st.speed, 1) << "\nMOVC " << c(index(st.point)) << " V=" << fixed(st.speed, 1) << pl(st.blend) << "\n";
                ++lines;
                break;
            case StepType::Wait: inst << "TIMER T=" << fixed(st.seconds, 2) << "\n"; break;
            case StepType::Grip:
                inst << "DOUT OT#(" << st.output << ") ON\nTIMER T=" << fixed(st.seconds > 0 ? st.seconds : 0.3, 2) << "\n";
                ++lines;
                break;
            case StepType::Release:
                inst << "DOUT OT#(" << st.output << ") OFF\nTIMER T=" << fixed(st.seconds > 0 ? st.seconds : 0.3, 2) << "\n";
                ++lines;
                break;
            case StepType::Output: inst << "DOUT OT#(" << st.output << ") " << (st.value ? "ON" : "OFF") << "\n"; break;
            case StepType::Message: inst << "MSG \"" << plainText(st.text, 32) << "\"\n"; break;
            case StepType::Pause:
                if (!st.text.empty()) inst << "MSG \"" << plainText(st.text, 32) << "\"\n";
                inst << "PAUSE\n";
                break;
            case StepType::WaitInput: inst << "WAIT IN#(" << st.output << ")=" << (st.value ? "ON" : "OFF") << "\n"; break;
            case StepType::Call: inst << "CALL JOB:" << upper(identifier(st.text, "P")) << "\n"; break;
            case StepType::Show:
            case StepType::Hide:
            case StepType::Place:
            case StepType::Home: inst << "'simulation: " << simWord(st.type) << plainText(st.part, 24) << "\n"; break;
        }
        ++lines;
        last = target;
    }
    std::ostringstream jbi;
    jbi << "/JOB\n//NAME " << name << "\n//POS\n///NPOS " << order.size() << ",0,0,0,0,0\n///TOOL 0\n///POSTYPE ROBOT\n///RECTAN\n///RCONF 0,0,0,0,0,0,0,0\n";
    for (std::size_t k = 0; k < order.size(); ++k) {
        const Transform t = toolPose(robot, p, order[k]);
        const auto r = toRpy(t);
        jbi << c(static_cast<int>(k)) << "=" << fixed(t.m[3]) << "," << fixed(t.m[7]) << "," << fixed(t.m[11]) << "," << fixed(r[0], 4) << "," << fixed(r[1], 4) << ","
            << fixed(r[2], 4) << "\n";
    }
    jbi << "//INST\n///DATE 2026/01/01 00:00\n///COMM ctrl3CAD " << robot.name << "\n///ATTR SC,RW\n///GROUP1 RB1\nNOP\n" << inst.str() << "END\n";
    out.files.push_back({name + ".JBI", jbi.str()});
    out.notes.push_back("Every point in robot coordinates (base frame, tool 0: set the tool's TCP on the controller); RCONF 0 - check the arm's configuration.");
    out.notes.push_back("PL from the blend: 25 mm a step, up to PL=8.");
    return out;
}

ControllerFiles val3Program(const RobotModel& robot, const Program& p) {
    ControllerFiles out;
    const std::string app = identifier(p.name, "P");
    std::ostringstream code, data;
    std::vector<std::string> joints, points, descs;
    const auto pointName = [](const std::string& n) { return "p" + identifier(n, "P"); };
    const auto jointName = [](const std::string& n) { return "j" + identifier(n, "P"); };
    code << "begin\n  // Written by ctrl3CAD for " << robot.name << ". Run it slowly first.\n";
    for (std::size_t i = 0; i < p.steps.size(); ++i) {
        const auto& st = p.steps[i];
        if (!st.comment.empty()) code << "  // " << st.comment << "\n";
        const std::string desc = "mDesc[" + std::to_string(descs.size()) + "]";
        const auto addDesc = [&](double vel, double tmax) {
            descs.push_back("<Value key=\"" + std::to_string(descs.size()) + "\" accel=\"" + fixed(p.accel, 0) + "\" vel=\"" + fixed(vel, 0) + "\" decel=\"" +
                            fixed(p.accel, 0) + "\" tmax=\"" + fixed(tmax, 0) + "\" rmax=\"9999\" blend=\"" + (st.blend > 0 ? "Cartesian" : "off") + "\" leave=\"" +
                            fixed(st.blend, 1) + "\" reach=\"" + fixed(st.blend, 1) + "\" />");
        };
        switch (st.type) {
            case StepType::PTP:
                if (std::find(joints.begin(), joints.end(), st.point) == joints.end()) joints.push_back(st.point);
                addDesc(st.speed, 9999);
                code << "  movej(" << jointName(st.point) << "[0], tTool, " << desc << ")\n";
                break;
            case StepType::LIN:
            case StepType::CIRC:
                for (const auto& n : {st.point, st.via}) {
                    if (!n.empty() && std::find(points.begin(), points.end(), n) == points.end()) points.push_back(n);
                }
                addDesc(100, st.speed);
                if (st.type == StepType::LIN) code << "  movel(" << pointName(st.point) << "[0], tTool, " << desc << ")\n";
                else code << "  movec(" << pointName(st.via) << "[0], " << pointName(st.point) << "[0], tTool, " << desc << ")\n";
                break;
            case StepType::Wait: code << "  waitEndMove()\n  delay(" << fixed(st.seconds, 2) << ")\n"; break;
            case StepType::Grip:
                code << "  // grip " << st.part << "\n  waitEndMove()\n  dioGrip[" << st.output - 1 << "] = true\n  delay(" << fixed(st.seconds > 0 ? st.seconds : 0.3, 2) << ")\n";
                break;
            case StepType::Release:
                code << "  waitEndMove()\n  dioGrip[" << st.output - 1 << "] = false\n  delay(" << fixed(st.seconds > 0 ? st.seconds : 0.3, 2) << ")\n";
                break;
            case StepType::Output: code << "  waitEndMove()\n  dioGrip[" << st.output - 1 << "] = " << (st.value ? "true" : "false") << "\n"; break;
            case StepType::Message: code << "  putln(\"" << plainText(st.text, 80) << "\")\n"; break;
            case StepType::Pause: code << "  waitEndMove()\n  popUpMsg(\"" << plainText(st.text.empty() ? std::string("Paused") : st.text, 80) << "\")\n  stopMove()\n"; break;
            case StepType::WaitInput: code << "  waitEndMove()\n  wait(dioIn[" << st.output - 1 << "] == " << (st.value ? "true" : "false") << ")\n"; break;
            case StepType::Call: code << "  call " << identifier(st.text, "P") << "()\n"; break;
            case StepType::Show:
            case StepType::Hide:
            case StepType::Place:
            case StepType::Home: code << "  // simulation: " << simWord(st.type) << st.part << "\n"; break;
        }
    }
    code << "  waitEndMove()\nend\n";
    std::ostringstream pgx;
    pgx << "<?xml version=\"1.0\" encoding=\"utf-8\"?>\n<Programs xmlns=\"http://www.staubli.com/robotics/VAL3/Program/2\">\n  <Program name=\"start\">\n    <Code><![CDATA["
        << code.str() << "]]></Code>\n  </Program>\n</Programs>\n";
    data << "<?xml version=\"1.0\" encoding=\"utf-8\"?>\n<Database xmlns=\"http://www.staubli.com/robotics/VAL3/Data/2\">\n  <Datas>\n";
    const auto rpy = xyzMoving(p.tool);
    data << "    <Data name=\"tTool\" access=\"public\" xsi:type=\"array\" type=\"tool\" xmlns:xsi=\"http://www.w3.org/2001/XMLSchema-instance\" size=\"1\">\n"
         << "      <Value key=\"0\" x=\"" << fixed(p.tool.m[3]) << "\" y=\"" << fixed(p.tool.m[7]) << "\" z=\"" << fixed(p.tool.m[11]) << "\" rx=\"" << fixed(rpy[0])
         << "\" ry=\"" << fixed(rpy[1]) << "\" rz=\"" << fixed(rpy[2]) << "\" fatherId=\"flange[0]\" />\n    </Data>\n";
    data << "    <Data name=\"mDesc\" access=\"public\" xsi:type=\"array\" type=\"mdesc\" xmlns:xsi=\"http://www.w3.org/2001/XMLSchema-instance\" size=\"" << descs.size()
         << "\">\n";
    for (const auto& d : descs) data << "      " << d << "\n";
    data << "    </Data>\n";
    for (const auto& n : joints) {
        const ProgramPoint* pt = p.find(n);
        const auto a = pt ? axesOf(robot, *pt) : std::vector<double>(6, 0.0);
        data << "    <Data name=\"" << "j" << identifier(n, "P") << "\" access=\"public\" xsi:type=\"array\" type=\"jointRx\" xmlns:xsi=\"http://www.w3.org/2001/XMLSchema-instance\" size=\"1\">\n      <Value key=\"0\"";
        for (std::size_t k = 0; k < 6; ++k) data << " j" << k + 1 << "=\"" << fixed(k < a.size() ? a[k] : 0.0) << "\"";
        data << " />\n    </Data>\n";
    }
    for (const auto& n : points) {
        const Transform t = toolPose(robot, p, n);
        const auto r = xyzMoving(t);
        data << "    <Data name=\"p" << identifier(n, "P") << "\" access=\"public\" xsi:type=\"array\" type=\"pointRx\" xmlns:xsi=\"http://www.w3.org/2001/XMLSchema-instance\" size=\"1\">\n"
             << "      <Value key=\"0\" x=\"" << fixed(t.m[3]) << "\" y=\"" << fixed(t.m[7]) << "\" z=\"" << fixed(t.m[11]) << "\" rx=\"" << fixed(r[0]) << "\" ry=\"" << fixed(r[1])
             << "\" rz=\"" << fixed(r[2]) << "\" shoulder=\"free\" elbow=\"free\" wrist=\"free\" fatherId=\"world[0]\" />\n    </Data>\n";
    }
    data << "    <Data name=\"dioGrip\" access=\"public\" xsi:type=\"array\" type=\"dio\" xmlns:xsi=\"http://www.w3.org/2001/XMLSchema-instance\" size=\"8\" />\n  </Datas>\n</Database>\n";
    std::ostringstream pjx;
    pjx << "<?xml version=\"1.0\" encoding=\"utf-8\"?>\n<Project xmlns=\"http://www.staubli.com/robotics/VAL3/Project/3\">\n  <Parameters version=\"s7.3\" stackSize=\"5000\" millimeterUnit=\"true\" />\n"
        << "  <Programs>\n    <Program file=\"start.pgx\" />\n  </Programs>\n  <Database>\n    <Data file=\"" << app << ".dtx\" />\n  </Database>\n  <Libraries />\n</Project>\n";
    out.files.push_back({app + "/" + app + ".pjx", pjx.str()});
    out.files.push_back({app + "/start.pgx", pgx.str()});
    out.files.push_back({app + "/" + app + ".dtx", data.str()});
    out.notes.push_back("A VAL3 application folder: open it in Staubli Robotics Suite; link dioGrip to the controller's outputs.");
    return out;
}

ControllerFiles asProgram(const RobotModel& robot, const Program& p) {
    ControllerFiles out;
    const std::string name = identifier(p.name, "P");
    std::vector<std::string> joints, trans;
    std::ostringstream prog;
    prog << ".PROGRAM " << name << "()\n  ; Written by ctrl3CAD for " << robot.name << ". Run it slowly first.\n  BASE NULL\n  TOOL t_tool\n";
    for (const auto& st : p.steps) {
        if (!st.comment.empty()) prog << "  ; " << st.comment << "\n";
        const std::string acc = st.blend > 0 ? "  ACCURACY " + fixed(st.blend, 0) + "\n" : "  ACCURACY 1 FINE\n";
        switch (st.type) {
            case StepType::PTP:
                if (std::find(joints.begin(), joints.end(), st.point) == joints.end()) joints.push_back(st.point);
                prog << acc << "  SPEED " << fixed(st.speed, 0) << "\n  JMOVE #" << identifier(st.point, "P") << "\n";
                break;
            case StepType::LIN:
            case StepType::CIRC:
                for (const auto& n : {st.point, st.via}) {
                    if (!n.empty() && std::find(trans.begin(), trans.end(), n) == trans.end()) trans.push_back(n);
                }
                prog << acc << "  SPEED " << fixed(st.speed, 0) << " MM/S\n";
                if (st.type == StepType::LIN) prog << "  LMOVE " << identifier(st.point, "P") << "\n";
                else prog << "  C1MOVE " << identifier(st.via, "P") << "\n  C2MOVE " << identifier(st.point, "P") << "\n";
                break;
            case StepType::Wait: prog << "  TWAIT " << fixed(st.seconds, 2) << "\n"; break;
            case StepType::Grip:
                prog << "  ; grip " << st.part << "\n  BREAK\n  SIGNAL " << st.output << "\n  TWAIT " << fixed(st.seconds > 0 ? st.seconds : 0.3, 2) << "\n";
                break;
            case StepType::Release:
                prog << "  BREAK\n  SIGNAL -" << st.output << "\n  TWAIT " << fixed(st.seconds > 0 ? st.seconds : 0.3, 2) << "\n";
                break;
            case StepType::Output: prog << "  SIGNAL " << (st.value ? "" : "-") << st.output << "\n"; break;
            case StepType::Message: prog << "  PRINT \"" << plainText(st.text, 80) << "\"\n"; break;
            case StepType::Pause:
                if (!st.text.empty()) prog << "  PRINT \"" << plainText(st.text, 80) << "\"\n";
                prog << "  PAUSE\n";
                break;
            case StepType::WaitInput: prog << "  SWAIT " << (st.value ? "" : "-") << 1000 + st.output << "\n"; break;
            case StepType::Call: prog << "  CALL " << identifier(st.text, "p") << "\n"; break;
            case StepType::Show:
            case StepType::Hide:
            case StepType::Place:
            case StepType::Home: prog << "  ; simulation: " << simWord(st.type) << st.part << "\n"; break;
        }
    }
    prog << ".END\n";
    std::ostringstream as;
    as << prog.str() << ".TRANS\n";
    const auto oat = [](const Transform& t) {
        const auto r = zyz(t);
        return fixed(t.m[3]) + " " + fixed(t.m[7]) + " " + fixed(t.m[11]) + " " + fixed(r[0]) + " " + fixed(r[1]) + " " + fixed(r[2]);
    };
    as << "t_tool " << oat(p.tool) << "\n";
    for (const auto& n : trans) as << identifier(n, "P") << " " << oat(toolPose(robot, p, n)) << "\n";
    as << ".END\n.JOINTS\n";
    for (const auto& n : joints) {
        const ProgramPoint* pt = p.find(n);
        const auto a = pt ? axesOf(robot, *pt) : std::vector<double>(6, 0.0);
        as << "#" << identifier(n, "P");
        for (std::size_t k = 0; k < 6; ++k) as << " " << fixed(k < a.size() ? a[k] : 0.0);
        as << "\n";
    }
    as << ".END\n";
    out.files.push_back({name + ".as", as.str()});
    out.notes.push_back("Poses as X Y Z O A T (Z-Y-Z) in the robot's base; joint points with #.");
    return out;
}


namespace {

// The program's moves in order, with the point each move starts from (an arc needs it).
std::string previousPoint(const Program& p, std::size_t i) {
    for (std::size_t k = i; k-- > 0;) {
        const auto& s = p.steps[k];
        if (s.type == StepType::PTP || s.type == StepType::LIN || s.type == StepType::CIRC) return s.point;
    }
    return std::string();
}
std::string rpyText(const Transform& t, const std::string& sep = ", ") {
    const auto r = toRpy(t);  // roll about X, pitch about Y, yaw about Z (fixed axes)
    return fixed(t.m[3]) + sep + fixed(t.m[7]) + sep + fixed(t.m[11]) + sep + fixed(r[0]) + sep + fixed(r[1]) + sep + fixed(r[2]);
}
std::string zyzText(const Transform& t, const std::string& sep = ", ") {
    const auto r = zyz(t);
    return fixed(t.m[3]) + sep + fixed(t.m[7]) + sep + fixed(t.m[11]) + sep + fixed(r[0]) + sep + fixed(r[1]) + sep + fixed(r[2]);
}
std::string jointText(const RobotModel& robot, const Program& p, const std::string& name, const std::string& sep = ", ", std::size_t atLeast = 6) {
    const ProgramPoint* pt = p.find(name);
    auto a = pt ? axesOf(robot, *pt) : std::vector<double>();
    if (a.size() < atLeast) a.resize(atLeast, 0.0);
    std::string out;
    for (std::size_t k = 0; k < a.size(); ++k) out += (k ? sep : std::string()) + fixed(a[k]);
    return out;
}
double gripSeconds(const ProgramStep& s) { return s.seconds > 0 ? s.seconds : 0.3; }
// A share of a top linear speed, for controllers that take a move's speed in %.
double linearPercent(double mmPerSecond) { return std::clamp(mmPerSecond / 20.0, 1.0, 100.0); }  // of 2000 mm/s

}  // namespace

ControllerFiles densoProgram(const RobotModel& robot, const Program& p) {
    ControllerFiles out;
    const std::string name = identifier(p.name, "P");
    std::ostringstream s;
    s << "'!TITLE \"" << plainText(p.name, 30) << "\"\n' Written by ctrl3CAD for " << robot.name << ". Check it at low speed first.\nSub Main\n"
      << "  TakeArm Keep = 0\n  Motor On\n  ChangeTool 1\n  ChangeWork 0\n";
    int tool = 1;
    for (std::size_t i = 0; i < p.steps.size(); ++i) {
        const ProgramStep& st = p.steps[i];
        if (!st.comment.empty()) s << "  ' " << st.comment << "\n";
        if ((st.type == StepType::LIN || st.type == StepType::CIRC) && toolNumber(p, st.tool) != tool) s << "  ChangeTool " << (tool = toolNumber(p, st.tool)) << "\n";
        const std::string pass = st.blend > 0 ? "@P " : "@E ";
        switch (st.type) {
            case StepType::PTP: s << "  Speed " << fixed(st.speed, 0) << "\n  Move P, " << pass << "J(" << jointText(robot, p, st.point) << ")\n"; break;
            case StepType::LIN:
                s << "  Speed " << fixed(linearPercent(st.speed), 0) << "  ' " << fixed(st.speed, 0) << " mm/s\n  Move L, " << pass << "P(" << rpyText(toolPose(robot, p, st.point)) << ", -1)\n";
                break;
            case StepType::CIRC:
                s << "  Speed " << fixed(linearPercent(st.speed), 0) << "\n  Move C, P(" << rpyText(toolPose(robot, p, st.via)) << ", -1), " << pass << "P("
                  << rpyText(toolPose(robot, p, st.point)) << ", -1)\n";
                break;
            case StepType::Wait: s << "  Delay " << fixed(st.seconds * 1000.0, 0) << "\n"; break;
            case StepType::Grip: s << "  ' grip " << st.part << "\n  Set IO[" << 23 + st.output << "]\n  Delay " << fixed(gripSeconds(st) * 1000, 0) << "\n"; break;
            case StepType::Release: s << "  Reset IO[" << 23 + st.output << "]\n  Delay " << fixed(gripSeconds(st) * 1000, 0) << "\n"; break;
            case StepType::Output: s << "  " << (st.value ? "Set" : "Reset") << " IO[" << 23 + st.output << "]\n"; break;
            case StepType::Message: s << "  PrintMsg \"" << plainText(st.text, 60) << "\"\n"; break;
            case StepType::Pause: s << (st.text.empty() ? std::string() : "  PrintMsg \"" + plainText(st.text, 60) + "\"\n") << "  Halt\n"; break;
            case StepType::WaitInput: s << "  Wait IO[" << st.output << "] = " << (st.value ? "ON" : "OFF") << "\n"; break;
            case StepType::Call: s << "  Call " << identifier(st.text, "P") << "\n"; break;
            case StepType::Show:
            case StepType::Hide:
            case StepType::Place:
            case StepType::Home: s << "  ' simulation: " << simWord(st.type) << st.part << "\n"; break;
        }
    }
    s << "  GiveArm\nEnd Sub\n";
    out.files.push_back({name + ".pcs", s.str()});
    out.notes.push_back("Poses P(X, Y, Z, Rx, Ry, Rz, -1) in the robot's base, joints J(...); outputs from IO[24] (output 1), inputs IO[n] as numbered.");
    out.notes.push_back("Linear speeds are given as % (of 2000 mm/s) with the mm/s in a comment; tools 1, 2... must be set on the controller.");
    return out;
}

ControllerFiles epsonProgram(const RobotModel& robot, const Program& p) {
    ControllerFiles out;
    const std::string name = identifier(p.name, "P");
    std::ostringstream s;
    s << "' Written by ctrl3CAD for " << robot.name << ". Check it at low power first.\nFunction " << name << "\n  Motor On\n  Power High\n";
    s << "  TLSet 1, XY(" << rpyText(p.tool) << ")\n";
    for (std::size_t k = 0; k < p.tools.size(); ++k) s << "  TLSet " << k + 2 << ", XY(" << rpyText(p.tools[k].frame) << ")\n";
    s << "  Tool 1\n";
    int tool = 1;
    // SPEL's XY(x, y, z, u, v, w): u about Z, v about Y, w about X.
    const auto xy = [&](const std::string& n) {
        const Transform t = toolPose(robot, p, n);
        const auto r = toRpy(t);
        return "XY(" + fixed(t.m[3]) + ", " + fixed(t.m[7]) + ", " + fixed(t.m[11]) + ", " + fixed(r[2]) + ", " + fixed(r[1]) + ", " + fixed(r[0]) + ")";
    };
    for (const ProgramStep& st : p.steps) {
        if (!st.comment.empty()) s << "  ' " << st.comment << "\n";
        if ((st.type == StepType::LIN || st.type == StepType::CIRC) && toolNumber(p, st.tool) != tool) s << "  Tool " << (tool = toolNumber(p, st.tool)) << "\n";
        const std::string cp = st.blend > 0 ? " CP" : "";
        switch (st.type) {
            case StepType::PTP: s << "  Speed " << fixed(st.speed, 0) << "\n  Go AglToPls(" << jointText(robot, p, st.point) << ")" << cp << "\n"; break;
            case StepType::LIN: s << "  SpeedS " << fixed(st.speed, 0) << "\n  Move " << xy(st.point) << cp << "\n"; break;
            case StepType::CIRC: s << "  SpeedS " << fixed(st.speed, 0) << "\n  Arc3 " << xy(st.via) << ", " << xy(st.point) << cp << "\n"; break;
            case StepType::Wait: s << "  Wait " << fixed(st.seconds, 2) << "\n"; break;
            case StepType::Grip: s << "  ' grip " << st.part << "\n  On " << st.output << "\n  Wait " << fixed(gripSeconds(st), 2) << "\n"; break;
            case StepType::Release: s << "  Off " << st.output << "\n  Wait " << fixed(gripSeconds(st), 2) << "\n"; break;
            case StepType::Output: s << "  " << (st.value ? "On " : "Off ") << st.output << "\n"; break;
            case StepType::Message: s << "  Print \"" << plainText(st.text, 80) << "\"\n"; break;
            case StepType::Pause: s << (st.text.empty() ? std::string() : "  Print \"" + plainText(st.text, 80) + "\"\n") << "  Pause\n"; break;
            case StepType::WaitInput: s << "  Wait Sw(" << st.output << ") = " << (st.value ? "On" : "Off") << "\n"; break;
            case StepType::Call: s << "  Call " << identifier(st.text, "P") << "\n"; break;
            case StepType::Show:
            case StepType::Hide:
            case StepType::Place:
            case StepType::Home: s << "  ' simulation: " << simWord(st.type) << st.part << "\n"; break;
        }
    }
    s << "Fend\n";
    out.files.push_back({name + ".prg", s.str()});
    out.notes.push_back("Poses XY(X, Y, Z, U, V, W) in the robot's base (U about Z, V about Y, W about X); joints through AglToPls; tools set with TLSet.");
    return out;
}

ControllerFiles comauProgram(const RobotModel& robot, const Program& p, bool entry) {
    ControllerFiles out;
    const std::string name = identifier(p.name, "P");
    std::ostringstream head, s;
    head << "PROGRAM " << name << (entry ? "" : " NOHOLD") << "\n-- Written by ctrl3CAD for " << robot.name << ". Check it in T1 first.\n";
    std::vector<std::string> called;
    for (const auto& st : p.steps) {
        if (st.type == StepType::Call && std::find(called.begin(), called.end(), st.text) == called.end()) called.push_back(st.text);
    }
    for (const auto& c : called) head << "ROUTINE " << identifier(c, "P") << " EXPORTED FROM " << identifier(c, "P") << "\n";
    s << "BEGIN\n  $TOOL := POS(" << zyzText(p.tool) << ", '')\n  $UFRAME := POS(" << zyzText(p.base) << ", '')\n  $TERM_TYPE := FINE\n";
    for (const ProgramStep& st : p.steps) {
        if (!st.comment.empty()) s << "  -- " << st.comment << "\n";
        if (st.type == StepType::LIN || st.type == StepType::CIRC) s << "  $TOOL := POS(" << zyzText(p.toolOf(st)) << ", '')\n";
        const std::string fly = st.blend > 0 ? "MOVEFLY" : "MOVE";
        const std::string adv = st.blend > 0 ? " ADVANCE" : "";
        const auto pos = [&](const std::string& n) { return "POS(" + zyzText(toolPose(robot, p, n)) + ", '')"; };
        switch (st.type) {
            case StepType::PTP:
                s << "  $PROG_SPD_OVR := " << fixed(st.speed, 0) << "\n  " << fly << " JOINT TO " << pos(st.point) << adv << "\n";
                break;
            case StepType::LIN: s << "  $LIN_SPD := " << fixed(st.speed / 1000.0, 3) << "\n  " << fly << " LINEAR TO " << pos(st.point) << adv << "\n"; break;
            case StepType::CIRC:
                s << "  $LIN_SPD := " << fixed(st.speed / 1000.0, 3) << "\n  " << fly << " CIRCULAR TO " << pos(st.point) << " VIA " << pos(st.via) << adv << "\n";
                break;
            case StepType::Wait: s << "  DELAY " << fixed(st.seconds * 1000.0, 0) << "\n"; break;
            case StepType::Grip: s << "  -- grip " << st.part << "\n  $DOUT[" << st.output << "] := ON\n  DELAY " << fixed(gripSeconds(st) * 1000, 0) << "\n"; break;
            case StepType::Release: s << "  $DOUT[" << st.output << "] := OFF\n  DELAY " << fixed(gripSeconds(st) * 1000, 0) << "\n"; break;
            case StepType::Output: s << "  $DOUT[" << st.output << "] := " << (st.value ? "ON" : "OFF") << "\n"; break;
            case StepType::Message: s << "  WRITE LUN_TP ('" << plainText(st.text, 80) << "', NL)\n"; break;
            case StepType::Pause: s << (st.text.empty() ? std::string() : "  WRITE LUN_TP ('" + plainText(st.text, 80) + "', NL)\n") << "  PAUSE\n"; break;
            case StepType::WaitInput: s << "  WAIT FOR $DIN[" << st.output << "] = " << (st.value ? "ON" : "OFF") << "\n"; break;
            case StepType::Call: s << "  " << identifier(st.text, "P") << "\n"; break;
            case StepType::Show:
            case StepType::Hide:
            case StepType::Place:
            case StepType::Home: s << "  -- simulation: " << simWord(st.type) << st.part << "\n"; break;
        }
    }
    s << "END " << name << "\n";
    // Called: a routine exported from its own program of the same name.
    const std::string text = entry ? head.str() + s.str()
                                   : head.str() + "ROUTINE " + name + " EXPORTED FROM " + name + "\nROUTINE " + name + "\n" + s.str() + "BEGIN\nEND " + name + "\n";
    out.files.push_back({name + ".pdl", text});
    out.notes.push_back("Positions POS(X, Y, Z, E1, E2, E3) with Z-Y-Z Euler angles; moves JOINT to Cartesian positions, so check the arm's configuration on the controller.");
    if (!called.empty()) out.notes.push_back("A called program must be a ROUTINE exported from its own .pdl of the same name.");
    return out;
}

ControllerFiles nachiProgram(const RobotModel& robot, const Program& p) {
    ControllerFiles out;
    const std::string name = identifier(p.name, "P");
    std::ostringstream s;
    s << "' " << name << ": written by ctrl3CAD for " << robot.name << ". Check it in teach mode first.\n";
    for (const ProgramStep& st : p.steps) {
        if (!st.comment.empty()) s << "' " << st.comment << "\n";
        const std::string tool = std::to_string(toolNumber(p, st.tool));
        const std::string acc = st.blend > 0 ? "A=0" : "A=1";
        switch (st.type) {
            case StepType::PTP:
                s << "MOVEX " << acc << ",AC=0,SM=0,M1J,P,(" << jointText(robot, p, st.point, ",") << "),R=" << fixed(st.speed, 1) << ",H=" << tool << ",MS\n";
                break;
            case StepType::LIN:
                s << "MOVEX " << acc << ",AC=0,SM=0,M1X,L,(" << rpyText(toolPose(robot, p, st.point), ",") << "),S=" << fixed(st.speed, 1) << ",H=" << tool << ",MS\n";
                break;
            case StepType::CIRC:
                s << "MOVEX " << acc << ",AC=0,SM=0,M1X,C1,(" << rpyText(toolPose(robot, p, st.via), ",") << "),S=" << fixed(st.speed, 1) << ",H=" << tool << ",MS\n";
                s << "MOVEX " << acc << ",AC=0,SM=0,M1X,C2,(" << rpyText(toolPose(robot, p, st.point), ",") << "),S=" << fixed(st.speed, 1) << ",H=" << tool << ",MS\n";
                break;
            case StepType::Wait: s << "DELAY " << fixed(st.seconds, 2) << "\n"; break;
            case StepType::Grip: s << "' grip " << st.part << "\nSET O" << st.output << "\nDELAY " << fixed(gripSeconds(st), 2) << "\n"; break;
            case StepType::Release: s << "RESET O" << st.output << "\nDELAY " << fixed(gripSeconds(st), 2) << "\n"; break;
            case StepType::Output: s << (st.value ? "SET O" : "RESET O") << st.output << "\n"; break;
            case StepType::Message: s << "MSG \"" << plainText(st.text, 40) << "\"\n"; break;
            case StepType::Pause: s << (st.text.empty() ? std::string() : "MSG \"" + plainText(st.text, 40) + "\"\n") << "STOP\n"; break;
            case StepType::WaitInput: s << (st.value ? "WAITI I" : "WAITJ I") << st.output << "\n"; break;
            case StepType::Call: s << "CALLP " << upper(identifier(st.text, "P")) << "\n"; break;
            case StepType::Show:
            case StepType::Hide:
            case StepType::Place:
            case StepType::Home: s << "' simulation: " << simWord(st.type) << st.part << "\n"; break;
        }
    }
    s << "END\n";
    out.files.push_back({name + ".nachi", s.str()});
    out.notes.push_back("Nachi FD: joints M1J in degrees, poses M1X (X, Y, Z, roll, pitch, yaw) in the robot's base; H= the tool number. Copy into a program "
                        "file (NNNN) on the controller; CALLP needs the called program's number.");
    return out;
}

ControllerFiles melfaProgram(const RobotModel& robot, const Program& p) {
    ControllerFiles out;
    const std::string name = identifier(p.name, "P");
    std::ostringstream s, data;
    s << "' Written by ctrl3CAD for " << robot.name << ". Check it at low override first.\nServo On\nTool (" << rpyText(p.tool) << ")\n";
    std::vector<std::string> joints, poses;
    const auto use = [](std::vector<std::string>& list, const std::string& n) {
        if (std::find(list.begin(), list.end(), n) == list.end()) list.push_back(n);
        return n;
    };
    for (std::size_t i = 0; i < p.steps.size(); ++i) {
        const ProgramStep& st = p.steps[i];
        if (!st.comment.empty()) s << "' " << st.comment << "\n";
        if (st.type == StepType::LIN || st.type == StepType::CIRC) s << "Tool (" << rpyText(p.toolOf(st)) << ")\n";
        s << (st.blend > 0 ? "Cnt 1\n" : "");
        switch (st.type) {
            case StepType::PTP: s << "Ovrd " << fixed(st.speed, 0) << "\nMov J" << identifier(use(joints, st.point), "P") << "\n"; break;
            case StepType::LIN: s << "Spd " << fixed(st.speed, 0) << "\nMvs P" << identifier(use(poses, st.point), "P") << "\n"; break;
            case StepType::CIRC: {
                const std::string from = previousPoint(p, i);
                s << "Spd " << fixed(st.speed, 0) << "\nMvr P" << identifier(use(poses, from.empty() ? st.via : from), "P") << ", P" << identifier(use(poses, st.via), "P")
                  << ", P" << identifier(use(poses, st.point), "P") << "\n";
                break;
            }
            case StepType::Wait: s << "Dly " << fixed(st.seconds, 2) << "\n"; break;
            case StepType::Grip: s << "' grip " << st.part << "\nM_Out(" << st.output << ")=1\nDly " << fixed(gripSeconds(st), 2) << "\n"; break;
            case StepType::Release: s << "M_Out(" << st.output << ")=0\nDly " << fixed(gripSeconds(st), 2) << "\n"; break;
            case StepType::Output: s << "M_Out(" << st.output << ")=" << (st.value ? 1 : 0) << "\n"; break;
            case StepType::Message: s << "' " << plainText(st.text, 80) << "\n"; break;
            case StepType::Pause: s << "' " << plainText(st.text, 80) << "\nHlt\n"; break;
            case StepType::WaitInput: s << "Wait M_In(" << st.output << ")=" << (st.value ? 1 : 0) << "\n"; break;
            case StepType::Call: s << "CallP \"" << upper(identifier(st.text, "P")) << "\"\n"; break;
            case StepType::Show:
            case StepType::Hide:
            case StepType::Place:
            case StepType::Home: s << "' simulation: " << simWord(st.type) << st.part << "\n"; break;
        }
        s << (st.blend > 0 ? "Cnt 0\n" : "");
    }
    s << "End\n";
    for (const auto& n : joints) data << "J" << identifier(n, "P") << "=(" << jointText(robot, p, n, ",") << ",0,0)\n";
    for (const auto& n : poses) data << "P" << identifier(n, "P") << "=(" << rpyText(toolPose(robot, p, n), ",") << ",0,0)(7,0)\n";
    out.files.push_back({upper(name) + ".prg", s.str() + data.str()});
    out.notes.push_back("MELFA BASIC: joints J..., poses P... (X, Y, Z, A, B, C about X, Y, Z) after the program; the flag (7,0) is a right, above, non-flip arm: "
                        "check it against the taught poses.");
    return out;
}

ControllerFiles doosanProgram(const RobotModel& robot, const Program& p) {
    ControllerFiles out;
    const std::string name = identifier(p.name, "P");
    std::ostringstream s;
    s << "# Written by ctrl3CAD for " << robot.name << ". Check it in manual mode at low speed first.\n";
    for (const ProgramStep& st : p.steps) {
        if (!st.comment.empty()) s << "# " << st.comment << "\n";
        const std::string r = st.blend > 0 ? ", radius=" + fixed(st.blend, 1) : std::string();
        const auto posx = [&](const std::string& n) {
            const Transform t = toolPose(robot, p, n);
            return "posx(" + zyzText(t) + ")";
        };
        if (st.type == StepType::LIN || st.type == StepType::CIRC) s << "set_tcp(\"" << (st.tool.empty() ? std::string("ctrl3d") : plainText(st.tool, 30)) << "\")\n";
        switch (st.type) {
            case StepType::PTP:
                s << "movej([" << jointText(robot, p, st.point) << "], vel=" << fixed(st.speed, 0) << ", acc=" << fixed(st.speed, 0) << r << ")\n";
                break;
            case StepType::LIN: s << "movel(" << posx(st.point) << ", vel=" << fixed(st.speed, 0) << ", acc=" << fixed(st.speed * 2, 0) << r << ")\n"; break;
            case StepType::CIRC:
                s << "movec(" << posx(st.via) << ", " << posx(st.point) << ", vel=" << fixed(st.speed, 0) << ", acc=" << fixed(st.speed * 2, 0) << r << ")\n";
                break;
            case StepType::Wait: s << "wait(" << fixed(st.seconds, 2) << ")\n"; break;
            case StepType::Grip: s << "# grip " << st.part << "\nset_digital_output(" << st.output << ", ON)\nwait(" << fixed(gripSeconds(st), 2) << ")\n"; break;
            case StepType::Release: s << "set_digital_output(" << st.output << ", OFF)\nwait(" << fixed(gripSeconds(st), 2) << ")\n"; break;
            case StepType::Output: s << "set_digital_output(" << st.output << ", " << (st.value ? "ON" : "OFF") << ")\n"; break;
            case StepType::Message: s << "tp_log(\"" << plainText(st.text, 80) << "\")\n"; break;
            case StepType::Pause: s << "tp_popup(\"" << plainText(st.text.empty() ? std::string("Paused") : st.text, 80) << "\", DR_PM_MESSAGE)\n"; break;
            case StepType::WaitInput: s << "wait_digital_input(" << st.output << ", " << (st.value ? "ON" : "OFF") << ")\n"; break;
            case StepType::Call: s << "sub_program_run(\"" << identifier(st.text, "P") << "\")\n"; break;
            case StepType::Show:
            case StepType::Hide:
            case StepType::Place:
            case StepType::Home: s << "# simulation: " << simWord(st.type) << st.part << "\n"; break;
        }
    }
    out.files.push_back({name + ".py", s.str()});
    out.notes.push_back("Doosan DRL: joints in degrees, posx(X, Y, Z, A, B, C) with Z-Y-Z angles in the robot's base; register the TCP \"ctrl3d\" (and the named "
                        "tools) on the controller.");
    return out;
}

ControllerFiles gcodeProgram(const RobotModel& robot, const Program& p) {
    ControllerFiles out;
    const std::string name = identifier(p.name, "P");
    std::ostringstream s;
    s << "; " << name << ": written by ctrl3CAD for " << robot.name << " - the tool's pose (X Y Z mm, A B C degrees about X Y Z) in the robot's base\n"
      << "G21 G90 G94\n";
    const auto line = [&](const char* g, const Transform& t, double feed) {
        const auto r = toRpy(t);
        s << g << " X" << fixed(t.m[3]) << " Y" << fixed(t.m[7]) << " Z" << fixed(t.m[11]) << " A" << fixed(r[0]) << " B" << fixed(r[1]) << " C" << fixed(r[2]);
        if (feed > 0) s << " F" << fixed(feed * 60.0, 0);
        s << "\n";
    };
    std::string at;
    for (std::size_t i = 0; i < p.steps.size(); ++i) {
        const ProgramStep& st = p.steps[i];
        if (!st.comment.empty()) s << "(" << plainText(st.comment, 60) << ")\n";
        switch (st.type) {
            case StepType::PTP: line("G0", toolPose(robot, p, st.point), 0); at = st.point; break;
            case StepType::LIN: line("G1", toolPose(robot, p, st.point), st.speed); at = st.point; break;
            case StepType::CIRC: {
                // An arc in space: straight pieces along the circle through the start, the via and the end.
                const Transform a = toolPose(robot, p, at.empty() ? st.via : at), b = toolPose(robot, p, st.via), c = toolPose(robot, p, st.point);
                const std::array<double, 3> pa{a.m[3], a.m[7], a.m[11]}, pb{b.m[3], b.m[7], b.m[11]}, pc{c.m[3], c.m[7], c.m[11]};
                const auto sub = [](const std::array<double, 3>& x, const std::array<double, 3>& y) { return std::array<double, 3>{x[0] - y[0], x[1] - y[1], x[2] - y[2]}; };
                const auto dot = [](const std::array<double, 3>& x, const std::array<double, 3>& y) { return x[0] * y[0] + x[1] * y[1] + x[2] * y[2]; };
                const auto cross = [](const std::array<double, 3>& x, const std::array<double, 3>& y) {
                    return std::array<double, 3>{x[1] * y[2] - x[2] * y[1], x[2] * y[0] - x[0] * y[2], x[0] * y[1] - x[1] * y[0]};
                };
                const auto u = sub(pb, pa), v = sub(pc, pa), w = cross(u, v);
                const double ww = dot(w, w);
                if (ww < 1e-9) {
                    line("G1", b, st.speed);
                    line("G1", c, st.speed);
                } else {
                    // The centre: pa + (|u|^2 (v x w) + |v|^2 (w x u)) / (2 |w|^2).
                    const auto vw = cross(v, w), wu = cross(w, u);
                    const double uu = dot(u, u), vv = dot(v, v);
                    const std::array<double, 3> centre{pa[0] + (uu * vw[0] + vv * wu[0]) / (2 * ww), pa[1] + (uu * vw[1] + vv * wu[1]) / (2 * ww),
                                                       pa[2] + (uu * vw[2] + vv * wu[2]) / (2 * ww)};
                    const auto ra = sub(pa, centre), rb = sub(pb, centre), rc = sub(pc, centre);
                    const double radius = std::sqrt(dot(ra, ra));
                    const double wl = std::sqrt(ww);
                    const std::array<double, 3> n{w[0] / wl, w[1] / wl, w[2] / wl};
                    const auto e1 = std::array<double, 3>{ra[0] / radius, ra[1] / radius, ra[2] / radius};
                    const auto e2 = cross(n, e1);
                    const auto angle = [&](const std::array<double, 3>& r) {
                        double t = std::atan2(dot(r, e2), dot(r, e1));
                        return t < 0 ? t + 2 * 3.14159265358979323846 : t;
                    };
                    const double end = angle(rc);
                    const int pieces = std::max(4, static_cast<int>(std::ceil(end * radius / 5.0)));  // about 5 mm each
                    (void)rb;
                    for (int k = 1; k <= pieces; ++k) {
                        const double t = end * k / pieces;
                        Transform q = k == pieces ? c : a;
                        if (k < pieces) {
                            for (int j = 0; j < 3; ++j) q.m[j * 4 + 3] = centre[static_cast<std::size_t>(j)] + radius * (std::cos(t) * e1[static_cast<std::size_t>(j)] + std::sin(t) * e2[static_cast<std::size_t>(j)]);
                            const Transform& turn = t < angle(rb) ? a : (t < end ? b : c);
                            for (int j = 0; j < 3; ++j) {
                                for (int i2 = 0; i2 < 3; ++i2) q.m[j * 4 + i2] = turn.m[j * 4 + i2];
                            }
                        }
                        line("G1", q, st.speed);
                    }
                }
                at = st.point;
                break;
            }
            case StepType::Wait: s << "G4 P" << fixed(st.seconds, 2) << "\n"; break;
            case StepType::Grip: s << "(grip " << plainText(st.part, 40) << ")\nM62 P" << st.output << "\nG4 P" << fixed(gripSeconds(st), 2) << "\n"; break;
            case StepType::Release: s << "M63 P" << st.output << "\nG4 P" << fixed(gripSeconds(st), 2) << "\n"; break;
            case StepType::Output: s << (st.value ? "M62 P" : "M63 P") << st.output << "\n"; break;
            case StepType::Message: s << "(MSG, " << plainText(st.text, 60) << ")\n"; break;
            case StepType::Pause: s << "(MSG, " << plainText(st.text, 60) << ")\nM0\n"; break;
            case StepType::WaitInput: s << "M66 P" << st.output << " L" << (st.value ? 3 : 4) << " Q600\n"; break;
            case StepType::Call: s << "O<" << identifier(st.text, "P") << "> call\n"; break;
            case StepType::Show:
            case StepType::Hide:
            case StepType::Place:
            case StepType::Home: s << "(simulation: " << simWord(st.type) << plainText(st.part, 40) << ")\n"; break;
        }
    }
    s << "M2\n";
    out.files.push_back({name + ".ngc", s.str()});
    out.notes.push_back("G-code for a robot controller that takes the tool's pose: G0 for PTP (the pose, not the axes), G1 at F mm/min, arcs as 5 mm pieces; "
                        "outputs M62/M63, inputs M66 (LinuxCNC style).");
    return out;
}

std::string controllerFormat(const std::string& maker) {
    if (maker == "ABB") return "rapid";
    if (maker == "FANUC") return "tp";
    if (maker == "Universal Robots") return "urscript";
    if (maker == "Yaskawa") return "inform";
    if (maker == "Staubli") return "val3";
    if (maker == "Kawasaki") return "as";
    if (maker == "Denso") return "pacscript";
    if (maker == "Epson") return "spel";
    if (maker == "Comau") return "pdl2";
    if (maker == "Nachi") return "nachi";
    if (maker == "Mitsubishi") return "melfa";
    if (maker == "Doosan") return "drl";
    return "krl";
}

ControllerFiles controllerProgram(const std::string& format, const RobotModel& robot, const Program& programIn, double j23) {
    const Program program = withHome(programIn, robot.axes().size());
    if (format == "rapid") return rapidProgram(robot, program);
    if (format == "tp") return tpProgram(robot, program, j23);
    if (format == "urscript") return urProgram(robot, program);
    if (format == "inform") return informProgram(robot, program);
    if (format == "val3") return val3Program(robot, program);
    if (format == "as") return asProgram(robot, program);
    if (format == "pacscript") return densoProgram(robot, program);
    if (format == "spel") return epsonProgram(robot, program);
    if (format == "pdl2") return comauProgram(robot, program);
    if (format == "nachi") return nachiProgram(robot, program);
    if (format == "melfa") return melfaProgram(robot, program);
    if (format == "drl") return doosanProgram(robot, program);
    if (format == "gcode") return gcodeProgram(robot, program);
    return krlProgram(robot, program);
}

ControllerFiles controllerProgram(const std::string& format, const RobotModel& robot, const Program& program, const std::vector<Program>& library, double j23) {
    ControllerFiles out = controllerProgram(format, robot, program, j23);
    std::vector<std::string> done{program.name};
    std::vector<const Program*> todo{&program};
    while (!todo.empty()) {
        const Program* p = todo.back();
        todo.pop_back();
        for (const auto& st : p->steps) {
            if (st.type != StepType::Call || std::find(done.begin(), done.end(), st.text) != done.end()) continue;
            done.push_back(st.text);
            const Program* called = nullptr;
            for (const auto& q : library) {
                if (q.name == st.text && q.robot == program.robot) called = &q;
            }
            if (!called) {
                out.notes.push_back(program.name + " calls " + st.text + ", which this robot has no program of: write it on the controller.");
                continue;
            }
            // RAPID: a called program is a procedure by its name, not another main.
            const ControllerFiles more = format == "rapid"  ? rapidProgram(robot, *called, false)
                                         : format == "pdl2" ? comauProgram(robot, *called, false)
                                                            : controllerProgram(format, robot, *called, j23);
            out.files.insert(out.files.end(), more.files.begin(), more.files.end());
            todo.push_back(called);
        }
    }
    if (done.size() > 1) {
        out.notes.push_back(format == "urscript" ? "Called programs are in their own scripts: put their def ... end before the calling script's moves (or load them as URCap functions)."
                                                 : "Called programs are written too, each in its own files: load them with the main program.");
    }
    return out;
}

Program arcsToLines(const RobotModel& robot, const Program& in, double tolerance, std::vector<std::string>* problems) {
    Program out = in;
    out.steps.clear();
    tolerance = std::max(tolerance, 0.001);
    using V = std::array<double, 3>;
    const auto sub = [](const V& x, const V& y) { return V{x[0] - y[0], x[1] - y[1], x[2] - y[2]}; };
    const auto dot = [](const V& x, const V& y) { return x[0] * y[0] + x[1] * y[1] + x[2] * y[2]; };
    const auto cross = [](const V& x, const V& y) { return V{x[1] * y[2] - x[2] * y[1], x[2] * y[0] - x[0] * y[2], x[0] * y[1] - x[1] * y[0]}; };
    std::string at;
    for (const ProgramStep& st : in.steps) {
        const bool move = st.type == StepType::PTP || st.type == StepType::LIN || st.type == StepType::CIRC;
        if (st.type != StepType::CIRC || at.empty() || !in.find(st.via) || !in.find(st.point)) {
            out.steps.push_back(st);
            if (move) at = st.point;
            continue;
        }
        const Transform& tool = in.toolOf(st);
        const auto pose = [&](const std::string& n) { return flangePose(robot, axesOf(robot, *in.find(n))) * tool; };
        const Transform a = pose(at), b = pose(st.via), c = pose(st.point);
        const V pa{a.m[3], a.m[7], a.m[11]}, pb{b.m[3], b.m[7], b.m[11]}, pc{c.m[3], c.m[7], c.m[11]};
        const V u = sub(pb, pa), v = sub(pc, pa), w = cross(u, v);
        const double ww = dot(w, w);
        if (ww < 1e-9) {
            // Three points on a line: through the via straight.
            ProgramStep s1 = st;
            s1.type = StepType::LIN;
            s1.point = st.via;
            s1.via.clear();
            ProgramStep s2 = s1;
            s2.point = st.point;
            out.steps.push_back(s1);
            out.steps.push_back(s2);
            at = st.point;
            continue;
        }
        const V vw = cross(v, w), wu = cross(w, u);
        const double uu = dot(u, u), vv = dot(v, v);
        const V centre{pa[0] + (uu * vw[0] + vv * wu[0]) / (2 * ww), pa[1] + (uu * vw[1] + vv * wu[1]) / (2 * ww), pa[2] + (uu * vw[2] + vv * wu[2]) / (2 * ww)};
        const V ra = sub(pa, centre), rb = sub(pb, centre), rc = sub(pc, centre);
        const double radius = std::sqrt(dot(ra, ra));
        const double wl = std::sqrt(ww);
        const V n{w[0] / wl, w[1] / wl, w[2] / wl};
        const V e1{ra[0] / radius, ra[1] / radius, ra[2] / radius};
        const V e2 = cross(n, e1);
        const auto angle = [&](const V& r) {
            const double t = std::atan2(dot(r, e2), dot(r, e1));
            return t < 0 ? t + 2 * 3.14159265358979323846 : t;
        };
        const double end = angle(rc), mid = angle(rb);
        // Pieces short enough that the chord stays within the tolerance of the circle.
        const double piece = tolerance >= radius ? 3.14159265358979323846 / 2 : 2.0 * std::acos(1.0 - tolerance / radius);
        const int pieces = std::max(2, static_cast<int>(std::ceil(end / piece)));
        const auto qa = quaternionOf(a), qb = quaternionOf(b), qc = quaternionOf(c);
        std::vector<double> seed = axesOf(robot, *in.find(at));
        const ProgramPoint* endPoint = in.find(st.point);
        const std::size_t n0 = robot.axes().size();
        for (int k = 1; k <= pieces; ++k) {
            ProgramStep line = st;
            line.type = StepType::LIN;
            line.via.clear();
            if (k < pieces) {
                const double t = end * k / pieces;
                const V p{centre[0] + radius * (std::cos(t) * e1[0] + std::sin(t) * e2[0]), centre[1] + radius * (std::cos(t) * e1[1] + std::sin(t) * e2[1]),
                          centre[2] + radius * (std::cos(t) * e1[2] + std::sin(t) * e2[2])};
                // The tool turns from the start to the via, then from the via to the end.
                const auto q = t <= mid ? slerp(qa, qb, mid > 0 ? t / mid : 1.0) : slerp(qb, qc, end > mid ? (t - mid) / (end - mid) : 1.0);
                const IkResult ik = inverse(robot, fromQuaternion(q, p), seed, tool);
                const std::string name = st.point + "_ARC" + std::to_string(k);
                if (!ik.reached && problems) problems->push_back(name + ": out of the robot's reach");
                seed = ik.axes;
                std::vector<double> full = ik.axes;
                // The external axes as at the arc's end.
                if (endPoint && endPoint->axes.size() > n0) full.insert(full.end(), endPoint->axes.begin() + static_cast<std::ptrdiff_t>(n0), endPoint->axes.end());
                bool replaced = false;
                for (auto& q2 : out.points) {
                    if (q2.name == name) q2.axes = full, replaced = true;
                }
                if (!replaced) out.points.push_back({name, full});
                line.point = name;
                line.blend = std::min(radius * piece / 3.0, std::max(st.blend, tolerance * 4.0));
                if (k > 1) line.comment.clear();
            }
            out.steps.push_back(line);
        }
        at = st.point;
    }
    return out;
}

std::vector<Program> splitProgram(const Program& program, std::size_t maxSteps) {
    if (maxSteps == 0 || program.steps.size() <= maxSteps) return {program};
    std::vector<Program> out;
    Program main = program;
    main.steps.clear();
    std::vector<Program> parts;
    for (std::size_t from = 0, n = 1; from < program.steps.size(); from += maxSteps, ++n) {
        Program part = program;
        part.name = program.name + "_" + std::to_string(n);
        part.steps.assign(program.steps.begin() + static_cast<std::ptrdiff_t>(from),
                          program.steps.begin() + static_cast<std::ptrdiff_t>(std::min(program.steps.size(), from + maxSteps)));
        // Only the points it goes to.
        std::vector<ProgramPoint> used;
        for (const auto& pt : program.points) {
            if (std::any_of(part.steps.begin(), part.steps.end(), [&](const ProgramStep& s) { return s.point == pt.name || s.via == pt.name; })) used.push_back(pt);
        }
        part.points = used;
        ProgramStep call;
        call.type = StepType::Call;
        call.text = part.name;
        call.comment = "part " + std::to_string(n);
        main.steps.push_back(call);
        parts.push_back(std::move(part));
    }
    main.points.clear();
    out.push_back(main);
    out.insert(out.end(), parts.begin(), parts.end());
    return out;
}

ControllerFiles exportProgram(const std::string& format, const RobotModel& robot, const Program& programIn, const std::vector<Program>& libraryIn,
                              const ExportOptions& options) {
    std::vector<std::string> problems;
    std::vector<Program> library;
    for (const auto& p : libraryIn) library.push_back(options.arcTolerance > 0 ? arcsToLines(robot, p, options.arcTolerance) : p);
    Program program = options.arcTolerance > 0 ? arcsToLines(robot, programIn, options.arcTolerance, &problems) : programIn;
    std::size_t parts = 0;
    if (options.maxSteps > 0 && program.steps.size() > options.maxSteps) {
        auto split = splitProgram(program, options.maxSteps);
        program = split.front();
        parts = split.size() - 1;
        library.insert(library.end(), split.begin() + 1, split.end());
    }
    ControllerFiles out = controllerProgram(format, robot, program, library, options.j23);
    if (options.arcTolerance > 0) out.notes.push_back("Arcs written as straight pieces, within " + fixed(options.arcTolerance, 3) + " mm of the circle.");
    if (parts > 0) out.notes.push_back(program.name + " cut into " + std::to_string(parts) + " parts of at most " + std::to_string(options.maxSteps) + " steps, called in turn (no blend between parts).");
    for (const auto& p : problems) out.notes.push_back(p);
    return out;
}

CycleReport cycleReport(const RobotModel& robot, const Program& program, const ProgramRun& run) {
    CycleReport out;
    out.total = run.duration;
    std::string at;
    for (std::size_t i = 0; i < program.steps.size() && i < run.stepStart.size() && i < run.stepEnd.size(); ++i) {
        const ProgramStep& st = program.steps[i];
        CycleRow r;
        r.step = static_cast<int>(i) + 1;
        r.type = toString(st.type);
        r.comment = st.comment;
        r.start = run.stepStart[i];
        r.end = run.stepEnd[i];
        r.seconds = std::max(0.0, r.end - r.start);
        switch (st.type) {
            case StepType::PTP:
            case StepType::LIN:
            case StepType::CIRC:
            case StepType::Home: r.kind = "move"; break;
            case StepType::Wait:
            case StepType::WaitInput:
            case StepType::Pause: r.kind = "wait"; break;
            case StepType::Output:
            case StepType::Grip:
            case StepType::Release: r.kind = "switch"; break;
            case StepType::Call: r.kind = "call"; break;
            default: r.kind = "other"; break;
        }
        if (st.type == StepType::Call) r.target = st.text;
        else if (st.type == StepType::Grip) r.target = st.part;
        else if (st.type == StepType::Output || st.type == StepType::WaitInput) r.target = std::to_string(st.output) + (st.value ? " on" : " off");
        else r.target = st.point;
        if ((st.type == StepType::LIN || st.type == StepType::CIRC) && !at.empty() && program.find(at) && program.find(st.point)) {
            // The tool's way: along the samples of the step.
            const Transform& tool = program.toolOf(st);
            std::optional<std::array<double, 3>> last;
            for (const auto& smp : run.samples) {
                if (smp.t < r.start - 1e-9 || smp.t > r.end + 1e-9) continue;
                const std::vector<double> arm(smp.axes.begin(), smp.axes.begin() + static_cast<std::ptrdiff_t>(std::min(smp.axes.size(), robot.axes().size())));
                const Transform t = flangePose(robot, arm) * tool;
                const std::array<double, 3> p{t.m[3], t.m[7], t.m[11]};
                if (last) r.distance += std::sqrt(std::pow(p[0] - (*last)[0], 2) + std::pow(p[1] - (*last)[1], 2) + std::pow(p[2] - (*last)[2], 2));
                last = p;
            }
            r.speed = r.seconds > 1e-9 ? r.distance / r.seconds : 0.0;
        }
        if (st.type == StepType::PTP || st.type == StepType::LIN || st.type == StepType::CIRC) at = st.point;
        if (st.type == StepType::Home) at = "HOME";
        r.share = out.total > 0 ? r.seconds / out.total : 0.0;
        (r.kind == "move" ? out.moving : r.kind == "wait" ? out.waiting : r.kind == "switch" ? out.switching : out.calling) += r.seconds;
        out.rows.push_back(r);
    }
    std::vector<const CycleRow*> order;
    for (const auto& r : out.rows) order.push_back(&r);
    std::stable_sort(order.begin(), order.end(), [](const CycleRow* a, const CycleRow* b) { return a->seconds > b->seconds; });
    for (std::size_t k = 0; k < order.size() && k < 5; ++k) {
        if (order[k]->seconds > 0) out.slowest.push_back(order[k]->step);
    }
    return out;
}

std::string cycleCsv(const CycleReport& report) {
    std::ostringstream out;
    out << "step;type;target;kind;start s;end s;time s;share %;distance mm;speed mm/s;comment\n";
    for (const auto& r : report.rows) {
        out << r.step << ";" << r.type << ";" << r.target << ";" << r.kind << ";" << fixed(r.start, 3) << ";" << fixed(r.end, 3) << ";" << fixed(r.seconds, 3) << ";"
            << fixed(r.share * 100.0, 1) << ";" << fixed(r.distance, 1) << ";" << fixed(r.speed, 1) << ";" << r.comment << "\n";
    }
    out << ";;;total;;;" << fixed(report.total, 3) << ";100.0;;;\n";
    return out.str();
}

void weavePath(std::vector<std::array<double, 3>>& positions, std::vector<std::array<double, 3>>& normals, const Weave& w,
               std::vector<std::array<double, 3>>* tangents) {
    using V = std::array<double, 3>;
    if (positions.size() < 2 || w.amplitude <= 0 || w.wavelength <= 0) return;
    normals.resize(positions.size(), normals.empty() ? V{0, 0, 1} : normals.back());
    const auto sub = [](const V& a, const V& b) { return V{a[0] - b[0], a[1] - b[1], a[2] - b[2]}; };
    const auto len = [](const V& a) { return std::sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]); };
    const auto unit = [&](const V& a) {
        const double l = len(a);
        return l > 1e-12 ? V{a[0] / l, a[1] / l, a[2] / l} : a;
    };
    const auto cross = [](const V& a, const V& b) { return V{a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]}; };
    // Arc length at each point.
    std::vector<double> at{0.0};
    for (std::size_t i = 1; i < positions.size(); ++i) at.push_back(at.back() + len(sub(positions[i], positions[i - 1])));
    const double total = at.back();
    if (total < 1e-9) return;
    // Where along the path, and how far across (in amplitudes, -1..1) and along (for the circle).
    struct Sample {
        double s, across, along;
    };
    std::vector<Sample> samples;
    const int waves = std::max(1, static_cast<int>(std::lround(total / w.wavelength)));
    const double wl = total / waves;
    const double pi = 3.14159265358979323846;
    for (int k = 0; k < waves; ++k) {
        const double s0 = k * wl;
        if (w.pattern == "sine" || w.pattern == "circle") {
            const int n = std::max(4, w.pointsPerWave);
            for (int j = 0; j < n; ++j) {
                const double f = static_cast<double>(j) / n, a = 2 * pi * f;
                if (w.pattern == "sine") samples.push_back({s0 + f * wl, std::sin(a), 0.0});
                else samples.push_back({s0 + f * wl, std::sin(a), std::cos(a) - 1.0});  // a loop: back and round
            }
        } else if (w.pattern == "triangle") {
            samples.push_back({s0, 0.0, 0.0});
            samples.push_back({s0 + 0.25 * wl, 1.0, 0.0});
            samples.push_back({s0 + 0.5 * wl, 0.0, -0.25 * wl / std::max(w.amplitude, 1e-9)});
            samples.push_back({s0 + 0.75 * wl, -1.0, 0.0});
        } else {  // zigzag
            samples.push_back({s0, 0.0, 0.0});
            samples.push_back({s0 + 0.25 * wl, 1.0, 0.0});
            samples.push_back({s0 + 0.75 * wl, -1.0, 0.0});
        }
    }
    samples.push_back({total, 0.0, 0.0});
    std::vector<V> outP, outN, outT;
    std::size_t seg = 0;
    for (const auto& smp : samples) {
        while (seg + 2 < positions.size() && at[seg + 1] < smp.s) ++seg;
        const double l = at[seg + 1] - at[seg];
        const double t = l > 1e-12 ? std::clamp((smp.s - at[seg]) / l, 0.0, 1.0) : 0.0;
        const V& a = positions[seg];
        const V& b = positions[seg + 1];
        V p{a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t};
        const V n = unit(V{normals[seg][0] + (normals[seg + 1][0] - normals[seg][0]) * t, normals[seg][1] + (normals[seg + 1][1] - normals[seg][1]) * t,
                           normals[seg][2] + (normals[seg + 1][2] - normals[seg][2]) * t});
        const V tangent = unit(sub(b, a));
        const V across = unit(cross(n, tangent));
        const double alongMm = smp.along * w.amplitude;
        for (int k = 0; k < 3; ++k) p[static_cast<std::size_t>(k)] += across[static_cast<std::size_t>(k)] * smp.across * w.amplitude + tangent[static_cast<std::size_t>(k)] * alongMm;
        outP.push_back(p);
        outN.push_back(n);
        outT.push_back(tangent);
    }
    positions = std::move(outP);
    normals = std::move(outN);
    if (tangents) *tangents = std::move(outT);
}

std::string mechanismText(const ToolMechanism& m) {
    std::ostringstream out;
    out << "mechanism|" << m.name << "\noutput|" << m.output << "\nseconds|" << num(m.seconds) << "\n";
    for (const auto& j : m.joints) out << "joint|" << j.joint << "|" << num(j.open) << "|" << num(j.closed) << "\n";
    return out.str();
}

std::optional<ToolMechanism> mechanismFromText(const std::string& text) {
    ToolMechanism m;
    bool named = false;
    std::istringstream in(text);
    for (std::string line; std::getline(in, line);) {
        const auto f = split(line, '|');
        if (f.empty()) continue;
        if (f[0] == "mechanism" && f.size() >= 2) m.name = f[1], named = true;
        else if (f[0] == "output" && f.size() >= 2) m.output = std::atoi(f[1].c_str());
        else if (f[0] == "seconds" && f.size() >= 2) m.seconds = std::max(0.0, std::atof(f[1].c_str()));
        else if (f[0] == "joint" && f.size() >= 4) m.joints.push_back({f[1], std::atof(f[2].c_str()), std::atof(f[3].c_str())});
    }
    if (!named) return std::nullopt;
    return m;
}

double mechanismClosed(const ToolMechanism& m, const std::vector<ProgramEvent>& events, double t) {
    // It moves at a steady speed (all the way in 'seconds') towards the state its output asks for.
    const auto toward = [&](double from, double to, double dt) {
        if (m.seconds <= 0) return to;
        const double step = dt / m.seconds;
        return to > from ? std::min(to, from + step) : std::max(to, from - step);
    };
    double state = 0.0, target = 0.0, since = 0.0;
    bool started = false;
    for (const auto& e : events) {
        if (e.t > t + 1e-12) break;
        const bool ours = e.output == m.output && (e.type == StepType::Grip || e.type == StepType::Release || e.type == StepType::Output);
        if (!ours) continue;
        if (started) state = toward(state, target, e.t - since);
        target = e.value ? 1.0 : 0.0;
        since = e.t;
        started = true;
    }
    if (!started) return 0.0;
    return toward(state, target, t - since);
}

}  // namespace ctrl3d::core::robot
