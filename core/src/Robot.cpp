// Industrial robots: forward and inverse kinematics of a chain of links.

#include "ctrl3d/core/Robot.h"

#include <algorithm>
#include <cctype>
#include <cmath>

namespace ctrl3d::core::robot {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg = kPi / 180.0;

Transform rpyTransform(const std::array<double, 3>& xyz, const std::array<double, 3>& rpy) {
    return Transform::translation(xyz[0], xyz[1], xyz[2]) * Transform::rotation(0, 0, 1, rpy[2] * kDeg) * Transform::rotation(0, 1, 0, rpy[1] * kDeg) *
           Transform::rotation(1, 0, 0, rpy[0] * kDeg);
}

// The rotation taking 'from' to 'to' as a vector (axis times angle, radians).
std::array<double, 3> rotationError(const Transform& to, const Transform& from) {
    // R = Rto * Rfrom^T
    double R[3][3];
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            double s = 0.0;
            for (int k = 0; k < 3; ++k) s += to.m[i * 4 + k] * from.m[j * 4 + k];
            R[i][j] = s;
        }
    }
    const double c = std::clamp((R[0][0] + R[1][1] + R[2][2] - 1.0) / 2.0, -1.0, 1.0);
    const double angle = std::acos(c);
    std::array<double, 3> v{R[2][1] - R[1][2], R[0][2] - R[2][0], R[1][0] - R[0][1]};
    const double s = std::sin(angle);
    if (angle < 1e-9) return {v[0] / 2.0, v[1] / 2.0, v[2] / 2.0};
    if (std::fabs(s) < 1e-6) {
        // Half a turn: the axis from the diagonal.
        std::array<double, 3> axis{std::sqrt(std::max(0.0, (R[0][0] + 1) / 2)), std::sqrt(std::max(0.0, (R[1][1] + 1) / 2)),
                                   std::sqrt(std::max(0.0, (R[2][2] + 1) / 2))};
        if (R[0][1] < 0) axis[1] = -axis[1];
        if (R[0][2] < 0) axis[2] = -axis[2];
        return {axis[0] * angle, axis[1] * angle, axis[2] * angle};
    }
    const double k = angle / (2.0 * s);
    return {v[0] * k, v[1] * k, v[2] * k};
}

// Solves A x = b (n x n, by elimination with pivoting).
bool solve(std::vector<double> A, std::vector<double> b, int n, std::vector<double>& x) {
    for (int c = 0; c < n; ++c) {
        int p = c;
        for (int r = c + 1; r < n; ++r) {
            if (std::fabs(A[r * n + c]) > std::fabs(A[p * n + c])) p = r;
        }
        if (std::fabs(A[p * n + c]) < 1e-15) return false;
        if (p != c) {
            for (int k = 0; k < n; ++k) std::swap(A[c * n + k], A[p * n + k]);
            std::swap(b[c], b[p]);
        }
        for (int r = c + 1; r < n; ++r) {
            const double f = A[r * n + c] / A[c * n + c];
            for (int k = c; k < n; ++k) A[r * n + k] -= f * A[c * n + k];
            b[r] -= f * b[c];
        }
    }
    x.assign(n, 0.0);
    for (int r = n - 1; r >= 0; --r) {
        double s = b[r];
        for (int k = r + 1; k < n; ++k) s -= A[r * n + k] * x[k];
        x[r] = s / A[r * n + r];
    }
    return true;
}

}  // namespace

std::vector<int> RobotModel::axes() const {
    std::vector<int> out;
    for (std::size_t i = 0; i < joints.size(); ++i) {
        if (joints[i].mimic < 0) out.push_back(static_cast<int>(i));
    }
    return out;
}

std::vector<double> jointValues(const RobotModel& robot, const std::vector<double>& axes) {
    std::vector<double> values(robot.joints.size(), 0.0);
    const auto main = robot.axes();
    for (std::size_t k = 0; k < main.size() && k < axes.size(); ++k) values[main[k]] = axes[k];
    for (std::size_t i = 0; i < robot.joints.size(); ++i) {
        const RobotJoint& j = robot.joints[i];
        if (j.mimic >= 0 && j.mimic < static_cast<int>(values.size())) values[i] = j.mimicOffset + j.mimicRatio * values[j.mimic];
    }
    return values;
}

namespace {

std::array<double, 3> unitArm(int i) {
    const double a = i * 2.0 * 3.14159265358979323846 / 3.0;
    return {std::cos(a), std::sin(a), 0.0};
}

}  // namespace

std::optional<std::array<double, 3>> deltaPlatform(const DeltaGeometry& d, const std::array<double, 3>& motors) {
    // Each arm: the sphere of the rods' reach about its elbow, moved in by the platform's radius.
    std::array<std::array<double, 3>, 3> c;
    for (int i = 0; i < 3; ++i) {
        const auto u = unitArm(i);
        const double t = motors[static_cast<std::size_t>(i)] * kDeg;
        const double radial = d.baseRadius + d.upperArm * std::cos(t) - d.platformRadius;
        c[static_cast<std::size_t>(i)] = {u[0] * radial, u[1] * radial, d.height - d.upperArm * std::sin(t)};
    }
    // Three spheres of the same radius: the point below where they meet.
    const auto sub = [](const std::array<double, 3>& a, const std::array<double, 3>& b) { return std::array<double, 3>{a[0] - b[0], a[1] - b[1], a[2] - b[2]}; };
    const auto dot = [](const std::array<double, 3>& a, const std::array<double, 3>& b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; };
    const auto cross = [](const std::array<double, 3>& a, const std::array<double, 3>& b) {
        return std::array<double, 3>{a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
    };
    const auto e12 = sub(c[1], c[0]), e13 = sub(c[2], c[0]);
    const double d12 = std::sqrt(dot(e12, e12));
    if (d12 < 1e-9) return std::nullopt;
    const std::array<double, 3> ex{e12[0] / d12, e12[1] / d12, e12[2] / d12};
    const double i = dot(ex, e13);
    std::array<double, 3> ey{e13[0] - i * ex[0], e13[1] - i * ex[1], e13[2] - i * ex[2]};
    const double ly = std::sqrt(dot(ey, ey));
    if (ly < 1e-9) return std::nullopt;
    for (double& v : ey) v /= ly;
    const auto ez = cross(ex, ey);
    const double j = dot(ey, e13);
    // With the same radius r for all: x = d/2, y = (i^2 + j^2 - 2 i x) / (2 j), z^2 = r^2 - x^2 - y^2.
    const double r = d.lowerArm;
    const double x = d12 / 2.0;
    const double y = (i * i + j * j - 2.0 * i * x) / (2.0 * j);
    const double zz = r * r - x * x - y * y;
    if (zz < 0) return std::nullopt;
    const double z = std::sqrt(zz);
    std::array<double, 3> a{}, b{};
    for (int k = 0; k < 3; ++k) {
        a[static_cast<std::size_t>(k)] = c[0][static_cast<std::size_t>(k)] + x * ex[static_cast<std::size_t>(k)] + y * ey[static_cast<std::size_t>(k)] + z * ez[static_cast<std::size_t>(k)];
        b[static_cast<std::size_t>(k)] = c[0][static_cast<std::size_t>(k)] + x * ex[static_cast<std::size_t>(k)] + y * ey[static_cast<std::size_t>(k)] - z * ez[static_cast<std::size_t>(k)];
    }
    return a[2] < b[2] ? a : b;
}

std::optional<std::array<double, 3>> deltaMotors(const DeltaGeometry& d, const std::array<double, 3>& p) {
    std::array<double, 3> out{};
    for (int i = 0; i < 3; ++i) {
        const auto u = unitArm(i);
        const std::array<double, 3> t{-u[1], u[0], 0.0};
        // The rods' lower end from the motor's axis: out along the arm (a), across it (b), up (c).
        const std::array<double, 3> q{p[0] + d.platformRadius * u[0] - d.baseRadius * u[0], p[1] + d.platformRadius * u[1] - d.baseRadius * u[1], p[2] - d.height};
        const double a = q[0] * u[0] + q[1] * u[1], b = q[0] * t[0] + q[1] * t[1], c = q[2];
        // (a - L cos th)^2 + b^2 + (c + L sin th)^2 = l^2  ->  a cos th - c sin th = K
        const double L = d.upperArm, l = d.lowerArm;
        const double K = (a * a + b * b + c * c + L * L - l * l) / (2.0 * L);
        const double R = std::sqrt(a * a + c * c);
        if (R < 1e-9 || std::abs(K) > R) return std::nullopt;
        const double delta = std::atan2(c, a);
        // Two elbows: the one out from the middle (the arm's own side).
        const double t1 = -delta + std::acos(K / R), t2 = -delta - std::acos(K / R);
        const double th = std::cos(t1) >= std::cos(t2) ? t1 : t2;
        double deg = th / kDeg;
        while (deg > 180.0) deg -= 360.0;
        while (deg < -180.0) deg += 360.0;
        out[static_cast<std::size_t>(i)] = deg;
    }
    return out;
}

namespace {

std::vector<Transform> deltaPoses(const RobotModel& robot, const std::vector<double>& axes) {
    const DeltaGeometry& d = *robot.delta;
    std::vector<Transform> poses(robot.links.size());
    const std::array<double, 3> m{axes.size() > 0 ? axes[0] : 0.0, axes.size() > 1 ? axes[1] : 0.0, axes.size() > 2 ? axes[2] : 0.0};
    const auto p = deltaPlatform(d, m).value_or(std::array<double, 3>{0, 0, d.height - d.lowerArm});
    for (int i = 0; i < 3; ++i) {
        const auto u = unitArm(i);
        const std::array<double, 3> t{-u[1], u[0], 0.0};
        const double th = m[static_cast<std::size_t>(i)] * kDeg;
        // The upper arm turns about its motor's axis (across the arm).
        if (static_cast<std::size_t>(1 + i) < poses.size()) {
            poses[static_cast<std::size_t>(1 + i)] = Transform::translation(u[0] * d.baseRadius, u[1] * d.baseRadius, d.height) *
                                                     Transform::rotation(0, 0, 1, i * 2.0 * 3.14159265358979323846 / 3.0) * Transform::rotation(0, 1, 0, th);
        }
        const std::array<double, 3> elbow{u[0] * (d.baseRadius + d.upperArm * std::cos(th)), u[1] * (d.baseRadius + d.upperArm * std::cos(th)),
                                          d.height - d.upperArm * std::sin(th)};
        const std::array<double, 3> foot{p[0] + u[0] * d.platformRadius, p[1] + u[1] * d.platformRadius, p[2]};
        std::array<double, 3> z{foot[0] - elbow[0], foot[1] - elbow[1], foot[2] - elbow[2]};
        const double zl = std::sqrt(z[0] * z[0] + z[1] * z[1] + z[2] * z[2]);
        for (double& v : z) v /= zl > 0 ? zl : 1.0;
        // The rod's frame: Z down the rod, X across (as near the motor's axis as the rod lets it).
        std::array<double, 3> x{t[0] - (t[0] * z[0] + t[1] * z[1]) * z[0], t[1] - (t[0] * z[0] + t[1] * z[1]) * z[1], -(t[0] * z[0] + t[1] * z[1]) * z[2]};
        const double xl = std::sqrt(x[0] * x[0] + x[1] * x[1] + x[2] * x[2]);
        for (double& v : x) v /= xl > 0 ? xl : 1.0;
        const std::array<double, 3> y{z[1] * x[2] - z[2] * x[1], z[2] * x[0] - z[0] * x[2], z[0] * x[1] - z[1] * x[0]};
        for (int side = 0; side < 2; ++side) {
            const double off = (side == 0 ? -0.5 : 0.5) * d.rodGap;
            Transform r;
            for (int k = 0; k < 3; ++k) {
                r.m[k * 4 + 0] = x[static_cast<std::size_t>(k)];
                r.m[k * 4 + 1] = y[static_cast<std::size_t>(k)];
                r.m[k * 4 + 2] = z[static_cast<std::size_t>(k)];
                r.m[k * 4 + 3] = elbow[static_cast<std::size_t>(k)] + off * t[static_cast<std::size_t>(k)];
            }
            const std::size_t link = static_cast<std::size_t>(4 + 2 * i + side);
            if (link < poses.size()) poses[link] = r;
        }
    }
    if (poses.size() > 10) poses[10] = Transform::translation(p[0], p[1], p[2]);
    if (poses.size() > 11) {
        const double turn = d.fourth && axes.size() > 3 ? axes[3] : 0.0;
        poses[11] = Transform::translation(p[0], p[1], p[2] - d.flangeDrop) * Transform::rotation(1, 0, 0, 3.14159265358979323846) *
                    Transform::rotation(0, 0, 1, turn * kDeg);
    }
    return poses;
}

}  // namespace

std::vector<Transform> linkPoses(const RobotModel& robot, const std::vector<double>& axes) {
    if (robot.delta) return deltaPoses(robot, axes);
    std::vector<Transform> poses(robot.links.size());
    std::vector<bool> done(robot.links.size(), false);
    if (!poses.empty()) done[0] = true;
    const auto values = jointValues(robot, axes);
    // Parents come before children in the description; a few passes settle any other order.
    for (int pass = 0; pass < 4; ++pass) {
        for (std::size_t i = 0; i < robot.joints.size(); ++i) {
            const RobotJoint& j = robot.joints[i];
            if (j.parent < 0 || j.child < 0 || j.parent >= static_cast<int>(poses.size()) || j.child >= static_cast<int>(poses.size())) continue;
            if (!done[j.parent] || done[j.child]) continue;
            Transform motion = j.revolute ? Transform::rotation(j.axis[0], j.axis[1], j.axis[2], values[i] * kDeg)
                                          : Transform::translation(j.axis[0] * values[i], j.axis[1] * values[i], j.axis[2] * values[i]);
            poses[j.child] = poses[j.parent] * rpyTransform(j.xyz, j.rpy) * motion;
            done[j.child] = true;
        }
    }
    return poses;
}

Transform flangePose(const RobotModel& robot, const std::vector<double>& axes) {
    const auto poses = linkPoses(robot, axes);
    if (robot.flangeLink < 0 || robot.flangeLink >= static_cast<int>(poses.size())) return poses.empty() ? Transform{} : poses.back();
    return poses[robot.flangeLink] * robot.flange;
}

Transform fromRpy(double x, double y, double z, double roll, double pitch, double yaw) { return rpyTransform({x, y, z}, {roll, pitch, yaw}); }

std::array<double, 3> toRpy(const Transform& t) {
    const auto& m = t.m;
    const double pitch = std::asin(std::clamp(-m[8], -1.0, 1.0));
    double roll, yaw;
    if (std::fabs(std::cos(pitch)) > 1e-9) {
        roll = std::atan2(m[9], m[10]);
        yaw = std::atan2(m[4], m[0]);
    } else {
        roll = std::atan2(-m[6], m[5]);
        yaw = 0.0;
    }
    return {roll / kDeg, pitch / kDeg, yaw / kDeg};
}

namespace {

// The error from the tool's pose to the target: position (mm), rotation (radians x 'length' mm).
std::array<double, 6> poseError(const RobotModel& robot, const std::vector<double>& axes, const Transform& target, const Transform& tool,
                                bool positionOnly, double length) {
    const Transform now = flangePose(robot, axes) * tool;
    std::array<double, 6> e{target.m[3] - now.m[3], target.m[7] - now.m[7], target.m[11] - now.m[11], 0, 0, 0};
    if (!positionOnly) {
        const auto r = rotationError(target, now);
        for (int k = 0; k < 3; ++k) e[3 + k] = r[k] * length;
    }
    return e;
}

std::vector<double> jacobian(const RobotModel& robot, const std::vector<double>& axes, const Transform& tool, bool positionOnly, double length) {
    const int n = static_cast<int>(axes.size());
    std::vector<double> J(6 * n, 0.0);
    const Transform now = flangePose(robot, axes) * tool;
    for (int k = 0; k < n; ++k) {
        std::vector<double> a = axes;
        const double h = 1e-4;
        a[k] += h;
        // How the pose moves for a small step of this axis.
        const auto e = poseError(robot, a, now, tool, positionOnly, length);
        for (int r = 0; r < 6; ++r) J[r * n + k] = -e[r] / h;
    }
    return J;
}

}  // namespace

double manipulability(const RobotModel& robot, const std::vector<double>& axes, const Transform& tool) {
    const int n = static_cast<int>(axes.size());
    const auto J = jacobian(robot, axes, tool, false, robot.reach > 0 ? robot.reach : 1000.0);
    // The smallest eigenvalue of J^T J by inverse iteration, relative to the largest.
    std::vector<double> A(n * n, 0.0);
    for (int i = 0; i < n; ++i) {
        for (int j = 0; j < n; ++j) {
            for (int r = 0; r < 6; ++r) A[i * n + j] += J[r * n + i] * J[r * n + j];
        }
    }
    std::vector<double> v(n, 1.0), w;
    double big = 0.0;
    for (int i = 0; i < n; ++i) big = std::max(big, A[i * n + i]);
    if (big <= 0.0) return 0.0;
    double lambda = 0.0;
    for (int it = 0; it < 30; ++it) {
        if (!solve(A, v, n, w)) return 0.0;
        double l = 0.0;
        for (const double x : w) l += x * x;
        l = std::sqrt(l);
        if (l <= 0.0) return 0.0;
        for (int i = 0; i < n; ++i) v[i] = w[i] / l;
        lambda = 1.0 / l;
    }
    return std::sqrt(std::max(0.0, lambda / big));
}

IkResult inverse(const RobotModel& robot, const Transform& target, const std::vector<double>& seedIn, const Transform& tool, bool positionOnly) {
    if (robot.delta) {
        // A delta: the flange's point gives the motors; the fourth axis the turn about the vertical.
        const DeltaGeometry& d = *robot.delta;
        IkResult out;
        const Transform flange = target * tool.inverse();
        const std::array<double, 3> p{flange.m[3], flange.m[7], flange.m[11] + d.flangeDrop};
        const auto motors = deltaMotors(d, p);
        const auto main = robot.axes();
        out.axes = seedIn;
        out.axes.resize(main.size(), 0.0);
        if (!motors) {
            out.positionError = 1e9;
            return out;
        }
        for (int k = 0; k < 3; ++k) out.axes[static_cast<std::size_t>(k)] = (*motors)[static_cast<std::size_t>(k)];
        if (d.fourth && out.axes.size() > 3) {
            // The flange's X from the turn: the flange is the platform turned over, then turned about its Z.
            const Transform base = Transform::rotation(1, 0, 0, 3.14159265358979323846);
            Transform turnOnly = flange;
            turnOnly.m[3] = turnOnly.m[7] = turnOnly.m[11] = 0.0;
            const Transform local = base.inverse() * turnOnly;
            double turn = std::atan2(local.m[4], local.m[0]) / kDeg;
            // The nearest to the seed, a whole turn either way.
            const double seed = seedIn.size() > 3 ? seedIn[3] : 0.0;
            while (turn - seed > 180.0) turn -= 360.0;
            while (turn - seed < -180.0) turn += 360.0;
            const RobotJoint& j = robot.joints[static_cast<std::size_t>(main[3])];
            if (turn > j.high) turn -= 360.0;
            if (turn < j.low) turn += 360.0;
            out.axes[3] = turn;
        }
        for (std::size_t k = 0; k < out.axes.size() && k < main.size(); ++k) {
            const RobotJoint& j = robot.joints[static_cast<std::size_t>(main[k])];
            if (out.axes[k] < j.low - 1e-6 || out.axes[k] > j.high + 1e-6) out.atLimit = true;
        }
        const Transform now = flangePose(robot, out.axes) * tool;
        out.positionError = std::sqrt((now.m[3] - target.m[3]) * (now.m[3] - target.m[3]) + (now.m[7] - target.m[7]) * (now.m[7] - target.m[7]) +
                                      (now.m[11] - target.m[11]) * (now.m[11] - target.m[11]));
        const auto r = rotationError(target, now);
        out.angleError = std::sqrt(r[0] * r[0] + r[1] * r[1] + r[2] * r[2]) / kDeg;
        // It cannot tilt: only its point (and, with a fourth axis, its turn about the vertical) is asked of it.
        out.reached = !out.atLimit && out.positionError < 0.01;
        (void)positionOnly;
        return out;
    }
    const auto main = robot.axes();
    const int n = static_cast<int>(main.size());
    std::vector<double> seed = seedIn;
    seed.resize(n, 0.0);
    const double length = robot.reach > 0 ? robot.reach / 2.0 : 500.0;
    IkResult best;
    best.positionError = 1e300;
    // From the seed, and from a few other starting points if it does not get there.
    std::vector<std::vector<double>> starts{seed};
    starts.back().resize(n, 0.0);
    for (const double a : {0.0, 90.0, -90.0, 180.0}) {
        std::vector<double> s = starts.front();
        if (n >= 6) s[3] += a, s[5] -= a;
        if (a != 0.0) starts.push_back(s);
    }
    starts.push_back(std::vector<double>(n, 0.0));
    // The arm bent, the wrist bent: away from the straight-up and straight-wrist singularities of
    // the zero pose (a robot standing at its zero, nothing taught yet), turned towards the target.
    if (n >= 6) {
        std::vector<double> bent(n, 0.0);
        bent[0] = std::atan2(target.m[7], target.m[3]) / kDeg;
        bent[1] = std::clamp(-60.0, robot.joints[main[1]].low, robot.joints[main[1]].high);
        bent[2] = std::clamp(60.0, robot.joints[main[2]].low, robot.joints[main[2]].high);
        bent[4] = std::clamp(60.0, robot.joints[main[4]].low, robot.joints[main[4]].high);
        starts.push_back(bent);
        for (std::size_t k = 1; k <= 4; ++k) {
            std::vector<double> other = bent;
            other[1] = -other[1], other[2] = -other[2];
            if (k & 1) other[4] = -other[4];
            if (k & 2) other[1] = bent[1], other[2] = bent[2], other[4] = -bent[4];
            for (int j = 1; j < 5; ++j) other[static_cast<std::size_t>(j)] = std::clamp(other[static_cast<std::size_t>(j)], robot.joints[main[j]].low, robot.joints[main[j]].high);
            starts.push_back(other);
        }
    }
    for (const auto& start : starts) {
        std::vector<double> q = start;
        for (int k = 0; k < n; ++k) q[k] = std::clamp(q[k], robot.joints[main[k]].low, robot.joints[main[k]].high);
        double lambda = 1.0;
        auto e = poseError(robot, q, target, tool, positionOnly, length);
        double err = 0.0;
        for (const double v : e) err += v * v;
        for (int it = 0; it < 300 && err > 1e-10; ++it) {
            const auto J = jacobian(robot, q, tool, positionOnly, length);
            std::vector<double> A(n * n, 0.0), b(n, 0.0), dq;
            for (int i = 0; i < n; ++i) {
                for (int r = 0; r < 6; ++r) b[i] += J[r * n + i] * e[r];
                for (int j = 0; j < n; ++j) {
                    for (int r = 0; r < 6; ++r) A[i * n + j] += J[r * n + i] * J[r * n + j];
                }
                A[i * n + i] += lambda * lambda;
            }
            if (!solve(A, b, n, dq)) break;
            std::vector<double> next = q;
            for (int k = 0; k < n; ++k) next[k] = std::clamp(q[k] + std::clamp(dq[k], -30.0, 30.0), robot.joints[main[k]].low, robot.joints[main[k]].high);
            const auto e2 = poseError(robot, next, target, tool, positionOnly, length);
            double err2 = 0.0;
            for (const double v : e2) err2 += v * v;
            if (err2 < err) {
                q = next, e = e2, err = err2;
                lambda = std::max(1e-4, lambda * 0.5);
            } else {
                lambda = std::min(1e4, lambda * 4.0);
                if (lambda >= 1e4) break;
            }
        }
        IkResult r;
        r.axes = q;
        r.positionError = std::sqrt(e[0] * e[0] + e[1] * e[1] + e[2] * e[2]);
        r.angleError = positionOnly ? 0.0 : std::sqrt(e[3] * e[3] + e[4] * e[4] + e[5] * e[5]) / length / kDeg;
        r.reached = r.positionError < 0.01 && r.angleError < 0.01;
        for (int k = 0; k < n; ++k) {
            if (std::fabs(q[k] - robot.joints[main[k]].low) < 1e-6 || std::fabs(q[k] - robot.joints[main[k]].high) < 1e-6) r.atLimit = true;
        }
        if (r.reached) {
            // The solution nearest the seed among the ones reached so far.
            if (!best.reached) {
                best = r;
            } else {
                double d1 = 0.0, d2 = 0.0;
                for (int k = 0; k < n; ++k) d1 += std::fabs(r.axes[k] - seed[k]), d2 += std::fabs(best.axes[k] - seed[k]);
                if (d1 < d2) best = r;
            }
            if (&start == &starts.front()) break;
        } else if (!best.reached && r.positionError + r.angleError < best.positionError + best.angleError) {
            best = r;
        }
    }
    return best;
}

ArmConfig armConfig(const RobotModel& robot, const std::vector<double>& axes) {
    ArmConfig c;
    const auto main = robot.axes();
    if (robot.delta || main.size() < 6) return c;
    const auto poses = linkPoses(robot, axes);
    const auto at = [&](int axis) {
        const int link = robot.joints[static_cast<std::size_t>(main[static_cast<std::size_t>(axis)])].child;
        const auto& m = poses[static_cast<std::size_t>(link)].m;
        return std::array<double, 3>{m[3], m[7], m[11]};
    };
    const auto shoulder = at(1), elbow = at(2), wrist = at(4);
    const double a1 = axes[0] * kDeg;
    const std::array<double, 3> ahead{std::cos(a1), std::sin(a1), 0.0};
    c.front = wrist[0] * ahead[0] + wrist[1] * ahead[1] >= 0.0;
    // The elbow over the line from the shoulder to the wrist, seen across the arm's plane.
    const std::array<double, 3> v{wrist[0] - shoulder[0], wrist[1] - shoulder[1], wrist[2] - shoulder[2]};
    const std::array<double, 3> e{elbow[0] - shoulder[0], elbow[1] - shoulder[1], elbow[2] - shoulder[2]};
    const double h = std::hypot(v[0], v[1]);
    // In the arm's plane: out along the horizontal towards the wrist (or 'ahead'), and up.
    const std::array<double, 2> out = h > 1e-9 ? std::array<double, 2>{v[0] / h, v[1] / h} : std::array<double, 2>{ahead[0], ahead[1]};
    const double vx = v[0] * out[0] + v[1] * out[1], vz = v[2];
    const double ex = e[0] * out[0] + e[1] * out[1], ez = e[2];
    c.elbowUp = vx * ez - vz * ex >= 0.0;
    c.flip = axes[4] < 0.0;
    return c;
}

std::string configText(const ArmConfig& c) {
    return std::string(c.front ? "front" : "back") + ", elbow " + (c.elbowUp ? "up" : "down") + ", " + (c.flip ? "flip" : "no flip");
}

ArmConfig configFromText(const std::string& textIn, ArmConfig c) {
    std::string text;
    for (const char ch : textIn) text += static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
    if (text.find("back") != std::string::npos || text.find("rear") != std::string::npos) c.front = false;
    if (text.find("front") != std::string::npos) c.front = true;
    if (text.find("down") != std::string::npos) c.elbowUp = false;
    if (text.find("up") != std::string::npos) c.elbowUp = true;
    if (text.find("no flip") != std::string::npos || text.find("noflip") != std::string::npos) {
        c.flip = false;
    } else if (text.find("flip") != std::string::npos) {
        c.flip = true;
    }
    return c;
}

std::vector<IkResult> inverseAll(const RobotModel& robot, const Transform& target, const std::vector<double>& seedIn, const Transform& tool) {
    std::vector<IkResult> out;
    const auto first = inverse(robot, target, seedIn, tool);
    if (robot.delta) {
        if (first.reached) out.push_back(first);
        return out;
    }
    const auto main = robot.axes();
    const std::size_t n = main.size();
    std::vector<double> seed = seedIn;
    seed.resize(n, 0.0);
    std::vector<std::pair<ArmConfig, IkResult>> found;
    const auto distance = [&](const std::vector<double>& a) {
        double d = 0;
        for (std::size_t k = 0; k < n; ++k) d += std::abs(a[k] - seed[k]);
        return d;
    };
    const auto keep = [&](const IkResult& r) {
        if (!r.reached) return;
        const ArmConfig c = armConfig(robot, r.axes);
        for (auto& [fc, fr] : found) {
            if (fc == c) {
                if (distance(r.axes) < distance(fr.axes)) fr = r;
                return;
            }
        }
        found.push_back({c, r});
    };
    keep(first);
    if (n >= 6) {
        // Seeds round the postures an arm can take.
        const Transform flange = target * tool.inverse();
        const double towards = std::atan2(flange.m[7], flange.m[3]) / kDeg;
        const auto clampTo = [&](std::size_t k, double v) {
            const auto& j = robot.joints[static_cast<std::size_t>(main[k])];
            while (v > j.high && v - 360.0 >= j.low) v -= 360.0;
            while (v < j.low && v + 360.0 <= j.high) v += 360.0;
            return std::clamp(v, j.low, j.high);
        };
        for (const double a1 : {towards, towards + 180.0}) {
            for (const double a2 : {-120.0, -60.0, 0.0}) {
                for (const double a3 : {-150.0, -60.0, 60.0, 120.0}) {
                    for (const double a5 : {-60.0, 60.0}) {
                        std::vector<double> s(n, 0.0);
                        s[0] = clampTo(0, a1), s[1] = clampTo(1, a2), s[2] = clampTo(2, a3), s[4] = clampTo(4, a5);
                        keep(inverse(robot, target, s, tool));
                    }
                }
            }
        }
    }
    std::sort(found.begin(), found.end(), [&](const auto& a, const auto& b) { return distance(a.second.axes) < distance(b.second.axes); });
    for (auto& [c, r] : found) out.push_back(r);
    return out;
}

std::optional<IkResult> inverseIn(const RobotModel& robot, const Transform& target, const std::vector<double>& seed, const ArmConfig& config, const Transform& tool) {
    const auto first = inverse(robot, target, seed, tool);
    if (first.reached && (robot.delta || armConfig(robot, first.axes) == config)) return first;
    for (const auto& r : inverseAll(robot, target, seed, tool)) {
        if (armConfig(robot, r.axes) == config) return r;
    }
    return std::nullopt;
}

}  // namespace ctrl3d::core::robot
