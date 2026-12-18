// Industrial robots: forward and inverse kinematics of a chain of links.

#include "ctrl3d/core/Robot.h"

#include <algorithm>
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

std::vector<Transform> linkPoses(const RobotModel& robot, const std::vector<double>& axes) {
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

}  // namespace ctrl3d::core::robot
