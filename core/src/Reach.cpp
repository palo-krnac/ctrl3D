// Inverse kinematics of an assembly's joints with the tool's direction (reachFrame): damped least
// squares over the joints that carry it, within their limits.
#include <algorithm>
#include <cmath>
#include <limits>
#include <locale>
#include <sstream>

#include "ctrl3d/core/Assembly.h"

namespace ctrl3d::core {

namespace {

using Vec = std::array<double, 3>;
constexpr double kPi = 3.14159265358979323846;

Vec sub(const Vec& a, const Vec& b) { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }
double dot(const Vec& a, const Vec& b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
Vec cross(const Vec& a, const Vec& b) { return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]}; }
double length(const Vec& a) { return std::sqrt(dot(a, a)); }
Vec column(const Transform& t, int c) { return {t.m[c], t.m[4 + c], t.m[8 + c]}; }
Vec place(const Transform& t) { return {t.m[3], t.m[7], t.m[11]}; }

// The joints that carry a component, from the foot out to its own; and where the foot stands.
struct Chain {
    std::vector<std::size_t> joints;
    Transform foot;
    bool whole = false;  // the tip and the foot are there
};

Chain chainTo(const std::vector<Joint>& joints, const std::vector<Component>& components, ComponentId tip) {
    Chain chain;
    ComponentId at = tip;
    while (chain.joints.size() < joints.size()) {
        std::size_t found = joints.size();
        for (std::size_t i = 0; i < joints.size(); ++i) {
            if (joints[i].moving == at) found = i;
        }
        if (found == joints.size()) break;
        chain.joints.push_back(found);
        at = joints[found].base;
    }
    std::reverse(chain.joints.begin(), chain.joints.end());
    for (const Component& component : components) {
        if (component.id == at) {
            chain.foot = component.placement;
            chain.whole = true;
        }
    }
    return chain;
}

Transform moved(const Joint& joint, double value) {
    const Vec& p = joint.point;
    const Vec& d = joint.direction;
    const double size = length(d);
    if (size < 1e-12) return {};
    if (joint.type == Joint::Type::Revolute) {
        return Transform::translation(p[0], p[1], p[2]) * Transform::rotation(d[0], d[1], d[2], value * kPi / 180.0) *
               Transform::translation(-p[0], -p[1], -p[2]);
    }
    return Transform::translation(d[0] / size * value, d[1] / size * value, d[2] / size * value);
}

// The turn from one frame's directions to another's, as a vector (radians) in the assembly.
Vec turnBetween(const Transform& from, const Transform& to) {
    double r[3][3];
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            r[i][j] = 0.0;
            for (int k = 0; k < 3; ++k) r[i][j] += to.m[i * 4 + k] * from.m[j * 4 + k];
        }
    }
    const Vec twist{r[2][1] - r[1][2], r[0][2] - r[2][0], r[1][0] - r[0][1]};
    const double sine = length(twist) / 2.0, cosine = (r[0][0] + r[1][1] + r[2][2] - 1.0) / 2.0;
    const double angle = std::atan2(sine, cosine);
    if (sine > 1e-9) return {twist[0] / (2.0 * sine) * angle, twist[1] / (2.0 * sine) * angle, twist[2] / (2.0 * sine) * angle};
    if (cosine > 0.0) return {twist[0] / 2.0, twist[1] / 2.0, twist[2] / 2.0};
    // Half a turn: about the direction the turn leaves alone.
    int k = 0;
    for (int i = 1; i < 3; ++i) {
        if (r[i][i] > r[k][k]) k = i;
    }
    Vec axis{};
    for (int i = 0; i < 3; ++i) axis[i] = r[i][k] + (i == k ? 1.0 : 0.0);
    const double size = length(axis);
    return {axis[0] / size * kPi, axis[1] / size * kPi, axis[2] / size * kPi};
}

// The turn that brings one direction to another the short way.
Vec turnOfAxis(const Vec& from, const Vec& to) {
    Vec axis = cross(from, to);
    const double sine = length(axis), cosine = dot(from, to);
    if (sine < 1e-9) {
        if (cosine > 0.0) return axis;
        axis = cross(from, std::abs(from[0]) < 0.9 ? Vec{1, 0, 0} : Vec{0, 1, 0});
        const double size = length(axis);
        return {axis[0] / size * kPi, axis[1] / size * kPi, axis[2] / size * kPi};
    }
    const double angle = std::atan2(sine, cosine);
    return {axis[0] / sine * angle, axis[1] / sine * angle, axis[2] / sine * angle};
}

// Solves the symmetric positive system a x = b (n small), by elimination.
bool solve(std::vector<double> a, std::vector<double> b, std::size_t n, std::vector<double>& x) {
    for (std::size_t c = 0; c < n; ++c) {
        std::size_t pivot = c;
        for (std::size_t r = c + 1; r < n; ++r) {
            if (std::abs(a[r * n + c]) > std::abs(a[pivot * n + c])) pivot = r;
        }
        if (std::abs(a[pivot * n + c]) < 1e-300) return false;
        if (pivot != c) {
            for (std::size_t k = 0; k < n; ++k) std::swap(a[c * n + k], a[pivot * n + k]);
            std::swap(b[c], b[pivot]);
        }
        for (std::size_t r = c + 1; r < n; ++r) {
            const double f = a[r * n + c] / a[c * n + c];
            for (std::size_t k = c; k < n; ++k) a[r * n + k] -= f * a[c * n + k];
            b[r] -= f * b[c];
        }
    }
    x.assign(n, 0.0);
    for (std::size_t c = n; c-- > 0;) {
        double sum = b[c];
        for (std::size_t k = c + 1; k < n; ++k) sum -= a[c * n + k] * x[k];
        x[c] = sum / a[c * n + c];
    }
    return true;
}

// A joint that can be moved for the target, with how each joint of the chain goes with it.
struct Free {
    std::size_t joint = 0;
    double low = 0.0, high = 0.0;
    double unit = 1.0;  // one step of the search in the joint's own unit: a radian, or the arm's size
};

class Solver {
public:
    Solver(const std::vector<Joint>& joints, const std::vector<Component>& components, ComponentId tip, const Transform& tool,
           const Transform& target, const ReachOptions& options)
        : m_joints(joints), m_chain(chainTo(joints, components, tip)), m_tool(tool), m_target(target), m_options(options) {
        const auto index = [&](JointId id) {
            for (std::size_t i = 0; i < joints.size(); ++i) {
                if (joints[i].id == id) return i;
            }
            return joints.size();
        };
        for (const std::size_t each : m_chain.joints) {
            // Up to the joint that is free, value = offset + ratio x its value.
            std::size_t root = each;
            double ratio = 1.0, offset = 0.0;
            for (std::size_t guard = 0; guard < joints.size() && joints[root].driver != 0; ++guard) {
                const std::size_t up = index(joints[root].driver);
                if (up == joints.size()) break;
                offset += ratio * joints[root].offset;
                ratio *= joints[root].ratio;
                root = up;
            }
            std::size_t var = 0;
            while (var < m_free.size() && m_free[var].joint != root) ++var;
            if (var == m_free.size()) {
                const Joint& j = joints[root];
                m_free.push_back({root, std::min(j.low, j.high), std::max(j.low, j.high), 180.0 / kPi});
            }
            const double low = std::min(joints[each].low, joints[each].high), high = std::max(joints[each].low, joints[each].high);
            if (root != each && std::abs(ratio) > 1e-12) {
                const double a = (low - offset) / ratio, b = (high - offset) / ratio;
                m_free[var].low = std::max(m_free[var].low, std::min(a, b));
                m_free[var].high = std::max(m_free[var].low, std::min(m_free[var].high, std::max(a, b)));
            }
            m_links.push_back({each, var, ratio, offset});
        }
        // The arm's size weighs a turn against a distance.
        std::vector<double> q = start();
        forward(q);
        double size = 0.0;
        for (std::size_t i = 0; i < m_links.size(); ++i) size = std::max(size, length(sub(m_at, m_points[i])));
        m_size = std::max(size / 2.0, 1.0);
        for (Free& f : m_free) {
            if (joints[f.joint].type == Joint::Type::Prismatic) f.unit = m_size;
        }
    }

    bool usable() const { return m_chain.whole && !m_free.empty(); }

    std::vector<double> start() const {
        std::vector<double> q;
        for (const Free& f : m_free) q.push_back(std::clamp(m_joints[f.joint].value, f.low, f.high));
        return q;
    }
    // Other stands to try from: spread over the joints' ranges, always the same ones.
    std::vector<double> other(int n) const {
        static constexpr double steps[] = {0.7548776662, 0.5698402910, 0.4301597090, 0.3247179572, 0.2451223338, 0.1850372478, 0.1396805};
        std::vector<double> q;
        for (std::size_t i = 0; i < m_free.size(); ++i) {
            const Free& f = m_free[i];
            const bool turns = m_joints[f.joint].type == Joint::Type::Revolute;
            const double now = m_joints[f.joint].value;
            const double low = turns ? std::max(f.low, now - 180.0) : f.low, high = turns ? std::min(f.high, now + 180.0) : f.high;
            double part = 0.5 + steps[i % std::size(steps)] * n;
            part -= std::floor(part);
            q.push_back(low + (high - low) * part);
        }
        return q;
    }

    // Goes from 'q' towards the target; returns what is left.
    ReachResult descend(std::vector<double>& q) {
        const std::size_t n = m_free.size();
        double damping = 1e-3;
        forward(q);
        std::array<double, 6> gap = residual();
        double cost = norm(gap);
        std::vector<double> dq, trial;
        for (int round = 0; round < m_options.rounds; ++round) {
            if (result().reached && cost < 1e-14) break;
            const std::vector<double> rows = jacobian();
            std::vector<char> stuck(n, 0);
            bool solved = false;
            for (std::size_t pass = 0; pass <= n; ++pass) {
                std::vector<double> a(n * n, 0.0), b(n, 0.0);
                for (std::size_t i = 0; i < n; ++i) {
                    if (stuck[i]) {
                        a[i * n + i] = 1.0;
                        continue;
                    }
                    for (std::size_t j = 0; j < n; ++j) {
                        if (stuck[j]) continue;
                        for (int k = 0; k < 6; ++k) a[i * n + j] += rows[k * n + i] * rows[k * n + j];
                    }
                    a[i * n + i] += damping * m_size * m_size;
                    for (int k = 0; k < 6; ++k) b[i] += rows[k * n + i] * gap[static_cast<std::size_t>(k)];
                }
                solved = solve(std::move(a), std::move(b), n, dq);
                // A joint at its end that would go further is left out, and the others solved again.
                bool more = false;
                for (std::size_t i = 0; solved && i < n; ++i) {
                    const double room = std::abs(m_free[i].high - m_free[i].low) * 1e-9 + 1e-12;
                    if (!stuck[i] && ((dq[i] > 0.0 && q[i] >= m_free[i].high - room) || (dq[i] < 0.0 && q[i] <= m_free[i].low + room))) {
                        stuck[i] = 1;
                        more = true;
                    }
                }
                if (!solved || !more) break;
            }
            if (!solved) break;
            double most = 0.0;
            for (const double d : dq) most = std::max(most, std::abs(d));
            if (most < 1e-13) break;
            const double shorten = most > 0.6 ? 0.6 / most : 1.0;
            trial = q;
            for (std::size_t i = 0; i < n; ++i) trial[i] = std::clamp(q[i] + dq[i] * shorten * m_free[i].unit, m_free[i].low, m_free[i].high);
            forward(trial);
            const std::array<double, 6> next = residual();
            const double nextCost = norm(next);
            if (nextCost < cost) {
                const bool slow = cost - nextCost < cost * 1e-7;
                q = trial;
                gap = next;
                cost = nextCost;
                damping = std::max(damping * 0.2, 1e-12);
                if (slow && !result().reached) break;  // as near as it gets from here
            } else {
                forward(q);
                damping *= 6.0;
                if (damping > 1e6) break;
            }
        }
        forward(q);
        return result();
    }

    double weigh(const ReachResult& r) const { return r.distance + r.angle * kPi / 180.0 * m_size; }
    double away(const std::vector<double>& q) const {
        double sum = 0.0;
        for (std::size_t i = 0; i < q.size(); ++i) {
            const double d = (q[i] - m_joints[m_free[i].joint].value) / m_free[i].unit;
            sum += d * d;
        }
        return sum;
    }
    void put(std::vector<Joint>& joints, const std::vector<double>& q) const {
        for (std::size_t i = 0; i < q.size(); ++i) joints[m_free[i].joint].value = q[i];
        resolveDrivenJoints(joints);
    }

private:
    struct Link {
        std::size_t joint, var;
        double ratio, offset;
    };

    void forward(const std::vector<double>& q) {
        Transform at = m_chain.foot;
        m_points.resize(m_links.size());
        m_axes.resize(m_links.size());
        for (std::size_t i = 0; i < m_links.size(); ++i) {
            const Joint& joint = m_joints[m_links[i].joint];
            const Vec& p = joint.point;
            const Vec& d = joint.direction;
            m_points[i] = at.apply(p);
            Vec axis = sub(at.apply({p[0] + d[0], p[1] + d[1], p[2] + d[2]}), m_points[i]);
            const double size = std::max(length(axis), 1e-12);
            m_axes[i] = {axis[0] / size, axis[1] / size, axis[2] / size};
            at = at * moved(joint, m_links[i].offset + m_links[i].ratio * q[m_links[i].var]) * joint.rest;
        }
        m_frame = at * m_tool;
        m_at = place(m_frame);
    }
    std::array<double, 6> residual() const {
        const Vec d = sub(place(m_target), m_at);
        Vec turn{};
        if (m_options.hold == ReachHold::Frame) turn = turnBetween(m_frame, m_target);
        if (m_options.hold == ReachHold::Axis) turn = turnOfAxis(column(m_frame, 2), column(m_target, 2));
        return {d[0], d[1], d[2], turn[0] * m_size, turn[1] * m_size, turn[2] * m_size};
    }
    static double norm(const std::array<double, 6>& r) {
        double sum = 0.0;
        for (const double v : r) sum += v * v;
        return sum;
    }
    std::vector<double> jacobian() const {
        const std::size_t n = m_free.size();
        std::vector<double> rows(6 * n, 0.0);
        const Vec z = column(m_frame, 2);
        for (std::size_t i = 0; i < m_links.size(); ++i) {
            const Joint& joint = m_joints[m_links[i].joint];
            const std::size_t v = m_links[i].var;
            Vec line{}, turn{};
            // How far one step of the free joint takes this one (radians, or mm).
            double step = m_links[i].ratio * m_free[v].unit;
            if (joint.type == Joint::Type::Revolute) {
                step *= kPi / 180.0;
                line = cross(m_axes[i], sub(m_at, m_points[i]));
                if (m_options.hold != ReachHold::Place) turn = m_axes[i];
                if (m_options.hold == ReachHold::Axis) {
                    const double along = dot(turn, z);  // turning about the tool's own axis is free
                    turn = {turn[0] - z[0] * along, turn[1] - z[1] * along, turn[2] - z[2] * along};
                }
            } else {
                line = m_axes[i];
            }
            for (std::size_t k = 0; k < 3; ++k) {
                rows[k * n + v] += line[k] * step;
                rows[(k + 3) * n + v] += turn[k] * step * m_size;
            }
        }
        return rows;
    }
    ReachResult result() const {
        ReachResult out;
        const std::array<double, 6> r = residual();
        out.distance = std::sqrt(r[0] * r[0] + r[1] * r[1] + r[2] * r[2]);
        out.angle = std::sqrt(r[3] * r[3] + r[4] * r[4] + r[5] * r[5]) / m_size * 180.0 / kPi;
        out.reached = out.distance <= m_options.tolerance && out.angle <= m_options.angleTolerance;
        return out;
    }

    const std::vector<Joint>& m_joints;
    Chain m_chain;
    Transform m_tool, m_target;
    ReachOptions m_options;
    std::vector<Free> m_free;
    std::vector<Link> m_links;
    double m_size = 1.0;
    // Where things stand for the values last looked at.
    std::vector<Vec> m_points, m_axes;
    Transform m_frame;
    Vec m_at{};
};

}  // namespace

ReachResult reachFrame(std::vector<Joint>& joints, const std::vector<Component>& components, ComponentId tip, const Transform& tool,
                       const Transform& target, const ReachOptions& options) {
    const std::vector<Joint> from = joints;
    Solver solver(from, components, tip, tool, target, options);
    if (!solver.usable()) {
        ReachResult none;
        none.distance = length(sub(place(target), place(carriedFrame(joints, components, tip, tool))));
        none.reached = false;
        return none;
    }
    std::vector<double> best = solver.start();
    ReachResult left = solver.descend(best);
    if (!left.reached && options.elsewhere) {
        for (int n = 1; n <= 24; ++n) {
            std::vector<double> q = solver.other(n);
            const ReachResult now = solver.descend(q);
            const bool better = now.reached ? (!left.reached || solver.away(q) < solver.away(best))
                                            : (!left.reached && solver.weigh(now) < solver.weigh(left) - 1e-6);
            if (better) {
                left = now;
                best = std::move(q);
            }
        }
    }
    solver.put(joints, best);
    return left;
}

Transform carriedFrame(const std::vector<Joint>& joints, const std::vector<Component>& components, ComponentId tip, const Transform& tool) {
    const Chain chain = chainTo(joints, components, tip);
    Transform at = chain.foot;
    for (const std::size_t each : chain.joints) at = at * moved(joints[each], joints[each].value) * joints[each].rest;
    return at * tool;
}

std::string toolPointText(const ToolPoint& tool) {
    std::ostringstream out;
    out.imbue(std::locale::classic());
    out.precision(12);
    out << tool.tip;
    for (const double v : tool.frame.m) out << ' ' << v;
    return out.str();
}

ToolPoint toolPointOf(const std::map<std::string, std::string>& properties, const std::vector<Component>& components,
                      const std::vector<Joint>& joints) {
    const auto there = [&](ComponentId id) {
        return std::any_of(components.begin(), components.end(), [&](const Component& c) { return c.id == id; }) && jointChainLength(joints, id) > 0;
    };
    if (const auto kept = properties.find(kToolPointProperty); kept != properties.end()) {
        std::istringstream in(kept->second);
        in.imbue(std::locale::classic());
        ToolPoint tool;
        in >> tool.tip;
        for (double& v : tool.frame.m) in >> v;
        if (in && there(tool.tip)) return tool;
    }
    ToolPoint tool;
    std::size_t longest = 0;
    for (const Joint& joint : joints) {
        const std::size_t length = jointChainLength(joints, joint.moving);
        if (length > longest) {
            longest = length;
            tool.tip = joint.moving;
        }
    }
    return tool;
}

}  // namespace ctrl3d::core
