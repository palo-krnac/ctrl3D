#include "ctrl3d/core/Assembly.h"

#include <algorithm>
#include <cctype>
#include <cmath>

namespace ctrl3d::core {

Transform Transform::translation(double x, double y, double z) {
    Transform t;
    t.m[3] = x;
    t.m[7] = y;
    t.m[11] = z;
    return t;
}

Transform Transform::rotation(double ax, double ay, double az, double radians) {
    Transform t;
    const double length = std::sqrt(ax * ax + ay * ay + az * az);
    if (length < 1e-12) {
        return t;
    }
    const double x = ax / length, y = ay / length, z = az / length;
    const double c = std::cos(radians), s = std::sin(radians), k = 1.0 - c;
    t.m = {c + x * x * k,     x * y * k - z * s, x * z * k + y * s, 0.0,
           y * x * k + z * s, c + y * y * k,     y * z * k - x * s, 0.0,
           z * x * k - y * s, z * y * k + x * s, c + z * z * k,     0.0};
    return t;
}

Transform Transform::operator*(const Transform& first) const {
    Transform out;
    for (int row = 0; row < 3; ++row) {
        for (int column = 0; column < 4; ++column) {
            double sum = column == 3 ? m[static_cast<std::size_t>(row * 4 + 3)] : 0.0;
            for (int k = 0; k < 3; ++k) {
                sum += m[static_cast<std::size_t>(row * 4 + k)] *
                       first.m[static_cast<std::size_t>(k * 4 + column)];
            }
            out.m[static_cast<std::size_t>(row * 4 + column)] = sum;
        }
    }
    return out;
}

std::array<double, 3> Transform::apply(const std::array<double, 3>& p) const {
    return {m[0] * p[0] + m[1] * p[1] + m[2] * p[2] + m[3],
            m[4] * p[0] + m[5] * p[1] + m[6] * p[2] + m[7],
            m[8] * p[0] + m[9] * p[1] + m[10] * p[2] + m[11]};
}

Transform Transform::inverse() const {
    // The rotation part is orthonormal: its inverse is its transpose.
    Transform out;
    for (int row = 0; row < 3; ++row) {
        for (int column = 0; column < 3; ++column) {
            out.m[static_cast<std::size_t>(row * 4 + column)] =
                m[static_cast<std::size_t>(column * 4 + row)];
        }
    }
    for (int row = 0; row < 3; ++row) {
        double sum = 0.0;
        for (int k = 0; k < 3; ++k) {
            sum += out.m[static_cast<std::size_t>(row * 4 + k)] * m[static_cast<std::size_t>(k * 4 + 3)];
        }
        out.m[static_cast<std::size_t>(row * 4 + 3)] = -sum;
    }
    return out;
}

const char* toString(MateAnchor::Kind kind) {
    switch (kind) {
        case MateAnchor::Kind::Plane: return "Plane";
        case MateAnchor::Kind::Axis: return "Axis";
        case MateAnchor::Kind::Line: return "Line";
        case MateAnchor::Kind::Point: return "Point";
    }
    return "Plane";
}

bool anchorKindFromString(const std::string& text, MateAnchor::Kind& kind) {
    for (const MateAnchor::Kind each : {MateAnchor::Kind::Plane, MateAnchor::Kind::Axis, MateAnchor::Kind::Line, MateAnchor::Kind::Point}) {
        if (text == toString(each)) {
            kind = each;
            return true;
        }
    }
    return false;
}

const char* toString(Mate::Type type) {
    switch (type) {
        case Mate::Type::Coincident:    return "Coincident";
        case Mate::Type::Distance:      return "Distance";
        case Mate::Type::Concentric:    return "Concentric";
        case Mate::Type::Parallel:      return "Parallel";
        case Mate::Type::Perpendicular: return "Perpendicular";
        case Mate::Type::Angle:         return "Angle";
        case Mate::Type::Tangent:       return "Tangent";
    }
    return "Coincident";
}

bool mateTypeFromString(const std::string& text, Mate::Type& type) {
    for (const Mate::Type each : {Mate::Type::Coincident, Mate::Type::Distance, Mate::Type::Concentric,
                                  Mate::Type::Parallel, Mate::Type::Perpendicular, Mate::Type::Angle,
                                  Mate::Type::Tangent}) {
        if (text == toString(each)) {
            type = each;
            return true;
        }
    }
    return false;
}

const char* toString(Joint::Type type) {
    return type == Joint::Type::Revolute ? "Revolute" : "Prismatic";
}

bool jointTypeFromString(const std::string& text, Joint::Type& type) {
    if (text == "Revolute") {
        type = Joint::Type::Revolute;
        return true;
    }
    if (text == "Prismatic") {
        type = Joint::Type::Prismatic;
        return true;
    }
    return false;
}

Joint makeJoint(Joint::Type type, const Component& base, const Component& moving,
                const std::array<double, 3>& point, const std::array<double, 3>& direction) {
    Joint joint;
    joint.type = type;
    joint.base = base.id;
    joint.moving = moving.id;
    const Transform toBase = base.placement.inverse();
    joint.point = toBase.apply(point);
    const std::array<double, 3> tip = toBase.apply({point[0] + direction[0], point[1] + direction[1], point[2] + direction[2]});
    joint.direction = {tip[0] - joint.point[0], tip[1] - joint.point[1], tip[2] - joint.point[2]};
    joint.rest = toBase * moving.placement;
    if (type == Joint::Type::Prismatic) {
        joint.low = 0.0;
        joint.high = 100.0;
    }
    return joint;
}

void resolveDrivenJoints(std::vector<Joint>& joints) {
    // As many rounds as there are joints settle the longest chain of drivers.
    for (std::size_t round = 0; round < joints.size(); ++round) {
        bool changed = false;
        for (Joint& joint : joints) {
            if (joint.driver == 0 || joint.driver == joint.id) {
                continue;
            }
            for (const Joint& driver : joints) {
                if (driver.id == joint.driver) {
                    const double value = std::clamp(joint.offset + joint.ratio * driver.value,
                                                    std::min(joint.low, joint.high), std::max(joint.low, joint.high));
                    changed = changed || value != joint.value;
                    joint.value = value;
                }
            }
        }
        if (!changed) {
            break;
        }
    }
}

void driveJoint(std::vector<Joint>& joints, JointId id, double value) {
    for (std::size_t guard = 0; guard <= joints.size(); ++guard) {
        Joint* joint = nullptr;
        for (Joint& each : joints) {
            if (each.id == id) {
                joint = &each;
            }
        }
        if (joint == nullptr) {
            return;
        }
        value = std::clamp(value, std::min(joint->low, joint->high), std::max(joint->low, joint->high));
        const bool driven = joint->driver != 0 && joint->driver != joint->id && std::abs(joint->ratio) > 1e-12 &&
                            std::any_of(joints.begin(), joints.end(),
                                        [&](const Joint& each) { return each.id == joint->driver; });
        if (!driven) {
            joint->value = value;
            break;
        }
        value = (value - joint->offset) / joint->ratio;
        id = joint->driver;
    }
    resolveDrivenJoints(joints);
}

void applyJoints(std::vector<Component>& components, const std::vector<Joint>& given) {
    std::vector<Joint> joints = given;
    resolveDrivenJoints(joints);
    const auto find = [&](ComponentId id) -> Component* {
        for (Component& component : components) {
            if (component.id == id) {
                return &component;
            }
        }
        return nullptr;
    };
    // A joint is ready when no joint still to come moves its base.
    std::vector<bool> done(joints.size(), false);
    for (std::size_t round = 0; round < joints.size(); ++round) {
        bool any = false;
        for (std::size_t i = 0; i < joints.size(); ++i) {
            if (done[i]) {
                continue;
            }
            const Joint& joint = joints[i];
            bool waits = false;
            for (std::size_t k = 0; k < joints.size(); ++k) {
                waits = waits || (!done[k] && k != i && joints[k].moving == joint.base);
            }
            if (waits) {
                continue;
            }
            done[i] = true;
            any = true;
            Component* base = find(joint.base);
            Component* moving = find(joint.moving);
            if (base == nullptr || moving == nullptr || base == moving) {
                continue;
            }
            const auto& p = joint.point;
            const auto& d = joint.direction;
            const double length = std::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
            Transform motion;
            if (length > 1e-12 && joint.type == Joint::Type::Revolute) {
                motion = Transform::translation(p[0], p[1], p[2]) *
                         Transform::rotation(d[0], d[1], d[2], joint.value * 3.14159265358979323846 / 180.0) *
                         Transform::translation(-p[0], -p[1], -p[2]);
            } else if (length > 1e-12) {
                motion = Transform::translation(d[0] / length * joint.value, d[1] / length * joint.value,
                                                d[2] / length * joint.value);
            }
            moving->placement = base->placement * motion * joint.rest;
        }
        if (!any) {
            break;  // what is left turns in a circle
        }
    }
}

namespace {

// The joints that carry a component, its own first, then up the bases.
std::vector<std::size_t> chainOf(const std::vector<Joint>& joints, ComponentId tip) {
    std::vector<std::size_t> chain;
    ComponentId at = tip;
    while (chain.size() < joints.size()) {
        std::size_t found = joints.size();
        for (std::size_t i = 0; i < joints.size(); ++i) {
            if (joints[i].moving == at) {
                found = i;
            }
        }
        if (found == joints.size()) {
            break;
        }
        chain.push_back(found);
        at = joints[found].base;
    }
    return chain;
}

}  // namespace

std::size_t jointChainLength(const std::vector<Joint>& joints, ComponentId tip) {
    return chainOf(joints, tip).size();
}

double reachPoint(std::vector<Joint>& joints, const std::vector<Component>& components, ComponentId tip,
                  const std::array<double, 3>& local, const std::array<double, 3>& target, double tolerance,
                  int rounds) {
    using Vec = std::array<double, 3>;
    const auto sub = [](const Vec& a, const Vec& b) { return Vec{a[0] - b[0], a[1] - b[1], a[2] - b[2]}; };
    const auto dot = [](const Vec& a, const Vec& b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; };
    const auto cross = [](const Vec& a, const Vec& b) {
        return Vec{a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
    };
    const double pi = 3.14159265358979323846;
    const std::vector<std::size_t> chain = chainOf(joints, tip);
    std::vector<Component> placed = components;
    const auto find = [&](ComponentId id) -> const Component* {
        for (const Component& component : placed) {
            if (component.id == id) {
                return &component;
            }
        }
        return nullptr;
    };
    const auto effector = [&]() -> Vec {
        placed = components;
        applyJoints(placed, joints);
        const Component* component = find(tip);
        return component != nullptr ? component->placement.apply(local) : target;
    };
    const auto clamp = [](const Joint& joint, double value) {
        return std::clamp(value, std::min(joint.low, joint.high), std::max(joint.low, joint.high));
    };
    const auto distance = [&](const Vec& at) {
        const Vec gap = sub(target, at);
        return std::sqrt(dot(gap, gap));
    };

    Vec at = effector();
    double left = distance(at);
    int nudges = 0;
    for (int round = 0; round < rounds && left > tolerance && !chain.empty(); ++round) {
        const double before = left;
        for (const std::size_t index : chain) {
            Joint& joint = joints[index];
            const Component* base = find(joint.base);
            if (base == nullptr || joint.driver != 0) {
                continue;  // a driven joint is not free to help
            }
            const Vec point = base->placement.apply(joint.point);
            Vec axis = sub(base->placement.apply({joint.point[0] + joint.direction[0], joint.point[1] + joint.direction[1],
                                                  joint.point[2] + joint.direction[2]}),
                           point);
            const double length = std::sqrt(dot(axis, axis));
            if (length < 1e-12) {
                continue;
            }
            axis = {axis[0] / length, axis[1] / length, axis[2] / length};
            if (joint.type == Joint::Type::Prismatic) {
                joint.value = clamp(joint, joint.value + dot(axis, sub(target, at)));
            } else {
                // Turn so that the point looks from the axis the way the target does.
                Vec arm = sub(at, point);
                Vec aim = sub(target, point);
                const double armAlong = dot(arm, axis), aimAlong = dot(aim, axis);
                arm = {arm[0] - axis[0] * armAlong, arm[1] - axis[1] * armAlong, arm[2] - axis[2] * armAlong};
                aim = {aim[0] - axis[0] * aimAlong, aim[1] - axis[1] * aimAlong, aim[2] - axis[2] * aimAlong};
                if (dot(arm, arm) < 1e-18 || dot(aim, aim) < 1e-18) {
                    continue;
                }
                const double turn = std::atan2(dot(axis, cross(arm, aim)), dot(arm, aim)) * 180.0 / pi;
                joint.value = clamp(joint, joint.value + turn);
            }
            at = effector();
        }
        left = distance(at);
        if (before - left < 1e-9 && left > tolerance && nudges < 4) {
            // Stuck with the arm in one line with the target: bend it a little and go on.
            ++nudges;
            double sign = 1.0;
            for (const std::size_t index : chain) {
                if (joints[index].type == Joint::Type::Revolute && joints[index].driver == 0) {
                    joints[index].value = clamp(joints[index], joints[index].value + sign * 3.0 * nudges);
                    sign = -sign;
                }
            }
            at = effector();
            left = distance(at);
        }
    }
    resolveDrivenJoints(joints);
    return left;
}

double motionSeconds(const std::vector<Pose>& poses) {
    double total = 0.0;
    for (std::size_t i = 1; i < poses.size(); ++i) {
        total += std::max(poses[i].seconds, 0.0);
    }
    return total;
}

std::vector<Joint> jointsInPose(const std::vector<Joint>& joints, const Pose& pose) {
    std::vector<Joint> result = joints;
    for (Joint& joint : result) {
        for (const auto& [id, value] : pose.values) {
            if (id == joint.id) {
                joint.value = std::clamp(value, std::min(joint.low, joint.high), std::max(joint.low, joint.high));
            }
        }
    }
    return result;
}

std::vector<Joint> jointsAt(const std::vector<Joint>& joints, const std::vector<Pose>& poses, double time) {
    if (poses.empty()) {
        return joints;
    }
    std::size_t next = 1;
    double start = 0.0;
    while (next < poses.size() && time > start + std::max(poses[next].seconds, 0.0)) {
        start += std::max(poses[next].seconds, 0.0);
        ++next;
    }
    if (next >= poses.size() || time <= 0.0) {
        return jointsInPose(joints, time <= 0.0 ? poses.front() : poses.back());
    }
    const double span = std::max(poses[next].seconds, 0.0);
    // Gently away from a pose and gently into the next, not at one speed.
    const double even = span > 0.0 ? std::clamp((time - start) / span, 0.0, 1.0) : 1.0;
    const double part = even * even * (3.0 - 2.0 * even);
    const std::vector<Joint> from = jointsInPose(joints, poses[next - 1]);
    std::vector<Joint> result = jointsInPose(joints, poses[next]);
    for (std::size_t i = 0; i < result.size(); ++i) {
        result[i].value = from[i].value + (result[i].value - from[i].value) * part;
    }
    return result;
}

ComponentKind componentKind(const std::string& path) {
    const std::size_t dot = path.find_last_of('.');
    if (dot == std::string::npos) {
        return ComponentKind::Unknown;
    }
    std::string extension = path.substr(dot + 1);
    std::transform(extension.begin(), extension.end(), extension.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    if (extension == "ctrl3d") {
        return ComponentKind::Part;
    }
    if (extension == "ctrl3dasm") {
        return ComponentKind::Assembly;
    }
    if (extension == "step" || extension == "stp" || extension == "brep" || extension == "brp") {
        return ComponentKind::Solid;
    }
    if (extension == "stl") {
        return ComponentKind::Mesh;
    }
    return ComponentKind::Unknown;
}

}  // namespace ctrl3d::core
