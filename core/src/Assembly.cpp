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
    return ComponentKind::Unknown;
}

}  // namespace ctrl3d::core
