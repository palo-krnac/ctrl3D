#pragma once

#include <array>
#include <cstdint>
#include <string>

namespace ctrl3d::core {

using ComponentId = std::uint64_t;

// A rigid placement: a rotation followed by a translation, in millimetres.
// Stored as the three rows of [R | t].
struct Transform {
    std::array<double, 12> m = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0};

    static Transform translation(double x, double y, double z);
    // Rotation about an axis through the origin; the axis need not be unit length.
    static Transform rotation(double ax, double ay, double az, double radians);

    // The placement that applies 'first' and then this one.
    Transform operator*(const Transform& first) const;
    std::array<double, 3> apply(const std::array<double, 3>& point) const;
    Transform inverse() const;

    bool operator==(const Transform&) const = default;
};

// One part, solid or sub-assembly placed in an assembly. Several components
// may use the same file: they are instances of one part.
struct Component {
    ComponentId id = 0;
    std::string name;
    // The file this component shows: a ctrl3D part (.ctrl3d), a ctrl3D
    // assembly (.ctrl3dasm) or plain geometry (.step, .stp, .brep, .brp).
    std::string path;
    Transform placement;
    std::uint32_t color = 0;  // 0xFFRRGGBB override; 0 = the part's own look
    bool fixed = false;       // cannot be moved
    bool hidden = false;

    bool operator==(const Component&) const = default;
};

// What kind of file a component path names, by its extension.
enum class ComponentKind { Part, Assembly, Solid, Unknown };
ComponentKind componentKind(const std::string& path);

}  // namespace ctrl3d::core
