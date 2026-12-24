#pragma once

// A block foundation under a column's base with cast-in anchors: the ground's pressure by the
// effective area (EN 1997-1 Annex D), overturning, lifting, sliding, its bending (EN 1992-1-1) and
// the anchors by its edges (EN 1992-4, with the base's own check).

#include <array>
#include <optional>
#include <string>
#include <vector>

#include "ctrl3d/core/SteelJoint.h"

namespace ctrl3d::core {

struct Footing {
    ColumnBase base;                             // its plate and anchors; along: the base's web
    std::vector<std::array<double, 3>> loads;    // design: level kN, down kN (+ presses), moment kN·m
    double length = 1000.0, width = 1000.0;      // mm: along the base's web, across it
    double depth = 1000.0;                       // mm, the block's height; its underside is frost-free
    double soil = 200.0;                         // kN/m², what the ground takes (design)
    double friction = 0.45;                      // concrete on the ground, design
    bool tied = true;                            // ties in the floor take the level forces
    std::string concrete = "C25/30";
};
struct FootingCheck {
    double weight = 0.0;                         // kN
    double pressure = 0.0, usePressure = 0.0;    // kN/m²
    double off = 0.0, useOff = 0.0;              // mm, the largest eccentricity; it may reach a third
    double lift = 0.0, useLift = 0.0;            // kN
    double slide = 0.0, useSlide = 0.0;          // kN; tied: the tie's force and no use
    double moment = 0.0;                         // kN·m/m at the plate's edge
    double steel = 0.0, given = 0.0, useSteel = 0.0;   // mm²/m: needed, laid
    int bar = 12, pitch = 150;                   // mm, the mesh at the bottom
    double useAnchors = 0.0;                     // the base with its edges here
    ColumnBase base;                             // with cx, cy and the foundation's depth
    double worst = 0.0;
    std::string decides;
};
std::optional<FootingCheck> checkFooting(const Footing& footing);
// The least sides, in steps of 100 mm, that do; its length no less than its width and no more than twice of it.
std::optional<Footing> designFooting(const Footing& footing);

}  // namespace ctrl3d::core
