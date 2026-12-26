#pragma once

// A floor in a hall: the platform of SteelAccess.h from the back gable on, along one of the walls, on
// blocks of its own clear of the hall's, with stairs at its open end. It stands by itself.

#include <optional>
#include <string>

#include "ctrl3d/core/SteelAccess.h"
#include "ctrl3d/core/SteelFooting.h"

namespace ctrl3d::core {

struct HallMezzanine {
    int where = 0;               // 0 none, 1 along the left wall, 2 along the right one
    SteelPlatform platform;      // its length along the hall; the height is its floor's over the hall's
    bool stairs = true;
    SteelStairs steps;           // their rise is found
    HallMezzanine() { platform.width = 4000.0, steps.landing = 0.0; }
};
constexpr double kStairsPlate = 10.0;    // mm, on the last joist's flanges, what the stairs are bolted to
struct MezzanineCheck {
    PlatformCheck platform;
    std::optional<StairsCheck> stairs;
    SteelPlatform as;            // from its blocks' tops, with the bases found
    SteelStairs steps;
    ColumnBase base;
    double useBase = 99.0;
    std::optional<Footing> footing;
    FootingCheck block;
    double across = 0.0, along = 0.0;   // mm: its first columns from the wall's row of columns and from the back frame
    double under = 0.0, over = 0.0;     // mm, the headroom
    double end = 0.0;                   // mm, its floor's end from its last columns' axis, where the stairs come up
    double useEnd = 0.0;                // of the last joist, the stairs on it
    double apart = 0.0, needed = 0.0;   // mm from the hall's columns; what both sway in an earthquake
    double steel = 0.0;                 // kg
    double worst = 0.0;
    std::string decides, refuses;
};

}  // namespace ctrl3d::core
