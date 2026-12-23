#pragma once

// A whole hall: its portal frames, purlins and rails, wind bracing, each checked with the forces the
// others give it, and all of it as solids in one assembly.

#include <optional>
#include <string>
#include <vector>

#include "ctrl3d/core/SteelBracing.h"
#include "ctrl3d/core/SteelFrame.h"
#include "ctrl3d/core/SteelJointModel.h"
#include "ctrl3d/core/SteelPurlin.h"

namespace ctrl3d::core {

struct SteelHall {
    PortalFrame frame;
    Purlin purlin, rail;         // what the frame does not say of them: section, cladding, cleat
    double railPitch = 1500.0;   // mm between the rails at most
    HallBracing bracing;
    bool fasteners = true;       // the purlins' and bracing's bolts in the model too
};
// The hall with what its parts have to know of one another put in: the spans, the slope, the wind,
// the frame's forces on the bracing.
SteelHall hallTogether(const SteelHall& hall, const PortalCheck* frame = nullptr);
struct HallCheck {
    PortalCheck frame;
    PortalJoints joints;
    PurlinCheck purlin, rail;
    BracingCheck bracing;
    std::vector<double> railsAt;  // mm over the base
    double steel = 0.0;           // kg, of the bars
    double worst = 0.0;
    std::string decides;
};
std::optional<HallCheck> checkHall(const SteelHall& hall);
std::optional<SteelHall> designHall(const SteelHall& hall);

// The frame alone, or the whole hall.
std::optional<JointModel> portalModel(const PortalFrame& frame, std::string* error = nullptr);
std::optional<JointModel> hallModel(const SteelHall& hall, std::string* error = nullptr);

}  // namespace ctrl3d::core
