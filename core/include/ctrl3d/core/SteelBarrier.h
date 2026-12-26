#pragma once

// Bollards before the posts and jambs that no vehicle may reach: a round tube filled with concrete, cast
// into a block of its own. It stops the vehicle by the way it gives (EN 1991-1-7 C.2): the tube bends over
// the block, or the block leans in the ground, whichever takes less force.

#include <functional>
#include <optional>
#include <string>

namespace ctrl3d::core {

struct Barrier {
    int vehicle = 0;             // vehicleForce's
    double speed = 5.0;          // km/h, by a gate and among the posts
    std::string tube = "168.3 x 5";      // S235
    double block = 800.0, depth = 1000.0;   // mm: square; its underside under its top
    double gap = 400.0;          // mm free behind the tube
    double concrete = 25.0;      // N/mm², fck
};
struct BarrierCheck {
    double mass = 0.0;           // t
    double energy = 0.0;         // kJ
    double hit = 0.0, height = 0.0;      // mm over the floor: where it is hit, its top
    double embedded = 0.0;       // mm of the tube in the block
    double tubeForce = 0.0, groundForce = 0.0;   // kN at that height: to bend the tube, to lean the block over
    double way = 0.0;            // mm it may give
    double takes = 0.0;          // kJ
    double useEnergy = 0.0, useBearing = 0.0;    // of the concrete round the tube
    double worst = 0.0;
};
std::optional<BarrierCheck> checkBarrier(const Barrier& barrier);
// The least concrete, then the lightest tube; 'gapOf' is the room behind a tube so thick before a block so wide.
std::optional<Barrier> designBarrier(const Barrier& barrier, const std::function<double(double block, double across)>& gapOf);

}  // namespace ctrl3d::core
