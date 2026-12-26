#include "ctrl3d/core/SteelBarrier.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

#include "ctrl3d/core/SteelActions.h"
#include "ctrl3d/core/Toolbox.h"
#include "ctrl3d/core/TubeJoint.h"

namespace ctrl3d::core {

std::optional<BarrierCheck> checkBarrier(const Barrier& b) {
    const auto v = toolboxSection(ToolboxKind::RoundTube, b.tube);
    const auto t = tubeSize(ToolboxKind::RoundTube, b.tube);
    if (!v || !t || b.vehicle < 1 || b.vehicle > 9 || b.speed <= 0.0 || b.block < t->h + 200.0 || b.depth < 400.0) return std::nullopt;
    // t: a forklift with its load (EN 1991-1-1 Table 6.5), a car, lorries (EN 1991-1-7 Table C.1).
    static const std::array<double, 9> masses = {3.1, 4.6, 6.9, 10.0, 15.0, 19.0, 1.5, 20.0, 30.0};
    BarrierCheck c;
    c.mass = masses[static_cast<std::size_t>(b.vehicle - 1)];
    const double speed = b.speed / 3.6;
    c.energy = 0.5 * c.mass * speed * speed;
    c.hit = std::min(vehicleForce(b.vehicle).height, 1000.0), c.height = std::max(1000.0, c.hit + 250.0);
    c.embedded = b.depth - 200.0;
    constexpr double kUnder = 30.0;        // mm, the block's top under the floor's
    const double arm = (c.hit + kUnder) / 1000.0, d = b.depth / 1000.0, side = b.block / 1000.0;
    c.tubeForce = v->Wply * 235.0 / 1e6 / arm;
    // A rigid block in ground without cohesion (Broms): 18 kN/m³, Kp 3; and its own weight.
    c.groundForce = (0.5 * 18.0 * side * d * d * d * 3.0 + 24.0 * side * side * d * 0.4 * side) / (arm + d);
    c.way = std::clamp(b.gap - 50.0, 0.0, 0.25 * c.hit);
    const double force = std::min(c.tubeForce, c.groundForce);
    c.takes = force * c.way / 1000.0;
    c.useEnergy = c.takes > 0.0 ? c.energy / c.takes : 99.0;
    // Two halves of the depth press against each other.
    const double le = c.embedded, bearing = 1.2 * force * 1000.0 * (arm * 1000.0 + le / 2.0) * 4.0 / (t->h * le * le);
    c.useBearing = bearing / (b.concrete / 1.2);
    c.worst = std::max(c.useEnergy, c.useBearing);
    return c;
}

std::optional<Barrier> designBarrier(const Barrier& given, const std::function<double(double, double)>& gapOf) {
    std::optional<Barrier> best;
    double least = 1e18;
    for (const char* tube : {"114.3 x 5", "139.7 x 5", "168.3 x 5", "168.3 x 8", "219.1 x 6.3", "219.1 x 8", "273 x 8", "323.9 x 8"}) {
        const auto v = toolboxSection(ToolboxKind::RoundTube, tube);
        const auto t = tubeSize(ToolboxKind::RoundTube, tube);
        if (!v || !t) continue;
        for (double depth = std::max(given.depth, 800.0); depth < std::max(given.depth, 800.0) + 850.0; depth += 100.0)
            for (double block = 600.0; block <= 1800.0; block += 100.0) {
                Barrier one = given;
                one.tube = tube, one.depth = depth, one.block = block, one.gap = gapOf(block, t->h);
                const auto c = checkBarrier(one);
                if (!c || c->worst > 1.0) continue;
                // A metre of tube costs about as much as its weight in a hundred times the concrete.
                const double cost = block * block * depth / 1e9 * 2400.0 + v->mass * (c->height + c->embedded) / 1000.0 * 15.0;
                if (cost < least) least = cost, best = one;
                break;
            }
    }
    return best;
}

}  // namespace ctrl3d::core
