#include "ctrl3d/core/SteelSag.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <utility>
#include <vector>

#include "ctrl3d/core/SteelJoint.h"
#include "ctrl3d/core/Toolbox.h"

namespace ctrl3d::core {

double sagGauge(const std::string& angle) {
    const auto d = rolledDimensions(ToolboxKind::EqualAngle, angle);
    return d ? std::round((d->h / 2.0 + 5.0) / 5.0) * 5.0 : 35.0;
}

SagCheck checkSag(const SagRods& s) {
    SagCheck c;
    if (s.each < 1 || s.rows < 1 || s.span <= 0.0 || s.pitch <= 0.0) return c;
    constexpr double fy = 235.0, fu = 360.0, fub = 400.0;
    const double field = s.span / (s.each + 1);
    c.row = 1.1 * std::fabs(s.along) * field / 1000.0;
    // Over a ridge the last bar hangs on the rod there; else its own share stands on the tubes under it.
    c.force = c.row * s.rows;
    c.ties = !s.ridge && s.rows > 1;
    const auto tensionOf = [&](const std::string& size) {
        for (const BoltSize& b : boltSizes())
            if (b.name == size) return 0.9 * fub * b.As / 1.25 / 1000.0;
        return 1.0;
    };
    // An angle's leg between its heel and the rod, 'wide' mm of it on 'n' rods: what it pries off, the use of the leg.
    const auto pried = [&](const std::string& angle, double pull, double wide, int n, double hole) {
        const auto d = rolledDimensions(ToolboxKind::EqualAngle, angle);
        const double g = sagGauge(angle), m = std::max(g - d->tw - 0.8 * d->r, 5.0), e = std::min(d->h - g, 1.25 * m);
        const double heel = wide * d->tw * d->tw / 4.0 * fy / 1e6, net = (wide - n * hole) * d->tw * d->tw / 4.0 * fy / 1e6;
        const double most = std::min((heel + net) * 1000.0 / m, heel * 1000.0 / m + net * 1000.0 / m);   // two hinges
        const double pry = std::max(0.0, pull * m / 1000.0 - heel) * 1000.0 / e;
        return std::pair{pry, pull / most};
    };
    const std::vector<std::string> angles = {"60 x 6", "70 x 7", "80 x 8", "90 x 9", "100 x 10"};
    double pry = 0.0;
    if (c.ties) {
        // Those of the rods in the middle reach furthest and share with another one.
        double off = 0.0, beside = 0.0;            // kN on an upper bracket: off its web, along it
        const auto leanOf = [&](double run) { return s.pitch / std::hypot(s.pitch, run); };
        for (int k = 1; k <= s.each; ++k) {
            const double at = k * field, near = std::min(at, s.span - at);
            const bool middle = std::fabs(2.0 * at - s.span) < 1.0;
            const int order = k <= s.each / 2 ? k - 1 : s.each - k;
            const double run = std::max(near - kTieFirst - order * kTieNext, 0.0);
            const double own = c.force / (middle ? 2.0 : 1.0);
            c.tie = std::max(c.tie, own / leanOf(run)), off = std::max(off, own), beside = std::max(beside, own * run / s.pitch);
        }
        // 6.2.3 in the net section, EN 1993-1-8 Tab. 3.4 for one bolt 8.8 at each end (3.10.3).
        struct Flat {
            const char *name, *bolt;
            double b, t, d, d0, As;
        };
        double hole = 14.0, As = 84.3;
        for (const Flat& f : std::vector<Flat>{{"40 x 5", "M12", 40, 5, 12, 14, 84.3}, {"50 x 6", "M12", 50, 6, 12, 14, 84.3}, {"50 x 6", "M16", 50, 6, 16, 18, 157}, {"60 x 8", "M16", 60, 8, 16, 18, 157}}) {
            c.flat = f.name, c.bolt = f.bolt, hole = f.d0, As = f.As;
            const double gross = f.b * f.t * fy / 1000.0, net = 0.9 * (f.b - f.d0) * f.t * fu / 1.25 / 1000.0;
            const double bearing = std::min(2.8 * (f.b / 2.0) / f.d0 - 1.7, 2.5) * std::min(tieEnd(f.bolt) / (3.0 * f.d0), 1.0) * fu * f.d * std::min(f.t, 6.0) / 1.25 / 1000.0;
            c.tieRd = std::min({gross, net, bearing, 0.6 * 800.0 * f.As / 1.25 / 1000.0}), c.useTie = c.tie / c.tieRd;
            if (c.useTie <= 1.0) break;
        }
        for (const std::string& each : angles) {
            // Room for the flat's end by the web.
            if (c.bolt != "M12" && rolledDimensions(ToolboxKind::EqualAngle, each)->h < 80.0) continue;
            c.angle = each;
            // On the last bar but one the rods themselves hold it; by the frames two bolts do, pulled and sheared.
            const auto [low, one] = pried(each, c.force, 170.0, 2, hole);
            const auto [high, two] = pried(each, off, 110.0, 2, hole);
            const double pull = (off + high) / 2.0 / (0.9 * 800.0 * As / 1.25 / 1000.0), side = beside / 2.0 / (0.6 * 800.0 * As / 1.25 / 1000.0);
            pry = low, c.useAngle = std::max({one, two, pull, side + pull / 1.4});
            if (c.useAngle <= 1.0) break;
        }
        // The last bar's own share, pressed down the field on the tubes.
        const auto v = toolboxSection(ToolboxKind::RoundTube, c.tube);
        const auto m = checkMember(ToolboxKind::RoundTube, c.tube, "S235", {.N = std::max(c.row, 0.01), .LcrY = s.pitch, .LcrZ = s.pitch});
        c.useTube = m && v ? m->worst : 99.0;
        c.tubeRd = c.useTube > 0.0 ? std::max(c.row, 0.01) / c.useTube : 0.0;
    }
    c.rodForce = c.force + pry;
    for (const char* size : {"M12", "M16", "M20"}) {
        c.rod = size, c.rodRd = tensionOf(size), c.useRod = c.rodForce / c.rodRd;
        if (c.useRod <= 1.0) break;
    }
    c.worst = std::max({c.useRod, c.useTie, c.useAngle, c.useTube});
    return c;
}

}  // namespace ctrl3d::core
