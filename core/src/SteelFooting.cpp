#include "ctrl3d/core/SteelFooting.h"

#include <algorithm>
#include <cmath>

#include "ctrl3d/core/Toolbox.h"

namespace ctrl3d::core {

std::optional<FootingCheck> checkFooting(const Footing& f) {
    const auto s = rolledDimensions(f.base.columnKind, f.base.columnSize);
    const auto bolt = std::find_if(boltSizes().begin(), boltSizes().end(), [&](const BoltSize& b) { return b.name == f.base.anchor; });
    if (!s || bolt == boltSizes().end() || f.length < 300.0 || f.width < 300.0 || f.depth < 300.0 || f.soil <= 0.0 || f.friction <= 0.0 || f.loads.empty()) return std::nullopt;
    FootingCheck c;
    const double zT = f.base.outside ? s->h / 2.0 + f.base.ea : s->h / 2.0 - s->tf - f.base.ea;
    c.base = f.base;
    c.base.cx = f.length / 2.0 - zT, c.base.cy = f.width / 2.0 - f.base.wa / 2.0, c.base.foundation = f.depth;
    if (f.length / 2.0 < f.base.lp / 2.0 + 50.0 || f.width / 2.0 < f.base.bp / 2.0 + 50.0 || f.depth <= f.base.hef + bolt->d + 50.0) return std::nullopt;
    const double L = f.length / 1000.0, B = f.width / 1000.0, h = f.depth / 1000.0;
    c.weight = 24.0 * L * B * h;
    const double lever = h + (f.base.grout + f.base.tp) / 1000.0;
    double largest = 0.0;
    const double held = f.tieDepth > 0.0 ? (f.tieDepth + f.base.tp) / 1000.0 : 0.0;
    for (const auto& [level, down, moment, along] : f.loads) {
        // Tied, the level force goes into the floor at the block's top; so does the one across.
        const double turn = std::fabs(moment) + std::fabs(level) * (f.tied ? held : lever), over = std::fabs(along) * (f.held ? held : lever);
        for (const double g : {1.35, 0.9}) {
            const double N = down + g * c.weight;
            if (N <= 0.0) {
                c.useOff = 99.0;
                continue;
            }
            const double e = turn / N, eAcross = over / N;
            // Both ways at once: the resultant in the ellipse of a third (DIN 1054 to EN 1997-1 6.5.4).
            const double use = std::hypot(e / (L / 3.0), eAcross / (B / 3.0));
            if (use > c.useOff) c.useOff = use, c.off = e * 1000.0, c.offAcross = eAcross * 1000.0;
            const double left = L - 2.0 * e, wide = B - 2.0 * eAcross;
            if (left > 0.05 && wide > 0.05) {
                c.pressure = std::max(c.pressure, N / (left * wide) + (g > 1.0 ? f.beside / (L * B) : 0.0));
                largest = std::max(largest, down / (left * wide));
            } else {
                c.useOff = 99.0;
            }
            c.useSlide = std::max(c.useSlide, std::hypot(f.tied ? 0.0 : level, f.held ? 0.0 : along) / (N * f.friction));
        }
        c.slide = std::max(c.slide, std::fabs(level)), c.along = std::max(c.along, std::fabs(along));
        if (down < 0.0) c.lift = std::max(c.lift, -down), c.useLift = std::max(c.useLift, -down / (0.9 * c.weight));
        ColumnBase b = c.base;
        b.shear = std::fabs(level), b.shearZ = std::fabs(along), b.axial = down, b.moment = std::fabs(moment);
        const auto base = checkColumnBase(b);
        const double use = base ? base->worst : 99.0;
        if (use >= c.useAnchors) c.useAnchors = use, c.base = b;
    }
    c.usePressure = c.pressure / f.soil;
    // Its bending as a cantilever from the plate, both ways alike with the longer one.
    const double a = std::max(L - f.base.lp / 1000.0, B - f.base.bp / 1000.0) / 2.0, d = f.depth - 60.0;
    c.moment = largest * a * a / 2.0;
    // 9.2.1.1 for the least of it, but no more than a deep block with a small projection needs (9.8.4).
    const double fyd = 500.0 / 1.15;
    c.steel = std::max(c.moment * 1e6 / (0.9 * d * fyd), a * 1000.0 > 0.5 * f.depth ? 0.0013 * 1000.0 * d : 565.0);
    for (const auto& [bar, pitch] : std::vector<std::pair<int, int>>{{10, 150}, {12, 150}, {14, 150}, {16, 150}, {20, 150}, {20, 100}, {25, 100}}) {
        c.bar = bar, c.pitch = pitch;
        c.given = 3.14159265358979323846 * bar * bar / 4.0 * 1000.0 / pitch;
        if (c.given >= c.steel) break;
    }
    c.useSteel = c.steel / c.given;
    const auto decides = [&](double use, const char* what) { if (use > c.worst) c.worst = use, c.decides = what; };
    decides(c.usePressure, "the ground's pressure");
    decides(c.useOff, "overturning");
    decides(c.useLift, "lifting");
    decides(c.useSlide, "sliding");
    decides(c.useSteel, "its bending");
    decides(c.useAnchors, "the anchors by its edges");
    return c;
}

std::optional<Footing> designFooting(const Footing& given) {
    Footing f = given;
    const double low = std::ceil((given.base.lp + 200.0) / 100.0) * 100.0, across = std::ceil((given.base.bp + 200.0) / 100.0) * 100.0;
    std::optional<Footing> best;
    double least = 1e300;
    for (int i = 0; i <= 50; ++i) {
        f.length = low + 100.0 * i;
        if (f.length * across >= least) break;
        for (f.width = std::max(across, std::ceil(f.length / 200.0) * 100.0); f.width <= f.length + 1.0 && f.length * f.width < least; f.width += 100.0) {
            const auto c = checkFooting(f);
            if (c && c->worst <= 1.0) {
                best = f, least = f.length * f.width;
                break;
            }
        }
    }
    return best;
}

}  // namespace ctrl3d::core
