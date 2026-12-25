#include "ctrl3d/core/SteelCladding.h"

#include <algorithm>
#include <cmath>

namespace ctrl3d::core {

namespace {
constexpr double kOuter = 0.46, kInner = 0.36;   // mm, the faces' steel without zinc
}

double panelWeight(const HallCladding& c, bool onRoof) {
    const double thick = onRoof ? c.roof : c.wall;
    return ((onRoof ? 8.4 : 7.3) + (c.kind == 2 ? 110.0 : 40.0) * thick / 1000.0) * 9.81 / 1000.0;
}

PanelCheck checkPanel(const HallCladding& c, bool onRoof, double span, double q) {
    PanelCheck p;
    const bool wool = c.kind == 2;
    const double thick = onRoof ? c.roof : c.wall, e = thick - 0.5;   // between the faces' middles
    const double G = wool ? 6.0 : 3.0, wrinkling = wool ? 90.0 : 110.0, core = wool ? 0.05 : 0.11;   // N/mm²
    p.weight = panelWeight(c, onRoof);
    const double load = std::fabs(q) / 1000.0;   // N/mm² = N/mm on 1 mm
    p.stress = load * span * span / 8.0 / (e * kInner);
    p.wrinkles = wrinkling / 1.25;
    p.shear = load * span / 2.0 / e, p.shearRd = core / 1.5;
    const double B = 210000.0 * kOuter * kInner / (kOuter + kInner) * e * e;
    p.sag = load / 1.5 * (5.0 * std::pow(span, 4.0) / (384.0 * B) + span * span / (8.0 * G * e));
    p.useStress = p.stress / p.wrinkles, p.useShear = p.shear / p.shearRd, p.useSag = p.sag / (span / (onRoof ? 200.0 : 100.0));
    p.worst = std::max({p.useStress, p.useShear, p.useSag});
    return p;
}

RoofLights roofLights(const HallCladding& c, double span, double length, double slope, double cover, double pitch, int bays, int slopes) {
    RoofLights l;
    if (c.lights == 0 || c.share <= 0.0) return l;
    const double floor = span * length / 1e6, half = c.share / 100.0 * floor / slopes;   // of one aisle
    if (c.lights == 1) {
        // Strips one sheet wide, no more than one in every third sheet.
        const int most = std::max(1, static_cast<int>(length / cover / 3.0));
        l.width = cover;
        l.each = std::clamp(static_cast<int>(std::ceil(half / (cover * 0.4 * slope / 1e6) - 1e-9)), 1, most);
        l.length = std::clamp(std::ceil(half / l.each / cover * 1e6 / 100.0) * 100.0, 1000.0, std::floor(0.7 * slope / 100.0) * 100.0);
    } else {
        // Between two purlins, so that none is cut; no more than two in a bay of a slope.
        l.length = std::floor(std::min(1500.0, pitch - 250.0) / 50.0) * 50.0;
        l.width = 2000.0;
        l.each = std::clamp(static_cast<int>(std::ceil(half / (l.width * l.length / 1e6) - 1e-9)), 1, 2 * bays);
    }
    l.area = slopes * l.each * l.width * l.length / 1e6;
    l.share = 100.0 * l.area / floor;
    return l;
}

}  // namespace ctrl3d::core
