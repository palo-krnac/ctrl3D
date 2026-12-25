#pragma once

// What a hall is clad with: trapezoidal sheets or sandwich panels, as simply supported plates between the
// purlins (EN 14509 Annex E, with the declared values common for their kind), and the daylight in the roof.

#include <optional>
#include <string>

namespace ctrl3d::core {

struct HallCladding {
    int kind = 0;                // 0 trapezoidal sheets, 1 sandwich panels with PIR, 2 with mineral wool
    double roof = 100.0, wall = 100.0;   // mm, the panels' thickness without the ribs
    int lights = 0;              // 0 none, 1 strips of clear sheets, 2 roof windows on kerbs
    double share = 5.0;          // % of the floor
    double deep(bool onRoof) const { return kind == 0 ? 45.0 : onRoof ? roof + 35.0 : wall; }   // mm, with the ribs
    const char* core() const { return kind == 1 ? "PIR" : "MW"; }
};
double panelWeight(const HallCladding& cladding, bool onRoof);   // kN/m²

struct PanelCheck {
    double weight = 0.0;         // kN/m²
    double stress = 0.0, wrinkles = 0.0, useStress = 0.0;   // N/mm² in the thin face, design; what it wrinkles at
    double shear = 0.0, shearRd = 0.0, useShear = 0.0;      // N/mm² in the core
    double sag = 0.0, useSag = 0.0;                         // mm
    double worst = 0.0;
};
// Over 'span' mm between purlins or rails, q kN/m² design; the deflection by q / 1.5.
PanelCheck checkPanel(const HallCladding& cladding, bool onRoof, double span, double q);

// The lights on one slope of the roof.
struct RoofLights {
    int each = 0;                // on a slope
    double width = 0.0, length = 0.0;   // mm: along the hall, up the slope
    double area = 0.0, share = 0.0;     // m² of all, % of the floor
};
// 'slope' mm from the eaves to the ridge, 'cover' mm a sheet's width, 'pitch' mm between the purlins.
RoofLights roofLights(const HallCladding& cladding, double span, double length, double slope, double cover, double pitch, int bays, int slopes = 2);

}  // namespace ctrl3d::core
