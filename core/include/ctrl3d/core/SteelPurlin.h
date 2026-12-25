#pragma once

// A purlin on a roof or a rail on a wall: a rolled or hollow section over the frames, simply
// supported, over two spans or running on, bent about both its axes, held sideways by the cladding
// or by sag rods, with its cleat on the frame (EN 1993-1-1, -1-8, EN 1991-1-3, -1-4).

#include <optional>
#include <string>
#include <vector>

#include "ctrl3d/core/SteelCold.h"
#include "ctrl3d/core/SteelFrame.h"

namespace ctrl3d::core {

enum class PurlinZone { Middle, Edge, Corner };   // H, G, F of a roof; B, A, A of a wall
struct Purlin {
    bool rail = false;               // of a wall: its strong axis against the wind
    ToolboxKind kind = ToolboxKind::IBeam;
    std::string size = "160", grade = "S235";
    double span = 6000.0;            // mm, between the frames
    int spans = 1;                   // 1 simply supported, 2 over two, 3 running on
    double pitch = 2000.0;           // mm, between the purlins
    double slope = 6.0;              // degrees, the roof's
    bool mono = false;               // of a roof of one slope
    int sagRods = 0;                 // in each span, holding it in the roof's plane
    bool held = true;                // the cladding holds the flange it is fixed to
    double cladding = 0.20;          // kN/m²
    double snow = 1.0, exposure = 1.0;
    double drift = 1.0;              // how many times the snow lies here for a drift against a higher building
    double imposed = 0.40;           // category H (roofs)
    double wind = 26.0;
    int terrain = 2;
    double height = 7000.0;          // mm, where the wind is taken: the ridge
    double hallSpan = 18000.0;       // mm, for a wall's pressure
    PurlinZone zone = PurlinZone::Edge;
    double insidePressure = 0.2, insideSuction = -0.3;
    double axial = 0.0;              // kN, as a post of the wind bracing (+ presses)
    double limit = 200.0;            // the deflection: span divided by
    double gammaG = 1.35, gammaGinf = 1.0, gammaQ = 1.5, psiSnow = 0.5, psiWind = 0.6;
    // The cleat: an upright plate welded on the frame, the web bolted to it.
    std::string bolt = "M12", boltClass = "8.8";
    double cleat = 8.0, cleatWidth = 100.0;   // mm, thick; along the purlin
    double weld = 4.0;
};
struct PurlinCase {
    std::string name;                // "1.35 G + 1.5 S + 0.9 W+"
    double qz = 0.0, qy = 0.0;       // kN/m, along the web (+ onto the frame) and across it
    double field = 0.0, support = 0.0;   // kN·m about the strong axis
    double across = 0.0;             // kN·m about the weak one
    double shear = 0.0, reaction = 0.0, reactionAcross = 0.0;  // kN on one frame
    MemberCheck member;              // of a cold-formed one only what it takes in bending
    ColdUse cold;
    double use = 0.0;
};
struct PurlinCheck {
    WindPressure pressure;
    std::optional<ColdSection> cold;     // a cold-formed one's effective section
    double cpDown = 0.0, cpUp = 0.0; // cpe less cpi, the most each way
    double snowOnRoof = 0.0, own = 0.0;  // kN/m², kN/m
    std::vector<PurlinCase> cases;
    int worstCase = 0;
    double deflection = 0.0, useDeflection = 0.0;
    std::string deflectionCase;
    double bolts = 0.0, bearing = 0.0, cleatBending = 0.0, welds = 0.0;  // resistances, kN, kN, kN·m, kN/mm
    double useBolts = 0.0, useBearing = 0.0, useCleat = 0.0, useWelds = 0.0;
    double boltForce = 0.0, cleatMoment = 0.0;
    double worst = 0.0;
    std::string decides;
    std::vector<std::string> notes;
};
std::optional<PurlinCheck> checkPurlin(const Purlin& purlin);
std::optional<Purlin> designPurlin(const Purlin& purlin);

}  // namespace ctrl3d::core
