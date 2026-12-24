#pragma once

// The runway of a top running bridge crane: a rolled girder simply supported on brackets of the
// hall's columns, its wheel loads (EN 1991-3), its section, buckling, web under the wheels
// (EN 1993-6, EN 1993-1-5), deflection and fatigue (EN 1993-1-9); and the bracket.

#include <array>
#include <optional>
#include <string>
#include <vector>

#include "ctrl3d/core/SteelFrame.h"

namespace ctrl3d::core {

struct CraneRunway {
    double capacity = 50.0;      // kN, hoist load
    double bridge = 30.0, crab = 5.0;   // kN, their weights
    double craneSpan = 16500.0;  // mm between the rails
    double approach = 800.0;     // mm, the hook's least distance from the rail
    double wheels = 2500.0;      // mm between the two wheels on a rail
    double hoistSpeed = 5.0;     // m/min
    int hoisting = 1;            // HC1 to HC4 (0 to 3)
    int damage = 3;              // S0 to S9
    bool driven = true;          // one driven wheel on each rail (friction 0.2)
    ToolboxKind kind = ToolboxKind::WideBeamB;
    std::string size = "260", grade = "S235";
    double span = 6000.0;        // mm between the brackets
    double railHeight = 40.0, railWidth = 50.0;   // mm, a block rail welded on
    double limit = 600.0;        // deflection up and sideways: span divided by
    int detail = 0;              // the fatigue detail in the pulled flange
    // The bracket: a stub of its own profile on the column's flange.
    ToolboxKind bracketKind = ToolboxKind::WideBeamB, columnKind = ToolboxKind::WideBeamA;
    std::string bracketSize = "240", columnSize = "320";
    double off = 450.0;          // mm, the rail from the column's axis
    double bracketFlange = 8.0, bracketWeb = 5.0;  // its welds' throats
    double gammaG = 1.35, gammaQ = 1.35;
};
const std::vector<std::pair<double, const char*>>& craneDetails();  // Δσc and what it is, English

struct CraneCheck {
    // EN 1991-3: the dynamic factors, the wheels' forces (characteristic, with φ), kN.
    double phi1 = 1.1, phi2 = 1.0, phi5 = 1.5;
    double wheelMost = 0.0, wheelLeast = 0.0;    // static, with the load by the rail and far from it
    double wheel = 0.0;                          // dynamic, the larger
    double drive = 0.0, along = 0.0, acceleration = 0.0, skew = 0.0, across = 0.0;  // K, HL, HT, HS, the greater on one wheel
    double my = 0.0, mz = 0.0, v = 0.0;          // design, kN·m, kN
    MemberCheck member;
    double MbRd = 0.0, topFlange = 0.0;          // kN·m: with buckling; the top flange sideways
    double useBending = 0.0, useBuckling = 0.0, useShear = 0.0;
    double spread = 0.0, stress = 0.0, equivalent = 0.0;   // leff mm, σz and the web's together N/mm²
    double useWeb = 0.0;
    double patch = 0.0, usePatch = 0.0;          // kN, the web's resistance to a wheel
    double sag = 0.0, sway = 0.0, useSag = 0.0, useSway = 0.0;
    // Fatigue: the damage equivalent factors, the ranges and what they may be.
    double lambdaSigma = 0.0, lambdaTau = 0.0, fatigueWheel = 0.0;
    double rangeSigma = 0.0, rangeTau = 0.0, rangeWheel = 0.0;     // N/mm²
    double allowedSigma = 0.0, allowedTau = 0.0, allowedWheel = 0.0;
    double useSigma = 0.0, useTau = 0.0, useWheel = 0.0, useFatigue = 0.0;
    // On the column, characteristic: what checkPortal takes.
    double reactionMost = 0.0, reactionLeast = 0.0, reactionAcross = 0.0, reactionAlong = 0.0;
    double bracketMoment = 0.0, bracketShear = 0.0, bracketArm = 0.0;   // design, at the column's face
    // The plate that holds the top flange sideways: from the column under the flange, bolted to it.
    double holdForce = 0.0, holdPlate = 10.0, holdWide = 160.0, holdFree = 0.0;   // kN, mm thick, mm wide, mm long
    double holdRd = 0.0, holdBoltRd = 0.0, holdWeldRd = 0.0, useHold = 0.0;        // kN: buckling, a bolt, the weld
    double useBracket = 0.0, useBracketWelds = 0.0, bracketFlangeForce = 0.0;
    double worst = 0.0;
    std::string decides;
    std::vector<std::string> notes;
};
std::optional<CraneCheck> checkRunway(const CraneRunway& runway);
std::optional<CraneRunway> designRunway(const CraneRunway& runway);

}  // namespace ctrl3d::core
