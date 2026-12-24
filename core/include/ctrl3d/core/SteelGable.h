#pragma once

// What stands and hangs beside the frames of a hall: the posts of its gables, pinned at the foot and
// guided at the head under the rafter (EN 1991-1-4, EN 1993-1-1), and the fly braces that hold the
// inside flanges of rafters and columns from the purlins and rails (EN 1993-1-1 6.3.5.2).

#include <optional>
#include <string>
#include <vector>

#include "ctrl3d/core/SteelFrame.h"

namespace ctrl3d::core {

struct GablePost {
    ToolboxKind kind = ToolboxKind::IBeam;
    std::string size = "220", grade = "S235";
    double length = 6200.0;          // mm, from its foot to the bolts at its head
    double width = 6000.0;           // mm of the wall it takes
    double from = 6000.0;            // mm, its axis from the hall's corner
    double hallLength = 36000.0, hallSpan = 18000.0, height = 7000.0;   // mm; the height is the ridge's
    double wind = 26.0;
    int terrain = 2;
    double insidePressure = 0.2, insideSuction = -0.3;
    double cladding = 0.25;          // kN/m² of the wall with its rails
    double railPitch = 1500.0;       // mm: the rails hold the outer flange
    double limit = 200.0;            // the deflection: length divided by
    double gammaG = 1.35, gammaQ = 1.5;
    std::string bolt = "M16", boltClass = "8.8";   // two in upright slots of the head's plate
    double fin = 10.0, finWidth = 110.0, finWeld = 5.0, lever = 60.0;   // mm; from the rafter to the bolts
};
struct GablePostCheck {
    WindPressure pressure;
    double cpIn = 0.0, cpOut = 0.0;  // outside less inside, the most each way
    double wIn = 0.0, wOut = 0.0;    // kN/m, design
    double N = 0.0, M = 0.0, V = 0.0;
    MemberCheck in, out;
    double sag = 0.0, useSag = 0.0;
    double head = 0.0;               // kN, design, on the rafter
    double useBolts = 0.0, useBearing = 0.0, useFin = 0.0, useWeld = 0.0;
    double boltRd = 0.0, bearingRd = 0.0, finRd = 0.0, finMoment = 0.0;
    ColumnBase base;
    double useBase = 99.0;
    double worst = 0.0;
    std::string decides;
    std::vector<std::string> notes;
};
std::optional<GablePostCheck> checkGablePost(const GablePost& post);
std::optional<GablePost> designGablePost(const GablePost& post);

struct FlyBrace {
    ToolboxKind kind = ToolboxKind::EqualAngle;
    std::string size = "50 x 5", grade = "S235";
    std::string bolt = "M12", boltClass = "8.8";
    double plate = 8.0;              // mm, the plates it is bolted to
    double pressed = 600.0;          // kN, the most the flange it holds is pressed with
    double rise = 480.0;             // mm between its two bolts, off the flange
    double angle = 45.0;             // degrees from the purlin
    double purlinSpan = 6000.0;      // mm
};
struct FlyCheck {
    double hold = 0.0;               // kN, 2.5 % of the flange's force
    double force = 0.0;              // kN in the brace, one side alone
    double length = 0.0;             // mm between the bolts
    double NbRd = 0.0, useBuckling = 0.0;
    double NuRd = 0.0, useNet = 0.0;
    double boltRd = 0.0, useBolt = 0.0;
    double purlinMoment = 0.0;       // kN·m it adds to the purlin
    double worst = 0.0;
};
std::optional<FlyCheck> checkFlyBrace(const FlyBrace& brace);
std::optional<FlyBrace> designFlyBrace(const FlyBrace& brace);
// The bolt's line from the angle's heel, and the least edge along it, mm.
double flyGauge(const FlyBrace& brace);

}  // namespace ctrl3d::core
