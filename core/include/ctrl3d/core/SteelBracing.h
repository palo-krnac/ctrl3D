#pragma once

// The wind bracing of a hall: the girder in the roof between two frames that takes the wind on the
// gables and holds the rafters straight (EN 1993-1-1 5.3.3), and the crossed diagonals in the walls
// that take it down. The diagonals work in tension alone.

#include <optional>
#include <string>
#include <vector>

#include "ctrl3d/core/SteelFrame.h"

namespace ctrl3d::core {

struct HallBracing {
    double span = 18000.0, eaves = 6000.0, slope = 6.0, spacing = 6000.0;  // as of the frame
    int bays = 6;
    double shortest = 0.0;       // mm, the shortest braced bay where they are not alike; 'spacing' is the longest
    double length = 0.0;         // mm, the hall's (0: bays × spacing)
    bool mono = false;           // one slope, up to the right wall
    int aisles = 1;              // each with a girder of its own; crosses in the rows of columns between them too
    double innerAxial = 0.0;     // kN, design, in a column there
    int braced = 2;              // how many bays are braced
    int panels = 6;              // of the roof's girder over the whole span, even
    int tiers = 1;               // of the wall's crosses one over the other
    double wind = 26.0;
    int terrain = 2;
    bool friction = true;        // of the wind along the roof and walls (7.5)
    // The rafter's and the column's design forces, what the bracing has to steady.
    double rafterMoment = 280.0, rafterAxial = 60.0, rafterHeight = 450.0;  // kN·m, kN, mm
    double columnAxial = 135.0;  // kN
    double crane = 0.0;          // kN, a crane's pull along the hall on one wall
    double quake = 0.0;          // kN, an earthquake along the whole hall, design, its twist in it (0: none)
    double quakeSway = 0.75;     // ν q: how far the hall moves for the sway of the design forces
    double heat = 0.0;           // K, warmer or colder than when it was put up
    double slack = 2.0;          // mm, what the holes of a purlin's or rail's bolts give over one bay
    std::string grade = "S235";
    ToolboxKind roofKind = ToolboxKind::EqualAngle, wallKind = ToolboxKind::EqualAngle, postKind = ToolboxKind::SquareTube;
    std::string roofSize = "70 x 7", wallSize = "80 x 8", postSize = "100 x 100 x 4";
    std::string bolt = "M20", boltClass = "8.8";
    bool turned = false;         // its bays are counted from the other end
    bool counted = false;        // what it adds to the columns is in the frames already
    double gammaQ = 1.5, gammaCrane = 1.35;
    double swayLimit = 400.0;    // of the wall: height divided by
};
struct BracingBar {
    std::string name;            // "Roof diagonal"
    double length = 0.0;         // mm
    double force = 0.0;          // kN, + pulls
    double resistance = 0.0;     // of the bar
    std::string clause;
    double use = 0.0;
    int bolts = 0;               // found at its ends, one behind the other (0: none does)
    double jointResistance = 0.0, useJoint = 0.0;
    double gusset = 10.0;        // mm, its plate's thickness
};
struct BracingCheck {
    WindPressure pressure;
    double gable = 0.0;          // kN/m², of both gables together
    double rubbing = 0.0;        // kN, the whole hall's friction
    double windLoad = 0.0;       // kN/m on one girder, design
    double steady = 0.0;         // kN/m, what holding the rafters straight adds
    double bow = 0.0, sag = 0.0; // mm: e0, the girder's own deflection
    double reaction = 0.0;       // kN at each eaves
    double sway = 0.0;           // kN, the columns' leaning adds to one wall
    double wallForce = 0.0;      // kN, on top of one braced bay of the wall, or between two aisles
    double outerForce = 0.0, innerForce = 0.0;   // of the two
    double innerMore = 0.0;      // kN in the columns between two aisles
    double chord = 0.0;          // kN, the most in the rafters as the girder's chords
    double columnMore = 0.0;     // kN in the columns of the braced bay
    double drift = 0.0, useDrift = 0.0;  // mm at the eaves (characteristic)
    double quakeWall = 0.0, quakeColumn = 0.0, quakeChord = 0.0, quakeInner = 0.0, quakeDrift = 0.0, useQuakeDrift = 0.0;   // of the earthquake
    double stretch = 0.0, heatForce = 0.0;   // mm of one bay, kN on a braced bay of the wall (characteristic)
    std::vector<BracingBar> bars;
    // The girder in plan, for a picture: nodes (mm along the roof, across the bay) and bars with forces.
    struct Drawn {
        double x0, y0, x1, y1, force;
    };
    std::vector<Drawn> plan;
    double worst = 0.0;
    std::string decides;
    std::vector<std::string> notes;
};
// Which bays are braced: the first, the last, then on from both ends.
std::vector<int> bracedBays(const HallBracing& bracing);
std::optional<BracingCheck> checkBracing(const HallBracing& bracing);
std::optional<HallBracing> designBracing(const HallBracing& bracing);
// The joint at the end of a diagonal of it, for the brace's own check.
// One diagonal of it with this pull: its section, and the fewest bolts and the thinnest gusset that take it.
BracingBar pulledBar(const HallBracing& bracing, const std::string& name, bool roof, double length, double force);
BraceJoint bracingJoint(const HallBracing& bracing, const BracingBar& bar, bool roof);

}  // namespace ctrl3d::core
