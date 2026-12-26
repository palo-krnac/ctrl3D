#pragma once

// A beam on a concrete wall (an anchored plate with a fin on it, EN 1992-4), and the ways up and
// about: stairs with their railing (EN ISO 14122-3, EN 1991-1-1) and a platform on columns.

#include <optional>
#include <string>
#include <vector>

#include "ctrl3d/core/SteelActions.h"
#include "ctrl3d/core/SteelBracing.h"
#include "ctrl3d/core/SteelJoint.h"
#include "ctrl3d/core/Toolbox.h"

namespace ctrl3d::core {

// --- The beam on a wall -------------------------------------------------------------------------
struct WallPlate {
    ToolboxKind beamKind = ToolboxKind::IBeam;
    std::string beamSize = "300", grade = "S235";
    double shear = 60.0, pull = 0.0;       // kN down; along the beam, + off the wall
    // The fin and its bolts.
    std::string bolt = "M20", boltClass = "8.8";
    int bolts = 3;
    double p1 = 70.0, fin = 10.0, finWeld = 5.0, line = 60.0;   // mm; from the plate to the bolts
    // The anchored plate: two anchors side by side in 'rows', cast in with heads.
    double tp = 20.0, width = 220.0;
    int rows = 2;
    double pitch = 220.0, gauge = 140.0;   // mm between the rows and the two anchors
    std::string anchor = "M16", anchorClass = "8.8";
    double hef = 150.0, head = 0.0;        // mm; the head's diameter (0: 1.7 d)
    std::string concrete = "C25/30";
    bool cracked = true;
    double wall = 250.0;                   // mm thick
    double side = 0.0, below = 0.0;        // mm from the outer anchors to the wall's edges (0: far)
};
struct WallPlateCheck {
    double height = 0.0;                   // mm, of the plate
    double arm = 0.0, moment = 0.0;        // mm, kN·m on the anchors
    double pressed = 0.0;                  // mm, the pressed zone's height
    std::vector<double> pulls;             // kN on one anchor of each row, from the top
    double NRds = 0.0, NRdp = 0.0, NRdc = 0.0, NEd = 0.0, NEdg = 0.0;
    double VRds = 0.0, VRdcp = 0.0, VRdc = 0.0, VEd = 0.0;
    double useSteelN = 0.0, usePull = 0.0, useCone = 0.0, useSteelV = 0.0, usePry = 0.0, useEdge = 0.0, useBothSteel = 0.0, useBoth = 0.0;
    double plateMoment = 0.0, plateRd = 0.0, usePlate = 0.0;   // kN·m
    double usePress = 0.0;
    std::optional<FinPlateCheck> fin;
    double worst = 0.0;
    std::string decides;
    std::vector<std::string> notes;
};
std::optional<WallPlateCheck> checkWallPlate(const WallPlate& plate);
FinPlateJoint finOf(const WallPlate& plate);

// --- Stairs -------------------------------------------------------------------------------------
struct SteelStairs {
    double rise = 3000.0;                  // mm, floor to floor
    double width = 900.0;                  // mm between the stringers
    double going = 0.0;                    // mm of a step (0: the best by 2h + g = 630)
    int steps = 0;                         // risers (0: by the angle asked for)
    double angle = 38.0;                   // degrees asked for
    double landing = 1000.0;               // mm, a landing at the top on the same stringers
    ToolboxKind kind = ToolboxKind::Channel;
    std::string size = "180", grade = "S235";
    double barHeight = 30.0, barThick = 3.0, barPitch = 34.3;   // mm, the treads' grating
    double load = 3.0, point = 2.0;        // kN/m² on the plan, kN on one tread
    double limit = 300.0;
    // The railing.
    double railing = 1100.0;               // mm high
    double posts = 1200.0;                 // mm apart at most
    double push = 0.5;                     // kN/m on the handrail, characteristic
    ToolboxKind postKind = ToolboxKind::RoundTube;
    std::string postSize = "48.3 x 4", railSize = "42.4 x 3.2";
    double topArm = 45.0;                  // mm from its plates at the top to the middle of what carries it
    std::string concrete = "C25/30";       // under its foot
    bool publicUse = false;                // the way out of a building: gentler steps
    double gammaG = 1.35, gammaQ = 1.5;
};
struct StairsCheck {
    int steps = 0;
    double riser = 0.0, going = 0.0, stride = 0.0, angle = 0.0;   // mm, mm, 2h + g, degrees
    double run = 0.0, flight = 0.0;        // mm: the flight on the plan, along the slope
    double span = 0.0;                     // mm on the plan, with the landing
    double dead = 0.0;                     // kN/m of a stringer on the plan
    double my = 0.0, v = 0.0, n = 0.0;     // kN·m, kN, kN
    MemberCheck stringer;
    double sag = 0.0, useSag = 0.0;
    double treadUse = 0.0, treadSag = 0.0, treadSagUse = 0.0;
    int railPosts = 0;
    double postSpacing = 0.0, postMoment = 0.0, usePost = 0.0, postMove = 0.0, usePostMove = 0.0, useRail = 0.0;
    double postBolt = 0.0, usePostBolt = 0.0;   // kN on one of a post's two M12
    double reaction = 0.0;                 // kN, design, under one stringer
    // Its plates: two anchors in the floor and two bolts 8.8 at the top under each stringer.
    std::string fixing = "M12";
    double embedded = 70.0;                // mm
    double footShear = 0.0, footPull = 0.0, footConeRd = 0.0, useFoot = 0.0;   // kN on the two of them
    double topShear = 0.0, topPull = 0.0, useTop = 0.0;    // kN on the two, on one of them
    struct Rule {
        std::string name, limit;
        double value = 0.0;
        bool kept = true;
        std::string clause;
    };
    std::vector<Rule> rules;
    double worst = 0.0;
    std::string decides;
    std::vector<std::string> notes;
};
// Where the bolts of its plates at the top stand, by the floor's edge.
struct StairsHead {
    double inner = 0.0, outer = 0.0;       // mm from the middle: a stringer's plate
    double bolt = 0.0;                     // from the middle
    double high = 0.0, low = 0.0;          // the two bolts under the floor's top
    std::string size = "M12";
    double thick = 10.0;                   // of the stringers' plates
};
std::optional<StairsHead> stairsHead(const SteelStairs& stairs, const StairsCheck& check);
std::optional<StairsCheck> checkStairs(const SteelStairs& stairs);
std::optional<SteelStairs> designStairs(const SteelStairs& stairs);

// --- A platform ---------------------------------------------------------------------------------
struct SteelPlatform {
    double length = 6000.0, width = 3000.0, height = 3000.0;   // mm, to the top of the floor
    int bays = 1;                          // of the length, a pair of columns at each end of one
    double joists = 1000.0;                // mm apart at most
    ToolboxKind mainKind = ToolboxKind::IBeam, joistKind = ToolboxKind::IBeam, columnKind = ToolboxKind::WideBeamA;
    std::string main = "240", joist = "140", column = "120", grade = "S235";
    double floor = 0.40, load = 5.0, point = 4.0;   // kN/m², kN/m², kN
    double limit = 250.0;
    double gammaG = 1.35, gammaQ = 1.5;
    std::string bolt = "M16", boltClass = "8.8";
    bool braced = true;                    // crossed angles in one bay of each long side and at both ends
    std::string brace = "50 x 5";          // equal angles
    Earthquake quake;                      // where it stands (none: 0 g)
    double quakeLoad = 0.8;                // the share of its load that is there in one (EN 1998-1 4.2.4: ψ2 φ)
    std::optional<StairsHead> stairs;      // bolted to its last joist at the open end
    std::optional<ColumnBase> foot;        // its columns' bases, designed elsewhere, with their blocks (none: plain ones)
};
struct PlatformCheck {
    int joists = 0;                        // in one bay, with the end ones
    double pitch = 0.0;
    double joistMoment = 0.0, joistShear = 0.0, mainMoment = 0.0, mainShear = 0.0, columnForce = 0.0, sideForce = 0.0;
    MemberCheck joist, main, column;
    double joistSag = 0.0, mainSag = 0.0, useJoistSag = 0.0, useMainSag = 0.0;
    double floorHz = 0.0;                  // the joist's own frequency
    FinPlateJoint joistFin, mainFin;
    double useJoistFin = 99.0, useMainFin = 99.0;
    double endForce = 0.0, braceMore = 0.0;   // kN: sideways on each end, what the bracing adds to a column
    // An earthquake by lateral forces along each side and each end, held by the crosses alone.
    double quakeWeight = 0.0;              // kN
    double periodSide = 0.0, periodEnd = 0.0;      // s: along it, across it
    double quakeSide = 0.0, quakeEnd = 0.0;        // kN on one side, on one end, with its twist
    double quakeColumn = 0.0, quakeMore = 0.0, quakeLeast = 0.0;   // kN on a column: with it, what the crosses add, the least on it
    double quakeDrift = 0.0, useQuakeDrift = 0.0;  // mm at the floor
    double braceTall = 0.0;                // mm between the diagonals' ends
    HallBracing bracing;                   // as what its bars are checked and modelled
    BracingBar sideBrace, endBrace;
    double mass = 0.0;
    double worst = 0.0;
    std::string decides;
    std::vector<std::string> notes;
};
// How far its last joists stand from the columns' axes.
double platformBeside(const SteelPlatform& platform, const PlatformCheck& check);
std::optional<PlatformCheck> checkPlatform(const SteelPlatform& platform);
std::optional<SteelPlatform> designPlatform(const SteelPlatform& platform);

}  // namespace ctrl3d::core
