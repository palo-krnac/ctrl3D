#pragma once

// A lean-to or an open canopy along a hall's side wall: rafters falling away from the hall's columns onto
// columns of their own, both ends hinged, so the hall holds it upright across. Snow drifting against the
// hall (EN 1991-1-3 5.3.6), the wind on it (EN 1991-1-4 7.2.4 closed, 7.3 open), its rafters and columns
// (EN 1993-1-1), their joints (EN 1993-1-8), its share of the bracing and what the hall's frames take.

#include <optional>
#include <string>
#include <vector>

#include "ctrl3d/core/SteelBracing.h"
#include "ctrl3d/core/SteelFooting.h"
#include "ctrl3d/core/SteelGable.h"
#include "ctrl3d/core/SteelPurlin.h"

namespace ctrl3d::core {

struct SteelAnnex {
    int where = 0;               // 0 none, 1 along the left wall, 2 along the right one
    bool closed = false;         // with walls of its own; else a canopy
    double width = 5000.0;       // mm, from the hall's column axis to its own
    double height = 4200.0;      // mm, its roof's axis at the hall's columns; it lands between two of the wall's rails
    double slope = 6.0;          // degrees, falling away from the hall
    ToolboxKind rafterKind = ToolboxKind::IBeam, columnKind = ToolboxKind::WideBeamA;
    std::string rafterSize = "200", columnSize = "140", grade = "S235";
    double gateWidth = 3000.0, gateHeight = 2800.0;   // mm, in its long wall (no width: none)
    int gateBay = 3;             // from the front
    double own() const { return height - width * tanOf(); }   // mm, its roof's axis over its own columns
    double tanOf() const;
};
// What it stands beside and what lies on it.
struct AnnexSite {
    PortalFrame frame;           // the hall's: actions, bays, height
    Purlin purlin;               // as on the hall's roof: its section, cladding
    HallBracing bracing;         // the crosses' sections, the braced bays
    double wall = 0.25;          // kN/m² of its own walls
    double beyond = 230.0;       // mm from the hall's column flange out to the wall's outer face
    double soil = 200.0, depth = 1000.0;   // of its blocks
    double railPitch = 1500.0;
    bool tied = false;           // the floor holds their feet
};
struct AnnexCheck {
    SnowDrift drift;
    double pitch = 0.0;          // mm between its purlins
    int purlins = 0;             // on its slope
    int sagRods = 0;             // in each of their spans
    PurlinCheck purlin;
    double qp = 0.0, down = 0.0, up = 0.0;       // kN/m², net coefficients on the roof
    double M = 0.0, V = 0.0, lift = 0.0;         // of a rafter, kN·m, kN down, kN up, design
    MemberCheck pressed, lifted;                 // the rafter
    std::vector<int> flyAt;                      // the purlins with fly braces to a deep rafter's lower flange, which the wind presses
    double sag = 0.0, useSag = 0.0;
    double N = 0.0, bent = 0.0;                  // a column, kN, kN·m
    MemberCheck column;
    EndPlateJoint joint;                         // on the hall's column
    double useJoint = 99.0, useHead = 99.0;      // and the column's head under the rafter
    std::string headBolt = "M16";
    ColumnBase base;
    double useBase = 99.0;
    std::optional<Footing> footing;
    FootingCheck block;
    double along = 0.0;                          // kN on its bracing, design, at one braced bay
    int panels = 1;                              // of crosses, from the hall to its columns
    BracingBar roofBar, wallBar;
    // In its end walls studs on the floor, their heads on the end rafters: from its columns' axis.
    std::vector<double> studsAt;
    GablePost stud;
    GablePostCheck studCheck;
    double useStuds = 0.0;
    SideRoof onHall;                             // what the hall's columns take
    double steel = 0.0;                          // kg
    double worst = 0.0;
    std::string decides, refuses;
};
std::optional<AnnexCheck> checkAnnex(const SteelAnnex& annex, const AnnexSite& site);
std::optional<SteelAnnex> designAnnex(const SteelAnnex& annex, const AnnexSite& site);

}  // namespace ctrl3d::core
