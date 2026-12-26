#pragma once

// A whole hall: its portal frames, purlins and rails, wind bracing, each checked with the forces the
// others give it, and all of it as solids in one assembly.

#include <optional>
#include <string>
#include <vector>

#include "ctrl3d/core/SteelAnnex.h"
#include "ctrl3d/core/SteelBarrier.h"
#include "ctrl3d/core/SteelBracing.h"
#include "ctrl3d/core/SteelCladding.h"
#include "ctrl3d/core/SteelFrame.h"
#include "ctrl3d/core/SteelFire.h"
#include "ctrl3d/core/SteelFloor.h"
#include "ctrl3d/core/SteelFooting.h"
#include "ctrl3d/core/SteelGable.h"
#include "ctrl3d/core/SteelJointModel.h"
#include "ctrl3d/core/SteelMezzanine.h"
#include "ctrl3d/core/SteelOpening.h"
#include "ctrl3d/core/SteelPurlin.h"
#include "ctrl3d/core/SteelSag.h"

namespace ctrl3d::core {

struct SteelHall {
    PortalFrame frame;
    Purlin purlin, rail;         // what the frame does not say of them: section, cladding, cleat
    double railPitch = 1500.0;   // mm between the rails at most
    HallBracing bracing;
    int gablePosts = 2;          // in each gable, even (0: none)
    GablePost post;              // their section and their heads
    FlyBrace fly;                // of the rafters from the purlins and of the columns from the rails
    HallOpenings openings;       // gates, doors and windows
    bool foundations = true;     // blocks under the columns and the gables' posts
    double soil = 200.0, footingDepth = 1000.0;   // kN/m², mm
    bool tied = true;            // ties in the floor take the columns' thrust
    FloorSlab floor;
    double gravel = 200.0;       // mm under the floor
    EdgeStrip edge;              // frost-free under the slab's edges, from block to block
    bool gutters = true;         // along both eaves, with their downpipes
    double rain = 0.03;          // l/(s·m²)
    int downpipes = 0;           // on each side (0: found)
    FireDesign fire;             // how long it stands in a fire, by what protection
    bool fireAll = true;         // the purlins and rails too: they hold the frames sideways
    bool fasteners = true;       // the purlins' and bracing's bolts in the model too
    bool sheets = false;         // the sheets or panels on roof and walls in the model
    HallCladding cladding;       // what they are, and the daylight in the roof
    SteelAnnex annex;            // along one of the side walls
    HallMezzanine mezzanine;     // a floor in it, from the back gable on
    bool barriers = true;        // before the gables' posts and the gates' jambs, where a vehicle may come
    double barrierSpeed = 5.0;   // km/h
};
// The hall with what its parts have to know of one another put in: the spans, the slope, the wind,
// the frame's forces on the bracing.
SteelHall hallTogether(const SteelHall& hall, const PortalCheck* frame = nullptr);
// A bollard by its axis on the ground plan: across the hall from the left columns, along it from the back frame.
struct BarrierPlace {
    double x = 0.0, z = 0.0;
};
struct HallCheck {
    PortalCheck frame;
    PortalJoints joints;
    PurlinCheck purlin, rail;
    std::optional<SagCheck> sagRoof, sagWall, sagAnnex;   // the sag rods; the walls' with the gables'
    BracingCheck bracing;
    std::vector<double> railsAt;  // mm over the base
    std::vector<double> railsRight;  // of the right wall: more of them on a roof of one slope
    std::vector<int> railHolds, holdsRight;   // those of them with a fly brace to the column's inside flange
    // The gable's posts of the left half (of a roof of one slope: all), from the hall's corner, as each is
    // checked. More aisles have the same each.
    std::vector<GablePost> posts;
    GablePostCheck post;          // the decisive one's, with the base they all get
    std::optional<PurlinCheck> gableRail;   // where the posts stand wider apart than the frames
    double gableSpan = 0.0;       // mm, the widest between them
    FlyCheck flyRafter, flyColumn;
    double purlinHigh = 0.0, purlinLeast = 0.0;     // mm, their height for the sheets to pass over the columns' ends
    double usePurlinFly = 0.0;    // the purlin with what the braces add
    std::vector<HallOpening> openings;      // as they lie between the rails
    std::vector<OpeningCheck> openingChecks;
    std::string openingRefuses;   // why one has no place
    std::optional<Footing> columnFooting, postFooting, innerFooting;   // the last one between two aisles
    FootingCheck columnBlock, postBlock, innerBlock;
    std::optional<AnnexCheck> annex;
    SteelAnnex annexAs;           // as it lands between the wall's rails
    std::vector<double> annexRails;          // of its own wall
    std::optional<HallOpening> annexGate;
    std::optional<OpeningCheck> annexGateCheck;
    std::optional<RoofDrainCheck> annexDrain;
    std::optional<FlyCheck> flyAnnex;
    double useGap = 0.0;          // of the hall's columns across the wall's crosses' gap at the lean-to's strut
    std::optional<MezzanineCheck> mezzanine;
    std::optional<Barrier> barrierAs;         // the bollards, all alike
    std::optional<BarrierCheck> barrier;
    std::vector<BarrierPlace> barriers;
    std::optional<RoofDrainCheck> drain;
    std::optional<ValleyDrainCheck> valley;  // between two aisles
    std::optional<FloorCheck> floor;
    std::optional<FloorTie> tie;            // from column to column in every frame
    std::optional<FloorLoop> loop;          // round the foot of a gable's post
    std::optional<FloorHold> hold;          // the braced columns' feet along the hall
    std::optional<EdgeCheck> edge;
    std::vector<FireCheck> fire;            // of each kind of bar
    std::optional<PanelCheck> roofPanel, wallPanel;   // of sandwich panels
    double usePanelWeight = 0.0;            // theirs against the cladding's as given
    RoofLights lights;
    double fireLoads = 0.0;                 // ηfi, as given or as found
    double fireArea = 0.0;                  // m² to protect
    SteelHall together;           // the hall as it was checked: what its parts give one another
    int rounds = 0;               // until frames and bracing agreed
    double steel = 0.0;           // kg, of the bars
    double worst = 0.0;
    std::string decides;
};
// The rafter's underside over the base at x from the left column's axis, mm, its haunch with it, and
// how far the haunches reach (from the left, and back from the ridge).
double rafterUnderside(const PortalFrame& frame, double x);
// What stands in a gable from the left to the right, columns and posts, by its axis across the hall.
struct GableLine {
    double x = 0.0;
    int post = -1;                // of HallCheck::posts; -1: a column
};
std::vector<GableLine> gableLines(const SteelHall& hall, const HallCheck& check);
// The heights of the gable's rails between two of its posts (cell 0 is by the left column): the walls'
// ones and over them as many as fit under both posts' heads.
std::vector<double> gableRows(const SteelHall& hall, const HallCheck& check, int cell);
// The floor in the hall as 'check' has found that so far; and its sections by themselves.
std::optional<MezzanineCheck> checkMezzanine(const SteelHall& hall, const HallCheck& check);
std::optional<HallMezzanine> designMezzanine(const HallMezzanine& mezzanine);
std::optional<HallCheck> checkHall(const SteelHall& hall);
std::optional<SteelHall> designHall(const SteelHall& hall);

// The frame alone, or the whole hall.
std::optional<JointModel> portalModel(const PortalFrame& frame, std::string* error = nullptr);
std::optional<JointModel> hallModel(const SteelHall& hall, std::string* error = nullptr);

}  // namespace ctrl3d::core
