#pragma once

// What a hall and a platform are braced with; for the sources of core alone (SteelHallModel.cpp).

#include <string>
#include <vector>

#include "JointParts.h"
#include "ctrl3d/core/SteelBracing.h"
#include "ctrl3d/core/SteelFloor.h"

namespace ctrl3d::core {

// Crossed angles in a plane between two frames: 'from' the point of the first frame's plane where a
// is 0, 'e' the way a runs, n off the plane; the cells between each two of 'nodes'.
struct BracePlane {
    parts::Vec from, e, n;
    double web = 0.0;      // of the frames' members, thick
    double spacing = 0.0;
    double clear = 0.0;    // from the middle of the web, where the bars may begin (0: 15 off the web)
};
bool crossBraces(JointModel& model, const HallBracing& bracing, const BracingBar& bar, bool roof, const BracePlane& plane, const std::vector<double>& nodes, bool fasteners, const std::vector<Transform>& places, std::string* error);

// --- The floor, its bars and the gutters (SteelFloorModel.cpp) ---
// Where the hall stands on its floor: the slab's edges and what comes up through it.
struct FloorGround {
    double span = 0.0;                                  // mm, all aisles together
    std::vector<double> frames;                         // along the hall
    std::vector<double> inner;                          // across it: the rows of columns between two aisles
    std::vector<double> mezzanineAcross, mezzanineAlong;  // the axes of the columns of a floor in the hall
    double annex = 0.0;                                 // the row of a lean-to's columns, outside of it (0: none)
    std::optional<Footing> between;                     // what those stand on
    double length() const { return frames.back(); }
    double x0 = 0.0, x1 = 0.0, z0 = 0.0, z1 = 0.0;      // mm, the slab
    std::vector<double> posts;                          // across the hall, of a gable; empty: none
    double postsOff = 0.0;                              // of their middle past the gable's frame
};
// The slab with room for the blocks and the grout of the hall's parts.
JointPart floorSlab(const JointModel& hall, const FloorSlab& floor, const FloorGround& ground);
// Its plan with the joints and the ties.
JointModel floorPlan(const std::string& name, const FloorSlab& floor, const FloorCheck& check, const FloorGround& ground, const std::optional<Footing>& column, const std::optional<Footing>& post, const std::optional<FloorTie>& tie, const std::optional<FloorLoop>& loop);
// 'far': only up to another hall's blocks and strip at 'x1', for a lean-to.
// The frost strip under the slab's edges, in pieces from block to block; as long as each is.
struct StripPiece {
    double length = 0.0;
    JointPart part;
};
std::vector<StripPiece> edgeStrips(const EdgeStrip& strip, const EdgeCheck& check, const FloorSlab& floor, const FloorGround& ground, const Footing& column, const std::optional<Footing>& post, const Footing* far = nullptr);
// The bars of one of them, between the faces of its blocks.
JointModel stripPlan(const std::string& name, const EdgeStrip& strip, const EdgeCheck& check, double length);
// One block's bars, by themselves in their outline.
JointModel blockPlan(const std::string& name, const Footing& footing, const FootingCheck& check, double deep, const JointPart* anchor);
// Where its pipes end over the ground; how much further than 'wallX' their clips are held.
struct GutterRoom {
    double ground = 0.0, reach = 0.0, below = 1e9;       // and their highest clips
};
// Along the eaves of the left half; 'halves' is where that stands. The sheets' lower edge is at
// (edgeX, edgeY), the wall outside at wallX; the gutter from 'from' on, 'wide' long.
void placeGutters(JointModel& model, const RoofDrainCheck& drain, const std::vector<double>& frames, double edgeX, double edgeY, double wallX, double from, double wide, const std::vector<Transform>& halves, const std::string& mark = {}, const GutterRoom& room = {});
// The box gutter over the columns between two aisles, its bottom at 'bottom', and its pipes; 'rows' is where it stands across the hall.
void placeValley(JointModel& model, const ValleyDrainCheck& drain, const std::vector<double>& frames, double wideBox, double deep, double bottom, double pipeX, double pipeZ, double from, double wide, const std::vector<double>& rows);

}  // namespace ctrl3d::core
