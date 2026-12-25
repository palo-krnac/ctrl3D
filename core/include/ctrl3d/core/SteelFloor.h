#pragma once

// What stands round the steel of a hall: the rain off its roof (EN 12056-3), the floor's slab under a
// truck's wheels, the ties in it that hold the columns' feet together, and the bars in the blocks
// (EN 1992-1-1).

#include <array>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "ctrl3d/core/SteelFooting.h"

namespace ctrl3d::core {

// --- The rain -------------------------------------------------------------------------------------
struct RoofDrain {
    double width = 9.0;                 // m, of the roof from its gutter to the ridge, on the plan
    std::vector<double> frames;         // m along the gutter: where a downpipe may stand
    double from = 0.0, to = 36.0;       // m, the gutter's ends
    double rain = 0.03;                 // l/(s·m²)
    int pipes = 0;                      // on each side; 0: as few as do with middling sizes
};
struct RoofDrainCheck {
    int gutter = 333;                   // half round, by the width of its sheet (EN 612)
    double across = 153.0;              // mm, its diameter
    int pipe = 100;                     // mm
    std::vector<int> at;                // the frames the downpipes stand at
    double run = 0.0;                   // m, the longest way of the water to an outlet
    double gutterFlow = 0.0, gutterRd = 0.0, pipeFlow = 0.0, pipeRd = 0.0;   // l/s
    double lengthFactor = 1.0;
    double funnel = 0.0;                // mm, the outlet's top: twice the pipe's section
    double worst = 0.0;
};
// Half round gutters of EN 612: the sheet's width and the diameter.
const std::vector<std::pair<int, double>>& halfRoundGutters();
std::optional<RoofDrainCheck> designRoofDrain(const RoofDrain& drain);

// The box gutter in the valley between two roofs, 'wide' at its bottom and 'deep', drained through
// pipes that go down beside the columns between them (EN 12056-3 5.2, 5.3).
struct ValleyDrain {
    double width = 18.0;                // m, of the roofs that run into it, on the plan
    std::vector<double> frames;         // m along it
    double rain = 0.03;                 // l/(s·m²)
    double wide = 400.0, deep = 120.0;  // mm
};
struct ValleyDrainCheck {
    int pipe = 150;                     // mm
    std::vector<int> at;                // the frames the downpipes stand at
    double run = 0.0, gutterFlow = 0.0, gutterRd = 0.0, pipeFlow = 0.0, pipeRd = 0.0;   // m, l/s
    double worst = 0.0;
};
std::optional<ValleyDrainCheck> designValleyDrain(const ValleyDrain& drain);

// --- The floor -----------------------------------------------------------------------------------
struct FloorSlab {
    bool on = true;
    double thickness = 200.0;           // mm
    int truck = 1;                      // the class of forklift, FL1 to FL6 (EN 1991-1-1 Tab. 6.5); 0: none
    double ground = 50.0;               // MN/m³, the bedding under it
    std::string concrete = "C25/30";
    double wheelLoad() const;           // kN, design, with its impact
};
struct FloorCheck {
    double wheel = 0.0;                 // kN, design, with its impact
    double stiffness = 0.0;             // mm, the radius of relative stiffness
    double inside = 0.0, edge = 0.0, fctd = 0.0;   // N/mm²: under the wheel in the field, at a joint, what it takes
    int bar = 8, pitch = 150;           // mm, the mesh near its top
    double steel = 0.0, given = 0.0;    // mm²/m against its shrinking between the joints
    int across = 3, along = 6;          // fields
    double jointDepth = 0.0;            // mm, sawn
    double worst = 0.0;
    std::string decides;
};
std::optional<FloorCheck> checkFloor(const FloorSlab& floor, double span, double spacing, int bays);

// --- The ties -------------------------------------------------------------------------------------
struct FloorTie {
    double force = 0.0;                 // kN, design
    int bars = 2, d = 12;
    double stress = 0.0;                // N/mm²
    double anchorage = 0.0, room = 0.0; // mm: what a bar needs past the anchors' middle, what the block has
    double lap = 0.0;                   // mm, where two bars meet
    double stretch = 0.0;               // mm in service, over its whole length
    double use = 0.0;
};
// Right through from column to column, 'length' mm between them, each end hooked in its block; its bars
// 'sides' mm from the block's middle at most.
std::optional<FloorTie> designTie(double force, double length, double room, const std::string& concrete);
// A loop round the anchors of a gable's post, its two legs that far into the slab.
struct FloorLoop {
    int d = 12;
    double leg = 0.0, stress = 0.0, use = 0.0;
};
std::optional<FloorLoop> designLoop(double force, const std::string& concrete);

// --- The bars of a block -------------------------------------------------------------------------
// The braced columns' feet pushed along the hall by the walls' diagonals: the slab takes it from the
// blocks standing in it, and gives it to the ground by its weight.
struct FloorHold {
    double force = 0.0;                 // kN, design, at one foot
    double bearing = 0.0, bearingRd = 0.0;      // N/mm², of the block's side on the slab
    double mesh = 0.0, meshRd = 0.0;    // kN/m through a sawn joint
    double all = 0.0, rubs = 0.0;       // kN: the bracing's and the gable posts' together, the slab's friction
    double use = 0.0;
};
// 'side' and 'high' are the block's in the slab, mm; 'posts' kN of all the gable posts' feet.
std::optional<FloorHold> checkHold(const FloorSlab& floor, const FloorCheck& check, double force, int feet, double posts, double side, double high, double span, double length);

// The frost strip round the slab from block to block: it keeps the frost out from under the floor and
// carries a truck in the gate from one block to the other.
struct EdgeStrip {
    bool on = true;
    double width = 300.0;               // mm
};
struct EdgeCheck {
    double height = 830.0;              // mm, from the slab's underside to the blocks'
    double longest = 0.0;               // mm between two blocks
    double wheel = 0.0;                 // kN, design, in a gate (0: none)
    double moment = 0.0, shear = 0.0;   // kN·m, kN
    int bars = 2, d = 12;               // at the bottom and at the top each
    double steel = 0.0, given = 0.0;    // mm², at the bottom
    double momentRd = 0.0;
    double shearRd = 0.0;               // kN, what decides of concrete alone and its links
    int link = 8, pitch = 300;          // mm, its hoops
    int sides = 0;                      // bars 10 on each side between them
    double pressure = 0.0;              // kN/m², of its own and the slab's edge
    double anchorage = 0.0;             // mm, the bars into the blocks
    double use = 0.0;
};
std::optional<EdgeCheck> checkEdge(const EdgeStrip& strip, const FloorSlab& floor, double height, double longest, double gate, double soil);

enum class BarShape { Straight, Hooked, U, Hoop };
struct Rebar {
    BarShape shape = BarShape::Straight;
    int d = 12;
    double a = 0.0, b = 0.0;            // mm, over all: its length, its legs
    std::vector<std::array<double, 12>> places;   // rows of a transform: its own plane is x along a, y along b
    double cut() const;                 // mm, along its middle, a hoop's hooks with it
    double mass() const;                // kg, of all of them
    std::string name() const;           // "Bar 16 U-shaped 2200 x 880"
};
// Bent round this, to its middle (Table 8.1N).
double bendRadius(int d);
// In the block's own coordinates: X along the frame, Y up from its top, Z across.
// 'deep': how far under its top the ties run (0: none).
// Of a strip's piece this long between its blocks: x along it from its middle, y up from its top.
std::vector<Rebar> stripBars(const EdgeStrip& strip, const EdgeCheck& check, double piece);
std::vector<Rebar> blockBars(const Footing& footing, const FootingCheck& check, double deep);

}  // namespace ctrl3d::core
