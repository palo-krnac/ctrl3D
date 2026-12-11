#pragma once

#include <array>
#include <optional>
#include <string>
#include <vector>

#include "ctrl3d/core/Sketch.h"

namespace ctrl3d::core {

// How a sheet is made and how it unfolds.
struct SheetParams {
    double thickness = 2.0;  // mm
    double radius = 2.0;     // inside radius of every bend, mm
    // Where through the thickness the sheet keeps its length when it is
    // bent: 0 at the inside of the bend, 1 at the outside. About 0.44 for
    // steel bent in a press brake.
    double kFactor = 0.44;
    // The sketched line is one face of the sheet; the thickness goes to its
    // left, seen along the line from its start, or to its right when flipped.
    bool flip = false;
};

// One bend of a sheet, as it lies in the unfolded sheet.
struct SheetBend {
    double angle = 0.0;     // degrees the sheet turns by, positive to the left
    double position = 0.0;  // of the middle of the bend, mm from the start of the flat sheet
    double allowance = 0.0; // length of sheet the bend takes up, mm
    double radius = 0.0;    // inside, mm
    // A part of an arc drawn in the sketch: sheet rolled to that radius, which has no bend
    // line of its own in the flat drawing.
    bool rolled = false;
};

// One straight piece of a bent sheet, between its bends.
struct SheetPiece {
    Point2 from;       // where it starts on the sketched face, after the bend before it
    Point2 direction;  // unit; the thickness is to its left
    double length = 0.0;     // of the flat part, mm
    double flatStart = 0.0;  // where it starts in the unfolded sheet, mm
};

// The cross-section of a sheet bent along a sketched chain of straight lines.
struct SheetSection {
    // The outline of the section: the sketched side, the other side one
    // thickness away, every corner rounded. Counter-clockwise.
    Loop outline;
    double flatLength = 0.0;  // of the sheet rolled out, mm
    std::vector<SheetBend> bends;
    std::vector<SheetPiece> pieces;
    // The flat sheet as a strip: it starts where the sketched line starts,
    // runs along its first piece and is one thickness wide to 'side'.
    Point2 start;
    Point2 along;  // unit
    Point2 side;   // unit, towards the thickness
    double radius = 0.0;  // inside every bend
};

// The section of a sheet whose one face follows 'path'. Its sharp corners are bent with the
// radius of 'params'; an arc drawn in it is sheet rolled to that arc. Nothing, with 'error'
// set, when the path is closed or a piece is too short for the bends at its ends.
std::optional<SheetSection> sheetSection(const Path& path, const SheetParams& params,
                                         std::string* error = nullptr);

// The K-factor that gives a 90 degree bend of inside radius 'radius' in sheet 'thickness'
// thick the bend deduction a workshop measured: by how much the flat sheet is shorter than
// the two outside lengths of the bent piece added together. Nothing when the numbers give a
// neutral layer outside the sheet (a K-factor below 0 or above 1).
std::optional<double> kFactorFromDeduction(double thickness, double radius, double deduction);
// And back: the bend deduction at 90 degrees that a K-factor gives.
double deductionFromKFactor(double thickness, double radius, double kFactor);

// A flat drawing for cutting: closed outlines and the lines to bend along.
struct FlatDrawing {
    // The outer outline first, then what is cut out of the sheet.
    std::vector<Loop> outlines;
    std::vector<std::array<Point2, 2>> bendLines;
    // What the press-brake operator needs to know of each bend line, in the
    // same order: the angle, the inside radius, and whether the sheet bends
    // up towards whoever looks at the drawing, or down, away from them.
    struct Bend {
        double angle = 0.0;
        double radius = 0.0;
        bool up = true;
        // A further piece of the bend listed before it: one bend that a slot
        // cuts in two has two lines.
        bool part = false;
    };
    std::vector<Bend> bends;
    // How many bends there are, pieces of one bend counted once.
    std::size_t bendCount() const {
        std::size_t count = bendLines.size();
        for (std::size_t i = 0; i < bends.size() && i < bendLines.size(); ++i) {
            count -= bends[i].part ? 1 : 0;
        }
        return count;
    }
    // True when strips of the flat sheet lie over each other: it cannot be
    // cut from one piece as drawn.
    bool overlapping = false;
    // True when the flat sheet has less material than the body it was unfolded from: a part of
    // the body is not sheet of this thickness (a boss, a block beside the sheet) and is not in it.
    bool partial = false;
    // How much of the flat sheet (an area) was left out where an opening goes through the sheet
    // at a slant: there the opening is drawn as far as it reaches on both faces of the sheet, so
    // that a beam square to the sheet clears it. The bent body has half a thickness of it more.
    double slanted = 0.0;
    // Slits to cut in the flat sheet, each a straight line from the outline
    // inwards: where a wall set into the plate ends beside sheet that stays
    // flat or bends another way, the two must be parted before bending.
    std::vector<std::array<Point2, 2>> rips;
    // Outlines of what is pressed into the sheet (Form features): the flat
    // sheet is whole there, they only say where the tool goes.
    std::vector<Loop> forms;
    // Cuts a pressed shape needs before the tool comes: the open side of a
    // louver, the two long sides of a bridge. Straight lines inside the sheet.
    std::vector<std::array<Point2, 2>> formCuts;
    // Cuts of the bent part that could not be laid out flat: they cross a
    // bend or are not cut square through a flat face.
    int missed = 0;
    // Cuts that run into each other: one opening, drawn as the loops that were cut unless the
    // body itself can be unfolded, which shows its one outline.
    int joined = 0;
};

// The unfolded sheet of a section 'width' wide: a rectangle, the flat length
// along x and the width along y, with a bend line across it at every bend.
FlatDrawing flatDrawing(const SheetSection& section, double width);

// A wall bent up from a straight edge of a flat plate.
// The most a wall can be bent by, in degrees: past 180 it curls on round (a rolled edge, a teardrop).
inline constexpr double kMostWallAngle = 330.0;

struct EdgeFlangeParams {
    double thickness = 2.0;
    double radius = 2.0;   // inside radius of the bend
    double kFactor = 0.44;
    // Of the wall, measured the way it is on a drawing: from where the
    // outside of the plate and the outside of the wall would meet in a sharp
    // corner, to the wall's free end.
    double height = 20.0;
    // Degrees the wall is bent up by, above 0 and up to kMostWallAngle. At 180
    // it is a hem: the sheet folded back onto itself, 'radius' being half the gap
    // left between the two layers, and 'height' the length of the fold from
    // its rounded edge to its end. Past 180 the sheet curls on round its bend:
    // 'height' is measured the same way, and at radius + thickness or less
    // nothing straight follows the bend (a rolled edge).
    double angle = 90.0;
    // A teardrop hem (angle past 180) whose straight end is as long as brings it back down to
    // the sheet, kTeardropGap short of touching it: 'height' is not asked then.
    bool toSheet = false;
};

inline constexpr double kTeardropGap = 0.1;

struct EdgeFlangeSection {
    // The bend and the wall seen along the edge, counter-clockwise: x runs
    // out of the plate, away from its edge at x = 0; y runs across the
    // sheet, the plate lying between y = -thickness and y = 0, and the wall
    // rises towards +y.
    Loop outline;
    double allowance = 0.0;  // length of sheet the bend takes up
    double flat = 0.0;       // length of the straight part of the wall
};

// Nothing, with 'error' set, when the wall is too low for its bend or the
// angle is out of range.
std::optional<EdgeFlangeSection> edgeFlangeSection(const EdgeFlangeParams& params, std::string* error = nullptr);

// The straight side of a plate's outline that a wall stands on: the side
// whose ends are nearest 'a' and 'b' (in either order). Its index (the side
// joins points[index] to the next), or nothing when no straight side is near.
std::optional<std::size_t> plateEdge(const Loop& outer, const Point2& a, const Point2& b);

// The unit direction out of the plate, square to that side.
Point2 plateEdgeOutward(const Loop& outer, std::size_t index);

// Unfolds a wall onto the flat plate: the side 'index' of the outline is
// moved out by 'width' (the bend allowance and the straight wall), and the
// line to bend along is added to 'drawing' when one is given.
void addFlatFlange(Loop& outer, std::size_t index, double width, double allowance, FlatDrawing* drawing = nullptr);

// The straight side of an outline that both 'a' and 'b' lie on, between its
// ends: where a strip with that foot can be added. Nothing when they are on
// different sides, as when another strip already took part of the stretch.
std::optional<std::size_t> sideHolding(const Loop& outer, const Point2& a, const Point2& b);

// Leaves of each bend line only what lies on the sheet: where an opening or a notch of the
// outline crosses a bend, its line stops there and goes on beyond it as a further piece.
void clipBendLines(FlatDrawing& drawing);

// The same for a strip that takes only a part of the side, or stands on the
// end of a wall already unfolded: 'a' and 'b' are the ends of its foot on
// the side 'index' and 'out' the unit direction it is laid out in.
void addFlatStrip(Loop& outer, std::size_t index, Point2 a, Point2 b, const Point2& out, double width,
                  double allowance, FlatDrawing* drawing = nullptr, double mitreA = 0.0, double mitreB = 0.0,
                  double inset = 0.0, double reliefA = 0.0, double reliefB = 0.0);

}  // namespace ctrl3d::core
