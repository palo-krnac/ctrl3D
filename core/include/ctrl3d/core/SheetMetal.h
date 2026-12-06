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
};

// The section of a sheet whose one face follows 'path'. Nothing, with 'error'
// set, when the path is closed, has an arc, or a piece is too short for the
// bends at its ends.
std::optional<SheetSection> sheetSection(const Path& path, const SheetParams& params,
                                         std::string* error = nullptr);

// A flat drawing for cutting: closed outlines and the lines to bend along.
struct FlatDrawing {
    // The outer outline first, then what is cut out of the sheet.
    std::vector<Loop> outlines;
    std::vector<std::array<Point2, 2>> bendLines;
    // Cuts of the bent part that could not be laid out flat: they cross a
    // bend or are not cut square through a flat face.
    int missed = 0;
};

// The unfolded sheet of a section 'width' wide: a rectangle, the flat length
// along x and the width along y, with a bend line across it at every bend.
FlatDrawing flatDrawing(const SheetSection& section, double width);

}  // namespace ctrl3d::core
