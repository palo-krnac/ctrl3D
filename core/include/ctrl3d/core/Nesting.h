#pragma once

#include <cstddef>
#include <string>
#include <vector>

#include "ctrl3d/core/SheetMetal.h"

// Nesting flat parts on stock sheets for a laser, a plasma or a water jet: true shapes, turned as
// allowed, a gap between parts and a margin to the sheet's edge, small parts set into the holes of
// big ones, as few sheets as can be and the last one used from its left end, so that what is left
// of it is one piece.
namespace ctrl3d::core {

struct NestPart {
    std::string name;
    FlatDrawing drawing;  // outlines[0] the outer one, the rest cut out of it
    int quantity = 1;
    bool rotate = true;   // may be turned (by the job's step)
    bool mirror = false;  // may be laid face down (only where both faces are alike)
};

struct NestStock {
    std::string name;
    double width = 3000.0, height = 1500.0;  // mm; x along the width
    int count = 0;                           // how many there are; 0: as many as needed
};

struct NestSettings {
    double gap = 5.0;     // between parts, mm (kerf and bridge: plasma 5-10, laser 2-5)
    double margin = 10.0; // from the sheet's edge to a part
    // Turns tried: 1 (as drawn), 2 (and upside down), 4 (every quarter turn) or more (that many steps).
    int turns = 4;
    double cell = 0.0;     // mm of the grid the shapes are compared on; 0: by the sheet's size
    double seconds = 2.0;  // how long to look for a better order
};

// Where one copy of a part lies: turned by 'angle' degrees about its own origin (mirrored in x
// first, when 'mirrored'), then moved by x, y.
struct NestPlacement {
    std::size_t part = 0;
    double x = 0.0, y = 0.0;
    double angle = 0.0;
    bool mirrored = false;
};

struct NestedSheet {
    std::size_t stock = 0;
    std::vector<NestPlacement> placements;
    double partArea = 0.0;     // mm2 of the parts on it
    double utilisation = 0.0;  // partArea over the sheet's area
    double usedLength = 0.0;   // from the left edge to past the last part (with the gap): the rest is a remnant
};

struct NestResult {
    std::vector<NestedSheet> sheets;
    // Copies that fit on no sheet: their parts, one entry a copy.
    std::vector<std::size_t> unplaced;
    double cutLength = 0.0;  // mm, every outline of every copy placed
    int pierces = 0;         // one for every outline cut
    double utilisation = 0.0;  // all parts over all sheets used
};

NestResult nest(const std::vector<NestPart>& parts, const std::vector<NestStock>& stock, const NestSettings& settings);

// A part's drawing where a placement puts it on the sheet.
FlatDrawing placedDrawing(const NestPart& part, const NestPlacement& placement);

// The length of an outline, arcs as arcs.
double perimeter(const Loop& loop);

}  // namespace ctrl3d::core
