#pragma once

// NC files for steel: a straight piece of a profile or a plate, its holes and its contours, as the
// saw and drill lines and plate cutters read them (DSTV "Standard description for steel structure
// pieces for the numerical controls", files *.nc1).
//
// A piece lies along x from its left end; y runs up its web from the bottom. Its faces: v the front
// (web), o the top flange seen from above, u the bottom one, h the back; on o and u y runs from the
// front edge to the back one. A plate has v alone.

#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "ctrl3d/core/Sketch.h"
#include "ctrl3d/core/Toolbox.h"

namespace ctrl3d::core {

struct NcHole {
    char face = 'v';
    double x = 0.0, y = 0.0, d = 0.0;
};
struct NcPoint {
    double x = 0.0, y = 0.0;
    double r = 0.0;                  // of the arc from here to the next point: + bulging out, - cut in; 0 straight
};
struct NcContour {
    char face = 'v';
    bool inner = false;              // an opening
    std::vector<NcPoint> points;     // closed: the last joins the first
};
struct NcPiece {
    std::string order, drawing, name, grade = "S235", remark;
    int quantity = 1;
    std::string profile;             // "IPE300", "PL10"
    std::string code = "B";          // I, U, L, M (rectangular tube), RO, RU, B (plate)
    double length = 0.0, height = 0.0, width = 0.0, flange = 0.0, web = 0.0, radius = 0.0;  // mm
    double mass = 0.0, surface = 0.0;    // kg/m and m²/m (a plate: kg/m² and m²/m²)
    std::vector<NcHole> holes;
    std::vector<NcContour> contours;
};
std::string ncText(const NcPiece& piece);
// Such a file read back; nothing, with why in 'error', when it is not one.
std::optional<NcPiece> ncFrom(const std::string& text, std::string* error = nullptr);
double ncWeight(const NcPiece& piece);   // kg, of one, its cut-outs off
// Which profile of the toolbox a sketch is, drawn as the toolbox draws it.
std::optional<std::pair<ToolboxKind, std::string>> profileOfSketch(const Sketch& sketch);

}  // namespace ctrl3d::core
