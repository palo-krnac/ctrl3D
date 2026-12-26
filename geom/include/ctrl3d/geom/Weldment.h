#pragma once

// Welded frames as they are made: every bar, end cap and gusset a piece of its own, trimmed to the
// others; the bill of the pieces, how the bars are cut out of stock, the welds between them, and
// the frame as an assembly of its parts.

#include <array>
#include <functional>
#include <string>
#include <vector>

#include "ctrl3d/core/Assembly.h"
#include "ctrl3d/core/Bill.h"
#include "ctrl3d/core/Document.h"
#include "ctrl3d/core/Weldment.h"
#include "ctrl3d/geom/Kernel.h"

namespace ctrl3d::geom {

// StructuralMember, besides its profile (see Model.h). "miter" says how two bars meet in a corner:
// 0 square at the sketched ends (they overlap), 1 mitred, 2 the bar drawn first runs through and the
// other stops at it, 3 the other way round. "trim" = 1 fits every end to the bars it runs into, also
// those of earlier frames of the part: sawn along the face it meets, or shaped to a round bar or to
// a corner of several; without it (parts from before) only the plain corners of one sketch are.
inline constexpr const char* kParamTrim = "trim";
inline constexpr const char* kParamFlange = "flange";
inline constexpr const char* kParamRoot = "root";
inline constexpr const char* kParamTurn = "turn";
// EndCap: a plate "thickness" thick on every flat end of a bar in feature.faces, its edge "inset"
// inside the bar's outline. "position" 0 on the end, 1 flush (the bar is cut shorter by it), 2 inside
// a hollow bar, "setback" from its end, with "inset" of play round it.
inline constexpr const char* kParamInset = "inset";
inline constexpr const char* kParamSetback = "setback";
// Gusset: a plate "thickness" thick in the corner of the two flat faces feature.faces, square to
// both, "leg1" along the first and "leg2" along the second, each end "toe" high; "notch" cut off in
// the corner for the weld that is there. In the middle of the corner, moved by "offset" along it;
// "count" of them "spacing" apart.
inline constexpr const char* kParamLeg1 = "leg1";
inline constexpr const char* kParamLeg2 = "leg2";
inline constexpr const char* kParamToe = "toe";
inline constexpr const char* kParamNotch = "notch";
inline constexpr const char* kParamOffset = "offset";

// One piece of a frame as it stands in the part.
struct WeldBody {
    enum class Kind { Bar, EndCap, Gusset, Other };
    Kind kind = Kind::Bar;
    core::FeatureId feature = 0;
    Shape shape;
    Shape hull;                  // of a bar: the same without its hollow and square at its ends
    Shape sharp;                 // of a rectangular tube: the hull with sharp corners, where a weld bridges the rounding
    core::SketchFrame frame;     // a bar: from its sketched start, along the normal; a plate: on its face
    core::MemberProfile profile; // of a bar
    double run = 0.0;            // of a bar: as long as its line is drawn, mm
    // How a bar's ends are cut: the angle of a plain cut to the axis, degrees, or shaped to what they meet.
    double angle[2] = {90.0, 90.0};
    bool shaped[2] = {false, false};
    double thickness = 0.0;      // of a plate
    double size[2] = {0.0, 0.0}; // of a plate: the box round its outline, mm
};

// The bars of a StructuralMember feature: added to 'bodies' and to 'shape', where older bars that
// end on the new ones are cut to them. 'made' is what was added. False with 'error' set.
bool addMembers(Kernel& kernel, const core::Feature& feature, const core::Sketch& sketch, std::vector<WeldBody>& bodies, Shape& shape,
                std::vector<Shape>& made, std::string& error);
bool addEndCaps(Kernel& kernel, const core::Feature& feature, std::vector<WeldBody>& bodies, Shape& shape, std::vector<Shape>& made, std::string& error);
bool addGussets(Kernel& kernel, const core::Feature& feature, std::vector<WeldBody>& bodies, Shape& shape, std::vector<Shape>& made, std::string& error);

// Equal pieces of the frame: one line of its bill.
struct WeldItem {
    WeldBody::Kind kind = WeldBody::Kind::Bar;
    core::MemberProfile profile;
    double length = 0.0;         // of a bar, along its longest side, mm
    double angle[2] = {90.0, 90.0};  // the smaller first
    bool shaped[2] = {false, false};
    double thickness = 0.0, size[2] = {0.0, 0.0};
    double mass = 0.0;           // of one, kg, by the material of the part
    Shape shape;                 // as a part of its own: a bar lies along X, a plate on its face
    std::vector<std::size_t> pieces;        // which of the frame's pieces
    std::vector<core::Transform> places;    // where each of them stands
};
// "40 x 40 x 3", of a plate its size and thickness.
std::string sizeText(const WeldItem& item);
// English: "Rectangular tube", "End cap", "Gusset", "Other part".
const char* kindName(const WeldItem& item);
struct WeldList {
    std::vector<WeldBody> pieces;  // as they are at the end: with the holes and cuts made since
    std::vector<WeldItem> items;   // bars first, longest first
    double mass = 0.0;             // kg
};
// The pieces of the part's frame; none without one, or without an exact kernel.
WeldList weldList(Kernel& kernel, const core::Document& document);

// "1 Rectangular tube 40 x 40 x 3 - 640": what each item is called, 'say' translating the kind.
std::vector<std::string> weldNames(const WeldList& list, const std::function<std::string(const char*)>& say = {});

// A place where two pieces are welded: all the edges they share that a torch reaches.
struct WeldSeam {
    std::size_t a = 0, b = 0;    // pieces
    bool fillet = true;          // in a corner; else a butt weld between edges that lie flush
    double throat = 0.0;         // mm
    double length = 0.0;         // mm
    std::vector<Kernel::ContactEdge> edges;
};
// 'throat' of the fillet welds in mm, 0: 0.7 of the thinner wall. Butt welds go through the wall.
std::vector<WeldSeam> weldSeams(Kernel& kernel, const WeldList& list, double throat = 0.0);
// Equal seams together.
struct WeldRow {
    std::size_t itemA = 0, itemB = 0;
    bool fillet = true;
    double throat = 0.0, length = 0.0;
    int count = 0;
};
std::vector<WeldRow> weldRows(const WeldList& list, const std::vector<WeldSeam>& seams);
// The metal the seams take, kg (steel).
double weldMetal(const std::vector<WeldSeam>& seams);
// The fillet welds as solids. Null when there are none.
Shape weldBeads(Kernel& kernel, const WeldList& list, const std::vector<WeldSeam>& seams);

// The bars cut out of the lengths they are sold in, by profile. 'names' of the items, for the cuts.
struct WeldCutting {
    core::MemberProfile profile;
    double massPerMetre = 0.0;
    std::vector<core::BarStock> bars;
};
std::vector<WeldCutting> weldCutting(const core::Document& document, const WeldList& list, const std::vector<std::string>& names,
                                     const std::vector<double>& stock, double saw);

// Writes the frame as an assembly: every different piece as a part in '<name>.parts' beside 'target',
// each placed wherever it stands, with the fillet welds as a part of their own when 'beads' has them.
bool saveWeldAssembly(Kernel& kernel, const core::Document& document, const WeldList& list, const std::vector<std::string>& names, const Shape& beads,
                      const std::string& beadsName, const std::string& target,
                      const std::function<bool(const core::Document&, const std::string&, std::string&)>& save, core::Document& assembly, std::string& error);

}  // namespace ctrl3d::geom
