#pragma once

// The joints of SteelJoint.h as solid parts: the plates with their holes, the welded members, the
// bolts, nuts and washers, the anchors, and where each stands, ready to be written as an assembly.
// Y is up; a beam runs along Z, a column of a base along Y. What is modelled is what the check
// takes: the holes are the d0 of EN 1090-2, the fillet welds have the legs √2 a.

#include <array>
#include <optional>
#include <string>
#include <vector>

#include "ctrl3d/core/Document.h"
#include "ctrl3d/core/SteelJoint.h"

namespace ctrl3d::core {

// A part of a hall's lean-to or of the floor in it without that before its name: "Lean-to - IPE 200 rafter".
inline std::string bareName(const std::string& name) {
    for (const char* const of : {"Lean-to - ", "Mezzanine - ", "Stairs - "})
        if (name.rfind(of, 0) == 0) return name.substr(std::string(of).size());
    return name;
}

struct JointPart {
    std::string name;               // also a file name
    Document part;
    std::vector<Transform> places;  // one for every piece; none: a plate of another part, drawn by itself alone
    // A loose plate is drawn by itself for the workshop: seen from here (a named orientation), of
    // this steel. Empty: not one.
    std::string plateFrom{}, grade{};
    std::string plateAlso{};  // a second view, of an angle's other leg
    std::string remark{};     // written after its name on its sheet
    bool bar = false;       // a long one: drawn on a sheet of its own kind, not with the plates
    bool corners = false;   // its outline slants: its corners are measured too
};

// What a drawing of the joint shows besides its outlines, in the assembly's own coordinates.
struct JointDimension {
    bool vertical = false;      // on the paper; else horizontal
    std::vector<Vec3d> points;  // one after another along it: a chain
    int row = 0;                // how many dimension lines out from the view's outline
    bool before = false;        // under the view or left of it; else above or right of it
    bool near = false;          // beside its own points, not outside the whole view
    // Along the line of its points instead (each to the next), this far off it in the model, to
    // its left (or, 'before', its right).
    bool aligned = false;
    double off = 0.0;
};
struct JointAngle {
    std::array<Vec3d, 2> a, b;  // two lines
    Vec3d at{};                 // where its arc runs
};
struct JointWeld {
    Vec3d at{};
    WeldSide arrow, other;
    bool allAround = false;
    Point2 lean{15.0, 12.0};    // from the arrow to the reference line, mm on the paper
};
struct JointCallout {
    Vec3d at{};
    std::string text;
    Point2 lean{15.0, 12.0};
};
// Lines drawn on a view of what is not in its model: the concrete round its bars, a sawn joint.
struct JointOutline {
    std::vector<Vec3d> points;
    bool closed = true, chain = false;
};
struct JointView {
    std::string from;           // a named orientation; all but the first lie projected from it
    bool hiddenLines = false;
    std::vector<JointDimension> dimensions;
    std::vector<JointWeld> welds;
    std::vector<JointCallout> callouts;
    std::vector<JointAngle> angles{};
    std::vector<std::array<Vec3d, 2>> axes{};  // centre lines
    std::vector<JointOutline> outlines{};
    // A detail of the first view, what lies in a circle round 'about', at a scale of its own (1 : this).
    Vec3d about{};
    double radius = 0.0;        // 0: not a detail
    double denominator = 5.0;
    char letter = 'A';
    // A section of the first view along this line instead; 'from' is the direction it is then seen from.
    std::optional<std::array<Vec3d, 2>> cut{};
};

struct JointModel {
    std::string name;
    std::vector<JointPart> parts;
    std::vector<JointView> views;
    bool large = false;         // a whole bay: a smaller scale, its details beside it
    std::string bars = "bars";
    std::string plates = "plates";  // what the drawing's sheet of loose plates is called
    // Parts of it shown by themselves on sheets of their own (a plan of the foundations): assemblies of
    // the same part files, written beside it.
    std::vector<JointModel> also{};
    bool apart = false;         // one of those with part files of its own, in a folder of its name
    std::string drawnAs{};      // the one of them that stands for this model in its own views (the steel without its cladding)
    // What the model leaves open, for the user to know.
    std::vector<std::string> notes;
};

// 'stub' is how much of each beam and column is shown, mm (0: two and a half times its height, 500
// at least). Nothing, with 'error' set, when the check itself refuses the joint or its bolts do
// not fit beside each other.
// The beam with its plate and, with 'column', the column with its stiffeners and web plate and the
// bolts between them; onto a rigid support the beam and plate alone.
// 'below' is how far the column goes down from the beam's axis at the plate (0: a stub).
std::optional<JointModel> endPlateModel(const EndPlateJoint& joint, double stub = 0.0, std::string* error = nullptr, double below = 0.0);
// The beam and the fin plate bolted to its web; the support is not known.
std::optional<JointModel> finPlateModel(const FinPlateJoint& joint, double stub = 0.0, std::string* error = nullptr);
// The beam with the plate welded to its web; on a column or a girder, that and the bolts too.
std::optional<JointModel> headerPlateModel(const HeaderPlateJoint& joint, double stub = 0.0, std::string* error = nullptr);
// The beam and its two web angles; with a column, its flange and the bolts to it.
std::optional<JointModel> cleatModel(const CleatJoint& joint, double stub = 0.0, std::string* error = nullptr);
// The brace's end, its gusset and the bolts, with the column and the beam the gusset is welded to.
std::optional<JointModel> braceModel(const BraceJoint& joint, double stub = 0.0, std::string* error = nullptr);
// The two beams, the cover plates of the flanges and the web, the bolts.
std::optional<JointModel> beamSpliceModel(const BeamSplice& joint, double stub = 0.0, std::string* error = nullptr);
// The two columns end to end: with cover plates, packs and bolts, or with their end plates.
std::optional<JointModel> columnSpliceModel(const ColumnSplice& joint, double stub = 0.0, std::string* error = nullptr);
// The column on its plate, the grout, the anchors, and the foundation where its edges and depth are given.
std::optional<JointModel> columnBaseModel(const ColumnBase& joint, double stub = 0.0, std::string* error = nullptr);

}  // namespace ctrl3d::core
