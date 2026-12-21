#pragma once

// The joints of SteelJoint.h as solid parts: the plates with their holes, the welded members, the
// bolts, nuts and washers, the anchors, and where each stands, ready to be written as an assembly.
// Y is up; a beam runs along Z, a column of a base along Y. What is modelled is what the check
// takes: the holes are the d0 of EN 1090-2, the fillet welds have the legs √2 a.

#include <optional>
#include <string>
#include <vector>

#include "ctrl3d/core/Document.h"
#include "ctrl3d/core/SteelJoint.h"

namespace ctrl3d::core {

struct JointPart {
    std::string name;               // also a file name
    Document part;
    std::vector<Transform> places;  // one for every piece
};

struct JointModel {
    std::string name;
    std::vector<JointPart> parts;
    // What the model leaves open, for the user to know.
    std::vector<std::string> notes;
};

// 'stub' is how much of each beam and column is shown, mm (0: two and a half times its height, 500
// at least). Nothing, with 'error' set, when the check itself refuses the joint or its bolts do
// not fit beside each other.
// The beam with its plate and, with 'column', the column with its stiffeners and web plate and the
// bolts between them; onto a rigid support the beam and plate alone.
std::optional<JointModel> endPlateModel(const EndPlateJoint& joint, double stub = 0.0, std::string* error = nullptr);
// The beam and the fin plate bolted to its web; the support is not known.
std::optional<JointModel> finPlateModel(const FinPlateJoint& joint, double stub = 0.0, std::string* error = nullptr);
// The two beams, the cover plates of the flanges and the web, the bolts.
std::optional<JointModel> beamSpliceModel(const BeamSplice& joint, double stub = 0.0, std::string* error = nullptr);
// The column on its plate, the grout, the anchors, and the foundation where its edges and depth are given.
std::optional<JointModel> columnBaseModel(const ColumnBase& joint, double stub = 0.0, std::string* error = nullptr);

}  // namespace ctrl3d::core
