#pragma once

#include <functional>
#include <string>
#include <vector>

#include "ctrl3d/core/Document.h"

namespace ctrl3d::io {

// Imports a FreeCAD document (.FCStd) as a ctrl3CAD assembly.
//
// Every visible solid of the FreeCAD document becomes a component: its shape
// is written as a B-rep file into a folder next to the assembly file
// ("<assembly name>.parts") and placed where FreeCAD had it. Containers
// (App::Part, the Assembly workbench, Assembly4 and Assembly3 models, groups)
// are walked with their placements; links (App::Link), also to other .FCStd
// files, become further instances of the same shape. A2plus assemblies keep
// their parts as plain shapes and come in the same way.
//
// The result is geometry only: the feature history of the parts and the
// joints or constraints of the assembly are not brought over; the components
// stay where they were. Names of containers are kept as a prefix of the
// component names.
//
// The assembly is saved to assemblyPath and returned in 'assembly'. Things
// that had to be skipped are listed in 'warnings'. Returns false with
// 'error' set when the file cannot be read or holds no shapes.
//
// Feature history: with a 'check', the importer also rebuilds PartDesign
// bodies as ctrl3CAD parts with their own feature tree (sketches, pads as
// extrudes, pockets as cuts, fillets, chamfers). After every converted
// feature, 'check' is asked whether the part so far builds into the same
// solid as the shape FreeCAD stored for that feature; a feature is only kept
// when it does. A feature that cannot be converted (a revolution, a pattern,
// a sketch on a slanted plane...) ends up in the part as an imported solid
// at that point of the history, and the conversion carries on after it. So
// every part is geometrically exact, with as much editable history at the
// end of its tree as could be reproduced. Without a check, parts come in as
// solids only.
using SolidCheck = std::function<bool(const core::Document& part, const std::string& brepPath)>;

struct FreeCadImportStats {
    int components = 0;
    int partsWithHistory = 0;   // bodies that became ctrl3CAD parts
    int featuresConverted = 0;  // editable features in those parts
    int featuresAsSolid = 0;    // features folded into an imported solid
};

bool importFreeCad(const std::string& fcstdPath, const std::string& assemblyPath,
                   core::Document& assembly, std::vector<std::string>& warnings,
                   std::string& error, const SolidCheck& check = {},
                   FreeCadImportStats* stats = nullptr);

}  // namespace ctrl3d::io
