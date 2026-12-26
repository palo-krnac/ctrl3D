#pragma once

// A STEP file of an assembly taken apart: every part in a file of its own, sub-assemblies as
// assemblies, all with their names, places and colours.

#include <functional>
#include <string>

#include "ctrl3d/core/Document.h"
#include "ctrl3d/geom/Kernel.h"

namespace ctrl3d::geom {

// Whether the STEP file (UTF-8 path) places parts in an assembly. Reads the text only: quick.
bool isStepAssembly(const std::string& path);

struct StepImportStats {
    int parts = 0, assemblies = 0;   // different ones, the whole not counted
    int components = 0;              // placed ones, in all the levels
    int skipped = 0;                 // with no solid or surface
};
using DocumentSaver = std::function<bool(const core::Document&, const std::string& path, std::string& error)>;
// Writes the parts and sub-assemblies into '<name>.parts' beside 'target' (*.ctrl3dasm) and the
// whole to 'target' itself, which 'assembly' then is.
bool importStepAssembly(Kernel& kernel, const std::string& path, const std::string& target, const DocumentSaver& save, core::Document& assembly, StepImportStats& stats, std::string& error);

}  // namespace ctrl3d::geom
