#pragma once

#include <string>
#include <vector>

#include "ctrl3d/core/Document.h"

namespace ctrl3d::io {

// Imports a FreeCAD document (.FCStd) as a ctrl3D assembly.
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
bool importFreeCad(const std::string& fcstdPath, const std::string& assemblyPath,
                   core::Document& assembly, std::vector<std::string>& warnings,
                   std::string& error);

}  // namespace ctrl3d::io
