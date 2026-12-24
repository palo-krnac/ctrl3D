#pragma once

// The pieces a steel part is made of as NC files (core/NcFile.h): each extrusion of the part, with
// everything cut out of it later, is one straight profile or one plate.

#include <functional>
#include <string>
#include <vector>

#include "ctrl3d/core/NcFile.h"
#include "ctrl3d/core/SteelJointModel.h"
#include "ctrl3d/geom/Kernel.h"

namespace ctrl3d::geom {

struct NcJob {
    std::vector<core::NcPiece> pieces;   // alike ones together, bars first; named B1..., P1...
    std::vector<std::string> left;       // what has no file, and why (English)
};
// 'quantity' of a part of this steel; what it is made of goes into 'remark'.
void addNc(NcJob& job, Kernel& kernel, const core::Document& part, const std::string& name, const std::string& grade, int quantity);
// Puts alike pieces together and names them.
void sortNc(NcJob& job, const std::string& order);
// Every steel piece of a joint or a hall, without its bolts.
NcJob ncJob(Kernel& kernel, const core::JointModel& model, const std::function<bool(int, int)>& go = {});
// The same of a document: a part, or an assembly with what is in it, loaded by 'load' (its path in,
// false when it cannot be read). All of one grade: a document does not say it.
using NcLoader = std::function<bool(const std::string& path, core::Document& out)>;
NcJob ncJob(Kernel& kernel, const core::Document& document, const std::string& grade, const NcLoader& load);
// One file a piece ("B1.nc1") and "pieces.csv"; the files written, or none with 'error' set.
std::vector<std::string> writeNc(const NcJob& job, const std::string& folder, std::string& error);

}  // namespace ctrl3d::geom
