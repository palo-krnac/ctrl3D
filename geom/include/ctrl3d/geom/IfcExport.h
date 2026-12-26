#pragma once

// A part or an assembly as a building model, IFC4 (ISO 16739-1): what every building and structural
// program reads. Bars go with their profile, steel and axis, so that an engineer's program takes them as
// members; all with their shape, weight and colour, each kind of part once and placed wherever it stands.

#include <string>
#include <vector>

#include "ctrl3d/core/Document.h"
#include "ctrl3d/geom/AssemblyModel.h"

namespace ctrl3d::geom {

struct IfcOptions {
    bool fasteners = true;               // bolts, nuts, washers
    std::string grade = "S235";          // of bars and plates that say none
    std::string created;                 // "2026-12-26T10:00:00"; empty: now
};
struct IfcSummary {
    int elements = 0, kinds = 0, members = 0;   // placed; different ones; of them with a profile and an axis
    std::vector<std::string> missing;    // what could not be read
};
// 'load' reads a component's file; false, with 'error', when nothing is written.
bool exportIfc(AssemblyBuilder& builder, const core::Document& document, const DocumentLoader& load, const std::string& path, const IfcOptions& options, IfcSummary& summary, std::string& error);

}  // namespace ctrl3d::geom
