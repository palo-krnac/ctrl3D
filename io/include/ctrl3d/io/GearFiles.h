#pragma once

#include <string>
#include <vector>

#include "ctrl3d/core/Gear.h"

namespace ctrl3d::io {

// A gear's outline across its axis as a DXF file for a cutting machine (wire, laser, water jet):
// straight lines within 'tolerance' mm of the curves, on the layer "CUT". False when the numbers
// make no gear or the file cannot be written, with the reason in 'error'.
bool writeGearDxf(const core::gear::Spec& gear, const std::string& path, std::string& error,
                  double tolerance = 0.002);

// Gears in mesh as files: one part per different gear in 'folder' (named by its designation;
// planets alike are one part), and an assembly at 'assembly' with each where it lies. Returns the
// files written, the assembly last; empty, with the reason in 'error', on failure.
std::vector<std::string> saveGearSet(const std::vector<core::gear::Placed>& gears, const std::string& folder,
                                     const std::string& assembly, std::string& error);

// Gears in mesh that turn: their parts, a frame (and a planetary set's carrier) in 'folder', and an
// assembly at 'assembly' with a joint for each moving part, coupled to the input by its ratio, and
// two poses (the start and the input turned until the output has gone round once) to play.
// Returns the files written, the assembly last; empty, with the reason in 'error', on failure.
std::vector<std::string> saveGearTrain(const core::gear::Train& train, const std::string& folder,
                                       const std::string& assembly, std::string& error);

}  // namespace ctrl3d::io
