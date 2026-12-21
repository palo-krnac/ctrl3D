#pragma once

#include <string>

#include "ctrl3d/core/SteelJointModel.h"

namespace ctrl3d::io {

// Writes a joint's parts and the assembly that puts them together into a new folder of its own
// under 'folder', named after the joint (with a number when there is one already: nothing is ever
// overwritten). Returns the path of the assembly; empty, with 'error' set, when it fails, and then
// a folder begun is left as far as it got.
std::string writeJointModel(const core::JointModel& model, const std::string& folder, std::string& error);

}  // namespace ctrl3d::io
