#pragma once

// What a joint, a platform or a whole hall is made of, counted out of its model.

#include <functional>
#include <vector>

#include "ctrl3d/core/Bill.h"
#include "ctrl3d/core/SteelJointModel.h"
#include "ctrl3d/geom/Kernel.h"

namespace ctrl3d::geom {

// Before the model is named in another language: its parts are known by their English names.
core::TakeOff takeOff(Kernel& kernel, const core::JointModel& model, const std::function<bool(int, int)>& go = {});

}  // namespace ctrl3d::geom
