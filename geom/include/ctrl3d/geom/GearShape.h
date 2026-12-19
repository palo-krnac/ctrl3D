#pragma once

#include <string>

#include "ctrl3d/core/Gear.h"
#include "ctrl3d/geom/Kernel.h"

namespace ctrl3d::geom {

// The solid of a gear (core::gear): its axis the model's Z from 0 to the face width, a tooth on
// +Y; a helical gear's teeth wind about the axis as they rise (right hand: counter-clockwise seen
// from above). A rack lies along X from 0 with its reference line on Y = 0 and the teeth upwards,
// as deep as the face width along Z; a helical rack's teeth lean along X. Null, with 'error' set,
// when the numbers make no gear or the kernel cannot make it.
Shape gearSolid(Kernel& kernel, const core::gear::Spec& gear, std::string* error = nullptr);

}  // namespace ctrl3d::geom
