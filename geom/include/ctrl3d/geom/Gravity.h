#pragma once

// Simple gravity: how far a part let go falls straight down (the world's -Y) before it lands on
// something - another component, or the floor (Y = 0) when nothing is under it.

#include <vector>

#include "ctrl3d/core/Assembly.h"
#include "ctrl3d/geom/AssemblyModel.h"

namespace ctrl3d::geom {

// 'built' is the assembly's mesh with the components at 'shown'; 'now' where they stand (hidden
// ones left out); 'part' the one that falls. 0 when it already rests on something.
double fallDistance(const AssemblyResult& built, const std::vector<core::Component>& shown, const std::vector<core::Component>& now,
                    core::ComponentId part, double floor = 0.0);

}  // namespace ctrl3d::geom
