#pragma once

// What a hall and a platform are braced with; for the sources of core alone (SteelHallModel.cpp).

#include <string>
#include <vector>

#include "JointParts.h"
#include "ctrl3d/core/SteelBracing.h"

namespace ctrl3d::core {

// Crossed angles in a plane between two frames: 'from' the point of the first frame's plane where a
// is 0, 'e' the way a runs, n off the plane; the cells between each two of 'nodes'.
struct BracePlane {
    parts::Vec from, e, n;
    double web = 0.0;      // of the frames' members, thick
    double spacing = 0.0;
    double clear = 0.0;    // from the middle of the web, where the bars may begin (0: 15 off the web)
};
bool crossBraces(JointModel& model, const HallBracing& bracing, const BracingBar& bar, bool roof, const BracePlane& plane, const std::vector<double>& nodes, bool fasteners, const std::vector<Transform>& places, std::string* error);

}  // namespace ctrl3d::core
