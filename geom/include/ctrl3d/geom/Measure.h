#pragma once

#include <optional>
#include <vector>

#include "ctrl3d/geom/Kernel.h"

namespace ctrl3d::geom {

// What can be read off a selection on the display mesh. Lengths and areas of
// curved things are those of the mesh, so they run slightly short.
struct Measurement {
    int edges = 0;                    // how many edges were measured
    double edgeLength = 0.0;          // their lengths added up, mm
    bool hasFace = false;
    double faceArea = 0.0;            // mm2
    // Smallest distance between the two selected things: two edges, or an
    // edge and the face. Not set for any other selection.
    std::optional<double> distance;
};

// Measures the face (-1 for none) and the edges selected on a mesh.
Measurement measure(const Mesh& mesh, int face, const std::vector<int>& edges);

}  // namespace ctrl3d::geom
