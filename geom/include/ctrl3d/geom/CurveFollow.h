#pragma once

// A path on the model for a robot's tool to follow (welding, gluing, deburring, polishing): the
// points picked on it joined - along the model's edge where two of them lie on the same edge, its
// curve followed; straight otherwise - spaced evenly, each with the surface's normal there (where
// two faces meet, between them: the tool then halves the corner, as a fillet weld wants).

#include <array>
#include <optional>
#include <vector>

#include "ctrl3d/geom/AssemblyModel.h"

namespace ctrl3d::geom {

struct PathPoint {
    std::array<double, 3> position{};  // mm, in the assembly
    std::array<double, 3> normal{0, 1, 0};  // out of the surface, unit
};

struct CurveOptions {
    double spacing = 10.0;       // mm between the points (corners kept)
    bool alongEdges = true;      // between two points on one edge, follow that edge
    double tolerance = 0.5;      // mm: how near a point is to be on an edge or a face
    std::optional<std::array<double, 3>> normal;  // one normal for every point instead of the surface's
};

// The path through the picked points over the built assembly's mesh.
std::vector<PathPoint> followCurve(const AssemblyResult& built, const std::vector<std::array<double, 3>>& picked, const CurveOptions& options = {});
// The surface's normal at a point of the mesh (the faces within 'tolerance' averaged); none when no
// face is that near.
std::optional<std::array<double, 3>> surfaceNormal(const Mesh& mesh, const std::array<double, 3>& point, double tolerance = 0.5);

}  // namespace ctrl3d::geom
