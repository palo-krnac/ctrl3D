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
// The whole edge of the model nearest a clicked point (within 'tolerance' mm), as a polyline in the
// assembly: with 'tangent', the edges that go on from its ends without turning more than 'turn'
// degrees joined to it (a chain round fillets, a whole circle). Empty when no edge is that near.
std::vector<std::array<double, 3>> edgeAt(const AssemblyResult& built, const std::array<double, 3>& point, double tolerance = 1.0, bool tangent = true,
                                          double turn = 30.0);
// Round holes (and bosses) of the model: its closed round edges between 'minDiameter' and
// 'maxDiameter' mm - their centre, the face's normal there (out of the material) and diameter. With
// 'facing' only those on faces turned within 45 degrees of it, and of a hole's two rims (in and out)
// the one farther along it.
struct Hole {
    std::array<double, 3> centre{}, normal{0, 1, 0};
    double diameter = 0.0;
};
std::vector<Hole> holesOf(const AssemblyResult& built, double minDiameter, double maxDiameter, const std::optional<std::array<double, 3>>& facing = std::nullopt);
// The surface's normal at a point of the mesh (the faces within 'tolerance' averaged); none when no
// face is that near.
std::optional<std::array<double, 3>> surfaceNormal(const Mesh& mesh, const std::array<double, 3>& point, double tolerance = 0.5);

}  // namespace ctrl3d::geom
