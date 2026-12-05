#pragma once

#include <array>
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

// The plane of a flat face: a point on it and its outward unit normal.
struct FacePlane {
    std::array<double, 3> point = {0, 0, 0};
    std::array<double, 3> normal = {0, 0, 1};
};
// Nothing when the face does not exist or is not flat.
std::optional<FacePlane> facePlane(const Mesh& mesh, int face);

// Something clicked on the model with the dimension tool.
struct MeasureTarget {
    enum class Kind { Vertex, Edge, Face };
    Kind kind = Kind::Vertex;
    int index = -1;                        // edge or face id; unused for a vertex
    std::array<double, 3> point = {0, 0, 0};  // the vertex, or where the click landed

    bool operator==(const MeasureTarget&) const = default;
};

// A dimension read off the model: what it is, its value, and the two points
// it runs between, for drawing it.
struct Reading {
    enum class Kind {
        Length,    // of a straight or curved edge
        Diameter,  // of a full circular edge
        Radius,    // of a circular arc
        Distance,  // between two things
        Area,      // of a face, mm2
        Angle,     // between two flat faces or two straight edges, degrees
    };
    Kind kind = Kind::Distance;
    double value = 0.0;
    std::array<double, 3> from = {0, 0, 0};
    std::array<double, 3> to = {0, 0, 0};
    // True when the value comes from the facets of something curved and so
    // runs slightly short.
    bool approximate = false;
    // Diameter and Radius only: the length along the round edge itself, the
    // circumference or the length of the arc.
    double along = 0.0;
};

// One thing on its own: the length of an edge, the diameter or radius of a
// round one, the area of a face. Nothing for a vertex.
std::optional<Reading> measureOne(const Mesh& mesh, const MeasureTarget& target);

// Two things: the distance between them. A round edge counts as its centre,
// so holes are measured centre to centre; parallel edges and parallel flat
// faces give the distance square to them; two flat faces or two straight
// edges that are not parallel give their angle.
std::optional<Reading> measureBetween(const Mesh& mesh, const MeasureTarget& a,
                                      const MeasureTarget& b);

}  // namespace ctrl3d::geom
