#pragma once

#include <string>
#include <vector>

#include "ctrl3d/core/Document.h"
#include "ctrl3d/geom/Kernel.h"

namespace ctrl3d::geom {

// Result of building a document's feature tree into geometry.
struct BuildResult {
    Shape shape;                      // null when nothing was built
    std::vector<std::string> errors;  // one entry per feature that failed, in English
};

// Name of the Extrude parameter that holds the id of its sketch feature.
inline constexpr const char* kParamSketch = "sketch";
inline constexpr const char* kParamDepth = "depth";
inline constexpr const char* kParamFlip = "flip";        // Extrude, Cut: 1 reverses the direction
inline constexpr const char* kParamThrough = "through";  // Cut: 1 cuts through everything
// Revolve: the angle in degrees (360 by default); the axis as a point and a
// direction in sketch coordinates; "cut" = 1 removes material instead of
// adding it. "flip" turns the other way round the axis and "symmetric"
// spreads the angle to both sides of the sketch plane.
inline constexpr const char* kParamAngle = "angle";
inline constexpr const char* kParamAxisX = "axisX";
inline constexpr const char* kParamAxisY = "axisY";
inline constexpr const char* kParamAxisDirX = "axisDirX";
inline constexpr const char* kParamAxisDirY = "axisDirY";
inline constexpr const char* kParamRevolveCut = "cut";
// Extrude, Cut, Revolve: 1 spreads the depth evenly to both sides of the sketch plane.
inline constexpr const char* kParamSymmetric = "symmetric";
// Patterns and Mirror, in model coordinates. "dirX/Y/Z" is the direction of a
// linear pattern, the axis of a circular one or the normal of a mirror plane;
// "pointX/Y/Z" is a point on that axis or plane. "count" includes the
// original. Linear: "spacing" between instances, and optionally a second
// direction "dir2X/Y/Z" with "count2" and "spacing2". Circular: "angle" is
// the whole spread in degrees; 360 spaces the instances evenly all round.
inline constexpr const char* kParamCount = "count";
inline constexpr const char* kParamSpacing = "spacing";
inline constexpr const char* kParamCount2 = "count2";
inline constexpr const char* kParamSpacing2 = "spacing2";
// Shell: wall thickness in mm; "outward" = 1 grows the walls outwards.
inline constexpr const char* kParamThickness = "thickness";
inline constexpr const char* kParamOutward = "outward";
inline constexpr const char* kParamRadius = "radius";      // Fillet
inline constexpr const char* kParamDistance = "distance";  // Chamfer

// Sketch features an Extrude or Cut uses; empty for other feature types.
std::vector<core::FeatureId> sketchesOf(const core::Feature& feature);

// Walks the active features in order and builds the solid. Supported so far:
//   Extrude  feature.sketches (or param "sketch") and "depth"; adds material
//            away from the face the sketch lies on; "flip" reverses it
//   Cut      same; removes material into the body, picking the side where
//            there is material unless "flip" is given; "through" = 1 cuts
//            through everything on both sides
//   Fillet   param "radius", feature.edges (empty = all edges)
//   Chamfer  param "distance", feature.edges (empty = all edges)
//   Revolve  turns the profiles about an axis; see the parameters above
//   LinearPattern, CircularPattern, Mirror
//            repeat the solids that feature.sources (extrudes, cuts,
//            revolves, other patterns) added or removed. A Mirror without
//            sources mirrors the whole body and unites the halves.
//   Shell    param "thickness", feature.faces (the faces left open)
//   Import   feature.path, a STEP file; becomes the body or is united with it
BuildResult buildModel(Kernel& kernel, const core::Document& document);

// Where a pattern or mirror feature puts its copies, the original left out.
// Empty with 'error' set when its parameters make no sense.
std::vector<core::Transform> patternPlacements(const core::Feature& feature, std::string& error);

// Whether the part builds into the same solid as the B-rep file holds:
// equal volume, surface area and centre of mass. Used to check a part
// converted from another program against that program's own result.
bool sameSolid(Kernel& kernel, const core::Document& part, const std::string& brepPath);

}  // namespace ctrl3d::geom
