#pragma once

#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "ctrl3d/core/Sketch.h"

namespace ctrl3d::core {

using FeatureId = std::uint64_t;

enum class FeatureType {
    Origin,
    Plane,
    Sketch,
    Extrude,
    Cut,
    Revolve,
    LinearPattern,
    CircularPattern,
    Mirror,
    Shell,
    Hole,
    Sweep,
    Loft,
    Draft,
    Rib,
    BaseFlange,
    EdgeFlange,
    SketchedBend,
    Form,
    FlatPattern,
    StructuralMember,
    Thread,
    Fillet,
    Chamfer,
    Import,
    // Plates of a welded frame: one that closes the end of a bar (its face), and a gusset between
    // two flat faces that meet in a corner.
    EndCap,
    Gusset,
    // A cylindrical gear or a rack cut by a hob (core::gear), its numbers in the parameters.
    Gear,
};

// Marks a feature made on the sheet while it was shown rolled out flat (a cut drawn on the
// flat pattern, say): it follows the FlatPattern feature in the tree and exists only while the
// sheet is flat.
inline constexpr const char* kParamOnFlat = "onFlat";

// English base name of a feature type, used for automatic names ("Extrude1").
std::string_view toString(FeatureType type);

// Inverse of toString; empty when the text names no feature type.
std::optional<FeatureType> featureTypeFromString(std::string_view text);

// One entry of the feature tree. Geometry is not stored here: it is rebuilt
// from the tree through the geometry layer.
struct Feature {
    FeatureId id = 0;
    FeatureType type = FeatureType::Sketch;
    std::string name;
    bool suppressed = false;
    std::map<std::string, double> params;
    // 2D geometry; set only for Sketch features.
    std::optional<Sketch> sketch;
    // Edge ids the feature applies to (Fillet, Chamfer). Empty means all edges.
    // The ids refer to the body as it is just before this feature.
    std::vector<int> edges;
    // Face ids a Shell opens, or a Draft tilts (empty: every side face). They refer to the body as it is just before
    // the feature, like the edge ids.
    std::vector<int> faces;
    // Sketch features an Extrude or Cut uses. When empty, the numeric
    // parameter "sketch" names a single one. A Sweep lists its profile and
    // then its path; a Loft its sections in order.
    std::vector<FeatureId> sketches;
    // Features a LinearPattern, CircularPattern or Mirror repeats.
    std::vector<FeatureId> sources;
    // Path of the file an Import feature reads (UTF-8).
    std::string path;

    bool operator==(const Feature&) const = default;
};

// Where a Plane feature lies. The three base planes are known by their
// names; a reference plane keeps its frame in the parameters "originX/Y/Z",
// "xX/Y/Z" and "yX/Y/Z". Nothing for other features.
std::optional<SketchFrame> planeFrameOf(const Feature& feature);
// The parameters of a reference plane with this frame.
std::map<std::string, double> planeParams(const SketchFrame& frame);

}  // namespace ctrl3d::core
