#include "ctrl3d/io/DocumentFile.h"

#include <filesystem>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <vector>

#include <nlohmann/json.hpp>

namespace ctrl3d::io {
namespace {

using json = nlohmann::json;
using namespace ctrl3d::core;

// Thrown while reading when the file does not have the expected shape.
struct FormatError : std::runtime_error {
    using std::runtime_error::runtime_error;
};

const char* planeName(SketchPlane plane) {
    switch (plane) {
        case SketchPlane::Top:   return "Top";
        case SketchPlane::Right: return "Right";
        case SketchPlane::Front: break;
    }
    return "Front";
}

SketchPlane planeFrom(const std::string& name) {
    if (name == "Front") return SketchPlane::Front;
    if (name == "Top") return SketchPlane::Top;
    if (name == "Right") return SketchPlane::Right;
    throw FormatError("unknown sketch plane '" + name + "'");
}

struct ConstraintName {
    ConstraintType type;
    const char* name;
};
constexpr ConstraintName kConstraintNames[] = {
    {ConstraintType::Horizontal, "Horizontal"},       {ConstraintType::Vertical, "Vertical"},
    {ConstraintType::Length, "Length"},               {ConstraintType::Diameter, "Diameter"},
    {ConstraintType::DistanceX, "DistanceX"},         {ConstraintType::DistanceY, "DistanceY"},
    {ConstraintType::Parallel, "Parallel"},           {ConstraintType::Perpendicular, "Perpendicular"},
    {ConstraintType::Equal, "Equal"},                 {ConstraintType::EqualRadius, "EqualRadius"},
    {ConstraintType::Concentric, "Concentric"},       {ConstraintType::Tangent, "Tangent"},
    {ConstraintType::Coincident, "Coincident"},       {ConstraintType::Radius, "Radius"},
    {ConstraintType::TangentArc, "TangentArc"},
};

const char* constraintName(ConstraintType type) {
    for (const ConstraintName& entry : kConstraintNames) {
        if (entry.type == type) {
            return entry.name;
        }
    }
    return "Horizontal";
}

ConstraintType constraintFrom(const std::string& name) {
    for (const ConstraintName& entry : kConstraintNames) {
        if (name == entry.name) {
            return entry.type;
        }
    }
    throw FormatError("unknown constraint '" + name + "'");
}

const char* pointKindName(PointKind kind) {
    switch (kind) {
        case PointKind::LineStart:    return "LineStart";
        case PointKind::LineEnd:      return "LineEnd";
        case PointKind::CircleCenter: return "CircleCenter";
        case PointKind::ArcStart:     return "ArcStart";
        case PointKind::ArcEnd:       return "ArcEnd";
        case PointKind::ArcCenter:    return "ArcCenter";
        case PointKind::Fixed:        return "Fixed";
        case PointKind::Origin:       break;
    }
    return "Origin";
}

PointKind pointKindFrom(const std::string& name) {
    if (name == "Origin") return PointKind::Origin;
    if (name == "LineStart") return PointKind::LineStart;
    if (name == "LineEnd") return PointKind::LineEnd;
    if (name == "CircleCenter") return PointKind::CircleCenter;
    if (name == "ArcStart") return PointKind::ArcStart;
    if (name == "ArcEnd") return PointKind::ArcEnd;
    if (name == "ArcCenter") return PointKind::ArcCenter;
    if (name == "Fixed") return PointKind::Fixed;
    throw FormatError("unknown point kind '" + name + "'");
}

json pointRefJson(const PointRef& ref) {
    if (ref.kind == PointKind::Fixed) {
        return {{"kind", pointKindName(ref.kind)}, {"index", -1}, {"at", {ref.at.x, ref.at.y}}};
    }
    return {{"kind", pointKindName(ref.kind)}, {"index", ref.index}};
}

PointRef pointRefFrom(const json& value) {
    PointRef ref;
    ref.kind = pointKindFrom(value.at("kind").get<std::string>());
    ref.index = value.value("index", -1);
    if (ref.kind == PointKind::Fixed) {
        const json at = value.value("at", json::array());
        if (!at.is_array() || at.size() != 2) {
            throw FormatError("a fixed point needs its position");
        }
        ref.at = {at[0].get<double>(), at[1].get<double>()};
    }
    return ref;
}

json sketchJson(const Sketch& sketch) {
    json lines = json::array();
    for (const SketchLine& line : sketch.lines) {
        lines.push_back({line.a.x, line.a.y, line.b.x, line.b.y});
    }
    json circles = json::array();
    for (const SketchCircle& circle : sketch.circles) {
        circles.push_back({circle.center.x, circle.center.y, circle.radius});
    }
    json arcs = json::array();
    for (const SketchArc& arc : sketch.arcs) {
        arcs.push_back({arc.center.x, arc.center.y, arc.a.x, arc.a.y, arc.b.x, arc.b.y});
    }
    json constraints = json::array();
    for (const SketchConstraint& constraint : sketch.constraints) {
        json item = {{"type", constraintName(constraint.type)}};
        if (firstEntityKind(constraint.type) != EntityKind::None) {
            item["entity"] = constraint.entity;
        }
        if (secondEntityKind(constraint.type) != EntityKind::None) {
            item["entity2"] = constraint.entity2;
        }
        if (usesPoints(constraint.type)) {
            item["a"] = pointRefJson(constraint.a);
            item["b"] = pointRefJson(constraint.b);
        }
        if (constraint.isDimension()) {
            item["value"] = constraint.value;
            item["label"] = {constraint.label.x, constraint.label.y};
        }
        constraints.push_back(std::move(item));
    }
    return {{"plane", planeName(sketch.plane)},
            {"offset", sketch.offset},
            {"flipped", sketch.flipped},
            {"lines", std::move(lines)},
            {"circles", std::move(circles)},
            {"arcs", std::move(arcs)},
            {"constraints", std::move(constraints)}};
}

Sketch sketchFrom(const json& value) {
    Sketch sketch;
    sketch.plane = planeFrom(value.at("plane").get<std::string>());
    sketch.offset = value.value("offset", 0.0);
    sketch.flipped = value.value("flipped", false);
    for (const json& line : value.value("lines", json::array())) {
        if (!line.is_array() || line.size() != 4) {
            throw FormatError("a sketch line needs four numbers");
        }
        sketch.lines.push_back({{line[0].get<double>(), line[1].get<double>()},
                                {line[2].get<double>(), line[3].get<double>()}});
    }
    for (const json& circle : value.value("circles", json::array())) {
        if (!circle.is_array() || circle.size() != 3) {
            throw FormatError("a sketch circle needs three numbers");
        }
        sketch.circles.push_back({{circle[0].get<double>(), circle[1].get<double>()},
                                  circle[2].get<double>()});
    }
    for (const json& arc : value.value("arcs", json::array())) {
        if (!arc.is_array() || arc.size() != 6) {
            throw FormatError("a sketch arc needs six numbers");
        }
        sketch.arcs.push_back({{arc[0].get<double>(), arc[1].get<double>()},
                               {arc[2].get<double>(), arc[3].get<double>()},
                               {arc[4].get<double>(), arc[5].get<double>()}});
    }
    const int lineCount = static_cast<int>(sketch.lines.size());
    const int circleCount = static_cast<int>(sketch.circles.size());
    const int arcCount = static_cast<int>(sketch.arcs.size());
    const auto checkPoint = [&](const PointRef& ref) {
        const bool onArc = ref.kind == PointKind::ArcStart || ref.kind == PointKind::ArcEnd ||
                           ref.kind == PointKind::ArcCenter;
        const int count = onArc ? arcCount
                          : ref.kind == PointKind::CircleCenter ? circleCount : lineCount;
        if (ref.kind != PointKind::Origin && ref.kind != PointKind::Fixed &&
            (ref.index < 0 || ref.index >= count)) {
            throw FormatError("a dimension refers to a point that does not exist");
        }
    };
    for (const json& item : value.value("constraints", json::array())) {
        SketchConstraint constraint;
        constraint.type = constraintFrom(item.at("type").get<std::string>());
        constraint.entity = item.value("entity", -1);
        constraint.entity2 = item.value("entity2", -1);
        if (item.contains("a")) {
            constraint.a = pointRefFrom(item.at("a"));
        }
        if (item.contains("b")) {
            constraint.b = pointRefFrom(item.at("b"));
        }
        const auto checkEntity = [&](EntityKind kind, int index) {
            const int count = kind == EntityKind::Line ? lineCount
                              : kind == EntityKind::Arc ? arcCount : circleCount;
            if (kind != EntityKind::None && (index < 0 || index >= count)) {
                throw FormatError("a constraint refers to an entity that does not exist");
            }
        };
        checkEntity(firstEntityKind(constraint.type), constraint.entity);
        checkEntity(secondEntityKind(constraint.type), constraint.entity2);
        if (usesPoints(constraint.type)) {
            checkPoint(constraint.a);
            checkPoint(constraint.b);
        }
        if (constraint.isDimension()) {
            constraint.value = item.at("value").get<double>();
            const json label = item.value("label", json::array({0.0, 0.0}));
            if (label.is_array() && label.size() == 2) {
                constraint.label = {label[0].get<double>(), label[1].get<double>()};
            }
        }
        sketch.constraints.push_back(constraint);
    }
    return sketch;
}

json featureJson(const Feature& feature) {
    json item = {{"id", feature.id},
                 {"type", std::string(toString(feature.type))},
                 {"name", feature.name}};
    if (feature.suppressed) {
        item["suppressed"] = true;
    }
    if (!feature.params.empty()) {
        json params = json::object();
        for (const auto& [key, value] : feature.params) {
            params[key] = value;
        }
        item["params"] = std::move(params);
    }
    if (feature.sketch) {
        item["sketch"] = sketchJson(*feature.sketch);
    }
    if (!feature.edges.empty()) {
        item["edges"] = feature.edges;
    }
    if (!feature.sketches.empty()) {
        item["sketches"] = feature.sketches;
    }
    if (!feature.path.empty()) {
        item["path"] = feature.path;
    }
    return item;
}

Feature featureFrom(const json& item) {
    Feature feature;
    feature.id = item.at("id").get<FeatureId>();
    const std::string typeName = item.at("type").get<std::string>();
    const auto type = featureTypeFromString(typeName);
    if (!type) {
        throw FormatError("unknown feature type '" + typeName + "'");
    }
    feature.type = *type;
    feature.name = item.at("name").get<std::string>();
    if (feature.name.empty()) {
        throw FormatError("a feature has no name");
    }
    feature.suppressed = item.value("suppressed", false);
    if (item.contains("params")) {
        for (const auto& [key, value] : item.at("params").items()) {
            feature.params[key] = value.get<double>();
        }
    }
    if (item.contains("sketch")) {
        feature.sketch = sketchFrom(item.at("sketch"));
    } else if (feature.type == FeatureType::Sketch) {
        feature.sketch = Sketch{};
    }
    if (item.contains("edges")) {
        feature.edges = item.at("edges").get<std::vector<int>>();
    }
    if (item.contains("sketches")) {
        feature.sketches = item.at("sketches").get<std::vector<FeatureId>>();
    }
    feature.path = item.value("path", std::string());
    return feature;
}

// A UTF-8 path as a filesystem path, on every platform.
std::filesystem::path pathOf(const std::string& utf8) {
    return std::filesystem::path(std::u8string(utf8.begin(), utf8.end()));
}

}  // namespace

std::string toJson(const Document& document) {
    json features = json::array();
    const auto& all = document.features();
    // The origin and the base planes are the same in every part; only what
    // the user added is stored.
    const std::size_t base =
        document.type() == DocumentType::Drawing ? 0 : Document::kBaseFeatureCount;
    for (std::size_t i = base; i < all.size(); ++i) {
        features.push_back(featureJson(all[i]));
    }
    json root = {{"format", "ctrl3d"},
                 {"version", kFormatVersion},
                 {"type", "Part"},
                 {"name", document.name()},
                 {"units", "mm"},
                 {"rollback", document.rollback()},
                 {"features", std::move(features)}};
    const core::Appearance& appearance = document.appearance();
    if (!appearance.material.empty() || appearance.color != 0) {
        json look = json::object();
        if (!appearance.material.empty()) {
            look["material"] = appearance.material;
        }
        if (appearance.color != 0) {
            look["color"] = appearance.color & 0xFFFFFFu;
        }
        root["appearance"] = std::move(look);
    }
    return root.dump(2) + "\n";
}

bool fromJson(const std::string& text, Document& document, std::string& error) {
    try {
        const json root = json::parse(text);
        if (!root.is_object() || root.value("format", "") != "ctrl3d") {
            throw FormatError("this is not a ctrl3D file");
        }
        const int version = root.value("version", 0);
        if (version < 1 || version > kFormatVersion) {
            throw FormatError("the file was made by a newer version of ctrl3D (format " +
                              std::to_string(version) + ")");
        }
        if (root.value("type", "Part") != "Part") {
            throw FormatError("only part files are supported");
        }

        std::vector<Feature> features;
        for (const json& item : root.value("features", json::array())) {
            features.push_back(featureFrom(item));
        }
        Document loaded(DocumentType::Part, root.value("name", std::string("Part1")));
        if (!loaded.restore(std::move(features))) {
            throw FormatError("two features share an id");
        }
        if (root.contains("rollback")) {
            loaded.setRollback(root.at("rollback").get<std::size_t>());
        }
        if (root.contains("appearance") && root.at("appearance").is_object()) {
            const json& look = root.at("appearance");
            core::Appearance appearance;
            appearance.material = look.value("material", std::string());
            if (core::findMaterial(appearance.material) == nullptr) {
                appearance.material.clear();  // a material this version does not know
            }
            if (look.contains("color")) {
                appearance.color = 0xFF000000u | (look.at("color").get<std::uint32_t>() & 0xFFFFFFu);
            }
            loaded.setAppearance(std::move(appearance));
        }
        loaded.markSaved();
        document = std::move(loaded);
        return true;
    } catch (const FormatError& failure) {
        error = failure.what();
    } catch (const json::exception& failure) {
        error = std::string("the file is damaged: ") + failure.what();
    }
    return false;
}

bool save(const Document& document, const std::string& path, std::string& error) {
    std::ofstream file(pathOf(path), std::ios::binary | std::ios::trunc);
    if (!file) {
        error = "the file could not be opened for writing";
        return false;
    }
    file << toJson(document);
    file.close();
    if (!file) {
        error = "writing the file failed";
        return false;
    }
    return true;
}

bool load(const std::string& path, Document& document, std::string& error) {
    std::ifstream file(pathOf(path), std::ios::binary);
    if (!file) {
        error = "the file could not be opened";
        return false;
    }
    std::ostringstream text;
    text << file.rdbuf();
    return fromJson(text.str(), document, error);
}

}  // namespace ctrl3d::io
