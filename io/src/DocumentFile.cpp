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
    {ConstraintType::TangentArc, "TangentArc"},       {ConstraintType::PointOnLine, "PointOnLine"},
    {ConstraintType::Distance, "Distance"},           {ConstraintType::LineDistance, "LineDistance"},
    {ConstraintType::Angle, "Angle"},                 {ConstraintType::EdgeDistance, "EdgeDistance"},
    {ConstraintType::EdgeAngle, "EdgeAngle"},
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
        json fixed = {{"kind", pointKindName(ref.kind)}, {"index", -1}, {"at", {ref.at.x, ref.at.y}}};
        if (ref.model.part != ctrl3d::core::ModelRef::Part::None) {
            fixed["model"] = {{"edge", ref.model.edge}, {"part", static_cast<int>(ref.model.part)}};
        }
        return fixed;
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
        if (value.contains("model") && value.at("model").is_object()) {
            const json& model = value.at("model");
            const int part = model.value("part", 0);
            if (part >= 1 && part <= 4) {
                ref.model.part = static_cast<ctrl3d::core::ModelRef::Part>(part);
                ref.model.edge = model.value("edge", -1);
            }
        }
    }
    return ref;
}

json sketchJson(const Sketch& sketch) {
    json lines = json::array();
    for (const SketchLine& line : sketch.lines) {
        json item = {line.a.x, line.a.y, line.b.x, line.b.y};
        if (line.construction) {
            item.push_back(1);
        }
        lines.push_back(std::move(item));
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
            if (constraint.sector != 0) {
                item["sector"] = constraint.sector;
            }
            if (constraint.driven) {
                item["driven"] = true;
            }
            if (constraint.axis.x != 0.0 || constraint.axis.y != 0.0) {
                item["axis"] = {constraint.axis.x, constraint.axis.y};
            }
        }
        constraints.push_back(std::move(item));
    }
    json result = {{"plane", planeName(sketch.plane)},
                   {"offset", sketch.offset},
                   {"flipped", sketch.flipped},
                   {"lines", std::move(lines)},
                   {"circles", std::move(circles)},
                   {"arcs", std::move(arcs)},
                   {"constraints", std::move(constraints)}};
    if (sketch.supportFace >= 0) {
        result["supportFace"] = sketch.supportFace;
    }
    if (sketch.frame) {
        result["frame"] = {{"origin", sketch.frame->origin},
                           {"x", sketch.frame->x},
                           {"y", sketch.frame->y}};
    }
    return result;
}

Sketch sketchFrom(const json& value) {
    Sketch sketch;
    sketch.plane = planeFrom(value.at("plane").get<std::string>());
    sketch.offset = value.value("offset", 0.0);
    sketch.flipped = value.value("flipped", false);
    sketch.supportFace = value.value("supportFace", -1);
    if (value.contains("frame")) {
        const json& frame = value.at("frame");
        sketch.frame = core::makeFrame(frame.at("origin").get<std::array<double, 3>>(),
                                       frame.at("x").get<std::array<double, 3>>(),
                                       frame.at("y").get<std::array<double, 3>>());
        if (!sketch.frame) {
            throw FormatError("the axes of a sketch plane do not span a plane");
        }
    }
    for (const json& line : value.value("lines", json::array())) {
        // Four numbers, and a fifth that is 1 for a construction line.
        if (!line.is_array() || (line.size() != 4 && line.size() != 5)) {
            throw FormatError("a sketch line needs four numbers");
        }
        sketch.lines.push_back({{line[0].get<double>(), line[1].get<double>()},
                                {line[2].get<double>(), line[3].get<double>()},
                                line.size() == 5 && line[4].get<double>() != 0.0});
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
            constraint.sector = item.value("sector", 0) & 3;
            constraint.driven = item.value("driven", false);
            const json axis = item.value("axis", json::array({0.0, 0.0}));
            if (axis.is_array() && axis.size() == 2) {
                constraint.axis = {axis[0].get<double>(), axis[1].get<double>()};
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
    if (!feature.faces.empty()) {
        item["faces"] = feature.faces;
    }
    if (!feature.sketches.empty()) {
        item["sketches"] = feature.sketches;
    }
    if (!feature.sources.empty()) {
        item["sources"] = feature.sources;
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
    if (item.contains("faces")) {
        feature.faces = item.at("faces").get<std::vector<int>>();
    }
    if (item.contains("sketches")) {
        feature.sketches = item.at("sketches").get<std::vector<FeatureId>>();
    }
    if (item.contains("sources")) {
        feature.sources = item.at("sources").get<std::vector<FeatureId>>();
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
                 {"type", document.type() == DocumentType::Assembly ? "Assembly" : "Part"},
                 {"name", document.name()},
                 {"units", "mm"},
                 {"rollback", document.rollback()},
                 {"features", std::move(features)}};
    if (document.type() == DocumentType::Assembly) {
        json components = json::array();
        for (const core::Component& component : document.components()) {
            json item = {{"id", component.id},
                         {"name", component.name},
                         {"path", component.path},
                         {"placement", component.placement.m}};
            if (component.color != 0) {
                item["color"] = component.color & 0xFFFFFFu;
            }
            if (component.fixed) {
                item["fixed"] = true;
            }
            if (component.hidden) {
                item["hidden"] = true;
            }
            components.push_back(std::move(item));
        }
        root["components"] = std::move(components);
        json mates = json::array();
        const auto anchorJson = [](const core::MateAnchor& anchor) {
            json value = {{"component", anchor.component},
                          {"kind", anchor.kind == core::MateAnchor::Kind::Axis ? "Axis" : "Plane"},
                          {"point", anchor.point},
                          {"direction", anchor.direction}};
            if (anchor.radius > 0.0) {
                value["radius"] = anchor.radius;
            }
            return value;
        };
        for (const core::Mate& mate : document.mates()) {
            json item = {{"id", mate.id},
                         {"name", mate.name},
                         {"type", core::toString(mate.type)},
                         {"a", anchorJson(mate.a)},
                         {"b", anchorJson(mate.b)}};
            if (mate.type == core::Mate::Type::Distance) {
                item["distance"] = mate.distance;
            }
            if (mate.type == core::Mate::Type::Angle) {
                item["angle"] = mate.angle;
            }
            if (mate.aligned) {
                item["aligned"] = true;
            }
            if (mate.suppressed) {
                item["suppressed"] = true;
            }
            mates.push_back(std::move(item));
        }
        if (!mates.empty()) {
            root["mates"] = std::move(mates);
        }
        json joints = json::array();
        for (const core::Joint& joint : document.joints()) {
            json item = json::object();
            item["id"] = joint.id;
            item["name"] = joint.name;
            item["type"] = core::toString(joint.type);
            item["base"] = joint.base;
            item["moving"] = joint.moving;
            item["point"] = joint.point;
            item["direction"] = joint.direction;
            item["rest"] = joint.rest.m;
            item["value"] = joint.value;
            item["low"] = joint.low;
            item["high"] = joint.high;
            if (joint.driver != 0) {
                item["driver"] = joint.driver;
                item["ratio"] = joint.ratio;
                item["offset"] = joint.offset;
            }
            joints.push_back(std::move(item));
        }
        if (!joints.empty()) {
            root["joints"] = std::move(joints);
        }
        json poses = json::array();
        for (const core::Pose& pose : document.poses()) {
            json values = json::array();
            for (const auto& [id, value] : pose.values) {
                values.push_back({{"joint", id}, {"value", value}});
            }
            poses.push_back({{"id", pose.id}, {"name", pose.name}, {"seconds", pose.seconds}, {"values", std::move(values)}});
        }
        if (!poses.empty()) {
            root["poses"] = std::move(poses);
        }
    }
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
    if (!document.faceColors().empty()) {
        json colors = json::array();
        for (const auto& [face, color] : document.faceColors()) {
            colors.push_back({face, color & 0xFFFFFFu});
        }
        root["faceColors"] = std::move(colors);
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
        const std::string type = root.value("type", "Part");
        if (type != "Part" && type != "Assembly") {
            throw FormatError("this kind of document is not supported");
        }
        const bool isAssembly = type == "Assembly";

        std::vector<Feature> features;
        for (const json& item : root.value("features", json::array())) {
            features.push_back(featureFrom(item));
        }
        Document loaded(isAssembly ? DocumentType::Assembly : DocumentType::Part,
                        root.value("name", std::string(isAssembly ? "Assembly1" : "Part1")));
        if (!loaded.restore(std::move(features))) {
            throw FormatError("two features share an id");
        }
        if (root.contains("rollback")) {
            loaded.setRollback(root.at("rollback").get<std::size_t>());
        }
        if (isAssembly) {
            std::vector<core::Component> components;
            for (const json& item : root.value("components", json::array())) {
                core::Component component;
                component.id = item.at("id").get<core::ComponentId>();
                component.name = item.value("name", std::string());
                component.path = item.at("path").get<std::string>();
                const json placement = item.value("placement", json::array());
                if (!placement.is_array() || placement.size() != 12) {
                    throw FormatError("a component placement needs twelve numbers");
                }
                for (std::size_t i = 0; i < 12; ++i) {
                    component.placement.m[i] = placement[i].get<double>();
                }
                if (item.contains("color")) {
                    component.color =
                        0xFF000000u | (item.at("color").get<std::uint32_t>() & 0xFFFFFFu);
                }
                component.fixed = item.value("fixed", false);
                component.hidden = item.value("hidden", false);
                components.push_back(std::move(component));
            }
            std::vector<core::Mate> mates;
            const auto anchorFrom = [](const json& value) {
                core::MateAnchor anchor;
                anchor.component = value.at("component").get<core::ComponentId>();
                anchor.kind = value.value("kind", std::string("Plane")) == "Axis"
                                  ? core::MateAnchor::Kind::Axis
                                  : core::MateAnchor::Kind::Plane;
                const json point = value.value("point", json::array());
                const json direction = value.value("direction", json::array());
                if (!point.is_array() || point.size() != 3 || !direction.is_array() ||
                    direction.size() != 3) {
                    throw FormatError("a mate needs a point and a direction on each side");
                }
                for (std::size_t i = 0; i < 3; ++i) {
                    anchor.point[i] = point[i].get<double>();
                    anchor.direction[i] = direction[i].get<double>();
                }
                anchor.radius = value.value("radius", 0.0);
                return anchor;
            };
            for (const json& item : root.value("mates", json::array())) {
                core::Mate mate;
                mate.id = item.at("id").get<core::MateId>();
                mate.name = item.value("name", std::string());
                const std::string kind = item.value("type", std::string("Coincident"));
                if (!core::mateTypeFromString(kind, mate.type)) {
                    throw FormatError("unknown mate type '" + kind + "'");
                }
                mate.angle = item.value("angle", 0.0);
                mate.a = anchorFrom(item.at("a"));
                mate.b = anchorFrom(item.at("b"));
                mate.distance = item.value("distance", 0.0);
                mate.aligned = item.value("aligned", false);
                mate.suppressed = item.value("suppressed", false);
                if (mate.id == 0) {
                    throw FormatError("a mate has no id");
                }
                mates.push_back(std::move(mate));
            }
            if (!loaded.setAssembly(std::move(components), std::move(mates))) {
                throw FormatError("two components or two mates share an id");
            }
            std::vector<core::Joint> joints;
            for (const json& item : root.value("joints", json::array())) {
                core::Joint joint;
                joint.id = item.at("id").get<core::JointId>();
                joint.name = item.value("name", std::string());
                const std::string kind = item.value("type", std::string("Revolute"));
                if (!core::jointTypeFromString(kind, joint.type)) {
                    throw FormatError("unknown joint type '" + kind + "'");
                }
                joint.base = item.at("base").get<core::ComponentId>();
                joint.moving = item.at("moving").get<core::ComponentId>();
                joint.point = item.at("point").get<std::array<double, 3>>();
                joint.direction = item.at("direction").get<std::array<double, 3>>();
                joint.rest.m = item.at("rest").get<std::array<double, 12>>();
                joint.value = item.value("value", 0.0);
                joint.low = item.value("low", -180.0);
                joint.high = item.value("high", 180.0);
                joint.driver = item.value("driver", core::JointId{0});
                joint.ratio = item.value("ratio", 1.0);
                joint.offset = item.value("offset", 0.0);
                joints.push_back(std::move(joint));
            }
            if (!loaded.setJoints(std::move(joints))) {
                throw FormatError("two joints share an id or move the same component");
            }
            std::vector<core::Pose> poses;
            for (const json& item : root.value("poses", json::array())) {
                core::Pose pose;
                pose.id = item.at("id").get<core::PoseId>();
                pose.name = item.value("name", std::string());
                pose.seconds = item.value("seconds", 1.0);
                for (const json& value : item.value("values", json::array())) {
                    pose.values.emplace_back(value.at("joint").get<core::JointId>(), value.at("value").get<double>());
                }
                poses.push_back(std::move(pose));
            }
            if (!loaded.setPoses(std::move(poses))) {
                throw FormatError("two poses share an id");
            }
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
        if (root.contains("faceColors") && root.at("faceColors").is_array()) {
            std::map<int, std::uint32_t> colors;
            for (const json& entry : root.at("faceColors")) {
                if (entry.is_array() && entry.size() == 2 && entry[0].is_number_integer() && entry[1].is_number_integer()) {
                    colors[entry[0].get<int>()] = 0xFF000000u | (entry[1].get<std::uint32_t>() & 0xFFFFFFu);
                }
            }
            loaded.setFaceColors(std::move(colors));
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

namespace {

// Component paths are absolute in memory and relative to the assembly file
// on disk, so an assembly can be moved together with its parts.
std::string utf8Of(const std::filesystem::path& path) {
    const std::u8string text = path.generic_u8string();
    return std::string(text.begin(), text.end());
}

// Also the files of Import features in parts.
Document withComponentPaths(const Document& document, const std::string& filePath, bool toRelative) {
    Document copy = document;
    std::error_code ignored;
    const std::filesystem::path folder =
        std::filesystem::absolute(pathOf(filePath), ignored).parent_path();
    const auto convert = [&](std::string& path) {
        if (path.empty()) {
            return;
        }
        const std::filesystem::path original = pathOf(path);
        if (toRelative) {
            if (original.is_absolute()) {
                std::error_code failed;
                const std::filesystem::path relative = std::filesystem::relative(original, folder, failed);
                if (!failed && !relative.empty()) {
                    path = utf8Of(relative);
                }
            }
        } else if (original.is_relative()) {
            path = utf8Of((folder / original).lexically_normal());
        }
    };

    if (copy.type() == DocumentType::Assembly) {
        std::vector<core::Component> components = copy.components();
        for (core::Component& component : components) {
            convert(component.path);
        }
        copy.restoreComponents(std::move(components));
        return copy;
    }
    bool anyImport = false;
    for (const Feature& feature : copy.features()) {
        anyImport = anyImport || (feature.type == FeatureType::Import && !feature.path.empty());
    }
    if (anyImport) {
        const std::size_t rollback = copy.rollback();
        std::vector<Feature> features(copy.features().begin() +
                                          static_cast<std::ptrdiff_t>(Document::kBaseFeatureCount),
                                      copy.features().end());
        for (Feature& feature : features) {
            if (feature.type == FeatureType::Import) {
                convert(feature.path);
            }
        }
        if (copy.restore(std::move(features))) {
            copy.setRollback(rollback);
        } else {
            copy = document;
        }
    }
    return copy;
}

}  // namespace

bool save(const Document& document, const std::string& path, std::string& error) {
    std::ofstream file(pathOf(path), std::ios::binary | std::ios::trunc);
    if (!file) {
        error = "the file could not be opened for writing";
        return false;
    }
    file << toJson(withComponentPaths(document, path, true));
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
    if (!fromJson(text.str(), document, error)) {
        return false;
    }
    document = withComponentPaths(document, path, false);
    document.markSaved();
    return true;
}

}  // namespace ctrl3d::io
