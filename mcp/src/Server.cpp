#include "ctrl3d/mcp/Server.h"

#include <cmath>
#include <cstdio>
#include <algorithm>
#include <fstream>
#include <chrono>
#include <filesystem>
#include <array>
#include <functional>
#include <istream>
#include <map>
#include <optional>
#include <set>
#include <sstream>
#include <ostream>
#include <stdexcept>
#include <string_view>
#include <vector>

#include <nlohmann/json.hpp>

#include "ctrl3d/core/SteelStudy.h"
#include "ctrl3d/core/Document.h"
#include "ctrl3d/core/History.h"
#include "ctrl3d/core/Motion.h"
#include "ctrl3d/core/MotionStudy.h"
#include "ctrl3d/core/GCodeJob.h"
#include "ctrl3d/core/Gear.h"
#include "ctrl3d/io/GearFiles.h"
#include "ctrl3d/io/JointFiles.h"
#include "ctrl3d/core/Robot.h"
#include "ctrl3d/io/RobotFiles.h"
#include "ctrl3d/io/SignalFiles.h"
#include "ctrl3d/core/VirtualDrive.h"
#include "ctrl3d/geom/IfcExport.h"
#include "ctrl3d/geom/StepImport.h"
#include "ctrl3d/geom/Weldment.h"
#include "ctrl3d/geom/Commissioning.h"
#include "ctrl3d/core/Piping.h"
#include "ctrl3d/core/SteelJoint.h"
#include "ctrl3d/core/Toolbox.h"
#include "ctrl3d/geom/AssemblyModel.h"
#include "ctrl3d/geom/CellCollisions.h"
#include "ctrl3d/geom/Paint.h"
#include "ctrl3d/geom/Gravity.h"
#include "ctrl3d/geom/Collision.h"
#include "ctrl3d/geom/CurveFollow.h"
#include "ctrl3d/geom/DrawingExport.h"
#include "ctrl3d/geom/JointDrawing.h"
#include "ctrl3d/geom/Bill.h"
#include "ctrl3d/geom/NcExport.h"
#include "ctrl3d/geom/DrawingModel.h"
#include "ctrl3d/geom/DxfImport.h"
#include "ctrl3d/geom/Nesting.h"
#include "ctrl3d/geom/Kernel.h"
#include "ctrl3d/geom/Model.h"
#include "ctrl3d/geom/Stl.h"
#include "ctrl3d/geom/Urdf.h"
#include "ctrl3d/io/DocumentFile.h"
#include "ctrl3d/io/Dxf.h"
#include "ctrl3d/io/FreeCadImport.h"
#include "ctrl3d/io/PipeRouteFiles.h"
#include "ctrl3d/io/Xlsx.h"
#include "ctrl3d/view/PathTracer.h"
#include "ctrl3d/view/SimCamera.h"
#include "ctrl3d/view/Video.h"

namespace ctrl3d::mcp {
namespace {

using json = nlohmann::json;
using core::Document;
using core::DocumentType;
using core::Feature;
using core::FeatureId;
using core::FeatureType;

constexpr std::array<std::string_view, 3> kProtocolVersions = {
    "2025-06-18", "2025-03-26", "2024-11-05"};

// JSON-RPC error codes.
constexpr int kParseError = -32700;
constexpr int kInvalidRequest = -32600;
constexpr int kMethodNotFound = -32601;
constexpr int kInvalidParams = -32602;

// Thrown by a tool when the request is well formed but cannot be done.
// It becomes a tool result with isError set, which the agent can read.
struct ToolError : std::runtime_error {
    using std::runtime_error::runtime_error;
};

// Thrown when the arguments do not match the tool's input schema.
struct ParamError : std::runtime_error {
    using std::runtime_error::runtime_error;
};

struct Tool {
    std::string description;
    json inputSchema;
    std::function<json(const json& args)> call;
};

core::motion::Model motionModelFrom(const json& args, const Document& document) {
    namespace mo = core::motion;
    mo::Model model;
    model.name = args.value("name", std::string("Drive"));
    if (!args.contains("elements")) {
        bool found = false;
        for (const auto& m : io::motionModelsOf(document)) {
            if (m.name == model.name) model = m, found = true;
        }
        if (!found) throw ToolError("No motion model " + model.name + " in the open document");
    }
    for (const json& item : args.value("elements", json::array())) {
        mo::Element e;
        if (item.contains("component")) {
            const std::string c = item["component"].get<std::string>();
            if (auto fromPart = io::motionElementOf(document, c)) e = *fromPart;
            e.component = c;
        }
        if (item.contains("type")) {
            const auto type = mo::typeFromName(item["type"].get<std::string>());
            if (!type) throw ParamError("unknown type " + item["type"].get<std::string>());
            if (*type != e.type) e.params.clear(), e.kind.clear();
            e.type = *type;
        } else if (!item.contains("component")) {
            throw ParamError("an element has a 'type' or a 'component'");
        }
        e.kind = item.value("kind", e.kind.empty() ? mo::kindsOf(e.type).front() : e.kind);
        e.from = item.value("from", std::string());
        e.name = item.value("name", e.name);
        const json params = item.value("params", json::object());
        for (const auto& [k, v] : params.items()) e.params[k] = v.get<double>();
        e.tag = item.value("tag", mo::nextTag(model, e.type));
        model.elements.push_back(e);
    }
    return model;
}

json sensorCheckJson(const core::sensor::AxisSetup& setup, const core::sensor::AxisCheck& check) {
    const auto r2 = [](double v) { return std::round(v * 100.0) / 100.0; };
    json list = json::array();
    for (std::size_t i = 0; i < check.sensors.size() && i < setup.sensors.size(); ++i) {
        const auto& c = check.sensors[i];
        const auto& s = setup.sensors[i];
        json item{{"tag", c.tag}, {"role", c.role}, {"type", core::sensor::typeName(s.sensor.type)}, {"at", r2(s.at)}, {"gap", r2(s.gap)},
                  {"component", s.sensor.component}};
        if (s.sensor.type == core::sensor::SensorType::Encoder) {
            item["resolution"] = c.resolution;
            item["frequency"] = r2(c.frequency);
        } else if (s.sensor.switching()) {
            item["reaches"] = c.reaches;
            item["onPlus"] = r2(c.onPlus);
            item["onMinus"] = r2(c.onMinus);
            item["offPlus"] = r2(c.offPlus);
            item["offMinus"] = r2(c.offMinus);
            item["pulse"] = r2(c.pulse);
            if (c.role == "limit-" || c.role == "limit+") item["stop"] = r2(c.stop), item["margin"] = r2(c.margin);
        }
        list.push_back(item);
    }
    return json{{"axis", setup.axis},
                {"cam", setup.cam},
                {"soft", {setup.softMin, setup.softMax}},
                {"hard", {setup.hardMin, setup.hardMax}},
                {"stoppingDistance", r2(check.stoppingDistance)},
                {"sensors", list},
                {"warnings", check.warnings}};
}

// A pinned joint under a force along its beam.
json alongJson(const core::AlongCheck& along) {
    json rows = json::array(), together = json::array();
    for (const auto& row : along.rows) {
        json one = {{"name", row.name}, {"clause", row.clause}};
        if (row.pull > 0.0) one["pull"] = row.pull;
        if (row.push > 0.0) one["push"] = row.push;
        rows.push_back(std::move(one));
    }
    for (const auto& row : along.together) together.push_back({{"name", row.name}, {"use", row.use}, {"clause", row.clause}});
    return json{{"N_t_Rd", along.pull}, {"governs_pull", along.governsPull}, {"N_c_Rd", along.push}, {"governs_push", along.governsPush},
                {"parts", rows}, {"with_shear", together}};
}

// A beam on a girder's web: 'girder' {kind, size, grade, drop, first, notch_top, notch_bottom, notch_length, opposite}.
// On a column's: 'column_web' {kind, size, grade, first, flange_width, trim_length, opposite}.
core::GirderSupport girderOf(const json& args) {
    core::GirderSupport g;
    if (args.contains("column_web")) {
        if (args.contains("girder")) throw ParamError("Give 'girder' or 'column_web', not both");
        g.upright = true;
        g.kind = core::ToolboxKind::WideBeamB;
        g.size = "300";
    } else if (!args.contains("girder")) {
        return g;
    }
    const json& in = args[g.upright ? "column_web" : "girder"];
    if (!in.is_object() && g.upright) throw ParamError("'column_web' is {kind, size, grade, first, flange_width, trim_length, opposite}");
    if (!in.is_object()) throw ParamError("'girder' is {kind, size, grade, drop, first, notch_top, notch_bottom, notch_length}");
    g.on = true;
    if (in.contains("kind")) {
        const core::ToolboxEntry* entry = core::findToolboxKind(in.value("kind", std::string()));
        if (entry == nullptr) throw ParamError(std::string("Unknown 'kind' of the ") + (g.upright ? "column" : "girder") + "; toolbox_list names them");
        g.kind = entry->kind;
    }
    g.size = in.value("size", g.size);
    g.grade = in.value("grade", g.grade);
    g.drop = in.value("drop", 0.0);
    g.first = in.value("first", 0.0);
    g.notchTop = in.value("notch_top", 0.0);
    g.notchBottom = in.value("notch_bottom", 0.0);
    g.notchLength = in.value(g.upright ? "trim_length" : "notch_length", 0.0);
    g.trim = in.value("flange_width", 0.0);
    if (in.contains("opposite")) {
        const json& other = in["opposite"];
        if (!other.is_object()) throw ParamError("'opposite' is {shear, axial}");
        g.both = true;
        g.otherShear = other.value("shear", 0.0);
        g.otherAxial = other.value("axial", 0.0);
    }
    return g;
}
json girderJson(const core::GirderCheck& on) {
    json out = on.upright ? json{{"flange_width", on.trim}, {"trim_length", on.length}, {"first", on.first}, {"web_to_trim_end", on.reach}, {"fits", on.clash.empty()},
                                 {"trimmed_bending", on.notchBending}, {"web_shear", on.webShear}, {"web_bearing", on.webBearing}, {"web_out_of_plane", on.webOut}}
                          : json{{"notch_top", on.top}, {"notch_bottom", on.bottom}, {"notch_length", on.length}, {"first", on.first}, {"height_left", on.left},
                {"web_to_notch_end", on.reach}, {"fits", on.clash.empty()}, {"notch_shear", on.notchShear}, {"notch_tearing", on.notchTearing},
                {"notch_bending", on.notchBending}, {"length_limit", on.lengthLimit}, {"depth_limit", on.depthLimit},
                {"web_shear", on.webShear}, {"web_bearing", on.webBearing}, {"web_out_of_plane", on.webOut}};
    if (on.both) out["both"] = {{"shear_on_web", on.onWeb}, {"across_web", on.across}, {"web_use", on.webUse}, {"opposite_use", on.otherUse}, {"opposite_decides", on.otherDecides}};
    return out;
}

json objectSchema(json properties = json::object(), json required = json::array()) {
    return {{"type", "object"},
            {"properties", std::move(properties)},
            {"required", std::move(required)},
            {"additionalProperties", false}};
}

FeatureId requireId(const json& args, const char* key = "id") {
    if (!args.contains(key) || !args[key].is_number_unsigned()) {
        throw ParamError(std::string("'") + key + "' must be a feature id (positive integer)");
    }
    return args[key].get<FeatureId>();
}

double requirePositive(const json& args, const char* key) {
    if (!args.contains(key) || !args[key].is_number() || args[key].get<double>() <= 0.0) {
        throw ParamError(std::string("'") + key + "' must be a positive number (millimetres)");
    }
    return args[key].get<double>();
}

}  // namespace

struct Server::Impl {
    Document document;
    geom::FaceColorTrack faceColours;
    core::History history;
    std::unique_ptr<geom::Kernel> kernel = geom::createKernel();
    // What the last build made, feature by feature: a change rebuilds only from where it is.
    geom::BuildCache buildCache;
    geom::Shape shape;
    geom::AssemblyBuilder assemblyBuilder{
        *kernel, [](const std::string& path, Document& out, std::string& error) {
            return io::load(path, out, error);
        }};
    geom::DrawingBuilder drawingBuilder{
        *kernel, [](const std::string& path, Document& out, std::string& error) {
            return io::load(path, out, error);
        }};
    std::map<std::string, Tool> tools;
    std::vector<std::string> toolOrder;

    Impl() {
        // The views' projections kept on disk where CTRL3D_PROJECTION_CACHE names a folder.
        if (const char* folder = std::getenv("CTRL3D_PROJECTION_CACHE"); folder != nullptr && *folder != '\0') {
            drawingBuilder.setProjectionCache(folder);
        }
        registerTools();
    }

    void add(std::string name, std::string description, json schema,
             std::function<json(const json&)> call) {
        toolOrder.push_back(name);
        tools.emplace(std::move(name),
                      Tool{std::move(description), std::move(schema), std::move(call)});
    }

    json featureJson(const Feature& feature) const {
        json params = json::object();
        for (const auto& [key, value] : feature.params) {
            params[key] = value;
        }
        json result = {{"id", feature.id},
                       {"type", std::string(core::toString(feature.type))},
                       {"name", feature.name},
                       {"suppressed", feature.suppressed},
                       {"active", document.isActive(feature.id)},
                       {"params", std::move(params)}};
        if (!feature.sources.empty()) {
            result["features"] = feature.sources;
        }
        if (!feature.faces.empty()) {
            result["faces"] = feature.faces;
        }
        if (feature.sketch) {
            const core::Sketch& sketch = *feature.sketch;
            json lines = json::array();
            for (const core::SketchLine& line : sketch.lines) {
                json item = {line.a.x, line.a.y, line.b.x, line.b.y};
                if (line.construction) {
                    item.push_back(1);
                }
                lines.push_back(std::move(item));
            }
            json circles = json::array();
            for (const core::SketchCircle& circle : sketch.circles) {
                circles.push_back({circle.center.x, circle.center.y, circle.radius});
            }
            const char* plane = sketch.plane == core::SketchPlane::Top     ? "Top"
                                : sketch.plane == core::SketchPlane::Right ? "Right"
                                                                           : "Front";
            const core::SketchFrame frame = core::frameOf(sketch);
            result["sketch"] = {{"plane", sketch.frame ? "Inclined" : plane},
                                {"frame", {{"origin", frame.origin}, {"x", frame.x}, {"y", frame.y},
                                           {"normal", frame.normal}}},
                                {"offset", sketch.offset},
                                {"flipped", sketch.flipped},
                                {"lines", std::move(lines)},
                                {"circles", std::move(circles)},
                                {"arcs", sketch.arcs.size()},
                                {"closedProfiles", core::findProfiles(sketch).size()}};
        }
        if (!feature.edges.empty()) {
            result["edges"] = feature.edges;
        }
        if (!feature.path.empty()) {
            result["path"] = feature.path;
        }
        return result;
    }

    // Rebuilds the solid from the feature tree and describes the result.
    static json poseJson(const core::Pose& pose) {
        json values = json::array();
        for (const auto& [id, value] : pose.values) {
            values.push_back({{"joint", id}, {"value", value}});
        }
        json out = {{"id", pose.id}, {"name", pose.name}, {"seconds", pose.seconds}, {"values", std::move(values)},
                    {"hold", pose.hold}, {"arrive", core::toString(pose.arrive)}, {"straight", pose.straight}};
        if (pose.straight) {
            out["component"] = pose.tip;
            out["tool"] = pose.tool.m;
        }
        return out;
    }

    static json jointJson(const core::Joint& joint) {
        return {{"id", joint.id},
                {"name", joint.name},
                {"type", core::toString(joint.type)},
                {"base", joint.base},
                {"moving", joint.moving},
                {"point", joint.point},
                {"direction", joint.direction},
                {"value", joint.value},
                {"low", joint.low},
                {"high", joint.high},
                {"speed", joint.speed},
                {"driver", joint.driver},
                {"ratio", joint.ratio},
                {"offset", joint.offset},
                {"unit", joint.type == core::Joint::Type::Revolute ? "deg" : "mm"}};
    }

    // Each part's component colour (0xFFRRGGBB, 0 none), for a camera's picture.
    std::vector<std::uint32_t> partColors(const geom::AssemblyResult& built) const {
        std::vector<std::uint32_t> out;
        for (const auto& part : built.parts) {
            const auto* c = document.findComponent(part.component);
            out.push_back(c && c->color != 0 ? (0xFF000000u | (c->color & 0xFFFFFFu)) : 0u);
        }
        return out;
    }

    static json componentJson(const core::Component& component) {
        json result = {{"id", component.id},
                       {"name", component.name},
                       {"path", component.path},
                       {"placement", component.placement.m},
                       {"fixed", component.fixed},
                       {"hidden", component.hidden}};
        if (component.color != 0) {
            char color[8];
            std::snprintf(color, sizeof(color), "#%06X", component.color & 0xFFFFFFu);
            result["color"] = color;
        }
        return result;
    }

    static json anchorJson(const core::MateAnchor& anchor) {
        json value = {{"component", anchor.component},
                      {"kind", core::toString(anchor.kind)},
                      {"point", anchor.point},
                      {"direction", anchor.direction}};
        if (anchor.radius > 0.0) {
            value["radius"] = anchor.radius;
        }
        return value;
    }

    static json mateJson(const core::Mate& mate) {
        return {{"id", mate.id},
                {"name", mate.name},
                {"type", core::toString(mate.type)},
                {"a", anchorJson(mate.a)},
                {"b", anchorJson(mate.b)},
                {"distance", mate.distance},
                {"angle", mate.angle},
                {"aligned", mate.aligned},
                {"suppressed", mate.suppressed}};
    }

    core::MateAnchor readAnchor(const json& value, core::MateAnchor::Kind kind) const {
        if (!value.is_object() || !value.contains("component") ||
            !value["component"].is_number_unsigned() || !value.contains("point") ||
            !value["point"].is_array() || value["point"].size() != 3) {
            throw ParamError("a mate side needs 'component', 'point' [x,y,z] and 'direction' [x,y,z]");
        }
        core::MateAnchor anchor;
        anchor.kind = kind;
        if (value.contains("kind") && (!value["kind"].is_string() || !core::anchorKindFromString(value["kind"].get<std::string>(), anchor.kind))) {
            throw ParamError("'kind' of a mate side must be Plane, Axis, Line or Point");
        }
        const bool aims = anchor.kind != core::MateAnchor::Kind::Point;
        if (aims && (!value.contains("direction") || !value["direction"].is_array() || value["direction"].size() != 3)) {
            throw ParamError("a mate side needs 'direction' [x,y,z] unless its kind is Point");
        }
        anchor.component = value["component"].get<core::ComponentId>();
        if (document.findComponent(anchor.component) == nullptr) {
            throw ToolError("No component with this id");
        }
        for (std::size_t i = 0; i < 3; ++i) {
            if (!value["point"][i].is_number() || (aims && !value["direction"][i].is_number())) {
                throw ParamError("'point' and 'direction' must be numbers");
            }
            anchor.point[i] = value["point"][i].get<double>();
            if (aims) {
                anchor.direction[i] = value["direction"][i].get<double>();
            }
        }
        if (value.contains("radius") && value["radius"].is_number() && value["radius"].get<double>() > 0.0) {
            anchor.radius = value["radius"].get<double>();
        }
        return anchor;
    }

    const core::Component& requireComponent(const json& args) const {
        if (!args.contains("id") || !args["id"].is_number_unsigned()) {
            throw ParamError("'id' must be a component id");
        }
        const core::Component* component =
            document.findComponent(args["id"].get<core::ComponentId>());
        if (component == nullptr) {
            throw ToolError("No component with this id");
        }
        return *component;
    }

    // Reads "placement" (twelve numbers, the rows of [R | t]) or "position"
    // ([x, y, z], keeping the rotation) into a placement.
    static void readPlacement(const json& args, core::Transform& placement) {
        if (args.contains("placement")) {
            const json& value = args["placement"];
            if (!value.is_array() || value.size() != 12) {
                throw ParamError("'placement' must be twelve numbers: the rows of [R | t]");
            }
            for (std::size_t i = 0; i < 12; ++i) {
                if (!value[i].is_number()) {
                    throw ParamError("'placement' must be twelve numbers: the rows of [R | t]");
                }
                placement.m[i] = value[i].get<double>();
            }
        }
        if (args.contains("position")) {
            const json& value = args["position"];
            if (!value.is_array() || value.size() != 3 || !value[0].is_number() ||
                !value[1].is_number() || !value[2].is_number()) {
                throw ParamError("'position' must be [x, y, z] in mm");
            }
            placement.m[3] = value[0].get<double>();
            placement.m[7] = value[1].get<double>();
            placement.m[11] = value[2].get<double>();
        }
    }

    // Rebuilds the solid from the feature tree and describes the result.
    // A study from a tool's arguments: the one kept under 'name', changed by what is given.
    core::study::Study studyFrom(const json& args) {
        namespace st = core::study;
        st::Study s;
        s.name = args.value("name", std::string("Study"));
        const auto kept = document.properties().find(std::string(st::kStudyProperty) + s.name);
        if (kept != document.properties().end()) {
            if (auto found = st::studyFromText(kept->second)) s = *found;
        }
        if (args.value("poses", false)) s.drive.clear(), s.program.clear(), s.gcode.clear();
        s.drive = args.value("drive", s.drive);
        s.program = args.value("program", s.program);
        s.gcode = args.value("gcode", s.gcode);
        if (args.contains("drive")) s.program = args.value("program", std::string()), s.gcode = args.value("gcode", std::string());
        if (args.contains("program")) s.gcode = args.value("gcode", std::string());
        s.fps = args.value("fps", s.fps);
        if (args.contains("profile")) {
            const json& p = args["profile"];
            auto& m = s.profile;
            m.element = p.value("element", m.element);
            m.distance = p.value("distance", m.distance);
            m.speed = p.value("speed", m.speed);
            m.accel = p.value("accel", m.accel);
            m.ramp = p.value("ramp", m.ramp);
            m.jerk = p.value("jerk", m.jerk);
            m.dwell = p.value("dwell", m.dwell);
            m.back = p.value("back", m.back);
            m.cycles = p.value("cycles", m.cycles);
            m.run = p.value("run", m.run);
        }
        if (args.contains("bindings")) {
            s.bindings.clear();
            for (const json& b : args["bindings"]) {
                st::Binding bind;
                const json& j = b.value("joint", json());
                if (j.is_number_integer()) bind.joint = j.get<core::JointId>();
                else if (j.is_string()) {
                    for (const core::Joint& each : document.joints()) {
                        if (each.name == j.get<std::string>()) bind.joint = each.id;
                    }
                }
                if (document.findJoint(bind.joint) == nullptr) throw ToolError("No joint " + j.dump() + " in the assembly");
                bind.element = b.value("element", std::string());
                bind.quantity = b.value("quantity", std::string("position"));
                bind.scale = b.value("scale", 1.0);
                bind.offset = b.value("offset", 0.0);
                s.bindings.push_back(bind);
            }
        }
        const auto componentNamed = [&](const json& n) -> core::ComponentId {
            if (n.is_number_integer()) return n.get<core::ComponentId>();
            for (const auto& c : document.components()) {
                if (c.name == n.get<std::string>()) return c.id;
            }
            throw ToolError("No component " + n.dump() + " in the assembly");
        };
        const auto vec = [](const json& a, const char* what) {
            if (!a.is_array() || a.size() != 3) throw ToolError(std::string("'") + what + "' is [x, y, z]");
            return std::array<double, 3>{a[0].get<double>(), a[1].get<double>(), a[2].get<double>()};
        };
        if (args.contains("rolls")) {
            s.rolls.clear();
            for (const json& r : args["rolls"]) {
                st::Roll roll;
                roll.component = componentNamed(r.at("component"));
                roll.point = vec(r.at("point"), "point");
                roll.direction = vec(r.value("direction", json::array({0, 0, 1})), "direction");
                roll.diameter = r.value("diameter", 100.0);
                if (roll.diameter <= 0) throw ToolError("A roll's 'diameter' (as drawn) must be more than 0");
                s.rolls.push_back(roll);
            }
        }
        if (args.contains("belts")) {
            s.belts.clear();
            for (const json& b : args["belts"]) {
                st::Belt belt;
                belt.element = b.value("element", std::string());
                belt.a = vec(b.at("a"), "a");
                belt.b = vec(b.at("b"), "b");
                belt.normal = vec(b.value("normal", json::array({0, 0, 1})), "normal");
                belt.radius = b.value("radius", 50.0);
                belt.scale = b.value("scale", 1.0);
                for (const json& m : b.value("marks", json::array())) {
                    const core::ComponentId id = componentNamed(m);
                    const core::Component* c = document.findComponent(id);
                    belt.marks.push_back({id, st::beltPlace(belt, {c->placement.m[3], c->placement.m[7], c->placement.m[11]})});
                }
                s.belts.push_back(belt);
            }
        }
        return s;
    }
    // Gravity for a robot program's run: a part let go falls onto what is under it (the assembly
    // built the first time it is needed).
    io::FallDistance gravity() {
        auto built = std::make_shared<std::optional<geom::AssemblyResult>>();
        return [this, built](core::ComponentId part, const std::vector<core::Component>& now) {
            if (!*built) *built = assemblyBuilder.build(document);
            return geom::fallDistance(**built, document.components(), now, part);
        };
    }

    // The G-code jobs kept in the assembly.
    std::vector<core::gcode::Job> gcodeJobs() const {
        std::vector<core::gcode::Job> out;
        const std::string prefix = core::gcode::kJobProperty;
        for (const auto& [key, value] : document.properties()) {
            if (key.compare(0, prefix.size(), prefix) != 0) continue;
            if (auto j = core::gcode::jobFromText(value)) out.push_back(*j);
        }
        return out;
    }
    std::optional<core::gcode::Job> gcodeJob(const std::string& name) const {
        for (auto& j : gcodeJobs()) {
            if (j.name == name) return j;
        }
        return std::nullopt;
    }
    // The tool's tip in the world at a frame (none: no tool).
    std::optional<std::array<double, 3>> toolTip(const core::gcode::Job& job, const core::study::Frame& f) const {
        if (job.tool == 0) return std::nullopt;
        const auto now = core::study::componentsAt(document.components(), document.joints(), f);
        for (const auto& c : now) {
            if (c.id == job.tool) return c.placement.apply(job.tip);
        }
        return std::nullopt;
    }

    core::study::Timeline timelineOf(const core::study::Study& s) {
        if (!s.gcode.empty()) {
            const auto job = gcodeJob(s.gcode);
            if (!job) throw ToolError("No G-code job " + s.gcode + " in the assembly");
            return core::gcode::jobRun(*job, document.joints(), s.fps).timeline;
        }
        if (!s.program.empty()) {
            for (const auto& p : io::programsOf(document)) {
                if (p.name != s.program) continue;
                std::string error;
                auto line = io::programTimeline(document, p, s.fps, nullptr, &error, gravity());
                if (!line) throw ToolError(error);
                return *line;
            }
            throw ToolError("No robot program " + s.program + " in the assembly");
        }
        if (s.drive.empty()) return core::study::posesTimeline(document.joints(), document.poses(), s.fps, &document.components());
        for (const auto& m : io::motionModelsOf(document)) {
            if (m.name == s.drive) return core::study::timeline(s, m);
        }
        throw ToolError("No drive train " + s.drive + " in the assembly");
    }
    // The collision map's pairs, for the checker.
    std::vector<geom::CollisionPair> skipped() const {
        std::vector<geom::CollisionPair> out;
        for (const auto& [a, b] : io::skippedPairs(document)) out.push_back({a, b});
        return out;
    }
    // The sensors through a motion: when each switches.
    json studySensors(const core::study::Timeline& line) {
        const auto placedSensors = io::sensorsOf(document);
        json out = json::array();
        if (placedSensors.empty()) return out;
        const auto built = assemblyBuilder.build(document);
        std::vector<std::vector<core::Component>> frames;
        for (const auto& f : line.frames) {
            auto now = core::study::componentsAt(document.components(), document.joints(), f);
            core::study::putAwayHidden(now, document.components());
            frames.push_back(std::move(now));
        }
        std::map<core::ComponentId, std::string> materials;
        for (const auto& c : document.components()) materials[c.id] = io::materialOf(document, c.id);
        const auto tracks = geom::sensorTimeline(built, document.components(), frames, placedSensors, materials);
        for (std::size_t s = 0; s < placedSensors.size(); ++s) {
            json edges = json::array();
            const auto& on = tracks[s].on;
            for (std::size_t k = 0; k < on.size(); ++k) {
                if (k == 0 ? on[k] : on[k] != on[k - 1]) edges.push_back({{"t", line.frames[k].t}, {"on", static_cast<bool>(on[k])}});
            }
            out.push_back({{"tag", placedSensors[s].sensor.tag}, {"component", placedSensors[s].componentName}, {"edges", edges},
                           {"start", !on.empty() && on.front()}, {"end", !on.empty() && on.back()}});
        }
        return out;
    }
    // The pairs of components that run into each other during the motion, and when.
    json studyCollisions(const core::study::Timeline& line) {
        const auto built = assemblyBuilder.build(document);
        geom::CollisionChecker checker;
        std::vector<core::ComponentId> movers;
        std::vector<std::vector<core::Component>> placed;
        for (const auto& f : line.frames) {
            std::vector<core::Component> now = core::study::componentsAt(document.components(), document.joints(), f);
            core::study::putAwayHidden(now, document.components());
            placed.push_back(std::move(now));
        }
        for (std::size_t i = 0; i < document.components().size(); ++i) {
            for (const auto& now : placed) {
                if (!(now[i].placement == placed.front()[i].placement)) {
                    movers.push_back(now[i].id);
                    break;
                }
            }
        }
        std::map<std::pair<core::ComponentId, core::ComponentId>, std::pair<double, double>> when;
        if (!movers.empty()) {
            // What already touches as assembled (a carriage round its rail) is how it is meant to be.
            auto rest = checker.check(built.mesh, built.parts, document.components(), document.components(), movers, {});
            for (const auto& [a, b] : io::skippedPairs(document)) rest.push_back({a, b});  // the collision map
            for (std::size_t k = 0; k < placed.size(); ++k) {
                for (const geom::CollisionPair& p : checker.check(built.mesh, built.parts, document.components(), placed[k], movers, rest)) {
                    const auto key = std::minmax(p.a, p.b);
                // Two links joined by a joint turn into each other at the joint as they are modelled: not a collision.
                bool joined = false;
                for (const auto& j : document.joints()) joined = joined || std::minmax(j.base, j.moving) == key;
                if (joined) continue;
                    auto found = when.find(key);
                    if (found == when.end()) when[key] = {line.frames[k].t, line.frames[k].t};
                    else found->second.second = line.frames[k].t;
                }
            }
        }
        json out = json::array();
        for (const auto& [pair, span] : when) {
            const core::Component* a = document.findComponent(pair.first);
            const core::Component* b = document.findComponent(pair.second);
            out.push_back({{"a", a ? a->name : std::string()}, {"b", b ? b->name : std::string()}, {"from", span.first}, {"to", span.second}});
        }
        return out;
    }
    // Places the robot in 'folder' (robot.json and its meshes) in the open assembly.
    json placeRobotFrom(const std::string& folder, const json& args) {
        std::string name = args.value("name", std::string());
        if (name.empty()) {
            int n = 1;
            while (document.properties().count(std::string(io::kRobotProperty) + "R" + std::to_string(n))) ++n;
            name = "R" + std::to_string(n);
        }
        std::array<double, 3> at{0, 0, 0};
        if (args.contains("position")) at = {args["position"].at(0).get<double>(), args["position"].at(1).get<double>(), args["position"].at(2).get<double>()};
        const std::string meshes = args.value("folder", (std::filesystem::temp_directory_path() / "ctrl3d_robots").string());
        std::string error;
        const auto made = io::placeRobot(document, folder, meshes, name, at, args.value("turn", 0.0), &error);
        if (!made) throw ToolError(error);
        auto components = document.components();
        components.insert(components.end(), made->components.begin(), made->components.end());
        auto properties = document.properties();
        properties[made->property] = made->propertyValue;
        if (!history.execute(document, std::make_unique<core::SetRouteCommand>(std::move(components), document.mates(), properties, "Place robot " + name))) {
            throw ToolError("The robot could not be placed");
        }
        auto joints = document.joints();
        joints.insert(joints.end(), made->joints.begin(), made->joints.end());
        history.execute(document, std::make_unique<core::SetJointsCommand>(std::move(joints), "Robot joints " + name));
        json links = json::array(), axes = json::array();
        for (const auto& c : made->components) links.push_back({{"id", c.id}, {"name", c.name}});
        for (const auto& j : made->joints) axes.push_back({{"id", j.id}, {"name", j.name}, {"low", j.low}, {"high", j.high}, {"follows", j.driver}});
        return json{{"name", name}, {"robot", made->placed.id}, {"components", links}, {"joints", axes}};
    }
    // A kept robot program and its robot, for changing it.
    struct ProgramContext {
        core::robot::Program program;
        io::PlacedRobot placed;
        core::robot::RobotModel model;
        std::string key;
    };
    ProgramContext programContext(const json& args) {
        namespace rb = core::robot;
        if (document.type() != DocumentType::Assembly) throw ToolError("A robot program belongs to an assembly");
        ProgramContext c;
        c.program.name = args.value("name", std::string("Main"));
        c.key = std::string(rb::kProgramProperty) + c.program.name;
        const bool kept = document.properties().count(c.key) > 0;
        if (kept) {
            if (auto p = rb::programFromText(document.properties().at(c.key))) c.program = *p;
        }
        c.program.robot = args.value("robot", c.program.robot);
        bool found = false;
        for (const auto& r : io::robotsOf(document)) {
            if (r.name == c.program.robot) c.placed = r, found = true;
        }
        if (!found) throw ToolError("No robot " + c.program.robot + " in the assembly");
        std::string error;
        auto model = io::loadRobot(c.placed.folder, &error);
        if (!model) throw ToolError(error);
        c.model = *model;
        if (!kept) c.program.tool = c.placed.tool;
        return c;
    }
    void keepProgram(const ProgramContext& c, const std::string& what) {
        auto properties = document.properties();
        core::robot::Program program = c.program;
        core::robot::solveFramedPoints(c.model, program);
        properties[c.key] = core::robot::programText(program);
        history.execute(document, std::make_unique<core::SetRouteCommand>(document.components(), document.mates(), properties, what));
    }
    // The axes a new path starts from: the program's last point, else where the robot stands.
    std::vector<double> lastAxes(const ProgramContext& c) {
        for (auto it = c.program.steps.rbegin(); it != c.program.steps.rend(); ++it) {
            if (const auto* p = c.program.find(it->point)) return p->axes;
        }
        return io::programAxes(document, c.program, c.placed, c.model);
    }
    // The robot library: 'library', else CTRL3D_ROBOTS, else the program's own (its source's in a build).
    static std::string robotLibraryFolder(const json& args) {
        if (args.contains("library")) return args["library"].get<std::string>();
        if (const char* env = std::getenv("CTRL3D_ROBOTS")) return env;
#ifdef CTRL3D_ROBOT_LIBRARY
        return CTRL3D_ROBOT_LIBRARY;
#else
        return "robots";
#endif
    }
    json modelJson() {
        if (document.type() == DocumentType::Assembly) {
            const geom::AssemblyResult built = assemblyBuilder.build(document);
            json result = {{"hasBody", !built.mesh.indices.empty()},
                           {"exactKernel", kernel->isExact()},
                           {"errors", built.errors},
                           {"components", document.components().size()},
                           {"volume", built.volume},
                           {"triangles", built.mesh.indices.size() / 3}};
            if (built.massGrams > 0.0) {
                result["massGrams"] = built.massGrams;
            }
            return result;
        }
        const geom::BuildResult built = geom::buildModel(*kernel, document, 0, &buildCache);
        shape = built.shape;
        json result = {{"hasBody", !shape.isNull()},
                       {"exactKernel", kernel->isExact()},
                       {"errors", built.errors}};
        if (!shape.isNull()) {
            const geom::Mesh mesh = kernel->tessellate(shape);
            const double volume = kernel->volume(shape);
            result["volume"] = volume;
            if (core::densityOf(document.appearance()) > 0.0) {
                result["massGrams"] = core::massGrams(document.appearance(), volume);
            }
            result["faces"] = mesh.triangleFace.empty()
                                  ? 0
                                  : *std::max_element(mesh.triangleFace.begin(),
                                                      mesh.triangleFace.end()) + 1;
            result["edges"] = mesh.edges.size();
            // Colours of single faces go with their faces when a change renumbers them.
            std::map<int, std::uint32_t> colours = document.faceColors();
            if (geom::followFaceColors(mesh, faceColours, colours)) {
                document.setFaceColors(colours);
            }
            if (const int pieces = kernel->solids(shape); pieces > 0) {
                result["solids"] = pieces;
            }
        }
        return result;
    }

    FeatureId addAndReport(std::unique_ptr<core::AddFeatureCommand> command) {
        core::AddFeatureCommand* added = command.get();
        if (!history.execute(document, std::move(command))) {
            throw ToolError("The feature could not be added");
        }
        return added->featureId();
    }

    // Shared by extrude and cut.
    json sweep(const json& args, FeatureType type) {
        const FeatureId sketchId = requireId(args, "sketch");
        const Feature& sketch = requireFeature(sketchId);
        if (!sketch.sketch) {
            throw ToolError("Feature " + std::to_string(sketchId) + " is not a sketch");
        }
        if (core::findProfiles(*sketch.sketch).empty()) {
            throw ToolError("The sketch has no closed profile");
        }
        const double depth = requirePositive(args, "depth");
        std::map<std::string, double> params = {
            {geom::kParamSketch, static_cast<double>(sketchId)}, {geom::kParamDepth, depth}};
        for (const char* flag : {geom::kParamFlip, geom::kParamThrough}) {
            if (args.contains(flag)) {
                if (!args[flag].is_boolean()) {
                    throw ParamError(std::string("'") + flag + "' must be true or false");
                }
                if (args[flag].get<bool>()) {
                    params[flag] = 1.0;
                }
            }
        }
        const FeatureId id =
            addAndReport(std::make_unique<core::AddFeatureCommand>(type, "", std::move(params)));
        return {{"feature", featureJson(requireFeature(id))}, {"model", modelJson()}};
    }

    // Shared by linear_pattern, circular_pattern and mirror.
    json repeat(const json& args, FeatureType type) {
        std::vector<FeatureId> sources;
        if (args.contains("features")) {
            if (!args["features"].is_array()) {
                throw ParamError("'features' must be an array of feature ids");
            }
            for (const json& item : args["features"]) {
                if (!item.is_number_integer() || item.get<long long>() < 0) {
                    throw ParamError("'features' must be an array of feature ids");
                }
                const FeatureId id = static_cast<FeatureId>(item.get<long long>());
                const Feature& source = requireFeature(id);
                switch (source.type) {
                    case FeatureType::Extrude:
                    case FeatureType::Cut:
                    case FeatureType::Revolve:
                    case FeatureType::LinearPattern:
                    case FeatureType::CircularPattern:
                    case FeatureType::Mirror:
                    case FeatureType::Hole:
                    case FeatureType::Sweep:
                    case FeatureType::Loft:
                    case FeatureType::Form:
                    case FeatureType::EdgeFlange:
                    case FeatureType::SketchedBend:
                        break;
                    case FeatureType::BaseFlange:
                        throw ToolError("Feature " + std::to_string(id) + " cannot be repeated: the plate of a "
                                        "sheet is not repeated (its walls and bends are). For a part with "
                                        "two like halves, mirror the whole body (mirror without 'features'); its "
                                        "flat pattern follows");
                    default:
                        throw ToolError("Feature " + std::to_string(id) + " cannot be repeated: only "
                                        "extrudes, cuts, revolves, forms and patterns can");
                }
                sources.push_back(id);
            }
        }
        if (sources.empty() && type != FeatureType::Mirror) {
            throw ParamError("'features' must name at least one feature to repeat");
        }
        std::map<std::string, double> params;
        const auto triple = [&](const char* key, const char* prefix) {
            if (!args.contains(key)) {
                return;
            }
            const json& value = args[key];
            if (!value.is_array() || value.size() != 3 || !value[0].is_number() ||
                !value[1].is_number() || !value[2].is_number()) {
                throw ParamError(std::string("'") + key + "' must be [x, y, z]");
            }
            const char* axes[] = {"X", "Y", "Z"};
            for (std::size_t i = 0; i < 3; ++i) {
                params[std::string(prefix) + axes[i]] = value[i].get<double>();
            }
        };
        const auto number = [&](const char* key, const char* name) {
            if (!args.contains(key)) {
                return;
            }
            if (!args[key].is_number()) {
                throw ParamError(std::string("'") + key + "' must be a number");
            }
            params[name] = args[key].get<double>();
        };
        if (type == FeatureType::LinearPattern) {
            triple("direction", "dir");
            triple("direction2", "dir2");
            number("count", geom::kParamCount);
            number("spacing", geom::kParamSpacing);
            number("count2", geom::kParamCount2);
            number("spacing2", geom::kParamSpacing2);
        } else if (type == FeatureType::CircularPattern) {
            triple("axis_point", "point");
            triple("axis_direction", "dir");
            number("count", geom::kParamCount);
            number("angle", geom::kParamAngle);
        } else {
            triple("plane_point", "point");
            triple("plane_normal", "dir");
        }
        Feature probe;
        probe.type = type;
        probe.params = params;
        std::string error;
        if (geom::patternPlacements(probe, error).empty()) {
            throw ToolError("The pattern cannot be built: " + error);
        }
        auto command = std::make_unique<core::AddFeatureCommand>(type, "", std::move(params));
        command->setSources(std::move(sources));
        const FeatureId id = addAndReport(std::move(command));
        return {{"feature", featureJson(requireFeature(id))}, {"model", modelJson()}};
    }

    // Shared by fillet and chamfer.
    json blend(const json& args, FeatureType type, const char* key) {
        const double size = requirePositive(args, key);
        std::vector<int> edges;
        if (args.contains("edges")) {
            if (!args["edges"].is_array()) {
                throw ParamError("'edges' must be an array of edge ids");
            }
            for (const json& edge : args["edges"]) {
                if (!edge.is_number_integer() || edge.get<int>() < 0) {
                    throw ParamError("'edges' must be an array of edge ids");
                }
                edges.push_back(edge.get<int>());
            }
        }
        auto command = std::make_unique<core::AddFeatureCommand>(
            type, "", std::map<std::string, double>{{key, size}});
        command->setEdges(std::move(edges));
        const FeatureId id = addAndReport(std::move(command));
        return {{"feature", featureJson(requireFeature(id))}, {"model", modelJson()}};
    }

    json documentJson() const {
        json features = json::array();
        for (const Feature& feature : document.features()) {
            features.push_back(featureJson(feature));
        }
        const char* type = document.type() == DocumentType::Part       ? "Part"
                           : document.type() == DocumentType::Assembly ? "Assembly"
                                                                       : "Drawing";
        return {{"name", document.name()},
                {"type", type},
                {"units", "mm"},
                {"material", document.appearance().material},
                {"faceColors", [this] {
                     json list = json::array();
                     for (const auto& [face, color] : document.faceColors()) {
                         char text[8];
                         std::snprintf(text, sizeof text, "#%06X", static_cast<unsigned>(color & 0xFFFFFFu));
                         list.push_back({{"face", face}, {"color", text}});
                     }
                     return list;
                 }()},
                {"mates", [this] {
                     json list = json::array();
                     for (const core::Mate& mate : document.mates()) {
                         list.push_back(mateJson(mate));
                     }
                     return list;
                 }()},
                {"components", [this] {
                     json list = json::array();
                     for (const core::Component& component : document.components()) {
                         list.push_back(componentJson(component));
                     }
                     return list;
                 }()},
                {"poses", [this] {
                     json list = json::array();
                     for (const core::Pose& pose : document.poses()) {
                         list.push_back(poseJson(pose));
                     }
                     return list;
                 }()},
                {"motionSeconds", core::motionSeconds(document.poses())},
                {"joints", [this] {
                     json list = json::array();
                     for (const core::Joint& joint : document.joints()) {
                         list.push_back(jointJson(joint));
                     }
                     return list;
                 }()},
                {"features", std::move(features)},
                {"rollback", document.rollback()},
                {"modified", document.modified()},
                {"canUndo", history.canUndo()},
                {"canRedo", history.canRedo()},
                {"undoName", history.undoName()},
                {"redoName", history.redoName()}};
    }

    const Feature& requireFeature(FeatureId id) const {
        const Feature* feature = document.find(id);
        if (feature == nullptr) {
            throw ToolError("No feature with id " + std::to_string(id));
        }
        return *feature;
    }

    void registerTools() {
        add("get_document",
            "Returns the open document: name, type, units and the feature tree in build order, "
            "with the rollback position and undo/redo state.",
            objectSchema(), [this](const json&) {
                return document.type() == DocumentType::Drawing ? drawingJson() : documentJson();
            });

        add("new_document", "Discards the current document and starts an empty part.",
            objectSchema({{"name", {{"type", "string"}, {"description", "Document name"}}}}),
            [this](const json& args) {
                std::string name = "Part1";
                if (args.contains("name")) {
                    if (!args["name"].is_string() || args["name"].get<std::string>().empty()) {
                        throw ParamError("'name' must be a non-empty string");
                    }
                    name = args["name"].get<std::string>();
                }
                document = Document(DocumentType::Part, std::move(name));
                history.clear();
                shape = {};
                return documentJson();
            });

        const json pathSchema = objectSchema(
            {{"path", {{"type", "string"}, {"description", "File path, usually *.ctrl3d"}}}},
            {"path"});
        const auto requirePath = [](const json& args) {
            if (!args.contains("path") || !args["path"].is_string() ||
                args["path"].get<std::string>().empty()) {
                throw ParamError("'path' must be a non-empty string");
            }
            return args["path"].get<std::string>();
        };
        add("save_document",
            "Saves the document (feature tree, sketches, dimensions) to a .ctrl3d file; an assembly to "
            "*.ctrl3dasm, a drawing to *.ctrl3ddrw (its models' paths kept relative to it).",
            pathSchema, [this, requirePath](const json& args) {
                const std::string path = requirePath(args);
                std::string error;
                if (!io::save(document, path, error)) {
                    throw ToolError("Saving failed: " + error);
                }
                document.markSaved();
                return json{{"path", path}};
            });
        add("open_document",
            "Opens a .ctrl3d, .ctrl3dasm or .ctrl3ddrw file, replacing the current document. Clears undo history.",
            pathSchema, [this, requirePath](const json& args) {
                Document loaded;
                std::string error;
                if (!io::load(requirePath(args), loaded, error)) {
                    throw ToolError("Opening failed: " + error);
                }
                document = std::move(loaded);
                history.clear();
                shape = {};
                return document.type() == DocumentType::Drawing ? drawingJson() : documentJson();
            });

        add("add_feature",
            "Low level: appends a bare feature to the feature tree. Prefer add_sketch, extrude, "
            "cut, fillet and chamfer, which also set what the feature needs. Undoable.",
            objectSchema(
                {{"type",
                  {{"type", "string"},
                   {"enum", {"Plane", "Sketch", "Extrude", "Cut", "Revolve", "Fillet", "Chamfer"}}}},
                 {"name", {{"type", "string"}, {"description", "Omit for an automatic name"}}},
                 {"params",
                  {{"type", "object"},
                   {"description", "Numeric parameters, lengths in mm and angles in degrees"},
                   {"additionalProperties", {{"type", "number"}}}}}},
                {"type"}),
            [this](const json& args) {
                if (!args.contains("type") || !args["type"].is_string()) {
                    throw ParamError("'type' is required");
                }
                const auto type = core::featureTypeFromString(args["type"].get<std::string>());
                if (!type || *type == FeatureType::Origin) {
                    throw ParamError("Unknown feature type '" + args["type"].get<std::string>() + "'");
                }
                std::string name;
                if (args.contains("name")) {
                    if (!args["name"].is_string()) {
                        throw ParamError("'name' must be a string");
                    }
                    name = args["name"].get<std::string>();
                }
                std::map<std::string, double> params;
                if (args.contains("params")) {
                    if (!args["params"].is_object()) {
                        throw ParamError("'params' must be an object of numbers");
                    }
                    for (const auto& [key, value] : args["params"].items()) {
                        if (!value.is_number()) {
                            throw ParamError("Parameter '" + key + "' must be a number");
                        }
                        params[key] = value.get<double>();
                    }
                }
                auto command = std::make_unique<core::AddFeatureCommand>(*type, std::move(name),
                                                                         std::move(params));
                core::AddFeatureCommand* added = command.get();
                if (!history.execute(document, std::move(command))) {
                    throw ToolError("The feature could not be added");
                }
                return featureJson(requireFeature(added->featureId()));
            });

        add("remove_feature",
            "Deletes a feature. The origin and the three base planes cannot be deleted. Undoable.",
            objectSchema({{"id", {{"type", "integer"}}}}, {"id"}), [this](const json& args) {
                const FeatureId id = requireId(args);
                requireFeature(id);
                if (!history.execute(document, std::make_unique<core::RemoveFeatureCommand>(id))) {
                    throw ToolError("Base features (origin and base planes) cannot be deleted");
                }
                return documentJson();
            });

        add("set_face_color",
            "Gives faces of the body a colour of their own, over the colour of the part. 'faces' are face numbers "
            "(as get_mesh and the picking tools give them); 'color' is \"#RRGGBB\", or leave it out to take the "
            "faces' own colour away again. A face number belongs to the body as it is now: after a change that "
            "renumbers the faces the colours may sit on other faces. Undoable.",
            objectSchema({{"faces", {{"type", "array"}, {"items", {{"type", "integer"}}}}}, {"color", {{"type", "string"}}}},
                         {"faces"}),
            [this](const json& args) {
                std::vector<int> faces;
                for (const json& face : args.at("faces")) {
                    if (!face.is_number_integer() || face.get<int>() < 0) {
                        throw ParamError("'faces' are whole numbers from 0");
                    }
                    faces.push_back(face.get<int>());
                }
                std::uint32_t color = 0;
                if (args.contains("color") && args["color"].is_string()) {
                    const std::string text = args["color"].get<std::string>();
                    if (text.size() != 7 || text[0] != '#' ||
                        text.find_first_not_of("0123456789abcdefABCDEF", 1) != std::string::npos) {
                        throw ParamError("'color' is written #RRGGBB");
                    }
                    color = 0xFF000000u | static_cast<std::uint32_t>(std::stoul(text.substr(1), nullptr, 16));
                }
                if (!history.execute(document, std::make_unique<core::SetFaceColorCommand>(faces, color))) {
                    throw ToolError("Nothing to change: the faces have that colour already");
                }
                // The colours are noted on the faces as they lie now, to follow them from here on.
                (void)modelJson();
                return documentJson();
            });

        add("move_feature",
            "Moves a feature in the tree, with the sketches only it was made from, to stand just before the feature "
            "'before' (leave 'before' out: to the end). The order of the tree is the order the part is built in. "
            "Refused when something would then come before what it was made from or stands on. Undoable.",
            objectSchema({{"id", {{"type", "integer"}}}, {"before", {{"type", "integer"}}}}, {"id"}),
            [this](const json& args) {
                const FeatureId id = requireId(args);
                requireFeature(id);
                FeatureId before = 0;
                if (args.contains("before") && args["before"].is_number_integer()) {
                    before = static_cast<FeatureId>(args["before"].get<long long>());
                }
                Document probe = document;
                std::string why;
                if (!probe.moveFeature(id, before, &why)) {
                    throw ToolError("The feature cannot be moved there: " + why);
                }
                history.execute(document, std::make_unique<core::MoveFeatureCommand>(id, before));
                return json{{"document", documentJson()}, {"model", modelJson()}};
            });

        add("list_materials", "Lists the built-in materials with their density and colour.",
            objectSchema({}, {}),
            [](const json&) {
                json materials = json::array();
                for (const core::Material& material : core::materialLibrary()) {
                    char color[8];
                    std::snprintf(color, sizeof(color), "#%06X", material.color & 0xFFFFFFu);
                    materials.push_back({{"id", material.id},
                                         {"name", material.name},
                                         {"density", material.density},
                                         {"color", color}});
                }
                return json{{"materials", std::move(materials)}};
            });

        add("set_appearance",
            "Sets the material and/or the colour of the part. 'material' is an id from "
            "list_materials, or an empty string for none; 'color' is \"#RRGGBB\", or an empty "
            "string to use the material's colour. 'whole_in_sections': the part is not cut in a section of an "
            "assembly drawing (a shaft, a pin, a key; screws are left whole anyway). 'opacity' 5 - 100 %: less lets "
            "what lies behind show through in the 3D view. Fields left out stay as they are. Undoable.",
            objectSchema({{"material", {{"type", "string"}}}, {"color", {{"type", "string"}}},
                          {"whole_in_sections", {{"type", "boolean"}}}, {"opacity", {{"type", "number"}}}}, {}),
            [this](const json& args) {
                core::Appearance appearance = document.appearance();
                if (args.contains("material")) {
                    if (!args["material"].is_string()) {
                        throw ParamError("'material' must be a string");
                    }
                    appearance.material = args["material"].get<std::string>();
                    if (!appearance.material.empty() &&
                        core::findMaterial(appearance.material) == nullptr) {
                        throw ParamError("Unknown material; see list_materials");
                    }
                }
                if (args.contains("color")) {
                    if (!args["color"].is_string()) {
                        throw ParamError("'color' must be a string like \"#RRGGBB\"");
                    }
                    const std::string text = args["color"].get<std::string>();
                    if (text.empty()) {
                        appearance.color = 0;
                    } else {
                        if (text.size() != 7 || text[0] != '#' ||
                            text.find_first_not_of("0123456789abcdefABCDEF", 1) != std::string::npos) {
                            throw ParamError("'color' must be a string like \"#RRGGBB\"");
                        }
                        appearance.color =
                            0xFF000000u | static_cast<std::uint32_t>(std::stoul(text.substr(1), nullptr, 16));
                    }
                }
                if (args.contains("opacity")) {
                    if (!args["opacity"].is_number()) throw ParamError("'opacity' is a percent, 5 to 100");
                    appearance.opacity = std::clamp(args["opacity"].get<int>(), 5, 100);
                }
                if (args.contains("whole_in_sections")) {
                    if (!args["whole_in_sections"].is_boolean()) {
                        throw ParamError("'whole_in_sections' is true or false");
                    }
                    appearance.wholeInSections = args["whole_in_sections"].get<bool>();
                }
                history.execute(document,
                                std::make_unique<core::SetAppearanceCommand>(std::move(appearance)));
                return documentJson();
            });

        add("set_properties",
            "Sets custom properties of the open part or assembly (part number, description, supplier, finish...): "
            "'properties' is an object of texts; an empty text removes one; 'replace' drops all the others first. "
            "Drawings write them where a note or a title block field has $PRP:\"Key\"; Title or Description and "
            "Number or Part number fill an empty title and drawing number. Undoable.",
            objectSchema({{"properties", {{"type", "object"}}}, {"replace", {{"type", "boolean"}}}}, {"properties"}),
            [this](const json& args) {
                if (document.type() == core::DocumentType::Drawing) {
                    throw ToolError("a drawing has no properties of its own; open its part or assembly");
                }
                if (!args["properties"].is_object()) {
                    throw ParamError("'properties' is an object of texts");
                }
                std::map<std::string, std::string> properties =
                    args.value("replace", false) ? std::map<std::string, std::string>{} : document.properties();
                for (const auto& [key, value] : args["properties"].items()) {
                    if (!value.is_string()) {
                        throw ParamError("property '" + key + "' must be a text");
                    }
                    if (key.find('"') != std::string::npos) {
                        throw ParamError("a property's name cannot have a \" in it");
                    }
                    properties[key] = value.get<std::string>();
                }
                history.execute(document, std::make_unique<core::SetPropertiesCommand>(std::move(properties)));
                json result = documentJson();
                result["properties"] = document.properties();
                return result;
            });
        add("get_properties",
            "The custom properties of the open part or assembly; for a drawing, what each view's model can link in "
            "($PRP:\"Key\"): its own and Name, File, Material, Mass and Size.",
            objectSchema({}, {}), [this](const json&) {
                if (document.type() != core::DocumentType::Drawing) {
                    return json{{"properties", document.properties()}};
                }
                json views = json::array();
                const core::Drawing& drawing = document.drawing();
                for (const core::Sheet& sheet : drawing.sheets) {
                    for (const core::DrawingView& view : sheet.views) {
                        views.push_back({{"view", view.id}, {"properties", drawingBuilder.modelProperties(drawing.viewSource(view))}});
                    }
                }
                return json{{"views", views}};
            });

        add("rename_feature", "Renames a feature. Undoable.",
            objectSchema({{"id", {{"type", "integer"}}}, {"name", {{"type", "string"}}}},
                         {"id", "name"}),
            [this](const json& args) {
                const FeatureId id = requireId(args);
                if (!args.contains("name") || !args["name"].is_string() ||
                    args["name"].get<std::string>().empty()) {
                    throw ParamError("'name' must be a non-empty string");
                }
                requireFeature(id);
                history.execute(document, std::make_unique<core::RenameFeatureCommand>(
                                              id, args["name"].get<std::string>()));
                return featureJson(requireFeature(id));
            });

        add("set_suppressed",
            "Suppresses or unsuppresses a feature. A suppressed feature stays in the tree but "
            "is skipped when the model is built. Undoable.",
            objectSchema({{"id", {{"type", "integer"}}}, {"suppressed", {{"type", "boolean"}}}},
                         {"id", "suppressed"}),
            [this](const json& args) {
                const FeatureId id = requireId(args);
                if (!args.contains("suppressed") || !args["suppressed"].is_boolean()) {
                    throw ParamError("'suppressed' must be true or false");
                }
                requireFeature(id);
                history.execute(document, std::make_unique<core::SuppressFeatureCommand>(
                                              id, args["suppressed"].get<bool>()));
                return featureJson(requireFeature(id));
            });

        add("add_plane",
            "Adds a reference plane to sketch on. Either 'base' (Front, Top or Right) with "
            "'offset' mm along its normal, or 'frame': {origin: [x,y,z], x: [x,y,z], y: [x,y,z]} "
            "in model coordinates (the normal is x cross y). Returns the plane with its frame, "
            "which add_sketch takes as 'frame'. Undoable.",
            objectSchema({{"base", {{"type", "string"}, {"enum", {"Front", "Top", "Right"}}}},
                          {"offset", {{"type", "number"}}},
                          {"frame", {{"type", "object"}}}},
                         {}),
            [this](const json& args) {
                std::optional<core::SketchFrame> frame;
                if (args.contains("frame")) {
                    const json& given = args["frame"];
                    const auto triple = [&](const char* key) {
                        if (!given.is_object() || !given.contains(key) || !given[key].is_array() ||
                            given[key].size() != 3 || !given[key][0].is_number() ||
                            !given[key][1].is_number() || !given[key][2].is_number()) {
                            throw ParamError(std::string("'frame.") + key + "' must be [x, y, z]");
                        }
                        return given[key].get<std::array<double, 3>>();
                    };
                    frame = core::makeFrame(triple("origin"), triple("x"), triple("y"));
                    if (!frame) {
                        throw ParamError("'frame.x' and 'frame.y' do not span a plane");
                    }
                } else {
                    const std::string base = args.value("base", "");
                    core::Sketch plane;
                    if (base == "Top") {
                        plane.plane = core::SketchPlane::Top;
                    } else if (base == "Right") {
                        plane.plane = core::SketchPlane::Right;
                    } else if (base != "Front") {
                        throw ParamError("give 'base' (Front, Top or Right) or 'frame'");
                    }
                    if (args.contains("offset")) {
                        if (!args["offset"].is_number()) {
                            throw ParamError("'offset' must be a number");
                        }
                        plane.offset = args["offset"].get<double>();
                    }
                    frame = core::frameOf(plane);
                }
                const FeatureId id = addAndReport(std::make_unique<core::AddFeatureCommand>(
                    FeatureType::Plane, "", core::planeParams(*frame)));
                json result = featureJson(requireFeature(id));
                result["frame"] = {{"origin", frame->origin}, {"x", frame->x}, {"y", frame->y},
                                   {"normal", frame->normal}};
                return result;
            });

        add("add_sketch",
            "Adds a sketch with its geometry. Coordinates are in mm in the plane's own axes "
            "(Front: x=+X y=+Y; Top: x=+X y=-Z; Right: x=-Z y=+Y). 'offset' moves the sketch "
            "plane along its normal, for sketching on a face parallel to a base plane; "
            "'flipped' says that face looks against the normal. For an inclined plane give "
            "'frame' instead of 'plane': {origin: [x,y,z], x: [x,y,z], y: [x,y,z]} in model "
            "coordinates; the sketch normal is x cross y. Lines that meet end to end "
            "form closed profiles; a loop inside another is a hole. Undoable.",
            objectSchema(
                {{"plane", {{"type", "string"}, {"enum", {"Front", "Top", "Right"}}}},
                 {"offset", {{"type", "number"}}},
                 {"flipped", {{"type", "boolean"}}},
                 {"frame",
                  {{"type", "object"},
                   {"properties",
                    {{"origin", {{"type", "array"}, {"items", {{"type", "number"}}}}},
                     {"x", {{"type", "array"}, {"items", {{"type", "number"}}}}},
                     {"y", {{"type", "array"}, {"items", {{"type", "number"}}}}}}}}},
                 {"lines",
                  {{"type", "array"},
                   {"description", "Each line is [x1, y1, x2, y2]; a fifth number 1 makes it a "
                                   "construction line, which is not part of any profile"},
                   {"items", {{"type", "array"}, {"items", {{"type", "number"}}}}}}},
                 {"circles",
                  {{"type", "array"},
                   {"description", "Each circle is [cx, cy, radius]"},
                   {"items", {{"type", "array"}, {"items", {{"type", "number"}}}}}}},
                 {"arcs",
                  {{"type", "array"},
                   {"description",
                    "Each arc is [cx, cy, x1, y1, x2, y2]: centre, start and end; it runs "
                    "counter-clockwise from start to end"},
                   {"items", {{"type", "array"}, {"items", {{"type", "number"}}}}}}}},
                {}),
            [this](const json& args) {
                core::Sketch sketch;
                const std::string plane = args.value("plane", "");
                if (args.contains("frame")) {
                    const json& frame = args["frame"];
                    const auto triple = [&](const char* key) {
                        if (!frame.is_object() || !frame.contains(key) || !frame[key].is_array() ||
                            frame[key].size() != 3 || !frame[key][0].is_number() ||
                            !frame[key][1].is_number() || !frame[key][2].is_number()) {
                            throw ParamError(std::string("'frame.") + key + "' must be [x, y, z]");
                        }
                        return frame[key].get<std::array<double, 3>>();
                    };
                    sketch.frame = core::makeFrame(triple("origin"), triple("x"), triple("y"));
                    if (!sketch.frame) {
                        throw ParamError("'frame.x' and 'frame.y' do not span a plane");
                    }
                } else if (plane == "Front") {
                    sketch.plane = core::SketchPlane::Front;
                } else if (plane == "Top") {
                    sketch.plane = core::SketchPlane::Top;
                } else if (plane == "Right") {
                    sketch.plane = core::SketchPlane::Right;
                } else {
                    throw ParamError("give 'plane' (Front, Top or Right) or 'frame'");
                }
                if (args.contains("offset")) {
                    if (!args["offset"].is_number()) {
                        throw ParamError("'offset' must be a number");
                    }
                    sketch.offset = args["offset"].get<double>();
                }
                if (args.contains("flipped")) {
                    if (!args["flipped"].is_boolean()) {
                        throw ParamError("'flipped' must be true or false");
                    }
                    sketch.flipped = args["flipped"].get<bool>();
                }
                const auto numbers = [](const json& item, std::size_t count, const char* what) {
                    if (!item.is_array() || item.size() != count) {
                        throw ParamError(std::string(what) + " has the wrong number of values");
                    }
                    for (const json& value : item) {
                        if (!value.is_number()) {
                            throw ParamError(std::string(what) + " must hold numbers");
                        }
                    }
                };
                if (args.contains("lines")) {
                    if (!args["lines"].is_array()) {
                        throw ParamError("'lines' must be an array");
                    }
                    for (const json& line : args["lines"]) {
                        // A fifth number that is not zero makes a construction line.
                        numbers(line, line.is_array() && line.size() == 5 ? 5 : 4, "A line");
                        sketch.lines.push_back({{line[0].get<double>(), line[1].get<double>()},
                                                {line[2].get<double>(), line[3].get<double>()},
                                                line.size() == 5 && line[4].get<double>() != 0.0});
                    }
                }
                if (args.contains("circles")) {
                    if (!args["circles"].is_array()) {
                        throw ParamError("'circles' must be an array");
                    }
                    for (const json& circle : args["circles"]) {
                        numbers(circle, 3, "A circle");
                        if (circle[2].get<double>() <= 0.0) {
                            throw ParamError("A circle radius must be positive");
                        }
                        sketch.circles.push_back({{circle[0].get<double>(), circle[1].get<double>()},
                                                  circle[2].get<double>()});
                    }
                }
                if (args.contains("arcs")) {
                    if (!args["arcs"].is_array()) {
                        throw ParamError("'arcs' must be an array");
                    }
                    for (const json& arc : args["arcs"]) {
                        numbers(arc, 6, "An arc");
                        core::SketchArc item{{arc[0].get<double>(), arc[1].get<double>()},
                                             {arc[2].get<double>(), arc[3].get<double>()},
                                             {arc[4].get<double>(), arc[5].get<double>()}};
                        const double radius = core::radiusOf(item);
                        const double other =
                            std::hypot(item.b.x - item.center.x, item.b.y - item.center.y);
                        if (radius <= 0.0 || std::abs(radius - other) > 1e-6 * std::max(1.0, radius)) {
                            throw ParamError("An arc start and end must be equally far from its centre");
                        }
                        sketch.arcs.push_back(item);
                    }
                }
                const FeatureId id = addAndReport(std::make_unique<core::AddFeatureCommand>(
                    FeatureType::Sketch, "", std::map<std::string, double>{}, std::move(sketch)));
                return featureJson(requireFeature(id));
            });

        const json sweepSchema = objectSchema(
            {{"sketch", {{"type", "integer"}, {"description", "Id of a sketch feature"}}},
             {"depth", {{"type", "number"}, {"description", "mm"}}},
             {"flip", {{"type", "boolean"}, {"description", "Reverse the direction"}}},
             {"through",
              {{"type", "boolean"}, {"description", "Cut only: through everything, both sides"}}}},
            {"sketch", "depth"});
        add("extrude",
            "Adds material: extrudes the closed profiles of a sketch by 'depth' away from the "
            "face the sketch lies on, and unites the result with the body. Returns the feature "
            "and the rebuilt model (volume, counts, errors). Undoable.",
            sweepSchema, [this](const json& args) { return sweep(args, FeatureType::Extrude); });
        add("revolve",
            "Turns the closed profiles of a sketch about an axis that lies in the sketch plane, "
            "and unites the result with the body, or removes it with 'cut' (a groove). The axis "
            "is 'y' (default) or 'x', the sketch's own axes, or given by 'axis_point' and "
            "'axis_direction' in sketch coordinates. 'angle' is in degrees, 360 by default; "
            "'flip' turns the other way, 'symmetric' spreads the angle to both sides of the "
            "sketch plane. The profile must lie on one side of the axis. Undoable.",
            objectSchema({{"sketch", {{"type", "integer"}}},
                          {"angle", {{"type", "number"}}},
                          {"axis", {{"type", "string"}, {"enum", {"x", "y"}}}},
                          {"axis_point", {{"type", "array"}, {"items", {{"type", "number"}}}}},
                          {"axis_direction", {{"type", "array"}, {"items", {{"type", "number"}}}}},
                          {"cut", {{"type", "boolean"}}},
                          {"flip", {{"type", "boolean"}}},
                          {"symmetric", {{"type", "boolean"}}}},
                         {"sketch"}),
            [this](const json& args) {
                const FeatureId sketchId = requireId(args, "sketch");
                const Feature& sketch = requireFeature(sketchId);
                if (!sketch.sketch) {
                    throw ToolError("Feature " + std::to_string(sketchId) + " is not a sketch");
                }
                if (core::findProfiles(*sketch.sketch).empty()) {
                    throw ToolError("The sketch has no closed profile");
                }
                std::map<std::string, double> params = {
                    {geom::kParamSketch, static_cast<double>(sketchId)}};
                if (args.contains("angle")) {
                    if (!args["angle"].is_number() || args["angle"].get<double>() <= 0.0 ||
                        args["angle"].get<double>() > 360.0) {
                        throw ParamError("'angle' must be between 0 and 360 degrees");
                    }
                    params[geom::kParamAngle] = args["angle"].get<double>();
                }
                if (args.value("axis", std::string("y")) == "x") {
                    params[geom::kParamAxisDirX] = 1.0;
                    params[geom::kParamAxisDirY] = 0.0;
                }
                const auto pair = [&](const char* key, const char* first, const char* second) {
                    if (!args.contains(key)) {
                        return;
                    }
                    const json& value = args[key];
                    if (!value.is_array() || value.size() != 2 || !value[0].is_number() ||
                        !value[1].is_number()) {
                        throw ParamError(std::string("'") + key + "' must be [x, y]");
                    }
                    params[first] = value[0].get<double>();
                    params[second] = value[1].get<double>();
                };
                pair("axis_point", geom::kParamAxisX, geom::kParamAxisY);
                pair("axis_direction", geom::kParamAxisDirX, geom::kParamAxisDirY);
                const std::pair<const char*, const char*> flags[] = {
                    {"cut", geom::kParamRevolveCut}, {"flip", geom::kParamFlip},
                    {"symmetric", geom::kParamSymmetric}};
                for (const auto& [name, key] : flags) {
                    if (args.contains(name) && args[name].is_boolean() && args[name].get<bool>()) {
                        params[key] = 1.0;
                    }
                }
                const FeatureId id = addAndReport(std::make_unique<core::AddFeatureCommand>(
                    FeatureType::Revolve, "", std::move(params)));
                return json{{"feature", featureJson(requireFeature(id))}, {"model", modelJson()}};
            });

        const json vector3 = {{"type", "array"}, {"items", {{"type", "number"}}}};
        const json idList = {{"type", "array"}, {"items", {{"type", "integer"}}}};
        add("linear_pattern",
            "Repeats what features added or removed (extrudes, cuts, revolves, other patterns) "
            "along a direction in model coordinates: 'count' instances including the original, "
            "'spacing' mm apart along 'direction' ([1,0,0] by default). An optional second "
            "direction ('direction2', 'count2', 'spacing2') makes a grid. An edge flange of a sheet can be repeated too (also by "
            "circular_pattern and mirror): each copy is a wall of its own on the plate edge where it "
            "lands, with its bend in the flat pattern; a wall on a wall goes along when both are "
            "listed. So can a sketched bend: its line is drawn again where the copy lands, on the "
            "same face, and the plate is bent along it like along a line drawn there. Undoable.",
            objectSchema({{"features", idList},
                          {"direction", vector3},
                          {"count", {{"type", "integer"}}},
                          {"spacing", {{"type", "number"}}},
                          {"direction2", vector3},
                          {"count2", {{"type", "integer"}}},
                          {"spacing2", {{"type", "number"}}}},
                         {"features", "count", "spacing"}),
            [this](const json& args) { return repeat(args, FeatureType::LinearPattern); });

        add("circular_pattern",
            "Repeats what features added or removed round an axis in model coordinates: 'count' "
            "instances including the original, about the axis through 'axis_point' (origin by "
            "default) along 'axis_direction' ([0,0,1] by default). 'angle' is the whole spread in "
            "degrees; with 360 (default) the instances are evenly spaced all round. Undoable.",
            objectSchema({{"features", idList},
                          {"axis_point", vector3},
                          {"axis_direction", vector3},
                          {"count", {{"type", "integer"}}},
                          {"angle", {{"type", "number"}}}},
                         {"features", "count"}),
            [this](const json& args) { return repeat(args, FeatureType::CircularPattern); });

        add("mirror",
            "Mirrors what features added or removed across the plane through 'plane_point' "
            "(origin by default) with normal 'plane_normal' ([1,0,0] by default), in model "
            "coordinates. Without 'features' the whole body is mirrored and united with itself. "
            "Undoable.",
            objectSchema({{"features", idList}, {"plane_point", vector3}, {"plane_normal", vector3}},
                         {}),
            [this](const json& args) { return repeat(args, FeatureType::Mirror); });

        add("sweep",
            "Runs the closed profiles of one sketch along the path drawn in another: one chain "
            "of lines and arcs, which should start on the plane of the profile. The solid is "
            "united with the body, or removed from it with 'cut'. Undoable.",
            objectSchema({{"profile", {{"type", "integer"}}},
                          {"path", {{"type", "integer"}}},
                          {"cut", {{"type", "boolean"}}}},
                         {"profile", "path"}),
            [this](const json& args) {
                const FeatureId profileId = requireId(args, "profile");
                const FeatureId pathId = requireId(args, "path");
                const Feature& profile = requireFeature(profileId);
                const Feature& path = requireFeature(pathId);
                if (!profile.sketch || !path.sketch) {
                    throw ToolError("'profile' and 'path' must be sketches");
                }
                if (core::findProfiles(*profile.sketch).empty()) {
                    throw ToolError("The profile sketch has no closed profile");
                }
                if (!core::findPath(*path.sketch)) {
                    throw ToolError("The path sketch must be one chain of lines and arcs");
                }
                std::map<std::string, double> params;
                if (args.contains("cut") && args["cut"].is_boolean() && args["cut"].get<bool>()) {
                    params[geom::kParamRevolveCut] = 1.0;
                }
                auto command = std::make_unique<core::AddFeatureCommand>(FeatureType::Sweep, "",
                                                                         std::move(params));
                command->setSketches({profileId, pathId});
                const FeatureId id = addAndReport(std::move(command));
                return json{{"feature", featureJson(requireFeature(id))}, {"model", modelJson()}};
            });

        add("loft",
            "Joins the closed profiles of two or more sketches on different planes, in the order "
            "given, into one solid. 'ruled' joins them with straight faces instead of smoothly. "
            "The solid is united with the body, or removed from it with 'cut'. Undoable.",
            objectSchema({{"sketches", {{"type", "array"}, {"items", {{"type", "integer"}}}}},
                          {"ruled", {{"type", "boolean"}}},
                          {"cut", {{"type", "boolean"}}}},
                         {"sketches"}),
            [this](const json& args) {
                if (!args.contains("sketches") || !args["sketches"].is_array() ||
                    args["sketches"].size() < 2) {
                    throw ParamError("'sketches' must list at least two sketch ids");
                }
                std::vector<FeatureId> ids;
                for (const json& item : args["sketches"]) {
                    if (!item.is_number_integer() || item.get<long long>() < 0) {
                        throw ParamError("'sketches' must list at least two sketch ids");
                    }
                    const FeatureId id = static_cast<FeatureId>(item.get<long long>());
                    const Feature& sketch = requireFeature(id);
                    if (!sketch.sketch || core::findProfiles(*sketch.sketch).empty()) {
                        throw ToolError("Feature " + std::to_string(id) +
                                        " is not a sketch with a closed profile");
                    }
                    ids.push_back(id);
                }
                std::map<std::string, double> params;
                for (const auto& [name, key] : {std::pair<const char*, const char*>{"cut", geom::kParamRevolveCut},
                                                {"ruled", geom::kParamRuled}}) {
                    if (args.contains(name) && args[name].is_boolean() && args[name].get<bool>()) {
                        params[key] = 1.0;
                    }
                }
                auto command = std::make_unique<core::AddFeatureCommand>(FeatureType::Loft, "",
                                                                         std::move(params));
                command->setSketches(std::move(ids));
                const FeatureId id = addAndReport(std::move(command));
                return json{{"feature", featureJson(requireFeature(id))}, {"model", modelJson()}};
            });

        add("hole",
            "Drills a hole at the centre of every circle of a sketch, square to the sketch plane "
            "and into the body. 'diameter' of the bore; 'depth', or 'through' for through "
            "everything; 'kind' is plain (default), counterbore ('head_diameter', 'head_depth') "
            "or countersink ('head_diameter', 'head_angle' in degrees, 90 by default). With "
            "'pitch' the hole is tapped: 'diameter' is then the size of the thread (8 and 1.25 "
            "for M8). 'flip' drills the other way. Undoable.",
            objectSchema({{"sketch", {{"type", "integer"}}},
                          {"diameter", {{"type", "number"}}},
                          {"depth", {{"type", "number"}}},
                          {"through", {{"type", "boolean"}}},
                          {"kind", {{"type", "string"}, {"enum", {"plain", "counterbore", "countersink"}}}},
                          {"head_diameter", {{"type", "number"}}},
                          {"head_depth", {{"type", "number"}}},
                          {"head_angle", {{"type", "number"}}},
                          {"pitch", {{"type", "number"}}},
                          {"flip", {{"type", "boolean"}}}},
                         {"sketch", "diameter"}),
            [this](const json& args) {
                const FeatureId sketchId = requireId(args, "sketch");
                const Feature& sketch = requireFeature(sketchId);
                if (!sketch.sketch) {
                    throw ToolError("Feature " + std::to_string(sketchId) + " is not a sketch");
                }
                if (sketch.sketch->circles.empty()) {
                    throw ToolError("The sketch has no circle to mark where to drill");
                }
                std::map<std::string, double> params = {
                    {geom::kParamSketch, static_cast<double>(sketchId)},
                    {geom::kParamDiameter, requirePositive(args, "diameter")}};
                const auto number = [&](const char* key, const char* name) {
                    if (args.contains(key)) {
                        if (!args[key].is_number()) {
                            throw ParamError(std::string("'") + key + "' must be a number");
                        }
                        params[name] = args[key].get<double>();
                    }
                };
                number("depth", geom::kParamDepth);
                number("head_diameter", geom::kParamHeadDiameter);
                number("head_depth", geom::kParamHeadDepth);
                number("head_angle", geom::kParamHeadAngle);
                number("pitch", geom::kParamPitch);
                const std::string kind = args.value("kind", std::string("plain"));
                if (kind == "counterbore") {
                    params[geom::kParamHoleType] = 1.0;
                } else if (kind == "countersink") {
                    params[geom::kParamHoleType] = 2.0;
                } else if (kind != "plain") {
                    throw ParamError("'kind' must be plain, counterbore or countersink");
                }
                for (const auto& [name, key] : {std::pair<const char*, const char*>{"through", geom::kParamThrough},
                                                {"flip", geom::kParamFlip}}) {
                    if (args.contains(name) && args[name].is_boolean() && args[name].get<bool>()) {
                        params[key] = 1.0;
                    }
                }
                Feature probe;
                probe.type = FeatureType::Hole;
                probe.params = params;
                std::string error;
                if (geom::holeSection(probe, error).empty()) {
                    throw ToolError("The hole cannot be made: " + error);
                }
                const FeatureId id = addAndReport(std::make_unique<core::AddFeatureCommand>(
                    FeatureType::Hole, "", std::move(params)));
                return json{{"feature", featureJson(requireFeature(id))}, {"model", modelJson()}};
            });

        add("draft",
            "Tilts faces for moulding. 'neutral_face' is the id of a flat face of the present "
            "body (as in get_model): the faces lean inwards by 'angle' degrees as they rise from "
            "it through the body, outwards when negative. 'faces' lists the face ids to tilt; "
            "without it every flat face that stands square on the neutral one. Undoable.",
            objectSchema({{"neutral_face", {{"type", "integer"}}},
                          {"angle", {{"type", "number"}}},
                          {"faces", {{"type", "array"}, {"items", {{"type", "integer"}}}}}},
                         {"neutral_face", "angle"}),
            [this](const json& args) {
                if (!args.contains("neutral_face") || !args["neutral_face"].is_number_integer() ||
                    args["neutral_face"].get<int>() < 0) {
                    throw ParamError("'neutral_face' must be a face id");
                }
                if (!args.contains("angle") || !args["angle"].is_number() ||
                    args["angle"].get<double>() == 0.0 || std::abs(args["angle"].get<double>()) > 80.0) {
                    throw ParamError("'angle' must be between -80 and 80 degrees and not zero");
                }
                std::vector<int> faces;
                if (args.contains("faces")) {
                    if (!args["faces"].is_array()) {
                        throw ParamError("'faces' must be an array of face ids");
                    }
                    for (const json& face : args["faces"]) {
                        if (!face.is_number_integer() || face.get<int>() < 0) {
                            throw ParamError("'faces' must be an array of face ids");
                        }
                        faces.push_back(face.get<int>());
                    }
                }
                auto command = std::make_unique<core::AddFeatureCommand>(
                    FeatureType::Draft, "",
                    std::map<std::string, double>{
                        {geom::kParamAngle, args["angle"].get<double>()},
                        {geom::kParamNeutral, static_cast<double>(args["neutral_face"].get<int>())}});
                command->setFaces(std::move(faces));
                const FeatureId id = addAndReport(std::move(command));
                return json{{"feature", featureJson(requireFeature(id))}, {"model", modelJson()}};
            });

        add("edge_flange",
            "Sheet metal. Bends a wall up from a straight outer edge of the flat plate a base "
            "flange made, with a real bend of inside 'radius' (the sheet thickness by default). "
            "'a' and 'b' are the ends of the edge as [x, y] in the plate's sketch plane. The edge "
            "may be a round one too (an arc of the outline by its two ends, or a round plate or a "
            "round opening drawn in the plate's outline by any point of its circle given as both; on "
            "an opening it makes a collar): the wall then runs round it, whole and "
            "plain, without gaps, mitres or gussets. Instead "
            "of them 'parent' (the feature id of an earlier edge flange) stands the wall on the "
            "free end of that wall, for a Z or a return, and 'sheet_end' (1 or 2) on the first or "
            "last edge of a sheet drawn from its edge, 'sheet_piece' (its straight pieces counted from 1 along the "
            "drawn line) with 'sheet_side' (1 the side where the sheet was drawn, 2 the side at its depth) on a "
            "side of one of that sheet's straight pieces: an end plate bent up from a channel's web, a tab on a leg; "
            "'sheet_arc' (its rolled parts, arcs drawn in its sketch, counted from 1) with 'sheet_side' on a side of a "
            "rolled part: a flange round the end of a rolled shell, turned about the roll's axis ('start'/'end' gaps "
            "along the arc; 'side' 0 rises from the sketched face, the thickness from the other; no mitres, no "
            "set-in, no relief, no gussets, no wall on it). 'start' and 'end' leave gaps in mm at the "
            "two ends of the edge, for a wall narrower than it; negative, they make it longer. "
            "'position' says where a square wall on a side of a plate (or, without gaps, on the end of a wall) stands: 'bend_outside' (default; the bend "
            "starts at the side), 'material_inside' (the plate is cut back so that the wall's outer face is "
            "flush with the side and the part stays as long as the plate) or 'material_outside' (its inner "
            "face is flush). A flush wall next to another one starts where that one's bend ends. "
            "'relief' (mm) is the width cut out of the plate beside each end of a flush wall's bend that is "
            "not at a corner of the plate; 0, the default, leaves a slit. "
            "'gussets' presses that many stiffening ribs across the bend, spread evenly along the wall, each "
            "'gusset_width' wide (4 by default) and reaching 'gusset_depth' (10 by default) from the inside "
            "corner of the bend along the plate and up the wall; the flat pattern marks them on the FORM layer. "
            "Lips on walls set into the plate ('material_inside', 'material_outside'): the wall made earlier "
            "reaches the corner and the later one starts where its bend ends, so give the earlier wall's lip a gap "
            "at that corner (radius + thickness for 'material_inside', radius for 'material_outside') and both "
            "lips a 45 degree mitre; then they meet on the diagonal. "
            "'mitre_start' and 'mitre_end' (degrees from square, 0 to 85) cut the wall's ends at a slant "
            "beyond the bend: 45 lets two lips returned from neighbouring walls meet in a corner. "
            "On a plate bent along a sketched line, a side the bend crosses is two pieces: give the wall "
            "'start' or 'end' so that it stands on one of them (the whole side is still named by 'a' and 'b'). "
            "In an inner corner of the plate two square walls need the same piece of sheet: a wall added "
            "next to one already there gets, like that one, a gap at the corner and a 45 degree mitre, unless "
            "that end has a gap or mitre already or 'mitre_inner_corners' is false; 'mitredWith' names the wall changed. "
            "The same switch gives two hems folded the same way on the sides of an outer corner a 45 degree mitre each, "
            "so that they do not lie on each other. "
            "With 'parent', 'wall_side' (1 or 2) stands it on a side of that wall instead of its end: a tab round a corner. "
            "'angle' 180 is a hem: the sheet folded back on itself, 'radius' half the gap between "
            "the layers (at least 0.05), 'height' the length of the fold. Past 180 and up to 330 the sheet curls "
            "on round 'radius': a rolled edge when 'height' is 'radius' plus the thickness or less (nothing straight "
            "follows the curl), a teardrop hem when a straight part follows and comes back down towards the sheet; "
            "such an edge must not reach the sheet again; 'to_sheet' true makes a teardrop's straight end as long as "
            "brings it back to the sheet, a tenth of a millimetre short of touching ('height' is then not needed). "
            "Hems, teardrops and rolled edges go on round edges too (a rolled rim round a disc, a curled collar). "
            "A hem added on the end of a hem and folded in (a double hem) opens that hem's gap as far as holds it. "
            "'position' material_inside also sets a hem or a rolled edge (any wall of 90 degrees or more) with its "
            "outside flush with the side; hems or rolled edges on the sides of an outer corner, and folds on the tops "
            "of the walls of a box, give way to each other with gaps by themselves (the same switch). "
            "'close_corners' runs the "
            "wall on to the outer face of a wall already standing on the next side of the plate. 'height' is "
            "measured outside, from the far face of what it stands on to the wall's end; 'angle' "
            "in degrees, 90 by default; 'down' sends the wall to the other side. The flat pattern "
            "and its DXF include the wall. Undoable.",
            objectSchema({{"a", {{"type", "array"}, {"items", {{"type", "number"}}}}},
                          {"b", {{"type", "array"}, {"items", {{"type", "number"}}}}},
                          {"height", {{"type", "number"}}},
                          {"angle", {{"type", "number"}}},
                          {"radius", {{"type", "number"}}},
                          {"down", {{"type", "boolean"}}},
                          {"to_sheet", {{"type", "boolean"}}},
                          {"parent", {{"type", "integer"}}},
                          {"sheet_end", {{"type", "integer"}}},
                          {"sheet_piece", {{"type", "integer"}}},
                          {"sheet_arc", {{"type", "integer"}}},
                          {"sheet_side", {{"type", "integer"}}},
                          {"wall_side", {{"type", "integer"}}},
                          {"position", {{"type", "string"}, {"enum", {"bend_outside", "material_inside", "material_outside"}}}},
                          {"relief", {{"type", "number"}}},
                          {"mitre_inner_corners", {{"type", "boolean"}}},
                          {"gussets", {{"type", "integer"}}},
                          {"gusset_width", {{"type", "number"}}},
                          {"gusset_depth", {{"type", "number"}}},
                          {"mitre_start", {{"type", "number"}}},
                          {"mitre_end", {{"type", "number"}}},
                          {"close_corners", {{"type", "boolean"}}},
                          {"start", {{"type", "number"}}},
                          {"end", {{"type", "number"}}}},
                         {"height"}),
            [this](const json& args) {
                const auto point = [&](const char* key) {
                    if (!args.contains(key) || !args[key].is_array() || args[key].size() != 2 ||
                        !args[key][0].is_number() || !args[key][1].is_number()) {
                        throw ParamError(std::string("'") + key + "' must be [x, y]");
                    }
                    return args[key].get<std::array<double, 2>>();
                };
                // A teardrop hem that comes back to the sheet finds its own length.
                const bool toSheet = args.contains("to_sheet") && args["to_sheet"].is_boolean() && args["to_sheet"].get<bool>();
                std::map<std::string, double> params = {
                    {geom::kParamHeight, toSheet && !args.contains("height") ? 0.0 : requirePositive(args, "height")}};
                if (toSheet) {
                    params[geom::kParamToSheet] = 1.0;
                }
                if (args.contains("parent") && args["parent"].is_number_integer()) {
                    const Feature& parent = requireFeature(args["parent"].get<FeatureId>());
                    if (parent.type != FeatureType::EdgeFlange) {
                        throw ToolError("'parent' must be an edge flange");
                    }
                    params[geom::kParamParent] = static_cast<double>(parent.id);
                    if (args.contains("wall_side") && args["wall_side"].is_number_integer()) {
                        const int which = args["wall_side"].get<int>();
                        if (which != 1 && which != 2) {
                            throw ParamError("'wall_side' is 1 (where the wall's edge starts) or 2 (where it ends)");
                        }
                        params[geom::kParamWallSide] = static_cast<double>(which);
                    }
                } else if (args.contains("sheet_arc") && args["sheet_arc"].is_number_integer()) {
                    const int arc = args["sheet_arc"].get<int>();
                    const int which = args.contains("sheet_side") && args["sheet_side"].is_number_integer() ? args["sheet_side"].get<int>() : 0;
                    if (arc < 1 || (which != 1 && which != 2)) {
                        throw ParamError("'sheet_arc' counts the sheet's rolled parts (arcs drawn in its sketch) from 1, and "
                                         "'sheet_side' is 1 (the side where the sheet was drawn) or 2 (the side at its depth)");
                    }
                    params[geom::kParamChainArc] = static_cast<double>(arc);
                    params[geom::kParamChainSide] = static_cast<double>(which);
                } else if (args.contains("sheet_piece") && args["sheet_piece"].is_number_integer()) {
                    const int piece = args["sheet_piece"].get<int>();
                    const int which = args.contains("sheet_side") && args["sheet_side"].is_number_integer() ? args["sheet_side"].get<int>() : 0;
                    if (piece < 1 || (which != 1 && which != 2)) {
                        throw ParamError("'sheet_piece' counts the sheet's straight pieces from 1, and 'sheet_side' is 1 "
                                         "(the side where the sheet was drawn) or 2 (the side at its depth)");
                    }
                    params[geom::kParamChainPiece] = static_cast<double>(piece);
                    params[geom::kParamChainSide] = static_cast<double>(which);
                } else if (args.contains("sheet_end") && args["sheet_end"].is_number_integer()) {
                    const int which = args["sheet_end"].get<int>();
                    if (which != 1 && which != 2) {
                        throw ParamError("'sheet_end' is 1 (where the sheet's sketch starts) or 2 (where it ends)");
                    }
                    params[geom::kParamChainEnd] = static_cast<double>(which);
                } else {
                    const std::array<double, 2> a = point("a"), b = point("b");
                    params[geom::kParamEdgeAx] = a[0];
                    params[geom::kParamEdgeAy] = a[1];
                    params[geom::kParamEdgeBx] = b[0];
                    params[geom::kParamEdgeBy] = b[1];
                }
                if (args.contains("position") && args["position"].is_string()) {
                    const std::string where = args["position"].get<std::string>();
                    if (where != "bend_outside" && where != "material_inside" && where != "material_outside") {
                        throw ParamError("'position' is bend_outside, material_inside or material_outside");
                    }
                    params[geom::kParamPosition] = where == "material_inside" ? 1.0 : where == "material_outside" ? 2.0 : 0.0;
                }
                for (const auto& [key, name] : {std::pair{"start", geom::kParamStart}, std::pair{"end", geom::kParamEnd},
                                                std::pair{"mitre_start", geom::kParamMitreStart},
                                                std::pair{"relief", geom::kParamRelief},
                                                std::pair{"gussets", geom::kParamGussets},
                                                std::pair{"gusset_width", geom::kParamGussetWidth},
                                                std::pair{"gusset_depth", geom::kParamGussetDepth},
                                                std::pair{"mitre_end", geom::kParamMitreEnd}}) {
                    if (args.contains(key) && args[key].is_number()) {
                        params[name] = args[key].get<double>();
                    }
                }
                if (args.contains("angle") && args["angle"].is_number()) {
                    params[geom::kParamAngle] = args["angle"].get<double>();
                }
                if (args.contains("radius") && args["radius"].is_number()) {
                    params[geom::kParamRadius] = args["radius"].get<double>();
                }
                if (args.contains("down") && args["down"].is_boolean() && args["down"].get<bool>()) {
                    params[geom::kParamReverse] = 1.0;
                }
                if (args.contains("close_corners") && args["close_corners"].is_boolean() &&
                    args["close_corners"].get<bool>()) {
                    params[geom::kParamCloseCorners] = 1.0;
                }
                // In an inner corner of the plate this wall and the one already on the next side
                // give way to each other.
                json mitred = json::array();
                if (!args.contains("mitre_inner_corners") || !args["mitre_inner_corners"].is_boolean() ||
                    args["mitre_inner_corners"].get<bool>()) {
                    for (geom::CornerMitre& fix : geom::mitreInnerCorners(document, params)) {
                        mitred.push_back(fix.wall);
                        history.execute(document, std::make_unique<core::SetParamsCommand>(fix.wall, std::move(fix.params)));
                    }
                }
                auto command = std::make_unique<core::AddFeatureCommand>(FeatureType::EdgeFlange, "", std::move(params));
                const FeatureId id = addAndReport(std::move(command));
                json reply = json{{"feature", featureJson(requireFeature(id))}, {"model", modelJson()}};
                if (!mitred.empty()) {
                    reply["mitredWith"] = mitred;
                }
                return reply;
            });

        add("sketched_bend",
            "Sheet metal. Bends a flat plate (a base flange from a closed outline) along the one "
            "straight line of 'sketch', drawn on a face of the plate and crossing the whole plate "
            "from side to side (sides slanted to the line or round, openings and notches on the "
            "line are all right: the bend goes round them; then the radius must be above zero). 'angle' in degrees (90 by default) and inside 'radius' "
            "(the thickness by default). The smaller side moves, 'flip' moves the other; the "
            "plate bends towards the face the line is on, 'reverse' the other way. In the flat "
            "pattern the plate keeps its outline and the line is the bend line. Walls and cuts "
            "added afterwards go where the plate went. 'jog' (mm) makes it a jog instead: two bends, "
            "there and back, the second 'angle' the other way, so that the moving side stays parallel "
            "to the plate and ends 'jog' above it, measured between the same faces; it must be at "
            "least (2 radius + thickness)(1 - cos angle). Undoable.",
            objectSchema({{"sketch", {{"type", "integer"}}},
                          {"jog", {{"type", "number"}}},
                          {"angle", {{"type", "number"}}},
                          {"radius", {{"type", "number"}}},
                          {"flip", {{"type", "boolean"}}},
                          {"reverse", {{"type", "boolean"}}}},
                         {"sketch"}),
            [this](const json& args) {
                const FeatureId sketchId = requireId(args, "sketch");
                if (!requireFeature(sketchId).sketch) {
                    throw ToolError("Feature " + std::to_string(sketchId) + " is not a sketch");
                }
                std::map<std::string, double> params;
                for (const auto& [key, name] : {std::pair{"angle", geom::kParamAngle}, std::pair{"radius", geom::kParamRadius},
                                                std::pair{"jog", geom::kParamJog}}) {
                    if (args.contains(key) && args[key].is_number()) {
                        params[name] = args[key].get<double>();
                    }
                }
                for (const auto& [key, name] : {std::pair{"flip", geom::kParamFlip}, std::pair{"reverse", geom::kParamReverse}}) {
                    if (args.contains(key) && args[key].is_boolean() && args[key].get<bool>()) {
                        params[name] = 1.0;
                    }
                }
                std::string name;
                if (params.count(geom::kParamJog) != 0 && params[geom::kParamJog] > 0.0) {
                    int count = 0;
                    for (const Feature& feature : document.features()) {
                        count += feature.name.rfind("Jog", 0) == 0 ? 1 : 0;
                    }
                    name = "Jog" + std::to_string(count + 1);
                }
                auto command = std::make_unique<core::AddFeatureCommand>(FeatureType::SketchedBend, name, std::move(params));
                command->setSketches({sketchId});
                const FeatureId id = addAndReport(std::move(command));
                return json{{"feature", featureJson(requireFeature(id))}, {"model", modelJson()}};
            });

        add("base_flange",
            "Sheet metal. A sketch with one open chain of straight lines is the sheet seen from "
            "its edge: every corner becomes a bend with the inside 'radius' and the section is "
            "pulled out by 'depth'. A sketch with a closed outline becomes a flat plate. "
            "'thickness' of the sheet; 'k_factor' (0.44 by default) sets the flat length; instead of "
            "it 'bend_deduction' gives what a workshop measured for a 90 degree bend of inside radius "
            "'deduction_radius' (the sheet's 'radius' by default), from which the K-factor is worked "
            "out. An arc in the chain is sheet rolled to that arc (a pipe with a gap, a trough). 'flip' "
            "puts the thickness on the other side of the sketched line. Undoable.",
            objectSchema({{"sketch", {{"type", "integer"}}},
                          {"thickness", {{"type", "number"}}},
                          {"radius", {{"type", "number"}}},
                          {"depth", {{"type", "number"}}},
                          {"k_factor", {{"type", "number"}}},
                          {"bend_deduction", {{"type", "number"}}},
                          {"deduction_radius", {{"type", "number"}}},
                          {"flip", {{"type", "boolean"}}},
                          {"symmetric", {{"type", "boolean"}}}},
                         {"sketch", "thickness"}),
            [this](const json& args) {
                const FeatureId sketchId = requireId(args, "sketch");
                const Feature& sketch = requireFeature(sketchId);
                if (!sketch.sketch) {
                    throw ToolError("Feature " + std::to_string(sketchId) + " is not a sketch");
                }
                std::map<std::string, double> params = {
                    {geom::kParamThickness, requirePositive(args, "thickness")}};
                const auto number = [&](const char* key, const char* name) {
                    if (args.contains(key)) {
                        if (!args[key].is_number()) {
                            throw ParamError(std::string("'") + key + "' must be a number");
                        }
                        params[name] = args[key].get<double>();
                    }
                };
                number("radius", geom::kParamRadius);
                number("depth", geom::kParamDepth);
                number("k_factor", geom::kParamKFactor);
                if (args.contains("bend_deduction") && args["bend_deduction"].is_number()) {
                    const double radius = args.contains("deduction_radius") && args["deduction_radius"].is_number()
                                              ? args["deduction_radius"].get<double>()
                                              : (params.count(geom::kParamRadius) != 0 ? params[geom::kParamRadius] : 2.0);
                    const auto k = core::kFactorFromDeduction(params[geom::kParamThickness], radius,
                                                              args["bend_deduction"].get<double>());
                    if (!k) {
                        throw ParamError("'bend_deduction' gives a K-factor outside 0 to 1 for this thickness and radius");
                    }
                    params[geom::kParamKFactor] = *k;
                }
                for (const auto& [name, key] : {std::pair<const char*, const char*>{"flip", geom::kParamFlip},
                                                {"symmetric", geom::kParamSymmetric}}) {
                    if (args.contains(name) && args[name].is_boolean() && args[name].get<bool>()) {
                        params[key] = 1.0;
                    }
                }
                auto command = std::make_unique<core::AddFeatureCommand>(FeatureType::BaseFlange, "",
                                                                         std::move(params));
                command->setSketches({sketchId});
                const FeatureId id = addAndReport(std::move(command));
                return json{{"feature", featureJson(requireFeature(id))}, {"model", modelJson()}};
            });

        add("form",
            "Sheet metal: presses the closed outline of 'sketch', drawn on a flat face of the sheet, "
            "'depth' mm out of the sheet, away from that face ('flip' true: towards it). The outline "
            "is the inside of the pocket; its walls, square to the sheet, stand one thickness outside "
            "it. Needs a base flange (or 'thickness' for a body without one) and the exact kernel. "
            "'radius' rounds where the pocket's bottom meets its walls (a dimple or an embossed bead), "
            "inside by that radius and outside by one thickness more; it is smaller than the depth. "
            "'shape' 'louver' instead takes a rectangle, cuts it loose along one long side and tilts it "
            "about the other until that side stands 'depth' out of the sheet, with a wall at each "
            "short end ('reverse' true opens the other long side). "
            "'shape' 'bridge' takes a rectangle too: the strip is cut free along both long sides and raised. "
            "The outline must lie wholly on the sheet (not over its edge or an opening). "
            "The flat pattern stays whole there; export_flat_pattern draws the outline on the layer "
            "FORM, and the cuts a louver or a bridge needs (its open side; both long sides) as lines on the "
            "layer CUT, counted in 'formCuts'. Undoable.",
            objectSchema({{"sketch", {{"type", "integer"}}},
                          {"depth", {{"type", "number"}}},
                          {"flip", {{"type", "boolean"}}},
                          {"shape", {{"type", "string"}, {"enum", {"pocket", "louver", "bridge"}}}},
                          {"radius", {{"type", "number"}}},
                          {"reverse", {{"type", "boolean"}}},
                          {"thickness", {{"type", "number"}}}},
                         {"sketch", "depth"}),
            [this](const json& args) {
                const FeatureId sketchId = requireId(args, "sketch");
                if (!requireFeature(sketchId).sketch) {
                    throw ToolError("Feature " + std::to_string(sketchId) + " is not a sketch");
                }
                if (!args.contains("depth") || !args["depth"].is_number() || args["depth"].get<double>() <= 0.0) {
                    throw ParamError("'depth' must be a positive number");
                }
                std::map<std::string, double> params = {{geom::kParamDepth, args["depth"].get<double>()}};
                std::string name;
                if (args.contains("shape") && args["shape"].is_string()) {
                    const std::string shape = args["shape"].get<std::string>();
                    if (shape != "pocket" && shape != "louver" && shape != "bridge") {
                        throw ParamError("'shape' is pocket, louver or bridge");
                    }
                    if (shape == "bridge") {
                        // A strip cut free along both long sides of the rectangle and raised.
                        params[geom::kParamLouver] = 2.0;
                        int count = 0;
                        for (const Feature& feature : document.features()) {
                            count += feature.name.rfind("Bridge", 0) == 0 ? 1 : 0;
                        }
                        name = "Bridge" + std::to_string(count + 1);
                    }
                    if (shape == "louver") {
                        params[geom::kParamLouver] = 1.0;
                        if (args.contains("reverse") && args["reverse"].is_boolean() && args["reverse"].get<bool>()) {
                            params[geom::kParamReverse] = 1.0;
                        }
                        int count = 0;
                        for (const Feature& feature : document.features()) {
                            count += feature.name.rfind("Louver", 0) == 0 ? 1 : 0;
                        }
                        name = "Louver" + std::to_string(count + 1);
                    }
                }
                if (args.contains("flip") && args["flip"].is_boolean() && args["flip"].get<bool>()) {
                    params[geom::kParamFlip] = 1.0;
                }
                if (args.contains("thickness") && args["thickness"].is_number()) {
                    params[geom::kParamThickness] = args["thickness"].get<double>();
                }
                if (args.contains("radius") && args["radius"].is_number() && args["radius"].get<double>() > 0.0) {
                    if (params.count(geom::kParamLouver) != 0) {
                        throw ParamError("'radius' rounds a pocket, not a louver or a bridge");
                    }
                    params[geom::kParamRadius] = args["radius"].get<double>();
                }
                auto command = std::make_unique<core::AddFeatureCommand>(FeatureType::Form, name, std::move(params));
                command->setSketches({sketchId});
                const FeatureId id = addAndReport(std::move(command));
                return json{{"feature", featureJson(requireFeature(id))}, {"model", modelJson()}};
            });

        add("flat_pattern",
            "Shows the sheet of the base flange rolled out flat ('flat' true, the default) or "
            "bent again ('flat' false). A part without a base flange (an imported STEP body, say) is "
            "unfolded from its shape when it is one sheet of even thickness bent along straight lines "
            "with a radius; 'k_factor' (0.44 by default) then places its neutral layer. Adds a FlatPattern feature at the end of the tree the "
            "first time and suppresses or unsuppresses it afterwards. What is added while the sheet is "
            "flat (a cut drawn on the flat sheet, rounded corners) is made on the flat sheet: it comes "
            "after the FlatPattern in the tree with the parameter 'onFlat', is in the exported flat "
            "pattern and is not there while the sheet is bent; walls and bends added then still "
            "belong to the bent part. Cuts and holes made "
            "square through a flat face are unfolded with the sheet. Undoable.",
            objectSchema({{"flat", {{"type", "boolean"}}}, {"k_factor", {{"type", "number"}}}}),
            [this](const json& args) {
                const bool flat = !args.contains("flat") || !args["flat"].is_boolean() ||
                                  args["flat"].get<bool>();
                FeatureId id = 0;
                for (const Feature& feature : document.features()) {
                    if (feature.type == FeatureType::FlatPattern) {
                        id = feature.id;
                    }
                }
                if (id == 0) {
                    std::string error;
                    if (args.contains("k_factor") && args["k_factor"].is_number() &&
                        (args["k_factor"].get<double>() < 0.0 || args["k_factor"].get<double>() > 1.0)) {
                        throw ParamError("'k_factor' is between 0 and 1");
                    }
                    if (!geom::flatSheetOf(*kernel, document, &error)) {
                        throw ToolError("There is nothing to unfold: " + error);
                    }
                    std::map<std::string, double> params;
                    if (args.contains("k_factor") && args["k_factor"].is_number()) {
                        params[geom::kParamKFactor] = args["k_factor"].get<double>();
                    }
                    id = addAndReport(std::make_unique<core::AddFeatureCommand>(FeatureType::FlatPattern, "", std::move(params)));
                    if (!flat) {
                        history.execute(document, std::make_unique<core::SuppressFeatureCommand>(id, true));
                    }
                } else if (requireFeature(id).suppressed == flat) {
                    history.execute(document, std::make_unique<core::SuppressFeatureCommand>(id, !flat));
                }
                return json{{"feature", featureJson(requireFeature(id))}, {"model", modelJson()}};
            });

        add("sheet_from_body",
            "Makes a sheet of a part whose body is a flat plate of even thickness, however it was made "
            "(several extrudes, cuts into its outline, rounded corners, an imported STEP plate): the "
            "features that made the body are suppressed and a sketch of the plate's outline with its "
            "openings and a base flange of its thickness take their place. Edge flanges, sketched "
            "bends, forms and the flat pattern then work on it, on every straight or round edge the "
            "plate has. Fails when the part has a base flange already or its body is bent or not of "
            "even thickness. Undoable.",
            objectSchema({}),
            [this](const json&) {
                std::string reason;
                auto plate = geom::plateOfBody(*kernel, document, &reason);
                if (!plate) {
                    throw ToolError("No sheet can be made of this part: " + reason);
                }
                auto command = std::make_unique<core::SheetFromBodyCommand>(plate->made, plate->outline,
                                                                            plate->thickness, plate->flip);
                core::SheetFromBodyCommand* made = command.get();
                if (!history.execute(document, std::move(command))) {
                    throw ToolError("The sheet could not be made");
                }
                return json{{"feature", featureJson(requireFeature(made->flangeId()))}, {"model", modelJson()}};
            });

        add("export_flat_pattern",
            "Writes the flat sheet of the base flange as a DXF file in millimetres for cutting: "
            "the outline and the holes on the layer CUT, the bend lines on the layer BEND, and by "
            "each a note for the press brake on the layer BEND_TEXT (UP or DOWN, angle, inside radius); "
            "'bendList' returns the same. 'slits' counts the straight cuts added on CUT where a wall set flush "
            "with a side ends beside sheet that stays flat. 'overlapping' is true when the flat sheet lies over itself. "
            "Cuts and holes made square through a flat face of the bent sheet are laid out "
            "with it; 'missedCuts' counts those that cross a bend and are left out; 'partial' true says a part "
            "of the body is not sheet of this thickness (a boss, a block beside the sheet) and is not in the flat pattern. "
            "An opening cut through the sheet at a slant is drawn as far as it reaches on both faces of the sheet; "
            "'slantedArea' is how much of the sheet that leaves out (mm2).",
            objectSchema({{"path", {{"type", "string"}, {"description", "Output file path"}}},
                          {"from_body",
                           {{"type", "boolean"},
                            {"description", "Unfold the built body with the kernel instead of laying the sheet out from "
                                            "its features: a second way to the same drawing, for checking"}}}},
                         {"path"}),
            [this](const json& args) {
                if (!args.contains("path") || !args["path"].is_string() ||
                    args["path"].get<std::string>().empty()) {
                    throw ParamError("'path' must be a non-empty string");
                }
                const std::string path = args["path"].get<std::string>();
                std::string error;
                const bool fromBody = args.contains("from_body") && args["from_body"].is_boolean() && args["from_body"].get<bool>();
                const auto sheet = geom::flatSheetOf(*kernel, document, &error, fromBody);
                if (!sheet) {
                    throw ToolError("There is no flat pattern to export: " + error);
                }
                const core::FlatDrawing* drawing = &sheet->drawing;
                if (!io::writeDxf(*drawing, path)) {
                    throw ToolError("Writing the DXF file failed: " + path);
                }
                json bendList = json::array();
                for (const auto& bend : drawing->bends) {
                    if (bend.part) {
                        continue;
                    }
                    bendList.push_back({{"direction", bend.up ? "up" : "down"}, {"angle", bend.angle}, {"radius", bend.radius}});
                }
                return json{{"path", path},
                            {"outlines", drawing->outlines.size()},
                            {"bends", drawing->bendCount()},
                            {"slits", drawing->rips.size()},
                            {"forms", drawing->forms.size()},
                            {"formCuts", drawing->formCuts.size()},
                            {"bendList", bendList},
                            {"overlapping", drawing->overlapping},
                            {"missedCuts", drawing->missed},
                            {"partial", drawing->partial},
                            {"slantedArea", drawing->slanted},
                            {"fromBody", sheet->fromBody}};
            });

        add("structural_member",
            "Weldment: puts a bar along every line of a sketch (construction lines excepted), "
            "centred on the line. 'profile' is rect_tube (default), round_tube, angle, flat_bar, round_bar, "
            "i_beam or channel; 'width' across in the sketch plane (the diameter of round ones), "
            "'height' square to it, 'wall' thickness (the web's), 'flange' thickness and 'root' radius of an I or a U; or 'standard' "
            "as {type: ipe|hea|heb|hem|upe, size}. 'turn' the section by degrees. 'corner' of two bars: mitred (default), "
            "first_through, second_through (the other stops at its side) or square (they overlap). "
            "Ends are fitted to the bars they run into, also of earlier frames, unless 'fit' is false. Undoable.",
            objectSchema({{"sketch", {{"type", "integer"}}},
                          {"profile", {{"type", "string"},
                                       {"enum", {"rect_tube", "round_tube", "angle", "flat_bar", "round_bar", "i_beam", "channel"}}}},
                          {"width", {{"type", "number"}}},
                          {"height", {{"type", "number"}}},
                          {"wall", {{"type", "number"}}},
                          {"flange", {{"type", "number"}}},
                          {"root", {{"type", "number"}}},
                          {"turn", {{"type", "number"}}},
                          {"standard", {{"type", "object"}, {"properties", {{"type", {{"type", "string"}}}, {"size", {{"type", "string"}}}}}}},
                          {"corner", {{"type", "string"}, {"enum", {"mitred", "first_through", "second_through", "square"}}}},
                          {"fit", {{"type", "boolean"}}},
                          {"miter", {{"type", "boolean"}, {"description", "false: the corners square"}}}},
                         {"sketch"}),
            [this](const json& args) {
                const FeatureId sketchId = requireId(args, "sketch");
                const Feature& sketch = requireFeature(sketchId);
                if (!sketch.sketch) {
                    throw ToolError("Feature " + std::to_string(sketchId) + " is not a sketch");
                }
                static const char* const kinds[] = {"rect_tube", "round_tube", "angle", "flat_bar", "round_bar", "i_beam", "channel"};
                const std::string kind = args.value("profile", std::string("rect_tube"));
                int index = -1;
                for (int i = 0; i < 7; ++i) {
                    if (kind == kinds[i]) {
                        index = i;
                    }
                }
                if (index < 0) {
                    throw ParamError("'profile' must be rect_tube, round_tube, angle, flat_bar, round_bar, i_beam or channel");
                }
                std::map<std::string, double> params;
                if (args.contains("standard")) {
                    const json& standard = args["standard"];
                    static const std::map<std::string, core::ToolboxKind> types = {{"ipe", core::ToolboxKind::IBeam}, {"hea", core::ToolboxKind::WideBeamA}, {"heb", core::ToolboxKind::WideBeamB},
                                                                                   {"hem", core::ToolboxKind::WideBeamM}, {"upe", core::ToolboxKind::Channel}};
                    const auto type = standard.is_object() && standard.contains("type") && standard["type"].is_string() ? types.find(standard["type"].get<std::string>()) : types.end();
                    const auto found = type != types.end() && standard.contains("size") && standard["size"].is_string() ? core::standardMember(type->second, standard["size"].get<std::string>()) : std::nullopt;
                    if (!found) {
                        throw ParamError("'standard' must be {type: ipe, hea, heb, hem or upe, size: one of its table}");
                    }
                    params = {{geom::kParamProfile, static_cast<double>(found->kind)}, {geom::kParamWidth, found->width}, {geom::kParamHeight, found->height},
                              {geom::kParamWall, found->wall}, {geom::kParamFlange, found->flange}, {geom::kParamRoot, found->root}};
                } else {
                    params = {{geom::kParamProfile, static_cast<double>(index)}, {geom::kParamWidth, requirePositive(args, "width")}};
                }
                const auto number = [&](const char* key, const char* name) {
                    if (args.contains(key)) {
                        if (!args[key].is_number()) {
                            throw ParamError(std::string("'") + key + "' must be a number");
                        }
                        params[name] = args[key].get<double>();
                    }
                };
                number("height", geom::kParamHeight);
                number("wall", geom::kParamWall);
                number("flange", geom::kParamFlange);
                number("root", geom::kParamRoot);
                number("turn", geom::kParamTurn);
                if (!args.contains("fit") || !args["fit"].is_boolean() || args["fit"].get<bool>()) {
                    params[geom::kParamTrim] = 1.0;
                }
                if (args.contains("corner")) {
                    const std::string corner = args["corner"].is_string() ? args["corner"].get<std::string>() : std::string();
                    const std::vector<std::string> corners = {"square", "mitred", "first_through", "second_through"};
                    const auto at = std::find(corners.begin(), corners.end(), corner);
                    if (at == corners.end()) {
                        throw ParamError("'corner' must be mitred, first_through, second_through or square");
                    }
                    params[geom::kParamMiter] = static_cast<double>(at - corners.begin());
                }
                if (args.contains("miter") && args["miter"].is_boolean() && !args["miter"].get<bool>()) {
                    params[geom::kParamMiter] = 0.0;
                }
                Feature probe;
                probe.type = FeatureType::StructuralMember;
                probe.params = params;
                std::string error;
                const core::MemberProfile profile = geom::memberProfileOf(probe);
                if (!core::memberSection(profile, &error) ||
                    core::membersOf(*sketch.sketch, profile, true, &error).empty()) {
                    throw ToolError("The members cannot be made: " + error);
                }
                auto command = std::make_unique<core::AddFeatureCommand>(
                    FeatureType::StructuralMember, "", std::move(params));
                command->setSketches({sketchId});
                const FeatureId id = addAndReport(std::move(command));
                return json{{"feature", featureJson(requireFeature(id))}, {"model", modelJson()}};
            });

        const auto facesOf = [](const json& args) {
            std::vector<int> faces;
            if (args.contains("faces") && args["faces"].is_array()) {
                for (const json& face : args["faces"]) {
                    if (!face.is_number_integer() || face.get<int>() < 0) {
                        throw ParamError("'faces' must be an array of face ids");
                    }
                    faces.push_back(face.get<int>());
                }
            }
            return faces;
        };
        // A plate of a frame: kept only when it can be made.
        const auto addPlate = [this](FeatureType type, std::map<std::string, double> params, std::vector<int> faces) {
            auto command = std::make_unique<core::AddFeatureCommand>(type, "", std::move(params));
            command->setFaces(std::move(faces));
            const FeatureId id = addAndReport(std::move(command));
            const std::string name = requireFeature(id).name;
            const geom::BuildResult built = geom::buildModel(*kernel, document);
            for (const std::string& each : built.errors) {
                if (each.rfind(name + ": ", 0) == 0) {
                    history.undo(document);
                    throw ToolError(each);
                }
            }
            return json{{"feature", featureJson(requireFeature(id))}, {"model", modelJson()}};
        };
        const auto optional = [](const json& args, std::map<std::string, double>& params, const char* key) {
            if (args.contains(key)) {
                if (!args[key].is_number()) {
                    throw ParamError(std::string("'") + key + "' must be a number");
                }
                params[key] = args[key].get<double>();
            }
        };
        add("end_cap",
            "Weldment: closes the flat ends of bars, 'faces' (face ids of the present body, as in get_model), with plates 'thickness' mm "
            "thick. 'position': on (default, on the end), flush (the bar is cut shorter by it) or inside a hollow bar, 'setback' from its "
            "end; its edge 'inset' inside the bar's outline (inside: the play round it). Undoable.",
            objectSchema({{"faces", {{"type", "array"}, {"items", {{"type", "integer"}}}}},
                          {"thickness", {{"type", "number"}}},
                          {"position", {{"type", "string"}, {"enum", {"on", "flush", "inside"}}}},
                          {"inset", {{"type", "number"}}},
                          {"setback", {{"type", "number"}}}},
                         {"faces", "thickness"}),
            [=](const json& args) {
                std::map<std::string, double> params = {{geom::kParamThickness, requirePositive(args, "thickness")}};
                optional(args, params, geom::kParamInset), optional(args, params, geom::kParamSetback);
                const std::string position = args.value("position", std::string("on"));
                if (position != "on" && position != "flush" && position != "inside") {
                    throw ParamError("'position' must be on, flush or inside");
                }
                params[geom::kParamPosition] = position == "flush" ? 1.0 : position == "inside" ? 2.0 : 0.0;
                return addPlate(FeatureType::EndCap, std::move(params), facesOf(args));
            });
        add("gusset",
            "Weldment: a plate 'thickness' mm thick in the corner of two flat 'faces' (two face ids), 'leg1' along the first and 'leg2' "
            "along the second (as leg1 when left out). 'toe': the height of its two ends, 'notch': cut off in the corner for the weld "
            "there, 'offset' from the middle of the corner, 'count' of them 'spacing' apart. Undoable.",
            objectSchema({{"faces", {{"type", "array"}, {"items", {{"type", "integer"}}}}},
                          {"thickness", {{"type", "number"}}},
                          {"leg1", {{"type", "number"}}},
                          {"leg2", {{"type", "number"}}},
                          {"toe", {{"type", "number"}}},
                          {"notch", {{"type", "number"}}},
                          {"offset", {{"type", "number"}}},
                          {"count", {{"type", "integer"}}},
                          {"spacing", {{"type", "number"}}}},
                         {"faces", "thickness", "leg1"}),
            [=](const json& args) {
                std::map<std::string, double> params = {{geom::kParamThickness, requirePositive(args, "thickness")}, {geom::kParamLeg1, requirePositive(args, "leg1")}};
                for (const char* key : {geom::kParamLeg2, geom::kParamToe, geom::kParamNotch, geom::kParamOffset, geom::kParamCount, geom::kParamSpacing}) {
                    optional(args, params, key);
                }
                return addPlate(FeatureType::Gusset, std::move(params), facesOf(args));
            });

        add("cut_list",
            "The bill of the part's welded frame, equal pieces together: bars with their profile, size in mm, length along the longest "
            "side and the angles of the two end cuts to the axis in degrees (90 is square; 'shaped' ends follow what they meet), end "
            "caps, gussets and other parts, how many and the mass of one in kg. 'cutting': the bars cut out of 'stock' lengths (mm, "
            "6000 by default) with 'saw' mm lost at every cut (3). 'welds': where the pieces are welded, fillet or butt, the throat "
            "and the length in mm; 'throat' sets the fillets' (by default 0.7 of the thinner wall).",
            objectSchema({{"stock", {{"type", "array"}, {"items", {{"type", "number"}}}}}, {"saw", {{"type", "number"}}}, {"throat", {{"type", "number"}}}}),
            [this](const json& args) {
                static const char* const kinds[] = {"rect_tube", "round_tube", "angle", "flat_bar", "round_bar", "i_beam", "channel"};
                json rows = json::array();
                double total = 0.0;
                if (!kernel->isExact()) {
                    for (const core::CutRow& row : geom::cutListOf(document)) {
                        rows.push_back({{"profile", kinds[static_cast<int>(row.profile.kind)]},
                                        {"size", core::sizeText(row.profile)},
                                        {"length", row.length},
                                        {"angles", {row.startAngle, row.endAngle}},
                                        {"count", row.count}});
                        total += row.length * row.count;
                    }
                    return json{{"rows", rows}, {"totalLength", total}};
                }
                std::vector<double> stock;
                if (args.contains("stock") && args["stock"].is_array()) {
                    for (const json& each : args["stock"]) {
                        if (!each.is_number() || each.get<double>() <= 0.0) {
                            throw ParamError("'stock' must be an array of lengths in mm");
                        }
                        stock.push_back(each.get<double>());
                    }
                }
                const geom::WeldList list = geom::weldList(*kernel, document);
                const std::vector<std::string> names = geom::weldNames(list);
                for (std::size_t i = 0; i < list.items.size(); ++i) {
                    const geom::WeldItem& item = list.items[i];
                    json row = {{"name", names[i]}, {"size", geom::sizeText(item)}, {"count", item.pieces.size()}, {"mass", item.mass}};
                    if (item.kind == geom::WeldBody::Kind::Bar) {
                        row["profile"] = kinds[static_cast<int>(item.profile.kind)];
                        row["length"] = item.length;
                        row["angles"] = {item.angle[0], item.angle[1]};
                        row["shaped"] = {item.shaped[0], item.shaped[1]};
                        total += item.length * static_cast<double>(item.pieces.size());
                    } else {
                        row["part"] = item.kind == geom::WeldBody::Kind::EndCap ? "end_cap" : item.kind == geom::WeldBody::Kind::Gusset ? "gusset" : "other";
                    }
                    rows.push_back(row);
                }
                json cutting = json::array(), welds = json::array();
                for (const geom::WeldCutting& each : geom::weldCutting(document, list, names, stock, args.value("saw", 3.0))) {
                    json bars = json::array();
                    for (const core::BarStock& bar : each.bars) {
                        json cuts = json::array();
                        for (const auto& [name, length] : bar.cuts) {
                            cuts.push_back({{"name", name}, {"length", length}});
                        }
                        bars.push_back({{"length", bar.length}, {"rest", bar.rest}, {"cuts", cuts}});
                    }
                    cutting.push_back({{"profile", core::memberKindName(each.profile.kind)}, {"size", core::sizeText(each.profile)}, {"massPerMetre", each.massPerMetre}, {"bars", bars}});
                }
                const auto seams = geom::weldSeams(*kernel, list, args.value("throat", 0.0));
                for (const geom::WeldRow& row : geom::weldRows(list, seams)) {
                    welds.push_back({{"between", {names[row.itemA], names[row.itemB]}}, {"type", row.fillet ? "fillet" : "butt"}, {"throat", row.throat}, {"length", row.length}, {"count", row.count}});
                }
                return json{{"rows", rows}, {"totalLength", total}, {"mass", list.mass}, {"cutting", cutting}, {"welds", welds}, {"weldMetal", geom::weldMetal(seams)}};
            });
        add("weldment_assembly",
            "Saves the part's welded frame as an assembly '*.ctrl3dasm' at 'path': every different bar, cap and gusset as a part of its own "
            "in '<name>.parts' beside it, each placed wherever it stands, and the fillet welds as solids unless 'welds' is false. The open "
            "document stays as it is.",
            objectSchema({{"path", {{"type", "string"}}}, {"welds", {{"type", "boolean"}}}, {"throat", {{"type", "number"}}}}, {"path"}),
            [this](const json& args) {
                if (!args.contains("path") || !args["path"].is_string()) {
                    throw ParamError("'path' must be a string");
                }
                const geom::WeldList list = geom::weldList(*kernel, document);
                const geom::Shape beads = args.value("welds", true) ? geom::weldBeads(*kernel, list, geom::weldSeams(*kernel, list, args.value("throat", 0.0))) : geom::Shape{};
                Document made;
                std::string error;
                if (!geom::saveWeldAssembly(*kernel, document, list, geom::weldNames(list), beads, "Welds", args["path"].get<std::string>(),
                                            [](const Document& each, const std::string& to, std::string& why) { return io::save(each, to, why); }, made, error)) {
                    throw ToolError("The assembly could not be made: " + error);
                }
                return json{{"path", args["path"]}, {"parts", list.items.size() + (beads.isNull() ? 0 : 1)}, {"placed", made.components().size()}};
            });

        add("shell",
            "Hollows the body, leaving walls 'thickness' mm thick, and opens it at 'faces' (face "
            "ids of the present body, as in get_model; at least one). The walls lie inside the "
            "present surface, or outside it with 'outward'. Undoable.",
            objectSchema({{"faces", {{"type", "array"}, {"items", {{"type", "integer"}}}}},
                          {"thickness", {{"type", "number"}}},
                          {"outward", {{"type", "boolean"}}}},
                         {"faces", "thickness"}),
            [this](const json& args) {
                const double thickness = requirePositive(args, "thickness");
                std::vector<int> faces;
                if (!args.contains("faces") || !args["faces"].is_array() || args["faces"].empty()) {
                    throw ParamError("'faces' must be a non-empty array of face ids");
                }
                for (const json& face : args["faces"]) {
                    if (!face.is_number_integer() || face.get<int>() < 0) {
                        throw ParamError("'faces' must be a non-empty array of face ids");
                    }
                    faces.push_back(face.get<int>());
                }
                std::map<std::string, double> params = {{geom::kParamThickness, thickness}};
                if (args.contains("outward") && args["outward"].is_boolean() &&
                    args["outward"].get<bool>()) {
                    params[geom::kParamOutward] = 1.0;
                }
                auto command = std::make_unique<core::AddFeatureCommand>(FeatureType::Shell, "",
                                                                         std::move(params));
                command->setFaces(std::move(faces));
                const FeatureId id = addAndReport(std::move(command));
                return json{{"feature", featureJson(requireFeature(id))}, {"model", modelJson()}};
            });

        add("cut",
            "Removes material: cuts the closed profiles of a sketch 'depth' mm into the body "
            "(the side with material is found automatically), or through everything with "
            "'through'. Undoable.",
            sweepSchema, [this](const json& args) { return sweep(args, FeatureType::Cut); });

        const auto blendSchema = [](const char* key) {
            return objectSchema(
                {{key, {{"type", "number"}, {"description", "mm"}}},
                 {"edges",
                  {{"type", "array"},
                   {"description", "Edge ids of the current body; omit for all edges"},
                   {"items", {{"type", "integer"}}}}}},
                {key});
        };
        add("fillet", "Rounds edges of the body with the given radius. Undoable.",
            blendSchema("radius"),
            [this](const json& args) { return blend(args, FeatureType::Fillet, geom::kParamRadius); });
        add("chamfer", "Bevels edges of the body by the given distance. Undoable.",
            blendSchema("distance"), [this](const json& args) {
                return blend(args, FeatureType::Chamfer, geom::kParamDistance);
            });

        add("set_param",
            "Changes one numeric parameter of a feature, for example the depth of an extrude or "
            "the radius of a fillet, and rebuilds the model. Undoable.",
            objectSchema({{"id", {{"type", "integer"}}},
                          {"key", {{"type", "string"}}},
                          {"value", {{"type", "number"}}}},
                         {"id", "key", "value"}),
            [this](const json& args) {
                const FeatureId id = requireId(args);
                if (!args.contains("key") || !args["key"].is_string() ||
                    !args.contains("value") || !args["value"].is_number()) {
                    throw ParamError("'key' must be a string and 'value' a number");
                }
                requireFeature(id);
                history.execute(document, std::make_unique<core::SetParamCommand>(
                                              id, args["key"].get<std::string>(),
                                              args["value"].get<double>()));
                return json{{"feature", featureJson(requireFeature(id))}, {"model", modelJson()}};
            });

        add("import_step",
            "Imports a STEP file as a feature. It becomes the body, or is united with the "
            "existing body. Needs an exact kernel. Undoable.",
            objectSchema({{"path", {{"type", "string"}, {"description", "STEP file path"}}}},
                         {"path"}),
            [this](const json& args) {
                if (!args.contains("path") || !args["path"].is_string() ||
                    args["path"].get<std::string>().empty()) {
                    throw ParamError("'path' must be a non-empty string");
                }
                auto command = std::make_unique<core::AddFeatureCommand>(FeatureType::Import);
                command->setPath(args["path"].get<std::string>());
                const FeatureId id = addAndReport(std::move(command));
                return json{{"feature", featureJson(requireFeature(id))}, {"model", modelJson()}};
            });

        add("import_step_assembly",
            "Opens a STEP file taken apart: every part in a file of its own with its name and colour, sub-assemblies as "
            "assemblies, all in their places. The parts are written next to 'assembly_path' in a '.parts' folder. "
            "Replaces the open document; not undoable. Needs an exact kernel.",
            objectSchema({{"path", {{"type", "string"}, {"description", "The STEP file"}}},
                          {"assembly_path", {{"type", "string"}, {"description", "Where to save the *.ctrl3dasm"}}}},
                         {"path", "assembly_path"}),
            [this](const json& args) {
                if (!args.contains("path") || !args["path"].is_string() || !args.contains("assembly_path") || !args["assembly_path"].is_string()) {
                    throw ParamError("'path' and 'assembly_path' must be strings");
                }
                Document imported;
                geom::StepImportStats stats;
                std::string error;
                if (!geom::importStepAssembly(*kernel, args["path"].get<std::string>(), args["assembly_path"].get<std::string>(),
                                              [](const Document& each, const std::string& to, std::string& why) { return io::save(each, to, why); }, imported, stats, error)) {
                    throw ToolError("Import failed: " + error);
                }
                document = std::move(imported);
                history.clear();
                shape = {};
                json result = documentJson();
                result["parts"] = stats.parts, result["assemblies"] = stats.assemblies, result["placed"] = stats.components, result["skipped"] = stats.skipped;
                return result;
            });

        add("import_freecad",
            "Imports a FreeCAD document (*.FCStd) as an assembly: every visible solid becomes a "
            "component placed where FreeCAD had it (App::Part, the Assembly workbench, Assembly3, "
            "Assembly4, A2plus, links to other files). Shapes are written next to "
            "'assembly_path' in a '.parts' folder. PartDesign bodies whose history can be rebuilt "
            "exactly (pads, pockets, fillets, chamfers on axis-aligned sketches) become ctrl3CAD parts "
            "with a feature tree; the rest come in as solids. Joints are not imported. "
            "Replaces the open document; not undoable.",
            objectSchema({{"path", {{"type", "string"}, {"description", "The *.FCStd file"}}},
                          {"assembly_path",
                           {{"type", "string"}, {"description", "Where to save the *.ctrl3dasm"}}}},
                         {"path", "assembly_path"}),
            [this](const json& args) {
                if (!args.contains("path") || !args["path"].is_string() ||
                    !args.contains("assembly_path") || !args["assembly_path"].is_string()) {
                    throw ParamError("'path' and 'assembly_path' must be strings");
                }
                Document imported;
                std::vector<std::string> warnings;
                std::string error;
                io::FreeCadImportStats stats;
                const io::SolidCheck check = [this](const Document& part, const std::string& brep) {
                    return geom::sameSolid(*kernel, part, brep);
                };
                if (!io::importFreeCad(args["path"].get<std::string>(),
                                       args["assembly_path"].get<std::string>(), imported, warnings,
                                       error, kernel->isExact() ? check : io::SolidCheck{}, &stats)) {
                    throw ToolError("Import failed: " + error);
                }
                document = std::move(imported);
                history.clear();
                shape = {};
                json result = documentJson();
                result["warnings"] = warnings;
                result["partsWithHistory"] = stats.partsWithHistory;
                result["featuresConverted"] = stats.featuresConverted;
                result["featuresAsSolid"] = stats.featuresAsSolid;
                return result;
            });

        add("new_assembly",
            "Discards the current document and starts an empty assembly. Components are added "
            "with add_component; save it with save_document as *.ctrl3dasm.",
            objectSchema({{"name", {{"type", "string"}}}}),
            [this](const json& args) {
                std::string name = "Assembly1";
                if (args.contains("name") && args["name"].is_string() &&
                    !args["name"].get<std::string>().empty()) {
                    name = args["name"].get<std::string>();
                }
                document = Document(DocumentType::Assembly, std::move(name));
                history.clear();
                shape = {};
                return documentJson();
            });

        const json placementProperties = {
            {"placement",
             {{"type", "array"},
              {"items", {{"type", "number"}}},
              {"description", "Twelve numbers: the three rows of [R | t], translation in mm"}}},
            {"position",
             {{"type", "array"},
              {"items", {{"type", "number"}}},
              {"description", "[x, y, z] in mm; keeps the rotation"}}}};

        {
            json properties = placementProperties;
            properties["path"] = {{"type", "string"},
                                  {"description",
                                   "A part (*.ctrl3d), an assembly (*.ctrl3dasm) or geometry "
                                   "(*.step, *.stp, *.brep, *.brp)"}};
            properties["name"] = {{"type", "string"}};
            add("add_component",
                "Places a file in the open assembly as a new component. Several components may "
                "use the same file. Undoable.",
                objectSchema(properties, {"path"}),
                [this](const json& args) {
                    if (document.type() != DocumentType::Assembly) {
                        throw ToolError("The open document is not an assembly; use new_assembly");
                    }
                    if (!args.contains("path") || !args["path"].is_string()) {
                        throw ParamError("'path' must be a string");
                    }
                    core::Component component;
                    component.path = args["path"].get<std::string>();
                    if (core::componentKind(component.path) == core::ComponentKind::Unknown) {
                        throw ToolError("This kind of file cannot be placed in an assembly");
                    }
                    if (args.contains("name") && args["name"].is_string()) {
                        component.name = args["name"].get<std::string>();
                    }
                    readPlacement(args, component.placement);
                    auto command = std::make_unique<core::AddComponentCommand>(std::move(component));
                    core::AddComponentCommand* added = command.get();
                    if (!history.execute(document, std::move(command))) {
                        throw ToolError("The component could not be added");
                    }
                    json result = componentJson(*document.findComponent(added->id()));
                    result["model"] = modelJson();
                    return result;
                });
        }

        {
            json properties = placementProperties;
            properties["id"] = {{"type", "integer"}};
            properties["name"] = {{"type", "string"}};
            properties["hidden"] = {{"type", "boolean"}};
            properties["fixed"] = {{"type", "boolean"}};
            properties["color"] = {{"type", "string"}};
            add("set_component",
                "Changes a component of the assembly: its placement or position, name, hidden or "
                "fixed state, 'color' (#RRGGBB; empty: its own look). Fields left out stay as they are. Undoable.",
                objectSchema(properties, {"id"}),
                [this](const json& args) {
                    core::Component component = requireComponent(args);
                    readPlacement(args, component.placement);
                    if (args.contains("name") && args["name"].is_string() &&
                        !args["name"].get<std::string>().empty()) {
                        component.name = args["name"].get<std::string>();
                    }
                    if (args.contains("hidden") && args["hidden"].is_boolean()) {
                        component.hidden = args["hidden"].get<bool>();
                    }
                    if (args.contains("fixed") && args["fixed"].is_boolean()) {
                        component.fixed = args["fixed"].get<bool>();
                    }
                    if (args.contains("color") && args["color"].is_string()) {
                        const std::string c = args["color"].get<std::string>();
                        if (c.empty()) {
                            component.color = 0;
                        } else {
                            if (c.size() != 7 || c[0] != '#' || c.find_first_not_of("0123456789abcdefABCDEF", 1) != std::string::npos)
                                throw ToolError("'color' is #RRGGBB");
                            component.color = 0xFF000000u | static_cast<std::uint32_t>(std::stoul(c.substr(1), nullptr, 16));
                        }
                    }
                    const core::ComponentId id = component.id;
                    history.execute(document,
                                    std::make_unique<core::SetComponentCommand>(id, std::move(component)));
                    return componentJson(*document.findComponent(id));
                });
        }

        add("add_mate",
            "Adds a mate between two components and moves the free ones so that it holds. "
            "'type' is Coincident (two flat faces in one plane, facing each other), Distance "
            "(the same, 'distance' mm apart), Concentric (two round faces on one axis), or one "
            "that only turns: Parallel, Perpendicular, or Angle ('angle' degrees between the two "
            "directions, 0..180). Tangent puts a round face on a flat one or against another "
            "round one: a round side gives the point and direction of its axis and its 'radius', "
            "a flat side gives no radius; 'aligned' with two round faces makes them touch from "
            "within. Each "
            "side gives the component id and, in the component's own coordinates, a point and "
            "a direction: the outward normal of the flat face, or the direction of the axis. "
            "A side may say its 'kind': Plane, Axis, Line (a straight edge) or Point (a corner, no direction); Coincident and "
            "Distance take any two of them, Parallel, Perpendicular and Angle also a Line against a Plane, Concentric an Axis and a Point. "
            "'aligned' makes flat faces look the same way. Fails when the mates cannot all "
            "hold. Undoable.",
            objectSchema({{"type", {{"type", "string"}, {"enum", {"Coincident", "Distance", "Concentric", "Parallel",
                                                              "Perpendicular", "Angle", "Tangent"}}}},
                          {"a", {{"type", "object"}}},
                          {"b", {{"type", "object"}}},
                          {"distance", {{"type", "number"}}},
                          {"angle", {{"type", "number"}}},
                          {"aligned", {{"type", "boolean"}}}},
                         {"type", "a", "b"}),
            [this](const json& args) {
                if (document.type() != DocumentType::Assembly) {
                    throw ToolError("The open document is not an assembly");
                }
                const std::string type = args.value("type", std::string());
                core::Mate mate;
                if (!core::mateTypeFromString(type, mate.type)) {
                    throw ParamError("'type' must be Coincident, Distance, Concentric, Parallel, "
                                     "Perpendicular, Angle or Tangent");
                }
                if (mate.type == core::Mate::Type::Angle) {
                    if (!args.contains("angle") || !args["angle"].is_number() ||
                        args["angle"].get<double>() < 0.0 || args["angle"].get<double>() > 180.0) {
                        throw ParamError("'angle' must be between 0 and 180 degrees");
                    }
                    mate.angle = args["angle"].get<double>();
                }
                const auto kind = mate.type == core::Mate::Type::Concentric
                                      ? core::MateAnchor::Kind::Axis : core::MateAnchor::Kind::Plane;
                if (!args.contains("a") || !args.contains("b")) {
                    throw ParamError("'a' and 'b' are required");
                }
                mate.a = readAnchor(args["a"], kind);
                mate.b = readAnchor(args["b"], kind);
                if (mate.type == core::Mate::Type::Tangent) {
                    // A side with a radius is a round face, one without is flat.
                    for (core::MateAnchor* side : {&mate.a, &mate.b}) {
                        if (args[side == &mate.a ? "a" : "b"].contains("kind")) continue;
                        side->kind = side->radius > 0.0 ? core::MateAnchor::Kind::Axis
                                                         : core::MateAnchor::Kind::Plane;
                    }
                    if (mate.a.radius <= 0.0 && mate.b.radius <= 0.0) {
                        throw ParamError("Tangent needs a 'radius' on at least one side: the round face");
                    }
                }
                if (const char* problem = core::mateProblem(mate.type, mate.a, mate.b)) {
                    throw ParamError(problem);
                }
                if (mate.a.component == mate.b.component) {
                    throw ToolError("A mate needs two different components");
                }
                if (args.contains("distance") && args["distance"].is_number()) {
                    mate.distance = args["distance"].get<double>();
                }
                if (args.contains("aligned") && args["aligned"].is_boolean()) {
                    mate.aligned = args["aligned"].get<bool>();
                }
                std::vector<core::Component> components = document.components();
                std::vector<core::Mate> mates = document.mates();
                mates.push_back(mate);
                std::string error;
                if (!core::solveMates(components, mates, mate.a.component, &error)) {
                    throw ToolError("The mate cannot hold: " + error);
                }
                history.execute(document, std::make_unique<core::SetAssemblyCommand>(
                                              std::move(components), std::move(mates), "Add mate"));
                return documentJson();
            });

        add("remove_mate", "Removes a mate from the assembly. Undoable.",
            objectSchema({{"id", {{"type", "integer"}}}}, {"id"}),
            [this](const json& args) {
                if (!args.contains("id") || !args["id"].is_number_unsigned() ||
                    document.findMate(args["id"].get<core::MateId>()) == nullptr) {
                    throw ToolError("No mate with this id");
                }
                const core::MateId id = args["id"].get<core::MateId>();
                std::vector<core::Mate> mates;
                for (const core::Mate& mate : document.mates()) {
                    if (mate.id != id) {
                        mates.push_back(mate);
                    }
                }
                history.execute(document, std::make_unique<core::SetAssemblyCommand>(
                                              document.components(), std::move(mates), "Remove mate"));
                return documentJson();
            });

        add("add_joint",
            "Adds a joint: the component 'moving' turns about an axis of the component 'base' "
            "(type Revolute, value in degrees) or slides along it (Prismatic, value in mm). "
            "'point' and 'direction' give the axis in the assembly's coordinates as the "
            "components stand now; that pose is value 0. 'low' and 'high' limit the value. "
            "Joints in a row make an arm: the base of one may be moved by another; a component "
            "is moved by one joint at most. Undoable.",
            objectSchema({{"type", {{"type", "string"}, {"enum", {"Revolute", "Prismatic"}}}},
                          {"base", {{"type", "integer"}}},
                          {"moving", {{"type", "integer"}}},
                          {"point", {{"type", "array"}, {"items", {{"type", "number"}}}}},
                          {"direction", {{"type", "array"}, {"items", {{"type", "number"}}}}},
                          {"low", {{"type", "number"}}},
                          {"high", {{"type", "number"}}},
                          {"name", {{"type", "string"}}}},
                         {"type", "base", "moving", "point", "direction"}),
            [this](const json& args) {
                core::Joint::Type type = core::Joint::Type::Revolute;
                if (!args.contains("type") || !args["type"].is_string() ||
                    !core::jointTypeFromString(args["type"].get<std::string>(), type)) {
                    throw ToolError("'type' is Revolute or Prismatic");
                }
                const auto vector = [&](const char* key) {
                    if (!args.contains(key) || !args[key].is_array() || args[key].size() != 3) {
                        throw ToolError(std::string("'") + key + "' is three numbers");
                    }
                    return args[key].get<std::array<double, 3>>();
                };
                const auto component = [&](const char* key) -> const core::Component& {
                    const core::Component* found =
                        args.contains(key) && args[key].is_number_integer()
                            ? document.findComponent(args[key].get<core::ComponentId>())
                            : nullptr;
                    if (found == nullptr) {
                        throw ToolError(std::string("No component with the id given as '") + key + "'");
                    }
                    return *found;
                };
                const core::Component& base = component("base");
                const core::Component& moving = component("moving");
                const std::array<double, 3> direction = vector("direction");
                if (base.id == moving.id || (direction[0] == 0.0 && direction[1] == 0.0 && direction[2] == 0.0)) {
                    throw ToolError("A joint needs two different components and a direction that is not zero");
                }
                core::Joint joint = core::makeJoint(type, base, moving, vector("point"), direction);
                if (args.contains("low") && args["low"].is_number()) {
                    joint.low = args["low"].get<double>();
                }
                if (args.contains("high") && args["high"].is_number()) {
                    joint.high = args["high"].get<double>();
                }
                if (args.contains("name") && args["name"].is_string()) {
                    joint.name = args["name"].get<std::string>();
                }
                // No circles: the base must not hang on what it is to move.
                core::ComponentId up = base.id;
                for (std::size_t guard = 0; guard <= document.joints().size(); ++guard) {
                    const core::Joint* carrier = nullptr;
                    for (const core::Joint& each : document.joints()) {
                        if (each.moving == up) {
                            carrier = &each;
                        }
                    }
                    if (carrier == nullptr) {
                        break;
                    }
                    up = carrier->base;
                    if (up == moving.id) {
                        throw ToolError("The base already hangs on the moving component; joints cannot go in a circle");
                    }
                }
                std::vector<core::Joint> joints = document.joints();
                joints.push_back(std::move(joint));
                if (!history.execute(document, std::make_unique<core::SetJointsCommand>(std::move(joints), "Add joint"))) {
                    throw ToolError("The component is already moved by another joint");
                }
                return json{{"joint", jointJson(document.joints().back())}, {"document", documentJson()}};
            });

        add("set_joints",
            "Moves joints: 'values' is a list of {id, value} (degrees or mm), all applied in one "
            "step, so a whole pose of an arm is one call; values past a joint's limits stop at "
            "the limit. An entry may also give new 'low' and 'high', 'speed' (the fastest it may "
            "move, degrees or mm a second, 0 not said), or couple the joint to "
            "another: 'driver' (a joint id, 0 to free it) and 'ratio' make it follow that joint, "
            "value = offset + ratio * driver's value, from where both stand now (gears: -z1/z2; "
            "screw: mm per degree; rack: degrees per mm). Setting the value of a driven joint "
            "moves its driver. Returns the joints and where "
            "every component now is. Undoable.",
            objectSchema({{"values", {{"type", "array"}, {"items", {{"type", "object"}}}}}}, {"values"}),
            [this](const json& args) {
                if (!args.contains("values") || !args["values"].is_array()) {
                    throw ToolError("'values' is a list of {id, value}");
                }
                std::vector<core::Joint> joints = document.joints();
                for (const json& entry : args["values"]) {
                    if (!entry.is_object() || !entry.contains("id") || !entry["id"].is_number_integer()) {
                        throw ToolError("Each entry of 'values' needs the 'id' of a joint");
                    }
                    const core::JointId id = entry["id"].get<core::JointId>();
                    bool found = false;
                    for (core::Joint& joint : joints) {
                        if (joint.id != id) {
                            continue;
                        }
                        found = true;
                        if (entry.contains("low") && entry["low"].is_number()) {
                            joint.low = entry["low"].get<double>();
                        }
                        if (entry.contains("high") && entry["high"].is_number()) {
                            joint.high = entry["high"].get<double>();
                        }
                        if (entry.contains("speed") && entry["speed"].is_number()) {
                            joint.speed = std::max(entry["speed"].get<double>(), 0.0);
                        }
                        // A coupling: this joint follows 'driver' by 'ratio' from where both stand now.
                        if (entry.contains("driver") && entry["driver"].is_number_integer()) {
                            joint.driver = entry["driver"].get<core::JointId>();
                            if (entry.contains("ratio") && entry["ratio"].is_number()) {
                                joint.ratio = entry["ratio"].get<double>();
                            }
                            for (const core::Joint& other : joints) {
                                if (other.id == joint.driver) {
                                    joint.offset = joint.value - joint.ratio * other.value;
                                }
                            }
                        }
                    }
                    if (found && entry.contains("value") && entry["value"].is_number()) {
                        core::driveJoint(joints, id, entry["value"].get<double>());
                    }
                    if (!found) {
                        throw ToolError("No joint with id " + std::to_string(id));
                    }
                }
                if (!history.execute(document,
                                     std::make_unique<core::SetJointsCommand>(std::move(joints), "Move joints"))) {
                    throw ToolError("Joints cannot drive each other in a circle");
                }
                return documentJson();
            });

        add("collisions",
            "Finds the components of the assembly that run into each other as they stand now "
            "(after set_joints, reach or go_to_pose: at that pose). Returns 'pairs' of component "
            "ids and names; 'fitted' marks a pair joined by a joint, which is made to fit and "
            "usually not a fault. Faces that only touch and round faces that fit are not counted.",
            objectSchema(), [this](const json&) {
                if (document.type() != DocumentType::Assembly) {
                    throw ToolError("Collisions are checked in an assembly");
                }
                const geom::AssemblyResult built = assemblyBuilder.build(document);
                geom::CollisionChecker checker;
                json pairs = json::array();
                for (const geom::CollisionPair& pair :
                     checker.check(built.mesh, built.parts, document.components(), document.components(), {}, {})) {
                    const core::Component* a = document.findComponent(pair.a);
                    const core::Component* b = document.findComponent(pair.b);
                    bool fitted = false;
                    for (const core::Joint& joint : document.joints()) {
                        fitted = fitted || (joint.base == pair.a && joint.moving == pair.b) ||
                                 (joint.base == pair.b && joint.moving == pair.a);
                    }
                    pairs.push_back({{"a", pair.a},
                                     {"b", pair.b},
                                     {"aName", a != nullptr ? a->name : std::string()},
                                     {"bName", b != nullptr ? b->name : std::string()},
                                     {"fitted", fitted}});
                }
                return json{{"pairs", std::move(pairs)}, {"errors", built.errors}};
            });

        add("reach",
            "Inverse kinematics: moves the joints that carry the component 'component' (its own "
            "joint and those up the chain to the foot) so that its point 'point' (in the "
            "component's own coordinates, default its origin) comes to 'target' in the "
            "assembly's coordinates, as near as limits and reach allow. With 'orientation' the tool "
            "is turned too: [a, b, c] in degrees, A about Z, B about Y, C about X; or 'keep' for the "
            "direction it has now. With 'axis' only the tool's Z points that way, turned about it as "
            "it comes (a drill, a torch). 'straight': true (with 'orientation') goes there in a straight line, the arm "
            "keeping its stand, as a straight pose will. 'tool' [x, y, z, a, b, c] is the tool's frame on the "
            "component instead of 'point'; without either, and with no 'component', the assembly's "
            "tool point is used. 'remember': true keeps component and tool as that tool point. "
            "Returns 'distance' and 'angle', what is left (0 when reached), where the tool is "
            "('pose'), and the document with the new joint values. Undoable.",
            objectSchema({{"component", {{"type", "integer"}}},
                          {"point", {{"type", "array"}, {"items", {{"type", "number"}}}}},
                          {"tool", {{"type", "array"}, {"items", {{"type", "number"}}}}},
                          {"target", {{"type", "array"}, {"items", {{"type", "number"}}}}},
                          {"orientation", {{"description", "[a, b, c] in degrees, or 'keep'"}}},
                          {"axis", {{"type", "array"}, {"items", {{"type", "number"}}}}},
                          {"straight", {{"type", "boolean"}}},
                          {"remember", {{"type", "boolean"}}}},
                         {"target"}),
            [this](const json& args) {
                namespace rb = core::robot;
                core::ToolPoint tool = core::toolPointOf(document.properties(), document.components(), document.joints());
                if (args.contains("component")) {
                    const core::Component* tip = args["component"].is_number_integer()
                                                     ? document.findComponent(args["component"].get<core::ComponentId>())
                                                     : nullptr;
                    if (tip == nullptr) {
                        throw ToolError("No component with the id given as 'component'");
                    }
                    if (tip->id != tool.tip || args.contains("point") || args.contains("tool") || !args.contains("orientation")) {
                        tool = {tip->id, {}};
                    }
                }
                if (core::jointChainLength(document.joints(), tool.tip) == 0) {
                    throw ToolError("No joint moves that component");
                }
                const auto numbers = [&](const char* key, std::size_t least) {
                    std::vector<double> out;
                    if (args.contains(key) && args[key].is_array()) {
                        for (const json& v : args[key]) {
                            if (v.is_number()) out.push_back(v.get<double>());
                        }
                    }
                    if (args.contains(key) && out.size() < least) {
                        throw ToolError(std::string("'") + key + "' is " + std::to_string(least) + " numbers");
                    }
                    return out;
                };
                const auto target = numbers("target", 3);
                if (target.size() < 3) {
                    throw ToolError("'target' is three numbers");
                }
                if (const auto p = numbers("point", 3); p.size() >= 3) {
                    tool.frame = core::Transform::translation(p[0], p[1], p[2]);
                }
                if (auto t = numbers("tool", 3); t.size() >= 3) {
                    t.resize(6, 0.0);
                    tool.frame = rb::fromRpy(t[0], t[1], t[2], t[5], t[4], t[3]);
                }
                std::vector<core::Joint> joints = document.joints();
                double left = 0.0, angle = 0.0;
                bool reached = false;
                if (args.contains("orientation") || args.contains("axis")) {
                    core::Transform to = core::carriedFrame(joints, document.components(), tool.tip, tool.frame);
                    core::ReachOptions options;
                    if (args.contains("axis")) {
                        const auto z = numbers("axis", 3);
                        const double size = std::sqrt(z[0] * z[0] + z[1] * z[1] + z[2] * z[2]);
                        if (size < 1e-12) {
                            throw ToolError("'axis' is a direction");
                        }
                        options.hold = core::ReachHold::Axis;
                        for (std::size_t k = 0; k < 3; ++k) to.m[2 + 4 * k] = z[k] / size;
                    } else if (args["orientation"].is_array()) {
                        const auto o = numbers("orientation", 3);
                        to = rb::fromRpy(0, 0, 0, o[2], o[1], o[0]);
                    } else if (args["orientation"] != "keep") {
                        throw ToolError("'orientation' is [a, b, c] in degrees, or 'keep'");
                    }
                    for (std::size_t k = 0; k < 3; ++k) to.m[3 + 4 * k] = target[k];
                    const auto r = args.value("straight", false) && options.hold == core::ReachHold::Frame
                                       ? core::reachStraight(joints, document.components(), tool.tip, tool.frame, to)
                                       : core::reachFrame(joints, document.components(), tool.tip, tool.frame, to, options);
                    left = r.distance, angle = r.angle, reached = r.reached;
                } else {
                    left = core::reachPoint(joints, document.components(), tool.tip, {tool.frame.m[3], tool.frame.m[7], tool.frame.m[11]},
                                            {target[0], target[1], target[2]}, 0.001, 300);
                    reached = left <= 0.01;
                }
                history.execute(document, std::make_unique<core::SetJointsCommand>(std::move(joints), "Reach"));
                if (args.value("remember", false)) {
                    auto properties = document.properties();
                    properties[core::kToolPointProperty] = core::toolPointText(tool);
                    history.execute(document, std::make_unique<core::SetRouteCommand>(document.components(), document.mates(), properties, "Tool point"));
                }
                const core::Transform at = core::carriedFrame(document.joints(), document.components(), tool.tip, tool.frame);
                const auto turn = rb::toRpy(at);
                return json{{"distance", left}, {"angle", angle}, {"reached", reached},
                            {"pose", {at.m[3], at.m[7], at.m[11], turn[2], turn[1], turn[0]}}, {"document", documentJson()}};
            });

        // What save_pose and set_pose take of a pose.
        const auto fillPose = [this](core::Pose& pose, const json& args) {
            if (args.contains("name") && args["name"].is_string()) {
                pose.name = args["name"].get<std::string>();
            }
            if (args.contains("seconds") && args["seconds"].is_number()) {
                pose.seconds = args["seconds"].get<double>();
            }
            if (args.contains("hold") && args["hold"].is_number()) {
                pose.hold = args["hold"].get<double>();
            }
            if (args.contains("arrive") && (!args["arrive"].is_string() || !core::arriveFromString(args["arrive"].get<std::string>(), pose.arrive))) {
                throw ToolError("'arrive' is stop, through or even");
            }
            if (args.contains("straight") && args["straight"].is_boolean()) {
                pose.straight = args["straight"].get<bool>();
                if (pose.straight) {
                    const core::ToolPoint tool = core::toolPointOf(document.properties(), document.components(), document.joints());
                    pose.tip = tool.tip;
                    pose.tool = tool.frame;
                }
            }
        };

        add("save_pose",
            "Keeps where the joints stand now as a pose at the end of the motion, or at 'time' seconds into it "
            "(the way there is parted, the motion takes as long as before). 'seconds' is "
            "the time to reach it from the pose before (default 1), 'hold' how long it stands there, 'arrive' how it comes: "
            "stop (gently), through (without stopping) or even (at one speed). 'straight': the assembly's tool point goes there in a "
            "straight line, turning evenly, not each joint by itself (reach with 'remember' sets the tool point). Poses in a row are a "
            "motion the program plays; go_to_pose puts the joints into one. Undoable.",
            objectSchema({{"name", {{"type", "string"}}}, {"seconds", {{"type", "number"}}}, {"hold", {{"type", "number"}}},
                          {"arrive", {{"type", "string"}, {"enum", {"stop", "through", "even"}}}}, {"straight", {{"type", "boolean"}}},
                          {"time", {{"type", "number"}}}}),
            [this, fillPose](const json& args) {
                if (document.joints().empty()) {
                    throw ToolError("There are no joints to keep a pose of");
                }
                std::vector<core::Pose> poses = document.poses();
                std::size_t at = poses.size();
                if (args.contains("time") && args["time"].is_number()) {
                    at = core::insertPose(poses, document.joints(), args["time"].get<double>(), &document.components());
                    poses[at].values.clear();
                } else {
                    poses.emplace_back();
                }
                for (const core::Joint& joint : document.joints()) {
                    poses[at].values.emplace_back(joint.id, joint.value);
                }
                fillPose(poses[at], args);
                history.execute(document, std::make_unique<core::SetPosesCommand>(std::move(poses), "Save pose"));
                return json{{"pose", poseJson(document.poses()[at])}, {"document", documentJson()}};
            });

        add("set_pose",
            "Changes a saved pose ('id'): 'name', 'seconds', 'hold', 'arrive' and 'straight' as in save_pose; 'values' a list of "
            "{joint, value} it is to have for these joints (null for a value takes the joint out: it runs on between the poses that "
            "name it); 'take': true gives it the joints as they stand now; 'place' its place in the row (0 the first); 'at' moves it "
            "to that moment of the motion, what follows staying in time. Undoable.",
            objectSchema({{"id", {{"type", "integer"}}}, {"name", {{"type", "string"}}}, {"seconds", {{"type", "number"}}}, {"hold", {{"type", "number"}}},
                          {"arrive", {{"type", "string"}, {"enum", {"stop", "through", "even"}}}}, {"straight", {{"type", "boolean"}}},
                          {"values", {{"type", "array"}, {"items", {{"type", "object"}}}}}, {"take", {{"type", "boolean"}}},
                          {"place", {{"type", "integer"}}}, {"at", {{"type", "number"}}}},
                         {"id"}),
            [this, fillPose](const json& args) {
                std::vector<core::Pose> poses = document.poses();
                const auto found = std::find_if(poses.begin(), poses.end(), [&](const core::Pose& pose) {
                    return args.contains("id") && args["id"].is_number_integer() && pose.id == args["id"].get<core::PoseId>();
                });
                if (found == poses.end()) {
                    throw ToolError("No pose with that id");
                }
                fillPose(*found, args);
                if (args.value("take", false)) {
                    found->values.clear();
                    for (const core::Joint& joint : document.joints()) found->values.emplace_back(joint.id, joint.value);
                }
                if (args.contains("values") && args["values"].is_array()) {
                    for (const json& entry : args["values"]) {
                        if (!entry.is_object() || !entry.contains("joint") || !entry["joint"].is_number_integer() ||
                            document.findJoint(entry["joint"].get<core::JointId>()) == nullptr) {
                            throw ToolError("Each entry of 'values' needs the id of a joint as 'joint'");
                        }
                        const core::JointId id = entry["joint"].get<core::JointId>();
                        std::erase_if(found->values, [id](const auto& v) { return v.first == id; });
                        if (entry.contains("value") && entry["value"].is_number()) {
                            found->values.emplace_back(id, entry["value"].get<double>());
                        }
                    }
                }
                const core::PoseId id = found->id;
                if (args.contains("place") && args["place"].is_number_integer()) {
                    core::Pose moved = *found;
                    poses.erase(found);
                    const auto place = std::clamp<std::ptrdiff_t>(args["place"].get<std::ptrdiff_t>(), 0, static_cast<std::ptrdiff_t>(poses.size()));
                    poses.insert(poses.begin() + place, std::move(moved));
                }
                if (args.contains("at") && args["at"].is_number()) {
                    core::movePose(poses, id, args["at"].get<double>(), true);
                }
                history.execute(document, std::make_unique<core::SetPosesCommand>(std::move(poses), "Change pose"));
                return json{{"pose", poseJson(*document.findPose(id))}, {"document", documentJson()}};
            });

        add("check_motion",
            "Looks over the motion through the poses: how long it takes and when each pose is reached, how fast each joint gets and when, "
            "against its speed ('over': true when it is too fast), and the poses the straight way to which the arm cannot follow, with how "
            "far off it gets ('strays'). 'fit': true first gives every way the shortest time the joints' speeds allow (undoable). "
            "'collisions': true also lists the moments components run into each other.",
            objectSchema({{"fit", {{"type", "boolean"}}}, {"collisions", {{"type", "boolean"}}}}),
            [this](const json& args) {
                if (document.poses().size() < 2) {
                    throw ToolError("A motion needs at least two poses");
                }
                if (args.value("fit", false)) {
                    if (std::none_of(document.joints().begin(), document.joints().end(), [](const core::Joint& j) { return j.speed > 0.0; })) {
                        throw ToolError("No joint has a speed: set_joints with 'speed' gives one");
                    }
                    history.execute(document, std::make_unique<core::SetPosesCommand>(
                                                  core::fitPoseTimes(document.joints(), document.poses(), document.components()), "Fit pose times"));
                }
                const core::MotionReport report = core::checkMotion(document.joints(), document.poses(), document.components());
                const auto times = core::poseTimes(document.poses());
                json poses = json::array(), joints = json::array(), strays = json::array();
                for (std::size_t i = 0; i < times.size(); ++i) {
                    const core::Pose& pose = document.poses()[i];
                    poses.push_back({{"id", pose.id}, {"name", pose.name}, {"time", times[i]}, {"seconds", pose.seconds}, {"hold", pose.hold}});
                }
                for (const auto& peak : report.peaks) {
                    const core::Joint* joint = document.findJoint(peak.joint);
                    joints.push_back({{"joint", peak.joint}, {"name", joint->name}, {"peak", peak.speed}, {"time", peak.time}, {"speed", joint->speed}, {"over", peak.over}});
                }
                for (const auto& stray : report.strays) {
                    strays.push_back({{"pose", stray.pose}, {"time", stray.time}, {"distance", stray.distance}, {"angle", stray.angle}});
                }
                json out{{"seconds", report.seconds}, {"poses", std::move(poses)}, {"joints", std::move(joints)}, {"strays", std::move(strays)}};
                if (args.value("collisions", false)) {
                    const geom::AssemblyResult built = assemblyBuilder.build(document);
                    geom::CollisionChecker checker;
                    std::vector<core::ComponentId> moving;
                    for (const core::Joint& joint : document.joints()) moving.push_back(joint.moving);
                    json hits = json::array();
                    const int steps = std::clamp(static_cast<int>(std::ceil(report.seconds / 0.05)), 20, 600);
                    for (int k = 0; k <= steps; ++k) {
                        const double time = report.seconds * k / steps;
                        std::vector<core::Component> now = document.components();
                        core::applyJoints(now, core::jointsAt(document.joints(), document.poses(), time, &document.components()));
                        for (const auto& pair : checker.check(built.mesh, built.parts, document.components(), now, moving, {})) {
                            const bool fitted = std::any_of(document.joints().begin(), document.joints().end(), [&](const core::Joint& j) {
                                return (j.base == pair.a && j.moving == pair.b) || (j.base == pair.b && j.moving == pair.a);
                            });
                            const bool known = std::any_of(hits.begin(), hits.end(), [&](const json& h) { return h["a"] == pair.a && h["b"] == pair.b; });
                            if (!fitted && !known) hits.push_back({{"a", pair.a}, {"b", pair.b}, {"time", time}});
                        }
                    }
                    out["collisions"] = std::move(hits);
                }
                return out;
            });

        add("go_to_pose",
            "Puts the joints into a saved pose ('id'), or to where they are 'time' seconds into "
            "the motion through all poses. Returns where every component now is. Undoable.",
            objectSchema({{"id", {{"type", "integer"}}}, {"time", {{"type", "number"}}}}),
            [this](const json& args) {
                std::vector<core::Joint> joints;
                if (args.contains("id") && args["id"].is_number_integer()) {
                    const core::Pose* pose = document.findPose(args["id"].get<core::PoseId>());
                    if (pose == nullptr) {
                        throw ToolError("No pose with that id");
                    }
                    joints = core::jointsInPose(document.joints(), *pose);
                } else if (args.contains("time") && args["time"].is_number() && !document.poses().empty()) {
                    joints = core::jointsAt(document.joints(), document.poses(), args["time"].get<double>(), &document.components());
                } else {
                    throw ToolError("Give the 'id' of a pose, or a 'time' when there are poses");
                }
                history.execute(document, std::make_unique<core::SetJointsCommand>(std::move(joints), "Go to pose"));
                return documentJson();
            });

        add("remove_pose", "Removes a saved pose. Undoable.",
            objectSchema({{"id", {{"type", "integer"}}}}, {"id"}),
            [this](const json& args) {
                const core::PoseId id = args.contains("id") && args["id"].is_number_integer()
                                            ? args["id"].get<core::PoseId>()
                                            : 0;
                std::vector<core::Pose> poses = document.poses();
                if (std::erase_if(poses, [id](const core::Pose& pose) { return pose.id == id; }) == 0) {
                    throw ToolError("No pose with that id");
                }
                history.execute(document, std::make_unique<core::SetPosesCommand>(std::move(poses), "Remove pose"));
                return documentJson();
            });

        add("remove_joint", "Removes a joint; the components stay where they are. Undoable.",
            objectSchema({{"id", {{"type", "integer"}}}}, {"id"}),
            [this](const json& args) {
                const core::JointId id = args.contains("id") && args["id"].is_number_integer()
                                             ? args["id"].get<core::JointId>()
                                             : 0;
                std::vector<core::Joint> joints = document.joints();
                if (std::erase_if(joints, [id](const core::Joint& joint) { return joint.id == id; }) == 0) {
                    throw ToolError("No joint with that id");
                }
                history.execute(document, std::make_unique<core::SetJointsCommand>(std::move(joints), "Remove joint"));
                return documentJson();
            });

        add("remove_component", "Removes a component from the assembly. Undoable.",
            objectSchema({{"id", {{"type", "integer"}}}}, {"id"}),
            [this](const json& args) {
                const core::ComponentId id = requireComponent(args).id;
                history.execute(document, std::make_unique<core::RemoveComponentCommand>(id));
                return documentJson();
            });

        add("get_model",
            "Rebuilds the solid from the feature tree and returns whether there is a body, its "
            "volume in mm3, the number of faces and edges, and any build errors.",
            objectSchema(), [this](const json&) { return modelJson(); });

        add("undo", "Undoes the last change of the document.", objectSchema(),
            [this](const json&) {
                if (!history.undo(document)) {
                    throw ToolError("Nothing to undo");
                }
                if (!document.faceColors().empty()) {
                    (void)modelJson();  // colours of single faces go with their faces
                }
                return document.type() == DocumentType::Drawing ? drawingJson() : documentJson();
            });

        add("redo", "Redoes the change that was undone last.", objectSchema(),
            [this](const json&) {
                if (!history.redo(document)) {
                    throw ToolError("Nothing to redo");
                }
                if (!document.faceColors().empty()) {
                    (void)modelJson();  // colours of single faces go with their faces
                }
                return document.type() == DocumentType::Drawing ? drawingJson() : documentJson();
            });

        add("kernel_info",
            "Reports which geometry kernel this build uses and whether it is exact (B-rep). "
            "STEP export needs an exact kernel.",
            objectSchema(), [this](const json&) {
                return json{{"name", kernel->name()}, {"exact", kernel->isExact()}};
            });

        add("make_box",
            "Kernel test: creates a box with one corner at the origin and keeps it as the "
            "current shape. It is not added to the feature tree.",
            objectSchema({{"dx", {{"type", "number"}}},
                          {"dy", {{"type", "number"}}},
                          {"dz", {{"type", "number"}}}},
                         {"dx", "dy", "dz"}),
            [this](const json& args) {
                const double dx = requirePositive(args, "dx");
                const double dy = requirePositive(args, "dy");
                const double dz = requirePositive(args, "dz");
                geom::Shape box = kernel->makeBox(dx, dy, dz);
                if (box.isNull()) {
                    throw ToolError("The kernel could not create the box");
                }
                shape = box;
                const geom::Mesh mesh = kernel->tessellate(shape);
                return json{{"size", {dx, dy, dz}},
                            {"triangles", mesh.triangleCount()},
                            {"exact", kernel->isExact()}};
            });

        add("export_step",
            "Writes the current body (rebuilt by get_model, extrude, cut, fillet, chamfer; or "
            "made by make_box) to a STEP file. In an assembly, writes every visible component in its place "
            "with its name and colour, every part once, sub-assemblies as such. Needs an exact kernel.",
            objectSchema({{"path", {{"type", "string"}, {"description", "Output file path"}}}},
                         {"path"}),
            [this](const json& args) {
                if (!args.contains("path") || !args["path"].is_string() ||
                    args["path"].get<std::string>().empty()) {
                    throw ParamError("'path' must be a non-empty string");
                }
                if (!kernel->isExact()) {
                    throw ToolError("This build has no exact kernel (built without Open CASCADE)");
                }
                const std::string path = args["path"].get<std::string>();
                if (document.type() == DocumentType::Assembly) {
                    std::vector<std::string> errors;
                    if (!assemblyBuilder.exportStep(document, path, errors)) {
                        throw ToolError("Writing the STEP file failed, or the assembly has no visible solids: " + path + (errors.empty() ? "" : " (" + errors.front() + ")"));
                    }
                    return json{{"path", path}, {"warnings", errors}};
                }
                if (shape.isNull()) {
                    throw ToolError("There is no shape to export. Call make_box first.");
                }
                if (!kernel->exportStep(shape, path, core::displayColor(document.appearance()), document.faceColors())) {
                    throw ToolError("Writing the STEP file failed: " + path);
                }
                return json{{"path", path}};
            });

        addRender();
        addToolbox();
        addSteelStudies();
        registerPipingTools();
        addDrawings();

        add("export_nc",
            "Writes an NC file (DSTV, *.nc1) of every bar and plate of the open part or assembly into 'folder', with a list of them "
            "(pieces.csv): for saw and drill lines and plate cutters. Each extrusion of a part is a piece, a profile of the toolbox by its name, "
            "anything else a plate; what is cut out of it later is in its holes (BO) and contours (AK, IK), also slanted and notched ends. "
            "Bolts, concrete, gratings and welds are left out. 'grade' of the steel (S235). Round tubes with shaped ends or holes get their cut rolled out flat as a DXF (T1.dxf, 1:1, to wrap round the tube). Answers the pieces, 'templates' and 'left_out': what has no file and why.",
            objectSchema({{"folder", {{"type", "string"}}}, {"grade", {{"type", "string"}}}}, {"folder"}),
            [this](const json& args) {
                if (!args.contains("folder") || !args["folder"].is_string() || args["folder"].get<std::string>().empty()) throw ParamError("'folder' must be a non-empty string");
                if (document.type() == DocumentType::Drawing) throw ToolError("A drawing has no pieces: open its part or assembly");
                const std::string folder = args["folder"].get<std::string>();
                const geom::NcJob job = geom::ncJob(*kernel, document, args.value("grade", std::string("S235")), [](const std::string& path, Document& out) {
                    std::string why;
                    return io::load(path, out, why);
                });
                if (job.pieces.empty() && job.tubes.empty()) throw ToolError("Nothing here is a bar or a plate" + (job.left.empty() ? std::string() : ": " + job.left.front()));
                std::string error;
                if (geom::writeNc(job, folder, error).empty()) throw ToolError("Writing the NC files failed: " + error);
                return ncJson(job, folder);
            });

        add("export_ifc",
            "Writes the open part or assembly as a building model (IFC4, *.ifc) for building and structural programs: bars of a steel structure as beams, columns and members "
            "with their profile, steel, axis, length and weight, plates, fasteners, foundations, slabs, sheets, gates and windows as what they are; anything else as a proxy with its shape. "
            "'fasteners': false leaves the bolts, nuts and washers out. 'grade' of the steel where a part says none (S235). Answers how many elements it has, of how many kinds, how many of them are members, and what could not be read.",
            objectSchema({{"path", {{"type", "string"}, {"description", "Output file path"}}}, {"fasteners", {{"type", "boolean"}}}, {"grade", {{"type", "string"}}}}, {"path"}),
            [this](const json& args) {
                if (!args.contains("path") || !args["path"].is_string() || args["path"].get<std::string>().empty()) throw ParamError("'path' must be a non-empty string");
                if (document.type() == DocumentType::Drawing) throw ToolError("A drawing is no model: open its part or assembly");
                geom::IfcOptions options;
                options.fasteners = args.value("fasteners", true), options.grade = args.value("grade", std::string("S235"));
                geom::IfcSummary told;
                std::string error;
                const std::string path = args["path"].get<std::string>();
                if (!geom::exportIfc(assemblyBuilder, document, [](const std::string& from, Document& out, std::string& why) { return io::load(from, out, why); }, path, options, told, error)) throw ToolError("Writing the IFC file failed: " + error);
                return json{{"path", path}, {"elements", told.elements}, {"kinds", told.kinds}, {"members", told.members}, {"missing", told.missing}};
            });

        add("export_stl",
            "Writes the current body as a binary STL file in millimetres, for 3D printing. The "
            "body is split into triangles more finely than for display. In an assembly, writes "
            "every visible component in its place, in one file.",
            objectSchema({{"path", {{"type", "string"}, {"description", "Output file path"}}}},
                         {"path"}),
            [this](const json& args) {
                if (!args.contains("path") || !args["path"].is_string() ||
                    args["path"].get<std::string>().empty()) {
                    throw ParamError("'path' must be a non-empty string");
                }
                const std::string path = args["path"].get<std::string>();
                geom::Mesh mesh;
                if (document.type() == DocumentType::Assembly) {
                    mesh = assemblyBuilder.build(document, geom::printQuality()).mesh;
                } else if (!shape.isNull()) {
                    mesh = kernel->tessellate(shape, geom::printQuality());
                }
                if (mesh.empty()) {
                    throw ToolError("There is no body to export. Build one first.");
                }
                if (!geom::writeStl(mesh, path)) {
                    throw ToolError("Writing the STL file failed: " + path);
                }
                return json{{"path", path}, {"triangles", mesh.triangleCount()}};
            });
    }

    void addToolbox() {
        add("toolbox_list",
            "Lists the standard parts of the toolbox: screws, nuts, washers, pins, keys, "
            "retaining rings, ball bearings, bearing units (UCP, UCF, UCFL, UCT) and rolled "
            "profiles, each with the sizes it comes in. A 'sketchOnly' kind is a profile: its "
            "part holds only the cross-section as a sketch, to extrude to any length.",
            objectSchema(),
            [](const json&) {
                json kinds = json::array();
                for (const core::ToolboxEntry& entry : core::toolboxKinds()) {
                    kinds.push_back({{"kind", entry.id},
                                     {"name", entry.name},
                                     {"sizes", core::toolboxSizes(entry.kind)},
                                     {"hasLength", entry.hasLength},
                                     {"sketchOnly", entry.sketchOnly}});
                }
                return json{{"kinds", kinds}};
            });

        add("section_properties",
            "The cross-section values of a profile, as the steel tables give them: for a toolbox profile "
            "('kind' and 'size' as toolbox_list gives them: IPE, HEA, HEB, HEM, UPE, UPN, L, square, "
            "rectangular and round hollow sections EN 10219) or a structural member's ('member': {profile "
            "0 rectangular tube, 1 round tube, 2 angle, 3 flat bar, 4 round bar, width, height, wall}). In mm: "
            "area A mm², mass kg/m (steel), surface m²/m, Iy Iz mm⁴, Wel Wpl mm³, i mm; for a toolbox profile "
            "also the torsion constant It mm⁴, Wt mm³ (closed), the warping constant Iw mm⁶ and the shear "
            "area Avz mm². y-y is the strong axis, across the height.",
            objectSchema({{"kind", {{"type", "string"}}}, {"size", {{"type", "string"}}}, {"member", {{"type", "object"}}}}),
            [](const json& args) {
                std::optional<core::SectionValues> v;
                if (args.contains("member") && args["member"].is_object()) {
                    const json& m = args["member"];
                    core::MemberProfile profile;
                    profile.kind = static_cast<core::MemberKind>(std::clamp(m.value("profile", 0), 0, 4));
                    profile.width = m.value("width", 40.0);
                    profile.height = m.value("height", profile.width);
                    profile.wall = m.value("wall", 3.0);
                    std::string error;
                    const auto section = core::memberSection(profile, &error);
                    if (!section) throw ToolError("No profile: " + error);
                    v = core::sectionValues(*section);
                } else {
                    if (!args.contains("kind") || !args["kind"].is_string() || !args.contains("size") || !args["size"].is_string()) {
                        throw ParamError("give 'kind' and 'size', or 'member'");
                    }
                    const core::ToolboxEntry* entry = core::findToolboxKind(args["kind"].get<std::string>());
                    if (entry == nullptr) throw ParamError("Unknown 'kind'; toolbox_list names them");
                    v = core::toolboxSection(entry->kind, args["size"].get<std::string>());
                    if (!v) throw ToolError("Not a profile of the tables, or not a size of it");
                }
                return json{{"area", v->area}, {"mass", v->mass}, {"surface", v->surface}, {"Iy", v->Iy}, {"Iz", v->Iz},
                            {"Wel_y", v->Wely}, {"Wel_z", v->Welz}, {"Wpl_y", v->Wply}, {"Wpl_z", v->Wplz},
                            {"iy", v->iy}, {"iz", v->iz}, {"It", v->It}, {"Wt", v->Wt}, {"Iw", v->Iw}, {"Avz", v->Avz},
                            {"centroid", {v->cy, v->cz}}, {"Iyz", v->Iyz}, {"Iv", v->Iv}, {"iv", v->iv}};
            });

        add("bolt_check",
            "Checks a bolted lap or splice by EN 1993-1-8 (γM2 1.25): 'size' M12...M36, 'class' 4.6...10.9, the "
            "plate 'grade' (S235...S460) and the thinner plate 't' mm bearing one way; 'rows' along the force, "
            "'columns' across; 'e1', 'p1' along and 'e2', 'p2' across mm; 'shear_planes', 'threads_in_shear' "
            "(default true); 'width' of the plate for its net section (0: not checked); 'shear' and 'tension' kN "
            "on the whole group. Answers Fv,Rd, Fb,Rd (first row and the others), Ft,Rd, Bp,Rd per bolt, what the "
            "group carries (3.7), the plate's resistances, the uses, 'carries' and notes (Table 3.3 spacings, "
            "long joints). 'report' writes the calculation as a PDF there, for a 'project' by an 'author'.",
            objectSchema({{"size", {{"type", "string"}}}, {"class", {{"type", "string"}}}, {"grade", {{"type", "string"}}},
                          {"t", {{"type", "number"}}}, {"rows", {{"type", "integer"}}}, {"columns", {{"type", "integer"}}},
                          {"e1", {{"type", "number"}}}, {"e2", {{"type", "number"}}}, {"p1", {{"type", "number"}}},
                          {"p2", {{"type", "number"}}}, {"shear_planes", {{"type", "integer"}}},
                          {"threads_in_shear", {{"type", "boolean"}}}, {"width", {{"type", "number"}}},
                          {"shear", {{"type", "number"}}}, {"tension", {{"type", "number"}}}, {"report", {{"type", "string"}}},
                          {"project", {{"type", "string"}}}, {"author", {{"type", "string"}}}}),
            [this](const json& args) {
                core::BoltedJoint j;
                j.size = args.value("size", j.size);
                j.boltClass = args.value("class", j.boltClass);
                j.grade = args.value("grade", j.grade);
                j.t = args.value("t", j.t);
                j.rows = args.value("rows", j.rows);
                j.columns = args.value("columns", j.columns);
                j.e1 = args.value("e1", j.e1);
                j.e2 = args.value("e2", j.e2);
                j.p1 = args.value("p1", j.p1);
                j.p2 = args.value("p2", j.p2);
                j.shearPlanes = args.value("shear_planes", j.shearPlanes);
                j.threadsInShear = args.value("threads_in_shear", true);
                j.width = args.value("width", 0.0);
                j.shear = args.value("shear", 0.0);
                j.tension = args.value("tension", 0.0);
                const auto c = core::checkBolts(j);
                if (!c) throw ParamError("Unknown 'size', 'class' or 'grade', or a count or thickness under one");
                json out = {{"d0", c->d0}, {"Fv_Rd", c->FvRd}, {"Fb_Rd_end", c->FbRdEnd}, {"Fb_Rd_inner", c->FbRdInner},
                            {"Ft_Rd", c->FtRd}, {"Bp_Rd", c->BpRd}, {"group_shear", c->groupShear},
                            {"Npl_Rd", c->NplRd}, {"Nu_Rd", c->NnetRd},
                            {"use", {{"shear", c->useShear}, {"tension", c->useTension}, {"together", c->useTogether},
                                     {"plate", c->usePlate}}},
                            {"worst", c->worst}, {"carries", c->worst <= 1.0}, {"notes", c->notes}};
                withJointModel(out, args, core::jointReport(j));
                return out;
            });

        add("weld_check",
            "Checks fillet welds by EN 1993-1-8: the weaker steel 'grade' joined (S235...S460), the throat 'a' "
            "and the 'length' of each of the 'welds' mm, 'ends_returned' (full size round the ends: the whole "
            "length counts, else 2a less), the 'force' kN on all of them, 'across' the welds (the directional "
            "method 4.5.3.2) or along them (4.5.3.3). Answers fvw,d, the effective length, what the welds carry, "
            "σ⊥ = τ⊥ across, the use, 'carries' and notes. 'report' writes "
            "the calculation as a PDF there, for a 'project' by an 'author'.",
            objectSchema({{"grade", {{"type", "string"}}}, {"a", {{"type", "number"}}}, {"length", {{"type", "number"}}},
                          {"welds", {{"type", "integer"}}}, {"ends_returned", {{"type", "boolean"}}},
                          {"force", {{"type", "number"}}}, {"across", {{"type", "boolean"}}}, {"report", {{"type", "string"}}},
                          {"project", {{"type", "string"}}}, {"author", {{"type", "string"}}}}),
            [this](const json& args) {
                core::FilletWeld w;
                w.grade = args.value("grade", w.grade);
                w.a = args.value("a", w.a);
                w.length = args.value("length", w.length);
                w.welds = args.value("welds", w.welds);
                w.endsReturned = args.value("ends_returned", false);
                w.force = args.value("force", 0.0);
                w.across = args.value("across", false);
                const auto c = core::checkWeld(w);
                if (!c) throw ParamError("Unknown 'grade', or a throat, length or count under one");
                json out = {{"fvw_d", c->fvwd}, {"effective_length", c->effectiveLength}, {"Fw_Rd", c->FwRd},
                            {"sigma", c->sigma}, {"use", c->use}, {"carries", c->use <= 1.0}, {"notes", c->notes}};
                withJointModel(out, args, core::jointReport(w));
                return out;
            });

        add("end_plate_check",
            "Checks a bolted end plate of an I or H beam by EN 1993-1-8, the component method (6.2.7.2), the "
            "support taken as rigid: the beam 'kind' (i_beam, wide_beam_a...) and 'size', its 'beam_grade'; the "
            "plate 'tp' and 'bp' mm, 'plate_grade'; the bolts 'size' and 'class', two a row at the gauge 'w'; the "
            "flange and web weld throats 'af', 'aw'; 'extended' with a row 'x' mm above the tension flange's outer "
            "face and 'ex' to the plate's edge; 'inner_rows' below the flange, the first 'd1' from its inner face, "
            "then 'p' apart; 'shear_rows' by the compression flange; 'alpha' of Figure 6.11 (0: worked out); the "
            "'moment' kN·m and 'shear' kN; a 'column' (its 'column_kind', 'column_size', 'column_grade', unstiffened; "
            "'beta' 1 a beam on one side, 0 balanced; 'sigma_com' N/mm² in its web) adds its flange in bending, its "
            "web in tension and compression and its panel in shear (6.2.6.1-4), else the support is rigid; 'stiffeners' "
            "level with the beam's flanges ('ts' thick, 0: as the flange; 'as' their welds' throat) and a 'web_plate'; 'beam_length' mm and "
            "'braced' for the classification. A portal frame's corner: 'haunch_depth' under the beam at the plate and "
            "'haunch_length' along, its plates 'haunch_tf' and 'haunch_tw' (0: as the beam's), 'tip_stiffeners' in the beam where "
            "it ends; the beam rising by 'slope' degrees; 'axial' kN in it (+ compression); the column ending 'column_top' mm over "
            "the beam's top (0: it runs on) under a plate 'cap' thick; the moment pulls the top. Or 'ridge': two equal beams plate to plate, each falling away "
            "by 'slope', no column; there the moment pulls the bottom and 'extended', 'inner_rows' are counted from it, 'shear_rows' "
            "at the top. 'moment_up', 'shear_up', 'axial_up': the forces when wind lifts the roof and the moment pulls the other "
            "side; 'turned' answers for them. Answers each row's lever arm, resistance alone, share and stiffness, with what "
            "limits it (T-stub modes, groups, the web in tension, the compression flange, 6.2.7.2(9)), Mj,Rd, "
            "Vj,Rd, the stiffness Sj,ini and Sj at the moment (kN·m/rad, 6.3) with k1, k2, zeq, keq, the classes by "
            "stiffness and strength (5.2), the welds of the flange, the web and the stiffeners at the moment and at Mj,Rd "
            "(4.5.3.2, 6.2.3(4)), the uses, 'carries' and notes. With 'model_folder' the joint is also "
            "written there as solid parts and an assembly in a new folder ('stub' mm of each member shown); "
            "'model' is its path for open_document. "
            "'drawing' (true) adds its drawing beside it (views, dimensions, weld symbols, parts list, the plates) "
            "and the calculation as a PDF; 'report' is a PDF path for the calculation alone or elsewhere, for "
            "a 'project' by an 'author'.",
            objectSchema({{"model_folder", {{"type", "string"}}}, {"drawing", {{"type", "boolean"}}}, {"nc", {{"type", "boolean"}}}, {"report", {{"type", "string"}}},
                          {"project", {{"type", "string"}}}, {"author", {{"type", "string"}}}, {"stub", {{"type", "number"}}},
                          {"kind", {{"type", "string"}}}, {"size", {{"type", "string"}}}, {"beam_grade", {{"type", "string"}}},
                          {"stiffeners", {{"type", "boolean"}}}, {"ts", {{"type", "number"}}}, {"as", {{"type", "number"}}}, {"web_plate", {{"type", "boolean"}}}, {"diagonal", {{"type", "number"}}},
                          {"beam_length", {{"type", "number"}}}, {"braced", {{"type", "boolean"}}},
                          {"tp", {{"type", "number"}}}, {"bp", {{"type", "number"}}}, {"plate_grade", {{"type", "string"}}},
                          {"bolt", {{"type", "string"}}}, {"class", {{"type", "string"}}}, {"w", {{"type", "number"}}},
                          {"af", {{"type", "number"}}}, {"aw", {{"type", "number"}}}, {"extended", {{"type", "boolean"}}},
                          {"x", {{"type", "number"}}}, {"ex", {{"type", "number"}}}, {"inner_rows", {{"type", "integer"}}},
                          {"d1", {{"type", "number"}}}, {"p", {{"type", "number"}}}, {"shear_rows", {{"type", "integer"}}},
                          {"alpha", {{"type", "number"}}}, {"moment", {{"type", "number"}}}, {"shear", {{"type", "number"}}},
                          {"column", {{"type", "boolean"}}}, {"column_kind", {{"type", "string"}}},
                          {"column_size", {{"type", "string"}}}, {"column_grade", {{"type", "string"}}},
                          {"haunch_depth", {{"type", "number"}}}, {"haunch_length", {{"type", "number"}}}, {"haunch_tf", {{"type", "number"}}},
                          {"haunch_tw", {{"type", "number"}}}, {"tip_stiffeners", {{"type", "boolean"}}}, {"slope", {{"type", "number"}}},
                          {"axial", {{"type", "number"}}}, {"column_top", {{"type", "number"}}}, {"cap", {{"type", "number"}}},
                          {"ridge", {{"type", "boolean"}}}, {"moment_up", {{"type", "number"}}}, {"shear_up", {{"type", "number"}}},
                          {"axial_up", {{"type", "number"}}},
                          {"beta", {{"type", "number"}}}, {"sigma_com", {{"type", "number"}}}}),
            [this](const json& args) {
                core::EndPlateJoint j;
                if (args.contains("kind")) {
                    const core::ToolboxEntry* entry = core::findToolboxKind(args.value("kind", std::string()));
                    if (entry == nullptr) throw ParamError("Unknown 'kind'; toolbox_list names them");
                    j.beamKind = entry->kind;
                }
                j.beamSize = args.value("size", j.beamSize);
                j.beamGrade = args.value("beam_grade", j.beamGrade);
                j.tp = args.value("tp", j.tp);
                j.bp = args.value("bp", j.bp);
                j.plateGrade = args.value("plate_grade", j.plateGrade);
                j.size = args.value("bolt", j.size);
                j.boltClass = args.value("class", j.boltClass);
                j.w = args.value("w", j.w);
                j.af = args.value("af", j.af);
                j.aw = args.value("aw", j.aw);
                j.extended = args.value("extended", j.extended);
                j.x = args.value("x", j.x);
                j.ex = args.value("ex", j.ex);
                j.innerRows = args.value("inner_rows", j.innerRows);
                j.d1 = args.value("d1", j.d1);
                j.p = args.value("p", j.p);
                j.shearRows = args.value("shear_rows", j.shearRows);
                j.alpha = args.value("alpha", 0.0);
                j.moment = args.value("moment", 0.0);
                j.shear = args.value("shear", 0.0);
                j.column = args.value("column", false);
                if (args.contains("column_kind")) {
                    const core::ToolboxEntry* entry = core::findToolboxKind(args.value("column_kind", std::string()));
                    if (entry == nullptr) throw ParamError("Unknown 'column_kind'; toolbox_list names them");
                    j.columnKind = entry->kind;
                }
                j.columnSize = args.value("column_size", j.columnSize);
                j.columnGrade = args.value("column_grade", j.columnGrade);
                j.beta = args.value("beta", j.beta);
                j.sigmaCom = args.value("sigma_com", 0.0);
                j.stiffeners = args.value("stiffeners", false);
                j.ts = args.value("ts", 0.0);
                j.as = args.value("as", j.as);
                j.webPlate = args.value("web_plate", false);
                j.diagonal = args.value("diagonal", 0.0);
                j.beamLength = args.value("beam_length", 0.0);
                j.braced = args.value("braced", false);
                j.haunchDepth = args.value("haunch_depth", 0.0);
                j.haunchLength = args.value("haunch_length", 0.0);
                j.haunchTf = args.value("haunch_tf", 0.0);
                j.haunchTw = args.value("haunch_tw", 0.0);
                j.slope = args.value("slope", 0.0);
                j.axial = args.value("axial", 0.0);
                j.columnTop = args.value("column_top", 0.0);
                j.cap = args.value("cap", 0.0);
                j.tipStiffeners = args.value("tip_stiffeners", false);
                j.ridge = args.value("ridge", false);
                j.momentUp = args.value("moment_up", 0.0);
                j.shearUp = args.value("shear_up", 0.0);
                j.axialUp = args.value("axial_up", 0.0);
                const auto c = core::checkEndPlate(j);
                if (!c) throw ParamError("Not an I or H beam of the toolbox, an unknown bolt, class or grade, or a geometry with no room (m, e under zero)");
                json rows = json::array();
                for (const auto& row : c->rows)
                    rows.push_back({{"lever_arm", row.h}, {"alone", row.alone}, {"Ft", row.Ft}, {"governs", row.governs},
                                    {"k", row.k}});
                json out = json{{"rows", rows}, {"alpha", c->alpha}, {"Fc_Rd", c->FcRd}, {"Fc_fb_Rd", c->FcfbRd},
                            {"Fc_wc_Rd", c->FcwcRd}, {"Vwp_Rd", c->VwpRd}, {"Mj_Rd", c->MjRd},
                            {"Sj_ini", c->SjIni}, {"Sj", c->Sj}, {"k1", c->k1}, {"k2", c->k2}, {"z_eq", c->zeq},
                            {"k_eq", c->keq}, {"rigid_limit", c->rigidLimit}, {"pinned_limit", c->pinnedLimit},
                            {"stiffness_class", c->stiffnessClass}, {"Mpl_Rd", c->MplRd}, {"strength_class", c->strengthClass},
                            {"welds", {{"limit", c->welds.fuw}, {"flange", {{"length", c->welds.flangeLength}, {"Fw_Rd", c->welds.flangeRd},
                                                   {"F_Ed", c->welds.flangeEd}, {"F_at_Mj", c->welds.flangeAtMj},
                                                   {"full_strength", c->welds.flangeFullStrength}}},
                                       {"web", {{"length", c->welds.webLength}, {"zone", c->welds.webZone},
                                                {"stress", c->welds.webStress}, {"stress_at_Mj", c->welds.webStressAtMj}}},
                                       {"stiffeners", {{"length", c->welds.stiffenerLength}, {"F_Rd", c->welds.stiffenerRd},
                                                       {"F_Ed", c->welds.stiffenerForce}, {"F_at_Mj", c->welds.stiffenerForceAtMj}}},
                                       {"use", c->welds.use}, {"use_at_Mj", c->welds.useAtMj}}},
                            {"V_Rd", c->VRd}, {"use", {{"moment", c->useMoment}, {"shear", c->useShear}}},
                            {"worst", c->worst}, {"carries", c->worst <= 1.0}, {"notes", c->notes}};
                out["Fc_Ed"] = c->FcEd;
                out["use"]["compression"] = c->useCompression;
                out["clash"] = c->clash;
                if (j.haunchDepth > 0.0) {
                    out["haunch"] = {{"depth", c->depth}, {"angle", c->haunchAngle}, {"moment_there", c->momentThere}, {"tip_force", c->tipForce},
                                     {"tip_Rd", c->tipRd}, {"weld_force", c->haunchWeldForce}, {"weld_Rd", c->haunchWeldRd}};
                    out["use"]["haunch_end"] = c->useTip;
                    out["use"]["haunch_welds"] = c->useHaunchWeld;
                }
                if (!c->turned.empty()) {
                    const core::EndPlateCheck& up = c->turned.front();
                    json pulls = json::array();
                    for (const auto& row : up.rows) pulls.push_back({{"lever_arm", row.h}, {"alone", row.alone}, {"Ft", row.Ft}, {"governs", row.governs}});
                    out["turned"] = {{"rows", pulls}, {"Mj_Rd", up.MjRd}, {"V_Rd", up.VRd}, {"Fc_Rd", up.FcRd}, {"Fc_Ed", up.FcEd}, {"worst", up.worst},
                                     {"use", {{"moment", up.useMoment}, {"shear", up.useShear}, {"compression", up.useCompression}, {"welds", up.welds.use},
                                              {"haunch_end", up.useTip}, {"haunch_welds", up.useHaunchWeld}}}};
                }
                withJointModel(out, args, core::jointReport(j), [&](double stub, std::string* why) { return core::endPlateModel(j, stub, why); });
                return out;
            });

        add("beam_splice_check",
            "Checks a bolted cover-plate splice of an I or H beam by EN 1993-1-8 (bearing type): the beam "
            "'kind', 'size', 'beam_grade', 'plate_grade'; 'bolt', 'class', 'threads_in_shear'; each flange "
            "'flange_rows' rows of two (gauge 'wf') each side, pitch 'fp1', ends 'fe1', an outer plate 'tfo' "
            "('bfo' wide, 0: the flange's) and 'inner_plates' 'tfi' (double shear); the web 'web_rows' by "
            "'web_columns' each side ('wp1' up, 'wp2' along, edges 'we1' and 'we2') in two plates 'twp' "
            "('hwp' high, 0: as needed); the 'gap'; the 'moment' kN·m, 'shear' kN, 'axial' kN (+ tension). "
            "Answers the shares, the flange force and what carries it, the worst web bolt, the web plates' "
            "stress, the uses, 'carries' and notes. With 'model_folder' the joint is also "
            "written there as solid parts and an assembly in a new folder ('stub' mm of each member shown); "
            "'model' is its path for open_document. "
            "'drawing' (true) adds its drawing beside it (views, dimensions, weld symbols, parts list, the plates) "
            "and the calculation as a PDF; 'report' is a PDF path for the calculation alone or elsewhere, for "
            "a 'project' by an 'author'.",
            objectSchema({{"model_folder", {{"type", "string"}}}, {"drawing", {{"type", "boolean"}}}, {"nc", {{"type", "boolean"}}}, {"report", {{"type", "string"}}},
                          {"project", {{"type", "string"}}}, {"author", {{"type", "string"}}}, {"stub", {{"type", "number"}}},
                          {"kind", {{"type", "string"}}}, {"size", {{"type", "string"}}}, {"beam_grade", {{"type", "string"}}},
                          {"plate_grade", {{"type", "string"}}}, {"bolt", {{"type", "string"}}}, {"class", {{"type", "string"}}},
                          {"threads_in_shear", {{"type", "boolean"}}}, {"flange_rows", {{"type", "integer"}}},
                          {"fp1", {{"type", "number"}}}, {"fe1", {{"type", "number"}}}, {"wf", {{"type", "number"}}},
                          {"tfo", {{"type", "number"}}}, {"bfo", {{"type", "number"}}}, {"inner_plates", {{"type", "boolean"}}},
                          {"tfi", {{"type", "number"}}}, {"web_rows", {{"type", "integer"}}}, {"web_columns", {{"type", "integer"}}},
                          {"wp1", {{"type", "number"}}}, {"wp2", {{"type", "number"}}}, {"we1", {{"type", "number"}}},
                          {"we2", {{"type", "number"}}}, {"twp", {{"type", "number"}}}, {"hwp", {{"type", "number"}}},
                          {"gap", {{"type", "number"}}}, {"moment", {{"type", "number"}}}, {"shear", {{"type", "number"}}},
                          {"axial", {{"type", "number"}}}}),
            [this](const json& args) {
                core::BeamSplice j;
                if (args.contains("kind")) {
                    const core::ToolboxEntry* entry = core::findToolboxKind(args.value("kind", std::string()));
                    if (entry == nullptr) throw ParamError("Unknown 'kind'; toolbox_list names them");
                    j.beamKind = entry->kind;
                }
                j.beamSize = args.value("size", j.beamSize);
                j.beamGrade = args.value("beam_grade", j.beamGrade);
                j.plateGrade = args.value("plate_grade", j.plateGrade);
                j.size = args.value("bolt", j.size);
                j.boltClass = args.value("class", j.boltClass);
                j.threadsInShear = args.value("threads_in_shear", j.threadsInShear);
                j.flangeRows = args.value("flange_rows", j.flangeRows);
                j.fp1 = args.value("fp1", j.fp1);
                j.fe1 = args.value("fe1", j.fe1);
                j.wf = args.value("wf", j.wf);
                j.tfo = args.value("tfo", j.tfo);
                j.bfo = args.value("bfo", j.bfo);
                j.innerPlates = args.value("inner_plates", j.innerPlates);
                j.tfi = args.value("tfi", j.tfi);
                j.webRows = args.value("web_rows", j.webRows);
                j.webColumns = args.value("web_columns", j.webColumns);
                j.wp1 = args.value("wp1", j.wp1);
                j.wp2 = args.value("wp2", j.wp2);
                j.we1 = args.value("we1", j.we1);
                j.we2 = args.value("we2", j.we2);
                j.twp = args.value("twp", j.twp);
                j.hwp = args.value("hwp", j.hwp);
                j.gap = args.value("gap", j.gap);
                j.moment = args.value("moment", 0.0);
                j.shear = args.value("shear", 0.0);
                j.axial = args.value("axial", 0.0);
                const auto c = core::checkBeamSplice(j);
                if (!c) throw ParamError("Not an I or H beam of the toolbox, an unknown bolt, class or grade, or a gauge wider than the flange");
                json out = json{{"Mf", c->Mf}, {"Mw", c->Mw}, {"F_flange", c->Ff}, {"N_web", c->Nw}, {"V_web", c->Vw},
                            {"eccentricity", c->ecc}, {"Fv_Rd", c->FvRd}, {"flange_bolts", c->flangeBolts},
                            {"flange_plates", c->flangePlates}, {"flange_net", c->flangeNet},
                            {"web_bolt_force", c->webBoltForce}, {"web_bolt_Rd", c->webBoltRd},
                            {"web_plate_height", c->webPlateHeight}, {"web_plate_stress", c->webPlateStress},
                            {"web_plate_limit", c->webPlateLimit}, {"web_plate_shear", c->webPlateShear},
                            {"use", {{"flange", c->useFlange}, {"web", c->useWeb}}}, {"worst", c->worst},
                            {"carries", c->worst <= 1.0}, {"notes", c->notes}};
                withJointModel(out, args, core::jointReport(j), [&](double stub, std::string* why) { return core::beamSpliceModel(j, stub, why); });
                return out;
            });

        add("column_check",
            "Checks an I or H column of a braced frame under its beams (simple construction) by EN 1993-1-1: 'kind', "
            "'size', 'column_grade'; 'above' kN from the storeys above (+ compression); 'beams' {flange_a, flange_b, "
            "web_a, web_b}, each {shear kN, off mm from the column's face to the line the reaction acts on (100 unless "
            "given, NCCI SN005)}; 'moment_y', 'moment_z' kN·m at the floor besides, turning as the beams a; 'below' mm "
            "the length to the next floor or the base, 'over' to the floor above (0: the column ends here); "
            "'factor_y', 'factor_z' of the buckling lengths. The moments are shared by the two lengths as their "
            "stiffness. Answers for each length N, My, Mz, the class, the section's use at the beams (6.2.9), the "
            "buckling resistances, Mb,Rd and the uses by 6.61 and 6.62 (Annex B), what decides, 'carries' and notes. "
            "'report' writes the calculation as a PDF there, for a 'project' by an 'author'.",
            objectSchema({{"kind", {{"type", "string"}}}, {"size", {{"type", "string"}}}, {"column_grade", {{"type", "string"}}},
                          {"above", {{"type", "number"}}}, {"beams", {{"type", "object"}}}, {"moment_y", {{"type", "number"}}},
                          {"moment_z", {{"type", "number"}}}, {"below", {{"type", "number"}}}, {"over", {{"type", "number"}}},
                          {"factor_y", {{"type", "number"}}}, {"factor_z", {{"type", "number"}}}, {"report", {{"type", "string"}}},
                          {"project", {{"type", "string"}}}, {"author", {{"type", "string"}}}}),
            [this](const json& args) {
                core::ColumnUnderBeams j;
                if (args.contains("kind")) {
                    const core::ToolboxEntry* entry = core::findToolboxKind(args.value("kind", std::string()));
                    if (entry == nullptr) throw ParamError("Unknown 'kind'; toolbox_list names them");
                    j.kind = entry->kind;
                }
                j.size = args.value("size", j.size);
                j.grade = args.value("column_grade", j.grade);
                j.above = args.value("above", 0.0);
                const json beams = args.value("beams", json::object());
                for (const auto& [name, beam] : beams.items()) {
                    core::ColumnBeam* on = name == "flange_a" ? &j.flangeA : name == "flange_b" ? &j.flangeB : name == "web_a" ? &j.webA : name == "web_b" ? &j.webB : nullptr;
                    if (on == nullptr || !beam.is_object()) throw ParamError("'beams' is {flange_a, flange_b, web_a, web_b}, each {shear, off}");
                    on->shear = beam.value("shear", 0.0);
                    on->off = beam.value("off", on->off);
                }
                j.momentY = args.value("moment_y", 0.0);
                j.momentZ = args.value("moment_z", 0.0);
                j.below = args.value("below", j.below);
                j.over = args.value("over", j.over);
                j.factorY = args.value("factor_y", j.factorY);
                j.factorZ = args.value("factor_z", j.factorZ);
                const auto c = core::checkColumnUnderBeams(j);
                if (!c) throw ParamError("Not an I or H column of the toolbox, an unknown grade, or a length or factor of nothing");
                const auto lengthJson = [](const core::ColumnLength& one) {
                    const auto& m = one.member;
                    return json{{"N", one.N}, {"My", one.My}, {"Mz", one.Mz}, {"class", m.sectionClass}, {"section_use", one.section},
                                {"Nb_Rd_y", m.NbRdY}, {"Nb_Rd_z", m.NbRdZ}, {"chi_y", m.chiY}, {"chi_z", m.chiZ}, {"Mb_Rd", m.MbRd}, {"Mc_Rd_z", m.McRdZ},
                                {"use_6_61", m.use661}, {"use_6_62", m.use662}, {"member_use", m.worst}};
                };
                json out = {{"beams", c->beams}, {"My", c->My}, {"Mz", c->Mz}, {"share_below", c->share}, {"below", lengthJson(c->below)},
                            {"use", c->use}, {"decides", c->decides}, {"carries", c->use <= 1.0}, {"notes", c->notes}};
                if (c->over) out["over"] = lengthJson(*c->over);
                withJointModel(out, args, core::jointReport(j));
                return out;
            });

        add("column_splice_check",
            "Checks the site splice of an I or H column, the upper one no larger than the lower, by EN 1993-1-8: "
            "'upper_kind', 'upper_size', 'lower_kind', 'lower_size' (the upper's unless given), 'column_grade', 'plate_grade', "
            "'bolt', 'class'. Cover plates: 'contact' (true: the ends machined, the plates take 25 % of the compression at "
            "least; false: a 'gap', they take everything and the least moments and shears of 6.2.7.1(13)); each flange "
            "'flange_rows' rows of two each side of the joint, pitch 'fp1', ends 'fe1', gauge 'wf', a plate 'tfo' outside and "
            "'inner_plates' 'tfi'; the web 'web_rows' along the column by 'web_lines', 'wp1' and 'we1' along, 'wp2' and 'we2' "
            "across, two plates 'twp'; packs come by themselves where the columns differ. Or 'end_plates': 'lp' along the web, "
            "'bp' across, 'tp' thick, four bolts 'ea' off the flanges, between them or 'outside', at the gauge 'w', the welds "
            "'af' and 'aw'. Loads: 'axial' kN (+ compression), 'moment_y', 'moment_z' kN·m about the strong and weak axis, "
            "'shear_z' along the web, 'shear_y' across, kN. 'length' mm between the floors that hold a braced column and the "
            "splice 'above' the lower one add the moments of its own buckling (0, the default: not counted). Answers the forces, every check with its use and clause, what "
            "decides, 'clash' (why it does not fit), 'carries' and notes. With 'model_folder' the joint is also written there "
            "as solid parts and an assembly in a new folder ('stub' mm of each column shown); 'model' is its path for "
            "open_document. 'drawing' (true) adds its drawing beside it (views, dimensions, weld symbols, parts list, the "
            "plates) and the calculation as a PDF; 'report' is a PDF path for the calculation alone or elsewhere, for a "
            "'project' by an 'author'.",
            objectSchema({{"upper_size", {{"type", "string"}}}, {"lower_size", {{"type", "string"}}},
                          {"column_grade", {{"type", "string"}}}, {"plate_grade", {{"type", "string"}}}, {"bolt", {{"type", "string"}}},
                          {"class", {{"type", "string"}}}, {"contact", {{"type", "boolean"}}}, {"inner_plates", {{"type", "boolean"}}},
                          {"outside", {{"type", "boolean"}}}, {"end_plates", {{"type", "boolean"}}}, {"gap", {{"type", "number"}}},
                          {"flange_rows", {{"type", "integer"}}}, {"fp1", {{"type", "number"}}}, {"fe1", {{"type", "number"}}},
                          {"wf", {{"type", "number"}}}, {"tfo", {{"type", "number"}}}, {"tfi", {{"type", "number"}}},
                          {"web_rows", {{"type", "integer"}}}, {"web_lines", {{"type", "integer"}}}, {"wp1", {{"type", "number"}}},
                          {"we1", {{"type", "number"}}}, {"wp2", {{"type", "number"}}}, {"we2", {{"type", "number"}}},
                          {"twp", {{"type", "number"}}}, {"lp", {{"type", "number"}}}, {"bp", {{"type", "number"}}},
                          {"tp", {{"type", "number"}}}, {"ea", {{"type", "number"}}}, {"w", {{"type", "number"}}},
                          {"af", {{"type", "number"}}}, {"aw", {{"type", "number"}}}, {"axial", {{"type", "number"}}},
                          {"moment_y", {{"type", "number"}}}, {"moment_z", {{"type", "number"}}}, {"shear_z", {{"type", "number"}}},
                          {"shear_y", {{"type", "number"}}}, {"length", {{"type", "number"}}}, {"above", {{"type", "number"}}}, {"upper_kind", {{"type", "string"}}}, {"lower_kind", {{"type", "string"}}},
                          {"model_folder", {{"type", "string"}}}, {"report", {{"type", "string"}}}, {"project", {{"type", "string"}}},
                          {"author", {{"type", "string"}}}, {"drawing", {{"type", "boolean"}}}, {"nc", {{"type", "boolean"}}}, {"stub", {{"type", "number"}}}}),
            [this](const json& args) {
                core::ColumnSplice j;
                const auto kind = [&](const char* key, core::ToolboxKind& into) {
                    if (!args.contains(key)) return false;
                    const core::ToolboxEntry* entry = core::findToolboxKind(args.value(key, std::string()));
                    if (entry == nullptr) throw ParamError(std::string("Unknown '") + key + "'; toolbox_list names them");
                    into = entry->kind;
                    return true;
                };
                kind("upper_kind", j.upperKind);
                if (!kind("lower_kind", j.lowerKind)) j.lowerKind = j.upperKind;
                j.lowerSize = args.value("upper_size", j.upperSize);
                j.upperSize = args.value("upper_size", j.upperSize);
                j.lowerSize = args.value("lower_size", j.lowerSize);
                j.grade = args.value("column_grade", j.grade);
                j.plateGrade = args.value("plate_grade", j.plateGrade);
                j.size = args.value("bolt", j.size);
                j.boltClass = args.value("class", j.boltClass);
                j.contact = args.value("contact", j.contact);
                j.innerPlates = args.value("inner_plates", j.innerPlates);
                j.outside = args.value("outside", j.outside);
                j.endPlates = args.value("end_plates", j.endPlates);
                j.gap = args.value("gap", j.gap);
                j.flangeRows = args.value("flange_rows", j.flangeRows);
                j.fp1 = args.value("fp1", j.fp1);
                j.fe1 = args.value("fe1", j.fe1);
                j.wf = args.value("wf", j.wf);
                j.tfo = args.value("tfo", j.tfo);
                j.tfi = args.value("tfi", j.tfi);
                j.webRows = args.value("web_rows", j.webRows);
                j.webLines = args.value("web_lines", j.webLines);
                j.wp1 = args.value("wp1", j.wp1);
                j.we1 = args.value("we1", j.we1);
                j.wp2 = args.value("wp2", j.wp2);
                j.we2 = args.value("we2", j.we2);
                j.twp = args.value("twp", j.twp);
                j.lp = args.value("lp", j.lp);
                j.bp = args.value("bp", j.bp);
                j.tp = args.value("tp", j.tp);
                j.ea = args.value("ea", j.ea);
                j.w = args.value("w", j.w);
                j.af = args.value("af", j.af);
                j.aw = args.value("aw", j.aw);
                j.axial = args.value("axial", j.axial);
                j.momentY = args.value("moment_y", j.momentY);
                j.momentZ = args.value("moment_z", j.momentZ);
                j.shearZ = args.value("shear_z", j.shearZ);
                j.shearY = args.value("shear_y", j.shearY);
                j.length = args.value("length", j.length);
                j.above = args.value("above", j.above);
                const auto c = core::checkColumnSplice(j);
                if (!c) throw ParamError("Not I or H columns of the toolbox, an unknown bolt, class or grade, or no room for the bolts");
                json rows = json::array();
                for (const core::SpliceRow& row : c->rows) {
                    json one = {{"check", row.name}, {"use", row.use}, {"clause", row.clause}};
                    if (row.resistance > 0.0) {
                        one["acting"] = row.acting;
                        one["resistance"] = row.resistance;
                        one["unit"] = row.unit;
                    }
                    rows.push_back(std::move(one));
                }
                json out = {{"flange_force", c->flangeForce}, {"pulled", c->pulled}, {"Fv_Rd", c->FvRd}, {"checks", rows},
                            {"use", c->use}, {"decides", c->decides}, {"clash", c->clash}, {"carries", c->use <= 1.0}, {"notes", c->notes}};
                if (j.endPlates) {
                    out["m"] = c->m;
                    out["FT_Rd"] = c->FtRd;
                } else {
                    out["web_force"] = c->webForce;
                    out["web_moment"] = c->webMoment;
                    out["web_plate_height"] = c->webPlateHeight;
                    out["pack_flange"] = c->packFlange;
                    out["pack_web"] = c->packWeb;
                    out["beta_pack"] = c->betaPack;
                }
                if (c->growZ > 1.0)
                    out["buckling"] = {{"e0_y", c->e0Y}, {"e0_z", c->e0Z}, {"moment_y", c->bowY}, {"moment_z", c->bowZ}, {"shear_z", c->bowShearZ},
                                       {"shear_y", c->bowShearY}, {"growth_y", c->growY}, {"growth_z", c->growZ}};
                withJointModel(out, args, core::jointReport(j), [&](double stub, std::string* why) { return core::columnSpliceModel(j, stub, why); });
                return out;
            });

        add("column_base_check",
            "Checks a column base by EN 1993-1-8 (6.2.5, 6.2.6.9-12, 6.2.8, 6.3.4) with EN 1992-1-1 6.7: the "
            "column 'kind', 'size', 'column_grade'; the plate 'lp' (along the web) x 'bp' x 'tp', 'plate_grade'; "
            "the 'concrete' (C12/15..C50/60), 'alpha' (√(Ac1/Ac0), 1-3), 'grout' mm; two 'anchor's a side, "
            "'anchor_class', 'outside' the flanges or between them, 'ea' from the flange's face, gauge 'wa'; the "
            "welds 'af', 'aw'; 'axial' kN (+ compression), 'moment' kN·m (strong axis), 'moment_z' (weak axis), "
            "'shear' kN; 'column_length' mm for the stiffness class; the anchors in the concrete by EN 1992-4: "
            "'hef', head 'dh' (0: 1.7 d), 'cracked', the foundation's edges 'cx' (along the web) and 'cy' "
            "(across) from the anchors (0: far) and its depth 'foundation'. Answers fjd, c, the compression T-stub and FC,Rd, Nj,Rd, the anchors' T-stub "
            "(prying or not) and FT,Rd, the state, the forces, Mj,Rd at this axial force, the shear, the "
            "welds, Sj,ini and its class, the weak axis and the two moments together, the anchors' "
            "resistances, loads and interactions by EN 1992-4, the uses, 'carries' and notes. With 'model_folder' the joint is also "
            "written there as solid parts and an assembly in a new folder ('stub' mm of each member shown); "
            "'model' is its path for open_document. "
            "'drawing' (true) adds its drawing beside it (views, dimensions, weld symbols, parts list, the plates) "
            "and the calculation as a PDF; 'report' is a PDF path for the calculation alone or elsewhere, for "
            "a 'project' by an 'author'.",
            objectSchema({{"model_folder", {{"type", "string"}}}, {"drawing", {{"type", "boolean"}}}, {"nc", {{"type", "boolean"}}}, {"report", {{"type", "string"}}},
                          {"project", {{"type", "string"}}}, {"author", {{"type", "string"}}}, {"stub", {{"type", "number"}}},
                          {"kind", {{"type", "string"}}}, {"size", {{"type", "string"}}}, {"column_grade", {{"type", "string"}}},
                          {"moment_z", {{"type", "number"}}}, {"hef", {{"type", "number"}}}, {"dh", {{"type", "number"}}},
                          {"cracked", {{"type", "boolean"}}}, {"cx", {{"type", "number"}}}, {"cy", {{"type", "number"}}},
                          {"foundation", {{"type", "number"}}},
                          {"lp", {{"type", "number"}}}, {"bp", {{"type", "number"}}}, {"tp", {{"type", "number"}}},
                          {"plate_grade", {{"type", "string"}}}, {"concrete", {{"type", "string"}}}, {"alpha", {{"type", "number"}}},
                          {"grout", {{"type", "number"}}}, {"anchor", {{"type", "string"}}}, {"anchor_class", {{"type", "string"}}},
                          {"outside", {{"type", "boolean"}}}, {"ea", {{"type", "number"}}}, {"wa", {{"type", "number"}}},
                          {"af", {{"type", "number"}}}, {"aw", {{"type", "number"}}}, {"axial", {{"type", "number"}}},
                          {"moment", {{"type", "number"}}}, {"shear", {{"type", "number"}}}, {"column_length", {{"type", "number"}}}}),
            [this](const json& args) {
                core::ColumnBase j;
                if (args.contains("kind")) {
                    const core::ToolboxEntry* entry = core::findToolboxKind(args.value("kind", std::string()));
                    if (entry == nullptr) throw ParamError("Unknown 'kind'; toolbox_list names them");
                    j.columnKind = entry->kind;
                }
                j.columnSize = args.value("size", j.columnSize);
                j.columnGrade = args.value("column_grade", j.columnGrade);
                j.lp = args.value("lp", j.lp);
                j.bp = args.value("bp", j.bp);
                j.tp = args.value("tp", j.tp);
                j.plateGrade = args.value("plate_grade", j.plateGrade);
                j.concrete = args.value("concrete", j.concrete);
                j.alpha = args.value("alpha", j.alpha);
                j.grout = args.value("grout", j.grout);
                j.anchor = args.value("anchor", j.anchor);
                j.anchorClass = args.value("anchor_class", j.anchorClass);
                j.outside = args.value("outside", j.outside);
                j.ea = args.value("ea", j.ea);
                j.wa = args.value("wa", j.wa);
                j.af = args.value("af", j.af);
                j.aw = args.value("aw", j.aw);
                j.axial = args.value("axial", 0.0);
                j.moment = args.value("moment", 0.0);
                j.shear = args.value("shear", 0.0);
                j.columnLength = args.value("column_length", 0.0);
                j.momentZ = args.value("moment_z", 0.0);
                j.hef = args.value("hef", j.hef);
                j.dh = args.value("dh", 0.0);
                j.cracked = args.value("cracked", true);
                j.cx = args.value("cx", 0.0);
                j.cy = args.value("cy", 0.0);
                j.foundation = args.value("foundation", 0.0);
                const auto c = core::checkColumnBase(j);
                if (!c) throw ParamError("Not an I or H column of the toolbox, an unknown anchor, class, grade or concrete, a plate smaller than the column or anchors with no room");
                json out = json{{"fjd", c->fjd}, {"c", c->c}, {"b_eff", c->beff}, {"l_eff", c->leff}, {"Fc_Rd", c->FcRd},
                            {"Nj_Rd", c->NjRd}, {"m", c->m}, {"l_eff_tension", c->leffT}, {"Lb", c->Lb}, {"Lb_star", c->LbStar},
                            {"prying", c->prying}, {"Ft_Rd", c->FtRd}, {"mode", c->mode}, {"z_T", c->zT}, {"z_C", c->zC},
                            {"F_tension", c->Ft}, {"F_compression", c->Fc}, {"state", c->state}, {"Mj_Rd", c->MjRd},
                            {"V_Rd", c->VRd}, {"friction", c->friction}, {"anchors_shear", c->anchorsShear},
                            {"weld_Rd", c->weldRd}, {"Sj_ini", c->SjIni}, {"rigid_limit", c->rigidLimit},
                            {"stiffness_class", c->stiffnessClass},
                            {"weak_axis", {{"z_T", c->zTz}, {"z_C", c->zCz}, {"Ft_Rd", c->FtRdZ}, {"Fc_Rd", c->FcRdZ},
                                           {"F_tension", c->FtZ}, {"F_compression", c->FcZ}, {"state", c->stateZ},
                                           {"Mj_Rd", c->MjRdZ}, {"use_both", c->useBiaxial}}},
                            {"anchorage", {{"N_Rd_s", c->anchorage.NRds}, {"N_Rd_p", c->anchorage.NRdp}, {"N_Rd_c", c->anchorage.NRdc},
                                           {"Ac_N", c->anchorage.AcN}, {"A0c_N", c->anchorage.A0cN}, {"psi_s_N", c->anchorage.psiS}, {"psi_ec_N", c->anchorage.psiEc},
                                           {"V_Rd_s", c->anchorage.VRds}, {"V_Rd_cp", c->anchorage.VRdcp}, {"V_Rd_c", c->anchorage.VRdc},
                                           {"N_Ed_anchor", c->anchorage.NEd1}, {"N_Ed_group", c->anchorage.NEdg},
                                           {"V_Ed_anchor", c->anchorage.VEd1}, {"V_Ed_group", c->anchorage.VEdg},
                                           {"steel", c->anchorage.steel}, {"concrete", c->anchorage.concrete},
                                           {"use", c->anchorage.use}, {"governs", c->anchorage.governs}}},
                            {"use", {{"tension", c->useTension}, {"compression", c->useCompression}, {"shear", c->useShear},
                                     {"weld", c->useWeld}}},
                            {"worst", c->worst}, {"carries", c->worst <= 1.0}, {"notes", c->notes}};
                withJointModel(out, args, core::jointReport(j), [&](double stub, std::string* why) { return core::columnBaseModel(j, stub, why); });
                return out;
            });

        add("fin_plate_check",
            "Checks a fin plate (a plate welded to the support, one line of bolts through the beam's web: a "
            "pinned joint) by EN 1993-1-8: 'bolt' and 'class', 'bolts' in the line at 'p1', the plate's 'tp', "
            "its edges 'e1' (top and bottom) and 'e2' (from the bolt line), 'plate_grade'; 'z' from the welds to "
            "the bolt line; the beam 'kind', 'size', 'beam_grade' and its end 'e2b' from the bolts; the weld "
            "throat 'a'; 'column' (true) with 'column_kind', 'column_size', 'column_grade' for a plate on a column's "
            "flange, else the support is not checked; "
            "'girder' {kind, size, grade, drop (the beam's top under the girder's), first (beam's top to the first bolt), "
            "notch_top, notch_bottom, notch_length, opposite {shear, axial}: the same beam on the web's other side} instead puts the joint on a girder's web: the notches past its "
            "flanges are worked out unless given, the beam at its notch and the girder's web are checked; "
            "'column_web' {kind, size, grade, first, flange_width, trim_length, opposite} puts it on a column's web, between its flanges (HEB 300 "
            "unless given): a beam too wide for them has its own flanges trimmed to flange_width over trim_length; "
            "the 'shear' kN and 'axial' kN along the beam (+ pulls it off the "
            "support), checked alone ('along_beam': N_t_Rd, N_c_Rd) and with the shear. Answers the bolts with the eccentricity, bearing on the plate and the "
            "web, the plate in shear, block tearing, bending, the web in shear, the welds, V_Rd, what governs, "
            "the use, 'carries' and notes. With 'model_folder' the joint is also "
            "written there as solid parts and an assembly in a new folder ('stub' mm of each member shown); "
            "'model' is its path for open_document. "
            "'drawing' (true) adds its drawing beside it (views, dimensions, weld symbols, parts list, the plates) "
            "and the calculation as a PDF; 'report' is a PDF path for the calculation alone or elsewhere, for "
            "a 'project' by an 'author'.",
            objectSchema({{"model_folder", {{"type", "string"}}}, {"drawing", {{"type", "boolean"}}}, {"nc", {{"type", "boolean"}}}, {"report", {{"type", "string"}}},
                          {"project", {{"type", "string"}}}, {"author", {{"type", "string"}}}, {"stub", {{"type", "number"}}},
                          {"bolt", {{"type", "string"}}}, {"class", {{"type", "string"}}}, {"bolts", {{"type", "integer"}}},
                          {"p1", {{"type", "number"}}}, {"e1", {{"type", "number"}}}, {"e2", {{"type", "number"}}},
                          {"tp", {{"type", "number"}}}, {"plate_grade", {{"type", "string"}}}, {"z", {{"type", "number"}}},
                          {"kind", {{"type", "string"}}}, {"size", {{"type", "string"}}}, {"beam_grade", {{"type", "string"}}},
                          {"e2b", {{"type", "number"}}}, {"a", {{"type", "number"}}}, {"shear", {{"type", "number"}}},
                          {"axial", {{"type", "number"}}}, {"girder", {{"type", "object"}}}, {"column_web", {{"type", "object"}}}, {"column", {{"type", "boolean"}}}, {"column_kind", {{"type", "string"}}},
                          {"column_size", {{"type", "string"}}}, {"column_grade", {{"type", "string"}}}}),
            [this](const json& args) {
                core::FinPlateJoint j;
                if (args.contains("kind")) {
                    const core::ToolboxEntry* entry = core::findToolboxKind(args.value("kind", std::string()));
                    if (entry == nullptr) throw ParamError("Unknown 'kind'; toolbox_list names them");
                    j.beamKind = entry->kind;
                }
                if (args.contains("column_kind")) {
                    const core::ToolboxEntry* entry = core::findToolboxKind(args.value("column_kind", std::string()));
                    if (entry == nullptr) throw ParamError("Unknown 'column_kind'; toolbox_list names them");
                    j.columnKind = entry->kind;
                }
                j.column = args.value("column", j.column);
                j.columnSize = args.value("column_size", j.columnSize);
                j.columnGrade = args.value("column_grade", j.columnGrade);
                j.axial = args.value("axial", 0.0);
                j.girder = girderOf(args);
                j.size = args.value("bolt", j.size);
                j.boltClass = args.value("class", j.boltClass);
                j.bolts = args.value("bolts", j.bolts);
                j.p1 = args.value("p1", j.p1);
                j.e1 = args.value("e1", j.e1);
                j.e2 = args.value("e2", j.e2);
                j.tp = args.value("tp", j.tp);
                j.plateGrade = args.value("plate_grade", j.plateGrade);
                j.z = args.value("z", j.z);
                j.beamSize = args.value("size", j.beamSize);
                j.beamGrade = args.value("beam_grade", j.beamGrade);
                j.e2b = args.value("e2b", j.e2b);
                j.a = args.value("a", j.a);
                j.shear = args.value("shear", 0.0);
                const auto c = core::checkFinPlate(j);
                if (!c) throw ParamError("Not an I or H beam of the toolbox, an unknown bolt, class or grade, or no bolt");
                json out = json{{"Fv_Rd", c->FvRd}, {"bolt_group", c->boltGroup}, {"plate_bearing", c->plateBearing},
                            {"web_bearing", c->webBearing}, {"plate_shear", c->plateShear},
                            {"block_tearing", c->blockTearing}, {"plate_bending", c->plateBending},
                            {"web_shear", c->webShear}, {"welds", c->welds}, {"V_Rd", c->VRd}, {"governs", c->governs},
                            {"use", c->use}, {"carries", c->use <= 1.0}, {"notes", c->notes}};
                out["along_beam"] = alongJson(c->along);
                out["decides"] = c->decides;
                if (c->girder) out[c->girder->upright ? "column_web" : "girder"] = girderJson(*c->girder);
                withJointModel(out, args, core::jointReport(j), [&](double stub, std::string* why) { return core::finPlateModel(j, stub, why); });
                return out;
            });

        add("web_angle_check",
            "Checks two web angles (cleats; an angle on each side of the beam's web, bolted through it and to the "
            "support: a pinned joint) by EN 1993-1-8: 'bolt' and 'class', 'bolts' rows at 'p1' with 'e1' at the "
            "angles' ends; the angle 'angle' (toolbox size, '100 x 10' or '150 x 100 x 10'), 'angle_grade', "
            "'long_on_beam' for an unequal one; 'z' from the support to the web's bolts, 'g' from the web's face to "
            "the support's bolts, the 'gap' at the beam's end; the beam 'kind', 'size', 'beam_grade'; 'column' "
            "(true) with 'column_kind', 'column_size', 'column_grade', else the support is not checked; the "
            "'girder' {kind, size, grade, drop (the beam's top under the girder's), first (beam's top to the first bolt), "
            "notch_top, notch_bottom, notch_length, opposite {shear, axial}: the same beam on the web's other side} instead puts the joint on a girder's web: the notches past its "
            "flanges are worked out unless given, the beam at its notch and the girder's web are checked; "
            "'column_web' {kind, size, grade, first, flange_width, trim_length, opposite} puts it on a column's web, between its flanges (HEB 300 "
            "unless given): a beam too wide for them has its own flanges trimmed to flange_width over trim_length; "
            "'shear' kN and 'axial' kN along the beam (+ pulls it off the support), checked alone ('along_beam': "
            "N_t_Rd, N_c_Rd) and with the shear. Answers both bolt groups with their eccentricity, bearing on the web, the angles and the "
            "column, the angles in shear, block tearing, bending, the web in shear, V_Rd, what governs, the use, "
            "'carries' and notes. With 'model_folder' the joint is also written there as solid parts and an "
            "assembly in a new folder ('stub' mm of each member shown); 'model' is its path for open_document. "
            "'drawing' (true) adds its drawing beside it (views, dimensions, parts list, the angles) "
            "and the calculation as a PDF; 'report' is a PDF path for the calculation alone or elsewhere, for "
            "a 'project' by an 'author'.",
            objectSchema({{"model_folder", {{"type", "string"}}}, {"drawing", {{"type", "boolean"}}}, {"nc", {{"type", "boolean"}}}, {"report", {{"type", "string"}}},
                          {"project", {{"type", "string"}}}, {"author", {{"type", "string"}}}, {"stub", {{"type", "number"}}},
                          {"bolt", {{"type", "string"}}}, {"class", {{"type", "string"}}}, {"bolts", {{"type", "integer"}}},
                          {"p1", {{"type", "number"}}}, {"e1", {{"type", "number"}}}, {"angle", {{"type", "string"}}},
                          {"angle_grade", {{"type", "string"}}}, {"long_on_beam", {{"type", "boolean"}}},
                          {"z", {{"type", "number"}}}, {"g", {{"type", "number"}}}, {"gap", {{"type", "number"}}},
                          {"kind", {{"type", "string"}}}, {"size", {{"type", "string"}}}, {"beam_grade", {{"type", "string"}}},
                          {"girder", {{"type", "object"}}}, {"column_web", {{"type", "object"}}}, {"column", {{"type", "boolean"}}}, {"column_kind", {{"type", "string"}}},
                          {"column_size", {{"type", "string"}}}, {"column_grade", {{"type", "string"}}},
                          {"shear", {{"type", "number"}}}, {"axial", {{"type", "number"}}}}),
            [this](const json& args) {
                core::CleatJoint j;
                const auto kindOf = [&](const char* key, core::ToolboxKind& kind) {
                    if (!args.contains(key)) return;
                    const core::ToolboxEntry* entry = core::findToolboxKind(args.value(key, std::string()));
                    if (entry == nullptr) throw ParamError(std::string("Unknown '") + key + "'; toolbox_list names them");
                    kind = entry->kind;
                };
                kindOf("kind", j.beamKind);
                kindOf("column_kind", j.columnKind);
                j.size = args.value("bolt", j.size);
                j.boltClass = args.value("class", j.boltClass);
                j.bolts = args.value("bolts", j.bolts);
                j.p1 = args.value("p1", j.p1);
                j.e1 = args.value("e1", j.e1);
                j.angleSize = args.value("angle", j.angleSize);
                const auto unequal = core::toolboxSizes(core::ToolboxKind::UnequalAngle);
                if (std::find(unequal.begin(), unequal.end(), j.angleSize) != unequal.end()) j.angleKind = core::ToolboxKind::UnequalAngle;
                j.angleGrade = args.value("angle_grade", j.angleGrade);
                j.longOnBeam = args.value("long_on_beam", j.longOnBeam);
                j.z = args.value("z", j.z);
                j.g = args.value("g", j.g);
                j.gap = args.value("gap", j.gap);
                j.beamSize = args.value("size", j.beamSize);
                j.beamGrade = args.value("beam_grade", j.beamGrade);
                j.column = args.value("column", j.column);
                j.columnSize = args.value("column_size", j.columnSize);
                j.columnGrade = args.value("column_grade", j.columnGrade);
                j.shear = args.value("shear", 0.0);
                j.axial = args.value("axial", 0.0);
                j.girder = girderOf(args);
                const auto c = core::checkCleats(j);
                if (!c) throw ParamError("An unknown beam, column, angle, bolt, class or grade, or bolts off a leg, the beam's end or the column's flange");
                json out = json{{"length", c->length}, {"Fv_Rd", c->FvRd}, {"web_bolts", c->webBolts}, {"support_bolts", c->supportBolts},
                            {"web_bearing", c->webBearing}, {"angle_bearing_web", c->angleBearingWeb},
                            {"angle_bearing_support", c->angleBearingSupport}, {"column_bearing", c->columnBearing},
                            {"angle_shear", c->angleShear}, {"block_tearing", c->blockTearing}, {"angle_bending", c->angleBending},
                            {"web_shear", c->webShear}, {"V_Rd", c->VRd}, {"governs", c->governs},
                            {"use", c->use}, {"carries", c->use <= 1.0}, {"notes", c->notes}};
                out["along_beam"] = alongJson(c->along);
                out["decides"] = c->decides;
                if (c->girder) out[c->girder->upright ? "column_web" : "girder"] = girderJson(*c->girder);
                withJointModel(out, args, core::jointReport(j), [&](double stub, std::string* why) { return core::cleatModel(j, stub, why); });
                return out;
            });

        add("header_plate_check",
            "Checks a header plate (a flexible end plate lower than the beam, welded to its web alone and bolted to the "
            "support: a pinned joint) by EN 1993-1-8: 'bolt' and 'class', 'bolts' rows of two at 'p1', the lines 'w' "
            "apart, edges 'e1' (ends) and 'e2' (sides); the plate 'tp' thick of 'grade', the throat 'a' of its two "
            "welds; the beam 'kind', 'size', 'beam_grade'; 'column' (true) with 'column_kind', 'column_size', "
            "'column_grade', else the support is not checked; the "
            "'girder' {kind, size, grade, drop (the beam's top under the girder's), first (beam's top to the first bolt), "
            "notch_top, notch_bottom, notch_length, opposite {shear, axial}: the same beam on the web's other side} instead puts the joint on a girder's web: the notches past its "
            "flanges are worked out unless given, the beam at its notch and the girder's web are checked; "
            "'column_web' {kind, size, grade, first, flange_width, trim_length, opposite} puts it on a column's web, between its flanges (HEB 300 "
            "unless given): a beam too wide for them has its own flanges trimmed to flange_width over trim_length; "
            "'shear' kN and 'axial' kN along the beam (+ pulls it off the support), checked alone ('along_beam': "
            "N_t_Rd, N_c_Rd) and with the shear. Answers the bolts (0.8 of their shear beside the plate's bending), bearing, "
            "the plate in shear, block tearing and bending, the web over the plate's height, the welds, V_Rd, what governs, "
            "the use, 'carries' and notes. With 'model_folder' the joint is also written there as solid parts and an "
            "assembly in a new folder ('stub' mm of each member shown); 'model' is its path for open_document. "
            "'drawing' (true) adds its drawing beside it (views, dimensions, parts list, the plate) "
            "and the calculation as a PDF; 'report' is a PDF path for the calculation alone or elsewhere, for "
            "a 'project' by an 'author'.",
            objectSchema({{"model_folder", {{"type", "string"}}}, {"drawing", {{"type", "boolean"}}}, {"nc", {{"type", "boolean"}}}, {"report", {{"type", "string"}}},
                          {"project", {{"type", "string"}}}, {"author", {{"type", "string"}}}, {"stub", {{"type", "number"}}},
                          {"bolt", {{"type", "string"}}}, {"class", {{"type", "string"}}}, {"bolts", {{"type", "integer"}}},
                          {"p1", {{"type", "number"}}}, {"e1", {{"type", "number"}}}, {"w", {{"type", "number"}}}, {"e2", {{"type", "number"}}},
                          {"tp", {{"type", "number"}}}, {"a", {{"type", "number"}}}, {"grade", {{"type", "string"}}},
                          {"kind", {{"type", "string"}}}, {"size", {{"type", "string"}}}, {"beam_grade", {{"type", "string"}}},
                          {"girder", {{"type", "object"}}}, {"column_web", {{"type", "object"}}}, {"column", {{"type", "boolean"}}}, {"column_kind", {{"type", "string"}}},
                          {"column_size", {{"type", "string"}}}, {"column_grade", {{"type", "string"}}},
                          {"shear", {{"type", "number"}}}, {"axial", {{"type", "number"}}}}),
            [this](const json& args) {
                core::HeaderPlateJoint j;
                const auto kindOf = [&](const char* key, core::ToolboxKind& kind) {
                    if (!args.contains(key)) return;
                    const core::ToolboxEntry* entry = core::findToolboxKind(args.value(key, std::string()));
                    if (entry == nullptr) throw ParamError(std::string("Unknown '") + key + "'; toolbox_list names them");
                    kind = entry->kind;
                };
                kindOf("kind", j.beamKind);
                kindOf("column_kind", j.columnKind);
                j.size = args.value("bolt", j.size);
                j.boltClass = args.value("class", j.boltClass);
                j.bolts = args.value("bolts", j.bolts);
                j.p1 = args.value("p1", j.p1);
                j.e1 = args.value("e1", j.e1);
                j.w = args.value("w", j.w);
                j.e2 = args.value("e2", j.e2);
                j.tp = args.value("tp", j.tp);
                j.a = args.value("a", j.a);
                j.plateGrade = args.value("grade", j.plateGrade);
                j.beamSize = args.value("size", j.beamSize);
                j.beamGrade = args.value("beam_grade", j.beamGrade);
                j.column = args.value("column", j.column);
                j.columnSize = args.value("column_size", j.columnSize);
                j.columnGrade = args.value("column_grade", j.columnGrade);
                j.shear = args.value("shear", 0.0);
                j.axial = args.value("axial", 0.0);
                j.girder = girderOf(args);
                const auto c = core::checkHeaderPlate(j);
                if (!c) throw ParamError("An unknown beam, column, bolt, class or grade, or bolts off the plate or the column's flange or on the beam's web");
                json out = json{{"height", c->height}, {"width", c->width}, {"Fv_Rd", c->FvRd}, {"support_bolts", c->supportBolts},
                            {"plate_bearing", c->plateBearing}, {"column_bearing", c->columnBearing}, {"plate_shear", c->plateShear},
                            {"block_tearing", c->blockTearing}, {"plate_bending", c->plateBending}, {"welds", c->welds},
                            {"web_shear", c->webShear}, {"V_Rd", c->VRd}, {"governs", c->governs},
                            {"use", c->use}, {"carries", c->use <= 1.0}, {"notes", c->notes}};
                out["along_beam"] = alongJson(c->along);
                out["decides"] = c->decides;
                if (c->girder) out[c->girder->upright ? "column_web" : "girder"] = girderJson(*c->girder);
                withJointModel(out, args, core::jointReport(j), [&](double stub, std::string* why) { return core::headerPlateModel(j, stub, why); });
                return out;
            });

        add("brace_check",
            "Checks the end of a brace bolted to a gusset plate by EN 1993-1-8: 'brace_kind' (equal_angle, "
            "unequal_angle, or square_tube, rect_tube, hot_square_tube, hot_rect_tube, round_tube, which gets a tongue plate welded into its slotted "
            "end) and 'brace' its toolbox size, 'brace_grade', 'two' for an angle on each side, 'long_on_gusset' for an "
            "unequal one; 'bolt' and 'class', 'rows' along the brace at 'p1', 'columns' (1, a tube's 1 or 2) at 'p2', "
            "'e1' at the ends, 'e2' the gusset's side edge, 'g' the angle's gauge (0: the usual); the gusset 'tg', "
            "'gusset_grade', 'a' its weld throat; a tube's tongue 'tt', 'bt', its weld 'at' and length 'slot' (0: worked "
            "out); the 'angle' from the level, degrees; 'support' corner (a column and a beam), column or unknown with "
            "'column_kind', 'column_size', 'column_grade', 'beam_kind', 'beam_size', 'beam_grade', 'hg' the welded edge "
            "on a column alone (0: worked out), 'clear', 'gap'; the 'force' kN, tension positive; the brace's 'length' mm "
            "between its nodes (0: its own buckling is not checked) with the buckling length factor 'k' (1), the 'packs' "
            "between two angles. 'cross' (true) makes it two braces crossing in a bay 'bay' mm wide between the columns "
            "and 'storey' mm high between the beams, which give the angle and the length; 'other_force' kN is what the "
            "other brace carries (+ tension): two angles run through with a pack and a bolt at the crossing, of two tubes "
            "one is interrupted and bolted to a plate through the other; the model is the whole bay. In a corner or a "
            "bay 'beam_joint' adds how the beam is held by the column: {type: 'fin_plate', 'web_angles' or 'header_plate', and as in "
            "their own checks shear, axial, bolts, bolt, class, p1, e1, z, for the plate e2, tp, a, grade, for the angles "
            "angle, g, grade}. Answers every "
            "resistance as the brace's force, N_t_Rd and N_c_Rd with what governs, the use by the force's sign, "
            "'carries' and notes. With 'model_folder' the joint is also written there as solid parts and an "
            "assembly in a new folder ('stub' mm of each member shown); 'model' is its path for open_document. "
            "'drawing' (true) adds its drawing beside it (views, dimensions, parts list, the plates) "
            "and the calculation as a PDF; 'report' is a PDF path for the calculation alone or elsewhere, for "
            "a 'project' by an 'author'.",
            objectSchema({{"model_folder", {{"type", "string"}}}, {"drawing", {{"type", "boolean"}}}, {"nc", {{"type", "boolean"}}}, {"report", {{"type", "string"}}},
                          {"project", {{"type", "string"}}}, {"author", {{"type", "string"}}}, {"stub", {{"type", "number"}}},
                          {"brace_kind", {{"type", "string"}}}, {"brace", {{"type", "string"}}}, {"brace_grade", {{"type", "string"}}},
                          {"two", {{"type", "boolean"}}}, {"long_on_gusset", {{"type", "boolean"}}},
                          {"bolt", {{"type", "string"}}}, {"class", {{"type", "string"}}}, {"rows", {{"type", "integer"}}},
                          {"columns", {{"type", "integer"}}}, {"p1", {{"type", "number"}}}, {"p2", {{"type", "number"}}},
                          {"e1", {{"type", "number"}}}, {"e2", {{"type", "number"}}}, {"g", {{"type", "number"}}},
                          {"tg", {{"type", "number"}}}, {"gusset_grade", {{"type", "string"}}}, {"a", {{"type", "number"}}},
                          {"tt", {{"type", "number"}}}, {"bt", {{"type", "number"}}}, {"at", {{"type", "number"}}},
                          {"slot", {{"type", "number"}}}, {"angle", {{"type", "number"}}},
                          {"support", {{"type", "string"}, {"enum", {"corner", "column", "unknown"}}}},
                          {"column_kind", {{"type", "string"}}}, {"column_size", {{"type", "string"}}}, {"column_grade", {{"type", "string"}}},
                          {"beam_kind", {{"type", "string"}}}, {"beam_size", {{"type", "string"}}}, {"beam_grade", {{"type", "string"}}},
                          {"hg", {{"type", "number"}}}, {"clear", {{"type", "number"}}}, {"gap", {{"type", "number"}}},
                          {"beam_joint", {{"type", "object"}}}, {"cross", {{"type", "boolean"}}}, {"bay", {{"type", "number"}}}, {"storey", {{"type", "number"}}},
                          {"other_force", {{"type", "number"}}},
                          {"length", {{"type", "number"}}}, {"k", {{"type", "number"}}}, {"packs", {{"type", "integer"}}},
                          {"force", {{"type", "number"}}}}),
            [this](const json& args) {
                core::BraceJoint j;
                const auto kindOf = [&](const char* key, core::ToolboxKind& kind) {
                    if (!args.contains(key)) return;
                    const core::ToolboxEntry* entry = core::findToolboxKind(args.value(key, std::string()));
                    if (entry == nullptr) throw ParamError(std::string("Unknown '") + key + "'; toolbox_list names them");
                    kind = entry->kind;
                };
                kindOf("brace_kind", j.braceKind);
                kindOf("column_kind", j.columnKind);
                kindOf("beam_kind", j.beamKind);
                const std::string support = args.value("support", std::string("corner"));
                if (support == "column") j.support = core::BraceSupport::Column;
                else if (support == "unknown") j.support = core::BraceSupport::Unknown;
                else if (support != "corner") throw ParamError("'support' is corner, column or unknown");
                for (const auto& [key, to] : std::vector<std::pair<const char*, std::string*>>{
                         {"brace", &j.braceSize}, {"brace_grade", &j.braceGrade}, {"bolt", &j.size}, {"class", &j.boltClass},
                         {"gusset_grade", &j.gussetGrade}, {"column_size", &j.columnSize}, {"column_grade", &j.columnGrade},
                         {"beam_size", &j.beamSize}, {"beam_grade", &j.beamGrade}})
                    *to = args.value(key, *to);
                for (const auto& [key, to] : std::vector<std::pair<const char*, double*>>{
                         {"p1", &j.p1}, {"p2", &j.p2}, {"e1", &j.e1}, {"e2", &j.e2}, {"g", &j.g}, {"tg", &j.tg}, {"a", &j.a},
                         {"tt", &j.tt}, {"bt", &j.bt}, {"at", &j.at}, {"slot", &j.slot}, {"angle", &j.angle}, {"hg", &j.hg},
                         {"clear", &j.clear}, {"gap", &j.gap}, {"force", &j.force}, {"length", &j.length}, {"k", &j.lengthFactor},
                         {"bay", &j.bay}, {"storey", &j.storey}, {"other_force", &j.otherForce}})
                    *to = args.value(key, *to);
                j.rows = args.value("rows", j.rows);
                j.columns = args.value("columns", j.columns);
                j.packs = args.value("packs", j.packs);
                j.cross = args.value("cross", j.cross);
                j.two = args.value("two", j.two);
                j.longOnGusset = args.value("long_on_gusset", j.longOnGusset);
                if (args.contains("beam_joint")) {
                    const json& given = args["beam_joint"];
                    if (!given.is_object()) throw ParamError("'beam_joint' is an object with a 'type'");
                    const std::string type = given.value("type", std::string());
                    if (type == "fin_plate") {
                        core::FinPlateJoint f;
                        for (const auto& [key, to] : std::vector<std::pair<const char*, double*>>{
                                 {"shear", &f.shear}, {"axial", &f.axial}, {"p1", &f.p1}, {"e1", &f.e1}, {"z", &f.z}, {"e2", &f.e2}, {"tp", &f.tp}, {"a", &f.a}})
                            *to = given.value(key, *to);
                        f.bolts = given.value("bolts", f.bolts);
                        f.size = given.value("bolt", f.size);
                        f.boltClass = given.value("class", f.boltClass);
                        f.plateGrade = given.value("grade", f.plateGrade);
                        j.finPlate = f;
                    } else if (type == "web_angles") {
                        core::CleatJoint a;
                        for (const auto& [key, to] : std::vector<std::pair<const char*, double*>>{
                                 {"shear", &a.shear}, {"axial", &a.axial}, {"p1", &a.p1}, {"e1", &a.e1}, {"z", &a.z}, {"g", &a.g}})
                            *to = given.value(key, *to);
                        a.bolts = given.value("bolts", a.bolts);
                        a.size = given.value("bolt", a.size);
                        a.boltClass = given.value("class", a.boltClass);
                        a.angleGrade = given.value("grade", a.angleGrade);
                        a.angleSize = given.value("angle", a.angleSize);
                        const auto unequal = core::toolboxSizes(core::ToolboxKind::UnequalAngle);
                        if (std::find(unequal.begin(), unequal.end(), a.angleSize) != unequal.end()) a.angleKind = core::ToolboxKind::UnequalAngle;
                        j.cleats = a;
                    } else if (type == "header_plate") {
                        core::HeaderPlateJoint p;
                        for (const auto& [key, to] : std::vector<std::pair<const char*, double*>>{
                                 {"shear", &p.shear}, {"axial", &p.axial}, {"p1", &p.p1}, {"e1", &p.e1}, {"w", &p.w}, {"e2", &p.e2}, {"tp", &p.tp}, {"a", &p.a}})
                            *to = given.value(key, *to);
                        p.bolts = given.value("bolts", p.bolts);
                        p.size = given.value("bolt", p.size);
                        p.boltClass = given.value("class", p.boltClass);
                        p.plateGrade = given.value("grade", p.plateGrade);
                        j.headerPlate = p;
                    } else {
                        throw ParamError("'beam_joint' type is fin_plate, web_angles or header_plate");
                    }
                }
                const auto c = core::checkBrace(j);
                if (!c) throw ParamError("An unknown size, class or grade, an angle out of 15-75 degrees (0-75 on a column), or bolts off the brace or the gusset");
                json out = json{{"Fv_Rd", c->FvRd}, {"bolts", c->bolts}, {"brace_bearing", c->braceBearing}, {"gusset_bearing", c->gussetBearing},
                            {"brace_gross", c->braceGross}, {"brace_net", c->braceNet}, {"brace_block", c->braceBlock},
                            {"gusset_section", c->gussetSection}, {"gusset_block", c->gussetBlock}, {"gusset_buckling", c->gussetBuckling},
                            {"column_welds", c->columnWelds}, {"beam_welds", c->beamWelds}, {"gusset_edge", c->gussetEdge},
                            {"column_web", c->columnWeb}, {"whitmore", c->at.whitmore}, {"strut", c->at.strut},
                            {"first_bolt", c->at.first}, {"edge_on_column", c->at.onColumn}, {"edge_on_beam", c->at.onBeam},
                            {"N_t_Rd", c->tension}, {"governs_tension", c->governsTension},
                            {"N_c_Rd", c->compression}, {"governs_compression", c->governsCompression},
                            {"use", c->use}, {"carries", c->use <= 1.0}, {"notes", c->notes}};
                if (j.beamHeld())
                    out["beam_joint"] = json{{"V_Rd", c->beamJoint}, {"shear", c->beamShear}, {"N_Rd", c->beamJointAlong}, {"axial", c->beamAxial},
                                             {"use", c->beamJointUse}, {"governs", c->governsBeam}};
                if (j.cross) {
                    out["cross"] = json{{"angle", core::braceInBay(j).angle}, {"length", c->at.diagonal}, {"length_in", c->lengthIn}, {"length_out", c->lengthOut},
                                        {"crossing", c->crossing}, {"crossing_pushed", c->crossingPushed}, {"centre_plate", c->centrePlate},
                                        {"centre_buckling", c->centreBuckling}, {"centre_first_bolt", c->at.centreFirst}, {"centre_half", c->at.centreHalf}};
                }
                if (c->member > 0.0)
                    out["member"] = json{{"Nb_Rd", c->member}, {"slenderness", c->memberSlenderness}, {"chi", c->memberChi}, {"clause", c->memberClause}};
                if (c->at.tube) {
                    out["tongue"] = json{{"width", c->at.tongueWidth}, {"slot", c->at.slot}, {"section", c->tongueSection},
                                         {"buckling", c->tongueBuckling}, {"welds", c->tongueWelds}, {"tube_walls", c->tubeWalls},
                                         {"shear_lag", c->lag}};
                }
                withJointModel(out, args, core::jointReport(j), [&](double stub, std::string* why) { return core::braceModel(j, stub, why); });
                return out;
            });

        add("steel_check",
            "Checks a toolbox profile ('kind' and 'size' as toolbox_list gives them) by EN 1993-1-1 for what "
            "it is to carry: 'grade' S235, S275, S355 (default), S420, S460; 'N' kN (compression positive), "
            "'My', 'Mz' kN·m, 'Vz' kN, the buckling lengths 'lcr_y', 'lcr_z' mm (0: none), for lateral torsional "
            "buckling the length between the holds of the compressed flange 'lcr_lt' mm (0: held all along) and "
            "'c1' (1.0 uniform moment, 1.13 uniform load, 1.35 load at the middle, 1.77 moment falling to nothing), "
            "'load_level' where a load acts (0 shear centre, 1 top flange, -1 bottom flange). Under compression "
            "with bending the uses by 6.61 and 6.62 with the factors of Annex B. Answers the class, "
            "the resistances (γM0 = γM1 = 1.0), the buckling curves, χ and slenderness, the use of each and of "
            "them together (linear, on the safe side), 'carries' and notes on what is left out.",
            objectSchema({{"kind", {{"type", "string"}}}, {"size", {{"type", "string"}}}, {"grade", {{"type", "string"}}},
                          {"N", {{"type", "number"}}}, {"My", {{"type", "number"}}}, {"Mz", {{"type", "number"}}},
                          {"Vz", {{"type", "number"}}}, {"lcr_y", {{"type", "number"}}}, {"lcr_z", {{"type", "number"}}},
                          {"lcr_lt", {{"type", "number"}}}, {"c1", {{"type", "number"}}},
                          {"load_level", {{"type", "integer"}}}},
                         {"kind", "size"}),
            [](const json& args) {
                if (!args["kind"].is_string() || !args["size"].is_string()) throw ParamError("'kind' and 'size' must be strings");
                const core::ToolboxEntry* entry = core::findToolboxKind(args["kind"].get<std::string>());
                if (entry == nullptr) throw ParamError("Unknown 'kind'; toolbox_list names them");
                const std::string grade = args.value("grade", std::string("S355"));
                if (core::findSteelGrade(grade) == nullptr) throw ParamError("'grade' must be S235, S275, S355, S420 or S460");
                core::MemberLoads loads;
                loads.N = args.value("N", 0.0);
                loads.My = args.value("My", 0.0);
                loads.Mz = args.value("Mz", 0.0);
                loads.Vz = args.value("Vz", 0.0);
                loads.LcrY = args.value("lcr_y", 0.0);
                loads.LcrZ = args.value("lcr_z", 0.0);
                loads.LcrLT = args.value("lcr_lt", 0.0);
                loads.C1 = args.value("c1", 1.0);
                loads.loadLevel = std::clamp(args.value("load_level", 0), -1, 1);
                const auto c = core::checkMember(entry->kind, args["size"].get<std::string>(), grade, loads);
                if (!c) throw ToolError("Not a profile of the tables, or not a size of it");
                const auto curve = [](char k) { return k == '0' ? std::string("a0") : std::string(1, k); };
                return json{{"class", c->sectionClass}, {"fy", c->fy}, {"Npl_Rd", c->NplRd}, {"Nb_Rd_y", c->NbRdY},
                            {"Nb_Rd_z", c->NbRdZ}, {"chi_y", c->chiY}, {"chi_z", c->chiZ}, {"lambda_y", c->lambdaY},
                            {"lambda_z", c->lambdaZ}, {"curve_y", curve(c->curveY)}, {"curve_z", curve(c->curveZ)},
                            {"Mc_Rd_y", c->McRdY}, {"Mc_Rd_z", c->McRdZ}, {"Vpl_Rd", c->VplRd},
                            {"A_eff", c->Aeff}, {"W_eff_y", c->WeffY}, {"W_eff_z", c->WeffZ}, {"rho_shear", c->rhoShear},
                            {"Nb_Rd_v", c->NbRdV}, {"chi_v", c->chiV}, {"lambda_v", c->lambdaV},
                            {"Mcr", c->McrLT}, {"lambda_LT", c->lambdaLT}, {"chi_LT", c->chiLT},
                            {"curve_LT", curve(c->curveLT)}, {"Mb_Rd", c->MbRd},
                            {"use", {{"axial", c->useAxial}, {"bending_y", c->useBendingY}, {"bending_z", c->useBendingZ},
                                     {"shear", c->useShear}, {"lateral_torsional", c->useLTB},
                                     {"eq_6_61", c->use661}, {"eq_6_62", c->use662}, {"together", c->useTogether}}},
                            {"Cm", c->Cm}, {"k", {{"yy", c->kyy}, {"yz", c->kyz}, {"zy", c->kzy}, {"zz", c->kzz}}},
                            {"worst", c->worst}, {"carries", c->worst <= 1.0}, {"notes", c->notes}};
            });

        add("toolbox_part",
            "Discards the current document and starts a standard part from the toolbox, built "
            "from ordinary features with a visible thread: 'kind' and 'size' as toolbox_list "
            "gives them (M8, 6204), 'length' in mm for parts that have one (a wrong one is "
            "answered with the lengths the size comes in), 'standard' iso (default) or din. "
            "Save it with save_document to use it as a component of an assembly.",
            objectSchema({{"kind", {{"type", "string"}}},
                          {"size", {{"type", "string"}}},
                          {"length", {{"type", "number"}}},
                          {"standard", {{"type", "string"}, {"enum", {"iso", "din"}}}}},
                         {"kind", "size"}),
            [this](const json& args) {
                if (!args.contains("kind") || !args["kind"].is_string() || !args.contains("size") ||
                    !args["size"].is_string()) {
                    throw ParamError("'kind' and 'size' must be strings");
                }
                const core::ToolboxEntry* entry = core::findToolboxKind(args["kind"].get<std::string>());
                if (entry == nullptr) {
                    throw ParamError("Unknown 'kind'; toolbox_list names them");
                }
                const std::string standardName = args.value("standard", std::string("iso"));
                if (standardName != "iso" && standardName != "din") {
                    throw ParamError("'standard' must be iso or din");
                }
                const std::string size = args["size"].get<std::string>();
                const double length = args.contains("length") && args["length"].is_number()
                                          ? args["length"].get<double>() : 0.0;
                std::string error;
                auto part = core::toolboxPart(standardName == "din" ? core::Standard::Din : core::Standard::Iso,
                                              entry->kind, size, length, &error);
                if (!part) {
                    json lengths = core::toolboxLengths(entry->kind, size);
                    throw ToolError("The part cannot be made: " + error +
                                    (lengths.empty() ? "" : ". Lengths of this size: " + lengths.dump()));
                }
                document = std::move(*part);
                history.clear();
                shape = {};
                return json{{"document", documentJson()}, {"model", modelJson()}};
            });
    }

    // ---- Piping ---------------------------------------------------------------------------

    // The checks of a steel structure, each a tool made of its own list of fields.
    void addSteelStudies() {
        for (const auto& made : core::steelStudies()) {
            json properties = {{"report", {{"type", "string"}}}, {"project", {{"type", "string"}}}, {"author", {{"type", "string"}}}};
            std::string about = made->about();
            about += " Fields left out keep the value given in brackets; mm, kN, kN·m, kN/m².";
            if (made->canDesign()) {
                properties["design"] = {{"type", "boolean"}};
                about += " 'design' true finds the lightest sizes that carry it first and answers with them in 'fields'.";
            }
            if (made->hasModel()) {
                properties["model_folder"] = {{"type", "string"}};
                properties["drawing"] = {{"type", "boolean"}};
                properties["nc"] = {{"type", "boolean"}};
                properties["bill"] = {{"type", "string"}};
                properties["prices"] = {{"type", "object"}};
                about += " 'model_folder' writes it as solids with a drawing and the calculation; with 'nc' true also an NC file (DSTV *.nc1) of every bar and plate for the saw, the drill line and the plate cutter.";
            }
            if (made->hasModel()) {
                std::string kinds;
                for (const core::BillKind& each : core::billKinds()) kinds += (kinds.empty() ? "" : ", ") + std::string(each.id) + " (" + each.unit + ")";
                about += " 'bill' (a path *.xlsx, or \"\" for the answer alone) counts what the structure takes and costs: bars cut out of the 'stock' [mm...] lengths they are sold in (each profile in the one that wastes least), plates, bolts, cladding, concrete, reinforcement, work, by 'prices' of a unit {" + kinds +
                         "; vat %, stock [mm], plates_waste %, coating 0 none 1 paint 2 galvanizing, currency}: none are known, give them.";
            }
            about += " 'report' writes the calculation as a PDF. Fields:";
            for (const core::SteelField& f : made->fields()) {
                json one;
                std::string words = f.label;
                switch (f.kind) {
                    case core::SteelField::Kind::Number:
                    case core::SteelField::Kind::Whole:
                        one = {{"type", f.kind == core::SteelField::Kind::Number ? "number" : "integer"}, {"minimum", f.low}, {"maximum", f.high}};
                        if (!f.unit.empty()) words += ", " + f.unit;
                        break;
                    case core::SteelField::Kind::Flag: one = {{"type", "boolean"}}; break;
                    case core::SteelField::Kind::Choice: {
                        json ids = json::array();
                        for (const auto& [id, label] : f.choices) {
                            ids.push_back(id);
                            if (id != label) words += std::string("; ") + id + " = " + label;
                        }
                        one = {{"type", "string"}, {"enum", ids}};
                        break;
                    }
                    case core::SteelField::Kind::Text: one = {{"type", "string"}, {"enum", f.options}}; break;
                    case core::SteelField::Kind::Numbers: one = {{"type", "string"}}; words += ", " + f.unit + "; empty: all the same"; break;
                    case core::SteelField::Kind::Profile: one = {{"type", "string"}}; words += ", a profile as toolbox names it"; break;
                }
                one["description"] = words + " [" + core::fieldText(f) + "]";
                properties[f.id] = std::move(one);
                about += " " + f.id;
            }
            add(made->id(), about, objectSchema(std::move(properties)), [this, id = std::string(made->id())](const json& args) {
                // Each call starts from the usual values.
                std::unique_ptr<core::SteelStudy> study;
                for (auto& each : core::steelStudies())
                    if (id == each->id()) study = std::move(each);
                // A misspelt field would leave its usual value in the calculation without a word.
                std::set<std::string> known = {"report", "project", "author", "design", "model_folder", "drawing", "nc", "bill", "prices"};
                for (const core::SteelField& f : study->fields()) known.insert(f.id);
                for (const auto& [name, value] : args.items())
                    if (!known.contains(name)) throw ParamError("'" + name + "' is no field of this tool");
                // One after another: a kind that is chosen changes what the fields after it may hold.
                for (std::size_t i = 0; i < study->fields().size(); ++i) {
                    const core::SteelField f = study->fields()[i];
                    if (!args.contains(f.id)) continue;
                    const json& given = args[f.id];
                    if (!core::setField(f, given.is_string() ? given.get<std::string>() : given.dump())) throw ParamError("'" + f.id + "': not one of its values, or out of its range");
                }
                if (args.value("design", false) && !study->design()) throw ToolError("No size of these kinds carries it");
                const auto report = study->report();
                if (!report) throw ToolError("These sizes make no sense together");
                json out = {{"title", report->subtitle}, {"worst", report->worst}, {"carries", report->worst <= 1.0}, {"notes", report->notes}};
                json fields = json::object();
                for (const core::SteelField& f : study->fields())
                    if (!f.shown || f.shown()) fields[f.id] = core::fieldText(f);
                out["fields"] = std::move(fields);
                for (const core::ReportCheck& c : report->checks) out["checks"].push_back({{"name", c.text}, {"use", c.use}, {"acting", c.acting}, {"resistance", c.resistance}, {"unit", c.unit}, {"clause", c.clause}});
                for (const core::ReportSection& s : report->sections) {
                    json lines = json::array();
                    for (const core::ReportLine& l : s.lines) lines.push_back(l.text + (l.symbol.empty() ? "" : " " + l.symbol) + (l.value.empty() ? "" : " = " + l.value) + (l.unit.empty() ? "" : " " + l.unit));
                    out["worked_out"][s.heading] = std::move(lines);
                }
                if (study->hasModel()) withJointModel(out, args, report, [&](double, std::string* why) { return study->model(why); });
                else withJointModel(out, args, report);
                if (args.contains("bill")) {
                    if (!study->hasModel()) throw ToolError("This calculation has no model to count");
                    out["bill"] = billJson(*study, args);
                }
                return out;
            });
        }
    }

    json billJson(core::SteelStudy& study, const json& args) {
        core::BillSettings settings;
        const json given = args.value("prices", json::object());
        for (const auto& [key, value] : given.items()) {
            if (key == "currency" && value.is_string()) {
                settings.currency = value.get<std::string>();
                continue;
            }
            if (key == "stock" && value.is_array()) {
                settings.stock.clear();
                for (const json& each : value)
                    if (each.is_number() && each.get<double>() >= 500.0) settings.stock.push_back(each.get<double>());
                continue;
            }
            if (!value.is_number() || value.get<double>() < 0.0) throw ParamError("'prices': '" + key + "' must be a number, not negative");
            const double number = value.get<double>();
            if (key == "vat") settings.vat = number;
            else if (key == "plates_waste") settings.plates = number;
            else if (key == "coating") settings.coating = static_cast<int>(number);
            else if (core::findBillKind(key) != nullptr) settings.prices[key] = number;
            else throw ParamError("'prices': no such thing as '" + key + "'");
        }
        std::string error;
        const auto model = study.model(&error);
        if (!model) throw ToolError("The structure cannot be modelled: " + error);
        const core::Bill bill = core::billOf(geom::takeOff(*kernel, *model), study.bill(), settings);
        const core::BillSum sum = core::billSum(bill, settings);
        const auto cents = [](double v) { return std::round(v * 100.0) / 100.0; };
        json lines = json::array();
        for (const core::BillLine& l : bill.lines) lines.push_back({{"kind", l.kind}, {"which", l.name}, {"quantity", l.quantity}, {"net", l.net}, {"unit", core::findBillKind(l.kind)->unit}});
        json out = {{"lines", lines}, {"without_tax", cents(sum.net)}, {"tax", cents(sum.tax)}, {"with_tax", cents(sum.gross)}, {"currency", settings.currency}, {"lines_without_a_price", sum.unpriced}, {"not_counted", bill.left}};
        const std::string path = args["bill"].is_string() ? args["bill"].get<std::string>() : std::string();
        if (!path.empty()) {
            if (!io::writeXlsx(path, io::billSheets(bill, settings), error)) throw ToolError("Writing the bill failed: " + error);
            out["path"] = path;
        }
        return out;
    }

    // Writes a checked joint as solids where 'model_folder' asks for it, with its drawing and its
    // calculation beside it, and the calculation alone where 'report' does; the paths go in 'out'.
    static json ncJson(const geom::NcJob& job, const std::string& folder) {
        json pieces = json::array();
        for (const core::NcPiece& p : job.pieces)
            pieces.push_back({{"name", p.name}, {"quantity", p.quantity}, {"profile", p.profile}, {"code", p.code}, {"grade", p.grade}, {"length", p.length}, {"height", p.height},
                              {"holes", p.holes.size()}, {"contours", p.contours.size()}, {"kg", core::ncWeight(p)}, {"of", p.remark}});
        json tubes = json::array();
        for (const geom::TubeTemplate& t : job.tubes)
            tubes.push_back({{"name", t.name}, {"quantity", t.quantity}, {"profile", t.profile}, {"grade", t.grade}, {"length", t.length}, {"holes", t.holes.size()}, {"kg", t.mass}, {"of", t.remark}});
        return {{"folder", folder}, {"pieces", pieces}, {"templates", tubes}, {"left_out", job.left}};
    }

    void withJointModel(json& out, const json& args, const std::optional<core::JointReport>& report,
                        const std::function<std::optional<core::JointModel>(double, std::string*)>& make = {}) {
        const std::string folder = make ? args.value("model_folder", std::string()) : std::string();
        std::string file = args.value("report", std::string());
        if (folder.empty() && file.empty()) return;
        std::string error, path;
        std::optional<core::JointModel> model;
        std::optional<Document> drawing;
        std::filesystem::path scratch;
        if (make) {
            model = make(args.value("stub", 0.0), &error);
            if (!model && !folder.empty()) throw ToolError("The joint cannot be modelled: " + error);
        }
        if (model) {
            // The calculation shows the joint: without a folder to keep them its files are passing.
            std::string where = folder;
            if (where.empty()) {
                std::error_code ignored;
                scratch = std::filesystem::temp_directory_path(ignored) /
                          ("ctrl3d-joint-" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
                std::filesystem::create_directories(scratch, ignored);
                const std::u8string text = scratch.u8string();
                where = std::string(text.begin(), text.end());
            }
            path = io::writeJointModel(*model, where, error);
            if (path.empty()) throw ToolError("Writing the model failed: " + error);
            if (args.value("drawing", true) || !file.empty()) drawing = geom::jointDrawing(drawingBuilder, *model, path);
        }
        if (!folder.empty()) {
            const std::string stem = path.substr(0, path.size() - std::string(".ctrl3dasm").size());
            out["model"] = path;
            out["model_notes"] = model->notes;
            if (args.value("drawing", true)) {
                if (!io::save(*drawing, stem + ".ctrl3ddrw", error)) throw ToolError("Writing the drawing failed: " + error);
                out["drawing"] = stem + ".ctrl3ddrw";
                if (file.empty()) file = stem + " - calculation.pdf";
            }
        }
        if (!folder.empty() && args.value("nc", false)) {
            const std::string stem = path.substr(0, path.size() - std::string(".ctrl3dasm").size());
            const geom::NcJob job = geom::ncJob(*kernel, *model);
            if (geom::writeNc(job, stem + " - NC", error).empty()) throw ToolError("Writing the NC files failed: " + error);
            out["nc"] = ncJson(job, stem + " - NC");
        }
        if (report && !file.empty()) {
            geom::ReportHeader header;
            header.project = args.value("project", std::string());
            header.author = args.value("author", std::string());
            const auto pages = geom::jointReportPages(*report, header, drawing ? &drawing->drawing() : nullptr, &drawingBuilder);
            if (!geom::writeDrawing(pages, file, error)) throw ToolError("Writing the calculation failed: " + error);
            out["report"] = file;
        }
        if (!scratch.empty()) {
            std::error_code ignored;
            std::filesystem::remove_all(scratch, ignored);
        }
    }

    static core::piping::PipingChoice choiceFrom(const json& args) {
        core::piping::PipingChoice chosen;
        if (args.contains("choice") && args["choice"].is_object()) {
            for (const auto& [key, value] : args["choice"].items()) {
                chosen[key] = value.is_string() ? value.get<std::string>() : value.dump();
            }
        }
        return chosen;
    }

    static json fieldsJson(const std::vector<core::piping::PipingField>& fields) {
        json out = json::array();
        for (const core::piping::PipingField& field : fields) {
            json item = {{"id", field.id}, {"label", field.label}, {"value", field.value}};
            if (field.number) {
                item["number"] = true;
                item["min"] = field.low;
                item["max"] = field.high;
                item["unit"] = field.unit;
            } else {
                item["options"] = field.options;
            }
            out.push_back(std::move(item));
        }
        return out;
    }

    static core::piping::PidEdits pidEditsFrom(const json& e, const std::vector<core::piping::PipeRoute>& routes) {
        core::piping::PidEdits edits;
        const auto routeOf = [&](const json& item) {
            const std::string name = item.value("route", std::string());
            const auto found = std::find_if(routes.begin(), routes.end(), [&](const auto& r) { return r.name == name; });
            if (found == routes.end()) throw ParamError("no route '" + name + "' for a P&ID edit");
            const int run = item.value("run", 1) - 1;
            if (run < 0 || run >= static_cast<int>(found->runs.size())) throw ParamError("route '" + name + "' has no run " + std::to_string(run + 1));
            return std::pair<std::string, int>{name, run};
        };
        const auto tagOf = [](const json& item) {
            const std::string tag = item.value("tag", std::string());
            if (tag.empty()) throw ParamError("a P&ID instrument or control valve has a 'tag' ('FT-101')");
            return tag;
        };
        for (const json& item : e.value("instruments", json::array())) {
            const std::string location0 = item.value("location", std::string("field"));
            if (item.contains("equipment")) {
                // On a piece of equipment, not a line.
                edits.instruments.push_back({tagOf(item), std::string(), 0, 0.5, location0, false, item["equipment"].get<std::string>()});
                continue;
            }
            const auto [route, run] = routeOf(item);
            const std::string location = item.value("location", std::string("field"));
            if (location != "field" && location != "panel" && location != "local" && location != "dcs") {
                throw ParamError("an instrument's location is field, panel, local or dcs");
            }
            edits.instruments.push_back({tagOf(item), route, run, item.value("at", 0.5), location, item.value("online", true)});
        }
        for (const json& item : e.value("control_valves", json::array())) {
            const auto [route, run] = routeOf(item);
            edits.valves.push_back({tagOf(item), route, run, item.value("at", 0.5), item.value("fail", std::string("FC")), item.value("onoff", false)});
        }
        for (const json& item : e.value("signals", json::array())) {
            const std::string kind = item.value("kind", std::string("electric"));
            if (kind != "electric" && kind != "pneumatic" && kind != "data") throw ParamError("a signal is electric, pneumatic or data");
            edits.links.push_back({item.value("from", std::string()), item.value("to", std::string()), kind});
        }
        for (const json& item : e.value("notes", json::array())) {
            edits.notes.push_back({item.value("sheet", 1), item.value("x", 40.0), item.value("y", 200.0), item.value("text", std::string())});
        }
        for (const json& item : e.value("moves", json::array())) {
            edits.moves.push_back({item.value("route", std::string()), item.value("dx", 0.0), item.value("dy", 0.0)});
        }
        if (e.contains("title_block")) {
            if (!e["title_block"].is_object()) throw ParamError("'title_block' is {company, drawnBy, checkedBy, approvedBy, date, revision, ...}");
            for (const auto& [key, value] : e["title_block"].items()) edits.titleBlock[key] = value.is_string() ? value.get<std::string>() : value.dump();
        }
        for (const json& item : e.value("equipment", json::array())) {
            core::piping::PidEquipmentStyle st;
            st.name = item.value("name", std::string());
            if (st.name.empty()) throw ParamError("each of the edits' equipment needs its 'name'");
            st.top = item.value("top", std::string("dished"));
            st.bottom = item.value("bottom", std::string("dished"));
            for (const std::string* head : {&st.top, &st.bottom}) {
                if (*head != "dished" && *head != "cone" && *head != "flat") throw ParamError("a head is dished, cone or flat");
            }
            st.insulated = item.value("insulated", false);
            st.sprayball = item.value("sprayball", false);
            st.manhole = item.value("manhole", false);
            st.jacket = item.value("jacket", false);
            st.agitators = std::clamp(item.value("agitators", 0), 0, 3);
            st.light = item.value("light", false);
            st.loadCells = item.value("loadCells", false);
            edits.styles.push_back(st);
        }
        return edits;
    }
    static json pidEditsJson(const core::piping::PidEdits& edits) {
        json out = {{"instruments", json::array()}, {"control_valves", json::array()}, {"signals", json::array()}, {"notes", json::array()},
                    {"moves", json::array()}, {"equipment", json::array()}, {"title_block", edits.titleBlock}};
        for (const auto& st : edits.styles) {
            out["equipment"].push_back({{"name", st.name}, {"top", st.top}, {"bottom", st.bottom}, {"insulated", st.insulated}, {"sprayball", st.sprayball},
                                        {"manhole", st.manhole}, {"jacket", st.jacket}, {"agitators", st.agitators}, {"light", st.light},
                                        {"loadCells", st.loadCells}});
        }
        for (const auto& i : edits.instruments) {
            out["instruments"].push_back({{"tag", i.tag}, {"function", core::piping::instrumentFunction(i.tag)}, {"route", i.route},
                                          {"run", i.run + 1}, {"at", i.at}, {"location", i.location}, {"online", i.online}});
            if (!i.equipment.empty()) out["instruments"].back()["equipment"] = i.equipment;
        }
        for (const auto& v : edits.valves) {
            out["control_valves"].push_back({{"tag", v.tag}, {"route", v.route}, {"run", v.run + 1}, {"at", v.at}, {"fail", v.fail}, {"onoff", v.onoff}});
        }
        for (const auto& g : edits.links) out["signals"].push_back({{"from", g.from}, {"to", g.to}, {"kind", g.kind}});
        for (const auto& n : edits.notes) out["notes"].push_back({{"sheet", n.sheet}, {"x", n.x}, {"y", n.y}, {"text", n.text}});
        for (const auto& m : edits.moves) out["moves"].push_back({{"route", m.route}, {"dx", m.dx}, {"dy", m.dy}});
        return out;
    }
    static json supportLoadsJson(const core::piping::PipeRoute& route, const core::piping::RoutePlan& plan) {
        json out = json::array();
        for (const auto& l : core::piping::routeSupportLoads(route, plan)) {
            json item = {{"mark", l.mark}, {"what", l.what}, {"run", l.run + 1}, {"point", l.point}, {"load", std::round(l.load)},
                         {"movement", std::round(l.movement * 10.0) / 10.0}, {"text", l.text}};
            if (!l.mount.empty()) item["mount"] = l.mount;
            if (l.spring.ok) {
                item["spring"] = {{"type", l.spring.type}, {"size", l.spring.size}, {"series", l.spring.series},
                                  {"rate", l.spring.rate}, {"hot", std::round(l.spring.hot)}, {"cold", std::round(l.spring.cold)},
                                  {"variability", std::round(l.spring.variability * 1000.0) / 10.0}, {"travel", l.spring.travel},
                                  {"count", l.count}, {"rod", l.rod}};
            }
            out.push_back(std::move(item));
        }
        return out;
    }
    static json routePlanJson(const core::piping::RoutePlan& plan) {
        json pieces = json::array();
        for (const auto& piece : plan.pieces) {
            const auto kind = std::find_if(core::piping::pipingKinds().begin(), core::piping::pipingKinds().end(),
                                            [&](const auto& e) { return e.kind == piece.kind; });
            json item = {{"kind", kind->id}, {"name", piece.name}, {"run", piece.run + 1}, {"placement", piece.placement.m}};
            if (piece.kind == core::piping::PipingKind::Pipe || piece.kind == core::piping::PipingKind::BentPipe) item["length"] = piece.length;
            if (piece.quantity != 1) item["quantity"] = piece.quantity;
            pieces.push_back(std::move(item));
        }
        json welds = json::array();
        for (const auto& weld : plan.welds) {
            welds.push_back({{"point", weld.point}, {"direction", weld.direction}, {"outside", weld.outside}, {"run", weld.run + 1}});
        }
        json bill = json::array();
        for (const auto& line : core::piping::routeBill(plan)) {
            json item = {{"name", line.name}, {"count", line.count}};
            if (line.length > 0.0) item["length"] = line.length;
            if (line.area > 0.0) item["area"] = line.area;
            bill.push_back(std::move(item));
        }
        json cuts = json::array();
        for (const auto& cut : core::piping::routeCuts(plan)) {
            cuts.push_back({{"pipe", cut.pipe}, {"length", cut.length}, {"count", cut.count}});
        }
        json bending = json::array();
        for (const auto& bend : core::piping::routeBends(plan)) {
            json steps = json::array();
            for (const auto& step : bend.table.steps) steps.push_back({{"feed", step.feed}, {"rotation", step.rotation}, {"angle", step.angle}});
            bending.push_back({{"name", bend.name}, {"radius", bend.radius}, {"developed", bend.table.developed}, {"steps", steps}});
        }
        return json{{"pieces", pieces}, {"welds", welds}, {"weldCount", plan.welds.size()}, {"problems", plan.problems},
                    {"pipeLength", plan.pipeLength}, {"bill", bill}, {"cuts", cuts}, {"bending", bending}};
    }

    static core::piping::FlowInput flowInputFrom(const json& args) {
        core::piping::FlowInput in;
        in.fluid = args.value("fluid", std::string("water"));
        const auto& fluids = core::piping::flowFluids();
        if (std::find(fluids.begin(), fluids.end(), in.fluid) == fluids.end()) throw ParamError("'fluid' is water, air, steam, oil, oil-return or oil-suction");
        in.temperature = args.value("temperature", in.fluid == "steam" ? 0.0 : in.fluid.rfind("oil", 0) == 0 ? 40.0 : 20.0);
        in.pressure = args.value("pressure", in.fluid == "steam" ? 6.0 : 1.0);
        in.volumeFlow = args.value("flow", 0.0);
        in.massFlow = args.value("mass_flow", 0.0);
        if (!(in.volumeFlow > 0.0) && !(in.massFlow > 0.0)) throw ParamError("Give 'flow' (m³/h) or 'mass_flow' (kg/h)");
        in.length = args.value("length", 0.0);
        in.k = args.value("k", 0.0);
        return in;
    }
    static json flowJson(const core::piping::FlowResult& r) {
        return {{"density", r.state.density}, {"viscosity", r.state.viscosity}, {"temperature", r.state.temperature},
                {"velocity", r.velocity}, {"reynolds", r.reynolds}, {"friction", r.friction}, {"regime", r.regime},
                {"pressureDropPipe", r.pressureDropPipe}, {"pressureDropFittings", r.pressureDropFittings},
                {"pressureDrop", r.pressureDrop}, {"pressureDropBar", r.pressureDrop / 1e5}, {"perHundred", r.perHundred},
                {"velocityLimit", r.velocityLimit}, {"notes", r.notes}};
    }
    // A nozzle of the assembly by its reference ("P-101/N2" - the start of its name will do).
    std::optional<io::AssemblyNozzle> nozzleNamed(const std::string& ref) const {
        for (const io::AssemblyNozzle& n : io::assemblyNozzles(document)) {
            if (n.ref() == ref || (ref.find('/') != std::string::npos && n.component == ref.substr(0, ref.find('/')) &&
                                   n.name.rfind(ref.substr(ref.find('/') + 1), 0) == 0)) {
                return n;
            }
        }
        return std::nullopt;
    }
    static double outsideOf(const std::string& size) {
        for (const char* standard : {"en10220", "asme-b36.10", "en10255", "en1057", "en12201"}) {
            if (const auto pipe = core::piping::findPipeSize(standard, size)) return pipe->outside;
        }
        return std::max(20.0, std::atof(size.c_str() + (size.rfind("DN", 0) == 0 ? 2 : 0)) * 1.1);
    }
    // The way a run finds itself: around the assembly's components (but the route 'except' being laid
    // again), over its racks' beams where it can.
    core::piping::AutoRouteResult findWay(core::piping::AutoRouteRequest request, const std::string& except, const std::string& supports) {
        const geom::AssemblyResult built = assemblyBuilder.build(document);
        request.obstacles = geom::routeObstacles(document, built, except);
        for (const core::piping::PipeRack& rack : io::racksOf(document)) {
            for (const auto& c : core::piping::rackCorridors(rack, request.outside, supports == "shoe" ? 100.0 : 0.0)) request.corridors.push_back(c);
        }
        return core::piping::autoRoute(request);
    }
    core::piping::PipeRoute routeFrom(const json& args) {
        core::piping::PipeRoute route;
        if (args.contains("name") && args["name"].is_string()) route.name = args["name"].get<std::string>();
        if (args.contains("spec") && args["spec"].is_object()) {
            for (const auto& [key, value] : args["spec"].items()) {
                route.spec[key] = value.is_string() ? value.get<std::string>() : value.dump();
            }
        }
        if (!args.contains("runs") || !args["runs"].is_array() || args["runs"].empty()) {
            throw ParamError("'runs' is an array of runs, each {points: [[x, y, z], ...], size?, start?, end?}");
        }
        for (const json& item : args["runs"]) {
            core::piping::PipeRun run;
            bool item_auto_done = false;
            if (!item.is_object()) throw ParamError("each run is an object: {points: [[x, y, z], ...], ...}");
            const bool onNozzles = item.contains("start_nozzle") || item.contains("end_nozzle");
            if (!onNozzles && (!item.contains("points") || !item["points"].is_array())) {
                throw ParamError("each run has 'points': [[x, y, z], ...]");
            }
            for (const json& p : item.value("points", json::array())) {
                if (!p.is_array() || p.size() != 3) throw ParamError("a point is [x, y, z]");
                run.points.push_back({p[0].get<double>(), p[1].get<double>(), p[2].get<double>()});
            }
            if (item.contains("size") && item["size"].is_string()) run.size = item["size"].get<std::string>();
            if (item.contains("valves") && item["valves"].is_object()) {
                run.valves.assign(run.points.size(), std::string());
                for (const auto& [key, value] : item["valves"].items()) {
                    const int i = std::atoi(key.c_str());
                    const std::string type = value.get<std::string>();
                    const auto& types = core::piping::valveTypes();
                    if (i < 0 || i >= static_cast<int>(run.points.size()) || std::find(types.begin(), types.end(), type) == types.end()) {
                        throw ParamError("'valves' is {point index: gate, globe, ball, butterfly, check, strainer or flowmeter}");
                    }
                    run.valves[static_cast<std::size_t>(i)] = type;
                }
            }
            if (item.contains("instruments") && item["instruments"].is_object()) {
                run.instruments.assign(run.points.size(), std::string());
                for (const auto& [key, value] : item["instruments"].items()) {
                    const int i = std::atoi(key.c_str());
                    const std::string type = value.get<std::string>();
                    if (i < 0 || i >= static_cast<int>(run.points.size()) || (type != "thermometer" && type != "gauge")) {
                        throw ParamError("'instruments' is {point index: thermometer or gauge}");
                    }
                    run.instruments[static_cast<std::size_t>(i)] = type;
                }
            }
            if (item.contains("fixings") && item["fixings"].is_object()) {
                run.fixings.assign(run.points.size(), std::string());
                for (const auto& [key, value] : item["fixings"].items()) {
                    const int i = std::atoi(key.c_str());
                    const std::string type = value.get<std::string>();
                    if (i < 0 || i >= static_cast<int>(run.points.size()) || (type != "anchor" && type != "guide" && type != "compensator")) {
                        throw ParamError("'fixings' is {point index: anchor, guide or compensator}");
                    }
                    run.fixings[static_cast<std::size_t>(i)] = type;
                }
            }
            if (item.contains("field_welds") && item["field_welds"].is_array()) {
                run.fieldWelds.assign(run.points.size(), false);
                for (const auto& index : item["field_welds"]) {
                    const int i = index.get<int>();
                    if (i < 0 || i >= static_cast<int>(run.points.size())) throw ParamError("'field_welds' are indices of the run's points");
                    run.fieldWelds[static_cast<std::size_t>(i)] = true;
                }
            }
            if (item.contains("flanges") && item["flanges"].is_array()) {
                run.flanges.assign(run.points.size(), false);
                for (const json& index : item["flanges"]) {
                    const int i = index.get<int>();
                    if (i < 0 || i >= static_cast<int>(run.points.size())) throw ParamError("'flanges' are indices of the run's points");
                    run.flanges[static_cast<std::size_t>(i)] = true;
                }
            }
            for (const char* end : {"start", "end"}) {
                if (!item.contains(end)) continue;
                const std::string value = item[end].get<std::string>();
                if (value != "open" && value != "flange" && value != "cap" && value != "nozzle") {
                    throw ParamError("a run's start and end are open, flange, cap or nozzle");
                }
                const bool onNozzle = item.contains(std::string(end) == "start" ? "start_nozzle" : "end_nozzle");
                if (!onNozzle) (std::string(end) == "start" ? run.start : run.finish) = value;
            }
            // Found by itself: from the start (a nozzle or the first point) to the end (a nozzle or the
            // last point), around what stands in the way.
            if (item.value("auto", false)) {
                core::piping::AutoRouteRequest request;
                std::string size = run.size;
                bool fromNozzle = false, toNozzle = false;
                if (item.contains("start_nozzle")) {
                    const auto n = nozzleNamed(item["start_nozzle"].get<std::string>());
                    if (!n) throw ParamError("no nozzle '" + item["start_nozzle"].get<std::string>() + "' in the assembly (see nozzles)");
                    request.from = n->point;
                    request.fromDirection = n->direction;
                    if (size.empty()) size = n->size;
                    fromNozzle = true;
                } else if (!run.points.empty()) {
                    request.from = run.points.front();
                } else {
                    throw ParamError("an automatic run starts at a 'start_nozzle' or its first point");
                }
                if (item.contains("end_nozzle")) {
                    const auto n = nozzleNamed(item["end_nozzle"].get<std::string>());
                    if (!n) throw ParamError("no nozzle '" + item["end_nozzle"].get<std::string>() + "' in the assembly (see nozzles)");
                    request.to = n->point;
                    request.toDirection = n->direction;
                    if (size.empty()) size = n->size;
                    toNozzle = true;
                } else if (run.points.size() >= (fromNozzle ? 1u : 2u)) {
                    request.to = run.points.back();
                } else {
                    throw ParamError("an automatic run ends at an 'end_nozzle' or its last point");
                }
                if (size.empty() && route.spec.count("size")) size = route.spec.at("size");
                if (size.empty()) size = "DN100";
                request.outside = outsideOf(size);
                if (route.spec.count("insulationThickness") && route.spec.count("insulation") && route.spec.at("insulation") != "none") {
                    const std::string& t = route.spec.at("insulationThickness");
                    request.outside += 2.0 * (t == "auto" || t.empty() ? 50.0 : std::max(0.0, std::atof(t.c_str())));
                }
                request.clearance = item.value("clearance", 50.0);
                const auto way = findWay(request, route.name, route.spec.count("supports") ? route.spec.at("supports") : std::string());
                if (way.points.empty()) throw ToolError("No route found: " + way.problem);
                run.points = way.points;
                // Marks by index make no sense on points found anew.
                run.flanges.clear();
                run.valves.clear();
                run.fieldWelds.clear();
                run.fixings.clear();
                run.instruments.clear();
                if (fromNozzle) run.start = "nozzle";
                if (toNozzle) run.finish = "nozzle";
                if (run.size.empty() && (fromNozzle || toNozzle)) run.size = size;
                item_auto_done = true;
            }
            // On an equipment's nozzle: the run starts (ends) at its flange's face and leaves along
            // its axis, as far as the next point lies along it (300 mm at least); its size the nozzle's.
            for (const char* end : {"start_nozzle", "end_nozzle"}) {
                if (!item.contains(end) || item_auto_done) continue;
                const std::string ref = item[end].get<std::string>();
                const std::optional<io::AssemblyNozzle> found = nozzleNamed(ref);
                if (!found) throw ParamError(std::string("no nozzle '") + ref + "' in the assembly (see nozzles)");
                const bool atStart = std::string(end) == "start_nozzle";
                const auto& f = found->point;
                const auto& d = found->direction;
                double reach = 300.0;
                if (!run.points.empty()) {
                    const auto& next = atStart ? run.points.front() : run.points.back();
                    reach = std::max(reach, (next[0] - f[0]) * d[0] + (next[1] - f[1]) * d[1] + (next[2] - f[2]) * d[2]);
                }
                const std::array<double, 3> axis = {f[0] + d[0] * reach, f[1] + d[1] * reach, f[2] + d[2] * reach};
                std::vector<std::array<double, 3>> add = {f};
                const bool onAxis = !run.points.empty() && [&] {
                    const auto& next = atStart ? run.points.front() : run.points.back();
                    return std::hypot(next[0] - axis[0], next[1] - axis[1], next[2] - axis[2]) < 0.5;
                }();
                if (!onAxis) add.push_back(axis);
                // The marks given by the points' indices move with them.
                const auto shift = [&](auto& marks) {
                    if (marks.empty()) return;
                    using Mark = typename std::decay_t<decltype(marks)>::value_type;
                    marks.insert(atStart ? marks.begin() : marks.end(), add.size(), Mark{});
                };
                shift(run.flanges);
                shift(run.valves);
                shift(run.fieldWelds);
                shift(run.fixings);
                shift(run.instruments);
                if (atStart) {
                    run.points.insert(run.points.begin(), add.begin(), add.end());
                    run.start = "nozzle";
                } else {
                    run.points.insert(run.points.end(), add.rbegin(), add.rend());
                    run.finish = "nozzle";
                }
                if (run.size.empty()) run.size = found->size;
                else if (run.size != found->size) {
                    throw ParamError("the nozzle " + found->ref() + " is " + found->size + ", the run " + run.size +
                                     ": end the run on it in its size (a run in another size goes on through a reducer)");
                }
            }
            if (run.points.size() < 2) throw ParamError("a run has two points at least");
            route.runs.push_back(std::move(run));
        }
        return route;
    }

    void registerPipingTools() {
        add("piping_list",
            "The piping parts made to the standards (pipes; butt-welding elbows, tees, reducers, caps and stub ends "
            "by ASME B16.9, MSS SP-43 and EN 10253): without 'kind' the kinds; with "
            "'kind' its fields in order - standard, size, wall, ends, length... - each with its options and the "
            "value chosen. 'choice' {field: value} sets fields; a later field's options follow from the earlier "
            "ones, so ask again after changing one.",
            objectSchema({{"kind", {{"type", "string"}}}, {"choice", {{"type", "object"}}}}, {}), [](const json& args) {
                if (!args.contains("kind")) {
                    json kinds = json::array();
                    for (const auto& entry : core::piping::pipingKinds()) {
                        kinds.push_back({{"kind", entry.id}, {"name", entry.name}});
                    }
                    return json{{"kinds", kinds}};
                }
                const auto* entry = core::piping::findPipingKind(args["kind"].get<std::string>());
                if (entry == nullptr) {
                    throw ParamError("Unknown 'kind'; piping_list names them");
                }
                const auto fields = core::piping::pipingFields(entry->kind, choiceFrom(args));
                core::piping::PipingChoice full;
                for (const auto& field : fields) full[field.id] = field.value;
                json ports = json::array();
                for (const auto& port : core::piping::pipingPorts(entry->kind, full)) {
                    ports.push_back({{"point", port.point}, {"direction", port.direction}, {"outside", port.outside},
                                     {"wall", port.wall}, {"size", port.size}});
                }
                return json{{"kind", entry->id},
                            {"fields", fieldsJson(fields)},
                            {"designation", core::piping::pipingDesignation(entry->kind, full)},
                            {"ports", ports}};
            });
        add("nozzles",
            "The nozzles of the equipment in the open assembly (pumps, vessels, tanks, heat exchangers, compressors "
            "from the Toolbox, or any part with 'Nozzle <n>' properties): where each flange face is, which way it "
            "looks, its size and rating, and its reference '<component>/<nozzle>' for a pipe_route run's "
            "'start_nozzle' or 'end_nozzle'.",
            objectSchema({}, {}),
            [this](const json&) {
                if (document.type() != DocumentType::Assembly) throw ToolError("The open document is not an assembly");
                json list = json::array();
                for (const io::AssemblyNozzle& n : io::assemblyNozzles(document)) {
                    list.push_back({{"ref", n.ref()}, {"component", n.component}, {"nozzle", n.name}, {"size", n.size},
                                    {"rating", n.rating}, {"point", n.point}, {"direction", n.direction}});
                }
                return json{{"nozzles", list}};
            });
        add("auto_route",
            "Finds a pipe's way in the open assembly along X, Y and Z from 'from_nozzle' (or the point 'from') to "
            "'to_nozzle' (or 'to'): off a nozzle's face along its axis, around every component's box the pipe's outside "
            "and 'clearance' (mm, 50) away, over the pipe racks' beams where it can (half the cost), each bend charged "
            "10 D. 'size' (DN or NPS; the nozzle's), 'supports' shoe lifts it 100 mm on the racks, 'except' a route "
            "not to go round (being laid again). Returns the points, its length and bends; a pipe_route run with "
            "\"auto\": true does the same.",
            objectSchema({{"from_nozzle", {{"type", "string"}}},
                          {"to_nozzle", {{"type", "string"}}},
                          {"from", {{"type", "array"}}},
                          {"to", {{"type", "array"}}},
                          {"size", {{"type", "string"}}},
                          {"clearance", {{"type", "number"}}},
                          {"supports", {{"type", "string"}}},
                          {"except", {{"type", "string"}}}},
                         {}),
            [this](const json& args) {
                if (document.type() != DocumentType::Assembly) throw ToolError("The open document is not an assembly");
                core::piping::AutoRouteRequest request;
                std::string size = args.value("size", std::string());
                const auto end = [&](const char* nozzle, const char* point, std::array<double, 3>& at, std::array<double, 3>& dir) {
                    if (args.contains(nozzle)) {
                        const auto n = nozzleNamed(args[nozzle].get<std::string>());
                        if (!n) throw ParamError(std::string("no nozzle '") + args[nozzle].get<std::string>() + "' in the assembly (see nozzles)");
                        at = n->point;
                        dir = n->direction;
                        if (size.empty()) size = n->size;
                    } else if (args.contains(point) && args[point].is_array() && args[point].size() == 3) {
                        at = {args[point][0].get<double>(), args[point][1].get<double>(), args[point][2].get<double>()};
                    } else {
                        throw ParamError(std::string("give '") + nozzle + "' or '" + point + "'");
                    }
                };
                end("from_nozzle", "from", request.from, request.fromDirection);
                end("to_nozzle", "to", request.to, request.toDirection);
                if (size.empty()) size = "DN100";
                request.outside = outsideOf(size);
                request.clearance = args.value("clearance", 50.0);
                const auto way = findWay(request, args.value("except", std::string()), args.value("supports", std::string()));
                if (way.points.empty()) throw ToolError("No route found: " + way.problem);
                return json{{"points", way.points}, {"length", way.length}, {"bends", way.bends}, {"size", size}};
            });
        add("pid_edits",
            "What has been added to the open assembly's P&ID by hand (route_pid's 'edits'): instruments with what their "
            "ISA letters say, control valves, signal lines, notes and moved lines.",
            objectSchema({}, {}),
            [this](const json&) {
                const auto kept = document.properties().find(core::piping::kPidProperty);
                return pidEditsJson(kept == document.properties().end() ? core::piping::PidEdits{}
                                                                         : core::piping::pidEditsFromText(kept->second));
            });
        add("nozzle_loads",
            "The loads the open assembly's pipe routes put on its equipment's nozzles: the weight on each held end and, "
            "warmed up, the thermal force and moment of its first leg (guided cantilever), summed over the routes on it; "
            "world axes and the equipment's (a pump's X its shaft, Y across, Z up), N and N m. A pump's nozzle is checked "
            "against API 610 table 5 ('factor' 2: annex F, with the maker agreeing); others are for their maker to check.",
            objectSchema({{"factor", {{"type", "number"}}}}, {}),
            [this](const json& args) {
                if (document.type() != DocumentType::Assembly) throw ToolError("The open document is not an assembly");
                json list = json::array();
                for (const io::NozzleLoadReport& r : io::nozzleLoads(document, args.value("factor", 1.0))) {
                    const auto round1 = [](const std::array<double, 3>& v, double k) {
                        return json::array({std::round(v[0] * k) / k, std::round(v[1] * k) / k, std::round(v[2] * k) / k});
                    };
                    json item = {{"ref", r.nozzle.ref()}, {"equipment", r.nozzle.equipment}, {"size", r.nozzle.size}, {"routes", r.routes},
                                 {"force", round1(r.force, 1.0)}, {"moment", round1(r.moment, 10.0)},
                                 {"local_force", round1(r.localForce, 1.0)}, {"local_moment", round1(r.localMoment, 10.0)}, {"text", r.text}};
                    if (r.check.known) {
                        item["api610"] = {{"position", r.position}, {"ratio", std::round(r.check.ratio * 1000.0) / 1000.0},
                                          {"worst", r.check.worst}, {"ok", r.check.ok}};
                    }
                    list.push_back(std::move(item));
                }
                return json{{"nozzles", list}};
            });
        add("route_test",
            "The hydrostatic pressure test of a route in the open assembly ('name'): its test pressure (EN 13480-5 9.3.2 "
            "or ASME B31.3 345.4.2 by its class, from the design pressure or else the flange rating), the water it takes, "
            "its vents and drains, the ends to blind off, the supports' load full of water, springs locked, the hold time.",
            objectSchema({{"name", {{"type", "string"}}}}, {"name"}),
            [this](const json& args) {
                const std::string name = args["name"].get<std::string>();
                for (const auto& route : io::routesOf(document)) {
                    if (route.name != name) continue;
                    const auto t = core::piping::routePressureTest(route, core::piping::planRoute(route));
                    return json{{"design", t.design}, {"test", t.test}, {"basis", t.basis}, {"volume", std::round(t.volume)},
                                {"water", std::round(t.water)}, {"vents", t.vents}, {"drains", t.drains}, {"lines", t.lines}};
                }
                throw ToolError("No route '" + name + "' in the assembly");
            });
        add("route_fem",
            "Finite element analysis of a route in the open assembly ('name') to EN 13480-3 or ASME B31.3 (by its class): "
            "the route as a 3D frame of pipe beams with flexible elbows (k = 1.65/h) and stress factors at elbows and tees, "
            "its supports (shoe and clamp hold up, guide across, U-bolt both, anchor all), springs (rigid for weight, by "
            "their rate for heat), nozzles and flanged ends held. Weight with contents, insulation, valves and flanges, the "
            "pressure, heating from 20 C to its operating temperature. Each node's displacements (mm), sustained and "
            "expansion stress with their limits (MPa) and stress factor; each restraint's loads on the pipe (N, N m) for "
            "weight and operating, shoes that lift off; a summary. 'nodes': false leaves the node list out.",
            objectSchema({{"name", {{"type", "string"}}}, {"nodes", {{"type", "boolean"}}}}, {"name"}),
            [this](const json& args) {
                const std::string name = args["name"].get<std::string>();
                for (const auto& route : io::routesOf(document)) {
                    if (route.name != name) continue;
                    const auto fem = core::piping::routeFem(route, core::piping::planRoute(route));
                    const auto r1 = [](double v) { return std::round(v * 10.0) / 10.0; };
                    const auto v3 = [&](const std::array<double, 3>& v) { return json::array({r1(v[0]), r1(v[1]), r1(v[2])}); };
                    json result = {{"ok", fem.ok}, {"lines", fem.lines}, {"elements", fem.elementCount},
                                   {"sustained_ratio", std::round(fem.sustainedRatio * 1000.0) / 1000.0}, {"sustained_at", fem.sustainedAt},
                                   {"expansion_ratio", std::round(fem.expansionRatio * 1000.0) / 1000.0}, {"expansion_at", fem.expansionAt}};
                    json restraints = json::array();
                    for (const auto& r : fem.restraints) {
                        restraints.push_back({{"mark", r.mark}, {"what", r.what}, {"point", v3(r.point)}, {"weight", v3(r.weight)},
                                              {"operating", v3(r.operating)}, {"moment_weight", v3(r.momentWeight)},
                                              {"moment_operating", v3(r.momentOperating)}, {"lifts_off", r.liftsOff}});
                    }
                    result["restraints"] = restraints;
                    if (!args.contains("nodes") || args["nodes"].get<bool>()) {
                        json nodes = json::array();
                        for (const auto& n : fem.nodes) {
                            nodes.push_back({{"label", n.label}, {"run", n.run}, {"point", v3(n.point)}, {"weight", v3(n.weight)},
                                             {"thermal", v3(n.thermal)}, {"sustained", r1(n.sustained)}, {"sustained_allowed", r1(n.sustainedAllowed)},
                                             {"expansion", r1(n.expansion)}, {"expansion_allowed", r1(n.expansionAllowed)}, {"sif", std::round(n.sif * 100.0) / 100.0}});
                        }
                        result["nodes"] = nodes;
                    }
                    return result;
                }
                throw ToolError("No route '" + name + "' in the assembly");
            });
        add("cable_schedule",
            "The cable schedule of the open assembly, led over its cable trays (tray routes). 'cables' (each "
            "{tag, from, to, type, diameter mm, mass kg/m}; from and to a component's name or \"x y z\" mm) replaces the "
            "schedule kept in the assembly (undoable); without it the kept one is used. Each cable joins the trays at "
            "their nearest point to its ends and takes the shortest way over them; its length is the trays' plus the "
            "drops to its ends plus 'reserve' (m, 1 by default) at each end, plus 5 %, in whole metres. Each stretch of "
            "tray's cables, fill (of width x (height - 5)) against 40 % and load. 'path' (*.xlsx) writes the schedule "
            "and the fill.",
            objectSchema({{"cables", {{"type", "array"}}}, {"reserve", {{"type", "number"}}}, {"path", {{"type", "string"}}}}, {}),
            [this](const json& args) {
                if (document.type() != core::DocumentType::Assembly) throw ToolError("Open an assembly first");
                if (args.contains("cables")) {
                    std::vector<core::piping::CableEntry> list;
                    for (const auto& c : args["cables"]) {
                        core::piping::CableEntry e;
                        e.tag = c.value("tag", std::string());
                        e.from = c.value("from", std::string());
                        e.to = c.value("to", std::string());
                        e.type = c.value("type", std::string());
                        e.diameter = c.value("diameter", 0.0);
                        e.mass = c.value("mass", 0.0);
                        if (e.tag.empty()) throw ParamError("Each cable needs a 'tag'");
                        list.push_back(e);
                    }
                    auto properties = document.properties();
                    if (list.empty()) properties.erase(io::kCablesProperty);
                    else properties[io::kCablesProperty] = core::piping::cablesToText(list);
                    history.execute(document, std::make_unique<core::SetRouteCommand>(document.components(), document.mates(), properties,
                                                                                     "Cable schedule"));
                }
                const auto routing = io::routeAssemblyCables(document, args.value("reserve", 1.0));
                json cables = json::array();
                for (const auto& c : routing.cables) {
                    json way = json::array();
                    for (const int st : c.stretches) way.push_back(routing.stretches[static_cast<std::size_t>(st)].label());
                    json item = {{"tag", c.cable.tag}, {"ok", c.ok}, {"length", c.length}, {"tray", std::round(c.tray * 10.0) / 10.0},
                                 {"drops", std::round(c.drops * 10.0) / 10.0}, {"way", way}};
                    if (!c.ok) item["problem"] = c.problem;
                    cables.push_back(item);
                }
                json fills = json::array();
                for (const auto& f : routing.fills) {
                    fills.push_back({{"tray", routing.stretches[static_cast<std::size_t>(f.stretch)].label()}, {"cables", f.tags},
                                     {"fill", std::round(f.fill * 10.0) / 10.0}, {"load", std::round(f.mass * 10.0) / 10.0}, {"ok", f.ok}});
                }
                json result = {{"ok", routing.ok}, {"total", routing.total}, {"lines", routing.lines}, {"cables", cables}, {"fills", fills}};
                if (args.contains("path")) {
                    std::string error;
                    if (!io::writeXlsx(args["path"].get<std::string>(), io::cableSheets(routing), error)) throw ToolError(error);
                    result["path"] = args["path"];
                }
                return result;
            });
        add("route_weld_log",
            "The weld log of a route in the open assembly ('name'): each butt and fillet weld with its spool, outside and "
            "thickness, inch-dia, what it joins, material and ISO/TR 15608 group, process (ISO 4063), a WPS number, the "
            "testing (VT 100 %, RT/UT on the share the class's 'ndt' or the code gives: EN 13480-5 by the PED category, "
            "ASME B31.3 5 % random) and post-weld heat treatment; the line's category and its inch-dia. 'path' (*.xlsx) "
            "writes it with columns for the welder, the date and the results.",
            objectSchema({{"name", {{"type", "string"}}}, {"path", {{"type", "string"}}}}, {"name"}),
            [this](const json& args) {
                const std::string name = args["name"].get<std::string>();
                for (const auto& route : io::routesOf(document)) {
                    if (route.name != name) continue;
                    const auto log = core::piping::routeWeldLog(route, core::piping::planRoute(route));
                    json welds = json::array();
                    for (const auto& w : log.welds) {
                        welds.push_back({{"weld", w.number}, {"spool", w.spool}, {"type", w.type}, {"field", w.field}, {"outside", w.outside},
                                         {"thickness", w.thickness}, {"inch_dia", w.inchDia}, {"joins", w.joins}, {"material", w.material},
                                         {"group", w.group}, {"process", w.process}, {"wps", w.wps}, {"testing", w.testing},
                                         {"volumetric", w.volumetric}, {"pwht", w.pwht}});
                    }
                    json result = {{"category", log.category}, {"share", log.share}, {"inch_dia", std::round(log.inchDia * 10.0) / 10.0}, {"welds", welds}};
                    if (args.contains("path")) {
                        std::string error;
                        if (!io::writeXlsx(args["path"].get<std::string>(), {io::weldLogSheet(name, log)}, error)) throw ToolError(error);
                        result["path"] = args["path"];
                    }
                    return result;
                }
                throw ToolError("No route '" + name + "' in the assembly");
            });
        add("route_mto",
            "The material take-off of the open assembly's pipe routes ('names', all when left out): each item with its "
            "count, pipe length and cladding area, and its mass from its parts (kg). 'path' (*.xlsx) writes it, with the "
            "weld log of each route on a sheet of its own.",
            objectSchema({{"names", {{"type", "array"}, {"items", {{"type", "string"}}}}}, {"path", {{"type", "string"}}}}, {}),
            [this](const json& args) {
                if (document.type() != DocumentType::Assembly) throw ToolError("The open document is not an assembly");
                std::vector<core::piping::PipeRoute> routes;
                for (const auto& route : io::routesOf(document)) {
                    bool wanted = !args.contains("names");
                    for (const auto& n : args.value("names", json::array())) wanted = wanted || n.get<std::string>() == route.name;
                    if (wanted) routes.push_back(route);
                }
                if (routes.empty()) throw ToolError("No such pipe routes in the assembly");
                const auto lines = geom::materialTakeOff(document, assemblyBuilder.build(document), routes);
                json items = json::array();
                double total = 0.0;
                for (const auto& l : lines) {
                    items.push_back({{"route", l.route}, {"item", l.item}, {"count", l.count}, {"length", l.length}, {"area", l.area},
                                     {"mass", std::round(l.mass * 10.0) / 10.0}});
                    total += l.mass;
                }
                json result = {{"items", items}, {"mass", std::round(total * 10.0) / 10.0}};
                if (args.contains("path")) {
                    std::vector<io::XlsxSheet> sheets = {io::takeOffSheet(lines)};
                    for (const auto& route : routes) {
                        sheets.push_back(io::weldLogSheet(route.name, core::piping::routeWeldLog(route, core::piping::planRoute(route))));
                    }
                    std::string error;
                    if (!io::writeXlsx(args["path"].get<std::string>(), sheets, error)) throw ToolError(error);
                    result["path"] = args["path"];
                }
                return result;
            });
        add("auto_route_many",
            "Finds and lays several pipe routes in the open assembly at once: 'lines' [{name, from_nozzle or from, "
            "to_nozzle or to, size (else the nozzle's), spec}] - the biggest first, each one then in the way of the "
            "ones after it, so they go side by side over the racks and never through each other; around the other "
            "components with 'clearance' (mm, 50). Each is laid as pipe_route lays it ('folder' for the parts) unless "
            "'lay' is false; returns each one's points, length and bends.",
            objectSchema({{"lines", {{"type", "array"}, {"items", {{"type", "object"}}}}},
                          {"clearance", {{"type", "number"}}},
                          {"lay", {{"type", "boolean"}}},
                          {"folder", {{"type", "string"}}}},
                         {"lines"}),
            [this](const json& args) {
                if (document.type() != DocumentType::Assembly) throw ToolError("The open document is not an assembly");
                const json& lines = args["lines"];
                if (!lines.is_array() || lines.empty()) throw ParamError("'lines' lists the routes to find");
                std::vector<core::piping::AutoRouteRequest> requests;
                std::vector<std::string> names, sizes, starts, ends;
                for (const json& line : lines) {
                    core::piping::AutoRouteRequest request;
                    std::string size = line.value("size", std::string());
                    std::string start = "open", end = "open";
                    const auto at = [&](const char* nozzle, const char* point, std::array<double, 3>& p, std::array<double, 3>& d, std::string& kind) {
                        if (line.contains(nozzle)) {
                            const auto n = nozzleNamed(line[nozzle].get<std::string>());
                            if (!n) throw ParamError(std::string("no nozzle '") + line[nozzle].get<std::string>() + "' in the assembly (see nozzles)");
                            p = n->point;
                            d = n->direction;
                            kind = "nozzle";
                            if (size.empty()) size = n->size;
                        } else if (line.contains(point) && line[point].is_array() && line[point].size() == 3) {
                            p = {line[point][0].get<double>(), line[point][1].get<double>(), line[point][2].get<double>()};
                        } else {
                            throw ParamError(std::string("each line has '") + nozzle + "' or '" + point + "'");
                        }
                    };
                    at("from_nozzle", "from", request.from, request.fromDirection, start);
                    at("to_nozzle", "to", request.to, request.toDirection, end);
                    if (size.empty()) size = line.contains("spec") && line["spec"].contains("size") ? line["spec"]["size"].get<std::string>() : "DN100";
                    request.outside = outsideOf(size);
                    request.clearance = args.value("clearance", 50.0);
                    requests.push_back(request);
                    names.push_back(line.value("name", "L-" + std::to_string(names.size() + 1)));
                    sizes.push_back(size);
                    starts.push_back(start);
                    ends.push_back(end);
                }
                // The obstacles once (not the routes being laid again), the racks' corridors for each size.
                const geom::AssemblyResult built = assemblyBuilder.build(document);
                const auto obstacles = geom::routeObstacles(document, built, names);
                const auto racks = io::racksOf(document);
                for (std::size_t i = 0; i < requests.size(); ++i) {
                    requests[i].obstacles = obstacles;
                    const json spec = lines[i].value("spec", json::object());
                    const bool shoes = spec.contains("supports") && spec["supports"] == "shoe";
                    for (const auto& rack : racks) {
                        for (const auto& c : core::piping::rackCorridors(rack, requests[i].outside, shoes ? 100.0 : 0.0)) requests[i].corridors.push_back(c);
                    }
                }
                const auto ways = core::piping::autoRouteMany(requests);
                json out = json::array();
                for (std::size_t i = 0; i < ways.size(); ++i) {
                    json item = {{"name", names[i]}, {"size", sizes[i]}, {"points", ways[i].points}, {"length", std::round(ways[i].length)},
                                 {"bends", ways[i].bends}};
                    if (ways[i].points.empty()) item["problem"] = ways[i].problem;
                    out.push_back(item);
                }
                if (args.value("lay", true)) {
                    for (std::size_t i = 0; i < ways.size(); ++i) {
                        if (ways[i].points.empty()) continue;
                        json run = {{"points", ways[i].points}, {"size", sizes[i]}, {"start", starts[i]}, {"end", ends[i]}};
                        json call = {{"name", names[i]}, {"runs", json::array({run})}, {"spec", lines[i].value("spec", json::object())}};
                        if (args.contains("folder")) call["folder"] = args["folder"];
                        const json laid = tools.at("pipe_route").call(call);
                        out[i]["problems"] = laid.value("problems", json::array());
                    }
                }
                return json{{"routes", out}};
            });
        add("piping_part",
            "Discards the current document and starts a piping part made to its standard, built from ordinary "
            "features: 'kind' and 'choice' {field: value} as piping_list gives them (fields left out take their "
            "usual value). Save it with save_document to use it in an assembly.",
            objectSchema({{"kind", {{"type", "string"}}}, {"choice", {{"type", "object"}}}}, {"kind"}),
            [this](const json& args) {
                const auto* entry = core::piping::findPipingKind(args["kind"].get<std::string>());
                if (entry == nullptr) {
                    throw ParamError("Unknown 'kind'; piping_list names them");
                }
                const auto chosen = core::piping::completeChoice(entry->kind, choiceFrom(args));
                std::string error;
                auto part = core::piping::pipingPart(entry->kind, chosen, &error);
                if (!part) {
                    throw ToolError("The part cannot be made: " + error);
                }
                document = std::move(*part);
                history.clear();
                shape = {};
                json choice = json::object();
                for (const auto& [key, value] : chosen) choice[key] = value;
                json out{{"document", documentJson()}, {"model", modelJson()}, {"choice", choice}};
                const auto checks = core::piping::accessChecks(entry->kind, chosen);
                if (!checks.empty()) out["checks"] = checks;
                // A platform's way up: make it with piping_part and add it with add_component at this
                // placement (the platform's own coordinates; multiply by the platform's placement).
                if (const auto companion = core::piping::accessCompanion(entry->kind, chosen)) {
                    json c = json::object();
                    for (const auto& [key, value] : companion->choice) c[key] = value;
                    std::string id;
                    for (const auto& k : core::piping::pipingKinds()) {
                        if (k.kind == companion->kind) id = k.id;
                    }
                    out["companion"] = {{"kind", id}, {"choice", c}, {"placement", companion->placement.m}};
                }
                return out;
            });
        add("route_fields",
            "The pipe class of a pipe route, field by field as piping_list gives them: fitting standard, size, wall, "
            "elbow radius, welding ends, and the flanges' type, pressure and facing. 'choice' sets fields.",
            objectSchema({{"choice", {{"type", "object"}}}}, {}),
            [](const json& args) { return json{{"fields", fieldsJson(core::piping::routeFields(choiceFrom(args)))}}; });
        add("pipe_route",
            "Lays a pipe route in the open assembly: each run a polyline through 'points' (mm) - pipes cut to length, "
            "an elbow at every bend (any angle, cut from an elbow), a tee where a run starts on a straight of an "
            "earlier one (square to it; a smaller 'size' makes it a reducing tee), a reducer where a run goes on "
            "straight from the open end of an earlier one in another 'size', a flanged joint (two flanges, a gasket, "
            "the studs) at each point listed in the run's 'flanges' (indices of its points, on a straight), a valve "
            "between flanges at each point of 'valves' ({index: gate, globe, ball, butterfly, check, strainer, flowmeter}), a weld made "
            "on site at each point of 'field_welds' (the spools part there), an anchor, a guide or an axial expansion joint at "
            "each point of 'fixings' ({index: anchor, guide, compensator}), a thermometer or a pressure gauge on a "
            "thredolet at each point of 'instruments' ({index: thermometer, gauge}; a magnetic flowmeter is a valve type), and at "
            "its 'start' and 'end' a flange, a cap or nothing ('open'). A run's 'start_nozzle' / 'end_nozzle' "
            "('<component>/<nozzle>', see nozzles) starts (ends) it on an equipment's nozzle: at its face, along its axis, "
            "its size the nozzle's, a flange, a gasket and the studs on it. A run with \"auto\": true finds its own points "
            "between its start (nozzle or first point) and end (nozzle or last point), as auto_route does. 'spec' is the pipe class (route_fields); its 'supports' "
            "(clamp, shoe, ubolt) lays supports at most 'supportSpan' apart (auto: ASME B31.1) on the pipe between the fittings. "
            "Every part is saved once "
            "into 'folder' and placed as a component named '<name>: <part>'; laying a route of the same 'name' "
            "again replaces it, and its definition is kept in the assembly. Returns the pieces, welds, parts list, "
            "cut list and what could not be made. 'plan_only' only works it out. Undoable.",
            objectSchema({{"name", {{"type", "string"}}},
                          {"spec", {{"type", "object"}}},
                          {"runs", {{"type", "array"}}},
                          {"folder", {{"type", "string"}}},
                          {"plan_only", {{"type", "boolean"}}}},
                         {"runs"}),
            [this](const json& args) {
                const core::piping::PipeRoute route = routeFrom(args);
                if (args.value("plan_only", false)) {
                    return routePlanJson(core::piping::planRoute(route));
                }
                if (document.type() != DocumentType::Assembly) {
                    throw ToolError("The open document is not an assembly; use new_assembly");
                }
                if (!args.contains("folder") || !args["folder"].is_string()) {
                    throw ParamError("'folder' is where the route's parts are saved");
                }
                std::string error;
                auto made = io::makeRoute(document, route, args["folder"].get<std::string>(), error);
                if (!made) {
                    throw ToolError("The route cannot be made: " + error);
                }
                for (auto& component : made->components) {
                    if (component.id == 0) component.fixed = true;
                }
                if (!history.execute(document, std::make_unique<core::SetRouteCommand>(made->components, made->mates,
                                                                                     made->properties, "Pipe route " + route.name))) {
                    throw ToolError("The route could not be placed");
                }
                json result = routePlanJson(made->plan);
                result["partsSaved"] = made->parts;
                result["model"] = modelJson();
                return result;
            });
        add("pipe_routes",
            "The pipe routes kept in the open assembly: each with its definition (name, spec, runs) and, worked "
            "out again, its parts list, cut list, welds and problems.",
            objectSchema({}, {}), [this](const json&) {
                json routes = json::array();
                for (const auto& route : io::routesOf(document)) {
                    json runs = json::array();
                    for (const auto& run : route.runs) {
                        json flanges = json::array();
                        for (std::size_t i = 0; i < run.points.size(); ++i) {
                            if (run.flangedAt(i)) flanges.push_back(i);
                        }
                        json valves = json::object();
                        for (std::size_t i = 0; i < run.points.size(); ++i) {
                            if (!run.valveAt(i).empty()) valves[std::to_string(i)] = run.valveAt(i);
                        }
                        json fieldWelds = json::array();
                        for (std::size_t i = 0; i < run.points.size(); ++i) {
                            if (run.fieldWeldAt(i)) fieldWelds.push_back(i);
                        }
                        json fixings = json::object();
                        for (std::size_t i = 0; i < run.points.size(); ++i) {
                            if (!run.fixingAt(i).empty()) fixings[std::to_string(i)] = run.fixingAt(i);
                        }
                        json instruments = json::object();
                        for (std::size_t i = 0; i < run.points.size(); ++i) {
                            if (!run.instrumentAt(i).empty()) instruments[std::to_string(i)] = run.instrumentAt(i);
                        }
                        runs.push_back({{"points", run.points}, {"size", run.size}, {"start", run.start}, {"end", run.finish},
                                        {"flanges", flanges}, {"valves", valves}, {"field_welds", fieldWelds}, {"fixings", fixings},
                                        {"instruments", instruments}});
                    }
                    json spec = json::object();
                    for (const auto& [key, value] : route.spec) spec[key] = value;
                    json item = routePlanJson(core::piping::planRoute(route));
                    item["name"] = route.name;
                    item["spec"] = spec;
                    item["runs"] = runs;
                    item.erase("pieces");
                    routes.push_back(std::move(item));
                }
                return json{{"routes", routes}};
            });
        add("route_isometric",
            "The isometric drawing of a pipe route (ISO 6412-2 single lines, not to scale): one A3 sheet with the "
            "pipes, flanges and caps, the welds numbered, every straight dimensioned between its bends and branches, "
            "each piece's item number, the ends' coordinates, the parts list and the cut list. The route is 'name' "
            "kept in the open assembly, or given as pipe_route takes it ('runs', 'spec'). Saved to 'path' "
            "(*.ctrl3ddrw); 'open' makes it the open document (to export it with export_drawing). With 'spools' the "
            "spool drawings instead: the route, the weld list (shop or field, BW or FW, the pieces each joins) and a sheet "
            "for each spool (welded in the shop, parted at bolted joints and field welds) with its parts and cut list.",
            objectSchema({{"name", {{"type", "string"}}},
                          {"runs", {{"type", "array"}}},
                          {"spec", {{"type", "object"}}},
                          {"path", {{"type", "string"}}},
                          {"spools", {{"type", "boolean"}}},
                          {"open", {{"type", "boolean"}}}},
                         {"path"}),
            [this](const json& args) {
                core::piping::PipeRoute route;
                if (args.contains("runs")) {
                    route = routeFrom(args);
                } else {
                    const std::string name = args.value("name", std::string());
                    bool found = false;
                    for (const auto& kept : io::routesOf(document)) {
                        if (kept.name == name) {
                            route = kept;
                            found = true;
                        }
                    }
                    if (!found) throw ToolError("No route '" + name + "' in the open document; pipe_routes lists them");
                }
                const bool spools = args.value("spools", false);
                Document drawing = spools ? core::piping::routeSpoolDrawing(route, "Spools " + route.name)
                                          : core::piping::routeIsometric(route, "Isometric " + route.name);
                std::string error;
                if (!io::save(drawing, args["path"].get<std::string>(), error)) {
                    throw ToolError("The drawing could not be saved: " + error);
                }
                const core::piping::RoutePlan plan = core::piping::planRoute(route);
                json result = {{"path", args["path"]}, {"welds", plan.welds.size()}, {"items", core::piping::routeBill(plan).size()},
                               {"problems", plan.problems}, {"sheets", drawing.drawing().sheets.size()}};
                if (spools) {
                    json list = json::array();
                    for (const auto& spool : core::piping::routeSpools(route, plan)) {
                        json pieces = json::array();
                        for (const std::size_t i : spool.pieces) pieces.push_back(plan.pieces[i].name);
                        list.push_back({{"name", spool.name}, {"pieces", pieces}, {"welds", spool.welds.size()}});
                    }
                    json welds = json::array();
                    for (const auto& w : core::piping::routeWeldList(route, plan)) {
                        welds.push_back({{"weld", w.number}, {"spool", w.spool}, {"field", w.field}, {"type", w.type},
                                         {"outside", w.outside}, {"joins", w.joins}});
                    }
                    result["spools"] = list;
                    result["weldList"] = welds;
                }
                if (args.value("open", false)) {
                    document = std::move(drawing);
                    history.clear();
                    shape = {};
                }
                return result;
            });
        add("pipe_flow",
            "Flow through a pipe (Darcy-Weisbach, Colebrook): 'fluid' water (0 - 100 °C), air or steam (saturated at the "
            "pressure, 1 - 40 bar abs; hotter: superheated), or hydraulic oil HLP 46 in a pressure line ('oil', 5 m/s usual), "
            "return line ('oil-return', 3 m/s) or suction line ('oil-suction', 1.2 m/s), -20 - 120 °C (40 by default); a "
            "hydraulic tube by standard en10305-4, 'temperature' °C, 'pressure' bar absolute, 'flow' m³/h or "
            "'mass_flow' kg/h, the pipe by 'standard' and 'size' (its usual wall, or 'wall') or 'inside' mm, 'length' m, "
            "the fittings' summed 'k', 'roughness' mm (else by the standard). Returns the density, viscosity, velocity, "
            "Reynolds number, friction factor, pressure drop (Pa and bar) and notes; and 'sizes': every size of the "
            "standard with its velocity and loss per 100 m, the smallest within the usual velocity marked.",
            objectSchema({{"fluid", {{"type", "string"}}},
                          {"temperature", {{"type", "number"}}},
                          {"pressure", {{"type", "number"}}},
                          {"flow", {{"type", "number"}}},
                          {"mass_flow", {{"type", "number"}}},
                          {"standard", {{"type", "string"}}},
                          {"size", {{"type", "string"}}},
                          {"wall", {{"type", "string"}}},
                          {"inside", {{"type", "number"}}},
                          {"length", {{"type", "number"}}},
                          {"k", {{"type", "number"}}},
                          {"roughness", {{"type", "number"}}}},
                         {}),
            [](const json& args) {
                core::piping::FlowInput in = flowInputFrom(args);
                const std::string standard = args.value("standard", std::string("en10220"));
                in.roughness = args.value("roughness", core::piping::pipeRoughness(standard));
                if (args.contains("inside")) {
                    in.inside = args["inside"].get<double>();
                } else if (args.contains("size")) {
                    const auto size = core::piping::findPipeSize(standard, args["size"].get<std::string>());
                    if (!size) throw ParamError("No size " + args["size"].get<std::string>() + " in " + standard);
                    const auto walls = core::piping::pipeWalls(standard, size->name);
                    double wall = walls.empty() ? 0.0 : walls.front().thickness;
                    for (const auto& w : walls) {
                        if (w.name == args.value("wall", std::string())) wall = w.thickness;
                    }
                    in.inside = size->outside - 2.0 * wall;
                }
                json result = json::object();
                if (in.inside > 0.0) result = flowJson(core::piping::pipeFlow(in));
                json sizes = json::array();
                for (const auto& f : core::piping::flowBySize(in, standard)) {
                    sizes.push_back({{"size", f.size}, {"inside", f.inside}, {"velocity", f.velocity}, {"perHundred", f.perHundred},
                                     {"withinLimit", f.withinLimit}, {"chosen", f.chosen}});
                }
                result["sizes"] = sizes;
                return result;
            });
        add("pump_point",
            "A pump on a pipe or a route: its curve from 'pump' {shutoff_head, rated_flow, rated_head, max_flow, max_head, "
            "npsh_required} (m, m³/h), the system's head (the 'static_head' m to lift plus the losses at each flow; the pipe as "
            "pipe_flow takes it or the route 'name' / 'runs' and 'spec', its main run), the fluid as pipe_flow; 'suction' "
            "{pressure bar abs, static_head m, loss m at the rated flow}. Returns the operating point (flow, head), NPSH "
            "available and required (water), notes, and both curves sampled.",
            objectSchema({{"fluid", {{"type", "string"}}},
                          {"temperature", {{"type", "number"}}},
                          {"pressure", {{"type", "number"}}},
                          {"standard", {{"type", "string"}}},
                          {"size", {{"type", "string"}}},
                          {"inside", {{"type", "number"}}},
                          {"length", {{"type", "number"}}},
                          {"k", {{"type", "number"}}},
                          {"name", {{"type", "string"}}},
                          {"runs", {{"type", "array"}}},
                          {"spec", {{"type", "object"}}},
                          {"static_head", {{"type", "number"}}},
                          {"pump", {{"type", "object"}}},
                          {"suction", {{"type", "object"}}}},
                         {"pump"}),
            [this](const json& args) {
                json withFlow = args;
                withFlow["flow"] = 1.0;  // the flow is what is looked for
                core::piping::FlowInput in = flowInputFrom(withFlow);
                const std::string standard = args.value("standard", std::string("en10220"));
                in.roughness = core::piping::pipeRoughness(standard);
                if (args.contains("inside")) {
                    in.inside = args["inside"].get<double>();
                } else if (args.contains("size")) {
                    const auto size = core::piping::findPipeSize(standard, args["size"].get<std::string>());
                    if (!size) throw ParamError("No size " + args["size"].get<std::string>() + " in " + standard);
                    const auto walls = core::piping::pipeWalls(standard, size->name);
                    in.inside = size->outside - 2.0 * (walls.empty() ? 0.0 : walls.front().thickness);
                }
                const json& p = args["pump"];
                core::piping::PumpCurve pump;
                pump.shutoffHead = p.value("shutoff_head", 0.0);
                pump.ratedFlow = p.value("rated_flow", 0.0);
                pump.ratedHead = p.value("rated_head", 0.0);
                pump.maxFlow = p.value("max_flow", 0.0);
                pump.maxHead = p.value("max_head", 0.0);
                pump.npshRequired = p.value("npsh_required", 0.0);
                if (!(pump.ratedFlow > 0.0) || !(pump.maxFlow > pump.ratedFlow) || !(pump.shutoffHead > 0.0)) {
                    throw ParamError("'pump' needs shutoff_head, rated_flow, rated_head, max_flow (over rated_flow) and max_head");
                }
                core::piping::PumpSuction suction;
                if (args.contains("suction")) {
                    suction.pressure = args["suction"].value("pressure", suction.pressure);
                    suction.staticHead = args["suction"].value("static_head", 0.0);
                    suction.loss = args["suction"].value("loss", 0.0);
                }
                const double staticHead = args.value("static_head", 0.0);
                std::function<double(double)> system;
                core::piping::PipeRoute route;
                bool onRoute = false;
                if (args.contains("runs")) {
                    route = routeFrom(args);
                    onRoute = true;
                } else if (args.contains("name")) {
                    for (const auto& kept : io::routesOf(document)) {
                        if (kept.name == args["name"].get<std::string>()) {
                            route = kept;
                            onRoute = true;
                        }
                    }
                    if (!onRoute) throw ToolError("No route '" + args["name"].get<std::string>() + "' in the open document");
                }
                if (onRoute) {
                    system = [&](double q) { return core::piping::routeSystemHead(route, in, q, staticHead); };
                } else {
                    if (!(in.inside > 0.0)) throw ParamError("Give the pipe ('size' or 'inside') or a route");
                    system = [&](double q) { return core::piping::pipeSystemHead(in, q, staticHead); };
                }
                const auto point = core::piping::pumpPoint(pump, system, core::piping::fluidState(in.fluid, in.temperature, in.pressure), suction);
                json curves = json::array();
                for (const auto& c : point.curves) curves.push_back({{"flow", c[0]}, {"pump", c[1]}, {"system", c[2]}});
                return json{{"found", point.found}, {"flow", point.flow}, {"head", point.head}, {"npshAvailable", point.npshAvailable},
                            {"npshRequired", point.npshRequired}, {"notes", point.notes}, {"curves", curves}};
            });
        add("route_flow",
            "The flow through a pipe route: each run's length along its centre line, its fittings' and valves' K "
            "(elbows by angle and radius, tees, reducers, valves by type, a branch's tee 1.0), velocity and pressure "
            "drop for the flow (pipe_flow's fluid, temperature, pressure, flow or mass_flow; 'run_flows' "
            "{run index: flow} for a run's own). The route is 'name' in the open assembly or given ('runs', 'spec').",
            objectSchema({{"name", {{"type", "string"}}},
                          {"runs", {{"type", "array"}}},
                          {"spec", {{"type", "object"}}},
                          {"fluid", {{"type", "string"}}},
                          {"temperature", {{"type", "number"}}},
                          {"pressure", {{"type", "number"}}},
                          {"flow", {{"type", "number"}}},
                          {"mass_flow", {{"type", "number"}}},
                          {"run_flows", {{"type", "object"}}}},
                         {}),
            [this](const json& args) {
                core::piping::PipeRoute route;
                if (args.contains("runs")) {
                    route = routeFrom(args);
                } else {
                    const std::string name = args.value("name", std::string());
                    bool found = false;
                    for (const auto& kept : io::routesOf(document)) {
                        if (kept.name == name) {
                            route = kept;
                            found = true;
                        }
                    }
                    if (!found) throw ToolError("No route '" + name + "' in the open document; pipe_routes lists them");
                }
                std::map<int, double> own;
                if (args.contains("run_flows") && args["run_flows"].is_object()) {
                    for (const auto& [key, value] : args["run_flows"].items()) own[std::atoi(key.c_str())] = value.get<double>();
                }
                json runs = json::array();
                double total = 0.0;
                for (const auto& run : core::piping::routeFlow(route, flowInputFrom(args), own)) {
                    json item = flowJson(run.result);
                    item["run"] = run.run;
                    item["length"] = run.length;
                    item["k"] = run.k;
                    runs.push_back(item);
                    if (run.run == 0) total = run.result.pressureDrop;
                }
                return json{{"runs", runs}, {"mainRunPressureDrop", total}, {"problems", core::piping::planRoute(route).problems}};
            });
        add("route_expansion",
            "Thermal expansion of a pipe route from 10 °C to its class's operating 'temperature' (route_fields): between "
            "its fixed points (anchors, flanged ends) each straight's growth, the side leg it needs (guided cantilever, "
            "L = sqrt(3 E D dL / S)) and whether it has one, straights with nothing to give, expansion joints' travel, "
            "free ends. The route is 'name' in the open assembly or given ('runs', 'spec').",
            objectSchema({{"name", {{"type", "string"}}}, {"runs", {{"type", "array"}}}, {"spec", {{"type", "object"}}}}, {}),
            [this](const json& args) {
                core::piping::PipeRoute route;
                if (args.contains("runs")) {
                    route = routeFrom(args);
                } else {
                    const std::string name = args.value("name", std::string());
                    bool found = false;
                    for (const auto& kept : io::routesOf(document)) {
                        if (kept.name == name) {
                            route = kept;
                            found = true;
                        }
                    }
                    if (!found) throw ToolError("No route '" + name + "' in the open document; pipe_routes lists them");
                }
                const auto e = core::piping::routeExpansion(route);
                json checks = json::array();
                for (const auto& c : e.checks) {
                    checks.push_back({{"run", c.run + 1}, {"what", c.what}, {"from", c.from}, {"to", c.to}, {"length", c.length},
                                      {"growth", c.growth}, {"needed", c.needed}, {"ok", c.ok}, {"text", c.text}});
                }
                return json{{"temperature", e.temperature}, {"alpha", e.alpha}, {"checks", checks}};
            });
        add("route_check",
            "Checks a pipe route laid in the open assembly: its components that run into other components (other "
            "routes' too), straights not falling by the class's 'slope', high points without a vent and low points "
            "without a drain, and with a 'designPressure' in its class the wall each pipe size needs (EN 13480-3 or "
            "ASME B31.3) and the flanges' rating. Returns 'clashes' (the route's component and what it hits), "
            "'warnings', 'walls' (size, wall, required mm, stress MPa, suggested wall, ok, text) and 'supports': each "
            "support's and held end's hot load (N) and vertical movement warming up (mm, up +), and the spring it has "
            "(variable: size, series, rate, cold and hot load, variability; constant: size, travel), as the spring "
            "hanger schedule lists them; and 'stress' (a steel line's basic check, EN 13480-3 12.3 or ASME B31.3: "
            "sustained pressure and weight on the worst span and every one over, expansion of each leg by the "
            "guided cantilever; MPa against the allowable).",
            objectSchema({{"name", {{"type", "string"}}}}, {"name"}), [this](const json& args) {
                if (document.type() != DocumentType::Assembly) throw ToolError("A route is checked in an assembly");
                const std::string name = args["name"].get<std::string>();
                core::piping::PipeRoute route;
                bool found = false;
                for (const auto& kept : io::routesOf(document)) {
                    if (kept.name == name) {
                        route = kept;
                        found = true;
                    }
                }
                if (!found) throw ToolError("No route '" + name + "' in the open document; pipe_routes lists them");
                for (const auto& rack : io::racksOf(document)) {
                    for (const auto& bearer : core::piping::rackBearers(rack)) route.bearers.push_back(bearer);
                }
                const std::string prefix = name + ": ";
                const auto ours = [&](core::ComponentId id) {
                    const core::Component* c = document.findComponent(id);
                    return c != nullptr && c->name.rfind(prefix, 0) == 0;
                };
                const geom::AssemblyResult built = assemblyBuilder.build(document);
                geom::CollisionChecker checker;
                json clashes = json::array();
                for (const geom::CollisionPair& pair : checker.check(built.mesh, built.parts, document.components(), document.components(), {}, {})) {
                    if (ours(pair.a) == ours(pair.b)) continue;  // within the route, or none of it
                    const core::ComponentId mine = ours(pair.a) ? pair.a : pair.b, other = ours(pair.a) ? pair.b : pair.a;
                    clashes.push_back({{"component", document.findComponent(mine)->name},
                                       {"hits", document.findComponent(other) ? document.findComponent(other)->name : std::string()},
                                       {"a", mine}, {"b", other}});
                }
                json walls = json::array();
                const core::piping::RoutePlan plan = core::piping::planRoute(route);
                for (const auto& w : core::piping::routeWallChecks(route, plan)) {
                    walls.push_back({{"size", w.size}, {"wall", w.wallName}, {"required", w.required}, {"stress", w.stress},
                                     {"suggested", w.suggested}, {"ok", w.ok}, {"text", w.text}});
                }
                json stress = json::array();
                for (const auto& c : core::piping::routeStressChecks(route, plan)) {
                    stress.push_back({{"run", c.run + 1}, {"kind", c.kind}, {"where", c.where}, {"stress", std::round(c.stress * 10.0) / 10.0},
                                      {"allowed", std::round(c.allowed * 10.0) / 10.0}, {"sif", c.sif}, {"ok", c.ok}, {"text", c.text}});
                }
                return json{{"clashes", clashes}, {"warnings", core::piping::routeWarnings(route)}, {"walls", walls},
                            {"supports", supportLoadsJson(route, plan)}, {"stress", stress}};
            });
        add("export_pcf",
            "Writes a pipe route as a Piping Component File (PCF) to 'path': for Isogen and other isometric tools, "
            "stress programs and benders. Each piece with its end points (east X, north -Z, up Y, mm), centre and "
            "branch points, bends with angle and radius, SKEYs. The route is 'name' in the open assembly or given.",
            objectSchema({{"name", {{"type", "string"}}}, {"runs", {{"type", "array"}}}, {"spec", {{"type", "object"}}}, {"path", {{"type", "string"}}}},
                         {"path"}),
            [this](const json& args) {
                core::piping::PipeRoute route;
                if (args.contains("runs")) {
                    route = routeFrom(args);
                } else {
                    const std::string name = args.value("name", std::string());
                    bool found = false;
                    for (const auto& kept : io::routesOf(document)) {
                        if (kept.name == name) {
                            route = kept;
                            found = true;
                        }
                    }
                    if (!found) throw ToolError("No route '" + name + "' in the open document; pipe_routes lists them");
                }
                const std::string text = core::piping::routePcf(route);
                std::ofstream file(args["path"].get<std::string>(), std::ios::binary);
                if (!file) throw ToolError("Cannot write " + args["path"].get<std::string>());
                file << text;
                return json{{"path", args["path"]}, {"lines", std::count(text.begin(), text.end(), '\n')}};
            });
        add("route_line_list", "The line list of the open assembly's pipe routes: each line with its sizes, class, medium, pressure, "
            "temperature, insulation, pipe length and welds.",
            objectSchema(), [this](const json&) {
                json rows = json::array();
                for (const auto& row : core::piping::lineList(io::routesOf(document))) {
                    rows.push_back({{"line", row.line}, {"sizes", row.sizes}, {"class", row.pipeClass}, {"medium", row.medium},
                                    {"pressure", row.pressure}, {"temperature", row.temperature}, {"insulation", row.insulation},
                                    {"pipeLength", row.pipeLength}, {"welds", row.welds}, {"problems", row.problems}});
                }
                return json{{"lines", rows}};
            });
        add("route_pid",
            "The P&ID of the open assembly's pipe routes (or those named in 'names'): each route a line schematic, not to "
            "scale, with ISO 10628-2 symbols - valves, instruments in ISO 14617 / ISA-5.1 bubbles tagged TI / PI / FE from "
            "101, reducers, expansion joints, vents and drains in their order along the pipe, the line labels "
            "(size-line-class, -I insulated), flow arrows, the equipment the lines end at (a component, not a route's or a "
            "rack's, whose box holds a run's open end: pump, vessel, heat exchanger, compressor, filter by its name; listed "
            "in 'equipment'), a legend - and a sheet with the line list. What is added by hand is kept in the assembly "
            "and drawn every time: 'edits' {instruments: [{tag 'FT-101', route, run (1-based), at (0-1 along the run), "
            "location field|panel|local|dcs, online (on the line, else a controller off it)}], control_valves: [{tag "
            "'FV-101', route, run, at, fail FC|FO|FL}], signals: [{from, to (tags), kind electric|pneumatic|data}] (the "
            "control loops), notes: [{sheet, x, y (mm), text}], moves: [{route, dx, dy (mm)}]} replaces them (undoable); "
            "pid_edits reads them. Saved to 'path' (*.ctrl3ddrw); 'open' makes it the open document (to export it with "
            "export_drawing). 'layout': lines (default: each route on its own, line by line) or plant (the whole plant on one "
            "sheet as seen from above, the lines joined at the equipment where it stands; an instrument may sit on a piece of "
            "equipment: {tag, equipment: name}; a control valve with onoff: true is an on/off valve with a piston actuator; "
            "a route's spec 'service' names what it carries on its connectors and label, its 'pidLine': dashed draws it dashed; "
            "a connector whose service names a tanker is drawn as a road tanker with its hose; edits 'equipment': [{name, top, bottom "
            "(dished|cone|flat), insulated, sprayball, manhole, jacket, agitators 0-3, light, loadCells}] says how each piece is drawn; "
            "edits 'title_block' {company, drawnBy, checkedBy, approvedBy, date, revision} fills every sheet's title block).",
            objectSchema({{"layout", {{"type", "string"}}}, {"names", {{"type", "array"}, {"items", {{"type", "string"}}}}},
                          {"path", {{"type", "string"}}},
                          {"title", {{"type", "string"}}},
                          {"edits", {{"type", "object"}}},
                          {"open", {{"type", "boolean"}}}},
                         {"path"}),
            [this](const json& args) {
                std::vector<core::piping::PipeRoute> routes;
                const auto all = io::routesOf(document);
                if (args.contains("names")) {
                    for (const auto& name : args["names"]) {
                        const auto found = std::find_if(all.begin(), all.end(), [&](const auto& r) { return r.name == name.get<std::string>(); });
                        if (found == all.end()) throw ToolError("No route '" + name.get<std::string>() + "' in the open document; pipe_routes lists them");
                        routes.push_back(*found);
                    }
                } else {
                    routes = all;
                }
                if (routes.empty()) throw ToolError("The open document has no pipe routes");
                // The equipment the lines end at, from the assembly's other components.
                const auto equipment = geom::pidEquipment(document, assemblyBuilder.build(document), routes);
                if (args.contains("edits")) {
                    const core::piping::PidEdits edits = pidEditsFrom(args["edits"], all);
                    auto properties = document.properties();
                    if (edits.empty()) properties.erase(core::piping::kPidProperty);
                    else properties[core::piping::kPidProperty] = core::piping::pidEditsText(edits);
                    history.execute(document, std::make_unique<core::SetPropertiesCommand>(std::move(properties)));
                }
                const auto kept = document.properties().find(core::piping::kPidProperty);
                const core::piping::PidEdits edits =
                    kept == document.properties().end() ? core::piping::PidEdits{} : core::piping::pidEditsFromText(kept->second);
                const std::string layout = args.value("layout", std::string("lines"));
                if (layout != "lines" && layout != "plant") throw ParamError("'layout' is lines or plant");
                Document drawing = layout == "plant" ? core::piping::plantPid(routes, args.value("title", std::string("P&ID")), equipment, edits)
                                                     : core::piping::routesPid(routes, args.value("title", std::string("P&ID")), equipment, edits);
                std::string error;
                if (!io::save(drawing, args["path"].get<std::string>(), error)) throw ToolError("The drawing could not be saved: " + error);
                json found = json::array();
                for (const auto& e : equipment) found.push_back({{"name", e.name}, {"kind", e.kind}, {"route", e.route}, {"run", e.run}, {"atStart", e.atStart}});
                json result = {{"path", args["path"]}, {"routes", routes.size()}, {"sheets", drawing.drawing().sheets.size()}, {"equipment", found},
                               {"edits", pidEditsJson(edits)}};
                if (args.value("open", false)) {
                    document = std::move(drawing);
                    history.clear();
                    shape = {};
                }
                return result;
            });
        add("rack_fields", "The fields of a pipe rack (profile HEA / HEB / IPE, column and cross beam sizes, longitudinal "
            "beams, width, height, levels, level spacing, the most a bay may be, bracing, base plates) with what 'spec' sets.",
            objectSchema({{"spec", {{"type", "object"}}}}), [this](const json& args) {
                core::piping::PipingChoice spec;
                if (args.contains("spec") && args["spec"].is_object()) {
                    for (const auto& [key, value] : args["spec"].items()) spec[key] = value.is_string() ? value.get<std::string>() : value.dump();
                }
                json fields = json::array();
                for (const auto& f : core::piping::rackFields(spec)) {
                    fields.push_back({{"id", f.id}, {"label", f.label}, {"options", f.options}, {"value", f.value}, {"number", f.number}, {"unit", f.unit}});
                }
                return json{{"fields", fields}};
            });
        add("pipe_rack",
            "Lays a pipe rack in the open assembly: portal frames of HEA / HEB / IPE along the level line from 'start' to "
            "'end' (the feet of the columns, mm), bays no longer than spec 'bay', cross beams on one to three levels (the "
            "highest's top at 'height'), longitudinal beams, X bracing of L 60 x 6 in the end bays and base plates (rack_fields "
            "lists the spec). With 'under_routes' (true for all routes, or their names) instead of start and end, it goes under "
            "the routes' level straights: as long and wide as they lie, its top 'shoe' mm (100) under the lowest pipe, its feet "
            "at 'ground' (0). Its parts are saved into 'folder', its members named '<name>: <part>'; laying one of the same "
            "'name' replaces it. The routes whose class lays supports are laid again: a shoe on each rack beam they "
            "cross, as high as the gap ('relaid' names them). Undoable.",
            objectSchema({{"name", {{"type", "string"}}},
                          {"spec", {{"type", "object"}}},
                          {"start", {{"type", "array"}}},
                          {"end", {{"type", "array"}}},
                          {"under_routes", {}},
                          {"ground", {{"type", "number"}}},
                          {"shoe", {{"type", "number"}}},
                          {"folder", {{"type", "string"}}}},
                         {"folder"}),
            [this](const json& args) {
                if (document.type() != DocumentType::Assembly) throw ToolError("The open document is not an assembly; use new_assembly");
                core::piping::PipeRack rack;
                rack.name = args.value("name", std::string("Rack1"));
                if (args.contains("spec") && args["spec"].is_object()) {
                    for (const auto& [key, value] : args["spec"].items()) rack.spec[key] = value.is_string() ? value.get<std::string>() : value.dump();
                }
                const auto point = [](const json& p) {
                    if (!p.is_array() || p.size() != 3) throw ParamError("a point is [x, y, z]");
                    return std::array<double, 3>{p[0].get<double>(), p[1].get<double>(), p[2].get<double>()};
                };
                if (args.contains("under_routes") && !(args["under_routes"].is_boolean() && !args["under_routes"].get<bool>())) {
                    std::vector<core::piping::PipeRoute> routes;
                    for (const auto& route : io::routesOf(document)) {
                        bool wanted = !args["under_routes"].is_array();
                        if (args["under_routes"].is_array()) {
                            for (const auto& name : args["under_routes"]) wanted = wanted || name == route.name;
                        }
                        if (wanted) routes.push_back(route);
                    }
                    if (routes.empty()) throw ToolError("The open assembly has no such pipe routes");
                    core::piping::PipingChoice spec = rack.spec;
                    if (args.contains("shoe")) spec["shoe"] = std::to_string(args["shoe"].get<double>());
                    std::string why;
                    auto under = core::piping::rackUnder(routes, spec, args.value("ground", 0.0), &why);
                    if (!under) throw ToolError("No rack fits under the routes: " + why);
                    under->name = rack.name;
                    rack = *under;
                } else {
                    if (!args.contains("start") || !args.contains("end")) throw ParamError("give 'start' and 'end', or 'under_routes'");
                    rack.start = point(args["start"]);
                    rack.end = point(args["end"]);
                }
                std::string error;
                auto made = io::makeRack(document, rack, args["folder"].get<std::string>(), error);
                if (!made) throw ToolError("The rack cannot be made: " + error);
                if (!history.execute(document, std::make_unique<core::SetRouteCommand>(made->components, made->mates, made->properties,
                                                                                     "Pipe rack " + rack.name))) {
                    throw ToolError("The rack could not be placed");
                }
                json spec = json::object();
                for (const auto& f : core::piping::rackFields(rack.spec)) spec[f.id] = f.value;
                json bill = json::array();
                for (const auto& line : core::piping::routeBill(made->plan)) bill.push_back({{"name", line.name}, {"count", line.count}});
                return json{{"name", rack.name},
                            {"start", rack.start},
                            {"end", rack.end},
                            {"spec", spec},
                            {"members", made->plan.pieces.size()},
                            {"relaid", made->relaid},
                            {"bill", bill},
                            {"partsSaved", made->parts},
                            {"model", modelJson()}};
            });
        add("panel_layout",
            "Lays out an electrical panel in the open assembly: an enclosure ('enclosure': mounting wall|floor, width, height, "
            "depth from the standard sizes, door none|closed; piping_fields kind panel_enclosure) with its mounting plate, "
            "slotted wiring ducts up its sides and above and below each DIN rail TS 35, and the 'devices' ([{tag, device, count, "
            "modules, product}], device from piping_fields kind panel_device: mcb_1p..mcb_4p, rcd_2p, rcd_4p, rcbo, spd, "
            "switch_3p, contactor, motor_cb, relay, psu, plc, inovaea, module, terminal, terminal_n, terminal_pe, end_stop) along "
            "the rails in their order, terminals from the bottom rail up, 'reserve' (0.2) of each rail left free. 'at' [x, y, z] "
            "places its back's lower left corner. Its parts are saved into 'folder', named '<name>: <part>' (devices "
            "'<name>: <tag> <part>'); laying one of the same 'name' replaces it. 'plan32' (a path) writes its devices and parts "
            "for plan32 as JSON. 'wires' ([{from, to, section (mm², 1.5), color (BK)}], ends '<tag>:<terminal>': odd terminals at a "
            "device's top, even at its bottom; a terminal block's 1 its upper clamp, 2 its lower) are laid through the ducts: "
            "each numbered, its ducts, its length cut; each duct's fill (70 % at most, else a warning). 'plan_only' lays nothing "
            "and says where each device goes. Undoable.",
            objectSchema({{"name", {{"type", "string"}}},
                          {"enclosure", {{"type", "object"}}},
                          {"devices", {{"type", "array"}}},
                          {"wires", {{"type", "array"}}},
                          {"reserve", {{"type", "number"}}},
                          {"at", {{"type", "array"}}},
                          {"folder", {{"type", "string"}}},
                          {"plan32", {{"type", "string"}}},
                          {"plan_only", {{"type", "boolean"}}}},
                         {"devices"}),
            [this](const json& args) {
                core::piping::PanelSpec panel;
                panel.name = args.value("name", std::string("Panel1"));
                if (args.contains("enclosure") && args["enclosure"].is_object()) {
                    for (const auto& [key, value] : args["enclosure"].items()) panel.enclosure[key] = value.is_string() ? value.get<std::string>() : value.dump();
                }
                panel.reserve = args.value("reserve", 0.2);
                if (args.contains("at")) {
                    const json& p = args["at"];
                    if (!p.is_array() || p.size() != 3) throw ParamError("'at' is [x, y, z]");
                    panel.at = {p[0].get<double>(), p[1].get<double>(), p[2].get<double>()};
                }
                const auto ids = core::piping::panelDeviceIds();
                for (const json& item : args["devices"]) {
                    core::piping::PanelDeviceEntry entry;
                    entry.tag = item.value("tag", std::string());
                    entry.count = std::max(1, item.value("count", 1));
                    const std::string device = item.value("device", std::string());
                    if (std::find(ids.begin(), ids.end(), device) == ids.end()) throw ParamError("no panel device '" + device + "'");
                    entry.device["device"] = device;
                    if (item.contains("modules")) entry.device["modules"] = item["modules"].is_string() ? item["modules"].get<std::string>() : item["modules"].dump();
                    if (item.contains("product")) entry.device["product"] = item["product"].get<std::string>();
                    panel.devices.push_back(entry);
                }
                for (const json& item : args.value("wires", json::array())) {
                    core::piping::PanelWire wire;
                    wire.from = item.value("from", std::string());
                    wire.to = item.value("to", std::string());
                    if (item.contains("section")) wire.section = item["section"].is_string() ? item["section"].get<std::string>() : item["section"].dump();
                    wire.color = item.value("color", std::string("BK"));
                    if (wire.from.empty() || wire.to.empty()) throw ParamError("a wire has a 'from' and a 'to'");
                    panel.wires.push_back(wire);
                }
                const auto placesJson = [](const core::piping::PanelPlan& plan) {
                    json places = json::array();
                    for (const auto& p : plan.places) {
                        places.push_back({{"tag", p.tag}, {"device", p.device}, {"name", p.name}, {"rail", p.rail}, {"x", p.x}, {"width", p.width}});
                    }
                    json used = json::array();
                    for (const double u : plan.railUsed) used.push_back(std::round(u * 10.0) / 10.0);
                    json wires = json::array();
                    for (const auto& w : plan.wires) {
                        wires.push_back({{"number", w.number}, {"from", w.wire.from}, {"to", w.wire.to}, {"section", w.wire.section},
                                         {"color", w.wire.color}, {"length", w.length}, {"ducts", w.ducts}});
                    }
                    json ducts = json::array();
                    for (const auto& d : plan.ducts) {
                        ducts.push_back({{"name", d.name}, {"wires", d.wires}, {"fill", std::round(d.fill * 1000.0) / 1000.0}});
                    }
                    return json{{"places", places}, {"rails", plan.rails}, {"railLength", plan.railLength}, {"railUsed", used},
                                {"wires", wires}, {"ducts", ducts}, {"warnings", plan.warnings}};
                };
                if (args.value("plan_only", false)) {
                    const auto plan = core::piping::planPanel(panel);
                    json out = placesJson(plan);
                    out["problems"] = plan.plan.problems;
                    return out;
                }
                if (document.type() != DocumentType::Assembly) throw ToolError("The open document is not an assembly; use new_assembly");
                if (!args.contains("folder")) throw ParamError("give 'folder' for the parts");
                std::string error;
                auto made = io::makePanel(document, panel, args["folder"].get<std::string>(), error);
                if (!made) throw ToolError("The panel cannot be laid out: " + error);
                if (!history.execute(document, std::make_unique<core::SetRouteCommand>(made->components, made->mates, made->properties,
                                                                                     "Panel " + panel.name))) {
                    throw ToolError("The panel could not be placed");
                }
                if (args.contains("plan32")) {
                    std::ofstream file(args["plan32"].get<std::string>());
                    if (!file) throw ToolError("Cannot write " + args["plan32"].get<std::string>());
                    file << core::piping::panelPlan32(panel, made->plan);
                }
                json out = placesJson(made->plan);
                json bill = json::array();
                for (const auto& line : core::piping::routeBill(made->plan.plan)) bill.push_back({{"name", line.name}, {"count", line.count}});
                out["name"] = panel.name;
                out["bill"] = bill;
                out["partsSaved"] = made->parts;
                out["model"] = modelJson();
                return out;
            });
        add("clashes",
            "Clashes in the open assembly: components of different groups (a group: what a route, rack or panel laid, '<name>: "
            "...', else the component alone) that run into each other (gap < 0, from the meshes) or stand closer than "
            "'clearance' (mm, 50; between their surfaces). Touching ones (a flange on its nozzle, a pipe on its "
            "rack) are left out. 'groups' limits it to those; 'highlight' shows them red. The closest first, and the pairs of "
            "groups with their closest gap.",
            objectSchema({{"clearance", {{"type", "number"}}}, {"groups", {{"type", "array"}}}}),
            [this](const json& args) {
                if (document.type() != DocumentType::Assembly) throw ToolError("The open document is not an assembly");
                std::vector<std::string> only;
                for (const auto& g : args.value("groups", json::array())) only.push_back(g.get<std::string>());
                const auto clashes = geom::findClashes(document, assemblyBuilder.build(document), args.value("clearance", 50.0), only);
                json list = json::array();
                std::map<std::pair<std::string, std::string>, double> groups;
                int hard = 0;
                for (const auto& c : clashes) {
                    if (list.size() < 200) {
                        list.push_back({{"a", c.nameA}, {"b", c.nameB}, {"groupA", c.groupA}, {"groupB", c.groupB},
                                        {"gap", std::round(c.gap * 10.0) / 10.0}, {"at", c.at}, {"clash", c.gap < 0.0}});
                    }
                    hard += c.gap < 0.0 ? 1 : 0;
                    const auto key = std::minmax(c.groupA, c.groupB);
                    const auto found = groups.find(key);
                    if (found == groups.end() || c.gap < found->second) groups[key] = c.gap;
                }
                json byGroup = json::array();
                for (const auto& [key, gap] : groups) byGroup.push_back({{"a", key.first}, {"b", key.second}, {"gap", std::round(gap * 10.0) / 10.0}});
                return json{{"clashes", hard}, {"tooClose", static_cast<int>(clashes.size()) - hard}, {"list", list}, {"groups", byGroup}};
            });
        add("layout_drawing",
            "The layout of the open assembly as a drawing saved to 'path' (*.ctrl3ddrw): a plan and an elevation (seen from "
            "the front) of its equipment, racks and panels (outlines, upright vessels as circles in plan, tags) and its routes "
            "(as wide as their pipes, ducts and trays, risers as circles, labelled with name, size and level), on a grid every "
            "'grid' mm (6000; numbered, lettered and dimensioned), each sheet the smallest at a usual scale. 'open' opens it.",
            objectSchema({{"path", {{"type", "string"}}}, {"title", {{"type", "string"}}}, {"grid", {{"type", "number"}}}, {"open", {{"type", "boolean"}}}},
                         {"path"}),
            [this](const json& args) {
                if (document.type() != DocumentType::Assembly) throw ToolError("The open document is not an assembly");
                const auto built = assemblyBuilder.build(document);
                const auto items = geom::layoutItems(document, built);
                const auto routes = io::routesOf(document);
                Document drawing = core::piping::layoutDrawing(routes, items, args.value("title", document.name() + " - layout"), args.value("grid", 6000.0));
                const std::string path = args["path"].get<std::string>();
                std::string error;
                if (!io::save(drawing, path, error)) throw ToolError("The drawing could not be saved: " + error);
                json sheets = json::array();
                for (const auto& sheet : drawing.drawing().sheets) {
                    sheets.push_back({{"name", sheet.name}, {"format", core::toString(sheet.format)}, {"scale", "1:" + std::to_string(static_cast<int>(sheet.scaleDenominator))}});
                }
                if (args.value("open", false)) {
                    document = std::move(drawing);
                    history.clear();
                    shape = {};
                }
                return json{{"path", path}, {"sheets", sheets}, {"items", items.size()}, {"routes", routes.size()}};
            });
        add("hydraulic_schematic",
            "The hydraulic circuit diagram (ISO 1219) saved to 'path' (*.ctrl3ddrw): of the power unit 'unit' (its choice, as "
            "the Toolbox's power_unit takes: tank, motor, pump, pressure, valve, stations, centre) or, without it, of each power "
            "unit placed in the open assembly - its consumers named for where the routes out of its A and B ports end, the routes "
            "named on the lines. 'consumers' ([{name, type: cylinder|motor, lineA, lineB}]) names them instead. 'open' opens it.",
            objectSchema({{"path", {{"type", "string"}}},
                          {"title", {{"type", "string"}}},
                          {"unit", {{"type", "object"}}},
                          {"consumers", {{"type", "array"}, {"items", {{"type", "object"}}}}},
                          {"open", {{"type", "boolean"}}}},
                         {"path"}),
            [this](const json& args) {
                std::vector<io::HydraulicFound> units;
                if (args.contains("unit")) {
                    io::HydraulicFound one;
                    one.component = "Power unit";
                    for (const auto& [key, value] : args["unit"].items()) one.unit[key] = value.is_string() ? value.get<std::string>() : value.dump();
                    units.push_back(one);
                } else {
                    units = io::hydraulicUnitsOf(document);
                    if (units.empty()) throw ToolError("No hydraulic power unit in the open document: give 'unit'");
                }
                std::vector<core::piping::HydConsumer> given;
                for (const auto& c : args.value("consumers", json::array())) {
                    core::piping::HydConsumer consumer;
                    consumer.name = c.value("name", std::string());
                    consumer.type = c.value("type", std::string("cylinder"));
                    consumer.lineA = c.value("lineA", std::string());
                    consumer.lineB = c.value("lineB", std::string());
                    given.push_back(consumer);
                }
                const std::string title = args.value("title", document.name() + " - hydraulics");
                core::Drawing all;
                all.sheets.clear();
                json out = json::array();
                for (std::size_t u = 0; u < units.size(); ++u) {
                    auto consumers = given.empty() ? units[u].consumers : given;
                    const Document sheet = core::piping::hydraulicSchematic(units[u].unit, consumers, units.size() > 1 ? title + " - " + units[u].component : title);
                    for (auto s : sheet.drawing().sheets) {
                        s.titleBlock.fields["number"] = "HYD-" + std::to_string(u + 1);
                        for (auto& a : s.annotations) a.id = all.nextAnnotationId++;
                        all.sheets.push_back(s);
                    }
                    json list = json::array();
                    for (const auto& c : consumers) list.push_back({{"name", c.name}, {"type", c.type}, {"lineA", c.lineA}, {"lineB", c.lineB}});
                    out.push_back({{"unit", units[u].component},
                                   {"name", core::piping::pipingDesignation(core::piping::PipingKind::PowerUnit, units[u].unit)},
                                   {"format", core::toString(sheet.drawing().sheets.front().format)},
                                   {"consumers", list}});
                }
                Document drawing(DocumentType::Drawing, title);
                drawing.setDrawing(std::move(all));
                const std::string path = args["path"].get<std::string>();
                std::string error;
                if (!io::save(drawing, path, error)) throw ToolError("The drawing could not be saved: " + error);
                if (args.value("open", false)) {
                    document = std::move(drawing);
                    history.clear();
                    shape = {};
                }
                return json{{"path", path}, {"units", out}};
            });
        add("panel_drawing",
            "The drawing of an electrical panel kept in the open assembly ('name', else the first) saved to 'path' (*.ctrl3ddrw): "
            "its plate from the front at a usual scale - enclosure, slotted ducts with their fill, rails, devices with their tags, "
            "its width, height and rails' heights dimensioned - then its wire list (number, from, to, mm², colour, length, ducts) "
            "and its terminal strips (each terminal's wires on its upper and lower clamp). 'open' opens it.",
            objectSchema({{"path", {{"type", "string"}}}, {"name", {{"type", "string"}}}, {"title", {{"type", "string"}}}, {"open", {{"type", "boolean"}}}},
                         {"path"}),
            [this](const json& args) {
                const auto panels = io::panelsOf(document);
                if (panels.empty()) throw ToolError("No panel in the open document: lay one with panel_layout");
                const core::piping::PanelSpec* panel = &panels.front();
                if (args.contains("name")) {
                    panel = nullptr;
                    for (const auto& p : panels) {
                        if (p.name == args["name"].get<std::string>()) panel = &p;
                    }
                    if (panel == nullptr) throw ToolError("No panel " + args["name"].get<std::string>());
                }
                const auto plan = core::piping::planPanel(*panel);
                Document drawing = core::piping::panelDrawing(*panel, plan, args.value("title", panel->name + " - panel"));
                const std::string path = args["path"].get<std::string>();
                std::string error;
                if (!io::save(drawing, path, error)) throw ToolError("The drawing could not be saved: " + error);
                json sheets = json::array();
                for (const auto& sheet : drawing.drawing().sheets) {
                    sheets.push_back({{"name", sheet.name}, {"format", core::toString(sheet.format)},
                                      {"scale", sheet.titleBlock.fields.count("scale") ? sheet.titleBlock.fields.at("scale")
                                                                                     : "1:" + std::to_string(static_cast<int>(sheet.scaleDenominator))}});
                }
                if (args.value("open", false)) {
                    document = std::move(drawing);
                    history.clear();
                    shape = {};
                }
                return json{{"path", path}, {"panel", panel->name}, {"sheets", sheets}, {"wires", plan.wires.size()}, {"warnings", plan.warnings}};
            });
        add("linear_axis",
            "Lays out a linear axis in the open assembly: profile rails ('size' 15, 20, 25, 30, 35, 45; 'rails' 1 or 2, "
            "'rail_spacing'), ball carriages ('carriages' on each rail, 'carriage_spacing', 'carriage' flange|narrow, 'long'), a "
            "table on them, a ball screw ('screw' 12-40 mm, 0 the size's own; 'lead') in a fixed and a floating support unit, its "
            "flanged nut on a bracket under the table, spacers under the rails when the nut needs the room. 'stroke' (mm), 'at' "
            "[x, y, z] its start, along +X. With 'load' (N, down, 'at_along' / 'at_across' mm from the table's middle), 'speed' "
            "(m/s) and 'cycles_per_minute' it checks the guide (ISO 14728-1: each carriage's load, life in km and hours, static "
            "safety) and the screw (ISO 3408-5 life, speed and torque, critical speed and buckling of its span). 'direction' x "
            "(default), y (standing up) or z turns it. 'sensors' adds its limit switches and home sensor (inductive M12 on "
            "brackets, a steel flag under the table; -B1 limit-, -B2 home, -B3 limit+) and checks where they switch and that the "
            "axis stops at 'decel' (m/s2, 5) before its ends. 'joints' (true) makes it move: the table on its rails (0 to "
            "the stroke), what it carries with it, the screw turning (360/lead degrees per mm). Parts saved into "
            "'folder', named '<name>: <part>', those moving with the table marked ' [moving]'. 'plan_only' lays nothing. Undoable.",
            objectSchema({{"name", {{"type", "string"}}},
                          {"size", {{"type", "integer"}}},
                          {"rails", {{"type", "integer"}}},
                          {"rail_spacing", {{"type", "number"}}},
                          {"carriages", {{"type", "integer"}}},
                          {"carriage_spacing", {{"type", "number"}}},
                          {"carriage", {{"type", "string"}}},
                          {"long", {{"type", "boolean"}}},
                          {"stroke", {{"type", "number"}}},
                          {"screw", {{"type", "number"}}},
                          {"lead", {{"type", "number"}}},
                          {"load", {{"type", "number"}}},
                          {"at_along", {{"type", "number"}}},
                          {"at_across", {{"type", "number"}}},
                          {"speed", {{"type", "number"}}},
                          {"cycles_per_minute", {{"type", "number"}}},
                          {"at", {{"type", "array"}}},
                          {"direction", {{"type", "string"}, {"enum", {"x", "y", "z"}}}},
                          {"sensors", {{"type", "boolean"}}},
                          {"decel", {{"type", "number"}}},
                          {"joints", {{"type", "boolean"}}},
                          {"folder", {{"type", "string"}}},
                          {"plan_only", {{"type", "boolean"}}}}),
            [this](const json& args) {
                core::piping::LinearAxisSpec axis;
                axis.name = args.value("name", std::string("X"));
                axis.size = args.value("size", 20);
                axis.rails = args.value("rails", 2);
                axis.railSpacing = args.value("rail_spacing", 0.0);
                axis.carriages = args.value("carriages", 2);
                axis.carriageSpacing = args.value("carriage_spacing", 0.0);
                axis.carriage = args.value("carriage", std::string("flange"));
                axis.longCarriage = args.value("long", false);
                axis.stroke = args.value("stroke", 500.0);
                axis.screw = args.value("screw", 0.0);
                axis.lead = args.value("lead", 5.0);
                axis.load = args.value("load", 0.0);
                axis.atAlong = args.value("at_along", 0.0);
                axis.atAcross = args.value("at_across", 0.0);
                axis.speed = args.value("speed", 0.25);
                axis.cyclesPerMinute = args.value("cycles_per_minute", 6.0);
                axis.direction = args.value("direction", std::string("x"));
                axis.sensors = args.value("sensors", false);
                axis.decel = args.value("decel", 5.0);
                if (args.contains("at")) {
                    const json& p = args["at"];
                    if (!p.is_array() || p.size() != 3) throw ParamError("'at' is [x, y, z]");
                    axis.at = {p[0].get<double>(), p[1].get<double>(), p[2].get<double>()};
                }
                const auto report = [](const core::piping::LinearAxisPlan& plan) {
                    const auto round1 = [](double v) { return std::round(v * 10.0) / 10.0; };
                    json loads = json::array();
                    for (const double l : plan.guide.loads) loads.push_back(round1(l));
                    json parts = json::array();
                    for (const auto& line : core::piping::routeBill(plan.plan)) parts.push_back({{"name", line.name}, {"count", line.count}});
                    return json{{"railLength", plan.railLength},
                                {"screwLength", plan.screwLength},
                                {"span", round1(plan.span)},
                                {"table", {plan.tableLength, plan.tableWidth}},
                                {"height", plan.height},
                                {"raise", plan.raise},
                                {"guide", {{"loads", loads},
                                           {"maxLoad", round1(plan.guide.maxLoad)},
                                           {"lifeKm", std::round(plan.guide.life)},
                                           {"hours", std::round(plan.guide.hours)},
                                           {"staticSafety", round1(plan.guide.staticSafety)},
                                           {"warnings", plan.guide.warnings}}},
                                {"screw", {{"rpm", std::round(plan.screw.rpm)},
                                           {"torque", std::round(plan.screw.torque * 100.0) / 100.0},
                                           {"power", round1(plan.screw.power)},
                                           {"hours", std::round(plan.screw.hours)},
                                           {"criticalSpeed", std::round(plan.screw.criticalSpeed)},
                                           {"allowedSpeed", std::round(plan.screw.allowedSpeed)},
                                           {"bucklingLoad", std::round(plan.screw.bucklingLoad)},
                                           {"warnings", plan.screw.warnings}}},
                                {"parts", parts},
                                {"sensors", sensorCheckJson(plan.sensorSetup, plan.sensorCheck)},
                                {"problems", plan.plan.problems}};
                };
                if (args.value("plan_only", false)) return report(core::piping::planLinearAxis(axis));
                if (document.type() != DocumentType::Assembly) throw ToolError("The open document is not an assembly; use new_assembly");
                if (!args.contains("folder")) throw ParamError("give 'folder' for the parts");
                std::string error;
                auto made = io::makeLinearAxis(document, axis, args["folder"].get<std::string>(), error);
                if (!made) throw ToolError("The axis cannot be laid out: " + error);
                if (!history.execute(document, std::make_unique<core::SetRouteCommand>(made->components, made->mates, made->properties,
                                                                                     "Linear axis " + axis.name))) {
                    throw ToolError("The axis could not be placed");
                }
                // Its joints, so that it moves: the table on the rails, what it carries, the screw turning.
                int jointCount = 0;
                if (args.value("joints", true)) {
                    auto joints = document.joints();
                    const auto added = io::linearAxisJoints(document, axis.name);
                    jointCount = static_cast<int>(added.size());
                    joints.insert(joints.end(), added.begin(), added.end());
                    if (!added.empty()) history.execute(document, std::make_unique<core::SetJointsCommand>(std::move(joints), "Axis joints " + axis.name));
                }
                json out = report(made->plan);
                out["joints"] = jointCount;
                out["name"] = axis.name;
                out["partsSaved"] = made->parts;
                out["model"] = modelJson();
                return out;
            });
        add("linear_check",
            "Checks a linear guide and a ball screw without laying anything: guide 'size', 'long', 'rails', 'carriages', "
            "'rail_spacing', 'carriage_spacing', 'load' (N), 'at_along', 'at_across', 'stroke', 'cycles_per_minute', 'load_factor'; "
            "screw 'screw' (diameter), 'lead', 'span', 'mounting' (fixed-fixed, fixed-supported, supported-supported, fixed-free), "
            "'axial_load' (N), 'speed' (m/s). Returns each carriage's load, the guide's life (ISO 14728-1) and static safety, the "
            "screw's speed, torque, life (ISO 3408-5), critical speed and buckling load.",
            objectSchema({{"size", {{"type", "integer"}}}, {"long", {{"type", "boolean"}}}, {"rails", {{"type", "integer"}}},
                          {"carriages", {{"type", "integer"}}}, {"rail_spacing", {{"type", "number"}}}, {"carriage_spacing", {{"type", "number"}}},
                          {"load", {{"type", "number"}}}, {"at_along", {{"type", "number"}}}, {"at_across", {{"type", "number"}}},
                          {"stroke", {{"type", "number"}}}, {"cycles_per_minute", {{"type", "number"}}}, {"load_factor", {{"type", "number"}}},
                          {"screw", {{"type", "number"}}}, {"lead", {{"type", "number"}}}, {"span", {{"type", "number"}}},
                          {"mounting", {{"type", "string"}}}, {"axial_load", {{"type", "number"}}}, {"speed", {{"type", "number"}}}}),
            [](const json& args) {
                core::piping::LinearGuideInput g;
                g.size = args.value("size", 20);
                g.longCarriage = args.value("long", false);
                g.rails = args.value("rails", 2);
                g.carriages = args.value("carriages", 2);
                g.railSpacing = args.value("rail_spacing", 200.0);
                g.carriageSpacing = args.value("carriage_spacing", 150.0);
                g.load = args.value("load", 1000.0);
                g.atAlong = args.value("at_along", 0.0);
                g.atAcross = args.value("at_across", 0.0);
                g.stroke = args.value("stroke", 500.0);
                g.cyclesPerMinute = args.value("cycles_per_minute", 6.0);
                g.loadFactor = args.value("load_factor", 1.2);
                const auto guide = core::piping::linearGuideCheck(g);
                core::piping::BallScrewInput b;
                b.diameter = args.value("screw", 16.0);
                b.lead = args.value("lead", 5.0);
                b.span = args.value("span", 600.0);
                b.mounting = args.value("mounting", std::string("fixed-supported"));
                b.axialLoad = args.value("axial_load", 500.0);
                b.speed = args.value("speed", 0.25);
                b.stroke = g.stroke;
                b.cyclesPerMinute = g.cyclesPerMinute;
                b.loadFactor = g.loadFactor;
                const auto screw = core::piping::ballScrewCheck(b);
                return json{{"guide", {{"loads", guide.loads}, {"maxLoad", guide.maxLoad}, {"lifeKm", guide.life}, {"hours", guide.hours},
                                       {"staticSafety", guide.staticSafety}, {"rollMoment", guide.rollMoment}, {"warnings", guide.warnings}}},
                            {"screw", {{"rpm", screw.rpm}, {"torque", screw.torque}, {"power", screw.power}, {"turns", screw.life},
                                       {"hours", screw.hours}, {"rootDiameter", screw.rootDiameter}, {"criticalSpeed", screw.criticalSpeed},
                                       {"allowedSpeed", screw.allowedSpeed}, {"bucklingLoad", screw.bucklingLoad},
                                       {"allowedLoad", screw.allowedLoad}, {"warnings", screw.warnings}}}};
            });
        add("motion",
            "A drive train's motion model and its steady state. 'elements': [{tag (else the next free: -M1, -G1...), type "
            "(motor, coupling, gearbox, screw, rack, belt, winder, roll, rotary load, linear load, brake), kind (motor: "
            "asynchronous, servo, stepper, dc; coupling: rigid, elastic, jaw, disc, slip; gearbox: planetary, spur, helical, "
            "worm, bevel, belt, chain; winder: winding, unwinding...), from (the tag driving it; none for a motor), params "
            "({n, P, nN, Mmax, nmax, J} for a motor; {i, eta, T2N, T2B, n1max} a gearbox; {lead, eta, Fmax} a screw; {d} a rack or "
            "belt; {D, T, D0, Dmax} a winder; {D, F} a roll; {M} a rotary load; {F, m, mu, angle} a linear load; {Mb} a brake), "
            "component (a component of the open assembly: a Toolbox motor, coupling or gearbox gives its own type and "
            "parameters)}]. Returns each element's input and output (speed min-1 or m/s, torque Nm or force N, power W), its "
            "losses, its use of its rating and warnings. 'name' keeps it in the open assembly (undoable); without 'elements' "
            "it solves the one kept under 'name'. 'types' lists the types and their parameters.",
            objectSchema({{"name", {{"type", "string"}}}, {"elements", {{"type", "array"}}}, {"types", {{"type", "boolean"}}}}),
            [this](const json& args) {
                namespace mo = core::motion;
                if (args.value("types", false)) {
                    json types = json::array();
                    for (const char* t : {"motor", "coupling", "gearbox", "screw", "rack", "belt", "winder", "roll", "rotary load", "linear load", "brake"}) {
                        const auto type = *mo::typeFromName(t);
                        json params = json::array();
                        for (const auto& p : mo::paramsOf(type)) params.push_back({{"id", p.id}, {"label", p.label}, {"unit", p.unit}, {"default", p.value}});
                        types.push_back({{"type", t}, {"kinds", mo::kindsOf(type)}, {"params", params}});
                    }
                    return json{{"types", types}};
                }
                mo::Model model = motionModelFrom(args, document);
                const mo::Result result = mo::solve(model);
                json elements = json::array();
                const auto state = [](const mo::AxisState& s) {
                    return json{{"linear", s.linear}, {"speed", std::round(s.speed * 1000.0) / 1000.0}, {"load", std::round(s.load * 1000.0) / 1000.0},
                                {"power", std::round(s.power * 10.0) / 10.0}};
                };
                for (std::size_t i = 0; i < result.elements.size(); ++i) {
                    const auto& r = result.elements[i];
                    const auto& e = model.elements[i];
                    elements.push_back({{"tag", r.tag}, {"type", mo::typeName(e.type)}, {"kind", e.kind}, {"from", e.from}, {"component", e.component},
                                        {"in", state(r.in)}, {"out", state(r.out)}, {"loss", std::round(r.loss * 10.0) / 10.0},
                                        {"use", std::round(r.use * 1000.0) / 1000.0}, {"warnings", r.warnings}});
                }
                json out{{"name", model.name}, {"elements", elements}, {"problems", result.problems}, {"warnings", result.warnings}};
                if (args.contains("elements") && args.contains("name") && document.type() == DocumentType::Assembly) {
                    auto properties = document.properties();
                    properties[std::string(mo::kMotionProperty) + model.name] = mo::modelText(model);
                    if (!history.execute(document, std::make_unique<core::SetRouteCommand>(document.components(), document.mates(), properties,
                                                                                         "Motion " + model.name))) {
                        throw ToolError("The motion model could not be kept");
                    }
                    out["kept"] = true;
                }
                return out;
            });
        add("motion_sizing",
            "Sizes a drive train over time: a move of one element's output ('element', its tag; else the first load, winder "
            "or roll) - 'distance' (mm, or revolutions for a rotary one), 'speed' (m/s or min-1), 'accel' (m/s2 or rad/s2; 0: "
            "from 'ramp' s), 'jerk' (0: a trapezoid, else an S-curve), 'dwell' (s), 'back' (there and back, true), 'cycles', "
            "'run' (s at speed: a winder or conveyor) - stepped every 'dt' (s, 0.001). The model is the one kept under 'name' or "
            "'elements' as for motion. Returns the motor's peak and RMS torque, peak and mean speed, peak and mean power, the "
            "braking energy per cycle and its peak power (a braking resistor), the inertia at the motor and the load's ratio to "
            "it, each element's peak and RMS loads and speed checked against its ratings (motor Mmax and rated torque, gearbox "
            "T2B, T2N, n1max, coupling TKN, screw Fmax), warnings; 'samples' (a number) adds that many points over time "
            "(t, position, speed, accel, motor speed, torque, power, a winder's diameter and tension); 'csv' writes them all.",
            objectSchema({{"name", {{"type", "string"}}}, {"elements", {{"type", "array"}}}, {"element", {{"type", "string"}}},
                          {"distance", {{"type", "number"}}}, {"speed", {{"type", "number"}}}, {"accel", {{"type", "number"}}},
                          {"ramp", {{"type", "number"}}}, {"jerk", {{"type", "number"}}}, {"dwell", {{"type", "number"}}},
                          {"back", {{"type", "boolean"}}}, {"cycles", {{"type", "integer"}}}, {"run", {{"type", "number"}}},
                          {"dt", {{"type", "number"}}}, {"samples", {{"type", "integer"}}}, {"csv", {{"type", "string"}}}}),
            [this](const json& args) {
                namespace mo = core::motion;
                const mo::Model model = motionModelFrom(args, document);
                mo::MoveProfile p;
                p.element = args.value("element", std::string());
                p.distance = args.value("distance", p.distance);
                p.speed = args.value("speed", p.speed);
                p.accel = args.value("accel", p.accel);
                p.ramp = args.value("ramp", p.ramp);
                p.jerk = args.value("jerk", p.jerk);
                p.dwell = args.value("dwell", p.dwell);
                p.back = args.value("back", p.back);
                p.cycles = args.value("cycles", p.cycles);
                p.run = args.value("run", p.run);
                const mo::Sizing s = mo::size(model, p, args.value("dt", 0.001));
                if (!s.problems.empty()) throw ToolError(s.problems.front());
                const auto r = [](double v, double k = 1000.0) { return std::round(v * k) / k; };
                json elements = json::array();
                for (const auto& e : s.elements) {
                    elements.push_back({{"tag", e.tag}, {"peakIn", r(e.peakIn)}, {"rmsIn", r(e.rmsIn)}, {"peakOut", r(e.peakOut)}, {"rmsOut", r(e.rmsOut)},
                                        {"peakSpeedIn", r(e.peakSpeedIn)}, {"use", r(e.use)}, {"warnings", e.warnings}});
                }
                json out{{"element", s.element},
                         {"linear", s.linear},
                         {"cycleTime", r(s.cycleTime)},
                         {"motor", {{"peakTorque", r(s.peakTorque)}, {"rmsTorque", r(s.rmsTorque)}, {"peakSpeed", r(s.peakSpeed, 10)},
                                    {"meanSpeed", r(s.meanSpeed, 10)}, {"peakPower", r(s.peakPower, 10)}, {"meanPower", r(s.meanPower, 10)},
                                    {"inertia", s.motorInertia}, {"loadInertia", s.loadInertia}, {"inertiaRatio", r(s.inertiaRatio)}}},
                         {"braking", {{"energyPerCycle", r(s.regenEnergy, 10)}, {"peakPower", r(s.regenPeak, 10)}}},
                         {"elements", elements},
                         {"warnings", s.warnings}};
                const int want = args.value("samples", 0);
                if (want > 0 && !s.samples.empty()) {
                    json list = json::array();
                    const std::size_t every = std::max<std::size_t>(1, s.samples.size() / static_cast<std::size_t>(want));
                    for (std::size_t i = 0; i < s.samples.size(); i += every) {
                        const auto& x = s.samples[i];
                        list.push_back({r(x.t, 1e4), r(x.position), r(x.speed, 1e4), r(x.accel), r(x.motorSpeed, 10), r(x.motorTorque), r(x.motorPower, 10),
                                        r(x.diameter, 100), r(x.tension, 100)});
                    }
                    out["sampleColumns"] = {"t", "position", "speed", "accel", "motorSpeed", "motorTorque", "motorPower", "diameter", "tension"};
                    out["samples"] = list;
                }
                if (args.contains("csv")) {
                    std::ofstream file(args["csv"].get<std::string>());
                    if (!file) throw ToolError("The file cannot be written");
                    file << "t [s];position;speed;accel;motor speed [min-1];motor torque [Nm];motor power [W];diameter [mm];tension [N]\n";
                    for (const auto& x : s.samples) {
                        file << x.t << ';' << x.position << ';' << x.speed << ';' << x.accel << ';' << x.motorSpeed << ';' << x.motorTorque << ';' << x.motorPower
                             << ';' << x.diameter << ';' << x.tension << '\n';
                    }
                    out["csv"] = args["csv"];
                }
                return out;
            });
        add("gear",
            "Designs cylindrical gears cut by a hob (ISO 53 basic rack, ISO 21771): the exact involute flank and the root's "
            "trochoid. 'gear' {kind external|internal|rack|bevel|worm|worm-wheel, module (mn), teeth, pressure_angle (20), helix_angle (deg, + right "
            "hand), shift (x), width, addendum, dedendum, root_radius (1, 1.25, 0.38 x mn), thinning (mm off the tooth for "
            "backlash), bore, rim (a ring's outer diameter, a rack's height under the root); kind bevel: a straight bevel gear "
            "(ISO 23509, module = outer transverse module, width along the cone, mate_teeth, shaft_angle 90; apex at the origin, "
            "axis +Z, a hub on its back face); kind worm: a ZA worm (DIN 3975, module = axial module, teeth = starts, width = "
            "length, q the diameter quotient, its middle at the origin, hub front|back|both = shaft stubs) and kind worm-wheel "
            "(mate_teeth = the worm's starts; a gear with 'mate' takes the other kind, the pair rates efficiency, "
            "self-locking, sliding speed and the wheel's torque); the body: direction "
            "forward|reverse|symmetric, hub none|front|back|both, hub_diameter, hub_length (0: the usual), shaft "
            "bore|keyway|two-keyways (DIN 6885-1)|d-flat|double-d (flat)|square|hexagon|spline-iso14 (bore = minor d, "
            "spline_series light|medium)|spline-din5480 (bore = dB, spline_module), set_screw (M), set_screw_angle, "
            "tooth_chamfer, bore_chamfer, hub_chamfer, web (true), web_thickness, rim_thickness, web_holes, "
            "web_hole_diameter, rack_holes, rack_screw (M)}. With 'mate' (the same keys) the "
            "pair: 'centre_distance' (0: the shifts' own; 'fit' true splits the shift sum it needs between the two), the "
            "working pressure angle, contact and overlap ratio, clearance, backlash, undercut, interference; with 'torque' (N m "
            "on the pinion) and 'speed' (rpm) rated to ISO 6336 (contact and bending, method B; 'pinion_material', "
            "'wheel_material', 'application' KA, 'quality' ISO 1328 grade, 'face_load' KHb). 'planetary' {sun, planet, ring, "
            "planets, module, pressure_angle, width, sun_shift, planet_shift, ring_shift, ring_addendum (0.8), thinning, held ring|carrier|sun} checks "
            "a set (ratio, coaxial, even spacing, neighbouring planets). Writes 'dxf' (the outline for a cutting machine), "
            "'part' (a .ctrl3d part of the gear with its drawing table's properties), 'folder' + 'assembly' (the pair or the "
            "set in mesh that turns: parts, a frame, a planetary carrier with pins, a joint for each gear coupled to the "
            "input by its ratio, poses Start and one turn of the output to play; returns 'train'); 'add' true adds the gear as a feature to the open part (undoable). Returns "
            "the geometry (d, da, df, db, form circle, tooth and tip thickness, span over k teeth), the rating, the drawing "
            "table rows and what is wrong.",
            objectSchema({{"gear", {{"type", "object"}}}, {"mate", {{"type", "object"}}}, {"centre_distance", {{"type", "number"}}},
                          {"fit", {{"type", "boolean"}}}, {"torque", {{"type", "number"}}}, {"speed", {{"type", "number"}}},
                          {"pinion_material", {{"type", "string"}}}, {"wheel_material", {{"type", "string"}}},
                          {"application", {{"type", "number"}}}, {"quality", {{"type", "integer"}}}, {"face_load", {{"type", "number"}}},
                          {"planetary", {{"type", "object"}}}, {"dxf", {{"type", "string"}}}, {"part", {{"type", "string"}}},
                          {"folder", {{"type", "string"}}}, {"assembly", {{"type", "string"}}}, {"add", {{"type", "boolean"}}}}),
            [this](const json& args) {
                namespace gr = core::gear;
                const auto specFrom = [](const json& j) {
                    gr::Spec g;
                    if (j.contains("kind")) {
                        const auto k = gr::kindFrom(j["kind"].get<std::string>());
                        if (!k) throw ToolError("No gear kind " + j["kind"].get<std::string>() + " (external, internal, rack)");
                        g.kind = *k;
                    }
                    g.module = j.value("module", g.module);
                    g.teeth = j.value("teeth", g.teeth);
                    g.pressureAngle = j.value("pressure_angle", g.pressureAngle);
                    g.helixAngle = j.value("helix_angle", g.helixAngle);
                    g.shift = j.value("shift", g.shift);
                    g.width = j.value("width", g.width);
                    g.addendum = j.value("addendum", g.addendum);
                    g.dedendum = j.value("dedendum", g.dedendum);
                    g.rootRadius = j.value("root_radius", g.rootRadius);
                    g.thinning = j.value("thinning", g.thinning);
                    g.bore = j.value("bore", g.bore);
                    g.rim = j.value("rim", g.rim);
                    const auto named = [&](const char* key, auto from, auto& to, const char* choices) {
                        if (!j.contains(key)) return;
                        const auto v = from(j[key].get<std::string>());
                        if (!v) throw ToolError(std::string("No ") + key + " " + j[key].get<std::string>() + " (" + choices + ")");
                        to = *v;
                    };
                    named("direction", gr::directionFrom, g.direction, "forward, reverse, symmetric");
                    named("hub", gr::hubFrom, g.hub, "none, front, back, both");
                    named("shaft", gr::shaftFrom, g.shaft,
                          "bore, keyway, two-keyways, d-flat, double-d, square, hexagon, spline-iso14, spline-din5480");
                    g.hubDiameter = j.value("hub_diameter", g.hubDiameter);
                    g.hubLength = j.value("hub_length", g.hubLength);
                    g.flat = j.value("flat", g.flat);
                    g.splineSeries = j.value("spline_series", std::string("light")) == "medium" ? 1 : 0;
                    g.splineModule = j.value("spline_module", g.splineModule);
                    g.setScrew = j.value("set_screw", g.setScrew);
                    g.setScrewAngle = j.value("set_screw_angle", g.setScrewAngle);
                    g.toothChamfer = j.value("tooth_chamfer", g.toothChamfer);
                    g.boreChamfer = j.value("bore_chamfer", g.boreChamfer);
                    g.hubChamfer = j.value("hub_chamfer", g.hubChamfer);
                    g.web = j.value("web", g.web);
                    g.webThickness = j.value("web_thickness", g.webThickness);
                    g.rimThickness = j.value("rim_thickness", g.rimThickness);
                    g.webHoles = j.value("web_holes", g.webHoles);
                    g.webHoleDiameter = j.value("web_hole_diameter", g.webHoleDiameter);
                    g.rackHoles = j.value("rack_holes", g.rackHoles);
                    g.rackScrew = j.value("rack_screw", g.rackScrew);
                    g.mateTeeth = j.value("mate_teeth", g.mateTeeth);
                    g.shaftAngle = j.value("shaft_angle", g.shaftAngle);
                    g.diameterQuotient = j.value("q", g.diameterQuotient);
                    return g;
                };
                const auto geometryJson = [](const gr::Spec& g) {
                    const gr::Geometry x = gr::geometry(g);
                    json o = {{"designation", gr::designation(g)}, {"kind", gr::kindName(g.kind)}, {"problem", gr::problem(g)},
                              {"transverse_module", x.transverseModule}, {"transverse_pressure_angle", x.transversePressureAngle},
                              {"tooth_thickness", x.toothThickness}, {"tip_thickness", x.tipThickness}};
                    if (g.kind != gr::Kind::Rack) {
                        o["reference"] = x.reference;
                        o["base"] = x.base;
                        o["tip"] = x.tip;
                        o["root"] = x.root;
                        o["form"] = x.form;
                        o["undercut"] = x.undercut;
                        o["min_shift"] = x.minShift;
                        o["pointed"] = x.pointed;
                        if (x.lead > 0.0) o["lead"] = x.lead;
                        o["virtual_teeth"] = x.virtualTeeth;
                    }
                    if (g.kind == gr::Kind::External) o["span"] = {{"teeth", x.spanTeeth}, {"over", x.span}};
                    const gr::Body b = gr::body(g);
                    json body = {{"from", b.from}, {"to", b.to}};
                    if (!b.shaft.empty()) body["shaft"] = b.shaft;
                    if (b.hubDiameter > 0.0) body["hub"] = {{"diameter", b.hubDiameter}, {"front", b.frontHub}, {"back", b.backHub}};
                    if (b.webOuter > 0.0) {
                        body["web"] = {{"outer", b.webOuter}, {"inner", b.webInner}, {"thickness", b.webThickness},
                                       {"holes", b.webHoles}, {"hole_diameter", b.webHoleDiameter}, {"hole_circle", b.webHoleCircle}};
                    }
                    if (b.keyWidth > 0.0) body["keyway"] = {{"width", b.keyWidth}, {"height", b.keyHeight}, {"hub_depth", b.hubDepth}};
                    if (b.tapDrill > 0.0) body["set_screw"] = {{"tap_drill", b.tapDrill}, {"at", b.setScrewAt}};
                    o["body"] = body;
                    return o;
                };
                json out;
                std::vector<gr::Placed> placed;
                std::optional<gr::Train> turning;  // a pair or a set: the assembly turns
                if (args.contains("planetary")) {
                    const json& j = args["planetary"];
                    gr::Planetary set;
                    set.sun = j.value("sun", set.sun);
                    set.planet = j.value("planet", set.planet);
                    set.ring = j.value("ring", set.ring);
                    set.planets = j.value("planets", set.planets);
                    set.module = j.value("module", set.module);
                    set.pressureAngle = j.value("pressure_angle", set.pressureAngle);
                    set.width = j.value("width", set.width);
                    set.sunShift = j.value("sun_shift", set.sunShift);
                    set.planetShift = j.value("planet_shift", set.planetShift);
                    set.ringShift = j.value("ring_shift", set.ringShift);
                    set.ringAddendum = j.value("ring_addendum", set.ringAddendum);
                    set.thinning = j.value("thinning", set.thinning);
                    const gr::PlanetaryCheck c = gr::checkPlanetary(set);
                    out["planetary"] = {{"ratio", c.ratio}, {"sun_planet", c.sunPlanet}, {"planet_ring", c.planetRing},
                                        {"coaxial", c.coaxial}, {"assembles", c.assembles}, {"clear", c.clear},
                                        {"planet_gap", c.planetGap}, {"angles", c.angles}, {"problems", c.problems}};
                    out["sun"] = geometryJson(gr::sunOf(set));
                    out["planet"] = geometryJson(gr::planetOf(set));
                    out["ring"] = geometryJson(gr::ringOf(set));
                    const auto held = gr::heldFrom(j.value("held", std::string("ring")));
                    if (!held) throw ToolError("No held " + j.value("held", std::string()) + " (ring, carrier, sun)");
                    turning = gr::train(set, *held);
                    placed = turning->gears;
                } else {
                    gr::Spec g = args.contains("gear") ? specFrom(args["gear"]) : gr::Spec{};
                    std::optional<gr::Spec> mate;
                    if (args.contains("mate")) {
                        // What the mate must share with the gear, unless given: module, pressure angle, the helix
                        // (of the other hand for an external mate).
                        json m = args["mate"];
                        if (!m.contains("module")) m["module"] = g.module;
                        if (!m.contains("pressure_angle")) m["pressure_angle"] = g.pressureAngle;
                        if (g.kind == gr::Kind::Bevel && !m.contains("kind")) m["kind"] = "bevel";
                        if (g.kind == gr::Kind::Worm && !m.contains("kind")) m["kind"] = "worm-wheel";
                        if (g.kind == gr::Kind::Worm && !m.contains("q")) m["q"] = g.diameterQuotient;
                        mate = specFrom(m);
                        if (!m.contains("helix_angle")) mate->helixAngle = mate->kind == gr::Kind::External ? -g.helixAngle : g.helixAngle;
                        if (g.kind == gr::Kind::Worm || mate->kind == gr::Kind::WormWheel) {
                            // A worm and its wheel: each knows the other's count.
                            mate->helixAngle = g.helixAngle = 0.0;
                            g.mateTeeth = mate->teeth;
                            mate->mateTeeth = g.teeth;
                        }
                        if (g.kind == gr::Kind::Bevel || mate->kind == gr::Kind::Bevel) {
                            // A bevel pair: each knows the other's teeth, both the shaft angle; a spiral
                            // one has the same spiral angle of the other hand.
                            if (!m.contains("helix_angle")) mate->helixAngle = -g.helixAngle;
                            g.mateTeeth = mate->teeth;
                            mate->mateTeeth = g.teeth;
                            if (!m.contains("shaft_angle")) mate->shaftAngle = g.shaftAngle;
                        }
                    }
                    double centre = args.value("centre_distance", 0.0);
                    if (mate && centre > 0.0 && args.value("fit", false)) {
                        // The shift sum this centre distance asks for, shared in proportion to the teeth.
                        const double sum = gr::shiftSumFor(g, *mate, centre);
                        if (mate->kind == gr::Kind::Rack) {
                            g.shift = sum;
                        } else {
                            const double share = static_cast<double>(g.teeth) / (g.teeth + mate->teeth);
                            const double rest = sum - g.shift - mate->shift;
                            g.shift += rest * (1.0 - share);
                            mate->shift += rest * share;
                        }
                        out["shift_sum"] = sum;
                    }
                    out["gear"] = geometryJson(g);
                    json rows = json::array();
                    for (const auto& [label, value] : gr::dataRows(g, mate ? &*mate : nullptr, centre)) rows.push_back({label, value});
                    out["table"] = rows;
                    if (mate) {
                        out["mate"] = geometryJson(*mate);
                        gr::Pair pair;
                        pair.pinion = g;
                        pair.wheel = *mate;
                        pair.centreDistance = centre;
                        pair.torque = args.value("torque", 0.0);
                        pair.speed = args.value("speed", 0.0);
                        pair.pinionMaterial = args.value("pinion_material", pair.pinionMaterial);
                        // A worm wheel is bronze unless told otherwise.
                        if (mate->kind == gr::Kind::WormWheel) pair.wheelMaterial = "CuSn12Ni2 bronze centrifugally cast";
                        pair.wheelMaterial = args.value("wheel_material", pair.wheelMaterial);
                        pair.application = args.value("application", pair.application);
                        pair.quality = args.value("quality", pair.quality);
                        pair.faceLoad = args.value("face_load", pair.faceLoad);
                        const gr::Rating r = gr::rate(pair);
                        json rating = {{"ratio", r.ratio}, {"centre_distance", r.centreDistance}, {"reference_distance", r.referenceDistance},
                                       {"shift_sum", r.shiftSum}, {"working_pressure_angle", r.workingPressureAngle},
                                       {"contact_ratio", r.contactRatio}, {"overlap_ratio", r.overlapRatio}, {"total_ratio", r.totalRatio},
                                       {"clearance", {r.clearance1, r.clearance2}}, {"backlash", r.backlash},
                                       {"normal_backlash", r.normalBacklash}, {"interference", r.interference},
                                       {"problems", r.problems}, {"warnings", r.warnings}};
                        if (pair.torque > 0.0) {
                            rating["load"] = {{"pitch_speed", r.pitchSpeed}, {"tangential_force", r.tangentialForce},
                                              {"radial_force", r.radialForce}, {"axial_force", r.axialForce}, {"KV", r.dynamic},
                                              {"contact_stress", r.contactStress}, {"contact_safety", {r.contactSafety1, r.contactSafety2}},
                                              {"bending_stress", {r.bendingStress1, r.bendingStress2}},
                                              {"bending_safety", {r.bendingSafety1, r.bendingSafety2}},
                                              {"form_factor", {r.formFactor1, r.formFactor2}},
                                              {"stress_factor", {r.stressFactor1, r.stressFactor2}}};
                        }
                        if (pair.pinion.kind == gr::Kind::Worm) {
                            rating["worm"] = {{"lead_angle", r.leadAngle}, {"sliding_speed", r.slidingSpeed}, {"friction", r.friction},
                                              {"efficiency", r.efficiency}, {"self_locking", r.selfLocking},
                                              {"output_torque", r.outputTorque}, {"allowed_force", r.allowedForce},
                                              {"wear_safety", r.contactSafety2}, {"root_stress", r.bendingStress2},
                                              {"root_safety", r.bendingSafety2}, {"power_loss", r.powerLoss}};
                        }
                        out["rating"] = rating;
                        turning = gr::train(pair);
                        placed = turning->gears;
                    } else {
                        placed.push_back({g, core::Transform{}, gr::designation(g)});
                    }
                    if (args.contains("dxf")) {
                        std::string error;
                        if (!io::writeGearDxf(g, args["dxf"].get<std::string>(), error)) throw ToolError(error);
                        out["dxf"] = args["dxf"];
                    }
                    if (args.contains("part")) {
                        if (!gr::problem(g).empty()) throw ToolError(gr::problem(g));
                        std::string error;
                        if (!io::save(gr::part(g, mate ? &*mate : nullptr, centre), args["part"].get<std::string>(), error)) throw ToolError(error);
                        out["part"] = args["part"];
                    }
                    if (args.value("add", false)) {
                        if (document.type() != DocumentType::Part) throw ToolError("The open document is not a part");
                        if (!gr::problem(g).empty()) throw ToolError(gr::problem(g));
                        const FeatureId id = addAndReport(std::make_unique<core::AddFeatureCommand>(FeatureType::Gear, "", gr::paramsOf(g)));
                        auto props = document.properties();
                        for (const auto& [k, v] : gr::properties(g, mate ? &*mate : nullptr, centre)) props[k] = v;
                        document.setProperties(props);
                        out["feature"] = featureJson(requireFeature(id));
                        out["model"] = modelJson();
                    }
                }
                if (args.contains("assembly")) {
                    const std::string assembly = args["assembly"].get<std::string>();
                    std::string folder = args.value("folder", std::string());
                    if (folder.empty()) {
                        const std::u8string parent = std::filesystem::path(std::u8string(assembly.begin(), assembly.end())).parent_path().u8string();
                        folder.assign(parent.begin(), parent.end());
                    }
                    std::string error;
                    const auto files = turning ? io::saveGearTrain(*turning, folder, assembly, error)
                                               : io::saveGearSet(placed, folder, assembly, error);
                    if (files.empty()) throw ToolError(error);
                    out["files"] = files;
                    if (turning) {
                        json joints = json::array();
                        for (const gr::TrainJoint& tj : turning->joints) {
                            joints.push_back({{"name", tj.name}, {"slides", tj.slides}, {"ratio", tj.ratio},
                                              {"driver", tj.driver < 0 ? json() : json(turning->joints[static_cast<std::size_t>(tj.driver)].name)}});
                        }
                        out["train"] = {{"input", turning->input}, {"output", turning->output}, {"ratio", turning->ratio}, {"joints", joints}};
                    }
                }
                return out;
            });
        add("gcode",
            "Runs a G-code program on the open assembly's machine: its axes (X Y Z A B C, a printer's E) each moving a joint. "
            "'text' or 'path' the program, 'dialect' linuxcnc (ISO / RS-274, default), fanuc or marlin; 'axes' [{axis, joint (id "
            "or name), scale (joint units per mm or degree, 1), offset, speed (mm/s, 200), accel (mm/s2, 2000), jerk (mm/s3, 0 = "
            "none), low, high (the travel; none: the joint's limits), mass (kg), friction (N)}]; 'rapid' (mm/s, 0: each axis at "
            "its top), 'arc_tolerance' and 'corner_tolerance' (mm, 0.01 and 0.02); 'tool' {component, tip [x y z] in its own "
            "coordinates} for the toolpath. Read as a controller reads it (G0-G3 with I J K or R, G4, G10 L2, G17-G19, G20/G21, "
            "G28, G53, G54-G59, G90/G91, G90.1/G91.1, G92, F S T, M3-M9, M30; Marlin's E, M82/M83, its settings read past) and "
            "planned as one moves (each axis's speed, acceleration and jerk, corners within their tolerance, look-ahead). Kept "
            "under 'name' (G-code) unless 'keep' is false; motion_study and motion_video take it as 'gcode'. Returns what cannot "
            "run (with lines), the warnings, its time (feed, rapid, dwell), distance, each axis's peak speed, acceleration and "
            "force and where it went, travel beyond the axes with lines, when each line starts, the toolpath's span; 'line' n "
            "the joints when line n is done ('apply' true moves the assembly there, undoable).",
            objectSchema({{"name", {{"type", "string"}}}, {"text", {{"type", "string"}}}, {"path", {{"type", "string"}}}, {"dialect", {{"type", "string"}}},
                          {"axes", {{"type", "array"}}}, {"rapid", {{"type", "number"}}}, {"arc_tolerance", {{"type", "number"}}},
                          {"corner_tolerance", {{"type", "number"}}}, {"tool", {{"type", "object"}}}, {"keep", {{"type", "boolean"}}},
                          {"line", {{"type", "integer"}}}, {"apply", {{"type", "boolean"}}}}),
            [this](const json& args) {
                namespace gc = core::gcode;
                if (document.type() != DocumentType::Assembly) throw ToolError("The open document is not an assembly");
                const std::string name = args.value("name", std::string("G-code"));
                gc::Job job = gcodeJob(name).value_or(gc::Job{});
                job.name = name;
                if (args.contains("text")) job.text = args["text"].get<std::string>();
                if (args.contains("path")) {
                    std::ifstream f(args["path"].get<std::string>(), std::ios::binary);
                    if (!f) throw ToolError("Cannot read " + args["path"].get<std::string>());
                    job.text.assign(std::istreambuf_iterator<char>(f), std::istreambuf_iterator<char>());
                }
                if (job.text.empty()) throw ToolError("No program: give 'text' or 'path'");
                if (args.contains("dialect")) {
                    const auto d = gc::dialectFrom(args["dialect"].get<std::string>());
                    if (!d) throw ToolError("No dialect " + args["dialect"].get<std::string>() + " (linuxcnc, fanuc, marlin)");
                    job.dialect = *d;
                }
                if (args.contains("axes")) {
                    job.axes.clear();
                    for (const json& a : args["axes"]) {
                        const std::string letter = a.at("axis").get<std::string>();
                        const int axis = letter.empty() ? -1 : gc::axisIndex(letter[0]);
                        if (axis < 0) throw ToolError("No axis " + letter + " (X Y Z A B C E)");
                        gc::Axis& x = job.machine.axes[axis];
                        x.speed = a.value("speed", x.speed);
                        x.accel = a.value("accel", x.accel);
                        x.jerk = a.value("jerk", x.jerk);
                        x.low = a.value("low", x.low);
                        x.high = a.value("high", x.high);
                        x.mass = a.value("mass", x.mass);
                        x.friction = a.value("friction", x.friction);
                        if (a.contains("joint")) {
                            gc::AxisJoint b;
                            b.axis = axis;
                            const json& j = a["joint"];
                            for (const core::Joint& each : document.joints()) {
                                if ((j.is_number_integer() && each.id == j.get<core::JointId>()) || (j.is_string() && each.name == j.get<std::string>())) b.joint = each.id;
                            }
                            if (b.joint == 0) throw ToolError("No joint " + j.dump() + " in the assembly");
                            b.scale = a.value("scale", 1.0);
                            b.offset = a.value("offset", 0.0);
                            job.axes.push_back(b);
                        }
                    }
                }
                job.machine.rapid = args.value("rapid", job.machine.rapid);
                job.machine.arcTolerance = std::max(1e-4, args.value("arc_tolerance", job.machine.arcTolerance));
                job.machine.cornerTolerance = std::max(0.0, args.value("corner_tolerance", job.machine.cornerTolerance));
                if (args.contains("tool")) {
                    const json& t = args["tool"];
                    job.tool = 0;
                    const json& c = t.at("component");
                    for (const auto& each : document.components()) {
                        if ((c.is_number_integer() && each.id == c.get<core::ComponentId>()) || (c.is_string() && each.name == c.get<std::string>())) job.tool = each.id;
                    }
                    if (job.tool == 0) throw ToolError("No component " + c.dump() + " in the assembly");
                    const json tip = t.value("tip", json::array({0, 0, 0}));
                    job.tip = {tip[0].get<double>(), tip[1].get<double>(), tip[2].get<double>()};
                }
                const gc::JobRun r = gc::jobRun(job, document.joints(), 30.0);
                json axes = json::array();
                const gc::Machine machine = gc::machineOf(job, document.joints());
                for (int a = 0; a < gc::kAxes; ++a) {
                    if (!r.run.used[a]) continue;
                    const auto& l = r.run.loads[a];
                    json ax{{"axis", gc::axisName(a)}, {"speed", l.speed}, {"accel", l.accel}, {"force", l.force}, {"low", l.low}, {"high", l.high}};
                    if (machine.axes[a].high > machine.axes[a].low) ax["travel"] = {machine.axes[a].low, machine.axes[a].high};
                    for (const auto& b : job.axes) {
                        if (b.axis == a) ax["joint"] = b.joint;
                    }
                    axes.push_back(ax);
                }
                json starts = json::array();
                for (std::size_t i = 0; i < r.run.lineStart.size() && i < 200; ++i) starts.push_back({{"line", r.run.lineStart[i].first}, {"t", r.run.lineStart[i].second}});
                json out{{"name", job.name},           {"dialect", gc::dialectName(job.dialect)}, {"problems", r.program.problems},
                         {"warnings", r.program.warnings}, {"moves", r.program.moves.size()},       {"lines", r.program.lines.size()},
                         {"duration", r.run.duration},   {"feed_time", r.run.feedTime},           {"rapid_time", r.run.rapidTime},
                         {"dwell_time", r.run.dwellTime}, {"distance", r.run.distance},           {"axes", axes},
                         {"overtravel", r.run.overtravel}, {"line_starts", starts}};
                if (!r.timeline.frames.empty() && job.tool != 0) {
                    std::array<double, 3> lo{1e300, 1e300, 1e300}, hi{-1e300, -1e300, -1e300};
                    int points = 0;
                    for (std::size_t k = 0; k < r.timeline.frames.size(); k += 3) {
                        if (auto p = toolTip(job, r.timeline.frames[k])) {
                            for (int i = 0; i < 3; ++i) lo[i] = std::min(lo[i], (*p)[i]), hi[i] = std::max(hi[i], (*p)[i]);
                            ++points;
                        }
                    }
                    if (points) out["toolpath"] = {{"low", lo}, {"high", hi}};
                }
                if (args.contains("line")) {
                    const int n = args["line"].get<int>();
                    const double t = gc::lineEnd(r.run, n);
                    if (t < 0) throw ToolError("Line " + std::to_string(n) + " does not move the machine");
                    const auto& f = r.timeline.frames[core::study::frameAt(r.timeline, t)];
                    const auto joints = core::study::jointsAt(document.joints(), f);
                    json js = json::array();
                    for (const auto& j : joints) {
                        for (const auto& b : job.axes) {
                            if (b.joint == j.id) js.push_back({{"id", j.id}, {"name", j.name}, {"value", j.value}});
                        }
                    }
                    const auto at = gc::at(r.run, t);
                    json pos = json::object();
                    for (int a = 0; a < gc::kAxes; ++a) {
                        if (r.run.used[a]) pos[gc::axisName(a)] = at.at[a];
                    }
                    out["at_line"] = {{"line", n}, {"t", t}, {"axes", pos}, {"joints", js}};
                    if (args.value("apply", false)) history.execute(document, std::make_unique<core::SetJointsCommand>(joints, "G-code line " + std::to_string(n)));
                }
                if (args.value("keep", true)) {
                    auto properties = document.properties();
                    properties[std::string(gc::kJobProperty) + job.name] = gc::jobText(job);
                    if (!history.execute(document, std::make_unique<core::SetRouteCommand>(document.components(), document.mates(), properties, "G-code " + job.name)))
                        throw ToolError("The G-code job could not be kept");
                    out["kept"] = true;
                }
                return out;
            });
        add("motion_study",
            "A motion study of the open assembly: its joints driven over time by a drive train's move ('drive', a kept one; "
            "'profile' as for motion_sizing: element, distance, speed, accel, ramp, jerk, dwell, back, cycles, run) through "
            "'bindings' [{joint (id or name), element (a tag of the drive), quantity ('position': its output's travel in mm or "
            "degrees, 'angle': its input shaft's turning in degrees), scale (joint units per mm or degree, 1), offset}], or "
            "through its poses ('poses': true), or by a robot program ('program', as robot_program keeps it), or by a G-code job ('gcode', as the gcode tool keeps it), at 'fps' (30). 'name' (Study) keeps it with 'keep'; with only 'name' the kept one "
            "is taken. Returns its duration and frames; 'at' (s) the joints and the drive's values then; 'collisions' every "
            "pair of components that run into each other during it (not those that already touch as assembled), with when "
            "(from, to); 'rolls' [{component, point, direction (its axis), diameter (as drawn)}] grow with the winder's diameter; "
            "'belts' [{element, a, b (pulley centres), normal, radius, scale, marks [components on the belt]}] carry their marks "
            "round with the element's travel; 'sensors' each sensor's switching through it (when it comes on and goes off, from the geometry, a "
            "sensor on a moving part going with it) and its state at the end; or with "
            "(from, to) - the whole motion checked frame by "
            "frame.",
            objectSchema({{"name", {{"type", "string"}}}, {"drive", {{"type", "string"}}}, {"profile", {{"type", "object"}}},
                          {"bindings", {{"type", "array"}}}, {"poses", {{"type", "boolean"}}}, {"fps", {{"type", "number"}}},
                          {"program", {{"type", "string"}}}, {"gcode", {{"type", "string"}}}, {"keep", {{"type", "boolean"}}}, {"at", {{"type", "number"}}}, {"collisions", {{"type", "boolean"}}},
                          {"sensors", {{"type", "boolean"}}}, {"rolls", {{"type", "array"}}}, {"belts", {{"type", "array"}}}}),
            [this](const json& args) {
                if (document.type() != DocumentType::Assembly) throw ToolError("The open document is not an assembly");
                const core::study::Study study = studyFrom(args);
                const core::study::Timeline line = timelineOf(study);
                if (!line.problems.empty()) throw ToolError(line.problems.front());
                json out{{"name", study.name}, {"duration", line.duration}, {"frames", line.frames.size()}, {"fps", study.fps},
                         {"element", line.element}, {"warnings", line.warnings}};
                if (args.contains("at")) {
                    const auto& f = line.frames[core::study::frameAt(line, args["at"].get<double>())];
                    json joints = json::array();
                    for (const core::Joint& j : core::study::jointsAt(document.joints(), f)) joints.push_back({{"id", j.id}, {"name", j.name}, {"value", j.value}});
                    out["at"] = {{"t", f.t}, {"joints", joints}, {"position", f.position}, {"speed", f.speed}, {"motorSpeed", f.motorSpeed},
                                 {"motorTorque", f.motorTorque}, {"diameter", f.diameter}, {"line", f.line}};
                }
                if (args.value("collisions", false)) out["collisions"] = studyCollisions(line);
                if (args.value("sensors", false)) out["sensors"] = studySensors(line);
                if (args.value("keep", false)) {
                    auto properties = document.properties();
                    properties[std::string(core::study::kStudyProperty) + study.name] = core::study::studyText(study);
                    if (!history.execute(document, std::make_unique<core::SetRouteCommand>(document.components(), document.mates(), properties,
                                                                                         "Study " + study.name))) {
                        throw ToolError("The study could not be kept");
                    }
                    out["kept"] = true;
                }
                return out;
            });
        add("motion_video",
            "Films a motion study of the open assembly (one kept under 'name', or given as for motion_study): every frame drawn "
            "(shaded, with edges) at 'width' x 'height' (1280 x 720), the camera 'fixed' (isometric, the whole motion in view) or "
            "'orbit' (going round the model by 'orbit' degrees, 90, over the film), turned first by 'turn' degrees about the vertical (0), written to 'path': .mp4 (H.264), .webm or .gif "
            "through ffmpeg, or a folder of PNG pictures (frame_00001.png...). 'every' takes every n-th frame (1); 'overlay' (true) "
            "writes the time and the drive's values (position, speed, motor speed, torque, power) in the picture. 'view' films "
            "through a camera of the cell (see camera) instead: its lens, where it stands (or rides). Returns the frames written.",
            objectSchema({{"name", {{"type", "string"}}}, {"drive", {{"type", "string"}}}, {"profile", {{"type", "object"}}},
                          {"bindings", {{"type", "array"}}}, {"poses", {{"type", "boolean"}}}, {"fps", {{"type", "number"}}},
                          {"program", {{"type", "string"}}}, {"gcode", {{"type", "string"}}}, {"path", {{"type", "string"}}}, {"width", {{"type", "integer"}}}, {"height", {{"type", "integer"}}},
                          {"camera", {{"type", "string"}, {"enum", {"fixed", "orbit"}}}}, {"orbit", {{"type", "number"}}}, {"turn", {{"type", "number"}}},
                          {"every", {{"type", "integer"}}}, {"overlay", {{"type", "boolean"}}}, {"view", {{"type", "string"}}}}, {"path"}),
            [this](const json& args) {
                if (document.type() != DocumentType::Assembly) throw ToolError("The open document is not an assembly");
                const core::study::Study study = studyFrom(args);
                const core::study::Timeline line = timelineOf(study);
                if (!line.problems.empty()) throw ToolError(line.problems.front());
                const int width = std::clamp(args.value("width", 1280), 16, 7680) & ~1, height = std::clamp(args.value("height", 720), 16, 4320) & ~1;
                const int every = std::max(1, args.value("every", 1));
                const std::string path = args["path"].get<std::string>();
                const std::string ext = std::filesystem::path(path).extension().string();
                std::unique_ptr<view::FrameSink> sink;
                if (ext == ".mp4" || ext == ".webm" || ext == ".gif") {
                    sink = view::ffmpegVideo(path, width, height, study.fps / every);
                    if (!sink) throw ToolError("ffmpeg is not installed: give a folder for PNG pictures instead");
                } else {
                    sink = view::pngSequence(path);
                }
                const auto built = assemblyBuilder.build(document);
                const bool orbit = args.value("camera", std::string("fixed")) == "orbit";
                const double sweep = args.value("orbit", 90.0);
                const double baseTurn = args.value("turn", 0.0);
                std::optional<core::robot::CellCamera> cellCamera;
                if (args.contains("view")) {
                    for (const auto& c : io::camerasOf(document)) {
                        if (c.name == args["view"].get<std::string>()) cellCamera = c;
                    }
                    if (!cellCamera) throw ToolError("No camera " + args["view"].get<std::string>() + " in the assembly");
                }
                view::Style style;
                style.background = 0xFFF4F5F7;
                // The camera fitted to the whole motion: the meshes of its first, middle and last frames together.
                geom::Mesh span;
                for (const std::size_t k : {std::size_t(0), line.frames.size() / 2, line.frames.size() - 1}) {
                    std::vector<core::Component> now = core::study::componentsAt(document.components(), document.joints(), line.frames[k]);
                    const auto m = view::posedMesh(built, document.components(), now);
                    span.positions.insert(span.positions.end(), m.positions.begin(), m.positions.end());
                }
                // A G-code job: its program for the line in the picture, the tool's tip in every frame.
                const auto gjob = study.gcode.empty() ? std::nullopt : gcodeJob(study.gcode);
                const core::gcode::Program gprogram = gjob ? core::gcode::parse(gjob->text, gjob->dialect) : core::gcode::Program{};
                std::vector<std::array<double, 3>> trail;
                if (gjob && gjob->tool != 0) {
                    for (const auto& fr : line.frames) {
                        if (auto p = toolTip(*gjob, fr)) trail.push_back(*p);
                    }
                }
                // The sensors through it: green while on, their states in the picture.
                const auto sensorsHere = io::sensorsOf(document);
                std::vector<geom::SensorTrack> tracks;
                if (!sensorsHere.empty()) {
                    std::vector<std::vector<core::Component>> frames;
                    for (const auto& fr : line.frames) {
                        auto now = core::study::componentsAt(document.components(), document.joints(), fr);
                        core::study::putAwayHidden(now, document.components());
                        frames.push_back(std::move(now));
                    }
                    std::map<core::ComponentId, std::string> materials;
                    for (const auto& c : document.components()) materials[c.id] = io::materialOf(document, c.id);
                    tracks = geom::sensorTimeline(built, document.components(), frames, sensorsHere, materials);
                }
                int written = 0;
                for (std::size_t k = 0; k < line.frames.size(); k += every) {
                    std::vector<core::Component> now = core::study::componentsAt(document.components(), document.joints(), line.frames[k]);
                    geom::Mesh mesh = view::posedMesh(built, document.components(), now);
                    std::vector<core::ComponentId> lit;
                    for (std::size_t i = 0; i < tracks.size(); ++i) {
                        if (k < tracks[i].on.size() && tracks[i].on[k]) lit.push_back(sensorsHere[i].component);
                    }
                    view::tintParts(mesh, built, lit, 0xFF2CA02C);
                    std::vector<std::uint32_t> picture;
                    if (cellCamera) {
                        core::study::putAwayHidden(now, document.components());
                        const auto c = io::cameraNow(*cellCamera, document.components(), now);
                        view::CameraView v{c.position, c.target, c.up, c.fieldOfView, width, height, c.nearest, c.farthest};
                        picture = view::renderCamera(mesh, built.parts, v, partColors(built)).color;
                    } else {
                        const double turn = baseTurn + (orbit && line.duration > 0.0 ? sweep * line.frames[k].t / line.duration : 0.0);
                        const auto cam = view::fitCamera(span, width, height, view::isometricRotation(), turn, 0.1);
                        picture = view::renderPicture(mesh, cam, width, height, style);
                    }
                    if (gjob && !trail.empty()) {
                        // The toolpath: all of it faint, what is done strong, the tool's tip a dot.
                        const auto cam = cellCamera ? std::optional<view::Camera>() : std::optional<view::Camera>(view::fitCamera(span, width, height,
                                                                                         view::isometricRotation(), baseTurn + (orbit && line.duration > 0.0 ? sweep * line.frames[k].t / line.duration : 0.0), 0.1));
                        if (cam) {
                            const auto plot = [&](int x, int y, std::uint32_t color, int r) {
                                for (int dy = -r; dy <= r; ++dy)
                                    for (int dx = -r; dx <= r; ++dx) {
                                        const int px = x + dx, py = y + dy;
                                        if (px >= 0 && py >= 0 && px < width && py < height) picture[static_cast<std::size_t>(py) * width + px] = color;
                                    }
                            };
                            const auto seg = [&](const std::array<double, 3>& a, const std::array<double, 3>& b, std::uint32_t color, int r) {
                                const auto va = cam->toView({static_cast<float>(a[0]), static_cast<float>(a[1]), static_cast<float>(a[2])});
                                const auto vb = cam->toView({static_cast<float>(b[0]), static_cast<float>(b[1]), static_cast<float>(b[2])});
                                const float ax = cam->cx + va.x * cam->scale, ay = cam->cy - va.y * cam->scale;
                                const float bx = cam->cx + vb.x * cam->scale, by = cam->cy - vb.y * cam->scale;
                                const int steps = std::max(1, static_cast<int>(std::max(std::fabs(bx - ax), std::fabs(by - ay))));
                                for (int q = 0; q <= steps; ++q) {
                                    const float u = static_cast<float>(q) / steps;
                                    plot(static_cast<int>(ax + (bx - ax) * u), static_cast<int>(ay + (by - ay) * u), color, r);
                                }
                            };
                            const int thick = std::max(0, height / 500);
                            for (std::size_t q = 1; q < trail.size(); ++q) seg(trail[q - 1], trail[q], q <= k ? 0xFFE06A10 : 0xFFB0B8C8, q <= k ? thick + 1 : thick);
                            if (k < trail.size()) {
                                const auto v = cam->toView({static_cast<float>(trail[k][0]), static_cast<float>(trail[k][1]), static_cast<float>(trail[k][2])});
                                plot(static_cast<int>(cam->cx + v.x * cam->scale), static_cast<int>(cam->cy - v.y * cam->scale), 0xFFD02020, thick + 4);
                            }
                        }
                    }
                    if (args.value("overlay", true)) {
                        const auto& f = line.frames[k];
                        char a[96], b[96], c[96];
                        std::snprintf(a, sizeof a, "%s  T %.2f S", study.name.c_str(), f.t);
                        std::vector<std::string> lines{a};
                        if (!study.drive.empty()) {
                            std::snprintf(b, sizeof b, "%s %.1f %s  V %.3f %s", line.element.c_str(), f.position, line.linear ? "MM" : "REV", f.speed,
                                          line.linear ? "M/S" : "MIN-1");
                            std::snprintf(c, sizeof c, "MOTOR %.0f MIN-1  %.2f NM  %.2f KW", f.motorSpeed, f.motorTorque, f.motorPower / 1000.0);
                            lines.push_back(b);
                            lines.push_back(c);
                            if (f.diameter > 0.0) {
                                char d[96];
                                std::snprintf(d, sizeof d, "D %.1f MM  T %.0f N", f.diameter, f.tension);
                                lines.push_back(d);
                            }
                        }
                        if (gjob && f.line > 0) {
                            char g[160];
                            std::string code = f.line - 1 < static_cast<int>(gprogram.lines.size()) ? gprogram.lines[f.line - 1] : std::string();
                            for (auto& ch : code) ch = static_cast<char>(std::toupper(static_cast<unsigned char>(ch)));
                            if (code.size() > 48) code = code.substr(0, 48);
                            std::snprintf(g, sizeof g, "N%d  %s", f.line, code.c_str());
                            lines.push_back(g);
                            std::snprintf(g, sizeof g, "F %.0f MM/MIN", f.speed * 60.0);
                            lines.push_back(g);
                        }
                        if (!tracks.empty()) {
                            std::string sensorLine = "SENSORS";
                            for (std::size_t i = 0; i < tracks.size(); ++i) {
                                sensorLine += "  " + sensorsHere[i].sensor.tag + (k < tracks[i].on.size() && tracks[i].on[k] ? " ON" : " OFF");
                            }
                            lines.push_back(sensorLine);
                        }
                        view::drawText(picture, width, height, width / 60, height / 40, lines, std::max(1, height / 360));
                    }
                    if (!sink->add(picture, width, height)) throw ToolError(sink->error());
                    ++written;
                }
                if (!sink->finish()) throw ToolError(sink->error().empty() ? "The video could not be finished" : sink->error());
                return json{{"path", path}, {"frames", written}, {"duration", line.duration}, {"size", {width, height}}};
            });
        add("camera",
            "Sets, lists or removes a camera of the open assembly - a vision system's camera for robot simulations. 'name'; "
            "'position' and 'target' [x, y, z] (mm, the assembly's: Y up) where it stands and what it looks at; 'up' [x, y, z] "
            "which way the picture's top is (0 0 -1); 'fov' its lens, degrees top to bottom (60); 'width' x 'height' its "
            "picture (640 x 480); 'near' and 'far' mm it sees between (50, 5000); 'mount' a component it rides on (a robot's "
            "flange: as it stands now); 'depth' true for a 3D camera. 'remove' true removes it; no 'name' lists them. "
            "camera_image takes its picture; motion_video 'view' films through it.",
            objectSchema({{"name", {{"type", "string"}}}, {"position", {{"type", "array"}}}, {"target", {{"type", "array"}}}, {"up", {{"type", "array"}}},
                          {"fov", {{"type", "number"}}}, {"width", {{"type", "integer"}}}, {"height", {{"type", "integer"}}}, {"near", {{"type", "number"}}},
                          {"far", {{"type", "number"}}}, {"mount", {{"type", "string"}}}, {"depth", {{"type", "boolean"}}}, {"remove", {{"type", "boolean"}}}}),
            [this](const json& args) {
                namespace rb = core::robot;
                const auto list = [&] {
                    json out = json::array();
                    for (const auto& c : io::camerasOf(document)) {
                        out.push_back({{"name", c.name}, {"position", c.position}, {"target", c.target}, {"up", c.up}, {"fov", c.fieldOfView},
                                       {"width", c.width}, {"height", c.height}, {"near", c.nearest}, {"far", c.farthest}, {"mount", c.mount}, {"depth", c.depth}});
                    }
                    return out;
                };
                if (!args.contains("name")) return json{{"cameras", list()}};
                const std::string name = args["name"].get<std::string>();
                const std::string key = std::string(rb::kCameraProperty) + name;
                auto properties = document.properties();
                if (args.value("remove", false)) {
                    if (!properties.erase(key)) throw ToolError("No camera " + name);
                } else {
                    rb::CellCamera c;
                    if (properties.count(key)) {
                        if (auto old = rb::cameraFromText(properties[key])) c = *old;
                    }
                    c.name = name;
                    const auto triple = [&](const char* k, std::array<double, 3>& into) {
                        if (!args.contains(k)) return;
                        const auto v = args[k].get<std::vector<double>>();
                        if (v.size() < 3) throw ToolError(std::string("'") + k + "' is x, y, z");
                        into = {v[0], v[1], v[2]};
                    };
                    triple("position", c.position);
                    triple("target", c.target);
                    triple("up", c.up);
                    c.fieldOfView = args.value("fov", c.fieldOfView);
                    c.width = args.value("width", c.width);
                    c.height = args.value("height", c.height);
                    c.nearest = args.value("near", c.nearest);
                    c.farthest = args.value("far", c.farthest);
                    c.mount = args.value("mount", c.mount);
                    c.depth = args.value("depth", c.depth);
                    if (!c.mount.empty() && std::none_of(document.components().begin(), document.components().end(),
                                                         [&](const core::Component& x) { return x.name == c.mount; }))
                        throw ToolError("No component " + c.mount + " to mount the camera on");
                    properties[key] = rb::cameraText(*rb::cameraFromText(rb::cameraText(c)));
                }
                history.execute(document, std::make_unique<core::SetRouteCommand>(document.components(), document.mates(), properties, "Camera " + name));
                return json{{"cameras", list()}};
            });
        add("camera_image",
            "Takes a picture with a camera of the open assembly ('name'; see camera): as the assembly stands, or at 't' "
            "seconds into robot program 'program' (or a kept motion study 'study'). Writes 'path' (.png); a 3D camera's "
            "'depth' (16-bit PNG, mm along its axis) and 'points' (.ply point cloud, the assembly's mm, every 'step'-th "
            "pixel). Returns what it sees - each component's pixels and where its seen surface lies (middle, low and high "
            "corners, mm): a vision system finding parts.",
            objectSchema({{"name", {{"type", "string"}}}, {"path", {{"type", "string"}}}, {"depth", {{"type", "string"}}}, {"points", {{"type", "string"}}},
                          {"step", {{"type", "integer"}}}, {"program", {{"type", "string"}}}, {"study", {{"type", "string"}}}, {"t", {{"type", "number"}}}},
                         {"name"}),
            [this](const json& args) {
                if (document.type() != DocumentType::Assembly) throw ToolError("The open document is not an assembly");
                std::optional<core::robot::CellCamera> camera;
                for (const auto& c : io::camerasOf(document)) {
                    if (c.name == args["name"].get<std::string>()) camera = c;
                }
                if (!camera) throw ToolError("No camera " + args["name"].get<std::string>() + " in the assembly");
                std::vector<core::Component> now = document.components();
                if (args.contains("program") || args.contains("study")) {
                    json studyArgs = json::object();
                    if (args.contains("program")) studyArgs["program"] = args["program"];
                    if (args.contains("study")) studyArgs["name"] = args["study"];
                    const core::study::Study study = studyFrom(studyArgs);
                    const core::study::Timeline line = timelineOf(study);
                    if (!line.problems.empty()) throw ToolError(line.problems.front());
                    if (!line.frames.empty()) {
                        const std::size_t k = core::study::frameAt(line, args.value("t", 0.0));
                        now = core::study::componentsAt(document.components(), document.joints(), line.frames[k]);
                    }
                }
                core::study::putAwayHidden(now, document.components());
                const auto built = assemblyBuilder.build(document);
                const geom::Mesh mesh = view::posedMesh(built, document.components(), now);
                const auto c = io::cameraNow(*camera, document.components(), now);
                const view::CameraView v{c.position, c.target, c.up, c.fieldOfView, c.width, c.height, c.nearest, c.farthest};
                const auto image = view::renderCamera(mesh, built.parts, v, partColors(built));
                json out{{"camera", c.name}, {"size", {image.width, image.height}}, {"position", c.position}, {"target", c.target}};
                if (args.contains("path")) {
                    if (!view::writePng(image.color, image.width, image.height, args["path"].get<std::string>())) throw ToolError("Cannot write " + args["path"].get<std::string>());
                    out["path"] = args["path"];
                }
                if (args.contains("depth")) {
                    if (!view::writePng16(view::depthImage16(image), image.width, image.height, args["depth"].get<std::string>()))
                        throw ToolError("Cannot write " + args["depth"].get<std::string>());
                    out["depth"] = args["depth"];
                }
                if (args.contains("points")) {
                    std::ofstream ply(args["points"].get<std::string>(), std::ios::binary);
                    ply << view::pointCloudPly(image, std::max(1, args.value("step", 2)));
                    if (!ply) throw ToolError("Cannot write " + args["points"].get<std::string>());
                    out["points"] = args["points"];
                }
                json seen = json::array();
                for (const auto& s : view::seenParts(image, built.parts.size())) {
                    const auto* comp = document.findComponent(built.parts[s.part].component);
                    seen.push_back({{"name", comp ? comp->name : std::string()}, {"pixels", s.pixels}, {"centre", s.centre}, {"low", s.low}, {"high", s.high}});
                }
                out["seen"] = seen;
                return out;
            });
        add("robots",
            "The robot library: industrial robots from the ROS-Industrial project (KUKA, ABB, FANUC: kinematics, limits, "
            "speeds and 3D models; Apache-2.0 or BSD), each with its id, maker, name, payload (kg), reach (mm) and licence. "
            "'library' is another folder of robots (robot.json and a mesh per link); else the program's own.",
            objectSchema({{"library", {{"type", "string"}}}, {"maker", {{"type", "string"}}}}), [this](const json& args) {
                json list = json::array();
                for (const auto& r : io::robotLibrary(robotLibraryFolder(args))) {
                    if (args.contains("maker") && r.maker != args["maker"].get<std::string>()) continue;
                    list.push_back({{"id", r.id}, {"maker", r.maker}, {"name", r.name}, {"payload", r.payload}, {"reach", r.reach}, {"licence", r.licence}});
                }
                return json{{"robots", list}, {"count", list.size()}};
            });
        add("place_robot",
            "Places a robot from the library in the open assembly: a mesh component per link, a joint per axis (A1..A6 for "
            "KUKA, J1..J6 for FANUC, axis 1..6 for ABB; a passive linkage joint follows its axis), its base at 'position' "
            "(mm, on the floor: the world's Y is up) turned 'turn' degrees about the vertical. 'name' (R1) names it; its "
            "meshes are copied into 'folder' (beside the assembly). Returns its components and joints.",
            objectSchema({{"id", {{"type", "string"}}}, {"name", {{"type", "string"}}}, {"position", {{"type", "array"}}},
                          {"turn", {{"type", "number"}}}, {"folder", {{"type", "string"}}}, {"library", {{"type", "string"}}}},
                         {"id"}),
            [this](const json& args) {
                if (document.type() != DocumentType::Assembly) throw ToolError("A robot is placed in an assembly");
                return placeRobotFrom(robotLibraryFolder(args) + "/" + args["id"].get<std::string>(), args);
            });
        add("import_urdf",
            "Reads a ROS robot description (a .urdf or .xacro file: xacro expanded with 'args' {name: value}; package:// "
            "meshes, STL or COLLADA, found in the ROS packages around the file or in 'packages' folders) and places it in the "
            "open assembly like place_robot: a mesh component per body (fixed links merged), a joint per moving joint keeping "
            "its URDF name, mimic joints following theirs. 'folder' keeps the robot (robot.json and its meshes). Returns what "
            "place_robot does, and the warnings.",
            objectSchema({{"path", {{"type", "string"}}}, {"args", {{"type", "object"}}}, {"packages", {{"type", "array"}}}, {"name", {{"type", "string"}}},
                          {"position", {{"type", "array"}}}, {"turn", {{"type", "number"}}}, {"folder", {{"type", "string"}}}},
                         {"path"}),
            [this](const json& args) {
                if (document.type() != DocumentType::Assembly) throw ToolError("A robot is placed in an assembly");
                geom::UrdfOptions options;
                if (args.contains("args")) {
                    for (const auto& [k, v] : args["args"].items()) options.args[k] = v.is_string() ? v.get<std::string>() : v.dump();
                }
                if (args.contains("packages")) {
                    for (const auto& f : args["packages"]) options.packageFolders.push_back(f.get<std::string>());
                }
                std::string error;
                const auto robot = geom::readUrdf(args["path"].get<std::string>(), options, &error);
                if (!robot) throw ToolError(error);
                const std::filesystem::path keep = std::filesystem::path(args.value("folder", (std::filesystem::temp_directory_path() / "ctrl3d_robots").string())) /
                                                   ("urdf_" + robot->model.id);
                if (!geom::writeRobotMeshes(*robot, keep.string(), &error) || !io::saveRobot(robot->model, keep.string(), &error)) throw ToolError(error);
                json out = placeRobotFrom(keep.string(), args);
                out["warnings"] = robot->warnings;
                out["bodies"] = robot->model.links;
                return out;
            });
        add("export_ros",
            "Writes the open assembly as a ROS 2 description package in 'folder': urdf/<name>.urdf (a link per component, its "
            "mesh in metres, a joint per joint - limits, couplings as mimic joints; a robot's joints keep their URDF names), "
            "meshes, package.xml, CMakeLists.txt, launch/display.launch.py (RViz with joint sliders) and "
            "launch/ctrl3d_bridge.launch.py (rosbridge for ctrl3CAD's live link). Z is up in ROS. Returns the files and the joints.",
            objectSchema({{"folder", {{"type", "string"}}}, {"name", {{"type", "string"}}}}, {"folder"}),
            [this](const json& args) {
                if (document.type() != DocumentType::Assembly) throw ToolError("Only an assembly is written as a ROS package");
                const auto built = assemblyBuilder.build(document);
                geom::RosExportOptions options;
                options.name = args.value("name", document.name().empty() ? std::string("ctrl3d_assembly") : document.name());
                const auto names = io::rosNamesOf(document);
                options.linkNames = names.links;
                options.jointNames = names.joints;
                std::string error;
                const auto exported = geom::writeRosPackage(document, built, args["folder"].get<std::string>(), options, &error);
                if (!exported) throw ToolError(error);
                return json{{"package", geom::rosName(options.name)}, {"urdf", exported->urdfPath}, {"links", exported->links},
                            {"joints", exported->joints}, {"jointNames", exported->jointNames}, {"warnings", exported->warnings}};
            });
        add("robot_program",
            "Writes or changes a robot program kept in the open assembly ('name', Main) for a placed robot ('robot', R1) and runs "
            "it. 'points' [{name, axes}] sets taught points (axes in degrees, the robot's order); 'teach' [names] keeps where "
            "the robot stands now as those points; 'steps' [{type: PTP|LIN|CIRC|WAIT|GRIP|RELEASE|OUT|MESSAGE|PAUSE|WAITIN|CALL|SHOW|HIDE|PLACE|HOME, point, via (CIRC), "
            "speed (PTP %, LIN and CIRC mm/s), blend (approximation, mm), seconds (WAIT; GRIP and RELEASE 0.3), part (GRIP: a "
            "component's name, carried on the flange until RELEASE; SHOW and HIDE: a part appearing or going in the simulation, "
            "one first shown starting hidden), output (OUT, GRIP; WAITIN: the input), value, text (MESSAGE and "
            "PAUSE: shown to the operator), program (CALL: another program of the robot, run there and back; PAUSE and WAITIN "
            "'seconds': how long the simulation waits for them), pose [x, y, z, a, b, c] and relative (PLACE: a part put there in the "
            "simulation, the assembly's mm and degrees about X Y Z, or moved by it), HOME (PTP to the point HOME, all axes 0 without one; "
            "'seconds': how long the simulation waits for them), comment, tool, base}] replaces the steps; 'tool' [x, y, "
            "z, a, b, c] the TCP on the flange; 'base' [x, y, z, a, b, c] the work frame in the robot's base; 'tools' and 'bases' "
            "[{name, frame: [x, y, z, a, b, c]}] more of them by name, a move's 'tool' and 'base' choosing one; 'accel' (% of the axes'), 'linear_accel' (mm/s2); 'external' [{joint, role: rail | "
            "positioner}] joints of the assembly moving with the robot (a rail it rides on, a turntable its work turns on), their values "
            "after the robot's axes in each point (E1, E2...), LIN and CIRC then relative to the work. Returns the program and its "
            "run: duration, each step's start and end, problems (out of reach, axis limits) and warnings (singularities, "
            "axes too fast). motion_study and motion_video with 'program' play and film it.",
            objectSchema({{"name", {{"type", "string"}}}, {"robot", {{"type", "string"}}}, {"points", {{"type", "array"}}}, {"teach", {{"type", "array"}}},
                          {"steps", {{"type", "array"}}}, {"tool", {{"type", "array"}}}, {"accel", {{"type", "number"}}}, {"linear_accel", {{"type", "number"}}},
                          {"external", {{"type", "array"}}}, {"tools", {{"type", "array"}}}, {"bases", {{"type", "array"}}}}),
            [this](const json& args) {
                namespace rb = core::robot;
                if (document.type() != DocumentType::Assembly) throw ToolError("A robot program belongs to an assembly");
                const std::string name = args.value("name", std::string("Main"));
                rb::Program program;
                program.name = name;
                const auto key = std::string(rb::kProgramProperty) + name;
                if (const auto kept = document.properties().find(key); kept != document.properties().end()) {
                    if (auto p = rb::programFromText(kept->second)) program = *p;
                }
                program.robot = args.value("robot", program.robot);
                std::optional<io::PlacedRobot> placed;
                for (const auto& r : io::robotsOf(document)) {
                    if (r.name == program.robot) placed = r;
                }
                if (!placed) throw ToolError("No robot " + program.robot + " in the assembly");
                std::string error;
                const auto model = io::loadRobot(placed->folder, &error);
                if (!model) throw ToolError(error);
                if (args.contains("tool")) {
                    const auto t = args["tool"].get<std::vector<double>>();
                    if (t.size() < 6) throw ToolError("'tool' is x, y, z, a, b, c");
                    program.tool = rb::fromRpy(t[0], t[1], t[2], t[5], t[4], t[3]);
                } else if (document.properties().count(key) == 0) {
                    program.tool = placed->tool;  // a new program: the robot's own tool
                }
                program.accel = args.value("accel", program.accel);
                program.linearAccel = args.value("linear_accel", program.linearAccel);
                // More tools and work frames by name: [{name, frame: [x, y, z, a, b, c]}].
                const auto namedFrames = [&](const char* key, std::vector<rb::NamedFrame>& into) {
                    if (!args.contains(key)) return;
                    into.clear();
                    for (const json& f : args[key]) {
                        const auto v = f.value("frame", std::vector<double>{0, 0, 0, 0, 0, 0});
                        if (v.size() < 6) throw ToolError(std::string("'") + key + "' frames are x, y, z, a, b, c");
                        into.push_back({f.at("name").get<std::string>(), rb::fromRpy(v[0], v[1], v[2], v[5], v[4], v[3])});
                    }
                };
                namedFrames("tools", program.tools);
                namedFrames("bases", program.bases);
                if (args.contains("base")) {
                    const auto t = args["base"].get<std::vector<double>>();
                    if (t.size() < 6) throw ToolError("'base' is x, y, z, a, b, c");
                    program.base = rb::fromRpy(t[0], t[1], t[2], t[5], t[4], t[3]);
                }
                if (args.contains("external")) {
                    program.externals.clear();
                    for (const json& e : args["external"]) {
                        const std::string joint = e.is_string() ? e.get<std::string>() : e.value("joint", std::string());
                        if (std::none_of(document.joints().begin(), document.joints().end(), [&](const core::Joint& j) { return j.name == joint; }))
                            throw ToolError("No joint " + joint + " in the assembly");
                        program.externals.push_back({joint, e.is_string() || e.value("role", std::string("rail")) != "positioner"});
                    }
                }
                const auto setPoint = [&](const std::string& n, std::vector<double> axes) {
                    for (auto& p : program.points) {
                        if (p.name == n) {
                            p.axes = std::move(axes);
                            return;
                        }
                    }
                    program.points.push_back({n, std::move(axes)});
                };
                if (args.contains("points")) {
                    for (const json& p : args["points"]) setPoint(p.at("name").get<std::string>(), p.at("axes").get<std::vector<double>>());
                }
                if (args.contains("teach")) {
                    for (const json& n : args["teach"]) setPoint(n.get<std::string>(), io::programAxes(document, program, *placed, *model));
                }
                if (args.contains("steps")) {
                    program.steps.clear();
                    for (const json& j : args["steps"]) {
                        rb::ProgramStep st;
                        std::string type = j.value("type", std::string("PTP"));
                        for (char& c : type) c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
                        if (type == "WAITTIME") type = "WAIT";
                        if (type == "WAITINPUT" || type == "WAIT_INPUT" || type == "WAITDI") type = "WAITIN";
                        if (type == "MSG") type = "MESSAGE";
                        if (type == "STOP" || type == "HALT") type = "PAUSE";
                        if (!rb::stepTypeFromString(type, st.type)) throw ToolError("Unknown step type " + type);
                        st.point = j.value("point", std::string());
                        st.via = j.value("via", std::string());
                        st.speed = j.value("speed", st.type == rb::StepType::PTP ? 100.0 : 250.0);
                        st.blend = j.value("blend", 0.0);
                        st.seconds = j.value("seconds", 0.0);
                        st.part = j.value("part", std::string());
                        st.output = j.value("output", j.value("input", 1));
                        st.text = j.value("text", j.value("program", std::string()));
                        if (st.type == rb::StepType::Place) {
                            const auto pose = j.value("pose", std::vector<double>{});
                            if (pose.size() < 3) throw ToolError("Step " + std::to_string(program.steps.size() + 1) + ": PLACE needs 'pose' [x, y, z, a, b, c]");
                            std::ostringstream t;
                            for (std::size_t k = 0; k < 6; ++k) t << (k ? " " : "") << (k < pose.size() ? pose[k] : 0.0);
                            st.text = t.str();
                        }
                        if (st.type == rb::StepType::Call && st.text.empty()) throw ToolError("Step " + std::to_string(program.steps.size() + 1) + ": CALL needs 'program'");
                        st.value = st.type == rb::StepType::Place ? j.value("relative", false) : j.value("value", true);
                        st.comment = j.value("comment", std::string());
                        st.tool = j.value("tool", std::string());
                        st.base = j.value("base", std::string());
                        const auto known = [](const std::vector<rb::NamedFrame>& list, const std::string& name) {
                            return name.empty() || std::any_of(list.begin(), list.end(), [&](const rb::NamedFrame& f) { return f.name == name; });
                        };
                        if (!known(program.tools, st.tool)) throw ToolError("No tool '" + st.tool + "' in the program ('tools')");
                        if (!known(program.bases, st.base)) throw ToolError("No work frame '" + st.base + "' in the program ('bases')");
                        if ((st.type == rb::StepType::PTP || st.type == rb::StepType::LIN || st.type == rb::StepType::CIRC) && !program.find(st.point)) {
                            throw ToolError("Step " + std::to_string(program.steps.size() + 1) + ": no point " + st.point);
                        }
                        if (st.type == rb::StepType::CIRC && !program.find(st.via)) throw ToolError("Step " + std::to_string(program.steps.size() + 1) + ": no via point " + st.via);
                        program.steps.push_back(st);
                    }
                }
                // Cartesian points follow their frames, the base and the tool.
                const auto lost = rb::solveFramedPoints(*model, program);
                auto properties = document.properties();
                properties[key] = rb::programText(program);
                history.execute(document, std::make_unique<core::SetRouteCommand>(document.components(), document.mates(), properties, "Robot program " + name));
                std::string extError;
                const auto externals = io::externalAxesOf(document, program, *placed, &extError);
                if (externals.size() != program.externals.size()) throw ToolError(extError);
                const auto run = rb::runProgram(*model, program, io::programsOf(document), io::programAxes(document, program, *placed, *model), 0.01, externals,
                                                io::conveyorSetups(document), io::dropOntoBelts(document, *placed, *model, program.tool));
                json points = json::array(), steps = json::array();
                for (const auto& p : program.points) {
                    const auto tcp = rb::flangePose(*model, p.axes) * program.tool;
                    const auto abc = rb::toRpy(tcp);
                    json jp{{"name", p.name}, {"axes", p.axes}, {"pose", {tcp.m[3], tcp.m[7], tcp.m[11], abc[2], abc[1], abc[0]}}};
                    if (p.cartesian) jp["frame"] = p.frame.empty() ? std::string("base") : p.frame;
                    points.push_back(jp);
                }
                for (std::size_t i = 0; i < program.steps.size(); ++i) {
                    const auto& st = program.steps[i];
                    json j{{"type", rb::toString(st.type)}, {"point", st.point}, {"speed", st.speed}, {"blend", st.blend}};
                    if (!st.via.empty()) j["via"] = st.via;
                    if (st.type == rb::StepType::Wait) j["seconds"] = st.seconds;
                    if (!st.part.empty()) j["part"] = st.part;
                    if (!st.text.empty()) j[st.type == rb::StepType::Call ? "program" : "text"] = st.text;
                    if (st.type == rb::StepType::WaitInput) j["input"] = st.output, j["value"] = st.value;
                    if (!st.tool.empty()) j["tool"] = st.tool;
                    if (!st.base.empty()) j["base"] = st.base;
                    if (i < run.stepStart.size()) j["start"] = run.stepStart[i], j["end"] = run.stepEnd[i];
                    steps.push_back(j);
                }
                auto warnings = run.warnings;
                for (const auto& l : lost) warnings.push_back(l + ": out of reach where its work frame is now (its axes kept)");
                return json{{"name", program.name}, {"robot", program.robot}, {"points", points}, {"steps", steps}, {"duration", run.duration},
                            {"ok", run.ok && lost.empty()}, {"problems", run.problems}, {"warnings", warnings}};
            });
        add("robot_curve",
            "Adds a path the tool follows to a robot program ('name', Main; 'robot'): through 'points' [[x, y, z]...] picked on "
            "the model (mm, in the assembly) - along the model's edge where two points lie on one ('along_edges', true), its "
            "curve followed, straight otherwise - spaced 'spacing' mm (10). The tool's Z goes into the surface (against its "
            "normal there; where two faces meet, between them), or against 'normal' [x, y, z] (in the assembly); its X along "
            "the path; 'lead', 'work' and 'spin' (degrees) tilt it, and the turn about Z that keeps the wrist farthest from a "
            "singularity is chosen ('optimise', true). 'approach' mm (50) off the surface before and after, PTP "
            "there; LIN along the path at 'speed' mm/s (100), 'blend' mm between its points, 'standoff' mm off the surface (0). Returns the points added, the "
            "path's length, problems (out of reach) and the program's run. 'weave' {pattern: zigzag, sine, circle or triangle; "
            "amplitude mm each side (2); wavelength mm along (5); points per wave (8)} swings a weld across its seam. In place of 'points': 'edge' [x, y, z] a point on "
            "an edge of the model - the whole edge in one click, with 'tangent' (true) the edges going on from it smoothly "
            "(round fillets, a whole circle); or 'csv' a file of the path's points (x, y, z or x, y, z, i, j, k with the "
            "surface's normal; a header line skipped) in 'frame' ('assembly', its default; 'base', the program's own work "
            "frame; or a named one of its 'bases'), the given normals used as they are.",
            objectSchema({{"name", {{"type", "string"}}}, {"robot", {{"type", "string"}}}, {"points", {{"type", "array"}}}, {"along_edges", {{"type", "boolean"}}},
                          {"spacing", {{"type", "number"}}}, {"normal", {{"type", "array"}}}, {"speed", {{"type", "number"}}}, {"blend", {{"type", "number"}}},
                          {"approach", {{"type", "number"}}}, {"lead", {{"type", "number"}}}, {"work", {{"type", "number"}}}, {"spin", {{"type", "number"}}},
                          {"optimise", {{"type", "boolean"}}}, {"standoff", {{"type", "number"}}}, {"edge", {{"type", "array"}}},
                          {"tangent", {{"type", "boolean"}}}, {"csv", {{"type", "string"}}}, {"frame", {{"type", "string"}}},
                          {"weave", {{"type", "object"}}}}),
            [this](const json& args) {
                namespace rb = core::robot;
                ProgramContext c = programContext(args);
                std::vector<std::array<double, 3>> picked;
                geom::CurveOptions options;
                options.spacing = args.value("spacing", 10.0);
                options.alongEdges = args.value("along_edges", true);
                if (args.contains("normal")) options.normal = std::array<double, 3>{args["normal"].at(0).get<double>(), args["normal"].at(1).get<double>(), args["normal"].at(2).get<double>()};
                const auto built = assemblyBuilder.build(document);
                std::vector<geom::PathPoint> path;
                if (args.contains("csv")) {
                    std::ifstream in(args["csv"].get<std::string>(), std::ios::binary);
                    if (!in) throw ToolError("Cannot read " + args["csv"].get<std::string>());
                    const std::string text((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
                    std::string error;
                    const auto csv = rb::curveFromCsv(text, &error);
                    if (!csv) throw ToolError(error);
                    // Into the assembly from the frame the file is in.
                    const std::string frame = args.value("frame", std::string("assembly"));
                    core::Transform toAssembly;
                    if (frame != "assembly") {
                        if (frame != "base" && std::none_of(c.program.bases.begin(), c.program.bases.end(), [&](const rb::NamedFrame& b) { return b.name == frame; }))
                            throw ToolError("No work frame '" + frame + "' in the program ('bases')");
                        toAssembly = io::robotBaseNow(document, c.placed) * rb::frameOf(c.program, frame == "base" ? std::string() : frame);
                    }
                    const auto o = toAssembly.apply({0, 0, 0});
                    for (std::size_t i = 0; i < csv->positions.size(); ++i) picked.push_back(toAssembly.apply(csv->positions[i]));
                    if (!csv->normals.empty()) {
                        for (std::size_t i = 0; i < picked.size(); ++i) {
                            const auto n = toAssembly.apply(csv->normals[i]);
                            path.push_back({picked[i], {n[0] - o[0], n[1] - o[1], n[2] - o[2]}});
                        }
                    } else {
                        options.alongEdges = false;
                        if (!options.normal && frame != "assembly") {
                            const auto n = toAssembly.apply({0, 0, 1});  // the frame's Z out of the work
                            options.normal = std::array<double, 3>{n[0] - o[0], n[1] - o[1], n[2] - o[2]};
                        }
                        path = geom::followCurve(built, picked, options);
                    }
                } else {
                    if (args.contains("edge")) {
                        const std::array<double, 3> at{args["edge"].at(0).get<double>(), args["edge"].at(1).get<double>(), args["edge"].at(2).get<double>()};
                        picked = geom::edgeAt(built, at, 1.0, args.value("tangent", true));
                        if (picked.empty()) throw ToolError("No edge of the model within 1 mm of the point");
                        options.alongEdges = true;
                    } else if (args.contains("points")) {
                        for (const json& p : args["points"]) picked.push_back({p.at(0).get<double>(), p.at(1).get<double>(), p.at(2).get<double>()});
                    }
                    if (picked.empty()) throw ToolError("Give 'points', 'edge' or 'csv'");
                    path = geom::followCurve(built, picked, options);
                }
                // Into the robot's base.
                const core::Transform toBase = io::robotBaseNow(document, c.placed).inverse();
                std::vector<std::array<double, 3>> positions, normals;
                double length = 0.0;
                for (std::size_t i = 0; i < path.size(); ++i) {
                    positions.push_back(toBase.apply(path[i].position));
                    const auto o = toBase.apply({0, 0, 0});
                    const auto n = toBase.apply(path[i].normal);
                    normals.push_back({n[0] - o[0], n[1] - o[1], n[2] - o[2]});
                    if (i > 0) {
                        const auto& a = path[i - 1].position;
                        const auto& b = path[i].position;
                        length += std::sqrt((b[0] - a[0]) * (b[0] - a[0]) + (b[1] - a[1]) * (b[1] - a[1]) + (b[2] - a[2]) * (b[2] - a[2]));
                    }
                }
                rb::CurveSettings settings;
                settings.speed = args.value("speed", 100.0);
                settings.blend = args.value("blend", 0.0);
                settings.approach = args.value("approach", 50.0);
                settings.standoff = args.value("standoff", 0.0);
                settings.lead = args.value("lead", 0.0);
                settings.work = args.value("work", 0.0);
                settings.spin = args.value("spin", 0.0);
                settings.optimiseSpin = args.value("optimise", true);
                settings.prefix = rb::nextCurvePrefix(c.program);
                if (args.contains("weave")) {
                    const json& wj = args["weave"];
                    rb::Weave weave;
                    weave.pattern = wj.value("pattern", std::string("zigzag"));
                    if (weave.pattern != "zigzag" && weave.pattern != "sine" && weave.pattern != "circle" && weave.pattern != "triangle")
                        throw ToolError("'weave' pattern is zigzag, sine, circle or triangle");
                    weave.amplitude = wj.value("amplitude", 2.0);
                    weave.wavelength = wj.value("wavelength", 5.0);
                    weave.pointsPerWave = wj.value("points", 8);
                    rb::weavePath(positions, normals, weave, &settings.along);
                }
                {
                    const auto all = io::programAxes(document, c.program, c.placed, c.model);
                    settings.externals.assign(all.begin() + static_cast<std::ptrdiff_t>(c.model.axes().size()), all.end());
                }
                const auto added = rb::addCurve(c.model, c.program, positions, normals, lastAxes(c), settings);
                if (!added.problems.empty()) throw ToolError(added.problems.front());
                keepProgram(c, "Robot path");
                const auto run = rb::runProgram(c.model, c.program, io::programsOf(document), io::programAxes(document, c.program, c.placed, c.model), 0.01,
                                                io::externalAxesOf(document, c.program, c.placed), io::conveyorSetups(document),
                                                io::dropOntoBelts(document, c.placed, c.model, c.program.tool));
                json pts = json::array();
                for (const auto& p : path) pts.push_back({{"position", p.position}, {"normal", p.normal}});
                return json{{"prefix", settings.prefix}, {"points", added.points}, {"steps", added.steps}, {"length", length}, {"path", pts},
                            {"spin", added.spin}, {"manipulability", added.manipulability},
                            {"duration", run.duration}, {"ok", run.ok}, {"problems", run.problems}, {"warnings", run.warnings}};
            });
        add("robot_points",
            "Adds point work - drilling, riveting, screwing, spot welding - to a robot program ('name', Main; 'robot'): at each "
            "of 'points' [[x, y, z]...] (on the model, in the assembly; the tool square to the surface there, or against "
            "'normal'), or of the model's round 'holes' {'min', 'max' diameter mm, 'facing' [x, y, z] (0 1 0)}, or a 'csv' "
            "file of points in 'frame' (as robot_curve): over it 'approach' mm (30), in 'depth' mm (0) at 'speed' mm/s (20), "
            "'dwell' s (0) with 'output' on (0: none), back out; between points LIN at 'travel_speed' mm/s (300). 'order' "
            "nearest (reordered nearest next, its default) or given. Returns the points and steps added, the holes found and "
            "the program's run.",
            objectSchema({{"name", {{"type", "string"}}}, {"robot", {{"type", "string"}}}, {"points", {{"type", "array"}}}, {"holes", {{"type", "object"}}},
                          {"csv", {{"type", "string"}}}, {"frame", {{"type", "string"}}}, {"normal", {{"type", "array"}}}, {"approach", {{"type", "number"}}},
                          {"depth", {{"type", "number"}}}, {"speed", {{"type", "number"}}}, {"travel_speed", {{"type", "number"}}}, {"dwell", {{"type", "number"}}},
                          {"output", {{"type", "integer"}}}, {"order", {{"type", "string"}, {"enum", {"nearest", "given"}}}}, {"spin", {{"type", "number"}}}}),
            [this](const json& args) {
                namespace rb = core::robot;
                ProgramContext c = programContext(args);
                const auto built = assemblyBuilder.build(document);
                std::vector<std::array<double, 3>> at, normals;  // in the assembly
                json holes = json::array();
                const auto vec = [](const json& v) { return std::array<double, 3>{v.at(0).get<double>(), v.at(1).get<double>(), v.at(2).get<double>()}; };
                std::optional<std::array<double, 3>> normal;
                if (args.contains("normal")) normal = vec(args["normal"]);
                if (args.contains("holes")) {
                    const json& h = args["holes"];
                    const std::array<double, 3> facing = h.contains("facing") ? vec(h["facing"]) : std::array<double, 3>{0, 1, 0};
                    // The work's holes, not the robots'.
                    core::Document work = document;
                    for (const auto& r : io::robotsOf(document)) {
                        for (const auto id : r.links) {
                            if (const auto* comp = work.findComponent(id)) {
                                core::Component hidden = *comp;
                                hidden.hidden = true;
                                work.setComponent(id, hidden);
                            }
                        }
                    }
                    const auto parts = assemblyBuilder.build(work);
                    for (const auto& hole : geom::holesOf(parts, h.value("min", 0.5), h.value("max", 1e6), facing)) {
                        at.push_back(hole.centre);
                        normals.push_back(normal ? *normal : hole.normal);
                        holes.push_back({{"centre", hole.centre}, {"normal", hole.normal}, {"diameter", hole.diameter}});
                    }
                    if (at.empty()) throw ToolError("No round holes of that size on faces facing that way");
                } else if (args.contains("csv")) {
                    std::ifstream in(args["csv"].get<std::string>(), std::ios::binary);
                    if (!in) throw ToolError("Cannot read " + args["csv"].get<std::string>());
                    const std::string text((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
                    std::string error;
                    const auto csv = rb::curveFromCsv(text, &error);
                    if (!csv) throw ToolError(error);
                    const std::string frame = args.value("frame", std::string("assembly"));
                    core::Transform toAssembly;
                    if (frame != "assembly") {
                        if (frame != "base" && std::none_of(c.program.bases.begin(), c.program.bases.end(), [&](const rb::NamedFrame& b) { return b.name == frame; }))
                            throw ToolError("No work frame '" + frame + "' in the program ('bases')");
                        toAssembly = io::robotBaseNow(document, c.placed) * rb::frameOf(c.program, frame == "base" ? std::string() : frame);
                    }
                    const auto o = toAssembly.apply({0, 0, 0});
                    const auto dir = [&](const std::array<double, 3>& v) {
                        const auto w = toAssembly.apply(v);
                        return std::array<double, 3>{w[0] - o[0], w[1] - o[1], w[2] - o[2]};
                    };
                    for (std::size_t i = 0; i < csv->positions.size(); ++i) {
                        at.push_back(toAssembly.apply(csv->positions[i]));
                        if (normal) normals.push_back(*normal);
                        else if (!csv->normals.empty()) normals.push_back(dir(csv->normals[i]));
                        else if (frame != "assembly") normals.push_back(dir({0, 0, 1}));
                        else normals.push_back(geom::surfaceNormal(built.mesh, at.back(), 1.0).value_or(std::array<double, 3>{0, 1, 0}));
                    }
                } else if (args.contains("points")) {
                    for (const json& p : args["points"]) {
                        at.push_back(vec(p));
                        normals.push_back(normal ? *normal : geom::surfaceNormal(built.mesh, at.back(), 1.0).value_or(std::array<double, 3>{0, 1, 0}));
                    }
                }
                if (at.empty()) throw ToolError("Give 'points', 'holes' or 'csv'");
                const core::Transform toBase = io::robotBaseNow(document, c.placed).inverse();
                const auto o = toBase.apply({0, 0, 0});
                std::vector<std::array<double, 3>> positions, dirs;
                for (std::size_t i = 0; i < at.size(); ++i) {
                    positions.push_back(toBase.apply(at[i]));
                    const auto n = toBase.apply(normals[i]);
                    dirs.push_back({n[0] - o[0], n[1] - o[1], n[2] - o[2]});
                }
                rb::PointWorkSettings ws;
                ws.approach = args.value("approach", 30.0);
                ws.depth = args.value("depth", 0.0);
                ws.speed = args.value("speed", 20.0);
                ws.travelSpeed = args.value("travel_speed", 300.0);
                ws.dwell = args.value("dwell", 0.0);
                ws.output = args.value("output", 0);
                ws.nearest = args.value("order", std::string("nearest")) != "given";
                ws.spin = args.value("spin", 0.0);
                ws.prefix = rb::nextPointWorkPrefix(c.program);
                {
                    const auto all = io::programAxes(document, c.program, c.placed, c.model);
                    ws.externals.assign(all.begin() + static_cast<std::ptrdiff_t>(c.model.axes().size()), all.end());
                }
                const auto added = rb::addPointWork(c.model, c.program, positions, dirs, lastAxes(c), ws);
                if (!added.problems.empty()) throw ToolError(added.problems.front());
                keepProgram(c, "Robot point work");
                const auto run = rb::runProgram(c.model, c.program, io::programsOf(document), io::programAxes(document, c.program, c.placed, c.model), 0.01,
                                                io::externalAxesOf(document, c.program, c.placed), io::conveyorSetups(document),
                                                io::dropOntoBelts(document, c.placed, c.model, c.program.tool));
                return json{{"prefix", ws.prefix}, {"points", added.points}, {"steps", added.steps}, {"holes", holes}, {"count", at.size()},
                            {"manipulability", added.manipulability}, {"duration", run.duration}, {"ok", run.ok}, {"problems", run.problems},
                            {"warnings", run.warnings}};
            });
        add("robot_gcode",
            "Robot machining or 3D printing from G-code (a CAM's or a slicer's): 'path' a file or 'text', in 'frame' (a named "
            "work frame of the program's 'bases'; none: its own base) - the tool's Z down the frame's Z, turned 'spin' degrees. "
            "G0, G1, G2, G3 (XY arcs, I J or R, in pieces 'arc_piece' mm, 1), G90/G91, G20/G21, F, E, M3/M5. LIN at the "
            "feed, G0 at 'rapid_speed' mm/s (500), 'blend' mm (0.5); moves shorter than 'min_step' mm (0.2) merged; "
            "'output' on while cutting or extruding (0: none). Returns the moves, points and steps added and the run.",
            objectSchema({{"name", {{"type", "string"}}}, {"robot", {{"type", "string"}}}, {"path", {{"type", "string"}}}, {"text", {{"type", "string"}}},
                          {"frame", {{"type", "string"}}}, {"rapid_speed", {{"type", "number"}}}, {"blend", {{"type", "number"}}},
                          {"output", {{"type", "integer"}}}, {"spin", {{"type", "number"}}}, {"arc_piece", {{"type", "number"}}},
                          {"min_step", {{"type", "number"}}}}),
            [this](const json& args) {
                namespace rb = core::robot;
                ProgramContext c = programContext(args);
                std::string text = args.value("text", std::string());
                if (args.contains("path")) {
                    std::ifstream in(args["path"].get<std::string>(), std::ios::binary);
                    if (!in) throw ToolError("Cannot read " + args["path"].get<std::string>());
                    text.assign(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
                }
                if (text.empty()) throw ToolError("Give 'path' or 'text'");
                rb::GcodeSettings gs;
                gs.frame = args.value("frame", std::string());
                if (!gs.frame.empty() && std::none_of(c.program.bases.begin(), c.program.bases.end(), [&](const rb::NamedFrame& b) { return b.name == gs.frame; }))
                    throw ToolError("No work frame '" + gs.frame + "' in the program ('bases')");
                std::string error;
                const auto moves = rb::parseGcode(text, &error, args.value("arc_piece", 1.0));
                if (moves.empty()) throw ToolError(error.empty() ? "No moves in the G-code" : error);
                gs.rapidSpeed = args.value("rapid_speed", 500.0);
                gs.blend = args.value("blend", 0.5);
                gs.output = args.value("output", 0);
                gs.spin = args.value("spin", 0.0);
                gs.minimumStep = args.value("min_step", 0.2);
                gs.prefix = rb::nextGcodePrefix(c.program);
                {
                    const auto all = io::programAxes(document, c.program, c.placed, c.model);
                    gs.externals.assign(all.begin() + static_cast<std::ptrdiff_t>(c.model.axes().size()), all.end());
                }
                const auto added = rb::addGcode(c.model, c.program, moves, lastAxes(c), gs);
                if (!added.problems.empty()) throw ToolError(added.problems.front());
                keepProgram(c, "Robot G-code");
                const auto run = rb::runProgram(c.model, c.program, io::programsOf(document), io::programAxes(document, c.program, c.placed, c.model), 0.01,
                                                io::externalAxesOf(document, c.program, c.placed), io::conveyorSetups(document),
                                                io::dropOntoBelts(document, c.placed, c.model, c.program.tool));
                return json{{"prefix", gs.prefix}, {"moves", moves.size()}, {"points", added.points}, {"steps", added.steps},
                            {"manipulability", added.manipulability}, {"duration", run.duration}, {"ok", run.ok}, {"problems", run.problems},
                            {"warnings", run.warnings}};
            });
        add("robot_paint",
            "Simulates spray painting by a robot program ('name', Main): the tool's Z the spray's way, a cone 'angle' degrees "
            "(40), 'rate' µm/s straight on at 'distance' mm (20 at 200), nothing beyond 'range' mm (600); the gun on while "
            "'output' is (0: the whole run). The film on 'parts' [component names] cut into triangles of 'cell' mm (5): "
            "the least, mean and most thickness, the share of the area with at least 'wanted' µm, and with 'image' a picture "
            "of it coloured by thickness (blue none, green wanted, red twice) from 'view' {position, target, up} (above the "
            "parts). 'facing' [x, y, z]: the numbers only over the faces turned that way (the painted side). Faces hidden "
            "from the gun are not taken into account.",
            objectSchema({{"name", {{"type", "string"}}}, {"robot", {{"type", "string"}}}, {"parts", {{"type", "array"}}}, {"output", {{"type", "integer"}}},
                          {"angle", {{"type", "number"}}}, {"rate", {{"type", "number"}}}, {"distance", {{"type", "number"}}}, {"range", {{"type", "number"}}},
                          {"cell", {{"type", "number"}}}, {"wanted", {{"type", "number"}}}, {"image", {{"type", "string"}}}, {"view", {{"type", "object"}}},
                          {"facing", {{"type", "array"}}}},
                         {"parts"}),
            [this](const json& args) {
                namespace rb = core::robot;
                ProgramContext c = programContext(args);
                std::vector<core::ComponentId> targets;
                for (const json& n : args["parts"]) {
                    bool found = false;
                    for (const auto& x : document.components()) {
                        if (x.name == n.get<std::string>()) targets.push_back(x.id), found = true;
                    }
                    if (!found) throw ToolError("No component " + n.get<std::string>());
                }
                const auto run = rb::runProgram(c.model, c.program, io::programsOf(document), io::programAxes(document, c.program, c.placed, c.model), 0.01,
                                                io::externalAxesOf(document, c.program, c.placed), io::conveyorSetups(document),
                                                io::dropOntoBelts(document, c.placed, c.model, c.program.tool));
                // When the gun sprays.
                const int output = args.value("output", 0);
                std::vector<std::pair<double, bool>> switches;
                for (const auto& e : run.events) {
                    if (e.type == rb::StepType::Output && e.output == output) switches.push_back({e.t, e.value});
                }
                const auto spraying = [&](double t) {
                    if (output == 0) return true;
                    bool on = false;
                    for (const auto& [at, v] : switches) {
                        if (at <= t + 1e-9) on = v;
                    }
                    return on;
                };
                const core::Transform base = io::robotBaseNow(document, c.placed);
                std::vector<core::Transform> gun;
                const double dt = 0.02;
                for (double t = 0.0; t <= run.duration + 1e-9; t += dt) {
                    if (!spraying(t)) continue;
                    auto q = run.axesAt(t);
                    q.resize(c.model.axes().size());
                    gun.push_back(base * rb::flangePose(c.model, q) * c.program.tool);
                }
                geom::PaintGun g;
                g.angle = args.value("angle", 40.0);
                g.rate = args.value("rate", 20.0);
                g.distance = args.value("distance", 200.0);
                g.range = args.value("range", 600.0);
                const double wanted = args.value("wanted", 0.0);
                const auto built = assemblyBuilder.build(document);
                std::optional<std::array<double, 3>> facing;
                if (args.contains("facing")) facing = std::array<double, 3>{args["facing"].at(0).get<double>(), args["facing"].at(1).get<double>(), args["facing"].at(2).get<double>()};
                const auto paint = geom::paintSimulation(built, targets, gun, dt, g, args.value("cell", 5.0), wanted, facing);
                json out{{"minimum", paint.minimum}, {"mean", paint.mean}, {"maximum", paint.maximum}, {"covered", paint.covered},
                         {"area", paint.totalArea}, {"triangles", paint.thickness.size()}, {"spraying", gun.size() * dt}, {"duration", run.duration}};
                if (args.contains("image")) {
                    std::vector<core::ComponentId> leaveOut;  // the robots would hide the work
                    for (const auto& r : io::robotsOf(document)) leaveOut.insert(leaveOut.end(), r.links.begin(), r.links.end());
                    std::optional<view::CameraView> v;
                    if (args.contains("view")) {
                        const json& vj = args["view"];
                        const auto vec = [](const json& a) { return std::array<double, 3>{a.at(0).get<double>(), a.at(1).get<double>(), a.at(2).get<double>()}; };
                        v = view::paintView(paint);
                        if (vj.contains("position")) v->eye = vec(vj["position"]);
                        if (vj.contains("target")) v->target = vec(vj["target"]);
                        if (vj.contains("up")) v->up = vec(vj["up"]);
                    }
                    const auto image = view::paintPicture(built, paint, targets, leaveOut, v);
                    if (!view::writePng(image.color, image.width, image.height, args["image"].get<std::string>())) throw ToolError("Cannot write " + args["image"].get<std::string>());
                    out["image"] = args["image"];
                }
                return out;
            });
        add("robot_target",
            "Adds a point to a robot program ('name', Main; 'robot') from where the tool should be: 'point' (its name), "
            "'position' [x, y, z] on the model (mm, in the assembly), the tool's Z into the surface there (its normal; or "
            "against 'normal' [x, y, z]), its X along 'along' [x, y, z] if given, 'lead', 'work', 'spin' degrees; "
            "'approach' mm (0) adds <point>_UP that far off. Solved by inverse kinematics from the program's last point; "
            "'config' asks for an arm configuration ('front'/'back', 'elbow up'/'elbow down', 'flip'/'no flip', e.g. 'back, elbow down'), "
            "else the nearest one. Or 'pose' [x, y, z, a, b, c] (mm, degrees; KUKA's A B C) of the tool in a work frame "
            "in place of 'position'. The point is kept as a Cartesian target in 'frame' (a named work frame of the program's "
            "'bases'; none: its own base): moving that frame moves the point. Returns the axes, the configuration taken and "
            "every one that reaches the point.",
            objectSchema({{"name", {{"type", "string"}}}, {"robot", {{"type", "string"}}}, {"point", {{"type", "string"}}}, {"position", {{"type", "array"}}},
                          {"normal", {{"type", "array"}}}, {"along", {{"type", "array"}}}, {"approach", {{"type", "number"}}}, {"lead", {{"type", "number"}}},
                          {"work", {{"type", "number"}}}, {"spin", {{"type", "number"}}}, {"config", {{"type", "string"}}},
                          {"pose", {{"type", "array"}}}, {"frame", {{"type", "string"}}}},
                         {"point"}),
            [this](const json& args) {
                namespace rb = core::robot;
                ProgramContext c = programContext(args);
                const std::string frame = args.value("frame", std::string());
                if (!frame.empty() && std::none_of(c.program.bases.begin(), c.program.bases.end(), [&](const rb::NamedFrame& b) { return b.name == frame; }))
                    throw ToolError("No work frame '" + frame + "' in the program ('bases')");
                if (!args.contains("position") && !args.contains("pose")) throw ToolError("Give 'position' (on the model) or 'pose' (in the work frame)");
                const std::array<double, 3> at = args.contains("position")
                                                     ? std::array<double, 3>{args["position"].at(0).get<double>(), args["position"].at(1).get<double>(), args["position"].at(2).get<double>()}
                                                     : std::array<double, 3>{0, 0, 0};
                std::array<double, 3> normal{0, 1, 0};
                if (args.contains("normal")) {
                    normal = {args["normal"].at(0).get<double>(), args["normal"].at(1).get<double>(), args["normal"].at(2).get<double>()};
                } else if (auto n = geom::surfaceNormal(assemblyBuilder.build(document).mesh, at, 1.0)) {
                    normal = *n;
                }
                std::array<double, 3> along{0, 0, 0};
                if (args.contains("along")) along = {args["along"].at(0).get<double>(), args["along"].at(1).get<double>(), args["along"].at(2).get<double>()};
                const core::Transform toBase = io::robotBaseNow(document, c.placed).inverse();
                const auto o = toBase.apply({0, 0, 0});
                const auto toDir = [&](const std::array<double, 3>& v) {
                    const auto w = toBase.apply(v);
                    return std::array<double, 3>{w[0] - o[0], w[1] - o[1], w[2] - o[2]};
                };
                core::Transform pose = rb::surfacePose(toBase.apply(at), toDir(normal), toDir(along), args.value("lead", 0.0), args.value("work", 0.0), args.value("spin", 0.0));
                if (args.contains("pose")) {
                    const auto v = args["pose"].get<std::vector<double>>();
                    if (v.size() < 6) throw ToolError("'pose' is x, y, z, a, b, c");
                    pose = rb::frameOf(c.program, frame) * rb::fromRpy(v[0], v[1], v[2], v[5], v[4], v[3]);
                }
                const std::string name = args["point"].get<std::string>();
                json out = json::object();
                std::vector<double> seed = lastAxes(c);
                json configs = json::array();
                std::string taken;
                const auto put = [&](const std::string& n, const core::Transform& t) {
                    rb::IkResult ik;
                    if (args.contains("config")) {
                        // What is not said stays as it is where it gets to of itself.
                        const auto near = rb::inverse(c.model, t, seed, c.program.tool);
                        const rb::ArmConfig want = rb::configFromText(args["config"].get<std::string>(), rb::armConfig(c.model, near.reached ? near.axes : seed));
                        const auto in = rb::inverseIn(c.model, t, seed, want, c.program.tool);
                        if (!in) {
                            std::string can;
                            for (const auto& r : rb::inverseAll(c.model, t, seed, c.program.tool)) can += (can.empty() ? "" : "; ") + rb::configText(rb::armConfig(c.model, r.axes));
                            throw ToolError(n + ": not reached " + rb::configText(want) + (can.empty() ? std::string(" (out of reach)") : " - it reaches " + can));
                        }
                        ik = *in;
                    } else {
                        ik = rb::inverse(c.model, t, seed, c.program.tool);
                    }
                    if (!ik.reached) throw ToolError(n + ": out of the robot's reach");
                    taken = rb::configText(rb::armConfig(c.model, ik.axes));
                    if (n == name) {
                        for (const auto& r : rb::inverseAll(c.model, t, ik.axes, c.program.tool)) configs.push_back(rb::configText(rb::armConfig(c.model, r.axes)));
                    }
                    seed = ik.axes;
                    std::vector<double> full = ik.axes;
                    const auto all = io::programAxes(document, c.program, c.placed, c.model);
                    full.insert(full.end(), all.begin() + static_cast<std::ptrdiff_t>(c.model.axes().size()), all.end());
                    bool replaced = false;
                    for (auto& p : c.program.points) {
                        if (p.name == n) p.axes = full, replaced = true;
                    }
                    if (!replaced) c.program.points.push_back({n, full});
                    for (auto& p : c.program.points) {
                        if (p.name != n) continue;
                        p.cartesian = true;
                        p.frame = frame;
                        p.pose = rb::frameOf(c.program, frame).inverse() * t;
                    }
                    out[n] = full;
                };
                const double approach = args.value("approach", 0.0);
                if (approach > 0) {
                    core::Transform up = pose;
                    for (int k = 0; k < 3; ++k) up.m[static_cast<std::size_t>(k * 4 + 3)] -= pose.m[static_cast<std::size_t>(k * 4 + 2)] * approach;
                    put(name + "_UP", up);
                }
                put(name, pose);
                keepProgram(c, "Robot point");
                return json{{"axes", out}, {"normal", normal}, {"config", taken}, {"configs", configs}};
            });
        add("conveyor",
            "Sets, lists or removes a conveyor of the open assembly for robot simulations. 'name'; 'parts' [component names] "
            "it carries; 'direction' [x, y, z] (the assembly's, 1 0 0) they go; 'speed' mm/s (200); 'travel' mm the part farthest "
            "on goes to the end stop (500), the others queued behind it 'pitch' mm apart (100); 'output' the robot's output that "
            "runs it (0: always on); 'sensor' the input on while a part stands at the end (0: none) - a program's WAITIN on it "
            "waits until a part gets there. A part the robot grips leaves the belt; SHOW of a part on it feeds it in again "
            "where it first stood; a part the robot lets go over it goes on with it. 'feed' s makes it a feeder: its parts put "
            "on one after another that often (while it runs and the place is clear); 'copies' n first makes n copies of its "
            "first part standing where it does (<name>.1...) and adds them. 'start' [x, y, z]: where parts go on a belt that "
            "starts empty (an outfeed), its end stop 'travel' mm on. 'remove' true removes it; no 'name' lists them.",
            objectSchema({{"name", {{"type", "string"}}}, {"parts", {{"type", "array"}}}, {"direction", {{"type", "array"}}}, {"speed", {{"type", "number"}}},
                          {"travel", {{"type", "number"}}}, {"pitch", {{"type", "number"}}}, {"output", {{"type", "integer"}}}, {"sensor", {{"type", "integer"}}},
                          {"feed", {{"type", "number"}}}, {"copies", {{"type", "integer"}}}, {"start", {{"type", "array"}}},
                          {"remove", {{"type", "boolean"}}}}),
            [this](const json& args) {
                namespace rb = core::robot;
                const auto list = [&] {
                    json out = json::array();
                    for (const auto& c : io::conveyorsOf(document)) {
                        out.push_back({{"name", c.name}, {"parts", c.parts}, {"direction", c.direction}, {"speed", c.speed}, {"travel", c.travel},
                                       {"pitch", c.pitch}, {"output", c.output}, {"sensor", c.sensor}, {"feed", c.feed},
                                       {"start", c.hasStart ? json(c.start) : json()}});
                    }
                    return out;
                };
                if (!args.contains("name")) return json{{"conveyors", list()}};
                const std::string name = args["name"].get<std::string>();
                const std::string key = std::string(rb::kConveyorProperty) + name;
                auto properties = document.properties();
                if (args.value("remove", false)) {
                    if (!properties.erase(key)) throw ToolError("No conveyor " + name);
                } else {
                    rb::Conveyor c;
                    if (properties.count(key)) {
                        if (auto old = rb::conveyorFromText(properties[key])) c = *old;
                    }
                    c.name = name;
                    if (args.contains("parts")) c.parts = args["parts"].get<std::vector<std::string>>();
                    if (args.contains("direction")) {
                        const auto d = args["direction"].get<std::vector<double>>();
                        if (d.size() < 3) throw ToolError("'direction' is x, y, z");
                        c.direction = {d[0], d[1], d[2]};
                    }
                    c.speed = args.value("speed", c.speed);
                    c.travel = args.value("travel", c.travel);
                    c.pitch = args.value("pitch", c.pitch);
                    c.output = args.value("output", c.output);
                    c.sensor = args.value("sensor", c.sensor);
                    c.feed = std::max(0.0, args.value("feed", c.feed));
                    if (args.contains("start")) {
                        const auto v = args["start"].get<std::vector<double>>();
                        if (v.size() < 3) throw ToolError("'start' is x, y, z");
                        c.start = {v[0], v[1], v[2]};
                        c.hasStart = true;
                    }
                    const int copies = std::clamp(args.value("copies", 0), 0, 500);
                    if (copies > 0) {
                        if (c.parts.empty()) throw ToolError("'copies' copies the conveyor's first part: give 'parts'");
                        const core::Component* first = nullptr;
                        for (const auto& x : document.components()) {
                            if (x.name == c.parts.front()) first = &x;
                        }
                        if (!first) throw ToolError("No component " + c.parts.front() + " in the assembly");
                        const core::Component source = *first;
                        for (int k = 1; k <= copies; ++k) {
                            core::Component copy = source;
                            copy.id = 0;
                            copy.name = source.name + "." + std::to_string(k);
                            if (std::any_of(document.components().begin(), document.components().end(), [&](const core::Component& x) { return x.name == copy.name; }))
                                continue;  // made before
                            if (!history.execute(document, std::make_unique<core::AddComponentCommand>(std::move(copy)))) throw ToolError("A copy could not be added");
                            c.parts.push_back(source.name + "." + std::to_string(k));
                        }
                        properties = document.properties();
                    }
                    for (const auto& part : c.parts) {
                        if (std::none_of(document.components().begin(), document.components().end(), [&](const core::Component& x) { return x.name == part; }))
                            throw ToolError("No component " + part + " in the assembly");
                    }
                    const auto checked = rb::conveyorFromText(rb::conveyorText(c));
                    if (!checked) throw ToolError("'direction' must not be 0");
                    properties[key] = rb::conveyorText(*checked);
                }
                history.execute(document, std::make_unique<core::SetRouteCommand>(document.components(), document.mates(), properties, "Conveyor " + name));
                return json{{"conveyors", list()}};
            });
        add("robot_calibrate",
            "Calibrates a robot program's tool or work frame from taught points ('name', Main; 'robot'). 'kind' tool: the TCP "
            "the 4-point way - 'points' (4 or more point names, or axes arrays) where the tool's tip touched one fixed point "
            "from differently turned poses; returns the tip on the flange, the touched point, each pose's error (mm) and "
            "sets the program's tool position (its turn kept). 'kind' frame: the work frame the 3-point way - 'points' "
            "[origin, a point on +X, a point on the +Y side] touched with the tool; sets the program's work frame (the base, "
            "work object or user frame the controller programs write LIN and CIRC targets in). 'apply' false only reports.",
            objectSchema({{"name", {{"type", "string"}}}, {"robot", {{"type", "string"}}}, {"kind", {{"type", "string"}, {"enum", {"tool", "frame"}}}},
                          {"points", {{"type", "array"}}}, {"apply", {{"type", "boolean"}}}},
                         {"kind", "points"}),
            [this](const json& args) {
                namespace rb = core::robot;
                ProgramContext c = programContext(args);
                std::vector<std::vector<double>> axes;
                for (const auto& p : args["points"]) {
                    if (p.is_string()) {
                        const auto* found = c.program.find(p.get<std::string>());
                        if (!found) throw ToolError("No point " + p.get<std::string>() + " in program " + c.program.name);
                        axes.push_back(found->axes);
                    } else {
                        axes.push_back(p.get<std::vector<double>>());
                    }
                }
                const std::size_t n = c.model.axes().size();
                const auto flange = [&](std::vector<double> a) {
                    a.resize(n, 0.0);
                    return rb::flangePose(c.model, a);
                };
                const bool apply = args.value("apply", true);
                if (args["kind"] == "tool") {
                    std::vector<core::Transform> poses;
                    for (const auto& a : axes) poses.push_back(flange(a));
                    const auto cal = rb::calibrateTcp(poses);
                    if (!cal.ok && cal.errors.empty()) throw ToolError(cal.problem);
                    if (apply && cal.ok) {
                        c.program.tool.m[3] = cal.tcp[0];
                        c.program.tool.m[7] = cal.tcp[1];
                        c.program.tool.m[11] = cal.tcp[2];
                        keepProgram(c, "Tool calibration");
                    }
                    return json{{"ok", cal.ok}, {"tcp", cal.tcp}, {"point", cal.point}, {"errors", cal.errors}, {"maxError", cal.maxError},
                                {"spread", cal.spread}, {"problem", cal.problem}, {"applied", apply && cal.ok}};
                }
                if (axes.size() != 3) throw ToolError("A frame takes 3 points: origin, on +X, on the +Y side");
                std::array<std::array<double, 3>, 3> at{};
                for (std::size_t k = 0; k < 3; ++k) {
                    const auto t = flange(axes[k]) * c.program.tool;
                    at[k] = {t.m[3], t.m[7], t.m[11]};
                }
                const auto frame = rb::frameFrom3Points(at[0], at[1], at[2]);
                if (!frame) throw ToolError("The 3 points are on one line");
                if (apply) {
                    c.program.base = *frame;
                    keepProgram(c, "Work frame calibration");
                }
                const auto rpy = rb::toRpy(*frame);
                return json{{"origin", at[0]}, {"x", {frame->m[0], frame->m[4], frame->m[8]}}, {"y", {frame->m[1], frame->m[5], frame->m[9]}},
                            {"z", {frame->m[2], frame->m[6], frame->m[10]}}, {"abc", {rpy[2], rpy[1], rpy[0]}}, {"applied", apply}};
            });
        add("robot_plan",
            "Makes a move of a robot program ('name', Main; 'robot') clear of the cell: plans a way in the axes (RRT-Connect, "
            "then shortened) from the point before step 'step' (1 = first) to its point, around everything in the assembly - "
            "the robot's own links, the tool and what it carries, its external axes - and puts the way's points before the "
            "step as PTP moves (<point>_V1...). 'clearance' mm kept from the cell (10; the robot's own links only must not "
            "cross; dropped when an end of the move is nearer), 'resolution' degrees between checks (1), 'tries' (3000), 'seconds' (20), "
            "'apply' false only reports. Returns the waypoints, checks and time; 'collisions' lists what the program's "
            "steps would hit as they were.",
            objectSchema({{"name", {{"type", "string"}}}, {"robot", {{"type", "string"}}}, {"step", {{"type", "integer"}}}, {"resolution", {{"type", "number"}}}, {"clearance", {{"type", "number"}}},
                          {"tries", {{"type", "integer"}}}, {"seconds", {{"type", "number"}}}, {"apply", {{"type", "boolean"}}}},
                         {"step"}),
            [this](const json& args) {
                namespace rb = core::robot;
                ProgramContext c = programContext(args);
                const int index = args["step"].get<int>() - 1;
                if (index < 0 || index >= static_cast<int>(c.program.steps.size())) throw ToolError("No step " + std::to_string(index + 1));
                const rb::ProgramStep step = c.program.steps[static_cast<std::size_t>(index)];
                const auto* goal = c.program.find(step.point);
                if (!goal || (step.type != rb::StepType::PTP && step.type != rb::StepType::LIN)) throw ToolError("Step " + std::to_string(index + 1) + " is not a move to a point");
                std::vector<double> start = io::programAxes(document, c.program, c.placed, c.model);
                for (int k = index - 1; k >= 0; --k) {
                    if (const auto* p = c.program.find(c.program.steps[static_cast<std::size_t>(k)].point)) {
                        start = p->axes;
                        break;
                    }
                }
                std::vector<core::JointId> driven;
                for (int k : c.model.axes()) driven.push_back(c.placed.joints.at(static_cast<std::size_t>(k)));
                for (const auto& e : c.program.externals) {
                    for (const auto& j : document.joints()) {
                        if (j.name == e.joint) driven.push_back(j.id);
                    }
                }
                const geom::AssemblyResult built = assemblyBuilder.build(document);
                double clearance = args.value("clearance", 10.0);
                const auto freeLinks = [&](const std::vector<double>& q) {
                    const std::vector<double> arm(q.begin(), q.begin() + static_cast<std::ptrdiff_t>(std::min(q.size(), c.model.axes().size())));
                    return io::robotFreeLinks(c.placed, c.model, arm);
                };
                auto cell = std::make_unique<geom::CellCollisions>(document, built, driven, clearance, freeLinks, skipped());
                json notes = json::array();
                if (clearance > 0 && (!cell->clear(start) || !cell->clear(goal->axes))) {
                    // An end nearer than the gap (a point on a table): only crossing counts then.
                    notes.push_back("an end of the move is nearer than " + std::to_string(static_cast<int>(clearance)) +
                                    " mm to something: planned without the clearance");
                    clearance = 0.0;
                    cell = std::make_unique<geom::CellCollisions>(document, built, driven, 0.0, freeLinks, skipped());
                }
                rb::PlanOptions o;
                o.resolution = args.value("resolution", 1.0);
                o.maxSamples = args.value("tries", 3000);
                o.maxSeconds = args.value("seconds", 20.0);
                const auto plan = rb::planFreePath(c.model, start, goal->axes, [&](const std::vector<double>& q) { return cell->clear(q); }, o);
                json hits = json::array();
                if (!plan.ok) {
                    const std::vector<double>* ends[2] = {&start, &goal->axes};
                    for (const std::vector<double>* q : ends) {
                        for (const auto& h : cell->hits(*q)) {
                            const auto* a = document.findComponent(h.a);
                            const auto* b = document.findComponent(h.b);
                            hits.push_back({{"a", a ? a->name : std::string()}, {"b", b ? b->name : std::string()}, {"at", std::string(q == &start ? "start" : "goal")}});
                        }
                    }
                }
                json way = json::array();
                std::vector<std::string> names;
                if (plan.ok && args.value("apply", true) && !plan.waypoints.empty()) {
                    // Old waypoints of this move go first.
                    const std::string prefix = step.point + "_V";
                    auto& steps = c.program.steps;
                    int at = index;
                    while (at > 0 && steps[static_cast<std::size_t>(at - 1)].type == rb::StepType::PTP &&
                           steps[static_cast<std::size_t>(at - 1)].point.rfind(prefix, 0) == 0) {
                        steps.erase(steps.begin() + at - 1);
                        --at;
                    }
                    std::erase_if(c.program.points, [&](const rb::ProgramPoint& p) { return p.name.rfind(prefix, 0) == 0; });
                    for (std::size_t k = 0; k < plan.waypoints.size(); ++k) {
                        const std::string n = prefix + std::to_string(k + 1);
                        c.program.points.push_back({n, plan.waypoints[k]});
                        rb::ProgramStep s;
                        s.type = rb::StepType::PTP;
                        s.point = n;
                        s.speed = step.type == rb::StepType::PTP ? step.speed : 50.0;
                        s.blend = 0.0;  // the corner as checked: a rounded one leaves the planned way
                        s.comment = k == 0 ? "clear of the cell (planned)" : std::string();
                        steps.insert(steps.begin() + at + static_cast<std::ptrdiff_t>(k), s);
                        names.push_back(n);
                    }
                    keepProgram(c, "Robot clear path");
                }
                for (const auto& w : plan.waypoints) way.push_back(w);
                return json{{"ok", plan.ok}, {"waypoints", way}, {"names", names}, {"samples", plan.samples}, {"checks", plan.checks},
                            {"seconds", plan.seconds}, {"problem", plan.problem}, {"collisions", hits}, {"clearance", clearance}, {"notes", notes}};
            });
        add("robot_program_export",
            "Writes a kept robot program ('name', Main) in its robot's controller language into 'folder': 'format' krl (KUKA: .src "
            "and .dat), rapid (ABB: .mod), tp (FANUC: .LS, 'j23' the J2/J3 coupling, 1), urscript (Universal Robots: .script), "
            "inform (Yaskawa: .JBI), val3 (Staubli: an application folder), as (Kawasaki: .as), pacscript (Denso: .pcs), spel (Epson: "
            "SPEL+ .prg), pdl2 (Comau: .pdl), nachi (Nachi FD), melfa (Mitsubishi MELFA BASIC .prg), drl (Doosan: .py) or gcode (the "
            "tool's pose as G-code, .ngc); default by the robot's maker. Called programs (CALL) are written too. "
            "'arc_tolerance' mm (> 0) writes arcs as straight pieces within it of the circle; 'max_steps' (> 0) cuts a longer "
            "program into parts <name>_1, _2... it calls in turn. Returns the files and notes.",
            objectSchema({{"name", {{"type", "string"}}}, {"format", {{"type", "string"}, {"enum", {"krl", "rapid", "tp", "urscript", "inform", "val3", "as", "pacscript", "spel", "pdl2", "nachi", "melfa", "drl", "gcode"}}}}, {"folder", {{"type", "string"}}},
                          {"j23", {{"type", "number"}}}, {"arc_tolerance", {{"type", "number"}}}, {"max_steps", {{"type", "integer"}}}},
                         {"folder"}),
            [this](const json& args) {
                namespace rb = core::robot;
                const std::string name = args.value("name", std::string("Main"));
                std::optional<rb::Program> program;
                for (const auto& p : io::programsOf(document)) {
                    if (p.name == name) program = p;
                }
                if (!program) throw ToolError("No robot program " + name + " in the assembly");
                std::optional<io::PlacedRobot> placed;
                for (const auto& r : io::robotsOf(document)) {
                    if (r.name == program->robot) placed = r;
                }
                if (!placed) throw ToolError("No robot " + program->robot + " in the assembly");
                std::string error;
                const auto model = io::loadRobot(placed->folder, &error);
                if (!model) throw ToolError(error);
                std::string format = args.value("format", std::string());
                if (format.empty()) format = rb::controllerFormat(model->maker);
                rb::ExportOptions options;
                options.j23 = args.value("j23", 1.0);
                options.arcTolerance = std::max(0.0, args.value("arc_tolerance", 0.0));
                options.maxSteps = static_cast<std::size_t>(std::max(0, args.value("max_steps", 0)));
                const rb::ControllerFiles files = rb::exportProgram(format, *model, *program, io::programsOf(document), options);
                const std::filesystem::path folder = args["folder"].get<std::string>();
                std::filesystem::create_directories(folder);
                json written = json::array();
                for (const auto& [file, text] : files.files) {
                    std::filesystem::create_directories((folder / file).parent_path());
                    std::ofstream out(folder / file, std::ios::binary);
                    out << text;
                    if (!out) throw ToolError("Cannot write " + (folder / file).string());
                    written.push_back((folder / file).string());
                }
                return json{{"format", format}, {"files", written}, {"notes", files.notes}};
            });
        add("robot_cycle",
            "The cycle time of a robot program ('name', Main) step by step: each step's start, end, time and share of the "
            "cycle, the tool's way (mm) and mean speed on LIN and CIRC; the cycle split into moving, waiting, switching and "
            "called programs; the slowest steps. 'csv' writes it to a file (';' between fields).",
            objectSchema({{"name", {{"type", "string"}}}, {"csv", {{"type", "string"}}}}),
            [this](const json& args) {
                namespace rb = core::robot;
                ProgramContext c = programContext(args);
                const auto run = rb::runProgram(c.model, c.program, io::programsOf(document), io::programAxes(document, c.program, c.placed, c.model), 0.01,
                                                io::externalAxesOf(document, c.program, c.placed), io::conveyorSetups(document),
                                                io::dropOntoBelts(document, c.placed, c.model, c.program.tool));
                const auto report = rb::cycleReport(c.model, c.program, run);
                json rows = json::array();
                for (const auto& r : report.rows) {
                    rows.push_back({{"step", r.step}, {"type", r.type}, {"target", r.target}, {"kind", r.kind}, {"start", r.start}, {"end", r.end},
                                    {"seconds", r.seconds}, {"share", r.share}, {"distance", r.distance}, {"speed", r.speed}});
                }
                if (args.contains("csv")) {
                    std::ofstream out(args["csv"].get<std::string>(), std::ios::binary);
                    out << rb::cycleCsv(report);
                    if (!out) throw ToolError("Cannot write " + args["csv"].get<std::string>());
                }
                return json{{"total", report.total}, {"moving", report.moving}, {"waiting", report.waiting}, {"switching", report.switching},
                            {"calling", report.calling}, {"slowest", report.slowest}, {"steps", rows}, {"ok", run.ok}};
            });
        add("commissioning",
            "Virtual commissioning of the open assembly as its PLC would see it over Modbus TCP: the signal bus's Modbus "
            "addresses (signal_bus assign modbus first), the sensors from the geometry, 'drives' [{prefix (M1: its signals "
            "M1_ControlWord...), joint, unit (per increment, 0.001), max_speed, accel, profidrive, mode}] moving their joints. "
            "'script' [{write: {signal: value}} | {run: seconds} | {read: [signals]}] runs it as a PLC would (writes go into the "
            "Modbus tables, run steps the machine at 'dt' s, 0.001, read answers what the PLC would read). 'keep' true leaves "
            "the joints where they ended. Returns what each read saw and the drives' end states. The app serves the same "
            "over a real Modbus TCP port for the real PLC (Motion > Virtual Commissioning).",
            objectSchema({{"drives", {{"type", "array"}}}, {"script", {{"type", "array"}}}, {"dt", {{"type", "number"}}}, {"keep", {{"type", "boolean"}}}},
                         {"script"}),
            [this](const json& args) {
                if (document.type() != DocumentType::Assembly) throw ToolError("The open document is not an assembly");
                std::vector<geom::DriveLink> links;
                for (const json& d : args.value("drives", json::array())) {
                    geom::DriveLink l;
                    l.prefix = d.at("prefix").get<std::string>();
                    const std::string jointName = d.at("joint").get<std::string>();
                    for (const auto& j : document.joints()) {
                        if (j.name == jointName) {
                            l.joint = j.id;
                            l.setup.low = j.low;
                            l.setup.high = j.high;
                        }
                    }
                    if (l.joint == 0) throw ToolError("No joint " + jointName);
                    l.setup.unitsPerIncrement = d.value("unit", 0.001);
                    l.setup.maxSpeed = d.value("max_speed", 500.0);
                    l.setup.accel = d.value("accel", 2000.0);
                    l.setup.referenceSpeed = d.value("max_speed", 500.0);
                    l.profidrive = d.value("profidrive", false);
                    l.mode = d.value("mode", 1);
                    links.push_back(l);
                }
                const auto built = assemblyBuilder.build(document);
                std::map<core::ComponentId, std::string> materials;
                for (const auto& c : document.components()) materials[c.id] = io::materialOf(document, c.id);
                geom::Commissioning machine(built, document.components(), document.joints(), io::busOf(document), io::sensorsOf(document), materials, links);
                const double dt = std::clamp(args.value("dt", 0.001), 1e-4, 0.1);
                const auto bus = io::busOf(document);
                const auto addressOf = [&](const std::string& name) {
                    for (const auto& s : bus.list) {
                        if (s.name == name) {
                            const auto a = s.address.find("modbus");
                            if (a == s.address.end()) throw ToolError(name + ": no Modbus address");
                            return std::make_pair(a->second, s.type);
                        }
                    }
                    throw ToolError("No signal " + name + " on the bus");
                };
                std::uint16_t transaction = 1;
                json reads = json::array();
                double t = 0.0;
                machine.cycle(dt);  // the inputs as the machine stands
                for (const json& st : args["script"]) {
                    if (st.contains("write")) {
                        // As a PLC writes: coils and holding registers over Modbus.
                        for (const auto& [name, value] : st["write"].items()) {
                            const auto [address, type] = addressOf(name);
                            const int table = address[0] - '0';
                            const auto at = static_cast<std::uint16_t>(std::atol(address.c_str() + 1) - 1);
                            std::string request;
                            if (table == 0) request = core::modbus::writeCoils(transaction++, at, {value.get<double>() != 0.0});
                            else if (table == 4) {
                                std::vector<std::uint16_t> regs(core::bus::typeBytes(type) == 4 ? 2 : 1);
                                std::vector<std::uint16_t> tmp(2);
                                if (type == "REAL") core::modbus::putReal(tmp, 0, value.get<float>());
                                else core::modbus::putDint(tmp, 0, static_cast<std::int32_t>(value.get<double>()));
                                if (regs.size() == 2) regs = tmp;
                                else regs[0] = tmp[1];
                                request = core::modbus::writeRegisters(transaction++, at, regs);
                            } else {
                                throw ToolError(name + " is an input of the PLC: the machine writes it");
                            }
                            core::modbus::answer(request, machine.tables());
                            machine.fromModbus();
                        }
                    }
                    if (st.contains("run")) {
                        const double seconds = st["run"].get<double>();
                        for (double held = 0.0; held < seconds - 1e-12; held += dt) {
                            machine.cycle(dt);
                            t += dt;
                        }
                    }
                    if (st.contains("read")) {
                        json seen = json::object();
                        for (const json& n : st["read"]) {
                            const auto [address, type] = addressOf(n.get<std::string>());
                            const int table = address[0] - '0';
                            const auto at = static_cast<std::uint16_t>(std::atol(address.c_str() + 1) - 1);
                            const bool wide = core::bus::typeBytes(type) == 4;
                            const std::uint8_t function = table == 0 ? 1 : table == 1 ? 2 : table == 3 ? 4 : 3;
                            const std::string reply = core::modbus::answer(core::modbus::readRequest(transaction++, function, at, wide ? 2 : 1), machine.tables());
                            if (table <= 1) {
                                const auto bits = core::modbus::replyBits(reply, 1);
                                seen[n.get<std::string>()] = !bits.empty() && bits[0];
                            } else {
                                const auto regs = core::modbus::replyRegisters(reply);
                                if (type == "REAL") seen[n.get<std::string>()] = core::modbus::getReal(regs, 0);
                                else if (wide) seen[n.get<std::string>()] = core::modbus::getDint(regs, 0);
                                else seen[n.get<std::string>()] = regs.empty() ? 0 : regs[0];
                            }
                        }
                        reads.push_back({{"t", t}, {"values", seen}});
                    }
                }
                json drives = json::array();
                for (std::size_t i = 0; i < links.size(); ++i) {
                    const auto& s = machine.driveStatus()[i];
                    drives.push_back({{"prefix", links[i].prefix}, {"state", core::drive::stateName(s.state)}, {"status", s.statusWord}, {"fault", s.fault}});
                }
                if (args.value("keep", false)) history.execute(document, std::make_unique<core::SetJointsCommand>(machine.joints(), "Virtual commissioning"));
                return json{{"reads", reads}, {"drives", drives}, {"duration", t}, {"problems", machine.problems()}};
            });
        add("virtual_drive",
            "Runs a virtual servo drive the way a PLC talks to it - CiA 402 (CANopen, EtherCAT) or PROFIdrive ('profidrive' "
            "true): 'setup' {unit (mm or degrees per increment, 0.001), max_speed, accel, low, high (software limits), "
            "following_error, reference_speed (PROFIdrive, at NSOLL 0x4000), home_offset}; 'steps' [{cw (control word, e.g. 6, "
            "7, 15, 31 for a new set-point, 128 fault reset; PROFIdrive STW1 0x47E / 0x47F), mode (1 profile position, 3 profile "
            "velocity, 6 homing, 8 CSP, 9 CSV), target (increments), velocity (increments/s; PROFIdrive NSOLL_A), "
            "profile_velocity, seconds (how long the PLC holds this command), fault (raise a fault with this text)}] at 'dt' s "
            "(0.001). 'joint' moves that joint of the open assembly with the drive's position (units); 'poses' true keeps the "
            "motion as the assembly's poses (for motion_study and motion_video). Returns each step's end: state, status word, "
            "actual position and speed, fault.",
            objectSchema({{"setup", {{"type", "object"}}}, {"profidrive", {{"type", "boolean"}}}, {"steps", {{"type", "array"}}}, {"dt", {{"type", "number"}}},
                          {"joint", {{"type", "string"}}}, {"poses", {{"type", "boolean"}}}},
                         {"steps"}),
            [this](const json& args) {
                namespace dr = core::drive;
                dr::DriveSetup setup;
                if (args.contains("setup")) {
                    const json& j = args["setup"];
                    setup.unitsPerIncrement = j.value("unit", setup.unitsPerIncrement);
                    setup.maxSpeed = j.value("max_speed", setup.maxSpeed);
                    setup.accel = j.value("accel", setup.accel);
                    setup.low = j.value("low", setup.low);
                    setup.high = j.value("high", setup.high);
                    setup.followingError = j.value("following_error", setup.followingError);
                    setup.referenceSpeed = j.value("reference_speed", setup.referenceSpeed);
                    setup.homeOffset = j.value("home_offset", setup.homeOffset);
                }
                if (setup.unitsPerIncrement <= 0) throw ToolError("'unit' must be more than 0");
                const core::Joint* joint = nullptr;
                if (args.contains("joint")) {
                    for (const auto& j : document.joints()) {
                        if (j.name == args["joint"].get<std::string>()) joint = &j;
                    }
                    if (!joint) throw ToolError("No joint " + args["joint"].get<std::string>());
                }
                dr::VirtualDrive drive(setup, args.value("profidrive", false));
                if (joint) drive.setPosition(joint->value);
                const double dt = std::clamp(args.value("dt", 0.001), 1e-4, 0.1);
                json out = json::array();
                std::vector<std::pair<double, double>> trace;  // time, position
                double t = 0.0;
                for (const json& st : args["steps"]) {
                    dr::DriveCommand c;
                    c.controlWord = static_cast<std::uint16_t>(st.value("cw", 0));
                    c.mode = static_cast<std::int8_t>(st.value("mode", 1));
                    c.targetPosition = st.value("target", 0);
                    c.targetVelocity = st.value("velocity", 0);
                    c.profileVelocity = st.value("profile_velocity", 0u);
                    if (st.contains("fault")) drive.raiseFault(st["fault"].get<std::string>());
                    const double seconds = std::max(dt, st.value("seconds", dt));
                    dr::DriveStatus s;
                    for (double held = 0.0; held < seconds - 1e-12; held += dt) {
                        s = drive.step(c, dt);
                        t += dt;
                        if (trace.empty() || t - trace.back().first >= 0.05 - 1e-9) trace.push_back({t, drive.position()});
                    }
                    char sw[8];
                    std::snprintf(sw, sizeof sw, "0x%04X", s.statusWord);
                    out.push_back({{"t", t}, {"state", dr::stateName(s.state)}, {"status_word", sw}, {"status", s.statusWord}, {"position", drive.position()},
                                   {"actual_position", s.actualPosition}, {"actual_velocity", s.actualVelocity}, {"homed", drive.homed()}, {"fault", s.fault}});
                }
                json result{{"steps", out}, {"duration", t}, {"position", drive.position()}};
                if (joint && args.value("poses", false)) {
                    // The motion as poses of the assembly: the joint at each trace point.
                    std::vector<core::Pose> poses;
                    double last = 0.0;
                    for (const auto& [at, pos] : trace) {
                        core::Pose p;
                        p.name = "Drive " + std::to_string(poses.size() + 1);
                        p.seconds = poses.empty() ? 1.0 : at - last;
                        for (const auto& j : document.joints()) p.values.push_back({j.id, j.id == joint->id ? pos : j.value});
                        poses.push_back(p);
                        last = at;
                    }
                    history.execute(document, std::make_unique<core::SetPosesCommand>(std::move(poses), "Virtual drive"));
                    result["poses"] = trace.size();
                }
                return result;
            });
        add("signal_bus",
            "The signal bus of the open assembly: every signal between the machine and its PLC - name, type (BOOL, BYTE, WORD, "
            "INT, UINT, DWORD, DINT, UDINT, REAL), direction as the PLC sees it (input from the machine, output to it), source, "
            "comment, and an address per target (s7, codesys, modbus, opcua, ctrl32). 'generate' true takes the signals from "
            "the model (sensors, drives as CiA 402 / PROFIdrive axes, robots' I/O) keeping what was changed by hand; 'assign' "
            "[targets] gives addresses to those without; 'set' [{name, type, direction, comment, address {target: address}}] "
            "changes or adds signals; 'remove' [names]; 'import' a file (TIA Portal tag table .xlsx, PLCopen .xml, .csv) "
            "merged in; 'export' {path, format: tia, plcopen, ctrl32, ctrl32-project, plan32, csv}; ctrl32-project (.yaml) is a "
            "ctrl32 project that is the machine's PLC in virtual commissioning (Modbus TCP to 'host':'port', default "
            "127.0.0.1:1502, board 'target', default raspberry_pi; a starter program powering the drives). Returns the signals "
            "and what is wrong "
            "(a name twice, two signals at one address).",
            objectSchema({{"generate", {{"type", "boolean"}}}, {"assign", {{"type", "array"}}}, {"set", {{"type", "array"}}}, {"remove", {{"type", "array"}}},
                          {"import", {{"type", "string"}}}, {"export", {{"type", "object"}}}}),
            [this](const json& args) {
                namespace sg = core::bus;
                if (document.type() != DocumentType::Assembly) throw ToolError("The open document is not an assembly");
                sg::Bus bus = io::busOf(document);
                bool changed = false;
                if (args.value("generate", false)) {
                    bus = sg::merge(bus, io::modelSignals(document));
                    changed = true;
                }
                if (args.contains("import")) {
                    std::string error;
                    const auto read = io::readBus(args["import"].get<std::string>(), &error);
                    if (!read) throw ToolError(error);
                    for (const auto& r : read->list) {
                        auto it = std::find_if(bus.list.begin(), bus.list.end(), [&](const sg::Signal& x) { return x.name == r.name; });
                        if (it == bus.list.end()) {
                            bus.list.push_back(r);
                        } else {
                            for (const auto& [t, a] : r.address) it->address[t] = a;
                            if (!r.comment.empty()) it->comment = r.comment;
                            it->type = r.type;
                        }
                    }
                    changed = true;
                }
                if (args.contains("set")) {
                    for (const json& j : args["set"]) {
                        const std::string name = j.at("name").get<std::string>();
                        auto it = std::find_if(bus.list.begin(), bus.list.end(), [&](const sg::Signal& x) { return x.name == name; });
                        if (it == bus.list.end()) {
                            bus.list.push_back({});
                            it = std::prev(bus.list.end());
                            it->name = name;
                            it->source = "by hand";
                        }
                        it->type = j.value("type", it->type);
                        if (!sg::validType(it->type)) throw ToolError(name + ": no type " + it->type);
                        it->direction = j.value("direction", it->direction);
                        if (it->direction != "input" && it->direction != "output") throw ToolError(name + ": the direction is input or output");
                        it->comment = j.value("comment", it->comment);
                        if (j.contains("address")) {
                            for (const auto& [t, a] : j["address"].items()) it->address[t] = a.get<std::string>();
                        }
                    }
                    changed = true;
                }
                if (args.contains("remove")) {
                    for (const json& n : args["remove"]) std::erase_if(bus.list, [&](const sg::Signal& x) { return x.name == n.get<std::string>(); });
                    changed = true;
                }
                if (args.contains("assign")) {
                    for (const json& t : args["assign"]) {
                        const std::string target = t.get<std::string>();
                        if (std::find(sg::targets().begin(), sg::targets().end(), target) == sg::targets().end()) throw ToolError("No target " + target);
                        sg::assignAddresses(bus, target);
                    }
                    changed = true;
                }
                if (changed) {
                    auto properties = document.properties();
                    properties[sg::kBusProperty] = sg::busText(bus);
                    history.execute(document, std::make_unique<core::SetRouteCommand>(document.components(), document.mates(), properties, "Signal bus"));
                }
                json out{{"problems", sg::check(bus)}};
                if (args.contains("export")) {
                    std::string error;
                    const std::string path = args["export"].at("path").get<std::string>();
                    core::bus::Ctrl32Link link;
                    const json& e = args["export"];
                    link.host = e.value("host", link.host);
                    link.port = e.value("port", link.port);
                    link.target = e.value("target", link.target);
                    link.name = e.value("name", document.name().empty() ? link.name : document.name());
                    if (!io::writeBus(bus, path, e.value("format", std::string()), &error, link)) throw ToolError(error);
                    out["written"] = path;
                }
                json list = json::array();
                for (const auto& s : bus.list) {
                    json a = json::object();
                    for (const auto& [t, v] : s.address) a[t] = v;
                    list.push_back({{"name", s.name}, {"type", s.type}, {"direction", s.direction}, {"source", s.source}, {"comment", s.comment}, {"address", a},
                                    {"kept", s.kept}});
                }
                out["signals"] = list;
                out["count"] = list.size();
                return out;
            });
        add("tool_mechanism",
            "Sets, lists or removes a tool's mechanism - a gripper's fingers, a slide or a cylinder on the tool: 'name'; "
            "'joints' [{joint (its name in the assembly), open, closed (mm or degrees)}] go from open to closed when the "
            "robot's 'output' (1) comes on - GRIP, or OUT - and back when it goes off (RELEASE), in 'seconds' (0.3). "
            "'remove' true removes it; no 'name' lists them. Robot programs' timelines, videos and collision checks move them.",
            objectSchema({{"name", {{"type", "string"}}}, {"output", {{"type", "integer"}}}, {"seconds", {{"type", "number"}}}, {"joints", {{"type", "array"}}},
                          {"remove", {{"type", "boolean"}}}}),
            [this](const json& args) {
                namespace rb = core::robot;
                const auto list = [&] {
                    json out = json::array();
                    for (const auto& m : io::toolMechanismsOf(document)) {
                        json js = json::array();
                        for (const auto& j : m.joints) js.push_back({{"joint", j.joint}, {"open", j.open}, {"closed", j.closed}});
                        out.push_back({{"name", m.name}, {"output", m.output}, {"seconds", m.seconds}, {"joints", js}});
                    }
                    return out;
                };
                if (!args.contains("name")) return json{{"mechanisms", list()}};
                const std::string name = args["name"].get<std::string>();
                const std::string key = std::string(rb::kToolMechanismProperty) + name;
                auto properties = document.properties();
                if (args.value("remove", false)) {
                    if (!properties.erase(key)) throw ToolError("No tool mechanism " + name);
                } else {
                    rb::ToolMechanism m;
                    if (properties.count(key)) {
                        if (auto old = rb::mechanismFromText(properties[key])) m = *old;
                    }
                    m.name = name;
                    m.output = args.value("output", m.output);
                    m.seconds = std::max(0.0, args.value("seconds", m.seconds));
                    if (args.contains("joints")) {
                        m.joints.clear();
                        for (const json& j : args["joints"]) {
                            const std::string joint = j.at("joint").get<std::string>();
                            if (std::none_of(document.joints().begin(), document.joints().end(), [&](const core::Joint& x) { return x.name == joint; }))
                                throw ToolError("No joint " + joint + " in the assembly");
                            m.joints.push_back({joint, j.value("open", 0.0), j.value("closed", 0.0)});
                        }
                    }
                    if (m.joints.empty()) throw ToolError("Give the mechanism's 'joints'");
                    properties[key] = rb::mechanismText(m);
                }
                history.execute(document, std::make_unique<core::SetRouteCommand>(document.components(), document.mates(), properties, "Tool mechanism"));
                return json{{"mechanisms", list()}};
            });
        add("collision_map",
            "The cell's collision map: pairs of components not checked for collisions (a gripper's fingers in the part they "
            "hold, a dress pack on its robot). Each side a component's name, a robot's name (all its links) or *. 'off' "
            "[[a, b]...] sets the map (empty: everything checked); 'add' and 'remove' change it pair by pair. Returns the "
            "map and the groups it can name.",
            objectSchema({{"off", {{"type", "array"}}}, {"add", {{"type", "array"}}}, {"remove", {{"type", "array"}}}}),
            [this](const json& args) {
                auto map = io::collisionMapOf(document);
                const auto groups = io::collisionGroups(document);
                const auto known = [&](const std::string& n) {
                    return n == "*" || std::any_of(groups.begin(), groups.end(), [&](const io::CollisionGroup& g) { return g.name == n; }) ||
                           std::any_of(document.components().begin(), document.components().end(), [&](const core::Component& x) { return x.name == n; });
                };
                const auto pairs = [&](const char* key) {
                    std::vector<std::pair<std::string, std::string>> out;
                    for (const json& p : args[key]) {
                        if (!p.is_array() || p.size() != 2) throw ToolError(std::string("'") + key + "' pairs are [a, b]");
                        const std::string a = p[0].get<std::string>(), b = p[1].get<std::string>();
                        if (!known(a)) throw ToolError("No component or robot " + a);
                        if (!known(b)) throw ToolError("No component or robot " + b);
                        out.push_back({a, b});
                    }
                    return out;
                };
                const bool change = args.contains("off") || args.contains("add") || args.contains("remove");
                if (args.contains("off")) map = pairs("off");
                if (args.contains("add")) {
                    for (const auto& p : pairs("add")) {
                        if (std::find(map.begin(), map.end(), p) == map.end()) map.push_back(p);
                    }
                }
                if (args.contains("remove")) {
                    for (const auto& p : pairs("remove")) {
                        std::erase_if(map, [&](const auto& q) { return q == p || (q.first == p.second && q.second == p.first); });
                    }
                }
                if (change) {
                    auto properties = document.properties();
                    if (map.empty()) properties.erase(io::kCollisionMapProperty);
                    else properties[io::kCollisionMapProperty] = io::collisionMapText(map);
                    history.execute(document, std::make_unique<core::SetRouteCommand>(document.components(), document.mates(), properties, "Collision map"));
                }
                json off = json::array(), names = json::array();
                for (const auto& [a, b] : map) off.push_back({a, b});
                for (const auto& g : groups) names.push_back({{"name", g.name}, {"robot", g.robot}, {"components", g.components.size()}});
                return json{{"off", off}, {"groups", names}, {"pairs", io::skippedPairs(document).size()}};
            });
        add("robot_reach",
            "The reach of a placed robot ('name'): the outer and inner edges of where its flange (or its tool) gets to in its base's "
            "XZ plane with the first axis at 0 and the wrist straight, mm, and its reach from the first axis.",
            objectSchema({{"name", {{"type", "string"}}}, {"steps", {{"type", "integer"}}}}, {"name"}),
            [this](const json& args) {
                const std::string name = args["name"].get<std::string>();
                for (const auto& r : io::robotsOf(document)) {
                    if (r.name != name) continue;
                    std::string error;
                    const auto model = io::loadRobot(r.folder, &error);
                    if (!model) throw ToolError(error);
                    const auto env = core::robot::reachEnvelope(*model, r.tool, args.value("steps", 90));
                    return json{{"reach", env.reach}, {"outer", env.outer}, {"inner", env.inner}};
                }
                throw ToolError("No robot " + name + " in the assembly");
            });
        add("robot_move",
            "Moves a robot of the open assembly ('name'): to axis values ('axes', degrees, A1 first), or its tool to a pose "
            "('pose': x, y, z in mm and a, b, c in degrees - KUKA's angles: A about Z, B about Y, C about X - in the robot's "
            "base frame, Z up; or 'world': true for the assembly's coordinates, its Y up) found by inverse kinematics from where "
            "it stands, 'position_only' leaving the tool's turn free. 'tool' [x, y, z, a, b, c] sets its tool (TCP) on the "
            "flange first. Returns the axes, whether it reached, how near a singularity it is (0..1) and the tool's pose.",
            objectSchema({{"name", {{"type", "string"}}}, {"axes", {{"type", "array"}}}, {"pose", {{"type", "array"}}},
                          {"world", {{"type", "boolean"}}}, {"position_only", {{"type", "boolean"}}}, {"tool", {{"type", "array"}}}},
                         {"name"}),
            [this](const json& args) {
                namespace rb = core::robot;
                const std::string name = args["name"].get<std::string>();
                auto placed = [&]() -> io::PlacedRobot {
                    for (const auto& r : io::robotsOf(document)) {
                        if (r.name == name) return r;
                    }
                    throw ToolError("No robot " + name + " in the assembly");
                }();
                std::string error;
                const auto model = io::loadRobot(placed.folder, &error);
                if (!model) throw ToolError(error);
                const auto main = model->axes();
                if (args.contains("tool")) {
                    const json& t = args["tool"];
                    const auto at = [&](std::size_t k) { return k < t.size() ? t[k].get<double>() : 0.0; };
                    placed.tool = rb::fromRpy(at(0), at(1), at(2), at(5), at(4), at(3));
                    auto properties = document.properties();
                    properties[std::string(io::kRobotProperty) + name] = io::placedRobotText(placed);
                    history.execute(document, std::make_unique<core::SetRouteCommand>(document.components(), document.mates(), properties, "Robot tool"));
                }
                // Where its axes stand now.
                std::vector<double> now;
                for (const int k : main) {
                    const core::Joint* j = k < static_cast<int>(placed.joints.size()) ? document.findJoint(placed.joints[static_cast<std::size_t>(k)]) : nullptr;
                    now.push_back(j ? j->value : 0.0);
                }
                std::vector<double> axes = now;
                bool reached = true;
                double posErr = 0.0, angErr = 0.0;
                if (args.contains("axes")) {
                    for (std::size_t k = 0; k < axes.size() && k < args["axes"].size(); ++k) axes[k] = args["axes"][k].get<double>();
                } else if (args.contains("pose")) {
                    const json& p = args["pose"];
                    const auto at = [&](std::size_t k) { return k < p.size() ? p[k].get<double>() : 0.0; };
                    core::Transform target = rb::fromRpy(at(0), at(1), at(2), at(5), at(4), at(3));
                    // The assembly's coordinates (Y up) into the robot's base frame (Z up).
                    if (args.value("world", false)) target = placed.base.inverse() * target;
                    const auto ik = rb::inverse(*model, target, now, placed.tool, args.value("position_only", false));
                    axes = ik.axes;
                    reached = ik.reached;
                    posErr = ik.positionError;
                    angErr = ik.angleError;
                }
                auto joints = document.joints();
                for (std::size_t k = 0; k < main.size() && k < axes.size(); ++k) {
                    const std::size_t index = static_cast<std::size_t>(main[k]);
                    if (index < placed.joints.size()) core::driveJoint(joints, placed.joints[index], axes[k]);
                }
                if (!history.execute(document, std::make_unique<core::SetJointsCommand>(std::move(joints), "Move robot " + name, io::robotFreeLinks(placed, *model, axes)))) {
                    throw ToolError("The robot's joints could not be set");
                }
                const auto tcp = rb::flangePose(*model, axes) * placed.tool;
                const auto abc = rb::toRpy(tcp);
                json out{{"name", name}, {"axes", axes}, {"reached", reached}, {"singularity", 1.0 - std::min(1.0, 10.0 * rb::manipulability(*model, axes, placed.tool))},
                         {"pose", {tcp.m[3], tcp.m[7], tcp.m[11], abc[2], abc[1], abc[0]}}};
                if (!reached) out["error"] = {{"position", posErr}, {"angle", angErr}};
                const auto world = placed.base * tcp;
                out["world"] = {world.m[3], world.m[7], world.m[11]};
                return out;
            });
        add("motion_schematic",
            "The motion schematic of a motion model kept in the open assembly ('name', else the first) saved to 'path' "
            "(*.ctrl3ddrw): a kinematic single-line diagram with ISO 3952-1 symbols - motor, couplings, gearboxes by kind "
            "(planetary, spur, worm, bevel, belt), screw with its nut, rack, belt, winder, roll, loads, brake - each with its "
            "tag (IEC 81346), its main value and its output's speed and torque (or force) from the steady state; branches a "
            "row below; warnings under it. 'open' opens it.",
            objectSchema({{"path", {{"type", "string"}}}, {"name", {{"type", "string"}}}, {"title", {{"type", "string"}}}, {"open", {{"type", "boolean"}}}},
                         {"path"}),
            [this](const json& args) {
                const auto models = io::motionModelsOf(document);
                if (models.empty()) throw ToolError("No motion model in the open document: keep one with motion");
                const core::motion::Model* model = &models.front();
                if (args.contains("name")) {
                    model = nullptr;
                    for (const auto& m : models) {
                        if (m.name == args["name"].get<std::string>()) model = &m;
                    }
                    if (model == nullptr) throw ToolError("No motion model " + args["name"].get<std::string>());
                }
                const auto result = core::motion::solve(*model);
                Document drawing = core::motion::schematic(*model, result, args.value("title", model->name + " - motion"));
                const std::string path = args["path"].get<std::string>();
                std::string error;
                if (!io::save(drawing, path, error)) throw ToolError("The drawing could not be saved: " + error);
                const std::string format = core::toString(drawing.drawing().sheets.front().format);
                if (args.value("open", false)) {
                    document = std::move(drawing);
                    history.clear();
                    shape = {};
                }
                return json{{"path", path}, {"model", model->name}, {"format", format}, {"warnings", result.warnings}};
            });
        add("sensors",
            "The sensors in the open assembly (parts with a 'Sensor' property: Toolbox proximity sensors, position switches, "
            "photoelectric and cylinder sensors, encoders), each with its tag (-B1...), type, kind, output, rated and assured "
            "distance, and what it senses now from the geometry: the nearest surface along its axis within its beam, how far, "
            "of which component and material (an inductive one's distance by its material's factor, EN 60947-5-2), and whether "
            "it is on (a position switch: how deep it is pressed). 'signals' adds each one's PLC signal (name, type, comment). "
            "'types' lists the sensor types with their kinds and parameters instead.",
            objectSchema({{"types", {{"type", "boolean"}}}, {"signals", {{"type", "boolean"}}}}),
            [this](const json& args) {
                namespace se = core::sensor;
                if (args.value("types", false)) {
                    json types = json::array();
                    for (const auto type : se::allTypes()) {
                        json params = json::array();
                        for (const auto& p : se::paramsOf(type)) params.push_back({{"id", p.id}, {"label", p.label}, {"unit", p.unit}, {"default", p.value}});
                        types.push_back({{"type", se::typeName(type)}, {"kinds", se::kindsOf(type)}, {"params", params}});
                    }
                    return json{{"types", types}};
                }
                if (document.type() != DocumentType::Assembly) throw ToolError("The open document is not an assembly");
                const auto placed = io::sensorsOf(document);
                const auto built = assemblyBuilder.build(document);
                std::map<core::ComponentId, std::string> names, materials;
                for (const auto& c : document.components()) names[c.id] = c.name;
                std::map<std::string, std::string> roles;  // by component, from the axes' setups
                for (const auto& setup : io::sensorSetupsOf(document)) {
                    for (const auto& a : setup.sensors) roles[a.sensor.component] = a.role;
                }
                json list = json::array();
                for (const auto& p : placed) {
                    const auto& s = p.sensor;
                    const double range = se::lookRange(s);
                    geom::Sensed seen;
                    if (range > 0.0) seen = geom::senseAlong(built, p.origin, p.direction, se::lookRadius(s), range, p.component);
                    std::string material;
                    if (seen.target != 0) {
                        if (!materials.count(seen.target)) materials[seen.target] = io::materialOf(document, seen.target);
                        material = materials[seen.target];
                    }
                    const auto r = se::readAt(p, seen.distance, seen.target, material, false);
                    const auto d = se::distancesOf(s, material.empty() ? "steel" : material);
                    const std::string role = roles.count(p.componentName) ? roles[p.componentName] : std::string();
                    json item{{"tag", s.tag},
                              {"component", p.componentName},
                              {"role", role},
                              {"type", se::typeName(s.type)},
                              {"kind", s.kind},
                              {"output", s.output},
                              {"name", s.name},
                              {"rated", d.rated},
                              {"assured", std::round(d.assured * 100.0) / 100.0},
                              {"on", r.on},
                              {"at", p.origin},
                              {"looks", p.direction}};
                    if (seen.distance >= 0.0) {
                        item["distance"] = std::round(seen.distance * 100.0) / 100.0;
                        item["target"] = names[seen.target];
                        item["material"] = material;
                    }
                    if (s.type == se::SensorType::Limit) item["pressed"] = std::round(r.value * 100.0) / 100.0;
                    if (args.value("signals", false)) {
                        json sig = json::array();
                        for (const auto& g : se::signalsOf(s, role)) sig.push_back({{"name", g.name}, {"type", g.type}, {"comment", g.comment}});
                        item["signals"] = sig;
                    }
                    list.push_back(item);
                }
                return json{{"sensors", list}, {"count", list.size()}};
            });
        add("sensor_axis",
            "An axis with its sensors: where each switches, whether it reaches its cam and whether the axis stops before its "
            "ends after a limit switch. 'axis' takes the setup kept in the open assembly under that name (a linear axis laid with "
            "sensors keeps one); else give 'cam' (mm, 40), 'cam_material' (steel), 'soft' [min, max], 'hard' [min, max] (where "
            "it runs into its ends), 'speed' (m/s), 'decel' (m/s2), 'lead' (mm, for an encoder) and 'sensors': [{role "
            "(limit-, limit+, home, position), at (mm along the axis), gap (mm; a position switch: how deep the cam presses "
            "it), type, kind, output, params}] - 'keep' keeps it under 'name'. Returns each sensor's switching points moving + "
            "and - (with its delay at speed), its pulse at speed, a limit switch's stop and margin, an encoder's resolution and "
            "frequency, warnings; 'position' (mm) adds which are on there; 'from' and 'to' (mm) every switching on that move.",
            objectSchema({{"axis", {{"type", "string"}}}, {"name", {{"type", "string"}}}, {"cam", {{"type", "number"}}},
                          {"cam_material", {{"type", "string"}}}, {"soft", {{"type", "array"}}}, {"hard", {{"type", "array"}}},
                          {"speed", {{"type", "number"}}}, {"decel", {{"type", "number"}}}, {"lead", {{"type", "number"}}},
                          {"sensors", {{"type", "array"}}}, {"keep", {{"type", "boolean"}}}, {"position", {{"type", "number"}}},
                          {"from", {{"type", "number"}}}, {"to", {{"type", "number"}}}}),
            [this](const json& args) {
                namespace se = core::sensor;
                se::AxisSetup setup;
                if (args.contains("axis")) {
                    bool found = false;
                    for (const auto& s : io::sensorSetupsOf(document)) {
                        if (s.axis == args["axis"].get<std::string>()) setup = s, found = true;
                    }
                    if (!found) throw ToolError("No sensors kept for axis " + args["axis"].get<std::string>());
                } else {
                    setup.axis = args.value("name", std::string("X"));
                }
                setup.cam = args.value("cam", setup.cam);
                setup.camMaterial = args.value("cam_material", setup.camMaterial);
                if (args.contains("soft")) setup.softMin = args["soft"].at(0).get<double>(), setup.softMax = args["soft"].at(1).get<double>();
                if (args.contains("hard")) setup.hardMin = args["hard"].at(0).get<double>(), setup.hardMax = args["hard"].at(1).get<double>();
                setup.speed = args.value("speed", setup.speed);
                setup.decel = args.value("decel", setup.decel);
                setup.lead = args.value("lead", setup.lead);
                if (args.contains("sensors")) {
                    setup.sensors.clear();
                    int n = 0;
                    for (const json& item : args["sensors"]) {
                        se::AxisSensor a;
                        const auto type = se::typeFromName(item.value("type", std::string("inductive")));
                        if (!type) throw ParamError("unknown sensor type " + item.value("type", std::string()));
                        a.sensor.type = *type;
                        a.sensor.kind = item.value("kind", se::kindsOf(*type).front());
                        a.sensor.output = item.value("output", std::string("PNP NO"));
                        const json params = item.value("params", json::object());
                        for (const auto& [k, v] : params.items()) a.sensor.params[k] = v.get<double>();
                        a.sensor.tag = item.value("tag", "-B" + std::to_string(++n));
                        a.role = item.value("role", std::string("position"));
                        a.at = item.value("at", 0.0);
                        a.gap = item.value("gap", 1.0);
                        setup.sensors.push_back(a);
                    }
                }
                const auto check = se::checkAxis(setup);
                json out = sensorCheckJson(setup, check);
                if (args.contains("position")) out["on"] = se::statesAt(setup, args["position"].get<double>());
                if (args.contains("from") && args.contains("to")) {
                    json edges = json::array();
                    for (const auto& e : se::sweep(setup, args["from"].get<double>(), args["to"].get<double>())) {
                        edges.push_back({{"tag", e.tag}, {"on", e.on}, {"time", std::round(e.time * 1e5) / 1e5}, {"position", std::round(e.position * 100.0) / 100.0}});
                    }
                    out["edges"] = edges;
                }
                if (args.value("keep", false)) {
                    if (document.type() != DocumentType::Assembly) throw ToolError("The open document is not an assembly");
                    auto properties = document.properties();
                    properties[std::string(se::kSensorsProperty) + setup.axis] = se::axisSetupText(setup);
                    if (!history.execute(document, std::make_unique<core::SetRouteCommand>(document.components(), document.mates(), properties,
                                                                                         "Sensors " + setup.axis))) {
                        throw ToolError("The sensors could not be kept");
                    }
                    out["kept"] = true;
                }
                return out;
            });
        add("panels", "The electrical panels kept in the open assembly: name, enclosure, devices.", objectSchema(), [this](const json&) {
            json panels = json::array();
            for (const auto& panel : io::panelsOf(document)) {
                json devices = json::array();
                for (const auto& d : panel.devices) devices.push_back({{"tag", d.tag}, {"count", d.count}, {"device", d.device}});
                panels.push_back({{"name", panel.name}, {"enclosure", panel.enclosure}, {"reserve", panel.reserve}, {"devices", devices}});
            }
            return json{{"panels", panels}};
        });
        add("remove_panel", "Takes an electrical panel out of the open assembly: its parts and its definition. Undoable.",
            objectSchema({{"name", {{"type", "string"}}}}, {"name"}), [this](const json& args) {
                const std::string name = args["name"].get<std::string>();
                if (document.properties().count(core::piping::kPanelProperty + name) == 0) throw ToolError("No panel " + name);
                std::vector<core::Component> components;
                std::vector<core::Mate> mates;
                std::map<std::string, std::string> properties;
                io::withoutPanel(document, name, components, mates, properties);
                history.execute(document, std::make_unique<core::SetRouteCommand>(components, mates, properties, "Remove panel " + name));
                return json{{"components", document.components().size()}};
            });
        add("pipe_racks", "The pipe racks kept in the open assembly: name, spec, start and end.", objectSchema(), [this](const json&) {
            json racks = json::array();
            for (const auto& rack : io::racksOf(document)) {
                json spec = json::object();
                for (const auto& f : core::piping::rackFields(rack.spec)) spec[f.id] = f.value;
                racks.push_back({{"name", rack.name}, {"spec", spec}, {"start", rack.start}, {"end", rack.end}});
            }
            return json{{"racks", racks}};
        });
        add("remove_rack", "Takes a pipe rack out of the open assembly: its members and its definition; the routes with "
            "supports are laid again off it. Undoable.",
            objectSchema({{"name", {{"type", "string"}}}}, {"name"}), [this](const json& args) {
                const std::string name = args["name"].get<std::string>();
                if (document.properties().count(core::piping::kRackProperty + name) == 0) throw ToolError("No rack " + name);
                std::string error;
                auto made = io::removeRack(document, name, error);
                if (!made) throw ToolError("The rack cannot be removed: " + error);
                history.execute(document, std::make_unique<core::SetRouteCommand>(made->components, made->mates, made->properties, "Remove rack " + name));
                return json{{"components", document.components().size()}, {"relaid", made->relaid}};
            });
        add("remove_route", "Takes a pipe route out of the open assembly: its components and its definition. Undoable.",
            objectSchema({{"name", {{"type", "string"}}}}, {"name"}), [this](const json& args) {
                const std::string name = args["name"].get<std::string>();
                if (document.properties().count(core::piping::kRouteProperty + name) == 0) {
                    throw ToolError("No route " + name);
                }
                std::vector<core::Component> components;
                std::vector<core::Mate> mates;
                std::map<std::string, std::string> properties;
                io::withoutRoute(document, name, components, mates, properties);
                history.execute(document, std::make_unique<core::SetRouteCommand>(components, mates, properties, "Remove route " + name));
                return json{{"components", document.components().size()}};
            });
    }

    // ---- Drawings ------------------------------------------------------------------------

    core::Drawing& requireDrawingDocument() {
        if (document.type() != DocumentType::Drawing) {
            throw ToolError("The open document is not a drawing. Start one with new_drawing or open a *.ctrl3ddrw file.");
        }
        return const_cast<core::Drawing&>(document.drawing());
    }

    static json revisionsJson(const core::Sheet& sheet) {
        json out = json::array();
        for (const core::Revision& revision : sheet.revisions) {
            out.push_back({{"letter", revision.letter}, {"description", revision.description}, {"date", revision.date},
                           {"by", revision.by}});
        }
        return out;
    }

    // "#rrggbb" (or "rrggbb") as 0xRRGGBB; "" for none (-1).
    static int colourFrom(const json& value) {
        if (!value.is_string()) {
            throw ParamError("a colour is \"#rrggbb\", or \"\" for none");
        }
        std::string text = value.get<std::string>();
        if (text.empty()) {
            return -1;
        }
        if (text.front() == '#') {
            text.erase(0, 1);
        }
        if (text.size() != 6 || text.find_first_not_of("0123456789abcdefABCDEF") != std::string::npos) {
            throw ParamError("a colour is \"#rrggbb\", or \"\" for none");
        }
        return static_cast<int>(std::stoul(text, nullptr, 16));
    }

    static std::string colourText(int colour) {
        if (colour < 0) {
            return {};
        }
        char text[8];
        std::snprintf(text, sizeof text, "#%06x", colour & 0xFFFFFF);
        return text;
    }

    static core::DrawingTable* findTable(core::Drawing& drawing, int id) {
        for (core::Sheet& sheet : drawing.sheets) {
            for (core::DrawingTable& table : sheet.tables) {
                if (table.id == id) {
                    return &table;
                }
            }
        }
        throw ParamError("there is no table " + std::to_string(id));
    }

    static void applyTableArgs(core::DrawingTable& table, const json& args) {
        if (args.contains("cells")) {
            if (!args["cells"].is_array()) {
                throw ParamError("'cells' is a list of rows of texts");
            }
            table.cells.clear();
            for (const json& row : args["cells"]) {
                if (!row.is_array()) {
                    throw ParamError("'cells' is a list of rows of texts");
                }
                std::vector<std::string> cells;
                for (const json& cell : row) {
                    cells.push_back(cell.is_string() ? cell.get<std::string>() : cell.is_null() ? std::string() : cell.dump());
                }
                table.cells.push_back(std::move(cells));
            }
        }
        if (args.contains("at")) {
            if (!args["at"].is_array() || args["at"].size() != 2) {
                throw ParamError("'at' is [x, y] on the paper");
            }
            table.at = {args["at"][0].get<double>(), args["at"][1].get<double>()};
        }
        if (args.contains("widths")) {
            table.widths = args["widths"].get<std::vector<double>>();
        }
        if (args.contains("header")) table.header = args["header"].get<bool>();
        if (args.contains("row_height")) table.rowHeight = std::clamp(args["row_height"].get<double>(), 3.0, 50.0);
    }

    static std::size_t sheetIndex(const json& args, const core::Drawing& drawing) {
        const int index = args.contains("sheet") && args["sheet"].is_number_integer() ? args["sheet"].get<int>() : 1;
        if (index < 1 || static_cast<std::size_t>(index) > drawing.sheets.size()) {
            throw ParamError("'sheet' counts the sheets from 1; the drawing has " + std::to_string(drawing.sheets.size()));
        }
        return static_cast<std::size_t>(index - 1);
    }

    // "1:2", "2:1", 0.5 or [1, 2].
    static std::array<double, 2> scaleFrom(const json& value) {
        if (value.is_number()) {
            const double factor = value.get<double>();
            if (!(factor > 0.0)) {
                throw ParamError("a scale must be more than nothing");
            }
            return factor >= 1.0 ? std::array<double, 2>{factor, 1.0} : std::array<double, 2>{1.0, 1.0 / factor};
        }
        if (value.is_array() && value.size() == 2 && value[0].is_number() && value[1].is_number()) {
            const std::array<double, 2> pair{value[0].get<double>(), value[1].get<double>()};
            if (pair[0] > 0.0 && pair[1] > 0.0) {
                return pair;
            }
        }
        if (value.is_string()) {
            const std::string text = value.get<std::string>();
            const auto colon = text.find(':');
            if (colon != std::string::npos) {
                try {
                    const double a = std::stod(text.substr(0, colon)), b = std::stod(text.substr(colon + 1));
                    if (a > 0.0 && b > 0.0) {
                        return {a, b};
                    }
                } catch (const std::exception&) {
                }
            }
        }
        throw ParamError("a scale is \"1:2\", \"5:1\", a number (0.5) or [1, 2]");
    }

    static core::ViewOrientation orientationFrom(const json& args) {
        if (args.contains("orientation")) {
            if (!args["orientation"].is_string()) {
                throw ParamError("'orientation' is a name: front, back, top, bottom, left, right, isometric, dimetric, trimetric");
            }
            const auto named = core::namedOrientation(args["orientation"].get<std::string>());
            if (!named) {
                throw ParamError("'orientation' is front, back, top, bottom, left, right, isometric, dimetric or trimetric");
            }
            return *named;
        }
        if (args.contains("eye") && args.contains("right")) {
            const auto vec = [](const json& value, const char* name) {
                if (!value.is_array() || value.size() != 3) {
                    throw ParamError(std::string("'") + name + "' is [x, y, z]");
                }
                core::Vec3d v{value[0].get<double>(), value[1].get<double>(), value[2].get<double>()};
                const double length = std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
                if (length < 1e-9) {
                    throw ParamError(std::string("'") + name + "' has no length");
                }
                return core::Vec3d{v[0] / length, v[1] / length, v[2] / length};
            };
            core::ViewOrientation orientation;
            orientation.eye = vec(args["eye"], "eye");
            const core::Vec3d right = vec(args["right"], "right");
            // Square to the eye.
            const double along = right[0] * orientation.eye[0] + right[1] * orientation.eye[1] + right[2] * orientation.eye[2];
            core::Vec3d square{right[0] - along * orientation.eye[0], right[1] - along * orientation.eye[1],
                               right[2] - along * orientation.eye[2]};
            const double length = std::sqrt(square[0] * square[0] + square[1] * square[1] + square[2] * square[2]);
            if (length < 1e-6) {
                throw ParamError("'right' must not point along 'eye'");
            }
            orientation.right = {square[0] / length, square[1] / length, square[2] / length};
            return orientation;
        }
        return *core::namedOrientation("front");
    }

    json viewJson(const core::Drawing& drawing, const core::DrawingView& view,
                  const std::map<core::ViewId, std::array<double, 4>>& boxes) const {
        const core::ViewOrientation orientation = drawing.viewOrientation(view);
        const core::Point2 at = drawing.viewPosition(view);
        const double scale = drawing.viewScale(view);
        json item = {{"id", view.id},
                     {"name", view.name},
                     {"source", drawing.viewSource(view)},
                     {"orientation", core::orientationName(orientation)},
                     {"eye", {orientation.eye[0], orientation.eye[1], orientation.eye[2]}},
                     {"right", {orientation.right[0], orientation.right[1], orientation.right[2]}},
                     {"position", {at.x, at.y}},
                     {"scale", scale >= 1.0 ? core::scaleText(scale, 1.0) : core::scaleText(1.0, 1.0 / scale)},
                     {"ownScale", view.scale > 0.0},
                     {"hiddenLines", view.hiddenLines},
                     {"brokenOuts", view.brokenOuts.size()},
                     {"cropped", view.crop.size() >= 3},
                     {"exploded", view.explode.size()},
                     {"pose", view.pose},
                     {"alternates", view.alternates},
                     {"hatches", view.hatches.size()},
                     {"hiddenCentres", view.hiddenCentres.size()},
                     {"tangentLines", view.tangentLines}};
        if (view.projected()) {
            item["parent"] = view.parent;
            item["side"] = core::toString(view.side);
            item["offset"] = view.offset;
        } else if (view.parent != 0) {
            item["parent"] = view.parent;
        }
        item["kind"] = core::toString(view.kind);
        if (view.kind == core::ViewKind::Section || view.kind == core::ViewKind::Auxiliary) {
            json cut = json::array();
            for (const auto& p : core::sectionPath(view)) {
                cut.push_back(json::array({p.x, p.y}));
            }
            item["cut"] = std::move(cut);
            if (view.half) {
                item["half"] = true;
            }
            if (view.aligned) {
                item["aligned"] = true;
            }
            if (view.profileOnly) {
                item["profileOnly"] = true;
            }
            if (view.revolved) {
                item["revolved"] = true;
            }
        }
        if (!view.letter.empty()) {
            item["letter"] = view.letter;
        }
        if (!view.label.empty()) {
            item["label"] = view.label;
        }
        if (const auto box = boxes.find(view.id); box != boxes.end()) {
            item["box"] = {box->second[0], box->second[1], box->second[2], box->second[3]};
        }
        return item;
    }

    static json tablesJson(const core::Sheet& sheet, const geom::SheetPicture& picture) {
        json tables = json::array();
        for (const core::DrawingTable& table : sheet.tables) {
            json one = {{"id", table.id}, {"cells", table.cells}, {"at", {table.at.x, table.at.y}}, {"header", table.header}};
            if (const auto box = picture.tables.find(table.id); box != picture.tables.end()) {
                one["box"] = {box->second[0], box->second[1], box->second[2], box->second[3]};
            }
            tables.push_back(std::move(one));
        }
        return tables;
    }

    json partsJson(const core::Drawing& drawing, const core::Sheet& sheet) {
        if (!sheet.partsList || sheet.views.empty()) {
            return nullptr;
        }
        const geom::DrawingBuilder::PartsTable table = drawingBuilder.partsTable(drawing, sheet);
        json rows = json::array();
        for (std::size_t r = 0; r < table.rows.size(); ++r) {
            json row = json::object();
            for (std::size_t c = 0; c < table.columns.size(); ++c) {
                const std::string& value = table.rows[r][c];
                const std::string& key = table.columns[c].key;
                if ((key == "item" || key == "quantity") && !value.empty() && value.find_first_not_of("0123456789") == std::string::npos) {
                    row[key] = std::stoi(value);
                } else {
                    row[key] = value;
                }
            }
            if (!table.files[r].empty()) {
                row["path"] = table.files[r];
            }
            rows.push_back(std::move(row));
        }
        return rows;
    }

    json drawingJson() {
        const core::Drawing& drawing = document.drawing();
        json sheets = json::array();
        for (std::size_t i = 0; i < drawing.sheets.size(); ++i) {
            const core::Sheet& sheet = drawing.sheets[i];
            const geom::SheetPicture picture = drawingBuilder.draw(drawing, i);
            json views = json::array();
            for (const core::DrawingView& view : sheet.views) {
                views.push_back(viewJson(drawing, view, picture.views));
                const auto lines = picture.centreLines.find(view.id);
                views.back()["centreLines"] = lines == picture.centreLines.end() ? json::array() : json(lines->second);
            }
            json fields = json::object();
            for (const auto& [key, value] : sheet.titleBlock.fields) {
                fields[key] = value;
            }
            json annotations = json::array();
            const std::map<int, int> renumbered =
                sheet.partsList && (sheet.partsRenumber || sheet.partsLevel != core::PartsLevel::TopLevel)
                    ? drawingBuilder.partsTable(drawing, sheet).renumbered
                    : std::map<int, int>{};
            const auto shown = [&](const std::string& text) {
                try {
                    const auto found = renumbered.find(std::stoi(text));
                    if (found != renumbered.end()) {
                        return std::to_string(found->second);
                    }
                } catch (...) {
                }
                return text;
            };
            for (const core::Annotation& annotation : sheet.annotations) {
                json item = {{"id", annotation.id},
                             {"view", annotation.view},
                             {"kind", core::toString(annotation.kind)},
                             {"text", core::dimensionText(annotation, sheet.numbers())}};
                if (annotation.kind == core::AnnotationKind::Balloon) {
                    // As shown: the parts list may number its items anew.
                    item["text"] = shown(annotation.text);
                    if (!annotation.stack.empty()) {
                        json stack = json::array();
                        for (const std::string& each : annotation.stack) {
                            stack.push_back(shown(each));
                        }
                        item["stack"] = std::move(stack);
                    }
                }
                if (const auto value = core::measuredValue(annotation)) {
                    item["value"] = *value;
                }
                if (annotation.tolerance != core::ToleranceKind::None) {
                    item["tolerance"] = core::toString(annotation.tolerance);
                }
                if (!annotation.layer.empty()) item["layer"] = annotation.layer;
                if (annotation.colour >= 0) item["colour"] = colourText(annotation.colour);
                if (annotation.lineWidth > 0.0) item["lineWidth"] = annotation.lineWidth;
                if (annotation.kind == core::AnnotationKind::Underlay && annotation.underlay) {
                    const core::Underlay& u = *annotation.underlay;
                    item["source"] = u.source;
                    item["scale"] = annotation.radius;
                    item["rotation"] = annotation.upper;
                    item["titleBlock"] = annotation.framed;
                    item["paths"] = u.paths.size();
                    item["texts"] = u.texts.size();
                    item["size"] = json::array({(u.high.x - u.low.x) * annotation.radius, (u.high.y - u.low.y) * annotation.radius});
                }
                if (annotation.kind == core::AnnotationKind::Sketch) {
                    item["text"] = annotation.text;
                    item["shape"] = core::toString(annotation.shape);
                    item["line"] = core::toString(annotation.line);
                }
                if (annotation.tolerance == core::ToleranceKind::Fit) {
                    item["fit"] = annotation.fit;
                    item["fitDisplay"] = core::toString(annotation.fitDisplay);
                    if (const auto deviations = core::fitDeviations(annotation)) {
                        item["deviations"] = {(*deviations)[0], (*deviations)[1]};
                    }
                }
                if (annotation.kind == core::AnnotationKind::Geometric) {
                    item["characteristic"] = core::toString(annotation.characteristic);
                    item["value"] = annotation.upper;
                    item["datums"] = annotation.datums;
                }
                if (const auto box = picture.annotations.find(annotation.id); box != picture.annotations.end()) {
                    item["box"] = {box->second[0], box->second[1], box->second[2], box->second[3]};
                }
                annotations.push_back(std::move(item));
            }
            const auto size = sheet.size();
            std::size_t lines = 0;
            for (const geom::DrawingItem& item : picture.items) {
                lines += item.view != 0 && item.kind != geom::DrawingItem::Kind::Text ? 1 : 0;
            }
            sheets.push_back({{"sheet", i + 1},
                              {"name", sheet.name},
                              {"format", core::toString(sheet.format)},
                              {"landscape", sheet.landscape},
                              {"size", {size[0], size[1]}},
                              {"scale", core::scaleText(sheet.scaleNumerator, sheet.scaleDenominator)},
                              {"projection", core::toString(sheet.projection)},
                              {"standard", core::toString(sheet.standard)},
                              {"hatchByMaterial", sheet.hatchByMaterial},
                              {"fitTable", sheet.fitTable},
                              {"tables", tablesJson(sheet, picture)},
                              {"titleBlock", fields},
                              {"revisions", revisionsJson(sheet)},
                              {"titleLayout", sheet.titleBlock.layout.cells.empty() ? core::defaultTitleLayout(sheet.standard).name
                                                                                    : sheet.titleBlock.layout.name},
                              {"views", views},
                              {"annotations", annotations},
                              {"partsList", partsJson(drawing, sheet)},
                              {"lines", lines},
                              {"warnings", picture.warnings}});
        }
        json layers = json::array();
        for (const core::DrawingLayer& layer : drawing.layers) {
            layers.push_back({{"name", layer.name}, {"colour", colourText(layer.colour)}, {"width", layer.width},
                              {"shown", layer.shown}, {"printed", layer.printed}});
        }
        return {{"name", document.name()}, {"type", "Drawing"}, {"sheets", sheets}, {"layers", layers}, {"canUndo", history.canUndo()},
                {"canRedo", history.canRedo()}};
    }

    // A point of an annotation: in the view's plane (model mm), or with 'paper' in mm on the sheet.
    core::Point2 annotationPoint(const json& value, const geom::ViewFrame& frame, bool paper, const char* what) {
        if (!value.is_array() || value.size() != 2 || !value[0].is_number() || !value[1].is_number()) {
            throw ParamError(std::string("'") + what + "' is [x, y]");
        }
        const double x = value[0].get<double>(), y = value[1].get<double>();
        return paper ? frame.fromPaper(x, y) : core::Point2{x, y};
    }

    geom::ViewFrame viewFrame(const core::Drawing& drawing, core::ViewId id) {
        if (id == 0) {
            return {};  // the sheet itself: paper mm
        }
        const auto sheet = drawing.sheetOf(id);
        if (!sheet) {
            throw ParamError("there is no view " + std::to_string(id));
        }
        const geom::SheetPicture picture = drawingBuilder.draw(drawing, *sheet);
        const auto frame = picture.frames.find(id);
        if (frame == picture.frames.end()) {
            throw ToolError("view " + std::to_string(id) + " shows nothing, so it cannot be dimensioned");
        }
        return frame->second;
    }

    // Fills an annotation from the arguments of add_dimension, add_note or set_annotation.
    void applyAnnotationArgs(core::Annotation& annotation, const json& args, const geom::ViewFrame& frame) {
        const bool paper = args.value("paper", false);
        if (args.contains("kind")) {
            const auto kind = args["kind"].is_string() ? core::annotationKindFrom(args["kind"].get<std::string>()) : std::nullopt;
            if (!kind) {
                throw ParamError("'kind' is horizontal, vertical, aligned, angle, radius, diameter, ordinate_horizontal, "
                                 "ordinate_vertical or note");
            }
            annotation.kind = *kind;
        }
        if (args.contains("points")) {
            if (!args["points"].is_array()) {
                throw ParamError("'points' is a list of [x, y]");
            }
            annotation.points.clear();
            for (const json& point : args["points"]) {
                annotation.points.push_back(annotationPoint(point, frame, paper, "points"));
            }
        }
        if (args.contains("centre")) {
            annotation.centre = annotationPoint(args["centre"], frame, paper, "centre");
        }
        if (args.contains("radius")) {
            annotation.radius = args["radius"].get<double>() / (paper ? frame.scale : 1.0);
        }
        if (args.contains("place")) {
            annotation.place = annotationPoint(args["place"], frame, paper, "place");
        }
        for (const char* key : {"text", "prefix", "suffix", "fit"}) {
            if (args.contains(key)) {
                if (!args[key].is_string()) {
                    throw ParamError(std::string("'") + key + "' is text");
                }
                std::string& field = std::string(key) == "text"     ? annotation.text
                                     : std::string(key) == "prefix" ? annotation.prefix
                                     : std::string(key) == "suffix" ? annotation.suffix
                                                                    : annotation.fit;
                field = args[key].get<std::string>();
            }
        }
        if (args.contains("tolerance")) {
            const auto tolerance =
                args["tolerance"].is_string() ? core::toleranceKindFrom(args["tolerance"].get<std::string>()) : std::nullopt;
            if (!tolerance) {
                throw ParamError("'tolerance' is none, symmetric, deviation, fit, basic or reference");
            }
            annotation.tolerance = *tolerance;
        }
        if (args.contains("fit_display")) {
            const auto display = args["fit_display"].is_string() ? core::fitDisplayFrom(args["fit_display"].get<std::string>()) : std::nullopt;
            if (!display) {
                throw ParamError("'fit_display' is code, code_and_deviations, deviations or limits");
            }
            annotation.fitDisplay = *display;
        }
        if (annotation.tolerance == core::ToleranceKind::Fit && !annotation.fit.empty() && args.contains("fit")) {
            // A class ISO 286 does not know is kept as written, but not as a fit of one class with a bad name.
            const std::string& fit = annotation.fit;
            const auto slash = fit.find('/');
            for (const std::string& each : slash == std::string::npos ? std::vector<std::string>{fit}
                                                                       : std::vector<std::string>{fit.substr(0, slash), fit.substr(slash + 1)}) {
                if (!core::isoDeviations(100.0, each)) {
                    throw ParamError("'" + each + "' is not a tolerance class of ISO 286 (H7, g6, js9...)");
                }
            }
        }
        if (args.contains("upper")) annotation.upper = args["upper"].get<double>();
        if (args.contains("lower")) annotation.lower = args["lower"].get<double>();
        if (args.contains("decimals")) annotation.decimals = std::clamp(args["decimals"].get<int>(), -1, 6);
        const bool linear = annotation.kind == core::AnnotationKind::Horizontal ||
                            annotation.kind == core::AnnotationKind::Vertical || annotation.kind == core::AnnotationKind::Aligned;
        if (linear && annotation.points.size() != 2) {
            throw ParamError("a distance takes two 'points'");
        }
        if (annotation.kind == core::AnnotationKind::Angle && annotation.points.size() != 4) {
            throw ParamError("an angle takes four 'points': two on each line");
        }
        if (annotation.kind == core::AnnotationKind::Chamfer &&
            (annotation.points.size() != 4 || !core::chamferSize(annotation))) {
            throw ParamError("a chamfer takes four 'points': two on its edge, then two on the edge it cuts, at an angle to it");
        }
        if (core::isOrdinate(annotation.kind) && annotation.points.size() < 2) {
            throw ParamError("ordinate dimensions take the origin and at least one point");
        }
        if ((annotation.kind == core::AnnotationKind::Radius || annotation.kind == core::AnnotationKind::Diameter) &&
            !(annotation.radius > 0.0)) {
            throw ParamError("a radius or a diameter takes 'centre' and 'radius' of the circle");
        }
        if (args.contains("characteristic")) {
            const auto characteristic = args["characteristic"].is_string()
                                            ? core::geometricCharacteristicFrom(args["characteristic"].get<std::string>())
                                            : std::nullopt;
            if (!characteristic) {
                throw ParamError("'characteristic' is straightness, flatness, circularity, cylindricity, line_profile, "
                                 "surface_profile, parallelism, perpendicularity, angularity, position, concentricity, "
                                 "symmetry, circular_runout or total_runout");
            }
            annotation.characteristic = *characteristic;
        }
        if (args.contains("value")) annotation.upper = args["value"].get<double>();
        if (args.contains("zone_diameter")) annotation.zoneDiameter = args["zone_diameter"].get<bool>();
        if (args.contains("modifier")) {
            const std::string modifier = args["modifier"].is_string() ? args["modifier"].get<std::string>() : std::string("?");
            if (modifier != "" && modifier != "M" && modifier != "L") {
                throw ParamError("'modifier' is M (maximum material), L (least material) or empty");
            }
            annotation.modifier = modifier;
        }
        if (args.contains("layer")) {
            annotation.layer = args["layer"].is_string() ? args["layer"].get<std::string>() : std::string();
        }
        if (args.contains("colour")) {
            annotation.colour = colourFrom(args["colour"]);
        }
        if (args.contains("line_width")) {
            annotation.lineWidth = std::clamp(args["line_width"].get<double>(), 0.0, 5.0);
        }
        if (args.contains("stack")) {
            if (!args["stack"].is_array()) {
                throw ParamError("'stack' is the item numbers stacked beside a balloon");
            }
            annotation.stack.clear();
            for (const json& each : args["stack"]) {
                annotation.stack.push_back(each.is_string() ? each.get<std::string>() : each.dump());
            }
        }
        if (args.contains("stack_side")) {
            const std::string side = args["stack_side"].is_string() ? args["stack_side"].get<std::string>() : std::string();
            annotation.stackSide = side == "down" ? 1 : side == "left" ? 2 : side == "up" ? 3 : side == "right" ? 0 : -1;
            if (annotation.stackSide < 0) {
                throw ParamError("'stack_side' is right, down, left or up");
            }
        }
        if (args.contains("datums")) {
            if (!args["datums"].is_array()) {
                throw ParamError("'datums' is a list of letters, e.g. [\"A\", \"B\"]");
            }
            annotation.datums.clear();
            for (const json& datum : args["datums"]) {
                if (!datum.is_string()) {
                    throw ParamError("'datums' is a list of letters, e.g. [\"A\", \"B\"]");
                }
                if (!datum.get<std::string>().empty()) {
                    annotation.datums.push_back(datum.get<std::string>());
                }
            }
            if (annotation.datums.size() > 3) {
                throw ParamError("a geometric tolerance takes at most three datums");
            }
        }
        if (annotation.kind == core::AnnotationKind::Geometric) {
            if (!(annotation.upper > 0.0)) {
                throw ParamError("a geometric tolerance takes its 'value' (mm, more than 0)");
            }
            if (!core::takesDatums(annotation.characteristic) && !annotation.datums.empty()) {
                throw ParamError(std::string(core::toString(annotation.characteristic)) + " is a form tolerance: it takes no datums");
            }
        }
        const auto weldSide = [](const json& from, const char* key) {
            if (!from.is_object()) {
                throw ParamError(std::string("'") + key + "' is an object: kind, size, length, contour");
            }
            core::WeldSide side;
            const auto kind = core::weldKindFrom(from.value("kind", std::string("none")));
            if (!kind) {
                throw ParamError(std::string("the 'kind' of '") + key +
                                 "' is none, fillet, square, v, bevel, y, bevel_y, u, j, plug, spot or seam");
            }
            side.kind = *kind;
            side.size = from.value("size", std::string());
            side.length = from.value("length", std::string());
            const auto contour = core::weldContourFrom(from.value("contour", std::string("none")));
            if (!contour) {
                throw ParamError(std::string("the 'contour' of '") + key + "' is none, flat, convex or concave");
            }
            side.contour = *contour;
            return side;
        };
        if (args.contains("arrow_side")) annotation.weldArrow = weldSide(args["arrow_side"], "arrow_side");
        if (args.contains("other_side")) annotation.weldOther = weldSide(args["other_side"], "other_side");
        if (args.contains("all_around")) annotation.allAround = args["all_around"].get<bool>();
        if (args.contains("field_weld")) annotation.fieldWeld = args["field_weld"].get<bool>();
        if (annotation.kind == core::AnnotationKind::Weld && annotation.weldArrow.kind == core::WeldKind::None &&
            annotation.weldOther.kind == core::WeldKind::None) {
            throw ParamError("a welding symbol takes a weld on 'arrow_side' or 'other_side'");
        }
        if (annotation.kind == core::AnnotationKind::Datum && annotation.text.empty()) {
            throw ParamError("a datum takes its letter in 'text'");
        }
        if (args.contains("process")) {
            const std::string process = args["process"].is_string() ? args["process"].get<std::string>() : std::string();
            if (process == "any") annotation.process = core::SurfaceProcess::Any;
            else if (process == "remove") annotation.process = core::SurfaceProcess::RemoveMaterial;
            else if (process == "keep") annotation.process = core::SurfaceProcess::KeepMaterial;
            else throw ParamError("'process' is any, remove or keep");
        }
        const bool symbol = annotation.kind == core::AnnotationKind::Note || annotation.kind == core::AnnotationKind::Surface ||
                            annotation.kind == core::AnnotationKind::Balloon || annotation.kind == core::AnnotationKind::HoleTable ||
                            annotation.kind == core::AnnotationKind::Geometric || annotation.kind == core::AnnotationKind::Datum ||
                            annotation.kind == core::AnnotationKind::Weld || annotation.kind == core::AnnotationKind::RevisionMark;
        if (!symbol && !core::measuredValue(annotation)) {
            throw ParamError("the points give no value: two at the same place, or two lines that are parallel");
        }
    }

    // Applies a changed drawing as one undoable step and answers with the drawing.
    json commitDrawing(core::Drawing drawing, const char* name) {
        drawingBuilder.anchorAnnotations(drawing);
        if (!history.execute(document, std::make_unique<core::SetDrawingCommand>(std::move(drawing), name))) {
            throw ToolError("The drawing could not be changed");
        }
        return drawingJson();
    }

    void applySheetArgs(core::Sheet& sheet, const json& args) {
        if (args.contains("format")) {
            const auto format = args["format"].is_string() ? core::sheetFormatFrom(args["format"].get<std::string>()) : std::nullopt;
            if (!format) {
                throw ParamError("'format' is A4, A3, A2, A1, A0 or Custom");
            }
            sheet.format = *format;
        }
        if (args.contains("hatch_by_material")) {
            sheet.hatchByMaterial = args["hatch_by_material"].get<bool>();
        }
        if (args.contains("fit_table")) {
            sheet.fitTable = args["fit_table"].get<bool>();
        }
        if (args.contains("landscape")) {
            sheet.landscape = args["landscape"].get<bool>();
        }
        if (args.contains("parts_list")) {
            sheet.partsList = args["parts_list"].get<bool>();
        }
        if (args.contains("line_thick")) sheet.lineThick = std::max(0.0, args["line_thick"].get<double>());
        if (args.contains("line_thin")) sheet.lineThin = std::max(0.0, args["line_thin"].get<double>());
        if (args.contains("text_height")) sheet.textHeight = std::max(0.0, args["text_height"].get<double>());
        if (args.contains("decimal_sign")) {
            const std::string sign = args["decimal_sign"].get<std::string>();
            sheet.decimalSign = sign == "comma" ? 1 : sign == "point" ? 2 : 0;
        }
        if (args.contains("arrows")) {
            const std::string kind = args["arrows"].get<std::string>();
            sheet.arrowKind = kind == "filled" ? 1 : kind == "open" ? 2 : kind == "stroke" ? 3 : kind == "dot" ? 4 : 0;
        }
        for (const auto& [key, field] : std::vector<std::pair<const char*, double core::Sheet::*>>{
                 {"frame_width", &core::Sheet::frameWidth}, {"caption_height", &core::Sheet::captionHeight},
                 {"title_height", &core::Sheet::titleHeight}, {"arrow_length", &core::Sheet::arrowLength},
                 {"extension_gap", &core::Sheet::extensionGap}, {"extension_over", &core::Sheet::extensionOver},
                 {"text_gap", &core::Sheet::textGap}}) {
            if (args.contains(key)) sheet.*field = std::max(0.0, args[key].get<double>());
        }
        if (args.contains("text_placement")) {
            const std::string where = args["text_placement"].get<std::string>();
            sheet.textPlacement = where == "along" ? 1 : where == "level" ? 2 : 0;
        }
        if (args.contains("parts_list_view")) {
            sheet.listView = args["parts_list_view"].get<int>();
        }
        if (args.contains("width") || args.contains("height")) {
            sheet.format = core::SheetFormat::Custom;
            sheet.customWidth = args.value("width", sheet.customWidth);
            sheet.customHeight = args.value("height", sheet.customHeight);
            if (!(sheet.customWidth >= 50.0) || !(sheet.customHeight >= 50.0)) {
                throw ParamError("a sheet of one's own is at least 50 x 50 mm");
            }
        }
        if (args.contains("standard")) {
            const auto standard = args["standard"].is_string() ? core::standardFrom(args["standard"].get<std::string>()) : std::nullopt;
            if (!standard) {
                throw ParamError("'standard' is ISO, ASME, DIN, STN or JIS");
            }
            sheet.standard = *standard;
            if (!args.contains("projection")) {
                sheet.setProjection(core::defaultProjection(*standard));
            }
        }
        if (args.contains("projection")) {
            const auto projection = args["projection"].is_string() ? core::projectionFrom(args["projection"].get<std::string>()) : std::nullopt;
            if (!projection) {
                throw ParamError("'projection' is first_angle or third_angle");
            }
            sheet.setProjection(*projection);
        }
        if (args.contains("scale")) {
            const auto scale = scaleFrom(args["scale"]);
            sheet.scaleNumerator = scale[0];
            sheet.scaleDenominator = scale[1];
        }
        if (args.contains("sheet_name") && args["sheet_name"].is_string()) {
            sheet.name = args["sheet_name"].get<std::string>();
        }
        if (args.contains("title_block")) {
            if (!args["title_block"].is_object()) {
                throw ParamError("'title_block' is an object of fields: title, number, material, mass, drawnBy, checkedBy, "
                                 "approvedBy, date, company, revision, sheet, tolerance, surface");
            }
            for (const auto& [key, value] : args["title_block"].items()) {
                if (!value.is_string()) {
                    throw ParamError("the fields of 'title_block' are text");
                }
                sheet.titleBlock.fields[key] = value.get<std::string>();
            }
        }
        if (args.contains("captions") && args["captions"].is_object()) {
            for (const auto& [key, value] : args["captions"].items()) {
                sheet.titleBlock.captions[key] = value.get<std::string>();
            }
        }
        if (args.contains("title_layout")) {
            const json& wanted = args["title_layout"];
            if (wanted.is_string()) {
                const std::string name = wanted.get<std::string>();
                if (name == "standard" || name.empty()) {
                    sheet.titleBlock.layout = {};
                } else {
                    bool found = false;
                    for (const core::TitleLayout& preset : core::titleLayoutPresets()) {
                        if (preset.name == name) {
                            // The logo stays.
                            core::TitleLayout chosen = preset;
                            chosen.logoPng = sheet.titleBlock.layout.logoPng;
                            chosen.logoRgb = sheet.titleBlock.layout.logoRgb;
                            chosen.logoWidth = sheet.titleBlock.layout.logoWidth;
                            chosen.logoHeight = sheet.titleBlock.layout.logoHeight;
                            sheet.titleBlock.layout = std::move(chosen);
                            found = true;
                        }
                    }
                    if (!found) {
                        throw ParamError("'title_layout' is \"ISO 7200\", \"ASME Y14.1\", \"Simple\", \"standard\" or a layout object");
                    }
                }
            } else if (wanted.is_object()) {
                core::TitleLayout layout;
                std::string error;
                if (!io::titleLayoutFromJson(wanted.dump(), layout, error)) {
                    throw ParamError("'title_layout': " + error);
                }
                if (layout.logoPng.empty()) {
                    layout.logoPng = sheet.titleBlock.layout.logoPng;
                    layout.logoRgb = sheet.titleBlock.layout.logoRgb;
                    layout.logoWidth = sheet.titleBlock.layout.logoWidth;
                    layout.logoHeight = sheet.titleBlock.layout.logoHeight;
                }
                sheet.titleBlock.layout = std::move(layout);
            } else {
                throw ParamError("'title_layout' is a preset name or a layout object");
            }
        }
    }

    void applyViewArgs(core::DrawingView& view, const json& args) {
        if (args.contains("position")) {
            const json& at = args["position"];
            if (!at.is_array() || at.size() != 2) {
                throw ParamError("'position' is [x, y] on the sheet, mm from its lower left corner");
            }
            view.position = {at[0].get<double>(), at[1].get<double>()};
        }
        if (args.contains("scale")) {
            if (args["scale"].is_string() && args["scale"].get<std::string>() == "sheet") {
                view.scale = 0.0;
            } else {
                const auto scale = scaleFrom(args["scale"]);
                view.scale = scale[0] / scale[1];
            }
        }
        if (args.contains("hidden_lines")) {
            view.hiddenLines = args["hidden_lines"].get<bool>();
        }
        if (args.contains("tangent_lines")) {
            view.tangentLines = args["tangent_lines"].get<bool>();
        }
        if (args.contains("centre_overshoot")) {
            view.centreOvershoot = std::clamp(args["centre_overshoot"].get<double>(), 0.0, 20.0);
        }
        if (args.contains("centre_lines")) {
            view.centreLines = args["centre_lines"].get<bool>();
        }
        if (args.contains("centre_marks")) {
            view.centreMarks = args["centre_marks"].get<bool>();
        }
        if (args.contains("breaks")) {
            if (!args["breaks"].is_array()) {
                throw ParamError("'breaks' is a list of {along: x or y, from, to}");
            }
            view.breaks.clear();
            for (const json& entry : args["breaks"]) {
                core::DrawingView::Break gap;
                gap.alongY = entry.value("along", std::string("x")) == "y";
                gap.from = entry.value("from", 0.0);
                gap.to = entry.value("to", 0.0);
                if (!(gap.to > gap.from)) {
                    throw ParamError("a break runs from a smaller 'from' to a bigger 'to'");
                }
                view.breaks.push_back(gap);
            }
        }
        if (args.contains("label") && args["label"].is_string()) {
            view.label = args["label"].get<std::string>();
        }
        if (args.contains("name") && args["name"].is_string()) {
            view.name = args["name"].get<std::string>();
        }
        if (args.contains("offset")) {
            view.offset = args["offset"].get<double>();
        }
    }

    void addDrawings() {
        const json sheetProperties = {
            {"format", {{"type", "string"}, {"description", "A4, A3, A2, A1, A0 or Custom (with width and height)"}}},
            {"landscape", {{"type", "boolean"}}},
            {"fit_table", {{"type", "boolean"}, {"description", "a table of the fits (ISO 286) of the sheet's dimensions with their limit deviations"}}},
            {"hatch_by_material", {{"type", "boolean"}, {"description", "cut faces hatched by material (steel, non-ferrous, light metal, plastic, rubber, wood) instead of all alike"}}},
            {"parts_list", {{"type", "boolean"}, {"description", "a parts list over the title block"}}},
            {"line_thick", {{"type", "number"}, {"description", "mm of visible edges; 0: the standard's"}}},
            {"line_thin", {{"type", "number"}, {"description", "mm of thin lines; 0: the standard's"}}},
            {"text_height", {{"type", "number"}, {"description", "mm of the lettering; 0: the standard's"}}},
            {"decimal_sign", {{"type", "string"}, {"enum", {"standard", "comma", "point"}}}},
            {"arrows", {{"type", "string"}, {"enum", {"standard", "filled", "open", "stroke", "dot"}}}},
            {"frame_width", {{"type", "number"}, {"description", "mm of the frame's line; 0: the standard's"}}},
            {"caption_height", {{"type", "number"}, {"description", "mm of the views' captions; 0: the standard's"}}},
            {"title_height", {{"type", "number"}, {"description", "mm of the drawing's title; 0: the standard's"}}},
            {"arrow_length", {{"type", "number"}, {"description", "mm of an arrowhead; 0: the standard's"}}},
            {"extension_gap", {{"type", "number"}, {"description", "mm between the part and an extension line; 0: the standard's"}}},
            {"extension_over", {{"type", "number"}, {"description", "mm an extension line runs past the dimension line; 0: the standard's"}}},
            {"text_gap", {{"type", "number"}, {"description", "mm between a dimension's text and its line; 0: the standard's"}}},
            {"text_placement", {{"type", "string"}, {"enum", {"standard", "along", "level"}}, {"description", "a dimension's text over its line and turned with it (ISO), or level in a break (ASME)"}}},
            {"parts_list_view", {{"type", "integer"}, {"description", "whose model it lists; the first view's by default"}}},
            {"width", {{"type", "number"}}},
            {"height", {{"type", "number"}}},
            {"standard", {{"type", "string"}, {"description", "ISO, ASME, DIN, STN or JIS: line widths, lettering, frame"}}},
            {"projection", {{"type", "string"}, {"description", "first_angle (ISO, Europe) or third_angle (ASME)"}}},
            {"scale", {{"description", "\"1:2\", \"5:1\", a number or [num, den]"}}},
            {"sheet_name", {{"type", "string"}}},
            {"title_block", {{"type", "object"}, {"description", "fields: title, number, material, mass, drawnBy, checkedBy, "
                                                                 "approvedBy, date, company, revision, sheet, tolerance, surface"}}},
            {"captions", {{"type", "object"}, {"description", "the captions over the fields, by the same keys (translations)"}}},
            {"title_layout", {{"description", "the title block's layout: \"ISO 7200\", \"ASME Y14.1\", \"Simple\", \"standard\" "
                                              "(the sheet standard's) or {size:[w,h], cells:[{box:[x,y,w,h], field, caption, "
                                              "textHeight, centred}]} in mm from its lower left corner; field \"projection\" is the "
                                              "symbol, \"logo\" the picture, any other key a field of one's own"}}}};
        {
            json properties = sheetProperties;
            properties["name"] = {{"type", "string"}};
            properties["model"] = {{"type", "string"},
                                   {"description", "A part, assembly or STEP file: its front, top and side views and an "
                                                   "isometric one are laid out at a standard scale that fits"}};
            properties["isometric"] = {{"type", "boolean"}, {"description", "with model: add the isometric view (default true)"}};
            properties["front"] = {{"type", "string"}, {"description", "with model: which orientation is the front view"}};
            properties["template"] = {{"type", "string"}, {"description", "a drawing template (*.ctrl3ddrt) to start from"}};
            add("new_drawing",
                "Discards the current document and starts a drawing: one sheet (A3 landscape, ISO, first angle by "
                "default) with a frame, grid zones and a title block. Given 'model', lays out its standard views. Views "
                "are added with add_drawing_view and add_projected_view, written with export_drawing (PDF, DXF, SVG) and "
                "saved with save_document as *.ctrl3ddrw. 'template': a drawing template (*.ctrl3ddrt, made by "
                "save_template) to start from; what else is given changes its first sheet.",
                objectSchema(properties), [this](const json& args) {
                    Document made(DocumentType::Drawing, args.value("name", std::string("Drawing1")));
                    core::Drawing drawing;
                    if (args.contains("template")) {
                        // Its sheets, title block and settings as a template keeps them.
                        Document templ;
                        std::string error;
                        if (!args["template"].is_string() || !io::load(args["template"].get<std::string>(), templ, error)) {
                            throw ToolError("The template could not be read: " + error);
                        }
                        if (templ.type() != DocumentType::Drawing) {
                            throw ToolError("the template is not a drawing");
                        }
                        drawing = core::fromTemplate(templ.drawing());
                    }
                    applySheetArgs(drawing.sheets.front(), args);
                    if (args.contains("model")) {
                        if (!args["model"].is_string() || args["model"].get<std::string>().empty()) {
                            throw ParamError("'model' is the path of a part, assembly or STEP file");
                        }
                        const std::string source = args["model"].get<std::string>();
                        const auto views = geom::layoutStandardViews(drawingBuilder, drawing, 0, source,
                                                                     args.value("isometric", true),
                                                                     args.value("front", std::string("front")));
                        if (views.empty()) {
                            const std::string why = drawingBuilder.modelError(source);
                            throw ToolError("The model could not be shown: " + (why.empty() ? std::string("nothing of it is seen") : why));
                        }
                        if (args.contains("scale")) {
                            const auto scale = scaleFrom(args["scale"]);
                            drawing.sheets.front().scaleNumerator = scale[0];
                            drawing.sheets.front().scaleDenominator = scale[1];
                        }
                    }
                    made.setDrawing(std::move(drawing));
                    document = std::move(made);
                    history.clear();
                    shape = {};
                    return drawingJson();
                });
        }
        add("save_template",
            "Saves the open drawing as a template for new drawings (*.ctrl3ddrt): its sheets' paper, scale, standard, "
            "lines, title block (layout, captions, the company, who draws, general tolerances), parts list and fit "
            "table settings and what is drawn on the sheets themselves (text, tables, shapes) - without views, "
            "annotations on views, revisions, title, number and date. new_drawing takes it as 'template'.",
            objectSchema({{"path", {{"type", "string"}}}}, {"path"}), [this](const json& args) {
                const core::Drawing& drawing = requireDrawingDocument();
                if (!args["path"].is_string() || args["path"].get<std::string>().empty()) {
                    throw ParamError("'path' must be a non-empty string");
                }
                Document templ(DocumentType::Drawing, document.name());
                templ.setDrawing(core::templateOf(drawing));
                std::string error;
                const std::string path = args["path"].get<std::string>();
                if (!io::save(templ, path, error)) {
                    throw ToolError("The template could not be written: " + error);
                }
                std::size_t kept = 0;
                for (const core::Sheet& sheet : templ.drawing().sheets) {
                    kept += sheet.annotations.size() + sheet.tables.size();
                }
                return json{{"path", path}, {"sheets", templ.drawing().sheets.size()}, {"onSheets", kept}};
            });
        add("get_drawing",
            "The open drawing: its sheets (size, scale, standard, projection, title block) and their views (model, "
            "orientation, position and box on the sheet in mm from its lower left corner, scale), with what could not "
            "be shown.",
            objectSchema(), [this](const json&) {
                requireDrawingDocument();
                return drawingJson();
            });
        {
            json properties = sheetProperties;
            properties["sheet"] = {{"type", "integer"}, {"description", "from 1; the first by default"}};
            add("add_revision",
                "Adds a revision to a sheet's revision table (in the upper right corner of the frame): 'description' "
                "of the change, 'date', 'by' (who made or approved it) and its 'letter' (the next one, A, B ... "
                "skipping I, O, Q, S, X, Z, when not given). The title block's revision shows the last unless one is "
                "written in it. Undoable.",
                objectSchema({{"sheet", {{"type", "integer"}, {"description", "from 1; the first by default"}}},
                              {"letter", {{"type", "string"}}},
                              {"description", {{"type", "string"}}},
                              {"date", {{"type", "string"}}},
                              {"by", {{"type", "string"}}}},
                             {"description"}),
                [this](const json& args) {
                    core::Drawing drawing = requireDrawingDocument();
                    core::Sheet& sheet = drawing.sheets[sheetIndex(args, drawing)];
                    core::Revision revision;
                    revision.letter = args.value("letter", std::string());
                    if (revision.letter.empty()) {
                        revision.letter = core::nextRevisionLetter(sheet);
                    }
                    for (const core::Revision& each : sheet.revisions) {
                        if (each.letter == revision.letter) {
                            throw ParamError("the sheet has revision " + revision.letter + " already");
                        }
                    }
                    revision.description = args["description"].get<std::string>();
                    revision.date = args.value("date", std::string());
                    revision.by = args.value("by", std::string());
                    sheet.revisions.push_back(revision);
                    json answer = commitDrawing(std::move(drawing), "Add revision");
                    answer["added"] = revision.letter;
                    return answer;
                });
            add("set_revision", "Changes a revision of a sheet's revision table, found by its 'letter'. Undoable.",
                objectSchema({{"sheet", {{"type", "integer"}}},
                              {"letter", {{"type", "string"}}},
                              {"new_letter", {{"type", "string"}}},
                              {"description", {{"type", "string"}}},
                              {"date", {{"type", "string"}}},
                              {"by", {{"type", "string"}}}},
                             {"letter"}),
                [this](const json& args) {
                    core::Drawing drawing = requireDrawingDocument();
                    core::Sheet& sheet = drawing.sheets[sheetIndex(args, drawing)];
                    const std::string letter = args["letter"].get<std::string>();
                    const auto found = std::find_if(sheet.revisions.begin(), sheet.revisions.end(),
                                                    [&](const core::Revision& r) { return r.letter == letter; });
                    if (found == sheet.revisions.end()) {
                        throw ParamError("the sheet has no revision " + letter);
                    }
                    if (args.contains("new_letter")) found->letter = args["new_letter"].get<std::string>();
                    if (args.contains("description")) found->description = args["description"].get<std::string>();
                    if (args.contains("date")) found->date = args["date"].get<std::string>();
                    if (args.contains("by")) found->by = args["by"].get<std::string>();
                    return commitDrawing(std::move(drawing), "Change revision");
                });
            add("remove_revision", "Takes a revision off a sheet's revision table, found by its 'letter'. Undoable.",
                objectSchema({{"sheet", {{"type", "integer"}}}, {"letter", {{"type", "string"}}}}, {"letter"}),
                [this](const json& args) {
                    core::Drawing drawing = requireDrawingDocument();
                    core::Sheet& sheet = drawing.sheets[sheetIndex(args, drawing)];
                    const std::string letter = args["letter"].get<std::string>();
                    if (std::erase_if(sheet.revisions, [&](const core::Revision& r) { return r.letter == letter; }) == 0) {
                        throw ParamError("the sheet has no revision " + letter);
                    }
                    return commitDrawing(std::move(drawing), "Remove revision");
                });
            add("set_sheet", "Changes a sheet of the open drawing: its size, standard, projection, scale and title block. On new paper the views move to the same places in the frame, and to a smaller standard scale when the paper is smaller (unless 'scale' is given). Undoable.",
                objectSchema(properties), [this](const json& args) {
                    core::Drawing drawing = requireDrawingDocument();
                    core::Sheet& sheet = drawing.sheets[sheetIndex(args, drawing)];
                    const auto before = sheet.size();
                    applySheetArgs(sheet, args);
                    // New paper: the views go along to the same places in the frame (and to a
                    // smaller scale when it is smaller), unless a scale was given too.
                    if (!args.contains("scale")) {
                        core::fitViewsToPaper(sheet, before);
                    }
                    return commitDrawing(std::move(drawing), "Change sheet");
                });
            properties.erase("sheet");
            add("add_sheet", "Adds a sheet to the open drawing, like the last one unless told otherwise. Undoable.",
                objectSchema(properties), [this](const json& args) {
                    core::Drawing drawing = requireDrawingDocument();
                    core::Sheet sheet;
                    const core::Sheet& last = drawing.sheets.back();
                    sheet.format = last.format;
                    sheet.landscape = last.landscape;
                    sheet.customWidth = last.customWidth;
                    sheet.customHeight = last.customHeight;
                    sheet.standard = last.standard;
                    sheet.projection = last.projection;
                    sheet.titleBlock = last.titleBlock;
                    sheet.titleBlock.fields.erase("sheet");
                    sheet.name = "Sheet" + std::to_string(drawing.sheets.size() + 1);
                    applySheetArgs(sheet, args);
                    drawing.sheets.push_back(std::move(sheet));
                    return commitDrawing(std::move(drawing), "Add sheet");
                });
        }
        add("remove_sheet", "Removes a sheet and its views from the open drawing; the last one stays. Undoable.",
            objectSchema({{"sheet", {{"type", "integer"}}}}, {"sheet"}), [this](const json& args) {
                core::Drawing drawing = requireDrawingDocument();
                const std::size_t index = sheetIndex(args, drawing);
                if (drawing.sheets.size() < 2) {
                    throw ToolError("A drawing keeps at least one sheet");
                }
                drawing.sheets.erase(drawing.sheets.begin() + static_cast<std::ptrdiff_t>(index));
                return commitDrawing(std::move(drawing), "Remove sheet");
            });
        const json viewProperties = {
            {"position", {{"type", "array"}, {"items", {{"type", "number"}}}, {"description", "[x, y] mm on the sheet"}}},
            {"scale", {{"description", "the view's own scale (\"1:2\", ...) or \"sheet\""}}},
            {"hidden_lines", {{"type", "boolean"}, {"description", "hidden edges as thin dashes"}}},
            {"centre_marks", {{"type", "boolean"}}},
            {"centre_lines", {{"type", "boolean"}, {"description", "the axes of holes and shafts seen from their side"}}},
            {"centre_overshoot", {{"type", "number"}, {"description", "mm on the paper the centre marks and lines reach past; 0 the usual"}}},
            {"breaks", {{"type", "array"}, {"description", "a long view shortened: [{along: x or y, from, to}] in its plane; [] for none"}}},
            {"tangent_lines", {{"type", "boolean"}, {"description", "edges where faces meet smoothly, thin (default on)"}}},
            {"label", {{"type", "string"}}},
            {"name", {{"type", "string"}}}};
        {
            json properties = viewProperties;
            properties["model"] = {{"type", "string"}, {"description", "a part, assembly or STEP file"}};
            properties["orientation"] = {{"type", "string"},
                                         {"description", "front, back, top, bottom, left, right, isometric, dimetric, trimetric"}};
            properties["eye"] = {{"type", "array"}, {"description", "[x, y, z] from the model towards the viewer, with 'right'"}};
            properties["right"] = {{"type", "array"}, {"description", "[x, y, z] the paper's x in the model"}};
            properties["sheet"] = {{"type", "integer"}};
            add("add_drawing_view",
                "Adds a view of a model to a sheet of the open drawing, seen from a named orientation or from 'eye' "
                "with 'right'. Front looks along -Z with Y up. Without 'position' it goes in the middle of the sheet. "
                "Undoable.",
                objectSchema(properties, {"model"}), [this](const json& args) {
                    core::Drawing drawing = requireDrawingDocument();
                    const std::size_t index = sheetIndex(args, drawing);
                    core::DrawingView view;
                    view.id = drawing.nextViewId++;
                    view.source = args["model"].get<std::string>();
                    view.orientation = orientationFrom(args);
                    const std::string named = core::orientationName(view.orientation);
                    view.name = named.empty() ? "View" + std::to_string(view.id) : named;
                    if (!view.name.empty()) {
                        view.name[0] = static_cast<char>(std::toupper(static_cast<unsigned char>(view.name[0])));
                    }
                    const auto size = drawing.sheets[index].size();
                    view.position = {size[0] / 2.0, size[1] / 2.0};
                    applyViewArgs(view, args);
                    if (!drawingBuilder.modelError(view.source).empty()) {
                        throw ToolError("The model could not be shown: " + drawingBuilder.modelError(view.source));
                    }
                    drawing.sheets[index].views.push_back(std::move(view));
                    return commitDrawing(std::move(drawing), "Add view");
                });
        }
        {
            json properties = viewProperties;
            properties.erase("position");
            properties["parent"] = {{"type", "integer"}, {"description", "the view it is projected from"}};
            properties["side"] = {{"type", "string"}, {"description", "above, below, left or right of the parent on the sheet"}};
            properties["distance"] = {{"type", "number"}, {"description", "mm between the views' middles; by default they "
                                                                          "stand 20 mm apart"}};
            add("add_projected_view",
                "Adds a view projected from another one and laid beside it, in line with it, following the sheet's "
                "projection: in first angle the view from above lies below, in third angle above. Undoable.",
                objectSchema(properties, {"parent", "side"}), [this](const json& args) {
                    core::Drawing drawing = requireDrawingDocument();
                    const core::ViewId parentId = args["parent"].get<int>();
                    const core::DrawingView* parent = drawing.findView(parentId);
                    if (parent == nullptr) {
                        throw ParamError("there is no view " + std::to_string(parentId));
                    }
                    const auto side = args["side"].is_string() ? core::viewSideFrom(args["side"].get<std::string>()) : std::nullopt;
                    if (!side) {
                        throw ParamError("'side' is above, below, left or right");
                    }
                    const std::size_t index = *drawing.sheetOf(parentId);
                    core::DrawingView view;
                    view.id = drawing.nextViewId++;
                    view.parent = parentId;
                    view.side = *side;
                    applyViewArgs(view, args);
                    if (args.contains("distance")) {
                        view.offset = args["distance"].get<double>();
                    } else {
                        // Its half and the parent's half, and a gap between them.
                        drawing.sheets[index].views.push_back(view);
                        const auto mine = drawingBuilder.viewHalfSize(drawing, drawing.sheets[index].views.back());
                        drawing.sheets[index].views.pop_back();
                        const auto theirs = drawingBuilder.viewHalfSize(drawing, *drawing.findView(parentId));
                        if (!mine || !theirs) {
                            throw ToolError("The model could not be shown");
                        }
                        const bool across = *side == core::ViewSide::Left || *side == core::ViewSide::Right;
                        view.offset = across ? (*mine)[0] + (*theirs)[0] + 20.0 : (*mine)[1] + (*theirs)[1] + 20.0;
                    }
                    const core::ViewOrientation seen =
                        core::projectedOrientation(drawing.viewOrientation(*drawing.findView(parentId)), *side,
                                                   drawing.sheets[index].projection);
                    const std::string named = core::orientationName(seen);
                    if (view.name.empty()) {
                        view.name = named.empty() ? "View" + std::to_string(view.id) : named;
                        view.name[0] = static_cast<char>(std::toupper(static_cast<unsigned char>(view.name[0])));
                    }
                    drawing.sheets[index].views.push_back(std::move(view));
                    return commitDrawing(std::move(drawing), "Add view");
                });
        }
        {
            json properties = viewProperties;
            properties["id"] = {{"type", "integer"}};
            properties["offset"] = {{"type", "number"}, {"description", "a projected view: mm from its parent's middle"}};
            properties["orientation"] = {{"type", "string"}};
            properties["eye"] = {{"type", "array"}};
            properties["right"] = {{"type", "array"}};
            add("set_drawing_view",
                "Changes a view: where it lies (a projected view keeps in line with its parent: give 'offset'), its "
                "scale, hidden and tangent lines, label, and for a base view its orientation. Undoable.",
                objectSchema(properties, {"id"}), [this](const json& args) {
                    core::Drawing drawing = requireDrawingDocument();
                    core::DrawingView* view = drawing.findView(args["id"].get<int>());
                    if (view == nullptr) {
                        throw ParamError("there is no view " + std::to_string(args["id"].get<int>()));
                    }
                    if (args.contains("position") && view->projected()) {
                        throw ParamError("a projected view keeps in line with its parent: move it with 'offset'");
                    }
                    applyViewArgs(*view, args);
                    if (args.contains("orientation") || args.contains("eye")) {
                        if (view->parent != 0) {
                            throw ParamError("a projected view, a section or a detail follows its parent's orientation");
                        }
                        view->orientation = orientationFrom(args);
                    }
                    return commitDrawing(std::move(drawing), "Change view");
                });
        }
        {
            const auto placeOf = [this](core::Drawing& drawing, core::DrawingView& view, std::size_t sheet, const json& args) {
                if (args.contains("position")) {
                    const json& at = args["position"];
                    if (!at.is_array() || at.size() != 2) {
                        throw ParamError("'position' is [x, y] on the sheet in mm");
                    }
                    view.position = {at[0].get<double>(), at[1].get<double>()};
                } else {
                    // Right of everything on the sheet, or in the middle of a free sheet.
                    const geom::SheetPicture picture = drawingBuilder.draw(drawing, sheet);
                    double right = 0.0;
                    for (const auto& [id, box] : picture.views) {
                        right = std::max(right, box[2]);
                    }
                    const auto size = drawing.sheets[sheet].size();
                    const auto half = drawingBuilder.viewHalfSize(drawing, view);
                    view.position = {right > 0.0 ? std::min(size[0] - 30.0, right + 20.0 + (half ? (*half)[0] : 30.0)) : size[0] / 2.0,
                                     size[1] / 2.0};
                }
            };
            add("add_section_view",
                "Adds a section of a view's model cut along a line drawn on that view (two [x, y] in its plane, "
                "as get_view_geometry gives them, or in mm on the sheet with 'paper'): what lies behind the cut, the cut "
                "faces hatched, the line with arrows and letters on the parent and \"A–A\" over the section. The "
                "arrows point to the left of the line from its first point to its second; 'flip' turns them. More than "
                "two points: an offset section stepping through them (the stretches running the way the first one does "
                "cut, the steps across them are not drawn). 'half': a half section, cut from the first point to the "
                "second (the axis) and turning there towards the arrows' tails, the other half seen whole. 'aligned' with "
                "three points: an aligned section from the first point to the axis (the second) and on to the third at an "
                "angle, the part along the second leg turned about the axis into line with the first. 'profile_only': a "
                "removed section (ISO 128-44), the cut face alone without what lies behind it. 'revolved': that face turned "
                "about the cutting line and drawn on the parent itself in narrow lines (no line, letters or view of its "
                "own). Undoable.",
                objectSchema({{"parent", {{"type", "integer"}}},
                              {"cut", {{"type", "array"}}},
                              {"paper", {{"type", "boolean"}}},
                              {"flip", {{"type", "boolean"}}},
                              {"half", {{"type", "boolean"}}},
                              {"aligned", {{"type", "boolean"}}},
                              {"profile_only", {{"type", "boolean"}}},
                              {"revolved", {{"type", "boolean"}}},
                              {"letter", {{"type", "string"}}},
                              {"position", {{"type", "array"}}}},
                             {"parent", "cut"}),
                [this, placeOf](const json& args) {
                    core::Drawing drawing = requireDrawingDocument();
                    const core::ViewId parentId = args["parent"].get<int>();
                    const auto sheet = drawing.sheetOf(parentId);
                    if (!sheet) {
                        throw ParamError("there is no view " + std::to_string(parentId));
                    }
                    if (!args["cut"].is_array() || args["cut"].size() < 2) {
                        throw ParamError("'cut' is two or more [x, y]");
                    }
                    const geom::ViewFrame frame = viewFrame(drawing, parentId);
                    core::DrawingView view;
                    view.id = drawing.nextViewId++;
                    view.kind = core::ViewKind::Section;
                    view.parent = parentId;
                    const bool paper = args.value("paper", false);
                    std::vector<core::Point2> points;
                    for (const auto& p : args["cut"]) {
                        points.push_back(annotationPoint(p, frame, paper, "cut"));
                        if (points.size() > 1 && std::hypot(points.back().x - points[points.size() - 2].x,
                                                            points.back().y - points[points.size() - 2].y) < 1e-9) {
                            throw ParamError("two points of the cut in a row are one");
                        }
                    }
                    view.half = args.value("half", false);
                    if (view.half && points.size() != 2) {
                        throw ParamError("a half section's cut is two points: from outside to the axis");
                    }
                    view.aligned = args.value("aligned", false);
                    if (view.aligned && (points.size() != 3 || view.half)) {
                        throw ParamError("an aligned section's cut is three points: an end, the axis and the other end");
                    }
                    view.cut = {points.front(), points.back()};
                    view.jogs.assign(points.begin() + 1, points.end() - 1);
                    view.flip = args.value("flip", false);
                    view.revolved = args.value("revolved", false);
                    view.profileOnly = view.revolved || args.value("profile_only", false);
                    if (view.revolved && (points.size() != 2 || view.half)) {
                        throw ParamError("a revolved section's cut is one straight line: two points");
                    }
                    view.letter = view.revolved ? std::string() : args.value("letter", core::nextViewLetter(drawing));
                    view.name = view.revolved ? std::string("Revolved section")
                                : std::string(view.half ? "Half section " : view.aligned ? "Aligned section " : view.profileOnly ? "Removed section " : view.jogs.empty() ? "Section " : "Offset section ") +
                                view.letter + "-" + view.letter;
                    placeOf(drawing, view, *sheet, args);
                    drawing.sheets[*sheet].views.push_back(view);
                    json answer = commitDrawing(std::move(drawing), "Section view");
                    answer["added"] = view.id;
                    return answer;
                });
            add("add_detail_view",
                "Adds a detail of a view: what lies in a circle drawn on it (its centre in the view's plane, or in mm on "
                "the sheet with 'paper', and its radius), larger (twice the parent's scale unless 'scale'), with the "
                "circle and a letter on the parent. Undoable.",
                objectSchema({{"parent", {{"type", "integer"}}},
                              {"centre", {{"type", "array"}}},
                              {"radius", {{"type", "number"}}},
                              {"paper", {{"type", "boolean"}}},
                              {"scale", {{"type", "string"}, {"description", "e.g. \"5:1\""}}},
                              {"letter", {{"type", "string"}}},
                              {"position", {{"type", "array"}}}},
                             {"parent", "centre", "radius"}),
                [this, placeOf](const json& args) {
                    core::Drawing drawing = requireDrawingDocument();
                    const core::ViewId parentId = args["parent"].get<int>();
                    const auto sheet = drawing.sheetOf(parentId);
                    if (!sheet) {
                        throw ParamError("there is no view " + std::to_string(parentId));
                    }
                    const geom::ViewFrame frame = viewFrame(drawing, parentId);
                    core::DrawingView view;
                    view.id = drawing.nextViewId++;
                    view.kind = core::ViewKind::Detail;
                    view.parent = parentId;
                    const bool paper = args.value("paper", false);
                    view.detailCentre = annotationPoint(args["centre"], frame, paper, "centre");
                    view.detailRadius = args["radius"].get<double>() / (paper ? frame.scale : 1.0);
                    if (!(view.detailRadius > 0.0)) {
                        throw ParamError("'radius' is more than 0");
                    }
                    if (args.contains("scale")) {
                        const auto scale = scaleFrom(args["scale"]);
                        view.scale = scale[0] / scale[1];
                    }
                    view.letter = args.value("letter", core::nextViewLetter(drawing));
                    view.name = "Detail " + view.letter;
                    placeOf(drawing, view, *sheet, args);
                    drawing.sheets[*sheet].views.push_back(view);
                    json answer = commitDrawing(std::move(drawing), "Detail view");
                    answer["added"] = view.id;
                    return answer;
                });
            add("add_auxiliary_view",
                "Adds an auxiliary view: the parent's model seen square to an edge drawn on the parent (two [x, y] "
                "in its plane, or on the sheet with 'paper'), so that a slanted face shows in its true size; an arrow "
                "with a letter on the parent. It looks to the left of the edge from its first point; 'flip' turns it. "
                "Undoable.",
                objectSchema({{"parent", {{"type", "integer"}}},
                              {"edge", {{"type", "array"}}},
                              {"paper", {{"type", "boolean"}}},
                              {"flip", {{"type", "boolean"}}},
                              {"letter", {{"type", "string"}}},
                              {"position", {{"type", "array"}}}},
                             {"parent", "edge"}),
                [this, placeOf](const json& args) {
                    core::Drawing drawing = requireDrawingDocument();
                    const core::ViewId parentId = args["parent"].get<int>();
                    const auto sheet = drawing.sheetOf(parentId);
                    if (!sheet) {
                        throw ParamError("there is no view " + std::to_string(parentId));
                    }
                    if (!args["edge"].is_array() || args["edge"].size() != 2) {
                        throw ParamError("'edge' is two [x, y]");
                    }
                    const geom::ViewFrame frame = viewFrame(drawing, parentId);
                    core::DrawingView view;
                    view.id = drawing.nextViewId++;
                    view.kind = core::ViewKind::Auxiliary;
                    view.parent = parentId;
                    const bool paper = args.value("paper", false);
                    view.cut = {annotationPoint(args["edge"][0], frame, paper, "edge"), annotationPoint(args["edge"][1], frame, paper, "edge")};
                    if (std::hypot(view.cut[1].x - view.cut[0].x, view.cut[1].y - view.cut[0].y) < 1e-9) {
                        throw ParamError("the edge's two points are one");
                    }
                    view.flip = args.value("flip", false);
                    view.letter = args.value("letter", core::nextViewLetter(drawing));
                    view.name = "View " + view.letter;
                    placeOf(drawing, view, *sheet, args);
                    drawing.sheets[*sheet].views.push_back(view);
                    json answer = commitDrawing(std::move(drawing), "Auxiliary view");
                    answer["added"] = view.id;
                    return answer;
                });
            add("add_flat_view",
                "Adds the flat sheet of a sheet-metal part to a sheet of the open drawing: its outline and openings, "
                "its bend lines numbered, and a table of the bends (direction, angle, inside radius) under it. "
                "Undoable.",
                objectSchema({{"model", {{"type", "string"}}},
                              {"sheet", {{"type", "integer"}}},
                              {"bend_table", {{"type", "boolean"}}},
                              {"scale", {{"type", "string"}}},
                              {"position", {{"type", "array"}}}},
                             {"model"}),
                [this, placeOf](const json& args) {
                    core::Drawing drawing = requireDrawingDocument();
                    const std::size_t index = sheetIndex(args, drawing);
                    core::DrawingView view;
                    view.id = drawing.nextViewId++;
                    view.kind = core::ViewKind::Flat;
                    view.source = args["model"].get<std::string>();
                    view.bendTable = args.value("bend_table", true);
                    view.name = "Flat pattern";
                    if (args.contains("scale")) {
                        const auto scale = scaleFrom(args["scale"]);
                        view.scale = scale[0] / scale[1];
                    }
                    if (!drawingBuilder.viewHalfSize(drawing, view)) {
                        const std::string why = drawingBuilder.modelError(view.source);
                        throw ToolError(why.empty() ? std::string("the model is not a sheet that can be laid flat") : why);
                    }
                    placeOf(drawing, view, index, args);
                    drawing.sheets[index].views.push_back(view);
                    json answer = commitDrawing(std::move(drawing), "Flat view");
                    answer["added"] = view.id;
                    return answer;
                });
        }
        add("remove_drawing_view", "Removes a view, with the views projected from it and their dimensions. Undoable.",
            objectSchema({{"id", {{"type", "integer"}}}}, {"id"}), [this](const json& args) {
                core::Drawing drawing = requireDrawingDocument();
                const core::ViewId id = args["id"].get<int>();
                if (drawing.findView(id) == nullptr) {
                    throw ParamError("there is no view " + std::to_string(id));
                }
                // The view and everything projected from it, however far down, with their annotations.
                drawing.removeView(id);
                return commitDrawing(std::move(drawing), "Remove view");
            });
        {
            json properties = {
                {"view", {{"type", "integer"}}},
                {"kind", {{"type", "string"}, {"enum", {"horizontal", "vertical", "aligned", "angle", "radius", "diameter",
                                                       "ordinate_horizontal", "ordinate_vertical", "chamfer"}}}},
                {"points", {{"type", "array"}, {"description", "horizontal, vertical, aligned: two [x, y]; angle: four, two on each line; "
                                                               "ordinate: the origin first, then the points measured from it"}}},
                {"centre", {{"type", "array"}, {"description", "radius, diameter: the circle's centre [x, y]"}}},
                {"radius", {{"type", "number"}, {"description", "radius, diameter: the circle's radius"}}},
                {"place", {{"type", "array"}, {"description", "[x, y] where the dimension line (or the arc, or the value) goes"}}},
                {"paper", {{"type", "boolean"}, {"description", "points in mm on the sheet instead of in the view's plane (model mm, as get_view_geometry gives them)"}}},
                {"text", {{"type", "string"}, {"description", "the text written instead of the value; <> in it stands for the value"}}},
                {"prefix", {{"type", "string"}, {"description", "e.g. \"4× \""}}},
                {"suffix", {{"type", "string"}}},
                {"tolerance", {{"type", "string"}, {"enum", {"none", "symmetric", "deviation", "fit", "basic", "reference"}}}},
                {"upper", {{"type", "number"}, {"description", "symmetric: the ± value; deviation: the upper one"}}},
                {"lower", {{"type", "number"}, {"description", "deviation: the lower one, signed (-0.05)"}}},
                {"fit", {{"type", "string"}, {"description", "fit: an ISO 286 class (H7, g6, js9) or a pair (H7/g6)"}}},
                {"fit_display", {{"type", "string"}, {"enum", {"code", "code_and_deviations", "deviations", "limits"}},
                                 {"description", "fit of one class: its code (default), the code with the limit deviations ISO 286 gives, the deviations alone, or the limits of size"}}},
                {"decimals", {{"type", "integer"}, {"description", "-1: as the value needs, up to two"}}}};
            add("get_view_geometry",
                "What can be dimensioned in a view, in its own plane (model mm, x to the view's right, y up): the ends "
                "of its edges, its circles and arcs (centre, radius, whole or not) and its straight edges.",
                objectSchema({{"view", {{"type", "integer"}}}}, {"view"}), [this](const json& args) {
                    const core::Drawing& drawing = requireDrawingDocument();
                    const core::DrawingView* view = drawing.findView(args["view"].get<int>());
                    if (view == nullptr) {
                        throw ParamError("there is no view " + std::to_string(args["view"].get<int>()));
                    }
                    const geom::ProjectedView* seen = drawingBuilder.viewProjection(drawing, *view);
                    if (seen == nullptr) {
                        throw ToolError("the view shows nothing");
                    }
                    const geom::ViewGeometry geometry = geom::viewGeometry(*seen, view->hiddenLines);
                    json vertices = json::array(), circles = json::array(), lines = json::array();
                    for (const core::Point2& p : geometry.vertices) {
                        vertices.push_back({p.x, p.y});
                    }
                    for (const auto& circle : geometry.circles) {
                        circles.push_back({{"centre", {circle.centre.x, circle.centre.y}},
                                           {"radius", circle.radius},
                                           {"whole", circle.whole},
                                           {"hidden", circle.hidden}});
                    }
                    for (const auto& line : geometry.lines) {
                        if (lines.size() < 400) {
                            lines.push_back({line[0].x, line[0].y, line[1].x, line[1].y});
                        }
                    }
                    const geom::ViewFrame frame = viewFrame(drawing, view->id);
                    return json{{"view", view->id},
                                {"vertices", vertices},
                                {"circles", circles},
                                {"lines", lines},
                                {"box", {seen->box[0], seen->box[1], seen->box[2], seen->box[3]}},
                                {"paper", {{"middle", {frame.middle.x, frame.middle.y}}, {"centre", {frame.cx, frame.cy}}, {"scale", frame.scale}}}};
                });
            add("add_dimension",
                "Adds a dimension to a view of the open drawing: a distance (horizontal, vertical, aligned) between two "
                "points, an angle between two lines, the radius or diameter of a circle, or ordinate dimensions (how far "
                "each point lies from the first along x or y, each value at the end of a line out to 'place'), or a chamfer "
                "(four points: two on the chamfer's edge, two on the edge it cuts; written \"2 × 45°\" by a leader to "
                "'place'); its value is measured on the model and written by the sheet's standard. Points are in the view's plane (see get_view_geometry) "
                "unless 'paper'. Undoable.",
                objectSchema(properties, {"view", "kind", "place"}), [this](const json& args) {
                    core::Drawing drawing = requireDrawingDocument();
                    const core::ViewId viewId = args["view"].get<int>();
                    const auto sheet = drawing.sheetOf(viewId);
                    if (!sheet) {
                        throw ParamError("there is no view " + std::to_string(viewId));
                    }
                    core::Annotation annotation;
                    annotation.view = viewId;
                    applyAnnotationArgs(annotation, args, viewFrame(drawing, viewId));
                    if (annotation.kind == core::AnnotationKind::Note) {
                        throw ParamError("a note is added with add_note");
                    }
                    annotation.id = drawing.nextAnnotationId++;
                    drawing.sheets[*sheet].annotations.push_back(annotation);
                    json answer = commitDrawing(std::move(drawing), "Add dimension");
                    answer["added"] = annotation.id;
                    return answer;
                });
            add("add_dimension_set",
                "Adds several horizontal or vertical dimensions at once from points in a view (in its plane unless "
                "'paper'): 'baseline' from the first point to each of the others, one line over another 'spacing' mm "
                "apart on the paper (7 unless given), or 'chain' from each point to the next on one line. 'direction' "
                "horizontal or vertical (by the points' spread unless given); the nearest line goes through 'place'. "
                "For ordinate dimensions use add_dimension with kind ordinate_horizontal or ordinate_vertical. Undoable.",
                objectSchema({{"view", {{"type", "integer"}}},
                              {"kind", {{"type", "string"}, {"enum", {"baseline", "chain"}}}},
                              {"direction", {{"type", "string"}, {"enum", {"horizontal", "vertical"}}}},
                              {"points", {{"type", "array"}}},
                              {"place", {{"type", "array"}}},
                              {"spacing", {{"type", "number"}}},
                              {"paper", {{"type", "boolean"}}}},
                             {"view", "kind", "points", "place"}),
                [this](const json& args) {
                    core::Drawing drawing = requireDrawingDocument();
                    const core::ViewId viewId = args["view"].get<int>();
                    const auto sheet = drawing.sheetOf(viewId);
                    if (!sheet) {
                        throw ParamError("there is no view " + std::to_string(viewId));
                    }
                    const std::string kind = args["kind"].is_string() ? args["kind"].get<std::string>() : std::string();
                    if (kind != "baseline" && kind != "chain") {
                        throw ParamError("'kind' is baseline or chain");
                    }
                    const geom::ViewFrame frame = viewFrame(drawing, viewId);
                    const bool paper = args.value("paper", false);
                    if (!args["points"].is_array() || args["points"].size() < 2) {
                        throw ParamError("'points' is two or more [x, y]");
                    }
                    std::vector<core::Point2> points;
                    double lowX = 1e300, highX = -1e300, lowY = 1e300, highY = -1e300;
                    for (const json& point : args["points"]) {
                        points.push_back(annotationPoint(point, frame, paper, "points"));
                        lowX = std::min(lowX, points.back().x);
                        highX = std::max(highX, points.back().x);
                        lowY = std::min(lowY, points.back().y);
                        highY = std::max(highY, points.back().y);
                    }
                    bool vertical = highY - lowY > highX - lowX;
                    if (args.contains("direction")) {
                        const std::string direction = args["direction"].is_string() ? args["direction"].get<std::string>() : std::string();
                        if (direction != "horizontal" && direction != "vertical") {
                            throw ParamError("'direction' is horizontal or vertical");
                        }
                        vertical = direction == "vertical";
                    }
                    const core::Point2 place = annotationPoint(args["place"], frame, paper, "place");
                    const double spacing = args.value("spacing", 7.0) / frame.scale;
                    std::vector<core::Annotation> made = core::dimensionSet(kind == "chain", vertical, points, place, spacing);
                    if (made.empty()) {
                        throw ParamError("the points give no distance along that direction");
                    }
                    json added = json::array();
                    for (core::Annotation& annotation : made) {
                        annotation.view = viewId;
                        annotation.id = drawing.nextAnnotationId++;
                        added.push_back(annotation.id);
                        drawing.sheets[*sheet].annotations.push_back(annotation);
                    }
                    json answer = commitDrawing(std::move(drawing), kind == "chain" ? "Chain dimensions" : "Baseline dimensions");
                    answer["added"] = added;
                    return answer;
                });
            add("add_note",
                "Adds a note to a view: text at 'place', with a leader whose arrow points at 'at' when given (lines "
                "split at \\n). Undoable.",
                objectSchema({{"view", {{"type", "integer"}}},
                              {"text", {{"type", "string"}}},
                              {"at", {{"type", "array"}}},
                              {"place", {{"type", "array"}}},
                              {"paper", {{"type", "boolean"}}}},
                             {"view", "text", "place"}),
                [this](const json& args) {
                    core::Drawing drawing = requireDrawingDocument();
                    const core::ViewId viewId = args["view"].get<int>();
                    const auto sheet = drawing.sheetOf(viewId);
                    if (!sheet) {
                        throw ParamError("there is no view " + std::to_string(viewId));
                    }
                    const geom::ViewFrame frame = viewFrame(drawing, viewId);
                    core::Annotation note;
                    note.view = viewId;
                    note.kind = core::AnnotationKind::Note;
                    note.text = args["text"].get<std::string>();
                    const bool paper = args.value("paper", false);
                    note.place = annotationPoint(args["place"], frame, paper, "place");
                    if (args.contains("at")) {
                        note.points = {annotationPoint(args["at"], frame, paper, "at")};
                    }
                    note.id = drawing.nextAnnotationId++;
                    drawing.sheets[*sheet].annotations.push_back(note);
                    json answer = commitDrawing(std::move(drawing), "Add note");
                    answer["added"] = note.id;
                    return answer;
                });
            json changes = properties;
            changes.erase("view");
            changes["id"] = {{"type", "integer"}};
            changes["kind"] = {{"type", "string"}};
            for (const char* key : {"arrow_side", "other_side"}) changes[key] = {{"type", "object"}};
            for (const char* key : {"all_around", "field_weld"}) changes[key] = {{"type", "boolean"}};
            changes["stack"] = {{"type", "array"}, {"items", {{"type", "string"}}}};
            changes["layer"] = {{"type", "string"}, {"description", "its own layer; empty: the one its kind goes on"}};
            changes["colour"] = {{"type", "string"}, {"description", "#rrggbb; empty: the layer's"}};
            changes["line_width"] = {{"type", "number"}, {"description", "mm on the paper; 0: the standard's"}};
            changes["stack_side"] = {{"type", "string"}, {"enum", {"right", "down", "left", "up"}}};
            add("set_annotation", "Changes a dimension or a note: any of what add_dimension or add_note take. Undoable.",
                objectSchema(changes, {"id"}), [this](const json& args) {
                    core::Drawing drawing = requireDrawingDocument();
                    core::Annotation* annotation = drawing.findAnnotation(args["id"].get<int>());
                    if (annotation == nullptr) {
                        throw ParamError("there is no annotation " + std::to_string(args["id"].get<int>()));
                    }
                    core::Annotation changed = *annotation;
                    applyAnnotationArgs(changed, args, viewFrame(drawing, changed.view));
                    *annotation = changed;
                    return commitDrawing(std::move(drawing), "Change dimension");
                });
            add("add_symbol",
                "Adds a surface texture symbol (ISO 1302: 'text' its requirement, e.g. \"Ra 3,2\"; 'process' any, "
                "remove or keep material) standing at 'place', or a balloon (ISO 6433: 'text' the item number of the "
                "parts list; the next free number when not given) at 'place' with a leader to 'at', or a hole table "
                "(every hole of the view tagged A1, A2 ... by size, a table of their X and Y from 'at' and their "
                "diameters with its top left corner at 'place'), or a geometric tolerance (ISO 1101: its frame at 'place' "
                "with a leader to 'at' on the feature - 'characteristic', 'value' in mm, 'zone_diameter' for a cylindrical "
                "zone, 'modifier' M or L, up to three 'datums'), or a datum feature (ISO 5459: the letter in a square at "
                "'place' joined to a filled triangle on the feature at 'at'; 'text' the letter, the next free one when "
                "not given), or a welding symbol (ISO 2553, AWS A2.4 on ASME sheets: the arrow at 'at' on the joint, the "
                "reference line from 'place'; 'arrow_side' and 'other_side' each {kind: fillet, square, v, bevel, y, "
                "bevel_y, u, j, plug, spot or seam, size e.g. \"a5\", length e.g. \"4×50 (100)\", contour: flat, convex or "
                "concave}, 'all_around', 'field_weld', 'text' the tail, e.g. \"135\"), or a revision mark (the letter "
                "of a revision, the sheet's last when 'text' is not given, in a triangle at 'place' with a leader to "
                "'at'). Undoable.",
                objectSchema({{"view", {{"type", "integer"}}},
                              {"kind", {{"type", "string"}, {"enum", {"surface", "balloon", "hole_table", "geometric", "datum", "weld", "revision_mark"}}}},
                              {"arrow_side", {{"type", "object"}}},
                              {"other_side", {{"type", "object"}}},
                              {"all_around", {{"type", "boolean"}}},
                              {"field_weld", {{"type", "boolean"}}},
                              {"text", {{"type", "string"}}},
                              {"process", {{"type", "string"}, {"enum", {"any", "remove", "keep"}}}},
                              {"characteristic", {{"type", "string"}}},
                              {"value", {{"type", "number"}}},
                              {"zone_diameter", {{"type", "boolean"}}},
                              {"modifier", {{"type", "string"}, {"enum", {"", "M", "L"}}}},
                              {"datums", {{"type", "array"}, {"items", {{"type", "string"}}}}},
                              {"stack", {{"type", "array"}, {"items", {{"type", "string"}}}}},
                              {"stack_side", {{"type", "string"}, {"enum", {"right", "down", "left", "up"}}}},
                              {"at", {{"type", "array"}}},
                              {"place", {{"type", "array"}}},
                              {"paper", {{"type", "boolean"}}}},
                             {"view", "kind", "place"}),
                [this](const json& args) {
                    core::Drawing drawing = requireDrawingDocument();
                    const core::ViewId viewId = args["view"].get<int>();
                    const auto sheet = drawing.sheetOf(viewId);
                    if (!sheet) {
                        throw ParamError("there is no view " + std::to_string(viewId));
                    }
                    const geom::ViewFrame frame = viewFrame(drawing, viewId);
                    core::Annotation symbol;
                    symbol.view = viewId;
                    const std::string kind = args["kind"].get<std::string>();
                    if (kind != "surface" && kind != "balloon" && kind != "hole_table" && kind != "geometric" && kind != "datum" &&
                        kind != "weld" && kind != "revision_mark") {
                        throw ParamError("'kind' is surface, balloon, hole_table, geometric, datum, weld or revision_mark");
                    }
                    symbol.kind = kind == "weld"            ? core::AnnotationKind::Weld
                                  : kind == "revision_mark" ? core::AnnotationKind::RevisionMark
                                  : kind == "surface"   ? core::AnnotationKind::Surface
                                  : kind == "balloon"   ? core::AnnotationKind::Balloon
                                  : kind == "geometric" ? core::AnnotationKind::Geometric
                                  : kind == "datum"     ? core::AnnotationKind::Datum
                                                        : core::AnnotationKind::HoleTable;
                    json rest = args;
                    rest.erase("kind");
                    rest.erase("at");
                    if (symbol.kind == core::AnnotationKind::Datum && !rest.contains("text")) {
                        rest["text"] = core::nextDatumLetter(drawing.sheets[*sheet]);
                    }
                    if (symbol.kind == core::AnnotationKind::RevisionMark && !rest.contains("text")) {
                        const auto& revisions = drawing.sheets[*sheet].revisions;
                        rest["text"] = revisions.empty() ? std::string("A") : revisions.back().letter;
                    }
                    applyAnnotationArgs(symbol, rest, frame);
                    if (args.contains("at")) {
                        symbol.points = {annotationPoint(args["at"], frame, args.value("paper", false), "at")};
                    }
                    if (symbol.kind == core::AnnotationKind::Balloon && symbol.text.empty()) {
                        symbol.text = std::to_string(core::nextBalloonNumber(drawing.sheets[*sheet]));
                    }
                    symbol.id = drawing.nextAnnotationId++;
                    drawing.sheets[*sheet].annotations.push_back(symbol);
                    json answer = commitDrawing(std::move(drawing), "Add symbol");
                    answer["added"] = symbol.id;
                    return answer;
                });
            add("remove_annotation", "Removes a dimension or a note. Undoable.",
                objectSchema({{"id", {{"type", "integer"}}}}, {"id"}), [this](const json& args) {
                    core::Drawing drawing = requireDrawingDocument();
                    const int id = args["id"].get<int>();
                    for (core::Sheet& sheet : drawing.sheets) {
                        if (std::erase_if(sheet.annotations, [&](const core::Annotation& a) { return a.id == id; }) > 0) {
                            return commitDrawing(std::move(drawing), "Remove dimension");
                        }
                    }
                    throw ParamError("there is no annotation " + std::to_string(id));
                });
            add("arrange_views",
                "Lays the views of a sheet out anew: each view with those projected from it together, sections, "
                "details and the rest beside them, beside the title block, at the largest standard scale at "
                "which all fit. Undoable.",
                objectSchema({{"sheet", {{"type", "integer"}, {"description", "from 1; the first by default"}}}}),
                [this](const json& args) {
                    core::Drawing drawing = requireDrawingDocument();
                    if (!geom::arrangeViews(drawingBuilder, drawing, sheetIndex(args, drawing))) {
                        throw ToolError("the sheet has no views to arrange");
                    }
                    return commitDrawing(std::move(drawing), "Arrange views");
                });
            add("add_centre_line",
                "Draws a centre line by hand on a view (ISO 128-2): between two 'points' (two holes' middles), or along the "
                "middle of two edges (four 'points': two on each), a little past them ('overshoot' mm on the paper, 2.5 "
                "when not given). Points in the view's plane unless 'paper'. Undoable.",
                objectSchema({{"view", {{"type", "integer"}}},
                              {"points", {{"type", "array"}}},
                              {"overshoot", {{"type", "number"}}},
                              {"paper", {{"type", "boolean"}}}},
                             {"view", "points"}),
                [this](const json& args) {
                    core::Drawing drawing = requireDrawingDocument();
                    const core::ViewId viewId = args["view"].get<int>();
                    const auto sheet = drawing.sheetOf(viewId);
                    if (!sheet) {
                        throw ParamError("there is no view " + std::to_string(viewId));
                    }
                    const geom::ViewFrame frame = viewFrame(drawing, viewId);
                    const bool paper = args.value("paper", false);
                    core::Annotation line;
                    line.view = viewId;
                    line.kind = core::AnnotationKind::CentreLine;
                    if (!args["points"].is_array() || (args["points"].size() != 2 && args["points"].size() != 4)) {
                        throw ParamError("'points' are two (between them) or four (two on each edge)");
                    }
                    for (const json& p : args["points"]) {
                        line.points.push_back(annotationPoint(p, frame, paper, "points"));
                    }
                    line.place = line.points[0];
                    line.upper = std::max(0.0, args.value("overshoot", 0.0));
                    line.id = drawing.nextAnnotationId++;
                    drawing.sheets[*sheet].annotations.push_back(line);
                    json answer = commitDrawing(std::move(drawing), "Centre line");
                    answer["added"] = line.id;
                    return answer;
                });
            add("set_layer",
                "Sets a layer of the drawing - one the program draws on (VISIBLE, HIDDEN, TANGENT, CENTER, HATCH, "
                "THREAD, DIMENSIONS, SKETCH, WELDS, TITLE, PARTS, TABLES, VIEWS...) or one of one's own that annotations "
                "are put on with 'layer': its 'colour' (#rrggbb, \"\" black), line 'width' (mm, 0 the standard's), "
                "whether it is 'shown' and whether it is 'printed' (and exported). 'remove' takes the settings away. "
                "Undoable.",
                objectSchema({{"name", {{"type", "string"}}},
                              {"colour", {{"type", "string"}}},
                              {"width", {{"type", "number"}}},
                              {"shown", {{"type", "boolean"}}},
                              {"printed", {{"type", "boolean"}}},
                              {"remove", {{"type", "boolean"}}}},
                             {"name"}),
                [this](const json& args) {
                    core::Drawing drawing = requireDrawingDocument();
                    const std::string name = args["name"].is_string() ? args["name"].get<std::string>() : std::string();
                    if (name.empty()) {
                        throw ParamError("'name' is the layer's name");
                    }
                    auto at = std::find_if(drawing.layers.begin(), drawing.layers.end(), [&](const core::DrawingLayer& l) { return l.name == name; });
                    if (args.value("remove", false)) {
                        if (at != drawing.layers.end()) {
                            drawing.layers.erase(at);
                        }
                        return commitDrawing(std::move(drawing), "Layer");
                    }
                    if (at == drawing.layers.end()) {
                        drawing.layers.push_back({name});
                        at = drawing.layers.end() - 1;
                    }
                    if (args.contains("colour")) at->colour = colourFrom(args["colour"]);
                    if (args.contains("width")) at->width = std::clamp(args["width"].get<double>(), 0.0, 5.0);
                    if (args.contains("shown")) at->shown = args["shown"].get<bool>();
                    if (args.contains("printed")) at->printed = args["printed"].get<bool>();
                    return commitDrawing(std::move(drawing), "Layer");
                });
            add("add_drawing_shape",
                "Draws by hand on a sheet ('view' 0, the default: in paper mm on the sheet 'sheet') or on a view (in its "
                "plane, moving with it; 'paper' for paper mm): 'shape' line or polyline through 'points' ('closed' back to "
                "the first), rectangle with corners 'points' [a, b], circle ('centre', 'radius'), arc ('centre', "
                "'radius', from 'start' to 'end' degrees counter-clockwise), or text ('text', lines split by \\n, at "
                "'place', 'height' mm, 'framed' in a box). 'line' visible (wide), thin, hidden, centre or phantom "
                "(ISO 128-2). With 'id' it changes that one instead. Undoable.",
                objectSchema({{"id", {{"type", "integer"}}},
                              {"sheet", {{"type", "integer"}}},
                              {"view", {{"type", "integer"}}},
                              {"shape", {{"type", "string"}, {"enum", {"line", "polyline", "rectangle", "circle", "arc", "text"}}}},
                              {"points", {{"type", "array"}}},
                              {"centre", {{"type", "array"}}},
                              {"radius", {{"type", "number"}}},
                              {"start", {{"type", "number"}}},
                              {"end", {{"type", "number"}}},
                              {"text", {{"type", "string"}}},
                              {"place", {{"type", "array"}}},
                              {"height", {{"type", "number"}}},
                              {"framed", {{"type", "boolean"}}},
                              {"closed", {{"type", "boolean"}}},
                              {"line", {{"type", "string"}, {"enum", {"visible", "thin", "hidden", "centre", "phantom"}}}},
                              {"layer", {{"type", "string"}}},
                              {"colour", {{"type", "string"}}},
                              {"line_width", {{"type", "number"}}},
                              {"paper", {{"type", "boolean"}}}},
                             {}),
                [this](const json& args) {
                    core::Drawing drawing = requireDrawingDocument();
                    core::Annotation shape;
                    std::size_t sheet = 0;
                    const bool changing = args.contains("id");
                    if (changing) {
                        const core::Annotation* found = drawing.findAnnotation(args["id"].get<int>());
                        if (found == nullptr || found->kind != core::AnnotationKind::Sketch) {
                            throw ParamError("there is no drawn shape " + std::to_string(args["id"].get<int>()));
                        }
                        shape = *found;
                        sheet = *drawing.sheetOfAnnotation(shape.id);
                    } else {
                        shape.kind = core::AnnotationKind::Sketch;
                        shape.view = args.value("view", 0);
                        if (shape.view != 0) {
                            const auto on = drawing.sheetOf(shape.view);
                            if (!on) {
                                throw ParamError("there is no view " + std::to_string(shape.view));
                            }
                            sheet = *on;
                        } else {
                            sheet = sheetIndex(args, drawing);
                        }
                        const auto kind = core::sketchShapeFrom(args.value("shape", std::string()));
                        if (!kind) {
                            throw ParamError("'shape' is line, polyline, rectangle, circle, arc or text");
                        }
                        shape.shape = *kind;
                    }
                    const geom::ViewFrame frame = viewFrame(drawing, shape.view);
                    const bool paper = args.value("paper", false);
                    if (args.contains("points")) {
                        if (!args["points"].is_array()) {
                            throw ParamError("'points' is a list of [x, y]");
                        }
                        shape.points.clear();
                        for (const json& p : args["points"]) {
                            shape.points.push_back(annotationPoint(p, frame, paper, "points"));
                        }
                    }
                    if (args.contains("centre")) shape.centre = annotationPoint(args["centre"], frame, paper, "centre");
                    if (args.contains("place")) shape.place = annotationPoint(args["place"], frame, paper, "place");
                    if (args.contains("radius")) shape.radius = args["radius"].get<double>() / (paper ? frame.scale : 1.0);
                    if (args.contains("height")) shape.radius = args["height"].get<double>();
                    if (args.contains("start")) shape.upper = args["start"].get<double>();
                    if (args.contains("end")) shape.lower = args["end"].get<double>();
                    if (args.contains("text")) shape.text = args["text"].get<std::string>();
                    if (args.contains("framed")) shape.framed = args["framed"].get<bool>();
                    if (args.contains("layer")) shape.layer = args["layer"].is_string() ? args["layer"].get<std::string>() : std::string();
                    if (args.contains("colour")) shape.colour = colourFrom(args["colour"]);
                    if (args.contains("line_width")) shape.lineWidth = std::clamp(args["line_width"].get<double>(), 0.0, 5.0);
                    if (args.contains("closed")) shape.closed = args["closed"].get<bool>();
                    if (args.contains("line")) {
                        const auto line = core::paperLineFrom(args["line"].get<std::string>());
                        if (!line) {
                            throw ParamError("'line' is visible, thin, hidden, centre or phantom");
                        }
                        shape.line = *line;
                    }
                    switch (shape.shape) {
                        case core::SketchShape::Line:
                        case core::SketchShape::Polyline:
                        case core::SketchShape::Rectangle:
                            if (shape.points.size() < 2) {
                                throw ParamError("a line, a polyline or a rectangle takes two 'points' or more");
                            }
                            if (shape.shape != core::SketchShape::Polyline) {
                                shape.points.resize(2);
                            }
                            shape.place = shape.points.front();
                            break;
                        case core::SketchShape::Circle:
                        case core::SketchShape::Arc:
                            if (!(shape.radius > 0.0)) {
                                throw ParamError("a circle or an arc takes a 'radius' above 0");
                            }
                            shape.place = shape.centre;
                            break;
                        case core::SketchShape::Text:
                            if (shape.text.empty()) {
                                throw ParamError("text takes its 'text'");
                            }
                            break;
                    }
                    if (changing) {
                        *drawing.findAnnotation(shape.id) = shape;
                        return commitDrawing(std::move(drawing), "Change shape");
                    }
                    shape.id = drawing.nextAnnotationId++;
                    drawing.sheets[sheet].annotations.push_back(shape);
                    json answer = commitDrawing(std::move(drawing), "Draw shape");
                    answer["added"] = shape.id;
                    return answer;
                });
            add("add_underlay",
                "Lays a DXF or DWG drawing on a sheet - a company's title block, an old drawing to redraw over: its "
                "lines, arcs, curves, texts and blocks kept in the drawing, each on its own layer in its colour. 'path' "
                "the file (a DWG goes through the ODA File Converter or LibreDWG's dwg2dxf); 'sheet' (0 the first); "
                "'place' [x, y] paper mm where its origin goes, 'scale' (1: as drawn in mm), 'rotation' degrees; "
                "without them a small one goes into the frame's lower right corner and a big one in the middle, made "
                "to fit (with 'fit' always made to fit the frame). 'title_block' true: it stands in for the sheet's own title "
                "block (not drawn then). 'colour' \"#000000\" draws it all black. With 'id' "
                "it changes that one, 'reload' reading its file again. Undoable.",
                objectSchema({{"id", {{"type", "integer"}}},
                              {"path", {{"type", "string"}}},
                              {"sheet", {{"type", "integer"}}},
                              {"place", {{"type", "array"}}},
                              {"scale", {{"type", "number"}}},
                              {"rotation", {{"type", "number"}}},
                              {"fit", {{"type", "boolean"}}},
                              {"reload", {{"type", "boolean"}}},
                              {"title_block", {{"type", "boolean"}}},
                              {"layer", {{"type", "string"}}},
                              {"colour", {{"type", "string"}}},
                              {"line_width", {{"type", "number"}}}},
                             {}),
                [this](const json& args) {
                    core::Drawing drawing = requireDrawingDocument();
                    core::Annotation underlay;
                    std::size_t sheet = 0;
                    const bool changing = args.contains("id");
                    if (changing) {
                        const core::Annotation* found = drawing.findAnnotation(args["id"].get<int>());
                        if (found == nullptr || found->kind != core::AnnotationKind::Underlay) {
                            throw ParamError("there is no underlay " + std::to_string(args["id"].get<int>()));
                        }
                        underlay = *found;
                        sheet = *drawing.sheetOfAnnotation(underlay.id);
                    } else {
                        underlay.kind = core::AnnotationKind::Underlay;
                        underlay.view = 0;
                        sheet = sheetIndex(args, drawing);
                        if (!args.contains("path") || !args["path"].is_string()) {
                            throw ParamError("'path' names the DXF or DWG file");
                        }
                    }
                    const bool reading = !changing || args.value("reload", false) || args.contains("path");
                    if (reading) {
                        const std::string path = args.contains("path") ? args["path"].get<std::string>()
                                                                       : (underlay.underlay ? underlay.underlay->source : std::string());
                        std::string error;
                        auto read = geom::readUnderlay(path, error);
                        if (!read) {
                            throw ToolError("cannot lay " + path + " on the sheet: " + error);
                        }
                        underlay.underlay = std::move(read);
                    }
                    if (!changing || args.value("fit", false)) {
                        geom::placeUnderlay(underlay, drawing.sheets[sheet], args.value("fit", false));
                    }
                    if (args.contains("scale")) {
                        const double scale = args["scale"].get<double>();
                        if (!(scale > 0.0)) {
                            throw ParamError("'scale' is above 0");
                        }
                        underlay.radius = scale;
                    }
                    if (args.contains("rotation")) underlay.upper = args["rotation"].get<double>();
                    if (args.contains("title_block")) underlay.framed = args["title_block"].get<bool>();
                    if (args.contains("place")) {
                        const json& p = args["place"];
                        if (!p.is_array() || p.size() != 2) {
                            throw ParamError("'place' is [x, y]");
                        }
                        underlay.place = {p[0].get<double>(), p[1].get<double>()};
                    }
                    if (args.contains("layer")) underlay.layer = args["layer"].is_string() ? args["layer"].get<std::string>() : std::string();
                    if (args.contains("colour")) underlay.colour = colourFrom(args["colour"]);
                    if (args.contains("line_width")) underlay.lineWidth = std::clamp(args["line_width"].get<double>(), 0.0, 5.0);
                    if (changing) {
                        *drawing.findAnnotation(underlay.id) = underlay;
                        return commitDrawing(std::move(drawing), "Change underlay");
                    }
                    underlay.id = drawing.nextAnnotationId++;
                    drawing.sheets[sheet].annotations.push_back(underlay);
                    json answer = commitDrawing(std::move(drawing), "Insert DXF");
                    answer["added"] = underlay.id;
                    answer["paths"] = underlay.underlay->paths.size();
                    answer["texts"] = underlay.underlay->texts.size();
                    return answer;
                });
            add("add_weld_bead",
                "Draws a weld bead on a view: seen from the side, ripples 'width' mm wide (model mm, 4 when not given) "
                "along the path of 'points' (two or more), on its left or with 'flip' its right; with 'section', the weld "
                "seen cut - the closed outline of 'points' (three or more) filled black. Points in the view's plane unless "
                "'paper'. Undoable.",
                objectSchema({{"view", {{"type", "integer"}}},
                              {"points", {{"type", "array"}}},
                              {"width", {{"type", "number"}}},
                              {"flip", {{"type", "boolean"}}},
                              {"section", {{"type", "boolean"}}},
                              {"paper", {{"type", "boolean"}}}},
                             {"view", "points"}),
                [this](const json& args) {
                    core::Drawing drawing = requireDrawingDocument();
                    const core::ViewId viewId = args["view"].get<int>();
                    const auto sheet = drawing.sheetOf(viewId);
                    if (!sheet) {
                        throw ParamError("there is no view " + std::to_string(viewId));
                    }
                    const geom::ViewFrame frame = viewFrame(drawing, viewId);
                    const bool paper = args.value("paper", false);
                    core::Annotation bead;
                    bead.view = viewId;
                    bead.kind = core::AnnotationKind::WeldBead;
                    bead.weldSection = args.value("section", false);
                    bead.flip = args.value("flip", false);
                    const std::size_t least = bead.weldSection ? 3 : 2;
                    if (!args["points"].is_array() || args["points"].size() < least) {
                        throw ParamError(bead.weldSection ? "a weld seen cut takes three 'points' or more"
                                                          : "a weld bead takes two 'points' or more");
                    }
                    for (const json& p : args["points"]) {
                        bead.points.push_back(annotationPoint(p, frame, paper, "points"));
                    }
                    bead.place = bead.points[0];
                    const double width = args.value("width", 4.0);
                    if (!(width > 0.0) || width > 100.0) {
                        throw ParamError("'width' runs from above 0 to 100 mm");
                    }
                    bead.upper = width;
                    bead.id = drawing.nextAnnotationId++;
                    drawing.sheets[*sheet].annotations.push_back(bead);
                    json answer = commitDrawing(std::move(drawing), "Weld bead");
                    answer["added"] = bead.id;
                    return answer;
                });
            add("hide_centre",
                "Takes away an automatic centre mark or centre line of a view: the one nearest 'at' (in the view's plane "
                "unless 'paper'). show_centres brings them all back. Undoable.",
                objectSchema({{"view", {{"type", "integer"}}}, {"at", {{"type", "array"}}}, {"paper", {{"type", "boolean"}}}},
                             {"view", "at"}),
                [this](const json& args) {
                    core::Drawing drawing = requireDrawingDocument();
                    const core::ViewId viewId = args["view"].get<int>();
                    core::DrawingView* view = drawing.findView(viewId);
                    const auto sheet = drawing.sheetOf(viewId);
                    if (view == nullptr || !sheet) {
                        throw ParamError("there is no view " + std::to_string(viewId));
                    }
                    const geom::ViewFrame frame = viewFrame(drawing, viewId);
                    const core::Point2 at = annotationPoint(args["at"], frame, args.value("paper", false), "at");
                    const geom::SheetPicture picture = drawingBuilder.draw(drawing, *sheet);
                    const geom::SheetPicture::Centre* best = nullptr;
                    double near = 1e300;
                    for (const auto& centre : picture.centres) {
                        const double d = std::hypot(centre.middle.x - at.x, centre.middle.y - at.y);
                        if (centre.view == viewId && d < near) {
                            near = d;
                            best = &centre;
                        }
                    }
                    if (best == nullptr) {
                        throw ToolError("the view has no centre mark or line to take away");
                    }
                    view->hiddenCentres.push_back(best->middle);
                    return commitDrawing(std::move(drawing), "Hide centre");
                });
            add("show_centres", "Brings back every centre mark and line hide_centre took away from a view. Undoable.",
                objectSchema({{"view", {{"type", "integer"}}}}, {"view"}), [this](const json& args) {
                    core::Drawing drawing = requireDrawingDocument();
                    core::DrawingView* view = drawing.findView(args["view"].get<int>());
                    if (view == nullptr) {
                        throw ParamError("there is no view " + std::to_string(args["view"].get<int>()));
                    }
                    view->hiddenCentres.clear();
                    return commitDrawing(std::move(drawing), "Show centres");
                });
            add("set_hatch",
                "Sets how a view's cut faces are hatched (sections, broken-out sections): for the part 'solid' (0 the "
                "first cut, 1 the next ...; all when not given) the 'angle' in degrees, 'spacing' in mm on the paper and "
                "'pattern' (general, steel, non-ferrous, light-metal, plastic, rubber, wood). 'reset' takes the view's "
                "own hatching away. Undoable.",
                objectSchema({{"view", {{"type", "integer"}}},
                              {"solid", {{"type", "integer"}}},
                              {"angle", {{"type", "number"}}},
                              {"spacing", {{"type", "number"}}},
                              {"pattern", {{"type", "string"}}},
                              {"reset", {{"type", "boolean"}}}},
                             {"view"}),
                [this](const json& args) {
                    core::Drawing drawing = requireDrawingDocument();
                    core::DrawingView* view = drawing.findView(args["view"].get<int>());
                    if (view == nullptr) {
                        throw ParamError("there is no view " + std::to_string(args["view"].get<int>()));
                    }
                    if (args.value("reset", false)) {
                        view->hatches.clear();
                        return commitDrawing(std::move(drawing), "Hatching");
                    }
                    core::HatchStyle style;
                    style.solid = args.value("solid", -1);
                    if (args.contains("angle")) style.angle = args["angle"].get<double>();
                    if (args.contains("spacing")) {
                        style.spacing = args["spacing"].get<double>();
                        if (!(style.spacing > 0.2) || style.spacing > 50.0) {
                            throw ParamError("'spacing' is from 0.2 to 50 mm");
                        }
                    }
                    style.pattern = args.value("pattern", std::string());
                    const auto& known = core::hatchPatterns();
                    if (!style.pattern.empty() && std::find(known.begin(), known.end(), style.pattern) == known.end()) {
                        throw ParamError("'pattern' is general, steel, non-ferrous, light-metal, plastic, rubber or wood");
                    }
                    std::erase_if(view->hatches, [&](const core::HatchStyle& each) { return each.solid == style.solid; });
                    view->hatches.push_back(style);
                    return commitDrawing(std::move(drawing), "Hatching");
                });
            add("alternate_position",
                "Shows an assembly's model view in another position (ISO 128-2): 'pose' the pose of its joints the view "
                "shows (\"\": as the assembly is saved), 'alternates' the poses drawn over it in double chain lines - the "
                "parts that move, where each pose puts them (its projected views show them too); 'add' or 'remove' one. "
                "The answer lists the assembly's poses. Undoable.",
                objectSchema({{"view", {{"type", "integer"}}},
                              {"pose", {{"type", "string"}}},
                              {"alternates", {{"type", "array"}}},
                              {"add", {{"type", "string"}}},
                              {"remove", {{"type", "string"}}}},
                             {"view"}),
                [this](const json& args) {
                    core::Drawing drawing = requireDrawingDocument();
                    const core::ViewId viewId = args["view"].get<int>();
                    core::DrawingView* view = drawing.findView(viewId);
                    if (view == nullptr) {
                        throw ParamError("there is no view " + std::to_string(viewId));
                    }
                    if (view->kind != core::ViewKind::Model) {
                        throw ParamError("other positions go on a model view (its projected views follow it)");
                    }
                    core::Document assembly;
                    std::string error;
                    if (!io::load(drawing.viewSource(*view), assembly, error) || assembly.type() != core::DocumentType::Assembly) {
                        throw ToolError("the view does not show an assembly");
                    }
                    std::vector<std::string> poses;
                    for (const core::Pose& pose : assembly.poses()) {
                        poses.push_back(pose.name);
                    }
                    const auto known = [&](const std::string& name) {
                        if (!name.empty() && std::find(poses.begin(), poses.end(), name) == poses.end()) {
                            std::string all;
                            for (const std::string& each : poses) all += (all.empty() ? "" : ", ") + each;
                            throw ParamError("the assembly has no pose \"" + name + "\"" + (all.empty() ? " (it has none)" : " (it has " + all + ")"));
                        }
                        return name;
                    };
                    if (args.contains("pose")) view->pose = known(args["pose"].get<std::string>());
                    if (args.contains("alternates")) {
                        view->alternates.clear();
                        for (const json& name : args["alternates"]) view->alternates.push_back(known(name.get<std::string>()));
                    }
                    if (args.contains("add")) {
                        const std::string name = known(args["add"].get<std::string>());
                        if (std::find(view->alternates.begin(), view->alternates.end(), name) == view->alternates.end()) {
                            view->alternates.push_back(name);
                        }
                    }
                    if (args.contains("remove")) {
                        std::erase(view->alternates, args["remove"].get<std::string>());
                    }
                    std::erase(view->alternates, std::string());
                    json answer = commitDrawing(std::move(drawing), "Other position");
                    answer["poses"] = poses;
                    return answer;
                });
            add("explode_view",
                "Explodes an assembly's model view (ISO 128-style exploded drawing): 'steps' moves top-level components "
                "[{component, offset:[x,y,z] mm}] in the view only (the assembly is left as it is; an offset of 0 puts one back); or 'auto' spreads every "
                "top-level component away from the middle of them all by 'factor' (default 1) times its distance from it. "
                "'lines' (default true) draws thin chain lines from where each part sits to where it is drawn. 'collapse' "
                "puts all back. Balloons and the parts list follow. Undoable.",
                objectSchema({{"view", {{"type", "integer"}}},
                              {"steps", {{"type", "array"}}},
                              {"auto", {{"type", "boolean"}}},
                              {"factor", {{"type", "number"}}},
                              {"lines", {{"type", "boolean"}}},
                              {"collapse", {{"type", "boolean"}}}},
                             {"view"}),
                [this](const json& args) {
                    core::Drawing drawing = requireDrawingDocument();
                    const core::ViewId viewId = args["view"].get<int>();
                    core::DrawingView* view = drawing.findView(viewId);
                    if (view == nullptr) {
                        throw ParamError("there is no view " + std::to_string(viewId));
                    }
                    if (view->kind != core::ViewKind::Model) {
                        throw ParamError("only a model view can be exploded");
                    }
                    if (args.contains("lines")) {
                        view->explodeLines = args["lines"].get<bool>();
                    }
                    if (args.value("collapse", false)) {
                        view->explode.clear();
                    } else if (args.value("auto", false)) {
                        const double factor = args.value("factor", 1.0);
                        if (!(factor > 0.0) || factor > 100.0) {
                            throw ParamError("'factor' runs from above 0 to 100");
                        }
                        auto steps = drawingBuilder.autoExplode(drawing, viewId, factor);
                        if (steps.empty()) {
                            throw ToolError("that view does not show an assembly of two components or more");
                        }
                        view = drawing.findView(viewId);
                        view->explode = std::move(steps);
                    } else if (args.contains("steps")) {
                        if (!args["steps"].is_array()) {
                            throw ParamError("'steps' is a list of {component, offset}");
                        }
                        std::vector<core::Explode> steps = view->explode;
                        for (const json& step : args["steps"]) {
                            if (!step.is_object() || !step.contains("component") || !step.contains("offset") ||
                                !step["offset"].is_array() || step["offset"].size() != 3) {
                                throw ParamError("each step takes 'component' and 'offset' [x, y, z]");
                            }
                            core::Explode one;
                            one.component = step["component"].get<std::uint64_t>();
                            for (int k = 0; k < 3; ++k) {
                                one.offset[k] = step["offset"][k].get<double>();
                            }
                            std::erase_if(steps, [&](const core::Explode& e) { return e.component == one.component; });
                            if (one.offset[0] != 0.0 || one.offset[1] != 0.0 || one.offset[2] != 0.0) {
                                steps.push_back(one);
                            }
                        }
                        view->explode = std::move(steps);
                    } else if (!args.contains("lines")) {
                        throw ParamError("give 'steps', 'auto', 'collapse' or 'lines'");
                    }
                    json result = commitDrawing(std::move(drawing), "Explode view");
                    return result;
                });
            add("set_parts_list",
                "Shapes a sheet's parts list (and shows it): 'columns' [{key, caption, width}] or keys - item, quantity, "
                "name, file, material, prop:Key (a property of the part) or a key of one's own filled in by hand; 'sort' by a "
                "column key (empty: as the assembly has them), 'descending'; 'renumber' numbers the items in the order shown "
                "(balloons follow); 'edits' [{file, cells:{key: text}, hidden}] write over a part's cells or leave it out; "
                "'extra' [{key: text}] lines of its own (bought items, glue). 'level': a sub-assembly as one line "
                "(top_level), its parts instead counted with it (parts_only, numbered anew), or its line and then its "
                "parts as 2.1, 2.2 (indented). Each given list replaces the one there. "
                "'reset' goes back to the usual parts list. Undoable.",
                objectSchema({{"sheet", {{"type", "integer"}}},
                              {"columns", {{"type", "array"}}},
                              {"sort", {{"type", "string"}}},
                              {"descending", {{"type", "boolean"}}},
                              {"renumber", {{"type", "boolean"}}},
                              {"level", {{"type", "string"}, {"enum", {"top_level", "parts_only", "indented"}}}},
                              {"edits", {{"type", "array"}}},
                              {"extra", {{"type", "array"}}},
                              {"reset", {{"type", "boolean"}}}},
                             {}),
                [this](const json& args) {
                    core::Drawing drawing = requireDrawingDocument();
                    core::Sheet& sheet = drawing.sheets[sheetIndex(args, drawing)];
                    sheet.partsList = true;
                    if (args.value("reset", false)) {
                        sheet.partsColumns.clear();
                        sheet.partsSort.clear();
                        sheet.partsDescending = sheet.partsRenumber = false;
                        sheet.partsLevel = core::PartsLevel::TopLevel;
                        sheet.partsEdits.clear();
                        sheet.partsExtra.clear();
                    }
                    const auto texts = [](const json& object, const char* what) {
                        if (!object.is_object()) {
                            throw ParamError(std::string(what) + " is an object of texts by column key");
                        }
                        std::map<std::string, std::string> cells;
                        for (const auto& [key, value] : object.items()) {
                            cells[key] = value.is_string() ? value.get<std::string>() : value.dump();
                        }
                        return cells;
                    };
                    if (args.contains("columns")) {
                        if (!args["columns"].is_array()) {
                            throw ParamError("'columns' is a list");
                        }
                        sheet.partsColumns.clear();
                        for (const json& column : args["columns"]) {
                            core::PartsColumn one;
                            if (column.is_string()) {
                                one.key = column.get<std::string>();
                            } else if (column.is_object()) {
                                one.key = column.value("key", std::string());
                                one.caption = column.value("caption", std::string());
                                one.width = std::max(0.0, column.value("width", 0.0));
                            }
                            if (one.key.empty()) {
                                throw ParamError("each column needs its 'key'");
                            }
                            sheet.partsColumns.push_back(std::move(one));
                        }
                    }
                    if (args.contains("sort")) sheet.partsSort = args["sort"].get<std::string>();
                    if (args.contains("descending")) sheet.partsDescending = args["descending"].get<bool>();
                    if (args.contains("renumber")) sheet.partsRenumber = args["renumber"].get<bool>();
                    if (args.contains("level")) {
                        const auto level = core::partsLevelFrom(args["level"].is_string() ? args["level"].get<std::string>() : std::string());
                        if (!level) {
                            throw ParamError("'level' is top_level, parts_only or indented");
                        }
                        sheet.partsLevel = *level;
                    }
                    if (args.contains("edits")) {
                        if (!args["edits"].is_array()) {
                            throw ParamError("'edits' is a list");
                        }
                        sheet.partsEdits.clear();
                        for (const json& edit : args["edits"]) {
                            core::PartsEdit one;
                            one.file = edit.value("file", std::string());
                            if (one.file.empty()) {
                                throw ParamError("each edit names the part's 'file'");
                            }
                            if (edit.contains("cells")) one.cells = texts(edit["cells"], "'cells'");
                            one.hidden = edit.value("hidden", false);
                            sheet.partsEdits.push_back(std::move(one));
                        }
                    }
                    if (args.contains("extra")) {
                        if (!args["extra"].is_array()) {
                            throw ParamError("'extra' is a list");
                        }
                        sheet.partsExtra.clear();
                        for (const json& line : args["extra"]) {
                            sheet.partsExtra.push_back(texts(line, "a line of 'extra'"));
                        }
                    }
                    return commitDrawing(std::move(drawing), "Parts list");
                });
            add("add_table",
                "Adds a table of one's own to a sheet: 'cells' rows of texts from the top (the first the header unless "
                "'header' is false; $PRP:\"Key\" links a property in), its lower left corner 'at' on the paper (mm), the "
                "columns' 'widths' (25 mm each by default) and 'row_height' (7). Returns its id. Undoable.",
                objectSchema({{"sheet", {{"type", "integer"}}},
                              {"cells", {{"type", "array"}}},
                              {"at", {{"type", "array"}}},
                              {"widths", {{"type", "array"}}},
                              {"header", {{"type", "boolean"}}},
                              {"row_height", {{"type", "number"}}}},
                             {"cells", "at"}),
                [this](const json& args) {
                    core::Drawing drawing = requireDrawingDocument();
                    core::Sheet& sheet = drawing.sheets[sheetIndex(args, drawing)];
                    core::DrawingTable table;
                    int next = 1;
                    for (const core::Sheet& each : drawing.sheets) {
                        for (const core::DrawingTable& other : each.tables) {
                            next = std::max(next, other.id + 1);
                        }
                    }
                    table.id = next;
                    applyTableArgs(table, args);
                    if (table.cells.empty()) {
                        throw ParamError("'cells' takes at least one row");
                    }
                    sheet.tables.push_back(std::move(table));
                    json result = commitDrawing(std::move(drawing), "Add table");
                    result["added"] = next;
                    return result;
                });
            add("gear_table",
                "Adds the gear data table (ISO 1340) of the gear shown on a sheet: module, teeth, pressure angle, helix, "
                "shift, diameters, span over k teeth, accuracy, mate and centre distance, shaft. Its values are linked to the "
                "part's properties, so it follows the part. Placed in the sheet's upper right corner unless 'at' (its lower "
                "left corner, mm). Returns its id. Undoable.",
                objectSchema({{"sheet", {{"type", "integer"}}}, {"at", {{"type", "array"}}}}, {}),
                [this](const json& args) {
                    core::Drawing drawing = requireDrawingDocument();
                    core::Sheet& sheet = drawing.sheets[sheetIndex(args, drawing)];
                    if (sheet.views.empty()) {
                        throw ToolError("The sheet has no view; place a view of the gear first.");
                    }
                    const auto size = sheet.size();
                    auto table = core::gear::tableOf(drawingBuilder.modelProperties(drawing.viewSource(sheet.views.front())),
                                                     size[0], size[1]);
                    if (!table) {
                        throw ToolError("The part on the sheet is not a gear made by the gear tool or the Gear Designer.");
                    }
                    if (args.contains("at")) {
                        json only = {{"at", args["at"]}};
                        applyTableArgs(*table, only);
                    }
                    int next = 1;
                    for (const core::Sheet& each : drawing.sheets) {
                        for (const core::DrawingTable& other : each.tables) {
                            next = std::max(next, other.id + 1);
                        }
                    }
                    table->id = next;
                    sheet.tables.push_back(std::move(*table));
                    json result = commitDrawing(std::move(drawing), "Gear table");
                    result["added"] = next;
                    return result;
                });
            add("set_table",
                "Changes a table of one's own ('id'): its 'cells', 'at', 'widths', 'header' or 'row_height'; or one cell "
                "with 'row', 'column' (from 0) and 'text'. Undoable.",
                objectSchema({{"id", {{"type", "integer"}}},
                              {"cells", {{"type", "array"}}},
                              {"at", {{"type", "array"}}},
                              {"widths", {{"type", "array"}}},
                              {"header", {{"type", "boolean"}}},
                              {"row_height", {{"type", "number"}}},
                              {"row", {{"type", "integer"}}},
                              {"column", {{"type", "integer"}}},
                              {"text", {{"type", "string"}}}},
                             {"id"}),
                [this](const json& args) {
                    core::Drawing drawing = requireDrawingDocument();
                    core::DrawingTable* table = findTable(drawing, args["id"].get<int>());
                    applyTableArgs(*table, args);
                    if (args.contains("row") && args.contains("column") && args.contains("text")) {
                        const int r = args["row"].get<int>(), c = args["column"].get<int>();
                        if (r < 0 || c < 0 || r > 200 || c > 50) {
                            throw ParamError("'row' and 'column' count from 0");
                        }
                        if (table->cells.size() <= static_cast<std::size_t>(r)) table->cells.resize(static_cast<std::size_t>(r) + 1);
                        auto& cells = table->cells[static_cast<std::size_t>(r)];
                        if (cells.size() <= static_cast<std::size_t>(c)) cells.resize(static_cast<std::size_t>(c) + 1);
                        cells[static_cast<std::size_t>(c)] = args["text"].get<std::string>();
                    }
                    return commitDrawing(std::move(drawing), "Change table");
                });
            add("remove_table", "Removes a table of one's own by its 'id'. Undoable.",
                objectSchema({{"id", {{"type", "integer"}}}}, {"id"}), [this](const json& args) {
                    core::Drawing drawing = requireDrawingDocument();
                    const int id = args["id"].get<int>();
                    findTable(drawing, id);
                    for (core::Sheet& sheet : drawing.sheets) {
                        std::erase_if(sheet.tables, [id](const core::DrawingTable& t) { return t.id == id; });
                    }
                    return commitDrawing(std::move(drawing), "Remove table");
                });
            add("crop_view",
                "Crops a view: only what lies inside the closed 'outline' (three or more points, in the view's plane "
                "unless 'paper') is drawn; the view keeps its place. 'remove' shows it whole again. Undoable.",
                objectSchema({{"view", {{"type", "integer"}}},
                              {"outline", {{"type", "array"}}},
                              {"paper", {{"type", "boolean"}}},
                              {"remove", {{"type", "boolean"}}}},
                             {"view"}),
                [this](const json& args) {
                    core::Drawing drawing = requireDrawingDocument();
                    const core::ViewId viewId = args["view"].get<int>();
                    core::DrawingView* view = drawing.findView(viewId);
                    if (view == nullptr) {
                        throw ParamError("there is no view " + std::to_string(viewId));
                    }
                    if (args.value("remove", false)) {
                        view->crop.clear();
                        return commitDrawing(std::move(drawing), "Crop view");
                    }
                    if (!args.contains("outline") || !args["outline"].is_array() || args["outline"].size() < 3) {
                        throw ParamError("'outline' takes three points or more");
                    }
                    const geom::ViewFrame frame = viewFrame(drawing, viewId);
                    const bool paper = args.value("paper", false);
                    std::vector<core::Point2> outline;
                    for (const json& p : args["outline"]) {
                        outline.push_back(annotationPoint(p, frame, paper, "outline"));
                    }
                    view->crop = std::move(outline);
                    return commitDrawing(std::move(drawing), "Crop view");
                });
            add("add_broken_out",
                "Adds a broken-out (partial) section to a model view (ISO 128-44): what lies inside the closed 'outline' "
                "(three or more points, in the view's plane unless 'paper') is cut away from the model's front down to "
                "'depth' mm behind it; the faces cut are hatched and the outline is drawn thin where it crosses the part. "
                "Undoable.",
                objectSchema({{"view", {{"type", "integer"}}},
                              {"outline", {{"type", "array"}}},
                              {"depth", {{"type", "number"}}},
                              {"paper", {{"type", "boolean"}}}},
                             {"view", "outline", "depth"}),
                [this](const json& args) {
                    core::Drawing drawing = requireDrawingDocument();
                    const core::ViewId viewId = args["view"].get<int>();
                    core::DrawingView* view = drawing.findView(viewId);
                    if (view == nullptr) {
                        throw ParamError("there is no view " + std::to_string(viewId));
                    }
                    if (view->kind != core::ViewKind::Model && view->kind != core::ViewKind::Auxiliary) {
                        throw ParamError("a broken-out section goes on a model view");
                    }
                    const geom::ViewFrame frame = viewFrame(drawing, viewId);
                    const bool paper = args.value("paper", false);
                    core::BrokenOut cut;
                    cut.depth = args["depth"].get<double>();
                    if (!(cut.depth > 0.0)) {
                        throw ParamError("'depth' is more than 0");
                    }
                    if (!args["outline"].is_array() || args["outline"].size() < 3) {
                        throw ParamError("'outline' takes three points or more");
                    }
                    for (const json& p : args["outline"]) {
                        cut.outline.push_back(annotationPoint(p, frame, paper, "outline"));
                    }
                    view->brokenOuts.push_back(std::move(cut));
                    json answer = commitDrawing(std::move(drawing), "Broken-out section");
                    answer["added"] = view->brokenOuts.size();
                    return answer;
                });
            add("remove_broken_out", "Takes a broken-out section off a view: 'index' from 1 (the last when not given). Undoable.",
                objectSchema({{"view", {{"type", "integer"}}}, {"index", {{"type", "integer"}}}}, {"view"}),
                [this](const json& args) {
                    core::Drawing drawing = requireDrawingDocument();
                    core::DrawingView* view = drawing.findView(args["view"].get<int>());
                    if (view == nullptr || view->brokenOuts.empty()) {
                        throw ParamError("the view has no broken-out section");
                    }
                    const int index = args.value("index", static_cast<int>(view->brokenOuts.size()));
                    if (index < 1 || index > static_cast<int>(view->brokenOuts.size())) {
                        throw ParamError("'index' is from 1 to " + std::to_string(view->brokenOuts.size()));
                    }
                    view->brokenOuts.erase(view->brokenOuts.begin() + (index - 1));
                    return commitDrawing(std::move(drawing), "Remove broken-out section");
                });
            add("add_hole_callout",
                "Writes the callout of a hole seen end on in a view, from the model: its size and depth (none when "
                "through; ASME writes THRU), thread (M10 ↧15, from its cosmetic thread), counterbore (⌴⌀14 ↧8) or "
                "countersink (⌵⌀16 × 90°) and how many holes alike the view shows (4× ...), as a note whose leader's "
                "arrow is on the hole's circle. 'at' is in the hole (its middle or anywhere inside), 'place' where the "
                "note goes. Undoable.",
                objectSchema({{"view", {{"type", "integer"}}},
                              {"at", {{"type", "array"}}},
                              {"place", {{"type", "array"}}},
                              {"paper", {{"type", "boolean"}, {"description", "points in mm on the sheet"}}}},
                             {"view", "at", "place"}),
                [this](const json& args) {
                    core::Drawing drawing = requireDrawingDocument();
                    const core::ViewId viewId = args["view"].get<int>();
                    const auto sheet = drawing.sheetOf(viewId);
                    if (!sheet) {
                        throw ParamError("there is no view " + std::to_string(viewId));
                    }
                    const geom::ViewFrame frame = viewFrame(drawing, viewId);
                    const bool paper = args.value("paper", false);
                    const core::Point2 at = annotationPoint(args["at"], frame, paper, "at");
                    const core::Point2 place = annotationPoint(args["place"], frame, paper, "place");
                    auto note = drawingBuilder.holeCalloutNote(drawing, viewId, {at.x, at.y}, place);
                    if (!note) {
                        throw ToolError("there is no hole seen end on there");
                    }
                    note->id = drawing.nextAnnotationId++;
                    const core::AnnotationId id = note->id;
                    const std::string text = note->text;
                    drawing.sheets[*sheet].annotations.push_back(*note);
                    json answer = commitDrawing(std::move(drawing), "Hole callout");
                    answer["added"] = id;
                    answer["text"] = text;
                    return answer;
                });
            add("auto_balloons",
                "Puts a balloon on every part of an assembly's view that has none there yet: its number in the "
                "parts list, the leader on an edge of that part the view shows, the balloons in rows and columns "
                "round the view in the order of their leaders. Undoable.",
                objectSchema({{"view", {{"type", "integer"}}}}, {"view"}), [this](const json& args) {
                    core::Drawing drawing = requireDrawingDocument();
                    const core::ViewId viewId = args["view"].get<int>();
                    const auto sheet = drawing.sheetOf(viewId);
                    if (!sheet) {
                        throw ParamError("there is no view " + std::to_string(viewId));
                    }
                    const auto balloons = drawingBuilder.autoBalloons(drawing, viewId);
                    if (balloons.empty()) {
                        throw ToolError("no part of an assembly is left without a balloon in that view");
                    }
                    json added = json::array();
                    for (core::Annotation balloon : balloons) {
                        balloon.id = drawing.nextAnnotationId++;
                        added.push_back(balloon.id);
                        drawing.sheets[*sheet].annotations.push_back(balloon);
                    }
                    json answer = commitDrawing(std::move(drawing), "Auto balloons");
                    answer["added"] = added;
                    return answer;
                });
            add("auto_ordinate",
                "Ordinate dimensions for a whole view: from its lower left corner the middles of its holes and its far "
                "edge, along x under the view and along y left of it (values too close moved apart). Undoable.",
                objectSchema({{"view", {{"type", "integer"}}}}, {"view"}), [this](const json& args) {
                    core::Drawing drawing = requireDrawingDocument();
                    const core::ViewId viewId = args["view"].get<int>();
                    const core::DrawingView* view = drawing.findView(viewId);
                    if (view == nullptr) {
                        throw ParamError("there is no view " + std::to_string(viewId));
                    }
                    const geom::ProjectedView* seen = drawingBuilder.viewProjection(drawing, *view);
                    if (seen == nullptr) {
                        throw ToolError("the view shows nothing");
                    }
                    const auto sheet = *drawing.sheetOf(viewId);
                    const auto made = geom::autoOrdinates(*seen, viewFrame(drawing, viewId), viewId, drawing.sheets[sheet].annotations);
                    if (made.empty()) {
                        throw ToolError("the view has ordinate dimensions already, or nothing to dimension");
                    }
                    json added = json::array();
                    for (core::Annotation annotation : made) {
                        annotation.id = drawing.nextAnnotationId++;
                        added.push_back(annotation.id);
                        drawing.sheets[sheet].annotations.push_back(annotation);
                    }
                    json answer = commitDrawing(std::move(drawing), "Auto ordinate");
                    answer["added"] = added;
                    return answer;
                });
            add("model_dimensions",
                "Brings the dimensions a part was modelled with into a view (or every view of the sheet with 'all'): the "
                "driving dimensions of its sketches seen square on - lengths, distances, diameters, radii, angles, where "
                "they were put in the sketch - and the depths of extrusions and cuts seen from the side. Those already "
                "there are left out. Undoable.",
                objectSchema({{"view", {{"type", "integer"}}}, {"all", {{"type", "boolean"}}}}, {"view"}), [this](const json& args) {
                    core::Drawing drawing = requireDrawingDocument();
                    const core::ViewId viewId = args["view"].get<int>();
                    const auto sheet = drawing.sheetOf(viewId);
                    if (!sheet) {
                        throw ParamError("there is no view " + std::to_string(viewId));
                    }
                    std::vector<core::ViewId> views{viewId};
                    if (args.value("all", false)) {
                        views.clear();
                        for (const core::DrawingView& view : drawing.sheets[*sheet].views) {
                            views.push_back(view.id);
                        }
                    }
                    json added = json::array();
                    for (const core::ViewId id : views) {
                        for (core::Annotation annotation : drawingBuilder.modelDimensions(drawing, id)) {
                            annotation.id = drawing.nextAnnotationId++;
                            added.push_back(annotation.id);
                            drawing.sheets[*sheet].annotations.push_back(annotation);
                        }
                    }
                    if (added.empty()) {
                        throw ToolError("no dimensions of the model to bring in: an assembly, no sketch seen square on, or all there already");
                    }
                    json answer = commitDrawing(std::move(drawing), "Model dimensions");
                    answer["added"] = added;
                    return answer;
                });
            add("check_drawing",
                "Checks a sheet ('sheet', the first when not given) after its models changed: the dimensions whose points "
                "no longer lie on the edges of their view (or whose circle is gone), each with whether it can be put back "
                "on the nearest geometry ('reattachable'), how far its points would move and its value now and then.",
                objectSchema({{"sheet", {{"type", "integer"}}}}, {}), [this](const json& args) {
                    const core::Drawing& drawing = requireDrawingDocument();
                    const std::size_t sheet = sheetIndex(args, drawing);
                    const core::DrawingStandard standard = drawing.sheets[sheet].numbers();
                    json lost = json::array();
                    for (const geom::LostAnnotation& each : drawingBuilder.lostAnnotations(drawing, sheet)) {
                        const core::Annotation* annotation = drawing.findAnnotation(each.id);
                        json item = {{"id", each.id},
                                     {"view", each.view},
                                     {"kind", core::toString(annotation->kind)},
                                     {"points", each.points},
                                     {"text", core::dimensionText(*annotation, standard)},
                                     {"reattachable", each.reattached.has_value()}};
                        if (each.reattached) {
                            item["moved"] = each.moved;
                            item["textAfter"] = core::dimensionText(*each.reattached, standard);
                        }
                        lost.push_back(std::move(item));
                    }
                    return json{{"lost", std::move(lost)}};
                });
            add("reattach_annotations",
                "Puts the dimensions check_drawing finds lost back on the nearest geometry of their view (only 'ids' when "
                "given); with 'remove_rest' those that cannot be put back are removed. Undoable.",
                objectSchema({{"sheet", {{"type", "integer"}}}, {"ids", {{"type", "array"}}}, {"remove_rest", {{"type", "boolean"}}}}, {}),
                [this](const json& args) {
                    core::Drawing drawing = requireDrawingDocument();
                    const std::size_t sheet = sheetIndex(args, drawing);
                    std::set<core::AnnotationId> only;
                    if (args.contains("ids")) {
                        for (const json& id : args["ids"]) only.insert(id.get<int>());
                    }
                    json reattached = json::array(), removed = json::array();
                    for (const geom::LostAnnotation& each : drawingBuilder.lostAnnotations(drawing, sheet)) {
                        if (!only.empty() && only.count(each.id) == 0) {
                            continue;
                        }
                        if (each.reattached) {
                            *drawing.findAnnotation(each.id) = *each.reattached;
                            reattached.push_back(each.id);
                        } else if (args.value("remove_rest", false)) {
                            auto& list = drawing.sheets[sheet].annotations;
                            std::erase_if(list, [&](const core::Annotation& a) { return a.id == each.id; });
                            removed.push_back(each.id);
                        }
                    }
                    if (reattached.empty() && removed.empty()) {
                        throw ToolError("no lost dimensions to put back");
                    }
                    json answer = commitDrawing(std::move(drawing), "Reattach dimensions");
                    answer["reattached"] = reattached;
                    answer["removed"] = removed;
                    return answer;
                });
            add("auto_dimension",
                "Dimensions a view by itself: its overall width and height and the diameter of each different hole "
                "(\"4× ⌀10\" for four alike). Undoable.",
                objectSchema({{"view", {{"type", "integer"}}}}, {"view"}), [this](const json& args) {
                    core::Drawing drawing = requireDrawingDocument();
                    const core::ViewId viewId = args["view"].get<int>();
                    const core::DrawingView* view = drawing.findView(viewId);
                    if (view == nullptr) {
                        throw ParamError("there is no view " + std::to_string(viewId));
                    }
                    const geom::ProjectedView* seen = drawingBuilder.viewProjection(drawing, *view);
                    if (seen == nullptr) {
                        throw ToolError("the view shows nothing");
                    }
                    const auto sheet = *drawing.sheetOf(viewId);
                    json added = json::array();
                    for (core::Annotation annotation : geom::autoDimensions(*seen, viewFrame(drawing, viewId), viewId, drawing.sheets[sheet].annotations)) {
                        annotation.id = drawing.nextAnnotationId++;
                        added.push_back(annotation.id);
                        drawing.sheets[sheet].annotations.push_back(annotation);
                    }
                    json answer = commitDrawing(std::move(drawing), "Auto dimension");
                    answer["added"] = added;
                    return answer;
                });
        }
        add("nest_parts",
            "Nests the flat sheets of sheet-metal parts on stock sheets for a laser, plasma or water jet: true shapes, "
            "turned as allowed, 'gap' between parts and 'margin' to the edge, small parts in the holes of big ones, as "
            "few sheets as can be with the last one used from its left end. Writes one DXF a sheet (outlines on CUT, "
            "bend lines on BEND, the stock on SHEET, names on LABEL) as <output>_1.dxf, ... and with 'report' a PDF "
            "of every sheet. Answers how much of each sheet is used, the cut length and the pierces.",
            objectSchema({{"parts", {{"type", "array"}, {"description", "[{path, quantity, rotate (true), mirror (false), name}]"}}},
                          {"sheets", {{"type", "array"}, {"description", "[{width, height, count (0: as many as needed), name}]; 3000 x 1500 by default"}}},
                          {"gap", {{"type", "number"}, {"description", "mm between parts; 5 by default"}}},
                          {"margin", {{"type", "number"}, {"description", "mm to the sheet's edge; 10 by default"}}},
                          {"turns", {{"type", "integer"}, {"description", "1 as drawn, 2 also upside down, 4 every quarter turn (default), 8, 24, 72"}}},
                          {"seconds", {{"type", "number"}, {"description", "time to look for a better order; 2 by default"}}},
                          {"output", {{"type", "string"}, {"description", "path the DXF files are named from, without .dxf"}}},
                          {"report", {{"type", "string"}, {"description", "a .pdf to draw the sheets into"}}},
                          {"labels", {{"type", "boolean"}, {"description", "part names in the DXF; true by default"}}}},
                         {"parts"}),
            [this](const json& args) {
                if (!args["parts"].is_array() || args["parts"].empty()) {
                    throw ParamError("'parts' is a list of {path, quantity}");
                }
                std::vector<core::NestPart> parts;
                json warnings = json::array();
                double thickness = 0.0;
                std::string material;
                for (const json& entry : args["parts"]) {
                    if (!entry.is_object() || !entry.contains("path") || !entry["path"].is_string()) {
                        throw ParamError("each part has a 'path'");
                    }
                    const std::string path = entry["path"].get<std::string>();
                    Document loaded;
                    std::string error;
                    if (!io::load(path, loaded, error)) {
                        throw ToolError("cannot read " + path + ": " + error);
                    }
                    std::string name = entry.value("name", std::string());
                    if (name.empty()) {
                        const std::filesystem::path file(std::u8string(path.begin(), path.end()));
                        const std::u8string stem = file.stem().u8string();
                        name = std::string(stem.begin(), stem.end());
                    }
                    geom::NestSource source = geom::nestSourceOf(*kernel, loaded, name);
                    if (!source.error.empty()) {
                        throw ToolError(name + ": " + source.error);
                    }
                    source.part.quantity = std::max(0, entry.value("quantity", 1));
                    source.part.rotate = entry.value("rotate", true);
                    source.part.mirror = entry.value("mirror", false);
                    if (source.thickness > 0.0) {
                        if (thickness > 0.0 && std::abs(source.thickness - thickness) > 1e-6) {
                            warnings.push_back(name + " is " + std::to_string(source.thickness) + " mm thick, the first part " +
                                               std::to_string(thickness) + " mm: one stock sheet cannot have both");
                        }
                        thickness = thickness > 0.0 ? thickness : source.thickness;
                    }
                    if (!source.material.empty()) {
                        if (!material.empty() && source.material != material) {
                            warnings.push_back(name + " is of " + source.material + ", the first part of " + material);
                        }
                        material = material.empty() ? source.material : material;
                    }
                    parts.push_back(std::move(source.part));
                }
                std::vector<core::NestStock> stock;
                for (const json& entry : args.value("sheets", json::array())) {
                    core::NestStock kind;
                    kind.width = entry.value("width", 3000.0);
                    kind.height = entry.value("height", 1500.0);
                    kind.count = std::max(0, entry.value("count", 0));
                    kind.name = entry.value("name", std::to_string(static_cast<int>(kind.width)) + " x " +
                                                        std::to_string(static_cast<int>(kind.height)));
                    if (!(kind.width > 0.0) || !(kind.height > 0.0)) {
                        throw ParamError("a sheet has a width and a height");
                    }
                    stock.push_back(kind);
                }
                if (stock.empty()) {
                    stock.push_back({"3000 x 1500", 3000.0, 1500.0, 0});
                }
                core::NestSettings settings;
                settings.gap = std::max(0.0, args.value("gap", settings.gap));
                settings.margin = std::max(0.0, args.value("margin", settings.margin));
                settings.turns = std::clamp(args.value("turns", settings.turns), 1, 360);
                settings.seconds = std::clamp(args.value("seconds", settings.seconds), 0.0, 120.0);
                const core::NestResult result = core::nest(parts, stock, settings);
                json sheets = json::array();
                const std::string output = args.value("output", std::string());
                std::vector<geom::SheetPicture> pictures;
                for (std::size_t i = 0; i < result.sheets.size(); ++i) {
                    const core::NestedSheet& sheet = result.sheets[i];
                    json item = {{"sheet", i + 1},
                                 {"stock", stock[sheet.stock].name},
                                 {"size", {stock[sheet.stock].width, stock[sheet.stock].height}},
                                 {"parts", sheet.placements.size()},
                                 {"utilisation", sheet.utilisation},
                                 {"usedLength", sheet.usedLength},
                                 {"utilisationOfUsed", sheet.usedLength > 0.0 ? sheet.partArea / (sheet.usedLength * stock[sheet.stock].height) : 0.0},
                                 {"remnant", {stock[sheet.stock].width - sheet.usedLength, stock[sheet.stock].height}}};
                    if (!output.empty()) {
                        const std::string path = output + "_" + std::to_string(i + 1) + ".dxf";
                        std::ofstream file(std::filesystem::path(std::u8string(path.begin(), path.end())), std::ios::binary);
                        file << io::nestedDxfText(parts, sheet, stock[sheet.stock], args.value("labels", true));
                        if (!file) {
                            throw ToolError("cannot write " + path);
                        }
                        item["file"] = path;
                    }
                    char caption[160];
                    std::snprintf(caption, sizeof caption, "%zu / %zu   %s   %zu parts   %.1f %%", i + 1, result.sheets.size(),
                                  stock[sheet.stock].name.c_str(), sheet.placements.size(), sheet.utilisation * 100.0);
                    pictures.push_back(geom::nestedSheetPicture(parts, result, i, stock, caption));
                    sheets.push_back(std::move(item));
                }
                json answer = {{"sheets", sheets},
                               {"utilisation", result.utilisation},
                               {"cutLength", result.cutLength},
                               {"pierces", result.pierces},
                               {"warnings", warnings}};
                if (thickness > 0.0) answer["thickness"] = thickness;
                if (!material.empty()) answer["material"] = material;
                json left = json::object();
                for (const std::size_t part : result.unplaced) {
                    left[parts[part].name] = left.value(parts[part].name, 0) + 1;
                }
                answer["unplaced"] = left;
                if (args.contains("report") && !pictures.empty()) {
                    std::string error;
                    if (!geom::writeDrawing(pictures, args["report"].get<std::string>(), error)) {
                        throw ToolError("cannot write the report: " + error);
                    }
                    answer["report"] = args["report"];
                }
                return answer;
            });
        add("export_drawing",
            "Writes the open drawing: .pdf (every sheet, one page each, or the one given), .dxf, .dwg or .svg (one sheet, "
            "the first unless given). Vector files at the sheet's real size in mm. DWG goes through a converter: "
            "'dwg_converter', else CTRL3D_DWG_CONVERTER, the ODA File Converter or LibreDWG's dxf2dwg when installed.",
            objectSchema({{"path", {{"type", "string"}}}, {"sheet", {{"type", "integer"}}}, {"dwg_converter", {{"type", "string"}}}}, {"path"}),
            [this](const json& args) {
                const core::Drawing& drawing = requireDrawingDocument();
                if (!args["path"].is_string() || args["path"].get<std::string>().empty()) {
                    throw ParamError("'path' must be a non-empty string");
                }
                std::vector<geom::SheetPicture> pictures;
                json warnings = json::array();
                if (args.contains("sheet")) {
                    pictures.push_back(drawingBuilder.draw(drawing, sheetIndex(args, drawing)));
                } else {
                    for (std::size_t i = 0; i < drawing.sheets.size(); ++i) {
                        pictures.push_back(drawingBuilder.draw(drawing, i));
                    }
                }
                for (const auto& picture : pictures) {
                    for (const std::string& warning : picture.warnings) {
                        warnings.push_back(warning);
                    }
                }
                std::string error;
                const std::string path = args["path"].get<std::string>();
                const std::string converter = args.value("dwg_converter", std::string());
                const bool dwg = path.size() > 4 && (path.substr(path.size() - 4) == ".dwg" || path.substr(path.size() - 4) == ".DWG");
                if (dwg && !pictures.empty() ? !geom::writeDwg(pictures.front(), path, error, converter)
                                             : !geom::writeDrawing(pictures, path, error)) {
                    throw ToolError("Writing the drawing failed: " + error);
                }
                return json{{"path", path}, {"sheets", pictures.size()}, {"warnings", warnings}};
            });
    }

    void addRender() {
        add("render",
            "Renders a photorealistic picture of the body (or the assembly) as a PNG file: path "
            "tracing with studio lights, soft shadows, reflections and the look of the part's "
            "material, seen from the front, right and above. 'samples' per pixel (64 by default; "
            "more is cleaner and slower), 'width' and 'height' in pixels (1280 x 720 by default), "
            "'floor' (default true) puts a floor under the model, 'perspective' (default true). 'lighting': studio, daylight (the sun and a blue sky), "
            "overcast (even, hardly a shadow) or dramatic (one lamp from the side); 'brightness' of it (1), 'light_turn' in degrees about the model, 'light_height' of the main lamp or "
            "the sun in degrees over the floor, 'softness' of its shadows (1). 'background': studio (a light wall and a grey floor), sky, none (a see-through PNG with only the shadow), "
            "a colour '#RRGGBB', or two '#RRGGBB #RRGGBB' from top to bottom. Glass, acrylic and polycarbonate are clear and bend the light.",
            objectSchema({{"path", {{"type", "string"}, {"description", "Output PNG file path"}}},
                          {"width", {{"type", "integer"}}},
                          {"height", {{"type", "integer"}}},
                          {"samples", {{"type", "integer"}}},
                          {"floor", {{"type", "boolean"}}},
                          {"perspective", {{"type", "boolean"}}},
                          {"lighting", {{"type", "string"}, {"enum", {"studio", "daylight", "overcast", "dramatic"}}}},
                          {"brightness", {{"type", "number"}}},
                          {"light_turn", {{"type", "number"}}},
                          {"light_height", {{"type", "number"}}},
                          {"softness", {{"type", "number"}}},
                          {"background", {{"type", "string"}}},
                          {"smooth", {{"type", "boolean"},
                                      {"description", "Smooth the grain of few samples away (default true)"}}}},
                         {"path"}),
            [this](const json& args) {
                if (!args.contains("path") || !args["path"].is_string() ||
                    args["path"].get<std::string>().empty()) {
                    throw ParamError("'path' must be a non-empty string");
                }
                const auto whole = [&](const char* key, int fallback, int low, int high) {
                    if (!args.contains(key)) {
                        return fallback;
                    }
                    if (!args[key].is_number_integer() || args[key].get<int>() < low ||
                        args[key].get<int>() > high) {
                        throw ParamError(std::string("'") + key + "' must be a whole number from " +
                                         std::to_string(low) + " to " + std::to_string(high));
                    }
                    return args[key].get<int>();
                };
                view::RenderOptions options;
                options.width = whole("width", 1280, 16, 8192);
                options.height = whole("height", 720, 16, 8192);
                const int samples = whole("samples", 64, 1, 4096);
                options.floor = !args.contains("floor") || !args["floor"].is_boolean() || args["floor"].get<bool>();
                options.perspective = !args.contains("perspective") || !args["perspective"].is_boolean() ||
                                      args["perspective"].get<bool>();
                const auto amount = [&](const char* key, float fallback, double low, double high) {
                    if (!args.contains(key)) return fallback;
                    if (!args[key].is_number() || args[key].get<double>() < low || args[key].get<double>() > high) {
                        throw ParamError(std::string("'") + key + "' must be a number from " + std::to_string(low) + " to " + std::to_string(high));
                    }
                    return args[key].get<float>();
                };
                options.brightness = amount("brightness", 1.0f, 0.05, 20.0);
                options.lampTurn = amount("light_turn", 0.0f, -360.0, 360.0);
                options.lampHeight = amount("light_height", 0.0f, 0.0, 90.0);
                options.softness = amount("softness", 1.0f, 0.1, 10.0);
                if (args.contains("lighting")) {
                    const std::string wanted = args["lighting"].is_string() ? args["lighting"].get<std::string>() : std::string();
                    if (wanted == "daylight") options.lighting = view::Lighting::Daylight;
                    else if (wanted == "overcast") options.lighting = view::Lighting::Overcast;
                    else if (wanted == "dramatic") options.lighting = view::Lighting::Dramatic;
                    else if (wanted != "studio") throw ParamError("'lighting' must be studio, daylight, overcast or dramatic");
                }
                if (args.contains("background")) {
                    const std::string wanted = args["background"].is_string() ? args["background"].get<std::string>() : std::string();
                    const auto colour = [&](std::size_t at) -> std::optional<std::uint32_t> {
                        if (wanted.size() < at + 7 || wanted[at] != '#' || wanted.find_first_not_of("0123456789abcdefABCDEF", at + 1) < at + 7) return std::nullopt;
                        return 0xFF000000u | static_cast<std::uint32_t>(std::stoul(wanted.substr(at + 1, 6), nullptr, 16));
                    };
                    const auto first = colour(0), second = colour(8);
                    if (wanted == "sky") options.backdrop = view::Backdrop::Sky;
                    else if (wanted == "none") options.backdrop = view::Backdrop::None;
                    else if (first && wanted.size() == 7) options.backdrop = view::Backdrop::Plain, options.backdropTop = *first;
                    else if (first && second && wanted.size() == 15) options.backdrop = view::Backdrop::Gradient, options.backdropTop = *first, options.backdropBottom = *second;
                    else if (wanted != "studio") throw ParamError("'background' must be studio, sky, none, '#RRGGBB' or '#RRGGBB #RRGGBB'");
                }
                const std::string path = args["path"].get<std::string>();
                geom::Mesh mesh;
                if (document.type() == DocumentType::Assembly) {
                    mesh = assemblyBuilder.build(document, geom::printQuality()).mesh;
                } else {
                    modelJson();  // brings the body up to date with the tree
                    if (!shape.isNull()) {
                        mesh = kernel->tessellate(shape, geom::printQuality());
                    }
                }
                if (mesh.empty()) {
                    throw ToolError("There is no body to render. Build one first.");
                }
                view::PathTracer tracer(mesh, view::surfaceOf(document.appearance()),
                                        view::isometricCamera(mesh, options.width, options.height), options);
                for (int i = 0; i < samples; ++i) {
                    tracer.renderPass();
                }
                const bool smooth = !args.contains("smooth") || !args["smooth"].is_boolean() || args["smooth"].get<bool>();
                if (!view::writePng(smooth ? tracer.smoothImage() : tracer.image(), options.width, options.height,
                                    path, options.backdrop == view::Backdrop::None)) {
                    throw ToolError("Writing the PNG file failed: " + path);
                }
                return json{{"path", path}, {"width", options.width}, {"height", options.height},
                            {"samples", samples}};
            });
    }

    json toolsList() const {
        json list = json::array();
        for (const std::string& name : toolOrder) {
            const Tool& tool = tools.at(name);
            list.push_back({{"name", name},
                            {"description", tool.description},
                            {"inputSchema", tool.inputSchema}});
        }
        return {{"tools", std::move(list)}};
    }

    // Returns the tool result object. ParamError escapes to the caller.
    json callTool(const json& params) {
        if (!params.is_object() || !params.contains("name") || !params["name"].is_string()) {
            throw ParamError("'name' is required");
        }
        const auto it = tools.find(params["name"].get<std::string>());
        if (it == tools.end()) {
            throw ParamError("Unknown tool '" + params["name"].get<std::string>() + "'");
        }
        json args = params.contains("arguments") ? params["arguments"] : json::object();
        if (args.is_null()) {
            args = json::object();
        }
        if (!args.is_object()) {
            throw ParamError("'arguments' must be an object");
        }
        try {
            const json result = it->second.call(args);
            return {{"content", {{{"type", "text"}, {"text", result.dump()}}}},
                    {"structuredContent", result},
                    {"isError", false}};
        } catch (const ToolError& error) {
            return {{"content", {{{"type", "text"}, {"text", error.what()}}}}, {"isError", true}};
        }
    }

    json initialize(const json& params) const {
        std::string version(kProtocolVersions.front());
        if (params.is_object() && params.contains("protocolVersion") &&
            params["protocolVersion"].is_string()) {
            const std::string requested = params["protocolVersion"].get<std::string>();
            if (std::find(kProtocolVersions.begin(), kProtocolVersions.end(), requested) !=
                kProtocolVersions.end()) {
                version = requested;
            }
        }
        return {{"protocolVersion", version},
                {"capabilities", {{"tools", {{"listChanged", false}}}}},
                {"serverInfo", {{"name", "ctrl3d"}, {"version", CTRL3D_VERSION}}},
                {"instructions",
                 "ctrl3CAD is a mechanical CAD program. Lengths are in millimetres. Call "
                 "get_document first to see the feature tree. Edits are undoable."}};
    }
};

namespace {

json errorResponse(const json& id, int code, const std::string& message) {
    return {{"jsonrpc", "2.0"}, {"id", id}, {"error", {{"code", code}, {"message", message}}}};
}

}  // namespace

Server::Server() : m_impl(std::make_unique<Impl>()) {}
Server::~Server() = default;

std::string Server::handleMessage(const std::string& message) {
    const json request = json::parse(message, nullptr, false);
    if (request.is_discarded()) {
        return errorResponse(nullptr, kParseError, "Parse error").dump();
    }
    if (!request.is_object() || request.value("jsonrpc", "") != "2.0" ||
        !request.contains("method") || !request["method"].is_string()) {
        const json id = request.is_object() && request.contains("id") ? request["id"] : json();
        return errorResponse(id, kInvalidRequest, "Invalid request").dump();
    }

    const std::string method = request["method"].get<std::string>();
    const bool isNotification = !request.contains("id");
    const json id = isNotification ? json() : request["id"];
    const json params = request.contains("params") ? request["params"] : json::object();

    if (isNotification) {
        return {};  // notifications/initialized, notifications/cancelled, ...
    }

    try {
        json result;
        if (method == "initialize") {
            result = m_impl->initialize(params);
        } else if (method == "ping") {
            result = json::object();
        } else if (method == "tools/list") {
            result = m_impl->toolsList();
        } else if (method == "tools/call") {
            result = m_impl->callTool(params);
        } else {
            return errorResponse(id, kMethodNotFound, "Method not found: " + method).dump();
        }
        return json{{"jsonrpc", "2.0"}, {"id", id}, {"result", std::move(result)}}.dump();
    } catch (const ParamError& error) {
        return errorResponse(id, kInvalidParams, error.what()).dump();
    } catch (const json::exception& error) {
        return errorResponse(id, kInvalidParams, error.what()).dump();
    }
}

void Server::run(std::istream& in, std::ostream& out) {
    std::string line;
    while (std::getline(in, line)) {
        if (!line.empty() && line.back() == '\r') {
            line.pop_back();
        }
        if (line.empty()) {
            continue;
        }
        const std::string response = handleMessage(line);
        if (!response.empty()) {
            out << response << '\n' << std::flush;
        }
    }
}

}  // namespace ctrl3d::mcp
