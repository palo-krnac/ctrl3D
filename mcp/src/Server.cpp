#include "ctrl3d/mcp/Server.h"

#include <algorithm>
#include <array>
#include <functional>
#include <istream>
#include <map>
#include <ostream>
#include <stdexcept>
#include <string_view>
#include <vector>

#include <nlohmann/json.hpp>

#include "ctrl3d/core/Document.h"
#include "ctrl3d/core/History.h"
#include "ctrl3d/geom/Kernel.h"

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

json objectSchema(json properties = json::object(), json required = json::array()) {
    return {{"type", "object"},
            {"properties", std::move(properties)},
            {"required", std::move(required)},
            {"additionalProperties", false}};
}

FeatureId requireId(const json& args) {
    if (!args.contains("id") || !args["id"].is_number_unsigned()) {
        throw ParamError("'id' must be a feature id (positive integer)");
    }
    return args["id"].get<FeatureId>();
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
    core::History history;
    std::unique_ptr<geom::Kernel> kernel = geom::createKernel();
    geom::Shape shape;
    std::map<std::string, Tool> tools;
    std::vector<std::string> toolOrder;

    Impl() { registerTools(); }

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
        return {{"id", feature.id},
                {"type", std::string(core::toString(feature.type))},
                {"name", feature.name},
                {"suppressed", feature.suppressed},
                {"active", document.isActive(feature.id)},
                {"params", std::move(params)}};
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
            objectSchema(), [this](const json&) { return documentJson(); });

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

        add("add_feature",
            "Appends a feature to the feature tree at the rollback position. Undoable. "
            "Note: features are recorded in the tree but do not build geometry yet.",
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

        add("undo", "Undoes the last change of the document.", objectSchema(),
            [this](const json&) {
                if (!history.undo(document)) {
                    throw ToolError("Nothing to undo");
                }
                return documentJson();
            });

        add("redo", "Redoes the change that was undone last.", objectSchema(),
            [this](const json&) {
                if (!history.redo(document)) {
                    throw ToolError("Nothing to redo");
                }
                return documentJson();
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
            "Writes the current shape (see make_box) to a STEP file. Needs an exact kernel.",
            objectSchema({{"path", {{"type", "string"}, {"description", "Output file path"}}}},
                         {"path"}),
            [this](const json& args) {
                if (!args.contains("path") || !args["path"].is_string() ||
                    args["path"].get<std::string>().empty()) {
                    throw ParamError("'path' must be a non-empty string");
                }
                if (shape.isNull()) {
                    throw ToolError("There is no shape to export. Call make_box first.");
                }
                if (!kernel->isExact()) {
                    throw ToolError("This build has no exact kernel (built without Open CASCADE)");
                }
                const std::string path = args["path"].get<std::string>();
                if (!kernel->exportStep(shape, path)) {
                    throw ToolError("Writing the STEP file failed: " + path);
                }
                return json{{"path", path}};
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
                 "ctrl3D is a mechanical CAD program. Lengths are in millimetres. Call "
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
