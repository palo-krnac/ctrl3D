#include "ctrl3d/io/PipeRouteFiles.h"

#include <filesystem>
#include <set>

#include "ctrl3d/io/DocumentFile.h"

namespace ctrl3d::io {

namespace piping = core::piping;

std::string partFileName(const std::string& name) {
    std::string file = name;
    for (char& c : file) {
        if (c == '/' || c == '\\' || c == ':' || c == '*' || c == '?' || c == '"' || c == '<' || c == '>' || c == '|') {
            c = '-';
        }
    }
    return file + ".ctrl3d";
}

std::vector<piping::PipeRoute> routesOf(const core::Document& assembly) {
    std::vector<piping::PipeRoute> routes;
    const std::string prefix = piping::kRouteProperty;
    for (const auto& [key, value] : assembly.properties()) {
        if (key.rfind(prefix, 0) != 0) continue;
        if (auto route = piping::routeFromText(value)) routes.push_back(std::move(*route));
    }
    return routes;
}

void withoutRoute(const core::Document& assembly, const std::string& name, std::vector<core::Component>& components,
                  std::vector<core::Mate>& mates, std::map<std::string, std::string>& properties) {
    const std::string mark = name + ": ";
    std::set<core::ComponentId> gone;
    components.clear();
    for (const core::Component& component : assembly.components()) {
        if (component.name.rfind(mark, 0) == 0) {
            gone.insert(component.id);
        } else {
            components.push_back(component);
        }
    }
    mates.clear();
    for (const core::Mate& mate : assembly.mates()) {
        if (gone.count(mate.a.component) == 0 && gone.count(mate.b.component) == 0) mates.push_back(mate);
    }
    properties = assembly.properties();
    properties.erase(piping::kRouteProperty + name);
}

namespace {

// The pieces of a plan as components named "<name>: <part>", each part saved once into 'folder'.
bool layPieces(const piping::RoutePlan& plan, const std::string& name, const std::string& folder, RouteMade& made, std::string& error) {
    std::error_code ec;
    std::filesystem::create_directories(folder, ec);
    std::map<std::string, std::string> files;  // designation -> path
    for (const piping::RoutePiece& piece : plan.pieces) {
        auto file = files.find(piece.name);
        if (file == files.end()) {
            std::string why;
            const auto part = piping::pipingPart(piece.kind, piece.choice, &why);
            if (!part) {
                error = piece.name + ": " + why;
                return false;
            }
            const std::string path = (std::filesystem::path(folder) / partFileName(part->name())).string();
            if (!save(*part, path, error)) return false;
            ++made.parts;
            file = files.emplace(piece.name, path).first;
        }
        core::Component component;
        component.name = name + ": " + piece.name;
        component.path = file->second;
        component.placement = piece.placement;
        made.components.push_back(component);
    }
    return true;
}

}  // namespace

std::vector<piping::PipeRack> racksOf(const core::Document& assembly) {
    std::vector<piping::PipeRack> racks;
    const std::string prefix = piping::kRackProperty;
    for (const auto& [key, value] : assembly.properties()) {
        if (key.rfind(prefix, 0) != 0) continue;
        if (auto rack = piping::rackFromText(value)) racks.push_back(std::move(*rack));
    }
    return racks;
}

void withoutRack(const core::Document& assembly, const std::string& name, std::vector<core::Component>& components,
                 std::vector<core::Mate>& mates, std::map<std::string, std::string>& properties) {
    withoutRoute(assembly, name, components, mates, properties);
    properties = assembly.properties();
    properties.erase(piping::kRackProperty + name);
}

std::optional<RouteMade> makeRack(const core::Document& assembly, const piping::PipeRack& rack, const std::string& folder, std::string& error) {
    if (assembly.type() != core::DocumentType::Assembly) {
        error = "the open document is not an assembly";
        return std::nullopt;
    }
    if (rack.name.empty() || rack.name.find(':') != std::string::npos) {
        error = "a rack's name is not empty and has no ':'";
        return std::nullopt;
    }
    if (assembly.properties().count(piping::kRouteProperty + rack.name) != 0) {
        error = "a route is called " + rack.name;
        return std::nullopt;
    }
    RouteMade made;
    made.plan = piping::planRack(rack);
    if (!made.plan.problems.empty()) {
        error = made.plan.problems.front();
        return std::nullopt;
    }
    withoutRack(assembly, rack.name, made.components, made.mates, made.properties);
    if (!layPieces(made.plan, rack.name, folder, made, error)) return std::nullopt;
    made.properties[piping::kRackProperty + rack.name] = piping::rackText(rack);
    return made;
}

std::optional<RouteMade> makeRoute(const core::Document& assembly, const piping::PipeRoute& route, const std::string& folder,
                                   std::string& error) {
    if (assembly.type() != core::DocumentType::Assembly) {
        error = "the open document is not an assembly";
        return std::nullopt;
    }
    if (route.name.empty() || route.name.find(':') != std::string::npos) {
        error = "a route's name is not empty and has no ':'";
        return std::nullopt;
    }
    if (assembly.properties().count(piping::kRackProperty + route.name) != 0) {
        error = "a pipe rack is called " + route.name;
        return std::nullopt;
    }
    RouteMade made;
    made.plan = piping::planRoute(route);
    withoutRoute(assembly, route.name, made.components, made.mates, made.properties);
    std::error_code ec;
    std::filesystem::create_directories(folder, ec);
    std::map<std::string, std::string> files;  // designation -> path
    for (const piping::RoutePiece& piece : made.plan.pieces) {
        auto file = files.find(piece.name);
        if (file == files.end()) {
            std::string why;
            const auto part = piping::pipingPart(piece.kind, piece.choice, &why);
            if (!part) {
                error = piece.name + ": " + why;
                return std::nullopt;
            }
            const std::string path = (std::filesystem::path(folder) / partFileName(part->name())).string();
            if (!save(*part, path, error)) {
                return std::nullopt;
            }
            ++made.parts;
            file = files.emplace(piece.name, path).first;
        }
        core::Component component;
        component.name = route.name + ": " + piece.name;
        component.path = file->second;
        component.placement = piece.placement;
        made.components.push_back(component);
    }
    made.properties[piping::kRouteProperty + route.name] = piping::routeText(route);
    return made;
}

}  // namespace ctrl3d::io
