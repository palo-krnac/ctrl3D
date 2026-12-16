#include "ctrl3d/io/PipeRouteFiles.h"

#include <sstream>
#include <map>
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

// The routes with supports laid again on 'bearers', in place of their components in 'made'; their
// parts beside their old ones.
bool relayRoutes(const core::Document& assembly, const std::vector<piping::RouteBearer>& bearers, const std::string& fallback,
                 RouteMade& made, std::string& error) {
    for (piping::PipeRoute route : routesOf(assembly)) {
        std::map<std::string, std::string> spec;
        for (const auto& f : piping::routeFields(route.spec)) spec[f.id] = f.value;
        if (spec["supports"].empty() || spec["supports"] == "none") continue;
        route.bearers = bearers;
        const piping::RoutePlan plan = piping::planRoute(route);
        const std::string mark = route.name + ": ";
        std::string folder = fallback;
        std::set<core::ComponentId> gone;
        std::vector<core::Component> kept;
        for (const core::Component& c : made.components) {
            if (c.name.rfind(mark, 0) == 0) {
                if (c.id != 0) gone.insert(c.id);
                if (!c.path.empty()) folder = std::filesystem::path(c.path).parent_path().string();
            } else {
                kept.push_back(c);
            }
        }
        made.components = std::move(kept);
        std::vector<core::Mate> mates;
        for (const core::Mate& mate : made.mates) {
            if (gone.count(mate.a.component) == 0 && gone.count(mate.b.component) == 0) mates.push_back(mate);
        }
        made.mates = std::move(mates);
        if (!layPieces(plan, route.name, folder, made, error)) return false;
        made.relaid.push_back(route.name);
    }
    return true;
}

}  // namespace

std::optional<RouteMade> removeRack(const core::Document& assembly, const std::string& name, std::string& error) {
    RouteMade made;
    withoutRack(assembly, name, made.components, made.mates, made.properties);
    std::vector<piping::RouteBearer> bearers;
    for (const piping::PipeRack& other : racksOf(assembly)) {
        if (other.name == name) continue;
        for (const auto& bearer : piping::rackBearers(other)) bearers.push_back(bearer);
    }
    if (!relayRoutes(assembly, bearers, std::filesystem::temp_directory_path().string(), made, error)) return std::nullopt;
    return made;
}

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
    // The routes with supports laid again, so that they stand on its beams (and no longer on the old ones).
    std::vector<piping::RouteBearer> bearers = piping::rackBearers(rack);
    for (const piping::PipeRack& other : racksOf(assembly)) {
        if (other.name == rack.name) continue;
        for (const auto& bearer : piping::rackBearers(other)) bearers.push_back(bearer);
    }
    if (!relayRoutes(assembly, bearers, folder, made, error)) return std::nullopt;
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
    // Its supports go on the beams of the assembly's racks it crosses.
    piping::PipeRoute laid = route;
    laid.bearers.clear();
    for (const piping::PipeRack& rack : racksOf(assembly)) {
        for (const auto& bearer : piping::rackBearers(rack)) laid.bearers.push_back(bearer);
    }
    made.plan = piping::planRoute(laid);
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

bool nozzleFromText(const std::string& text, AssemblyNozzle& nozzle) {
    std::istringstream in(text);
    double v[6];
    for (double& x : v) {
        if (!(in >> x)) return false;
    }
    if (!(in >> nozzle.size >> nozzle.rating)) return false;
    std::getline(in >> std::ws, nozzle.name);
    if (nozzle.name.empty()) return false;
    nozzle.point = {v[0], v[1], v[2]};
    nozzle.direction = {v[3], v[4], v[5]};
    return true;
}

std::vector<AssemblyNozzle> assemblyNozzles(const core::Document& assembly) {
    std::vector<AssemblyNozzle> nozzles;
    std::map<std::string, std::vector<AssemblyNozzle>> parts;  // each part file read once
    for (const core::Component& component : assembly.components()) {
        if (component.path.size() < 7 || component.path.substr(component.path.size() - 7) != ".ctrl3d") continue;
        auto found = parts.find(component.path);
        if (found == parts.end()) {
            std::vector<AssemblyNozzle> own;
            core::Document part(core::DocumentType::Part, "");
            std::string error;
            if (load(component.path, part, error)) {
                for (const auto& [key, value] : part.properties()) {
                    AssemblyNozzle nozzle;
                    if (key.rfind("Nozzle ", 0) == 0 && nozzleFromText(value, nozzle)) own.push_back(nozzle);
                }
            }
            found = parts.emplace(component.path, std::move(own)).first;
        }
        for (AssemblyNozzle nozzle : found->second) {
            const auto& t = component.placement;
            const auto tip = t.apply({nozzle.point[0] + nozzle.direction[0], nozzle.point[1] + nozzle.direction[1],
                                      nozzle.point[2] + nozzle.direction[2]});
            nozzle.point = t.apply(nozzle.point);
            nozzle.direction = {tip[0] - nozzle.point[0], tip[1] - nozzle.point[1], tip[2] - nozzle.point[2]};
            nozzle.component = component.name;
            nozzles.push_back(nozzle);
        }
    }
    return nozzles;
}

}  // namespace ctrl3d::io
