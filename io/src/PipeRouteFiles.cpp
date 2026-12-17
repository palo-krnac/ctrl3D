#include "ctrl3d/io/PipeRouteFiles.h"

#include <sstream>
#include <algorithm>
#include <cctype>
#include <map>
#include <cstdio>
#include <cmath>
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

std::vector<piping::CableEntry> cablesOf(const core::Document& assembly) {
    const auto it = assembly.properties().find(kCablesProperty);
    return it == assembly.properties().end() ? std::vector<piping::CableEntry>{} : piping::cablesFromText(it->second);
}

std::map<std::string, std::array<double, 3>> componentPlaces(const core::Document& assembly) {
    std::map<std::string, std::array<double, 3>> places;
    for (const core::Component& c : assembly.components()) places[c.name] = {c.placement.m[3], c.placement.m[7], c.placement.m[11]};
    return places;
}

piping::CableRouting routeAssemblyCables(const core::Document& assembly, double reserve) {
    return piping::routeCables(routesOf(assembly), cablesOf(assembly), componentPlaces(assembly), reserve);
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

std::vector<piping::PanelSpec> panelsOf(const core::Document& assembly) {
    std::vector<piping::PanelSpec> panels;
    for (const auto& [key, value] : assembly.properties()) {
        if (key.rfind(piping::kPanelProperty, 0) != 0) continue;
        if (auto panel = piping::panelFromText(value)) panels.push_back(*panel);
    }
    return panels;
}

void withoutPanel(const core::Document& assembly, const std::string& name, std::vector<core::Component>& components,
                  std::vector<core::Mate>& mates, std::map<std::string, std::string>& properties) {
    withoutRoute(assembly, name, components, mates, properties);
    properties = assembly.properties();
    properties.erase(piping::kPanelProperty + name);
}

std::optional<PanelMade> makePanel(const core::Document& assembly, const piping::PanelSpec& panel, const std::string& folder, std::string& error) {
    if (assembly.type() != core::DocumentType::Assembly) {
        error = "the open document is not an assembly";
        return std::nullopt;
    }
    if (panel.name.empty() || panel.name.find(':') != std::string::npos || panel.name.find('|') != std::string::npos) {
        error = "a panel's name is not empty and has no ':' or '|'";
        return std::nullopt;
    }
    if (assembly.properties().count(piping::kRouteProperty + panel.name) != 0 || assembly.properties().count(piping::kRackProperty + panel.name) != 0) {
        error = "a route or rack is called " + panel.name;
        return std::nullopt;
    }
    PanelMade made;
    made.plan = piping::planPanel(panel);
    if (!made.plan.plan.problems.empty()) {
        error = made.plan.plan.problems.front();
        return std::nullopt;
    }
    withoutPanel(assembly, panel.name, made.components, made.mates, made.properties);
    RouteMade laid;
    if (!layPieces(made.plan.plan, panel.name, folder, laid, error)) return std::nullopt;
    // The devices by their tags too: "<panel>: -Q1 Circuit breaker 1P (1 TE)".
    std::size_t device = 0;
    for (std::size_t i = 0; i < laid.components.size(); ++i) {
        core::Component c = laid.components[i];
        if (made.plan.plan.pieces[i].kind == piping::PipingKind::PanelDevice && device < made.plan.places.size()) {
            c.name = panel.name + ": " + made.plan.places[device++].tag + " " + made.plan.plan.pieces[i].name;
        }
        made.components.push_back(c);
    }
    made.parts = laid.parts;
    made.properties[piping::kPanelProperty + panel.name] = piping::panelText(panel);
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

std::vector<piping::LinearAxisSpec> linearAxesOf(const core::Document& assembly) {
    std::vector<piping::LinearAxisSpec> axes;
    for (const auto& [key, value] : assembly.properties()) {
        if (key.rfind(piping::kAxisProperty, 0) != 0) continue;
        if (auto axis = piping::linearAxisFromText(value)) axes.push_back(*axis);
    }
    return axes;
}

void withoutLinearAxis(const core::Document& assembly, const std::string& name, std::vector<core::Component>& components,
                       std::vector<core::Mate>& mates, std::map<std::string, std::string>& properties) {
    withoutRoute(assembly, name, components, mates, properties);
    properties = assembly.properties();
    properties.erase(piping::kAxisProperty + name);
    properties.erase(core::sensor::kSensorsProperty + name);
}

std::optional<AxisMade> makeLinearAxis(const core::Document& assembly, const piping::LinearAxisSpec& axis, const std::string& folder,
                                       std::string& error) {
    if (assembly.type() != core::DocumentType::Assembly) {
        error = "the open document is not an assembly";
        return std::nullopt;
    }
    if (axis.name.empty() || axis.name.find(':') != std::string::npos || axis.name.find('|') != std::string::npos) {
        error = "an axis's name is not empty and has no ':' or '|'";
        return std::nullopt;
    }
    if (assembly.properties().count(piping::kRouteProperty + axis.name) != 0 || assembly.properties().count(piping::kPanelProperty + axis.name) != 0) {
        error = "a route or panel is called " + axis.name;
        return std::nullopt;
    }
    AxisMade made;
    made.plan = piping::planLinearAxis(axis);
    if (!made.plan.plan.problems.empty()) {
        error = made.plan.plan.problems.front();
        return std::nullopt;
    }
    withoutLinearAxis(assembly, axis.name, made.components, made.mates, made.properties);
    RouteMade laid;
    if (!layPieces(made.plan.plan, axis.name, folder, laid, error)) return std::nullopt;
    std::size_t sensor = 0;
    for (std::size_t i = 0; i < laid.components.size(); ++i) {
        core::Component c = laid.components[i];
        if (std::find(made.plan.moving.begin(), made.plan.moving.end(), i) != made.plan.moving.end()) c.name += " [moving]";
        if (i < made.plan.plan.pieces.size() && made.plan.plan.pieces[i].kind == piping::PipingKind::InductiveSensor &&
            sensor < made.plan.sensorSetup.sensors.size()) {
            auto& s = made.plan.sensorSetup.sensors[sensor++].sensor;
            c.name += " " + s.tag;
            s.component = c.name;
        }
        made.components.push_back(c);
    }
    made.parts = laid.parts;
    made.properties[piping::kAxisProperty + axis.name] = piping::linearAxisText(axis);
    if (axis.sensors) made.properties[core::sensor::kSensorsProperty + axis.name] = core::sensor::axisSetupText(made.plan.sensorSetup);
    return made;
}

std::vector<core::motion::Model> motionModelsOf(const core::Document& assembly) {
    std::vector<core::motion::Model> models;
    for (const auto& [key, value] : assembly.properties()) {
        if (key.rfind(core::motion::kMotionProperty, 0) != 0) continue;
        if (auto model = core::motion::modelFromText(value)) models.push_back(*model);
    }
    return models;
}

std::vector<core::Joint> linearAxisJoints(const core::Document& assembly, const std::string& axis) {
    std::vector<core::Joint> out;
    const auto spec = [&]() -> std::optional<piping::LinearAxisSpec> {
        const auto p = assembly.properties().find(piping::kAxisProperty + axis);
        if (p == assembly.properties().end()) return std::nullopt;
        return piping::linearAxisFromText(p->second);
    }();
    if (!spec) return out;
    const std::string prefix = axis + ": ";
    const core::Component *base = nullptr, *table = nullptr, *screw = nullptr;
    std::vector<const core::Component*> riders;
    for (const core::Component& c : assembly.components()) {
        if (c.name.rfind(prefix, 0) != 0) continue;
        const bool moving = c.name.find("[moving]") != std::string::npos;
        if (moving && c.name.find("Table plate") != std::string::npos) table = &c;
        else if (moving) riders.push_back(&c);
        else if (c.name.find("Profile rail") != std::string::npos && base == nullptr) base = &c;
        else if (c.name.find("Ball screw") != std::string::npos) screw = &c;
    }
    if (base == nullptr || table == nullptr) return out;
    for (const core::Joint& j : assembly.joints()) {
        if (j.moving == table->id) return out;
    }
    core::JointId next = 1;
    for (const core::Joint& j : assembly.joints()) next = std::max(next, j.id + 1);
    const std::array<double, 3> along = spec->direction == "y" ? std::array<double, 3>{0, 1, 0}
                                        : spec->direction == "z" ? std::array<double, 3>{0, 0, 1}
                                                                 : std::array<double, 3>{1, 0, 0};
    const auto origin = [](const core::Component& c) { return c.placement.apply({0, 0, 0}); };
    core::Joint slide = core::makeJoint(core::Joint::Type::Prismatic, *base, *table, origin(*table), along);
    slide.id = next++;
    slide.name = axis;
    slide.low = 0.0;
    slide.high = spec->stroke;
    out.push_back(slide);
    for (const core::Component* r : riders) {
        core::Joint with = core::makeJoint(core::Joint::Type::Prismatic, *table, *r, origin(*r), along);
        with.id = next++;
        with.name = r->name.substr(prefix.size(), r->name.find(" [moving]") - prefix.size());
        with.low = with.high = 0.0;  // carried by the table
        out.push_back(with);
    }
    if (screw != nullptr && spec->lead > 0.0) {
        core::Joint turn = core::makeJoint(core::Joint::Type::Revolute, *base, *screw, origin(*screw), along);
        turn.id = next++;
        turn.name = axis + " screw";
        turn.low = -1e9;
        turn.high = 1e9;
        turn.driver = slide.id;
        turn.ratio = 360.0 / spec->lead;
        out.push_back(turn);
    }
    return out;
}

std::vector<PlacedSensor> sensorsOf(const core::Document& assembly) {
    std::vector<PlacedSensor> out;
    std::map<std::string, std::optional<core::sensor::Sensor>> read;  // by file
    for (const core::Component& component : assembly.components()) {
        auto found = read.find(component.path);
        if (found == read.end()) {
            std::optional<core::sensor::Sensor> sensor;
            core::Document part(core::DocumentType::Part, "");
            std::string error;
            const auto ext = std::filesystem::path(component.path).extension().string();
            if (ext == ".ctrl3d" && load(component.path, part, error)) {
                const auto p = part.properties().find("Sensor");
                if (p != part.properties().end()) {
                    sensor = core::sensor::sensorFromText(p->second);
                    if (sensor) {
                        const auto d = part.properties().find("Description");
                        sensor->name = d != part.properties().end() ? d->second : part.name();
                    }
                }
            }
            found = read.emplace(component.path, sensor).first;
        }
        if (!found->second) continue;
        PlacedSensor placed;
        placed.component = component.id;
        placed.componentName = component.name;
        placed.sensor = *found->second;
        placed.sensor.component = component.name;
        // Its tag from its name's last word ("... -B3"), else the next free one (below).
        const auto space = component.name.find_last_of(' ');
        const std::string last = component.name.substr(space == std::string::npos ? 0 : space + 1);
        if (last.size() > 2 && last[0] == '-' && last[1] == 'B' &&
            std::all_of(last.begin() + 2, last.end(), [](char ch) { return std::isdigit(static_cast<unsigned char>(ch)) != 0; })) {
            placed.sensor.tag = last;
        }
        const auto o = component.placement.apply({0, 0, 0});
        const auto x = component.placement.apply({1, 0, 0});
        placed.direction = {x[0] - o[0], x[1] - o[1], x[2] - o[2]};
        const double reach = placed.sensor.type == core::sensor::SensorType::Limit ? placed.sensor.param("reach") : 0.0;
        placed.origin = component.placement.apply({-reach, 0, 0});
        out.push_back(placed);
    }
    std::set<std::string> taken;
    for (const PlacedSensor& p : out) {
        if (!p.sensor.tag.empty()) taken.insert(p.sensor.tag);
    }
    int next = 1;
    for (PlacedSensor& p : out) {
        if (!p.sensor.tag.empty()) continue;
        while (taken.count("-B" + std::to_string(next))) ++next;
        p.sensor.tag = "-B" + std::to_string(next++);
    }
    return out;
}

std::vector<core::sensor::AxisSetup> sensorSetupsOf(const core::Document& assembly) {
    std::vector<core::sensor::AxisSetup> out;
    for (const auto& [key, value] : assembly.properties()) {
        if (key.rfind(core::sensor::kSensorsProperty, 0) != 0) continue;
        if (auto setup = core::sensor::axisSetupFromText(value)) out.push_back(*setup);
    }
    return out;
}

std::string materialOf(const core::Document& assembly, core::ComponentId id) {
    for (const core::Component& component : assembly.components()) {
        if (component.id != id) continue;
        if (std::filesystem::path(component.path).extension().string() != ".ctrl3d") return {};
        core::Document part(core::DocumentType::Part, "");
        std::string error;
        if (!load(component.path, part, error)) return {};
        return part.appearance().material;
    }
    return {};
}

std::optional<core::motion::Element> motionElementOf(const core::Document& assembly, const std::string& name) {
    for (const core::Component& component : assembly.components()) {
        if (component.name != name) continue;
        core::Document part(core::DocumentType::Part, "");
        std::string error;
        if (!load(component.path, part, error)) return std::nullopt;
        const auto found = part.properties().find("Motion");
        if (found == part.properties().end()) return std::nullopt;
        std::vector<std::string> f;
        std::istringstream parts(found->second);
        for (std::string field; std::getline(parts, field, '|');) f.push_back(field);
        if (f.size() < 2) return std::nullopt;
        const auto type = core::motion::typeFromName(f[0]);
        if (!type) return std::nullopt;
        core::motion::Element e;
        e.type = *type;
        e.kind = f[1];
        e.component = name;
        e.name = part.properties().count("Description") ? part.properties().at("Description") : part.name();
        for (std::size_t k = 2; k < f.size(); ++k) {
            const auto eq = f[k].find('=');
            if (eq != std::string::npos) e.params[f[k].substr(0, eq)] = std::atof(f[k].c_str() + eq + 1);
        }
        return e;
    }
    return std::nullopt;
}

std::vector<HydraulicFound> hydraulicUnitsOf(const core::Document& assembly) {
    std::vector<HydraulicFound> out;
    if (assembly.type() != core::DocumentType::Assembly) return out;
    const auto routes = routesOf(assembly);
    const auto distance = [](const std::array<double, 3>& a, const std::array<double, 3>& b) {
        return std::sqrt((a[0] - b[0]) * (a[0] - b[0]) + (a[1] - b[1]) * (a[1] - b[1]) + (a[2] - b[2]) * (a[2] - b[2]));
    };
    for (const core::Component& component : assembly.components()) {
        if (component.path.size() < 7 || component.path.substr(component.path.size() - 7) != ".ctrl3d") continue;
        core::Document part(core::DocumentType::Part, "");
        std::string error;
        if (!load(component.path, part, error)) continue;
        const auto found = part.properties().find("Power unit");
        if (found == part.properties().end()) continue;
        HydraulicFound unit;
        unit.component = component.name;
        std::istringstream pairs(found->second);
        for (std::string pair; std::getline(pairs, pair, ';');) {
            const auto eq = pair.find('=');
            if (eq != std::string::npos) unit.unit[pair.substr(0, eq)] = pair.substr(eq + 1);
        }
        // Where each port's route goes: its other end, and the component standing nearest it.
        const auto ports = core::piping::pipingPorts(core::piping::PipingKind::PowerUnit, unit.unit);
        const auto routeAt = [&](const std::array<double, 3>& at, std::array<double, 3>& far) -> std::string {
            std::string name;
            double best = 10.0;
            for (const auto& route : routes) {
                for (const auto& run : route.runs) {
                    if (run.points.size() < 2) continue;
                    for (const bool front : {true, false}) {
                        const double d = distance(front ? run.points.front() : run.points.back(), at);
                        if (d < best) best = d, name = route.name, far = front ? run.points.back() : run.points.front();
                    }
                }
            }
            return name;
        };
        const auto nearest = [&](const std::array<double, 3>& at) {
            std::string name;
            double best = 1500.0;
            for (const core::Component& other : assembly.components()) {
                if (other.id == component.id || other.name.find(':') != std::string::npos) continue;
                const double d = distance(other.placement.apply({0, 0, 0}), at);
                if (d < best) best = d, name = other.name;
            }
            return name;
        };
        const int stations = static_cast<int>((ports.size() - 2) / 2);
        for (int i = 0; i < stations; ++i) {
            core::piping::HydConsumer consumer;
            std::array<double, 3> farA{}, farB{};
            consumer.lineA = routeAt(component.placement.apply(ports[2 + 2 * i].point), farA);
            consumer.lineB = routeAt(component.placement.apply(ports[3 + 2 * i].point), farB);
            if (!consumer.lineA.empty()) consumer.name = nearest(farA);
            if (consumer.name.empty() && !consumer.lineB.empty()) consumer.name = nearest(farB);
            if (consumer.name.empty()) consumer.name = "Consumer " + std::to_string(i + 1);
            const std::string lower = [&] {
                std::string l = consumer.name;
                for (char& c : l) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
                return l;
            }();
            if (lower.find("motor") != std::string::npos) consumer.type = "motor";
            unit.consumers.push_back(consumer);
        }
        out.push_back(std::move(unit));
    }
    return out;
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
                const auto kind = part.properties().find("Equipment");
                for (const auto& [key, value] : part.properties()) {
                    AssemblyNozzle nozzle;
                    if (key.rfind("Nozzle ", 0) == 0 && nozzleFromText(value, nozzle)) {
                        if (kind != part.properties().end()) nozzle.equipment = kind->second;
                        own.push_back(nozzle);
                    }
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
            const auto o = t.apply({0, 0, 0});
            const auto axis = [&](const std::array<double, 3>& a) {
                const auto p = t.apply(a);
                return std::array<double, 3>{p[0] - o[0], p[1] - o[1], p[2] - o[2]};
            };
            nozzle.axisX = axis({1, 0, 0});
            nozzle.axisY = axis({0, 1, 0});
            nozzle.axisZ = axis({0, 0, 1});
            nozzle.component = component.name;
            nozzles.push_back(nozzle);
        }
    }
    return nozzles;
}

std::vector<NozzleLoadReport> nozzleLoads(const core::Document& assembly, double factor) {
    return nozzleLoads(assembly, routesOf(assembly), factor);
}

std::vector<NozzleLoadReport> nozzleLoads(const core::Document& assembly, const std::vector<core::piping::PipeRoute>& routes, double factor) {
    std::vector<NozzleLoadReport> out;
    const std::vector<AssemblyNozzle> nozzles = assemblyNozzles(assembly);
    for (const AssemblyNozzle& n : nozzles) {
        NozzleLoadReport r;
        r.nozzle = n;
        out.push_back(r);
    }
    for (const core::piping::PipeRoute& route : routes) {
        const core::piping::RoutePlan plan = core::piping::planRoute(route);
        for (const core::piping::EndLoad& load : core::piping::routeEndLoads(route, plan)) {
            for (NozzleLoadReport& r : out) {
                const auto& p = r.nozzle.point;
                if (std::hypot(p[0] - load.point[0], p[1] - load.point[1], p[2] - load.point[2]) > 1.0) continue;
                for (int k = 0; k < 3; ++k) {
                    r.force[k] += load.force[k];
                    r.moment[k] += load.moment[k];
                }
                r.routes.push_back(route.name);
            }
        }
    }
    const auto dot = [](const std::array<double, 3>& a, const std::array<double, 3>& b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; };
    const auto kn = [](double v) {
        char buffer[32];
        std::snprintf(buffer, sizeof buffer, "%.2f", v / 1000.0);
        return std::string(buffer);
    };
    std::vector<NozzleLoadReport> kept;
    for (NozzleLoadReport& r : out) {
        if (r.routes.empty()) continue;
        const AssemblyNozzle& n = r.nozzle;
        const bool pump = n.equipment == "pump";
        // In the equipment's axes; a pump's as API 610: X its shaft, Y across, Z up.
        const auto local = [&](const std::array<double, 3>& v) {
            const double x = dot(v, n.axisX), y = dot(v, n.axisY), z = dot(v, n.axisZ);
            return pump ? std::array<double, 3>{x, z, y} : std::array<double, 3>{x, y, z};
        };
        r.localForce = local(r.force);
        r.localMoment = local(r.moment);
        std::string routes;
        for (const auto& name : r.routes) routes += (routes.empty() ? "" : ", ") + name;
        r.text = n.ref() + " (" + routes + "): F " + kn(std::hypot(r.force[0], r.force[1], r.force[2])) + " kN, M " +
                 kn(std::hypot(r.moment[0], r.moment[1], r.moment[2])) + " kN m";
        if (pump) {
            const auto d = local(n.direction);
            r.position = std::fabs(d[0]) > 0.7 ? "end" : std::fabs(d[2]) > 0.7 ? "top" : "side";
            r.check = core::piping::checkPumpNozzle(r.localForce, r.localMoment, n.size, r.position, factor);
            r.text += " - " + r.check.text;
        } else {
            r.text += " - check them with the maker of the " + (n.equipment.empty() ? std::string("equipment") : n.equipment) + " (WRC 107 / 537)";
        }
        kept.push_back(r);
    }
    return kept;
}

}  // namespace ctrl3d::io
