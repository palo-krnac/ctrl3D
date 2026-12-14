#pragma once

#include <map>
#include <optional>
#include <string>
#include <vector>

#include "ctrl3d/core/Assembly.h"
#include "ctrl3d/core/Document.h"
#include "ctrl3d/core/Piping.h"

namespace ctrl3d::io {

// A route made into an assembly: its plan, the parts saved into a folder (each part once, named by
// its designation), and the assembly's components and properties with the route in them - its
// components ("<route>: <part>") put in place of those it had before, its definition kept in the
// properties. Nothing, with 'error' set, when a part cannot be made or saved.
struct RouteMade {
    core::piping::RoutePlan plan;
    std::vector<core::Component> components;
    std::vector<core::Mate> mates;
    std::map<std::string, std::string> properties;
    int parts = 0;  // part files written
    std::vector<std::string> relaid;  // the routes laid again on a rack's beams
};
std::optional<RouteMade> makeRoute(const core::Document& assembly, const core::piping::PipeRoute& route,
                                   const std::string& folder, std::string& error);

// The routes kept in an assembly.
std::vector<core::piping::PipeRoute> routesOf(const core::Document& assembly);
// The assembly without a route: its components and its definition taken out.
void withoutRoute(const core::Document& assembly, const std::string& name, std::vector<core::Component>& components,
                  std::vector<core::Mate>& mates, std::map<std::string, std::string>& properties);

// A pipe rack made into an assembly the same way: its members ("<rack>: <part>"), each part saved
// once, its definition kept in the properties. A rack's name may not be a route's.
std::optional<RouteMade> makeRack(const core::Document& assembly, const core::piping::PipeRack& rack, const std::string& folder,
                                  std::string& error);
std::vector<core::piping::PipeRack> racksOf(const core::Document& assembly);
// Without the rack: its members and definition gone, the routes with supports laid again off it.
std::optional<RouteMade> removeRack(const core::Document& assembly, const std::string& name, std::string& error);
void withoutRack(const core::Document& assembly, const std::string& name, std::vector<core::Component>& components,
                 std::vector<core::Mate>& mates, std::map<std::string, std::string>& properties);

// A file name for a part named 'name': the characters file systems refuse replaced.
std::string partFileName(const std::string& name);

}  // namespace ctrl3d::io
