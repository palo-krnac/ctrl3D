#pragma once

#include <map>
#include <array>
#include <optional>
#include <string>
#include <vector>

#include "ctrl3d/core/Assembly.h"
#include "ctrl3d/core/Document.h"
#include "ctrl3d/core/Cables.h"
#include "ctrl3d/core/Motion.h"
#include "ctrl3d/core/Piping.h"
#include "ctrl3d/core/Sensor.h"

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

// The cable schedule kept in an assembly (its "Cables" property), where its components stand
// (their origins, by name), and the schedule led over its cable trays.
inline constexpr const char* kCablesProperty = "Cables";
std::vector<core::piping::CableEntry> cablesOf(const core::Document& assembly);
std::map<std::string, std::array<double, 3>> componentPlaces(const core::Document& assembly);
core::piping::CableRouting routeAssemblyCables(const core::Document& assembly, double reserve = 1.0);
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

// An electrical panel made into an assembly the same way: its enclosure, ducts, rails and devices
// ("<panel>: <part>"), each part saved once, its definition kept in the properties.
struct PanelMade {
    core::piping::PanelPlan plan;
    std::vector<core::Component> components;
    std::vector<core::Mate> mates;
    std::map<std::string, std::string> properties;
    int parts = 0;
};
std::optional<PanelMade> makePanel(const core::Document& assembly, const core::piping::PanelSpec& panel, const std::string& folder,
                                   std::string& error);
std::vector<core::piping::PanelSpec> panelsOf(const core::Document& assembly);
void withoutPanel(const core::Document& assembly, const std::string& name, std::vector<core::Component>& components,
                  std::vector<core::Mate>& mates, std::map<std::string, std::string>& properties);

// A linear axis laid out in an assembly (see planLinearAxis): its parts saved into 'folder', placed as
// components "<name>: <part>" (those that move with its table end in " [moving]"), its definition kept
// in the properties; laying one of the same name replaces it.
struct AxisMade {
    core::piping::LinearAxisPlan plan;
    std::vector<core::Component> components;
    std::vector<core::Mate> mates;
    std::map<std::string, std::string> properties;
    int parts = 0;
};
std::optional<AxisMade> makeLinearAxis(const core::Document& assembly, const core::piping::LinearAxisSpec& axis, const std::string& folder,
                                       std::string& error);
std::vector<core::piping::LinearAxisSpec> linearAxesOf(const core::Document& assembly);
void withoutLinearAxis(const core::Document& assembly, const std::string& name, std::vector<core::Component>& components,
                       std::vector<core::Mate>& mates, std::map<std::string, std::string>& properties);

// The motion models kept in an assembly; what a component is to the motion model (read from its
// part's "Motion" property: a Toolbox motor, coupling or gearbox), its tag still to give.
std::vector<core::motion::Model> motionModelsOf(const core::Document& assembly);
std::optional<core::motion::Element> motionElementOf(const core::Document& assembly, const std::string& component);

// The sensors placed in an assembly (parts with a "Sensor" property): each with its tag (-B1, -B2...
// in the components' order), where its face is and which way it looks (its part's origin and +X;
// a position switch: its head, 'reach' behind its actuator's tip), and the axis setups kept in it.
using core::sensor::PlacedSensor;
// The joints that make a linear axis laid in the assembly move (by its name): the table sliding on
// the rails (0 to the stroke), the carriages, nut, bracket and flag going with it, the screw turning
// with it (360 / lead degrees per millimetre). Each gets an id after the assembly's own; empty when
// the axis is not there or its table already moves.
std::vector<core::Joint> linearAxisJoints(const core::Document& assembly, const std::string& axis);

std::vector<PlacedSensor> sensorsOf(const core::Document& assembly);
std::vector<core::sensor::AxisSetup> sensorSetupsOf(const core::Document& assembly);
// The material of a component's part ("steel"...), empty for none or one that cannot be read.
std::string materialOf(const core::Document& assembly, core::ComponentId component);

// The hydraulic power units placed in an assembly (parts with a "Power unit" property): each
// unit's choice and, a station each, its consumer - named for the component where the route out of
// its A (or B) port ends, the routes' names on the lines.
struct HydraulicFound {
    std::string component;
    core::piping::PipingChoice unit;
    std::vector<core::piping::HydConsumer> consumers;
};
std::vector<HydraulicFound> hydraulicUnitsOf(const core::Document& assembly);

// A nozzle of a piece of equipment in an assembly (a part with "Nozzle <n>" properties, as the
// Toolbox's equipment has): its flange's face and outward direction in the assembly, its size
// and rating, and where it is ("<component>/<nozzle>": "P-101/N1 suction").
struct AssemblyNozzle {
    std::string component, name, size, rating;
    std::array<double, 3> point{}, direction{};
    std::string equipment;  // its part's "Equipment": "pump", "vessel"...
    std::array<double, 3> axisX{1, 0, 0}, axisY{0, 1, 0}, axisZ{0, 0, 1};  // its part's axes in the assembly (a pump's X its shaft)
    std::string ref() const { return component + "/" + name; }
};
std::vector<AssemblyNozzle> assemblyNozzles(const core::Document& assembly);
// The loads the assembly's routes put on each nozzle of its equipment (summed over the routes on it),
// in the equipment's axes too (a pump's as API 610 has them: X the shaft, Y across, Z up), and a
// pump's checked against API 610 table 5 ('factor' 2: annex F).
struct NozzleLoadReport {
    AssemblyNozzle nozzle;
    std::vector<std::string> routes;
    std::array<double, 3> force{}, moment{};            // world, N and N m
    std::array<double, 3> localForce{}, localMoment{};  // the equipment's (API) axes
    std::string position;                               // a pump's: "top", "side", "end"
    core::piping::NozzleCheck check;                    // a pump's
    std::string text;
};
std::vector<NozzleLoadReport> nozzleLoads(const core::Document& assembly, double factor = 1.0);
// The same for these routes (one being edited in place of the one kept by its name).
std::vector<NozzleLoadReport> nozzleLoads(const core::Document& assembly, const std::vector<core::piping::PipeRoute>& routes, double factor);

// A nozzle's text ("x y z dx dy dz DN PN name") read; false when it is not one.
bool nozzleFromText(const std::string& text, AssemblyNozzle& nozzle);

// A file name for a part named 'name': the characters file systems refuse replaced.
std::string partFileName(const std::string& name);

}  // namespace ctrl3d::io
