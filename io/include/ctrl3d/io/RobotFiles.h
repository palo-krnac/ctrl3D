#pragma once

// Robots on disk and in an assembly: the library (a folder of robots, each robot.json and one
// STL per link), a robot read from it, and a robot placed in an assembly - one mesh component per
// link, one joint per axis (passive linkage joints following theirs), its base where it is put,
// the world's Y up (a robot description has Z up) - kept in the assembly by name.

#include <map>
#include <functional>
#include <optional>
#include <string>
#include <vector>

#include "ctrl3d/core/Document.h"
#include "ctrl3d/core/MotionStudy.h"
#include "ctrl3d/core/Robot.h"
#include "ctrl3d/core/RobotProgram.h"

namespace ctrl3d::io {

struct RobotEntry {
    std::string id, maker, name, licence;
    double payload = 0.0, reach = 0.0;
};
// The robots in a library folder (its index.json, or its sub-folders' robot.json).
std::vector<RobotEntry> robotLibrary(const std::string& folder);
// A robot from its folder (robot.json); 'error' set when it cannot be read.
std::optional<core::robot::RobotModel> loadRobot(const std::string& folder, std::string* error = nullptr);

// Writes a robot's robot.json into 'folder' (its meshes are written beside it by whoever made them).
bool saveRobot(const core::robot::RobotModel& robot, const std::string& folder, std::string* error = nullptr);

// A robot standing in an assembly.
struct PlacedRobot {
    std::string name;    // "R1"
    std::string id;      // its library id
    std::string folder;  // where its robot.json and meshes are
    core::Transform base;  // its base frame in the assembly (Z up turned to the world's Y up)
    std::vector<core::ComponentId> links;  // a component per link, in order
    std::vector<core::JointId> joints;     // a joint per robot joint, in order
    core::Transform tool;  // the tool's frame on the flange (its TCP)
};
std::string placedRobotText(const PlacedRobot& robot);
std::optional<PlacedRobot> placedRobotFromText(const std::string& text);
constexpr const char* kRobotProperty = "Robot ";
std::vector<PlacedRobot> robotsOf(const core::Document& assembly);
// The links a robot's joints do not place (a delta's rods, platform and flange): where they stand
// in the assembly for its axes. None for a robot of joints only.
std::vector<std::pair<core::ComponentId, core::Transform>> robotFreeLinks(const PlacedRobot& robot, const core::robot::RobotModel& model,
                                                                          const std::vector<double>& axes);

// Places 'robot' (from 'folder', its meshes copied into 'meshFolder') in the assembly at
// 'position' (mm) turned 'turnDegrees' about the vertical: its components, joints and the property
// that keeps it. The components and joints get ids after the assembly's own.
struct RobotPlacement {
    std::vector<core::Component> components;
    std::vector<core::Joint> joints;
    std::string property, propertyValue;
    PlacedRobot placed;
};
std::optional<RobotPlacement> placeRobot(const core::Document& assembly, const std::string& folder, const std::string& meshFolder,
                                         const std::string& name, const std::array<double, 3>& position, double turnDegrees,
                                         std::string* error = nullptr);
// The conveyors kept in the assembly, and as a simulation starts them (each part's place along
// its conveyor from where it stands); 'problems' names parts not there.
std::vector<core::robot::Conveyor> conveyorsOf(const core::Document& assembly);
std::vector<core::robot::ConveyorSetup> conveyorSetups(const core::Document& assembly, std::vector<std::string>* problems = nullptr);
// Where a part a robot lets go comes down on a conveyor (its tool's point over the line the
// conveyor's parts go along): for runProgram.
core::robot::DropOnto dropOntoBelts(const core::Document& assembly, const PlacedRobot& robot, const core::robot::RobotModel& model, const core::Transform& tool);
// The cameras kept in the assembly; a camera as it stands when the components have moved from
// 'original' to 'now' (one on a mount moves with it).
std::vector<core::robot::CellCamera> camerasOf(const core::Document& assembly);
core::robot::CellCamera cameraNow(const core::robot::CellCamera& camera, const std::vector<core::Component>& original,
                                  const std::vector<core::Component>& now);
// The robot programs kept in the assembly (property kProgramProperty + name).
std::vector<core::robot::Program> programsOf(const core::Document& assembly);
// A robot program run in the assembly as a motion study's frames: its robot's joints over time
// (from where they stand), each part it grips carried on its flange until it lets go. 'run' gets
// the run itself (its problems, warnings, step times); 'error' when its robot is not there.
// 'fall' (optional, gravity): how far a part let go at its place among the components then falls.
using FallDistance = std::function<double(core::ComponentId part, const std::vector<core::Component>& now)>;
std::optional<core::study::Timeline> programTimeline(const core::Document& assembly, const core::robot::Program& program, double fps,
                                                     core::robot::ProgramRun* run = nullptr, std::string* error = nullptr,
                                                     const FallDistance& fall = {});
// The geometry of a program's external axes (its joints in the assembly) in the robot's base as it
// stands with them at 0; 'error' names a joint that is not there.
std::vector<core::robot::ExternalAxis> externalAxesOf(const core::Document& assembly, const core::robot::Program& program, const PlacedRobot& robot,
                                                      std::string* error = nullptr);
// Where the robot's base is in the assembly now (its first link: on a rail it moves).
core::Transform robotBaseNow(const core::Document& assembly, const PlacedRobot& robot);
// The robot's axes now and then its program's external axes' values.
std::vector<double> programAxes(const core::Document& assembly, const core::robot::Program& program, const PlacedRobot& robot,
                                const core::robot::RobotModel& model);
// The axes a placed robot stands at in the assembly now.
std::vector<double> robotAxes(const core::Document& assembly, const PlacedRobot& robot, const core::robot::RobotModel& model);

// The names ROS knows the assembly's robots' joints and links by: each robot's own (its URDF's), with
// the robot's name in front when there are several robots.
struct RosNames {
    std::map<core::ComponentId, std::string> links;
    std::map<core::JointId, std::string> joints;
};
RosNames rosNamesOf(const core::Document& assembly);

// The base frame of a robot standing at 'position' turned 'turnDegrees': Z up becomes Y up.
core::Transform robotBase(const std::array<double, 3>& position, double turnDegrees);

// The cell's collision map: pairs not to check (a gripper's fingers in the part they hold, a cable
// guide brushing its robot, a fixture the work rests in). Each side is a component's name, a
// robot's name (all its links) or * (anything). Kept in the property "Collision map", a line
// "off|A|B" each.
constexpr const char* kCollisionMapProperty = "Collision map";
std::vector<std::pair<std::string, std::string>> collisionMapOf(const core::Document& assembly);
std::string collisionMapText(const std::vector<std::pair<std::string, std::string>>& off);
// The map's pairs as component ids (each pair once, smaller id first).
std::vector<std::pair<core::ComponentId, core::ComponentId>> skippedPairs(const core::Document& assembly);
// The groups the map speaks of: each robot (its links together) and each other top-level component.
struct CollisionGroup {
    std::string name;
    std::vector<core::ComponentId> components;
    bool robot = false;
};
std::vector<CollisionGroup> collisionGroups(const core::Document& assembly);

// The assembly's tool mechanisms (grippers' fingers, slides on a tool), moved in a program's
// timeline by the outputs that drive them.
std::vector<core::robot::ToolMechanism> toolMechanismsOf(const core::Document& assembly);

}  // namespace ctrl3d::io
