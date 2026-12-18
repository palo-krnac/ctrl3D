#pragma once

// Robots on disk and in an assembly: the library (a folder of robots, each robot.json and one
// STL per link), a robot read from it, and a robot placed in an assembly - one mesh component per
// link, one joint per axis (passive linkage joints following theirs), its base where it is put,
// the world's Y up (a robot description has Z up) - kept in the assembly by name.

#include <map>
#include <optional>
#include <string>
#include <vector>

#include "ctrl3d/core/Document.h"
#include "ctrl3d/core/Robot.h"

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
// The names ROS knows the assembly's robots' joints and links by: each robot's own (its URDF's), with
// the robot's name in front when there are several robots.
struct RosNames {
    std::map<core::ComponentId, std::string> links;
    std::map<core::JointId, std::string> joints;
};
RosNames rosNamesOf(const core::Document& assembly);

// The base frame of a robot standing at 'position' turned 'turnDegrees': Z up becomes Y up.
core::Transform robotBase(const std::array<double, 3>& position, double turnDegrees);

}  // namespace ctrl3d::io
