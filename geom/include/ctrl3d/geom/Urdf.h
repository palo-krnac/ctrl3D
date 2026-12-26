#pragma once

// Robots and mechanisms in ROS's description format (URDF). A URDF or xacro file is read:
// - xacro is expanded: properties with scopes, macros with blocks, includes, if and unless,
//   ${} expressions (Python's arithmetic, comparisons, 'in', 'if else', dict, YAML files),
//   $(find), $(arg), $(env), and arguments with their defaults;
// - package:// meshes (STL or COLLADA) are found in the ROS packages around the file, or in the
//   folders given; box, cylinder and sphere shapes are made as meshes.
// The result is ctrl3CAD's robot: a body per moving joint, fixed links merged into theirs, mm and
// degrees, each joint keeping its URDF name (so ROS's /joint_states fit), and a coloured mesh per
// body in its own frame.
//
// The other way, an assembly with joints is written as a ROS 2 description package: the URDF (a
// link per component, its mesh in metres, a joint per joint, couplings as mimic joints),
// package.xml, CMakeLists.txt and launch files for RViz.

#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "ctrl3d/core/Document.h"
#include "ctrl3d/core/Robot.h"
#include "ctrl3d/geom/Kernel.h"

namespace ctrl3d::geom {

struct AssemblyResult;

struct UrdfOptions {
    std::vector<std::string> packageFolders;   // where to look for ROS packages besides around the file
    std::map<std::string, std::string> args;   // xacro arguments, name to value
    std::size_t maxTriangles = 150000;         // the meshes together simplified to this many (0: as they are)
};

struct UrdfRobot {
    core::robot::RobotModel model;  // its meshes named link_0.stl, link_1.stl...
    std::vector<Mesh> meshes;       // a mesh per body (model.links), mm, in the body's frame, coloured
    std::vector<std::string> warnings;
    std::string urdf;  // the URDF after xacro
};

// The robot in a URDF or xacro file; 'error' set when it cannot be read.
std::optional<UrdfRobot> readUrdf(const std::string& path, const UrdfOptions& options = {}, std::string* error = nullptr);
// Its meshes written into 'folder' as model.meshes names them (coloured binary STL, mm).
bool writeRobotMeshes(const UrdfRobot& robot, const std::string& folder, std::string* error = nullptr);
// The URDF text of a xacro (or URDF) file.
std::optional<std::string> expandXacro(const std::string& path, const UrdfOptions& options = {}, std::string* error = nullptr);
// A xacro file's arguments and their defaults (as written), in order.
std::vector<std::pair<std::string, std::string>> xacroArguments(const std::string& path);
// The ROS packages (package.xml's name to its folder) under 'folder', a few levels down.
std::map<std::string, std::string> rosPackagesIn(const std::string& folder, int depth = 5);

// An assembly written as a ROS 2 description package in 'folder' (created): package 'name'. Its
// components' meshes come from 'built' (the assembly as built, each component in its place); the
// names given take the place of the components' and joints' own (a robot's joints keep their URDF
// names so that a real robot's /joint_states fit).
struct RosExportOptions {
    std::string name = "ctrl3d_assembly";
    std::map<core::ComponentId, std::string> linkNames;
    std::map<core::JointId, std::string> jointNames;
};
struct RosExport {
    std::string folder, urdfPath;
    int links = 0, joints = 0;
    std::vector<std::string> warnings;
    std::vector<std::string> jointNames;  // the moving joints, as ROS names them
};
std::optional<RosExport> writeRosPackage(const core::Document& assembly, const AssemblyResult& built, const std::string& folder,
                                         const RosExportOptions& options, std::string* error = nullptr);
// The names the components and joints get in the package (unique, ROS names; 'base_link' kept for
// the base): the same the live link uses for /joint_states.
struct RosNaming {
    std::map<core::ComponentId, std::string> links;
    std::map<core::JointId, std::string> joints;
};
RosNaming rosNaming(const core::Document& assembly, const RosExportOptions& options);
// A ROS name from any text: letters, digits and _, not starting with a digit.
std::string rosName(const std::string& text);

}  // namespace ctrl3d::geom
