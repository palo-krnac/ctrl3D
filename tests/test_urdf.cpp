#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <sstream>

#include "ctrl3d/core/Document.h"
#include "ctrl3d/core/Robot.h"
#include "ctrl3d/geom/AssemblyModel.h"
#include "ctrl3d/geom/Urdf.h"
#include "ctrl3d/io/RobotFiles.h"

using namespace ctrl3d;
using Catch::Approx;
namespace fs = std::filesystem;

namespace {

void write(const fs::path& path, const std::string& text) {
    fs::create_directories(path.parent_path());
    std::ofstream(path) << text;
}

std::string readAll(const fs::path& path) {
    std::ifstream in(path);
    std::stringstream s;
    s << in.rdbuf();
    return s.str();
}

// A workspace: a description package with a xacro robot (macros, blocks, YAML, a COLLADA mesh in mm
// with Y up, a fixed link, a prismatic joint, a gripper finger following it) and a package it uses.
fs::path workspace() {
    const fs::path root = fs::temp_directory_path() / "ctrl3d_urdf_test";
    fs::remove_all(root);
    write(root / "src/demo_description/package.xml", "<?xml version=\"1.0\"?><package format=\"3\"><name>demo_description</name></package>");
    write(root / "src/common_macros/package.xml", "<package><name>common_macros</name></package>");
    write(root / "src/common_macros/urdf/common.xacro", R"X(<?xml version="1.0"?>
<robot xmlns:xacro="http://wiki.ros.org/xacro">
  <!-- a block parameter and an outer property -->
  <xacro:macro name="boxed" params="name size:=0.1 *origin">
    <link name="${name}">
      <visual>
        <xacro:insert_block name="origin"/>
        <geometry><box size="${size} ${size} ${size*2}"/></geometry>
        <material name="blue"/>
      </visual>
    </link>
  </xacro:macro>
  <xacro:macro name="read_limits" params="file">
    <xacro:property name="limits" value="${xacro.load_yaml(file)}" scope="parent"/>
  </xacro:macro>
</robot>)X");
    write(root / "src/demo_description/config/limits.yaml", R"X(# limits
joint_limits:
  turn:
    min_position: !degrees -170.0
    max_position: !degrees 170
    max_velocity: !degrees 90   # per second
  slide: {ignored: 1}
slide_max: 0.25
has_finger: true
)X");
    // A cube 100 mm across, in a COLLADA file in mm with Y up, red.
    write(root / "src/demo_description/meshes/cube.dae", R"X(<?xml version="1.0" encoding="utf-8"?>
<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">
  <asset><unit name="millimeter" meter="0.001"/><up_axis>Y_UP</up_axis></asset>
  <library_effects><effect id="red-fx"><profile_COMMON><technique sid="t"><phong><diffuse><color>1 0 0 1</color></diffuse></phong></technique></profile_COMMON></effect></library_effects>
  <library_materials><material id="red" name="red"><instance_effect url="#red-fx"/></material></library_materials>
  <library_geometries><geometry id="cube"><mesh>
    <source id="cube-pos"><float_array id="cube-pos-a" count="24">0 0 0 100 0 0 100 50 0 0 50 0 0 0 20 100 0 20 100 50 20 0 50 20</float_array>
      <technique_common><accessor source="#cube-pos-a" count="8" stride="3"><param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/></accessor></technique_common></source>
    <vertices id="cube-v"><input semantic="POSITION" source="#cube-pos"/></vertices>
    <polylist material="mat" count="6"><input semantic="VERTEX" source="#cube-v" offset="0"/><vcount>4 4 4 4 4 4</vcount>
      <p>0 3 2 1 4 5 6 7 0 1 5 4 1 2 6 5 2 3 7 6 3 0 4 7</p></polylist>
  </mesh></geometry></library_geometries>
  <library_visual_scenes><visual_scene id="s"><node id="n"><translate>0 0 0</translate>
    <instance_geometry url="#cube"><bind_material><technique_common><instance_material symbol="mat" target="#red"/></technique_common></bind_material></instance_geometry>
  </node></visual_scene></library_visual_scenes>
  <scene><instance_visual_scene url="#s"/></scene>
</COLLADA>)X");
    write(root / "src/demo_description/urdf/demo.urdf.xacro", R"X(<?xml version="1.0"?>
<robot xmlns:xacro="http://wiki.ros.org/xacro" name="$(arg name)">
  <xacro:arg name="name" default="demo"/>
  <xacro:arg name="prefix" default=""/>
  <xacro:arg name="with_finger" default="true"/>
  <xacro:include filename="$(find common_macros)/urdf/common.xacro"/>
  <xacro:property name="prefix" value="$(arg prefix)"/>
  <xacro:property name="height" value="${0.3 + 0.1}"/>
  <xacro:read_limits file="$(find demo_description)/config/limits.yaml"/>
  <xacro:property name="turn" value="${limits['joint_limits']['turn']}"/>
  <material name="blue"><color rgba="0 0 1 1"/></material>
  <link name="${prefix}base_link">
    <visual><geometry><cylinder radius="0.1" length="0.05"/></geometry></visual>
  </link>
  <xacro:boxed name="${prefix}column" size="0.08">
    <origin xyz="0 0 ${height/2}" rpy="0 0 0"/>
  </xacro:boxed>
  <joint name="${prefix}column_fixed" type="fixed">
    <parent link="${prefix}base_link"/><child link="${prefix}column"/>
    <origin xyz="0 0 0.025"/>
  </joint>
  <link name="${prefix}arm">
    <visual>
      <origin xyz="0 0 0" rpy="0 0 ${pi/2}"/>
      <geometry><mesh filename="package://demo_description/meshes/cube.dae"/></geometry>
    </visual>
  </link>
  <joint name="${prefix}turn" type="revolute">
    <parent link="${prefix}column"/><child link="${prefix}arm"/>
    <origin xyz="0 0 ${height}" rpy="0 0 ${radians(90) if 'turn' in limits['joint_limits'] else 0}"/>
    <axis xyz="0 0 1"/>
    <limit lower="${turn['min_position']}" upper="${turn['max_position']}" velocity="${turn['max_velocity']}" effort="10"/>
  </joint>
  <link name="${prefix}slider"><visual><geometry><sphere radius="0.02"/></geometry></visual></link>
  <joint name="${prefix}slide" type="prismatic">
    <parent link="${prefix}arm"/><child link="${prefix}slider"/>
    <origin xyz="0.5 0 0"/><axis xyz="1 0 0"/>
    <limit lower="0" upper="${limits.slide_max}" velocity="0.5" effort="100"/>
  </joint>
  <xacro:if value="${limits['has_finger'] and '$(arg with_finger)' == 'true'}">
    <link name="${prefix}finger"/>
    <joint name="${prefix}finger_joint" type="prismatic">
      <parent link="${prefix}slider"/><child link="${prefix}finger"/>
      <axis xyz="0 1 0"/><limit lower="-0.1" upper="0.1" velocity="1" effort="1"/>
      <mimic joint="${prefix}slide" multiplier="-0.5" offset="0.01"/>
    </joint>
  </xacro:if>
  <xacro:unless value="$(arg with_finger)">
    <link name="no_finger"/>
  </xacro:unless>
  <link name="${prefix}tool0"/>
  <joint name="${prefix}flange" type="fixed">
    <parent link="${prefix}slider"/><child link="${prefix}tool0"/>
    <origin xyz="0 0 -0.1" rpy="${pi} 0 0"/>
  </joint>
</robot>)X");
    return root;
}

}  // namespace

TEST_CASE("xacro: arguments, includes, macros with blocks, YAML, conditions and Python's expressions") {
    const fs::path root = workspace();
    const std::string file = (root / "src/demo_description/urdf/demo.urdf.xacro").string();
    const auto args = geom::xacroArguments(file);
    REQUIRE(args.size() == 3);
    CHECK(args[0].first == "name");
    CHECK(args[0].second == "demo");
    std::string error;
    geom::UrdfOptions options;
    options.args["prefix"] = "r1_";
    const auto text = geom::expandXacro(file, options, &error);
    INFO(error);
    REQUIRE(text);
    CHECK(text->find("<robot name=\"demo\">") != std::string::npos);
    CHECK(text->find("name=\"r1_column\"") != std::string::npos);
    CHECK(text->find("<box size=\"0.08 0.08 0.16\"/>") != std::string::npos);  // ${size*2}
    CHECK(text->find("xyz=\"0 0 0.2\"") != std::string::npos);                  // the block, ${height/2}
    CHECK(text->find("r1_finger_joint") != std::string::npos);
    CHECK(text->find("no_finger") == std::string::npos);
    CHECK(text->find("xacro:") == std::string::npos);
    // Without the finger: the other branch.
    options.args["with_finger"] = "false";
    const auto without = geom::expandXacro(file, options, &error);
    REQUIRE(without);
    CHECK(without->find("finger_joint") == std::string::npos);
    CHECK(without->find("no_finger") != std::string::npos);
    // A package that cannot be found says which.
    const fs::path lonely = fs::temp_directory_path() / "ctrl3d_urdf_lonely" / "a.xacro";
    write(lonely, "<robot xmlns:xacro=\"http://wiki.ros.org/xacro\" name=\"x\"><xacro:include filename=\"$(find nowhere_pkg)/x.xacro\"/></robot>");
    CHECK_FALSE(geom::expandXacro(lonely.string(), {}, &error));
    CHECK(error.find("nowhere_pkg") != std::string::npos);
    fs::remove_all(lonely.parent_path());
}

TEST_CASE("a URDF robot: bodies of fixed links merged, joints in mm and degrees, mimic, flange, meshes from COLLADA") {
    const fs::path root = workspace();
    std::string error;
    const auto robot = geom::readUrdf((root / "src/demo_description/urdf/demo.urdf.xacro").string(), {}, &error);
    INFO(error);
    REQUIRE(robot);
    const auto& m = robot->model;
    CHECK(m.name == "demo");
    // base_link with the column fixed to it; arm; slider (tool0 fixed to it); finger.
    REQUIRE(m.links.size() == 4);
    CHECK(m.links[0] == "base_link");
    REQUIRE(m.joints.size() == 3);
    const auto& turn = m.joints[0];
    CHECK(turn.name == "turn");
    CHECK(turn.revolute);
    CHECK(turn.parent == 0);
    CHECK(turn.child == 1);
    CHECK(turn.xyz[2] == Approx(425.0));  // 25 fixed + 400
    CHECK(turn.rpy[2] == Approx(90.0));
    CHECK(turn.low == Approx(-170.0));
    CHECK(turn.high == Approx(170.0));
    CHECK(turn.speed == Approx(90.0));
    const auto& slide = m.joints[1];
    CHECK_FALSE(slide.revolute);
    CHECK(slide.xyz[0] == Approx(500.0));
    CHECK(slide.high == Approx(250.0));
    const auto& finger = m.joints[2];
    CHECK(finger.mimic == 1);
    CHECK(finger.mimicRatio == Approx(-0.5));
    CHECK(finger.mimicOffset == Approx(10.0));
    // The flange: tool0 on the slider, 100 mm below, turned over.
    CHECK(m.flangeLink == 2);
    CHECK(m.flange.m[11] == Approx(-100.0));
    CHECK(m.flange.m[10] == Approx(-1.0));
    // Forward kinematics: the slider at 100 mm with the arm turned 90 more degrees.
    const auto poses = core::robot::linkPoses(m, {90.0, 100.0});
    CHECK(poses[2].m[3] == Approx(-600.0).margin(1e-6));
    CHECK(poses[2].m[7] == Approx(0.0).margin(1e-6));
    CHECK(poses[2].m[11] == Approx(425.0));
    // The arm's mesh: the cube 100 x 50 x 20 mm read with its own unit and up axis (its Y up made
    // Z up), turned 90 degrees by its visual origin, red.
    REQUIRE(robot->meshes.size() == 4);
    const auto& arm = robot->meshes[1];
    REQUIRE(arm.triangleCount() == 12);
    float lo[3] = {1e9f, 1e9f, 1e9f}, hi[3] = {-1e9f, -1e9f, -1e9f};
    for (std::size_t i = 0; i < arm.positions.size(); i += 3) {
        for (int k = 0; k < 3; ++k) {
            lo[k] = std::min(lo[k], arm.positions[i + k]);
            hi[k] = std::max(hi[k], arm.positions[i + k]);
        }
    }
    CHECK(hi[0] - lo[0] == Approx(20.0).margin(1e-3));   // its Z (20) along -Y then turned to X
    CHECK(hi[1] - lo[1] == Approx(100.0).margin(1e-3));
    CHECK(hi[2] - lo[2] == Approx(50.0).margin(1e-3));   // its Y up
    REQUIRE_FALSE(arm.faceColor.empty());
    CHECK(arm.faceColor[0] == 0xFFFF0000u);
    // The base body: the cylinder and the column's box, blue and the default grey.
    CHECK(robot->meshes[0].faceColor.size() == 2);
    // Written and read back as a robot of the library, then placed.
    const fs::path folder = root / "robot";
    REQUIRE(geom::writeRobotMeshes(*robot, folder.string(), &error));
    REQUIRE(io::saveRobot(robot->model, folder.string(), &error));
    const auto back = io::loadRobot(folder.string(), &error);
    REQUIRE(back);
    CHECK(back->joints.size() == 3);
    CHECK(back->joints[2].mimic == 1);
    CHECK(core::robot::flangePose(*back, {30, 50}).m[3] == Approx(core::robot::flangePose(m, {30, 50}).m[3]));
    core::Document cell(core::DocumentType::Assembly);
    const auto placed = io::placeRobot(cell, folder.string(), (root / "cell").string(), "R1", {0, 0, 0}, 0.0, &error);
    REQUIRE(placed);
    CHECK(placed->components.size() == 4);
    CHECK(placed->joints.size() == 3);
    CHECK(placed->joints[2].driver == placed->joints[1].id);
    CHECK(placed->joints[2].ratio == Approx(-0.5));
}

TEST_CASE("an assembly as a ROS 2 package: links, joints in metres and radians, Z up, read back the same") {
    const fs::path root = fs::temp_directory_path() / "ctrl3d_ros_export";
    fs::remove_all(root);
    // A base, an arm turning about the world's vertical (Y) at x = 100, a slide on it along X, a
    // wheel coupled to the arm.
    core::Document doc(core::DocumentType::Assembly);
    std::vector<core::Component> components(4);
    const char* names[] = {"Base plate", "Arm", "Slide", "Wheel"};
    for (std::size_t i = 0; i < 4; ++i) {
        components[i].id = i + 1;
        components[i].name = names[i];
        components[i].path = "part.stl";
    }
    components[0].fixed = true;
    components[1].placement = core::Transform::translation(100, 50, 0);
    components[2].placement = core::Transform::translation(300, 50, 0);
    components[3].placement = core::Transform::translation(0, 0, 200);
    REQUIRE(doc.setAssembly(components, {}));
    std::vector<core::Joint> joints;
    core::Joint turn = core::makeJoint(core::Joint::Type::Revolute, components[0], components[1], {100, 0, 0}, {0, 1, 0});
    turn.id = 1;
    turn.name = "Turn";
    turn.low = -90;
    turn.high = 90;
    core::Joint slide = core::makeJoint(core::Joint::Type::Prismatic, components[1], components[2], {300, 50, 0}, {1, 0, 0});
    slide.id = 2;
    slide.name = "Slide";
    slide.low = 0;
    slide.high = 150;
    core::Joint wheel = core::makeJoint(core::Joint::Type::Revolute, components[0], components[3], {0, 0, 200}, {0, 0, 1});
    wheel.id = 3;
    wheel.name = "Wheel";
    wheel.driver = 1;
    wheel.ratio = -2.0;
    joints = {turn, slide, wheel};
    REQUIRE(doc.setJoints(joints));
    // The built assembly: a small triangle per component, where it stands.
    geom::AssemblyResult built;
    for (std::size_t i = 0; i < 4; ++i) {
        geom::AssemblyPart part;
        part.component = components[i].id;
        part.firstVertex = built.mesh.positions.size() / 3;
        part.vertices = 3;
        part.firstTriangle = built.mesh.indices.size() / 3;
        part.triangles = 1;
        const std::array<std::array<double, 3>, 3> local{{{0, 0, 0}, {10, 0, 0}, {0, 10, 0}}};
        for (const auto& p : local) {
            const auto w = components[i].placement.apply(p);
            for (double v : w) built.mesh.positions.push_back(static_cast<float>(v));
        }
        for (std::uint32_t k = 0; k < 3; ++k) built.mesh.indices.push_back(static_cast<std::uint32_t>(part.firstVertex + k));
        built.mesh.triangleFace.push_back(0);
        built.parts.push_back(part);
    }
    geom::RosExportOptions options;
    options.name = "Test Cell";
    std::string error;
    const auto out = geom::writeRosPackage(doc, built, (root / "test_cell").string(), options, &error);
    INFO(error);
    REQUIRE(out);
    CHECK(out->links == 4);
    CHECK(out->joints == 3);
    REQUIRE(out->jointNames.size() == 3);
    CHECK(out->jointNames[0] == "Turn");
    for (const char* f : {"package.xml", "CMakeLists.txt", "launch/display.launch.py", "launch/ctrl3d_bridge.launch.py", "rviz/display.rviz",
                          "meshes/Base_plate.stl", "urdf/Test_Cell.urdf"}) {
        INFO(f);
        CHECK(fs::exists(root / "test_cell" / f));
    }
    const std::string urdf = readAll(root / "test_cell/urdf/Test_Cell.urdf");
    CHECK(urdf.find("<limit lower=\"-1.57079633\" upper=\"1.57079633\"") != std::string::npos);
    CHECK(urdf.find("<limit lower=\"0\" upper=\"0.15\"") != std::string::npos);
    CHECK(urdf.find("<mimic joint=\"Turn\" multiplier=\"-2\" offset=\"0\"/>") != std::string::npos);
    // Read back: the same chain; the turn about ROS's Z (the world's Y) at x = 0.1 m.
    const auto back = geom::readUrdf((root / "test_cell/urdf/Test_Cell.urdf").string(), {}, &error);
    REQUIRE(back);
    REQUIRE(back->model.joints.size() == 3);
    const auto& t = back->model.joints[0];
    CHECK(t.name == "Turn");
    CHECK(t.low == Approx(-90.0));
    // The arm's mesh where it was: its triangle's corner at (100, 50, 0) in the world.
    const auto poses = core::robot::linkPoses(back->model, {0.0, 0.0});
    const core::Transform yUp = core::Transform::rotation(1, 0, 0, -3.14159265358979323846 / 2.0);
    for (std::size_t b = 0; b < back->model.links.size(); ++b) {
        if (back->model.links[b] != "Arm") continue;
        const auto& mesh = back->meshes[b];
        REQUIRE(mesh.positions.size() >= 3);
        const auto corner = (yUp * poses[b]).apply({mesh.positions[0], mesh.positions[1], mesh.positions[2]});
        CHECK(corner[0] == Approx(100.0).margin(1e-3));
        CHECK(corner[1] == Approx(50.0).margin(1e-3));
        CHECK(corner[2] == Approx(0.0).margin(1e-3));
    }
    // At 30 degrees the slide's triangle turns with the arm about the vertical through x = 100.
    const auto turned = core::robot::linkPoses(back->model, {30.0, 0.0});
    for (std::size_t b = 0; b < back->model.links.size(); ++b) {
        if (back->model.links[b] != "Slide") continue;
        const auto& mesh = back->meshes[b];
        const auto c = (yUp * turned[b]).apply({mesh.positions[0], mesh.positions[1], mesh.positions[2]});
        const double a = 30.0 * 3.14159265358979323846 / 180.0;
        CHECK(c[0] == Approx(100.0 + 200.0 * std::cos(a)).margin(1e-3));
        CHECK(c[2] == Approx(-200.0 * std::sin(a)).margin(1e-3));
    }
    fs::remove_all(root);
}
