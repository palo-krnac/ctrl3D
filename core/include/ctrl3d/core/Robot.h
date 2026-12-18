#pragma once

// Industrial robots (R9): a robot's chain of links and joints as its maker's description gives it
// (from the ROS-Industrial packages: origins in mm and degrees, axes, limits, speeds; passive
// linkage joints following an axis), where its links stand for given axis values (forward
// kinematics), and the axis values that bring its tool to a pose (inverse kinematics: damped least
// squares, from a seed, within the limits).

#include <array>
#include <optional>
#include <string>
#include <vector>

#include "ctrl3d/core/Assembly.h"

namespace ctrl3d::core::robot {

struct RobotJoint {
    std::string name;  // A1... (KUKA), J1... (FANUC), axis 1... (ABB); linkage n for a passive one
    std::string urdf;  // its name in the robot's URDF (joint_a1...), for ROS
    bool revolute = true;
    int parent = 0, child = 1;  // links
    std::array<double, 3> xyz{};  // the child's frame in the parent's, mm
    std::array<double, 3> rpy{};  // degrees, roll pitch yaw (URDF: Rz Ry Rx)
    std::array<double, 3> axis{0, 0, 1};
    double low = -180.0, high = 180.0, speed = 0.0;  // degrees (mm) and per second
    int mimic = -1;  // a passive joint: the joint it follows, value = offset + ratio x that one's
    double mimicRatio = 1.0, mimicOffset = 0.0;
};

// A delta (parallel) robot: three arms on motors round the vertical at 120 degrees (the first
// along +X), each a parallelogram of two rods down to a platform that stays level; a fourth axis
// can turn the flange under it. Its links: 0 the base, 1-3 the upper arms, 4-9 the rods (two an
// arm), 10 the platform, 11 the flange (with a fourth axis). Motor angle 0: the arm level,
// pointing out; more turns it down.
struct DeltaGeometry {
    double baseRadius = 150.0;      // the motors' axes from the middle, mm
    double platformRadius = 50.0;   // the rods' lower ends from the platform's middle
    double upperArm = 300.0, lowerArm = 700.0;
    double rodGap = 60.0;           // between the two rods of an arm
    double height = 1000.0;         // the motors' axes over the base frame
    double flangeDrop = 40.0;       // the flange under the platform's middle
    bool fourth = true;
};

struct RobotModel {
    std::string id, maker, name, licence, source, notice;
    std::optional<DeltaGeometry> delta;  // a parallel robot: its geometry, not its joints, places its links
    double payload = 0.0, reach = 0.0;  // kg, mm
    std::vector<std::string> links, meshes;  // each link's name and mesh file
    std::vector<RobotJoint> joints;
    int flangeLink = -1;
    Transform flange;  // in its link
    // The axes: the joints that are not passive, in order.
    std::vector<int> axes() const;
};

// A delta robot's platform middle for its motor angles (nullopt where the rods cannot reach), and
// the motor angles that put it at a point (nullopt out of reach).
std::optional<std::array<double, 3>> deltaPlatform(const DeltaGeometry& delta, const std::array<double, 3>& motors);
std::optional<std::array<double, 3>> deltaMotors(const DeltaGeometry& delta, const std::array<double, 3>& platform);
// Where each link stands in the robot's base frame for the axes' values (degrees, mm).
std::vector<Transform> linkPoses(const RobotModel& robot, const std::vector<double>& axes);
// The flange's pose, and the tool's (the flange times 'tool').
Transform flangePose(const RobotModel& robot, const std::vector<double>& axes);
// The value of every joint (the passive ones following) for the axes' values.
std::vector<double> jointValues(const RobotModel& robot, const std::vector<double>& axes);

struct IkResult {
    bool reached = false;
    std::vector<double> axes;
    double positionError = 0.0, angleError = 0.0;  // mm, degrees
    bool atLimit = false;
};
// The axes that bring the tool ('tool' on the flange) to 'target' (in the base frame), starting
// from 'seed' (the nearest solution to it): position within 0.01 mm and orientation within
// 0.01 degrees, or only the position when 'positionOnly'.
IkResult inverse(const RobotModel& robot, const Transform& target, const std::vector<double>& seed, const Transform& tool = Transform{},
                 bool positionOnly = false);
// An arm's configuration: the wrist in front of axis 1 or behind it (over its head), the elbow over
// the line from shoulder to wrist or under it, the wrist flipped (axis 5 the other way). KUKA's
// Status, ABB's cf, FANUC's F/N U/D T/B say the same.
struct ArmConfig {
    bool front = true;
    bool elbowUp = true;
    bool flip = false;
    bool operator==(const ArmConfig&) const = default;
};
ArmConfig armConfig(const RobotModel& robot, const std::vector<double>& axes);
std::string configText(const ArmConfig& config);  // "front, elbow up, no flip"
// From such a text: "back", "elbow down", "flip" in any order, the rest as in 'base'.
ArmConfig configFromText(const std::string& text, ArmConfig base = {});
// Every configuration that reaches the target, each solution nearest the seed, the nearest first
// (a delta robot has one).
std::vector<IkResult> inverseAll(const RobotModel& robot, const Transform& target, const std::vector<double>& seed, const Transform& tool = Transform{});
// The solution in a given configuration (nullopt where it does not reach in it).
std::optional<IkResult> inverseIn(const RobotModel& robot, const Transform& target, const std::vector<double>& seed, const ArmConfig& config,
                                  const Transform& tool = Transform{});
// How close the axes are to a singularity: the smallest singular value of the Jacobian, relative.
double manipulability(const RobotModel& robot, const std::vector<double>& axes, const Transform& tool = Transform{});

// A rotation from roll, pitch, yaw in degrees (Rz(yaw) Ry(pitch) Rx(roll)) and back; and the
// ABC angles KUKA uses (A about Z, B about Y, C about X: the same order, yaw pitch roll).
Transform fromRpy(double x, double y, double z, double roll, double pitch, double yaw);
std::array<double, 3> toRpy(const Transform& t);

}  // namespace ctrl3d::core::robot
