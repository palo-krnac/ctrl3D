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

struct RobotModel {
    std::string id, maker, name, licence, source, notice;
    double payload = 0.0, reach = 0.0;  // kg, mm
    std::vector<std::string> links, meshes;  // each link's name and mesh file
    std::vector<RobotJoint> joints;
    int flangeLink = -1;
    Transform flange;  // in its link
    // The axes: the joints that are not passive, in order.
    std::vector<int> axes() const;
};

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
// How close the axes are to a singularity: the smallest singular value of the Jacobian, relative.
double manipulability(const RobotModel& robot, const std::vector<double>& axes, const Transform& tool = Transform{});

// A rotation from roll, pitch, yaw in degrees (Rz(yaw) Ry(pitch) Rx(roll)) and back; and the
// ABC angles KUKA uses (A about Z, B about Y, C about X: the same order, yaw pitch roll).
Transform fromRpy(double x, double y, double z, double roll, double pitch, double yaw);
std::array<double, 3> toRpy(const Transform& t);

}  // namespace ctrl3d::core::robot
