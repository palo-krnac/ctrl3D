#pragma once

// A robot's program (R9): points taught as axis values, and the steps that move between them as
// robot controllers do - PTP (every axis at once, synchronised, at a share of its top speed), LIN
// (the tool on a straight line at a speed in mm/s, its turn going over evenly), CIRC (the tool on
// the arc through a via point) - with approximation (the corner rounded: the next move starts
// before the last one ends), waits, outputs, and the tool gripping and releasing a part. Run, it
// gives the axes over time and where it fails (a point out of reach, an axis at its limit, too
// fast); written out, it is a KUKA KRL, ABB RAPID or FANUC TP program.

#include <array>
#include <optional>
#include <string>
#include <vector>

#include "ctrl3d/core/Robot.h"

namespace ctrl3d::core::robot {

struct ProgramPoint {
    std::string name;          // P1...
    std::vector<double> axes;  // degrees (mm for a linear axis), the robot's axes in order
};

enum class StepType { PTP, LIN, CIRC, Wait, Grip, Release, Output };
const char* toString(StepType type);
bool stepTypeFromString(const std::string& text, StepType& type);

struct ProgramStep {
    StepType type = StepType::PTP;
    std::string point;   // the target
    std::string via;     // CIRC: the point the arc goes through
    double speed = 100;  // PTP: % of the axes' top speed; LIN and CIRC: mm/s
    double blend = 0;    // approximation distance, mm (0: stop exactly)
    double seconds = 0;  // Wait
    std::string part;    // Grip: the component the tool takes (by name)
    int output = 1;      // Output, Grip and Release: the output's number (Grip sets it, Release clears it)
    bool value = true;   // Output
    std::string comment;
};

struct Program {
    std::string name = "Main";
    std::string robot = "R1";
    Transform tool;          // the tool's frame on the flange (its TCP)
    double accel = 100.0;    // % of the axes' acceleration
    double linearAccel = 2000.0;  // mm/s2 for LIN and CIRC
    std::vector<ProgramPoint> points;
    std::vector<ProgramStep> steps;

    const ProgramPoint* find(const std::string& name) const;
};

struct ProgramSample {
    double t = 0.0;
    std::vector<double> axes;
    int step = -1;  // the step moving then
};
struct ProgramEvent {
    double t = 0.0;
    int step = 0;
    StepType type = StepType::Output;
    std::string part;
    int output = 0;
    bool value = false;
};
struct ProgramRun {
    std::vector<ProgramSample> samples;  // every dt
    std::vector<ProgramEvent> events;
    std::vector<double> stepStart, stepEnd;  // each step's times
    double duration = 0.0;
    bool ok = true;  // it runs to the end
    std::vector<std::string> problems, warnings;
    // The axes at time t (between the samples).
    std::vector<double> axesAt(double t) const;
};

// Runs the program from 'start' (the axes where the robot stands), a sample every 'dt' s.
ProgramRun runProgram(const RobotModel& robot, const Program& program, const std::vector<double>& start, double dt = 0.01);

// The robot's reach in its base's XZ plane (A1 at 0, the wrist straight): the outer and inner
// edges of where the flange (or the tool) can be, mm, as closed polylines.
struct ReachEnvelope {
    std::vector<std::array<double, 2>> outer, inner;
    double reach = 0.0;  // the farthest from the first axis, mm
};
ReachEnvelope reachEnvelope(const RobotModel& robot, const Transform& tool = Transform{}, int steps = 90);

std::string programText(const Program& program);
std::optional<Program> programFromText(const std::string& text);
constexpr const char* kProgramProperty = "RobotProgram ";

// The program for the robot's own controller: KUKA KRL (.src and .dat), ABB RAPID (.mod), FANUC
// TP (.ls). Points are the taught axes for PTP and the tool's poses in the robot's base for LIN and
// CIRC. FANUC's J3 is given against the horizontal: J3 + 'j23' x J2 (1 for most of its arms).
struct ControllerFiles {
    std::vector<std::pair<std::string, std::string>> files;  // name, text
    std::vector<std::string> notes;
};
ControllerFiles krlProgram(const RobotModel& robot, const Program& program);
ControllerFiles rapidProgram(const RobotModel& robot, const Program& program);
ControllerFiles tpProgram(const RobotModel& robot, const Program& program, double j23 = 1.0);
// Universal Robots URScript (.script; poses in UR's base frame, turned half round from ROS's base_link),
// Yaskawa INFORM (.JBI, robot coordinates), Staubli VAL3 (an application: .pjx, start.pgx, .dtx),
// Kawasaki AS (.as, OAT angles).
ControllerFiles urProgram(const RobotModel& robot, const Program& program);
ControllerFiles informProgram(const RobotModel& robot, const Program& program);
ControllerFiles val3Program(const RobotModel& robot, const Program& program);
ControllerFiles asProgram(const RobotModel& robot, const Program& program);
// The language a maker's robots speak: krl, rapid, tp, urscript, inform, val3, as.
std::string controllerFormat(const std::string& maker);
ControllerFiles controllerProgram(const std::string& format, const RobotModel& robot, const Program& program, double j23 = 1.0);

}  // namespace ctrl3d::core::robot
