#pragma once

// A G-code job kept in an assembly: the program, its dialect, the machine it runs on and how the
// machine's axes move the assembly - each axis a joint (joint = offset + scale x axis). Its run is a
// motion study's timeline: the joints through the program in time, the line being executed in
// every frame.

#include <array>
#include <optional>
#include <string>
#include <vector>

#include "ctrl3d/core/Assembly.h"
#include "ctrl3d/core/GCode.h"
#include "ctrl3d/core/MotionStudy.h"

namespace ctrl3d::core::gcode {

struct AxisJoint {
    int axis = 0;  // X Y Z A B C E
    JointId joint = 0;
    double scale = 1.0, offset = 0.0;
};

struct Job {
    std::string name = "G-code";
    Dialect dialect = Dialect::LinuxCNC;
    std::string text;
    Machine machine;
    std::vector<AxisJoint> axes;
    // The tool's tip: a point of a component (its own coordinates), for the toolpath in the world.
    ComponentId tool = 0;
    std::array<double, 3> tip{0, 0, 0};
};

std::string jobText(const Job& job);
std::optional<Job> jobFromText(const std::string& text);
constexpr const char* kJobProperty = "G-code ";

// The machine as the joints limit it: an axis bound to a joint whose travel is not given takes the
// joint's (low..high through scale and offset).
Machine machineOf(const Job& job, const std::vector<Joint>& joints);
// The job's run and its frames every 1/fps: the bound joints, the line, the path speed.
struct JobRun {
    Program program;
    Run run;
    study::Timeline timeline;
};
JobRun jobRun(const Job& job, const std::vector<Joint>& joints, double fps = 30.0);

}  // namespace ctrl3d::core::gcode
