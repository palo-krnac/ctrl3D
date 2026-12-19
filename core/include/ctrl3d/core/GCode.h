#pragma once

// G-code (R8): a CNC program read the way a controller reads it (ISO 6983 / RS-274 as LinuxCNC and
// Fanuc read it, or Marlin's 3D-printer dialect), planned the way a controller moves it (each
// axis's speed, acceleration and jerk, corners taken at the speed that keeps the path within its
// tolerance, the speeds looked ahead so every stop can be made) and stepped through in time.
//
// Coordinates are millimetres (inches converted), rotary axes degrees; times seconds.

#include <array>
#include <optional>
#include <string>
#include <vector>

namespace ctrl3d::core::gcode {

// The axes a program may name, in this order everywhere: X Y Z A B C and a printer's extruder E.
constexpr int kAxes = 7;
using Point = std::array<double, kAxes>;
const char* axisName(int axis);  // "X"...
int axisIndex(char letter);      // -1: not an axis

enum class Dialect { LinuxCNC, Fanuc, Marlin };
const char* dialectName(Dialect d);
std::optional<Dialect> dialectFrom(const std::string& name);

// What the program does, move by move.
struct Move {
    enum class Kind { Rapid, Feed, ArcCW, ArcCCW, Dwell };
    Kind kind = Kind::Feed;
    Point from{}, to{};
    // An arc: its centre in the plane (the plane's first and second axis), its plane (17 XY, 18 ZX,
    // 19 YZ) and the full turns beyond the first (a P word).
    std::array<double, 2> center{0, 0};
    int plane = 17;
    int turns = 0;
    double feed = 0.0;     // mm/s for a feed (a rapid: the machine's rapid)
    double seconds = 0.0;  // a dwell
    int line = 0;          // 1-based line of the program
    int tool = 0;
    double spindle = 0.0;  // rpm, + clockwise (M3), - counter-clockwise (M4), 0 stopped
    bool coolant = false;
};

struct Program {
    Dialect dialect = Dialect::LinuxCNC;
    std::vector<Move> moves;
    std::vector<std::string> lines;     // the program's text, line by line
    std::vector<std::string> problems;  // what cannot run: "line 12: ..."
    std::vector<std::string> warnings;  // what is read past: an unknown word, a code not carried
    Point low{}, high{};                // the moves' bounds (in the machine's coordinates)
    bool hasBounds = false;
};

// Reads a program. Known: G0 G1 G2 G3 (I J K or R, P turns), G4, G10 L2 (work offsets), G17-G19,
// G20/G21, G28 (Marlin: home the axes named; else through the point named to 0), G53, G54-G59,
// G90/G91, G90.1/G91.1, G92 (G92.1), G94, F, S, T, M0 M1 M2 M30, M3 M4 M5, M6, M7 M8 M9, and Marlin's
// E axis with M82/M83 and the temperatures and fans it waits for or sets (read past).
Program parse(const std::string& text, Dialect dialect = Dialect::LinuxCNC);

// The machine the program runs on: per axis its limits of speed (mm/s or deg/s), acceleration
// (mm/s^2) and jerk (mm/s^3; 0 = no jerk limit), its travel (low..high, equal = none) and the mass it
// moves (kg; with 'friction' N it gives the force the axis needs).
struct Axis {
    double speed = 200.0, accel = 2000.0, jerk = 0.0;
    double low = 0.0, high = 0.0;
    double mass = 0.0, friction = 0.0;
};
struct Machine {
    std::array<Axis, kAxes> axes{};
    double rapid = 0.0;              // the rapid's path speed, mm/s (0: each axis at its own top speed)
    double arcTolerance = 0.01;      // mm, the chord's error when an arc becomes lines
    double cornerTolerance = 0.02;   // mm, how far a corner taken at speed may leave the path
};

// The program in time: the path as short lines with the speed planned at their ends, and samples
// of the axes along it.
struct Sample {
    double t = 0.0;
    Point at{};
    double speed = 0.0;  // the path speed, mm/s
    int line = 0;        // the program line being executed
};
struct AxisLoad {
    double speed = 0.0, accel = 0.0, force = 0.0;  // the largest, absolute
    double low = 0.0, high = 0.0;                   // where it went
};
struct Run {
    double duration = 0.0;
    std::vector<Sample> samples;  // every 'dt'
    std::vector<std::pair<int, double>> lineStart;  // when each executed line starts (line, t)
    std::array<AxisLoad, kAxes> loads{};
    std::array<bool, kAxes> used{};
    std::vector<std::string> overtravel;  // "line 14: X 312.5 beyond 300"
    double feedTime = 0.0, rapidTime = 0.0, dwellTime = 0.0, distance = 0.0;
    std::vector<std::string> problems;
};
// Plans the program on the machine and samples it every 'dt' seconds (the planning itself at 1 ms).
Run plan(const Program& program, const Machine& machine, double dt = 0.01);
// Where the axes are at time t (between samples, interpolated), and the line then.
Sample at(const Run& run, double t);
// When a program line has been executed (its moves done): the time, -1 if it does not move.
double lineEnd(const Run& run, int line);

}  // namespace ctrl3d::core::gcode
