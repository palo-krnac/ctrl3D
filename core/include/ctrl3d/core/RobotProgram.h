#pragma once

// A robot's program (R9): points taught as axis values, and the steps that move between them as
// robot controllers do - PTP (every axis at once, synchronised, at a share of its top speed), LIN
// (the tool on a straight line at a speed in mm/s, its turn going over evenly), CIRC (the tool on
// the arc through a via point) - with approximation (the corner rounded: the next move starts
// before the last one ends), waits, outputs, and the tool gripping and releasing a part. Run, it
// gives the axes over time and where it fails (a point out of reach, an axis at its limit, too
// fast); written out, it is a KUKA KRL, ABB RAPID or FANUC TP program.

#include <array>
#include <functional>
#include <optional>
#include <string>
#include <vector>

#include "ctrl3d/core/Robot.h"

namespace ctrl3d::core::robot {

struct ProgramPoint {
    std::string name;          // P1...
    std::vector<double> axes;  // degrees (mm for a linear axis), the robot's axes in order
    // A Cartesian target: the tool's pose in a work frame ('frame': a named one of the program's
    // 'bases', empty its own 'base'). Moving the frame (or measuring it again) moves the point: its
    // axes are solved again, in the same arm configuration.
    bool cartesian = false;
    std::string frame;
    Transform pose;
};

// Message: a line for the operator; Pause: the robot stops until the operator goes on; WaitInput:
// waits for an input ('output' its number, 'value' the state); Call: runs another program of the
// same robot ('text' its name) and comes back. Show and Hide: a part ('part', by name) appears or
// goes in the simulation (a part fed in, a part taken away) - nothing for the controller. Place: a
// part put somewhere in the simulation ('text' "x y z a b c", mm and degrees about X Y Z; 'value'
// true: moved by that from where it is). Home: PTP to the program's point HOME (all axes 0 without
// one).
enum class StepType { PTP, LIN, CIRC, Wait, Grip, Release, Output, Message, Pause, WaitInput, Call, Show, Hide, Place, Home };
const char* toString(StepType type);
bool stepTypeFromString(const std::string& text, StepType& type);

struct ProgramStep {
    StepType type = StepType::PTP;
    std::string point;   // the target
    std::string via;     // CIRC: the point the arc goes through
    double speed = 100;  // PTP: % of the axes' top speed; LIN and CIRC: mm/s
    double blend = 0;    // approximation distance, mm (0: stop exactly)
    double seconds = 0;  // Wait; Pause and WaitInput: how long the simulation takes for them (the operator, the signal)
    std::string part;    // Grip: the component the tool takes (by name)
    int output = 1;      // Output, Grip and Release: the output's number (Grip sets it, Release clears it)
    bool value = true;   // Output
    std::string comment;
    std::string text;    // Message and Pause: the text shown; Call: the program called
    std::string tool;    // the named tool this move goes with (empty: the program's own)
    std::string base;    // and the named work frame
};

// A named tool (its TCP on the flange) or work frame (in the robot's base): TOOL_DATA[n] and
// BASE_DATA[n], tooldata and wobjdata, UTOOL and UFRAME.
struct NamedFrame {
    std::string name;
    Transform frame;
};

// An axis of the cell moving with the robot: a rail it rides on, or a positioner (a turntable, a
// tilting table) its work turns on - an assembly joint, its axis in the robot's base as it stands
// with every external axis at 0. Points then carry its value after the robot's axes (E1, E2...);
// LIN and CIRC go straight or round relative to the work (the positioner's frame), the robot and
// the axes moving together.
struct ExternalAxis {
    std::string name;  // its joint in the assembly
    bool revolute = false;
    bool carriesRobot = true;  // a rail; false: a positioner
    std::array<double, 3> point{}, direction{1, 0, 0};
    double low = -1e9, high = 1e9, speed = 0.0;  // mm or degrees, and per second (0: 500 mm/s, 90 degrees/s)
};
struct ExternalRef {
    std::string joint;
    bool rail = true;
};

struct Program {
    std::string name = "Main";
    std::string robot = "R1";
    Transform tool;          // the tool's frame on the flange (its TCP)
    Transform base;          // the work frame (base, work object, user frame) in the robot's base
    double accel = 100.0;    // % of the axes' acceleration
    double linearAccel = 2000.0;  // mm/s2 for LIN and CIRC
    std::vector<ProgramPoint> points;
    std::vector<ProgramStep> steps;
    std::vector<ExternalRef> externals;  // joints of the assembly that move with the robot
    std::vector<NamedFrame> tools;       // more tools than 'tool', steps choosing them by name
    std::vector<NamedFrame> bases;       // more work frames than 'base'

    const ProgramPoint* find(const std::string& name) const;
    // The tool and work frame a step goes with (the program's own when it names none or one not there).
    const Transform& toolOf(const ProgramStep& step) const;
    const Transform& baseOf(const ProgramStep& step) const;
    // The tool and frame a point is written with: those of the first LIN or CIRC that goes to it or
    // through it (else the program's own).
    const Transform& pointTool(const std::string& point) const;
    const Transform& pointBase(const std::string& point) const;
};

// The work frame a Cartesian point is in (the program's own base when it names none or one not there).
const Transform& frameOf(const Program& p, const std::string& frame);
// The axes of every Cartesian point solved again from its pose in its frame (after a frame, the
// base or the tool changed); the robot's axes only, external axes kept. Returns the points it no
// longer reaches (they keep their axes).
std::vector<std::string> solveFramedPoints(const RobotModel& robot, Program& p);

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
    std::string text;  // Message, Pause, Call
};
// A conveyor in the simulation: it carries its parts along 'direction' (the assembly's, unit) at
// 'speed' mm/s while output 'output' is on (0: always), the first of them as far as 'travel' mm
// from where it stands, the others queued behind it 'pitch' apart; input 'sensor' is on while a
// part stands at the end. A part a robot takes leaves it; a part shown later comes onto it.
struct ConveyorPart {
    std::string name;
    double s = 0.0;  // where it stands now: mm along the direction, the end stop at 0
};
struct ConveyorSetup {
    std::string name;
    std::array<double, 3> direction{1, 0, 0};
    double speed = 200.0;
    double pitch = 100.0;
    int output = 0;
    int sensor = 0;
    std::vector<ConveyorPart> parts;
    // A feeder: its parts (copies standing where the first goes on) put on one after another,
    // every 'feed' seconds while it runs and the place is clear; 0: all on from the start.
    double feed = 0.0;
};
// How a part went along a conveyor: its 's' at times (straight between them); when it was on the
// belt (shown) and when not; one a robot put down on it: from where ('dropT' >= 0, 'dropS').
struct ConveyorTrack {
    std::string part;
    std::array<double, 3> direction{1, 0, 0};
    double s0 = 0.0;
    std::vector<std::pair<double, double>> keys;  // t, s
    std::vector<std::pair<double, bool>> shown;   // t, there or not (a feeder's parts)
    double dropT = -1.0, dropS = 0.0;
    double at(double t) const;
};
// Where a part a robot lets go comes down on a conveyor: the conveyor's index and the part's 's'
// there, from the robot's axes then (the assembly knows where the belts are).
using DropOnto = std::function<std::optional<std::pair<std::size_t, double>>(const std::string& part, const std::vector<double>& axes)>;

struct ProgramRun {
    std::vector<ProgramSample> samples;  // every dt
    std::vector<ProgramEvent> events;
    std::vector<double> stepStart, stepEnd;  // each step's times
    double duration = 0.0;
    bool ok = true;  // it runs to the end
    std::vector<std::string> problems, warnings;
    std::vector<ConveyorTrack> conveyed;  // the parts the conveyors moved
    // The axes at time t (between the samples).
    std::vector<double> axesAt(double t) const;
};

// Where a run's time goes, step by step: each step's start, end and share of the cycle, the tool's
// way along it (LIN and CIRC, mm) and its mean speed; the cycle split into moving, waiting (WAIT,
// a signal, the operator), switching (outputs, gripping) and called programs; the slowest steps.
struct CycleRow {
    int step = 0;  // 1...
    std::string type, target, comment, kind;  // kind: move, wait, switch, call, other
    double start = 0, end = 0, seconds = 0, share = 0;  // share of the cycle, 0..1
    double distance = 0, speed = 0;  // mm and mm/s of the tool (LIN, CIRC)
};
struct CycleReport {
    std::vector<CycleRow> rows;
    double total = 0, moving = 0, waiting = 0, switching = 0, calling = 0;
    std::vector<int> slowest;  // step numbers, the longest first (up to 5)
};
CycleReport cycleReport(const RobotModel& robot, const Program& program, const ProgramRun& run);
std::string cycleCsv(const CycleReport& report);  // a line per step, ';' between fields

// Runs the program from 'start' (the axes where the robot stands, then its external axes'), a
// sample every 'dt' s; 'externals' the geometry of the program's external axes, in its order.
ProgramRun runProgram(const RobotModel& robot, const Program& program, const std::vector<double>& start, double dt = 0.01,
                      const std::vector<ExternalAxis>& externals = {}, const std::vector<ConveyorSetup>& conveyors = {},
                      const DropOnto& drop = {});
// The same run, the programs it calls ('library': the robot's programs) run where they are called.
// Steps, their times and events stay the caller's: a call's step spans what it called.
ProgramRun runProgram(const RobotModel& robot, const Program& program, const std::vector<Program>& library, const std::vector<double>& start,
                      double dt = 0.01, const std::vector<ExternalAxis>& externals = {}, const std::vector<ConveyorSetup>& conveyors = {},
                      const DropOnto& drop = {});
// The program with its HOME steps as PTP moves to its point HOME (added at all axes 0 when it has none).
Program withHome(const Program& program, std::size_t axes);

// The conveyors of a cell as the program runs: outputs switch them, a robot takes parts off,
// parts appear; inputs read their sensors.
class ConveyorSim {
public:
    explicit ConveyorSim(std::vector<ConveyorSetup> conveyors);
    // Runs them on to time t.
    void advance(double t);
    void setOutput(int output, bool on, double t);
    void take(const std::string& part, double t);
    void show(const std::string& part, bool shown, double t);
    // A part put down on belt 'belt' at 's' (a robot let it go there).
    void drop(const std::string& part, std::size_t belt, double s, double t);
    // Whether input n is on now, and whether a sensor reads it at all.
    bool input(int n) const;
    bool hasSensor(int n) const;
    // When input n will be 'value' from time t on (as things stand), or nullopt within 'limit' s.
    std::optional<double> whenInput(int n, bool value, double t, double limit) const;
    std::vector<ConveyorTrack> tracks() const;

private:
    struct Part {
        std::string name;
        double s = 0.0, s0 = 0.0;
        bool on = true;  // on the belt (shown, not taken)
        std::vector<std::pair<double, double>> keys;
        std::vector<std::pair<double, bool>> shown;
        bool waiting = false;  // a feeder's, not fed in yet
        double dropT = -1.0, dropS = 0.0;
    };
    struct Belt {
        ConveyorSetup setup;
        bool running = false;
        std::vector<Part> parts;
        double nextFeed = 0.0;
    };
    std::vector<Belt> m_belts;
    std::vector<bool> m_outputs = std::vector<bool>(256, false);
    double m_t = 0.0;
};
// The program with every call replaced by what it calls (points, tools and frames of a called
// program prefixed "<name>."); 'origin' says for each step which step of 'program' it came from.
Program expandCalls(const Program& program, const std::vector<Program>& library, std::vector<int>* origin = nullptr,
                    std::vector<std::string>* problems = nullptr);

// Where the tool is relative to the work: the robot's base at every external axis at 0, a
// positioner's turn taken back - for the robot's axes and then the external axes' values.
Transform toolInWork(const RobotModel& robot, const Program& program, const std::vector<double>& axes, const std::vector<ExternalAxis>& externals);
Transform toolInWork(const RobotModel& robot, const Transform& tool, const std::vector<double>& axes, const std::vector<ExternalAxis>& externals);

// A path for the tool (a weld, a bead of glue, an edge to deburr) added to the program: each point
// of it a program point with the tool's Z into the surface (against the normal), its X along the
// path, then tilted - 'lead' about the tool's Y (pushing or dragging), 'work' about its X (the work
// angle), 'spin' about its Z; an approach point 'approach' mm off the first and a retract one off
// the last; PTP to the approach, LIN along the path. Positions and normals in the robot's base, mm.
struct CurveSettings {
    double speed = 100.0;     // mm/s along the path
    double blend = 0.0;       // mm between its points
    double approach = 50.0;   // mm off the surface before and after (0: none)
    double standoff = 0.0;    // mm the tool's point stays off the surface along the path
    double approachSpeed = 50.0;  // % for the PTP to the approach point
    double lead = 0.0, work = 0.0, spin = 0.0;  // degrees
    // The turn about the tool's Z chosen so that the wrist stays farthest from a singularity
    // ('spin' added to it), as path optimisation does.
    bool optimiseSpin = true;
    std::string prefix = "C1_";
    std::vector<double> externals;  // the external axes' values the path is made at
    std::vector<std::array<double, 3>> along;  // the tool's X at each point (else from its neighbours)
};
struct CurveAdded {
    int points = 0, steps = 0;
    double spin = 0.0;            // the turn about the tool's Z used, degrees
    double manipulability = 0.0;  // the least along the path (0: at a singularity)
    std::vector<std::string> problems;
};
// (Each point gets 'settings.externals', the external axes' values, after its robot axes.)
CurveAdded addCurve(const RobotModel& robot, Program& program, const std::vector<std::array<double, 3>>& positions,
                    const std::vector<std::array<double, 3>>& normals, const std::vector<double>& seed, const CurveSettings& settings);
// The tool's pose on a surface: its Z against the normal, X along 'along' (or any), turned as set.
Transform surfacePose(const std::array<double, 3>& position, const std::array<double, 3>& normal, const std::array<double, 3>& along, double lead = 0.0,
                      double work = 0.0, double spin = 0.0);
// Point work (drilling, riveting, screwing, spot welding): at each position the tool comes square to
// the surface (its Z against the normal) to 'approach' mm off it (PTP for the first, LIN between
// points 'traverse' mm off the surface), goes in 'depth' mm at 'speed' mm/s, waits 'dwell' s, the
// 'output' on there (0: none; the spindle, the rivet gun - off again after), and back out. 'order'
// nearest: the points reordered nearest-next from the first. Names <prefix>1, <prefix>1_UP...
struct PointWorkSettings {
    double approach = 30.0;  // mm off the surface over each point
    double depth = 0.0;      // mm into it (a drill's depth; 0: to the surface)
    double speed = 20.0;     // mm/s in and out
    double travelSpeed = 300.0;  // mm/s between points
    double dwell = 0.0;      // s at the bottom
    int output = 0;          // switched on at the bottom, off before leaving (0: none)
    bool nearest = true;     // reorder nearest-next
    double spin = 0.0;       // degrees about the tool's Z
    std::string prefix = "H1_";
    std::vector<double> externals;
};
CurveAdded addPointWork(const RobotModel& robot, Program& program, std::vector<std::array<double, 3>> positions, std::vector<std::array<double, 3>> normals,
                        const std::vector<double>& seed, const PointWorkSettings& settings);
// A prefix for new point work: H1_, H2_... (the first not in the program).
std::string nextPointWorkPrefix(const Program& program);

// Robot machining and 3D printing from G-code (a CAM's or a slicer's): G0, G1, G2 and G3 (arcs in
// XY, by I J or R, in pieces at most 'arcPiece' mm long), G90/G91, G20/G21, F (mm/min), E (M82/M83),
// M3/M4/M5 (the spindle). Each move's end in the program's work frame, mm; the tool there with its Z
// down the frame's Z (into the work).
struct GcodeMove {
    std::array<double, 3> position{};
    double speed = 0.0;      // mm/s (0: rapid)
    bool rapid = false;
    bool working = false;    // the spindle on or extruding on the way there
};
std::vector<GcodeMove> parseGcode(const std::string& text, std::string* error = nullptr, double arcPiece = 1.0);
struct GcodeSettings {
    std::string frame;            // the work frame (a named one; empty: the program's base)
    double rapidSpeed = 500.0;    // mm/s for G0
    double blend = 0.5;           // mm between the moves
    double spin = 0.0;            // degrees about the tool's Z
    int output = 0;               // on while the spindle turns / the printer extrudes (0: none)
    double minimumStep = 0.2;     // mm: moves shorter than this merged into the next
    std::string prefix = "G1_";
    std::vector<double> externals;
};
CurveAdded addGcode(const RobotModel& robot, Program& program, const std::vector<GcodeMove>& moves, const std::vector<double>& seed, const GcodeSettings& settings);
std::string nextGcodePrefix(const Program& program);

// Points from a CSV file (a curve from CAM, a measuring arm, a spreadsheet): a line "x, y, z" or
// "x, y, z, i, j, k" (the surface's normal there) each - separated by commas, semicolons, tabs or
// spaces; a header line, empty lines and lines starting with # skipped. Normals are given for every
// point or for none. Returns false (and why) when there are no points or a line has too few numbers.
struct CsvCurve {
    std::vector<std::array<double, 3>> positions, normals;
};
std::optional<CsvCurve> curveFromCsv(const std::string& text, std::string* error = nullptr);
// A prefix for a new path's points: C1_, C2_... (the first not in the program).
std::string nextCurvePrefix(const Program& program);
// A weld's weave: the path swung across itself (in the surface, square to the path) 'amplitude' mm
// each side, once every 'wavelength' mm along it - zigzag, sine, circle (loops along the path) or
// triangle (a zigzag that also steps back), 'dwell' points kept at the sides. Positions and normals
// as for addCurve, resampled.
struct Weave {
    std::string pattern = "zigzag";
    double amplitude = 2.0;
    double wavelength = 5.0;
    int pointsPerWave = 8;  // sine and circle
};
// 'tangents' gets the path's own direction at each new point (the tool's X along it, not swinging).
void weavePath(std::vector<std::array<double, 3>>& positions, std::vector<std::array<double, 3>>& normals, const Weave& weave,
               std::vector<std::array<double, 3>>* tangents = nullptr);

// The robot's reach in its base's XZ plane (A1 at 0, the wrist straight): the outer and inner
// edges of where the flange (or the tool) can be, mm, as closed polylines.
struct ReachEnvelope {
    std::vector<std::array<double, 2>> outer, inner;
    double reach = 0.0;  // the farthest from the first axis, mm
};
ReachEnvelope reachEnvelope(const RobotModel& robot, const Transform& tool = Transform{}, int steps = 90);

// Tool calibration, the 4-point way: the tool's tip touched to one fixed point from 4 or more
// flange poses turned differently. Gives the tip on the flange (the TCP's X Y Z), the touched
// point in the robot's base, and how far each pose misses it.
struct TcpCalibration {
    bool ok = false;
    std::array<double, 3> tcp{0, 0, 0};    // on the flange, mm
    std::array<double, 3> point{0, 0, 0};  // the touched point, in the robot's base
    std::vector<double> errors;            // mm, each pose
    double maxError = 0.0;
    double spread = 0.0;                   // the largest turn between two poses, degrees
    std::string problem;
};
TcpCalibration calibrateTcp(const std::vector<Transform>& flanges);

// A frame from 3 points, the 3-point way: its origin, a point on its +X axis, a point on the +Y
// side of its XY plane. Z = X x Y. nullopt when the points are on one line.
std::optional<Transform> frameFrom3Points(const std::array<double, 3>& origin, const std::array<double, 3>& onX,
                                          const std::array<double, 3>& inXY);

// A way between two sets of axes that touches nothing (RRT-Connect in the axes, then shortened):
// 'free' says whether the cell is clear at some axes. The axes beyond the robot's (external axes)
// stay between their values at the two ends. The waypoints are the ones between, not the ends.
struct PlanOptions {
    double resolution = 1.0;    // degrees (mm for a linear axis) between checks along a move
    int maxSamples = 3000;      // random axes tried before giving up
    double maxSeconds = 20.0;   // or this long
    unsigned seed = 1;
};
struct PlannedPath {
    bool ok = false;
    std::vector<std::vector<double>> waypoints;
    int samples = 0;
    int checks = 0;
    double seconds = 0.0;
    std::string problem;
};
PlannedPath planFreePath(const RobotModel& robot, const std::vector<double>& start, const std::vector<double>& goal,
                         const std::function<bool(const std::vector<double>&)>& free, const PlanOptions& options = {});
// Whether a straight move in the axes is clear (checked every 'resolution').
bool freeMove(const std::vector<double>& from, const std::vector<double>& to, const std::function<bool(const std::vector<double>&)>& free,
              double resolution, int* checks = nullptr);

std::string programText(const Program& program);
std::optional<Program> programFromText(const std::string& text);
constexpr const char* kProgramProperty = "RobotProgram ";

// A tool's own mechanism - a gripper's fingers, a pneumatic slide, a turning wrist on the tool: joints
// of the assembly that go from 'open' to 'closed' when the robot's output 'output' comes on (GRIP
// or OUT) and back when it goes off (RELEASE), taking 'seconds'. Kept as the property
// kToolMechanismProperty + name.
struct MechanismJoint {
    std::string joint;  // its name in the assembly
    double open = 0.0, closed = 0.0;
};
struct ToolMechanism {
    std::string name;
    int output = 1;
    double seconds = 0.3;
    std::vector<MechanismJoint> joints;
};
constexpr const char* kToolMechanismProperty = "Tool mechanism ";
std::string mechanismText(const ToolMechanism& m);
std::optional<ToolMechanism> mechanismFromText(const std::string& text);
// How far closed (0 open .. 1 closed) at time t from a run's events (GRIP, RELEASE, OUT on its output).
double mechanismClosed(const ToolMechanism& m, const std::vector<ProgramEvent>& events, double t);

// A conveyor as the assembly keeps it (property kConveyorProperty + name): its parts by name, the
// first of them 'travel' mm from the end stop; see ConveyorSetup.
struct Conveyor {
    std::string name;
    std::array<double, 3> direction{1, 0, 0};
    double speed = 200.0, travel = 500.0, pitch = 100.0;
    int output = 0, sensor = 0;
    std::vector<std::string> parts;
    double feed = 0.0;  // a feeder: seconds between parts (they all stand where the first goes on)
    // Where parts go on a belt that starts empty (an outfeed the robot puts parts on): its end stop
    // 'travel' mm on from here along the direction.
    bool hasStart = false;
    std::array<double, 3> start{0, 0, 0};
};
constexpr const char* kConveyorProperty = "Conveyor ";
std::string conveyorText(const Conveyor& conveyor);

// A camera in the cell (property kCameraProperty + name): where it stands and looks (the
// assembly's coordinates, as the assembly stands), its lens and picture; 'mount' the component it
// rides on (a robot's flange: it moves with it), empty for one that stays. 'depth': a 3D camera.
struct CellCamera {
    std::string name;
    std::array<double, 3> position{0, 1500, 0}, target{0, 0, 0}, up{0, 0, -1};
    double fieldOfView = 60.0;
    int width = 640, height = 480;
    double nearest = 50.0, farthest = 5000.0;
    std::string mount;
    bool depth = false;
};
constexpr const char* kCameraProperty = "Camera ";
std::string cameraText(const CellCamera& camera);
std::optional<CellCamera> cameraFromText(const std::string& text);
std::optional<Conveyor> conveyorFromText(const std::string& text);

// The program for the robot's own controller: KUKA KRL (.src and .dat), ABB RAPID (.mod), FANUC
// TP (.ls). Points are the taught axes for PTP and the tool's poses in the robot's base for LIN and
// CIRC. FANUC's J3 is given against the horizontal: J3 + 'j23' x J2 (1 for most of its arms).
struct ControllerFiles {
    std::vector<std::pair<std::string, std::string>> files;  // name, text
    std::vector<std::string> notes;
};
ControllerFiles krlProgram(const RobotModel& robot, const Program& program);
// 'entry': the program the controller starts (PROC main); a called one is PROC <its name>.
ControllerFiles rapidProgram(const RobotModel& robot, const Program& program, bool entry = true);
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
ControllerFiles densoProgram(const RobotModel& robot, const Program& program);   // PacScript (.pcs)
ControllerFiles epsonProgram(const RobotModel& robot, const Program& program);   // SPEL+ (.prg)
ControllerFiles comauProgram(const RobotModel& robot, const Program& program, bool entry = true);  // PDL2 (.pdl); called: an exported ROUTINE
ControllerFiles nachiProgram(const RobotModel& robot, const Program& program);   // Nachi FD
ControllerFiles melfaProgram(const RobotModel& robot, const Program& program);   // Mitsubishi MELFA BASIC (.prg)
ControllerFiles doosanProgram(const RobotModel& robot, const Program& program);  // Doosan DRL (.py)
ControllerFiles gcodeProgram(const RobotModel& robot, const Program& program);   // G-code of the tool's pose (.ngc)
// 'format': krl rapid tp urscript inform val3 as pacscript spel pdl2 nachi melfa drl gcode.
ControllerFiles controllerProgram(const std::string& format, const RobotModel& robot, const Program& program, double j23 = 1.0);

// Every CIRC turned into LIN pieces along its circle, none more than 'tolerance' mm off it (for a
// controller or a process that takes no arcs); the tool's turn shared out along them. Points
// <end>_ARC1, _ARC2... added (solved from the arc's start). Problems: pieces out of reach.
Program arcsToLines(const RobotModel& robot, const Program& program, double tolerance, std::vector<std::string>* problems = nullptr);
// A program of more than 'maxSteps' steps (a controller's limit on lines, a slow upload) cut into
// parts <name>_1, <name>_2... of at most that many, the program itself then only calling them in turn.
std::vector<Program> splitProgram(const Program& program, std::size_t maxSteps);
struct ExportOptions {
    double arcTolerance = 0.0;  // > 0: arcs as lines (arcsToLines)
    std::size_t maxSteps = 0;   // > 0: split (splitProgram)
    double j23 = 1.0;
};
ControllerFiles exportProgram(const std::string& format, const RobotModel& robot, const Program& program, const std::vector<Program>& library,
                              const ExportOptions& options);
// With the programs it calls ('library': the robot's programs), each in its own files.
ControllerFiles controllerProgram(const std::string& format, const RobotModel& robot, const Program& program, const std::vector<Program>& library,
                                  double j23 = 1.0);

}  // namespace ctrl3d::core::robot
