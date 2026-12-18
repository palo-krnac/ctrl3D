#pragma once

// Motion: a drive train as elements on axes - a motor, couplings, gearboxes, a ball screw, a rack,
// a belt, a winder, loads - each fed by the one before it (a gearbox may feed several: a branch).
// Its steady state: speeds from the motors forward, loads from the working ends back, the losses on
// the way; each element checked against its ratings.

#include <map>
#include <optional>
#include <string>
#include <vector>

#include "ctrl3d/core/Document.h"

namespace ctrl3d::core::piping {
struct PidEdits;
}

namespace ctrl3d::core::motion {

enum class ElementType { Motor, Coupling, Gearbox, Screw, Rack, Belt, Winder, Roll, RotaryLoad, LinearLoad, Brake };

// A parameter an element of a type takes: its id, label, unit and the value it has unless given.
struct ParamSpec {
    const char* id;
    const char* label;
    const char* unit;
    double value;
};
const std::vector<ParamSpec>& paramsOf(ElementType type);
// The kinds within a type (a motor: asynchronous, servo...; a gearbox: planetary, spur...).
const std::vector<std::string>& kindsOf(ElementType type);
std::string typeName(ElementType type);  // "motor", "gearbox"...
std::optional<ElementType> typeFromName(const std::string& name);
// The letter its tag takes (IEC 81346-2): M a motor, G a gearbox, C a coupling...
std::string tagLetter(ElementType type);

struct Element {
    std::string tag;   // "-M1"
    ElementType type = ElementType::Motor;
    std::string kind;  // "planetary"
    std::string from;  // the tag of the element that drives it; none for a motor
    std::map<std::string, double> params;
    std::string name;       // its description (its part)
    std::string component;  // the component in the assembly it stands for, if any
    double param(const std::string& id) const;  // given, or the type's default
};

struct Model {
    std::string name;
    std::vector<Element> elements;
};

// An axis's state: a shaft's speed (min^-1) and torque (Nm), or a linear one's speed (m/s) and force (N).
struct AxisState {
    bool linear = false;
    double speed = 0.0, load = 0.0, power = 0.0;  // power in W
};
struct ElementResult {
    std::string tag;
    AxisState in, out;  // its input (from the element before) and output (to the ones after)
    double loss = 0.0;  // W
    double use = 0.0;   // of its rating (torque, force): 1 is all of it; 0 when unrated
    std::vector<std::string> warnings;
};
struct Result {
    std::vector<ElementResult> elements;  // in the model's order
    std::vector<std::string> problems;    // the model's own faults: no motor, a loop, a shaft into a linear axis...
    std::vector<std::string> warnings;    // every element's, tagged
    const ElementResult* of(const std::string& tag) const;
};
Result solve(const Model& model);

std::string modelText(const Model& model);
std::optional<Model> modelFromText(const std::string& text);
constexpr const char* kMotionProperty = "Motion ";
// The next free tag of a type in a model: "-G2".
std::string nextTag(const Model& model, ElementType type);

// ---- Sizing over time (R4.2, R4.3) ----
// A move of one element's output (a linear load, a screw's carriage, a winder's web, a rotary load...):
// a trapezoid or, with a jerk, an S-curve; then a dwell; there and back; repeated. A linear one in mm and
// m/s, a rotary one in revolutions and min-1. 'run' > 0: accelerate, run that long at speed, stop (a
// winder, a conveyor) - its distance then follows.
struct MoveProfile {
    std::string element;     // its tag; empty: the first working end (a load, winder, roll)
    double distance = 100.0; // mm or revolutions
    double speed = 0.5;      // m/s or min-1
    double accel = 2.0;      // m/s2 or rad/s2; 0: from 'ramp'
    double ramp = 0.0;       // s to its speed, when 'accel' is 0
    double jerk = 0.0;       // m/s3 or rad/s3; 0: a trapezoid
    double dwell = 0.5;      // s after each move
    bool back = true;
    int cycles = 1;
    double run = 0.0;        // s at speed
};
// The planned move alone: its time and each point of it (position, speed, acceleration).
struct ProfilePoint {
    double t = 0.0, position = 0.0, speed = 0.0, accel = 0.0;
};
std::vector<ProfilePoint> plannedProfile(const MoveProfile& profile, bool linear, double dt);

struct Sample {
    double t = 0.0;
    double position = 0.0, speed = 0.0, accel = 0.0;      // of the profile's element: mm, m/s, m/s2 or rev, min-1, rad/s2
    double motorSpeed = 0.0, motorTorque = 0.0, motorPower = 0.0;  // min-1, Nm, W (< 0: braking, the motor generates)
    double diameter = 0.0, tension = 0.0;                  // the first winder's, if any: mm, N
};
struct ElementLoads {
    std::string tag;
    bool linearIn = false, linearOut = false;
    double peakIn = 0.0, rmsIn = 0.0, peakOut = 0.0, rmsOut = 0.0;  // Nm or N
    double peakSpeedIn = 0.0;                                       // min-1 or m/s
    double use = 0.0;  // the most of its ratings it takes (peak or RMS)
    std::vector<std::string> warnings;
};
struct Sizing {
    std::string element;  // the profile's
    bool linear = false;
    std::vector<Sample> samples;  // at most about 4000, evenly in time
    std::vector<ElementLoads> elements;
    double cycleTime = 0.0;
    double peakTorque = 0.0, rmsTorque = 0.0, peakSpeed = 0.0, meanSpeed = 0.0;  // the motor's (the first one's)
    double peakPower = 0.0, meanPower = 0.0;
    double regenEnergy = 0.0, regenPeak = 0.0;  // J per cycle and W braking: for a braking resistor
    double motorInertia = 0.0, loadInertia = 0.0, inertiaRatio = 0.0;  // kgm2 at the motor (the load's at its largest)
    std::vector<std::string> problems, warnings;
};
// Steps the model through the profile ('dt' s; longer moves with a coarser step): the motor's speed
// from the profile through the ratios, the static loads (friction against the motion, gravity, process
// forces) and the inertias reflected to each shaft (J i^2, m v^2/w^2) through the efficiencies, the
// winder's diameter growing with the web (D^2 = D0^2 + 4 h L / pi), its tension with its taper. Each
// element's peak and RMS load checked against its ratings; the inertia ratio; the braking energy.
Sizing size(const Model& model, const MoveProfile& profile, double dt = 0.001);

// The motion schematic: a kinematic single-line diagram (ISO 3952-1 symbols) of the model, the
// elements on their shafts left to right (a branch a row below), each with its tag (IEC 81346) and
// its main value under it, each shaft's speed and torque over it.
Document schematic(const Model& model, const Result& result, const std::string& title);

}  // namespace ctrl3d::core::motion
