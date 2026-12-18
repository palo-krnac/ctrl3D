#pragma once

// Sensors: limit switches, proximity sensors (inductive, capacitive), photoelectric sensors,
// magnetic cylinder sensors, encoders, distance sensors and load cells - what each senses, how far,
// with what hysteresis and delay (EN 60947-5-2, EN 60947-5-1, EN 50041); where on an axis they
// switch and whether the axis stops before its end; the signal each gives a PLC.

#include <array>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "ctrl3d/core/Assembly.h"

namespace ctrl3d::core::sensor {

enum class SensorType { Limit, Inductive, Capacitive, Optical, Magnetic, Encoder, Distance, LoadCell };

struct ParamSpec {
    const char* id;
    const char* label;
    const char* unit;
    double value;
};
const std::vector<ParamSpec>& paramsOf(SensorType type);
const std::vector<std::string>& kindsOf(SensorType type);
std::string typeName(SensorType type);  // "inductive"
std::optional<SensorType> typeFromName(const std::string& name);
std::vector<SensorType> allTypes();

struct Sensor {
    std::string tag;  // "-B1" (IEC 81346-2: B, a sensor)
    SensorType type = SensorType::Inductive;
    std::string kind;    // "flush", "diffuse", "incremental"...
    std::string output;  // "PNP NO", "PNP NC", "NPN NO", "NPN NC", "contact NO+NC", "HTL", "TTL", "SSI", "4-20 mA"
    std::map<std::string, double> params;
    std::string name;       // its description (its part)
    std::string component;  // the component in the assembly it stands for, if any
    double param(const std::string& id) const;  // given, or the type's default
    bool switching() const;  // a switching sensor (on or off): not an encoder, distance or load cell
};

// Its text, kept in its part's "Sensor" property: "inductive|flush|PNP NO|Sn=4|H=0.1|..."
std::string sensorText(const Sensor& sensor);
std::optional<Sensor> sensorFromText(const std::string& text);

// The correction factor of a target's material for a proximity sensor (EN 60947-5-2 Annex: steel
// Fe 360 is 1; for a capacitive one, by its permittivity: metal and water 1). Material ids as the
// material library's ("steel", "aluminium", "pvc"...); 1 for one not known.
double materialFactor(SensorType type, const std::string& material);
// Its operating distances, mm: rated Sn, real Sr (Sn with the target's factor), assured Sa
// (0.81 Sr: every sensor of the type switches by then, at any temperature and voltage); the switch-off
// distance at the most (Sr with its hysteresis). For a limit switch: its pretravel.
struct Distances {
    double rated = 0.0, real = 0.0, assured = 0.0, release = 0.0;
};
Distances distancesOf(const Sensor& sensor, const std::string& material = "steel");
// Whether it is on with the target 'distance' away (mm), having been 'wasOn': it switches on within
// its real distance and off past the release distance.
bool sensing(const Sensor& sensor, double distance, bool wasOn, const std::string& material = "steel");

// ---- An axis with its sensors ----
// A target (a cam, a flag, a magnet) moves with the axis; each sensor stands at a position along
// it ('at', mm, the sensor's centre) with its face 'gap' away from the cam. Position 0 is the axis at
// the start of its stroke.
struct AxisSensor {
    Sensor sensor;
    std::string role;  // "limit-", "limit+", "home", "position"
    double at = 0.0;
    double gap = 1.0;
};
struct AxisSetup {
    std::string axis;
    std::vector<AxisSensor> sensors;
    double cam = 40.0;          // the cam's length along the axis, mm
    std::string camMaterial = "steel";
    double softMin = 0.0, softMax = 500.0;   // the software limits
    double hardMin = -20.0, hardMax = 520.0;  // where it runs into its ends (the nut, a stop)
    double speed = 0.25, decel = 5.0;         // m/s, m/s2 (the stop at a limit switch)
    double lead = 0.0;                        // mm per revolution, for an encoder on the screw
};
struct SensorOnAxis {
    std::string tag, role;
    bool reaches = true;  // its gap within its assured distance
    // Where it switches on, moving toward + and toward -, with its delay at speed; where it switches
    // off; and how long it stays on passing at speed.
    double onPlus = 0.0, onMinus = 0.0, offPlus = 0.0, offMinus = 0.0, pulse = 0.0;  // mm, mm, mm, mm, ms
    double stop = 0.0;    // a limit switch: where the axis stops after it, mm
    double margin = 0.0;  // to its end: room left, mm (< 0: it runs into it)
    // An encoder: its resolution on the axis (mm per count, x4) and its output frequency at speed (kHz).
    double resolution = 0.0, frequency = 0.0;
};
struct AxisCheck {
    std::vector<SensorOnAxis> sensors;
    double stoppingDistance = 0.0;  // mm, from the switching point at speed
    std::vector<std::string> warnings;
};
AxisCheck checkAxis(const AxisSetup& setup);
// The sensors on at axis position 'p' (mm), coming from 'previous' (their states then, by tag).
std::map<std::string, bool> statesAt(const AxisSetup& setup, double p, const std::map<std::string, bool>& previous = {});
// A move from 'from' to 'to' at the setup's speed: each sensor's switching, in order of time.
struct Edge {
    std::string tag;
    bool on = false;
    double time = 0.0;      // s from the move's start (with the sensor's delay)
    double position = 0.0;  // mm, where the axis is then
};
std::vector<Edge> sweep(const AxisSetup& setup, double from, double to);

std::string axisSetupText(const AxisSetup& setup);
std::optional<AxisSetup> axisSetupFromText(const std::string& text);
constexpr const char* kSensorsProperty = "Sensors ";

// ---- Process values from sensors ----
// A winder's diameter from a distance sensor 'centreDistance' (mm) from the roll's axis reading 'measured'.
double windingDiameter(double centreDistance, double measured);
// A web's tension from the force on a measuring roll the web wraps by 'wrapDeg' (2 T sin(wrap/2) = F).
double webTension(double rollForce, double wrapDeg);

// ---- Its signal for a PLC ----
struct Signal {
    std::string name;  // "B1_limit_minus"
    std::string type;  // BOOL, DINT, INT, REAL
    std::string direction = "input";
    std::string comment;
};
std::vector<Signal> signalsOf(const Sensor& sensor, const std::string& role = std::string());

// ---- A sensor placed in an assembly ----
struct PlacedSensor {
    ComponentId component = 0;
    std::string componentName;
    Sensor sensor;
    std::array<double, 3> origin{}, direction{1, 0, 0};  // its face (a position switch: its head) and the way it looks
};
// What it reads with the nearest surface 'distance' away along its axis (< 0: none in range) of a
// target of 'material', having been 'wasOn'. A position switch: how deep the target presses it.
struct Reading {
    std::string tag;
    ComponentId component = 0, target = 0;
    double distance = -1.0;
    std::string material;
    bool on = false;
    double value = 0.0;  // a distance sensor: its reading, mm
};
Reading readAt(const PlacedSensor& placed, double distance, ComponentId target, const std::string& material, bool wasOn);
// How far it looks (mm) and how wide (its beam's radius), for finding its target.
double lookRange(const Sensor& sensor);
double lookRadius(const Sensor& sensor);

}  // namespace ctrl3d::core::sensor
