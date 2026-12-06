#pragma once

#include <string>
#include <vector>

// Choosing a drive for a load: what the load asks of its shaft, and which
// motors of the library, alone or with a gearbox, can give it. A first
// estimate from rated values, not a substitute for the maker's sizing.
namespace ctrl3d::core {

// What is to be moved and how fast it must get going.
struct DriveLoad {
    enum class Kind { Rotary, Screw, Belt };
    Kind kind = Kind::Rotary;
    // Rotary: the load turns on the drive's shaft.
    double torque = 0.0;    // N·m, to keep it turning (friction, process)
    double inertia = 0.0;   // kg·m2
    double speed = 0.0;     // rpm
    // Screw or belt: a mass moved in a line.
    double mass = 0.0;      // kg
    double velocity = 0.0;  // mm/s
    double force = 0.0;     // N, against the motion besides friction (process)
    double friction = 0.1;  // coefficient of the guide
    bool vertical = false;  // lifted against gravity
    double lead = 5.0;      // Screw: mm per turn
    double diameter = 30.0; // Belt: pulley or pinion, mm
    // Both: the time to reach the speed.
    double rampSeconds = 0.2;
};

// What the load asks of the shaft that drives it.
struct DriveNeed {
    double steadyTorque = 0.0;  // N·m at constant speed
    double inertia = 0.0;       // kg·m2, the load as the shaft feels it
    double speed = 0.0;         // rpm
    double acceleration = 0.0;  // rad/s2
    double peakTorque = 0.0;    // N·m while speeding up
};
DriveNeed driveNeed(const DriveLoad& load);

// A motor of the library, with or without a gearbox, that can drive the load.
struct DriveChoice {
    std::string motor;          // "Servo 60 - 400 W", "NEMA 23 x 76"
    std::string gearbox;        // "Gearbox 60 - i 5", or empty: direct
    double ratio = 1.0;
    double motorTorque = 0.0;   // N·m the motor must give while speeding up
    double available = 0.0;     // N·m it may give
    double motorSpeed = 0.0;    // rpm
    double inertiaRatio = 0.0;  // load inertia at the motor : rotor inertia
    double used = 0.0;          // motorTorque : available, 0..1
};

// The choices that carry the load with 'safety' to spare (1.5: half as much
// again), the least loaded motor size first within the smallest that does.
// A servo motor is held to its rated torque and speed; a stepper motor to
// half its holding torque and to 600 rpm, where its torque has fallen off.
std::vector<DriveChoice> driveChoices(const DriveNeed& need, double safety = 1.5);

}  // namespace ctrl3d::core
