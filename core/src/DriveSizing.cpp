#include "ctrl3d/core/DriveSizing.h"

#include <algorithm>
#include <cmath>

#include "ctrl3d/core/Toolbox.h"

namespace ctrl3d::core {

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kGravity = 9.80665;
}  // namespace

DriveNeed driveNeed(const DriveLoad& load) {
    DriveNeed need;
    const double ramp = std::max(load.rampSeconds, 1e-3);
    if (load.kind == DriveLoad::Kind::Rotary) {
        need.steadyTorque = load.torque;
        need.inertia = load.inertia;
        need.speed = load.speed;
    } else {
        // Metres the mass moves for one radian of the shaft.
        const double perRadian = load.kind == DriveLoad::Kind::Screw ? load.lead / 1000.0 / (2.0 * kPi)
                                                                     : load.diameter / 1000.0 / 2.0;
        // A screw loses about a tenth in its nut; a belt next to nothing.
        const double efficiency = load.kind == DriveLoad::Kind::Screw ? 0.9 : 0.98;
        const double weight = load.mass * kGravity;
        const double steadyForce = load.force + weight * load.friction + (load.vertical ? weight : 0.0);
        need.steadyTorque = steadyForce * perRadian / efficiency;
        need.inertia = load.mass * perRadian * perRadian;
        need.speed = perRadian > 0.0 ? load.velocity / 1000.0 / perRadian * 60.0 / (2.0 * kPi) : 0.0;
    }
    need.acceleration = need.speed * 2.0 * kPi / 60.0 / ramp;
    need.peakTorque = need.steadyTorque + need.inertia * need.acceleration;
    return need;
}

std::vector<DriveChoice> driveChoices(const DriveNeed& need, double safety) {
    struct Motor {
        std::string name;
        DriveData data;
        bool stepper;
    };
    std::vector<Motor> motors;
    for (const ToolboxKind kind : {ToolboxKind::ServoMotor, ToolboxKind::StepperMotor}) {
        for (const std::string& size : toolboxSizes(kind)) {
            std::vector<double> lengths = toolboxLengths(kind, size);
            if (lengths.empty()) {
                lengths.push_back(0.0);
            }
            for (const double length : lengths) {
                if (const auto data = toolboxDriveData(kind, size, length)) {
                    motors.push_back({toolboxDesignation(Standard::Iso, kind, size, length), *data,
                                      kind == ToolboxKind::StepperMotor});
                }
            }
        }
    }
    struct Box {
        std::string name;
        DriveData data;
    };
    std::vector<Box> boxes = {{"", DriveData{}}};  // first: no gearbox
    boxes.front().data.ratio = 1.0;
    for (const std::string& size : toolboxSizes(ToolboxKind::PlanetaryGearbox)) {
        if (const auto data = toolboxDriveData(ToolboxKind::PlanetaryGearbox, size, 0.0)) {
            boxes.push_back({toolboxDesignation(Standard::Iso, ToolboxKind::PlanetaryGearbox, size, 0.0), *data});
        }
    }
    // Which gearbox frame bolts to which motor flange.
    const auto fits = [](double motorFlange, double frame) {
        if (motorFlange < 50.0) {
            return frame == 40.0;
        }
        if (motorFlange < 70.0) {
            return frame == 60.0;
        }
        return frame == 80.0 || frame == 120.0;
    };

    std::vector<DriveChoice> choices;
    for (const Motor& motor : motors) {
        // What the motor may be asked for all the time, and how fast.
        const double available = motor.stepper ? motor.data.torque * 0.5 : motor.data.torque;
        const double fastest = motor.stepper ? 600.0 : motor.data.speed;
        for (const Box& box : boxes) {
            const bool direct = box.name.empty();
            if (!direct && !fits(motor.data.frame, box.data.frame)) {
                continue;
            }
            const double ratio = box.data.ratio, efficiency = direct ? 1.0 : box.data.efficiency;
            const double motorSpeed = need.speed * ratio;
            if (motorSpeed > fastest * 1.0001) {
                continue;
            }
            // The gearbox must carry what the load asks of its output.
            if (!direct && need.peakTorque * safety > box.data.torque) {
                continue;
            }
            // The motor turns the load through the gearbox and its own rotor.
            const double motorTorque = need.peakTorque / (ratio * efficiency) +
                                       motor.data.inertia * need.acceleration * ratio;
            if (motorTorque * safety > available) {
                continue;
            }
            DriveChoice choice;
            choice.motor = motor.name;
            choice.gearbox = box.name;
            choice.ratio = ratio;
            choice.motorTorque = motorTorque;
            choice.available = available;
            choice.motorSpeed = motorSpeed;
            choice.inertiaRatio = motor.data.inertia > 0.0 ? need.inertia / (ratio * ratio) / motor.data.inertia : 0.0;
            choice.used = available > 0.0 ? motorTorque / available : 0.0;
            choices.push_back(std::move(choice));
        }
    }
    // The smallest motor that does it first; of one motor, direct before
    // geared and then the ratio that loads it least.
    std::stable_sort(choices.begin(), choices.end(), [](const DriveChoice& a, const DriveChoice& b) {
        if (a.available != b.available) {
            return a.available < b.available;
        }
        if (a.gearbox.empty() != b.gearbox.empty()) {
            return a.gearbox.empty();
        }
        return a.used < b.used;
    });
    // Of one motor the direct drive and its two best ratios are enough to choose from.
    std::vector<DriveChoice> shortList;
    std::string motor;
    int geared = 0;
    for (DriveChoice& choice : choices) {
        if (choice.motor != motor) {
            motor = choice.motor;
            geared = 0;
        }
        if (choice.gearbox.empty() || geared++ < 2) {
            shortList.push_back(std::move(choice));
        }
    }
    return shortList;
}

}  // namespace ctrl3d::core
