#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>

#include "ctrl3d/core/DriveSizing.h"
#include "ctrl3d/core/Toolbox.h"

using namespace ctrl3d::core;
using Catch::Approx;

TEST_CASE("A load says what it asks of the shaft that drives it", "[drive]") {
    DriveLoad turning;
    turning.torque = 1.0;
    turning.inertia = 0.001;
    turning.speed = 300.0;
    turning.rampSeconds = 0.2;
    const DriveNeed need = driveNeed(turning);
    CHECK(need.speed == Approx(300.0));
    CHECK(need.acceleration == Approx(31.4159 / 0.2).epsilon(1e-4));
    CHECK(need.peakTorque == Approx(1.0 + 0.001 * 157.08).epsilon(1e-4));

    // 20 kg on a 5 mm screw at 250 mm/s: 3000 rpm, and little torque.
    DriveLoad screw;
    screw.kind = DriveLoad::Kind::Screw;
    screw.mass = 20.0;
    screw.velocity = 250.0;
    screw.lead = 5.0;
    screw.friction = 0.1;
    const DriveNeed onScrew = driveNeed(screw);
    CHECK(onScrew.speed == Approx(3000.0));
    CHECK(onScrew.inertia == Approx(20.0 * 6.3326e-7).epsilon(1e-3));
    CHECK(onScrew.steadyTorque == Approx(19.613 * 7.9577e-4 / 0.9).epsilon(1e-3));
    // Lifted, the whole weight hangs on the screw as well.
    screw.vertical = true;
    CHECK(driveNeed(screw).steadyTorque == Approx(onScrew.steadyTorque * 11.0).epsilon(1e-3));

    // The same mass on a belt with a 30 mm pulley turns far slower and pulls harder.
    DriveLoad belt = screw;
    belt.kind = DriveLoad::Kind::Belt;
    belt.vertical = false;
    belt.diameter = 30.0;
    const DriveNeed onBelt = driveNeed(belt);
    CHECK(onBelt.speed == Approx(250.0 / (3.14159265 * 30.0) * 60.0).epsilon(1e-4));
    CHECK(onBelt.inertia == Approx(20.0 * 0.015 * 0.015));
}

TEST_CASE("Motors and gearboxes that can carry a load are found, the smallest first", "[drive]") {
    DriveLoad turning;
    turning.torque = 1.0;
    turning.inertia = 0.001;
    turning.speed = 300.0;
    const DriveNeed need = driveNeed(turning);
    const std::vector<DriveChoice> choices = driveChoices(need, 1.5);
    REQUIRE_FALSE(choices.empty());
    // Every one carries the load with the margin asked for, within its speed.
    for (const DriveChoice& choice : choices) {
        INFO(choice.motor << " + " << choice.gearbox);
        CHECK(choice.motorTorque * 1.5 <= choice.available * 1.0001);
        CHECK(choice.motorSpeed == Approx(300.0 * choice.ratio));
        CHECK(choice.motorSpeed <= 3000.0 * 1.0001);
        CHECK(choice.used > 0.0);
    }
    // 1.16 N·m at the load: a 100 W servo does it through a gearbox, not alone.
    CHECK(choices.front().motor == "Servo 40 - 100 W");
    CHECK_FALSE(choices.front().gearbox.empty());
    const auto direct = std::find_if(choices.begin(), choices.end(),
                                     [](const DriveChoice& c) { return c.gearbox.empty() && c.motor.rfind("Servo", 0) == 0; });
    REQUIRE(direct != choices.end());
    CHECK(direct->motor == "Servo 80 - 750 W");
    CHECK(direct->motorTorque == Approx(need.peakTorque + 0.96e-4 * need.acceleration).epsilon(1e-4));
    // No more than the direct drive and two ratios of any motor.
    CHECK(std::count_if(choices.begin(), choices.end(),
                        [&](const DriveChoice& c) { return c.motor == choices.front().motor; }) <= 3);
    // A load beyond everything in the library finds nothing.
    turning.torque = 5000.0;
    CHECK(driveChoices(driveNeed(turning)).empty());
}

TEST_CASE("A gearbox tells its ratio, torque and efficiency", "[drive]") {
    const auto one = toolboxDriveData(ToolboxKind::PlanetaryGearbox, "60 - i 5", 0);
    REQUIRE(one);
    CHECK(one->ratio == 5.0);
    CHECK(one->torque == 40.0);
    CHECK(one->efficiency == Approx(0.96));
    const auto two = toolboxDriveData(ToolboxKind::PlanetaryGearbox, "80 - i 40", 0);
    REQUIRE(two);
    CHECK(two->efficiency == Approx(0.94));
    CHECK(two->torque == 120.0);
    CHECK_FALSE(toolboxDriveData(ToolboxKind::PlanetaryGearbox, "60 - i 6", 0));
    CHECK(toolboxDesignation(Standard::Iso, ToolboxKind::PlanetaryGearbox, "60 - i 5", 0) == "Gearbox 60 - i 5");
    REQUIRE(toolboxPart(Standard::Iso, ToolboxKind::PlanetaryGearbox, "120 - i 100", 0));
}
