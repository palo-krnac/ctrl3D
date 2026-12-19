// The virtual drive: CiA 402 and PROFIdrive.

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>

#include "ctrl3d/core/VirtualDrive.h"

using namespace ctrl3d::core::drive;
using Catch::Approx;

namespace {
DriveStatus run(VirtualDrive& d, DriveCommand c, double seconds, double dt = 0.001) {
    DriveStatus s;
    for (double t = 0; t < seconds - 1e-12; t += dt) s = d.step(c, dt);
    return s;
}
}  // namespace

TEST_CASE("CiA 402: the state machine from switch on disabled to operation enabled and back, faults reset") {
    DriveSetup setup;
    VirtualDrive d(setup);
    DriveCommand c;
    auto s = d.step(c, 0.001);
    CHECK(s.state == State::SwitchOnDisabled);
    CHECK(stateOf(s.statusWord) == State::SwitchOnDisabled);
    c.controlWord = kShutdown;
    s = d.step(c, 0.001);
    CHECK(s.state == State::ReadyToSwitchOn);
    CHECK((s.statusWord & 0x6F) == 0x21);
    c.controlWord = kSwitchOn;
    s = d.step(c, 0.001);
    CHECK(s.state == State::SwitchedOn);
    c.controlWord = kEnableOperation;
    s = d.step(c, 0.001);
    CHECK(s.state == State::OperationEnabled);
    CHECK(stateOf(s.statusWord) == State::OperationEnabled);
    CHECK(s.statusWord & 0x0200);  // remote
    // Quick stop, then switch on disabled when stopped.
    c.controlWord = kQuickStop;
    s = d.step(c, 0.001);
    CHECK(s.state == State::QuickStopActive);
    s = d.step(c, 0.001);
    CHECK(s.state == State::SwitchOnDisabled);
    // A fault, reset on the rising edge of bit 7.
    c.controlWord = kShutdown;
    d.step(c, 0.001);
    d.raiseFault("overload");
    s = d.step(c, 0.001);
    s = d.step(c, 0.001);
    CHECK(s.state == State::Fault);
    CHECK(s.fault == "overload");
    CHECK(stateOf(s.statusWord) == State::Fault);
    c.controlWord = kFaultReset;
    s = d.step(c, 0.001);
    CHECK(s.state == State::SwitchOnDisabled);
    CHECK(s.fault.empty());
}

TEST_CASE("CiA 402 profile position: a new set-point acknowledged, the axis there within its speed and acceleration") {
    DriveSetup setup;
    setup.unitsPerIncrement = 0.001;  // um
    setup.maxSpeed = 200;             // mm/s
    setup.accel = 1000;               // mm/s2
    VirtualDrive d(setup);
    DriveCommand c;
    c.mode = 1;
    for (const std::uint16_t cw : {kShutdown, kSwitchOn, kEnableOperation}) {
        c.controlWord = cw;
        d.step(c, 0.001);
    }
    c.targetPosition = 100000;  // 100 mm
    c.controlWord = kEnableOperation | 0x10;
    auto s = d.step(c, 0.001);
    CHECK(s.statusWord & 0x1000);  // acknowledged
    CHECK_FALSE(s.statusWord & 0x0400);
    c.controlWord = kEnableOperation;
    // 100 mm at 200 mm/s with 1000 mm/s2: 0.2 s up, 0.3 s at speed, 0.2 s down - 0.7 s.
    s = run(d, c, 0.6);
    CHECK_FALSE(s.statusWord & 0x0400);
    CHECK(d.velocity() <= 200.0 + 1e-9);
    s = run(d, c, 0.2);
    CHECK(s.statusWord & 0x0400);  // target reached
    CHECK(s.actualPosition == 100000);
    CHECK(d.position() == Approx(100.0));
    // Relative 25 mm more; past the software limit it stops there.
    setup.high = 120;
    VirtualDrive limited(setup);
    for (const std::uint16_t cw : {kShutdown, kSwitchOn, kEnableOperation}) {
        c.controlWord = cw;
        limited.step(c, 0.001);
    }
    c.targetPosition = 150000;
    c.controlWord = kEnableOperation | 0x10;
    limited.step(c, 0.001);
    c.controlWord = kEnableOperation;
    s = run(limited, c, 2.0);
    CHECK(limited.position() == Approx(120.0));
    CHECK(s.statusWord & 0x0800);  // internal limit
}

TEST_CASE("CiA 402 homing, profile velocity and cyclic synchronous position with its following error") {
    DriveSetup setup;
    setup.homeOffset = 10.0;
    VirtualDrive d(setup);
    d.setPosition(57.3);
    DriveCommand c;
    c.mode = 6;
    for (const std::uint16_t cw : {kShutdown, kSwitchOn, kEnableOperation}) {
        c.controlWord = cw;
        d.step(c, 0.001);
    }
    CHECK_FALSE(d.homed());
    c.controlWord = kEnableOperation | 0x10;
    auto s = d.step(c, 0.001);
    CHECK(d.homed());
    CHECK(d.position() == Approx(10.0));
    CHECK(s.statusWord & 0x1000);  // homing attained
    c.mode = 3;
    c.controlWord = kEnableOperation;
    c.targetVelocity = 100000;  // 100 mm/s
    s = run(d, c, 0.2);
    CHECK(d.velocity() == Approx(100.0));
    CHECK(s.statusWord & 0x0400);
    // CSP: a set-point too far in one cycle is a following error.
    c.mode = 8;
    c.targetPosition = static_cast<std::int32_t>(std::lround(d.position() / 0.001)) + 1000;  // 1 mm on
    s = d.step(c, 0.001);
    CHECK(s.state == State::OperationEnabled);  // 1 mm in 1 ms: 1000 mm/s over its 500, but within 5 mm
    c.targetPosition += 20000;                  // 20 mm in one cycle
    d.step(c, 0.001);
    s = d.step(c, 0.001);
    CHECK(s.state == State::FaultReaction);  // braking first
    s = run(d, c, 0.3);
    CHECK(s.state == State::Fault);
    CHECK(s.fault == "following error");
}

TEST_CASE("PROFIdrive: STW1 0x047E then 0x047F, the speed set by NSOLL_A ramped, ZSW1 reached") {
    DriveSetup setup;
    setup.referenceSpeed = 1000;  // units/s at 0x4000
    setup.maxSpeed = 1000;
    setup.accel = 2000;
    VirtualDrive d(setup, true);
    DriveCommand c;
    d.step(c, 0.001);
    c.controlWord = 0x047E;
    auto s = d.step(c, 0.001);
    CHECK(s.state == State::ReadyToSwitchOn);
    CHECK(s.statusWord & 0x0001);
    c.controlWord = 0x047F;
    c.targetVelocity = 0x2000;  // half the reference: 500
    s = d.step(c, 0.001);
    CHECK(s.state == State::OperationEnabled);
    CHECK(s.statusWord & 0x0004);
    s = run(d, c, 0.3);
    CHECK(d.velocity() == Approx(500));
    CHECK(s.actualVelocity == 0x2000);
    CHECK(s.statusWord & 0x0400);
    // OFF1 (bit 0 off): back to ready, stopped.
    c.controlWord = 0x047E;
    s = d.step(c, 0.001);
    CHECK(s.state == State::ReadyToSwitchOn);
    CHECK(d.velocity() == 0.0);
}
