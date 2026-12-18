#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>

#include "ctrl3d/core/Motion.h"

using namespace ctrl3d::core::motion;
using Catch::Approx;

namespace {

Element el(const std::string& tag, ElementType type, const std::string& from, std::map<std::string, double> params, const std::string& kind = "") {
    Element e;
    e.tag = tag;
    e.type = type;
    e.from = from;
    e.params = std::move(params);
    e.kind = kind.empty() ? kindsOf(type).front() : kind;
    return e;
}

Model screwAxis(double eta, double angle) {
    Model m;
    m.name = "X";
    m.elements = {el("-M1", ElementType::Motor, "", {{"n", 3000}, {"P", 0.75}, {"nN", 3000}, {"J", 0.0002}, {"nmax", 5000}}, "servo"),
                  el("-W1", ElementType::Screw, "-M1", {{"lead", 10}, {"eta", eta}}),
                  el("-R1", ElementType::LinearLoad, "-W1", {{"m", 100}, {"mu", 0}, {"angle", angle}})};
    return m;
}

}  // namespace

TEST_CASE("a move profile: trapezoid, triangle, S-curve, there and back") {
    MoveProfile p;
    p.distance = 100;
    p.speed = 0.5;
    p.accel = 5;
    p.back = false;
    p.dwell = 0;
    auto pts = plannedProfile(p, true, 0.0005);
    CHECK(pts.back().t == Approx(0.3));
    CHECK(pts.back().position == Approx(100.0).margin(1e-6));
    double vmax = 0;
    for (const auto& x : pts) vmax = std::max(vmax, x.speed);
    CHECK(vmax == Approx(0.5).margin(1e-6));
    // Too short to reach its speed: a triangle.
    p.distance = 20;
    pts = plannedProfile(p, true, 0.0005);
    vmax = 0;
    for (const auto& x : pts) vmax = std::max(vmax, x.speed);
    CHECK(vmax == Approx(std::sqrt(5.0 * 0.02)).epsilon(1e-2));  // its top between two points
    CHECK(pts.back().position == Approx(20.0).margin(1e-6));
    // An S-curve: longer, the acceleration never jumps.
    p.distance = 100;
    p.jerk = 50;
    pts = plannedProfile(p, true, 0.0005);
    CHECK(pts.back().t == Approx(0.3 + 5.0 / 50.0));
    CHECK(pts.back().position == Approx(100.0).margin(1e-6));
    for (std::size_t i = 1; i < pts.size(); ++i) CHECK(std::fabs(pts[i].accel - pts[i - 1].accel) <= 50.0 * 0.0005 + 1e-9);
    // There and back with a dwell, twice; rotary in revolutions and min-1.
    MoveProfile r;
    r.distance = 10;
    r.speed = 600;
    r.accel = 2 * 3.14159265358979323846 * 10;  // 10 rev/s2
    r.dwell = 0.2;
    r.cycles = 2;
    pts = plannedProfile(r, false, 0.001);
    CHECK(pts.back().position == Approx(0.0).margin(1e-6));
    CHECK(pts.back().t == Approx(2 * 2 * (1.0 + 1.0 + 0.2)));
}

TEST_CASE("sizing a screw axis: inertia reflected, peak and RMS torque, braking") {
    MoveProfile p;
    p.distance = 100;
    p.speed = 0.5;
    p.accel = 5;
    p.back = false;
    p.dwell = 0;
    const Sizing s = size(screwAxis(1.0, 0.0), p);
    REQUIRE(s.problems.empty());
    CHECK(s.element == "-R1");
    CHECK(s.linear);
    const double g = 0.01 / (2.0 * 3.14159265358979323846);  // m per radian of the motor
    const double jl = 100.0 * g * g, alpha = 5.0 / g;
    CHECK(s.loadInertia == Approx(jl));
    CHECK(s.inertiaRatio == Approx(jl / 0.0002));
    CHECK(s.peakTorque == Approx((0.0002 + jl) * alpha).epsilon(1e-6));
    CHECK(s.rmsTorque == Approx((0.0002 + jl) * alpha * std::sqrt(0.2 / 0.3)).epsilon(1e-3));
    CHECK(s.peakSpeed == Approx(3000.0));
    CHECK(s.cycleTime == Approx(0.3));
    CHECK(s.regenEnergy > 0.0);  // braking at its end
    CHECK(s.warnings.empty());
    // Standing up with losses: holding the load, lifting it with its efficiency, letting it down helped by it.
    p.back = true;
    p.dwell = 0.2;
    const Sizing up = size(screwAxis(0.9, 90.0), p);
    REQUIRE(up.problems.empty());
    const double hold = 100.0 * 9.81 * g;
    bool held = false, down = false;
    for (const auto& x : up.samples) {
        if (x.speed == 0.0 && x.accel == 0.0 && x.t > 0.1) {
            CHECK(x.motorTorque == Approx(hold / 0.9).epsilon(1e-6));
            held = true;
        }
        if (x.speed < -0.49 && std::fabs(x.accel) < 1e-9) {
            CHECK(x.motorTorque == Approx(hold * 0.9).epsilon(1e-6));
            down = true;
        }
    }
    CHECK(held);
    CHECK(down);
    // Too much for the motor: its warnings.
    p.accel = 50;
    p.speed = 1.0;
    const Sizing hard = size(screwAxis(0.9, 90.0), p);
    CHECK_FALSE(hard.warnings.empty());
    CHECK(hard.elements.front().use > 1.0);
}

TEST_CASE("sizing a winder: its roll grows, its tension tapers, its ratings") {
    Model m;
    m.name = "W";
    m.elements = {el("-M1", ElementType::Motor, "", {{"n", 1450}, {"P", 4}, {"nN", 1450}, {"J", 0.012}}),
                  el("-G1", ElementType::Gearbox, "-M1", {{"i", 10}, {"eta", 0.95}, {"T2N", 300}}),
                  el("-W1", ElementType::Winder, "-G1", {{"D", 400}, {"T", 300}, {"D0", 150}, {"Dmax", 800}, {"taper", 0.3}, {"h", 0.1}}, "winding")};
    MoveProfile p;
    p.speed = 2.0;
    p.ramp = 5.0;
    p.accel = 0.0;
    p.run = 60.0;
    p.back = false;
    p.dwell = 0.0;
    const Sizing s = size(m, p);
    REQUIRE(s.problems.empty());
    CHECK(s.element == "-W1");
    const double web = 2.0 * 60.0 + 2.0 * 5.0;  // m: the run and the two ramps
    const double d = std::sqrt(400.0 * 400.0 + 4.0 * 0.1 * web * 1000.0 / 3.14159265358979323846);
    CHECK(s.samples.back().diameter == Approx(d).epsilon(2e-3));
    CHECK(s.samples.front().tension == Approx(300.0 * (1.0 - 0.3 * 250.0 / 650.0)));
    CHECK(s.samples.back().tension < s.samples.front().tension);
    // Its motor slows as the roll grows.
    CHECK(s.samples[s.samples.size() / 2].motorSpeed > s.samples[s.samples.size() * 9 / 10].motorSpeed);
    CHECK(s.warnings.empty());
    // A full roll.
    p.run = 3000.0;
    CHECK_FALSE(size(m, p).warnings.empty());
}

TEST_CASE("sizing tells what it cannot do") {
    Model empty;
    CHECK_FALSE(size(empty, MoveProfile{}).problems.empty());
    MoveProfile p;
    p.element = "-Q9";
    CHECK_FALSE(size(screwAxis(1, 0), p).problems.empty());
}
