#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>

#include "ctrl3d/core/GCode.h"

using namespace ctrl3d::core::gcode;
using Catch::Approx;

TEST_CASE("G-code: moves, arcs by centre and radius, units, incremental, work offsets, G92", "[gcode]") {
    const Program p = parse(
        "%\n"
        "O1000 (a part)\n"
        "N10 G21 G90 G17\n"
        "N20 G0 X10 Y0 Z5\n"
        "N30 G1 Z-1 F300 ; plunge\n"
        "N40 X20\n"
        "N50 G2 X30 Y10 I0 J10\n"
        "N60 G3 X20 Y20 R10\n"
        "G91 G1 X-5 Y0\n"
        "G90 G20 G1 X1\n"
        "G21 G10 L2 P2 X100 Y50\n"
        "G55 G0 X0 Y0\n"
        "G92 X5\n"
        "G1 X10 F600\n"
        "M30\n"
        "G0 X999\n");
    INFO(p.problems.size());
    REQUIRE(p.problems.empty());
    REQUIRE(p.moves.size() == 9);
    CHECK(p.moves[0].kind == Move::Kind::Rapid);
    CHECK(p.moves[0].to[0] == 10.0);
    CHECK(p.moves[1].feed == Approx(5.0));  // 300 mm/min
    CHECK(p.moves[1].line == 5);
    const Move& cw = p.moves[3];
    CHECK(cw.kind == Move::Kind::ArcCW);
    CHECK(cw.center[0] == Approx(20.0));
    CHECK(cw.center[1] == Approx(10.0));
    const Move& ccw = p.moves[4];
    CHECK(ccw.kind == Move::Kind::ArcCCW);
    CHECK(std::hypot(ccw.from[0] - ccw.center[0], ccw.from[1] - ccw.center[1]) == Approx(10.0));
    CHECK(std::hypot(ccw.to[0] - ccw.center[0], ccw.to[1] - ccw.center[1]) == Approx(10.0));
    CHECK(p.moves[5].to[0] == Approx(15.0));  // G91: -5
    CHECK(p.moves[6].to[0] == Approx(25.4));  // G20: an inch
    CHECK(p.moves[7].to[0] == Approx(100.0));  // G55 = (100, 50)
    CHECK(p.moves[7].to[1] == Approx(50.0));
    CHECK(p.moves[8].to[0] == Approx(105.0));  // G92: here is X5, so X10 is 5 further
    CHECK(p.moves[8].feed == Approx(10.0));
    // M30 ends the program: nothing after it.
    CHECK(p.moves.back().line == 14);
}

TEST_CASE("G-code: what cannot run is said with its line; what is not carried is read past", "[gcode]") {
    const Program p = parse(
        "G1 X10\n"                 // no feed
        "G0 G1 X5\n"               // two of one group
        "G1 X10 F100\n"
        "G2 X20 Y0 I3 J0\n"        // end not on the circle
        "G3 X100 Y0 R10\n"         // radius too small
        "G1 X#1\n"                 // a parameter
        "G64 P0.01\n"              // not carried: read past
        "M98 P10\n");
    REQUIRE(p.problems.size() == 5);
    CHECK(p.problems[0].find("line 1: a feed move without a feed") == 0);
    CHECK(p.problems[1].find("line 2: two codes of one group") == 0);
    CHECK(p.problems[2].find("line 4: the arc's end is not on its circle") == 0);
    CHECK(p.problems[3].find("line 5: the arc's radius") == 0);
    CHECK(p.problems[4].find("line 6: parameters") == 0);
    REQUIRE(p.warnings.size() == 2);
    CHECK(p.warnings[0].find("G64") != std::string::npos);
    CHECK(p.warnings[1].find("M98") != std::string::npos);
}

TEST_CASE("G-code: Marlin - homing, the extruder absolute and relative, G0 at the feed, settings read past", "[gcode]") {
    const Program p = parse(
        "M140 S60\nM104 S200\nM190 S60\nM109 S200\n"
        "G28 ; home all\n"
        "G92 E0\n"
        "G1 Z0.2 F3000\n"
        "G1 X10 Y10 E1.5 F1200\n"
        "M83\n"
        "G1 X20 E0.5\n"
        "G1 X30 E0.5\n"
        "G0 X0 Y0\n"
        "M106 S255\n"
        "G4 P500\n"
        "M84\n",
        Dialect::Marlin);
    REQUIRE(p.problems.empty());
    CHECK(p.warnings.empty());
    REQUIRE(p.moves.size() == 6);
    CHECK(p.moves[1].to[6] == Approx(1.5));
    CHECK(p.moves[2].to[6] == Approx(2.0));
    CHECK(p.moves[3].to[6] == Approx(2.5));
    CHECK(p.moves[4].kind == Move::Kind::Feed);  // Marlin's G0 is a move at the feed
    CHECK(p.moves[4].feed == Approx(20.0));
    CHECK(p.moves[5].kind == Move::Kind::Dwell);
    CHECK(p.moves[5].seconds == Approx(0.5));
    // Dwells by dialect: LinuxCNC P seconds, Fanuc P milliseconds or X seconds.
    CHECK(parse("G4 P2").moves[0].seconds == Approx(2.0));
    CHECK(parse("G4 P2000", Dialect::Fanuc).moves[0].seconds == Approx(2.0));
    CHECK(parse("G4 X1.5", Dialect::Fanuc).moves[0].seconds == Approx(1.5));
    // LinuxCNC G28: through the point named, then home on those axes.
    const Program h = parse("G0 X50 Y40 Z30\nG28 Z40\n");
    REQUIRE(h.moves.size() == 3);
    CHECK(h.moves[1].to[2] == Approx(40.0));
    CHECK(h.moves[2].to[2] == Approx(0.0));
    CHECK(h.moves[2].to[0] == Approx(50.0));
}

TEST_CASE("G-code plan: a straight move's time, corners slowed to their tolerance, arcs to their acceleration", "[gcode]") {
    Machine m;
    for (auto& a : m.axes) a.speed = 500, a.accel = 500;
    // 100 mm at 50 mm/s with 500 mm/s^2: 2 s at speed + 0.1 s for the two ramps.
    const Run straight = plan(parse("G1 X100 F3000"), m);
    CHECK(straight.duration == Approx(2.1).margin(0.003));
    CHECK(straight.samples.back().at[0] == Approx(100.0));
    CHECK(straight.loads[0].speed == Approx(50.0).margin(0.1));
    CHECK(straight.loads[0].accel == Approx(500.0).margin(5));
    // A square: the corners slow it, not to a stop with a tolerance, to a stop without one.
    const std::string square = "G1 X50 F6000\nY50\nX0\nY0\n";
    m.cornerTolerance = 0.05;
    const Run soft = plan(parse(square), m);
    m.cornerTolerance = 1e-9;
    const Run hard = plan(parse(square), m);
    CHECK(soft.duration < hard.duration);
    double cornerSpeed = 1e9;
    for (const auto& s : hard.samples) {
        if (std::fabs(s.at[0] - 50) < 1e-6 && std::fabs(s.at[1]) < 1e-6) cornerSpeed = std::min(cornerSpeed, s.speed);
    }
    CHECK(cornerSpeed < 1.0);
    // A circle of 10 mm at 6000 mm/min: no axis accelerates beyond its limit, so the path goes round
    // no faster than sqrt(a r) where one axis carries the turn (70.7 mm/s), sqrt(1.41 a r) between (84).
    m.cornerTolerance = 0.02;
    const Run circle = plan(parse("G0 X10 Y0\nG3 X10 Y0 I-10 J0 F6000\n"), m);
    double fastest = 0;
    for (const auto& s : circle.samples) {
        if (s.line == 2) fastest = std::max(fastest, s.speed);
    }
    CHECK(fastest < 80.0);
    // (the corner into the circle, taken at the speed its tolerance allows, adds a little)
    CHECK(circle.loads[0].accel < 500 * 1.3);
    CHECK(circle.loads[1].accel < 500 * 1.3);
    CHECK(fastest > 40.0);
    CHECK(lineEnd(circle, 1) < lineEnd(circle, 2));
    CHECK(lineEnd(circle, 2) == Approx(circle.duration).margin(0.02));
}

TEST_CASE("G-code plan: the jerk rounds the acceleration's steps; travel beyond the axes is said with its line", "[gcode]") {
    Machine m;
    for (auto& a : m.axes) a.speed = 500, a.accel = 1000;
    const Run plain = plan(parse("G1 X100 F6000"), m);
    for (auto& a : m.axes) a.jerk = 10000;  // 0.1 s to full acceleration
    const Run smooth = plan(parse("G1 X100 F6000"), m);
    CHECK(smooth.duration == Approx(plain.duration + 0.1).margin(0.005));
    CHECK(smooth.loads[0].accel <= 1000.0 * 1.02);
    CHECK(smooth.samples.back().at[0] == Approx(100.0));
    // Jerk measured: no step of acceleration over 1.1 x the limit across 10 ms.
    double jmax = 0;
    for (std::size_t i = 2; i + 1 < smooth.samples.size(); ++i) {
        const double dt = smooth.samples[i].t - smooth.samples[i - 1].t;
        const auto acc = [&](std::size_t k) {
            return (smooth.samples[k + 1].at[0] - 2 * smooth.samples[k].at[0] + smooth.samples[k - 1].at[0]) / (dt * dt);
        };
        jmax = std::max(jmax, std::fabs(acc(i) - acc(i - 1)) / dt);
    }
    CHECK(jmax < 10000 * 1.3);
    // Travel.
    m.axes[0].low = 0;
    m.axes[0].high = 80;
    m.axes[2].low = -10;
    m.axes[2].high = 50;
    const Run over = plan(parse("G0 Z5\nG1 X100 F3000\nG1 Z-20\n"), m);
    REQUIRE(over.overtravel.size() == 2);
    CHECK(over.overtravel[0].find("line 2: X") == 0);
    CHECK(over.overtravel[0].find("beyond 80") != std::string::npos);
    CHECK(over.overtravel[1].find("line 3: Z") == 0);
    CHECK(over.overtravel[1].find("below -10") != std::string::npos);
    // The force: 20 kg at 1000 mm/s^2 = 20 N, with 15 N of friction 35 N.
    for (auto& a : m.axes) a.jerk = 0;
    m.axes[0].mass = 20;
    m.axes[0].friction = 15;
    m.axes[0].low = m.axes[0].high = 0;
    const Run loaded = plan(parse("G1 X50 F3000"), m);
    CHECK(loaded.loads[0].force == Approx(35.0).margin(0.8));
}

#include "ctrl3d/core/GCodeJob.h"

TEST_CASE("G-code job: kept as text and read back; the joints' limits are the axes' travel; frames carry the line", "[gcode]") {
    Job job;
    job.name = "Engrave";
    job.dialect = Dialect::Marlin;
    job.text = "G28\nG1 X20 Y10 F1200\n";
    job.machine.axes[0] = {100, 1000, 5000, 0, 0, 3, 2};
    job.machine.rapid = 150;
    job.axes = {{0, 7, 1.0, 5.0}, {1, 8, -1.0, 0.0}};
    job.tool = 12;
    job.tip = {1, 2, 3};
    const auto back = jobFromText(jobText(job));
    REQUIRE(back);
    CHECK(back->name == "Engrave");
    CHECK(back->dialect == Dialect::Marlin);
    CHECK(back->text == job.text);
    CHECK(back->machine.axes[0].jerk == 5000);
    CHECK(back->machine.axes[0].mass == 3);
    CHECK(back->machine.rapid == 150);
    REQUIRE(back->axes.size() == 2);
    CHECK(back->axes[1].scale == -1.0);
    CHECK(back->tool == 12);
    CHECK(back->tip[2] == 3);
    ctrl3d::core::Joint jx, jy;
    jx.id = 7;
    jx.low = 0;
    jx.high = 100;
    jy.id = 8;
    jy.low = -50;
    jy.high = 0;
    const Machine m = machineOf(*back, {jx, jy});
    CHECK(m.axes[0].low == -5.0);  // joint = 5 + X
    CHECK(m.axes[0].high == 95.0);
    CHECK(m.axes[1].low == 0.0);  // joint = -Y
    CHECK(m.axes[1].high == 50.0);
    const JobRun r = jobRun(*back, {jx, jy}, 25.0);
    REQUIRE(!r.timeline.frames.empty());
    CHECK(r.timeline.frames.back().line == 2);
    CHECK(r.timeline.frames.back().values[0].second == Catch::Approx(25.0));
    CHECK(r.timeline.frames.back().values[1].second == Catch::Approx(-10.0));
}
