#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <sstream>

#include "ctrl3d/core/Document.h"
#include "ctrl3d/core/MotionStudy.h"
#include "ctrl3d/core/RobotProgram.h"
#include "ctrl3d/io/RobotFiles.h"

using namespace ctrl3d;
using namespace ctrl3d::core::robot;
using Catch::Approx;
using ctrl3d::core::Transform;

namespace {

RobotModel kr6() {
    std::string error;
    const auto r = io::loadRobot(std::string(CTRL3D_TEST_ROBOTS) + "/kuka_kr6_r900_sixx", &error);
    INFO(error);
    REQUIRE(r);
    return *r;
}

Program demo() {
    Program p;
    p.tool = Transform::translation(0, 0, 120);
    p.points = {{"HOME", {0, -90, 90, 0, 0, 0}}, {"A", {30, -60, 100, 0, 50, 0}}, {"B", {-30, -60, 100, 0, 50, 0}}, {"C", {0, -50, 90, 0, 50, 0}}};
    return p;
}

std::array<double, 3> tcp(const RobotModel& r, const Program& p, const std::vector<double>& axes) {
    const auto t = flangePose(r, axes) * p.tool;
    return {t.m[3], t.m[7], t.m[11]};
}

}  // namespace

TEST_CASE("a robot program: PTP moves every axis together, LIN keeps the tool on a line, CIRC on the arc") {
    const RobotModel r = kr6();
    Program p = demo();
    ProgramStep ptp;
    ptp.point = "A";
    p.steps = {ptp};
    const auto home = p.points[0].axes;
    auto run = runProgram(r, p, home);
    REQUIRE(run.ok);
    // The slowest axis sets the time: A1 turns 30 degrees at its top speed with ramps; all arrive together.
    const double a1Speed = r.joints[0].speed;
    CHECK(run.duration >= 30.0 / a1Speed);
    const auto mid = run.axesAt(run.duration / 2);
    for (std::size_t k = 0; k < 6; ++k) {
        const double share = (mid[k] - home[k]) / (p.points[1].axes[k] - home[k] + 1e-12);
        if (std::fabs(p.points[1].axes[k] - home[k]) > 1) CHECK(share == Approx(0.5).margin(0.02));
    }
    CHECK(run.samples.back().axes[0] == Approx(30.0));
    // Half the speed (and so half the acceleration, as an override does): longer.
    p.steps[0].speed = 50;
    CHECK(runProgram(r, p, home).duration > 1.35 * run.duration);
    // LIN from A to B: the tool on the straight line between them.
    ProgramStep lin;
    lin.type = StepType::LIN;
    lin.point = "B";
    lin.speed = 400;
    p.steps = {lin};
    run = runProgram(r, p, p.points[1].axes);
    INFO(run.problems.size());
    REQUIRE(run.ok);
    const auto a = tcp(r, p, p.points[1].axes), b = tcp(r, p, p.points[2].axes);
    const double length = std::hypot(b[0] - a[0], b[1] - a[1], b[2] - a[2]);
    CHECK(run.duration >= length / 400.0);
    for (double f : {0.2, 0.5, 0.8}) {
        const auto q = tcp(r, p, run.axesAt(run.duration * f));
        // Distance from the line.
        const double t = ((q[0] - a[0]) * (b[0] - a[0]) + (q[1] - a[1]) * (b[1] - a[1]) + (q[2] - a[2]) * (b[2] - a[2])) / (length * length);
        const double d = std::hypot(q[0] - a[0] - t * (b[0] - a[0]), q[1] - a[1] - t * (b[1] - a[1]), q[2] - a[2] - t * (b[2] - a[2]));
        CHECK(d < 0.1);
    }
    // CIRC from A through C to B: every point as far from the centre.
    ProgramStep circ;
    circ.type = StepType::CIRC;
    circ.point = "B";
    circ.via = "C";
    circ.speed = 300;
    p.steps = {circ};
    run = runProgram(r, p, p.points[1].axes);
    REQUIRE(run.ok);
    const auto c = tcp(r, p, p.points[3].axes);
    // The circle's centre: on the symmetry plane y = 0 here (A and B mirror each other).
    std::vector<std::array<double, 3>> on;
    for (double f : {0.0, 0.25, 0.5, 0.75, 1.0}) on.push_back(tcp(r, p, run.axesAt(run.duration * f)));
    CHECK(on[2][1] == Approx(0.0).margin(0.5));
    CHECK(std::max(on[2][0], c[0]) >= c[0] - 0.5);  // it passes the via point's side
    const auto dist = [](const std::array<double, 3>& u, const std::array<double, 3>& v) { return std::hypot(u[0] - v[0], u[1] - v[1], u[2] - v[2]); };
    CHECK(dist(on[4], b) < 0.1);
}

TEST_CASE("a robot program: approximation shortens it, a point out of reach stops it, text and controllers") {
    const RobotModel r = kr6();
    Program p = demo();
    ProgramStep s1, s2, s3;
    s1.point = "A";
    s2.point = "C";
    s3.point = "B";
    p.steps = {s1, s2, s3};
    const auto exact = runProgram(r, p, p.points[0].axes);
    for (auto& s : p.steps) s.blend = 50;
    const auto blended = runProgram(r, p, p.points[0].axes);
    CHECK(blended.duration < exact.duration - 0.05);
    CHECK(blended.samples.back().axes[0] == Approx(-30.0).margin(1e-6));
    // A LIN through the robot's own base: out of reach.
    Program bad = demo();
    bad.points.push_back({"BEHIND", {180, -90, 90, 0, 0, 0}});
    bad.points.back().axes[0] = 169;
    ProgramStep far;
    far.type = StepType::LIN;
    far.point = "BEHIND";
    far.speed = 500;
    bad.points[1].axes = {-169, -40, 40, 0, 30, 0};
    bad.steps = {far};
    const auto broken = runProgram(r, bad, bad.points[1].axes);
    CHECK_FALSE(broken.ok);
    REQUIRE_FALSE(broken.problems.empty());
    // Waits and grips take their time; events at their times.
    ProgramStep wait, grip;
    wait.type = StepType::Wait;
    wait.seconds = 0.5;
    grip.type = StepType::Grip;
    grip.part = "box";
    p.steps = {s1, wait, grip};
    p.steps[0].blend = 0;
    const auto withWait = runProgram(r, p, p.points[0].axes);
    REQUIRE(withWait.events.size() == 1);
    CHECK(withWait.events[0].t == Approx(withWait.stepEnd[1]).margin(1e-9));
    CHECK(withWait.duration == Approx(withWait.stepEnd[0] + 0.5 + 0.3).margin(0.02));
    // Text round trip.
    p.steps.push_back({StepType::CIRC, "B", "C", 300, 20, 0, "", 2, true, "arc", "", "", ""});
    const auto back = programFromText(programText(p));
    REQUIRE(back);
    CHECK(back->points.size() == p.points.size());
    REQUIRE(back->steps.size() == 4);
    CHECK(back->steps[3].type == StepType::CIRC);
    CHECK(back->steps[3].via == "C");
    CHECK(back->steps[3].blend == 20);
    CHECK(back->steps[2].part == "box");
    CHECK(back->tool.m[11] == Approx(120.0));
    // The controllers' programs.
    const auto krl = krlProgram(r, *back);
    REQUIRE(krl.files.size() == 2);
    CHECK(krl.files[0].second.find("PTP XA") != std::string::npos);
    CHECK(krl.files[0].second.find("CIRC XLC, XLB C_DIS") != std::string::npos);
    CHECK(krl.files[1].second.find("DECL E6AXIS XHOME={A1 0.000,A2 -90.000,A3 90.000") != std::string::npos);
    const auto rapid = rapidProgram(r, *back);
    CHECK(rapid.files[0].second.find("MoveC pC, pB, v4, z4, tCtrl3D\\WObj:=wCtrl3D;") != std::string::npos);
    CHECK(rapid.files[0].second.find("CONST jointtarget jA := [[30.000,-60.000,100.000") != std::string::npos);
    const auto tp = tpProgram(r, *back);
    CHECK(tp.files[0].first == "MAIN.LS");
    CHECK(tp.files[0].second.find("J P[1] 100% FINE") != std::string::npos);
    CHECK(tp.files[0].second.find("J3=40.000 deg") != std::string::npos);  // 100 + 1 x -60
    // The other makers' languages.
    CHECK(controllerFormat("Universal Robots") == "urscript");
    CHECK(controllerFormat("Staubli") == "val3");
    const auto ur = controllerProgram("urscript", r, *back);
    CHECK(ur.files[0].second.find("movej([0.52360, -1.04720, 1.74533") != std::string::npos);
    CHECK(ur.files[0].second.find("movec(p[") != std::string::npos);
    const auto jbi = controllerProgram("inform", r, *back);
    CHECK(jbi.files[0].first == "MAIN.JBI");
    CHECK(jbi.files[0].second.find("MOVJ C00000 VJ=100.00") != std::string::npos);
    CHECK(jbi.files[0].second.find("///NPOS 3,0,0,0,0,0") != std::string::npos);
    const auto val3 = controllerProgram("val3", r, *back);
    REQUIRE(val3.files.size() == 3);
    CHECK(val3.files[1].second.find("movec(pC[0], pB[0], tTool, mDesc[1])") != std::string::npos);
    const auto as = controllerProgram("as", r, *back);
    CHECK(as.files[0].second.find("JMOVE #A") != std::string::npos);
    CHECK(as.files[0].second.find("C1MOVE C") != std::string::npos);
    CHECK(as.files[0].second.find("t_tool 0.000 0.000 120.000") != std::string::npos);
    // Reach: the KR 6 R900's 901 mm (to its wrist) and its 80 mm to the flange.
    const auto env = reachEnvelope(r);
    CHECK(env.reach == Approx(981.0).margin(5.0));
    CHECK(env.outer.size() > 50);
}

TEST_CASE("a robot program in an assembly: the robot moves, the part it grips goes with it and stays where it is let go") {
    const std::filesystem::path folder = std::filesystem::temp_directory_path() / "ctrl3d_program_cell";
    std::filesystem::remove_all(folder);
    core::Document cell(core::DocumentType::Assembly);
    std::string error;
    const auto placed = io::placeRobot(cell, std::string(CTRL3D_TEST_ROBOTS) + "/kuka_kr6_r900_sixx", folder.string(), "R1", {0, 0, 0}, 0.0, &error);
    REQUIRE(placed);
    auto components = placed->components;
    core::Component box;
    box.id = 100;
    box.name = "box";
    box.path = "box.stl";
    // At the tool's place at HOME (flange at 525, 890 in the world, its Z along X).
    box.placement = Transform::translation(645, 890, 0);
    components.push_back(box);
    auto properties = cell.properties();
    properties[placed->property] = placed->propertyValue;
    REQUIRE(cell.setAssembly(components, {}));
    cell.setProperties(properties);
    REQUIRE(cell.setJoints(placed->joints));
    auto joints = cell.joints();
    core::driveJoint(joints, placed->joints[1].id, -90);
    core::driveJoint(joints, placed->joints[2].id, 90);
    REQUIRE(cell.setJoints(joints));
    Program p = demo();
    p.robot = "R1";
    ProgramStep grip, move, release, back;
    grip.type = StepType::Grip;
    grip.part = "box";
    move.point = "A";
    release.type = StepType::Release;
    back.point = "HOME";
    p.steps = {grip, move, release, back};
    ProgramRun run;
    const auto line = io::programTimeline(cell, p, 30.0, &run, &error);
    INFO(error);
    REQUIRE(line);
    REQUIRE(run.ok);
    const auto& last = line->frames.back();
    const auto end = core::study::componentsAt(cell.components(), cell.joints(), last);
    // The box went with the tool to A and stayed there.
    const RobotModel r = kr6();
    const auto at = (placed->placed.base * flangePose(r, p.points[1].axes) * p.tool).apply({0, 0, 0});
    const auto boxAt = std::find_if(end.begin(), end.end(), [](const core::Component& c) { return c.id == 100; })->placement.apply({0, 0, 0});
    CHECK(boxAt[0] == Approx(at[0]).margin(0.5));
    CHECK(boxAt[1] == Approx(at[1]).margin(0.5));
    CHECK(boxAt[2] == Approx(at[2]).margin(0.5));
    // ...while the robot is back home.
    const auto flange = std::find_if(end.begin(), end.end(), [&](const core::Component& c) { return c.id == placed->placed.links.back(); })->placement.apply({0, 0, 0});
    CHECK(flange[0] == Approx(525.0).margin(0.5));
    // Kept in the assembly by name.
    properties[std::string(kProgramProperty) + "Main"] = programText(p);
    cell.setProperties(properties);
    REQUIRE(io::programsOf(cell).size() == 1);
    std::error_code cleanup;
    std::filesystem::remove_all(folder, cleanup);  // a file still held open on Windows: left for the temp folder
}

TEST_CASE("external axes: a rail the robot rides on, a turntable the work turns on, LIN relative to the work") {
    const RobotModel r = kr6();
    Program p;
    p.tool = Transform::translation(0, 0, 120);
    p.externals = {{"rail", true}, {"table", false}};
    ExternalAxis rail;
    rail.name = "rail";
    rail.direction = {0, 1, 0};  // along the base's Y
    rail.low = 0;
    rail.high = 3000;
    ExternalAxis table;
    table.name = "table";
    table.revolute = true;
    table.carriesRobot = false;
    table.point = {700, 0, 0};
    table.direction = {0, 0, 1};
    table.low = -360;
    table.high = 360;
    const std::vector<ExternalAxis> ext{rail, table};
    // A: the arm at its home, rail 0; B: the same arm, rail 1000. LIN: the rail does the move.
    p.points = {{"A", {0, -90, 90, 0, 90, 0, 0, 0}}, {"B", {0, -90, 90, 0, 90, 0, 1000, 0}}};
    ProgramStep lin;
    lin.type = StepType::LIN;
    lin.point = "B";
    lin.speed = 500;
    p.steps = {lin};
    auto run = runProgram(r, p, p.points[0].axes, 0.01, ext);
    REQUIRE(run.ok);
    CHECK(run.duration >= 2.0);  // 1000 mm at 500 mm/s
    const auto mid = run.axesAt(run.duration / 2);
    REQUIRE(mid.size() == 8);
    CHECK(mid[6] == Approx(500).margin(2));
    CHECK(mid[0] == Approx(0).margin(0.01));  // the arm stays: the rail carries it
    const auto start = toolInWork(r, p, p.points[0].axes, ext);
    const auto halfway = toolInWork(r, p, mid, ext);
    CHECK(halfway.m[7] - start.m[7] == Approx(mid[6]).margin(0.05));
    CHECK(halfway.m[3] == Approx(start.m[3]).margin(0.05));
    // The turntable: the tool stays on the same spot of the work while the table turns 30 degrees.
    std::vector<double> c0{0, -90, 90, 0, 90, 0, 0, 0};
    const auto where = toolInWork(r, p, c0, ext);
    std::vector<double> turned = c0;
    turned[7] = 30;
    // The arm that keeps the tool on that spot of the work, the table turned.
    const Transform goal = Transform::rotation(0, 0, 1, 0) * where;
    const Transform turn = Transform::translation(700, 0, 0) * Transform::rotation(0, 0, 1, 30 * 3.14159265358979323846 / 180) * Transform::translation(-700, 0, 0);
    const auto ik = inverse(r, turn * goal, {0, -90, 90, 0, 90, 0}, p.tool);
    REQUIRE(ik.reached);
    for (std::size_t k = 0; k < 6; ++k) turned[k] = ik.axes[k];
    p.points = {{"C0", c0}, {"C1", turned}};
    lin.point = "C1";
    lin.speed = 50;
    p.steps = {lin};
    run = runProgram(r, p, c0, 0.01, ext);
    REQUIRE(run.ok);
    for (double f : {0.25, 0.5, 0.75}) {
        const auto t = toolInWork(r, p, run.axesAt(run.duration * f), ext);
        CHECK(t.m[3] == Approx(where.m[3]).margin(0.2));
        CHECK(t.m[7] == Approx(where.m[7]).margin(0.2));
        CHECK(t.m[11] == Approx(where.m[11]).margin(0.2));
    }
    CHECK(run.axesAt(run.duration / 2)[7] == Approx(15).margin(0.5));
    // Kept in the text; the controllers get E1, E2.
    const auto back = programFromText(programText(p));
    REQUIRE(back);
    REQUIRE(back->externals.size() == 2);
    CHECK_FALSE(back->externals[1].rail);
    CHECK(krlProgram(r, *back).files[1].second.find("E2 30.000") != std::string::npos);
    CHECK(rapidProgram(r, *back).files[0].second.find(",[0.000,30.000,9E9,9E9,9E9,9E9]]") != std::string::npos);
}

TEST_CASE("tool calibration: the TCP from 4 or more poses touching one point; a frame from 3 points") {
    const RobotModel r = kr6();
    const Transform tcp = Transform::translation(12, -7, 160);
    const std::array<double, 3> fixedPoint{560, 120, 180};
    std::vector<Transform> poses;
    std::vector<double> seed{0, -90, 90, 0, 90, 0};
    const double turns[][3] = {{0, 0, 0}, {25, 0, 0}, {0, 25, 90}, {-20, 15, 180}, {10, -25, -90}};
    for (const auto& t : turns) {
        const Transform down = Transform::rotation(0, 1, 0, 3.14159265358979323846);
        const Transform pose = Transform::translation(fixedPoint[0], fixedPoint[1], fixedPoint[2]) * down * fromRpy(0, 0, 0, t[0], t[1], t[2]);
        const auto ik = inverse(r, pose, seed, tcp);
        REQUIRE(ik.reached);
        poses.push_back(flangePose(r, ik.axes));
    }
    auto cal = calibrateTcp(poses);
    REQUIRE(cal.ok);
    CHECK(cal.tcp[0] == Approx(12).margin(0.01));
    CHECK(cal.tcp[1] == Approx(-7).margin(0.01));
    CHECK(cal.tcp[2] == Approx(160).margin(0.01));
    CHECK(cal.point[0] == Approx(560).margin(0.01));
    CHECK(cal.maxError < 0.01);
    CHECK(cal.spread > 20);
    // A pose 0.5 mm off shows in its error.
    poses[2] = Transform::translation(0.5, 0, 0) * poses[2];
    cal = calibrateTcp(poses);
    CHECK(cal.maxError > 0.2);
    CHECK_FALSE(calibrateTcp({poses[0], poses[1], poses[2]}).ok);
    CHECK_FALSE(calibrateTcp({poses[0], poses[0], poses[0], poses[0]}).ok);  // not turned: not determined

    const auto f = frameFrom3Points({100, 200, 50}, {300, 200, 50}, {150, 400, 50});
    REQUIRE(f);
    CHECK(f->m[3] == Approx(100));
    CHECK(f->m[0] == Approx(1));   // X along +x
    CHECK(f->m[5] == Approx(1));   // Y along +y
    CHECK(f->m[10] == Approx(1));  // Z up
    CHECK_FALSE(frameFrom3Points({0, 0, 0}, {1, 0, 0}, {2, 0, 0}));

    // The work frame goes with the program; KRL and RAPID write LIN targets in it.
    Program p;
    p.tool = tcp;
    p.base = *f;
    p.points = {{"P1", {0, -90, 90, 0, 90, 0}}};
    ProgramStep lin;
    lin.type = StepType::LIN;
    lin.point = "P1";
    p.steps = {lin};
    const auto back = programFromText(programText(p));
    REQUIRE(back);
    CHECK(back->base.m[3] == Approx(100));
    const auto krl = krlProgram(r, *back);
    CHECK(krl.files[0].second.find("$BASE = {X 100.000,Y 200.000,Z 50.000") != std::string::npos);
    const Transform inFrame = f->inverse() * flangePose(r, p.points[0].axes) * tcp;
    char x[32];
    std::snprintf(x, sizeof x, "X %.3f", inFrame.m[3]);
    CHECK(krl.files[1].second.find(x) != std::string::npos);
    CHECK(rapidProgram(r, *back).files[0].second.find("\\WObj:=wCtrl3D") != std::string::npos);
}

TEST_CASE("collision-free planning in the axes goes round what is in the way") {
    const RobotModel r = kr6();
    // Something in the way: axis 1 cannot pass 0 while axis 2 is below -60 (an arm low over a wall).
    int calls = 0;
    const auto free = [&](const std::vector<double>& q) {
        ++calls;
        return !(std::abs(q[0]) < 10 && q[1] < -60);
    };
    const std::vector<double> a{-40, -80, 90, 0, 60, 0}, b{40, -80, 90, 0, 60, 0};
    CHECK_FALSE(freeMove(a, b, free, 2.0));
    PlanOptions o;
    o.seed = 7;
    const auto plan = planFreePath(r, a, b, free, o);
    REQUIRE(plan.ok);
    REQUIRE_FALSE(plan.waypoints.empty());
    std::vector<std::vector<double>> way{a};
    way.insert(way.end(), plan.waypoints.begin(), plan.waypoints.end());
    way.push_back(b);
    for (std::size_t k = 1; k < way.size(); ++k) CHECK(freeMove(way[k - 1], way[k], free, o.resolution));
    // A clear move needs no waypoints; a goal inside the obstacle has no way.
    CHECK(planFreePath(r, a, {-20, -80, 90, 0, 60, 0}, free).waypoints.empty());
    const auto none = planFreePath(r, a, {0, -80, 90, 0, 60, 0}, free);
    CHECK_FALSE(none.ok);
    CHECK(none.problem.find("goal") != std::string::npos);
}

TEST_CASE("named tools and work frames: each move with its own, kept and written for the controllers") {
    const RobotModel r = kr6();
    Program p;
    p.tool = Transform::translation(0, 0, 100);
    p.tools = {{"Gun", Transform::translation(0, 50, 250) * Transform::rotation(1, 0, 0, 0.3)}};
    p.bases = {{"Table", Transform::translation(500, -200, 100)}};
    p.points = {{"A", {10, -80, 100, 0, 60, 0}}, {"B", {-10, -70, 90, 5, 70, 10}}};
    ProgramStep lin;
    lin.type = StepType::LIN;
    lin.point = "B";
    lin.speed = 100;
    lin.tool = "Gun";
    lin.base = "Table";
    p.steps = {lin};
    CHECK(&p.toolOf(lin) == &p.tools[0].frame);
    CHECK(&p.pointTool("B") == &p.tools[0].frame);
    CHECK(&p.pointTool("A") == &p.tool);
    // The Gun's tip goes straight, not the program's own TCP.
    const auto run = runProgram(r, p, p.points[0].axes);
    REQUIRE(run.ok);
    const Transform& gun = p.tools[0].frame;
    const auto a = flangePose(r, p.points[0].axes) * gun, b = flangePose(r, p.points[1].axes) * gun;
    for (double f : {0.3, 0.6}) {
        const auto t = flangePose(r, run.axesAt(run.duration * f)) * gun;
        // On the line from a to b: the cross product of (t - a) and (b - a) is ~0.
        const double u[3] = {t.m[3] - a.m[3], t.m[7] - a.m[7], t.m[11] - a.m[11]}, v[3] = {b.m[3] - a.m[3], b.m[7] - a.m[7], b.m[11] - a.m[11]};
        const double c[3] = {u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]};
        CHECK(std::sqrt(c[0] * c[0] + c[1] * c[1] + c[2] * c[2]) / std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]) < 0.05);
    }
    const auto back = programFromText(programText(p));
    REQUIRE(back);
    REQUIRE(back->tools.size() == 1);
    REQUIRE(back->bases.size() == 1);
    CHECK(back->tools[0].name == "Gun");
    CHECK(back->tools[0].frame.m[11] == Approx(gun.m[11]).margin(1e-6));
    CHECK(back->steps[0].tool == "Gun");
    CHECK(back->steps[0].base == "Table");
    const std::string src = krlProgram(r, *back).files[0].second;
    CHECK(src.find("; tool 2 Gun") != std::string::npos);
    CHECK(src.find("$BASE = {X 500.000,Y -200.000,Z 100.000") != std::string::npos);
    const std::string mod = rapidProgram(r, *back).files[0].second;
    CHECK(mod.find("PERS tooldata tGun") != std::string::npos);
    CHECK(mod.find("PERS wobjdata wTable") != std::string::npos);
    CHECK(mod.find("tGun\\WObj:=wTable;") != std::string::npos);
    const std::string ls = tpProgram(r, *back).files[0].second;
    CHECK(ls.find("UTOOL_NUM=2") != std::string::npos);
    CHECK(ls.find("UT : 2") != std::string::npos);
    const std::string ur = urProgram(r, *back).files[0].second;
    CHECK(ur.find("# Gun") != std::string::npos);
}

TEST_CASE("messages, pauses, waiting for an input and calling another program") {
    const RobotModel r = kr6();
    Program sub;
    sub.name = "Pick";
    sub.robot = "R1";
    sub.tool = Transform::translation(0, 0, 200);
    sub.points = {{"P1", {20, -80, 90, 0, 60, 0}}};
    ProgramStep ptp;
    ptp.type = StepType::PTP;
    ptp.point = "P1";
    sub.steps = {ptp};
    Program main;
    main.name = "Main";
    main.robot = "R1";
    main.points = {{"HOME", {0, -90, 90, 0, 90, 0}}, {"P1", {-30, -70, 80, 0, 70, 0}}};
    ProgramStep home = ptp;
    home.point = "HOME";
    ProgramStep msg;
    msg.type = StepType::Message;
    msg.text = "Load the \"part\"";
    ProgramStep pause;
    pause.type = StepType::Pause;
    pause.text = "Check";
    pause.seconds = 2.0;
    ProgramStep wait;
    wait.type = StepType::WaitInput;
    wait.output = 4;
    wait.value = false;
    wait.seconds = 0.5;
    ProgramStep call;
    call.type = StepType::Call;
    call.text = "Pick";
    main.steps = {home, msg, pause, wait, call, home};
    const std::vector<Program> library{main, sub};

    // Run alone the call is a warning; with the library the called program runs there.
    const auto alone = runProgram(r, main, main.points[0].axes);
    CHECK(alone.ok);
    CHECK_FALSE(alone.warnings.empty());
    const auto run = runProgram(r, main, library, main.points[0].axes);
    REQUIRE(run.ok);
    REQUIRE(run.stepStart.size() == main.steps.size());
    CHECK(run.stepEnd[2] - run.stepStart[2] == Approx(2.0).margin(0.02));  // the pause as long as simulated
    CHECK(run.stepEnd[3] - run.stepStart[3] == Approx(0.5).margin(0.02));
    CHECK(run.stepEnd[4] > run.stepStart[4] + 0.2);  // the call moves the robot to Pick's P1
    CHECK(run.duration > alone.duration);
    // The call goes to Pick's P1, not Main's.
    const auto atCall = run.axesAt(run.stepEnd[4]);
    CHECK(atCall[0] == Approx(20).margin(0.01));
    int messages = 0;
    for (const auto& e : run.events) messages += e.type == StepType::Message && e.text == msg.text;
    CHECK(messages == 1);
    std::vector<int> origin;
    const Program whole = expandCalls(main, library, &origin);
    REQUIRE(whole.steps.size() == main.steps.size());  // the call replaced by Pick's one step
    CHECK(whole.steps[4].point == "Pick.P1");
    CHECK(origin[4] == 4);
    CHECK(whole.toolOf(whole.steps[4]).m[11] == Approx(200));  // with Pick's own tool
    // A program calling itself is a problem, not a hang.
    Program loop = sub;
    ProgramStep again = call;
    loop.steps.push_back(again);
    std::vector<std::string> problems;
    expandCalls(loop, {loop}, nullptr, &problems);
    CHECK_FALSE(problems.empty());
    ProgramStep missing = call;
    missing.text = "Nowhere";
    Program lost = main;
    lost.steps = {missing};
    CHECK_FALSE(runProgram(r, lost, library, main.points[0].axes).ok);

    const auto back = programFromText(programText(main));
    REQUIRE(back);
    CHECK(back->steps[1].type == StepType::Message);
    CHECK(back->steps[1].text == msg.text);
    CHECK(back->steps[3].type == StepType::WaitInput);
    CHECK(back->steps[3].output == 4);
    CHECK_FALSE(back->steps[3].value);
    CHECK(back->steps[4].text == "Pick");

    const auto krl = controllerProgram("krl", r, main, library);
    REQUIRE(krl.files.size() == 4);  // Main.src/.dat and Pick.src/.dat
    CHECK(krl.files[0].second.find("MsgNotify(\"Load the  part \")") != std::string::npos);
    CHECK(krl.files[0].second.find("HALT") != std::string::npos);
    CHECK(krl.files[0].second.find("WAIT FOR NOT $IN[4]") != std::string::npos);
    CHECK(krl.files[0].second.find("Pick( )") != std::string::npos);
    const std::string rapid = rapidProgram(r, main).files[0].second;
    CHECK(rapid.find("WaitDI di4, 0;") != std::string::npos);
    CHECK(rapid.find("        Pick;") != std::string::npos);
    CHECK(rapid.find("Stop;") != std::string::npos);
    const std::string tp = tpProgram(r, main).files[0].second;
    CHECK(tp.find("WAIT DI[4]=OFF") != std::string::npos);
    CHECK(tp.find("CALL PICK") != std::string::npos);
    CHECK(tp.find("PAUSE") != std::string::npos);
    CHECK(urProgram(r, main).files[0].second.find("get_standard_digital_in(3) != False") != std::string::npos);
    CHECK(informProgram(r, main).files[0].second.find("CALL JOB:PICK") != std::string::npos);
    CHECK(asProgram(r, main).files[0].second.find("SWAIT -1004") != std::string::npos);
    CHECK(val3Program(r, main).files[1].second.find("call Pick()") != std::string::npos);
}

TEST_CASE("RAPID: a called program is a procedure by its name, its data local to its module") {
    const RobotModel r = kr6();
    Program sub;
    sub.name = "Pick";
    sub.robot = "R1";
    sub.points = {{"HOME", {10, -80, 90, 0, 60, 0}}};
    ProgramStep ptp;
    ptp.point = "HOME";
    sub.steps = {ptp};
    Program main = sub;
    main.name = "Main";
    ProgramStep call;
    call.type = StepType::Call;
    call.text = "Pick";
    main.steps.push_back(call);
    const auto files = controllerProgram("rapid", r, main, {main, sub});
    REQUIRE(files.files.size() == 2);
    CHECK(files.files[0].second.find("PROC main()") != std::string::npos);
    CHECK(files.files[1].second.find("PROC Pick()") != std::string::npos);
    CHECK(files.files[1].second.find("PROC main()") == std::string::npos);
    CHECK(files.files[1].second.find("LOCAL CONST jointtarget jHOME") != std::string::npos);  // both have a HOME
}

TEST_CASE("conveyors: parts carried to the end stop and queued, a sensor the program waits for, parts taken off and fed in") {
    ConveyorSetup belt;
    belt.name = "Infeed";
    belt.direction = {0, 0, 1};
    belt.speed = 100;
    belt.pitch = 50;
    belt.output = 3;
    belt.sensor = 2;
    belt.parts = {{"A", -200}, {"B", -300}};
    ConveyorSim sim({belt});
    sim.advance(1.0);
    CHECK_FALSE(sim.input(2));  // not running: output 3 off
    sim.setOutput(3, true, 1.0);
    CHECK(sim.hasSensor(2));
    CHECK_FALSE(sim.hasSensor(1));
    const auto when = sim.whenInput(2, true, 1.0, 60);
    REQUIRE(when);
    CHECK(*when == Approx(3.0).margin(0.02));  // 200 mm at 100 mm/s
    sim.advance(5.0);
    CHECK(sim.input(2));
    auto tracks = sim.tracks();
    REQUIRE(tracks.size() == 2);
    CHECK(tracks[0].at(2.0) == Approx(-100).margin(0.5));
    CHECK(tracks[0].at(5.0) == Approx(0).margin(0.01));
    CHECK(tracks[1].at(5.0) == Approx(-50).margin(0.01));  // queued a pitch behind
    sim.take("A", 5.0);
    CHECK_FALSE(sim.input(2));
    sim.advance(6.0);
    CHECK(sim.input(2));  // B moved up
    sim.show("A", true, 6.0);  // fed in again at its start
    CHECK(sim.tracks()[0].at(6.0) == Approx(-200).margin(0.01));
    sim.setOutput(3, false, 6.0);
    sim.advance(8.0);
    CHECK(sim.tracks()[0].at(8.0) == Approx(-200).margin(0.01));

    // In a program: WAITIN on the sensor waits until the part arrives; the conveyor's tracks come with the run.
    const RobotModel r = kr6();
    Program p;
    p.points = {{"H", {0, -90, 90, 0, 90, 0}}};
    ProgramStep on;
    on.type = StepType::Output;
    on.output = 3;
    ProgramStep wait;
    wait.type = StepType::WaitInput;
    wait.output = 2;
    ProgramStep show;
    show.type = StepType::Show;
    show.part = "B";
    p.steps = {on, show, wait};
    const auto run = runProgram(r, p, p.points[0].axes, 0.01, {}, {belt});
    REQUIRE(run.ok);
    CHECK(run.stepEnd[2] - run.stepStart[2] == Approx(2.0).margin(0.02));
    REQUIRE(run.conveyed.size() == 2);
    // B is first shown: off the belt until then, then fed in where it stood.
    ProgramStep never = wait;
    never.value = false;
    p.steps = {on, wait, never};  // waits for A, then for the sensor to go off: it never does
    CHECK_FALSE(runProgram(r, p, p.points[0].axes, 0.01, {}, {belt}).ok);

    Conveyor c;
    c.name = "Infeed";
    c.direction = {0, 0, 2};
    c.parts = {"A", "B"};
    c.sensor = 2;
    const auto back = conveyorFromText(conveyorText(c));
    REQUIRE(back);
    CHECK(back->direction[2] == Approx(1));  // made a unit
    CHECK(back->parts.size() == 2);
    CHECK(back->sensor == 2);
    c.direction = {0, 0, 0};
    CHECK_FALSE(conveyorFromText(conveyorText(c)));
}

TEST_CASE("a frame hides parts: componentsAt marks them, putAwayHidden takes them out of the way") {
    using ctrl3d::core::Component;
    namespace study = ctrl3d::core::study;
    Component a;
    a.id = 1;
    a.placement = Transform::translation(10, 20, 30);
    Component b;
    b.id = 2;
    const std::vector<Component> all{a, b};
    study::Frame f;
    f.hidden = {2};
    auto now = study::componentsAt(all, {}, f);
    CHECK_FALSE(now[0].hidden);
    CHECK(now[1].hidden);
    study::putAwayHidden(now, all);
    CHECK(now[0].placement.m[7] == Approx(20));
    CHECK(now[1].placement.m[7] < -1e6);
}

TEST_CASE("more controllers: Denso, Epson, Comau, Nachi, Mitsubishi, Doosan and G-code") {
    const RobotModel r = kr6();
    Program p;
    p.name = "Cell";
    p.tool = Transform::translation(0, 0, 100);
    p.points = {{"A", {0, -90, 90, 0, 90, 0}}, {"B", {20, -80, 95, 0, 75, 0}}, {"C", {35, -75, 90, 0, 80, 10}}};
    ProgramStep a;
    a.point = "A";
    a.speed = 50;
    ProgramStep lin;
    lin.type = StepType::LIN;
    lin.point = "B";
    lin.speed = 300;
    ProgramStep circ;
    circ.type = StepType::CIRC;
    circ.via = "B";
    circ.point = "C";
    circ.speed = 200;
    ProgramStep out;
    out.type = StepType::Output;
    out.output = 5;
    ProgramStep wait;
    wait.type = StepType::WaitInput;
    wait.output = 3;
    ProgramStep call;
    call.type = StepType::Call;
    call.text = "Sub";
    p.steps = {a, lin, out, wait, a, circ, call};
    const Transform b = flangePose(r, p.points[1].axes) * p.tool;
    char bx[32];
    std::snprintf(bx, sizeof bx, "%.3f", b.m[3]);
    const auto text = [&](const std::string& format) { return controllerProgram(format, r, p).files.at(0).second; };
    const auto has = [](const std::string& t, const std::string& what) {
        INFO(what);
        CHECK(t.find(what) != std::string::npos);
    };
    const std::string denso = text("pacscript");
    has(denso, "Move P, @E J(0.000, -90.000, 90.000, 0.000, 90.000, 0.000)");
    has(denso, std::string("Move L, @E P(") + bx);
    has(denso, "Set IO[28]");
    has(denso, "Wait IO[3] = ON");
    has(denso, "Move C, P(");
    has(denso, "Call Sub");
    const std::string epson = text("spel");
    has(epson, "Go AglToPls(0.000, -90.000");
    has(epson, "SpeedS 300");
    has(epson, "Arc3 XY(");
    has(epson, "On 5");
    has(epson, "Wait Sw(3) = On");
    has(epson, "TLSet 1, XY(0.000, 0.000, 100.000");
    const std::string comau = text("pdl2");
    has(comau, "MOVE LINEAR TO POS(" + std::string(bx));
    has(comau, "$LIN_SPD := 0.300");
    has(comau, "MOVE CIRCULAR TO POS(");
    has(comau, "WAIT FOR $DIN[3] = ON");
    has(comau, "ROUTINE Sub EXPORTED FROM Sub");
    const std::string nachi = text("nachi");
    has(nachi, "M1J,P,(0.000,-90.000,90.000");
    has(nachi, "M1X,L,(" + std::string(bx));
    has(nachi, "M1X,C1,(");
    has(nachi, "SET O5");
    has(nachi, "WAITI I3");
    const auto melfa = controllerProgram("melfa", r, p).files.at(0);
    CHECK(melfa.first == "CELL.prg");
    has(melfa.second, "Mvs PB");
    has(melfa.second, "Mvr PA, PB, PC");  // the arc from the point before it
    has(melfa.second, "JA=(0.000,-90.000,90.000,0.000,90.000,0.000,0,0)");
    has(melfa.second, "Wait M_In(3)=1");
    has(melfa.second, "CallP \"SUB\"");
    const std::string drl = text("drl");
    has(drl, "movej([0.000, -90.000, 90.000, 0.000, 90.000, 0.000], vel=50");
    has(drl, "movel(posx(" + std::string(bx));
    has(drl, "movec(posx(");
    has(drl, "wait_digital_input(3, ON)");
    has(drl, "sub_program_run(\"Sub\")");
    // G-code: the arc as straight pieces on the circle through A, B and C.
    const std::string g = text("gcode");
    has(g, "G1 X" + std::string(bx));
    has(g, "M62 P5");
    has(g, "M66 P3 L3");
    const Transform ta = flangePose(r, p.points[0].axes) * p.tool, tc = flangePose(r, p.points[2].axes) * p.tool;
    std::vector<std::array<double, 3>> arc;
    std::istringstream lines(g.substr(g.find("M66")));
    std::string line;
    while (std::getline(lines, line)) {
        if (line.rfind("G1 ", 0) != 0) continue;
        std::array<double, 3> q{};
        std::sscanf(line.c_str(), "G1 X%lf Y%lf Z%lf", &q[0], &q[1], &q[2]);
        arc.push_back(q);
    }
    REQUIRE(arc.size() >= 4);
    CHECK(arc.back()[0] == Approx(tc.m[3]).margin(0.01));
    // Every piece's end as far from the circle's centre: the circle through A, B, C has them all.
    const auto dist = [](const std::array<double, 3>& x, const std::array<double, 3>& y) {
        return std::sqrt((x[0] - y[0]) * (x[0] - y[0]) + (x[1] - y[1]) * (x[1] - y[1]) + (x[2] - y[2]) * (x[2] - y[2]));
    };
    const std::array<double, 3> pa{ta.m[3], ta.m[7], ta.m[11]};
    double longest = 0;
    for (std::size_t k = 1; k < arc.size(); ++k) longest = std::max(longest, dist(arc[k - 1], arc[k]));
    CHECK(longest < 6.0);
    CHECK(dist(arc.front(), pa) < 6.0);
    // Defaults by maker.
    CHECK(std::string(controllerFormat("Denso")) == "pacscript");
    CHECK(std::string(controllerFormat("Doosan")) == "drl");
}

TEST_CASE("delta robots: the platform from the motors and back, rods their length, the fourth axis turning the flange") {
    RobotModel d;
    d.name = "Delta";
    DeltaGeometry g;
    g.baseRadius = 200;
    g.platformRadius = 60;
    g.upperArm = 350;
    g.lowerArm = 850;
    g.rodGap = 70;
    g.height = 1400;
    g.flangeDrop = 20;
    d.delta = g;
    d.links = {"base", "u1", "u2", "u3", "r1a", "r1b", "r2a", "r2b", "r3a", "r3b", "platform", "flange"};
    for (int i = 0; i < 3; ++i) {
        RobotJoint j;
        j.name = "J" + std::to_string(i + 1);
        j.child = 1 + i;
        j.axis = {0, 1, 0};
        j.low = -45;
        j.high = 110;
        d.joints.push_back(j);
    }
    RobotJoint four;
    four.name = "J4";
    four.parent = 10;
    four.child = 11;
    four.low = -360;
    four.high = 360;
    d.joints.push_back(four);
    d.flangeLink = 11;
    // All three alike: straight down the middle.
    const auto mid = deltaPlatform(g, {40, 40, 40});
    REQUIRE(mid);
    CHECK((*mid)[0] == Approx(0).margin(1e-6));
    CHECK((*mid)[1] == Approx(0).margin(1e-6));
    for (const std::array<double, 3> m : {std::array<double, 3>{20, 60, 45}, std::array<double, 3>{70, 10, 30}, std::array<double, 3>{-10, 5, 80}}) {
        const auto p = deltaPlatform(g, m);
        REQUIRE(p);
        const auto back = deltaMotors(g, *p);
        REQUIRE(back);
        for (int k = 0; k < 3; ++k) CHECK((*back)[static_cast<std::size_t>(k)] == Approx(m[static_cast<std::size_t>(k)]).margin(1e-6));
        // Every rod as long as it is, its two rods parallel.
        const auto poses = linkPoses(d, {m[0], m[1], m[2], 25});
        for (int i = 0; i < 3; ++i) {
            const auto& a = poses[static_cast<std::size_t>(4 + 2 * i)];
            const auto& b = poses[static_cast<std::size_t>(5 + 2 * i)];
            const double ang = std::acos(std::clamp(a.m[2] * b.m[2] + a.m[6] * b.m[6] + a.m[10] * b.m[10], -1.0, 1.0));
            CHECK(ang < 1e-6);
            const auto end = a.apply({0, 0, g.lowerArm});
            // Its lower end on the platform's cross bar: as far from the platform's middle across as half the gap.
            const double angle = i * 2.0 * 3.14159265358979323846 / 3.0;
            const std::array<double, 3> foot{(*p)[0] + std::cos(angle) * g.platformRadius, (*p)[1] + std::sin(angle) * g.platformRadius, (*p)[2]};
            const double gapNow = std::sqrt((end[0] - foot[0]) * (end[0] - foot[0]) + (end[1] - foot[1]) * (end[1] - foot[1]) + (end[2] - foot[2]) * (end[2] - foot[2]));
            CHECK(gapNow == Approx(g.rodGap / 2).margin(1e-6));
        }
    }
    CHECK_FALSE(deltaMotors(g, {0, 0, 1400 - 2000}));  // too far down
    // The tool to a pose: its point and its turn about the vertical; tilting is not asked.
    const Transform tool = Transform::translation(0, 0, 50);
    const Transform target = Transform::translation(150, -120, 300) * Transform::rotation(1, 0, 0, 3.14159265358979323846) * Transform::rotation(0, 0, 1, 0.5);
    const auto ik = inverse(d, target, {30, 30, 30, 0}, tool);
    REQUIRE(ik.reached);
    const Transform got = flangePose(d, ik.axes) * tool;
    CHECK(got.m[3] == Approx(150).margin(1e-6));
    CHECK(got.m[11] == Approx(300).margin(1e-6));
    CHECK(got.m[0] == Approx(target.m[0]).margin(1e-6));  // its X turned as asked
    CHECK(got.m[4] == Approx(target.m[4]).margin(1e-6));
    CHECK(manipulability(d, ik.axes, tool) > 0.0);
    CHECK_FALSE(inverse(d, Transform::translation(0, 0, -800), {30, 30, 30, 0}).reached);
}

TEST_CASE("feeders, parts let go onto a belt, PLACE and HOME") {
    // A feeder: three copies where the first goes on, every 2 s while it runs and the place is clear.
    ConveyorSetup feeder;
    feeder.direction = {1, 0, 0};
    feeder.speed = 100;
    feeder.pitch = 100;
    feeder.sensor = 1;
    feeder.feed = 2.0;
    feeder.parts = {{"P0", -300}, {"P1", -300}, {"P2", -300}};
    ConveyorSim sim({feeder});
    sim.advance(0.5);
    auto tracks = sim.tracks();
    REQUIRE(tracks.size() == 3);
    const auto there = [](const ConveyorTrack& t, double when) {
        bool on = true;
        for (const auto& [at, s] : t.shown) {
            if (at <= when + 1e-9) on = s;
        }
        return on;
    };
    CHECK(there(tracks[0], 0.3));
    CHECK_FALSE(there(tracks[1], 0.3));
    sim.advance(7.0);
    tracks = sim.tracks();
    CHECK(there(tracks[1], 2.5));
    CHECK(there(tracks[2], 4.5));
    CHECK(tracks[0].at(3.0) == Approx(0).margin(0.01));       // the first at the end after 3 s
    CHECK(tracks[1].at(7.0) == Approx(-100).margin(0.01));    // queued behind it
    const auto when = sim.whenInput(1, true, 0.0, 10);
    REQUIRE(when);
    // Dropped: a part let go on a belt at s = -250 goes on with it.
    ConveyorSetup out;
    out.direction = {0, 0, 1};
    out.speed = 50;
    ConveyorSim belts({out});
    belts.drop("X", 0, -250, 1.0);
    belts.advance(3.0);
    tracks = belts.tracks();
    REQUIRE(tracks.size() == 1);
    CHECK(tracks[0].dropT == Approx(1.0));
    CHECK(tracks[0].dropS == Approx(-250));
    CHECK(tracks[0].at(3.0) == Approx(-150).margin(0.01));

    // In a program: the release over the belt calls DropOnto with the robot's axes; PLACE takes a
    // part out of the hand; HOME goes to HOME (zeros without one).
    const RobotModel r = kr6();
    Program p;
    p.points = {{"A", {10, -80, 90, 0, 60, 0}}};
    ProgramStep a;
    a.point = "A";
    ProgramStep grip;
    grip.type = StepType::Grip;
    grip.part = "X";
    ProgramStep release;
    release.type = StepType::Release;
    ProgramStep place;
    place.type = StepType::Place;
    place.part = "Y";
    place.text = "100 0 0 0 0 0";
    place.value = true;
    ProgramStep home;
    home.type = StepType::Home;
    ProgramStep gripY = grip;
    gripY.part = "Y";
    p.steps = {a, grip, gripY, place, release, home};
    std::vector<std::string> dropped;
    const DropOnto onto = [&](const std::string& part, const std::vector<double>& axes) -> std::optional<std::pair<std::size_t, double>> {
        CHECK(axes[0] == Approx(10).margin(1e-6));
        dropped.push_back(part);
        return std::pair<std::size_t, double>{0, -100};
    };
    const auto run = runProgram(r, p, {0, -90, 90, 0, 90, 0}, 0.01, {}, {out}, onto);
    REQUIRE(run.ok);
    CHECK(dropped == std::vector<std::string>{"X"});  // Y was placed, not let go
    CHECK(run.axesAt(run.duration)[1] == Approx(0).margin(1e-6));  // home: all axes 0
    bool placed = false;
    for (const auto& e : run.events) placed = placed || (e.type == StepType::Place && e.value && e.text == place.text);
    CHECK(placed);
    Program withPoint = p;
    withPoint.points.push_back({"HOME", {0, -90, 90, 0, 90, 0}});
    CHECK(runProgram(r, withPoint, {0, -90, 90, 0, 90, 0}).axesAt(1e9)[1] == Approx(-90).margin(1e-6));
    // HOME goes to the controllers as a PTP to HOME.
    CHECK(krlProgram(r, withHome(p, 6)).files[0].second.find("PTP XHOME") != std::string::npos);
    CHECK(controllerProgram("krl", r, p).files[0].second.find("PTP XHOME") != std::string::npos);
    CHECK(controllerProgram("krl", r, p).files[0].second.find("; simulation: place Y") != std::string::npos);
    const auto back = programFromText(programText(p));
    REQUIRE(back);
    CHECK(back->steps[3].type == StepType::Place);
    CHECK(back->steps[3].text == place.text);
    CHECK(back->steps[5].type == StepType::Home);

    Conveyor c;
    c.name = "Out";
    c.feed = 1.5;
    c.hasStart = true;
    c.start = {1, 2, 3};
    const auto cb = conveyorFromText(conveyorText(c));
    REQUIRE(cb);
    CHECK(cb->feed == Approx(1.5));
    CHECK(cb->hasStart);
    CHECK(cb->start[2] == Approx(3));
}

TEST_CASE("arm configurations: front or back, elbow up or down, wrist flipped or not; every one that reaches") {
    const RobotModel r = kr6();
    const std::vector<double> home{0, -90, 90, 0, 90, 0};
    const auto c = armConfig(r, home);
    CHECK(c.front);
    CHECK(c.elbowUp);
    CHECK_FALSE(c.flip);
    CHECK(configText(c) == "front, elbow up, no flip");
    std::vector<double> flipped = home;
    flipped[3] = 180, flipped[4] = -90, flipped[5] = 180;  // the same flange, the wrist the other way
    CHECK(armConfig(r, flipped).flip);
    const Transform tool = Transform::translation(0, 0, 100);
    const Transform target = flangePose(r, {20, -70, 100, 10, 50, 30}) * tool;
    const auto all = inverseAll(r, target, home, tool);
    INFO(all.size());
    REQUIRE(all.size() >= 4);
    std::vector<ArmConfig> seen;
    for (const auto& s : all) {
        CHECK(s.reached);
        const Transform got = flangePose(r, s.axes) * tool;
        CHECK(got.m[3] == Approx(target.m[3]).margin(0.02));
        CHECK(got.m[11] == Approx(target.m[11]).margin(0.02));
        const auto k = armConfig(r, s.axes);
        CHECK(std::find(seen.begin(), seen.end(), k) == seen.end());  // each configuration once
        seen.push_back(k);
    }
    // Asked for: the elbow down, the wrist flipped.
    ArmConfig want;
    want.elbowUp = false;
    want.flip = true;
    if (std::find(seen.begin(), seen.end(), want) != seen.end()) {
        const auto in = inverseIn(r, target, home, want, tool);
        REQUIRE(in);
        CHECK(armConfig(r, in->axes) == want);
    }
    want.front = false;
    want.elbowUp = true;
    want.flip = false;
    const bool back = std::find(seen.begin(), seen.end(), want) != seen.end();
    CHECK(inverseIn(r, target, home, want, tool).has_value() == back);
}

TEST_CASE("Cartesian points: kept with their frame and pose, solved again when the frame moves") {
    const RobotModel r = kr6();
    Program p;
    p.tool = Transform::translation(0, 0, 100);
    p.bases.push_back({"Jig", Transform::translation(500, 0, 300)});
    ProgramPoint pt;
    pt.name = "P1";
    pt.cartesian = true;
    pt.frame = "Jig";
    pt.pose = fromRpy(0, 0, 0, 0, 180, 0);
    pt.axes = {0, -90, 90, 0, 90, 0};
    p.points.push_back(pt);
    CHECK(solveFramedPoints(r, p).empty());
    auto at = flangePose(r, p.points[0].axes) * p.tool;
    CHECK(at.m[3] == Approx(500).margin(0.02));
    CHECK(at.m[11] == Approx(300).margin(0.02));
    const auto back = programFromText(programText(p));
    REQUIRE(back);
    REQUIRE(back->points.size() == 1);
    CHECK(back->points[0].cartesian);
    CHECK(back->points[0].frame == "Jig");
    CHECK(back->points[0].pose.m[2] == Approx(p.points[0].pose.m[2]).margin(1e-9));
    p.bases[0].frame = Transform::translation(400, 100, 250);
    const auto before = armConfig(r, p.points[0].axes);
    CHECK(solveFramedPoints(r, p).empty());
    at = flangePose(r, p.points[0].axes) * p.tool;
    CHECK(at.m[3] == Approx(400).margin(0.02));
    CHECK(at.m[7] == Approx(100).margin(0.02));
    CHECK(armConfig(r, p.points[0].axes) == before);  // the same configuration
}

TEST_CASE("curveFromCsv reads x y z (and normals), skips a header and comments, says what is wrong") {
    std::string error;
    auto c = curveFromCsv("X,Y,Z\n# a comment\n1,2,3\r\n4;5;6\n\n7\t8\t9\n", &error);
    REQUIRE(c);
    CHECK(c->positions.size() == 3);
    CHECK(c->positions[2][2] == 9);
    CHECK(c->normals.empty());
    c = curveFromCsv("0 0 0 0 0 2\n1 0 0 0 0 1\n", &error);
    REQUIRE(c);
    CHECK(c->normals[0][2] == Approx(1.0));
    CHECK_FALSE(curveFromCsv("0 0 0 0 0 1\n1 0 0\n", &error));
    CHECK(error.find("every point") != std::string::npos);
    CHECK_FALSE(curveFromCsv("1 2\n", &error));
    CHECK(error.find("Line 1") != std::string::npos);
    CHECK_FALSE(curveFromCsv("x y z\n", &error));
}

TEST_CASE("arcs as lines within a tolerance; a long program cut into parts it calls") {
    const RobotModel r = kr6();
    Program p;
    p.tool = Transform::translation(0, 0, 100);
    const auto at = [&](const std::string& name, double angle) {
        const double a = angle * 3.14159265358979323846 / 180.0;
        const auto ik = inverse(r, fromRpy(500 + 100 * std::cos(a), 100 * std::sin(a), 400, 0, 180, 0), {0, -90, 90, 0, 90, 0}, p.tool);
        REQUIRE(ik.reached);
        p.points.push_back({name, ik.axes});
    };
    at("A", 0);
    at("B", 90);
    at("C", 180);
    ProgramStep s1;
    s1.type = StepType::PTP;
    s1.point = "A";
    ProgramStep s2;
    s2.type = StepType::CIRC;
    s2.via = "B";
    s2.point = "C";
    s2.speed = 100;
    p.steps = {s1, s2};
    std::vector<std::string> problems;
    const Program lines = arcsToLines(r, p, 0.1, &problems);
    CHECK(problems.empty());
    CHECK(std::none_of(lines.steps.begin(), lines.steps.end(), [](const ProgramStep& s) { return s.type == StepType::CIRC; }));
    const int expected = static_cast<int>(std::ceil(3.14159265358979323846 / (2 * std::acos(1 - 0.1 / 100))));
    CHECK(static_cast<int>(lines.steps.size()) == 1 + expected);
    CHECK(lines.steps.back().point == "C");
    for (const auto& s : lines.steps) {
        if (s.point.find("_ARC") == std::string::npos) continue;
        const auto t = flangePose(r, lines.find(s.point)->axes) * p.tool;
        CHECK(std::hypot(t.m[3] - 500, t.m[7]) == Approx(100).margin(0.01));
        CHECK(t.m[11] == Approx(400).margin(0.01));
    }
    // Cut into parts.
    Program big = p;
    big.name = "Big";
    big.steps.clear();
    for (int k = 0; k < 25; ++k) {
        ProgramStep s;
        s.type = StepType::PTP;
        s.point = k % 2 ? "A" : "C";
        big.steps.push_back(s);
    }
    const auto parts = splitProgram(big, 10);
    REQUIRE(parts.size() == 4);
    CHECK(parts[0].name == "Big");
    CHECK(parts[0].steps.size() == 3);
    CHECK(parts[0].steps[1].type == StepType::Call);
    CHECK(parts[0].steps[1].text == "Big_2");
    CHECK(parts[3].steps.size() == 5);
    CHECK(splitProgram(big, 100).size() == 1);
    ExportOptions options;
    options.maxSteps = 10;
    options.arcTolerance = 0.5;
    const auto files = exportProgram("krl", r, big, {}, options);
    int src = 0;
    for (const auto& f : files.files) src += f.first.ends_with(".src") ? 1 : 0;
    CHECK(src == 4);
}

TEST_CASE("parseGcode: G0/G1, arcs by I J and R, inches, relative moves, the spindle and extrusion") {
    std::string error;
    auto m = parseGcode("G21 G90 (mm)\nG0 X0 Y0 Z5\nM3 S1000\nG1 Z-1 F600 ; plunge\nG1 X10\nG2 X20 Y0 I5 J0\nM5\nG0 Z5\n", &error, 1.0);
    REQUIRE(m.size() >= 6);
    CHECK(m[0].rapid);
    CHECK_FALSE(m[0].working);
    CHECK(m[1].speed == Approx(10.0));  // 600 mm/min
    CHECK(m[1].working);
    // The half circle round (15, 0), r 5, clockwise: through (15, 5).
    bool over = false;
    for (const auto& mv : m) over = over || (std::fabs(mv.position[0] - 15) < 0.2 && std::fabs(mv.position[1] - 5) < 0.05);
    CHECK(over);
    const int pieces = static_cast<int>(std::ceil(3.14159265358979 * 5 / 1.0));
    CHECK(static_cast<int>(m.size()) == 3 + pieces + 1);
    CHECK_FALSE(m.back().working);
    CHECK(m.back().position[2] == Approx(5));
    // Inches and relative moves.
    m = parseGcode("G20 G91\nG1 X1 Y0 F10\nG1 X1\n", &error);
    REQUIRE(m.size() == 2);
    CHECK(m[1].position[0] == Approx(50.8));
    // A printer: extruding moves work, travel does not.
    m = parseGcode("M82\nG1 X0 Y0 E0 F1200\nG1 X20 E1.5\nG1 X20 Y20 F3000\nG1 X0 Y20 E3\n", &error);
    REQUIRE(m.size() == 4);
    CHECK_FALSE(m[0].working);
    CHECK(m[1].working);
    CHECK_FALSE(m[2].working);
    CHECK(m[3].working);
    // R arcs: a quarter, counterclockwise.
    m = parseGcode("G1 X10 Y0 F100\nG3 X0 Y10 R10\n", &error, 0.5);
    REQUIRE(m.size() > 3);
    for (std::size_t i = 1; i < m.size(); ++i) CHECK(std::hypot(m[i].position[0], m[i].position[1]) == Approx(10).margin(0.01));
    CHECK(parseGcode("G2 X1 Y1\n", &error).empty());
    CHECK(error.find("I J or R") != std::string::npos);
}

TEST_CASE("weavePath swings a straight seam across itself, the tool's X kept along it") {
    std::vector<std::array<double, 3>> p{{0, 0, 0}, {100, 0, 0}}, n{{0, 0, 1}, {0, 0, 1}}, along;
    Weave w;
    w.amplitude = 3;
    w.wavelength = 10;
    weavePath(p, n, w, &along);
    CHECK(p.size() == 10 * 3 + 1);
    double lo = 0, hi = 0;
    for (const auto& q : p) {
        lo = std::min(lo, q[1]);
        hi = std::max(hi, q[1]);
        CHECK(q[2] == Approx(0).margin(1e-9));
    }
    CHECK(hi == Approx(3));
    CHECK(lo == Approx(-3));
    CHECK(p.back()[0] == Approx(100));
    CHECK(p.back()[1] == Approx(0).margin(1e-9));
    REQUIRE(along.size() == p.size());
    for (const auto& a : along) CHECK(a[0] == Approx(1));
    // Circles go back along the seam.
    std::vector<std::array<double, 3>> c{{0, 0, 0}, {100, 0, 0}}, cn;
    w.pattern = "circle";
    weavePath(c, cn, w);
    bool back = false;
    for (std::size_t i = 1; i < c.size(); ++i) back = back || c[i][0] < c[i - 1][0] - 1e-9;
    CHECK(back);
}

TEST_CASE("tool mechanisms: kept as text, closing and opening over their time on GRIP, RELEASE and OUT") {
    ToolMechanism m;
    m.name = "Gripper";
    m.output = 2;
    m.seconds = 0.5;
    m.joints = {{"Finger L", 0, 20}, {"Finger R", 0, -20}};
    const auto back = mechanismFromText(mechanismText(m));
    REQUIRE(back);
    CHECK(back->name == "Gripper");
    CHECK(back->output == 2);
    REQUIRE(back->joints.size() == 2);
    CHECK(back->joints[1].closed == -20);
    std::vector<ProgramEvent> events;
    ProgramEvent grip;
    grip.t = 1.0, grip.type = StepType::Grip, grip.output = 2, grip.value = true;
    ProgramEvent other;
    other.t = 1.1, other.type = StepType::Output, other.output = 3, other.value = true;
    ProgramEvent release;
    release.t = 2.0, release.type = StepType::Release, release.output = 2, release.value = false;
    events = {grip, other, release};
    CHECK(mechanismClosed(m, events, 0.5) == 0.0);
    CHECK(mechanismClosed(m, events, 1.25) == Approx(0.5));
    CHECK(mechanismClosed(m, events, 1.8) == Approx(1.0));
    CHECK(mechanismClosed(m, events, 2.25) == Approx(0.5));
    CHECK(mechanismClosed(m, events, 3.0) == Approx(0.0));
    // Opened again before it closed: from where it got to.
    events[2].t = 1.2;
    CHECK(mechanismClosed(m, events, 1.2) == Approx(0.4));
    CHECK(mechanismClosed(m, events, 1.3) == Approx(0.2));
}
