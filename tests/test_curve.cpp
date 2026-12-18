#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>

#include "ctrl3d/core/RobotProgram.h"
#include "ctrl3d/geom/CurveFollow.h"
#include "ctrl3d/io/RobotFiles.h"

using namespace ctrl3d;
using Catch::Approx;

namespace {

// A closed box from lo to hi, its triangles facing out, into the mesh.
void addBox(geom::Mesh& m, std::array<float, 3> lo, std::array<float, 3> hi) {
    const auto base = static_cast<std::uint32_t>(m.positions.size() / 3);
    for (int i = 0; i < 8; ++i) {
        m.positions.push_back(i & 1 ? hi[0] : lo[0]);
        m.positions.push_back(i & 2 ? hi[1] : lo[1]);
        m.positions.push_back(i & 4 ? hi[2] : lo[2]);
    }
    const int faces[12][3] = {{0, 2, 1}, {1, 2, 3}, {4, 5, 6}, {5, 7, 6}, {0, 1, 4}, {1, 5, 4}, {2, 6, 3}, {3, 6, 7}, {0, 4, 2}, {2, 4, 6}, {1, 3, 5}, {3, 7, 5}};
    for (const auto& f : faces) {
        for (int k : f) m.indices.push_back(base + static_cast<std::uint32_t>(k));
        m.triangleFace.push_back(0);
    }
}

}  // namespace

TEST_CASE("the free side of a surface: a face's normal, a corner halved, touching faces left out") {
    geom::AssemblyResult built;
    addBox(built.mesh, {0, -100, -500}, {1000, 0, 500});  // a table, its top at y = 0
    addBox(built.mesh, {100, 0, -50}, {200, 20, 50});     // a plate on it
    const auto top = geom::surfaceNormal(built.mesh, {500, 0, 300});
    REQUIRE(top);
    CHECK((*top)[1] == Approx(1.0).margin(0.02));
    // The inside corner where the plate's side (x = 200) meets the table: between the two.
    const auto corner = geom::surfaceNormal(built.mesh, {200, 0, 0});
    REQUIRE(corner);
    CHECK((*corner)[0] == Approx(std::sqrt(0.5)).margin(0.03));
    CHECK((*corner)[1] == Approx(std::sqrt(0.5)).margin(0.03));
    CHECK((*corner)[2] == Approx(0.0).margin(0.03));
    // The plate's top edge, outside: between up and out.
    const auto edge = geom::surfaceNormal(built.mesh, {200, 20, 0});
    REQUIRE(edge);
    CHECK((*edge)[0] == Approx(std::sqrt(0.5)).margin(0.03));
    CHECK((*edge)[1] == Approx(std::sqrt(0.5)).margin(0.03));
    CHECK_FALSE(geom::surfaceNormal(built.mesh, {500, 50, 300}));
}

TEST_CASE("a path through picked points: along an edge where two lie on it, spaced, with normals") {
    geom::AssemblyResult built;
    addBox(built.mesh, {-500, -100, -500}, {500, 0, 500});
    // A round edge on the top: a circle of radius 100 about the origin, as a polyline.
    std::vector<float> circle;
    for (int i = 0; i <= 72; ++i) {
        const double a = 2 * 3.14159265358979323846 * i / 72;
        circle.push_back(static_cast<float>(100 * std::cos(a)));
        circle.push_back(0.0f);
        circle.push_back(static_cast<float>(100 * std::sin(a)));
    }
    built.mesh.edges.push_back(circle);
    geom::CurveOptions options;
    options.spacing = 10;
    // A quarter of the circle, from (100, 0, 0) to (0, 0, 100): along the edge, not straight.
    const auto path = geom::followCurve(built, {{100, 0, 0}, {0, 0, 100}}, options);
    REQUIRE(path.size() > 10);
    for (const auto& p : path) {
        CHECK(std::hypot(p.position[0], p.position[2]) == Approx(100.0).margin(0.2));
        CHECK(p.normal[1] == Approx(1.0).margin(0.02));
    }
    double length = 0;
    for (std::size_t i = 1; i < path.size(); ++i) {
        length += std::hypot(path[i].position[0] - path[i - 1].position[0], path[i].position[2] - path[i - 1].position[2]);
    }
    CHECK(length == Approx(3.14159265358979323846 * 50).epsilon(0.01));
    // Not along edges: straight.
    options.alongEdges = false;
    const auto straight = geom::followCurve(built, {{100, 0, 0}, {0, 0, 100}}, options);
    CHECK(std::hypot(straight[straight.size() / 2].position[0], straight[straight.size() / 2].position[2]) < 80.0);
}

TEST_CASE("a path added to a robot program: the tool square to the surface, approach and retract, the wrist kept from a singularity") {
    std::string error;
    const auto robot = io::loadRobot(std::string(CTRL3D_TEST_ROBOTS) + "/kuka_kr6_r900_sixx", &error);
    REQUIRE(robot);
    core::robot::Program program;
    program.tool = core::Transform::translation(0, 0, 120);
    std::vector<std::array<double, 3>> positions, normals;
    for (int i = 0; i <= 10; ++i) {
        positions.push_back({500.0, -100.0 + 20.0 * i, 200.0});
        normals.push_back({0, 0, 1});
    }
    core::robot::CurveSettings settings;
    settings.speed = 80;
    const auto added = core::robot::addCurve(*robot, program, positions, normals, {0, -90, 90, 0, 0, 0}, settings);
    INFO((added.problems.empty() ? std::string() : added.problems.front()));
    REQUIRE(added.problems.empty());
    CHECK(added.points == 13);
    CHECK(added.steps == 13);
    CHECK(program.steps.front().type == core::robot::StepType::PTP);
    CHECK(added.manipulability > 0.01);
    // Each path point: the tool there, pointing down.
    for (int i = 1; i <= 11; ++i) {
        const auto* p = program.find("C1_" + std::to_string(i));
        REQUIRE(p);
        const auto t = core::robot::flangePose(*robot, p->axes) * program.tool;
        CHECK(t.m[3] == Approx(500.0).margin(0.05));
        CHECK(t.m[7] == Approx(-100.0 + 20.0 * (i - 1)).margin(0.05));
        CHECK(t.m[11] == Approx(200.0).margin(0.05));
        CHECK(t.m[10] == Approx(-1.0).margin(1e-3));
    }
    const auto up = core::robot::flangePose(*robot, program.find("C1_UP")->axes) * program.tool;
    CHECK(up.m[11] == Approx(250.0).margin(0.05));
    const auto run = core::robot::runProgram(*robot, program, {0, -90, 90, 0, 0, 0});
    CHECK(run.ok);
    CHECK(core::robot::nextCurvePrefix(program) == "C2_");
}
