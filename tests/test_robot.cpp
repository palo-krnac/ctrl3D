#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <random>

#include "ctrl3d/core/Robot.h"
#include "ctrl3d/geom/MeshFile.h"
#include "ctrl3d/io/RobotFiles.h"

using namespace ctrl3d;
using namespace ctrl3d::core::robot;
using Catch::Approx;
using ctrl3d::core::Transform;

namespace {

std::string library() { return CTRL3D_TEST_ROBOTS; }

RobotModel kr6() {
    std::string error;
    const auto r = io::loadRobot(library() + "/kuka_kr6_r900_sixx", &error);
    INFO(error);
    REQUIRE(r);
    return *r;
}

}  // namespace

TEST_CASE("the robot library: every robot reads, six axes each (a delta four, its links twelve)") {
    const auto all = io::robotLibrary(library());
    CHECK(all.size() >= 70);
    for (const char* maker : {"Universal Robots", "Yaskawa", "Staubli", "Kawasaki"}) {
        INFO(maker);
        CHECK(std::count_if(all.begin(), all.end(), [&](const io::RobotEntry& e) { return e.maker == maker; }) >= 7);
    }
    int kuka = 0, abb = 0, fanuc = 0, deltas = 0;
    for (const auto& e : all) {
        kuka += e.maker == "KUKA", abb += e.maker == "ABB", fanuc += e.maker == "FANUC";
        std::string error;
        const auto r = io::loadRobot(library() + "/" + e.id, &error);
        INFO(e.id << " " << error);
        REQUIRE(r);
        if (r->delta) {
            CHECK(r->axes().size() == 4);
            CHECK(r->links.size() == 12);
            ++deltas;
        } else {
            CHECK(r->axes().size() == 6);
            CHECK(r->links.size() == r->joints.size() + 1);
        }
        CHECK(r->flangeLink >= 0);
        CHECK_FALSE(r->licence.empty());
        for (const auto& mesh : r->meshes) CHECK(std::filesystem::exists(library() + "/" + e.id + "/" + mesh));
    }
    CHECK(kuka >= 8);
    CHECK(abb >= 10);
    CHECK(fanuc >= 10);
    CHECK(deltas == 6);
}

TEST_CASE("a KUKA KR 6 R900's flange where its data sheet has it") {
    const RobotModel r = kr6();
    CHECK(r.joints[0].name == "A1");
    CHECK(r.joints[0].urdf == "joint_a1");
    // Its home: A2 -90, A3 90: the flange 25 + 420 + 80 mm ahead, 400 + 455 + 35 mm up.
    const Transform home = flangePose(r, {0, -90, 90, 0, 0, 0});
    CHECK(home.m[3] == Approx(525.0).margin(0.01));
    CHECK(home.m[7] == Approx(0.0).margin(0.01));
    CHECK(home.m[11] == Approx(890.0).margin(0.01));
    // A1 turns it about the vertical.
    const Transform turned = flangePose(r, {90, -90, 90, 0, 0, 0});
    CHECK(std::hypot(turned.m[3], turned.m[7]) == Approx(525.0).margin(0.01));
    CHECK(turned.m[11] == Approx(890.0).margin(0.01));
}

TEST_CASE("inverse kinematics finds the axes of a pose it can reach, near where it stands") {
    const RobotModel r = kr6();
    std::mt19937 random(7);
    std::uniform_real_distribution<double> spread(-1.0, 1.0);
    const auto main = r.axes();
    int reached = 0;
    for (int n = 0; n < 25; ++n) {
        std::vector<double> q(6);
        for (int k = 0; k < 6; ++k) {
            const auto& j = r.joints[static_cast<std::size_t>(main[k])];
            q[k] = 0.5 * (j.low + j.high) / 2.0 + 0.35 * (j.high - j.low) / 2.0 * spread(random);
        }
        const Transform target = flangePose(r, q);
        std::vector<double> seed = q;
        for (double& v : seed) v += 8.0 * spread(random);
        const auto ik = inverse(r, target, seed);
        if (!ik.reached) continue;
        ++reached;
        const Transform got = flangePose(r, ik.axes);
        for (int i = 0; i < 12; ++i) CHECK(got.m[i] == Approx(target.m[i]).margin(0.02));
    }
    CHECK(reached >= 23);
    // Too far: not reached, and said so.
    CHECK_FALSE(inverse(r, fromRpy(3000, 0, 0, 0, 0, 0), {0, -90, 90, 0, 0, 0}).reached);
    // A pose and its angles back.
    const auto t = fromRpy(10, 20, 30, 15, -25, 40);
    const auto rpy = toRpy(t);
    CHECK(rpy[0] == Approx(15));
    CHECK(rpy[1] == Approx(-25));
    CHECK(rpy[2] == Approx(40));
    // Stretched out the wrist lines up with the arm: near a singularity.
    CHECK(manipulability(r, {0, -90, 90, 0, 0, 0}) < manipulability(r, {0, -60, 100, 0, 40, 0}) + 1e-9);
}

TEST_CASE("a robot with a linkage: the passive joints follow their axis") {
    std::string error;
    const auto r = io::loadRobot(library() + "/abb_irb6640_185_280", &error);
    REQUIRE(r);
    CHECK(r->joints.size() == 8);
    const auto values = jointValues(*r, {0, 20, 0, 0, 0, 0});
    for (std::size_t i = 0; i < r->joints.size(); ++i) {
        if (r->joints[i].mimic >= 0) CHECK(values[i] == Approx(r->joints[i].mimicRatio * values[static_cast<std::size_t>(r->joints[i].mimic)]));
    }
}

TEST_CASE("a robot placed in an assembly: its meshes, joints and base, kept by name") {
    core::Document assembly(core::DocumentType::Assembly, "Cell");
    const auto folder = std::filesystem::temp_directory_path() / "ctrl3d_robot_place";
    std::filesystem::remove_all(folder);
    std::string error;
    const auto made = io::placeRobot(assembly, library() + "/kuka_kr6_r900_sixx", folder.string(), "R1", {1000, 0, 500}, 90, &error);
    INFO(error);
    REQUIRE(made);
    CHECK(made->components.size() == 7);
    CHECK(made->joints.size() == 6);
    CHECK(made->components[0].fixed);
    CHECK(std::filesystem::exists(folder / "kuka_kr6_r900_sixx" / "link_3.stl"));
    // Z up became Y up: the flange at home stands 890 mm above the floor.
    const RobotModel r = kr6();
    const auto world = made->placed.base * flangePose(r, {0, -90, 90, 0, 0, 0});
    CHECK(world.m[7] == Approx(890.0).margin(0.01));
    // Turned 90 degrees about the vertical: reaching out along -Z.
    CHECK(world.m[3] == Approx(1000.0).margin(0.01));
    CHECK(world.m[11] == Approx(500.0 - 525.0).margin(0.01));
    const auto back = io::placedRobotFromText(made->propertyValue);
    REQUIRE(back);
    CHECK(back->name == "R1");
    CHECK(back->joints == made->placed.joints);
    CHECK(back->links == made->placed.links);
    for (int i = 0; i < 12; ++i) CHECK(back->base.m[i] == Approx(made->placed.base.m[i]).margin(1e-9));
    // Its link meshes read, with their colours.
    const auto mesh = geom::readStl((folder / "kuka_kr6_r900_sixx" / "link_2.stl").string(), &error);
    CHECK(mesh.triangleCount() > 500);
    CHECK_FALSE(mesh.faceColor.empty());
    CHECK(mesh.faceColor[0] != 0u);
    std::error_code cleanup;
    std::filesystem::remove_all(folder, cleanup);  // a file still held open on Windows: left for the temp folder
}

TEST_CASE("a mesh simplified keeps its shape and colours") {
    // A sphere of radius 50 in two colours, finely split.
    geom::Mesh sphere;
    const int rings = 60, segments = 120;
    for (int i = 0; i <= rings; ++i) {
        for (int j = 0; j < segments; ++j) {
            const double t = 3.14159265358979323846 * i / rings, p = 2 * 3.14159265358979323846 * j / segments;
            sphere.positions.insert(sphere.positions.end(), {float(50 * std::sin(t) * std::cos(p)), float(50 * std::sin(t) * std::sin(p)), float(50 * std::cos(t))});
        }
    }
    for (int i = 0; i < rings; ++i) {
        for (int j = 0; j < segments; ++j) {
            const auto a = std::uint32_t(i * segments + j), b = std::uint32_t(i * segments + (j + 1) % segments);
            const auto c = a + segments, d = b + segments;
            for (const auto& tri : {std::array<std::uint32_t, 3>{a, c, b}, std::array<std::uint32_t, 3>{b, c, d}}) {
                sphere.indices.insert(sphere.indices.end(), tri.begin(), tri.end());
                sphere.triangleFace.push_back(i < rings / 2 ? 0 : 1);
            }
        }
    }
    sphere.faceColor = {0xFFFF6600u, 0xFF303030u};
    const auto path = (std::filesystem::temp_directory_path() / "ctrl3d_sphere.stl").string();
    REQUIRE(geom::writeColouredStl(sphere, path));
    const auto read = geom::readStl(path);
    REQUIRE(read.triangleCount() > 10000);
    const double volume = geom::meshVolume(read);
    const auto simple = geom::simplifyMesh(read, 1500);
    CHECK(simple.triangleCount() <= 1600);
    CHECK(simple.triangleCount() >= 1000);
    CHECK(geom::meshVolume(simple) == Approx(volume).epsilon(0.03));
    CHECK(simple.faceColor.size() == 2);
    // Every point still on the sphere.
    for (std::size_t k = 0; k + 2 < simple.positions.size(); k += 3) {
        CHECK(std::sqrt(simple.positions[k] * simple.positions[k] + simple.positions[k + 1] * simple.positions[k + 1] +
                        simple.positions[k + 2] * simple.positions[k + 2]) == Approx(50.0).margin(1.5));
    }
    CHECK_FALSE(simple.edges.empty());  // the colours' border
    std::filesystem::remove(path);
}
