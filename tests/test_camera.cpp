#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>

#include "ctrl3d/core/RobotProgram.h"
#include "ctrl3d/io/RobotFiles.h"
#include "ctrl3d/view/SimCamera.h"

using namespace ctrl3d;
using Catch::Approx;

namespace {

// A box mesh, its own part.
void addBox(geom::Mesh& mesh, std::vector<geom::AssemblyPart>& parts, core::ComponentId id, std::array<double, 3> lo, std::array<double, 3> hi) {
    geom::AssemblyPart part;
    part.component = id;
    part.firstVertex = mesh.positions.size() / 3;
    part.firstTriangle = mesh.indices.size() / 3;
    for (int k = 0; k < 8; ++k) {
        mesh.positions.push_back(static_cast<float>(k & 1 ? hi[0] : lo[0]));
        mesh.positions.push_back(static_cast<float>(k & 2 ? hi[1] : lo[1]));
        mesh.positions.push_back(static_cast<float>(k & 4 ? hi[2] : lo[2]));
    }
    const int faces[12][3] = {{0, 2, 1}, {1, 2, 3}, {4, 5, 6}, {5, 7, 6}, {0, 1, 4}, {1, 5, 4}, {2, 6, 3}, {3, 6, 7}, {0, 4, 2}, {2, 4, 6}, {1, 3, 5}, {3, 7, 5}};
    for (const auto& f : faces) {
        for (int k : f) mesh.indices.push_back(static_cast<std::uint32_t>(part.firstVertex + static_cast<std::size_t>(k)));
        mesh.triangleFace.push_back(0);
    }
    part.vertices = 8;
    part.triangles = 12;
    parts.push_back(part);
}

}  // namespace

TEST_CASE("a simulated camera: perspective picture, depth, the world point at a pixel, the parts it sees") {
    geom::Mesh mesh;
    std::vector<geom::AssemblyPart> parts;
    addBox(mesh, parts, 1, {-500, -20, -500}, {500, 0, 500});  // a floor, its top at 0
    addBox(mesh, parts, 2, {100, 0, -50}, {200, 100, 50});     // a block on it, its top at 100
    view::CameraView v;
    v.eye = {0, 1000, 0};
    v.target = {0, 0, 0};
    v.up = {0, 0, -1};
    v.fieldOfView = 60;
    v.width = 200;
    v.height = 160;
    const auto img = view::renderCamera(mesh, parts, v, {0, 0xFFFF0000});
    REQUIRE(img.width == 200);
    // Straight down the axis: the floor 1000 mm away.
    CHECK(img.depth[80 * 200 + 100] == Approx(1000).margin(0.5));
    const auto p = img.pointAt(100, 80);
    REQUIRE(p);
    CHECK((*p)[1] == Approx(0).margin(0.5));
    // The block: its top 900 mm away, and red.
    // Where its middle (150, 100, 0) falls: x right (the camera's right is +X here), at f = 80 / tan 30.
    const double focal = 80.0 / std::tan(30.0 * 3.14159265358979323846 / 180.0);
    const int bx = static_cast<int>(100 + focal * 150.0 / 900.0);
    CHECK(img.depth[80 * 200 + static_cast<std::size_t>(bx)] == Approx(900).margin(0.5));
    CHECK((img.color[80 * 200 + static_cast<std::size_t>(bx)] & 0x00FF0000u) > 0x00800000u);
    CHECK(img.part[80 * 200 + static_cast<std::size_t>(bx)] == 1);
    const auto q = img.pointAt(bx, 80);
    REQUIRE(q);
    CHECK((*q)[0] == Approx(150).margin(4));
    CHECK((*q)[1] == Approx(100).margin(0.5));
    const auto seen = view::seenParts(img, parts.size());
    REQUIRE(seen.size() == 2);
    const auto& block = seen[0].part == 1 ? seen[0] : seen[1];
    CHECK(block.centre[0] == Approx(150).margin(5));
    CHECK(block.high[1] == Approx(100).margin(0.5));
    CHECK(block.low[0] >= 99);
    // Out of its range: nothing.
    view::CameraView shortSight = v;
    shortSight.farthest = 800;
    const auto blind = view::renderCamera(mesh, parts, shortSight);
    CHECK(blind.part[80 * 200 + 100] == -1);
    // A camera in the floor's plane, behind it: clipped, not torn.
    view::CameraView inside = v;
    inside.eye = {0, 50, 0};
    inside.target = {300, 50, 0};
    inside.up = {0, 1, 0};
    const auto in = view::renderCamera(mesh, parts, inside);
    CHECK(in.depth[80 * 200 + 100] == Approx(100).margin(1));  // the block's side, 100 mm ahead
    // Depth as 16 bits and a point cloud.
    const auto d16 = view::depthImage16(img);
    CHECK(d16[80 * 200 + 100] == 1000);
    const std::string ply = view::pointCloudPly(img, 4);
    CHECK(ply.rfind("ply\nformat ascii 1.0", 0) == 0);
    int expected = 0;
    for (int y = 0; y < img.height; y += 4) {
        for (int x = 0; x < img.width; x += 4) expected += img.depth[static_cast<std::size_t>(y) * 200 + static_cast<std::size_t>(x)] > 0;
    }
    CHECK(expected > 1000);
    CHECK(ply.find("element vertex " + std::to_string(expected) + "\n") != std::string::npos);  // every 4th pixel both ways that sees something
}

TEST_CASE("a cell camera: kept as text, riding on its mount") {
    core::robot::CellCamera c;
    c.name = "Hand";
    c.position = {0, 500, 0};
    c.target = {0, 0, 0};
    c.mount = "flange";
    c.depth = true;
    c.fieldOfView = 400;  // made sensible
    const auto back = core::robot::cameraFromText(core::robot::cameraText(c));
    REQUIRE(back);
    CHECK(back->mount == "flange");
    CHECK(back->depth);
    CHECK(back->fieldOfView == 170);
    core::Component flange;
    flange.id = 1;
    flange.name = "flange";
    std::vector<core::Component> original{flange}, now{flange};
    now[0].placement = core::Transform::translation(100, 0, 0) * core::Transform::rotation(0, 1, 0, 3.14159265358979323846 / 2);
    const auto moved = io::cameraNow(*back, original, now);
    CHECK(moved.position[0] == Approx(100));
    CHECK(moved.position[1] == Approx(500));
    CHECK(moved.up[0] == Approx(-1).margin(1e-9));  // its up (0 0 -1) turned a quarter about Y
    c.mount.clear();
    CHECK(io::cameraNow(c, original, now).position[0] == 0);
}
