#include <catch2/catch_test_macros.hpp>

#include <cmath>

#include "ctrl3d/geom/Collision.h"
#include "ctrl3d/geom/CurveFollow.h"
#include "ctrl3d/geom/Gravity.h"
#include "ctrl3d/geom/Paint.h"
#include <catch2/catch_approx.hpp>
using Catch::Approx;

using namespace ctrl3d;
using namespace ctrl3d::core;

namespace {

// An assembly mesh of boxes, each its own component, as the builder lays it out.
struct Scene {
    geom::Mesh mesh;
    std::vector<geom::AssemblyPart> parts;
    std::vector<Component> components;

    // A box of the given size with its low corner at the component's origin.
    ComponentId add(double sx, double sy, double sz, const Transform& placement) {
        Component component;
        component.id = components.size() + 1;
        component.placement = placement;
        geom::AssemblyPart part;
        part.component = component.id;
        part.firstVertex = mesh.positions.size() / 3;
        part.firstTriangle = mesh.indices.size() / 3;
        for (int corner = 0; corner < 8; ++corner) {
            const std::array<double, 3> p = placement.apply(
                {(corner & 1) != 0 ? sx : 0.0, (corner & 2) != 0 ? sy : 0.0, (corner & 4) != 0 ? sz : 0.0});
            for (const double value : p) {
                mesh.positions.push_back(static_cast<float>(value));
            }
        }
        const int faces[12][3] = {{0, 2, 1}, {1, 2, 3}, {4, 5, 6}, {5, 7, 6}, {0, 1, 4}, {1, 5, 4},
                                  {2, 6, 3}, {3, 6, 7}, {0, 4, 2}, {2, 4, 6}, {1, 3, 5}, {3, 7, 5}};
        for (const auto& face : faces) {
            for (const int corner : face) {
                mesh.indices.push_back(static_cast<std::uint32_t>(part.firstVertex) + static_cast<std::uint32_t>(corner));
            }
            mesh.triangleFace.push_back(static_cast<std::uint32_t>(part.firstTriangle / 2));
        }
        part.vertices = 8;
        part.triangles = 12;
        parts.push_back(part);
        components.push_back(component);
        return component.id;
    }
};

}  // namespace

TEST_CASE("boxes that go into each other collide; boxes that touch or stand apart do not") {
    Scene scene;
    const ComponentId base = scene.add(100, 100, 10, Transform{});
    const ComponentId apart = scene.add(20, 20, 20, Transform::translation(200, 0, 0));
    const ComponentId onTop = scene.add(20, 20, 20, Transform::translation(40, 40, 10));  // stands on the base
    const ComponentId sunk = scene.add(20, 20, 20, Transform::translation(10, 10, 5));    // half in it
    geom::CollisionChecker checker;

    std::vector<geom::CollisionPair> pairs =
        checker.check(scene.mesh, scene.parts, scene.components, scene.components, {}, {});
    REQUIRE(pairs.size() == 1);
    CHECK(pairs[0] == geom::CollisionPair{base, sunk});

    // Asked about one component only, and with a pair set aside.
    CHECK(checker.check(scene.mesh, scene.parts, scene.components, scene.components, {apart}, {}).empty());
    CHECK(checker.check(scene.mesh, scene.parts, scene.components, scene.components, {sunk}, {{sunk, base}}).empty());

    // The same mesh, the components asked about somewhere else: the one that
    // stood apart is pushed into the one on top, turned a little on the way.
    std::vector<Component> now = scene.components;
    now[1].placement = Transform::translation(50, 45, 15) * Transform::rotation(0, 0, 1, 0.4);
    now[3].placement = Transform::translation(10, 10, 50);  // the sunk one is lifted out
    pairs = checker.check(scene.mesh, scene.parts, scene.components, now, {}, {});
    REQUIRE(pairs.size() == 1);
    CHECK(pairs[0] == geom::CollisionPair{apart, onTop});

    // A dent no deeper than the meshes may be off is not a collision.
    now = scene.components;
    now[3].placement = Transform::translation(10, 10, 50);
    now[2].placement = Transform::translation(40, 40, 9.9);
    CHECK(checker.check(scene.mesh, scene.parts, scene.components, now, {}, {}).empty());
    now[2].placement = Transform::translation(40, 40, 8.0);
    CHECK(checker.check(scene.mesh, scene.parts, scene.components, now, {}, {}).size() == 1);
}

TEST_CASE("a box wholly through a thin plate collides although no corner is inside the other") {
    Scene scene;
    const ComponentId plate = scene.add(100, 100, 2, Transform{});
    const ComponentId bar = scene.add(10, 10, 80, Transform::translation(45, 45, -40));
    geom::CollisionChecker checker;
    const std::vector<geom::CollisionPair> pairs =
        checker.check(scene.mesh, scene.parts, scene.components, scene.components, {bar}, {});
    REQUIRE(pairs.size() == 1);
    CHECK(pairs[0] == geom::CollisionPair{plate, bar});
}

TEST_CASE("a clearance counts components nearer than it as colliding: faces, edges and corners") {
    Scene scene;
    const ComponentId wall = scene.add(100, 100, 100, Transform{});
    const ComponentId block = scene.add(20, 20, 20, Transform::translation(105, 40, 40));  // 5 mm off a face
    geom::CollisionChecker checker;
    CHECK(checker.check(scene.mesh, scene.parts, scene.components, scene.components, {}, {}).empty());
    checker.setClearance(10);
    CHECK(checker.clearance() == 10);
    auto pairs = checker.check(scene.mesh, scene.parts, scene.components, scene.components, {}, {});
    REQUIRE(pairs.size() == 1);
    CHECK(pairs[0] == geom::CollisionPair{wall, block});
    checker.setClearance(4);
    CHECK(checker.check(scene.mesh, scene.parts, scene.components, scene.components, {}, {}).empty());
    // Corner to corner, 6 mm along each axis off: about 10.4 mm apart.
    std::vector<Component> now = scene.components;
    now[1].placement = Transform::translation(106, 106, 106);
    checker.setClearance(10);
    CHECK(checker.check(scene.mesh, scene.parts, scene.components, now, {}, {}).empty());
    checker.setClearance(11);
    CHECK(checker.check(scene.mesh, scene.parts, scene.components, now, {}, {}).size() == 1);
    // Edge past edge, crossed, 3 mm apart.
    now[1].placement = Transform::translation(103, 103, 40) * Transform::rotation(0, 0, 1, 0.3);
    checker.setClearance(2);
    CHECK(checker.check(scene.mesh, scene.parts, scene.components, now, {}, {}).empty());
    checker.setClearance(5);
    CHECK(checker.check(scene.mesh, scene.parts, scene.components, now, {}, {}).size() == 1);
}

TEST_CASE("gravity: a part let go falls straight down onto what is under it, or the floor") {
    Scene scene;
    const ComponentId table = scene.add(400, 100, 400, Transform::translation(0, 0, 0));           // its top at 100
    const ComponentId block = scene.add(100, 200, 100, Transform::translation(250, 0, 250));       // a taller block on it, top at 200
    const ComponentId part = scene.add(50, 50, 50, Transform::translation(20, 300, 20));           // over the table
    geom::AssemblyResult built;
    built.mesh = scene.mesh;
    built.parts = scene.parts;
    auto now = scene.components;
    CHECK(geom::fallDistance(built, scene.components, now, part) == Approx(200));  // 300 down to the table's top at 100
    // Half over the block: it stops on the block.
    now[2].placement = Transform::translation(230, 300, 230);
    CHECK(geom::fallDistance(built, scene.components, now, part) == Approx(100));
    // Beside everything: the floor.
    now[2].placement = Transform::translation(600, 300, 600);
    CHECK(geom::fallDistance(built, scene.components, now, part) == Approx(300));
    // Already on the table: stays.
    now[2].placement = Transform::translation(20, 100, 20);
    CHECK(geom::fallDistance(built, scene.components, now, part) == Approx(0).margin(1e-9));
    // A hidden block is not there to land on.
    now[2].placement = Transform::translation(270, 300, 270);
    CHECK(geom::fallDistance(built, scene.components, now, part) == Approx(100));
    now[1].hidden = true;
    CHECK(geom::fallDistance(built, scene.components, now, part) == Approx(200));
    // The table moved away under it: the moved table counts, not where it was.
    now[1].hidden = false;
    now[0].placement = Transform::translation(0, -50, 0);
    now[2].placement = Transform::translation(20, 300, 20);
    CHECK(geom::fallDistance(built, scene.components, now, part) == Approx(250));
    (void)table;
    (void)block;
}

TEST_CASE("edgeAt: the clicked edge, and the edges going on smoothly from it joined") {
    ctrl3d::geom::AssemblyResult built;
    // A line, then a quarter arc going on tangent from its end, then a line turning 90 degrees off the arc's end.
    std::vector<float> line{0, 0, 0, 100, 0, 0};
    std::vector<float> arc;
    for (int i = 0; i <= 18; ++i) {
        const double a = -1.5707963267948966 + 1.5707963267948966 * i / 18.0;
        arc.push_back(static_cast<float>(100 + 50 * std::cos(a)));
        arc.push_back(static_cast<float>(50 + 50 * std::sin(a)));
        arc.push_back(0.f);
    }
    std::vector<float> sharp{150, 50, 0, 150, 50, 80};  // up Z from the arc's end
    built.mesh.edges = {arc, sharp, line};
    const auto one = ctrl3d::geom::edgeAt(built, {50, 0.3, 0}, 1.0, false);
    REQUIRE(one.size() == 2);
    const auto chain = ctrl3d::geom::edgeAt(built, {50, 0.3, 0}, 1.0, true);
    double length = 0;
    for (std::size_t i = 1; i < chain.size(); ++i) {
        length += std::sqrt(std::pow(chain[i][0] - chain[i - 1][0], 2) + std::pow(chain[i][1] - chain[i - 1][1], 2) + std::pow(chain[i][2] - chain[i - 1][2], 2));
    }
    CHECK(length == Approx(100 + 3.14159265358979 * 50 / 2).epsilon(0.005));  // the line and the arc, not the sharp one
    CHECK(ctrl3d::geom::edgeAt(built, {50, 30, 0}, 1.0).empty());
}

TEST_CASE("holesOf: round closed edges of a size, the rim facing the given way") {
    ctrl3d::geom::AssemblyResult built;
    const auto circle = [](double cx, double y, double cz, double r) {
        std::vector<float> e;
        for (int i = 0; i <= 36; ++i) {
            const double a = 2 * 3.14159265358979323846 * i / 36;
            e.push_back(static_cast<float>(cx + r * std::cos(a)));
            e.push_back(static_cast<float>(y));
            e.push_back(static_cast<float>(cz + r * std::sin(a)));
        }
        return e;
    };
    built.mesh.edges = {circle(0, 10, 0, 4), circle(0, 0, 0, 4), circle(50, 10, 0, 4), circle(100, 10, 0, 20),
                        {0, 0, 0, 10, 0, 0, 10, 0, 10, 0, 0, 10, 0, 0, 0}};
    const auto all = ctrl3d::geom::holesOf(built, 5, 12);
    CHECK(all.size() == 3);
    const auto up = ctrl3d::geom::holesOf(built, 5, 12, std::array<double, 3>{0, 1, 0});
    REQUIRE(up.size() == 2);
    for (const auto& h : up) {
        CHECK(h.diameter == Approx(8).margin(0.01));
        CHECK(h.centre[1] == Approx(10).margin(0.01));
        CHECK(h.normal[1] == Approx(1).margin(0.01));
    }
}

TEST_CASE("paintSimulation: a gun passing over a plate lays a film thickest under its path") {
    ctrl3d::geom::AssemblyResult built;
    // A 200 x 100 plate in the XY plane facing +Z, one component.
    built.mesh.positions = {0, 0, 0, 200, 0, 0, 200, 100, 0, 0, 100, 0};
    built.mesh.indices = {0, 1, 2, 0, 2, 3};
    built.mesh.triangleFace = {0, 0};
    ctrl3d::geom::AssemblyPart part;
    part.component = 7;
    part.vertices = 4;
    part.triangles = 2;
    built.parts.push_back(part);
    // The gun 200 mm over the plate's middle line, pointing down, crossing it at 100 mm/s.
    std::vector<ctrl3d::core::Transform> gun;
    const double dt = 0.02;
    for (double x = -50; x <= 250; x += 100 * dt) {
        ctrl3d::core::Transform t;
        t.m[0] = 1, t.m[5] = -1, t.m[10] = -1;  // Z down
        t.m[3] = x, t.m[7] = 50, t.m[11] = 200;
        gun.push_back(t);
    }
    ctrl3d::geom::PaintGun g;
    const auto r = ctrl3d::geom::paintSimulation(built, {7}, gun, dt, g, 5.0, 5.0);
    REQUIRE(r.thickness.size() > 100);
    CHECK(r.totalArea == Approx(20000).epsilon(1e-6));
    CHECK(r.maximum > r.minimum);
    // The middle line gets more than the edges; nothing on a plate the gun is behind.
    double middle = 0, edge = 0;
    for (std::size_t i = 0; i < r.thickness.size(); ++i) {
        const double y = (r.mesh.positions[9 * i + 1] + r.mesh.positions[9 * i + 4] + r.mesh.positions[9 * i + 7]) / 3.0;
        const double x = (r.mesh.positions[9 * i] + r.mesh.positions[9 * i + 3] + r.mesh.positions[9 * i + 6]) / 3.0;
        if (x < 50 || x > 150) continue;
        if (std::fabs(y - 50) < 5) middle = std::max(middle, r.thickness[i]);
        if (y > 92) edge = std::max(edge, r.thickness[i]);
    }
    CHECK(middle > 1.5 * edge);
    // Straight on, 200 mm away, 100 mm/s: about rate x footprint / speed on the axis.
    CHECK(middle > 5.0);
    std::vector<ctrl3d::core::Transform> up = gun;
    for (auto& t : up) t.m[11] = -200;  // under the plate, still pointing down: nothing
    CHECK(ctrl3d::geom::paintSimulation(built, {7}, up, dt, g).maximum == 0.0);
}
