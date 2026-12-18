#include <catch2/catch_test_macros.hpp>

#include <cmath>

#include "ctrl3d/geom/Collision.h"
#include "ctrl3d/geom/Gravity.h"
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
