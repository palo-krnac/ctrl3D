#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>

#include "ctrl3d/core/Sketch.h"

using namespace ctrl3d::core;
using Catch::Approx;

namespace {

// A rectangle with one corner at (x0, y0), as the rectangle tool draws it:
// four lines, horizontal and vertical constraints. Lines: bottom, right, top, left.
Sketch rectangle(double x0, double y0, double x1, double y1) {
    Sketch sketch;
    sketch.lines = {{{x0, y0}, {x1, y0}}, {{x1, y0}, {x1, y1}}, {{x1, y1}, {x0, y1}}, {{x0, y1}, {x0, y0}}};
    for (int i = 0; i < 4; ++i) {
        SketchConstraint constraint;
        constraint.type = i % 2 == 0 ? ConstraintType::Horizontal : ConstraintType::Vertical;
        constraint.entity = i;
        sketch.constraints.push_back(constraint);
    }
    return sketch;
}

SketchConstraint dimension(ConstraintType type, int entity, double value) {
    SketchConstraint constraint;
    constraint.type = type;
    constraint.entity = entity;
    constraint.value = value;
    return constraint;
}

}  // namespace

TEST_CASE("a sketch without constraints is left alone") {
    Sketch sketch;
    sketch.lines.push_back({{0, 0}, {10, 3}});
    REQUIRE(solve(sketch));
    CHECK(sketch.lines[0].b.x == 10.0);
    CHECK(sketch.lines[0].b.y == 3.0);
}

TEST_CASE("dimensions resize a rectangle and keep it a rectangle") {
    Sketch sketch = rectangle(0, 0, 100, 60);
    sketch.constraints.push_back(dimension(ConstraintType::Length, 0, 150.0));  // width
    sketch.constraints.push_back(dimension(ConstraintType::Length, 3, 80.0));   // height
    REQUIRE(solve(sketch));

    // The corner on the origin stays there.
    CHECK(sketch.lines[0].a.x == Approx(0.0).margin(1e-6));
    CHECK(sketch.lines[0].a.y == Approx(0.0).margin(1e-6));
    CHECK(sketch.lines[0].b.x == Approx(150.0));
    CHECK(sketch.lines[0].b.y == Approx(0.0).margin(1e-6));
    CHECK(sketch.lines[2].a.x == Approx(150.0));
    CHECK(sketch.lines[2].a.y == Approx(80.0));
    CHECK(sketch.lines[2].b.x == Approx(0.0).margin(1e-6));
    CHECK(sketch.lines[2].b.y == Approx(80.0));

    // Still closed: every line starts where the previous one ends.
    for (std::size_t i = 0; i < 4; ++i) {
        const SketchLine& line = sketch.lines[i];
        const SketchLine& next = sketch.lines[(i + 1) % 4];
        CHECK(std::hypot(line.b.x - next.a.x, line.b.y - next.a.y) < 1e-6);
    }
    REQUIRE(findProfiles(sketch).size() == 1);
    CHECK(area(findProfiles(sketch)[0].outer) == Approx(150.0 * 80.0));
}

TEST_CASE("a rectangle away from the origin moves as little as possible") {
    Sketch sketch = rectangle(20, 10, 60, 40);
    sketch.constraints.push_back(dimension(ConstraintType::Length, 0, 50.0));
    REQUIRE(solve(sketch));
    CHECK(measure(sketch, sketch.constraints.back()) == Approx(50.0));
    // Height is untouched, sides are still vertical and horizontal.
    CHECK(std::abs(sketch.lines[1].b.y - sketch.lines[1].a.y) == Approx(30.0));
    CHECK(sketch.lines[1].a.x == Approx(sketch.lines[1].b.x));
    CHECK(sketch.lines[0].a.y == Approx(sketch.lines[0].b.y));
}

TEST_CASE("a diameter dimension sets the circle size") {
    Sketch sketch;
    sketch.circles.push_back({{30, 20}, 7.3});
    sketch.constraints.push_back(dimension(ConstraintType::Diameter, 0, 40.0));
    REQUIRE(solve(sketch));
    CHECK(sketch.circles[0].radius == Approx(20.0));
    CHECK(sketch.circles[0].center.x == Approx(30.0));
    CHECK(sketch.circles[0].center.y == Approx(20.0));
}

TEST_CASE("distance dimensions place a hole from the origin") {
    Sketch sketch = rectangle(0, 0, 100, 60);
    sketch.circles.push_back({{47.2, 31.8}, 10});

    SketchConstraint dx = dimension(ConstraintType::DistanceX, -1, 25.0);
    dx.a = {PointKind::Origin, -1};
    dx.b = {PointKind::CircleCenter, 0};
    SketchConstraint dy = dimension(ConstraintType::DistanceY, -1, 15.0);
    dy.a = {PointKind::Origin, -1};
    dy.b = {PointKind::CircleCenter, 0};
    sketch.constraints.push_back(dx);
    sketch.constraints.push_back(dy);

    REQUIRE(solve(sketch));
    CHECK(sketch.circles[0].center.x == Approx(25.0));
    CHECK(sketch.circles[0].center.y == Approx(15.0));
    CHECK(sketch.circles[0].radius == Approx(10.0));
    CHECK(sketch.lines[0].b.x == Approx(100.0));  // the rectangle did not move
}

TEST_CASE("a distance keeps the point on the side it started on") {
    Sketch sketch;
    sketch.circles.push_back({{-40, 5}, 3});
    SketchConstraint dx = dimension(ConstraintType::DistanceX, -1, 10.0);
    dx.a = {PointKind::Origin, -1};
    dx.b = {PointKind::CircleCenter, 0};
    sketch.constraints.push_back(dx);
    REQUIRE(solve(sketch));
    CHECK(sketch.circles[0].center.x == Approx(-10.0));
}

TEST_CASE("the same dimension twice is fine, contradicting dimensions are rejected") {
    Sketch sketch = rectangle(0, 0, 100, 60);
    sketch.constraints.push_back(dimension(ConstraintType::Length, 0, 120.0));
    sketch.constraints.push_back(dimension(ConstraintType::Length, 2, 120.0));  // opposite side
    REQUIRE(solve(sketch));
    CHECK(sketch.lines[0].b.x == Approx(120.0));

    Sketch conflict = rectangle(0, 0, 100, 60);
    conflict.constraints.push_back(dimension(ConstraintType::Length, 0, 120.0));
    conflict.constraints.push_back(dimension(ConstraintType::Length, 2, 90.0));
    const Sketch before = conflict;
    CHECK_FALSE(solve(conflict));
    CHECK(conflict.lines[0].b.x == before.lines[0].b.x);  // untouched

    Sketch negative = rectangle(0, 0, 100, 60);
    negative.constraints.push_back(dimension(ConstraintType::Length, 0, -5.0));
    CHECK_FALSE(solve(negative));
}

TEST_CASE("removing an entity drops its constraints and renumbers the rest") {
    Sketch sketch = rectangle(0, 0, 100, 60);
    sketch.circles.push_back({{20, 20}, 5});
    sketch.circles.push_back({{70, 30}, 8});
    sketch.constraints.push_back(dimension(ConstraintType::Length, 0, 100.0));
    sketch.constraints.push_back(dimension(ConstraintType::Length, 3, 60.0));
    sketch.constraints.push_back(dimension(ConstraintType::Diameter, 1, 16.0));
    SketchConstraint dx = dimension(ConstraintType::DistanceX, -1, 70.0);
    dx.a = {PointKind::LineStart, 3};
    dx.b = {PointKind::CircleCenter, 1};
    sketch.constraints.push_back(dx);

    removeCircle(sketch, 0);
    REQUIRE(sketch.circles.size() == 1);
    // The diameter and the distance now point at circle 0.
    CHECK(sketch.constraints[6].entity == 0);
    CHECK(sketch.constraints[7].b.index == 0);
    CHECK(sketch.constraints.size() == 8);

    removeLine(sketch, 0);  // bottom line: its horizontal constraint and length go
    REQUIRE(sketch.lines.size() == 3);
    CHECK(sketch.constraints.size() == 6);
    CHECK(sketch.constraints[0].type == ConstraintType::Vertical);
    CHECK(sketch.constraints[0].entity == 0);   // was line 1
    CHECK(sketch.constraints[3].entity == 2);   // length of the left line, was line 3
    CHECK(sketch.constraints[5].a.index == 2);  // distance start, was line 3

    removeConstraint(sketch, 5);
    CHECK(sketch.constraints.size() == 5);
    removeLine(sketch, 42);  // ignored
    CHECK(sketch.lines.size() == 3);
}
