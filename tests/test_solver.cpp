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

namespace {

SketchConstraint relation(ConstraintType type, int first, int second) {
    SketchConstraint constraint;
    constraint.type = type;
    constraint.entity = first;
    constraint.entity2 = second;
    return constraint;
}

double lengthOf(const SketchLine& line) {
    return std::hypot(line.b.x - line.a.x, line.b.y - line.a.y);
}

double crossOf(const SketchLine& u, const SketchLine& v) {
    return (u.b.x - u.a.x) * (v.b.y - v.a.y) - (u.b.y - u.a.y) * (v.b.x - v.a.x);
}

double dotOf(const SketchLine& u, const SketchLine& v) {
    return (u.b.x - u.a.x) * (v.b.x - v.a.x) + (u.b.y - u.a.y) * (v.b.y - v.a.y);
}

}  // namespace

TEST_CASE("parallel, perpendicular and equal relations between lines") {
    Sketch sketch;
    sketch.lines = {{{10, 10}, {60, 14}}, {{12, 40}, {55, 30}}, {{80, 5}, {84, 50}}};
    sketch.constraints.push_back(relation(ConstraintType::Parallel, 0, 1));
    sketch.constraints.push_back(relation(ConstraintType::Perpendicular, 0, 2));
    sketch.constraints.push_back(relation(ConstraintType::Equal, 0, 1));
    REQUIRE(solve(sketch));
    CHECK(crossOf(sketch.lines[0], sketch.lines[1]) == Approx(0.0).margin(1e-4));
    CHECK(dotOf(sketch.lines[0], sketch.lines[2]) == Approx(0.0).margin(1e-4));
    CHECK(lengthOf(sketch.lines[0]) == Approx(lengthOf(sketch.lines[1])).margin(1e-5));
    // The second line still points the same way as the first.
    CHECK(dotOf(sketch.lines[0], sketch.lines[1]) > 0.0);
}

TEST_CASE("concentric and equal radius relations between circles") {
    Sketch sketch;
    sketch.circles = {{{20, 20}, 10}, {{24, 17}, 4}, {{60, 20}, 7}};
    sketch.constraints.push_back(relation(ConstraintType::Concentric, 0, 1));
    sketch.constraints.push_back(relation(ConstraintType::EqualRadius, 0, 2));
    REQUIRE(solve(sketch));
    CHECK(sketch.circles[0].center.x == Approx(sketch.circles[1].center.x).margin(1e-6));
    CHECK(sketch.circles[0].center.y == Approx(sketch.circles[1].center.y).margin(1e-6));
    CHECK(sketch.circles[0].radius == Approx(sketch.circles[2].radius).margin(1e-6));
    CHECK(sketch.circles[1].radius == Approx(4.0));
}

TEST_CASE("a line becomes tangent to a circle") {
    Sketch sketch;
    sketch.lines = {{{-30, 14}, {40, 16}}};
    sketch.circles = {{{5, 2}, 10}};
    sketch.constraints.push_back(relation(ConstraintType::Tangent, 0, 0));
    REQUIRE(solve(sketch));
    const SketchLine& line = sketch.lines[0];
    const Point2& centre = sketch.circles[0].center;
    const double distance =
        std::abs((line.b.x - line.a.x) * (centre.y - line.a.y) -
                 (line.b.y - line.a.y) * (centre.x - line.a.x)) / lengthOf(line);
    CHECK(distance == Approx(sketch.circles[0].radius).margin(1e-5));
}

TEST_CASE("coincident points are brought together and then stay together") {
    Sketch sketch;
    sketch.lines = {{{10, 10}, {50, 12}}, {{53, 9}, {70, 40}}};
    SketchConstraint join;
    join.type = ConstraintType::Coincident;
    join.a = {PointKind::LineEnd, 0};
    join.b = {PointKind::LineStart, 1};
    sketch.constraints.push_back(join);
    REQUIRE(solve(sketch));
    CHECK(sketch.lines[0].b.x == Approx(sketch.lines[1].a.x).margin(1e-6));
    CHECK(sketch.lines[0].b.y == Approx(sketch.lines[1].a.y).margin(1e-6));
    REQUIRE(solve(sketch));  // the now redundant constraint does no harm
}

TEST_CASE("dragging a rectangle corner follows the cursor and keeps the shape") {
    Sketch sketch = rectangle(10, 10, 60, 40);
    REQUIRE(dragPoint(sketch, {PointKind::LineEnd, 1}, {75.0, 52.0}));  // top right corner
    CHECK(sketch.lines[1].b.x == Approx(75.0).margin(1e-3));
    CHECK(sketch.lines[1].b.y == Approx(52.0).margin(1e-3));
    // Still a rectangle with the opposite corner in place.
    CHECK(sketch.lines[0].a.x == Approx(10.0).margin(1e-3));
    CHECK(sketch.lines[0].a.y == Approx(10.0).margin(1e-3));
    CHECK(sketch.lines[0].b.y == Approx(sketch.lines[0].a.y).margin(1e-6));
    CHECK(sketch.lines[2].a.x == Approx(75.0).margin(1e-3));
    CHECK(sketch.lines[3].a.x == Approx(sketch.lines[3].b.x).margin(1e-6));
}

TEST_CASE("a dimension holds while a point is dragged") {
    Sketch sketch = rectangle(10, 10, 60, 40);
    sketch.constraints.push_back(dimension(ConstraintType::Length, 0, 50.0));
    REQUIRE(dragPoint(sketch, {PointKind::LineEnd, 1}, {90.0, 55.0}));
    CHECK(lengthOf(sketch.lines[0]) == Approx(50.0).margin(1e-5));
    CHECK(sketch.lines[1].b.y == Approx(55.0).margin(1e-3));
}

TEST_CASE("dragging a line moves it, dragging a circle changes its radius") {
    Sketch sketch = rectangle(10, 10, 60, 40);
    REQUIRE(dragLine(sketch, 1, {15.0, 0.0}));  // right side
    CHECK(sketch.lines[1].a.x == Approx(75.0).margin(1e-3));
    CHECK(sketch.lines[0].b.x == Approx(75.0).margin(1e-3));
    CHECK(sketch.lines[3].a.x == Approx(10.0).margin(1e-3));

    Sketch circles;
    circles.circles = {{{0, 0}, 10}, {{40, 0}, 5}};
    circles.constraints.push_back(relation(ConstraintType::EqualRadius, 0, 1));
    REQUIRE(dragCircle(circles, 0, 8.0));
    CHECK(circles.circles[0].radius == Approx(8.0).margin(1e-3));
    CHECK(circles.circles[1].radius == Approx(8.0).margin(1e-3));

    Sketch fixed;
    fixed.circles = {{{0, 0}, 10}};
    fixed.constraints.push_back(dimension(ConstraintType::Diameter, 0, 20.0));
    REQUIRE(dragCircle(fixed, 0, 14.0));
    CHECK(fixed.circles[0].radius == Approx(10.0).margin(1e-5));  // the dimension wins
}

TEST_CASE("points on the origin cannot be dragged") {
    Sketch sketch;
    sketch.lines = {{{0, 0}, {30, 0}}};
    CHECK_FALSE(dragPoint(sketch, {PointKind::LineStart, 0}, {5.0, 5.0}));
    CHECK(sketch.lines[0].a.x == 0.0);
}

TEST_CASE("removing an entity drops and renumbers relations") {
    Sketch sketch;
    sketch.lines = {{{0, 5}, {10, 5}}, {{0, 10}, {10, 11}}, {{0, 20}, {10, 22}}};
    sketch.circles = {{{5, 5}, 2}, {{20, 5}, 3}};
    sketch.constraints.push_back(relation(ConstraintType::Parallel, 0, 1));
    sketch.constraints.push_back(relation(ConstraintType::Parallel, 1, 2));
    sketch.constraints.push_back(relation(ConstraintType::Tangent, 2, 1));
    removeLine(sketch, 0);
    REQUIRE(sketch.constraints.size() == 2);
    CHECK(sketch.constraints[0].entity == 0);
    CHECK(sketch.constraints[0].entity2 == 1);
    CHECK(sketch.constraints[1].entity == 1);
    CHECK(sketch.constraints[1].entity2 == 1);  // a circle index, untouched
    removeCircle(sketch, 0);
    CHECK(sketch.constraints[1].entity2 == 0);
}

TEST_CASE("a slot made of two lines and two arcs is one profile") {
    Sketch sketch;
    // Bottom line left to right, right arc up, top line right to left, left arc down.
    sketch.lines = {{{0, -5}, {20, -5}}, {{20, 5}, {0, 5}}};
    sketch.arcs = {{{20, 0}, {20, -5}, {20, 5}}, {{0, 0}, {0, 5}, {0, -5}}};
    const std::vector<Profile> profiles = findProfiles(sketch);
    REQUIRE(profiles.size() == 1);
    const double expected = 20.0 * 10.0 + 3.14159265358979 * 25.0;
    CHECK(area(profiles[0].outer) == Approx(expected).margin(1e-6));
    REQUIRE(profiles[0].outer.edges.size() == 4);
    // The outer boundary runs counter-clockwise, and so do both arcs.
    for (const LoopEdge& edge : profiles[0].outer.edges) {
        CHECK((!edge.isArc || edge.counterClockwise));
    }

    // A circle inside the slot becomes its hole; the slot inside a big circle is a hole itself.
    sketch.circles = {{{10, 0}, 2}};
    REQUIRE(findProfiles(sketch).size() == 1);
    CHECK(findProfiles(sketch)[0].holes.size() == 1);
    sketch.circles = {{{10, 0}, 60}};
    const std::vector<Profile> nested = findProfiles(sketch);
    REQUIRE(nested.size() == 1);
    REQUIRE(nested[0].holes.size() == 1);
    for (const LoopEdge& edge : nested[0].holes[0].edges) {
        CHECK((!edge.isArc || !edge.counterClockwise));  // holes run clockwise
    }
    CHECK(area(nested[0].holes[0]) == Approx(expected).margin(1e-6));
}

TEST_CASE("a line and an arc close a half disc") {
    Sketch sketch;
    sketch.lines = {{{-10, 0}, {10, 0}}};
    sketch.arcs = {{{0, 0}, {10, 0}, {-10, 0}}};
    const std::vector<Profile> profiles = findProfiles(sketch);
    REQUIRE(profiles.size() == 1);
    CHECK(area(profiles[0].outer) == Approx(3.14159265358979 * 50.0).margin(1e-6));
}

TEST_CASE("an arc keeps its ends on one circle and obeys a radius dimension") {
    Sketch sketch;
    sketch.arcs = {{{10, 10}, {20, 10}, {10, 21}}};  // ends at slightly different distances
    REQUIRE(solve(sketch));
    const SketchArc& arc = sketch.arcs[0];
    CHECK(std::hypot(arc.a.x - arc.center.x, arc.a.y - arc.center.y) ==
          Approx(std::hypot(arc.b.x - arc.center.x, arc.b.y - arc.center.y)).margin(1e-6));

    sketch.constraints.push_back(dimension(ConstraintType::Radius, 0, 15.0));
    REQUIRE(solve(sketch));
    CHECK(radiusOf(sketch.arcs[0]) == Approx(15.0).margin(1e-6));
    CHECK(std::hypot(sketch.arcs[0].b.x - sketch.arcs[0].center.x,
                     sketch.arcs[0].b.y - sketch.arcs[0].center.y) == Approx(15.0).margin(1e-6));
}

TEST_CASE("a corner fillet stays tangent and follows its radius") {
    Sketch sketch = rectangle(10, 10, 60, 40);
    REQUIRE(filletCorner(sketch, 0, 1, 5.0));  // bottom right corner
    REQUIRE(sketch.arcs.size() == 1);
    CHECK(sketch.lines[0].b.x == Approx(55.0));
    CHECK(sketch.lines[1].a.y == Approx(15.0));
    CHECK(sketch.arcs[0].center.x == Approx(55.0));
    CHECK(sketch.arcs[0].center.y == Approx(15.0));
    REQUIRE(solve(sketch));
    const std::vector<Profile> profiles = findProfiles(sketch);
    REQUIRE(profiles.size() == 1);
    const double quarter = 3.14159265358979 * 25.0 / 4.0;
    CHECK(area(profiles[0].outer) == Approx(50.0 * 30.0 - 25.0 + quarter).margin(1e-5));

    // A bigger radius: the arc grows and still touches both lines.
    sketch.constraints.back().value = 8.0;
    REQUIRE(solve(sketch));
    const SketchArc& arc = sketch.arcs[0];
    CHECK(radiusOf(arc) == Approx(8.0).margin(1e-6));
    CHECK(sketch.lines[0].a.y - arc.center.y == Approx(-8.0).margin(1e-5));  // bottom line below the centre
    CHECK(sketch.lines[1].a.x - arc.center.x == Approx(8.0).margin(1e-5));   // right line beside it
    CHECK(findProfiles(sketch).size() == 1);

    Sketch tooBig = rectangle(0, 0, 10, 10);
    tooBig.lines[0].a = {1, 0};  // off the origin
    CHECK_FALSE(filletCorner(tooBig, 0, 1, 50.0));
    CHECK_FALSE(filletCorner(tooBig, 0, 2, 2.0));  // opposite sides share no corner
}

TEST_CASE("removing an arc drops its dimension and tangency") {
    Sketch sketch = rectangle(10, 10, 60, 40);
    REQUIRE(filletCorner(sketch, 0, 1, 5.0));
    const std::size_t before = sketch.constraints.size();
    removeArc(sketch, 0);
    CHECK(sketch.arcs.empty());
    CHECK(sketch.constraints.size() == before - 3);
}

TEST_CASE("a dimension to a fixed point of the model places the sketch") {
    Sketch sketch;
    sketch.circles = {{{30, 20}, 5}};
    PointRef corner;
    corner.kind = PointKind::Fixed;
    corner.at = {100.0, 60.0};
    SketchConstraint dx = dimension(ConstraintType::DistanceX, -1, 15.0);
    dx.a = corner;
    dx.b = {PointKind::CircleCenter, 0};
    SketchConstraint dy = dimension(ConstraintType::DistanceY, -1, 12.0);
    dy.a = corner;
    dy.b = {PointKind::CircleCenter, 0};
    sketch.constraints = {dx, dy};
    CHECK(measure(sketch, dx) == Approx(70.0));
    REQUIRE(solve(sketch));
    // The circle stays on its side of the corner: left of it and below it.
    CHECK(sketch.circles[0].center.x == Approx(85.0).margin(1e-6));
    CHECK(sketch.circles[0].center.y == Approx(48.0).margin(1e-6));
    CHECK(sketch.constraints[0].a.at.x == 100.0);
}

TEST_CASE("distance from the boundary of a profile and inside test") {
    Sketch sketch;
    sketch.lines = {{{0, -5}, {20, -5}}, {{20, 5}, {0, 5}}};
    sketch.arcs = {{{20, 0}, {20, -5}, {20, 5}}, {{0, 0}, {0, 5}, {0, -5}}};
    sketch.circles = {{{10, 0}, 2}};
    const std::vector<Profile> profiles = findProfiles(sketch);
    REQUIRE(profiles.size() == 1);
    const Profile& slot = profiles[0];
    CHECK(boundaryDistance(slot, {10, -5}) == Approx(0.0).margin(1e-9));
    CHECK(boundaryDistance(slot, {25, 0}) == Approx(0.0).margin(1e-9));     // on the right arc
    CHECK(boundaryDistance(slot, {20 + 5 * 0.6, 5 * 0.8}) == Approx(0.0).margin(1e-9));
    CHECK(boundaryDistance(slot, {12, 0}) == Approx(0.0).margin(1e-9));     // on the hole
    CHECK(boundaryDistance(slot, {5, 0}) == Approx(3.0).margin(1e-9));      // nearest is the hole
    CHECK(boundaryDistance(slot, {30, 0}) == Approx(5.0).margin(1e-9));
    CHECK(insideProfile(slot, {5, 0}));
    CHECK(insideProfile(slot, {23, 0}));
    CHECK_FALSE(insideProfile(slot, {10, 0}));   // in the hole
    CHECK_FALSE(insideProfile(slot, {26, 0}));
}

TEST_CASE("a point held on a line follows the line") {
    using namespace ctrl3d::core;
    Sketch sketch;
    sketch.lines.push_back({{0, 0}, {40, 0}});    // the line to lie on
    sketch.lines.push_back({{10, 20}, {12, 3}});  // its end is near, not on it
    SketchConstraint onLine;
    onLine.type = ConstraintType::PointOnLine;
    onLine.entity = 0;
    onLine.a.kind = PointKind::LineEnd;
    onLine.a.index = 1;
    sketch.constraints.push_back(onLine);
    // How far the end of line 1 is from line 0 (or its extension).
    const auto gap = [&] {
        const SketchLine& line = sketch.lines[0];
        const Point2& p = sketch.lines[1].b;
        const double ux = line.b.x - line.a.x, uy = line.b.y - line.a.y;
        return std::abs((p.x - line.a.x) * uy - (p.y - line.a.y) * ux) / std::hypot(ux, uy);
    };
    REQUIRE(gap() > 1.0);
    REQUIRE(solve(sketch));
    CHECK(gap() < 1e-6);
    CHECK(sketch.lines[1].a.y == Approx(20.0).margin(1.0));  // the far end hardly moves
    CHECK(sketch.lines[0].a.x == Approx(0.0));               // the origin end stays put

    // Tilt the line: the two meet again, also beyond the line's end.
    sketch.lines[0] = {{0, 0}, {5, 5}};
    REQUIRE(gap() > 1.0);
    REQUIRE(solve(sketch));
    CHECK(gap() < 1e-6);

    // It survives saving: the relation is one of the sketch's constraints.
    CHECK(usesPoints(ConstraintType::PointOnLine));
    CHECK(firstEntityKind(ConstraintType::PointOnLine) == EntityKind::Line);
    // Removing the line removes the relation.
    removeLine(sketch, 0);
    CHECK(sketch.constraints.empty());
}

TEST_CASE("an aligned distance holds two points a set distance apart") {
    Sketch sketch;
    sketch.lines.push_back({{0, 0}, {30, 40}});
    SketchConstraint distance;
    distance.type = ConstraintType::Distance;
    distance.a = {PointKind::LineStart, 0};
    distance.b = {PointKind::LineEnd, 0};
    distance.value = 100.0;
    CHECK(measure(sketch, distance) == Approx(50.0));
    sketch.constraints.push_back(distance);
    REQUIRE(solve(sketch));
    CHECK(std::hypot(sketch.lines[0].b.x, sketch.lines[0].b.y) == Approx(100.0));
    // The direction stays: the line only grows.
    CHECK(sketch.lines[0].b.x == Approx(60.0));
    CHECK(sketch.lines[0].b.y == Approx(80.0));
    CHECK(usesPoints(ConstraintType::Distance));
}

TEST_CASE("a distance from a line keeps a point on its side, square to the line") {
    Sketch sketch;
    sketch.lines.push_back({{0, 0}, {100, 0}});      // the line measured from
    sketch.lines.push_back({{10, -20}, {90, -20}});  // parallel, below it
    SketchConstraint parallel;
    parallel.type = ConstraintType::Parallel;
    parallel.entity = 0;
    parallel.entity2 = 1;
    sketch.constraints.push_back(parallel);
    SketchConstraint gap;
    gap.type = ConstraintType::LineDistance;
    gap.entity = 0;
    gap.a = {PointKind::LineStart, 1};
    gap.value = 35.0;
    CHECK(measure(sketch, gap) == Approx(20.0));
    sketch.constraints.push_back(gap);
    REQUIRE(solve(sketch));
    CHECK(measure(sketch, gap) == Approx(35.0));
    // Still below the line, and still parallel to it.
    const SketchLine& base = sketch.lines[0];
    const SketchLine& other = sketch.lines[1];
    const double side = (base.b.x - base.a.x) * (other.a.y - base.a.y) -
                        (base.b.y - base.a.y) * (other.a.x - base.a.x);
    CHECK(side < 0.0);
    const double cross = (base.b.x - base.a.x) * (other.b.y - other.a.y) -
                         (base.b.y - base.a.y) * (other.b.x - other.a.x);
    CHECK(cross == Approx(0.0).margin(1e-5));
    CHECK(firstEntityKind(ConstraintType::LineDistance) == EntityKind::Line);
}

TEST_CASE("an angle dimension turns a line to the angle, in the sector that was pointed at") {
    Sketch sketch;
    sketch.lines.push_back({{0, 0}, {100, 0}});
    sketch.lines.push_back({{0, 0}, {50, 50}});  // 45 degrees up from the first
    SketchConstraint level;
    level.type = ConstraintType::Horizontal;
    level.entity = 0;
    sketch.constraints.push_back(level);

    SketchConstraint angle;
    angle.type = ConstraintType::Angle;
    angle.entity = 0;
    angle.entity2 = 1;
    angle.sector = angleSector(sketch, 0, 1, {40, 10});  // between the two lines
    CHECK(angle.sector == 0);
    CHECK(measure(sketch, angle) == Approx(45.0));
    angle.value = 30.0;
    sketch.constraints.push_back(angle);
    REQUIRE(solve(sketch));
    CHECK(measure(sketch, angle) == Approx(30.0));
    CHECK(sketch.lines[1].b.y > 0.0);  // it did not flip below the first line
    CHECK(std::atan2(sketch.lines[1].b.y, sketch.lines[1].b.x) == Approx(30.0 * 3.14159265358979 / 180.0));

    // The other side of the first line: the angle that adds up to 180.
    Sketch other;
    other.lines = {{{0, 0}, {100, 0}}, {{0, 0}, {50, 50}}};
    SketchConstraint wide;
    wide.type = ConstraintType::Angle;
    wide.entity = 0;
    wide.entity2 = 1;
    wide.sector = angleSector(other, 0, 1, {-40, 10});
    CHECK(wide.sector == 1);
    CHECK(measure(other, wide) == Approx(135.0));
    CHECK(secondEntityKind(ConstraintType::Angle) == EntityKind::Line);
}

TEST_CASE("lines that do not touch still meet for an angle") {
    Sketch sketch;
    sketch.lines = {{{10, 0}, {50, 0}}, {{0, 10}, {0, 40}}};
    const auto meet = lineIntersection(sketch, 0, 1);
    REQUIRE(meet);
    CHECK(meet->x == Approx(0.0).margin(1e-9));
    CHECK(meet->y == Approx(0.0).margin(1e-9));
    sketch.lines.push_back({{10, 5}, {50, 5}});
    CHECK_FALSE(lineIntersection(sketch, 0, 2));
    CHECK(angleSector(sketch, 0, 2, {1, 1}) == 0);
}

TEST_CASE("scaling a sketch scales its lengths and leaves its angles") {
    Sketch sketch = rectangle(0, 0, 100, 60);
    sketch.circles.push_back({{50, 30}, 10});
    SketchConstraint width = dimension(ConstraintType::Length, 0, 100.0);
    width.label = {50, -10};
    sketch.constraints.push_back(width);
    SketchConstraint angle = dimension(ConstraintType::Angle, 0, 90.0);
    angle.entity2 = 1;
    sketch.constraints.push_back(angle);

    scaleSketch(sketch, 0.5);
    CHECK(sketch.lines[0].b.x == Approx(50.0));
    CHECK(sketch.lines[2].a.y == Approx(30.0));
    CHECK(sketch.circles[0].radius == Approx(5.0));
    CHECK(sketch.circles[0].center.x == Approx(25.0));
    CHECK(sketch.constraints[4].value == Approx(50.0));
    CHECK(sketch.constraints[4].label.y == Approx(-5.0));
    CHECK(sketch.constraints[5].value == Approx(90.0));
    REQUIRE(solve(sketch));
    CHECK(sketch.lines[0].b.x == Approx(50.0));
}

TEST_CASE("a distance from an edge of the model moves the point, never the edge") {
    Sketch sketch;
    sketch.circles.push_back({{30, 20}, 5});
    SketchConstraint fromEdge;
    fromEdge.type = ConstraintType::EdgeDistance;
    fromEdge.a = {PointKind::CircleCenter, 0, {}};
    fromEdge.b = {PointKind::Fixed, -1, {0, 50}};  // an edge along y = 50, from x = 0 to 100
    fromEdge.axis = {100, 0};
    CHECK(measure(sketch, fromEdge) == Approx(30.0));
    fromEdge.value = 12.0;
    sketch.constraints.push_back(fromEdge);
    REQUIRE(solve(sketch));
    CHECK(sketch.circles[0].center.y == Approx(38.0));  // still below the edge
    CHECK(sketch.circles[0].center.x == Approx(30.0));
    CHECK(sketch.constraints[0].b.at.y == 50.0);
    CHECK(usesPoints(ConstraintType::EdgeDistance));
    CHECK(firstEntityKind(ConstraintType::EdgeDistance) == EntityKind::None);

    // A slanted edge works the same way.
    Sketch slanted;
    slanted.circles.push_back({{0, 10}, 2});
    SketchConstraint diagonal;
    diagonal.type = ConstraintType::EdgeDistance;
    diagonal.a = {PointKind::CircleCenter, 0, {}};
    diagonal.b = {PointKind::Fixed, -1, {0, 0}};
    diagonal.axis = {10, 10};
    diagonal.value = 20.0;
    slanted.constraints.push_back(diagonal);
    REQUIRE(solve(slanted));
    CHECK(measure(slanted, slanted.constraints[0]) == Approx(20.0));
}

TEST_CASE("an angle to an edge of the model turns the line") {
    Sketch sketch;
    sketch.lines.push_back({{0, 0}, {40, 40}});
    SketchConstraint angle;
    angle.type = ConstraintType::EdgeAngle;
    angle.entity = 0;
    angle.b = {PointKind::Fixed, -1, {0, 0}};
    angle.axis = {100, 0};
    SketchLine first, second;
    REQUIRE(angleLines(sketch, angle, first, second));
    CHECK(second.b.x == Approx(100.0));
    angle.sector = angleSector(first, second, {30, 10});
    CHECK(measure(sketch, angle) == Approx(45.0));
    angle.value = 60.0;
    sketch.constraints.push_back(angle);
    REQUIRE(solve(sketch));
    CHECK(measure(sketch, sketch.constraints[0]) == Approx(60.0));
    CHECK(sketch.lines[0].b.y > 0.0);
    CHECK(std::atan2(sketch.lines[0].b.y, sketch.lines[0].b.x) == Approx(60.0 * 3.14159265358979 / 180.0));

    // Removing the line takes the dimension with it.
    removeLine(sketch, 0);
    CHECK(sketch.constraints.empty());
    CHECK(firstEntityKind(ConstraintType::EdgeAngle) == EntityKind::Line);
}

TEST_CASE("a sketch knows which of its geometry is fully defined") {
    // A rectangle with a corner on the origin: its two sizes are still free.
    Sketch sketch = rectangle(0, 0, 100, 60);
    SketchState state = analyze(sketch);
    CHECK(state.valid);
    CHECK(state.freedom == 2);
    CHECK_FALSE(state.fullyDefined());
    CHECK_FALSE(state.lines[0]);

    // The width pins the bottom line; the sides still slide up and down.
    sketch.constraints.push_back(dimension(ConstraintType::Length, 0, 100.0));
    state = analyze(sketch);
    CHECK(state.freedom == 1);
    CHECK(state.lines[0]);
    CHECK_FALSE(state.lines[1]);
    CHECK_FALSE(state.lines[2]);
    CHECK_FALSE(state.lines[3]);

    sketch.constraints.push_back(dimension(ConstraintType::Length, 3, 60.0));
    state = analyze(sketch);
    CHECK(state.fullyDefined());
    CHECK(state.lines[0]);
    CHECK(state.lines[1]);
    CHECK(state.lines[2]);
    CHECK(state.lines[3]);

    // A circle somewhere: its size alone does not place it.
    sketch.circles.push_back({{30, 20}, 5});
    sketch.constraints.push_back(dimension(ConstraintType::Diameter, 0, 10.0));
    state = analyze(sketch);
    CHECK(state.freedom == 2);
    CHECK_FALSE(state.circles[0]);
    CHECK(state.lines[2]);  // the rectangle stays defined

    SketchConstraint across;
    across.type = ConstraintType::DistanceX;
    across.a = {PointKind::Origin, -1, {}};
    across.b = {PointKind::CircleCenter, 0, {}};
    across.value = 30.0;
    sketch.constraints.push_back(across);
    SketchConstraint fromEdge;
    fromEdge.type = ConstraintType::EdgeDistance;
    fromEdge.a = {PointKind::CircleCenter, 0, {}};
    fromEdge.b = {PointKind::Fixed, -1, {0, 0}};
    fromEdge.axis = {100, 0};
    fromEdge.value = 20.0;
    sketch.constraints.push_back(fromEdge);
    state = analyze(sketch);
    CHECK(state.fullyDefined());
    CHECK(state.circles[0]);
}

TEST_CASE("an empty sketch is fully defined, a broken one is not valid") {
    CHECK(analyze(Sketch{}).fullyDefined());

    Sketch free;
    free.lines.push_back({{10, 10}, {40, 30}});
    const SketchState loose = analyze(free);
    CHECK(loose.freedom == 4);
    CHECK_FALSE(loose.lines[0]);

    Sketch broken;
    broken.lines.push_back({{0, 0}, {10, 0}});
    broken.constraints.push_back(dimension(ConstraintType::Length, 5, 10.0));
    const SketchState state = analyze(broken);
    CHECK_FALSE(state.valid);
    CHECK_FALSE(state.fullyDefined());

    // An arc: its two ends stay the same distance from its centre, which
    // takes one freedom away.
    Sketch arc;
    arc.arcs.push_back({{50, 50}, {60, 50}, {50, 60}});
    CHECK(analyze(arc).freedom == 5);
}

TEST_CASE("a driven dimension holds nothing and follows the geometry") {
    Sketch sketch = rectangle(0, 0, 100, 60);
    sketch.constraints.push_back(dimension(ConstraintType::Length, 0, 100.0));  // bottom
    sketch.constraints.push_back(dimension(ConstraintType::Length, 3, 60.0));   // left

    // The top is as long as the bottom already: a dimension there takes no
    // freedom away, the height of something still free would.
    const SketchConstraint top = dimension(ConstraintType::Length, 2, 100.0);
    CHECK_FALSE(takesFreedom(sketch, top));
    Sketch loose = rectangle(0, 0, 100, 60);
    CHECK(takesFreedom(loose, dimension(ConstraintType::Length, 3, 60.0)));

    // Added as driven with a stale value, it neither blocks nor moves anything.
    SketchConstraint shown = top;
    shown.driven = true;
    shown.value = 7.0;
    sketch.constraints.push_back(shown);
    REQUIRE(solve(sketch));
    CHECK(sketch.lines[2].a.x == Approx(100.0));
    CHECK(sketch.constraints.back().value == Approx(100.0));
    CHECK(analyze(sketch).fullyDefined());

    // The width changes: the driven one reports the new size.
    sketch.constraints[4].value = 140.0;
    REQUIRE(solve(sketch));
    CHECK(sketch.lines[2].a.x == Approx(140.0));
    CHECK(sketch.constraints.back().value == Approx(140.0));

    // As a driving dimension the same would contradict the width.
    sketch.constraints.back().driven = false;
    sketch.constraints.back().value = 90.0;
    CHECK_FALSE(solve(sketch));
}
