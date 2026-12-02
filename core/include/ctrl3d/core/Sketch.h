#pragma once

#include <vector>

namespace ctrl3d::core {

struct Point2 {
    double x = 0.0;
    double y = 0.0;
};

// The base plane a sketch lies on. Sketch coordinates (x, y) map to the
// plane's own axes, chosen so that x points right and y points up when the
// plane is viewed from its normal side:
//   Front: x = +X, y = +Y, normal +Z
//   Top:   x = +X, y = -Z, normal +Y
//   Right: x = -Z, y = +Y, normal +X
enum class SketchPlane { Front, Top, Right };

struct SketchLine {
    Point2 a;
    Point2 b;
};

struct SketchCircle {
    Point2 center;
    double radius = 0.0;
};

// 2D geometry of one sketch feature, in millimetres.
struct Sketch {
    SketchPlane plane = SketchPlane::Front;
    // Distance of the sketch plane from the base plane along its normal.
    // Non-zero when the sketch is drawn on a face parallel to a base plane.
    double offset = 0.0;
    // True when the sketch was drawn on a face that looks against the plane
    // normal; material is then added against the normal.
    bool flipped = false;
    std::vector<SketchLine> lines;
    std::vector<SketchCircle> circles;

    bool empty() const { return lines.empty() && circles.empty(); }
};

// A closed boundary: either a polygon (points, without repeating the first
// one) or a full circle.
struct Loop {
    std::vector<Point2> points;
    bool isCircle = false;
    Point2 center;
    double radius = 0.0;
};

// A region to extrude: an outer boundary and the holes directly inside it.
// The outer polygon is counter-clockwise, hole polygons are clockwise.
struct Profile {
    Loop outer;
    std::vector<Loop> holes;
};

double area(const Loop& loop);

// Closed loops formed by lines that meet end to end, plus every circle.
// Open chains are ignored.
std::vector<Loop> findLoops(const Sketch& sketch, double tolerance = 1e-6);

// Loops grouped by nesting: a loop inside another becomes its hole, a loop
// inside a hole is material again.
std::vector<Profile> findProfiles(const Sketch& sketch, double tolerance = 1e-6);

}  // namespace ctrl3d::core
