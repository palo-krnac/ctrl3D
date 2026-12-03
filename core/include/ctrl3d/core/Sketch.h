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

// A point of the sketch that a dimension can refer to.
enum class PointKind { Origin, LineStart, LineEnd, CircleCenter };

struct PointRef {
    PointKind kind = PointKind::Origin;
    int index = -1;  // line or circle index; unused for Origin
};

enum class ConstraintType {
    Horizontal,  // line 'entity' is parallel to the sketch x axis
    Vertical,    // line 'entity' is parallel to the sketch y axis
    Length,      // dimension: length of line 'entity'
    Diameter,    // dimension: diameter of circle 'entity'
    DistanceX,   // dimension: horizontal distance between points a and b
    DistanceY,   // dimension: vertical distance between points a and b
    Parallel,       // lines 'entity' and 'entity2' are parallel
    Perpendicular,  // lines 'entity' and 'entity2' are perpendicular
    Equal,          // lines 'entity' and 'entity2' have the same length
    EqualRadius,    // circles 'entity' and 'entity2' have the same radius
    Concentric,     // circles 'entity' and 'entity2' share their centre
    Tangent,        // line 'entity' touches circle 'entity2'
    Coincident,     // points a and b lie on each other
};

// What kind of entity a constraint's 'entity' or 'entity2' field refers to.
enum class EntityKind { None, Line, Circle };
EntityKind firstEntityKind(ConstraintType type);
EntityKind secondEntityKind(ConstraintType type);
// True when the constraint works on the points a and b.
bool usesPoints(ConstraintType type);

// A geometric constraint or a driving dimension of a sketch.
struct SketchConstraint {
    ConstraintType type = ConstraintType::Horizontal;
    int entity = -1;
    int entity2 = -1;  // second entity of a relation between two entities
    PointRef a;
    PointRef b;
    double value = 0.0;  // dimensions only, mm
    Point2 label;        // dimensions only: where the text sits

    bool isDimension() const {
        return type == ConstraintType::Length || type == ConstraintType::Diameter ||
               type == ConstraintType::DistanceX || type == ConstraintType::DistanceY;
    }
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
    std::vector<SketchConstraint> constraints;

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

// Position of a referenced point; the origin when the reference is invalid.
Point2 pointOf(const Sketch& sketch, const PointRef& ref);

// Current measured value of what a dimension constrains (its length,
// diameter or distance), whatever its stored value says.
double measure(const Sketch& sketch, const SketchConstraint& dimension);

// Removes one entity and every constraint that refers to it, and renumbers
// the references of the rest. Out of range indices are ignored.
void removeLine(Sketch& sketch, int index);
void removeCircle(Sketch& sketch, int index);
void removeConstraint(Sketch& sketch, int index);

// Moves the geometry so that every constraint and dimension holds, changing
// it as little as possible. Line ends that coincide stay together, and points
// lying on the origin stay there. Returns false and leaves the sketch
// untouched when the constraints contradict each other.
bool solve(Sketch& sketch, double tolerance = 1e-7);

// Dragging with the mouse. The dragged point, line or circle follows the
// cursor as far as the constraints allow and the rest of the sketch adapts.
// Each returns false and leaves the sketch untouched when the move is
// impossible, for example for a point that lies on the origin.
bool dragPoint(Sketch& sketch, const PointRef& point, const Point2& target);
bool dragLine(Sketch& sketch, int line, const Point2& delta);
bool dragCircle(Sketch& sketch, int circle, double radius);

// Closed loops formed by lines that meet end to end, plus every circle.
// Open chains are ignored.
std::vector<Loop> findLoops(const Sketch& sketch, double tolerance = 1e-6);

// Loops grouped by nesting: a loop inside another becomes its hole, a loop
// inside a hole is material again.
std::vector<Profile> findProfiles(const Sketch& sketch, double tolerance = 1e-6);

}  // namespace ctrl3d::core
