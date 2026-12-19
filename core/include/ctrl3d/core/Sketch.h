#pragma once

#include <array>
#include <optional>
#include <vector>

namespace ctrl3d::core {

struct Point2 {
    double x = 0.0;
    double y = 0.0;

    bool operator==(const Point2&) const = default;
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
    // A construction line helps to draw (an axis, a line to mirror about) and
    // is not part of any profile or path.
    bool construction = false;

    bool operator==(const SketchLine&) const = default;
};

struct SketchCircle {
    Point2 center;
    double radius = 0.0;

    bool operator==(const SketchCircle&) const = default;
};

// A circular arc that runs counter-clockwise from a to b about its centre.
// The solver keeps both ends at the same distance from the centre.
struct SketchArc {
    Point2 center;
    Point2 a;
    Point2 b;

    bool operator==(const SketchArc&) const = default;
};

// A point of the sketch that a dimension can refer to.
// Fixed is a point that does not belong to the sketch, such as a corner of
// the model the sketch is drawn on; it stays where 'at' says.
enum class PointKind {
    Origin, LineStart, LineEnd, CircleCenter, ArcStart, ArcEnd, ArcCenter, Fixed
};

// Where on the body a Fixed point was taken from, so that it can follow the
// body when the body changes: an end of an edge, the centre of a round
// edge, or the edge as a whole (the edge of EdgeDistance and EdgeAngle).
// The edge id counts on the body as it is just before the sketch.
struct ModelRef {
    enum class Part { None, Start, End, Centre, Edge };
    Part part = Part::None;
    int edge = -1;

    bool operator==(const ModelRef&) const = default;
};

struct PointRef {
    PointKind kind = PointKind::Origin;
    int index = -1;  // line, circle or arc index; unused for Origin and Fixed
    Point2 at;       // Fixed only: the position, in sketch coordinates
    ModelRef model;  // Fixed only: where on the body 'at' came from, if known

    bool operator==(const PointRef&) const = default;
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
    Radius,         // dimension: radius of arc 'entity'
    TangentArc,     // line 'entity' touches arc 'entity2'
    PointOnLine,    // point a lies on line 'entity', or on its extension
    Distance,       // dimension: straight distance between points a and b
    LineDistance,   // dimension: distance of point a from line 'entity', square to it
    Angle,          // dimension: angle between lines 'entity' and 'entity2', degrees
    // Dimensions from a straight edge of the model the sketch is drawn on.
    // The edge is fixed: it runs from point b (a Fixed point) along 'axis'.
    EdgeDistance,   // dimension: distance of point a from the edge, square to it
    EdgeAngle,      // dimension: angle between line 'entity' and the edge, degrees
};

// What kind of entity a constraint's 'entity' or 'entity2' field refers to.
enum class EntityKind { None, Line, Circle, Arc };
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
    double value = 0.0;  // dimensions only: mm, or degrees for an angle
    Point2 label;        // dimensions only: where the text sits
    // Angle only: which of the four angles the two lines make. Bit 0 turns
    // the direction of the first line round, bit 1 that of the second; the
    // angle is measured between the two directions.
    int sector = 0;
    // Dimensions only: a driven dimension holds nothing. It shows what the
    // geometry measures there, for a place the other dimensions and
    // relations already settle; its value is kept up to date by solve().
    bool driven = false;
    // EdgeDistance and EdgeAngle only: the edge of the model as a vector
    // from its start (point b) to its end, in sketch coordinates.
    Point2 axis;

    bool isDimension() const {
        return type == ConstraintType::Length || type == ConstraintType::Diameter ||
               type == ConstraintType::DistanceX || type == ConstraintType::DistanceY ||
               type == ConstraintType::Radius || type == ConstraintType::Distance ||
               type == ConstraintType::LineDistance || type == ConstraintType::Angle ||
               type == ConstraintType::EdgeDistance || type == ConstraintType::EdgeAngle;
    }

    bool operator==(const SketchConstraint&) const = default;
};

// Where a sketch lies in the model: the point its origin sits at, its two
// axes and its normal (x cross y), all unit length.
struct SketchFrame {
    std::array<double, 3> origin = {0, 0, 0};
    std::array<double, 3> x = {1, 0, 0};
    std::array<double, 3> y = {0, 1, 0};
    std::array<double, 3> normal = {0, 0, 1};

    // The model point of a sketch point, 'height' above the plane.
    std::array<double, 3> point(const Point2& p, double height = 0.0) const;
    // The sketch coordinates of a model point, and its height above the plane.
    Point2 project(const std::array<double, 3>& point) const;
    double height(const std::array<double, 3>& point) const;

    bool operator==(const SketchFrame&) const = default;
};

// A frame with the given origin and axes: x is made unit length, y is made
// square to it, the normal follows. Nothing when the axes do not span a plane.
std::optional<SketchFrame> makeFrame(const std::array<double, 3>& origin,
                                     const std::array<double, 3>& x,
                                     const std::array<double, 3>& y);

// The frame of a plane given by a point and its normal, for a sketch on an
// inclined face: the model origin drops onto the sketch origin, x runs level
// (square to the model's Z) and y points up the slope.
std::optional<SketchFrame> frameOnPlane(const std::array<double, 3>& point,
                                        const std::array<double, 3>& normal);

// 2D geometry of one sketch feature, in millimetres.
struct Sketch {
    SketchPlane plane = SketchPlane::Front;
    // Distance of the sketch plane from the base plane along its normal.
    // Non-zero when the sketch is drawn on a face parallel to a base plane.
    double offset = 0.0;
    // True when the sketch was drawn on a face that looks against the plane
    // normal; material is then added against the normal.
    bool flipped = false;
    // An inclined plane. When set, it is the plane of the sketch and 'plane'
    // and 'offset' are not used.
    std::optional<SketchFrame> frame;
    // The face of the body the sketch was drawn on, as a face id on the body
    // as it is just before the sketch; -1 for a sketch on a plane. When the
    // face moves, the sketch goes with it.
    int supportFace = -1;
    std::vector<SketchLine> lines;
    std::vector<SketchCircle> circles;
    std::vector<SketchArc> arcs;
    std::vector<SketchConstraint> constraints;

    bool empty() const { return lines.empty() && circles.empty() && arcs.empty(); }

    bool operator==(const Sketch&) const = default;
};

// Where the sketch lies: its base plane moved by its offset, or its own frame.
SketchFrame frameOf(const Sketch& sketch);

// How a loop gets from one of its points to the next.
struct LoopEdge {
    bool isArc = false;
    Point2 center;                 // arcs only
    bool counterClockwise = true;  // arcs only: direction of travel about the centre
    // Not 0 (and not an arc): this edge is a piece of one smooth curve with the neighbouring
    // edges of the same number, drawn through their points by an exact kernel (the flank of a
    // gear tooth); others take it as a straight line.
    int smooth = 0;
};

// A closed boundary: either a chain of points (without repeating the first
// one) joined by straight lines or arcs, or a full circle.
struct Loop {
    std::vector<Point2> points;
    // Edge i joins points[i] to points[i + 1], the last one back to the
    // first. Empty when every edge is straight.
    std::vector<LoopEdge> edges;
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

// The loop as a polygon, arcs and circles replaced by short chords.
std::vector<Point2> outline(const Loop& loop, double chordAngle = 0.1);

double radiusOf(const SketchArc& arc);

// Distance of a point from the boundary of a profile (its outer loop and
// holes), and whether the point lies in the material of the profile.
double boundaryDistance(const Profile& profile, const Point2& p);
bool insideProfile(const Profile& profile, const Point2& p);

// Position of a referenced point; the origin when the reference is invalid.
Point2 pointOf(const Sketch& sketch, const PointRef& ref);

// Current measured value of what a dimension constrains (its length,
// diameter or distance), whatever its stored value says.
double measure(const Sketch& sketch, const SketchConstraint& dimension);

// The sector (see SketchConstraint::sector) of the angle between two lines
// that 'near' lies in, so that an angle dimension measures the angle the user
// pointed at. 0 when a line index is out of range or the lines are parallel.
int angleSector(const Sketch& sketch, int line1, int line2, const Point2& near);

// Where two lines meet, extended as far as needed. Nothing when they are
// parallel or an index is out of range.
std::optional<Point2> lineIntersection(const Sketch& sketch, int line1, int line2);
std::optional<Point2> lineIntersection(const SketchLine& first, const SketchLine& second);
int angleSector(const SketchLine& first, const SketchLine& second, const Point2& near);

// The two lines an Angle or EdgeAngle dimension measures between; for an
// EdgeAngle the second one is the edge of the model. False for any other
// constraint or an index out of range.
bool angleLines(const Sketch& sketch, const SketchConstraint& dimension, SketchLine& first,
                SketchLine& second);

// Sets the value of every driven dimension to what the geometry measures.
void updateDriven(Sketch& sketch);

// Whether a dimension about to be added would take any freedom away from the
// sketch. False for one that only repeats what the others already settle
// (or contradicts them): such a dimension is best added as a driven one.
bool takesFreedom(const Sketch& sketch, const SketchConstraint& dimension);

// Scales the whole sketch about its origin: geometry, the values of its
// length dimensions and where their texts sit. Angles stay as they are.
void scaleSketch(Sketch& sketch, double factor);

// Removes one entity and every constraint that refers to it, and renumbers
// the references of the rest. Out of range indices are ignored.
void removeLine(Sketch& sketch, int index);
void removeCircle(Sketch& sketch, int index);
void removeArc(Sketch& sketch, int index);
void removeConstraint(Sketch& sketch, int index);

// Rounds the corner where two lines meet with a tangent arc of the given
// radius, and adds the tangency relations and a radius dimension. Returns
// false and leaves the sketch untouched when the lines do not share an end
// or are too short for the radius.
bool filletCorner(Sketch& sketch, int line1, int line2, double radius);

// Trims: removes the piece of a line, circle or arc that 'near' points at, up
// to where other geometry crosses it on either side. An entity that nothing
// crosses is removed whole; a line or arc cut in its middle becomes two; a
// circle becomes an arc. Dimensions and relations that no longer make sense
// (the length of a shortened line, a point that moved) are dropped, and an
// end cut off by a line is tied to that line with PointOnLine. Each
// returns false and leaves the sketch untouched for an index out of range.
bool trimLine(Sketch& sketch, int line, const Point2& near);
bool trimCircle(Sketch& sketch, int circle, const Point2& near);
bool trimArc(Sketch& sketch, int arc, const Point2& near);

// A straight slot: two parallel lines joined by half circles about a and b.
// Empty when a and b coincide or the radius is not positive.
Sketch makeSlot(const Point2& a, const Point2& b, double radius);

// Adds a mirror image of every other line, circle and arc about the given
// line. Geometry that lies on the line itself is left as it is. False for an
// index out of range or a line without length.
bool mirrorAbout(Sketch& sketch, int axisLine);

// The closed loop that a line, circle or arc of the sketch belongs to.
std::optional<Loop> loopThrough(const Sketch& sketch, EntityKind kind, int index);

// A loop moved outwards by 'distance' (inwards when negative), as new
// geometry: lines stay parallel, arcs keep their centre, sharp corners
// between lines stay sharp. Nothing when the loop cannot be offset that far
// or has a sharp corner at an arc.
std::optional<Sketch> offsetLoop(const Loop& loop, double distance);

// Moves the geometry so that every constraint and dimension holds, changing
// it as little as possible. Line ends that coincide stay together, and points
// lying on the origin stay there. Returns false and leaves the sketch
// untouched when the constraints contradict each other.
bool solve(Sketch& sketch, double tolerance = 1e-7);

// How far the constraints of a sketch pin it down.
struct SketchState {
    // How many ways the geometry can still move: 0 means fully defined.
    int freedom = 0;
    // Per line, circle and arc: whether it can no longer move at all.
    std::vector<bool> lines;
    std::vector<bool> circles;
    std::vector<bool> arcs;
    // False when a constraint refers to something that does not exist.
    bool valid = true;

    bool fullyDefined() const { return valid && freedom == 0; }
};

// Works out which geometry the constraints and dimensions hold in place.
// Points lying on the origin count as held. An empty sketch is fully defined.
SketchState analyze(const Sketch& sketch);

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

// A chain of lines and arcs that follow one another, for a sweep to run
// along: points joined by straight lines or arcs, edge i from points[i] to
// points[i + 1]. A closed chain repeats its first point at the end.
struct Path {
    std::vector<Point2> points;
    std::vector<LoopEdge> edges;
    bool closed = false;
};

// The lines and arcs of a sketch as one chain, when they form exactly one:
// every end meets at most one other end, and nothing is left over. Circles
// are ignored. An open chain starts at the free end nearest to 'near'.
std::optional<Path> findPath(const Sketch& sketch, const Point2& near = {0.0, 0.0},
                             double tolerance = 1e-6);

// Loops grouped by nesting: a loop inside another becomes its hole, a loop
// inside a hole is material again.
std::vector<Profile> findProfiles(const Sketch& sketch, double tolerance = 1e-6);

}  // namespace ctrl3d::core
