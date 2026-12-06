// Geometric constraint solver for sketches.
//
// Unknowns are the coordinates of the distinct points (line ends that
// coincide share one point, so connected lines stay connected) and the circle
// radii. Each constraint is a residual that must be zero. The solver takes
// minimum-norm Gauss-Newton steps, dx = J^T (J J^T + damping)^-1 (-r), which
// moves the geometry as little as possible and copes with sketches that are
// not fully constrained.

#include "ctrl3d/core/Sketch.h"

#include <algorithm>
#include <cmath>
#include <cstddef>

namespace ctrl3d::core {
namespace {

constexpr double kMergeTolerance = 1e-6;
constexpr int kFixed = -1;  // variable index of a point pinned to the origin
constexpr double kDegree = 3.14159265358979323846 / 180.0;

struct System {
    std::vector<double> x;           // unknowns: point coordinates (x, y pairs), then radii
    std::vector<int> lineStart;      // per line: index of the start point's x in 'x', or kFixed
    std::vector<int> lineEnd;
    std::vector<int> circleCenter;
    std::vector<int> circleRadius;   // per circle: index of the radius in 'x'
    std::vector<int> arcCenter;
    std::vector<int> arcStart;
    std::vector<int> arcEnd;
    // Positions of the fixed points that constraints refer to. Fixed point i
    // has the variable index kFirstConstant - i.
    std::vector<Point2> constants;
};
constexpr int kFirstConstant = -10;

bool near(const Point2& p, const Point2& q) {
    return std::hypot(p.x - q.x, p.y - q.y) <= kMergeTolerance;
}

System buildSystem(const Sketch& sketch) {
    System system;
    std::vector<Point2> points;  // distinct movable points
    const auto indexOf = [&](const Point2& p) {
        if (near(p, {0.0, 0.0})) {
            return kFixed;
        }
        for (std::size_t i = 0; i < points.size(); ++i) {
            if (near(points[i], p)) {
                return static_cast<int>(i * 2);
            }
        }
        points.push_back(p);
        return static_cast<int>((points.size() - 1) * 2);
    };
    for (const SketchLine& line : sketch.lines) {
        system.lineStart.push_back(indexOf(line.a));
        system.lineEnd.push_back(indexOf(line.b));
    }
    for (const SketchCircle& circle : sketch.circles) {
        system.circleCenter.push_back(indexOf(circle.center));
    }
    for (const SketchArc& arc : sketch.arcs) {
        system.arcCenter.push_back(indexOf(arc.center));
        system.arcStart.push_back(indexOf(arc.a));
        system.arcEnd.push_back(indexOf(arc.b));
    }
    for (const SketchConstraint& constraint : sketch.constraints) {
        for (const PointRef* ref : {&constraint.a, &constraint.b}) {
            if (usesPoints(constraint.type) && ref->kind == PointKind::Fixed) {
                system.constants.push_back(ref->at);
            }
        }
    }
    for (const Point2& p : points) {
        system.x.push_back(p.x);
        system.x.push_back(p.y);
    }
    for (const SketchCircle& circle : sketch.circles) {
        system.circleRadius.push_back(static_cast<int>(system.x.size()));
        system.x.push_back(circle.radius);
    }
    return system;
}

// Index of a referenced point's x coordinate, kFixed for the origin, or -2
// when the reference is invalid.
int variableOf(const System& system, const PointRef& ref) {
    const auto in = [&](const std::vector<int>& list) {
        return ref.index >= 0 && ref.index < static_cast<int>(list.size());
    };
    switch (ref.kind) {
        case PointKind::Origin:       return kFixed;
        case PointKind::LineStart:    return in(system.lineStart) ? system.lineStart[ref.index] : -2;
        case PointKind::LineEnd:      return in(system.lineEnd) ? system.lineEnd[ref.index] : -2;
        case PointKind::CircleCenter: return in(system.circleCenter) ? system.circleCenter[ref.index] : -2;
        case PointKind::ArcStart:     return in(system.arcStart) ? system.arcStart[ref.index] : -2;
        case PointKind::ArcEnd:       return in(system.arcEnd) ? system.arcEnd[ref.index] : -2;
        case PointKind::ArcCenter:    return in(system.arcCenter) ? system.arcCenter[ref.index] : -2;
        case PointKind::Fixed:
            for (std::size_t i = 0; i < system.constants.size(); ++i) {
                if (system.constants[i].x == ref.at.x && system.constants[i].y == ref.at.y) {
                    return kFirstConstant - static_cast<int>(i);
                }
            }
            return -2;
    }
    return -2;
}

// Fixed positions of the system being solved; set by solveWith for the
// duration of a solve.
thread_local const std::vector<Point2>* g_constants = nullptr;

double coordinate(const std::vector<double>& x, int variable, int axis) {
    if (variable == kFixed) {
        return 0.0;
    }
    if (variable <= kFirstConstant) {
        const Point2& p = (*g_constants)[static_cast<std::size_t>(kFirstConstant - variable)];
        return axis == 0 ? p.x : p.y;
    }
    return x[static_cast<std::size_t>(variable + axis)];
}

// One residual and its sparse gradient (variable index, derivative).
struct Row {
    double residual = 0.0;
    std::vector<std::pair<int, double>> gradient;

    void add(int variable, int axis, double derivative) {
        if (variable >= 0) {
            gradient.emplace_back(variable + axis, derivative);
        }
    }
};

// The sign each distance dimension keeps, so a point stays on its side.
struct Signs {
    std::vector<double> sign;
    // Line-arc tangency: variable of the arc end that sits on an end of the
    // line, or kNoTouch. Where they meet, tangency is "the radius to that
    // point is perpendicular to the line"; the distance form has a double
    // root there and would not converge.
    std::vector<int> touch;
};
constexpr int kNoTouch = -3;

// Adds 'factor' times the distance between points p and q to a row.
void addDistance(Row& row, const std::vector<double>& x, int p, int q, double factor) {
    const double dx = coordinate(x, p, 0) - coordinate(x, q, 0);
    const double dy = coordinate(x, p, 1) - coordinate(x, q, 1);
    const double length = std::max(std::hypot(dx, dy), 1e-12);
    row.residual += factor * length;
    row.add(p, 0, factor * dx / length);
    row.add(p, 1, factor * dy / length);
    row.add(q, 0, -factor * dx / length);
    row.add(q, 1, -factor * dy / length);
}

bool evaluate(const Sketch& sketch, const System& system, const std::vector<double>& x,
              const Signs& signs, std::vector<Row>& rows) {
    rows.clear();
    for (std::size_t c = 0; c < sketch.constraints.size(); ++c) {
        const SketchConstraint& constraint = sketch.constraints[c];
        if (constraint.isDimension() && constraint.driven) {
            continue;  // it only reports, it holds nothing
        }
        Row row;
        const bool onLine = constraint.entity >= 0 &&
                            constraint.entity < static_cast<int>(sketch.lines.size());
        switch (constraint.type) {
            case ConstraintType::Horizontal:
            case ConstraintType::Vertical: {
                if (!onLine) {
                    return false;
                }
                const int axis = constraint.type == ConstraintType::Horizontal ? 1 : 0;
                const int a = system.lineStart[constraint.entity];
                const int b = system.lineEnd[constraint.entity];
                row.residual = coordinate(x, b, axis) - coordinate(x, a, axis);
                row.add(b, axis, 1.0);
                row.add(a, axis, -1.0);
                break;
            }
            case ConstraintType::Length: {
                if (!onLine) {
                    return false;
                }
                const int a = system.lineStart[constraint.entity];
                const int b = system.lineEnd[constraint.entity];
                const double dx = coordinate(x, b, 0) - coordinate(x, a, 0);
                const double dy = coordinate(x, b, 1) - coordinate(x, a, 1);
                const double length = std::max(std::hypot(dx, dy), 1e-12);
                row.residual = length - constraint.value;
                row.add(b, 0, dx / length);
                row.add(b, 1, dy / length);
                row.add(a, 0, -dx / length);
                row.add(a, 1, -dy / length);
                break;
            }
            case ConstraintType::Diameter: {
                if (constraint.entity < 0 ||
                    constraint.entity >= static_cast<int>(system.circleRadius.size())) {
                    return false;
                }
                const int r = system.circleRadius[constraint.entity];
                row.residual = 2.0 * x[static_cast<std::size_t>(r)] - constraint.value;
                row.gradient.emplace_back(r, 2.0);
                break;
            }
            case ConstraintType::DistanceX:
            case ConstraintType::DistanceY: {
                const int a = variableOf(system, constraint.a);
                const int b = variableOf(system, constraint.b);
                if (a == -2 || b == -2) {
                    return false;
                }
                const int axis = constraint.type == ConstraintType::DistanceX ? 0 : 1;
                const double s = signs.sign[c];
                row.residual = s * (coordinate(x, b, axis) - coordinate(x, a, axis)) - constraint.value;
                row.add(b, axis, s);
                row.add(a, axis, -s);
                break;
            }
            case ConstraintType::Parallel:
            case ConstraintType::Perpendicular:
            case ConstraintType::Equal: {
                const bool onSecond = constraint.entity2 >= 0 &&
                                      constraint.entity2 < static_cast<int>(sketch.lines.size());
                if (!onLine || !onSecond) {
                    return false;
                }
                const int a = system.lineStart[constraint.entity];
                const int b = system.lineEnd[constraint.entity];
                const int c2 = system.lineStart[constraint.entity2];
                const int d = system.lineEnd[constraint.entity2];
                const double ux = coordinate(x, b, 0) - coordinate(x, a, 0);
                const double uy = coordinate(x, b, 1) - coordinate(x, a, 1);
                const double vx = coordinate(x, d, 0) - coordinate(x, c2, 0);
                const double vy = coordinate(x, d, 1) - coordinate(x, c2, 1);
                const double lu = std::max(std::hypot(ux, uy), 1e-12);
                const double lv = std::max(std::hypot(vx, vy), 1e-12);
                if (constraint.type == ConstraintType::Equal) {
                    row.residual = lu - lv;
                    row.add(b, 0, ux / lu);
                    row.add(b, 1, uy / lu);
                    row.add(a, 0, -ux / lu);
                    row.add(a, 1, -uy / lu);
                    row.add(d, 0, -vx / lv);
                    row.add(d, 1, -vy / lv);
                    row.add(c2, 0, vx / lv);
                    row.add(c2, 1, vy / lv);
                } else if (constraint.type == ConstraintType::Parallel) {
                    // Cross product scaled by the longer line, so the residual is a
                    // distance; the scale is treated as constant within a step.
                    const double scale = std::max(lu, lv);
                    row.residual = (ux * vy - uy * vx) / scale;
                    row.add(b, 0, vy / scale);
                    row.add(a, 0, -vy / scale);
                    row.add(b, 1, -vx / scale);
                    row.add(a, 1, vx / scale);
                    row.add(d, 1, ux / scale);
                    row.add(c2, 1, -ux / scale);
                    row.add(d, 0, -uy / scale);
                    row.add(c2, 0, uy / scale);
                } else {
                    const double scale = std::max(lu, lv);
                    row.residual = (ux * vx + uy * vy) / scale;
                    row.add(b, 0, vx / scale);
                    row.add(a, 0, -vx / scale);
                    row.add(b, 1, vy / scale);
                    row.add(a, 1, -vy / scale);
                    row.add(d, 0, ux / scale);
                    row.add(c2, 0, -ux / scale);
                    row.add(d, 1, uy / scale);
                    row.add(c2, 1, -uy / scale);
                }
                break;
            }
            case ConstraintType::EqualRadius: {
                const int count = static_cast<int>(system.circleRadius.size());
                if (constraint.entity < 0 || constraint.entity >= count ||
                    constraint.entity2 < 0 || constraint.entity2 >= count) {
                    return false;
                }
                const int r1 = system.circleRadius[constraint.entity];
                const int r2 = system.circleRadius[constraint.entity2];
                row.residual = x[static_cast<std::size_t>(r1)] - x[static_cast<std::size_t>(r2)];
                row.gradient.emplace_back(r1, 1.0);
                row.gradient.emplace_back(r2, -1.0);
                break;
            }
            case ConstraintType::Concentric:
            case ConstraintType::Coincident: {
                int a = -2;
                int b = -2;
                if (constraint.type == ConstraintType::Concentric) {
                    const int count = static_cast<int>(system.circleCenter.size());
                    if (constraint.entity >= 0 && constraint.entity < count &&
                        constraint.entity2 >= 0 && constraint.entity2 < count) {
                        a = system.circleCenter[constraint.entity];
                        b = system.circleCenter[constraint.entity2];
                    }
                } else {
                    a = variableOf(system, constraint.a);
                    b = variableOf(system, constraint.b);
                }
                if (a == -2 || b == -2) {
                    return false;
                }
                // Two residuals: one per axis.
                for (int axis = 0; axis < 2; ++axis) {
                    Row part;
                    part.residual = coordinate(x, b, axis) - coordinate(x, a, axis);
                    if (a != b) {
                        part.add(b, axis, 1.0);
                        part.add(a, axis, -1.0);
                    }
                    if (axis == 0) {
                        rows.push_back(std::move(part));
                    } else {
                        row = std::move(part);
                    }
                }
                break;
            }
            case ConstraintType::PointOnLine: {
                const int p = variableOf(system, constraint.a);
                if (!onLine || p == -2) {
                    return false;
                }
                const int a = system.lineStart[constraint.entity];
                const int b = system.lineEnd[constraint.entity];
                const double ux = coordinate(x, b, 0) - coordinate(x, a, 0);
                const double uy = coordinate(x, b, 1) - coordinate(x, a, 1);
                const double length = std::max(std::hypot(ux, uy), 1e-12);
                const double nx = -uy / length, ny = ux / length;
                const double px = coordinate(x, p, 0) - coordinate(x, a, 0);
                const double py = coordinate(x, p, 1) - coordinate(x, a, 1);
                // Distance of the point from the line; moving an end of the
                // line moves the foot in proportion to how near it is.
                const double t = (px * ux + py * uy) / (length * length);
                row.residual = px * nx + py * ny;
                if (p != a && p != b) {
                    row.add(p, 0, nx);
                    row.add(p, 1, ny);
                    row.add(a, 0, -nx * (1.0 - t));
                    row.add(a, 1, -ny * (1.0 - t));
                    row.add(b, 0, -nx * t);
                    row.add(b, 1, -ny * t);
                }
                break;
            }
            case ConstraintType::Tangent: {
                if (!onLine || constraint.entity2 < 0 ||
                    constraint.entity2 >= static_cast<int>(system.circleRadius.size())) {
                    return false;
                }
                const int a = system.lineStart[constraint.entity];
                const int b = system.lineEnd[constraint.entity];
                const int centre = system.circleCenter[constraint.entity2];
                const int r = system.circleRadius[constraint.entity2];
                const double ux = coordinate(x, b, 0) - coordinate(x, a, 0);
                const double uy = coordinate(x, b, 1) - coordinate(x, a, 1);
                const double wx = coordinate(x, centre, 0) - coordinate(x, a, 0);
                const double wy = coordinate(x, centre, 1) - coordinate(x, a, 1);
                const double length = std::max(std::hypot(ux, uy), 1e-12);
                // Signed distance of the centre from the line; the centre stays on
                // its side. The line length is treated as constant within a step.
                const double s = signs.sign[c] / length;
                row.residual = s * (ux * wy - uy * wx) - x[static_cast<std::size_t>(r)];
                row.add(b, 0, s * wy);
                row.add(b, 1, -s * wx);
                row.add(a, 0, s * (-wy + uy));
                row.add(a, 1, s * (wx - ux));
                row.add(centre, 0, -s * uy);
                row.add(centre, 1, s * ux);
                row.gradient.emplace_back(r, -1.0);
                break;
            }
            case ConstraintType::Distance: {
                const int a = variableOf(system, constraint.a);
                const int b = variableOf(system, constraint.b);
                if (a == -2 || b == -2) {
                    return false;
                }
                addDistance(row, x, b, a, 1.0);
                row.residual -= constraint.value;
                break;
            }
            case ConstraintType::LineDistance: {
                const int p = variableOf(system, constraint.a);
                if (!onLine || p == -2) {
                    return false;
                }
                const int a = system.lineStart[constraint.entity];
                const int b = system.lineEnd[constraint.entity];
                const double ux = coordinate(x, b, 0) - coordinate(x, a, 0);
                const double uy = coordinate(x, b, 1) - coordinate(x, a, 1);
                const double length = std::max(std::hypot(ux, uy), 1e-12);
                const double s = signs.sign[c];
                const double nx = -s * uy / length, ny = s * ux / length;
                const double px = coordinate(x, p, 0) - coordinate(x, a, 0);
                const double py = coordinate(x, p, 1) - coordinate(x, a, 1);
                // As PointOnLine, with the point kept 'value' away on its side.
                const double t = (px * ux + py * uy) / (length * length);
                row.residual = px * nx + py * ny - constraint.value;
                row.add(p, 0, nx);
                row.add(p, 1, ny);
                row.add(a, 0, -nx * (1.0 - t));
                row.add(a, 1, -ny * (1.0 - t));
                row.add(b, 0, -nx * t);
                row.add(b, 1, -ny * t);
                break;
            }
            case ConstraintType::EdgeDistance: {
                const int p = variableOf(system, constraint.a);
                const double length = std::hypot(constraint.axis.x, constraint.axis.y);
                if (p == -2 || length <= 1e-12) {
                    return false;
                }
                // The edge does not move: only the point does, square to it.
                const double s = signs.sign[c];
                const double nx = -s * constraint.axis.y / length, ny = s * constraint.axis.x / length;
                row.residual = (coordinate(x, p, 0) - constraint.b.at.x) * nx +
                               (coordinate(x, p, 1) - constraint.b.at.y) * ny - constraint.value;
                row.add(p, 0, nx);
                row.add(p, 1, ny);
                break;
            }
            case ConstraintType::EdgeAngle: {
                if (!onLine || std::hypot(constraint.axis.x, constraint.axis.y) <= 1e-12) {
                    return false;
                }
                const int a = system.lineStart[constraint.entity];
                const int b = system.lineEnd[constraint.entity];
                const double s1 = (constraint.sector & 1) != 0 ? -1.0 : 1.0;
                const double s2 = (constraint.sector & 2) != 0 ? -1.0 : 1.0;
                const double ux = s1 * (coordinate(x, b, 0) - coordinate(x, a, 0));
                const double uy = s1 * (coordinate(x, b, 1) - coordinate(x, a, 1));
                const double vx = s2 * constraint.axis.x, vy = s2 * constraint.axis.y;
                const double uu = std::max(ux * ux + uy * uy, 1e-24);
                // As Angle, with a second direction that stays where it is.
                const double turn = signs.sign[c];
                const double scale = std::sqrt(uu);
                const double angle = std::atan2(ux * vy - uy * vx, ux * vx + uy * vy);
                row.residual = scale * (turn * angle - constraint.value * kDegree);
                const double k1 = -turn * scale * s1 / uu;
                row.add(b, 0, k1 * -uy);
                row.add(b, 1, k1 * ux);
                row.add(a, 0, k1 * uy);
                row.add(a, 1, k1 * -ux);
                break;
            }
            case ConstraintType::Angle: {
                const bool onSecond = constraint.entity2 >= 0 &&
                                      constraint.entity2 < static_cast<int>(sketch.lines.size());
                if (!onLine || !onSecond) {
                    return false;
                }
                const int a = system.lineStart[constraint.entity];
                const int b = system.lineEnd[constraint.entity];
                const int c2 = system.lineStart[constraint.entity2];
                const int d = system.lineEnd[constraint.entity2];
                const double s1 = (constraint.sector & 1) != 0 ? -1.0 : 1.0;
                const double s2 = (constraint.sector & 2) != 0 ? -1.0 : 1.0;
                const double ux = s1 * (coordinate(x, b, 0) - coordinate(x, a, 0));
                const double uy = s1 * (coordinate(x, b, 1) - coordinate(x, a, 1));
                const double vx = s2 * (coordinate(x, d, 0) - coordinate(x, c2, 0));
                const double vy = s2 * (coordinate(x, d, 1) - coordinate(x, c2, 1));
                const double uu = std::max(ux * ux + uy * uy, 1e-24);
                const double vv = std::max(vx * vx + vy * vy, 1e-24);
                // The turn from the first direction to the second keeps the
                // way round it started with. Scaled by the longer line, so
                // the residual is a distance like the others.
                const double turn = signs.sign[c];
                const double scale = std::sqrt(std::max(uu, vv));
                const double angle = std::atan2(ux * vy - uy * vx, ux * vx + uy * vy);
                row.residual = scale * (turn * angle - constraint.value * kDegree);
                const double k1 = -turn * scale * s1 / uu;  // d(angle)/d(first direction)
                const double k2 = turn * scale * s2 / vv;
                row.add(b, 0, k1 * -uy);
                row.add(b, 1, k1 * ux);
                row.add(a, 0, k1 * uy);
                row.add(a, 1, k1 * -ux);
                row.add(d, 0, k2 * -vy);
                row.add(d, 1, k2 * vx);
                row.add(c2, 0, k2 * vy);
                row.add(c2, 1, k2 * -vx);
                break;
            }
            case ConstraintType::Radius: {
                if (constraint.entity < 0 ||
                    constraint.entity >= static_cast<int>(system.arcCenter.size())) {
                    return false;
                }
                addDistance(row, x, system.arcStart[constraint.entity],
                            system.arcCenter[constraint.entity], 1.0);
                row.residual -= constraint.value;
                break;
            }
            case ConstraintType::TangentArc: {
                if (!onLine || constraint.entity2 < 0 ||
                    constraint.entity2 >= static_cast<int>(system.arcCenter.size())) {
                    return false;
                }
                const int a = system.lineStart[constraint.entity];
                const int b = system.lineEnd[constraint.entity];
                const int centre = system.arcCenter[constraint.entity2];
                const double ux = coordinate(x, b, 0) - coordinate(x, a, 0);
                const double uy = coordinate(x, b, 1) - coordinate(x, a, 1);
                const double wx = coordinate(x, centre, 0) - coordinate(x, a, 0);
                const double wy = coordinate(x, centre, 1) - coordinate(x, a, 1);
                const double length = std::max(std::hypot(ux, uy), 1e-12);
                const int touch = signs.touch[c];
                if (touch != kNoTouch) {
                    const double px = coordinate(x, touch, 0) - coordinate(x, centre, 0);
                    const double py = coordinate(x, touch, 1) - coordinate(x, centre, 1);
                    row.residual = (ux * px + uy * py) / length;
                    row.add(b, 0, px / length);
                    row.add(b, 1, py / length);
                    row.add(a, 0, -px / length);
                    row.add(a, 1, -py / length);
                    row.add(touch, 0, ux / length);
                    row.add(touch, 1, uy / length);
                    row.add(centre, 0, -ux / length);
                    row.add(centre, 1, -uy / length);
                    break;
                }
                const double s = signs.sign[c] / length;
                row.residual = s * (ux * wy - uy * wx);
                row.add(b, 0, s * wy);
                row.add(b, 1, -s * wx);
                row.add(a, 0, s * (-wy + uy));
                row.add(a, 1, s * (wx - ux));
                row.add(centre, 0, -s * uy);
                row.add(centre, 1, s * ux);
                // Minus the radius: the distance from the centre to the arc start.
                addDistance(row, x, system.arcStart[constraint.entity2], centre, -1.0);
                break;
            }
        }
        rows.push_back(std::move(row));
    }
    // Every arc keeps both ends at the same distance from its centre.
    for (std::size_t i = 0; i < system.arcCenter.size(); ++i) {
        Row row;
        addDistance(row, x, system.arcStart[i], system.arcCenter[i], 1.0);
        addDistance(row, x, system.arcEnd[i], system.arcCenter[i], -1.0);
        rows.push_back(std::move(row));
    }
    return true;
}

// Solves the dense system A y = b in place by Gaussian elimination with
// partial pivoting. A is n x n, row-major.
bool solveLinear(std::vector<double>& a, std::vector<double>& b, std::size_t n) {
    for (std::size_t column = 0; column < n; ++column) {
        std::size_t pivot = column;
        for (std::size_t row = column + 1; row < n; ++row) {
            if (std::abs(a[row * n + column]) > std::abs(a[pivot * n + column])) {
                pivot = row;
            }
        }
        if (std::abs(a[pivot * n + column]) < 1e-14) {
            return false;
        }
        if (pivot != column) {
            for (std::size_t k = 0; k < n; ++k) {
                std::swap(a[column * n + k], a[pivot * n + k]);
            }
            std::swap(b[column], b[pivot]);
        }
        for (std::size_t row = column + 1; row < n; ++row) {
            const double factor = a[row * n + column] / a[column * n + column];
            if (factor == 0.0) {
                continue;
            }
            for (std::size_t k = column; k < n; ++k) {
                a[row * n + k] -= factor * a[column * n + k];
            }
            b[row] -= factor * b[column];
        }
    }
    for (std::size_t i = n; i-- > 0;) {
        double sum = b[i];
        for (std::size_t k = i + 1; k < n; ++k) {
            sum -= a[i * n + k] * b[k];
        }
        b[i] = sum / a[i * n + i];
    }
    return true;
}

}  // namespace

Point2 pointOf(const Sketch& sketch, const PointRef& ref) {
    const auto line = [&]() -> const SketchLine* {
        return ref.index >= 0 && ref.index < static_cast<int>(sketch.lines.size())
                   ? &sketch.lines[static_cast<std::size_t>(ref.index)]
                   : nullptr;
    };
    switch (ref.kind) {
        case PointKind::Origin:
            break;
        case PointKind::Fixed:
            return ref.at;
        case PointKind::LineStart:
            if (const SketchLine* l = line()) return l->a;
            break;
        case PointKind::LineEnd:
            if (const SketchLine* l = line()) return l->b;
            break;
        case PointKind::CircleCenter:
            if (ref.index >= 0 && ref.index < static_cast<int>(sketch.circles.size())) {
                return sketch.circles[static_cast<std::size_t>(ref.index)].center;
            }
            break;
        case PointKind::ArcStart:
        case PointKind::ArcEnd:
        case PointKind::ArcCenter:
            if (ref.index >= 0 && ref.index < static_cast<int>(sketch.arcs.size())) {
                const SketchArc& arc = sketch.arcs[static_cast<std::size_t>(ref.index)];
                return ref.kind == PointKind::ArcStart ? arc.a
                       : ref.kind == PointKind::ArcEnd ? arc.b
                                                       : arc.center;
            }
            break;
    }
    return {0.0, 0.0};
}

double measure(const Sketch& sketch, const SketchConstraint& dimension) {
    switch (dimension.type) {
        case ConstraintType::Length:
            if (dimension.entity >= 0 && dimension.entity < static_cast<int>(sketch.lines.size())) {
                const SketchLine& line = sketch.lines[static_cast<std::size_t>(dimension.entity)];
                return std::hypot(line.b.x - line.a.x, line.b.y - line.a.y);
            }
            break;
        case ConstraintType::Diameter:
            if (dimension.entity >= 0 &&
                dimension.entity < static_cast<int>(sketch.circles.size())) {
                return 2.0 * sketch.circles[static_cast<std::size_t>(dimension.entity)].radius;
            }
            break;
        case ConstraintType::DistanceX:
            return std::abs(pointOf(sketch, dimension.b).x - pointOf(sketch, dimension.a).x);
        case ConstraintType::DistanceY:
            return std::abs(pointOf(sketch, dimension.b).y - pointOf(sketch, dimension.a).y);
        case ConstraintType::Radius:
            if (dimension.entity >= 0 && dimension.entity < static_cast<int>(sketch.arcs.size())) {
                return radiusOf(sketch.arcs[static_cast<std::size_t>(dimension.entity)]);
            }
            break;
        case ConstraintType::Distance: {
            const Point2 a = pointOf(sketch, dimension.a), b = pointOf(sketch, dimension.b);
            return std::hypot(b.x - a.x, b.y - a.y);
        }
        case ConstraintType::LineDistance:
            if (dimension.entity >= 0 && dimension.entity < static_cast<int>(sketch.lines.size())) {
                const SketchLine& line = sketch.lines[static_cast<std::size_t>(dimension.entity)];
                const Point2 p = pointOf(sketch, dimension.a);
                const double ux = line.b.x - line.a.x, uy = line.b.y - line.a.y;
                const double length = std::hypot(ux, uy);
                if (length > 1e-12) {
                    return std::abs(ux * (p.y - line.a.y) - uy * (p.x - line.a.x)) / length;
                }
            }
            break;
        case ConstraintType::EdgeDistance: {
            const Point2 p = pointOf(sketch, dimension.a);
            const double length = std::hypot(dimension.axis.x, dimension.axis.y);
            if (length > 1e-12) {
                return std::abs(dimension.axis.x * (p.y - dimension.b.at.y) -
                                dimension.axis.y * (p.x - dimension.b.at.x)) / length;
            }
            break;
        }
        case ConstraintType::Angle:
        case ConstraintType::EdgeAngle: {
            SketchLine first, second;
            if (angleLines(sketch, dimension, first, second)) {
                const double s1 = (dimension.sector & 1) != 0 ? -1.0 : 1.0;
                const double s2 = (dimension.sector & 2) != 0 ? -1.0 : 1.0;
                const double ux = s1 * (first.b.x - first.a.x), uy = s1 * (first.b.y - first.a.y);
                const double vx = s2 * (second.b.x - second.a.x), vy = s2 * (second.b.y - second.a.y);
                return std::abs(std::atan2(ux * vy - uy * vx, ux * vx + uy * vy)) / kDegree;
            }
            break;
        }
        default:
            break;
    }
    return 0.0;
}

std::optional<Point2> lineIntersection(const SketchLine& first, const SketchLine& second) {
    const double ux = first.b.x - first.a.x, uy = first.b.y - first.a.y;
    const double vx = second.b.x - second.a.x, vy = second.b.y - second.a.y;
    const double cross = ux * vy - uy * vx;
    if (std::abs(cross) <= 1e-9 * std::max(1.0, std::hypot(ux, uy) * std::hypot(vx, vy))) {
        return std::nullopt;
    }
    const double t = ((second.a.x - first.a.x) * vy - (second.a.y - first.a.y) * vx) / cross;
    return Point2{first.a.x + ux * t, first.a.y + uy * t};
}

std::optional<Point2> lineIntersection(const Sketch& sketch, int line1, int line2) {
    const int count = static_cast<int>(sketch.lines.size());
    if (line1 < 0 || line2 < 0 || line1 >= count || line2 >= count) {
        return std::nullopt;
    }
    return lineIntersection(sketch.lines[static_cast<std::size_t>(line1)],
                            sketch.lines[static_cast<std::size_t>(line2)]);
}

int angleSector(const SketchLine& first, const SketchLine& second, const Point2& near) {
    const auto meet = lineIntersection(first, second);
    if (!meet) {
        return 0;
    }
    const double ux = first.b.x - first.a.x, uy = first.b.y - first.a.y;
    const double vx = second.b.x - second.a.x, vy = second.b.y - second.a.y;
    const double wx = near.x - meet->x, wy = near.y - meet->y;
    // near = meet + alpha * u + beta * v; the signs name the sector.
    const double cross = ux * vy - uy * vx;
    const double alpha = (wx * vy - wy * vx) / cross;
    const double beta = (ux * wy - uy * wx) / cross;
    return (alpha < 0.0 ? 1 : 0) | (beta < 0.0 ? 2 : 0);
}

int angleSector(const Sketch& sketch, int line1, int line2, const Point2& near) {
    const int count = static_cast<int>(sketch.lines.size());
    if (line1 < 0 || line2 < 0 || line1 >= count || line2 >= count) {
        return 0;
    }
    return angleSector(sketch.lines[static_cast<std::size_t>(line1)],
                       sketch.lines[static_cast<std::size_t>(line2)], near);
}

bool angleLines(const Sketch& sketch, const SketchConstraint& dimension, SketchLine& first,
                SketchLine& second) {
    const int count = static_cast<int>(sketch.lines.size());
    if (dimension.entity < 0 || dimension.entity >= count) {
        return false;
    }
    first = sketch.lines[static_cast<std::size_t>(dimension.entity)];
    if (dimension.type == ConstraintType::Angle) {
        if (dimension.entity2 < 0 || dimension.entity2 >= count) {
            return false;
        }
        second = sketch.lines[static_cast<std::size_t>(dimension.entity2)];
        return true;
    }
    if (dimension.type == ConstraintType::EdgeAngle) {
        second = {dimension.b.at, {dimension.b.at.x + dimension.axis.x, dimension.b.at.y + dimension.axis.y}};
        return true;
    }
    return false;
}

void updateDriven(Sketch& sketch) {
    for (SketchConstraint& constraint : sketch.constraints) {
        if (constraint.isDimension() && constraint.driven) {
            constraint.value = measure(sketch, constraint);
        }
    }
}

void scaleSketch(Sketch& sketch, double factor) {
    const auto scale = [factor](Point2& p) {
        p.x *= factor;
        p.y *= factor;
    };
    for (SketchLine& line : sketch.lines) {
        scale(line.a);
        scale(line.b);
    }
    for (SketchCircle& circle : sketch.circles) {
        scale(circle.center);
        circle.radius *= factor;
    }
    for (SketchArc& arc : sketch.arcs) {
        scale(arc.center);
        scale(arc.a);
        scale(arc.b);
    }
    for (SketchConstraint& constraint : sketch.constraints) {
        scale(constraint.label);
        scale(constraint.a.at);
        scale(constraint.b.at);
        scale(constraint.axis);
        if (constraint.isDimension() && constraint.type != ConstraintType::Angle) {
            constraint.value *= factor;
        }
    }
}

namespace {

// What a drag holds on to while the rest of the sketch adapts.
struct Pins {
    std::vector<PointRef> points;
    int circle = -1;  // circle whose radius is held
};

constexpr double kPinnedWeight = 1e-6;

// The side each signed constraint starts on: a distance dimension keeps its
// points on the sides they are on, a tangent line stays on its side of the
// circle, an angle keeps its way round.
Signs makeSigns(const Sketch& sketch, const System& system) {
    Signs signs;
    for (const SketchConstraint& constraint : sketch.constraints) {
        double sign = 1.0;
        if (constraint.type == ConstraintType::DistanceX) {
            sign = pointOf(sketch, constraint.b).x < pointOf(sketch, constraint.a).x ? -1.0 : 1.0;
        } else if (constraint.type == ConstraintType::DistanceY) {
            sign = pointOf(sketch, constraint.b).y < pointOf(sketch, constraint.a).y ? -1.0 : 1.0;
        } else if (constraint.type == ConstraintType::Tangent &&
                   constraint.entity >= 0 &&
                   constraint.entity < static_cast<int>(sketch.lines.size()) &&
                   constraint.entity2 >= 0 &&
                   constraint.entity2 < static_cast<int>(sketch.circles.size())) {
            const SketchLine& line = sketch.lines[static_cast<std::size_t>(constraint.entity)];
            const Point2& centre = sketch.circles[static_cast<std::size_t>(constraint.entity2)].center;
            const double cross = (line.b.x - line.a.x) * (centre.y - line.a.y) -
                                 (line.b.y - line.a.y) * (centre.x - line.a.x);
            sign = cross < 0.0 ? -1.0 : 1.0;
        } else if (constraint.type == ConstraintType::TangentArc &&
                   constraint.entity >= 0 &&
                   constraint.entity < static_cast<int>(sketch.lines.size()) &&
                   constraint.entity2 >= 0 &&
                   constraint.entity2 < static_cast<int>(sketch.arcs.size())) {
            const SketchLine& line = sketch.lines[static_cast<std::size_t>(constraint.entity)];
            const Point2& centre = sketch.arcs[static_cast<std::size_t>(constraint.entity2)].center;
            const double cross = (line.b.x - line.a.x) * (centre.y - line.a.y) -
                                 (line.b.y - line.a.y) * (centre.x - line.a.x);
            sign = cross < 0.0 ? -1.0 : 1.0;
        }
        if (constraint.type == ConstraintType::LineDistance && constraint.entity >= 0 &&
            constraint.entity < static_cast<int>(sketch.lines.size())) {
            const SketchLine& line = sketch.lines[static_cast<std::size_t>(constraint.entity)];
            const Point2 p = pointOf(sketch, constraint.a);
            const double cross = (line.b.x - line.a.x) * (p.y - line.a.y) -
                                 (line.b.y - line.a.y) * (p.x - line.a.x);
            sign = cross < 0.0 ? -1.0 : 1.0;
        } else if (constraint.type == ConstraintType::EdgeDistance) {
            const Point2 p = pointOf(sketch, constraint.a);
            const double cross = constraint.axis.x * (p.y - constraint.b.at.y) -
                                 constraint.axis.y * (p.x - constraint.b.at.x);
            sign = cross < 0.0 ? -1.0 : 1.0;
        } else if (SketchLine first, second; angleLines(sketch, constraint, first, second)) {
            const double flip = ((constraint.sector & 1) != 0) != ((constraint.sector & 2) != 0)
                                    ? -1.0 : 1.0;
            const double cross = (first.b.x - first.a.x) * (second.b.y - second.a.y) -
                                 (first.b.y - first.a.y) * (second.b.x - second.a.x);
            sign = flip * cross < 0.0 ? -1.0 : 1.0;
        }
        signs.sign.push_back(sign);

        int touch = kNoTouch;
        if (constraint.type == ConstraintType::TangentArc && constraint.entity >= 0 &&
            constraint.entity < static_cast<int>(system.lineStart.size()) &&
            constraint.entity2 >= 0 &&
            constraint.entity2 < static_cast<int>(system.arcStart.size())) {
            const int lineA = system.lineStart[constraint.entity];
            const int lineB = system.lineEnd[constraint.entity];
            for (const int end : {system.arcStart[constraint.entity2],
                                  system.arcEnd[constraint.entity2]}) {
                if (end == lineA || end == lineB) {
                    touch = end;
                }
            }
        }
        signs.touch.push_back(touch);
    }
    return signs;
}

bool solveWith(Sketch& sketch, double tolerance, const Pins* pins) {
    if (sketch.constraints.empty() && sketch.arcs.empty()) {
        return true;
    }
    for (const SketchConstraint& constraint : sketch.constraints) {
        if (constraint.isDimension() && !constraint.driven && constraint.value <= 0.0) {
            return false;
        }
    }

    System system = buildSystem(sketch);
    std::vector<double>& x = system.x;
    struct ConstantsScope {
        explicit ConstantsScope(const std::vector<Point2>* constants) { g_constants = constants; }
        ~ConstantsScope() { g_constants = nullptr; }
    } constantsScope(&system.constants);

    // Held variables get a tiny weight, so the solver moves everything else
    // first and gives way on them only when nothing else can.
    std::vector<double> weight(x.size(), 1.0);
    if (pins != nullptr) {
        for (const PointRef& ref : pins->points) {
            const int variable = variableOf(system, ref);
            if (variable >= 0) {
                weight[static_cast<std::size_t>(variable)] = kPinnedWeight;
                weight[static_cast<std::size_t>(variable) + 1] = kPinnedWeight;
            }
        }
        if (pins->circle >= 0 && pins->circle < static_cast<int>(system.circleRadius.size())) {
            weight[static_cast<std::size_t>(system.circleRadius[pins->circle])] = kPinnedWeight;
        }
    }

    const Signs signs = makeSigns(sketch, system);

    std::vector<Row> rows;
    bool converged = false;
    for (int iteration = 0; iteration < 100; ++iteration) {
        if (!evaluate(sketch, system, x, signs, rows)) {
            return false;
        }
        double worst = 0.0;
        for (const Row& row : rows) {
            worst = std::max(worst, std::abs(row.residual));
        }
        if (worst < tolerance) {
            converged = true;
            break;
        }

        // Minimum-norm step: (J J^T + damping) y = -r, dx = J^T y.
        const std::size_t m = rows.size();
        std::vector<double> normal(m * m, 0.0);
        std::vector<double> rhs(m, 0.0);
        for (std::size_t i = 0; i < m; ++i) {
            rhs[i] = -rows[i].residual;
            for (std::size_t j = i; j < m; ++j) {
                double sum = 0.0;
                for (const auto& [vi, di] : rows[i].gradient) {
                    for (const auto& [vj, dj] : rows[j].gradient) {
                        if (vi == vj) {
                            sum += di * dj * weight[static_cast<std::size_t>(vi)];
                        }
                    }
                }
                normal[i * m + j] = sum;
                normal[j * m + i] = sum;
            }
            normal[i * m + i] += 1e-10;
        }
        if (!solveLinear(normal, rhs, m)) {
            return false;
        }
        for (std::size_t i = 0; i < m; ++i) {
            for (const auto& [variable, derivative] : rows[i].gradient) {
                x[static_cast<std::size_t>(variable)] +=
                    weight[static_cast<std::size_t>(variable)] * derivative * rhs[i];
            }
        }
    }
    if (!converged) {
        return false;
    }
    for (const int radius : system.circleRadius) {
        if (x[static_cast<std::size_t>(radius)] <= 0.0) {
            return false;
        }
    }

    // Write the solution back.
    const auto point = [&](int variable) {
        return Point2{coordinate(x, variable, 0), coordinate(x, variable, 1)};
    };
    for (std::size_t i = 0; i < sketch.lines.size(); ++i) {
        sketch.lines[i].a = point(system.lineStart[i]);
        sketch.lines[i].b = point(system.lineEnd[i]);
    }
    for (std::size_t i = 0; i < sketch.circles.size(); ++i) {
        sketch.circles[i].center = point(system.circleCenter[i]);
        sketch.circles[i].radius = x[static_cast<std::size_t>(system.circleRadius[i])];
    }
    for (std::size_t i = 0; i < sketch.arcs.size(); ++i) {
        sketch.arcs[i].center = point(system.arcCenter[i]);
        sketch.arcs[i].a = point(system.arcStart[i]);
        sketch.arcs[i].b = point(system.arcEnd[i]);
    }
    updateDriven(sketch);
    return true;
}

}  // namespace

SketchState analyze(const Sketch& sketch) {
    SketchState state;
    state.lines.assign(sketch.lines.size(), false);
    state.circles.assign(sketch.circles.size(), false);
    state.arcs.assign(sketch.arcs.size(), false);

    const System system = buildSystem(sketch);
    struct ConstantsScope {
        explicit ConstantsScope(const std::vector<Point2>* constants) { g_constants = constants; }
        ~ConstantsScope() { g_constants = nullptr; }
    } constantsScope(&system.constants);
    const std::size_t n = system.x.size();
    std::vector<Row> rows;
    if (!evaluate(sketch, system, system.x, makeSigns(sketch, system), rows)) {
        state.valid = false;
        state.freedom = static_cast<int>(n);
        return state;
    }

    // The constraints as a matrix, one row each, brought to reduced row
    // echelon form. Its rank is how many of the unknowns the constraints
    // settle; an unknown is settled on its own when a row is left that names
    // it and nothing else.
    const std::size_t m = rows.size();
    std::vector<double> matrix(m * n, 0.0);
    for (std::size_t r = 0; r < m; ++r) {
        double largest = 0.0;
        for (const auto& [variable, derivative] : rows[r].gradient) {
            matrix[r * n + static_cast<std::size_t>(variable)] += derivative;
        }
        for (std::size_t c = 0; c < n; ++c) {
            largest = std::max(largest, std::abs(matrix[r * n + c]));
        }
        if (largest > 0.0) {
            for (std::size_t c = 0; c < n; ++c) {
                matrix[r * n + c] /= largest;
            }
        }
    }
    constexpr double kZero = 1e-7;
    std::vector<int> pivotRow(n, -1);
    std::size_t rank = 0;
    for (std::size_t c = 0; c < n && rank < m; ++c) {
        std::size_t best = rank;
        for (std::size_t r = rank + 1; r < m; ++r) {
            if (std::abs(matrix[r * n + c]) > std::abs(matrix[best * n + c])) {
                best = r;
            }
        }
        if (std::abs(matrix[best * n + c]) <= kZero) {
            continue;
        }
        for (std::size_t k = 0; k < n; ++k) {
            std::swap(matrix[rank * n + k], matrix[best * n + k]);
        }
        const double pivot = matrix[rank * n + c];
        for (std::size_t k = 0; k < n; ++k) {
            matrix[rank * n + k] /= pivot;
        }
        for (std::size_t r = 0; r < m; ++r) {
            const double factor = matrix[r * n + c];
            if (r == rank || std::abs(factor) <= 1e-14) {
                continue;
            }
            for (std::size_t k = 0; k < n; ++k) {
                matrix[r * n + k] -= factor * matrix[rank * n + k];
            }
        }
        pivotRow[c] = static_cast<int>(rank);
        ++rank;
    }
    state.freedom = static_cast<int>(n - rank);

    std::vector<bool> settled(n, false);
    for (std::size_t c = 0; c < n; ++c) {
        if (pivotRow[c] < 0) {
            continue;
        }
        bool alone = true;
        const std::size_t r = static_cast<std::size_t>(pivotRow[c]);
        for (std::size_t k = 0; k < n && alone; ++k) {
            alone = k == c || std::abs(matrix[r * n + k]) <= 1e-6;
        }
        settled[c] = alone;
    }
    // A point: both of its coordinates. Points on the origin never move.
    const auto point = [&](int variable) {
        if (variable == kFixed || variable <= kFirstConstant) {
            return true;
        }
        return settled[static_cast<std::size_t>(variable)] &&
               settled[static_cast<std::size_t>(variable) + 1];
    };
    for (std::size_t i = 0; i < sketch.lines.size(); ++i) {
        state.lines[i] = point(system.lineStart[i]) && point(system.lineEnd[i]);
    }
    for (std::size_t i = 0; i < sketch.circles.size(); ++i) {
        state.circles[i] = point(system.circleCenter[i]) &&
                           settled[static_cast<std::size_t>(system.circleRadius[i])];
    }
    for (std::size_t i = 0; i < sketch.arcs.size(); ++i) {
        state.arcs[i] = point(system.arcCenter[i]) && point(system.arcStart[i]) &&
                        point(system.arcEnd[i]);
    }
    return state;
}

bool solve(Sketch& sketch, double tolerance) {
    return solveWith(sketch, tolerance, nullptr);
}

bool dragPoint(Sketch& sketch, const PointRef& point, const Point2& target) {
    if (point.kind == PointKind::Origin) {
        return false;
    }
    const Point2 from = pointOf(sketch, point);
    if (near(from, {0.0, 0.0})) {
        return false;  // points on the origin stay there
    }
    Sketch moved = sketch;
    // Everything that sits on the dragged point moves with it.
    const auto follow = [&](Point2& p) {
        if (near(p, from)) {
            p = target;
        }
    };
    for (SketchLine& line : moved.lines) {
        follow(line.a);
        follow(line.b);
    }
    for (SketchCircle& circle : moved.circles) {
        follow(circle.center);
    }
    for (SketchArc& arc : moved.arcs) {
        follow(arc.center);
        follow(arc.a);
        follow(arc.b);
    }
    Pins pins;
    pins.points.push_back(point);
    if (!solveWith(moved, 1e-7, &pins)) {
        return false;
    }
    sketch = std::move(moved);
    return true;
}

bool dragLine(Sketch& sketch, int line, const Point2& delta) {
    if (line < 0 || line >= static_cast<int>(sketch.lines.size())) {
        return false;
    }
    const SketchLine original = sketch.lines[static_cast<std::size_t>(line)];
    if (near(original.a, {0.0, 0.0}) || near(original.b, {0.0, 0.0})) {
        return false;
    }
    Sketch moved = sketch;
    const auto follow = [&](Point2& p) {
        if (near(p, original.a) || near(p, original.b)) {
            p = {p.x + delta.x, p.y + delta.y};
        }
    };
    for (SketchLine& other : moved.lines) {
        follow(other.a);
        follow(other.b);
    }
    for (SketchCircle& circle : moved.circles) {
        follow(circle.center);
    }
    for (SketchArc& arc : moved.arcs) {
        follow(arc.center);
        follow(arc.a);
        follow(arc.b);
    }
    Pins pins;
    pins.points.push_back({PointKind::LineStart, line});
    pins.points.push_back({PointKind::LineEnd, line});
    if (!solveWith(moved, 1e-7, &pins)) {
        return false;
    }
    sketch = std::move(moved);
    return true;
}

bool dragCircle(Sketch& sketch, int circle, double radius) {
    if (circle < 0 || circle >= static_cast<int>(sketch.circles.size()) || radius <= 0.0) {
        return false;
    }
    Sketch moved = sketch;
    moved.circles[static_cast<std::size_t>(circle)].radius = radius;
    Pins pins;
    pins.circle = circle;
    if (!solveWith(moved, 1e-7, &pins)) {
        return false;
    }
    sketch = std::move(moved);
    return true;
}

bool takesFreedom(const Sketch& sketch, const SketchConstraint& dimension) {
    Sketch with = sketch;
    SketchConstraint driving = dimension;
    driving.driven = false;
    with.constraints.push_back(driving);
    const SketchState after = analyze(with);
    return after.valid && after.freedom < analyze(sketch).freedom;
}

}  // namespace ctrl3d::core
