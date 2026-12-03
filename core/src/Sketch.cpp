#include "ctrl3d/core/Sketch.h"

#include <algorithm>
#include <cmath>
#include <cstddef>

namespace ctrl3d::core {
namespace {

constexpr double kPi = 3.14159265358979323846;

bool near(const Point2& p, const Point2& q, double tolerance) {
    return std::hypot(p.x - q.x, p.y - q.y) <= tolerance;
}

double signedArea(const std::vector<Point2>& points) {
    double sum = 0.0;
    for (std::size_t i = 0; i < points.size(); ++i) {
        const Point2& p = points[i];
        const Point2& q = points[(i + 1) % points.size()];
        sum += p.x * q.y - q.x * p.y;
    }
    return sum / 2.0;
}

// A point on the boundary of the loop, used to test nesting.
Point2 boundaryPoint(const Loop& loop) {
    if (loop.isCircle) {
        return {loop.center.x + loop.radius, loop.center.y};
    }
    return loop.points.front();
}

bool contains(const Loop& loop, const Point2& p) {
    if (loop.isCircle) {
        return std::hypot(p.x - loop.center.x, p.y - loop.center.y) < loop.radius;
    }
    bool inside = false;
    const auto& pts = loop.points;
    for (std::size_t i = 0, j = pts.size() - 1; i < pts.size(); j = i++) {
        const bool crosses = (pts[i].y > p.y) != (pts[j].y > p.y);
        if (crosses &&
            p.x < (pts[j].x - pts[i].x) * (p.y - pts[i].y) / (pts[j].y - pts[i].y) + pts[i].x) {
            inside = !inside;
        }
    }
    return inside;
}

void orient(Loop& loop, bool counterClockwise) {
    if (loop.isCircle) {
        return;
    }
    if ((signedArea(loop.points) > 0.0) != counterClockwise) {
        std::reverse(loop.points.begin(), loop.points.end());
    }
}

}  // namespace

EntityKind firstEntityKind(ConstraintType type) {
    switch (type) {
        case ConstraintType::Horizontal:
        case ConstraintType::Vertical:
        case ConstraintType::Length:
        case ConstraintType::Parallel:
        case ConstraintType::Perpendicular:
        case ConstraintType::Equal:
        case ConstraintType::Tangent:
            return EntityKind::Line;
        case ConstraintType::Diameter:
        case ConstraintType::EqualRadius:
        case ConstraintType::Concentric:
            return EntityKind::Circle;
        case ConstraintType::DistanceX:
        case ConstraintType::DistanceY:
        case ConstraintType::Coincident:
            break;
    }
    return EntityKind::None;
}

EntityKind secondEntityKind(ConstraintType type) {
    switch (type) {
        case ConstraintType::Parallel:
        case ConstraintType::Perpendicular:
        case ConstraintType::Equal:
            return EntityKind::Line;
        case ConstraintType::EqualRadius:
        case ConstraintType::Concentric:
        case ConstraintType::Tangent:
            return EntityKind::Circle;
        default:
            break;
    }
    return EntityKind::None;
}

bool usesPoints(ConstraintType type) {
    return type == ConstraintType::DistanceX || type == ConstraintType::DistanceY ||
           type == ConstraintType::Coincident;
}

namespace {

// Drops constraints that use entity 'index' of the given kind and shifts
// higher indices down by one. isLine selects lines, otherwise circles.
void forgetEntity(Sketch& sketch, int index, bool isLine) {
    const EntityKind kind = isLine ? EntityKind::Line : EntityKind::Circle;
    const auto pointOnEntity = [&](const PointRef& ref) {
        const bool onLine = ref.kind == PointKind::LineStart || ref.kind == PointKind::LineEnd;
        const bool onCircle = ref.kind == PointKind::CircleCenter;
        return (isLine ? onLine : onCircle) ? ref.index : -1;
    };

    std::vector<SketchConstraint> kept;
    for (SketchConstraint c : sketch.constraints) {
        const bool first = firstEntityKind(c.type) == kind;
        const bool second = secondEntityKind(c.type) == kind;
        const bool points = usesPoints(c.type);
        if ((first && c.entity == index) || (second && c.entity2 == index)) {
            continue;
        }
        if (points && (pointOnEntity(c.a) == index || pointOnEntity(c.b) == index)) {
            continue;
        }
        if (first && c.entity > index) {
            --c.entity;
        }
        if (second && c.entity2 > index) {
            --c.entity2;
        }
        if (pointOnEntity(c.a) > index) {
            --c.a.index;
        }
        if (pointOnEntity(c.b) > index) {
            --c.b.index;
        }
        kept.push_back(c);
    }
    sketch.constraints = std::move(kept);
}

}  // namespace

void removeLine(Sketch& sketch, int index) {
    if (index < 0 || index >= static_cast<int>(sketch.lines.size())) {
        return;
    }
    sketch.lines.erase(sketch.lines.begin() + index);
    forgetEntity(sketch, index, true);
}

void removeCircle(Sketch& sketch, int index) {
    if (index < 0 || index >= static_cast<int>(sketch.circles.size())) {
        return;
    }
    sketch.circles.erase(sketch.circles.begin() + index);
    forgetEntity(sketch, index, false);
}

void removeConstraint(Sketch& sketch, int index) {
    if (index < 0 || index >= static_cast<int>(sketch.constraints.size())) {
        return;
    }
    sketch.constraints.erase(sketch.constraints.begin() + index);
}

double area(const Loop& loop) {
    if (loop.isCircle) {
        return kPi * loop.radius * loop.radius;
    }
    return std::abs(signedArea(loop.points));
}

std::vector<Loop> findLoops(const Sketch& sketch, double tolerance) {
    std::vector<Loop> loops;
    const auto& lines = sketch.lines;
    std::vector<bool> used(lines.size(), false);

    for (std::size_t first = 0; first < lines.size(); ++first) {
        if (used[first] || near(lines[first].a, lines[first].b, tolerance)) {
            continue;
        }
        used[first] = true;
        std::vector<Point2> points = {lines[first].a, lines[first].b};
        const Point2 start = lines[first].a;
        Point2 current = lines[first].b;
        bool closed = false;

        while (true) {
            if (points.size() >= 4 && near(current, start, tolerance)) {
                closed = true;
                break;
            }
            bool advanced = false;
            for (std::size_t j = 0; j < lines.size(); ++j) {
                if (used[j] || near(lines[j].a, lines[j].b, tolerance)) {
                    continue;
                }
                if (near(lines[j].a, current, tolerance)) {
                    current = lines[j].b;
                } else if (near(lines[j].b, current, tolerance)) {
                    current = lines[j].a;
                } else {
                    continue;
                }
                used[j] = true;
                points.push_back(current);
                advanced = true;
                break;
            }
            if (!advanced) {
                break;
            }
        }

        if (closed) {
            points.pop_back();  // the last point repeats the first
            Loop loop;
            loop.points = std::move(points);
            if (area(loop) > tolerance) {
                loops.push_back(std::move(loop));
            }
        }
    }

    for (const SketchCircle& circle : sketch.circles) {
        if (circle.radius > tolerance) {
            Loop loop;
            loop.isCircle = true;
            loop.center = circle.center;
            loop.radius = circle.radius;
            loops.push_back(loop);
        }
    }
    return loops;
}

std::vector<Profile> findProfiles(const Sketch& sketch, double tolerance) {
    const std::vector<Loop> loops = findLoops(sketch, tolerance);

    // depth[i] = number of other loops that contain loop i.
    std::vector<int> depth(loops.size(), 0);
    for (std::size_t i = 0; i < loops.size(); ++i) {
        const Point2 p = boundaryPoint(loops[i]);
        for (std::size_t j = 0; j < loops.size(); ++j) {
            if (i != j && contains(loops[j], p)) {
                ++depth[i];
            }
        }
    }

    std::vector<Profile> profiles;
    for (std::size_t i = 0; i < loops.size(); ++i) {
        if (depth[i] % 2 != 0) {
            continue;  // a hole, attached to its parent below
        }
        Profile profile;
        profile.outer = loops[i];
        orient(profile.outer, true);
        for (std::size_t j = 0; j < loops.size(); ++j) {
            if (depth[j] == depth[i] + 1 && contains(loops[i], boundaryPoint(loops[j]))) {
                Loop hole = loops[j];
                orient(hole, false);
                profile.holes.push_back(std::move(hole));
            }
        }
        profiles.push_back(std::move(profile));
    }
    return profiles;
}

}  // namespace ctrl3d::core
