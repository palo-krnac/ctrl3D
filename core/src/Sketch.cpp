#include "ctrl3d/core/Sketch.h"

#include <algorithm>
#include <cmath>
#include <cstddef>

namespace ctrl3d::core {

std::array<double, 3> SketchFrame::point(const Point2& p, double height) const {
    std::array<double, 3> result{};
    for (std::size_t i = 0; i < 3; ++i) {
        result[i] = origin[i] + p.x * x[i] + p.y * y[i] + height * normal[i];
    }
    return result;
}

Point2 SketchFrame::project(const std::array<double, 3>& point) const {
    Point2 result{0.0, 0.0};
    for (std::size_t i = 0; i < 3; ++i) {
        result.x += (point[i] - origin[i]) * x[i];
        result.y += (point[i] - origin[i]) * y[i];
    }
    return result;
}

double SketchFrame::height(const std::array<double, 3>& point) const {
    double result = 0.0;
    for (std::size_t i = 0; i < 3; ++i) {
        result += (point[i] - origin[i]) * normal[i];
    }
    return result;
}

std::optional<SketchFrame> makeFrame(const std::array<double, 3>& origin,
                                     const std::array<double, 3>& x,
                                     const std::array<double, 3>& y) {
    const auto dot = [](const std::array<double, 3>& a, const std::array<double, 3>& b) {
        return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    };
    const auto unit = [&](std::array<double, 3>& v) {
        const double length = std::sqrt(dot(v, v));
        if (length < 1e-12) {
            return false;
        }
        for (double& value : v) {
            value /= length;
        }
        return true;
    };
    SketchFrame frame;
    frame.origin = origin;
    frame.x = x;
    if (!unit(frame.x)) {
        return std::nullopt;
    }
    const double along = dot(y, frame.x);
    frame.y = {y[0] - along * frame.x[0], y[1] - along * frame.x[1], y[2] - along * frame.x[2]};
    if (!unit(frame.y)) {
        return std::nullopt;
    }
    frame.normal = {frame.x[1] * frame.y[2] - frame.x[2] * frame.y[1],
                    frame.x[2] * frame.y[0] - frame.x[0] * frame.y[2],
                    frame.x[0] * frame.y[1] - frame.x[1] * frame.y[0]};
    return frame;
}

std::optional<SketchFrame> frameOnPlane(const std::array<double, 3>& point,
                                        const std::array<double, 3>& normal) {
    const double length =
        std::sqrt(normal[0] * normal[0] + normal[1] * normal[1] + normal[2] * normal[2]);
    if (length < 1e-12) {
        return std::nullopt;
    }
    const std::array<double, 3> n = {normal[0] / length, normal[1] / length, normal[2] / length};
    const double distance = point[0] * n[0] + point[1] * n[1] + point[2] * n[2];
    // Level: Z cross n. A plane square to Z has no level direction of its
    // own, so the model's X serves.
    std::array<double, 3> x = {-n[1], n[0], 0.0};
    if (std::hypot(x[0], x[1]) < 1e-9) {
        x = {1.0, 0.0, 0.0};
    }
    const std::array<double, 3> y = {n[1] * x[2] - n[2] * x[1], n[2] * x[0] - n[0] * x[2],
                                     n[0] * x[1] - n[1] * x[0]};
    return makeFrame({n[0] * distance, n[1] * distance, n[2] * distance}, x, y);
}

SketchFrame frameOf(const Sketch& sketch) {
    if (sketch.frame) {
        return *sketch.frame;
    }
    SketchFrame frame;  // Front
    if (sketch.plane == SketchPlane::Top) {
        frame.y = {0, 0, -1};
        frame.normal = {0, 1, 0};
    } else if (sketch.plane == SketchPlane::Right) {
        frame.x = {0, 0, -1};
        frame.normal = {1, 0, 0};
    }
    for (std::size_t i = 0; i < 3; ++i) {
        frame.origin[i] = frame.normal[i] * sketch.offset;
    }
    return frame;
}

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

bool insidePolygon(const std::vector<Point2>& pts, const Point2& p) {
    bool inside = false;
    for (std::size_t i = 0, j = pts.size() - 1; i < pts.size(); j = i++) {
        const bool crosses = (pts[i].y > p.y) != (pts[j].y > p.y);
        if (crosses &&
            p.x < (pts[j].x - pts[i].x) * (p.y - pts[i].y) / (pts[j].y - pts[i].y) + pts[i].x) {
            inside = !inside;
        }
    }
    return inside;
}

bool contains(const Loop& loop, const Point2& p) {
    if (loop.isCircle) {
        return std::hypot(p.x - loop.center.x, p.y - loop.center.y) < loop.radius;
    }
    return insidePolygon(loop.edges.empty() ? loop.points : outline(loop), p);
}

void orient(Loop& loop, bool counterClockwise) {
    if (loop.isCircle) {
        return;
    }
    if ((signedArea(outline(loop)) > 0.0) == counterClockwise) {
        return;
    }
    const std::size_t n = loop.points.size();
    std::reverse(loop.points.begin(), loop.points.end());
    if (!loop.edges.empty()) {
        // New edge k runs from old point n-1-k to old point n-2-k: old edge
        // n-2-k travelled backwards.
        std::vector<LoopEdge> edges(n);
        for (std::size_t k = 0; k < n; ++k) {
            edges[k] = loop.edges[(2 * n - 2 - k) % n];
            edges[k].counterClockwise = !edges[k].counterClockwise;
        }
        loop.edges = std::move(edges);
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
        case ConstraintType::TangentArc:
        case ConstraintType::PointOnLine:
        case ConstraintType::LineDistance:
        case ConstraintType::Angle:
        case ConstraintType::EdgeAngle:
            return EntityKind::Line;
        case ConstraintType::Diameter:
        case ConstraintType::EqualRadius:
        case ConstraintType::Concentric:
            return EntityKind::Circle;
        case ConstraintType::Radius:
            return EntityKind::Arc;
        case ConstraintType::DistanceX:
        case ConstraintType::DistanceY:
        case ConstraintType::Distance:
        case ConstraintType::EdgeDistance:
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
        case ConstraintType::Angle:
            return EntityKind::Line;
        case ConstraintType::EqualRadius:
        case ConstraintType::Concentric:
        case ConstraintType::Tangent:
            return EntityKind::Circle;
        case ConstraintType::TangentArc:
            return EntityKind::Arc;
        default:
            break;
    }
    return EntityKind::None;
}

bool usesPoints(ConstraintType type) {
    return type == ConstraintType::DistanceX || type == ConstraintType::DistanceY ||
           type == ConstraintType::Coincident || type == ConstraintType::PointOnLine ||
           type == ConstraintType::Distance || type == ConstraintType::LineDistance ||
           type == ConstraintType::EdgeDistance || type == ConstraintType::EdgeAngle;
}

namespace {

// Drops constraints that use entity 'index' of the given kind and shifts
// higher indices down by one.
void forgetEntity(Sketch& sketch, int index, EntityKind kind) {
    const auto pointOnEntity = [&](const PointRef& ref) {
        EntityKind owner = EntityKind::None;
        switch (ref.kind) {
            case PointKind::LineStart:
            case PointKind::LineEnd:      owner = EntityKind::Line; break;
            case PointKind::CircleCenter: owner = EntityKind::Circle; break;
            case PointKind::ArcStart:
            case PointKind::ArcEnd:
            case PointKind::ArcCenter:    owner = EntityKind::Arc; break;
            case PointKind::Origin:
            case PointKind::Fixed:        break;
        }
        return owner == kind ? ref.index : -1;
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
    forgetEntity(sketch, index, EntityKind::Line);
}

void removeCircle(Sketch& sketch, int index) {
    if (index < 0 || index >= static_cast<int>(sketch.circles.size())) {
        return;
    }
    sketch.circles.erase(sketch.circles.begin() + index);
    forgetEntity(sketch, index, EntityKind::Circle);
}

void removeArc(Sketch& sketch, int index) {
    if (index < 0 || index >= static_cast<int>(sketch.arcs.size())) {
        return;
    }
    sketch.arcs.erase(sketch.arcs.begin() + index);
    forgetEntity(sketch, index, EntityKind::Arc);
}

bool filletCorner(Sketch& sketch, int line1, int line2, double radius) {
    const int count = static_cast<int>(sketch.lines.size());
    if (line1 < 0 || line2 < 0 || line1 >= count || line2 >= count || line1 == line2 ||
        radius <= 0.0) {
        return false;
    }
    SketchLine& first = sketch.lines[static_cast<std::size_t>(line1)];
    SketchLine& second = sketch.lines[static_cast<std::size_t>(line2)];
    // The shared corner, and for each line which end it is.
    Point2* corner1 = nullptr;
    Point2* corner2 = nullptr;
    for (Point2* p : {&first.a, &first.b}) {
        for (Point2* q : {&second.a, &second.b}) {
            if (corner1 == nullptr && near(*p, *q, 1e-6)) {
                corner1 = p;
                corner2 = q;
            }
        }
    }
    if (corner1 == nullptr) {
        return false;
    }
    const Point2 corner = *corner1;
    const Point2 far1 = corner1 == &first.a ? first.b : first.a;
    const Point2 far2 = corner2 == &second.a ? second.b : second.a;
    const double length1 = std::hypot(far1.x - corner.x, far1.y - corner.y);
    const double length2 = std::hypot(far2.x - corner.x, far2.y - corner.y);
    if (length1 < 1e-9 || length2 < 1e-9) {
        return false;
    }
    const Point2 u{(far1.x - corner.x) / length1, (far1.y - corner.y) / length1};
    const Point2 v{(far2.x - corner.x) / length2, (far2.y - corner.y) / length2};
    const double cosine = std::clamp(u.x * v.x + u.y * v.y, -1.0, 1.0);
    const double angle = std::acos(cosine);
    if (angle < 1e-3 || angle > kPi - 1e-3) {
        return false;  // the lines are parallel
    }
    const double setback = radius / std::tan(angle / 2.0);
    if (setback >= length1 - 1e-9 || setback >= length2 - 1e-9) {
        return false;
    }
    const Point2 touch1{corner.x + u.x * setback, corner.y + u.y * setback};
    const Point2 touch2{corner.x + v.x * setback, corner.y + v.y * setback};
    const double toCentre = radius / std::sin(angle / 2.0);
    const double bisectorLength = std::hypot(u.x + v.x, u.y + v.y);
    const Point2 center{corner.x + (u.x + v.x) / bisectorLength * toCentre,
                        corner.y + (u.y + v.y) / bisectorLength * toCentre};

    *corner1 = touch1;
    *corner2 = touch2;
    // The arc runs counter-clockwise from a to b.
    const double cross = (touch1.x - center.x) * (touch2.y - center.y) -
                         (touch1.y - center.y) * (touch2.x - center.x);
    SketchArc arc;
    arc.center = center;
    arc.a = cross > 0.0 ? touch1 : touch2;
    arc.b = cross > 0.0 ? touch2 : touch1;
    sketch.arcs.push_back(arc);
    const int arcIndex = static_cast<int>(sketch.arcs.size()) - 1;

    for (const int line : {line1, line2}) {
        SketchConstraint tangent;
        tangent.type = ConstraintType::TangentArc;
        tangent.entity = line;
        tangent.entity2 = arcIndex;
        sketch.constraints.push_back(tangent);
    }
    SketchConstraint size;
    size.type = ConstraintType::Radius;
    size.entity = arcIndex;
    size.value = radius;
    // Text outside the corner, on the far side of the arc from its centre.
    size.label = {corner.x + (corner.x - center.x) * 0.6, corner.y + (corner.y - center.y) * 0.6};
    sketch.constraints.push_back(size);
    return true;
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
    if (loop.edges.empty()) {
        return std::abs(signedArea(loop.points));
    }
    // Polygon through the points, plus the exact circular segment of each arc.
    double sum = signedArea(loop.points);
    for (std::size_t i = 0; i < loop.points.size(); ++i) {
        const LoopEdge& edge = loop.edges[i];
        if (!edge.isArc) {
            continue;
        }
        const Point2& p = loop.points[i];
        const Point2& q = loop.points[(i + 1) % loop.points.size()];
        const double radius = std::hypot(p.x - edge.center.x, p.y - edge.center.y);
        double sweep = std::atan2(q.y - edge.center.y, q.x - edge.center.x) -
                       std::atan2(p.y - edge.center.y, p.x - edge.center.x);
        if (edge.counterClockwise) {
            while (sweep <= 0.0) sweep += 2.0 * kPi;
        } else {
            while (sweep >= 0.0) sweep -= 2.0 * kPi;
        }
        sum += radius * radius * (sweep - std::sin(sweep)) / 2.0;
    }
    return std::abs(sum);
}

namespace {

double segmentDistance(const Point2& p, const Point2& a, const Point2& b) {
    const double dx = b.x - a.x, dy = b.y - a.y;
    const double lengthSquared = dx * dx + dy * dy;
    double t = lengthSquared > 0.0 ? ((p.x - a.x) * dx + (p.y - a.y) * dy) / lengthSquared : 0.0;
    t = std::clamp(t, 0.0, 1.0);
    return std::hypot(p.x - (a.x + t * dx), p.y - (a.y + t * dy));
}

double loopDistance(const Loop& loop, const Point2& p) {
    if (loop.isCircle) {
        return std::abs(std::hypot(p.x - loop.center.x, p.y - loop.center.y) - loop.radius);
    }
    double best = 1e300;
    const std::size_t n = loop.points.size();
    for (std::size_t i = 0; i < n; ++i) {
        const Point2& a = loop.points[i];
        const Point2& b = loop.points[(i + 1) % n];
        if (loop.edges.empty() || !loop.edges[i].isArc) {
            best = std::min(best, segmentDistance(p, a, b));
            continue;
        }
        const LoopEdge& edge = loop.edges[i];
        const double radius = std::hypot(a.x - edge.center.x, a.y - edge.center.y);
        const double start = std::atan2(a.y - edge.center.y, a.x - edge.center.x);
        double sweep = std::atan2(b.y - edge.center.y, b.x - edge.center.x) - start;
        double angle = std::atan2(p.y - edge.center.y, p.x - edge.center.x) - start;
        if (edge.counterClockwise) {
            while (sweep <= 0.0) sweep += 2.0 * kPi;
            while (angle < 0.0) angle += 2.0 * kPi;
        } else {
            while (sweep >= 0.0) sweep -= 2.0 * kPi;
            while (angle > 0.0) angle -= 2.0 * kPi;
        }
        if (std::abs(angle) <= std::abs(sweep)) {
            best = std::min(best, std::abs(std::hypot(p.x - edge.center.x, p.y - edge.center.y) - radius));
        } else {
            best = std::min({best, std::hypot(p.x - a.x, p.y - a.y), std::hypot(p.x - b.x, p.y - b.y)});
        }
    }
    return best;
}

}  // namespace

double boundaryDistance(const Profile& profile, const Point2& p) {
    double best = loopDistance(profile.outer, p);
    for (const Loop& hole : profile.holes) {
        best = std::min(best, loopDistance(hole, p));
    }
    return best;
}

bool insideProfile(const Profile& profile, const Point2& p) {
    if (!contains(profile.outer, p)) {
        return false;
    }
    for (const Loop& hole : profile.holes) {
        if (contains(hole, p)) {
            return false;
        }
    }
    return true;
}

double radiusOf(const SketchArc& arc) {
    return std::hypot(arc.a.x - arc.center.x, arc.a.y - arc.center.y);
}

std::vector<Point2> outline(const Loop& loop, double chordAngle) {
    std::vector<Point2> result;
    if (loop.isCircle) {
        const int steps = std::max(8, static_cast<int>(std::ceil(2.0 * kPi / chordAngle)));
        for (int i = 0; i < steps; ++i) {
            const double angle = i * 2.0 * kPi / steps;
            result.push_back({loop.center.x + loop.radius * std::cos(angle),
                              loop.center.y + loop.radius * std::sin(angle)});
        }
        return result;
    }
    if (loop.edges.empty()) {
        return loop.points;
    }
    for (std::size_t i = 0; i < loop.points.size(); ++i) {
        const Point2& p = loop.points[i];
        result.push_back(p);
        const LoopEdge& edge = loop.edges[i];
        if (!edge.isArc) {
            continue;
        }
        const Point2& q = loop.points[(i + 1) % loop.points.size()];
        const double radius = std::hypot(p.x - edge.center.x, p.y - edge.center.y);
        const double start = std::atan2(p.y - edge.center.y, p.x - edge.center.x);
        double sweep = std::atan2(q.y - edge.center.y, q.x - edge.center.x) - start;
        if (edge.counterClockwise) {
            while (sweep <= 0.0) sweep += 2.0 * kPi;
        } else {
            while (sweep >= 0.0) sweep -= 2.0 * kPi;
        }
        const int steps = std::max(2, static_cast<int>(std::ceil(std::abs(sweep) / chordAngle)));
        for (int k = 1; k < steps; ++k) {
            const double angle = start + sweep * k / steps;
            result.push_back({edge.center.x + radius * std::cos(angle),
                              edge.center.y + radius * std::sin(angle)});
        }
    }
    return result;
}

std::vector<Loop> findLoops(const Sketch& sketch, double tolerance) {
    std::vector<Loop> loops;

    // Lines and arcs as segments that can be walked in either direction.
    struct Segment {
        Point2 a;
        Point2 b;
        LoopEdge edge;  // as travelled from a to b
    };
    std::vector<Segment> segments;
    for (const SketchLine& line : sketch.lines) {
        if (!line.construction && !near(line.a, line.b, tolerance)) {
            segments.push_back({line.a, line.b, {}});
        }
    }
    bool anyArc = false;
    for (const SketchArc& arc : sketch.arcs) {
        if (!near(arc.a, arc.b, tolerance) && radiusOf(arc) > tolerance) {
            segments.push_back({arc.a, arc.b, {true, arc.center, true}});
            anyArc = true;
        }
    }
    std::vector<bool> used(segments.size(), false);

    for (std::size_t first = 0; first < segments.size(); ++first) {
        if (used[first]) {
            continue;
        }
        used[first] = true;
        std::vector<Point2> points = {segments[first].a, segments[first].b};
        std::vector<LoopEdge> edges = {segments[first].edge};
        bool hasArc = segments[first].edge.isArc;
        const Point2 start = segments[first].a;
        Point2 current = segments[first].b;
        bool closed = false;

        while (true) {
            // Straight lines need three to enclose an area; with an arc two do.
            if (edges.size() >= (hasArc ? 2u : 3u) && near(current, start, tolerance)) {
                closed = true;
                break;
            }
            bool advanced = false;
            for (std::size_t j = 0; j < segments.size(); ++j) {
                if (used[j]) {
                    continue;
                }
                LoopEdge edge = segments[j].edge;
                if (near(segments[j].a, current, tolerance)) {
                    current = segments[j].b;
                } else if (near(segments[j].b, current, tolerance)) {
                    current = segments[j].a;
                    edge.counterClockwise = !edge.counterClockwise;
                } else {
                    continue;
                }
                used[j] = true;
                points.push_back(current);
                edges.push_back(edge);
                hasArc = hasArc || edge.isArc;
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
            if (anyArc && hasArc) {
                loop.edges = std::move(edges);
            }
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

std::optional<Path> findPath(const Sketch& sketch, const Point2& near, double tolerance) {
    struct Piece {
        Point2 a, b;
        bool isArc = false;
        Point2 center;
    };
    std::vector<Piece> pieces;
    for (const SketchLine& line : sketch.lines) {
        if (!line.construction) {
            pieces.push_back({line.a, line.b, false, {}});
        }
    }
    for (const SketchArc& arc : sketch.arcs) {
        pieces.push_back({arc.a, arc.b, true, arc.center});  // counter-clockwise from a to b
    }
    if (pieces.empty()) {
        return std::nullopt;
    }
    const auto same = [&](const Point2& p, const Point2& q) {
        return std::hypot(p.x - q.x, p.y - q.y) <= tolerance;
    };
    // How many pieces end at a point; more than two is a branch, not a chain.
    const auto meeting = [&](const Point2& p) {
        int count = 0;
        for (const Piece& piece : pieces) {
            count += same(piece.a, p) ? 1 : 0;
            count += same(piece.b, p) ? 1 : 0;
        }
        return count;
    };
    std::vector<Point2> freeEnds;
    for (const Piece& piece : pieces) {
        for (const Point2& end : {piece.a, piece.b}) {
            const int count = meeting(end);
            if (count > 2) {
                return std::nullopt;
            }
            if (count == 1) {
                freeEnds.push_back(end);
            }
        }
    }
    if (freeEnds.size() != 0 && freeEnds.size() != 2) {
        return std::nullopt;  // several separate chains
    }
    Path path;
    path.closed = freeEnds.empty();
    Point2 at = pieces.front().a;
    if (!path.closed) {
        const auto away = [&](const Point2& p) { return std::hypot(p.x - near.x, p.y - near.y); };
        at = away(freeEnds[0]) <= away(freeEnds[1]) ? freeEnds[0] : freeEnds[1];
    }
    std::vector<bool> used(pieces.size(), false);
    path.points.push_back(at);
    for (std::size_t step = 0; step < pieces.size(); ++step) {
        bool advanced = false;
        for (std::size_t i = 0; i < pieces.size() && !advanced; ++i) {
            if (used[i]) {
                continue;
            }
            const Piece& piece = pieces[i];
            const bool forward = same(piece.a, at);
            if (!forward && !same(piece.b, at)) {
                continue;
            }
            used[i] = true;
            at = forward ? piece.b : piece.a;
            LoopEdge edge;
            edge.isArc = piece.isArc;
            edge.center = piece.center;
            edge.counterClockwise = forward;
            path.edges.push_back(edge);
            path.points.push_back(at);
            advanced = true;
        }
        if (!advanced) {
            return std::nullopt;  // the rest is not connected to the chain
        }
    }
    return path;
}

}  // namespace ctrl3d::core
