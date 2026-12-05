// Trimming sketch geometry at its crossings with other geometry.

#include <algorithm>
#include <cmath>
#include <vector>

#include "ctrl3d/core/Sketch.h"

namespace ctrl3d::core {
namespace {

const double kPi = 3.14159265358979323846;
const double kMargin = 1e-7;  // how near an end a crossing may be and still not count

// A line segment, a circle or an arc, in one shape for the crossing maths.
struct Curve {
    bool round = false;
    Point2 a, b;           // segment ends
    Point2 center;         // round only
    double radius = 0.0;   // round only
    double start = 0.0;    // round only: angle where it begins
    double span = 2 * kPi; // round only: how far it runs counter-clockwise
};

Curve curveOf(const SketchLine& line) {
    Curve curve;
    curve.a = line.a;
    curve.b = line.b;
    return curve;
}

Curve curveOf(const SketchCircle& circle) {
    Curve curve;
    curve.round = true;
    curve.center = circle.center;
    curve.radius = circle.radius;
    return curve;
}

Curve curveOf(const SketchArc& arc) {
    Curve curve;
    curve.round = true;
    curve.center = arc.center;
    curve.radius = radiusOf(arc);
    curve.start = std::atan2(arc.a.y - arc.center.y, arc.a.x - arc.center.x);
    double span = std::atan2(arc.b.y - arc.center.y, arc.b.x - arc.center.x) - curve.start;
    while (span <= 1e-12) {
        span += 2 * kPi;
    }
    curve.span = span;
    return curve;
}

// Where along the curve a point on it lies: 0..1 on a segment, the angle
// from the start (0..span) on an arc or circle.
double parameterOf(const Curve& curve, const Point2& p) {
    if (!curve.round) {
        const double dx = curve.b.x - curve.a.x, dy = curve.b.y - curve.a.y;
        const double length2 = dx * dx + dy * dy;
        return length2 < 1e-24 ? 0.0 : ((p.x - curve.a.x) * dx + (p.y - curve.a.y) * dy) / length2;
    }
    double angle = std::atan2(p.y - curve.center.y, p.x - curve.center.x) - curve.start;
    while (angle < 0.0) {
        angle += 2 * kPi;
    }
    while (angle >= 2 * kPi) {
        angle -= 2 * kPi;
    }
    return angle;
}

Point2 pointAt(const Curve& curve, double parameter) {
    if (!curve.round) {
        return {curve.a.x + (curve.b.x - curve.a.x) * parameter,
                curve.a.y + (curve.b.y - curve.a.y) * parameter};
    }
    return {curve.center.x + curve.radius * std::cos(curve.start + parameter),
            curve.center.y + curve.radius * std::sin(curve.start + parameter)};
}

double extentOf(const Curve& curve) {
    return curve.round ? curve.span : 1.0;
}

bool isFullCircle(const Curve& curve) {
    return curve.round && curve.span >= 2 * kPi - 1e-12;
}

// Whether a point of the carrier (the endless line or the whole circle) lies
// on the curve itself, ends included.
bool covers(const Curve& curve, const Point2& p) {
    if (isFullCircle(curve)) {
        return true;
    }
    const double parameter = parameterOf(curve, p);
    const double slack = curve.round ? 1e-9 : 1e-9;
    if (curve.round) {
        // An angle just before the start wraps round to nearly a full turn.
        return parameter <= curve.span + slack || parameter >= 2 * kPi - slack;
    }
    return parameter >= -slack && parameter <= 1.0 + slack;
}

// Crossings of the two carriers.
std::vector<Point2> carrierCrossings(const Curve& p, const Curve& q) {
    std::vector<Point2> points;
    if (!p.round && !q.round) {
        const double rx = p.b.x - p.a.x, ry = p.b.y - p.a.y;
        const double sx = q.b.x - q.a.x, sy = q.b.y - q.a.y;
        const double cross = rx * sy - ry * sx;
        if (std::abs(cross) < 1e-12 * (std::hypot(rx, ry) * std::hypot(sx, sy) + 1e-300)) {
            return points;  // parallel
        }
        const double t = ((q.a.x - p.a.x) * sy - (q.a.y - p.a.y) * sx) / cross;
        points.push_back({p.a.x + rx * t, p.a.y + ry * t});
        return points;
    }
    if (p.round != q.round) {
        const Curve& line = p.round ? q : p;
        const Curve& circle = p.round ? p : q;
        const double dx = line.b.x - line.a.x, dy = line.b.y - line.a.y;
        const double length = std::hypot(dx, dy);
        if (length < 1e-12) {
            return points;
        }
        const double ux = dx / length, uy = dy / length;
        const double along = (circle.center.x - line.a.x) * ux + (circle.center.y - line.a.y) * uy;
        const Point2 foot{line.a.x + ux * along, line.a.y + uy * along};
        const double away = std::hypot(circle.center.x - foot.x, circle.center.y - foot.y);
        const double inside = circle.radius * circle.radius - away * away;
        if (inside < -1e-9 * circle.radius * circle.radius) {
            return points;
        }
        const double half = std::sqrt(std::max(0.0, inside));
        points.push_back({foot.x + ux * half, foot.y + uy * half});
        if (half > 1e-9) {
            points.push_back({foot.x - ux * half, foot.y - uy * half});
        }
        return points;
    }
    const double dx = q.center.x - p.center.x, dy = q.center.y - p.center.y;
    const double distance = std::hypot(dx, dy);
    if (distance < 1e-12 || distance > p.radius + q.radius + 1e-9 ||
        distance < std::abs(p.radius - q.radius) - 1e-9) {
        return points;
    }
    const double along = (distance * distance + p.radius * p.radius - q.radius * q.radius) /
                         (2 * distance);
    const double half = std::sqrt(std::max(0.0, p.radius * p.radius - along * along));
    const Point2 foot{p.center.x + dx / distance * along, p.center.y + dy / distance * along};
    points.push_back({foot.x - dy / distance * half, foot.y + dx / distance * half});
    if (half > 1e-9) {
        points.push_back({foot.x + dy / distance * half, foot.y - dx / distance * half});
    }
    return points;
}

// A crossing: where on the curve, and which line made it (-1 when it was a
// circle or an arc).
struct Cut {
    double at = 0.0;
    int line = -1;
};

// Where the rest of the sketch crosses 'curve', sorted along it.
// 'skipKind' and 'skipIndex' name the curve itself.
std::vector<Cut> crossings(const Sketch& sketch, const Curve& curve, EntityKind skipKind,
                           int skipIndex) {
    std::vector<Cut> found;
    const auto add = [&](const Curve& other, int line) {
        for (const Point2& p : carrierCrossings(curve, other)) {
            if (!covers(curve, p) || !covers(other, p)) {
                continue;
            }
            const double parameter = parameterOf(curve, p);
            const bool atEnd = !isFullCircle(curve) &&
                               (parameter < kMargin || parameter > extentOf(curve) - kMargin);
            if (!atEnd) {
                found.push_back({parameter, line});
            }
        }
    };
    for (int i = 0; i < static_cast<int>(sketch.lines.size()); ++i) {
        if (skipKind != EntityKind::Line || i != skipIndex) {
            add(curveOf(sketch.lines[static_cast<std::size_t>(i)]), i);
        }
    }
    for (int i = 0; i < static_cast<int>(sketch.circles.size()); ++i) {
        if (skipKind != EntityKind::Circle || i != skipIndex) {
            add(curveOf(sketch.circles[static_cast<std::size_t>(i)]), -1);
        }
    }
    for (int i = 0; i < static_cast<int>(sketch.arcs.size()); ++i) {
        if (skipKind != EntityKind::Arc || i != skipIndex) {
            add(curveOf(sketch.arcs[static_cast<std::size_t>(i)]), -1);
        }
    }
    std::sort(found.begin(), found.end(), [](const Cut& a, const Cut& b) { return a.at < b.at; });
    found.erase(std::unique(found.begin(), found.end(),
                            [](const Cut& a, const Cut& b) { return std::abs(a.at - b.at) < kMargin; }),
                found.end());
    return found;
}

// Drops what a changed line or arc can no longer honour: its length or
// equal-length relation, its tangencies, and anything tied to an end that
// moved. With 'toNew' >= 0 the far end went to a new entity of that index,
// and what was tied to it follows.
void adjustConstraints(Sketch& sketch, EntityKind kind, int index, bool startMoved, bool endMoved,
                       int toNew) {
    const PointKind startKind = kind == EntityKind::Line ? PointKind::LineStart : PointKind::ArcStart;
    const PointKind endKind = kind == EntityKind::Line ? PointKind::LineEnd : PointKind::ArcEnd;
    std::vector<SketchConstraint> kept;
    for (SketchConstraint c : sketch.constraints) {
        const bool first = firstEntityKind(c.type) == kind && c.entity == index;
        const bool second = secondEntityKind(c.type) == kind && c.entity2 == index;
        if (first || second) {
            const bool sized = c.type == ConstraintType::Length || c.type == ConstraintType::Equal;
            const bool touching =
                c.type == ConstraintType::Tangent || c.type == ConstraintType::TangentArc;
            if (sized || touching) {
                continue;
            }
        }
        if (usesPoints(c.type)) {
            bool drop = false;
            for (PointRef* ref : {&c.a, &c.b}) {
                if (ref->index != index) {
                    continue;
                }
                if (ref->kind == startKind && startMoved) {
                    drop = true;
                } else if (ref->kind == endKind && toNew >= 0) {
                    ref->index = toNew;
                } else if (ref->kind == endKind && endMoved) {
                    drop = true;
                }
            }
            if (drop) {
                continue;
            }
        }
        kept.push_back(c);
    }
    sketch.constraints = std::move(kept);
}

// The crossings just below and above the picked parameter; null when there
// is none on that side.
void neighbours(const std::vector<Cut>& cuts, double picked, const Cut*& below, const Cut*& above) {
    below = nullptr;
    above = nullptr;
    for (const Cut& cut : cuts) {
        if (cut.at <= picked) {
            below = &cut;
        } else if (above == nullptr) {
            above = &cut;
        }
    }
}

// Ties an end that a line cut off to that line, so it follows when the line moves.
void tieToLine(Sketch& sketch, const Cut& cut, PointKind kind, int index) {
    if (cut.line < 0) {
        return;
    }
    SketchConstraint onLine;
    onLine.type = ConstraintType::PointOnLine;
    onLine.entity = cut.line;
    onLine.a.kind = kind;
    onLine.a.index = index;
    sketch.constraints.push_back(onLine);
}

}  // namespace

bool trimLine(Sketch& sketch, int line, const Point2& near) {
    if (line < 0 || line >= static_cast<int>(sketch.lines.size())) {
        return false;
    }
    const Curve curve = curveOf(sketch.lines[static_cast<std::size_t>(line)]);
    const std::vector<Cut> cuts = crossings(sketch, curve, EntityKind::Line, line);
    if (cuts.empty()) {
        removeLine(sketch, line);
        return true;
    }
    const double picked = std::clamp(parameterOf(curve, near), 0.0, 1.0);
    const Cut* below = nullptr;
    const Cut* above = nullptr;
    neighbours(cuts, picked, below, above);
    SketchLine& target = sketch.lines[static_cast<std::size_t>(line)];
    if (below == nullptr) {
        target.a = pointAt(curve, above->at);  // the start goes
        adjustConstraints(sketch, EntityKind::Line, line, true, false, -1);
        tieToLine(sketch, *above, PointKind::LineStart, line);
    } else if (above == nullptr) {
        target.b = pointAt(curve, below->at);  // the end goes
        adjustConstraints(sketch, EntityKind::Line, line, false, true, -1);
        tieToLine(sketch, *below, PointKind::LineEnd, line);
    } else {
        // The middle goes: the line keeps its start, a new one takes its end.
        const SketchLine rest{pointAt(curve, above->at), target.b};
        target.b = pointAt(curve, below->at);
        const int added = static_cast<int>(sketch.lines.size());
        sketch.lines.push_back(rest);
        adjustConstraints(sketch, EntityKind::Line, line, false, true, added);
        const std::size_t count = sketch.constraints.size();
        for (std::size_t i = 0; i < count; ++i) {
            const SketchConstraint c = sketch.constraints[i];
            if ((c.type == ConstraintType::Horizontal || c.type == ConstraintType::Vertical) &&
                c.entity == line) {
                SketchConstraint copy = c;
                copy.entity = added;
                sketch.constraints.push_back(copy);
            }
        }
        tieToLine(sketch, *below, PointKind::LineEnd, line);
        tieToLine(sketch, *above, PointKind::LineStart, added);
    }
    return true;
}

bool trimCircle(Sketch& sketch, int circle, const Point2& near) {
    if (circle < 0 || circle >= static_cast<int>(sketch.circles.size())) {
        return false;
    }
    const Curve curve = curveOf(sketch.circles[static_cast<std::size_t>(circle)]);
    const std::vector<Cut> cuts = crossings(sketch, curve, EntityKind::Circle, circle);
    if (cuts.size() < 2) {
        removeCircle(sketch, circle);
        return true;
    }
    // The picked piece runs from one crossing round to the next; the arc that
    // stays runs from there on round to where the piece began.
    const double picked = parameterOf(curve, near);
    Cut from = cuts.back(), to = cuts.front();
    for (std::size_t i = 0; i + 1 < cuts.size(); ++i) {
        if (picked >= cuts[i].at && picked < cuts[i + 1].at) {
            from = cuts[i];
            to = cuts[i + 1];
        }
    }
    const SketchArc arc{curve.center, pointAt(curve, to.at), pointAt(curve, from.at)};
    removeCircle(sketch, circle);
    const int added = static_cast<int>(sketch.arcs.size());
    sketch.arcs.push_back(arc);
    tieToLine(sketch, to, PointKind::ArcStart, added);
    tieToLine(sketch, from, PointKind::ArcEnd, added);
    return true;
}

bool trimArc(Sketch& sketch, int arc, const Point2& near) {
    if (arc < 0 || arc >= static_cast<int>(sketch.arcs.size())) {
        return false;
    }
    const Curve curve = curveOf(sketch.arcs[static_cast<std::size_t>(arc)]);
    const std::vector<Cut> cuts = crossings(sketch, curve, EntityKind::Arc, arc);
    if (cuts.empty()) {
        removeArc(sketch, arc);
        return true;
    }
    double picked = parameterOf(curve, near);
    if (picked > curve.span) {
        // Beyond the arc: nearer to its end or, round the back, to its start.
        picked = picked - curve.span < 2 * kPi - picked ? curve.span : 0.0;
    }
    const Cut* below = nullptr;
    const Cut* above = nullptr;
    neighbours(cuts, picked, below, above);
    SketchArc& target = sketch.arcs[static_cast<std::size_t>(arc)];
    if (below == nullptr) {
        target.a = pointAt(curve, above->at);
        adjustConstraints(sketch, EntityKind::Arc, arc, true, false, -1);
        tieToLine(sketch, *above, PointKind::ArcStart, arc);
    } else if (above == nullptr) {
        target.b = pointAt(curve, below->at);
        adjustConstraints(sketch, EntityKind::Arc, arc, false, true, -1);
        tieToLine(sketch, *below, PointKind::ArcEnd, arc);
    } else {
        const SketchArc rest{curve.center, pointAt(curve, above->at), target.b};
        target.b = pointAt(curve, below->at);
        const int added = static_cast<int>(sketch.arcs.size());
        sketch.arcs.push_back(rest);
        adjustConstraints(sketch, EntityKind::Arc, arc, false, true, added);
        tieToLine(sketch, *below, PointKind::ArcEnd, arc);
        tieToLine(sketch, *above, PointKind::ArcStart, added);
    }
    return true;
}

}  // namespace ctrl3d::core
