// Sketch tools that make new geometry from what is there: slot, mirror, offset.

#include <algorithm>
#include <cmath>
#include <optional>
#include <vector>

#include "ctrl3d/core/Sketch.h"

namespace ctrl3d::core {
namespace {

double distance(const Point2& a, const Point2& b) {
    return std::hypot(a.x - b.x, a.y - b.y);
}

}  // namespace

Sketch makeSlot(const Point2& a, const Point2& b, double radius) {
    Sketch slot;
    const double length = distance(a, b);
    if (length < 1e-9 || radius <= 0.0) {
        return slot;
    }
    const double ux = (b.x - a.x) / length, uy = (b.y - a.y) / length;
    const double nx = -uy * radius, ny = ux * radius;  // to the left of a -> b
    const Point2 aLeft{a.x + nx, a.y + ny}, aRight{a.x - nx, a.y - ny};
    const Point2 bLeft{b.x + nx, b.y + ny}, bRight{b.x - nx, b.y - ny};
    slot.lines.push_back({aLeft, bLeft});
    slot.lines.push_back({bRight, aRight});
    // Counter-clockwise round the far side of each end.
    slot.arcs.push_back({b, bRight, bLeft});
    slot.arcs.push_back({a, aLeft, aRight});
    return slot;
}

bool mirrorAbout(Sketch& sketch, int axisLine) {
    if (axisLine < 0 || axisLine >= static_cast<int>(sketch.lines.size())) {
        return false;
    }
    const SketchLine axis = sketch.lines[static_cast<std::size_t>(axisLine)];
    const double length = distance(axis.a, axis.b);
    if (length < 1e-9) {
        return false;
    }
    const double ux = (axis.b.x - axis.a.x) / length, uy = (axis.b.y - axis.a.y) / length;
    const auto away = [&](const Point2& p) {
        return std::abs((p.x - axis.a.x) * -uy + (p.y - axis.a.y) * ux);
    };
    const auto image = [&](const Point2& p) {
        const double along = (p.x - axis.a.x) * ux + (p.y - axis.a.y) * uy;
        const Point2 foot{axis.a.x + ux * along, axis.a.y + uy * along};
        return Point2{2.0 * foot.x - p.x, 2.0 * foot.y - p.y};
    };
    const std::size_t lines = sketch.lines.size();
    const std::size_t circles = sketch.circles.size();
    const std::size_t arcs = sketch.arcs.size();
    for (std::size_t i = 0; i < lines; ++i) {
        const SketchLine line = sketch.lines[i];
        if (static_cast<int>(i) == axisLine || (away(line.a) < 1e-9 && away(line.b) < 1e-9)) {
            continue;
        }
        sketch.lines.push_back({image(line.a), image(line.b), line.construction});
    }
    for (std::size_t i = 0; i < circles; ++i) {
        const SketchCircle circle = sketch.circles[i];
        if (away(circle.center) < 1e-9) {
            continue;  // it is its own image
        }
        sketch.circles.push_back({image(circle.center), circle.radius});
    }
    for (std::size_t i = 0; i < arcs; ++i) {
        const SketchArc arc = sketch.arcs[i];
        // A mirror turns the direction round: the image runs from b to a.
        sketch.arcs.push_back({image(arc.center), image(arc.b), image(arc.a)});
    }
    return true;
}

std::optional<Loop> loopThrough(const Sketch& sketch, EntityKind kind, int index) {
    const auto same = [](const Point2& p, const Point2& q) { return distance(p, q) < 1e-6; };
    Point2 a, b;
    if (kind == EntityKind::Line && index >= 0 && index < static_cast<int>(sketch.lines.size())) {
        a = sketch.lines[static_cast<std::size_t>(index)].a;
        b = sketch.lines[static_cast<std::size_t>(index)].b;
    } else if (kind == EntityKind::Arc && index >= 0 && index < static_cast<int>(sketch.arcs.size())) {
        a = sketch.arcs[static_cast<std::size_t>(index)].a;
        b = sketch.arcs[static_cast<std::size_t>(index)].b;
    } else if (kind != EntityKind::Circle || index < 0 ||
               index >= static_cast<int>(sketch.circles.size())) {
        return std::nullopt;
    }
    for (const Loop& loop : findLoops(sketch)) {
        if (kind == EntityKind::Circle) {
            const SketchCircle& circle = sketch.circles[static_cast<std::size_t>(index)];
            if (loop.isCircle && same(loop.center, circle.center) &&
                std::abs(loop.radius - circle.radius) < 1e-6) {
                return loop;
            }
            continue;
        }
        if (loop.isCircle) {
            continue;
        }
        const std::size_t count = loop.points.size();
        for (std::size_t i = 0; i < count; ++i) {
            const Point2& p = loop.points[i];
            const Point2& q = loop.points[(i + 1) % count];
            const bool isArc = !loop.edges.empty() && loop.edges[i].isArc;
            if (isArc == (kind == EntityKind::Arc) && ((same(p, a) && same(q, b)) || (same(p, b) && same(q, a)))) {
                return loop;
            }
        }
    }
    return std::nullopt;
}

std::optional<Sketch> offsetLoop(const Loop& loop, double by) {
    Sketch result;
    if (loop.isCircle) {
        if (loop.radius + by <= 1e-9) {
            return std::nullopt;
        }
        result.circles.push_back({loop.center, loop.radius + by});
        return result;
    }
    const std::size_t count = loop.points.size();
    if (count < 2) {
        return std::nullopt;
    }
    // Which way round the loop runs decides which side is outside.
    double twiceArea = 0.0;
    const std::vector<Point2> around = outline(loop);
    for (std::size_t i = 0; i < around.size(); ++i) {
        const Point2& p = around[i];
        const Point2& q = around[(i + 1) % around.size()];
        twiceArea += p.x * q.y - q.x * p.y;
    }
    const double side = twiceArea >= 0.0 ? 1.0 : -1.0;
    const auto edgeAt = [&](std::size_t i) {
        return loop.edges.empty() ? LoopEdge{} : loop.edges[i];
    };
    // The outward normal of edge i at its start or at its end.
    const auto normalAt = [&](std::size_t i, bool atEnd) {
        const Point2& p = loop.points[i];
        const Point2& q = loop.points[(i + 1) % count];
        const LoopEdge edge = edgeAt(i);
        if (!edge.isArc) {
            const double length = std::max(distance(p, q), 1e-12);
            return Point2{side * (q.y - p.y) / length, -side * (q.x - p.x) / length};
        }
        const Point2& at = atEnd ? q : p;
        const double radius = std::max(distance(at, edge.center), 1e-12);
        const double out = side * (edge.counterClockwise ? 1.0 : -1.0);
        return Point2{out * (at.x - edge.center.x) / radius, out * (at.y - edge.center.y) / radius};
    };
    std::vector<Point2> moved(count);
    for (std::size_t i = 0; i < count; ++i) {
        const std::size_t before = (i + count - 1) % count;
        const Point2 in = normalAt(before, true);
        const Point2 out = normalAt(i, false);
        const Point2& p = loop.points[i];
        if (distance(in, out) < 1e-6) {
            moved[i] = {p.x + in.x * by, p.y + in.y * by};  // a smooth joint
            continue;
        }
        if (edgeAt(before).isArc || edgeAt(i).isArc) {
            return std::nullopt;  // a sharp corner at an arc
        }
        // A sharp corner between two lines: where the two moved lines cross.
        const Point2& previous = loop.points[before];
        const Point2& next = loop.points[(i + 1) % count];
        const Point2 a{previous.x + in.x * by, previous.y + in.y * by};
        const Point2 c{p.x + out.x * by, p.y + out.y * by};
        const double rx = p.x - previous.x, ry = p.y - previous.y;
        const double sx = next.x - p.x, sy = next.y - p.y;
        const double cross = rx * sy - ry * sx;
        if (std::abs(cross) < 1e-12) {
            return std::nullopt;
        }
        const double t = ((c.x - a.x) * sy - (c.y - a.y) * sx) / cross;
        moved[i] = {a.x + rx * t, a.y + ry * t};
    }
    for (std::size_t i = 0; i < count; ++i) {
        const Point2& p = moved[i];
        const Point2& q = moved[(i + 1) % count];
        const LoopEdge edge = edgeAt(i);
        if (!edge.isArc) {
            // An edge that turned round has been offset past its own length.
            const Point2& oldP = loop.points[i];
            const Point2& oldQ = loop.points[(i + 1) % count];
            if ((q.x - p.x) * (oldQ.x - oldP.x) + (q.y - p.y) * (oldQ.y - oldP.y) <= 0.0) {
                return std::nullopt;
            }
            result.lines.push_back({p, q});
            continue;
        }
        const double radius =
            distance(loop.points[i], edge.center) + by * side * (edge.counterClockwise ? 1.0 : -1.0);
        if (radius <= 1e-9) {
            return std::nullopt;
        }
        result.arcs.push_back(edge.counterClockwise ? SketchArc{edge.center, p, q}
                                                    : SketchArc{edge.center, q, p});
    }
    return result;
}

}  // namespace ctrl3d::core
