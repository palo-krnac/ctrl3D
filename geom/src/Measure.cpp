#include "ctrl3d/geom/Measure.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

namespace ctrl3d::geom {
namespace {

using Vec = std::array<double, 3>;

Vec sub(const Vec& a, const Vec& b) { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }
Vec add(const Vec& a, const Vec& b) { return {a[0] + b[0], a[1] + b[1], a[2] + b[2]}; }
Vec mul(const Vec& a, double s) { return {a[0] * s, a[1] * s, a[2] * s}; }
double dot(const Vec& a, const Vec& b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
Vec cross(const Vec& a, const Vec& b) {
    return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
}
double length(const Vec& a) { return std::sqrt(dot(a, a)); }

std::vector<Vec> pointsOf(const std::vector<float>& line) {
    std::vector<Vec> points;
    for (std::size_t i = 0; i + 2 < line.size(); i += 3) {
        points.push_back({line[i], line[i + 1], line[i + 2]});
    }
    return points;
}

// Smallest distance between segments p1-q1 and p2-q2.
double segmentDistance(const Vec& p1, const Vec& q1, const Vec& p2, const Vec& q2) {
    const Vec d1 = sub(q1, p1), d2 = sub(q2, p2), r = sub(p1, p2);
    const double a = dot(d1, d1), e = dot(d2, d2), f = dot(d2, r);
    double s = 0.0, t = 0.0;
    if (a <= 1e-18 && e <= 1e-18) {
        return length(r);
    }
    if (a <= 1e-18) {
        t = std::clamp(f / e, 0.0, 1.0);
    } else {
        const double c = dot(d1, r);
        if (e <= 1e-18) {
            s = std::clamp(-c / a, 0.0, 1.0);
        } else {
            const double b = dot(d1, d2);
            const double denominator = a * e - b * b;
            if (denominator > 1e-18) {
                s = std::clamp((b * f - c * e) / denominator, 0.0, 1.0);
            }
            t = (b * s + f) / e;
            if (t < 0.0) {
                t = 0.0;
                s = std::clamp(-c / a, 0.0, 1.0);
            } else if (t > 1.0) {
                t = 1.0;
                s = std::clamp((b - c) / a, 0.0, 1.0);
            }
        }
    }
    return length(sub(add(p1, mul(d1, s)), add(p2, mul(d2, t))));
}

// Smallest distance from a point to triangle abc.
double triangleDistance(const Vec& p, const Vec& a, const Vec& b, const Vec& c) {
    const Vec ab = sub(b, a), ac = sub(c, a), ap = sub(p, a);
    const double d1 = dot(ab, ap), d2 = dot(ac, ap);
    if (d1 <= 0.0 && d2 <= 0.0) {
        return length(ap);
    }
    const Vec bp = sub(p, b);
    const double d3 = dot(ab, bp), d4 = dot(ac, bp);
    if (d3 >= 0.0 && d4 <= d3) {
        return length(bp);
    }
    const double vc = d1 * d4 - d3 * d2;
    if (vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0) {
        return length(sub(p, add(a, mul(ab, d1 / (d1 - d3)))));
    }
    const Vec cp = sub(p, c);
    const double d5 = dot(ab, cp), d6 = dot(ac, cp);
    if (d6 >= 0.0 && d5 <= d6) {
        return length(cp);
    }
    const double vb = d5 * d2 - d1 * d6;
    if (vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0) {
        return length(sub(p, add(a, mul(ac, d2 / (d2 - d6)))));
    }
    const double va = d3 * d6 - d5 * d4;
    if (va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0) {
        const double w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        return length(sub(p, add(b, mul(sub(c, b), w))));
    }
    const Vec n = cross(ab, ac);
    const double size = length(n);
    return size < 1e-18 ? length(ap) : std::abs(dot(ap, n)) / size;
}

}  // namespace

Measurement measure(const Mesh& mesh, int face, const std::vector<int>& edges) {
    Measurement result;
    std::vector<std::vector<Vec>> lines;
    for (const int edge : edges) {
        if (edge < 0 || edge >= static_cast<int>(mesh.edges.size())) {
            continue;
        }
        std::vector<Vec> points = pointsOf(mesh.edges[static_cast<std::size_t>(edge)]);
        for (std::size_t i = 0; i + 1 < points.size(); ++i) {
            result.edgeLength += length(sub(points[i + 1], points[i]));
        }
        ++result.edges;
        lines.push_back(std::move(points));
    }

    std::vector<std::array<Vec, 3>> triangles;
    if (face >= 0) {
        const auto corner = [&](std::size_t index) {
            const std::size_t v = static_cast<std::size_t>(mesh.indices[index]) * 3;
            return Vec{mesh.positions[v], mesh.positions[v + 1], mesh.positions[v + 2]};
        };
        for (std::size_t t = 0; t < mesh.triangleFace.size() && t * 3 + 2 < mesh.indices.size(); ++t) {
            if (static_cast<int>(mesh.triangleFace[t]) != face) {
                continue;
            }
            const std::array<Vec, 3> triangle = {corner(t * 3), corner(t * 3 + 1), corner(t * 3 + 2)};
            result.faceArea +=
                length(cross(sub(triangle[1], triangle[0]), sub(triangle[2], triangle[0]))) / 2.0;
            triangles.push_back(triangle);
        }
        result.hasFace = !triangles.empty();
    }

    double nearest = std::numeric_limits<double>::max();
    if (lines.size() == 2 && !result.hasFace) {
        for (std::size_t i = 0; i + 1 < lines[0].size(); ++i) {
            for (std::size_t j = 0; j + 1 < lines[1].size(); ++j) {
                nearest = std::min(nearest, segmentDistance(lines[0][i], lines[0][i + 1],
                                                            lines[1][j], lines[1][j + 1]));
            }
        }
    } else if (lines.size() == 1 && result.hasFace) {
        // From the points of the edge; fine for an edge that runs along or
        // away from the face, which is what gets measured.
        for (const Vec& point : lines[0]) {
            for (const auto& triangle : triangles) {
                nearest = std::min(nearest,
                                   triangleDistance(point, triangle[0], triangle[1], triangle[2]));
            }
        }
    }
    if (nearest < std::numeric_limits<double>::max()) {
        result.distance = nearest;
    }
    return result;
}

namespace {

constexpr double kRadian = 180.0 / 3.14159265358979323846;

Vec unit(const Vec& a) {
    const double size = length(a);
    return size > 1e-18 ? mul(a, 1.0 / size) : Vec{0, 0, 0};
}

// What an edge is, as far as measuring goes.
struct EdgeShape {
    std::vector<Vec> points;
    double length = 0.0;
    bool straight = false;
    bool round = false;   // lies on a circle
    bool closed = false;  // a full circle
    Vec centre{};
    double radius = 0.0;
    double arcLength = 0.0;  // round edges only: the length along the true arc
    Vec direction{};      // straight edges only, unit length
};

std::optional<EdgeShape> edgeShape(const Mesh& mesh, int index) {
    if (index < 0 || index >= static_cast<int>(mesh.edges.size())) {
        return std::nullopt;
    }
    EdgeShape shape;
    shape.points = pointsOf(mesh.edges[static_cast<std::size_t>(index)]);
    const std::size_t n = shape.points.size();
    if (n < 2) {
        return std::nullopt;
    }
    for (std::size_t i = 0; i + 1 < n; ++i) {
        shape.length += length(sub(shape.points[i + 1], shape.points[i]));
    }
    const Vec& first = shape.points.front();
    const Vec& last = shape.points.back();
    const double tolerance = std::max(shape.length, 1e-9) * 1e-4;

    // Straight: every point on the line through the ends.
    const Vec chord = sub(last, first);
    if (length(chord) > tolerance) {
        shape.direction = unit(chord);
        shape.straight = true;
        for (const Vec& p : shape.points) {
            if (length(cross(sub(p, first), shape.direction)) > tolerance) {
                shape.straight = false;
                break;
            }
        }
    }
    if (shape.straight || n < 4) {
        return shape;
    }

    // Round: every point the same distance from the centre of the circle
    // through three of them.
    shape.closed = length(chord) <= tolerance;
    const Vec& a = first;
    const Vec& b = shape.points[n / 3];
    const Vec& c = shape.points[(2 * n) / 3];
    const Vec ab = sub(b, a), ac = sub(c, a);
    const Vec normal = cross(ab, ac);
    const double nn = dot(normal, normal);
    if (nn < 1e-18) {
        return shape;
    }
    const Vec toCentre = mul(add(mul(cross(normal, ab), dot(ac, ac)), mul(cross(ac, normal), dot(ab, ab))),
                             1.0 / (2.0 * nn));
    shape.centre = add(a, toCentre);
    shape.radius = length(toCentre);
    shape.round = true;
    for (const Vec& p : shape.points) {
        if (std::abs(length(sub(p, shape.centre)) - shape.radius) > shape.radius * 2e-3) {
            shape.round = false;
            break;
        }
    }
    if (shape.round) {
        // The true length of the arc, not that of its chords: the angle each
        // chord spans, added up, times the radius.
        double angle = 0.0;
        for (std::size_t i = 0; i + 1 < n; ++i) {
            const double chord = length(sub(shape.points[i + 1], shape.points[i]));
            angle += 2.0 * std::asin(std::clamp(chord / (2.0 * shape.radius), 0.0, 1.0));
        }
        shape.arcLength = shape.radius * angle;
    }
    return shape;
}

// What a face is: its triangles, and its plane when it is flat.
struct FaceShape {
    std::vector<std::array<Vec, 3>> triangles;
    double area = 0.0;
    Vec centre{};
    bool flat = false;
    Vec normal{};
};

std::optional<FaceShape> faceShape(const Mesh& mesh, int index) {
    if (index < 0) {
        return std::nullopt;
    }
    FaceShape shape;
    const auto corner = [&](std::size_t i) {
        const std::size_t v = static_cast<std::size_t>(mesh.indices[i]) * 3;
        return Vec{mesh.positions[v], mesh.positions[v + 1], mesh.positions[v + 2]};
    };
    Vec normalSum{};
    Vec centreSum{};
    for (std::size_t t = 0; t < mesh.triangleFace.size() && t * 3 + 2 < mesh.indices.size(); ++t) {
        if (static_cast<int>(mesh.triangleFace[t]) != index) {
            continue;
        }
        const std::array<Vec, 3> triangle = {corner(t * 3), corner(t * 3 + 1), corner(t * 3 + 2)};
        const Vec n = cross(sub(triangle[1], triangle[0]), sub(triangle[2], triangle[0]));
        const double area = length(n) / 2.0;
        shape.area += area;
        normalSum = add(normalSum, n);
        centreSum = add(centreSum, mul(add(add(triangle[0], triangle[1]), triangle[2]), area / 3.0));
        shape.triangles.push_back(triangle);
    }
    if (shape.triangles.empty() || shape.area <= 0.0) {
        return std::nullopt;
    }
    shape.centre = mul(centreSum, 1.0 / shape.area);
    shape.normal = unit(normalSum);
    // Flat when the facets add up to nearly the whole area in one direction
    // and no corner leaves the plane.
    shape.flat = length(normalSum) / 2.0 > shape.area * 0.9999;
    const double tolerance = std::sqrt(shape.area) * 1e-4;
    for (const auto& triangle : shape.triangles) {
        for (const Vec& p : triangle) {
            if (std::abs(dot(sub(p, shape.centre), shape.normal)) > tolerance) {
                shape.flat = false;
            }
        }
    }
    return shape;
}

// Closest points of two segments.
void segmentClosest(const Vec& p1, const Vec& q1, const Vec& p2, const Vec& q2, Vec& on1, Vec& on2) {
    const Vec d1 = sub(q1, p1), d2 = sub(q2, p2), r = sub(p1, p2);
    const double a = dot(d1, d1), e = dot(d2, d2), f = dot(d2, r);
    double s = 0.0, t = 0.0;
    if (a > 1e-18 || e > 1e-18) {
        if (a <= 1e-18) {
            t = std::clamp(f / e, 0.0, 1.0);
        } else {
            const double c = dot(d1, r);
            if (e <= 1e-18) {
                s = std::clamp(-c / a, 0.0, 1.0);
            } else {
                const double b = dot(d1, d2);
                const double denominator = a * e - b * b;
                if (denominator > 1e-18) {
                    s = std::clamp((b * f - c * e) / denominator, 0.0, 1.0);
                }
                t = (b * s + f) / e;
                if (t < 0.0) {
                    t = 0.0;
                    s = std::clamp(-c / a, 0.0, 1.0);
                } else if (t > 1.0) {
                    t = 1.0;
                    s = std::clamp((b - c) / a, 0.0, 1.0);
                }
            }
        }
    }
    on1 = add(p1, mul(d1, s));
    on2 = add(p2, mul(d2, t));
}

// Closest point of triangle abc to p.
Vec triangleClosest(const Vec& p, const Vec& a, const Vec& b, const Vec& c) {
    const Vec ab = sub(b, a), ac = sub(c, a), ap = sub(p, a);
    const double d1 = dot(ab, ap), d2 = dot(ac, ap);
    if (d1 <= 0.0 && d2 <= 0.0) return a;
    const Vec bp = sub(p, b);
    const double d3 = dot(ab, bp), d4 = dot(ac, bp);
    if (d3 >= 0.0 && d4 <= d3) return b;
    const double vc = d1 * d4 - d3 * d2;
    if (vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0) return add(a, mul(ab, d1 / (d1 - d3)));
    const Vec cp = sub(p, c);
    const double d5 = dot(ab, cp), d6 = dot(ac, cp);
    if (d6 >= 0.0 && d5 <= d6) return c;
    const double vb = d5 * d2 - d1 * d6;
    if (vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0) return add(a, mul(ac, d2 / (d2 - d6)));
    const double va = d3 * d6 - d5 * d4;
    if (va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0) {
        return add(b, mul(sub(c, b), (d4 - d3) / ((d4 - d3) + (d5 - d6))));
    }
    const double denominator = 1.0 / (va + vb + vc);
    return add(a, add(mul(ab, vb * denominator), mul(ac, vc * denominator)));
}

std::array<double, 3> out(const Vec& v) { return {v[0], v[1], v[2]}; }

Reading between(const Vec& from, const Vec& to, bool approximate = false) {
    Reading reading;
    reading.kind = Reading::Kind::Distance;
    reading.value = length(sub(to, from));
    reading.from = out(from);
    reading.to = out(to);
    reading.approximate = approximate;
    return reading;
}

// A point against an edge: the nearest point of the edge.
Reading pointToEdge(const Vec& p, const EdgeShape& edge) {
    Vec best = edge.points.front();
    double nearest = std::numeric_limits<double>::max();
    for (std::size_t i = 0; i + 1 < edge.points.size(); ++i) {
        Vec on1, on2;
        segmentClosest(p, p, edge.points[i], edge.points[i + 1], on1, on2);
        const double distance = length(sub(on2, p));
        if (distance < nearest) {
            nearest = distance;
            best = on2;
        }
    }
    return between(p, best, !edge.straight);
}

// A point against a face: square to a flat face, else the nearest facet.
Reading pointToFace(const Vec& p, const FaceShape& face) {
    if (face.flat) {
        const double height = dot(sub(p, face.centre), face.normal);
        return between(p, sub(p, mul(face.normal, height)));
    }
    Vec best = face.triangles.front()[0];
    double nearest = std::numeric_limits<double>::max();
    for (const auto& triangle : face.triangles) {
        const Vec on = triangleClosest(p, triangle[0], triangle[1], triangle[2]);
        const double distance = length(sub(on, p));
        if (distance < nearest) {
            nearest = distance;
            best = on;
        }
    }
    return between(p, best, true);
}

Reading angleBetween(const Vec& d1, const Vec& d2, const Vec& from, const Vec& to) {
    Reading reading;
    reading.kind = Reading::Kind::Angle;
    const double cosine = std::clamp(std::abs(dot(d1, d2)), 0.0, 1.0);
    reading.value = std::acos(cosine) * kRadian;
    reading.from = out(from);
    reading.to = out(to);
    return reading;
}

// The point an edge stands for when measured against something else: the
// centre of a round edge.
std::optional<Vec> pointOfEdge(const EdgeShape& edge) {
    return edge.round ? std::optional<Vec>(edge.centre) : std::nullopt;
}

Reading edgeToEdge(const EdgeShape& a, const EdgeShape& b) {
    const auto pa = pointOfEdge(a), pb = pointOfEdge(b);
    if (pa && pb) {
        return between(*pa, *pb);
    }
    if (pa) {
        return pointToEdge(*pa, b);
    }
    if (pb) {
        Reading reading = pointToEdge(*pb, a);
        std::swap(reading.from, reading.to);
        return reading;
    }
    if (a.straight && b.straight) {
        const Vec middle = mul(add(a.points.front(), a.points.back()), 0.5);
        if (length(cross(a.direction, b.direction)) < 1e-6) {
            // Parallel: square across, from the middle of the first.
            const Vec offset = sub(middle, b.points.front());
            const Vec foot = add(b.points.front(), mul(b.direction, dot(offset, b.direction)));
            return between(middle, foot);
        }
        Vec on1, on2;
        segmentClosest(a.points.front(), a.points.back(), b.points.front(), b.points.back(), on1, on2);
        if (length(sub(on1, on2)) < std::max(a.length, b.length) * 1e-6) {
            // They meet: the angle between them is what there is to read.
            return angleBetween(a.direction, b.direction, middle,
                                mul(add(b.points.front(), b.points.back()), 0.5));
        }
        return between(on1, on2);
    }
    Reading best;
    best.value = std::numeric_limits<double>::max();
    for (std::size_t i = 0; i + 1 < a.points.size(); ++i) {
        for (std::size_t j = 0; j + 1 < b.points.size(); ++j) {
            Vec on1, on2;
            segmentClosest(a.points[i], a.points[i + 1], b.points[j], b.points[j + 1], on1, on2);
            if (length(sub(on1, on2)) < best.value) {
                best = between(on1, on2, true);
            }
        }
    }
    return best;
}

Reading edgeToFace(const EdgeShape& edge, const FaceShape& face) {
    if (const auto centre = pointOfEdge(edge)) {
        return pointToFace(*centre, face);
    }
    if (edge.straight && face.flat && std::abs(dot(edge.direction, face.normal)) < 1e-6) {
        return pointToFace(mul(add(edge.points.front(), edge.points.back()), 0.5), face);
    }
    Reading best;
    best.value = std::numeric_limits<double>::max();
    for (const Vec& p : edge.points) {
        const Reading reading = pointToFace(p, face);
        if (reading.value < best.value) {
            best = reading;
        }
    }
    best.approximate = best.approximate || !edge.straight;
    return best;
}

Reading faceToFace(const FaceShape& a, const FaceShape& b) {
    if (a.flat && b.flat) {
        if (length(cross(a.normal, b.normal)) < 1e-6) {
            return pointToFace(a.centre, b);
        }
        return angleBetween(a.normal, b.normal, a.centre, b.centre);
    }
    Reading best;
    best.value = std::numeric_limits<double>::max();
    const auto sweep = [&](const FaceShape& points, const FaceShape& surface, bool swapEnds) {
        for (const auto& triangle : points.triangles) {
            for (const Vec& p : triangle) {
                Reading reading = pointToFace(p, surface);
                if (reading.value < best.value) {
                    if (swapEnds) {
                        std::swap(reading.from, reading.to);
                    }
                    best = reading;
                }
            }
        }
    };
    sweep(a, b, false);
    sweep(b, a, true);
    best.approximate = true;
    return best;
}

Vec in(const std::array<double, 3>& v) { return {v[0], v[1], v[2]}; }

}  // namespace

std::optional<FacePlane> facePlane(const Mesh& mesh, int face) {
    const auto shape = faceShape(mesh, face);
    if (!shape || !shape->flat) {
        return std::nullopt;
    }
    return FacePlane{out(shape->centre), out(shape->normal)};
}

std::optional<Reading> measureOne(const Mesh& mesh, const MeasureTarget& target) {
    if (target.kind == MeasureTarget::Kind::Edge) {
        const auto edge = edgeShape(mesh, target.index);
        if (!edge) {
            return std::nullopt;
        }
        Reading reading;
        if (edge->round && edge->closed) {
            reading.kind = Reading::Kind::Diameter;
            reading.value = 2.0 * edge->radius;
            reading.along = edge->arcLength;
            const Vec rim = edge->points.front();
            reading.from = out(rim);
            reading.to = out(sub(mul(edge->centre, 2.0), rim));
        } else if (edge->round) {
            reading.kind = Reading::Kind::Radius;
            reading.value = edge->radius;
            reading.along = edge->arcLength;
            reading.from = out(edge->centre);
            reading.to = out(edge->points[edge->points.size() / 2]);
        } else {
            reading.kind = Reading::Kind::Length;
            reading.value = edge->length;
            reading.from = out(edge->points.front());
            reading.to = out(edge->points.back());
            reading.approximate = !edge->straight;
        }
        return reading;
    }
    if (target.kind == MeasureTarget::Kind::Face) {
        const auto face = faceShape(mesh, target.index);
        if (!face) {
            return std::nullopt;
        }
        Reading reading;
        reading.kind = Reading::Kind::Area;
        reading.value = face->area;
        reading.from = reading.to = out(face->centre);
        reading.approximate = !face->flat;
        if (face->flat) {
            // A flat face with a round edge on its boundary is cut into
            // facets along that edge, so its area runs slightly short too.
            const double tolerance = std::sqrt(face->area) * 1e-4;
            for (std::size_t e = 0; e < mesh.edges.size() && !reading.approximate; ++e) {
                const auto edge = edgeShape(mesh, static_cast<int>(e));
                if (!edge || edge->straight || edge->points.size() < 3) {
                    continue;
                }
                bool onFace = true;
                for (const Vec& p : edge->points) {
                    onFace = onFace && std::abs(dot(sub(p, face->centre), face->normal)) <= tolerance;
                }
                if (!onFace) {
                    continue;
                }
                // In the plane: on this face when it runs along its facets.
                // The edge and the facets are split separately, so they
                // only nearly meet.
                const Vec& probe = edge->points[edge->points.size() / 2];
                for (const auto& triangle : face->triangles) {
                    const Vec on = triangleClosest(probe, triangle[0], triangle[1], triangle[2]);
                    if (length(sub(on, probe)) <= std::sqrt(face->area) * 0.02) {
                        reading.approximate = true;
                        break;
                    }
                }
            }
        }
        return reading;
    }
    return std::nullopt;
}

std::optional<Reading> measureBetween(const Mesh& mesh, const MeasureTarget& a,
                                      const MeasureTarget& b) {
    using Kind = MeasureTarget::Kind;
    if (a == b) {
        return std::nullopt;
    }
    // Vertices first, then edges, then faces, so each pair is handled once.
    if (static_cast<int>(a.kind) > static_cast<int>(b.kind)) {
        auto reading = measureBetween(mesh, b, a);
        if (reading) {
            std::swap(reading->from, reading->to);
        }
        return reading;
    }
    if (a.kind == Kind::Vertex && b.kind == Kind::Vertex) {
        return between(in(a.point), in(b.point));
    }
    if (a.kind == Kind::Vertex && b.kind == Kind::Edge) {
        const auto edge = edgeShape(mesh, b.index);
        if (!edge) {
            return std::nullopt;
        }
        if (const auto centre = pointOfEdge(*edge)) {
            return between(in(a.point), *centre);
        }
        return pointToEdge(in(a.point), *edge);
    }
    if (a.kind == Kind::Vertex && b.kind == Kind::Face) {
        const auto face = faceShape(mesh, b.index);
        return face ? std::optional<Reading>(pointToFace(in(a.point), *face)) : std::nullopt;
    }
    if (a.kind == Kind::Edge && b.kind == Kind::Edge) {
        const auto first = edgeShape(mesh, a.index), second = edgeShape(mesh, b.index);
        return first && second ? std::optional<Reading>(edgeToEdge(*first, *second)) : std::nullopt;
    }
    if (a.kind == Kind::Edge && b.kind == Kind::Face) {
        const auto edge = edgeShape(mesh, a.index);
        const auto face = faceShape(mesh, b.index);
        return edge && face ? std::optional<Reading>(edgeToFace(*edge, *face)) : std::nullopt;
    }
    const auto first = faceShape(mesh, a.index), second = faceShape(mesh, b.index);
    return first && second ? std::optional<Reading>(faceToFace(*first, *second)) : std::nullopt;
}

}  // namespace ctrl3d::geom
