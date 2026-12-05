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

}  // namespace ctrl3d::geom
