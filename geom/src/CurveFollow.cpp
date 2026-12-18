// A path on the model for a robot's tool to follow.

#include "ctrl3d/geom/CurveFollow.h"

#include <algorithm>
#include <cmath>

namespace ctrl3d::geom {

namespace {

using V = std::array<double, 3>;

V sub(const V& a, const V& b) { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }
V add(const V& a, const V& b) { return {a[0] + b[0], a[1] + b[1], a[2] + b[2]}; }
V mul(const V& a, double s) { return {a[0] * s, a[1] * s, a[2] * s}; }
double dot(const V& a, const V& b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
V cross(const V& a, const V& b) { return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]}; }
double length(const V& a) { return std::sqrt(dot(a, a)); }

// The nearest point of a triangle to p (Ericson).
V closestOnTriangle(const V& p, const V& a, const V& b, const V& c) {
    const V ab = sub(b, a), ac = sub(c, a), ap = sub(p, a);
    const double d1 = dot(ab, ap), d2 = dot(ac, ap);
    if (d1 <= 0 && d2 <= 0) return a;
    const V bp = sub(p, b);
    const double d3 = dot(ab, bp), d4 = dot(ac, bp);
    if (d3 >= 0 && d4 <= d3) return b;
    const double vc = d1 * d4 - d3 * d2;
    if (vc <= 0 && d1 >= 0 && d3 <= 0) return add(a, mul(ab, d1 / (d1 - d3)));
    const V cp = sub(p, c);
    const double d5 = dot(ab, cp), d6 = dot(ac, cp);
    if (d6 >= 0 && d5 <= d6) return c;
    const double vb = d5 * d2 - d1 * d6;
    if (vb <= 0 && d2 >= 0 && d6 <= 0) return add(a, mul(ac, d2 / (d2 - d6)));
    const double va = d3 * d6 - d5 * d4;
    if (va <= 0 && (d4 - d3) >= 0 && (d5 - d6) >= 0) return add(b, mul(sub(c, b), (d4 - d3) / ((d4 - d3) + (d5 - d6))));
    const double denom = 1.0 / (va + vb + vc);
    return add(a, add(mul(ab, vb * denom), mul(ac, vc * denom)));
}

// Where p lies along a polyline: the distance to it and the arc length there.
struct OnLine {
    double distance = 1e300, at = 0.0;
};
OnLine project(const std::vector<V>& line, const V& p) {
    OnLine best;
    double run = 0.0;
    for (std::size_t i = 0; i + 1 < line.size(); ++i) {
        const V d = sub(line[i + 1], line[i]);
        const double l = length(d);
        const double t = l > 0 ? std::clamp(dot(sub(p, line[i]), d) / (l * l), 0.0, 1.0) : 0.0;
        const double dist = length(sub(p, add(line[i], mul(d, t))));
        if (dist < best.distance) best = {dist, run + t * l};
        run += l;
    }
    return best;
}

// The piece of a polyline between two arc lengths (in that direction), its corners kept.
std::vector<V> piece(const std::vector<V>& line, double from, double to) {
    std::vector<double> at{0.0};
    for (std::size_t i = 0; i + 1 < line.size(); ++i) at.push_back(at.back() + length(sub(line[i + 1], line[i])));
    const auto pointAt = [&](double s) {
        for (std::size_t i = 0; i + 1 < line.size(); ++i) {
            if (s <= at[i + 1] || i + 2 == line.size()) {
                const double l = at[i + 1] - at[i];
                const double t = l > 0 ? std::clamp((s - at[i]) / l, 0.0, 1.0) : 0.0;
                return add(line[i], mul(sub(line[i + 1], line[i]), t));
            }
        }
        return line.back();
    };
    std::vector<V> out{pointAt(from)};
    if (from < to) {
        for (std::size_t i = 0; i < at.size(); ++i) {
            if (at[i] > from && at[i] < to) out.push_back(line[i]);
        }
    } else {
        for (std::size_t i = at.size(); i-- > 0;) {
            if (at[i] < from && at[i] > to) out.push_back(line[i]);
        }
    }
    out.push_back(pointAt(to));
    return out;
}

}  // namespace

std::optional<std::array<double, 3>> surfaceNormal(const Mesh& mesh, const std::array<double, 3>& point, double tolerance) {
    // The free side: of the directions round the point, those a short step along which leaves every
    // solid (a ray straight up crosses an even number of faces); their mean. On a face that is its
    // normal; in an inside corner (a fillet weld's) it halves the corner; where two parts touch
    // face to face, the hidden faces do not count.
    const double r = std::max(0.2, 2.0 * tolerance);
    // The triangles that may be crossed by a ray up from near the point: their XZ boxes about it.
    std::vector<std::array<V, 3>> near;
    bool touches = false;
    for (std::size_t t = 0; t + 2 < mesh.indices.size(); t += 3) {
        std::array<V, 3> p;
        for (int k = 0; k < 3; ++k) {
            const std::size_t v = mesh.indices[t + static_cast<std::size_t>(k)] * 3ull;
            p[static_cast<std::size_t>(k)] = {mesh.positions[v], mesh.positions[v + 1], mesh.positions[v + 2]};
        }
        const double x0 = std::min({p[0][0], p[1][0], p[2][0]}), x1 = std::max({p[0][0], p[1][0], p[2][0]});
        const double z0 = std::min({p[0][2], p[1][2], p[2][2]}), z1 = std::max({p[0][2], p[1][2], p[2][2]});
        if (x1 < point[0] - r || x0 > point[0] + r || z1 < point[2] - r || z0 > point[2] + r) continue;
        const double y1 = std::max({p[0][1], p[1][1], p[2][1]});
        if (y1 < point[1] - r) continue;
        if (!touches && length(sub(point, closestOnTriangle(point, p[0], p[1], p[2]))) <= tolerance) touches = true;
        near.push_back(p);
    }
    if (!touches) return std::nullopt;
    const auto inside = [&](V q) {
        // A tiny nudge off any edge or vertex the ray could run along.
        q[0] += 1.7e-5;
        q[2] += 2.3e-5;
        int hits = 0;
        for (const auto& tri : near) {
            const V& a = tri[0];
            const V& b = tri[1];
            const V& c = tri[2];
            const double d = (b[2] - c[2]) * (a[0] - c[0]) + (c[0] - b[0]) * (a[2] - c[2]);
            if (std::fabs(d) < 1e-12) continue;  // edge-on from above
            const double l1 = ((b[2] - c[2]) * (q[0] - c[0]) + (c[0] - b[0]) * (q[2] - c[2])) / d;
            const double l2 = ((c[2] - a[2]) * (q[0] - c[0]) + (a[0] - c[0]) * (q[2] - c[2])) / d;
            const double l3 = 1.0 - l1 - l2;
            if (l1 < 0 || l2 < 0 || l3 < 0) continue;
            const double y = l1 * a[1] + l2 * b[1] + l3 * c[1];
            if (y > q[1]) ++hits;
        }
        return hits % 2 == 1;
    };
    V sum{0, 0, 0};
    int free = 0;
    constexpr int samples = 800;
    const double golden = 3.14159265358979323846 * (3.0 - std::sqrt(5.0));
    for (int i = 0; i < samples; ++i) {
        const double y = 1.0 - 2.0 * (i + 0.5) / samples;
        const double rad = std::sqrt(std::max(0.0, 1.0 - y * y));
        const V d{std::cos(golden * i) * rad, y, std::sin(golden * i) * rad};
        if (!inside(add(point, mul(d, r)))) {
            sum = add(sum, d);
            ++free;
        }
    }
    if (free == 0 || free == samples) return std::nullopt;
    const double l = length(sum);
    if (l < 1e-9) return std::nullopt;
    return mul(sum, 1.0 / l);
}

std::vector<PathPoint> followCurve(const AssemblyResult& built, const std::vector<std::array<double, 3>>& picked, const CurveOptions& options) {
    std::vector<PathPoint> out;
    if (picked.empty()) return out;
    std::vector<std::vector<V>> edges;
    for (const auto& e : built.mesh.edges) {
        std::vector<V> line;
        for (std::size_t i = 0; i + 2 < e.size(); i += 3) line.push_back({e[i], e[i + 1], e[i + 2]});
        if (line.size() >= 2) edges.push_back(std::move(line));
    }
    // The route: picked points joined along an edge where both lie on it.
    std::vector<V> route{picked.front()};
    std::vector<bool> corner{true};
    for (std::size_t i = 0; i + 1 < picked.size(); ++i) {
        const V& a = picked[i];
        const V& b = picked[i + 1];
        std::vector<V> best;
        if (options.alongEdges) {
            double bestLength = 1e300;
            for (const auto& line : edges) {
                const OnLine pa = project(line, a), pb = project(line, b);
                if (pa.distance > options.tolerance || pb.distance > options.tolerance) continue;
                std::vector<V> run = piece(line, pa.at, pb.at);
                // A closed edge: the shorter way round.
                const bool closed = length(sub(line.front(), line.back())) < 1e-6;
                if (closed) {
                    double total = 0.0;
                    for (std::size_t k = 0; k + 1 < line.size(); ++k) total += length(sub(line[k + 1], line[k]));
                    const double direct = std::fabs(pb.at - pa.at);
                    if (total - direct < direct) {
                        // Round the other way: through the seam.
                        std::vector<V> first = piece(line, pa.at, pa.at < pb.at ? 0.0 : total);
                        std::vector<V> second = piece(line, pa.at < pb.at ? total : 0.0, pb.at);
                        run = first;
                        run.insert(run.end(), second.begin() + 1, second.end());
                    }
                }
                double l = 0.0;
                for (std::size_t k = 0; k + 1 < run.size(); ++k) l += length(sub(run[k + 1], run[k]));
                if (l < bestLength) {
                    bestLength = l;
                    best = std::move(run);
                }
            }
        }
        if (best.size() < 2) best = {a, b};
        for (std::size_t k = 1; k < best.size(); ++k) {
            route.push_back(best[k]);
            corner.push_back(k + 1 == best.size());
        }
    }
    // Evenly spaced along the route: a point every 'spacing' of its length, and its corners (the
    // picked points, and where it turns sharply) kept, the spacing evened out between them.
    const double spacing = std::max(0.5, options.spacing);
    std::vector<std::size_t> keepAt{0};
    for (std::size_t i = 1; i + 1 < route.size(); ++i) {
        const V d = sub(route[i], route[i - 1]), e = sub(route[i + 1], route[i]);
        const double ld = length(d), le = length(e);
        const bool sharp = ld > 1e-9 && le > 1e-9 && dot(d, e) / (ld * le) < std::cos(20.0 * 3.14159265358979323846 / 180.0);
        if (corner[i] || sharp) keepAt.push_back(i);
    }
    keepAt.push_back(route.size() - 1);
    std::vector<V> spaced{route.front()};
    for (std::size_t k = 0; k + 1 < keepAt.size(); ++k) {
        // The piece between two kept points, its length, and points along it.
        const std::size_t from = keepAt[k], to = keepAt[k + 1];
        double total = 0.0;
        for (std::size_t i = from; i < to; ++i) total += length(sub(route[i + 1], route[i]));
        if (total < 1e-9) continue;
        const int n = std::max(1, static_cast<int>(std::lround(total / spacing)));
        const double step = total / n;
        double run = 0.0;
        int next = 1;
        for (std::size_t i = from; i < to && next < n; ++i) {
            const V d = sub(route[i + 1], route[i]);
            const double l = length(d);
            while (next < n && run + l >= next * step - 1e-9) {
                const double t = l > 0 ? (next * step - run) / l : 0.0;
                spaced.push_back(add(route[i], mul(d, t)));
                ++next;
            }
            run += l;
        }
        spaced.push_back(route[to]);
    }
    for (const V& p : spaced) {
        PathPoint q;
        q.position = p;
        if (options.normal) {
            const double l = length(*options.normal);
            q.normal = l > 0 ? mul(*options.normal, 1.0 / l) : V{0, 1, 0};
        } else if (auto n = surfaceNormal(built.mesh, p, options.tolerance)) {
            q.normal = *n;
        } else {
            q.normal = out.empty() ? V{0, 1, 0} : out.back().normal;
        }
        out.push_back(q);
    }
    return out;
}

std::vector<std::array<double, 3>> edgeAt(const AssemblyResult& built, const std::array<double, 3>& point, double tolerance, bool tangent, double turn) {
    std::vector<std::vector<V>> edges;
    for (const auto& e : built.mesh.edges) {
        std::vector<V> line;
        for (std::size_t i = 0; i + 2 < e.size(); i += 3) line.push_back({e[i], e[i + 1], e[i + 2]});
        if (line.size() >= 2) edges.push_back(std::move(line));
    }
    int nearest = -1;
    double best = tolerance;
    for (std::size_t k = 0; k < edges.size(); ++k) {
        const double d = project(edges[k], point).distance;
        if (d <= best) best = d, nearest = static_cast<int>(k);
    }
    if (nearest < 0) return {};
    std::vector<V> chain = edges[static_cast<std::size_t>(nearest)];
    if (!tangent) return chain;
    const double same = 1e-3;
    const double cosTurn = std::cos(turn * 3.14159265358979323846 / 180.0);
    std::vector<bool> used(edges.size(), false);
    used[static_cast<std::size_t>(nearest)] = true;
    const auto closed = [&] { return chain.size() > 2 && length(sub(chain.front(), chain.back())) < same; };
    const auto direction = [](const V& from, const V& to) {
        const V d = sub(to, from);
        const double l = length(d);
        return l > 0 ? mul(d, 1.0 / l) : d;
    };
    // Grows the chain at its end (then, reversed, at its start) by the edge that goes on straightest.
    for (int side = 0; side < 2; ++side) {
        while (!closed()) {
            const V end = chain.back();
            const V out = direction(chain[chain.size() - 2], end);
            int pick = -1;
            bool flip = false;
            double straightest = cosTurn;
            for (std::size_t k = 0; k < edges.size(); ++k) {
                if (used[k]) continue;
                const auto& e = edges[k];
                for (int f = 0; f < 2; ++f) {
                    const V& a = f ? e.back() : e.front();
                    const V& b = f ? e[e.size() - 2] : e[1];
                    if (length(sub(a, end)) > same) continue;
                    const double c = dot(out, direction(a, b));
                    if (c >= straightest) straightest = c, pick = static_cast<int>(k), flip = f;
                }
            }
            if (pick < 0) break;
            used[static_cast<std::size_t>(pick)] = true;
            std::vector<V> e = edges[static_cast<std::size_t>(pick)];
            if (flip) std::reverse(e.begin(), e.end());
            chain.insert(chain.end(), e.begin() + 1, e.end());
        }
        if (closed()) break;
        std::reverse(chain.begin(), chain.end());
    }
    return chain;
}

std::vector<Hole> holesOf(const AssemblyResult& built, double minDiameter, double maxDiameter, const std::optional<std::array<double, 3>>& facingIn) {
    std::vector<Hole> found;
    std::optional<V> facing;
    if (facingIn && length(*facingIn) > 1e-9) facing = mul(*facingIn, 1.0 / length(*facingIn));
    for (const auto& e : built.mesh.edges) {
        std::vector<V> line;
        for (std::size_t i = 0; i + 2 < e.size(); i += 3) line.push_back({e[i], e[i + 1], e[i + 2]});
        if (line.size() < 8 || length(sub(line.front(), line.back())) > 1e-3) continue;  // closed, and round enough to tell
        line.pop_back();
        V c{0, 0, 0};
        for (const auto& p : line) c = add(c, p);
        c = mul(c, 1.0 / static_cast<double>(line.size()));
        // Its plane (Newell) and radius; round when every point is near the mean radius.
        V nrm{0, 0, 0};
        for (std::size_t i = 0; i < line.size(); ++i) nrm = add(nrm, cross(sub(line[i], c), sub(line[(i + 1) % line.size()], c)));
        if (length(nrm) < 1e-9) continue;
        nrm = mul(nrm, 1.0 / length(nrm));
        double r = 0.0;
        for (const auto& p : line) r += length(sub(p, c));
        r /= static_cast<double>(line.size());
        bool round = r > 1e-6;
        for (const auto& p : line) {
            if (std::fabs(length(sub(p, c)) - r) > std::max(0.02 * r, 0.05) || std::fabs(dot(sub(p, c), nrm)) > std::max(0.02 * r, 0.05)) round = false;
        }
        if (!round || 2 * r < minDiameter || 2 * r > maxDiameter) continue;
        // Out of the material: the face's normal just outside the rim.
        V out = nrm;
        const V radial = mul(sub(line.front(), c), 1.0 / length(sub(line.front(), c)));
        if (auto n = surfaceNormal(built.mesh, add(c, mul(radial, r + std::max(0.5, 0.05 * r))), 0.5)) {
            out = dot(*n, nrm) >= 0 ? nrm : mul(nrm, -1.0);
        } else if (facing && dot(*facing, nrm) < 0) {
            out = mul(nrm, -1.0);
        }
        if (facing && dot(out, *facing) < std::cos(45.0 * 3.14159265358979323846 / 180.0)) continue;
        Hole h;
        h.centre = c;
        h.normal = out;
        h.diameter = 2 * r;
        found.push_back(h);
    }
    if (!facing) return found;
    // Of the rims on one axis, the one farthest along 'facing'.
    std::vector<Hole> kept;
    for (const auto& h : found) {
        bool replaced = false, beaten = false;
        for (auto& k : kept) {
            const V d = sub(h.centre, k.centre);
            const V across = sub(d, mul(k.normal, dot(d, k.normal)));
            if (length(across) > 0.1 * k.diameter || std::fabs(h.diameter - k.diameter) > 0.05 * k.diameter) continue;
            if (dot(h.centre, *facing) > dot(k.centre, *facing)) k = h, replaced = true;
            else beaten = true;
        }
        if (!replaced && !beaten) kept.push_back(h);
    }
    return kept;
}

}  // namespace ctrl3d::geom
