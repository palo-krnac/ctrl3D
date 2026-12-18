// Spray painting simulated.

#include "ctrl3d/geom/Paint.h"

#include <algorithm>
#include <array>
#include <cmath>

namespace ctrl3d::geom {

namespace {
using V = std::array<double, 3>;
V sub(const V& a, const V& b) { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }
V cross(const V& a, const V& b) { return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]}; }
double dot(const V& a, const V& b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
double len(const V& a) { return std::sqrt(dot(a, a)); }
V mid(const V& a, const V& b) { return {(a[0] + b[0]) / 2, (a[1] + b[1]) / 2, (a[2] + b[2]) / 2}; }

// Cuts a triangle until its longest edge is at most 'cell'.
void split(const V& a, const V& b, const V& c, double cell, std::vector<std::array<V, 3>>& out, int depth = 0) {
    const double ab = len(sub(a, b)), bc = len(sub(b, c)), ca = len(sub(c, a));
    if (std::max({ab, bc, ca}) <= cell || depth > 14) {
        out.push_back({a, b, c});
        return;
    }
    // Halve the longest edge.
    if (ab >= bc && ab >= ca) {
        const V m = mid(a, b);
        split(a, m, c, cell, out, depth + 1);
        split(m, b, c, cell, out, depth + 1);
    } else if (bc >= ca) {
        const V m = mid(b, c);
        split(a, b, m, cell, out, depth + 1);
        split(a, m, c, cell, out, depth + 1);
    } else {
        const V m = mid(c, a);
        split(a, b, m, cell, out, depth + 1);
        split(m, b, c, cell, out, depth + 1);
    }
}
}  // namespace

std::uint32_t paintColor(double t, double wanted) {
    const double w = wanted > 0 ? wanted : 1.0;
    const double x = std::clamp(t / w, 0.0, 2.0);  // 0 blue, 1 green, 2 red
    double r, g, b;
    if (t <= 1e-9) {
        r = 0.55, g = 0.6, b = 0.7;  // nothing: grey-blue
    } else if (x < 1.0) {
        r = 0.1, g = 0.3 + 0.6 * x, b = 0.9 - 0.8 * x;
    } else {
        r = 0.1 + 0.85 * (x - 1.0), g = 0.9 - 0.75 * (x - 1.0), b = 0.1;
    }
    const auto c = [](double v) { return static_cast<std::uint32_t>(std::lround(std::clamp(v, 0.0, 1.0) * 255.0)); };
    return 0xFF000000u | (c(r) << 16) | (c(g) << 8) | c(b);
}

PaintResult paintSimulation(const AssemblyResult& built, const std::vector<core::ComponentId>& targets, const std::vector<core::Transform>& gun, double dt,
                            const PaintGun& s, double cell, double wanted, const std::optional<std::array<double, 3>>& facingIn) {
    PaintResult out;
    std::vector<std::array<V, 3>> tris;
    const auto& p = built.mesh.positions;
    const auto& idx = built.mesh.indices;
    for (const auto& part : built.parts) {
        if (std::find(targets.begin(), targets.end(), part.component) == targets.end()) continue;
        for (std::size_t t = part.firstTriangle; t < part.firstTriangle + part.triangles; ++t) {
            std::array<V, 3> v;
            for (int k = 0; k < 3; ++k) {
                const std::uint32_t i = idx[3 * t + static_cast<std::size_t>(k)];
                v[static_cast<std::size_t>(k)] = {p[3 * i], p[3 * i + 1], p[3 * i + 2]};
            }
            split(v[0], v[1], v[2], std::max(0.5, cell), tris);
        }
    }
    const double half = std::max(1.0, s.angle) * 3.14159265358979323846 / 360.0;
    const double tanHalf = std::tan(half);
    std::vector<V> centre, normal;
    for (const auto& t : tris) {
        const V n = cross(sub(t[1], t[0]), sub(t[2], t[0]));
        const double a = len(n) / 2;
        out.area.push_back(a);
        normal.push_back(a > 0 ? V{n[0] / (2 * a), n[1] / (2 * a), n[2] / (2 * a)} : V{0, 0, 0});
        centre.push_back({(t[0][0] + t[1][0] + t[2][0]) / 3, (t[0][1] + t[1][1] + t[2][1]) / 3, (t[0][2] + t[1][2] + t[2][2]) / 3});
    }
    out.thickness.assign(tris.size(), 0.0);
    for (const auto& g : gun) {
        const V at{g.m[3], g.m[7], g.m[11]};
        const V z{g.m[2], g.m[6], g.m[10]};
        for (std::size_t i = 0; i < tris.size(); ++i) {
            const V d = sub(centre[i], at);
            const double along = dot(d, z);
            if (along <= 1.0 || along > s.range) continue;
            const double across = len(sub(d, V{z[0] * along, z[1] * along, z[2] * along}));
            const double off = across / (along * tanHalf);  // 1 at the cone's edge
            if (off > 1.0) continue;
            const double dl = len(d);
            const double facing = -dot(normal[i], V{d[0] / dl, d[1] / dl, d[2] / dl});
            if (facing <= 0) continue;  // the back of the face
            const double spread = std::exp(-2.0 * off * off);
            out.thickness[i] += s.rate * dt * spread * (s.distance / along) * (s.distance / along) * facing;
        }
    }
    // The numbers, and the small triangles as a mesh with a colour each.
    out.minimum = tris.empty() ? 0.0 : 1e300;
    double weighted = 0.0, good = 0.0;
    std::optional<V> facing;
    if (facingIn && len(*facingIn) > 1e-9) facing = V{(*facingIn)[0] / len(*facingIn), (*facingIn)[1] / len(*facingIn), (*facingIn)[2] / len(*facingIn)};
    for (std::size_t i = 0; i < tris.size(); ++i) {
        if (facing && dot(normal[i], *facing) < 0.5) continue;
        out.totalArea += out.area[i];
        weighted += out.thickness[i] * out.area[i];
        out.minimum = std::min(out.minimum, out.thickness[i]);
        out.maximum = std::max(out.maximum, out.thickness[i]);
        if (out.thickness[i] >= wanted && (wanted > 0 || out.thickness[i] > 0)) good += out.area[i];
    }
    if (out.totalArea > 0) {
        out.mean = weighted / out.totalArea;
        out.covered = good / out.totalArea;
    }
    for (std::size_t i = 0; i < tris.size(); ++i) {
        for (const auto& v : tris[i]) {
            for (const double c : v) out.mesh.positions.push_back(static_cast<float>(c));
        }
        for (std::uint32_t k = 0; k < 3; ++k) out.mesh.indices.push_back(static_cast<std::uint32_t>(3 * i) + k);
        out.mesh.triangleFace.push_back(static_cast<std::uint32_t>(i));
        out.mesh.faceColor.push_back(paintColor(out.thickness[i], wanted > 0 ? wanted : std::max(out.mean, 1e-9)));
    }
    return out;
}

}  // namespace ctrl3d::geom
