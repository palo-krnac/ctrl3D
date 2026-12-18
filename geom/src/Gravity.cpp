#include "ctrl3d/geom/Gravity.h"

#include <algorithm>
#include <cmath>
#include <unordered_map>

namespace ctrl3d::geom {

namespace {

using V = std::array<double, 3>;

// Where a vertical line through (x, z) meets a triangle: its height, or nothing.
bool heightOn(const V& a, const V& b, const V& c, double x, double z, double& y) {
    const double d = (b[2] - c[2]) * (a[0] - c[0]) + (c[0] - b[0]) * (a[2] - c[2]);
    if (std::abs(d) < 1e-12) return false;  // standing on edge seen from above
    const double l1 = ((b[2] - c[2]) * (x - c[0]) + (c[0] - b[0]) * (z - c[2])) / d;
    const double l2 = ((c[2] - a[2]) * (x - c[0]) + (a[0] - c[0]) * (z - c[2])) / d;
    const double l3 = 1.0 - l1 - l2;
    if (l1 < -1e-9 || l2 < -1e-9 || l3 < -1e-9) return false;
    y = l1 * a[1] + l2 * b[1] + l3 * c[1];
    return true;
}

struct Grid {
    double cell = 25.0;
    std::unordered_map<long long, std::vector<std::size_t>> cells;
    static long long key(long long i, long long j) { return (i << 32) ^ (j & 0xFFFFFFFFll); }
};

}  // namespace

double fallDistance(const AssemblyResult& built, const std::vector<core::Component>& shown, const std::vector<core::Component>& now,
                    core::ComponentId part, double floor) {
    // Every triangle where its component stands now.
    std::vector<V> pts(built.mesh.positions.size() / 3);
    for (std::size_t i = 0; i < pts.size(); ++i) pts[i] = {built.mesh.positions[3 * i], built.mesh.positions[3 * i + 1], built.mesh.positions[3 * i + 2]};
    std::vector<int> owner(built.mesh.indices.size() / 3, -1);  // 0 the part, 1 another, -1 none (hidden)
    for (const AssemblyPart& p : built.parts) {
        const core::Component* was = nullptr;
        const core::Component* is = nullptr;
        for (const auto& c : shown) {
            if (c.id == p.component) was = &c;
        }
        for (const auto& c : now) {
            if (c.id == p.component) is = &c;
        }
        if (!was || !is || is->hidden) continue;
        const core::Transform step = is->placement * was->placement.inverse();
        for (std::size_t v = p.firstVertex; v < p.firstVertex + p.vertices && v < pts.size(); ++v) pts[v] = step.apply(pts[v]);
        for (std::size_t t = p.firstTriangle; t < p.firstTriangle + p.triangles && t < owner.size(); ++t) owner[t] = p.component == part ? 0 : 1;
    }
    const auto corner = [&](std::size_t t, int k) -> const V& { return pts[built.mesh.indices[3 * t + static_cast<std::size_t>(k)]]; };
    // The part's lowest point, and the triangles under it by cell.
    double low = 1e300;
    std::vector<std::size_t> mine;
    for (std::size_t t = 0; t < owner.size(); ++t) {
        if (owner[t] != 0) continue;
        mine.push_back(t);
        for (int k = 0; k < 3; ++k) low = std::min(low, corner(t, k)[1]);
    }
    if (mine.empty()) return 0.0;
    double fall = std::max(0.0, low - floor);
    Grid others, own;
    const auto add = [&](Grid& g, std::size_t t) {
        double x0 = 1e300, x1 = -1e300, z0 = 1e300, z1 = -1e300;
        for (int k = 0; k < 3; ++k) x0 = std::min(x0, corner(t, k)[0]), x1 = std::max(x1, corner(t, k)[0]), z0 = std::min(z0, corner(t, k)[2]), z1 = std::max(z1, corner(t, k)[2]);
        for (long long i = static_cast<long long>(std::floor(x0 / g.cell)); i <= static_cast<long long>(std::floor(x1 / g.cell)); ++i) {
            for (long long j = static_cast<long long>(std::floor(z0 / g.cell)); j <= static_cast<long long>(std::floor(z1 / g.cell)); ++j) g.cells[Grid::key(i, j)].push_back(t);
        }
    };
    for (std::size_t t = 0; t < owner.size(); ++t) {
        if (owner[t] == 1) add(others, t);
    }
    for (std::size_t t : mine) add(own, t);
    // Down from each of the part's corners (and its triangles' middles) onto the others; up from the
    // others' corners into the part: the shortest is how far it can go.
    const auto down = [&](const V& p) {
        const auto it = others.cells.find(Grid::key(static_cast<long long>(std::floor(p[0] / others.cell)), static_cast<long long>(std::floor(p[2] / others.cell))));
        if (it == others.cells.end()) return;
        for (std::size_t t : it->second) {
            double y = 0;
            if (heightOn(corner(t, 0), corner(t, 1), corner(t, 2), p[0], p[2], y) && y <= p[1] + 1e-6) fall = std::min(fall, p[1] - y);
        }
    };
    for (std::size_t t : mine) {
        for (int k = 0; k < 3; ++k) down(corner(t, k));
        const V& a = corner(t, 0);
        const V& b = corner(t, 1);
        const V& c = corner(t, 2);
        down({(a[0] + b[0] + c[0]) / 3.0, (a[1] + b[1] + c[1]) / 3.0, (a[2] + b[2] + c[2]) / 3.0});
    }
    for (std::size_t t = 0; t < owner.size(); ++t) {
        if (owner[t] != 1) continue;
        for (int k = 0; k < 3; ++k) {
            const V& p = corner(t, k);
            if (p[1] > low + fall + 1e3) continue;
            const auto it = own.cells.find(Grid::key(static_cast<long long>(std::floor(p[0] / own.cell)), static_cast<long long>(std::floor(p[2] / own.cell))));
            if (it == own.cells.end()) continue;
            for (std::size_t m : it->second) {
                double y = 0;
                if (heightOn(corner(m, 0), corner(m, 1), corner(m, 2), p[0], p[2], y) && y >= p[1] - 1e-6) fall = std::min(fall, y - p[1]);
            }
        }
    }
    return std::max(0.0, fall);
}

}  // namespace ctrl3d::geom
