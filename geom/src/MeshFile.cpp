// Meshes from STL files, simplified by quadric error edge collapse, with their sharp edges.

#include "ctrl3d/geom/MeshFile.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <fstream>
#include <map>
#include <queue>
#include <sstream>
#include <unordered_map>
#include <vector>

namespace ctrl3d::geom {

namespace {

using V3 = std::array<double, 3>;
V3 sub(const V3& a, const V3& b) { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }
V3 cross(const V3& a, const V3& b) { return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]}; }
double dot(const V3& a, const V3& b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
double norm(const V3& a) { return std::sqrt(dot(a, a)); }

std::uint32_t colourOf(std::uint16_t attribute) {
    if (!(attribute & 0x8000)) return 0;
    const auto c = [](unsigned v) { return (v * 255 + 15) / 31; };
    return 0xFF000000u | (c((attribute >> 10) & 31) << 16) | (c((attribute >> 5) & 31) << 8) | c(attribute & 31);
}
std::uint16_t attributeOf(std::uint32_t colour) {
    if (colour == 0) return 0;
    const auto c = [](unsigned v) { return (v * 31 + 127) / 255; };
    return static_cast<std::uint16_t>(0x8000 | (c((colour >> 16) & 255) << 10) | (c((colour >> 8) & 255) << 5) | c(colour & 255));
}

// Triangles (and a colour each) into one welded mesh, one face per colour.
Mesh build(const std::vector<float>& corners, const std::vector<std::uint32_t>& colours) {
    Mesh mesh;
    std::unordered_map<std::uint64_t, std::uint32_t> welded;
    // Quantised to a micrometre.
    const auto key = [](float x, float y, float z) {
        const auto q = [](float v) { return static_cast<std::uint64_t>(static_cast<std::int64_t>(std::llround(double(v) * 1000.0)) & 0x1FFFFF); };
        return (q(x) << 42) | (q(y) << 21) | q(z);
    };
    std::map<std::uint32_t, std::uint32_t> faceOf;
    for (std::size_t t = 0; t * 9 + 8 < corners.size(); ++t) {
        std::uint32_t idx[3];
        for (int k = 0; k < 3; ++k) {
            const float* p = &corners[t * 9 + k * 3];
            const auto found = welded.try_emplace(key(p[0], p[1], p[2]), static_cast<std::uint32_t>(mesh.positions.size() / 3));
            if (found.second) mesh.positions.insert(mesh.positions.end(), p, p + 3);
            idx[k] = found.first->second;
        }
        if (idx[0] == idx[1] || idx[1] == idx[2] || idx[0] == idx[2]) continue;
        const std::uint32_t colour = t < colours.size() ? colours[t] : 0;
        const auto face = faceOf.try_emplace(colour, static_cast<std::uint32_t>(faceOf.size())).first->second;
        mesh.indices.insert(mesh.indices.end(), idx, idx + 3);
        mesh.triangleFace.push_back(face);
    }
    mesh.faceColor.assign(faceOf.size(), 0);
    for (const auto& [colour, face] : faceOf) mesh.faceColor[face] = colour;
    return mesh;
}

// A symmetric 4 x 4 quadric.
struct Quadric {
    double q[10] = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0};  // a2 ab ac ad b2 bc bd c2 cd d2
    void addPlane(double a, double b, double c, double d, double w) {
        q[0] += w * a * a, q[1] += w * a * b, q[2] += w * a * c, q[3] += w * a * d, q[4] += w * b * b;
        q[5] += w * b * c, q[6] += w * b * d, q[7] += w * c * c, q[8] += w * c * d, q[9] += w * d * d;
    }
    Quadric& operator+=(const Quadric& o) {
        for (int i = 0; i < 10; ++i) q[i] += o.q[i];
        return *this;
    }
    double error(const V3& v) const {
        const double x = v[0], y = v[1], z = v[2];
        return q[0] * x * x + 2 * q[1] * x * y + 2 * q[2] * x * z + 2 * q[3] * x + q[4] * y * y + 2 * q[5] * y * z + 2 * q[6] * y + q[7] * z * z +
               2 * q[8] * z + q[9];
    }
    // The point of least error, if the quadric has one.
    bool optimum(V3& v) const {
        const double a = q[0], b = q[1], c = q[2], e = q[4], f = q[5], h = q[7];
        const double det = a * (e * h - f * f) - b * (b * h - f * c) + c * (b * f - e * c);
        if (std::fabs(det) < 1e-12) return false;
        const double r0 = -q[3], r1 = -q[6], r2 = -q[8];
        v[0] = (r0 * (e * h - f * f) - b * (r1 * h - f * r2) + c * (r1 * f - e * r2)) / det;
        v[1] = (a * (r1 * h - f * r2) - r0 * (b * h - f * c) + c * (b * r2 - r1 * c)) / det;
        v[2] = (a * (e * r2 - r1 * f) - b * (b * r2 - r1 * c) + r0 * (b * f - e * c)) / det;
        return true;
    }
};

}  // namespace

Mesh readStl(const std::string& path, std::string* error) {
    std::ifstream in(path, std::ios::binary);
    if (!in) {
        if (error) *error = "the file cannot be opened";
        return {};
    }
    std::vector<char> data((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    std::vector<float> corners;
    std::vector<std::uint32_t> colours;
    std::uint32_t count = 0;
    if (data.size() >= 84) std::memcpy(&count, data.data() + 80, 4);
    if (data.size() >= 84 && 84 + 50ull * count == data.size()) {
        corners.resize(count * 9ull);
        colours.resize(count);
        for (std::uint32_t t = 0; t < count; ++t) {
            const char* rec = data.data() + 84 + 50ull * t;
            std::memcpy(&corners[t * 9ull], rec + 12, 36);
            std::uint16_t attribute = 0;
            std::memcpy(&attribute, rec + 48, 2);
            colours[t] = colourOf(attribute);
        }
    } else {
        std::istringstream text(std::string(data.begin(), data.end()));
        std::string word;
        while (text >> word) {
            if (word == "vertex") {
                float x = 0, y = 0, z = 0;
                text >> x >> y >> z;
                corners.insert(corners.end(), {x, y, z});
            }
        }
        corners.resize(corners.size() / 9 * 9);
    }
    if (corners.empty()) {
        if (error) *error = "no triangles in the file";
        return {};
    }
    Mesh mesh = build(corners, colours);
    findSharpEdges(mesh);
    return mesh;
}

double meshVolume(const Mesh& mesh) {
    double v = 0.0;
    const auto& p = mesh.positions;
    for (std::size_t t = 0; t + 2 < mesh.indices.size(); t += 3) {
        const float* a = &p[3 * mesh.indices[t]];
        const float* b = &p[3 * mesh.indices[t + 1]];
        const float* c = &p[3 * mesh.indices[t + 2]];
        v += (double(a[0]) * (double(b[1]) * c[2] - double(b[2]) * c[1]) - double(a[1]) * (double(b[0]) * c[2] - double(b[2]) * c[0]) +
              double(a[2]) * (double(b[0]) * c[1] - double(b[1]) * c[0])) /
             6.0;
    }
    return std::fabs(v);
}

void findSharpEdges(Mesh& mesh, double angleDegrees) {
    mesh.edges.clear();
    const std::size_t nt = mesh.indices.size() / 3;
    const auto& p = mesh.positions;
    std::vector<V3> normal(nt);
    for (std::size_t t = 0; t < nt; ++t) {
        V3 a{p[3 * mesh.indices[3 * t]], p[3 * mesh.indices[3 * t] + 1], p[3 * mesh.indices[3 * t] + 2]};
        V3 b{p[3 * mesh.indices[3 * t + 1]], p[3 * mesh.indices[3 * t + 1] + 1], p[3 * mesh.indices[3 * t + 1] + 2]};
        V3 c{p[3 * mesh.indices[3 * t + 2]], p[3 * mesh.indices[3 * t + 2] + 1], p[3 * mesh.indices[3 * t + 2] + 2]};
        V3 n = cross(sub(b, a), sub(c, a));
        const double l = norm(n);
        normal[t] = l > 0 ? V3{n[0] / l, n[1] / l, n[2] / l} : V3{0, 0, 0};
    }
    std::unordered_map<std::uint64_t, std::vector<std::uint32_t>> edges;
    for (std::size_t t = 0; t < nt; ++t) {
        for (int k = 0; k < 3; ++k) {
            std::uint32_t a = mesh.indices[3 * t + k], b = mesh.indices[3 * t + (k + 1) % 3];
            if (a > b) std::swap(a, b);
            edges[(std::uint64_t(a) << 32) | b].push_back(static_cast<std::uint32_t>(t));
        }
    }
    const double limit = std::cos(angleDegrees * 3.14159265358979323846 / 180.0);
    // The sharp edges as segments, chained into polylines.
    std::unordered_map<std::uint32_t, std::vector<std::uint32_t>> next;
    std::vector<std::pair<std::uint32_t, std::uint32_t>> segments;
    for (const auto& [key, tris] : edges) {
        bool sharp = tris.size() != 2;
        if (!sharp) sharp = dot(normal[tris[0]], normal[tris[1]]) < limit;
        if (!sharp) sharp = mesh.triangleFace[tris[0]] != mesh.triangleFace[tris[1]];
        if (!sharp) continue;
        const auto a = static_cast<std::uint32_t>(key >> 32), b = static_cast<std::uint32_t>(key & 0xFFFFFFFFu);
        segments.push_back({a, b});
        next[a].push_back(static_cast<std::uint32_t>(segments.size() - 1));
        next[b].push_back(static_cast<std::uint32_t>(segments.size() - 1));
    }
    std::vector<bool> used(segments.size(), false);
    const auto point = [&](std::uint32_t v, std::vector<float>& line) { line.insert(line.end(), &p[3 * v], &p[3 * v] + 3); };
    for (std::size_t s = 0; s < segments.size(); ++s) {
        if (used[s]) continue;
        used[s] = true;
        std::vector<std::uint32_t> chain{segments[s].first, segments[s].second};
        // Grow it at its end, then at its start.
        for (int side = 0; side < 2; ++side) {
            while (true) {
                const std::uint32_t end = chain.back();
                std::uint32_t found = UINT32_MAX;
                for (const std::uint32_t k : next[end]) {
                    if (!used[k]) {
                        found = k;
                        break;
                    }
                }
                if (found == UINT32_MAX || next[end].size() > 2) break;
                used[found] = true;
                chain.push_back(segments[found].first == end ? segments[found].second : segments[found].first);
            }
            std::reverse(chain.begin(), chain.end());
        }
        std::vector<float> line;
        for (const std::uint32_t v : chain) point(v, line);
        mesh.edges.push_back(std::move(line));
    }
}

Mesh simplifyMesh(const Mesh& input, std::size_t target) {
    const std::size_t nt = input.indices.size() / 3;
    if (nt <= target) return input;
    const std::size_t nv = input.positions.size() / 3;
    std::vector<V3> pos(nv);
    for (std::size_t i = 0; i < nv; ++i) pos[i] = {input.positions[3 * i], input.positions[3 * i + 1], input.positions[3 * i + 2]};
    std::vector<std::array<std::uint32_t, 3>> tri(nt);
    std::vector<std::uint32_t> face(nt);
    for (std::size_t t = 0; t < nt; ++t) {
        tri[t] = {input.indices[3 * t], input.indices[3 * t + 1], input.indices[3 * t + 2]};
        face[t] = t < input.triangleFace.size() ? input.triangleFace[t] : 0;
    }
    std::vector<bool> alive(nt, true);
    std::vector<std::vector<std::uint32_t>> around(nv);
    for (std::size_t t = 0; t < nt; ++t) {
        for (const std::uint32_t v : tri[t]) around[v].push_back(static_cast<std::uint32_t>(t));
    }
    // Each vertex's quadric: the planes of its triangles, by area; a border (an open edge, or one
    // between two colours) held by a steep plane through it.
    std::vector<Quadric> Q(nv);
    std::unordered_map<std::uint64_t, std::vector<std::uint32_t>> edgeTris;
    for (std::size_t t = 0; t < nt; ++t) {
        const V3 n = cross(sub(pos[tri[t][1]], pos[tri[t][0]]), sub(pos[tri[t][2]], pos[tri[t][0]]));
        const double area = norm(n);
        if (area <= 0) continue;
        const V3 u{n[0] / area, n[1] / area, n[2] / area};
        const double d = -dot(u, pos[tri[t][0]]);
        for (const std::uint32_t v : tri[t]) Q[v].addPlane(u[0], u[1], u[2], d, area / 2.0);
        for (int k = 0; k < 3; ++k) {
            std::uint32_t a = tri[t][k], b = tri[t][(k + 1) % 3];
            if (a > b) std::swap(a, b);
            edgeTris[(std::uint64_t(a) << 32) | b].push_back(static_cast<std::uint32_t>(t));
        }
    }
    for (const auto& [key, ts] : edgeTris) {
        const bool border = ts.size() == 1 || (ts.size() == 2 && face[ts[0]] != face[ts[1]]);
        if (!border) continue;
        const auto a = static_cast<std::uint32_t>(key >> 32), b = static_cast<std::uint32_t>(key & 0xFFFFFFFFu);
        const V3 e = sub(pos[b], pos[a]);
        const V3 n = cross(sub(pos[tri[ts[0]][1]], pos[tri[ts[0]][0]]), sub(pos[tri[ts[0]][2]], pos[tri[ts[0]][0]]));
        V3 side = cross(e, n);
        const double l = norm(side);
        if (l <= 0) continue;
        side = {side[0] / l, side[1] / l, side[2] / l};
        const double w = 1000.0 * dot(e, e);
        Q[a].addPlane(side[0], side[1], side[2], -dot(side, pos[a]), w);
        Q[b].addPlane(side[0], side[1], side[2], -dot(side, pos[a]), w);
    }
    std::vector<std::uint32_t> stamp(nv, 0);
    struct Candidate {
        double cost;
        std::uint32_t a, b, sa, sb;
        V3 at;
        bool operator>(const Candidate& o) const { return cost > o.cost; }
    };
    std::priority_queue<Candidate, std::vector<Candidate>, std::greater<Candidate>> heap;
    const auto consider = [&](std::uint32_t a, std::uint32_t b) {
        Quadric q = Q[a];
        q += Q[b];
        V3 best;
        double cost;
        if (!q.optimum(best) || norm(sub(best, pos[a])) > 2.0 * norm(sub(pos[b], pos[a])) + 1e-9) {
            const V3 mid{(pos[a][0] + pos[b][0]) / 2, (pos[a][1] + pos[b][1]) / 2, (pos[a][2] + pos[b][2]) / 2};
            best = pos[a];
            cost = q.error(pos[a]);
            for (const V3& c : {pos[b], mid}) {
                if (q.error(c) < cost) cost = q.error(c), best = c;
            }
        } else {
            cost = q.error(best);
        }
        heap.push({std::max(0.0, cost), a, b, stamp[a], stamp[b], best});
    };
    for (const auto& [key, ts] : edgeTris) consider(static_cast<std::uint32_t>(key >> 32), static_cast<std::uint32_t>(key & 0xFFFFFFFFu));
    std::size_t count = nt;
    while (count > target && !heap.empty()) {
        const Candidate c = heap.top();
        heap.pop();
        if (stamp[c.a] != c.sa || stamp[c.b] != c.sb) continue;  // a vertex moved since
        // The triangles round both but not both: none may turn over.
        bool flips = false;
        for (const std::uint32_t v : {c.a, c.b}) {
            for (const std::uint32_t t : around[v]) {
                if (!alive[t]) continue;
                const auto& T = tri[t];
                if ((T[0] == c.a || T[1] == c.a || T[2] == c.a) && (T[0] == c.b || T[1] == c.b || T[2] == c.b)) continue;
                V3 p[3];
                for (int k = 0; k < 3; ++k) p[k] = T[k] == v ? c.at : pos[T[k]];
                const V3 before = cross(sub(pos[T[1]], pos[T[0]]), sub(pos[T[2]], pos[T[0]]));
                const V3 after = cross(sub(p[1], p[0]), sub(p[2], p[0]));
                const double lb = norm(before), la = norm(after);
                if (la <= 1e-12 || (lb > 0 && dot(before, after) / (lb * la) < 0.2)) {
                    flips = true;
                    break;
                }
            }
            if (flips) break;
        }
        if (flips) continue;
        // b goes into a, at the best point.
        pos[c.a] = c.at;
        Q[c.a] += Q[c.b];
        ++stamp[c.a];
        ++stamp[c.b];
        for (const std::uint32_t t : around[c.b]) {
            if (!alive[t]) continue;
            auto& T = tri[t];
            const bool both = T[0] == c.a || T[1] == c.a || T[2] == c.a;
            if (both) {
                alive[t] = false;
                --count;
                continue;
            }
            for (auto& v : T) {
                if (v == c.b) v = c.a;
            }
            around[c.a].push_back(t);
        }
        around[c.b].clear();
        // The edges round a again.
        std::vector<std::uint32_t> keep;
        std::vector<std::uint32_t> neighbours;
        for (const std::uint32_t t : around[c.a]) {
            if (!alive[t]) continue;
            keep.push_back(t);
            for (const std::uint32_t v : tri[t]) {
                if (v != c.a) neighbours.push_back(v);
            }
        }
        around[c.a] = std::move(keep);
        std::sort(neighbours.begin(), neighbours.end());
        neighbours.erase(std::unique(neighbours.begin(), neighbours.end()), neighbours.end());
        for (const std::uint32_t v : neighbours) consider(std::min(c.a, v), std::max(c.a, v));
    }
    Mesh out;
    std::vector<std::uint32_t> remap(nv, UINT32_MAX);
    for (std::size_t t = 0; t < nt; ++t) {
        if (!alive[t]) continue;
        for (const std::uint32_t v : tri[t]) {
            if (remap[v] == UINT32_MAX) {
                remap[v] = static_cast<std::uint32_t>(out.positions.size() / 3);
                for (int k = 0; k < 3; ++k) out.positions.push_back(static_cast<float>(pos[v][k]));
            }
            out.indices.push_back(remap[v]);
        }
        out.triangleFace.push_back(face[t]);
    }
    out.faceColor = input.faceColor;
    findSharpEdges(out);
    return out;
}

bool writeColouredStl(const Mesh& mesh, const std::string& path) {
    std::ofstream out(path, std::ios::binary);
    if (!out) return false;
    char header[80] = {};
    std::strncpy(header, "ctrl3CAD mesh, mm, colour 0x8000|RGB555", sizeof header - 1);
    out.write(header, 80);
    const std::uint32_t n = static_cast<std::uint32_t>(mesh.indices.size() / 3);
    out.write(reinterpret_cast<const char*>(&n), 4);
    const auto& p = mesh.positions;
    for (std::uint32_t t = 0; t < n; ++t) {
        float rec[12];
        V3 v[3];
        for (int k = 0; k < 3; ++k) {
            const std::uint32_t i = mesh.indices[3 * t + k];
            v[k] = {p[3 * i], p[3 * i + 1], p[3 * i + 2]};
            for (int j = 0; j < 3; ++j) rec[3 + 3 * k + j] = p[3 * i + j];
        }
        V3 nn = cross(sub(v[1], v[0]), sub(v[2], v[0]));
        const double l = norm(nn);
        for (int j = 0; j < 3; ++j) rec[j] = l > 0 ? static_cast<float>(nn[j] / l) : 0.0f;
        out.write(reinterpret_cast<const char*>(rec), 48);
        const std::uint32_t f = t < mesh.triangleFace.size() ? mesh.triangleFace[t] : 0;
        const std::uint16_t attribute = attributeOf(f < mesh.faceColor.size() ? mesh.faceColor[f] : 0);
        out.write(reinterpret_cast<const char*>(&attribute), 2);
    }
    return static_cast<bool>(out);
}

}  // namespace ctrl3d::geom
