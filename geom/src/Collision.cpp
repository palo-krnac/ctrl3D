#include "ctrl3d/geom/Collision.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <numeric>

namespace ctrl3d::geom {

namespace {

using Vec = std::array<double, 3>;

Vec sub(const Vec& a, const Vec& b) { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }
double dot(const Vec& a, const Vec& b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
Vec cross(const Vec& a, const Vec& b) {
    return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
}

struct Box {
    Vec low{1e300, 1e300, 1e300};
    Vec high{-1e300, -1e300, -1e300};

    void add(const Vec& p) {
        for (int k = 0; k < 3; ++k) {
            low[k] = std::min(low[k], p[k]);
            high[k] = std::max(high[k], p[k]);
        }
    }
    bool valid() const { return low[0] <= high[0]; }
    bool meets(const Box& other, double slack = 0.0) const {
        for (int k = 0; k < 3; ++k) {
            if (low[k] > other.high[k] + slack || other.low[k] > high[k] + slack) {
                return false;
            }
        }
        return true;
    }
};

// The box round a box after a placement.
Box moved(const Box& box, const core::Transform& t) {
    Box result;
    for (int corner = 0; corner < 8; ++corner) {
        result.add(t.apply({(corner & 1) != 0 ? box.high[0] : box.low[0], (corner & 2) != 0 ? box.high[1] : box.low[1],
                            (corner & 4) != 0 ? box.high[2] : box.low[2]}));
    }
    return result;
}

struct Triangle {
    Vec v[3];
};

struct Node {
    Box box;
    int left = -1, right = -1;  // children, or -1 for a leaf
    int first = 0, count = 0;   // triangles of a leaf
};

// One component: its triangles in its own coordinates and a tree over them.
struct Collider {
    std::size_t triangleCount = 0, vertexCount = 0;  // of its parts of the mesh: the key it is kept under
    Box box;
    double size = 0.0;
    bool built = false;
    std::vector<Triangle> triangles;
    std::vector<Node> nodes;

    int build(int first, int count) {
        Node node;
        for (int i = first; i < first + count; ++i) {
            for (const Vec& p : triangles[static_cast<std::size_t>(i)].v) {
                node.box.add(p);
            }
        }
        const int index = static_cast<int>(nodes.size());
        nodes.push_back(node);
        if (count <= 4) {
            nodes[static_cast<std::size_t>(index)].first = first;
            nodes[static_cast<std::size_t>(index)].count = count;
            return index;
        }
        int axis = 0;
        for (int k = 1; k < 3; ++k) {
            if (node.box.high[k] - node.box.low[k] > node.box.high[axis] - node.box.low[axis]) {
                axis = k;
            }
        }
        const auto middle = triangles.begin() + first + count / 2;
        std::nth_element(triangles.begin() + first, middle, triangles.begin() + first + count,
                         [axis](const Triangle& a, const Triangle& b) {
                             return a.v[0][axis] + a.v[1][axis] + a.v[2][axis] <
                                    b.v[0][axis] + b.v[1][axis] + b.v[2][axis];
                         });
        const int left = build(first, count / 2);
        const int right = build(first + count / 2, count - count / 2);
        nodes[static_cast<std::size_t>(index)].left = left;
        nodes[static_cast<std::size_t>(index)].right = right;
        return index;
    }
};

// Whether two triangles go through each other deeper than 'depth': each
// must reach at least that far to both sides of the other's plane, and the
// pieces they cut out of the line where the planes meet must overlap.
bool cross(const Triangle& a, const Triangle& b, double depth) {
    const auto plane = [](const Triangle& t, Vec& normal) {
        normal = cross(sub(t.v[1], t.v[0]), sub(t.v[2], t.v[0]));
        const double length = std::sqrt(dot(normal, normal));
        if (length < 1e-14) {
            return false;
        }
        normal = {normal[0] / length, normal[1] / length, normal[2] / length};
        return true;
    };
    Vec na, nb;
    if (!plane(a, na) || !plane(b, nb)) {
        return false;
    }
    double da[3], db[3];
    for (int i = 0; i < 3; ++i) {
        da[i] = dot(nb, sub(a.v[i], b.v[0]));
        db[i] = dot(na, sub(b.v[i], a.v[0]));
    }
    const auto through = [depth](const double* d) {
        return std::max({d[0], d[1], d[2]}) >= depth && std::min({d[0], d[1], d[2]}) <= -depth;
    };
    if (!through(da) || !through(db)) {
        return false;
    }
    const Vec line = cross(na, nb);
    int axis = 0;
    for (int k = 1; k < 3; ++k) {
        if (std::abs(line[k]) > std::abs(line[axis])) {
            axis = k;
        }
    }
    if (std::abs(line[axis]) < 1e-12) {
        return false;  // the planes are parallel
    }
    // Where the triangle's two crossing sides meet the other plane, along the line.
    const auto span = [axis](const Triangle& t, const double* d, double& from, double& to) {
        const bool up[3] = {d[0] >= 0.0, d[1] >= 0.0, d[2] >= 0.0};
        const int lone = up[0] == up[1] ? 2 : up[0] == up[2] ? 1 : 0;
        const int others[2] = {(lone + 1) % 3, (lone + 2) % 3};
        double at[2];
        for (int k = 0; k < 2; ++k) {
            const double part = d[lone] / (d[lone] - d[others[k]]);
            at[k] = t.v[lone][axis] + (t.v[others[k]][axis] - t.v[lone][axis]) * part;
        }
        from = std::min(at[0], at[1]);
        to = std::max(at[0], at[1]);
    };
    double a0, a1, b0, b1;
    span(a, da, a0, a1);
    span(b, db, b0, b1);
    // More than what the rounding of a long part's mesh and place makes of edges that only touch.
    return std::min(a1, b1) - std::max(a0, b0) > 1e-3 * depth;
}

// The nearest two points of segments pq and rs: the squared distance.
double segmentGap2(const Vec& p, const Vec& q, const Vec& r, const Vec& t) {
    const Vec d1 = sub(q, p), d2 = sub(t, r), w = sub(p, r);
    const double a = dot(d1, d1), e = dot(d2, d2), f = dot(d2, w);
    double s = 0.0, u = 0.0;
    if (a < 1e-18 && e < 1e-18) return dot(w, w);
    if (a < 1e-18) {
        u = std::clamp(f / e, 0.0, 1.0);
    } else {
        const double c = dot(d1, w);
        if (e < 1e-18) {
            s = std::clamp(-c / a, 0.0, 1.0);
        } else {
            const double b = dot(d1, d2), den = a * e - b * b;
            s = den > 1e-18 ? std::clamp((b * f - c * e) / den, 0.0, 1.0) : 0.0;
            u = (b * s + f) / e;
            if (u < 0.0) {
                u = 0.0;
                s = std::clamp(-c / a, 0.0, 1.0);
            } else if (u > 1.0) {
                u = 1.0;
                s = std::clamp((b - c) / a, 0.0, 1.0);
            }
        }
    }
    const Vec x{p[0] + d1[0] * s - r[0] - d2[0] * u, p[1] + d1[1] * s - r[1] - d2[1] * u, p[2] + d1[2] * s - r[2] - d2[2] * u};
    return dot(x, x);
}

// A point's squared distance to a triangle, when it lies over the triangle (else the edges answer).
bool overTriangle(const Vec& p, const Triangle& t, double& gap2) {
    const Vec n = cross(sub(t.v[1], t.v[0]), sub(t.v[2], t.v[0]));
    const double nn = dot(n, n);
    if (nn < 1e-18) return false;
    for (int i = 0; i < 3; ++i) {
        if (dot(cross(sub(t.v[(i + 1) % 3], t.v[i]), sub(p, t.v[i])), n) < 0.0) return false;
    }
    const double h = dot(sub(p, t.v[0]), n);
    gap2 = h * h / nn;
    return true;
}

// Whether two triangles come nearer than 'gap' (without crossing).
bool near(const Triangle& a, const Triangle& b, double gap) {
    const double g2 = gap * gap;
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            if (segmentGap2(a.v[i], a.v[(i + 1) % 3], b.v[j], b.v[(j + 1) % 3]) < g2) return true;
        }
    }
    double d2 = 0.0;
    for (int i = 0; i < 3; ++i) {
        if (overTriangle(a.v[i], b, d2) && d2 < g2) return true;
        if (overTriangle(b.v[i], a, d2) && d2 < g2) return true;
    }
    return false;
}

}  // namespace

struct CollisionChecker::Impl {
    std::map<core::ComponentId, Collider> colliders;
    double clearance = 0.0;
};

void CollisionChecker::setClearance(double mm) { m_impl->clearance = std::max(0.0, mm); }
double CollisionChecker::clearance() const { return m_impl->clearance; }

CollisionChecker::CollisionChecker() : m_impl(std::make_unique<Impl>()) {}
CollisionChecker::~CollisionChecker() = default;

void CollisionChecker::clear() {
    m_impl->colliders.clear();
}

std::vector<CollisionPair> CollisionChecker::check(const Mesh& mesh, const std::vector<AssemblyPart>& parts,
                                                   const std::vector<core::Component>& shown,
                                                   const std::vector<core::Component>& now,
                                                   const std::vector<core::ComponentId>& movers,
                                                   const std::vector<CollisionPair>& ignored,
                                                   double relativeDeflection) {
    const auto placementIn = [](const std::vector<core::Component>& list, core::ComponentId id) -> const core::Transform* {
        for (const core::Component& component : list) {
            if (component.id == id) {
                return &component.placement;
            }
        }
        return nullptr;
    };
    const auto vertex = [&](std::size_t index) -> Vec {
        const std::size_t at = index * 3;
        return {mesh.positions[at], mesh.positions[at + 1], mesh.positions[at + 2]};
    };

    // The components there are to ask about, each with its box in its own
    // coordinates; triangles and trees wait until a pair comes close.
    std::map<core::ComponentId, std::pair<std::size_t, std::size_t>> sizes;
    for (const AssemblyPart& part : parts) {
        sizes[part.component].first += part.triangles;
        sizes[part.component].second += part.vertices;
    }
    std::vector<core::ComponentId> present;
    for (const auto& [id, size] : sizes) {
        const core::Transform* placed = placementIn(shown, id);
        if (placed == nullptr || placementIn(now, id) == nullptr || size.first == 0) {
            continue;
        }
        Collider& collider = m_impl->colliders[id];
        if (collider.triangleCount != size.first || collider.vertexCount != size.second || !collider.box.valid()) {
            collider = Collider{};
            collider.triangleCount = size.first;
            collider.vertexCount = size.second;
            const core::Transform inverse = placed->inverse();
            for (const AssemblyPart& part : parts) {
                if (part.component != id) {
                    continue;
                }
                const std::size_t end = std::min(part.firstVertex + part.vertices, mesh.positions.size() / 3);
                for (std::size_t v = part.firstVertex; v < end; ++v) {
                    collider.box.add(inverse.apply(vertex(v)));
                }
            }
            if (collider.box.valid()) {
                const Vec across = sub(collider.box.high, collider.box.low);
                collider.size = std::sqrt(dot(across, across));
            }
        }
        if (collider.box.valid()) {
            present.push_back(id);
        }
    }
    const auto prepare = [&](core::ComponentId id) -> Collider& {
        Collider& collider = m_impl->colliders[id];
        if (collider.built) {
            return collider;
        }
        collider.built = true;
        const core::Transform inverse = placementIn(shown, id)->inverse();
        const std::size_t all = mesh.indices.size() / 3;
        for (const AssemblyPart& part : parts) {
            if (part.component != id) {
                continue;
            }
            const std::size_t end = std::min(part.firstTriangle + part.triangles, all);
            for (std::size_t t = part.firstTriangle; t < end; ++t) {
                Triangle triangle;
                bool whole = true;
                for (int corner = 0; corner < 3; ++corner) {
                    const std::size_t index = mesh.indices[t * 3 + static_cast<std::size_t>(corner)];
                    whole = whole && index * 3 + 2 < mesh.positions.size();
                    if (whole) {
                        triangle.v[corner] = inverse.apply(vertex(index));
                    }
                }
                if (whole) {
                    collider.triangles.push_back(triangle);
                }
            }
        }
        collider.nodes.reserve(collider.triangles.size());
        if (!collider.triangles.empty()) {
            collider.build(0, static_cast<int>(collider.triangles.size()));
        }
        return collider;
    };

    const auto isMover = [&](core::ComponentId id) {
        return movers.empty() || std::find(movers.begin(), movers.end(), id) != movers.end();
    };
    const auto isIgnored = [&](core::ComponentId a, core::ComponentId b) {
        for (const CollisionPair& pair : ignored) {
            if ((pair.a == a && pair.b == b) || (pair.a == b && pair.b == a)) {
                return true;
            }
        }
        return false;
    };

    std::map<core::ComponentId, Box> worldBoxes;
    for (const core::ComponentId id : present) {
        worldBoxes[id] = moved(m_impl->colliders[id].box, *placementIn(now, id));
    }

    std::vector<CollisionPair> result;
    for (std::size_t i = 0; i < present.size(); ++i) {
        for (std::size_t j = i + 1; j < present.size(); ++j) {
            const core::ComponentId a = present[i], b = present[j];
            const double gap = m_impl->clearance;
            if ((!isMover(a) && !isMover(b)) || isIgnored(a, b) || !worldBoxes[a].meets(worldBoxes[b], gap)) {
                continue;
            }
            Collider& first = prepare(a);
            Collider& second = prepare(b);
            if (first.nodes.empty() || second.nodes.empty()) {
                continue;
            }
            // How far the two meshes may be off their true surfaces together.
            const double depth = relativeDeflection * (first.size + second.size) * 1.5 + 0.02;
            // b's coordinates into a's.
            const core::Transform across = placementIn(now, a)->inverse() * *placementIn(now, b);
            bool hit = false;
            std::vector<std::pair<int, int>> stack{{0, 0}};
            while (!stack.empty() && !hit) {
                const auto [na, nb] = stack.back();
                stack.pop_back();
                const Node& nodeA = first.nodes[static_cast<std::size_t>(na)];
                const Node& nodeB = second.nodes[static_cast<std::size_t>(nb)];
                if (!nodeA.box.meets(moved(nodeB.box, across), gap)) {
                    continue;
                }
                const bool leafA = nodeA.left < 0, leafB = nodeB.left < 0;
                if (leafA && leafB) {
                    for (int s = nodeB.first; s < nodeB.first + nodeB.count && !hit; ++s) {
                        Triangle other = second.triangles[static_cast<std::size_t>(s)];
                        for (Vec& p : other.v) {
                            p = across.apply(p);
                        }
                        for (int t = nodeA.first; t < nodeA.first + nodeA.count && !hit; ++t) {
                            const Triangle& mine = first.triangles[static_cast<std::size_t>(t)];
                            hit = cross(mine, other, depth) || (gap > 0.0 && near(mine, other, gap));
                        }
                    }
                } else if (leafB || (!leafA && dot(sub(nodeA.box.high, nodeA.box.low), sub(nodeA.box.high, nodeA.box.low)) >=
                                                   dot(sub(nodeB.box.high, nodeB.box.low), sub(nodeB.box.high, nodeB.box.low)))) {
                    // The larger of the two is the one to split.
                    stack.emplace_back(nodeA.left, nb);
                    stack.emplace_back(nodeA.right, nb);
                } else {
                    stack.emplace_back(na, nodeB.left);
                    stack.emplace_back(na, nodeB.right);
                }
            }
            if (hit) {
                result.push_back({a, b});
            }
        }
    }
    return result;
}

}  // namespace ctrl3d::geom
