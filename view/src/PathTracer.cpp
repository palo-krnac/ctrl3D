#include "ctrl3d/view/PathTracer.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <filesystem>
#include <fstream>
#include <limits>
#include <thread>

namespace ctrl3d::view {
namespace {

constexpr float kPi = 3.14159265358979323846f;

struct V {
    float x = 0.0f, y = 0.0f, z = 0.0f;
};
V operator+(const V& a, const V& b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
V operator-(const V& a, const V& b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
V operator*(const V& a, float s) { return {a.x * s, a.y * s, a.z * s}; }
V operator*(const V& a, const V& b) { return {a.x * b.x, a.y * b.y, a.z * b.z}; }
float dot(const V& a, const V& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
V cross(const V& a, const V& b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
float length(const V& a) { return std::sqrt(dot(a, a)); }
V unit(const V& a) {
    const float size = length(a);
    return size > 0.0f ? a * (1.0f / size) : V{0.0f, 1.0f, 0.0f};
}
float axis(const V& a, int which) { return which == 0 ? a.x : which == 1 ? a.y : a.z; }

// Screen colour to light and back.
float toLinear(float c) { return std::pow(std::clamp(c, 0.0f, 1.0f), 2.2f); }

struct Triangle {
    V p0, e1, e2;
    V ng;          // unit, as the triangle is wound
    V n0, n1, n2;  // at the corners, for a smooth look on round faces
    V colour;      // linear
    float opacity = 1.0f;  // less lets rays through (insulation, covers)
};

// What meeting a ray needs of a triangle, packed close together: the
// search reads many of these and the rest of the triangle only for the one
// that is hit.
struct Corner {
    V p0, e1, e2;
};

struct Node {
    V low, high;
    std::uint32_t first = 0;  // leaf: first triangle; else: left child (right is left + 1)
    std::uint32_t count = 0;  // leaf: triangles; 0 for an inner node
};

// A small, fast random number generator (PCG), one per pixel and pass.
struct Random {
    std::uint64_t state;
    explicit Random(std::uint64_t seed) : state(seed * 6364136223846793005ULL + 1442695040888963407ULL) {
        next();
    }
    std::uint32_t next() {
        const std::uint64_t old = state;
        state = old * 6364136223846793005ULL + 1442695040888963407ULL;
        const std::uint32_t shifted = static_cast<std::uint32_t>(((old >> 18u) ^ old) >> 27u);
        const std::uint32_t turn = static_cast<std::uint32_t>(old >> 59u);
        return (shifted >> turn) | (shifted << ((32u - turn) & 31u));
    }
    float real() { return static_cast<float>(next() >> 8) * (1.0f / 16777216.0f); }
};

// Two directions square to 'n' and to each other.
void basis(const V& n, V& s, V& t) {
    const V other = std::abs(n.x) > 0.8f ? V{0.0f, 1.0f, 0.0f} : V{1.0f, 0.0f, 0.0f};
    s = unit(cross(other, n));
    t = cross(n, s);
}

// A studio lamp far away: a soft bright disc in the sky.
struct Lamp {
    V direction;
    float cosEdge = 0.95f;
    V colour;
};

struct Shade {
    V colour;
    float metallic = 0.0f;
    float roughness = 0.4f;
};

struct Hit {
    float distance = std::numeric_limits<float>::max();
    V normal;     // for shading, towards the ray's side
    V geometric;  // of the surface itself, towards the ray's side
    Shade shade;
    float opacity = 1.0f;
    bool found = false;
};

}  // namespace

struct PathTracer::Impl {
    std::vector<Triangle> triangles;
    bool seeThrough = false;  // some triangle lets light through
    std::vector<Corner> corners;  // of the triangles, in the same order
    std::vector<Node> nodes;
    Shade body;
    Shade floorShade;
    RenderOptions options;
    Camera camera;
    V up;
    float floorHeight = 0.0f;
    float size = 1.0f;       // of the model
    V centre;
    float nearest = 0.0f;    // view depth of the nearest and middle of the model
    float middle = 0.0f;
    std::vector<Lamp> lamps;
    std::vector<float> sum;  // r, g, b per pixel
    // What the eye sees first in every pixel, summed over the passes like
    // the light: which way the surface looks, where it is and its colour.
    // Smoothing uses them to tell one surface from the next.
    std::vector<float> seenNormal, seenPlace, seenColour;
    std::atomic<int> done{0};
    std::atomic<bool> cancelled{false};

    // --- the model as a tree of boxes ---------------------------------

    // A part of the tree left for a thread of its own to build.
    struct Branch {
        std::uint32_t node, first, count;
    };

    // Builds the tree of the triangles 'first' to 'first + count' under the
    // node 'nodeIndex' of 'out'. With 'later', branches of a fair size are
    // not built but listed there once the tree has forked 'forks' times.
    void build(std::vector<Node>& out, std::uint32_t nodeIndex, std::uint32_t first, std::uint32_t count,
               int forks = 0, std::vector<Branch>* later = nullptr) {
        if (later != nullptr && (forks == 0 || count < 20000)) {
            later->push_back({nodeIndex, first, count});
            return;
        }
        V low{1e30f, 1e30f, 1e30f}, high{-1e30f, -1e30f, -1e30f};
        V centreLow = low, centreHigh = high;
        for (std::uint32_t i = first; i < first + count; ++i) {
            const Triangle& t = triangles[i];
            const V corners[3] = {t.p0, t.p0 + t.e1, t.p0 + t.e2};
            for (const V& p : corners) {
                low = {std::min(low.x, p.x), std::min(low.y, p.y), std::min(low.z, p.z)};
                high = {std::max(high.x, p.x), std::max(high.y, p.y), std::max(high.z, p.z)};
            }
            const V c = (corners[0] + corners[1] + corners[2]) * (1.0f / 3.0f);
            centreLow = {std::min(centreLow.x, c.x), std::min(centreLow.y, c.y), std::min(centreLow.z, c.z)};
            centreHigh = {std::max(centreHigh.x, c.x), std::max(centreHigh.y, c.y), std::max(centreHigh.z, c.z)};
        }
        out[nodeIndex].low = low;
        out[nodeIndex].high = high;
        const V spread = centreHigh - centreLow;
        const int widest = spread.x > spread.y ? (spread.x > spread.z ? 0 : 2) : (spread.y > spread.z ? 1 : 2);
        if (count <= 4 || axis(spread, widest) <= 0.0f) {
            out[nodeIndex].first = first;
            out[nodeIndex].count = count;
            return;
        }
        // Where to cut: the triangles are sorted into slices along each
        // axis and the cut between two slices is taken that leaves the two
        // boxes with the least surface times triangles. Rays meet a box in
        // proportion to its surface, so this keeps the search short; cutting
        // at the middle triangle does not look at where the room is empty.
        const auto centreOf = [](const Triangle& t, int k) {
            return axis(t.p0, k) + (axis(t.e1, k) + axis(t.e2, k)) * (1.0f / 3.0f);
        };
        const auto surface = [](const V& l, const V& h) {
            const V d = h - l;
            return d.x * d.y + d.y * d.z + d.z * d.x;
        };
        constexpr int kSlices = 16;
        // The slice a centre falls in. Kept in range: a centre worked out the other way round can
        // lie a rounding below the lowest one (far from the origin, in floats), and a slice
        // before the first wrote over the stack.
        const auto sliceOf = [](float centre, float from, float width) {
            const float at = (centre - from) / width * static_cast<float>(kSlices);
            return at >= static_cast<float>(kSlices - 1) ? kSlices - 1 : at > 0.0f ? static_cast<int>(at) : 0;
        };
        float bestCost = std::numeric_limits<float>::max();
        int bestAxis = -1, bestCut = 0;
        for (int k = 0; k < 3; ++k) {
            const float from = axis(centreLow, k), width = axis(spread, k);
            if (width <= 0.0f) {
                continue;
            }
            struct Slice {
                V low{1e30f, 1e30f, 1e30f}, high{-1e30f, -1e30f, -1e30f};
                std::uint32_t count = 0;
            } slices[kSlices];
            for (std::uint32_t i = first; i < first + count; ++i) {
                const Triangle& t = triangles[i];
                const int slice = sliceOf(centreOf(t, k), from, width);
                Slice& into = slices[slice];
                ++into.count;
                const V points[3] = {t.p0, t.p0 + t.e1, t.p0 + t.e2};
                for (const V& q : points) {
                    into.low = {std::min(into.low.x, q.x), std::min(into.low.y, q.y), std::min(into.low.z, q.z)};
                    into.high = {std::max(into.high.x, q.x), std::max(into.high.y, q.y), std::max(into.high.z, q.z)};
                }
            }
            // Surface and count of everything right of each cut, then sweep from the left.
            float rightSurface[kSlices];
            std::uint32_t rightCount[kSlices];
            V l{1e30f, 1e30f, 1e30f}, h{-1e30f, -1e30f, -1e30f};
            std::uint32_t n = 0;
            for (int c = kSlices - 1; c > 0; --c) {
                if (slices[c].count > 0) {
                    l = {std::min(l.x, slices[c].low.x), std::min(l.y, slices[c].low.y), std::min(l.z, slices[c].low.z)};
                    h = {std::max(h.x, slices[c].high.x), std::max(h.y, slices[c].high.y), std::max(h.z, slices[c].high.z)};
                    n += slices[c].count;
                }
                rightSurface[c] = n > 0 ? surface(l, h) : 0.0f;
                rightCount[c] = n;
            }
            l = {1e30f, 1e30f, 1e30f};
            h = {-1e30f, -1e30f, -1e30f};
            n = 0;
            for (int c = 1; c < kSlices; ++c) {
                if (slices[c - 1].count > 0) {
                    l = {std::min(l.x, slices[c - 1].low.x), std::min(l.y, slices[c - 1].low.y), std::min(l.z, slices[c - 1].low.z)};
                    h = {std::max(h.x, slices[c - 1].high.x), std::max(h.y, slices[c - 1].high.y), std::max(h.z, slices[c - 1].high.z)};
                    n += slices[c - 1].count;
                }
                if (n == 0 || rightCount[c] == 0) {
                    continue;
                }
                const float cost = surface(l, h) * static_cast<float>(n) + rightSurface[c] * static_cast<float>(rightCount[c]);
                if (cost < bestCost) {
                    bestCost = cost;
                    bestAxis = k;
                    bestCut = c;
                }
            }
        }
        std::uint32_t half = count / 2;
        if (bestAxis >= 0) {
            const float from = axis(centreLow, bestAxis), width = axis(spread, bestAxis);
            const auto middle = std::partition(
                triangles.begin() + first, triangles.begin() + first + count, [&](const Triangle& t) {
                    return sliceOf(centreOf(t, bestAxis), from, width) < bestCut;
                });
            half = static_cast<std::uint32_t>(middle - (triangles.begin() + first));
        }
        if (bestAxis < 0 || half == 0 || half == count) {
            // No cut parts them: half and half along the widest side.
            half = count / 2;
            std::nth_element(triangles.begin() + first, triangles.begin() + first + half,
                             triangles.begin() + first + count, [&](const Triangle& a, const Triangle& b) {
                                 return centreOf(a, widest) < centreOf(b, widest);
                             });
        }
        const std::uint32_t left = static_cast<std::uint32_t>(out.size());
        out.emplace_back();
        out.emplace_back();
        out[nodeIndex].first = left;
        out[nodeIndex].count = 0;
        build(out, left, first, half, forks - 1, later);
        build(out, left + 1, first + half, count - half, forks - 1, later);
    }

    // The whole tree. Its top is built here; the branches below, each over
    // triangles of its own, are built side by side in as many threads as
    // the computer has and then hung into place.
    void buildTree() {
        nodes.clear();
        nodes.reserve(triangles.size() * 2);
        nodes.emplace_back();
        const std::uint32_t all = static_cast<std::uint32_t>(triangles.size());
        if (all < 100000) {
            build(nodes, 0, 0, all);
            return;
        }
        std::vector<Branch> branches;
        build(nodes, 0, 0, all, 6, &branches);
        std::vector<std::vector<Node>> built(branches.size());
        std::atomic<std::size_t> nextBranch{0};
        const auto work = [&] {
            for (;;) {
                const std::size_t b = nextBranch.fetch_add(1);
                if (b >= branches.size()) {
                    return;
                }
                built[b].reserve(static_cast<std::size_t>(branches[b].count) * 2);
                built[b].emplace_back();
                build(built[b], 0, branches[b].first, branches[b].count);
            }
        };
        const unsigned wanted = options.threads != 0 ? options.threads
                                                     : std::max(1u, std::thread::hardware_concurrency());
        std::vector<std::thread> crew;
        for (unsigned t = 1; t < wanted; ++t) {
            crew.emplace_back(work);
        }
        work();
        for (std::thread& thread : crew) {
            thread.join();
        }
        // A branch has its root at 0 and the rest behind it; the root goes
        // where the top of the tree left room for it, the rest to the end.
        for (std::size_t b = 0; b < branches.size(); ++b) {
            const std::uint32_t base = static_cast<std::uint32_t>(nodes.size());
            const auto moved = [&](Node node) {
                if (node.count == 0) {
                    node.first = base + node.first - 1;  // children are never the root
                }
                return node;
            };
            nodes[branches[b].node] = moved(built[b][0]);
            for (std::size_t n = 1; n < built[b].size(); ++n) {
                nodes.push_back(moved(built[b][n]));
            }
        }
    }

    // Where a ray enters the box of a node, or a negative number when it
    // misses it or enters it beyond 'furthest'.
    static float entersBox(const Node& node, const V& origin, const V& inverse, float furthest) {
        float from = 0.0f, to = furthest;
        for (int k = 0; k < 3; ++k) {
            float a = (axis(node.low, k) - axis(origin, k)) * axis(inverse, k);
            float b = (axis(node.high, k) - axis(origin, k)) * axis(inverse, k);
            if (a > b) {
                std::swap(a, b);
            }
            from = std::max(from, a);
            to = std::min(to, b);
            if (from > to) {
                return -1.0f;
            }
        }
        return from;
    }

    // The nearest triangle a ray meets; with 'any', the first one found.
    bool meetModel(const V& origin, const V& direction, float& distance, const Triangle** which,
                   float* u, float* v, bool any) const {
        if (nodes.empty()) {
            return false;
        }
        const auto safe = [](float d) { return std::abs(d) > 1e-20f ? 1.0f / d : 1e20f; };
        const V inverse = {safe(direction.x), safe(direction.y), safe(direction.z)};
        const float tiny = size * 1e-5f;
        if (entersBox(nodes[0], origin, inverse, distance) < 0.0f) {
            return false;
        }
        // The boxes still to look into, each with where the ray enters it.
        // The nearer of two children is looked into first: what is found
        // there often rules the other one out.
        struct Waiting {
            std::uint32_t node;
            float enters;
        } stack[64];
        int top = 0;
        stack[top++] = {0, 0.0f};
        bool found = false;
        while (top > 0) {
            const Waiting waiting = stack[--top];
            if (waiting.enters >= distance) {
                continue;  // something nearer was found since
            }
            const Node& node = nodes[waiting.node];
            if (node.count == 0) {
                const float left = entersBox(nodes[node.first], origin, inverse, distance);
                const float right = entersBox(nodes[node.first + 1], origin, inverse, distance);
                if (top >= 62) {
                    continue;
                }
                if (left >= 0.0f && right >= 0.0f) {
                    if (left <= right) {
                        stack[top++] = {node.first + 1, right};
                        stack[top++] = {node.first, left};
                    } else {
                        stack[top++] = {node.first, left};
                        stack[top++] = {node.first + 1, right};
                    }
                } else if (left >= 0.0f) {
                    stack[top++] = {node.first, left};
                } else if (right >= 0.0f) {
                    stack[top++] = {node.first + 1, right};
                }
                continue;
            }
            for (std::uint32_t i = node.first; i < node.first + node.count; ++i) {
                const Corner& t = corners[i];
                const V p = cross(direction, t.e2);
                const float det = dot(t.e1, p);
                if (std::abs(det) < 1e-20f) {
                    continue;
                }
                const float invDet = 1.0f / det;
                const V s = origin - t.p0;
                const float a = dot(s, p) * invDet;
                if (a < 0.0f || a > 1.0f) {
                    continue;
                }
                const V q = cross(s, t.e1);
                const float b = dot(direction, q) * invDet;
                if (b < 0.0f || a + b > 1.0f) {
                    continue;
                }
                const float along = dot(t.e2, q) * invDet;
                if (along > tiny && along < distance) {
                    distance = along;
                    found = true;
                    if (any) {
                        return true;
                    }
                    if (which != nullptr) {
                        *which = &triangles[i];
                        *u = a;
                        *v = b;
                    }
                }
            }
        }
        return found;
    }

    Hit meet(const V& origin, const V& direction) const {
        Hit hit;
        const Triangle* triangle = nullptr;
        float u = 0.0f, v = 0.0f;
        if (meetModel(origin, direction, hit.distance, &triangle, &u, &v, false)) {
            hit.found = true;
            V normal = unit(triangle->n0 * (1.0f - u - v) + triangle->n1 * u + triangle->n2 * v);
            V geometric = triangle->ng;
            if (dot(geometric, direction) > 0.0f) {
                geometric = geometric * -1.0f;
                normal = normal * -1.0f;
            }
            if (dot(normal, direction) > 0.0f) {
                normal = geometric;  // a smoothed normal that looks away at the rim
            }
            hit.normal = normal;
            hit.geometric = geometric;
            hit.shade = body;
            hit.shade.colour = triangle->colour;
            hit.opacity = triangle->opacity;
        }
        if (options.floor) {
            const float falling = dot(direction, up);
            if (falling < -1e-6f) {
                const float along = (floorHeight - dot(origin, up)) / falling;
                if (along > size * 1e-5f && along < hit.distance) {
                    hit.found = true;
                    hit.distance = along;
                    hit.normal = up;
                    hit.geometric = up;
                    hit.shade = floorShade;
                    hit.opacity = 1.0f;
                }
            }
        }
        return hit;
    }

    // Whether the light from 'direction' is stopped on its way: a see-through surface lets it on
    // as often as it lets light through, so its shadow is as light as it is clear.
    bool blocked(V origin, const V& direction, Random& random) const {
        if (!seeThrough) {
            float distance = std::numeric_limits<float>::max();
            return meetModel(origin, direction, distance, nullptr, nullptr, nullptr, true);
        }
        for (int layer = 0; layer < 16; ++layer) {
            float distance = std::numeric_limits<float>::max();
            const Triangle* triangle = nullptr;
            float u = 0.0f, v = 0.0f;
            if (!meetModel(origin, direction, distance, &triangle, &u, &v, false)) return false;
            if (triangle == nullptr || triangle->opacity >= 1.0f || random.real() < triangle->opacity) return true;
            origin = origin + direction * (distance + size * 2e-4f);
        }
        return true;
    }

    // --- light --------------------------------------------------------

    // The even light of the room.
    V room(const V& direction) const {
        const float high = std::clamp(dot(direction, up) * 0.5f + 0.5f, 0.0f, 1.0f);
        const float level = 0.08f + 0.30f * high;
        return {level, level, level * 1.03f};
    }

    V lampLight(const V& direction) const {
        V total;
        for (const Lamp& lamp : lamps) {
            const float c = dot(direction, lamp.direction);
            if (c > lamp.cosEdge) {
                const float t = std::clamp((c - lamp.cosEdge) / ((1.0f - lamp.cosEdge) * 0.5f), 0.0f, 1.0f);
                total = total + lamp.colour * (t * t * (3.0f - 2.0f * t));
            }
        }
        return total;
    }

    // The chance, per solid angle, that a lamp sample points this way.
    float lampChance(const V& direction) const {
        float chance = 0.0f;
        for (const Lamp& lamp : lamps) {
            if (dot(direction, lamp.direction) > lamp.cosEdge) {
                chance += 1.0f / (2.0f * kPi * (1.0f - lamp.cosEdge));
            }
        }
        return chance / static_cast<float>(lamps.size());
    }

    V towardsLamp(Random& random) const {
        const Lamp& lamp = lamps[std::min<std::size_t>(static_cast<std::size_t>(random.real() * lamps.size()),
                                                       lamps.size() - 1)];
        const float c = 1.0f - random.real() * (1.0f - lamp.cosEdge);
        const float s = std::sqrt(std::max(0.0f, 1.0f - c * c));
        const float turn = 2.0f * kPi * random.real();
        V a, b;
        basis(lamp.direction, a, b);
        return unit(a * (s * std::cos(turn)) + b * (s * std::sin(turn)) + lamp.direction * c);
    }

    // --- surfaces -----------------------------------------------------

    // How much light a surface sends from 'in' towards 'out', and the
    // chance that sampling picks 'in'.
    static V answer(const Shade& shade, const V& n, const V& out, const V& in, float& chance) {
        chance = 0.0f;
        const float nIn = dot(n, in), nOut = dot(n, out);
        if (nIn <= 0.0f || nOut <= 0.0f) {
            return {};
        }
        const V h = unit(out + in);
        const float nh = std::max(dot(n, h), 0.0f), oh = std::max(dot(out, h), 1e-4f);
        const float rough = std::max(shade.roughness, 0.05f);
        const float a2 = rough * rough * rough * rough;
        const float under = nh * nh * (a2 - 1.0f) + 1.0f;
        const float spread = a2 / (kPi * under * under);
        const float k = rough * rough / 2.0f;
        const float seen = (nIn / (nIn * (1.0f - k) + k)) * (nOut / (nOut * (1.0f - k) + k));
        const float edge = std::pow(1.0f - oh, 5.0f);
        const V base = V{0.04f, 0.04f, 0.04f} * (1.0f - shade.metallic) + shade.colour * shade.metallic;
        const V mirror = base + (V{1.0f, 1.0f, 1.0f} - base) * edge;
        const V shine = mirror * (spread * seen / (4.0f * nIn * nOut));
        const V matt = shade.colour * (V{1.0f, 1.0f, 1.0f} - mirror) * ((1.0f - shade.metallic) / kPi);
        const float pick = 0.25f + 0.75f * shade.metallic;
        chance = pick * spread * nh / (4.0f * oh) + (1.0f - pick) * nIn / kPi;
        return shine + matt;
    }

    static V bounce(const Shade& shade, const V& n, const V& out, Random& random) {
        V s, t;
        basis(n, s, t);
        const float pick = 0.25f + 0.75f * shade.metallic;
        const float u = random.real(), v = random.real();
        if (random.real() < pick) {
            const float rough = std::max(shade.roughness, 0.05f);
            const float a2 = rough * rough * rough * rough;
            const float c = std::sqrt((1.0f - u) / (1.0f + (a2 - 1.0f) * u));
            const float sn = std::sqrt(std::max(0.0f, 1.0f - c * c));
            const V h = unit(s * (sn * std::cos(2.0f * kPi * v)) + t * (sn * std::sin(2.0f * kPi * v)) + n * c);
            return unit(h * (2.0f * dot(out, h)) - out);
        }
        const float r = std::sqrt(u);
        return unit(s * (r * std::cos(2.0f * kPi * v)) + t * (r * std::sin(2.0f * kPi * v)) +
                    n * std::sqrt(std::max(0.0f, 1.0f - u)));
    }

    // --- one path -----------------------------------------------------

    V follow(V origin, V direction, Random& random, Hit* first = nullptr) const {
        V light;
        V carried{1.0f, 1.0f, 1.0f};
        float lastChance = 0.0f;
        for (int depth = 0; depth < 8; ++depth) {
            const Hit hit = meet(origin, direction);
            if (depth == 0 && first != nullptr) {
                *first = hit;
            }
            if (!hit.found) {
                if (depth == 0) {
                    light = light + V{0.92f, 0.92f, 0.93f};  // the backdrop
                } else {
                    // The lamps were also sampled directly: share the credit.
                    const float direct = lampChance(direction);
                    const float share = lastChance * lastChance /
                                        std::max(lastChance * lastChance + direct * direct, 1e-20f);
                    light = light + carried * (room(direction) + lampLight(direction) * share);
                }
                break;
            }
            const V at = origin + direction * hit.distance;
            const V out = direction * -1.0f;
            const V lifted = at + hit.geometric * (size * 2e-4f);
            // A see-through surface lets the ray on as often as it lets light through.
            if (hit.opacity < 1.0f && random.real() > hit.opacity) {
                origin = at - hit.geometric * (size * 2e-4f);
                continue;
            }

            // Straight to a lamp.
            if (!lamps.empty()) {
                const V in = towardsLamp(random);
                if (dot(hit.normal, in) > 0.0f && dot(hit.geometric, in) > 0.0f && !blocked(lifted, in, random)) {
                    float mine = 0.0f;
                    const V sent = answer(hit.shade, hit.normal, out, in, mine);
                    const float direct = lampChance(in);
                    if (direct > 0.0f) {
                        const float share = direct * direct / (direct * direct + mine * mine);
                        light = light + carried * sent * lampLight(in) * (dot(hit.normal, in) * share / direct);
                    }
                }
            }

            // And on, wherever the surface sends it.
            const V in = bounce(hit.shade, hit.normal, out, random);
            float chance = 0.0f;
            const V sent = answer(hit.shade, hit.normal, out, in, chance);
            if (chance <= 1e-8f || dot(hit.geometric, in) <= 0.0f) {
                break;
            }
            carried = carried * sent * (dot(hit.normal, in) / chance);
            lastChance = chance;
            if (depth >= 2) {
                const float keep = std::min(0.95f, std::max(carried.x, std::max(carried.y, carried.z)));
                if (keep <= 0.0f || random.real() > keep) {
                    break;
                }
                carried = carried * (1.0f / keep);
            }
            origin = lifted;
            direction = in;
        }
        // One stray bright path must not leave a white speck.
        const float brightest = std::max(light.x, std::max(light.y, light.z));
        return brightest > 12.0f ? light * (12.0f / brightest) : light;
    }

    // --- the eye ------------------------------------------------------

    V toWorld(const V& view) const {
        const auto& r = camera.rotation;
        return {r[0] * view.x + r[3] * view.y + r[6] * view.z, r[1] * view.x + r[4] * view.y + r[7] * view.z,
                r[2] * view.x + r[5] * view.y + r[8] * view.z};
    }

    void eyeRay(float px, float py, V& origin, V& direction) const {
        const float x = (px - camera.cx) / camera.scale;
        const float y = (camera.cy - py) / camera.scale;
        if (!options.perspective) {
            origin = toWorld({x, y, nearest + size * 4.0f});
            direction = toWorld({0.0f, 0.0f, -1.0f});
            return;
        }
        // The lens stands back so far that the middle of the model is the
        // size it has in the modelling window.
        const float back = static_cast<float>(options.height) / (2.0f * camera.scale) /
                           std::tan(options.fieldOfView / 2.0f);
        const float midX = (static_cast<float>(options.width) / 2.0f - camera.cx) / camera.scale;
        const float midY = (camera.cy - static_cast<float>(options.height) / 2.0f) / camera.scale;
        const float eyeZ = std::max(middle + back, nearest + size * 0.05f);
        const V eye = {midX, midY, eyeZ};
        origin = toWorld(eye);
        direction = unit(toWorld(V{x, y, eyeZ - back} - eye));
    }

    bool pass() {
        const int number = done.load();
        const unsigned wanted = options.threads != 0 ? options.threads
                                                     : std::max(1u, std::thread::hardware_concurrency());
        std::atomic<int> nextRow{0};
        const auto work = [&] {
            for (;;) {
                const int row = nextRow.fetch_add(1);
                if (row >= options.height || cancelled.load(std::memory_order_relaxed)) {
                    return;
                }
                for (int column = 0; column < options.width; ++column) {
                    const std::size_t pixel = static_cast<std::size_t>(row) * options.width + column;
                    Random random((static_cast<std::uint64_t>(pixel) << 20) ^
                                  (static_cast<std::uint64_t>(number) * 0x9E3779B97F4A7C15ULL) ^ options.seed);
                    V origin, direction;
                    eyeRay(static_cast<float>(column) + random.real(), static_cast<float>(row) + random.real(),
                           origin, direction);
                    Hit first;
                    const V light = follow(origin, direction, random, &first);
                    sum[pixel * 3] += light.x;
                    sum[pixel * 3 + 1] += light.y;
                    sum[pixel * 3 + 2] += light.z;
                    if (first.found) {
                        const V place = origin + direction * first.distance;
                        const V parts[3] = {first.normal, place, first.shade.colour};
                        float* into[3] = {&seenNormal[pixel * 3], &seenPlace[pixel * 3], &seenColour[pixel * 3]};
                        for (int k = 0; k < 3; ++k) {
                            into[k][0] += parts[k].x;
                            into[k][1] += parts[k].y;
                            into[k][2] += parts[k].z;
                        }
                    }
                }
            }
        };
        std::vector<std::thread> crew;
        for (unsigned i = 1; i < wanted; ++i) {
            crew.emplace_back(work);
        }
        work();
        for (std::thread& thread : crew) {
            thread.join();
        }
        if (cancelled.load()) {
            return false;
        }
        done.store(number + 1);
        return true;
    }
};

Surface surfaceOf(const core::Appearance& appearance) {
    Surface surface;
    const std::uint32_t colour = core::displayColor(appearance);
    if (colour != 0) {
        surface.r = static_cast<float>((colour >> 16) & 0xFF) / 255.0f;
        surface.g = static_cast<float>((colour >> 8) & 0xFF) / 255.0f;
        surface.b = static_cast<float>(colour & 0xFF) / 255.0f;
    }
    struct Look {
        const char* id;
        float metallic, roughness;
    };
    static const Look looks[] = {
        {"steel", 1.0f, 0.38f},     {"stainless", 1.0f, 0.22f}, {"cast-iron", 1.0f, 0.65f},
        {"aluminium", 1.0f, 0.30f}, {"brass", 1.0f, 0.25f},     {"copper", 1.0f, 0.25f},
        {"bronze", 1.0f, 0.32f},    {"titanium", 1.0f, 0.40f},  {"abs", 0.0f, 0.35f},
        {"pla", 0.0f, 0.40f},       {"petg", 0.0f, 0.25f},      {"nylon", 0.0f, 0.55f},
        {"pom", 0.0f, 0.35f},       {"rubber", 0.0f, 0.90f},    {"wood", 0.0f, 0.70f},
        {"concrete", 0.0f, 0.95f},
    };
    for (const Look& look : looks) {
        if (appearance.material == look.id) {
            surface.metallic = look.metallic;
            surface.roughness = look.roughness;
        }
    }
    return surface;
}

PathTracer::PathTracer(const geom::Mesh& mesh, const Surface& body, const Camera& camera,
                       const RenderOptions& options)
    : m_impl(std::make_unique<Impl>()) {
    Impl& d = *m_impl;
    d.options = options;
    d.options.width = std::max(options.width, 1);
    d.options.height = std::max(options.height, 1);
    d.camera = camera;
    d.up = unit({options.up[0], options.up[1], options.up[2]});
    d.body.colour = {toLinear(body.r), toLinear(body.g), toLinear(body.b)};
    d.body.metallic = body.metallic;
    d.body.roughness = body.roughness;
    d.floorShade.colour = {0.72f, 0.72f, 0.73f};
    d.floorShade.roughness = 0.55f;
    d.sum.assign(static_cast<std::size_t>(d.options.width) * d.options.height * 3, 0.0f);
    d.seenNormal = d.sum;
    d.seenPlace = d.sum;
    d.seenColour = d.sum;

    const std::size_t points = mesh.positions.size() / 3;
    const auto point = [&](std::uint32_t index) {
        return V{mesh.positions[index * 3], mesh.positions[index * 3 + 1], mesh.positions[index * 3 + 2]};
    };
    // Which triangles meet at every point, to round the look of curved faces.
    std::vector<V> flat(mesh.indices.size() / 3);
    std::vector<std::vector<std::uint32_t>> around(points);
    V low{1e30f, 1e30f, 1e30f}, high{-1e30f, -1e30f, -1e30f};
    for (std::size_t i = 0; i + 2 < mesh.indices.size(); i += 3) {
        const std::uint32_t a = mesh.indices[i], b = mesh.indices[i + 1], c = mesh.indices[i + 2];
        if (a >= points || b >= points || c >= points) {
            continue;
        }
        flat[i / 3] = cross(point(b) - point(a), point(c) - point(a));  // length: twice the area
        for (const std::uint32_t index : {a, b, c}) {
            around[index].push_back(static_cast<std::uint32_t>(i / 3));
            const V p = point(index);
            low = {std::min(low.x, p.x), std::min(low.y, p.y), std::min(low.z, p.z)};
            high = {std::max(high.x, p.x), std::max(high.y, p.y), std::max(high.z, p.z)};
        }
    }
    float lowest = 1e30f;
    d.nearest = -1e30f;
    for (std::size_t i = 0; i + 2 < mesh.indices.size(); i += 3) {
        const std::uint32_t corner[3] = {mesh.indices[i], mesh.indices[i + 1], mesh.indices[i + 2]};
        if (corner[0] >= points || corner[1] >= points || corner[2] >= points) {
            continue;
        }
        const V own = flat[i / 3];
        if (length(own) <= 0.0f) {
            continue;
        }
        Triangle t;
        t.p0 = point(corner[0]);
        t.e1 = point(corner[1]) - t.p0;
        t.e2 = point(corner[2]) - t.p0;
        t.ng = unit(own);
        V rounded[3];
        for (int k = 0; k < 3; ++k) {
            V total;
            for (const std::uint32_t other : around[corner[k]]) {
                // Across a sharp edge the faces keep their own look.
                if (dot(unit(flat[other]), t.ng) > 0.75f) {
                    total = total + flat[other];
                }
            }
            rounded[k] = unit(total);
            lowest = std::min(lowest, dot(point(corner[k]), d.up));
            d.nearest = std::max(d.nearest, camera.toView({point(corner[k]).x, point(corner[k]).y,
                                                           point(corner[k]).z}).z);
        }
        t.n0 = rounded[0];
        t.n1 = rounded[1];
        t.n2 = rounded[2];
        t.colour = d.body.colour;
        const std::size_t triangle = i / 3;
        if (triangle < mesh.triangleFace.size()) {
            const std::uint32_t face = mesh.triangleFace[triangle];
            if (face < mesh.faceColor.size() && mesh.faceColor[face] != 0) {
                const std::uint32_t colour = mesh.faceColor[face];
                t.colour = {toLinear(static_cast<float>((colour >> 16) & 0xFF) / 255.0f),
                            toLinear(static_cast<float>((colour >> 8) & 0xFF) / 255.0f),
                            toLinear(static_cast<float>(colour & 0xFF) / 255.0f)};
                const std::uint32_t alpha = colour >> 24;
                if (alpha != 0 && alpha < 0xFF) {
                    t.opacity = static_cast<float>(alpha) / 255.0f;
                    d.seeThrough = true;
                }
            }
        }
        d.triangles.push_back(t);
    }
    if (!d.triangles.empty()) {
        d.size = std::max(length(high - low), 1e-6f);
        d.centre = (low + high) * 0.5f;
        d.floorHeight = lowest;
        d.middle = camera.toView({d.centre.x, d.centre.y, d.centre.z}).z;
        d.buildTree();
        d.corners.reserve(d.triangles.size());
        for (const Triangle& t : d.triangles) {
            d.corners.push_back({t.p0, t.e1, t.e2});
        }
    } else {
        d.nearest = 0.0f;
    }

    // Three lamps as in a photo studio, placed by where the eye stands: a
    // key lamp high to one side, a weaker one to fill the shadows from the
    // other, and one from behind to trace the outline.
    const V toEye = d.toWorld({0.0f, 0.0f, 1.0f});
    V forward = toEye - d.up * dot(toEye, d.up);
    if (length(forward) < 0.2f) {
        const V screenUp = d.toWorld({0.0f, 1.0f, 0.0f});
        forward = screenUp - d.up * dot(screenUp, d.up);
    }
    forward = unit(forward);
    const V side = unit(cross(d.up, forward));
    d.lamps = {
        {unit(d.up * 0.70f + forward * 0.30f + side * -0.65f), std::cos(0.13f), V{62.0f, 60.0f, 56.0f}},
        {unit(d.up * 0.35f + forward * 0.55f + side * 0.80f), std::cos(0.60f), V{0.8f, 0.85f, 0.95f}},
        {unit(d.up * 0.45f + forward * -0.85f + side * 0.30f), std::cos(0.35f), V{3.0f, 3.0f, 3.1f}},
    };
}

PathTracer::~PathTracer() = default;

bool PathTracer::renderPass() {
    return m_impl->pass();
}

void PathTracer::cancel() {
    m_impl->cancelled.store(true);
}
int PathTracer::passes() const { return m_impl->done.load(); }
int PathTracer::width() const { return m_impl->options.width; }
int PathTracer::height() const { return m_impl->options.height; }

std::vector<std::uint32_t> PathTracer::image() const {
    const Impl& d = *m_impl;
    const std::size_t pixels = static_cast<std::size_t>(d.options.width) * d.options.height;
    std::vector<std::uint32_t> picture(pixels, 0xFF000000u);
    const float scale = 1.0f / static_cast<float>(std::max(d.done.load(), 1));
    const auto tone = [&](float sum) {
        // A film-like curve: bright lights roll off instead of clipping.
        const float x = std::max(sum * scale, 0.0f);
        const float mapped = (x * (2.51f * x + 0.03f)) / (x * (2.43f * x + 0.59f) + 0.14f);
        const float shown = std::pow(std::clamp(mapped, 0.0f, 1.0f), 1.0f / 2.2f);
        return static_cast<std::uint32_t>(shown * 255.0f + 0.5f);
    };
    for (std::size_t i = 0; i < pixels; ++i) {
        picture[i] = 0xFF000000u | (tone(d.sum[i * 3]) << 16) | (tone(d.sum[i * 3 + 1]) << 8) |
                     tone(d.sum[i * 3 + 2]);
    }
    return picture;
}

std::vector<std::uint32_t> PathTracer::smoothImage() const {
    const Impl& d = *m_impl;
    const int width = d.options.width, height = d.options.height;
    const std::size_t pixels = static_cast<std::size_t>(width) * height;
    const int passes = std::max(d.done.load(), 1);
    const float scale = 1.0f / static_cast<float>(passes);

    // Per pixel: the light with the surface colour taken out (so that a
    // coloured face is not smeared into its neighbour), and what was seen.
    struct Seen {
        V normal, place, colour;
        bool surface = false;
    };
    std::vector<Seen> seen(pixels);
    std::vector<V> light(pixels), next(pixels);
    for (std::size_t i = 0; i < pixels; ++i) {
        Seen& s = seen[i];
        const V n = {d.seenNormal[i * 3], d.seenNormal[i * 3 + 1], d.seenNormal[i * 3 + 2]};
        const float length = std::sqrt(dot(n, n));
        // Mostly backdrop behind this pixel: it is left alone.
        s.surface = length > 0.5f * static_cast<float>(passes);
        s.colour = {1.0f, 1.0f, 1.0f};
        if (s.surface) {
            s.normal = n * (1.0f / length);
            s.place = V{d.seenPlace[i * 3], d.seenPlace[i * 3 + 1], d.seenPlace[i * 3 + 2]} * scale;
            const V c = V{d.seenColour[i * 3], d.seenColour[i * 3 + 1], d.seenColour[i * 3 + 2]} * scale;
            s.colour = {std::max(c.x, 0.02f), std::max(c.y, 0.02f), std::max(c.z, 0.02f)};
        }
        light[i] = {d.sum[i * 3] * scale / s.colour.x, d.sum[i * 3 + 1] * scale / s.colour.y,
                    d.sum[i * 3 + 2] * scale / s.colour.z};
    }

    // A pixel that one rare bright path made far brighter than everything
    // round it on the same surface (or one that stayed far darker) would
    // pass through the smoothing untouched, since it is like none of its
    // neighbours. It is brought to their mean first.
    for (int row = 0; row < height; ++row) {
        for (int column = 0; column < width; ++column) {
            const std::size_t i = static_cast<std::size_t>(row) * width + column;
            if (!seen[i].surface) {
                next[i] = light[i];
                continue;
            }
            V around;
            int count = 0;
            for (int dy = -1; dy <= 1; ++dy) {
                for (int dx = -1; dx <= 1; ++dx) {
                    const int x = column + dx, y = row + dy;
                    if ((dx == 0 && dy == 0) || x < 0 || y < 0 || x >= width || y >= height) {
                        continue;
                    }
                    const std::size_t j = static_cast<std::size_t>(y) * width + x;
                    if (seen[j].surface && dot(seen[i].normal, seen[j].normal) > 0.9f) {
                        around = around + light[j];
                        ++count;
                    }
                }
            }
            next[i] = light[i];
            if (count >= 3) {
                const V mean = around * (1.0f / static_cast<float>(count));
                const float own = light[i].x + light[i].y + light[i].z, theirs = mean.x + mean.y + mean.z;
                const float allowed = 1.0f + 12.0f / std::sqrt(static_cast<float>(passes));
                if (own > theirs * allowed + 0.02f || own * allowed < theirs - 0.02f) {
                    next[i] = mean;
                }
            }
        }
    }
    light.swap(next);

    // Five rounds, each reaching twice as far as the one before with the
    // same few neighbours. How different two lights may be and still be
    // averaged shrinks with the number of passes: grain falls with their
    // square root, and so does the need to smooth.
    float tolerance = 3.0f / std::sqrt(static_cast<float>(passes));
    const float flat = d.size * 2e-3f;
    const float kernel[5] = {1.0f / 16.0f, 1.0f / 4.0f, 3.0f / 8.0f, 1.0f / 4.0f, 1.0f / 16.0f};
    const unsigned cores = d.options.threads != 0 ? d.options.threads
                                                  : std::max(1u, std::thread::hardware_concurrency());
    for (int round = 0; round < 5 && tolerance > 0.02f; ++round) {
        const int step = 1 << round;
        std::atomic<int> nextRow{0};
        const auto work = [&] {
            for (;;) {
                const int row = nextRow.fetch_add(1);
                if (row >= height) {
                    return;
                }
                for (int column = 0; column < width; ++column) {
                    const std::size_t i = static_cast<std::size_t>(row) * width + column;
                    const Seen& here = seen[i];
                    if (!here.surface) {
                        next[i] = light[i];
                        continue;
                    }
                    V total;
                    float weights = 0.0f;
                    for (int dy = -2; dy <= 2; ++dy) {
                        const int y = row + dy * step;
                        if (y < 0 || y >= height) {
                            continue;
                        }
                        for (int dx = -2; dx <= 2; ++dx) {
                            const int x = column + dx * step;
                            if (x < 0 || x >= width) {
                                continue;
                            }
                            const std::size_t j = static_cast<std::size_t>(y) * width + x;
                            const Seen& there = seen[j];
                            if (!there.surface) {
                                continue;
                            }
                            // The same way round, and in the plane of this surface.
                            const float alike = std::max(0.0f, dot(here.normal, there.normal));
                            const float turned = alike * alike;
                            const float off = std::abs(dot(here.normal, there.place - here.place)) / flat;
                            const V apart = light[j] - light[i];
                            const float differs = dot(apart, apart) / (tolerance * tolerance);
                            const float weight = kernel[dy + 2] * kernel[dx + 2] * turned * turned * turned * turned *
                                                 std::exp(-off - differs);
                            total = total + light[j] * weight;
                            weights += weight;
                        }
                    }
                    next[i] = weights > 0.0f ? total * (1.0f / weights) : light[i];
                }
            }
        };
        std::vector<std::thread> crew;
        for (unsigned t = 1; t < cores; ++t) {
            crew.emplace_back(work);
        }
        work();
        for (std::thread& thread : crew) {
            thread.join();
        }
        light.swap(next);
        tolerance *= 0.5f;
    }

    std::vector<std::uint32_t> picture(pixels, 0xFF000000u);
    const auto tone = [](float x) {
        x = std::max(x, 0.0f);
        const float mapped = (x * (2.51f * x + 0.03f)) / (x * (2.43f * x + 0.59f) + 0.14f);
        const float shown = std::pow(std::clamp(mapped, 0.0f, 1.0f), 1.0f / 2.2f);
        return static_cast<std::uint32_t>(shown * 255.0f + 0.5f);
    };
    for (std::size_t i = 0; i < pixels; ++i) {
        const V c = seen[i].colour;
        picture[i] = 0xFF000000u | (tone(light[i].x * c.x) << 16) | (tone(light[i].y * c.y) << 8) |
                     tone(light[i].z * c.z);
    }
    return picture;
}

bool PathTracer::hit(const std::array<float, 3>& origin, const std::array<float, 3>& direction,
                     float& distance) const {
    distance = std::numeric_limits<float>::max();
    return m_impl->meetModel({origin[0], origin[1], origin[2]},
                             unit({direction[0], direction[1], direction[2]}), distance, nullptr,
                             nullptr, nullptr, false);
}

Camera isometricCamera(const geom::Mesh& mesh, int width, int height) {
    Camera camera;
    const float a = 1.0f / std::sqrt(2.0f), b = 1.0f / std::sqrt(6.0f), c = 1.0f / std::sqrt(3.0f);
    camera.rotation = {a, 0.0f, -a, -b, 2.0f * b, -b, c, c, c};
    float lowX = 1e30f, highX = -1e30f, lowY = 1e30f, highY = -1e30f;
    for (std::size_t i = 0; i + 2 < mesh.positions.size(); i += 3) {
        const Vec3 v = camera.toView({mesh.positions[i], mesh.positions[i + 1], mesh.positions[i + 2]});
        lowX = std::min(lowX, v.x);
        highX = std::max(highX, v.x);
        lowY = std::min(lowY, v.y);
        highY = std::max(highY, v.y);
    }
    if (lowX > highX) {
        camera.cx = static_cast<float>(width) / 2.0f;
        camera.cy = static_cast<float>(height) / 2.0f;
        return camera;
    }
    // The model fills two thirds of the picture, with room for its shadow.
    camera.scale = 0.66f * std::min(static_cast<float>(width) / std::max(highX - lowX, 1e-6f),
                                    static_cast<float>(height) / std::max(highY - lowY, 1e-6f));
    camera.cx = static_cast<float>(width) / 2.0f - (lowX + highX) / 2.0f * camera.scale;
    camera.cy = static_cast<float>(height) / 2.0f + (lowY + highY) / 2.0f * camera.scale;
    return camera;
}

// ---------------------------------------------------------------------------
// PNG

namespace {

std::uint32_t crc32(const std::uint8_t* data, std::size_t size, std::uint32_t crc = 0) {
    static std::uint32_t table[256];
    static bool ready = false;
    if (!ready) {
        for (std::uint32_t n = 0; n < 256; ++n) {
            std::uint32_t c = n;
            for (int k = 0; k < 8; ++k) {
                c = (c & 1u) ? 0xEDB88320u ^ (c >> 1) : c >> 1;
            }
            table[n] = c;
        }
        ready = true;
    }
    crc = ~crc;
    for (std::size_t i = 0; i < size; ++i) {
        crc = table[(crc ^ data[i]) & 0xFFu] ^ (crc >> 8);
    }
    return ~crc;
}

void put32(std::vector<std::uint8_t>& out, std::uint32_t value) {
    out.push_back(static_cast<std::uint8_t>(value >> 24));
    out.push_back(static_cast<std::uint8_t>(value >> 16));
    out.push_back(static_cast<std::uint8_t>(value >> 8));
    out.push_back(static_cast<std::uint8_t>(value));
}

void chunk(std::vector<std::uint8_t>& out, const char* type, const std::vector<std::uint8_t>& data) {
    put32(out, static_cast<std::uint32_t>(data.size()));
    std::vector<std::uint8_t> body(type, type + 4);
    body.insert(body.end(), data.begin(), data.end());
    out.insert(out.end(), body.begin(), body.end());
    put32(out, crc32(body.data(), body.size()));
}

}  // namespace

bool writePng(const std::vector<std::uint32_t>& pixels, int width, int height, const std::string& path) {
    if (width <= 0 || height <= 0 || pixels.size() < static_cast<std::size_t>(width) * height) {
        return false;
    }
    // Rows of red, green, blue, each behind a byte that says "as it is".
    std::vector<std::uint8_t> raw;
    raw.reserve((static_cast<std::size_t>(width) * 3 + 1) * height);
    for (int row = 0; row < height; ++row) {
        raw.push_back(0);
        for (int column = 0; column < width; ++column) {
            const std::uint32_t pixel = pixels[static_cast<std::size_t>(row) * width + column];
            raw.push_back(static_cast<std::uint8_t>(pixel >> 16));
            raw.push_back(static_cast<std::uint8_t>(pixel >> 8));
            raw.push_back(static_cast<std::uint8_t>(pixel));
        }
    }
    // A zlib stream of stored blocks.
    std::vector<std::uint8_t> packed = {0x78, 0x01};
    std::uint32_t a = 1, b = 0;
    for (std::size_t at = 0; at < raw.size();) {
        const std::size_t count = std::min<std::size_t>(65535, raw.size() - at);
        packed.push_back(at + count == raw.size() ? 1 : 0);
        packed.push_back(static_cast<std::uint8_t>(count));
        packed.push_back(static_cast<std::uint8_t>(count >> 8));
        packed.push_back(static_cast<std::uint8_t>(~count));
        packed.push_back(static_cast<std::uint8_t>(~count >> 8));
        for (std::size_t i = at; i < at + count; ++i) {
            packed.push_back(raw[i]);
            a = (a + raw[i]) % 65521u;
            b = (b + a) % 65521u;
        }
        at += count;
    }
    put32(packed, (b << 16) | a);

    std::vector<std::uint8_t> file = {0x89, 'P', 'N', 'G', 0x0D, 0x0A, 0x1A, 0x0A};
    std::vector<std::uint8_t> header;
    put32(header, static_cast<std::uint32_t>(width));
    put32(header, static_cast<std::uint32_t>(height));
    header.insert(header.end(), {8, 2, 0, 0, 0});  // 8 bits, RGB
    chunk(file, "IHDR", header);
    chunk(file, "IDAT", packed);
    chunk(file, "IEND", {});
    std::ofstream out(std::filesystem::path(std::u8string(path.begin(), path.end())), std::ios::binary);
    if (!out) {
        return false;
    }
    out.write(reinterpret_cast<const char*>(file.data()), static_cast<std::streamsize>(file.size()));
    return static_cast<bool>(out);
}

bool writePng16(const std::vector<std::uint16_t>& values, int width, int height, const std::string& path) {
    if (width <= 0 || height <= 0 || values.size() < static_cast<std::size_t>(width) * height) {
        return false;
    }
    std::vector<std::uint8_t> raw;
    raw.reserve((static_cast<std::size_t>(width) * 2 + 1) * height);
    for (int row = 0; row < height; ++row) {
        raw.push_back(0);
        for (int column = 0; column < width; ++column) {
            const std::uint16_t v = values[static_cast<std::size_t>(row) * width + column];
            raw.push_back(static_cast<std::uint8_t>(v >> 8));  // big-endian
            raw.push_back(static_cast<std::uint8_t>(v));
        }
    }
    std::vector<std::uint8_t> packed = {0x78, 0x01};
    std::uint32_t a = 1, b = 0;
    for (std::size_t at = 0; at < raw.size();) {
        const std::size_t count = std::min<std::size_t>(65535, raw.size() - at);
        packed.push_back(at + count == raw.size() ? 1 : 0);
        packed.push_back(static_cast<std::uint8_t>(count));
        packed.push_back(static_cast<std::uint8_t>(count >> 8));
        packed.push_back(static_cast<std::uint8_t>(~count));
        packed.push_back(static_cast<std::uint8_t>(~count >> 8));
        for (std::size_t i = at; i < at + count; ++i) {
            packed.push_back(raw[i]);
            a = (a + raw[i]) % 65521u;
            b = (b + a) % 65521u;
        }
        at += count;
    }
    put32(packed, (b << 16) | a);
    std::vector<std::uint8_t> file = {0x89, 'P', 'N', 'G', 0x0D, 0x0A, 0x1A, 0x0A};
    std::vector<std::uint8_t> header;
    put32(header, static_cast<std::uint32_t>(width));
    put32(header, static_cast<std::uint32_t>(height));
    header.insert(header.end(), {16, 0, 0, 0, 0});  // 16 bits, grey
    chunk(file, "IHDR", header);
    chunk(file, "IDAT", packed);
    chunk(file, "IEND", {});
    std::ofstream out(std::filesystem::path(std::u8string(path.begin(), path.end())), std::ios::binary);
    if (!out) {
        return false;
    }
    out.write(reinterpret_cast<const char*>(file.data()), static_cast<std::streamsize>(file.size()));
    return static_cast<bool>(out);
}

}  // namespace ctrl3d::view
