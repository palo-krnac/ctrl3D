#include "ctrl3d/view/Raster.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <thread>

namespace ctrl3d::view {
namespace {

Vec3 sub(const Vec3& a, const Vec3& b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }

Vec3 cross(const Vec3& a, const Vec3& b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}

float dot(const Vec3& a, const Vec3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }

Vec3 normalized(const Vec3& v) {
    const float length = std::sqrt(dot(v, v));
    return length > 0.0f ? Vec3{v.x / length, v.y / length, v.z / length} : Vec3{};
}

Vec3 vertex(const geom::Mesh& mesh, std::uint32_t index) {
    const std::size_t i = static_cast<std::size_t>(index) * 3;
    return {mesh.positions[i], mesh.positions[i + 1], mesh.positions[i + 2]};
}

std::uint32_t mix(std::uint32_t a, std::uint32_t b, float t) {
    const auto channel = [&](int shift) {
        const float ca = static_cast<float>((a >> shift) & 0xFF);
        const float cb = static_cast<float>((b >> shift) & 0xFF);
        return static_cast<std::uint32_t>(std::lround(ca + (cb - ca) * t)) << shift;
    };
    return 0xFF000000u | channel(16) | channel(8) | channel(0);
}

// An edge sample is visible when nothing is in front of it. The bias, worth
// two pixels of depth, keeps an edge from being hidden by its own faces.
float edgeBias(const Camera& camera) { return 2.0f / camera.scale + 0.01f; }

// Calls visit(x, y, z) for points about one pixel apart along every edge.
template <typename Visit>
void walkEdges(const geom::Mesh& mesh, const Camera& camera, Visit visit) {
    for (std::size_t edge = 0; edge < mesh.edges.size(); ++edge) {
        const std::vector<float>& line = mesh.edges[edge];
        for (std::size_t i = 0; i + 5 < line.size(); i += 3) {
            const Vec3 a = camera.toView({line[i], line[i + 1], line[i + 2]});
            const Vec3 b = camera.toView({line[i + 3], line[i + 4], line[i + 5]});
            const float ax = camera.cx + a.x * camera.scale;
            const float ay = camera.cy - a.y * camera.scale;
            const float bx = camera.cx + b.x * camera.scale;
            const float by = camera.cy - b.y * camera.scale;
            const int steps =
                std::max(1, static_cast<int>(std::ceil(std::max(std::abs(bx - ax), std::abs(by - ay)))));
            for (int s = 0; s <= steps; ++s) {
                const float t = static_cast<float>(s) / static_cast<float>(steps);
                visit(static_cast<int>(edge), ax + (bx - ax) * t, ay + (by - ay) * t,
                      a.z + (b.z - a.z) * t);
            }
        }
    }
}

bool visible(const Frame& frame, const Camera& camera, int px, int py, float z) {
    if (px < 0 || py < 0 || px >= frame.width || py >= frame.height) {
        return false;
    }
    const std::size_t index = static_cast<std::size_t>(py) * frame.width + px;
    return z + edgeBias(camera) >= frame.depth[index];
}

// Depth and face id of the triangles 'from' to 'to' where they cover the frame.
void rasterIds(const geom::Mesh& mesh, const Camera& camera, std::size_t from, std::size_t to, Frame& frame) {
    const float right = static_cast<float>(frame.width), bottom = static_cast<float>(frame.height);
    for (std::size_t t = from * 3; t < to * 3 && t + 2 < mesh.indices.size(); t += 3) {
        const Vec3 a = camera.toView(vertex(mesh, mesh.indices[t]));
        const Vec3 b = camera.toView(vertex(mesh, mesh.indices[t + 1]));
        const Vec3 c = camera.toView(vertex(mesh, mesh.indices[t + 2]));
        const float ax = camera.cx + a.x * camera.scale, bx = camera.cx + b.x * camera.scale;
        const float cx = camera.cx + c.x * camera.scale;
        if (std::max({ax, bx, cx}) < 0.0f || std::min({ax, bx, cx}) > right) {
            continue;
        }
        const float ay = camera.cy - a.y * camera.scale, by = camera.cy - b.y * camera.scale;
        const float cy = camera.cy - c.y * camera.scale;
        if (std::max({ay, by, cy}) < 0.0f || std::min({ay, by, cy}) > bottom) {
            continue;
        }
        const float area = (bx - ax) * (cy - ay) - (by - ay) * (cx - ax);
        if (std::abs(area) < 1e-6f) {
            continue;
        }
        const int faceId = t / 3 < mesh.triangleFace.size() ? static_cast<int>(mesh.triangleFace[t / 3]) : 0;
        const int x0 = std::max(0, static_cast<int>(std::floor(std::min({ax, bx, cx}))));
        const int x1 = std::min(frame.width - 1, static_cast<int>(std::ceil(std::max({ax, bx, cx}))));
        const int y0 = std::max(0, static_cast<int>(std::floor(std::min({ay, by, cy}))));
        const int y1 = std::min(frame.height - 1, static_cast<int>(std::ceil(std::max({ay, by, cy}))));
        for (int y = y0; y <= y1; ++y) {
            for (int x = x0; x <= x1; ++x) {
                const float px = static_cast<float>(x) + 0.5f;
                const float py = static_cast<float>(y) + 0.5f;
                const float w0 = ((bx - px) * (cy - py) - (by - py) * (cx - px)) / area;
                const float w1 = ((cx - px) * (ay - py) - (cy - py) * (ax - px)) / area;
                const float w2 = 1.0f - w0 - w1;
                if (w0 < 0.0f || w1 < 0.0f || w2 < 0.0f) {
                    continue;
                }
                const float z = w0 * a.z + w1 * b.z + w2 * c.z;
                const std::size_t index = static_cast<std::size_t>(y) * frame.width + x;
                if (z > frame.depth[index]) {
                    frame.depth[index] = z;
                    frame.face[index] = faceId;
                }
            }
        }
    }
}

}  // namespace

PickWindow renderPickWindow(const geom::Mesh& mesh, const Camera& camera, float x, float y, int half,
                            Frame& frame) {
    PickWindow window;
    window.shiftX = std::floor(x) - static_cast<float>(half);
    window.shiftY = std::floor(y) - static_cast<float>(half);
    window.camera = camera;
    window.camera.cx -= window.shiftX;
    window.camera.cy -= window.shiftY;
    const int size = 2 * half + 1;
    frame.reset(size, size, 0);

    const std::size_t triangles = mesh.indices.size() / 3;
    const unsigned cores = std::max(1u, std::thread::hardware_concurrency());
    const std::size_t workers = triangles < 200000 ? 1 : std::min<std::size_t>(cores, 16);
    if (workers == 1) {
        rasterIds(mesh, window.camera, 0, triangles, frame);
        return window;
    }
    // Every thread fills a square of its own; the nearest surface wins.
    std::vector<Frame> parts(workers);
    std::vector<std::thread> threads;
    for (std::size_t i = 0; i < workers; ++i) {
        parts[i].reset(size, size, 0);
        threads.emplace_back([&, i] {
            rasterIds(mesh, window.camera, triangles * i / workers, triangles * (i + 1) / workers, parts[i]);
        });
    }
    for (std::thread& thread : threads) {
        thread.join();
    }
    for (const Frame& part : parts) {
        for (std::size_t i = 0; i < frame.depth.size(); ++i) {
            if (part.depth[i] > frame.depth[i]) {
                frame.depth[i] = part.depth[i];
                frame.face[i] = part.face[i];
            }
        }
    }
    return window;
}

Vec3 Camera::toView(const Vec3& p) const {
    return {rotation[0] * p.x + rotation[1] * p.y + rotation[2] * p.z,
            rotation[3] * p.x + rotation[4] * p.y + rotation[5] * p.z,
            rotation[6] * p.x + rotation[7] * p.y + rotation[8] * p.z};
}

void Frame::reset(int newWidth, int newHeight, std::uint32_t background) {
    width = std::max(newWidth, 0);
    height = std::max(newHeight, 0);
    const std::size_t size = static_cast<std::size_t>(width) * static_cast<std::size_t>(height);
    color.assign(size, background);
    depth.assign(size, -std::numeric_limits<float>::infinity());
    face.assign(size, -1);
}

void renderMesh(const geom::Mesh& mesh, const Camera& camera, const Style& style,
                int selectedFace, Frame& frame, const std::vector<int>& markedFaces) {
    if (frame.width <= 0 || frame.height <= 0) {
        return;
    }
    std::vector<bool> marked;
    for (const int face : markedFaces) {
        if (face >= 0) {
            if (static_cast<std::size_t>(face) >= marked.size()) {
                marked.resize(static_cast<std::size_t>(face) + 1, false);
            }
            marked[static_cast<std::size_t>(face)] = true;
        }
    }
    const Vec3 light = normalized({0.35f, 0.55f, 0.75f});

    for (std::size_t t = 0; t + 2 < mesh.indices.size(); t += 3) {
        const Vec3 a = camera.toView(vertex(mesh, mesh.indices[t]));
        const Vec3 b = camera.toView(vertex(mesh, mesh.indices[t + 1]));
        const Vec3 c = camera.toView(vertex(mesh, mesh.indices[t + 2]));

        const float ax = camera.cx + a.x * camera.scale, ay = camera.cy - a.y * camera.scale;
        const float bx = camera.cx + b.x * camera.scale, by = camera.cy - b.y * camera.scale;
        const float cx = camera.cx + c.x * camera.scale, cy = camera.cy - c.y * camera.scale;

        const float area = (bx - ax) * (cy - ay) - (by - ay) * (cx - ax);
        if (std::abs(area) < 1e-6f) {
            continue;
        }

        const int faceId =
            t / 3 < mesh.triangleFace.size() ? static_cast<int>(mesh.triangleFace[t / 3]) : 0;
        const Vec3 normal = normalized(cross(sub(b, a), sub(c, a)));
        const float lit = 0.15f + 0.85f * std::abs(dot(normal, light));
        std::uint32_t pixel = mix(style.solidDark, style.solidLight, lit);
        const std::uint32_t own = faceId >= 0 && static_cast<std::size_t>(faceId) < mesh.faceColor.size()
                                      ? mesh.faceColor[static_cast<std::size_t>(faceId)]
                                      : 0;
        if (own != 0) {
            // The face's own colour, darkened away from the light.
            pixel = mix(0xFF000000u, own, 0.35f + 0.65f * lit);
        }
        if (faceId == selectedFace) {
            pixel = mix(pixel, style.selectedFace, 0.65f);
        } else if (faceId >= 0 && static_cast<std::size_t>(faceId) < marked.size() &&
                   marked[static_cast<std::size_t>(faceId)]) {
            pixel = mix(pixel, style.markedFace, 0.4f);
        }

        const int x0 = std::max(0, static_cast<int>(std::floor(std::min({ax, bx, cx}))));
        const int x1 = std::min(frame.width - 1, static_cast<int>(std::ceil(std::max({ax, bx, cx}))));
        const int y0 = std::max(0, static_cast<int>(std::floor(std::min({ay, by, cy}))));
        const int y1 = std::min(frame.height - 1, static_cast<int>(std::ceil(std::max({ay, by, cy}))));

        for (int y = y0; y <= y1; ++y) {
            for (int x = x0; x <= x1; ++x) {
                const float px = static_cast<float>(x) + 0.5f;
                const float py = static_cast<float>(y) + 0.5f;
                const float w0 = ((bx - px) * (cy - py) - (by - py) * (cx - px)) / area;
                const float w1 = ((cx - px) * (ay - py) - (cy - py) * (ax - px)) / area;
                const float w2 = 1.0f - w0 - w1;
                if (w0 < 0.0f || w1 < 0.0f || w2 < 0.0f) {
                    continue;
                }
                const float z = w0 * a.z + w1 * b.z + w2 * c.z;
                const std::size_t index = static_cast<std::size_t>(y) * frame.width + x;
                if (z > frame.depth[index]) {
                    frame.depth[index] = z;
                    frame.color[index] = pixel;
                    frame.face[index] = faceId;
                }
            }
        }
    }
}

void renderEdges(const geom::Mesh& mesh, const Camera& camera, const Style& style, Frame& frame) {
    walkEdges(mesh, camera, [&](int, float x, float y, float z) {
        const int px = static_cast<int>(std::floor(x));
        const int py = static_cast<int>(std::floor(y));
        if (!visible(frame, camera, px, py, z)) {
            return;
        }
        for (int dy = 0; dy < style.edgeWidth; ++dy) {
            for (int dx = 0; dx < style.edgeWidth; ++dx) {
                const int qx = px + dx, qy = py + dy;
                if (qx < frame.width && qy < frame.height) {
                    frame.color[static_cast<std::size_t>(qy) * frame.width + qx] = style.edge;
                }
            }
        }
    });
}

std::vector<float> visibleEdgeLines(const geom::Mesh& mesh, const Camera& camera,
                                    const Frame& frame) {
    std::vector<float> lines;
    for (const std::vector<float>& line : mesh.edges) {
        for (std::size_t i = 0; i + 5 < line.size(); i += 3) {
            const Vec3 a = camera.toView({line[i], line[i + 1], line[i + 2]});
            const Vec3 b = camera.toView({line[i + 3], line[i + 4], line[i + 5]});
            const float ax = camera.cx + a.x * camera.scale;
            const float ay = camera.cy - a.y * camera.scale;
            const float bx = camera.cx + b.x * camera.scale;
            const float by = camera.cy - b.y * camera.scale;
            const int steps =
                std::max(1, static_cast<int>(std::ceil(std::max(std::abs(bx - ax), std::abs(by - ay)))));
            // Walk the piece about a pixel at a time and keep the visible runs.
            bool open = false;
            float startX = 0.0f, startY = 0.0f, lastX = 0.0f, lastY = 0.0f;
            for (int s = 0; s <= steps; ++s) {
                const float t = static_cast<float>(s) / static_cast<float>(steps);
                const float x = ax + (bx - ax) * t;
                const float y = ay + (by - ay) * t;
                const float z = a.z + (b.z - a.z) * t;
                const bool seen = visible(frame, camera, static_cast<int>(std::floor(x)),
                                          static_cast<int>(std::floor(y)), z);
                if (seen && !open) {
                    open = true;
                    startX = x;
                    startY = y;
                }
                if (!seen && open) {
                    open = false;
                    lines.insert(lines.end(), {startX, startY, lastX, lastY});
                }
                lastX = x;
                lastY = y;
            }
            if (open) {
                lines.insert(lines.end(), {startX, startY, lastX, lastY});
            }
        }
    }
    return lines;
}

int pickFace(const Frame& frame, int x, int y) {
    if (x < 0 || y < 0 || x >= frame.width || y >= frame.height) {
        return -1;
    }
    return frame.face[static_cast<std::size_t>(y) * frame.width + x];
}

int pickEdge(const geom::Mesh& mesh, const Camera& camera, const Frame& frame, float x, float y,
             float radius) {
    int best = -1;
    float bestDistance = radius * radius;
    for (std::size_t edge = 0; edge < mesh.edges.size(); ++edge) {
        const std::vector<float>& line = mesh.edges[edge];
        for (std::size_t i = 0; i + 5 < line.size(); i += 3) {
            const Vec3 a = camera.toView({line[i], line[i + 1], line[i + 2]});
            const Vec3 b = camera.toView({line[i + 3], line[i + 4], line[i + 5]});
            const float ax = camera.cx + a.x * camera.scale, bx = camera.cx + b.x * camera.scale;
            // A piece that passes further than the radius cannot be the one.
            if (std::max(ax, bx) < x - radius || std::min(ax, bx) > x + radius) {
                continue;
            }
            const float ay = camera.cy - a.y * camera.scale, by = camera.cy - b.y * camera.scale;
            if (std::max(ay, by) < y - radius || std::min(ay, by) > y + radius) {
                continue;
            }
            const int steps =
                std::max(1, static_cast<int>(std::ceil(std::max(std::abs(bx - ax), std::abs(by - ay)))));
            for (int s = 0; s <= steps; ++s) {
                const float t = static_cast<float>(s) / static_cast<float>(steps);
                const float ex = ax + (bx - ax) * t, ey = ay + (by - ay) * t;
                const float distance = (ex - x) * (ex - x) + (ey - y) * (ey - y);
                if (distance <= bestDistance &&
                    visible(frame, camera, static_cast<int>(std::floor(ex)), static_cast<int>(std::floor(ey)),
                            a.z + (b.z - a.z) * t)) {
                    bestDistance = distance;
                    best = static_cast<int>(edge);
                }
            }
        }
    }
    return best;
}

bool facePlane(const geom::Mesh& mesh, int face, Vec3& point, Vec3& normal) {
    bool found = false;
    for (std::size_t t = 0; t + 2 < mesh.indices.size(); t += 3) {
        if (t / 3 >= mesh.triangleFace.size() ||
            static_cast<int>(mesh.triangleFace[t / 3]) != face) {
            continue;
        }
        const Vec3 a = vertex(mesh, mesh.indices[t]);
        const Vec3 b = vertex(mesh, mesh.indices[t + 1]);
        const Vec3 c = vertex(mesh, mesh.indices[t + 2]);
        const Vec3 n = normalized(cross(sub(b, a), sub(c, a)));
        if (dot(n, n) < 0.5f) {
            continue;  // degenerate triangle
        }
        if (!found) {
            found = true;
            point = a;
            normal = n;
        } else if (dot(n, normal) < 0.9999f || std::abs(dot(sub(a, point), normal)) > 1e-3f) {
            return false;
        }
    }
    return found;
}

}  // namespace ctrl3d::view
