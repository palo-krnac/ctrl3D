#include "ctrl3d/view/SimCamera.h"

#include <algorithm>
#include <cmath>
#include <sstream>

namespace ctrl3d::view {

namespace {

using V = std::array<double, 3>;
V sub(const V& a, const V& b) { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }
double dot(const V& a, const V& b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
V cross(const V& a, const V& b) { return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]}; }
V unit(V a) {
    const double l = std::sqrt(dot(a, a));
    if (l > 0) {
        for (double& v : a) v /= l;
    }
    return a;
}

// The camera's frame: right, down, forward (image x, image y, depth).
struct Frame {
    V eye, right, down, forward;
    double focal;  // pixels
    double cx, cy;
};

Frame frameOf(const CameraView& v) {
    Frame f;
    f.eye = v.eye;
    f.forward = unit(sub(v.target, v.eye));
    V up = unit(v.up);
    if (std::abs(dot(up, f.forward)) > 0.999) up = std::abs(f.forward[1]) < 0.9 ? V{0, 1, 0} : V{0, 0, -1};
    f.right = unit(cross(f.forward, up));
    f.down = cross(f.forward, f.right);
    f.focal = 0.5 * v.height / std::tan(0.5 * v.fieldOfView * 3.14159265358979323846 / 180.0);
    f.cx = 0.5 * v.width;
    f.cy = 0.5 * v.height;
    return f;
}

}  // namespace

std::optional<std::array<double, 3>> CameraImage::pointAt(int x, int y) const {
    if (x < 0 || y < 0 || x >= width || y >= height) return std::nullopt;
    const float d = depth[static_cast<std::size_t>(y) * static_cast<std::size_t>(width) + static_cast<std::size_t>(x)];
    if (d <= 0) return std::nullopt;
    const Frame f = frameOf(view);
    const double px = (x + 0.5 - f.cx) / f.focal * d, py = (y + 0.5 - f.cy) / f.focal * d;
    return V{f.eye[0] + f.right[0] * px + f.down[0] * py + f.forward[0] * d, f.eye[1] + f.right[1] * px + f.down[1] * py + f.forward[1] * d,
             f.eye[2] + f.right[2] * px + f.down[2] * py + f.forward[2] * d};
}

CameraImage renderCamera(const geom::Mesh& mesh, const std::vector<geom::AssemblyPart>& parts, const CameraView& view,
                         const std::vector<std::uint32_t>& partColor) {
    CameraImage img;
    img.view = view;
    img.width = std::max(1, view.width);
    img.height = std::max(1, view.height);
    const std::size_t n = static_cast<std::size_t>(img.width) * static_cast<std::size_t>(img.height);
    img.color.assign(n, 0xFF2A2D31);  // a dark background: what it does not see
    img.depth.assign(n, 0.0f);
    img.part.assign(n, -1);
    std::vector<float> zbuf(n, 1e30f);
    const Frame f = frameOf(view);
    // Which part each triangle belongs to.
    const std::size_t triangles = mesh.indices.size() / 3;
    std::vector<std::int32_t> partOf(triangles, -1);
    for (std::size_t p = 0; p < parts.size(); ++p) {
        for (std::size_t t = parts[p].firstTriangle; t < parts[p].firstTriangle + parts[p].triangles && t < triangles; ++t) partOf[t] = static_cast<std::int32_t>(p);
    }
    const double nearest = std::max(1e-3, view.nearest);
    struct P {
        double x, y, z;  // pixels, pixels, depth
    };
    for (std::size_t t = 0; t < triangles; ++t) {
        V w[3];
        for (int k = 0; k < 3; ++k) {
            const std::uint32_t i = mesh.indices[3 * t + static_cast<std::size_t>(k)];
            w[k] = {mesh.positions[3 * i], mesh.positions[3 * i + 1], mesh.positions[3 * i + 2]};
        }
        // Camera coordinates.
        V c[3];
        for (int k = 0; k < 3; ++k) {
            const V r = sub(w[k], f.eye);
            c[k] = {dot(r, f.right), dot(r, f.down), dot(r, f.forward)};
        }
        // Clipped against the near plane: a triangle with a corner behind it is cut into one or two.
        std::vector<V> poly;
        for (int k = 0; k < 3; ++k) {
            const V& a = c[k];
            const V& b = c[(k + 1) % 3];
            const bool ain = a[2] >= nearest, bin = b[2] >= nearest;
            if (ain) poly.push_back(a);
            if (ain != bin) {
                const double s = (nearest - a[2]) / (b[2] - a[2]);
                poly.push_back({a[0] + (b[0] - a[0]) * s, a[1] + (b[1] - a[1]) * s, nearest});
            }
        }
        if (poly.size() < 3) continue;
        const V normal = unit(cross(sub(w[1], w[0]), sub(w[2], w[0])));
        // A light beside the camera (up and to the right of it) and a little from above: faces at
        // different angles differ, as under a ring light that is not quite round.
        const V light = unit({f.forward[0] - 0.45 * f.right[0] - 0.35 * f.down[0], f.forward[1] - 0.45 * f.right[1] - 0.35 * f.down[1],
                              f.forward[2] - 0.45 * f.right[2] - 0.35 * f.down[2]});
        const double lambert = std::abs(dot(normal, light)) * 0.72 + std::abs(dot(normal, V{0, 1, 0})) * 0.1 + 0.16;
        std::uint32_t base = 0xFFB4B8BE;
        const std::uint32_t face = t < mesh.triangleFace.size() ? mesh.triangleFace[t] : 0;
        if (partOf[t] >= 0 && static_cast<std::size_t>(partOf[t]) < partColor.size() && partColor[static_cast<std::size_t>(partOf[t])] != 0) base = partColor[static_cast<std::size_t>(partOf[t])];
        if (face < mesh.faceColor.size() && mesh.faceColor[face] != 0) base = mesh.faceColor[face];
        const auto shade = [&](int shift) {
            return static_cast<std::uint32_t>(std::clamp(((base >> shift) & 0xFF) * std::min(1.0, lambert), 0.0, 255.0));
        };
        const std::uint32_t color = 0xFF000000u | (shade(16) << 16) | (shade(8) << 8) | shade(0);
        // Fan of triangles over the clipped polygon.
        for (std::size_t k = 1; k + 1 < poly.size(); ++k) {
            const V* q[3] = {&poly[0], &poly[k], &poly[k + 1]};
            P s[3];
            for (int j = 0; j < 3; ++j) s[j] = {f.cx + f.focal * (*q[j])[0] / (*q[j])[2], f.cy + f.focal * (*q[j])[1] / (*q[j])[2], (*q[j])[2]};
            const double area = (s[1].x - s[0].x) * (s[2].y - s[0].y) - (s[2].x - s[0].x) * (s[1].y - s[0].y);
            if (std::abs(area) < 1e-12) continue;
            const int x0 = std::max(0, static_cast<int>(std::floor(std::min({s[0].x, s[1].x, s[2].x}))));
            const int x1 = std::min(img.width - 1, static_cast<int>(std::ceil(std::max({s[0].x, s[1].x, s[2].x}))));
            const int y0 = std::max(0, static_cast<int>(std::floor(std::min({s[0].y, s[1].y, s[2].y}))));
            const int y1 = std::min(img.height - 1, static_cast<int>(std::ceil(std::max({s[0].y, s[1].y, s[2].y}))));
            if (x0 > x1 || y0 > y1) continue;
            // Depth interpolated as 1/z (straight in the picture).
            const double iz[3] = {1.0 / s[0].z, 1.0 / s[1].z, 1.0 / s[2].z};
            for (int y = y0; y <= y1; ++y) {
                for (int x = x0; x <= x1; ++x) {
                    const double px = x + 0.5, py = y + 0.5;
                    const double w0 = ((s[1].x - px) * (s[2].y - py) - (s[2].x - px) * (s[1].y - py)) / area;
                    const double w1 = ((s[2].x - px) * (s[0].y - py) - (s[0].x - px) * (s[2].y - py)) / area;
                    const double w2 = 1.0 - w0 - w1;
                    if (w0 < -1e-9 || w1 < -1e-9 || w2 < -1e-9) continue;
                    const double z = 1.0 / (w0 * iz[0] + w1 * iz[1] + w2 * iz[2]);
                    if (z > view.farthest) continue;
                    const std::size_t at = static_cast<std::size_t>(y) * static_cast<std::size_t>(img.width) + static_cast<std::size_t>(x);
                    if (z >= zbuf[at]) continue;
                    zbuf[at] = static_cast<float>(z);
                    img.color[at] = color;
                    img.depth[at] = static_cast<float>(z);
                    img.part[at] = partOf[t];
                }
            }
        }
    }
    // Nearer brighter: what stands out of the scene shows against what lies behind it.
    float lo = 1e30f, hi = 0.0f;
    for (const float d : img.depth) {
        if (d > 0) lo = std::min(lo, d), hi = std::max(hi, d);
    }
    if (hi > lo) {
        for (std::size_t i = 0; i < n; ++i) {
            if (img.depth[i] <= 0) continue;
            const double k = 1.0 - 0.35 * (img.depth[i] - lo) / (hi - lo);
            const std::uint32_t c = img.color[i];
            const auto ch = [&](int s) { return static_cast<std::uint32_t>(std::clamp(((c >> s) & 0xFF) * k, 0.0, 255.0)); };
            img.color[i] = 0xFF000000u | (ch(16) << 16) | (ch(8) << 8) | ch(0);
        }
    }
    return img;
}

std::vector<SeenPart> seenParts(const CameraImage& image, std::size_t partCount) {
    std::vector<SeenPart> all(partCount);
    for (std::size_t p = 0; p < partCount; ++p) {
        all[p].part = p;
        all[p].low = {1e300, 1e300, 1e300};
        all[p].high = {-1e300, -1e300, -1e300};
    }
    for (int y = 0; y < image.height; ++y) {
        for (int x = 0; x < image.width; ++x) {
            const std::int32_t p = image.part[static_cast<std::size_t>(y) * static_cast<std::size_t>(image.width) + static_cast<std::size_t>(x)];
            if (p < 0 || static_cast<std::size_t>(p) >= partCount) continue;
            const auto q = image.pointAt(x, y);
            if (!q) continue;
            SeenPart& s = all[static_cast<std::size_t>(p)];
            ++s.pixels;
            for (int k = 0; k < 3; ++k) {
                s.centre[static_cast<std::size_t>(k)] += (*q)[static_cast<std::size_t>(k)];
                s.low[static_cast<std::size_t>(k)] = std::min(s.low[static_cast<std::size_t>(k)], (*q)[static_cast<std::size_t>(k)]);
                s.high[static_cast<std::size_t>(k)] = std::max(s.high[static_cast<std::size_t>(k)], (*q)[static_cast<std::size_t>(k)]);
            }
        }
    }
    std::vector<SeenPart> out;
    for (auto& s : all) {
        if (s.pixels == 0) continue;
        for (double& v : s.centre) v /= s.pixels;
        out.push_back(s);
    }
    std::sort(out.begin(), out.end(), [](const SeenPart& a, const SeenPart& b) { return a.pixels > b.pixels; });
    return out;
}

std::vector<std::uint16_t> depthImage16(const CameraImage& image) {
    std::vector<std::uint16_t> out(image.depth.size(), 0);
    for (std::size_t i = 0; i < out.size(); ++i) out[i] = static_cast<std::uint16_t>(std::clamp<double>(std::lround(image.depth[i]), 0.0, 65535.0));
    return out;
}

std::string pointCloudPly(const CameraImage& image, int step) {
    step = std::max(1, step);
    std::ostringstream body;
    int count = 0;
    for (int y = 0; y < image.height; y += step) {
        for (int x = 0; x < image.width; x += step) {
            const auto q = image.pointAt(x, y);
            if (!q) continue;
            const std::uint32_t c = image.color[static_cast<std::size_t>(y) * static_cast<std::size_t>(image.width) + static_cast<std::size_t>(x)];
            body << (*q)[0] << " " << (*q)[1] << " " << (*q)[2] << " " << ((c >> 16) & 0xFF) << " " << ((c >> 8) & 0xFF) << " " << (c & 0xFF) << "\n";
            ++count;
        }
    }
    std::ostringstream out;
    out << "ply\nformat ascii 1.0\ncomment ctrl3CAD simulated 3D camera, mm\nelement vertex " << count
        << "\nproperty float x\nproperty float y\nproperty float z\nproperty uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n" << body.str();
    return out.str();
}

CameraView paintView(const geom::PaintResult& paint) {
    std::array<double, 3> lo{1e300, 1e300, 1e300}, hi{-1e300, -1e300, -1e300};
    for (std::size_t i = 0; i + 2 < paint.mesh.positions.size(); i += 3) {
        for (std::size_t k = 0; k < 3; ++k) {
            lo[k] = std::min(lo[k], static_cast<double>(paint.mesh.positions[i + k]));
            hi[k] = std::max(hi[k], static_cast<double>(paint.mesh.positions[i + k]));
        }
    }
    if (lo[0] > hi[0]) lo = hi = {0, 0, 0};
    const std::array<double, 3> centre{(lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, (lo[2] + hi[2]) / 2};
    const double size = std::max({hi[0] - lo[0], hi[2] - lo[2], 100.0});
    CameraView v;
    v.target = centre;
    v.eye = {centre[0] + 0.1 * size, centre[1] + 1.3 * size, centre[2] + 0.5 * size};
    v.up = {0, 1, 0};
    v.fieldOfView = 45.0;
    v.width = 960, v.height = 720;
    v.farthest = 20 * size + 5000;
    return v;
}

CameraImage paintPicture(const geom::AssemblyResult& built, const geom::PaintResult& paint, const std::vector<core::ComponentId>& painted,
                         const std::vector<core::ComponentId>& leaveOut, const std::optional<CameraView>& view) {
    geom::Mesh mesh;
    mesh.positions = built.mesh.positions;
    std::uint32_t faces = 0;
    for (const auto f : built.mesh.triangleFace) faces = std::max(faces, f + 1);
    mesh.faceColor = built.mesh.faceColor;
    mesh.faceColor.resize(faces, 0);
    for (const auto& part : built.parts) {
        if (std::find(painted.begin(), painted.end(), part.component) != painted.end()) continue;
        if (std::find(leaveOut.begin(), leaveOut.end(), part.component) != leaveOut.end()) continue;
        for (std::size_t t = part.firstTriangle; t < part.firstTriangle + part.triangles; ++t) {
            for (std::size_t k = 0; k < 3; ++k) mesh.indices.push_back(built.mesh.indices[3 * t + k]);
            mesh.triangleFace.push_back(t < built.mesh.triangleFace.size() ? built.mesh.triangleFace[t] : 0);
        }
    }
    const auto first = static_cast<std::uint32_t>(mesh.positions.size() / 3);
    mesh.positions.insert(mesh.positions.end(), paint.mesh.positions.begin(), paint.mesh.positions.end());
    for (const auto i : paint.mesh.indices) mesh.indices.push_back(first + i);
    for (const auto f : paint.mesh.triangleFace) mesh.triangleFace.push_back(faces + f);
    mesh.faceColor.insert(mesh.faceColor.end(), paint.mesh.faceColor.begin(), paint.mesh.faceColor.end());
    return renderCamera(mesh, {}, view ? *view : paintView(paint));
}

}  // namespace ctrl3d::view
