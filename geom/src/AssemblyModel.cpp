#include "ctrl3d/geom/AssemblyModel.h"
#include "ctrl3d/geom/MeshFile.h"

#include <algorithm>
#include <cmath>
#include <array>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <utility>

#include "ctrl3d/core/Material.h"
#include "ctrl3d/geom/Model.h"

namespace ctrl3d::geom {

namespace {

constexpr int kMaxDepth = 16;  // nested assemblies; also stops a file that contains itself

long long stampOf(const std::string& path) {
    std::error_code failed;
    const auto time = std::filesystem::last_write_time(
        std::filesystem::path(std::u8string(path.begin(), path.end())), failed);
    return failed ? 0 : static_cast<long long>(time.time_since_epoch().count());
}

std::size_t faceCount(const Mesh& mesh) {
    std::size_t count = mesh.faceColor.size();
    for (const std::uint32_t face : mesh.triangleFace) {
        count = std::max(count, static_cast<std::size_t>(face) + 1);
    }
    return count;
}

// --- the mesh of a file, kept on disk between runs ------------------------

constexpr char kCacheMagic[8] = {'C', '3', 'D', 'M', 'E', 'S', 'H', '3'};

std::filesystem::path pathOf(const std::string& utf8) {
    return std::filesystem::path(std::u8string(utf8.begin(), utf8.end()));
}

// Where the mesh of 'path' at this quality is kept: named by a hash, the
// file itself says which path and quality it is of.
std::filesystem::path cacheFile(const std::string& folder, const std::string& path, const MeshQuality& quality) {
    std::uint64_t hash = 1469598103934665603ull;
    const auto mix = [&](const void* data, std::size_t size) {
        const auto* bytes = static_cast<const unsigned char*>(data);
        for (std::size_t i = 0; i < size; ++i) {
            hash = (hash ^ bytes[i]) * 1099511628211ull;
        }
    };
    mix(path.data(), path.size());
    mix(&quality.relativeDeflection, sizeof(double));
    mix(&quality.angle, sizeof(double));
    char name[32];
    std::snprintf(name, sizeof(name), "%016llx.mesh", static_cast<unsigned long long>(hash));
    return pathOf(folder) / name;
}

template <typename T>
void put(std::ofstream& out, const T& value) {
    out.write(reinterpret_cast<const char*>(&value), sizeof(T));
}
template <typename T>
void putAll(std::ofstream& out, const std::vector<T>& values) {
    put(out, static_cast<std::uint64_t>(values.size()));
    out.write(reinterpret_cast<const char*>(values.data()), static_cast<std::streamsize>(values.size() * sizeof(T)));
}
template <typename T>
bool get(std::ifstream& in, T& value) {
    in.read(reinterpret_cast<char*>(&value), sizeof(T));
    return static_cast<bool>(in);
}
template <typename T>
bool getAll(std::ifstream& in, std::vector<T>& values, std::uint64_t limit) {
    std::uint64_t count = 0;
    if (!get(in, count) || count > limit) {
        return false;
    }
    values.resize(static_cast<std::size_t>(count));
    in.read(reinterpret_cast<char*>(values.data()), static_cast<std::streamsize>(count * sizeof(T)));
    return static_cast<bool>(in);
}

struct CachedMesh {
    Mesh mesh;
    double volume = 0.0;
    double massGrams = 0.0;
};

void writeCache(const std::filesystem::path& file, const std::string& path, long long stamp,
                const MeshQuality& quality, const CachedMesh& cached) {
    std::error_code failed;
    std::filesystem::create_directories(file.parent_path(), failed);
    std::filesystem::path partial = file;
    partial += ".part";
    {
        std::ofstream out(partial, std::ios::binary | std::ios::trunc);
        if (!out) {
            return;
        }
        out.write(kCacheMagic, sizeof(kCacheMagic));
        put(out, static_cast<std::uint64_t>(path.size()));
        out.write(path.data(), static_cast<std::streamsize>(path.size()));
        put(out, stamp);
        put(out, quality.relativeDeflection);
        put(out, quality.angle);
        put(out, cached.volume);
        put(out, cached.massGrams);
        putAll(out, cached.mesh.positions);
        putAll(out, cached.mesh.indices);
        putAll(out, cached.mesh.triangleFace);
        putAll(out, cached.mesh.faceColor);
        putAll(out, cached.mesh.faceMaterial);
        // The edges as one run of numbers and where each of them ends.
        std::vector<std::uint64_t> ends;
        std::vector<float> all;
        for (const std::vector<float>& edge : cached.mesh.edges) {
            all.insert(all.end(), edge.begin(), edge.end());
            ends.push_back(all.size());
        }
        putAll(out, ends);
        putAll(out, all);
        if (!out) {
            out.close();
            std::filesystem::remove(partial, failed);
            return;
        }
    }
    // Put in place whole: a reader never sees half a file.
    std::filesystem::rename(partial, file, failed);
    if (failed) {
        std::filesystem::remove(partial, failed);
    }
}

bool readCache(const std::filesystem::path& file, const std::string& path, long long stamp,
               const MeshQuality& quality, CachedMesh& cached) {
    std::error_code failed;
    const std::uint64_t size = static_cast<std::uint64_t>(std::filesystem::file_size(file, failed));
    if (failed) {
        return false;
    }
    std::ifstream in(file, std::ios::binary);
    char magic[sizeof(kCacheMagic)];
    in.read(magic, sizeof(magic));
    std::uint64_t length = 0;
    if (!in || std::memcmp(magic, kCacheMagic, sizeof(magic)) != 0 || !get(in, length) || length != path.size()) {
        return false;
    }
    std::string stored(path.size(), ' ');
    in.read(stored.data(), static_cast<std::streamsize>(stored.size()));
    long long storedStamp = 0;
    double deflection = 0.0, angle = 0.0;
    if (!in || stored != path || !get(in, storedStamp) || storedStamp != stamp || !get(in, deflection) ||
        !get(in, angle) || deflection != quality.relativeDeflection || angle != quality.angle ||
        !get(in, cached.volume) || !get(in, cached.massGrams)) {
        return false;
    }
    std::vector<std::uint64_t> ends;
    std::vector<float> all;
    // No list can hold more entries than the file has bytes.
    if (!getAll(in, cached.mesh.positions, size) || !getAll(in, cached.mesh.indices, size) ||
        !getAll(in, cached.mesh.triangleFace, size) || !getAll(in, cached.mesh.faceColor, size) ||
        !getAll(in, cached.mesh.faceMaterial, size) ||
        !getAll(in, ends, size) || !getAll(in, all, size)) {
        return false;
    }
    // A file cut short or damaged must not lead outside the lists.
    const std::size_t corners = cached.mesh.positions.size() / 3;
    for (const std::uint32_t index : cached.mesh.indices) {
        if (index >= corners) {
            return false;
        }
    }
    if (cached.mesh.indices.size() % 3 != 0 || cached.mesh.triangleFace.size() != cached.mesh.indices.size() / 3) {
        return false;
    }
    std::uint64_t from = 0;
    cached.mesh.edges.reserve(ends.size());
    for (const std::uint64_t end : ends) {
        if (end < from || end > all.size()) {
            return false;
        }
        cached.mesh.edges.emplace_back(all.begin() + static_cast<std::ptrdiff_t>(from),
                                       all.begin() + static_cast<std::ptrdiff_t>(end));
        from = end;
    }
    return true;
}

// Appends 'part', moved by 'placement', to 'whole'.
void append(Mesh& whole, const Mesh& part, std::size_t faces, const core::Transform& placement,
            std::uint32_t color, std::size_t firstFace) {
    const auto base = static_cast<std::uint32_t>(whole.positions.size() / 3);
    const std::size_t firstPosition = whole.positions.size();
    whole.positions.resize(firstPosition + part.positions.size() / 3 * 3);
    float* target = whole.positions.data() + firstPosition;
    for (std::size_t i = 0; i + 2 < part.positions.size(); i += 3, target += 3) {
        const auto p = placement.apply({part.positions[i], part.positions[i + 1], part.positions[i + 2]});
        target[0] = static_cast<float>(p[0]);
        target[1] = static_cast<float>(p[1]);
        target[2] = static_cast<float>(p[2]);
    }
    const std::size_t firstIndex = whole.indices.size();
    whole.indices.resize(firstIndex + part.indices.size());
    for (std::size_t i = 0; i < part.indices.size(); ++i) {
        whole.indices[firstIndex + i] = base + part.indices[i];
    }
    const std::size_t firstTriangle = whole.triangleFace.size();
    whole.triangleFace.resize(firstTriangle + part.triangleFace.size());
    for (std::size_t i = 0; i < part.triangleFace.size(); ++i) {
        whole.triangleFace[firstTriangle + i] = static_cast<std::uint32_t>(firstFace) + part.triangleFace[i];
    }
    whole.faceColor.resize(firstFace + faces, 0);
    for (std::size_t face = 0; face < faces; ++face) {
        const std::uint32_t own = face < part.faceColor.size() ? part.faceColor[face] : 0;
        // A colour set on the component wins over the part's own.
        whole.faceColor[firstFace + face] = color != 0 ? color : own;
    }
    if (!part.faceMaterial.empty()) {
        whole.faceMaterial.resize(firstFace, 0);
        whole.faceMaterial.insert(whole.faceMaterial.end(), part.faceMaterial.begin(), part.faceMaterial.end());
    }
    for (const std::vector<float>& edge : part.edges) {
        std::vector<float> moved;
        moved.reserve(edge.size());
        for (std::size_t i = 0; i + 2 < edge.size(); i += 3) {
            const auto p = placement.apply({edge[i], edge[i + 1], edge[i + 2]});
            moved.push_back(static_cast<float>(p[0]));
            moved.push_back(static_cast<float>(p[1]));
            moved.push_back(static_cast<float>(p[2]));
        }
        whole.edges.push_back(std::move(moved));
    }
}

}  // namespace

std::optional<core::MateAnchor> edgeAnchor(const Mesh& mesh, int edge) {
    if (edge < 0 || static_cast<std::size_t>(edge) >= mesh.edges.size() || mesh.edges[static_cast<std::size_t>(edge)].size() < 6) {
        return std::nullopt;
    }
    using Vec = std::array<double, 3>;
    const std::vector<float>& line = mesh.edges[static_cast<std::size_t>(edge)];
    const std::size_t count = line.size() / 3;
    const auto at = [&](std::size_t i) { return Vec{line[i * 3], line[i * 3 + 1], line[i * 3 + 2]}; };
    const auto sub = [](const Vec& a, const Vec& b) { return Vec{a[0] - b[0], a[1] - b[1], a[2] - b[2]}; };
    const auto dot = [](const Vec& a, const Vec& b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; };
    const auto cross = [](const Vec& a, const Vec& b) {
        return Vec{a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
    };
    const auto length = [&](const Vec& a) { return std::sqrt(dot(a, a)); };
    double run = 0.0;
    for (std::size_t i = 1; i < count; ++i) {
        run += length(sub(at(i), at(i - 1)));
    }
    const double fine = std::max(1e-3, run * 1e-4);   // what the numbers of a mesh are good for
    if (run < 1e-6) {
        return std::nullopt;
    }
    core::MateAnchor anchor;
    const Vec from = at(0), chord = sub(at(count - 1), from);
    const double straight = length(chord);
    if (straight > run * 0.5) {
        const Vec way = {chord[0] / straight, chord[1] / straight, chord[2] / straight};
        bool line3 = true;
        for (std::size_t i = 1; line3 && i + 1 < count; ++i) {
            line3 = length(cross(sub(at(i), from), way)) < fine;
        }
        if (line3) {
            anchor.kind = core::MateAnchor::Kind::Line;
            anchor.point = {from[0] + chord[0] / 2.0, from[1] + chord[1] / 2.0, from[2] + chord[2] / 2.0};
            anchor.direction = way;
            return anchor;
        }
    }
    // The circle through three points well apart; the others must lie on it.
    if (count < 4) {
        return std::nullopt;
    }
    const Vec p = at(0), q = at(count / 3), r = at(2 * count / 3);
    const Vec u = sub(q, p), v = sub(r, p), n = cross(u, v);
    const double area = dot(n, n);
    if (area < 1e-12) {
        return std::nullopt;
    }
    const Vec first = cross(v, n), second = cross(n, u);
    const double uu = dot(u, u), vv = dot(v, v);
    Vec centre{};
    for (std::size_t k = 0; k < 3; ++k) {
        // From p: (|u|^2 (v x n) + |v|^2 (n x u)) / 2 |n|^2.
        centre[k] = p[k] + (uu * first[k] + vv * second[k]) / (2.0 * area);
    }
    const double radius = length(sub(p, centre)), size = std::sqrt(area);
    const Vec axis = {n[0] / size, n[1] / size, n[2] / size};
    for (std::size_t i = 0; i < count; ++i) {
        const Vec d = sub(at(i), centre);
        if (std::abs(length(d) - radius) > std::max(fine, radius * 2e-3) || std::abs(dot(d, axis)) > std::max(fine, radius * 2e-3)) {
            return std::nullopt;
        }
    }
    anchor.kind = core::MateAnchor::Kind::Axis;
    anchor.point = centre;
    anchor.direction = axis;
    anchor.radius = radius;
    return anchor;
}

std::optional<core::MateAnchor> faceAnchor(const Mesh& mesh, int face) {
    using Vec = std::array<double, 3>;
    const auto sub = [](const Vec& a, const Vec& b) { return Vec{a[0] - b[0], a[1] - b[1], a[2] - b[2]}; };
    const auto dot = [](const Vec& a, const Vec& b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; };
    const auto cross = [](const Vec& a, const Vec& b) {
        return Vec{a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
    };
    const auto length = [&](const Vec& a) { return std::sqrt(dot(a, a)); };
    const auto vertex = [&](std::uint32_t index) {
        const std::size_t at = static_cast<std::size_t>(index) * 3;
        return Vec{mesh.positions[at], mesh.positions[at + 1], mesh.positions[at + 2]};
    };

    std::vector<Vec> normals, points;
    Vec normalSum{0, 0, 0}, centroid{0, 0, 0};
    double area = 0.0;
    const std::size_t triangles = std::min(mesh.triangleFace.size(), mesh.indices.size() / 3);
    for (std::size_t t = 0; t < triangles; ++t) {
        if (face < 0 || mesh.triangleFace[t] != static_cast<std::uint32_t>(face)) {
            continue;
        }
        if (static_cast<std::size_t>(mesh.indices[t * 3 + 2]) * 3 + 2 >= mesh.positions.size()) {
            continue;
        }
        const Vec a = vertex(mesh.indices[t * 3]), b = vertex(mesh.indices[t * 3 + 1]),
                  c = vertex(mesh.indices[t * 3 + 2]);
        const Vec n = cross(sub(b, a), sub(c, a));
        const double twice = length(n);
        if (twice < 1e-12) {
            continue;
        }
        normals.push_back({n[0] / twice, n[1] / twice, n[2] / twice});
        for (int k = 0; k < 3; ++k) {
            normalSum[k] += n[k];
            centroid[k] += (a[k] + b[k] + c[k]) / 3.0 * twice;
        }
        area += twice;
        points.push_back(a);
        points.push_back(b);
        points.push_back(c);
    }
    if (normals.empty() || area <= 0.0) {
        return std::nullopt;
    }
    core::MateAnchor anchor;

    // Flat: every facet looks the same way.
    const double sumLength = length(normalSum);
    const Vec mean{normalSum[0] / sumLength, normalSum[1] / sumLength, normalSum[2] / sumLength};
    bool flat = sumLength > 1e-12;
    for (const Vec& n : normals) {
        flat = flat && dot(n, mean) > 1.0 - 1e-6;
    }
    if (flat) {
        anchor.kind = core::MateAnchor::Kind::Plane;
        anchor.point = {centroid[0] / area, centroid[1] / area, centroid[2] / area};
        anchor.direction = mean;
        return anchor;
    }

    // Round: every facet normal is square to one axis, and every vertex is at
    // one distance from it.
    if (normals.size() < 6) {
        return std::nullopt;  // too few facets to tell a round face from a kink
    }
    const Vec first = normals.front();
    Vec second = first;
    double least = 2.0;
    for (const Vec& n : normals) {
        const double alike = std::abs(dot(first, n));
        if (alike < least) {
            least = alike;
            second = n;
        }
    }
    Vec axis = cross(first, second);
    const double axisLength = length(axis);
    if (axisLength < 0.05) {
        return std::nullopt;
    }
    axis = {axis[0] / axisLength, axis[1] / axisLength, axis[2] / axisLength};
    for (const Vec& n : normals) {
        if (std::abs(dot(n, axis)) > 0.02) {
            return std::nullopt;  // a cone, a sphere, a free-form face
        }
    }
    // A circle through the vertices, seen along the axis.
    const Vec e1 = first;  // square to the axis already
    const Vec e2 = cross(axis, e1);
    double suu = 0, suv = 0, svv = 0, su = 0, sv = 0, suz = 0, svz = 0, sz = 0, along = 0;
    const Vec origin = points.front();
    for (const Vec& p : points) {
        const Vec d = sub(p, origin);
        const double u = dot(d, e1), v = dot(d, e2), z = u * u + v * v;
        suu += u * u; suv += u * v; svv += v * v; su += u; sv += v;
        suz += u * z; svz += v * z; sz += z;
        along += dot(d, axis);
    }
    const double n = static_cast<double>(points.size());
    // Solve the 3 x 3 system for (2 cu, 2 cv, r2 - cu2 - cv2) by Cramer's rule.
    const double m[3][3] = {{suu, suv, su}, {suv, svv, sv}, {su, sv, n}};
    const double rhs[3] = {suz, svz, sz};
    const auto det3 = [](const double a[3][3]) {
        return a[0][0] * (a[1][1] * a[2][2] - a[1][2] * a[2][1]) -
               a[0][1] * (a[1][0] * a[2][2] - a[1][2] * a[2][0]) +
               a[0][2] * (a[1][0] * a[2][1] - a[1][1] * a[2][0]);
    };
    const double determinant = det3(m);
    if (std::abs(determinant) < 1e-12) {
        return std::nullopt;
    }
    double solution[3];
    for (int column = 0; column < 3; ++column) {
        double replaced[3][3];
        for (int i = 0; i < 3; ++i) {
            for (int j = 0; j < 3; ++j) {
                replaced[i][j] = j == column ? rhs[i] : m[i][j];
            }
        }
        solution[column] = det3(replaced) / determinant;
    }
    const double cu = solution[0] / 2.0, cv = solution[1] / 2.0;
    const double radius = std::sqrt(std::max(0.0, solution[2] + cu * cu + cv * cv));
    if (radius < 1e-9) {
        return std::nullopt;
    }
    for (const Vec& p : points) {
        const Vec d = sub(p, origin);
        const double distance = std::hypot(dot(d, e1) - cu, dot(d, e2) - cv);
        if (std::abs(distance - radius) > std::max(radius * 2e-3, 1e-4)) {
            return std::nullopt;
        }
    }
    const double middle = along / n;
    anchor.kind = core::MateAnchor::Kind::Axis;
    anchor.direction = axis;
    anchor.radius = radius;
    for (int k = 0; k < 3; ++k) {
        anchor.point[static_cast<std::size_t>(k)] = origin[static_cast<std::size_t>(k)] +
                                                    cu * e1[static_cast<std::size_t>(k)] +
                                                    cv * e2[static_cast<std::size_t>(k)] +
                                                    middle * axis[static_cast<std::size_t>(k)];
    }
    return anchor;
}

AssemblyBuilder::AssemblyBuilder(Kernel& kernel, DocumentLoader loader)
    : m_kernel(kernel), m_loader(std::move(loader)) {}

void AssemblyBuilder::clear() {
    m_sources.clear();
}

void AssemblyBuilder::setMeshCache(std::string folder) {
    m_cacheFolder = std::move(folder);
    if (m_cacheFolder.empty()) {
        return;
    }
    // Meshes not written for two months belong to files long gone or changed.
    std::error_code failed;
    const auto old = std::filesystem::file_time_type::clock::now() - std::chrono::hours(24 * 60);
    for (std::filesystem::directory_iterator it(pathOf(m_cacheFolder), failed), end; !failed && it != end;
         it.increment(failed)) {
        std::error_code ignored;
        if (it->path().extension() == ".mesh" && std::filesystem::last_write_time(it->path(), ignored) < old) {
            std::filesystem::remove(it->path(), ignored);
        }
    }
}

AssemblyBuilder::Piece AssemblyBuilder::piece(const std::string& path, const MeshQuality& quality) {
    const Source& from = source(path, quality, 0);
    return {&from.mesh, from.volume, from.massGrams, from.error};
}

const AssemblyBuilder::Source& AssemblyBuilder::source(const std::string& path,
                                                       const MeshQuality& quality, int depth) {
    const long long stamp = stampOf(path);
    const auto cached = m_sources.find(path);
    if (cached != m_sources.end() && cached->second.stamp == stamp &&
        cached->second.chord == quality.relativeDeflection) {
        return cached->second;
    }
    Source loaded;
    loaded.stamp = stamp;
    loaded.chord = quality.relativeDeflection;
    // The mesh kept from an earlier run, when the file is as it was then.
    long long cacheStamp = stamp;
    const auto fromCache = [&] {
        CachedMesh cached;
        if (m_cacheFolder.empty() || stamp == 0 ||
            !readCache(cacheFile(m_cacheFolder, path, quality), path, cacheStamp, quality, cached)) {
            return false;
        }
        loaded.mesh = std::move(cached.mesh);
        loaded.volume = cached.volume;
        loaded.massGrams = cached.massGrams;
        loaded.shapePending = true;
        return true;
    };
    const auto toCache = [&] {
        if (!m_cacheFolder.empty() && stamp != 0 && loaded.error.empty() && !loaded.mesh.indices.empty()) {
            writeCache(cacheFile(m_cacheFolder, path, quality), path, cacheStamp, quality,
                       CachedMesh{loaded.mesh, loaded.volume, loaded.massGrams});
        }
    };

    switch (core::componentKind(path)) {
        case core::ComponentKind::Part: {
            core::Document part;
            std::string error;
            if (!m_loader || !m_loader(path, part, error)) {
                loaded.error = path + ": " + (error.empty() ? "the file could not be read" : error);
                break;
            }
            // The mesh depends on the geometry the part brings in as well.
            for (const core::Feature& feature : part.features()) {
                if (feature.type == core::FeatureType::Import) {
                    cacheStamp = cacheStamp * 31 + stampOf(feature.path);
                }
            }
            if (fromCache()) {
                break;
            }
            const BuildResult built = buildModel(m_kernel, part);
            for (const std::string& problem : built.errors) {
                loaded.error = path + ": " + problem;
            }
            if (built.shape.isNull()) {
                break;
            }
            loaded.shape = built.shape;
            loaded.mesh = m_kernel.tessellate(built.shape, quality);
            loaded.volume = m_kernel.volume(built.shape);
            loaded.massGrams = core::massGrams(part.appearance(), loaded.volume);
            // Faces coloured one by one in the part keep their colour in the assembly.
            if (!part.faceColors().empty()) {
                loaded.mesh.faceColor.resize(faceCount(loaded.mesh), 0);
                for (const auto& [face, color] : part.faceColors()) {
                    if (face >= 0 && static_cast<std::size_t>(face) < loaded.mesh.faceColor.size()) {
                        loaded.mesh.faceColor[static_cast<std::size_t>(face)] = color;
                    }
                }
            }
            if (const std::uint8_t made = core::materialNumber(part.appearance().material); made != 0) {
                loaded.mesh.faceMaterial.assign(faceCount(loaded.mesh), made);
            }
            // The part's material or colour, where a face has none of its own.
            const std::uint32_t partColor = core::displayColor(part.appearance());
            if (partColor != 0) {
                loaded.mesh.faceColor.resize(faceCount(loaded.mesh), 0);
                for (std::uint32_t& color : loaded.mesh.faceColor) {
                    if (color == 0) {
                        color = partColor;
                    }
                }
            }
            toCache();
            break;
        }
        case core::ComponentKind::Solid: {
            if (fromCache()) {
                break;
            }
            const std::size_t dot = path.find_last_of('.');
            const char first = dot + 1 < path.size() ? path[dot + 1] : ' ';
            const bool brep = first == 'b' || first == 'B';
            const Shape shape = brep ? m_kernel.importBrep(path) : m_kernel.importStep(path);
            if (shape.isNull()) {
                loaded.error = path + ": the geometry could not be read";
                break;
            }
            loaded.shape = shape;
            loaded.mesh = m_kernel.tessellate(shape, quality);
            loaded.volume = m_kernel.volume(shape);
            toCache();
            break;
        }
        case core::ComponentKind::Mesh: {
            std::string error;
            loaded.mesh = readStl(path, &error);
            if (loaded.mesh.empty()) {
                loaded.error = path + ": " + (error.empty() ? "the mesh could not be read" : error);
                break;
            }
            loaded.volume = meshVolume(loaded.mesh);
            break;
        }
        case core::ComponentKind::Assembly: {
            core::Document nested;
            std::string error;
            if (depth >= kMaxDepth) {
                loaded.error = path + ": assemblies are nested too deep (does one contain itself?)";
                break;
            }
            if (!m_loader || !m_loader(path, nested, error)) {
                loaded.error = path + ": " + (error.empty() ? "the file could not be read" : error);
                break;
            }
            // The sub-assembly as one rigid mesh.
            AssemblyResult inner;
            place(nested, core::Transform{}, 0, 0, quality, depth + 1, inner);
            loaded.mesh = std::move(inner.mesh);
            loaded.shapePending = true;  // put together when an export asks
            loaded.volume = inner.volume;
            loaded.massGrams = inner.massGrams;
            if (!inner.errors.empty()) {
                loaded.error = inner.errors.front();
            }
            break;
        }
        case core::ComponentKind::Unknown:
            loaded.error = path + ": this kind of file cannot be placed in an assembly";
            break;
    }
    loaded.faces = faceCount(loaded.mesh);
    return m_sources[path] = std::move(loaded);
}

void AssemblyBuilder::place(const core::Document& assembly, const core::Transform& parent,
                            core::ComponentId topLevel, std::uint32_t inheritedColor,
                            const MeshQuality& quality, int depth, AssemblyResult& result) {
    for (const core::Component& component : assembly.components()) {
        // The entries of the cache stay where they are when another file is loaded.
        const Source& loaded = source(component.path, quality, depth);
        if (!loaded.error.empty()) {
            result.errors.push_back(loaded.error);
        }
        result.volume += loaded.volume;
        result.massGrams += loaded.massGrams;
        result.componentGrams[topLevel != 0 ? topLevel : component.id] += loaded.massGrams;
        if (component.hidden || loaded.mesh.indices.empty()) {
            continue;
        }
        // Every face so far has an entry in the colours, so their number is
        // the number of faces: counting them through the triangles for every
        // component would take the square of the size of a large assembly.
        const std::size_t firstFace = result.mesh.faceColor.size();
        const std::uint32_t color = inheritedColor != 0 ? inheritedColor : component.color;
        AssemblyPart part;
        part.component = component.id;
        part.firstVertex = result.mesh.positions.size() / 3;
        part.firstTriangle = result.mesh.indices.size() / 3;
        part.firstEdge = result.mesh.edges.size();
        append(result.mesh, loaded.mesh, loaded.faces, parent * component.placement, color, firstFace);
        part.vertices = result.mesh.positions.size() / 3 - part.firstVertex;
        part.triangles = result.mesh.indices.size() / 3 - part.firstTriangle;
        part.edges = result.mesh.edges.size() - part.firstEdge;
        result.parts.push_back(part);
        result.faceComponent.resize(result.mesh.faceColor.size(),
                                    topLevel != 0 ? topLevel : component.id);
    }
}

// The exact solid of a file already loaded, read now if only its mesh was.
Shape AssemblyBuilder::shapeOf(const std::string& path, int depth) {
    const auto entry = m_sources.find(path);
    if (entry == m_sources.end()) {
        return {};
    }
    if (!entry->second.shapePending) {
        return entry->second.shape;
    }
    Shape shape;
    switch (core::componentKind(path)) {
        case core::ComponentKind::Part: {
            core::Document part;
            std::string error;
            if (m_loader && m_loader(path, part, error)) {
                shape = buildModel(m_kernel, part).shape;
            }
            break;
        }
        case core::ComponentKind::Solid: {
            const std::size_t dot = path.find_last_of('.');
            const char first = dot + 1 < path.size() ? path[dot + 1] : ' ';
            shape = first == 'b' || first == 'B' ? m_kernel.importBrep(path) : m_kernel.importStep(path);
            break;
        }
        case core::ComponentKind::Assembly: {
            core::Document nested;
            std::string error;
            if (depth < kMaxDepth && m_loader && m_loader(path, nested, error)) {
                shape = solidsOf(nested, depth + 1, nullptr);
            }
            break;
        }
        case core::ComponentKind::Mesh:  // triangles only: no solid
        case core::ComponentKind::Unknown:
            break;
    }
    // Loading the solids of a sub-assembly may have added entries, but none moved.
    Source& stored = m_sources.at(path);
    stored.shape = shape;
    stored.shapePending = false;
    return shape;
}

Shape AssemblyBuilder::solidsOf(const core::Document& assembly, int depth,
                                std::vector<std::string>* errors) {
    std::vector<Shape> placed;
    for (const core::Component& component : assembly.components()) {
        const std::string problem = source(component.path, m_quality, depth).error;
        if (errors != nullptr && !problem.empty()) {
            errors->push_back(problem);
        }
        if (component.hidden) {
            continue;
        }
        const Shape solid = shapeOf(component.path, depth);
        if (solid.isNull()) {
            continue;
        }
        const Shape moved = m_kernel.transformed(solid, component.placement);
        if (moved.isNull()) {
            if (errors != nullptr) {
                errors->push_back(component.name + ": could not be placed");
            }
            continue;
        }
        placed.push_back(moved);
    }
    return m_kernel.compound(placed);
}

Shape AssemblyBuilder::solids(const core::Document& assembly, std::vector<std::string>& errors) {
    return solidsOf(assembly, 0, &errors);
}

std::vector<std::size_t> StepTree::innermostFirst() const {
    std::vector<std::size_t> order;
    std::vector<bool> met(assemblies.size(), false);
    const std::function<void(std::size_t)> visit = [&](std::size_t i) {
        if (met[i]) {
            return;
        }
        met[i] = true;
        for (const Piece& piece : assemblies[i].pieces) {
            if (piece.assembly >= 0) {
                visit(static_cast<std::size_t>(piece.assembly));
            }
        }
        order.push_back(i);
    };
    for (std::size_t i = 0; i < assemblies.size(); ++i) {
        visit(i);
    }
    return order;
}

bool AssemblyBuilder::exportStep(const core::Document& assembly, const std::string& path, std::vector<std::string>& errors) {
    StepTree tree;
    std::map<std::string, int> parts, wholes;       // by file: each once
    const auto say = [&](const std::string& what) {
        if (std::find(errors.begin(), errors.end(), what) == errors.end()) {
            errors.push_back(what);
        }
    };
    const auto called = [](const core::Document* document, const std::string& file) {
        if (document != nullptr && !document->name().empty()) {
            return document->name();
        }
        const std::u8string stem = pathOf(file).stem().u8string();
        return std::string(stem.begin(), stem.end());
    };
    const std::function<int(const core::Document&, const std::string&, int)> gather = [&](const core::Document& from, const std::string& name, int depth) {
        // Its place first: the whole comes before what it is of.
        const int own = static_cast<int>(tree.assemblies.size());
        tree.assemblies.push_back({name, {}});
        std::vector<StepTree::Piece> pieces;
        for (const core::Component& component : from.components()) {
            if (component.hidden) {
                continue;
            }
            StepTree::Piece piece{component.name, component.placement, -1, -1, component.color};
            const core::ComponentKind kind = core::componentKind(component.path);
            if (kind == core::ComponentKind::Assembly) {
                const auto known = wholes.find(component.path);
                if (known != wholes.end()) {
                    piece.assembly = known->second;
                } else {
                    core::Document nested;
                    std::string error;
                    if (depth >= kMaxDepth || !m_loader || !m_loader(component.path, nested, error)) {
                        say(component.name + ": " + (error.empty() ? std::string("could not be read") : error));
                        continue;
                    }
                    piece.assembly = gather(nested, called(&nested, component.path), depth + 1);
                    wholes.emplace(component.path, piece.assembly);
                }
                if (piece.assembly < 0) {
                    continue;
                }
            } else {
                const auto known = parts.find(component.path);
                if (known != parts.end()) {
                    piece.part = known->second;
                } else {
                    const std::string problem = source(component.path, m_quality, depth).error;
                    if (!problem.empty()) {
                        say(problem);
                    }
                    StepTree::Part part;
                    part.shape = shapeOf(component.path, depth);
                    core::Document document;
                    std::string error;
                    if (kind == core::ComponentKind::Part && m_loader && m_loader(component.path, document, error)) {
                        part.name = called(&document, component.path);
                        part.colour = core::displayColor(document.appearance());
                        part.faces = document.faceColors();
                    } else {
                        part.name = called(nullptr, component.path);
                    }
                    if (!part.shape.isNull()) {
                        piece.part = static_cast<int>(tree.parts.size());
                        tree.parts.push_back(std::move(part));
                    }
                    parts.emplace(component.path, piece.part);
                }
                if (piece.part < 0) {
                    if (kind == core::ComponentKind::Mesh) {
                        say(component.name + ": a mesh, no solid");
                    }
                    continue;
                }
            }
            pieces.push_back(std::move(piece));
        }
        if (pieces.empty() && own > 0) {
            return -1;
        }
        tree.assemblies[static_cast<std::size_t>(own)].pieces = std::move(pieces);
        return own;
    };
    gather(assembly, called(&assembly, path), 0);
    if (tree.assemblies.front().pieces.empty()) {
        return false;
    }
    if (m_kernel.exportStep(tree, path)) {
        return true;
    }
    // Without its structure rather than not at all.
    const Shape all = solidsOf(assembly, 0, nullptr);
    return !all.isNull() && m_kernel.exportStep(all, path);
}

namespace {
// A part a section leaves whole: one marked so, or one with a thread on its outside (a screw,
// a threaded rod, a stud).
bool wholeInSections(const core::Document& part) {
    if (part.appearance().wholeInSections) {
        return true;
    }
    for (const core::Feature& feature : part.features()) {
        if (feature.type == core::FeatureType::Thread && part.isActive(feature.id)) {
            const auto inside = feature.params.find(kParamInternal);
            if (inside == feature.params.end() || inside->second == 0.0) {
                return true;
            }
        }
    }
    return false;
}

long long fileStamp(const std::string& path) {
    std::error_code error;
    const std::filesystem::path file(std::u8string(path.begin(), path.end()));
    const auto time = std::filesystem::last_write_time(file, error);
    return error ? -1 : static_cast<long long>(time.time_since_epoch().count());
}
}  // namespace

void AssemblyBuilder::collectDrawing(const core::Document& assembly, const core::Transform& parent, int depth,
                                     std::vector<Shape>& cut, DrawingSolids& out, std::vector<std::string>& errors,
                                     core::ComponentId top, std::map<core::ComponentId, std::vector<Shape>>* pieces) {
    for (const core::Component& component : assembly.components()) {
        if (component.hidden) {
            continue;
        }
        const core::ComponentId owner = depth == 0 ? component.id : top;
        const core::Transform placement = parent * component.placement;
        const core::ComponentKind kind = core::componentKind(component.path);
        if (kind == core::ComponentKind::Assembly) {
            core::Document nested;
            std::string error;
            if (depth >= kMaxDepth || !m_loader || !m_loader(component.path, nested, error)) {
                errors.push_back(component.name + ": " + (error.empty() ? std::string("could not be read") : error));
                continue;
            }
            collectDrawing(nested, placement, depth + 1, cut, out, errors, owner, pieces);
            continue;
        }
        DrawingPart& part = m_drawingParts[component.path];
        const long long stamp = fileStamp(component.path);
        if (part.stamp != stamp || (part.shape.isNull() && stamp != -1)) {
            part = DrawingPart{};
            part.stamp = stamp;
            if (kind == core::ComponentKind::Part) {
                core::Document document;
                std::string error;
                if (m_loader && m_loader(component.path, document, error)) {
                    BuildOptions options;
                    options.cosmeticThreads = true;
                    BuildResult built = buildModel(m_kernel, document, 0, nullptr, options);
                    part.shape = built.shape;
                    part.threads = measuredThreads(m_kernel, part.shape, std::move(built.threads));
                    part.whole = wholeInSections(document);
                    part.material = document.appearance().material;
                } else {
                    errors.push_back(component.name + ": " + (error.empty() ? std::string("could not be read") : error));
                }
            } else if (kind == core::ComponentKind::Solid) {
                const std::size_t dot = component.path.find_last_of('.');
                const char first = dot + 1 < component.path.size() ? component.path[dot + 1] : ' ';
                part.shape = first == 'b' || first == 'B' ? m_kernel.importBrep(component.path) : m_kernel.importStep(component.path);
            }
            part.solids = part.shape.isNull() ? 1 : std::max(1, m_kernel.solids(part.shape));
        }
        if (part.shape.isNull()) {
            continue;
        }
        const Shape moved = m_kernel.transformed(part.shape, placement);
        if (moved.isNull()) {
            errors.push_back(component.name + ": could not be placed");
            continue;
        }
        if (part.whole) {
            out.whole.push_back(moved);
        } else {
            cut.push_back(moved);
            out.cutMaterials.insert(out.cutMaterials.end(), static_cast<std::size_t>(part.solids), part.material);
        }
        if (pieces != nullptr) {
            (*pieces)[owner].push_back(moved);
        }
        const std::array<double, 3> zero = placement.apply({0.0, 0.0, 0.0});
        for (BuildResult::ThreadMark mark : part.threads) {
            const std::array<double, 3> tip = placement.apply(mark.axis);
            mark.origin = placement.apply(mark.origin);
            mark.axis = {tip[0] - zero[0], tip[1] - zero[1], tip[2] - zero[2]};
            out.threads.push_back(mark);
        }
    }
}

AssemblyBuilder::DrawingSolids AssemblyBuilder::drawingSolids(const core::Document& assembly, std::vector<std::string>& errors) {
    DrawingSolids out;
    std::vector<Shape> cut;
    std::map<core::ComponentId, std::vector<Shape>> pieces;
    collectDrawing(assembly, core::Transform{}, 0, cut, out, errors, 0, &pieces);
    for (auto& [id, shapes] : pieces) {
        out.components[id] = shapes.size() == 1 ? shapes.front() : m_kernel.compound(shapes);
    }
    if (!cut.empty()) {
        out.cut = m_kernel.compound(cut);
    }
    return out;
}

AssemblyResult AssemblyBuilder::build(const core::Document& assembly, const MeshQuality& quality) {
    m_quality = quality;
    AssemblyResult result;
    place(assembly, core::Transform{}, 0, 0, quality, 0, result);
    return result;
}

Sensed senseAlong(const AssemblyResult& built, const std::array<double, 3>& origin, const std::array<double, 3>& direction, double radius,
                  double range, core::ComponentId self) {
    return senseAlong(built, origin, direction, radius, range, self, {});
}

Sensed senseAlong(const AssemblyResult& built, const std::array<double, 3>& origin, const std::array<double, 3>& direction, double radius,
                  double range, core::ComponentId self, const std::map<core::ComponentId, core::Transform>& moved) {
    Sensed out;
    const double len = std::sqrt(direction[0] * direction[0] + direction[1] * direction[1] + direction[2] * direction[2]);
    if (len < 1e-12 || range <= 0.0) return out;
    const std::array<double, 3> d{direction[0] / len, direction[1] / len, direction[2] / len};
    // Two directions square to it, for the lines round its axis.
    std::array<double, 3> u = std::fabs(d[0]) < 0.9 ? std::array<double, 3>{1, 0, 0} : std::array<double, 3>{0, 1, 0};
    const double dot = u[0] * d[0] + u[1] * d[1] + u[2] * d[2];
    u = {u[0] - dot * d[0], u[1] - dot * d[1], u[2] - dot * d[2]};
    const double ul = std::sqrt(u[0] * u[0] + u[1] * u[1] + u[2] * u[2]);
    u = {u[0] / ul, u[1] / ul, u[2] / ul};
    const std::array<double, 3> v{d[1] * u[2] - d[2] * u[1], d[2] * u[0] - d[0] * u[2], d[0] * u[1] - d[1] * u[0]};
    std::vector<std::array<double, 3>> starts{origin};
    for (int k = 0; k < 6 && radius > 0.0; ++k) {
        const double a = k * 3.14159265358979323846 / 3.0, r = 0.7 * radius;
        starts.push_back({origin[0] + r * (std::cos(a) * u[0] + std::sin(a) * v[0]), origin[1] + r * (std::cos(a) * u[1] + std::sin(a) * v[1]),
                          origin[2] + r * (std::cos(a) * u[2] + std::sin(a) * v[2])});
    }
    // The box the beam sweeps, to pass over components far from it.
    std::array<double, 3> lo{}, hi{};
    for (int i = 0; i < 3; ++i) {
        lo[i] = std::min(origin[i], origin[i] + range * d[i]) - radius;
        hi[i] = std::max(origin[i], origin[i] + range * d[i]) + radius;
    }
    const auto& p = built.mesh.positions;
    const auto& idx = built.mesh.indices;
    double best = range;
    const std::array<double, 3> dWorld = d;
    const std::vector<std::array<double, 3>> startsWorld = starts;
    const std::array<double, 3> loWorld = lo, hiWorld = hi;
    for (const AssemblyPart& part : built.parts) {
        if (part.component == self || part.triangles == 0) continue;
        // A moved part: the beam taken back into where its triangles stand.
        auto d = dWorld;
        auto starts = startsWorld;
        auto lo = loWorld, hi = hiWorld;
        if (const auto m = moved.find(part.component); m != moved.end()) {
            const core::Transform back = m->second.inverse();
            for (auto& s0 : starts) s0 = back.apply(s0);
            const auto o = back.apply({0, 0, 0});
            const auto w = back.apply(dWorld);
            d = {w[0] - o[0], w[1] - o[1], w[2] - o[2]};
            const auto a = starts.front();
            for (int i = 0; i < 3; ++i) {
                lo[i] = std::min(a[i], a[i] + range * d[i]) - radius;
                hi[i] = std::max(a[i], a[i] + range * d[i]) + radius;
            }
        }
        std::array<double, 3> plo{1e300, 1e300, 1e300}, phi{-1e300, -1e300, -1e300};
        for (std::size_t k = part.firstVertex; k < part.firstVertex + part.vertices; ++k) {
            for (int i = 0; i < 3; ++i) {
                plo[i] = std::min(plo[i], static_cast<double>(p[3 * k + i]));
                phi[i] = std::max(phi[i], static_cast<double>(p[3 * k + i]));
            }
        }
        if (plo[0] > hi[0] || plo[1] > hi[1] || plo[2] > hi[2] || phi[0] < lo[0] || phi[1] < lo[1] || phi[2] < lo[2]) continue;
        for (std::size_t t = part.firstTriangle; t < part.firstTriangle + part.triangles; ++t) {
            std::array<std::array<double, 3>, 3> tri;
            for (int c = 0; c < 3; ++c) {
                const std::uint32_t vi = idx[3 * t + c];
                tri[c] = {p[3 * vi], p[3 * vi + 1], p[3 * vi + 2]};
            }
            const std::array<double, 3> e1{tri[1][0] - tri[0][0], tri[1][1] - tri[0][1], tri[1][2] - tri[0][2]};
            const std::array<double, 3> e2{tri[2][0] - tri[0][0], tri[2][1] - tri[0][1], tri[2][2] - tri[0][2]};
            const std::array<double, 3> h{d[1] * e2[2] - d[2] * e2[1], d[2] * e2[0] - d[0] * e2[2], d[0] * e2[1] - d[1] * e2[0]};
            const double a = e1[0] * h[0] + e1[1] * h[1] + e1[2] * h[2];
            if (std::fabs(a) < 1e-12) continue;
            const double f = 1.0 / a;
            for (const auto& s0 : starts) {
                // Moller-Trumbore.
                const std::array<double, 3> s{s0[0] - tri[0][0], s0[1] - tri[0][1], s0[2] - tri[0][2]};
                const double uu = f * (s[0] * h[0] + s[1] * h[1] + s[2] * h[2]);
                if (uu < 0.0 || uu > 1.0) continue;
                const std::array<double, 3> q{s[1] * e1[2] - s[2] * e1[1], s[2] * e1[0] - s[0] * e1[2], s[0] * e1[1] - s[1] * e1[0]};
                const double vv = f * (d[0] * q[0] + d[1] * q[1] + d[2] * q[2]);
                if (vv < 0.0 || uu + vv > 1.0) continue;
                const double at = f * (e2[0] * q[0] + e2[1] * q[1] + e2[2] * q[2]);
                if (at >= -1e-6 && at < best) {
                    best = at;
                    out.distance = std::max(0.0, at);
                    out.target = part.component;
                }
            }
        }
    }
    return out;
}

}  // namespace ctrl3d::geom

namespace ctrl3d::geom {

std::vector<SensorTrack> sensorTimeline(const AssemblyResult& built, const std::vector<core::Component>& shown,
                                        const std::vector<std::vector<core::Component>>& frames, const std::vector<core::sensor::PlacedSensor>& sensors,
                                        const std::map<core::ComponentId, std::string>& materials) {
    namespace se = core::sensor;
    std::vector<SensorTrack> out(sensors.size());
    std::map<core::ComponentId, std::size_t> index;
    for (std::size_t i = 0; i < shown.size(); ++i) index[shown[i].id] = i;
    for (std::size_t k = 0; k < frames.size(); ++k) {
        const auto& now = frames[k];
        // What moved since the assembly as it stands: by how much.
        std::map<core::ComponentId, core::Transform> moved;
        for (std::size_t i = 0; i < now.size() && i < shown.size(); ++i) {
            if (!(now[i].placement == shown[i].placement)) moved[now[i].id] = now[i].placement * shown[i].placement.inverse();
        }
        for (std::size_t s = 0; s < sensors.size(); ++s) {
            const auto& p = sensors[s];
            auto origin = p.origin;
            auto direction = p.direction;
            // A sensor riding on a moving part goes with it.
            if (const auto m = moved.find(p.component); m != moved.end()) {
                origin = m->second.apply(p.origin);
                const auto o = m->second.apply({0, 0, 0});
                const auto w = m->second.apply(p.direction);
                direction = {w[0] - o[0], w[1] - o[1], w[2] - o[2]};
            }
            const double range = se::lookRange(p.sensor);
            Sensed seen;
            if (range > 0.0) seen = senseAlong(built, origin, direction, se::lookRadius(p.sensor), range, p.component, moved);
            std::string material;
            if (const auto f = materials.find(seen.target); f != materials.end()) material = f->second;
            const bool was = !out[s].on.empty() && out[s].on.back();
            const auto r = se::readAt(p, seen.distance, seen.target, material, was);
            out[s].on.push_back(r.on);
            out[s].distance.push_back(seen.distance);
            out[s].value.push_back(r.value);
        }
    }
    return out;
}

}  // namespace ctrl3d::geom
