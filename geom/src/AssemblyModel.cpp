#include "ctrl3d/geom/AssemblyModel.h"

#include <algorithm>
#include <cmath>
#include <array>
#include <filesystem>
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

    switch (core::componentKind(path)) {
        case core::ComponentKind::Part: {
            core::Document part;
            std::string error;
            if (!m_loader || !m_loader(path, part, error)) {
                loaded.error = path + ": " + (error.empty() ? "the file could not be read" : error);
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
            break;
        }
        case core::ComponentKind::Solid: {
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
            loaded.shape = solidsOf(nested, depth + 1, nullptr);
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
        if (component.hidden || loaded.mesh.indices.empty()) {
            continue;
        }
        // Every face so far has an entry in the colours, so their number is
        // the number of faces: counting them through the triangles for every
        // component would take the square of the size of a large assembly.
        const std::size_t firstFace = result.mesh.faceColor.size();
        const std::uint32_t color = inheritedColor != 0 ? inheritedColor : component.color;
        append(result.mesh, loaded.mesh, loaded.faces, parent * component.placement, color, firstFace);
        result.faceComponent.resize(result.mesh.faceColor.size(),
                                    topLevel != 0 ? topLevel : component.id);
    }
}

Shape AssemblyBuilder::solidsOf(const core::Document& assembly, int depth,
                                std::vector<std::string>* errors) {
    std::vector<Shape> placed;
    for (const core::Component& component : assembly.components()) {
        // Copy: loading another file may move the cache entries.
        const Source loaded = source(component.path, m_quality, depth);
        if (errors != nullptr && !loaded.error.empty()) {
            errors->push_back(loaded.error);
        }
        if (component.hidden || loaded.shape.isNull()) {
            continue;
        }
        const Shape moved = m_kernel.transformed(loaded.shape, component.placement);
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

AssemblyResult AssemblyBuilder::build(const core::Document& assembly, const MeshQuality& quality) {
    m_quality = quality;
    AssemblyResult result;
    place(assembly, core::Transform{}, 0, 0, quality, 0, result);
    return result;
}

}  // namespace ctrl3d::geom
