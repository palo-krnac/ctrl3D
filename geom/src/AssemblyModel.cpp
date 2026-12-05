#include "ctrl3d/geom/AssemblyModel.h"

#include <algorithm>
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
void append(Mesh& whole, const Mesh& part, const core::Transform& placement,
            std::uint32_t color, std::size_t firstFace) {
    const auto base = static_cast<std::uint32_t>(whole.positions.size() / 3);
    for (std::size_t i = 0; i + 2 < part.positions.size(); i += 3) {
        const auto p = placement.apply({part.positions[i], part.positions[i + 1], part.positions[i + 2]});
        whole.positions.push_back(static_cast<float>(p[0]));
        whole.positions.push_back(static_cast<float>(p[1]));
        whole.positions.push_back(static_cast<float>(p[2]));
    }
    for (const std::uint32_t index : part.indices) {
        whole.indices.push_back(base + index);
    }
    for (const std::uint32_t face : part.triangleFace) {
        whole.triangleFace.push_back(static_cast<std::uint32_t>(firstFace) + face);
    }
    const std::size_t faces = faceCount(part);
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
    return m_sources[path] = std::move(loaded);
}

void AssemblyBuilder::place(const core::Document& assembly, const core::Transform& parent,
                            core::ComponentId topLevel, std::uint32_t inheritedColor,
                            const MeshQuality& quality, int depth, AssemblyResult& result) {
    for (const core::Component& component : assembly.components()) {
        // Copy: loading another file may move the cache entries.
        const Source loaded = source(component.path, quality, depth);
        if (!loaded.error.empty()) {
            result.errors.push_back(loaded.error);
        }
        result.volume += loaded.volume;
        result.massGrams += loaded.massGrams;
        if (component.hidden || loaded.mesh.indices.empty()) {
            continue;
        }
        const std::size_t firstFace = faceCount(result.mesh);
        const std::uint32_t color = inheritedColor != 0 ? inheritedColor : component.color;
        append(result.mesh, loaded.mesh, parent * component.placement, color, firstFace);
        result.faceComponent.resize(faceCount(result.mesh),
                                    topLevel != 0 ? topLevel : component.id);
    }
}

AssemblyResult AssemblyBuilder::build(const core::Document& assembly, const MeshQuality& quality) {
    AssemblyResult result;
    place(assembly, core::Transform{}, 0, 0, quality, 0, result);
    return result;
}

}  // namespace ctrl3d::geom
