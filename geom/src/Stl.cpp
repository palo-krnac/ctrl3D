#include "ctrl3d/geom/Stl.h"

#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <vector>

namespace ctrl3d::geom {
namespace {

void put(std::vector<char>& out, float value) {
    // STL is little-endian, as is every machine this program runs on.
    char bytes[4];
    std::memcpy(bytes, &value, 4);
    out.insert(out.end(), bytes, bytes + 4);
}

}  // namespace

MeshQuality printQuality() {
    MeshQuality quality;
    quality.relativeDeflection = 0.0001;
    quality.angle = 0.1;
    return quality;
}

bool writeStl(const Mesh& mesh, const std::string& path) {
    if (mesh.empty()) {
        return false;
    }
    std::vector<char> body;
    body.reserve(mesh.triangleCount() * 50);
    std::uint32_t count = 0;
    const std::size_t vertices = mesh.positions.size() / 3;
    for (std::size_t t = 0; t + 2 < mesh.indices.size(); t += 3) {
        std::array<std::array<float, 3>, 3> corner{};
        bool valid = true;
        for (int k = 0; k < 3; ++k) {
            const std::size_t v = mesh.indices[t + static_cast<std::size_t>(k)];
            if (v >= vertices) {
                valid = false;
                break;
            }
            corner[static_cast<std::size_t>(k)] = {mesh.positions[v * 3], mesh.positions[v * 3 + 1],
                                                   mesh.positions[v * 3 + 2]};
        }
        if (!valid) {
            continue;
        }
        const double ux = double(corner[1][0]) - corner[0][0], uy = double(corner[1][1]) - corner[0][1],
                     uz = double(corner[1][2]) - corner[0][2];
        const double vx = double(corner[2][0]) - corner[0][0], vy = double(corner[2][1]) - corner[0][1],
                     vz = double(corner[2][2]) - corner[0][2];
        const double nx = uy * vz - uz * vy, ny = uz * vx - ux * vz, nz = ux * vy - uy * vx;
        const double size = std::sqrt(nx * nx + ny * ny + nz * nz);
        if (size <= 0.0) {
            continue;  // no area: slicers complain about such facets
        }
        put(body, static_cast<float>(nx / size));
        put(body, static_cast<float>(ny / size));
        put(body, static_cast<float>(nz / size));
        for (const auto& point : corner) {
            for (const float value : point) {
                put(body, value);
            }
        }
        body.push_back(0);  // attribute byte count
        body.push_back(0);
        ++count;
    }
    if (count == 0) {
        return false;
    }

    std::ofstream file(std::filesystem::path(std::u8string(path.begin(), path.end())),
                       std::ios::binary | std::ios::trunc);
    if (!file) {
        return false;
    }
    char header[80] = {};
    std::strncpy(header, "ctrl3CAD binary STL, millimetres", sizeof(header) - 1);
    file.write(header, sizeof(header));
    char number[4];
    std::memcpy(number, &count, 4);
    file.write(number, 4);
    file.write(body.data(), static_cast<std::streamsize>(body.size()));
    file.flush();
    return static_cast<bool>(file);
}

}  // namespace ctrl3d::geom
