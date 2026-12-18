#pragma once

// A simulated camera's picture of an assembly: through a lens (perspective) from where the camera
// stands, every pixel's colour, its distance (a 3D camera's depth) and what it shows (the face, and
// with the assembly's parts the component) - for a vision system's view of a cell, its point cloud,
// and where a part it sees lies.

#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "ctrl3d/geom/AssemblyModel.h"
#include "ctrl3d/geom/Paint.h"

namespace ctrl3d::view {

struct CameraView {
    std::array<double, 3> eye{0, 1000, 0};
    std::array<double, 3> target{0, 0, 0};
    std::array<double, 3> up{0, 0, -1};
    double fieldOfView = 60.0;  // degrees, top to bottom
    int width = 640, height = 480;
    double nearest = 10.0, farthest = 10000.0;  // mm it sees between
};

struct CameraImage {
    int width = 0, height = 0;
    std::vector<std::uint32_t> color;  // 0xFFRRGGBB, row by row from the top
    std::vector<float> depth;          // mm along the camera's axis, 0 where nothing is seen
    std::vector<std::int32_t> part;    // the index into the assembly's parts seen there, -1 where none
    // The world point at a pixel (where something is seen).
    std::optional<std::array<double, 3>> pointAt(int x, int y) const;
    CameraView view;
};

// The picture: faces lit from beside the camera, in their own colour, their part's ('partColor',
// 0xFFRRGGBB per part, 0 none) or grey, nearer a little brighter; 'parts' (optional) tells which
// component each triangle belongs to.
CameraImage renderCamera(const geom::Mesh& mesh, const std::vector<geom::AssemblyPart>& parts, const CameraView& view,
                         const std::vector<std::uint32_t>& partColor = {});

// What the camera sees of each part: how many pixels and where they lie (the middle of the seen
// points in the world, and their extent).
struct SeenPart {
    std::size_t part = 0;  // index into the parts
    int pixels = 0;
    std::array<double, 3> centre{0, 0, 0}, low{0, 0, 0}, high{0, 0, 0};
};
std::vector<SeenPart> seenParts(const CameraImage& image, std::size_t partCount);

// Depth as a 16-bit grey picture (mm, 0 none) and the seen points as an ASCII PLY cloud (with colour).
std::vector<std::uint16_t> depthImage16(const CameraImage& image);
std::string pointCloudPly(const CameraImage& image, int step = 1);

// A painting simulation's picture: the cell (but 'leaveOut', e.g. the robots) with the painted
// parts in their film's colours, from above them unless 'view' says otherwise.
CameraView paintView(const geom::PaintResult& paint);
CameraImage paintPicture(const geom::AssemblyResult& built, const geom::PaintResult& paint, const std::vector<core::ComponentId>& painted,
                         const std::vector<core::ComponentId>& leaveOut, const std::optional<CameraView>& view = std::nullopt);

}  // namespace ctrl3d::view
