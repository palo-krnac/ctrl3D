#pragma once

#include <array>
#include <cstdint>
#include <vector>

#include "ctrl3d/geom/Kernel.h"

// Software renderer for the 3D view: a depth-buffered rasterizer with a face
// id buffer for picking. It has no dependency on Qt, so it is unit tested.
// It is the temporary display path until the Filament PBR view replaces it.
namespace ctrl3d::view {

struct Vec3 {
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
};

// Orthographic camera. A model point p maps to view space v = R * p, then to
// the screen at (cx + v.x * scale, cy - v.y * scale). Larger v.z is nearer.
struct Camera {
    std::array<float, 9> rotation = {1, 0, 0, 0, 1, 0, 0, 0, 1};  // row-major 3x3
    float scale = 1.0f;  // pixels per millimetre
    float cx = 0.0f;
    float cy = 0.0f;

    Vec3 toView(const Vec3& p) const;
};

// 0xAARRGGBB colours.
struct Style {
    std::uint32_t background = 0xFFFFFFFF;
    std::uint32_t solidDark = 0xFF6E6E6E;   // faces turned away from the light
    std::uint32_t solidLight = 0xFFE4E4E4;  // faces turned to the light
    std::uint32_t selectedFace = 0xFF5B9BE6;
    std::uint32_t markedFace = 0xFF5B9BE6;  // faces of the feature chosen in the tree
    std::uint32_t edge = 0xFF151515;
    int edgeWidth = 1;  // pixels; 2 when rendering at double size for smoothing
};

struct Frame {
    int width = 0;
    int height = 0;
    std::vector<std::uint32_t> color;
    std::vector<float> depth;
    std::vector<std::int32_t> face;  // face id per pixel, -1 where empty

    void reset(int newWidth, int newHeight, std::uint32_t background);
};

// Draws the shaded faces; the face with id selectedFace (or -1) is tinted,
// and so, more lightly, are the faces listed in markedFaces.
void renderMesh(const geom::Mesh& mesh, const Camera& camera, const Style& style,
                int selectedFace, Frame& frame, const std::vector<int>& markedFaces = {});

// Draws the visible parts of the edges over an already rendered frame.
void renderEdges(const geom::Mesh& mesh, const Camera& camera, const Style& style, Frame& frame);

// The visible parts of the edges as line pieces in frame pixels, four
// numbers each (x1, y1, x2, y2), for a caller that draws its own smooth
// lines over a frame rendered without edges.
std::vector<float> visibleEdgeLines(const geom::Mesh& mesh, const Camera& camera,
                                    const Frame& frame);

// A small square of the picture, 'half' pixels to every side of (x, y), with
// only what picking reads: depth and face ids. Triangles that miss the
// square cost next to nothing, so a click on a model of millions of
// triangles need not draw all of it. Returns the camera of that square: the
// pixel (x, y) of the whole picture is (x - shiftX, y - shiftY) in it.
struct PickWindow {
    Camera camera;
    float shiftX = 0.0f;
    float shiftY = 0.0f;
};
PickWindow renderPickWindow(const geom::Mesh& mesh, const Camera& camera, float x, float y, int half,
                            Frame& frame);

// Face id under a pixel, or -1.
int pickFace(const Frame& frame, int x, int y);

// Id of the visible edge nearest to a pixel within radius pixels, or -1.
int pickEdge(const geom::Mesh& mesh, const Camera& camera, const Frame& frame, float x, float y,
             float radius);

// Plane of a face. Returns false when the face is not planar or has no
// triangles; otherwise sets a point on it and its outward unit normal.
bool facePlane(const geom::Mesh& mesh, int face, Vec3& point, Vec3& normal);

}  // namespace ctrl3d::view
