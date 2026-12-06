#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>

#include "ctrl3d/view/Raster.h"

using namespace ctrl3d;
using Catch::Approx;

namespace {

// A box mesh with face ids and edges, the same layout the stub kernel makes:
// faces 0 (z = 0), 1 (z = dz), 2 (y = 0), 3 (y = dy), 4 (x = 0), 5 (x = dx).
geom::Mesh boxMesh(float x, float y, float z) {
    geom::Mesh mesh;
    mesh.positions = {0, 0, 0, x, 0, 0, x, y, 0, 0, y, 0, 0, 0, z, x, 0, z, x, y, z, 0, y, z};
    mesh.indices = {0, 2, 1, 0, 3, 2, 4, 5, 6, 4, 6, 7, 0, 1, 5, 0, 5, 4,
                    3, 6, 2, 3, 7, 6, 0, 7, 3, 0, 4, 7, 1, 2, 6, 1, 6, 5};
    mesh.triangleFace = {0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 5};
    const int corners[12][2] = {{0, 1}, {1, 2}, {2, 3}, {3, 0}, {4, 5}, {5, 6},
                                {6, 7}, {7, 4}, {0, 4}, {1, 5}, {2, 6}, {3, 7}};
    for (const auto& edge : corners) {
        std::vector<float> line;
        for (const int corner : edge) {
            for (int k = 0; k < 3; ++k) {
                line.push_back(mesh.positions[static_cast<std::size_t>(corner) * 3 + k]);
            }
        }
        mesh.edges.push_back(line);
    }
    return mesh;
}

// Isometric camera: rotate -45 degrees about Y, then 35.264 degrees about X.
view::Camera isoCamera(int width, int height, float scale) {
    const float a = -45.0f * 3.14159265f / 180.0f;
    const float b = 35.264f * 3.14159265f / 180.0f;
    const float ca = std::cos(a), sa = std::sin(a), cb = std::cos(b), sb = std::sin(b);
    view::Camera camera;
    // R = Rx(b) * Ry(a)
    camera.rotation = {ca, 0, sa, sb * sa, cb, -sb * ca, -cb * sa, sb, cb * ca};
    camera.scale = scale;
    camera.cx = static_cast<float>(width) / 2.0f;
    camera.cy = static_cast<float>(height) / 2.0f;
    return camera;
}

struct Screen {
    float x, y, z;
};

Screen project(const view::Camera& camera, const view::Vec3& p) {
    const view::Vec3 v = camera.toView(p);
    return {camera.cx + v.x * camera.scale, camera.cy - v.y * camera.scale, v.z};
}

}  // namespace

TEST_CASE("the front view shows the near face and leaves the background empty") {
    const geom::Mesh mesh = boxMesh(100, 60, 40);
    view::Camera camera;  // identity: looking along -Z at the z = 40 face
    camera.scale = 2.0f;
    camera.cx = 50.0f;
    camera.cy = 250.0f;

    view::Style style;
    view::Frame frame;
    frame.reset(300, 300, style.background);
    view::renderMesh(mesh, camera, style, -1, frame);

    // Model point (50, 30, 40) is at screen (150, 190).
    CHECK(view::pickFace(frame, 150, 190) == 1);
    CHECK(view::pickFace(frame, 290, 10) == -1);
    CHECK(view::pickFace(frame, -5, 10) == -1);
    CHECK(frame.color[0] == style.background);
    CHECK(frame.color[190 * 300 + 150] != style.background);
    CHECK(frame.depth[190 * 300 + 150] == Approx(40.0f));
}

TEST_CASE("a selected face is tinted") {
    const geom::Mesh mesh = boxMesh(100, 60, 40);
    view::Camera camera;
    camera.scale = 2.0f;
    camera.cx = 50.0f;
    camera.cy = 250.0f;
    view::Style style;

    view::Frame plain, tinted;
    plain.reset(300, 300, style.background);
    tinted.reset(300, 300, style.background);
    view::renderMesh(mesh, camera, style, -1, plain);
    view::renderMesh(mesh, camera, style, 1, tinted);
    CHECK(plain.color[190 * 300 + 150] != tinted.color[190 * 300 + 150]);
}

TEST_CASE("face planes point outward") {
    const geom::Mesh mesh = boxMesh(100, 60, 40);
    view::Vec3 point, normal;

    REQUIRE(view::facePlane(mesh, 1, point, normal));
    CHECK(normal.z == Approx(1.0f));
    CHECK(point.z == Approx(40.0f));

    REQUIRE(view::facePlane(mesh, 0, point, normal));
    CHECK(normal.z == Approx(-1.0f));

    REQUIRE(view::facePlane(mesh, 5, point, normal));
    CHECK(normal.x == Approx(1.0f));
    CHECK(point.x == Approx(100.0f));

    REQUIRE(view::facePlane(mesh, 2, point, normal));
    CHECK(normal.y == Approx(-1.0f));

    CHECK_FALSE(view::facePlane(mesh, 99, point, normal));
}

TEST_CASE("visible edges can be picked and hidden edges cannot") {
    const geom::Mesh mesh = boxMesh(100, 60, 40);
    const view::Camera camera = isoCamera(400, 400, 2.0f);
    view::Style style;
    view::Frame frame;
    frame.reset(400, 400, style.background);
    view::renderMesh(mesh, camera, style, -1, frame);
    view::renderEdges(mesh, camera, style, frame);

    // The edge whose midpoint is nearest to the viewer is visible; the one
    // whose midpoint is farthest sits behind the body.
    int nearest = -1, farthest = -1;
    float nearZ = -1e9f, farZ = 1e9f;
    for (int e = 0; e < 12; ++e) {
        const auto& line = mesh.edges[static_cast<std::size_t>(e)];
        const view::Vec3 mid = {(line[0] + line[3]) / 2, (line[1] + line[4]) / 2,
                                (line[2] + line[5]) / 2};
        const float z = camera.toView(mid).z;
        if (z > nearZ) { nearZ = z; nearest = e; }
        if (z < farZ) { farZ = z; farthest = e; }
    }
    const auto midpoint = [&](int e) {
        const auto& line = mesh.edges[static_cast<std::size_t>(e)];
        return project(camera, {(line[0] + line[3]) / 2, (line[1] + line[4]) / 2,
                                (line[2] + line[5]) / 2});
    };

    const Screen nearPoint = midpoint(nearest);
    CHECK(view::pickEdge(mesh, camera, frame, nearPoint.x, nearPoint.y, 6.0f) == nearest);

    const Screen farPoint = midpoint(farthest);
    CHECK(view::pickEdge(mesh, camera, frame, farPoint.x, farPoint.y, 3.0f) != farthest);

    // Far from the model nothing is picked.
    CHECK(view::pickEdge(mesh, camera, frame, 5.0f, 5.0f, 6.0f) == -1);

    // The visible edge was drawn into the picture.
    const std::size_t index = static_cast<std::size_t>(std::floor(nearPoint.y)) * 400 +
                              static_cast<std::size_t>(std::floor(nearPoint.x));
    CHECK(frame.color[index] == style.edge);
}

TEST_CASE("a face with its own colour is drawn in that colour") {
    geom::Mesh mesh = boxMesh(100, 60, 40);
    mesh.faceColor = {0, 0xFFFF0000};  // face 1 (z = 40) is red, the rest default
    view::Camera camera;
    camera.scale = 2.0f;
    camera.cx = 50.0f;
    camera.cy = 250.0f;
    view::Style style;
    view::Frame frame;
    frame.reset(300, 300, style.background);
    view::renderMesh(mesh, camera, style, -1, frame);

    const std::uint32_t pixel = frame.color[190 * 300 + 150];
    const int red = (pixel >> 16) & 0xFF, green = (pixel >> 8) & 0xFF, blue = pixel & 0xFF;
    CHECK(red > 100);
    CHECK(green == 0);
    CHECK(blue == 0);
}

TEST_CASE("visible edge lines cover the front edges and marked faces are tinted") {
    const geom::Mesh mesh = boxMesh(100, 60, 40);
    const view::Camera camera = isoCamera(400, 400, 2.0f);
    view::Style style;
    view::Frame plain, marked;
    plain.reset(400, 400, style.background);
    marked.reset(400, 400, style.background);
    view::renderMesh(mesh, camera, style, -1, plain);
    view::renderMesh(mesh, camera, style, -1, marked, {1});

    // Marking a face changes its pixels and nothing else.
    std::size_t changed = 0;
    for (std::size_t i = 0; i < plain.color.size(); ++i) {
        if (plain.color[i] != marked.color[i]) {
            ++changed;
            REQUIRE(plain.face[i] == 1);
        }
    }
    bool faceOneVisible = false;
    for (const std::int32_t face : plain.face) {
        faceOneVisible = faceOneVisible || face == 1;
    }
    CHECK((changed > 0) == faceOneVisible);

    const std::vector<float> lines = view::visibleEdgeLines(mesh, camera, plain);
    REQUIRE(lines.size() % 4 == 0);
    double visibleLength = 0.0, fullLength = 0.0;
    for (std::size_t i = 0; i + 3 < lines.size(); i += 4) {
        visibleLength += std::hypot(lines[i + 2] - lines[i], lines[i + 3] - lines[i + 1]);
    }
    for (const auto& line : mesh.edges) {
        const view::Vec3 a = camera.toView({line[0], line[1], line[2]});
        const view::Vec3 b = camera.toView({line[3], line[4], line[5]});
        fullLength += std::hypot((b.x - a.x) * camera.scale, (b.y - a.y) * camera.scale);
    }
    // Nine of a box's twelve edges are seen from a corner; three are hidden.
    CHECK(visibleLength > fullLength * 0.6);
    CHECK(visibleLength < fullLength * 0.9);
}

TEST_CASE("a pick window round the cursor answers as the whole picture does") {
    const geom::Mesh mesh = boxMesh(100, 60, 40);
    const view::Camera camera = isoCamera(400, 400, 2.0f);
    view::Style style;
    view::Frame whole;
    whole.reset(400, 400, style.background);
    view::renderMesh(mesh, camera, style, -1, whole);

    view::Frame square;
    for (int y = 7; y < 400; y += 23) {
        for (int x = 5; x < 400; x += 19) {
            const float fx = static_cast<float>(x) + 0.3f, fy = static_cast<float>(y) + 0.6f;
            const view::PickWindow window = view::renderPickWindow(mesh, camera, fx, fy, 17, square);
            REQUIRE(square.width == 35);
            const float wx = fx - window.shiftX, wy = fy - window.shiftY;
            CHECK(view::pickFace(square, static_cast<int>(wx), static_cast<int>(wy)) == view::pickFace(whole, x, y));
            CHECK(view::pickEdge(mesh, window.camera, square, wx, wy, 6.0f) ==
                  view::pickEdge(mesh, camera, whole, fx, fy, 6.0f));
        }
    }
}

// Many copies of the box side by side: the threads of the pick window must
// agree with one thread, and a click must not take long.
TEST_CASE("a pick window on a large mesh finds the face in front", "[raster]") {
    const geom::Mesh box = boxMesh(10, 10, 10);
    geom::Mesh mesh;
    const int copies = 30000;  // 360 000 triangles, enough to start the threads
    const std::uint32_t corners = static_cast<std::uint32_t>(box.positions.size() / 3);
    for (int i = 0; i < copies; ++i) {
        const float dx = static_cast<float>(i % 200) * 12.0f, dy = static_cast<float>(i / 200) * 12.0f;
        for (std::size_t p = 0; p + 2 < box.positions.size(); p += 3) {
            mesh.positions.insert(mesh.positions.end(), {box.positions[p] + dx, box.positions[p + 1] + dy, box.positions[p + 2]});
        }
        for (const std::uint32_t index : box.indices) {
            mesh.indices.push_back(index + corners * static_cast<std::uint32_t>(i));
        }
        for (const std::uint32_t face : box.triangleFace) {
            mesh.triangleFace.push_back(face + 6u * static_cast<std::uint32_t>(i));
        }
    }
    view::Camera camera;  // looks along -Z: the top faces (z = 10) are in front
    camera.scale = 1.0f;
    camera.cx = 0.0f;
    camera.cy = 2000.0f;
    view::Frame square;
    // The middle of box number 4321.
    const int chosen = 4321;
    const float x = static_cast<float>(chosen % 200) * 12.0f + 5.0f;
    const float y = camera.cy - (static_cast<float>(chosen / 200) * 12.0f + 5.0f);
    const view::PickWindow window = view::renderPickWindow(mesh, camera, x, y, 17, square);
    const int face = view::pickFace(square, static_cast<int>(x - window.shiftX), static_cast<int>(y - window.shiftY));
    REQUIRE(face >= 0);
    CHECK(face / 6 == chosen);
    view::Vec3 point, normal;
    REQUIRE(view::facePlane(mesh, face, point, normal));
    CHECK(point.z == Approx(10.0f));
}
