#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <vector>

#include "ctrl3d/geom/Measure.h"
#include "ctrl3d/geom/Stl.h"

using namespace ctrl3d::geom;
using Catch::Approx;

namespace {

// A box 40 x 30 x 20 with a corner on the origin. Faces: 0 bottom (z = 0),
// 1 top (z = 20), 2 front (y = 0), 3 back (y = 30), 4 left (x = 0),
// 5 right (x = 40). Edges 0-3 run round the bottom, 4-7 round the top,
// 8-11 are the uprights. Edge 12 is a circle of radius 5 on the top, about
// (20, 15, 20), and edge 13 a quarter of a circle of radius 8 about (0, 0, 20).
Mesh box() {
    Mesh mesh;
    const float x = 40, y = 30, z = 20;
    mesh.positions = {0, 0, 0, x, 0, 0, x, y, 0, 0, y, 0, 0, 0, z, x, 0, z, x, y, z, 0, y, z};
    const auto quad = [&](std::uint32_t a, std::uint32_t b, std::uint32_t c, std::uint32_t d,
                          std::uint32_t face) {
        for (const std::uint32_t i : {a, b, c, a, c, d}) {
            mesh.indices.push_back(i);
        }
        mesh.triangleFace.push_back(face);
        mesh.triangleFace.push_back(face);
    };
    quad(0, 3, 2, 1, 0);  // bottom, looking down
    quad(4, 5, 6, 7, 1);  // top
    quad(0, 1, 5, 4, 2);  // front
    quad(3, 7, 6, 2, 3);  // back
    quad(0, 4, 7, 3, 4);  // left
    quad(1, 2, 6, 5, 5);  // right
    const auto line = [&](int a, int b) {
        std::vector<float> points;
        for (const int v : {a, b}) {
            for (int k = 0; k < 3; ++k) {
                points.push_back(mesh.positions[static_cast<std::size_t>(v * 3 + k)]);
            }
        }
        mesh.edges.push_back(points);
    };
    line(0, 1); line(1, 2); line(2, 3); line(3, 0);
    line(4, 5); line(5, 6); line(6, 7); line(7, 4);
    line(0, 4); line(1, 5); line(2, 6); line(3, 7);
    const auto arc = [&](float cx, float cy, float radius, double sweep) {
        std::vector<float> points;
        const int steps = 48;
        for (int i = 0; i <= steps; ++i) {
            const double angle = sweep * i / steps;
            points.push_back(cx + radius * static_cast<float>(std::cos(angle)));
            points.push_back(cy + radius * static_cast<float>(std::sin(angle)));
            points.push_back(z);
        }
        mesh.edges.push_back(points);
    };
    arc(20, 15, 5, 2.0 * 3.14159265358979);
    arc(0, 0, 8, 3.14159265358979 / 2.0);
    return mesh;
}

MeasureTarget vertex(double x, double y, double z) {
    return {MeasureTarget::Kind::Vertex, -1, {x, y, z}};
}
MeasureTarget edge(int index) { return {MeasureTarget::Kind::Edge, index, {0, 0, 0}}; }
MeasureTarget face(int index) { return {MeasureTarget::Kind::Face, index, {0, 0, 0}}; }

}  // namespace

TEST_CASE("one edge or face reads its length, diameter, radius or area") {
    const Mesh mesh = box();
    const auto length = measureOne(mesh, edge(0));
    REQUIRE(length);
    CHECK(length->kind == Reading::Kind::Length);
    CHECK(length->value == Approx(40.0));
    CHECK_FALSE(length->approximate);

    const auto diameter = measureOne(mesh, edge(12));
    REQUIRE(diameter);
    CHECK(diameter->kind == Reading::Kind::Diameter);
    CHECK(diameter->value == Approx(10.0).epsilon(1e-4));
    CHECK(diameter->along == Approx(10.0 * 3.14159265358979).epsilon(1e-4));

    const auto radius = measureOne(mesh, edge(13));
    REQUIRE(radius);
    CHECK(radius->kind == Reading::Kind::Radius);
    CHECK(radius->value == Approx(8.0).epsilon(1e-4));
    CHECK(radius->along == Approx(4.0 * 3.14159265358979).epsilon(1e-4));
    CHECK(radius->from[0] == Approx(0.0).margin(1e-3));

    const auto area = measureOne(mesh, face(1));
    REQUIRE(area);
    CHECK(area->kind == Reading::Kind::Area);
    CHECK(area->value == Approx(1200.0));
    // The top carries round edges, so its facets may not reach its true
    // outline; the bottom has straight edges only and is exact.
    CHECK(area->approximate);
    const auto bottom = measureOne(mesh, face(0));
    REQUIRE(bottom);
    CHECK(bottom->value == Approx(1200.0));
    CHECK_FALSE(bottom->approximate);

    CHECK_FALSE(measureOne(mesh, vertex(0, 0, 0)));
    CHECK_FALSE(measureOne(mesh, edge(99)));
}

TEST_CASE("two things read the distance between them") {
    const Mesh mesh = box();

    const auto corners = measureBetween(mesh, vertex(0, 0, 0), vertex(40, 30, 0));
    REQUIRE(corners);
    CHECK(corners->value == Approx(50.0));

    // Parallel edges: square across, whichever was clicked first.
    const auto edges = measureBetween(mesh, edge(0), edge(2));
    REQUIRE(edges);
    CHECK(edges->kind == Reading::Kind::Distance);
    CHECK(edges->value == Approx(30.0));
    const auto diagonal = measureBetween(mesh, edge(0), edge(6));
    REQUIRE(diagonal);
    CHECK(diagonal->value == Approx(std::hypot(30.0, 20.0)));

    // Opposite faces: the thickness.
    const auto faces = measureBetween(mesh, face(0), face(1));
    REQUIRE(faces);
    CHECK(faces->value == Approx(20.0));
    CHECK(faces->to[2] == Approx(20.0));

    // A hole is measured from its centre.
    const auto holeToEdge = measureBetween(mesh, edge(12), edge(7));
    REQUIRE(holeToEdge);
    CHECK(holeToEdge->value == Approx(20.0).epsilon(1e-4));
    const auto holeToFace = measureBetween(mesh, face(5), edge(12));
    REQUIRE(holeToFace);
    CHECK(holeToFace->value == Approx(20.0).epsilon(1e-4));
    const auto holeToCorner = measureBetween(mesh, vertex(0, 0, 20), edge(12));
    REQUIRE(holeToCorner);
    CHECK(holeToCorner->value == Approx(25.0).epsilon(1e-4));

    const auto cornerToFace = measureBetween(mesh, vertex(0, 0, 0), face(5));
    REQUIRE(cornerToFace);
    CHECK(cornerToFace->value == Approx(40.0));
    CHECK(cornerToFace->to[0] == Approx(40.0));

    CHECK_FALSE(measureBetween(mesh, edge(0), edge(0)));
}

TEST_CASE("faces and edges that are not parallel read their angle") {
    const Mesh mesh = box();
    const auto faces = measureBetween(mesh, face(1), face(2));
    REQUIRE(faces);
    CHECK(faces->kind == Reading::Kind::Angle);
    CHECK(faces->value == Approx(90.0));
    const auto edges = measureBetween(mesh, edge(0), edge(1));
    REQUIRE(edges);
    CHECK(edges->kind == Reading::Kind::Angle);
    CHECK(edges->value == Approx(90.0));
}

TEST_CASE("a mesh is written as a binary STL that encloses its volume") {
    const Mesh mesh = box();
    const std::filesystem::path path = std::filesystem::temp_directory_path() / "ctrl3d_test_box.stl";
    REQUIRE(writeStl(mesh, path.string()));

    std::ifstream file(path, std::ios::binary);
    const std::vector<char> bytes((std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>());
    file.close();
    std::filesystem::remove(path);

    REQUIRE(bytes.size() == 84 + 12 * 50);
    std::uint32_t count = 0;
    std::memcpy(&count, bytes.data() + 80, 4);
    CHECK(count == 12);

    // Signed volume from the facets, and every normal pointing out of the box.
    double volume = 0.0;
    for (std::uint32_t t = 0; t < count; ++t) {
        float numbers[12];
        std::memcpy(numbers, bytes.data() + 84 + t * 50, sizeof(numbers));
        const float* n = numbers;
        const float* a = numbers + 3;
        const float* b = numbers + 6;
        const float* c = numbers + 9;
        volume += (a[0] * (b[1] * c[2] - b[2] * c[1]) - a[1] * (b[0] * c[2] - b[2] * c[0]) +
                   a[2] * (b[0] * c[1] - b[1] * c[0])) / 6.0;
        CHECK(std::hypot(n[0], n[1], n[2]) == Approx(1.0));
        const double outward = n[0] * (a[0] - 20.0) + n[1] * (a[1] - 15.0) + n[2] * (a[2] - 10.0);
        CHECK(outward > 0.0);
    }
    CHECK(volume == Approx(40.0 * 30.0 * 20.0));

    CHECK_FALSE(writeStl(Mesh{}, path.string()));
}
