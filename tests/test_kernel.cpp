#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <array>
#include <cstdint>
#include <filesystem>
#include <map>
#include <string>

#include <cmath>

#include "ctrl3d/geom/Kernel.h"
#include "ctrl3d/geom/Measure.h"
#include "ctrl3d/geom/Model.h"

using namespace ctrl3d::geom;

TEST_CASE("the kernel makes and tessellates a box") {
    const auto kernel = createKernel();
    REQUIRE(kernel != nullptr);
    CHECK_FALSE(kernel->name().empty());

    const Shape box = kernel->makeBox(100.0, 60.0, 40.0);
    REQUIRE_FALSE(box.isNull());

    const Mesh mesh = kernel->tessellate(box);
    CHECK(mesh.indices.size() % 3 == 0);
    CHECK(mesh.triangleCount() >= 12);
    CHECK(mesh.positions.size() % 3 == 0);

    for (const std::uint32_t index : mesh.indices) {
        REQUIRE(index < mesh.positions.size() / 3);
    }
}

TEST_CASE("a box with a zero side is rejected") {
    const auto kernel = createKernel();
    CHECK(kernel->makeBox(0.0, 10.0, 10.0).isNull());
    CHECK(kernel->tessellate(Shape{}).empty());
}

TEST_CASE("a shape survives a trip through a B-rep file") {
    const auto kernel = ctrl3d::geom::createKernel();
    if (!kernel->isExact()) {
        return;  // the stub kernel has no B-rep
    }
    const ctrl3d::geom::Shape box = kernel->makeBox(30, 20, 10);
    const std::string path =
        (std::filesystem::temp_directory_path() / "ctrl3d_box_test.brep").generic_string();
    REQUIRE(kernel->exportBrep(box, path));
    const ctrl3d::geom::Shape read = kernel->importBrep(path);
    REQUIRE_FALSE(read.isNull());
    CHECK(kernel->volume(read) == Catch::Approx(6000.0));
    CHECK_FALSE(kernel->tessellate(read).indices.empty());
    CHECK(kernel->importBrep(path + ".missing").isNull());
    std::error_code ignored;
    std::filesystem::remove(path, ignored);
}

TEST_CASE("edges and faces of a mesh can be measured") {
    // The stub box: 40 x 30 x 20, faces and edges in a known order.
    const auto kernel = ctrl3d::geom::createKernel();
    if (kernel->isExact()) {
        return;  // the order of faces and edges is the stub's
    }
    const ctrl3d::geom::Mesh mesh = kernel->tessellate(kernel->makeBox(40, 30, 20));
    using ctrl3d::geom::measure;

    const auto bottom = measure(mesh, 0, {});
    CHECK(bottom.hasFace);
    CHECK(bottom.faceArea == Catch::Approx(1200.0));
    CHECK_FALSE(bottom.distance);

    const auto edge = measure(mesh, -1, {0});  // along X at the bottom
    CHECK(edge.edges == 1);
    CHECK(edge.edgeLength == Catch::Approx(40.0));
    CHECK_FALSE(edge.distance);

    // Edge 0 runs along X at y = 0, z = 0; edge 6 along X at y = 30, z = 20.
    const auto across = measure(mesh, -1, {0, 6});
    CHECK(across.edgeLength == Catch::Approx(80.0));
    REQUIRE(across.distance);
    CHECK(*across.distance == Catch::Approx(std::hypot(30.0, 20.0)));
    // Edges that share a corner are no distance apart.
    REQUIRE(measure(mesh, -1, {0, 1}).distance);
    CHECK(*measure(mesh, -1, {0, 1}).distance == Catch::Approx(0.0).margin(1e-9));

    // A top edge is 20 mm above the bottom face.
    const auto above = measure(mesh, 0, {4});
    REQUIRE(above.distance);
    CHECK(*above.distance == Catch::Approx(20.0));
    // Nothing selected, or something that does not exist.
    CHECK(measure(mesh, -1, {}).edges == 0);
    CHECK(measure(mesh, 99, {99}).edges == 0);
    CHECK_FALSE(measure(mesh, 99, {99}).hasFace);
}

TEST_CASE("an outline wound round an axis makes a thread") {
    const auto kernel = ctrl3d::geom::createKernel();
    // A triangle 1 high and 1 wide, 4 from the axis, wound five times at pitch 2.
    const std::vector<ctrl3d::core::Point2> tooth = {{4.0, -0.5}, {5.0, 0.0}, {4.0, 0.5}};
    const Shape ridge = kernel->helix(tooth, {0, 0, 0}, {0, 0, 1}, {1, 0, 0}, 2.0, 0.0, 10.0);
    if (!kernel->isExact()) {
        CHECK(ridge.isNull());
        return;
    }
    REQUIRE_FALSE(ridge.isNull());
    // Area of the triangle times the way its centroid travels (Pappus, along the helix).
    const double pi = std::acos(-1.0);
    const double way = 5.0 * std::hypot(2.0 * pi * (4.0 + 1.0 / 3.0), 2.0);
    // The outline stands in the axial plane, so its cross-section square to the path is a little smaller.
    const double lean = 2.0 * pi * (4.0 + 1.0 / 3.0) / std::hypot(2.0 * pi * (4.0 + 1.0 / 3.0), 2.0);
    CHECK(kernel->volume(ridge) == Catch::Approx(0.5 * way * lean).epsilon(0.01));
}

// A build that is given the cache of the one before builds only from the
// first feature that differs, and gives what a build from nothing gives.
TEST_CASE("a build with a cache gives the same body as a build from nothing") {
    using namespace ctrl3d;
    const auto kernel = geom::createKernel();
    if (!kernel->isExact()) {
        return;
    }
    core::Document doc;
    const auto rectangle = [](double x, double y, double w, double h, double offset) {
        core::Feature sketch;
        sketch.type = core::FeatureType::Sketch;
        sketch.sketch = core::Sketch{};
        sketch.sketch->offset = offset;
        sketch.sketch->lines = {{{x, y}, {x + w, y}}, {{x + w, y}, {x + w, y + h}}, {{x + w, y + h}, {x, y + h}}, {{x, y + h}, {x, y}}};
        return sketch;
    };
    const core::FeatureId plate = doc.addFeature(rectangle(0, 0, 100, 60, 0));
    doc.addFeature(core::FeatureType::Extrude, "", {{"sketch", static_cast<double>(plate)}, {"depth", 20.0}});
    std::vector<core::FeatureId> cuts;
    for (int i = 0; i < 4; ++i) {
        const core::FeatureId pocket = doc.addFeature(rectangle(10.0 + 22.0 * i, 10, 12, 40, 20));
        cuts.push_back(doc.addFeature(core::FeatureType::Cut, "", {{"sketch", static_cast<double>(pocket)}, {"depth", 5.0}}));
    }
    geom::BuildCache cache;
    const auto same = [&](const core::Document& document, core::FeatureId stopBefore = 0) {
        const geom::BuildResult fresh = geom::buildModel(*kernel, document, stopBefore);
        const geom::BuildResult cached = geom::buildModel(*kernel, document, stopBefore, &cache);
        REQUIRE(fresh.errors == cached.errors);
        REQUIRE(fresh.shape.isNull() == cached.shape.isNull());
        if (!fresh.shape.isNull()) {
            CHECK(kernel->volume(cached.shape) == Catch::Approx(kernel->volume(fresh.shape)).epsilon(1e-9));
        }
        return fresh.shape.isNull() ? 0.0 : kernel->volume(fresh.shape);
    };
    const double whole = 100.0 * 60.0 * 20.0, pocket = 12.0 * 40.0 * 5.0;
    CHECK(same(doc) == Catch::Approx(whole - 4 * pocket));
    CHECK(same(doc) == Catch::Approx(whole - 4 * pocket));  // nothing changed: all from the cache

    // Unchanged, the body is the very one the build before made: nothing was built again.
    const geom::BuildResult first = geom::buildModel(*kernel, doc, 0, &cache);
    const geom::BuildResult second = geom::buildModel(*kernel, doc, 0, &cache);
    CHECK(first.shape.impl() == second.shape.impl());

    doc.setParams(cuts[3], {{"sketch", doc.find(cuts[3])->params.at("sketch")}, {"depth", 10.0}});
    CHECK(same(doc) == Catch::Approx(whole - 5 * pocket));  // the last feature
    doc.setParams(cuts[0], {{"sketch", doc.find(cuts[0])->params.at("sketch")}, {"depth", 10.0}});
    CHECK(same(doc) == Catch::Approx(whole - 6 * pocket));  // an early one
    doc.setSuppressed(cuts[1], true);
    CHECK(same(doc) == Catch::Approx(whole - 5 * pocket));  // one in the middle switched off
    CHECK(same(doc, cuts[2]) == Catch::Approx(whole - 2 * pocket));  // the body a feature was made on
    CHECK(same(doc) == Catch::Approx(whole - 5 * pocket));
    doc.setSuppressed(cuts[1], false);
    doc.removeFeature(cuts[3]);
    CHECK(same(doc) == Catch::Approx(whole - 4 * pocket));  // one fewer at the end
    const core::FeatureId more = doc.addFeature(rectangle(10, 52, 80, 4, 20));
    doc.addFeature(core::FeatureType::Cut, "", {{"sketch", static_cast<double>(more)}, {"depth", 5.0}});
    CHECK(same(doc) == Catch::Approx(whole - 4 * pocket - 80.0 * 4.0 * 5.0));  // one more

    // A different document altogether shares nothing and is simply built.
    core::Document other;
    const core::FeatureId block = other.addFeature(rectangle(0, 0, 10, 10, 0));
    other.addFeature(core::FeatureType::Extrude, "", {{"sketch", static_cast<double>(block)}, {"depth", 10.0}});
    CHECK(same(other) == Catch::Approx(1000.0));
    CHECK(same(doc) == Catch::Approx(whole - 4 * pocket - 80.0 * 4.0 * 5.0));
}

TEST_CASE("the colour of a face goes with the face when the faces are renumbered") {
    using ctrl3d::geom::FaceColorTrack;
    using ctrl3d::geom::Mesh;
    // Three flat faces, each a square of two triangles: two in the plane z = 0, apart; one in x = 0.
    const auto meshOf = [](const std::array<std::uint32_t, 3>& ids) {
        Mesh mesh;
        const auto square = [&](std::uint32_t id, const std::array<float, 3>& o, const std::array<float, 3>& u, const std::array<float, 3>& v) {
            const std::uint32_t base = static_cast<std::uint32_t>(mesh.positions.size() / 3);
            for (const auto& corner : {std::array<float, 2>{0, 0}, std::array<float, 2>{1, 0}, std::array<float, 2>{1, 1}, std::array<float, 2>{0, 1}}) {
                for (std::size_t k = 0; k < 3; ++k) {
                    mesh.positions.push_back(o[k] + u[k] * corner[0] + v[k] * corner[1]);
                }
            }
            for (const std::uint32_t i : {0u, 1u, 2u, 0u, 2u, 3u}) {
                mesh.indices.push_back(base + i);
            }
            mesh.triangleFace.push_back(id);
            mesh.triangleFace.push_back(id);
        };
        square(ids[0], {0, 0, 0}, {1, 0, 0}, {0, 1, 0});
        square(ids[1], {5, 0, 0}, {1, 0, 0}, {0, 1, 0});
        square(ids[2], {0, 0, 0}, {0, 1, 0}, {0, 0, 1});
        return mesh;
    };
    FaceColorTrack track;
    std::map<int, std::uint32_t> colours = {{0, 0xFFFF0000}, {2, 0xFF00FF00}};
    // Seen for the first time: they are where their numbers say.
    CHECK(!ctrl3d::geom::followFaceColors(meshOf({0, 1, 2}), track, colours));
    // The same faces numbered another way round: the colours go with the faces.
    CHECK(ctrl3d::geom::followFaceColors(meshOf({2, 0, 1}), track, colours));
    REQUIRE(colours.size() == 2);
    CHECK(colours.at(2) == 0xFFFF0000);
    CHECK(colours.at(1) == 0xFF00FF00);
    // Nothing moved: nothing changes.
    CHECK(!ctrl3d::geom::followFaceColors(meshOf({2, 0, 1}), track, colours));
    // A colour set since is taken as it is, even though the faces were renumbered with it.
    colours[0] = 0xFF0000FF;
    CHECK(!ctrl3d::geom::followFaceColors(meshOf({0, 1, 2}), track, colours));
    CHECK(colours.at(0) == 0xFF0000FF);
}
