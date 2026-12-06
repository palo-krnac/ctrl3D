#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <cstdint>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "ctrl3d/core/Document.h"
#include "ctrl3d/core/History.h"
#include "ctrl3d/geom/Measure.h"
#include "ctrl3d/geom/Model.h"
#include "ctrl3d/geom/SketchFollow.h"

using namespace ctrl3d::core;
using namespace ctrl3d::geom;
using Catch::Approx;

namespace {

// A box x by y by z with a corner on the origin. Face 0 is the bottom, face 1
// the top (z = height), looking up. Edges 0-3 run round the top: 0 along the
// front (y = 0) from x = 0, 1 up the right side (x = width), 2 back along
// the far side, 3 down the left side. Edge 4 is a full circle on the top
// about (cx, 15).
Mesh box(float x, float y, float z, float cx) {
    Mesh mesh;
    mesh.positions = {0, 0, 0, x, 0, 0, x, y, 0, 0, y, 0, 0, 0, z, x, 0, z, x, y, z, 0, y, z};
    const auto quad = [&](std::uint32_t a, std::uint32_t b, std::uint32_t c, std::uint32_t d,
                          std::uint32_t face) {
        for (const std::uint32_t i : {a, b, c, a, c, d}) {
            mesh.indices.push_back(i);
        }
        mesh.triangleFace.push_back(face);
        mesh.triangleFace.push_back(face);
    };
    quad(0, 3, 2, 1, 0);
    quad(4, 5, 6, 7, 1);
    const auto line = [&](int a, int b) {
        std::vector<float> points;
        for (const int v : {a, b}) {
            for (int k = 0; k < 3; ++k) {
                points.push_back(mesh.positions[static_cast<std::size_t>(v * 3 + k)]);
            }
        }
        mesh.edges.push_back(points);
    };
    line(4, 5); line(5, 6); line(6, 7); line(7, 4);
    std::vector<float> circle;
    for (int i = 0; i <= 32; ++i) {
        const double angle = 2.0 * 3.14159265358979 * i / 32;
        circle.push_back(cx + 4.0f * static_cast<float>(std::cos(angle)));
        circle.push_back(15.0f + 4.0f * static_cast<float>(std::sin(angle)));
        circle.push_back(z);
    }
    mesh.edges.push_back(circle);
    return mesh;
}

// A sketch on the top of the 40 x 30 x 20 box: a circle 12 from the right
// edge and 10 up from the front left corner.
Sketch onTop() {
    Sketch sketch;
    sketch.plane = SketchPlane::Front;
    sketch.offset = 20.0;
    sketch.supportFace = 1;
    sketch.circles.push_back({{28, 10}, 3});
    SketchConstraint fromEdge;
    fromEdge.type = ConstraintType::EdgeDistance;
    fromEdge.a = {PointKind::CircleCenter, 0, {}, {}};
    fromEdge.b = {PointKind::Fixed, -1, {40, 0}, {ModelRef::Part::Edge, 1}};
    fromEdge.axis = {0, 30};
    fromEdge.value = 12.0;
    sketch.constraints.push_back(fromEdge);
    SketchConstraint up;
    up.type = ConstraintType::DistanceY;
    up.a = {PointKind::Fixed, -1, {0, 0}, {ModelRef::Part::Start, 0}};
    up.b = {PointKind::CircleCenter, 0, {}, {}};
    up.value = 10.0;
    sketch.constraints.push_back(up);
    return sketch;
}

}  // namespace

TEST_CASE("a sketch that is where the body is stays untouched") {
    Sketch sketch = onTop();
    CHECK(followsModel(sketch));
    CHECK_FALSE(followModel(box(40, 30, 20, 20), sketch));
    CHECK(sketch.offset == 20.0);
    CHECK(sketch.circles[0].center.x == 28.0);
    CHECK_FALSE(followsModel(Sketch{}));
}

TEST_CASE("a sketch on a face rises with the face and keeps its dimensions from the edges") {
    Sketch sketch = onTop();
    std::string error;
    REQUIRE(followModel(box(50, 30, 35, 20), sketch, &error));
    CHECK(error.empty());
    CHECK(sketch.offset == Approx(35.0));
    // Still 12 from the right edge, which is now at x = 50.
    CHECK(sketch.constraints[0].b.at.x == Approx(50.0));
    CHECK(sketch.circles[0].center.x == Approx(38.0));
    CHECK(sketch.circles[0].center.y == Approx(10.0));
    CHECK(sketch.circles[0].radius == Approx(3.0));
    // And nothing more to do the second time.
    CHECK_FALSE(followModel(box(50, 30, 35, 20), sketch));
}

TEST_CASE("a point taken from the centre of a round edge follows the hole") {
    Sketch sketch;
    sketch.offset = 20.0;
    sketch.supportFace = 1;
    sketch.circles.push_back({{20, 15}, 6});
    SketchConstraint concentric;
    concentric.type = ConstraintType::Coincident;
    concentric.a = {PointKind::Fixed, -1, {20, 15}, {ModelRef::Part::Centre, 4}};
    concentric.b = {PointKind::CircleCenter, 0, {}, {}};
    sketch.constraints.push_back(concentric);
    REQUIRE(followModel(box(40, 30, 20, 26), sketch));
    CHECK(sketch.circles[0].center.x == Approx(26.0).margin(1e-3));
    CHECK(sketch.circles[0].center.y == Approx(15.0).margin(1e-3));
}

TEST_CASE("ties that cannot be followed are left alone") {
    // The face is gone, the edge is gone: nothing moves.
    Sketch lost = onTop();
    lost.supportFace = 7;
    lost.constraints[0].b.model.edge = 99;
    lost.constraints[1].a.model.edge = 99;
    CHECK_FALSE(followModel(box(50, 30, 35, 20), lost));
    CHECK(lost.offset == 20.0);

    // The face now looks the other way (face 0 is the bottom): not followed.
    Sketch turned = onTop();
    turned.supportFace = 0;
    turned.constraints.clear();
    CHECK_FALSE(followModel(box(40, 30, 35, 20), turned));
    CHECK(turned.offset == 20.0);

    const auto top = facePlane(box(40, 30, 20, 20), 1);
    REQUIRE(top);
    CHECK(top->normal[2] == Approx(1.0));
    CHECK(top->point[2] == Approx(20.0));
    CHECK_FALSE(facePlane(box(40, 30, 20, 20), 9));
}

TEST_CASE("the model builder moves a sketch with the face it was drawn on") {
    const auto kernel = createKernel();
    if (!kernel->isExact()) {
        return;  // needs real faces
    }
    Document doc;
    Feature base;
    base.type = FeatureType::Sketch;
    base.sketch = Sketch{};
    base.sketch->lines = {{{0, 0}, {100, 0}}, {{100, 0}, {100, 60}}, {{100, 60}, {0, 60}}, {{0, 60}, {0, 0}}};
    const FeatureId baseId = doc.addFeature(base);
    Feature extrude;
    extrude.type = FeatureType::Extrude;
    extrude.sketches = {baseId};
    extrude.params = {{kParamDepth, 20.0}};
    const FeatureId extrudeId = doc.addFeature(extrude);

    // The top face of the block, as the program finds it when it is clicked.
    BuildResult built = buildModel(*kernel, doc);
    REQUIRE(built.errors.empty());
    const Mesh mesh = kernel->tessellate(built.shape);
    int topFace = -1;
    for (std::uint32_t face : mesh.triangleFace) {
        const auto plane = facePlane(mesh, static_cast<int>(face));
        if (plane && plane->normal[2] > 0.99) {
            topFace = static_cast<int>(face);
        }
    }
    REQUIRE(topFace >= 0);

    Feature pocket;
    pocket.type = FeatureType::Sketch;
    pocket.sketch = Sketch{};
    pocket.sketch->offset = 20.0;
    pocket.sketch->supportFace = topFace;
    pocket.sketch->circles.push_back({{50, 30}, 10});
    const FeatureId pocketId = doc.addFeature(pocket);
    Feature cut;
    cut.type = FeatureType::Cut;
    cut.sketches = {pocketId};
    cut.params = {{kParamDepth, 5.0}};
    doc.addFeature(cut);

    const double hole = 3.14159265358979 * 100.0 * 5.0;
    built = buildModel(*kernel, doc);
    REQUIRE(built.errors.empty());
    CHECK(built.sketches.empty());  // nothing has moved yet
    CHECK(kernel->volume(built.shape) == Approx(100.0 * 60.0 * 20.0 - hole).epsilon(1e-6));

    // The block grows: the pocket stays in its top, 5 deep.
    REQUIRE(doc.setParams(extrudeId, {{kParamDepth, 32.0}}));
    built = buildModel(*kernel, doc);
    REQUIRE(built.errors.empty());
    REQUIRE(built.sketches.count(pocketId) == 1);
    CHECK(built.sketches.at(pocketId).offset == Approx(32.0));
    CHECK(kernel->volume(built.shape) == Approx(100.0 * 60.0 * 32.0 - hole).epsilon(1e-6));
    // The pocket opens at the new top: the body reaches z = 32 beside it and
    // only z = 27 under it.
    const ShapeProperties whole = kernel->properties(built.shape);
    CHECK(whole.center[2] < 16.0);

    // The program stores the moved sketch in the document. Undoing the
    // change of depth brings the block back, and the sketch follows it back.
    History history;
    REQUIRE(doc.setSketch(pocketId, built.sketches.at(pocketId)));
    REQUIRE(history.execute(doc, std::make_unique<SetParamsCommand>(
                                     extrudeId, std::map<std::string, double>{{kParamDepth, 50.0}})));
    built = buildModel(*kernel, doc);
    REQUIRE(built.sketches.count(pocketId) == 1);
    REQUIRE(doc.setSketch(pocketId, built.sketches.at(pocketId)));
    CHECK(doc.find(pocketId)->sketch->offset == Approx(50.0));
    REQUIRE(history.undo(doc));
    built = buildModel(*kernel, doc);
    REQUIRE(built.sketches.count(pocketId) == 1);
    CHECK(built.sketches.at(pocketId).offset == Approx(32.0));
    CHECK(kernel->volume(built.shape) == Approx(100.0 * 60.0 * 32.0 - hole).epsilon(1e-6));
    REQUIRE(doc.setSketch(pocketId, built.sketches.at(pocketId)));

    // The body the pocket sketch was drawn on: the block alone.
    const BuildResult before = buildModel(*kernel, doc, pocketId);
    CHECK(kernel->volume(before.shape) == Approx(100.0 * 60.0 * 32.0).epsilon(1e-6));
}
