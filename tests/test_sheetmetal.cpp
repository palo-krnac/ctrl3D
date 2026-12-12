#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>

#include "ctrl3d/core/SheetMetal.h"

using namespace ctrl3d::core;
using Catch::Approx;

namespace {
Path chain(std::vector<Point2> points) {
    Path path;
    path.points = std::move(points);
    path.edges.assign(path.points.size() - 1, LoopEdge{});
    return path;
}
const double kPi = std::acos(-1.0);
}  // namespace

TEST_CASE("A bent sheet keeps its thickness round the corner", "[sheetmetal]") {
    SheetParams params;
    params.thickness = 2.0;
    params.radius = 3.0;
    params.kFactor = 0.5;
    // An L, turning left: the sketched face is the outside of the bend.
    const auto section = sheetSection(chain({{0, 0}, {50, 0}, {50, 30}}), params);
    REQUIRE(section);
    REQUIRE(section->bends.size() == 1);
    CHECK(section->bends[0].angle == Approx(90.0));
    // 45 and 25 straight, a quarter turn of the middle of the sheet between.
    CHECK(section->flatLength == Approx(45.0 + 25.0 + kPi / 2.0 * 4.0));
    // With the middle of the sheet keeping its length, the area is too.
    CHECK(area(section->outline) == Approx(section->flatLength * 2.0));
    CHECK(section->bends[0].position == Approx(45.0 + kPi));

    // The other way up the sketched face is the inside of the bend.
    params.flip = true;
    const auto flipped = sheetSection(chain({{0, 0}, {50, 0}, {50, 30}}), params);
    REQUIRE(flipped);
    CHECK(flipped->flatLength == Approx(47.0 + 27.0 + kPi / 2.0 * 4.0));
    CHECK(area(flipped->outline) == Approx(flipped->flatLength * 2.0));
}

TEST_CASE("A channel with two bends and a sharp-angled one", "[sheetmetal]") {
    SheetParams params;
    params.thickness = 1.5;
    params.radius = 1.0;
    params.kFactor = 0.5;
    const auto channel = sheetSection(chain({{0, 20}, {0, 0}, {40, 0}, {40, 20}}), params);
    REQUIRE(channel);
    CHECK(channel->bends.size() == 2);
    CHECK(area(channel->outline) == Approx(channel->flatLength * 1.5));

    const auto zed = sheetSection(chain({{0, 0}, {30, 0}, {50, 20}, {80, 20}}), params);
    REQUIRE(zed);
    CHECK(zed->bends[0].angle == Approx(45.0));
    CHECK(zed->bends[1].angle == Approx(-45.0));
    CHECK(area(zed->outline) == Approx(zed->flatLength * 1.5));
}

TEST_CASE("The K-factor decides how long the flat sheet is", "[sheetmetal]") {
    SheetParams params;
    params.thickness = 2.0;
    params.radius = 2.0;
    params.kFactor = 0.0;
    const auto inside = sheetSection(chain({{0, 0}, {50, 0}, {50, 30}}), params);
    params.kFactor = 1.0;
    const auto outside = sheetSection(chain({{0, 0}, {50, 0}, {50, 30}}), params);
    REQUIRE(inside);
    REQUIRE(outside);
    CHECK(outside->flatLength - inside->flatLength == Approx(kPi / 2.0 * 2.0));
}

TEST_CASE("A sheet that cannot be bent says why", "[sheetmetal]") {
    SheetParams params;
    params.thickness = 2.0;
    params.radius = 5.0;
    std::string error;
    CHECK_FALSE(sheetSection(chain({{0, 0}, {50, 0}, {50, 3}}), params, &error));
    CHECK(error.find("too short") != std::string::npos);

    Path closed = chain({{0, 0}, {50, 0}, {50, 30}});
    closed.closed = true;
    CHECK_FALSE(sheetSection(closed, params, &error));

    Path arc = chain({{0, 0}, {50, 0}, {50, 30}});
    arc.edges[1].isArc = true;
    CHECK_FALSE(sheetSection(arc, params, &error));
    CHECK(error.find("straight") != std::string::npos);
}

TEST_CASE("The flat drawing marks every bend", "[sheetmetal]") {
    SheetParams params;
    const auto section = sheetSection(chain({{0, 20}, {0, 0}, {40, 0}, {40, 20}}), params);
    REQUIRE(section);
    const FlatDrawing drawing = flatDrawing(*section, 100.0);
    REQUIRE(drawing.outlines.size() == 1);
    CHECK(area(drawing.outlines[0]) == Approx(section->flatLength * 100.0));
    REQUIRE(drawing.bendLines.size() == 2);
    CHECK(drawing.bendLines[0][0].x == Approx(section->bends[0].position));
    CHECK(drawing.bendLines[0][1].y == Approx(100.0));
}

#include "ctrl3d/core/Document.h"
#include "ctrl3d/core/History.h"
#include "ctrl3d/geom/Model.h"
#include "ctrl3d/io/Dxf.h"

namespace {
Feature sketchOf(const std::vector<Point2>& points, bool closed) {
    Feature feature;
    feature.type = FeatureType::Sketch;
    feature.sketch = Sketch{};
    for (std::size_t i = 0; i + 1 < points.size(); ++i) {
        feature.sketch->lines.push_back({points[i], points[i + 1]});
    }
    if (closed) {
        feature.sketch->lines.push_back({points.back(), points.front()});
    }
    return feature;
}
// How far a shape reaches along one axis.
double span(ctrl3d::geom::Kernel& kernel, const ctrl3d::geom::Shape& shape, int axis) {
    const ctrl3d::geom::Mesh mesh = kernel.tessellate(shape);
    double low = 1e300, high = -1e300;
    for (std::size_t i = axis; i < mesh.positions.size(); i += 3) {
        low = std::min<double>(low, mesh.positions[i]);
        high = std::max<double>(high, mesh.positions[i]);
    }
    return high - low;
}
}  // namespace

TEST_CASE("A base flange bends a sheet and a flat pattern rolls it out", "[sheetmetal]") {
    const auto kernel = ctrl3d::geom::createKernel();
    Document doc;
    const FeatureId edgeId = doc.addFeature(sketchOf({{0, 0}, {50, 0}, {50, 30}}, false));
    Feature flange;
    flange.type = FeatureType::BaseFlange;
    flange.sketches = {edgeId};
    flange.params = {{"thickness", 2.0}, {"radius", 3.0}, {"kFactor", 0.5}, {"depth", 80.0}};
    const FeatureId flangeId = doc.addFeature(flange);

    const double flat = 45.0 + 25.0 + kPi / 2.0 * 4.0;
    std::string error;
    const auto drawing = ctrl3d::geom::flatPatternOf(doc, &error);
    REQUIRE(drawing);
    CHECK(area(drawing->outlines[0]) == Approx(flat * 80.0));
    REQUIRE(drawing->bendLines.size() == 1);
    const std::string dxf = ctrl3d::io::dxfText(*drawing);
    CHECK(dxf.find("BEND") != std::string::npos);
    CHECK(dxf.find("CUT") != std::string::npos);
    CHECK(dxf.rfind("EOF\n") == dxf.size() - 4);

    auto result = ctrl3d::geom::buildModel(*kernel, doc);
    if (!kernel->isExact()) {
        return;
    }
    REQUIRE(result.errors.empty());
    CHECK(kernel->volume(result.shape) == Approx(flat * 2.0 * 80.0).epsilon(1e-6));

    Feature unfold;
    unfold.type = FeatureType::FlatPattern;
    const FeatureId unfoldId = doc.addFeature(unfold);
    result = ctrl3d::geom::buildModel(*kernel, doc);
    REQUIRE(result.errors.empty());
    // The same sheet, lying flat: as long as the flat length, one thickness high.
    CHECK(kernel->volume(result.shape) == Approx(flat * 2.0 * 80.0).epsilon(1e-6));
    CHECK(span(*kernel, result.shape, 0) == Approx(flat).epsilon(1e-5));

    // With the cache of an earlier build the flat pattern still finds its
    // flange, whether the flange was built in this run of the build or not.
    ctrl3d::geom::BuildCache cache;
    ctrl3d::geom::buildModel(*kernel, doc, 0, &cache);
    const auto cached = ctrl3d::geom::buildModel(*kernel, doc, 0, &cache);
    REQUIRE(cached.errors.empty());
    CHECK(span(*kernel, cached.shape, 0) == Approx(flat).epsilon(1e-5));
    Document copy = doc;  // another document object: nothing may point into the old one
    copy.setSuppressed(unfoldId, true);
    CHECK(span(*kernel, ctrl3d::geom::buildModel(*kernel, copy, 0, &cache).shape, 0) ==
          Approx(span(*kernel, ctrl3d::geom::buildModel(*kernel, copy).shape, 0)).epsilon(1e-9));
    copy.setSuppressed(unfoldId, false);
    CHECK(span(*kernel, ctrl3d::geom::buildModel(*kernel, copy, 0, &cache).shape, 0) == Approx(flat).epsilon(1e-5));
    CHECK(span(*kernel, result.shape, 1) == Approx(2.0).epsilon(1e-5));

    REQUIRE(doc.setSuppressed(unfoldId, true));
    result = ctrl3d::geom::buildModel(*kernel, doc);
    CHECK(span(*kernel, result.shape, 1) == Approx(30.0).epsilon(1e-5));

    // A leg too short for the bend.
    REQUIRE(doc.setParams(flangeId, {{"thickness", 2.0}, {"radius", 40.0}, {"depth", 80.0}}));
    result = ctrl3d::geom::buildModel(*kernel, doc);
    REQUIRE(result.errors.size() == 1);
    CHECK(result.errors[0].find("too short") != std::string::npos);
}

TEST_CASE("A closed sketch makes a flat plate", "[sheetmetal]") {
    const auto kernel = ctrl3d::geom::createKernel();
    Document doc;
    const FeatureId outlineId = doc.addFeature(sketchOf({{0, 0}, {120, 0}, {120, 60}, {0, 60}}, true));
    Feature plate;
    plate.type = FeatureType::BaseFlange;
    plate.sketches = {outlineId};
    plate.params = {{"thickness", 1.5}};
    doc.addFeature(plate);
    Feature unfold;
    unfold.type = FeatureType::FlatPattern;
    doc.addFeature(unfold);

    const auto drawing = ctrl3d::geom::flatPatternOf(doc);
    REQUIRE(drawing);
    CHECK(drawing->bendLines.empty());
    CHECK(area(drawing->outlines[0]) == Approx(7200.0));

    const auto result = ctrl3d::geom::buildModel(*kernel, doc);
    if (!kernel->isExact()) {
        return;
    }
    REQUIRE(result.errors.empty());
    CHECK(kernel->volume(result.shape) == Approx(7200.0 * 1.5).epsilon(1e-6));

    Document empty;
    std::string error;
    CHECK_FALSE(ctrl3d::geom::flatPatternOf(empty, &error));
    CHECK(error.find("no base flange") != std::string::npos);
    CHECK(featureTypeFromString("BaseFlange") == FeatureType::BaseFlange);
    CHECK(featureTypeFromString("FlatPattern") == FeatureType::FlatPattern);
}

TEST_CASE("Holes cut in a bent sheet come out in the flat pattern", "[sheetmetal]") {
    const auto kernel = ctrl3d::geom::createKernel();
    Document doc;
    // An L: 50 along x, then 30 up; thickness above and to the left.
    const FeatureId edgeId = doc.addFeature(sketchOf({{0, 0}, {50, 0}, {50, 30}}, false));
    Feature flange;
    flange.type = FeatureType::BaseFlange;
    flange.sketches = {edgeId};
    flange.params = {{"thickness", 2.0}, {"radius", 3.0}, {"kFactor", 0.5}, {"depth", 80.0}};
    doc.addFeature(flange);

    // A sketch on the Top plane (x, z in the model): a round hole in the
    // bottom of the L, and a slot that runs into the bend.
    Feature holes;
    holes.type = FeatureType::Sketch;
    holes.sketch = Sketch{};
    holes.sketch->plane = SketchPlane::Top;
    const SketchFrame top = frameOf(*holes.sketch);
    const auto onTop = [&](double x, double z) { return top.project({x, 0.0, z}); };
    holes.sketch->circles.push_back({onTop(20.0, 40.0), 5.0});
    const FeatureId holesId = doc.addFeature(holes);
    Feature cut;
    cut.type = FeatureType::Cut;
    cut.sketches = {holesId};
    cut.params = {{"through", 1.0}};
    doc.addFeature(cut);

    auto drawing = ctrl3d::geom::flatPatternOf(doc);
    REQUIRE(drawing);
    REQUIRE(drawing->outlines.size() == 2);
    CHECK(drawing->missed == 0);
    CHECK(drawing->outlines[1].isCircle);
    CHECK(drawing->outlines[1].radius == Approx(5.0));
    // 20 along the first piece, 40 across the 80 wide sheet.
    CHECK(drawing->outlines[1].center.x == Approx(20.0));
    CHECK(drawing->outlines[1].center.y == Approx(40.0));

    const double flat = 45.0 + 25.0 + kPi / 2.0 * 4.0;
    if (kernel->isExact()) {
        Feature unfold;
        unfold.type = FeatureType::FlatPattern;
        const FeatureId unfoldId = doc.addFeature(unfold);
        auto result = ctrl3d::geom::buildModel(*kernel, doc);
        REQUIRE(result.errors.empty());
        CHECK(kernel->volume(result.shape) == Approx((flat * 80.0 - kPi * 25.0) * 2.0).epsilon(1e-6));
        REQUIRE(doc.setSuppressed(unfoldId, true));
        result = ctrl3d::geom::buildModel(*kernel, doc);
        CHECK(kernel->volume(result.shape) == Approx((flat * 80.0 - kPi * 25.0) * 2.0).epsilon(1e-6));
    }

    // A hole that reaches into the bend cannot be laid out flat.
    Sketch reaching = *holes.sketch;
    reaching.circles.push_back({onTop(44.0, 20.0), 4.0});
    REQUIRE(doc.setSketch(holesId, reaching));
    drawing = ctrl3d::geom::flatPatternOf(doc);
    REQUIRE(drawing);
    CHECK(drawing->outlines.size() == 2);
    CHECK(drawing->missed == 1);
}

TEST_CASE("A hole in the upright leg lands further along the flat sheet", "[sheetmetal]") {
    Document doc;
    const FeatureId edgeId = doc.addFeature(sketchOf({{0, 0}, {50, 0}, {50, 30}}, false));
    Feature flange;
    flange.type = FeatureType::BaseFlange;
    flange.sketches = {edgeId};
    flange.params = {{"thickness", 2.0}, {"radius", 3.0}, {"kFactor", 0.5}, {"depth", 80.0}};
    doc.addFeature(flange);
    Feature holes;
    holes.type = FeatureType::Sketch;
    holes.sketch = Sketch{};
    holes.sketch->plane = SketchPlane::Right;
    const SketchFrame right = frameOf(*holes.sketch);
    holes.sketch->circles.push_back({right.project({0.0, 20.0, 60.0}), 3.0});
    const FeatureId holesId = doc.addFeature(holes);
    Feature drill;
    drill.type = FeatureType::Hole;
    drill.params = {{"sketch", static_cast<double>(holesId)}, {"diameter", 6.0}, {"through", 1.0}};
    doc.addFeature(drill);

    const auto drawing = ctrl3d::geom::flatPatternOf(doc);
    REQUIRE(drawing);
    REQUIRE(drawing->outlines.size() == 2);
    // The leg starts 5 above the corner (the bend's setback), after 45 of
    // the first piece and the bend itself.
    CHECK(drawing->outlines[1].center.x == Approx(45.0 + kPi / 2.0 * 4.0 + 15.0));
    CHECK(drawing->outlines[1].center.y == Approx(60.0));
    CHECK(drawing->outlines[1].radius == Approx(3.0));
}

TEST_CASE("A wall bent up from the edge of a plate", "[sheetmetal]") {
    EdgeFlangeParams params;
    params.thickness = 2.0;
    params.radius = 3.0;
    params.kFactor = 0.5;
    params.height = 25.0;
    const auto section = edgeFlangeSection(params);
    REQUIRE(section);
    // 25 high outside: 5 of it is the bend, 20 the straight wall.
    CHECK(section->flat == Approx(20.0));
    CHECK(section->allowance == Approx(kPi / 2.0 * 4.0));
    // The middle of the sheet keeps its length, so the area of the section does.
    CHECK(area(section->outline) == Approx((section->flat + section->allowance) * 2.0));
    // It starts on the plate's edge and ends 25 above the plate's lower face, 5 out.
    CHECK(section->outline.points[0].x == 0.0);
    CHECK(section->outline.points[2].x == Approx(5.0));
    CHECK(section->outline.points[2].y == Approx(23.0));

    params.angle = 45.0;
    const auto leaning = edgeFlangeSection(params);
    REQUIRE(leaning);
    CHECK(area(leaning->outline) == Approx((leaning->flat + leaning->allowance) * 2.0));

    std::string error;
    params.angle = 90.0;
    params.height = 4.0;
    CHECK_FALSE(edgeFlangeSection(params, &error));
    CHECK_FALSE(error.empty());

    // On the flat plate the wall is a strip added to the side it stands on.
    Loop plate;
    plate.points = {{0, 0}, {100, 0}, {100, 60}, {0, 60}};
    const auto side = plateEdge(plate, {100.2, 59.0}, {99.9, 0.5});  // ends given the other way round, a little off
    REQUIRE(side);
    CHECK(*side == 1);
    CHECK(plateEdgeOutward(plate, *side).x == Approx(1.0));
    CHECK_FALSE(plateEdge(plate, {300, 300}, {400, 300}));
    FlatDrawing drawing;
    addFlatFlange(plate, *side, section->allowance + section->flat, section->allowance, &drawing);
    CHECK(plate.points.size() == 6);
    CHECK(area(plate) == Approx(100.0 * 60.0 + 60.0 * (20.0 + kPi * 2.0)));
    REQUIRE(drawing.bendLines.size() == 1);
    CHECK(drawing.bendLines[0][0].x == Approx(100.0 + kPi));

    // The same on a plate drawn clockwise: out is still out.
    Loop clockwise;
    clockwise.points = {{0, 0}, {0, 60}, {100, 60}, {100, 0}};
    CHECK(plateEdgeOutward(clockwise, 0).x == Approx(-1.0));
}

TEST_CASE("Edge flanges stand on a plate with real bends and unfold with it", "[sheetmetal]") {
    const auto kernel = ctrl3d::geom::createKernel();
    Document doc;
    const FeatureId outlineId = doc.addFeature(sketchOf({{0, 0}, {100, 0}, {100, 60}, {0, 60}}, true));
    Feature plate;
    plate.type = FeatureType::BaseFlange;
    plate.sketches = {outlineId};
    plate.params = {{"thickness", 2.0}, {"kFactor", 0.5}};
    doc.addFeature(plate);
    Feature wall;
    wall.type = FeatureType::EdgeFlange;
    wall.params = {{"ax", 100.0}, {"ay", 0.0}, {"bx", 100.0}, {"by", 60.0}, {"height", 25.0}, {"radius", 3.0}};
    const FeatureId wallId = doc.addFeature(wall);
    Feature other = wall;
    other.params = {{"ax", 0.0}, {"ay", 60.0}, {"bx", 0.0}, {"by", 0.0}, {"height", 15.0}, {"radius", 3.0}, {"reverse", 1.0}};
    doc.addFeature(other);

    // Flat: the plate and two strips, 20 and 10 of wall plus a quarter turn of the middle of the sheet.
    const double bend = kPi / 2.0 * 4.0;
    const auto drawing = ctrl3d::geom::flatPatternOf(doc);
    REQUIRE(drawing);
    CHECK(drawing->bendLines.size() == 2);
    CHECK(drawing->outlines[0].points.size() == 8);
    CHECK(area(drawing->outlines[0]) == Approx(6000.0 + 60.0 * (20.0 + bend) + 60.0 * (10.0 + bend)));
    CHECK(featureTypeFromString("EdgeFlange") == FeatureType::EdgeFlange);

    auto result = ctrl3d::geom::buildModel(*kernel, doc);
    if (!kernel->isExact()) {
        return;
    }
    REQUIRE(result.errors.empty());
    // With the middle of the sheet keeping its length, bent and flat have one volume.
    const double volume = area(drawing->outlines[0]) * 2.0;
    CHECK(kernel->volume(result.shape) == Approx(volume).epsilon(1e-6));
    // One wall up to 25 above the plate's lower face, the other 15 down from its upper one.
    CHECK(span(*kernel, result.shape, 2) == Approx(25.0 + 15.0 - 2.0).epsilon(1e-6));

    Feature unfold;
    unfold.type = FeatureType::FlatPattern;
    doc.addFeature(unfold);
    result = ctrl3d::geom::buildModel(*kernel, doc);
    REQUIRE(result.errors.empty());
    CHECK(kernel->volume(result.shape) == Approx(volume).epsilon(1e-6));
    CHECK(span(*kernel, result.shape, 2) == Approx(2.0).epsilon(1e-6));

    // An edge that is not a side of the plate, or a wall too low for its bend, says so.
    Document wrong;
    const FeatureId sketchId = wrong.addFeature(sketchOf({{0, 0}, {100, 0}, {100, 60}, {0, 60}}, true));
    plate.sketches = {sketchId};
    wrong.addFeature(plate);
    wall.params["ax"] = 400.0;
    wall.params["bx"] = 500.0;
    wrong.addFeature(wall);
    wall.params["ax"] = 100.0;
    wall.params["bx"] = 100.0;
    wall.params["height"] = 3.0;
    wrong.addFeature(wall);
    const auto failed = ctrl3d::geom::buildModel(*kernel, wrong);
    CHECK(failed.errors.size() == 2);
    (void)wallId;
}

TEST_CASE("A wall stands on the end of a wall, and a wall may be narrower than its edge", "[sheetmetal]") {
    const auto kernel = ctrl3d::geom::createKernel();
    Document doc;
    const FeatureId outlineId = doc.addFeature(sketchOf({{0, 0}, {100, 0}, {100, 60}, {0, 60}}, true));
    Feature plate;
    plate.type = FeatureType::BaseFlange;
    plate.sketches = {outlineId};
    plate.params = {{"thickness", 2.0}, {"kFactor", 0.5}};
    doc.addFeature(plate);
    // Up from the side x = 100, 25 high; then back over the plate from its top, 15 long: a channel lying on its side.
    Feature wall;
    wall.type = FeatureType::EdgeFlange;
    wall.params = {{"ax", 100.0}, {"ay", 0.0}, {"bx", 100.0}, {"by", 60.0}, {"height", 25.0}, {"radius", 3.0}};
    const FeatureId wallId = doc.addFeature(wall);
    Feature lip;
    lip.type = FeatureType::EdgeFlange;
    lip.params = {{"parent", static_cast<double>(wallId)}, {"height", 15.0}, {"radius", 3.0}, {"side", 2.0}};
    const FeatureId lipId = doc.addFeature(lip);
    // On the opposite side a tab in the middle third of the edge.
    Feature tab = wall;
    tab.params = {{"ax", 0.0}, {"ay", 0.0}, {"bx", 0.0}, {"by", 60.0}, {"height", 12.0}, {"radius", 3.0},
                  {"start", 20.0}, {"end", 20.0}};
    doc.addFeature(tab);

    const double bend = kPi / 2.0 * 4.0;
    const auto drawing = ctrl3d::geom::flatPatternOf(doc);
    REQUIRE(drawing);
    CHECK(drawing->bendLines.size() == 3);
    const double flatArea = 6000.0 + 60.0 * (20.0 + bend) + 60.0 * (10.0 + bend) + 20.0 * (7.0 + bend);
    CHECK(area(drawing->outlines[0]) == Approx(flatArea));
    // The lip's bend line lies beyond the wall: 100 + the wall's strip + half a bend.
    CHECK(drawing->bendLines[1][0].x == Approx(100.0 + 20.0 + bend + bend / 2.0));

    // The edges a further wall could stand on: four sides of the plate, the
    // ends of three walls and then the two sides of each of them.
    const std::vector<ctrl3d::geom::SheetEdge> edges = ctrl3d::geom::sheetEdgesOf(doc);
    REQUIRE(edges.size() == 13);
    CHECK(edges[4].parent == wallId);
    CHECK(edges[5].parent == lipId);
    // The wall's free end is 25 above the plate's lower face, on its outer side at x = 105.
    CHECK(edges[4].a[0] == Approx(105.0));
    CHECK(edges[4].a[2] == Approx(25.0));
    CHECK(edges[4].up[0] == Approx(-1.0));
    // The lip came back over the plate: its end is 15 in from the wall's outside, and its
    // bend rose a radius and a thickness above the wall's end.
    CHECK(edges[5].a[0] == Approx(90.0));
    CHECK(edges[5].a[2] == Approx(30.0));

    const auto result = ctrl3d::geom::buildModel(*kernel, doc);
    if (!kernel->isExact()) {
        return;
    }
    REQUIRE(result.errors.empty());
    CHECK(kernel->volume(result.shape) == Approx(flatArea * 2.0).epsilon(1e-6));
    CHECK(span(*kernel, result.shape, 2) == Approx(30.0).epsilon(1e-6));
    CHECK(span(*kernel, result.shape, 0) == Approx(105.0 + 5.0).epsilon(1e-6));  // the tab's bend sticks 5 out at x < 0

    Feature unfold;
    unfold.type = FeatureType::FlatPattern;
    doc.addFeature(unfold);
    const auto flat = ctrl3d::geom::buildModel(*kernel, doc);
    REQUIRE(flat.errors.empty());
    CHECK(kernel->volume(flat.shape) == Approx(flatArea * 2.0).epsilon(1e-6));

    // A wall whose parent is gone, and gaps that leave nothing, say so.
    Document wrong;
    const FeatureId sketchId = wrong.addFeature(sketchOf({{0, 0}, {100, 0}, {100, 60}, {0, 60}}, true));
    plate.sketches = {sketchId};
    wrong.addFeature(plate);
    lip.params["parent"] = 999.0;
    wrong.addFeature(lip);
    tab.params["start"] = 40.0;
    wrong.addFeature(tab);
    CHECK(ctrl3d::geom::buildModel(*kernel, wrong).errors.size() == 2);
}

TEST_CASE("Holes in a wall come out in the flat pattern, and two tabs share an edge", "[sheetmetal]") {
    const auto kernel = ctrl3d::geom::createKernel();
    Document doc;
    const FeatureId outlineId = doc.addFeature(sketchOf({{0, 0}, {100, 0}, {100, 60}, {0, 60}}, true));
    Feature plate;
    plate.type = FeatureType::BaseFlange;
    plate.sketches = {outlineId};
    plate.params = {{"thickness", 2.0}, {"kFactor", 0.5}};
    doc.addFeature(plate);
    Feature wall;
    wall.type = FeatureType::EdgeFlange;
    wall.params = {{"ax", 100.0}, {"ay", 0.0}, {"bx", 100.0}, {"by", 60.0}, {"height", 25.0}, {"radius", 3.0}};
    doc.addFeature(wall);
    // Two tabs on the opposite side: the first 15 and the last 20 of its 60.
    Feature first = wall;
    first.params = {{"ax", 0.0}, {"ay", 0.0}, {"bx", 0.0}, {"by", 60.0}, {"height", 12.0}, {"radius", 3.0}, {"end", 45.0}};
    doc.addFeature(first);
    Feature second = first;
    second.params.erase("end");
    second.params["start"] = 40.0;
    doc.addFeature(second);

    // A hole through the wall: its sketch on the Right plane, 30 along the edge, 15 above the plate's lower face.
    Feature holes;
    holes.type = FeatureType::Sketch;
    holes.sketch = Sketch{};
    holes.sketch->plane = SketchPlane::Right;
    const SketchFrame right = frameOf(*holes.sketch);
    holes.sketch->circles.push_back({right.project({0.0, 30.0, 15.0}), 4.0});
    const FeatureId holesId = doc.addFeature(holes);
    Feature cut;
    cut.type = FeatureType::Cut;
    cut.sketches = {holesId};
    cut.params = {{"through", 1.0}};
    doc.addFeature(cut);

    const double bend = kPi / 2.0 * 4.0;
    auto drawing = ctrl3d::geom::flatPatternOf(doc);
    REQUIRE(drawing);
    CHECK(drawing->missed == 0);
    CHECK(drawing->bendLines.size() == 3);
    const double flatArea = 6000.0 + 60.0 * (20.0 + bend) + 15.0 * (7.0 + bend) + 20.0 * (7.0 + bend);
    CHECK(area(drawing->outlines[0]) == Approx(flatArea));
    REQUIRE(drawing->outlines.size() == 2);
    CHECK(drawing->outlines[1].isCircle);
    // The wall is straight from 5 to 25 above the lower face; the hole at 15 is 10 into it,
    // so in the flat sheet 100 + the bend + 10 out, and still 30 along the edge.
    CHECK(drawing->outlines[1].center.x == Approx(100.0 + bend + 10.0));
    CHECK(drawing->outlines[1].center.y == Approx(30.0));

    if (kernel->isExact()) {
        auto result = ctrl3d::geom::buildModel(*kernel, doc);
        REQUIRE(result.errors.empty());
        CHECK(kernel->volume(result.shape) == Approx((flatArea - kPi * 16.0) * 2.0).epsilon(1e-6));
        Feature unfold;
        unfold.type = FeatureType::FlatPattern;
        doc.addFeature(unfold);
        result = ctrl3d::geom::buildModel(*kernel, doc);
        REQUIRE(result.errors.empty());
        CHECK(kernel->volume(result.shape) == Approx((flatArea - kPi * 16.0) * 2.0).epsilon(1e-6));
    }

    // A hole that runs into the bend of the wall cannot be laid out flat.
    Sketch reaching = *holes.sketch;
    reaching.circles.push_back({right.project({0.0, 45.0, 6.0}), 3.0});
    REQUIRE(doc.setSketch(holesId, reaching));
    drawing = ctrl3d::geom::flatPatternOf(doc);
    REQUIRE(drawing);
    CHECK(drawing->outlines.size() == 2);
    CHECK(drawing->missed == 1);

    // Tabs that overlap on the edge are refused.
    Document wrong;
    const FeatureId sketchId = wrong.addFeature(sketchOf({{0, 0}, {100, 0}, {100, 60}, {0, 60}}, true));
    plate.sketches = {sketchId};
    wrong.addFeature(plate);
    wrong.addFeature(first);
    second.params["start"] = 10.0;
    wrong.addFeature(second);
    if (kernel->isExact()) {
        CHECK(ctrl3d::geom::buildModel(*kernel, wrong).errors.size() == 1);
    }
}

TEST_CASE("Walls stand on the two ends of a sheet drawn from its edge", "[sheetmetal]") {
    const auto kernel = ctrl3d::geom::createKernel();
    for (const bool flip : {false, true}) {
        Document doc;
        // An L: 50 along x, then 30 up, 80 deep.
        const FeatureId edgeId = doc.addFeature(sketchOf({{0, 0}, {50, 0}, {50, 30}}, false));
        Feature flange;
        flange.type = FeatureType::BaseFlange;
        flange.sketches = {edgeId};
        flange.params = {{"thickness", 2.0}, {"radius", 3.0}, {"kFactor", 0.5}, {"depth", 80.0}, {"flip", flip ? 1.0 : 0.0}};
        doc.addFeature(flange);

        std::vector<ctrl3d::geom::SheetEdge> edges = ctrl3d::geom::sheetEdgesOf(doc);
        // Its two ends first, then the two sides of each of its two straight pieces.
        REQUIRE(edges.size() == 6);
        CHECK(edges[0].chainEnd == 1);
        CHECK(edges[1].chainEnd == 2);
        for (std::size_t k = 2; k < 6; ++k) {
            CHECK(edges[k].chainEnd == 0);
            CHECK(edges[k].chainPiece == static_cast<int>(k / 2));
            CHECK(edges[k].chainSide == static_cast<int>(k % 2) + 1);
            // A side runs along its piece, on one height of the sheet's depth: 0 or 80.
            CHECK(edges[k].a[2] == Approx(edges[k].b[2]));
            CHECK(std::abs(edges[k].a[2]) == Approx(k % 2 == 0 ? 0.0 : 80.0));
        }
        // The last edge is where the sheet ends, on the sketched face, and runs the depth of the
        // sheet. With the thickness on the other side the sheet is walked the other way round.
        CHECK(edges[1].a[0] == Approx(flip ? 0.0 : 50.0));
        CHECK(edges[1].a[1] == Approx(flip ? 0.0 : 30.0));
        CHECK(edges[1].b[2] - edges[1].a[2] == Approx(80.0));
        if (!flip) {
            CHECK(edges[1].up[0] == Approx(-1.0));
        }

        // A lip on the top of the upright leg, in the middle 40 of its 80, and a wall on the other end.
        Feature lip;
        lip.type = FeatureType::EdgeFlange;
        lip.params = {{"chainEnd", 2.0}, {"height", 15.0}, {"radius", 3.0}, {"start", 20.0}, {"end", 20.0}};
        const FeatureId lipId = doc.addFeature(lip);
        Feature foot;
        foot.type = FeatureType::EdgeFlange;
        foot.params = {{"chainEnd", 1.0}, {"height", 12.0}, {"radius", 3.0}, {"side", 0.0}};
        doc.addFeature(foot);

        const double bend = kPi / 2.0 * 4.0;
        const auto drawing = ctrl3d::geom::flatPatternOf(doc);
        REQUIRE(drawing);
        CHECK(drawing->bendLines.size() == 3);
        const double length = (flip ? 47.0 + 27.0 : 45.0 + 25.0) + bend;
        const double flatArea = length * 80.0 + 40.0 * (10.0 + bend) + 80.0 * (7.0 + bend);
        CHECK(area(drawing->outlines[0]) == Approx(flatArea));
        edges = ctrl3d::geom::sheetEdgesOf(doc);
        // The two ends, four sides of the pieces, and the end and two sides of each of the two walls.
        REQUIRE(edges.size() == 12);
        CHECK(edges[6].parent == lipId);

        const auto result = ctrl3d::geom::buildModel(*kernel, doc);
        if (!kernel->isExact()) {
            continue;
        }
        REQUIRE(result.errors.empty());
        CHECK(kernel->volume(result.shape) == Approx(flatArea * 2.0).epsilon(1e-6));
        Feature unfold;
        unfold.type = FeatureType::FlatPattern;
        doc.addFeature(unfold);
        const auto flat = ctrl3d::geom::buildModel(*kernel, doc);
        REQUIRE(flat.errors.empty());
        CHECK(kernel->volume(flat.shape) == Approx(flatArea * 2.0).epsilon(1e-6));
        // Flat: it lies along the first piece of the sheet, one thickness thick, the depth along z.
        CHECK(span(*kernel, flat.shape, flip ? 0 : 1) == Approx(2.0).epsilon(1e-6));
        CHECK(span(*kernel, flat.shape, 2) == Approx(80.0).epsilon(1e-6));
        CHECK(span(*kernel, flat.shape, flip ? 1 : 0) == Approx(length + 10.0 + bend + 7.0 + bend).epsilon(1e-6));
    }
}

TEST_CASE("A hem folds the sheet back on itself, and a wall may reach past its edge", "[sheetmetal]") {
    EdgeFlangeParams params;
    params.thickness = 2.0;
    params.radius = 0.5;  // a gap of 1 between the layers
    params.kFactor = 0.5;
    params.height = 12.0;
    params.angle = 180.0;
    const auto hem = edgeFlangeSection(params);
    REQUIRE(hem);
    CHECK(hem->flat == Approx(12.0 - 2.5));
    CHECK(hem->allowance == Approx(kPi * 1.5));
    CHECK(area(hem->outline) == Approx((hem->flat + hem->allowance) * 2.0));
    // The fold lies over the plate: its end is 9.5 back from the edge, its top 5 above the plate.
    CHECK(hem->outline.points[2].x == Approx(-9.5));
    CHECK(hem->outline.points[2].y == Approx(1.0 + 2.0));
    params.radius = 0.0;
    CHECK_FALSE(edgeFlangeSection(params));

    const auto kernel = ctrl3d::geom::createKernel();
    Document doc;
    const FeatureId outlineId = doc.addFeature(sketchOf({{0, 0}, {100, 0}, {100, 60}, {0, 60}}, true));
    Feature plate;
    plate.type = FeatureType::BaseFlange;
    plate.sketches = {outlineId};
    plate.params = {{"thickness", 2.0}, {"kFactor", 0.5}};
    doc.addFeature(plate);
    Feature fold;
    fold.type = FeatureType::EdgeFlange;
    fold.params = {{"ax", 100.0}, {"ay", 0.0}, {"bx", 100.0}, {"by", 60.0}, {"height", 12.0}, {"radius", 0.5}, {"angle", 180.0}};
    doc.addFeature(fold);
    // A wall on the next side, 5 longer than the side at the corner it shares with the hem.
    Feature wall;
    wall.type = FeatureType::EdgeFlange;
    wall.params = {{"ax", 100.0}, {"ay", 60.0}, {"bx", 0.0}, {"by", 60.0}, {"height", 20.0}, {"radius", 3.0}, {"start", -5.0}};
    doc.addFeature(wall);

    const double bend = kPi / 2.0 * 4.0;
    const auto drawing = ctrl3d::geom::flatPatternOf(doc);
    REQUIRE(drawing);
    const double flatArea = 6000.0 + 60.0 * (9.5 + kPi * 1.5) + 105.0 * (15.0 + bend);
    CHECK(area(drawing->outlines[0]) == Approx(flatArea));

    const auto result = ctrl3d::geom::buildModel(*kernel, doc);
    if (!kernel->isExact()) {
        return;
    }
    REQUIRE(result.errors.empty());
    CHECK(kernel->volume(result.shape) == Approx(flatArea * 2.0).epsilon(1e-6));
    CHECK(span(*kernel, result.shape, 0) == Approx(105.0).epsilon(1e-6));  // the wall reaches 5 past the plate at x = 100
    Feature unfold;
    unfold.type = FeatureType::FlatPattern;
    doc.addFeature(unfold);
    const auto flat = ctrl3d::geom::buildModel(*kernel, doc);
    REQUIRE(flat.errors.empty());
    CHECK(kernel->volume(flat.shape) == Approx(flatArea * 2.0).epsilon(1e-6));
}

TEST_CASE("A hole through a wall on the end of an L sheet and through the L below it", "[sheetmetal]") {
    const auto kernel = ctrl3d::geom::createKernel();
    Document doc;
    const FeatureId edgeId = doc.addFeature(sketchOf({{0, 0}, {50, 0}, {50, 30}}, false));
    Feature flange;
    flange.type = FeatureType::BaseFlange;
    flange.sketches = {edgeId};
    flange.params = {{"thickness", 2.0}, {"radius", 3.0}, {"kFactor", 0.5}, {"depth", 80.0}};
    doc.addFeature(flange);
    // A wall from the top of the upright leg, back over the bottom: a C.
    Feature top;
    top.type = FeatureType::EdgeFlange;
    top.params = {{"chainEnd", 2.0}, {"height", 20.0}, {"radius", 3.0}};
    doc.addFeature(top);
    // One round hole straight down through both.
    Feature holes;
    holes.type = FeatureType::Sketch;
    holes.sketch = Sketch{};
    holes.sketch->plane = SketchPlane::Top;
    const SketchFrame plane = frameOf(*holes.sketch);
    holes.sketch->circles.push_back({plane.project({38.0, 0.0, 40.0}), 3.0});
    const FeatureId holesId = doc.addFeature(holes);
    Feature cut;
    cut.type = FeatureType::Cut;
    cut.sketches = {holesId};
    cut.params = {{"through", 1.0}};
    doc.addFeature(cut);

    const double bend = kPi / 2.0 * 4.0;
    const double length = 45.0 + 25.0 + bend;
    const auto drawing = ctrl3d::geom::flatPatternOf(doc);
    REQUIRE(drawing);
    CHECK(drawing->missed == 0);
    REQUIRE(drawing->outlines.size() == 3);
    CHECK(area(drawing->outlines[0]) == Approx((length + bend + 15.0) * 80.0));
    // In the bottom of the L: 38 along it. In the wall: 7 past its bend, which starts where the L ends.
    std::vector<double> along = {drawing->outlines[1].center.x, drawing->outlines[2].center.x};
    std::sort(along.begin(), along.end());
    CHECK(along[0] == Approx(38.0));
    CHECK(along[1] == Approx(length + bend + 7.0));
    CHECK(drawing->outlines[1].center.y == Approx(40.0));
    CHECK(drawing->outlines[2].center.y == Approx(40.0));

    if (kernel->isExact()) {
        const double volume = ((length + bend + 15.0) * 80.0 - 2.0 * kPi * 9.0) * 2.0;
        auto result = ctrl3d::geom::buildModel(*kernel, doc);
        REQUIRE(result.errors.empty());
        CHECK(kernel->volume(result.shape) == Approx(volume).epsilon(1e-6));
        Feature unfold;
        unfold.type = FeatureType::FlatPattern;
        doc.addFeature(unfold);
        result = ctrl3d::geom::buildModel(*kernel, doc);
        REQUIRE(result.errors.empty());
        CHECK(kernel->volume(result.shape) == Approx(volume).epsilon(1e-6));
    }
}

TEST_CASE("A plate is bent along a line drawn on it", "[sheetmetal]") {
    const auto kernel = ctrl3d::geom::createKernel();
    Document doc;
    const FeatureId outlineId = doc.addFeature(sketchOf({{0, 0}, {100, 0}, {100, 60}, {0, 60}}, true));
    Feature plate;
    plate.type = FeatureType::BaseFlange;
    plate.sketches = {outlineId};
    plate.params = {{"thickness", 2.0}, {"kFactor", 0.5}};
    doc.addFeature(plate);
    // A line across the plate at x = 70, drawn on its upper face.
    Feature line = sketchOf({{70, -10}, {70, 70}}, false);
    line.sketch->offset = 2.0;
    const FeatureId lineId = doc.addFeature(line);
    Feature bend;
    bend.type = FeatureType::SketchedBend;
    bend.sketches = {lineId};
    bend.params = {{"angle", 90.0}, {"radius", 3.0}};
    const FeatureId bendId = doc.addFeature(bend);

    // The flat sheet is the plate as drawn, with the line to bend along.
    auto drawing = ctrl3d::geom::flatPatternOf(doc);
    REQUIRE(drawing);
    CHECK(area(drawing->outlines[0]) == Approx(6000.0));
    REQUIRE(drawing->bendLines.size() == 1);
    CHECK(drawing->bendLines[0][0].x == Approx(70.0));
    CHECK(std::abs(drawing->bendLines[0][1].y - drawing->bendLines[0][0].y) == Approx(60.0));

    // The side beyond the line, the smaller one, now stands up: its far edge is where a wall can stand.
    std::vector<ctrl3d::geom::SheetEdge> edges = ctrl3d::geom::sheetEdgesOf(doc);
    // The two sides the bend does not cross, and each of the two it does as its two pieces.
    REQUIRE(edges.size() == 6);
    std::size_t farAt = edges.size(), pieces = 0;
    for (std::size_t i = 0; i < edges.size(); ++i) {
        if (edges[i].a2.x > 99.0 && edges[i].b2.x > 99.0) {
            farAt = i;
        }
        pieces += std::abs(edges[i].a2.y - edges[i].b2.y) < 1e-9 ? 1 : 0;
    }
    REQUIRE(farAt < edges.size());
    CHECK(pieces == 4);
    const ctrl3d::geom::SheetEdge& far = edges[farAt];
    const double bendLength = kPi / 2.0 * 4.0;
    CHECK(far.a[0] == Approx(70.0 - bendLength / 2.0 + 5.0));
    CHECK(far.a[2] == Approx(5.0 + 30.0 - bendLength / 2.0));
    CHECK(std::abs(far.up[0]) == Approx(1.0));

    // A wall on that edge, and a hole through the upright part, made after the bend.
    Feature wall;
    wall.type = FeatureType::EdgeFlange;
    wall.params = {{"ax", 100.0}, {"ay", 0.0}, {"bx", 100.0}, {"by", 60.0}, {"height", 15.0}, {"radius", 3.0}};
    doc.addFeature(wall);
    Feature holes;
    holes.type = FeatureType::Sketch;
    holes.sketch = Sketch{};
    holes.sketch->plane = SketchPlane::Right;
    const SketchFrame right = frameOf(*holes.sketch);
    holes.sketch->circles.push_back({right.project({0.0, 30.0, 20.0}), 4.0});
    const FeatureId holesId = doc.addFeature(holes);
    Feature cut;
    cut.type = FeatureType::Cut;
    cut.sketches = {holesId};
    cut.params = {{"through", 1.0}};
    doc.addFeature(cut);

    drawing = ctrl3d::geom::flatPatternOf(doc);
    REQUIRE(drawing);
    CHECK(drawing->missed == 0);
    CHECK(drawing->bendLines.size() == 2);
    const double flatArea = 6000.0 + 60.0 * (10.0 + bendLength);
    CHECK(area(drawing->outlines[0]) == Approx(flatArea));
    REQUIRE(drawing->outlines.size() == 2);
    // 20 above the lower face is 15 up the straight part, which starts half a bend past the line.
    CHECK(drawing->outlines[1].center.x == Approx(70.0 + bendLength / 2.0 + 15.0));
    CHECK(drawing->outlines[1].center.y == Approx(30.0));

    if (!kernel->isExact()) {
        return;
    }
    auto result = ctrl3d::geom::buildModel(*kernel, doc);
    REQUIRE(result.errors.empty());
    const double volume = (flatArea - kPi * 16.0) * 2.0;
    CHECK(kernel->volume(result.shape) == Approx(volume).epsilon(1e-6));
    CHECK(span(*kernel, result.shape, 1) == Approx(60.0).epsilon(1e-6));
    Feature unfold;
    unfold.type = FeatureType::FlatPattern;
    doc.addFeature(unfold);
    result = ctrl3d::geom::buildModel(*kernel, doc);
    REQUIRE(result.errors.empty());
    CHECK(kernel->volume(result.shape) == Approx(volume).epsilon(1e-6));
    CHECK(span(*kernel, result.shape, 2) == Approx(2.0).epsilon(1e-6));

    // A line that stops short of the plate's far side is taken as running on; one that is not
    // square to the plate's sides bends it all the same, the bend ending at a slant.
    Document wrong;
    const FeatureId sketchId = wrong.addFeature(sketchOf({{0, 0}, {100, 0}, {100, 60}, {0, 60}}, true));
    plate.sketches = {sketchId};
    wrong.addFeature(plate);
    Feature slanted = sketchOf({{60, 0}, {80, 60}}, false);
    slanted.sketch->offset = 2.0;
    const FeatureId slantedId = wrong.addFeature(slanted);
    bend.sketches = {slantedId};
    wrong.addFeature(bend);
    {
        const auto skew = ctrl3d::geom::buildModel(*kernel, wrong);
        CHECK(skew.errors.empty());
        // No more and no less sheet than before: the plate, and what the bend stretches of it.
        const double gained = kernel->volume(skew.shape) - 100.0 * 60.0 * 2.0;
        CHECK(gained > 0.0);
        CHECK(gained < 0.02 * 100.0 * 60.0 * 2.0);
        // Unfolded by the kernel it is the rectangle it was, with the bend line where it was drawn.
        const auto own = ctrl3d::geom::flatSheetOf(*kernel, wrong);
        const auto body = ctrl3d::geom::flatSheetOf(*kernel, wrong, nullptr, true);
        REQUIRE(own);
        REQUIRE(body);
        CHECK(body->fromBody);
        CHECK(std::abs(ctrl3d::core::area(body->drawing.outlines[0])) == Approx(6000.0).epsilon(1e-6));
        REQUIRE(own->drawing.bendLines.size() == 1);
        REQUIRE(body->drawing.bendLines.size() == 1);
        const auto lengthOf = [](const std::array<ctrl3d::core::Point2, 2>& line) {
            return std::hypot(line[1].x - line[0].x, line[1].y - line[0].y);
        };
        CHECK(lengthOf(own->drawing.bendLines[0]) == Approx(std::hypot(20.0, 60.0)).epsilon(1e-9));
        CHECK(lengthOf(body->drawing.bendLines[0]) == Approx(std::hypot(20.0, 60.0)).epsilon(1e-4));
    }
    CHECK(featureTypeFromString("SketchedBend") == FeatureType::SketchedBend);
    (void)bendId;
}

TEST_CASE("Walls on neighbouring sides of a plate close the corner between them", "[sheetmetal]") {
    const auto kernel = ctrl3d::geom::createKernel();
    Document doc;
    const FeatureId outlineId = doc.addFeature(sketchOf({{0, 0}, {100, 0}, {100, 60}, {0, 60}}, true));
    Feature plate;
    plate.type = FeatureType::BaseFlange;
    plate.sketches = {outlineId};
    plate.params = {{"thickness", 2.0}, {"kFactor", 0.5}};
    doc.addFeature(plate);
    Feature first;
    first.type = FeatureType::EdgeFlange;
    first.params = {{"ax", 100.0}, {"ay", 0.0}, {"bx", 100.0}, {"by", 60.0}, {"height", 20.0}, {"radius", 3.0},
                    {"closeCorners", 1.0}};
    doc.addFeature(first);
    // The next side: it runs on past the corner as far as the outer face of the first wall, 5 out.
    Feature second = first;
    second.params["ax"] = 100.0;
    second.params["ay"] = 60.0;
    second.params["bx"] = 0.0;
    second.params["by"] = 60.0;
    doc.addFeature(second);

    const double bendLength = kPi / 2.0 * 4.0;
    const auto drawing = ctrl3d::geom::flatPatternOf(doc);
    REQUIRE(drawing);
    const double flatArea = 6000.0 + 60.0 * (15.0 + bendLength) + 105.0 * (15.0 + bendLength);
    CHECK(area(drawing->outlines[0]) == Approx(flatArea));
    const auto result = ctrl3d::geom::buildModel(*kernel, doc);
    if (kernel->isExact()) {
        REQUIRE(result.errors.empty());
        CHECK(kernel->volume(result.shape) == Approx(flatArea * 2.0).epsilon(1e-6));
        CHECK(span(*kernel, result.shape, 0) == Approx(105.0).epsilon(1e-6));
    }
}

TEST_CASE("A tab stands on the side of a wall, the bends carry notes, and sheet in sheet is told", "[sheetmetal]") {
    const auto kernel = ctrl3d::geom::createKernel();
    Document doc;
    const FeatureId outlineId = doc.addFeature(sketchOf({{0, 0}, {100, 0}, {100, 60}, {0, 60}}, true));
    Feature plate;
    plate.type = FeatureType::BaseFlange;
    plate.sketches = {outlineId};
    plate.params = {{"thickness", 2.0}, {"kFactor", 0.5}};
    doc.addFeature(plate);
    Feature wall;
    wall.type = FeatureType::EdgeFlange;
    wall.params = {{"ax", 100.0}, {"ay", 0.0}, {"bx", 100.0}, {"by", 60.0}, {"height", 40.0}, {"radius", 3.0}};
    const FeatureId wallId = doc.addFeature(wall);
    // A tab from the wall's side at y = 60, turned outwards, away from the plate.
    Feature tab;
    tab.type = FeatureType::EdgeFlange;
    tab.params = {{"parent", static_cast<double>(wallId)}, {"wallSide", 2.0}, {"height", 15.0}, {"radius", 3.0},
                  {"side", 0.0}};
    const FeatureId tabId = doc.addFeature(tab);

    const double bend = kPi / 2.0 * 4.0;
    auto drawing = ctrl3d::geom::flatPatternOf(doc);
    REQUIRE(drawing);
    REQUIRE(drawing->bendLines.size() == 2);
    REQUIRE(drawing->bends.size() == 2);
    CHECK(drawing->bends[0].angle == Approx(90.0));
    CHECK(drawing->bends[0].radius == Approx(3.0));
    CHECK(drawing->bends[0].up);
    CHECK(drawing->bends[1].up != drawing->bends[0].up);
    // The wall's straight part is 40 - 5 = 35 long, and so is the tab; it is 15 - 5 = 10 beyond its bend.
    const double flatArea = 6000.0 + 60.0 * (35.0 + bend) + 35.0 * (10.0 + bend);
    CHECK(area(drawing->outlines[0]) == Approx(flatArea));
    CHECK_FALSE(drawing->overlapping);
    // The tab's bend line runs along x, beyond the wall's side at y = 60.
    CHECK(drawing->bendLines[1][0].y == Approx(60.0 + bend / 2.0));
    CHECK(drawing->bendLines[1][1].y == Approx(60.0 + bend / 2.0));

    if (kernel->isExact()) {
        const auto result = ctrl3d::geom::buildModel(*kernel, doc);
        CHECK(result.errors.empty());
        CHECK(kernel->volume(result.shape) == Approx(flatArea * 2.0).epsilon(1e-3));
    }

    // Turned the other way the tab would stand in the plate's own corner: still clear of it here,
    // but a lip from the wall's top, bent back and down longer than the wall is high, runs through the plate.
    Feature lip;
    lip.type = FeatureType::EdgeFlange;
    lip.params = {{"parent", static_cast<double>(wallId)}, {"height", 20.0}, {"radius", 3.0}, {"side", 2.0}};
    const FeatureId lipId = doc.addFeature(lip);
    Feature down;
    down.type = FeatureType::EdgeFlange;
    down.params = {{"parent", static_cast<double>(lipId)}, {"height", 60.0}, {"radius", 3.0}, {"side", 2.0}};
    const FeatureId downId = doc.addFeature(down);
    (void)downId;
    if (kernel->isExact()) {
        const auto result = ctrl3d::geom::buildModel(*kernel, doc);
        REQUIRE(result.errors.size() == 1);
        CHECK(result.errors[0].find("runs into the sheet") != std::string::npos);
    }
    (void)tabId;
}

TEST_CASE("A flat sheet that lies over itself is told", "[sheetmetal]") {
    Document doc;
    const FeatureId outlineId = doc.addFeature(sketchOf({{0, 0}, {100, 0}, {100, 60}, {0, 60}}, true));
    Feature plate;
    plate.type = FeatureType::BaseFlange;
    plate.sketches = {outlineId};
    plate.params = {{"thickness", 2.0}};
    doc.addFeature(plate);
    // Two walls on neighbouring sides, each longer than its edge: their strips cross at the corner.
    Feature one;
    one.type = FeatureType::EdgeFlange;
    one.params = {{"ax", 100.0}, {"ay", 0.0}, {"bx", 100.0}, {"by", 60.0}, {"height", 30.0}, {"end", -20.0}};
    doc.addFeature(one);
    auto drawing = ctrl3d::geom::flatPatternOf(doc);
    REQUIRE(drawing);
    CHECK_FALSE(drawing->overlapping);
    Feature two = one;
    two.params = {{"ax", 100.0}, {"ay", 60.0}, {"bx", 0.0}, {"by", 60.0}, {"height", 30.0}, {"start", -20.0}};
    doc.addFeature(two);
    drawing = ctrl3d::geom::flatPatternOf(doc);
    REQUIRE(drawing);
    CHECK(drawing->overlapping);
}

TEST_CASE("A jog steps the plate: two bends, the far side parallel and higher", "[sheetmetal]") {
    const auto kernel = ctrl3d::geom::createKernel();
    const auto with = [](double offset) {
        Document doc;
        const FeatureId outlineId = doc.addFeature(sketchOf({{0, 0}, {100, 0}, {100, 60}, {0, 60}}, true));
        Feature plate;
        plate.type = FeatureType::BaseFlange;
        plate.sketches = {outlineId};
        plate.params = {{"thickness", 2.0}, {"kFactor", 0.5}};
        doc.addFeature(plate);
        // A line across the plate at x = 70, on its upper face.
        Feature lineSketch = sketchOf({{70, 0}, {70, 60}}, false);
        lineSketch.sketch->offset = 2.0;
        const FeatureId lineId = doc.addFeature(lineSketch);
        Feature jog;
        jog.type = FeatureType::SketchedBend;
        jog.sketches = {lineId};
        jog.params = {{"angle", 90.0}, {"radius", 3.0}, {"jog", offset}};
        doc.addFeature(jog);
        return doc;
    };
    const Document doc = with(20.0);
    const auto drawing = ctrl3d::geom::flatPatternOf(doc);
    REQUIRE(drawing);
    REQUIRE(drawing->bendLines.size() == 2);
    REQUIRE(drawing->bends.size() == 2);
    CHECK(drawing->bends[0].up);
    CHECK_FALSE(drawing->bends[1].up);
    // The plate keeps its outline; the second line is one allowance and the
    // straight piece (20 - 2*3 - 2 = 12) beyond the first.
    CHECK(area(drawing->outlines[0]) == Approx(6000.0));
    const double allowance = kPi / 2.0 * 4.0;
    CHECK(drawing->bendLines[0][0].x == Approx(70.0));
    CHECK(drawing->bendLines[1][0].x == Approx(70.0 + allowance + 12.0));

    if (kernel->isExact()) {
        const auto result = ctrl3d::geom::buildModel(*kernel, doc);
        CHECK(result.errors.empty());
        CHECK(kernel->volume(result.shape) == Approx(12000.0).epsilon(1e-3));
        // The far side is 20 higher than the plate: 22 from the lowest face to the highest.
        CHECK(span(*kernel, result.shape, 2) == Approx(22.0).margin(1e-3));
    }

    // Too small an offset for the two bends is refused; so is a jog that runs off the plate.
    for (const double offset : {5.0, 40.0}) {
        const Document wrong = with(offset);
        const auto flat = ctrl3d::geom::flatPatternOf(wrong);
        REQUIRE(flat);
        CHECK(flat->bendLines.empty());
        if (kernel->isExact()) {
            CHECK(ctrl3d::geom::buildModel(*kernel, wrong).errors.size() == 1);
        }
    }
}

TEST_CASE("Mitred ends let two returned lips meet in a corner", "[sheetmetal]") {
    const auto kernel = ctrl3d::geom::createKernel();
    const auto with = [](double mitre) {
        Document doc;
        const FeatureId outlineId = doc.addFeature(sketchOf({{0, 0}, {100, 0}, {100, 60}, {0, 60}}, true));
        Feature plate;
        plate.type = FeatureType::BaseFlange;
        plate.sketches = {outlineId};
        plate.params = {{"thickness", 2.0}, {"kFactor", 0.5}};
        doc.addFeature(plate);
        // Two walls on neighbouring sides, 30 high, each with a lip 20 long turned in over the plate.
        Feature wall;
        wall.type = FeatureType::EdgeFlange;
        wall.params = {{"ax", 100.0}, {"ay", 0.0}, {"bx", 100.0}, {"by", 60.0}, {"height", 30.0}, {"radius", 2.0}};
        const FeatureId first = doc.addFeature(wall);
        wall.params = {{"ax", 100.0}, {"ay", 60.0}, {"bx", 0.0}, {"by", 60.0}, {"height", 30.0}, {"radius", 2.0}};
        const FeatureId second = doc.addFeature(wall);
        Feature lip;
        lip.type = FeatureType::EdgeFlange;
        lip.params = {{"parent", static_cast<double>(first)}, {"height", 20.0}, {"radius", 2.0}, {"side", 2.0},
                      {"mitreEnd", mitre}};
        doc.addFeature(lip);
        lip.params = {{"parent", static_cast<double>(second)}, {"height", 20.0}, {"radius", 2.0}, {"side", 2.0},
                      {"mitreStart", mitre}};
        doc.addFeature(lip);
        return doc;
    };
    const double bend = kPi / 2.0 * 3.0;
    const double straight = 16.0;  // 20 less the radius and the thickness
    const auto square = ctrl3d::geom::flatPatternOf(with(0.0));
    const auto mitred = ctrl3d::geom::flatPatternOf(with(45.0));
    REQUIRE(square);
    REQUIRE(mitred);
    // Each mitre takes a triangle off its lip: half the straight part squared at 45 degrees.
    CHECK(area(square->outlines[0]) - area(mitred->outlines[0]) == Approx(straight * straight).epsilon(1e-9));
    CHECK(mitred->bendLines.size() == 4);
    (void)bend;

    // The mitred side carries no wall; the shortened end still does.
    const auto edges = ctrl3d::geom::sheetEdgesOf(with(45.0));
    CHECK(edges.size() == ctrl3d::geom::sheetEdgesOf(with(0.0)).size() - 2);

    if (kernel->isExact()) {
        // Square lips lie in each other in the corner; mitred ones do not.
        const auto clash = ctrl3d::geom::buildModel(*kernel, with(0.0));
        CHECK(clash.errors.size() == 1);
        const auto clean = ctrl3d::geom::buildModel(*kernel, with(45.0));
        CHECK(clean.errors.empty());
        CHECK(kernel->volume(clean.shape) == Approx(area(mitred->outlines[0]) * 2.0).epsilon(1e-3));
    }

    // Mitres that take the whole end are refused.
    Document wrong = with(0.0);
    Feature lip;
    lip.type = FeatureType::EdgeFlange;
    lip.params = {{"ax", 0.0}, {"ay", 0.0}, {"bx", 100.0}, {"by", 0.0}, {"height", 70.0}, {"mitreStart", 45.0}, {"mitreEnd", 45.0}};
    wrong.addFeature(lip);
    const auto flat = ctrl3d::geom::flatPatternOf(wrong);
    REQUIRE(flat);
    CHECK(flat->bendLines.size() == 4);
}

TEST_CASE("Walls set flush with the sides keep the part as long as the plate", "[sheetmetal]") {
    const auto kernel = ctrl3d::geom::createKernel();
    const auto with = [](double position, double secondPosition) {
        Document doc;
        const FeatureId outlineId = doc.addFeature(sketchOf({{0, 0}, {100, 0}, {100, 60}, {0, 60}}, true));
        Feature plate;
        plate.type = FeatureType::BaseFlange;
        plate.sketches = {outlineId};
        plate.params = {{"thickness", 2.0}, {"kFactor", 0.5}};
        doc.addFeature(plate);
        Feature wall;
        wall.type = FeatureType::EdgeFlange;
        wall.params = {{"ax", 100.0}, {"ay", 0.0}, {"bx", 100.0}, {"by", 60.0}, {"height", 30.0}, {"radius", 3.0},
                       {"position", position}};
        doc.addFeature(wall);
        if (secondPosition >= 0.0) {
            wall.params = {{"ax", 100.0}, {"ay", 60.0}, {"bx", 0.0}, {"by", 60.0}, {"height", 30.0}, {"radius", 3.0},
                           {"position", secondPosition}};
            doc.addFeature(wall);
        }
        return doc;
    };
    const double bend = kPi / 2.0 * 4.0;  // the allowance of a bend of radius 3 in sheet 2 at k 0.5
    // Material inside: the wall's outer face is where the side was. The flat sheet is the
    // plate less the 5 cut back, plus the bend and the straight 25.
    {
        const Document doc = with(1.0, -1.0);
        const auto drawing = ctrl3d::geom::flatPatternOf(doc);
        REQUIRE(drawing);
        CHECK(area(drawing->outlines[0]) == Approx(6000.0 + 60.0 * (bend + 25.0 - 5.0)));
        CHECK(drawing->rips.empty());  // it takes the whole side: nothing to part it from
        REQUIRE(drawing->bendLines.size() == 1);
        CHECK(drawing->bendLines[0][0].x == Approx(100.0 - 5.0 + bend / 2.0));
        if (kernel->isExact()) {
            const auto result = ctrl3d::geom::buildModel(*kernel, doc);
            CHECK(result.errors.empty());
            CHECK(span(*kernel, result.shape, 0) == Approx(100.0).margin(1e-3));
            CHECK(kernel->volume(result.shape) == Approx(area(drawing->outlines[0]) * 2.0).epsilon(1e-3));
        }
    }
    // Material outside: its inner face is where the side was, the part is one thickness longer.
    {
        const Document doc = with(2.0, -1.0);
        const auto drawing = ctrl3d::geom::flatPatternOf(doc);
        REQUIRE(drawing);
        CHECK(area(drawing->outlines[0]) == Approx(6000.0 + 60.0 * (bend + 25.0 - 3.0)));
        if (kernel->isExact()) {
            const auto result = ctrl3d::geom::buildModel(*kernel, doc);
            CHECK(result.errors.empty());
            CHECK(span(*kernel, result.shape, 0) == Approx(102.0).margin(1e-3));
        }
    }
    // Two flush walls round a corner: the second starts where the first one's bend ends.
    {
        const Document doc = with(1.0, 1.0);
        const auto drawing = ctrl3d::geom::flatPatternOf(doc);
        REQUIRE(drawing);
        CHECK(area(drawing->outlines[0]) == Approx(6000.0 + (60.0 + 95.0) * (bend + 20.0)));
        CHECK_FALSE(drawing->overlapping);
        // The second wall's bend lies beside the first one's in the flat sheet: a slit parts them,
        // from the side of the plate in to where the second bend starts.
        REQUIRE(drawing->rips.size() == 1);
        CHECK(drawing->rips[0][0].x == Approx(95.0));
        CHECK(drawing->rips[0][0].y == Approx(60.0));
        CHECK(drawing->rips[0][1].x == Approx(95.0));
        CHECK(drawing->rips[0][1].y == Approx(55.0));
        if (kernel->isExact()) {
            const auto result = ctrl3d::geom::buildModel(*kernel, doc);
            CHECK(result.errors.empty());
            CHECK(span(*kernel, result.shape, 0) == Approx(100.0).margin(1e-3));
            CHECK(kernel->volume(result.shape) == Approx(area(drawing->outlines[0]) * 2.0).epsilon(1e-3));
        }
    }
    // A flush wall next to one that stands outside up to the corner would cut the plate from under
    // it: it starts a sheet's thickness from the corner instead, and that strip carries the other.
    {
        const Document mixed = with(0.0, 1.0);
        const auto drawing = ctrl3d::geom::flatPatternOf(mixed);
        REQUIRE(drawing);
        CHECK_FALSE(drawing->overlapping);
        CHECK(drawing->rips.size() == 1);
        if (kernel->isExact()) {
            const auto result = ctrl3d::geom::buildModel(*kernel, mixed);
            CHECK(result.errors.empty());
            // At a K-factor of a half the bent part has exactly what the flat sheet has.
            CHECK(kernel->volume(result.shape) == Approx(area(drawing->outlines[0]) * 2.0).epsilon(1e-4));
            CHECK(ctrl3d::geom::buildModel(*kernel, with(1.0, 0.0)).errors.empty());
        }
    }
}

TEST_CASE("A flush wall with mitred ends has a clean flat outline", "[sheetmetal]") {
    const auto kernel = ctrl3d::geom::createKernel();
    Document doc;
    const FeatureId outlineId = doc.addFeature(sketchOf({{0, 0}, {100, 0}, {100, 60}, {0, 60}}, true));
    Feature plate;
    plate.type = FeatureType::BaseFlange;
    plate.sketches = {outlineId};
    plate.params = {{"thickness", 2.0}, {"kFactor", 0.1}};
    doc.addFeature(plate);
    // With so low a k-factor the bend is shorter than what is cut back: the mitre's knee lies inside the plate.
    Feature wall;
    wall.type = FeatureType::EdgeFlange;
    wall.params = {{"ax", 100.0}, {"ay", 0.0}, {"bx", 100.0}, {"by", 60.0}, {"height", 20.0}, {"radius", 1.0},
                   {"position", 1.0}, {"mitreStart", 45.0}, {"mitreEnd", 45.0}};
    doc.addFeature(wall);
    const double bend = kPi / 2.0 * 1.2;
    REQUIRE(bend < 3.0);
    const auto drawing = ctrl3d::geom::flatPatternOf(doc);
    REQUIRE(drawing);
    CHECK_FALSE(drawing->overlapping);
    // The plate less the strip cut back, plus the bend, plus the straight 17 with a triangle off each end.
    CHECK(area(drawing->outlines[0]) == Approx(6000.0 - 60.0 * 3.0 + 60.0 * bend + 60.0 * 17.0 - 17.0 * 17.0));
    // Both corners of that side have gone: 4 corners, less 2, plus 2 knees and 2 tips.
    CHECK(drawing->outlines[0].points.size() == 6);
    if (kernel->isExact()) {
        const auto result = ctrl3d::geom::buildModel(*kernel, doc);
        CHECK(result.errors.empty());
        CHECK(span(*kernel, result.shape, 0) == Approx(100.0).margin(1e-3));
    }
}

TEST_CASE("A relief beside the end of a flush wall is cut out of the flat sheet", "[sheetmetal]") {
    const auto kernel = ctrl3d::geom::createKernel();
    const auto with = [](double relief) {
        Document doc;
        const FeatureId outlineId = doc.addFeature(sketchOf({{0, 0}, {100, 0}, {100, 60}, {0, 60}}, true));
        Feature plate;
        plate.type = FeatureType::BaseFlange;
        plate.sketches = {outlineId};
        plate.params = {{"thickness", 2.0}, {"kFactor", 0.5}};
        doc.addFeature(plate);
        // A wall 40 wide in the middle of the side at x = 100, set flush, with gaps of 10 at its ends.
        Feature wall;
        wall.type = FeatureType::EdgeFlange;
        wall.params = {{"ax", 100.0}, {"ay", 0.0}, {"bx", 100.0}, {"by", 60.0}, {"height", 30.0}, {"radius", 3.0},
                       {"position", 1.0}, {"start", 10.0}, {"end", 10.0}, {"relief", relief}};
        doc.addFeature(wall);
        return doc;
    };
    const double bend = kPi / 2.0 * 4.0;
    const auto slit = ctrl3d::geom::flatPatternOf(with(0.0));
    const auto cut = ctrl3d::geom::flatPatternOf(with(2.0));
    REQUIRE(slit);
    REQUIRE(cut);
    CHECK(slit->rips.size() == 2);
    CHECK(cut->rips.empty());
    // With slits the wall is 40 wide; with reliefs of 2 it is 36, and 2 x 5 is open at each of its ends.
    CHECK(area(slit->outlines[0]) == Approx(6000.0 + 40.0 * (bend + 25.0 - 5.0)));
    CHECK(area(cut->outlines[0]) == Approx(6000.0 - 40.0 * 5.0 + 36.0 * (bend + 25.0)));
    CHECK_FALSE(cut->overlapping);
    REQUIRE(cut->bendLines.size() == 1);
    CHECK(std::abs(cut->bendLines[0][0].y - cut->bendLines[0][1].y) == Approx(36.0));
    if (kernel->isExact()) {
        const auto result = ctrl3d::geom::buildModel(*kernel, with(2.0));
        CHECK(result.errors.empty());
        CHECK(kernel->volume(result.shape) == Approx(area(cut->outlines[0]) * 2.0).epsilon(1e-3));
        CHECK(span(*kernel, result.shape, 0) == Approx(100.0).margin(1e-3));
    }
}

TEST_CASE("A bent body without a base flange unfolds like the sheet it is", "[sheetmetal]") {
    const auto kernel = ctrl3d::geom::createKernel();
    if (!kernel->isExact()) {
        return;
    }
    // A tray made the usual way, then taken as a bare body, as an imported part would be.
    Document doc;
    const FeatureId outlineId = doc.addFeature(sketchOf({{0, 0}, {100, 0}, {100, 60}, {0, 60}}, true));
    Feature holeSketch;
    holeSketch.type = FeatureType::Sketch;
    holeSketch.sketch = Sketch{};
    holeSketch.sketch->circles.push_back({{30.0, 30.0}, 8.0});
    const FeatureId holeId = doc.addFeature(holeSketch);
    Feature plate;
    plate.type = FeatureType::BaseFlange;
    plate.sketches = {outlineId};
    plate.params = {{"thickness", 2.0}, {"kFactor", 0.5}};
    doc.addFeature(plate);
    Feature hole;
    hole.type = FeatureType::Cut;
    hole.sketches = {holeId};
    hole.params = {{"depth", 10.0}, {"through", 1.0}};
    doc.addFeature(hole);
    Feature wall;
    wall.type = FeatureType::EdgeFlange;
    wall.params = {{"ax", 100.0}, {"ay", 0.0}, {"bx", 100.0}, {"by", 60.0}, {"height", 30.0}, {"radius", 3.0}};
    const FeatureId wallId = doc.addFeature(wall);
    wall.params = {{"ax", 0.0}, {"ay", 60.0}, {"bx", 0.0}, {"by", 0.0}, {"height", 20.0}, {"radius", 3.0}, {"side", 0.0}};
    doc.addFeature(wall);
    // A lip on the first wall: a bend beyond a bend.
    wall.params = {{"parent", static_cast<double>(wallId)}, {"height", 12.0}, {"radius", 3.0}};
    doc.addFeature(wall);
    const auto built = ctrl3d::geom::buildModel(*kernel, doc);
    REQUIRE(built.errors.empty());
    const auto own = ctrl3d::geom::flatPatternOf(doc);
    REQUIRE(own);

    std::string reason;
    const auto unfolded = kernel->unfoldSheet(built.shape, 0.5, reason);
    INFO(reason);
    REQUIRE(unfolded);
    CHECK(unfolded->thickness == Approx(2.0));
    CHECK(unfolded->drawing.bendLines.size() == 3);
    CHECK(unfolded->drawing.bends.size() == 3);
    CHECK_FALSE(unfolded->drawing.overlapping);
    REQUIRE(unfolded->drawing.outlines.size() == 2);
    CHECK(unfolded->drawing.outlines[1].isCircle);
    CHECK(unfolded->drawing.outlines[1].radius == Approx(8.0));
    // The same sheet as the part's own flat pattern: the same area, the same bends.
    CHECK(area(unfolded->drawing.outlines[0]) == Approx(area(own->outlines[0])).epsilon(1e-6));
    for (const auto& bend : unfolded->drawing.bends) {
        CHECK(bend.angle == Approx(90.0));
        CHECK(bend.radius == Approx(3.0));
    }
    // One wall goes down: seen from one face, two bends go one way and one the other.
    int up = 0;
    for (const auto& bend : unfolded->drawing.bends) {
        up += bend.up ? 1 : 0;
    }
    CHECK((up == 1 || up == 2));

    // A block is no sheet.
    CHECK_FALSE(kernel->unfoldSheet(kernel->makeBox(10, 20, 30), 0.44, reason));
}

TEST_CASE("A slot cut across a bend is unrolled with the bend", "[sheetmetal]") {
    const auto kernel = ctrl3d::geom::createKernel();
    Document doc;
    const FeatureId outlineId = doc.addFeature(sketchOf({{0, 0}, {100, 0}, {100, 60}, {0, 60}}, true));
    Feature plate;
    plate.type = FeatureType::BaseFlange;
    plate.sketches = {outlineId};
    plate.params = {{"thickness", 2.0}, {"kFactor", 0.5}};
    doc.addFeature(plate);
    Feature wall;
    wall.type = FeatureType::EdgeFlange;
    wall.params = {{"ax", 100.0}, {"ay", 0.0}, {"bx", 100.0}, {"by", 60.0}, {"height", 30.0}, {"radius", 3.0}};
    doc.addFeature(wall);
    // A slot 20 wide drawn on the plate from x = 90 to beyond the wall, cut 12 deep:
    // it takes 10 of the plate, the whole bend and the wall up to a height of 12.
    const FeatureId slotId = doc.addFeature(sketchOf({{90, 20}, {115, 20}, {115, 40}, {90, 40}}, true));
    Feature cut;
    cut.type = FeatureType::Cut;
    cut.sketches = {slotId};
    cut.params = {{"depth", 12.0}};
    doc.addFeature(cut);

    // The part's own book-keeping cannot lay such a cut flat and says so.
    const auto own = ctrl3d::geom::flatPatternOf(doc);
    REQUIRE(own);
    CHECK(own->missed == 1);
    CHECK(own->outlines.size() == 1);
    if (!kernel->isExact()) {
        return;
    }
    // With the kernel the bent body is unfolded instead: the slot is as long as the
    // sheet it took, 10 + the bend + 7, not the 25 it was drawn.
    const double bend = kPi / 2.0 * 4.0;
    const auto sheet = ctrl3d::geom::flatSheetOf(*kernel, doc);
    REQUIRE(sheet);
    CHECK(sheet->fromBody);
    CHECK(sheet->ownSheet);
    REQUIRE(sheet->drawing.outlines.size() == 2);
    CHECK(area(sheet->drawing.outlines[0]) == Approx(6000.0 + 60.0 * (bend + 25.0)));
    CHECK(area(sheet->drawing.outlines[1]) == Approx(20.0 * (10.0 + bend + 7.0)).epsilon(1e-6));
    // One bend, in two pieces beside the slot: 20 of the 60 are missing from its line.
    CHECK(sheet->drawing.bendCount() == 1);
    REQUIRE(sheet->drawing.bendLines.size() == 2);
    double drawn = 0.0;
    for (const auto& line : sheet->drawing.bendLines) {
        drawn += std::hypot(line[1].x - line[0].x, line[1].y - line[0].y);
    }
    CHECK(drawn == Approx(40.0));

    // And the flat pattern in the tree shows the same, without an error.
    Feature flat;
    flat.type = FeatureType::FlatPattern;
    doc.addFeature(flat);
    const auto result = ctrl3d::geom::buildModel(*kernel, doc);
    CHECK(result.errors.empty());
    CHECK(kernel->volume(result.shape) ==
          Approx((6000.0 + 60.0 * (bend + 25.0) - 20.0 * (10.0 + bend + 7.0)) * 2.0).epsilon(1e-6));
}

TEST_CASE("Round holes across and inside a bend come out in the flat sheet", "[sheetmetal]") {
    const auto kernel = ctrl3d::geom::createKernel();
    if (!kernel->isExact()) {
        return;
    }
    Document doc;
    const FeatureId outlineId = doc.addFeature(sketchOf({{0, 0}, {100, 0}, {100, 60}, {0, 60}}, true));
    Feature plate;
    plate.type = FeatureType::BaseFlange;
    plate.sketches = {outlineId};
    plate.params = {{"thickness", 2.0}, {"kFactor", 0.5}};
    doc.addFeature(plate);
    Feature wall;
    wall.type = FeatureType::EdgeFlange;
    wall.params = {{"ax", 100.0}, {"ay", 0.0}, {"bx", 100.0}, {"by", 60.0}, {"height", 30.0}, {"radius", 3.0}};
    doc.addFeature(wall);
    // One hole half on the plate, half in the bend; a small one wholly in the bend.
    Feature holes;
    holes.type = FeatureType::Sketch;
    holes.sketch = Sketch{};
    holes.sketch->circles.push_back({{101.0, 15.0}, 6.0});
    holes.sketch->circles.push_back({{103.5, 40.0}, 1.5});
    const FeatureId holesId = doc.addFeature(holes);
    Feature cut;
    cut.type = FeatureType::Cut;
    cut.sketches = {holesId};
    cut.params = {{"depth", 8.0}};
    doc.addFeature(cut);
    const auto bent = ctrl3d::geom::buildModel(*kernel, doc);
    REQUIRE(bent.errors.empty());
    const auto sheet = ctrl3d::geom::flatSheetOf(*kernel, doc);
    REQUIRE(sheet);
    CHECK(sheet->fromBody);
    CHECK_FALSE(sheet->drawing.overlapping);
    REQUIRE(sheet->drawing.outlines.size() == 3);
    CHECK(sheet->drawing.bendCount() == 1);
    // With the neutral layer in the middle the sheet keeps its volume when laid flat.
    double flatArea = area(sheet->drawing.outlines[0]);
    for (std::size_t i = 1; i < sheet->drawing.outlines.size(); ++i) {
        flatArea -= area(sheet->drawing.outlines[i]);
    }
    CHECK(flatArea * 2.0 == Approx(kernel->volume(bent.shape)).epsilon(2e-3));
}

TEST_CASE("A form presses a pocket into the sheet and leaves the flat sheet whole", "[sheetmetal]") {
    const auto kernel = ctrl3d::geom::createKernel();
    const auto with = [](double flip) {
        Document doc;
        const FeatureId outlineId = doc.addFeature(sketchOf({{0, 0}, {100, 0}, {100, 60}, {0, 60}}, true));
        Feature plate;
        plate.type = FeatureType::BaseFlange;
        plate.sketches = {outlineId};
        plate.params = {{"thickness", 2.0}};
        doc.addFeature(plate);
        // An outline 30 x 20 on the upper face of the plate, pressed 5 deep.
        Feature outline = sketchOf({{20, 20}, {50, 20}, {50, 40}, {20, 40}}, true);
        outline.sketch->offset = 2.0;
        const FeatureId shapeId = doc.addFeature(outline);
        Feature form;
        form.type = FeatureType::Form;
        form.sketches = {shapeId};
        form.params = {{"depth", 5.0}, {"flip", flip}};
        doc.addFeature(form);
        return doc;
    };
    // The flat sheet is whole; the form is only marked on it.
    const auto drawing = ctrl3d::geom::flatPatternOf(with(0.0));
    REQUIRE(drawing);
    CHECK(drawing->outlines.size() == 1);
    CHECK(drawing->missed == 0);
    REQUIRE(drawing->forms.size() == 1);
    CHECK(area(drawing->forms[0]) == Approx(600.0));
    if (!kernel->isExact()) {
        return;
    }
    for (const double flip : {0.0, 1.0}) {
        Document doc = with(flip);
        const auto result = ctrl3d::geom::buildModel(*kernel, doc);
        INFO("flip " << flip);
        CHECK(result.errors.empty());
        // The plate less the outline, plus a cup with walls and a floor one thickness thick:
        // 12000 - 600 x 2 + (34 x 24 x 7 - 600 x 5) - (34 x 24 - 600) x 2.
        CHECK(kernel->volume(result.shape) == Approx(13080.0).epsilon(1e-6));
        CHECK(span(*kernel, result.shape, 2) == Approx(7.0).margin(1e-3));
        // Laid flat the pocket is gone.
        Feature flat;
        flat.type = FeatureType::FlatPattern;
        doc.addFeature(flat);
        const auto rolled = ctrl3d::geom::buildModel(*kernel, doc);
        CHECK(rolled.errors.empty());
        CHECK(kernel->volume(rolled.shape) == Approx(12000.0).epsilon(1e-6));
    }
}

TEST_CASE("A body with sharp bends unfolds too", "[sheetmetal]") {
    const auto kernel = ctrl3d::geom::createKernel();
    if (!kernel->isExact()) {
        return;
    }
    // An angle drawn as a solid: 60 x 40 outside, 2 thick, 50 long, corners sharp inside and out.
    Document doc;
    const FeatureId sketchId =
        doc.addFeature(sketchOf({{0, 0}, {60, 0}, {60, 2}, {2, 2}, {2, 40}, {0, 40}}, true));
    Feature solid;
    solid.type = FeatureType::Extrude;
    solid.sketches = {sketchId};
    solid.params = {{"depth", 50.0}};
    doc.addFeature(solid);
    const auto built = ctrl3d::geom::buildModel(*kernel, doc);
    REQUIRE(built.errors.empty());
    std::string reason;
    const auto unfolded = kernel->unfoldSheet(built.shape, 0.5, reason);
    INFO(reason);
    REQUIRE(unfolded);
    CHECK(unfolded->thickness == Approx(2.0));
    REQUIRE(unfolded->drawing.bends.size() == 1);
    CHECK(unfolded->drawing.bends[0].angle == Approx(90.0));
    CHECK(unfolded->drawing.bends[0].radius == Approx(0.0));
    CHECK_FALSE(unfolded->drawing.overlapping);
    // Inside lengths 58 and 38 and the neutral layer round the corner: a quarter turn at half the thickness.
    const double flat = 58.0 + 38.0 + kPi / 2.0 * 0.5 * 2.0;
    CHECK(area(unfolded->drawing.outlines[0]) == Approx(flat * 50.0).epsilon(1e-9));

    // Through the part's own flat pattern feature as well.
    Feature rolled;
    rolled.type = FeatureType::FlatPattern;
    rolled.params = {{"kFactor", 0.5}};
    doc.addFeature(rolled);
    const auto result = ctrl3d::geom::buildModel(*kernel, doc);
    CHECK(result.errors.empty());
    CHECK(kernel->volume(result.shape) == Approx(flat * 50.0 * 2.0).epsilon(1e-9));
}

TEST_CASE("A louver tilts a rectangle of the sheet out of it", "[sheetmetal]") {
    const auto kernel = ctrl3d::geom::createKernel();
    if (!kernel->isExact()) {
        return;
    }
    for (const double reverse : {0.0, 1.0}) {
        Document doc;
        const FeatureId outlineId = doc.addFeature(sketchOf({{0, 0}, {100, 0}, {100, 60}, {0, 60}}, true));
        Feature plate;
        plate.type = FeatureType::BaseFlange;
        plate.sketches = {outlineId};
        plate.params = {{"thickness", 2.0}};
        doc.addFeature(plate);
        // A slot 40 long and 8 wide on the upper face, opened 6.
        Feature outline = sketchOf({{30, 20}, {70, 20}, {70, 28}, {30, 28}}, true);
        outline.sketch->offset = 2.0;
        const FeatureId shapeId = doc.addFeature(outline);
        Feature louver;
        louver.type = FeatureType::Form;
        louver.sketches = {shapeId};
        louver.params = {{"depth", 6.0}, {"louver", 1.0}, {"reverse", reverse}};
        doc.addFeature(louver);
        const auto result = ctrl3d::geom::buildModel(*kernel, doc);
        INFO("reverse " << reverse);
        CHECK(result.errors.empty());
        // The tilted strip keeps the volume of the sheet it was (a sheared slab);
        // each end wall adds a triangle 8 x 6 / 2, one thickness thick, inside the strip's length:
        // of that the strip already fills its own share, so what is new is the triangle under it.
        const double added = kernel->volume(result.shape) - 12000.0;
        CHECK(added == Approx(2.0 * (8.0 * 6.0 / 2.0) * 2.0).epsilon(1e-6));
        CHECK(span(*kernel, result.shape, 2) == Approx(8.0).margin(1e-3));
        // The flat sheet is whole and shows where the louver goes.
        const auto drawing = ctrl3d::geom::flatPatternOf(doc);
        REQUIRE(drawing);
        CHECK(drawing->outlines.size() == 1);
        CHECK(drawing->forms.size() == 1);
    }
    // Not a rectangle: refused.
    Document wrong;
    const FeatureId outlineId = wrong.addFeature(sketchOf({{0, 0}, {100, 0}, {100, 60}, {0, 60}}, true));
    Feature plate;
    plate.type = FeatureType::BaseFlange;
    plate.sketches = {outlineId};
    plate.params = {{"thickness", 2.0}};
    wrong.addFeature(plate);
    Feature outline = sketchOf({{30, 20}, {70, 20}, {50, 40}}, true);
    outline.sketch->offset = 2.0;
    const FeatureId shapeId = wrong.addFeature(outline);
    Feature louver;
    louver.type = FeatureType::Form;
    louver.sketches = {shapeId};
    louver.params = {{"depth", 6.0}, {"louver", 1.0}};
    wrong.addFeature(louver);
    CHECK(ctrl3d::geom::buildModel(*kernel, wrong).errors.size() == 1);
}

TEST_CASE("A lip set flush with the end of a wall keeps the wall's height", "[sheetmetal]") {
    const auto kernel = ctrl3d::geom::createKernel();
    Document doc;
    const FeatureId outlineId = doc.addFeature(sketchOf({{0, 0}, {100, 0}, {100, 60}, {0, 60}}, true));
    Feature plate;
    plate.type = FeatureType::BaseFlange;
    plate.sketches = {outlineId};
    plate.params = {{"thickness", 2.0}, {"kFactor", 0.5}};
    doc.addFeature(plate);
    Feature wall;
    wall.type = FeatureType::EdgeFlange;
    wall.params = {{"ax", 100.0}, {"ay", 0.0}, {"bx", 100.0}, {"by", 60.0}, {"height", 30.0}, {"radius", 3.0}};
    const FeatureId wallId = doc.addFeature(wall);
    Feature lip;
    lip.type = FeatureType::EdgeFlange;
    lip.params = {{"parent", static_cast<double>(wallId)}, {"height", 15.0}, {"radius", 3.0}, {"position", 1.0}};
    doc.addFeature(lip);
    const double bend = kPi / 2.0 * 4.0;
    const auto drawing = ctrl3d::geom::flatPatternOf(doc);
    REQUIRE(drawing);
    // The wall's straight part is 25, less the 5 cut back; then the lip's bend and its straight 10.
    CHECK(area(drawing->outlines[0]) == Approx(6000.0 + 60.0 * (bend + 25.0 - 5.0 + bend + 10.0)));
    CHECK(drawing->rips.empty());
    if (kernel->isExact()) {
        const auto result = ctrl3d::geom::buildModel(*kernel, doc);
        CHECK(result.errors.empty());
        // The lip's outer face is where the wall's end was: the part is still 30 high.
        CHECK(span(*kernel, result.shape, 2) == Approx(30.0).margin(1e-3));
        CHECK(kernel->volume(result.shape) == Approx(area(drawing->outlines[0]) * 2.0).epsilon(1e-3));
    }
    // With gaps it is refused.
    Document gapped = doc;
    Feature narrow = lip;
    narrow.params["start"] = 5.0;
    Document other;
    (void)gapped;
    const FeatureId o = other.addFeature(sketchOf({{0, 0}, {100, 0}, {100, 60}, {0, 60}}, true));
    plate.sketches = {o};
    other.addFeature(plate);
    const FeatureId w = other.addFeature(wall);
    narrow.params["parent"] = static_cast<double>(w);
    other.addFeature(narrow);
    const auto refused = ctrl3d::geom::flatPatternOf(other);
    REQUIRE(refused);
    CHECK(refused->bendLines.size() == 1);
}

TEST_CASE("A rolled sheet without a flat face unfolds from its round face", "[sheetmetal]") {
    const auto kernel = ctrl3d::geom::createKernel();
    if (!kernel->isExact()) {
        return;
    }
    // A third of a tube: radius 50 inside, 2 thick, 40 long.
    Document doc;
    const FeatureId sketchId = doc.addFeature(sketchOf({{50, 0}, {52, 0}, {52, 40}, {50, 40}}, true));
    Feature rolled;
    rolled.type = FeatureType::Revolve;
    rolled.sketches = {sketchId};
    rolled.params = {{"angle", 120.0}, {"axisX", 0.0}, {"axisY", 0.0}, {"axisDirX", 0.0}, {"axisDirY", 1.0}};
    doc.addFeature(rolled);
    const auto built = ctrl3d::geom::buildModel(*kernel, doc);
    REQUIRE(built.errors.empty());
    REQUIRE_FALSE(built.shape.isNull());
    std::string reason;
    const auto unfolded = kernel->unfoldSheet(built.shape, 0.5, reason);
    INFO(reason);
    REQUIRE(unfolded);
    CHECK(unfolded->thickness == Approx(2.0));
    CHECK_FALSE(unfolded->drawing.overlapping);
    // As long as its neutral layer: a third of a turn at radius 51.
    const double length = 2.0 * kPi / 3.0 * 51.0;
    CHECK(area(unfolded->drawing.outlines[0]) == Approx(length * 40.0).epsilon(1e-6));
    REQUIRE(unfolded->drawing.bends.size() == 1);
    CHECK(unfolded->drawing.bends[0].angle == Approx(120.0));
    CHECK(unfolded->drawing.bends[0].radius == Approx(50.0));

    // A whole tube has no edge to start from.
    Document tube;
    const FeatureId ringId = tube.addFeature(sketchOf({{50, 0}, {52, 0}, {52, 40}, {50, 40}}, true));
    rolled.sketches = {ringId};
    rolled.params["angle"] = 360.0;
    tube.addFeature(rolled);
    const auto whole = ctrl3d::geom::buildModel(*kernel, tube);
    REQUIRE_FALSE(whole.shape.isNull());
    CHECK_FALSE(kernel->unfoldSheet(whole.shape, 0.5, reason));
}

TEST_CASE("A rolled cone develops into a piece of a ring", "[sheetmetal]") {
    const auto kernel = ctrl3d::geom::createKernel();
    if (!kernel->isExact()) {
        return;
    }
    // Half a funnel: its inner face goes from radius 30 to 50 over a height of 40; the sheet, 2 thick, lies outside it.
    const double nx = 40.0 / std::hypot(20.0, 40.0), ny = -20.0 / std::hypot(20.0, 40.0);
    Document doc;
    const FeatureId sketchId = doc.addFeature(
        sketchOf({{30, 0}, {30 + 2 * nx, 2 * ny}, {50 + 2 * nx, 40 + 2 * ny}, {50, 40}}, true));
    Feature rolled;
    rolled.type = FeatureType::Revolve;
    rolled.sketches = {sketchId};
    rolled.params = {{"angle", 180.0}, {"axisX", 0.0}, {"axisY", 0.0}, {"axisDirX", 0.0}, {"axisDirY", 1.0}};
    doc.addFeature(rolled);
    const auto built = ctrl3d::geom::buildModel(*kernel, doc);
    REQUIRE(built.errors.empty());
    REQUIRE_FALSE(built.shape.isNull());
    std::string reason;
    const auto unfolded = kernel->unfoldSheet(built.shape, 0.5, reason);
    INFO(reason);
    REQUIRE(unfolded);
    CHECK(unfolded->thickness == Approx(2.0).epsilon(1e-6));
    // Developing keeps the area of the neutral layer: half the side of a cone between radii
    // 30 + nx and 50 + nx, slant length sqrt(20^2 + 40^2).
    const double side = kPi * ((30.0 + nx) + (50.0 + nx)) * std::hypot(20.0, 40.0) / 2.0;
    CHECK(area(unfolded->drawing.outlines[0]) == Approx(side).epsilon(2e-3));
    // And the sheet its volume.
    CHECK(area(unfolded->drawing.outlines[0]) * 2.0 == Approx(kernel->volume(built.shape)).epsilon(2e-3));

    // Through the flat pattern feature too.
    Feature flat;
    flat.type = FeatureType::FlatPattern;
    flat.params = {{"kFactor", 0.5}};
    doc.addFeature(flat);
    const auto result = ctrl3d::geom::buildModel(*kernel, doc);
    CHECK(result.errors.empty());
    CHECK(kernel->volume(result.shape) == Approx(side * 2.0).epsilon(2e-3));
}

TEST_CASE("A pattern of holes is in the flat sheet, every one of them", "[sheetmetal]") {
    const auto kernel = ctrl3d::geom::createKernel();
    Document doc;
    const FeatureId outlineId = doc.addFeature(sketchOf({{0, 0}, {120, 0}, {120, 80}, {0, 80}}, true));
    Feature plate;
    plate.type = FeatureType::BaseFlange;
    plate.sketches = {outlineId};
    plate.params = {{"thickness", 2.0}, {"kFactor", 0.5}};
    doc.addFeature(plate);
    Feature wall;
    wall.type = FeatureType::EdgeFlange;
    wall.params = {{"ax", 120.0}, {"ay", 0.0}, {"bx", 120.0}, {"by", 80.0}, {"height", 30.0}, {"radius", 2.0}};
    doc.addFeature(wall);
    Feature holeSketch;
    holeSketch.type = FeatureType::Sketch;
    holeSketch.sketch = Sketch{};
    holeSketch.sketch->circles.push_back({{20.0, 20.0}, 4.0});
    const FeatureId holeId = doc.addFeature(holeSketch);
    Feature cut;
    cut.type = FeatureType::Cut;
    cut.sketches = {holeId};
    cut.params = {{"depth", 5.0}, {"through", 1.0}};
    const FeatureId cutId = doc.addFeature(cut);
    Feature pattern;
    pattern.type = FeatureType::LinearPattern;
    pattern.sources = {cutId};
    pattern.params = {{"count", 4.0}, {"spacing", 20.0}, {"dirX", 1.0}, {"dirY", 0.0}, {"dirZ", 0.0}};
    doc.addFeature(pattern);

    // The sheet's own unfolding lays every instance out itself: nothing is missing, and it
    // does not need the kernel for it.
    const auto own = ctrl3d::geom::flatPatternOf(doc);
    REQUIRE(own);
    CHECK(own->missed == 0);
    REQUIRE(own->outlines.size() == 5);
    for (std::size_t i = 1; i < own->outlines.size(); ++i) {
        CHECK(own->outlines[i].isCircle);
        CHECK(own->outlines[i].radius == Approx(4.0));
        CHECK(own->outlines[i].center.x == Approx(20.0 + 20.0 * static_cast<double>(i - 1)));
    }
    if (!kernel->isExact()) {
        return;
    }
    const auto bent = ctrl3d::geom::buildModel(*kernel, doc);
    REQUIRE(bent.errors.empty());
    const auto sheet = ctrl3d::geom::flatSheetOf(*kernel, doc);
    REQUIRE(sheet);
    CHECK_FALSE(sheet->fromBody);
    REQUIRE(sheet->drawing.outlines.size() == 5);
    // And the flat pattern in the tree shows them, without an error.
    Feature flat;
    flat.type = FeatureType::FlatPattern;
    doc.addFeature(flat);
    const auto rolled = ctrl3d::geom::buildModel(*kernel, doc);
    CHECK(rolled.errors.empty());
    CHECK(kernel->volume(rolled.shape) == Approx(kernel->volume(bent.shape)).epsilon(1e-6));
}

TEST_CASE("A plain plate with a pattern of holes exports every hole", "[sheetmetal]") {
    const auto kernel = ctrl3d::geom::createKernel();
    if (!kernel->isExact()) {
        return;
    }
    Document doc;
    const FeatureId outlineId = doc.addFeature(sketchOf({{0, 0}, {120, 0}, {120, 80}, {0, 80}}, true));
    Feature plate;
    plate.type = FeatureType::BaseFlange;
    plate.sketches = {outlineId};
    plate.params = {{"thickness", 2.0}};
    doc.addFeature(plate);
    Feature holeSketch;
    holeSketch.type = FeatureType::Sketch;
    holeSketch.sketch = Sketch{};
    holeSketch.sketch->circles.push_back({{20.0, 20.0}, 4.0});
    const FeatureId holeId = doc.addFeature(holeSketch);
    Feature cut;
    cut.type = FeatureType::Cut;
    cut.sketches = {holeId};
    cut.params = {{"depth", 5.0}, {"through", 1.0}};
    const FeatureId cutId = doc.addFeature(cut);
    Feature pattern;
    pattern.type = FeatureType::LinearPattern;
    pattern.sources = {cutId};
    pattern.params = {{"count", 5.0}, {"spacing", 20.0}, {"dirX", 1.0}, {"dirY", 0.0}, {"dirZ", 0.0}};
    doc.addFeature(pattern);
    const auto sheet = ctrl3d::geom::flatSheetOf(*kernel, doc);
    REQUIRE(sheet);
    CHECK(sheet->drawing.bendLines.empty());
    CHECK(area(sheet->drawing.outlines[0]) == Approx(9600.0));
    CHECK(sheet->drawing.outlines.size() == 6);
    // A block is still no sheet for the kernel on its own.
    std::string reason;
    CHECK_FALSE(kernel->unfoldSheet(kernel->makeBox(10, 20, 30), 0.44, reason));
}

TEST_CASE("Many holes cut at once give the same body as one by one", "[kernel]") {
    const auto kernel = ctrl3d::geom::createKernel();
    if (!kernel->isExact()) {
        return;
    }
    const ctrl3d::geom::Shape block = kernel->makeBox(120.0, 80.0, 5.0);
    ctrl3d::core::Profile hole;
    hole.outer.isCircle = true;
    hole.outer.radius = 3.0;
    std::vector<ctrl3d::geom::Shape> tools;
    const ctrl3d::core::SketchFrame frame;
    for (int i = 0; i < 9; ++i) {
        hole.outer.center = {10.0 + 10.0 * i, 20.0};
        tools.push_back(kernel->extrude({hole}, frame, -1.0, 10.0));
    }
    ctrl3d::geom::Shape one = block;
    for (const auto& tool : tools) {
        one = kernel->cut(one, tool);
    }
    const ctrl3d::geom::Shape all = kernel->cutAll(block, tools);
    REQUIRE_FALSE(all.isNull());
    CHECK(kernel->volume(all) == Approx(kernel->volume(one)).epsilon(1e-9));
    // The edges come out in the same order, so features that name edges by number still find them.
    const auto a = kernel->tessellate(one), b = kernel->tessellate(all);
    REQUIRE(a.edges.size() == b.edges.size());
    for (std::size_t i = 0; i < a.edges.size(); ++i) {
        REQUIRE(a.edges[i].size() >= 3);
        REQUIRE(b.edges[i].size() >= 3);
        CHECK(a.edges[i][0] == Approx(b.edges[i][0]).margin(1e-3));
        CHECK(a.edges[i][1] == Approx(b.edges[i][1]).margin(1e-3));
        CHECK(a.edges[i][2] == Approx(b.edges[i][2]).margin(1e-3));
    }
    CHECK(kernel->fuseAll(block, {}).isNull() == false);
}

TEST_CASE("What is made on the flat sheet follows the flat pattern and stays off the bent part", "[sheetmetal]") {
    Document doc;
    const FeatureId outlineId = doc.addFeature(sketchOf({{0, 0}, {100, 0}, {100, 60}, {0, 60}}, true));
    Feature plate;
    plate.type = FeatureType::BaseFlange;
    plate.sketches = {outlineId};
    plate.params = {{"thickness", 2.0}};
    doc.addFeature(plate);
    Feature wall;
    wall.type = FeatureType::EdgeFlange;
    wall.params = {{"ax", 100.0}, {"ay", 0.0}, {"bx", 100.0}, {"by", 60.0}, {"height", 30.0}, {"radius", 2.0}};
    doc.addFeature(wall);
    Feature flat;
    flat.type = FeatureType::FlatPattern;
    const FeatureId flatId = doc.addFeature(flat);

    // Shown flat: a hole drawn where the wall lies rolled out.
    Feature drawn;
    drawn.type = FeatureType::Sketch;
    drawn.sketch = Sketch{};
    drawn.sketch->circles.push_back({{118.0, 30.0}, 4.0});
    const FeatureId holeSketch = doc.addFeature(drawn);
    Feature cut;
    cut.type = FeatureType::Cut;
    cut.sketches = {holeSketch};
    cut.params = {{"depth", 5.0}, {"through", 1.0}};
    const FeatureId cutId = doc.addFeature(cut);
    CHECK(doc.find(cutId)->params.count(kParamOnFlat) == 1);
    CHECK(*doc.indexOf(cutId) > *doc.indexOf(flatId));

    // Bent again: a second wall belongs to the bent part and goes before the flat pattern.
    doc.setSuppressed(flatId, true);
    Feature second;
    second.type = FeatureType::EdgeFlange;
    second.params = {{"ax", 0.0}, {"ay", 0.0}, {"bx", 0.0}, {"by", 60.0}, {"height", 20.0}, {"radius", 2.0}};
    const FeatureId secondId = doc.addFeature(second);
    CHECK(doc.find(secondId)->params.count(kParamOnFlat) == 0);
    CHECK(*doc.indexOf(secondId) < *doc.indexOf(flatId));
    // And so does a wall added while the sheet is shown flat.
    doc.setSuppressed(flatId, false);
    Feature third;
    third.type = FeatureType::EdgeFlange;
    third.params = {{"ax", 0.0}, {"ay", 60.0}, {"bx", 100.0}, {"by", 60.0}, {"height", 10.0}, {"radius", 2.0}};
    const FeatureId thirdId = doc.addFeature(third);
    CHECK(*doc.indexOf(thirdId) < *doc.indexOf(flatId));
    CHECK(doc.removeFeature(thirdId));

    const auto kernel = ctrl3d::geom::createKernel();
    if (!kernel->isExact()) {
        return;
    }
    const double pi = 3.14159265358979323846;
    // Flat: the hole is in the body and in the drawing for the laser.
    const auto shown = ctrl3d::geom::buildModel(*kernel, doc);
    CHECK(shown.errors.empty());
    const auto sheet = ctrl3d::geom::flatSheetOf(*kernel, doc);
    REQUIRE(sheet);
    REQUIRE(sheet->drawing.outlines.size() == 2);
    CHECK(sheet->drawing.missed == 0);
    CHECK(sheet->drawing.bendCount() == 2);
    CHECK(sheet->drawing.outlines[1].isCircle);
    CHECK(sheet->drawing.outlines[1].radius == Approx(4.0));
    CHECK(sheet->drawing.outlines[1].center.x == Approx(118.0));
    CHECK(sheet->drawing.outlines[1].center.y == Approx(30.0));
    Document without = doc;
    without.setSuppressed(cutId, true);
    const auto whole = ctrl3d::geom::buildModel(*kernel, without);
    CHECK(kernel->volume(whole.shape) - kernel->volume(shown.shape) == Approx(pi * 16.0 * 2.0).epsilon(1e-6));

    // Bent: the cut is made in the wall it lay on when flat; the drawing still has the hole.
    doc.setSuppressed(flatId, true);
    without.setSuppressed(flatId, true);
    const auto bent = ctrl3d::geom::buildModel(*kernel, doc);
    CHECK(bent.errors.empty());
    CHECK(kernel->volume(ctrl3d::geom::buildModel(*kernel, without).shape) - kernel->volume(bent.shape) ==
          Approx(pi * 16.0 * 2.0).epsilon(1e-5));
    const auto again = ctrl3d::geom::flatSheetOf(*kernel, doc);
    REQUIRE(again);
    CHECK(again->drawing.outlines.size() == 2);
}

TEST_CASE("A file from before: what follows its flat pattern goes before it", "[sheetmetal]") {
    std::vector<Feature> features;
    Feature plate;
    plate.id = 10;
    plate.type = FeatureType::BaseFlange;
    Feature flat;
    flat.id = 11;
    flat.type = FeatureType::FlatPattern;
    Feature wall;
    wall.id = 12;
    wall.type = FeatureType::EdgeFlange;
    Feature onFlat;
    onFlat.id = 13;
    onFlat.type = FeatureType::Cut;
    onFlat.params[kParamOnFlat] = 1.0;
    features = {plate, flat, wall, onFlat};
    Document doc;
    REQUIRE(doc.restore(features));
    CHECK(*doc.indexOf(12) < *doc.indexOf(11));
    CHECK(*doc.indexOf(11) < *doc.indexOf(13));
}

TEST_CASE("Gussets stiffen the bend of a wall and are marked in the flat sheet", "[sheetmetal]") {
    Document doc;
    const FeatureId outlineId = doc.addFeature(sketchOf({{0, 0}, {100, 0}, {100, 60}, {0, 60}}, true));
    Feature plate;
    plate.type = FeatureType::BaseFlange;
    plate.sketches = {outlineId};
    plate.params = {{"thickness", 2.0}};
    doc.addFeature(plate);
    Feature wall;
    wall.type = FeatureType::EdgeFlange;
    wall.params = {{"ax", 100.0}, {"ay", 0.0}, {"bx", 100.0}, {"by", 60.0}, {"height", 30.0}, {"radius", 2.0}};
    Document plain = doc;
    plain.addFeature(wall);
    wall.params["gussets"] = 3.0;
    wall.params["gussetWidth"] = 4.0;
    wall.params["gussetDepth"] = 10.0;
    const FeatureId wallId = doc.addFeature(wall);

    // The flat sheet is that of the plain wall, with a mark across the bend for each gusset.
    const auto drawing = ctrl3d::geom::flatPatternOf(doc);
    const auto same = ctrl3d::geom::flatPatternOf(plain);
    REQUIRE(drawing);
    REQUIRE(same);
    CHECK(drawing->forms.size() == 3);
    CHECK(same->forms.empty());
    CHECK(drawing->bendCount() == 1);
    REQUIRE(drawing->outlines.size() == same->outlines.size());

    const auto kernel = ctrl3d::geom::createKernel();
    if (!kernel->isExact()) {
        return;
    }
    // Too deep for the wall, or too many for its length: refused with the reason.
    Document deep = doc;
    auto params = deep.find(wallId)->params;
    params["gussetDepth"] = 40.0;
    deep.setParams(wallId, params);
    CHECK(ctrl3d::geom::buildModel(*kernel, deep).errors.size() == 1);
    params["gussetDepth"] = 10.0;
    params["gussets"] = 20.0;
    deep.setParams(wallId, params);
    CHECK(ctrl3d::geom::buildModel(*kernel, deep).errors.size() == 1);
    const double pi = 3.14159265358979323846;
    const auto built = ctrl3d::geom::buildModel(*kernel, doc);
    const auto without = ctrl3d::geom::buildModel(*kernel, plain);
    CHECK(built.errors.empty());
    // Each fills the corner between the plate, the bend and the wall: a triangle with legs of
    // 10 less what the round inside of the bend leaves of its corner.
    const double section = 50.0 - (4.0 - pi);
    CHECK(kernel->volume(built.shape) - kernel->volume(without.shape) == Approx(3.0 * 4.0 * section).epsilon(1e-6));

    // Rolled out, the sheet is the same as without them.
    Feature flat;
    flat.type = FeatureType::FlatPattern;
    doc.addFeature(flat);
    plain.addFeature(flat);
    const auto rolled = ctrl3d::geom::buildModel(*kernel, doc);
    CHECK(rolled.errors.empty());
    CHECK(kernel->volume(rolled.shape) == Approx(kernel->volume(ctrl3d::geom::buildModel(*kernel, plain).shape)));
    // And so it is when the body itself has to be unfolded (a hole pattern makes it so).
    const auto sheet = ctrl3d::geom::flatSheetOf(*kernel, doc);
    REQUIRE(sheet);
    CHECK(sheet->drawing.forms.size() == 3);
}

TEST_CASE("A form with an edge radius is a rounded dimple of the same sheet", "[sheetmetal]") {
    const auto kernel = ctrl3d::geom::createKernel();
    if (!kernel->isExact()) {
        return;
    }
    const auto pressed = [&](double radius, bool round) {
        Document doc;
        const FeatureId outlineId = doc.addFeature(sketchOf({{0, 0}, {100, 0}, {100, 60}, {0, 60}}, true));
        Feature plate;
        plate.type = FeatureType::BaseFlange;
        plate.sketches = {outlineId};
        plate.params = {{"thickness", 2.0}};
        doc.addFeature(plate);
        Feature drawn = round ? Feature{} : sketchOf({{30, 20}, {70, 20}, {70, 40}, {30, 40}}, true);
        if (round) {
            drawn.type = FeatureType::Sketch;
            drawn.sketch = Sketch{};
            drawn.sketch->circles.push_back({{50.0, 30.0}, 10.0});
        }
        const FeatureId shapeId = doc.addFeature(drawn);
        Feature form;
        form.type = FeatureType::Form;
        form.sketches = {shapeId};
        form.params = {{"depth", 5.0}};
        if (radius > 0.0) {
            form.params["radius"] = radius;
        }
        doc.addFeature(form);
        return doc;
    };
    for (const bool round : {true, false}) {
        const auto sharp = ctrl3d::geom::buildModel(*kernel, pressed(0.0, round));
        const auto soft = ctrl3d::geom::buildModel(*kernel, pressed(2.0, round));
        REQUIRE(sharp.errors.empty());
        REQUIRE(soft.errors.empty());
        // Rounding takes a little off the corners of the bottom, and no more than that.
        const double less = kernel->volume(sharp.shape) - kernel->volume(soft.shape);
        CHECK(less > 0.0);
        CHECK(less < 0.2 * (kernel->volume(sharp.shape) - 100.0 * 60.0 * 2.0 + 1.0) + 150.0);
        // Still one closed body with the form marked in the flat sheet.
        CHECK(kernel->properties(soft.shape).volume == Approx(kernel->volume(soft.shape)));
        const auto sheet = ctrl3d::geom::flatSheetOf(*kernel, pressed(2.0, round));
        REQUIRE(sheet);
        CHECK(sheet->drawing.forms.size() == 1);
        CHECK(sheet->drawing.outlines.size() == 1);
    }
    // As deep as it is round leaves no wall: refused.
    CHECK(ctrl3d::geom::buildModel(*kernel, pressed(5.0, true)).errors.size() == 1);
}

namespace {
// A 100 x 60 plate 2 thick with a wall on its x = 100 side, and what 'more' adds to it.
Document plateWithWall() {
    Document doc;
    const FeatureId outlineId = doc.addFeature(sketchOf({{0, 0}, {100, 0}, {100, 60}, {0, 60}}, true));
    Feature plate;
    plate.type = FeatureType::BaseFlange;
    plate.sketches = {outlineId};
    plate.params = {{"thickness", 2.0}};
    doc.addFeature(plate);
    Feature wall;
    wall.type = FeatureType::EdgeFlange;
    wall.params = {{"ax", 100.0}, {"ay", 0.0}, {"bx", 100.0}, {"by", 60.0}, {"height", 30.0}, {"radius", 2.0}};
    doc.addFeature(wall);
    return doc;
}

FeatureId withFeature(Document& doc, FeatureType type, const std::vector<ctrl3d::core::Point2>& outline,
                      std::map<std::string, double> params) {
    const FeatureId sketchId = doc.addFeature(sketchOf(outline, true));
    Feature feature;
    feature.type = type;
    feature.sketches = {sketchId};
    feature.params = std::move(params);
    return doc.addFeature(feature);
}

double sheetArea(const ctrl3d::core::FlatDrawing& drawing) {
    double largest = 0.0, total = 0.0;
    for (const auto& loop : drawing.outlines) {
        const double size = std::abs(ctrl3d::core::area(loop));
        largest = std::max(largest, size);
        total += size;
    }
    return 2.0 * largest - total;
}
}  // namespace

TEST_CASE("Cuts over the edge of the sheet and cuts that miss it", "[sheetmetal]") {
    const auto kernel = ctrl3d::geom::createKernel();
    if (!kernel->isExact()) {
        return;
    }
    const auto plain = ctrl3d::geom::flatSheetOf(*kernel, plateWithWall());
    REQUIRE(plain);
    const double whole = sheetArea(plain->drawing);

    // A notch drawn across the edge is part of the outline, not a loop lying over it.
    Document notched = plateWithWall();
    withFeature(notched, FeatureType::Cut, {{40, -10}, {60, -10}, {60, 10}, {40, 10}}, {{"depth", 5.0}, {"through", 1.0}});
    CHECK(ctrl3d::geom::buildModel(*kernel, notched).errors.empty());
    const auto notch = ctrl3d::geom::flatSheetOf(*kernel, notched);
    REQUIRE(notch);
    CHECK(notch->drawing.outlines.size() == 1);
    CHECK(notch->drawing.missed == 0);
    CHECK(sheetArea(notch->drawing) == Approx(whole - 20.0 * 10.0).epsilon(1e-6));

    // So is a corner cut off with its ends on the outline.
    Document cornered = plateWithWall();
    withFeature(cornered, FeatureType::Cut, {{0, 0}, {15, 0}, {0, 15}}, {{"depth", 5.0}, {"through", 1.0}});
    const auto corner = ctrl3d::geom::flatSheetOf(*kernel, cornered);
    REQUIRE(corner);
    CHECK(corner->drawing.outlines.size() == 1);
    CHECK(sheetArea(corner->drawing) == Approx(whole - 112.5).epsilon(1e-6));

    // A cut that misses the body says so, and leaves nothing in the drawing for the laser.
    Document missed = plateWithWall();
    withFeature(missed, FeatureType::Cut, {{300, 300}, {310, 300}, {310, 310}, {300, 310}}, {{"depth", 5.0}, {"through", 1.0}});
    const auto built = ctrl3d::geom::buildModel(*kernel, missed);
    REQUIRE(built.errors.size() == 1);
    CHECK(built.errors[0].find("removes nothing") != std::string::npos);
    const auto apart = ctrl3d::geom::flatSheetOf(*kernel, missed);
    REQUIRE(apart);
    CHECK(apart->drawing.outlines.size() == 1);
    CHECK(sheetArea(apart->drawing) == Approx(whole).epsilon(1e-9));
}

TEST_CASE("Material added to the sheet: a tab in its plane unfolds, a block beside it is reported", "[sheetmetal]") {
    const auto kernel = ctrl3d::geom::createKernel();
    if (!kernel->isExact()) {
        return;
    }
    const auto plain = ctrl3d::geom::flatSheetOf(*kernel, plateWithWall());
    REQUIRE(plain);
    const double whole = sheetArea(plain->drawing);
    int inPlane = 0, beside = 0;
    for (const double flip : {0.0, 1.0}) {
        Document doc = plateWithWall();
        withFeature(doc, FeatureType::Extrude, {{40, -15}, {60, -15}, {60, 0}, {40, 0}}, {{"depth", 2.0}, {"flip", flip}});
        CHECK(ctrl3d::geom::buildModel(*kernel, doc).errors.empty());
        const auto sheet = ctrl3d::geom::flatSheetOf(*kernel, doc);
        REQUIRE(sheet);
        if (sheet->drawing.partial) {
            // Beside the sheet: not in the flat pattern, and it says so.
            ++beside;
            CHECK(sheetArea(sheet->drawing) == Approx(whole).epsilon(1e-6));
        } else {
            ++inPlane;
            CHECK(sheetArea(sheet->drawing) == Approx(whole + 20.0 * 15.0).epsilon(1e-6));
        }
    }
    CHECK(inPlane == 1);
    CHECK(beside == 1);
    CHECK_FALSE(plain->drawing.partial);
}

TEST_CASE("Two walls in an inner corner of the plate are told apart from a wall in the sheet", "[sheetmetal]") {
    const auto kernel = ctrl3d::geom::createKernel();
    if (!kernel->isExact()) {
        return;
    }
    const auto corner = [&](double gap) {
        Document doc;
        const FeatureId outlineId =
            doc.addFeature(sketchOf({{0, 0}, {120, 0}, {120, 40}, {60, 40}, {60, 80}, {0, 80}}, true));
        Feature plate;
        plate.type = FeatureType::BaseFlange;
        plate.sketches = {outlineId};
        plate.params = {{"thickness", 1.5}};
        doc.addFeature(plate);
        Feature first;
        first.type = FeatureType::EdgeFlange;
        first.params = {{"ax", 120.0}, {"ay", 40.0}, {"bx", 60.0}, {"by", 40.0}, {"height", 15.0}, {"radius", 1.5}};
        doc.addFeature(first);
        Feature second;
        second.type = FeatureType::EdgeFlange;
        second.params = {{"ax", 60.0}, {"ay", 40.0}, {"bx", 60.0}, {"by", 80.0}, {"height", 15.0}, {"radius", 1.5},
                         {"start", gap}};
        doc.addFeature(second);
        return doc;
    };
    const auto crowded = ctrl3d::geom::buildModel(*kernel, corner(0.0));
    REQUIRE(crowded.errors.size() == 1);
    CHECK(crowded.errors[0].find("inner corner") != std::string::npos);
    const auto over = ctrl3d::geom::flatSheetOf(*kernel, corner(0.0));
    REQUIRE(over);
    CHECK(over->drawing.overlapping);
    // With a gap as long as the other wall is high the part can be cut and bent.
    CHECK(ctrl3d::geom::buildModel(*kernel, corner(17.0)).errors.empty());
    const auto clear = ctrl3d::geom::flatSheetOf(*kernel, corner(17.0));
    REQUIRE(clear);
    CHECK_FALSE(clear->drawing.overlapping);
}

TEST_CASE("Walls on both sides of an inner corner give way to each other", "[sheetmetal]") {
    Document doc;
    const FeatureId outlineId = doc.addFeature(sketchOf({{0, 0}, {120, 0}, {120, 40}, {60, 40}, {60, 80}, {0, 80}}, true));
    Feature plate;
    plate.type = FeatureType::BaseFlange;
    plate.sketches = {outlineId};
    plate.params = {{"thickness", 1.5}};
    doc.addFeature(plate);
    Feature first;
    first.type = FeatureType::EdgeFlange;
    first.params = {{"ax", 120.0}, {"ay", 40.0}, {"bx", 60.0}, {"by", 40.0}, {"height", 15.0}, {"radius", 1.5}};
    const FeatureId firstId = doc.addFeature(first);

    // A wall on an outer corner next to it changes nothing.
    std::map<std::string, double> outer = {{"ax", 120.0}, {"ay", 0.0}, {"bx", 120.0}, {"by", 40.0}, {"height", 15.0}, {"radius", 1.5}};
    CHECK(ctrl3d::geom::mitreInnerCorners(doc, outer).empty());
    CHECK(outer.count("start") == 0);
    CHECK(outer.count("end") == 0);

    // The wall on the other side of the inner corner, given either way round.
    for (const bool reversed : {false, true}) {
        std::map<std::string, double> second = {{"height", 15.0}, {"radius", 1.5}};
        second["ax"] = 60.0;
        second["ay"] = reversed ? 80.0 : 40.0;
        second["bx"] = 60.0;
        second["by"] = reversed ? 40.0 : 80.0;
        const auto fixes = ctrl3d::geom::mitreInnerCorners(doc, second);
        REQUIRE(fixes.size() == 1);
        CHECK(fixes[0].wall == firstId);
        // What the bend takes up (a quarter turn of the neutral layer) and half a thickness, rounded up.
        const double gap = std::ceil(((1.5 + 0.44 * 1.5) * 3.14159265358979323846 / 2.0 + 0.75) * 100.0) / 100.0;
        CHECK(second.at("start") == Approx(gap));
        CHECK(second.at("mitreStart") == Approx(45.0));
        CHECK(second.count("end") == 0);
        CHECK(fixes[0].params.at("end") == Approx(gap));
        CHECK(fixes[0].params.at("mitreEnd") == Approx(45.0));
        CHECK(fixes[0].params.at("height") == Approx(15.0));

        const auto kernel = ctrl3d::geom::createKernel();
        if (!kernel->isExact()) {
            continue;
        }
        Document both = doc;
        both.setParams(firstId, fixes[0].params);
        Feature wall;
        wall.type = FeatureType::EdgeFlange;
        wall.params = second;
        both.addFeature(wall);
        CHECK(ctrl3d::geom::buildModel(*kernel, both).errors.empty());
        const auto sheet = ctrl3d::geom::flatSheetOf(*kernel, both);
        REQUIRE(sheet);
        CHECK_FALSE(sheet->drawing.overlapping);
        CHECK(sheet->drawing.bendCount() == 2);
    }

    // An end that has a gap of its own is left as it is.
    std::map<std::string, double> own = {{"ax", 60.0}, {"ay", 40.0}, {"bx", 60.0}, {"by", 80.0}, {"height", 15.0}, {"radius", 1.5}, {"start", 20.0}};
    CHECK(ctrl3d::geom::mitreInnerCorners(doc, own).empty());
    CHECK(own.at("start") == Approx(20.0));
}

TEST_CASE("Closed corners leave slits in the flat sheet, not an outline that doubles back", "[sheetmetal]") {
    Document doc;
    const FeatureId outlineId = doc.addFeature(sketchOf({{0, 0}, {120, 0}, {120, 80}, {0, 80}}, true));
    Feature plate;
    plate.type = FeatureType::BaseFlange;
    plate.sketches = {outlineId};
    plate.params = {{"thickness", 1.5}};
    doc.addFeature(plate);
    const double corners[4][4] = {{0, 0, 120, 0}, {120, 0, 120, 80}, {120, 80, 0, 80}, {0, 80, 0, 0}};
    for (const auto& side : corners) {
        Feature wall;
        wall.type = FeatureType::EdgeFlange;
        wall.params = {{"ax", side[0]}, {"ay", side[1]}, {"bx", side[2]}, {"by", side[3]},
                       {"height", 20.0}, {"radius", 1.5}, {"closeCorners", 1.0}};
        doc.addFeature(wall);
    }
    const auto drawing = ctrl3d::geom::flatPatternOf(doc);
    REQUIRE(drawing);
    REQUIRE(drawing->outlines.size() == 1);
    CHECK(drawing->rips.size() == 4);
    // No corner of the outline turns straight back on itself.
    const auto& points = drawing->outlines[0].points;
    for (std::size_t i = 0; i < points.size(); ++i) {
        const auto& prev = points[(i + points.size() - 1) % points.size()];
        const auto& cur = points[i];
        const auto& next = points[(i + 1) % points.size()];
        const double cross = (cur.x - prev.x) * (next.y - cur.y) - (cur.y - prev.y) * (next.x - cur.x);
        const double along = (cur.x - prev.x) * (next.x - cur.x) + (cur.y - prev.y) * (next.y - cur.y);
        CHECK_FALSE((std::abs(cross) < 1e-9 && along < 0.0));
    }
    // Each slit is as long as a closed corner reaches: the bend radius and the thickness.
    for (const auto& slit : drawing->rips) {
        CHECK(std::hypot(slit[1].x - slit[0].x, slit[1].y - slit[0].y) == Approx(3.0));
    }
}

TEST_CASE("The sheet laid out from its features and the body unfolded by the kernel agree", "[sheetmetal]") {
    const auto kernel = ctrl3d::geom::createKernel();
    if (!kernel->isExact()) {
        return;
    }
    Document doc = plateWithWall();
    Feature back;
    back.type = FeatureType::EdgeFlange;
    back.params = {{"ax", 0.0}, {"ay", 60.0}, {"bx", 0.0}, {"by", 0.0}, {"height", 18.0}, {"radius", 3.0}, {"angle", 60.0}};
    doc.addFeature(back);
    withFeature(doc, FeatureType::Cut, {{20, 20}, {35, 20}, {35, 30}, {20, 30}}, {{"depth", 5.0}, {"through", 1.0}});
    const auto own = ctrl3d::geom::flatSheetOf(*kernel, doc);
    const auto body = ctrl3d::geom::flatSheetOf(*kernel, doc, nullptr, true);
    REQUIRE(own);
    REQUIRE(body);
    CHECK_FALSE(own->fromBody);
    CHECK(body->fromBody);
    CHECK_FALSE(body->drawing.partial);
    CHECK(sheetArea(body->drawing) == Approx(sheetArea(own->drawing)).epsilon(1e-6));
    CHECK(body->drawing.outlines.size() == own->drawing.outlines.size());
    REQUIRE(body->drawing.bendCount() == own->drawing.bendCount());
    // The bend lines are as long and as far apart either way.
    const auto apart = [](const ctrl3d::core::FlatDrawing& drawing) {
        const auto& a = drawing.bendLines[0];
        const auto& b = drawing.bendLines[1];
        return std::hypot((a[0].x + a[1].x - b[0].x - b[1].x) / 2.0, (a[0].y + a[1].y - b[0].y - b[1].y) / 2.0);
    };
    REQUIRE(own->drawing.bendLines.size() == 2);
    REQUIRE(body->drawing.bendLines.size() == 2);
    CHECK(apart(body->drawing) == Approx(apart(own->drawing)).epsilon(1e-6));
}

TEST_CASE("Mitred lips that meet in a corner stay two pieces when the body is unfolded", "[sheetmetal]") {
    const auto kernel = ctrl3d::geom::createKernel();
    if (!kernel->isExact()) {
        return;
    }
    Document doc;
    const FeatureId outlineId = doc.addFeature(sketchOf({{0, 0}, {120, 0}, {120, 80}, {0, 80}}, true));
    Feature plate;
    plate.type = FeatureType::BaseFlange;
    plate.sketches = {outlineId};
    plate.params = {{"thickness", 2.0}};
    doc.addFeature(plate);
    Feature front;
    front.type = FeatureType::EdgeFlange;
    front.params = {{"ax", 0.0}, {"ay", 0.0}, {"bx", 120.0}, {"by", 0.0}, {"height", 25.0}, {"radius", 2.0}};
    const FeatureId frontId = doc.addFeature(front);
    Feature side;
    side.type = FeatureType::EdgeFlange;
    side.params = {{"ax", 120.0}, {"ay", 0.0}, {"bx", 120.0}, {"by", 80.0}, {"height", 25.0}, {"radius", 2.0}};
    const FeatureId sideId = doc.addFeature(side);
    Feature lip;
    lip.type = FeatureType::EdgeFlange;
    lip.params = {{"parent", static_cast<double>(frontId)}, {"height", 10.0}, {"radius", 2.0}, {"mitreEnd", 45.0}};
    doc.addFeature(lip);
    lip.params = {{"parent", static_cast<double>(sideId)}, {"height", 10.0}, {"radius", 2.0}, {"mitreStart", 45.0}};
    doc.addFeature(lip);

    const auto own = ctrl3d::geom::flatSheetOf(*kernel, doc);
    const auto body = ctrl3d::geom::flatSheetOf(*kernel, doc, nullptr, true);
    REQUIRE(own);
    REQUIRE(body);
    REQUIRE(body->fromBody);
    CHECK(body->drawing.missed == 0);
    REQUIRE(own->drawing.outlines.size() == 1);
    REQUIRE(body->drawing.outlines.size() == 1);
    // The same outline: as large, and as long round (the lips are parted by a hair of slant).
    CHECK(sheetArea(body->drawing) == Approx(sheetArea(own->drawing)).margin(0.05));
    const auto round = [](const ctrl3d::core::Loop& loop) {
        double length = 0.0;
        for (std::size_t i = 0; i < loop.points.size(); ++i) {
            const auto& a = loop.points[i];
            const auto& b = loop.points[(i + 1) % loop.points.size()];
            length += std::hypot(b.x - a.x, b.y - a.y);
        }
        return length;
    };
    CHECK(round(body->drawing.outlines[0]) == Approx(round(own->drawing.outlines[0])).margin(0.1));

    // With a pattern of holes the body is what gets unfolded: the holes are there and the lips where they belong.
    const FeatureId holeId = withFeature(doc, FeatureType::Cut, {{17, 17}, {23, 17}, {23, 23}, {17, 23}}, {{"depth", 5.0}, {"through", 1.0}});
    Feature pattern;
    pattern.type = FeatureType::LinearPattern;
    pattern.sources = {holeId};
    pattern.params = {{"dirX", 1.0}, {"dirY", 0.0}, {"dirZ", 0.0}, {"count", 4.0}, {"spacing", 20.0}};
    doc.addFeature(pattern);
    const auto holed = ctrl3d::geom::flatSheetOf(*kernel, doc);
    REQUIRE(holed);
    if (holed->drawing.outlines.size() == 5) {
        CHECK(holed->drawing.missed == 0);
        CHECK(sheetArea(holed->drawing) == Approx(sheetArea(own->drawing) - 4.0 * 36.0).margin(0.05));
        CHECK(round(holed->drawing.outlines[0]) == Approx(round(own->drawing.outlines[0])).margin(0.1));
    } else {
        // The pattern's parameters are not what this test takes them to be.
        CHECK(holed->drawing.outlines.size() == 5);
    }
}

TEST_CASE("Hems that meet in an outer corner are mitred so that they do not lie on each other", "[sheetmetal]") {
    Document doc;
    const FeatureId outlineId = doc.addFeature(sketchOf({{0, 0}, {120, 0}, {120, 80}, {0, 80}}, true));
    Feature plate;
    plate.type = FeatureType::BaseFlange;
    plate.sketches = {outlineId};
    plate.params = {{"thickness", 2.0}};
    doc.addFeature(plate);
    const double sides[4][4] = {{0, 0, 120, 0}, {120, 0, 120, 80}, {120, 80, 0, 80}, {0, 80, 0, 0}};
    const auto hemOn = [&](int side) {
        return std::map<std::string, double>{{"ax", sides[side][0]}, {"ay", sides[side][1]}, {"bx", sides[side][2]},
                                             {"by", sides[side][3]}, {"height", 8.0}, {"radius", 0.4}, {"angle", 180.0}};
    };
    Document plain = doc;
    std::vector<FeatureId> hems;
    for (int side = 0; side < 4; ++side) {
        Feature untouched;
        untouched.type = FeatureType::EdgeFlange;
        untouched.params = hemOn(side);
        plain.addFeature(untouched);

        std::map<std::string, double> params = hemOn(side);
        const auto fixes = ctrl3d::geom::mitreInnerCorners(doc, params);
        // The first has no neighbour yet, the last has one at each end.
        CHECK(fixes.size() == (side == 0 ? 0u : side == 3 ? 2u : 1u));
        for (const auto& fix : fixes) {
            CHECK(fix.hem);
            doc.setParams(fix.wall, fix.params);
        }
        // Mitres, and a hair of a gap where it meets an earlier hem: lying edge to edge the two
        // would be one piece in the body.
        for (const char* key : {"start", "end"}) {
            if (params.count(key) != 0) {
                CHECK(params.at(key) == Approx(0.1));
            }
        }
        CHECK(params.count("start") + params.count("end") == fixes.size());
        Feature hem;
        hem.type = FeatureType::EdgeFlange;
        hem.params = params;
        hems.push_back(doc.addFeature(hem));
    }
    for (const FeatureId id : hems) {
        CHECK(doc.find(id)->params.at("mitreStart") == Approx(45.0));
        CHECK(doc.find(id)->params.at("mitreEnd") == Approx(45.0));
    }
    // A hem folded the other way does not meet its neighbour, and a wall is not a hem.
    Document other = doc;
    other.removeFeature(hems[3]);
    std::map<std::string, double> down = hemOn(3);
    down["reverse"] = 1.0;
    CHECK(ctrl3d::geom::mitreInnerCorners(other, down).empty());
    std::map<std::string, double> wall = hemOn(3);
    wall["angle"] = 90.0;
    CHECK(ctrl3d::geom::mitreInnerCorners(other, wall).empty());

    const auto kernel = ctrl3d::geom::createKernel();
    if (!kernel->isExact()) {
        return;
    }
    CHECK(ctrl3d::geom::buildModel(*kernel, doc).errors.empty());
    CHECK_FALSE(ctrl3d::geom::buildModel(*kernel, plain).errors.empty());
    const auto sheet = ctrl3d::geom::flatSheetOf(*kernel, doc);
    REQUIRE(sheet);
    CHECK_FALSE(sheet->drawing.overlapping);
    CHECK(sheet->drawing.bendCount() == 4);
}

TEST_CASE("In an inner corner hems, slanted walls and walls set into the plate give way too", "[sheetmetal]") {
    const auto kernel = ctrl3d::geom::createKernel();
    const auto part = [&](std::map<std::string, double> more, std::map<std::string, double> moreOther) {
        Document doc;
        const FeatureId outlineId =
            doc.addFeature(sketchOf({{0, 0}, {120, 0}, {120, 40}, {60, 40}, {60, 80}, {0, 80}}, true));
        Feature plate;
        plate.type = FeatureType::BaseFlange;
        plate.sketches = {outlineId};
        plate.params = {{"thickness", 1.5}};
        doc.addFeature(plate);
        Feature first;
        first.type = FeatureType::EdgeFlange;
        first.params = {{"ax", 120.0}, {"ay", 40.0}, {"bx", 60.0}, {"by", 40.0}, {"height", 12.0}, {"radius", 1.5}};
        first.params.insert(more.begin(), more.end());
        for (const auto& [key, value] : more) {
            first.params[key] = value;
        }
        const FeatureId firstId = doc.addFeature(first);
        std::map<std::string, double> second = {{"ax", 60.0}, {"ay", 40.0}, {"bx", 60.0}, {"by", 80.0}, {"height", 12.0}, {"radius", 1.5}};
        for (const auto& [key, value] : moreOther) {
            second[key] = value;
        }
        const auto fixes = ctrl3d::geom::mitreInnerCorners(doc, second);
        REQUIRE(fixes.size() == 1);
        CHECK(fixes[0].wall == firstId);
        CHECK_FALSE(fixes[0].hem);
        CHECK(second.at("mitreStart") == Approx(45.0));
        CHECK(second.at("start") > 0.0);
        doc.setParams(firstId, fixes[0].params);
        Feature wall;
        wall.type = FeatureType::EdgeFlange;
        wall.params = second;
        doc.addFeature(wall);
        return doc;
    };
    const std::map<std::string, double> hem = {{"angle", 180.0}, {"radius", 0.3}};
    const std::map<std::string, double> slanted = {{"angle", 60.0}};
    const std::map<std::string, double> inside = {{"position", 1.0}};
    for (const auto& [a, b] : {std::pair{hem, hem}, std::pair{slanted, slanted}, std::pair{inside, inside},
                               std::pair{std::map<std::string, double>{}, hem}}) {
        const Document doc = part(a, b);
        if (!kernel->isExact()) {
            continue;
        }
        CHECK(ctrl3d::geom::buildModel(*kernel, doc).errors.empty());
        const auto sheet = ctrl3d::geom::flatSheetOf(*kernel, doc);
        REQUIRE(sheet);
        CHECK_FALSE(sheet->drawing.overlapping);
        CHECK(sheet->drawing.bendCount() == 2);
    }
}

TEST_CASE("A pattern of pressed shapes repeats them in the body and marks them in the flat sheet", "[sheetmetal]") {
    Document doc = plateWithWall();
    const FeatureId louver = withFeature(doc, FeatureType::Form, {{15, 8}, {45, 8}, {45, 14}, {15, 14}},
                                         {{"depth", 4.0}, {"louver", 1.0}});
    Document single = doc;
    Feature row;
    row.type = FeatureType::LinearPattern;
    row.sources = {louver};
    row.params = {{"dirX", 0.0}, {"dirY", 1.0}, {"dirZ", 0.0}, {"count", 4.0}, {"spacing", 12.0}};
    const FeatureId rowId = doc.addFeature(row);

    // The flat sheet keeps its outline; each louver is marked where it is pressed.
    const auto drawing = ctrl3d::geom::flatPatternOf(doc);
    const auto one = ctrl3d::geom::flatPatternOf(single);
    REQUIRE(drawing);
    REQUIRE(one);
    CHECK(one->forms.size() == 1);
    REQUIRE(drawing->forms.size() == 4);
    CHECK(drawing->missed == 0);
    CHECK(drawing->outlines.size() == 1);
    // The marks are the first one moved on by the spacing each time.
    for (std::size_t i = 1; i < 4; ++i) {
        const double dx = drawing->forms[i].points[0].x - drawing->forms[0].points[0].x;
        const double dy = drawing->forms[i].points[0].y - drawing->forms[0].points[0].y;
        CHECK(std::hypot(dx, dy) == Approx(12.0 * i));
    }

    const auto kernel = ctrl3d::geom::createKernel();
    if (!kernel->isExact()) {
        return;
    }
    const auto plain = ctrl3d::geom::buildModel(*kernel, plateWithWall());
    const auto once = ctrl3d::geom::buildModel(*kernel, single);
    const auto built = ctrl3d::geom::buildModel(*kernel, doc);
    CHECK(built.errors.empty());
    const double each = kernel->volume(once.shape) - kernel->volume(plain.shape);
    CHECK(each > 0.0);
    CHECK(kernel->volume(built.shape) - kernel->volume(plain.shape) == Approx(4.0 * each).epsilon(1e-6));

    // With holes repeated beside them the body is unfolded, without what is pressed into it:
    // the holes are in the drawing and the marks stay.
    const FeatureId hole = withFeature(doc, FeatureType::Cut, {{60, 8}, {66, 8}, {66, 14}, {60, 14}}, {{"depth", 5.0}, {"through", 1.0}});
    auto params = doc.find(rowId)->params;
    doc.removeFeature(rowId);
    Feature both;
    both.type = FeatureType::LinearPattern;
    both.sources = {louver, hole};
    both.params = params;
    doc.addFeature(both);
    CHECK(ctrl3d::geom::buildModel(*kernel, doc).errors.empty());
    const auto sheet = ctrl3d::geom::flatSheetOf(*kernel, doc);
    REQUIRE(sheet);
    CHECK(sheet->drawing.outlines.size() == 5);
    CHECK(sheet->drawing.forms.size() == 4);
    CHECK(sheet->drawing.missed == 0);
    CHECK_FALSE(sheet->drawing.partial);
}

TEST_CASE("A pattern of a pattern of pressed shapes marks every one of them", "[sheetmetal]") {
    Document doc = plateWithWall();
    const FeatureId dimple = withFeature(doc, FeatureType::Form, {{10, 8}, {18, 8}, {18, 16}, {10, 16}}, {{"depth", 3.0}});
    Feature row;
    row.type = FeatureType::LinearPattern;
    row.sources = {dimple};
    row.params = {{"dirX", 1.0}, {"dirY", 0.0}, {"dirZ", 0.0}, {"count", 3.0}, {"spacing", 15.0}};
    const FeatureId rowId = doc.addFeature(row);
    Feature rows;
    rows.type = FeatureType::LinearPattern;
    rows.sources = {rowId};
    rows.params = {{"dirX", 0.0}, {"dirY", 1.0}, {"dirZ", 0.0}, {"count", 2.0}, {"spacing", 20.0}};
    doc.addFeature(rows);
    // The shape, the two more of the row, and the two the second pattern makes of those.
    const auto drawing = ctrl3d::geom::flatPatternOf(doc);
    REQUIRE(drawing);
    CHECK(drawing->forms.size() == 5);
    CHECK(drawing->missed == 0);

    const auto kernel = ctrl3d::geom::createKernel();
    if (!kernel->isExact()) {
        return;
    }
    Document single = plateWithWall();
    withFeature(single, FeatureType::Form, {{10, 8}, {18, 8}, {18, 16}, {10, 16}}, {{"depth", 3.0}});
    const double plain = kernel->volume(ctrl3d::geom::buildModel(*kernel, plateWithWall()).shape);
    const double each = kernel->volume(ctrl3d::geom::buildModel(*kernel, single).shape) - plain;
    const auto built = ctrl3d::geom::buildModel(*kernel, doc);
    CHECK(built.errors.empty());
    // As many in the body as are marked.
    CHECK(kernel->volume(built.shape) - plain == Approx(5.0 * each).epsilon(1e-6));
}

TEST_CASE("The gap in an inner corner follows the bend when the sheet is made thicker", "[sheetmetal]") {
    Document doc;
    const FeatureId outlineId = doc.addFeature(sketchOf({{0, 0}, {120, 0}, {120, 40}, {60, 40}, {60, 80}, {0, 80}}, true));
    Feature plate;
    plate.type = FeatureType::BaseFlange;
    plate.sketches = {outlineId};
    plate.params = {{"thickness", 1.0}};
    const FeatureId plateId = doc.addFeature(plate);
    Feature first;
    first.type = FeatureType::EdgeFlange;
    first.params = {{"ax", 120.0}, {"ay", 40.0}, {"bx", 60.0}, {"by", 40.0}, {"height", 15.0}, {"radius", 1.0}};
    const FeatureId firstId = doc.addFeature(first);
    std::map<std::string, double> second = {{"ax", 60.0}, {"ay", 40.0}, {"bx", 60.0}, {"by", 80.0}, {"height", 15.0}, {"radius", 1.0}};
    const auto fixes = ctrl3d::geom::mitreInnerCorners(doc, second);
    REQUIRE(fixes.size() == 1);
    CHECK(second.at("cornerStart") == Approx(1.0));
    CHECK(fixes[0].params.at("cornerEnd") == Approx(1.0));
    doc.setParams(firstId, fixes[0].params);
    Feature wall;
    wall.type = FeatureType::EdgeFlange;
    wall.params = second;
    const FeatureId secondId = doc.addFeature(wall);
    const double asSet = second.at("start");

    // Three times as thick, and a bend three times as wide: the gaps as they were set are too short now.
    doc.setParams(plateId, {{"thickness", 3.0}});
    for (const FeatureId id : {firstId, secondId}) {
        auto params = doc.find(id)->params;
        params["radius"] = 3.0;
        doc.setParams(id, params);
    }
    CHECK(doc.find(secondId)->params.at("start") == Approx(asSet));
    const auto drawing = ctrl3d::geom::flatPatternOf(doc);
    REQUIRE(drawing);
    CHECK_FALSE(drawing->overlapping);
    const auto kernel = ctrl3d::geom::createKernel();
    if (kernel->isExact()) {
        CHECK(ctrl3d::geom::buildModel(*kernel, doc).errors.empty());
    }
    // Without the marks the same change brings the two walls into each other.
    for (const FeatureId id : {firstId, secondId}) {
        auto params = doc.find(id)->params;
        params.erase("cornerStart");
        params.erase("cornerEnd");
        doc.setParams(id, params);
    }
    const auto stale = ctrl3d::geom::flatPatternOf(doc);
    REQUIRE(stale);
    CHECK(stale->overlapping);
}

TEST_CASE("A wall stands on one piece of a side that a bend of the plate crosses", "[sheetmetal]") {
    Document doc;
    const FeatureId outlineId = doc.addFeature(sketchOf({{0, 0}, {120, 0}, {120, 80}, {0, 80}}, true));
    Feature plate;
    plate.type = FeatureType::BaseFlange;
    plate.sketches = {outlineId};
    plate.params = {{"thickness", 2.0}};
    doc.addFeature(plate);
    Feature line;
    line.type = FeatureType::Sketch;
    line.sketch = Sketch{};
    line.sketch->lines.push_back({{40.0, 0.0}, {40.0, 80.0}});
    const FeatureId lineId = doc.addFeature(line);
    Feature bend;
    bend.type = FeatureType::SketchedBend;
    bend.sketches = {lineId};
    bend.params = {{"angle", 90.0}, {"radius", 2.0}};
    doc.addFeature(bend);
    const auto wallOn = [&](double start, double end) {
        Feature wall;
        wall.type = FeatureType::EdgeFlange;
        wall.params = {{"ax", 0.0}, {"ay", 0.0}, {"bx", 120.0}, {"by", 0.0}, {"height", 15.0}, {"radius", 2.0},
                       {"start", start}, {"end", end}};
        return wall;
    };
    const auto kernel = ctrl3d::geom::createKernel();
    // Across the bend it cannot stand; on either side of it, it can.
    Document across = doc;
    across.addFeature(wallOn(20.0, 0.0));
    CHECK(ctrl3d::geom::flatPatternOf(across)->bendCount() == 1);
    Document both = doc;
    both.addFeature(wallOn(45.0, 0.0));
    both.addFeature(wallOn(0.0, 85.0));
    const auto drawing = ctrl3d::geom::flatPatternOf(both);
    REQUIRE(drawing);
    CHECK(drawing->bendCount() == 3);
    CHECK_FALSE(drawing->overlapping);
    // In the flat sheet both stand on the same side, y = 0, 75 and 35 long.
    const double plain = std::abs(ctrl3d::core::area(ctrl3d::geom::flatPatternOf(doc)->outlines[0]));
    const double strip = std::abs(ctrl3d::core::area(drawing->outlines[0])) - plain;
    CHECK(strip > (75.0 + 35.0) * 15.0);
    CHECK(strip < (75.0 + 35.0) * 22.0);
    if (!kernel->isExact()) {
        return;
    }
    CHECK(ctrl3d::geom::buildModel(*kernel, across).errors.size() == 1);
    const auto built = ctrl3d::geom::buildModel(*kernel, both);
    CHECK(built.errors.empty());
    // Unfolded by the kernel from the body it is the same sheet.
    const auto own = ctrl3d::geom::flatSheetOf(*kernel, both);
    const auto body = ctrl3d::geom::flatSheetOf(*kernel, both, nullptr, true);
    REQUIRE(own);
    REQUIRE(body);
    CHECK(body->fromBody);
    CHECK(sheetArea(body->drawing) == Approx(sheetArea(own->drawing)).epsilon(1e-6));
    // Three bend lines; the two walls' lie in one line of the flat sheet.
    CHECK(body->drawing.bendLines.size() == 3);
}

TEST_CASE("Walls are repeated by a pattern and a mirror as walls of their own", "[sheetmetal]") {
    const auto kernel = ctrl3d::geom::createKernel();
    const auto plateOf = [](Document& doc) {
        const FeatureId outlineId = doc.addFeature(sketchOf({{0, 0}, {100, 0}, {100, 60}, {0, 60}}, true));
        Feature plate;
        plate.type = FeatureType::BaseFlange;
        plate.sketches = {outlineId};
        plate.params = {{"thickness", 2.0}};
        doc.addFeature(plate);
    };
    const auto wallOf = [](Document& doc, Point2 a, Point2 b, double start, double end, double mitreStart, double mitreEnd) {
        Feature wall;
        wall.type = FeatureType::EdgeFlange;
        wall.params = {{"ax", a.x}, {"ay", a.y}, {"bx", b.x}, {"by", b.y}, {"height", 20.0}, {"radius", 2.0},
                       {"start", start}, {"end", end}, {"mitreStart", mitreStart}, {"mitreEnd", mitreEnd}};
        return doc.addFeature(wall);
    };
    // A wall on the right side, lopsided so that a wrong way round would show, mirrored to the left
    // side: the same part as with the second wall written out by hand.
    Document mirrored;
    plateOf(mirrored);
    const FeatureId right = wallOf(mirrored, {100, 0}, {100, 60}, 5.0, 15.0, 30.0, 0.0);
    Feature mirror;
    mirror.type = FeatureType::Mirror;
    mirror.sources = {right};
    mirror.params = {{"dirX", 1.0}, {"dirY", 0.0}, {"dirZ", 0.0}, {"pointX", 50.0}, {"pointY", 0.0}, {"pointZ", 0.0}};
    mirrored.addFeature(mirror);
    Document byHand;
    plateOf(byHand);
    wallOf(byHand, {100, 0}, {100, 60}, 5.0, 15.0, 30.0, 0.0);
    wallOf(byHand, {0, 60}, {0, 0}, 15.0, 5.0, 0.0, 30.0);
    const auto one = ctrl3d::geom::buildModel(*kernel, mirrored);
    const auto other = ctrl3d::geom::buildModel(*kernel, byHand);
    CHECK((one.errors.empty() || !kernel->isExact()));
    CHECK((other.errors.empty() || !kernel->isExact()));
    // The edges a new wall could stand on know of the copy: the left side is taken.
    CHECK(ctrl3d::geom::sheetEdgesOf(mirrored).size() == ctrl3d::geom::sheetEdgesOf(byHand).size());
    if (kernel->isExact()) {
        CHECK(kernel->volume(one.shape) == Approx(kernel->volume(other.shape)).epsilon(1e-9));
        CHECK(span(*kernel, one.shape, 0) == Approx(span(*kernel, other.shape, 0)).epsilon(1e-9));
        const auto flat = ctrl3d::geom::flatSheetOf(*kernel, mirrored);
        const auto flatByHand = ctrl3d::geom::flatSheetOf(*kernel, byHand);
        const auto fromBody = ctrl3d::geom::flatSheetOf(*kernel, mirrored, nullptr, true);
        REQUIRE(flat);
        REQUIRE(flatByHand);
        REQUIRE(fromBody);
        CHECK(flat->drawing.bendLines.size() == 2);
        CHECK(sheetArea(flat->drawing) == Approx(sheetArea(flatByHand->drawing)).epsilon(1e-9));
        CHECK(sheetArea(fromBody->drawing) == Approx(sheetArea(flat->drawing)).margin(0.5));  // the mitre is slanted a hair more
    }

    // Tabs along one side: a narrow wall repeated along it.
    Document tabs;
    plateOf(tabs);
    const FeatureId tab = wallOf(tabs, {0, 0}, {100, 0}, 5.0, 80.0, 0.0, 0.0);
    Feature row;
    row.type = FeatureType::LinearPattern;
    row.sources = {tab};
    row.params = {{"dirX", 1.0}, {"dirY", 0.0}, {"dirZ", 0.0}, {"count", 4.0}, {"spacing", 25.0}};
    const FeatureId rowId = tabs.addFeature(row);
    const auto four = ctrl3d::geom::buildModel(*kernel, tabs);
    CHECK((four.errors.empty() || !kernel->isExact()));
    if (kernel->isExact()) {
        Document single;
        plateOf(single);
        wallOf(single, {0, 0}, {100, 0}, 5.0, 80.0, 0.0, 0.0);
        const double plate = 100.0 * 60.0 * 2.0;
        const double oneTab = kernel->volume(ctrl3d::geom::buildModel(*kernel, single).shape) - plate;
        CHECK(kernel->volume(four.shape) - plate == Approx(4.0 * oneTab).epsilon(1e-9));
        const auto flat = ctrl3d::geom::flatSheetOf(*kernel, tabs);
        REQUIRE(flat);
        CHECK(flat->drawing.bendLines.size() == 4);
    }
    // A copy that runs off the side is said so, under the pattern's name, and the rest is made.
    auto wide = row.params;
    wide["spacing"] = 30.0;
    tabs.setParams(rowId, wide);
    const auto off = ctrl3d::geom::buildModel(*kernel, tabs);
    if (kernel->isExact()) {
        REQUIRE(off.errors.size() == 1);
        CHECK(off.errors[0].find("does not land") != std::string::npos);
    }
}

TEST_CASE("A bend line stops at an opening and at a notch of the flat sheet", "[sheetmetal]") {
    ctrl3d::core::FlatDrawing drawing;
    ctrl3d::core::Loop outer;
    // A sheet 120 x 60 with a notch 10 deep at the bottom between x = 95 and 110.
    outer.points = {{0, 0}, {95, 0}, {95, 10}, {110, 10}, {110, 0}, {120, 0}, {120, 60}, {0, 60}};
    ctrl3d::core::Loop slot;
    slot.points = {{95, 30}, {95, 45}, {110, 45}, {110, 30}};
    drawing.outlines = {outer, slot};
    drawing.bendLines = {{Point2{102, 0}, Point2{102, 60}}, {Point2{50, 0}, Point2{50, 60}}};
    drawing.bends.resize(2);
    drawing.bends[0].angle = 90.0;
    drawing.bends[1].angle = 45.0;
    ctrl3d::core::clipBendLines(drawing);
    // The first is in two pieces, from the notch to the slot and from the slot to the edge; the
    // second is whole. One bend each all the same.
    REQUIRE(drawing.bendLines.size() == 3);
    REQUIRE(drawing.bends.size() == 3);
    CHECK(drawing.bendLines[0][0].y == Approx(10.0));
    CHECK(drawing.bendLines[0][1].y == Approx(30.0));
    CHECK(drawing.bendLines[1][0].y == Approx(45.0));
    CHECK(drawing.bendLines[1][1].y == Approx(60.0));
    CHECK(!drawing.bends[0].part);
    CHECK(drawing.bends[1].part);
    CHECK(drawing.bends[1].angle == Approx(90.0));
    CHECK(drawing.bendLines[2][0].y == Approx(0.0));
    CHECK(drawing.bendLines[2][1].y == Approx(60.0));
    CHECK(drawing.bends[2].angle == Approx(45.0));
    CHECK(drawing.bendCount() == 2);
    // Again changes nothing.
    ctrl3d::core::clipBendLines(drawing);
    CHECK(drawing.bendLines.size() == 3);
}

TEST_CASE("A deep enough rounded form has a rounded mouth as well", "[sheetmetal]") {
    const auto kernel = ctrl3d::geom::createKernel();
    if (!kernel->isExact()) {
        return;
    }
    const auto pressed = [&](double depth) {
        Document doc;
        const FeatureId outlineId = doc.addFeature(sketchOf({{0, 0}, {100, 0}, {100, 60}, {0, 60}}, true));
        Feature plate;
        plate.type = FeatureType::BaseFlange;
        plate.sketches = {outlineId};
        plate.params = {{"thickness", 2.0}};
        doc.addFeature(plate);
        Feature drawn;
        drawn.type = FeatureType::Sketch;
        drawn.sketch = Sketch{};
        drawn.sketch->circles.push_back({{50.0, 30.0}, 12.0});
        const FeatureId shapeId = doc.addFeature(drawn);
        Feature form;
        form.type = FeatureType::Form;
        form.sketches = {shapeId};
        form.params = {{"depth", depth}, {"radius", 2.0}};
        doc.addFeature(form);
        return ctrl3d::geom::buildModel(*kernel, doc);
    };
    // Depth 8 leaves a straight wall between the two radii (2 + 4 < 8): the mouth is rounded.
    // Just outside the form's wall the sheet is then no longer flat; with a form too shallow
    // for that it still is.
    const auto deep = pressed(8.0);
    const auto shallow = pressed(5.0);
    REQUIRE(deep.errors.empty());
    REQUIRE(shallow.errors.empty());
    const auto curvedByTheMouth = [&](const ctrl3d::geom::Shape& shape) {
        const auto mesh = kernel->tessellate(shape);
        float low = 1e9f, high = -1e9f;
        for (std::size_t i = 0; i + 2 < mesh.positions.size(); i += 3) {
            if (std::hypot(mesh.positions[i] - 50.0f, mesh.positions[i + 1] - 30.0f) > 25.0f) {
                low = std::min(low, mesh.positions[i + 2]);
                high = std::max(high, mesh.positions[i + 2]);
            }
        }
        int curved = 0;
        for (std::size_t i = 0; i + 2 < mesh.positions.size(); i += 3) {
            const float away = std::hypot(mesh.positions[i] - 50.0f, mesh.positions[i + 1] - 30.0f);
            const float z = mesh.positions[i + 2];
            if (away > 14.3f && away < 15.7f && std::abs(z - low) > 0.01f && std::abs(z - high) > 0.01f) {
                ++curved;
            }
        }
        return curved;
    };
    CHECK(curvedByTheMouth(deep.shape) > 0);
    CHECK(curvedByTheMouth(shallow.shape) == 0);
    CHECK(kernel->properties(deep.shape).volume == Approx(kernel->volume(deep.shape)));
    CHECK(span(*kernel, deep.shape, 0) == Approx(100.0));
}

TEST_CASE("A gusset wide enough is pressed sheet, hollow from outside", "[sheetmetal]") {
    const auto kernel = ctrl3d::geom::createKernel();
    if (!kernel->isExact()) {
        return;
    }
    const auto volumeWith = [&](double gussets, double width) {
        Document doc;
        const FeatureId outlineId = doc.addFeature(sketchOf({{0, 0}, {100, 0}, {100, 60}, {0, 60}}, true));
        Feature plate;
        plate.type = FeatureType::BaseFlange;
        plate.sketches = {outlineId};
        plate.params = {{"thickness", 1.5}};
        doc.addFeature(plate);
        Feature wall;
        wall.type = FeatureType::EdgeFlange;
        wall.params = {{"ax", 100.0}, {"ay", 0.0}, {"bx", 100.0}, {"by", 60.0}, {"height", 30.0}, {"radius", 2.0},
                       {"gussets", gussets}, {"gussetWidth", width}, {"gussetDepth", 12.0}};
        doc.addFeature(wall);
        const auto built = ctrl3d::geom::buildModel(*kernel, doc);
        REQUIRE(built.errors.empty());
        CHECK(kernel->properties(built.shape).volume == Approx(kernel->volume(built.shape)));
        return kernel->volume(built.shape);
    };
    const double bare = volumeWith(0.0, 8.0);
    // Three wide is too narrow to be hollow (twice the thickness): a solid rib, whose volume
    // goes with its width. Eight wide is hollow behind: far less than a solid one would add.
    const double narrow = volumeWith(1.0, 3.0) - bare;
    const double wide = volumeWith(1.0, 8.0) - bare;
    CHECK(narrow > 0.0);
    CHECK(wide < narrow * 8.0 / 3.0 * 0.8);
}

TEST_CASE("A bend along a line is mirrored and repeated like one drawn there", "[sheetmetal]") {
    const auto kernel = ctrl3d::geom::createKernel();
    const auto bentAt = [](Document& doc, double x) {
        Feature line = sketchOf({{x, 0}, {x, 60}}, false);
        line.sketch->offset = 2.0;
        const FeatureId lineId = doc.addFeature(line);
        Feature bend;
        bend.type = FeatureType::SketchedBend;
        bend.sketches = {lineId};
        bend.params = {{"angle", 90.0}, {"radius", 2.0}};
        return doc.addFeature(bend);
    };
    const auto plateOf = [](Document& doc) {
        const FeatureId outlineId = doc.addFeature(sketchOf({{0, 0}, {100, 0}, {100, 60}, {0, 60}}, true));
        Feature plate;
        plate.type = FeatureType::BaseFlange;
        plate.sketches = {outlineId};
        plate.params = {{"thickness", 2.0}};
        doc.addFeature(plate);
    };
    // One bend 20 from the left end, mirrored about the middle: the channel that two bends
    // drawn by hand make.
    Document mirrored;
    plateOf(mirrored);
    const FeatureId first = bentAt(mirrored, 20.0);
    Feature mirror;
    mirror.type = FeatureType::Mirror;
    mirror.sources = {first};
    mirror.params = {{"dirX", 1.0}, {"dirY", 0.0}, {"dirZ", 0.0}, {"pointX", 50.0}, {"pointY", 0.0}, {"pointZ", 0.0}};
    const FeatureId mirrorId = mirrored.addFeature(mirror);
    Document byHand;
    plateOf(byHand);
    bentAt(byHand, 20.0);
    bentAt(byHand, 80.0);
    const auto one = ctrl3d::geom::buildModel(*kernel, mirrored);
    const auto other = ctrl3d::geom::buildModel(*kernel, byHand);
    if (!kernel->isExact()) {
        return;
    }
    REQUIRE(one.errors.empty());
    REQUIRE(other.errors.empty());
    CHECK(kernel->volume(one.shape) == Approx(kernel->volume(other.shape)).epsilon(1e-9));
    for (const int axis : {0, 1, 2}) {
        CHECK(span(*kernel, one.shape, axis) == Approx(span(*kernel, other.shape, axis)).epsilon(1e-9));
    }
    const auto flat = ctrl3d::geom::flatSheetOf(*kernel, mirrored);
    const auto fromBody = ctrl3d::geom::flatSheetOf(*kernel, mirrored, nullptr, true);
    REQUIRE(flat);
    REQUIRE(fromBody);
    CHECK(flat->drawing.bendLines.size() == 2);
    CHECK(sheetArea(flat->drawing) == Approx(6000.0).epsilon(1e-9));
    CHECK(sheetArea(fromBody->drawing) == Approx(6000.0).epsilon(1e-5));
    // A copy turned out of the face it was drawn on is said so, under the mirror's name.
    auto tilted = mirror.params;
    tilted["dirX"] = 0.0;
    tilted["dirZ"] = 1.0;
    mirrored.setParams(mirrorId, tilted);
    const auto off = ctrl3d::geom::buildModel(*kernel, mirrored);
    REQUIRE(off.errors.size() == 1);
    CHECK(off.errors[0].find("does not stay on the face") != std::string::npos);
}

TEST_CASE("A plate is bent along a line through an opening and across a round side", "[sheetmetal]") {
    const auto kernel = ctrl3d::geom::createKernel();
    if (!kernel->isExact()) {
        return;
    }
    const auto bentAt = [](Document& doc, Point2 a, Point2 b) {
        Feature line = sketchOf({a, b}, false);
        line.sketch->offset = 2.0;
        const FeatureId lineId = doc.addFeature(line);
        Feature bend;
        bend.type = FeatureType::SketchedBend;
        bend.sketches = {lineId};
        bend.params = {{"angle", 90.0}, {"radius", 3.0}};
        doc.addFeature(bend);
    };
    const auto plateFrom = [](Document& doc, Feature outline) {
        const FeatureId outlineId = doc.addFeature(std::move(outline));
        Feature plate;
        plate.type = FeatureType::BaseFlange;
        plate.sketches = {outlineId};
        plate.params = {{"thickness", 2.0}};
        doc.addFeature(plate);
    };
    const double pi = std::acos(-1.0);
    // What a 90 degree bend of inside radius 3 in sheet 2 thick adds for each unit of its length:
    // the sheet rolled on its middle radius, less the strip it takes up by the k-factor.
    const double perLength = 2.0 * (pi / 2.0) * ((3.0 + 1.0) - (3.0 + 0.44 * 2.0));

    // A round hole on the line: the bend goes round it in two pieces.
    Document holed;
    Feature outline = sketchOf({{0, 0}, {100, 0}, {100, 60}, {0, 60}}, true);
    outline.sketch->circles.push_back({{30.0, 30.0}, 8.0});
    plateFrom(holed, outline);
    bentAt(holed, {30, 0}, {30, 60});
    const auto built = ctrl3d::geom::buildModel(*kernel, holed);
    REQUIRE(built.errors.empty());
    const double flatVolume = (6000.0 - pi * 64.0) * 2.0;
    // Nothing of the hole is filled in: only what the bend itself adds, along 60 less the hole's 16.
    CHECK(kernel->volume(built.shape) - flatVolume == Approx(perLength * 44.0).epsilon(0.02));
    CHECK(kernel->properties(built.shape).volume == Approx(kernel->volume(built.shape)));
    const auto flat = ctrl3d::geom::flatSheetOf(*kernel, holed);
    const auto fromBody = ctrl3d::geom::flatSheetOf(*kernel, holed, nullptr, true);
    REQUIRE(flat);
    REQUIRE(fromBody);
    CHECK(flat->drawing.bendLines.size() == 2);
    CHECK(flat->drawing.bendCount() == 1);
    CHECK(fromBody->drawing.bendLines.size() == 2);
    CHECK(sheetArea(fromBody->drawing) == Approx(sheetArea(flat->drawing)).epsilon(1e-3));

    // The same hole made by a cut after the plate: the bend goes round it just the same.
    Document cut;
    plateFrom(cut, sketchOf({{0, 0}, {100, 0}, {100, 60}, {0, 60}}, true));
    Feature round;
    round.type = FeatureType::Sketch;
    round.sketch = Sketch{};
    round.sketch->circles.push_back({{30.0, 30.0}, 8.0});
    const FeatureId roundId = cut.addFeature(round);
    Feature through;
    through.type = FeatureType::Cut;
    through.sketches = {roundId};
    through.params = {{"depth", 10.0}, {"through", 1.0}};
    cut.addFeature(through);
    bentAt(cut, {30, 0}, {30, 60});
    const auto afterCut = ctrl3d::geom::buildModel(*kernel, cut);
    REQUIRE(afterCut.errors.empty());
    CHECK(kernel->volume(afterCut.shape) == Approx(kernel->volume(built.shape)).epsilon(1e-6));

    // A round plate: the bend ends on the circle at both ends.
    Document disc;
    Feature circle;
    circle.type = FeatureType::Sketch;
    circle.sketch = Sketch{};
    circle.sketch->circles.push_back({{0.0, 0.0}, 40.0});
    plateFrom(disc, circle);
    bentAt(disc, {-20, -50}, {-20, 50});
    const auto rolled = ctrl3d::geom::buildModel(*kernel, disc);
    REQUIRE(rolled.errors.empty());
    const double chord = 2.0 * std::sqrt(40.0 * 40.0 - 20.0 * 20.0);
    CHECK(kernel->volume(rolled.shape) - pi * 1600.0 * 2.0 == Approx(perLength * chord).epsilon(0.03));
    const auto discFlat = ctrl3d::geom::flatSheetOf(*kernel, disc);
    REQUIRE(discFlat);
    REQUIRE(discFlat->drawing.bendLines.size() == 1);
    const auto& line = discFlat->drawing.bendLines[0];
    CHECK(std::hypot(line[1].x - line[0].x, line[1].y - line[0].y) == Approx(chord).epsilon(1e-3));
}

TEST_CASE("A wall stands on a round side of a plate", "[sheetmetal]") {
    const auto kernel = ctrl3d::geom::createKernel();
    const double pi = std::acos(-1.0);
    // A round plate, radius 40, with a wall 12 high all round it: a shallow dish.
    Document dish;
    Feature circle;
    circle.type = FeatureType::Sketch;
    circle.sketch = Sketch{};
    circle.sketch->circles.push_back({{0.0, 0.0}, 40.0});
    const FeatureId circleId = dish.addFeature(circle);
    Feature plate;
    plate.type = FeatureType::BaseFlange;
    plate.sketches = {circleId};
    plate.params = {{"thickness", 1.5}};
    dish.addFeature(plate);
    // Before the wall the round side is one a wall can stand on; after it, taken.
    const auto before = ctrl3d::geom::sheetEdgesOf(dish);
    REQUIRE(before.size() == 1);
    CHECK(before[0].round);
    CHECK(before[0].radius == Approx(40.0));
    Feature wall;
    wall.type = FeatureType::EdgeFlange;
    wall.params = {{"ax", 40.0}, {"ay", 0.0}, {"bx", 40.0}, {"by", 0.0}, {"height", 12.0}, {"radius", 2.0}};
    const FeatureId wallId = dish.addFeature(wall);
    CHECK(ctrl3d::geom::sheetEdgesOf(dish).empty());
    const auto built = ctrl3d::geom::buildModel(*kernel, dish);
    if (!kernel->isExact()) {
        return;
    }
    REQUIRE(built.errors.empty());
    // As wide as the plate and twice the bend and the thickness; as high as the wall.
    // (Measured on the drawn body, whose round faces are in flat pieces.)
    CHECK(span(*kernel, built.shape, 0) == Approx(80.0 + 2.0 * 3.5).epsilon(3e-3));
    CHECK(span(*kernel, built.shape, 1) == Approx(80.0 + 2.0 * 3.5).epsilon(3e-3));
    CHECK(span(*kernel, built.shape, 2) == Approx(12.0).epsilon(1e-6));
    // The plate, the bend (a quarter of a ring of sheet turned round the plate, by Pappus) and
    // the straight wall (a tube).
    const double bend = (pi / 4.0) * (3.5 * 3.5 - 2.0 * 2.0);
    const double bendAt = 40.0 + (4.0 / (3.0 * pi)) * (3.5 * 3.5 * 3.5 - 2.0 * 2.0 * 2.0) / (3.5 * 3.5 - 2.0 * 2.0);
    const double straight = 12.0 - 3.5;
    const double expected = pi * 1600.0 * 1.5 + 2.0 * pi * bendAt * bend + pi * (43.5 * 43.5 - 42.0 * 42.0) * straight;
    CHECK(kernel->volume(built.shape) == Approx(expected).epsilon(1e-4));
    // Flat it is a round sheet, wider by what the bend takes up and by the straight of the wall.
    const auto flat = ctrl3d::geom::flatSheetOf(*kernel, dish);
    REQUIRE(flat);
    REQUIRE(flat->drawing.outlines.size() == 1);
    CHECK(flat->drawing.outlines[0].isCircle);
    const double allowance = (pi / 2.0) * (2.0 + 0.44 * 1.5);
    CHECK(flat->drawing.outlines[0].radius == Approx(40.0 + allowance + straight).epsilon(1e-9));
    CHECK(flat->drawing.bendCount() == 1);
    CHECK(flat->drawing.bendLines.size() > 8);

    // Gaps and mitres have no meaning there and are said so.
    auto gapped = wall.params;
    gapped["start"] = 5.0;
    dish.setParams(wallId, gapped);
    const auto refused = ctrl3d::geom::buildModel(*kernel, dish);
    REQUIRE(refused.errors.size() == 1);
    CHECK(refused.errors[0].find("round edge") != std::string::npos);
}

TEST_CASE("A collar is drawn up round an opening of the plate", "[sheetmetal]") {
    const auto kernel = ctrl3d::geom::createKernel();
    const double pi = std::acos(-1.0);
    Document doc;
    Feature outline = sketchOf({{0, 0}, {100, 0}, {100, 60}, {0, 60}}, true);
    outline.sketch->circles.push_back({{50.0, 30.0}, 15.0});
    const FeatureId outlineId = doc.addFeature(outline);
    Feature plate;
    plate.type = FeatureType::BaseFlange;
    plate.sketches = {outlineId};
    plate.params = {{"thickness", 1.5}};
    doc.addFeature(plate);
    const auto roundOnes = [](const std::vector<ctrl3d::geom::SheetEdge>& edges) {
        int count = 0;
        for (const auto& edge : edges) {
            count += edge.round ? 1 : 0;
        }
        return count;
    };
    CHECK(roundOnes(ctrl3d::geom::sheetEdgesOf(doc)) == 1);
    Feature collar;
    collar.type = FeatureType::EdgeFlange;
    collar.params = {{"ax", 65.0}, {"ay", 30.0}, {"bx", 65.0}, {"by", 30.0}, {"height", 8.0}, {"radius", 1.5}};
    doc.addFeature(collar);
    CHECK(roundOnes(ctrl3d::geom::sheetEdgesOf(doc)) == 0);
    const auto built = ctrl3d::geom::buildModel(*kernel, doc);
    if (!kernel->isExact()) {
        return;
    }
    REQUIRE(built.errors.empty());
    // The plate less its opening, the bend turned round inside the opening (by Pappus) and the
    // straight of the collar, a tube inside the opening.
    const double bend = (pi / 4.0) * (3.0 * 3.0 - 1.5 * 1.5);
    const double bendAt = 15.0 - (4.0 / (3.0 * pi)) * (27.0 - 3.375) / (9.0 - 2.25);
    const double straight = 8.0 - 3.0;
    const double expected = (6000.0 - pi * 225.0) * 1.5 + 2.0 * pi * bendAt * bend + pi * (13.5 * 13.5 - 12.0 * 12.0) * straight;
    CHECK(kernel->volume(built.shape) == Approx(expected).epsilon(1e-4));
    CHECK(span(*kernel, built.shape, 2) == Approx(8.0).epsilon(1e-6));
    // Flat, the opening is smaller by what the collar is made of.
    const auto flat = ctrl3d::geom::flatSheetOf(*kernel, doc);
    REQUIRE(flat);
    REQUIRE(flat->drawing.outlines.size() == 2);
    CHECK(flat->drawing.outlines[1].isCircle);
    CHECK(flat->drawing.outlines[1].radius == Approx(15.0 - (pi / 2.0) * (1.5 + 0.44 * 1.5) - straight).epsilon(1e-9));
    CHECK(flat->drawing.bendCount() == 1);
}

TEST_CASE("An extruded plate is turned into a sheet in its place", "[sheetmetal]") {
    const auto kernel = ctrl3d::geom::createKernel();
    Document doc;
    ctrl3d::core::History history;
    const FeatureId outlineId = doc.addFeature(sketchOf({{0, 0}, {100, 0}, {100, 60}, {0, 60}}, true));
    Feature solid;
    solid.type = FeatureType::Extrude;
    solid.sketches = {outlineId};
    solid.params = {{"depth", 2.0}};
    const FeatureId plateId = doc.addFeature(solid);
    const double before = kernel->volume(ctrl3d::geom::buildModel(*kernel, doc).shape);
    // A wall has nothing to stand on yet: the part is a plain solid.
    CHECK(ctrl3d::geom::sheetEdgesOf(doc).empty());

    REQUIRE(history.execute(doc, std::make_unique<ctrl3d::core::ConvertFeatureCommand>(
                                     plateId, FeatureType::BaseFlange,
                                     std::map<std::string, double>{{"thickness", 2.0}, {"flip", 0.0}})));
    // The same feature, in the same place, now a base flange with a name of its kind.
    REQUIRE(doc.find(plateId) != nullptr);
    CHECK(doc.find(plateId)->type == FeatureType::BaseFlange);
    CHECK(doc.find(plateId)->name == "BaseFlange1");
    CHECK(doc.find(plateId)->sketches == std::vector<FeatureId>{outlineId});
    const auto sheet = ctrl3d::geom::buildModel(*kernel, doc);
    CHECK((sheet.errors.empty() || !kernel->isExact()));
    CHECK(ctrl3d::geom::sheetEdgesOf(doc).size() == 4);
    if (kernel->isExact()) {
        // The very same plate.
        CHECK(kernel->volume(sheet.shape) == Approx(before).epsilon(1e-9));
        CHECK(span(*kernel, sheet.shape, 2) == Approx(2.0));
    }
    // Undone it is the extrude it was; redone, the same base flange again.
    history.undo(doc);
    CHECK(doc.find(plateId)->type == FeatureType::Extrude);
    CHECK(doc.find(plateId)->name == "Extrude1");
    CHECK(doc.find(plateId)->params.at("depth") == Approx(2.0));
    history.redo(doc);
    CHECK(doc.find(plateId)->type == FeatureType::BaseFlange);
    CHECK(doc.find(plateId)->name == "BaseFlange1");
}

TEST_CASE("A collar is drawn up from a round hole that a cut made", "[sheetmetal]") {
    const auto kernel = ctrl3d::geom::createKernel();
    const auto partWith = [](bool holeDrawn, bool symmetric) {
        Document doc;
        Feature outline = sketchOf({{0, 0}, {100, 0}, {100, 60}, {0, 60}}, true);
        if (holeDrawn) {
            outline.sketch->circles.push_back({{50.0, 30.0}, 15.0});
        }
        const FeatureId outlineId = doc.addFeature(outline);
        Feature plate;
        plate.type = FeatureType::BaseFlange;
        plate.sketches = {outlineId};
        plate.params = {{"thickness", 1.5}, {"symmetric", symmetric ? 1.0 : 0.0}};
        doc.addFeature(plate);
        if (!holeDrawn) {
            Feature round;
            round.type = FeatureType::Sketch;
            round.sketch = Sketch{};
            round.sketch->circles.push_back({{50.0, 30.0}, 15.0});
            const FeatureId roundId = doc.addFeature(round);
            Feature through;
            through.type = FeatureType::Cut;
            through.sketches = {roundId};
            through.params = {{"depth", 10.0}, {"through", 1.0}};
            doc.addFeature(through);
        }
        return doc;
    };
    const auto collarOn = [](Document& doc) {
        Feature collar;
        collar.type = FeatureType::EdgeFlange;
        collar.params = {{"ax", 65.0}, {"ay", 30.0}, {"bx", 65.0}, {"by", 30.0}, {"height", 8.0}, {"radius", 1.5}};
        return doc.addFeature(collar);
    };
    const auto roundOnes = [](const Document& doc) {
        int count = 0;
        for (const auto& edge : ctrl3d::geom::sheetEdgesOf(doc)) {
            count += edge.round ? 1 : 0;
        }
        return count;
    };
    Document cut = partWith(false, false);
    // The hole's edge is one a wall can stand on; with the collar on it, taken.
    CHECK(roundOnes(cut) == 1);
    collarOn(cut);
    CHECK(roundOnes(cut) == 0);
    Document drawn = partWith(true, false);
    collarOn(drawn);
    if (!kernel->isExact()) {
        return;
    }
    const auto one = ctrl3d::geom::buildModel(*kernel, cut);
    const auto other = ctrl3d::geom::buildModel(*kernel, drawn);
    REQUIRE(one.errors.empty());
    REQUIRE(other.errors.empty());
    // The same part as with the hole drawn in the plate's outline, bent and flat.
    CHECK(kernel->volume(one.shape) == Approx(kernel->volume(other.shape)).epsilon(1e-6));
    const auto flat = ctrl3d::geom::flatSheetOf(*kernel, cut);
    const auto flatDrawn = ctrl3d::geom::flatSheetOf(*kernel, drawn);
    REQUIRE(flat);
    REQUIRE(flatDrawn);
    CHECK(sheetArea(flat->drawing) == Approx(sheetArea(flatDrawn->drawing)).epsilon(1e-9));
    CHECK(flat->drawing.bendCount() == 1);
    // A second collar on the same hole has nowhere to stand.
    collarOn(cut);
    const auto twice = ctrl3d::geom::buildModel(*kernel, cut);
    REQUIRE(twice.errors.size() == 1);
    CHECK(twice.errors[0].find("already stands") != std::string::npos);

    // A plate half to either side of its sketch (as one extruded symmetrically) carries it as well:
    // as much sheet, lying half a thickness lower.
    Document middle = partWith(false, true);
    collarOn(middle);
    const auto centred = ctrl3d::geom::buildModel(*kernel, middle);
    REQUIRE(centred.errors.empty());
    CHECK(kernel->volume(centred.shape) == Approx(kernel->volume(one.shape)).epsilon(1e-6));
    CHECK(span(*kernel, centred.shape, 2) == Approx(8.0).epsilon(1e-6));
}

TEST_CASE("A plate put together of several features is made a sheet as it stands", "[sheetmetal]") {
    const auto kernel = ctrl3d::geom::createKernel();
    if (!kernel->isExact()) {
        return;
    }
    Document doc;
    ctrl3d::core::History history;
    const auto extruded = [&](std::vector<Point2> corners, FeatureType type) {
        const FeatureId sketchId = doc.addFeature(sketchOf(std::move(corners), true));
        Feature feature;
        feature.type = type;
        feature.sketches = {sketchId};
        feature.params = {{"depth", type == FeatureType::Cut ? 10.0 : 2.0}, {"through", type == FeatureType::Cut ? 1.0 : 0.0}};
        return doc.addFeature(feature);
    };
    // A plate, a tab added to its right side, and a notch cut into its near side.
    const FeatureId plateId = extruded({{0, 0}, {100, 0}, {100, 60}, {0, 60}}, FeatureType::Extrude);
    const FeatureId tabId = extruded({{100, 20}, {130, 20}, {130, 40}, {100, 40}}, FeatureType::Extrude);
    const FeatureId notchId = extruded({{40, -5}, {60, -5}, {60, 10}, {40, 10}}, FeatureType::Cut);
    const auto boundsOf = [&](const ctrl3d::geom::Shape& shape) {
        const auto mesh = kernel->tessellate(shape);
        std::array<float, 6> box = {1e9f, 1e9f, 1e9f, -1e9f, -1e9f, -1e9f};
        for (std::size_t i = 0; i + 2 < mesh.positions.size(); i += 3) {
            for (std::size_t k = 0; k < 3; ++k) {
                box[k] = std::min(box[k], mesh.positions[i + k]);
                box[k + 3] = std::max(box[k + 3], mesh.positions[i + k]);
            }
        }
        return box;
    };
    const auto solid = ctrl3d::geom::buildModel(*kernel, doc);
    REQUIRE(solid.errors.empty());
    const double volume = kernel->volume(solid.shape);
    CHECK(volume == Approx((6000.0 + 600.0 - 200.0) * 2.0).epsilon(1e-9));
    const auto box = boundsOf(solid.shape);

    std::string reason;
    const auto plate = ctrl3d::geom::plateOfBody(*kernel, doc, &reason);
    REQUIRE(plate);
    CHECK(plate->thickness == Approx(2.0));
    CHECK(plate->made == std::vector<FeatureId>{plateId, tabId, notchId});
    // Its outline: the rectangle with the tab's three sides added and the notch's three taken in.
    CHECK(plate->outline.lines.size() == 12);
    REQUIRE(history.execute(doc, std::make_unique<ctrl3d::core::SheetFromBodyCommand>(plate->made, plate->outline,
                                                                                    plate->thickness, plate->flip)));
    const auto sheet = ctrl3d::geom::buildModel(*kernel, doc);
    REQUIRE(sheet.errors.empty());
    // The very same body, where it was.
    CHECK(kernel->volume(sheet.shape) == Approx(volume).epsilon(1e-9));
    const auto after = boundsOf(sheet.shape);
    for (std::size_t k = 0; k < 6; ++k) {
        CHECK(after[k] == Approx(box[k]).margin(1e-4));
    }
    CHECK(doc.find(plateId)->suppressed);
    // Every side of it can carry a wall now, those the tab and the notch made too.
    CHECK(ctrl3d::geom::sheetEdgesOf(doc).size() == 12);
    // A sheet already: not to be made one twice.
    CHECK(!ctrl3d::geom::plateOfBody(*kernel, doc, &reason));
    CHECK(reason.find("sheet already") != std::string::npos);

    // Undone, the part is as it was; redone, the same sheet with the same features.
    FeatureId flangeId = 0;
    for (const Feature& feature : doc.features()) {
        if (feature.type == FeatureType::BaseFlange) {
            flangeId = feature.id;
        }
    }
    history.undo(doc);
    CHECK(doc.find(flangeId) == nullptr);
    CHECK(!doc.find(plateId)->suppressed);
    CHECK(kernel->volume(ctrl3d::geom::buildModel(*kernel, doc).shape) == Approx(volume).epsilon(1e-9));
    history.redo(doc);
    REQUIRE(doc.find(flangeId) != nullptr);
    CHECK(doc.find(flangeId)->type == FeatureType::BaseFlange);
    CHECK(doc.find(notchId)->suppressed);
}

TEST_CASE("An arc in the sheet's edge view is sheet rolled to that arc", "[sheetmetal]") {
    const double pi = std::acos(-1.0);
    // A trough: down 40, round a half circle of radius 30, up 40. Drawn on the outside of the
    // roll, with the thickness inwards.
    Sketch sketch;
    sketch.lines.push_back({{-30.0, 40.0}, {-30.0, 0.0}});
    sketch.arcs.push_back({{0.0, 0.0}, {-30.0, 0.0}, {30.0, 0.0}});
    sketch.lines.push_back({{30.0, 0.0}, {30.0, 40.0}});
    const auto path = ctrl3d::core::findPath(sketch, {-30.0, 40.0});
    REQUIRE(path);
    ctrl3d::core::SheetParams params;
    params.thickness = 2.0;
    params.radius = 2.0;
    std::string error;
    const auto section = ctrl3d::core::sheetSection(*path, params, &error);
    INFO(error);
    REQUIRE(section);
    // The roll is as long as its neutral layer: inside radius 28, a k-factor of the thickness further out.
    CHECK(section->flatLength == Approx(40.0 + pi * (28.0 + 0.44 * 2.0) + 40.0).epsilon(1e-9));
    // Rolled, not bent in a press brake: no bend lines in the flat drawing.
    const auto drawing = ctrl3d::core::flatDrawing(*section, 80.0);
    CHECK(drawing.bendLines.empty());
    REQUIRE(drawing.outlines.size() == 1);
    CHECK(std::abs(ctrl3d::core::area(drawing.outlines[0])) == Approx(section->flatLength * 80.0).epsilon(1e-9));
    // The section's area is the sheet's: two straight legs and half a ring.
    CHECK(std::abs(ctrl3d::core::area(section->outline)) ==
          Approx(2.0 * 40.0 * 2.0 + pi / 2.0 * (30.0 * 30.0 - 28.0 * 28.0)).epsilon(1e-6));
    // With the material on the other side the drawn arc is the inside of the roll.
    params.flip = true;
    const auto outside = ctrl3d::core::sheetSection(*path, params, &error);
    REQUIRE(outside);
    CHECK(outside->flatLength == Approx(80.0 + pi * (30.0 + 0.44 * 2.0)).epsilon(1e-9));

    // A sharp corner next to an arc is still bent by the feature, with its own line.
    Sketch mixed;
    mixed.lines.push_back({{-60.0, 40.0}, {-30.0, 40.0}});
    mixed.lines.push_back({{-30.0, 40.0}, {-30.0, 0.0}});
    mixed.arcs.push_back({{0.0, 0.0}, {-30.0, 0.0}, {30.0, 0.0}});
    const auto mixedPath = ctrl3d::core::findPath(mixed, {-60.0, 40.0});
    REQUIRE(mixedPath);
    params.flip = false;
    const auto both = ctrl3d::core::sheetSection(*mixedPath, params, &error);
    INFO(error);
    REQUIRE(both);
    CHECK(ctrl3d::core::flatDrawing(*both, 80.0).bendLines.size() == 1);

    // Built: as much sheet as its section pulled out.
    const auto kernel = ctrl3d::geom::createKernel();
    if (kernel->isExact()) {
        Document doc;
        Feature drawn;
        drawn.type = FeatureType::Sketch;
        drawn.sketch = sketch;
        const FeatureId sketchId = doc.addFeature(drawn);
        Feature flange;
        flange.type = FeatureType::BaseFlange;
        flange.sketches = {sketchId};
        flange.params = {{"thickness", 2.0}, {"radius", 2.0}, {"depth", 80.0}};
        doc.addFeature(flange);
        const auto built = ctrl3d::geom::buildModel(*kernel, doc);
        REQUIRE(built.errors.empty());
        CHECK(kernel->volume(built.shape) == Approx(std::abs(ctrl3d::core::area(section->outline)) * 80.0).epsilon(1e-6));
        const auto flat = ctrl3d::geom::flatSheetOf(*kernel, doc);
        REQUIRE(flat);
        CHECK(sheetArea(flat->drawing) == Approx(section->flatLength * 80.0).epsilon(1e-9));
    }
}

TEST_CASE("The K-factor is worked out from a workshop's bend deduction", "[sheetmetal]") {
    const double pi = std::acos(-1.0);
    // Sheet 2 thick bent at inside radius 2: a K-factor of 0.44 takes 3.48 off the two outside lengths.
    const double deduction = ctrl3d::core::deductionFromKFactor(2.0, 2.0, 0.44);
    CHECK(deduction == Approx(2.0 * 4.0 - (pi / 2.0) * (2.0 + 0.88)).epsilon(1e-12));
    const auto k = ctrl3d::core::kFactorFromDeduction(2.0, 2.0, deduction);
    REQUIRE(k);
    CHECK(*k == Approx(0.44).epsilon(1e-9));
    // Checked the long way: two legs of 50 outside, flat 100 less the deduction.
    ctrl3d::core::SheetParams params;
    params.thickness = 2.0;
    params.radius = 2.0;
    params.kFactor = *k;
    params.flip = true;  // the sketched line is the outside of the bend
    Sketch sketch;
    sketch.lines.push_back({{0.0, 0.0}, {50.0, 0.0}});
    sketch.lines.push_back({{50.0, 0.0}, {50.0, 50.0}});
    const auto path = ctrl3d::core::findPath(sketch, {0.0, 0.0});
    REQUIRE(path);
    const auto section = ctrl3d::core::sheetSection(*path, params);
    REQUIRE(section);
    const auto other = [&] {
        ctrl3d::core::SheetParams turned = params;
        turned.flip = false;
        return ctrl3d::core::sheetSection(*path, turned);
    }();
    REQUIRE(other);
    // One of the two has the sketched line outside the bend: that one is 100 less the deduction.
    CHECK(std::min(section->flatLength, other->flatLength) == Approx(100.0 - deduction).epsilon(1e-9));
    // A deduction no neutral layer inside the sheet can give is refused.
    CHECK(!ctrl3d::core::kFactorFromDeduction(2.0, 2.0, 8.0));
    CHECK(!ctrl3d::core::kFactorFromDeduction(2.0, 2.0, 0.5));
}

TEST_CASE("A pattern of walls is mirrored with its copies", "[sheetmetal]") {
    const auto kernel = ctrl3d::geom::createKernel();
    if (!kernel->isExact()) {
        return;
    }
    Document doc;
    const FeatureId outlineId = doc.addFeature(sketchOf({{0, 0}, {100, 0}, {100, 60}, {0, 60}}, true));
    Feature plate;
    plate.type = FeatureType::BaseFlange;
    plate.sketches = {outlineId};
    plate.params = {{"thickness", 2.0}};
    doc.addFeature(plate);
    Feature tab;
    tab.type = FeatureType::EdgeFlange;
    tab.params = {{"ax", 0.0}, {"ay", 0.0}, {"bx", 100.0}, {"by", 0.0}, {"height", 12.0}, {"radius", 2.0},
                  {"start", 5.0}, {"end", 80.0}};
    const FeatureId tabId = doc.addFeature(tab);
    const double one = kernel->volume(ctrl3d::geom::buildModel(*kernel, doc).shape) - 12000.0;
    Feature row;
    row.type = FeatureType::LinearPattern;
    row.sources = {tabId};
    row.params = {{"dirX", 1.0}, {"dirY", 0.0}, {"dirZ", 0.0}, {"count", 3.0}, {"spacing", 30.0}};
    const FeatureId rowId = doc.addFeature(row);
    Feature mirror;
    mirror.type = FeatureType::Mirror;
    mirror.sources = {tabId, rowId};
    mirror.params = {{"dirX", 0.0}, {"dirY", 1.0}, {"dirZ", 0.0}, {"pointX", 0.0}, {"pointY", 30.0}, {"pointZ", 0.0}};
    doc.addFeature(mirror);
    const auto built = ctrl3d::geom::buildModel(*kernel, doc);
    REQUIRE(built.errors.empty());
    // Three tabs on the near side, and the three of them again on the far side.
    CHECK(kernel->volume(built.shape) - 12000.0 == Approx(6.0 * one).epsilon(1e-9));
    const auto flat = ctrl3d::geom::flatSheetOf(*kernel, doc);
    REQUIRE(flat);
    CHECK(flat->drawing.bendCount() == 6);
}

TEST_CASE("A tab is bent up from the edge of a window in the plate", "[sheetmetal]") {
    const auto kernel = ctrl3d::geom::createKernel();
    Document doc;
    Feature outline = sketchOf({{0, 0}, {100, 0}, {100, 60}, {0, 60}}, true);
    // A window 40 x 20 in the middle of the plate.
    const std::vector<Point2> window = {{30, 20}, {70, 20}, {70, 40}, {30, 40}};
    for (std::size_t i = 0; i < window.size(); ++i) {
        outline.sketch->lines.push_back({window[i], window[(i + 1) % window.size()]});
    }
    const FeatureId outlineId = doc.addFeature(outline);
    Feature plate;
    plate.type = FeatureType::BaseFlange;
    plate.sketches = {outlineId};
    plate.params = {{"thickness", 2.0}};
    doc.addFeature(plate);
    // The four sides of the outline and the four of the window can each carry a wall.
    const auto edges = ctrl3d::geom::sheetEdgesOf(doc);
    REQUIRE(edges.size() == 8);
    int ofWindow = 0;
    for (const auto& edge : edges) {
        ofWindow += edge.opening ? 1 : 0;
    }
    CHECK(ofWindow == 4);
    Feature tab;
    tab.type = FeatureType::EdgeFlange;
    tab.params = {{"ax", 30.0}, {"ay", 20.0}, {"bx", 70.0}, {"by", 20.0}, {"height", 10.0}, {"radius", 2.0}};
    doc.addFeature(tab);
    CHECK(ctrl3d::geom::sheetEdgesOf(doc).size() == 11);  // and the tab's free end and its two sides
    if (!kernel->isExact()) {
        return;
    }
    const auto built = ctrl3d::geom::buildModel(*kernel, doc);
    REQUIRE(built.errors.empty());
    // The tab stands in the window: the part is no wider or longer than the plate, and 10 high.
    CHECK(span(*kernel, built.shape, 0) == Approx(100.0).epsilon(1e-6));
    CHECK(span(*kernel, built.shape, 1) == Approx(60.0).epsilon(1e-6));
    CHECK(span(*kernel, built.shape, 2) == Approx(10.0).epsilon(1e-6));
    // Flat, the tab lies in the window, which is that much smaller; unfolded from the body the same.
    const auto flat = ctrl3d::geom::flatSheetOf(*kernel, doc);
    const auto fromBody = ctrl3d::geom::flatSheetOf(*kernel, doc, nullptr, true);
    REQUIRE(flat);
    REQUIRE(fromBody);
    REQUIRE(flat->drawing.outlines.size() == 2);
    const double pi = std::acos(-1.0);
    const double developed = (pi / 2.0) * (2.0 + 0.44 * 2.0) + (10.0 - 4.0);
    CHECK(sheetArea(flat->drawing) == Approx(6000.0 - 800.0 + 40.0 * developed).epsilon(1e-9));
    CHECK(sheetArea(fromBody->drawing) == Approx(sheetArea(flat->drawing)).epsilon(1e-6));
    CHECK(flat->drawing.bendCount() == 1);
}
