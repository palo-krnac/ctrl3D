#include <cmath>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <filesystem>
#include <string>

#include "ctrl3d/core/Document.h"
#include "ctrl3d/core/History.h"
#include "ctrl3d/core/Sketch.h"
#include "ctrl3d/geom/Model.h"

using namespace ctrl3d::core;
using Catch::Approx;

namespace {

void addRectangle(Sketch& sketch, double x0, double y0, double x1, double y1) {
    sketch.lines.push_back({{x0, y0}, {x1, y0}});
    sketch.lines.push_back({{x1, y0}, {x1, y1}});
    sketch.lines.push_back({{x1, y1}, {x0, y1}});
    sketch.lines.push_back({{x0, y1}, {x0, y0}});
}

}  // namespace

TEST_CASE("four lines that meet end to end form one loop") {
    Sketch sketch;
    addRectangle(sketch, 0, 0, 100, 60);

    const auto loops = findLoops(sketch);
    REQUIRE(loops.size() == 1);
    CHECK(loops[0].points.size() == 4);
    CHECK(area(loops[0]) == Approx(6000.0));
}

TEST_CASE("lines drawn in any order and direction still close") {
    Sketch sketch;
    sketch.lines.push_back({{0, 0}, {50, 0}});
    sketch.lines.push_back({{0, 40}, {0, 0}});    // reversed
    sketch.lines.push_back({{50, 0}, {0, 40}});
    REQUIRE(findLoops(sketch).size() == 1);
    CHECK(area(findLoops(sketch)[0]) == Approx(1000.0));
}

TEST_CASE("an open chain is not a profile") {
    Sketch sketch;
    sketch.lines.push_back({{0, 0}, {50, 0}});
    sketch.lines.push_back({{50, 0}, {50, 30}});
    CHECK(findLoops(sketch).empty());
    CHECK(findProfiles(sketch).empty());
}

TEST_CASE("a circle inside a rectangle becomes its hole") {
    Sketch sketch;
    addRectangle(sketch, 0, 0, 100, 60);
    sketch.circles.push_back({{50, 30}, 10});
    sketch.circles.push_back({{200, 30}, 5});  // separate island

    const auto profiles = findProfiles(sketch);
    REQUIRE(profiles.size() == 2);
    const Profile& plate = profiles[0].outer.isCircle ? profiles[1] : profiles[0];
    REQUIRE(plate.holes.size() == 1);
    CHECK(plate.holes[0].isCircle);
    CHECK(plate.holes[0].radius == Approx(10.0));
}

TEST_CASE("outer polygons are counter-clockwise and hole polygons clockwise") {
    Sketch sketch;
    // Outer drawn clockwise, inner drawn counter-clockwise: both get fixed.
    sketch.lines.push_back({{0, 0}, {0, 60}});
    sketch.lines.push_back({{0, 60}, {100, 60}});
    sketch.lines.push_back({{100, 60}, {100, 0}});
    sketch.lines.push_back({{100, 0}, {0, 0}});
    addRectangle(sketch, 20, 20, 40, 40);

    const auto profiles = findProfiles(sketch);
    REQUIRE(profiles.size() == 1);
    REQUIRE(profiles[0].holes.size() == 1);

    const auto signedArea = [](const std::vector<Point2>& p) {
        double sum = 0.0;
        for (std::size_t i = 0; i < p.size(); ++i) {
            const Point2& a = p[i];
            const Point2& b = p[(i + 1) % p.size()];
            sum += a.x * b.y - b.x * a.y;
        }
        return sum / 2.0;
    };
    CHECK(signedArea(profiles[0].outer.points) > 0.0);
    CHECK(signedArea(profiles[0].holes[0].points) < 0.0);
}

TEST_CASE("sketch edits and parameter edits are undoable") {
    Document doc;
    History history;

    auto add = std::make_unique<AddFeatureCommand>(FeatureType::Sketch);
    AddFeatureCommand* added = add.get();
    REQUIRE(history.execute(doc, std::move(add)));
    const FeatureId sketchId = added->featureId();
    REQUIRE(doc.find(sketchId)->sketch.has_value());

    Sketch sketch;
    addRectangle(sketch, 0, 0, 10, 10);
    REQUIRE(history.execute(doc, std::make_unique<SetSketchCommand>(sketchId, sketch)));
    CHECK(doc.find(sketchId)->sketch->lines.size() == 4);
    REQUIRE(history.undo(doc));
    CHECK(doc.find(sketchId)->sketch->empty());
    REQUIRE(history.redo(doc));

    auto extrude = std::make_unique<AddFeatureCommand>(
        FeatureType::Extrude, "",
        std::map<std::string, double>{{"sketch", static_cast<double>(sketchId)}, {"depth", 5.0}});
    AddFeatureCommand* extruded = extrude.get();
    REQUIRE(history.execute(doc, std::move(extrude)));
    REQUIRE(history.execute(
        doc, std::make_unique<SetParamCommand>(extruded->featureId(), "depth", 12.5)));
    CHECK(doc.find(extruded->featureId())->params.at("depth") == 12.5);
    REQUIRE(history.undo(doc));
    CHECK(doc.find(extruded->featureId())->params.at("depth") == 5.0);
}

TEST_CASE("the model builder extrudes, cuts, fillets and reports failures") {
    const auto kernel = ctrl3d::geom::createKernel();
    Document doc;

    Feature plate;
    plate.type = FeatureType::Sketch;
    plate.sketch = Sketch{};
    addRectangle(*plate.sketch, 0, 0, 100, 60);
    const FeatureId plateId = doc.addFeature(plate);
    doc.addFeature(FeatureType::Extrude, "",
                   {{"sketch", static_cast<double>(plateId)}, {"depth", 40.0}});

    if (!kernel->isExact()) {
        // The stub kernel cannot build solids; the builder must say so.
        const auto result = ctrl3d::geom::buildModel(*kernel, doc);
        CHECK(result.shape.isNull());
        REQUIRE(result.errors.size() == 1);
        return;
    }

    auto result = ctrl3d::geom::buildModel(*kernel, doc);
    REQUIRE(result.errors.empty());
    CHECK(kernel->volume(result.shape) == Approx(100.0 * 60.0 * 40.0));

    // A hole drawn on the far face (z = 40), cut through.
    Feature hole;
    hole.type = FeatureType::Sketch;
    hole.sketch = Sketch{};
    hole.sketch->offset = 40.0;
    hole.sketch->circles.push_back({{50, 30}, 10});
    const FeatureId holeId = doc.addFeature(hole);
    // A blind hole first: 15 mm into the body from the face.
    const FeatureId cutId = doc.addFeature(
        FeatureType::Cut, "", {{"sketch", static_cast<double>(holeId)}, {"depth", 15.0}});
    result = ctrl3d::geom::buildModel(*kernel, doc);
    REQUIRE(result.errors.empty());
    const double pi = 3.14159265358979323846;
    CHECK(kernel->volume(result.shape) ==
          Approx(100.0 * 60.0 * 40.0 - pi * 100.0 * 15.0).epsilon(1e-6));

    // Then through everything.
    doc.setParams(cutId, {{"sketch", static_cast<double>(holeId)}, {"depth", 15.0}, {"through", 1.0}});
    result = ctrl3d::geom::buildModel(*kernel, doc);
    REQUIRE(result.errors.empty());
    const double drilled = (100.0 * 60.0 - pi * 100.0) * 40.0;
    CHECK(kernel->volume(result.shape) == Approx(drilled).epsilon(1e-6));

    // A cut sketched on the base plane the body grew from finds the material
    // on its own: 5 mm deep pocket from z = 0.
    Feature pocket;
    pocket.type = FeatureType::Sketch;
    pocket.sketch = Sketch{};
    addRectangle(*pocket.sketch, 70, 40, 90, 50);
    const FeatureId pocketId = doc.addFeature(pocket);
    Feature pocketCut;
    pocketCut.type = FeatureType::Cut;
    pocketCut.sketches = {pocketId};
    pocketCut.params = {{"depth", 5.0}};
    const FeatureId pocketCutId = doc.addFeature(pocketCut);
    result = ctrl3d::geom::buildModel(*kernel, doc);
    REQUIRE(result.errors.empty());
    CHECK(kernel->volume(result.shape) == Approx(drilled - 20.0 * 10.0 * 5.0).epsilon(1e-6));
    doc.removeFeature(pocketCutId);
    doc.removeFeature(pocketId);

    // A boss on the far face adds material away from the body.
    Feature boss;
    boss.type = FeatureType::Sketch;
    boss.sketch = Sketch{};
    boss.sketch->offset = 40.0;
    addRectangle(*boss.sketch, 0, 0, 20, 20);
    const FeatureId bossId = doc.addFeature(boss);
    doc.addFeature(FeatureType::Extrude, "",
                   {{"sketch", static_cast<double>(bossId)}, {"depth", 10.0}});
    result = ctrl3d::geom::buildModel(*kernel, doc);
    REQUIRE(result.errors.empty());
    CHECK(kernel->volume(result.shape) == Approx(drilled + 20.0 * 20.0 * 10.0).epsilon(1e-6));

    // Rounding every edge removes material.
    const double before = kernel->volume(result.shape);
    const FeatureId filletId = doc.addFeature(FeatureType::Fillet, "", {{"radius", 1.0}});
    result = ctrl3d::geom::buildModel(*kernel, doc);
    if (result.errors.empty()) {
        CHECK(kernel->volume(result.shape) < before);
    }
    doc.removeFeature(filletId);

    // A chamfer on one edge of the plate.
    Feature chamfer;
    chamfer.type = FeatureType::Chamfer;
    chamfer.params = {{"distance", 2.0}};
    chamfer.edges = {0};
    doc.addFeature(chamfer);
    result = ctrl3d::geom::buildModel(*kernel, doc);
    REQUIRE(result.errors.empty());
    CHECK(kernel->volume(result.shape) < before);

    const ctrl3d::geom::Mesh mesh = kernel->tessellate(result.shape);
    CHECK(mesh.triangleFace.size() == mesh.triangleCount());
    CHECK(mesh.edges.size() > 12);

    // STEP round trip: export the body, import it into a new document.
    const std::string path =
        (std::filesystem::temp_directory_path() / "ctrl3d_roundtrip_test.step").string();
    REQUIRE(kernel->exportStep(result.shape, path));
    Document imported;
    Feature stepFile;
    stepFile.type = FeatureType::Import;
    stepFile.path = path;
    imported.addFeature(stepFile);
    const auto reread = ctrl3d::geom::buildModel(*kernel, imported);
    REQUIRE(reread.errors.empty());
    CHECK(kernel->volume(reread.shape) == Approx(kernel->volume(result.shape)).epsilon(1e-6));

    Document missing;
    Feature broken;
    broken.type = FeatureType::Import;
    broken.path = "no_such_file.step";
    missing.addFeature(broken);
    CHECK(ctrl3d::geom::buildModel(*kernel, missing).errors.size() == 1);
}

TEST_CASE("profiles with arcs extrude and cut exactly") {
    const auto kernel = ctrl3d::geom::createKernel();
    if (!kernel->isExact()) {
        return;  // the stub kernel builds no solids
    }
    const double pi = 3.14159265358979323846;
    Document doc;

    // A plate with one rounded corner.
    Feature plate;
    plate.type = FeatureType::Sketch;
    plate.sketch = Sketch{};
    addRectangle(*plate.sketch, 10, 10, 110, 70);
    REQUIRE(ctrl3d::core::filletCorner(*plate.sketch, 0, 1, 12.0));
    const FeatureId plateId = doc.addFeature(plate);
    doc.addFeature(FeatureType::Extrude, "",
                   {{"sketch", static_cast<double>(plateId)}, {"depth", 20.0}});
    auto result = ctrl3d::geom::buildModel(*kernel, doc);
    REQUIRE(result.errors.empty());
    const double plateArea = 100.0 * 60.0 - 144.0 + pi * 144.0 / 4.0;
    CHECK(kernel->volume(result.shape) == Approx(plateArea * 20.0).epsilon(1e-6));

    // A slot cut through it: two lines and two half circles.
    Feature slot;
    slot.type = FeatureType::Sketch;
    slot.sketch = Sketch{};
    slot.sketch->offset = 20.0;
    slot.sketch->lines = {{{40, 35}, {70, 35}}, {{70, 45}, {40, 45}}};
    slot.sketch->arcs = {{{70, 40}, {70, 35}, {70, 45}}, {{40, 40}, {40, 45}, {40, 35}}};
    const FeatureId slotId = doc.addFeature(slot);
    doc.addFeature(FeatureType::Cut, "",
                   {{"sketch", static_cast<double>(slotId)}, {"through", 1.0}});
    result = ctrl3d::geom::buildModel(*kernel, doc);
    REQUIRE(result.errors.empty());
    const double slotArea = 30.0 * 10.0 + pi * 25.0;
    CHECK(kernel->volume(result.shape) == Approx((plateArea - slotArea) * 20.0).epsilon(1e-6));
}

TEST_CASE("a solved sketch with a rounded corner still extrudes") {
    const auto kernel = ctrl3d::geom::createKernel();
    if (!kernel->isExact()) {
        return;
    }
    // The way the app does it: a rectangle with its relations, a corner
    // fillet, the solver, then a new radius and the solver again. The solved
    // coordinates carry rounding errors.
    Sketch sketch;
    addRectangle(sketch, 13.37, 7.11, 113.37, 67.11);
    for (int i = 0; i < 4; ++i) {
        ctrl3d::core::SketchConstraint relation;
        relation.type = i % 2 == 0 ? ctrl3d::core::ConstraintType::Horizontal
                                   : ctrl3d::core::ConstraintType::Vertical;
        relation.entity = i;
        sketch.constraints.push_back(relation);
    }
    REQUIRE(ctrl3d::core::filletCorner(sketch, 0, 1, 5.0));
    REQUIRE(ctrl3d::core::solve(sketch));
    sketch.constraints.back().value = 9.3;
    REQUIRE(ctrl3d::core::solve(sketch));
    // Rounding noise on the arc ends, well above what the solver leaves.
    sketch.arcs[0].center.x += 3e-7;
    REQUIRE(findProfiles(sketch).size() == 1);
    const double area = ctrl3d::core::area(findProfiles(sketch)[0].outer);

    Document doc;
    Feature plate;
    plate.type = FeatureType::Sketch;
    plate.sketch = sketch;
    const FeatureId plateId = doc.addFeature(plate);
    doc.addFeature(FeatureType::Extrude, "",
                   {{"sketch", static_cast<double>(plateId)}, {"depth", 10.0}});
    const auto result = ctrl3d::geom::buildModel(*kernel, doc);
    REQUIRE(result.errors.empty());
    CHECK(kernel->volume(result.shape) == Approx(area * 10.0).epsilon(1e-5));
    CHECK(ctrl3d::core::radiusOf(sketch.arcs[0]) == Approx(9.3).margin(1e-5));
}

TEST_CASE("a profile revolved about an axis makes a ring, a part of one, or a groove") {
    const auto kernel = ctrl3d::geom::createKernel();
    if (!kernel->isExact()) {
        return;
    }
    const double pi = 3.14159265358979323846;
    // A 10 x 5 rectangle, 10 mm away from the sketch's Y axis.
    Document doc;
    Feature section;
    section.type = FeatureType::Sketch;
    section.sketch = Sketch{};
    addRectangle(*section.sketch, 10, 0, 20, 5);
    const FeatureId sectionId = doc.addFeature(section);
    const double ring = pi * (20.0 * 20.0 - 10.0 * 10.0) * 5.0;

    const FeatureId revolveId = doc.addFeature(
        FeatureType::Revolve, "", {{"sketch", static_cast<double>(sectionId)}});  // a full turn about Y
    auto result = ctrl3d::geom::buildModel(*kernel, doc);
    REQUIRE(result.errors.empty());
    CHECK(kernel->volume(result.shape) == Approx(ring).epsilon(1e-6));

    // A quarter of it, one way, the other way and to both sides: the same
    // volume, in different places.
    for (const char* option : {"", "flip", "symmetric"}) {
        std::map<std::string, double> params = {{"sketch", static_cast<double>(sectionId)}, {"angle", 90.0}};
        if (*option != 0) {
            params[option] = 1.0;
        }
        REQUIRE(doc.setParams(revolveId, params));
        result = ctrl3d::geom::buildModel(*kernel, doc);
        REQUIRE(result.errors.empty());
        const auto properties = kernel->properties(result.shape);
        CHECK(properties.volume == Approx(ring / 4.0).epsilon(1e-6));
        if (std::string(option) == "symmetric") {
            CHECK(properties.center[2] == Approx(0.0).margin(1e-6));  // evenly about the sketch plane
        } else {
            CHECK(std::abs(properties.center[2]) > 1.0);
        }
    }

    // About a line beside the profile instead: x = 30, so the ring is bigger.
    REQUIRE(doc.setParams(revolveId, {{"sketch", static_cast<double>(sectionId)},
                                      {"axisX", 30.0}, {"axisDirX", 0.0}, {"axisDirY", 1.0}}));
    result = ctrl3d::geom::buildModel(*kernel, doc);
    REQUIRE(result.errors.empty());
    CHECK(kernel->volume(result.shape) == Approx(ring).epsilon(1e-6));  // radii 10..20 again, mirrored

    // A profile across the axis cannot be revolved.
    Document crossing;
    Feature across;
    across.type = FeatureType::Sketch;
    across.sketch = Sketch{};
    addRectangle(*across.sketch, -5, 0, 5, 5);
    const FeatureId acrossId = crossing.addFeature(across);
    crossing.addFeature(FeatureType::Revolve, "", {{"sketch", static_cast<double>(acrossId)}});
    CHECK_FALSE(ctrl3d::geom::buildModel(*kernel, crossing).errors.empty());

    // A groove: a shaft of radius 20, then a 4 x 4 notch revolved out of its rim.
    Document shaft;
    Feature blank;
    blank.type = FeatureType::Sketch;
    blank.sketch = Sketch{};
    addRectangle(*blank.sketch, 0, 0, 20, 30);
    const FeatureId blankId = shaft.addFeature(blank);
    shaft.addFeature(FeatureType::Revolve, "", {{"sketch", static_cast<double>(blankId)}});
    Feature notch;
    notch.type = FeatureType::Sketch;
    notch.sketch = Sketch{};
    addRectangle(*notch.sketch, 16, 10, 20, 14);
    const FeatureId notchId = shaft.addFeature(notch);
    shaft.addFeature(FeatureType::Revolve, "",
                     {{"sketch", static_cast<double>(notchId)}, {"cut", 1.0}});
    result = ctrl3d::geom::buildModel(*kernel, shaft);
    REQUIRE(result.errors.empty());
    CHECK(kernel->volume(result.shape) ==
          Approx(pi * 400.0 * 30.0 - pi * (400.0 - 256.0) * 4.0).epsilon(1e-6));
}

TEST_CASE("patterns and mirrors place their copies") {
    using ctrl3d::core::Transform;
    using ctrl3d::geom::patternPlacements;
    std::string error;

    Feature grid;
    grid.type = FeatureType::LinearPattern;
    grid.params = {{"count", 3}, {"spacing", 20}, {"dir2Y", 1}, {"count2", 2}, {"spacing2", 40}};
    std::vector<Transform> placements = patternPlacements(grid, error);  // along X by default
    REQUIRE(placements.size() == 5);
    CHECK(placements[1].apply({1, 2, 3})[0] == Approx(41.0));
    CHECK(placements[4].apply({1, 2, 3})[0] == Approx(41.0));
    CHECK(placements[4].apply({1, 2, 3})[1] == Approx(42.0));

    Feature round;
    round.type = FeatureType::CircularPattern;
    round.params = {{"count", 4}, {"pointX", 10}};  // about a Z axis through (10, 0, 0), all round
    placements = patternPlacements(round, error);
    REQUIRE(placements.size() == 3);
    const auto quarter = placements[0].apply({20, 0, 7});
    CHECK(quarter[0] == Approx(10.0).margin(1e-9));
    CHECK(quarter[1] == Approx(10.0));
    CHECK(quarter[2] == Approx(7.0));
    round.params["angle"] = 90.0;  // the same four spread over a quarter turn
    round.params["count"] = 3.0;
    placements = patternPlacements(round, error);
    REQUIRE(placements.size() == 2);
    CHECK(placements[1].apply({20, 0, 0})[1] == Approx(10.0));

    Feature mirror;
    mirror.type = FeatureType::Mirror;
    mirror.params = {{"pointX", 5}};  // the plane x = 5
    placements = patternPlacements(mirror, error);
    REQUIRE(placements.size() == 1);
    const auto image = placements[0].apply({0, 1, 2});
    CHECK(image[0] == Approx(10.0));
    CHECK(image[1] == Approx(1.0));
    CHECK(image[2] == Approx(2.0));

    grid.params = {{"count", 1}};
    CHECK(patternPlacements(grid, error).empty());
    CHECK_FALSE(error.empty());
    grid.params = {{"count", 3}};  // no spacing
    CHECK(patternPlacements(grid, error).empty());
    round.params = {{"count", 4}, {"dirZ", 0}};
    round.params["dirX"] = 0.0;
    round.params["dirY"] = 0.0;
    CHECK(patternPlacements(round, error).empty());
}

TEST_CASE("a pattern without a kernel or without sources reports why") {
    const auto kernel = ctrl3d::geom::createKernel();
    Document doc;
    Feature pattern;
    pattern.type = FeatureType::LinearPattern;
    pattern.params = {{"count", 2}, {"spacing", 10}};
    doc.addFeature(pattern);
    const auto result = ctrl3d::geom::buildModel(*kernel, doc);
    REQUIRE(result.errors.size() == 1);  // no body, whichever kernel
}

TEST_CASE("holes repeated in a grid, round an axis and across a plane") {
    const auto kernel = ctrl3d::geom::createKernel();
    if (!kernel->isExact()) {
        return;
    }
    const double pi = 3.14159265358979323846;
    Document doc;
    Feature outline;
    outline.type = FeatureType::Sketch;
    outline.sketch = Sketch{};
    addRectangle(*outline.sketch, 0, 0, 100, 60);
    const FeatureId outlineId = doc.addFeature(outline);
    doc.addFeature(FeatureType::Extrude, "",
                   {{"sketch", static_cast<double>(outlineId)}, {"depth", 10.0}});
    Feature spot;
    spot.type = FeatureType::Sketch;
    spot.sketch = Sketch{};
    spot.sketch->circles.push_back({{10, 10}, 3});
    const FeatureId spotId = doc.addFeature(spot);
    const FeatureId holeId = doc.addFeature(
        FeatureType::Cut, "", {{"sketch", static_cast<double>(spotId)}, {"through", 1.0}});
    const double plate = 100.0 * 60.0 * 10.0, hole = pi * 9.0 * 10.0;
    auto result = ctrl3d::geom::buildModel(*kernel, doc);
    REQUIRE(result.errors.empty());
    REQUIRE(kernel->volume(result.shape) == Approx(plate - hole).epsilon(1e-6));

    // Four by two.
    Feature grid;
    grid.type = FeatureType::LinearPattern;
    grid.sources = {holeId};
    grid.params = {{"count", 4}, {"spacing", 20}, {"dir2Y", 1}, {"count2", 2}, {"spacing2", 40}};
    const FeatureId gridId = doc.addFeature(grid);
    result = ctrl3d::geom::buildModel(*kernel, doc);
    REQUIRE(result.errors.empty());
    CHECK(kernel->volume(result.shape) == Approx(plate - 8 * hole).epsilon(1e-6));

    // The hole and its grid mirrored across x = 50: columns at 10, 30, 50, 70
    // land on 90, 70, 50, 30, so one new column appears.
    Feature across;
    across.type = FeatureType::Mirror;
    across.sources = {holeId, gridId};
    across.params = {{"pointX", 50}};
    const FeatureId acrossId = doc.addFeature(across);
    result = ctrl3d::geom::buildModel(*kernel, doc);
    REQUIRE(result.errors.empty());
    CHECK(kernel->volume(result.shape) == Approx(plate - 10 * hole).epsilon(1e-6));

    // The whole body mirrored across its end face: twice the plate.
    Feature whole;
    whole.type = FeatureType::Mirror;  // the plane x = 0
    doc.addFeature(whole);
    result = ctrl3d::geom::buildModel(*kernel, doc);
    REQUIRE(result.errors.empty());
    const auto doubled = kernel->properties(result.shape);
    CHECK(doubled.volume == Approx(2 * (plate - 10 * hole)).epsilon(1e-6));
    CHECK(doubled.center[0] == Approx(0.0).margin(1e-6));

    // A suppressed source cannot be repeated.
    REQUIRE(doc.setSuppressed(holeId, true));
    result = ctrl3d::geom::buildModel(*kernel, doc);
    CHECK(result.errors.size() >= 2);
    REQUIRE(doc.setSuppressed(holeId, false));
    (void)acrossId;

    // Round an axis: one hole at (20, 0) of a 60 x 60 plate, six times round Z.
    Document disc;
    Feature square;
    square.type = FeatureType::Sketch;
    square.sketch = Sketch{};
    addRectangle(*square.sketch, -30, -30, 30, 30);
    const FeatureId squareId = disc.addFeature(square);
    disc.addFeature(FeatureType::Extrude, "",
                    {{"sketch", static_cast<double>(squareId)}, {"depth", 5.0}});
    Feature bore;
    bore.type = FeatureType::Sketch;
    bore.sketch = Sketch{};
    bore.sketch->circles.push_back({{20, 0}, 3});
    const FeatureId boreId = disc.addFeature(bore);
    const FeatureId drilledId = disc.addFeature(
        FeatureType::Cut, "", {{"sketch", static_cast<double>(boreId)}, {"through", 1.0}});
    Feature ring;
    ring.type = FeatureType::CircularPattern;
    ring.sources = {drilledId};
    ring.params = {{"count", 6}};
    disc.addFeature(ring);
    result = ctrl3d::geom::buildModel(*kernel, disc);
    REQUIRE(result.errors.empty());
    const auto drilled = kernel->properties(result.shape);
    CHECK(drilled.volume == Approx(3600.0 * 5.0 - 6 * pi * 9.0 * 5.0).epsilon(1e-6));
    CHECK(drilled.center[0] == Approx(0.0).margin(1e-6));
    CHECK(drilled.center[1] == Approx(0.0).margin(1e-6));
}

TEST_CASE("a sketch plane can lie anywhere in the model") {
    using ctrl3d::core::SketchFrame;
    // The base planes, moved by their offset.
    Sketch top;
    top.plane = ctrl3d::core::SketchPlane::Top;
    top.offset = 12.0;
    const SketchFrame level = ctrl3d::core::frameOf(top);
    CHECK(level.origin[1] == Approx(12.0));
    CHECK(level.normal[1] == Approx(1.0));
    const auto corner = level.point({3, 4}, 5);  // x = +X, y = -Z, normal +Y
    CHECK(corner[0] == Approx(3.0));
    CHECK(corner[1] == Approx(17.0));
    CHECK(corner[2] == Approx(-4.0));
    CHECK(level.project(corner).x == Approx(3.0));
    CHECK(level.project(corner).y == Approx(4.0));
    CHECK(level.height(corner) == Approx(5.0));

    // A face leaning 45 degrees: x runs level, y climbs, the model origin
    // drops onto the sketch origin.
    const double s = std::sqrt(0.5);
    const auto slope = ctrl3d::core::frameOnPlane({10, 0, 0}, {2, 0, 2});
    REQUIRE(slope);
    CHECK(slope->normal[0] == Approx(s));
    CHECK(slope->normal[2] == Approx(s));
    CHECK(slope->x[1] == Approx(1.0));
    CHECK(slope->y[2] > 0.0);
    CHECK(slope->origin[0] == Approx(5.0));
    CHECK(slope->origin[2] == Approx(5.0));
    CHECK(slope->height({10, 0, 0}) == Approx(0.0).margin(1e-12));
    // Square to Z there is no level direction of its own: X serves.
    const auto flat = ctrl3d::core::frameOnPlane({0, 0, 7}, {0, 0, -1});
    REQUIRE(flat);
    CHECK(flat->x[0] == Approx(1.0));
    CHECK(flat->normal[2] == Approx(-1.0));
    CHECK_FALSE(ctrl3d::core::frameOnPlane({0, 0, 0}, {0, 0, 0}));
    CHECK_FALSE(ctrl3d::core::makeFrame({0, 0, 0}, {1, 0, 0}, {2, 0, 0}));

    // The sketch's own frame wins over its base plane.
    Sketch leaning;
    leaning.frame = slope;
    CHECK(ctrl3d::core::frameOf(leaning).normal[0] == Approx(s));

    // Reference planes keep their frame in their parameters.
    Feature plane;
    plane.type = FeatureType::Plane;
    plane.name = "Plane1";
    CHECK_FALSE(ctrl3d::core::planeFrameOf(plane));
    plane.params = ctrl3d::core::planeParams(*slope);
    const auto kept = ctrl3d::core::planeFrameOf(plane);
    REQUIRE(kept);
    CHECK(kept->normal[2] == Approx(s));
    CHECK(kept->origin[0] == Approx(5.0));
    plane.params.clear();
    plane.name = "Right Plane";
    REQUIRE(ctrl3d::core::planeFrameOf(plane));
    CHECK(ctrl3d::core::planeFrameOf(plane)->normal[0] == Approx(1.0));
}

TEST_CASE("a sketch on an inclined plane extrudes along its normal") {
    const auto kernel = ctrl3d::geom::createKernel();
    if (!kernel->isExact()) {
        return;
    }
    Document doc;
    Feature leaning;
    leaning.type = FeatureType::Sketch;
    leaning.sketch = Sketch{};
    leaning.sketch->frame = ctrl3d::core::frameOnPlane({10, 0, 0}, {1, 0, 1});
    REQUIRE(leaning.sketch->frame);
    addRectangle(*leaning.sketch, 0, 0, 10, 20);
    const FeatureId sketchId = doc.addFeature(leaning);
    const FeatureId blockId = doc.addFeature(
        FeatureType::Extrude, "", {{"sketch", static_cast<double>(sketchId)}, {"depth", 6.0}});
    auto result = ctrl3d::geom::buildModel(*kernel, doc);
    REQUIRE(result.errors.empty());
    const auto block = kernel->properties(result.shape);
    CHECK(block.volume == Approx(1200.0).epsilon(1e-6));
    // The middle of the block: the middle of the rectangle, 3 mm up the normal.
    const auto middle = leaning.sketch->frame->point({5, 10}, 3);
    for (int i = 0; i < 3; ++i) {
        CHECK(block.center[i] == Approx(middle[static_cast<std::size_t>(i)]).margin(1e-6));
    }

    // A hole sketched on the same plane goes into the block, not away from it.
    Feature spot;
    spot.type = FeatureType::Sketch;
    spot.sketch = Sketch{};
    spot.sketch->frame = leaning.sketch->frame;
    spot.sketch->frame->origin = leaning.sketch->frame->point({0, 0}, 6);  // the top face
    spot.sketch->circles.push_back({{5, 10}, 2});
    const FeatureId spotId = doc.addFeature(spot);
    doc.addFeature(FeatureType::Cut, "", {{"sketch", static_cast<double>(spotId)}, {"depth", 4.0}});
    result = ctrl3d::geom::buildModel(*kernel, doc);
    REQUIRE(result.errors.empty());
    const double pi = 3.14159265358979323846;
    CHECK(kernel->volume(result.shape) == Approx(1200.0 - pi * 4.0 * 4.0).epsilon(1e-6));
    (void)blockId;
}

TEST_CASE("trimming removes the piece between crossings") {
    using ctrl3d::core::ConstraintType;
    using ctrl3d::core::PointKind;
    using ctrl3d::core::SketchConstraint;

    // A long horizontal line crossed by two vertical ones at x = 10 and x = 30.
    Sketch sketch;
    sketch.lines.push_back({{0, 0}, {40, 0}});
    sketch.lines.push_back({{10, -5}, {10, 5}});
    sketch.lines.push_back({{30, -5}, {30, 5}});
    SketchConstraint level;
    level.type = ConstraintType::Horizontal;
    level.entity = 0;
    sketch.constraints.push_back(level);
    SketchConstraint length;
    length.type = ConstraintType::Length;
    length.entity = 0;
    length.value = 40;
    sketch.constraints.push_back(length);
    SketchConstraint tie;  // the far end of the long line, tied to the origin
    tie.type = ConstraintType::DistanceX;
    tie.a.kind = PointKind::Origin;
    tie.b.kind = PointKind::LineEnd;
    tie.b.index = 0;
    tie.value = 40;
    sketch.constraints.push_back(tie);

    // The middle goes: two lines remain, the dimension of the far end follows it.
    Sketch middle = sketch;
    REQUIRE(ctrl3d::core::trimLine(middle, 0, {20, 0.3}));
    REQUIRE(middle.lines.size() == 4);
    CHECK(middle.lines[0].a.x == Approx(0.0));
    CHECK(middle.lines[0].b.x == Approx(10.0));
    CHECK(middle.lines[3].a.x == Approx(30.0));
    CHECK(middle.lines[3].b.x == Approx(40.0));
    int levels = 0, lengths = 0, ties = 0;
    for (const SketchConstraint& c : middle.constraints) {
        levels += c.type == ConstraintType::Horizontal;
        lengths += c.type == ConstraintType::Length;
        if (c.type == ConstraintType::DistanceX) {
            ++ties;
            CHECK(c.b.index == 3);
        }
    }
    CHECK(levels == 2);   // both halves stay level
    CHECK(lengths == 0);  // 40 mm no longer fits either
    CHECK(ties == 1);
    CHECK(ctrl3d::core::solve(middle));

    // An end goes: the line is shortened, and what held that end is dropped.
    Sketch end = sketch;
    REQUIRE(ctrl3d::core::trimLine(end, 0, {37, 0}));
    REQUIRE(end.lines.size() == 3);
    CHECK(end.lines[0].b.x == Approx(30.0));
    // "Horizontal" is left, and the new end is tied to the line that cut it.
    REQUIRE(end.constraints.size() == 2);
    CHECK(end.constraints[1].type == ConstraintType::PointOnLine);
    CHECK(end.constraints[1].entity == 2);
    CHECK(end.constraints[1].a.kind == PointKind::LineEnd);
    // Moving the cutting line brings the two together again: the end lies on it.
    end.lines[2] = {{25, -5}, {25, 5}};
    REQUIRE(ctrl3d::core::solve(end));
    CHECK(end.lines[0].b.x == Approx(end.lines[2].a.x).margin(1e-6));
    CHECK(end.lines[2].a.x == Approx(end.lines[2].b.x).margin(1e-6));
    CHECK(end.lines[0].b.x < 29.0);
    CHECK(end.lines[0].b.y == Approx(0.0).margin(1e-6));
    Sketch start = sketch;
    REQUIRE(ctrl3d::core::trimLine(start, 0, {2, 0}));
    CHECK(start.lines[0].a.x == Approx(10.0));
    CHECK(start.lines[0].b.x == Approx(40.0));

    // A line nothing crosses goes whole.
    REQUIRE(ctrl3d::core::trimLine(start, 1, {10, 4}));  // crossed by line 0 at its middle: upper half goes
    CHECK(start.lines[1].b.y == Approx(0.0));
    Sketch lone;
    lone.lines.push_back({{0, 0}, {5, 5}});
    REQUIRE(ctrl3d::core::trimLine(lone, 0, {1, 1}));
    CHECK(lone.lines.empty());
    CHECK_FALSE(ctrl3d::core::trimLine(lone, 0, {1, 1}));

    // A circle cut by a line through its centre becomes a half circle.
    Sketch round;
    round.circles.push_back({{0, 0}, 10});
    round.lines.push_back({{-20, 0}, {20, 0}});
    REQUIRE(ctrl3d::core::trimCircle(round, 0, {0, 10}));  // the upper half goes
    CHECK(round.circles.empty());
    REQUIRE(round.arcs.size() == 1);
    CHECK(round.arcs[0].a.x == Approx(-10.0));  // counter-clockwise through the bottom
    CHECK(round.arcs[0].b.x == Approx(10.0));
    CHECK(round.arcs[0].a.y == Approx(0.0).margin(1e-9));
    // And the line between the arc's ends can go too, leaving its two stubs.
    REQUIRE(ctrl3d::core::trimLine(round, 0, {0, 0}));
    REQUIRE(round.lines.size() == 2);
    CHECK(round.lines[0].b.x == Approx(-10.0));
    CHECK(round.lines[1].a.x == Approx(10.0));

    // An arc crossed once loses the side that was picked.
    Sketch bow;
    bow.arcs.push_back({{0, 0}, {10, 0}, {-10, 0}});  // the upper half circle
    bow.lines.push_back({{0, 0}, {0, 20}});
    REQUIRE(ctrl3d::core::trimArc(bow, 0, {-7, 7}));
    REQUIRE(bow.arcs.size() == 1);
    CHECK(bow.arcs[0].a.x == Approx(10.0));
    CHECK(bow.arcs[0].b.x == Approx(0.0).margin(1e-9));
    CHECK(bow.arcs[0].b.y == Approx(10.0));
}

TEST_CASE("a shell hollows the body and opens it at a face") {
    const auto kernel = ctrl3d::geom::createKernel();
    Document doc;
    Feature outline;
    outline.type = FeatureType::Sketch;
    outline.sketch = Sketch{};
    addRectangle(*outline.sketch, 0, 0, 40, 30);
    const FeatureId outlineId = doc.addFeature(outline);
    doc.addFeature(FeatureType::Extrude, "",
                   {{"sketch", static_cast<double>(outlineId)}, {"depth", 20.0}});
    Feature shell;
    shell.type = FeatureType::Shell;
    shell.params = {{"thickness", 2.0}};
    const FeatureId shellId = doc.addFeature(shell);
    // Without a face to open it is refused, whichever kernel.
    const auto refused = ctrl3d::geom::buildModel(*kernel, doc);
    REQUIRE_FALSE(refused.errors.empty());
    CHECK(refused.errors.back().find("face to open") != std::string::npos);
    if (!kernel->isExact()) {
        return;
    }

    // The top face: the one whose every corner is at z = 20.
    REQUIRE(doc.setSuppressed(shellId, true));
    const auto solid = ctrl3d::geom::buildModel(*kernel, doc);
    REQUIRE(solid.errors.empty());
    const ctrl3d::geom::Mesh mesh = kernel->tessellate(solid.shape);
    int top = -1;
    std::vector<bool> flatTop;
    for (std::size_t t = 0; t < mesh.triangleFace.size(); ++t) {
        const std::size_t face = mesh.triangleFace[t];
        if (face >= flatTop.size()) {
            flatTop.resize(face + 1, true);
        }
        for (int corner = 0; corner < 3; ++corner) {
            const std::size_t v = static_cast<std::size_t>(mesh.indices[t * 3 + static_cast<std::size_t>(corner)]) * 3;
            if (std::abs(mesh.positions[v + 2] - 20.0f) > 1e-4f) {
                flatTop[face] = false;
            }
        }
    }
    for (std::size_t face = 0; face < flatTop.size(); ++face) {
        if (flatTop[face]) {
            top = static_cast<int>(face);
        }
    }
    REQUIRE(top >= 0);

    Feature open = *doc.find(shellId);
    REQUIRE(doc.removeFeature(shellId));
    open.id = 0;
    open.suppressed = false;
    open.faces = {top};
    const FeatureId openId = doc.addFeature(open);
    auto result = ctrl3d::geom::buildModel(*kernel, doc);
    REQUIRE(result.errors.empty());
    // A 36 x 26 pocket, 18 deep, is gone from the 40 x 30 x 20 block.
    CHECK(kernel->volume(result.shape) == Approx(40.0 * 30 * 20 - 36.0 * 26 * 18).epsilon(1e-6));

    // Outwards the block stays and walls are added round it.
    REQUIRE(doc.setParams(openId, {{"thickness", 2.0}, {"outward", 1.0}}));
    result = ctrl3d::geom::buildModel(*kernel, doc);
    REQUIRE(result.errors.empty());
    CHECK(kernel->volume(result.shape) == Approx(44.0 * 34 * 22 - 40.0 * 30 * 20).epsilon(1e-6));
}

TEST_CASE("the section of a hole follows its type") {
    using ctrl3d::geom::holeSection;
    std::string error;
    Feature hole;
    hole.type = FeatureType::Hole;
    hole.params = {{"diameter", 6.0}, {"depth", 12.0}};
    std::vector<ctrl3d::core::Point2> section = holeSection(hole, error);
    REQUIRE(section.size() == 4);
    CHECK(section[1].x == Approx(3.0));
    CHECK(section[1].y == Approx(-12.0));

    hole.params = {{"diameter", 6.6}, {"depth", 20.0}, {"holeType", 1.0}, {"headDiameter", 11.0}, {"headDepth", 6.8}};
    section = holeSection(hole, error);
    REQUIRE(section.size() == 6);
    CHECK(section[3].x == Approx(5.5));
    CHECK(section[3].y == Approx(-6.8));

    // A 90 degree countersink is as deep as it is wider than the bore, per side.
    hole.params = {{"diameter", 5.5}, {"depth", 20.0}, {"holeType", 2.0}, {"headDiameter", 11.0}};
    section = holeSection(hole, error);
    REQUIRE(section.size() == 5);
    CHECK(section[2].y == Approx(-2.75));
    CHECK(section[3].x == Approx(5.5));
    CHECK(section[3].y == Approx(0.0));

    hole.params = {{"diameter", 6.0}};
    CHECK(holeSection(hole, error).empty());  // no depth
    hole.params = {{"diameter", 6.0}, {"depth", 5.0}, {"holeType", 1.0}, {"headDiameter", 5.0}, {"headDepth", 2.0}};
    CHECK(holeSection(hole, error).empty());  // a head narrower than the bore
    hole.params = {{"diameter", 6.0}, {"depth", 5.0}, {"holeType", 1.0}, {"headDiameter", 9.0}, {"headDepth", 7.0}};
    CHECK(holeSection(hole, error).empty());  // a head deeper than the hole
    CHECK_FALSE(error.empty());
}

TEST_CASE("holes are drilled where the circles of a sketch are") {
    const auto kernel = ctrl3d::geom::createKernel();
    if (!kernel->isExact()) {
        return;
    }
    const double pi = 3.14159265358979323846;
    Document doc;
    Feature outline;
    outline.type = FeatureType::Sketch;
    outline.sketch = Sketch{};
    addRectangle(*outline.sketch, 0, 0, 100, 60);
    const FeatureId outlineId = doc.addFeature(outline);
    doc.addFeature(FeatureType::Extrude, "",
                   {{"sketch", static_cast<double>(outlineId)}, {"depth", 10.0}});
    Feature spots;  // on the top face
    spots.type = FeatureType::Sketch;
    spots.sketch = Sketch{};
    spots.sketch->offset = 10.0;
    spots.sketch->circles.push_back({{20, 30}, 1});
    spots.sketch->circles.push_back({{70, 30}, 1});
    const FeatureId spotsId = doc.addFeature(spots);
    const double plate = 100.0 * 60.0 * 10.0;
    const double sketch = static_cast<double>(spotsId);

    const FeatureId holeId = doc.addFeature(
        FeatureType::Hole, "", {{"sketch", sketch}, {"diameter", 6.0}, {"through", 1.0}});
    auto result = ctrl3d::geom::buildModel(*kernel, doc);
    REQUIRE(result.errors.empty());
    CHECK(kernel->volume(result.shape) == Approx(plate - 2 * pi * 9.0 * 10.0).epsilon(1e-6));

    REQUIRE(doc.setParams(holeId, {{"sketch", sketch}, {"diameter", 6.0}, {"depth", 4.0}}));
    result = ctrl3d::geom::buildModel(*kernel, doc);
    REQUIRE(result.errors.empty());
    CHECK(kernel->volume(result.shape) == Approx(plate - 2 * pi * 9.0 * 4.0).epsilon(1e-6));

    REQUIRE(doc.setParams(holeId, {{"sketch", sketch}, {"diameter", 6.6}, {"through", 1.0}, {"holeType", 1.0},
                                   {"headDiameter", 11.0}, {"headDepth", 6.8}}));
    result = ctrl3d::geom::buildModel(*kernel, doc);
    REQUIRE(result.errors.empty());
    const double counterbore = pi * 3.3 * 3.3 * 10.0 + pi * (5.5 * 5.5 - 3.3 * 3.3) * 6.8;
    CHECK(kernel->volume(result.shape) == Approx(plate - 2 * counterbore).epsilon(1e-6));

    REQUIRE(doc.setParams(holeId, {{"sketch", sketch}, {"diameter", 5.5}, {"through", 1.0}, {"holeType", 2.0},
                                   {"headDiameter", 11.0}}));
    result = ctrl3d::geom::buildModel(*kernel, doc);
    REQUIRE(result.errors.empty());
    const double cone = pi * 2.75 / 3.0 * (5.5 * 5.5 + 5.5 * 2.75 + 2.75 * 2.75);
    const double countersink = cone + pi * 2.75 * 2.75 * (10.0 - 2.75);
    CHECK(kernel->volume(result.shape) == Approx(plate - 2 * countersink).epsilon(1e-6));

    // Holes can be repeated like cuts.
    Feature row;
    row.type = FeatureType::LinearPattern;
    row.sources = {holeId};
    row.params = {{"count", 2}, {"spacing", 15}, {"dirY", 1}, {"dirX", 0}};
    doc.addFeature(row);
    result = ctrl3d::geom::buildModel(*kernel, doc);
    REQUIRE(result.errors.empty());
    CHECK(kernel->volume(result.shape) == Approx(plate - 4 * countersink).epsilon(1e-6));
}

TEST_CASE("lines and arcs that follow one another make a path") {
    using ctrl3d::core::findPath;
    Sketch sketch;
    sketch.lines.push_back({{0, 0}, {-30, 0}});
    // A quarter turn that leaves the line's end: counter-clockwise it runs
    // the other way, from (-40, 10) to (-30, 0).
    sketch.arcs.push_back({{-30, 10}, {-40, 10}, {-30, 0}});
    auto path = findPath(sketch);
    REQUIRE(path);
    CHECK_FALSE(path->closed);
    REQUIRE(path->points.size() == 3);
    CHECK(path->points[0].x == Approx(0.0));
    CHECK(path->points[2].x == Approx(-40.0));
    REQUIRE(path->edges.size() == 2);
    CHECK_FALSE(path->edges[0].isArc);
    CHECK(path->edges[1].isArc);
    CHECK_FALSE(path->edges[1].counterClockwise);  // walked against the arc's own direction

    // From the other end when that one is nearer.
    path = findPath(sketch, {-40, 12});
    REQUIRE(path);
    CHECK(path->points[0].x == Approx(-40.0));
    CHECK(path->edges[0].counterClockwise);

    // A closed chain, a branch and two separate pieces.
    Sketch square;
    addRectangle(square, 0, 0, 10, 10);
    path = findPath(square);
    REQUIRE(path);
    CHECK(path->closed);
    CHECK(path->points.size() == 5);
    sketch.lines.push_back({{-30, 0}, {-30, -20}});
    CHECK_FALSE(findPath(sketch));
    Sketch apart;
    apart.lines.push_back({{0, 0}, {10, 0}});
    apart.lines.push_back({{20, 0}, {30, 0}});
    CHECK_FALSE(findPath(apart));
    CHECK_FALSE(findPath(Sketch{}));
}

TEST_CASE("a profile swept along a path, and sections joined by a loft") {
    const auto kernel = ctrl3d::geom::createKernel();
    Document doc;
    Feature disc;  // a circle of radius 2 on the front plane
    disc.type = FeatureType::Sketch;
    disc.sketch = Sketch{};
    disc.sketch->circles.push_back({{0, 0}, 2});
    const FeatureId discId = doc.addFeature(disc);
    Feature route;  // on the right plane: 30 mm along Z, then a quarter turn of radius 10 towards Y
    route.type = FeatureType::Sketch;
    route.sketch = Sketch{};
    route.sketch->plane = ctrl3d::core::SketchPlane::Right;
    route.sketch->lines.push_back({{0, 0}, {-30, 0}});
    route.sketch->arcs.push_back({{-30, 10}, {-40, 10}, {-30, 0}});
    const FeatureId routeId = doc.addFeature(route);
    Feature sweep;
    sweep.type = FeatureType::Sweep;
    sweep.sketches = {discId, routeId};
    const FeatureId sweepId = doc.addFeature(sweep);
    // The sketches of a sweep count as used by it.
    CHECK(ctrl3d::geom::sketchesOf(*doc.find(sweepId)).size() == 2);
    if (!kernel->isExact()) {
        CHECK(ctrl3d::geom::buildModel(*kernel, doc).errors.size() == 1);
        return;
    }
    const double pi = 3.14159265358979323846;
    auto result = ctrl3d::geom::buildModel(*kernel, doc);
    REQUIRE(result.errors.empty());
    // The area of the profile times the length its centre travels.
    CHECK(kernel->volume(result.shape) == Approx(pi * 4.0 * (30.0 + pi / 2.0 * 10.0)).epsilon(1e-4));

    // A loft from a 20 mm square up to a 10 mm square 30 mm higher: a frustum.
    Document tower;
    Feature base;
    base.type = FeatureType::Sketch;
    base.sketch = Sketch{};
    addRectangle(*base.sketch, -10, -10, 10, 10);
    const FeatureId baseId = tower.addFeature(base);
    Feature top;
    top.type = FeatureType::Sketch;
    top.sketch = Sketch{};
    top.sketch->offset = 30.0;
    addRectangle(*top.sketch, -5, -5, 5, 5);
    const FeatureId topId = tower.addFeature(top);
    Feature loft;
    loft.type = FeatureType::Loft;
    loft.sketches = {baseId, topId};
    loft.params = {{"ruled", 1.0}};
    tower.addFeature(loft);
    result = ctrl3d::geom::buildModel(*kernel, tower);
    REQUIRE(result.errors.empty());
    CHECK(kernel->volume(result.shape) == Approx(30.0 / 3.0 * (400.0 + 100.0 + 200.0)).epsilon(1e-6));
}

TEST_CASE("construction lines stay out of profiles and paths") {
    Sketch sketch;
    addRectangle(sketch, 0, 0, 20, 10);
    sketch.lines.push_back({{10, -5}, {10, 15}, true});  // an axis through the middle
    REQUIRE(ctrl3d::core::findProfiles(sketch).size() == 1);
    CHECK(ctrl3d::core::findLoops(sketch).front().points.size() == 4);
    // As a real line it would make the sketch a branching chain.
    Sketch path;
    path.lines.push_back({{0, 0}, {10, 0}});
    path.lines.push_back({{10, 0}, {10, 10}});
    path.lines.push_back({{10, 0}, {20, 0}, true});
    REQUIRE(ctrl3d::core::findPath(path));
    CHECK(ctrl3d::core::findPath(path)->points.size() == 3);
}

TEST_CASE("a slot, a mirror image and an offset are made from what is drawn") {
    using namespace ctrl3d::core;
    const double pi = 3.14159265358979323846;

    // A slot 30 long between centres, 5 in radius.
    const Sketch slot = makeSlot({0, 0}, {30, 0}, 5);
    REQUIRE(slot.lines.size() == 2);
    REQUIRE(slot.arcs.size() == 2);
    const std::vector<Profile> profiles = findProfiles(slot);
    REQUIRE(profiles.size() == 1);
    CHECK(std::abs(area(profiles[0].outer)) == Approx(30.0 * 10.0 + pi * 25.0).epsilon(1e-3));
    CHECK(makeSlot({0, 0}, {0, 0}, 5).empty());
    CHECK(makeSlot({0, 0}, {30, 0}, 0).empty());

    // Mirror about a vertical construction line at x = 0.
    Sketch half;
    half.lines.push_back({{0, -10}, {0, 10}, true});
    half.lines.push_back({{0, 0}, {10, 0}});
    half.lines.push_back({{10, 0}, {10, 8}});
    half.circles.push_back({{5, 4}, 1});
    half.arcs.push_back({{10, 8}, {12, 8}, {10, 10}});  // a quarter turn, counter-clockwise
    REQUIRE(mirrorAbout(half, 0));
    REQUIRE(half.lines.size() == 5);  // the axis itself is not doubled
    CHECK(half.lines[3].b.x == Approx(-10.0));
    CHECK(half.lines[4].a.x == Approx(-10.0));
    REQUIRE(half.circles.size() == 2);
    CHECK(half.circles[1].center.x == Approx(-5.0));
    REQUIRE(half.arcs.size() == 2);
    CHECK(half.arcs[1].center.x == Approx(-10.0));
    CHECK(half.arcs[1].a.y == Approx(10.0));  // the image runs the other way round
    CHECK(half.arcs[1].b.x == Approx(-12.0));
    CHECK_FALSE(mirrorAbout(half, 99));

    // Offset of a rectangle: every side moves out by 2, the corners stay sharp.
    Sketch box;
    addRectangle(box, 0, 0, 20, 10);
    const auto loop = loopThrough(box, EntityKind::Line, 2);
    REQUIRE(loop);
    const auto bigger = offsetLoop(*loop, 2.0);
    REQUIRE(bigger);
    REQUIRE(bigger->lines.size() == 4);
    REQUIRE(findProfiles(*bigger).size() == 1);
    CHECK(std::abs(area(findProfiles(*bigger)[0].outer)) == Approx(24.0 * 14.0));
    const auto smaller = offsetLoop(*loop, -3.0);
    REQUIRE(smaller);
    CHECK(std::abs(area(findProfiles(*smaller)[0].outer)) == Approx(14.0 * 4.0));
    CHECK_FALSE(offsetLoop(*loop, -6.0));  // more than half its height

    // Offset of a slot: the lines move, the half circles grow about their centres.
    const auto slotLoop = loopThrough(slot, EntityKind::Arc, 0);
    REQUIRE(slotLoop);
    const auto wider = offsetLoop(*slotLoop, 1.0);
    REQUIRE(wider);
    REQUIRE(wider->arcs.size() == 2);
    REQUIRE(findProfiles(*wider).size() == 1);
    CHECK(std::abs(area(findProfiles(*wider)[0].outer)) == Approx(30.0 * 12.0 + pi * 36.0).epsilon(1e-3));
    CHECK_FALSE(offsetLoop(*slotLoop, -5.0));  // the half circles would vanish

    // A circle, and something that is in no loop.
    Sketch ring;
    ring.circles.push_back({{0, 0}, 5});
    ring.lines.push_back({{20, 0}, {30, 0}});
    const auto circle = loopThrough(ring, EntityKind::Circle, 0);
    REQUIRE(circle);
    REQUIRE(offsetLoop(*circle, 2.5));
    CHECK(offsetLoop(*circle, 2.5)->circles[0].radius == Approx(7.5));
    CHECK_FALSE(loopThrough(ring, EntityKind::Line, 0));
}

TEST_CASE("a draft tilts the side faces of a block") {
    const auto kernel = ctrl3d::geom::createKernel();
    Document doc;
    Feature outline;
    outline.type = FeatureType::Sketch;
    outline.sketch = Sketch{};
    addRectangle(*outline.sketch, 0, 0, 40, 30);
    const FeatureId outlineId = doc.addFeature(outline);
    doc.addFeature(FeatureType::Extrude, "",
                   {{"sketch", static_cast<double>(outlineId)}, {"depth", 20.0}});
    if (!kernel->isExact()) {
        return;
    }
    // The bottom face: the one whose every corner is at z = 0.
    const auto solid = ctrl3d::geom::buildModel(*kernel, doc);
    REQUIRE(solid.errors.empty());
    const ctrl3d::geom::Mesh mesh = kernel->tessellate(solid.shape);
    std::vector<bool> flat;
    for (std::size_t t = 0; t < mesh.triangleFace.size(); ++t) {
        const std::size_t face = mesh.triangleFace[t];
        if (face >= flat.size()) {
            flat.resize(face + 1, true);
        }
        for (std::size_t corner = 0; corner < 3; ++corner) {
            const std::size_t v = static_cast<std::size_t>(mesh.indices[t * 3 + corner]) * 3;
            if (std::abs(mesh.positions[v + 2]) > 1e-4f) {
                flat[face] = false;
            }
        }
    }
    int bottom = -1;
    for (std::size_t face = 0; face < flat.size(); ++face) {
        if (flat[face]) {
            bottom = static_cast<int>(face);
        }
    }
    REQUIRE(bottom >= 0);

    // Five degrees inwards from the bottom: the block narrows towards the top.
    const double t = std::tan(5.0 * 3.14159265358979323846 / 180.0);
    const double a = 40.0, b = 30.0, h = 20.0;
    const FeatureId draftId = doc.addFeature(
        FeatureType::Draft, "", {{"angle", 5.0}, {"neutral", static_cast<double>(bottom)}});
    auto result = ctrl3d::geom::buildModel(*kernel, doc);
    REQUIRE(result.errors.empty());
    CHECK(kernel->volume(result.shape) ==
          Approx(a * b * h - (a + b) * t * h * h + 4.0 / 3.0 * t * t * h * h * h).epsilon(1e-6));

    // The other way it widens.
    REQUIRE(doc.setParams(draftId, {{"angle", -5.0}, {"neutral", static_cast<double>(bottom)}}));
    result = ctrl3d::geom::buildModel(*kernel, doc);
    REQUIRE(result.errors.empty());
    CHECK(kernel->volume(result.shape) ==
          Approx(a * b * h + (a + b) * t * h * h + 4.0 / 3.0 * t * t * h * h * h).epsilon(1e-6));

    // No angle, or no face to start from, is refused.
    REQUIRE(doc.setParams(draftId, {{"angle", 0.0}, {"neutral", static_cast<double>(bottom)}}));
    CHECK(ctrl3d::geom::buildModel(*kernel, doc).errors.size() == 1);
    REQUIRE(doc.setParams(draftId, {{"angle", 5.0}}));
    CHECK(ctrl3d::geom::buildModel(*kernel, doc).errors.size() == 1);
}

TEST_CASE("a rib fills from its sketched line to the body") {
    const auto kernel = ctrl3d::geom::createKernel();
    Document doc;
    // An angle bracket: a base 100 x 10 and a wall 10 x 80, 40 deep.
    Feature outline;
    outline.type = FeatureType::Sketch;
    outline.sketch = Sketch{};
    const std::vector<Point2> corners = {{0, 0}, {100, 0}, {100, 10}, {10, 10}, {10, 80}, {0, 80}};
    for (std::size_t i = 0; i < corners.size(); ++i) {
        outline.sketch->lines.push_back({corners[i], corners[(i + 1) % corners.size()]});
    }
    const FeatureId outlineId = doc.addFeature(outline);
    Feature bracket;
    bracket.type = FeatureType::Extrude;
    bracket.sketches = {outlineId};
    bracket.params = {{"depth", 40.0}};
    doc.addFeature(bracket);

    // The free edge of the rib: from the wall down to the base, in the
    // middle of the bracket.
    Feature edge;
    edge.type = FeatureType::Sketch;
    edge.sketch = Sketch{};
    edge.sketch->offset = 20.0;
    edge.sketch->lines.push_back({{10, 60}, {70, 10}});
    const FeatureId edgeId = doc.addFeature(edge);
    Feature rib;
    rib.type = FeatureType::Rib;
    rib.sketches = {edgeId};
    rib.params = {{"thickness", 6.0}};
    const FeatureId ribId = doc.addFeature(rib);

    auto result = ctrl3d::geom::buildModel(*kernel, doc);
    if (!kernel->isExact()) {
        REQUIRE(result.errors.size() >= 1);  // no solid kernel: it says so
        return;
    }
    REQUIRE(result.errors.empty());
    const double bracketVolume = (100.0 * 10.0 + 10.0 * 70.0) * 40.0;
    const double ribVolume = 0.5 * 50.0 * 60.0 * 6.0;
    CHECK(kernel->volume(result.shape) == Approx(bracketVolume + ribVolume).epsilon(1e-6));

    // The same whichever side is tried first.
    REQUIRE(doc.setParams(ribId, {{"thickness", 6.0}, {"flip", 1.0}}));
    result = ctrl3d::geom::buildModel(*kernel, doc);
    REQUIRE(result.errors.empty());
    CHECK(kernel->volume(result.shape) == Approx(bracketVolume + ribVolume).epsilon(1e-6));

    // A line beside the bracket: what it would fill runs past the body.
    Sketch loose;
    loose.offset = 20.0;
    loose.lines.push_back({{130, 60}, {170, 40}});
    REQUIRE(doc.setSketch(edgeId, loose));
    result = ctrl3d::geom::buildModel(*kernel, doc);
    REQUIRE(result.errors.size() == 1);
    CHECK(result.errors[0].find("does not reach the body") != std::string::npos);
    CHECK(kernel->volume(result.shape) == Approx(bracketVolume).epsilon(1e-6));

    // A closed shape is not the edge of a rib.
    Sketch closed;
    closed.offset = 20.0;
    closed.lines = {{{20, 20}, {40, 20}}, {{40, 20}, {30, 40}}, {{30, 40}, {20, 20}}};
    REQUIRE(doc.setSketch(edgeId, closed));
    result = ctrl3d::geom::buildModel(*kernel, doc);
    REQUIRE(result.errors.size() == 1);
    CHECK(result.errors[0].find("open line") != std::string::npos);

    CHECK(featureTypeFromString("Rib") == FeatureType::Rib);
}
