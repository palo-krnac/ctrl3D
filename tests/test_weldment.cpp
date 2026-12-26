#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>

#include "ctrl3d/core/Document.h"
#include "ctrl3d/core/Weldment.h"
#include "ctrl3d/geom/AssemblyModel.h"
#include "ctrl3d/geom/Weldment.h"
#include "ctrl3d/geom/Model.h"

using namespace ctrl3d::core;
using Catch::Approx;

namespace {
Sketch frame(double width, double height) {
    Sketch sketch;
    const std::vector<Point2> corners = {{0, 0}, {width, 0}, {width, height}, {0, height}};
    for (std::size_t i = 0; i < corners.size(); ++i) {
        sketch.lines.push_back({corners[i], corners[(i + 1) % corners.size()]});
    }
    return sketch;
}
}  // namespace

TEST_CASE("The section of every kind of bar", "[weldment]") {
    MemberProfile tube;
    const auto hollow = memberSection(tube);
    REQUIRE(hollow);
    // Rounded as rolled (outside 2t, inside t): 40 x 40 x 3 as the table, 4.21 cm².
    CHECK(area(hollow->outer) - area(hollow->holes[0]) ==
          Approx(40.0 * 40.0 - 34.0 * 34.0 - (4.0 - 3.14159265358979) * (36.0 - 9.0)));

    MemberProfile angle{MemberKind::Angle, 50.0, 30.0, 4.0};
    const auto ell = memberSection(angle);
    REQUIRE(ell);
    // The root rounded 1.3 t (filled in), the two toes half that (cut off).
    const double corner = 1.0 - 3.14159265358979 / 4.0;
    CHECK(area(ell->outer) == Approx(50.0 * 4.0 + 26.0 * 4.0 + corner * 5.2 * 5.2 - 2.0 * corner * 2.0 * 2.0));

    MemberProfile pipe{MemberKind::RoundTube, 30.0, 0.0, 2.0};
    const auto ring = memberSection(pipe);
    REQUIRE(ring);
    CHECK(ring->holes[0].radius == Approx(13.0));
    CHECK(sizeText(pipe) == "30 x 2");
    CHECK(sizeText(tube) == "40 x 40 x 3");

    std::string error;
    MemberProfile solid{MemberKind::RectTube, 40.0, 40.0, 25.0};
    CHECK_FALSE(memberSection(solid, &error));
    CHECK(error.find("wall") != std::string::npos);
}

TEST_CASE("Members of a frame are mitred where two meet", "[weldment]") {
    MemberProfile tube;  // 40 x 40 x 3
    const auto members = membersOf(frame(600.0, 400.0), tube, true);
    REQUIRE(members.size() == 4);
    for (const Member& member : members) {
        CHECK(member.start.mitred);
        CHECK(member.end.mitred);
        CHECK(member.end.angle == Approx(45.0));
        CHECK(member.end.extension == Approx(20.0));
    }
    // The long side reaches the outer corner of the frame.
    CHECK(members[0].length == Approx(640.0));
    CHECK(members[1].length == Approx(440.0));

    std::vector<CutRow> rows;
    addToCutList(rows, members, tube);
    REQUIRE(rows.size() == 2);
    CHECK(rows[0].length == Approx(640.0));
    CHECK(rows[0].count == 2);
    CHECK(rows[1].count == 2);

    // A bar across the middle stops at the sides of the two it ends on.
    Sketch braced = frame(600.0, 400.0);
    braced.lines.push_back({{300, 0}, {300, 400}});
    const auto withBrace = membersOf(braced, tube, true);
    REQUIRE(withBrace.size() == 5);
    CHECK(withBrace[4].length == Approx(360.0));
    CHECK(withBrace[4].start.angle == Approx(90.0));
    CHECK(withBrace[0].end.mitred);  // the frame itself is untouched

    // Without mitres the bars are as long as the lines.
    const auto square = membersOf(frame(600.0, 400.0), tube, false);
    CHECK(square[0].length == Approx(600.0));
    CHECK_FALSE(square[0].end.mitred);
}

TEST_CASE("Three members at a point and loose ends are cut square", "[weldment]") {
    Sketch tee;
    tee.lines.push_back({{0, 0}, {100, 0}});
    tee.lines.push_back({{100, 0}, {200, 0}});
    tee.lines.push_back({{100, 0}, {100, 80}});
    tee.lines.push_back({{0, 50}, {40, 50}, true});  // construction: no member
    MemberProfile tube;
    const auto members = membersOf(tee, tube, true);
    REQUIRE(members.size() == 3);
    for (const Member& member : members) {
        CHECK_FALSE(member.start.mitred);
        CHECK_FALSE(member.end.mitred);
    }
    std::string error;
    CHECK(membersOf(Sketch{}, tube, true, &error).empty());
    CHECK(error.find("no line") != std::string::npos);
}

TEST_CASE("A structural member builds a mitred frame", "[weldment]") {
    const auto kernel = ctrl3d::geom::createKernel();
    Document doc;
    Feature lines;
    lines.type = FeatureType::Sketch;
    lines.sketch = frame(600.0, 400.0);
    const FeatureId sketchId = doc.addFeature(lines);
    Feature member;
    member.type = FeatureType::StructuralMember;
    member.sketches = {sketchId};
    member.params = {{"profile", 0.0}, {"width", 40.0}, {"height", 40.0}, {"wall", 3.0}};
    const FeatureId memberId = doc.addFeature(member);

    const auto rows = ctrl3d::geom::cutListOf(doc);
    REQUIRE(rows.size() == 2);
    CHECK(rows[0].count == 2);
    CHECK(rows[0].startAngle == Approx(45.0));

    auto result = ctrl3d::geom::buildModel(*kernel, doc);
    if (!kernel->isExact()) {
        REQUIRE(result.errors.size() == 1);
        return;
    }
    REQUIRE(result.errors.empty());
    // Mitred bars fill the frame exactly: section area times the sketched length.
    const double section = 40.0 * 40.0 - 34.0 * 34.0 - (4.0 - 3.14159265358979) * (36.0 - 9.0);  // corners rounded
    CHECK(kernel->volume(result.shape) == Approx(section * 2000.0).epsilon(1e-6));

    // A brace across the middle is trimmed to the frame.
    Sketch braced = frame(600.0, 400.0);
    braced.lines.push_back({{300, 0}, {300, 400}});
    REQUIRE(doc.setSketch(sketchId, braced));
    result = ctrl3d::geom::buildModel(*kernel, doc);
    REQUIRE(result.errors.empty());
    CHECK(kernel->volume(result.shape) == Approx(section * 2360.0).epsilon(1e-6));

    // A round bar, ends square: the bars overlap in the corners.
    REQUIRE(doc.setParams(memberId, {{"profile", 4.0}, {"width", 20.0}, {"miter", 0.0}}));
    result = ctrl3d::geom::buildModel(*kernel, doc);
    REQUIRE(result.errors.empty());
    CHECK(kernel->volume(result.shape) < std::acos(-1.0) * 100.0 * 2400.0);
    CHECK(kernel->volume(result.shape) > std::acos(-1.0) * 100.0 * 2250.0);

    REQUIRE(doc.setParams(memberId, {{"profile", 0.0}, {"width", 40.0}, {"height", 40.0}, {"wall", 30.0}}));
    result = ctrl3d::geom::buildModel(*kernel, doc);
    REQUIRE(result.errors.size() == 1);
    CHECK(featureTypeFromString("StructuralMember") == FeatureType::StructuralMember);
}

namespace {

namespace geom = ctrl3d::geom;

FeatureId addSketch(Document& doc, const std::vector<std::array<double, 4>>& lines, const ctrl3d::core::SketchFrame& frame) {
    Feature made;
    made.type = FeatureType::Sketch;
    made.sketch = Sketch{};
    made.sketch->frame = frame;
    for (const auto& l : lines) made.sketch->lines.push_back({{l[0], l[1]}, {l[2], l[3]}});
    return doc.addFeature(made);
}
FeatureId addBars(Document& doc, FeatureId sketch, std::map<std::string, double> params) {
    Feature made;
    made.type = FeatureType::StructuralMember;
    made.sketches = {sketch};
    params.insert({{"trim", 1.0}, {"width", 40.0}, {"height", 40.0}, {"wall", 3.0}});
    made.params = std::move(params);
    return doc.addFeature(made);
}
const ctrl3d::core::SketchFrame kFloor{};   // x, y, looking up along z
ctrl3d::core::SketchFrame wall(double y) { return {{0, y, 0}, {1, 0, 0}, {0, 0, 1}, {0, -1, 0}}; }
const double kTube = 40.0 * 40.0 - 34.0 * 34.0 - (4.0 - std::acos(-1.0)) * (36.0 - 9.0);

// The pieces fill the body, none lying in another.
geom::WeldList whole(geom::Kernel& kernel, const Document& doc) {
    const auto built = geom::buildModel(kernel, doc);
    for (const std::string& error : built.errors) UNSCOPED_INFO(error);
    REQUIRE(built.errors.empty());
    const geom::WeldList list = geom::weldList(kernel, doc);
    double sum = 0.0;
    for (const auto& piece : list.pieces) sum += kernel.volume(piece.shape);
    CHECK(sum == Approx(kernel.volume(built.shape)).epsilon(1e-5));
    // Every piece is its item's part, placed.
    for (const auto& item : list.items)
        for (std::size_t i = 0; i < item.pieces.size(); ++i) {
            const auto there = kernel.properties(kernel.transformed(item.shape, item.places[i]));
            const auto here = kernel.properties(list.pieces[item.pieces[i]].shape);
            CHECK(there.volume == Approx(here.volume).epsilon(1e-6));
            for (int k = 0; k < 3; ++k) CHECK(there.center[k] == Approx(here.center[k]).margin(0.02));
        }
    return list;
}

}  // namespace

TEST_CASE("The pieces of a frame, their bill and their welds", "[weldment]") {
    const auto kernel = geom::createKernel();
    if (!kernel->isExact()) return;
    Document doc;
    const FeatureId base = addSketch(doc, {{0, 0, 600, 0}, {600, 0, 600, 400}, {600, 400, 0, 400}, {0, 400, 0, 0}, {300, 0, 300, 400}}, kFloor);
    addBars(doc, base, {});
    geom::WeldList list = whole(*kernel, doc);
    REQUIRE(list.pieces.size() == 5);
    REQUIRE(list.items.size() == 3);
    CHECK(list.items[0].length == Approx(640.0));
    CHECK(list.items[0].pieces.size() == 2);
    CHECK(list.items[0].angle[0] == Approx(45.0));
    CHECK(list.items[1].length == Approx(440.0));
    CHECK(list.items[2].length == Approx(360.0));
    CHECK(list.items[2].angle[0] == Approx(90.0));
    CHECK(list.mass == Approx(kTube * 2360.0 * 7850e-9).epsilon(1e-4));
    // Four mitres, flush outside, and the brace: along its two flat sides and across, round its corners.
    const auto seams = geom::weldSeams(*kernel, list);
    const auto rows = geom::weldRows(list, seams);
    int butts = 0, fillets = 0;
    double brace = 0.0;
    for (const auto& row : rows) {
        (row.fillet ? fillets : butts) += row.count;
        if (row.itemB == 2) brace += row.length * row.count;
    }
    CHECK(butts == 6);   // the mitres, and the flush sides of the brace
    CHECK(fillets == 2);
    CHECK(brace == Approx(2.0 * (4.0 * 28.0 + std::acos(-1.0) * 12.0)).margin(0.1));   // all round both its ends
    for (const auto& seam : seams) {
        if (!seam.fillet) {
            CHECK(seam.length > 2.0 * 28.0 - 0.1);
            CHECK(seam.length < 4.0 * 40.0 * std::sqrt(2.0));
            CHECK(seam.throat == Approx(3.0));
        } else {
            CHECK(seam.throat == Approx(2.0));
            CHECK(seam.length < 160.0);
            CHECK(seam.length > 50.0);
        }
    }
    CHECK(geom::weldMetal(seams) > 0.0);
    CHECK_FALSE(geom::weldBeads(*kernel, list, seams).isNull());
    // Cut out of one 6 m bar.
    const auto cutting = geom::weldCutting(doc, list, {"a", "b", "c"}, {6000.0}, 3.0);
    REQUIRE(cutting.size() == 1);
    CHECK(cutting[0].massPerMetre == Approx(kTube * 7.85e-3));
    REQUIRE(cutting[0].bars.size() == 1);
    CHECK(cutting[0].bars[0].cuts.size() == 5);

    // Posts on the corners in a frame of their own stop on top of it.
    for (const double y : {0.0, 400.0}) {
        const FeatureId posts = addSketch(doc, {{0, 0, 0, 500}, {600, 0, 600, 500}}, wall(y));
        addBars(doc, posts, {});
    }
    list = whole(*kernel, doc);
    REQUIRE(list.items.size() == 4);
    CHECK(list.items[1].length == Approx(480.0));
    CHECK(list.items[1].pieces.size() == 4);
    CHECK_FALSE(list.items[1].shaped[0]);

    // A hole through one post makes it a part of its own.
    Feature circle;
    circle.type = FeatureType::Sketch;
    circle.sketch = Sketch{};
    circle.sketch->frame = wall(0.0);
    circle.sketch->circles.push_back({{0.0, 300.0}, 5.0});
    const FeatureId hole = doc.addFeature(circle);
    Feature cut;
    cut.type = FeatureType::Cut;
    cut.sketches = {hole};
    cut.params = {{"depth", 30.0}, {"flip", 0.0}};
    doc.addFeature(cut);
    list = whole(*kernel, doc);
    REQUIRE(list.items.size() == 5);
    CHECK(list.pieces.size() == 9);
}

TEST_CASE("Bars are cut to what they run into", "[weldment]") {
    const auto kernel = geom::createKernel();
    if (!kernel->isExact()) return;
    SECTION("a corner where one runs through") {
        for (const double corner : {2.0, 3.0}) {
            Document doc;
            addBars(doc, addSketch(doc, {{0, 0, 600, 0}, {600, 0, 600, 400}}, kFloor), {{"miter", corner}});
            const auto list = whole(*kernel, doc);
            REQUIRE(list.items.size() == 2);
            CHECK(list.items[0].length == Approx(corner == 2.0 ? 620.0 : 580.0));
            CHECK(list.items[1].length == Approx(corner == 2.0 ? 380.0 : 420.0));
        }
    }
    SECTION("a corner of three, the third one across it") {
        Document doc;
        addBars(doc, addSketch(doc, {{0, 0, 600, 0}, {0, 0, 0, 600}, {0, 0, 400, 400}}, kFloor), {});
        const auto list = whole(*kernel, doc);
        REQUIRE(list.pieces.size() == 3);
        REQUIRE(list.items.size() >= 2);
    }
    SECTION("four at a cross, two running straight on") {
        Document doc;
        addBars(doc, addSketch(doc, {{-300, 0, 0, 0}, {0, 0, 300, 0}, {0, 0, 0, 300}, {0, 0, 0, -300}}, kFloor), {});
        const auto list = whole(*kernel, doc);
        REQUIRE(list.pieces.size() == 4);
        REQUIRE(list.items.size() == 2);
        CHECK(list.items[0].length == Approx(300.0));
        CHECK(list.items[1].length == Approx(280.0));
    }
    SECTION("a round tube shaped to another") {
        Document doc;
        addBars(doc, addSketch(doc, {{0, 0, 600, 0}, {200, 0, 400, 300}}, kFloor), {{"profile", 1.0}, {"width", 48.3}, {"wall", 3.2}});
        const auto list = whole(*kernel, doc);
        REQUIRE(list.items.size() == 2);
        CHECK((list.items[1].shaped[0] || list.items[1].shaped[1]));
        const auto seams = geom::weldSeams(*kernel, list);
        double length = 0.0;
        for (const auto& seam : seams) length += seam.length;
        // Once round the tube where it meets the other at 56 degrees, not twice.
        CHECK(length > std::acos(-1.0) * 48.3);
        CHECK(length < std::acos(-1.0) * 48.3 * 1.5);
    }
    SECTION("a brace between the flanges of beams") {
        Document doc;
        const std::map<std::string, double> beam = {{"profile", 5.0}, {"width", 100.0}, {"height", 200.0}, {"wall", 5.6}, {"flange", 8.5}, {"root", 12.0}};
        addBars(doc, addSketch(doc, {{0, 0, 1000, 0}, {0, 800, 1000, 800}}, kFloor), beam);
        addBars(doc, addSketch(doc, {{500, 0, 500, 800}}, kFloor), {{"width", 60.0}, {"height", 60.0}});
        const auto list = whole(*kernel, doc);
        REQUIRE(list.items.size() == 2);
        double tube = 0.0, rolled = 0.0;
        for (const auto& item : list.items) (item.pieces.size() == 1 ? tube : rolled) = item.length;
        CHECK(rolled == Approx(1000.0));
        CHECK(tube == Approx(800.0 - 5.6));
    }
    SECTION("an older bar that ends on a new one") {
        Document doc;
        addBars(doc, addSketch(doc, {{300, 0, 300, 400}}, kFloor), {});
        addBars(doc, addSketch(doc, {{0, 0, 600, 0}}, kFloor), {});
        const auto list = whole(*kernel, doc);
        REQUIRE(list.items.size() == 2);
        CHECK(list.items[1].length == Approx(380.0));
    }
    SECTION("turned sections") {
        Document doc;
        addBars(doc, addSketch(doc, {{0, 0, 600, 0}, {600, 0, 600, 400}, {600, 400, 0, 400}, {0, 400, 0, 0}}, kFloor), {{"width", 80.0}, {"turn", 90.0}});
        const auto list = whole(*kernel, doc);
        REQUIRE(list.items.size() == 2);
        CHECK(list.items[0].length == Approx(640.0));   // 40 wide in the plane as it is turned
    }
    SECTION("channels: a left one is no right one") {
        Document doc;
        addBars(doc, addSketch(doc, {{0, 0, 600, 0}, {600, 0, 600, 600}, {600, 600, 0, 600}, {0, 600, 0, 0}}, kFloor),
                {{"profile", 6.0}, {"width", 50.0}, {"height", 100.0}, {"wall", 5.0}, {"flange", 8.0}, {"root", 9.0}});
        const auto list = whole(*kernel, doc);
        REQUIRE(list.items.size() == 1);
        CHECK(list.items[0].pieces.size() == 4);
    }
}

TEST_CASE("End caps and gussets", "[weldment]") {
    const auto kernel = geom::createKernel();
    if (!kernel->isExact()) return;
    Document doc;
    addBars(doc, addSketch(doc, {{0, 0, 600, 0}, {0, 0, 0, 400}}, kFloor), {});
    const auto faceAt = [&](std::array<double, 3> at, std::array<double, 3> way) {
        const auto built = geom::buildModel(*kernel, doc);
        const geom::Mesh mesh = kernel->tessellate(built.shape);
        int best = -1;
        for (int f = 0; f < 200; ++f) {
            const auto anchor = geom::faceAnchor(mesh, f);
            if (!anchor || anchor->kind != ctrl3d::core::MateAnchor::Kind::Plane) continue;
            double off = 0.0, same = 0.0;
            for (std::size_t k = 0; k < 3; ++k) off += (anchor->point[k] - at[k]) * way[k], same += anchor->direction[k] * way[k];
            if (std::abs(off) < 1e-3 && same > 0.999) best = f;
        }
        REQUIRE(best >= 0);
        return best;
    };
    const double before = kernel->volume(geom::buildModel(*kernel, doc).shape);
    const double round = 4.0 - std::acos(-1.0);
    Feature cap;
    cap.type = FeatureType::EndCap;
    cap.faces = {faceAt({600, 0, 0}, {1, 0, 0}), faceAt({0, 400, 0}, {0, 1, 0})};
    cap.params = {{"thickness", 4.0}};
    const FeatureId id = doc.addFeature(cap);
    auto list = whole(*kernel, doc);
    REQUIRE(list.items.size() == 3);
    CHECK(list.items[2].kind == geom::WeldBody::Kind::EndCap);
    CHECK(list.items[2].pieces.size() == 2);
    CHECK(list.items[2].size[0] == Approx(40.0));
    CHECK(kernel->volume(geom::buildModel(*kernel, doc).shape) == Approx(before + 8.0 * (1600.0 - round * 36.0)).epsilon(1e-6));
    // Inside the outline by 2 mm: a corner for a fillet weld all round.
    REQUIRE(doc.setParams(id, {{"thickness", 4.0}, {"inset", 2.0}}));
    list = whole(*kernel, doc);
    CHECK(list.items[2].size[0] == Approx(36.0));
    int fillets = 0;
    for (const auto& seam : geom::weldSeams(*kernel, list))
        if (seam.fillet) {
            ++fillets;
            CHECK(seam.length == Approx(4.0 * 28.0 + std::acos(-1.0) * 8.0).margin(0.01));
        }
    CHECK(fillets == 2);
    // Flush: the bars are cut shorter by it.
    REQUIRE(doc.setParams(id, {{"thickness", 4.0}, {"position", 1.0}}));
    list = whole(*kernel, doc);
    CHECK(list.items[0].length == Approx(616.0));
    // Inside.
    REQUIRE(doc.setParams(id, {{"thickness", 4.0}, {"position", 2.0}, {"setback", 3.0}}));
    list = whole(*kernel, doc);
    CHECK(list.items[0].length == Approx(620.0));
    CHECK(list.items[2].size[0] == Approx(34.0));

    Feature gusset;
    gusset.type = FeatureType::Gusset;
    gusset.faces = {faceAt({300, 20, 0}, {0, 1, 0}), faceAt({20, 200, 0}, {1, 0, 0})};
    gusset.params = {{"thickness", 5.0}, {"leg1", 100.0}, {"leg2", 80.0}};
    const double without = kernel->volume(geom::buildModel(*kernel, doc).shape);
    const FeatureId plate = doc.addFeature(gusset);
    list = whole(*kernel, doc);
    REQUIRE(list.items.size() == 4);
    CHECK(list.items[3].kind == geom::WeldBody::Kind::Gusset);
    CHECK(list.items[3].size[0] == Approx(100.0));
    CHECK(list.items[3].size[1] == Approx(80.0));
    CHECK(kernel->volume(geom::buildModel(*kernel, doc).shape) == Approx(without + 5.0 * 4000.0).epsilon(1e-6));
    // Two of them, with toes and a notch.
    REQUIRE(doc.setParams(plate, {{"thickness", 4.0}, {"leg1", 100.0}, {"leg2", 80.0}, {"toe", 10.0}, {"notch", 8.0}, {"count", 2.0}, {"spacing", 16.0}}));
    list = whole(*kernel, doc);
    CHECK(list.items[3].pieces.size() == 2);
    // The outline: 0,0 100,0 100,10 10,80 0,80 without the corner of 8.
    const double area = (100.0 * 10.0 + (100.0 * 80.0 - 10.0 * 10.0) + 10.0 * 80.0) / 2.0 - 32.0;
    CHECK(kernel->volume(list.items[3].shape) == Approx(4.0 * area).epsilon(1e-6));
    // Too wide for the faces.
    REQUIRE(doc.setParams(plate, {{"thickness", 60.0}, {"leg1", 100.0}}));
    CHECK(geom::buildModel(*kernel, doc).errors.size() == 1);
    CHECK(featureTypeFromString("EndCap") == FeatureType::EndCap);
    CHECK(featureTypeFromString("Gusset") == FeatureType::Gusset);
}
