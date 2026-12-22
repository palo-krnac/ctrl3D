#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>

#include "ctrl3d/core/Document.h"
#include "ctrl3d/core/Weldment.h"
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
