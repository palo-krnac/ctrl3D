#include <set>
#include <algorithm>
#include <cmath>
#include <map>
#include <string>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "ctrl3d/core/Cables.h"
#include "ctrl3d/core/Motion.h"
#include "ctrl3d/core/Piping.h"

using namespace ctrl3d::core;
using namespace ctrl3d::core::piping;

namespace {
double wallOf(const std::string& standard, const std::string& size, const std::string& name) {
    for (const PipeWall& wall : pipeWalls(standard, size)) {
        if (wall.name.find(name) != std::string::npos) {
            return wall.thickness;
        }
    }
    return 0.0;
}
}  // namespace

TEST_CASE("pipe sizes and walls follow their standards") {
    // ISO 4200 / EN 10220 series 1 and ASME B36.10M outside diameters.
    CHECK(findPipeSize("en10220", "DN50")->outside == Catch::Approx(60.3));
    CHECK(findPipeSize("en10220", "DN65")->outside == Catch::Approx(76.1));
    CHECK(findPipeSize("asme-b36.10", "NPS 2-1/2")->outside == Catch::Approx(73.0));
    CHECK(findPipeSize("asme-b36.10", "NPS 5")->outside == Catch::Approx(141.3));
    CHECK(findPipeSize("en10255", "DN150")->outside == Catch::Approx(165.1));
    CHECK(findPipeSize("din11850", "DN50")->outside == Catch::Approx(53.0));
    // The usual wall first: DIN 2448 normal for EN 10220, Sch 40 (STD over NPS 10), 10S stainless.
    CHECK(pipeWalls("en10220", "DN50").front().thickness == Catch::Approx(2.9));
    CHECK(pipeWalls("en10220", "DN200").front().thickness == Catch::Approx(6.3));
    CHECK(pipeWalls("asme-b36.10", "NPS 2").front().name == "Sch 40 / STD");
    CHECK(pipeWalls("asme-b36.10", "NPS 2").front().thickness == Catch::Approx(3.91));
    CHECK(pipeWalls("asme-b36.10", "NPS 16").front().name.find("STD") != std::string::npos);
    CHECK(pipeWalls("asme-b36.19", "NPS 2").front().name == "10S");
    CHECK(wallOf("asme-b36.10", "NPS 4", "Sch 80") == Catch::Approx(8.56));
    CHECK(wallOf("asme-b36.10", "NPS 12", "Sch 40") == Catch::Approx(10.31));
    CHECK(wallOf("asme-b36.10", "NPS 12", "STD") == Catch::Approx(9.53));
    CHECK(wallOf("asme-b36.10", "NPS 8", "XXS") == Catch::Approx(22.23));
    // Stainless schedules only by B36.19M, carbon ones only by B36.10M.
    for (const PipeWall& wall : pipeWalls("asme-b36.19", "NPS 6")) {
        CHECK(wall.name.find("Sch") == std::string::npos);
    }
    for (const PipeWall& wall : pipeWalls("asme-b36.10", "NPS 6")) {
        CHECK(wall.name.find("10S") == std::string::npos);
    }
    // EN 10255 medium, light and heavy; PE 100 by SDR with its pressure.
    CHECK(pipeWalls("en10255", "DN25").front().thickness == Catch::Approx(3.2));
    const auto pe = pipeWalls("en12201", "110");
    REQUIRE(!pe.empty());
    CHECK(pe.front().name == "SDR 11 (PN 16)");
    CHECK(pe.front().thickness == Catch::Approx(10.0));
    CHECK(pipeWalls("en12201", "63").front().thickness == Catch::Approx(5.8));
    // The mass of a metre: 60.3 x 2.9 steel is 4.11 kg.
    CHECK(pipeMassPerMetre(60.3, 2.9, 7850.0) == Catch::Approx(4.105).margin(0.01));
}

TEST_CASE("pipe ends are bevelled by EN ISO 9692-1 and ASME B16.25") {
    // ASME B16.25: 37.5 degrees and a 1.6 mm land; NPS 2 Sch 80 (5.54 wall).
    const EndProfile asme = endProfile(EndKind::BevelAsme, 60.3, 5.54);
    REQUIRE(asme.points.size() == 3);
    CHECK(asme.points[1].x - asme.points[0].x == Catch::Approx(1.6));
    CHECK(asme.points[2].y == Catch::Approx((5.54 - 1.6) * std::tan(37.5 * 3.14159265358979 / 180.0)));
    // Over 22 mm: 37.5 degrees to 19 mm from the bore, then 10 degrees.
    const EndProfile heavy = endProfile(EndKind::BevelAsme, 610.0, 59.54);
    REQUIRE(heavy.points.size() == 4);
    CHECK(heavy.points[2].x - heavy.points[0].x == Catch::Approx(19.0));
    const double tail = (heavy.points[3].y - heavy.points[2].y) / (heavy.points[3].x - heavy.points[2].x);
    CHECK(tail == Catch::Approx(std::tan(10.0 * 3.14159265358979 / 180.0)));
    // EN ISO 9692-1: thin walls only squared, a V of 60 degrees with a 1 mm root face above 3 mm.
    CHECK(endProfile(EndKind::BevelIso, 33.7, 2.6).points.size() == 2);
    const EndProfile iso = endProfile(EndKind::BevelIso, 114.3, 6.3);
    CHECK(iso.points[2].y == Catch::Approx(5.3 * std::tan(30.0 * 3.14159265358979 / 180.0)));
    // A J: its flank leans 10 degrees from the end's plane.
    const EndProfile j = endProfile(EndKind::JBevel, 219.1, 23.01);
    REQUIRE(j.points.size() > 4);
    CHECK(j.points.back().x == Catch::Approx(219.1 / 2.0));
    CHECK(j.points[1].y == 0.0);
}

TEST_CASE("a pipe is chosen field by field and named for drawings") {
    const auto fields = pipingFields(PipingKind::Pipe, {{"standard", "asme-b36.10"}, {"size", "DN50"}});
    REQUIRE(fields.size() == 6);
    CHECK(fields[1].value == "NPS 2");  // a size the standard lacks falls back to its usual one
    CHECK(fields[3].value == "bevel-asme");
    CHECK(fields[5].number);
    const auto chosen = completeChoice(PipingKind::Pipe, {{"standard", "en10220"}, {"size", "DN100"}, {"length", "6000"}});
    CHECK(pipingDesignation(PipingKind::Pipe, chosen) == "Pipe EN 10220 - 114.3 x 3.6 - 6000");
    CHECK(pipingDesignation(PipingKind::Pipe, completeChoice(PipingKind::Pipe, {{"standard", "en12201"}, {"size", "110"}})) ==
          "Pipe EN 12201 - 110 x 10 SDR 11 - 1000");
    std::string error;
    const auto part = pipingPart(PipingKind::Pipe, chosen, &error);
    REQUIRE(part.has_value());
    CHECK(part->name() == "Pipe EN 10220 - 114.3 x 3.6 - 6000");
    CHECK(part->appearance().material == "steel");
    CHECK(part->properties().at("Mass per metre") == "9.83 kg/m");
    // A thread only on threaded pipe (elsewhere the end falls back to the usual one); a pipe too
    // short for its bevels is refused.
    CHECK(completeChoice(PipingKind::Pipe, {{"standard", "en10220"}, {"end1", "threaded"}}).at("end1") == "bevel-iso");
    CHECK(completeChoice(PipingKind::Pipe, {{"standard", "en10255"}, {"end1", "threaded"}}).at("end1") == "threaded");
    CHECK(!pipingPart(PipingKind::Pipe,
                      completeChoice(PipingKind::Pipe, {{"standard", "asme-b36.10"}, {"size", "NPS 24"}, {"wall", "Sch 160"}, {"length", "20"}}),
                      &error));
    CHECK(error.find("too short") != std::string::npos);
}

TEST_CASE("butt-welding fittings follow ASME B16.9") {
    // Centre-to-end and lengths of B16.9.
    REQUIRE(buttWeldSizes("4") != nullptr);
    CHECK(buttWeldSizes("4")->longRadius90 == 152);
    CHECK(buttWeldSizes("4")->longRadius45 == 64);
    CHECK(buttWeldSizes("4")->shortRadius90 == 102);
    CHECK(buttWeldSizes("6")->teeRun == 143);
    CHECK(buttWeldSizes("12")->cap == 152);
    CHECK(buttWeldSizes("2")->stubLong == 152);
    CHECK(buttWeldSizes("2")->stubShort == 64);
    CHECK(buttWeldSizes("1/2")->shortRadius90 == 0);  // no short radius below NPS 1
    CHECK((*reducingTee("6", "4"))[1] == 130);
    CHECK((*reducingTee("6", "6"))[1] == 143);
    CHECK(!reducingTee("6", "1"));
    CHECK(*reducerLength("8", "6") == 152);
    CHECK(!reducerLength("8", "2"));
    // Fields: a reducing tee offers only the outlets B16.9 makes; a reducer the smaller ends.
    const auto tee = pipingFields(PipingKind::Tee, {{"standard", "asme-b16.9"}, {"size", "NPS 6"}});
    REQUIRE(tee[2].id == "branch");
    CHECK(tee[2].options.front() == "NPS 6");
    CHECK(std::find(tee[2].options.begin(), tee[2].options.end(), "NPS 2-1/2") != tee[2].options.end());
    CHECK(std::find(tee[2].options.begin(), tee[2].options.end(), "NPS 2") == tee[2].options.end());
    const auto reducer = pipingFields(PipingKind::Reducer, {{"standard", "en10253-2"}, {"size", "DN150"}});
    CHECK(reducer[2].options.front() == "DN125");
    // Names.
    CHECK(pipingDesignation(PipingKind::Elbow, {{"standard", "asme-b16.9"}, {"size", "NPS 6"}}) ==
          "Elbow 90° LR ASME B16.9 - NPS 6 Sch 40");
    CHECK(pipingDesignation(PipingKind::Tee, {{"size", "DN150"}, {"branch", "DN100"}}) ==
          "Tee reducing EN 10253-2 - 168.3 x 4.5 / 114.3 x 3.6");
    CHECK(pipingOptionName("radius", "sr") == "Short radius 1D (SR, EN 10253 type 2D)");
}

TEST_CASE("fittings have their ports where the pipes join them") {
    // A 90 degree long radius elbow NPS 4: in at the origin, out a bend radius across and up.
    const auto elbow = pipingPorts(PipingKind::Elbow, {{"standard", "asme-b16.9"}, {"size", "NPS 4"}});
    REQUIRE(elbow.size() == 2);
    CHECK(elbow[1].point[0] == Catch::Approx(152.0));
    CHECK(elbow[1].point[1] == Catch::Approx(152.0));
    CHECK(elbow[1].direction[0] == Catch::Approx(1.0));
    // A 45 degree one reaches B (64 mm) from the crossing of its ends' axes.
    const auto half = pipingPorts(PipingKind::Elbow, {{"standard", "asme-b16.9"}, {"size", "NPS 4"}, {"angle", "45"}});
    const double reach = half[1].point[1] - half[1].point[0];  // y - x of the end: B + B cos 45 - B sin 45 ... the corner at (0, B)
    CHECK(half[1].point[0] == Catch::Approx(64.0 * std::sin(45.0 * 3.14159265358979 / 180.0)).margin(0.01));
    CHECK(reach > 0.0);
    // A tee: run ends at plus and minus C, the branch at M.
    const auto tee = pipingPorts(PipingKind::Tee, {{"standard", "asme-b16.9"}, {"size", "NPS 6"}, {"branch", "NPS 4"}});
    REQUIRE(tee.size() == 3);
    CHECK(tee[0].point[1] == Catch::Approx(-143.0));
    CHECK(tee[2].point[0] == Catch::Approx(130.0));
    CHECK(tee[2].outside == Catch::Approx(114.3));
    // An eccentric reducer's small end is off the axis, flat on one side.
    const auto eccentric = pipingPorts(PipingKind::Reducer, {{"size", "DN100"}, {"small", "DN50"}, {"type", "eccentric"}});
    REQUIRE(eccentric.size() == 2);
    CHECK(eccentric[1].point[0] == Catch::Approx(-(114.3 - 60.3) / 2.0));
    CHECK(eccentric[1].point[1] == Catch::Approx(102.0));
    for (PipingKind kind : {PipingKind::Elbow, PipingKind::Tee, PipingKind::Reducer, PipingKind::Cap, PipingKind::StubEnd}) {
        std::string error;
        CHECK(pipingPart(kind, {}, &error).has_value());
    }
}

TEST_CASE("flanges follow EN 1092-1 and ASME B16.5") {
    // EN 1092-1 type 11, PN 16 DN 50: D 165, K 125, 4 x 18 for M16, C2 18, H2 45, d1 102 x 3.
    const auto en = flangeDims("en1092-1", "11", "PN16", "DN50");
    REQUIRE(en);
    CHECK(en->outside == Catch::Approx(165));
    CHECK(en->boltCircle == Catch::Approx(125));
    CHECK(en->holes == 4);
    CHECK(en->hole == Catch::Approx(18));
    CHECK(en->bolt == "M16");
    CHECK(en->thickness == Catch::Approx(18));
    CHECK(en->length == Catch::Approx(45));
    CHECK(en->raisedFace == Catch::Approx(102));
    CHECK(en->raisedHeight == Catch::Approx(3));
    CHECK(en->pipeOutside == Catch::Approx(60.3));
    // PN 40 from DN 100 is larger; PN 2.5 takes PN 6; PN 10 and PN 16 part from DN 200.
    CHECK(flangeDims("en1092-1", "11", "PN40", "DN100")->outside == Catch::Approx(235));
    CHECK(flangeDims("en1092-1", "11", "PN2.5", "DN100")->outside == Catch::Approx(210));
    CHECK(flangeDims("en1092-1", "11", "PN10", "DN200")->holes == 8);
    CHECK(flangeDims("en1092-1", "11", "PN16", "DN200")->holes == 12);
    CHECK(flangeDims("en1092-1", "11", "PN400", "DN200")->bolt == "M45");
    // Plate (01), blind (05), hubbed threaded (13), and the facings.
    const auto plate = flangeDims("en1092-1", "01", "PN16", "DN50");
    CHECK(plate->thickness == Catch::Approx(20));
    CHECK(plate->bore == Catch::Approx(61.5));
    CHECK(flangeDims("en1092-1", "05", "PN6", "DN100")->thickness == Catch::Approx(16));
    CHECK(flangeDims("en1092-1", "13", "PN16", "DN50")->thread == "Rp 2");
    CHECK_FALSE(flangeDims("en1092-1", "13", "PN16", "DN200"));
    CHECK_FALSE(flangeDims("en1092-1", "01", "PN63", "DN50"));
    CHECK(flangeDims("en1092-1", "11", "PN16", "DN50", "A")->raisedHeight == 0.0);
    CHECK(flangeFacings("en1092-1", "11", "PN100").front() == "B2");
    CHECK(flangeRatings("en1092-1", "11").size() == 11);

    // ASME B16.5 Class 300 NPS 4 weld neck: O 255, W 200, 8 x 22.2 for 3/4", tf 31.8, Y 85.6.
    const auto wn = flangeDims("asme-b16.5", "wn", "Class 300", "NPS 4");
    REQUIRE(wn);
    CHECK(wn->outside == Catch::Approx(255));
    CHECK(wn->boltCircle == Catch::Approx(200));
    CHECK(wn->holes == 8);
    CHECK(wn->bolt == "3/4\"");
    CHECK(wn->boltDiameter == Catch::Approx(19.05));
    CHECK(wn->thickness == Catch::Approx(31.8));
    CHECK(wn->raisedHeight == Catch::Approx(1.6));
    CHECK(flangeDims("asme-b16.5", "wn", "Class 600", "NPS 4")->raisedHeight == Catch::Approx(6.4));
    // A ring joint: R37 at Class 300 NPS 4, its groove and raised portion.
    const auto rtj = flangeDims("asme-b16.5", "wn", "Class 300", "NPS 4", "rtj");
    REQUIRE(rtj);
    CHECK(rtj->ring == "R37");
    CHECK(rtj->ringPitch == Catch::Approx(149.23));
    CHECK(rtj->ringDepth == Catch::Approx(7.92));
    CHECK(rtj->raisedFace == Catch::Approx(175));
    CHECK(rtj->thickness == Catch::Approx(31.8 - 1.6 + 6.4));
    CHECK_FALSE(flangeDims("asme-b16.5", "wn", "Class 150", "NPS 1/2", "rtj"));
    // No Class 2500 above NPS 12; socket welding up to NPS 3; slip-on bores.
    CHECK_FALSE(flangeDims("asme-b16.5", "wn", "Class 2500", "NPS 14"));
    CHECK(flangeDims("asme-b16.5", "sw", "Class 150", "NPS 1")->socketDepth == Catch::Approx(13));
    CHECK_FALSE(flangeDims("asme-b16.5", "sw", "Class 150", "NPS 4"));
    CHECK(flangeDims("asme-b16.5", "so", "Class 150", "NPS 2")->bore == Catch::Approx(62.0));
    CHECK(flangeDims("asme-b16.5", "lj", "Class 150", "NPS 2")->raisedHeight == 0.0);
}

TEST_CASE("gaskets and stud bolts fit their flanges") {
    // EN 1514-1 IBC DN 50 PN 16: 61 x 107; full face to the flange's outside with its holes.
    const auto ibc = gasketDims("en1514-1", "ibc", "PN16", "DN50", 2.0);
    REQUIRE(ibc);
    CHECK(ibc->inside == Catch::Approx(61));
    CHECK(ibc->outside == Catch::Approx(107));
    const auto ff = gasketDims("en1514-1", "ff", "PN16", "DN50", 2.0);
    CHECK(ff->outside == Catch::Approx(165));
    CHECK(ff->holes == 4);
    // ASME B16.21 Class 150 NPS 2: 104.8 outside (to the studs).
    CHECK(gasketDims("asme-b16.21", "ibc", "Class 150", "NPS 2", 1.6)->outside == Catch::Approx(104.8).margin(0.1));
    const auto ring = gasketDims("asme-b16.20", "octagonal", "Class 600", "NPS 2", 0.0);
    REQUIRE(ring);
    CHECK(ring->name == "Ring gasket ASME B16.20 R23 octagonal");
    CHECK(ring->ringWidth == Catch::Approx(11.11));

    // EN: M16 to the next 5 mm over two flanges, a gasket, two nuts and some thread.
    const auto en = studSet("en1092-1", "11", "PN16", "DN50", "B1", 2.0);
    REQUIRE(en);
    CHECK(en->count == 4);
    CHECK(en->thread == "M16");
    CHECK(en->pitch == Catch::Approx(2.0));
    CHECK(en->length == Catch::Approx(75));
    // ASME: the B16.5 length for raised faces; longer for a ring joint.
    const auto asme = studSet("asme-b16.5", "wn", "Class 150", "NPS 2", "rf", 1.6);
    CHECK(asme->length == Catch::Approx(85));
    CHECK(studSet("asme-b16.5", "wn", "Class 600", "NPS 2", "rtj", 0.0)->length > studSet("asme-b16.5", "wn", "Class 600", "NPS 2", "rf", 1.6)->length);
}

TEST_CASE("a flange is chosen field by field, named and joins its pipe") {
    const PipingChoice en = completeChoice(PipingKind::Flange, {});
    CHECK(en.at("standard") == "en1092-1");
    CHECK(en.at("wall") == "2.9");
    CHECK(pipingDesignation(PipingKind::Flange, {}) == "Flange EN 1092-1/11/B1/DN50 x 2.9/PN16");
    CHECK(pipingDesignation(PipingKind::Flange, {{"standard", "asme-b16.5"}, {"rating", "Class 300"}, {"size", "NPS 4"}}) ==
          "Flange ASME B16.5 WN RF NPS 4 Class 300 Sch 40");
    CHECK(pipingDesignation(PipingKind::Flange, {{"standard", "custom"}}) == "Flange 165 x 18 - 4 x 18 on 125 - 60.3 x 2.9");
    // A ring joint a size is not made with falls back to its first facing.
    CHECK(completeChoice(PipingKind::Flange, {{"standard", "asme-b16.5"}, {"size", "NPS 1/2"}, {"facing", "rtj"}}).at("facing") == "rf");

    const auto ports = pipingPorts(PipingKind::Flange, {});
    REQUIRE(ports.size() == 2);
    CHECK(ports[0].point[1] == 0.0);
    CHECK(ports[0].direction[1] == -1.0);
    CHECK(ports[1].point[1] == Catch::Approx(45));
    CHECK(ports[1].wall == Catch::Approx(2.9));
    CHECK(pipingPorts(PipingKind::Flange, {{"type", "05"}}).size() == 1);

    // The generator refuses a flange that cannot be.
    std::string error;
    CHECK_FALSE(pipingPart(PipingKind::Flange, {{"standard", "custom"}, {"boltCircle", "160"}}, &error));
    CHECK(error.find("outside") != std::string::npos);
    CHECK(pipingPart(PipingKind::Flange, {{"standard", "custom"}}, &error));
    CHECK(pipingDesignation(PipingKind::Studs, {}) == "Stud bolt M16 x 75 (EN 1092-1 DN50 PN16)");
    CHECK(pipingDesignation(PipingKind::Gasket, {}) == "Gasket EN 1514-1 IBC DN50 PN16 - 2");
}

TEST_CASE("a pipe route becomes pipes cut to length, elbows, a tee, flanges and a cap") {
    PipeRoute route;
    route.name = "R1";
    route.spec = {{"size", "DN100"}};
    PipeRun main;
    main.points = {{0, 0, 0}, {2000, 0, 0}, {2000, 1500, 0}, {2000, 1500, 1000}};
    main.start = "flange";
    main.finish = "flange";
    PipeRun branch;
    branch.points = {{1000, 0, 0}, {1000, 0, 800}};
    branch.size = "DN50";
    branch.finish = "cap";
    route.runs = {main, branch};
    const RoutePlan plan = planRoute(route);
    CHECK(plan.problems.empty());
    const auto count = [&](PipingKind kind) {
        // (A joint's studs are one piece holding them all.)
        int n = 0;
        for (const RoutePiece& p : plan.pieces) n += p.kind == kind ? p.quantity : 0;
        return n;
    };
    CHECK(count(PipingKind::Elbow) == 2);
    CHECK(count(PipingKind::Flange) == 2);
    CHECK(count(PipingKind::Tee) == 1);
    CHECK(count(PipingKind::Cap) == 1);
    CHECK(count(PipingKind::Pipe) == 5);
    CHECK(plan.welds.size() == 10);
    // The first pipe: from the flange's neck (H2 52) to the tee (C 104.8 for DN 100 x DN 50).
    const auto tee = reducingTee("4", "2");
    REQUIRE(tee);
    const RoutePiece& first = *std::find_if(plan.pieces.begin(), plan.pieces.end(), [](const RoutePiece& p) { return p.kind == PipingKind::Pipe; });
    CHECK(first.length == Catch::Approx(1000.0 - (*tee)[0] - 52.0).margin(0.1));
    CHECK(first.placement.apply({0, 0, 0})[0] == Catch::Approx(52.0));
    CHECK(first.placement.apply({0, 1, 0})[0] == Catch::Approx(53.0));  // along the straight
    // Pipe in all: the polyline less what the fittings take.
    double fittings = 2 * 52.0 + 2 * (*tee)[0] + 4 * 152.4;  // flanges, the tee's run, two LR elbows' legs
    CHECK(plan.pipeLength == Catch::Approx(4500.0 - fittings + 800.0 - (*tee)[1]).margin(0.5));
    // The elbow's second end lies on the next straight.
    const RoutePiece& elbow = *std::find_if(plan.pieces.begin(), plan.pieces.end(), [](const RoutePiece& p) { return p.kind == PipingKind::Elbow; });
    const auto ports = pipingPorts(PipingKind::Elbow, elbow.choice);
    const auto end = elbow.placement.apply(ports[1].point);
    CHECK(end[0] == Catch::Approx(2000.0).margin(1e-6));
    CHECK(end[1] == Catch::Approx(152.4).margin(1e-6));
    // Lists: the pipes by size with their whole length; cuts longest first.
    const auto bill = routeBill(plan);
    const auto pipes = std::find_if(bill.begin(), bill.end(), [](const RouteBillLine& l) { return l.name == "Pipe EN 10220 - 114.3 x 3.6"; });
    REQUIRE(pipes != bill.end());
    CHECK(pipes->count == 4);
    const auto cuts = routeCuts(plan);
    CHECK(cuts.front().length >= cuts[1].length);
    // The branch takes its own usual wall.
    CHECK(std::any_of(bill.begin(), bill.end(), [](const RouteBillLine& l) { return l.name == "Pipe EN 10220 - 60.3 x 2.9"; }));

    // Kept as text and read back.
    const auto again = routeFromText(routeText(route));
    REQUIRE(again);
    CHECK(again->name == "R1");
    CHECK(again->runs.size() == 2);
    CHECK(again->runs[1].size == "DN50");
    CHECK(again->runs[0].finish == "flange");
    CHECK(again->runs[0].points[2][1] == 1500.0);
    CHECK(planRoute(*again).pipeLength == Catch::Approx(plan.pipeLength));
}

TEST_CASE("a route tells what it cannot make") {
    PipeRoute route;
    route.spec = {{"size", "DN100"}};
    PipeRun run;
    run.points = {{0, 0, 0}, {200, 0, 0}, {200, 200, 0}};  // 200 mm legs: less than two LR elbows need
    route.runs = {run};
    RoutePlan plan = planRoute(route);
    CHECK(plan.problems.empty());  // one elbow fits
    run.points = {{0, 0, 0}, {1000, 0, 0}, {1000, 200, 0}, {0, 200, 0}};  // two elbows on 200 mm
    route.runs = {run};
    plan = planRoute(route);
    REQUIRE(plan.problems.size() == 1);
    CHECK(plan.problems[0].find("too short") != std::string::npos);
    run.points = {{0, 0, 0}, {1000, 0, 0}, {0, 0, 0}};
    route.runs = {run};
    CHECK(planRoute(route).problems.size() == 1);  // back on itself
    // Any angle: an elbow cut to 30°; a branch not square to its run.
    const double a = 3.14159265358979 / 6.0;
    run.points = {{0, 0, 0}, {1000, 0, 0}, {1000 + 1000 * std::cos(a), 1000 * std::sin(a), 0}};
    route.runs = {run};
    plan = planRoute(route);
    CHECK(plan.problems.empty());
    CHECK(std::any_of(plan.pieces.begin(), plan.pieces.end(), [](const RoutePiece& p) { return p.name.rfind("Elbow 30° LR", 0) == 0; }));
    PipeRun slanted;
    slanted.points = {{500, 0, 0}, {800, 300, 0}};
    route.runs = {run, slanted};
    CHECK(planRoute(route).problems.size() == 1);
}

TEST_CASE("a route's isometric shows its pipes, welds, dimensions and lists") {
    PipeRoute route;
    route.name = "Line 1";
    route.spec = {{"size", "DN100"}};
    PipeRun main;
    main.points = {{0, 0, 0}, {2000, 0, 0}, {2000, 1500, 0}};
    main.start = "flange";
    main.finish = "cap";
    PipeRun branch;
    branch.points = {{800, 0, 0}, {800, 0, 600}};
    branch.size = "DN50";
    route.runs = {main, branch};
    const RoutePlan plan = planRoute(route);
    const Document document = routeIsometric(route, "Isometric Line 1");
    REQUIRE(document.type() == DocumentType::Drawing);
    const Sheet& sheet = document.drawing().sheets.front();
    CHECK(sheet.titleBlock.fields.at("title") == "Isometric Line 1");
    REQUIRE(sheet.annotations.size() == 1);
    const Annotation& lines = sheet.annotations.front();
    CHECK(lines.kind == AnnotationKind::Underlay);
    REQUIRE(lines.underlay);
    const auto onLayer = [&](const std::string& layer, bool filled) {
        return std::count_if(lines.underlay->paths.begin(), lines.underlay->paths.end(),
                             [&](const Underlay::Path& p) { return p.layer == layer && p.filled == filled; });
    };
    CHECK(onLayer("WELD", true) == static_cast<long>(plan.welds.size()));  // a dot for each weld
    CHECK(onLayer("PIPE", false) >= 2);                                    // the runs, the flange's strokes, the cap
    // Every straight's length written: 800 and 1200 on the first (the branch between), 1500, 600.
    std::vector<std::string> written;
    for (const auto& text : lines.underlay->texts) {
        if (text.layer == "DIM") written.push_back(text.text);
    }
    for (const char* value : {"800", "1200", "1500", "600"}) {
        CHECK(std::find(written.begin(), written.end(), value) != written.end());
    }
    // Inside the frame, left of the lists.
    CHECK(lines.underlay->low.x >= 20.0);
    CHECK(lines.underlay->high.x <= 260.0);
    REQUIRE(sheet.tables.size() == 2);
    CHECK(sheet.tables[0].cells.size() == routeBill(plan).size() + 1);
    CHECK(sheet.tables[1].cells.size() == routeCuts(plan).size() + 1);
}

TEST_CASE("EN 1092-1 facings C to H and spiral wound gaskets") {
    // DN 100: tongue 129 to 149 standing 5 mm, groove 128 to 150 4.5 mm deep, spigot 149, recess 150.
    const auto tongue = flangeDims("en1092-1", "11", "PN40", "DN100", "C");
    REQUIRE(tongue);
    CHECK(tongue->faceInner == Catch::Approx(129));
    CHECK(tongue->faceOuter == Catch::Approx(149));
    CHECK(tongue->faceHeight == Catch::Approx(5.0));
    const auto groove = flangeDims("en1092-1", "11", "PN40", "DN100", "D");
    CHECK(groove->faceInner == Catch::Approx(128));
    CHECK(groove->faceOuter == Catch::Approx(150));
    CHECK(groove->faceHeight == Catch::Approx(-4.5));
    CHECK(flangeDims("en1092-1", "05", "PN16", "DN50", "E")->faceOuter == Catch::Approx(87));
    CHECK(flangeDims("en1092-1", "11", "PN16", "DN50", "F")->faceOuter == Catch::Approx(88));
    CHECK(flangeDims("en1092-1", "11", "PN16", "DN600", "H")->faceHeight == Catch::Approx(-4.0));
    // The tongue fits the groove, the spigot the recess.
    CHECK(groove->faceInner < tongue->faceInner);
    CHECK(groove->faceOuter > tongue->faceOuter);
    // Not for PN 6, nor for plate flanges.
    CHECK_FALSE(flangeDims("en1092-1", "11", "PN6", "DN100", "C"));
    CHECK_FALSE(flangeDims("en1092-1", "01", "PN16", "DN100", "C"));
    // A loose flange clears its collar (DIN 2642 bores).
    CHECK(flangeDims("en1092-1", "02", "PN16", "DN50")->bore == Catch::Approx(65));

    // ASME B16.20 Class 300 NPS 4: winding 127 to 149.4, centering ring 181.1; inner ring 106.4.
    const auto spiral = gasketDims("asme-b16.20-sw", "cgi", "Class 300", "NPS 4", 0.0);
    REQUIRE(spiral);
    CHECK(spiral->windingInside == Catch::Approx(127));
    CHECK(spiral->windingOutside == Catch::Approx(149.4));
    CHECK(spiral->centeringRing == Catch::Approx(181.1));
    CHECK(spiral->innerRing == Catch::Approx(106.4));
    CHECK(spiral->thickness == Catch::Approx(4.45));
    CHECK(gasketDims("asme-b16.20-sw", "cg", "Class 300", "NPS 4", 0.0)->innerRing == 0.0);
    CHECK_FALSE(gasketDims("asme-b16.20-sw", "cg", "Class 2500", "NPS 14", 0.0));
    CHECK(pipingDesignation(PipingKind::Gasket, {{"standard", "asme-b16.20-sw"}}) == "Spiral wound gasket ASME B16.20 CG NPS 2 Class 150");
}

TEST_CASE("a route takes reducers where a run goes on in another size and flanged joints anywhere") {
    PipeRoute route;
    route.spec = {{"size", "DN100"}};
    PipeRun main;
    main.points = {{0, 0, 0}, {1000, 0, 0}, {2000, 0, 0}};
    main.flanges = {false, true, false};  // a flanged joint halfway
    PipeRun smaller;
    smaller.points = {{2000, 0, 0}, {3000, 0, 0}};
    smaller.size = "DN50";
    route.runs = {main, smaller};
    const RoutePlan plan = planRoute(route);
    REQUIRE(plan.problems.empty());
    const auto count = [&](PipingKind kind) {
        // (A joint's studs are one piece holding them all.)
        int n = 0;
        for (const RoutePiece& p : plan.pieces) n += p.kind == kind ? p.quantity : 0;
        return n;
    };
    CHECK(count(PipingKind::Reducer) == 1);
    CHECK(count(PipingKind::Flange) == 2);
    CHECK(count(PipingKind::Gasket) == 1);
    CHECK(count(PipingKind::Studs) == 8);  // DN 100 PN 16: 8 x M16
    // The pipes: up to the flanges' necks (H2 52) and the gasket, the reducer's length H on the small side.
    const auto h = reducerLength("4", "2");
    REQUIRE(h);
    CHECK(plan.pipeLength == Catch::Approx(2000.0 - 2 * 52.0 - 2.0 + 1000.0 - *h).margin(0.5));
    // Welds: two flange necks, the pipe to the reducer, the reducer to the small pipe; the flanged
    // joint itself is bolted.
    CHECK(plan.welds.size() == 4);
    // The parts list counts two nuts to each stud.
    const auto bill = routeBill(plan);
    const auto nuts = std::find_if(bill.begin(), bill.end(), [](const RouteBillLine& l) { return l.name == "Hexagon nut ISO 4032 - M16"; });
    REQUIRE(nuts != bill.end());
    CHECK(nuts->count == 16);
    // The flanged joint is kept as text.
    const auto again = routeFromText(routeText(route));
    REQUIRE(again);
    CHECK(again->runs[0].flangedAt(1));
    CHECK_FALSE(again->runs[0].flangedAt(0));
    // A run going on bent is refused; a flanged joint at a bend too.
    PipeRun bent = smaller;
    bent.points = {{2000, 0, 0}, {2000, 1000, 0}};
    route.runs = {main, bent};
    CHECK(planRoute(route).problems.size() == 1);
    PipeRun elbowed;
    elbowed.points = {{0, 0, 0}, {1000, 0, 0}, {1000, 1000, 0}};
    elbowed.flanges = {false, true, false};
    route.runs = {elbowed};
    CHECK(planRoute(route).problems.size() == 1);
}

TEST_CASE("valves take their face-to-face length from EN 558 and ASME B16.10") {
    CHECK(*valveLength("en558", "gate", "PN16", "DN100") == Catch::Approx(190.0));          // series 14
    CHECK(*valveLength("en558", "gate", "PN16", "DN100", "long") == Catch::Approx(300.0));  // series 15
    CHECK(*valveLength("en558", "globe", "PN16", "DN100") == Catch::Approx(350.0));         // series 1
    CHECK(*valveLength("en558", "butterfly", "PN16", "DN100") == Catch::Approx(52.0));      // series 20
    CHECK(*valveLength("asme-b16.10", "gate", "Class 150", "NPS 4") == Catch::Approx(229.0));
    CHECK_FALSE(valveLength("en558", "gate", "PN100", "DN100"));
    CHECK(valveSeries("ball", "") == 27);
    CHECK(pipingDesignation(PipingKind::Valve, {{"type", "gate"}}) == "Gate valve EN 558 series 14 - DN100 PN16");
    std::string error;
    for (const std::string& standard : {"en558", "asme-b16.10"}) {
        for (const std::string& type : valveTypes()) {
            INFO(standard << " " << type);
            CHECK(pipingPart(PipingKind::Valve, {{"standard", standard}, {"type", type}}, &error).has_value());
            const auto ports = pipingPorts(PipingKind::Valve, {{"standard", standard}, {"type", type}});
            REQUIRE(ports.size() == 2);
            const PipingChoice made = completeChoice(PipingKind::Valve, {{"standard", standard}, {"type", type}});
            CHECK(ports[1].point[1] == Catch::Approx(*valveLength(standard, type, made.at("rating"), made.at("size"))));
        }
    }
}

TEST_CASE("a route takes valves between flanges") {
    PipeRoute route;
    route.spec = {{"size", "DN100"}};
    PipeRun run;
    run.points = {{0, 0, 0}, {1000, 0, 0}, {2000, 0, 0}, {3000, 0, 0}};
    run.valves = {"", "gate", "butterfly", ""};
    route.runs = {run};
    const RoutePlan plan = planRoute(route);
    REQUIRE(plan.problems.empty());
    const auto count = [&](PipingKind kind) {
        // (A joint's studs are one piece holding them all.)
        int n = 0;
        for (const RoutePiece& p : plan.pieces) n += p.kind == kind ? p.quantity : 0;
        return n;
    };
    CHECK(count(PipingKind::Valve) == 2);
    CHECK(count(PipingKind::Flange) == 4);
    CHECK(count(PipingKind::Gasket) == 4);
    CHECK(count(PipingKind::Studs) == 8 + 8 + 8);  // two sets on the gate valve, one long set through the wafer
    CHECK(std::count_if(plan.pieces.begin(), plan.pieces.end(), [](const RoutePiece& p) { return p.kind == PipingKind::Studs; }) == 3);
    // The pipes: up to the flanges' necks (H2 52), the gaskets and the valves.
    CHECK(plan.pipeLength == Catch::Approx(3000.0 - 4 * 52.0 - 4 * 2.0 - 190.0 - 52.0).margin(0.5));
    CHECK(plan.welds.size() == 4);
    const auto bill = routeBill(plan);
    const auto line = [&](const std::string& name) {
        return std::find_if(bill.begin(), bill.end(), [&](const RouteBillLine& l) { return l.name == name; });
    };
    CHECK(line("Gate valve EN 558 series 14 - DN100 PN16") != bill.end());
    CHECK(line("Butterfly valve EN 558 series 20 - DN100 PN16") != bill.end());
    // Kept as text.
    const auto again = routeFromText(routeText(route));
    REQUIRE(again);
    CHECK(again->runs[0].valveAt(1) == "gate");
    CHECK(again->runs[0].valveAt(2) == "butterfly");
    CHECK(again->runs[0].valveAt(3).empty());
    // A valve at a bend is refused, and a pressure no valve is made for.
    PipeRun bent;
    bent.points = {{0, 0, 0}, {1000, 0, 0}, {1000, 1000, 0}};
    bent.valves = {"", "ball", ""};
    route.runs = {bent};
    CHECK(planRoute(route).problems.size() == 1);
    route.runs = {run};
    route.spec["flangeRating"] = "PN100";
    CHECK(planRoute(route).problems.size() == 2);
    // The isometric draws them.
    route.spec.erase("flangeRating");
    CHECK(routeIsometric(route, "V").drawing().sheets.front().annotations.size() == 1);
}

TEST_CASE("pipe supports are made and laid along a route by the span") {
    std::string error;
    for (const std::string& type : supportTypes()) {
        INFO(type);
        CHECK(pipingPart(PipingKind::Support, {{"type", type}}, &error).has_value());
    }
    CHECK(pipingDesignation(PipingKind::Support, {{"type", "ubolt"}, {"size", "DN100"}}) == "U-bolt DIN 3570 - 114.3 M12");
    CHECK(pipingDesignation(PipingKind::Support, {{"type", "shoe"}, {"size", "DN200"}}) == "Pipe shoe 219.1 - H150 x 400");
    CHECK(supportSpan(114.3) == Catch::Approx(4300.0));
    CHECK(supportSpan(141.3) == Catch::Approx(4300.0 + (141.3 - 114.3) / (168.3 - 114.3) * 900.0).margin(1.0));

    PipeRoute route;
    route.spec = {{"size", "DN100"}, {"supports", "shoe"}};
    PipeRun run;
    run.points = {{0, 0, 0}, {10000, 0, 0}, {10000, 3000, 0}};
    route.runs = {run};
    const auto supports = [](const RoutePlan& plan) {
        std::vector<const RoutePiece*> found;
        for (const RoutePiece& p : plan.pieces) {
            if (p.kind == PipingKind::Support) found.push_back(&p);
        }
        return found;
    };
    RoutePlan plan = planRoute(route);
    REQUIRE(plan.problems.empty());
    auto laid = supports(plan);
    // 10 m level at 4.3 m: three shoes; the 3 m riser: one clamp.
    REQUIRE(laid.size() == 4);
    int shoes = 0;
    for (const RoutePiece* p : laid) {
        const auto o = p->placement.apply({0, 0, 0});
        if (p->choice.at("type") == "shoe") {
            ++shoes;
            CHECK(o[1] == Catch::Approx(0.0));
            // The shoe's up is world up: it lies under the pipe.
            const auto up = p->placement.apply({1, 0, 0});
            CHECK(up[1] - o[1] == Catch::Approx(1.0));
        }
    }
    CHECK(shoes == 3);
    // A shorter span lays more, and none stands on a fitting: a valve in the middle.
    route.spec["supportSpan"] = "2000";
    route.runs[0].valves = {"", "", ""};
    route.runs[0].points = {{0, 0, 0}, {5000, 0, 0}, {10000, 0, 0}};
    route.runs[0].valves = {"", "gate", ""};
    plan = planRoute(route);
    REQUIRE(plan.problems.empty());
    laid = supports(plan);
    CHECK(laid.size() == 5);
    for (const RoutePiece* p : laid) CHECK(std::fabs(p->placement.apply({0, 0, 0})[0] - 5000.0) > 95.0 + 170.0);
    // None unless asked.
    route.spec.erase("supports");
    CHECK(supports(planRoute(route)).empty());
}

TEST_CASE("a route parts into spools at bolted joints and field welds, with a weld list") {
    PipeRoute route;
    route.name = "L1";
    route.spec = {{"size", "DN100"}};
    PipeRun run;
    run.points = {{0, 0, 0}, {2000, 0, 0}, {4000, 0, 0}, {4000, 0, 1500}, {4000, 0, 3000}};
    run.start = "flange";
    run.flanges = {false, true, false, false, false};     // a bolted joint at 2 m
    run.fieldWelds = {false, false, false, true, false};  // a field weld halfway along the second leg
    route.runs = {run};
    const RoutePlan plan = planRoute(route);
    REQUIRE(plan.problems.empty());
    // Welds: start flange, joint flanges (2), elbow (2), the field weld.
    REQUIRE(plan.welds.size() == 6);
    CHECK(std::count_if(plan.welds.begin(), plan.welds.end(), [](const RouteWeld& w) { return w.field; }) == 1);
    const auto spools = routeSpools(route, plan);
    REQUIRE(spools.size() == 3);
    CHECK(spools[0].name == "L1-S1");
    std::size_t shop = 0;
    for (const auto& spool : spools) shop += spool.welds.size();
    CHECK(shop == 5);
    // Every welded piece in one spool; gaskets and studs in none.
    std::size_t pieces = 0;
    for (const auto& spool : spools) pieces += spool.pieces.size();
    CHECK(pieces == static_cast<std::size_t>(std::count_if(plan.pieces.begin(), plan.pieces.end(), [](const RoutePiece& p) {
              return p.kind != PipingKind::Gasket && p.kind != PipingKind::Studs;
          })));
    const auto list = routeWeldList(route, plan);
    REQUIRE(list.size() == 6);
    CHECK(list[0].number == "W1");
    const auto field = std::find_if(list.begin(), list.end(), [](const RouteWeldLine& l) { return l.field; });
    REQUIRE(field != list.end());
    CHECK(field->spool.find(" / ") != std::string::npos);
    CHECK(field->joins == "Pipe EN 10220 - 114.3 x 3.6 + Pipe EN 10220 - 114.3 x 3.6");
    CHECK(list[0].type == "BW");
    // Kept as text; the drawing has the route, the weld list and a sheet for each spool.
    const auto again = routeFromText(routeText(route));
    REQUIRE(again);
    CHECK(again->runs[0].fieldWeldAt(3));
    const Document drawing = routeSpoolDrawing(route, "Spools L1");
    CHECK(drawing.drawing().sheets.size() == 1 + 1 + 3);
    // A slip-on flange's weld is a fillet weld.
    route.spec["flangeType"] = "01";
    const RoutePlan slip = planRoute(route);
    const auto slipList = routeWeldList(route, slip);
    CHECK(std::any_of(slipList.begin(), slipList.end(), [](const RouteWeldLine& l) { return l.type == "FW"; }));
    CHECK(routeSpools(route, slip).size() == 3);
}

TEST_CASE("flow in pipes: fluids, Darcy-Weisbach with Colebrook, sizes and a route") {
    const FluidState water = fluidState("water", 20.0, 1.0);
    CHECK(water.density == Catch::Approx(998.2));
    CHECK(water.viscosity == Catch::Approx(1.002e-3));
    CHECK(fluidState("air", 20.0, 1.01325).density == Catch::Approx(1.204).margin(0.002));
    const FluidState steam = fluidState("steam", 0.0, 10.0);
    CHECK(steam.temperature == Catch::Approx(179.9));
    CHECK(steam.density == Catch::Approx(5.145));
    CHECK_FALSE(fluidState("water", 150.0, 1.0).problem.empty());

    FlowInput in;
    in.volumeFlow = 36.0;  // m³/h of water through a 100 mm bore
    in.inside = 100.0;
    in.length = 100.0;
    in.k = 2.0;
    in.roughness = 0.045;
    const FlowResult r = pipeFlow(in);
    CHECK(r.velocity == Catch::Approx(36.0 / 3600.0 / (3.14159265358979 * 0.01 / 4.0)));
    CHECK(r.regime == "turbulent");
    // Colebrook at Re 127 000, e/D 0.00045: f = 0.0199 (Moody).
    CHECK(r.friction == Catch::Approx(0.0199).margin(0.0004));
    CHECK(r.pressureDropFittings == Catch::Approx(2.0 * 998.2 * r.velocity * r.velocity / 2.0));
    CHECK(r.pressureDrop == Catch::Approx(r.pressureDropPipe + r.pressureDropFittings));
    // Laminar.
    in.volumeFlow = 0.05;
    CHECK(pipeFlow(in).friction == Catch::Approx(64.0 / pipeFlow(in).reynolds));
    // The sizes: the smallest within 2 m/s for 36 m³/h of water is DN80.
    in.volumeFlow = 36.0;
    const auto sizes = flowBySize(in, "en10220");
    const auto chosen = std::find_if(sizes.begin(), sizes.end(), [](const FlowSize& s) { return s.chosen; });
    REQUIRE(chosen != sizes.end());
    CHECK(chosen->size == "DN80");
    // A route: its centre line and its elbows' and valves' K.
    PipeRoute route;
    route.spec = {{"size", "DN100"}};
    PipeRun run;
    run.points = {{0, 0, 0}, {2000, 0, 0}, {4000, 0, 0}, {4000, 3000, 0}};
    run.valves = {"", "gate", "", ""};
    route.runs = {run};
    FlowInput flow;
    flow.volumeFlow = 36.0;
    const auto runs = routeFlow(route, flow);
    REQUIRE(runs.size() == 1);
    CHECK(runs[0].length == Catch::Approx(7.0));
    CHECK(runs[0].k == Catch::Approx(0.2 + 0.15));
    CHECK(runs[0].result.velocity > 1.0);
}

TEST_CASE("plastic, threaded and press fittings are made socket by socket") {
    std::string error;
    for (const PipingKind kind : {PipingKind::PlasticFitting, PipingKind::ThreadedFitting, PipingKind::PressFitting}) {
        const auto types = pipingFields(kind, {})[1].options;
        for (const std::string& type : types) {
            INFO(static_cast<int>(kind) << " " << type);
            CHECK(pipingPart(kind, {{"type", type}}, &error).has_value());
        }
    }
    CHECK(pipingDesignation(PipingKind::ThreadedFitting, {{"type", "elbow90"}, {"size", "1"}}) == "Elbow 90° EN 10242 A1 - 1");
    CHECK(pipingDesignation(PipingKind::PressFitting, {{"type", "tee"}, {"size", "22"}}) == "Press tee EN 1254-7 - 22");
    CHECK(pipingDesignation(PipingKind::PlasticFitting, {{"standard", "pvc-sc"}, {"type", "reducer"}, {"size", "110"}, {"small", "90"}}) ==
          "Reducer PVC-U solvent cement EN ISO 1452-3 - d110 x 90");
    // A threaded elbow's ends: centre to end a = 38 for 1" (EN 10242 A1).
    const auto elbow = pipingPorts(PipingKind::ThreadedFitting, {{"type", "elbow90"}, {"size", "1"}});
    REQUIRE(elbow.size() == 2);
    CHECK(elbow[0].point[1] == Catch::Approx(-38.0).margin(1.0));
    CHECK(elbow[1].point[0] == Catch::Approx(38.0).margin(1.0));
    // A PVC socket is at least 0.5 d + 6 deep: a tee's mouth lies that far past its socket's bottom.
    const auto tee = pipingPorts(PipingKind::PlasticFitting, {{"standard", "pvc-sc"}, {"type", "tee"}, {"size", "110"}});
    REQUIRE(tee.size() == 3);
    CHECK(tee[2].point[0] == Catch::Approx(0.5 * 110 + 1.0 + 0.5 * 110 + 6.0));
    // A reducer's small end is the smaller size.
    const auto reducer = pipingPorts(PipingKind::PressFitting, {{"type", "reducer"}, {"size", "28"}, {"small", "22"}});
    REQUIRE(reducer.size() == 2);
    CHECK(reducer[1].outside == Catch::Approx(22.0));
}

TEST_CASE("routes of socket systems: PE, PVC-U, threaded and copper press") {
    const auto count = [](const RoutePlan& plan, PipingKind kind, const std::string& type = {}) {
        return std::count_if(plan.pieces.begin(), plan.pieces.end(), [&](const RoutePiece& p) {
            return p.kind == kind && (type.empty() || (p.choice.count("type") && p.choice.at("type") == type));
        });
    };
    // Copper press: a 90° bend, the pipes to the sockets' bottoms (z = 16 for 22 mm).
    PipeRoute press;
    press.spec = {{"system", "press"}, {"size", "22"}};
    PipeRun run;
    run.points = {{0, 0, 0}, {1000, 0, 0}, {1000, 0, 1000}};
    press.runs = {run};
    RoutePlan plan = planRoute(press);
    REQUIRE(plan.problems.empty());
    CHECK(count(plan, PipingKind::PressFitting, "elbow90") == 1);
    CHECK(plan.pipeLength == Catch::Approx(2 * (1000.0 - 16.0)));
    REQUIRE(plan.welds.size() == 2);
    CHECK(plan.welds[0].joint == "PR");
    // A 60° bend has no socket elbow; a flange end neither.
    press.runs[0].points = {{0, 0, 0}, {1000, 0, 0}, {1500, 0, 866.03}};
    press.runs[0].finish = "flange";
    CHECK(planRoute(press).problems.size() == 2);

    // PE electrofusion: a smaller branch through a short pipe and a reducer, a coupler at a field joint, clamps.
    PipeRoute pe;
    pe.spec = {{"system", "pe-ef"}, {"size", "110"}, {"supports", "clamp"}};
    PipeRun main;
    main.points = {{0, 0, 0}, {2000, 0, 0}, {4000, 0, 0}};
    main.fieldWelds = {false, true, false};
    main.finish = "cap";
    PipeRun branch;
    branch.points = {{1000, 0, 0}, {1000, 0, 1500}};
    branch.size = "63";
    pe.runs = {main, branch};
    plan = planRoute(pe);
    REQUIRE(plan.problems.empty());
    CHECK(count(plan, PipingKind::PlasticFitting, "tee") == 1);
    CHECK(count(plan, PipingKind::PlasticFitting, "reducer") == 1);
    CHECK(count(plan, PipingKind::PlasticFitting, "coupler") == 1);
    CHECK(count(plan, PipingKind::PlasticFitting, "cap") == 1);
    CHECK(count(plan, PipingKind::Support) >= 4);  // 4 m of d110 at 1.32 m, the branch too
    CHECK(std::count_if(plan.welds.begin(), plan.welds.end(), [](const RouteWeld& w) { return w.field; }) == 2);
    CHECK(std::all_of(plan.welds.begin(), plan.welds.end(), [](const RouteWeld& w) { return w.joint == "EF"; }));
    // Spools part at the coupler's site joints: either side, and the coupler loose between.
    CHECK(routeSpools(pe, plan).size() == 3);

    // Threaded: a union at a "flanged" joint, a run going on smaller through a reducing socket.
    PipeRoute threaded;
    threaded.spec = {{"system", "threaded"}, {"size", "DN25"}};
    PipeRun line;
    line.points = {{0, 0, 0}, {1000, 0, 0}, {2000, 0, 0}};
    line.flanges = {false, true, false};
    PipeRun on;
    on.points = {{2000, 0, 0}, {3000, 0, 0}};
    on.size = "DN15";
    threaded.runs = {line, on};
    plan = planRoute(threaded);
    REQUIRE(plan.problems.empty());
    CHECK(count(plan, PipingKind::ThreadedFitting, "union") == 1);
    CHECK(count(plan, PipingKind::ThreadedFitting, "reducer") == 1);
    CHECK(plan.welds.front().joint == "TH");
    const auto pipe = std::find_if(plan.pieces.begin(), plan.pieces.end(), [](const RoutePiece& p) { return p.kind == PipingKind::Pipe; });
    REQUIRE(pipe != plan.pieces.end());
    CHECK(pipe->choice.at("end2") == "threaded");
    // PVC-U can't take a valve.
    PipeRoute pvc;
    pvc.spec = {{"system", "pvc-sc"}, {"size", "63"}};
    run.points = {{0, 0, 0}, {1000, 0, 0}, {2000, 0, 0}};
    run.valves = {"", "ball", ""};
    pvc.runs = {run};
    CHECK(planRoute(pvc).problems.size() == 1);
    // The fields: a socket system asks only the size and the wall.
    const auto fields = routeFields({{"system", "pvc-sc"}});
    CHECK(fields[1].id == "size");
    CHECK(fields[2].id == "wall");
}

TEST_CASE("bent pipes: the bender's table and a route bent instead of welded") {
    const BendTable t = bendTable({{0, 0, 0}, {0, 1000, 0}, {1000, 1000, 0}, {1000, 1000, 1000}}, 200.0);
    REQUIRE(t.problems.empty());
    REQUIRE(t.steps.size() == 3);
    CHECK(t.steps[0].feed == Catch::Approx(800.0));
    CHECK(t.steps[0].angle == Catch::Approx(90.0));
    CHECK(t.steps[0].rotation == Catch::Approx(0.0));
    CHECK(t.steps[1].feed == Catch::Approx(600.0));
    CHECK(std::fabs(t.steps[1].rotation) == Catch::Approx(90.0));
    CHECK(t.steps[2].feed == Catch::Approx(800.0));
    CHECK(t.steps[2].angle == 0.0);
    CHECK(t.developed == Catch::Approx(2200.0 + 400.0 * 3.14159265358979 / 2.0));
    CHECK_FALSE(bendTable({{0, 0, 0}, {0, 100, 0}, {100, 100, 0}}, 200.0).problems.empty());
    CHECK(bendPathFrom(bendPathText({{0, 0, 0}, {0, 1000.25, 0}}))[1][1] == Catch::Approx(1000.3));

    std::string error;
    const PipingChoice choice = {{"size", "DN50"}, {"radius", "180"}, {"path", "0 0 0;0 600 0;600 600 0"}};
    CHECK(pipingPart(PipingKind::BentPipe, choice, &error).has_value());
    const auto ports = pipingPorts(PipingKind::BentPipe, choice);
    REQUIRE(ports.size() == 2);
    CHECK(ports[1].point[0] == Catch::Approx(600.0));

    PipeRoute route;
    route.spec = {{"size", "DN80"}, {"bends", "bent3d"}};
    PipeRun run;
    run.points = {{0, 0, 0}, {1500, 0, 0}, {1500, 0, 1200}, {1500, 900, 1200}};
    run.start = "flange";
    run.finish = "flange";
    route.runs = {run};
    const RoutePlan plan = planRoute(route);
    REQUIRE(plan.problems.empty());
    const auto bent = std::count_if(plan.pieces.begin(), plan.pieces.end(), [](const RoutePiece& p) { return p.kind == PipingKind::BentPipe; });
    CHECK(bent == 1);
    CHECK(std::none_of(plan.pieces.begin(), plan.pieces.end(), [](const RoutePiece& p) { return p.kind == PipingKind::Elbow; }));
    CHECK(plan.welds.size() == 2);  // the two flanges only
    const auto bends = routeBends(plan);
    REQUIRE(bends.size() == 1);
    CHECK(bends[0].radius == Catch::Approx(3.0 * 88.9));
    CHECK(bends[0].table.steps.size() == 3);
    const auto cuts = routeCuts(plan);
    REQUIRE(cuts.size() == 1);
    CHECK(cuts[0].pipe == "Pipe EN 10220 - 88.9 x 3.2 (bent)");
    CHECK(cuts[0].length == Catch::Approx(bends[0].table.developed).margin(0.1));
    CHECK(plan.pipeLength == Catch::Approx(cuts[0].length));
}

TEST_CASE("olets and set-in branches: a hole in the run pipe instead of a tee") {
    std::string error;
    for (const std::string& type : {"weldolet", "sockolet", "thredolet"}) {
        INFO(type);
        CHECK(pipingPart(PipingKind::Olet, {{"type", type}}, &error).has_value());
    }
    CHECK(pipingDesignation(PipingKind::Olet, {{"size", "DN150"}, {"branch", "DN50"}}) == "Weldolet MSS SP-97 - DN150 x DN50");
    // Its end: the run pipe's outside and the outlet's height (NPS 2: 38 mm).
    const auto ports = pipingPorts(PipingKind::Olet, {{"size", "DN150"}, {"branch", "DN50"}});
    REQUIRE(ports.size() == 1);
    CHECK(ports[0].point[1] == Catch::Approx(168.3 / 2.0 + 38.1));
    // No sockolet over NPS 2; no olet as large as its run pipe.
    CHECK(completeChoice(PipingKind::Olet, {{"type", "sockolet"}, {"branch", "DN80"}}).at("branch") != "DN80");
    // A pipe with holes is a part of its own.
    const PipingChoice holed = {{"size", "DN100"}, {"length", "600"}, {"holes", "300 1 0 30"}};
    CHECK(pipingPart(PipingKind::Pipe, holed, &error).has_value());
    CHECK(pipingDesignation(PipingKind::Pipe, holed).find("(1 hole ") != std::string::npos);

    for (const std::string& kind : {"olets", "stub-in"}) {
        INFO(kind);
        PipeRoute route;
        route.spec = {{"size", "DN150"}, {"branches", kind}};
        PipeRun main;
        main.points = {{0, 0, 0}, {3000, 0, 0}};
        PipeRun branch;
        branch.points = {{1000, 0, 0}, {1000, 800, 0}};
        branch.size = "DN50";
        route.runs = {main, branch};
        const RoutePlan plan = planRoute(route);
        REQUIRE(plan.problems.empty());
        CHECK(std::none_of(plan.pieces.begin(), plan.pieces.end(), [](const RoutePiece& p) { return p.kind == PipingKind::Tee; }));
        CHECK(std::count_if(plan.pieces.begin(), plan.pieces.end(), [](const RoutePiece& p) { return p.kind == PipingKind::Olet; }) ==
              (kind == "olets" ? 1 : 0));
        // The run pipe whole, with the branch's hole; the branch from the olet's end or the run pipe's outside.
        const auto run = std::find_if(plan.pieces.begin(), plan.pieces.end(), [](const RoutePiece& p) {
            return p.kind == PipingKind::Pipe && p.choice.count("size") && p.choice.at("size") == "DN150";
        });
        REQUIRE(run != plan.pieces.end());
        CHECK(run->length == Catch::Approx(3000.0));
        REQUIRE(run->choice.count("holes"));
        CHECK(run->choice.at("holes").rfind("1000 ", 0) == 0);
        const double start = kind == "olets" ? 168.3 / 2.0 + 38.1 : std::sqrt(84.15 * 84.15 - 30.15 * 30.15);
        CHECK(plan.pipeLength == Catch::Approx(3000.0 + 800.0 - start).margin(0.2));
        // One spool: the branch is welded to the run pipe.
        CHECK(routeSpools(route, plan).size() == 1);
    }
    // An equal branch still takes a tee.
    PipeRoute route;
    route.spec = {{"size", "DN100"}, {"branches", "olets"}};
    PipeRun main, branch;
    main.points = {{0, 0, 0}, {3000, 0, 0}};
    branch.points = {{1000, 0, 0}, {1000, 800, 0}};
    route.runs = {main, branch};
    const RoutePlan plan = planRoute(route);
    CHECK(std::count_if(plan.pieces.begin(), plan.pieces.end(), [](const RoutePiece& p) { return p.kind == PipingKind::Tee; }) == 1);
}

TEST_CASE("pipe insulation: its thickness by service, along the route clear of flanges, by the metre and the square metre") {
    CHECK(insulationThickness("heating", 21.3, 2.6) == Catch::Approx(20.0));    // bore 16.1
    CHECK(insulationThickness("heating", 60.3, 2.9) == Catch::Approx(60.0));    // bore 54.5, made 60
    CHECK(insulationThickness("heating", 114.3, 3.6) == Catch::Approx(100.0));  // bore over 100
    CHECK(insulationThickness("steam", 114.3, 3.6) == Catch::Approx(200.0));
    CHECK(insulationThickness("cold", 42.0, 1.5) == Catch::Approx(19.0));
    std::string error;
    CHECK(pipingPart(PipingKind::Insulation, {{"path", "0 0 0;0 500 0;500 500 0"}, {"outside", "60.3"}, {"thickness", "40"}, {"radius", "120"}},
                     &error)
              .has_value());
    CHECK_FALSE(pipingPart(PipingKind::Insulation, {{"path", "0 0 0;0 500 0;500 500 0"}, {"outside", "60.3"}, {"thickness", "40"}, {"radius", "50"}},
                           &error)
                    .has_value());  // the bend tighter than the insulation

    PipeRoute route;
    route.spec = {{"size", "DN100"}, {"insulation", "mineral-wool"}, {"service", "heating"}};
    PipeRun run;
    run.points = {{0, 0, 0}, {3000, 0, 0}, {3000, 0, 2000}};
    run.start = "flange";
    route.runs = {run};
    const RoutePlan plan = planRoute(route);
    REQUIRE(plan.problems.empty());
    std::vector<const RoutePiece*> insulation;
    for (const RoutePiece& p : plan.pieces) {
        if (p.kind == PipingKind::Insulation) insulation.push_back(&p);
    }
    REQUIRE(insulation.size() == 1);
    CHECK(insulation[0]->choice.at("thickness") == "100");
    CHECK(insulation[0]->choice.at("cladding") == "aluminium");
    {
        std::string partError;
        const auto shell = pipingPart(PipingKind::Insulation, insulation[0]->choice, &partError);
        REQUIRE(shell.has_value());
        CHECK(shell->appearance().opacity < 100);  // see-through over the pipe
    }
    // Clear of the flange: it starts past the flange and room for its bolts.
    CHECK(insulation[0]->placement.apply({0, 0, 0})[0] > 100.0);
    const auto bill = routeBill(plan);
    const auto wool = std::find_if(bill.begin(), bill.end(), [](const RouteBillLine& l) { return l.name == "Insulation mineral wool 100 mm - pipe 114.3"; });
    REQUIRE(wool != bill.end());
    CHECK(wool->length == Catch::Approx(insulation[0]->length));
    const auto sheet = std::find_if(bill.begin(), bill.end(), [](const RouteBillLine& l) { return l.name.rfind("Cladding aluminium sheet", 0) == 0; });
    REQUIRE(sheet != bill.end());
    CHECK(sheet->area == Catch::Approx(3.14159265358979 * 0.3143 * wool->length / 1000.0).epsilon(0.001));
    // None asked, none laid.
    route.spec.erase("insulation");
    const RoutePlan bare = planRoute(route);
    CHECK(std::none_of(bare.pieces.begin(), bare.pieces.end(), [](const RoutePiece& p) { return p.kind == PipingKind::Insulation; }));
}

TEST_CASE("thermal expansion between fixed points: side legs, straights, expansion joints; anchors and guides") {
    std::string error;
    for (const std::string& type : {"anchor", "guide"}) CHECK(pipingPart(PipingKind::Support, {{"type", type}}, &error).has_value());
    CHECK(pipingPart(PipingKind::ExpansionJoint, {}, &error).has_value());
    CHECK(pipingDesignation(PipingKind::ExpansionJoint, {{"size", "DN100"}}) == "Axial expansion joint DN100 PN16 - L250 ±20");

    PipeRoute route;
    route.spec = {{"size", "DN100"}, {"temperature", "150"}};
    PipeRun run;
    // From a flanged end (fixed) 20 m, a 1.5 m side leg, 6 m to an anchor, then 12 m straight to a flanged end.
    run.points = {{0, 0, 0}, {20000, 0, 0}, {20000, 0, 1500}, {26000, 0, 1500}, {38000, 0, 1500}};
    run.start = run.finish = "flange";
    run.fixings = {"", "", "", "anchor", ""};
    route.runs = {run};
    RouteExpansion e = routeExpansion(route);
    CHECK(e.alpha == Catch::Approx(12e-6));
    REQUIRE(e.checks.size() == 4);
    // The 20 m leg grows 12e-6 x 140 x 20000 = 33.6 mm and needs sqrt(6000 x 114.3 x 33.6) = 4800 mm of side leg.
    CHECK(e.checks[0].growth == Catch::Approx(33.6));
    CHECK(e.checks[0].needed == Catch::Approx(std::sqrt(6000.0 * 114.3 * 33.6)));
    CHECK_FALSE(e.checks[0].ok);
    CHECK(e.checks[1].ok);  // the side leg's own growth is taken by the 20 m leg
    CHECK(e.checks[3].what == "straight");
    CHECK_FALSE(e.checks[3].ok);
    // An expansion joint in the last straight takes it up (within its whole stroke).
    route.runs[0].points.insert(route.runs[0].points.begin() + 4, {32000, 0, 1500});
    route.runs[0].fixings = {"", "", "", "anchor", "compensator", ""};
    e = routeExpansion(route);
    const auto joint = std::find_if(e.checks.begin(), e.checks.end(), [](const ExpansionCheck& c) { return c.what == "compensator"; });
    REQUIRE(joint != e.checks.end());
    CHECK(joint->growth == Catch::Approx(12e-6 * 140.0 * 12000.0));
    CHECK(joint->ok);
    const RoutePlan plan = planRoute(route);
    REQUIRE(plan.problems.empty());
    CHECK(std::count_if(plan.pieces.begin(), plan.pieces.end(), [](const RoutePiece& p) { return p.kind == PipingKind::ExpansionJoint; }) == 1);
    CHECK(std::count_if(plan.pieces.begin(), plan.pieces.end(), [](const RoutePiece& p) {
              return p.kind == PipingKind::Support && p.choice.at("type") == "anchor";
          }) == 1);
    // The joint is welded in: two more welds, the pipe 250 mm shorter.
    const auto again = routeFromText(routeText(route));
    REQUIRE(again);
    CHECK(again->runs[0].fixingAt(4) == "compensator");
    // No temperature, no checks; a free run only moves.
    route.spec.erase("temperature");
    CHECK(routeExpansion(route).checks.empty());
    route.spec["temperature"] = "90";
    route.runs[0].start = route.runs[0].finish = "open";
    route.runs[0].fixings.clear();
    e = routeExpansion(route);
    REQUIRE(e.checks.size() == 1);
    CHECK(e.checks[0].what == "free");
}

TEST_CASE("checking a route: slope, high and low points, vents and drains") {
    PipeRoute route;
    route.spec = {{"size", "DN80"}, {"slope", "0.5"}};
    PipeRun run;
    // Up 800 at 2 m, level 3 m (a high stretch), down to -300, level 3 m (a low one), up again.
    run.points = {{0, 0, 0}, {2000, 0, 0}, {2000, 800, 0}, {5000, 800, 0}, {5000, -300, 0}, {8000, -300, 0}, {8000, 500, 0}};
    route.runs = {run};
    const auto highLows = routeHighLows(route);
    REQUIRE(highLows.size() == 2);
    CHECK(highLows[0].high);
    CHECK(highLows[0].from == 2);
    CHECK(highLows[0].to == 3);
    CHECK_FALSE(highLows[1].high);
    auto warnings = routeWarnings(route);
    CHECK(warnings.size() == 3 + 2);  // three level straights, a vent and a drain missing
    // Sloped: the level straights fall 0.5 %, the rest follows.
    const PipeRun sloped = slopedRun(run, 0.005);
    CHECK(sloped.points[1][1] == Catch::Approx(-10.0));
    CHECK(sloped.points[3][1] == Catch::Approx(800.0 - 10.0 - 15.0));
    route.runs = {sloped};
    warnings = routeWarnings(route);
    for (const auto& w : warnings) INFO(w);
    // Sloped this way the pipe falls to the riser's foot: a low point there too.
    CHECK(warnings.size() == 3);
    // Vents and drains added: a thredolet and a plug at each, a hole under each.
    route.spec["ventsDrains"] = "add";
    const RoutePlan plan = planRoute(route);
    REQUIRE(plan.problems.empty());
    CHECK(std::count_if(plan.pieces.begin(), plan.pieces.end(), [](const RoutePiece& p) { return p.kind == PipingKind::Olet; }) == 3);
    CHECK(std::count_if(plan.pieces.begin(), plan.pieces.end(), [](const RoutePiece& p) { return p.kind == PipingKind::ThreadedFitting; }) == 3);
    CHECK(routeWarnings(route).empty());
    std::vector<double> ups;
    for (const RoutePiece& p : plan.pieces) {
        if (p.kind == PipingKind::Olet) ups.push_back(p.placement.apply({0, 1, 0})[1] - p.placement.apply({0, 0, 0})[1]);
    }
    CHECK(std::count_if(ups.begin(), ups.end(), [](double u) { return u > 0.99; }) == 1);   // one vent up
    CHECK(std::count_if(ups.begin(), ups.end(), [](double u) { return u < -0.99; }) == 2);  // two drains down
}

TEST_CASE("instruments on the pipe and a magnetic flowmeter between flanges") {
    std::string error;
    for (const std::string& type : {"thermometer", "gauge"}) CHECK(pipingPart(PipingKind::Instrument, {{"type", type}}, &error).has_value());
    CHECK(*valveLength("en558", "flowmeter", "PN16", "DN100") == Catch::Approx(250.0));  // ISO 13359
    CHECK(*valveLength("asme-b16.10", "flowmeter", "Class 150", "NPS 2") == Catch::Approx(200.0));
    CHECK(pipingPart(PipingKind::Valve, {{"type", "flowmeter"}}, &error).has_value());
    CHECK(pipingDesignation(PipingKind::Valve, {{"type", "flowmeter"}}) == "Magnetic flowmeter ISO 13359 - DN100 PN16");

    PipeRoute route;
    route.spec = {{"size", "DN100"}};
    PipeRun run;
    run.points = {{0, 0, 0}, {1000, 0, 0}, {2000, 0, 0}, {3000, 0, 0}, {4000, 0, 0}};
    run.valves = {"", "", "flowmeter", "", ""};
    run.instruments = {"", "thermometer", "", "gauge", ""};
    route.runs = {run};
    const RoutePlan plan = planRoute(route);
    REQUIRE(plan.problems.empty());
    CHECK(std::count_if(plan.pieces.begin(), plan.pieces.end(), [](const RoutePiece& p) { return p.kind == PipingKind::Instrument; }) == 2);
    CHECK(std::count_if(plan.pieces.begin(), plan.pieces.end(), [](const RoutePiece& p) { return p.kind == PipingKind::Olet; }) == 2);
    const auto thermometer = std::find_if(plan.pieces.begin(), plan.pieces.end(), [](const RoutePiece& p) {
        return p.kind == PipingKind::Instrument && p.choice.at("type") == "thermometer";
    });
    // Its well reaches to 10 mm short of the pipe's axis: the boss's top is 114.3 / 2 + 25.4 up.
    CHECK(thermometer->choice.at("stem") == "73");
    CHECK(thermometer->placement.apply({0, 0, 0})[1] == Catch::Approx(114.3 / 2.0 + 25.4));
    const auto again = routeFromText(routeText(route));
    REQUIRE(again);
    CHECK(again->runs[0].instrumentAt(3) == "gauge");
    // Not on socket runs.
    route.spec = {{"system", "press"}, {"size", "22"}};
    CHECK_FALSE(planRoute(route).problems.empty());
}

TEST_CASE("a route as a Piping Component File and the line list") {
    PipeRoute route;
    route.name = "L-101";
    route.spec = {{"size", "DN100"}, {"medium", "steam"}, {"bends", "bent3d"}};
    PipeRun run;
    run.points = {{0, 0, 0}, {2000, 0, 0}, {2000, 0, 1500}};
    run.start = "flange";
    run.valves = {"", "", ""};
    PipeRun branch;
    branch.points = {{1000, 0, 0}, {1000, 600, 0}};
    branch.size = "DN50";
    route.runs = {run, branch};
    const std::string pcf = routePcf(route);
    CHECK(pcf.find("PIPELINE-REFERENCE L-101") != std::string::npos);
    CHECK(pcf.find("UNITS-BORE MM") != std::string::npos);
    CHECK(pcf.find("FLANGE\n    END-POINT 0.0 0.0 0.0 100.0\n") != std::string::npos);
    CHECK(pcf.find("TEE\n") != std::string::npos);
    CHECK(pcf.find("BRANCH1-POINT 1000.0 0.0 89.0 50.0") != std::string::npos);  // up is PCF's third
    CHECK(pcf.find("BEND\n") != std::string::npos);
    CHECK(pcf.find("BEND-RADIUS 342.9") != std::string::npos);
    CHECK(pcf.find("-0.0") == std::string::npos);
    const auto rows = lineList({route});
    REQUIRE(rows.size() == 1);
    CHECK(rows[0].line == "L-101");
    CHECK(rows[0].sizes == "DN100, DN50");
    CHECK(rows[0].medium == "Steam");
    CHECK(rows[0].pressure == "PN16");
    CHECK(rows[0].pipeLength > 0.0);
}

TEST_CASE("a pump's operating point on a pipe and its NPSH") {
    PumpCurve pump;
    pump.shutoffHead = 32.0;
    pump.ratedFlow = 40.0;
    pump.ratedHead = 25.0;
    pump.maxFlow = 60.0;
    pump.maxHead = 17.0;
    pump.npshRequired = 3.0;
    CHECK(pumpHead(pump, 0.0) == Catch::Approx(32.0));
    CHECK(pumpHead(pump, 40.0) == Catch::Approx(25.0));
    CHECK(pumpHead(pump, 60.0) == Catch::Approx(17.0));
    CHECK(waterVapourPressure(100.0) == Catch::Approx(1.013).margin(0.005));
    CHECK(waterVapourPressure(60.0) == Catch::Approx(0.1992).margin(0.002));
    FlowInput in;
    in.inside = 82.5;  // DN80
    in.length = 200.0;
    in.k = 8.0;
    in.temperature = 60.0;
    const auto system = [&](double q) { return pipeSystemHead(in, q, 10.0); };
    PumpSuction suction;
    suction.staticHead = -2.0;
    suction.loss = 0.8;
    const PumpPoint point = pumpPoint(pump, system, fluidState("water", 60.0, 1.0), suction);
    REQUIRE(point.found);
    CHECK(pumpHead(pump, point.flow) == Catch::Approx(system(point.flow)).margin(0.01));
    CHECK(point.flow > 35.0);
    CHECK(point.flow < 50.0);
    // NPSHa: (1.013 - 0.199) bar as head, 2 m of lift and the suction loss at that flow.
    const double expected = (1.013 - waterVapourPressure(60.0)) * 1e5 / (983.2 * 9.81) - 2.0 - 0.8 * (point.flow / 40.0) * (point.flow / 40.0);
    CHECK(point.npshAvailable == Catch::Approx(expected).margin(0.01));
    CHECK(point.notes.empty());
    // A static head the pump cannot reach: no flow.
    const PumpPoint none = pumpPoint(pump, [&](double q) { return pipeSystemHead(in, q, 40.0); }, fluidState("water", 20.0, 1.0), suction);
    CHECK_FALSE(none.found);
}

TEST_CASE("a joint's studs are one light piece with its nuts") {
    std::string error;
    const PipingChoice set = {{"size", "DN100"}, {"set", "joint"}};
    CHECK(pipingDesignation(PipingKind::Studs, set) == "Stud bolts 8 x M16 x 80 with nuts (EN 1092-1 DN100 PN16)");
    const auto part = pipingPart(PipingKind::Studs, set, &error);
    REQUIRE(part.has_value());
    // No modelled thread in the set (the single stud keeps its own).
    CHECK(std::none_of(part->features().begin(), part->features().end(), [](const Feature& f) { return f.type == FeatureType::Thread; }));
    PipeRoute route;
    route.spec = {{"size", "DN100"}};
    PipeRun run;
    run.points = {{0, 0, 0}, {300, 0, 0}, {600, 0, 0}};
    run.flanges = {false, true, false};
    route.runs = {run};
    const RoutePlan plan = planRoute(route);
    const auto bill = routeBill(plan);
    const auto studs = std::find_if(bill.begin(), bill.end(), [](const RouteBillLine& l) { return l.name.rfind("Stud bolt M16", 0) == 0; });
    REQUIRE(studs != bill.end());
    CHECK(studs->count == 8);
    const auto nuts = std::find_if(bill.begin(), bill.end(), [](const RouteBillLine& l) { return l.name == "Hexagon nut ISO 4032 - M16"; });
    REQUIRE(nuts != bill.end());
    CHECK(nuts->count == 16);
    CHECK(routePcf(route).find("BOLT-QUANTITY 8") != std::string::npos);
}

TEST_CASE("the wall a pipe needs for its design pressure") {
    // EN 13480-3, P235GH at 20 °C: f = min(235 / 1.5, 360 / 2.4) = 150 MPa.
    CHECK(pipeAllowableStress("steel", "en13480", 20.0) == Catch::Approx(150.0));
    CHECK(pipeAllowableStress("steel", "en13480", 200.0) == Catch::Approx(170.0 / 1.5));
    CHECK(pipeAllowableStress("steel", "en13480", 500.0) == 0.0);
    // ASME B31.3 A106 B: 20 ksi.
    CHECK(pipeAllowableStress("steel", "asme-b31.3", 20.0) == Catch::Approx(137.9).margin(0.1));
    // e = p Do / (2 f + p): 40 bar, 114.3 mm, 150 MPa.
    CHECK(requiredWall("en13480", 40.0, 114.3, 150.0) == Catch::Approx(4.0 * 114.3 / 304.0));
    CHECK(requiredWall("asme-b31.3", 100.0, 114.3, 137.9) == Catch::Approx(10.0 * 114.3 / (2.0 * (137.9 + 4.0))));
    CHECK(flangeRatingPressure("PN40") == 40.0);
    CHECK(flangeRatingPressure("Class 300") == Catch::Approx(51.1));

    PipeRoute route;
    route.spec = {{"size", "DN100"}, {"designPressure", "40"}};
    PipeRun run;
    run.points = {{0, 0, 0}, {1000, 0, 0}, {1000, 0, 1000}};
    run.finish = "flange";
    route.runs = {run};
    // Unset by default: no check.
    {
        PipeRoute none = route;
        none.spec.erase("designPressure");
        CHECK(routeWallChecks(none, planRoute(none)).empty());
    }
    auto checks = routeWallChecks(route, planRoute(route));
    REQUIRE(checks.size() == 2);  // the pipe and the flanges
    CHECK(checks[0].size == "DN100");
    CHECK(checks[0].required == Catch::Approx((4.0 * 114.3 / 304.0 + 1.0) / 0.875));
    CHECK(checks[0].ok);
    CHECK_FALSE(checks[1].ok);  // PN16 flanges for 40 bar
    // 100 bar needs more than 3.6 mm: the thinnest that holds it is suggested.
    route.spec["designPressure"] = "100";
    route.spec["flangeRating"] = "PN100";
    checks = routeWallChecks(route, planRoute(route));
    REQUIRE_FALSE(checks.empty());
    CHECK_FALSE(checks[0].ok);
    REQUIRE_FALSE(checks[0].suggested.empty());
    CHECK(checks[0].suggestedWall >= checks[0].required);
    for (const PipeWall& w : pipeWalls("en10220", "DN100")) {
        if (w.thickness >= checks[0].required) CHECK(w.thickness >= checks[0].suggestedWall);
    }
    CHECK(checks.back().ok);  // PN100 flanges
    route.spec["wall"] = checks[0].suggested;
    checks = routeWallChecks(route, planRoute(route));
    CHECK(checks[0].ok);
    // ASME B31.3 with schedules.
    PipeRoute asme;
    asme.spec = {{"standard", "asme-b16.9"}, {"size", "NPS 4"}, {"designPressure", "100"}};
    asme.runs = {run};
    std::map<std::string, std::string> fields;
    for (const PipingField& f : routeFields(asme.spec)) fields[f.id] = f.value;
    CHECK(fields["designCode"] == "asme-b31.3");
    checks = routeWallChecks(asme, planRoute(asme));
    REQUIRE_FALSE(checks.empty());
    CHECK(checks[0].required == Catch::Approx((10.0 * 114.3 / (2.0 * (20.0 * 6.894757 + 4.0)) + 1.0) / 0.875).epsilon(0.001));
    // A PE pipe by its SDR: SDR 11 is PN16, at 40 °C 0.74 of it.
    PipeRoute pe;
    pe.spec = {{"system", "pe-ef"}, {"size", "63"}, {"designPressure", "16"}};
    pe.runs = {run};
    pe.runs[0].finish = "open";
    checks = routeWallChecks(pe, planRoute(pe));
    REQUIRE(checks.size() == 1);
    INFO(checks[0].text);
    CHECK(checks[0].ok == (checks[0].allowed >= 16.0));
    pe.spec["temperature"] = "60";
    checks = routeWallChecks(pe, planRoute(pe));
    REQUIRE(checks.size() == 1);
    CHECK_FALSE(checks[0].ok);  // PE is not for 60 °C
}

TEST_CASE("valve, olet and PCF data checked against their standards") {
    // ASME B16.10: gate Class 300 NPS 3 is 282, NPS 14 572; ball long pattern NPS 6 394 (short 267);
    // swing check Class 150 NPS 6 356 (the globe 406).
    CHECK(*valveLength("asme-b16.10", "gate", "Class 300", "NPS 3") == Catch::Approx(282.0));
    CHECK(*valveLength("asme-b16.10", "gate", "Class 300", "NPS 14") == Catch::Approx(572.0));
    CHECK(*valveLength("asme-b16.10", "ball", "Class 150", "NPS 6", "long") == Catch::Approx(394.0));
    CHECK(*valveLength("asme-b16.10", "ball", "Class 150", "NPS 6") == Catch::Approx(267.0));
    CHECK(*valveLength("asme-b16.10", "ball", "Class 300", "NPS 8", "long") == Catch::Approx(502.0));
    CHECK(*valveLength("asme-b16.10", "check", "Class 150", "NPS 6") == Catch::Approx(356.0));
    CHECK(*valveLength("asme-b16.10", "globe", "Class 150", "NPS 6") == Catch::Approx(406.0));
    CHECK(*valveLength("asme-b16.10", "check", "Class 300", "NPS 8") == Catch::Approx(533.0));
    // EN 558: series 1 DN 400 1100, series 14 DN 800 470, series 15 DN 1000 1200, ball (series 27) DN 125 325.
    CHECK(*valveLength("en558", "globe", "PN16", "DN400") == Catch::Approx(1100.0));
    CHECK(*valveLength("en558", "ball", "PN16", "DN125") == Catch::Approx(325.0));
    CHECK(*valveLength("en558", "gate", "PN10", "DN1000", "long") == Catch::Approx(1200.0));
    // The ball valve's pattern is a choice in ASME and named.
    const PipingChoice ball = {{"standard", "asme-b16.10"}, {"type", "ball"}, {"rating", "Class 150"}, {"size", "NPS 6"}, {"series", "long"}};
    CHECK(pipingDesignation(PipingKind::Valve, ball).find("long pattern") != std::string::npos);
    // MSS SP-97: a thredolet is made to NPS 4 (height 2-1/4"), a weldolet NPS 3/8 is 3/4" high.
    std::string error;
    const auto thredolet = pipingPart(PipingKind::Olet, {{"type", "thredolet"}, {"standard", "asme-b36.10"}, {"size", "NPS 10"}, {"branch", "NPS 4"}}, &error);
    INFO(error);
    REQUIRE(thredolet.has_value());
    // PCF: Isogen's SKEYs.
    PipeRoute route;
    route.spec = {{"size", "DN100"}};
    PipeRun run;
    run.points = {{0, 0, 0}, {2000, 0, 0}};
    run.start = "cap";
    route.runs = {run};
    const std::string pcf = routePcf(route);
    CHECK(pcf.find("SKEY KABW") != std::string::npos);
    CHECK(pcf.find("SKEY CPBW") == std::string::npos);
}

TEST_CASE("the P&ID of routes") {
    PipeRoute route;
    route.name = "L-101";
    route.spec = {{"size", "DN100"}, {"medium", "steam"}};
    PipeRun run;
    run.points = {{0, 0, 0}, {1000, 0, 0}, {1800, 0, 0}, {3000, 0, 0}, {3000, 0, 2000}};
    run.start = "flange";
    run.valves = {"", "gate", ""};
    run.instruments = {"", "", "thermometer"};
    PipeRun branch;
    branch.points = {{2200, 0, 0}, {2200, 600, 0}, {2200, 1200, 0}};
    branch.size = "DN50";
    branch.valves = {"", "check", ""};
    branch.finish = "cap";
    route.runs = {run, branch};
    PipeRoute water;
    water.name = "W-201";
    water.spec = {{"size", "DN80"}};
    PipeRun line;
    line.points = {{0, 3000, 0}, {1500, 3000, 0}, {4000, 3000, 0}};
    line.valves = {"", "flowmeter", ""};
    water.runs = {line};
    const Document pid = routesPid({route, water}, "P&ID Plant");
    REQUIRE(pid.type() == DocumentType::Drawing);
    const auto& sheets = pid.drawing().sheets;
    REQUIRE(sheets.size() == 2);  // the diagram and the line list
    CHECK(sheets[1].name == "Lines");
    REQUIRE(sheets[1].tables.size() == 1);
    CHECK(sheets[1].tables[0].cells.size() == 3);
    REQUIRE_FALSE(sheets[0].annotations.empty());
    std::vector<std::string> texts;
    for (const auto& a : sheets[0].annotations) {
        if (a.underlay) {
            for (const auto& t : a.underlay->texts) texts.push_back(t.text);
        }
    }
    const auto has = [&](const std::string& s) { return std::find(texts.begin(), texts.end(), s) != texts.end(); };
    CHECK(has("DN100-L-101-PN16"));
    CHECK(has("DN50-L-101-PN16"));
    CHECK(has("TI"));
    CHECK(has("101"));
    CHECK(has("FE"));
    CHECK(has("102"));
    CHECK(has("L-101  Steam"));
    // Many routes go onto more sheets.
    std::vector<PipeRoute> many(12, route);
    for (std::size_t i = 0; i < many.size(); ++i) many[i].name = "L-" + std::to_string(i);
    CHECK(routesPid(many, "Many").drawing().sheets.size() > 2);
}

TEST_CASE("a pipe rack of portal frames") {
    PipeRack rack;
    rack.name = "PR-1";
    rack.spec = {{"width", "3000"}, {"height", "5000"}, {"bay", "6000"}};
    rack.start = {0, 0, 0};
    rack.end = {15000, 0, 0};  // three bays of 5 m
    const RoutePlan plan = planRack(rack);
    REQUIRE(plan.problems.empty());
    const auto count = [&](const std::string& start) {
        return std::count_if(plan.pieces.begin(), plan.pieces.end(), [&](const RoutePiece& p) { return p.name.rfind(start, 0) == 0; });
    };
    CHECK(count("Base plate") == 8);       // four frames, two columns each
    CHECK(count("HEA 200 - 4980") == 8);   // the columns over their 20 mm plates
    CHECK(count("HEA 160 - 2810") == 4);   // a cross beam per frame, between the columns' flanges (HEA 200: 190 deep)
    CHECK(count("HEA 160 - 4800") == 6);   // longitudinal beams at the top, both sides of three bays
    CHECK(count("L 60 x 6") == 8);         // X bracing in the two end bays, both sides
    // A column stands upright on its plate; a cross beam's top is at the rack's height.
    for (const RoutePiece& p : plan.pieces) {
        if (p.name.rfind("HEA 200", 0) == 0) {
            const auto foot = p.placement.apply({0, 0, 0}), head = p.placement.apply({0, 4980, 0});
            CHECK(foot[1] == Catch::Approx(20.0));
            CHECK(head[1] == Catch::Approx(5000.0));
        }
        if (p.name.rfind("HEA 160 - 2810", 0) == 0) {
            CHECK(p.placement.apply({0, 0, 76.0})[1] == Catch::Approx(5000.0).margin(0.01));  // HEA 160 is 152 deep
        }
    }
    // Its parts are made, and it keeps as text.
    std::string error;
    CHECK(pipingPart(PipingKind::RackMember, plan.pieces[1].choice, &error).has_value());
    const auto again = rackFromText(rackText(rack));
    REQUIRE(again);
    CHECK(again->name == "PR-1");
    CHECK(again->end[0] == 15000.0);
    CHECK(again->spec.at("width") == "3000");
    // Two levels: twice the cross beams.
    rack.spec["levels"] = "2";
    const RoutePlan two = planRack(rack);
    CHECK(std::count_if(two.pieces.begin(), two.pieces.end(), [](const RoutePiece& p) { return p.name.rfind("HEA 160 - 2810", 0) == 0; }) == 8);
    // ...and a brace cross in each storey: under the lower level and between the two.
    CHECK(std::count_if(two.pieces.begin(), two.pieces.end(), [](const RoutePiece& p) { return p.name.rfind("L 60 x 6", 0) == 0; }) == 16);
    for (const RoutePiece& p : two.pieces) {
        if (p.name.rfind("L 60 x 6", 0) != 0) continue;
        const double l = std::atof(p.choice.at("length").c_str());
        const double y0 = p.placement.apply({0, 0, 0})[1], y1 = p.placement.apply({0, l, 0})[1];
        // Clear of the levels' beams: under 3500 - 152 or between 3500 and 5000 - 152.
        CHECK(((std::max(y0, y1) <= 3500.0 - 152.0 - 99.0) || (std::min(y0, y1) >= 3500.0 + 99.0 && std::max(y0, y1) <= 5000.0 - 152.0 - 99.0)));
    }
    // Too short.
    rack.end = {50, 0, 0};
    CHECK_FALSE(planRack(rack).problems.empty());
}

TEST_CASE("a pipe rack under routes") {
    PipeRoute a;
    a.name = "L-1";
    a.spec = {{"size", "DN150"}};
    PipeRun run;
    run.points = {{0, 4000, 0}, {12000, 4000, 0}};
    a.runs = {run};
    PipeRoute b = a;
    b.name = "L-2";
    b.spec = {{"size", "DN80"}};
    b.runs[0].points = {{1000, 4000, 600}, {9000, 4000, 600}};
    std::string why;
    const auto rack = rackUnder({a, b}, {}, 0.0, &why);
    REQUIRE(rack);
    CHECK(rack->start[0] == Catch::Approx(-500.0));
    CHECK(rack->end[0] == Catch::Approx(12500.0));
    // Its top a shoe (100) under the DN150's bottom (168.3 / 2).
    CHECK(std::atof(rack->spec.at("height").c_str()) == Catch::Approx(4000.0 - 84.15 - 100.0).margin(1.0));
    // Wide enough for both and the columns, centred between them.
    const double width = std::atof(rack->spec.at("width").c_str());
    CHECK(width >= 600.0 + 84.15 + 44.45 + 2 * 300.0);
    CHECK(rack->start[2] == Catch::Approx((-84.15 + 600.0 + 44.45) / 2.0));
    // A low straight from a pump under it does not pull the rack down: it goes under the level
    // most of the length lies at.
    PipeRoute fromPump = a;
    fromPump.runs[0].points = {{-2000, 250, 0}, {-500, 250, 0}, {-500, 4000, 0}, {12000, 4000, 0}};
    const auto high = rackUnder({fromPump, b}, {}, 0.0, &why);
    REQUIRE(high);
    CHECK(std::atof(high->spec.at("height").c_str()) == Catch::Approx(4000.0 - 84.15 - 100.0).margin(1.0));
    // Nothing level: no rack.
    PipeRoute riser = a;
    riser.runs[0].points = {{0, 0, 0}, {0, 4000, 0}};
    CHECK_FALSE(rackUnder({riser}, {}, 0.0, &why));
}

TEST_CASE("a route's shoes stand on the rack beams it crosses") {
    // A shoe's height is a choice (by the size unless set) and in its name.
    std::string error;
    const auto tall = pipingPart(PipingKind::Support, {{"type", "shoe"}, {"size", "DN100"}, {"height", "240"}}, &error);
    REQUIRE(tall);
    CHECK(tall->name().find("H240") != std::string::npos);
    CHECK(pipingDesignation(PipingKind::Support, {{"type", "shoe"}, {"size", "DN100"}}).find("H100") != std::string::npos);

    PipeRack rack;
    rack.spec = {{"width", "2000"}, {"height", "3800"}, {"bay", "4000"}};
    rack.start = {-1000, 0, 0};
    rack.end = {11000, 0, 0};  // frames every 4 m from -1 m
    const auto bearers = rackBearers(rack);
    REQUIRE(bearers.size() == 4);
    CHECK(bearers[0].a[1] == Catch::Approx(3800.0));

    PipeRoute route;
    route.spec = {{"size", "DN100"}, {"supports", "shoe"}};
    PipeRun run;
    run.points = {{0, 4000, 0}, {20000, 4000, 0}};
    run.start = run.finish = "flange";
    route.runs = {run};
    route.bearers = bearers;
    const RoutePlan plan = planRoute(route);
    std::vector<double> rack3, standard;
    for (const RoutePiece& p : plan.pieces) {
        if (p.kind != PipingKind::Support) continue;
        const double x = p.placement.apply({0, 0, 0})[0];
        if (p.name.find("H143") != std::string::npos) rack3.push_back(x);  // 4000 - 57.15 - 3800
        else standard.push_back(x);
    }
    std::sort(rack3.begin(), rack3.end());
    REQUIRE(rack3.size() == 3);
    CHECK(rack3[0] == Catch::Approx(3000.0));
    CHECK(rack3[2] == Catch::Approx(11000.0));
    // Past the rack's end (11 m) the pipe goes on 9 m: held by the span there.
    REQUIRE_FALSE(standard.empty());
    for (const double x : standard) CHECK(x > 11000.0);
    // Beams farther apart than the span: a warning.
    route.spec["supportSpan"] = "3000";
    CHECK_FALSE(routeWarnings(route).empty());
}

TEST_CASE("the P&ID shows the equipment its lines end at") {
    CHECK(equipmentKind("Pump P-1") == "pump");
    CHECK(equipmentKind("Čerpadlo Grundfos") == "pump");
    CHECK(equipmentKind("Nádrž T-1") == "vessel");
    CHECK(equipmentKind("Výmenník tepla") == "exchanger");
    CHECK(equipmentKind("Kompresor K1") == "compressor");
    CHECK(equipmentKind("Rozvádzač") == "equipment");
    PipeRoute route;
    route.name = "L-101";
    route.spec = {{"size", "DN100"}};
    PipeRun run;
    run.points = {{0, 0, 0}, {3000, 0, 0}};
    route.runs = {run};
    const Document pid = routesPid({route}, "P&ID", {{"Pump P-1", "pump", "L-101", 0, true}, {"Tank T-1", "vessel", "L-101", 0, false}});
    std::vector<std::string> texts;
    for (const auto& a : pid.drawing().sheets[0].annotations) {
        if (a.underlay) {
            for (const auto& t : a.underlay->texts) texts.push_back(t.text);
        }
    }
    CHECK(std::find(texts.begin(), texts.end(), "Pump P-1") != texts.end());
    CHECK(std::find(texts.begin(), texts.end(), "Tank T-1") != texts.end());
}

TEST_CASE("plastic and copper lines over a rack sit on its beams too") {
    PipeRack rack;
    rack.spec = {{"width", "2000"}, {"height", "3000"}, {"bay", "3000"}};
    rack.start = {0, 0, 0};
    rack.end = {9000, 0, 0};
    PipeRoute route;
    route.spec = {{"system", "pe-ef"}, {"size", "110"}, {"supports", "clamp"}};
    PipeRun run;
    run.points = {{500, 3055, 0}, {8500, 3055, 0}};  // its bottom on the beams' top
    route.runs = {run};
    route.bearers = rackBearers(rack);
    int ubolts = 0, clamps = 0;
    for (const RoutePiece& p : planRoute(route).pieces) {
        if (p.kind != PipingKind::Support) continue;
        (p.choice.at("type") == "ubolt" ? ubolts : clamps) += 1;
    }
    CHECK(ubolts == 2);  // the beams at 3 and 6 m
    CHECK(clamps == 0);  // nothing more than a span out from them
    // But PE 110 spans 1.3 m: beams 3 m apart are too far, and the check says so.
    const auto warnings = routeWarnings(route);
    CHECK(std::any_of(warnings.begin(), warnings.end(), [](const std::string& w) { return w.find("1320 mm span") != std::string::npos; }));
    // Higher up, shoes as high as the gap.
    route.runs[0].points = {{500, 3255, 0}, {8500, 3255, 0}};
    int shoes = 0;
    for (const RoutePiece& p : planRoute(route).pieces) {
        if (p.kind == PipingKind::Support && p.name.find("H200") != std::string::npos) ++shoes;
    }
    CHECK(shoes == 2);
}

TEST_CASE("the P&ID draws each piece of equipment once and says where") {
    PipeRoute a;
    a.name = "L-1";
    a.spec = {{"size", "DN100"}};
    PipeRun run;
    run.points = {{0, 0, 0}, {3000, 0, 0}};
    a.runs = {run};
    PipeRoute b = a;
    b.name = "L-2";
    const std::vector<PidEquipment> equipment = {{"Pump P-1", "pump", "L-1", 0, true}, {"Pump P-1", "pump", "L-2", 0, true},
                                                 {"Tank T-1", "vessel", "L-2", 0, false}};
    const Document pid = routesPid({a, b}, "P&ID", equipment);
    std::vector<std::string> texts;
    for (const auto& annotation : pid.drawing().sheets[0].annotations) {
        if (annotation.underlay) {
            for (const auto& t : annotation.underlay->texts) texts.push_back(t.text);
        }
    }
    CHECK(std::count(texts.begin(), texts.end(), "Pump P-1") == 1);
    CHECK(std::count(texts.begin(), texts.end(), "from Pump P-1 (at L-1)") == 1);
    CHECK(std::count(texts.begin(), texts.end(), "Tank T-1") == 1);
    // Both on one sheet, and the line list says where each line comes from and goes to.
    REQUIRE(pid.drawing().sheets.size() == 2);
    const auto& table = pid.drawing().sheets[1].tables[0].cells;
    REQUIRE(table.size() == 3);
    CHECK(table[0][8] == "From");
    CHECK(table[1][8] == "Pump P-1");
    CHECK(table[2][9] == "Tank T-1");
}

TEST_CASE("equipment is made with its flanged nozzles as its ports") {
    std::string error;
    // EN 733 50-160: DN65 suction along the shaft 100 before the discharge, DN50 discharge 180 up.
    const PipingChoice pump = {{"type", "pump"}, {"size", "50-160"}, {"rating", "PN16"}};
    const auto ports = pipingPorts(PipingKind::Equipment, pump);
    REQUIRE(ports.size() == 2);
    CHECK(ports[0].name == "N1 suction");
    CHECK(ports[0].size == "DN65");
    CHECK(ports[0].point[0] == Catch::Approx(-100.0));
    CHECK(ports[0].direction[0] == Catch::Approx(-1.0));
    CHECK(ports[1].size == "DN50");
    CHECK(ports[1].point[1] == Catch::Approx(180.0));
    CHECK(ports[1].outside == Catch::Approx(60.3));
    const auto made = pipingPart(PipingKind::Equipment, pump, &error);
    REQUIRE(made.has_value());
    CHECK(made->properties().at("Nozzle 2").find("DN50 PN16 N2 discharge") != std::string::npos);
    CHECK(pipingDesignation(PipingKind::Equipment, pump) == "Centrifugal pump EN 733 - 50-160 - PN16");
    // Every kind, with a side nozzle where one is asked for.
    for (const std::string type : {"vessel", "tank", "exchanger", "compressor"}) {
        const PipingChoice c = {{"type", type}, {"side", "DN50"}};
        CHECK(pipingPart(PipingKind::Equipment, c, &error).has_value());
        const auto p = pipingPorts(PipingKind::Equipment, c);
        CHECK(p.size() == (type == "vessel" || type == "tank" ? 3u : type == "exchanger" ? 4u : 2u));
        for (const auto& port : p) CHECK(std::hypot(port.direction[0], port.direction[1], port.direction[2]) == Catch::Approx(1.0));
    }
    CHECK(equipmentKind(pipingDesignation(PipingKind::Equipment, {{"type", "exchanger"}})) == "exchanger");
    CHECK(equipmentKind(pipingDesignation(PipingKind::Equipment, {{"type", "tank"}})) == "vessel");
}

TEST_CASE("a route finds its way along X, Y and Z round what stands between") {
    // A wall 3 m high and 12 m long across the way from (0, 500, 0) to (6000, 500, 0).
    AutoRouteRequest request;
    request.from = {0, 500, 0};
    request.to = {6000, 500, 0};
    request.outside = 114.3;
    request.obstacles = {{{2900, 0, -6000}, {3100, 3000, 6000}, false}};
    const AutoRouteResult way = autoRoute(request);
    REQUIRE(way.problem.empty());
    REQUIRE(way.points.size() >= 4);
    CHECK(way.points.front() == request.from);
    CHECK(way.points.back() == request.to);
    for (std::size_t i = 1; i < way.points.size(); ++i) {
        int moved = 0;
        for (int k = 0; k < 3; ++k) moved += std::fabs(way.points[i][k] - way.points[i - 1][k]) > 1e-6;
        CHECK(moved == 1);  // along an axis
    }
    // Over the wall (2 x 2.6 m up and down, not 2 x 6 m round), the pipe's half and 50 mm above it.
    double top = 0.0;
    for (const auto& p : way.points) top = std::max(top, p[1]);
    CHECK(top == Catch::Approx(3000 + 57.15 + 50));
    CHECK(way.bends == 2);  // the free ends go up and come down: no bend there

    // A nozzle facing up leaves upward; one facing down is come onto from below.
    request.fromDirection = {0, 1, 0};
    request.to = {6000, 3500, 0};
    request.toDirection = {0, -1, 0};
    const AutoRouteResult nozzles = autoRoute(request);
    REQUIRE(nozzles.problem.empty());
    CHECK(nozzles.points[1][0] == Catch::Approx(0.0));
    CHECK(nozzles.points[1][1] > 500.0);
    const auto& last = nozzles.points[nozzles.points.size() - 2];
    CHECK(last[0] == Catch::Approx(6000.0));
    CHECK(last[1] < 3500.0);

    // A rack's corridor a little out of the way draws the route onto it.
    AutoRouteRequest rack;
    rack.from = {0, 4000, 0};
    rack.to = {20000, 4000, 0};
    rack.outside = 60.3;
    rack.corridors = {{{-500, 4999, -400}, {20500, 5001, 400}, true}};
    const AutoRouteResult onRack = autoRoute(rack);
    REQUIRE(onRack.problem.empty());
    double along = 0.0;
    for (std::size_t i = 1; i < onRack.points.size(); ++i) {
        if (std::fabs(onRack.points[i][1] - 5000.0) < 1.0 && std::fabs(onRack.points[i - 1][1] - 5000.0) < 1.0) {
            along += std::fabs(onRack.points[i][0] - onRack.points[i - 1][0]);
        }
    }
    CHECK(along > 19000.0);

    // Boxed in: no way.
    AutoRouteRequest shut;
    shut.from = {0, 0, 0};
    shut.to = {5000, 0, 0};
    shut.obstacles = {{{-100, -100, -100}, {100, 100, 100}, false}};
    CHECK_FALSE(autoRoute(shut).problem.empty());
}

TEST_CASE("springs are chosen by load, movement and variability") {
    // Size 7 works from 392 to 672 lb, as the makers' tables give it.
    const auto& sizes = variableSpringSizes();
    REQUIRE(sizes.size() == 25);
    CHECK(sizes[9].size == "7");
    CHECK(sizes[9].low == Catch::Approx(1740.0).margin(5.0));
    CHECK(sizes[9].high == Catch::Approx(2990.0).margin(10.0));
    CHECK(sizes[10].low < sizes[9].high);  // the ranges overlap
    // 1366 N hot, 13 mm up, 20 %: size 5; the short series varies 22 %, the middle one does.
    const SpringSelection a = selectSpring(1366.0, 13.0, 0.20);
    REQUIRE(a.ok);
    CHECK(a.type == "variable");
    CHECK(a.size == "5");
    CHECK(a.series == "M");
    CHECK(a.cold == Catch::Approx(1366.0 + a.rate * 13.0).epsilon(0.01));
    CHECK(a.cold > a.hot);  // it rises warming up: set heavier cold
    CHECK(a.variability <= 0.20);
    // Moving down, it is set lighter.
    CHECK(selectSpring(1366.0, -13.0, 0.20).cold < 1366.0);
    // 60 mm on 1 kN is too much for any variable spring at 25 %: a constant hanger.
    const SpringSelection c = selectSpring(1000.0, 60.0, 0.25);
    REQUIRE(c.ok);
    CHECK(c.type == "constant");
    CHECK_FALSE(selectSpring(1000.0, 60.0, 0.25, "variable").ok);
    // 20 kN through 80 mm: travel 80 + 25 -> 125 mm; 2500 N m -> size 12.
    const SpringSelection k = selectSpring(20000.0, -80.0, 0.25, "constant");
    REQUIRE(k.ok);
    CHECK(k.travel == Catch::Approx(125.0));
    CHECK(k.size == "12");
    CHECK(hangerRod(3000.0) == "M12");
    CHECK(hangerRod(19000.0) == "M24");  // 0.9 x 353 mm² x 62 MPa = 19.7 kN
    CHECK(hangerRod(20000.0) == "M30");
}

TEST_CASE("a hot line rising from its fixed end hangs on springs where it moves") {
    PipeRoute route;
    route.spec = {{"size", "DN100"}, {"supports", "clamp"}, {"temperature", "250"}};
    PipeRun run;
    run.points = {{0, 0, 0}, {0, 5000, 0}, {12000, 5000, 0}};
    run.start = "flange";
    route.runs = {run};
    const RoutePlan plan = planRoute(route);
    CHECK(plan.problems.empty());
    int springs = 0, rigid = 0;
    for (const RoutePiece& p : plan.pieces) {
        if (p.kind == PipingKind::Spring) ++springs;
        if (p.kind == PipingKind::Support) ++rigid;
    }
    CHECK(springs >= 3);  // the level part, 5 m over its fixed end, rises 14.4 mm
    const auto loads = routeSupportLoads(route, plan);
    double total = 0.0;
    for (const SupportLoad& l : loads) {
        total += l.load;
        if (l.what == "variable spring" || l.what == "constant hanger") {
            CHECK(l.spring.ok);
            CHECK(l.movement > 5.0);
            CHECK(l.spring.variability <= 0.25);
        }
    }
    // The whole weight: 114.3 x 3.6 steel (9.83 kg/m) and its water (8.3 kg/m) over 17 m, and the flange.
    CHECK(total == Catch::Approx((9.83 + 8.3) * 17.0 * 9.81 + 5.5 * 9.81).epsilon(0.08));
    // Without springs the same supports stay rigid.
    route.spec["springs"] = "none";
    for (const RoutePiece& p : planRoute(route).pieces) CHECK(p.kind != PipingKind::Spring);
    CHECK(pipingPart(PipingKind::Spring, {{"type", "constant"}, {"mount", "base"}}, nullptr).has_value());
    CHECK(pipingDesignation(PipingKind::Spring, {{"size", "5"}, {"series", "M"}, {"load", "1366"}, {"cold", "1517"}}) ==
          "Variable spring hanger 5 M - 1.37/1.52 kN");
}

TEST_CASE("the isometric tags each support and lists them with their springs") {
    PipeRoute route;
    route.spec = {{"size", "DN100"}, {"supports", "clamp"}, {"temperature", "250"}};
    PipeRun run;
    run.points = {{0, 0, 0}, {0, 5000, 0}, {12000, 5000, 0}};
    run.start = "flange";
    route.runs = {run};
    const RoutePlan plan = planRoute(route);
    const auto loads = routeSupportLoads(route, plan);
    const Document iso = routeIsometric(route, "L-7");
    const auto& sheets = iso.drawing().sheets;
    REQUIRE(sheets.size() == 2);
    CHECK(sheets[1].name == "Supports");
    const DrawingTable& list = sheets[1].tables.front();
    CHECK(list.cells.size() == loads.size() + 1);  // a row each and the heading
    CHECK(list.cells[0][7] == "Spring");
    bool spring = false;
    for (const auto& row : list.cells) spring = spring || row[7].rfind("Variable size", 0) == 0;
    CHECK(spring);
    // Every support's mark written by it on the isometric.
    std::vector<std::string> texts;
    for (const auto& t : sheets[0].annotations.front().underlay->texts) texts.push_back(t.text);
    for (const SupportLoad& l : loads) {
        if (l.piece == static_cast<std::size_t>(-1)) continue;
        CHECK(std::find(texts.begin(), texts.end(), l.mark) != texts.end());
    }
    // A route without supports keeps to its one sheet.
    route.spec.erase("supports");
    CHECK(routeIsometric(route, "L-7").drawing().sheets.size() == 1);
}

TEST_CASE("the P&ID takes instruments, control valves, loops and notes added by hand") {
    PipeRoute route;
    route.name = "L-1";
    route.spec = {{"size", "DN80"}};
    PipeRun run;
    run.points = {{0, 0, 0}, {6000, 0, 0}};
    run.start = "flange";
    run.finish = "flange";
    route.runs = {run};
    PidEdits edits;
    edits.instruments = {{"FT-101", "L-1", 0, 0.4, "field", true}, {"FIC-101", "L-1", 0, 0.6, "dcs", false}};
    edits.valves = {{"FV-101", "L-1", 0, 0.8, "FO"}};
    edits.links = {{"FT-101", "FIC-101", "electric"}, {"FIC-101", "FV-101", "pneumatic"}};
    edits.notes = {{1, 250.0, 200.0, "Loop 101\nkeeps the flow"}};
    edits.moves = {{"L-1", 0.0, -20.0}};
    // Kept as text and read back the same.
    const PidEdits again = pidEditsFromText(pidEditsText(edits));
    CHECK(pidEditsText(again) == pidEditsText(edits));
    REQUIRE(again.notes.size() == 1);
    CHECK(again.notes[0].text == "Loop 101\nkeeps the flow");
    CHECK_FALSE(again.instruments[1].online);
    CHECK(instrumentFunction("FIC-101") == "Flow indicating controller");
    CHECK(instrumentFunction("PDT-7") == "Differential pressure transmitter");
    CHECK(instrumentFunction("LT-3") == "Level transmitter");
    CHECK(instrumentFunction("TE-1") == "Temperature element");

    const auto textsOf = [](const Document& pid) {
        std::vector<std::string> out;
        for (const auto& t : pid.drawing().sheets.front().annotations.front().underlay->texts) out.push_back(t.text);
        return out;
    };
    const auto dashed = [](const Document& pid) {
        const auto& paths = pid.drawing().sheets.front().annotations.front().underlay->paths;
        return std::count_if(paths.begin(), paths.end(), [](const Underlay::Path& p) { return p.line == 2 && p.layer == "TEXT"; });
    };
    const Document plain = routesPid({route}, "P&ID");
    const Document edited = routesPid({route}, "P&ID", {}, edits);
    const auto texts = textsOf(edited);
    for (const char* t : {"FT", "FIC", "101", "FV-101", "FO", "Loop 101", "keeps the flow"}) {
        CHECK(std::find(texts.begin(), texts.end(), t) != texts.end());
    }
    const auto before = textsOf(plain);
    CHECK(std::find(before.begin(), before.end(), "FV-101") == before.end());
    CHECK(dashed(edited) > dashed(plain));  // the electric signal from FT-101 to FIC-101
}

TEST_CASE("the basic stress check: pressure and weight on the spans, the legs' expansion") {
    PipeRoute route;
    route.spec = {{"size", "DN100"}, {"supports", "clamp"}, {"supportSpan", "6000"}, {"designPressure", "16"}, {"corrosion", "0"}};
    PipeRun run;
    run.points = {{0, 0, 0}, {12000, 0, 0}};
    run.start = "flange";
    run.finish = "flange";
    route.runs = {run};
    const RoutePlan plan = planRoute(route);
    const auto checks = routeStressChecks(route, plan);
    REQUIRE(checks.size() == 1);  // the worst span; no temperature, no expansion
    const StressCheck& c = checks.front();
    CHECK(c.kind == "sustained");
    CHECK(c.where == "span H1 - H2");
    // 114.3 x 3.6 less its 12.5 % tolerance; full of water: 0.178 N/mm over 6 m inside, w L² / 10.
    const double en = 3.6 * 0.875, di = 114.3 - 2.0 * en;
    const double z = 3.14159265 * (std::pow(114.3, 4) - std::pow(di, 4)) / (32.0 * 114.3);
    const double w = (pipeMassPerMetre(114.3, 3.6, 7850.0) + 3.14159265 / 4.0 * std::pow(114.3 - 7.2, 2) * 1e-6 * 1000.0) * 9.81 / 1000.0;
    CHECK(c.stress == Catch::Approx(1.6 * 114.3 / (4.0 * en) + w * 6000.0 * 6000.0 / 10.0 / z).epsilon(0.02));
    CHECK(c.allowed == Catch::Approx(150.0));  // P235GH at 20 °C: min(235 / 1.5, 360 / 2.4)
    CHECK(c.ok);

    // Warmed to 250 °C: an L between two fixed ends - the 9 m leg's growth bends the 2 m one.
    PipeRoute hot;
    hot.spec = {{"size", "DN100"}, {"temperature", "250"}};
    PipeRun l;
    l.points = {{0, 0, 0}, {9000, 0, 0}, {9000, 0, 2000}};
    l.start = "flange";
    l.finish = "flange";
    hot.runs = {l};
    const auto hotChecks = routeStressChecks(hot, planRoute(hot));
    const auto leg = std::find_if(hotChecks.begin(), hotChecks.end(), [](const StressCheck& s) { return s.where == "leg 1 - 2"; });
    REQUIRE(leg != hotChecks.end());
    // i 3 E do dL / L², dL = 12e-6 x 240 x 9000.
    CHECK(leg->stress == Catch::Approx(leg->sif * 3.0 * 203000.0 * 114.3 * 12e-6 * 240.0 * 9000.0 / (2000.0 * 2000.0)).epsilon(0.01));
    CHECK_FALSE(leg->ok);  // far too short a side leg
    CHECK(leg->sif > 1.5);
    // Plastic lines go by their makers' rules.
    hot.spec["system"] = "pe-ef";
    CHECK(routeStressChecks(hot, planRoute(hot)).empty());
}

TEST_CASE("the loads on a held end and a pump nozzle's API 610 check") {
    // API 610 table 5: a 6 in end nozzle takes 3110 N along the shaft (700 lbf), 2490 across, 2050 up.
    const auto end = api610Allowable("DN150", "end");
    REQUIRE(end.has_value());
    CHECK(end->fx == Catch::Approx(3110.0));
    CHECK(end->fy == Catch::Approx(2490.0));
    CHECK(end->fz == Catch::Approx(2050.0));
    CHECK(end->mr == Catch::Approx(3130.0));
    CHECK(api610Allowable("6", "top")->fz == Catch::Approx(3110.0));
    CHECK_FALSE(api610Allowable("DN25", "top").has_value());
    const NozzleCheck half = checkPumpNozzle({0, 0, -1025.0}, {0, 0, 0}, "DN150", "end");
    CHECK(half.ratio == Catch::Approx(0.5));
    CHECK(half.worst == "FZ");
    CHECK(half.ok);
    CHECK_FALSE(checkPumpNozzle({4000.0, 0, 0}, {0, 0, 0}, "DN150", "end").ok);
    CHECK(checkPumpNozzle({4000.0, 0, 0}, {0, 0, 0}, "DN150", "end", 2.0).ok);  // annex F

    // An L between two flanged ends at 250 °C: the 6 m leg's growth bends the 2 m leg on the start.
    PipeRoute route;
    route.spec = {{"size", "DN100"}, {"temperature", "250"}};
    PipeRun run;
    run.points = {{0, 0, 0}, {0, 0, 2000}, {6000, 0, 2000}};
    run.start = "flange";
    run.finish = "flange";
    route.runs = {run};
    const auto loads = routeEndLoads(route, planRoute(route));
    REQUIRE(loads.size() == 2);
    const EndLoad& start = loads[0];
    CHECK(start.atStart);
    const double di = 114.3 - 2.0 * 3.6, inertia = 3.14159265 / 64.0 * (std::pow(114.3, 4) - std::pow(di, 4));
    const double growth = 12e-6 * 240.0 * 6000.0;
    CHECK(start.force[0] == Catch::Approx(-12.0 * 203000.0 * inertia * growth / std::pow(2000.0, 3)).epsilon(0.01));
    CHECK(std::hypot(start.moment[0], start.moment[1], start.moment[2]) ==
          Catch::Approx(6.0 * 203000.0 * inertia * growth / (2000.0 * 2000.0) / 1000.0).epsilon(0.01));
    CHECK(start.force[1] < 0.0);  // its share of the weight
    // Cold, only the weight.
    route.spec["temperature"] = "none";
    const auto cold = routeEndLoads(route, planRoute(route));
    CHECK(cold[0].force[0] == Catch::Approx(0.0));
    CHECK(cold[0].force[1] < 0.0);
}

TEST_CASE("vents with a valve and the route's pressure test") {
    PipeRoute route;
    route.spec = {{"size", "DN100"}, {"ventsDrains", "valve"}, {"designPressure", "10"}};
    PipeRun run;
    run.points = {{0, 2000, 0}, {0, 0, 0}, {3000, 0, 0}, {3000, 2000, 0}, {6000, 2000, 0}, {6000, 0, 0}};
    run.start = "flange";
    run.finish = "flange";
    route.runs = {run};
    const RoutePlan plan = planRoute(route);
    CHECK(plan.problems.empty());
    int valves = 0, nipples = 0, plugs = 0;
    for (const RoutePiece& p : plan.pieces) {
        if (p.kind != PipingKind::ThreadedFitting) continue;
        valves += p.choice.at("type") == "ballvalve";
        nipples += p.choice.at("type") == "nipple";
        plugs += p.choice.at("type") == "plug";
    }
    CHECK(valves == 2);  // the drain in the dip, the vent on the hump
    CHECK(nipples == 2);
    CHECK(plugs == 2);
    CHECK(pipingDesignation(PipingKind::ThreadedFitting, {{"type", "ballvalve"}, {"size", "1/2"}}) == "Ball valve, female threads EN 13547 - Rp 1/2");

    // EN 13480-5 at 20 °C: max(1.25 x 10, 1.43 x 10) = 14.3 bar.
    const PressureTest en = routePressureTest(route, plan);
    CHECK(en.test == Catch::Approx(14.3));
    CHECK(en.vents == 1);
    CHECK(en.drains == 1);
    // The bore 114.3 - 2 x 3.6 over 2 + 3 + 2 + 3 + 2 m.
    CHECK(en.volume == Catch::Approx(3.14159265 / 4.0 * 107.1 * 107.1 * 12000.0 * 1e-6).epsilon(0.02));
    // ASME B31.3 at 20 °C: 1.5 x 10 bar.
    route.spec["designCode"] = "asme-b31.3";
    CHECK(routePressureTest(route, planRoute(route)).test == Catch::Approx(15.0));
    // Warm, the stress ratio raises it: EN at 250 °C, f20 / ft = 150 / 100.
    route.spec["designCode"] = "en13480";
    route.spec["temperature"] = "250";
    CHECK(routePressureTest(route, planRoute(route)).test == Catch::Approx(18.8));
}

TEST_CASE("the weld log: process, WPS, the share tested and heat treatment") {
    PipeRoute route;
    route.spec = {{"size", "DN200"}, {"designPressure", "40"}, {"medium", "steam"}};
    PipeRun run;
    run.points = {{0, 0, 0}, {5000, 0, 0}, {5000, 0, 5000}, {10000, 0, 5000}, {10000, 0, 10000}};
    run.start = "flange";
    run.finish = "flange";
    route.runs = {run};
    const RoutePlan plan = planRoute(route);
    const WeldLog log = routeWeldLog(route, plan);
    // Steam (a group 2 gas), PS x DN = 40 x 200 = 8000 > 5000: category III, 25 % of the butt welds.
    CHECK(log.category == "III");
    CHECK(log.share == Catch::Approx(25.0));
    REQUIRE_FALSE(log.welds.empty());
    int volumetric = 0, butts = 0;
    for (const WeldRecord& w : log.welds) {
        if (w.type == "BW") ++butts;
        volumetric += w.volumetric;
        CHECK(w.material == "P235GH");
        CHECK(w.group == "1.1");
        CHECK(w.inchDia == Catch::Approx(8.0));
        CHECK(w.thickness > 0.0);
        CHECK_FALSE(w.pwht);
        CHECK(w.wps.rfind("WPS-11-", 0) == 0);
    }
    CHECK(volumetric == static_cast<int>(std::ceil(butts * 0.25)));
    CHECK(log.inchDia == Catch::Approx(8.0 * log.welds.size()));
    // Water at 10 bar: no category, VT only; the class can ask for more.
    route.spec = {{"size", "DN200"}, {"designPressure", "10"}, {"medium", "water"}};
    CHECK(routeWeldLog(route, planRoute(route)).share == Catch::Approx(0.0));
    route.spec["ndt"] = "100";
    for (const WeldRecord& w : routeWeldLog(route, planRoute(route)).welds) CHECK(w.volumetric);
    // ASME B31.3: 5 % random; a 25 mm wall over 19 mm wants heat treatment.
    route.spec = {{"standard", "asme-b16.9"}, {"size", "NPS 8"}, {"designCode", "asme-b31.3"}};
    const WeldLog asme = routeWeldLog(route, planRoute(route));
    CHECK(asme.share == Catch::Approx(5.0));
    CHECK(asme.welds.front().material == "A106 Gr. B");
}

TEST_CASE("several routes found together go round each other, the biggest first") {
    AutoRouteRequest big, small;
    big.from = {0, 1000, 0};
    big.to = {8000, 1000, 0};
    big.outside = 219.1;
    small.from = {4000, 1000, -3000};  // across the big one's way
    small.to = {4000, 1000, 3000};
    small.outside = 60.3;
    const auto ways = autoRouteMany({small, big});
    REQUIRE(ways.size() == 2);
    REQUIRE(ways[0].problem.empty());
    REQUIRE(ways[1].problem.empty());
    // The big one first: straight; the small one round it, clear of it by its half and 50 mm.
    CHECK(ways[1].points.size() == 2);
    const double clear = 219.1 / 2.0 + 60.3 / 2.0 + 50.0 - 1.0;
    for (std::size_t k = 1; k < ways[0].points.size(); ++k) {
        const auto& a = ways[0].points[k - 1];
        const auto& b = ways[0].points[k];
        // Where it crosses the big one's line (z = 0), it is off it in y.
        if ((a[2] - 0.0) * (b[2] - 0.0) < 0.0 || (std::fabs(a[2]) < 1e-6 && std::fabs(b[2]) < 1e-6)) {
            CHECK(std::fabs(a[1] - 1000.0) >= clear);
        }
    }
}

TEST_CASE("a cable tray route: bends, risers, a tee, supports and the fill") {
    PipeRoute route;
    route.spec = {{"system", "tray"}, {"width", "300"}, {"height", "60"}, {"supports", "ceiling"},
                  {"cables", "12x14.5, 6x22, 2x38"}};
    PipeRun main;
    main.points = {{0, 3000, 0}, {6000, 3000, 0}, {6000, 3000, 4000}, {6000, 5000, 4000}, {6000, 5000, 8000}};
    PipeRun branch;
    branch.points = {{3000, 3000, 0}, {3000, 3000, -2500}};
    branch.size = "150";
    route.runs = {main, branch};
    CHECK(isTrayRoute(route));
    const RoutePlan plan = planRoute(route);
    CHECK(plan.problems.empty());
    std::map<std::string, int> fittings;
    int trays = 0, supports = 0;
    for (const RoutePiece& p : plan.pieces) {
        if (p.kind == PipingKind::Tray) ++trays;
        if (p.kind == PipingKind::TraySupport) ++supports;
        if (p.kind == PipingKind::TrayFitting) ++fittings[p.choice.at("fitting")];
    }
    CHECK(fittings["flat"] == 1);
    CHECK(fittings["up"] == 1);
    CHECK(fittings["down"] == 1);
    CHECK(fittings["tee"] == 1);
    CHECK(fittings["connector"] > 0);
    CHECK(trays > 4);
    CHECK(supports > 6);

    // Every bend's ends meet a straight's end: the pieces join up.
    std::vector<std::array<double, 3>> ends;
    for (const RoutePiece& p : plan.pieces) {
        if (p.kind != PipingKind::Tray) continue;
        for (const PipingPort& port : pipingPorts(p.kind, p.choice)) ends.push_back(p.placement.apply(port.point));
    }
    for (const RoutePiece& p : plan.pieces) {
        if (p.kind != PipingKind::TrayFitting || p.choice.at("fitting") == "connector") continue;
        for (const PipingPort& port : pipingPorts(p.kind, p.choice)) {
            const auto at = p.placement.apply(port.point);
            double nearest = 1e9;
            for (const auto& e : ends) {
                nearest = std::min(nearest, std::hypot(at[0] - e[0], at[1] - e[1], at[2] - e[2]));
            }
            CHECK(nearest < 1.0);
        }
    }

    // 12 x 14.5 + 6 x 22 + 2 x 38 mm over 300 x (60 - 5) is 40 % full.
    const TrayCheck check = routeTrayCheck(route);
    CHECK(check.count == 20);
    CHECK(check.fill == Catch::Approx(40.0).margin(1.0));
    CHECK(check.ok);
    CHECK(!routeWarnings(route).empty());
    // Pipe checks leave a tray alone.
    CHECK(routeHighLows(route).empty());
    CHECK(routePressureTest(route, plan).test == 0.0);

    route.spec["fillLimit"] = "30";
    CHECK_FALSE(routeTrayCheck(route).ok);
    CHECK(pipingDesignation(PipingKind::Tray, {{"type", "ladder"}, {"width", "400"}, {"height", "110"}, {"length", "3000"}})
              .find("400x110") != std::string::npos);
}

TEST_CASE("platforms, stairs, fixed ladders and guard rails by EN ISO 14122") {
    // A 3 m stair at 38°: 16 risers of 187.5 mm, going 255 mm, so g + 2h = 630.
    CHECK(pipingDesignation(PipingKind::AccessStair, {{"height", "3000"}}) == "Stair 3000 x 800 - 16 x 188 / 255 - 36.3° - HDG");
    auto stair = accessChecks(PipingKind::AccessStair, {{"height", "3000"}});
    REQUIRE(!stair.empty());
    CHECK(stair.front().find("g + 2h = 630") != std::string::npos);
    stair = accessChecks(PipingKind::AccessStair, {{"height", "4000"}, {"rails", "none"}, {"width", "1200"}});
    const auto has = [](const std::vector<std::string>& lines, const std::string& text) {
        return std::any_of(lines.begin(), lines.end(), [&](const std::string& l) { return l.find(text) != std::string::npos; });
    };
    CHECK(has(stair, "landing"));
    CHECK(has(stair, "at least one"));
    CHECK(has(stair, "both sides"));
    CHECK(has(accessChecks(PipingKind::AccessStair, {{"angle", "45"}}), "occasional"));

    // A ladder over 3 m gets its cage by itself; without one it is flagged; past 6 m rest platforms.
    CHECK(pipingDesignation(PipingKind::AccessLadder, {{"height", "4000"}}) == "Fixed ladder 4000 x 500 with cage - HDG");
    CHECK(pipingDesignation(PipingKind::AccessLadder, {{"height", "2500"}}) == "Fixed ladder 2500 x 500 - HDG");
    CHECK(has(accessChecks(PipingKind::AccessLadder, {{"height", "4000"}, {"cage", "no"}}), "safety cage"));
    CHECK(has(accessChecks(PipingKind::AccessLadder, {{"height", "8000"}}), "rest platforms"));
    CHECK(has(accessChecks(PipingKind::AccessLadder, {{"height", "12000"}}), "10 m at most"));

    // A platform 2.5 m up open at the back is flagged; with rails all round it is within the standard.
    CHECK(has(accessChecks(PipingKind::AccessPlatform, {}), "1 side without a guard rail"));
    CHECK(accessChecks(PipingKind::AccessPlatform, {{"railBack", "yes"}}) == std::vector<std::string>{"Within EN ISO 14122-2/3"});
    CHECK(accessChecks(PipingKind::AccessPlatform, {{"legs", "400"}}) == std::vector<std::string>{"Within EN ISO 14122-2/3"});
    CHECK(pipingDesignation(PipingKind::AccessPlatform, {}) == "Platform 3000 x 1000 grating - UPN 140 - HDG");
    CHECK(has(accessChecks(PipingKind::AccessRail, {{"height", "1000"}, {"toeBoard", "no"}}), "toe board"));
    CHECK(accessChecks(PipingKind::Pipe, {}).empty());
    CHECK(findPipingKind("access_ladder") != nullptr);
}

TEST_CASE("the finite element analysis against the beam formulas") {
    // A 6 m cantilever from a nozzle: the reaction is its weight, the moment w L^2 / 2, the tip
    // drops w L^4 / (8 E I).
    PipeRoute route;
    route.spec = {{"size", "DN100"}, {"supports", "none"}};
    PipeRun run;
    run.points = {{0, 0, 0}, {6000, 0, 0}};
    run.start = "nozzle";
    route.runs = {run};
    const RoutePlan plan = planRoute(route);
    const FemResult fem = routeFem(route, plan);
    INFO((fem.lines.empty() ? std::string() : fem.lines.front()));
    REQUIRE(fem.restraints.size() == 1);
    CHECK(fem.restraints[0].weight[1] > 0.0);  // up on the pipe
    // The tip's drop and the moment at the nozzle go together: d = M L^2 / (4 E I) for a uniform load.
    const double od = 114.3, t = 3.6, di = od - 2.0 * t;
    const double inertia = 3.14159265 / 64.0 * (std::pow(od, 4) - std::pow(di, 4));
    const double moment = std::abs(fem.restraints[0].momentWeight[2]) * 1000.0;  // N mm
    double tip = 0.0;
    for (const FemNode& n : fem.nodes) tip = std::min(tip, n.weight[1]);
    CHECK(-tip == Catch::Approx(moment * 6000.0 * 6000.0 / (4.0 * 203000.0 * inertia)).epsilon(0.01));
    // The moment is the weight beyond the nozzle about it: at least the pipe's own w L^2 / 2.
    CHECK(moment > 0.9 * fem.restraints[0].weight[1] * 6000.0 / 2.0 * 0.9);

    // Held at both ends and heated to 120 °C: the anchors take E A alpha dT along it.
    route.spec["temperature"] = "120";
    route.runs[0].finish = "nozzle";
    const FemResult hot = routeFem(route, planRoute(route));
    REQUIRE(hot.restraints.size() == 2);
    const double area = 3.14159265 / 4.0 * (od * od - di * di);
    CHECK(std::abs(hot.restraints[0].operating[0] - hot.restraints[0].weight[0]) == Catch::Approx(203000.0 * area * 12e-6 * 100.0).epsilon(0.01));
    // Straight between anchors it only pushes them: no bending, no expansion stress.
    CHECK(hot.expansionRatio == Catch::Approx(0.0).margin(1e-6));
}

TEST_CASE("the finite element analysis of an L with supports, a spring and a branch") {
    PipeRoute route;
    route.spec = {{"size", "DN100"}, {"supports", "shoe"}, {"temperature", "200"}, {"designPressure", "16"}};
    PipeRun main;
    main.points = {{0, 0, 0}, {8000, 0, 0}, {8000, 0, 6000}};
    main.start = "nozzle";
    main.finish = "nozzle";
    PipeRun branch;
    branch.points = {{4000, 0, 0}, {4000, 0, -3000}};
    branch.size = "DN50";
    route.runs = {main, branch};
    const RoutePlan plan = planRoute(route);
    const FemResult fem = routeFem(route, plan);
    std::string text;
    for (const auto& l : fem.lines) text += l + "\n";
    INFO(text);
    REQUIRE(fem.nodes.size() > 10);
    CHECK(fem.elementCount > 10);
    CHECK(fem.restraints.size() > 3);
    CHECK(fem.sustainedRatio > 0.0);
    CHECK(fem.sustainedRatio < 1.0);
    CHECK(fem.expansionRatio > 0.0);
    // The elbow's and the tee's factors.
    double sif = 1.0;
    for (const FemNode& n : fem.nodes) sif = std::max(sif, n.sif);
    CHECK(sif > 1.5);
    // The weight comes back through the restraints.
    double up = 0.0;
    for (const FemRestraint& r : fem.restraints) up += r.weight[1];
    CHECK(up > 0.0);
    CHECK(fem.lines.size() >= 3);
}

TEST_CASE("an HVAC duct route: bends, tees, a reducer, dampers, outlets, hangers and the air") {
    PipeRoute route;
    route.spec = {{"system", "duct"}, {"shape", "round"}, {"diameter", "315"}, {"airflow", "1500"}};
    PipeRun main;
    main.points = {{0, 3000, 0}, {8000, 3000, 0}, {8000, 3000, 6000}};
    PipeRun branch;
    branch.points = {{3000, 3000, 0}, {3000, 3000, -3000}};
    branch.size = "200";
    PipeRun on;
    on.points = {{8000, 3000, 6000}, {8000, 3000, 9000}};
    on.size = "250";
    route.runs = {main, branch, on};
    CHECK(isDuctRoute(route));
    const RoutePlan plan = planRoute(route);
    CHECK(plan.problems.empty());
    std::map<std::string, int> fittings;
    int ducts = 0, dampers = 0, outlets = 0, hangers = 0;
    for (const RoutePiece& p : plan.pieces) {
        if (p.kind == PipingKind::Duct) ++ducts;
        if (p.kind == PipingKind::DuctDamper) ++dampers;
        if (p.kind == PipingKind::DuctTerminal) ++outlets;
        if (p.kind == PipingKind::DuctHanger) ++hangers;
        if (p.kind == PipingKind::DuctFitting) ++fittings[p.choice.at("fitting")];
    }
    CHECK(fittings["bend"] == 1);
    CHECK(fittings["tee"] == 1);
    CHECK(fittings["reducer"] == 1);
    CHECK(dampers == 1);   // on the branch
    CHECK(outlets == 2);   // the branch's end and the run going on's end
    CHECK(ducts >= 5);
    CHECK(hangers > 4);

    // The pieces join: each fitting's ports meet a duct's end or another fitting's.
    std::vector<std::array<double, 3>> ends;
    for (const RoutePiece& p : plan.pieces) {
        if (p.kind == PipingKind::DuctHanger) continue;
        for (const PipingPort& port : pipingPorts(p.kind, p.choice)) ends.push_back(p.placement.apply(port.point));
    }
    for (const RoutePiece& p : plan.pieces) {
        if (p.kind != PipingKind::DuctFitting && p.kind != PipingKind::DuctDamper) continue;
        for (const PipingPort& port : pipingPorts(p.kind, p.choice)) {
            const auto at = p.placement.apply(port.point);
            int meets = 0;
            for (const auto& e : ends) meets += std::hypot(at[0] - e[0], at[1] - e[1], at[2] - e[2]) < 1.0;
            CHECK(meets >= 2);  // itself and another
        }
    }

    // The air: outlets share it by their ducts' areas, 200² : 250² of 1500 m³/h.
    const DuctCheck air = routeDuctCheck(route);
    REQUIRE(air.runs.size() == 3);
    CHECK(air.runs[0].flow == Catch::Approx(1500.0));
    CHECK(air.runs[1].flow == Catch::Approx(1500.0 * 40000.0 / (40000.0 + 62500.0)));
    CHECK(air.runs[0].velocity == Catch::Approx(1500.0 / 3600.0 / (3.14159265 / 4.0 * 0.315 * 0.315)).epsilon(0.001));
    // About 1.1 Pa/m for Ø315 at 5.3 m/s in galvanized sheet (the usual duct charts).
    CHECK(air.runs[0].friction == Catch::Approx(1.1).margin(0.15));
    CHECK(air.pressure > 20.0);
    CHECK(air.ok);
    route.spec["maxVelocity"] = "4";
    const DuctCheck fast = routeDuctCheck(route);
    CHECK_FALSE(fast.ok);
    CHECK(fast.lines.front().find("faster than 4 m/s") != std::string::npos);
    // Pipe checks leave it alone.
    CHECK(routePressureTest(route, plan).test == 0.0);
    CHECK(routeFem(route, plan).nodes.empty());

    // A rectangular one turning up: that bend takes the height in its plane; turning on from the
    // riser toward its width, the next one the width.
    PipeRoute rect;
    rect.spec = {{"system", "duct"}, {"shape", "rect"}, {"width", "600"}, {"height", "300"}};
    PipeRun r;
    r.points = {{0, 3000, 0}, {5000, 3000, 0}, {5000, 4500, 0}, {5000, 4500, 4000}};
    rect.runs = {r};
    const RoutePlan rp = planRoute(rect);
    CHECK(rp.problems.empty());
    std::vector<std::string> inPlane;
    for (const RoutePiece& p : rp.pieces) {
        if (p.kind == PipingKind::DuctFitting && p.choice.at("fitting") == "bend") inPlane.push_back(p.choice.at("width"));
    }
    CHECK(inPlane == std::vector<std::string>{"300", "600"});
    CHECK(pipingDesignation(PipingKind::Duct, {{"shape", "rect"}, {"width", "600"}, {"height", "300"}}) ==
          "Rectangular duct EN 1505 600x300 - 1500 mm - galvanized");
}

TEST_CASE("duct routes: a rectangular branch, outlets' own airflows and a silencer") {
    PipeRoute route;
    route.spec = {{"system", "duct"}, {"shape", "rect"}, {"width", "600"}, {"height", "300"}, {"airflow", "3000"}, {"silencer", "900"},
                  {"flows", "2:500"}};
    PipeRun main;
    main.points = {{0, 3000, 0}, {6000, 3000, 0}, {6000, 3000, 5000}};
    PipeRun branch;
    branch.points = {{3000, 3000, 0}, {3000, 3000, -2500}};
    branch.size = "300x200";
    route.runs = {main, branch};
    const RoutePlan plan = planRoute(route);
    CHECK(plan.problems.empty());
    bool rectTee = false, silencer = false;
    for (const RoutePiece& p : plan.pieces) {
        if (p.kind != PipingKind::DuctFitting) continue;
        rectTee = rectTee || (p.choice.at("fitting") == "tee" && p.choice.at("branchShape") == "rect" && p.choice.at("branchWidth") == "300" &&
                              p.choice.at("branchHeight") == "200");
        silencer = silencer || p.choice.at("fitting") == "silencer";
    }
    CHECK(rectTee);
    CHECK(silencer);
    CHECK(pipingDesignation(PipingKind::DuctFitting, {{"shape", "rect"}, {"fitting", "silencer"}}) == "Splitter silencer 400x200 - 900 mm");
    // The branch's outlet takes the 500 m³/h given, the main's end the rest.
    const DuctCheck air = routeDuctCheck(route);
    REQUIRE(air.runs.size() == 2);
    CHECK(air.runs[0].flow == Catch::Approx(3000.0));
    CHECK(air.runs[1].flow == Catch::Approx(500.0));
    for (const auto& l : air.lines) CHECK(l.find("transition") == std::string::npos);
    // Given outlets only: the route's airflow is their sum.
    route.spec["flows"] = "2:500";
    route.runs[0].points.pop_back();
    PipeRun on;
    on.points = {{6000, 3000, 0}, {9000, 3000, 0}};
    route.runs.push_back(on);
    route.spec["flows"] = "2:500, 3:1200";
    const DuctCheck given = routeDuctCheck(route);
    CHECK(given.airflow == Catch::Approx(1700.0));
    // The tee's ports: the rectangular branch's size on its third.
    const auto ports = pipingPorts(PipingKind::DuctFitting, {{"shape", "rect"}, {"width", "600"}, {"height", "300"}, {"fitting", "tee"},
                                                             {"branchShape", "rect"}, {"branchWidth", "300"}, {"branchHeight", "200"}});
    REQUIRE(ports.size() == 3);
    CHECK(ports[2].size == "300x200");
    CHECK(ports[1].point[0] == Catch::Approx(500.0));
}

TEST_CASE("the finite element analysis: friction at the shoes and shoes lifting off") {
    // Held at its start only, free at its end: heated, it slides over its shoes, and the nozzle takes
    // what their friction holds back - mu times their load.
    PipeRoute route;
    route.spec = {{"size", "DN100"}, {"supports", "shoe"}, {"temperature", "200"}, {"friction", "0.3"}};
    PipeRun run;
    run.points = {{0, 1000, 0}, {12000, 1000, 0}};
    run.start = "nozzle";
    route.runs = {run};
    const FemResult fem = routeFem(route, planRoute(route));
    REQUIRE(fem.restraints.size() > 2);
    double carried = 0.0, held = 0.0;
    for (const FemRestraint& r : fem.restraints) {
        if (r.what == "shoe") {
            carried += r.operating[1];
            CHECK(r.friction[0] < 0.0);  // against its growth along +X
        }
        if (r.what == "nozzle") held = r.operating[0] - r.weight[0];
    }
    CHECK(held == Catch::Approx(0.3 * carried).epsilon(0.1));
    // Without friction the nozzle takes nothing along it.
    route.spec["friction"] = "none";
    for (const FemRestraint& r : routeFem(route, planRoute(route)).restraints) {
        if (r.what == "nozzle") CHECK(std::abs(r.operating[0] - r.weight[0]) < 5.0);
    }

    // A riser between two nozzles grows up hot and lifts the upper leg off its shoes near it.
    PipeRoute up;
    up.spec = {{"size", "DN100"}, {"supports", "shoe"}, {"temperature", "300"}};
    PipeRun z;
    z.points = {{0, 1000, 0}, {6000, 1000, 0}, {6000, 5000, 0}, {7500, 5000, 0}};
    z.start = "nozzle";
    z.finish = "nozzle";
    up.runs = {z};
    const FemResult lifted = routeFem(up, planRoute(up));
    std::string text;
    for (const auto& l : lifted.lines) text += l + "\n";
    INFO(text);
    bool any = false;
    for (const FemRestraint& r : lifted.restraints) any = any || r.liftsOff;
    CHECK(any);
    CHECK(lifted.elements.size() == static_cast<std::size_t>(lifted.elementCount));
}

TEST_CASE("the cable schedule led over the trays: shortest way, lengths, fill") {
    PipeRoute trays;
    trays.name = "KT-1";
    trays.spec = {{"system", "tray"}, {"width", "200"}, {"height", "60"}};
    PipeRun main;
    main.points = {{0, 3000, 0}, {9000, 3000, 0}, {9000, 3000, 3000}};
    PipeRun branch;
    branch.points = {{3000, 3000, 0}, {3000, 3000, -4000}};
    branch.size = "100";
    trays.runs = {main, branch};
    const std::map<std::string, std::array<double, 3>> places = {{"MCC-1", {0, 0, 0}}, {"M-101", {9000, 0, 3000}}, {"M-102", {3000, 0, -4000}}};
    std::vector<CableEntry> cables = {{"W-101", "MCC-1", "M-101", "NYY-J 4x16", 19.0, 0.0},
                                      {"W-102", "MCC-1", "M-102", "NYY-J 4x10", 17.0, 0.0},
                                      {"W-103", "MCC-1", "X-9", "NYY-J 3x2.5", 12.0, 0.0},
                                      {"W-104", "3000 0 -2000", "M-101", "", 30.0, 1.5}};
    const CableRouting routing = routeCables({trays}, cables, places, 1.0);
    REQUIRE(routing.cables.size() == 4);
    // W-101: 9 + 3 m on the trays, 3 m down at each end, 1 m spare at each, plus 5 %.
    const RoutedCable& a = routing.cables[0];
    CHECK(a.ok);
    CHECK(a.tray == Catch::Approx(12.0));
    CHECK(a.drops == Catch::Approx(6.0));
    CHECK(a.length == Catch::Approx(21.0));  // (12 + 6 + 2) x 1.05 = 21
    CHECK(a.stretches.size() == 2);
    // W-102 turns off at the tee onto the branch.
    const RoutedCable& b = routing.cables[1];
    CHECK(b.tray == Catch::Approx(7.0));
    CHECK(routing.stretches[static_cast<std::size_t>(b.stretches.back())].run == 1);
    CHECK_FALSE(routing.cables[2].ok);
    CHECK(routing.cables[2].problem.find("X-9") != std::string::npos);
    // W-104 starts from coordinates part way along the branch: 2 m back to the tee, 6 + 3 on.
    CHECK(routing.cables[3].ok);
    CHECK(routing.cables[3].tray == Catch::Approx(2.0 + 6.0 + 3.0));
    // The first stretch carries W-101, W-102 and W-104.
    bool found = false;
    for (const StretchFill& f : routing.fills) {
        if (f.stretch != 0) continue;
        found = true;
        CHECK(f.tags.size() == 3);
        CHECK(f.fill == Catch::Approx(100.0 * 3.14159265 / 4.0 * (19.0 * 19.0 + 17.0 * 17.0 + 30.0 * 30.0) / (200.0 * 55.0)).epsilon(0.001));
        CHECK(f.mass == Catch::Approx(0.0021 * (19.0 * 19.0 + 17.0 * 17.0) + 1.5));
    }
    CHECK(found);
    CHECK_FALSE(routing.ok);  // W-103 could not be laid
    // Kept as text and read back.
    const auto again = cablesFromText(cablesToText(cables));
    REQUIRE(again.size() == 4);
    CHECK(again[3].from == "3000 0 -2000");
    CHECK(again[3].mass == Catch::Approx(1.5));
    // Too many on the branch: over 40 % of 100 x 55.
    std::vector<CableEntry> many;
    for (int i = 0; i < 12; ++i) many.push_back({"W-" + std::to_string(200 + i), "MCC-1", "M-102", "", 25.0, 0.0});
    const CableRouting full = routeCables({trays}, many, places);
    CHECK_FALSE(full.ok);
    CHECK(full.lines.back().find("run 2 leg 1") != std::string::npos);
}

TEST_CASE("a platform's way up: its stair or ladder placed to the opening in its rail") {
    const PipingChoice platform = {{"length", "4000"}, {"width", "1500"}, {"legs", "2800"}, {"access", "stair"}, {"accessSide", "front"}};
    const auto stair = accessCompanion(PipingKind::AccessPlatform, platform);
    REQUIRE(stair.has_value());
    CHECK(stair->kind == PipingKind::AccessStair);
    CHECK(stair->choice.at("height") == "2800");
    // The stair's landing edge, halfway across it, lands on the platform's front edge at its top, in
    // the middle of the opening (4000 - 900) / 2 + 450 = 2000 along it.
    double going = 0.0;
    int risers = 0;
    {
        const std::string name = pipingDesignation(PipingKind::AccessStair, stair->choice);  // "Stair 2800 x 800 - 15 x 187 / 256 - ..."
        const auto dash = name.find(" - ");
        std::sscanf(name.c_str() + dash + 3, "%d x %*f / %lf", &risers, &going);
    }
    const auto top = stair->placement.apply({going * (risers - 1), 2800.0, 400.0});
    CHECK(top[0] == Catch::Approx(2000.0).margin(1.0));
    CHECK(top[1] == Catch::Approx(0.0).margin(1.0));
    CHECK(top[2] == Catch::Approx(1500.0).margin(10.0));  // (the going as rounded in the name)
    // Its foot on the floor, out in front.
    const auto foot = stair->placement.apply({0.0, 0.0, 400.0});
    CHECK(foot[1] == Catch::Approx(-2800.0).margin(1.0));
    CHECK(foot[2] > 1500.0 + 3000.0);

    // A ladder on the right side: its rungs 200 out from it, its last rung level with the floor of
    // the platform, the middle of the opening.
    const auto ladder = accessCompanion(PipingKind::AccessPlatform, {{"length", "2000"}, {"width", "1200"}, {"legs", "4500"}, {"access", "ladder"},
                                                                     {"accessSide", "right"}});
    REQUIRE(ladder.has_value());
    CHECK(ladder->kind == PipingKind::AccessLadder);
    const auto rung = ladder->placement.apply({0.0, 4500.0, 0.0});
    CHECK(rung[0] == Catch::Approx(2200.0).margin(1.0));
    CHECK(rung[1] == Catch::Approx(0.0).margin(1.0));
    CHECK(rung[2] == Catch::Approx(600.0).margin(1.0));
    CHECK(pipingDesignation(PipingKind::AccessLadder, ladder->choice).find("with cage") != std::string::npos);
    // None without a way up, or for other parts.
    CHECK_FALSE(accessCompanion(PipingKind::AccessPlatform, {}).has_value());
    CHECK_FALSE(accessCompanion(PipingKind::AccessStair, platform).has_value());
    CHECK(pipingDesignation(PipingKind::AccessPlatform, platform).find("for a stair") != std::string::npos);
}

TEST_CASE("a stair with landings: flights of 3 m at most, straight on or turning back") {
    // 5 m: two flights and a landing between; 3 m: one.
    CHECK(pipingDesignation(PipingKind::AccessStair, {{"height", "5000"}}).find("2 flights, straight") != std::string::npos);
    CHECK(pipingDesignation(PipingKind::AccessStair, {{"height", "3000"}}).find("flights") == std::string::npos);
    CHECK(pipingDesignation(PipingKind::AccessStair, {{"height", "8000"}, {"landing", "return"}}).find("3 flights, turning back") != std::string::npos);
    const auto checks = accessChecks(PipingKind::AccessStair, {{"height", "5000"}});
    for (const auto& line : checks) CHECK(line.find("needs a landing") == std::string::npos);
    CHECK_FALSE(accessChecks(PipingKind::AccessStair, {{"height", "5000"}, {"landing", "none"}}).empty());
    bool flagged = false;
    for (const auto& line : accessChecks(PipingKind::AccessStair, {{"height", "5000"}, {"landing", "none"}})) flagged = flagged || line.find("needs a landing") != std::string::npos;
    CHECK(flagged);

    // On a platform 5 m up, turning back: its last flight still lands in the middle of the opening.
    const PipingChoice platform = {{"length", "4000"}, {"width", "2000"}, {"legs", "5000"}, {"access", "stair"}, {"accessSide", "left"}};
    const auto stair = accessCompanion(PipingKind::AccessPlatform, platform);
    REQUIRE(stair.has_value());
    // Straight on, two flights: its top (two runs and the landing along it, the middle of its width)
    // at the middle of the opening on the left edge (x = 0), at the platform's floor.
    const auto plan = pipingDesignation(PipingKind::AccessStair, stair->choice);
    CHECK(plan.find("2 flights") != std::string::npos);
    int risers = 0;
    double going = 0.0;
    std::sscanf(plan.c_str() + plan.find(" - ") + 3, "%d x %*f / %lf", &risers, &going);
    const double top = going * (risers / 2 - 1) * 2.0 + 900.0;  // two flights of 13 risers and the landing
    const auto edge = stair->placement.apply({top, 5000.0, 400.0});
    CHECK(edge[0] == Catch::Approx(0.0).margin(15.0));
    CHECK(edge[1] == Catch::Approx(0.0).margin(1.0));
    CHECK(edge[2] == Catch::Approx(1000.0).margin(1.0));
    // Turning back: the last flight comes back toward the platform beside the first.
    PipingChoice back = platform;
    back["stairLanding"] = "return";
    const auto turning = accessCompanion(PipingKind::AccessPlatform, back);
    REQUIRE(turning.has_value());
    CHECK(turning->choice.at("landing") == "return");
    // Its top: back at x = 0 of the stair, beside the first flight (800 + 200 + 400 across).
    const auto arrive = turning->placement.apply({0.0, 5000.0, 1400.0});
    CHECK(arrive[0] == Catch::Approx(0.0).margin(1.0));
    CHECK(arrive[1] == Catch::Approx(0.0).margin(1.0));
    CHECK(arrive[2] == Catch::Approx(1000.0).margin(1.0));
    // The first flight starts out on the floor, out from the platform and alongside it.
    const auto foot = turning->placement.apply({0.0, 0.0, 400.0});
    CHECK(foot[1] == Catch::Approx(-5000.0).margin(1.0));
    CHECK(foot[0] == Catch::Approx(0.0).margin(1.0));
}

TEST_CASE("the finite element analysis: wind as an occasional load, the springs' cold loads") {
    // 12 m between two nozzles, wind 26 m/s across it (along Z): each nozzle takes half of
    // q_p c_f D L, q_p = 1/2 x 1.25 x 26^2 x 2.0 Pa.
    PipeRoute route;
    route.spec = {{"size", "DN100"}, {"supports", "none"}, {"wind", "26"}, {"windFrom", "z"}};
    PipeRun run;
    run.points = {{0, 1000, 0}, {12000, 1000, 0}};
    run.start = "nozzle";
    run.finish = "nozzle";
    route.runs = {run};
    const FemResult fem = routeFem(route, planRoute(route));
    REQUIRE(fem.restraints.size() == 2);
    const double q = 0.5 * 1.25 * 26.0 * 26.0 * 2.0 * 1e-6 * 1.2 * 114.3;  // N/mm
    CHECK(std::abs(fem.restraints[0].wind[2]) == Catch::Approx(q * 12000.0 / 2.0).epsilon(0.02));
    CHECK(fem.occasionalRatio > fem.sustainedRatio * 1.0 / 1.15);
    bool line = false;
    for (const auto& l : fem.lines) line = line || l.rfind("Occasional (weight, pressure and wind 26 m/s)", 0) == 0;
    CHECK(line);
    for (const FemNode& n : fem.nodes) {
        CHECK(n.occasional >= n.sustained - 1e-9);
        CHECK(n.occasionalAllowed == Catch::Approx(1.15 * n.sustainedAllowed));
    }
    // Without wind none of it.
    route.spec.erase("wind");
    const FemResult calm = routeFem(route, planRoute(route));
    CHECK(calm.occasionalRatio == 0.0);
    CHECK(calm.restraints[0].wind[2] == 0.0);
}

TEST_CASE("the finite element analysis lists the springs' hot and cold loads") {
    PipeRoute route;
    // A riser from a nozzle, the line on above it hung on springs as it rises.
    route.spec = {{"size", "DN100"}, {"supports", "clamp"}, {"temperature", "250"}, {"springs", "auto"}};
    PipeRun run;
    run.points = {{0, 1000, 0}, {0, 6000, 0}, {8000, 6000, 0}};
    run.start = "nozzle";
    route.runs = {run};
    const FemResult fem = routeFem(route, planRoute(route));
    std::string text;
    for (const auto& l : fem.lines) text += l + "\n";
    INFO(text);
    int springs = 0;
    for (const FemRestraint& r : fem.restraints) {
        if (r.what.find("spring") == std::string::npos) continue;
        ++springs;
        // Cold = hot + rate x the movement up: a spring the line rises from carries more cold.
        if (r.movement > 0.1) CHECK(r.coldLoad > r.weight[1]);
        if (r.movement < -0.1) CHECK(r.coldLoad < r.weight[1]);
    }
    CHECK(springs >= 2);
    CHECK(text.find(" spring: hot ") != std::string::npos);
}

TEST_CASE("the plant's P&ID joins its lines at the equipment, its instruments on the vessels") {
    CHECK(equipmentKind("MIX 1 mixing vessel") == "mixer");
    CHECK(equipmentKind("Reactor R-1") == "mixer");
    // A tank, a pump under it, a line on to a mixing vessel: one sheet, the lines where they stand.
    PipeRoute suction;
    suction.name = "S-101";
    suction.spec = {{"size", "DN65"}, {"service", "Glycerol"}};
    PipeRun s;
    s.points = {{1500, 250, 0}, {2900, 250, 0}};
    suction.runs = {s};
    PipeRoute delivery;
    delivery.name = "D-101";
    delivery.spec = {{"size", "DN50"}, {"service", "Glycerol"}};
    PipeRun d;
    d.points = {{3000, 400, 0}, {3000, 4000, 0}, {12000, 4000, 0}, {12000, 3000, 0}};
    delivery.runs = {d};
    PipeRoute water;
    water.name = "CW-1";
    water.spec = {{"size", "DN25"}, {"service", "COLD WATER"}};
    PipeRun w;
    w.points = {{9000, 1000, 0}, {11200, 1000, 0}};
    w.start = "flange";
    water.runs = {w};
    std::vector<PidEquipment> equipment = {{"T-101 Tank 30 m3", "vessel", "S-101", 0, true}, {"P-101 Pump 5.5 kW", "pump", "S-101", 0, false},
                                           {"P-101 Pump 5.5 kW", "pump", "D-101", 0, true}, {"MIX-1 mixing vessel", "mixer", "D-101", 0, false},
                                           {"MIX-1 mixing vessel", "mixer", "CW-1", 0, false}};
    const auto box = [&](const std::string& name, std::array<double, 3> low, std::array<double, 3> high) {
        for (auto& e : equipment) {
            if (e.name == name) e.low = low, e.high = high;
        }
    };
    box("T-101 Tank 30 m3", {0, 0, -1500}, {3000, 6000, 1500});
    box("P-101 Pump 5.5 kW", {2800, 0, -200}, {3300, 450, 200});
    box("MIX-1 mixing vessel", {11200, 0, -800}, {12800, 3000, 800});
    PidEdits edits;
    edits.instruments = {{"LT-101", "", 0, 0.5, "field", false, "T-101 Tank 30 m3"}, {"WT-201", "", 0, 0.5, "field", false, "MIX-1 mixing vessel"},
                         {"FT-111", "D-101", 0, 0.3, "field", true}};
    edits.valves = {{"XV-101", "S-101", 0, 0.4, "FC", true}, {"TV-201", "CW-1", 0, 0.5, "FO"}};
    edits.links = {{"WT-201", "TV-201", "electric"}};
    // The tank coned, insulated, with a spray ball, a manhole and a light; the mixer with three agitators on load cells.
    edits.styles = {{"T-101 Tank 30 m3", "cone", "cone", true, true, true, false, 0, true, false},
                    {"MIX-1 mixing vessel", "dished", "flat", false, false, false, true, 3, false, true}};
    CHECK(pidStyleOf(edits, "MIX-2", "mixer").jacket);
    CHECK(pidStyleOf(edits, "MIX-2", "mixer").agitators == 1);
    CHECK(pidStyleOf(edits, "MIX-1 mixing vessel", "mixer").agitators == 3);
    // The new fields are kept as text too.
    const PidEdits again = pidEditsFromText(pidEditsText(edits));
    CHECK(pidEditsText(again) == pidEditsText(edits));
    CHECK(again.instruments[0].equipment == "T-101 Tank 30 m3");
    CHECK(again.valves[0].onoff);
    REQUIRE(again.styles.size() == 2);
    CHECK(again.styles[0].bottom == "cone");
    CHECK(again.styles[0].insulated);
    CHECK(again.styles[1].agitators == 3);
    CHECK(again.styles[1].loadCells);
    // The title block, kept and put on every sheet.
    edits.titleBlock = {{"company", "Farmol"}, {"drawnBy", "P. K."}};
    CHECK(pidEditsFromText(pidEditsText(edits)).titleBlock.at("company") == "Farmol");
    CHECK_FALSE(again.valves[1].onoff);

    // Unloading from a road tanker, its line dashed.
    PipeRoute unloading;
    unloading.name = "U-101";
    unloading.spec = {{"size", "DN80"}, {"service", "Tanker unloading"}, {"pidLine", "dashed"}};
    PipeRun u;
    u.points = {{-3000, 6500, 0}, {0, 6500, 0}, {0, 6000, 0}};
    u.start = "flange";
    unloading.runs = {u};
    equipment.push_back({"T-101 Tank 30 m3", "vessel", "U-101", 0, false});
    equipment.back().low = {0, 0, -1500};
    equipment.back().high = {3000, 6000, 1500};

    const Document pid = plantPid({suction, delivery, water, unloading}, "Plant", equipment, edits);
    REQUIRE(pid.drawing().sheets.size() == 2);  // the plant, its line list
    for (const auto& sheet : pid.drawing().sheets) CHECK(sheet.titleBlock.fields.at("company") == "Farmol");
    const auto& drawn = *pid.drawing().sheets.front().annotations.front().underlay;
    std::vector<std::string> texts;
    for (const auto& t : drawn.texts) texts.push_back(t.text);
    const auto has = [&](const std::string& t) { return std::find(texts.begin(), texts.end(), t) != texts.end(); };
    // Each piece once, by its tag over the rest of its name.
    CHECK(std::count(texts.begin(), texts.end(), "P-101") == 1);
    CHECK(has("T-101"));
    CHECK(has("MIX-1"));
    // The mixer's three motors and the pump's; the tanker drawn with its name under it.
    CHECK(std::count(texts.begin(), texts.end(), "M") == 4);
    bool dashed = false;
    for (const auto& p : drawn.paths) dashed = dashed || (p.layer == "PIPE" && p.line == 2 && p.points.size() >= 2 && std::fabs(p.width - 0.35) < 1e-9);
    CHECK(dashed);
    for (const char* t : {"LT", "WT", "FT", "XV-101", "TV-201", "from COLD WATER", "from Tanker unloading"}) {
        INFO(t);
        CHECK(has(t));
    }
    // The lines found between the symbols square: every stretch across or up, none through a vessel.
    int lines = 0;
    for (const auto& p : drawn.paths) {
        if (p.layer != "PIPE" || p.closed || p.points.size() < 2 || std::fabs(p.width - 0.35) > 1e-9) continue;
        ++lines;
        for (std::size_t i = 0; i + 1 < p.points.size(); ++i) {
            const double dx = std::fabs(p.points[i + 1].x - p.points[i].x), dy = std::fabs(p.points[i + 1].y - p.points[i].y);
            if (dx > 0.05 && dy > 0.05) CHECK(std::min(dx, dy) < 1.4);  // a hop over another line, else square
        }
    }
    CHECK(lines >= 3);
    // Lines by themselves still draw.
    CHECK(routesPid({suction, delivery, water, unloading}, "Lines", equipment, edits).drawing().sheets.size() >= 2);
}

TEST_CASE("an electrical panel is laid out: ducts, rails, devices in order, terminals from the bottom") {
    std::string error;
    for (const char* kind : {"panel_enclosure", "panel_rail", "panel_duct", "panel_device"}) CHECK(findPipingKind(kind) != nullptr);
    CHECK(pipingDesignation(PipingKind::PanelEnclosure, {{"mounting", "floor"}}) == "Floor-standing enclosure 800x2000x500 IP55 (EN 62208) with mounting plate");
    CHECK(pipingDesignation(PipingKind::PanelDevice, {{"device", "mcb_3p"}}) == "Circuit breaker 3P (3 TE)");
    CHECK(pipingDesignation(PipingKind::PanelDevice, {{"device", "inovaea"}, {"product", "inoNODE"}, {"modules", "2"}}) == "inoNODE module (2 TE)");
    CHECK(panelDeviceWidth({{"device", "terminal"}}) == Catch::Approx(5.2));
    CHECK(panelDeviceWidth({{"device", "plc"}, {"modules", "6"}}) == Catch::Approx(105.0));
    // The sizes offered follow the mounting.
    const auto floor = pipingFields(PipingKind::PanelEnclosure, {{"mounting", "floor"}, {"height", "800"}});
    for (const auto& f : floor) {
        if (f.id == "height") CHECK(f.value == "2000");
    }

    PanelSpec panel;
    panel.name = "=RM1";
    panel.enclosure = {{"mounting", "wall"}, {"width", "600"}, {"height", "800"}, {"depth", "250"}};
    panel.devices = {{"-Q1", {{"device", "switch_3p"}}, 1}, {"-F1", {{"device", "mcb_1p"}}, 12}, {"-K1", {{"device", "contactor"}}, 2},
                     {"-X1:1", {{"device", "terminal"}}, 20}, {"-A1", {{"device", "inovaea"}, {"product", "inoCORE"}, {"modules", "4"}}, 1}};
    const PanelPlan plan = planPanel(panel);
    REQUIRE(plan.plan.problems.empty());
    CHECK(plan.rails >= 3);
    REQUIRE(plan.places.size() == 1 + 12 + 2 + 20 + 1);
    // The tags go on with a count; the devices one after another from the top rail.
    CHECK(plan.places[1].tag == "-F1");
    CHECK(plan.places[12].tag == "-F12");
    CHECK(plan.places[0].rail == 1);
    CHECK(plan.places[0].x == Catch::Approx(0.0));
    CHECK(plan.places[1].x == Catch::Approx(52.5));
    // The terminals on the bottom rail, the rest of each rail kept free.
    for (const auto& p : plan.places) {
        if (p.device == "terminal") CHECK(p.rail == plan.rails);
    }
    for (const double used : plan.railUsed) CHECK(used <= plan.railLength + 1e-6);
    CHECK(plan.railUsed.front() <= plan.railLength * 0.8 + 1e-6);
    // An enclosure, two side ducts, a duct above each rail and one under the last, the rails, the devices.
    int ducts = 0, rails = 0, enclosures = 0;
    for (const auto& piece : plan.plan.pieces) {
        ducts += piece.kind == PipingKind::WireDuct;
        rails += piece.kind == PipingKind::DinRail;
        enclosures += piece.kind == PipingKind::PanelEnclosure;
    }
    CHECK(enclosures == 1);
    CHECK(rails == plan.rails);
    CHECK(ducts == 2 + plan.rails + 1);
    // Kept as text; its devices for plan32.
    const auto again = panelFromText(panelText(panel));
    REQUIRE(again.has_value());
    CHECK(panelText(*again) == panelText(panel));
    const std::string json = panelPlan32(panel, plan);
    CHECK(json.find("\"format\": \"plan32-panel\"") != std::string::npos);
    CHECK(json.find("\"tag\": \"-X1:20\"") != std::string::npos);
    CHECK(json.find("inoCORE module (4 TE)") != std::string::npos);
    // Wired: through the ducts, numbered, cut to length, the ducts' fill counted; drawn with its lists.
    panel.wires = {{"-F1:1", "-F2:1", "2.5", "BK"}, {"-F1:2", "-X1:5", "1.5", "BK"}, {"-K1:A1", "-X1:6:2", "0.75", "RD"}, {"-Q1:2", "-Z9:1"}};
    const PanelPlan wired = planPanel(panel);
    REQUIRE(wired.wires.size() == 3);
    CHECK(wired.plan.problems.size() == 1);  // no -Z9
    CHECK(wired.wires[0].number == 1);
    CHECK(wired.wires[0].ducts.size() == 1);  // both at the top of rail 1: the duct over it
    CHECK(wired.wires[1].ducts.size() == 3);  // down a side duct to the terminals' rail
    CHECK(wired.wires[1].length > 200.0);
    CHECK(wireOutside("1.5") == Catch::Approx(3.0));
    double fill = 0.0;
    for (const auto& d : wired.ducts) fill += d.fill;
    CHECK(fill > 0.0);
    CHECK(panelFromText(panelText(panel))->wires.size() == 4);
    CHECK(panelPlan32(panel, wired).find("\"wires\": [") != std::string::npos);
    const Document drawn = panelDrawing(panel, wired, "RM1");
    REQUIRE(drawn.drawing().sheets.size() == 3);  // the front, the wire list, the terminal strips
    CHECK(drawn.drawing().sheets[0].scaleDenominator == Catch::Approx(5.0));
    // Too many devices for it.
    panel.devices.push_back({"-F100", {{"device", "mcb_4p"}}, 60});
    CHECK_FALSE(planPanel(panel).plan.problems.empty());
    // Each part made.
    for (const auto& [kind, choice] : std::vector<std::pair<PipingKind, PipingChoice>>{{PipingKind::PanelEnclosure, {{"door", "closed"}}},
                                                                                       {PipingKind::PanelEnclosure, {{"mounting", "floor"}}},
                                                                                       {PipingKind::DinRail, {{"length", "300"}}},
                                                                                       {PipingKind::WireDuct, {}},
                                                                                       {PipingKind::PanelDevice, {{"device", "contactor"}}},
                                                                                       {PipingKind::PanelDevice, {{"device", "terminal_pe"}}}}) {
        CHECK(pipingPart(kind, choice, &error).has_value());
    }
}

TEST_CASE("hydraulics: EN 10305-4 tube with 24 degree cone fittings, hoses, oil in the lines") {
    std::string error;
    CHECK(findPipeSize("en10305-4", "12").has_value());
    CHECK(pipeWalls("en10305-4", "12").size() == 3);
    CHECK(pipingDesignation(PipingKind::ConeFitting, {{"standard", "iso8434-1-l"}, {"type", "elbow90"}, {"size", "12"}}) ==
          "24° cone Elbow 90° ISO 8434-1 W 12L - steel, Zn-Ni");
    const auto fitting = pipingPart(PipingKind::ConeFitting, {{"standard", "iso8434-1-s"}, {"type", "tee"}, {"size", "16"}}, &error);
    REQUIRE(fitting.has_value());
    CHECK(fitting->properties().at("Thread") == "M24x1.5");
    CHECK(fitting->properties().at("Nominal pressure") == "315 - 800 bar by size (S series)");
    // A hose: its DN, its pressure, its ends.
    CHECK(pipingDesignation(PipingKind::Hose, {{"type", "2sn"}, {"size", "DN12"}, {"length", "1500"}}) ==
          "Hydraulic hose EN 853 2SN DN12 - L = 1500, 2 x DKOL 16S - 275 bar");
    const auto hose = pipingPart(PipingKind::Hose, {{"type", "1sn"}, {"size", "DN10"}}, &error);
    REQUIRE(hose.has_value());
    CHECK(hose->properties().at("Working pressure") == "180 bar");
    CHECK(pipingPorts(PipingKind::Hose, {{"length", "800"}}).size() == 2);
    // A route of tube: elbows at its bends, tubes cut to the cones' stops.
    PipeRoute route;
    route.name = "P-1";
    route.spec = {{"system", "hyd-l"}, {"size", "15"}, {"supports", "none"}};
    PipeRun run;
    run.points = {{0, 0, 0}, {1000, 0, 0}, {1000, 0, 600}};
    route.runs = {run};
    const RoutePlan plan = planRoute(route);
    INFO((plan.problems.empty() ? std::string() : plan.problems.front()));
    REQUIRE(plan.problems.empty());
    int elbows = 0, tubes = 0;
    for (const auto& p : plan.pieces) {
        elbows += p.kind == PipingKind::ConeFitting;
        tubes += p.kind == PipingKind::Pipe;
    }
    CHECK(elbows == 1);
    CHECK(tubes == 2);
    // Or bent: one tube round its bends (any angle), cut to its developed length, with the bender's table.
    PipeRoute bentRoute = route;
    bentRoute.spec["bends"] = "bent3d";
    bentRoute.runs[0].points = {{0, 0, 0}, {800, 0, 0}, {800, 0, 500}, {1100, 300, 500}};
    const RoutePlan bentPlan = planRoute(bentRoute);
    INFO((bentPlan.problems.empty() ? std::string() : bentPlan.problems.front()));
    REQUIRE(bentPlan.problems.empty());
    int bentTubes = 0;
    for (const auto& p : bentPlan.pieces) {
        bentTubes += p.kind == PipingKind::BentPipe;
        CHECK(p.kind != PipingKind::ConeFitting);
    }
    CHECK(bentTubes == 1);
    const auto bends = routeBends(bentPlan);
    REQUIRE(bends.size() == 1);
    CHECK(bends[0].table.steps.size() == 3);  // two bends and the last straight
    CHECK(bends[0].table.developed < 800.0 + 500.0 + std::sqrt(2.0) * 300.0);
    // Only the sizes the series makes are offered: 16 is S, not L.
    for (const auto& f : routeFields({{"system", "hyd-l"}})) {
        if (f.id != "size") continue;
        CHECK(std::find(f.options.begin(), f.options.end(), "15") != f.options.end());
        CHECK(std::find(f.options.begin(), f.options.end(), "16") == f.options.end());
    }
    // Oil: thinner warm; a pressure line's usual velocity 5 m/s, a suction line's 1.2.
    CHECK(fluidState("oil", 40.0, 1.0).viscosity / fluidState("oil", 40.0, 1.0).density * 1e6 == Catch::Approx(46.0).epsilon(0.01));
    CHECK(fluidState("oil", 100.0, 1.0).viscosity / fluidState("oil", 100.0, 1.0).density * 1e6 == Catch::Approx(6.8).epsilon(0.01));
    FlowInput in;
    in.fluid = "oil-suction";
    in.temperature = 40.0;
    in.volumeFlow = 60.0 * 60.0 / 1000.0;  // 60 l/min
    in.inside = 16.0;
    in.length = 1.0;
    const FlowResult r = pipeFlow(in);
    CHECK(r.regime == "laminar");
    CHECK(r.velocityLimit == Catch::Approx(1.2));
    CHECK(r.velocity > 4.0);
    CHECK_FALSE(r.notes.empty());
}

TEST_CASE("a hydraulic power unit and its ISO 1219 circuit diagram") {
    std::string error;
    const PipingChoice unit = {{"tank", "100"}, {"motor", "4"}, {"pump", "11"}, {"pressure", "160"}, {"stations", "3"}, {"centre", "tandem"}};
    CHECK(pipingDesignation(PipingKind::PowerUnit, unit) == "Hydraulic power unit 100 l, 4 kW, 11 cm3, 160 bar, 3 x NG6");
    const auto part = pipingPart(PipingKind::PowerUnit, unit, &error);
    REQUIRE(part.has_value());
    CHECK(part->properties().at("Flow") == "15.2 l/min at 1450 rpm");
    CHECK(part->properties().count("Power unit") == 1);
    const auto ports = pipingPorts(PipingKind::PowerUnit, unit);
    REQUIRE(ports.size() == 8);  // P, T, A1, B1 ... A3, B3
    CHECK(ports[0].name == "P");
    CHECK(ports[7].name == "B3");
    CHECK(ports[2].size == "12");
    const Document drawing = hydraulicSchematic(unit, {{"Lift", "cylinder", "H1A", "H1B"}, {"Winch", "motor"}}, "Press");
    REQUIRE(drawing.drawing().sheets.size() == 1);
    const Sheet& sheet = drawing.drawing().sheets.front();
    CHECK(sheet.titleBlock.fields.at("number") == "HYD-1");
    std::set<std::string> texts;
    for (const auto& a : sheet.annotations) {
        if (a.underlay) {
            for (const auto& t : a.underlay->texts) texts.insert(t.text);
        }
    }
    for (const std::string& want : {"Y1a", "Y3b", "-V3", "Lift", "Winch", "Consumer 3", "H1A", "-M1", "-P1", "-Z1"}) {
        INFO(want);
        CHECK(texts.count(want) == 1);
    }
}

TEST_CASE("the layout drawing: a plan and an elevation on a grid, at a usual scale") {
    PipeRoute line;
    line.name = "L-1";
    line.spec = {{"size", "DN100"}, {"supports", "none"}};
    PipeRun run;
    run.points = {{0, 3000, 0}, {9000, 3000, 0}, {9000, 3000, 4000}, {9000, 0, 4000}};
    line.runs = {run};
    std::vector<LayoutItem> items = {{"T-1 Tank", "vessel", {-1500, 0, -1500}, {1500, 6000, 1500}}, {"PR-1", "rack", {2000, 0, -500}, {8000, 3500, 500}}};
    const Document d = layoutDrawing({line}, items, "Plant", 3000.0);
    REQUIRE(d.drawing().sheets.size() == 2);
    const auto& plan = d.drawing().sheets[0];
    CHECK(plan.name == "Plan");
    CHECK(plan.scaleDenominator == Catch::Approx(50.0));
    const auto& drawn = *plan.annotations.front().underlay;
    std::vector<std::string> texts;
    for (const auto& t : drawn.texts) texts.push_back(t.text);
    const auto has = [&](const std::string& t) { return std::find(texts.begin(), texts.end(), t) != texts.end(); };
    // The grid numbered across and lettered up, its bays dimensioned; the tank and rack tagged; the line labelled with its level.
    CHECK(has("1"));
    CHECK(has("A"));
    CHECK(has("3000"));
    CHECK(has("T-1"));
    CHECK(has("PR-1"));
    CHECK(has("L-1 DN100 EL+3.000"));
    // The line as wide as the pipe (114.3 at 1:50).
    bool wide = false;
    for (const auto& p : drawn.paths) wide = wide || (p.layer == "PIPE" && std::fabs(p.width - 2.286) < 1e-6);
    CHECK(wide);
    const auto& elevation = d.drawing().sheets[1];
    std::vector<std::string> side;
    for (const auto& t : elevation.annotations.front().underlay->texts) side.push_back(t.text);
    CHECK(std::find(side.begin(), side.end(), "±0.000") != side.end());
}

TEST_CASE("linear motion: profile rails, carriages, ball screws, their checks and a whole axis") {
    std::string error;
    for (const char* kind : {"linear_rail", "linear_carriage", "linear_screw", "linear_nut", "linear_support", "linear_plate"}) {
        CHECK(findPipingKind(kind) != nullptr);
    }
    // A rail's holes at their pitch, the rest of its length shared out at its ends.
    CHECK(pipingDesignation(PipingKind::LinearRail, {{"size", "20"}, {"length", "1000"}}) == "Profile rail 20, L = 1000 (holes 60, E = 20)");
    CHECK(pipingDesignation(PipingKind::BallScrew, {{"diameter", "16"}, {"lead", "5"}, {"length", "700"}}) ==
          "Ball screw 16 x 5 (1605), L = 700, ends for fixed and floating supports");
    CHECK(pipingDesignation(PipingKind::ScrewSupport, {{"type", "floating"}, {"size", "12"}}) ==
          "Screw support, floating (BF12), deep groove bearing");
    for (const auto& [kind, choice] : std::vector<std::pair<PipingKind, PipingChoice>>{
             {PipingKind::LinearRail, {{"size", "25"}, {"length", "300"}}},
             {PipingKind::LinearCarriage, {{"size", "30"}, {"type", "narrow"}, {"length", "long"}}},
             {PipingKind::LinearCarriage, {{"size", "15"}}},
             {PipingKind::BallScrew, {{"diameter", "20"}, {"lead", "10"}, {"length", "500"}}},
             {PipingKind::BallNut, {{"diameter", "32"}, {"lead", "10"}}},
             {PipingKind::ScrewSupport, {{"type", "fixed"}, {"size", "20"}}},
             {PipingKind::LinearPlate, {{"bore", "30"}, {"boreHeight", "20"}, {"length", "20"}, {"width", "60"}, {"thickness", "50"}}}}) {
        INFO(pipingDesignation(kind, choice));
        const auto part = pipingPart(kind, choice, &error);
        REQUIRE(part.has_value());
        CHECK(part->properties().count("Linear") == 1);
    }
    // Four carriages under a load in the middle share it evenly; off the middle the near ones take more.
    LinearGuideInput guide;
    guide.size = 20;
    guide.load = 4000.0;
    guide.railSpacing = 200.0;
    guide.carriageSpacing = 150.0;
    auto even = linearGuideCheck(guide);
    REQUIRE(even.loads.size() == 4);
    for (const double l : even.loads) CHECK(l == Catch::Approx(1000.0));
    // L = (C / (fw P))^3 x 50 km: 17.75 kN, 1.2 x 1 kN.
    CHECK(even.life == Catch::Approx(std::pow(17750.0 / 1200.0, 3.0) * 50.0).epsilon(1e-6));
    CHECK(even.staticSafety == Catch::Approx(27.76));
    guide.atAcross = 50.0;
    const auto off = linearGuideCheck(guide);
    CHECK(off.maxLoad == Catch::Approx(1000.0 + 4000.0 * 50.0 * 100.0 / (4 * 100.0 * 100.0)));
    // A ball screw: 0.25 m/s on a 5 mm lead is 3000 min^-1; its torque Fa P / (2 pi eta).
    BallScrewInput screw;
    screw.diameter = 16.0;
    screw.lead = 5.0;
    screw.axialLoad = 1000.0;
    screw.speed = 0.25;
    screw.span = 600.0;
    const auto s = ballScrewCheck(screw);
    CHECK(s.rpm == Catch::Approx(3000.0));
    CHECK(s.torque == Catch::Approx(1000.0 * 0.005 / (2.0 * 3.14159265358979 * 0.9)).epsilon(1e-6));
    CHECK(s.life == Catch::Approx(std::pow(9300.0 / 1200.0, 3.0) * 1.0e6).epsilon(1e-6));
    CHECK(s.criticalSpeed > s.allowedSpeed);
    // A long span spins too fast.
    screw.span = 2000.0;
    CHECK_FALSE(ballScrewCheck(screw).warnings.empty());
    // A whole axis: rails, carriages, table, screw in its supports, nut on its bracket; kept as text.
    LinearAxisSpec axis;
    axis.name = "X";
    axis.size = 20;
    axis.stroke = 500.0;
    axis.load = 800.0;
    const auto plan = planLinearAxis(axis);
    REQUIRE(plan.plan.problems.empty());
    std::map<PipingKind, int> kinds;
    for (const auto& p : plan.plan.pieces) ++kinds[p.kind];
    CHECK(kinds[PipingKind::LinearRail] == 2);
    CHECK(kinds[PipingKind::LinearCarriage] == 4);
    CHECK(kinds[PipingKind::BallScrew] == 1);
    CHECK(kinds[PipingKind::BallNut] == 1);
    CHECK(kinds[PipingKind::ScrewSupport] == 2);
    CHECK(plan.moving.size() == 4 + 1 + 1 + 1);  // carriages, table, nut, bracket
    CHECK(plan.railLength >= axis.stroke);
    CHECK(plan.screwLength > axis.stroke);
    CHECK(plan.guide.loads.size() == 4);
    const auto again = linearAxisFromText(linearAxisText(axis));
    REQUIRE(again.has_value());
    CHECK(linearAxisText(*again) == linearAxisText(axis));
}

TEST_CASE("motion: a drive train's steady state, branches, checks, its text and schematic") {
    using namespace ctrl3d::core::motion;
    // Motor 4 kW at 1450, a planetary gearbox i = 10, eta 0.97, a load of 200 Nm.
    Model m;
    m.name = "Drive";
    Element motor;
    motor.tag = "-M1";
    motor.params = {{"P", 4.0}, {"nN", 1450.0}, {"n", 1450.0}};
    Element gear;
    gear.tag = "-G1";
    gear.type = ElementType::Gearbox;
    gear.kind = "planetary";
    gear.from = "-M1";
    gear.params = {{"i", 10.0}, {"eta", 0.97}, {"T2N", 150.0}};
    Element load;
    load.tag = "-R1";
    load.type = ElementType::RotaryLoad;
    load.from = "-G1";
    load.params = {{"M", 200.0}};
    m.elements = {motor, gear, load};
    Result r = solve(m);
    REQUIRE(r.problems.empty());
    CHECK(r.of("-G1")->out.speed == Catch::Approx(145.0));
    CHECK(r.of("-G1")->in.load == Catch::Approx(200.0 / 10.0 / 0.97));
    CHECK(r.of("-G1")->loss == Catch::Approx(r.of("-G1")->in.power - r.of("-G1")->out.power));
    CHECK(r.of("-M1")->use == Catch::Approx(200.0 / 9.7 / (9550.0 * 4.0 / 1450.0)));
    // Its T2N is 150 Nm: over it.
    REQUIRE(r.warnings.size() == 1);
    CHECK(r.warnings.front().rfind("-G1: output torque", 0) == 0);
    // A ball screw lead 10 at 3000 min^-1: 0.5 m/s; a carriage of 80 kg with friction 0.01 and 300 N.
    Model axis;
    axis.name = "X";
    Element servo = motor;
    servo.tag = "-M2";
    servo.kind = "servo";
    servo.params = {{"P", 0.75}, {"nN", 3000.0}, {"n", 3000.0}};
    Element screw;
    screw.tag = "-W1";
    screw.type = ElementType::Screw;
    screw.from = "-M2";
    screw.params = {{"lead", 10.0}, {"eta", 0.9}};
    Element carriage;
    carriage.tag = "-R2";
    carriage.type = ElementType::LinearLoad;
    carriage.from = "-W1";
    carriage.params = {{"m", 80.0}, {"F", 300.0}, {"mu", 0.01}};
    axis.elements = {servo, screw, carriage};
    r = solve(axis);
    REQUIRE(r.problems.empty());
    CHECK(r.of("-W1")->out.speed == Catch::Approx(0.5));
    const double force = 300.0 + 80.0 * 9.81 * 0.01;
    CHECK(r.of("-W1")->out.load == Catch::Approx(force));
    CHECK(r.of("-W1")->in.load == Catch::Approx(force * 0.01 / (2.0 * 3.14159265358979) / 0.9));
    // A winder: M = T D / 2, v = pi D n.
    Model web;
    web.name = "Web";
    Element winder;
    winder.tag = "-W2";
    winder.type = ElementType::Winder;
    winder.kind = "winding";
    winder.from = "-M1";
    winder.params = {{"D", 500.0}, {"T", 120.0}};
    web.elements = {motor, winder};
    r = solve(web);
    CHECK(r.of("-W2")->in.load == Catch::Approx(30.0));
    CHECK(r.of("-W2")->out.speed == Catch::Approx(3.14159265358979 * 0.5 * 1450.0 / 60.0));
    // Unwinding brakes: the motor generates.
    web.elements[1].kind = "unwinding";
    CHECK(solve(web).of("-M1")->out.load < 0.0);
    // A branch: two loads off one gearbox add up at it.
    Element load2 = load;
    load2.tag = "-R3";
    load2.params = {{"M", 50.0}};
    m.elements.push_back(load2);
    r = solve(m);
    CHECK(r.of("-G1")->out.load == Catch::Approx(250.0));
    // Faults: a screw driving a shaft, no driver.
    Model wrong = axis;
    wrong.elements[2].type = ElementType::RotaryLoad;
    CHECK_FALSE(solve(wrong).problems.empty());
    wrong = axis;
    wrong.elements[1].from = "-X9";
    CHECK_FALSE(solve(wrong).problems.empty());
    // Kept as text, the next tag, the schematic with its tags and values.
    const auto again = modelFromText(modelText(m));
    REQUIRE(again.has_value());
    CHECK(modelText(*again) == modelText(m));
    CHECK(nextTag(m, ElementType::Gearbox) == "-G2");
    const Document drawing = schematic(m, solve(m), "Drive");
    REQUIRE(drawing.drawing().sheets.size() == 1);
    std::set<std::string> texts;
    for (const auto& a : drawing.drawing().sheets.front().annotations) {
        if (a.underlay) {
            for (const auto& t : a.underlay->texts) texts.insert(t.text);
        }
    }
    for (const std::string& want : {"-M1", "-G1", "-R1", "-R3", "M", "i = 10,0", "145 min-1, 250 Nm"}) {
        INFO(want);
        CHECK(texts.count(want) == 1);
    }
}

TEST_CASE("drives in the Toolbox: motors, coupling, gearbox, with what they are to the motion model") {
    std::string error;
    for (const auto& [kind, choice] : std::vector<std::pair<PipingKind, PipingChoice>>{
             {PipingKind::DriveMotor, {{"power", "4"}}},
             {PipingKind::DriveMotor, {{"power", "0.75"}, {"mounting", "flange"}}},
             {PipingKind::ServoMotor, {{"power", "1.5"}, {"brake", "yes"}}},
             {PipingKind::JawCoupling, {{"size", "28"}, {"bore1", "24"}, {"bore2", "28"}}},
             {PipingKind::PlanetaryGearbox, {{"size", "120"}, {"ratio", "25"}}}}) {
        INFO(pipingDesignation(kind, choice));
        const auto part = pipingPart(kind, choice, &error);
        REQUIRE(part.has_value());
        CHECK(part->properties().count("Motion") == 1);
    }
    CHECK(pipingDesignation(PipingKind::DriveMotor, {{"power", "4"}}) == "Three-phase motor 4 kW, 4 pole, IEC 112, B3");
    CHECK(pipingDesignation(PipingKind::PlanetaryGearbox, {{"size", "120"}, {"ratio", "25"}}) == "Planetary gearbox 120, i = 25, 2 stages");
    CHECK(pipingPart(PipingKind::PlanetaryGearbox, {{"ratio", "7"}}, &error)->properties().at("Motion").rfind("gearbox|planetary|i=7|eta=0.97", 0) == 0);
    // The linear axis turned to stand up: its rails along Y.
    LinearAxisSpec axis;
    axis.name = "Z";
    axis.direction = "y";
    const auto plan = planLinearAxis(axis);
    REQUIRE(plan.plan.problems.empty());
    for (const auto& p : plan.plan.pieces) {
        if (p.kind == PipingKind::LinearRail) CHECK(p.placement.apply({100.0, 0.0, 0.0})[1] > p.placement.apply({0.0, 0.0, 0.0})[1] + 99.0);
    }
    CHECK(linearAxisFromText(linearAxisText(axis))->direction == "y");
}
