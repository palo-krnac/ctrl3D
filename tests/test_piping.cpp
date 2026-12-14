#include <algorithm>
#include <cmath>
#include <string>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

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
