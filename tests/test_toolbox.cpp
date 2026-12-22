#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>

#include "ctrl3d/core/Toolbox.h"
#include "ctrl3d/geom/Model.h"

using namespace ctrl3d::core;
using Catch::Approx;

TEST_CASE("Toolbox parts are named by the chosen standard", "[toolbox]") {
    CHECK(toolboxDesignation(Standard::Iso, ToolboxKind::SocketCapScrew, "M8", 30) == "ISO 4762 - M8 x 30");
    CHECK(toolboxDesignation(Standard::Din, ToolboxKind::SocketCapScrew, "M8", 30) == "DIN 912 - M8 x 30");
    CHECK(toolboxDesignation(Standard::Din, ToolboxKind::HexNut, "M10", 0) == "DIN 934 - M10");
    CHECK(toolboxDesignation(Standard::Iso, ToolboxKind::BallBearing, "6204", 0) == "ISO 15 - 6204");
    CHECK(findToolboxKind("hex_bolt")->kind == ToolboxKind::HexBolt);
    CHECK(findToolboxKind("spanner") == nullptr);
    CHECK(coarsePitch(8.0) == Approx(1.25));
    CHECK(coarsePitch(7.0) == 0.0);

    const auto lengths = toolboxLengths(ToolboxKind::SocketCapScrew, "M8");
    CHECK(lengths.front() == Approx(12.0));
    CHECK(lengths.back() == Approx(90.0));
    CHECK(toolboxLengths(ToolboxKind::HexNut, "M8").empty());

    std::string error;
    CHECK_FALSE(toolboxPart(Standard::Iso, ToolboxKind::HexBolt, "M7", 30, &error));
    CHECK(error.find("no size") != std::string::npos);
    CHECK_FALSE(toolboxPart(Standard::Iso, ToolboxKind::HexBolt, "M8", 33, &error));
    CHECK(error.find("does not come") != std::string::npos);
}

TEST_CASE("A thread wall swings between crest and root once per pitch", "[toolbox]") {
    const auto outside = threadWall(8.0, 1.25, 0.0, -10.0, false);
    REQUIRE(outside.size() == 2 * 8 + 1);
    CHECK(outside[0].x == Approx(4.0));
    CHECK(outside[1].x == Approx(4.0 - 0.6134 * 1.25));
    CHECK(outside[1].y == Approx(-0.625));
    CHECK(outside.back().y == Approx(-10.0));
    const auto inside = threadWall(8.0, 1.25, 0.0, 6.0, true);
    CHECK(inside[0].x == Approx(4.0 - 0.5413 * 1.25));
    CHECK(inside[1].x == Approx(4.0));
    CHECK(inside.back().y == Approx(6.0));
}

TEST_CASE("Every toolbox part builds in every size", "[toolbox]") {
    const auto kernel = ctrl3d::geom::createKernel();
    const double pi = std::acos(-1.0);
    for (const Standard standard : {Standard::Iso, Standard::Din}) {
        for (const ToolboxEntry& entry : toolboxKinds()) {
            for (const std::string& size : toolboxSizes(entry.kind)) {
                const auto lengths = toolboxLengths(entry.kind, size);
                REQUIRE(lengths.empty() != entry.hasLength);
                const double shortest = lengths.empty() ? 0.0 : lengths.front();
                INFO(toolboxDesignation(standard, entry.kind, size, shortest));
                const auto part = toolboxPart(standard, entry.kind, size, shortest);
                REQUIRE(part);
                if (entry.sketchOnly) {
                    // A profile: one sketch with one closed outline.
                    REQUIRE(part->features().back().sketch);
                    CHECK(findProfiles(*part->features().back().sketch).size() == 1);
                    continue;
                }
                // Threads and bearings take the kernel seconds: a small, a
                // middling and a large size stand for all of them, and the
                // second standard is tried on one size only.
                bool slow = entry.group == ToolboxGroup::Screws || entry.group == ToolboxGroup::Nuts ||
                            entry.group == ToolboxGroup::Bearings || entry.group == ToolboxGroup::Units;
                const bool sample = size == "M3" || size == "M8" || size == "M20" || size == "608" ||
                                    size == "6204" || size == "205";
                if (slow && (!sample || (standard == Standard::Din && size != "M8"))) {
                    continue;
                }
                if (!slow && standard == Standard::Din) {
                    continue;  // the same bodies under another name
                }
                if (!kernel->isExact()) {
                    continue;
                }
                const auto built = ctrl3d::geom::buildModel(*kernel, *part);
                if (!built.errors.empty()) {
                    INFO(built.errors.front());
                    REQUIRE(built.errors.empty());
                }
                REQUIRE_FALSE(built.shape.isNull());
                CHECK(kernel->volume(built.shape) > 0.0);
            }
        }
    }
    if (!kernel->isExact()) {
        return;
    }
    const auto volumeOf = [&](Standard standard, ToolboxKind kind, const char* size, double length) {
        return kernel->volume(ctrl3d::geom::buildModel(*kernel, *toolboxPart(standard, kind, size, length)).shape);
    };
    // A pin is a plain cylinder, a washer a plain ring.
    CHECK(volumeOf(Standard::Iso, ToolboxKind::ParallelPin, "6", 30) == Approx(pi * 9.0 * 30.0).epsilon(1e-6));
    CHECK(volumeOf(Standard::Iso, ToolboxKind::Washer, "M8", 0) ==
          Approx(pi * (64.0 - 4.2 * 4.2) * 1.6).epsilon(1e-6));
    // A key: a rectangle with two half discs for ends.
    CHECK(volumeOf(Standard::Iso, ToolboxKind::ParallelKey, "8 x 7", 40) ==
          Approx((32.0 * 8.0 + pi * 16.0) * 7.0).epsilon(1e-6));
    // A socket cap screw: head and shank less the socket and the thread groove.
    const double cap = volumeOf(Standard::Iso, ToolboxKind::SocketCapScrew, "M5", 8);
    CHECK(cap < pi * 4.25 * 4.25 * 5.0 + pi * 6.25 * 8.0);
    CHECK(cap > (pi * 4.25 * 4.25 * 5.0 + pi * 6.25 * 8.0) * 0.8);
    // A long bolt keeps a plain shank: more metal than the screw threaded to the head.
    CHECK(volumeOf(Standard::Iso, ToolboxKind::HexBoltPartial, "M8", 80) >
          volumeOf(Standard::Iso, ToolboxKind::HexBolt, "M8", 80));
    // The thread takes material off the shank; the socket is really cut.
    const double screw = volumeOf(Standard::Iso, ToolboxKind::SetScrew, "M8", 20);
    CHECK(screw < pi * 16.0 * 20.0 * 0.95);
    CHECK(screw > pi * 16.0 * 20.0 * 0.6);
    // The DIN hexagon for M10 is wider, the DIN nut lower.
    CHECK(volumeOf(Standard::Din, ToolboxKind::HexBolt, "M10", 30) >
          volumeOf(Standard::Iso, ToolboxKind::HexBolt, "M10", 30));
    CHECK(volumeOf(Standard::Din, ToolboxKind::HexNut, "M12", 0) !=
          Approx(volumeOf(Standard::Iso, ToolboxKind::HexNut, "M12", 0)).epsilon(1e-3));
    // A bearing is rings, cage and balls: a good deal less than the solid ring it fits in.
    const double ringOf6204 = pi * (23.5 * 23.5 - 10.0 * 10.0) * 14.0;
    const double bearing = volumeOf(Standard::Iso, ToolboxKind::BallBearing, "6204", 0);
    CHECK(bearing < ringOf6204 * 0.8);
    CHECK(bearing > ringOf6204 * 0.4);
    // The balls are the ones bearing makers list: ten in a 6003, eight in a 6204 and in the insert UC 204.
    const auto ballsOf = [](ToolboxKind kind, const char* size) {
        const auto part = toolboxPart(Standard::Iso, kind, size, 0);
        REQUIRE(part);
        for (const ctrl3d::core::Feature& feature : part->features()) {
            if (feature.type == ctrl3d::core::FeatureType::CircularPattern) {
                return static_cast<int>(feature.params.at("count"));
            }
        }
        return 0;
    };
    CHECK(ballsOf(ToolboxKind::BallBearing, "6003") == 10);
    CHECK(ballsOf(ToolboxKind::BallBearing, "6204") == 8);
    CHECK(ballsOf(ToolboxKind::InsertBearing, "204") == 8);
    // A retaining ring with its lugs holds more than the plain ring and its holes take little.
    CHECK(volumeOf(Standard::Iso, ToolboxKind::ExternalCirclip, "20", 0) >
          pi * (11.85 * 11.85 - 9.25 * 9.25) * 1.2 * 0.9);
}

TEST_CASE("Rolled sections have the area the tables give", "[toolbox]") {
    const auto areaOf = [](ToolboxKind kind, const char* size) {
        const auto part = toolboxPart(Standard::Iso, kind, size, 0.0);
        const std::vector<Profile> profiles = findProfiles(*part->features().back().sketch);
        double total = area(profiles.at(0).outer);
        for (const Loop& hole : profiles.at(0).holes) {
            total -= area(hole);
        }
        return total / 100.0;  // cm2
    };
    CHECK(areaOf(ToolboxKind::IBeam, "200") == Approx(28.48).epsilon(0.005));
    CHECK(areaOf(ToolboxKind::IBeam, "100") == Approx(10.32).epsilon(0.005));
    CHECK(areaOf(ToolboxKind::WideBeamA, "200") == Approx(53.8).epsilon(0.005));
    CHECK(areaOf(ToolboxKind::WideBeamB, "200") == Approx(78.1).epsilon(0.005));
    CHECK(areaOf(ToolboxKind::Channel, "200") == Approx(29.0).epsilon(0.01));
    CHECK(areaOf(ToolboxKind::EqualAngle, "50 x 5") == Approx(4.80).epsilon(0.01));
    CHECK(areaOf(ToolboxKind::ChannelN, "80") == Approx(11.0).epsilon(0.01));
    CHECK(areaOf(ToolboxKind::ChannelN, "160") == Approx(24.0).epsilon(0.01));
    CHECK(areaOf(ToolboxKind::ChannelN, "240") == Approx(42.3).epsilon(0.01));
    CHECK(areaOf(ToolboxKind::UnequalAngle, "40 x 20 x 4") == Approx(2.26).epsilon(0.01));
    CHECK(areaOf(ToolboxKind::UnequalAngle, "100 x 50 x 6") == Approx(8.71).epsilon(0.01));
    CHECK(areaOf(ToolboxKind::UnequalAngle, "150 x 100 x 10") == Approx(24.2).epsilon(0.01));
    CHECK(toolboxDesignation(Standard::Iso, ToolboxKind::ChannelN, "120", 0) == "UPN 120");
    CHECK(areaOf(ToolboxKind::SquareTube, "40 x 40 x 3") == Approx(4.21).epsilon(0.02));
    CHECK(areaOf(ToolboxKind::RoundTube, "48.3 x 3.2") == Approx(4.53).epsilon(0.005));
    // The usual EN 10219 range: the cross sections of the tables (cm²).
    CHECK(areaOf(ToolboxKind::SquareTube, "150 x 150 x 5") == Approx(28.7).epsilon(0.02));
    CHECK(areaOf(ToolboxKind::SquareTube, "300 x 300 x 12.5") == Approx(140.0).epsilon(0.02));
    CHECK(areaOf(ToolboxKind::RectTube, "200 x 100 x 6") == Approx(33.6).epsilon(0.02));
    CHECK(areaOf(ToolboxKind::RoundTube, "168.3 x 6.3") == Approx(32.1).epsilon(0.005));
    CHECK(toolboxDesignation(Standard::Iso, ToolboxKind::IBeam, "200", 0) == "IPE 200");
    CHECK(toolboxDesignation(Standard::Din, ToolboxKind::PillowBlock, "205", 0) == "UCP 205");
}

TEST_CASE("A tapped hole has a thread for a wall", "[toolbox]") {
    Feature hole;
    hole.type = FeatureType::Hole;
    hole.params = {{"diameter", 8.0}, {"depth", 10.0}, {"pitch", 1.25}};
    std::string error;
    const auto blind = ctrl3d::geom::holeSection(hole, error);
    // Axis bottom, eight teeth up the wall, the rim, axis top.
    REQUIRE(blind.size() == 1 + 17 + 2);
    CHECK(blind[1].x == Approx(4.0 - 0.5413 * 1.25));
    CHECK(blind[1].y == Approx(-10.0));
    CHECK(blind[2].x == Approx(4.0));
    CHECK(blind[blind.size() - 2].x == Approx(4.0));
    CHECK(blind[blind.size() - 2].y == Approx(0.0));

    // Through a body 30 mm large: 24 teeth, then the tap drill to the far side.
    hole.params = {{"diameter", 8.0}, {"through", 1.0}, {"pitch", 1.25}};
    const auto through = ctrl3d::geom::holeSection(hole, error, 30.0);
    CHECK(through.size() == 2 + 49 + 2);
    CHECK(through[2].y == Approx(-30.0));

    hole.params = {{"diameter", 2.0}, {"depth", 10.0}, {"pitch", 1.5}};
    CHECK(ctrl3d::geom::holeSection(hole, error).empty());
    CHECK(error.find("pitch") != std::string::npos);

    const auto kernel = ctrl3d::geom::createKernel();
    if (!kernel->isExact()) {
        return;
    }
    Document doc;
    Feature block;
    block.type = FeatureType::Sketch;
    block.sketch = Sketch{};
    const std::vector<Point2> corners = {{0, 0}, {40, 0}, {40, 30}, {0, 30}};
    for (std::size_t i = 0; i < 4; ++i) {
        block.sketch->lines.push_back({corners[i], corners[(i + 1) % 4]});
    }
    const FeatureId blockId = doc.addFeature(block);
    Feature body;
    body.type = FeatureType::Extrude;
    body.sketches = {blockId};
    body.params = {{"depth", 20.0}};
    doc.addFeature(body);
    Feature mark;
    mark.type = FeatureType::Sketch;
    mark.sketch = Sketch{};
    mark.sketch->offset = 20.0;
    mark.sketch->circles.push_back({{20, 15}, 2.0});
    const FeatureId markId = doc.addFeature(mark);
    Feature tap;
    tap.type = FeatureType::Hole;
    tap.params = {{"sketch", static_cast<double>(markId)}, {"diameter", 8.0}, {"through", 1.0}, {"pitch", 1.25}};
    doc.addFeature(tap);
    const auto built = ctrl3d::geom::buildModel(*kernel, doc);
    REQUIRE(built.errors.empty());
    // More than a tap drill hole takes out, less than a plain 8 mm bore.
    const double pi = std::acos(-1.0);
    const double minor = 4.0 - 0.5413 * 1.25;
    const double removed = 40.0 * 30.0 * 20.0 - kernel->volume(built.shape);
    CHECK(removed > pi * minor * minor * 20.0);
    CHECK(removed < pi * 16.0 * 20.0);
}

TEST_CASE("Motors mount as their flange says and tell what they can do", "[toolbox]") {
    using namespace ctrl3d::core;
    CHECK(toolboxLengths(ToolboxKind::StepperMotor, "NEMA 23") == std::vector<double>{41, 56, 76, 112});
    CHECK(toolboxDesignation(Standard::Iso, ToolboxKind::StepperMotor, "NEMA 17", 48) == "NEMA 17 x 48");
    const auto stepper = toolboxDriveData(ToolboxKind::StepperMotor, "NEMA 23", 76);
    REQUIRE(stepper);
    CHECK(stepper->holding);
    CHECK(stepper->torque == Approx(1.9));
    const auto servo = toolboxDriveData(ToolboxKind::ServoMotor, "60 - 400 W", 0);
    REQUIRE(servo);
    CHECK_FALSE(servo->holding);
    // Power is torque times speed.
    CHECK(servo->torque * servo->speed * 2.0 * 3.14159265358979 / 60.0 == Approx(servo->power).epsilon(0.01));
    CHECK_FALSE(toolboxDriveData(ToolboxKind::HexNut, "M8", 0));
    CHECK_FALSE(toolboxPart(Standard::Iso, ToolboxKind::StepperMotor, "NEMA 23", 50));

    const auto kernel = ctrl3d::geom::createKernel();
    if (!kernel->isExact()) {
        return;
    }
    // NEMA 23, 56 long: the flange 56.4 square, the shaft 21 out of the face,
    // the body 56 behind it; four 5 mm holes on a square of 47.14.
    const auto part = toolboxPart(Standard::Iso, ToolboxKind::StepperMotor, "NEMA 23", 56);
    REQUIRE(part);
    const auto built = ctrl3d::geom::buildModel(*kernel, *part);
    REQUIRE(built.errors.empty());
    const ctrl3d::geom::Mesh mesh = kernel->tessellate(built.shape);
    float low[3] = {1e9f, 1e9f, 1e9f}, high[3] = {-1e9f, -1e9f, -1e9f};
    for (std::size_t i = 0; i + 2 < mesh.positions.size(); i += 3) {
        for (int k = 0; k < 3; ++k) {
            low[k] = std::min(low[k], mesh.positions[i + k]);
            high[k] = std::max(high[k], mesh.positions[i + k]);
        }
    }
    CHECK(high[0] - low[0] == Approx(56.4).epsilon(1e-4));
    CHECK(high[1] - low[1] == Approx(56.4).epsilon(1e-4));
    CHECK(high[2] == Approx(21.0).epsilon(1e-4));
    CHECK(low[2] == Approx(-56.0).epsilon(1e-4));
    const auto servoPart = toolboxPart(Standard::Iso, ToolboxKind::ServoMotor, "80 - 750 W", 0);
    REQUIRE(servoPart);
    CHECK(ctrl3d::geom::buildModel(*kernel, *servoPart).errors.empty());
}

TEST_CASE("A drawing's build leaves threads out and notes them") {
    const auto kernel = ctrl3d::geom::createKernel();
    const auto bolt = toolboxPart(Standard::Iso, ToolboxKind::HexBolt, "M8", 40);
    REQUIRE(bolt);
    // Screws, nuts, washers and pins stay whole in sections; bearings do not.
    CHECK(bolt->appearance().wholeInSections);
    CHECK_FALSE(toolboxPart(Standard::Iso, ToolboxKind::BallBearing, "6204", 0)->appearance().wholeInSections);
    if (!kernel->isExact()) {
        return;
    }
    ctrl3d::geom::BuildOptions options;
    options.cosmeticThreads = true;
    const auto built = ctrl3d::geom::buildModel(*kernel, *bolt, 0, nullptr, options);
    REQUIRE(built.threads.size() == 1);
    const auto& mark = built.threads.front();
    CHECK_FALSE(mark.internal);
    CHECK(mark.major == Approx(8.0));
    CHECK(mark.minor == Approx(8.0 - 1.2269 * 1.25));
    // Plain: more material than the threaded one, and the thread runs as far as the shank does.
    const double threaded = kernel->volume(ctrl3d::geom::buildModel(*kernel, *bolt).shape);
    CHECK(kernel->volume(built.shape) > threaded);
    const auto measured = ctrl3d::geom::measuredThreads(*kernel, built.shape, built.threads);
    REQUIRE(measured.size() == 1);
    CHECK(measured.front().length == Approx(mark.length).epsilon(0.02));
}

TEST_CASE("Profiles carry the values of the steel tables", "[toolbox]") {
    // EN 10365 (IPE 200): A 28.48 cm², G 22.4 kg/m, Iy 1943 cm⁴, Wel,y 194.3, Wpl,y 220.6 cm³, iy 8.26 cm,
    // Iz 142.4 cm⁴, Wpl,z 44.61 cm³, It 6.98 cm⁴, Iw 12.99 x 10³ cm⁶, Avz 14.0 cm², AL 0.768 m²/m.
    const auto ipe = toolboxSection(ToolboxKind::IBeam, "200");
    REQUIRE(ipe);
    CHECK(ipe->area / 100.0 == Approx(28.48).epsilon(0.005));
    CHECK(ipe->mass == Approx(22.4).epsilon(0.005));
    CHECK(ipe->Iy / 1e4 == Approx(1943.0).epsilon(0.005));
    CHECK(ipe->Wely / 1e3 == Approx(194.3).epsilon(0.005));
    CHECK(ipe->Wply / 1e3 == Approx(220.6).epsilon(0.005));
    CHECK(ipe->iy / 10.0 == Approx(8.26).epsilon(0.005));
    CHECK(ipe->Iz / 1e4 == Approx(142.4).epsilon(0.005));
    CHECK(ipe->Wplz / 1e3 == Approx(44.61).epsilon(0.005));
    CHECK(ipe->It / 1e4 == Approx(6.98).epsilon(0.02));
    CHECK(ipe->Iw / 1e9 == Approx(12.99).epsilon(0.01));
    CHECK(ipe->Avz / 100.0 == Approx(14.0).epsilon(0.01));
    CHECK(ipe->surface == Approx(0.768).epsilon(0.01));
    // HEB 300 and the HEM added: A 149.1 and 303.1 cm², Iy 25170 and 59200 cm⁴.
    CHECK(toolboxSection(ToolboxKind::WideBeamB, "300")->Iy / 1e4 == Approx(25170.0).epsilon(0.005));
    CHECK(toolboxSection(ToolboxKind::WideBeamM, "300")->area / 100.0 == Approx(303.1).epsilon(0.005));
    CHECK(toolboxSection(ToolboxKind::IBeam, "600")->Iy / 1e4 == Approx(92080.0).epsilon(0.005));
    // EN 10219-2 (SHS 100 x 100 x 5): A 18.4 cm², I 270 cm⁴, Wel 54.0, Wpl 64.6 cm³, It 439 cm⁴, Wt 81.0 cm³.
    const auto shs = toolboxSection(ToolboxKind::SquareTube, "100 x 100 x 5");
    REQUIRE(shs);
    CHECK(shs->area / 100.0 == Approx(18.4).epsilon(0.01));
    CHECK(shs->Iy / 1e4 == Approx(270.0).epsilon(0.01));
    CHECK(shs->Iz == Approx(shs->Iy).epsilon(1e-6));
    CHECK(shs->Wely / 1e3 == Approx(54.0).epsilon(0.01));
    CHECK(shs->Wply / 1e3 == Approx(64.6).epsilon(0.01));
    CHECK(shs->It / 1e4 == Approx(439.0).epsilon(0.01));
    CHECK(shs->Wt / 1e3 == Approx(81.0).epsilon(0.015));
    // RHS 200 x 100 x 6: y-y across the 200; a little under two sharp-cornered rectangles.
    const auto rhs = toolboxSection(ToolboxKind::RectTube, "200 x 100 x 6");
    const double sharpY = (100.0 * 200.0 * 200.0 * 200.0 - 88.0 * 188.0 * 188.0 * 188.0) / 12.0;
    const double sharpZ = (200.0 * 100.0 * 100.0 * 100.0 - 188.0 * 88.0 * 88.0 * 88.0) / 12.0;
    CHECK(rhs->Iy < sharpY);
    CHECK(rhs->Iy > 0.93 * sharpY);
    CHECK(rhs->Iz < sharpZ);
    CHECK(rhs->Iz > 0.93 * sharpZ);
    CHECK(rhs->Wply > rhs->Wely);
    // CHS 168.3 x 6.3: I 1053 cm⁴, It = 2 I.
    const auto chs = toolboxSection(ToolboxKind::RoundTube, "168.3 x 6.3");
    CHECK(chs->Iy / 1e4 == Approx(1053.0).epsilon(0.01));
    CHECK(chs->It == Approx(2.0 * chs->Iy));
    // An angle: the centroid off the corner (L 50 x 5: e 14.0 mm), not a screw.
    CHECK(toolboxSection(ToolboxKind::EqualAngle, "50 x 5")->cz == Approx(14.0).epsilon(0.02));
    CHECK_FALSE(toolboxSection(ToolboxKind::HexBolt, "M8"));
    // IPN 200 (DIN 1025-1, flanges 14 %): A 33.4 cm², Iy 2140 cm⁴, Iz 117 cm⁴.
    const auto ipn = toolboxSection(ToolboxKind::IBeamN, "200");
    REQUIRE(ipn);
    CHECK(ipn->area / 100.0 == Approx(33.4).epsilon(0.01));
    CHECK(ipn->Iy / 1e4 == Approx(2140.0).epsilon(0.01));
    CHECK(ipn->Iz / 1e4 == Approx(117.0).epsilon(0.02));
    // FL 100 x 10: the plain rectangle, strong axis across the width.
    const auto fl = toolboxSection(ToolboxKind::FlatBar, "100 x 10");
    REQUIRE(fl);
    CHECK(fl->area == Approx(1000.0).epsilon(1e-6));
    CHECK(fl->Iy == Approx(10.0 * 100.0 * 100.0 * 100.0 / 12.0).epsilon(1e-4));
    CHECK(fl->Iz == Approx(100.0 * 1000.0 / 12.0).epsilon(1e-4));
    CHECK(fl->Wply == Approx(10.0 * 100.0 * 100.0 / 4.0).epsilon(1e-4));
    // EN 10210 SHS 100 x 100 x 5 (hot finished, tighter corners): A 18.7 cm², more than the cold one.
    const auto hot = toolboxSection(ToolboxKind::HotSquareTube, "100 x 100 x 5");
    REQUIRE(hot);
    CHECK(hot->area / 100.0 == Approx(18.7).epsilon(0.01));
    CHECK(hot->Iy > shs->Iy);
    CHECK(toolboxDesignation(Standard::Iso, ToolboxKind::HotRectTube, "200 x 100 x 8", 0) == "EN 10210 - 200 x 100 x 8");
}


TEST_CASE("A profile is checked by EN 1993-1-1", "[toolbox]") {
    // IPE 200, S235, 3 m between holds both ways, 150 kN of compression: class 1, curve a (y) and b (z),
    // λz 1.43, χz 0.371, Nb,z,Rd 248 kN; Mc,y,Rd = Wpl,y fy = 51.8 kN·m; Vpl,Rd = Avz fy / √3 = 190 kN.
    MemberLoads loads;
    loads.N = 150.0;
    loads.LcrY = loads.LcrZ = 3000.0;
    const auto c = checkMember(ToolboxKind::IBeam, "200", "S235", loads);
    REQUIRE(c);
    CHECK(c->sectionClass == 1);
    CHECK(c->curveY == 'a');
    CHECK(c->curveZ == 'b');
    CHECK(c->lambdaZ == Approx(1.43).epsilon(0.005));
    CHECK(c->chiZ == Approx(0.371).epsilon(0.01));
    CHECK(c->NbRdZ == Approx(248.0).epsilon(0.01));
    CHECK(c->McRdY == Approx(51.8).epsilon(0.01));
    CHECK(c->VplRd == Approx(190.0).epsilon(0.01));
    CHECK(c->useAxial == Approx(150.0 / c->NbRdZ));
    CHECK(c->worst < 1.0);
    // Twice that does not hold; S355 helps less than its strength (buckling).
    loads.N = 300.0;
    CHECK(checkMember(ToolboxKind::IBeam, "200", "S235", loads)->worst > 1.0);
    const auto strong = checkMember(ToolboxKind::IBeam, "200", "S355", loads);
    CHECK(strong->NbRdZ < 248.0 * 355.0 / 235.0);
    // Bending alone: the plastic modulus of a class 1 section, the elastic one of a class 3.
    MemberLoads bending;
    bending.My = 40.0;
    bending.Vz = 50.0;
    CHECK(checkMember(ToolboxKind::IBeam, "200", "S235", bending)->useBendingY == Approx(40.0 / 51.8).epsilon(0.01));
    // A hot finished hollow section buckles on curve a, a cold formed one on c.
    CHECK(checkMember(ToolboxKind::HotSquareTube, "100 x 100 x 5", "S355", loads)->curveY == 'a');
    CHECK(checkMember(ToolboxKind::SquareTube, "100 x 100 x 5", "S355", loads)->curveY == 'c');
    CHECK_FALSE(checkMember(ToolboxKind::IBeam, "200", "S999", loads));
    // Lateral torsional buckling, IPE 200 S235 held every 3 m, a uniform moment: by hand
    // Mcr = π²EIz/L² sqrt(Iw/Iz + L²GIt/(π²EIz)) = 53.1 kN·m, λLT 0.988, curve b (h/b 2),
    // φ 0.966, χLT 0.707, Mb,Rd 36.7 kN·m.
    MemberLoads beam;
    beam.My = 30.0;
    beam.LcrLT = 3000.0;
    const auto lt = checkMember(ToolboxKind::IBeam, "200", "S235", beam);
    REQUIRE(lt);
    CHECK(lt->McrLT == Approx(53.1).epsilon(0.01));
    CHECK(lt->lambdaLT == Approx(0.988).epsilon(0.01));
    CHECK(lt->curveLT == 'b');
    CHECK(lt->chiLT == Approx(0.707).epsilon(0.01));
    CHECK(lt->MbRd == Approx(36.7).epsilon(0.015));
    CHECK(lt->useLTB == Approx(30.0 / lt->MbRd));
    CHECK(lt->worst < 1.0);
    // A uniform load (C1 1.13) carries more; held all along, the full Mc,Rd.
    beam.C1 = 1.13;
    CHECK(checkMember(ToolboxKind::IBeam, "200", "S235", beam)->MbRd > lt->MbRd);
    beam.LcrLT = 0.0;
    CHECK(checkMember(ToolboxKind::IBeam, "200", "S235", beam)->MbRd == Approx(lt->McRdY));
    // A load on the top flange lowers Mcr (C2 0.454 for a uniform load), one hanging below raises it.
    MemberLoads top;
    top.My = 20.0;
    top.LcrLT = 3000.0;
    top.C1 = 1.13;
    const double centre = checkMember(ToolboxKind::IBeam, "200", "S235", top)->McrLT;
    top.loadLevel = 1;
    CHECK(checkMember(ToolboxKind::IBeam, "200", "S235", top)->McrLT < centre);
    top.loadLevel = -1;
    CHECK(checkMember(ToolboxKind::IBeam, "200", "S235", top)->McrLT > centre);
    // Compression and bending, Annex B by hand (N 100 kN, My 15 kN·m, 3 m every way, uniform moment):
    // χy 0.956 -> nY 0.156, kyy 1.029; χz 0.371 -> nZ 0.403, λz 1.43, kzy max(0.923, 0.946) = 0.946;
    // (6.61) 0.156 + 1.029·15/36.65 = 0.578, (6.62) 0.403 + 0.946·15/36.65 = 0.791.
    MemberLoads both;
    both.N = 100.0;
    both.My = 15.0;
    both.LcrY = both.LcrZ = both.LcrLT = 3000.0;
    const auto b2 = checkMember(ToolboxKind::IBeam, "200", "S235", both);
    REQUIRE(b2);
    CHECK(b2->kyy == Approx(1.029).epsilon(0.005));
    CHECK(b2->kzy == Approx(0.946).epsilon(0.005));
    CHECK(b2->use661 == Approx(0.578).epsilon(0.01));
    CHECK(b2->use662 == Approx(0.791).epsilon(0.01));
    CHECK(b2->useTogether == Approx(b2->use662));
    // 6.2.8: IPE 200 S235 with 150 kN of shear (Vpl,Rd 190): ρ = (2·150/190 - 1)² = 0.335,
    // Aw = (200 - 17)·5.6, My,V,Rd = (Wpl - ρ Aw²/4tw) fy = 48.15 kN·m.
    MemberLoads sheared;
    sheared.My = 20.0;
    sheared.Vz = 150.0;
    const auto sv = checkMember(ToolboxKind::IBeam, "200", "S235", sheared);
    CHECK(sv->rhoShear == Approx(0.335).epsilon(0.01));
    CHECK(sv->McRdY == Approx(48.15).epsilon(0.01));
    // An angle buckles about v-v: L 100 x 10 has iv 1.95 cm, and curve b.
    const auto ell = toolboxSection(ToolboxKind::EqualAngle, "100 x 10");
    REQUIRE(ell);
    CHECK(ell->iv / 10.0 == Approx(1.95).epsilon(0.02));
    MemberLoads strut;
    strut.N = 50.0;
    strut.LcrY = strut.LcrZ = 1500.0;
    const auto st = checkMember(ToolboxKind::EqualAngle, "100 x 10", "S235", strut);
    CHECK(st->curveY == 'b');
    CHECK(st->NbRdV < st->NbRdY);
    CHECK(st->useAxial == Approx(50.0 / st->NbRdV));
    // Class 4: SHS 300 x 300 x 8 cold formed, S355 (c/t 34.5 over 42ε 34.2): ρ by hand
    // λp = 34.5 / (28.4·0.814·2) = 0.746, ρ = (0.746 - 0.22) / 0.746² = 0.945.
    MemberLoads squash;
    squash.N = 1000.0;
    const auto c4 = checkMember(ToolboxKind::SquareTube, "300 x 300 x 8", "S355", squash);
    REQUIRE(c4);
    CHECK(c4->sectionClass == 4);
    const double eps355 = std::sqrt(235.0 / 355.0), lp = 34.5 / (28.4 * eps355 * 2.0);
    const double rho = (lp - 0.22) / (lp * lp);
    const auto full = toolboxSection(ToolboxKind::SquareTube, "300 x 300 x 8");
    CHECK(c4->Aeff == Approx(full->area - 4.0 * (1.0 - rho) * 276.0 * 8.0).epsilon(1e-3));
    CHECK(c4->NplRd == Approx(c4->Aeff * 355.0 / 1000.0));
    MemberLoads bent;
    bent.My = 100.0;
    const auto c4b = checkMember(ToolboxKind::SquareTube, "300 x 300 x 8", "S355", bent);
    CHECK(c4b->sectionClass == 4);  // the flange in compression, whatever the webs are
    CHECK(c4b->WeffY < full->Wely);
    CHECK(c4b->WeffY > 0.9 * full->Wely);
    CHECK(c4b->WeffZ == Approx(c4b->WeffY).epsilon(1e-9));  // square: the same both ways
    // Over 5 m the same moment does not hold.
    beam.C1 = 1.0;
    beam.LcrLT = 6000.0;
    CHECK(checkMember(ToolboxKind::IBeam, "200", "S235", beam)->worst > 1.0);
}
