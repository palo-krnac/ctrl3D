#include <cmath>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <filesystem>
#include <optional>
#include <set>

#include "ctrl3d/core/JointReport.h"
#include "ctrl3d/core/SteelJoint.h"
#include "ctrl3d/core/SteelJointModel.h"
#include "ctrl3d/geom/AssemblyModel.h"
#include "ctrl3d/geom/Collision.h"
#include "ctrl3d/geom/DrawingExport.h"
#include "ctrl3d/geom/JointDrawing.h"
#include "ctrl3d/io/DocumentFile.h"
#include "ctrl3d/io/JointFiles.h"

using namespace ctrl3d::core;
using Catch::Approx;

TEST_CASE("A bolted joint is checked by EN 1993-1-8", "[joint]") {
    // Two M16 8.8 one behind the other, one shear plane through the thread, a 10 mm S235 plate,
    // e1 = e2 = 30, p1 = 50. By hand: Fv,Rd = 0.6·800·157/1.25 = 60.29 kN; k1 = min(2.8·30/18 - 1.7,
    // 2.5) = 2.5; αb end 30/54 = 0.556, inner 50/54 - 1/4 = 0.676; Fb,Rd = k1 αb fu d t / γM2 = 64.0
    // and 77.9 kN; the shear the least: 2 · 60.29 = 120.6 kN; Ft,Rd = 0.9·800·157/1.25 = 90.4 kN.
    BoltedJoint joint;
    joint.shear = 100.0;
    const auto c = checkBolts(joint);
    REQUIRE(c);
    CHECK(c->d0 == 18.0);
    CHECK(c->FvRd == Approx(60.29).epsilon(0.001));
    CHECK(c->FbRdEnd == Approx(64.0).epsilon(0.002));
    CHECK(c->FbRdInner == Approx(77.87).epsilon(0.002));
    CHECK(c->groupShear == Approx(120.58).epsilon(0.002));
    CHECK(c->FtRd == Approx(90.43).epsilon(0.002));
    CHECK(c->useShear == Approx(100.0 / c->groupShear));
    CHECK(c->worst < 1.0);
    CHECK(c->notes.empty());
    // Through the shank: the full area; two planes: twice; 10.9 through the thread: αv 0.5.
    joint.threadsInShear = false;
    CHECK(checkBolts(joint)->FvRd == Approx(0.6 * 800.0 * 3.14159265358979 * 64.0 / 1.25 / 1000.0).epsilon(1e-6));
    joint.threadsInShear = true;
    joint.shearPlanes = 2;
    CHECK(checkBolts(joint)->FvRd == Approx(2.0 * 60.29).epsilon(0.001));
    joint.shearPlanes = 1;
    joint.boltClass = "10.9";
    CHECK(checkBolts(joint)->FvRd == Approx(0.5 * 1000.0 * 157.0 / 1.25 / 1000.0).epsilon(1e-6));
    // A short edge is said, and bearing then governs: the group sums the bearing.
    joint.boltClass = "8.8";
    joint.e1 = 18.0;
    joint.t = 6.0;
    const auto tight = checkBolts(joint);
    CHECK_FALSE(tight->notes.empty());
    CHECK(tight->groupShear == Approx(tight->FbRdEnd + tight->FbRdInner).epsilon(1e-9));
    // Shear with tension: Fv,Ed/Fv,Rd + Ft,Ed/(1.4 Ft,Rd).
    BoltedJoint both;
    both.shear = 60.0;
    both.tension = 80.0;
    const auto bt = checkBolts(both);
    CHECK(bt->useTogether == Approx(30.0 / bt->FvRd + 40.0 / (1.4 * bt->FtRd)));
    // The plate: 80 mm wide, one column: net (80 - 18)·10·0.9·360/1.25 = 160.7 kN.
    both.width = 80.0;
    CHECK(checkBolts(both)->NnetRd == Approx(160.7).epsilon(0.002));
    BoltedJoint bad;
    bad.size = "M99";
    CHECK_FALSE(checkBolts(bad));
}

TEST_CASE("A fillet weld is checked by EN 1993-1-8", "[joint]") {
    // Two 100 mm welds, a = 4, S235 (βw 0.8), the ends not returned: 92 mm each;
    // fvw,d = 360/(√3·0.8·1.25) = 207.8 N/mm²; Fw,Rd = 207.8·4·92·2 = 153.0 kN.
    FilletWeld weld;
    weld.force = 120.0;
    const auto c = checkWeld(weld);
    REQUIRE(c);
    CHECK(c->fvwd == Approx(207.8).epsilon(0.001));
    CHECK(c->effectiveLength == 92.0);
    CHECK(c->FwRd == Approx(152.97).epsilon(0.002));
    CHECK(c->use == Approx(120.0 / c->FwRd));
    // Across the weld the directional method carries more: 2σ⊥ ≤ fu/(βw γM2) -> √2·180 N/mm² of throat.
    weld.across = true;
    const auto x = checkWeld(weld);
    CHECK(x->FwRd == Approx(180.0 * std::sqrt(2.0) * 4.0 * 92.0 * 2.0 / 1000.0).epsilon(1e-6));
    CHECK(x->FwRd > c->FwRd);
    CHECK(x->sigma == Approx(120000.0 / (std::sqrt(2.0) * 4.0 * 92.0 * 2.0)));
    // S355 has βw 0.9; a weld too short is said.
    weld.across = false;
    weld.grade = "S355";
    CHECK(checkWeld(weld)->fvwd == Approx(490.0 / std::sqrt(3.0) / (0.9 * 1.25)).epsilon(1e-9));
    weld.length = 30.0;
    CHECK_FALSE(checkWeld(weld)->notes.empty());
}

TEST_CASE("An equivalent T-stub matches a worked end plate", "[joint]") {
    // The Dlubal example of EN 1993-1-8 (end plate 25 mm S235, M24 10.9): the outer row
    // leff 150, m 39.8, ex 35 -> FT1 553.55, FT2 385.12; the inner row leff 393.3 / 416.3, m 62.6,
    // e 75 -> FT1 922.78, FT2 499.24; ΣFt,Rd = 508.32 kN.
    const double Ft = 0.9 * 1000.0 * 353.0 / 1.25 / 1000.0;
    const auto outer = tStub({150.0, 150.0, 39.8, 35.0, 25.0, 235.0, 2, Ft});
    CHECK(outer.FT1 == Approx(553.55).epsilon(0.0005));
    CHECK(outer.FT2 == Approx(385.12).epsilon(0.0005));
    CHECK(outer.FT3 == Approx(508.32).epsilon(0.0005));
    CHECK(outer.mode == 2);
    const auto inner = tStub({393.3, 416.3, 62.6, 75.0, 25.0, 235.0, 2, Ft});
    CHECK(inner.FT1 == Approx(922.78).epsilon(0.0005));
    CHECK(inner.FT2 == Approx(499.24).epsilon(0.0005));
    // Its α read from Figure 6.11 is about 6.65 (λ1 0.45, λ2 0.30).
    CHECK(alphaFigure611(62.6 / 137.6, 40.8 / 137.6) == Approx(6.65).margin(0.15));
    // The bounds of the chart.
    CHECK(alphaFigure611(0.9, 1.4) == Approx(4.45));
    CHECK(alphaFigure611(0.1, 0.1) == Approx(8.0));
}

TEST_CASE("An extended end plate of an IPE 300 is checked by the component method", "[joint]") {
    // IPE 300 S235, plate 150 x 15 S235, M20 8.8, w 90, af 7, aw 4; a row 45 mm above the flange
    // (ex 40) and two below it (45 mm from the flange, pitch 70). Worked by hand:
    // m = 41.45 − 4.53 = 36.92, e = 30, mx = 37.08, α = 5.31;
    // row 1: leff 75 (0.5 bp) -> FT1 = 4·991.4/37.08 = 106.95 kN at 339.65 mm;
    // row 2: leff αm = 196.0 -> FT2 = (2·2590.9 + 30·282.2)/66.92 = 203.95 kN at 238.95 mm;
    // rows 2–3: leff 138.4 + 127.6 = 266 -> FT2 358.1, row 3 takes 358.1 − 203.95 = 154.17 kN;
    // Mj,Rd = 36.32 + 48.73 + 26.05 = 111.1 kN·m; Fc = Wpl fy/(h − tf) = 510.4 kN.
    EndPlateJoint j;
    j.innerRows = 2;
    j.moment = 100.0;
    j.shear = 100.0;
    const auto c = checkEndPlate(j);
    REQUIRE(c);
    REQUIRE(c->rows.size() == 3);
    CHECK(c->alpha == Approx(5.308).epsilon(0.001));
    CHECK(c->FcRd == Approx(510.4).epsilon(0.001));
    CHECK(c->rows[0].Ft == Approx(106.95).epsilon(0.001));
    CHECK(c->rows[0].h == Approx(339.65).epsilon(1e-6));
    CHECK(c->rows[1].Ft == Approx(203.95).epsilon(0.001));
    CHECK(c->rows[2].Ft == Approx(154.17).epsilon(0.001));
    CHECK(c->rows[2].governs.find("group") != std::string::npos);
    CHECK(c->MjRd == Approx(111.1).epsilon(0.001));
    // Shear: one shear row (2 · 94.08) and the three tension rows' 0.4/1.4 (6 · 26.88) = 349.4 kN.
    CHECK(c->VRd == Approx(349.44).epsilon(0.001));
    CHECK(c->useMoment == Approx(100.0 / c->MjRd));
    // A thin plate yields first in mode 1; the compression flange caps a strong tension zone.
    j.tp = 8.0;
    CHECK(checkEndPlate(j)->MjRd < c->MjRd);
    j.tp = 30.0;
    j.size = "M30";
    j.boltClass = "10.9";
    const auto stiff = checkEndPlate(j);
    double sum = 0.0;
    for (const auto& row : stiff->rows) sum += row.Ft;
    CHECK(sum <= stiff->FcRd + 1e-6);
    // A channel cannot carry an end plate here.
    j.beamKind = ToolboxKind::Channel;
    CHECK_FALSE(checkEndPlate(j));
}

TEST_CASE("A fin plate carries a beam's shear", "[joint]") {
    // 3 M20 8.8 at 70 mm, plate 220 x 10 S235 (e1 40, e2 40), z 50, IPE 300 web, e2b 40, a 5.
    // Bolts: β = 6·50/(3·4·70) = 0.357, 3·94.08/√(1 + 1.071²) = 192.6 kN;
    // plate bearing 87.27 both ways -> 178.6; web bearing 82.9 down / 62.0 across -> 142.3;
    // plate shear 235.0 (gross /1.27), block tearing 41.8 + 169.6 = 211.4; web shear 348.4;
    // welds 207.8·5/√(1/440² + 300/(2·220²))² = 270.4 kN.
    FinPlateJoint j;
    j.shear = 120.0;
    const auto c = checkFinPlate(j);
    REQUIRE(c);
    CHECK(c->FvRd == Approx(94.08).epsilon(1e-6));
    CHECK(c->boltGroup == Approx(192.58).epsilon(0.001));
    CHECK(c->plateBearing == Approx(178.64).epsilon(0.001));
    CHECK(c->webBearing == Approx(142.28).epsilon(0.001));
    CHECK(c->plateShear == Approx(235.03).epsilon(0.001));
    CHECK(c->blockTearing == Approx(211.36).epsilon(0.001));
    CHECK(c->plateBending == 0.0);
    CHECK(c->webShear == Approx(348.44).epsilon(0.001));
    CHECK(c->welds == Approx(270.41).epsilon(0.001));
    CHECK(c->VRd == Approx(142.28).epsilon(0.001));
    CHECK(c->governs == "bearing on the web");
    CHECK(c->use == Approx(120.0 / c->VRd));
    // A long lever on a short plate: its bending is checked.
    j.bolts = 2;
    j.z = 120.0;
    const auto shortPlate = checkFinPlate(j);
    CHECK(shortPlate->plateBending > 0.0);
    CHECK(shortPlate->VRd < c->VRd);
}

TEST_CASE("A force along the beam in a fin plate and in web angles", "[joint]") {
    // Worked out apart from the program: bolt by bolt on the elastic group, the T-stubs and webs by hand.
    const auto rowOf = [](const AlongCheck& along, const std::string& name) {
        for (const AlongRow& row : along.rows) if (row.name == name) return row;
        return AlongRow{};
    };
    const auto bothOf = [](const AlongCheck& along, const std::string& name) {
        for (const TogetherRow& row : along.together) if (row.name == name) return row.use;
        return -1.0;
    };
    FinPlateJoint j;
    j.column = true;
    j.shear = 80.0;
    const double alone = checkFinPlate(j)->use;
    CHECK(checkFinPlate(j)->along.together.empty());
    j.axial = 60.0;
    auto c = checkFinPlate(j);
    REQUIRE(c);
    CHECK(rowOf(c->along, "bearing on the plate").pull == Approx(261.82).epsilon(1e-4));
    CHECK(rowOf(c->along, "bearing on the plate").push == Approx(432.0));
    CHECK(rowOf(c->along, "the plate, gross and net").pull == Approx(399.17).epsilon(1e-4));
    CHECK(rowOf(c->along, "block tearing of the plate").pull == Approx(355.17).epsilon(1e-4));
    CHECK(rowOf(c->along, "block tearing of the beam's web").pull == Approx(252.17).epsilon(1e-4));
    CHECK(rowOf(c->along, "the welds").pull == Approx(457.26).epsilon(1e-4));
    CHECK(rowOf(c->along, "the column's web behind the joint").pull == Approx(437.6).epsilon(1e-3));
    CHECK(rowOf(c->along, "the column's web behind the joint").push == Approx(409.9).epsilon(1e-3));
    CHECK(c->along.pull == Approx(185.89).epsilon(1e-4));
    CHECK(c->along.push == Approx(115.69).epsilon(1e-4));
    CHECK(c->along.governsPush == "the plate in buckling");
    CHECK(bothOf(c->along, "bolts in shear") == Approx(0.58897).epsilon(1e-4));
    CHECK(bothOf(c->along, "bearing on the plate") == Approx(0.63491).epsilon(1e-4));
    CHECK(bothOf(c->along, "the welds") == Approx(0.40909).epsilon(1e-4));
    CHECK(bothOf(c->along, "the plate, gross and net") == Approx(0.34670).epsilon(1e-4));
    CHECK(c->use == Approx(0.84734).epsilon(1e-4));
    CHECK(c->decides == "bearing on the web");
    j.axial = -60.0;
    c = checkFinPlate(j);
    CHECK(bothOf(c->along, "bearing on the web") == Approx(0.57378).epsilon(1e-4));
    CHECK(c->use == Approx(0.65930).epsilon(1e-4));
    // A force next to nothing changes next to nothing, either way; alone it is N / NRd.
    for (const double small : {1e-6, -1e-6}) {
        j.axial = small;
        CHECK(checkFinPlate(j)->use == Approx(alone).epsilon(1e-6));
    }
    j.shear = 0.0;
    j.axial = -50.0;
    CHECK(checkFinPlate(j)->use == Approx(50.0 / 115.69).epsilon(1e-4));
    j.columnSize = "205";
    CHECK_FALSE(checkFinPlate(j));

    CleatJoint a;
    a.angleSize = "100 x 10";
    a.z = 60.0;
    a.g = 55.0;
    a.shear = 80.0;
    const double shearOnly = checkCleats(a)->use;
    a.axial = 60.0;
    auto k = checkCleats(a);
    REQUIRE(k);
    CHECK(k->along.pull == Approx(146.05).epsilon(1e-4));
    CHECK(k->along.governsPull == "the angles pulled off the support");
    CHECK(rowOf(k->along, "the column's flange in bending").pull == Approx(467.29).epsilon(1e-4));
    CHECK(rowOf(k->along, "the column's web behind the joint").pull == Approx(421.1).epsilon(1e-3));
    CHECK(rowOf(k->along, "block tearing of the angles").pull == Approx(710.35).epsilon(1e-4));
    CHECK(k->along.push == Approx(306.72).epsilon(1e-4));
    CHECK(bothOf(k->along, "the support's bolts, shear and pull") == Approx(0.51250).epsilon(1e-4));
    CHECK(k->use == Approx(0.7712).epsilon(1e-4));
    for (const double small : {1e-6, -1e-6}) {
        a.axial = small;
        CHECK(checkCleats(a)->use == Approx(shearOnly).epsilon(1e-6));
    }
    // In a braced corner: the same joint with the brace's members.
    BraceJoint corner;
    corner.force = 10.0;
    corner.finPlate = FinPlateJoint{};
    corner.finPlate->shear = 80.0;
    corner.finPlate->axial = -60.0;
    const auto held = checkBrace(corner);
    REQUIRE(held);
    CHECK(held->beamAxial == -60.0);
    CHECK(held->beamJointAlong == Approx(115.69).epsilon(1e-4));
    CHECK(held->use == Approx(0.65930).epsilon(1e-4));
    CHECK(held->governsBeam == "the plate in buckling");
    // The plate on its column, as solids: the column is there and nothing of it is cut.
    const auto model = finPlateModel(*braceInBay(corner).finPlate);
    REQUIRE(model);
    CHECK(model->parts[1].name == "HEB 200 column");
    CHECK(model->notes.empty());
}

TEST_CASE("A beam on a girder's web: the notches and what they carry", "[joint]") {
    // Worked out apart from the program: the tee by slices, the yield lines by their least length.
    FinPlateJoint j;
    j.girder.on = true;
    j.shear = 80.0;
    j.axial = 60.0;
    auto c = checkFinPlate(j);
    REQUIRE(c);
    REQUIRE(c->girder);
    CHECK(c->girder->clash.empty());
    CHECK(c->girder->top == 35.0);       // tf + r of the IPE 400: 34.5
    CHECK(c->girder->bottom == 0.0);
    CHECK(c->girder->length == 90.0);    // 85.7 + 10 - the gap of 10
    CHECK(c->girder->first == 85.0);
    CHECK(c->girder->left == 265.0);
    CHECK(c->girder->notchShear == Approx(255.3).epsilon(1e-3));
    CHECK(c->girder->notchTearing == Approx(159.70).epsilon(1e-4));
    CHECK(c->girder->notchBending == Approx(211.46).epsilon(1e-3));
    CHECK(c->girder->webShear == Approx(513.40).epsilon(1e-4));
    CHECK(c->girder->webOut == Approx(79.50).epsilon(1e-3));
    CHECK(c->girder->lengthLimit == 300.0);
    CHECK(c->girder->depthLimit == 150.0);
    CHECK(c->webShear == c->girder->notchShear);
    CHECK(c->along.pull == Approx(79.50).epsilon(1e-3));
    CHECK(c->along.push == Approx(79.50).epsilon(1e-3));
    CHECK(c->use == Approx(0.85615).epsilon(1e-4));

    CleatJoint a;
    a.girder.on = true;
    const auto k = checkCleats(a);
    REQUIRE(k);
    CHECK(k->girder->webBearing == Approx(454.75).epsilon(1e-4));
    CHECK(k->girder->webShear == Approx(440.43).epsilon(1e-4));
    CHECK(k->girder->webOut == Approx(68.55).epsilon(1e-3));
    CHECK(k->columnBearing == 0.0);

    // The same height: both flanges cut. Low enough or far enough off the flange: none.
    j.axial = 0.0;
    j.girder.size = "300";
    c = checkFinPlate(j);
    CHECK(c->girder->top == 30.0);
    CHECK(c->girder->bottom == 30.0);
    CHECK(c->girder->depthLimit == 60.0);
    j.girder.size = "600";
    j.girder.drop = 50.0;
    c = checkFinPlate(j);
    CHECK(c->girder->length == 0.0);
    CHECK(c->girder->notchBending == 0.0);
    CHECK(c->use == Approx(80.0 / 142.35).epsilon(1e-3));  // as on a column
    j.girder = {};
    j.girder.on = true;
    j.z = 140.0;                         // a long plate past the girder's flange: it buckles sideways sooner
    c = checkFinPlate(j);
    CHECK(c->girder->length == 0.0);
    CHECK(c->plateBending > 0.0);
    CHECK(c->plateBending < 10.0 * 220.0 * 220.0 / 6.0 * 235.0 / 140.0 / 1000.0);

    // A notch given too small, a joint too tall, and a notch past the web's limits.
    j = {};
    j.girder.on = true;
    j.girder.notchTop = 20.0;
    CHECK(checkFinPlate(j)->girder->clash == "the notch is too small for the girder's flange");
    CHECK_FALSE(finPlateModel(j));
    j.girder.notchTop = 0.0;
    j.bolts = 4;
    CHECK_FALSE(checkFinPlate(j)->girder->clash.empty());
    j.bolts = 1;                         // one bolt fits beside a notch over half the beam's height
    j.girder.notchTop = 155.0;
    c = checkFinPlate(j);
    CHECK(c->girder->clash.empty());
    CHECK(c->use > 1.0);
    CHECK(c->decides == "the notch's size");
    j.girder.size = "405";
    CHECK_FALSE(checkFinPlate(j));

    // As solids: the girder, its web drilled for the angles alone, the beam with its notches.
    j = {};
    j.girder.on = true;
    const auto fin = finPlateModel(j);
    REQUIRE(fin);
    CHECK(fin->parts[1].name == "IPE 400 girder");
    CHECK(fin->parts[0].part.features().size() == 4 + 6);  // the planes and the origin; the beam, its holes, one notch
    CHECK(fin->parts[1].part.features().size() == 4 + 2);
    a.girder.size = "300";
    const auto angles = cleatModel(a);
    REQUIRE(angles);
    CHECK(angles->parts[0].part.features().size() == 4 + 8);
    CHECK(angles->parts[1].part.features().size() == 4 + 4);
    CHECK(angles->parts.size() == cleatModel(CleatJoint{})->parts.size());
}

TEST_CASE("Two beams on one girder's web", "[joint]") {
    CleatJoint a;
    a.girder.on = true;
    a.shear = 80.0;
    a.axial = 60.0;
    const auto alone = checkCleats(a);
    REQUIRE(alone);
    CHECK(alone->decides == "the girder's web bent out of its plane");
    // The same pull from the other side: nothing is left to bend the web, the shears add up in it.
    a.girder.both = true;
    a.girder.otherShear = 80.0;
    a.girder.otherAxial = 60.0;
    auto c = checkCleats(a);
    REQUIRE(c);
    CHECK(c->girder->onWeb == 160.0);
    CHECK(c->girder->across == 0.0);
    CHECK(c->girder->webUse == Approx(160.0 / 440.43).epsilon(1e-4));
    CHECK(c->VRd == Approx(alone->VRd));
    CHECK(c->use < alone->use);
    CHECK(c->girder->otherUse == Approx(c->use));
    // Unlike forces: the difference bends the web, the worse side decides, whichever way round they are given.
    a.girder.otherShear = 120.0;
    a.girder.otherAxial = 20.0;
    c = checkCleats(a);
    CHECK(c->girder->webUse == Approx(40.0 / 68.548 + std::pow(200.0 / 440.43, 2.0)).epsilon(1e-3));
    CHECK(c->use == Approx(c->girder->otherUse));
    CleatJoint turned = a;
    std::swap(turned.shear, turned.girder.otherShear);
    std::swap(turned.axial, turned.girder.otherAxial);
    CHECK(checkCleats(turned)->use == Approx(c->use));
    // The web carries both even where neither joint is full.
    FinPlateJoint thin;
    thin.girder.on = thin.girder.both = true;
    thin.girder.size = "300";
    thin.girder.grade = "S235";
    thin.bolts = 2;
    thin.beamSize = "240";
    thin.shear = thin.girder.otherShear = 60.0;
    const auto f = checkFinPlate(thin);
    REQUIRE(f);
    CHECK(f->girder->webUse == Approx(120.0 / f->girder->webShear));

    // The model: each part of the joint twice, the bolts through the web once and longer.
    const auto one = cleatModel(CleatJoint{.girder = {.on = true}});
    const auto two = cleatModel(a);
    REQUIRE(one);
    REQUIRE(two);
    const auto placed = [](const JointModel& model, const std::string& start) {
        std::size_t n = 0;
        for (const JointPart& part : model.parts) if (part.name.rfind(start, 0) == 0) n += part.places.size();
        return n;
    };
    CHECK(placed(*two, "IPE 300 beam") == 2);
    CHECK(placed(*two, "IPE 400 girder") == 1);
    CHECK(placed(*two, "Angle") == 4);
    CHECK(placed(*one, "Hex bolt") == 9);
    CHECK(placed(*two, "Hex bolt") == 12);
    FinPlateJoint fin;
    fin.girder.on = fin.girder.both = true;
    const auto plates = finPlateModel(fin);
    REQUIRE(plates);
    CHECK(placed(*plates, "Fin plate") == 2);
    CHECK(placed(*plates, "Hex bolt") == 6);
    // The nuts in the angles opposite need their room.
    a.z = 48.0;
    a.g = 46.0;
    CHECK_FALSE(cleatModel(a));
    a.girder.both = false;
    CHECK(cleatModel(a));
}

TEST_CASE("A header plate on a column and on a girder", "[joint]") {
    // Worked out apart from the program.
    HeaderPlateJoint j;
    j.shear = 80.0;
    auto c = checkHeaderPlate(j);
    REQUIRE(c);
    CHECK(c->width == 180.0);
    CHECK(c->height == 220.0);
    CHECK(c->supportBolts == Approx(451.58).epsilon(1e-4));   // 0.8 x 6 x 94.08
    CHECK(c->plateBearing == Approx(523.64).epsilon(1e-4));
    CHECK(c->columnBearing == Approx(1050.55).epsilon(1e-4));
    CHECK(c->plateShear == Approx(470.06).epsilon(1e-4));
    CHECK(c->blockTearing == Approx(422.71).epsilon(1e-4));
    CHECK(c->plateBending == 0.0);
    CHECK(c->webShear == Approx(190.74).epsilon(1e-4));       // 0.9 hp tw
    CHECK(c->welds == Approx(365.81).epsilon(1e-4));
    CHECK(c->VRd == Approx(190.74).epsilon(1e-4));
    CHECK(c->governs == "the web in shear");
    CHECK(c->notes.empty());
    const double alone = c->use;
    j.axial = 60.0;
    c = checkHeaderPlate(j);
    CHECK(c->along.pull == Approx(123.32).epsilon(1e-4));
    CHECK(c->along.governsPull == "the plate pulled off the support");
    CHECK(c->along.push == Approx(365.81).epsilon(1e-4));
    CHECK(c->use == Approx(0.51552).epsilon(1e-4));
    for (const double small : {1e-6, -1e-6}) {
        j.axial = small;
        CHECK(checkHeaderPlate(j)->use == Approx(alone).epsilon(1e-6));
    }
    // Low and wide the plate bends; thick, on an unknown support, it is no pin; thin welds are named.
    HeaderPlateJoint low;
    low.bolts = 2;
    low.p1 = 60.0;
    low.w = 140.0;
    low.tp = 15.0;
    low.a = 3.0;
    low.column = false;
    c = checkHeaderPlate(low);
    CHECK(c->plateBending == Approx(329.0).epsilon(1e-4));
    CHECK(c->notes.size() == 4);
    CHECK(c->columnBearing == 0.0);
    // Off the plate, off the flange, on the web; on the welds or the root radius.
    low = {};
    low.w = 185.0;
    CHECK_FALSE(checkHeaderPlate(low));
    low.w = 25.0;
    CHECK_FALSE(checkHeaderPlate(low));
    low.w = 50.0;
    CHECK_FALSE(headerPlateClash(low).empty());
    CHECK_FALSE(headerPlateModel(low));

    // A girder: no holes in the notched beam, the web bears for both beams.
    HeaderPlateJoint g;
    g.girder.on = true;
    g.shear = 80.0;
    c = checkHeaderPlate(g);
    REQUIRE(c);
    REQUIRE(c->girder);
    CHECK(c->girder->notchTearing == 0.0);
    CHECK(c->girder->notchShear == Approx(271.90).epsilon(1e-4));
    CHECK(c->girder->webBearing == Approx(602.31).epsilon(1e-4));
    g.girder.both = true;
    g.girder.otherShear = 100.0;
    c = checkHeaderPlate(g);
    CHECK(c->girder->onWeb == 180.0);
    CHECK(c->use == Approx(100.0 / 190.74).epsilon(1e-4));
    const auto two = headerPlateModel(g);
    REQUIRE(two);
    CHECK(two->parts[0].places.size() == 2);
    CHECK(two->parts[2].name == "Header plate 180 x 220 x 10");
    CHECK(two->parts[2].places.size() == 2);

    // In a braced corner the beam ends on the plate; the detail's weld is on it, not on the gusset.
    BraceJoint corner;
    corner.force = 50.0;
    corner.headerPlate = HeaderPlateJoint{};
    corner.headerPlate->shear = 80.0;
    CHECK(braceInBay(corner).gap == 10.0);
    CHECK(checkBrace(corner)->beamJoint == Approx(190.74).epsilon(1e-4));
    const auto model = braceModel(corner);
    REQUIRE(model);
    bool detailed = false;
    for (const JointView& view : model->views) {
        if (view.radius <= 0.0) continue;
        detailed = true;
        REQUIRE(view.welds.size() == 1);
        CHECK(view.welds[0].at[1] < 0.0);
    }
    CHECK(detailed);
    corner.cross = true;
    CHECK(braceModel(corner));
}

TEST_CASE("A beam on a column's web, between its flanges", "[joint]") {
    // Worked out apart from the program.
    CleatJoint a;
    a.shear = 80.0;
    a.axial = 40.0;
    a.girder.on = a.girder.upright = true;
    a.girder.kind = ToolboxKind::WideBeamB;
    a.girder.size = "300";
    auto k = checkCleats(a);
    REQUIRE(k);
    REQUIRE(k->girder);
    CHECK(k->girder->clash.empty());
    CHECK(k->girder->length == 0.0);     // 150 mm go between the flanges 250 apart at the beam's end
    CHECK(k->girder->first == 80.0);
    CHECK(k->girder->webShear == Approx(563.35).epsilon(1e-4));
    CHECK(k->girder->webOut == Approx(120.38).epsilon(1e-4));
    CHECK(k->columnBearing == 0.0);
    CHECK(k->along.push == Approx(120.38).epsilon(1e-4));
    CHECK(k->along.governsPush == "the column's web bent out of its plane");
    // Its legs do not lie flat on a smaller column's web.
    a.girder.size = "200";
    CHECK(checkCleats(a)->girder->clash == "the joint is wider than the column's web between its root radii");
    CHECK_FALSE(cleatModel(a));
    CHECK(checkCleats(a)->use == 99.0);  // it does not carry what cannot be put together
    CHECK(checkCleats(a)->decides == "the joint does not fit");

    // A beam wider than the room: its flanges are trimmed, and it bends where they end.
    FinPlateJoint j;
    j.beamSize = "400";
    j.bolts = 4;
    j.shear = 80.0;
    j.axial = 30.0;
    j.girder = a.girder;
    j.girder.both = true;
    j.girder.otherShear = 60.0;
    auto c = checkFinPlate(j);
    REQUIRE(c);
    CHECK(c->girder->trim == 155.0);
    CHECK(c->girder->length == 100.0);
    CHECK(c->girder->reach == 110.0);
    CHECK(c->girder->notchBending == Approx(494.21).epsilon(1e-4));
    CHECK(c->girder->onWeb == 140.0);
    CHECK(c->girder->across == 30.0);
    const auto two = finPlateModel(j);
    REQUIRE(two);
    CHECK(two->name == "Fin plate IPE 400 on the web of HEB 200");
    CHECK(two->parts[0].places.size() == 2);
    CHECK(two->parts[1].name == "HEB 200 column");
    REQUIRE(two->views.size() == 4);
    CHECK_FALSE(two->views[0].cut);
    CHECK(two->views[1].cut);            // the column's flanges hide the joint: a section
    CHECK(two->views[2].from == "top");
    // Too little trimmed; a plate long enough to leave the beam outside needs none.
    j.girder.trim = 170.0;
    CHECK(checkFinPlate(j)->girder->clash == "the beam's flanges are trimmed too little for the column's");
    j.girder.trim = 0.0;
    j.girder.both = false;
    j.z = 145.0;
    c = checkFinPlate(j);
    CHECK(c->girder->length == 0.0);
    CHECK(c->girder->clash.empty());
    j.z = 50.0;
    j.beamSize = "600";
    j.girder.kind = ToolboxKind::IBeam;
    j.girder.size = "80";
    CHECK(checkFinPlate(j)->girder->clash == "the column is too small: nothing would be left of the beam's flanges between its own");
    j.beamSize = "400";
    j.girder = a.girder;

    HeaderPlateJoint h;
    h.shear = 80.0;
    h.girder = a.girder;
    h.girder.size = "300";
    CHECK(checkHeaderPlate(h)->girder->clash.empty());
    CHECK(headerPlateModel(h));
    for (const auto& [report, use] : {std::pair{jointReport(j), checkFinPlate(j)->use}, std::pair{jointReport(h), checkHeaderPlate(h)->use}}) {
        REQUIRE(report);
        CHECK(report->worst == Approx(use));
    }
}

TEST_CASE("A column under its beams", "[joint]") {
    // Worked out apart from the program.
    ColumnUnderBeams j;                  // HEB 200 S235
    j.above = 300.0;
    j.flangeA.shear = 80.0;
    j.webA.shear = 60.0;
    j.webB.shear = 20.0;
    j.over = 3500.0;
    auto c = checkColumnUnderBeams(j);
    REQUIRE(c);
    CHECK(c->beams == 160.0);
    CHECK(c->My == Approx(16.0));        // 80 (100 + 100)
    CHECK(c->Mz == Approx(4.18));        // 40 (4.5 + 100)
    CHECK(c->share == Approx(3500.0 / 7500.0));
    CHECK(c->below.N == 460.0);
    CHECK(c->below.My == Approx(7.467).epsilon(1e-3));
    CHECK(c->below.member.NbRdY == Approx(1623.5).epsilon(1e-3));
    CHECK(c->below.member.NbRdZ == Approx(1167.9).epsilon(1e-3));
    CHECK(c->below.member.use661 == Approx(0.3295).epsilon(1e-3));
    CHECK(c->below.member.use662 == Approx(0.4619).epsilon(1e-3));
    CHECK(c->below.section == Approx(0.2507).epsilon(1e-3));
    REQUIRE(c->over);
    CHECK(c->over->N == 300.0);
    CHECK(c->over->member.use662 == Approx(0.3089).epsilon(1e-3));
    CHECK(c->over->section == Approx(0.1635).epsilon(1e-3));
    CHECK(c->use == Approx(0.4619).epsilon(1e-3));
    CHECK(c->decides == "the column below the beams in buckling");
    CHECK(c->notes.size() == 2);
    // It ends under a roof: the length below has all of the moments; the beams even out.
    j.over = 0.0;
    c = checkColumnUnderBeams(j);
    CHECK_FALSE(c->over);
    CHECK(c->share == 1.0);
    j.flangeB = j.flangeA;
    j.webB = j.webA;
    c = checkColumnUnderBeams(j);
    CHECK(c->My == Approx(0.0));
    CHECK(c->below.section == Approx(c->below.N / c->below.member.NplRd));
    // Short and pressed together the section decides; pulled there is no buckling.
    j.flangeB.shear = 0.0;
    j.above = 1500.0;
    j.below = 500.0;
    c = checkColumnUnderBeams(j);
    CHECK(c->decides == "the column's section under the beams");
    j.above = -500.0;
    c = checkColumnUnderBeams(j);
    CHECK(c->below.N < 0.0);
    CHECK(c->below.member.use662 == 0.0);
    CHECK(c->notes.size() == 3);
    j.above = 900.0;
    j.below = 4000.0;
    j.over = 3000.0;
    const auto report = jointReport(j);
    REQUIRE(report);
    CHECK(report->worst == Approx(checkColumnUnderBeams(j)->use));
    double most = 0.0;
    for (const ReportCheck& check : report->checks) most = std::max(most, check.use);
    CHECK(most == Approx(report->worst));
    CHECK(report->standard == "EN 1993-1-1");
    j.size = "205";
    CHECK_FALSE(checkColumnUnderBeams(j));
    j.size = "200";
    j.below = 0.0;
    CHECK_FALSE(checkColumnUnderBeams(j));
}

TEST_CASE("A column's splice", "[joint]") {
    // Worked out apart from the program: HEB 200 on HEB 200, S235, M20 8.8.
    const auto row = [](const ColumnSpliceCheck& c, const std::string& name) {
        for (const SpliceRow& each : c.rows)
            if (each.name == name) return each;
        return SpliceRow{};
    };
    ColumnSplice j;
    j.axial = 800.0;
    j.momentY = 40.0;
    j.momentZ = 5.0;
    j.shearZ = 30.0;
    auto c = checkColumnSplice(j);
    REQUIRE(c);
    CHECK(c->clash.empty());
    CHECK_FALSE(c->pulled);               // 7.3 N/mm2 of compression left at the corner
    CHECK(c->FvRd == Approx(94.08));
    CHECK(c->flangeForce == Approx(76.84).epsilon(1e-3));  // 0.25 N Af / A
    CHECK(row(*c, "the flange bolts in shear").acting == Approx(19.21).epsilon(1e-3));
    CHECK(row(*c, "bearing at the flange bolts").resistance == Approx(104.73).epsilon(1e-3));
    CHECK(row(*c, "the web bolts in shear").acting == Approx(45.69).epsilon(1e-3));
    CHECK(row(*c, "bearing at the web bolts").use == Approx(0.6718).epsilon(1e-3));
    CHECK(c->decides == "bearing at the web bolts");
    // More moment opens one side: its flange plates are pulled.
    j.momentY = 90.0;
    c = checkColumnSplice(j);
    CHECK(c->pulled);
    CHECK(row(*c, "the column's flange with its holes").acting == Approx(90e3 / 185.0 - 800.0 * 3000.0 / 7808.0).epsilon(2e-3));
    // Lifted, the plates hold all of it.
    j.momentY = j.momentZ = j.shearZ = 0.0;
    j.axial = -200.0;
    c = checkColumnSplice(j);
    CHECK(c->flangeForce == Approx(200.0 * 3000.0 / 7808.0).epsilon(1e-3));
    // With a gap: a quarter of the section's moments and 2.5 % of its axial resistance at least.
    j = {};
    j.contact = false;
    j.innerPlates = true;
    j.webRows = 2;
    j.flangeRows = 3;
    j.axial = 500.0;
    c = checkColumnSplice(j);
    CHECK(c->FvRd == Approx(188.16));
    CHECK(c->flangeForce == Approx(382.95).epsilon(1e-3));
    CHECK(c->webMoment == Approx(2.442).epsilon(1e-3));
    CHECK(row(*c, "the flange bolts in shear").acting == Approx(68.17).epsilon(1e-3));
    CHECK(row(*c, "the web bolts in shear").acting == Approx(62.40).epsilon(1e-3));
    // A larger column below: packs, over d/3 thick, lower the bolts' shear.
    j.lowerSize = "260";
    CHECK(checkColumnSplice(j)->clash == "inner plates go only with two columns of the same size");
    CHECK(checkColumnSplice(j)->use == 99.0);
    j.innerPlates = false;
    c = checkColumnSplice(j);
    CHECK(c->packFlange == 30.0);
    CHECK(c->packWeb == Approx(0.5));
    CHECK(c->betaPack == Approx(180.0 / 250.0));
    CHECK(c->FvRd == Approx(0.72 * 94.08));
    j.contact = true;                     // its flanges would stand on nothing
    CHECK_FALSE(checkColumnSplice(j)->clash.empty());
    std::swap(j.upperSize, j.lowerSize);
    CHECK(checkColumnSplice(j)->clash == "the lower column is smaller than the upper one");

    // End plates, the bolts outside the flanges.
    j = {};
    j.endPlates = j.outside = true;
    j.lowerSize = "240";
    j.lp = 380.0;
    j.bp = 250.0;
    j.tp = 25.0;
    j.ea = 60.0;
    j.axial = 300.0;
    j.momentY = 60.0;
    c = checkColumnSplice(j);
    REQUIRE(c);
    CHECK(c->clash.empty());
    CHECK(c->m == Approx(53.21).epsilon(1e-3));
    CHECK(c->FtRd == Approx(212.07).epsilon(1e-3));  // mode 2, leff = bp / 2
    CHECK(c->flangeForce == Approx(127.72).epsilon(1e-3));
    CHECK(row(*c, "the end plates pulled apart").use == Approx(127.72 / 212.07).epsilon(1e-3));
    // Lifted straight up each side has half.
    j.momentY = 0.0;
    j.axial = -200.0;
    CHECK(checkColumnSplice(j)->flangeForce == Approx(100.0));
    j.tp = 5.0;
    j.lowerSize = "300";
    j.lp = 420.0;
    j.bp = 300.0;
    CHECK_FALSE(checkColumnSplice(j)->clash.empty());
    j.lowerSize = "305";
    CHECK_FALSE(checkColumnSplice(j));
}

TEST_CASE("A portal frame's corner", "[joint]") {
    // Worked out apart: IPE 360 rising 6° from HEB 240, a haunch 350 by 1000, 14 and 10 thick.
    EndPlateJoint j;
    j.beamSize = "360";
    j.column = j.stiffeners = j.webPlate = j.tipStiffeners = true;
    j.columnSize = "240";
    j.columnTop = 95.0;
    j.cap = 15.0;
    j.ts = 12.0;
    j.tp = 20.0;
    j.bp = 200.0;
    j.w = 110.0;
    j.size = "M24";
    j.x = 50.0;
    j.ex = 45.0;
    j.d1 = 50.0;
    j.p = 80.0;
    j.innerRows = 3;
    j.shearRows = 2;
    j.haunchDepth = 350.0;
    j.haunchLength = 1000.0;
    j.haunchTf = 14.0;
    j.haunchTw = 10.0;
    j.slope = 6.0;
    j.af = 8.0;
    j.aw = 5.0;
    j.moment = 280.0;
    j.shear = 90.0;
    j.axial = 60.0;
    auto c = checkEndPlate(j);
    REQUIRE(c);
    CHECK(c->clash.empty());
    CHECK(c->depth == Approx(711.983).epsilon(1e-5));
    CHECK(c->haunchAngle == Approx(18.4705).epsilon(1e-4));
    CHECK(c->momentThere == Approx(248.602).epsilon(1e-4));
    CHECK(c->FcfbRd == Approx(636.33).epsilon(1e-4));      // over 600 mm: the flange and a fifth in the web
    CHECK(c->FcRd == Approx(576.33).epsilon(1e-4));        // less the axial force
    CHECK(c->VwpRd == Approx(606.0).epsilon(1e-3));
    CHECK(c->FcwcRd == Approx(1224.2).epsilon(1e-3));
    CHECK(c->tipRd == Approx(548.14).epsilon(1e-3));
    CHECK(c->tipForce == Approx(c->FcEd * 0.334023).epsilon(1e-4));
    CHECK(c->haunchWeldRd == Approx(1998.06).epsilon(1e-3));
    double pulled = 0.0;
    for (const EndPlateRow& row : c->rows) pulled += row.Ft;
    CHECK(pulled <= c->FcRd + 1e-6);
    CHECK(c->FcEd == Approx(pulled * c->useMoment + 60.0));
    // The haunch is worth it, a pull along the beam costs.
    EndPlateJoint bare = j;
    bare.haunchDepth = 0.0;
    CHECK(checkEndPlate(bare)->MjRd < 0.75 * c->MjRd);
    bare = j;
    bare.axial = -60.0;
    CHECK(checkEndPlate(bare)->useMoment > c->useMoment);
    // All pressed: no bolt pulls, the two flanges share the force by the levers to the axis.
    bare.axial = 300.0;
    bare.moment = 0.0;
    CHECK(checkEndPlate(bare)->useMoment == 0.0);
    CHECK(checkEndPlate(bare)->FcEd == Approx(75.06).epsilon(1e-3));
    // The column's end cuts the top row's flange; a column that runs on has it whole.
    bare = j;
    bare.stiffeners = false;
    bare.extended = false;
    const double cut = [&] { auto e = bare; e.columnTop = 1.0; return checkEndPlate(e)->rows.front().alone; }();
    bare.columnTop = 0.0;
    CHECK(cut <= checkEndPlate(bare)->rows.front().alone);
    // What does not fit is not passed.
    bare = j;
    bare.columnTop = 60.0;
    CHECK(checkEndPlate(bare)->clash == "the column ends too near its top bolt row");
    CHECK(checkEndPlate(bare)->worst == 99.0);
    bare = j;
    bare.haunchLength = 300.0;
    CHECK(checkEndPlate(bare)->clash == "the haunch is steeper than 45° to the beam (6.2.6.7(2))");
    bare = j;
    bare.shearRows = 4;
    bare.p = 90.0;
    CHECK(checkEndPlate(bare)->clash == "a bolt row sits on the beam's bottom flange inside the haunch");
    std::string error;
    CHECK_FALSE(endPlateModel(bare, 0.0, &error));
    CHECK(error == checkEndPlate(bare)->clash);
}

TEST_CASE("The ridge of a portal frame and the moment turned by the wind", "[joint]") {
    // Worked out apart: two IPE 360 falling 6° each way, a haunch 250 by 1000, 14 and 10 thick.
    EndPlateJoint j;
    j.ridge = true;
    j.beamSize = "360";
    j.tp = 20.0;
    j.bp = 200.0;
    j.w = 110.0;
    j.size = "M24";
    j.x = 50.0;
    j.ex = 45.0;
    j.d1 = 50.0;
    j.p = 80.0;
    j.innerRows = j.shearRows = 2;
    j.haunchDepth = 250.0;
    j.haunchLength = 1000.0;
    j.haunchTf = 14.0;
    j.haunchTw = 10.0;
    j.tipStiffeners = true;
    j.slope = 6.0;
    j.af = 8.0;
    j.aw = 5.0;
    j.moment = 180.0;
    j.shear = 20.0;
    j.axial = 60.0;
    const auto noWind = checkEndPlate(j);
    REQUIRE(noWind);
    CHECK(noWind->turned.empty());
    CHECK_FALSE(noWind->pullsTop);
    j.momentUp = 70.0;
    j.shearUp = 10.0;
    j.axialUp = -40.0;
    auto c = checkEndPlate(j);
    REQUIRE(c);
    CHECK(c->clash.empty());
    CHECK(c->MjRd == Approx(noWind->MjRd));
    CHECK(c->depth == Approx(611.983).epsilon(1e-5));
    CHECK(c->haunchAngle == Approx(14.2445).epsilon(1e-4));
    CHECK(c->momentThere == Approx(169.5236).epsilon(1e-5));  // the axis is 174.6 over the pressed top flange
    CHECK(c->FcfbRd == Approx(630.73).epsilon(1e-4));         // the beam's own flange and a fifth in the web
    CHECK(c->rows.front().h == Approx(655.598).epsilon(1e-5));
    CHECK(c->rows.front().alone == Approx(229.554).epsilon(1e-4));
    REQUIRE(c->turned.size() == 1);
    const EndPlateCheck& up = c->turned.front();
    CHECK(up.pullsTop);
    CHECK(up.momentThere == Approx(86.9567).epsilon(1e-5));
    CHECK(up.rows.size() == 2);
    CHECK(up.rows[0].h == Approx(542.140).epsilon(1e-5));
    CHECK(up.MjRd == Approx((up.rows[0].Ft * up.rows[0].h + up.rows[1].Ft * up.rows[1].h) / 1000.0));
    CHECK(up.FcEd == Approx((up.rows[0].Ft + up.rows[1].Ft) * up.useMoment - 40.0));
    CHECK(c->worst == Approx(std::max(noWind->worst, up.worst)));
    j.momentUp = 400.0;  // the wind can govern
    CHECK(checkEndPlate(j)->worst > 1.0);
    CHECK(checkEndPlate(j)->worst == Approx(checkEndPlate(j)->turned.front().worst));

    // Level beams alike above and below: which side pulls makes no difference, nor does the ridge.
    EndPlateJoint level;
    level.extended = false;
    level.innerRows = level.shearRows = 1;
    level.moment = level.momentUp = 40.0;
    level.shear = level.shearUp = 20.0;
    level.axial = level.axialUp = 15.0;
    c = checkEndPlate(level);
    REQUIRE((c && c->turned.size() == 1));
    CHECK(c->turned.front().MjRd == Approx(c->MjRd));
    CHECK(c->turned.front().useMoment == Approx(c->useMoment));
    level.ridge = true;
    CHECK(checkEndPlate(level)->MjRd == Approx(c->MjRd));
    CHECK(checkEndPlate(level)->Sj < c->Sj);  // two plates bend

    // Turned at the eaves: the haunch's flange pulls, the rows by it carry.
    EndPlateJoint corner;
    corner.beamSize = "360";
    corner.column = corner.stiffeners = true;
    corner.columnSize = "240";
    corner.haunchDepth = 350.0;
    corner.haunchLength = 1000.0;
    corner.slope = 6.0;
    corner.innerRows = 2;
    corner.shearRows = 1;
    corner.moment = 150.0;
    corner.momentUp = 60.0;
    c = checkEndPlate(corner);
    REQUIRE((c && c->turned.size() == 1));
    CHECK(c->turned.front().rows.size() == 1);
    CHECK_FALSE(c->turned.front().pullsTop);
    CHECK(c->turned.front().tipForce > 0.0);
    corner.shearRows = 0;  // nothing there to pull
    c = checkEndPlate(corner);
    REQUIRE(c);
    CHECK(c->worst >= 1.0);
}

TEST_CASE("The column's own buckling at its splice", "[joint]") {
    ColumnSplice j;
    j.axial = 800.0;
    j.length = 4000.0;
    j.above = 2000.0;
    auto c = checkColumnSplice(j);
    REQUIRE(c);
    const auto v = toolboxSection(j.upperKind, j.upperSize);
    REQUIRE(v);
    // Worked out apart: HEB 200, 4 m, curves b and c.
    const double NcrY = 9.8696044 * 210.0 * v->Iy / 16e6, NcrZ = 9.8696044 * 210.0 * v->Iz / 16e6;
    CHECK(c->growY == Approx(1.0 / (1.0 - 800.0 / NcrY)).epsilon(1e-4));
    CHECK(c->growZ == Approx(1.0 / (1.0 - 800.0 / NcrZ)).epsilon(1e-4));
    CHECK(c->bowZ == Approx(800.0 * c->e0Z * c->growZ / 1000.0));
    CHECK(c->bowShearZ == Approx(0.0).margin(1e-9));
    // Halfway up, at its buckling resistance, the section is just used up: the curve says the same.
    const auto member = checkMember(j.upperKind, j.upperSize, j.grade, {.N = 800.0, .LcrY = 4000.0, .LcrZ = 4000.0});
    REQUIRE(member);
    for (const bool strong : {true, false}) {
        ColumnSplice full = j;
        full.axial = strong ? member->NbRdY : member->NbRdZ;
        const auto at = checkColumnSplice(full);
        REQUIRE(at);
        if (strong && full.axial >= NcrZ) continue;
        const double bends = strong ? at->bowY * 1e6 / v->Wely : at->bowZ * 1e6 / v->Welz;
        CHECK(full.axial * 1000.0 / v->area + bends == Approx(235.0).epsilon(2e-3));
    }
    // At a floor there is only the shear, lifted there is nothing.
    j.above = 0.0;
    c = checkColumnSplice(j);
    CHECK(c->bowZ == Approx(0.0).margin(1e-9));
    CHECK(c->bowShearY == Approx(800.0 * c->e0Z * c->growZ / 1000.0 * 3.14159265 / 4.0));
    j.axial = -200.0;
    CHECK(checkColumnSplice(j)->growZ == 1.0);
    // The bow makes the splice more used, and a force over Ncr is not passed.
    j.axial = 1200.0;
    j.above = 2000.0;
    j.endPlates = true;
    const double use = checkColumnSplice(j)->use;
    j.length = 0.0;
    CHECK(use > checkColumnSplice(j)->use);
    j.length = 9000.0;
    c = checkColumnSplice(j);
    CHECK(c->use == 99.0);
    CHECK(c->decides == "the column's own buckling");
}

TEST_CASE("The end plate on a column: its flange, web and panel", "[joint]") {
    // The IPE 300 end plate on an unstiffened HEB column (S235, a beam on one side, β = 1).
    // HEB 300: Avc 4742.8, Vwp = 0.9·235·4742.8/√3 = 579.14 kN; the web in compression
    // beff = 10.7 + 2√2·7 + 5(19 + 27) + 2·15 = 290.5, ω = 0.793, λp 0.697 (no buckling) ->
    // 595.51 kN: the beam's flange (510.4) still governs, the column changes nothing.
    EndPlateJoint j;
    j.innerRows = 2;
    j.column = true;
    const auto heb300 = checkEndPlate(j);
    REQUIRE(heb300);
    CHECK(heb300->VwpRd == Approx(579.14).epsilon(0.0005));
    CHECK(heb300->beffCwc == Approx(290.50).epsilon(0.0005));
    CHECK(heb300->FcwcRd == Approx(595.51).epsilon(0.0005));
    CHECK(heb300->MjRd == Approx(111.1).epsilon(0.001));
    // HEB 200: the panel 303.2 kN takes what the extended row leaves: 303.2 − 106.95 = 196.27.
    j.columnSize = "200";
    const auto heb200 = checkEndPlate(j);
    CHECK(heb200->VwpRd == Approx(303.22).epsilon(0.0005));
    CHECK(heb200->rows[1].Ft == Approx(196.27).epsilon(0.001));
    CHECK(heb200->rows[1].limit == EndPlateLimit::WebPanel);
    CHECK(heb200->rows[2].Ft == Approx(0.0).margin(1e-9));
    CHECK(heb200->MjRd == Approx(83.22).epsilon(0.001));
    // HEB 160: m = 40.5 − 12 = 29.0, e = 35: the column flange alone 197.28 kN (mode 2) under the
    // plate's 203.95; the panel 214.82 leaves 107.86 for row 2: Mj,Rd = 36.32 + 25.77 = 62.10.
    j.columnSize = "160";
    const auto heb160 = checkEndPlate(j);
    CHECK(heb160->rows[1].alone == Approx(197.28).epsilon(0.0005));
    CHECK(heb160->rows[1].Ft == Approx(107.86).epsilon(0.001));
    CHECK(heb160->MjRd == Approx(62.10).epsilon(0.001));
    // Balanced on both sides (β = 0) the panel carries no shear: the column's web in compression
    // (ω = 1, 200.5·8·235 = 376.9 kN) and its groups decide instead.
    j.beta = 0.0;
    const auto balanced = checkEndPlate(j);
    CHECK(balanced->FcwcRd == Approx(200.499 * 8.0 * 235.0 / 1000.0).epsilon(0.0005));
    CHECK(balanced->MjRd > heb160->MjRd);
    // A channel is no column here.
    j.columnKind = ToolboxKind::Channel;
    CHECK_FALSE(checkEndPlate(j));
}

TEST_CASE("The end plate's stiffness and the column's stiffening", "[joint]") {
    // IPE 300 on HEB 200 (S235, β = 1), the beam 6 m in an unbraced frame, MEd 70 kN·m. Worked by
    // hand (Table 6.11): per row k5 = 0.9 leff tp³/m³, k10 = 1.6 As/Lb (Lb = 15 + 15 + 6 + 15.25),
    // k4 = 0.9 leff tfc³/m³, k3 = 0.7 leff twc/dwc, the lengths the least of alone and in the group
    // of all three rows: keff 1.8095, 1.7597, 2.0673 mm; zeq 266.0 mm, keq 5.204 mm;
    // k1 = 0.38·2483.1/266.0 = 3.547, k2 = 0.7·225·9/134 = 10.60 mm;
    // Sj,ini = 210000·266.0²/(1/3.547 + 1/10.60 + 1/5.204) = 26142 kN·m/rad; at 70 of 83.22 kN·m
    // μ = (1.5·70/83.22)^2.7 = 1.873 -> Sj = 13957. Rigid over 25 E Ib/L = 73116, pinned under 1462:
    // semi-rigid; 83.2 of Mpl,Rd 147.7 kN·m: partial strength.
    EndPlateJoint j;
    j.innerRows = 2;
    j.column = true;
    j.columnSize = "200";
    j.moment = 70.0;
    j.beamLength = 6000.0;
    const auto c = checkEndPlate(j);
    REQUIRE(c);
    CHECK(c->rows[0].k == Approx(1.8095).epsilon(0.0005));
    CHECK(c->rows[1].k == Approx(1.7597).epsilon(0.0005));
    CHECK(c->rows[2].k == Approx(2.0673).epsilon(0.0005));
    CHECK(c->zeq == Approx(266.00).epsilon(0.0005));
    CHECK(c->k1 == Approx(3.5474).epsilon(0.0005));
    CHECK(c->k2 == Approx(10.602).epsilon(0.0005));
    CHECK(c->SjIni == Approx(26142.4).epsilon(0.0005));
    CHECK(c->Sj == Approx(13957.0).epsilon(0.0005));
    CHECK(c->rigidLimit == Approx(73116.1).epsilon(0.0005));
    CHECK(c->stiffnessClass == "semi-rigid");
    CHECK(c->MplRd == Approx(147.66).epsilon(0.0005));
    CHECK(c->strengthClass == "partial strength");
    // Braced (kb 8): 8·2924.6 = 23397 < 26142: rigid.
    j.braced = true;
    CHECK(checkEndPlate(j)->stiffnessClass == "rigid");
    j.braced = false;
    // Stiffeners level with the flanges: the web in compression no longer yields (k2 rigid, its
    // resistance + (200 − 9 − 36)·10.7·235 = 389.7 kN), the rows by the tension stiffener take α of
    // Figure 6.11 (7.12) and no group runs across it: keff 1.9233, 2.2093, 2.0673, Sj,ini 32601.
    // The panel still limits the moment.
    j.stiffeners = true;
    const auto stiff = checkEndPlate(j);
    CHECK(stiff->k2 == 0.0);
    CHECK(stiff->FcwcRd == Approx(348.916 + 389.75).epsilon(0.0005));
    CHECK(stiff->rows[0].k == Approx(1.9233).epsilon(0.0005));
    CHECK(stiff->rows[1].k == Approx(2.2093).epsilon(0.0005));
    CHECK(stiff->SjIni == Approx(32600.8).epsilon(0.0005));
    CHECK(stiff->MjRd == Approx(c->MjRd).epsilon(1e-9));
    // A web plate adds 134·9 mm² to the panel: 0.9·235·3689.1/√3 = 450.5 kN, and Mj,Rd rises.
    j.webPlate = true;
    const auto plated = checkEndPlate(j);
    CHECK(plated->VwpRd == Approx(450.48).epsilon(0.0005));
    CHECK(plated->MjRd == Approx(108.64).epsilon(0.001));
    CHECK(plated->SjIni > stiff->SjIni);
    // A rigid support and no span: no column springs, no stiffness class.
    EndPlateJoint rigid;
    rigid.innerRows = 2;
    const auto r = checkEndPlate(rigid);
    CHECK(r->k1 == 0.0);
    CHECK(r->stiffnessClass.empty());
    CHECK(r->SjIni > c->SjIni);
}

TEST_CASE("The end plate's welds", "[joint]") {
    // IPE 300, plate S235 (fu 360, βw 0.8): fu/(βw γM2) = 360 N/mm². The flange's fillets a 7 over
    // 150 + (150 − 7.1 − 30) = 262.9 mm carry 360·7·262.9/√2 = 468.46 kN across; the rows they serve
    // (above the flange and the first below) carry 106.95 + 203.95 = 310.90 kN at Mj,Rd 111.1, at
    // 90 kN·m 251.84. The web's fillets (a 4, 300 − 2·25.7 = 248.6 mm): row 3 (154.17 kN, ·0.81 at
    // 90 kN·m) over a zone of 70 + 35 = 105 mm: q = 594.7 N/mm a fillet, σ⊥ = τ⊥ = 105.1, the shear
    // 150 kN τ∥ = 75.4: √(105.1² + 3(105.1² + 75.4²)) = 247.5 N/mm²; at Mj,Rd and Vj,Rd 400.0 > 360.
    EndPlateJoint j;
    j.innerRows = 2;
    j.moment = 90.0;
    j.shear = 150.0;
    const auto c = checkEndPlate(j);
    REQUIRE(c);
    const auto& w = c->welds;
    CHECK(w.fuw == Approx(360.0));
    CHECK(w.flangeLength == Approx(262.9));
    CHECK(w.flangeRd == Approx(468.46).epsilon(0.0005));
    CHECK(w.flangeAtMj == Approx(310.90).epsilon(0.0005));
    CHECK(w.flangeEd == Approx(251.84).epsilon(0.0005));
    CHECK(w.flangeFullStrength);
    CHECK(w.webLength == Approx(248.6));
    CHECK(w.webZone == Approx(105.0));
    CHECK(w.webStress == Approx(247.53).epsilon(0.0005));
    CHECK(w.webStressAtMj == Approx(399.98).epsilon(0.0005));
    CHECK(w.use == Approx(247.53 / 360.0).epsilon(0.0005));
    CHECK(w.useAtMj == Approx(399.98 / 360.0).epsilon(0.0005));
    CHECK(c->worst == Approx(90.0 / c->MjRd));
    bool noted = false;
    for (const auto& note : c->notes) noted = noted || note.find("6.2.3(4)") != std::string::npos;
    CHECK(noted);
    // Thicker web welds carry the joint.
    j.aw = 6.0;
    CHECK(checkEndPlate(j)->welds.useAtMj < 1.0);
    // On a stiffened HEB 160 (β 0): the rows sum to 431.92 kN, the bare web carries 376.94, the
    // stiffeners 54.99 at Mj,Rd 105.22 (33.57 at 100 kN·m) along four fillets a 5 of
    // 160 − 2·28 = 104 mm: 4·5·104·360/(√3·0.8·1.25) = 432.32 kN.
    EndPlateJoint s;
    s.innerRows = 2;
    s.moment = 100.0;
    s.column = true;
    s.columnSize = "160";
    s.beta = 0.0;
    s.stiffeners = true;
    const auto st = checkEndPlate(s);
    CHECK(st->MjRd == Approx(105.217).epsilon(0.0005));
    CHECK(st->welds.stiffenerForceAtMj == Approx(54.986).epsilon(0.0005));
    CHECK(st->welds.stiffenerForce == Approx(33.571).epsilon(0.0005));
    CHECK(st->welds.stiffenerLength == Approx(104.0));
    CHECK(st->welds.stiffenerRd == Approx(432.32).epsilon(0.0005));
}

TEST_CASE("A cover-plate splice of a beam", "[joint]") {
    // IPE 300 S235, M20 8.8, flanges: 3 rows of 2 (p1 70, e1 40, gauge 90), outer plate 150 x 12;
    // web: 3 bolts (p 70, e 40) in two plates 8 mm, gap 10. M 100 kN·m, V 150 kN. By hand: the web's
    // tw hw³/12 = 12.795e6 of Iy 83.56e6 -> Mw 15.31, Mf 84.69 kN·m, Ff = 84688.6/289.3 = 292.74 kN;
    // flange bolts single shear 94.08 > bearing (k1 2.118, αb 0.606) 79.1 -> 6·79.1 = 474.72;
    // plates min(423.0, 0.9·106·12·360/1.25 = 329.70); flange net 0.9·106·10.7·360/1.25 = 293.98
    // (< 377.1); the web's bolts: Mg = 15311 + 150·45 = 22061 kN·mm over Ip 9800 -> 157.6 across,
    // 50 down: 165.32 kN on 61.96 (bearing on the 7.1 mm web); the plates' net section
    // σ = 22061e3·110/10.705e6 = 226.7, τ = 42.6 -> 238.4 N/mm² over 235.
    BeamSplice j;
    j.moment = 100.0;
    j.shear = 150.0;
    const auto c = checkBeamSplice(j);
    REQUIRE(c);
    CHECK(c->Mw == Approx(15.311).epsilon(0.0005));
    CHECK(c->Ff == Approx(292.74).epsilon(0.0005));
    CHECK(c->flangeBolts == Approx(474.72).epsilon(0.0005));
    CHECK(c->flangePlates == Approx(329.70).epsilon(0.0005));
    CHECK(c->flangeNet == Approx(293.98).epsilon(0.0005));
    CHECK(c->useFlange == Approx(292.74 / 293.98).epsilon(0.0005));
    CHECK(c->webBoltForce == Approx(165.32).epsilon(0.0005));
    CHECK(c->webBoltRd == Approx(61.96).epsilon(0.0005));
    CHECK(c->webPlateStress == Approx(238.40).epsilon(0.0005));
    CHECK(c->webPlateLimit == Approx(235.0));
    CHECK(c->worst > 1.0);
    // Two columns of web bolts (60 apart), 60 kN·m, 150 kN and 100 kN of tension: Ff 205.47,
    // Nw 40.35, the worst web bolt 80.88 kN (bearing 52.50 with p2 60), the plates 194.67 N/mm².
    j.moment = 60.0;
    j.axial = 100.0;
    j.webColumns = 2;
    const auto two = checkBeamSplice(j);
    CHECK(two->Ff == Approx(205.468).epsilon(0.0005));
    CHECK(two->Nw == Approx(40.348).epsilon(0.0005));
    CHECK(two->ecc == Approx(75.0));
    CHECK(two->webBoltForce == Approx(80.882).epsilon(0.0005));
    CHECK(two->webBoltRd == Approx(52.500).epsilon(0.0005));
    CHECK(two->webPlateStress == Approx(194.668).epsilon(0.0005));
    // Inner plates put the flange bolts in double shear.
    j.innerPlates = true;
    CHECK(checkBeamSplice(j)->FvRd == Approx(2.0 * 94.08).epsilon(1e-6));
    CHECK(checkBeamSplice(j)->flangeBolts > two->flangeBolts);
    j.beamKind = ToolboxKind::Channel;
    CHECK_FALSE(checkBeamSplice(j));
}

TEST_CASE("A column base on concrete", "[joint]") {
    // HEB 200 S235 on a plate 400 x 300 x 25 S235, C25/30 with α 1.5 and 30 mm of grout, 2 + 2
    // anchors M20 5.6 50 mm outside the flanges at a 200 mm gauge, flange welds a 8. By hand:
    // fjd = 2/3·1.5·25/1.5 = 16.667; c = 25 √(235/(3·16.667)) = 54.20; under a flange
    // 123.40 x 300 -> 617.0 kN (the column's own 816 kN); in compression alone
    // (2·123.4·300 + 61.6·117.4)·16.667 = 1354.5 kN. The anchors' T-stub: m = 50 − 9.05 = 40.95,
    // leff 0.5 bp = 150; Lb = 8·20 + 30 + 25 + 3 + 8 = 226 > Lb* 126.3: no prying, 2 Mpl/m = 269.0
    // against the anchors 2·0.9·500·245/1.25 = 176.4 kN. N 200 kN, M 40 kN·m: zT 150, zC 92.5,
    // FT = (40000 − 200·92.5)/242.5 = 88.66, FC = 288.66, Mj,Rd = 176.4·242.5 + 200·92.5 = 61.28;
    // shear 0.2·200 + 4·0.35·500·245/1.25 = 177.2; Sj,ini = 210000·242.5²/(1/1.886 + 1/22.62) ·
    // (−200)/(−200 + 73.84) = 34083 kN·m/rad, under 30 E Ic / 4 m = 89715: semi-rigid.
    ColumnBase j;
    j.axial = 200.0;
    j.moment = 40.0;
    j.shear = 30.0;
    j.columnLength = 4000.0;
    const auto c = checkColumnBase(j);
    REQUIRE(c);
    CHECK(c->fjd == Approx(16.6667).epsilon(1e-5));
    CHECK(c->c == Approx(54.199).epsilon(0.0005));
    CHECK(c->FcRd == Approx(616.99).epsilon(0.0005));
    CHECK(c->NjRd == Approx(1354.5).epsilon(0.0005));
    CHECK(c->m == Approx(40.949).epsilon(0.0005));
    CHECK(c->leffT == Approx(150.0));
    CHECK(c->Lb == Approx(226.0));
    CHECK(c->LbStar == Approx(126.33).epsilon(0.0005));
    CHECK_FALSE(c->prying);
    CHECK(c->FtRd == Approx(176.4).epsilon(1e-6));
    CHECK(c->mode == 3);
    CHECK(c->state == "one side in tension");
    CHECK(c->Ft == Approx(88.660).epsilon(0.0005));
    CHECK(c->Fc == Approx(288.660).epsilon(0.0005));
    CHECK(c->MjRd == Approx(61.277).epsilon(0.0005));
    CHECK(c->VRd == Approx(177.2).epsilon(0.0005));
    CHECK(c->weldRd == Approx(722.95).epsilon(0.0005));
    CHECK(c->SjIni == Approx(34083.0).epsilon(0.001));
    CHECK(c->rigidLimit == Approx(89714.9).epsilon(0.0005));
    CHECK(c->stiffnessClass == "semi-rigid");
    CHECK(c->useTension == Approx(88.660 / 176.4).epsilon(0.0005));
    // EN 1992-4 governs the anchors (see the next case): the cone, 88.66 of 111.88 kN.
    CHECK(c->worst == Approx(88.660 / 111.88).epsilon(0.0005));
    // Little moment: both flanges in compression, Mj,Rd = (617.0 − 100)·185 = 95.64 kN·m.
    j.moment = 5.0;
    const auto both = checkColumnBase(j);
    CHECK(both->state == "both in compression");
    CHECK(both->Fc == Approx(127.03).epsilon(0.0005));
    CHECK(both->MjRd == Approx(95.643).epsilon(0.0005));
    // Uplift alone: both sides' anchors, 25 kN each side.
    j.axial = -50.0;
    j.moment = 0.0;
    const auto up = checkColumnBase(j);
    CHECK(up->state == "both in tension");
    CHECK(up->Ft == Approx(25.0));
    CHECK(up->friction == 0.0);
    // Anchors between the flanges: a shorter lever, α of Figure 6.11.
    j.axial = 0.0;
    j.moment = 10.0;
    j.outside = false;
    j.ea = 40.0;
    j.wa = 100.0;
    const auto inner = checkColumnBase(j);
    REQUIRE(inner);
    CHECK(inner->zT == Approx(45.0));
    CHECK(inner->MjRd < c->MjRd);
    // A plate smaller than the column is no base.
    j.lp = 150.0;
    CHECK_FALSE(checkColumnBase(j));
}

TEST_CASE("A column base about both axes and its anchors in the concrete", "[joint]") {
    // The same base, N 200 kN, My 40 kN·m. EN 1992-4, M20 5.6 headed (dh 1.7 d), hef 200, C25/30
    // cracked, γMc 1.5: steel 245·500/2.0 = 61.25 kN; pull-out 7.5·π/4(34² − 20²)·25/1.5 = 74.22;
    // the cone of the two tension anchors 8.9·5·200^1.5 = 125.86 · (600·800)/(600²) / 1.5 = 111.88
    // against 88.66 (44.33 each): steel 0.724, the cone 0.793.
    ColumnBase j;
    j.axial = 200.0;
    j.moment = 40.0;
    j.shear = 30.0;
    const auto c = checkColumnBase(j);
    REQUIRE(c);
    const auto& a = c->anchorage;
    CHECK(a.NRds == Approx(61.25).epsilon(1e-6));
    CHECK(a.NRdp == Approx(74.22).epsilon(0.0005));
    CHECK(a.NRdc == Approx(111.88).epsilon(0.0005));
    CHECK(a.AcN == Approx(480000.0));
    CHECK(a.NEd1 == Approx(44.330).epsilon(0.0005));
    CHECK(a.VEdg == 0.0);  // friction 40 kN takes the 30
    CHECK(a.governs == "concrete cone");
    // Near the foundation's edges (150 mm both ways, 500 deep) with 80 kN of shear: the cone
    // 125.86·(450·500)/360000·0.85/1.5 = 44.58; 40 kN left after friction, 10 an anchor on
    // 44.10 (γMs 1.667); pry-out 2·125.86·(600·500)/360000·0.85/1.5 = 118.87; the edge: V0 =
    // 1.7·20^0.1155·200^0.0668·5·150^1.5 = 31.45 kN · (500·225)/(4.5·150²)·0.9/1.5 = 20.96.
    j.cx = 150.0;
    j.cy = 150.0;
    j.foundation = 500.0;
    j.shear = 80.0;
    const auto edge = checkColumnBase(j);
    const auto& e = edge->anchorage;
    CHECK(e.psiS == Approx(0.85));
    CHECK(e.NRdc == Approx(44.577).epsilon(0.0005));
    CHECK(e.VRds == Approx(44.10).epsilon(0.0005));
    CHECK(e.VRdcp == Approx(118.87).epsilon(0.0005));
    CHECK(e.VRdc == Approx(20.964).epsilon(0.0005));
    CHECK(e.VEd1 == Approx(10.0));
    CHECK(e.concrete == Approx(std::pow(88.66 / 44.577, 1.5) + std::pow(40.0 / 20.964, 1.5)).epsilon(0.0005));
    CHECK(edge->worst > 1.0);
    // The weak axis, anchors 240 apart on a 340 wide plate, Mz 10 kN·m: the tips' compression
    // 2·16.667·123.4·(54.2 + 54.2) = 445.87 kN at zC 100; with 200 kN both sides stay in
    // compression: Mj,Rd,z = (445.87 − 100)·200 = 69.17 kN·m; together 40/61.28 + 10/69.17 = 0.797.
    j.cx = j.cy = j.foundation = 0.0;
    j.shear = 30.0;
    j.momentZ = 10.0;
    j.wa = 240.0;
    j.bp = 340.0;
    const auto two = checkColumnBase(j);
    CHECK(two->FcRdZ == Approx(445.87).epsilon(0.0005));
    CHECK(two->zCz == Approx(100.0).epsilon(1e-6));
    CHECK(two->stateZ == "both in compression");
    CHECK(two->MjRdZ == Approx(69.173).epsilon(0.0005));
    CHECK(two->useBiaxial == Approx(40.0 / 61.277 + 10.0 / 69.173).epsilon(0.0005));
    // Its anchors: the 200 kN relieve the strong axis alone (44.33 an anchor), so Mz adds
    // 10000/220/2 = 22.73 to two of them: 67.06 in the corner (over the steel's 61.25), 134.11 on
    // the three pulled, whose squares cover 840·900 − 240·300 = 684000 mm², off centre
    // ψec 0.8573: 125.86·1.9·0.8573/1.5 = 136.68 kN.
    CHECK(two->anchorage.NEd1 == Approx(67.057).epsilon(0.0005));
    CHECK(two->anchorage.NEdg == Approx(134.114).epsilon(0.0005));
    CHECK(two->anchorage.AcN == Approx(684000.0));
    CHECK(two->anchorage.psiEc == Approx(0.85728).epsilon(0.0005));
    CHECK(two->anchorage.NRdc == Approx(136.676).epsilon(0.0005));
    CHECK(two->worst > 1.0);
    // Uplift with a weak-axis moment: all four pulled, the cones as one of 840 x 900 mm; the uplift
    // counted once: 12.5 each and 5000/220/2 = 11.36 more on two, ψec 0.8889.
    j.axial = -50.0;
    j.moment = 0.0;
    j.momentZ = 5.0;
    const auto lift = checkColumnBase(j);
    CHECK(lift->stateZ == "both in tension");
    CHECK(lift->anchorage.NEd1 == Approx(23.864).epsilon(0.0005));
    CHECK(lift->anchorage.NEdg == Approx(72.727).epsilon(0.0005));
    CHECK(lift->anchorage.AcN == Approx(756000.0));
    CHECK(lift->anchorage.NRdc == Approx(156.632).epsilon(0.0005));
}

namespace {
// The assembly of a joint built from its files: nothing fails, nothing runs into anything else;
// and it is noticed when a nut is pushed into the plates.
void checkModel(const JointModel& model, std::size_t pieces, const std::vector<std::string>& values = {}) {
    namespace fs = std::filesystem;
    const auto kernel = ctrl3d::geom::createKernel();
    const fs::path folder = fs::temp_directory_path() / "ctrl3d_joint_models";
    fs::remove_all(folder);
    std::string error;
    const std::string path = ctrl3d::io::writeJointModel(model, folder.string(), error);
    INFO(model.name << " " << error);
    REQUIRE_FALSE(path.empty());
    // A second one goes beside the first, not over it.
    CHECK(ctrl3d::io::writeJointModel(model, folder.string(), error) != path);
    Document assembly;
    REQUIRE(ctrl3d::io::load(path, assembly, error));
    CHECK(assembly.components().size() == pieces);
    if (!kernel->isExact()) return;
    ctrl3d::geom::AssemblyBuilder builder(*kernel, [](const std::string& file, Document& part, std::string& why) {
        return ctrl3d::io::load(file, part, why);
    });
    const auto pairs = [&] {
        const auto built = builder.build(assembly);
        CHECK(built.errors.empty());
        ctrl3d::geom::CollisionChecker checker;
        return checker.check(built.mesh, built.parts, assembly.components(), assembly.components(), {}, {}).size();
    };
    CHECK(pairs() == 0);
    for (Component each : assembly.components()) {
        if (each.name.rfind("Hex nut", 0) != 0) continue;
        each.placement = each.placement * Transform::translation(4.0, -8.0, 0.0);
        assembly.setComponent(each.id, each);
        CHECK(pairs() > 0);
        break;
    }
    // Its drawing: everything on the paper and drawn, each dimension at its model's edges.
    ctrl3d::geom::DrawingBuilder drawer(*kernel, [](const std::string& file, Document& part, std::string& why) {
        return ctrl3d::io::load(file, part, why);
    });
    const Document sheets = ctrl3d::geom::jointDrawing(drawer, model, path);
    const Drawing& drawing = sheets.drawing();
    const bool plates = std::any_of(model.parts.begin(), model.parts.end(), [](const JointPart& p) { return !p.plateFrom.empty(); });
    const bool bars = std::any_of(model.parts.begin(), model.parts.end(), [](const JointPart& p) { return p.bar; });
    CHECK(drawing.sheets.size() == (bars ? 3u : plates ? 2u : 1u));
    std::set<std::string> shown;
    for (std::size_t i = 0; i < drawing.sheets.size(); ++i) {
        const Sheet& sheet = drawing.sheets[i];
        const auto picture = drawer.draw(drawing, i);
        CHECK(picture.warnings.empty());
        CHECK(picture.views.size() == sheet.views.size());
        CHECK(picture.annotations.size() == sheet.annotations.size());
        const auto inside = [&](const std::array<double, 4>& b) {
            return b[0] > 0.0 && b[1] > 0.0 && b[2] < sheet.size()[0] && b[3] < sheet.size()[1];
        };
        for (const auto& [id, box] : picture.views) CHECK(inside(box));
        for (const auto& [id, box] : picture.annotations) CHECK(inside(box));
        for (const auto& lost : drawer.lostAnnotations(drawing, i)) {
            INFO("lost dimension " << dimensionText(*drawing.findAnnotation(lost.id), sheet.numbers()));
            CHECK(false);
        }
        for (const Annotation& each : sheet.annotations) {
            if (each.kind == AnnotationKind::Horizontal || each.kind == AnnotationKind::Vertical ||
                each.kind == AnnotationKind::Aligned || each.kind == AnnotationKind::Angle) shown.insert(dimensionText(each, sheet.numbers()));
            if (each.kind == AnnotationKind::Weld) shown.insert(each.weldArrow.size);
        }
    }
    for (const std::string& value : values) {
        INFO(value);
        CHECK(shown.count(value) == 1);
    }
    fs::remove_all(folder);
}
}  // namespace

TEST_CASE("Web angles are checked by EN 1993-1-8", "[joint]") {
    // IPE 300 on HEB 200, L 100 x 10, 3 M20 8.8 at 70, e1 40, z 60, g 55. By hand: Fv,Rd 94.08 kN a
    // plane; the web's bolts, V and V z on Σy² 9800: 2·94.08 / √((1/3)² + (60·70/9800)²) = 346.6 kN;
    // the web's bearing 146.2 kN: the least; the angles 2·220·10/1.27·235/√3 = 470.1 kN.
    CleatJoint j;
    j.angleSize = "100 x 10";
    j.z = 60.0;
    j.g = 55.0;
    j.shear = 100.0;
    const auto c = checkCleats(j);
    REQUIRE(c);
    CHECK(c->length == 220.0);
    CHECK(c->FvRd == Approx(94.08));
    CHECK(c->webBolts == Approx(346.56).epsilon(0.0002));
    CHECK(c->supportBolts == Approx(365.21).epsilon(0.0002));
    CHECK(c->webBearing == Approx(146.19).epsilon(0.0002));
    CHECK(c->angleBearingWeb == Approx(321.48).epsilon(0.0002));
    CHECK(c->angleBearingSupport == Approx(361.56).epsilon(0.0002));
    CHECK(c->columnBearing == Approx(577.08).epsilon(0.0002));
    CHECK(c->angleShear == Approx(470.06).epsilon(0.0002));
    CHECK(c->blockTearing == Approx(422.71).epsilon(0.0002));
    CHECK(c->angleBending == 0.0);
    CHECK(c->webShear == Approx(348.42).epsilon(0.0005));
    CHECK(c->VRd == c->webBearing);
    CHECK(c->governs == "bearing on the web");
    CHECK(c->use == Approx(100.0 / 146.19).epsilon(0.0005));
    // Two bolts, short angles: bending at the bolts counts, 2·10·120²/6·235/50 = 225.6 kN.
    j.bolts = 2;
    j.p1 = 60.0;
    j.e1 = 30.0;
    j.z = j.g = 50.0;
    const auto low = checkCleats(j);
    REQUIRE(low);
    CHECK(low->angleBending == Approx(225.6));
    CHECK(low->webBearing == Approx(57.07).epsilon(0.0005));
    CHECK(low->webBolts == Approx(193.62).epsilon(0.0002));
    // A bolt off its leg, off the beam's end, off the column's flange; not an angle.
    j.z = 95.0;
    CHECK_FALSE(checkCleats(j));
    j.z = 20.0;
    CHECK_FALSE(checkCleats(j));
    j = {};
    j.columnSize = "100";
    CHECK_FALSE(checkCleats(j));
    j = {};
    j.angleKind = ToolboxKind::IBeam;
    j.angleSize = "200";
    CHECK_FALSE(checkCleats(j));
}

TEST_CASE("a brace on its gusset", "[joint]") {
    // L 80 x 8, 3 M20 8.8 at 60 / 40, a gusset 10 mm in the corner at 45 degrees; worked out by hand.
    BraceJoint j;
    auto c = checkBrace(j);
    REQUIRE(c);
    CHECK(c->at.first == Catch::Approx(115.0));
    CHECK(c->at.onColumn == Catch::Approx(222.74).epsilon(1e-4));
    CHECK(c->at.onBeam == Catch::Approx(c->at.onColumn));
    CHECK(c->at.whitmore == Catch::Approx(138.56).epsilon(1e-4));
    CHECK(c->at.strut == Catch::Approx(68.81).epsilon(1e-3));
    CHECK(c->bolts == Catch::Approx(282.24).epsilon(1e-4));
    CHECK(c->braceBearing == Catch::Approx(221.67).epsilon(1e-4));
    CHECK(c->gussetBearing == Catch::Approx(261.82).epsilon(1e-4));
    CHECK(c->braceNet == Catch::Approx(156.81).epsilon(1e-4));   // 3.10.3, beta3 = 0.518
    CHECK(c->braceBlock == Catch::Approx(141.62).epsilon(1e-4));
    CHECK(c->gussetSection == Catch::Approx(302.13).epsilon(1e-4));
    CHECK(c->gussetBuckling == Catch::Approx(115.57).epsilon(1e-4));
    CHECK(c->columnWelds == Catch::Approx(566.53).epsilon(1e-4));
    CHECK(c->gussetEdge == Catch::Approx(389.01).epsilon(1e-4));
    CHECK(c->tension == Catch::Approx(c->braceBlock));
    CHECK(c->governsTension == "block tearing of the angle");
    CHECK(c->compression == Catch::Approx(c->gussetBuckling));
    j.force = 100.0;
    CHECK(checkBrace(j)->use == Catch::Approx(100.0 / 141.617).epsilon(1e-4));
    j.force = -100.0;
    CHECK(checkBrace(j)->use == Catch::Approx(100.0 / 115.57).epsilon(1e-4));
    // An angle on each side: the bolts in double shear, twice the angles, no bending from the lap.
    j.two = true;
    const auto two = checkBrace(j);
    CHECK(two->bolts == Catch::Approx(2.0 * c->bolts));
    CHECK(two->braceNet == Catch::Approx(2.0 * c->braceNet));
    CHECK(two->gussetBuckling > 2.0 * c->gussetBuckling);

    // A round tube with a tongue on a column at 35 degrees, pushed.
    BraceJoint t;
    t.braceKind = ToolboxKind::RoundTube;
    t.braceSize = "88.9 x 5";
    t.support = BraceSupport::Column;
    t.angle = 35.0;
    t.force = -60.0;
    c = checkBrace(t);
    REQUIRE(c);
    CHECK(c->at.tongueWidth == 110.0);
    CHECK(c->at.slot == 110.0);
    CHECK(c->at.onColumn == 240.0);
    CHECK(c->lag == Catch::Approx(1.0 - 88.9 / 3.14159265 / 110.0));
    CHECK(c->braceNet == Catch::Approx(232.54).epsilon(1e-4));
    CHECK(c->tongueSection == Catch::Approx(228.10).epsilon(1e-4));
    CHECK(c->tongueBuckling == Catch::Approx(84.93).epsilon(1e-4));
    CHECK(c->tongueWelds == Catch::Approx(339.20).epsilon(1e-4));
    CHECK(c->tubeWalls == Catch::Approx(298.49).epsilon(1e-4));
    CHECK(c->columnWelds == Catch::Approx(542.56).epsilon(1e-4));
    CHECK(c->columnWeb == Catch::Approx(498.5).epsilon(1e-3));
    CHECK(c->governsCompression == "the tongue plate in buckling");
    CHECK(c->beamWelds == 0.0);

    // The brace itself, 3 m between its nodes; worked out by hand. One angle by Annex BB.1.2:
    // 0.35 + 0.7 * 2.047 about v-v; by one bolt with its eccentricity.
    BraceJoint m;
    CHECK(checkBrace(m)->member == 0.0);
    m.length = 3000.0;
    m.force = -50.0;
    c = checkBrace(m);
    CHECK(c->memberSlenderness == Catch::Approx(1.783).epsilon(1e-3));
    CHECK(c->member == Catch::Approx(73.88).epsilon(1e-3));
    CHECK(c->compression == Catch::Approx(c->member));
    CHECK(c->governsCompression == "the brace in buckling");
    CHECK(c->use == Catch::Approx(50.0 / c->member));
    m.lengthFactor = 0.5;
    CHECK(checkBrace(m)->member > 1.5 * c->member);
    m.lengthFactor = 1.0;
    m.rows = 1;
    CHECK(checkBrace(m)->member == Catch::Approx(30.44).epsilon(1e-3));
    // Two L 100 x 10: one member with packs nearer than 15 iv = 293 mm, else each by itself.
    m = {};
    m.two = true;
    m.braceSize = "100 x 10";
    m.length = 3000.0;
    m.packs = 10;
    c = checkBrace(m);
    CHECK(c->member == Catch::Approx(508.2).epsilon(1e-3));
    CHECK(c->memberClause == "EN 1993-1-1 6.4.4");
    m.packs = 9;
    const auto loose = checkBrace(m);
    m.two = false;
    CHECK(loose->member == Catch::Approx(2.0 * checkBrace(m)->member));
    CHECK(loose->member < c->member);
    // A tube, the lap's moment by 6.61 and 6.62.
    m = {};
    m.braceKind = ToolboxKind::SquareTube;
    m.braceSize = "80 x 80 x 5";
    m.length = 3000.0;
    CHECK(checkBrace(m)->member == Catch::Approx(148.42).epsilon(1e-3));
    m.lengthFactor = 0.0;
    CHECK_FALSE(checkBrace(m));

    // Two crossing in a bay 6 x 4 m: half the length in its plane; out of it by what the other pulls.
    BraceJoint x;
    x.cross = true;
    x.force = -50.0;
    c = checkBrace(x);
    REQUIRE(c);
    CHECK(c->at.diagonal == Catch::Approx(7211.10).epsilon(1e-6));
    CHECK(c->lengthIn == Catch::Approx(3605.55).epsilon(1e-5));
    CHECK(c->lengthOut == Catch::Approx(5099.02).epsilon(1e-5));  // L sqrt(1/2)
    CHECK(c->member == Catch::Approx(32.95).epsilon(1e-3));
    CHECK(c->crossing == Catch::Approx(272.36).epsilon(1e-3));
    x.otherForce = 25.0;
    CHECK(checkBrace(x)->member == Catch::Approx(47.87).epsilon(1e-3));
    x.otherForce = 50.0;
    c = checkBrace(x);
    CHECK(c->lengthOut == Catch::Approx(3605.55).epsilon(1e-5));
    CHECK(c->member == Catch::Approx(56.69).epsilon(1e-3));
    x.otherForce = -25.0;  // both pushed: worse than alone
    CHECK(checkBrace(x)->member < 32.9);
    x.two = true;
    CHECK_FALSE(checkBrace(x));
    // Tubes, one interrupted: nothing but the other's pull holds the one that runs through.
    x = {};
    x.cross = true;
    x.braceKind = ToolboxKind::SquareTube;
    x.braceSize = "100 x 100 x 5";
    x.rows = x.columns = 2;
    x.bay = 5000.0;
    x.storey = 3500.0;
    x.force = -50.0;
    c = checkBrace(x);
    REQUIRE(c);
    CHECK(c->lengthOut == Catch::Approx(c->at.diagonal));
    CHECK(c->member == Catch::Approx(105.32).epsilon(1e-3));
    x.otherForce = 50.0;
    c = checkBrace(x);
    CHECK(c->member == Catch::Approx(239.55).epsilon(1e-3));
    CHECK(c->crossing == Catch::Approx(447.28).epsilon(1e-3));
    CHECK(c->governsCompression == "the centre plate in buckling");

    // The beam's joint in the corner: the same answer as on its own, with this beam, column and gap.
    BraceJoint held;
    held.force = 20.0;
    held.beamSize = "330";
    held.finPlate = FinPlateJoint{};
    held.finPlate->shear = 90.0;
    c = checkBrace(held);
    REQUIRE(c);
    FinPlateJoint alone;
    alone.beamSize = "330";
    CHECK(c->beamJoint == Catch::Approx(checkFinPlate(alone)->VRd));
    CHECK(c->use == Catch::Approx(90.0 / c->beamJoint));
    held.finPlate.reset();
    held.cleats = CleatJoint{};
    held.columnSize = "240";
    CleatJoint angles;
    angles.beamSize = "330";
    angles.columnSize = "240";
    CHECK(checkBrace(held)->beamJoint == Catch::Approx(checkCleats(angles)->VRd));
    held.gap = 60.0;  // the beam's end past its bolts
    CHECK(checkBrace(held)->use == 99.0);
    held.support = BraceSupport::Column;  // no beam there
    CHECK(checkBrace(held)->beamJoint == 0.0);
    CHECK(checkBrace(held)->use < 1.0);

    // By the shorter leg an unequal angle counts as an equal one of that leg.
    BraceJoint u;
    u.braceKind = ToolboxKind::UnequalAngle;
    u.braceSize = "100 x 75 x 8";
    const double byLong = checkBrace(u)->braceNet;
    u.longOnGusset = false;
    CHECK(checkBrace(u)->braceNet < byLong);
    // Refused: too flat for a corner, too steep, two lines on an angle, a size not made.
    j = {};
    j.angle = 10.0;
    CHECK_FALSE(checkBrace(j));
    j.support = BraceSupport::Column;
    CHECK(checkBrace(j));
    j.angle = 80.0;
    CHECK_FALSE(checkBrace(j));
    j = {};
    j.columns = 2;
    CHECK_FALSE(checkBrace(j));
    j = {};
    j.braceSize = "80 x 9";
    CHECK_FALSE(checkBrace(j));
    // The gusset holds every bolt with its edges, at any angle.
    for (double angle = 15.0; angle <= 75.0; angle += 5.0) {
        for (const bool tube : {false, true}) {
            BraceJoint a;
            a.angle = angle;
            if (tube) { a.braceKind = ToolboxKind::SquareTube; a.braceSize = "80 x 80 x 5"; a.columns = 2; }
            const auto g = braceGeometry(a);
            INFO(angle);
            REQUIRE(g);
            const double cosA = std::cos(angle * 3.14159265358979 / 180.0), sinA = std::sin(angle * 3.14159265358979 / 180.0);
            for (int i = 0; i < a.rows; ++i) {
                const double along = g->first + i * a.p1;
                CHECK((along * cosA >= 40.0 && along * sinA >= 40.0));
                for (std::size_t k = 0; k < g->gusset.size(); ++k) {
                    const Point2 p = g->gusset[k], q = g->gusset[(k + 1) % g->gusset.size()];
                    const double side = ((q.x - p.x) * (along * sinA - p.y) - (q.y - p.y) * (along * cosA - p.x)) / std::hypot(q.x - p.x, q.y - p.y);
                    CHECK(side >= 26.0);
                }
            }
        }
    }
}

TEST_CASE("The joints as solid models", "[joint]") {
    std::string error;
    EndPlateJoint end;
    end.innerRows = 2;
    // A rigid support: the beam alone, with a note.
    const auto alone = endPlateModel(end, 0.0, &error);
    REQUIRE(alone);
    CHECK(alone->parts.size() == 1);
    CHECK(alone->notes.size() == 1);
    // On a stiffened HEB 200: 3 rows and a shear row of two, each bolt with its nut and washer.
    end.column = true;
    end.columnSize = "200";
    end.stiffeners = true;
    end.webPlate = true;
    const auto onColumn = endPlateModel(end, 0.0, &error);
    REQUIRE(onColumn);
    checkModel(*onColumn, 2 + 3 * 8, {"15", "200", "90", "150", "400", "300", "a7", "a4", "a5"});
    // Grip 15 + 15, washer 3, nut 18, two pitches 5: 56 -> M20 x 60.
    CHECK(onColumn->parts[2].name == "Hex bolt ISO 4014 - M20 x 60 - 8.8");
    // Four rows below the flange run into the shear row.
    end.innerRows = 4;
    CHECK_FALSE(endPlateModel(end, 0.0, &error));
    CHECK(error.find("run into each other") != std::string::npos);

    const auto fin = finPlateModel({}, 0.0, &error);
    REQUIRE(fin);
    checkModel(*fin, 2 + 3 * 3, {"40", "70", "220", "50", "10", "300", "a5"});
    FinPlateJoint close;
    close.z = 30.0;
    CHECK_FALSE(finPlateModel(close, 0.0, &error));

    // Web angles: L 90 x 9 on both sides of the web, 3 bolts through it and 2 x 3 to the HEB 200.
    CleatJoint cleats;
    const auto angles = cleatModel(cleats, 0.0, &error);
    REQUIRE(angles);
    checkModel(*angles, 2 + 2 + 3 * 9, {"40", "70", "220", "55", "35", "10", "300", "107,1", "187,1"});
    // The longer leg on the web, then on the support; onto a support not known.
    cleats.angleKind = ToolboxKind::UnequalAngle;
    cleats.angleSize = "150 x 100 x 10";
    cleats.z = 80.0;
    const auto longWeb = cleatModel(cleats, 0.0, &error);
    REQUIRE(longWeb);
    checkModel(*longWeb, 2 + 2 + 3 * 9, {"80", "70", "207,1"});
    cleats.longOnBeam = false;
    cleats.z = 60.0;
    cleats.column = false;
    const auto longSupport = cleatModel(cleats, 0.0, &error);
    REQUIRE(longSupport);
    CHECK(longSupport->notes.size() == 1);
    checkModel(*longSupport, 1 + 2 + 3 * 3, {"60", "307,1"});
    // The web's washers on the angle's root: refused, and told by the check.
    cleats = {};
    cleats.angleSize = "120 x 12";
    cleats.g = 60.0;
    cleats.z = 43.0;
    CHECK_FALSE(cleatModel(cleats, 0.0, &error));
    CHECK(cleatClash(cleats) == error);
    const auto told = checkCleats(cleats)->notes;
    CHECK(std::find(told.begin(), told.end(), error) != told.end());

    // A brace in the corner: one angle, two (one the other's mirror), a tube with its tongue.
    BraceJoint brace;
    const auto one = braceModel(brace, 0.0, &error);
    REQUIRE(one);
    CHECK(one->name == "Brace L 80 x 8 on HEB 200");
    checkModel(*one, 4 + 3 * 3, {"40", "60", "75", "222,74", "45\xC2\xB0", "a5"});
    brace.two = true;
    const auto two = braceModel(brace, 0.0, &error);
    REQUIRE(two);
    checkModel(*two, 5 + 3 * 3, {"40", "60"});
    brace.braceKind = ToolboxKind::SquareTube;
    brace.braceSize = "80 x 80 x 5";
    brace.rows = 2;
    brace.columns = 2;
    const auto tongue = braceModel(brace, 0.0, &error);
    REQUIRE(tongue);
    checkModel(*tongue, 5 + 4 * 3, {"110", "95", "a4", "40", "60"});
    brace.braceKind = ToolboxKind::RoundTube;
    brace.braceSize = "88.9 x 5";
    brace.support = BraceSupport::Column;
    brace.angle = 35.0;
    const auto round = braceModel(brace, 0.0, &error);
    REQUIRE(round);
    checkModel(*round, 4 + 4 * 3, {"55\xC2\xB0", "a4", "a5"});
    brace.braceKind = ToolboxKind::SquareTube;
    brace.braceSize = "80 x 80 x 5";
    brace.support = BraceSupport::Unknown;
    brace.angle = 0.0;
    const auto wall = braceModel(brace, 0.0, &error);
    REQUIRE(wall);
    CHECK(wall->notes.size() == 1);
    checkModel(*wall, 3 + 4 * 3, {"60"});
    brace.bt = 85.0;
    brace.columns = 1;
    CHECK_FALSE(braceModel(brace, 0.0, &error));
    CHECK(braceClash(brace) == error);

    // Two braces crossing in a bay: angles past each other, one tube through the other's plate.
    BraceJoint cross;
    cross.cross = true;
    const auto angled = braceModel(cross, 0.0, &error);
    REQUIRE(angled);
    checkModel(*angled, 2 + 2 + 4 + 2 + 1 + 3 * 13, {"6000", "4000", "105", "a5"});
    cross.braceKind = ToolboxKind::SquareTube;
    cross.braceSize = "100 x 100 x 5";
    cross.rows = cross.columns = 2;
    cross.bay = 5000.0;
    cross.storey = 3500.0;
    const auto tubes = braceModel(cross, 0.0, &error);
    REQUIRE(tubes);
    checkModel(*tubes, 2 + 2 + 4 + 3 + 6 + 1 + 3 * 24, {"5000", "3500", "130"});
    cross.braceKind = ToolboxKind::RoundTube;
    cross.braceSize = "88.9 x 5";
    cross.columns = 1;
    cross.bay = 3000.0;
    cross.storey = 4500.0;
    const auto rounds = braceModel(cross, 0.0, &error);
    REQUIRE(rounds);
    checkModel(*rounds, 2 + 2 + 4 + 3 + 6 + 1 + 3 * 12, {"3000", "4500"});
    // The beams held by fin plates, by web angles: at every corner, their bolts among the others.
    BraceJoint held;
    held.cross = true;
    held.finPlate = FinPlateJoint{};
    const auto plated = braceModel(held, 0.0, &error);
    REQUIRE(plated);
    CHECK(plated->notes.empty());
    checkModel(*plated, 2 + 2 + 4 + 2 + 1 + 4 + 3 * (13 + 12), {"6000", "70", "220"});
    held.finPlate.reset();
    held.cleats = CleatJoint{};
    const auto angledBeams = braceModel(held, 0.0, &error);
    REQUIRE(angledBeams);
    checkModel(*angledBeams, 2 + 2 + 4 + 2 + 1 + 8 + 3 * (13 + 36), {"6000", "70", "220"});
    held.cross = false;
    const auto one1 = braceModel(held, 0.0, &error);
    REQUIRE(one1);
    checkModel(*one1, 4 + 2 + 3 * (3 + 9), {"70", "222,74"});
    held.cleats->bolts = 6;  // taller than the web
    CHECK_FALSE(braceModel(held, 0.0, &error));

    cross.braceKind = ToolboxKind::SquareTube;
    cross.braceSize = "50 x 50 x 5";
    CHECK_FALSE(braceModel(cross, 0.0, &error));
    CHECK(braceClash(cross) == error);

    BeamSplice splice;
    splice.webColumns = 2;
    const auto plain = beamSpliceModel(splice, 0.0, &error);
    REQUIRE(plain);
    checkModel(*plain, 2 + 2 + 2 + 3 * (24 + 12), {"450", "290", "70", "90", "30", "12"});
    splice.beamSize = "400";
    splice.wf = 100.0;
    splice.innerPlates = true;
    const auto inner = beamSpliceModel(splice, 0.0, &error);
    REQUIRE(inner);
    checkModel(*inner, 2 + 2 + 4 + 2 + 3 * (24 + 12));

    EndPlateJoint corner;
    corner.beamSize = "330";
    corner.columnSize = "240";
    corner.column = corner.stiffeners = corner.tipStiffeners = true;
    corner.haunchDepth = 300.0;
    corner.haunchLength = 800.0;
    corner.columnTop = 90.0;
    corner.cap = 12.0;
    corner.slope = 8.0;
    corner.innerRows = 2;
    const auto haunched = endPlateModel(corner, 0.0, &error);
    REQUIRE(haunched);
    checkModel(*haunched, 2 + 3 * 8, {"800", "300", "240", "90"});
    EndPlateJoint ridge = corner;
    ridge.ridge = true;
    ridge.shearRows = 2;
    const auto top = endPlateModel(ridge, 0.0, &error);
    REQUIRE(top);
    checkModel(*top, 2 + 3 * 10, {"800", "300"});
    ridge.haunchDepth = 0.0;
    ridge.innerRows = ridge.shearRows = 1;
    const auto unhaunched = endPlateModel(ridge, 0.0, &error);
    REQUIRE(unhaunched);
    checkModel(*unhaunched, 2 + 3 * 6);
    ColumnSplice stacked;
    const auto onIt = columnSpliceModel(stacked, 0.0, &error);
    REQUIRE(onIt);
    checkModel(*onIt, 2 + 2 + 2 + 3 * (16 + 4), {"300", "160", "70", "40", "120", "60", "35"});
    stacked.contact = false;
    stacked.lowerSize = "260";
    const auto packed = columnSpliceModel(stacked, 0.0, &error);
    REQUIRE(packed);
    CHECK(packed->notes.size() == 2);
    checkModel(*packed, 2 + 2 + 2 + 2 + 3 * (16 + 4), {"310", "10", "90"});
    stacked.upperKind = ToolboxKind::WideBeamA;  // a thinner web: packs there too
    stacked.lowerSize = "200";
    const auto both = columnSpliceModel(stacked, 0.0, &error);
    REQUIRE(both);
    checkModel(*both, 2 + 2 + 2 + 2 + 2 + 3 * (16 + 4));
    stacked = {};
    stacked.contact = false;
    stacked.innerPlates = true;
    const auto lined = columnSpliceModel(stacked, 0.0, &error);
    REQUIRE(lined);
    checkModel(*lined, 2 + 2 + 4 + 2 + 3 * (16 + 4));
    stacked.wf = 60.0;
    CHECK_FALSE(columnSpliceModel(stacked, 0.0, &error));
    CHECK(error == checkColumnSplice(stacked)->clash);
    stacked = {};
    stacked.endPlates = true;
    const auto onPlates = columnSpliceModel(stacked, 0.0, &error);
    REQUIRE(onPlates);
    checkModel(*onPlates, 2 + 3 * 4, {"20", "230", "110", "80", "a6", "a4"});

    ColumnBase base;
    const auto far = columnBaseModel(base, 0.0, &error);
    REQUIRE(far);
    CHECK(far->notes.size() == 1);
    checkModel(*far, 2 + 3 * 4);
    base.cx = 250.0;
    base.cy = 200.0;
    base.foundation = 500.0;
    const auto founded = columnBaseModel(base, 0.0, &error);
    REQUIRE(founded);
    checkModel(*founded, 3 + 3 * 4, {"25", "30", "200", "500", "300", "400", "800", "600", "50", "a8", "a5"});
    base.foundation = 200.0;  // shallower than the anchors
    CHECK_FALSE(columnBaseModel(base, 0.0, &error));
}

TEST_CASE("The calculation of a joint: its checks are the check's own, translated when asked", "[joint]") {
    const auto worstOf = [](const JointReport& report) {
        double worst = 0.0;
        for (const ReportCheck& check : report.checks) worst = std::max(worst, check.use);
        return worst;
    };
    BoltedJoint bolts;
    bolts.shear = 60.0;
    bolts.tension = 40.0;
    bolts.width = 60.0;
    FilletWeld weld;
    weld.force = 70.0;
    EndPlateJoint end;
    end.column = end.stiffeners = true;
    end.columnSize = "200";
    end.innerRows = 2;
    end.moment = 60.0;
    end.shear = 80.0;
    FinPlateJoint fin, finPushed;
    fin.shear = finPushed.shear = 100.0;
    fin.axial = 40.0;
    finPushed.axial = -50.0;
    finPushed.column = true;
    FinPlateJoint finGirder;
    finGirder.shear = 80.0;
    finGirder.axial = 40.0;
    finGirder.girder.on = true;
    CleatJoint cleats, cleatsPushed;
    CleatJoint cleatsGirder;
    cleatsGirder.shear = 80.0;
    cleatsGirder.girder.on = true;
    cleatsGirder.girder.size = "300";
    HeaderPlateJoint header, headerGirder;
    header.shear = headerGirder.shear = 80.0;
    header.axial = 40.0;
    headerGirder.axial = -20.0;
    headerGirder.girder.on = true;
    CleatJoint twoBeams = cleatsGirder;
    twoBeams.girder.both = true;
    twoBeams.girder.otherShear = 100.0;
    twoBeams.girder.otherAxial = 30.0;
    cleats.shear = cleatsPushed.shear = 100.0;
    cleats.axial = 60.0;
    cleatsPushed.axial = -60.0;
    BraceJoint brace, tube;
    brace.force = 120.0;
    tube.braceKind = ToolboxKind::RoundTube;
    tube.braceSize = "88.9 x 5";
    tube.support = BraceSupport::Column;
    tube.angle = 35.0;
    tube.rows = 1;
    tube.force = -20.0;
    tube.length = 4000.0;
    BraceJoint crossed, tubesCrossed;
    crossed.cross = tubesCrossed.cross = true;
    crossed.force = -20.0;
    tubesCrossed.braceKind = ToolboxKind::SquareTube;
    tubesCrossed.braceSize = "100 x 100 x 5";
    tubesCrossed.force = 100.0;
    tubesCrossed.tt = 8.0;
    tubesCrossed.finPlate = FinPlateJoint{};
    tubesCrossed.finPlate->shear = 100.0;
    crossed.cleats = CleatJoint{};
    crossed.cleats->shear = 80.0;
    crossed.cleats->axial = 30.0;
    BraceJoint single, pairs;
    single.rows = 1;
    single.length = pairs.length = 2500.0;
    single.force = pairs.force = -20.0;
    pairs.two = true;
    pairs.packs = 12;
    BeamSplice splice;
    splice.moment = 60.0;
    splice.shear = 90.0;
    ColumnBase base;
    base.axial = 200.0;
    base.moment = 40.0;
    base.momentZ = 10.0;
    base.shear = 60.0;
    base.cx = 250.0;
    base.cy = 200.0;
    base.foundation = 600.0;
    EndPlateJoint corner;
    corner.column = true;
    corner.columnSize = "240";
    corner.haunchDepth = 250.0;
    corner.haunchLength = 700.0;
    corner.columnTop = 90.0;
    corner.cap = 12.0;
    corner.slope = 5.0;
    corner.moment = 60.0;
    corner.axial = 20.0;
    EndPlateJoint ridge = corner;
    ridge.ridge = true;
    ridge.column = false;
    ridge.momentUp = 90.0;
    ridge.shearUp = 10.0;
    ridge.axialUp = -20.0;
    EndPlateJoint lifted = corner;
    lifted.momentUp = 80.0;
    ColumnSplice covered, plated;
    covered.axial = plated.axial = 500.0;
    covered.contact = false;
    covered.lowerSize = "260";
    covered.webRows = 2;
    plated.endPlates = true;
    plated.momentY = 60.0;
    plated.shearZ = 20.0;
    plated.length = 4000.0;
    const std::vector<std::pair<std::optional<JointReport>, double>> all = {
        {jointReport(corner), checkEndPlate(corner)->worst},
        {jointReport(ridge), checkEndPlate(ridge)->worst},     {jointReport(lifted), checkEndPlate(lifted)->worst},
        {jointReport(covered), checkColumnSplice(covered)->use}, {jointReport(plated), checkColumnSplice(plated)->use},
        {jointReport(bolts), checkBolts(bolts)->worst},       {jointReport(weld), checkWeld(weld)->use},
        {jointReport(end), checkEndPlate(end)->worst},        {jointReport(fin), checkFinPlate(fin)->use},
        {jointReport(cleats), checkCleats(cleats)->use},
        {jointReport(finGirder), checkFinPlate(finGirder)->use}, {jointReport(cleatsGirder), checkCleats(cleatsGirder)->use}, {jointReport(twoBeams), checkCleats(twoBeams)->use},
        {jointReport(header), checkHeaderPlate(header)->use}, {jointReport(headerGirder), checkHeaderPlate(headerGirder)->use},
        {jointReport(finPushed), checkFinPlate(finPushed)->use}, {jointReport(cleatsPushed), checkCleats(cleatsPushed)->use},
        {jointReport(brace), checkBrace(brace)->use},         {jointReport(tube), checkBrace(tube)->use},
        {jointReport(single), checkBrace(single)->use},       {jointReport(pairs), checkBrace(pairs)->use},
        {jointReport(crossed), checkBrace(crossed)->use},     {jointReport(tubesCrossed), checkBrace(tubesCrossed)->use},
        {jointReport(splice), checkBeamSplice(splice)->worst}, {jointReport(base), checkColumnBase(base)->worst}};
    for (const auto& [report, worst] : all) {
        REQUIRE(report);
        INFO(report->subtitle);
        // The worst of the checks shown is the answer given.
        CHECK(worstOf(*report) == Catch::Approx(worst).epsilon(1e-9));
        CHECK(report->worst == Catch::Approx(worst));
        CHECK(report->sections.size() >= 3);
        for (const ReportSection& section : report->sections)
            for (const ReportLine& line : section.lines) CHECK_FALSE(line.value.empty());
    }
    // Without shear the anchors' interaction does not count twice what pulls them.
    base.shear = 0.0;
    base.momentZ = 0.0;
    const auto still = checkColumnBase(base);
    CHECK(still->anchorage.concrete == 0.0);
    CHECK(still->anchorage.use == Catch::Approx(std::max({still->anchorage.betaNs, still->anchorage.betaNp, still->anchorage.betaNc})));

    // As a PDF: pages, no text past the paper's edges.
    for (const auto& [report, worst] : all) {
        const auto pages = ctrl3d::geom::jointReportPages(*report, {"A hall", "", "P. K.", "21.12.2026"});
        CHECK((pages.size() >= 1 && pages.size() <= 3));
        for (const auto& page : pages)
            for (const auto& item : page.items) {
                if (item.kind != ctrl3d::geom::DrawingItem::Kind::Text) continue;
                const double wide = ctrl3d::geom::textWidthOf(item.text, item.height);
                const double x = item.points[0][0] - (item.align == 2 ? wide : 0.0);
                INFO(item.text);
                CHECK((x >= 19.0 && x + wide <= 200.0 && item.points[0][1] > 5.0));
            }
        CHECK(ctrl3d::geom::drawingPdf(pages).rfind("%PDF", 0) == 0);
    }

    const Translate loud = [](const char* text) { return "<" + std::string(text) + ">"; };
    CHECK(jointNote("e1 under 1.2 d0 = 26.4 mm (Table 3.3)", loud) == "<e1 under 1.2 d0 = 26.4 mm (Table 3.3)>");
    CHECK(jointNote("flange: a throat under 3 mm (4.5.2)", loud) == "<flange: <a throat under 3 mm (4.5.2)>>");
    CHECK(jointNote("not a note", loud) == "not a note");
    // Every note a check gives is known to the translations.
    const auto known = [&](const std::vector<std::string>& notes) {
        for (const std::string& note : notes) {
            INFO(note);
            CHECK(jointNote(note, loud) != note);
        }
    };
    known(checkBolts(bolts)->notes);
    known(checkEndPlate(end)->notes);
    known(checkFinPlate(fin)->notes);
    known(checkCleats(cleats)->notes);
    known(checkBrace(brace)->notes);
    known(checkBrace(tube)->notes);
    known(checkBrace(single)->notes);
    known(checkBrace(crossed)->notes);
    known(checkBrace(tubesCrossed)->notes);
    known(checkBrace(pairs)->notes);
    pairs.packs = 0;
    known(checkBrace(pairs)->notes);
    known(checkBeamSplice(splice)->notes);
    known(checkColumnBase(base)->notes);
    known(checkEndPlate(corner)->notes);
    known(checkEndPlate(ridge)->notes);
    known(checkEndPlate(lifted)->notes);
    ridge.momentUp = ridge.shearUp = ridge.axialUp = 0.0;
    known(checkEndPlate(ridge)->notes);
    for (const auto& change : std::vector<void (*)(EndPlateJoint&)>{
             [](EndPlateJoint& e) { e.haunchLength = 200.0; }, [](EndPlateJoint& e) { e.columnTop = 50.0; }, [](EndPlateJoint& e) { e.shearRows = 3; },
             [](EndPlateJoint& e) { e.haunchDepth = 900.0; e.haunchLength = 2000.0; e.haunchTw = 5.0; }}) {
        EndPlateJoint other = corner;
        change(other);
        known(checkEndPlate(other)->notes);
    }
    known(checkColumnSplice(covered)->notes);
    known(checkColumnSplice(plated)->notes);
    for (const auto& change : std::vector<void (*)(ColumnSplice&)>{
             [](ColumnSplice&) {}, [](ColumnSplice& j) { j.wf = 170.0; }, [](ColumnSplice& j) { j.wf = 50.0; }, [](ColumnSplice& j) { j.we2 = 60.0; },
             [](ColumnSplice& j) { j.innerPlates = true; }, [](ColumnSplice& j) { j.contact = true; }, [](ColumnSplice& j) { j.length = 4000.0; j.axial = 1700.0; }, [](ColumnSplice& j) { j.length = 9000.0; j.axial = 1200.0; }, [](ColumnSplice& j) { j.lowerSize = "180"; }}) {
        ColumnSplice other = covered;
        change(other);
        known(checkColumnSplice(other)->notes);
        known(columnSpliceModel(other) ? columnSpliceModel(other)->notes : std::vector<std::string>());
    }
    ColumnUnderBeams pulled;
    pulled.above = -400.0;
    pulled.flangeA.shear = pulled.flangeB.shear = 50.0;
    known(checkColumnUnderBeams(pulled)->notes);

    // The parts' names and their features': all of them known, their numbers kept.
    std::string error;
    base.foundation = 600.0;
    splice.innerPlates = true;
    splice.beamSize = "400";
    splice.wf = 100.0;
    end.webPlate = true;
    for (auto model : {endPlateModel(end), finPlateModel(fin), cleatModel(cleats), braceModel(brace), braceModel(tube), braceModel(crossed), braceModel(tubesCrossed), beamSpliceModel(splice), columnBaseModel(base), columnSpliceModel(covered), columnSpliceModel(plated), endPlateModel(corner), endPlateModel(ridge)}) {
        REQUIRE(model);
        nameJoint(*model, loud);
        CHECK(model->name.find('<') != std::string::npos);
        for (const JointPart& part : model->parts) {
            INFO(part.name);
            CHECK(part.name.find('<') != std::string::npos);
            CHECK(part.part.name() == part.name);
            CHECK((part.remark.empty() || part.remark.find('<') != std::string::npos));
            for (const Feature& feature : part.part.features()) {
                INFO(feature.name);
                if (feature.type == FeatureType::Extrude || feature.type == FeatureType::Cut) CHECK(feature.name.find('<') != std::string::npos);
            }
        }
    }
    const Translate turned = [](const char* text) { return std::string(text) == "End plate %1 on %2" ? "%2: %1" : std::string(text); };
    auto model = endPlateModel(end);
    nameJoint(*model, turned);
    CHECK(model->name == "HEB 200: IPE 300");
    CHECK(jointNote("the bolt rows run into each other: 41.4 mm apart, 2.2 d0 is 48.4 mm", loud) ==
          "<the bolt rows run into each other: 41.4 mm apart, 2.2 d0 is 48.4 mm>");
}
