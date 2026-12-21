#include <cmath>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "ctrl3d/core/SteelJoint.h"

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
