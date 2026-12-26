#include <algorithm>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <set>
#include <sstream>

#include "ctrl3d/core/Bill.h"
#include "ctrl3d/core/JointReport.h"
#include "ctrl3d/core/NcFile.h"
#include "ctrl3d/core/PlaneFrame.h"
#include "ctrl3d/core/SteelAccess.h"
#include "ctrl3d/core/SteelBracing.h"
#include "ctrl3d/core/SteelCrane.h"
#include "ctrl3d/core/SteelCold.h"
#include "ctrl3d/core/SteelFire.h"
#include "ctrl3d/core/SteelFloor.h"
#include "ctrl3d/core/SteelFrame.h"
#include "ctrl3d/core/SteelHall.h"
#include "ctrl3d/core/SteelPurlin.h"
#include "ctrl3d/core/SteelStudy.h"
#include "ctrl3d/core/TubeJoint.h"
#include "ctrl3d/geom/AssemblyModel.h"
#include "ctrl3d/geom/Bill.h"
#include "ctrl3d/geom/Collision.h"
#include "ctrl3d/geom/JointDrawing.h"
#include "ctrl3d/geom/Model.h"
#include "ctrl3d/geom/NcExport.h"
#include "ctrl3d/io/DocumentFile.h"
#include "ctrl3d/io/JointFiles.h"
#include "ctrl3d/io/Xlsx.h"

using namespace ctrl3d::core;
using Catch::Approx;

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kE = 210000.0;

// A straight bar from (x0, y0) to (x1, y1) in so many pieces; its nodes.
std::vector<int> line(PlaneFrame& f, double x0, double y0, double x1, double y1, int pieces, double EI, double EA = 1e12, int from = -1) {
    std::vector<int> out;
    for (int i = 0; i <= pieces; ++i) {
        if (i == 0 && from >= 0) {
            out.push_back(from);
            continue;
        }
        out.push_back(static_cast<int>(f.nodes.size()));
        f.nodes.push_back({x0 + (x1 - x0) * i / pieces, y0 + (y1 - y0) * i / pieces});
    }
    for (int i = 0; i < pieces; ++i) f.bars.push_back({out[static_cast<std::size_t>(i)], out[static_cast<std::size_t>(i) + 1], EA, EI});
    return out;
}
}  // namespace

TEST_CASE("A plane frame against closed solutions", "[hall]") {
    const double EI = kE * 1e7, L = 4000.0;
    SECTION("a cantilever: P L³ / 3 E I at its tip, P L where it is held") {
        PlaneFrame f;
        const auto n = line(f, 0, 0, L, 0, 1, EI);
        f.nodes[0].holdX = f.nodes[0].holdY = f.nodes[0].holdTurn = true;
        FrameLoad load = f.noLoad();
        load.nodes[static_cast<std::size_t>(n[1])][1] = -1000.0;
        const auto r = f.solve(load);
        REQUIRE(r);
        CHECK(r->moves[1][1] == Approx(-1000.0 * L * L * L / 3.0 / EI));
        CHECK(r->reactions[0][1] == Approx(1000.0));
        CHECK(std::fabs(r->bars[0][0].M) == Approx(1000.0 * L));
        CHECK(std::fabs(r->bars[0][1].M) < 1e-3);
    }
    SECTION("a beam under an even load: q L² / 8 and 5 q L⁴ / 384 E I") {
        PlaneFrame f;
        line(f, 0, 0, L, 0, 4, EI);
        f.nodes[0].holdX = f.nodes[0].holdY = f.nodes[4].holdY = true;
        FrameLoad load = f.noLoad();
        for (auto& q : load.bars) q = {0.0, -5.0};
        const auto r = f.solve(load);
        REQUIRE(r);
        CHECK(r->moves[2][1] == Approx(-5.0 * 5.0 * std::pow(L, 4.0) / 384.0 / EI));
        // From left to right the right side is the lower one: pulled is +.
        CHECK(r->bars[1][1].M == Approx(5.0 * L * L / 8.0));
    }
    SECTION("a pinned portal pushed at its beam: half the push in each column, the sway by its strain energy") {
        const double h = 3000.0, span = 5000.0, Ic = 2e7, Ib = 5e7, H = 10000.0;
        PlaneFrame f;
        const auto a = line(f, 0, 0, 0, h, 1, kE * Ic);
        const auto b = line(f, 0, h, span, h, 1, kE * Ib, 1e12, a[1]);
        const auto c = line(f, span, h, span, 0, 1, kE * Ic, 1e12, b[1]);
        for (const int i : {a[0], c[1]}) f.nodes[static_cast<std::size_t>(i)].holdX = f.nodes[static_cast<std::size_t>(i)].holdY = true;
        FrameLoad load = f.noLoad();
        load.nodes[static_cast<std::size_t>(a[1])][0] = H;
        const auto r = f.solve(load);
        REQUIRE(r);
        CHECK(std::fabs(r->bars[0][1].M) == Approx(H * h / 2.0).epsilon(1e-4));
        CHECK(r->moves[static_cast<std::size_t>(a[1])][0] == Approx(H * h * h * h / 6.0 / kE / Ic + H * h * h * span / 12.0 / kE / Ib).epsilon(1e-4));
        CHECK(r->reactions[static_cast<std::size_t>(a[0])][1] == Approx(-H * h / span));
    }
    SECTION("Euler's columns, and a pressed beam bending more") {
        PlaneFrame f;
        line(f, 0, 0, L, 0, 8, EI);
        f.nodes[0].holdX = f.nodes[0].holdY = f.nodes[8].holdY = true;
        FrameLoad load = f.noLoad();
        const double N = 1e5;
        load.nodes[8][0] = -N;
        const auto r = f.solve(load);
        REQUIRE(r);
        const double Ncr = kPi * kPi * EI / L / L;
        CHECK(f.buckling(*r).value() == Approx(Ncr / N).epsilon(1e-3));
        // Held at one end alone: a quarter.
        PlaneFrame mast = f;
        mast.nodes[8].holdY = false;
        mast.nodes[0].holdTurn = true;
        CHECK(mast.buckling(*mast.solve(load)).value() == Approx(Ncr / 4.0 / N).epsilon(1e-3));
        // A load P in the middle: P L³ / 48 E I · 3 (tan u - u) / u³, u = L / 2 √(N / E I).
        load.nodes[8][0] = -0.4 * Ncr;
        load.nodes[4][1] = -1000.0;
        const auto second = f.solve(load, true);
        REQUIRE(second);
        const double u = L / 2.0 * std::sqrt(0.4 * Ncr / EI);
        CHECK(second->moves[4][1] == Approx(-1000.0 * L * L * L / 48.0 / EI * 3.0 * (std::tan(u) - u) / (u * u * u)).epsilon(2e-3));
        load.nodes[8][0] = -1.2 * Ncr;
        CHECK_FALSE(f.solve(load, true));
    }
    SECTION("a mechanism has no answer") {
        PlaneFrame f;
        line(f, 0, 0, L, 0, 2, EI);
        f.nodes[0].holdX = f.nodes[0].holdY = f.nodes[2].holdY = true;
        f.bars[0].hingeB = f.bars[1].hingeA = true;
        FrameLoad load = f.noLoad();
        load.nodes[1][1] = -1.0;
        CHECK_FALSE(f.solve(load));
    }
}

TEST_CASE("Snow and wind by EN 1991", "[hall]") {
    // Terrain II at 10 m: cr = 0.19 ln(10 / 0.05), Iv = 1 / ln(10 / 0.05); qp = (1 + 7 Iv) ½ ρ vm².
    const WindPressure w = windPressure(26.0, 2, 10000.0);
    const double cr = 0.19 * std::log(200.0), Iv = 1.0 / std::log(200.0);
    CHECK(w.cr == Approx(cr));
    CHECK(w.Iv == Approx(Iv));
    CHECK(w.qb == Approx(0.4225));
    CHECK(w.qp == Approx((1.0 + 7.0 * Iv) * 0.4225 * cr * cr));
    // Under zmin as at zmin; a town has less than the coast.
    CHECK(windPressure(26.0, 4, 3000.0).qp == Approx(windPressure(26.0, 4, 10000.0).qp));
    CHECK(windPressure(26.0, 0, 8000.0).qp > windPressure(26.0, 4, 8000.0).qp);
    CHECK(snowShape(6.0) == Approx(0.8));
    CHECK(snowShape(45.0) == Approx(0.4));
    CHECK(snowShape(60.0) == Approx(0.0));
    CHECK(duopitchAcross(5.0).low == std::array<double, 5>{-1.7, -1.2, -0.6, -0.6, -0.6});
    CHECK(duopitchAcross(15.0).high == std::array<double, 5>{0.2, 0.2, 0.2, 0.0, 0.0});
    CHECK(duopitchAcross(10.0).low[0] == Approx(-1.3));
    CHECK(duopitchAlong(5.0) == std::array<double, 4>{-1.6, -1.3, -0.7, -0.6});
}

TEST_CASE("A portal frame's statics", "[hall]") {
    // Two-hinged, without haunches, under an even load w: the corner's moment by the closed solution
    // (Kleinlogel): w L² (3 + 5 m) / 16 N, m = 1 + f / h, k = I2 h / I1 s, N = 2 (k + 1) + m + m (1 + 2 m).
    PortalFrame s;
    s.span = 30000.0, s.eaves = 6000.0, s.slope = 5.0, s.spacing = 7200.0, s.bays = 10;
    s.columnKind = ToolboxKind::IBeam, s.columnSize = "600", s.rafterSize = "500", s.grade = "S275";
    s.haunchDepth = 0.0, s.haunchLength = 0.0;
    s.roof = 0.30, s.wall = 0.0, s.services = 0.0, s.imposed = 0.0, s.snow = 0.772, s.wind = 0.0;
    const auto c = checkPortal(s);
    REQUIRE(c);
    const auto col = toolboxSection(s.columnKind, "600"), raf = toolboxSection(s.rafterKind, "500");
    const double cos = std::cos(5.0 * kPi / 180.0), f = 15.0 * std::tan(5.0 * kPi / 180.0), h = 6.0;
    const double k = raf->Iy / col->Iy * h / (15.0 / cos), m = 1.0 + f / h, N = 2.0 * (k + 1.0) + m + m * (1.0 + 2.0 * m);
    bool met = false;
    for (const FrameCombination& each : c->combinations) {
        if (each.service || each.name.rfind("1.35 G + 1.5 S1", 0) != 0) continue;
        met = true;
        const double all = 1.35 * (0.30 * 30.0 / cos * 7.2 + c->ownWeight) + 1.5 * 0.8 * 0.772 * 30.0 * 7.2;
        CHECK(each.baseLeft[1] + each.baseRight[1] == Approx(all).epsilon(0.005));
        CHECK(each.baseLeft[0] == Approx(each.baseRight[0]).epsilon(0.02));
        const double w = (all - 1.35 * 1.1 * 2.0 * col->mass * 9.81 * h / 1000.0) / 30.0;
        double most = 0.0;
        for (const FrameStation& at : each.stations) most = std::max(most, std::fabs(at.M));
        // Second order on the leaning frame adds a little.
        const double first = w * 900.0 * (3.0 + 5.0 * m) / 16.0 / N;
        CHECK(most > first);
        CHECK(most == Approx(first).epsilon(0.04));
    }
    CHECK(met);

    // The one the program starts with, and the lightest it finds.
    const PortalFrame d;
    const auto found = designPortal(d);
    REQUIRE(found);
    const auto check = checkPortal(*found);
    REQUIRE(check);
    CHECK(check->worst <= 1.0);
    const PortalJoints joints = portalJoints(*found, *check);
    CHECK(joints.useCorner <= 1.0);
    CHECK(joints.useRidge <= 1.0);
    CHECK(joints.useBase <= 1.0);
    // The joints carry what the frame gives them, each by its own check.
    CHECK(checkEndPlate(joints.corner)->worst == Approx(joints.useCorner).epsilon(1e-6));
    // Fixed bases sway less; more snow asks for more.
    PortalFrame fixed = *found, snowy = *found;
    fixed.fixedBase = true;
    CHECK(checkPortal(fixed)->sway < check->sway);
    snowy.snow = 3.0;
    CHECK(checkPortal(snowy)->worst > check->worst);
    // A crane's push and reactions.
    PortalFrame crane = *found;
    crane.crane = {4500.0, 400.0, 120.0, 40.0, 12.0, 0.0};
    CHECK(checkPortal(crane)->column.M > check->column.M);
    PortalFrame none;
    none.span = 1000.0;
    CHECK_FALSE(checkPortal(none));
    none = {};
    none.columnSize = "no";
    CHECK_FALSE(checkPortal(none));
}

TEST_CASE("Purlins, rails and bracing", "[hall]") {
    Purlin p;
    p.size = "180";
    const auto c = checkPurlin(p);
    REQUIRE(c);
    const auto v = toolboxSection(p.kind, p.size);
    for (const PurlinCase& each : c->cases) {
        INFO(each.name);
        // Simply supported: q L² / 8 and half the load on each frame.
        if (each.name.find("Q") == std::string::npos) CHECK(std::fabs(each.field) == Approx(std::fabs(each.qz) * 36.0 / 8.0).epsilon(1e-6));
        CHECK(each.shear >= std::fabs(each.qz) * 3.0 - 1e-6);
    }
    CHECK(c->own == Approx(v->mass * 9.81 / 1000.0));
    // Two spans deflect less, sag rods take most of what bends it down the slope.
    Purlin two = p, rods = p;
    two.spans = 2;
    rods.slope = p.slope = 15.0;
    const auto steep = checkPurlin(p);
    rods.sagRods = 1;
    CHECK(checkPurlin(two)->deflection < c->deflection);
    CHECK(checkPurlin(rods)->cases[0].across < 0.4 * steep->cases[0].across);
    Purlin rail;
    rail.rail = true;
    rail.kind = ToolboxKind::SquareTube;
    const auto best = designPurlin(rail);
    REQUIRE(best);
    CHECK(checkPurlin(*best)->worst <= 1.0);

    HallBracing b;
    const auto w = checkBracing(b);
    REQUIRE(w);
    REQUIRE(w->bars.size() >= 4);
    // The end panel's diagonal has the whole reaction in it: R · L / S (tension alone).
    const double panel = b.span / b.panels / std::cos(b.slope * kPi / 180.0);
    CHECK(w->bars[0].length == Approx(std::hypot(panel, b.spacing)).epsilon(0.01));
    CHECK(w->bars[0].force == Approx((w->reaction - (w->windLoad + w->steady) * panel / 2000.0) * w->bars[0].length / b.spacing).epsilon(0.35));
    // The wall's: what comes down over the cosine of its slope.
    CHECK(w->bars[2].force == Approx(w->wallForce * w->bars[2].length / b.spacing).epsilon(0.01));
    const auto good = designBracing(b);
    REQUIRE(good);
    CHECK(checkBracing(*good)->worst <= 1.0);
}

TEST_CASE("Joints of hollow sections and their truss", "[hall]") {
    // K, square, a gap of 25: 8.9 kn fy0 t0² √γ / sin θ · (b1 + b2 + h1 + h2) / 4 b0 (Table 7.10).
    TubeJoint j;
    j.gap = 25.0;
    j.chordForce = 100.0;                       // pulled: kn = 1
    const auto c = checkTubeJoint(j);
    REQUIRE(c);
    CHECK(c->beta == Approx(0.6));
    const double face = 8.9 * 355.0 * 25.0 * std::sqrt(100.0 / 2.0 / 5.0) / std::sin(kPi / 4.0) * 240.0 / 400.0 / 1000.0;
    CHECK(face == Approx(211.9).epsilon(0.001));
    CHECK(c->modes.front().resistance1 == Approx(face).epsilon(0.001));
    // e by EN 1993-1-8 (5.1b): (h1 / 2 sin + h2 / 2 sin + g) sin sin / sin(θ1 + θ2) - h0 / 2.
    CHECK(c->eccentricity == Approx((60.0 / std::sin(kPi / 4.0) + 25.0) * 0.5 - 50.0));
    // A weld as strong as the brace: a = t fy βw γM2 √2 / fu.
    CHECK(c->throat == Approx(4.0 * 355.0 / (510.0 / 0.9 / std::sqrt(2.0) / 1.25)).epsilon(0.05));
    j.chordForce = -400.0;
    CHECK(checkTubeJoint(j)->resistance1 < c->resistance1);

    TubeTruss t;
    const auto found = designTruss(t);
    REQUIRE(found);
    const auto r = checkTruss(*found);
    REQUIRE(r);
    CHECK(r->worst <= 1.0);
    CHECK(r->reaction == Approx(9.0 * 18.0 / 2.0));
    // The bottom chord in the middle, under the top node there: M / h.
    double pull = 0.0;
    for (const TrussBar& bar : r->bars)
        if (bar.role == "bottom") pull = std::max(pull, bar.force);
    CHECK(pull == Approx(9.0 * 18.0 * 18.0 / 8.0 / 1.5).epsilon(0.03));
    t.panels = 7;
    CHECK_FALSE(checkTruss(t));
}

TEST_CASE("A crane's runway", "[hall]") {
    CraneRunway r;
    const auto c = checkRunway(r);
    REQUIRE(c);
    // The wheel by the crab: half the bridge and what of the crab and load rests on this rail, on two wheels.
    const double share = (r.craneSpan - r.approach) / r.craneSpan;
    CHECK(c->wheelMost == Approx((r.bridge / 2.0 + (r.capacity + r.crab) * share) / 2.0));
    CHECK(c->phi2 == Approx(1.10 + 0.34 * 5.0 / 60.0));   // HC2
    // Two wheels c apart on a span L: P (L - c/2)² / 2 L, with the girder's own weight.
    const auto v = toolboxSection(r.kind, r.size);
    const double L = r.span / 1000.0, a = r.wheels / 1000.0;
    const double self = r.gammaG * (v->mass * 9.81 / 1000.0 + 78.5 * r.railHeight * r.railWidth / 1e6) * L * L / 8.0;
    CHECK(c->my == Approx(r.gammaQ * c->wheel * std::pow(L - a / 2.0, 2.0) / 2.0 / L + self).epsilon(0.03));
    CHECK(c->bracketMoment > 0.0);
    CraneRunway busy = r;
    busy.damage = 6;
    CHECK(checkRunway(busy)->useFatigue > c->useFatigue);
    const auto found = designRunway(r);
    REQUIRE(found);
    CHECK(checkRunway(*found)->worst <= 1.0);
}

TEST_CASE("A beam on a wall, stairs and a platform", "[hall]") {
    const WallPlate w;
    const auto c = checkWallPlate(w);
    REQUIRE(c);
    CHECK(c->moment == Approx(60.0 * (60.0 + 20.0) / 1000.0));
    // The pulls of the rows about the middle of what is pressed make the moment.
    const double over = (c->height - w.pitch) / 2.0;
    double made = 0.0;
    for (std::size_t i = 0; i < c->pulls.size(); ++i) made += 2.0 * c->pulls[i] * std::max(c->height - over - static_cast<double>(i) * w.pitch - c->pressed / 2.0, 0.0) / 1000.0;
    CHECK(made == Approx(c->moment).epsilon(1e-3));
    CHECK(c->VEd == Approx(15.0));
    WallPlate thin = w;
    thin.wall = 120.0;
    CHECK(checkWallPlate(thin)->worst > 1.0);

    SteelStairs s;
    const auto st = checkStairs(s);
    REQUIRE(st);
    CHECK(st->steps * st->riser == Approx(s.rise));
    CHECK(st->stride == Approx(2.0 * st->riser + st->going));
    CHECK(st->angle == Approx(std::atan2(st->riser, st->going) * 180.0 / kPi));
    CHECK(st->my == Approx((1.35 * st->dead + 1.5 * s.load * s.width / 2000.0) * std::pow(st->span / 1000.0, 2.0) / 8.0).epsilon(0.02));
    const auto better = designStairs(s);
    REQUIRE(better);
    CHECK(checkStairs(*better)->worst <= 1.0);

    SteelPlatform p;
    const auto good = designPlatform(p);
    REQUIRE(good);
    const auto pc = checkPlatform(*good);
    CHECK(pc->worst <= 1.0);
    // The columns have the whole floor on them.
    const double all = (1.35 * p.floor + 1.5 * p.load) * 18.0 + 1.35 * pc->mass * 9.81 / 1000.0;
    CHECK(4.0 * pc->columnForce == Approx(all).epsilon(0.03));
}

TEST_CASE("The hall's parts are checked with what the others give them", "[hall]") {
    SteelHall h;
    h.purlin.size = "180", h.rail.rail = true, h.rail.size = "160", h.rail.sagRods = 1;
    const auto found = designHall(h);
    REQUIRE(found);
    const auto c = checkHall(*found);
    REQUIRE(c);
    CHECK(c->worst <= 1.0);
    const SteelHall& whole = c->together;
    CHECK(whole.purlin.pitch == Approx(c->frame.purlinsAt[1] - c->frame.purlinsAt[0]));
    CHECK(whole.bracing.rafterMoment == Approx(c->frame.rafter.M));
    CHECK(c->railsAt.back() - c->railsAt.front() == Approx(5450.0));
    CHECK(c->steel > 7.0 * 2.0 * 6.0 * 60.0);
    CHECK(c->steel / (18.0 * 36.0) < 80.0);   // kg/m²
    // The frames carry what the bracing gives them, and that is what this bracing gives.
    CHECK(whole.frame.bracedColumn == Approx(c->bracing.columnMore / 1.5).epsilon(0.01));
    CHECK(whole.frame.bracedRafter > 0.0);
    CHECK(c->rounds < 8);
    // Each fly brace of a column has its rail.
    for (const int i : c->railHolds) CHECK(c->railsAt[static_cast<std::size_t>(i)] < c->frame.holdsColumn.back());
    CHECK(c->railHolds.size() + 1 == c->frame.holdsColumn.size());
    // Two posts at the thirds, at nodes of the roof's girder; their length to the rafter's underside.
    REQUIRE(c->posts.size() == 1);
    CHECK(c->posts[0].from == Approx(6000.0));
    CHECK(c->posts[0].width == Approx(6000.0));
    const auto raf = rolledDimensions(whole.frame.rafterKind, whole.frame.rafterSize);
    CHECK(c->posts[0].length == Approx(6000.0 + 6000.0 * std::tan(6.0 * kPi / 180.0) - raf->h / 2.0 / std::cos(6.0 * kPi / 180.0)));
    CHECK(whole.bracing.panels % 6 == 0);
}

TEST_CASE("Gable posts and fly braces by hand", "[hall]") {
    GablePost p;
    const auto c = checkGablePost(p);
    REQUIRE(c);
    // h/d = 7/36 < 0.25: D = +0.7, E = -0.3; the strip from 3 to 9 m from the corner lies in B (0.8 up to e = 14 m)
    // but for nothing of A (up to 2.8 m).
    CHECK(c->cpIn == Approx(0.7 + 0.3));
    CHECK(c->cpOut == Approx(-0.8 - 0.2));
    const double w = 1.5 * 1.0 * c->pressure.qp * 6.0;
    CHECK(c->wIn == Approx(w));
    CHECK(c->M == Approx(w * 6.2 * 6.2 / 8.0));
    CHECK(c->head == Approx(w * 3.1));
    CHECK(c->finMoment == Approx(c->head * 0.06));
    CHECK(c->boltRd == Approx(0.6 * 800.0 * 157.0 / 1.25 / 1000.0).epsilon(0.01));
    // By the corner the suction of A counts for its share.
    GablePost near = p;
    near.from = 2000.0, near.width = 2000.0;
    CHECK(checkGablePost(near)->cpOut == Approx(-(1.2 * 0.9 + 0.8 * 0.1) - 0.2));
    const auto found = designGablePost(p);
    REQUIRE(found);
    CHECK(checkGablePost(*found)->worst <= 1.0);

    FlyBrace b;
    const auto f = checkFlyBrace(b);
    REQUIRE(f);
    CHECK(f->hold == Approx(15.0));
    CHECK(f->force == Approx(15.0 * std::sqrt(2.0)));
    CHECK(f->length == Approx(480.0 * std::sqrt(2.0)));
    CHECK(f->purlinMoment == Approx(15.0 * 0.48 * (1.0 - 480.0 / 6000.0)));
    b.pressed = 2000.0;
    const auto more = designFlyBrace(b);
    REQUIRE(more);
    CHECK(checkFlyBrace(*more)->worst <= 1.0);
    CHECK(checkFlyBrace(b)->worst > 1.0);
}

TEST_CASE("Gates, doors and windows in the walls", "[hall]") {
    // By hand: a gate of 4 x 4 m in a cell of 6 m, its jambs from the ground to a rail at 5 m.
    Purlin rail;
    rail.rail = true, rail.size = "180", rail.pitch = 1200.0;
    const auto checked = checkPurlin(rail);
    REQUIRE(checked);
    HallOpenings all;
    HallOpening o;
    o.width = 4000.0, o.high = 4000.0, o.to = 5000.0;
    const auto c = checkOpening(o, all, rail, *checked);
    REQUIRE(c);
    double q = 0.0;
    for (const PurlinCase& each : checked->cases) q = std::max(q, std::fabs(each.qz));
    CHECK(c->wind == Approx(q / 1.2));
    CHECK(c->jambLoad == Approx(c->wind * 2.5));                 // (4 + 1) / 2 m of the wall
    CHECK(c->M == Approx(c->jambLoad * 25.0 / 8.0));
    CHECK(c->V == Approx(c->jambLoad * 2.5));
    CHECK(c->headerMoment == Approx(c->wind * 2.5 * 16.0 / 8.0));   // half of the leaf, half of the way to the rail
    CHECK(c->railMoment == Approx(q * 36.0 / 8.0 + c->V * 1.0));
    CHECK(c->boltForce == Approx(c->V / 2.0));
    HallOpening none = o;
    none.width = 6000.0;
    CHECK_FALSE(checkOpening(none, all, rail, *checked));
    none = o, none.to = 4000.0;
    CHECK_FALSE(checkOpening(none, all, rail, *checked));

    // In a hall: which rails stop, where the jambs end.
    SteelHall h;
    h.rail.rail = true, h.rail.size = "180";
    h.openings.windowWidth = 2400.0;
    const auto hall = checkHall(h);
    REQUIRE(hall);
    CHECK(hall->openingRefuses.empty());
    CHECK(hall->openings.size() == hall->openingChecks.size());
    int gates = 0, doors = 0, windows = 0;
    std::set<std::pair<int, int>> places;
    for (const HallOpening& each : hall->openings) {
        (each.kind == OpeningKind::Gate ? gates : each.kind == OpeningKind::Door ? doors : windows)++;
        CHECK(places.insert({static_cast<int>(each.side), each.cell}).second);   // one to a place
        const bool gable = each.side == HallSide::Start || each.side == HallSide::End;
        const auto rows = gable ? gableRows(h, *hall, each.cell) : hall->railsAt;
        REQUIRE(each.over >= 0);
        CHECK(each.to == Approx(rows[static_cast<std::size_t>(each.over)]));
        CHECK(each.to > each.high);
        for (const int i : each.cut) CHECK((rows[static_cast<std::size_t>(i)] < each.to && rows[static_cast<std::size_t>(i)] > each.from));
        if (each.kind == OpeningKind::Window) CHECK((each.under >= 0 && each.from < each.low));
        else CHECK((each.under == -1 && each.from == 0.0 && !each.cut.empty()));
        // Never in a braced bay: the end ones.
        if (!gable) CHECK((each.cell > 0 && each.cell < h.frame.bays - 1));
    }
    CHECK(gates == 1);
    CHECK(doors == 1);
    CHECK(windows == 2 * (h.frame.bays - 2) - 1);

    const auto refused = [&](auto change) {
        SteelHall other = h;
        change(other);
        const auto found = checkHall(other);
        REQUIRE(found);
        CHECK_FALSE(found->openingRefuses.empty());
        CHECK(found->worst > 1.0);
        CHECK(jointNote(found->openingRefuses, [](const char* text) { return "#" + std::string(text); })[0] == '#');
    };
    refused([](SteelHall& x) { x.openings.gateHeight = 9000.0; });
    refused([](SteelHall& x) { x.openings.gateWidth = 14000.0; });
    refused([](SteelHall& x) { x.openings.windowSill = 300.0; });
    refused([](SteelHall& x) { x.openings.jamb = "no"; });
    refused([](SteelHall& x) { x.gablePosts = 0; });
    refused([](SteelHall& x) { x.frame.bays = 2, x.openings.windowWidth = 0.0; });   // both bays are braced: no place for the door
}

TEST_CASE("A block under a column by hand", "[hall]") {
    Footing f;
    f.base.anchor = "M20", f.base.hef = 300.0;
    f.length = 1600.0, f.width = 1200.0, f.depth = 1000.0;
    f.loads = {{20.0, 100.0, 0.0}};
    const auto c = checkFooting(f);
    REQUIRE(c);
    CHECK(c->weight == Approx(24.0 * 1.6 * 1.2));
    CHECK(c->off == Approx(0.0));
    CHECK(c->pressure == Approx((100.0 + 1.35 * c->weight) / (1.6 * 1.2)));
    CHECK(c->useSlide == Approx(0.0));   // the floor's ties take it
    CHECK(c->slide == Approx(20.0));
    CHECK(c->given >= c->steel);
    // Without ties the thrust turns the block over its height and slides it, worst with the least load.
    f.tied = false;
    const auto free = checkFooting(f);
    REQUIRE(free);
    const double least = 100.0 + 0.9 * free->weight, lever = 1.0 + (f.base.grout + f.base.tp) / 1000.0;
    CHECK(free->off == Approx(20.0 * lever / least * 1000.0));
    CHECK(free->useOff == Approx(20.0 * lever / least / (1.6 / 3.0)));
    CHECK(free->useSlide == Approx(20.0 / (least * 0.45)));
    CHECK(free->pressure > c->pressure);
    // Wind that lifts it: held by nine tenths of its weight.
    f.tied = true, f.loads = {{5.0, -30.0, 0.0}};
    CHECK(checkFooting(f)->useLift == Approx(30.0 / (0.9 * c->weight)));
    f.loads = {{5.0, -60.0, 0.0}};
    CHECK(checkFooting(f)->worst > 1.0);
    const auto found = designFooting(f);
    REQUIRE(found);
    CHECK(checkFooting(*found)->worst <= 1.0);
    CHECK(found->length <= 2.0 * found->width);
    CHECK(0.9 * 24.0 * found->length * found->width * found->depth / 1e9 >= 60.0);
    f.width = 200.0;
    CHECK_FALSE(checkFooting(f));
}

TEST_CASE("Sheets over the ends of a steep hall's columns", "[hall]") {
    SteelHall h;
    h.frame.slope = 15.0;
    const auto found = designHall(h);
    REQUIRE(found);
    const auto c = checkHall(*found);
    REQUIRE(c);
    CHECK(c->worst <= 1.0);
    // The level end of the column under the roof at its outer flange, square to the roof.
    const auto col = rolledDimensions(found->frame.columnKind, found->frame.columnSize), purlin = rolledDimensions(found->purlin.kind, found->purlin.size);
    REQUIRE(col);
    REQUIRE(purlin);
    const double slope = 15.0 * kPi / 180.0;
    CHECK(c->purlinLeast > col->h * std::sin(slope));
    CHECK(purlin->h >= c->purlinLeast);
    // A lower one is refused.
    SteelHall low = *found;
    low.purlin.size = "120";
    const auto refused = checkHall(low);
    REQUIRE(refused);
    CHECK(refused->worst > 1.0);
}

TEST_CASE("The bracing's force along the hall down to the ground", "[hall]") {
    SteelHall h;
    const auto c = checkHall(h);
    REQUIRE(c);
    // By the diagonal: what it lifts and what it pulls along are as the wall's height to its bay.
    CHECK(c->together.frame.bracedFoot == Approx(c->bracing.wallForce / 1.5).epsilon(0.01));
    CHECK(c->columnBlock.along == Approx(1.5 * c->together.frame.bracedFoot).epsilon(0.01));
    for (const FrameCombination& each : c->frame.combinations)
        if (each.name.find('W') == std::string::npos) CHECK(each.foot == 0.0);
    REQUIRE(c->hold);
    CHECK(c->hold->force == Approx(c->columnBlock.along));
    CHECK(c->hold->all > 4.0 * c->hold->force - 0.1);
    // 0.9 · 0.3 of 24 kN/m³ over the whole plan.
    CHECK(c->hold->rubs == Approx(0.27 * 24.0 * h.floor.thickness / 1000.0 * h.frame.span * h.frame.bays * h.frame.spacing / 1e6));
    // Without the floor the block itself has to stand it.
    REQUIRE(c->columnFooting);
    Footing alone = *c->columnFooting;
    alone.held = false;
    const auto held = checkFooting(*c->columnFooting), free = checkFooting(alone);
    REQUIRE(held);
    REQUIRE(free);
    CHECK(free->offAcross > held->offAcross);
    CHECK(free->useOff > held->useOff);
    CHECK(free->useSlide > 0.0);
}

TEST_CASE("A base pushed both ways", "[hall]") {
    ColumnBase b;
    b.axial = 20.0, b.shear = 30.0, b.cx = 300.0, b.cy = 300.0, b.foundation = 800.0;
    const auto one = checkColumnBase(b);
    REQUIRE(one);
    b.shearZ = 40.0;
    const auto both = checkColumnBase(b);
    REQUIRE(both);
    CHECK(both->useShear == Approx(one->useShear * 50.0 / 30.0));
    CHECK(both->anchorage.VEdg == Approx(50.0 - both->friction));
    CHECK(both->anchorage.betaVc > one->anchorage.betaVc);
    // Across alone, as much on its own edge as the other way round on that one.
    b.shear = 0.0;
    const auto across = checkColumnBase(b);
    REQUIRE(across);
    CHECK(across->anchorage.betaVc > 0.0);
}

TEST_CASE("The frost strip between the blocks", "[hall]") {
    const FloorSlab floor;
    const EdgeStrip strip;
    const auto plain = checkEdge(strip, floor, 830.0, 5000.0, 0.0, 200.0), gate = checkEdge(strip, floor, 830.0, 5000.0, 4000.0, 200.0);
    REQUIRE(plain);
    REQUIRE(gate);
    CHECK(plain->wheel == 0.0);
    CHECK(plain->shear == 0.0);
    CHECK(gate->wheel == Approx(1.5 * 1.4 * 13.0));
    CHECK(gate->moment <= gate->wheel * 5.0 / 4.0 + 1e-9);
    CHECK(gate->use <= 1.0);
    CHECK(gate->given >= gate->steel);
    CHECK(gate->momentRd >= gate->moment);
    // The bars into both blocks, the hoops between their faces with 50 of cover.
    const auto bars = stripBars(strip, *gate, 4500.0);
    REQUIRE(bars.size() == 3);
    CHECK(bars[0].a == Approx(4500.0 + 2.0 * gate->anchorage));
    CHECK(bars[0].places.size() == static_cast<std::size_t>(2 * gate->bars));
    CHECK(bars[2].a == Approx(730.0));
    CHECK(bars[2].b == Approx(200.0));
    CHECK(bars[2].places.size() == 16);
    // The heaviest truck over a low strip: closer and thicker hoops.
    FloorSlab heavy;
    heavy.truck = 6, heavy.thickness = 560.0;
    const auto low = checkEdge(strip, heavy, 470.0, 5400.0, 4000.0, 200.0);
    REQUIRE(low);
    CHECK(low->use <= 1.0);
    CHECK(low->link == 10);
    CHECK_FALSE(checkEdge({true, 100.0}, floor, 830.0, 5000.0, 0.0, 200.0));
}

TEST_CASE("The rain off the hall's roof", "[hall]") {
    RoofDrain r;
    r.width = 9.0, r.to = 36.0;
    for (int k = 0; k <= 6; ++k) r.frames.push_back(6.0 * k);
    r.pipes = 1;
    const auto one = designRoofDrain(r);
    REQUIRE(one);
    CHECK(one->at == std::vector<int>{3});
    CHECK(one->run == Approx(18.0));
    CHECK(one->gutterFlow == Approx(0.03 * 9.0 * 18.0));
    CHECK(one->pipeFlow == Approx(0.03 * 9.0 * 36.0));
    // Half round, by hand: 0.9 FL 2.78e-5 A^1.25.
    const double area = kPi * one->across * one->across / 8.0, slim = 18000.0 / (one->across / 2.0);
    CHECK(one->lengthFactor == Approx(1.0 - 0.2 * (slim - 50.0) / 150.0));
    CHECK(one->gutterRd == Approx(0.9 * one->lengthFactor * 2.78e-5 * std::pow(area, 1.25)));
    CHECK(one->funnel * one->funnel >= 2.0 * one->pipe * one->pipe - 1.0);
    // A pipe of 100 mm takes 10.7 l/s a third full (EN 12056-3 Table 8).
    r.pipes = 2, r.rain = 0.055;
    const auto two = designRoofDrain(r);
    REQUIRE(two);
    CHECK(two->at.size() == 2);
    if (two->pipe == 100) CHECK(two->pipeRd == Approx(10.7).epsilon(0.01));
    CHECK(two->worst <= 1.0);
    // Found by itself: with more rain no fewer.
    r.pipes = 0, r.rain = 0.03;
    const auto few = designRoofDrain(r);
    r.rain = 0.08;
    const auto more = designRoofDrain(r);
    REQUIRE((few && more));
    CHECK(more->at.size() >= few->at.size());
    CHECK(std::set<int>(more->at.begin(), more->at.end()).size() == more->at.size());
    r.frames.clear();
    CHECK_FALSE(designRoofDrain(r));
}

TEST_CASE("The floor under a truck and its ties", "[hall]") {
    FloorSlab f;
    f.truck = 2;
    const auto c = checkFloor(f, 18000.0, 6000.0, 6);
    REQUIRE(c);
    CHECK(c->wheel == Approx(1.5 * 1.4 * 20.0));
    // Westergaard by hand: h 200, E 31476, k 0.05, a wheel on 200 x 200.
    CHECK(c->stiffness == Approx(813.0).epsilon(0.005));
    const double b = std::sqrt(1.6 * 40000.0 / kPi + 40000.0) - 135.0;
    CHECK(c->inside == Approx(0.316 * 42000.0 / 40000.0 * (4.0 * std::log10(c->stiffness / b) + 1.069)));
    CHECK(c->fctd == Approx(1.4 * 0.7 * 0.3 * std::pow(25.0, 2.0 / 3.0) / 1.5));
    CHECK(c->across == 3);
    CHECK(c->along == 6);
    CHECK(c->given >= c->steel);
    FloorSlab thick = f;
    thick.thickness = 260.0;
    CHECK(checkFloor(thick, 18000.0, 6000.0, 6)->edge < c->edge);
    f.truck = 0;
    CHECK(checkFloor(f, 18000.0, 6000.0, 6)->wheel == 0.0);
    f.thickness = 50.0;
    CHECK_FALSE(checkFloor(f, 18000.0, 6000.0, 6));

    // 53.9 kN in two bars of 12: 238 N/mm²; fbd = 2.25 · 0.7 · 1.2 = 1.89.
    const auto t = designTie(53.9, 18000.0, 1000.0, "C25/30");
    REQUIRE(t);
    CHECK(t->bars == 2);
    CHECK(t->d == 12);
    CHECK(t->stress == Approx(53900.0 / (2.0 * kPi * 36.0)));
    const double fbd = 2.25 * 0.7 * 0.7 * 0.3 * std::pow(25.0, 2.0 / 3.0) / 1.5;
    CHECK(t->anchorage == Approx(std::max(0.7 * 3.0 * t->stress / fbd, 0.3 * 3.0 * 500.0 / 1.15 / fbd)));
    CHECK(t->stretch == Approx(t->stress / 1.5 / 200000.0 * 18000.0));
    CHECK(designTie(300.0, 18000.0, 1000.0, "C25/30")->bars * designTie(300.0, 18000.0, 1000.0, "C25/30")->d > 2 * 12);
    CHECK_FALSE(designTie(53.9, 18000.0, 100.0, "C25/30"));   // no room to hold it
    const auto l = designLoop(25.9, "C25/30");
    REQUIRE(l);
    CHECK(l->leg >= 1000.0);
}

TEST_CASE("The bars of a block", "[hall]") {
    // A U of 12: outside 1000 x 500, bent round 2.5 d to its middle.
    Rebar u{BarShape::U, 12, 1000.0, 500.0, {{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0}}};
    CHECK(u.cut() == Approx(988.0 + 2.0 * 494.0 - 4.0 * 30.0 + kPi * 30.0));
    CHECK(u.mass() == Approx(u.cut() / 1000.0 * 0.888).epsilon(0.002));
    Footing f;
    f.base.anchor = "M20", f.base.hef = 300.0;
    f.length = 1800.0, f.width = 1200.0;
    f.loads = {{20.0, 100.0, 0.0}};
    const auto c = checkFooting(f);
    REQUIRE(c);
    const auto bars = blockBars(f, *c, 70.0);
    CHECK(bars.size() == 5);
    std::set<std::string> names;
    double across = 0.0;
    for (const Rebar& each : bars) {
        CHECK(names.insert(each.name()).second);
        CHECK_FALSE(each.places.empty());
        CHECK(each.cut() > 0.0);
        // Inside its cover.
        CHECK(each.a <= f.length - 99.0);
        if (each.shape == BarShape::U && each.a > 1500.0) across = static_cast<double>(each.places.size());
        for (const auto& m : each.places) CHECK((std::fabs(m[3]) < f.length / 2.0 - 50.0 && m[7] < -50.0 && m[7] > -f.depth && std::fabs(m[11]) < f.width / 2.0 - 50.0));
    }
    // As many as the mesh asks for over the width between the outer ones.
    CHECK((across - 1.0) * c->pitch >= f.width - 2.0 * (50.0 + 10.0 + 2.0 * c->bar) - c->pitch);
    // A square one has fewer kinds, as many bars.
    f.length = f.width = 1500.0;
    const auto square = blockBars(f, *checkFooting(f), 70.0);
    CHECK(square.size() < 5);
}

TEST_CASE("The bracing's force in the frame of its bay", "[hall]") {
    PortalFrame f;
    const auto plain = checkPortal(f);
    REQUIRE(plain);
    f.bracedColumn = 40.0;
    const auto more = checkPortal(f);
    REQUIRE(more);
    CHECK(more->cases.size() == plain->cases.size() + 4);
    // Lifted: the base's pull grows by as much, times 1.5.
    const auto lift = [](const PortalCheck& c) {
        double least = 1e9;
        for (const FrameCombination& each : c.combinations)
            if (!each.service) least = std::min(least, each.stations.front().N);
        return least;
    };
    CHECK(lift(*plain) - lift(*more) > 0.0);
    // Once it decides, every kN of it is 1.5 more of pull.
    f.bracedColumn = 80.0;
    const auto twice = checkPortal(f);
    REQUIRE(twice);
    CHECK(lift(*more) - lift(*twice) == Approx(60.0).epsilon(0.01));
}

TEST_CASE("A slanted tube rolled out flat", "[hall]") {
    const auto kernel = ctrl3d::geom::createKernel();
    if (!kernel->isExact()) return;
    // CHS 60.3 x 4 along Z, its end cut at 30°: the cut's edge is a sine of r tan 30°.
    Document part(DocumentType::Part, "tube");
    const auto profile = toolboxPart(Standard::Iso, ToolboxKind::RoundTube, "60.3 x 4", 0.0);
    REQUIRE(profile);
    Sketch ring;
    for (const Feature& each : profile->features())
        if (each.sketch) ring = *each.sketch;
    ring.frame = SketchFrame{{0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    const auto add = [&](FeatureType type, Sketch sketch, double depth, const char* name) {
        Feature drawn, made;
        drawn.type = FeatureType::Sketch, drawn.sketch = std::move(sketch);
        made.type = type, made.name = name, made.sketches = {part.addFeature(std::move(drawn))}, made.params = {{"depth", depth}};
        part.addFeature(std::move(made));
    };
    add(FeatureType::Extrude, ring, 500.0, "Tube");
    Sketch wedge;   // in the plane of X and Z, cut both ways along Y
    wedge.frame = SketchFrame{{0, 100, 0}, {0, 0, 1}, {1, 0, 0}, {0, 1, 0}};
    const double t = std::tan(kPi / 6.0);
    const std::vector<Point2> corners = {{400.0 - 100.0 * t, -100.0}, {900.0, -100.0}, {900.0, 100.0}, {400.0 + 100.0 * t, 100.0}};
    for (std::size_t i = 0; i < 4; ++i) wedge.lines.push_back({corners[i], corners[(i + 1) % 4]});
    add(FeatureType::Cut, wedge, 200.0, "Slant");
    ctrl3d::geom::NcJob job;
    ctrl3d::geom::addNc(job, *kernel, part, "tube", "S235", 3);
    ctrl3d::geom::sortNc(job, "test");
    CHECK(job.left.empty());
    REQUIRE(job.tubes.size() == 1);
    const auto& tube = job.tubes[0];
    CHECK(tube.quantity == 3);
    CHECK(tube.diameter == Approx(60.3));
    const double r = 60.3 / 2.0 - 0.4;   // a tenth of the wall in
    CHECK(tube.length == Approx(400.0 + r * t).margin(0.2));
    const std::size_t n = tube.start.size() - 1;
    CHECK(tube.start.back().x == Approx(kPi * 60.3));
    double high = 0.0, low = 1e9;
    for (std::size_t i = 0; i < n; ++i) {
        CHECK(tube.start[i].y == Approx(0.0).margin(0.01));
        high = std::max(high, tube.stop[i].y), low = std::min(low, tube.stop[i].y);
        // Opposite lines are as much over the middle as under it.
        CHECK(tube.stop[i].y + tube.stop[(i + n / 2) % n].y == Approx(800.0).margin(0.1));
    }
    CHECK(high - low == Approx(2.0 * r * t).margin(0.2));
    CHECK(ctrl3d::geom::templateDxf(tube).find("POLYLINE") != std::string::npos);
}

TEST_CASE("Every study: its fields, its report, its texts", "[hall]") {
    const Translate marked = [](const char* text) { return "#" + std::string(text); };
    std::set<std::string> ids;
    for (const auto& study : steelStudies()) {
        INFO(study->id());
        CHECK(ids.insert(study->id()).second);
        std::set<std::string> fields;
        for (const SteelField& f : study->fields()) {
            INFO(f.id);
            CHECK(fields.insert(f.id).second);
            // Each value written and read back is itself.
            const std::string text = fieldText(f);
            CHECK(setField(f, text));
            CHECK(fieldText(f) == text);
            CHECK_FALSE(setField(f, "nonsense"));
            CHECK(fieldText(f) == text);
        }
        const auto plain = study->report(), told = study->report(marked);
        REQUIRE(plain);
        REQUIRE(told);
        CHECK_FALSE(plain->checks.empty());
        CHECK(plain->checks.size() == told->checks.size());
        double worst = 0.0;
        for (const ReportCheck& each : plain->checks) worst = std::max(worst, each.use);
        CHECK(plain->worst >= worst - 0.02);
        for (const std::string& note : told->notes) {
            INFO(note);
            CHECK(note[0] == '#');
        }
        for (const ReportSection& s : told->sections) {
            INFO(s.heading);
            CHECK(s.heading[0] == '#');
        }
        if (study->canDesign()) {
            CHECK(study->design());
            CHECK(study->report()->worst <= 1.0);
        }
    }
    CHECK(ids.size() >= 11);
    // Names as people write them.
    const auto all = steelStudies();
    for (const auto& study : all)
        for (const SteelField& f : study->fields())
            if (std::string(study->id()) == "portal_frame" && f.id == "rafter") {
                CHECK(setField(f, "ipe400"));
                CHECK(fieldText(f) == "IPE 400");
            }
}

TEST_CASE("An NC file and its reading", "[hall][nc]") {
    // Every profile of the toolbox is known again by its sketch.
    int profiles = 0;
    for (const ToolboxEntry& entry : toolboxKinds()) {
        if (!entry.sketchOnly) continue;
        for (const std::string& size : toolboxSizes(entry.kind)) {
            const auto part = toolboxPart(Standard::Iso, entry.kind, size, 0.0);
            for (const Feature& each : part->features()) {
                if (!each.sketch) continue;
                const auto found = profileOfSketch(*each.sketch);
                INFO(entry.id << " " << size);
                REQUIRE(found);
                // Cold and hot formed tubes may be drawn alike.
                CHECK(found->second == size);
                ++profiles;
                break;
            }
        }
    }
    CHECK(profiles > 200);
    NcPiece p;
    p.order = "Hall", p.name = "B1", p.grade = "S355", p.quantity = 4, p.profile = "IPE300", p.code = "I", p.remark = "a beam";
    p.length = 6000.0, p.height = 300.0, p.width = 150.0, p.flange = 10.7, p.web = 7.1, p.radius = 15.0, p.mass = 42.2, p.surface = 1.16;
    p.holes = {{'v', 60.0, 80.0, 22.0}, {'o', 100.0, 35.0, 18.0}};
    p.contours = {{'v', false, {{0, 0, 0}, {6000, 0, 0}, {6000, 300, 0}, {100, 300, 0}, {100, 270, -10}, {90, 260, 0}, {0, 260, 0}}}, {'v', true, {{500, 100, 0}, {600, 100, 25}, {600, 150, 0}, {500, 150, 25}}}};
    std::string error;
    const auto back = ncFrom(ncText(p), &error);
    INFO(error);
    REQUIRE(back);
    CHECK(ncText(*back) == ncText(p));
    CHECK(back->quantity == 4);
    CHECK(back->holes.size() == 2);
    CHECK(back->contours[1].inner);
    CHECK(back->contours[0].points.size() == 7);
    CHECK(back->contours[0].points[4].r == -10.0);
    // What is cut off: the notch 100 x 40 less 10 x 10 with a quarter circle filled, a slot, two holes.
    const double notch = 100.0 * 40.0 - (10.0 * 10.0 - (100.0 - kPi * 25.0)) + 0.0;
    const double slot = 100.0 * 50.0 + kPi * 625.0;
    const double gone = (notch + slot + kPi / 4.0 * 484.0) * 7.1 + kPi / 4.0 * 324.0 * 10.7;
    CHECK(ncWeight(p) == Approx(42.2 * 6.0 - gone * 7.85e-6).epsilon(2e-4));
    CHECK_FALSE(ncFrom("nothing"));
    CHECK_FALSE(ncFrom(ncText(p).substr(0, 500)));
}

namespace {
// A model built from its files: nothing fails, nothing runs into anything else, its drawing holds,
// and its NC files weigh what the solids do.
void checkHallModel(const JointModel& model, bool drawn = true) {
    namespace fs = std::filesystem;
    INFO(model.name);
    const Translate marked = [](const char* text) { return "#" + std::string(text); };
    for (const std::string& note : model.notes) {
        INFO(note);
        CHECK(jointNote(note, marked)[0] == '#');
    }
    std::set<std::string> names;
    std::size_t pieces = 0;
    for (const JointPart& part : model.parts) {
        INFO(part.name);
        CHECK(names.insert(part.name).second);   // each is a file of its own
        if (part.places.empty()) CHECK_FALSE((part.plateFrom.empty() || part.remark.empty()));   // a plate of another part, drawn alone
        pieces += part.places.size();
        // Every bar of it is on the workshop's sheet; the frost strip's are drawn once, with its longest piece.
        if (part.bar && model.name.find("Reinforcement of the frost strip") != 0) CHECK_FALSE(part.plateFrom.empty());
        const auto is = [&](const char* what) { return part.name.find(what) != std::string::npos; };
        if (model.name.find("Bracing") == std::string::npos && (is(" column") || is(" rafter") || is(" purlin") || is(" rail") || is(" post") || is(" strut")) && !is("Foundation") && !is("knee") && !is("plate") && !is("Grout")) CHECK(part.bar);
    }
    {
        // Every name can be said in another language.
        JointModel told = model;
        nameJoint(told, marked);
        CHECK(told.name[0] == '#');
        CHECK(told.bars[0] == '#');
        if (!told.drawnAs.empty()) CHECK(std::any_of(told.also.begin(), told.also.end(), [&](const JointModel& m) { return m.name == told.drawnAs; }));
        CHECK(told.plates[0] == '#');
        for (std::size_t i = 0; i < told.parts.size(); ++i) {
            INFO(model.parts[i].name);
            CHECK(told.parts[i].name.find('#') != std::string::npos);
            for (const Feature& each : told.parts[i].part.features()) {
                if (each.type != FeatureType::Extrude && each.type != FeatureType::Cut) continue;
                INFO(each.name);
                CHECK(each.name.find('#') != std::string::npos);
            }
        }
    }
    const auto kernel = ctrl3d::geom::createKernel();
    if (!kernel->isExact()) return;
    const fs::path folder = fs::temp_directory_path() / "ctrl3d_hall_models";
    fs::remove_all(folder);
    std::string error;
    const std::string path = ctrl3d::io::writeJointModel(model, folder.string(), error);
    INFO(error);
    REQUIRE_FALSE(path.empty());
    Document assembly;
    REQUIRE(ctrl3d::io::load(path, assembly, error));
    CHECK(assembly.components().size() == pieces);
    const auto load = [](const std::string& file, Document& part, std::string& why) { return ctrl3d::io::load(file, part, why); };
    ctrl3d::geom::AssemblyBuilder builder(*kernel, load);
    const auto built = builder.build(assembly);
    CHECK(built.errors.empty());
    ctrl3d::geom::CollisionChecker checker;
    for (const auto& pair : checker.check(built.mesh, built.parts, assembly.components(), assembly.components(), {}, {})) {
        INFO(assembly.findComponent(pair.a)->name << " in " << assembly.findComponent(pair.b)->name);
        CHECK(false);
    }
    if (drawn) {
        ctrl3d::geom::DrawingBuilder drawer(*kernel, load);
        const Document sheets = ctrl3d::geom::jointDrawing(drawer, model, path);
        for (std::size_t i = 0; i < sheets.drawing().sheets.size(); ++i) {
            const auto picture = drawer.draw(sheets.drawing(), i);
            CHECK(picture.warnings.empty());
            for (const auto& lost : drawer.lostAnnotations(sheets.drawing(), i)) {
                INFO(sheets.drawing().sheets[i].name << " lost " << dimensionText(*sheets.drawing().findAnnotation(lost.id), sheets.drawing().sheets[i].numbers()));
                CHECK(false);
            }
        }
    }
    const ctrl3d::geom::NcJob job = ctrl3d::geom::ncJob(*kernel, model);
    CHECK(job.pieces.empty() == (model.name.find("Floor") == 0 || model.name.find("Reinforcement") == 0));   // bars for concrete are no steel plates
    for (const std::string& each : job.left) {
        INFO(each);
        CHECK(false);   // nothing without a file
    }
    for (const NcPiece& each : job.pieces) {
        const auto back = ncFrom(ncText(each), &error);
        REQUIRE(back);
        CHECK(ncText(*back) == ncText(each));
        CHECK(each.length > 0.0);
    }
    // The same from the files as from the model.
    const auto again = ctrl3d::geom::ncJob(*kernel, assembly, "S235", [&](const std::string& file, Document& part) { return ctrl3d::io::load(file, part, error); });
    CHECK(again.pieces.size() == job.pieces.size());
    const auto files = ctrl3d::geom::writeNc(job, (folder / "nc").string(), error);
    CHECK(again.tubes.size() == job.tubes.size());
    CHECK(files.size() == job.pieces.size() + job.tubes.size() + 1);
    fs::remove_all(folder);
}
}  // namespace

TEST_CASE("The hall and its parts as solids", "[hall][models]") {
    for (const auto& study : steelStudies()) {
        if (!study->hasModel()) continue;
        const std::string id = study->id();
        INFO(id);
        const auto set = [&](const std::string& field, const std::string& value) {
            for (const SteelField& f : study->fields())
                if (f.id == field) CHECK(setField(f, value));
        };
        // A small hall: four frames are as good as forty.
        if (id == "steel_hall") set("bays", "3"), set("span", "12000"), set("eaves", "4500"), set("panels", "4"), set("gate_width", "3000"), set("gate_height", "3000"), study->design();
        std::string error;
        const auto model = study->model(&error);
        INFO(error);
        REQUIRE(model);
        checkHallModel(*model, id != "steel_hall");
        if (id == "steel_hall") {
            // Its foundations have an assembly and a sheet of their own.
            // So have the bars in the blocks, the floor with its ties, and the steel without them.
            REQUIRE(model->also.size() == 8);
            CHECK(model->also[0].name.find("Foundations") == 0);
            CHECK(model->also[1].name.find("Reinforcement under the columns") == 0);
            CHECK(model->also[2].name.find("Reinforcement under the gable posts") == 0);
            // The frost strip's pieces are of three lengths: along the walls, by a corner, between two posts.
            for (std::size_t i = 3; i < 6; ++i) CHECK(model->also[i].name.find("Reinforcement of the frost strip") == 0);
            CHECK(model->also[6].name.find("Floor") == 0);
            for (std::size_t i = 3; i < 6; ++i)
                for (const JointPart& bar : model->also[i].parts) CHECK(bar.plateFrom.empty() == (i > 3));
            for (std::size_t i = 0; i < 7; ++i) CHECK_FALSE(model->also[i].views.empty());
            for (std::size_t i = 1; i < 7; ++i) checkHallModel(model->also[i]);
            checkHallModel(*model);
        }
        const auto other = [&](const std::vector<std::pair<std::string, std::string>>& values) {
            for (const auto& [field, value] : values) set(field, value);
            const auto changed = study->model(&error);
            INFO(error);
            REQUIRE(changed);
            checkHallModel(*changed);
        };
        if (id == "steel_hall") {
            // Clad, with a window in the free bay: the steel is drawn without its cladding, that has its own sheet.
            set("sheets", "true"), set("window_width", "2400"), set("gate_where", "2");
            const auto clad = study->model(&error);
            INFO(error);
            REQUIRE(clad);
            CHECK(clad->also.size() == 9);
            CHECK(clad->drawnAs.find("Steel structure") == 0);
            for (const JointModel& each : clad->also) CHECK(each.apart == (each.name.find("Cladding") == 0 || each.name.find("Floor") == 0 || each.name.find("Reinforcement") == 0));
            checkHallModel(*clad);
        }
        if (id == "purlin") other({{"profile", "UPE 160"}});
        if (id == "tube_joint") other({{"gap", "-30"}}), other({{"type", "x"}, {"gap", "20"}});
        if (id == "tube_truss") other({{"posts", "true"}, {"rise", "600"}});
        if (id == "steel_stairs") other({{"stringer", "IPE 200"}, {"landing", "0"}});
        if (id == "steel_platform") other({{"bays", "2"}, {"length", "9000"}});
    }
}

TEST_CASE("Steel in a fire", "[hall]") {
    // ISO 834.
    CHECK(fireGas(0.0) == Approx(20.0));
    CHECK(fireGas(30.0) == Approx(841.8).margin(0.5));
    CHECK(fireGas(60.0) == Approx(945.3).margin(0.5));
    // Table 3.1, Table D.1.
    CHECK(fireReduction(550.0).ky == Approx(0.625));
    CHECK(fireReduction(550.0).kE == Approx(0.455));
    CHECK(fireReduction(500.0).kb == Approx(0.55));
    CHECK(fireReduction(1300.0).ky == 0.0);
    // The critical temperatures of Table 4.1 (bars that do not buckle): 0.22 711, 0.50 585, 0.65 540, 0.80 496.
    FireMember bar{"Columns", ToolboxKind::IBeam, "300"};
    bar.use = 1.0;
    for (const auto& [load, table] : std::vector<std::pair<double, double>>{{0.22, 711.0}, {0.50, 585.0}, {0.65, 540.0}, {0.80, 496.0}}) CHECK(criticalSteel(bar, load) == Approx(table).margin(12.0));
    // One that buckles gets less hot, one whose web buckles no more than 350 °C.
    FireMember slender = bar;
    slender.ways = {{1.2, 0.53}};
    CHECK(criticalSteel(slender, 0.65) < criticalSteel(bar, 0.65));
    FireMember thin = bar;
    thin.size = "600", thin.axial = 5000.0;
    int cls = 0;
    CHECK(criticalSteel(thin, 0.65, &cls) <= 350.0);
    CHECK(cls == 4);
    // The section factors of the tables: IPE 300 all round 216, in a box 167.
    const auto shape = fireShape(ToolboxKind::IBeam, "300");
    REQUIRE(shape);
    CHECK(shape->factor == Approx(216.0).margin(2.0));
    CHECK(shape->box == Approx(167.0).margin(2.0));
    CHECK(shape->shadow == Approx(0.9 * 167.0 / 216.0).epsilon(0.01));
    CHECK(bareSteel(*shape, 30.0) > bareSteel(*shape, 15.0));
    CHECK(bareSteel(*shape, 30.0) < fireGas(30.0));
    // Thicker is cooler, and a check takes the first that is cool enough.
    const FireMaterial& gypsum = *fireMaterial(FireProtection::Gypsum);
    CHECK(protectedSteel(*shape, gypsum, 25.0, 60.0) < protectedSteel(*shape, gypsum, 15.0, 60.0));
    const auto bare = checkFire({30, 0.65, FireProtection::None}, bar), boxed = checkFire({60, 0.65, FireProtection::Gypsum}, bar), painted = checkFire({30, 0.65, FireProtection::Paint}, bar);
    REQUIRE(bare);
    REQUIRE(boxed);
    REQUIRE(painted);
    CHECK(bare->use > 1.0);
    CHECK(bare->lasts < 30.0);
    CHECK(bareSteel(*shape, bare->lasts) == Approx(bare->critical).margin(5.0));
    CHECK(boxed->use <= 1.0);
    CHECK(boxed->thickness >= 12.5);
    CHECK(painted->painted);
    CHECK(painted->use == Approx(350.0 / painted->critical));
    CHECK_FALSE(checkFire({0, 0.65, FireProtection::None}, bar));
}

TEST_CASE("A hall in a fire", "[hall]") {
    SteelHall h;
    const auto cold = checkHall(h);
    REQUIRE(cold);
    CHECK(cold->fire.empty());
    h.fire.minutes = 30;
    const auto bare = checkHall(h);
    REQUIRE(bare);
    // Columns, rafters, purlins, rails, posts of the gables, two diagonals, struts.
    CHECK(bare->fire.size() == 8);
    CHECK(bare->worst > 1.0);
    CHECK(bare->fireArea == 0.0);
    // Less than the 0.65 of 2.4.2(3): snow makes most of the load.
    CHECK(bare->fireLoads > 0.2);
    CHECK(bare->fireLoads < 0.65);
    h.fire.protection = FireProtection::Silicate;
    const auto boxed = checkHall(h);
    REQUIRE(boxed);
    for (const FireCheck& each : boxed->fire) CHECK(each.use <= 1.0);
    CHECK(boxed->fireArea > 300.0);
    h.fireAll = false;
    const auto frames = checkHall(h);
    REQUIRE(frames);
    CHECK(frames->fire.size() == 6);
    CHECK(frames->fireArea < boxed->fireArea);
}

TEST_CASE("Bars cut out of the lengths they are sold in") {
    const auto bars = cutBars({{"A", 5000.0, 3}, {"B", 2000.0, 2}, {"C", 13000.0, 1}}, 12000.0, 5.0);
    // One longer than the stock is ordered at its own length; two of 5 m and a 2 m do not fit with the saw's cuts.
    REQUIRE(bars.size() == 3);
    CHECK(bars[0].length == 13000.0);
    int pieces = 0;
    for (const BarStock& bar : bars) {
        double used = 0.0;
        for (const auto& [name, length] : bar.cuts) used += length, ++pieces;
        CHECK(used <= bar.length);
        CHECK(bar.rest <= bar.length - used + 1e-9);
    }
    CHECK(pieces == 6);
    // Out of several: 2 x 6.3 m in 15 m, and mixed when one length alone wastes more.
    const std::vector<double> sold{6000.0, 12000.0, 15000.0, 18000.0};
    const auto mixed = cutBars({{"A", 14900.0, 1}, {"B", 5900.0, 3}}, sold);
    double bought = 0.0;
    for (const BarStock& bar : mixed) bought += bar.length;
    CHECK(bought == 33000.0);
    CHECK(cutBars({{"A", 19950.0, 1}}, sold).front().length == 20000.0);
    CHECK(cutBars({}, sold).empty());
    // Each profile in the length that wastes least.
    TakeOff counted;
    counted.profiles.push_back({"HEA320 S235", 100.0, false, false, {{"B1", 6300.0, 4}}, 2520.0});
    counted.steel = 2520.0, counted.surface = 40.0;
    BillSettings settings;
    settings.prices = {{"profiles", 2.0}, {"paint", 10.0}};
    settings.vat = 20.0;
    const Bill bill = billOf(counted, {{"mesh", "", 100.0}}, settings);
    REQUIRE(bill.cutting.size() == 1);
    CHECK(bill.cutting[0].bars.size() == 2);
    CHECK(bill.cutting[0].bars[0].length == 15000.0);
    REQUIRE(!bill.lines.empty());
    CHECK(bill.lines[0].quantity == Approx(3000.0));
    CHECK(bill.lines[0].net == Approx(2520.0));
    const BillSum sum = billSum(bill, settings);
    CHECK(sum.net == Approx(6400.0));
    CHECK(sum.gross == Approx(7680.0));
    CHECK(sum.unpriced == 4);   // the workshop, the site, the way there, the mesh
    // As a workbook: the prices stand on a sheet of their own and the bill refers to them.
    const auto sheets = ctrl3d::io::billSheets(bill, settings);
    REQUIRE(sheets.size() == 4);
    const std::string bytes = ctrl3d::io::xlsxBytes(sheets);
    CHECK(bytes.find("<f>'Unit prices'!$C$2</f>") != std::string::npos);
    CHECK(bytes.find("<f>ROUND(F2*G2,2)</f><v>6000</v>") != std::string::npos);
    CHECK(bytes.find("s=\"10\"") != std::string::npos);   // headings over their numbers
    CHECK(bytes.find("<v>7680</v>") != std::string::npos);
}

TEST_CASE("The bill of a hall counted out of its model", "[hall]") {
    const auto kernel = ctrl3d::geom::createKernel();
    std::unique_ptr<SteelStudy> study;
    for (auto& each : steelStudies())
        if (std::string(each->id()) == "steel_hall") study = std::move(each);
    REQUIRE(study);
    for (const SteelField& f : study->fields())
        if (f.id == "sheets") REQUIRE(setField(f, "true"));
    const auto model = study->model();
    REQUIRE(model);
    const TakeOff counted = ctrl3d::geom::takeOff(*kernel, *model);
    if (counted.steel <= 0.0) return;   // no kernel of solids in this build
    const Bill bill = billOf(counted, study->bill(), {});
    const auto of = [&](const char* kind) {
        double all = 0.0;
        for (const BillLine& each : bill.lines)
            if (each.kind == kind) all += each.net;
        return all;
    };
    CHECK(counted.left.empty());
    // The steel is what the check adds up, and its plates.
    const auto c = checkHall(SteelHall{});
    REQUIRE(c);
    CHECK(of("profiles") + of("hollow") + of("plates") == Approx(counted.steel).epsilon(0.001));
    CHECK(of("workshop") == Approx(counted.steel).epsilon(0.001));
    CHECK(of("profiles") > 25000.0);
    // A haunch as thick as the rafter's web comes out of a plate that is sold.
    for (const BillLine& each : bill.lines)
        if (each.kind == "plates") CHECK(each.name.find('.') == std::string::npos);
    // Both slopes with their eaves, the walls and the gables less nothing: sheets are bought whole.
    CHECK(of("sheets") > 2.0 * 9.0 * 36.0 + 2.0 * 6.0 * 36.0 + 2.0 * 18.0 * 6.0);
    CHECK(of("gates") == Approx(16.0));
    CHECK(of("doors") == Approx(2.1));
    CHECK(of("concrete") > 0.2 * 18.0 * 36.0);
    CHECK(of("rebar") > 1000.0);
    CHECK(of("mesh") > 1000.0);
    CHECK(of("gutters") > 72.0);
    for (const BillLine& each : bill.lines) CHECK(each.quantity >= each.net - 0.01);
}

TEST_CASE("Snow drifting against a higher building", "[hall]") {
    // h 4 m: ls 8 m, μw the least of (15 + 18) / 8, 2 · 4 / 1 and 4.
    const SnowDrift d = snowDrift({1, 4000.0, 15000.0, 0.0}, 18000.0, 6.0, 1.0);
    CHECK(d.length == Approx(8000.0));
    CHECK(d.slid == 0.0);
    CHECK(d.blown == Approx(4.0));
    CHECK(snowDrift({1, 4000.0, 15000.0, 0.0}, 9000.0, 6.0, 1.0).blown == Approx(3.0));
    CHECK(snowDrift({1, 1000.0, 15000.0, 0.0}, 18000.0, 6.0, 1.0).blown == Approx(2.0));
    CHECK(snowDrift({1, 1000.0, 15000.0, 0.0}, 18000.0, 6.0, 1.0).length == Approx(5000.0));
    CHECK(snowDrift({1, 20000.0, 15000.0, 0.0}, 18000.0, 6.0, 1.0).length == Approx(15000.0));
    // A slope of 30° throws half of 0.8 · 7.5 m: a triangle over 8 m.
    CHECK(snowDrift({1, 4000.0, 15000.0, 30.0}, 18000.0, 6.0, 1.0).slid == Approx(0.75));
    CHECK(d.at(0.0) == Approx(4.0));
    CHECK(d.at(4000.0) == Approx(2.4));
    CHECK(d.at(12000.0) == Approx(0.8));
    CHECK(d.mean(0.0, 8000.0) == Approx(2.4));
    CHECK(d.mean(0.0, 16000.0) == Approx(1.6));
    // On the frame: by the left wall the left side has more, by the right one its mirror.
    PortalFrame f;
    f.building.where = 1;
    const auto left = checkPortal(f);
    f.building.where = 2;
    const auto right = checkPortal(f);
    REQUIRE(left);
    REQUIRE(right);
    CHECK(left->worst == Approx(right->worst).epsilon(0.002));
    PortalFrame plain;
    CHECK(left->corner.moment > 1.2 * checkPortal(plain)->corner.moment);
    const auto of = [](const PortalCheck& c, const std::string& name) {
        for (const FrameCombination& each : c.combinations)
            if (each.name == name) return each;
        return FrameCombination{};
    };
    const FrameCombination s = of(*left, "G + Gs + S4"), none = of(*left, "G + Gs + S1");
    // All of the drift comes down: (4 - 0.8) / 2 · 8 m · 6 m more than the even snow.
    CHECK(s.baseLeft[1] + s.baseRight[1] - none.baseLeft[1] - none.baseRight[1] == Approx(3.2 / 2.0 * 8.0 * 6.0).epsilon(0.01));
    CHECK(s.baseLeft[1] > s.baseRight[1]);
}

TEST_CASE("An earthquake on a hall", "[hall]") {
    Earthquake e;
    e.ground = 0.1, e.soil = 1;
    const QuakeSpectrum s = quakeSpectrum(e);
    CHECK(s.design(0.0) == Approx(0.1 * 1.2 * 2.0 / 3.0));
    CHECK(s.design(0.3) == Approx(0.1 * 1.2 * 2.5 / 1.5));
    CHECK(s.design(1.0) == Approx(0.2 * 0.5));
    CHECK(s.design(2.5) == Approx(0.2 * 0.5 * 2.0 / 6.25));
    CHECK(s.design(9.0) == Approx(0.02));
    e.spectrum = 1, e.soil = 3, e.importance = 3;
    CHECK(quakeSpectrum(e).plateau() == Approx(0.14 * 1.8 * 2.5 / 1.5));
    PortalFrame f;
    f.quake.ground = 0.15;
    const auto c = checkPortal(f);
    REQUIRE(c);
    // What it weighs: the roof and its services, the walls, itself.
    CHECK(c->quakeWeight == Approx((0.35 + 0.10) * 6.0 * 18.0 / std::cos(6.0 * 3.14159265 / 180.0) + 0.25 * 6.0 * 12.0 + c->ownWeight).epsilon(0.002));
    CHECK(c->quakeForce == Approx(c->spectrum.design(c->period) * c->quakeWeight * c->quakeShare));
    CHECK(c->period > 0.3);
    CHECK(c->period < 1.2);
    double level = 0.0;
    for (const FrameCombination& each : c->combinations)
        if (each.name == "G + Gs + E1 +φ") level = -(each.baseLeft[0] - each.baseRight[0]);
    CHECK(level == Approx(c->quakeForce).epsilon(0.01));
    SteelHall h;
    h.frame.quake.ground = 0.15, h.frame.quake.soil = 3;
    const auto hall = checkHall(h);
    REQUIRE(hall);
    CHECK(hall->bracing.quakeWall > 0.0);
    CHECK(hall->together.frame.quakeColumn == Approx(hall->bracing.quakeColumn).epsilon(0.02));
}

TEST_CASE("The frame's temperature", "[hall]") {
    // A bar held at both its ends.
    PlaneFrame bar;
    bar.nodes = {{0.0, 0.0, true, true, true}, {3000.0, 0.0}, {6000.0, 0.0, true, true, true}};
    bar.bars = {{0, 1, 210000.0 * 5000.0, 210000.0 * 1e7}, {1, 2, 210000.0 * 5000.0, 210000.0 * 1e7}};
    FrameLoad load = bar.noLoad();
    load.heat = {12e-6 * 30.0, 12e-6 * 30.0};
    const auto held = bar.solve(load);
    REQUIRE(held);
    CHECK(held->bars[0][0].N == Approx(12e-6 * 30.0 * 210000.0 * 5000.0));
    CHECK(held->reactions[0][0] == Approx(12e-6 * 30.0 * 210000.0 * 5000.0));
    // Free at one end it moves and is not pressed.
    bar.nodes[2].holdX = false;
    const auto loose = bar.solve(load, true);
    REQUIRE(loose);
    CHECK(loose->moves[2][0] == Approx(12e-6 * 30.0 * 6000.0));
    CHECK(std::fabs(loose->bars[0][0].N) < 1.0);
    PortalFrame f;
    const auto cold = checkPortal(f);
    f.heat = 35.0;
    const auto warm = checkPortal(f);
    REQUIRE(warm);
    CHECK(warm->worst > cold->worst);
    CHECK(warm->worst < 1.15 * cold->worst);
    CHECK(warm->combinations.size() > cold->combinations.size());
    // Along the hall the holes of the bolts give; past them the walls' crosses are pushed apart.
    HallBracing b;
    b.heat = 35.0, b.bays = 12, b.slack = 4.0;
    CHECK(checkBracing(b)->heatForce == 0.0);
    CHECK(checkBracing(b)->stretch == Approx(2.52));
    b.slack = 1.0;
    CHECK(checkBracing(b)->heatForce > 0.0);
}

TEST_CASE("A vehicle into a column", "[hall]") {
    CHECK(vehicleForce(0).force == 0.0);
    CHECK(vehicleForce(1).force == Approx(155.0));
    CHECK(vehicleForce(6).force == Approx(950.0));
    CHECK(vehicleForce(8).height == Approx(1250.0));
    PortalFrame f;
    f.vehicle = 1;
    const auto c = checkPortal(f);
    REQUIRE(c);
    const double held = c->holdsColumn[1];
    CHECK(c->hitMoment == Approx(155.0 * 0.75 * (held - 750.0) / held));
    CHECK(c->hitFoot == Approx(155.0 * (held - 750.0) / held));
    CHECK(c->useHit > 0.3);
    double most = 0.0;
    for (const FrameCombination& each : c->combinations) most = std::max(most, std::fabs(each.baseLeft[0]));
    CHECK(most > 100.0);
    CHECK(portalJoints(f, *c).useBase <= 1.0);
}

TEST_CASE("A hall designed for all of the rarer actions", "[hall]") {
    SteelHall h;
    h.frame.building.where = 1;
    h.frame.quake.ground = 0.1;
    h.frame.heat = 35.0;
    h.frame.vehicle = 1;
    h.frame.high = true;
    const auto found = designHall(h);
    REQUIRE(found);
    const auto c = checkHall(*found);
    REQUIRE(c);
    CHECK(c->worst <= 1.0);
    CHECK(c->purlin.snowOnRoof > 1.5 * c->frame.snowOnRoof);
}

TEST_CASE("Cold-formed purlins", "[hall]") {
    // SX022: a C 200 x 65 x 25 x 2 in S350, 40.5 cm³ effective.
    const ColdSection c = coldSection(ColdDimensions{200.0, 65.0, 25.0, 2.0, 3.0});
    CHECK(c.t == Approx(1.96));
    CHECK(c.Weff == Approx(40460.0).epsilon(0.04));
    CHECK(c.flange > 0.95);
    CHECK(c.lip == 1.0);
    // Thicker sheet, more of it works.
    double before = 0.0;
    for (const char* size : {"200 x 1.5", "200 x 2", "200 x 2.5", "200 x 3"}) {
        const auto z = coldSection(ToolboxKind::ZPurlin, size);
        REQUIRE(z);
        CHECK(z->Weff / z->Wgross > before);
        CHECK(z->Weff <= z->Wgross);
        before = z->Weff / z->Wgross;
    }
    // A Z has a product of area, a C has none.
    CHECK(std::fabs(toolboxSection(ToolboxKind::ZPurlin, "200 x 2")->Iyz) > 1e6);
    CHECK(std::fabs(toolboxSection(ToolboxKind::CPurlin, "200 x 2")->Iyz) < 1.0);
    CHECK(toolboxSection(ToolboxKind::ZPurlin, "200 x 2")->mass == Approx(toolboxSection(ToolboxKind::CPurlin, "200 x 2")->mass));
    // Pressed on the sheets only its bending counts; pulled off the free flange buckles, less with sag rods.
    const auto down = coldUse(ToolboxKind::ZPurlin, "200 x 2.5", 6000.0, 6000.0, 3.0, true), up = coldUse(ToolboxKind::ZPurlin, "200 x 2.5", 6000.0, 6000.0, -3.0, true),
               held = coldUse(ToolboxKind::ZPurlin, "200 x 2.5", 6000.0, 3000.0, -3.0, true), loose = coldUse(ToolboxKind::ZPurlin, "200 x 2.5", 6000.0, 6000.0, -3.0, false);
    REQUIRE((down && up && held && loose));
    CHECK(down->worst == Approx(3.0 * 36.0 / 8.0 * 1e6 / coldSection(ToolboxKind::ZPurlin, "200 x 2.5")->Weff / 350.0));
    CHECK(up->worst > down->worst);
    CHECK(held->worst < up->worst);
    CHECK(loose->worst > 1.5 * up->worst);
    CHECK_FALSE(checkMember(ToolboxKind::ZPurlin, "200 x 2", "S235", {.N = 1.0}));
    Purlin p;
    p.kind = ToolboxKind::ZPurlin, p.size = "200 x 2";
    const auto found = designPurlin(p);
    REQUIRE(found);
    CHECK(checkPurlin(*found)->worst <= 1.0);
    // The whole hall of them: lighter by a good fifth, everything fits.
    SteelHall h;
    h.purlin.kind = ToolboxKind::ZPurlin, h.purlin.size = "200 x 2.5";
    h.rail.kind = ToolboxKind::CPurlin, h.rail.size = "200 x 2.5", h.rail.sagRods = 1;
    const auto thin = designHall(h), thick = designHall(SteelHall{});
    REQUIRE((thin && thick));
    const auto a = checkHall(*thin), b = checkHall(*thick);
    CHECK(a->worst <= 1.0);
    CHECK(a->steel < 0.85 * b->steel);
    CHECK(hallModel(*thin));
}

TEST_CASE("Frames of two aisles and of one slope", "[hall]") {
    // Two pinned aisles under an even load: what goes up comes down, the middle column has the most of it.
    PortalFrame f;
    f.aisles = 2;
    f.wind = 0.0;
    const auto c = checkPortal(f);
    REQUIRE(c);
    REQUIRE(c->members.size() == 7);
    CHECK(c->members.back().kind == FrameMember::Kind::Inner);
    for (const FrameCombination& each : c->combinations) {
        if (!each.service || each.name != "G + Gs + S1") continue;
        REQUIRE(each.baseInner.size() == 1);
        const double sum = each.baseLeft[1] + each.baseRight[1] + each.baseInner[0][1];
        const double snow = 0.8 * 6.0 * 36.0, services = 0.10 * 6.0 * 36.0 / std::cos(6.0 * 3.14159265 / 180.0);
        CHECK(sum == Approx(c->ownWeight + (0.35 + 0.0) * 6.0 * 36.0 / std::cos(6.0 * 3.14159265 / 180.0) + 2.0 * 6.0 * 0.25 * 6.0 + services + snow).epsilon(0.002));
        CHECK(each.baseInner[0][1] > 1.6 * each.baseLeft[1]);
        CHECK(std::fabs(each.baseInner[0][0]) < 0.5);              // balanced: no thrust
        CHECK(each.baseLeft[0] == Approx(each.baseRight[0]).epsilon(0.01));
    }
    // Snow in the valley: 0.8 (1 + 6/30) there.
    CHECK(valleyShape(6.0) == Approx(0.96));
    CHECK(valleyShape(45.0) == 1.6);
    f.wind = 26.0;
    const auto found = designPortal(f);
    REQUIRE(found);
    const auto d = checkPortal(*found);
    CHECK(d->worst <= 1.0);
    CHECK(portalJoints(*found, *d).worst() < 2.0);
    // The columns' kinds stand each for itself.
    CHECK(d->inner.worst > 0.2);

    // One slope: the wind on its high eaves, Table 7.3a.
    CHECK(monopitchAcross(5.0).back[0] == Approx(-2.3));
    CHECK(monopitchAcross(10.0).low[1] == Approx(-1.0));
    CHECK(monopitchAlong(15.0)[2] == Approx(-1.9));
    PortalFrame m;
    m.mono = true, m.span = 12000.0, m.eaves = 5000.0, m.slope = 6.0;
    m.haunchLength = 1200.0;
    CHECK(m.rightEaves() == Approx(5000.0 + 12000.0 * std::tan(6.0 * 3.14159265358979 / 180.0)));
    CHECK(m.axisAt(6000.0) == Approx((5000.0 + m.rightEaves()) / 2.0));
    const auto one = designPortal(m);
    REQUIRE(one);
    const auto k = checkPortal(*one);
    CHECK(k->members.size() == 3);
    CHECK(k->worst <= 1.0);
    CHECK(k->lopsided);
    for (const FrameCombination& each : k->combinations) {
        if (!each.service || each.name != "G + Gs + S1") continue;
        CHECK(each.baseLeft[0] == Approx(each.baseRight[0]).epsilon(0.02));    // no wind: the thrusts hold each other
        CHECK(each.baseLeft[1] == Approx(each.baseRight[1]).epsilon(0.15));
    }

    // Bays that are not alike: a frame carries half of each beside it.
    PortalFrame b;
    b.lengths = {5000.0, 7000.0, 6000.0};
    const PortalFrame s = b.settled();
    CHECK(s.bays == 3);
    CHECK(s.spacing == Approx(6500.0));
    CHECK(s.hallLength() == Approx(18000.0));
    CHECK(s.frameAt(1) == Approx(6000.0));      // from the back
    CHECK(s.longestBay() == Approx(7000.0));
}

TEST_CASE("Sandwich panels and daylight in a hall's roof", "[hall]") {
    HallCladding clad;
    clad.kind = 1;
    CHECK(panelWeight(clad, true) > 0.09);
    CHECK(panelWeight(clad, true) < 0.16);
    HallCladding wool = clad;
    wool.kind = 2;
    CHECK(panelWeight(wool, true) > 1.5 * panelWeight(clad, true));
    const PanelCheck one = checkPanel(clad, true, 2000.0, 2.0), wider = checkPanel(clad, true, 3000.0, 2.0);
    CHECK(wider.stress == Approx(2.25 * one.stress).epsilon(0.001));
    CHECK(wider.shear == Approx(1.5 * one.shear).epsilon(0.001));
    CHECK(wider.useSag > one.useSag);
    clad.lights = 1, clad.share = 5.0;
    const RoofLights strips = roofLights(clad, 18000.0, 36000.0, 9500.0, 1000.0, 1500.0, 6);
    CHECK(strips.each > 0);
    CHECK(strips.area == Approx(2.0 * strips.each * strips.width * strips.length / 1e6).epsilon(0.001));
    CHECK(strips.share >= 4.9);
    clad.lights = 2;
    const RoofLights windows = roofLights(clad, 18000.0, 36000.0, 9500.0, 1000.0, 1500.0, 6);
    CHECK(windows.each > 0);
    CHECK(windows.length <= 1500.0);
}

TEST_CASE("Bays of a hall written one after another", "[hall]") {
    std::vector<double> bays;
    SteelField f;
    f.kind = SteelField::Kind::Numbers, f.numbers = &bays, f.low = 1000.0, f.high = 15000.0;
    CHECK(setField(f, "4500 3x6000; 5000"));
    CHECK(bays == std::vector<double>{4500.0, 6000.0, 6000.0, 6000.0, 5000.0});
    CHECK(fieldText(f) == "4500 3x6000 5000");
    CHECK_FALSE(setField(f, "4500 bays"));
    CHECK_FALSE(setField(f, "500"));
    CHECK(bays.size() == 5);
    CHECK(setField(f, ""));
    CHECK(bays.empty());
}

TEST_CASE("A lean-to along a hall", "[hall]") {
    SteelHall h;
    h.frame.eaves = 6500.0;
    h.annex.where = 1, h.annex.width = 6000.0, h.annex.height = 4300.0;
    const auto c = checkHall(h);
    REQUIRE(c);
    REQUIRE(c->annex);
    CHECK(c->annex->refuses.empty());
    // It lands in the middle of a gap between two of the wall's rails.
    const double tan = std::tan(6.0 * kPi / 180.0);
    const auto col = rolledDimensions(h.frame.columnKind, h.frame.columnSize), rail = rolledDimensions(h.rail.kind, h.rail.size);
    const double at = c->annexAs.height - (col->h / 2.0 + rail->h / 2.0) * tan;
    bool between = false;
    for (std::size_t i = 0; i + 1 < c->railsAt.size(); ++i) between = between || std::fabs((c->railsAt[i] + c->railsAt[i + 1]) / 2.0 - at) < 3.0;
    CHECK(between);
    // The snow slides off the hall and drifts against it: more by the wall than at its far edge.
    const AnnexCheck& k = *c->annex;
    CHECK(k.drift.at(0.0) > 1.5);
    CHECK(k.drift.at(0.0) > k.drift.at(5900.0));
    // Half of its dead weight and more than half of the drifted snow hang on the hall's columns.
    CHECK(k.onHall.snow > 0.5 * k.drift.mean(0.0, 6000.0) * h.frame.snow * 6.0 * 5.8);
    CHECK(c->together.frame.side.where == 1);
    // The hall's frame carries it: what it presses its feet with grows by that.
    SteelHall plain = h;
    plain.annex.where = 0;
    const auto without = checkHall(plain);
    REQUIRE(without);
    const auto base = [](const HallCheck& of) {
        for (const FrameCombination& each : of.frame.combinations)
            if (each.service && each.name == "G + Gs + S1") return each.baseLeft[1];
        return 0.0;
    };
    CHECK(base(*c) == Approx(base(*without) + k.onHall.dead + k.onHall.snow).epsilon(0.05));

    // Designed it carries everything, closed as well, and says what it refuses.
    for (const bool closed : {false, true}) {
        h.annex.closed = closed;
        const auto found = designHall(h);
        REQUIRE(found);
        const auto d = checkHall(*found);
        CHECK(d->worst <= 1.0);
        CHECK(d->annex->worst <= 1.0);
        CHECK(d->annexGate.has_value() == closed);
        CHECK(d->annex->studsAt.empty() == !closed);
    }
    h.annex.height = 6200.0;
    CHECK(checkHall(h)->annex->refuses.find("runs into the hall's") != std::string::npos);
    h.annex.height = 3000.0, h.annex.width = 12000.0;
    CHECK(checkHall(h)->annex->refuses.find("too low") != std::string::npos);
    h.annex.height = 4000.0, h.annex.width = 1700.0;
    CHECK(checkHall(h)->annex->refuses.find("run into the hall's") != std::string::npos);
    // An earthquake shakes it with the hall.
    h = SteelHall{};
    h.frame.quake.ground = 0.1;
    const double alone = checkHall(h)->frame.quakeWeight;
    h.annex.where = 2;
    const auto shaken = checkHall(h);
    CHECK(shaken->frame.quakeWeight == Approx(alone + shaken->annex->onHall.weight).epsilon(0.01));
}

TEST_CASE("A mezzanine in a hall", "[hall]") {
    SteelHall h;
    h.frame.eaves = 7000.0;
    h.mezzanine.where = 1, h.mezzanine.platform.length = 9000.0, h.mezzanine.platform.bays = 2;
    const auto found = designHall(h);
    REQUIRE(found);
    const auto c = checkHall(*found);
    REQUIRE(c);
    REQUIRE(c->mezzanine);
    const MezzanineCheck& k = *c->mezzanine;
    CHECK(c->worst <= 1.0);
    CHECK(k.worst <= 1.0);
    // Its blocks stand clear of the hall's.
    REQUIRE(k.footing);
    CHECK(k.across >= (c->columnFooting->length + std::max(k.footing->length, k.footing->width)) / 2.0);
    CHECK(k.under >= 2100.0);
    CHECK(k.over >= 2100.0);
    REQUIRE(k.stairs);
    CHECK(k.steps.rise == Approx(3000.0));
    CHECK(k.useEnd > c->mezzanine->platform.joistMoment / 2.0 / k.platform.joist.MbRd);
    // What has no place is said.
    h.mezzanine.platform.height = 4900.0;
    CHECK(checkHall(h)->mezzanine->refuses.find("rafters") != std::string::npos);
    h.mezzanine.platform.height = 3000.0, h.mezzanine.platform.length = 34000.0, h.mezzanine.platform.bays = 6;
    CHECK(checkHall(h)->mezzanine->refuses.find("longer than the hall") != std::string::npos);
    h.mezzanine.platform.length = 6000.0, h.mezzanine.platform.bays = 1, h.mezzanine.platform.width = 1100.0;
    CHECK(checkHall(h)->mezzanine->refuses.find("too narrow") != std::string::npos);
}

TEST_CASE("Halls of other shapes as solids", "[hall][models]") {
    const auto kernel = ctrl3d::geom::createKernel();
    using Values = std::vector<std::pair<std::string, std::string>>;
    const Values small = {{"bays", "3"}, {"span", "12000"}, {"eaves", "5500"}, {"panels", "4"}, {"gate_width", "3000"}, {"gate_height", "3000"}, {"sheets", "true"}};
    const std::vector<std::pair<const char*, Values>> halls = {
        {"one slope with a closed lean-to on its low side", {{"mono", "true"}, {"annex", "left"}, {"annex_closed", "true"}, {"annex_gate_width", "2500"}, {"annex_gate_height", "2400"}, {"cladding_kind", "pir"}}},
        {"two aisles, bays not alike, a canopy on the right", {{"aisles", "2"}, {"bay_lengths", "5000 6000 5500"}, {"annex", "right"}, {"annex_width", "4000"}, {"roof_lights", "windows"}}},
        {"a mezzanine and cold-formed bars", {{"eaves", "6500"}, {"purlin", "Z 200 x 2"}, {"rail", "C 200 x 2"}, {"mezzanine", "left"}, {"mezzanine_width", "3500"}, {"roof_lights", "strips"}}},
    };
    for (const auto& [what, values] : halls) {
        INFO(what);
        std::unique_ptr<SteelStudy> study;
        for (auto& each : steelStudies())
            if (std::string(each->id()) == "steel_hall") study = std::move(each);
        for (const Values* each : {&small, &values})
            for (const auto& [field, value] : *each) {
                bool known = false;
                for (const SteelField& f : study->fields())
                    if (f.id == field) known = setField(f, value);
                CHECK(known);
            }
        REQUIRE(study->design());
        std::string error;
        const auto model = study->model(&error);
        INFO(error);
        REQUIRE(model);
        checkHallModel(*model, values.front().first == "mono");   // one of them on paper as well
        // The same name is the same piece, once.
        std::set<std::string> names;
        for (const JointPart& each : model->parts) {
            INFO(each.name);
            CHECK(names.insert(each.name).second);
        }
        if (!kernel->isExact()) continue;
        const TakeOff counted = ctrl3d::geom::takeOff(*kernel, *model);
        CHECK(counted.left.empty());
        CHECK(counted.steel > 0.0);
        std::set<std::string> kinds;
        for (const BillLine& each : billOf(counted, study->bill(), {}).lines) {
            kinds.insert(each.kind);
            CHECK(ctrl3d::core::bareName(each.name) == each.name);   // the lean-to's anchors with the hall's
        }
        for (const char* each : {"excavation", "backfill", "formwork", "gravel", "membrane", "concrete", "gutters", "gates"}) {
            INFO(each);
            CHECK(kinds.count(each) == 1);
        }
        CHECK(kinds.count(values.back().second == "pir" ? "panels" : "sheets") == 1);
        CHECK(kinds.count("roof_windows") == (values.back().second == "windows" ? 1u : 0u));
        CHECK(kinds.count("roof_lights") == (values.back().second == "strips" ? 1u : 0u));
        CHECK(kinds.count("gratings") == (values.front().first == "eaves" ? 1u : 0u));
    }
}

TEST_CASE("Sag rods of purlins and rails", "[steel][hall]") {
    // Five rails 6 m long with one rod in the middle: each gives 1.1 x 0.4 x 3 m; two flats up to the frames share it.
    const SagCheck wall = checkSag({1, 6000.0, 1500.0, 5, 0.4, false});
    CHECK(wall.row == Approx(1.32));
    CHECK(wall.force == Approx(6.6));
    REQUIRE(wall.ties);
    CHECK(wall.tie == Approx(3.3 * std::hypot(1500.0, 3000.0 - kTieFirst) / 1500.0));
    CHECK(wall.rod == "M12");
    CHECK(wall.rodRd == Approx(0.9 * 400.0 * 84.3 / 1.25 / 1000.0));
    CHECK(wall.worst < 1.0);
    // Over a ridge nothing but rods; heavier ones for more snow, and too much of it is said.
    const SagCheck roof = checkSag({1, 6000.0, 1500.0, 8, 1.5, true});
    CHECK_FALSE(roof.ties);
    CHECK(roof.rod == "M16");
    CHECK(checkSag({1, 8000.0, 1500.0, 20, 3.0, true}).worst > 1.0);
    CHECK(checkSag({0, 6000.0, 1500.0, 8, 1.5, true}).worst == 0.0);

    SteelHall h;
    h.frame.span = 12000.0, h.frame.bays = 2, h.purlin.sagRods = 2, h.rail.rail = true, h.rail.size = "180", h.rail.sagRods = 1;
    h.openings.doorWidth = 0.0, h.openings.gateWidth = 3000.0;
    const auto count = [&](const JointModel& model, const std::string& what) {
        std::size_t all = 0;
        for (const JointPart& each : model.parts)
            if (each.name.find(what) != std::string::npos) all += each.places.size();
        return all;
    };
    const auto c = checkHall(h);
    REQUIRE(c);
    REQUIRE(c->sagRoof);
    REQUIRE(c->sagWall);
    CHECK_FALSE(c->sagAnnex);
    std::string error;
    const auto model = hallModel(h, &error);
    INFO(error);
    REQUIRE(model);
    // Tapered washers at both ends of each rod over the ridge; two flats and one bracket under them for a rod in a wall.
    CHECK(count(*model, "Taper washer") == 2 * 2 * 2);
    CHECK(count(*model, "bracket of a tie") == 2 * count(*model, "bracket of the sag rods"));
    CHECK(count(*model, "Spacer tube") == count(*model, "bracket of the sag rods"));
    CHECK(count(*model, "Tie ") == count(*model, "bracket of a tie"));
    // None where they are not asked for.
    h.purlin.sagRods = h.rail.sagRods = 0;
    const auto plain = hallModel(h, &error);
    REQUIRE(plain);
    CHECK(count(*plain, "Threaded rod") == 0);
}

TEST_CASE("Bollards before a hall's posts and gates", "[steel][hall]") {
    // A forklift FL3 with its load at 5 km/h; a tube 168.3 x 5 bends at 0.78 m over its block.
    Barrier b;
    b.vehicle = 3, b.tube = "168.3 x 5", b.block = 800.0, b.depth = 1200.0, b.gap = 400.0;
    const auto one = checkBarrier(b);
    REQUIRE(one);
    CHECK(one->energy == Approx(0.5 * 6.9 * std::pow(5.0 / 3.6, 2.0)));
    CHECK(one->tubeForce == Approx((std::pow(168.3, 3.0) - std::pow(158.3, 3.0)) / 6.0 * 235.0 / 1e6 / 0.78).epsilon(0.005));
    CHECK(one->way == Approx(187.5));
    CHECK(one->takes == Approx(std::min(one->tubeForce, one->groundForce) * 0.1875));
    // Twice as fast brings four times as much.
    b.speed = 10.0;
    CHECK(checkBarrier(b)->energy == Approx(4.0 * one->energy));
    b.vehicle = 0;
    CHECK_FALSE(checkBarrier(b));

    SteelHall h;
    h.rail.rail = true, h.rail.size = "180", h.frame.vehicle = 7;
    const auto c = checkHall(h);
    REQUIRE(c);
    REQUIRE(c->barrier);
    CHECK(c->barrier->worst <= 1.0);
    CHECK(c->barriers.size() >= 6);
    // They stand clear of each other, of the frames' columns and out of the gate's way.
    for (std::size_t i = 0; i < c->barriers.size(); ++i)
        for (std::size_t k = i + 1; k < c->barriers.size(); ++k) CHECK(std::hypot(c->barriers[i].x - c->barriers[k].x, c->barriers[i].z - c->barriers[k].z) > c->barrierAs->block);
    h.barriers = false;
    CHECK(checkHall(h)->barriers.empty());
    h.barriers = true, h.frame.vehicle = 9, h.barrierSpeed = 30.0;
    CHECK(checkHall(h)->worst >= 99.0);
}

TEST_CASE("A platform in an earthquake and its stairs' fixings", "[steel][hall]") {
    SteelPlatform p;
    p.joist = "160", p.main = "240", p.column = "120", p.bays = 2;
    const auto calm = checkPlatform(p);
    REQUIRE(calm);
    CHECK(calm->quakeWeight == 0.0);
    p.quake.ground = 0.2, p.quake.soil = 2;
    const auto c = checkPlatform(p);
    REQUIRE(c);
    const QuakeSpectrum s = quakeSpectrum(p.quake);
    CHECK(c->quakeSide == Approx(1.3 * s.design(c->periodSide) * c->quakeWeight / 2.0));
    CHECK(c->quakeWeight > (p.floor + 0.8 * p.load) * 18.0);
    CHECK(c->quakeMore >= std::max(c->quakeSide * c->braceTall / 3000.0, c->quakeEnd * c->braceTall / 3000.0));
    p.quake.ground = 0.4;
    CHECK(checkPlatform(p)->quakeSide == Approx(2.0 * c->quakeSide).epsilon(0.01));

    SteelStairs stairs;
    stairs.landing = 0.0;
    const auto steps = checkStairs(stairs);
    REQUIRE(steps);
    CHECK(steps->useFoot > 0.0);
    CHECK(steps->useTop > 0.0);
    CHECK(steps->topPull == Approx(steps->reaction * 45.0 / 50.0));
    const auto head = stairsHead(stairs, *steps);
    REQUIRE(head);
    CHECK(head->low - head->high == Approx(50.0));
    CHECK(head->bolt > head->inner);
    CHECK(head->bolt < head->outer);
}
