#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>

#include "ctrl3d/core/Gear.h"

using namespace ctrl3d::core;
using namespace ctrl3d::core::gear;
using Catch::Approx;

namespace {

constexpr double kPi = 3.14159265358979323846;

Spec spur(int z, double m = 2.0, double x = 0.0) {
    Spec g;
    g.module = m;
    g.teeth = z;
    g.shift = x;
    return g;
}

// The angle of a point from the middle of the nearest tooth (teeth at 90° + k 360°/z).
double fromTooth(const Point2& p, int z) {
    const double pitch = 2.0 * kPi / z;
    double a = std::atan2(p.y, p.x) - kPi / 2.0;
    a = std::remainder(a, pitch);
    return std::fabs(a);
}

}  // namespace

TEST_CASE("gear: geometry of a spur gear, span over k teeth, undercut and its limit", "[gear]") {
    const Geometry g = geometry(spur(20));
    CHECK(g.reference == Approx(40.0));
    CHECK(g.tip == Approx(44.0));
    CHECK(g.root == Approx(35.0));
    CHECK(g.base == Approx(40.0 * std::cos(20.0 * kPi / 180.0)));
    CHECK(g.spanTeeth == 3);
    CHECK(g.span == Approx(15.3209).margin(1e-3));  // 2 x 7.6604 (m = 1 table)
    CHECK_FALSE(g.undercut);
    CHECK(g.minShift == Approx(1.25 - 0.38 * (1.0 - std::sin(20.0 * kPi / 180.0)) - 20.0 * std::pow(std::sin(20.0 * kPi / 180.0), 2) / 2.0).margin(1e-9));
    // Seventeen teeth is the classic limit of a 20° gear without shift (17.1 in theory).
    CHECK_FALSE(geometry(spur(18)).undercut);
    CHECK(geometry(spur(17)).minShift == Approx(0.0057).margin(1e-3));
    CHECK(geometry(spur(12)).undercut);
    CHECK_FALSE(geometry(spur(12, 2.0, 0.35)).undercut);
    // A helical gear: the transverse module and the lead.
    Spec h = spur(20);
    h.helixAngle = 15.0;
    const Geometry gh = geometry(h);
    CHECK(gh.reference == Approx(40.0 / std::cos(15.0 * kPi / 180.0)));
    CHECK(gh.lead == Approx(kPi * gh.reference / std::tan(15.0 * kPi / 180.0)));
    CHECK(gh.transversePressureAngle == Approx(std::atan(std::tan(20.0 * kPi / 180.0) / std::cos(15.0 * kPi / 180.0)) * 180.0 / kPi));
    // Thinning for backlash comes off the span too.
    Spec t = spur(20);
    t.thinning = 0.1;
    CHECK(geometry(t).span == Approx(g.span - 0.1 * std::cos(20.0 * kPi / 180.0)));
    // Too much shift points the tooth.
    CHECK_FALSE(problem(spur(10, 2.0, 1.2)).empty());
    CHECK(problem(spur(20)).empty());
}

TEST_CASE("gear: the cut outline is the exact involute above the form circle, the root circle below", "[gear]") {
    for (const auto& [z, x, beta] : {std::tuple{20, 0.0, 0.0}, std::tuple{12, 0.4, 0.0}, std::tuple{31, -0.2, 20.0}}) {
        Spec s = spur(z, 3.0, x);
        s.helixAngle = beta;
        s.thinning = 0.05;
        const Geometry g = geometry(s);
        const Profile p = profile(s, 30);
        REQUIRE(!p.outer.points.empty());
        REQUIRE(p.outer.edges.size() == p.outer.points.size());
        const double rb = g.base / 2.0, rf = g.form / 2.0, ra = g.tip / 2.0, rr = g.root / 2.0;
        const double at = g.transversePressureAngle * kPi / 180.0;
        const double st = g.toothThickness / std::cos(beta * kPi / 180.0);
        int flank = 0;
        double low = 1e9, high = 0.0;
        for (const Point2& q : p.outer.points) {
            const double r = std::hypot(q.x, q.y);
            low = std::min(low, r);
            high = std::max(high, r);
            if (r > rf + 0.02 && r < ra - 0.02) {
                ++flank;
                const double psi = st / g.reference + involute(at) - involute(std::acos(rb / r));
                INFO("z " << z << " r " << r);
                CHECK(fromTooth(q, z) == Approx(psi).margin(1e-7));
            }
        }
        CHECK(flank > 20 * z);
        CHECK(low == Approx(rr).margin(1e-6));
        CHECK(high == Approx(ra).margin(1e-6));
        // The outline for a cutting machine stays on the same curves.
        const Profile cut = outline(s, 0.002);
        CHECK(cut.outer.points.size() > p.outer.points.size());
        CHECK(cut.outer.edges.empty());
    }
}

TEST_CASE("gear: a pair, its centre distance from the shifts and back, contact ratio, backlash", "[gear]") {
    Pair pair;
    pair.pinion = spur(20);
    pair.wheel = spur(40);
    Rating r = rate(pair);
    REQUIRE(r.problems.empty());
    CHECK(r.centreDistance == Approx(60.0));
    CHECK(r.workingPressureAngle == Approx(20.0));
    CHECK(r.contactRatio == Approx(1.635).margin(2e-3));
    CHECK(r.backlash == Approx(0.0).margin(1e-9));
    CHECK(r.clearance1 == Approx(0.5));
    CHECK(r.ratio == Approx(2.0));
    // A centre distance of 61: the shift sum it asks for gives it back.
    const double sum = shiftSumFor(pair.pinion, pair.wheel, 61.0);
    CHECK(sum > 0.4);
    pair.pinion.shift = sum / 2.0;
    pair.wheel.shift = sum / 2.0;
    r = rate(pair);
    CHECK(r.centreDistance == Approx(61.0).margin(1e-9));
    CHECK(r.backlash == Approx(0.0).margin(1e-8));
    // Thinning both by 0.05: backlash on the pitch circle.
    pair.pinion.thinning = pair.wheel.thinning = 0.05;
    r = rate(pair);
    CHECK(r.backlash > 0.09);
    CHECK(r.normalBacklash < r.backlash);
    // Mounted further apart than the shifts say: warned, with backlash.
    pair.centreDistance = 61.3;
    r = rate(pair);
    CHECK_FALSE(r.warnings.empty());
    CHECK(r.backlash > 0.2);
    // Twelve teeth without shift against forty: undercut and interference are reported.
    Pair low;
    low.pinion = spur(12);
    low.wheel = spur(40);
    const Rating bad = rate(low);
    CHECK_FALSE(bad.warnings.empty());
    // Helical gears must be of opposite hand.
    Pair helix;
    helix.pinion = spur(20);
    helix.wheel = spur(40);
    helix.pinion.helixAngle = 15.0;
    helix.wheel.helixAngle = 15.0;
    CHECK_FALSE(rate(helix).problems.empty());
    helix.wheel.helixAngle = -15.0;
    const Rating hr = rate(helix);
    REQUIRE(hr.problems.empty());
    CHECK(hr.overlapRatio == Approx(20.0 * std::sin(15.0 * kPi / 180.0) / (kPi * 2.0)));
    CHECK(hr.centreDistance == Approx(60.0 / std::cos(15.0 * kPi / 180.0)));
}

TEST_CASE("gear: internal gear and rack meshes", "[gear]") {
    Pair in;
    in.pinion = spur(20);
    in.wheel = spur(60);
    in.wheel.kind = Kind::Internal;
    // With a full addendum the ring's tips would reach below the pinion's base circle.
    CHECK_FALSE(rate(in).problems.empty());
    in.wheel.addendum = 0.8;
    Rating r = rate(in);
    INFO((r.problems.empty() ? "" : r.problems.front()));
    REQUIRE(r.problems.empty());
    CHECK(r.centreDistance == Approx(40.0));
    CHECK(r.contactRatio > 1.6);
    CHECK(r.backlash == Approx(0.0).margin(1e-9));
    const Geometry ring = geometry(in.wheel);
    CHECK(ring.tip == Approx(116.8));
    CHECK(ring.root == Approx(125.0));
    // The ring's outline: a circle with the tooth spaces as its hole, the teeth reaching the tip circle.
    const Profile p = profile(in.wheel);
    REQUIRE(p.holes.size() == 1);
    double low = 1e9, high = 0.0;
    for (const Point2& q : p.holes[0].points) {
        low = std::min(low, std::hypot(q.x, q.y));
        high = std::max(high, std::hypot(q.x, q.y));
    }
    CHECK(low == Approx(58.4).margin(1e-6));
    CHECK(high == Approx(62.5).margin(1e-6));
    CHECK(p.outer.isCircle);
    // A rack: its pitch, and the pinion's contact ratio on it.
    Pair rack;
    rack.pinion = spur(20);
    rack.wheel = spur(12);
    rack.wheel.kind = Kind::Rack;
    r = rate(rack);
    REQUIRE(r.problems.empty());
    CHECK(r.centreDistance == Approx(20.0));
    CHECK(r.contactRatio > 1.6);
    CHECK(r.backlash == Approx(0.0).margin(1e-9));
    const Profile rp = profile(rack.wheel);
    double right = 0.0;
    for (const Point2& q : rp.outer.points) right = std::max(right, q.x);
    CHECK(right == Approx(12 * kPi * 2.0));
}

TEST_CASE("gear: ISO 6336 contact and bending on a loaded pair", "[gear]") {
    Pair pair;
    pair.pinion = spur(20, 3.0);
    pair.wheel = spur(60, 3.0);
    pair.pinion.width = pair.wheel.width = 30.0;
    pair.torque = 200.0;
    pair.speed = 1450.0;
    const Rating r = rate(pair);
    INFO((r.problems.empty() ? "" : r.problems.front()));
    CHECK(r.tangentialForce == Approx(2000.0 * 200.0 / 60.0));
    CHECK(r.radialForce == Approx(r.tangentialForce * std::tan(20.0 * kPi / 180.0)));
    CHECK(r.pitchSpeed == Approx(kPi * 60.0 * 1450.0 / 60000.0));
    CHECK(r.dynamic > 1.0);
    CHECK(r.dynamic < 1.3);
    // A 20-tooth gear loaded at the outer point of single tooth contact (method B).
    CHECK(r.formFactor1 == Approx(1.54).margin(0.04));
    CHECK(r.stressFactor1 == Approx(1.84).margin(0.05));
    // Method B's critical section (where the root's tangent leans 30° to the tooth's middle) on
    // the outline the rack cut: 1.945 mn wide by the method.
    const Profile cut = profile(spur(20, 1.0), 400);
    double width = 0.0, off = 1e9;
    const auto& q = cut.outer.points;
    for (std::size_t i = 0; i + 1 < q.size(); ++i) {
        if (q[i].x < 0.0 || std::atan2(q[i].x, q[i].y) > kPi / 20.0 || q[i].y < 8.0) continue;
        const double lean = std::atan2(std::fabs(q[i + 1].x - q[i].x), std::fabs(q[i + 1].y - q[i].y)) * 180.0 / kPi;
        if (std::fabs(lean - 30.0) < off) {
            off = std::fabs(lean - 30.0);
            width = 2.0 * q[i].x;
        }
    }
    CHECK(width == Approx(1.945).margin(0.01));
    // More teeth, a stronger root.
    CHECK(r.formFactor2 * r.stressFactor2 < r.formFactor1 * r.stressFactor1);
    // σH by hand: ZH 2.495, ZE 189.8, Zε from εα.
    const double ze = std::sqrt(1.0 / (kPi * 2.0 * (1.0 - 0.09) / 206000.0));
    const double zeps = std::sqrt((4.0 - r.contactRatio) / 3.0);
    const double zh = std::sqrt(2.0 / (std::cos(20.0 * kPi / 180.0) * std::sin(20.0 * kPi / 180.0)));
    const double expect = zh * ze * zeps * std::sqrt(r.tangentialForce / (60.0 * 30.0) * 4.0 / 3.0) *
                          std::sqrt(r.dynamic * 1.15);
    CHECK(r.contactStress == Approx(expect).epsilon(1e-9));
    CHECK(r.contactSafety1 == Approx(1500.0 / r.contactStress));
    CHECK(r.bendingSafety1 == Approx(1000.0 / r.bendingStress1));
    // Ten times the torque: the safety falls and it is said.
    pair.torque = 2000.0;
    CHECK_FALSE(rate(pair).problems.empty());
}

TEST_CASE("gear: planetary set, drawing table and properties back", "[gear]") {
    Planetary set;
    const PlanetaryCheck c = checkPlanetary(set);
    INFO((c.problems.empty() ? "" : c.problems.front()));
    REQUIRE(c.problems.empty());
    CHECK(c.ratio == Approx(1.0 + 52.0 / 20.0));
    CHECK(c.coaxial);
    CHECK(c.assembles);
    CHECK(c.clear);
    CHECK(c.sunPlanet == Approx(18.0));
    set.planets = 5;  // 72 / 5 is not whole
    CHECK_FALSE(checkPlanetary(set).assembles);
    set.planets = 3;
    set.ring = 53;  // the ring's mesh no longer sits where the sun's does
    CHECK_FALSE(checkPlanetary(set).coaxial);

    Spec g = spur(25, 1.5, 0.2);
    g.helixAngle = -12.0;
    g.thinning = 0.04;
    g.bore = 12.0;
    const Spec mate = spur(50, 1.5);
    const auto rows = dataRows(g, &mate, 56.5, 8);
    CHECK(rows.front().second == "1.5");
    bool hand = false;
    for (const auto& [label, value] : rows) hand = hand || (label == "Helix hand" && value == "left");
    CHECK(hand);
    const auto props = properties(g, &mate, 56.5, 8);
    const auto back = fromProperties(props);
    REQUIRE(back);
    CHECK(*back == g);
    const DrawingTable t = table(g, &mate, 56.5, 8);
    CHECK(t.cells.size() == rows.size() + 1);
    CHECK(t.cells[1][1] == "$PRP:\"Gear value 01\"");
    CHECK_FALSE(fromProperties({}));
    // The table from the part's properties alone, in the upper right corner of an A3 (420 x 297).
    const auto placed = tableOf(props, 420.0, 297.0);
    REQUIRE(placed);
    CHECK(placed->cells.size() == rows.size() + 1);
    CHECK(placed->at.x + 58.0 + 36.0 == Catch::Approx(408.0));
    CHECK(placed->at.y + placed->rowHeight * static_cast<double>(placed->cells.size()) == Catch::Approx(285.0));
    CHECK_FALSE(tableOf({{"Name", "plate"}}, 420.0, 297.0));
    // The shaft's rows, short enough for the value column.
    Spec keyed = spur(48, 2.0);
    keyed.bore = 25.0;
    keyed.shaft = Shaft::Keyway;
    std::map<std::string, std::string> shaftRows;
    for (const auto& [label, value] : dataRows(keyed)) shaftRows[label] = value;
    CHECK(shaftRows["Bore"] == "Ø25 H7");
    CHECK(shaftRows["Keyway DIN 6885 b / d + t2"] == "8 JS9 / 28.3");
    keyed.shaft = Shaft::SplineDin5480;
    shaftRows.clear();
    for (const auto& [label, value] : dataRows(keyed)) shaftRows[label] = value;
    CHECK(shaftRows["Spline DIN 5480"] == "N25x1.25x18 9H");
}

#include <chrono>

#include "ctrl3d/core/Document.h"
#include "ctrl3d/geom/GearShape.h"
#include "ctrl3d/geom/Model.h"

namespace {

double areaOf(const Profile& p) {
    double a = std::fabs(area(p.outer));
    for (const Loop& hole : p.holes) a -= std::fabs(area(hole));
    return a;
}

}  // namespace

TEST_CASE("gear: solids of spur, helical, internal gears and racks, and the Gear feature", "[gear]") {
    const auto kernel = ctrl3d::geom::createKernel();
    if (!kernel->isExact()) {
        Spec s = spur(20);
        std::string why;
        CHECK(ctrl3d::geom::gearSolid(*kernel, s, &why).isNull());
        CHECK_FALSE(why.empty());
        return;
    }
    Spec helical = spur(23, 2.0, 0.3);
    helical.helixAngle = 20.0;
    helical.bore = 12.0;
    Spec ring = spur(48, 1.5);
    ring.kind = Kind::Internal;
    ring.addendum = 0.8;
    ring.rim = 90.0;
    Spec rack = spur(10, 2.0);
    rack.kind = Kind::Rack;
    Spec leaning = rack;
    leaning.helixAngle = 15.0;
    for (const Spec& s : {spur(20), helical, ring, rack, leaning}) {
        const auto start = std::chrono::steady_clock::now();
        std::string why;
        const ctrl3d::geom::Shape solid = ctrl3d::geom::gearSolid(*kernel, s, &why);
        const double seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
        INFO(kindName(s.kind) << " z " << s.teeth << " beta " << s.helixAngle << ": " << why);
        REQUIRE_FALSE(solid.isNull());
        // The volume is the cut outline's area times the face width (a twist keeps the area).
        const double expect = areaOf(outline(s, 0.0005)) * s.width;
        CHECK(kernel->volume(solid) == Approx(expect).epsilon(2e-4));
        CHECK(seconds < 3.0);
    }
    // As a feature of a part.
    Document part(DocumentType::Part);
    Feature gear;
    gear.type = FeatureType::Gear;
    gear.params = paramsOf(helical);
    part.addFeature(gear);
    const auto built = ctrl3d::geom::buildModel(*kernel, part);
    INFO((built.errors.empty() ? "" : built.errors.front()));
    REQUIRE(built.errors.empty());
    CHECK(kernel->volume(built.shape) == Approx(areaOf(outline(helical, 0.0005)) * helical.width).epsilon(2e-4));
    CHECK(specOf(paramsOf(helical)) == helical);
    CHECK(featureTypeFromString("Gear") == FeatureType::Gear);
}

namespace {

bool inside(const std::vector<Point2>& poly, const Point2& p) {
    bool in = false;
    for (std::size_t i = 0, j = poly.size() - 1; i < poly.size(); j = i++) {
        if ((poly[i].y > p.y) != (poly[j].y > p.y) &&
            p.x < (poly[j].x - poly[i].x) * (p.y - poly[i].y) / (poly[j].y - poly[i].y) + poly[i].x) {
            in = !in;
        }
    }
    return in;
}

// The cut outline of a placed gear in the plane, as polygons (outer, holes).
std::vector<std::vector<Point2>> placedOutline(const Placed& g) {
    const Profile p = outline(g.gear, 0.001);
    std::vector<std::vector<Point2>> out;
    const auto take = [&](const Loop& loop) {
        std::vector<Point2> poly;
        const std::vector<Point2> pts = loop.isCircle ? ctrl3d::core::outline(loop, 0.01) : loop.points;
        for (const Point2& q : pts) {
            const auto m = g.placement.apply({q.x, q.y, 0.0});
            poly.push_back({m[0], m[1]});
        }
        out.push_back(poly);
    };
    take(p.outer);
    for (const Loop& h : p.holes) take(h);
    return out;
}

bool inMaterial(const std::vector<std::vector<Point2>>& g, const Point2& p) {
    if (!inside(g[0], p)) return false;
    for (std::size_t i = 1; i < g.size(); ++i) {
        if (inside(g[i], p)) return false;
    }
    return true;
}

// How many points of one gear's outline lie in another's material.
int overlap(const Placed& a, const Placed& b) {
    const auto pa = placedOutline(a);
    const auto pb = placedOutline(b);
    int count = 0;
    for (const auto& loop : pb) {
        for (const Point2& q : loop) count += inMaterial(pa, q) ? 1 : 0;
    }
    return count;
}

}  // namespace

TEST_CASE("gear: pairs and planetary sets are laid out in mesh, teeth in spaces", "[gear]") {
    Pair pair;
    pair.pinion = spur(19);
    pair.wheel = spur(42);
    pair.pinion.thinning = pair.wheel.thinning = 0.05;
    auto placed = layout(pair);
    REQUIRE(placed.size() == 2);
    CHECK(overlap(placed[0], placed[1]) == 0);
    CHECK(overlap(placed[1], placed[0]) == 0);
    // Turned half a tooth out of phase, they would cut into each other.
    Placed wrong = placed[1];
    wrong.placement = wrong.placement * Transform::rotation(0, 0, 1, kPi / 42.0);
    CHECK(overlap(placed[0], wrong) > 0);

    Pair in;
    in.pinion = spur(17);
    in.wheel = spur(55);
    in.wheel.kind = Kind::Internal;
    in.wheel.addendum = 0.8;
    in.pinion.thinning = in.wheel.thinning = 0.05;
    placed = layout(in);
    CHECK(overlap(placed[0], placed[1]) == 0);
    CHECK(overlap(placed[1], placed[0]) == 0);

    Pair rack;
    rack.pinion = spur(20);
    rack.wheel = spur(14);
    rack.wheel.kind = Kind::Rack;
    rack.pinion.thinning = rack.wheel.thinning = 0.05;
    placed = layout(rack);
    CHECK(overlap(placed[0], placed[1]) == 0);
    CHECK(overlap(placed[1], placed[0]) == 0);

    for (const auto& [sun, planet, ring, n] : {std::tuple{20, 16, 52, 3}, std::tuple{20, 20, 60, 4}, std::tuple{18, 21, 60, 3}}) {
        Planetary set;
        set.sun = sun;
        set.planet = planet;
        set.ring = ring;
        set.planets = n;
        set.module = 1.0;
        set.thinning = 0.03;
        const PlanetaryCheck c = checkPlanetary(set);
        INFO(sun << "/" << planet << "/" << ring << " x" << n << " " << (c.problems.empty() ? "" : c.problems.front()));
        REQUIRE(c.problems.empty());
        placed = layout(set);
        REQUIRE(placed.size() == static_cast<std::size_t>(2 + n));
        for (int i = 0; i < n; ++i) {
            Placed p = placed[2 + i];
            CHECK(overlap(placed[0], p) == 0);
            CHECK(overlap(p, placed[0]) == 0);
            CHECK(overlap(placed[1], p) == 0);
            CHECK(overlap(p, placed[1]) == 0);
        }
    }
    // A part that is the gear.
    const Document doc = part(spur(30, 1.5));
    CHECK(doc.name() == "Gear m1.5 z30");
    REQUIRE(fromProperties(doc.properties()));
    CHECK(fromProperties(doc.properties())->teeth == 30);
    Spec h = spur(23);
    h.helixAngle = -20.0;
    CHECK(designation(h) == "Helical gear m2 z23 β20° L");
}

TEST_CASE("gear: trains turn: every gear on its joint, coupled to the input, in mesh at every angle", "[gear]") {
    // The gears where the joints put them with the input at 'value'.
    const auto turned = [](const Train& t, double value) {
        TrainAssembly a = assemble(t);
        driveJoint(a.joints, 1, value);
        applyJoints(a.components, a.joints);
        std::vector<Placed> out = t.gears;
        for (std::size_t i = 0; i < out.size(); ++i) out[i].placement = a.components[i].placement;
        return out;
    };
    const auto clear = [&](const Train& t, double value) {
        const auto g = turned(t, value);
        int hits = 0;
        for (std::size_t i = 0; i < g.size(); ++i) {
            for (std::size_t j = 0; j < g.size(); ++j) {
                if (i != j) hits += overlap(g[i], g[j]);
            }
        }
        return hits;
    };
    Pair pair;
    pair.pinion = spur(19);
    pair.wheel = spur(42);
    pair.pinion.thinning = pair.wheel.thinning = 0.05;
    Train t = train(pair);
    REQUIRE(t.joints.size() == 2);
    CHECK(t.joints[1].ratio == Approx(-19.0 / 42.0));
    CHECK(t.ratio == Approx(-42.0 / 19.0));
    for (double v : {0.0, 3.7, 9.47, 25.0, 181.3, 397.0}) CHECK(clear(t, v) == 0);
    // A wheel that does not follow its pinion cuts into it.
    Train stuck = t;
    stuck.joints[1].ratio = 0.0;
    CHECK(clear(stuck, 5.0) > 0);
    // The wheel turns the other way, 19/42 as far.
    TrainAssembly a = assemble(t);
    driveJoint(a.joints, 1, 84.0);
    CHECK(a.joints[1].value == Approx(-38.0));

    Pair in;
    in.pinion = spur(17);
    in.wheel = spur(55);
    in.wheel.kind = Kind::Internal;
    in.wheel.addendum = 0.8;
    in.pinion.thinning = in.wheel.thinning = 0.05;
    t = train(in);
    CHECK(t.joints[1].ratio == Approx(17.0 / 55.0));
    for (double v : {0.0, 6.1, 33.0, 250.0}) CHECK(clear(t, v) == 0);

    Pair rack;
    rack.pinion = spur(20);
    rack.wheel = spur(30);
    rack.wheel.kind = Kind::Rack;
    rack.pinion.thinning = rack.wheel.thinning = 0.05;
    t = train(rack);
    REQUIRE(t.joints[1].slides);
    CHECK(t.joints[1].ratio == Approx(kPi * geometry(rack.pinion).reference / 360.0));  // r π / 180 mm per degree
    CHECK(t.joints[0].high > 30.0);
    for (double v : {0.0, 4.4, 20.0, -35.0, t.joints[0].high}) CHECK(clear(t, v) == 0);

    for (const Held held : {Held::Ring, Held::Carrier, Held::Sun}) {
        Planetary set;
        set.sun = 20;
        set.planet = 16;
        set.ring = 52;
        set.planets = 3;
        set.thinning = 0.03;
        t = train(set, held);
        INFO(heldName(held));
        REQUIRE(t.carrier);
        CHECK(t.joints.size() == 5);
        CHECK(t.gears[2].gear.bore > 0.0);
        for (double v : {0.0, 2.3, 17.0, 90.0, 333.0}) CHECK(clear(t, v) == 0);
    }
    t = train(Planetary{}, Held::Ring);
    CHECK(t.ratio == Approx(3.6));
    // The input turned 3.6 times takes the carrier round once.
    a = assemble(t);
    driveJoint(a.joints, 1, 3.6 * 360.0);
    CHECK(a.joints[1].value == Approx(360.0));
    CHECK(heldFrom("carrier") == Held::Carrier);
    CHECK_FALSE(heldFrom("planet"));
    // The frame and the carrier are parts with a body.
    const auto bodies = [](const Document& d) {
        return std::count_if(d.features().begin(), d.features().end(), [](const Feature& f) { return f.type == FeatureType::Extrude; });
    };
    CHECK(bodies(framePart(t)) == 1);
    CHECK(bodies(carrierPart(t)) == 1 + 2 * 3 + 1);  // hub, an arm and a boss to each planet, the pins
}

TEST_CASE("gear: a helical pair meshes along its whole face width", "[gear]") {
    const auto kernel = ctrl3d::geom::createKernel();
    if (!kernel->isExact()) return;
    Pair pair;
    pair.pinion = spur(17, 2.0, 0.2);
    pair.wheel = spur(31, 2.0);
    pair.pinion.helixAngle = 20.0;
    pair.wheel.helixAngle = -20.0;
    pair.pinion.width = pair.wheel.width = 30.0;
    pair.pinion.thinning = pair.wheel.thinning = 0.04;
    REQUIRE(rate(pair).problems.empty());
    const auto placed = layout(pair);
    std::vector<ctrl3d::geom::Shape> solids;
    for (const Placed& p : placed) solids.push_back(kernel->transformed(ctrl3d::geom::gearSolid(*kernel, p.gear), p.placement));
    const double whole = kernel->volume(solids[0]);
    const double shared = whole - kernel->volume(kernel->cut(solids[0], solids[1]));
    CHECK(shared < 1e-3);
    // Section by section, as the teeth turn with the height: the opposite hands stay in mesh, the
    // same hand on both cuts into the mate.
    const auto overlapAt = [](Pair p, double height) {
        auto placed = layout(p);
        for (Placed& g : placed) {
            const double turn = height * std::tan(g.gear.helixAngle * kPi / 180.0) / (geometry(g.gear).reference / 2.0);
            g.placement = g.placement * Transform::rotation(0, 0, 1, turn);
        }
        return overlap(placed[0], placed[1]) + overlap(placed[1], placed[0]);
    };
    Pair wrong = pair;
    wrong.wheel.helixAngle = 20.0;
    for (const double h : {0.0, 10.0, 20.0, 30.0}) {
        CHECK(overlapAt(pair, h) == 0);
        if (h > 0.0) CHECK(overlapAt(wrong, h) > 0);
    }
}

TEST_CASE("gear: bevel gears, straight and spiral: cones by ISO 23509, teeth to the apex, a pair in mesh that turns", "[gear]") {
    // The usual example (KHK, m 3, 20 / 40 teeth at 90°): δ1 26.565°, Re 67.082, dae 65.367 and 122.683.
    Spec pinion = spur(20, 3.0);
    pinion.kind = Kind::Bevel;
    pinion.mateTeeth = 40;
    pinion.width = 20.0;
    pinion.thinning = 0.06;
    Spec wheel = pinion;
    wheel.teeth = 40;
    wheel.mateTeeth = 20;
    const BevelGeometry b1 = bevel(pinion), b2 = bevel(wheel);
    CHECK(b1.pitchAngle == Approx(26.5651).margin(1e-4));
    CHECK(b2.pitchAngle == Approx(63.4349).margin(1e-4));
    CHECK(b1.coneDistance == Approx(67.0820).margin(1e-4));
    CHECK(b1.outerTip == Approx(65.3666).margin(1e-4));
    CHECK(b2.outerTip == Approx(122.6833).margin(1e-4));
    CHECK(b1.addendumAngle == Approx(2.5606).margin(1e-4));  // atan(3 / 67.082)
    CHECK(b1.virtualTeeth == Approx(20.0 / std::cos(26.5651 * kPi / 180.0)).margin(1e-4));
    CHECK(problem(pinion).empty());
    CHECK(designation(pinion) == "Bevel gear m3 z20 / z40");
    CHECK(specOf(paramsOf(pinion)) == pinion);
    CHECK(*fromProperties(properties(pinion)) == pinion);
    CHECK(kindFrom("bevel") == Kind::Bevel);
    // Every section square to the axis is one loop scaled about the apex: the flanks are lines through it.
    const Loop at60 = bevelSection(pinion, 60.0), at30 = bevelSection(pinion, 30.0);
    REQUIRE(at60.points.size() == at30.points.size());
    for (std::size_t i = 0; i < at60.points.size(); i += 7) {
        CHECK(at30.points[i].x == Approx(at60.points[i].x / 2.0).margin(1e-9));
        CHECK(at30.points[i].y == Approx(at60.points[i].y / 2.0).margin(1e-9));
    }
    // The pitch point of the heel lies where the pitch cone meets the back cone.
    Spec wide = pinion;
    wide.width = 30.0;
    CHECK_FALSE(problem(wide).empty());  // more than Re / 3
    Spec lone = pinion;
    lone.mateTeeth = 0;
    CHECK_FALSE(problem(lone).empty());
    // The pair.
    Pair pair;
    pair.pinion = pinion;
    pair.wheel = wheel;
    pair.torque = 50.0;
    pair.speed = 1000.0;
    const Rating r = rate(pair);
    INFO((r.problems.empty() ? std::string() : r.problems.front()));
    CHECK(r.problems.empty());
    CHECK(r.ratio == Approx(2.0));
    CHECK(r.contactRatio > 1.4);
    CHECK(r.backlash == Approx(0.12));
    CHECK(r.axialForce == Approx(r.tangentialForce * std::tan(20.0 * kPi / 180.0) * std::sin(b1.pitchAngle * kPi / 180.0)));
    CHECK(r.contactSafety1 > 1.0);
    Pair odd = pair;
    odd.wheel.mateTeeth = 21;
    CHECK_FALSE(rate(odd).problems.empty());
    const Train t = train(pair);
    REQUIRE(t.joints.size() == 2);
    CHECK(t.joints[1].ratio == Approx(-0.5));
    CHECK(t.joints[1].direction[0] == Approx(1.0));
    CHECK(t.joints[1].direction[2] == Approx(0.0).margin(1e-12));

    const auto kernel = ctrl3d::geom::createKernel();
    if (!kernel->isExact()) return;
    const auto start = std::chrono::steady_clock::now();
    const ctrl3d::geom::Shape one = ctrl3d::geom::gearSolid(*kernel, pinion);
    const ctrl3d::geom::Shape two = ctrl3d::geom::gearSolid(*kernel, wheel);
    const double seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
    REQUIRE_FALSE(one.isNull());
    REQUIRE_FALSE(two.isNull());
    CHECK(seconds < 6.0);
    CHECK(kernel->solids(one) == 1);
    // Its volume lies between the cones: more than the root cone's frustum, less than the face cone's.
    const double v1 = kernel->volume(one);
    const auto frustum = [&](double angle) {
        const double t = std::tan(angle * kPi / 180.0), z0 = b1.front, z1 = b1.back;
        return kPi / 3.0 * t * t * (z1 * z1 * z1 - z0 * z0 * z0);
    };
    CHECK(v1 > 0.8 * frustum(b1.rootAngle));
    CHECK(v1 < 1.2 * frustum(b1.faceAngle));
    // In mesh: the two turned together by the train never share material; the wheel half a tooth off does.
    const auto shared = [&](double input, double wheelOff) {
        TrainAssembly a = assemble(t);
        driveJoint(a.joints, 1, input);
        applyJoints(a.components, a.joints);
        const auto turn = Transform::rotation(0, 0, 1, wheelOff * kPi / 180.0);
        const auto p0 = kernel->transformed(one, a.components[0].placement);
        const auto p1 = kernel->transformed(two, a.components[1].placement * turn);
        return kernel->volume(p0) - kernel->volume(kernel->cut(p0, p1));
    };
    for (const double v : {0.0, 7.0}) CHECK(shared(v, 0.0) < 0.05);
    CHECK(shared(0.0, 4.5) > 5.0);
    // A spiral bevel pair: the same spiral angle, opposite hands, in mesh as it turns.
    Pair spiralPair = pair;
    spiralPair.pinion.helixAngle = 35.0;
    spiralPair.wheel.helixAngle = -35.0;
    const Rating sr = rate(spiralPair);
    INFO((sr.problems.empty() ? std::string() : sr.problems.front()));
    CHECK(sr.problems.empty());
    CHECK(sr.overlapRatio > 1.0);
    CHECK(sr.axialForce > r.axialForce);  // the spiral pushes the pinion out of mesh
    CHECK(designation(spiralPair.pinion) == "Spiral bevel gear m3 z20 β35° R / z40");
    Pair sameHand = spiralPair;
    sameHand.wheel.helixAngle = 35.0;
    CHECK_FALSE(rate(sameHand).problems.empty());
    {
        const auto t0 = std::chrono::steady_clock::now();
        const ctrl3d::geom::Shape s1 = ctrl3d::geom::gearSolid(*kernel, spiralPair.pinion);
        const ctrl3d::geom::Shape s2 = ctrl3d::geom::gearSolid(*kernel, spiralPair.wheel);
        // (About 4 s alone; a loaded test machine takes longer.)
        CHECK(std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() < 9.0);
        REQUIRE_FALSE(s1.isNull());
        REQUIRE_FALSE(s2.isNull());
        CHECK(kernel->solids(s1) == 1);
        // As much material as the straight pair, near enough (the teeth are only bent round).
        CHECK(kernel->volume(s1) == Approx(kernel->volume(one)).epsilon(0.03));
        const Train st = train(spiralPair);
        const auto sharedSpiral = [&](double input, double wheelOff) {
            TrainAssembly a = assemble(st);
            driveJoint(a.joints, 1, input);
            applyJoints(a.components, a.joints);
            const auto turn = Transform::rotation(0, 0, 1, wheelOff * kPi / 180.0);
            const auto p0 = kernel->transformed(s1, a.components[0].placement);
            const auto p1 = kernel->transformed(s2, a.components[1].placement * turn);
            return kernel->volume(p0) - kernel->volume(kernel->cut(p0, p1));
        };
        // (Within a cubic millimetre: the sections are the transverse ones, not the cutter's.)
        for (const double v : {0.0, 7.0}) CHECK(sharedSpiral(v, 0.0) < 1.0);
        CHECK(sharedSpiral(0.0, 4.5) > 5.0);
    }
    // A hub on the back face with a keyway through it.
    Spec hubbed = wheel;
    hubbed.bore = 25.0;
    hubbed.shaft = Shaft::Keyway;
    hubbed.hub = Hub::Back;
    hubbed.hubLength = 15.0;
    REQUIRE(problem(hubbed).empty());
    const ctrl3d::geom::Shape withHub = ctrl3d::geom::gearSolid(*kernel, hubbed);
    REQUIRE_FALSE(withHub.isNull());
    const Body hb = body(hubbed);
    const double hubVolume = kPi * hb.hubDiameter * hb.hubDiameter / 4.0 * 15.0;
    const double holeCut = kPi * 12.5 * 12.5 * (b2.back - b2.front + 15.0);
    CHECK(kernel->volume(withHub) == Approx(kernel->volume(two) + hubVolume - holeCut).epsilon(0.02));
}

TEST_CASE("gear: a worm and its wheel: DIN 3975, a ZA thread, the throat, in mesh as they turn", "[gear]") {
    Spec w = spur(2, 2.0);
    w.kind = Kind::Worm;
    w.mateTeeth = 40;
    w.width = 60.0;
    w.diameterQuotient = 10.0;
    w.thinning = 0.08;
    Spec wheel = spur(40, 2.0);
    wheel.kind = Kind::WormWheel;
    wheel.mateTeeth = 2;
    wheel.width = 14.0;
    wheel.diameterQuotient = 10.0;
    wheel.thinning = 0.08;
    const WormGeometry g = worm(wheel);
    CHECK(g.leadAngle == Approx(11.3099).margin(1e-4));  // atan(2 / 10)
    CHECK(g.wormPitch == Approx(20.0));
    CHECK(g.wormTip == Approx(24.0));
    CHECK(g.wheelPitch == Approx(80.0));
    CHECK(g.wheelThroat == Approx(84.0));
    CHECK(g.centreDistance == Approx(50.0));
    CHECK(g.throatRadius == Approx(8.0));
    CHECK(g.lead == Approx(4.0 * kPi));
    CHECK(problem(w).empty());
    CHECK(problem(wheel).empty());
    CHECK(designation(w) == "Worm ZA m2 z2 q10");
    CHECK(designation(wheel) == "Worm wheel m2 z40 / z2 q10");
    CHECK(specOf(paramsOf(wheel)) == wheel);
    CHECK(*fromProperties(properties(w)) == w);
    Spec wide = wheel;
    wide.width = 16.0;
    CHECK_FALSE(problem(wide).empty());
    Pair pair;
    pair.pinion = w;
    pair.wheel = wheel;
    pair.torque = 3.0;
    pair.speed = 1450.0;
    pair.wheelMaterial = "CuSn12 bronze";
    const Rating r = rate(pair);
    INFO((r.problems.empty() ? std::string() : r.problems.front()));
    CHECK(r.problems.empty());
    CHECK(r.ratio == Approx(20.0));
    CHECK(r.centreDistance == Approx(50.0));
    CHECK(r.efficiency > 0.7);
    CHECK(r.efficiency < 0.95);
    CHECK_FALSE(r.selfLocking);
    CHECK(r.outputTorque == Approx(3.0 * 20.0 * r.efficiency).epsilon(1e-9));
    // AGMA 6034 by hand: C 1.969 in, Cs 720 + 10.37 C³ = 799.1, Dm 3.150 in, Fe 0.5276 in (the wheel,
    // under 0.67 d1), Cm (mG 20) 0.82, Cv (305 ft/min) 0.4713: 407.9 lbf = 1814.4 N.
    CHECK(r.allowedForce == Approx(1814.44).epsilon(1e-4));
    CHECK(r.contactSafety2 == Approx(1814.44 / r.axialForce).epsilon(1e-4));
    CHECK(r.contactSafety2 > 1.0);
    CHECK(r.bendingSafety2 > 1.2);
    CHECK(r.powerLoss == Approx(3.0 * 1450.0 * kPi / 30.0 * (1.0 - r.efficiency)).epsilon(1e-9));
    Pair heavy = pair;
    heavy.torque = 10.0;  // 166 N·m out of a 50 mm worm pair: far beyond it
    CHECK_FALSE(rate(heavy).problems.empty());
    Pair steel = pair;
    steel.wheelMaterial = "C45 normalised";
    CHECK(rate(steel).allowedForce == 0.0);  // not rated: AGMA 6034 is for bronze wheels
    Pair locking = pair;
    locking.pinion.teeth = locking.wheel.mateTeeth = 1;
    locking.pinion.diameterQuotient = locking.wheel.diameterQuotient = 16.0;
    locking.speed = 10.0;
    CHECK(rate(locking).selfLocking);
    const Train t = train(pair);
    REQUIRE(t.joints.size() == 2);
    CHECK(t.joints[1].ratio == Approx(-2.0 / 40.0));
    CHECK(t.joints[0].direction[0] == Approx(1.0));

    const auto kernel = ctrl3d::geom::createKernel();
    if (!kernel->isExact()) return;
    const auto start = std::chrono::steady_clock::now();
    const ctrl3d::geom::Shape one = ctrl3d::geom::gearSolid(*kernel, w);
    const ctrl3d::geom::Shape two = ctrl3d::geom::gearSolid(*kernel, wheel);
    const double seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
    REQUIRE_FALSE(one.isNull());
    REQUIRE_FALSE(two.isNull());
    CHECK(seconds < 12.0);
    CHECK(kernel->solids(one) == 1);
    CHECK(kernel->solids(two) == 1);
    // The worm's volume: its core and two starts of thread, a trapezoid's area swept round.
    const double ra = 12.0, rf = 7.5, px = 2.0 * kPi;
    CHECK(kernel->volume(one) > kPi * rf * rf * 60.0);
    CHECK(kernel->volume(one) < kPi * ra * ra * 60.0);
    // In mesh as the worm turns the wheel; the wheel a quarter pitch off cuts into the worm.
    const auto shared = [&](double input, double wheelOff) {
        TrainAssembly a = assemble(t);
        driveJoint(a.joints, 1, input);
        applyJoints(a.components, a.joints);
        const auto p0 = kernel->transformed(one, a.components[0].placement);
        const auto p1 = kernel->transformed(two, Transform::rotation(0, 0, 1, wheelOff * kPi / 180.0) * a.components[1].placement);
        return kernel->volume(p0) - kernel->volume(kernel->cut(p0, p1));
    };
    (void)px;
    for (const double v : {0.0, 70.0, 200.0}) CHECK(shared(v, 0.0) < 0.1);
    CHECK(shared(0.0, 360.0 / 40.0 / 2.0) > 5.0);
    // Turned the wrong way, the wheel runs into the thread.
    CHECK(shared(70.0, -2.0 * 70.0 * 2.0 / 40.0) > 5.0);
}

TEST_CASE("gear: shaft holes by the standards: keyways, flats, square, hexagon, ISO 14 and DIN 5480 splines", "[gear]") {
    // DIN 6885-1: a 20 mm shaft takes a 6 x 6 key, 2.8 deep in the hub.
    const auto key = keywayFor(20.0);
    REQUIRE(key);
    CHECK(key->width == 6.0);
    CHECK(key->hubDepth == 2.8);
    CHECK(keywayFor(22.0)->width == 6.0);
    CHECK(keywayFor(22.1)->width == 8.0);
    CHECK_FALSE(keywayFor(5.0));
    const auto reach = [](const Loop& loop, double& low, double& high) {
        low = 1e9;
        high = 0.0;
        for (const Point2& q : loop.points) {
            low = std::min(low, std::hypot(q.x, q.y));
            high = std::max(high, std::hypot(q.x, q.y));
        }
    };
    Spec g = spur(40, 2.0);
    g.bore = 20.0;
    g.shaft = Shaft::Keyway;
    Loop hole = shaftLoop(g);
    double top = 0.0;
    for (const Point2& q : hole.points) top = std::max(top, q.y);
    CHECK(top == Approx(10.0 + 2.8));  // d + t2 = 22.8 across
    // The circle, less the cap the slot replaces, and the slot.
    const double cap = 100.0 * std::asin(0.3) - std::sqrt(91.0) * 3.0;
    CHECK(area(hole) == Approx(kPi * 100.0 - cap + 6.0 * (12.8 - std::sqrt(91.0))).epsilon(1e-9));
    CHECK(body(g).shaft == "Ø20 H7, keyway DIN 6885 6 x 6 (hub 6 JS9, d + t2 = 22.8)");
    g.shaft = Shaft::TwoKeyways;
    CHECK(area(shaftLoop(g)) == Approx(kPi * 100.0 - 2.0 * cap + 2.0 * 6.0 * (12.8 - std::sqrt(91.0))).epsilon(1e-9));
    // Flats, a square, a hexagon.
    g.shaft = Shaft::DFlat;
    g.flat = 18.0;
    hole = shaftLoop(g);
    for (const Point2& q : hole.points) CHECK(q.y <= 8.0 + 1e-9);
    g.shaft = Shaft::DoubleD;
    g.flat = 16.0;
    hole = shaftLoop(g);
    CHECK(hole.points.size() == 4);
    g.shaft = Shaft::Square;
    CHECK(area(shaftLoop(g)) == Approx(400.0));
    g.shaft = Shaft::Hexagon;
    CHECK(area(shaftLoop(g)) == Approx(std::sqrt(3.0) / 2.0 * 400.0));
    // ISO 14, light series 6 x 23 x 26 x 6.
    g.shaft = Shaft::SplineIso14;
    g.bore = 23.0;
    double low = 0.0, high = 0.0;
    reach(shaftLoop(g), low, high);
    CHECK(low == Approx(11.5));
    CHECK(high == Approx(13.0));
    CHECK(shaftLoop(g).points.size() == 24);
    CHECK(body(g).shaft == "ISO 14 - 6 x 23 x 26 (light series)");
    g.splineSeries = 1;
    reach(shaftLoop(g), low, high);
    CHECK(high == Approx(14.0));  // 6 x 23 x 28
    g.bore = 24.0;
    CHECK_FALSE(problem(g).empty());
    // DIN 5480: N 25 x 1.25 x 18, shift 0.45; the hub's tips on dB - 2 m, its root on dB + 0.44 m.
    const InvoluteSpline s = involuteSplineFor(25.0);
    CHECK(s.module == 1.25);
    CHECK(s.teeth == 18);
    CHECK(s.shift == Approx(0.45));
    CHECK(involuteSplineFor(30.0, 2.0).teeth == 13);
    g.shaft = Shaft::SplineDin5480;
    g.bore = 25.0;
    reach(shaftLoop(g), low, high);
    CHECK(low == Approx((25.0 - 2.5) / 2.0).margin(1e-6));
    CHECK(high == Approx((25.0 + 0.44 * 1.25) / 2.0).margin(1e-6));
    CHECK(body(g).shaft == "DIN 5480 - N25 x 1.25 x 18 x 9H");
    // Too large a hole for the teeth.
    g.shaft = Shaft::Bore;
    g.bore = 72.0;
    CHECK_FALSE(problem(g).empty());
}

TEST_CASE("gear: the body: hubs, web and its holes, set screw, chamfers, direction, rack holes", "[gear]") {
    Spec g = spur(48, 2.0);
    g.width = 24.0;
    g.bore = 25.0;
    g.shaft = Shaft::Keyway;
    g.hub = Hub::Both;
    Body b = body(g);
    REQUIRE(b.problems.empty());
    CHECK(b.hubDiameter == Approx(45.0));  // 1.8 x the bore
    CHECK(b.frontHub == Approx(25.0));
    CHECK(b.backHub == Approx(25.0));
    g.direction = Direction::Symmetric;
    CHECK(body(g).from == Approx(-12.0));
    g.direction = Direction::Reverse;
    CHECK(body(g).to == Approx(0.0));
    g.web = true;
    g.webHoles = 6;
    b = body(g);
    INFO((b.problems.empty() ? "" : b.problems.front()));
    REQUIRE(b.problems.empty());
    CHECK(b.webOuter == Approx(geometry(g).root - 12.0));
    CHECK(b.webInner == Approx(45.0));
    CHECK(b.webThickness == Approx(8.0));
    CHECK(b.webHoleDiameter > 5.0);
    g.setScrew = 6.0;
    CHECK(body(g).tapDrill == 5.0);
    g.setScrew = 7.0;
    CHECK_FALSE(problem(g).empty());
    g.setScrew = 6.0;
    g.toothChamfer = 0.5;
    g.boreChamfer = 1.0;
    g.hubChamfer = 1.0;
    CHECK(problem(g).empty());
    g.toothChamfer = 5.0;
    CHECK_FALSE(problem(g).empty());
    g.toothChamfer = 0.5;
    // The body comes back from the part's properties and the feature's parameters.
    CHECK(specOf(paramsOf(g)) == g);
    CHECK(*fromProperties(properties(g)) == g);
    bool shaftRow = false;
    for (const auto& [label, value] : dataRows(g)) shaftRow = shaftRow || label.rfind("Keyway DIN 6885", 0) == 0;
    CHECK(shaftRow);

    Spec rack = spur(30, 2.0);
    rack.kind = Kind::Rack;
    rack.width = 20.0;
    rack.rackHoles = 4;
    CHECK(problem(rack).empty());
    rack.width = 5.0;
    CHECK_FALSE(problem(rack).empty());

    const auto kernel = ctrl3d::geom::createKernel();
    if (!kernel->isExact()) return;
    const auto solid = [&](const Spec& s) {
        std::string why;
        const ctrl3d::geom::Shape shape = ctrl3d::geom::gearSolid(*kernel, s, &why);
        INFO(why);
        REQUIRE_FALSE(shape.isNull());
        return shape;
    };
    // The teeth with the shaft's hole, every kind: the outline's area times the width.
    for (const Shaft shaft : {Shaft::Bore, Shaft::Keyway, Shaft::TwoKeyways, Shaft::DFlat, Shaft::DoubleD, Shaft::Square,
                              Shaft::Hexagon, Shaft::SplineIso14, Shaft::SplineDin5480}) {
        Spec s = spur(40, 2.0);
        s.bore = shaft == Shaft::SplineIso14 ? 28.0 : 25.0;
        s.shaft = shaft;
        INFO(shaftName(shaft));
        CHECK(kernel->volume(solid(s)) == Approx(areaOf(outline(s, 0.0005)) * s.width).epsilon(3e-4));
    }
    // Hubs on both sides: two rings of the hub's diameter round the hole.
    Spec h = spur(40, 2.0);
    h.bore = 20.0;
    h.hub = Hub::Both;
    h.hubLength = 15.0;
    const double hubs = 2.0 * 15.0 * (kPi * std::pow(body(h).hubDiameter / 2.0, 2) - kPi * 100.0);
    CHECK(kernel->volume(solid(h)) == Approx(areaOf(outline(h, 0.0005)) * h.width + hubs).epsilon(3e-4));
    const auto box = kernel->boundingBox(solid(h));
    REQUIRE(box);
    CHECK((*box)[2] == Approx(-15.0).margin(1e-3));
    CHECK((*box)[5] == Approx(h.width + 15.0).margin(1e-3));
    h.direction = Direction::Reverse;
    CHECK((*kernel->boundingBox(solid(h)))[5] == Approx(15.0).margin(1e-3));
    // A web with holes takes off the recesses and the holes.
    Spec w = spur(80, 2.0);
    w.width = 30.0;
    w.bore = 30.0;
    w.web = true;
    w.webHoles = 6;
    w.hub = Hub::None;
    const Body wb = body(w);
    REQUIRE(wb.problems.empty());
    const double recess = kPi * (std::pow(wb.webOuter / 2.0, 2) - std::pow(wb.webInner / 2.0, 2)) * (30.0 - wb.webThickness);
    const double holes = wb.webHoles * kPi * std::pow(wb.webHoleDiameter / 2.0, 2) * wb.webThickness;
    CHECK(kernel->volume(solid(w)) == Approx(areaOf(outline(w, 0.0005)) * 30.0 - recess - holes).epsilon(3e-4));
    // Chamfers and a set screw take a little off; the solid stays one.
    Spec c = h;
    c.direction = Direction::Forward;
    c.toothChamfer = 0.6;
    c.boreChamfer = 1.0;
    c.hubChamfer = 1.0;
    c.setScrew = 6.0;
    const double plain = kernel->volume(solid(h));
    const double cut = kernel->volume(solid(c));
    CHECK(cut < plain);
    CHECK(cut > 0.98 * plain);
    // A helical gear's chamfered teeth are sewn from one tooth's slice, a spur gear's glued from one
    // tooth's piece of the rim: with next to no helix the two come to the same solid.
    Spec almost = c;
    almost.helixAngle = 1e-4;
    CHECK(kernel->volume(solid(almost)) == Approx(cut).epsilon(1e-4));
    Spec webbed = w;
    webbed.toothChamfer = 0.5;
    Spec webbedHelix = webbed;
    webbedHelix.helixAngle = 1e-4;
    CHECK(kernel->volume(solid(webbedHelix)) == Approx(kernel->volume(solid(webbed))).epsilon(1e-4));
    // A helical gear with a hub and a keyway.
    Spec hk = c;
    hk.helixAngle = 15.0;
    hk.shaft = Shaft::Keyway;
    CHECK(kernel->volume(solid(hk)) > 0.9 * cut);
    // A rack with four counterbored holes.
    rack.width = 20.0;
    const double before = areaOf(outline(rack, 0.0005)) * 20.0;
    const auto screw = *screwFor(6.0);
    const double drilled = 4.0 * (kPi * std::pow(screw.clearance / 2.0, 2) * (20.0 - screw.counterboreDepth) +
                                  kPi * std::pow(screw.counterbore / 2.0, 2) * screw.counterboreDepth);
    CHECK(kernel->volume(solid(rack)) == Approx(before - drilled).epsilon(3e-4));
}
