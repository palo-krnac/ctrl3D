#include "ctrl3d/core/SteelGable.h"

#include <algorithm>
#include <cmath>

namespace ctrl3d::core {

namespace {

constexpr double kPi = 3.14159265358979323846, kE = 210000.0;

const BoltSize* sizeOf(const std::string& name) {
    const auto row = std::find_if(boltSizes().begin(), boltSizes().end(), [&](const BoltSize& b) { return b.name == name; });
    return row == boltSizes().end() ? nullptr : &*row;
}
const BoltClass* classOf(const std::string& name) {
    const auto row = std::find_if(boltClasses().begin(), boltClasses().end(), [&](const BoltClass& b) { return b.name == name; });
    return row == boltClasses().end() ? nullptr : &*row;
}
double shearOf(const BoltSize& b, const BoltClass& c) {
    const double alpha = c.name == "10.9" || c.name == "4.8" || c.name == "5.8" || c.name == "6.8" ? 0.5 : 0.6;
    return alpha * c.fub * b.As / 1.25 / 1000.0;
}
double weldStrength(const SteelGrade& g, const std::string& name) {   // N/mm² on the throat
    return g.fu / (std::sqrt(3.0) * (name == "S235" ? 0.8 : name == "S275" ? 0.85 : name == "S355" ? 0.9 : 1.0) * 1.25);
}
double tens(double v) { return std::ceil(v / 10.0 - 1e-9) * 10.0; }

// A pinned foot: two anchors a side, the lightest plate that carries both the press and the pull.
double footOf(ColumnBase& b, const GablePost& p, const RolledDimensions& d, double N, double V) {
    b = {};
    b.columnKind = p.kind, b.columnSize = p.size, b.columnGrade = b.plateGrade = p.grade;
    b.af = std::max(4.0, std::ceil(0.45 * d.tf)), b.aw = std::max(3.0, std::ceil(0.45 * d.tw));
    double least = 99.0;
    ColumnBase best = b;
    for (const auto& [m, hef] : std::vector<std::pair<int, double>>{{16, 200.0}, {20, 250.0}, {20, 300.0}, {24, 400.0}, {30, 500.0}}) {
        for (const double tp : {15.0, 20.0, 25.0, 30.0}) {
            ColumnBase t = b;
            t.anchor = "M" + std::to_string(m), t.anchorClass = "8.8";
            t.hef = hef, t.tp = tp, t.outside = true;
            t.ea = tens(1.5 * m + b.af * std::sqrt(2.0) + 12.0);
            t.lp = tens(d.h + 2.0 * t.ea + 4.0 * m);
            t.wa = std::max(tens(0.6 * d.b), 3.0 * m + 20.0);
            t.bp = tens(std::max(d.b + 40.0, t.wa + 4.0 * m));
            double worst = 0.0;
            for (const double axial : {N, 0.0}) {
                t.axial = axial, t.shear = V;
                const auto c = checkColumnBase(t);
                worst = std::max(worst, c ? c->worst : 99.0);
            }
            if (worst < least) least = worst, best = t;
            if (worst <= 1.0) return b = t, worst;
        }
    }
    b = best;
    return least;
}

}  // namespace

std::optional<GablePostCheck> checkGablePost(const GablePost& p) {
    const auto v = toolboxSection(p.kind, p.size);
    const auto d = rolledDimensions(p.kind, p.size);
    const SteelGrade* grade = findSteelGrade(p.grade);
    const BoltSize* bolt = sizeOf(p.bolt);
    const BoltClass* strength = classOf(p.boltClass);
    if (!v || !d || grade == nullptr || bolt == nullptr || strength == nullptr || p.length < 1000.0 || p.width < 300.0 || p.hallLength < 1000.0 || p.hallSpan < 1000.0 || p.height < 1000.0 ||
        p.railPitch <= 0.0 || p.limit <= 0.0 || p.fin < 5.0 || p.finWidth < 50.0 || p.lever < 20.0) return std::nullopt;
    GablePostCheck c;
    c.pressure = windPressure(p.wind, p.terrain, p.height);
    // Table 7.1: onto it with the wind along the hall; off it at the back of that wind, and as a
    // side wall with the wind across, its zones A, B, C from the windward corner.
    const double hd = p.height / p.hallLength;
    const double D = 0.7 + 0.1 * std::clamp((hd - 0.25) / 0.75, 0.0, 1.0), E = -(0.3 + 0.2 * std::clamp((hd - 0.25) / 0.75, 0.0, 1.0));
    const double e = std::min(p.hallLength, 2.0 * p.height), low = p.from - p.width / 2.0, high = p.from + p.width / 2.0;
    const auto share = [&](double a, double b) { return std::max(0.0, std::min(high, b) - std::max(low, a)) / p.width; };
    const double A = share(-1e9, e / 5.0), B = share(e / 5.0, e), side = -1.2 * A - 0.8 * B - 0.5 * (1.0 - A - B);
    c.cpIn = D - p.insideSuction;
    c.cpOut = std::min(side, E) - p.insidePressure;
    const double L = p.length / 1000.0, w = p.width / 1000.0;
    c.wIn = p.gammaQ * c.cpIn * c.pressure.qp * w;
    c.wOut = -p.gammaQ * c.cpOut * c.pressure.qp * w;
    c.N = p.gammaG * (v->mass * 9.81 / 1000.0 * L + p.cladding * w * L);
    const double most = std::max(c.wIn, c.wOut);
    c.M = most * L * L / 8.0;
    c.V = c.head = most * L / 2.0;
    const double held = std::min(p.railPitch, p.length);
    const auto in = checkMember(p.kind, p.size, p.grade, {.N = c.N, .My = c.wIn * L * L / 8.0, .Vz = c.wIn * L / 2.0, .LcrY = p.length, .LcrZ = p.length, .LcrLT = held, .C1 = 1.0});
    // Pulled off, its inside flange is pressed and free from the foot to the head.
    const auto out = checkMember(p.kind, p.size, p.grade, {.N = c.N, .My = c.wOut * L * L / 8.0, .Vz = c.wOut * L / 2.0, .LcrY = p.length, .LcrZ = p.length, .LcrLT = p.length, .C1 = 1.13});
    if (!in || !out) return std::nullopt;
    c.in = *in, c.out = *out;
    c.sag = 5.0 / 384.0 * most / p.gammaQ * std::pow(p.length, 4.0) / (kE * v->Iy);
    c.useSag = c.sag / (p.length / p.limit);
    // Its head: the bolts slide in upright slots, so the rafter's sag does not press on the post.
    const double each = c.head / 2.0, t = std::min(d->tw, p.fin);
    c.boltRd = shearOf(*bolt, *strength);
    const double e1 = 1.5 * bolt->d0, ab = std::min({e1 / (3.0 * bolt->d0), strength->fub / grade->fu, 1.0});
    c.bearingRd = 0.6 * 2.5 * ab * grade->fu * bolt->d * t / 1.25 / 1000.0;   // Table 3.4: slots across the force
    c.useBolts = each / c.boltRd;
    c.useBearing = each / c.bearingRd;
    c.finMoment = c.head * p.lever / 1000.0;
    c.finRd = p.fin * p.finWidth * p.finWidth / 6.0 * grade->fy40 / 1e6;
    c.useFin = c.finMoment / c.finRd;
    const double run = p.finWidth - 2.0 * p.finWeld;
    const double line = std::hypot(c.head * 1000.0 / (2.0 * run), c.finMoment * 1e6 / (2.0 * run * run / 6.0));
    c.useWeld = line / p.finWeld / weldStrength(*grade, p.grade);
    c.useBase = footOf(c.base, p, *d, c.N, c.V);
    const auto decides = [&](double use, const char* what) { if (use > c.worst) c.worst = use, c.decides = what; };
    decides(c.in.worst, "the gable's post pressed in");
    decides(c.out.worst, "the gable's post pulled out");
    decides(c.useSag, "the gable's post: its deflection");
    decides(std::max({c.useBolts, c.useBearing, c.useFin, c.useWeld}), "the gable's post: its head");
    decides(c.useBase, "the gable's post: its foot");
    c.notes.push_back("the gable's posts are guided at the head in upright slots: the rafter does not rest on them");
    c.notes.push_back("the posts' head forces go through the rafter's stiffeners there into the roof's bracing");
    return c;
}

std::optional<GablePost> designGablePost(const GablePost& given) {
    GablePost p = given;
    std::vector<std::pair<double, std::string>> sizes;
    for (const std::string& size : toolboxSizes(p.kind))
        if (const auto v = toolboxSection(p.kind, size)) sizes.push_back({v->mass, size});
    std::sort(sizes.begin(), sizes.end());
    for (const auto& [mass, size] : sizes) {
        p.size = size;
        for (const auto& [bolt, fin, wide] : std::vector<std::tuple<const char*, double, double>>{{"M16", 10.0, 110.0}, {"M20", 12.0, 130.0}, {"M20", 15.0, 160.0}, {"M24", 20.0, 180.0}}) {
            const auto d = rolledDimensions(p.kind, size);
            if (!d || d->h - 2.0 * (d->tf + d->r) < wide - 30.0) continue;   // its bolts have to fit the web
            p.bolt = bolt, p.fin = fin, p.finWidth = wide, p.finWeld = std::ceil(0.5 * fin);
            const auto c = checkGablePost(p);
            if (!c) return std::nullopt;
            if (c->worst <= 1.0) return p;
            if (std::max({c->in.worst, c->out.worst, c->useSag, c->useBase}) > 1.0) break;
        }
    }
    return std::nullopt;
}

double flyGauge(const FlyBrace& b) {
    const auto d = rolledDimensions(b.kind, b.size);
    return d ? std::round(0.55 * std::max(d->h, d->b)) : 0.0;
}

std::optional<FlyCheck> checkFlyBrace(const FlyBrace& b) {
    const auto v = toolboxSection(b.kind, b.size);
    const auto d = rolledDimensions(b.kind, b.size);
    const SteelGrade* grade = findSteelGrade(b.grade);
    const BoltSize* bolt = sizeOf(b.bolt);
    const BoltClass* strength = classOf(b.boltClass);
    if (!v || !d || (b.kind != ToolboxKind::EqualAngle && b.kind != ToolboxKind::UnequalAngle) || grade == nullptr || bolt == nullptr || strength == nullptr || b.rise < 50.0 || b.angle < 20.0 || b.angle > 70.0 ||
        b.pressed < 0.0 || b.purlinSpan < 500.0) return std::nullopt;
    const double leg = std::max(d->h, d->b), g = flyGauge(b), e2 = leg - g;
    if (e2 < 1.2 * bolt->d0 || g < d->tw + d->r + bolt->d0 / 2.0) return std::nullopt;
    FlyCheck c;
    const double turn = b.angle * kPi / 180.0;
    c.hold = 0.025 * b.pressed;
    c.force = c.hold / std::cos(turn);
    c.length = b.rise / std::sin(turn);
    const auto m = checkMember(b.kind, b.size, b.grade, {.N = std::max(c.force, 0.001), .LcrY = c.length, .LcrZ = c.length});
    if (!m) return std::nullopt;
    c.NbRd = std::min({m->NbRdY, m->NbRdZ, m->NbRdV > 0.0 ? m->NbRdV : 1e9});
    // One bolt on one leg: it is pressed off its middle, half the resistance is left by (6.61) with
    // the moment of that offset.
    const double heel = std::min(v->cy, v->cz), off = heel + b.plate / 2.0, W = v->Iz / (leg - heel);
    c.useBuckling = c.force / c.NbRd + c.force * off * 1000.0 / (W * grade->fy40);
    c.NuRd = 2.0 * (e2 - 0.5 * bolt->d0) * d->tw * grade->fu / 1.25 / 1000.0;   // EN 1993-1-8 3.10.3
    c.useNet = c.force / c.NuRd;
    const double e1 = 2.0 * bolt->d0, ab = std::min({e1 / (3.0 * bolt->d0), strength->fub / grade->fu, 1.0}), k1 = std::min(2.8 * e2 / bolt->d0 - 1.7, 2.5);
    c.boltRd = std::min(shearOf(*bolt, *strength), k1 * ab * grade->fu * bolt->d * std::min(d->tw, b.plate) / 1.25 / 1000.0);
    c.useBolt = c.force / c.boltRd;
    // Its pull off the purlin: a couple of the hold and the frame's height, falling along the purlin.
    c.purlinMoment = c.hold * b.rise / 1000.0 * (1.0 - b.rise / std::tan(turn) / b.purlinSpan);
    c.worst = std::max({c.useBuckling, c.useNet, c.useBolt});
    return c;
}

std::optional<FlyBrace> designFlyBrace(const FlyBrace& given) {
    FlyBrace b = given;
    std::vector<std::pair<double, std::string>> sizes;
    for (const std::string& size : toolboxSizes(b.kind))
        if (const auto v = toolboxSection(b.kind, size); v && v->mass > 3.0) sizes.push_back({v->mass, size});
    std::sort(sizes.begin(), sizes.end());
    for (const auto& [mass, size] : sizes) {
        b.size = size;
        for (const char* bolt : {"M12", "M16", "M20"}) {
            b.bolt = bolt;
            const auto c = checkFlyBrace(b);
            if (c && c->worst <= 1.0) return b;
        }
    }
    return std::nullopt;
}

}  // namespace ctrl3d::core
