#include "ctrl3d/core/SteelCrane.h"

#include <algorithm>
#include <cmath>

namespace ctrl3d::core {

namespace {

constexpr double kE = 210000.0;

double betaOf(const std::string& grade) { return grade == "S235" ? 0.8 : grade == "S275" ? 0.85 : grade == "S355" ? 0.9 : 1.0; }

// EN 1993-1-9 Figure 7.1: the range Δσ of slope 3 that 2·10⁶ cycles allow is the detail itself; the
// damage equivalent factors λ already turn the crane's life into them.
const std::array<double, 10> kLambdaSigma = {0.198, 0.250, 0.315, 0.397, 0.500, 0.630, 0.794, 1.000, 1.260, 1.587};
const std::array<double, 10> kLambdaTau = {0.379, 0.436, 0.500, 0.575, 0.660, 0.758, 0.871, 1.000, 1.149, 1.320};

}  // namespace

const std::vector<std::pair<double, const char*>>& craneDetails() {
    static const std::vector<std::pair<double, const char*>> all = {
        {160.0, "160: the rolled section alone"}, {90.0, "90: holes with bolts that are not preloaded"}, {80.0, "80: a stiffener welded on, up to 50 mm thick"},
        {71.0, "71: a stiffener or a cleat welded on, 50 to 80 mm"}, {56.0, "56: a longitudinal attachment over 100 mm"}, {36.0, "36: a cover plate's end"}};
    return all;
}

std::optional<CraneCheck> checkRunway(const CraneRunway& r) {
    const auto v = toolboxSection(r.kind, r.size), bv = toolboxSection(r.bracketKind, r.bracketSize);
    const auto d = rolledDimensions(r.kind, r.size), bd = rolledDimensions(r.bracketKind, r.bracketSize), cd = rolledDimensions(r.columnKind, r.columnSize);
    const SteelGrade* grade = findSteelGrade(r.grade);
    if (!v || !bv || !d || !bd || !cd || grade == nullptr || r.capacity <= 0.0 || r.craneSpan < 1000.0 || r.approach < 0.0 || r.approach >= r.craneSpan / 2.0 || r.wheels < 200.0 || r.span < 1000.0 ||
        r.hoisting < 0 || r.hoisting > 3 || r.damage < 0 || r.damage > 9 || r.detail < 0 || r.detail >= static_cast<int>(craneDetails().size()) || r.railWidth <= 0.0 || r.railHeight <= 0.0 ||
        r.limit <= 0.0 || r.off <= cd->h / 2.0) return std::nullopt;
    CraneCheck c;
    const double fy = std::max(d->tf, d->tw) <= 40.0 ? grade->fy40 : grade->fy80, L = r.span;
    // --- EN 1991-3 ------------------------------------------------------------------------------
    static const std::array<std::array<double, 2>, 4> hoist = {{{1.05, 0.17}, {1.10, 0.34}, {1.15, 0.51}, {1.20, 0.68}}};
    c.phi1 = 1.1;
    c.phi2 = hoist[static_cast<std::size_t>(r.hoisting)][0] + hoist[static_cast<std::size_t>(r.hoisting)][1] * r.hoistSpeed / 60.0;
    const double near = (r.craneSpan - r.approach) / r.craneSpan;   // of the crab's load on the rail by it
    const auto onWheel = [&](double phiSelf, double phiLoad, double share, bool loaded) {
        return (phiSelf * (r.bridge / 2.0 + r.crab * share) + (loaded ? phiLoad * r.capacity * share : 0.0)) / 2.0;
    };
    c.wheelMost = onWheel(1.0, 1.0, near, true);
    c.wheelLeast = onWheel(1.0, 1.0, 1.0 - near, true);
    c.wheel = std::max(onWheel(c.phi1, c.phi2, near, true), onWheel(1.0, 1.0, near, true));
    // 2.7.3: driven by its wheels, K = μ Σ Q*r,min of the unloaded crane.
    c.phi5 = 1.5;
    const double unloadedFar = onWheel(1.0, 1.0, 1.0 - near, false);
    c.drive = r.driven ? 0.2 * 2.0 * unloadedFar : 0.0;
    c.along = c.phi5 * c.drive / 2.0;
    const double all = 2.0 * (c.wheelMost + c.wheelLeast), xi1 = 2.0 * c.wheelMost / all, xi2 = 1.0 - xi1;
    c.acceleration = std::max(xi1, xi2) * c.phi5 * c.drive * (xi1 - 0.5) * r.craneSpan / r.wheels;   // HT on the wheel
    // 2.7.4: skewing with the flanges of the front wheels guiding (e1 = 0, both wheels fixed): f 0.3.
    c.skew = 0.3 * std::max(xi1, xi2) / 2.0 * all;
    c.across = std::max(c.acceleration, c.skew);
    if (c.along <= 0.0) c.along = 0.1 * c.wheelMost;

    // --- Two wheels on a simple beam --------------------------------------------------------------
    const double a = r.wheels;
    const auto bend = [&](double P) { return a <= 0.586 * L ? P * std::pow(2.0 * L - a, 2.0) / (8.0 * L) : P * L / 4.0; };   // N·mm by N
    const auto shear = [&](double P) { return a < L ? P * (2.0 - a / L) : P; };
    const double rail = r.railHeight * r.railWidth * 7.85e-6 * 9.81;   // N/mm
    const double g = v->mass * 9.81 / 1000.0 + rail;
    c.my = (r.gammaG * g * L * L / 8.0 + r.gammaQ * bend(c.wheel * 1000.0)) / 1e6;
    c.v = (r.gammaG * g * L / 2.0 + r.gammaQ * shear(c.wheel * 1000.0)) / 1000.0;
    // Sideways one wheel at a time pushes when it skews; both, one each way, when it accelerates.
    c.mz = r.gammaQ * c.across * L / 4.0 / 1000.0;
    const auto m = checkMember(r.kind, r.size, r.grade, {.My = c.my, .Vz = c.v, .LcrLT = L, .C1 = 1.35, .loadLevel = 1});
    if (!m) return std::nullopt;
    c.member = *m;
    c.MbRd = m->MbRd;
    c.topFlange = d->tf * d->b * d->b / 4.0 * fy / 1e6 * (m->sectionClass <= 2 ? 1.0 : 2.0 / 3.0);
    c.useBending = c.my / m->McRdY + c.mz / c.topFlange;
    // 6.3.3 with N = 0, EN 1993-6 Annex A: the weak axis's factor and the twist by the force up on the rail.
    c.useBuckling = c.my / c.MbRd + 0.9 * c.mz / c.topFlange;
    c.useShear = m->useShear;
    // --- The web under a wheel -----------------------------------------------------------------------
    // EN 1993-6 Table 5.1 (a), the rail worn by a quarter of its head's height and fixed to the flange.
    const double worn = r.railHeight * 0.75, beffr = std::min(d->b, r.railWidth + r.railHeight + d->tf);
    const double Ar = r.railWidth * worn, Af = beffr * d->tf, y = (Af * d->tf / 2.0 + Ar * (d->tf + worn / 2.0)) / (Af + Ar);
    const double Irf = beffr * std::pow(d->tf, 3.0) / 12.0 + Af * std::pow(y - d->tf / 2.0, 2.0) + r.railWidth * std::pow(worn, 3.0) / 12.0 + Ar * std::pow(d->tf + worn / 2.0 - y, 2.0);
    c.spread = 3.25 * std::cbrt(Irf / d->tw) + 2.0 * d->r;   // and at 45° through the root radius
    const double F = r.gammaQ * c.wheel * 1000.0;
    c.stress = F / (std::min(c.spread, r.wheels) * d->tw);
    const double depth = d->h / 2.0 - d->tf - d->r, sigmaX = c.my * 1e6 / v->Iy * depth, tau = c.v * 1000.0 / v->Avz;
    c.equivalent = std::sqrt(sigmaX * sigmaX + c.stress * c.stress - sigmaX * c.stress + 3.0 * tau * tau);
    c.useWeb = std::max(c.equivalent, c.stress) / fy;
    // EN 1993-1-5 6: the web's resistance to the wheel, type (a).
    {
        const double hw = d->h - 2.0 * d->tf, ss = std::max(c.spread - 2.0 * d->tf, 10.0), kF = 6.0 + 2.0 * std::pow(hw / L, 2.0);
        const double Fcr = 0.9 * kF * kE * std::pow(d->tw, 3.0) / hw, m1 = d->b / d->tw;
        double ly = 0.0, lambda = 0.0;
        for (const bool slender : {false, true}) {
            const double m2 = slender ? 0.02 * std::pow(hw / d->tf, 2.0) : 0.0;
            ly = std::min(ss + 2.0 * d->tf * (1.0 + std::sqrt(m1 + m2)), L);
            lambda = std::sqrt(ly * d->tw * fy / Fcr);
            if (lambda <= 0.5) break;
        }
        c.patch = std::min(1.0, 0.5 / lambda) * ly * d->tw * fy / 1000.0;
        const double eta2 = F / 1000.0 / c.patch, eta1 = c.useBending;
        c.usePatch = std::max(eta2, (eta2 + 0.8 * eta1) / 1.4);   // 7.2
    }
    // --- Deflections, characteristic, without the dynamic factors --------------------------------------
    {
        const double P = c.wheelMost * 1000.0, aa = std::max((L - a) / 2.0, 0.0);
        const double two = a < L ? P * aa * (3.0 * L * L - 4.0 * aa * aa) / (24.0 * kE * v->Iy) : 0.0, one = P * std::pow(L, 3.0) / (48.0 * kE * v->Iy);
        c.sag = std::max(two, one);
        c.sway = c.across * 1000.0 * std::pow(L, 3.0) / (48.0 * kE * v->Iz / 2.0);   // the top flange alone
        c.useSag = c.sag / std::min(L / r.limit, 25.0);
        c.useSway = c.sway / (L / r.limit);
    }
    // --- Fatigue (EN 1991-3 2.12, EN 1993-6 9, EN 1993-1-9) --------------------------------------------
    c.lambdaSigma = kLambdaSigma[static_cast<std::size_t>(r.damage)];
    c.lambdaTau = kLambdaTau[static_cast<std::size_t>(r.damage)];
    const double fat1 = (1.0 + c.phi1) / 2.0, fat2 = (1.0 + c.phi2) / 2.0;
    c.fatigueWheel = onWheel(fat1, fat2, near, true);
    const double Ps = c.fatigueWheel * c.lambdaSigma * 1000.0, Pt = c.fatigueWheel * c.lambdaTau * 1000.0;
    c.rangeSigma = bend(Ps) / v->Wely;
    c.rangeTau = 2.0 * shear(Pt) / (d->h * d->tw);   // it turns its sign as the crane passes
    c.rangeWheel = Ps / (c.spread * d->tw);          // each wheel counts: two cycles a pass, see the note
    const double gammaMf = 1.15;
    c.allowedSigma = craneDetails()[static_cast<std::size_t>(r.detail)].first / gammaMf;
    c.allowedTau = 100.0 / gammaMf;
    c.allowedWheel = 160.0 / gammaMf;
    c.useSigma = c.rangeSigma / c.allowedSigma;
    c.useTau = c.rangeTau / c.allowedTau;
    c.useWheel = c.rangeWheel / c.allowedWheel;
    c.useFatigue = std::max({c.useSigma, c.useTau, c.useWheel, std::pow(c.useSigma, 3.0) + std::pow(c.useTau, 5.0)});
    // --- On the columns ----------------------------------------------------------------------------------
    // The worst wheel stands over the bracket, the other one on the next girder.
    const double both = 2.0 - std::min(a, L) / L;
    const double dead = g * L / 1000.0;
    c.reactionMost = c.wheel * both + dead;
    c.reactionLeast = onWheel(c.phi1, c.phi2, 1.0 - near, true) * both + dead;
    c.reactionAcross = c.across;
    c.reactionAlong = 2.0 * c.along;
    // --- The bracket -------------------------------------------------------------------------------------
    c.bracketArm = r.off - cd->h / 2.0;
    c.bracketShear = r.gammaQ * c.wheel * both + r.gammaG * dead;
    const double lever = d->h + r.railHeight;    // the push across acts on the rail's top
    c.bracketMoment = (c.bracketShear * c.bracketArm + r.gammaQ * c.across * (lever + bd->h / 2.0)) / 1000.0;
    const auto b = checkMember(r.bracketKind, r.bracketSize, r.grade, {.My = c.bracketMoment, .Vz = c.bracketShear});
    if (!b) return std::nullopt;
    c.useBracket = std::max(b->useBendingY, b->useShear);
    c.bracketFlangeForce = c.bracketMoment * 1000.0 / (bd->h - bd->tf) + r.gammaQ * c.across / 2.0;
    const double fw = grade->fu / (betaOf(r.grade) * 1.25);
    const double flangeWeld = c.bracketFlangeForce * 1000.0 * std::sqrt(2.0) / (r.bracketFlange * (2.0 * bd->b - bd->tw - 2.0 * bd->r)) / fw;
    const double webWeld = c.bracketShear * 1000.0 * std::sqrt(3.0) / (2.0 * r.bracketWeb * (bd->h - 2.0 * bd->tf - 2.0 * bd->r)) / fw;
    c.useBracketWelds = std::max(flangeWeld, webWeld);

    // --- What holds the top flange sideways ---------------------------------------------------------------
    {
        c.holdForce = r.gammaQ * c.across;
        c.holdWide = std::min(160.0, cd->b - 20.0);
        const double gauge = std::max(d->tw / 2.0 + d->r + 24.0, d->b / 4.0);
        c.holdFree = r.off - gauge - cd->h / 2.0;
        const auto rows = boltSizes();
        const auto m20 = std::find_if(rows.begin(), rows.end(), [](const BoltSize& b) { return b.name == "M20"; });
        c.holdBoltRd = 0.6 * 800.0 * m20->As / 1.25 / 1000.0;
        for (const double t : {10.0, 12.0, 15.0, 20.0}) {
            c.holdPlate = t;
            // Pressed as a strip fixed at the column and guided at the flange: curve c.
            const double lambda = 0.7 * c.holdFree / (t / std::sqrt(12.0)) / (93.9 * std::sqrt(235.0 / grade->fy40));
            const double phi = 0.5 * (1.0 + 0.49 * (lambda - 0.2) + lambda * lambda), chi = std::min(1.0, 1.0 / (phi + std::sqrt(std::max(phi * phi - lambda * lambda, 0.0))));
            const double net = 0.9 * (c.holdWide - 2.0 * m20->d0) * t * grade->fu / 1.25, bearing = 0.6 * 2.5 * 0.6 * grade->fu * 20.0 * std::min(t, d->tf) / 1.25;
            c.holdRd = std::min(chi * c.holdWide * t * grade->fy40, net) / 1000.0;
            c.holdBoltRd = std::min(0.6 * 800.0 * m20->As / 1.25, bearing) / 1000.0;
            c.holdWeldRd = 2.0 * 4.0 * c.holdWide * grade->fu / (std::sqrt(2.0) * betaOf(r.grade) * 1.25) / 1000.0;
            // One wheel stands on one girder: its own bolt takes all of it.
            c.useHold = std::max({c.holdForce / c.holdRd, c.holdForce / c.holdBoltRd, c.holdForce / c.holdWeldRd});
            if (c.useHold <= 1.0) break;
        }
    }

    const auto decides = [&](double use, const char* what) { if (use > c.worst) c.worst = use, c.decides = what; };
    decides(c.useHold, "what holds the top flange");
    decides(c.useBending, "bending about both axes");
    decides(c.useBuckling, "lateral-torsional buckling with the push across");
    decides(c.useShear, "the girder in shear");
    decides(c.useWeb, "the web under a wheel");
    decides(c.usePatch, "the web crushed by a wheel");
    decides(c.useSag, "the deflection down");
    decides(c.useSway, "the deflection sideways");
    decides(c.useFatigue, "fatigue");
    decides(c.useBracket, "the bracket");
    decides(c.useBracketWelds, "the bracket's welds");
    c.notes.push_back("a bridge crane with four wheels, one crane on the runway; the maker's own wheel loads are to be put in place of these when known");
    c.notes.push_back("the girder is single on its brackets: over two spans the wheels lift its far end and tire its supports");
    c.notes.push_back("the rail is welded or clamped tight to the flange and worn by a quarter of its height");
    c.notes.push_back("where the wheels stand so far apart that each makes its own cycle, take the damage class one higher");
    c.notes.push_back("the column needs stiffeners level with the bracket's flanges; its buffers and their force (EN 1991-3 2.11) are another check");
    c.notes.push_back("the girder's top flange is held at each bracket by a plate from the column, its holes long along the girder: the girder may shorten and turn on its bearing");
    c.notes.push_back("the push along the runway goes to the wall's bracing");
    return c;
}

std::optional<CraneRunway> designRunway(const CraneRunway& given) {
    CraneRunway r = given;
    const auto ordered = [](ToolboxKind kind) {
        std::vector<std::pair<double, std::string>> out;
        for (const std::string& size : toolboxSizes(kind)) out.push_back({toolboxSection(kind, size)->mass, size});
        std::sort(out.begin(), out.end());
        return out;
    };
    bool carries = false;
    for (const auto& [mass, size] : ordered(r.kind)) {
        r.size = size;
        // Room for its bolts beside the root radius.
        if (const auto d = rolledDimensions(r.kind, size); !d || std::max(d->tw / 2.0 + d->r + 24.0, d->b / 4.0) + 25.0 > d->b / 2.0) continue;
        const auto c = checkRunway(r);
        if (!c) continue;
        if (std::max({c->useBending, c->useBuckling, c->useShear, c->useWeb, c->usePatch, c->useSag, c->useSway, c->useFatigue}) <= 1.0) {
            carries = true;
            break;
        }
    }
    if (!carries) return std::nullopt;
    for (const auto& [mass, size] : ordered(r.bracketKind)) {
        r.bracketSize = size;
        const auto d = rolledDimensions(r.bracketKind, size);
        if (!d || d->b < 150.0) continue;   // two girders' bolts on it, one behind the other
        r.bracketFlange = std::max(4.0, std::ceil(0.55 * d->tf));
        r.bracketWeb = std::max(4.0, std::ceil(0.5 * d->tw));
        const auto c = checkRunway(r);
        if (c && c->worst <= 1.0) return r;
    }
    return std::nullopt;
}

}  // namespace ctrl3d::core
