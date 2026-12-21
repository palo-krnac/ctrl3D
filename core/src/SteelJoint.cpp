#include "ctrl3d/core/SteelJoint.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

#include "ctrl3d/core/Toolbox.h"

namespace ctrl3d::core {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kGammaM2 = 1.25, kGammaM0 = 1.0;

std::string fixed(double value, int digits) {
    char text[32];
    std::snprintf(text, sizeof text, "%.*f", digits, value);
    return text;
}

// Table 4.1: the correlation factor of fillet welds.
double betaW(const std::string& grade) {
    if (grade == "S235") return 0.8;
    if (grade == "S275") return 0.85;
    if (grade == "S355") return 0.9;
    return 1.0;
}

}  // namespace

const std::vector<BoltClass>& boltClasses() {
    static const std::vector<BoltClass> classes = {{"4.6", 240, 400}, {"4.8", 320, 400}, {"5.6", 300, 500},
                                                   {"5.8", 400, 500}, {"6.8", 480, 600}, {"8.8", 640, 800},
                                                   {"10.9", 900, 1000}};
    return classes;
}

const std::vector<BoltSize>& boltSizes() {
    // As by ISO 898-1, the normal hole by EN 1090-2 (1 mm up to M14, 2 mm to M24, 3 mm over), the
    // head across flats by ISO 4014.
    static const std::vector<BoltSize> sizes = {
        {"M12", 12, 84.3, 13, 18}, {"M14", 14, 115, 15, 21}, {"M16", 16, 157, 18, 24}, {"M18", 18, 192, 20, 27},
        {"M20", 20, 245, 22, 30},  {"M22", 22, 303, 24, 34}, {"M24", 24, 353, 26, 36}, {"M27", 27, 459, 30, 41},
        {"M30", 30, 561, 33, 46},  {"M36", 36, 817, 39, 55}};
    return sizes;
}

std::optional<BoltedCheck> checkBolts(const BoltedJoint& joint) {
    const auto size = std::find_if(boltSizes().begin(), boltSizes().end(), [&](const BoltSize& s) { return s.name == joint.size; });
    const auto cls = std::find_if(boltClasses().begin(), boltClasses().end(), [&](const BoltClass& c) { return c.name == joint.boltClass; });
    const SteelGrade* steel = findSteelGrade(joint.grade);
    if (size == boltSizes().end() || cls == boltClasses().end() || steel == nullptr) return std::nullopt;
    if (joint.rows < 1 || joint.columns < 1 || joint.shearPlanes < 1 || joint.t <= 0.0) return std::nullopt;
    BoltedCheck c;
    const double d = size->d, d0 = size->d0, fub = cls->fub, fu = steel->fu, t = joint.t;
    const double fy = t <= 40.0 ? steel->fy40 : steel->fy80;
    const int n = joint.rows * joint.columns;
    c.d0 = d0;
    // Table 3.4: shear, through the thread (As) or the shank (the full area).
    const bool lowDuctility = cls->name == "4.8" || cls->name == "5.8" || cls->name == "6.8" || cls->name == "10.9";
    const double alphaV = joint.threadsInShear && lowDuctility ? 0.5 : 0.6;
    const double area = joint.threadsInShear ? size->As : kPi * d * d / 4.0;
    c.FvRd = alphaV * fub * area / kGammaM2 * joint.shearPlanes / 1000.0;
    // 3.8: a long joint shares the load unevenly.
    const double lj = (joint.rows - 1) * joint.p1;
    if (lj > 15.0 * d) {
        const double beta = std::clamp(1.0 - (lj - 15.0 * d) / (200.0 * d), 0.75, 1.0);
        c.FvRd *= beta;
        c.notes.push_back("a long joint (over 15 d): the shear resistance lowered by βLf = " + fixed(beta, 3) + " (3.8)");
    }
    // Bearing: the first row by e1, the others by p1; across, the edge columns by e2 (and p2).
    double k1 = std::min(2.8 * joint.e2 / d0 - 1.7, 2.5);
    if (joint.columns > 1) k1 = std::min(k1, 1.4 * joint.p2 / d0 - 1.7);
    k1 = std::max(k1, 0.0);
    const double ratio = std::min(fub / fu, 1.0);
    const double alphaEnd = std::min(joint.e1 / (3.0 * d0), ratio);
    const double alphaInner = std::min(joint.p1 / (3.0 * d0) - 0.25, ratio);
    c.FbRdEnd = k1 * alphaEnd * fu * d * t / kGammaM2 / 1000.0;
    c.FbRdInner = joint.rows > 1 ? k1 * std::max(alphaInner, 0.0) * fu * d * t / kGammaM2 / 1000.0 : 0.0;
    if (joint.columns > 2) c.notes.push_back("the inner columns' bearing is taken as the edge columns' (on the safe side)");
    // 3.7: the group: the bearing summed where every bolt's shear is the larger, else n times the least.
    const double bearingLeast = joint.rows > 1 ? std::min(c.FbRdEnd, c.FbRdInner) : c.FbRdEnd;
    if (c.FvRd >= std::max(c.FbRdEnd, c.FbRdInner)) {
        c.groupShear = joint.columns * (c.FbRdEnd + (joint.rows - 1) * c.FbRdInner);
    } else {
        c.groupShear = n * std::min(c.FvRd, bearingLeast);
    }
    // Tension and punching.
    c.FtRd = 0.9 * fub * size->As / kGammaM2 / 1000.0;
    const double dm = size->acrossFlats * (1.0 + 1.0 / std::cos(kPi / 6.0)) / 2.0;
    c.BpRd = 0.6 * kPi * dm * t * fu / kGammaM2 / 1000.0;
    // The uses.
    const double vEd = std::fabs(joint.shear), tEd = std::max(joint.tension, 0.0);
    c.useShear = c.groupShear > 0.0 ? vEd / c.groupShear : 0.0;
    c.useTension = tEd / n / std::min(c.FtRd, c.BpRd);
    c.useTogether = vEd / n / c.FvRd + tEd / n / (1.4 * c.FtRd);  // Table 3.4
    // The plate: its gross and net section.
    if (joint.width > 0.0) {
        const double net = (joint.width - joint.columns * d0) * t;
        c.NplRd = joint.width * t * fy / kGammaM0 / 1000.0;
        c.NnetRd = net > 0.0 ? 0.9 * net * fu / kGammaM2 / 1000.0 : 0.0;
        const double plate = std::min(c.NplRd, c.NnetRd);
        c.usePlate = plate > 0.0 ? vEd / plate : 99.0;
    }
    // Table 3.3: the spacings.
    if (joint.e1 < 1.2 * d0) c.notes.push_back("e1 under 1.2 d0 = " + fixed(1.2 * d0, 1) + " mm (Table 3.3)");
    if (joint.e2 < 1.2 * d0) c.notes.push_back("e2 under 1.2 d0 = " + fixed(1.2 * d0, 1) + " mm (Table 3.3)");
    if (joint.rows > 1 && joint.p1 < 2.2 * d0) c.notes.push_back("p1 under 2.2 d0 = " + fixed(2.2 * d0, 1) + " mm (Table 3.3)");
    if (joint.columns > 1 && joint.p2 < 2.4 * d0) c.notes.push_back("p2 under 2.4 d0 = " + fixed(2.4 * d0, 1) + " mm (Table 3.3)");
    if (std::max(joint.e1, joint.e2) > 4.0 * t + 40.0) c.notes.push_back("an edge distance over 4 t + 40 mm: open to rust (Table 3.3)");
    if (joint.rows > 1 && joint.p1 > std::min(14.0 * t, 200.0)) c.notes.push_back("p1 over 14 t or 200 mm (Table 3.3)");
    c.worst = std::max({c.useShear, c.useTension, c.useTogether, c.usePlate});
    return c;
}

std::optional<WeldCheck> checkWeld(const FilletWeld& weld) {
    const SteelGrade* steel = findSteelGrade(weld.grade);
    if (steel == nullptr || weld.a <= 0.0 || weld.length <= 0.0 || weld.welds < 1) return std::nullopt;
    WeldCheck c;
    const double fu = steel->fu, beta = betaW(weld.grade);
    c.fvwd = fu / std::sqrt(3.0) / (beta * kGammaM2);
    c.effectiveLength = weld.endsReturned ? weld.length : weld.length - 2.0 * weld.a;
    if (c.effectiveLength < std::max(30.0, 6.0 * weld.a)) {
        c.notes.push_back("shorter than 30 mm or 6 a: a weld that carries no load (4.5.1)");
        c.effectiveLength = std::max(c.effectiveLength, 0.0);
    }
    if (weld.a < 3.0) c.notes.push_back("a throat under 3 mm (4.5.2)");
    if (weld.length > 150.0 * weld.a) c.notes.push_back("a long lap weld (over 150 a): lowered by βLw (4.11)");
    const double area = weld.a * c.effectiveLength * weld.welds;  // mm²
    if (!weld.across) {
        // 4.5.3.3: the shear strength over the throat.
        c.FwRd = c.fvwd * area / 1000.0;
    } else {
        // 4.5.3.2: square to the weld σ⊥ = τ⊥ = F / (√2 a l); √(σ⊥² + 3τ⊥²) = 2σ⊥ ≤ fu / (βw γM2),
        // σ⊥ ≤ 0.9 fu / γM2.
        const double sigmaLimit = std::min(fu / (beta * kGammaM2) / 2.0, 0.9 * fu / kGammaM2);
        c.FwRd = sigmaLimit * std::sqrt(2.0) * area / 1000.0;
        c.sigma = c.tauPerp = area > 0.0 ? std::fabs(weld.force) * 1000.0 / (std::sqrt(2.0) * area) : 0.0;
    }
    c.use = c.FwRd > 0.0 ? std::fabs(weld.force) / c.FwRd : 99.0;
    return c;
}

}  // namespace ctrl3d::core
