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


TStubResistance tStub(const TStub& stub) {
    TStubResistance r;
    if (stub.m <= 0.0 || stub.t <= 0.0) return r;
    // Table 6.2, method 1: Mpl = 0.25 Σleff t² fy / γM0; n = emin but not over 1.25 m.
    const double mpl1 = 0.25 * stub.leff1 * stub.t * stub.t * stub.fy / kGammaM0 / 1000.0;  // kN·mm
    const double mpl2 = 0.25 * stub.leff2 * stub.t * stub.t * stub.fy / kGammaM0 / 1000.0;
    const double n = std::min(stub.e, 1.25 * stub.m);
    const double sumFt = stub.bolts * stub.FtRd;
    r.FT1 = 4.0 * mpl1 / stub.m;
    r.FT2 = (2.0 * mpl2 + n * sumFt) / (stub.m + n);
    r.FT3 = sumFt;
    r.FTRd = std::min({r.FT1, r.FT2, r.FT3});
    r.mode = r.FTRd == r.FT1 ? 1 : (r.FTRd == r.FT2 ? 2 : 3);
    return r;
}

double alphaFigure611(double lambda1, double lambda2) {
    // The curves of Figure 6.11 as Zoetemeijer drew them: the upright part is leff = 4 m1 + 1.25 e
    // (λ1* = 1.25 / (α − 2.75)), the level part ends at λ2* = α λ1* / 2, and between them
    // λ1 = λ1* + (1 − λ1*) ((λ2* − λ2) / λ2*)^(α/√2). λ1 falls as α grows: halve the interval.
    const auto lambda1At = [lambda2](double alpha) {
        const double l1 = 1.25 / (alpha - 2.75), l2 = alpha * l1 / 2.0;
        if (lambda2 >= l2) return l1;
        return l1 + (1.0 - l1) * std::pow((l2 - lambda2) / l2, alpha / std::sqrt(2.0));
    };
    double lo = 4.45, hi = 8.0;
    if (lambda1 >= lambda1At(lo)) return lo;
    if (lambda1 <= lambda1At(hi)) return hi;
    for (int i = 0; i < 60; ++i) {
        const double mid = (lo + hi) / 2.0;
        (lambda1At(mid) > lambda1 ? lo : hi) = mid;
    }
    return (lo + hi) / 2.0;
}

namespace {

const BoltSize* findBoltSize(const std::string& name) {
    const auto it = std::find_if(boltSizes().begin(), boltSizes().end(), [&](const BoltSize& s) { return s.name == name; });
    return it == boltSizes().end() ? nullptr : &*it;
}

const BoltClass* findBoltClass(const std::string& name) {
    const auto it = std::find_if(boltClasses().begin(), boltClasses().end(), [&](const BoltClass& c) { return c.name == name; });
    return it == boltClasses().end() ? nullptr : &*it;
}

double yieldOf(const SteelGrade& steel, double t) { return t <= 40.0 ? steel.fy40 : steel.fy80; }

bool isIorH(ToolboxKind kind) {
    return kind == ToolboxKind::IBeam || kind == ToolboxKind::WideBeamA || kind == ToolboxKind::WideBeamB ||
           kind == ToolboxKind::WideBeamM || kind == ToolboxKind::IBeamN;
}

}  // namespace

std::optional<EndPlateCheck> checkEndPlate(const EndPlateJoint& j) {
    const BoltSize* size = findBoltSize(j.size);
    const BoltClass* cls = findBoltClass(j.boltClass);
    const SteelGrade* plateSteel = findSteelGrade(j.plateGrade);
    const SteelGrade* beamSteel = findSteelGrade(j.beamGrade);
    if (size == nullptr || cls == nullptr || plateSteel == nullptr || beamSteel == nullptr || !isIorH(j.beamKind)) return std::nullopt;
    const auto dims = rolledDimensions(j.beamKind, j.beamSize);
    const auto section = toolboxSection(j.beamKind, j.beamSize);
    if (!dims || !section || j.tp <= 0.0 || j.innerRows < 0 || (!j.extended && j.innerRows < 1)) return std::nullopt;
    EndPlateCheck c;
    const double h = dims->h, tw = dims->tw, tf = dims->tf;
    const double fyp = yieldOf(*plateSteel, j.tp), fyb = yieldOf(*beamSteel, tf);
    const double sqrt2 = std::sqrt(2.0);
    // Each bolt in tension: the shank or the punching through the plate, the lesser (Table 3.4).
    const double Ft = 0.9 * cls->fub * size->As / kGammaM2 / 1000.0;
    const double dm = size->acrossFlats * (1.0 + 1.0 / std::cos(kPi / 6.0)) / 2.0;
    const double Bp = 0.6 * kPi * dm * j.tp * plateSteel->fu / kGammaM2 / 1000.0;
    const double FtBolt = std::min(Ft, Bp);
    // Figure 6.10: m between the bolt and the web's weld, e to the plate's side; the row by the
    // flange has m2 to the flange's weld; the row outside the flange mx and ex.
    const double e = (j.bp - j.w) / 2.0;
    const double m = (j.w - tw) / 2.0 - 0.8 * j.aw * sqrt2;
    const double m2 = j.d1 - 0.8 * j.af * sqrt2;
    const double mx = j.x - 0.8 * j.af * sqrt2;
    if (m <= 0.0 || e <= 0.0 || (j.innerRows > 0 && m2 <= 0.0) || (j.extended && (mx <= 0.0 || j.ex <= 0.0))) return std::nullopt;
    c.alpha = j.alpha > 0.0 ? j.alpha : alphaFigure611(m / (m + e), m2 / (m + e));
    const double hc = h - tf / 2.0;  // the compression flange's centre, from the top
    const auto stubOf = [&](double l1, double l2, double mm, double ee, int bolts = 2) {
        return tStub({l1, l2, mm, ee, j.tp, fyp, bolts, FtBolt});
    };
    // The compression: the beam's flange and web, Mc,Rd / (h − tf) (6.2.6.7).
    c.FcRd = section->Wply * fyb / kGammaM0 / 1000.0 / (h - tf);
    double carried = 0.0;
    // The row above the flange: alone only (the flange parts it from the others), Table 6.6.
    if (j.extended) {
        const double cp = std::min({2.0 * kPi * mx, kPi * mx + j.w, kPi * mx + 2.0 * e});
        const double nc = std::min({4.0 * mx + 1.25 * j.ex, e + 2.0 * mx + 0.625 * j.ex, 0.5 * j.bp, 0.5 * j.w + 2.0 * mx + 0.625 * j.ex});
        const TStubResistance r = stubOf(std::min(cp, nc), nc, mx, j.ex);
        EndPlateRow row;
        row.h = hc + j.x;
        row.alone = r.FTRd;
        row.governs = "end plate, mode " + std::to_string(r.mode);
        row.mode = r.mode;
        row.Ft = std::min(row.alone, c.FcRd);
        if (row.Ft < row.alone) {
            row.governs = "the compression flange";
            row.limit = EndPlateLimit::Compression;
        }
        carried = row.Ft;
        c.rows.push_back(row);
    }
    // The rows below the flange: each alone, then each with the rows above it in the group
    // (Table 6.6), the beam's web in tension along the same lengths (6.2.6.8).
    std::vector<double> groupCp, groupNc;  // each row's share as a member of the group
    for (int i = 0; i < j.innerRows; ++i) {
        const bool first = i == 0, last = i == j.innerRows - 1;
        const double cpAlone = 2.0 * kPi * m;
        const double ncAlone = first ? c.alpha * m : 4.0 * m + 1.25 * e;
        // In the group: the row by the flange, the inner ones, the last one.
        double cpG = 0.0, ncG = 0.0;
        if (first && last) {
            cpG = cpAlone; ncG = ncAlone;
        } else if (first) {
            cpG = kPi * m + j.p; ncG = 0.5 * j.p + c.alpha * m - (2.0 * m + 0.625 * e);
        } else if (last) {
            cpG = kPi * m + j.p; ncG = 2.0 * m + 0.625 * e + 0.5 * j.p;
        } else {
            cpG = 2.0 * j.p; ncG = j.p;
        }
        groupCp.push_back(cpG);
        groupNc.push_back(ncG);
        const TStubResistance alone = stubOf(std::min(cpAlone, ncAlone), ncAlone, m, e);
        const double webAlone = std::min(cpAlone, ncAlone) * tw * fyb / kGammaM0 / 1000.0;
        EndPlateRow row;
        row.h = hc - (tf + j.d1 + i * j.p);
        row.alone = std::min(alone.FTRd, webAlone);
        row.governs = alone.FTRd <= webAlone ? "end plate, mode " + std::to_string(alone.mode) : "beam web in tension";
        row.limit = alone.FTRd <= webAlone ? EndPlateLimit::Plate : EndPlateLimit::BeamWeb;
        row.mode = alone.mode;
        double limit = row.alone;
        // Every group that ends at this row, from each row above it below the flange: what the
        // group carries less what its other rows already took.
        for (int k = 0; k < i; ++k) {
            double cp = 0.0, nc = 0.0, before = 0.0;
            for (int g = k; g <= i; ++g) {
                // In a group of k..i, row k is its first and row i its last.
                double cpRow = groupCp[g], ncRow = groupNc[g];
                if (g == i && i != j.innerRows - 1) { cpRow = kPi * m + j.p; ncRow = 2.0 * m + 0.625 * e + 0.5 * j.p; }
                if (g == k && k != 0) { cpRow = kPi * m + j.p; ncRow = 2.0 * m + 0.625 * e + 0.5 * j.p; }
                cp += cpRow;
                nc += ncRow;
            }
            for (int g = k; g < i; ++g) before += c.rows[c.rows.size() - (i - g)].Ft;
            const TStubResistance group = stubOf(std::min(cp, nc), nc, m, e, 2 * (i - k + 1));
            const double web = std::min(cp, nc) * tw * fyb / kGammaM0 / 1000.0;
            const double rest = std::min(group.FTRd, web) - before;
            if (rest < limit) {
                limit = std::max(rest, 0.0);
                row.groupFirst = k + 1 + (j.extended ? 1 : 0);
                row.groupLast = i + 1 + (j.extended ? 1 : 0);
                row.limit = group.FTRd <= web ? EndPlateLimit::Group : EndPlateLimit::GroupWeb;
                row.governs = group.FTRd <= web ? "rows " + std::to_string(row.groupFirst) + "–" +
                                                      std::to_string(row.groupLast) + " as a group"
                                                : "beam web in tension (group)";
            }
        }
        // 6.2.7.2(9): a row that carries over 1.9 Ft,Rd takes from the rows below it in proportion.
        for (const EndPlateRow& above : c.rows) {
            if (above.Ft > 1.9 * Ft && above.h > 0.0) {
                const double linear = above.Ft * row.h / above.h;
                if (linear < limit) {
                    limit = linear;
                    row.governs = "a stiff row above (6.2.7.2(9))";
                    row.limit = EndPlateLimit::StiffRow;
                }
            }
        }
        // The compression takes what is left.
        const double left = std::max(c.FcRd - carried, 0.0);
        if (left < limit) {
            limit = left;
            row.governs = "the compression flange";
            row.limit = EndPlateLimit::Compression;
        }
        row.Ft = std::max(limit, 0.0);
        carried += row.Ft;
        c.rows.push_back(row);
    }
    for (const EndPlateRow& row : c.rows) c.MjRd += row.Ft * row.h / 1000.0;
    // The shear: the shear rows wholly, the rows in tension 0.4/1.4 of their shear (Table 3.4).
    BoltedJoint plain;
    plain.size = j.size;
    plain.boltClass = j.boltClass;
    plain.grade = j.plateGrade;
    plain.t = j.tp;
    plain.rows = 2;
    plain.e1 = 2.0 * size->d0 * 1.5;
    plain.p1 = plain.e1;
    plain.e2 = e;
    const auto bolt = checkBolts(plain);
    const double FvRd = bolt ? bolt->FvRd : 0.0;
    const double perBolt = bolt ? std::min(FvRd, bolt->FbRdInner) : 0.0;
    const int tensionRows = static_cast<int>(c.rows.size());
    c.VRd = 2.0 * j.shearRows * perBolt + 2.0 * tensionRows * 0.4 / 1.4 * FvRd;
    // Notes: the plastic distribution (6.2.7.2(9)), the welds, the plate's rotation.
    if (j.tp > 0.36 * size->d * std::sqrt(cls->fub / fyp))
        c.notes.push_back("the plate thicker than 0.36 d √(fub/fy): little rotation capacity (6.4.2)");
    if (j.af < 0.55 * tf) c.notes.push_back("flange welds under about 0.55 tf: not full strength, check them (6.2.3(4))");
    c.notes.push_back("the support taken as rigid: a column's flange and web are not in this check");
    c.useMoment = c.MjRd > 0.0 ? std::fabs(j.moment) / c.MjRd : 99.0;
    c.useShear = c.VRd > 0.0 ? std::fabs(j.shear) / c.VRd : 99.0;
    c.worst = std::max(c.useMoment, c.useShear);
    return c;
}

std::optional<FinPlateCheck> checkFinPlate(const FinPlateJoint& j) {
    const BoltSize* size = findBoltSize(j.size);
    const BoltClass* cls = findBoltClass(j.boltClass);
    const SteelGrade* plateSteel = findSteelGrade(j.plateGrade);
    const SteelGrade* beamSteel = findSteelGrade(j.beamGrade);
    if (size == nullptr || cls == nullptr || plateSteel == nullptr || beamSteel == nullptr || !isIorH(j.beamKind)) return std::nullopt;
    const auto dims = rolledDimensions(j.beamKind, j.beamSize);
    const auto section = toolboxSection(j.beamKind, j.beamSize);
    if (!dims || !section || j.bolts < 1 || j.tp <= 0.0 || j.z <= 0.0) return std::nullopt;
    FinPlateCheck c;
    const int n = j.bolts;
    const double d = size->d, d0 = size->d0, fub = cls->fub;
    const double fyp = yieldOf(*plateSteel, j.tp), fup = plateSteel->fu;
    const double tw = dims->tw, fyb = yieldOf(*beamSteel, dims->tf), fuBeam = beamSteel->fu;
    const double hp = 2.0 * j.e1 + (n - 1) * j.p1;
    // The bolt group, one line, twisted by V z: the outer bolt takes V/n down and V z ymax / Σy²
    // across; as a resistance VRd = n Fv / √((1 + α n)² + (β n)²), α = 0, β = 6 z / (n (n+1) p1).
    const bool lowDuctility = cls->name == "4.8" || cls->name == "5.8" || cls->name == "6.8" || cls->name == "10.9";
    c.FvRd = (lowDuctility ? 0.5 : 0.6) * fub * size->As / kGammaM2 / 1000.0;  // the thread in the plane
    const double beta = n > 1 ? 6.0 * j.z / (n * (n + 1.0) * j.p1) : 0.0;
    const double twist = n > 1 ? std::sqrt(1.0 + (beta * n) * (beta * n)) : 1.0;
    if (n == 1) c.notes.push_back("one bolt cannot take the moment V z: give two at least");
    c.boltGroup = n * c.FvRd / twist;
    // Bearing, down (the load's direction: e1 and p1, across e2) and across (e2 as the end, e1 and
    // p1 square to it), each with its own k1 and αb, combined the same way.
    const auto bearing = [&](double t, double fu, double endDown, double endAcross, double edgeDown) {
        const double ratio = std::min(fub / fu, 1.0);
        // Down: the end is e1 (the plate's or none for the web), the pitch p1, the edge across e2.
        const double k1v = std::clamp(2.8 * endAcross / d0 - 1.7, 0.0, 2.5);
        const double abv = n > 1 ? std::min({endDown / (3.0 * d0), j.p1 / (3.0 * d0) - 0.25, ratio}) : std::min(endDown / (3.0 * d0), ratio);
        const double ver = k1v * std::max(abv, 0.0) * fu * d * t / kGammaM2 / 1000.0;
        // Across: the end is e2, the edges e1 and p1 (in the others' place).
        double k1h = 2.8 * edgeDown / d0 - 1.7;
        if (n > 1) k1h = std::min(k1h, 1.4 * j.p1 / d0 - 1.7);
        k1h = std::clamp(k1h, 0.0, 2.5);
        const double abh = std::min(endAcross / (3.0 * d0), ratio);
        const double hor = k1h * abh * fu * d * t / kGammaM2 / 1000.0;
        if (ver <= 0.0 || hor <= 0.0) return 0.0;
        return n / std::sqrt(std::pow(1.0 / ver, 2.0) + std::pow(beta * n / hor, 2.0));
    };
    c.plateBearing = bearing(j.tp, fup, j.e1, j.e2, j.e1);
    // The web: no end down (the bolts sit far from the beam's flanges), e2b across.
    c.webBearing = bearing(tw, fuBeam, 3.0 * d0 * 10.0, j.e2b, 3.0 * d0 * 10.0);
    // The plate in shear: gross (1.27 for the moment, as SCI P358), net, block tearing (3.10.2,
    // eq. 3.10 for an eccentric load), bending when it is short.
    const double gross = hp * j.tp / 1.27 * fyp / (std::sqrt(3.0) * kGammaM0) / 1000.0;
    const double net = (hp - n * d0) * j.tp * fup / (std::sqrt(3.0) * kGammaM2) / 1000.0;
    c.plateShear = std::min(gross, net);
    const double Ant = j.tp * (j.e2 - d0 / 2.0), Anv = j.tp * (hp - j.e1 - (n - 0.5) * d0);
    c.blockTearing = (0.5 * fup * Ant / kGammaM2 + fyp * Anv / (std::sqrt(3.0) * kGammaM0)) / 1000.0;
    if (hp < 2.73 * j.z) c.plateBending = j.tp * hp * hp / 6.0 * fyp / kGammaM0 / j.z / 1000.0;
    // The beam's web in shear (6.2.6).
    c.webShear = section->Avz * fyb / (std::sqrt(3.0) * kGammaM0) / 1000.0;
    // The two welds along the plate, the shear and the moment V z: per mm √(v² + m²) ≤ fvw,d a.
    const double fvwd = std::min(fup, beamSteel->fu) / std::sqrt(3.0) / (betaW(j.plateGrade) * kGammaM2);
    const double perV = 1.0 / (2.0 * hp), perM = 6.0 * j.z / (2.0 * hp * hp);
    c.welds = fvwd * j.a / std::sqrt(perV * perV + perM * perM) / 1000.0;
    if (j.a < 0.5 * j.tp) c.notes.push_back("welds under 0.5 tp: the plate is stronger than its welds");
    // The least.
    const std::vector<std::pair<double, std::string>> all = {
        {c.boltGroup, "bolts in shear"}, {c.plateBearing, "bearing on the plate"}, {c.webBearing, "bearing on the web"},
        {c.plateShear, "the plate in shear"}, {c.blockTearing, "block tearing of the plate"},
        {c.plateBending > 0.0 ? c.plateBending : 1e18, "the plate in bending"}, {c.webShear, "the web in shear"},
        {c.welds, "the welds"}};
    c.VRd = 1e18;
    for (const auto& [value, name] : all) {
        if (value < c.VRd) { c.VRd = value; c.governs = name; }
    }
    if (j.tp > 0.5 * d) c.notes.push_back("the plate over 0.5 d: it may not rotate enough for a pinned joint");
    if (hp < 0.6 * dims->h) c.notes.push_back("the plate under 0.6 h of the beam: the beam may twist at its end");
    if (j.e1 < 1.2 * d0 || j.e2 < 1.2 * d0 || j.e2b < 1.2 * d0) c.notes.push_back("an edge under 1.2 d0 (Table 3.3)");
    if (n > 1 && j.p1 < 2.2 * d0) c.notes.push_back("p1 under 2.2 d0 (Table 3.3)");
    c.use = c.VRd > 0.0 ? std::fabs(j.shear) / c.VRd : 99.0;
    return c;
}

}  // namespace ctrl3d::core
