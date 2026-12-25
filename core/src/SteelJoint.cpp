#include "ctrl3d/core/SteelJoint.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

#include "ctrl3d/core/Toolbox.h"

namespace ctrl3d::core {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kGammaM2 = 1.25, kGammaM0 = 1.0, kGammaM1 = 1.0;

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

HaunchShape haunchShape(const EndPlateJoint& j, const RolledDimensions& s) {
    HaunchShape out;
    const double slope = (j.ridge ? -j.slope : j.slope) * kPi / 180.0;
    out.lean = slope;
    out.tan = std::tan(slope);
    out.top = s.h / std::cos(slope) / 2.0;
    out.under = out.foot = -out.top;
    out.tb = s.tf / std::cos(slope);
    if (j.haunchDepth <= 0.0 || j.haunchLength <= 0.0) return out;
    out.foot = out.under - j.haunchDepth;
    const double rise = (j.haunchDepth + j.haunchLength * out.tan) / j.haunchLength;
    out.tb = (j.haunchTf > 0.0 ? j.haunchTf : s.tf) * std::sqrt(1.0 + rise * rise);
    out.inner = j.haunchLength * (1.0 - out.tb / j.haunchDepth);
    return out;
}

namespace {

// The joint with its top or its bottom pulled: 'extended' and 'innerRows' at the pulled flange,
// 'shearRows' at the other. 'first' for the moment the joint is made for.
std::optional<EndPlateCheck> pulledEndPlate(const EndPlateJoint& j, bool pullsTop, bool first) {
    const BoltSize* size = findBoltSize(j.size);
    const BoltClass* cls = findBoltClass(j.boltClass);
    const SteelGrade* plateSteel = findSteelGrade(j.plateGrade);
    const SteelGrade* beamSteel = findSteelGrade(j.beamGrade);
    if (size == nullptr || cls == nullptr || plateSteel == nullptr || beamSteel == nullptr || !isIorH(j.beamKind)) return std::nullopt;
    const auto dims = rolledDimensions(j.beamKind, j.beamSize);
    const auto section = toolboxSection(j.beamKind, j.beamSize);
    if (!dims || !section || j.tp <= 0.0 || j.innerRows < 0 || (!j.extended && j.innerRows < 1)) return std::nullopt;
    if (std::fabs(j.slope) > 45.0 || j.haunchDepth < 0.0 || (j.haunchDepth > 0.0 && j.haunchLength <= 0.0)) return std::nullopt;
    EndPlateCheck c;
    // Cut by the plate a sloping beam is deeper, its flange thicker; a haunch takes the compression down.
    const bool haunched = j.haunchDepth > 0.0;
    const HaunchShape shape = haunchShape(j, *dims);
    if (haunched && shape.inner <= 0.0) return std::nullopt;
    const double h = shape.top - shape.foot, tw = dims->tw, flat = std::cos(shape.lean), topCut = dims->tf / flat;
    // The pulled flange's thickness at the plate and the pressed one's; depths are from the pulled face.
    const double tf = pullsTop ? topCut : shape.tb, tb = pullsTop ? shape.tb : topCut, axis = pullsTop ? shape.top : h - shape.top;
    const double tfHaunch = haunched && j.haunchTf > 0.0 ? j.haunchTf : dims->tf, twHaunch = haunched && j.haunchTw > 0.0 ? j.haunchTw : tw;
    const double angle = haunched ? std::atan(j.haunchDepth / j.haunchLength + shape.tan) - shape.lean : 0.0;
    const double twPulled = pullsTop ? tw : std::min(tw, twHaunch);  // the web behind the pulled rows
    c.pullsTop = pullsTop;
    c.depth = h;
    c.haunchAngle = angle * 180.0 / kPi;
    const double fyp = yieldOf(*plateSteel, j.tp), fyb = yieldOf(*beamSteel, std::max(dims->tf, tfHaunch));
    const double sqrt2 = std::sqrt(2.0);
    const double Ft = 0.9 * cls->fub * size->As / kGammaM2 / 1000.0;
    const double dm = size->acrossFlats * (1.0 + 1.0 / std::cos(kPi / 6.0)) / 2.0;
    const auto boltIn = [&](double t, double fu) {  // a bolt in tension through a plate t: Ft or punching
        return std::min(Ft, 0.6 * kPi * dm * t * fu / kGammaM2 / 1000.0);
    };
    // Figure 6.10: m between the bolt and the web's weld, e to the plate's side; the row by the
    // flange has m2 to the flange's weld; the row outside the flange mx and ex.
    const double e = (j.bp - j.w) / 2.0;
    const double m = (j.w - tw) / 2.0 - 0.8 * j.aw * sqrt2;
    const double m2 = j.d1 - 0.8 * j.af * sqrt2;
    const double mx = j.x - 0.8 * j.af * sqrt2;
    if (m <= 0.0 || e <= 0.0 || (j.innerRows > 0 && m2 <= 0.0) || (j.extended && (mx <= 0.0 || j.ex <= 0.0))) return std::nullopt;
    c.alpha = j.alpha > 0.0 ? j.alpha : alphaFigure611(m / (m + e), m2 / (m + e));
    const double hc = h - tb / 2.0;  // the compression flange's centre, from the top
    // The axial force acts in the beam's axis: about the compression's centre it takes from the moment.
    const double axisArm = hc - axis;
    c.momentThere = std::max(std::fabs(j.moment) - j.axial * axisArm / 1000.0, 0.0);
    const double FtPlate = boltIn(j.tp, plateSteel->fu);
    const auto plateStub = [&](double l1, double l2, double mm, double ee, int bolts) {
        return tStub({l1, l2, mm, ee, j.tp, fyp, bolts, FtPlate});
    };
    // The rows from the top: their depth below the beam's top; 'inner' counts below the flange.
    const int ext = j.extended ? 1 : 0;
    const int count = ext + j.innerRows;
    std::vector<double> depth;
    if (j.extended) depth.push_back(-j.x);
    for (int i = 0; i < j.innerRows; ++i) depth.push_back(tf + j.d1 + i * j.p);
    // The column, when there is one: an unstiffened rolled H or I, the beam on its flange.
    std::optional<RolledDimensions> col;
    std::optional<SectionValues> colSection;
    const SteelGrade* colSteel = nullptr;
    double mc = 0.0, ec = 0.0, fyc = 0.0, FtCol = 0.0;
    if (j.column) {
        colSteel = findSteelGrade(j.columnGrade);
        if (colSteel == nullptr || !isIorH(j.columnKind)) return std::nullopt;
        col = rolledDimensions(j.columnKind, j.columnSize);
        colSection = toolboxSection(j.columnKind, j.columnSize);
        if (!col || !colSection) return std::nullopt;
        // Figure 6.8: m to the web less 0.8 of its root radius, e to the flange's edge.
        mc = (j.w - col->tw) / 2.0 - 0.8 * col->r;
        ec = (col->b - j.w) / 2.0;
        if (mc <= 0.0 || ec <= 0.0) return std::nullopt;
        if (pullsTop && j.columnTop > 0.0 && j.columnTop + depth[0] < 1.2 * size->d0) c.clash = "the column ends too near its top bolt row";
        fyc = yieldOf(*colSteel, col->tf);
        FtCol = boltIn(col->tf, colSteel->fu);
    }
    const double emin = j.column ? std::min(e, ec) : e;  // Table 6.2: n = emin, on both sides
    // The column's shear area, with a supplementary web plate its depth times the web (6.2.6.1(6)).
    const double dwcol = j.column ? col->h - 2.0 * (col->tf + col->r) : 0.0;
    const double Avc = j.column ? colSection->Avz + (j.webPlate ? dwcol * col->tw : 0.0) : 0.0;
    // The column's flange as a T-stub over rows a..b (indices into 'depth'), Table 6.4 for an
    // unstiffened flange of a column that runs on: a row alone 2πm / 4m + 1.25e; in a group the
    // end rows πm + p / 2m + 0.625e + 0.5p, the inner ones 2p / p (p their pitches, halved each side).
    struct Component { double resistance = 0.0; bool web = false; int mode = 0; };
    // The web's thickness for tension and compression, one web plate making it 1.5 twc (6.2.6.2(6)).
    const double twEff = j.column && j.webPlate ? 1.5 * col->tw : (j.column ? col->tw : 0.0);

    // Table 6.3: ω of the column web, by β (0 none of the shear, 1 one side, 2 opposite moments).
    const auto omegaOf = [&](double beff) {
        const double ratio = beff * twEff / Avc;
        const double w1 = 1.0 / std::sqrt(1.0 + 1.3 * ratio * ratio), w2 = 1.0 / std::sqrt(1.0 + 5.2 * ratio * ratio);
        const double beta = std::clamp(j.beta, 0.0, 2.0);
        return beta <= 1.0 ? 1.0 + beta * (w1 - 1.0) : w1 + (beta - 1.0) * (w2 - w1);
    };
    // Stiffeners level with the tension flange part the column's flange: the rows next to them are
    // stiffened (Table 6.5, α of Figure 6.11) and no group runs across them.
    const double ts = j.ts > 0.0 ? j.ts : topCut;
    const bool parted = j.column && j.stiffeners;
    const auto nextToStiffener = [&](int r) { return parted && ((j.extended && r == 0) || r == ext); };
    const auto alphaColumn = [&](int r) {
        const double toFace = (j.extended && r == 0 ? j.x : j.d1) + (tf - ts) / 2.0;
        const double m2c = std::max(toFace - 0.8 * j.af * sqrt2, 1.0);
        return alphaFigure611(mc / (mc + ec), m2c / (mc + ec));
    };
    const auto across = [&](int a, int b) { return parted && j.extended && a == 0 && b >= 1; };
    // Row r as a member of the column flange's group a..b: its circular and other lengths.
    const auto columnMember = [&](int r, int a, int b, double& cp, double& nc) {
        // By the column's end (e1 to it) the top row's lengths are cut (Tables 6.4 and 6.5).
        const double e1 = pullsTop && j.columnTop > 0.0 && r == 0 ? j.columnTop + depth[0] : 0.0;
        const double open = 2.0 * mc + 0.625 * ec;
        if (a == b) {
            cp = 2.0 * kPi * mc;
            nc = nextToStiffener(r) ? alphaColumn(r) * mc : 4.0 * mc + 1.25 * ec;
            if (e1 > 0.0) {
                cp = std::min(cp, kPi * mc + 2.0 * e1);
                nc = std::min(nc, nextToStiffener(r) ? std::max(e1 + alphaColumn(r) * mc - open, 1.0) : open + e1);
            }
            return;
        }
        const double above = r > a ? depth[r] - depth[r - 1] : 0.0;
        const double below = r < b ? depth[r + 1] - depth[r] : 0.0;
        if (r == a || r == b) {
            const double pitch = r == a ? below : above;
            cp = kPi * mc + pitch;
            nc = nextToStiffener(r) ? 0.5 * pitch + alphaColumn(r) * mc - (2.0 * mc + 0.625 * ec)
                                    : 2.0 * mc + 0.625 * ec + 0.5 * pitch;
            if (e1 > 0.0) {
                cp = std::min(cp, 2.0 * e1 + pitch);
                if (!nextToStiffener(r)) nc = std::min(nc, e1 + 0.5 * pitch);
            }
        } else {
            cp = above + below;
            nc = 0.5 * (above + below);
        }
    };
    const auto columnSide = [&](int a, int b) {
        if (across(a, b)) return Component{1e18, false, 0};
        double cp = 0.0, nc = 0.0;
        for (int r = a; r <= b; ++r) {
            double cpRow = 0.0, ncRow = 0.0;
            columnMember(r, a, b, cpRow, ncRow);
            cp += cpRow;
            nc += ncRow;
        }
        const TStubResistance flange = tStub({std::min(cp, nc), nc, mc, emin, col->tf, fyc, 2 * (b - a + 1), FtCol});
        // 6.2.6.3: the web in tension over the same length, ω for β.
        const double beff = std::min(cp, nc);
        const double web = omegaOf(beff) * beff * twEff * fyc / kGammaM0 / 1000.0;
        return flange.FTRd <= web ? Component{flange.FTRd, false, flange.mode} : Component{web, true, 0};
    };
    // The compression: the beam's flange and web, Mc,Rd / (h − tf) (6.2.6.7); with a column also
    // its web square to it and its web panel in shear.
    c.FcfbRd = section->Wply * fyb / kGammaM0 / 1000.0 / (dims->h - dims->tf);
    if (haunched) {
        // The section at the plate without the flange between (6.2.6.7(1)), the haunch's flange by
        // what it pushes level; its web plastic, elastic or not counted by its slenderness.
        const double t = std::min(tw, twHaunch), hw = h - tf - tb, eps = std::sqrt(235.0 / fyb);
        double top = dims->b * dims->tf * flat, foot = dims->b * tfHaunch * std::cos(std::atan(j.haunchDepth / j.haunchLength + shape.tan));
        if (!pullsTop) std::swap(top, foot);
        double W = 0.0;
        if (hw / t <= 83.0 * eps) {
            const double y = std::clamp((foot - top + t * hw) / (2.0 * t), 0.0, hw);
            const double even = std::min(top, foot + t * hw);
            W = even * (y + tf / 2.0) + std::min(foot, top + t * hw) * (hw - y + tb / 2.0) + t * (y * y + (hw - y) * (hw - y)) / 2.0;
        } else {
            W = std::min(top, foot) * (hc - tf / 2.0) + (hw / t <= 124.0 * eps ? t * hw * hw / 6.0 : 0.0);
            c.notes.push_back("the haunched web is slender: counted elastic, or not at all over 124 ε");
        }
        c.FcfbRd = W * fyb / kGammaM0 / 1000.0 / (hc - tf / 2.0);
        if (h > 600.0) c.FcfbRd = std::min(c.FcfbRd, foot * fyb / kGammaM0 / 1000.0 / 0.8);  // the web a fifth at most
    } else if (h > 600.0) {
        c.FcfbRd = std::min(c.FcfbRd, dims->b * dims->tf * fyb / kGammaM0 / 1000.0 / 0.8);
    }
    c.FcRd = c.FcfbRd;
    EndPlateLimit compressionLimit = EndPlateLimit::Compression;
    double bareWeb = 0.0;  // kN, the column's web in compression without its stiffeners
    // The axial force is in the compression, not in the rows; the web panel has only the rows' pull.
    double push = c.FcRd;
    if (!j.column) c.FcRd = std::max(push - j.axial, 0.0);
    if (j.column) {
        const double twc = twEff, tfc = col->tf;
        c.VwpRd = 0.9 * fyc * Avc / (std::sqrt(3.0) * kGammaM0) / 1000.0;
        if (j.diagonal > 0.0) {
            // Two struts across the panel: what they carry level (their yield in what is welded on).
            const double wide = (col->b - col->tw) / 2.0 - col->r, across = col->h - 2.0 * col->tf, upright = hc - tf / 2.0;
            const double level = across / std::hypot(across, upright);
            if (j.stiffeners && wide / j.diagonal <= 14.0 * std::sqrt(235.0 / fyc)) c.VwpRd += 2.0 * wide * j.diagonal * fyc / kGammaM0 * level / 1000.0;
            else c.notes.push_back(j.stiffeners ? "the diagonal stiffeners are too slender to count (over 14 ε)" : "diagonal stiffeners count only between level ones");
            c.notes.push_back("the diagonal stiffeners are to be welded to the flanges as strong as they are themselves");
        }
        // beff = tfb + 2√2 ab + 5 (tfc + s) + sp: s the root radius, sp the plate's spread at 45°
        // (2 tp, the plate running on below the flange by tp at least).
        double beff = tb + 2.0 * sqrt2 * j.af + 5.0 * (tfc + col->r) + 2.0 * j.tp;
        if (!pullsTop && j.columnTop > 0.0) beff = std::min(beff, beff / 2.0 + j.columnTop + tb / 2.0);  // no further than its end
        const double omega = omegaOf(beff);
        const double dwc = col->h - 2.0 * (tfc + col->r);
        const double lambdaP = 0.932 * std::sqrt(beff * dwc * fyc / (210000.0 * twc * twc));
        const double rho = lambdaP <= 0.72 ? 1.0 : (lambdaP - 0.2) / (lambdaP * lambdaP);
        const double kwc = j.sigmaCom > 0.7 * fyc ? std::max(1.7 - j.sigmaCom / fyc, 0.0) : 1.0;
        c.beffCwc = beff;
        c.omegaC = omega;
        c.rhoC = rho;
        c.kwc = kwc;
        c.FcwcRd = std::min(omega * kwc * beff * twc * fyc / kGammaM0, omega * kwc * rho * beff * twc * fyc / kGammaM1) / 1000.0;
        // Stiffeners at the compression flange carry with the web (their squash load, Asfy).
        bareWeb = c.FcwcRd;
        if (j.stiffeners) c.FcwcRd += (col->b - col->tw - 2.0 * col->r) * ts * fyc / kGammaM0 / 1000.0;
        if (c.FcwcRd < c.FcRd) {
            c.FcRd = c.FcwcRd;
            compressionLimit = EndPlateLimit::ColumnCompression;
        }
        push = c.FcRd;
        c.FcRd = std::max(push - j.axial, 0.0);
        if (j.beta > 0.0 && c.VwpRd / j.beta < c.FcRd) {
            c.FcRd = c.VwpRd / j.beta;
            compressionLimit = EndPlateLimit::WebPanel;
        }
        if (rho < 1.0) c.notes.push_back("the column web buckles under the flange's push: ρ = " + fixed(rho, 3) + " (6.2.6.2)");
    }
    // The beam side of each row alone: the end plate (Table 6.6) and, below the flange, the beam's
    // web in tension; then every group ending at the row, on the plate and on the column.
    double carried = 0.0;
    std::vector<double> plateCp, plateNc;  // the rows below the flange as members of the plate's group
    for (int i = 0; i < j.innerRows; ++i) {
        const bool first = i == 0, last = i == j.innerRows - 1;
        if (first && last) {
            plateCp.push_back(2.0 * kPi * m);
            plateNc.push_back(c.alpha * m);
        } else if (first) {
            plateCp.push_back(kPi * m + j.p);
            plateNc.push_back(0.5 * j.p + c.alpha * m - (2.0 * m + 0.625 * e));
        } else if (last) {
            plateCp.push_back(kPi * m + j.p);
            plateNc.push_back(2.0 * m + 0.625 * e + 0.5 * j.p);
        } else {
            plateCp.push_back(2.0 * j.p);
            plateNc.push_back(j.p);
        }
    }
    for (int r = 0; r < count; ++r) {
        EndPlateRow row;
        row.h = hc - depth[r];
        const bool outside = j.extended && r == 0;
        const int i = r - ext;  // its index below the flange
        if (outside) {
            const double cp = std::min({2.0 * kPi * mx, kPi * mx + j.w, kPi * mx + 2.0 * e});
            const double nc = std::min({4.0 * mx + 1.25 * j.ex, e + 2.0 * mx + 0.625 * j.ex, 0.5 * j.bp, 0.5 * j.w + 2.0 * mx + 0.625 * j.ex});
            const TStubResistance t = plateStub(std::min(cp, nc), nc, mx, std::min(j.ex, j.column ? ec : j.ex), 2);
            row.alone = t.FTRd;
            row.mode = t.mode;
        } else {
            const double cpAlone = 2.0 * kPi * m;
            const double ncAlone = i == 0 ? c.alpha * m : 4.0 * m + 1.25 * e;
            const TStubResistance t = plateStub(std::min(cpAlone, ncAlone), ncAlone, m, emin, 2);
            const double web = std::min(cpAlone, ncAlone) * twPulled * fyb / kGammaM0 / 1000.0;
            row.alone = std::min(t.FTRd, web);
            row.mode = t.mode;
            if (web < t.FTRd) row.limit = EndPlateLimit::BeamWeb;
        }
        if (j.column) {
            const Component colAlone = columnSide(r, r);
            if (colAlone.resistance < row.alone) {
                row.alone = colAlone.resistance;
                row.limit = colAlone.web ? EndPlateLimit::ColumnWeb : EndPlateLimit::ColumnFlange;
                row.mode = colAlone.mode;
            }
        }
        double limit = row.alone;
        const auto before = [&](int from) {
            double sum = 0.0;
            for (int g = from; g < r; ++g) sum += c.rows[g].Ft;
            return sum;
        };
        // The plate's groups: only rows below the flange (it parts the plate).
        for (int k = 0; !outside && k < i; ++k) {
            double cp = 0.0, nc = 0.0;
            for (int g = k; g <= i; ++g) {
                double cpRow = plateCp[g], ncRow = plateNc[g];
                // In a group of k..i, row k is its first and row i its last.
                if ((g == i && i != j.innerRows - 1) || (g == k && k != 0)) {
                    cpRow = kPi * m + j.p;
                    ncRow = 2.0 * m + 0.625 * e + 0.5 * j.p;
                }
                cp += cpRow;
                nc += ncRow;
            }
            const TStubResistance group = plateStub(std::min(cp, nc), nc, m, emin, 2 * (i - k + 1));
            const double web = std::min(cp, nc) * twPulled * fyb / kGammaM0 / 1000.0;
            const double rest = std::min(group.FTRd, web) - before(k + ext);
            if (rest < limit) {
                limit = std::max(rest, 0.0);
                row.groupFirst = k + 1 + ext;
                row.groupLast = r + 1;
                row.limit = group.FTRd <= web ? EndPlateLimit::Group : EndPlateLimit::GroupWeb;
            }
        }
        // The column's groups: any rows above, the beam's flange does not part the column's.
        for (int k = 0; j.column && k < r; ++k) {
            const Component group = columnSide(k, r);
            const double rest = group.resistance - before(k);
            if (rest < limit) {
                limit = std::max(rest, 0.0);
                row.groupFirst = k + 1;
                row.groupLast = r + 1;
                row.limit = group.web ? EndPlateLimit::ColumnGroupWeb : EndPlateLimit::ColumnGroup;
            }
        }
        // 6.2.7.2(9): a row that carries over 1.9 Ft,Rd takes from the rows below it in proportion.
        for (const EndPlateRow& above : c.rows) {
            if (above.Ft > 1.9 * Ft && above.h > 0.0 && above.Ft * row.h / above.h < limit) {
                limit = above.Ft * row.h / above.h;
                row.limit = EndPlateLimit::StiffRow;
            }
        }
        // The compression takes what is left.
        const double left = std::max(c.FcRd - carried, 0.0);
        if (left < limit) {
            limit = left;
            row.limit = compressionLimit;
        }
        row.Ft = std::max(limit, 0.0);
        carried += row.Ft;
        switch (row.limit) {
            case EndPlateLimit::Plate: row.governs = "end plate, mode " + std::to_string(row.mode); break;
            case EndPlateLimit::BeamWeb: row.governs = "beam web in tension"; break;
            case EndPlateLimit::Group: row.governs = "rows " + std::to_string(row.groupFirst) + "–" + std::to_string(row.groupLast) + " as a group"; break;
            case EndPlateLimit::GroupWeb: row.governs = "beam web in tension (group)"; break;
            case EndPlateLimit::StiffRow: row.governs = "a stiff row above (6.2.7.2(9))"; break;
            case EndPlateLimit::Compression: row.governs = "the compression flange"; break;
            case EndPlateLimit::WebPanel: row.governs = "the column web panel in shear"; break;
            case EndPlateLimit::ColumnCompression: row.governs = "the column web in compression"; break;
            case EndPlateLimit::ColumnFlange: row.governs = "column flange, mode " + std::to_string(row.mode); break;
            case EndPlateLimit::ColumnWeb: row.governs = "column web in tension"; break;
            case EndPlateLimit::ColumnGroup: row.governs = "column flange, rows " + std::to_string(row.groupFirst) + "–" + std::to_string(row.groupLast); break;
            case EndPlateLimit::ColumnGroupWeb: row.governs = "column web in tension, rows " + std::to_string(row.groupFirst) + "–" + std::to_string(row.groupLast); break;
        }
        // Its stiffness (Table 6.11): the end plate k5, the bolts k10 and with a column its flange
        // k4 and its web in tension k3, each over the least of the row's length alone and in the
        // group of all the rows on its side.
        {
            double leffPlate = 0.0, mPlate = m;
            if (outside) {
                const double cp = std::min({2.0 * kPi * mx, kPi * mx + j.w, kPi * mx + 2.0 * e});
                const double nc = std::min({4.0 * mx + 1.25 * j.ex, e + 2.0 * mx + 0.625 * j.ex, 0.5 * j.bp, 0.5 * j.w + 2.0 * mx + 0.625 * j.ex});
                leffPlate = std::min(cp, nc);
                mPlate = mx;
            } else {
                leffPlate = std::min(2.0 * kPi * m, i == 0 ? c.alpha * m : 4.0 * m + 1.25 * e);
                if (j.innerRows > 1) leffPlate = std::min(leffPlate, std::min(plateCp[i], plateNc[i]));
            }
            const double d = size->d;
            const double other = j.column ? col->tf : j.tp;  // a splice's other plate as thick
            const double Lb = j.tp + other + 2.0 * 0.15 * d + (0.625 * d + 0.9 * d) / 2.0;
            double flex = 1.0 / (0.9 * leffPlate * std::pow(j.tp, 3.0) / std::pow(mPlate, 3.0)) + 1.0 / (1.6 * size->As / Lb);
            if (j.ridge) flex += 1.0 / (0.9 * leffPlate * std::pow(j.tp, 3.0) / std::pow(mPlate, 3.0));  // the other plate
            if (j.column) {
                double cp = 0.0, nc = 0.0;
                columnMember(r, r, r, cp, nc);
                double leffCol = std::min(cp, nc);
                const int first = parted && !(j.extended && r == 0) ? ext : 0;
                const int last = parted && j.extended && r == 0 ? 0 : count - 1;
                if (last > first) {
                    columnMember(r, first, last, cp, nc);
                    leffCol = std::min(leffCol, std::min(cp, nc));
                }
                flex += 1.0 / (0.9 * leffCol * std::pow(col->tf, 3.0) / std::pow(mc, 3.0));
                flex += 1.0 / (0.7 * leffCol * twEff / dwcol);
            }
            row.k = 1.0 / flex;
        }
        c.rows.push_back(row);
    }
    for (const EndPlateRow& row : c.rows) c.MjRd += row.Ft * row.h / 1000.0;
    // 6.3.3.1: the rows as one spring at zeq; Sj,ini = E z² / Σ 1/k (6.27), the web panel k1 and the
    // web in compression k2 in series (rigid when stiffened, or with no column).
    {
        double sumKh = 0.0, sumKh2 = 0.0;
        for (const EndPlateRow& row : c.rows) {
            sumKh += row.k * row.h;
            sumKh2 += row.k * row.h * row.h;
        }
        c.zeq = sumKh > 0.0 ? sumKh2 / sumKh : 0.0;
        c.keq = c.zeq > 0.0 ? sumKh / c.zeq : 0.0;
        double flex = c.keq > 0.0 ? 1.0 / c.keq : 0.0;
        if (j.column) {
            if (j.beta > 0.0) {
                c.k1 = 0.38 * Avc / (j.beta * c.zeq);
                flex += 1.0 / c.k1;
            }
            if (!j.stiffeners) {
                c.k2 = 0.7 * c.beffCwc * twEff / dwcol;
                flex += 1.0 / c.k2;
            }
        }
        constexpr double E = 210000.0;
        c.SjIni = flex > 0.0 ? E * c.zeq * c.zeq / flex / 1e6 : 0.0;  // kN·m/rad
        // 6.3.1(6): μ = 1 up to 2/3 Mj,Rd, then (1.5 MEd / Mj,Rd)^2.7 for an end plate.
        const double ratio = c.MjRd > 0.0 ? c.momentThere / c.MjRd : 0.0;
        const double mu = ratio <= 2.0 / 3.0 ? 1.0 : std::pow(1.5 * std::min(ratio, 1.0), 2.7);
        c.Sj = c.SjIni / mu;
        // 5.2.2.5: rigid over kb E Ib / Lb, pinned under 0.5 E Ib / Lb.
        if (j.beamLength > 0.0) {
            const double EIL = E * section->Iy / j.beamLength / 1e6;
            c.rigidLimit = (j.braced ? 8.0 : 25.0) * EIL;
            c.pinnedLimit = 0.5 * EIL;
            c.stiffnessClass = c.SjIni >= c.rigidLimit ? "rigid" : (c.SjIni <= c.pinnedLimit ? "nominally pinned" : "semi-rigid");
        }
        // 5.2.3: full strength when it carries the beam's plastic moment (and twice the column's
        // that runs on past it), pinned under a quarter of it.
        c.MplRd = section->Wply * fyb / kGammaM0 / 1e6;
        if (j.column) c.MplRd = std::min(c.MplRd, (j.columnTop > 0.0 ? 1.0 : 2.0) * colSection->Wply * fyc / kGammaM0 / 1e6);
        c.strengthClass = c.MjRd >= c.MplRd ? "full strength" : (c.MjRd <= 0.25 * c.MplRd ? "nominally pinned" : "partial strength");
    }
    // The shear: the shear rows wholly, the rows in tension 0.4/1.4 of their shear (Table 3.4),
    // bearing on the thinner of the plate and the column's flange.
    BoltedJoint plain;
    plain.size = j.size;
    plain.boltClass = j.boltClass;
    plain.grade = j.plateGrade;
    plain.t = j.tp;
    if (j.column && col->tf * colSteel->fu < j.tp * plateSteel->fu) {
        plain.grade = j.columnGrade;
        plain.t = col->tf;
    }
    plain.rows = 2;
    plain.e1 = 3.0 * size->d0;
    plain.p1 = plain.e1;
    plain.e2 = emin;
    const auto bolt = checkBolts(plain);
    const double FvRd = bolt ? bolt->FvRd : 0.0;
    const double perBolt = bolt ? std::min(FvRd, bolt->FbRdInner) : 0.0;
    c.VRd = 2.0 * j.shearRows * perBolt + 2.0 * count * 0.4 / 1.4 * FvRd;
    if (j.column && j.beta > 0.0) c.VRd = std::min(c.VRd, c.VwpRd / j.beta);
    // Notes.
    if (j.tp > 0.36 * size->d * std::sqrt(cls->fub / fyp))
        c.notes.push_back("the plate thicker than 0.36 d √(fub/fy): little rotation capacity (6.4.2)");
    if (j.ridge) c.notes.push_back("two equal beams plate to plate, the same moment on both");
    else if (!j.column) c.notes.push_back("the support taken as rigid: a column's flange and web are not in this check");
    else if (!j.stiffeners && j.columnTop > 0.0) c.notes.push_back("an unstiffened column that ends over the joint");
    else if (!j.stiffeners) c.notes.push_back("an unstiffened column that runs on past the joint");
    else c.notes.push_back("the stiffeners taken as welded to both flanges and the web, level with the beam's flanges");
    // The welds (4.5.3.2): σ⊥ = τ⊥ = q / (√2 a) for q per mm across a fillet, τ∥ along it; the
    // combined √(σ⊥² + 3 (τ⊥² + τ∥²)) ≤ fu / (βw γM2), σ⊥ ≤ 0.9 fu / γM2 never governs a fillet.
    {
        auto& w = c.welds;
        // fu and βw of the weaker of the plate and the beam (4.5.3.2(6)).
        const bool plateWeaker = plateSteel->fu <= beamSteel->fu;
        w.fuw = (plateWeaker ? plateSteel->fu : beamSteel->fu) / (betaW(plateWeaker ? j.plateGrade : j.beamGrade) * kGammaM2);
        const double ratio = c.MjRd > 0.0 ? c.momentThere / c.MjRd : 0.0;
        double pulled = 0.0;
        for (const EndPlateRow& row : c.rows) pulled += row.Ft;
        // With nothing pulled the axial force and the moment share it between the two flanges.
        c.FcEd = c.momentThere > 0.0 ? pulled * ratio + j.axial
                                     : std::max((std::fabs(j.moment) * 1000.0 + j.axial * (axis - tf / 2.0)) / (hc - tf / 2.0), 0.0);
        c.useCompression = push > 0.0 ? c.FcEd / push : 99.0;
        // The flange: across, 2F / (√2 a L) ≤ fuw -> F = fuw a L / √2.
        w.flangeLength = dims->b + (dims->b - tw - 2.0 * dims->r);
        w.flangeRd = w.fuw * j.af * w.flangeLength / std::sqrt(2.0) / 1000.0;
        double flangeAtMj = 0.0;  // the rows the flange serves: above it and the one below it
        for (int r = 0; r < count && r <= ext; ++r) flangeAtMj += c.rows[r].Ft;
        w.flangeAtMj = flangeAtMj;
        w.flangeEd = flangeAtMj * ratio;
        w.flangeFullStrength = w.flangeRd >= dims->b * tf * fyb / kGammaM0 / 1000.0;
        // The web: the shear along both fillets over the web's depth, the rows below the one by the
        // flange across them over the zone from the flange to half a pitch past the last row.
        w.webLength = h - 2.0 * (std::max(tf, tb) + dims->r);
        double webRows = 0.0;
        for (int r = ext + 1; r < count; ++r) webRows += c.rows[r].Ft;
        w.webZone = j.innerRows > 1 ? (j.innerRows - 1) * j.p + j.p / 2.0 : 0.0;
        const auto webStress = [&](double tension, double shear) {
            const double q = w.webZone > 0.0 ? tension * 1000.0 / (2.0 * w.webZone) : 0.0;  // N/mm per fillet
            const double sigma = q / (std::sqrt(2.0) * j.aw);                               // = τ⊥
            const double along = shear * 1000.0 / (2.0 * j.aw * w.webLength);
            return std::sqrt(sigma * sigma + 3.0 * (sigma * sigma + along * along));
        };
        w.webStress = webStress(webRows * ratio, std::fabs(j.shear));
        w.webStressAtMj = webStress(webRows, c.VRd);
        // The stiffeners at the compression flange: what the bare web does not carry, along four
        // fillets of the web's depth less the corners' snipes (the root radius).
        if (j.column && j.stiffeners) {
            w.stiffenerForce = std::max(c.FcEd - bareWeb, 0.0);
            w.stiffenerForceAtMj = std::max(pulled + j.axial - bareWeb, 0.0);
            w.stiffenerLength = dwcol;
            const double fuc = std::min(colSteel->fu, plateSteel->fu);
            const double fvw = fuc / std::sqrt(3.0) / (betaW(j.columnGrade) * kGammaM2);
            w.stiffenerRd = 4.0 * j.as * w.stiffenerLength * fvw / 1000.0;
            // The push comes in across the fillets on the flange: a L fu / (√2 βw γM2) (4.5.3.2).
            w.stiffenerFlangeRd = 4.0 * j.as * ((col->b - col->tw) / 2.0 - col->r) * fuc / (std::sqrt(2.0) * betaW(j.columnGrade) * kGammaM2) / 1000.0;
        }
        const auto use = [&](double flange, double web, double stiffener) {
            double u = std::max(flange / w.flangeRd, web / w.fuw);
            if (w.stiffenerRd > 0.0) u = std::max({u, stiffener / w.stiffenerRd, stiffener / w.stiffenerFlangeRd});
            return u;
        };
        w.use = use(w.flangeEd, w.webStress, w.stiffenerForce);
        w.useAtMj = use(w.flangeAtMj, w.webStressAtMj, w.stiffenerForceAtMj);
        if (w.useAtMj > 1.0) c.notes.push_back("the welds are weaker than the joint (6.2.3(4)): size them for Mj,Rd");
    }
    if (haunched) {
        // Where the haunch ends: the push of its flange across the beam's web, on the length its
        // flange stands on (6.2.6.7(2), 6.2.6.2), the web taken as stressed along to its yield.
        double held = c.FcEd;  // kN in the haunch's flange: the push, or the rows' pull
        if (!pullsTop) {
            held = 0.0;
            for (const EndPlateRow& row : c.rows) held += c.MjRd > 0.0 ? row.Ft * std::min(c.momentThere / c.MjRd, 1e3) : 0.0;
        }
        held = std::max(held, 0.0);
        c.tipForce = held * std::tan(angle);
        const double stiff = tfHaunch / std::sin(angle), dwb = dims->h - 2.0 * (dims->tf + dims->r);
        const double beff = stiff + 5.0 * (dims->tf + dims->r), part = beff * tw / section->Avz;
        const double omega = 1.0 / std::sqrt(1.0 + 1.3 * part * part), lambda = 0.932 * std::sqrt(beff * dwb * fyb / (210000.0 * tw * tw));
        const double rho = lambda <= 0.72 ? 1.0 : (lambda - 0.2) / (lambda * lambda);
        c.tipRd = 0.7 * omega * rho * beff * tw * fyb / kGammaM1 / 1000.0;
        if (j.tipStiffeners) c.tipRd += (dims->b - tw - 2.0 * dims->r) * (j.ts > 0.0 ? j.ts : dims->tf) * fyb / kGammaM0 / 1000.0;
        c.useTip = c.tipForce / c.tipRd;
        // The haunch hands its flange's force to the beam along the two fillets of its web.
        c.haunchWeldForce = held / flat;
        c.haunchWeldRd = 2.0 * j.aw * shape.inner / flat * beamSteel->fu / (std::sqrt(3.0) * betaW(j.beamGrade) * kGammaM2) / 1000.0;
        c.useHaunchWeld = c.haunchWeldForce / c.haunchWeldRd;
        const auto clash = [&](bool when, const char* why) { if (when && c.clash.empty()) c.clash = why; };
        clash(angle > kPi / 4.0 + 1e-9, "the haunch is steeper than 45° to the beam (6.2.6.7(2))");
        // No bolt on the beam's own bottom flange, which runs on to the plate (depths from the top).
        const double from = 2.0 * shape.top - topCut - j.aw * sqrt2 - 0.95 * size->d, to = 2.0 * shape.top + j.aw * sqrt2 + 0.95 * size->d;
        std::vector<double> all = depth;
        for (int i = 0; i < j.shearRows; ++i) all.push_back(h - tb - j.d1 - i * j.p);
        for (const double each : all) {
            const double at = pullsTop ? each : h - each;
            clash(at > from && at < to, "a bolt row sits on the beam's bottom flange inside the haunch");
        }
        if (tfHaunch < dims->tf || twHaunch < tw) c.notes.push_back("the haunch's flange and web should be no thinner than the beam's (6.2.6.7(2))");
        c.notes.push_back(j.ridge ? "the beam's bottom flange inside the haunch is not counted; the beam past the haunch needs its own check"
                                  : "the beam's bottom flange inside the haunch is not counted; the beam past the haunch and the column need their own check");
    }
    if (j.columnTop > 0.0 && j.cap > 0.0) c.notes.push_back("the plate on the column's end is not counted as a stiffener of its flange");
    c.useMoment = c.MjRd > 0.0 ? c.momentThere / c.MjRd : 99.0;
    c.useShear = c.VRd > 0.0 ? std::fabs(j.shear) / c.VRd : 99.0;
    c.worst = std::max({c.useMoment, c.useShear, c.welds.use, c.useCompression, c.useTip, c.useHaunchWeld});
    if (first && !c.clash.empty()) {
        c.worst = 99.0;
        c.notes.insert(c.notes.begin(), c.clash);
    }
    return c;
}

}  // namespace

std::optional<EndPlateCheck> checkEndPlate(const EndPlateJoint& given) {
    EndPlateJoint j = given;
    if (j.ridge) {
        j.column = false;
        j.columnTop = j.cap = 0.0;
    }
    auto c = pulledEndPlate(j, !j.ridge, true);
    if (!c) return std::nullopt;
    if (j.momentUp == 0.0 && j.shearUp == 0.0 && j.axialUp == 0.0) {
        if (j.ridge) c->notes.push_back("the moment pulls the bottom; wind that lifts the roof turns it: give its forces too");
        else if (j.haunchDepth > 0.0) c->notes.push_back("the moment pulls the top; wind that lifts the roof turns it: give its forces too");
        return c;
    }
    // Turned: the rows at the other flange pull, all the rest are far from it.
    EndPlateJoint up = j;
    up.extended = false;
    up.innerRows = j.shearRows;
    up.shearRows = j.innerRows + (j.extended ? 1 : 0);
    up.alpha = 0.0;
    up.moment = j.momentUp;
    up.shear = j.shearUp;
    up.axial = j.axialUp;
    auto turned = pulledEndPlate(up, j.ridge, false);
    if (!turned) {
        c->worst = 99.0;
        c->notes.push_back("no bolt row at the other flange takes the moment turned by the wind");
        return c;
    }
    for (const std::string& note : turned->notes)
        if (std::find(c->notes.begin(), c->notes.end(), note) == c->notes.end()) c->notes.push_back(note);
    c->worst = std::max(c->worst, turned->worst);
    c->turned.push_back(std::move(*turned));
    return c;
}

namespace {

// One line of n bolts at the pitch p1 along the load, twisted by the load off its line: the outer
// bolt takes V/n down and beta V across, beta = 6 z / (n (n + 1) p1).
struct BoltLine {
    int n = 1;
    double p1 = 0.0, d = 0.0, d0 = 0.0, fub = 0.0, beta = 0.0;
};

// What one bolt of the line bears on a plate t thick, kN: down (the load's direction: e1 and p1,
// across e2) and across, towards the edge e2 off or away from it (no end near that way).
struct BoltBearing {
    double down = 0.0, toEdge = 0.0, away = 0.0;
};
BoltBearing boltBearing(const BoltLine& line, double t, double fu, double endDown, double endAcross, double edgeDown) {
    const double ratio = std::min(line.fub / fu, 1.0), d0 = line.d0, whole = fu * line.d * t / kGammaM2 / 1000.0;
    // Down: the end is e1 (the plate's or none for a web), the pitch p1, the edge across e2.
    const double k1v = std::clamp(2.8 * endAcross / d0 - 1.7, 0.0, 2.5);
    const double abv = line.n > 1 ? std::min({endDown / (3.0 * d0), line.p1 / (3.0 * d0) - 0.25, ratio}) : std::min(endDown / (3.0 * d0), ratio);
    // Across: the end is e2, the edges e1 and p1 (in the others' place).
    double k1h = 2.8 * edgeDown / d0 - 1.7;
    if (line.n > 1) k1h = std::min(k1h, 1.4 * line.p1 / d0 - 1.7);
    k1h = std::clamp(k1h, 0.0, 2.5);
    return {k1v * std::max(abv, 0.0) * whole, k1h * std::min(endAcross / (3.0 * d0), ratio) * whole, k1h * ratio * whole};
}

// The whole line's, for the load down: each way with its own k1 and αb, combined the same way.
double lineBearing(const BoltLine& line, const BoltBearing& one) {
    if (one.down <= 0.0 || one.toEdge <= 0.0) return 0.0;
    return line.n / std::sqrt(std::pow(1.0 / one.down, 2.0) + std::pow(line.beta * line.n / one.toEdge, 2.0));
}

// Its use with a force N across beside the load V (+ towards the edge): the twist pushes one outer
// bolt towards the edge and the other away from it, N all of them one way.
double lineBearingUse(const BoltLine& line, const BoltBearing& one, double V, double N) {
    if (one.down <= 0.0 || one.toEdge <= 0.0) return 99.0;
    double worst = 0.0;
    for (const double side : {1.0, -1.0}) {
        const double across = side * line.beta * V + N / line.n;
        worst = std::max(worst, std::hypot(V / line.n / one.down, across / (across > 0.0 ? one.toEdge : one.away)));
    }
    return worst;
}

// The line's outer bolt with both forces, kN.
double outerBolt(const BoltLine& line, double V, double N) { return std::hypot(V / line.n, line.beta * V + std::fabs(N) / line.n); }

constexpr double kE = 210000.0;

// A plate b wide and t thick pushed along its length (buckling curve c) with the push 'off' its
// middle at the ends: N / (χ Npl) + N off / (1 − N / Ncr) / Mpl = 1.
double plateStrut(double b, double t, double fy, double length, double off, double* slenderness = nullptr, double* reduction = nullptr) {
    const double Npl = b * t * fy, Ncr = kPi * kPi * kE * b * t * t * t / 12.0 / std::max(length * length, 1.0);
    const double lambda = std::sqrt(Npl / Ncr);
    const double phi = 0.5 * (1.0 + 0.49 * (lambda - 0.2) + lambda * lambda);
    const double chi = lambda <= 0.2 ? 1.0 : std::min(1.0, 1.0 / (phi + std::sqrt(phi * phi - lambda * lambda)));
    if (slenderness != nullptr) *slenderness = lambda;
    if (reduction != nullptr) *reduction = chi;
    const double Mpl = b * t * t / 4.0 * fy;
    double lo = 0.0, hi = chi * Npl / kGammaM1;
    if (off <= 0.0) return hi / 1000.0;
    hi = std::min(hi, 0.999 * Ncr);
    for (int i = 0; i < 60; ++i) {
        const double N = (lo + hi) / 2.0;
        (N / (chi * Npl / kGammaM1) + N * off / (1.0 - N / Ncr) / (Mpl / kGammaM0) <= 1.0 ? lo : hi) = N;
    }
    return lo / 1000.0;
}

// A plate h high and t thick with the shear V, its moment V z and the pull N across one section
// (EN 1993-1-1 6.2.10: the yield lowered by a shear over half the plastic one; 6.2.9.1(4)): the
// shares of the moment and of the pull.
struct PlateShares {
    double moment = 0.0, pull = 0.0;
};
PlateShares plateShares(double h, double t, double fy, double V, double z, double N) {
    const double Vpl = h * t * fy / (std::sqrt(3.0) * kGammaM0) / 1000.0, v = std::fabs(V) / Vpl;
    const double left = 1.0 - (v > 0.5 ? std::pow(2.0 * v - 1.0, 2.0) : 0.0);
    if (v >= 1.0 || left <= 0.0) return {99.0, 99.0};
    return {std::fabs(V) * z * 1000.0 / (left * h * h * t / 4.0 * fy / kGammaM0), std::fabs(N) * 1000.0 / (left * h * t * fy / kGammaM0)};
}

// A column's web behind a plate or a flange that spreads the force to beff (6.2.6.2 and 6.2.6.3), kN.
double webBehind(const RolledDimensions& column, double Avc, double fy, double beff, bool pushed) {
    const double omega = 1.0 / std::sqrt(1.0 + 1.3 * std::pow(beff * column.tw / Avc, 2.0));
    double rho = 1.0;
    if (pushed) {
        const double lambda = 0.932 * std::sqrt(beff * (column.h - 2.0 * (column.tf + column.r)) * fy / (kE * column.tw * column.tw));
        if (lambda > 0.72) rho = (lambda - 0.2) / (lambda * lambda);
    }
    return omega * rho * beff * column.tw * fy / kGammaM0 / 1000.0;
}

// The web or a leg torn out behind n bolts pulled across to the edge 'end' off (3.10.2, eq. 3.9), kN:
// all the pitches in tension and two planes in shear, or, where there is an end 'side' off, one plane
// and the tension up to that end.
double tornAcross(int n, double p1, double d0, double end, double side, double t, double fy, double fu) {
    const double plane = t * std::max(end - d0 / 2.0, 0.0) * fy / (std::sqrt(3.0) * kGammaM0);
    const double between = (n - 1) * std::max(p1 - d0, 0.0);
    double least = t * between * fu / kGammaM2 + 2.0 * plane;
    if (side > 0.0) least = std::min(least, t * (between + std::max(side - d0 / 2.0, 0.0)) * fu / kGammaM2 + plane);
    return least / 1000.0;
}

// The least each way, and the use of the two forces with what decides it. A row of nothing (a
// T-stub without room) carries nothing.
void sumUp(AlongCheck& along, double V, double N, double VRd, const std::string& governs, double& use, std::string& decides) {
    along.pull = along.push = 1e18;
    for (const AlongRow& row : along.rows) {
        if (row.pull > 0.0 && row.pull < along.pull) { along.pull = row.pull; along.governsPull = row.name; }
        if (row.push > 0.0 && row.push < along.push) { along.push = row.push; along.governsPush = row.name; }
    }
    use = VRd > 0.0 ? std::fabs(V) / VRd : 99.0;
    decides = governs;
    if (N != 0.0 && std::fabs(N) / (N > 0.0 ? along.pull : along.push) > use) {
        use = std::fabs(N) / (N > 0.0 ? along.pull : along.push);
        decides = N > 0.0 ? along.governsPull : along.governsPush;
    }
    for (TogetherRow& row : along.together) {
        row.use = std::min(row.use, 99.0);
        if (row.use > use) { use = row.use; decides = row.name; }
    }
    use = std::min(use, 99.0);
}

// Where the beam's flanges are cut back for the girder's and where the joint sits in what is left,
// with the resistances of the notched end and of the girder's web. 'gap' is from the girder's web to
// the beam's end, 'hp' the height of the plate or the angles, 'side' the width of the girder's web
// they hold between the welds or the bolts and 'tall' its height, 'holes' in the girder's web,
// 'drilled' the beam's; 'wide' what the joint takes across a column's web.
struct NotchSection {
    double area = 0.0, modulus = 0.0, middle = 0.0;  // mm², mm³, its centroid under the beam's top
    double plastic = 0.0;                            // kN, its plastic shear
};

// What fails of the member across the beam's end, a girder or a column, and of the beam cut for it.
enum class OnWeb { Shear, Bearing, Bent, Cut };
const char* nameOn(const GirderCheck& c, OnWeb what) {
    switch (what) {
        case OnWeb::Shear:   return c.upright ? "the column's web in shear" : "the girder's web in shear";
        case OnWeb::Bearing: return c.upright ? "bearing on the column's web" : "bearing on the girder's web";
        case OnWeb::Bent:    return c.upright ? "the column's web bent out of its plane" : "the girder's web bent out of its plane";
        case OnWeb::Cut:     return c.upright ? "the beam at its trimmed flanges" : "the beam at its notch";
    }
    return "";
}

// The moment V reach at the end of what is cut off the beam, the pin at the support's web (elastic;
// 6.2.8 over half the plastic shear), kN.
double cutBending(const NotchSection& rest, double reach, double fy) {
    double low = 0.0, high = rest.plastic;
    for (int i = 0; i < 60; ++i) {
        const double V = (low + high) / 2.0, v = V / rest.plastic, reduced = v > 0.5 ? 1.0 - std::pow(2.0 * v - 1.0, 2.0) : 1.0;
        (V * 1000.0 * reach <= reduced * rest.modulus * fy / kGammaM0 ? low : high) = V;
    }
    return low;
}

// A web under a joint that holds 'across' of the 'span' between its flanges over a length 'along'
// them: in shear on both sides of the joint, hp high, and out of its plane by yield lines from that
// block to flanges that turn freely, or the block punched through.
void webOf(GirderCheck& c, double t, double fy, double fu, double hp, double lost, double across, double along, double span) {
    double through = hp * t * fy / (std::sqrt(3.0) * kGammaM0);
    if (lost > 0.0) through = std::min(through, (hp - lost) * t * fu / (std::sqrt(3.0) * kGammaM2));
    c.webShear = 2.0 * through / 1000.0;
    const double beta = std::min(across / span, 0.99), eta = along / span, plate = t * t * fy / 4.0 / kGammaM0;
    c.webOut = std::min(plate * (4.0 * eta / (1.0 - beta) + 8.0 * std::sqrt(2.0 / (1.0 - beta))),
                        2.0 * (across + along) * t * fy / (std::sqrt(3.0) * kGammaM0)) / 1000.0;
}

// A beam between a column's flanges, on its web: 'wide' is what the joint takes of the web across.
GirderCheck atColumnsWeb(const GirderSupport& g, const RolledDimensions& column, const SteelGrade& columnSteel, const RolledDimensions& beam, const SteelGrade& steel,
                         double gap, int n, double p1, double e1, double d0, double side, double tall, double wide, bool holes, NotchSection& rest) {
    GirderCheck c;
    c.upright = true;
    const double hp = 2.0 * e1 + (n - 1) * p1, clear = 10.0, own = beam.tf + beam.r;
    const auto up5 = [](double value) { return std::ceil(value / 5.0 - 1e-9) * 5.0; };
    // The room between the flanges at the beam's end, 5 mm clear on each side; near the web the root radii take of it.
    const double into = std::clamp(column.r - gap, 0.0, column.r), radius = column.r - std::sqrt(column.r * column.r - into * into);
    const double room = column.h - 2.0 * (column.tf + radius), flange = (column.b - column.tw) / 2.0;
    if (gap < flange + 5.0 && beam.b > room - 10.0 + 1e-9) {
        c.trim = std::floor((room - 10.0) / 5.0 + 1e-9) * 5.0;
        c.length = up5(flange + clear - gap);
    }
    const double needTrim = c.trim, needLength = c.length;
    if (g.trim > 0.0 && g.trim < beam.b) {
        c.trim = g.trim;
        if (c.length <= 0.0) c.length = up5(std::max(flange + clear - gap, 5.0));
    }
    if (c.trim != 0.0 && g.notchLength > 0.0) c.length = g.notchLength;
    if (needLength > 0.0 && (c.trim > needTrim + 0.01 || c.length < needLength - 0.01)) c.clash = "the beam's flanges are trimmed too little for the column's";
    if (c.length > 0.0 && c.trim < beam.tw + 2.0 * beam.r) c.clash = "the column is too small: nothing would be left of the beam's flanges between its own";
    if (wide > column.h - 2.0 * (column.tf + column.r) + 0.01) c.clash = "the joint is wider than the column's web between its root radii";
    c.left = beam.h;
    c.reach = c.length > 0.0 ? gap + c.length : 0.0;
    c.first = g.first > 0.0 ? g.first : (beam.h - hp) / 2.0 + e1;
    if (c.clash.empty() && (c.first - e1 < own - 0.01 || c.first - e1 + hp > beam.h - own + 0.01)) c.clash = "the joint is taller than the beam's web between the root radii";
    if (c.length > 0.0 && c.trim > 0.0) {
        const double web = beam.h - 2.0 * beam.tf, arm = (beam.h - beam.tf) / 2.0, fy = yieldOf(steel, beam.tf);
        rest.area = 2.0 * c.trim * beam.tf + beam.tw * web;
        rest.middle = beam.h / 2.0;
        rest.modulus = (beam.tw * web * web * web / 12.0 + 2.0 * c.trim * beam.tf * (beam.tf * beam.tf / 12.0 + arm * arm)) / rest.middle;
        rest.plastic = (beam.tw * web + (beam.tw + 2.0 * beam.r) * beam.tf) * fy / (std::sqrt(3.0) * kGammaM0) / 1000.0;  // 6.2.6(3)
        c.notchBending = cutBending(rest, c.reach, fy);
    }
    // The web spans from flange to flange, across the joint.
    webOf(c, column.tw, yieldOf(columnSteel, column.tf), columnSteel.fu, hp, holes ? n * d0 : 0.0, side, tall, column.h - 2.0 * column.tf);
    return c;
}

std::optional<GirderCheck> atGirder(const GirderSupport& g, const RolledDimensions& beam, const SteelGrade& steel, double gap,
                                    int n, double p1, double e1, double e2b, double d0, double side, double tall, double wide, bool holes, bool drilled,
                                    NotchSection& rest) {
    const auto girder = rolledDimensions(g.kind, g.size);
    const SteelGrade* girderSteel = findSteelGrade(g.grade);
    if (!girder || !isIorH(g.kind) || girderSteel == nullptr) return std::nullopt;
    if (g.upright) return atColumnsWeb(g, *girder, *girderSteel, beam, steel, gap, n, p1, e1, d0, side, tall, wide, holes, rest);
    GirderCheck c;
    const double hp = 2.0 * e1 + (n - 1) * p1, up5 = 5.0, clear = 10.0;
    const auto rounded = [&](double value) { return std::max(0.0, std::ceil(value / up5 - 1e-9)) * up5; };
    // The notches, from the beam's top down: past the girder's flange and its root, and at least all of the beam's own.
    const double root = girder->tf + girder->r, own = beam.tf + beam.r, flange = (girder->b - girder->tw) / 2.0;
    double needTop = 0.0, needBottom = 0.0, needLength = 0.0;
    if (gap < flange + clear - 1e-9) {
        // Only what stands level with a flange is in its way.
        const bool top = root - g.drop > 0.0 && g.drop + beam.h > 0.0, bottom = g.drop + beam.h > girder->h - root;
        if (top) needTop = std::max(root - g.drop, own);
        if (bottom) needBottom = std::max(g.drop + beam.h - (girder->h - root), own);
        if (top || bottom) needLength = flange + clear - gap;
    }
    c.top = g.notchTop > 0.0 ? g.notchTop : rounded(needTop);
    c.bottom = g.notchBottom > 0.0 ? g.notchBottom : rounded(needBottom);
    const bool notched = c.top > 0.0 || c.bottom > 0.0;
    c.length = !notched ? 0.0 : g.notchLength > 0.0 ? g.notchLength : rounded(needLength > 0.0 ? needLength : e2b);
    c.reach = notched ? gap + c.length : 0.0;
    c.left = beam.h - c.top - c.bottom;
    if (c.left <= 0.0) { c.clash = "nothing is left of the beam between its notches"; c.left = 0.0; }
    if (c.top < needTop - 0.01 || c.bottom < needBottom - 0.01 || c.length < needLength - 0.01) c.clash = "the notch is too small for the girder's flange";
    // The flat of both webs, from the beam's top down.
    const double from = std::max(c.top > 0.0 ? c.top : own, root - g.drop);
    const double to = std::min(beam.h - (c.bottom > 0.0 ? c.bottom : own), girder->h - root - g.drop);
    const double above = (from + to - hp) / 2.0;
    c.first = g.first > 0.0 ? g.first : e1 + std::clamp(std::round(above / up5) * up5, std::min(from, above), std::max(to - hp, above));
    if (c.clash.empty() && (c.first - e1 < from - 0.01 || c.first - e1 + hp > to + 0.01)) c.clash = "the joint is taller than the webs' flat between the notches and the root radii";
    // The beam at its notches: a tee, or the web alone.
    const double tw = beam.tw, fy = yieldOf(steel, beam.tf), fu = steel.fu, last = c.first + (n - 1) * p1;
    if (notched && c.left > 0.0) {
        double moment = 0.0, inertia = 0.0;
        const auto add = [&](double b, double h, double top) {
            rest.area += b * h;
            moment += b * h * (top + h / 2.0);
            inertia += b * h * (h * h / 12.0 + (top + h / 2.0) * (top + h / 2.0));
        };
        const double lower = beam.h - c.bottom;
        double web0 = c.top, web1 = lower;
        if (c.top <= 0.0) { add(beam.b, beam.tf, 0.0); web0 = beam.tf; }
        if (c.bottom <= 0.0) { add(beam.b, beam.tf, beam.h - beam.tf); web1 = beam.h - beam.tf; }
        add(tw, std::max(web1 - web0, 0.0), web0);
        rest.middle = moment / rest.area;
        inertia -= rest.area * rest.middle * rest.middle;
        rest.modulus = inertia / std::max(rest.middle - c.top, lower - rest.middle);
        // EN 1993-1-1 6.2.6(3): a tee's shear area, or a plate's.
        double shear = tw * std::max(web1 - web0, 0.0);
        if (c.top <= 0.0 || c.bottom <= 0.0) shear += (tw + 2.0 * beam.r) * beam.tf / 2.0;
        const double plastic = shear * fy / (std::sqrt(3.0) * kGammaM0) / 1000.0;
        c.notchShear = std::min(plastic, (shear - (drilled ? n * d0 * tw : 0.0)) * fu / (std::sqrt(3.0) * kGammaM2) / 1000.0);
        // The bolts hold the web up: with the top cut it tears out up to the notch (3.10.2, eq. 3.10).
        if (drilled && c.top > 0.0) {
            const double Ant = tw * (e2b - d0 / 2.0), Anv = tw * (last - c.top - (n - 0.5) * d0);
            c.notchTearing = std::max((0.5 * fu * Ant / kGammaM2 + fy * Anv / (std::sqrt(3.0) * kGammaM0)) / 1000.0, 1e-9);
        }
        rest.plastic = plastic;
        c.notchBending = cutBending(rest, c.reach, fy);
        // SCI P358 (Cheng, Yura, Johnson): given for S275 and S355, by the yield between and past them.
        const double hw = beam.h / tw, by275 = std::max(steel.fy40, 275.0) / 275.0;
        c.lengthLimit = hw <= 54.3 / std::sqrt(by275) ? beam.h : 160000.0 / std::pow(by275, 1.5) * beam.h / (hw * hw * hw);
        c.depthLimit = c.top > 0.0 && c.bottom > 0.0 ? beam.h / 5.0 : beam.h / 2.0;
    }
    webOf(c, girder->tw, yieldOf(*girderSteel, girder->tf), girderSteel->fu, hp, holes ? n * d0 : 0.0, tall, side, girder->h - 2.0 * girder->tf);
    return c;
}

// What the notch adds to a force along the beam, which acts at the bolts' middle: alone and with V.
void notchAlong(std::vector<std::string>& notes, AlongCheck& along, const GirderCheck& c, const NotchSection& rest, double fy, double middle, double V, double N) {
    // With a beam on each side the web has the two of them together (onGirdersWeb).
    if (!c.both) along.rows.push_back({nameOn(c, OnWeb::Bent), c.webOut, c.webOut, "Tab. 7.13"});
    if (c.across > 0.0) notes.push_back(c.upright ? "the column's web under a force along the beam: yield lines as in Table 7.13, its flanges taken as free to turn"
                                                  : "the girder's web under a force along the beam: yield lines as in Table 7.13, its flanges taken as free to turn");
    const bool both = V > 0.0 && N != 0.0;
    if (both && !c.both) along.together.push_back({nameOn(c, OnWeb::Bent), std::fabs(N) / c.webOut + std::pow(V / c.webShear, 2.0), "Tab. 7.13"});
    if (rest.area <= 0.0) return;
    const double perN = 1000.0 * (1.0 / rest.area + std::fabs(middle - rest.middle) / rest.modulus) / (fy / kGammaM0);
    along.rows.push_back({nameOn(c, OnWeb::Cut), 1.0 / perN, 1.0 / perN, "EN 1993-1-1 6.2.9"});
    if (!both) return;
    const double v = V / rest.plastic, reduced = v >= 1.0 ? 1e-9 : v > 0.5 ? 1.0 - std::pow(2.0 * v - 1.0, 2.0) : 1.0;
    along.together.push_back({nameOn(c, OnWeb::Cut), (std::fabs(N) * perN + V * 1000.0 * c.reach / (rest.modulus * fy / kGammaM0)) / reduced, "EN 1993-1-1 6.2.10"});
}

// A notch past the limits up to which its web does not buckle does not carry, whatever the force.
void notchLimits(const GirderCheck& c, double& use, std::string& decides) {
    if (c.length <= 0.0 || c.upright) return;
    const double over = std::max(c.length / c.lengthLimit, std::max(c.top, c.bottom) / c.depthLimit);
    if (over > 1.0 && over > use) { use = std::min(over, 99.0); decides = "the notch's size"; }
}

// Nor does a joint whose parts do not fit.
void mustFit(const std::string& clash, double& use, std::string& decides) {
    if (clash.empty()) return;
    use = 99.0;
    decides = "the joint does not fit";
}

// The loads the girder's web has from this beam (V, N) and, with one on each side, from the other.
void loadGirder(GirderCheck& c, const GirderSupport& g, double V, double N) {
    c.both = g.both;
    c.onWeb = std::fabs(V) + (g.both ? std::fabs(g.otherShear) : 0.0);
    c.across = std::fabs(N - (g.both ? g.otherAxial : 0.0));
}

// The web between two beams: their shears add up in shear and in bearing, of their pulls only the
// difference bends it.
void onGirdersWeb(GirderCheck& c, double& use, std::string& decides) {
    if (!c.both) return;
    const double shear = c.onWeb / c.webShear;
    const auto take = [&](double value, const char* name) {
        c.webUse = std::max(c.webUse, std::min(value, 99.0));
        if (std::min(value, 99.0) > use) { use = std::min(value, 99.0); decides = name; }
    };
    take(shear, nameOn(c, OnWeb::Shear));
    if (c.webBearing > 0.0) take(c.onWeb / c.webBearing, nameOn(c, OnWeb::Bearing));
    if (c.across > 0.0) take(c.across / c.webOut + shear * shear, nameOn(c, OnWeb::Bent));
}

// What the check of a beam on a web leaves out.
void webNotes(std::vector<std::string>& notes, const GirderCheck& c) {
    if (!c.clash.empty()) notes.push_back(c.clash);
    notes.push_back(c.upright ? "the column itself, its compression and bending, is not in this check" : "the girder itself, its bending and its torsion, is not in this check");
    if (!c.both) notes.push_back(c.upright ? "a beam on the other side of the column's web, if there is one, is not in this check"
                                           : "a beam on the other side of the girder's web, if there is one, is not in this check");
    if (c.length > 0.0) notes.push_back(c.upright ? "the beam is taken as held against lateral-torsional buckling: trimmed flanges lower its resistance to it"
                                                  : "the beam is taken as held against lateral-torsional buckling: a notch lowers its resistance to it");
}
const char* sharedBolts(const GirderCheck& c) {
    return c.upright ? "the bolts through the column's web hold both beams: the first one must be held while the second goes on"
                     : "the bolts through the girder's web hold both beams: the first one must be held while the second goes on";
}

// The joint of the beam opposite is the same with that beam's forces; the worse of the two decides.
template <class Joint, class Check>
void withOpposite(const Joint& j, std::optional<Check>& c, std::optional<Check> (*check)(const Joint&)) {
    if (!c || !c->girder || !j.girder.both) return;
    Joint other = j;
    std::swap(other.shear, other.girder.otherShear);
    std::swap(other.axial, other.girder.otherAxial);
    const auto o = check(other);
    if (!o) return;
    c->girder->otherUse = o->use;
    c->girder->otherDecides = o->decides;
    if (o->use > c->use) { c->use = o->use; c->decides = o->decides; }
    for (const std::string& note : o->notes)
        if (std::find(c->notes.begin(), c->notes.end(), note) == c->notes.end()) c->notes.push_back(note);
}

std::optional<FinPlateCheck> finPlateOf(const FinPlateJoint& j) {
    const BoltSize* size = findBoltSize(j.size);
    const BoltClass* cls = findBoltClass(j.boltClass);
    const SteelGrade* plateSteel = findSteelGrade(j.plateGrade);
    const SteelGrade* beamSteel = findSteelGrade(j.beamGrade);
    if (size == nullptr || cls == nullptr || plateSteel == nullptr || beamSteel == nullptr || !isIorH(j.beamKind)) return std::nullopt;
    const auto dims = rolledDimensions(j.beamKind, j.beamSize);
    const auto section = toolboxSection(j.beamKind, j.beamSize);
    if (!dims || !section || j.bolts < 1 || j.tp <= 0.0 || j.z <= 0.0) return std::nullopt;
    const SteelGrade* columnSteel = findSteelGrade(j.columnGrade);
    const bool onColumn = j.column && !j.girder.on;
    const auto col = onColumn ? rolledDimensions(j.columnKind, j.columnSize) : std::nullopt;
    if (onColumn && (!col || !isIorH(j.columnKind) || columnSteel == nullptr)) return std::nullopt;
    FinPlateCheck c;
    const int n = j.bolts;
    const double d = size->d, d0 = size->d0, fub = cls->fub;
    const double fyp = yieldOf(*plateSteel, j.tp), fup = plateSteel->fu;
    const double tw = dims->tw, fyb = yieldOf(*beamSteel, dims->tf), fuBeam = beamSteel->fu;
    const double hp = 2.0 * j.e1 + (n - 1) * j.p1;
    NotchSection rest;
    if (j.girder.on) {
        c.girder = atGirder(j.girder, *dims, *beamSteel, j.z - j.e2b, n, j.p1, j.e1, j.e2b, d0, j.tp + 2.0 * std::sqrt(2.0) * j.a, hp, tw + 2.0 * (j.tp + std::sqrt(2.0) * j.a), false, true, rest);
        if (!c.girder) return std::nullopt;
        loadGirder(*c.girder, j.girder, j.shear, j.axial);
    }
    // The beam's web over the first bolt and under the last: far, but for a notch.
    const double far = 30.0 * d0, over = c.girder && c.girder->top > 0.0 ? std::max(c.girder->first - c.girder->top, 0.0) : far;
    const double under = c.girder && c.girder->bottom > 0.0 ? std::max(dims->h - c.girder->bottom - c.girder->first - (n - 1) * j.p1, 0.0) : far;
    // The bolt group, one line, twisted by V z: the outer bolt takes V/n down and V z ymax / Σy²
    // across; as a resistance VRd = n Fv / √((1 + α n)² + (β n)²), α = 0, β = 6 z / (n (n+1) p1).
    const bool lowDuctility = cls->name == "4.8" || cls->name == "5.8" || cls->name == "6.8" || cls->name == "10.9";
    c.FvRd = (lowDuctility ? 0.5 : 0.6) * fub * size->As / kGammaM2 / 1000.0;  // the thread in the plane
    const double beta = n > 1 ? 6.0 * j.z / (n * (n + 1.0) * j.p1) : 0.0;
    const double twist = n > 1 ? std::sqrt(1.0 + (beta * n) * (beta * n)) : 1.0;
    if (n == 1) c.notes.push_back("one bolt cannot take the moment V z: give two at least");
    c.boltGroup = n * c.FvRd / twist;
    const BoltLine line{n, j.p1, d, d0, fub, beta};
    const BoltBearing onPlate = boltBearing(line, j.tp, fup, j.e1, j.e2, j.e1);
    c.plateBearing = lineBearing(line, onPlate);
    // The web: its end is a notch's edge or none, e2b across.
    const BoltBearing onWeb = boltBearing(line, tw, fuBeam, over, j.e2b, std::min(over, under));
    c.webBearing = lineBearing(line, onWeb);
    // The plate in shear: gross (1.27 for the moment, as SCI P358), net, block tearing (3.10.2,
    // eq. 3.10 for an eccentric load), bending when it is short.
    const double gross = hp * j.tp / 1.27 * fyp / (std::sqrt(3.0) * kGammaM0) / 1000.0;
    const double net = (hp - n * d0) * j.tp * fup / (std::sqrt(3.0) * kGammaM2) / 1000.0;
    c.plateShear = std::min(gross, net);
    const double Ant = j.tp * (j.e2 - d0 / 2.0), Anv = j.tp * (hp - j.e1 - (n - 0.5) * d0);
    c.blockTearing = (0.5 * fup * Ant / kGammaM2 + fyp * Anv / (std::sqrt(3.0) * kGammaM0)) / 1000.0;
    if (hp < 2.73 * j.z) c.plateBending = j.tp * hp * hp / 6.0 * fyp / kGammaM0 / j.z / 1000.0;
    // A long one buckles sideways too (SCI P358 from tp / 0.15; EN 1993-1-1 6.3.2.2 with curve d).
    if (j.z > j.tp / 0.15) {
        const double lambda = 2.8 * std::sqrt(j.z * hp / 1.5) / j.tp / (kPi * std::sqrt(kE / fyp));
        const double phi = 0.5 * (1.0 + 0.76 * (lambda - 0.2) + lambda * lambda);
        const double chi = lambda <= 0.2 ? 1.0 : std::min(1.0, 1.0 / (phi + std::sqrt(phi * phi - lambda * lambda)));
        c.plateBending = chi * j.tp * hp * hp / 6.0 * fyp / j.z / 1000.0;  // γM1 = 1
    }
    // The beam's web in shear (6.2.6).
    c.webShear = section->Avz * fyb / (std::sqrt(3.0) * kGammaM0) / 1000.0;
    if (c.girder && c.girder->notchShear > 0.0) c.webShear = c.girder->notchShear;
    // The two welds along the plate, the shear and the moment V z: per mm √(v² + m²) ≤ fvw,d a.
    // The weaker of the joined parts gives fu (4.5.3.2(5)); an unknown support is taken as the beam's steel.
    const SteelGrade* behind = c.girder ? findSteelGrade(j.girder.grade) : onColumn ? columnSteel : beamSteel;
    const double fvwd = std::min(fup, behind->fu) / std::sqrt(3.0) / (betaW((c.girder || onColumn) && behind->fu < fup ? behind->name : j.plateGrade) * kGammaM2);
    const double perV = 1.0 / (2.0 * hp), perM = 6.0 * j.z / (2.0 * hp * hp);
    c.welds = fvwd * j.a / std::sqrt(perV * perV + perM * perM) / 1000.0;
    if (j.a < 0.5 * j.tp) c.notes.push_back("welds under 0.5 tp: the plate is stronger than its welds");
    // The least.
    std::vector<std::pair<double, std::string>> all = {
        {c.boltGroup, "bolts in shear"}, {c.plateBearing, "bearing on the plate"}, {c.webBearing, "bearing on the web"},
        {c.plateShear, "the plate in shear"}, {c.blockTearing, "block tearing of the plate"},
        {c.plateBending > 0.0 ? c.plateBending : 1e18, "the plate in bending"}, {c.webShear, "the web in shear"},
        {c.welds, "the welds"}};
    if (c.girder) {
        for (const auto& [value, name] : {std::pair<double, const char*>{c.girder->notchTearing, "block tearing of the beam's web"},
                                          {c.girder->notchBending, nameOn(*c.girder, OnWeb::Cut)}, {c.girder->both ? 0.0 : c.girder->webShear, nameOn(*c.girder, OnWeb::Shear)},
                                          {c.girder->both ? 0.0 : c.girder->webBearing, nameOn(*c.girder, OnWeb::Bearing)}})
            if (value > 0.0) all.push_back({value, name});
    }
    c.VRd = 1e18;
    for (const auto& [value, name] : all) {
        if (value < c.VRd) { c.VRd = value; c.governs = name; }
    }
    if (j.tp > 0.5 * d) c.notes.push_back("the plate over 0.5 d: it may not rotate enough for a pinned joint");
    if (c.girder) {
        webNotes(c.notes, *c.girder);
    }
    if (hp < 0.6 * dims->h) c.notes.push_back("the plate under 0.6 h of the beam: the beam may twist at its end");
    if (j.e1 < 1.2 * d0 || j.e2 < 1.2 * d0 || j.e2b < 1.2 * d0) c.notes.push_back("an edge under 1.2 d0 (Table 3.3)");
    if (n > 1 && j.p1 < 2.2 * d0) c.notes.push_back("p1 under 2.2 d0 (Table 3.3)");
    // A force along the beam, through the bolts' middle.
    const double V = std::fabs(j.shear), N = j.axial;
    const double plateNet = 0.9 * (hp - n * d0) * j.tp * fup / kGammaM2 / 1000.0;
    const double plateTorn = tornAcross(n, j.p1, d0, j.e2, j.e1, j.tp, fyp, fup), webTorn = tornAcross(n, j.p1, d0, j.e2b, std::min(over, under), tw, fyb, fuBeam);
    // Pushed: a strut from the welds to the bolts, over a lap, its far end free to sway.
    const double pushedPlate = plateStrut(hp, j.tp, fyp, 1.2 * j.z, (j.tp + tw) / 2.0);
    const double weldsAlong = fvwd * j.a * 2.0 * hp / 1000.0;
    c.along.rows = {{"bolts in shear", n * c.FvRd, n * c.FvRd, "Tab. 3.4"},
                    {"bearing on the plate", n * onPlate.toEdge, n * onPlate.away, "Tab. 3.4"},
                    {"bearing on the web", n * onWeb.toEdge, n * onWeb.away, "Tab. 3.4"},
                    {"the plate, gross and net", std::min(hp * j.tp * fyp / kGammaM0 / 1000.0, plateNet), 0.0, "EN 1993-1-1 6.2.3"},
                    {"block tearing of the plate", plateTorn, 0.0, "3.10.2"},
                    {"block tearing of the beam's web", webTorn, 0.0, "3.10.2"},
                    {"the plate in buckling", 0.0, pushedPlate, "EN 1993-1-1 6.3"},
                    {"the welds", weldsAlong, weldsAlong, "4.5.3"}};
    if (onColumn) {
        const double fyc = yieldOf(*columnSteel, col->tf), Avc = toolboxSection(j.columnKind, j.columnSize)->Avz;
        const double beff = hp + 2.0 * std::sqrt(2.0) * j.a + 5.0 * (col->tf + col->r);
        c.along.rows.push_back({"the column's web behind the joint", webBehind(*col, Avc, fyc, beff, false), webBehind(*col, Avc, fyc, beff, true), "6.2.6.2, 6.2.6.3"});
    } else if (N != 0.0 && !c.girder) {
        c.notes.push_back("the support itself is not in this check");
    }
    if (V > 0.0 && N != 0.0) {
        const PlateShares shares = plateShares(hp, j.tp, fyp, V, j.z, N);
        const double across = perM * V + perV * std::fabs(N);
        c.along.together = {{"bolts in shear", outerBolt(line, V, N) / c.FvRd, "Tab. 3.4"},
                            {"bearing on the plate", lineBearingUse(line, onPlate, V, N), "Tab. 3.4"},
                            {"bearing on the web", lineBearingUse(line, onWeb, V, N), "Tab. 3.4"},
                            {"the welds", std::hypot(perV * V, across) * 1000.0 / (fvwd * j.a), "4.5.3.3"}};
        if (N > 0.0) {
            c.along.together.push_back({"the plate, gross and net", std::max(shares.moment + shares.pull * shares.pull, std::hypot(V / net, N / plateNet)), "EN 1993-1-1 6.2.10"});
            c.along.together.push_back({"block tearing of the plate", V / c.blockTearing + N / plateTorn, "3.10.2"});
            c.along.together.push_back({"block tearing of the beam's web", c.girder && c.girder->notchTearing > 0.0 ? V / c.girder->notchTearing + N / webTorn : std::hypot(V / c.webShear, N / webTorn), "3.10.2"});
            c.notes.push_back("the standard has no rule for a block torn out by both forces: their shares are added, on the safe side");
        } else {
            c.along.together.push_back({"the plate in buckling", shares.moment + std::fabs(N) / pushedPlate, "EN 1993-1-1 6.3"});
        }
    }
    if (c.girder) notchAlong(c.notes, c.along, *c.girder, rest, fyb, c.girder->first + (n - 1) * j.p1 / 2.0, V, N);
    sumUp(c.along, V, N, c.VRd, c.governs, c.use, c.decides);
    if (c.girder) onGirdersWeb(*c.girder, c.use, c.decides);
    if (c.girder) notchLimits(*c.girder, c.use, c.decides);
    if (c.girder) mustFit(c.girder->clash, c.use, c.decides);
    return c;
}

}  // namespace

std::optional<FinPlateCheck> checkFinPlate(const FinPlateJoint& j) {
    auto c = finPlateOf(j);
    withOpposite(j, c, finPlateOf);
    return c;
}

namespace {

// Two lines of n bolts pulled off a leg, a plate or a flange: a T-stub over all the rows (6.2.4), its
// yield lines those of Tables 6.4 and 6.6 halved between the rows and at the ends, 'end' past the
// outer bolts; 'm' and 'e' from a line to the web and to the edge, 'least' the smaller edge of the two.
struct PulledRows {
    int n;
    double p1, fub;
    const BoltSize* size;
    double stub(double m, double e, double least, double end, double t, double fy, double fu, double& leff) const {
        if (m <= 0.0) return 0.0;
        const double Ft = 0.9 * fub * size->As / kGammaM2 / 1000.0, dm = size->acrossFlats * (1.0 + 1.0 / std::cos(kPi / 6.0)) / 2.0;
        const double line = 2.0 * m + 0.625 * e, circle = kPi * m;
        const double straight = 2.0 * std::min(line, end) + 2.0 * (n - 1) * std::min(line, p1 / 2.0);
        const double round = 2.0 * std::min(circle, 2.0 * end) + 2.0 * (n - 1) * std::min(circle, p1);
        leff = std::min(straight, round);
        return tStub({leff, straight, m, least, t, fy, 2 * n, std::min(Ft, 0.6 * kPi * dm * t * fu / kGammaM2 / 1000.0)}).FTRd;
    }
};

std::optional<CleatCheck> cleatsOf(const CleatJoint& j) {
    const BoltSize* size = findBoltSize(j.size);
    const BoltClass* cls = findBoltClass(j.boltClass);
    const SteelGrade* angleSteel = findSteelGrade(j.angleGrade);
    const SteelGrade* beamSteel = findSteelGrade(j.beamGrade);
    const SteelGrade* columnSteel = findSteelGrade(j.columnGrade);
    if (size == nullptr || cls == nullptr || angleSteel == nullptr || beamSteel == nullptr || !isIorH(j.beamKind)) return std::nullopt;
    if (j.angleKind != ToolboxKind::EqualAngle && j.angleKind != ToolboxKind::UnequalAngle) return std::nullopt;
    const auto dims = rolledDimensions(j.beamKind, j.beamSize);
    const auto section = toolboxSection(j.beamKind, j.beamSize);
    const auto angle = rolledDimensions(j.angleKind, j.angleSize);
    if (!dims || !section || !angle || j.bolts < 1 || j.p1 < 0.0 || j.e1 <= 0.0) return std::nullopt;
    const int n = j.bolts;
    const double d = size->d, d0 = size->d0, fub = cls->fub;
    const double ta = angle->tw, onBeam = j.longOnBeam ? angle->h : angle->b, onSupport = j.longOnBeam ? angle->b : angle->h;
    const double e2w = onBeam - j.z, e2s = onSupport - j.g, e2b = j.z - j.gap;  // the legs' edges, the beam's end
    if (e2w <= d0 / 2.0 || e2s <= d0 / 2.0 || e2b <= d0 / 2.0 || j.gap < 0.0) return std::nullopt;
    if (j.z < ta + d0 / 2.0 || j.g < ta + d0 / 2.0) return std::nullopt;
    CleatCheck c;
    const double hp = 2.0 * j.e1 + (n - 1) * j.p1;
    c.length = hp;
    const bool onColumn = j.column && !j.girder.on;
    NotchSection rest;
    if (j.girder.on) {
        // Held between the angles' bolts, the holes left out of the yield lines along the rows.
        c.girder = atGirder(j.girder, *dims, *beamSteel, j.gap, n, j.p1, j.e1, e2b, d0, 2.0 * j.g + dims->tw - d0, (n - 1) * j.p1, dims->tw + 2.0 * onSupport, true, true, rest);
        if (!c.girder) return std::nullopt;
        loadGirder(*c.girder, j.girder, j.shear, j.axial);
    }
    const double fya = yieldOf(*angleSteel, ta), fua = angleSteel->fu;
    const double tw = dims->tw, fyb = yieldOf(*beamSteel, dims->tf), fuBeam = beamSteel->fu;
    const bool lowDuctility = cls->name == "4.8" || cls->name == "5.8" || cls->name == "6.8" || cls->name == "10.9";
    c.FvRd = (lowDuctility ? 0.5 : 0.6) * fub * size->As / kGammaM2 / 1000.0;  // the thread in the plane
    const auto betaOf = [&](double off) { return n > 1 ? 6.0 * off / (n * (n + 1.0) * j.p1) : 0.0; };
    const auto twist = [&](double off) { return std::sqrt(1.0 + std::pow(betaOf(off) * n, 2.0)); };
    if (n == 1) c.notes.push_back("one bolt cannot take the moment V z: give two at least");
    // The bolts: the web's in two planes; the support's in one, two lines, half the shear each.
    c.webBolts = 2.0 * n * c.FvRd / twist(j.z);
    c.supportBolts = 2.0 * n * c.FvRd / twist(j.g);
    // Bearing. The beam's web has no end near down the load but a notch's edge, the column's flange none.
    const BoltLine atWeb{n, j.p1, d, d0, fub, betaOf(j.z)}, atSupport{n, j.p1, d, d0, fub, betaOf(j.g)};
    const double farAway = 30.0 * d0, over = c.girder && c.girder->top > 0.0 ? std::max(c.girder->first - c.girder->top, 0.0) : farAway;
    const double under = c.girder && c.girder->bottom > 0.0 ? std::max(dims->h - c.girder->bottom - c.girder->first - (n - 1) * j.p1, 0.0) : farAway;
    const BoltBearing onWeb = boltBearing(atWeb, tw, fuBeam, over, e2b, std::min(over, under)), onAngles = boltBearing(atWeb, 2.0 * ta, fua, j.e1, e2w, j.e1);
    c.webBearing = lineBearing(atWeb, onWeb);
    c.angleBearingWeb = lineBearing(atWeb, onAngles);
    c.angleBearingSupport = 2.0 * lineBearing(atSupport, boltBearing(atSupport, ta, fua, j.e1, e2s, j.e1));
    if (c.girder) {
        const auto girder = rolledDimensions(j.girder.kind, j.girder.size);
        c.girder->webBearing = 2.0 * lineBearing(atSupport, boltBearing(atSupport, girder->tw, findSteelGrade(j.girder.grade)->fu, farAway, farAway, farAway));
    }
    const auto col = onColumn ? rolledDimensions(j.columnKind, j.columnSize) : std::nullopt;
    if (onColumn) {
        if (!col || !isIorH(j.columnKind) || columnSteel == nullptr) return std::nullopt;
        const double edge = col->b / 2.0 - tw / 2.0 - j.g;
        if (edge <= d0 / 2.0) return std::nullopt;
        c.columnBearing = 2.0 * lineBearing(atSupport, boltBearing(atSupport, col->tf, columnSteel->fu, farAway, edge, farAway));
        if (tw / 2.0 + onSupport > col->b / 2.0 + 0.5) c.notes.push_back("the angles stand past the column flange's edges");
        if (edge < 1.2 * d0) c.notes.push_back("the bolts under 1.2 d0 from the column flange's edge (Table 3.3)");
    }
    // The two angles in shear (gross with 1.27 for the moment, net), the block torn out of the leg
    // with the smaller edge (3.10.2, eq. 3.10), bending at the bolts further off when they are short.
    const double gross = hp * ta / 1.27 * fya / (std::sqrt(3.0) * kGammaM0) / 1000.0;
    const double net = (hp - n * d0) * ta * fua / (std::sqrt(3.0) * kGammaM2) / 1000.0;
    c.angleShear = 2.0 * std::min(gross, net);
    const double Ant = ta * (std::min(e2w, e2s) - d0 / 2.0), Anv = ta * (hp - j.e1 - (n - 0.5) * d0);
    c.blockTearing = 2.0 * (0.5 * fua * Ant / kGammaM2 + fya * Anv / (std::sqrt(3.0) * kGammaM0)) / 1000.0;
    const double off = std::max(j.z, j.g);
    if (hp < 2.73 * off) c.angleBending = 2.0 * ta * hp * hp / 6.0 * fya / kGammaM0 / off / 1000.0;
    // The beam's web, gross and with its holes.
    c.webShear = std::min(section->Avz * fyb / (std::sqrt(3.0) * kGammaM0),
                          (section->Avz - n * d0 * tw) * fuBeam / (std::sqrt(3.0) * kGammaM2)) / 1000.0;
    if (c.girder && c.girder->notchShear > 0.0) c.webShear = c.girder->notchShear;
    std::vector<std::pair<double, std::string>> all = {
        {c.webBolts, "the web's bolts in shear"}, {c.supportBolts, "the support's bolts in shear"},
        {c.webBearing, "bearing on the web"}, {c.angleBearingWeb, "bearing on the angles at the web"},
        {c.angleBearingSupport, "bearing on the angles at the support"},
        {onColumn ? c.columnBearing : 1e18, "bearing on the column's flange"}, {c.angleShear, "the angles in shear"},
        {c.blockTearing, "block tearing of the angles"}, {c.angleBending > 0.0 ? c.angleBending : 1e18, "the angles in bending"},
        {c.webShear, "the web in shear"}};
    if (c.girder) {
        for (const auto& [value, name] : {std::pair<double, const char*>{c.girder->notchTearing, "block tearing of the beam's web"},
                                          {c.girder->notchBending, nameOn(*c.girder, OnWeb::Cut)}, {c.girder->both ? 0.0 : c.girder->webShear, nameOn(*c.girder, OnWeb::Shear)},
                                          {c.girder->both ? 0.0 : c.girder->webBearing, nameOn(*c.girder, OnWeb::Bearing)}})
            if (value > 0.0) all.push_back({value, name});
    }
    c.VRd = 1e18;
    for (const auto& [value, name] : all) {
        if (value < c.VRd) { c.VRd = value; c.governs = name; }
    }
    if (const std::string clash = cleatClash(j); !clash.empty()) c.notes.push_back(clash);
    if (c.girder) {
        webNotes(c.notes, *c.girder);
    }
    if (hp < 0.6 * dims->h) c.notes.push_back("the angles under 0.6 h of the beam: the beam may twist at its end");
    if (j.e1 < 1.2 * d0 || e2w < 1.2 * d0 || e2s < 1.2 * d0 || e2b < 1.2 * d0) c.notes.push_back("an edge under 1.2 d0 (Table 3.3)");
    if (n > 1 && j.p1 < 2.2 * d0) c.notes.push_back("p1 under 2.2 d0 (Table 3.3)");
    if (!onColumn && !c.girder) c.notes.push_back("the support itself is not in this check");
    // A force along the beam, through the bolts' middle. Pulled, the legs on the support and the
    // column's flange are T-stubs over the rows (6.2.4; the yield lines of Tables 6.4 and 6.6 halved
    // between the rows and at the angles' ends).
    const double V = std::fabs(j.shear), N = j.axial;
    const PulledRows rows{n, j.p1, fub, size};
    double leff = 0.0, flange = 0.0;
    const double edge = onColumn ? col->b / 2.0 - tw / 2.0 - j.g : 1e9, least = std::min(e2s, edge), nothing = 1e-9;
    const double legs = std::max(rows.stub(j.g - ta - 0.8 * angle->r, e2s, least, j.e1, ta, fya, fua, leff), nothing);
    const double legsNet = 0.9 * (hp - n * d0) * 2.0 * ta * fua / kGammaM2 / 1000.0;
    const double legsTorn = tornAcross(n, j.p1, d0, e2w, j.e1, 2.0 * ta, fya, fua), webTorn = tornAcross(n, j.p1, d0, e2b, std::min(over, under), tw, fyb, fuBeam);
    // Pushed: each leg a strut from the support to the web's bolts, held by the web between them.
    const double pushedLegs = 2.0 * plateStrut(hp, ta, fya, 1.2 * j.z, 0.0);
    c.along.rows = {{"the web's bolts in shear", 2.0 * n * c.FvRd, 2.0 * n * c.FvRd, "Tab. 3.4"},
                    {"bearing on the web", n * onWeb.toEdge, n * onWeb.away, "Tab. 3.4"},
                    {"bearing on the angles at the web", n * onAngles.toEdge, n * onAngles.away, "Tab. 3.4"},
                    {"the angles, gross and net", std::min(hp * 2.0 * ta * fya / kGammaM0 / 1000.0, legsNet), 0.0, "EN 1993-1-1 6.2.3"},
                    {"block tearing of the angles", legsTorn, 0.0, "3.10.2"},
                    {"block tearing of the beam's web", webTorn, 0.0, "3.10.2"},
                    {"the angles pulled off the support", legs, 0.0, "6.2.4"},
                    {"the angles in buckling", 0.0, pushedLegs, "EN 1993-1-1 6.3"}};
    if (onColumn) {
        const double fyc = yieldOf(*columnSteel, col->tf), Avc = toolboxSection(j.columnKind, j.columnSize)->Avz;
        flange = std::max(rows.stub(tw / 2.0 + j.g - col->tw / 2.0 - 0.8 * col->r, edge, least, 1e9, col->tf, fyc, columnSteel->fu, leff), nothing);
        c.along.rows.push_back({"the column's flange in bending", flange, 0.0, "6.2.6.4"});
        c.along.rows.push_back({"the column's web behind the joint", webBehind(*col, Avc, fyc, leff, false),
                                webBehind(*col, Avc, fyc, hp + 5.0 * (col->tf + col->r), true), "6.2.6.2, 6.2.6.3"});
    }
    if (V > 0.0 && N != 0.0) {
        const PlateShares shares = plateShares(hp, 2.0 * ta, fya, V, j.z, N);
        c.along.together = {{"the web's bolts in shear", outerBolt(atWeb, V, N) / (2.0 * c.FvRd), "Tab. 3.4"},
                            {"bearing on the web", lineBearingUse(atWeb, onWeb, V, N), "Tab. 3.4"},
                            {"bearing on the angles at the web", lineBearingUse(atWeb, onAngles, V, N), "Tab. 3.4"}};
        if (N > 0.0) {
            // The bolts reach Ft,Rd, the prying in it, where the weaker T-stub reaches its own.
            c.along.together.push_back({"the support's bolts, shear and pull", V / c.supportBolts + N / (1.4 * (onColumn ? std::min(legs, flange) : legs)), "Tab. 3.4"});
            c.along.together.push_back({"the angles, gross and net", std::max(shares.moment + shares.pull * shares.pull, std::hypot(V / (2.0 * net), N / legsNet)), "EN 1993-1-1 6.2.10"});
            c.along.together.push_back({"the angles pulled off the support", N / legs + std::pow(V / c.angleShear, 2.0), "6.2.4"});
            c.along.together.push_back({"block tearing of the angles", V / c.blockTearing + N / legsTorn, "3.10.2"});
            c.along.together.push_back({"block tearing of the beam's web", c.girder && c.girder->notchTearing > 0.0 ? V / c.girder->notchTearing + N / webTorn : std::hypot(V / c.webShear, N / webTorn), "3.10.2"});
            c.notes.push_back("the standard has no rule for a block torn out by both forces: their shares are added, on the safe side");
        } else {
            c.along.together.push_back({"the angles in buckling", shares.moment + std::fabs(N) / pushedLegs, "EN 1993-1-1 6.3"});
        }
    }
    if (c.girder) notchAlong(c.notes, c.along, *c.girder, rest, fyb, c.girder->first + (n - 1) * j.p1 / 2.0, V, N);
    sumUp(c.along, V, N, c.VRd, c.governs, c.use, c.decides);
    if (c.girder) onGirdersWeb(*c.girder, c.use, c.decides);
    if (c.girder) notchLimits(*c.girder, c.use, c.decides);
    mustFit(cleatClash(j), c.use, c.decides);
    if (c.girder) mustFit(c.girder->clash, c.use, c.decides);
    return c;
}

}  // namespace

std::optional<CleatCheck> checkCleats(const CleatJoint& j) {
    auto c = cleatsOf(j);
    if (c && c->girder && j.girder.both) c->notes.push_back(sharedBolts(*c->girder));
    withOpposite(j, c, cleatsOf);
    return c;
}

namespace {

std::optional<HeaderPlateCheck> headerPlateOf(const HeaderPlateJoint& j) {
    const BoltSize* size = findBoltSize(j.size);
    const BoltClass* cls = findBoltClass(j.boltClass);
    const SteelGrade* plateSteel = findSteelGrade(j.plateGrade);
    const SteelGrade* beamSteel = findSteelGrade(j.beamGrade);
    const SteelGrade* columnSteel = findSteelGrade(j.columnGrade);
    if (size == nullptr || cls == nullptr || plateSteel == nullptr || beamSteel == nullptr || !isIorH(j.beamKind)) return std::nullopt;
    const auto dims = rolledDimensions(j.beamKind, j.beamSize);
    if (!dims || j.bolts < 1 || j.p1 < 0.0 || j.e1 <= 0.0 || j.tp <= 0.0 || j.a <= 0.0) return std::nullopt;
    const int n = j.bolts;
    const double d = size->d, d0 = size->d0, fub = cls->fub, tw = dims->tw, hp = 2.0 * j.e1 + (n - 1) * j.p1;
    if (j.e1 <= d0 / 2.0 || j.e2 <= d0 / 2.0 || j.w <= tw + d0) return std::nullopt;
    const bool onColumn = j.column && !j.girder.on;
    const auto col = onColumn ? rolledDimensions(j.columnKind, j.columnSize) : std::nullopt;
    if (onColumn && (!col || !isIorH(j.columnKind) || columnSteel == nullptr)) return std::nullopt;
    const double edge = onColumn ? (col->b - j.w) / 2.0 : 1e9;
    if (edge <= d0 / 2.0) return std::nullopt;
    HeaderPlateCheck c;
    c.height = hp;
    c.width = j.w + 2.0 * j.e2;
    NotchSection rest;
    if (j.girder.on) {
        c.girder = atGirder(j.girder, *dims, *beamSteel, j.tp, n, j.p1, j.e1, 40.0, d0, j.w - d0, (n - 1) * j.p1, c.width, true, false, rest);
        if (!c.girder) return std::nullopt;
        loadGirder(*c.girder, j.girder, j.shear, j.axial);
    }
    const double fyp = yieldOf(*plateSteel, j.tp), fup = plateSteel->fu, fyb = yieldOf(*beamSteel, dims->tf);
    const bool lowDuctility = cls->name == "4.8" || cls->name == "5.8" || cls->name == "6.8" || cls->name == "10.9";
    c.FvRd = (lowDuctility ? 0.5 : 0.6) * fub * size->As / kGammaM2 / 1000.0;  // the thread in the plane
    c.supportBolts = 0.8 * 2.0 * n * c.FvRd;
    // Bearing, the load straight down: the edge across is the plate's own, or half the lines' distance (k1 with p2).
    const BoltLine line{n, j.p1, d, d0, fub, 0.0};
    const double farAway = 30.0 * d0, inner = j.w / 2.0;  // 1.4 p2 = 2.8 (p2 / 2)
    c.plateBearing = 2.0 * n * boltBearing(line, j.tp, fup, j.e1, std::min(j.e2, inner), j.e1).down;
    if (onColumn) c.columnBearing = 2.0 * n * boltBearing(line, col->tf, columnSteel->fu, farAway, std::min(edge, inner), farAway).down;
    if (c.girder) c.girder->webBearing = 2.0 * n * boltBearing(line, rolledDimensions(j.girder.kind, j.girder.size)->tw, findSteelGrade(j.girder.grade)->fu, farAway, inner, farAway).down;
    // The plate on each side of the web with half the shear: gross with 1.27 for the moment and net,
    // the block torn out to the side edge, bending across its height when it is low (SCI P358 1.36 w).
    const double root3 = std::sqrt(3.0);
    c.plateShear = 2.0 * std::min(hp * j.tp / 1.27 * fyp / (root3 * kGammaM0), (hp - n * d0) * j.tp * fup / (root3 * kGammaM2)) / 1000.0;
    const double Ant = j.tp * (j.e2 - d0 / 2.0), Anv = j.tp * (hp - j.e1 - (n - 0.5) * d0);
    c.blockTearing = 2.0 * (0.5 * fup * Ant / kGammaM2 + fyp * Anv / (root3 * kGammaM0)) / 1000.0;
    if (hp < 1.36 * j.w) c.plateBending = 2.0 * j.tp * hp * hp / 6.0 * fyp / kGammaM0 / (j.w / 2.0) / 1000.0;
    // The beam's web where the plate holds it, and its two welds.
    c.webShear = 0.9 * hp * tw * fyb / (root3 * kGammaM0) / 1000.0;
    if (c.girder && c.girder->notchShear > 0.0) c.webShear = std::min(c.webShear, c.girder->notchShear);
    const bool byBeam = beamSteel->fu < fup;  // the weaker part's (4.5.3.2(5))
    const double fvwd = std::min(fup, beamSteel->fu) / root3 / (betaW(byBeam ? j.beamGrade : j.plateGrade) * kGammaM2);
    c.welds = 2.0 * hp * j.a * fvwd / 1000.0;
    std::vector<std::pair<double, std::string>> all = {
        {c.supportBolts, "the support's bolts in shear"}, {c.plateBearing, "bearing on the plate"},
        {onColumn ? c.columnBearing : 1e18, "bearing on the column's flange"}, {c.plateShear, "the plate in shear"},
        {c.blockTearing, "block tearing of the plate"}, {c.plateBending > 0.0 ? c.plateBending : 1e18, "the plate in bending"},
        {c.webShear, "the web in shear"}, {c.welds, "the welds"}};
    if (c.girder) {
        for (const auto& [value, name] : {std::pair<double, const char*>{c.girder->notchBending, nameOn(*c.girder, OnWeb::Cut)},
                                          {c.girder->both ? 0.0 : c.girder->webShear, nameOn(*c.girder, OnWeb::Shear)},
                                          {c.girder->both ? 0.0 : c.girder->webBearing, nameOn(*c.girder, OnWeb::Bearing)}})
            if (value > 0.0) all.push_back({value, name});
    }
    c.VRd = 1e18;
    for (const auto& [value, name] : all)
        if (value < c.VRd) { c.VRd = value; c.governs = name; }
    if (const std::string clash = headerPlateClash(j); !clash.empty()) c.notes.push_back(clash);
    if (c.girder) {
        webNotes(c.notes, *c.girder);
    }
    if (hp < 0.6 * dims->h) c.notes.push_back("the plate is under 0.6 h of the beam: the beam may twist at its end");
    if (j.e1 < 1.2 * d0 || j.e2 < 1.2 * d0 || edge < 1.2 * d0) c.notes.push_back("an edge under 1.2 d0 (Table 3.3)");
    if (n > 1 && j.p1 < 2.2 * d0) c.notes.push_back("p1 under 2.2 d0 (Table 3.3)");
    if (onColumn && c.width > col->b + 1.0) c.notes.push_back("the plate stands past the column flange's edges");
    // It counts as a pin while the plate or the column's flange yields before the bolts break.
    const auto soft = [&](double t, double fy) { return t <= d / 2.8 * std::sqrt(fub / fy); };
    if (!soft(j.tp, fyp) && !(onColumn && soft(col->tf, yieldOf(*columnSteel, col->tf))))
        c.notes.push_back("the plate is thick for its bolts: the joint is stiffer than a pin, a thinner plate or larger bolts let it turn");
    if (j.a < tw * fyb * betaW(j.beamGrade) * kGammaM2 / (std::sqrt(2.0) * beamSteel->fu) - 0.05)
        c.notes.push_back("the welds are weaker than the beam's web: they could break before the plate bends");
    if (!onColumn && !c.girder) c.notes.push_back("the support itself is not in this check");
    // A force along the beam. Pulled, the plate and the column's flange are T-stubs over the rows.
    const double V = std::fabs(j.shear), N = j.axial, least = std::min(j.e2, edge), nothing = 1e-9;
    const PulledRows rows{n, j.p1, fub, size};
    double leff = 0.0, flange = 0.0;
    const double plate = std::max(rows.stub((j.w - tw) / 2.0 - 0.8 * std::sqrt(2.0) * j.a, j.e2, least, j.e1, j.tp, fyp, fup, leff), nothing);
    const double webAlong = hp * tw * fyb / kGammaM0 / 1000.0;
    c.along.rows = {{"the plate pulled off the support", plate, 0.0, "6.2.4"},
                    {"the beam's web at the plate", webAlong, webAlong, "6.2.6.8"},
                    {"the welds", c.welds, c.welds, "4.5.3"}};
    if (onColumn) {
        const double fyc = yieldOf(*columnSteel, col->tf), Avc = toolboxSection(j.columnKind, j.columnSize)->Avz;
        flange = std::max(rows.stub((j.w - col->tw) / 2.0 - 0.8 * col->r, edge, least, 1e9, col->tf, fyc, columnSteel->fu, leff), nothing);
        c.along.rows.push_back({"the column's flange in bending", flange, 0.0, "6.2.6.4"});
        c.along.rows.push_back({"the column's web behind the joint", webBehind(*col, Avc, fyc, leff, false),
                                webBehind(*col, Avc, fyc, hp + 5.0 * (col->tf + col->r), true), "6.2.6.2, 6.2.6.3"});
    }
    if (V > 0.0 && N != 0.0) {
        c.along.together = {{"the beam's web at the plate", std::hypot(V / c.webShear, N / webAlong), "EN 1993-1-1 6.2.1"},
                            {"the welds", std::hypot(V, N) / c.welds, "4.5.3.3"}};
        if (N > 0.0) {
            // The bolts reach Ft,Rd, the prying in it, where the weaker T-stub reaches its own.
            c.along.together.push_back({"the support's bolts, shear and pull", V / (2.0 * n * c.FvRd) + N / (1.4 * (onColumn ? std::min(plate, flange) : plate)), "Tab. 3.4"});
            c.along.together.push_back({"the plate pulled off the support", N / plate + std::pow(V / c.plateShear, 2.0), "6.2.4"});
        }
    }
    if (c.girder) notchAlong(c.notes, c.along, *c.girder, rest, fyb, c.girder->first + (n - 1) * j.p1 / 2.0, V, N);
    sumUp(c.along, V, N, c.VRd, c.governs, c.use, c.decides);
    if (c.girder) onGirdersWeb(*c.girder, c.use, c.decides);
    if (c.girder) notchLimits(*c.girder, c.use, c.decides);
    mustFit(headerPlateClash(j), c.use, c.decides);
    if (c.girder) mustFit(c.girder->clash, c.use, c.decides);
    return c;
}

}  // namespace

std::optional<HeaderPlateCheck> checkHeaderPlate(const HeaderPlateJoint& j) {
    auto c = headerPlateOf(j);
    if (c && c->girder && j.girder.both) c->notes.push_back(sharedBolts(*c->girder));
    withOpposite(j, c, headerPlateOf);
    return c;
}

namespace {

bool isTube(ToolboxKind kind) {
    return kind == ToolboxKind::SquareTube || kind == ToolboxKind::RectTube || kind == ToolboxKind::HotSquareTube ||
           kind == ToolboxKind::HotRectTube || kind == ToolboxKind::RoundTube;
}

// A tube's height, width (its diameter twice) and wall from the name of its size.
bool tubeOf(ToolboxKind kind, const std::string& size, double& h, double& b, double& t) {
    const auto sizes = toolboxSizes(kind);
    if (std::find(sizes.begin(), sizes.end(), size) == sizes.end()) return false;
    if (kind == ToolboxKind::RoundTube) {
        if (std::sscanf(size.c_str(), "%lf x %lf", &h, &t) != 2) return false;
        b = h;
        return true;
    }
    return std::sscanf(size.c_str(), "%lf x %lf x %lf", &h, &b, &t) == 3;
}

// How far one goes from 'from' along 'way' inside a convex outline.
double within(const std::vector<Point2>& outline, Point2 from, Point2 way) {
    double far = 1e9;
    for (std::size_t i = 0; i < outline.size(); ++i) {
        const Point2 a = outline[i], b = outline[(i + 1) % outline.size()];
        const double ex = b.x - a.x, ey = b.y - a.y, det = way.x * ey - way.y * ex;
        if (std::fabs(det) < 1e-9) continue;
        const double s = ((a.x - from.x) * ey - (a.y - from.y) * ex) / det;
        const double u = ((a.x - from.x) * way.y - (a.y - from.y) * way.x) / det;
        if (s >= -1e-9 && u >= -1e-9 && u <= 1.0 + 1e-9) far = std::min(far, std::max(s, 0.0));
    }
    return far < 1e9 ? far : 0.0;
}

}  // namespace

BraceJoint braceInBay(const BraceJoint& joint) {
    BraceJoint out = joint;
    if (!joint.cross && joint.support != BraceSupport::Corner) {
        out.finPlate.reset();
        out.cleats.reset();
        out.headerPlate.reset();
    }
    if (out.finPlate) {
        out.finPlate->beamKind = joint.beamKind;
        out.finPlate->beamSize = joint.beamSize;
        out.finPlate->beamGrade = joint.beamGrade;
        out.finPlate->e2b = out.finPlate->z - joint.gap;
        out.finPlate->column = true;
        out.finPlate->girder.on = false;
        out.finPlate->columnKind = joint.columnKind;
        out.finPlate->columnSize = joint.columnSize;
        out.finPlate->columnGrade = joint.columnGrade;
        out.cleats.reset();
        out.headerPlate.reset();
    }
    if (out.cleats) {
        CleatJoint& c = *out.cleats;
        c.beamKind = joint.beamKind;
        c.beamSize = joint.beamSize;
        c.beamGrade = joint.beamGrade;
        c.gap = joint.gap;
        c.column = true;
        c.girder.on = false;
        c.columnKind = joint.columnKind;
        c.columnSize = joint.columnSize;
        c.columnGrade = joint.columnGrade;
        out.headerPlate.reset();
    }
    if (out.headerPlate) {
        HeaderPlateJoint& p = *out.headerPlate;
        p.beamKind = joint.beamKind;
        p.beamSize = joint.beamSize;
        p.beamGrade = joint.beamGrade;
        p.column = true;
        p.girder.on = false;
        p.columnKind = joint.columnKind;
        p.columnSize = joint.columnSize;
        p.columnGrade = joint.columnGrade;
        out.gap = p.tp;  // the beam ends on its plate
    }
    if (!joint.cross) return out;
    out.support = BraceSupport::Corner;
    out.angle = std::atan2(joint.storey, joint.bay) * 180.0 / kPi;
    out.length = std::hypot(joint.storey, joint.bay);
    return out;
}

std::optional<BraceGeometry> braceGeometry(const BraceJoint& given) {
    const BraceJoint j = braceInBay(given);
    if (j.cross && (j.two || j.bay <= 0.0 || j.storey <= 0.0)) return std::nullopt;
    const BoltSize* size = findBoltSize(j.size);
    if (size == nullptr || j.rows < 1 || j.columns < 1 || j.columns > 2 || j.e1 <= 0.0 || j.tg <= 0.0 || j.clear < 0.0) return std::nullopt;
    if ((j.rows > 1 && j.p1 <= size->d0) || (j.columns > 1 && j.p2 <= size->d0) || j.e1 <= size->d0 / 2.0 || j.e2 <= size->d0 / 2.0) return std::nullopt;
    const bool corner = j.support == BraceSupport::Corner;
    if (j.angle > 75.0 || j.angle < (corner ? 15.0 : 0.0)) return std::nullopt;
    BraceGeometry out;
    out.tube = isTube(j.braceKind);
    double up = 0.0, down = 0.0;  // the brace's sides off the system line
    if (out.tube) {
        double b = 0.0, t = 0.0;
        if (!tubeOf(j.braceKind, j.braceSize, out.depth, b, t) || j.tt <= 0.0 || j.at <= 0.0) return std::nullopt;
        const double least = out.depth + 2.0 * (j.at * std::sqrt(2.0) + 4.0);
        const double held = (j.columns - 1) * j.p2 + 2.0 * std::ceil(1.5 * size->d0 / 5.0) * 5.0;
        out.tongueWidth = j.bt > 0.0 ? j.bt : std::ceil(std::max(least, held) / 5.0) * 5.0;
        if ((out.tongueWidth - (j.columns - 1) * j.p2) / 2.0 <= size->d0 / 2.0) return std::nullopt;
        up = down = out.tongueWidth / 2.0;
    } else {
        const auto angle = rolledDimensions(j.braceKind, j.braceSize);
        if ((j.braceKind != ToolboxKind::EqualAngle && j.braceKind != ToolboxKind::UnequalAngle) || !angle || j.columns != 1) return std::nullopt;
        out.leg = j.longOnGusset ? angle->h : angle->b;
        out.g = j.g > 0.0 ? j.g : std::round(0.56 * out.leg / 5.0) * 5.0;
        if (out.g < angle->tw + size->d0 / 2.0 || out.leg - out.g <= size->d0 / 2.0) return std::nullopt;
        up = out.g;
        down = out.leg - out.g;
        if (j.cross) up = down = std::max(up, down);  // its other end stands the other way up
    }
    const double turn = j.angle * kPi / 180.0, cosA = std::cos(turn), sinA = std::sin(turn);
    const auto place = [&](double along, double aside) { return Point2{along * cosA - aside * sinA, along * sinA + aside * cosA}; };
    // The brace's end clear of the column's face and, in a corner, of the beam.
    double end = std::max((j.clear + up * sinA) / cosA, (j.clear - down * sinA) / cosA);
    if (corner) end = std::max({end, (j.clear + down * cosA) / sinA, (j.clear - up * cosA) / sinA});
    out.first = std::ceil((end + j.e1) / 5.0) * 5.0;
    out.end = out.first - j.e1;
    out.last = out.first + (j.rows - 1) * j.p1;
    out.gussetEnd = out.last + j.e1;
    out.gussetWidth = (j.columns - 1) * j.p2 + 2.0 * j.e2;
    const double half = out.gussetWidth / 2.0;
    const Point2 upper = place(out.gussetEnd, half), lower = place(out.gussetEnd, -half);
    if (corner) {
        out.onColumn = upper.y;
        out.onBeam = lower.x;
        out.snipe = std::max(20.0, j.gap + 5.0);
        if (lower.y <= 0.0 || upper.x <= 0.0 || out.onColumn <= 2.0 * out.snipe || out.onBeam <= 2.0 * out.snipe) return std::nullopt;
        out.gusset = {{out.snipe, 0.0}, {out.onBeam, 0.0}, lower, upper, {0.0, out.onColumn}, {0.0, out.snipe}};
    } else {
        // Wide enough for the strip of the outer end to run in, and a little wider.
        const double least = 2.0 * half / cosA;
        out.onColumn = j.hg > 0.0 ? j.hg : std::ceil((least + 0.5 * out.gussetEnd) / 10.0) * 10.0;
        if (out.onColumn < least - 1e-6) return std::nullopt;
        out.gusset = {{0.0, -out.onColumn / 2.0}, lower, upper, {0.0, out.onColumn / 2.0}};
    }
    if (out.tube) {
        out.tubeEnd = out.gussetEnd + 10.0;
        double h = 0.0, b = 0.0, t = 0.0;
        tubeOf(j.braceKind, j.braceSize, h, b, t);
        out.slot = j.slot;
        if (out.slot <= 0.0) {
            // The four welds as strong as the tube, and no shorter than it is high.
            const SteelGrade* tube = findSteelGrade(j.braceGrade);
            const SteelGrade* plate = findSteelGrade(j.gussetGrade);
            const auto section = toolboxSection(j.braceKind, j.braceSize);
            if (tube == nullptr || plate == nullptr || !section) return std::nullopt;
            const SteelGrade* weaker = plate->fu < tube->fu ? plate : tube;
            const double fvwd = weaker->fu / std::sqrt(3.0) / (betaW(weaker == plate ? j.gussetGrade : j.braceGrade) * kGammaM2);
            const double needed = section->area * yieldOf(*tube, t) / (4.0 * j.at * fvwd) + 2.0 * j.at;
            out.slot = std::ceil(std::max(needed, h) / 10.0) * 10.0;
        }
    }
    if (j.cross) {
        const double sin2 = std::sin(2.0 * turn), cos2 = std::fabs(std::cos(2.0 * turn));  // of the angle between the two
        out.diagonal = j.length;
        if (out.tube) {
            out.centreFirst = std::ceil(((out.depth / 2.0 + j.clear + out.tongueWidth / 2.0 * cos2) / sin2 + j.e1) / 5.0) * 5.0;
            out.centreEnd = out.centreFirst - j.e1;
            out.centreHalf = out.centreFirst + (j.rows - 1) * j.p1 + j.e1;
            out.centreSlot = out.gussetWidth / sin2;
            if (j.length / 2.0 - out.centreHalf - 10.0 - out.tubeEnd < 2.0 * out.slot + 50.0) return std::nullopt;
        } else {
            out.centreHalf = j.e1;
            if (j.length / 2.0 < out.gussetEnd + 2.0 * j.e1) return std::nullopt;
        }
    }
    // The width at the row nearest the support, 30 degrees either side of the group (one row: off
    // its hole, over the end distance), as far as the gusset reaches.
    const double tan30 = std::tan(kPi / 6.0);
    const double spread = (j.columns - 1) * j.p2 / 2.0 + (j.rows > 1 ? (j.rows - 1) * j.p1 * tan30 : j.e1 * tan30 + size->d0 / 2.0);
    const Point2 middle = place(out.first, 0.0), aside{-sinA, cosA};
    const double above = std::min(spread, within(out.gusset, middle, aside));
    const double below = std::min(spread, within(out.gusset, middle, {-aside.x, -aside.y}));
    out.whitmore = above + below;
    // Back along the brace to the welds, in the middle and at the two ends of that width.
    const auto run = [&](double off) {
        const Point2 from = place(out.first, off);
        double length = from.x / cosA;
        if (corner) length = std::min(length, from.y / sinA);
        return std::max(length, 0.0);
    };
    out.strut = (run(0.0) + run(above) + run(-below)) / 3.0;
    return out;
}

namespace {

// The brace between its nodes, pushed: its buckling lengths in the plane of the joint and out of it.
void braceMember(const BraceJoint& j, const SectionValues& section, double off, double lengthIn, double length, BraceCheck& c) {
    if (c.at.tube) {
        // N with its moment, uniform along the tube, across the plane of the joint: 6.61 and 6.62.
        const auto uses = [&](double N) {
            return checkMember(j.braceKind, j.braceSize, j.braceGrade, {.N = N, .Mz = N * off / 1000.0, .LcrY = lengthIn, .LcrZ = length});
        };
        double lo = 0.0, hi = section.area * findSteelGrade(j.braceGrade)->fy40 / 1000.0;
        for (int i = 0; i < 50; ++i) {
            const double N = (lo + hi) / 2.0;
            (uses(N)->worst <= 1.0 ? lo : hi) = N;
        }
        const auto last = uses(std::max(lo, 1e-6));
        c.member = lo;
        c.memberSlenderness = std::max(last->lambdaY, last->lambdaZ);
        c.memberChi = std::min(last->chiY, last->chiZ);
        c.memberClause = "EN 1993-1-1 6.3.3";
        c.notes.push_back("the brace's buckling takes half of the lap's eccentricity along its whole length");
        for (const std::string& note : last->notes) c.notes.push_back(note);
        return;
    }
    const auto angle = rolledDimensions(j.braceKind, j.braceSize);
    const auto plain = checkMember(j.braceKind, j.braceSize, j.braceGrade, {.N = 1.0});
    const double fy = plain->fy, full = plain->Aeff / section.area, lambda1 = kPi * std::sqrt(kE / fy);
    const auto slender = [&](double radius, double over) { return over / radius / lambda1 * std::sqrt(full); };
    const auto chiOf = [](double lambda) {
        if (lambda <= 0.2) return 1.0;
        const double phi = 0.5 * (1.0 + 0.34 * (lambda - 0.2) + lambda * lambda);  // curve b
        return std::min(1.0, 1.0 / (phi + std::sqrt(phi * phi - lambda * lambda)));
    };
    // The section as the gusset sees it: along the leg on it, and off its face.
    const bool longLeg = c.at.leg >= std::max(angle->h, angle->b) - 1e-9;
    const double Ialong = longLeg ? section.Iy : section.Iz, Iout = longLeg ? section.Iz : section.Iy;
    const double far = std::max(section.cy, section.cz), near = std::min(section.cy, section.cz);
    const double along = longLeg ? far : near, out = longLeg ? near : far;  // the centroid from the heel
    const double other = longLeg ? angle->b : angle->h, t = angle->tw;
    // N / (χ Aeff fy) + the bending of a push off the centroid ('unit' N/mm² for each N), amplified.
    const auto pushed = [&](double lambda, double area, double Ncr, double unit) {
        const double chi = chiOf(lambda), Nb = chi * area * full * fy / kGammaM1;
        c.memberSlenderness = lambda;
        c.memberChi = chi;
        double lo = 0.0, hi = unit > 0.0 ? std::min(Nb, 0.999 * Ncr) : Nb;
        if (unit <= 0.0) return Nb / 1000.0;
        for (int i = 0; i < 60; ++i) {
            const double N = (lo + hi) / 2.0;
            (N / Nb + N * unit / (1.0 - N / Ncr) / (fy / kGammaM0) <= 1.0 ? lo : hi) = N;
        }
        return lo / 1000.0;
    };
    const double aside = c.at.g - along;  // the bolts off the centroid, in the plane of the joint
    const double held = 15.0 * section.iv;
    if (j.two && j.length / (j.packs + 1) <= held) {
        // One member of the two, the gusset's thickness between them.
        const double area = 2.0 * section.area, across = 2.0 * (Iout + section.area * std::pow(out + j.tg / 2.0, 2.0)), inPlane = 2.0 * Ialong;
        const double least = std::min(across, inPlane), radius = std::sqrt(least / area);
        const double unit = j.rows > 1 ? 0.0 : std::fabs(aside) * std::max(along, c.at.leg - along) / inPlane;
        c.member = pushed(slender(radius, length), area, kPi * kPi * kE * least / (length * length), unit);
        c.memberClause = "EN 1993-1-1 6.4.4";
        c.notes.push_back("the packs are near enough: the two angles act as one member (6.4.4)");
        return;
    }
    const double pieces = j.two ? 2.0 : 1.0;
    if (j.two) c.notes.push_back("the packs are farther apart than 15 iv = " + fixed(held, 0) + " mm: the two angles buckle one by one (6.4.4)");
    const double lv = slender(section.iv, length), la = slender(std::sqrt(Ialong / section.area), lengthIn), lo = slender(std::sqrt(Iout / section.area), length);
    if (j.rows > 1) {
        const double worst = std::max({0.35 + 0.7 * lv, 0.5 + 0.7 * la, 0.5 + 0.7 * lo});
        c.member = pieces * pushed(worst, section.area, 0.0, 0.0);
        c.memberClause = "EN 1993-1-1 BB.1.2";
        c.notes.push_back("the brace's buckling by Annex BB.1.2: the frame has to hold its ends from turning");
        return;
    }
    // One bolt: the push in the gusset's middle, the angle bent about both axes.
    const double ex = -(out + j.tg / 2.0), ey = aside, product = -std::fabs(section.Iyz), D = Ialong * Iout - product * product;
    double unit = 0.0;
    for (const auto& [x, y] : std::vector<std::pair<double, double>>{{0.0, 0.0}, {0.0, c.at.leg}, {t, c.at.leg}, {other, 0.0}, {other, t}})
        unit = std::max(unit, std::fabs((ex * Ialong - ey * product) * (x - out) + (ey * Iout - ex * product) * (y - along)) / D);
    c.member = pieces * pushed(std::max({lv, la, lo}), section.area, kPi * kPi * kE * section.Iv / (length * length), unit);
    c.memberClause = "EN 1993-1-1 6.2.9, BB.1.2(2)";
    c.notes.push_back("one bolt does not hold the angle's end: its eccentricity is taken into the buckling (BB.1.2(2))");
}

// The braces of a cross hold each other: out of the plane DIN 18800-2 Table 15, in it the crossing.
void crossMember(const BraceJoint& j, const SectionValues& section, double off, BraceCheck& c) {
    const double L = j.length * j.lengthFactor;
    // What the other pulls (or pushes, negative) for each kN this one is pushed with.
    const double share = std::fabs(j.force) > 1e-9 ? j.otherForce / std::fabs(j.force) : 0.0;
    const double held = std::max(1.0 - (share > 0.0 ? 0.75 : 0.82) * share, 0.0);
    // Both run through: the other's stiffness helps too. The other interrupted: only its pull does.
    c.lengthIn = 0.5 * L;
    c.lengthOut = std::max(L * std::sqrt(c.at.tube ? held : held / 2.0), 0.5 * L);
    BraceCheck half = c;
    braceMember(j, section, off, c.lengthIn, c.lengthOut, c);
    c.notes.push_back("the buckling length out of the bay's plane by DIN 18800-2 Table 15: EN 1993-1-1 gives none for a cross");
    if (!c.at.tube) return;
    // The interrupted one pushed: held at the crossing if the other is stiff enough or pulls enough.
    braceMember(j, section, off, c.lengthIn, 0.5 * L, half);
    const double needs = 3.0 * L * L * (1.0 - share) / (4.0 * kPi * kPi * kE * section.Iz);
    if (share < 1.0) half.member = std::min(half.member, 1.0 / needs / 1000.0);
    if (half.member < c.member) {
        c.member = half.member;
        c.memberSlenderness = half.memberSlenderness;
        c.memberChi = half.memberChi;
        c.lengthOut = 0.5 * L;
        c.notes.push_back("the interrupted brace governs: the other has to hold it at the crossing");
    }
}

}  // namespace

std::optional<BraceCheck> checkBrace(const BraceJoint& givenJoint) {
    const BraceJoint j = braceInBay(givenJoint);
    const auto geometry = braceGeometry(j);
    const BoltSize* size = findBoltSize(j.size);
    const BoltClass* cls = findBoltClass(j.boltClass);
    const SteelGrade* braceSteel = findSteelGrade(j.braceGrade);
    const SteelGrade* plateSteel = findSteelGrade(j.gussetGrade);
    const auto section = toolboxSection(j.braceKind, j.braceSize);
    if (!geometry || size == nullptr || cls == nullptr || braceSteel == nullptr || plateSteel == nullptr || !section || j.a <= 0.0) return std::nullopt;
    if (j.length < 0.0 || j.lengthFactor <= 0.0 || j.packs < 0) return std::nullopt;
    BraceCheck c;
    c.at = *geometry;
    const BraceGeometry& at = c.at;
    const bool tube = at.tube, corner = j.support == BraceSupport::Corner, both = !tube && j.two;
    const double d0 = size->d0, n = j.rows * j.columns;
    const double fyg = yieldOf(*plateSteel, j.tg), fug = plateSteel->fu;
    double t = 0.0, h = 0.0, b = 0.0;
    if (tube) tubeOf(j.braceKind, j.braceSize, h, b, t);
    else t = rolledDimensions(j.braceKind, j.braceSize)->tw;
    const double fyb = yieldOf(*braceSteel, t), fub = braceSteel->fu;
    const double pieces = both ? 2.0 : 1.0;
    // The bolts and the bearing of the two sides (3.7).
    BoltedJoint group;
    group.size = j.size;
    group.boltClass = j.boltClass;
    group.rows = j.rows;
    group.columns = j.columns;
    group.shearPlanes = both ? 2 : 1;
    group.e1 = j.e1;
    group.p1 = j.p1;
    group.p2 = j.p2;
    const auto bears = [&](double thick, const std::string& grade, double edge) {
        group.t = thick;
        group.grade = grade;
        group.e2 = edge;
        const auto checked = checkBolts(group);
        c.FvRd = checked->FvRd;
        double carried = checked->groupShear;
        // 3.6.1(10): a single lap with one row of bolts.
        if (!both && j.rows == 1) carried = std::min(carried, n * 1.5 * findSteelGrade(grade)->fu * size->d * thick / kGammaM2 / 1000.0);
        for (const std::string& note : checked->notes)
            if (std::find(c.notes.begin(), c.notes.end(), note) == c.notes.end()) c.notes.push_back(note);
        return carried;
    };
    const double braceEdge = tube ? (at.tongueWidth - (j.columns - 1) * j.p2) / 2.0 : at.leg - at.g;
    c.gussetBearing = bears(j.tg, j.gussetGrade, j.e2);
    c.braceBearing = tube ? bears(j.tt, j.gussetGrade, braceEdge) : bears(pieces * t, j.braceGrade, braceEdge);
    c.bolts = n * c.FvRd;
    if (!both && j.rows == 1) c.notes.push_back("a lap with one row of bolts: washers under both the head and the nut (3.6.1(10))");
    // Block tearing: one line towards the edge (an eccentric group, 3.10); two lines, the block
    // between them or outside them (3.9).
    const auto block = [&](double thick, double fy, double fu, double edge) {
        const double shear = thick * (j.e1 + (j.rows - 1) * j.p1 - (j.rows - 0.5) * d0) * fy / (std::sqrt(3.0) * kGammaM0);
        if (j.columns == 1) return (0.5 * fu * thick * (edge - d0 / 2.0) / kGammaM2 + shear) / 1000.0;
        return (fu * thick * std::min(j.p2 - d0, 2.0 * edge - d0) / kGammaM2 + 2.0 * shear) / 1000.0;
    };
    // The gusset where the bolts have spread their force to: gross and net.
    c.gussetSection = std::min(at.whitmore * j.tg * fyg / kGammaM0, 0.9 * (at.whitmore - j.columns * d0) * j.tg * fug / kGammaM2) / 1000.0;
    c.gussetBlock = block(j.tg, fyg, fug, j.e2);
    // Pushed: a strip as wide as that, held at one edge only it may sway (1.2 L), in a corner 0.65 L;
    // a lap's eccentricity shared by the two plates.
    const double thick = tube ? j.tt : t;
    const double off = both ? 0.0 : (j.tg + thick) / 4.0;
    c.gussetBuckling = plateStrut(at.whitmore, j.tg, fyg, (corner ? 0.65 : 1.2) * at.strut, off, &c.slenderness, &c.chi);
    // The brace.
    if (tube) {
        const double fyt = yieldOf(*plateSteel, j.tt);
        const double cut = section->area - 2.0 * (j.tt + 1.0) * t;
        // The force gathers from the whole tube to the slot over the welds' length: AISC 360 Table D3.1.
        const double middle = j.braceKind == ToolboxKind::RoundTube ? h / kPi : (b * b + 2.0 * b * h) / (4.0 * (b + h));
        c.lag = std::clamp(1.0 - middle / at.slot, 0.0, 1.0);
        c.braceGross = section->area * fyb / kGammaM0 / 1000.0;
        c.braceNet = 0.9 * cut * c.lag * fub / kGammaM2 / 1000.0;
        c.tongueSection = std::min(at.tongueWidth * j.tt * fyt / kGammaM0,
                                   0.9 * (at.tongueWidth - j.columns * d0) * j.tt * fug / kGammaM2) / 1000.0;
        c.braceBlock = block(j.tt, fyt, fug, braceEdge);
        const bool plateWeaker = fug < fub;
        const double fvwd = (plateWeaker ? fug : fub) / std::sqrt(3.0) / (betaW(plateWeaker ? j.gussetGrade : j.braceGrade) * kGammaM2);
        c.tongueWelds = 4.0 * j.at * std::max(at.slot - 2.0 * j.at, 0.0) * fvwd / 1000.0;
        c.tubeWalls = 4.0 * at.slot * t * fyb / (std::sqrt(3.0) * kGammaM0) / 1000.0;
        c.tongueBuckling = plateStrut(at.tongueWidth, j.tt, fyt, 1.2 * (at.tubeEnd - at.last), off);
        c.notes.push_back("the shear lag at the tube's slot by AISC 360 Table D3.1: EN 1993 has no rule for it");
        if (at.slot < h) c.notes.push_back("the slot's welds are shorter than the tube is high");
        if (j.at < 3.0) c.notes.push_back("a throat under 3 mm (4.5.2)");
    } else {
        // 3.10.3: an angle by one leg; by its smaller leg it counts as an equal one of that leg.
        const auto angle = rolledDimensions(j.braceKind, j.braceSize);
        double area = section->area;
        if (at.leg < std::max(angle->h, angle->b) - 1e-9) area = std::min(area, t * (2.0 * at.leg - t));
        const double net = area - d0 * t, ratio = std::clamp((j.p1 / d0 - 2.5) / 2.5, 0.0, 1.0);
        double one = 0.0;
        if (j.rows == 1) one = 2.0 * (braceEdge - 0.5 * d0) * t * fub / kGammaM2;
        else one = (j.rows == 2 ? 0.4 + 0.3 * ratio : 0.5 + 0.2 * ratio) * net * fub / kGammaM2;
        c.braceNet = pieces * one / 1000.0;
        c.braceGross = pieces * section->area * fyb / kGammaM0 / 1000.0;
        c.braceBlock = pieces * block(t, fyb, fub, braceEdge);
        if (both) c.notes.push_back("each of the two angles taken as one by itself (3.10.3), on the safe side");
    }
    // The welds and the gusset along them.
    const double turn = j.angle * kPi / 180.0, cosA = std::cos(turn), sinA = std::sin(turn);
    const auto weldOf = [&](const SteelGrade* other, const std::string& grade) {
        const bool weaker = other != nullptr && other->fu < fug;
        return (weaker ? other->fu : fug) / (betaW(weaker ? grade : j.gussetGrade) * kGammaM2);
    };
    std::optional<RolledDimensions> column;
    const SteelGrade* columnSteel = findSteelGrade(j.columnGrade);
    if (j.support != BraceSupport::Unknown) {
        column = rolledDimensions(j.columnKind, j.columnSize);
        if (!column || !isIorH(j.columnKind) || columnSteel == nullptr) return std::nullopt;
    }
    const double root3 = std::sqrt(3.0);
    if (corner) {
        const auto beam = rolledDimensions(j.beamKind, j.beamSize);
        const SteelGrade* beamSteel = findSteelGrade(j.beamGrade);
        if (!beam || !isIorH(j.beamKind) || beamSteel == nullptr) return std::nullopt;
        const double up = at.onColumn - at.snipe, level = at.onBeam - at.snipe;
        c.columnWelds = 2.0 * j.a * std::max(up - 2.0 * j.a, 0.0) * weldOf(columnSteel, j.columnGrade) / root3 / sinA / 1000.0;
        c.beamWelds = 2.0 * j.a * std::max(level - 2.0 * j.a, 0.0) * weldOf(beamSteel, j.beamGrade) / root3 / cosA / 1000.0;
        c.gussetEdge = std::min(up / sinA, level / cosA) * j.tg * fyg / (root3 * kGammaM0) / 1000.0;
        c.notes.push_back("the system line meets the corner of the column's flange and the beam: the frame carries its distance from their axes");
        if (!j.beamHeld()) {
            c.notes.push_back("the joint of the beam to the column carries the brace's force on: it is not in this check");
        } else {
            const auto fin = j.finPlate && j.finPlate->e2b > d0 / 2.0 ? checkFinPlate(*j.finPlate) : std::nullopt;
            const auto cleats = j.cleats ? checkCleats(*j.cleats) : std::nullopt;
            const auto header = j.headerPlate ? checkHeaderPlate(*j.headerPlate) : std::nullopt;
            c.beamShear = std::fabs(j.finPlate ? j.finPlate->shear : j.cleats ? j.cleats->shear : j.headerPlate->shear);
            c.beamAxial = j.finPlate ? j.finPlate->axial : j.cleats ? j.cleats->axial : j.headerPlate->axial;
            const auto take = [&](const auto& joint) {
                c.beamJoint = joint.VRd;
                c.beamJointAlong = c.beamAxial < 0.0 ? joint.along.push : joint.along.pull;
                c.beamJointUse = joint.use;
                c.governsBeam = joint.decides;
            };
            if (fin) take(*fin);
            if (cleats) take(*cleats);
            if (header) take(*header);
            c.notes.push_back(c.beamJoint > 0.0 ? "the gusset's welds hand the brace's level part to the beam: the beam's joint has only the forces given with it, so give it what the frame leads through"
                                                : "the beam's joint to the column does not fit the beam or the column");
        }
    } else {
        // 4.5.3.2: across the welds the level part, along them the upright one.
        const double area = 2.0 * j.a * std::max(at.onColumn - 2.0 * j.a, 0.0);
        const double sigma = cosA / std::sqrt(2.0), along = sinA;  // over the throats' area, for a unit force
        const double limit = weldOf(columnSteel != nullptr && j.support == BraceSupport::Column ? columnSteel : nullptr, j.columnGrade);
        c.columnWelds = area * limit / std::sqrt(4.0 * sigma * sigma + 3.0 * along * along) / 1000.0;
        if (sigma > 1e-9) c.columnWelds = std::min(c.columnWelds, area * 0.9 * fug / kGammaM2 / sigma / 1000.0);
        c.gussetEdge = at.onColumn * j.tg * fyg / kGammaM0 / std::sqrt(cosA * cosA + 3.0 * sinA * sinA) / 1000.0;
        if (column) {
            // 6.2.6.2 and 6.2.6.3 with the gusset's edge for the beam's flange.
            const auto sectionOf = toolboxSection(j.columnKind, j.columnSize);
            const double fyc = yieldOf(*columnSteel, column->tf);
            const double beff = at.onColumn + 2.0 * std::sqrt(2.0) * j.a + 5.0 * (column->tf + column->r);
            c.columnWeb = webBehind(*column, sectionOf->Avz, fyc, beff, j.force < 0.0) / cosA;
            c.notes.push_back("the system line meets the column's face: the column carries its distance from the axis");
        } else {
            c.notes.push_back("the support itself is not in this check");
        }
    }
    if (j.cross) {
        crossMember(j, *section, off, c);
        const double gone = tube ? 2.0 * (j.tg + 1.0) * t : d0 * t;
        c.crossing = 0.9 * (section->area - gone) * fub / kGammaM2 / 1000.0;
        if (tube) {
            c.crossingPushed = (section->area - gone) * fyb / kGammaM0 / 1000.0;
            // The plate through it, as the gusset: its width where the bolts have spread the force.
            const double spread = std::min(at.gussetWidth, (j.columns - 1) * j.p2 + 2.0 * std::tan(kPi / 6.0) *
                                                               (j.rows > 1 ? (j.rows - 1) * j.p1 : j.e1) + (j.rows > 1 ? 0.0 : d0));
            c.centrePlate = std::min(spread * j.tg * fyg / kGammaM0, 0.9 * (spread - j.columns * d0) * j.tg * fug / kGammaM2) / 1000.0;
            c.centreBuckling = plateStrut(spread, j.tg, fyg, 1.2 * (at.centreFirst - at.depth / 2.0 / std::sin(2.0 * j.angle * kPi / 180.0)), off);
        } else {
            c.notes.push_back("the bolt at the crossing holds the two braces together: it carries none of their force");
        }
    } else if (j.length > 0.0) {
        braceMember(j, *section, off, j.length * j.lengthFactor, j.length * j.lengthFactor, c);
    }
    const double inf = 1e18;
    const auto given = [&](double value) { return value > 0.0 ? value : inf; };
    const std::vector<std::pair<double, std::string>> always = {
        {c.bolts, "bolts in shear"}, {c.gussetBearing, "bearing on the gusset"},
        {c.braceBearing, tube ? "bearing on the tongue plate" : "bearing on the angle"},
        {tube ? c.tongueWelds : inf, "the welds of the tongue plate"}, {tube ? c.tubeWalls : inf, "the tube's walls along the welds"},
        {c.columnWelds, corner ? "the gusset's welds to the column" : "the gusset's welds"},
        {corner ? c.beamWelds : inf, "the gusset's welds to the beam"}, {c.gussetEdge, "the gusset along its welds"},
        {given(c.columnWeb), "the column's web behind the gusset"}, {c.braceGross, "the brace, gross"}};
    const auto least = [](const std::vector<std::pair<double, std::string>>& all, double& value, std::string& name) {
        value = 1e18;
        for (const auto& [each, what] : all)
            if (each < value) { value = each; name = what; }
        value = std::max(value, 0.0);
    };
    auto pulled = always, pushed = always;
    pulled.insert(pulled.end(), {{c.braceNet, tube ? "the tube at its slot" : "the angle, net"},
                                 {c.braceBlock, tube ? "block tearing of the tongue plate" : "block tearing of the angle"},
                                 {tube ? c.tongueSection : inf, "the tongue plate, gross and net"},
                                 {c.gussetSection, "the gusset, gross and net"}, {c.gussetBlock, "block tearing of the gusset"},
                                 {given(c.crossing), "the brace at the crossing"}, {given(c.centrePlate), "the centre plate, gross and net"}});
    pushed.insert(pushed.end(), {{c.gussetBuckling, "the gusset in buckling"}, {tube ? c.tongueBuckling : inf, "the tongue plate in buckling"},
                                 {given(c.member), "the brace in buckling"}, {given(c.crossingPushed), "the brace at the crossing"},
                                 {given(c.centreBuckling), "the centre plate in buckling"}});
    least(pulled, c.tension, c.governsTension);
    least(pushed, c.compression, c.governsCompression);
    const double resistance = j.force < 0.0 ? c.compression : c.tension;
    c.use = resistance > 0.0 ? std::fabs(j.force) / resistance : 99.0;
    if (j.beamHeld()) c.use = std::max(c.use, c.beamJointUse);
    if (const std::string clash = braceClash(j); !clash.empty()) c.notes.push_back(clash);
    if (j.force < 0.0 && j.length <= 0.0) c.notes.push_back("the brace's own buckling is not in this check");
    if (!both) c.notes.push_back("a lap: its bending is taken into the buckling, in tension it is left out");
    if (j.a < 3.0) c.notes.push_back("a throat under 3 mm (4.5.2)");
    return c;
}

std::optional<BeamSpliceCheck> checkBeamSplice(const BeamSplice& j) {
    const BoltSize* size = findBoltSize(j.size);
    const BoltClass* cls = findBoltClass(j.boltClass);
    const SteelGrade* plateSteel = findSteelGrade(j.plateGrade);
    const SteelGrade* beamSteel = findSteelGrade(j.beamGrade);
    if (size == nullptr || cls == nullptr || plateSteel == nullptr || beamSteel == nullptr || !isIorH(j.beamKind)) return std::nullopt;
    const auto dims = rolledDimensions(j.beamKind, j.beamSize);
    const auto section = toolboxSection(j.beamKind, j.beamSize);
    if (!dims || !section || j.flangeRows < 1 || j.webRows < 1 || j.webColumns < 1 || j.tfo <= 0.0 || j.twp <= 0.0) return std::nullopt;
    BeamSpliceCheck c;
    const double h = dims->h, b = dims->b, tw = dims->tw, tf = dims->tf, r = dims->r;
    const double d0 = size->d0;
    const double fyb = yieldOf(*beamSteel, tf), fub = beamSteel->fu;
    // The moment shared as the second moments: the web's tw (h − 2tf)³/12 of Iy; the axial force as
    // the areas (the flanges b tf each).
    const double hw = h - 2.0 * tf;
    const double Iw = tw * hw * hw * hw / 12.0;
    const double share = std::clamp(Iw / section->Iy, 0.0, 1.0);
    c.Mw = j.moment * share;
    c.Mf = j.moment - c.Mw;
    const double Af = b * tf, A = section->area;
    const double Fm = std::fabs(c.Mf) * 1000.0 / (h - tf);
    const double Fn = j.axial * Af / A;
    c.Ff = std::max(std::fabs(Fm + Fn), std::fabs(-Fm + Fn));
    c.Nw = j.axial * std::max(A - 2.0 * Af, 0.0) / A;
    c.Vw = j.shear;
    // The flanges: the bolts of one side, in single or double shear, bearing on the thinner of
    // the flange and its plates (the weaker steel).
    const double plates = j.tfo + (j.innerPlates ? j.tfi : 0.0);
    BoltedJoint fl;
    fl.size = j.size;
    fl.boltClass = j.boltClass;
    fl.threadsInShear = j.threadsInShear;
    fl.rows = j.flangeRows;
    fl.columns = 2;
    fl.shearPlanes = j.innerPlates ? 2 : 1;
    const bool flangeThinner = tf * fub <= plates * plateSteel->fu;
    fl.t = flangeThinner ? tf : plates;
    fl.grade = flangeThinner ? j.beamGrade : j.plateGrade;
    fl.e1 = j.fe1;
    fl.p1 = j.fp1;
    fl.e2 = (b - j.wf) / 2.0;
    fl.p2 = j.wf;
    fl.shear = c.Ff;
    const auto flange = checkBolts(fl);
    if (!flange || fl.e2 <= 0.0) return std::nullopt;
    c.FvRd = flange->FvRd;
    c.flangeBolts = flange->groupShear;
    for (const std::string& note : flange->notes) c.notes.push_back("flange: " + note);
    // Its plates: gross and net (two holes in the outer plate, one in each inner one).
    const double fyp = yieldOf(*plateSteel, std::max(j.tfo, j.tfi));
    const double bo = j.bfo > 0.0 ? j.bfo : b;
    const double bi = (b - tw - 2.0 * r) / 2.0;
    double gross = bo * j.tfo, net = (bo - 2.0 * d0) * j.tfo;
    if (j.innerPlates) {
        gross += 2.0 * bi * j.tfi;
        net += 2.0 * (bi - d0) * j.tfi;
        if (j.wf / 2.0 - d0 / 2.0 < tw / 2.0 + r || j.wf / 2.0 + d0 / 2.0 > b / 2.0) c.notes.push_back("the inner plates: the bolts do not fall on them beside the web");
    }
    c.flangePlates = std::min(gross * fyp / kGammaM0, 0.9 * net * plateSteel->fu / kGammaM2) / 1000.0;
    // The beam's flange in tension with its two holes: 0.9 Anet fu / γM2, not over Af fy / γM0 (6.2.5(4)).
    c.flangeNet = std::min(Af * fyb / kGammaM0, 0.9 * (b - 2.0 * d0) * tf * fub / kGammaM2) / 1000.0;
    if (0.9 * (b - 2.0 * d0) * tf * fub / kGammaM2 < Af * fyb / kGammaM0)
        c.notes.push_back("the holes in the tension flange count: 0.9 Af,net fu/γM2 under Af fy/γM0 (6.2.5(4))");
    // The web: two plates, the bolts in double shear; the group's centroid ecc from the joint.
    const int n = j.webRows * j.webColumns;
    c.ecc = j.gap / 2.0 + j.we2 + (j.webColumns - 1) * j.wp2 / 2.0;
    const double Mg = std::fabs(c.Mw) * 1000.0 + std::fabs(c.Vw) * c.ecc;  // kN·mm
    double Ip = 0.0;
    std::vector<std::pair<double, double>> at;  // x across (along the beam), y up, from the centroid
    for (int row = 0; row < j.webRows; ++row) {
        for (int column = 0; column < j.webColumns; ++column) {
            const double x = (column - (j.webColumns - 1) / 2.0) * j.wp2;
            const double y = (row - (j.webRows - 1) / 2.0) * j.wp1;
            at.push_back({x, y});
            Ip += x * x + y * y;
        }
    }
    for (const auto& [x, y] : at) {
        const double fx = std::fabs(c.Nw) / n + (Ip > 0.0 ? Mg * std::fabs(y) / Ip : 0.0);
        const double fy = std::fabs(c.Vw) / n + (Ip > 0.0 ? Mg * std::fabs(x) / Ip : 0.0);
        c.webBoltForce = std::max(c.webBoltForce, std::hypot(fx, fy));
    }
    // Per bolt: double shear, bearing on the web and on the two plates; the force turns any way,
    // so the least edges and pitches both ways (on the safe side).
    BoltedJoint wb;
    wb.size = j.size;
    wb.boltClass = j.boltClass;
    wb.threadsInShear = j.threadsInShear;
    wb.shearPlanes = 2;
    const double eMin = std::min(j.we1, j.we2);
    double pMin = 1e9;
    if (j.webRows > 1) pMin = std::min(pMin, j.wp1);
    if (j.webColumns > 1) pMin = std::min(pMin, j.wp2);
    wb.rows = pMin < 1e9 ? 2 : 1;
    wb.columns = pMin < 1e9 ? 2 : 1;
    wb.e1 = eMin;
    wb.e2 = eMin;
    wb.p1 = pMin < 1e9 ? pMin : 3.0 * d0;
    wb.p2 = wb.p1;
    const bool webThinner = tw * fub <= 2.0 * j.twp * plateSteel->fu;
    wb.t = webThinner ? tw : 2.0 * j.twp;
    wb.grade = webThinner ? j.beamGrade : j.plateGrade;
    const auto web = checkBolts(wb);
    if (!web) return std::nullopt;
    const double bearing = wb.rows > 1 ? std::min(web->FbRdEnd, web->FbRdInner) : web->FbRdEnd;
    c.webBoltRd = std::min(web->FvRd, bearing);
    // The web plates: the section through the bolt column by the joint, net of its holes.
    c.webPlateHeight = j.hwp > 0.0 ? j.hwp : 2.0 * j.we1 + (j.webRows - 1) * j.wp1;
    const double hp = c.webPlateHeight;
    if (hp > h - 2.0 * (tf + r)) c.notes.push_back("the web plates are taller than the web between the root radii");
    double Inet = 2.0 * j.twp * hp * hp * hp / 12.0;
    for (const auto& [x, y] : at)
        if (x == at.front().first) Inet -= 2.0 * j.twp * (d0 * y * y + d0 * d0 * d0 / 12.0);
    const double Anet = 2.0 * j.twp * (hp - j.webRows * d0);
    const double Mp = std::fabs(c.Mw) * 1000.0 + std::fabs(c.Vw) * (j.gap / 2.0 + j.we2);  // kN·mm at that section
    const double sigma = (Mp * 1000.0 * (hp / 2.0) / Inet + std::fabs(c.Nw) * 1000.0 / Anet);
    const double tau = std::fabs(c.Vw) * 1000.0 / (2.0 * j.twp * hp);
    c.webPlateStress = std::sqrt(sigma * sigma + 3.0 * tau * tau);
    c.webPlateLimit = fyp / kGammaM0;
    c.webPlateShear = std::min(2.0 * j.twp * hp * fyp / (std::sqrt(3.0) * kGammaM0),
                               Anet * plateSteel->fu / (std::sqrt(3.0) * kGammaM2)) / 1000.0;
    // The uses.
    const double flangeLeast = std::min({c.flangeBolts, c.flangePlates, c.flangeNet});
    c.useFlange = flangeLeast > 0.0 ? c.Ff / flangeLeast : 99.0;
    c.useWeb = std::max({c.webBoltRd > 0.0 ? c.webBoltForce / c.webBoltRd : 99.0, c.webPlateStress / c.webPlateLimit,
                         c.webPlateShear > 0.0 ? std::fabs(c.Vw) / c.webPlateShear : 99.0});
    c.worst = std::max(c.useFlange, c.useWeb);
    if (j.webRows * j.wp1 < 0.5 * hw) c.notes.push_back("the web plates cover under half the web: the web may not take its share");
    if (Fn != 0.0 && j.axial < 0.0) c.notes.push_back("the plates in compression: p1 and the free edges taken as Table 3.3 allows");
    return c;
}

const std::vector<std::pair<std::string, double>>& concreteClasses() {
    static const std::vector<std::pair<std::string, double>> classes = {
        {"C12/15", 12}, {"C16/20", 16}, {"C20/25", 20}, {"C25/30", 25}, {"C30/37", 30},
        {"C35/45", 35}, {"C40/50", 40}, {"C45/55", 45}, {"C50/60", 50}};
    return classes;
}

std::optional<ColumnBaseCheck> checkColumnBase(const ColumnBase& j) {
    const BoltSize* size = findBoltSize(j.anchor);
    const BoltClass* cls = findBoltClass(j.anchorClass);
    const SteelGrade* plateSteel = findSteelGrade(j.plateGrade);
    const SteelGrade* colSteel = findSteelGrade(j.columnGrade);
    const auto concrete = std::find_if(concreteClasses().begin(), concreteClasses().end(), [&](const auto& c) { return c.first == j.concrete; });
    if (size == nullptr || cls == nullptr || plateSteel == nullptr || colSteel == nullptr || concrete == concreteClasses().end() ||
        !isIorH(j.columnKind))
        return std::nullopt;
    const auto dims = rolledDimensions(j.columnKind, j.columnSize);
    const auto section = toolboxSection(j.columnKind, j.columnSize);
    if (!dims || !section || j.tp <= 0.0 || j.lp < dims->h || j.bp < dims->b) return std::nullopt;
    ColumnBaseCheck c;
    const double h = dims->h, b = dims->b, tw = dims->tw, tf = dims->tf, r = dims->r;
    const double fyp = yieldOf(*plateSteel, j.tp), fyc = yieldOf(*colSteel, tf);
    const double sqrt2 = std::sqrt(2.0), d = size->d;
    const double fck = concrete->second;
    // fjd = βj α fcd (6.2.5(7), EN 1992-1-1 6.7): βj 2/3 for grout under 0.2 of the plate's width
    // and no weaker than the concrete, fcd = αcc fck / γc with αcc 1, γc 1.5.
    const double alpha = std::clamp(j.alpha, 1.0, 3.0);
    c.fjd = 2.0 / 3.0 * alpha * fck / 1.5;
    // 6.2.5(4): the strip c round the column's outline.
    c.c = j.tp * std::sqrt(fyp / (3.0 * c.fjd * kGammaM0));
    const double over = (j.lp - h) / 2.0, side = (j.bp - b) / 2.0;
    c.beff = tf + std::min(c.c, over) + std::min(c.c, (h - 2.0 * tf) / 2.0);
    c.leff = b + 2.0 * std::min(c.c, side);
    const double underFlange = c.fjd * c.beff * c.leff / 1000.0;
    const double flange = section->Wply * fyc / kGammaM0 / 1000.0 / (h - tf);  // 6.2.6.7
    c.FcRd = std::min(underFlange, flange);
    if (flange < underFlange) c.notes.push_back("the column's flange and web in compression limit the compression side (6.2.6.7)");
    const double webStrip = std::max(h - 2.0 * tf - 2.0 * c.c, 0.0) * (tw + 2.0 * c.c);
    c.NjRd = (2.0 * c.beff * c.leff + webStrip) * c.fjd / 1000.0;
    // The tension side: the plate's T-stub at the anchors, two of them; each anchor 0.9 fub As/γM2
    // (6.2.6.12; their bond in the concrete is EN 1992-4's).
    const double Ft = 0.9 * cls->fub * size->As / kGammaM2 / 1000.0;
    double e = (j.bp - j.wa) / 2.0, leff1 = 0.0, leff2 = 0.0, webTension = 1e18;
    if (j.outside) {
        c.m = j.ea - 0.8 * j.af * sqrt2;
        const double ex = over - j.ea;
        if (c.m <= 0.0 || ex <= 0.0 || e <= 0.0) return std::nullopt;
        const double cp = std::min({2.0 * kPi * c.m, kPi * c.m + j.wa, kPi * c.m + 2.0 * e});
        const double nc = std::min({4.0 * c.m + 1.25 * ex, e + 2.0 * c.m + 0.625 * ex, 0.5 * j.bp, 0.5 * j.wa + 2.0 * c.m + 0.625 * ex});
        leff1 = std::min(cp, nc);
        leff2 = nc;
        e = std::min(e, ex);  // the T-stub's n is the nearer of the plate's edges
        c.zT = h / 2.0 + j.ea;
    } else {
        c.m = (j.wa - tw) / 2.0 - 0.8 * j.aw * sqrt2;
        const double m2 = j.ea - 0.8 * j.af * sqrt2;
        if (c.m <= 0.0 || m2 <= 0.0 || e <= 0.0 || j.ea * 2.0 > h - 2.0 * tf) return std::nullopt;
        const double a = alphaFigure611(c.m / (c.m + e), m2 / (c.m + e));
        leff1 = std::min(2.0 * kPi * c.m, a * c.m);
        leff2 = a * c.m;
        webTension = leff1 * tw * fyc / kGammaM0 / 1000.0;  // 6.2.6.3 for the web between the flanges
        c.zT = h / 2.0 - tf - j.ea;
    }
    c.leffT = leff1;
    // 6.2.4.1(2), Table 6.2: no prying when Lb > Lb* = 8.8 m³ As nb / (Σleff,1 tp³); then the plate
    // yields at 2 Mpl,1 / m (modes 1 and 2 as one) or the anchors break.
    c.Lb = 8.0 * d + j.grout + j.tp + 0.15 * d + 0.4 * d;
    c.LbStar = 8.8 * std::pow(c.m, 3.0) * size->As * 2.0 / (leff1 * std::pow(j.tp, 3.0));
    c.prying = c.Lb <= c.LbStar;
    if (c.prying) {
        const TStubResistance t = tStub({leff1, leff2, c.m, e, j.tp, fyp, 2, Ft});
        c.FtRd = t.FTRd;
        c.mode = t.mode;
    } else {
        const double mpl1 = 0.25 * leff1 * j.tp * j.tp * fyp / kGammaM0 / 1000.0;
        const double FT12 = 2.0 * mpl1 / c.m, FT3 = 2.0 * Ft;
        c.FtRd = std::min(FT12, FT3);
        c.mode = FT12 <= FT3 ? 12 : 3;
    }
    if (webTension < c.FtRd) {
        c.FtRd = webTension;
        c.notes.push_back("the column's web in tension limits the anchors (6.2.6.3)");
    }
    // Table 6.7: the compression at the flange's centre, the tension at the anchors.
    c.zC = h / 2.0 - tf / 2.0;
    const double N = -j.axial;          // EN 1993-1-8 counts tension positive
    const double M = std::fabs(j.moment) * 1000.0;  // kN·mm
    const double z = c.zT + c.zC;
    // One side in tension, the other in compression.
    double FT = (M + N * c.zC) / z, FC = (M - N * c.zT) / z;
    if (FT >= 0.0 && FC >= 0.0) {
        c.state = "one side in tension";
        c.Ft = FT;
        c.Fc = FC;
        c.MjRd = std::min(c.FtRd * z - N * c.zC, c.FcRd * z + N * c.zT) / 1000.0;
    } else if (FT < 0.0) {
        // Both flanges in compression.
        c.state = "both in compression";
        c.Fc = -N / 2.0 + M / (2.0 * c.zC);
        c.Ft = 0.0;
        c.MjRd = std::max((c.FcRd + N / 2.0) * 2.0 * c.zC, 0.0) / 1000.0;
    } else {
        // Both sides' anchors in tension.
        c.state = "both in tension";
        c.Ft = N / 2.0 + M / (2.0 * c.zT);
        c.Fc = 0.0;
        c.MjRd = std::max((c.FtRd - N / 2.0) * 2.0 * c.zT, 0.0) / 1000.0;
    }
    c.useTension = c.FtRd > 0.0 ? c.Ft / c.FtRd : 0.0;
    c.useCompression = c.FcRd > 0.0 ? c.Fc / c.FcRd : 0.0;
    if (M == 0.0 && j.axial > 0.0) c.useCompression = j.axial / c.NjRd;
    // Shear (6.2.2(6)–(8)): friction 0.2 of the compression, and the anchors' αbc fub As / γM2.
    c.friction = 0.2 * std::max(j.axial, 0.0);
    const double abc = 0.44 - 0.0003 * cls->fyb;
    c.anchorsShear = 4.0 * abc * cls->fub * size->As / kGammaM2 / 1000.0;
    c.VRd = c.friction + c.anchorsShear;
    const double level = std::hypot(j.shear, j.shearZ);
    c.useShear = c.VRd > 0.0 ? level / c.VRd : 0.0;
    // The tension flange's welds to the plate, across (4.5.3.2).
    const bool plateWeaker = plateSteel->fu <= colSteel->fu;
    const double fuw = (plateWeaker ? plateSteel->fu : colSteel->fu) / (betaW(plateWeaker ? j.plateGrade : j.columnGrade) * kGammaM2);
    c.weldRd = fuw * j.af * (b + b - tw - 2.0 * r) / sqrt2 / 1000.0;
    c.useWeld = c.weldRd > 0.0 ? c.Ft / c.weldRd : 0.0;
    c.worst = std::max({c.useTension, c.useCompression, c.useShear, c.useWeld});
    // 6.3.4: the stiffness, Table 6.11: the concrete k13 = Ec √(beff leff) / (1.275 E), the plate in
    // tension k15 = 0.85 (0.425 without prying) leff tp³ / m³, the anchors k16 = 1.6 (2.0) As / Lb.
    {
        constexpr double E = 210000.0;
        const double Ecm = 22000.0 * std::pow((fck + 8.0) / 10.0, 0.3);
        const double k13 = Ecm * std::sqrt(c.beff * c.leff) / (1.275 * E);
        const double k15 = (c.prying ? 0.85 : 0.425) * leff1 * std::pow(j.tp, 3.0) / std::pow(c.m, 3.0);
        const double k16 = (c.prying ? 1.6 : 2.0) * size->As / c.Lb;
        const double kT = 1.0 / (1.0 / k15 + 1.0 / k16), kC = k13;
        // Table 6.12: the lever arm and the springs of the state at hand; ek = (zC kC − zT kT) /
        // (kT + kC) moves the rotation's centre with the eccentricity e = M / N (N tension +).
        if (c.state == "both in compression") {
            c.SjIni = E * 4.0 * c.zC * c.zC / (2.0 / kC) / 1e6;
        } else if (c.state == "both in tension") {
            c.SjIni = E * 4.0 * c.zT * c.zT / (2.0 / kT) / 1e6;
        } else {
            double factor = 1.0;
            if (std::fabs(N) > 1e-9 && M > 0.0) {
                const double ecc = M / N;
                const double ek = (c.zC * kC - c.zT * kT) / (kT + kC);
                if (std::fabs(ecc + ek) > 1e-9 && ecc / (ecc + ek) > 0.0) factor = ecc / (ecc + ek);
            }
            c.SjIni = E * z * z / (1.0 / kT + 1.0 / kC) / 1e6 * factor;
        }
        if (j.columnLength > 0.0) {
            c.rigidLimit = 30.0 * E * section->Iy / j.columnLength / 1e6;
            c.stiffnessClass = c.SjIni >= c.rigidLimit ? "rigid" : "semi-rigid";
        }
    }
    // The weak axis: the compression under the two flanges' tips (each beff along the web as for
    // the strong axis, across from the tip inwards and outwards by c, as far as the plate and the
    // half flange let it), capped by the two half flanges yielding; the tension at one side's two
    // anchors, each a T-stub from the flange's tip (or the anchors alone where they sit inside the
    // flanges' width: the plate taken as stiff there).
    {
        const double inward = std::min(c.c, (b - tw) / 2.0), outward = std::min(c.c, side);
        c.zCz = b / 2.0 + (outward - inward) / 2.0;
        c.FcRdZ = std::min(2.0 * c.fjd * c.beff * (inward + outward), 2.0 * (b / 2.0) * tf * fyc / kGammaM0) / 1000.0;
        c.zTz = j.wa / 2.0;
        const double mz = j.wa / 2.0 - b / 2.0 - 0.8 * j.af * sqrt2;
        if (mz > 0.0) {
            const double ez = (j.bp - j.wa) / 2.0;
            if (ez <= 0.0) return std::nullopt;
            const double nc = 4.0 * mz + 1.25 * ez, cp = 2.0 * kPi * mz;
            const TStubResistance t = tStub({std::min(cp, nc), nc, mz, ez, j.tp, fyp, 1, Ft});
            c.FtRdZ = 2.0 * t.FTRd;
        } else {
            c.FtRdZ = 2.0 * Ft;
            if (std::fabs(j.momentZ) > 0.0) c.notes.push_back("weak axis: the anchors sit within the flanges' width, the plate is taken as stiff there");
        }
        const double Mz = std::fabs(j.momentZ) * 1000.0, zz = c.zTz + c.zCz;
        const double FT = (Mz + N * c.zCz) / zz, FC = (Mz - N * c.zTz) / zz;
        if (FT >= 0.0 && FC >= 0.0) {
            c.stateZ = "one side in tension";
            c.FtZ = FT;
            c.FcZ = FC;
            c.MjRdZ = std::min(c.FtRdZ * zz - N * c.zCz, c.FcRdZ * zz + N * c.zTz) / 1000.0;
        } else if (FT < 0.0) {
            c.stateZ = "both in compression";
            c.FcZ = -N / 2.0 + Mz / (2.0 * c.zCz);
            c.MjRdZ = std::max((c.FcRdZ + N / 2.0) * 2.0 * c.zCz, 0.0) / 1000.0;
        } else {
            c.stateZ = "both in tension";
            c.FtZ = N / 2.0 + Mz / (2.0 * c.zTz);
            c.MjRdZ = std::max((c.FtRdZ - N / 2.0) * 2.0 * c.zTz, 0.0) / 1000.0;
        }
        if (Mz > 0.0) {
            const double my = c.MjRd > 0.0 ? M / 1000.0 / c.MjRd : (M > 0.0 ? 99.0 : 0.0);
            const double mzUse = c.MjRdZ > 0.0 ? Mz / 1000.0 / c.MjRdZ : 99.0;
            c.useBiaxial = my + mzUse;
            c.notes.push_back("two moments: My/Mj,Rd,y + Mz/Mj,Rd,z, each at the whole axial force (on the safe side)");
        }
    }
    // EN 1992-4: the anchors in the concrete.
    {
        auto& a = c.anchorage;
        const double fuk = cls->fub, fyk = cls->fyb;
        const double gMs = std::max(1.2 / (fyk / fuk), 1.4);
        a.NRds = size->As * fuk / gMs / 1000.0;
        const double dh = j.dh > 0.0 ? j.dh : 1.7 * d;
        const double Ah = kPi / 4.0 * (dh * dh - d * d);
        const double gMc = 1.5;
        a.NRdp = (j.cracked ? 7.5 : 10.5) * Ah * fck / gMc / 1000.0;
        // The cone (7.2.1.4): N0 = k1 √fck hef^1.5, k1 8.9 cracked / 12.7 not, scr = 3 hef.
        const double hef = j.hef, ccr = 1.5 * hef, scr = 3.0 * hef;
        const double far = 1e9;
        const double cxx = j.cx > 0.0 ? j.cx : far, cyy = j.cy > 0.0 ? j.cy : far;
        const double N0 = (j.cracked ? 8.9 : 12.7) * std::sqrt(fck) * std::pow(hef, 1.5) / 1000.0;
        a.A0cN = scr * scr;
        const double sy = std::min(j.wa, scr);
        // The anchors' forces in one state of equilibrium: the axial force is counted once. An
        // uplift goes with the strong axis's moment; a compression relieves that axis first and only
        // what it leaves over relieves the weak one.
        const double Mz = std::fabs(j.momentZ) * 1000.0, press = std::max(j.axial, 0.0), lift = std::max(-j.axial, 0.0);
        const double pressY = std::min(press, M / c.zC), pressZ = press - pressY;
        double farSide = (M - pressY * c.zC + lift * c.zC) / z, nearSide = 0.0;
        if (lift * c.zT > M) {  // both sides pulled
            farSide = lift / 2.0 + M / (2.0 * c.zT);
            nearSide = lift / 2.0 - M / (2.0 * c.zT);
        }
        farSide = std::max(farSide, 0.0);
        const double across = std::max(Mz - pressZ * c.zCz, 0.0) / (c.zTz + c.zCz);
        struct Pulled { double x, y, force; };  // x across, y along the web
        std::vector<Pulled> pulled;
        for (const double ys : {1.0, -1.0}) {
            for (const double xs : {1.0, -1.0}) {
                const double force = (ys > 0.0 ? farSide : nearSide) / 2.0 + (xs > 0.0 ? across : 0.0) / 2.0;
                if (force > 1e-9) pulled.push_back({xs * j.wa / 2.0, ys * c.zT, force});
            }
        }
        if (pulled.empty()) {  // nothing pulls: the resistance of the two that a moment would pull
            pulled = {{-j.wa / 2.0, c.zT, 0.0}, {j.wa / 2.0, c.zT, 0.0}};
        }
        // Ac,N: the union of the pulled anchors' squares, 1.5 hef each way or to the edge.
        const double edgeX = j.wa / 2.0 + cyy, edgeY = c.zT + cxx;
        std::vector<double> xs, ys;
        for (const Pulled& p : pulled) {
            xs.push_back(std::max(p.x - ccr, -edgeX));
            xs.push_back(std::min(p.x + ccr, edgeX));
            ys.push_back(std::max(p.y - ccr, -edgeY));
            ys.push_back(std::min(p.y + ccr, edgeY));
        }
        std::sort(xs.begin(), xs.end());
        std::sort(ys.begin(), ys.end());
        for (std::size_t i = 1; i < xs.size(); ++i) {
            for (std::size_t k = 1; k < ys.size(); ++k) {
                const double mx = (xs[i] + xs[i - 1]) / 2.0, my = (ys[k] + ys[k - 1]) / 2.0;
                if (std::any_of(pulled.begin(), pulled.end(), [&](const Pulled& p) { return std::fabs(mx - p.x) < ccr && std::fabs(my - p.y) < ccr; }))
                    a.AcN += (xs[i] - xs[i - 1]) * (ys[k] - ys[k - 1]);
            }
        }
        // ψec,N: the resultant off the pulled anchors' centroid, each way.
        double sum = 0.0, atX = 0.0, atY = 0.0, midX = 0.0, midY = 0.0;
        for (const Pulled& p : pulled) {
            sum += p.force;
            atX += p.force * p.x;
            atY += p.force * p.y;
            midX += p.x / pulled.size();
            midY += p.y / pulled.size();
            a.NEd1 = std::max(a.NEd1, p.force);
        }
        a.NEdg = sum;
        if (sum > 0.0) a.psiEc = 1.0 / (1.0 + 2.0 * std::fabs(atX / sum - midX) / scr) / (1.0 + 2.0 * std::fabs(atY / sum - midY) / scr);
        const double cmin = std::min(cxx, cyy);
        a.psiS = std::min(0.7 + 0.3 * cmin / ccr, 1.0);
        a.psiRe = hef >= 100.0 ? 1.0 : 0.5 + hef / 200.0;
        a.NRdc = N0 * a.AcN / a.A0cN * a.psiS * a.psiRe * a.psiEc / gMc;
        // Shear: what friction leaves, shared by the four; steel without a lever arm (7.2.2.3),
        // pry-out 2 NRk,c of the four, the front pair's concrete edge towards cx (7.2.2.5).
        const double gMsV = (fuk <= 800.0 && fyk / fuk <= 0.8) ? std::max(1.0 / (fyk / fuk), 1.25) : 1.5;
        a.VRds = (fuk <= 500.0 ? 0.6 : 0.5) * size->As * fuk / gMsV / 1000.0;
        const double sx = 2.0 * c.zT;  // the two rows apart along the web
        const double AcN4 = (std::min(cxx, ccr) + std::min(sx, scr) + std::min(cxx, ccr)) * (std::min(cyy, ccr) + sy + std::min(cyy, ccr));
        a.VRdcp = 2.0 * N0 * AcN4 / a.A0cN * a.psiS * a.psiRe / gMc;
        a.VEdg = std::max(level - c.friction, 0.0);
        a.VEd1 = a.VEdg / 4.0;
        // The front pair's concrete edge: c1 to it, c2 beside it, the pair 'apart'.
        const auto edgeTakes = [&](double c1, double c2, double apart) {
            const double hf = j.foundation > 0.0 ? j.foundation : far;
            const double lf = std::min(hef, 12.0 * d);
            const double alphaV = 0.1 * std::sqrt(lf / c1), betaV = 0.1 * std::pow(d / c1, 0.2);
            const double V0 = (j.cracked ? 1.7 : 2.4) * std::pow(d, alphaV) * std::pow(lf, betaV) * std::sqrt(fck) * std::pow(c1, 1.5) / 1000.0;
            const double A0cV = 4.5 * c1 * c1;
            const double AcV = (std::min(c2, 1.5 * c1) + std::min(apart, 3.0 * c1) + std::min(c2, 1.5 * c1)) * std::min(1.5 * c1, hf);
            const double psiSV = std::min(0.7 + 0.3 * c2 / (1.5 * c1), 1.0);
            const double psiHV = std::max(std::sqrt(1.5 * c1 / hf), 1.0);
            return V0 * AcV / A0cV * psiSV * psiHV / gMc;
        };
        if (j.cx > 0.0) a.VRdc = edgeTakes(j.cx, cyy, j.wa);
        const double acrossRd = j.cy > 0.0 && j.shearZ != 0.0 ? edgeTakes(j.cy, cxx, sx) : 0.0;
        // The uses and the interactions (7.2.3): steel squared, concrete to the power 1.5.
        a.betaNs = a.NEd1 / a.NRds;
        a.betaNp = a.NEd1 / a.NRdp;
        a.betaNc = a.NEdg / a.NRdc;
        a.betaVs = a.VEd1 / a.VRds;
        a.betaVcp = a.VEdg / a.VRdcp;
        // The front pair takes it all; a force aslant goes to both edges, the two uses added.
        const double left = level > 0.0 ? a.VEdg / level : 0.0;
        a.betaVc = (a.VRdc > 0.0 ? left * std::fabs(j.shear) / a.VRdc : 0.0) + (acrossRd > 0.0 ? left * std::fabs(j.shearZ) / acrossRd : 0.0);
        const double bN = std::max(a.betaNp, a.betaNc), bV = std::max(a.betaVcp, a.betaVc);
        if (a.NEdg > 0.0 && a.VEdg > 0.0) {  // one alone is judged by its own checks
            a.steel = a.betaNs * a.betaNs + a.betaVs * a.betaVs;
            a.concrete = std::pow(bN, 1.5) + std::pow(bV, 1.5);
        }
        const std::vector<std::pair<double, const char*>> all = {
            {a.betaNs, "anchor steel in tension"}, {a.betaNp, "pull-out"}, {a.betaNc, "concrete cone"},
            {a.betaVs, "anchor steel in shear"}, {a.betaVcp, "pry-out"}, {a.betaVc, "concrete edge"},
            {a.steel, "steel, tension and shear"}, {a.concrete, "concrete, tension and shear"}};
        for (const auto& [value, name] : all) {
            if (value > a.use) {
                a.use = value;
                a.governs = name;
            }
        }
        if (j.foundation > 0.0 && j.foundation < hef + 2.0 * d + 30.0)
            c.notes.push_back("the foundation thinner than hef + the head + cover: the anchors do not fit (EN 1992-4)");
        if (j.cx > 0.0 && j.cx < 0.5 * hef) c.notes.push_back("an anchor nearer the edge than 0.5 hef: check blow-out (EN 1992-4 7.2.1.8)");
        c.notes.push_back("EN 1992-4: splitting is taken as prevented by the reinforcement; no supplementary reinforcement counted");
    }
    c.worst = std::max({c.worst, c.useBiaxial, c.anchorage.use});
    // Notes.
    if (alpha > 1.0) c.notes.push_back("α over 1 needs the foundation larger than the plate (EN 1992-1-1 6.7)");
    if (j.grout > 0.2 * std::min(j.bp, j.lp)) c.notes.push_back("grout over 0.2 of the plate: βj 2/3 is not justified (6.2.5(7))");
    return c;
}

namespace {

// An I or H section under N and both moments (6.2.9.1): plastic, or the plain sum in classes 3 and 4.
double sectionUse(const RolledDimensions& s, double area, const MemberCheck& m, double N, double My, double Mz) {
    const double n = std::fabs(N) / m.NplRd, y = std::fabs(My) / m.McRdY, z = std::fabs(Mz) / m.McRdZ;
    if (m.sectionClass > 2) return n + y + z;
    if (n >= 1.0) return n;
    const double a = std::min((area - 2.0 * s.b * s.tf) / area, 0.5);
    const double leftY = std::min(1.0, (1.0 - n) / (1.0 - 0.5 * a));
    const double leftZ = n <= a ? 1.0 : 1.0 - std::pow((n - a) / (1.0 - a), 2.0);
    // (6.41) grows as the square: its root is what the moments are of what they may be.
    const double beta = std::max(5.0 * n, 1.0), qy = y / leftY, qz = z / leftZ;
    if (qy <= 0.0 && qz <= 0.0) return n;
    double low = 0.0, high = qy + qz;  // the moments over this lie on the curve
    for (int i = 0; i < 60; ++i) {
        const double t = (low + high) / 2.0;
        (std::pow(qy / t, 2.0) + std::pow(qz / t, beta) > 1.0 ? low : high) = t;
    }
    return std::max(n, high);
}

}  // namespace

std::optional<ColumnUnderBeamsCheck> checkColumnUnderBeams(const ColumnUnderBeams& j) {
    const auto dims = isIorH(j.kind) ? rolledDimensions(j.kind, j.size) : std::nullopt;
    const auto values = toolboxSection(j.kind, j.size);
    if (!dims || !values || findSteelGrade(j.grade) == nullptr) return std::nullopt;
    if (j.below <= 0.0 || j.over < 0.0 || j.factorY <= 0.0 || j.factorZ <= 0.0) return std::nullopt;
    ColumnUnderBeamsCheck c;
    c.armA = dims->h / 2.0 + j.flangeA.off;
    c.armB = dims->h / 2.0 + j.flangeB.off;
    c.armWebA = dims->tw / 2.0 + j.webA.off;
    c.armWebB = dims->tw / 2.0 + j.webB.off;
    c.beams = j.flangeA.shear + j.flangeB.shear + j.webA.shear + j.webB.shear;
    c.My = (j.flangeA.shear * c.armA - j.flangeB.shear * c.armB) / 1000.0 + j.momentY;
    c.Mz = (j.webA.shear * c.armWebA - j.webB.shear * c.armWebB) / 1000.0 + j.momentZ;
    c.share = j.over > 0.0 ? j.over / (j.below + j.over) : 1.0;
    const auto lengthOf = [&](double N, double share, double length) -> std::optional<ColumnLength> {
        ColumnLength one;
        one.N = N;
        one.My = c.My * share;
        one.Mz = c.Mz * share;
        MemberLoads loads;
        loads.N = N;
        loads.My = one.My;
        loads.Mz = one.Mz;
        loads.Vz = one.My / (length / 1000.0);
        loads.LcrY = j.factorY * length;
        loads.LcrZ = j.factorZ * length;
        loads.LcrLT = length;
        loads.C1 = 1.77;  // the moment falls to nothing at the next floor
        const auto member = checkMember(j.kind, j.size, j.grade, loads);
        if (!member) return std::nullopt;
        one.member = *member;
        one.section = sectionUse(*dims, values->area, *member, N, one.My, one.Mz);
        return one;
    };
    const auto below = lengthOf(j.above + c.beams, c.share, j.below);
    if (!below) return std::nullopt;
    c.below = *below;
    const auto take = [&](double use, const char* name) {
        if (use > c.use) { c.use = std::min(use, 99.0); c.decides = name; }
    };
    c.decides = "the column below the beams in buckling";
    take(c.below.member.worst, "the column below the beams in buckling");
    take(c.below.section, "the column's section under the beams");
    if (j.over > 0.0) {
        c.over = lengthOf(j.above, 1.0 - c.share, j.over);
        if (!c.over) return std::nullopt;
        take(c.over->member.worst, "the column over the beams in buckling");
        take(c.over->section, "the column's section over the beams");
    }
    if (c.below.member.sectionClass == 4 || (c.over && c.over->member.sectionClass == 4)) c.notes.push_back("the section is of class 4: its effective area and moduli by EN 1993-1-5");
    if (c.below.N < 0.0 || (c.over && c.over->N < 0.0)) c.notes.push_back("the column is pulled: its joints and its base have to hold that");
    c.notes.push_back("the frame is taken as braced, the column held at each floor both ways; in one that sways the buckling factors are over 1");
    if (j.flangeA.shear * j.flangeB.shear > 0.0 || j.webA.shear * j.webB.shear > 0.0)
        c.notes.push_back("beams on both sides turn the column least when both are loaded: check the case with one side unloaded too");
    return c;
}

namespace {

// Bearing of a bolt along the load and across it, kN: the ends and pitches of the two ways (0: one line).
struct TwoWays {
    double along = 0.0, across = 0.0;
};
TwoWays bearingBoth(const BoltSize& bolt, double fub, double t, double fu, double eAlong, double pAlong, double eAcross, double pAcross) {
    const double d0 = bolt.d0, whole = fu * bolt.d * t / kGammaM2 / 1000.0;
    const auto one = [&](double e1, double p1, double e2, double p2) {
        double ab = std::min({e1 / (3.0 * d0), fub / fu, 1.0}), k1 = std::min(2.8 * e2 / d0 - 1.7, 2.5);
        if (p1 > 0.0) ab = std::min(ab, p1 / (3.0 * d0) - 0.25);
        if (p2 > 0.0) k1 = std::min(k1, 1.4 * p2 / d0 - 1.7);
        return std::max(ab, 1e-6) * std::max(k1, 1e-6) * whole;
    };
    return {one(eAlong, pAlong, eAcross, pAcross), one(eAcross, pAcross, eAlong, pAlong)};
}

// The worst bolt of a group of rows (along) by lines (across), kN: F along, H across, M in its plane (kN mm).
TwoWays worstBolt(int rows, double pAlong, int lines, double pAcross, double F, double H, double M) {
    double Ip = 0.0;
    for (int i = 0; i < rows; ++i)
        for (int k = 0; k < lines; ++k)
            Ip += std::pow((i - (rows - 1) / 2.0) * pAlong, 2.0) + std::pow((k - (lines - 1) / 2.0) * pAcross, 2.0);
    const double a = (rows - 1) / 2.0 * pAlong, b = (lines - 1) / 2.0 * pAcross, n = rows * lines;
    if (Ip <= 0.0) return {F / n, H / n};
    return {F / n + M * b / Ip, H / n + M * a / Ip};
}

// Rows of the same name from several load cases: the worst stays.
void keepWorst(std::vector<SpliceRow>& rows, SpliceRow row) {
    row.use = std::min(row.use, 99.0);
    for (SpliceRow& each : rows) {
        if (each.name != row.name) continue;
        if (row.use > each.use) each = row;
        return;
    }
    rows.push_back(std::move(row));
}

struct SpliceParts {
    const BoltSize* bolt;
    const BoltClass* cls;
    const SteelGrade *plate, *column;
    RolledDimensions up, low;
    SectionValues section;
    double fv = 0.0;  // kN per shear plane
};

void coverSplice(const ColumnSplice& j, const SpliceParts& s, ColumnSpliceCheck& c) {
    const RolledDimensions &u = s.up, &l = s.low;
    const double d = s.bolt->d, d0 = s.bolt->d0, fub = s.cls->fub, gap = j.contact ? 0.0 : j.gap;
    const double fyc = yieldOf(*s.column, std::max(u.tf, l.tf)), fuc = s.column->fu, fup = s.plate->fu;
    const double fyp = yieldOf(*s.plate, std::max(j.tfo, j.innerPlates ? j.tfi : 0.0)), fypw = yieldOf(*s.plate, j.twp);
    c.packFlange = (l.h - u.h) / 2.0;
    c.packWeb = std::fabs(l.tw - u.tw) / 2.0;  // on the thinner of the two webs
    c.webPlateHeight = 2.0 * j.we2 + (j.webLines - 1) * j.wp2;
    const double hp = c.webPlateHeight;
    // Does it go together?
    const double washer = 0.95 * d, inside = std::max(u.tw / 2.0 + u.r, l.tw / 2.0 + l.r);
    if (c.packFlange < -0.01) c.clash = "the lower column is smaller than the upper one";
    else if (j.wf / 2.0 + 1.2 * d0 > u.b / 2.0 + 0.01) c.clash = "the flange bolts are too near the flange's edge: a smaller gauge";
    else if (j.wf / 2.0 - (j.innerPlates ? d0 / 2.0 : washer) < inside - 0.01) c.clash = "the flange bolts sit on the column's root radius: a larger gauge";
    else if (hp > std::min(u.h - 2.0 * (u.tf + u.r), l.h - 2.0 * (l.tf + l.r)) + 0.01) c.clash = "the web plates are taller than the web between the root radii";
    else if (j.innerPlates && (c.packFlange > 0.01 || std::fabs(l.tf - u.tf) > 0.01)) c.clash = "inner plates go only with two columns of the same size";
    else if (j.contact && std::min(u.h, l.h) / 2.0 - std::max(u.h / 2.0 - u.tf, l.h / 2.0 - l.tf) < u.tf - 0.6)
        c.clash = "the upper column's flanges do not stand on the lower one's: end plates, or a splice with a gap";
    else {
        // The nuts inside the flanges against the web's bolts.
        const double nut = (j.innerPlates ? j.tfi : 0.0) + 1.3 * d, corner = 0.9 * d;
        const double upTo = std::min(u.h / 2.0 - u.tf, l.h / 2.0 - l.tf) - nut, webUp = (j.webLines - 1) * j.wp2 / 2.0 + corner;
        const double webOut = std::max(u.tw, l.tw) / 2.0 + j.twp + 1.3 * d;
        if (webUp > upTo && j.wf / 2.0 - corner < webOut) c.clash = "the nuts inside the flanges run into the web's bolts";
        else if (j.innerPlates && hp / 2.0 > u.h / 2.0 - u.tf - j.tfi) c.clash = "the inner flange plates run into the web plates";
    }
    if ((j.flangeRows > 1 && j.fp1 < 2.2 * d0) || (j.webRows > 1 && j.wp1 < 2.2 * d0) || (j.webLines > 1 && j.wp2 < 2.2 * d0)) c.clash = "the bolts are nearer each other than 2.2 d0";
    if (std::min({j.fe1, j.we1, j.we2}) < 1.2 * d0 - 0.01) c.notes.push_back("an edge under 1.2 d0 (Table 3.3)");

    // A flange bolt: its planes, the packs (3.6.1(12)) and a long joint (3.8).
    const int planes = j.innerPlates ? 2 : 1;
    if (c.packFlange > d / 3.0) {
        c.betaPack = std::min(1.0, 9.0 * d / (8.0 * d + 3.0 * c.packFlange));
        char note[96];
        std::snprintf(note, sizeof note, "the packs over d/3: the bolts' shear lowered by βp = %.2f (3.6.1(12))", c.betaPack);
        c.notes.push_back(note);
    }
    const double run = (j.flangeRows - 1) * j.fp1, betaLong = run > 15.0 * d ? std::max(0.75, 1.0 - (run - 15.0 * d) / (200.0 * d)) : 1.0;
    c.FvRd = planes * s.fv * c.betaPack * betaLong;
    const double webV = 2.0 * s.fv * (c.packWeb > d / 3.0 ? std::min(1.0, 9.0 * d / (8.0 * d + 3.0 * c.packWeb)) : 1.0);

    const double A = s.section.area, Af = u.b * u.tf, Aw = std::max(A - 2.0 * Af, 0.0), arm = u.h - u.tf, hw = u.h - 2.0 * u.tf;
    const double webShare = std::clamp(u.tw * hw * hw * hw / 12.0 / s.section.Iy, 0.0, 1.0);
    const double Npl = A * fyc / 1000.0, N = j.axial;

    // Bearing: the thinner column flange or the plates, whichever carries less.
    const double pF = j.flangeRows > 1 ? j.fp1 : 0.0, pW = j.webRows > 1 ? j.wp1 : 0.0, pL = j.webLines > 1 ? j.wp2 : 0.0;
    const auto weaker = [](const TwoWays& a, const TwoWays& b) { return TwoWays{std::min(a.along, b.along), std::min(a.across, b.across)}; };
    const double plates = j.tfo + (j.innerPlates ? j.tfi : 0.0), eF = (u.b - j.wf) / 2.0;
    const TwoWays onFlange = weaker(bearingBoth(*s.bolt, fub, std::min(u.tf, l.tf), fuc, j.fe1, pF, eF, j.wf), bearingBoth(*s.bolt, fub, plates, fup, j.fe1, pF, eF, j.wf));
    const TwoWays onWeb = weaker(bearingBoth(*s.bolt, fub, std::min(u.tw, l.tw), fuc, j.we1, pW, 30.0 * d0, pL), bearingBoth(*s.bolt, fub, 2.0 * j.twp, fup, j.we1, pW, j.we2, pL));

    // The flange plates of one flange, net at the first row.
    const double bi = (u.b - u.tw) / 2.0 - u.r, xi = u.b / 2.0 - bi / 2.0, xb = j.wf / 2.0;
    double gross = u.b * j.tfo, net = (u.b - 2.0 * d0) * j.tfo, inertia = j.tfo * (std::pow(u.b, 3.0) / 12.0 - 2.0 * (d0 * xb * xb + std::pow(d0, 3.0) / 12.0));
    if (j.innerPlates) {
        gross += 2.0 * bi * j.tfi;
        net += 2.0 * (bi - d0) * j.tfi;
        inertia += 2.0 * j.tfi * (std::pow(bi, 3.0) / 12.0 + bi * xi * xi - d0 * xb * xb - std::pow(d0, 3.0) / 12.0);
    }
    const double platesN = std::min(gross * fyp / kGammaM0, 0.9 * net * fup / kGammaM2) / 1000.0, platesM = inertia / (u.b / 2.0) * fyp / kGammaM0 / 1000.0;  // kN, kN mm
    const double platesV = gross * fyp / (std::sqrt(3.0) * kGammaM0) / 1000.0;
    const double free = 0.6 * (2.0 * j.fe1 + gap);
    const double platesPushed = plateStrut(u.b, j.tfo, fyp, free, 0.0) + (j.innerPlates ? 2.0 * plateStrut(bi, j.tfi, fyp, free, 0.0) : 0.0);
    const double flangeNet = std::min(Af * fyc / kGammaM0, 0.9 * (u.b - 2.0 * d0) * u.tf * fuc / kGammaM2) / 1000.0;
    // The web plates, net through a row.
    double webI = std::pow(hp, 3.0) / 12.0;
    for (int k = 0; k < j.webLines; ++k) webI -= d0 * std::pow((k - (j.webLines - 1) / 2.0) * j.wp2, 2.0) + std::pow(d0, 3.0) / 12.0;
    webI *= 2.0 * j.twp;
    const double webNet = 2.0 * j.twp * (hp - j.webLines * d0), webGross = 2.0 * j.twp * hp;
    const double webN = std::min(webGross * fypw / kGammaM0, 0.9 * webNet * fup / kGammaM2) / 1000.0, webM = webI / (hp / 2.0) * fypw / kGammaM0 / 1000.0;
    const double webVpl = std::min(webGross * fypw / (std::sqrt(3.0) * kGammaM0), webNet * fup / (std::sqrt(3.0) * kGammaM2)) / 1000.0;
    const double webPushed = 2.0 * plateStrut(hp, j.twp, fypw, 0.6 * (2.0 * j.we1 + gap), 0.0);
    const double eccF = gap / 2.0 + j.fe1 + run / 2.0, eccW = gap / 2.0 + j.we1 + (j.webRows - 1) * j.wp1 / 2.0;

    // One case: the flange's force pulled and pushed, its moment in plane (kN m) and shear, the web's.
    const auto check = [&](double pull, double push, double Mp, double H, double Nw, bool webPull, double Mw, double Vw) {
        const double F = std::max(pull, push);
        c.flangeForce = std::max(c.flangeForce, F);
        const TwoWays bolt = worstBolt(j.flangeRows, j.fp1, 2, j.wf, F, H, Mp * 1000.0 + H * eccF);
        const double all = std::hypot(bolt.along, bolt.across);
        keepWorst(c.rows, {"the flange bolts in shear", all, c.FvRd, "kN", all / c.FvRd, "Tab. 3.4"});
        const double bears = std::hypot(bolt.along / onFlange.along, bolt.across / onFlange.across);
        keepWorst(c.rows, {"bearing at the flange bolts", all, bears > 0.0 ? all / bears : onFlange.along, "kN", bears, "Tab. 3.4"});
        const double M1 = Mp * 1000.0 + H * (gap / 2.0 + j.fe1);
        keepWorst(c.rows, {"the flange plates", 0.0, 0.0, "", std::hypot(F / platesN + M1 / platesM, H / platesV), "EN 1993-1-1 6.2.3"});
        if (push > 0.0) keepWorst(c.rows, {"the flange plates in buckling", push, platesPushed, "kN", push / platesPushed, "EN 1993-1-1 6.3.1"});
        if (pull > 0.0) keepWorst(c.rows, {"the column's flange with its holes", pull, flangeNet, "kN", pull / flangeNet, "EN 1993-1-1 6.2.3"});
        c.webForce = std::max(c.webForce, Nw);
        c.webMoment = std::max(c.webMoment, Mw);
        const TwoWays web = worstBolt(j.webRows, j.wp1, j.webLines, j.wp2, Nw, Vw, Mw * 1000.0 + Vw * eccW);
        const double most = std::hypot(web.along, web.across);
        if (most <= 0.0) return;
        keepWorst(c.rows, {"the web bolts in shear", most, webV, "kN", most / webV, "Tab. 3.4"});
        const double presses = std::hypot(web.along / onWeb.along, web.across / onWeb.across);
        keepWorst(c.rows, {"bearing at the web bolts", most, most / presses, "kN", presses, "Tab. 3.4"});
        const double M2 = Mw * 1000.0 + Vw * (gap / 2.0 + j.we1);
        keepWorst(c.rows, {"the web plates", 0.0, 0.0, "", std::hypot(Nw / webN + M2 / webM, Vw / webVpl), "EN 1993-1-1 6.2.1"});
        if (Nw > 0.0 && !webPull) keepWorst(c.rows, {"the web plates in buckling", Nw, webPushed, "kN", Nw / webPushed, "EN 1993-1-1 6.3.1"});
    };
    const double My = std::fabs(j.momentY), Mz = std::fabs(j.momentZ), Vz = std::fabs(j.shearZ), Vy = std::fabs(j.shearY);
    if (j.contact) {
        c.pulled = N * 1000.0 / A - My * 1e6 / s.section.Wely - Mz * 1e6 / s.section.Welz < -1e-9;
        // The flanges take the moment, the pressed part of the section goes through by contact.
        const double pull = c.pulled ? std::max(My * 1000.0 / arm - N * Af / A, 0.0) : 0.0, push = std::max(0.25 * N * Af / A, 0.0);
        check(pull, push, c.pulled ? Mz / 2.0 : 0.0, Vy / 2.0, N > 0.0 ? 0.25 * N * Aw / A : -N * Aw / A, N < 0.0, 0.0, Vz);
        c.notes.push_back("the ends are machined for full contact (EN 1090-2): the plates and their bolts take 25 % of the compression at least (6.2.7.1(14))");
    } else {
        c.pulled = true;
        const double leastY = 0.25 * s.section.Wply * fyc / 1e6, leastZ = 0.25 * s.section.Wplz * fyc / 1e6, leastV = 0.025 * Npl;
        // The least moment about one axis at a time, with what acts about the other.
        for (const bool strong : {true, false}) {
            const double y = strong ? std::max(My, leastY) : My, z = strong ? Mz : std::max(Mz, leastZ);
            const double fromM = y * (1.0 - webShare) * 1000.0 / arm, fromN = N * Af / A;
            check(std::max(fromM - fromN, 0.0), std::max(fromM + fromN, 0.0), z / 2.0, std::max(Vy, leastV) / 2.0, std::fabs(N) * Aw / A, N < 0.0, y * webShare, std::max(Vz, leastV));
        }
        c.notes.push_back("no contact: the moments are taken as 25 % of the section's at least, the shears as 2.5 % of its axial resistance (6.2.7.1(13))");
    }
}

// What the column's own buckling brings to the splice; "" when it stands, else why not.
std::string bowOf(const ColumnSplice& j, const SectionValues& v, ColumnSpliceCheck& c) {
    if (j.length <= 0.0 || j.axial <= 0.0) return {};
    const auto member = checkMember(j.upperKind, j.upperSize, j.grade, {.N = j.axial, .LcrY = j.length, .LcrZ = j.length});
    if (!member) return {};
    const auto alpha = [](char curve) { return curve == '0' ? 0.13 : curve == 'a' ? 0.21 : curve == 'b' ? 0.34 : curve == 'c' ? 0.49 : 0.76; };
    const double at = kPi * std::clamp(j.above / j.length, 0.0, 1.0);
    const auto one = [&](double I, double W, char curve, double lambda, double& e0, double& grow, double& M, double& V) {
        const double Ncr = kPi * kPi * 210000.0 * I / (j.length * j.length) / 1000.0;
        if (j.axial >= Ncr) return false;
        grow = 1.0 / (1.0 - j.axial / Ncr);
        e0 = alpha(curve) * std::max(lambda - 0.2, 0.0) * W / v.area;
        const double most = j.axial * e0 * grow / 1000.0;  // kN m, halfway up
        M = most * std::sin(at);
        V = most * kPi / (j.length / 1000.0) * std::fabs(std::cos(at));
        return true;
    };
    if (!one(v.Iy, v.Wely, member->curveY, member->lambdaY, c.e0Y, c.growY, c.bowY, c.bowShearZ) ||
        !one(v.Iz, v.Welz, member->curveZ, member->lambdaZ, c.e0Z, c.growZ, c.bowZ, c.bowShearY))
        return "the column buckles under this force before the splice matters";
    if (member->worst > 1.0) c.notes.push_back("the column itself does not carry the force in buckling: see its own check");
    c.notes.push_back("the moments of the column's own buckling are counted: a bow by its buckling curve between the two floors, about one axis at a time (EN 1993-1-1 5.3.2(11)); the column is braced");
    return {};
}

void endPlateSplice(const ColumnSplice& j, const SpliceParts& s, ColumnSpliceCheck& c) {
    const RolledDimensions &u = s.up, &l = s.low;
    const double d = s.bolt->d, d0 = s.bolt->d0, root2 = std::sqrt(2.0);
    const double fyp = yieldOf(*s.plate, j.tp), fyc = yieldOf(*s.column, std::max(u.tf, l.tf));
    const double zT = j.outside ? u.h / 2.0 + j.ea : u.h / 2.0 - u.tf - j.ea, zC = (u.h - u.tf) / 2.0;
    const double ex = j.lp / 2.0 - zT, e = (j.bp - j.w) / 2.0, washer = 0.95 * d;
    const auto clash = [&](bool when, const char* why) { if (when && c.clash.empty()) c.clash = why; };
    clash(u.h > l.h + 0.01, "the lower column is smaller than the upper one");
    clash(j.lp < std::max(u.h, l.h) - 0.01 || j.bp < std::max(u.b, l.b) - 0.01, "the end plates are smaller than the column");
    clash(e < 1.2 * d0 - 0.01 || (j.outside && ex < 1.2 * d0 - 0.01), "the bolts are too near the end plates' edges");
    if (j.outside) {
        clash(zT - washer < l.h / 2.0 + root2 * j.af, "the bolts' washers sit on the flange welds: further off the flange");
    } else {
        for (const RolledDimensions* each : {&u, &l}) {
            clash(each->h / 2.0 - each->tf - root2 * j.af < zT + washer, "the bolts' washers sit on the flange welds: further off the flange");
            clash(j.w / 2.0 - washer < each->tw / 2.0 + std::max(root2 * j.aw, 0.3 * each->r), "the bolts' washers sit on the web's welds: a larger gauge");
        }
        clash(2.0 * zT < 2.2 * d0, "the bolts run into each other between the flanges");
    }
    // The compression flange through the two plates, spread by 45 degrees, onto the lower one.
    const double spread = 2.0 * j.tp, from = std::max(u.h / 2.0 - u.tf - spread, l.h / 2.0 - l.tf), to = std::min(u.h / 2.0 + spread, l.h / 2.0);
    clash(to - from <= 0.0, "the end plates are too thin to lead the upper column's flanges onto the lower one's");
    const double FcRd = std::min(u.b * u.tf, std::max(to - from, 0.0) * std::min(l.b, u.b + 2.0 * spread)) * fyc / kGammaM0 / 1000.0;

    // The T-stub of the two bolts beside a flange in each plate (Table 6.6): the weaker of the two.
    const double Ft = 0.9 * s.cls->fub * s.bolt->As / kGammaM2 / 1000.0;
    const auto stubAt = [&](const RolledDimensions& at, double& m) {
        if (j.outside) {
            m = zT - at.h / 2.0 - 0.8 * j.af * root2;
            if (m <= 0.0 || ex <= 0.0 || e <= 0.0) return 0.0;
            const double cp = std::min({2.0 * kPi * m, kPi * m + j.w, kPi * m + 2.0 * e});
            const double nc = std::min({4.0 * m + 1.25 * ex, e + 2.0 * m + 0.625 * ex, 0.5 * j.bp, 0.5 * j.w + 2.0 * m + 0.625 * ex});
            return tStub({std::min(cp, nc), nc, m, std::min(e, ex), j.tp, fyp, 2, Ft}).FTRd;
        }
        m = (j.w - at.tw) / 2.0 - 0.8 * j.aw * root2;
        const double m2 = at.h / 2.0 - at.tf - zT - 0.8 * j.af * root2;
        if (m <= 0.0 || m2 <= 0.0 || e <= 0.0) return 0.0;
        const double a = alphaFigure611(m / (m + e), m2 / (m + e));
        // Not further into the web than halfway to the other flange's bolts.
        const double nc = std::min(a * m, a * m / 2.0 + zT), cp = std::min(2.0 * kPi * m, kPi * m + 2.0 * zT);
        const double stub = tStub({std::min(cp, nc), nc, m, e, j.tp, fyp, 2, Ft}).FTRd;
        return std::min(stub, std::min(cp, nc) * at.tw * fyc / kGammaM0 / 1000.0);  // the web in tension
    };
    double mu = 0.0, ml = 0.0;
    const double Tu = stubAt(u, mu), Tl = stubAt(l, ml);
    c.m = Tu <= Tl ? mu : ml;
    c.FtRd = std::min(Tu, Tl);

    // The axial force goes with the two moments as they press the section.
    const double N = j.axial, My = std::fabs(j.momentY) * 1000.0, Mz = std::fabs(j.momentZ) * 1000.0;  // kN mm
    const double ky = My / u.h, kz = Mz / u.b, Ny = ky + kz > 0.0 ? N * ky / (ky + kz) : N, Nz = N - Ny;
    double pullY = 0.0, pushY = 0.0;
    {
        const double z = zT + zC, T = (My - Ny * zC) / z, C = (My + Ny * zT) / z;
        if (T >= 0.0 && C >= 0.0) { pullY = T; pushY = C; }
        else if (T < 0.0) pushY = Ny / 2.0 + My / (2.0 * zC);
        else pullY = -Ny / 2.0 + My / (2.0 * zT);
    }
    // About the weak axis the tips of the two flanges yield on the pressed side.
    double pullZ = 0.0;
    if (Mz > 0.0 || Nz < 0.0) {
        const double arm = j.w / 2.0;
        const auto carried = [&](double T) {
            const double C = std::max(Nz + T, 0.0), deep = std::min(C * 1000.0 / (2.0 * u.tf * fyc), u.b / 2.0);
            return T * arm + C * (u.b - deep) / 2.0;
        };
        if (Nz < 0.0 && Mz <= -Nz * arm) {
            pullZ = -Nz / 2.0 + Mz / (2.0 * arm);
        } else {
            double low = std::max(-Nz, 0.0), high = low + Mz / arm;
            if (carried(low) < Mz) {
                for (int i = 0; i < 60; ++i) (carried((low + high) / 2.0) < Mz ? low : high) = (low + high) / 2.0;
                pullZ = high;
            } else {
                pullZ = low;
            }
        }
    }
    c.pulled = pullY + pullZ > 0.0;
    c.flangeForce = pullY + pullZ;
    // The corner bolt has half of each side's.
    const double corner = (pullY + pullZ) / 2.0, stub = std::max(c.FtRd, 1e-9), V = std::hypot(j.shearY, j.shearZ) / 4.0;
    c.FvRd = s.fv;
    if (c.pulled) keepWorst(c.rows, {"the end plates pulled apart", 2.0 * corner, c.FtRd, "kN", 2.0 * corner / stub, "Tab. 6.6"});
    if (V > 0.0 || c.pulled) keepWorst(c.rows, {"the bolts, shear and pull", 0.0, 0.0, "", V / s.fv + 2.0 * corner / (1.4 * stub), "Tab. 3.4"});
    if (V > 0.0) {
        const TwoWays on = bearingBoth(*s.bolt, s.cls->fub, j.tp, s.plate->fu, std::max(ex, 1.0), 2.0 * zT, std::max(e, 1.0), j.w);
        const double least = std::min(on.along, on.across);
        keepWorst(c.rows, {"bearing on the end plates", V, least, "kN", V / least, "Tab. 3.4"});
    }
    const double Af = u.b * u.tf, A = s.section.area;
    const double press = std::max(pushY, N * Af / A + My / (2.0 * zC));
    if (press > 0.0) {
        const double tips = Mz / 2.0 / (u.tf * u.b * u.b / 4.0 * fyc / kGammaM0 / 1000.0);
        keepWorst(c.rows, {"the pressed flange through the end plates", press, FcRd, "kN", press / std::max(FcRd, 1e-9) + tips, "6.2.6.7"});
    }
    const bool plateWeaker = s.plate->fu <= s.column->fu;
    const double fu = std::min(s.plate->fu, s.column->fu), beta = betaW(plateWeaker ? j.plateGrade : j.grade);
    if (c.pulled) {
        const double weld = fu / (beta * kGammaM2) * j.af * (2.0 * u.b - u.tw - 2.0 * u.r) / root2 / 1000.0;
        keepWorst(c.rows, {"the flange welds", 2.0 * corner, weld, "kN", 2.0 * corner / weld, "4.5.3.2"});
    }
    if (j.shearZ != 0.0) {
        const double weld = 2.0 * j.aw * (u.h - 2.0 * (u.tf + u.r)) * fu / (std::sqrt(3.0) * beta * kGammaM2) / 1000.0;
        keepWorst(c.rows, {"the web welds", std::fabs(j.shearZ), weld, "kN", std::fabs(j.shearZ) / weld, "4.5.3.3"});
    }
    c.notes.push_back("the end plates meet in full contact (EN 1090-2); the friction between them is not counted");
}

}  // namespace

std::optional<ColumnSpliceCheck> checkColumnSplice(const ColumnSplice& j) {
    SpliceParts s{findBoltSize(j.size), findBoltClass(j.boltClass), findSteelGrade(j.plateGrade), findSteelGrade(j.grade), {}, {}, {}, 0.0};
    if (s.bolt == nullptr || s.cls == nullptr || s.plate == nullptr || s.column == nullptr || !isIorH(j.upperKind) || !isIorH(j.lowerKind)) return std::nullopt;
    const auto up = rolledDimensions(j.upperKind, j.upperSize), low = rolledDimensions(j.lowerKind, j.lowerSize);
    const auto section = toolboxSection(j.upperKind, j.upperSize);
    if (!up || !low || !section) return std::nullopt;
    if (j.endPlates ? j.tp <= 0.0 || j.lp <= 0.0 || j.bp <= 0.0 || j.w <= 0.0 || j.ea <= 0.0 || j.af <= 0.0 || j.aw <= 0.0
                    : j.flangeRows < 1 || j.webRows < 1 || j.webLines < 1 || j.tfo <= 0.0 || j.twp <= 0.0 || j.gap < 0.0 || j.wf <= 0.0 || j.fe1 <= 0.0 ||
                          j.we1 <= 0.0 || j.we2 <= 0.0 || (j.innerPlates && j.tfi <= 0.0))
        return std::nullopt;
    if (!j.endPlates && 2.0 * j.we2 + (j.webLines - 1) * j.wp2 <= j.webLines * s.bolt->d0) return std::nullopt;
    if (!j.endPlates && 2.0 * s.bolt->d0 >= up->b) return std::nullopt;
    s.up = *up;
    s.low = *low;
    s.section = *section;
    const bool lowDuctility = s.cls->name == "4.8" || s.cls->name == "5.8" || s.cls->name == "6.8" || s.cls->name == "10.9";
    s.fv = (lowDuctility ? 0.5 : 0.6) * s.cls->fub * s.bolt->As / kGammaM2 / 1000.0;
    ColumnSpliceCheck c;
    const std::string buckles = bowOf(j, s.section, c);
    const bool bowed = c.e0Y > 0.0 || c.e0Z > 0.0 || c.growZ > 1.0;
    const std::vector<std::string> said = std::move(c.notes);
    c.notes.clear();
    // The bow about the one axis, then about the other: the worst of the two.
    for (const bool strong : {true, false}) {
        ColumnSplice loaded = j;
        const auto more = [](double given, double by) { return std::fabs(given) + by; };
        loaded.momentY = more(j.momentY * c.growY, strong ? c.bowY : 0.0);
        loaded.momentZ = more(j.momentZ * c.growZ, strong ? 0.0 : c.bowZ);
        loaded.shearZ = more(j.shearZ, strong ? c.bowShearZ : 0.0);
        loaded.shearY = more(j.shearY, strong ? 0.0 : c.bowShearY);
        ColumnSpliceCheck one;
        (j.endPlates ? endPlateSplice : coverSplice)(loaded, s, one);
        for (SpliceRow& row : one.rows) keepWorst(c.rows, std::move(row));
        if (strong) {
            c.packFlange = one.packFlange;
            c.packWeb = one.packWeb;
            c.webPlateHeight = one.webPlateHeight;
            c.FvRd = one.FvRd;
            c.betaPack = one.betaPack;
            c.m = one.m;
            c.FtRd = one.FtRd;
            c.clash = one.clash;
            c.notes = std::move(one.notes);
        }
        c.flangeForce = std::max(c.flangeForce, one.flangeForce);
        c.webForce = std::max(c.webForce, one.webForce);
        c.webMoment = std::max(c.webMoment, one.webMoment);
        c.pulled = c.pulled || one.pulled;
        if (!bowed) break;
    }
    for (const SpliceRow& row : c.rows)
        if (row.use > c.use || c.decides.empty()) { c.use = row.use; c.decides = row.name; }
    if (!c.clash.empty()) c.notes.insert(c.notes.begin(), c.clash);
    mustFit(c.clash, c.use, c.decides);
    if (!buckles.empty()) {
        c.use = 99.0;
        c.decides = "the column's own buckling";
        c.notes.push_back(buckles);
    }
    c.notes.insert(c.notes.end(), said.begin(), said.end());
    if (j.length <= 0.0 && j.axial >= 0.0)
        c.notes.push_back("a splice away from a floor: the moments of the column's own buckling (second order) belong to the given ones, or give the column's length");
    return c;
}

}  // namespace ctrl3d::core
