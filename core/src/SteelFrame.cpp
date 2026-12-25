#include "ctrl3d/core/SteelFrame.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <functional>
#include <numeric>

#include "ctrl3d/core/SteelJointModel.h"

namespace ctrl3d::core {

namespace {

constexpr double kPi = 3.14159265358979323846, kE = 210000.0, kG = 81000.0, kGravity = 9.81;

double interpolate(const std::vector<std::pair<double, double>>& table, double x) {
    if (x <= table.front().first) return table.front().second;
    for (std::size_t i = 1; i < table.size(); ++i) {
        const auto& [x0, y0] = table[i - 1];
        const auto& [x1, y1] = table[i];
        if (x <= x1) return y0 + (y1 - y0) * (x - x0) / (x1 - x0);
    }
    return table.back().second;
}

std::string factorText(double value) {
    char out[32];
    std::snprintf(out, sizeof out, "%.3f", value);
    std::string text = out;
    text.erase(text.find_last_not_of('0') + 1);
    if (text.back() == '.') text.pop_back();
    return text;
}

double chiOf(double lambda, double alpha) {
    if (lambda <= 0.2) return 1.0;
    const double phi = 0.5 * (1.0 + alpha * (lambda - 0.2) + lambda * lambda);
    return std::min(1.0, 1.0 / (phi + std::sqrt(phi * phi - lambda * lambda)));
}
double alphaOf(char curve) { return curve == '0' ? 0.13 : curve == 'a' ? 0.21 : curve == 'b' ? 0.34 : curve == 'c' ? 0.49 : 0.76; }

// Everything of one rolled section the checks ask for again and again.
struct Rolled {
    SectionValues v;
    RolledDimensions d;
    double fy = 235.0, eps = 1.0;
    char curveY = 'a', curveZ = 'b', curveLT = 'b';
    double Aeff = 0.0, WeffY = 0.0;  // in pure compression, in bending
};
std::optional<Rolled> rolled(ToolboxKind kind, const std::string& size, const std::string& grade) {
    const bool shape = kind == ToolboxKind::IBeam || kind == ToolboxKind::WideBeamA || kind == ToolboxKind::WideBeamB || kind == ToolboxKind::WideBeamM;
    if (!shape) return std::nullopt;
    const auto v = toolboxSection(kind, size);
    const auto d = rolledDimensions(kind, size);
    const auto pressed = checkMember(kind, size, grade, {.N = 1.0});
    if (!v || !d || !pressed) return std::nullopt;
    Rolled out{*v, *d};
    out.fy = pressed->fy;
    out.eps = std::sqrt(235.0 / out.fy);
    out.curveY = pressed->curveY;
    out.curveZ = pressed->curveZ;
    out.curveLT = d->h / d->b <= 2.0 ? 'b' : 'c';
    out.Aeff = pressed->Aeff;
    out.WeffY = pressed->WeffY;
    return out;
}

// The section with a haunch 'deep' mm under it: its web and flange, the beam's bottom flange left in
// for the stiffness.
FrameSection sectionWith(const Rolled& r, double deep, double tfHaunch, double twHaunch) {
    FrameSection out{r.v.area, r.v.Iy, r.v.Wely, r.v.Wply, r.v.Avz, r.d.h};
    if (deep <= tfHaunch) return out;
    const double web = deep - tfHaunch, af = r.d.b * tfHaunch, aw = web * twHaunch;
    const double zf = -(r.d.h / 2.0 + deep - tfHaunch / 2.0), zw = -(r.d.h / 2.0 + web / 2.0);
    out.A = r.v.area + af + aw;
    const double z0 = (af * zf + aw * zw) / out.A;
    out.I = r.v.Iy + r.v.area * z0 * z0 + af * (zf - z0) * (zf - z0) + aw * web * web / 12.0 + aw * (zw - z0) * (zw - z0) + af * tfHaunch * tfHaunch / 12.0;
    out.h = r.d.h + deep;
    out.W = out.I / std::max(r.d.h / 2.0 - z0, r.d.h / 2.0 + deep + z0);
    out.Wpl = out.W;  // taken elastic
    out.Av = r.v.Avz + aw;
    return out;
}

// The class of the section under N (kN, + presses) with bending about the strong axis (Table 5.2).
int classUnder(const Rolled& r, double N) {
    const double flange = (r.d.b - r.d.tw - 2.0 * r.d.r) / 2.0 / r.d.tf, c = r.d.h - 2.0 * (r.d.tf + r.d.r), web = c / r.d.tw, e = r.eps;
    const int f = flange <= 9.0 * e ? 1 : flange <= 10.0 * e ? 2 : flange <= 14.0 * e ? 3 : 4;
    const double pressed = std::max(N, 0.0) * 1000.0;
    const double a = std::min(1.0, 0.5 * (1.0 + pressed / (c * r.d.tw * r.fy)));
    const double psi = std::min(1.0, 2.0 * pressed / (r.v.area * r.fy) - 1.0);
    const int w = web <= 396.0 * e / (13.0 * a - 1.0) ? 1 : web <= 456.0 * e / (13.0 * a - 1.0) ? 2 : web <= 42.0 * e / (0.67 + 0.33 * psi) ? 3 : 4;
    return std::max(f, w);
}

struct SectionUse {
    double bending = 0.0, MRd = 0.0, shear = 0.0, VRd = 0.0, axial = 0.0, NRd = 0.0;
    int sectionClass = 1;
};
// 6.2.4 to 6.2.10 at one place. N kN + presses, V kN, M kN·m.
SectionUse sectionUse(const Rolled& r, const FrameSection& s, bool haunched, double N, double V, double M) {
    SectionUse out;
    out.VRd = s.Av * r.fy / std::sqrt(3.0) / 1000.0;
    out.shear = std::fabs(V) / out.VRd;
    const double rho = out.shear > 0.5 ? std::pow(2.0 * std::min(out.shear, 1.0) - 1.0, 2.0) : 0.0;
    out.sectionClass = haunched ? 3 : classUnder(r, N);
    const double area = out.sectionClass == 4 && N > 0.0 ? r.Aeff : s.A;
    out.NRd = area * r.fy / 1000.0;
    out.axial = std::fabs(N) / out.NRd;
    if (out.sectionClass <= 2) {
        const double aw = (r.d.h - 2.0 * r.d.tf) * r.d.tw;
        const double Mpl = std::min(s.Wpl, s.Wpl - rho * aw * aw / (4.0 * r.d.tw)) * r.fy / 1e6;
        const double part = std::min(0.5, (r.v.area - 2.0 * r.d.b * r.d.tf) / r.v.area);
        out.MRd = std::min(Mpl, Mpl * (1.0 - out.axial) / (1.0 - 0.5 * part));  // (6.36)
        out.bending = out.MRd > 0.0 ? std::fabs(M) / out.MRd : 99.0;
    } else {
        const double W = out.sectionClass == 4 ? r.WeffY : s.W;
        out.MRd = W * r.fy * (1.0 - rho * s.Av / s.A) / 1e6;
        out.bending = out.axial + std::fabs(M) / out.MRd;
    }
    return out;
}

// What the moments between two holds are like: C1 by their quarter points.
double shapeOf(double most, double quarter, double middle, double three) {
    if (most <= 1e-9) return 1.0;
    const double c1 = 12.5 * most / (2.5 * most + 3.0 * std::fabs(quarter) + 4.0 * std::fabs(middle) + 3.0 * std::fabs(three));
    return std::clamp(c1, 1.0, 2.5);
}

struct Sideways {
    double Mcr = 0.0, lambda = 0.0, chi = 1.0, MbRd = 0.0;
};
// 6.3.2.3 of a rolled I or H section, class 1 or 2 by its plastic modulus, else the elastic one.
Sideways sideways(const Rolled& r, double length, double C1, int sectionClass) {
    Sideways out;
    const double W = sectionClass <= 2 ? r.v.Wply : sectionClass == 3 ? r.v.Wely : r.WeffY;
    const double euler = kPi * kPi * kE * r.v.Iz / (length * length);
    out.Mcr = C1 * euler * std::sqrt(r.v.Iw / r.v.Iz + kG * r.v.It / euler) / 1e6;
    out.lambda = std::sqrt(W * r.fy / (out.Mcr * 1e6));
    if (out.lambda > 0.4) {
        const double l = out.lambda, phi = 0.5 * (1.0 + alphaOf(r.curveLT) * (l - 0.4) + 0.75 * l * l);
        const double chi = std::min({1.0, 1.0 / (phi + std::sqrt(phi * phi - 0.75 * l * l)), 1.0 / (l * l)});
        const double f = std::min(1.0, 1.0 - 0.5 * (1.0 - 1.0 / std::sqrt(C1)) * (1.0 - 2.0 * (l - 0.8) * (l - 0.8)));
        out.chi = std::min({1.0, chi / f, 1.0 / (l * l)});
    }
    out.MbRd = out.chi * W * r.fy / 1e6;
    return out;
}

// The frame laid out: its points from the left base to the right one, what each bar between is.
struct Piece {
    int member = 0;              // 0 left column, 1 left rafter, 2 right rafter, 3 right column
    double from = 0.0, to = 0.0; // mm along the member from its base or its eaves
    double deep = 0.0;           // of the haunch, mm under the rafter, in its middle
    FrameSection section;
};
struct Layout {
    PlaneFrame frame;
    std::vector<Piece> pieces;
    double length = 0.0;         // of a rafter
    double cos = 1.0, sin = 0.0;
    double face = 0.0;           // mm along the rafter to the column's face
    double under = 0.0;          // mm, the column's height to the haunch's underside
    int leftEaves = 0, ridge = 0, rightEaves = 0, leftBracket = -1, rightBracket = -1;
};

double haunchAt(const PortalFrame& f, const Layout& l, double s) {
    double deep = 0.0;
    if (f.haunchDepth > 0.0 && s < l.face + f.haunchLength) deep = f.haunchDepth * std::min(1.0, 1.0 - (s - l.face) / f.haunchLength);
    if (f.ridgeDepth > 0.0 && s > l.length - f.ridgeLength) deep = std::max(deep, f.ridgeDepth * (1.0 - (l.length - s) / f.ridgeLength));
    return deep;
}

// Along a member: every one of 'must', of 'at' those not next to one, none further apart than 'most'.
std::vector<double> steps(std::vector<double> must, const std::vector<double>& at, double length, double most) {
    must.push_back(0.0);
    must.push_back(length);
    std::vector<double> kept;
    const auto take = [&](const std::vector<double>& from, double near) {
        for (const double each : from)
            if (each >= -1e-6 && each <= length + 1e-6 && std::none_of(kept.begin(), kept.end(), [&](double k) { return std::fabs(k - each) <= near; })) kept.push_back(each);
    };
    take(must, 0.5);
    take(at, 25.0);
    std::sort(kept.begin(), kept.end());
    std::vector<double> out{0.0};
    for (std::size_t i = 1; i < kept.size(); ++i) {
        const int n = std::max(1, static_cast<int>(std::ceil((kept[i] - kept[i - 1]) / most - 1e-9)));
        for (int k = 1; k <= n; ++k) out.push_back(kept[i - 1] + (kept[i] - kept[i - 1]) * k / n);
    }
    return out;
}

Layout layOut(const PortalFrame& f, const Rolled& column, const Rolled& rafter, const std::array<std::vector<double>, 2>& onColumn, const std::array<std::vector<double>, 2>& onRafter) {
    Layout l;
    const double slope = f.slope * kPi / 180.0;
    l.cos = std::cos(slope);
    l.sin = std::sin(slope);
    l.length = f.span / 2.0 / l.cos;
    l.face = column.d.h / 2.0 / l.cos;
    l.under = f.eaves + column.d.h / 2.0 * std::tan(slope) - rafter.d.h / 2.0 / l.cos - f.haunchDepth;
    const std::vector<double> up = steps(onColumn[0], onColumn[1], f.eaves, 500.0), along = steps(onRafter[0], onRafter[1], l.length, 500.0);
    const auto node = [&](double x, double y) { l.frame.nodes.push_back({x, y}); };
    const auto piece = [&](int member, double from, double to) {
        Piece p{member, from, to, 0.0, {}};
        const bool isColumn = member == 0 || member == 3;
        p.deep = isColumn ? 0.0 : haunchAt(f, l, (from + to) / 2.0);
        p.section = isColumn ? sectionWith(column, 0.0, 0.0, 0.0) : sectionWith(rafter, p.deep, rafter.d.tf, rafter.d.tw);
        const int a = static_cast<int>(l.pieces.size());
        l.pieces.push_back(p);
        l.frame.bars.push_back({a, a + 1, kE * p.section.A, kE * p.section.I});
    };
    for (std::size_t i = 0; i < up.size(); ++i) {
        node(0.0, up[i]);
        if (i > 0) piece(0, up[i - 1], up[i]);
        if (f.crane.height > 0.0 && std::fabs(up[i] - f.crane.height) < 1.0) l.leftBracket = static_cast<int>(i);
    }
    l.leftEaves = static_cast<int>(l.frame.nodes.size()) - 1;
    for (std::size_t i = 1; i < along.size(); ++i) {
        node(along[i] * l.cos, f.eaves + along[i] * l.sin);
        piece(1, along[i - 1], along[i]);
    }
    l.ridge = static_cast<int>(l.frame.nodes.size()) - 1;
    for (std::size_t i = along.size() - 1; i-- > 0;) {
        node(f.span - along[i] * l.cos, f.eaves + along[i] * l.sin);
        piece(2, along[i + 1], along[i]);
    }
    l.rightEaves = static_cast<int>(l.frame.nodes.size()) - 1;
    for (std::size_t i = up.size() - 1; i-- > 0;) {
        node(f.span, up[i]);
        piece(3, up[i + 1], up[i]);
        if (f.crane.height > 0.0 && std::fabs(up[i] - f.crane.height) < 1.0) l.rightBracket = static_cast<int>(l.frame.nodes.size()) - 1;
    }
    for (FrameNode* base : {&l.frame.nodes.front(), &l.frame.nodes.back()}) {
        base->holdX = base->holdY = true;
        base->holdTurn = f.fixedBase;
    }
    return l;
}

// How much of the stretch a..b lies in from..to, 0 to 1.
double part(double a, double b, double from, double to) { return std::max(0.0, std::min(b, to) - std::max(a, from)) / (b - a); }

struct Action {
    std::string symbol, text;
    FrameLoad load;
    double chord = 0.0;          // kN pressing the rafters by the ridge, as chords of the roof's girder
    double foot = 0.0;           // kN along the hall at the columns' feet
    double psi = 0.0;            // ψ0
};

}  // namespace

WindPressure windPressure(double vb, int terrain, double height) {
    static const std::array<std::array<double, 2>, 5> table = {{{0.003, 1.0}, {0.01, 1.0}, {0.05, 2.0}, {0.3, 5.0}, {1.0, 10.0}}};
    const auto [z0, zmin] = table[static_cast<std::size_t>(std::clamp(terrain, 0, 4))];
    const double z = std::clamp(height / 1000.0, zmin, 200.0);
    WindPressure out;
    out.vb = vb;
    out.cr = 0.19 * std::pow(z0 / 0.05, 0.07) * std::log(z / z0);
    out.vm = out.cr * vb;
    out.Iv = 1.0 / std::log(z / z0);
    out.qb = 0.5 * 1.25 * vb * vb / 1000.0;
    out.qp = (1.0 + 7.0 * out.Iv) * 0.5 * 1.25 * out.vm * out.vm / 1000.0;
    return out;
}

double snowShape(double slope) { return slope <= 30.0 ? 0.8 : slope < 60.0 ? 0.8 * (60.0 - slope) / 30.0 : 0.0; }

RoofPressure duopitchAcross(double slope) {
    // F G H I J
    if (slope < 5.0) return {{-1.8, -1.2, -0.7, -0.2, -0.2}, {-1.8, -1.2, -0.7, 0.2, 0.2}};
    const std::array<double, 5> at = {5.0, 15.0, 30.0, 45.0, 60.0};
    const std::array<std::array<double, 5>, 5> low = {{{-1.7, -1.2, -0.6, -0.6, -0.6}, {-0.9, -0.8, -0.3, -0.4, -1.0}, {-0.5, -0.5, -0.2, -0.4, -0.5}, {0.0, 0.0, 0.0, -0.2, -0.3}, {0.7, 0.7, 0.7, -0.2, -0.3}}};
    const std::array<std::array<double, 5>, 5> high = {{{0.0, 0.0, 0.0, -0.6, 0.2}, {0.2, 0.2, 0.2, 0.0, 0.0}, {0.7, 0.7, 0.4, 0.0, 0.0}, {0.7, 0.7, 0.6, 0.0, 0.0}, {0.7, 0.7, 0.7, -0.2, -0.3}}};
    RoofPressure out;
    for (std::size_t zone = 0; zone < 5; ++zone) {
        std::vector<std::pair<double, double>> l, h;
        for (std::size_t i = 0; i < at.size(); ++i) {
            l.push_back({at[i], low[i][zone]});
            h.push_back({at[i], high[i][zone]});
        }
        out.low[zone] = interpolate(l, slope);
        out.high[zone] = interpolate(h, slope);
    }
    return out;
}

std::array<double, 4> duopitchAlong(double slope) {
    if (slope < 5.0) return {-1.8, -1.2, -0.7, -0.2};
    std::array<double, 4> out{};
    const std::array<std::vector<std::pair<double, double>>, 4> table = {{{{5, -1.6}, {15, -1.3}, {30, -1.1}, {45, -1.1}, {60, -1.1}},
                                                                          {{5, -1.3}, {15, -1.3}, {30, -1.4}, {45, -1.4}, {60, -1.2}},
                                                                          {{5, -0.7}, {15, -0.6}, {30, -0.8}, {45, -0.9}, {60, -0.8}},
                                                                          {{5, -0.6}, {15, -0.5}, {30, -0.5}, {45, -0.5}, {60, -0.5}}}};
    for (std::size_t i = 0; i < 4; ++i) out[i] = interpolate(table[i], slope);
    return out;
}

std::optional<PortalCheck> checkPortal(const PortalFrame& f) {
    const auto column = rolled(f.columnKind, f.columnSize, f.grade), rafter = rolled(f.rafterKind, f.rafterSize, f.grade);
    if (!column || !rafter || f.span < 3000.0 || f.eaves < 1500.0 || f.slope < 0.0 || f.slope > 45.0 || f.spacing < 500.0 || f.bays < 1 || f.purlins < 300.0 ||
        f.flyEvery < 0 || f.columnHolds < 0 || f.haunchDepth < 0.0 || (f.haunchDepth > 0.0 && f.haunchLength < f.haunchDepth) || f.ridgeDepth < 0.0 ||
        (f.ridgeDepth > 0.0 && f.ridgeLength < f.ridgeDepth) || f.heat < 0.0 || f.quake.ground < 0.0 || f.swayLimit <= 0.0 || f.sagLimit <= 0.0) return std::nullopt;
    PortalCheck c;
    const double slope = f.slope * kPi / 180.0, rafterLength = f.span / 2.0 / std::cos(slope);
    if ((f.haunchDepth > 0.0 ? f.haunchLength : 0.0) + (f.ridgeDepth > 0.0 ? f.ridgeLength : 0.0) + column->d.h > rafterLength) return std::nullopt;
    if (f.crane.height < 0.0 || f.crane.height >= f.eaves) return std::nullopt;
    c.height = f.eaves + f.span / 2.0 * std::tan(slope);
    c.pressure = windPressure(f.wind, f.terrain, c.height);
    c.snowOnRoof = snowShape(f.slope) * f.exposure * f.snow;
    const VehicleForce vehicle = vehicleForce(f.vehicle);
    if (f.building.where > 0 && f.snow > 0.0) c.drift = snowDrift(f.building, f.building.where < 3 ? f.span : f.bays * f.spacing, f.slope, f.snow);
    // Seen from behind the frame is the same unless something stands on one of its sides.
    const bool lopsided = c.lopsided = f.crane.height > 0.0 || (c.drift && f.building.where < 3);

    // The purlins from the eaves up to the ridge at even distances no larger than asked for.
    const double first = std::min(150.0, rafterLength / 10.0), last = rafterLength - std::min(150.0, rafterLength / 10.0);
    const int spaces = std::max(1, static_cast<int>(std::ceil((last - first) / f.purlins - 1e-6)));
    const double pitch = (last - first) / spaces;
    for (int i = 0; i <= spaces; ++i) c.purlinsAt.push_back(first + pitch * i);

    Layout probe = layOut(f, *column, *rafter, {}, {});
    if (probe.under < 1000.0) return std::nullopt;
    const double faceAt = probe.face, haunchEnd = f.haunchDepth > 0.0 ? faceAt + f.haunchLength : faceAt, ridgeStart = f.ridgeDepth > 0.0 ? rafterLength - f.ridgeLength : rafterLength;
    // The fly braces hang on purlins: the ones nearest to the haunches' ends, and every so many between.
    const auto purlinAt = [&](int i) { return c.purlinsAt[static_cast<std::size_t>(i)]; };
    const auto nearest = [&](double s) { return std::clamp(static_cast<int>(std::lround((s - first) / pitch)), 0, spaces); };
    int early = haunchEnd > faceAt ? nearest(haunchEnd) : 0, late = ridgeStart < rafterLength ? nearest(ridgeStart) : spaces;
    // Not where the haunch's stiffeners stand: the brace would run into them.
    if (haunchEnd > faceAt && early < spaces && std::fabs(purlinAt(early) - haunchEnd) < 150.0) ++early;
    if (ridgeStart < rafterLength && late > 0 && std::fabs(purlinAt(late) - ridgeStart) < 150.0) --late;
    if (haunchEnd > faceAt && purlinAt(early) > faceAt + 100.0) c.flyAt.push_back(early);
    if (f.flyEvery > 0)
        for (int i = f.flyEvery; i < spaces; i += f.flyEvery)
            if (i > early && i < late && purlinAt(i) > faceAt + 100.0) c.flyAt.push_back(i);
    if (ridgeStart < rafterLength && late > early && purlinAt(late) < rafterLength - 100.0) c.flyAt.push_back(late);
    c.holdsRafter = {faceAt};
    for (const int i : c.flyAt) c.holdsRafter.push_back(purlinAt(i));
    c.holdsRafter.push_back(rafterLength);
    c.flyForce.assign(c.flyAt.size(), 0.0);
    c.holdForce.assign(static_cast<std::size_t>(f.columnHolds + 1), 0.0);
    for (int i = 0; i <= f.columnHolds + 1; ++i) c.holdsColumn.push_back(probe.under * i / (f.columnHolds + 1));

    // The wind's zones, on the plan from the windward eaves.
    const double hall = f.bays * f.spacing, eAcross = std::min(hall, 2.0 * c.height), eAlong = std::min(f.span, 2.0 * c.height);
    std::vector<double> between = c.purlinsAt, onColumn = c.holdsColumn;
    for (const double plan : {eAcross / 10.0, eAcross / 2.0, f.span / 2.0 - eAcross / 10.0, f.span / 2.0 - (eAcross / 2.0 - f.span / 2.0), eAlong / 4.0}) between.push_back(plan / std::cos(slope));
    for (const auto& [from, to] : std::vector<std::pair<double, double>>{{faceAt, haunchEnd}, {ridgeStart, rafterLength}})
        for (int i = 1; i < 6; ++i)
            if (to > from + 1.0) between.push_back(from + (to - from) * i / 6.0);
    if (f.crane.height > 0.0) onColumn.push_back(f.crane.height);
    if (vehicle.force > 0.0) onColumn.push_back(std::min(vehicle.height, 0.8 * probe.under));
    if (c.drift && f.building.where < 3 && c.drift->length < f.span) between.push_back(std::min(c.drift->length, f.span - c.drift->length) / std::cos(slope));
    const Layout plain = layOut(f, *column, *rafter, {onColumn, {}}, {c.holdsRafter, between});
    if (f.crane.height > 0.0 && (plain.leftBracket < 0 || plain.rightBracket < 0)) return std::nullopt;

    // --- The actions -------------------------------------------------------------------------
    const std::size_t count = plain.pieces.size();
    const double B = f.spacing / 1000.0;  // kN/m² × m = N/mm
    const auto each = [&](const std::function<std::array<double, 2>(const Piece&)>& q) {
        FrameLoad load = plain.frame.noLoad();
        for (std::size_t i = 0; i < count; ++i) load.bars[i] = q(plain.pieces[i]);
        return load;
    };
    const auto isRafter = [](const Piece& p) { return p.member == 1 || p.member == 2; };
    std::vector<Action> dead, snow, wind, crane, heat, quake, hits;
    double weight = 0.0;
    dead.push_back({"G", "the frame itself with a tenth more for its plates and bolts, the roof and the walls", each([&](const Piece& p) {
                        const double own = p.section.A * 7.85e-6 * kGravity * 1.1;
                        weight += own * (std::fabs(p.to - p.from)) / 1000.0;
                        return std::array<double, 2>{0.0, -own - (isRafter(p) ? f.roof : f.wall) * B};
                    })});
    c.ownWeight = weight;
    const Action services{"Gs", "what hangs under the roof", each([&](const Piece& p) { return std::array<double, 2>{0.0, isRafter(p) ? -f.services * B : 0.0}; })};
    const Action imposed{"Q", "people on the roof, category H", each([&](const Piece& p) { return std::array<double, 2>{0.0, isRafter(p) ? -f.imposed * B * plain.cos : 0.0}; })};
    const auto snowed = [&](double left, double right) {
        return each([&](const Piece& p) { return std::array<double, 2>{0.0, isRafter(p) ? -(p.member == 1 ? left : right) * c.snowOnRoof * B * plain.cos : 0.0}; });
    };
    if (c.snowOnRoof > 0.0) {
        snow.push_back({"S1", "snow over the whole roof", snowed(1.0, 1.0)});
        snow.push_back({"S2", "snow drifted off the left side", snowed(0.5, 1.0)});
        snow.push_back({"S3", "snow drifted off the right side", snowed(1.0, 0.5)});
        if (c.drift) {
            // By a wall it falls away over the frame; at a gable all of a frame's strip has it alike. The
            // frame in the gable has half a strip, but the one with the most.
            const double strip = std::max(c.drift->mean(0.5 * f.spacing, 1.5 * f.spacing), 0.5 * c.drift->mean(0.0, 0.5 * f.spacing));
            snow.push_back({"S4", "snow drifted against the higher building", each([&](const Piece& p) {
                                if (!isRafter(p)) return std::array<double, 2>{0.0, 0.0};
                                const double plan = (p.from + p.to) / 2.0 * plain.cos, wide = std::fabs(p.to - p.from) * plain.cos / 2.0;
                                const double x = (p.member == 1) == (f.building.where == 1) ? plan : f.span - plan;
                                const double mu = f.building.where < 3 ? c.drift->mean(x - wide, x + wide) : strip;
                                return std::array<double, 2>{0.0, -mu * f.exposure * f.snow * B * plain.cos};
                            })});
        }
        for (Action& each1 : snow) each1.psi = f.snowFactor(0);
    }
    // The first frame behind the gable has the most of the edge zones: what of its strip lies in them.
    const double from = 0.5 * f.spacing, to = 1.5 * f.spacing;
    const double corner = part(from, to, 0.0, eAcross / 4.0);  // F at the eaves, the wind across
    const auto pressed = [&](const Piece& p, double cp) {
        const double w = cp * c.pressure.qp * B;  // + pushes the surface inwards
        switch (p.member) {
            case 0: return std::array<double, 2>{w, 0.0};
            case 1: return std::array<double, 2>{w * plain.sin, -w * plain.cos};
            case 2: return std::array<double, 2>{-w * plain.sin, -w * plain.cos};
            default: return std::array<double, 2>{-w, 0.0};
        }
    };
    if (f.wind > 0.0) {
        const double hd = c.height / f.span;
        const double D = interpolate({{0.25, 0.7}, {1.0, 0.8}}, hd), E = interpolate({{0.25, -0.3}, {1.0, -0.5}, {5.0, -0.7}}, hd);
        const RoofPressure roof = duopitchAcross(f.slope);
        const bool flat = f.slope < 5.0;
        for (const bool left : {true, false}) {
            if (!left && !lopsided) continue;
            for (const bool near : {false, true}) {
                if (flat && near) continue;
                if (!flat && near && roof.low[1] == roof.high[1] && roof.low[2] == roof.high[2]) continue;
                for (const bool far : {false, true}) {
                    for (const bool blown : {true, false}) {
                        const double inside = blown ? f.insidePressure : f.insideSuction;
                        const auto& a = near ? roof.high : roof.low;
                        const auto& b = far ? roof.high : roof.low;
                        FrameLoad load = each([&](const Piece& p) {
                            if (p.member == 0 || p.member == 3) return pressed(p, ((p.member == 0) == left ? D : E) - inside);
                            const double plan = (p.from + p.to) / 2.0 * plain.cos;  // from its own eaves
                            const bool windward = (p.member == 1) == left;
                            const double way = windward ? plan : f.span - plan;
                            double cp = 0.0;
                            if (flat) {
                                cp = way < eAcross / 10.0 ? corner * b[0] + (1.0 - corner) * b[1] : way < eAcross / 2.0 ? b[2] : b[3];
                            } else if (windward) {
                                cp = way < eAcross / 10.0 ? corner * a[0] + (1.0 - corner) * a[1] : a[2];
                            } else {
                                cp = way < f.span / 2.0 + eAcross / 10.0 ? b[4] : b[3];
                            }
                            return pressed(p, cp - inside);
                        });
                        const std::string words = std::string("wind from the ") + (left ? "left" : "right") + ": the roof's near side " + (near ? "pressed" : "sucked") + ", its far side " + (far ? "pressed" : "sucked") + ", " + (blown ? "pressure" : "suction") + " inside";
                        wind.push_back({"W" + std::to_string(wind.size() + 1), words, std::move(load)});
                    }
                }
            }
        }
        // Along the ridge.
        const auto along = duopitchAlong(f.slope);
        const double A = part(from, to, 0.0, eAlong / 5.0), BB = part(from, to, eAlong / 5.0, eAlong), CC = 1.0 - A - BB;
        const double wall = -1.2 * A - 0.8 * BB - 0.5 * CC;
        const double edge = part(from, to, 0.0, eAlong / 10.0), next = part(from, to, eAlong / 10.0, eAlong / 2.0), rest = 1.0 - edge - next;
        for (const bool blown : {true, false}) {
            const double inside = blown ? f.insidePressure : f.insideSuction;
            FrameLoad load = each([&](const Piece& p) {
                if (!isRafter(p)) return pressed(p, wall - inside);
                const double plan = (p.from + p.to) / 2.0 * plain.cos;
                return pressed(p, edge * (plan < eAlong / 4.0 ? along[0] : along[1]) + next * along[2] + rest * along[3] - inside);
            });
            const std::string words = std::string("wind along the ridge, ") + (blown ? "pressure" : "suction") + " inside";
            wind.push_back({"W" + std::to_string(wind.size() + 1), words, load});
            if (f.bracedColumn <= 0.0 && f.bracedRafter <= 0.0 && f.bracedFoot <= 0.0) continue;
            // In a braced bay: the frame the wind comes to is pulled up at its columns while its
            // rafters are pressed, the next one the other way round.
            for (const double way : {1.0, -1.0}) {
                FrameLoad more = load;
                for (const int node : {plain.leftEaves, plain.rightEaves}) more.nodes[static_cast<std::size_t>(node)][1] += way * f.bracedColumn * 1000.0;
                wind.push_back({"W" + std::to_string(wind.size() + 1), words + (way > 0.0 ? ", the bracing lifting the columns" : ", the bracing pressing the columns"), std::move(more), way * f.bracedRafter, way > 0.0 ? f.bracedFoot : 0.0});
            }
        }
    }
    if (f.crane.height > 0.0 && (f.crane.most != 0.0 || f.crane.across != 0.0)) {
        for (const bool crabLeft : {true, false}) {
            for (const double way : {1.0, -1.0}) {
                FrameLoad load = plain.frame.noLoad();
                const double l = (crabLeft ? f.crane.most : f.crane.least) * 1000.0, r = (crabLeft ? f.crane.least : f.crane.most) * 1000.0, h = f.crane.across * 1000.0 * way;
                // Off the axis towards the hall: the left column is turned clockwise.
                const double lift = f.crane.height2 > 0.0 ? f.crane.height2 - f.crane.height : 0.0;
                load.nodes[static_cast<std::size_t>(plain.leftBracket)] = {h, -l, -l * f.crane.off - h * lift};
                load.nodes[static_cast<std::size_t>(plain.rightBracket)] = {h, -r, r * f.crane.off - h * lift};
                crane.push_back({"C" + std::to_string(crane.size() + 1), std::string("crane, its crab at the ") + (crabLeft ? "left" : "right") + " column, pushing to the " + (way > 0.0 ? "right" : "left"), std::move(load)});
            }
        }
    }
    for (Action& a : wind) a.psi = f.psiWind;
    for (Action& a : crane) a.psi = f.psiCrane;
    // --- Temperature -------------------------------------------------------------------------
    if (f.heat > 0.0) {
        for (const double way : {1.0, -1.0}) {
            FrameLoad load = plain.frame.noLoad();
            load.heat.assign(count, way * kSteelStretch * f.heat);
            heat.push_back({"T" + std::to_string(heat.size() + 1), way > 0.0 ? "the frame warmer than when it was put up" : "the frame colder than when it was put up", std::move(load), 0.0, 0.0, f.psiHeat});
        }
    }
    // --- An earthquake: lateral forces by the frame's own shape as it sways (4.3.3.2) --------------
    if (f.quake.ground > 0.0) {
        c.spectrum = quakeSpectrum(f.quake);
        std::vector<double> weighs(count);   // N/mm of each bar
        FrameLoad level = plain.frame.noLoad();
        for (std::size_t i = 0; i < count; ++i) {
            weighs[i] = -dead[0].load.bars[i][1] - services.load.bars[i][1] - (snow.empty() ? 0.0 : f.snowFactor(2) * snow[0].load.bars[i][1]);
            level.bars[i] = {weighs[i], 0.0};
        }
        const auto sways = plain.frame.solve(level);
        if (!sways) return std::nullopt;
        double wu = 0.0, wuu = 0.0, all = 0.0;
        const auto moveOf = [&](std::size_t i) { return (sways->moves[i][0] + sways->moves[i + 1][0]) / 2.0; };
        for (std::size_t i = 0; i < count; ++i) {
            const double w = weighs[i] * std::fabs(plain.pieces[i].to - plain.pieces[i].from), u = moveOf(i);
            wu += w * u, wuu += w * u * u, all += w;
        }
        c.period = 2.0 * kPi * std::sqrt(wuu / (kGravity * 1000.0 * wu));
        // 4.3.3.2.4: what the hall's twist adds to a frame off its middle; this one stands a bay from the gable.
        c.quakeShare = 1.0 + 0.6 * std::max(0.0, 0.5 - 1.0 / f.bays);
        c.quakeWeight = all / 1000.0;
        c.quakeForce = c.spectrum.design(c.period) * c.quakeWeight * c.quakeShare;
        FrameLoad push = plain.frame.noLoad();
        for (std::size_t i = 0; i < count; ++i) push.bars[i] = {c.quakeForce * 1000.0 * weighs[i] * moveOf(i) / wu, 0.0};
        const auto moved = plain.frame.solve(push);
        if (!moved) return std::nullopt;
        c.quakeDrift = (f.quake.importance >= 2 ? 0.4 : 0.5) * c.spectrum.q * std::fabs(moved->moves[static_cast<std::size_t>(plain.leftEaves)][0]);
        c.useQuakeDrift = c.quakeDrift / (0.0075 * f.eaves);   // 4.4.3.2: cladding that gives
        const bool both = f.quakeColumn > 0.0 || f.quakeRafter > 0.0;
        const auto shake = [&](double across, double along, const std::string& text) {
            FrameLoad load = plain.frame.noLoad();
            load.add(push, across);
            for (const int node : {plain.leftEaves, plain.rightEaves}) load.nodes[static_cast<std::size_t>(node)][1] += along * f.quakeColumn * 1000.0;
            quake.push_back({"E" + std::to_string(quake.size() + 1), text, std::move(load), std::fabs(along) * f.quakeRafter, along > 0.0 ? along * f.quakeColumn * f.spacing / f.eaves : 0.0});
        };
        for (const double way : {1.0, -1.0}) {
            if (way < 0.0 && !lopsided) continue;
            const std::string where = way > 0.0 ? "to the right" : "to the left";
            if (!both) shake(way, 0.0, "an earthquake across the hall, " + where);
            else for (const double along : {0.3, -0.3}) shake(way, along, "an earthquake across the hall, " + where + ", with 0.3 of the one along it, " + (along > 0.0 ? "lifting the columns" : "pressing the columns"));
        }
        if (both)
            for (const double along : {1.0, -1.0}) shake(0.3, along, std::string("an earthquake along the hall with 0.3 of the one across it, ") + (along > 0.0 ? "lifting the columns" : "pressing the columns"));
    }
    // --- A vehicle into a column -----------------------------------------------------------------
    double hitAt = 0.0;
    if (vehicle.force > 0.0) {
        hitAt = std::min(vehicle.height, 0.8 * probe.under);
        for (const bool left : {true, false}) {
            if (!left && !lopsided) continue;
            int node = -1;
            for (std::size_t i = 0; i < plain.frame.nodes.size(); ++i)
                if (std::fabs(plain.frame.nodes[i].x - (left ? 0.0 : f.span)) < 1.0 && std::fabs(plain.frame.nodes[i].y - hitAt) < 30.0) node = static_cast<int>(i);
            if (node < 0) return std::nullopt;
            for (const double way : {1.0, -1.0}) {
                FrameLoad load = plain.frame.noLoad();
                load.nodes[static_cast<std::size_t>(node)][0] = way * vehicle.force * 1000.0;
                hits.push_back({"A" + std::to_string(hits.size() + 1), std::string("a vehicle into the ") + (left ? "left" : "right") + " column, from " + ((way > 0.0) == left ? "outside" : "inside"), std::move(load)});
            }
        }
        // Along the hall the column spans from its foot to where it is first held.
        const double held = c.holdsColumn[1];
        c.hitMoment = vehicle.force * hitAt * std::max(held - hitAt, 0.0) / held / 1000.0;
        c.hitFoot = vehicle.force * std::max(held - hitAt, 0.0) / held;
        hits.push_back({"A" + std::to_string(hits.size() + 1), "a vehicle into a column along the hall", plain.frame.noLoad(), 0.0, c.hitFoot});
    }
    c.cases.push_back({dead[0].symbol, dead[0].text});
    if (f.services > 0.0) c.cases.push_back({services.symbol, services.text});
    if (f.imposed > 0.0) c.cases.push_back({imposed.symbol, imposed.text});
    for (const auto* group : {&snow, &wind, &crane, &heat, &quake, &hits})
        for (const Action& a : *group) c.cases.push_back({a.symbol, a.text});

    // --- The combinations, (6.10) and the characteristic ones ----------------------------------
    struct Mix {
        std::vector<std::pair<double, const Action*>> parts;
        bool service = false, light = false, accident = false, along = false;
    };
    std::vector<Mix> mixes;
    for (const bool service : {false, true}) {
        const double gQ = service ? 1.0 : f.gammaQ, gC = service ? 1.0 : f.gammaCrane;
        std::vector<Mix> base;
        Mix heavy{{{service ? 1.0 : f.gammaG, &dead[0]}}, service, false};
        if (f.services > 0.0) heavy.parts.push_back({service ? 1.0 : f.gammaG, &services});
        const auto with = [](Mix mix, std::initializer_list<std::pair<double, const Action*>> more) {
            for (const auto& [factor, action] : more)
                if (factor > 0.0) mix.parts.push_back({factor, action});
            return mix;
        };
        if (f.imposed > 0.0) mixes.push_back(with(heavy, {{gQ, &imposed}}));
        if (snow.empty() && wind.empty()) base.push_back(heavy);
        for (const Action& s : snow) base.push_back(with(heavy, {{gQ, &s}}));
        for (const Action& w : wind) {
            base.push_back(with(heavy, {{gQ, &w}}));
            for (const Action& s : snow) {
                base.push_back(with(heavy, {{gQ, &s}, {gQ * f.psiWind, &w}}));
                base.push_back(with(heavy, {{gQ, &w}, {gQ * f.snowFactor(0), &s}}));
            }
            base.push_back(with(Mix{{{service ? 1.0 : f.gammaGinf, &dead[0]}}, service, true}, {{gQ, &w}}));
        }
        for (const Mix& mix : base) {
            mixes.push_back(mix);
            for (const Action& each1 : crane)
                if (!mix.light) mixes.push_back(with(mix, {{gC * f.psiCrane, &each1}}));
        }
        if (f.psiCrane < 1.0)
            for (const Action& each1 : crane) mixes.push_back(with(heavy, {{gC, &each1}}));
    }
    // (6.11), (6.12): everything as it is, the snow or the wind that is there more often.
    {
        Mix plainly{{{1.0, &dead[0]}}, false, false, true};
        if (f.services > 0.0) plainly.parts.push_back({1.0, &services});
        const Action* const lies = snow.empty() ? nullptr : &snow.back();   // the drifted one where there is one
        const auto more = [&](Mix mix, double factor, const Action* action) {
            if (action != nullptr && factor > 0.0) mix.parts.push_back({factor, action});
            return mix;
        };
        for (const Action& e : quake) mixes.push_back(more(more(plainly, f.snowFactor(2), lies), 1.0, &e));
        for (const Action& a : hits) {
            const bool along = &a == &hits.back();
            Mix one = more(more(plainly, f.snowFactor(1), lies), 1.0, &a);
            one.along = along;
            mixes.push_back(one);
            for (const Action& w : wind) {
                Mix windy = more(more(more(plainly, 0.2, &w), f.snowFactor(2), lies), 1.0, &a);
                windy.along = along;
                mixes.push_back(windy);
            }
        }
    }

    // --- The imperfect frames, leaning and bowed one way and the other -------------------------
    const double alphaH = std::clamp(2.0 / std::sqrt(f.eaves / 1000.0), 2.0 / 3.0, 1.0), alphaM = std::sqrt(0.75);
    c.sway0 = alphaH * alphaM / 200.0;
    const auto bowOf = [](char curve) { return curve == '0' ? 350.0 : curve == 'a' ? 300.0 : curve == 'b' ? 250.0 : curve == 'c' ? 200.0 : 150.0; };
    c.bowColumn = f.eaves / bowOf(column->curveY);
    c.bowRafter = rafterLength / bowOf(rafter->curveY);
    const auto leaning = [&](double way, bool down) {
        PlaneFrame out = plain.frame;
        for (std::size_t i = 0; i < out.nodes.size(); ++i) {
            FrameNode& n = out.nodes[i];
            const int at = static_cast<int>(i);
            const double lean = c.sway0 * std::min(n.y, f.eaves);
            if (at <= plain.leftEaves || at >= plain.rightEaves) {
                const double t = n.y / f.eaves;
                n.x += way * (lean + 4.0 * c.bowColumn * t * (1.0 - t));
            } else {
                const double t = (at <= plain.ridge ? n.x : f.span - n.x) / (f.span / 2.0);
                n.x += way * lean;
                n.y += (down ? -4.0 : 4.0) * c.bowRafter * t * (1.0 - t);
            }
        }
        return out;
    };
    const std::array<PlaneFrame, 4> imperfect = {leaning(1.0, true), leaning(-1.0, true), leaning(1.0, false), leaning(-1.0, false)};

    struct Pressed {
        double load = 0.0;
        int combination = -1;
        FrameResult state;
    };
    std::vector<Pressed> pressedMost;
    std::vector<int> mixOf, alongHits;   // of each combination
    const auto work = [&](std::size_t which) {
        const Mix& mix = mixes[which];
        FrameLoad load = plain.frame.noLoad();
        FrameCombination out;
        out.service = mix.service;
        out.accident = mix.accident;
        for (const auto& [factor, action] : mix.parts) {
            load.add(action->load, factor);
            out.name += (out.name.empty() ? "" : " + ") + (factor == 1.0 ? std::string() : factorText(factor) + " ") + action->symbol;
        }
        const std::string name = out.name;
        double chord = 0.0;
        for (const auto& [factor, action] : mix.parts) chord += factor * action->chord, out.foot += factor * action->foot;
        for (int side = 0; side < (mix.service ? 1 : 2); ++side) {
            const PlaneFrame& frame = mix.service ? plain.frame : imperfect[static_cast<std::size_t>(side + (mix.light ? 2 : 0))];
            const auto result = frame.solve(load, true);
            if (!result) {
                c.refuses = "the frame buckles under " + name;
                c.worst = 99.0;
                c.decides = c.refuses;
                return false;
            }
            FrameCombination one = out;
            one.name = name + (mix.service ? "" : side == 0 ? " +φ" : " -φ");
            for (std::size_t i = 0; i < count; ++i) {
                const Piece& p = plain.pieces[i];
                for (std::size_t end = 0; end < 2; ++end) {
                    const BarEnd& e = result->bars[i][end];
                    const FrameNode& n = plain.frame.nodes[i + end];
                    const double s = end == 0 ? p.from : p.to, off = 1.0 - s / rafterLength;
                    one.stations.push_back({n.x, n.y, s, e.N / 1000.0 + (isRafter(p) ? chord * (1.0 - off * off) : 0.0), e.V / 1000.0, e.M / 1e6});
                    one.moved.push_back({result->moves[i + end][0], result->moves[i + end][1]});
                }
            }
            const auto& l = result->reactions.front();
            const auto& r = result->reactions.back();
            one.baseLeft = {l[0] / 1000.0, l[1] / 1000.0, l[2] / 1e6};
            one.baseRight = {-r[0] / 1000.0, r[1] / 1000.0, -r[2] / 1e6};
            one.sway = std::max(std::fabs(result->moves[static_cast<std::size_t>(plain.leftEaves)][0]), std::fabs(result->moves[static_cast<std::size_t>(plain.rightEaves)][0]));
            one.sag = -result->moves[static_cast<std::size_t>(plain.ridge)][1];
            const int number = static_cast<int>(c.combinations.size());
            if (!mix.service && side == 0) {
                const double sum = l[1] + r[1];
                if (sum > 0.0) {
                    // The sideways load belongs to it too, but it is the pressed bars that buckle.
                    if (pressedMost.size() < 10) {
                        pressedMost.push_back({sum, number, *result});
                    } else {
                        auto least = std::min_element(pressedMost.begin(), pressedMost.end(), [](const Pressed& a, const Pressed& b) { return a.load < b.load; });
                        if (sum > least->load) *least = {sum, number, *result};
                    }
                }
            }
            if (mix.along) alongHits.push_back(number);
            mixOf.push_back(static_cast<int>(which));
            c.combinations.push_back(std::move(one));
        }
        return true;
    };
    for (std::size_t i = 0; i < mixes.size(); ++i)
        if (!work(i)) return c;
    if (!heat.empty()) {
        // The temperature goes with what each place is pressed and bent the most by, one way and the other.
        std::vector<int> chosen;
        const auto choose = [&](const std::function<double(const FrameCombination&)>& of, bool service) {
            int low = -1, high = -1;
            for (std::size_t i = 0; i < c.combinations.size(); ++i) {
                const FrameCombination& k = c.combinations[i];
                if (k.service != service || k.accident) continue;
                if (low < 0 || of(k) < of(c.combinations[static_cast<std::size_t>(low)])) low = static_cast<int>(i);
                if (high < 0 || of(k) > of(c.combinations[static_cast<std::size_t>(high)])) high = static_cast<int>(i);
            }
            for (const int each1 : {low, high})
                if (each1 >= 0 && std::find(chosen.begin(), chosen.end(), mixOf[static_cast<std::size_t>(each1)]) == chosen.end()) chosen.push_back(mixOf[static_cast<std::size_t>(each1)]);
        };
        choose([](const FrameCombination& k) { return k.sway; }, true);
        choose([](const FrameCombination& k) { return k.sag; }, true);
        for (std::size_t at = 0; at < 2 * count; at += std::max<std::size_t>(1, count / 12)) choose([&](const FrameCombination& k) { return k.stations[at].M; }, false);
        for (const std::size_t at : {std::size_t{0}, count, 2 * count - 1}) choose([&](const FrameCombination& k) { return k.stations[at].N; }, false);
        choose([](const FrameCombination& k) { return k.baseLeft[0]; }, false);
        choose([](const FrameCombination& k) { return k.baseRight[0]; }, false);
        const std::size_t before = mixes.size();
        for (const int which : chosen)
            for (const Action& t : heat) {
                const Mix was = mixes[static_cast<std::size_t>(which)];
                const double gQ = was.service ? 1.0 : f.gammaQ;
                Mix beside = was, leads = was;
                beside.parts.push_back({gQ * f.psiHeat, &t});
                leads.parts.clear();
                for (const auto& [factor, action] : was.parts) {
                    const bool dead1 = action == &dead[0] || action == &services;
                    const double less = dead1 ? factor : std::min(factor, gQ * action->psi);
                    if (less > 0.0) leads.parts.push_back({less, action});
                }
                leads.parts.push_back({gQ, &t});
                mixes.push_back(std::move(beside)), mixes.push_back(std::move(leads));
            }
        for (std::size_t i = before; i < mixes.size(); ++i)
            if (!work(i)) return c;
    }
    for (const Pressed& p : pressedMost) {
        const double alpha = plain.frame.buckling(p.state, 200.0).value_or(200.0);
        c.combinations[static_cast<std::size_t>(p.combination)].alphaCr = alpha;
        if (c.alphaCr == 0.0 || alpha < c.alphaCr) {
            c.alphaCr = alpha;
            c.alphaCombination = p.combination;
        }
    }

    // --- The members ---------------------------------------------------------------------------
    c.column.name = "Column";
    c.rafter.name = "Rafter";
    const auto note = [](FrameMemberCheck& m, const char* name, double acting, double resistance, const char* unit, double use, const char* clause, int combination, double at) {
        auto row = std::find_if(m.uses.begin(), m.uses.end(), [&](const FrameUse& u) { return u.name == name; });
        if (row == m.uses.end()) {
            m.uses.push_back({name, 0.0, 0.0, unit, -1.0, clause, -1, 0.0});
            row = std::prev(m.uses.end());
        }
        if (use > row->use) *row = {name, std::fabs(acting), resistance, unit, use, clause, combination, at};
        const bool most = use > m.worst;
        m.worst = std::max(m.worst, use);
        return most;
    };
    std::vector<std::array<std::size_t, 2>> ranges(4);  // the stations of each member
    for (std::size_t i = 0; i < count; ++i) {
        auto& range = ranges[static_cast<std::size_t>(plain.pieces[i].member)];
        if (range[1] == 0) range[0] = 2 * i;
        range[1] = 2 * i + 2;
    }
    const double lambda1c = kPi * std::sqrt(kE / column->fy), lambda1r = kPi * std::sqrt(kE / rafter->fy);
    for (std::size_t number = 0; number < c.combinations.size(); ++number) {
        const FrameCombination& comb = c.combinations[number];
        const int id = static_cast<int>(number);
        if (comb.service) {
            if (comb.sway > c.sway) c.sway = comb.sway, c.swayCombination = id;
            if (std::fabs(comb.sag) > std::fabs(c.sag)) c.sag = comb.sag, c.sagCombination = id;
            continue;
        }
        for (std::size_t member = 0; member < 4; ++member) {
            const bool isColumn = member == 0 || member == 3;
            FrameMemberCheck& m = isColumn ? c.column : c.rafter;
            const Rolled& r = isColumn ? *column : *rafter;
            const double begin = isColumn ? 0.0 : faceAt, end = isColumn ? plain.under : rafterLength;
            // Sections, from the column's face on and up to the haunch's underside.
            for (std::size_t i = ranges[member][0]; i < ranges[member][1]; ++i) {
                const FrameStation& at = comb.stations[i];
                if (at.s < begin - 1.0 || at.s > end + 1.0) continue;
                const Piece& p = plain.pieces[i / 2];
                const double deep = isColumn ? 0.0 : haunchAt(f, plain, at.s);
                const bool haunched = p.deep > r.d.tf;
                const FrameSection s = haunched ? sectionWith(r, std::max(deep, r.d.tf + 0.1), r.d.tf, r.d.tw) : p.section;
                const SectionUse u = sectionUse(r, s, haunched, at.N, at.V, at.M);
                if (!haunched) m.sectionClass = std::max(m.sectionClass, u.sectionClass);
                m.N = std::max(m.N, at.N);
                m.V = std::max(m.V, std::fabs(at.V));
                m.M = std::max(m.M, std::fabs(at.M));
                note(m, haunched ? "Haunch: bending with the axial force" : "Bending with the axial force", at.M, haunched || u.sectionClass > 2 ? 0.0 : u.MRd, "kN·m", u.bending, haunched ? "6.2.1(7)" : u.sectionClass <= 2 ? "6.2.9.1" : "6.2.9.2", id, at.s);
                note(m, "Shear", at.V, u.VRd, "kN", u.shear, "6.2.6", id, at.s);
            }
            // Stretches between the holds of both flanges.
            const std::vector<double>& holds = isColumn ? c.holdsColumn : c.holdsRafter;
            const auto at = [&](double s) {
                for (std::size_t i = ranges[member][0]; i + 1 < ranges[member][1]; i += 2) {
                    const FrameStation &a = comb.stations[i], &b = comb.stations[i + 1];
                    const double low = std::min(a.s, b.s), high = std::max(a.s, b.s);
                    if (s < low - 1e-6 || s > high + 1e-6) continue;
                    const double t = (s - a.s) / (b.s - a.s);
                    return FrameStation{0.0, 0.0, s, a.N + (b.N - a.N) * t, 0.0, a.M + (b.M - a.M) * t};
                }
                return FrameStation{};
            };
            // What the inside flange is pressed with where a brace holds it.
            const auto pressedAt = [&](double s, double height, double& most) {
                const FrameStation here = at(s);
                most = std::max(most, std::max(-here.M, 0.0) * 1000.0 / height + here.N / 2.0);
            };
            if (isColumn) {
                for (std::size_t i = 0; i < c.holdForce.size(); ++i) pressedAt(holds[i + 1], r.d.h - r.d.tf, c.holdForce[i]);
            } else {
                for (std::size_t i = 0; i < c.flyAt.size(); ++i) pressedAt(holds[i + 1], r.d.h - r.d.tf + haunchAt(f, plain, holds[i + 1]), c.flyForce[i]);
            }
            for (std::size_t h = 0; h + 1 < holds.size(); ++h) {
                const double from1 = holds[h], to1 = holds[h + 1], L = to1 - from1;
                if (L < 50.0) continue;
                double inner = 0.0, outer = 0.0, N = 0.0, where = from1;
                std::vector<FrameStation> inside;
                for (std::size_t i = ranges[member][0]; i < ranges[member][1]; ++i) {
                    const FrameStation& s = comb.stations[i];
                    if (s.s < from1 - 1e-6 || s.s > to1 + 1e-6) continue;
                    inside.push_back(s);
                    if (-s.M > inner) inner = -s.M, where = s.s;
                    outer = std::max(outer, s.M);
                    N = std::max(N, s.N);
                }
                const double C1 = shapeOf(std::max(inner, outer), at(from1 + L / 4.0).M, at(from1 + L / 2.0).M, at(from1 + 3.0 * L / 4.0).M);
                const bool haunched = !isColumn && haunchAt(f, plain, (from1 + to1) / 2.0) > r.d.tf;
                const double lambda1 = isColumn ? lambda1c : lambda1r;
                if (!haunched) {
                    const int cls = classUnder(r, N);
                    const double NRk = (cls == 4 ? r.Aeff : r.v.area) * r.fy / 1000.0;
                    const double lz = L / r.v.iz / lambda1 * std::sqrt(cls == 4 ? r.Aeff / r.v.area : 1.0), chi = chiOf(lz, alphaOf(r.curveZ)), Nb = chi * NRk;
                    // The inside flange pressed over the whole stretch; the outer one between the purlins.
                    const Sideways in = sideways(r, L, C1, cls);
                    const double short1 = isColumn ? L : std::min(L, pitch);
                    const Sideways out = isColumn ? in : sideways(r, short1, 1.0, cls);
                    for (const bool isInner : {true, false}) {
                        const double M = isInner ? inner : outer;
                        const Sideways& b = isInner ? in : out;
                        const double nz = N / Nb, limit = cls <= 2 ? 0.1 : 0.05;
                        // CmLT 1.0: on the safe side of every shape.
                        const double k = lz < 0.4 && cls <= 2 ? std::min(0.6 + lz, 1.0 - 0.1 * lz * nz / 0.75) : std::max(1.0 - limit * lz * nz / 0.75, 1.0 - limit * nz / 0.75);
                        const double use = nz + k * M / b.MbRd;
                        const bool most = note(m, "Buckling sideways with bending, (6.62)", M, 0.0, "kN·m", use, "6.3.3", id, where);
                        note(m, "Lateral-torsional buckling", M, b.MbRd, "kN·m", M / b.MbRd, "6.3.2.3", id, where);
                        note(m, "Buckling sideways", N, Nb, "kN", nz, "6.3.1", id, from1);
                        note(m, "Buckling in the frame's plane: second order forces with Mb,Rd", M, 0.0, "kN·m", N / NRk + M / b.MbRd, "5.2.2(7)a, 6.3.3", id, where);
                        if (most || m.MbRd == 0.0) {
                            m.length = isInner ? L : short1;
                            m.Mcr = b.Mcr, m.lambdaLT = b.lambda, m.chiLT = b.chi, m.MbRd = b.MbRd;
                            m.lambdaZ = lz, m.chiZ = chi, m.NbRd = Nb, m.C1 = isInner ? C1 : 1.0, m.k = k;
                        }
                    }
                } else {
                    // A haunch: its pressed flange with a third of the web pressed with it as a strut
                    // of its own (6.3.2.4), step by step along it.
                    const double kc = 1.0 / std::sqrt(C1);
                    for (const FrameStation& s : inside) {
                        const FrameSection sec = sectionWith(r, std::max(haunchAt(f, plain, s.s), r.d.tf + 0.1), r.d.tf, r.d.tw);
                        const double Lc = s.M < 0.0 ? L : std::min(L, pitch);
                        const double flange = r.d.b * r.d.tf, web = sec.h / 2.0 * r.d.tw / 3.0;
                        const double radius = std::sqrt(r.d.b * r.d.b * r.d.b * r.d.tf / 12.0 / (flange + web));
                        const double lf = (s.M < 0.0 ? kc : 1.0) * Lc / (radius * lambda1);
                        const double Mc = sec.W * r.fy / 1e6, Mb = std::min(Mc, 1.1 * chiOf(lf, alphaOf(sec.h / r.d.tf <= 44.0 * r.eps ? 'd' : 'c')) * Mc);
                        const double iz = std::sqrt((r.v.Iz + r.d.b * r.d.b * r.d.b * r.d.tf / 12.0) / sec.A);
                        const double Nb = chiOf(L / iz / lambda1, alphaOf('c')) * sec.A * r.fy / 1000.0;
                        note(m, "Haunch: its pressed flange buckling sideways", s.M, 0.0, "kN·m", std::max(s.N, 0.0) / Nb + std::fabs(s.M) / Mb, "6.3.2.4", id, s.s);
                    }
                }
            }
        }
        // At the joints' faces: what the column does to the rafter there, level and upright.
        const auto take = [&](JointForces& way, JointForces& back, double M, double N, double V) {
            if (M > 0.0 && M > way.moment) way = {M, V, N, id};
            if (M < 0.0 && -M > back.moment) back = {-M, V, N, id};
        };
        for (const std::size_t member : {std::size_t{1}, std::size_t{2}}) {
            for (std::size_t i = ranges[member][0]; i < ranges[member][1]; ++i) {
                const FrameStation& s = comb.stations[i];
                const double way = member == 1 ? -1.0 : 1.0;  // of V sin in the level force
                const double level = s.N * plain.cos + way * s.V * plain.sin, up = std::fabs(s.N * plain.sin - way * s.V * plain.cos);
                if (std::fabs(s.s - faceAt) < 1.0) {
                    take(c.corner, c.cornerUp, -s.M, level, up);
                    c.combinations[number].joints[member - 1] = {-s.M, up, level};
                }
                if (std::fabs(s.s - rafterLength) < 1.0) {
                    take(c.ridge, c.ridgeUp, s.M, level, up);
                    if (up >= c.combinations[number].joints[2][1]) c.combinations[number].joints[2] = {s.M, up, level};
                }
            }
        }
    }
    // A vehicle along the hall: the column bent about its weak axis beside what it has.
    for (const int id : alongHits) {
        const FrameCombination& k = c.combinations[static_cast<std::size_t>(id)];
        double N = 0.0, M = 0.0;
        for (const std::size_t member : {std::size_t{0}, std::size_t{3}})
            for (std::size_t i = ranges[member][0]; i < ranges[member][1]; ++i)
                if (k.stations[i].s <= c.holdsColumn[1] + 1.0) N = std::max(N, k.stations[i].N), M = std::max(M, std::fabs(k.stations[i].M));
        const auto m = checkMember(f.columnKind, f.columnSize, f.grade, {.N = N, .My = M, .Mz = c.hitMoment, .LcrY = f.eaves, .LcrZ = c.holdsColumn[1], .LcrLT = c.holdsColumn[1]});
        if (!m) return std::nullopt;
        if (m->worst > c.useHit) c.useHit = m->worst;
        note(c.column, "A vehicle along the hall: bent both ways and buckling", c.hitMoment, 0.0, "kN·m", m->worst, "EN 1991-1-7 4.3, 6.3.3", id, hitAt);
    }
    c.useSway = c.sway / (f.eaves / f.swayLimit);
    c.useSag = std::fabs(c.sag) / (f.span / f.sagLimit);
    const auto decides = [&](double use, const std::string& what) {
        if (use > c.worst) c.worst = use, c.decides = what;
    };
    for (const FrameMemberCheck* m : {&c.column, &c.rafter})
        for (const FrameUse& u : m->uses) decides(u.use, m->name + ": " + u.name);
    decides(c.useSway, "Sway at the eaves");
    decides(c.useSag, "Sag of the ridge");
    if (f.quake.ground > 0.0) decides(c.useQuakeDrift, "Sway in an earthquake");

    if (c.alphaCr > 0.0 && c.alphaCr < 10.0) c.notes.push_back("the frame sways (αcr under 10): second order counts, and it is in the forces");
    if (c.alphaCr > 0.0 && c.alphaCr < 1.2) c.notes.push_back("αcr is near 1: a stiffer frame is wanted");
    c.notes.push_back("the haunches are cut from the rafter's own section: its flange and web thickness");
    c.notes.push_back("the frame is the first one behind the gable: it has the most of the wind's edge zones");
    if (f.wind > 0.0 && f.spacing * 0.5 > eAcross / 4.0 + 1.0) c.notes.push_back("the corner zones F do not reach this frame");
    if (f.flyEvery == 0) c.notes.push_back("no fly braces between the haunch and the ridge: the bottom flange is free all that way");
    if (f.haunchDepth > 0.0) c.notes.push_back("the haunch's underside at the column and its thin end have to be held sideways");
    if (!f.fixedBase) c.notes.push_back("the bases are taken as pinned; what they really hold makes the sway smaller");
    else c.notes.push_back("the bases are taken as fixed: the foundations have to take their moments");
    if (f.quake.ground > 0.0) {
        c.notes.push_back("the earthquake is taken by a structure that hardly yields (DCL, q up to 1.5): no rules for its joints' toughness follow");
        if (f.crane.height > 0.0) c.notes.push_back("a crane's own mass is not in the earthquake");
    } else {
        c.notes.push_back("not in it: an earthquake");
    }
    if (f.building.where == 0) c.notes.push_back("not in it: snow drifting against a higher building");
    if (f.building.where > 0) c.notes.push_back("the higher building shelters the hall or speeds the wind up: the wind is taken as if it stood alone");
    if (f.heat <= 0.0) c.notes.push_back("not in it: temperature");
    if (f.vehicle == 0) c.notes.push_back("not in it: a vehicle running into a column");
    else c.notes.push_back("the gable's posts and the jambs of the gates are to be kept from vehicles by barriers");
    c.notes.push_back("not in it: a fire");
    return c;
}

namespace {

struct Forces {
    double M = 0.0, V = 0.0, N = 0.0;
    double along = 0.0;          // level too, out of the frame's plane
};
double tens(double value) { return std::ceil(value / 10.0 - 1e-9) * 10.0; }

// The end plate that carries every one of 'all' (+ M the way the joint is made for), tried from
// the light ones up. 'least' starts it off.
double findEndPlate(EndPlateJoint& j, const std::vector<Forces>& all) {
    const auto beam = rolledDimensions(j.beamKind, j.beamSize);
    const RolledDimensions post = rolledDimensions(j.columnKind, j.columnSize).value_or(RolledDimensions{});
    if (!beam || (j.column && post.b <= 0.0)) return 99.0;
    const auto put = [](EndPlateJoint joint, const Forces& f) {
        if (f.M > 0.0 || (f.M == 0.0 && joint.moment == 0.0)) {
            joint.moment = f.M, joint.shear = f.V, joint.axial = f.N;
        } else if (f.M < 0.0) {
            joint.momentUp = -f.M, joint.shearUp = f.V, joint.axialUp = f.N;
        }
        return joint;
    };
    // The hardest first: a joint that fails is then found out at once.
    std::vector<Forces> order = all;
    std::sort(order.begin(), order.end(), [](const Forces& a, const Forces& b) { return std::fabs(a.M) - 0.2 * a.N > std::fabs(b.M) - 0.2 * b.N; });
    std::array<Forces, 2> at;  // the hardest each way
    const auto worstOf = [&](const EndPlateJoint& joint, bool whole) {
        double worst = 0.0;
        std::array<double, 2> each{};
        at = {};
        for (const Forces& f : order) {
            const auto c = checkEndPlate(put(joint, f));
            const double use = c && c->clash.empty() ? c->worst : 99.0;
            const std::size_t way = f.M >= 0.0 ? 0 : 1;
            if (use > each[way]) each[way] = use, at[way] = f;
            worst = std::max(worst, use);
            if (worst > 1.0 && !whole) break;
        }
        return worst;
    };
    EndPlateJoint best = j;
    double least = 1e9;
    const std::vector<std::array<double, 3>> bolts = {{20, 37, 22}, {24, 44, 26}, {27, 50, 30}, {30, 56, 33}};  // d, washer, hole
    for (const bool plated : j.column ? std::vector<bool>{false, true} : std::vector<bool>{false}) {
        for (const std::string cls : {"8.8", "10.9"}) {
            for (const auto& [d, washer, hole] : bolts) {
                EndPlateJoint t = j;
                t.size = "M" + std::to_string(static_cast<int>(d));
                t.boltClass = cls;
                t.webPlate = plated;
                t.af = std::max(5.0, std::ceil(0.5 * beam->tf));
                t.aw = std::max(4.0, std::ceil(0.5 * beam->tw));
                const double clear = std::max(beam->tw + 2.0 * t.aw * std::sqrt(2.0), j.column ? post.tw + 2.0 * post.r : 0.0);
                t.w = std::max(tens(clear + washer + 4.0), tens(2.4 * hole + 20.0));
                t.bp = std::max(tens(beam->b), tens(t.w + 2.6 * hole));
                if (j.column && t.bp > post.b) t.bp = std::floor(post.b / 10.0) * 10.0;
                if ((t.bp - t.w) / 2.0 < 1.2 * hole) continue;
                t.x = std::max(tens(t.af * std::sqrt(2.0) + washer / 2.0 + 8.0), 1.5 * hole);
                t.ex = tens(1.5 * hole);
                t.d1 = std::max(tens(t.af * std::sqrt(2.0) + washer / 2.0 + 8.0), 1.5 * hole);
                t.p = tens(3.0 * hole);
                if (t.column && t.columnTop > 0.0) t.columnTop = t.x + t.ex + 15.0;
                for (const double tp : {15.0, 20.0, 25.0, 30.0}) {
                    if (tp < 0.6 * d || tp > 1.3 * d + 4.0) continue;
                    t.tp = tp;
                    for (int rows = 1; rows <= 4; ++rows) {
                        for (int back = 1; back <= 3; ++back) {
                            t.innerRows = rows;
                            t.shearRows = back;
                            // As many as the depth has room for.
                            const double depth = beam->h + j.haunchDepth - 2.0 * beam->tf - 2.0 * t.d1 - (rows + back - 2) * t.p;
                            if (depth < t.p) continue;
                            const double use = worstOf(t, false);
                            if (use < least) least = use, best = t;
                            if (use <= 1.0) {
                                worstOf(t, true);
                                std::string error;
                                if (!endPlateModel(t, 0.0, &error)) continue;  // its bolts do not fit beside each other
                                j = put(put(t, at[0]), at[1]);
                                return use;
                            }
                        }
                    }
                }
            }
        }
    }
    const double use = worstOf(best, true);
    j = put(put(best, at[0]), at[1]);
    return use;
}

}  // namespace

PortalJoints portalJoints(const PortalFrame& f, const PortalCheck& c) {
    PortalJoints out;
    const auto column = rolledDimensions(f.columnKind, f.columnSize), rafter = rolledDimensions(f.rafterKind, f.rafterSize);
    if (!column || !rafter || !c.refuses.empty()) return out;
    std::vector<Forces> corner, ridge;
    std::vector<Forces> feet;
    for (const FrameCombination& each : c.combinations) {
        if (each.service) continue;
        for (std::size_t i = 0; i < 2; ++i) corner.push_back({each.joints[i][0], each.joints[i][1], each.joints[i][2]});
        ridge.push_back({each.joints[2][0], each.joints[2][1], each.joints[2][2]});
        feet.push_back({std::fabs(each.baseLeft[2]), std::fabs(each.baseLeft[0]), each.baseLeft[1], each.foot});
        feet.push_back({std::fabs(each.baseRight[2]), std::fabs(each.baseRight[0]), each.baseRight[1], each.foot});
    }
    // A combination that asks no more of a joint than another in any way is left out.
    const auto thin = [](std::vector<Forces>& all) {
        std::vector<Forces> kept;
        for (const Forces& a : all) {
            const bool covered = std::any_of(kept.begin(), kept.end(), [&](const Forces& b) { return a.M * b.M >= 0.0 && std::fabs(b.M) >= std::fabs(a.M) - 0.5 && b.V >= a.V - 0.5 && std::fabs(b.N - a.N) < 6.0; });
            if (!covered) kept.push_back(a);
        }
        all = std::move(kept);
    };
    const auto byMoment = [](const Forces& a, const Forces& b) { return std::fabs(a.M) > std::fabs(b.M); };
    for (auto* all : {&corner, &ridge}) {
        std::sort(all->begin(), all->end(), byMoment);
        thin(*all);
    }
    EndPlateJoint& e = out.corner;
    e.column = e.stiffeners = true;
    e.columnKind = f.columnKind, e.columnSize = f.columnSize, e.columnGrade = f.grade;
    e.beamKind = f.rafterKind, e.beamSize = f.rafterSize, e.beamGrade = f.grade, e.plateGrade = f.grade;
    e.slope = f.slope;
    e.haunchDepth = f.haunchDepth;
    e.haunchLength = f.haunchDepth > 0.0 ? f.haunchLength : e.haunchLength;
    e.haunchTf = rafter->tf, e.haunchTw = rafter->tw;
    e.tipStiffeners = f.haunchDepth > 0.0;
    e.ts = std::ceil(rafter->tf), e.as = std::max(4.0, std::ceil(0.4 * rafter->tf));
    e.columnTop = 100.0;
    e.cap = 12.0;
    e.extended = true;
    out.useCorner = findEndPlate(e, corner);
    EndPlateJoint& r = out.ridge;
    r = {};
    r.ridge = true;
    r.beamKind = f.rafterKind, r.beamSize = f.rafterSize, r.beamGrade = f.grade, r.plateGrade = f.grade;
    r.slope = f.slope;
    r.haunchDepth = f.ridgeDepth;
    r.haunchLength = f.ridgeDepth > 0.0 ? f.ridgeLength : r.haunchLength;
    r.haunchTf = rafter->tf, r.haunchTw = rafter->tw;
    r.tipStiffeners = f.ridgeDepth > 0.0;
    r.ts = std::ceil(rafter->tf);
    r.extended = true;
    out.useRidge = findEndPlate(r, ridge);

    // The base: a plate all round the column, two anchors a side, deeper and thicker as needed.
    ColumnBase& b = out.base;
    b.columnKind = f.columnKind, b.columnSize = f.columnSize, b.columnGrade = f.grade, b.plateGrade = f.grade;
    b.af = std::max(5.0, std::ceil(0.45 * column->tf)), b.aw = std::max(4.0, std::ceil(0.45 * column->tw));
    double least = 1e9;
    ColumnBase best = b;
    const auto worstOf = [&](ColumnBase& base, bool whole) {
        double worst = -1.0;
        Forces at;
        for (const Forces& each : feet) {
            base.moment = each.M, base.shear = each.V, base.axial = each.N, base.shearZ = each.along;
            const auto check = checkColumnBase(base);
            const double use = check ? check->worst : 99.0;
            if (use > worst) worst = use, at = each;
            if (worst > 1.0 && !whole) break;
        }
        base.moment = at.M, base.shear = at.V, base.axial = at.N, base.shearZ = at.along;
        return worst;
    };
    std::sort(feet.begin(), feet.end(), [](const Forces& x, const Forces& y) { return x.V + x.along - x.N * 0.3 + x.M > y.V + y.along - y.N * 0.3 + y.M; });
    for (const auto& [d, hef] : std::vector<std::pair<int, double>>{{20, 300.0}, {24, 400.0}, {30, 500.0}, {36, 600.0}, {36, 800.0}}) {
        for (const double tp : {20.0, 25.0, 30.0, 40.0, 50.0}) {
            ColumnBase t = b;
            t.anchor = "M" + std::to_string(d);
            t.anchorClass = "8.8";
            t.hef = hef;
            t.tp = tp;
            t.outside = f.fixedBase || column->h < 260.0;
            t.ea = tens(1.5 * d + b.af * std::sqrt(2.0) + 12.0);
            t.lp = tens(column->h + (t.outside ? 2.0 * t.ea + 4.0 * d : 60.0));
            t.wa = t.outside ? tens(0.6 * column->b) : tens(std::max(0.5 * column->b, column->tw + 2.0 * column->r + 2.2 * d));
            t.bp = tens(std::max(column->b + 40.0, t.wa + 4.0 * d));
            const double use = worstOf(t, false);
            if (use < least) least = use, best = t;
            if (use <= 1.0) {
                out.useBase = worstOf(t, true);
                b = t;
                return out;
            }
        }
    }
    out.useBase = worstOf(best, true);
    b = best;
    return out;
}

std::optional<PortalFrame> designPortal(const PortalFrame& given) {
    PortalFrame f = given;
    const auto ordered = [](ToolboxKind kind) {
        std::vector<std::pair<double, std::string>> out;
        for (const std::string& size : toolboxSizes(kind))
            if (const auto v = toolboxSection(kind, size)) out.push_back({v->mass, size});
        std::sort(out.begin(), out.end());
        return out;
    };
    const auto columns = ordered(f.columnKind), rafters = ordered(f.rafterKind);
    if (columns.empty() || rafters.empty()) return std::nullopt;
    const bool haunched = given.haunchDepth > 0.0;
    std::size_t i = 0, j = 0;
    // Nothing lighter than this can be right: skip the first ones by the span and the height.
    while (j + 1 < rafters.size() && rolledDimensions(f.rafterKind, rafters[j].second)->h < f.span / 90.0) ++j;
    while (i + 1 < columns.size() && rolledDimensions(f.columnKind, columns[i].second)->h < f.eaves / 60.0) ++i;
    const auto fit = [&](std::size_t column, std::size_t rafter) {
        f.columnSize = columns[column].second;
        f.rafterSize = rafters[rafter].second;
        if (haunched) {
            f.haunchDepth = std::round(rolledDimensions(f.rafterKind, f.rafterSize)->h / 10.0) * 10.0;
            f.haunchLength = std::max(std::round(f.span / 1000.0) * 100.0, 1.5 * f.haunchDepth);
        }
        return checkPortal(f);
    };
    while (true) {
        const auto c = fit(i, j);
        if (c && c->worst <= 1.0) break;
        const bool moreColumn = i + 1 < columns.size(), moreRafter = j + 1 < rafters.size();
        if (!moreColumn && !moreRafter) return std::nullopt;
        bool column = !c || !c->refuses.empty() || c->column.worst > 1.0, rafter = !c || !c->refuses.empty() || c->rafter.worst > 1.0;
        if (!column && !rafter) {
            // The sway or the sag: what helps more for its weight.
            const auto stiffer = [&](std::size_t a, std::size_t b) {
                const auto t = fit(a, b);
                return t && t->refuses.empty() ? std::max(t->useSway, t->useSag) : 99.0;
            };
            const double now = std::max(c->useSway, c->useSag);
            const double byColumn = moreColumn ? (now - stiffer(i + 1, j)) / std::max(0.1, 2.0 * f.eaves * (columns[i + 1].first - columns[i].first)) : -1.0;
            const double byRafter = moreRafter ? (now - stiffer(i, j + 1)) / std::max(0.1, f.span * (rafters[j + 1].first - rafters[j].first)) : -1.0;
            (byColumn > byRafter ? column : rafter) = true;
        }
        if (column && moreColumn) ++i;
        if (rafter && moreRafter) ++j;
        if ((column && !moreColumn && !rafter) || (rafter && !moreRafter && !column)) return std::nullopt;
    }
    // What was raised too far together with the other comes down again.
    for (bool less = true; less;) {
        less = false;
        if (j > 0) {
            const auto c = fit(i, j - 1);
            if (c && c->worst <= 1.0) --j, less = true;
        }
        if (i > 0) {
            const auto c = fit(i - 1, j);
            if (c && c->worst <= 1.0) --i, less = true;
        }
    }
    fit(i, j);
    return f;
}

}  // namespace ctrl3d::core
