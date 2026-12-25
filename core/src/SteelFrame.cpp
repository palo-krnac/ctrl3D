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
    int member = 0;              // of the layout's
    double from = 0.0, to = 0.0; // mm along the member from its base or its eaves
    double deep = 0.0;           // of the haunch, mm under the rafter, in its middle
    FrameSection section;
};
struct Layout {
    PlaneFrame frame;
    std::vector<Piece> pieces;
    std::vector<FrameMember> members;
    double length = 0.0;         // of a rafter
    double cos = 1.0, sin = 0.0;
    int leftEaves = 0, rightEaves = 0, leftBracket = -1, rightBracket = -1;
    std::vector<int> ridges, valleys;    // nodes
    std::vector<int> bases;              // the left one, the right one, the inner ones
    std::vector<int> under;              // of each node: 0 on an outer column, 1 on a rafter, 2 on an inner column
};
struct Points {                  // where nodes have to be, and where they would be good
    std::vector<double> left, right, inner, rafter, near;
};

double haunchAt(const PortalFrame& f, const FrameMember& l, double s) {
    double deep = 0.0;
    if (f.haunchDepth > 0.0 && s < l.face + f.haunchLength) deep = f.haunchDepth * std::min(1.0, 1.0 - (s - l.face) / f.haunchLength);
    if (f.mono) {
        if (const double back = l.length - s; f.haunchDepth > 0.0 && back < l.farFace + f.haunchLength) deep = std::max(deep, f.haunchDepth * std::min(1.0, 1.0 - (back - l.farFace) / f.haunchLength));
        return deep;
    }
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

Layout layOut(const PortalFrame& f, const Rolled& column, const Rolled& rafter, const std::optional<Rolled>& inner, const Points& at) {
    Layout l;
    const double slope = f.slope * kPi / 180.0, tan = std::tan(slope);
    l.cos = std::cos(slope);
    l.sin = std::sin(slope);
    l.length = (f.mono ? f.span : f.span / 2.0) / l.cos;
    const auto faceOf = [&](const Rolled& c) { return c.d.h / 2.0 / l.cos; };
    const auto underOf = [&](const Rolled& c, double top, double way) { return top + way * c.d.h / 2.0 * tan - rafter.d.h / 2.0 / l.cos - f.haunchDepth; };
    const int aisles = f.mono ? 1 : f.aisles;
    const auto node = [&](double x, double y, int what) {
        l.frame.nodes.push_back({x, y});
        l.under.push_back(what);
        return static_cast<int>(l.frame.nodes.size()) - 1;
    };
    const auto piece = [&](double from, double to, int a, int b) {
        const FrameMember& m = l.members.back();
        Piece p{static_cast<int>(l.members.size()) - 1, from, to, 0.0, {}};
        const bool isRafter = m.kind == FrameMember::Kind::Rafter;
        p.deep = isRafter ? haunchAt(f, m, (from + to) / 2.0) : 0.0;
        p.section = isRafter ? sectionWith(rafter, p.deep, rafter.d.tf, rafter.d.tw) : sectionWith(m.kind == FrameMember::Kind::Inner ? *inner : column, 0.0, 0.0, 0.0);
        l.pieces.push_back(p);
        l.frame.bars.push_back({a, b, kE * p.section.A, kE * p.section.I});
    };
    // The left column up.
    const std::vector<double> up = steps(at.left, {}, f.eaves, 500.0);
    l.members.push_back({FrameMember::Kind::Column, false, 0, f.eaves, 0.0, 0.0, underOf(column, f.eaves, 1.0)});
    int last = node(0.0, 0.0, 0);
    l.bases = {last, 0};
    for (std::size_t i = 1; i < up.size(); ++i) {
        const int next = node(0.0, up[i], 0);
        piece(up[i - 1], up[i], last, next);
        last = next;
        if (f.crane.height > 0.0 && std::fabs(up[i] - f.crane.height) < 1.0) l.leftBracket = next;
    }
    l.leftEaves = last;
    // The roofs.
    const std::vector<double> along = steps(at.rafter, at.near, l.length, 500.0);
    for (int a = 0; a < aisles; ++a) {
        const double x0 = a * f.span;
        l.members.push_back({FrameMember::Kind::Rafter, false, a, l.length, faceOf(a == 0 ? column : *inner), f.mono ? faceOf(column) : 0.0, 0.0});
        for (std::size_t i = 1; i < along.size(); ++i) {
            const int next = node(x0 + along[i] * l.cos, f.eaves + along[i] * l.sin, 1);
            piece(along[i - 1], along[i], last, next);
            last = next;
        }
        if (f.mono) break;
        l.ridges.push_back(last);
        l.members.push_back({FrameMember::Kind::Rafter, true, a, l.length, faceOf(a + 1 == aisles ? column : *inner), 0.0, 0.0});
        for (std::size_t i = along.size() - 1; i-- > 0;) {
            const int next = node(x0 + f.span - along[i] * l.cos, f.eaves + along[i] * l.sin, 1);
            piece(along[i + 1], along[i], last, next);
            last = next;
        }
        if (a + 1 < aisles) l.valleys.push_back(last);
    }
    l.rightEaves = last;
    l.under[static_cast<std::size_t>(last)] = 0;
    // The right column down.
    const double tall = f.rightEaves();
    const std::vector<double> down = steps(at.right, {}, tall, 500.0);
    l.members.push_back({FrameMember::Kind::Column, true, aisles - 1, tall, 0.0, 0.0, underOf(column, tall, f.mono ? -1.0 : 1.0)});
    for (std::size_t i = down.size() - 1; i-- > 0;) {
        const int next = node(aisles * f.span, down[i], 0);
        piece(down[i + 1], down[i], last, next);
        last = next;
        if (f.crane.height > 0.0 && std::fabs(down[i] - f.crane.height) < 1.0) l.rightBracket = next;
    }
    l.bases[1] = last;
    // The columns between the aisles, each up to its valley.
    for (int a = 1; a < aisles; ++a) {
        const std::vector<double> high = steps(at.inner, {}, f.eaves, 500.0);
        l.members.push_back({FrameMember::Kind::Inner, false, a, f.eaves, 0.0, 0.0, underOf(*inner, f.eaves, 1.0)});
        last = node(a * f.span, 0.0, 2);
        l.bases.push_back(last);
        for (std::size_t i = 1; i < high.size(); ++i) {
            const int next = i + 1 < high.size() ? node(a * f.span, high[i], 2) : l.valleys[static_cast<std::size_t>(a - 1)];
            piece(high[i - 1], high[i], last, next);
            last = next;
        }
    }
    for (const int base : l.bases) {
        FrameNode& n = l.frame.nodes[static_cast<std::size_t>(base)];
        n.holdX = n.holdY = true;
        n.holdTurn = f.fixedBase;
    }
    return l;
}

// How much of the stretch a..b lies in from..to, 0 to 1.
double part(double a, double b, double from, double to) { return std::max(0.0, std::min(b, to) - std::max(a, from)) / (b - a); }

struct Action {
    std::string symbol, text;
    FrameLoad load;
    double innerFoot = 0.0;      // the same of an inner column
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

MonoPressure monopitchAcross(double slope) {
    if (slope < 5.0) return {{-1.8, -1.2, -0.7}, {-1.8, -1.2, -0.7}, {-1.8, -1.2, -0.7}};
    const std::vector<double> at = {5.0, 15.0, 30.0, 45.0, 60.0};
    const std::array<std::array<double, 3>, 5> low = {{{-1.7, -1.2, -0.6}, {-0.9, -0.8, -0.3}, {-0.5, -0.5, -0.2}, {0.0, 0.0, 0.0}, {0.7, 0.7, 0.7}}};
    const std::array<std::array<double, 3>, 5> high = {{{0.0, 0.0, 0.0}, {0.2, 0.2, 0.2}, {0.7, 0.7, 0.4}, {0.7, 0.7, 0.6}, {0.7, 0.7, 0.7}}};
    const std::array<std::array<double, 3>, 5> back = {{{-2.3, -1.3, -0.8}, {-2.5, -1.3, -0.9}, {-1.1, -0.8, -0.8}, {-0.6, -0.5, -0.7}, {-0.5, -0.5, -0.5}}};
    MonoPressure out;
    for (std::size_t zone = 0; zone < 3; ++zone) {
        std::vector<std::pair<double, double>> l, h, b;
        for (std::size_t i = 0; i < at.size(); ++i) l.push_back({at[i], low[i][zone]}), h.push_back({at[i], high[i][zone]}), b.push_back({at[i], back[i][zone]});
        out.low[zone] = interpolate(l, slope), out.high[zone] = interpolate(h, slope), out.back[zone] = interpolate(b, slope);
    }
    return out;
}

std::array<double, 5> monopitchAlong(double slope) {
    if (slope < 5.0) return {-1.8, -1.8, -1.2, -0.7, -0.2};
    const std::array<std::vector<std::pair<double, double>>, 5> table = {{{{5, -2.1}, {15, -2.4}, {30, -2.1}, {45, -1.5}, {60, -1.2}},
                                                                          {{5, -2.1}, {15, -1.6}, {30, -1.3}, {45, -1.3}, {60, -1.2}},
                                                                          {{5, -1.8}, {15, -1.9}, {30, -1.5}, {45, -1.4}, {60, -1.2}},
                                                                          {{5, -0.6}, {15, -0.8}, {30, -1.0}, {45, -1.0}, {60, -1.0}},
                                                                          {{5, -0.5}, {15, -0.7}, {30, -0.8}, {45, -0.9}, {60, -0.7}}}};
    std::array<double, 5> out{};
    for (std::size_t i = 0; i < 5; ++i) out[i] = interpolate(table[i], slope);
    return out;
}

double valleyShape(double slope) { return slope <= 30.0 ? 0.8 + 0.8 * slope / 30.0 : 1.6; }

PortalFrame PortalFrame::settled() const {
    PortalFrame out = *this;
    if (out.mono) out.aisles = 1, out.ridgeDepth = 0.0;
    if (out.aisles > 1) out.crane = {};
    if (lengths.empty()) return out;
    out.bays = static_cast<int>(lengths.size());
    // A frame carries half the bay on each of its sides.
    out.spacing = lengths.size() == 1 ? lengths.front() : 0.0;
    for (std::size_t i = 0; i + 1 < lengths.size(); ++i) out.spacing = std::max(out.spacing, (lengths[i] + lengths[i + 1]) / 2.0);
    return out;
}

std::optional<PortalCheck> checkPortal(const PortalFrame& given) {
    const PortalFrame f = given.settled();
    const auto column = rolled(f.columnKind, f.columnSize, f.grade), rafter = rolled(f.rafterKind, f.rafterSize, f.grade);
    const auto inner = f.aisles > 1 ? rolled(f.innerKind, f.innerSize, f.grade) : std::nullopt;
    if (f.aisles < 1 || f.aisles > 10 || (f.aisles > 1 && !inner) || std::any_of(f.lengths.begin(), f.lengths.end(), [](double each) { return each < 1000.0; })) return std::nullopt;
    if (!column || !rafter || f.span < 3000.0 || f.eaves < 1500.0 || f.slope < 0.0 || f.slope > 45.0 || f.spacing < 500.0 || f.bays < 1 || f.purlins < 300.0 ||
        f.flyEvery < 0 || f.columnHolds < 0 || f.haunchDepth < 0.0 || (f.haunchDepth > 0.0 && f.haunchLength < f.haunchDepth) || f.ridgeDepth < 0.0 ||
        (f.ridgeDepth > 0.0 && f.ridgeLength < f.ridgeDepth) || f.heat < 0.0 || f.quake.ground < 0.0 || f.swayLimit <= 0.0 || f.sagLimit <= 0.0) return std::nullopt;
    PortalCheck c;
    const double slope = f.slope * kPi / 180.0, rafterLength = (f.mono ? f.span : f.span / 2.0) / std::cos(slope);
    if ((f.haunchDepth > 0.0 ? (f.mono ? 2.0 : 1.0) * f.haunchLength : 0.0) + (f.ridgeDepth > 0.0 ? f.ridgeLength : 0.0) + column->d.h > rafterLength) return std::nullopt;
    if (f.crane.height < 0.0 || f.crane.height >= f.eaves) return std::nullopt;
    c.height = f.top();
    c.pressure = windPressure(f.wind, f.terrain, c.height);
    c.snowOnRoof = snowShape(f.slope) * f.exposure * f.snow;
    const VehicleForce vehicle = vehicleForce(f.vehicle);
    if (f.building.where > 0 && f.snow > 0.0) c.drift = snowDrift(f.building, f.building.where < 3 ? f.width() : f.hallLength(), f.slope, f.snow);
    // Seen from behind the frame is the same unless something stands on one of its sides.
    const bool lopsided = c.lopsided = f.mono || f.side.where > 0 || f.crane.height > 0.0 || (c.drift && f.building.where < 3);

    // The purlins from the eaves up to the ridge at even distances no larger than asked for.
    const double first = std::min(150.0, rafterLength / 10.0), last = rafterLength - std::min(150.0, rafterLength / 10.0);
    const int spaces = std::max(1, static_cast<int>(std::ceil((last - first) / f.purlins - 1e-6)));
    const double pitch = (last - first) / spaces;
    for (int i = 0; i <= spaces; ++i) c.purlinsAt.push_back(first + pitch * i);

    Layout probe = layOut(f, *column, *rafter, inner, {});
    c.members = probe.members;
    double underRight = 0.0, underInner = 0.0;
    for (const FrameMember& m : probe.members)
        if (m.kind == FrameMember::Kind::Column && m.right) underRight = m.under;
        else if (m.kind == FrameMember::Kind::Inner) underInner = m.under;
    const double underLeft = probe.members.front().under;
    if (std::min(underLeft, underRight) < 1000.0 || (inner && underInner < 1000.0)) return std::nullopt;
    // A roof of one slope has a haunch at both of its ends.
    const double faceAt = probe.members[1].face, haunchEnd = f.haunchDepth > 0.0 ? faceAt + f.haunchLength : faceAt, endAt = f.mono ? rafterLength - faceAt : rafterLength,
                 ridgeStart = f.mono ? endAt - (f.haunchDepth > 0.0 ? f.haunchLength : 0.0) : f.ridgeDepth > 0.0 ? rafterLength - f.ridgeLength : rafterLength;
    const double under = std::max(underLeft, underRight);
    // The fly braces hang on purlins: the ones nearest to the haunches' ends, and every so many between.
    const auto purlinAt = [&](int i) { return c.purlinsAt[static_cast<std::size_t>(i)]; };
    const auto nearest = [&](double s) { return std::clamp(static_cast<int>(std::lround((s - first) / pitch)), 0, spaces); };
    int early = haunchEnd > faceAt ? nearest(haunchEnd) : 0, late = ridgeStart < endAt ? nearest(ridgeStart) : spaces;
    // Not where the haunch's stiffeners stand: the brace would run into them.
    if (haunchEnd > faceAt && early < spaces && std::fabs(purlinAt(early) - haunchEnd) < 150.0) ++early;
    if (ridgeStart < endAt && late > 0 && std::fabs(purlinAt(late) - ridgeStart) < 150.0) --late;
    if (haunchEnd > faceAt && purlinAt(early) > faceAt + 100.0) c.flyAt.push_back(early);
    if (f.flyEvery > 0)
        for (int i = f.flyEvery; i < spaces; i += f.flyEvery)
            if (i > early && i < late && purlinAt(i) > faceAt + 100.0) c.flyAt.push_back(i);
    if (ridgeStart < endAt && late > early && purlinAt(late) < endAt - 100.0) c.flyAt.push_back(late);
    c.holdsRafter = {faceAt};
    for (const int i : c.flyAt) c.holdsRafter.push_back(purlinAt(i));
    c.holdsRafter.push_back(endAt);
    c.flyForce.assign(c.flyAt.size(), 0.0);
    c.holdForce.assign(static_cast<std::size_t>(f.columnHolds + 1), 0.0);
    for (int i = 0; i <= f.columnHolds + 1; ++i) c.holdsColumn.push_back(underLeft * i / (f.columnHolds + 1)), c.holdsRight.push_back(underRight * i / (f.columnHolds + 1));

    // The wind's zones, on the plan from the windward eaves.
    const double hall = f.hallLength(), wide = f.width(), eAcross = std::min(hall, 2.0 * c.height), eAlong = std::min(wide, 2.0 * c.height);
    std::vector<double> between = c.purlinsAt, onColumn = c.holdsColumn, onRight = c.holdsRight, onInner = {underInner};
    for (const double plan : {eAcross / 10.0, eAcross / 2.0, f.span / 2.0 - eAcross / 10.0, f.span / 2.0 - (eAcross / 2.0 - f.span / 2.0), eAlong / 4.0, f.mono ? f.span - eAcross / 10.0 : 0.0, f.mono ? f.span - eAcross / 2.0 : 0.0, f.mono ? f.span - eAlong / 4.0 : 0.0}) between.push_back(plan / std::cos(slope));
    for (const auto& [from, to] : std::vector<std::pair<double, double>>{{faceAt, haunchEnd}, {ridgeStart, endAt}})
        for (int i = 1; i < 6; ++i)
            if (to > from + 1.0) between.push_back(from + (to - from) * i / 6.0);
    for (auto* all : {&onColumn, &onRight, &onInner}) {
        if (f.crane.height > 0.0) all->push_back(f.crane.height);
        if (vehicle.force > 0.0) all->push_back(std::min(vehicle.height, 0.8 * underLeft));
    }
    if (f.side.where > 0) (f.side.where == 1 ? onColumn : onRight).push_back(f.side.height);
    if (c.drift && f.building.where < 3 && c.drift->length < f.span) between.push_back((f.mono ? c.drift->length : std::min(c.drift->length, f.span - c.drift->length)) / std::cos(slope));
    if (c.drift && f.mono && c.drift->length < f.span) between.push_back((f.span - c.drift->length) / std::cos(slope));
    std::vector<double> onRafter = c.holdsRafter;
    onRafter.push_back(rafterLength);
    if (inner) onRafter.push_back(inner->d.h / 2.0 / std::cos(slope));
    const Layout plain = layOut(f, *column, *rafter, inner, {onColumn, onRight, onInner, onRafter, between});
    if (f.crane.height > 0.0 && (plain.leftBracket < 0 || plain.rightBracket < 0)) return std::nullopt;

    // --- The actions -------------------------------------------------------------------------
    const std::size_t count = plain.pieces.size();
    const double B = f.spacing / 1000.0;  // kN/m² × m = N/mm
    const auto each = [&](const std::function<std::array<double, 2>(const Piece&)>& q) {
        FrameLoad load = plain.frame.noLoad();
        for (std::size_t i = 0; i < count; ++i) load.bars[i] = q(plain.pieces[i]);
        return load;
    };
    using Kind = FrameMember::Kind;
    const auto memberOf = [&](const Piece& p) -> const FrameMember& { return plain.members[static_cast<std::size_t>(p.member)]; };
    const auto isRafter = [&](const Piece& p) { return memberOf(p).kind == Kind::Rafter; };
    // From the whole roof's left edge, on the plan.
    const auto planOf = [&](const Piece& p) {
        const FrameMember& m = memberOf(p);
        const double own = (p.from + p.to) / 2.0 * plain.cos;
        return m.aisle * f.span + (m.right ? f.span - own : own);
    };
    std::vector<Action> dead, snow, wind, crane, heat, quake, hits;
    double weight = 0.0;
    dead.push_back({"G", "the frame itself with a tenth more for its plates and bolts, the roof and the walls", each([&](const Piece& p) {
                        const double own = p.section.A * 7.85e-6 * kGravity * 1.1;
                        weight += own * (std::fabs(p.to - p.from)) / 1000.0;
                        return std::array<double, 2>{0.0, -own - (isRafter(p) ? f.roof : memberOf(p).kind == Kind::Inner ? 0.0 : f.wall) * B};
                    })});
    c.ownWeight = weight;
    const Action services{"Gs", "what hangs under the roof", each([&](const Piece& p) { return std::array<double, 2>{0.0, isRafter(p) ? -f.services * B : 0.0}; })};
    const Action imposed{"Q", "people on the roof, category H", each([&](const Piece& p) { return std::array<double, 2>{0.0, isRafter(p) ? -f.imposed * B * plain.cos : 0.0}; })};
    const auto snowed = [&](double left, double right) {
        return each([&](const Piece& p) { return std::array<double, 2>{0.0, isRafter(p) ? -(memberOf(p).right ? right : left) * c.snowOnRoof * B * plain.cos : 0.0}; });
    };
    if (c.snowOnRoof > 0.0) {
        snow.push_back({"S1", "snow over the whole roof", snowed(1.0, 1.0)});
        if (f.aisles > 1) {
            // 5.3.4: blown off the ridges into the valleys, on the outer slopes as it fell.
            const double mu1 = snowShape(f.slope), mu2 = valleyShape(f.slope);
            snow.push_back({"S2", "snow drifted into the valleys between the roofs", each([&](const Piece& p) {
                                if (!isRafter(p)) return std::array<double, 2>{0.0, 0.0};
                                const FrameMember& m = memberOf(p);
                                const bool outer = (m.aisle == 0 && !m.right) || (m.aisle + 1 == f.aisles && m.right);
                                const double plan = (p.from + p.to) / 2.0 * plain.cos, mu = outer ? mu1 : mu2 + (mu1 - mu2) * plan / (f.span / 2.0);
                                return std::array<double, 2>{0.0, -mu * f.exposure * f.snow * B * plain.cos};
                            })});
        } else if (!f.mono) {
            snow.push_back({"S2", "snow drifted off the left side", snowed(0.5, 1.0)});
            snow.push_back({"S3", "snow drifted off the right side", snowed(1.0, 0.5)});
        }
        if (c.drift) {
            // By a wall it falls away over the frame; at a gable all of a frame's strip has it alike. The
            // frame in the gable has half a strip, but the one with the most.
            const double strip = std::max(c.drift->mean(0.5 * f.spacing, 1.5 * f.spacing), 0.5 * c.drift->mean(0.0, 0.5 * f.spacing));
            snow.push_back({"S" + std::to_string(snow.size() + 1), "snow drifted against the higher building", each([&](const Piece& p) {
                                if (!isRafter(p)) return std::array<double, 2>{0.0, 0.0};
                                const double reach = std::fabs(p.to - p.from) * plain.cos / 2.0;
                                const double x = f.building.where == 1 ? planOf(p) : wide - planOf(p);
                                const double mu = f.building.where < 3 ? c.drift->mean(x - reach, x + reach) : strip;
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
        const FrameMember& m = memberOf(p);
        if (m.kind == Kind::Inner) return std::array<double, 2>{0.0, 0.0};
        if (m.kind == Kind::Column) return std::array<double, 2>{m.right ? -w : w, 0.0};
        return std::array<double, 2>{(m.right ? -w : w) * plain.sin, -w * plain.cos};
    };
    if (f.wind > 0.0) {
        const double hd = c.height / wide;
        const double D = interpolate({{0.25, 0.7}, {1.0, 0.8}}, hd), E = interpolate({{0.25, -0.3}, {1.0, -0.5}, {5.0, -0.7}}, hd);
        const RoofPressure roof = duopitchAcross(f.slope);
        const bool flat = f.slope < 5.0;
        if (f.mono) {
            const MonoPressure one = monopitchAcross(f.slope);
            const auto flatFar = [&](double way, double cp) { return flat && way > eAcross / 2.0 ? 0.2 * (cp < 0.0 ? -1.0 : 1.0) : cp; };
            for (const bool left : {true, false})
                for (const bool near : {false, true}) {
                    if (near && (flat || !left)) continue;
                    for (const bool blown : {true, false}) {
                        const double inside = blown ? f.insidePressure : f.insideSuction;
                        const auto& a = !left ? one.back : near ? one.high : one.low;
                        FrameLoad load = each([&](const Piece& p) {
                            if (!isRafter(p)) return pressed(p, (memberOf(p).right != left ? D : E) - inside);
                            const double way = left ? planOf(p) : wide - planOf(p);
                            return pressed(p, (way < eAcross / 10.0 ? corner * a[0] + (1.0 - corner) * a[1] : flatFar(way, a[2])) - inside);
                        });
                        wind.push_back({"W" + std::to_string(wind.size() + 1), std::string("wind on the roof's ") + (left ? "low" : "high") + " eaves: the roof " + (near ? "pressed" : "sucked") + ", " + (blown ? "pressure" : "suction") + " inside", std::move(load)});
                    }
                }
        }
        for (const bool left : {true, false}) {
            if (f.mono || (!left && !lopsided)) continue;
            for (const bool near : {false, true}) {
                if (flat && near) continue;
                if (!flat && near && roof.low[1] == roof.high[1] && roof.low[2] == roof.high[2]) continue;
                for (const bool far : {false, true}) {
                    for (const bool blown : {true, false}) {
                        const double inside = blown ? f.insidePressure : f.insideSuction;
                        const auto& a = near ? roof.high : roof.low;
                        const auto& b = far ? roof.high : roof.low;
                        FrameLoad load = each([&](const Piece& p) {
                            const FrameMember& m = memberOf(p);
                            if (m.kind != Kind::Rafter) return pressed(p, (m.right != left ? D : E) - inside);
                            const bool windward = m.right != left;
                            const double way = left ? planOf(p) : wide - planOf(p);
                            const bool first1 = way < f.span;    // of several aisles the one the wind comes to
                            double cp = 0.0;
                            if (flat) {
                                cp = way < eAcross / 10.0 ? corner * b[0] + (1.0 - corner) * b[1] : way < eAcross / 2.0 ? b[2] : b[3];
                            } else if (!first1) {
                                cp = windward ? b[2] : b[3];    // 7.2.7(2): F, G and J on the first one alone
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
                const double plan = f.aisles > 1 || f.mono ? std::min(planOf(p), wide - planOf(p)) : (p.from + p.to) / 2.0 * plain.cos;
                if (f.mono) {
                    const auto one = monopitchAlong(f.slope);
                    return pressed(p, edge * (plan < eAlong / 4.0 ? one[planOf(p) < wide / 2.0 ? 1 : 0] : one[2]) + next * one[3] + rest * one[4] - inside);
                }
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
                for (const int node : plain.valleys) more.nodes[static_cast<std::size_t>(node)][1] += way * f.bracedInner * 1000.0;
                wind.push_back({"W" + std::to_string(wind.size() + 1), words + (way > 0.0 ? ", the bracing lifting the columns" : ", the bracing pressing the columns"), std::move(more), way > 0.0 ? f.innerFoot : 0.0, way * f.bracedRafter, way > 0.0 ? f.bracedFoot : 0.0});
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
    int hung = -1;       // the node a lean-to hangs on
    if (f.side.where > 0) {
        // The lower roof beside it: on the column's outer flange, pushed and pulled with the wind.
        const double x = f.side.where == 1 ? 0.0 : f.width(), out = f.side.where == 1 ? -1.0 : 1.0;
        int node = -1;
        for (std::size_t i = 0; i < plain.frame.nodes.size(); ++i)
            if (plain.under[i] == 0 && std::fabs(plain.frame.nodes[i].x - x) < 1.0 && std::fabs(plain.frame.nodes[i].y - f.side.height) < 30.0) node = static_cast<int>(i);
        hung = node;
        if (node < 0) return std::nullopt;
        const auto hang = [&](FrameLoad& load, double press, double level) {   // kN down, kN towards the hall
            auto& at = load.nodes[static_cast<std::size_t>(node)];
            at[0] += -out * level * 1000.0, at[1] -= press * 1000.0, at[2] -= press * 1000.0 * out * column->d.h / 2.0;
        };
        hang(dead[0].load, f.side.dead, 0.0);
        for (Action& s : snow) hang(s.load, f.side.snow, 0.0);
        for (Action& w : wind) {
            // Towards it from its own side, off it with the wind from the other side or along.
            const bool own = w.text.find(f.side.where == 1 ? "from the left" : "from the right") != std::string::npos || (f.mono && w.text.find(f.side.where == 1 ? "low eaves" : "high eaves") != std::string::npos);
            const bool press = own && (f.slope < 5.0 || w.text.find("near side pressed") != std::string::npos || w.text.find("the roof pressed") != std::string::npos);
            hang(w.load, press ? f.side.down : -f.side.up, own ? f.side.push : -f.side.pull);
        }
    }
    for (Action& a : wind) a.psi = f.psiWind;
    for (Action& a : crane) a.psi = f.psiCrane;
    // --- Temperature -------------------------------------------------------------------------
    if (f.heat > 0.0) {
        for (const double way : {1.0, -1.0}) {
            FrameLoad load = plain.frame.noLoad();
            load.heat.assign(count, way * kSteelStretch * f.heat);
            heat.push_back({"T" + std::to_string(heat.size() + 1), way > 0.0 ? "the frame warmer than when it was put up" : "the frame colder than when it was put up", std::move(load), 0.0, 0.0, 0.0, f.psiHeat});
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
        const double beside = hung >= 0 ? f.side.weight * 1000.0 : 0.0;       // N, a lean-to the hall holds upright
        const auto shaken = [&](FrameLoad& load, double force) { if (hung >= 0) load.nodes[static_cast<std::size_t>(hung)][0] += force; };
        shaken(level, beside);
        const auto sways = plain.frame.solve(level);
        if (!sways) return std::nullopt;
        double wu = 0.0, wuu = 0.0, all = 0.0;
        const auto moveOf = [&](std::size_t i) { return (sways->moves[static_cast<std::size_t>(plain.frame.bars[i].a)][0] + sways->moves[static_cast<std::size_t>(plain.frame.bars[i].b)][0]) / 2.0; };
        for (std::size_t i = 0; i < count; ++i) {
            const double w = weighs[i] * std::fabs(plain.pieces[i].to - plain.pieces[i].from), u = moveOf(i);
            wu += w * u, wuu += w * u * u, all += w;
        }
        const double hungMove = hung >= 0 ? sways->moves[static_cast<std::size_t>(hung)][0] : 0.0;
        wu += beside * hungMove, wuu += beside * hungMove * hungMove, all += beside;
        c.period = 2.0 * kPi * std::sqrt(wuu / (kGravity * 1000.0 * wu));
        // 4.3.3.2.4: what the hall's twist adds to a frame off its middle; this one stands a bay from the gable.
        c.quakeShare = 1.0 + 0.6 * std::max(0.0, 0.5 - 1.0 / f.bays);
        c.quakeWeight = all / 1000.0;
        c.quakeForce = c.spectrum.design(c.period) * c.quakeWeight * c.quakeShare;
        FrameLoad push = plain.frame.noLoad();
        for (std::size_t i = 0; i < count; ++i) push.bars[i] = {c.quakeForce * 1000.0 * weighs[i] * moveOf(i) / wu, 0.0};
        shaken(push, c.quakeForce * 1000.0 * beside * hungMove / wu);
        const auto moved = plain.frame.solve(push);
        if (!moved) return std::nullopt;
        c.quakeDrift = (f.quake.importance >= 2 ? 0.4 : 0.5) * c.spectrum.q * std::fabs(moved->moves[static_cast<std::size_t>(plain.leftEaves)][0]);
        c.useQuakeDrift = c.quakeDrift / (0.0075 * f.eaves);   // 4.4.3.2: cladding that gives
        const bool both = f.quakeColumn > 0.0 || f.quakeRafter > 0.0;
        const auto shake = [&](double across, double along, const std::string& text) {
            FrameLoad load = plain.frame.noLoad();
            load.add(push, across);
            for (const int node : {plain.leftEaves, plain.rightEaves}) load.nodes[static_cast<std::size_t>(node)][1] += along * f.quakeColumn * 1000.0;
            for (const int node : plain.valleys) load.nodes[static_cast<std::size_t>(node)][1] += along * f.quakeInner * 1000.0;
            quake.push_back({"E" + std::to_string(quake.size() + 1), text, std::move(load), along > 0.0 ? along * f.quakeInner * f.spacing / f.eaves : 0.0, std::fabs(along) * f.quakeRafter, along > 0.0 ? along * f.quakeColumn * f.spacing / f.eaves : 0.0});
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
        hitAt = std::min(vehicle.height, 0.8 * underLeft);
        for (int row = 0; row <= f.aisles; ++row) {
            const bool left = row == 0, between1 = row > 0 && row < f.aisles;
            if (!lopsided && row > f.aisles / 2 && row > 0) continue;   // the other side is its mirror
            int node = -1;
            for (std::size_t i = 0; i < plain.frame.nodes.size(); ++i)
                if (std::fabs(plain.frame.nodes[i].x - row * f.span) < 1.0 && std::fabs(plain.frame.nodes[i].y - hitAt) < 30.0) node = static_cast<int>(i);
            if (node < 0) return std::nullopt;
            for (const double way : {1.0, -1.0}) {
                FrameLoad load = plain.frame.noLoad();
                load.nodes[static_cast<std::size_t>(node)][0] = way * vehicle.force * 1000.0;
                hits.push_back({"A" + std::to_string(hits.size() + 1), between1 ? std::string("a vehicle into a column between two aisles, from the ") + (way > 0.0 ? "left" : "right") : std::string("a vehicle into the ") + (left ? "left" : "right") + " column, from " + ((way > 0.0) == left ? "outside" : "inside"), std::move(load)});
            }
        }
        // Along the hall the column spans from its foot to where it is first held.
        const double held = c.holdsColumn[1];
        c.hitMoment = vehicle.force * hitAt * std::max(held - hitAt, 0.0) / held / 1000.0;
        c.hitFoot = vehicle.force * std::max(held - hitAt, 0.0) / held;
        hits.push_back({"A" + std::to_string(hits.size() + 1), "a vehicle into a column along the hall", plain.frame.noLoad(), 0.0, 0.0, c.hitFoot});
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
            const double lean = c.sway0 * std::min(n.y, f.eaves);
            if (plain.under[i] != 1) {
                const double tall = n.x > wide - 1.0 ? f.rightEaves() : f.eaves, t = n.y / tall;
                n.x += way * (lean + 4.0 * c.bowColumn * (tall / f.eaves) * t * (1.0 - t));
            } else {
                const double in = std::fmod(n.x, f.span), t = f.mono ? n.x / f.span : std::min(in, f.span - in) / (f.span / 2.0);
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
        for (const auto& [factor, action] : mix.parts) chord += factor * action->chord, out.foot += factor * action->foot, out.innerFoot += factor * action->innerFoot;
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
                    const std::size_t node = static_cast<std::size_t>(end == 0 ? plain.frame.bars[i].a : plain.frame.bars[i].b);
                    const FrameNode& n = plain.frame.nodes[node];
                    const double s = end == 0 ? p.from : p.to, off = f.mono ? 1.0 - 2.0 * s / rafterLength : 1.0 - s / rafterLength;
                    one.stations.push_back({n.x, n.y, p.member, s, e.N / 1000.0 + (isRafter(p) ? chord * (1.0 - off * off) : 0.0), e.V / 1000.0, e.M / 1e6});
                    one.moved.push_back({result->moves[node][0], result->moves[node][1]});
                }
            }
            const auto& l = result->reactions[static_cast<std::size_t>(plain.bases[0])];
            const auto& r = result->reactions[static_cast<std::size_t>(plain.bases[1])];
            for (std::size_t i = 2; i < plain.bases.size(); ++i) {
                const auto& n = result->reactions[static_cast<std::size_t>(plain.bases[i])];
                one.baseInner.push_back({n[0] / 1000.0, n[1] / 1000.0, n[2] / 1e6});
            }
            one.baseLeft = {l[0] / 1000.0, l[1] / 1000.0, l[2] / 1e6};
            one.baseRight = {-r[0] / 1000.0, r[1] / 1000.0, -r[2] / 1e6};
            one.sway = std::max(std::fabs(result->moves[static_cast<std::size_t>(plain.leftEaves)][0]), std::fabs(result->moves[static_cast<std::size_t>(plain.rightEaves)][0]));
            for (std::size_t i = 0; i < plain.frame.nodes.size(); ++i) {
                if (f.mono ? plain.under[i] != 1 : std::find(plain.ridges.begin(), plain.ridges.end(), static_cast<int>(i)) == plain.ridges.end()) continue;
                if (const double down1 = -result->moves[i][1]; std::fabs(down1) > std::fabs(one.sag)) one.sag = down1;
            }
            const int number = static_cast<int>(c.combinations.size());
            if (!mix.service && side == 0) {
                double sum = l[1] + r[1];
                for (std::size_t i = 2; i < plain.bases.size(); ++i) sum += result->reactions[static_cast<std::size_t>(plain.bases[i])][1];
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
    c.inner.name = "Column between two aisles";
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
    std::vector<std::array<std::size_t, 2>> ranges(plain.members.size());  // the stations of each member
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
        for (std::size_t member = 0; member < plain.members.size(); ++member) {
            const FrameMember& own = plain.members[member];
            const bool isColumn = own.kind != Kind::Rafter, isInner1 = own.kind == Kind::Inner;
            FrameMemberCheck& m = isInner1 ? c.inner : isColumn ? c.column : c.rafter;
            const Rolled& r = isInner1 ? *inner : isColumn ? *column : *rafter;
            const double begin = isColumn ? 0.0 : own.face, end = isColumn ? own.under : endAt;
            // Sections, from the column's face on and up to the haunch's underside.
            for (std::size_t i = ranges[member][0]; i < ranges[member][1]; ++i) {
                const FrameStation& at = comb.stations[i];
                if (at.s < begin - 1.0 || at.s > end + 1.0) continue;
                const Piece& p = plain.pieces[i / 2];
                const double deep = isColumn ? 0.0 : haunchAt(f, own, at.s);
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
            std::vector<double> holds = isInner1 ? std::vector<double>{0.0, own.under} : !isColumn ? c.holdsRafter : own.right ? c.holdsRight : c.holdsColumn;
            if (!isColumn) holds.front() = own.face;
            const auto at = [&](double s) {
                for (std::size_t i = ranges[member][0]; i + 1 < ranges[member][1]; i += 2) {
                    const FrameStation &a = comb.stations[i], &b = comb.stations[i + 1];
                    const double low = std::min(a.s, b.s), high = std::max(a.s, b.s);
                    if (s < low - 1e-6 || s > high + 1e-6) continue;
                    const double t = (s - a.s) / (b.s - a.s);
                    return FrameStation{0.0, 0.0, 0, s, a.N + (b.N - a.N) * t, 0.0, a.M + (b.M - a.M) * t};
                }
                return FrameStation{};
            };
            // What the inside flange is pressed with where a brace holds it.
            const auto pressedAt = [&](double s, double height, double& most) {
                const FrameStation here = at(s);
                most = std::max(most, std::max(-here.M, 0.0) * 1000.0 / height + here.N / 2.0);
            };
            if (isInner1) {
                // Held at its head and its foot alone.
            } else if (isColumn) {
                for (std::size_t i = 0; i < c.holdForce.size(); ++i) pressedAt(holds[i + 1], r.d.h - r.d.tf, c.holdForce[i]);
            } else {
                for (std::size_t i = 0; i < c.flyAt.size(); ++i) pressedAt(holds[i + 1], r.d.h - r.d.tf + haunchAt(f, own, holds[i + 1]), c.flyForce[i]);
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
                const bool haunched = !isColumn && haunchAt(f, own, (from1 + to1) / 2.0) > r.d.tf;
                const double lambda1 = isInner1 ? kPi * std::sqrt(kE / r.fy) : isColumn ? lambda1c : lambda1r;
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
                        const FrameSection sec = sectionWith(r, std::max(haunchAt(f, own, s.s), r.d.tf + 0.1), r.d.tf, r.d.tw);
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
        FrameCombination& into = c.combinations[number];
        into.ridges.assign(plain.ridges.size(), {});
        into.inner.assign(plain.valleys.size(), {});
        for (std::size_t member = 0; member < plain.members.size(); ++member) {
            const FrameMember& own = plain.members[member];
            if (own.kind != Kind::Rafter) continue;
            const std::size_t aisle = static_cast<std::size_t>(own.aisle);
            for (std::size_t i = ranges[member][0]; i < ranges[member][1]; ++i) {
                const FrameStation& s = comb.stations[i];
                const double way = own.right ? 1.0 : -1.0;  // of V sin in the level force
                const double level = s.N * plain.cos + way * s.V * plain.sin, up = std::fabs(s.N * plain.sin - way * s.V * plain.cos);
                const std::array<double, 3> here = {-s.M, up, level};
                if (std::fabs(s.s - own.face) < 1.0) {
                    if (own.right ? own.aisle + 1 < f.aisles : own.aisle > 0) into.inner[own.right ? aisle : aisle - 1][own.right ? 0 : 1] = here;
                    else take(c.corner, c.cornerUp, -s.M, level, up), into.joints[own.right ? 1 : 0] = here;
                }
                if (f.mono) {
                    if (std::fabs(s.s - endAt) < 1.0) into.joints[1] = here;
                    continue;
                }
                if (std::fabs(s.s - rafterLength) < 1.0) {
                    take(c.ridge, c.ridgeUp, s.M, level, up);
                    if (up >= into.joints[2][1]) into.joints[2] = {s.M, up, level};
                    if (up >= into.ridges[aisle][1]) into.ridges[aisle] = {s.M, up, level};
                }
            }
        }
    }
    // A vehicle along the hall: the column bent about its weak axis beside what it has.
    for (const int id : alongHits) {
        const FrameCombination& k = c.combinations[static_cast<std::size_t>(id)];
        double N = 0.0, M = 0.0, innerN = 0.0, innerM = 0.0;
        for (std::size_t member = 0; member < plain.members.size(); ++member)
            for (std::size_t i = ranges[member][0]; i < ranges[member][1]; ++i) {
                if (plain.members[member].kind == Kind::Inner) innerN = std::max(innerN, k.stations[i].N), innerM = std::max(innerM, std::fabs(k.stations[i].M));
                if (plain.members[member].kind == Kind::Column && k.stations[i].s <= c.holdsColumn[1] + 1.0) N = std::max(N, k.stations[i].N), M = std::max(M, std::fabs(k.stations[i].M));
            }
        if (inner) {
            const double hit = vehicle.force * hitAt * (underInner - hitAt) / underInner / 1000.0;
            const auto m = checkMember(f.innerKind, f.innerSize, f.grade, {.N = innerN, .My = innerM, .Mz = hit, .LcrY = f.eaves, .LcrZ = underInner, .LcrLT = underInner});
            if (!m) return std::nullopt;
            note(c.inner, "A vehicle along the hall: bent both ways and buckling", hit, 0.0, "kN·m", m->worst, "EN 1991-1-7 4.3, 6.3.3", id, hitAt);
        }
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
    for (const FrameMemberCheck* m : {&c.column, &c.rafter, &c.inner})
        for (const FrameUse& u : m->uses) decides(u.use, m->name + ": " + u.name);
    decides(c.useSway, "Sway at the eaves");
    decides(c.useSag, f.mono ? "Sag of the rafter" : "Sag of the ridge");
    if (f.quake.ground > 0.0) decides(c.useQuakeDrift, "Sway in an earthquake");

    if (c.alphaCr > 0.0 && c.alphaCr < 10.0) c.notes.push_back("the frame sways (αcr under 10): second order counts, and it is in the forces");
    if (c.alphaCr > 0.0 && c.alphaCr < 1.2) c.notes.push_back("αcr is near 1: a stiffer frame is wanted");
    c.notes.push_back("the haunches are cut from the rafter's own section: its flange and web thickness");
    c.notes.push_back("the frame is the first one behind the gable: it has the most of the wind's edge zones");
    if (f.wind > 0.0 && f.spacing * 0.5 > eAcross / 4.0 + 1.0) c.notes.push_back("the corner zones F do not reach this frame");
    if (f.aisles > 1) c.notes.push_back("the wind on the roofs behind the first one is not lowered: on the safe side"), c.notes.push_back("the columns between two aisles are held along the hall at their heads and feet alone");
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
    double beta = 1.0;           // how much of the moment the column's web panel shears by
};
double tens(double value) { return std::ceil(value / 10.0 - 1e-9) * 10.0; }

// The end plate that carries every one of 'all' (+ M the way the joint is made for), tried from
// the light ones up. 'least' starts it off.
double findEndPlate(EndPlateJoint& j, const std::vector<Forces>& all) {
    const auto beam = rolledDimensions(j.beamKind, j.beamSize);
    const RolledDimensions post = rolledDimensions(j.columnKind, j.columnSize).value_or(RolledDimensions{});
    if (!beam || (j.column && post.b <= 0.0)) return 99.0;
    const auto put = [](EndPlateJoint joint, const Forces& f) {
        joint.beta = std::max(joint.beta, f.beta);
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

// The base: a plate all round the column, two anchors a side, deeper and thicker as needed.
double findBase(ColumnBase& b, const std::string& grade, bool fixed, ToolboxKind kind, const std::string& size, std::vector<Forces> feet) {
    const auto column = rolledDimensions(kind, size);
    if (!column) return 99.0;
    b.columnKind = kind, b.columnSize = size, b.columnGrade = grade, b.plateGrade = grade;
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
            t.outside = fixed || column->h < 260.0;
            t.ea = tens(1.5 * d + b.af * std::sqrt(2.0) + 12.0);
            t.lp = tens(column->h + (t.outside ? 2.0 * t.ea + 4.0 * d : 60.0));
            t.wa = t.outside ? tens(0.6 * column->b) : tens(std::max(0.5 * column->b, column->tw + 2.0 * column->r + 2.2 * d));
            t.bp = tens(std::max(column->b + 40.0, t.wa + 4.0 * d));
            const double use = worstOf(t, false);
            if (use < least) least = use, best = t;
            if (use <= 1.0) {
                const double whole = worstOf(t, true);
                b = t;
                return whole;
            }
        }
    }
    const double use = worstOf(best, true);
    b = best;
    return use;
}

}  // namespace

double designBase(ColumnBase& base, ToolboxKind kind, const std::string& size, const std::string& grade, bool fixed, const std::vector<std::array<double, 4>>& feet) {
    std::vector<Forces> all;
    for (const auto& each : feet) all.push_back({each[2], std::fabs(each[0]), each[1], std::fabs(each[3])});
    return findBase(base, grade, fixed, kind, size, std::move(all));
}

PortalJoints portalJoints(const PortalFrame& given, const PortalCheck& c) {
    const PortalFrame f = given.settled();
    PortalJoints out;
    const auto column = rolledDimensions(f.columnKind, f.columnSize), rafter = rolledDimensions(f.rafterKind, f.rafterSize);
    if (!column || !rafter || !c.refuses.empty()) return out;
    std::vector<Forces> corner, ridge, high, inner;
    std::vector<Forces> feet, innerFeet;
    for (const FrameCombination& each : c.combinations) {
        if (each.service) continue;
        for (std::size_t i = 0; i < 2; ++i) (f.mono && i == 1 ? high : corner).push_back({each.joints[i][0], each.joints[i][1], each.joints[i][2]});
        for (const auto& r : each.ridges) ridge.push_back({r[0], r[1], r[2]});
        for (const auto& pair : each.inner)
            for (std::size_t i = 0; i < 2; ++i) {
                const double own = pair[i][0], other = pair[1 - i][0];
                inner.push_back({own, pair[i][1], pair[i][2], 0.0, std::fabs(own) < 1.0 ? 1.0 : std::clamp(std::fabs(own - other) / std::fabs(own), 1.0, 2.0)});
            }
        for (const auto& b : each.baseInner) innerFeet.push_back({std::fabs(b[2]), std::fabs(b[0]), b[1], each.innerFoot});
        feet.push_back({std::fabs(each.baseLeft[2]), std::fabs(each.baseLeft[0]), each.baseLeft[1], each.foot});
        feet.push_back({std::fabs(each.baseRight[2]), std::fabs(each.baseRight[0]), each.baseRight[1], each.foot});
    }
    // A combination that asks no more of a joint than another in any way is left out.
    const auto thin = [](std::vector<Forces>& all) {
        std::vector<Forces> kept;
        for (const Forces& a : all) {
            const bool covered = std::any_of(kept.begin(), kept.end(), [&](const Forces& b) { return a.M * b.M >= 0.0 && b.beta >= a.beta - 0.01 && std::fabs(b.M) >= std::fabs(a.M) - 0.5 && b.V >= a.V - 0.5 && std::fabs(b.N - a.N) < 6.0; });
            if (!covered) kept.push_back(a);
        }
        all = std::move(kept);
    };
    const auto byMoment = [](const Forces& a, const Forces& b) { return std::fabs(a.M) > std::fabs(b.M); };
    for (auto* all : {&corner, &ridge, &high, &inner}) {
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
    const EndPlateJoint plain = e;
    out.useCorner = findEndPlate(e, corner);
    if (f.mono) {
        // The same turned over: its beam falls away from the column.
        out.high = plain;
        out.high->slope = -f.slope;
        out.useHigh = findEndPlate(*out.high, high);
    }
    if (f.aisles > 1) {
        // Nothing stands over the rafters there: the valley's gutter runs through.
        out.inner = plain;
        out.inner->columnKind = f.innerKind, out.inner->columnSize = f.innerSize;
        out.inner->extended = false;
        out.inner->columnTop = 20.0;
        out.useInner = findEndPlate(*out.inner, inner);
    }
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
    out.useRidge = f.mono ? 0.0 : findEndPlate(r, ridge);

    out.useBase = findBase(out.base, f.grade, f.fixedBase, f.columnKind, f.columnSize, feet);
    if (f.aisles > 1) {
        out.innerBase = ColumnBase{};
        out.useInnerBase = findBase(*out.innerBase, f.grade, f.fixedBase, f.innerKind, f.innerSize, innerFeet);
    }
    return out;
}

std::optional<PortalFrame> designPortal(const PortalFrame& given) {
    PortalFrame f = given.settled();
    const auto ordered = [](ToolboxKind kind) {
        std::vector<std::pair<double, std::string>> out;
        for (const std::string& size : toolboxSizes(kind))
            if (const auto v = toolboxSection(kind, size)) out.push_back({v->mass, size});
        std::sort(out.begin(), out.end());
        return out;
    };
    const auto columns = ordered(f.columnKind), rafters = ordered(f.rafterKind), inners = f.aisles > 1 ? ordered(f.innerKind) : std::vector<std::pair<double, std::string>>{{0.0, f.innerSize}};
    if (columns.empty() || rafters.empty() || inners.empty()) return std::nullopt;
    const bool haunched = given.haunchDepth > 0.0;
    std::size_t i = 0, j = 0, n = 0;
    // Nothing lighter than this can be right: skip the first ones by the span and the height.
    while (j + 1 < rafters.size() && rolledDimensions(f.rafterKind, rafters[j].second)->h < f.span / 90.0) ++j;
    while (i + 1 < columns.size() && rolledDimensions(f.columnKind, columns[i].second)->h < f.eaves / 60.0) ++i;
    if (f.aisles > 1)
        while (n + 1 < inners.size() && rolledDimensions(f.innerKind, inners[n].second)->h < f.eaves / 60.0) ++n;
    const auto fit = [&](std::size_t column, std::size_t rafter) {
        f.columnSize = columns[column].second;
        f.rafterSize = rafters[rafter].second;
        f.innerSize = inners[n].second;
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
        if (f.aisles > 1 && (!c || c->inner.worst > 1.0 || !c->refuses.empty()) && n + 1 < inners.size()) {
            ++n;
            if (c && c->refuses.empty() && c->column.worst <= 1.0 && c->rafter.worst <= 1.0) continue;
        }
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
        if (f.aisles > 1 && n > 0) {
            --n;
            const auto c = fit(i, j);
            if (c && c->worst <= 1.0) less = true;
            else ++n;
        }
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
