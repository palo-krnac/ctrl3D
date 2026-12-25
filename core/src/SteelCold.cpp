#include "ctrl3d/core/SteelCold.h"

#include <algorithm>
#include <cmath>
#include <vector>

namespace ctrl3d::core {

namespace {

constexpr double kPi = 3.14159265358979323846, kE = 210000.0, kNu = 0.3;

// EN 1993-1-5 4.4: internal parts and outstands.
double internal(double slender, double psi) {
    return slender <= 0.5 + std::sqrt(0.085 - 0.055 * psi) ? 1.0 : std::min(1.0, (slender - 0.055 * (3.0 + psi)) / (slender * slender));
}
double outstand(double slender) { return slender <= 0.748 ? 1.0 : std::min(1.0, (slender - 0.188) / (slender * slender)); }

// A thin part: from y0 to y1 upright, or flat at y0 = y1 with this area. Heights from the lower flange.
struct Strip {
    double area = 0.0, y0 = 0.0, y1 = 0.0;
};
struct Sums {
    double A = 0.0, y = 0.0, I = 0.0;
};
Sums sumOf(const std::vector<Strip>& all) {
    Sums s;
    for (const Strip& each : all) s.A += each.area, s.y += each.area * (each.y0 + each.y1) / 2.0;
    s.y /= s.A;
    for (const Strip& each : all) {
        const double d = (each.y0 + each.y1) / 2.0 - s.y, l = each.y1 - each.y0;
        s.I += each.area * (d * d + l * l / 12.0);
    }
    return s;
}

}  // namespace

bool isColdFormed(ToolboxKind kind) { return kind == ToolboxKind::ZPurlin || kind == ToolboxKind::CPurlin; }

std::optional<ColdSection> coldSection(ToolboxKind kind, const std::string& size) {
    if (!isColdFormed(kind)) return std::nullopt;
    const auto d = coldDimensions(kind, size);
    const auto v = toolboxSection(kind, size);
    if (!d || !v) return std::nullopt;
    ColdSection c = coldSection(*d);
    // The real section's rounded corners take the same share off the whole and the effective one.
    const double core = c.t / d->t, I = v->Iy * core / c.Igross, W = v->Wely * core / c.Wgross;
    c.Igross *= I, c.Ieff *= I, c.Wgross *= W, c.Weff *= W;
    return c;
}

ColdSection coldSection(const ColdDimensions& d) {
    ColdSection c;
    c.t = d.t - 0.04;                       // 3.2.4: without 275 g/m² of zinc
    c.bp = d.b - d.t, c.cp = d.c - d.t / 2.0, c.hp = d.h - d.t;
    const double eps = std::sqrt(235.0 / kColdYield), t = c.t;
    const auto slenderOf = [&](double width, double k) { return width / t / (28.4 * eps * std::sqrt(k)); };
    // The pressed flange and its lip (5.5.3.2), the edge's own buckling found by turns.
    const double lipRatio = c.cp / c.bp, kLip = lipRatio <= 0.35 ? 0.5 : 0.5 + 0.83 * std::cbrt(std::pow(lipRatio - 0.35, 2.0));
    double chi = 1.0, inner = 0.0, outer = 0.0, lip = 0.0;
    for (int round = 0; round < 20; ++round) {
        const double less = std::sqrt(chi);
        const double flange = internal(slenderOf(c.bp, 4.0) * (round == 0 ? 1.0 : less), 1.0);
        if (round == 0) c.flange = flange, inner = 0.5 * flange * c.bp;
        outer = 0.5 * flange * c.bp;
        c.lip = outstand(slenderOf(c.cp, kLip) * (round == 0 ? 1.0 : less));
        lip = c.lip * c.cp;
        const double As = t * (outer + lip), sum = outer + lip;
        const double Is = outer * t * t * t / 12.0 + lip * lip * lip * t / 12.0 + outer * t * std::pow(lip * lip / (2.0 * sum), 2.0) + lip * t * std::pow(lip / 2.0 - lip * lip / (2.0 * sum), 2.0);
        const double b1 = c.bp - outer * outer / (2.0 * sum);
        const double K = kE * t * t * t / (4.0 * (1.0 - kNu * kNu)) / (b1 * b1 * c.hp + b1 * b1 * b1);   // the other flange is pulled
        const double critical = 2.0 * std::sqrt(K * kE * Is) / As, slender = std::sqrt(kColdYield / critical);
        const double next = slender <= 0.65 ? 1.0 : slender < 1.38 ? 1.47 - 0.723 * slender : 0.66 / slender;
        const bool settled = std::fabs(next - chi) < 1e-4;
        chi = next;
        if (settled) break;
    }
    c.stiffener = chi;
    // Pressed on top. The web by its neutral axis with the flange as it is.
    const auto section = [&](double e1, double e2, bool whole) {
        std::vector<Strip> all = {{t * c.bp, 0.0, 0.0}, {t * c.cp, 0.0, c.cp}};
        const double edge = whole ? 1.0 : chi;
        all.push_back({t * (whole ? c.bp / 2.0 : inner), c.hp, c.hp});
        all.push_back({t * (whole ? c.bp / 2.0 : outer) * edge, c.hp, c.hp});
        const double l = whole ? c.cp : lip;
        all.push_back({t * l * edge, c.hp - l, c.hp});
        if (e1 + e2 >= c.hp - 1e-9) all.push_back({t * c.hp, 0.0, c.hp});
        else all.push_back({t * e2, 0.0, e2}), all.push_back({t * e1, c.hp - e1, c.hp});
        return sumOf(all);
    };
    const Sums gross = section(c.hp, 0.0, true), first = section(c.hp, 0.0, false);
    const double pressed = c.hp - first.y, psi = -first.y / pressed;
    const double k = psi > -1.0 ? 7.81 - 6.29 * psi + 9.78 * psi * psi : 5.98 * (1.0 - psi) * (1.0 - psi);
    c.web = internal(slenderOf(c.hp, k), psi);
    const double held = c.web * pressed, e1 = c.web >= 1.0 ? c.hp : 0.4 * held, e2 = c.web >= 1.0 ? 0.0 : first.y + 0.6 * held;
    const Sums eff = section(e1, e2, false);
    c.Igross = gross.I, c.Ieff = eff.I;
    c.Wgross = gross.I / std::max(gross.y, c.hp - gross.y), c.Weff = eff.I / std::max(eff.y, c.hp - eff.y);
    // 6.1.5: the web, supported on its cleats.
    const double slenderWeb = 0.346 * c.hp / t * std::sqrt(kColdYield / kE);
    const double fbv = slenderWeb <= 0.83 ? 0.58 * kColdYield : slenderWeb < 1.40 ? 0.48 * kColdYield / slenderWeb : 0.67 * kColdYield / (slenderWeb * slenderWeb);
    c.Vb = c.hp * t * fbv / 1000.0;
    {
        const double w = c.hp / 5.0, A = t * (w + c.bp + c.cp), x = t * (c.bp * c.bp / 2.0 + c.cp * c.bp) / A;
        c.Ifz = t * (w * x * x + c.bp * c.bp * c.bp / 12.0 + c.bp * std::pow(c.bp / 2.0 - x, 2.0) + c.cp * std::pow(c.bp - x, 2.0));
        c.Wfz = c.Ifz / std::max(x, c.bp - x);
        c.ifz = std::sqrt(c.Ifz / A);
    }
    return c;
}

std::optional<ColdUse> coldUse(ToolboxKind kind, const std::string& size, double span, double between, double q, bool held) {
    const auto s = coldSection(kind, size);
    const auto d = coldDimensions(kind, size);
    const auto v = toolboxSection(kind, size);
    if (!s || !d || !v || span <= 0.0 || between <= 0.0) return std::nullopt;
    ColdUse u;
    const double M = std::fabs(q) * span * span / 8e6, V = std::fabs(q) * span / 2000.0, h = d->h, a = d->b / 2.0;
    const double bending = M * 1e6 / s->Weff;
    u.shear = V / s->Vb;
    u.held = bending / kColdYield;
    // Figure 10.3: a Z by its product of inertia, a C by its shear centre; pulled, the screw stands off the web.
    if (kind == ToolboxKind::ZPurlin) {
        const double own = std::fabs(v->Iyz) / v->Iy * 0.5;
        u.kh = q >= 0.0 ? own : std::fabs(own - a / h);
    } else {
        // Behind the web's middle: b² h² t / Iy (1/4 + c / 2b - 2 c³ / 3 h² b).
        const double centre = s->bp * s->bp * s->hp * s->hp * s->t / s->Igross * (0.25 + s->cp / (2.0 * s->bp) - 2.0 * std::pow(s->cp, 3.0) / (3.0 * s->hp * s->hp * s->bp));
        u.kh = q >= 0.0 ? centre / h : (centre + a) / h;
    }
    if (held) {
        // (10.15b), (10.16), Table 10.3: a trapezoidal sheet screwed in every trough, pulled off.
        const double CD = 2600.0 * std::pow(std::min(d->b, 125.0) / 100.0, 2.0);   // N·mm/mm
        u.K = 1.0 / (4.0 * (1.0 - kNu * kNu) * h * h * (s->hp + 2.0 * a + d->b) / (kE * std::pow(s->t, 3.0)) + h * h / CD);
    }
    const double qh = u.kh * std::fabs(q);
    u.R = u.K * std::pow(between, 4.0) / (std::pow(kPi, 4.0) * kE * s->Ifz);
    if (q < 0.0) {
        // Its free flange is pressed: bent sideways between its holds and buckling there.
        const double less = (1.0 - 0.0225 * u.R) / (1.0 + 1.013 * u.R);
        u.Mfz = std::max(less, 0.0) * qh * between * between / 8e6;
        const bool rods = between < 0.9 * span;
        const double r = std::min(u.R, 200.0);
        const double share = rods ? 0.800 * std::pow(1.0 + 6.75 * std::pow(r, 1.49), -0.155) : 0.694 * std::pow(1.0 + 5.45 * std::pow(r, 1.27), -0.168);   // Table 10.2b
        u.length = std::min(1.0, u.R > 0.0 ? share : 1.0) * between;
        const double slender = u.length / s->ifz / (kPi * std::sqrt(kE / kColdYield));
        if (slender > 0.4) {   // 6.3.2.3, curve b
            const double phi = 0.5 * (1.0 + 0.34 * (slender - 0.4) + 0.75 * slender * slender);
            u.chi = std::min({1.0, 1.0 / (phi + std::sqrt(phi * phi - 0.75 * slender * slender)), 1.0 / (slender * slender)});
        }
        const double side = u.Mfz * 1e6 / s->Wfz;
        u.free = (bending + side) / kColdYield;
        u.buckling = (bending / u.chi + side) / kColdYield;
    } else if (!held) {
        u.Mfz = qh * between * between / 8e6;
        u.free = (bending + u.Mfz * 1e6 / s->Wfz) / kColdYield;
    }
    u.worst = std::max({u.shear, u.held, u.free, u.buckling});
    return u;
}

}  // namespace ctrl3d::core
