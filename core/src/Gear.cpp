#include "ctrl3d/core/Gear.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <locale>
#include <sstream>
#include <tuple>

namespace ctrl3d::core::gear {

namespace {

constexpr double kPi = 3.14159265358979323846;
double rad(double degrees) { return degrees * kPi / 180.0; }
double deg(double radians) { return radians * 180.0 / kPi; }

Point2 rotate(const Point2& p, double angle) {
    const double c = std::cos(angle), s = std::sin(angle);
    return {c * p.x - s * p.y, s * p.x + c * p.y};
}

std::string number(double value, int digits = 3) {
    char text[64];
    std::snprintf(text, sizeof text, "%.*f", digits, value);
    std::string out = text;
    if (out.find('.') != std::string::npos) {
        while (!out.empty() && out.back() == '0') out.pop_back();
        if (!out.empty() && out.back() == '.') out.pop_back();
    }
    if (out == "-0") out = "0";
    return out;
}

// The curves a rack cuts into one side of a tooth space: the root fillet (the trochoid of the rack's
// rounded tip) and the flank (the involute), from the root up to the tip circle, in the gear's own
// frame with the space centred on +y; the side towards smaller angles. 'rootStart' is where the
// root circle meets the fillet.
struct Side {
    std::vector<Point2> fillet;  // from the root circle upwards
    std::vector<Point2> flank;   // from where the fillet ends to the tip circle
    bool undercut = false;       // the two curves crossed and were trimmed
};

// Where a rack point cuts the gear: the rack moved until the point's normal runs through the pitch
// point, and the result taken into the gear's frame. Rack coordinates are transverse, measured from
// the gear's centre (its reference line at y = r + x mn).
Point2 generated(const Point2& p, Point2 n, double r) {
    if (std::fabs(n.y) < 1e-12) n.y = n.y < 0 ? -1e-12 : 1e-12;
    const double u = (p.y - r) * n.x / n.y - p.x;
    return rotate({p.x + u, p.y}, u / r);
}

// The rack's tooth that cuts a gear's tooth space, in its normal section: half its width at the
// reference line, its height below that line, its tip radius, and where the tip radius's centre is.
struct Cutter {
    double halfWidth = 0.0;  // at the reference line
    double depth = 0.0;      // how far its tip reaches below the reference line
    double radius = 0.0;     // ρ of the rounded tip
    double centreX = 0.0;    // of the tip radius
    double alpha = 0.0;      // normal pressure angle, radians
};

Cutter cutterOf(const Spec& g) {
    Cutter c;
    const double m = g.module;
    c.alpha = rad(g.pressureAngle);
    c.halfWidth = (kPi * m / 2.0 + g.thinning) / 2.0;
    c.depth = g.dedendum * m;
    c.radius = std::max(0.0, g.rootRadius * m);
    const double sa = std::sin(c.alpha), ca = std::cos(c.alpha);
    // The tip radius touches the tip line and the flank; it may not reach past the tooth's middle.
    const double limit = (c.halfWidth - c.depth * std::tan(c.alpha)) * ca / (1.0 - sa);
    c.radius = std::min(c.radius, std::max(0.0, limit));
    c.centreX = c.halfWidth - (c.radius - (c.radius - c.depth) * sa) / ca;
    return c;
}

double tipRadiusOf(const Geometry& geo) { return geo.tip / 2.0; }

// Trims a curve that crosses itself where the fillet's trochoid cuts back into the involute.
bool trimCrossing(std::vector<Point2>& fillet, std::vector<Point2>& flank) {
    for (std::size_t j = 1; j < flank.size(); ++j) {
        const Point2 a = flank[j - 1], b = flank[j];
        for (std::size_t i = fillet.size() - 1; i >= 1; --i) {
            const Point2 c = fillet[i - 1], d = fillet[i];
            const double den = (b.x - a.x) * (d.y - c.y) - (b.y - a.y) * (d.x - c.x);
            if (std::fabs(den) < 1e-15) continue;
            const double t = ((c.x - a.x) * (d.y - c.y) - (c.y - a.y) * (d.x - c.x)) / den;
            const double s = ((c.x - a.x) * (b.y - a.y) - (c.y - a.y) * (b.x - a.x)) / den;
            const bool atJoin = j == 1 && i == fillet.size() - 1;
            if (!atJoin && t > 1e-9 && t < 1 - 1e-9 && s > 1e-9 && s < 1 - 1e-9) {
                const Point2 x{a.x + t * (b.x - a.x), a.y + t * (b.y - a.y)};
                fillet.resize(i);
                fillet.push_back(x);
                flank.erase(flank.begin(), flank.begin() + static_cast<std::ptrdiff_t>(j));
                flank.insert(flank.begin(), x);
                return true;
            }
            if (i == 1) break;
        }
    }
    return false;
}

// One side of a tooth space of an external gear.
Side sideOf(const Spec& g, const Geometry& geo, int points) {
    Side side;
    const Cutter c = cutterOf(g);
    const double beta = rad(g.helixAngle), cb = std::cos(beta);
    const double r = geo.reference / 2.0;
    const double ref = r + g.shift * g.module;  // the rack's reference line
    const double ra = tipRadiusOf(geo);
    const double sa = std::sin(c.alpha), ca = std::cos(c.alpha), ta = std::tan(c.alpha);
    // Normal section to transverse: x stretched by 1/cos β, normals squeezed.
    const auto toTransverse = [&](const Point2& p, const Point2& n, Point2& tp, Point2& tn) {
        tp = {p.x / cb, ref + p.y};
        tn = {n.x * cb, n.y};
    };
    const Point2 centre{c.centreX, -c.depth + c.radius};
    // The fillet: from the bottom of the tip radius (normal straight down) to where it meets the flank.
    const int nf = std::max(4, points / 2);
    for (int i = 0; i <= nf; ++i) {
        const double phi = -kPi / 2.0 + (kPi / 2.0 - c.alpha) * i / nf;
        const Point2 n{std::cos(phi), std::sin(phi)};
        Point2 tp, tn;
        toTransverse({centre.x + c.radius * n.x, centre.y + c.radius * n.y}, n, tp, tn);
        side.fillet.push_back(generated(tp, tn, r));
    }
    // The flank: from the tangent point up to where it cuts the tip circle.
    const Point2 n{ca, -sa};
    const double t0 = -(centre.y + c.radius * n.y);  // depth of the tangent point below the line
    const auto flankAt = [&](double t) {  // t: how far below the reference line
        Point2 tp, tn;
        toTransverse({c.halfWidth - t * ta, -t}, n, tp, tn);
        return generated(tp, tn, r);
    };
    const auto radiusAt = [&](double t) {
        const Point2 p = flankAt(t);
        return std::hypot(p.x, p.y);
    };
    double lo = t0, hi = t0 - 6.0 * g.module;
    if (radiusAt(lo) >= ra) {
        side.flank = {side.fillet.back()};
        return side;
    }
    while (radiusAt(hi) < ra && hi > t0 - 60.0 * g.module) hi -= 2.0 * g.module;
    for (int i = 0; i < 80; ++i) {
        const double mid = (lo + hi) / 2.0;
        (radiusAt(mid) < ra ? lo : hi) = mid;
    }
    const double t1 = (lo + hi) / 2.0;
    for (int i = 0; i <= points; ++i) {
        // Closer together near the base circle, where the involute bends most.
        const double s = static_cast<double>(i) / points;
        side.flank.push_back(flankAt(t0 + (t1 - t0) * std::pow(s, 1.4)));
    }
    side.undercut = trimCrossing(side.fillet, side.flank);
    return side;
}

// The gear whose teeth are an internal gear's tooth spaces.
Spec virtualOf(const Spec& g) {
    Spec v = g;
    v.kind = Kind::External;
    v.shift = -g.shift;
    v.addendum = g.dedendum;
    v.dedendum = g.addendum;
    v.rootRadius = 0.2;  // the ring's tip edges, gently rounded
    v.thinning = -g.thinning;
    v.bore = 0.0;
    return v;
}

// An external gear's outline as a loop, counter-clockwise, a tooth on +y.
Loop externalLoop(const Spec& g, int points) {
    const Geometry geo = geometry(g);
    Side side = sideOf(g, geo, points);
    Loop loop;
    if (side.flank.size() < 2) return loop;
    const int z = g.teeth;
    const double pitch = 2.0 * kPi / z;
    const auto mirror = [](const Point2& p) { return Point2{-p.x, p.y}; };
    const std::vector<Point2>& f = side.fillet;  // f.back() is the flank's first point
    const std::vector<Point2>& F = side.flank;
    const bool rootArc = std::fabs(f.front().x) > 1e-7;
    int run = 1;
    LoopEdge arc;
    arc.isArc = true;
    arc.center = {0, 0};
    arc.counterClockwise = true;
    for (int k = 0; k < z; ++k) {
        // The space between tooth k (at 90° + k pitch) and tooth k + 1, built on +y and turned there.
        const double turn = pitch / 2.0 + k * pitch;
        const auto put = [&](const Point2& p, LoopEdge edge) {
            loop.points.push_back(rotate(p, turn));
            loop.edges.push_back(edge);
        };
        LoopEdge smooth;
        // The right side from the tip down: its flank, then its fillet, then the root.
        smooth.smooth = run++;
        for (std::size_t i = F.size(); i-- > 1;) put(F[i], smooth);
        smooth.smooth = run++;
        for (std::size_t i = f.size(); i-- > 1;) put(f[i], smooth);
        const int left = run++;
        if (rootArc) {
            put(f.front(), arc);
            smooth.smooth = left;
            put(mirror(f.front()), smooth);
        } else {
            smooth.smooth = left;
            put(f.front(), smooth);
        }
        // The left side from the root up: its fillet, then its flank, then the next tooth's tip.
        smooth.smooth = left;
        for (std::size_t i = 1; i + 1 < f.size(); ++i) put(mirror(f[i]), smooth);
        smooth.smooth = run++;
        put(mirror(f.back()), smooth);
        for (std::size_t i = 1; i + 1 < F.size(); ++i) put(mirror(F[i]), smooth);
        put(mirror(F.back()), arc);
    }
    return loop;
}

// One tooth of an external gear on +y, from the middle of the space on its right to the middle of
// the space on its left, closed by radial lines down to 'inner' and an arc there: a piece of the rim
// that z copies turned by the pitch make whole.
Loop toothSectorLoop(const Spec& g, double inner, int points) {
    const Geometry geo = geometry(g);
    Side side = sideOf(g, geo, points);
    Loop loop;
    if (side.flank.size() < 2) return loop;
    const double pitch = 2.0 * kPi / g.teeth;
    const double rf = geo.root / 2.0;
    const std::vector<Point2>& f = side.fillet;
    const std::vector<Point2>& F = side.flank;
    const bool rootArc = std::fabs(f.front().x) > 1e-7;
    // Built about the space on +y (whose right side is R = f, F): the tooth to its right sits at
    // 90° - pitch / 2; its other flank is R reflected about that line.
    const double phi = kPi / 2.0 - pitch / 2.0;
    const double c2 = std::cos(2.0 * phi), s2 = std::sin(2.0 * phi);
    const auto reflect = [&](const Point2& p) { return Point2{c2 * p.x + s2 * p.y, s2 * p.x - c2 * p.y}; };
    LoopEdge arc;
    arc.isArc = true;
    arc.center = {0, 0};
    LoopEdge back = arc;
    back.counterClockwise = false;
    const auto put = [&](const Point2& p, LoopEdge e) {
        loop.points.push_back(rotate(p, pitch / 2.0));  // the tooth onto +y
        loop.edges.push_back(e);
    };
    const double start = kPi / 2.0 - pitch;  // the middle of the space on the tooth's right
    LoopEdge smooth;
    if (rootArc) {
        put({rf * std::cos(start), rf * std::sin(start)}, arc);
    }
    // Up the right flank: the reflected fillet, then the reflected flank.
    smooth.smooth = 1;
    for (std::size_t i = 0; i + 1 < f.size(); ++i) put(reflect(f[i]), smooth);
    smooth.smooth = 2;
    for (std::size_t i = 0; i + 1 < F.size(); ++i) put(reflect(F[i]), smooth);
    put(reflect(F.back()), arc);  // the tip
    // Down the left flank, then its fillet.
    smooth.smooth = 3;
    for (std::size_t i = F.size(); i-- > 1;) put(F[i], smooth);
    smooth.smooth = 4;
    for (std::size_t i = f.size(); i-- > 1;) put(f[i], smooth);
    if (rootArc) {
        put(f.front(), arc);
        put({0.0, rf}, LoopEdge{});
    } else {
        put(f.front(), LoopEdge{});
    }
    if (inner > 1e-9) {
        put({0.0, inner}, back);
        put({inner * std::cos(start), inner * std::sin(start)}, LoopEdge{});
    } else {
        put({0.0, 0.0}, LoopEdge{});  // a slice of the whole gear, down to the axis
    }
    return loop;
}

// The same loop the other way round (a hole).
Loop reversed(const Loop& loop) {
    Loop out;
    const std::size_t n = loop.points.size();
    for (std::size_t i = 0; i < n; ++i) out.points.push_back(loop.points[(n - i) % n]);
    if (!loop.edges.empty()) {
        // Edge j of the reversed loop joins its point j to j + 1, which was edge (n - j - 1) mod n.
        for (std::size_t j = 0; j < n; ++j) {
            LoopEdge e = loop.edges[(2 * n - j - 1) % n];
            e.counterClockwise = !e.counterClockwise;
            out.edges.push_back(e);
        }
    }
    return out;
}

Loop circle(double radius) {
    Loop c;
    c.isCircle = true;
    c.center = {0, 0};
    c.radius = radius;
    return c;
}

// How deep a rack is under its teeth' root: as given, else 2 modules, or more for its screws' heads.
double rackHeight(const Spec& g) {
    if (g.rim > 0.0) return g.rim;
    double h = 2.0 * g.module;
    if (g.rackHoles > 0) {
        const double m = g.rackScrew > 0.0 ? g.rackScrew : g.module <= 1.0 ? 4 : g.module <= 1.5 ? 5 : g.module <= 2.0 ? 6 : g.module <= 3.0 ? 8 : g.module <= 4.0 ? 10 : 12;
        if (const auto screw = screwFor(m)) h = std::max(h, screw->counterbore + 4.0);
    }
    return h;
}

// A rack's outline: teeth upwards along x from 0, the reference line at y = 0.
Loop rackLoop(const Spec& g) {
    Loop loop;
    const double beta = rad(g.helixAngle), cb = std::cos(beta);
    const double at = std::atan(std::tan(rad(g.pressureAngle)) / cb);
    const double pt = kPi * g.module / cb;
    const double s = pt / 2.0 - g.thinning / cb;
    const double ha = g.addendum * g.module, hf = g.dedendum * g.module;
    const double rho = std::min(g.rootRadius * g.module, (pt - s) / 2.0);
    const double bottom = -hf - rackHeight(g);
    const double length = g.teeth * pt;
    const double ta = std::tan(at), ca = std::cos(at), sa = std::sin(at);
    const auto add = [&](Point2 p, LoopEdge e = {}) {
        loop.points.push_back(p);
        loop.edges.push_back(e);
    };
    add({0, bottom});
    add({length, bottom});
    add({length, -hf});
    for (int k = g.teeth - 1; k >= 0; --k) {
        const double xc = (k + 0.5) * pt;
        const double yc = -hf + rho;
        // Right of the tooth: the fillet from the root up to the flank, the flank, the tip.
        const double cxr = xc + s / 2.0 - yc * ta + rho / ca;
        LoopEdge fillet;
        fillet.isArc = true;
        fillet.counterClockwise = false;
        if (rho > 1e-9) {
            fillet.center = {cxr, yc};
            add({cxr, -hf}, fillet);
            add({cxr - rho * ca, yc - rho * sa});
        } else {
            add({xc + s / 2.0 + hf * ta, -hf});
        }
        add({xc + s / 2.0 - ha * ta, ha});
        add({xc - s / 2.0 + ha * ta, ha});
        const double cxl = xc - s / 2.0 + yc * ta - rho / ca;
        if (rho > 1e-9) {
            fillet.center = {cxl, yc};
            add({cxl + rho * ca, yc - rho * sa}, fillet);
            add({cxl, -hf});
        } else {
            add({xc - s / 2.0 - hf * ta, -hf});
        }
    }
    add({0, -hf});
    return loop;
}

std::vector<Point2> chordsOf(const Point2& p, const Point2& q, const LoopEdge& e, double tolerance) {
    std::vector<Point2> out;
    if (!e.isArc) {
        out.push_back(p);
        return out;
    }
    const double radius = std::hypot(p.x - e.center.x, p.y - e.center.y);
    const double a0 = std::atan2(p.y - e.center.y, p.x - e.center.x);
    double sweep = std::atan2(q.y - e.center.y, q.x - e.center.x) - a0;
    if (e.counterClockwise) {
        while (sweep <= 0) sweep += 2 * kPi;
    } else {
        while (sweep >= 0) sweep -= 2 * kPi;
    }
    const double step = 2.0 * std::acos(std::clamp(1.0 - tolerance / std::max(radius, 1e-9), -1.0, 1.0));
    const int n = std::max(1, static_cast<int>(std::ceil(std::fabs(sweep) / std::max(step, 1e-4))));
    for (int i = 0; i < n; ++i) {
        const double a = a0 + sweep * i / n;
        out.push_back({e.center.x + radius * std::cos(a), e.center.y + radius * std::sin(a)});
    }
    return out;
}

Loop polygonOf(const Loop& loop, double tolerance) {
    if (loop.isCircle) return loop;
    Loop out;
    const std::size_t n = loop.points.size();
    for (std::size_t i = 0; i < n; ++i) {
        const LoopEdge e = loop.edges.empty() ? LoopEdge{} : loop.edges[i];
        for (const Point2& p : chordsOf(loop.points[i], loop.points[(i + 1) % n], e, tolerance)) {
            out.points.push_back(p);
        }
    }
    return out;
}

double clampedAcos(double v) { return std::acos(std::clamp(v, -1.0, 1.0)); }

// ISO 6336-3 method B: the form factor YF and stress correction factor YS of an external gear's
// tooth generated by a rack, loaded at the outer point of single tooth contact.
void bendingFactors(const Spec& g, const Geometry& geo, double contactRatio, double& yf, double& ys) {
    const double mn = g.module, an = rad(g.pressureAngle), beta = rad(g.helixAngle);
    const double bb = rad(geo.baseHelixAngle);
    const double hfp = g.dedendum * mn, rho = g.rootRadius * mn;
    const double zn = g.teeth / (std::pow(std::cos(bb), 2) * std::cos(beta));
    const double x = g.shift;
    const double E = kPi * mn / 4.0 - hfp * std::tan(an) - (1.0 - std::sin(an)) * rho / std::cos(an);
    const double G = rho / mn - hfp / mn + x;
    const double H = 2.0 / zn * (kPi / 2.0 - E / mn) - kPi / 3.0;
    double th = kPi / 6.0;
    for (int i = 0; i < 50; ++i) th = 2.0 * G / zn * std::tan(th) - H;
    const double sfn = zn * std::sin(kPi / 3.0 - th) + std::sqrt(3.0) * (G / std::cos(th) - rho / mn);
    const double rhoF = rho / mn + 2.0 * G * G / (std::cos(th) * (zn * std::pow(std::cos(th), 2) - 2.0 * G));
    const double ean = contactRatio / std::pow(std::cos(bb), 2);
    const double dn = mn * zn, dbn = dn * std::cos(an), dan = dn + geo.tip - geo.reference;
    const double d = geo.reference;
    const double inner = std::sqrt(std::max(0.0, dan * dan / 4.0 - dbn * dbn / 4.0)) -
                         kPi * d * std::cos(beta) * std::cos(an) / g.teeth * (ean - 1.0);
    const double den = 2.0 * std::sqrt(inner * inner + dbn * dbn / 4.0);
    const double aen = clampedAcos(dbn / den);
    const double ge = (0.5 * kPi + 2.0 * x * std::tan(an)) / zn + involute(an) - involute(aen);
    const double afen = aen - ge;
    const double hfe = 0.5 * ((std::cos(ge) - std::sin(ge) * std::tan(afen)) * den / mn - zn * std::cos(kPi / 3.0 - th) -
                              G / std::cos(th) + rho / mn);
    yf = 6.0 * hfe * std::cos(afen) / (sfn * sfn * std::cos(an));
    const double L = sfn / hfe, qs = sfn / (2.0 * rhoF);
    ys = (1.2 + 0.13 * L) * std::pow(qs, 1.0 / (1.21 + 2.3 / L));
}

}  // namespace

const char* kindName(Kind kind) {
    switch (kind) {
        case Kind::Internal: return "internal";
        case Kind::Rack: return "rack";
        case Kind::Bevel: return "bevel";
        case Kind::Worm: return "worm";
        case Kind::WormWheel: return "worm-wheel";
        default: return "external";
    }
}

std::optional<Kind> kindFrom(const std::string& name) {
    if (name == "external" || name == "spur" || name == "helical") return Kind::External;
    if (name == "internal" || name == "ring") return Kind::Internal;
    if (name == "rack") return Kind::Rack;
    if (name == "bevel") return Kind::Bevel;
    if (name == "worm") return Kind::Worm;
    if (name == "worm-wheel") return Kind::WormWheel;
    return std::nullopt;
}

double involute(double angle) { return std::tan(angle) - angle; }

double inverseInvolute(double value) {
    if (value <= 0.0) return 0.0;
    double a = std::cbrt(3.0 * value);  // a good start: inv a ~ a³/3
    for (int i = 0; i < 50; ++i) {
        const double f = std::tan(a) - a - value;
        const double df = std::pow(std::tan(a), 2);
        if (df <= 0) break;
        const double next = a - f / df;
        a = std::clamp(next, 1e-9, kPi / 2.0 - 1e-9);
        if (std::fabs(f) < 1e-15) break;
    }
    return a;
}

std::string problem(const Spec& g) {
    if (!(g.module > 0.0)) return "the module must be above zero";
    if (g.teeth < (g.kind == Kind::Rack || g.kind == Kind::Worm ? 1 : 4)) return "too few teeth";
    if (g.kind == Kind::Worm || g.kind == Kind::WormWheel) {
        if (!(g.pressureAngle >= 10.0 && g.pressureAngle <= 35.0)) return "the pressure angle must be between 10 and 35 degrees";
        if (!(g.width > 0.0)) return "the face width must be above zero";
        if (!(g.addendum > 0.0 && g.dedendum > g.addendum)) return "the addendum and dedendum make no thread";
        if (!(g.diameterQuotient >= 5.0 && g.diameterQuotient <= 25.0)) return "the diameter quotient q must be between 5 and 25 (DIN 3976)";
        const WormGeometry w = worm(g);
        if (g.kind == Kind::Worm) {
            if (g.teeth > 8) return "a worm has at most 8 starts";
            if (w.wormRoot <= 0.0) return "the worm has no core: a larger q";
            if (g.bore > 0.0 && g.bore > w.wormRoot - 2.0 * g.module) return "the bore leaves no core under the thread";
            if (g.width < w.lead) return "the worm is shorter than one lead";
            return {};
        }
        if (g.mateTeeth < 1 || g.mateTeeth > 8) return "a worm wheel needs its worm's starts (1 to 8)";
        if (g.width >= 2.0 * w.throatRadius) return "the face width is wider than the hollow round the worm";
        const std::string helical = problem(wormWheelAsHelical(g));
        if (!helical.empty()) return helical;
        return {};
    }
    if (g.teeth > 2000) return "too many teeth";
    if (!(g.pressureAngle >= 10.0 && g.pressureAngle <= 35.0)) return "the pressure angle must be between 10 and 35 degrees";
    if (!(std::fabs(g.helixAngle) <= 45.0)) return "the helix angle must be at most 45 degrees";
    if (!(g.width > 0.0)) return "the face width must be above zero";
    if (!(g.addendum > 0.0 && g.dedendum > g.addendum * 0.5)) return "the basic rack's addendum and dedendum make no tooth";
    if (g.rootRadius < 0.0) return "the root radius cannot be negative";
    if (std::fabs(g.shift) > 3.0) return "the profile shift is out of reach";
    if (g.kind == Kind::Rack) {
        const Body b = body(g);
        return b.problems.empty() ? std::string() : b.problems.front();
    }
    if (g.kind == Kind::Bevel) {
        if (g.mateTeeth < 4) return "a bevel gear needs its mate's number of teeth for its cone";
        if (!(g.shaftAngle >= 10.0 && g.shaftAngle <= 170.0)) return "the shaft angle must be between 10 and 170 degrees";
        if (std::fabs(g.helixAngle) > 45.0) return "the spiral angle must be at most 45 degrees";
        const BevelGeometry bv = bevel(g);
        if (g.width > bv.coneDistance / 3.0 + 1e-9) return "the face width is more than a third of the cone distance (ISO 23509)";
        const Geometry geo = geometry(g);
        if (geo.tipThickness <= 0.0) return "the teeth come to a point: a smaller shift or a shorter addendum";
        if (bv.rootAngle <= 0.0) return "the root cone has no room";
        const Body b = body(g);
        if (!b.problems.empty()) return b.problems.front();
        return {};
    }
    const Geometry geo = geometry(g);
    if (g.kind == Kind::Internal) {
        if (geo.tip <= geo.base) return "the tip circle lies inside the base circle: fewer teeth or a smaller shift";
        if (g.rim > 0.0 && g.rim <= geo.root) return "the outer diameter must be larger than the root circle";
        return {};
    }
    if (geo.tipThickness <= 0.0) return "the teeth come to a point: a smaller shift or a shorter addendum";
    if (geo.root <= 0.0) return "the root circle has no room";
    const Body b = body(g);
    if (!b.problems.empty()) return b.problems.front();
    return {};
}

Geometry geometry(const Spec& g) {
    Geometry geo;
    const double mn = g.module, an = rad(g.pressureAngle), beta = rad(g.helixAngle);
    const double cb = std::cos(beta);
    geo.transverseModule = mn / cb;
    const double at = std::atan(std::tan(an) / cb);
    geo.transversePressureAngle = deg(at);
    const double bb = std::atan(std::tan(beta) * std::cos(at));
    geo.baseHelixAngle = deg(bb);
    const int z = g.teeth;
    geo.reference = z * geo.transverseModule;
    geo.base = geo.reference * std::cos(at);
    geo.lead = std::fabs(beta) > 1e-12 ? kPi * geo.reference / std::tan(std::fabs(beta)) : 0.0;
    geo.virtualTeeth = z / (std::pow(std::cos(bb), 2) * cb);
    const double x = g.shift;
    geo.toothThickness = mn * (kPi / 2.0 + 2.0 * x * std::tan(an)) - g.thinning;
    if (g.kind == Kind::WormWheel) {
        Geometry h = geometry(wormWheelAsHelical(g));
        h.tip = worm(g).wheelThroat;
        h.spanTeeth = 0;
        h.span = 0.0;
        return h;
    }
    if (g.kind == Kind::Worm) {
        const WormGeometry wg = worm(g);
        Geometry w;
        w.transverseModule = g.module;
        w.transversePressureAngle = g.pressureAngle;
        w.reference = wg.wormPitch;
        w.tip = wg.wormTip;
        w.root = wg.wormRoot;
        w.form = wg.wormRoot;
        w.lead = wg.lead;
        w.toothThickness = wg.axialPitch / 2.0 * std::cos(rad(wg.leadAngle)) - g.thinning;
        w.tipThickness = (wg.axialPitch / 2.0 - 2.0 * g.addendum * g.module * std::tan(rad(g.pressureAngle))) * std::cos(rad(wg.leadAngle)) - g.thinning;
        return w;
    }
    if (g.kind == Kind::Bevel) {
        // At the heel; the teeth's numbers that depend on curvature from the virtual gear (Tredgold).
        const BevelGeometry bv = bevel(g);
        const double cd = std::cos(rad(bv.pitchAngle));
        // A spiral bevel gear in its transverse section (the spiral angle constant along the face).
        const double spiral = rad(g.helixAngle);
        const double at = std::atan(std::tan(rad(g.pressureAngle)) / std::cos(spiral));
        geo.toothThickness = mn * (kPi / 2.0 + 2.0 * x * std::tan(at)) - g.thinning / std::cos(spiral);
        const double an = at;
        geo.transverseModule = mn;
        geo.transversePressureAngle = deg(at);
        geo.baseHelixAngle = 0.0;
        geo.reference = mn * z;
        geo.base = geo.reference * std::cos(an);
        geo.lead = 0.0;
        geo.tip = bv.outerTip;
        geo.root = geo.reference - 2.0 * bv.dedendum * cd;
        geo.virtualTeeth = bv.virtualTeeth;
        const double rv = geo.reference / (2.0 * cd), rvb = rv * std::cos(an), rva = rv + bv.addendum;
        const double psi = geo.toothThickness / (2.0 * rv) + involute(an) - involute(clampedAcos(rvb / rva));
        geo.tipThickness = 2.0 * rva * psi;
        geo.pointed = geo.tipThickness < 0.2 * mn;
        const double h = mn * (g.dedendum - x) - g.rootRadius * mn * (1.0 - std::sin(an));
        const double reach = rv * std::sin(an) - h / std::sin(an);
        geo.undercut = reach < 0.0;
        geo.minShift = g.dedendum - g.rootRadius * (1.0 - std::sin(an)) - bv.virtualTeeth * std::pow(std::sin(an), 2) / 2.0;
        geo.form = geo.root;
        return geo;
    }
    if (g.kind == Kind::Rack) {
        geo.reference = 0.0;
        geo.base = 0.0;
        geo.tip = 0.0;
        geo.root = 0.0;
        geo.toothThickness = kPi * mn / 2.0 - g.thinning;
        geo.tipThickness = geo.toothThickness - 2.0 * g.addendum * mn * std::tan(an);
        return geo;
    }
    const double r = geo.reference / 2.0, rb = geo.base / 2.0;
    const double h = mn * (g.dedendum - x) - g.rootRadius * mn * (1.0 - std::sin(an));
    geo.minShift = g.dedendum - g.rootRadius * (1.0 - std::sin(an)) - z * std::pow(std::sin(at), 2) / (2.0 * cb);
    if (g.kind == Kind::Internal) {
        geo.tip = geo.reference - 2.0 * mn * (g.addendum + x);
        geo.root = geo.reference + 2.0 * mn * (g.dedendum - x);
        geo.form = geo.root;
        geo.undercut = false;
        geo.minShift = 0.0;
        // The ring's tooth on its tip circle (it widens towards the root).
        const double st = geo.toothThickness / cb;
        const double ra = geo.tip / 2.0;
        if (ra > rb) {
            const double psi = st / (2.0 * r) - involute(at) + involute(clampedAcos(rb / ra));
            const double ba = std::atan(std::tan(std::fabs(beta)) * ra / r);
            geo.tipThickness = 2.0 * ra * psi * std::cos(ba);
        }
        geo.pointed = geo.tipThickness < 0.2 * mn;
        return geo;
    }
    geo.tip = geo.reference + 2.0 * mn * (g.addendum + x);
    geo.root = geo.reference - 2.0 * mn * (g.dedendum - x);
    const double reach = r * std::sin(at) - h / std::sin(at);
    geo.undercut = reach < 0.0;
    geo.form = 2.0 * std::sqrt(rb * rb + (geo.undercut ? 0.0 : reach * reach));
    const double st = geo.toothThickness / cb;
    const double ra = geo.tip / 2.0;
    const double psi = st / (2.0 * r) + involute(at) - involute(clampedAcos(rb / ra));
    const double ba = std::atan(std::tan(std::fabs(beta)) * ra / r);
    geo.tipThickness = 2.0 * ra * psi * std::cos(ba);
    geo.pointed = geo.tipThickness < 0.2 * mn;
    // The span: k teeth so that the measuring faces touch the flanks near the middle of the tooth.
    const double ax = clampedAcos(geo.base / (geo.reference + 2.0 * x * mn));
    const double kx = z / kPi * (std::tan(ax) / std::pow(std::cos(bb), 2) - 2.0 * x * std::tan(an) / z - involute(at)) + 0.5;
    geo.spanTeeth = std::clamp(static_cast<int>(std::lround(kx)), 1, std::max(1, z - 1));
    geo.span = mn * std::cos(an) * (kPi * (geo.spanTeeth - 0.5) + z * involute(at)) + 2.0 * x * mn * std::sin(an) -
               g.thinning * std::cos(an);
    return geo;
}

BevelGeometry bevel(const Spec& g) {
    BevelGeometry b;
    const double z1 = g.teeth, z2 = g.mateTeeth > 0 ? g.mateTeeth : g.teeth, m = g.module;
    const double sigma = rad(std::clamp(g.shaftAngle, 1.0, 179.0));
    const double delta = std::atan2(std::sin(sigma), z2 / z1 + std::cos(sigma));
    const double sd = std::sin(delta), cd = std::cos(delta);
    b.pitchAngle = deg(delta);
    const double de = m * z1;
    b.coneDistance = de / (2.0 * sd);
    b.innerConeDistance = b.coneDistance - g.width;
    b.meanConeDistance = b.coneDistance - g.width / 2.0;
    b.addendum = m * (g.addendum + g.shift);
    b.dedendum = m * (g.dedendum - g.shift);
    b.addendumAngle = deg(std::atan(b.addendum / b.coneDistance));
    b.dedendumAngle = deg(std::atan(b.dedendum / b.coneDistance));
    b.faceAngle = b.pitchAngle + b.addendumAngle;
    b.rootAngle = b.pitchAngle - b.dedendumAngle;
    b.outerTip = de + 2.0 * b.addendum * cd;
    b.meanPitch = de * b.meanConeDistance / b.coneDistance;
    b.meanModule = m * b.meanConeDistance / b.coneDistance;
    b.virtualTeeth = z1 / cd;
    b.crown = b.coneDistance * cd - b.addendum * sd;
    const double toe = b.innerConeDistance / b.coneDistance;
    b.front = b.innerConeDistance * cd + b.dedendum * toe * sd;
    b.back = b.coneDistance * cd + (b.dedendum + m) * sd;
    return b;
}

Loop bevelSection(const Spec& g, double height, int perFlank) {
    Loop loop;
    const BevelGeometry b = bevel(g);
    const double delta = rad(b.pitchAngle), sd = std::sin(delta), cd = std::cos(delta);
    // The virtual cylindrical gear on the back cone: its radius is the back cone's slant length.
    const double rv = b.coneDistance * sd / cd, apex = b.coneDistance / cd;
    // A spiral bevel gear's transverse section: its spiral angle is the same all along the face
    // (a logarithmic spiral), so every section is the straight one of the transverse pressure angle.
    Spec v = g;
    v.kind = Kind::External;
    v.helixAngle = 0.0;
    const double spiral = rad(g.helixAngle);
    v.pressureAngle = deg(std::atan(std::tan(rad(g.pressureAngle)) / std::cos(spiral)));
    v.thinning = g.thinning / std::cos(spiral);
    Geometry vg;
    vg.reference = 2.0 * rv;
    vg.tip = 2.0 * (rv + b.addendum);
    const Side side = sideOf(v, vg, std::clamp(perFlank, 4, 400));
    if (side.flank.size() < 2) return loop;
    const double pitchV = 2.0 * kPi / b.virtualTeeth, pitch = 2.0 * kPi / g.teeth;
    // A point of the virtual gear (its centre the back cone's apex) to the back cone, and along the
    // line from the apex of the pitch cone to the plane.
    const auto onPlane = [&](const Point2& p, double turn) {
        const double rho = std::hypot(p.x, p.y), theta = std::atan2(p.y, p.x);
        const double phi = kPi / 2.0 + (theta - kPi / 2.0) / cd + turn;
        const double x = rho * cd * std::cos(phi), y = rho * cd * std::sin(phi), zz = apex - rho * sd;
        return Point2{x * height / zz, y * height / zz};
    };
    const auto mirror = [](const Point2& p) { return Point2{-p.x, p.y}; };
    const std::vector<Point2>& f = side.fillet;
    const std::vector<Point2>& F = side.flank;
    const bool rootArc = std::fabs(f.front().x) > 1e-7;
    int run = 1;
    LoopEdge arc;
    arc.isArc = true;
    arc.center = {0, 0};
    arc.counterClockwise = true;
    for (int k = 0; k < g.teeth; ++k) {
        // The space between tooth k and tooth k + 1, built on +y in the virtual gear, turned half a
        // virtual pitch there, then k pitches round the real axis.
        const double turn = k * pitch;
        const auto put = [&](const Point2& p, LoopEdge edge) {
            loop.points.push_back(onPlane(rotate(p, pitchV / 2.0), turn));
            loop.edges.push_back(edge);
        };
        LoopEdge smooth;
        smooth.smooth = run++;
        for (std::size_t i = F.size(); i-- > 1;) put(F[i], smooth);
        smooth.smooth = run++;
        for (std::size_t i = f.size(); i-- > 1;) put(f[i], smooth);
        const int left = run++;
        if (rootArc) {
            put(f.front(), arc);
            smooth.smooth = left;
            put(mirror(f.front()), smooth);
        } else {
            smooth.smooth = left;
            put(f.front(), smooth);
        }
        smooth.smooth = left;
        for (std::size_t i = 1; i + 1 < f.size(); ++i) put(mirror(f[i]), smooth);
        smooth.smooth = run++;
        put(mirror(f.back()), smooth);
        for (std::size_t i = 1; i + 1 < F.size(); ++i) put(mirror(F[i]), smooth);
        put(mirror(F.back()), arc);
    }
    return loop;
}

WormGeometry worm(const Spec& g) {
    WormGeometry w;
    const bool isWorm = g.kind == Kind::Worm;
    const double z1 = isWorm ? g.teeth : g.mateTeeth, z2 = isWorm ? g.mateTeeth : g.teeth;
    const double mx = g.module, q = g.diameterQuotient, x2 = isWorm ? 0.0 : g.shift;
    const double gamma = std::atan2(z1, q);
    w.leadAngle = deg(gamma);
    w.axialPitch = kPi * mx;
    w.lead = z1 * w.axialPitch;
    w.wormPitch = q * mx;
    w.wormTip = w.wormPitch + 2.0 * g.addendum * mx;
    w.wormRoot = w.wormPitch - 2.0 * g.dedendum * mx;
    w.wheelPitch = z2 * mx;
    w.wheelThroat = w.wheelPitch + 2.0 * mx * (g.addendum + x2);
    w.wheelRoot = w.wheelPitch - 2.0 * mx * (g.dedendum - x2);
    w.centreDistance = (w.wormPitch + w.wheelPitch) / 2.0 + x2 * mx;
    w.throatRadius = w.centreDistance - w.wheelThroat / 2.0;
    w.wheelOutside = w.wheelThroat + (z1 <= 1 ? 2.0 : z1 <= 3 ? 1.5 : 1.0) * mx;
    w.normalModule = mx * std::cos(gamma);
    w.normalPressureAngle = deg(std::atan(std::tan(rad(g.pressureAngle)) * std::cos(gamma)));
    return w;
}

Spec wormWheelAsHelical(const Spec& wheel) {
    const WormGeometry w = worm(wheel);
    Spec h = wheel;
    h.kind = Kind::External;
    const double mn = w.normalModule;
    h.module = mn;
    h.pressureAngle = w.normalPressureAngle;
    h.helixAngle = w.leadAngle;
    h.shift = wheel.shift * wheel.module / mn;
    // Its tip at the outside diameter (the throat comes out of it), its root the wheel's.
    h.addendum = (w.wheelOutside - w.wheelPitch) / (2.0 * mn) - h.shift;
    h.dedendum = (w.wheelPitch - w.wheelRoot) / (2.0 * mn) + h.shift;
    h.rootRadius = wheel.rootRadius * wheel.module / mn;
    h.mateTeeth = 0;
    // Where the teeth would come to a point before the outside diameter, the blank stops sooner
    // (never below the throat).
    const double least = (w.wheelThroat - w.wheelPitch) / (2.0 * mn) - h.shift;
    for (int i = 0; i < 40 && h.addendum > least; ++i) {
        if (geometry(h).tipThickness >= 0.25 * mn) break;
        h.addendum = std::max(least, h.addendum - 0.05);
    }
    return h;
}

Loop bevelToothSection(const Spec& g, double height, int perFlank) {
    Loop loop;
    const BevelGeometry b = bevel(g);
    const double delta = rad(b.pitchAngle), sd = std::sin(delta), cd = std::cos(delta);
    const double rv = b.coneDistance * sd / cd, apex = b.coneDistance / cd;
    // A spiral bevel gear's transverse section: its spiral angle is the same all along the face
    // (a logarithmic spiral), so every section is the straight one of the transverse pressure angle.
    Spec v = g;
    v.kind = Kind::External;
    v.helixAngle = 0.0;
    const double spiral = rad(g.helixAngle);
    v.pressureAngle = deg(std::atan(std::tan(rad(g.pressureAngle)) / std::cos(spiral)));
    v.thinning = g.thinning / std::cos(spiral);
    Geometry vg;
    vg.reference = 2.0 * rv;
    vg.tip = 2.0 * (rv + b.addendum);
    const Side side = sideOf(v, vg, std::clamp(perFlank, 4, 400));
    if (side.flank.size() < 2) return loop;
    const double half = kPi / b.virtualTeeth;  // half a virtual pitch
    const auto onPlane = [&](const Point2& p) {
        const double rho = std::hypot(p.x, p.y), theta = std::atan2(p.y, p.x);
        const double phi = kPi / 2.0 + (theta - kPi / 2.0) / cd;
        const double x = rho * cd * std::cos(phi), y = rho * cd * std::sin(phi), zz = apex - rho * sd;
        return Point2{x * height / zz, y * height / zz};
    };
    // The tooth on +y: its left side is the space's right side turned half a pitch on, its right
    // side the mirror of that.
    const auto left = [&](const Point2& p) { return rotate(p, half); };
    const auto right = [&](const Point2& p) { const Point2 q = rotate(p, half); return Point2{-q.x, q.y}; };
    const std::vector<Point2>& f = side.fillet;
    const std::vector<Point2>& F = side.flank;
    const bool rootArc = std::fabs(f.front().x) > 1e-7;
    const double rootR = std::hypot(f.front().x, f.front().y);
    LoopEdge line, arc;
    arc.isArc = true;
    arc.center = {0, 0};
    arc.counterClockwise = true;
    const auto put = [&](const Point2& p, LoopEdge e) {
        loop.points.push_back(onPlane(p));
        loop.edges.push_back(e);
    };
    put({0.0, 0.0}, line);  // the axis
    if (rootArc) put(rotate({0.0, rootR}, -half), arc);  // the middle of the space on the right
    LoopEdge smooth;
    smooth.smooth = 1;
    for (std::size_t i = 0; i + 1 < f.size(); ++i) put(right(f[i]), smooth);
    smooth.smooth = 2;
    for (std::size_t i = 0; i + 1 < F.size(); ++i) put(right(F[i]), smooth);
    put(right(F.back()), arc);
    smooth.smooth = 3;
    for (std::size_t i = F.size(); i-- > 1;) put(left(F[i]), smooth);
    smooth.smooth = 4;
    for (std::size_t i = f.size(); i-- > 1;) put(left(f[i]), smooth);
    if (rootArc) {
        put(left(f.front()), arc);
        put(rotate({0.0, rootR}, half), line);  // the middle of the space on the left
    } else {
        put(left(f.front()), line);
    }
    return loop;
}

Profile profile(const Spec& g, int perFlank) {
    Profile p;
    if (!problem(g).empty()) return p;
    perFlank = std::clamp(perFlank, 4, 400);
    if (g.kind == Kind::Rack) {
        p.outer = rackLoop(g);
        return p;
    }
    if (g.kind == Kind::Internal) {
        const Geometry geo = geometry(g);
        const Spec v = virtualOf(g);
        Loop teeth = externalLoop(v, perFlank);
        if (teeth.points.empty()) return {};
        const double outer = g.rim > 0.0 ? g.rim : geo.root + 12.0 * g.module;
        p.outer = circle(outer / 2.0);
        p.holes.push_back(reversed(teeth));
        return p;
    }
    p.outer = externalLoop(g, perFlank);
    if (p.outer.points.empty()) return {};
    const Loop shaft = shaftLoop(g);
    if (shaft.isCircle) p.holes.push_back(shaft);
    else if (!shaft.points.empty()) p.holes.push_back(reversed(shaft));
    return p;
}

Profile outline(const Spec& g, double tolerance) {
    tolerance = std::clamp(tolerance, 1e-5, 1.0);
    // Enough points that straight lines between them stay within the tolerance of the curves.
    const double r = std::max(1.0, geometry(g).tip / 2.0);
    const int points = std::clamp(static_cast<int>(std::ceil(g.module * 3.0 / std::sqrt(tolerance) / std::sqrt(r / 10.0 + 1.0))), 8, 400);
    Profile fine = profile(g, points);
    Profile out;
    out.outer = polygonOf(fine.outer, tolerance);
    for (const Loop& hole : fine.holes) out.holes.push_back(polygonOf(hole, tolerance));
    return out;
}

const std::vector<Material>& materials() {
    static const std::vector<Material> table = {
        {"16MnCr5 case hardened", 206000.0, 0.3, 1500.0, 500.0},
        {"18CrNiMo7-6 case hardened", 206000.0, 0.3, 1500.0, 525.0},
        {"31CrMoV9 nitrided", 206000.0, 0.3, 1250.0, 420.0},
        {"42CrMo4 quenched and tempered", 206000.0, 0.3, 770.0, 300.0},
        {"C45 quenched and tempered", 206000.0, 0.3, 590.0, 230.0},
        {"C45 normalised", 206000.0, 0.3, 500.0, 200.0},
        {"EN-GJS-700 ductile iron", 175000.0, 0.28, 600.0, 280.0},
        {"CuSn12 bronze", 98000.0, 0.35, 450.0, 160.0},
        {"CuSn12 bronze chilled cast", 98000.0, 0.35, 450.0, 180.0},
        {"CuSn12Ni2 bronze centrifugally cast", 98000.0, 0.35, 520.0, 190.0},
    };
    return table;
}

const Material* findMaterial(const std::string& name) {
    for (const Material& m : materials()) {
        if (m.name == name) return &m;
    }
    return nullptr;
}

double shiftSumFor(const Spec& p, const Spec& w, double a) {
    const Geometry g1 = geometry(p);
    const double at = rad(g1.transversePressureAngle), an = rad(p.pressureAngle);
    const double mt = g1.transverseModule;
    if (w.kind == Kind::Rack) return (a - g1.reference / 2.0) / p.module;  // x1 alone
    const bool internal = w.kind == Kind::Internal;
    const double zs = internal ? w.teeth - p.teeth : w.teeth + p.teeth;
    const double a0 = mt * zs / 2.0;
    const double awt = clampedAcos(a0 * std::cos(at) / a);
    const double sum = (involute(awt) - involute(at)) * zs / (2.0 * std::tan(an));
    return internal ? -sum : sum;
}

namespace {

// A straight bevel pair: the mesh from the virtual cylindrical gears on the back cones (Tredgold),
// the load after ISO 10300 method C - the virtual gears at the middle of the face, 85 % of the face
// width carrying - with the cylindrical rating's factors.
Rating rateBevel(const Pair& pair) {
    Rating out;
    const Spec& p = pair.pinion;
    const Spec& w = pair.wheel;
    for (const Spec* s : {&p, &w}) {
        const std::string why = problem(*s);
        if (!why.empty()) out.problems.push_back((s == &p ? "pinion: " : "wheel: ") + why);
    }
    if (p.kind != Kind::Bevel || w.kind != Kind::Bevel) out.problems.push_back("a bevel gear meshes with a bevel gear");
    if (std::fabs(p.module - w.module) > 1e-9) out.problems.push_back("the two gears need the same module");
    if (std::fabs(p.pressureAngle - w.pressureAngle) > 1e-9) out.problems.push_back("the two gears need the same pressure angle");
    if (std::fabs(p.shaftAngle - w.shaftAngle) > 1e-9) out.problems.push_back("the two gears need the same shaft angle");
    if (p.mateTeeth != w.teeth || w.mateTeeth != p.teeth) out.problems.push_back("each bevel gear must know the other's number of teeth");
    if (std::fabs(p.helixAngle + w.helixAngle) > 1e-9) out.problems.push_back("spiral bevel gears in mesh need the same spiral angle of opposite hands");
    if (!out.problems.empty()) return out;
    const BevelGeometry b1 = bevel(p), b2 = bevel(w);
    const Geometry g1 = geometry(p), g2 = geometry(w);
    const double m = p.module, a = rad(p.pressureAngle);
    out.ratio = static_cast<double>(w.teeth) / p.teeth;
    out.referenceDistance = out.centreDistance = b1.coneDistance;  // the cone distance Re
    out.workingPressureAngle = p.pressureAngle;
    out.workingPitch1 = g1.reference;
    out.workingPitch2 = g2.reference;
    const double c1 = std::cos(rad(b1.pitchAngle)), c2 = std::cos(rad(b2.pitchAngle));
    const double rv1 = g1.reference / (2.0 * c1), rv2 = g2.reference / (2.0 * c2);
    const double rva1 = rv1 + b1.addendum, rva2 = rv2 + b2.addendum;
    const double rvb1 = rv1 * std::cos(a), rvb2 = rv2 * std::cos(a);
    const double roll1 = std::sqrt(std::max(0.0, rva1 * rva1 - rvb1 * rvb1));
    const double roll2 = std::sqrt(std::max(0.0, rva2 * rva2 - rvb2 * rvb2));
    // In the transverse section (a spiral bevel gear's pressure angle there is αt).
    const double spiral = rad(p.helixAngle);
    const double at = std::atan(std::tan(a) / std::cos(spiral));
    const double rvbT1 = rv1 * std::cos(at), rvbT2 = rv2 * std::cos(at);
    const double rollT1 = std::sqrt(std::max(0.0, rva1 * rva1 - rvbT1 * rvbT1));
    const double rollT2 = std::sqrt(std::max(0.0, rva2 * rva2 - rvbT2 * rvbT2));
    out.contactRatio = (rollT1 + rollT2 - (rv1 + rv2) * std::sin(at)) / (kPi * m * std::cos(at));
    out.overlapRatio = std::min(p.width, w.width) * std::tan(std::fabs(spiral)) / (kPi * b1.meanModule);
    out.totalRatio = out.contactRatio + out.overlapRatio;
    out.clearance1 = b2.dedendum - b1.addendum;
    out.clearance2 = b1.dedendum - b2.addendum;
    out.backlash = kPi * m - g1.toothThickness - g2.toothThickness;
    out.normalBacklash = out.backlash * std::cos(a);
    // The mate's tip must meet each flank above its base circle on the back cone.
    const double line = (rv1 + rv2) * std::sin(at);
    if (line - rollT2 < 0.0 || line - rollT1 < 0.0) out.interference = true;
    if (out.interference) out.problems.push_back("interference: a tip meets its mate below where the mate's involute starts");
    if (out.contactRatio < 1.0) out.problems.push_back("the contact ratio is under 1: the teeth do not hand over");
    else if (out.contactRatio < 1.1) out.warnings.push_back("the contact ratio is under 1.1");
    if (out.clearance1 < 0.0 || out.clearance2 < 0.0) out.problems.push_back("a tip touches the mate's root: no tip clearance");
    if (out.backlash < -1e-6) out.problems.push_back("no backlash: the teeth bind");
    for (const auto& [g, name] : {std::pair{&g1, "pinion"}, std::pair{&g2, "wheel"}}) {
        if (g->undercut) out.warnings.push_back(std::string(name) + ": undercut (a larger shift avoids it)");
        if (g->pointed) out.warnings.push_back(std::string(name) + ": the tip is narrow (under 0.2 m)");
    }
    if (pair.torque <= 0.0) return out;
    // The virtual cylindrical pair in the middle of the face.
    Pair v = pair;
    v.pinion = p;
    v.wheel = w;
    for (Spec* s : {&v.pinion, &v.wheel}) {
        const BevelGeometry bs = bevel(*s);
        s->kind = Kind::External;
        s->teeth = std::max(4, static_cast<int>(std::lround(bs.virtualTeeth)));
        s->module = bs.meanModule * std::cos(rad(s->helixAngle));  // the mean normal module
        s->width = 0.85 * std::min(p.width, w.width);
        s->thinning = s->thinning * bs.meanConeDistance / bs.coneDistance;
        s->bore = 0.0;
        s->hub = Hub::None;
        s->setScrew = 0.0;
    }
    const double dm1 = b1.meanPitch, dv1 = v.pinion.module * v.pinion.teeth;
    const double ft = 2000.0 * pair.torque / dm1;
    v.torque = ft * dv1 / 2000.0;
    v.speed = pair.speed * dm1 / dv1;  // the same pitch line speed
    const Rating r = rate(v);
    out.pitchSpeed = kPi * dm1 * pair.speed / 60000.0;
    out.tangentialForce = ft;
    // On the pinion; a spiral pinion with the hand and turn that push it out of mesh (the usual
    // choice): its axial force away from the apex grows, its radial force shrinks.
    const double d1 = rad(b1.pitchAngle), cb = std::cos(spiral), sb = std::sin(std::fabs(spiral));
    out.radialForce = ft / cb * (std::tan(a) * std::cos(d1) - sb * std::sin(d1));
    out.axialForce = ft / cb * (std::tan(a) * std::sin(d1) + sb * std::cos(d1));
    out.dynamic = r.dynamic;
    out.contactStress = r.contactStress;
    out.contactSafety1 = r.contactSafety1;
    out.contactSafety2 = r.contactSafety2;
    out.bendingStress1 = r.bendingStress1;
    out.bendingStress2 = r.bendingStress2;
    out.bendingSafety1 = r.bendingSafety1;
    out.bendingSafety2 = r.bendingSafety2;
    out.formFactor1 = r.formFactor1;
    out.formFactor2 = r.formFactor2;
    out.stressFactor1 = r.stressFactor1;
    out.stressFactor2 = r.stressFactor2;
    if (std::find(r.problems.begin(), r.problems.end(), std::string("unknown material")) != r.problems.end()) {
        out.problems.push_back("unknown material");
    }
    if (r.contactStress > 0.0 && std::min(out.contactSafety1, out.contactSafety2) < 1.0) out.problems.push_back("the flanks will pit: contact safety under 1");
    if (r.bendingStress1 > 0.0 && std::min(out.bendingSafety1, out.bendingSafety2) < 1.4) out.problems.push_back("a tooth may break: bending safety under 1.4");
    return out;
}

// A worm (the pinion) and its wheel: the mesh in the wheel's middle plane, where the worm's axial
// section is a rack; the forces and the efficiency with AGMA's friction for a case-hardened steel worm
// on a bronze wheel (μ = 0.103 e^(-0.110 vs^0.450) + 0.012, vs in ft/min).
// AGMA 6034 (in inches, pounds and feet per minute, as it is written): the tangential force a
// bronze wheel carries for long life, Wt = Cs Dm^0.8 Fe Cm Cv, and its root stress by Lewis.
void rateWormLoad(const Pair& pair, const WormGeometry& g, Rating& out) {
    const Spec& p = pair.pinion;
    const Spec& w = pair.wheel;
    constexpr double inch = 25.4;
    const std::string& name = pair.wheelMaterial;
    if (name.find("ronze") == std::string::npos) {
        out.warnings.push_back("the load capacity is rated for a bronze wheel on a hardened steel worm (AGMA 6034): choose a bronze for the wheel");
        return;
    }
    const double c = g.centreDistance / inch, dg = g.wheelPitch / inch, dw = g.wormPitch / inch;
    double cs = 1000.0;  // materials factor
    if (c <= 3.0) {
        cs = 720.0 + 10.37 * c * c * c;
    } else if (name.find("entrifug") != std::string::npos) {
        if (dg > 25.0) cs = 1251.0 - 180.0 * std::log10(dg);
    } else if (name.find("hilled") != std::string::npos) {
        if (dg > 8.0) cs = 1412.0 - 456.0 * std::log10(dg);
    } else if (dg > 2.5) {
        cs = 1190.0 - 477.0 * std::log10(dg);  // sand cast
    }
    const double mg = std::max(static_cast<double>(w.teeth) / p.teeth, 3.01);
    const double cm = mg <= 20.0 ? 0.02 * std::sqrt(std::max(0.0, -mg * mg + 40.0 * mg - 76.0)) + 0.46
                    : mg <= 76.0 ? 0.0107 * std::sqrt(-mg * mg + 56.0 * mg + 5145.0)
                                 : 1.1483 - 0.00658 * mg;  // ratio factor
    const double vs = out.slidingSpeed * 196.850394;  // ft/min
    const double cv = vs < 700.0 ? 0.659 * std::exp(-0.0011 * vs) : vs <= 3000.0 ? 13.31 * std::pow(vs, -0.571)
                                                                             : 65.52 * std::pow(vs, -0.774);
    const double fe = std::min(w.width / inch, 0.67 * dw);  // the face that carries
    const double allowed = cs * std::pow(dg, 0.8) * fe * cm * cv * 4.4482216;  // lbf -> N
    const double carried = out.axialForce * pair.application;  // round the wheel
    out.allowedForce = allowed;
    out.contactSafety2 = carried > 0.0 ? allowed / carried : 0.0;
    // The root: Lewis on the wheel's normal pitch, the form factor of the pressure angle.
    const double an = g.normalPressureAngle;
    const double y = an < 17.0 ? 0.100 : an < 22.5 ? 0.125 : an < 27.5 ? 0.150 : 0.175;
    const double pn = g.axialPitch * std::cos(rad(g.leadAngle));
    out.bendingStress2 = carried / (pn * std::min(w.width, 0.67 * g.wormPitch) * y);
    const Material* bronze = findMaterial(name);
    const double limit = bronze != nullptr ? bronze->bendingLimit : 160.0;
    out.bendingSafety2 = out.bendingStress2 > 0.0 ? limit / out.bendingStress2 : 0.0;
    if (out.contactSafety2 > 0.0 && out.contactSafety2 < 1.0) {
        out.problems.push_back("the wheel's flanks carry less than this torque for long life (AGMA 6034): a larger centre distance or a wider wheel");
    }
    if (out.bendingSafety2 > 0.0 && out.bendingSafety2 < 1.2) out.warnings.push_back("the wheel's root safety is under 1.2");
    if (out.slidingSpeed > 15.0) out.warnings.push_back("a sliding speed over 15 m/s: beyond the rating's range");
}

Rating rateWorm(const Pair& pair) {
    Rating out;
    const Spec& p = pair.pinion;
    const Spec& w = pair.wheel;
    if (p.kind != Kind::Worm || w.kind != Kind::WormWheel) out.problems.push_back("a worm wheel meshes with a worm");
    for (const Spec* s : {&p, &w}) {
        const std::string why = problem(*s);
        if (!why.empty()) out.problems.push_back((s == &p ? "worm: " : "wheel: ") + why);
    }
    if (std::fabs(p.module - w.module) > 1e-9) out.problems.push_back("the worm and the wheel need the same axial module");
    if (std::fabs(p.pressureAngle - w.pressureAngle) > 1e-9) out.problems.push_back("the worm and the wheel need the same pressure angle");
    if (std::fabs(p.diameterQuotient - w.diameterQuotient) > 1e-9) out.problems.push_back("the worm and the wheel need the same diameter quotient q");
    if (w.mateTeeth != p.teeth || p.mateTeeth != w.teeth) out.problems.push_back("the wheel must know the worm's starts and the worm the wheel's teeth");
    if (!out.problems.empty()) return out;
    const WormGeometry g = worm(w);
    const double mx = p.module, a = rad(p.pressureAngle), gamma = rad(g.leadAngle);
    out.ratio = static_cast<double>(w.teeth) / p.teeth;
    out.referenceDistance = (g.wormPitch + g.wheelPitch) / 2.0;
    out.centreDistance = g.centreDistance;
    out.workingPressureAngle = p.pressureAngle;
    out.workingPitch1 = g.wormPitch;
    out.workingPitch2 = g.wheelPitch;
    out.leadAngle = g.leadAngle;
    // The wheel in mesh with the worm's axial section (a rack) in its middle plane.
    const double r2 = g.wheelPitch / 2.0, ra2 = g.wheelThroat / 2.0, rb2 = r2 * std::cos(a);
    const double rackReach = (p.addendum - w.shift) * mx / std::sin(a);
    out.contactRatio = (std::sqrt(std::max(0.0, ra2 * ra2 - rb2 * rb2)) - r2 * std::sin(a) + rackReach) / (kPi * mx * std::cos(a));
    out.totalRatio = out.contactRatio;
    out.clearance1 = (w.dedendum - p.addendum) * mx;
    out.clearance2 = (p.dedendum - w.addendum) * mx;
    out.backlash = (p.thinning + w.thinning) / std::cos(gamma);
    out.normalBacklash = out.backlash * std::cos(a) * std::cos(gamma);
    if (out.contactRatio < 1.1) out.warnings.push_back("the contact ratio in the middle plane is under 1.1");
    if (out.clearance1 < 0.0 || out.clearance2 < 0.0) out.problems.push_back("a tip touches the mate's root: no tip clearance");
    if (w.teeth < 26) out.warnings.push_back("under 26 teeth on the wheel: undercut is likely (DIN 3975)");
    if (pair.speed > 0.0) {
        const double vs = kPi * g.wormPitch * pair.speed / (60000.0 * std::cos(gamma));
        out.slidingSpeed = vs;
        const double fpm = vs * 196.850394;
        out.friction = fpm > 10.0 ? 0.103 * std::exp(-0.110 * std::pow(fpm, 0.450)) + 0.012 : 0.124 * std::exp(-0.074 * std::pow(std::max(fpm, 0.0), 0.645));
        out.pitchSpeed = kPi * g.wormPitch * pair.speed / 60000.0;
    } else {
        out.friction = 0.124;  // standing
    }
    const double an = rad(g.normalPressureAngle);
    const double rho = std::atan(out.friction / std::cos(an));
    out.efficiency = std::tan(gamma) / std::tan(gamma + rho);
    out.selfLocking = gamma <= rho;
    if (out.selfLocking) out.warnings.push_back("self-locking: the wheel cannot drive the worm back (not a brake: vibration can still let it slip)");
    if (pair.torque > 0.0) {
        const double ft1 = 2000.0 * pair.torque / g.wormPitch;      // round the worm = along the wheel's axis
        const double ft2 = ft1 / std::tan(gamma + rho);             // round the wheel = along the worm
        out.tangentialForce = ft1;
        out.axialForce = ft2;
        out.radialForce = ft2 * std::tan(an) * std::cos(rho) / std::cos(gamma + rho);  // Niemann
        out.outputTorque = ft2 * g.wheelPitch / 2000.0;
        if (pair.speed > 0.0) out.powerLoss = pair.torque * pair.speed * kPi / 30.0 * (1.0 - out.efficiency);
        rateWormLoad(pair, g, out);
    }
    return out;
}

}  // namespace

Rating rate(const Pair& pair) {
    if (pair.pinion.kind == Kind::Worm || pair.wheel.kind == Kind::WormWheel) return rateWorm(pair);
    if (pair.pinion.kind == Kind::Bevel || pair.wheel.kind == Kind::Bevel) return rateBevel(pair);
    Rating out;
    const Spec& p = pair.pinion;
    const Spec& w = pair.wheel;
    for (const Spec* s : {&p, &w}) {
        const std::string why = problem(*s);
        if (!why.empty()) out.problems.push_back((s == &p ? "pinion: " : "wheel: ") + why);
    }
    if (p.kind != Kind::External) out.problems.push_back("the pinion must be an external gear");
    if (std::fabs(p.module - w.module) > 1e-9) out.problems.push_back("the two gears need the same module");
    if (std::fabs(p.pressureAngle - w.pressureAngle) > 1e-9) out.problems.push_back("the two gears need the same pressure angle");
    const bool internal = w.kind == Kind::Internal, rack = w.kind == Kind::Rack;
    if (!internal && !rack && std::fabs(p.helixAngle + w.helixAngle) > 1e-9) {
        out.problems.push_back("external helical gears need equal helix angles of opposite hand");
    }
    if ((internal || rack) && std::fabs(p.helixAngle - w.helixAngle) > 1e-9) {
        out.problems.push_back("with an internal gear or a rack the helix angles are equal and of the same hand");
    }
    if (internal && w.teeth - p.teeth < 4) out.problems.push_back("the ring needs more teeth than the pinion");
    if (!out.problems.empty()) return out;

    const Geometry g1 = geometry(p), g2 = geometry(w);
    const double mn = p.module, an = rad(p.pressureAngle), beta = rad(std::fabs(p.helixAngle));
    const double at = rad(g1.transversePressureAngle), bb = rad(g1.baseHelixAngle);
    const double mt = g1.transverseModule;
    const double r1 = g1.reference / 2.0, rb1 = g1.base / 2.0, ra1 = g1.tip / 2.0, rf1 = g1.root / 2.0;
    const double pbt = kPi * mt * std::cos(at);
    const double slack = 1e-3 * mn;  // the basic rack's own rounding (1.25 - 0.38 (1 - sin 20°) is not quite 1)
    const double rho1 = std::sqrt(std::max(0.0, ra1 * ra1 - rb1 * rb1));  // tip roll length
    double awt = at, aw = 0.0;
    if (rack) {
        out.ratio = 0.0;
        out.referenceDistance = r1;
        aw = pair.centreDistance > 0.0 ? pair.centreDistance : r1 + p.shift * mn;
        out.shiftSum = (aw - r1) / mn;
        out.centreDistance = aw;
        out.workingPressureAngle = deg(at);
        out.workingPitch1 = g1.reference;
        const double rackAdd = w.addendum * mn - (aw - r1);  // the rack's tip above the pinion's pitch line
        out.contactRatio = (rho1 - r1 * std::sin(at) + rackAdd / std::sin(at)) / pbt;
        out.clearance1 = (aw - r1) + w.dedendum * mn - (ra1 - r1);  // pinion tip to rack root
        out.clearance2 = (aw - r1) - w.addendum * mn - (rf1 - r1);
        // Backlash: the rack's tooth in the pinion's space on the pitch line.
        const double shift = aw - r1;  // the rack's reference line above the pinion's pitch circle
        const double s1 = g1.toothThickness / std::cos(beta);
        const double s2 = (kPi * mn / 2.0 - w.thinning - 2.0 * shift * std::tan(an)) / std::cos(beta);
        out.backlash = kPi * mt - s1 - s2;
        // The pinion's involute must reach below where the rack's tip meets it.
        const double contactStart = r1 * std::sin(at) - rackAdd / std::sin(at);
        if (contactStart < 0.0) out.interference = true;
        else if (std::sqrt(rb1 * rb1 + contactStart * contactStart) < g1.form / 2.0 - slack) out.interference = true;
    } else {
        const double z1 = p.teeth, z2 = w.teeth;
        const double r2 = g2.reference / 2.0, rb2 = g2.base / 2.0, ra2 = g2.tip / 2.0, rf2 = g2.root / 2.0;
        const double rho2 = std::sqrt(std::max(0.0, ra2 * ra2 - rb2 * rb2));
        out.ratio = z2 / z1;
        const double zs = internal ? z2 - z1 : z2 + z1;
        out.referenceDistance = mt * zs / 2.0;
        if (pair.centreDistance > 0.0) {
            aw = pair.centreDistance;
            awt = clampedAcos(out.referenceDistance * std::cos(at) / aw);
            out.shiftSum = shiftSumFor(p, w, aw);
            const double have = internal ? p.shift + w.shift : p.shift + w.shift;
            if (std::fabs(have - out.shiftSum) > 0.02) {
                char text[200];
                std::snprintf(text, sizeof text,
                              "the gears' shifts add up to %.3f, this centre distance asks for %.3f: expect backlash or binding",
                              have, out.shiftSum);
                out.warnings.push_back(text);
            }
        } else {
            const double xs = p.shift + w.shift;
            const double inv = involute(at) + 2.0 * std::tan(an) * xs / (internal ? -zs : zs);
            awt = inverseInvolute(inv);
            aw = out.referenceDistance * std::cos(at) / std::cos(awt);
            out.shiftSum = xs;
        }
        out.centreDistance = aw;
        out.workingPressureAngle = deg(awt);
        out.workingPitch1 = 2.0 * aw * z1 / zs;
        out.workingPitch2 = 2.0 * aw * z2 / zs;
        const double line = aw * std::sin(awt);
        out.contactRatio = internal ? (rho1 - rho2 + line) / pbt : (rho1 + rho2 - line) / pbt;
        if (internal) {
            out.clearance1 = rf2 - aw - ra1;
            out.clearance2 = ra2 - (aw + rf1);
        } else {
            out.clearance1 = aw - ra1 - rf2;
            out.clearance2 = aw - ra2 - rf1;
        }
        // Backlash on the working pitch circles: the pitch less both teeth there.
        const auto thicknessAt = [&](const Geometry& g, double dw, bool inner) {
            const double st = g.toothThickness / std::cos(beta);
            const double sign = inner ? -1.0 : 1.0;
            return dw * (st / g.reference + sign * (involute(at) - involute(awt)));
        };
        const double sw1 = thicknessAt(g1, out.workingPitch1, false);
        const double sw2 = thicknessAt(g2, out.workingPitch2, internal);
        out.backlash = kPi * out.workingPitch1 / z1 - sw1 - sw2;
        // Where each gear's tip begins and ends contact on the mate: below its involute is interference.
        if (internal) {
            const double start1 = rho2 - line;  // pinion's roll length where the ring's tip meets it
            if (start1 < 0.0 || std::sqrt(rb1 * rb1 + start1 * start1) < g1.form / 2.0 - slack) out.interference = true;
            if (ra2 <= rb2) out.interference = true;
            if (z2 - z1 < 10) out.warnings.push_back("few teeth between the pinion and the ring: check tip interference when they assemble");
        } else {
            const double start1 = line - rho2;
            const double start2 = line - rho1;
            if (start1 < 0.0 || std::sqrt(rb1 * rb1 + start1 * start1) < g1.form / 2.0 - slack) out.interference = true;
            if (start2 < 0.0 || std::sqrt(rb2 * rb2 + start2 * start2) < g2.form / 2.0 - slack) out.interference = true;
        }
    }
    out.overlapRatio = std::min(p.width, w.width) * std::sin(beta) / (kPi * mn);
    out.totalRatio = out.contactRatio + out.overlapRatio;
    out.normalBacklash = out.backlash * std::cos(awt) * std::cos(bb);
    if (out.interference) out.problems.push_back("interference: a tip meets its mate below where the mate's involute starts");
    if (out.contactRatio < 1.0) out.problems.push_back("the contact ratio is under 1: the teeth do not hand over");
    else if (out.contactRatio < 1.1) out.warnings.push_back("the contact ratio is under 1.1");
    if (out.clearance1 < 0.0 || out.clearance2 < 0.0) out.problems.push_back("a tip touches the mate's root: no tip clearance");
    else if (std::min(out.clearance1, out.clearance2) < 0.1 * mn) out.warnings.push_back("the tip clearance is under 0.1 mn");
    if (out.backlash < -1e-6) out.problems.push_back("no backlash: the teeth bind");
    for (const auto& [s, g, name] : {std::tuple{&p, &g1, "pinion"}, std::tuple{&w, &g2, "wheel"}}) {
        if (s->kind == Kind::Rack) continue;
        if (g->undercut) out.warnings.push_back(std::string(name) + ": undercut (a larger shift avoids it)");
        if (g->pointed) out.warnings.push_back(std::string(name) + ": the tip is narrow (under 0.2 mn)");
    }

    // The load (ISO 6336), when there is one.
    if (pair.torque <= 0.0) return out;
    const Material* m1 = findMaterial(pair.pinionMaterial);
    const Material* m2 = findMaterial(pair.wheelMaterial);
    if (m1 == nullptr || m2 == nullptr) {
        out.problems.push_back("unknown material");
        return out;
    }
    const double b = std::min(p.width, w.width);
    const double d1 = g1.reference;
    out.tangentialForce = 2000.0 * pair.torque / d1;
    out.radialForce = out.tangentialForce * std::tan(awt);
    out.axialForce = out.tangentialForce * std::tan(beta);
    out.pitchSpeed = kPi * d1 * pair.speed / 60000.0;
    const double ka = std::max(1.0, pair.application);
    const double u = rack ? 1e9 : out.ratio;
    // KV, method C.
    const int q = std::clamp(pair.quality, 6, 12);
    static const double k1Spur[] = {9.6, 15.3, 24.5, 34.5, 53.6, 76.6, 122.5};
    static const double k1Helical[] = {8.5, 13.6, 21.8, 30.7, 47.7, 68.2, 109.1};
    const double mix = std::clamp(out.overlapRatio, 0.0, 1.0);
    const double k1 = k1Spur[q - 6] * (1.0 - mix) + k1Helical[q - 6] * mix;
    const double k2 = 0.0193 * (1.0 - mix) + 0.0087 * mix;
    const double load = std::max(100.0, ka * out.tangentialForce / b);
    out.dynamic = 1.0 + (k1 / load + k2) * p.teeth * out.pitchSpeed / 100.0 * std::sqrt(u * u / (1.0 + u * u));
    const double kh = ka * out.dynamic * std::max(1.0, pair.faceLoad);
    // Contact.
    const double zh = std::sqrt(2.0 * std::cos(bb) * std::cos(awt) / (std::pow(std::cos(at), 2) * std::sin(awt)));
    const double ze = std::sqrt(1.0 / (kPi * ((1.0 - m1->poisson * m1->poisson) / m1->youngs +
                                               (1.0 - m2->poisson * m2->poisson) / m2->youngs)));
    const double ea = out.contactRatio, eb = out.overlapRatio;
    const double zeps = eb < 1.0 ? std::sqrt((4.0 - ea) / 3.0 * (1.0 - eb) + eb / ea) : std::sqrt(1.0 / ea);
    const double zbeta = 1.0 / std::sqrt(std::cos(beta));
    const double ratioTerm = rack ? 1.0 : internal ? (u - 1.0) / u : (u + 1.0) / u;
    out.contactStress = zh * ze * zeps * zbeta * std::sqrt(out.tangentialForce / (d1 * b) * ratioTerm) * std::sqrt(kh);
    out.contactSafety1 = m1->contactLimit / out.contactStress;
    out.contactSafety2 = m2->contactLimit / out.contactStress;
    // Bending.
    const double ybeta = 1.0 - std::min(eb, 1.0) * std::min(deg(beta), 30.0) / 120.0;
    const double ebn = ea;
    bendingFactors(p, g1, ebn, out.formFactor1, out.stressFactor1);
    if (w.kind == Kind::External) {
        bendingFactors(w, g2, ebn, out.formFactor2, out.stressFactor2);
    } else {
        // A ring or a rack: a tooth like a rack's, approximated by an external gear of very many teeth.
        Spec like = w;
        like.kind = Kind::External;
        like.teeth = 400;
        like.shift = 0.0;
        like.thinning = 0.0;
        bendingFactors(like, geometry(like), ebn, out.formFactor2, out.stressFactor2);
        out.warnings.push_back(std::string(rack ? "rack" : "ring") + ": the tooth bending factors are approximated by a rack's");
    }
    const double kf = ka * out.dynamic * std::max(1.0, pair.faceLoad);
    out.bendingStress1 = out.tangentialForce / (b * mn) * out.formFactor1 * out.stressFactor1 * ybeta * kf;
    out.bendingStress2 = out.tangentialForce / (b * mn) * out.formFactor2 * out.stressFactor2 * ybeta * kf;
    out.bendingSafety1 = 2.0 * m1->bendingLimit / out.bendingStress1;
    out.bendingSafety2 = 2.0 * m2->bendingLimit / out.bendingStress2;
    if (std::min(out.contactSafety1, out.contactSafety2) < 1.0) out.problems.push_back("the flanks will pit: contact safety under 1");
    if (std::min(out.bendingSafety1, out.bendingSafety2) < 1.4) out.problems.push_back("a tooth may break: bending safety under 1.4");
    return out;
}

Spec sunOf(const Planetary& s) {
    Spec g;
    g.module = s.module;
    g.teeth = s.sun;
    g.pressureAngle = s.pressureAngle;
    g.width = s.width;
    g.shift = s.sunShift;
    g.thinning = s.thinning;
    return g;
}

Spec planetOf(const Planetary& s) {
    Spec g = sunOf(s);
    g.teeth = s.planet;
    g.shift = s.planetShift;
    return g;
}

Spec ringOf(const Planetary& s) {
    Spec g = sunOf(s);
    g.kind = Kind::Internal;
    g.teeth = s.ring;
    g.shift = s.ringShift;
    g.addendum = s.ringAddendum;
    return g;
}

PlanetaryCheck checkPlanetary(const Planetary& s) {
    PlanetaryCheck c;
    if (s.sun < 4 || s.planet < 4 || s.ring < 4 || s.planets < 1 || !(s.module > 0)) {
        c.problems.push_back("the set needs at least four teeth on each gear, a planet and a module");
        return c;
    }
    c.ratio = 1.0 + static_cast<double>(s.ring) / s.sun;
    Pair sp;
    sp.pinion = sunOf(s);
    sp.wheel = planetOf(s);
    Pair pr;
    pr.pinion = planetOf(s);
    pr.wheel = ringOf(s);
    const Rating a = rate(sp);
    const Rating b = rate(pr);
    for (const auto& why : a.problems) c.problems.push_back("sun and planet: " + why);
    for (const auto& why : b.problems) c.problems.push_back("planet and ring: " + why);
    c.sunPlanet = a.centreDistance;
    c.planetRing = b.centreDistance;
    c.coaxial = std::fabs(c.sunPlanet - c.planetRing) < 1e-3;
    if (!c.coaxial) {
        char text[160];
        std::snprintf(text, sizeof text, "the planet's two meshes need %.3f and %.3f mm from the middle: shift the gears",
                      c.sunPlanet, c.planetRing);
        c.problems.push_back(text);
    }
    c.assembles = (s.sun + s.ring) % s.planets == 0;
    for (int i = 0; i < s.planets; ++i) c.angles.push_back(360.0 * i / s.planets);
    if (!c.assembles) {
        c.problems.push_back("(sun + ring) / planets is not whole: the planets cannot be spaced evenly");
    }
    const double tip = geometry(planetOf(s)).tip;
    c.planetGap = s.planets > 1 ? 2.0 * c.sunPlanet * std::sin(kPi / s.planets) - tip : tip;
    c.clear = s.planets == 1 || c.planetGap > 0.5 * s.module;
    if (!c.clear) c.problems.push_back("neighbouring planets touch: fewer planets or a smaller planet");
    return c;
}

std::vector<std::pair<std::string, std::string>> dataRows(const Spec& g, const Spec* mate, double a, int quality) {
    const Geometry geo = geometry(g);
    std::vector<std::pair<std::string, std::string>> rows;
    if (g.kind == Kind::Worm || g.kind == Kind::WormWheel) {
        // A worm or its wheel (DIN 3975, the drawing's data after DIN 3966-3).
        const WormGeometry wg = worm(g);
        const bool isWorm = g.kind == Kind::Worm;
        rows.push_back({"Axial module mx", number(g.module)});
        rows.push_back({isWorm ? "Number of starts z1" : "Number of teeth z2", std::to_string(g.teeth)});
        rows.push_back({"Flank form", "ZA (DIN 3975)"});
        rows.push_back({"Axial pressure angle αx", number(g.pressureAngle) + "°"});
        rows.push_back({"Lead angle γm", number(wg.leadAngle, 4) + "°"});
        rows.push_back({"Hand of helix", "right"});
        rows.push_back({"Diameter quotient q", number(g.diameterQuotient)});
        if (isWorm) {
            rows.push_back({"Axial pitch px", number(wg.axialPitch, 4)});
            rows.push_back({"Lead pz", number(wg.lead, 4)});
            rows.push_back({"Reference diameter dm1", number(wg.wormPitch)});
            rows.push_back({"Tip diameter da1", number(wg.wormTip)});
            rows.push_back({"Root diameter df1", number(wg.wormRoot)});
            rows.push_back({"Thread length b1", number(g.width)});
            rows.push_back({"Accuracy grade DIN 3974", std::to_string(quality)});
            rows.push_back({"Mating wheel: number of teeth", std::to_string(mate != nullptr ? mate->teeth : g.mateTeeth)});
        } else {
            rows.push_back({"Profile shift coefficient x2", number(g.shift, 4)});
            rows.push_back({"Reference diameter d2", number(wg.wheelPitch)});
            rows.push_back({"Throat diameter da2", number(wg.wheelThroat)});
            rows.push_back({"Outside diameter de2", number(geometry(wormWheelAsHelical(g)).tip)});
            rows.push_back({"Root diameter df2", number(wg.wheelRoot)});
            rows.push_back({"Throat radius rk", number(wg.throatRadius)});
            rows.push_back({"Centre distance a", number(wg.centreDistance)});
            rows.push_back({"Accuracy grade DIN 3974", std::to_string(quality)});
            if (g.bore > 0.0) rows.push_back({"Bore", "Ø" + number(g.bore) + " H7"});
            rows.push_back({"Mating worm: number of starts", std::to_string(mate != nullptr ? mate->teeth : g.mateTeeth)});
        }
        return rows;
    }
    if (g.kind == Kind::Bevel) {
        // A straight bevel gear (ISO 23509, the drawing's data after ISO 1340 / DIN 3966-2).
        const BevelGeometry bv = bevel(g);
        rows.push_back({"Outer transverse module met", number(g.module)});
        rows.push_back({"Number of teeth z", std::to_string(g.teeth)});
        const bool basic = std::fabs(g.addendum - 1.0) < 1e-9 && std::fabs(g.dedendum - 1.25) < 1e-9;
        rows.push_back({"Basic rack profile", basic ? "ISO 53" : "ha " + number(g.addendum) + " m, hf " + number(g.dedendum) + " m"});
        rows.push_back({std::fabs(g.helixAngle) > 1e-9 ? "Normal pressure angle αn" : "Pressure angle α", number(g.pressureAngle) + "°"});
        if (std::fabs(g.helixAngle) > 1e-9) {
            rows.push_back({"Mean spiral angle βm", number(std::fabs(g.helixAngle), 3) + "°"});
            rows.push_back({"Hand of spiral", g.helixAngle > 0 ? "right" : "left"});
        }
        rows.push_back({"Shaft angle Σ", number(g.shaftAngle) + "°"});
        rows.push_back({"Pitch cone angle δ", number(bv.pitchAngle, 4) + "°"});
        rows.push_back({"Face angle δa", number(bv.faceAngle, 4) + "°"});
        rows.push_back({"Root angle δf", number(bv.rootAngle, 4) + "°"});
        rows.push_back({"Outer cone distance Re", number(bv.coneDistance)});
        rows.push_back({"Face width b", number(g.width)});
        rows.push_back({"Profile shift coefficient x", number(g.shift, 4)});
        rows.push_back({"Outer pitch diameter de", number(geo.reference)});
        rows.push_back({"Outer tip diameter dae", number(bv.outerTip)});
        rows.push_back({"Apex to crown", number(bv.crown)});
        rows.push_back({"Tooth thickness at the heel", number(geo.toothThickness)});
        rows.push_back({"Accuracy grade ISO 17485", std::to_string(quality)});
        if (g.bore > 0.0) rows.push_back({"Bore", "Ø" + number(g.bore) + " H7"});
        rows.push_back({"Mating gear: number of teeth", std::to_string(mate != nullptr ? mate->teeth : g.mateTeeth)});
        return rows;
    }
    rows.push_back({"Normal module mn", number(g.module)});
    rows.push_back({"Number of teeth z", std::to_string(g.teeth)});
    const bool iso53 = std::fabs(g.addendum - 1.0) < 1e-9 && std::fabs(g.dedendum - 1.25) < 1e-9;
    rows.push_back({"Basic rack profile", iso53 ? "ISO 53" : "ha " + number(g.addendum) + " mn, hf " + number(g.dedendum) + " mn"});
    rows.push_back({"Pressure angle αn", number(g.pressureAngle) + "°"});
    rows.push_back({"Helix angle β", number(std::fabs(g.helixAngle)) + "°"});
    if (std::fabs(g.helixAngle) > 1e-9) rows.push_back({"Helix hand", g.helixAngle > 0 ? "right" : "left"});
    if (g.kind != Kind::Rack) {
        rows.push_back({"Profile shift coefficient x", number(g.shift, 4)});
        rows.push_back({"Reference diameter d", number(geo.reference)});
        rows.push_back({"Tip diameter da", number(geo.tip)});
        rows.push_back({"Root diameter df", number(geo.root)});
    }
    if (g.kind == Kind::External) {
        rows.push_back({"Span over k teeth Wk (k = " + std::to_string(geo.spanTeeth) + ")", number(geo.span)});
    } else {
        rows.push_back({"Tooth thickness sn", number(geo.toothThickness)});
    }
    rows.push_back({"Accuracy grade ISO 1328-1", std::to_string(quality)});
    if ((g.kind == Kind::External || g.kind == Kind::Bevel) && g.bore > 0.0) {
        // The hole for the shaft, short enough for the table's column; the full designation is "Gear shaft".
        const Body b = body(g);
        const std::string d = number(g.bore);
        switch (g.shaft) {
            case Shaft::Bore: rows.push_back({"Bore", "Ø" + d + " H7"}); break;
            case Shaft::Keyway:
            case Shaft::TwoKeyways:
                rows.push_back({"Bore", "Ø" + d + " H7"});
                if (b.keyWidth > 0.0) {
                    rows.push_back({std::string(g.shaft == Shaft::TwoKeyways ? "2 keyways" : "Keyway") + " DIN 6885 b / d + t2",
                                    number(b.keyWidth) + " JS9 / " + number(g.bore + b.hubDepth)});
                }
                break;
            case Shaft::DFlat:
            case Shaft::DoubleD:
                rows.push_back({"Bore", "Ø" + d});
                rows.push_back({g.shaft == Shaft::DoubleD ? "Across the flats" : "Bore to the flat", number(b.flat)});
                break;
            case Shaft::Square: rows.push_back({"Square hole", d}); break;
            case Shaft::Hexagon: rows.push_back({"Hexagon hole", d}); break;
            case Shaft::SplineIso14:
                if (const auto sp = straightSplineFor(g.bore, g.splineSeries)) {
                    rows.push_back({std::string("Spline ISO 14 (") + (g.splineSeries == 1 ? "medium" : "light") + ")",
                                    std::to_string(sp->splines) + " x " + number(sp->minor) + " x " + number(sp->major)});
                }
                break;
            case Shaft::SplineDin5480: {
                const InvoluteSpline sp = involuteSplineFor(g.bore, g.splineModule);
                rows.push_back({"Spline DIN 5480", "N" + number(sp.reference) + "x" + number(sp.module) + "x" +
                                                       std::to_string(sp.teeth) + " 9H"});
                break;
            }
        }
    }
    if (mate != nullptr) {
        rows.push_back({"Mating gear: number of teeth", std::to_string(mate->teeth)});
        if (a > 0.0) rows.push_back({"Centre distance a", number(a)});
    }
    return rows;
}

std::map<std::string, std::string> properties(const Spec& g, const Spec* mate, double a, int quality) {
    std::map<std::string, std::string> out;
    out["Gear kind"] = kindName(g.kind);
    out["Gear module"] = number(g.module, 6);
    out["Gear teeth"] = std::to_string(g.teeth);
    out["Gear pressure angle"] = number(g.pressureAngle, 6);
    out["Gear helix angle"] = number(g.helixAngle, 6);
    out["Gear shift"] = number(g.shift, 6);
    out["Gear width"] = number(g.width, 6);
    out["Gear addendum"] = number(g.addendum, 6);
    out["Gear dedendum"] = number(g.dedendum, 6);
    out["Gear root radius"] = number(g.rootRadius, 6);
    out["Gear thinning"] = number(g.thinning, 6);
    out["Gear bore"] = number(g.bore, 6);
    out["Gear rim"] = number(g.rim, 6);
    // The body, for a part made earlier to be read back.
    for (const auto& [key, value] : paramsOf(g)) out["Gear body " + key] = number(value, 6);
    if ((g.kind == Kind::External || g.kind == Kind::Bevel) && g.bore > 0.0) out["Gear shaft"] = body(g).shaft;
    int i = 1;
    for (const auto& [label, value] : dataRows(g, mate, a, quality)) {
        char key[32];
        std::snprintf(key, sizeof key, "Gear row %02d", i);
        out[key] = label;
        std::snprintf(key, sizeof key, "Gear value %02d", i++);
        out[key] = value;
    }
    return out;
}

DrawingTable table(const Spec& g, const Spec* mate, double a, int quality) {
    DrawingTable t;
    t.widths = {58.0, 36.0};
    t.header = true;
    t.cells.push_back({"Gear data", ""});
    const auto rows = dataRows(g, mate, a, quality);
    for (std::size_t i = 1; i <= rows.size(); ++i) {
        char row[48], value[48];
        std::snprintf(row, sizeof row, "$PRP:\"Gear row %02d\"", static_cast<int>(i));
        std::snprintf(value, sizeof value, "$PRP:\"Gear value %02d\"", static_cast<int>(i));
        t.cells.push_back({row, value});
    }
    return t;
}

std::optional<DrawingTable> tableOf(const std::map<std::string, std::string>& p, double w, double h) {
    if (p.find("Gear kind") == p.end()) return std::nullopt;
    DrawingTable t;
    t.widths = {58.0, 36.0};
    t.header = true;
    t.cells.push_back({"Gear data", ""});
    for (int i = 1;; ++i) {
        char key[32];
        std::snprintf(key, sizeof key, "Gear row %02d", i);
        if (p.find(key) == p.end()) break;
        char row[48], value[48];
        std::snprintf(row, sizeof row, "$PRP:\"Gear row %02d\"", i);
        std::snprintf(value, sizeof value, "$PRP:\"Gear value %02d\"", i);
        t.cells.push_back({row, value});
    }
    if (t.cells.size() < 2) return std::nullopt;
    // Inside the frame (10 mm from the paper's edge), 2 mm clear of it.
    const double right = w - 12.0, top = h - 12.0;
    t.at = {right - 94.0, top - t.rowHeight * static_cast<double>(t.cells.size())};
    return t;
}

std::optional<Spec> fromProperties(const std::map<std::string, std::string>& p) {
    const auto it = p.find("Gear kind");
    if (it == p.end()) return std::nullopt;
    Spec g;
    const auto kind = kindFrom(it->second);
    if (!kind) return std::nullopt;
    g.kind = *kind;
    const auto get = [&](const char* key, double& to) {
        const auto found = p.find(key);
        if (found == p.end()) return;
        std::istringstream in(found->second);
        in.imbue(std::locale::classic());
        double v = 0.0;
        if (in >> v) to = v;
    };
    double teeth = g.teeth;
    get("Gear module", g.module);
    get("Gear teeth", teeth);
    g.teeth = static_cast<int>(std::lround(teeth));
    get("Gear pressure angle", g.pressureAngle);
    get("Gear helix angle", g.helixAngle);
    get("Gear shift", g.shift);
    get("Gear width", g.width);
    get("Gear addendum", g.addendum);
    get("Gear dedendum", g.dedendum);
    get("Gear root radius", g.rootRadius);
    get("Gear thinning", g.thinning);
    get("Gear bore", g.bore);
    get("Gear rim", g.rim);
    std::map<std::string, double> params;
    for (const auto& [key, value] : p) {
        if (key.rfind("Gear body ", 0) != 0) continue;
        std::istringstream in(value);
        in.imbue(std::locale::classic());
        double v = 0.0;
        if (in >> v) params[key.substr(10)] = v;
    }
    if (!params.empty()) {
        const Spec full = specOf(params);
        // The body's fields only; the teeth come from the keys above.
        g.direction = full.direction;
        g.hub = full.hub;
        g.hubDiameter = full.hubDiameter;
        g.hubLength = full.hubLength;
        g.shaft = full.shaft;
        g.flat = full.flat;
        g.splineSeries = full.splineSeries;
        g.splineModule = full.splineModule;
        g.setScrew = full.setScrew;
        g.setScrewAngle = full.setScrewAngle;
        g.toothChamfer = full.toothChamfer;
        g.boreChamfer = full.boreChamfer;
        g.hubChamfer = full.hubChamfer;
        g.web = full.web;
        g.webThickness = full.webThickness;
        g.rimThickness = full.rimThickness;
        g.webHoles = full.webHoles;
        g.webHoleDiameter = full.webHoleDiameter;
        g.rackHoles = full.rackHoles;
        g.rackScrew = full.rackScrew;
        g.mateTeeth = full.mateTeeth;
        g.shaftAngle = full.shaftAngle;
        g.diameterQuotient = full.diameterQuotient;
    }
    return g;
}

std::string designation(const Spec& g) {
    const bool helical = std::fabs(g.helixAngle) > 1e-9;
    if (g.kind == Kind::Worm || g.kind == Kind::WormWheel) {
        // DIN 3975: "Worm ZA m 2 z1 2 q 10", "Worm wheel m 2 z2 40 / z1 2 q 10".
        std::string w = std::string(g.kind == Kind::Worm ? "Worm ZA m" : "Worm wheel m") + number(g.module) +
                        (g.kind == Kind::Worm ? " z" + std::to_string(g.teeth) : " z" + std::to_string(g.teeth) + " / z" + std::to_string(g.mateTeeth)) +
                        " q" + number(g.diameterQuotient);
        return w;
    }
    std::string name = g.kind == Kind::Bevel ? std::string(helical ? "Spiral bevel gear" : "Bevel gear")
                       : g.kind == Kind::Rack ? (helical ? "Helical rack" : "Rack")
                       : g.kind == Kind::Internal ? (helical ? "Internal helical gear" : "Internal gear")
                                                  : (helical ? "Helical gear" : "Gear");
    name += " m" + number(g.module) + (g.kind == Kind::Rack ? " x" : " z") + std::to_string(g.teeth);
    if (helical) name += " β" + number(std::fabs(g.helixAngle), 2) + "° " + (g.helixAngle > 0 ? "R" : "L");
    if (g.kind == Kind::Bevel) name += " / z" + std::to_string(g.mateTeeth) + (std::fabs(g.shaftAngle - 90.0) > 1e-9 ? " Σ" + number(g.shaftAngle, 2) + "°" : "");
    return name;
}

Document part(const Spec& g, const Spec* mate, double a, int quality, const std::string& material) {
    Document doc(DocumentType::Part, designation(g));
    Feature f;
    f.type = FeatureType::Gear;
    f.params = paramsOf(g);
    doc.addFeature(f);
    Appearance look;
    look.material = material;
    doc.setAppearance(look);
    auto props = properties(g, mate, a, quality);
    props["Description"] = designation(g);
    doc.setProperties(props);
    doc.markSaved();
    return doc;
}

namespace {

Transform turned(double x, double y, double degrees) {
    return Transform::translation(x, y, 0.0) * Transform::rotation(0.0, 0.0, 1.0, rad(degrees));
}

}  // namespace

std::vector<Placed> layout(const Pair& pair) {
    std::vector<Placed> out;
    const Rating r = rate(pair);
    const Spec& p = pair.pinion;
    const Spec& w = pair.wheel;
    const double a = r.centreDistance > 0.0 ? r.centreDistance : pair.centreDistance;
    if (w.kind == Kind::Rack) {
        // The rack along X under the pinion; a tooth space of the rack under the pinion's tooth.
        const double pt = kPi * w.module / std::cos(rad(w.helixAngle));
        const double x = std::round(w.teeth / 2.0) * pt;
        out.push_back({p, turned(x, a, 180.0), "Pinion"});
        out.push_back({w, Transform{}, "Rack"});
        return out;
    }
    if (w.kind == Kind::WormWheel || p.kind == Kind::Worm) {
        // The wheel's axis along Z, the middle of its face at the origin; the worm's along X at
        // y = -a under it, a thread of the worm at the top in a space of the wheel there.
        const WormGeometry wg = worm(w);
        const double r2 = wg.wheelPitch / 2.0;
        const double twist = (w.width / 2.0) * std::tan(rad(wg.leadAngle)) / r2;
        const double psi = -kPi - kPi / w.teeth - twist;
        out.push_back({p, Transform::translation(0.0, -wg.centreDistance, 0.0) *
                              Transform::rotation(1.0, 1.0, 1.0, 2.0 * kPi / 3.0), "Worm"});
        out.push_back({w, Transform::rotation(0.0, 0.0, 1.0, psi) * Transform::translation(0.0, 0.0, -w.width / 2.0),
                       "Worm wheel"});
        return out;
    }
    if (w.kind == Kind::Bevel) {
        // Both apexes at the origin: the pinion's axis along Z, the wheel's turned Σ about Y toward
        // +X; their pitch cones touch along the line in the XZ plane at δ1 from Z, where a space of
        // the pinion (turned to +X) takes a tooth of the wheel (turned to its own -X).
        out.push_back({p, turned(0.0, 0.0, -90.0 + 180.0 / p.teeth), "Pinion"});
        out.push_back({w, Transform::rotation(0.0, 1.0, 0.0, rad(p.shaftAngle)) * Transform::rotation(0.0, 0.0, 1.0, kPi / 2.0),
                       "Wheel"});
        return out;
    }
    if (w.kind == Kind::Internal) {
        out.push_back({w, turned(0.0, 0.0, -90.0), "Ring gear"});
        out.push_back({p, turned(a, 0.0, -90.0), "Pinion"});
        return out;
    }
    out.push_back({p, turned(0.0, 0.0, -90.0 + 180.0 / p.teeth), "Pinion"});
    out.push_back({w, turned(a, 0.0, 90.0), "Wheel"});
    return out;
}

std::vector<Placed> layout(const Planetary& set) {
    std::vector<Placed> out;
    const PlanetaryCheck c = checkPlanetary(set);
    const double a = c.sunPlanet;
    const Spec sun = sunOf(set), planet = planetOf(set), ring = ringOf(set);
    out.push_back({sun, turned(0.0, 0.0, -90.0 + 180.0 / sun.teeth), "Sun"});
    out.push_back({ring, turned(0.0, 0.0, set.planet % 2 == 0 ? -90.0 : -90.0 + 180.0 / ring.teeth), "Ring gear"});
    for (int i = 0; i < set.planets; ++i) {
        const double at = 360.0 * i / set.planets;
        // Planet 0 turned so a tooth meets the sun's space; the others roll there with the carrier.
        const double spin = 90.0 + at * (1.0 + static_cast<double>(set.sun) / set.planet);
        out.push_back({planet, turned(a * std::cos(rad(at)), a * std::sin(rad(at)), spin),
                       "Planet " + std::to_string(i + 1)});
    }
    return out;
}

// ---- Gears that turn ---------------------------------------------------------------------------

namespace {

const char* const kHeldNames[] = {"ring", "carrier", "sun"};

std::array<double, 3> axisOf(const Placed& p) { return p.placement.apply({0.0, 0.0, 0.0}); }

TrainJoint turning(const std::string& name, int moving, const std::array<double, 3>& point, int driver, double ratio) {
    TrainJoint j;
    j.name = name;
    j.moving = moving;
    j.point = point;
    j.driver = driver;
    j.ratio = ratio;
    return j;
}

// A rectangle from (x0, y0) to (x1, y1) as four sketch lines.
void rectangle(Sketch& s, double x0, double y0, double x1, double y1) {
    s.lines.push_back({{x0, y0}, {x1, y0}});
    s.lines.push_back({{x1, y0}, {x1, y1}});
    s.lines.push_back({{x1, y1}, {x0, y1}});
    s.lines.push_back({{x0, y1}, {x0, y0}});
}

void extrudeAt(Document& part, double z, Sketch sketch, double depth, const std::string& name) {
    SketchFrame frame;
    frame.origin = {0.0, 0.0, z};
    sketch.frame = frame;
    Feature drawn;
    drawn.type = FeatureType::Sketch;
    drawn.name = name + " sketch";
    drawn.sketch = std::move(sketch);
    const FeatureId id = part.addFeature(std::move(drawn));
    Feature body;
    body.type = FeatureType::Extrude;
    body.name = name;
    body.sketches = {id};
    body.params = {{"depth", depth}};
    part.addFeature(std::move(body));
}

double plateThickness(const Train& t) {
    double m = 1.0;
    for (const Placed& p : t.gears) m = std::max(m, p.gear.module);
    return std::max(4.0, std::round(2.0 * m));
}

}  // namespace

const char* heldName(Held held) { return kHeldNames[static_cast<int>(held)]; }
std::optional<Held> heldFrom(const std::string& name) {
    for (int i = 0; i < 3; ++i) {
        if (name == kHeldNames[i]) return static_cast<Held>(i);
    }
    return std::nullopt;
}

Train train(const Pair& pair) {
    Train t;
    t.gears = layout(pair);
    const Spec& p = pair.pinion;
    const Spec& w = pair.wheel;
    t.width = std::max(p.width, w.width);
    t.input = "Pinion";
    // The pinion is gear 0 except in an internal pair, where the ring comes first.
    const int pin = w.kind == Kind::Internal ? 1 : 0, other = 1 - pin;
    TrainJoint input = turning("Pinion", pin, axisOf(t.gears[pin]), -1, 1.0);
    if (w.kind == Kind::Rack) {
        // Turning the pinion (above the rack) by +θ moves its lowest point, and the rack, +X by r θ.
        const double r = geometry(p).reference / 2.0;
        TrainJoint rack;
        rack.name = "Rack";
        rack.moving = other;
        rack.slides = true;
        rack.direction = {1.0, 0.0, 0.0};
        rack.driver = 0;
        rack.ratio = kPi * r / 180.0;
        // As far as the rack reaches under the pinion either way.
        const double pt = kPi * w.module / std::cos(rad(w.helixAngle));
        const double length = w.teeth * pt, at = axisOf(t.gears[pin])[0];
        const double travel = std::max(0.0, std::min(at, length - at) - geometry(p).tip / 2.0);
        rack.low = -travel;
        rack.high = travel;
        input.low = -travel / rack.ratio;
        input.high = travel / rack.ratio;
        t.joints = {input, rack};
        t.output = "Rack";
        t.ratio = 2.0 * kPi * r;
        return t;
    }
    const bool internal = w.kind == Kind::Internal;
    const double ratio = (internal ? 1.0 : -1.0) * p.teeth / static_cast<double>(w.teeth);
    t.joints = {input, turning(internal ? "Ring gear" : "Wheel", other, axisOf(t.gears[other]), 0, ratio)};
    if (w.kind == Kind::WormWheel) {
        t.joints[0].name = "Worm";
        t.joints[0].direction = {1.0, 0.0, 0.0};
        t.joints[1].name = "Worm wheel";
        t.input = "Worm";
        t.output = "Worm wheel";
        t.width = w.width;
    }
    if (w.kind == Kind::Bevel) {
        // The wheel turns about its own axis, through the common apex.
        const double s = rad(p.shaftAngle);
        t.joints[1].direction = {std::sin(s), 0.0, std::cos(s)};
        t.width = std::max(bevel(p).back, bevel(w).back);
    }
    t.output = t.joints[1].name;
    t.ratio = 1.0 / ratio;
    return t;
}

Train train(const Planetary& set, Held held) {
    Train t;
    t.gears = layout(set);
    t.width = set.width;
    t.carrier = true;
    t.carrierHeld = held == Held::Carrier;
    t.carrierOrbit = checkPlanetary(set).sunPlanet;
    const double zs = set.sun, zp = set.planet, zr = set.ring;
    // Each planet with a bore for its pin, as a carrier's planets have.
    for (std::size_t i = 2; i < t.gears.size(); ++i) {
        Spec& planet = t.gears[i].gear;
        if (planet.bore <= 0.0) planet.bore = std::max(2.0, std::floor(0.4 * geometry(planet).root));
    }
    const auto planets = [&](double ratio) {
        for (std::size_t i = 2; i < t.gears.size(); ++i) {
            TrainJoint j = turning(t.gears[i].name, static_cast<int>(i), axisOf(t.gears[i]), 0, ratio);
            j.base = kCarrier;
            t.joints.push_back(j);
        }
    };
    // Willis: (ωs - ωc) / (ωr - ωc) = -zr / zs; a planet turns on its pin by -(ωs - ωc) zs / zp.
    switch (held) {
        case Held::Ring:
            t.held = {1};
            t.input = "Sun";
            t.output = "Carrier";
            t.joints.push_back(turning("Sun", 0, {0, 0, 0}, -1, 1.0));
            t.joints.push_back(turning("Carrier", kCarrier, {0, 0, 0}, 0, zs / (zs + zr)));
            planets(-zs * zr / (zp * (zs + zr)));
            t.ratio = (zs + zr) / zs;
            break;
        case Held::Carrier:
            t.input = "Sun";
            t.output = "Ring gear";
            t.joints.push_back(turning("Sun", 0, {0, 0, 0}, -1, 1.0));
            t.joints.push_back(turning("Ring gear", 1, {0, 0, 0}, 0, -zs / zr));
            planets(-zs / zp);
            t.ratio = -zr / zs;
            break;
        case Held::Sun:
            t.held = {0};
            t.input = "Ring gear";
            t.output = "Carrier";
            t.joints.push_back(turning("Ring gear", 1, {0, 0, 0}, -1, 1.0));
            t.joints.push_back(turning("Carrier", kCarrier, {0, 0, 0}, 0, zr / (zs + zr)));
            planets(zs * zr / (zp * (zs + zr)));
            t.ratio = (zs + zr) / zr;
            break;
    }
    return t;
}

TrainAssembly assemble(const Train& t) {
    TrainAssembly out;
    for (std::size_t i = 0; i < t.gears.size(); ++i) {
        Component c;
        c.id = static_cast<ComponentId>(i + 1);
        c.name = t.gears[i].name;
        c.placement = t.gears[i].placement;
        out.components.push_back(c);
    }
    for (const int held : t.held) out.components[static_cast<std::size_t>(held)].fixed = true;
    Component frame;
    frame.id = static_cast<ComponentId>(t.gears.size() + 1);
    frame.name = "Frame";
    frame.fixed = true;
    out.components.push_back(frame);
    if (t.carrier) {
        Component carrier;
        carrier.id = static_cast<ComponentId>(t.gears.size() + 2);
        carrier.name = "Carrier";
        carrier.fixed = t.carrierHeld;
        out.components.push_back(carrier);
    }
    const auto component = [&](int index) -> const Component& {
        if (index == kFrame) return out.components[t.gears.size()];
        if (index == kCarrier) return out.components[t.gears.size() + 1];
        return out.components[static_cast<std::size_t>(index)];
    };
    for (std::size_t i = 0; i < t.joints.size(); ++i) {
        const TrainJoint& tj = t.joints[i];
        Joint j = makeJoint(tj.slides ? Joint::Type::Prismatic : Joint::Type::Revolute, component(tj.base),
                            component(tj.moving), tj.point, tj.direction);
        j.id = static_cast<JointId>(i + 1);
        j.name = tj.name;
        j.low = tj.low;
        j.high = tj.high;
        if (tj.driver >= 0) {
            j.driver = static_cast<JointId>(tj.driver + 1);
            j.ratio = tj.ratio;
        }
        out.joints.push_back(j);
    }
    return out;
}

Document framePart(const Train& t) {
    Document doc(DocumentType::Part, "Frame");
    const bool cones = std::any_of(t.gears.begin(), t.gears.end(), [](const Placed& p) {
        return p.gear.kind == Kind::Bevel || p.gear.kind == Kind::Worm || p.gear.kind == Kind::WormWheel;
    });
    if (cones) {
        // Bevel gears: a base plate under both (square to Y, below the lowest of them), the gears
        // taken as their tip circles at the crown and their hubs.
        double x0 = 1e300, y0 = 1e300, x1 = -1e300, y1 = -1e300, top = -1e300, z0 = 1e300, low = 1e300;
        for (const Placed& p : t.gears) {
            // Each gear as two circles round its axis: where it is widest and where it ends.
            std::vector<std::pair<double, double>> rings;
            if (p.gear.kind == Kind::Bevel) {
                const BevelGeometry bv = bevel(p.gear);
                const Body by = body(p.gear);
                rings = {{bv.outerTip / 2.0, bv.crown}, {by.hubDiameter > 0.0 ? by.hubDiameter / 2.0 : 0.0, bv.back + by.frontHub}};
            } else if (p.gear.kind == Kind::Worm) {
                const WormGeometry wg = worm(p.gear);
                rings = {{wg.wormTip / 2.0, -p.gear.width / 2.0}, {wg.wormTip / 2.0, p.gear.width / 2.0}};
            } else {
                const WormGeometry wg = worm(p.gear);
                const Body by = body(wormWheelAsHelical(p.gear));
                rings = {{wg.wheelOutside / 2.0, by.from - by.backHub}, {wg.wheelOutside / 2.0, by.to + by.frontHub}};
            }
            for (int i = 0; i < 72; ++i) {
                const double a = 2.0 * kPi * i / 72.0;
                for (const auto& [r, z] : rings) {
                    const auto q = p.placement.apply({r * std::cos(a), r * std::sin(a), z});
                    x0 = std::min(x0, q[0]);
                    x1 = std::max(x1, q[0]);
                    z0 = std::min(z0, q[2]);
                    top = std::max(top, q[2]);
                    low = std::min(low, q[1]);
                }
            }
            // The apex too: the plate runs under the meeting point.
            x0 = std::min(x0, 0.0);
            z0 = std::min(z0, 0.0);
        }
        (void)y0;
        (void)y1;
        const double thick = plateThickness(t), margin = 6.0;
        // The plate's sketch on the XZ plane facing -Y: sketch x along X, sketch y along Z.
        Sketch s;
        rectangle(s, x0 - margin, z0 - margin, x1 + margin, top + margin);
        SketchFrame frame;
        frame.origin = {0.0, low - 2.0, 0.0};
        frame.x = {1.0, 0.0, 0.0};
        frame.y = {0.0, 0.0, 1.0};
        frame.normal = {0.0, -1.0, 0.0};
        s.frame = frame;
        Feature drawn;
        drawn.type = FeatureType::Sketch;
        drawn.name = "Plate sketch";
        drawn.sketch = std::move(s);
        const FeatureId id = doc.addFeature(std::move(drawn));
        Feature plate;
        plate.type = FeatureType::Extrude;
        plate.name = "Plate";
        plate.sketches = {id};
        plate.params = {{"depth", thick}};
        doc.addFeature(std::move(plate));
        Appearance look;
        look.material = "aluminium";
        doc.setAppearance(look);
        doc.setProperties({{"Description", "Frame"}});
        doc.markSaved();
        return doc;
    }
    double x0 = 1e300, y0 = 1e300, x1 = -1e300, y1 = -1e300;
    for (const Placed& p : t.gears) {
        for (const Point2& q : outline(p.gear, 0.05).outer.points) {
            const auto at = p.placement.apply({q.x, q.y, 0.0});
            x0 = std::min(x0, at[0]);
            y0 = std::min(y0, at[1]);
            x1 = std::max(x1, at[0]);
            y1 = std::max(y1, at[1]);
        }
    }
    const double margin = 6.0, thick = plateThickness(t);
    Sketch s;
    rectangle(s, x0 - margin, y0 - margin, x1 + margin, y1 + margin);
    // A bore at each gear that turns on a fixed axis (not on the carrier), for its shaft.
    for (const TrainJoint& j : t.joints) {
        if (j.slides || j.base != kFrame || j.moving < 0) continue;
        const Spec& g = t.gears[static_cast<std::size_t>(j.moving)].gear;
        if (g.bore > 0.0) s.circles.push_back({{j.point[0], j.point[1]}, g.bore / 2.0});
    }
    extrudeAt(doc, -1.0 - thick, std::move(s), thick, "Plate");
    Appearance look;
    look.material = "aluminium";
    doc.setAppearance(look);
    doc.setProperties({{"Description", "Frame"}});
    doc.markSaved();
    return doc;
}

Document carrierPart(const Train& t) {
    Document doc(DocumentType::Part, "Carrier");
    if (!t.carrier || t.gears.size() < 3) return doc;
    const Spec& planet = t.gears[2].gear;
    const double rp = geometry(planet).root / 2.0, thick = plateThickness(t), gap = 1.0;
    // A spider in front of the teeth, so the gears behind it stay in sight: a hub on the axis, an arm
    // and a boss to each planet's pin; the sun's shaft through the hub.
    const double z = t.width + gap, hub = std::max(0.35 * t.carrierOrbit, t.gears[0].gear.bore / 2.0 + 3.0);
    Sketch centre;
    centre.circles.push_back({{0.0, 0.0}, hub});
    if (t.gears[0].gear.bore > 0.0) centre.circles.push_back({{0.0, 0.0}, t.gears[0].gear.bore / 2.0 + 0.5});
    extrudeAt(doc, z, std::move(centre), thick, "Hub");
    const double armWidth = std::max(planet.bore + 2.0, 0.5 * rp);
    for (std::size_t i = 2; i < t.gears.size(); ++i) {
        const auto at = axisOf(t.gears[i]);
        const double a = std::atan2(at[1], at[0]), c = std::cos(a), sn = std::sin(a);
        const double r0 = 0.5 * hub, r1 = t.carrierOrbit, h = armWidth / 2.0;
        const auto pt = [&](double u, double v) { return Point2{u * c - v * sn, u * sn + v * c}; };
        Sketch arm;
        const Point2 p0 = pt(r0, -h), p1 = pt(r1, -h), p2 = pt(r1, h), p3 = pt(r0, h);
        arm.lines = {{p0, p1}, {p1, p2}, {p2, p3}, {p3, p0}};
        extrudeAt(doc, z, std::move(arm), thick, "Arm " + std::to_string(i - 1));
        Sketch boss;
        boss.circles.push_back({{at[0], at[1]}, std::max(0.55 * rp, armWidth / 2.0 + 1.0)});
        extrudeAt(doc, z, std::move(boss), thick, "Boss " + std::to_string(i - 1));
    }
    // A pin through each planet's bore, from the plate down to the back of the teeth.
    Sketch pins;
    for (std::size_t i = 2; i < t.gears.size(); ++i) {
        const auto at = axisOf(t.gears[i]);
        pins.circles.push_back({{at[0], at[1]}, t.gears[i].gear.bore / 2.0 - 0.1});
    }
    extrudeAt(doc, 0.0, std::move(pins), t.width + gap, "Pins");
    Appearance look;
    look.material = "steel";
    doc.setAppearance(look);
    doc.setProperties({{"Description", "Planet carrier"}});
    doc.markSaved();
    return doc;
}

// ---- The body round the teeth -----------------------------------------------------------------

namespace {

const char* const kShaftNames[] = {"bore", "keyway", "two-keyways", "d-flat", "double-d", "square", "hexagon",
                                   "spline-iso14", "spline-din5480"};
const char* const kHubNames[] = {"none", "front", "back", "both"};
const char* const kDirectionNames[] = {"forward", "reverse", "symmetric"};

// The usual DIN 5480 module for a reference diameter.
double splineModuleFor(double reference) {
    if (reference < 10.0) return 0.5;
    if (reference < 17.0) return 0.8;
    if (reference < 30.0) return 1.25;
    if (reference < 55.0) return 2.0;
    if (reference < 100.0) return 3.0;
    if (reference < 200.0) return 5.0;
    return 8.0;
}

// A spline's slot of width w from a circle of radius r out to radius R, centred on the angle 'at',
// its bottom an arc of R: the points from the side towards smaller angles, CCW.
void notch(Loop& loop, double r, double R, double w, double at) {
    const double u0 = std::sqrt(std::max(0.0, r * r - w * w / 4.0));
    const double u1 = std::sqrt(std::max(0.0, R * R - w * w / 4.0));
    const double c = std::cos(at), s = std::sin(at);
    const auto put = [&](double u, double v, LoopEdge e) {
        loop.points.push_back({u * c - v * s, u * s + v * c});
        loop.edges.push_back(e);
    };
    LoopEdge outer;
    outer.isArc = true;
    outer.center = {0, 0};
    put(u0, -w / 2.0, {});
    put(u1, -w / 2.0, outer);
    put(u1, w / 2.0, {});
    LoopEdge inner;
    inner.isArc = true;
    inner.center = {0, 0};
    put(u0, w / 2.0, inner);
}

// A keyway: a slot to the depth 'top' from the axis, its bottom flat.
void keyNotch(Loop& loop, double r, double top, double w, double at) {
    const double u0 = std::sqrt(std::max(0.0, r * r - w * w / 4.0));
    const double c = std::cos(at), s = std::sin(at);
    const auto put = [&](double u, double v, LoopEdge e) {
        loop.points.push_back({u * c - v * s, u * s + v * c});
        loop.edges.push_back(e);
    };
    LoopEdge inner;
    inner.isArc = true;
    inner.center = {0, 0};
    put(u0, -w / 2.0, {});
    put(top, -w / 2.0, {});
    put(top, w / 2.0, {});
    put(u0, w / 2.0, inner);
}

double hubDepthOf(const Spec& g) {
    if (g.shaft != Shaft::Keyway && g.shaft != Shaft::TwoKeyways) return 0.0;
    const auto key = keywayFor(g.bore);
    return key ? key->hubDepth : 0.0;
}

}  // namespace

const char* shaftName(Shaft shaft) { return kShaftNames[static_cast<int>(shaft)]; }
std::optional<Shaft> shaftFrom(const std::string& name) {
    for (int i = 0; i < 9; ++i) {
        if (name == kShaftNames[i]) return static_cast<Shaft>(i);
    }
    return std::nullopt;
}
const char* hubName(Hub hub) { return kHubNames[static_cast<int>(hub)]; }
std::optional<Hub> hubFrom(const std::string& name) {
    for (int i = 0; i < 4; ++i) {
        if (name == kHubNames[i]) return static_cast<Hub>(i);
    }
    return std::nullopt;
}
const char* directionName(Direction d) { return kDirectionNames[static_cast<int>(d)]; }
std::optional<Direction> directionFrom(const std::string& name) {
    for (int i = 0; i < 3; ++i) {
        if (name == kDirectionNames[i]) return static_cast<Direction>(i);
    }
    return std::nullopt;
}

std::optional<Keyway> keywayFor(double shaft) {
    // DIN 6885-1: shaft over .. up to, key b x h, depth t1 in the shaft, t2 in the hub.
    static const Keyway table[] = {
        {6, 8, 2, 2, 1.2, 1.0},       {8, 10, 3, 3, 1.8, 1.4},      {10, 12, 4, 4, 2.5, 1.8},
        {12, 17, 5, 5, 3.0, 2.3},     {17, 22, 6, 6, 3.5, 2.8},     {22, 30, 8, 7, 4.0, 3.3},
        {30, 38, 10, 8, 5.0, 3.3},    {38, 44, 12, 8, 5.0, 3.3},    {44, 50, 14, 9, 5.5, 3.8},
        {50, 58, 16, 10, 6.0, 4.3},   {58, 65, 18, 11, 7.0, 4.4},   {65, 75, 20, 12, 7.5, 4.9},
        {75, 85, 22, 14, 9.0, 5.4},   {85, 95, 25, 14, 9.0, 5.4},   {95, 110, 28, 16, 10.0, 6.4},
        {110, 130, 32, 18, 11.0, 7.4}, {130, 150, 36, 20, 12.0, 8.4}, {150, 170, 40, 22, 13.0, 9.4},
        {170, 200, 45, 25, 15.0, 10.4}, {200, 230, 50, 28, 17.0, 11.4},
    };
    for (const Keyway& k : table) {
        if (shaft > k.over && shaft <= k.upTo) return k;
    }
    return std::nullopt;
}

const std::vector<StraightSpline>& straightSplines(int series) {
    // ISO 14: N x d x D x B, light and medium series.
    static const std::vector<StraightSpline> light = {
        {6, 23, 26, 6},   {6, 26, 30, 6},   {6, 28, 32, 7},   {8, 32, 36, 6},    {8, 36, 40, 7},
        {8, 42, 46, 8},   {8, 46, 50, 9},   {8, 52, 58, 10},  {8, 56, 62, 10},   {8, 62, 68, 12},
        {10, 72, 78, 12}, {10, 82, 88, 12}, {10, 92, 98, 14}, {10, 102, 108, 16}, {10, 112, 120, 18},
    };
    static const std::vector<StraightSpline> medium = {
        {6, 11, 14, 3},    {6, 13, 16, 3.5},  {6, 16, 20, 4},    {6, 18, 22, 5},     {6, 21, 25, 5},
        {6, 23, 28, 6},    {6, 26, 32, 6},    {6, 28, 34, 7},    {8, 32, 38, 6},     {8, 36, 42, 7},
        {8, 42, 48, 8},    {8, 46, 54, 9},    {8, 52, 60, 10},   {8, 56, 65, 10},    {8, 62, 72, 12},
        {10, 72, 82, 12},  {10, 82, 92, 12},  {10, 92, 102, 14}, {10, 102, 112, 16}, {10, 112, 125, 18},
    };
    return series == 1 ? medium : light;
}

std::optional<StraightSpline> straightSplineFor(double minor, int series) {
    for (const StraightSpline& s : straightSplines(series)) {
        if (std::fabs(s.minor - minor) < 1e-6) return s;
    }
    return std::nullopt;
}

InvoluteSpline involuteSplineFor(double reference, double module) {
    InvoluteSpline s;
    s.reference = reference;
    s.module = module > 0.0 ? module : splineModuleFor(reference);
    // dB = m z + 2 x m + 1.1 m, with x kept within -0.05 .. 0.45 as the standard's sizes are.
    const double raw = (reference - 1.1 * s.module) / s.module;
    s.teeth = static_cast<int>(std::floor(raw + 1e-9));
    s.shift = (raw - s.teeth) / 2.0;
    if (s.shift > 0.45 + 1e-9) {
        ++s.teeth;
        s.shift -= 0.5;
    }
    return s;
}

Spec splineHub(const InvoluteSpline& s) {
    Spec hub;
    hub.kind = Kind::Internal;
    hub.module = s.module;
    hub.teeth = s.teeth;
    hub.pressureAngle = 30.0;
    hub.shift = -s.shift;  // the hub's shift has the shaft's sign in DIN 5480, the other here
    hub.addendum = 0.45;   // the hub's tip on dB - 2 m
    hub.dedendum = 0.77;   // its root on dB + 0.44 m
    hub.rootRadius = 0.16;
    hub.width = 1.0;
    return hub;
}

std::optional<Screw> screwFor(double size) {
    static const Screw table[] = {
        {3, 2.5, 3.4, 6.5, 3.4},   {4, 3.3, 4.5, 8.0, 4.4},    {5, 4.2, 5.5, 10.0, 5.4},
        {6, 5.0, 6.6, 11.0, 6.4},  {8, 6.8, 9.0, 15.0, 8.6},   {10, 8.5, 11.0, 18.0, 10.6},
        {12, 10.2, 13.5, 20.0, 12.6}, {16, 14.0, 17.5, 26.0, 16.6},
    };
    for (const Screw& s : table) {
        if (std::fabs(s.size - size) < 1e-6) return s;
    }
    return std::nullopt;
}

Loop shaftLoop(const Spec& g) {
    Loop loop;
    if ((g.kind != Kind::External && g.kind != Kind::Bevel) || g.bore <= 0.0) return loop;
    const double r = g.bore / 2.0;
    const double up = kPi / 2.0;
    LoopEdge arc;
    arc.isArc = true;
    arc.center = {0, 0};
    switch (g.shaft) {
        case Shaft::Bore:
            return circle(r);
        case Shaft::Keyway:
        case Shaft::TwoKeyways: {
            const auto key = keywayFor(g.bore);
            if (!key) return circle(r);
            keyNotch(loop, r, r + key->hubDepth, key->width, up);
            if (g.shaft == Shaft::TwoKeyways) keyNotch(loop, r, r + key->hubDepth, key->width, up + kPi);
            return loop;
        }
        case Shaft::DFlat:
        case Shaft::DoubleD: {
            const bool two = g.shaft == Shaft::DoubleD;
            const double f = g.flat > 0.0 ? g.flat : (two ? 0.8 : 0.9) * g.bore;
            const double y = two ? f / 2.0 : f - r;  // the flat's height above the axis
            if (!(y > -r && y < r)) return circle(r);
            const double x = std::sqrt(r * r - y * y);
            loop.points = {{x, y}, {-x, y}};
            loop.edges = {LoopEdge{}, arc};
            if (two) {
                loop.points = {{x, y}, {-x, y}, {-x, -y}, {x, -y}};
                loop.edges = {LoopEdge{}, arc, LoopEdge{}, arc};
            }
            return loop;
        }
        case Shaft::Square:
            loop.points = {{r, -r}, {r, r}, {-r, r}, {-r, -r}};
            loop.edges.assign(4, LoopEdge{});
            return loop;
        case Shaft::Hexagon: {
            const double v = g.bore / std::sqrt(3.0);  // corner radius from across flats
            for (int i = 0; i < 6; ++i) {
                loop.points.push_back({v * std::cos(kPi / 3.0 * i), v * std::sin(kPi / 3.0 * i)});
                loop.edges.push_back({});
            }
            return loop;
        }
        case Shaft::SplineIso14: {
            const auto spline = straightSplineFor(g.bore, g.splineSeries);
            if (!spline) return {};
            for (int j = 0; j < spline->splines; ++j) {
                notch(loop, spline->minor / 2.0, spline->major / 2.0, spline->width, up + 2.0 * kPi * j / spline->splines);
            }
            return loop;
        }
        case Shaft::SplineDin5480: {
            const InvoluteSpline spline = involuteSplineFor(g.bore, g.splineModule);
            if (spline.teeth < 6) return {};
            return externalLoop(virtualOf(splineHub(spline)), 12);
        }
    }
    return loop;
}

Body body(const Spec& g) {
    Body b;
    const double w = g.width;
    b.from = g.direction == Direction::Reverse ? -w : g.direction == Direction::Symmetric ? -w / 2.0 : 0.0;
    b.to = b.from + w;
    const auto fail = [&](const std::string& why) { b.problems.push_back(why); };
    char text[160];
    if (g.kind == Kind::Rack) {
        if (g.rackHoles > 0) {
            const double m = g.rackScrew > 0.0 ? g.rackScrew : g.module <= 1.0 ? 4 : g.module <= 1.5 ? 5 : g.module <= 2.0 ? 6 : g.module <= 3.0 ? 8 : g.module <= 4.0 ? 10 : 12;
            const auto screw = screwFor(m);
            if (!screw) fail("no such screw for the rack's holes (M3 to M16)");
            else if (rackHeight(g) < screw->counterbore + 2.0) fail("the rack is too low under its teeth for its screws' heads");
            else if (g.teeth * kPi * g.module / std::cos(rad(g.helixAngle)) < g.rackHoles * (screw->counterbore + 4.0)) fail("too many holes for the rack's length");
            else if (g.width < screw->counterboreDepth + 3.0) fail("the rack is too narrow for its screws' counterbores");
        }
        return b;
    }
    if (g.kind == Kind::WormWheel) return body(wormWheelAsHelical(g));
    if (g.kind != Kind::External && g.kind != Kind::Bevel) return b;
    const Geometry geo = geometry(g);
    const double mn = g.module;
    double rf = geo.root / 2.0;
    if (g.kind == Kind::Bevel) {
        // The hole goes through the front face, which ends at the toe's root.
        const BevelGeometry bv = bevel(g);
        const double d = rad(bv.pitchAngle), toe = bv.innerConeDistance / bv.coneDistance;
        rf = bv.innerConeDistance * std::sin(d) - bv.dedendum * toe * std::cos(d);
        b.from = bv.front;
        b.to = bv.back;
    }
    // The hole.
    double holeOuter = 0.0;  // how far it reaches from the axis
    if (g.bore > 0.0) {
        switch (g.shaft) {
            case Shaft::Bore:
                std::snprintf(text, sizeof text, "Ø%s H7", number(g.bore).c_str());
                b.shaft = text;
                holeOuter = g.bore / 2.0;
                break;
            case Shaft::Keyway:
            case Shaft::TwoKeyways: {
                const auto key = keywayFor(g.bore);
                if (!key) {
                    fail("DIN 6885 keyways are for shafts of 6 to 230 mm");
                    break;
                }
                b.keyWidth = key->width;
                b.keyHeight = key->height;
                b.hubDepth = key->hubDepth;
                std::snprintf(text, sizeof text, "Ø%s H7, %skeyway DIN 6885 %s x %s (hub %s JS9, d + t2 = %s)", number(g.bore).c_str(),
                              g.shaft == Shaft::TwoKeyways ? "2 x " : "", number(key->width).c_str(), number(key->height).c_str(),
                              number(key->width).c_str(), number(g.bore + key->hubDepth).c_str());
                b.shaft = text;
                holeOuter = std::hypot(g.bore / 2.0 + key->hubDepth, key->width / 2.0);
                break;
            }
            case Shaft::DFlat:
            case Shaft::DoubleD: {
                b.flat = g.flat > 0.0 ? g.flat : (g.shaft == Shaft::DoubleD ? 0.8 : 0.9) * g.bore;
                if (b.flat >= g.bore || b.flat <= (g.shaft == Shaft::DoubleD ? 0.0 : 0.5 * g.bore)) fail("the flat must lie inside the bore");
                std::snprintf(text, sizeof text, "Ø%s, %s %s", number(g.bore).c_str(), g.shaft == Shaft::DoubleD ? "two flats" : "flat",
                              number(b.flat).c_str());
                b.shaft = text;
                holeOuter = g.bore / 2.0;
                break;
            }
            case Shaft::Square:
                std::snprintf(text, sizeof text, "square %s", number(g.bore).c_str());
                b.shaft = text;
                holeOuter = g.bore / std::sqrt(2.0);
                break;
            case Shaft::Hexagon:
                std::snprintf(text, sizeof text, "hexagon %s", number(g.bore).c_str());
                b.shaft = text;
                holeOuter = g.bore / std::sqrt(3.0);
                break;
            case Shaft::SplineIso14: {
                const auto s = straightSplineFor(g.bore, g.splineSeries);
                if (!s) {
                    fail("no ISO 14 spline of that minor diameter in this series");
                    break;
                }
                std::snprintf(text, sizeof text, "ISO 14 - %d x %s x %s (%s series)", s->splines, number(s->minor).c_str(),
                              number(s->major).c_str(), g.splineSeries == 1 ? "medium" : "light");
                b.shaft = text;
                holeOuter = s->major / 2.0;
                break;
            }
            case Shaft::SplineDin5480: {
                const InvoluteSpline s = involuteSplineFor(g.bore, g.splineModule);
                if (s.teeth < 6) {
                    fail("the DIN 5480 spline has too few teeth: a smaller module");
                    break;
                }
                std::snprintf(text, sizeof text, "DIN 5480 - N%s x %s x %d x 9H", number(s.reference).c_str(), number(s.module).c_str(), s.teeth);
                b.shaft = text;
                holeOuter = (s.reference + 0.44 * s.module) / 2.0;
                break;
            }
        }
        if (holeOuter > 0.0 && holeOuter >= rf - 1.5 * mn) fail("the hole leaves no rim under the teeth");
    }
    // The hubs.
    if (g.hub != Hub::None) {
        double d = g.hubDiameter;
        if (d <= 0.0) {
            d = g.bore > 0.0 ? std::max(1.8 * g.bore, 2.0 * holeOuter + 6.0) : 0.5 * geo.root;
            d = std::min(d, geo.root - 2.0 * mn);
        }
        const double l = g.hubLength > 0.0 ? g.hubLength : std::max(g.bore, w / 2.0);
        if (g.kind == Kind::Bevel) {
            // One hub, on the back face (+Z), no wider than that face.
            const BevelGeometry bv = bevel(g);
            const double d0 = rad(bv.pitchAngle);
            const double backFace = 2.0 * (bv.coneDistance * std::sin(d0) - (bv.dedendum + mn) * std::cos(d0));
            if (g.hubDiameter <= 0.0) d = std::min(d, backFace - 2.0 * mn);
            if (d > backFace + 1e-9) fail("the hub is wider than the back face");
            b.frontHub = l;
        } else {
            if (g.hub == Hub::Front || g.hub == Hub::Both) b.frontHub = l;
            if (g.hub == Hub::Back || g.hub == Hub::Both) b.backHub = l;
        }
        b.hubDiameter = d;
        if (d <= 2.0 * holeOuter + 1.0) fail("the hub is no wider than the hole");
        if (d > geo.tip) fail("the hub is wider than the teeth");
    }
    // The web.
    if (g.web && g.kind == Kind::Bevel) fail("a bevel gear has no web");
    if (g.kind == Kind::Bevel && g.toothChamfer > 0.0) fail("a bevel gear's teeth are not chamfered");
    else if (g.web) {
        const double rim = g.rimThickness > 0.0 ? g.rimThickness : 3.0 * mn;
        b.webOuter = geo.root - 2.0 * rim;
        b.webInner = b.hubDiameter > 0.0 ? b.hubDiameter : std::max(2.0 * holeOuter + 2.0 * std::max(3.0, 2.0 * mn), 0.3 * geo.root);
        b.webThickness = g.webThickness > 0.0 ? g.webThickness : std::max(w / 3.0, 2.0 * mn);
        if (b.webOuter - b.webInner < 4.0 * mn) fail("no room for a web between the hub and the rim");
        else if (b.webThickness >= w) fail("the web is as thick as the gear");
        if (g.webHoles > 0 && b.problems.empty()) {
            b.webHoles = g.webHoles;
            b.webHoleCircle = (b.webOuter + b.webInner) / 2.0;
            const double radial = (b.webOuter - b.webInner) / 2.0;
            const double between = g.webHoles > 1 ? b.webHoleCircle * std::sin(kPi / g.webHoles) : radial;
            const double fits = std::min(0.75 * radial, 1.5 * between);
            b.webHoleDiameter = g.webHoleDiameter > 0.0 ? g.webHoleDiameter : std::floor(fits);
            if (b.webHoleDiameter > std::min(radial - 1.0, 2.0 * between - 2.0) || b.webHoleDiameter <= 0.0) {
                fail("the web's holes do not fit between the hub and the rim");
            }
        }
    }
    // The set screw.
    if (g.setScrew > 0.0) {
        const auto screw = screwFor(g.setScrew);
        if (!screw) fail("no such set screw (M3 to M16)");
        else {
            b.tapDrill = screw->tapDrill;
            if (b.frontHub > 0.0) b.setScrewAt = b.to + b.frontHub / 2.0;
            else if (b.backHub > 0.0) b.setScrewAt = b.from - b.backHub / 2.0;
            else b.setScrewAt = (b.from + b.to) / 2.0;
            const double length = b.frontHub > 0.0 ? b.frontHub : b.backHub;
            if (g.bore <= 0.0) fail("a set screw needs a bore");
            else if (length > 0.0 && length < screw->tapDrill + 2.0) fail("the hub is too short for the set screw");
        }
    }
    if (g.toothChamfer < 0.0 || g.toothChamfer >= (geo.tip - geo.root) / 2.0) fail("the tooth chamfer is larger than the tooth");
    if (g.boreChamfer < 0.0 || (g.bore > 0.0 && g.boreChamfer >= rf - holeOuter - mn)) fail("the bore chamfer is too large");
    if (g.hubChamfer < 0.0 || (b.hubDiameter > 0.0 && g.hubChamfer >= (b.hubDiameter / 2.0 - holeOuter) / 2.0)) {
        fail("the hub chamfer is too large");
    }
    return b;
}

Profile toothSector(const Spec& g, double inner, int perFlank) {
    Profile p;
    if (g.kind != Kind::External || !problem(g).empty()) return p;
    p.outer = toothSectorLoop(g, inner, std::clamp(perFlank, 4, 400));
    return p;
}

std::map<std::string, double> paramsOf(const Spec& g) {
    return {{"kind", static_cast<double>(static_cast<int>(g.kind))},
            {"module", g.module},
            {"teeth", static_cast<double>(g.teeth)},
            {"pressureAngle", g.pressureAngle},
            {"helixAngle", g.helixAngle},
            {"shift", g.shift},
            {"width", g.width},
            {"addendum", g.addendum},
            {"dedendum", g.dedendum},
            {"rootRadius", g.rootRadius},
            {"thinning", g.thinning},
            {"bore", g.bore},
            {"rim", g.rim},
            {"direction", static_cast<double>(static_cast<int>(g.direction))},
            {"hub", static_cast<double>(static_cast<int>(g.hub))},
            {"hubDiameter", g.hubDiameter},
            {"hubLength", g.hubLength},
            {"shaft", static_cast<double>(static_cast<int>(g.shaft))},
            {"flat", g.flat},
            {"splineSeries", static_cast<double>(g.splineSeries)},
            {"splineModule", g.splineModule},
            {"setScrew", g.setScrew},
            {"setScrewAngle", g.setScrewAngle},
            {"toothChamfer", g.toothChamfer},
            {"boreChamfer", g.boreChamfer},
            {"hubChamfer", g.hubChamfer},
            {"web", g.web ? 1.0 : 0.0},
            {"webThickness", g.webThickness},
            {"rimThickness", g.rimThickness},
            {"webHoles", static_cast<double>(g.webHoles)},
            {"webHoleDiameter", g.webHoleDiameter},
            {"rackHoles", static_cast<double>(g.rackHoles)},
            {"rackScrew", g.rackScrew},
            {"mateTeeth", static_cast<double>(g.mateTeeth)},
            {"shaftAngle", g.shaftAngle},
            {"diameterQuotient", g.diameterQuotient}};
}

Spec specOf(const std::map<std::string, double>& p) {
    Spec g;
    const auto get = [&](const char* key, double fallback) {
        const auto it = p.find(key);
        return it == p.end() ? fallback : it->second;
    };
    const int kind = static_cast<int>(std::lround(get("kind", 0.0)));
    g.kind = kind == 1 ? Kind::Internal : kind == 2 ? Kind::Rack : kind == 3 ? Kind::Bevel : kind == 4 ? Kind::Worm : kind == 5 ? Kind::WormWheel : Kind::External;
    g.diameterQuotient = get("diameterQuotient", 10.0);
    g.mateTeeth = std::max(0, static_cast<int>(std::lround(get("mateTeeth", 0.0))));
    g.shaftAngle = get("shaftAngle", 90.0);
    g.module = get("module", g.module);
    g.teeth = static_cast<int>(std::lround(get("teeth", g.teeth)));
    g.pressureAngle = get("pressureAngle", g.pressureAngle);
    g.helixAngle = get("helixAngle", g.helixAngle);
    g.shift = get("shift", g.shift);
    g.width = get("width", g.width);
    g.addendum = get("addendum", g.addendum);
    g.dedendum = get("dedendum", g.dedendum);
    g.rootRadius = get("rootRadius", g.rootRadius);
    g.thinning = get("thinning", g.thinning);
    g.bore = get("bore", g.bore);
    g.rim = get("rim", g.rim);
    const auto pick = [&](const char* key, int count) { return std::clamp(static_cast<int>(std::lround(get(key, 0.0))), 0, count - 1); };
    g.direction = static_cast<Direction>(pick("direction", 3));
    g.hub = static_cast<Hub>(pick("hub", 4));
    g.hubDiameter = get("hubDiameter", 0.0);
    g.hubLength = get("hubLength", 0.0);
    g.shaft = static_cast<Shaft>(pick("shaft", 9));
    g.flat = get("flat", 0.0);
    g.splineSeries = pick("splineSeries", 2);
    g.splineModule = get("splineModule", 0.0);
    g.setScrew = get("setScrew", 0.0);
    g.setScrewAngle = get("setScrewAngle", 0.0);
    g.toothChamfer = get("toothChamfer", 0.0);
    g.boreChamfer = get("boreChamfer", 0.0);
    g.hubChamfer = get("hubChamfer", 0.0);
    g.web = get("web", 0.0) > 0.5;
    g.webThickness = get("webThickness", 0.0);
    g.rimThickness = get("rimThickness", 0.0);
    g.webHoles = std::max(0, static_cast<int>(std::lround(get("webHoles", 0.0))));
    g.webHoleDiameter = get("webHoleDiameter", 0.0);
    g.rackHoles = std::max(0, static_cast<int>(std::lround(get("rackHoles", 0.0))));
    g.rackScrew = get("rackScrew", 0.0);
    return g;
}

}  // namespace ctrl3d::core::gear
