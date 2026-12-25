#include "ctrl3d/core/SteelFloor.h"

#include <algorithm>
#include <cmath>

namespace ctrl3d::core {

namespace {
constexpr double kPi = 3.14159265358979323846;
double strengthOf(const std::string& concrete) {
    for (const auto& [name, fck] : concreteClasses())
        if (name == concrete) return fck;
    return 0.0;
}
double tensileOf(double fck) { return 0.3 * std::pow(fck, 2.0 / 3.0); }   // fctm, to C50/60
constexpr double kFyd = 500.0 / 1.15;
// How long a bar has to be held at this stress, 8.4: poor bond in the upper part of what is cast.
double held(double d, double stress, double fck, double shape) {
    const double fbd = 2.25 * 0.7 * (d > 32.0 ? (132.0 - d) / 100.0 : 1.0) * 0.7 * tensileOf(fck) / 1.5;
    const double most = d / 4.0 * kFyd / fbd;
    return std::max({shape * d / 4.0 * stress / fbd, 0.3 * most, 10.0 * d, 100.0});
}
std::string digits(double v) { return std::to_string(static_cast<long>(std::lround(v))); }
}  // namespace

const std::vector<std::pair<int, double>>& halfRoundGutters() {
    static const std::vector<std::pair<int, double>> all = {{250, 105.0}, {280, 127.0}, {333, 153.0}, {400, 192.0}, {500, 250.0}};
    return all;
}

std::optional<RoofDrainCheck> designRoofDrain(const RoofDrain& r) {
    if (r.width <= 0.0 || r.rain <= 0.0 || r.to <= r.from || r.frames.empty() || r.pipes < 0) return std::nullopt;
    const int most = static_cast<int>(r.frames.size());
    const auto tried = [&](int n, int largestGutter, int largestPipe) -> std::optional<RoofDrainCheck> {
        RoofDrainCheck c;
        const double length = r.to - r.from;
        for (int i = 0; i < n; ++i) {
            // In the middle of its share of the gutter, at the nearest frame that is free.
            const double ideal = r.from + length * (i + 0.5) / n;
            int best = -1;
            for (int k = c.at.empty() ? 0 : c.at.back() + 1; k <= most - (n - i); ++k)
                if (best < 0 || std::fabs(r.frames[static_cast<std::size_t>(k)] - ideal) < std::fabs(r.frames[static_cast<std::size_t>(best)] - ideal) - 1e-6) best = k;
            if (best < 0) return std::nullopt;
            c.at.push_back(best);
        }
        double share = 0.0;
        for (std::size_t i = 0; i < c.at.size(); ++i) {
            const double x = r.frames[static_cast<std::size_t>(c.at[i])];
            const double a = i == 0 ? x - r.from : (x - r.frames[static_cast<std::size_t>(c.at[i - 1])]) / 2.0;
            const double b = i + 1 == c.at.size() ? r.to - x : (r.frames[static_cast<std::size_t>(c.at[i + 1])] - x) / 2.0;
            c.run = std::max({c.run, a, b});
            share = std::max(share, a + b);
        }
        c.gutterFlow = r.rain * r.width * c.run;
        c.pipeFlow = r.rain * r.width * share;
        bool found = false;
        for (const auto& [sheet, across] : halfRoundGutters()) {
            if (sheet > largestGutter) break;
            const double area = kPi * across * across / 8.0, slim = c.run * 1000.0 / (across / 2.0);
            // Nominally level: 1 up to 50 times its depth, 0.8 at 200, 0.6 at 500 times.
            const double factor = slim <= 50.0 ? 1.0 : slim <= 200.0 ? 1.0 - 0.2 * (slim - 50.0) / 150.0 : slim <= 500.0 ? 0.8 - 0.2 * (slim - 200.0) / 300.0 : 0.0;
            c.gutter = sheet, c.across = across, c.lengthFactor = factor;
            c.gutterRd = 0.9 * factor * 2.78e-5 * std::pow(area, 1.25);
            if ((found = c.gutterRd >= c.gutterFlow)) break;
        }
        if (!found) return std::nullopt;
        found = false;
        for (const int pipe : {80, 100, 120, 150}) {
            if (pipe > largestPipe) break;
            c.pipe = pipe;
            // Wyly and Eaton, a third full.
            c.pipeRd = 2.5e-4 * std::pow(0.25, -0.167) * std::pow(pipe, 2.667) * std::pow(0.33, 1.667);
            c.funnel = std::ceil(pipe * std::sqrt(2.0) / 5.0) * 5.0;
            if ((found = c.pipeRd >= c.pipeFlow && c.funnel < c.across)) break;
        }
        if (!found) return std::nullopt;
        c.worst = std::max(c.gutterFlow / c.gutterRd, c.pipeFlow / c.pipeRd);
        return c;
    };
    if (r.pipes > 0) return tried(std::min(r.pipes, most), 500, 150);
    for (const auto& [gutter, pipe] : std::vector<std::pair<int, int>>{{400, 120}, {500, 150}})
        for (int n = 1; n <= most; ++n)
            if (const auto c = tried(n, gutter, pipe)) return c;
    return std::nullopt;
}

std::optional<ValleyDrainCheck> designValleyDrain(const ValleyDrain& v) {
    if (v.width <= 0.0 || v.rain <= 0.0 || v.frames.size() < 2 || v.wide < 100.0 || v.deep < 50.0) return std::nullopt;
    const double freeboard = v.deep < 85.0 ? 25.0 : v.deep <= 250.0 ? 0.3 * v.deep : 75.0, water = v.deep - freeboard;
    const double rain = 1.5 * v.rain;                    // Table 2: what runs over runs into the hall
    const double length = v.frames.back() - v.frames.front();
    const int most = static_cast<int>(v.frames.size());
    for (int n = 1; n <= most; ++n) {
        ValleyDrainCheck c;
        for (int i = 0; i < n; ++i) {
            const double ideal = v.frames.front() + length * (i + 0.5) / n;
            int best = -1;
            for (int k = c.at.empty() ? 0 : c.at.back() + 1; k <= most - (n - i); ++k)
                if (best < 0 || std::fabs(v.frames[static_cast<std::size_t>(k)] - ideal) < std::fabs(v.frames[static_cast<std::size_t>(best)] - ideal) - 1e-6) best = k;
            c.at.push_back(best);
        }
        double share = 0.0;
        for (std::size_t i = 0; i < c.at.size(); ++i) {
            const double x = v.frames[static_cast<std::size_t>(c.at[i])];
            const double a = i == 0 ? x - v.frames.front() : (x - v.frames[static_cast<std::size_t>(c.at[i - 1])]) / 2.0, b = i + 1 == c.at.size() ? v.frames.back() - x : (v.frames[static_cast<std::size_t>(c.at[i + 1])] - x) / 2.0;
            c.run = std::max({c.run, a, b}), share = std::max(share, a + b);
        }
        c.gutterFlow = rain * v.width * c.run, c.pipeFlow = rain * v.width * share;
        const double slim = c.run * 1000.0 / water, factor = slim <= 50.0 ? 1.0 : slim <= 200.0 ? 1.0 - 0.2 * (slim - 50.0) / 150.0 : slim <= 500.0 ? 0.8 - 0.2 * (slim - 200.0) / 300.0 : 0.0;
        c.gutterRd = 0.9 * factor * 3.48e-5 * std::pow(v.wide * water, 1.25);
        if (c.gutterRd < c.gutterFlow) continue;
        for (const int pipe : {100, 120, 150}) {
            c.pipe = pipe;
            c.pipeRd = 2.5e-4 * std::pow(0.25, -0.167) * std::pow(pipe, 2.667) * std::pow(0.33, 1.667);
            if (c.pipeRd >= c.pipeFlow) break;
        }
        if (c.pipeRd < c.pipeFlow) continue;
        c.worst = std::max(c.gutterFlow / c.gutterRd, c.pipeFlow / c.pipeRd);
        return c;
    }
    return std::nullopt;
}

double FloorSlab::wheelLoad() const {
    static const double axles[] = {0.0, 26.0, 40.0, 63.0, 90.0, 140.0, 170.0};
    return 1.5 * 1.4 * axles[std::clamp(truck, 0, 6)] / 2.0;       // pneumatic tyres
}

std::optional<FloorCheck> checkFloor(const FloorSlab& f, double span, double spacing, int bays) {
    const double fck = strengthOf(f.concrete), h = f.thickness;
    if (fck <= 0.0 || h < 100.0 || h > 600.0 || f.ground <= 0.0 || f.truck < 0 || f.truck > 6 || span <= 0.0 || spacing <= 0.0 || bays < 1) return std::nullopt;
    FloorCheck c;
    const auto decides = [&](double use, const char* what) { if (use > c.worst) c.worst = use, c.decides = what; };
    // Uncracked in bending, EN 1992-1-1 3.1.6 and 3.1.8.
    c.fctd = std::max(1.6 - h / 1000.0, 1.0) * 0.7 * tensileOf(fck) / 1.5;
    if (f.truck > 0) {
        c.wheel = f.wheelLoad();
        const double E = 22000.0 * std::pow((fck + 8.0) / 10.0, 0.3), k = f.ground / 1000.0;
        c.stiffness = std::pow(E * h * h * h / (12.0 * (1.0 - 0.04) * k), 0.25);
        const double a = std::sqrt(200.0 * 200.0 / kPi);       // a wheel's print
        const double b = a < 1.724 * h ? std::sqrt(1.6 * a * a + h * h) - 0.675 * h : a;
        // Westergaard; at a sawn joint with its mesh going through a tenth less.
        c.inside = 0.316 * c.wheel * 1000.0 / (h * h) * (4.0 * std::log10(c.stiffness / b) + 1.069);
        c.edge = 0.9 * 0.572 * c.wheel * 1000.0 / (h * h) * (4.0 * std::log10(c.stiffness / b) + 0.359);
        decides(std::max(c.inside, c.edge) / c.fctd, "the floor under a wheel");
    }
    const double field = std::min(6000.0, 30.0 * h);
    c.across = std::max(1, static_cast<int>(std::ceil(span / field - 1e-6)));
    c.along = bays * std::max(1, static_cast<int>(std::ceil(spacing / field - 1e-6)));
    c.jointDepth = std::ceil(h / 3.0 / 5.0) * 5.0;
    // The ground's hold on a field that shrinks, and no less than keeps its cracks fine.
    const double half = std::max(span / c.across, spacing * bays / c.along) / 2000.0;
    c.steel = std::max(1.5 * 25.0 * h / 1000.0 * half * 1000.0 / (0.67 * 500.0), 0.0015 * h * 1000.0);
    for (const int bar : {6, 8, 10, 12, 14, 16}) {
        c.bar = bar;
        c.given = kPi * bar * bar / 4.0 * 1000.0 / c.pitch;
        if (c.given >= c.steel) break;
    }
    decides(c.steel / c.given, "the floor's mesh");
    return c;
}

std::optional<FloorTie> designTie(double force, double length, double room, const std::string& concrete) {
    const double fck = strengthOf(concrete);
    if (fck <= 0.0 || length <= 0.0 || room <= 0.0) return std::nullopt;
    for (const auto& [bars, d] : std::vector<std::pair<int, int>>{{2, 12}, {2, 16}, {2, 20}, {2, 25}, {4, 20}, {4, 25}}) {
        FloorTie t;
        t.force = std::fabs(force), t.bars = bars, t.d = d, t.room = room;
        const double area = bars * kPi * d * d / 4.0;
        t.stress = t.force * 1000.0 / area;
        t.anchorage = held(d, t.stress, fck, 0.7);              // hooked, Table 8.2
        t.lap = std::ceil(std::max({1.5 * held(d, t.stress, fck, 1.0), 15.0 * d, 200.0}) / 50.0) * 50.0;
        t.stretch = t.stress / 1.5 / 200000.0 * length;
        t.use = std::max(t.stress / kFyd, t.anchorage / room);
        if (t.use <= 1.0) return t;
    }
    return std::nullopt;
}

std::optional<FloorLoop> designLoop(double force, const std::string& concrete) {
    const double fck = strengthOf(concrete);
    if (fck <= 0.0) return std::nullopt;
    for (const int d : {12, 16, 20, 25}) {
        FloorLoop l;
        l.d = d;
        l.stress = std::fabs(force) * 1000.0 / (2.0 * kPi * d * d / 4.0);
        l.use = l.stress / kFyd;
        // Into the slab and past its mesh there: a lap.
        l.leg = std::max(1000.0, std::ceil(1.5 * held(d, l.stress, fck, 1.0) / 100.0) * 100.0);
        if (l.use <= 1.0) return l;
    }
    return std::nullopt;
}

std::optional<FloorHold> checkHold(const FloorSlab& f, const FloorCheck& c, double force, int feet, double posts, double side, double high, double span, double length) {
    const double fck = strengthOf(f.concrete);
    if (fck <= 0.0 || side <= 0.0 || high <= 0.0 || span <= 0.0 || length <= 0.0 || feet < 0) return std::nullopt;
    FloorHold h;
    h.force = std::fabs(force);
    h.bearing = h.force * 1000.0 / (side * high), h.bearingRd = 0.85 * fck / 1.5;
    // Half the hall's width goes along with each wall.
    h.mesh = h.force / (span / 2000.0), h.meshRd = c.given * kFyd / 1000.0;
    h.all = h.force * feet + std::fabs(posts);
    h.rubs = 0.9 * 0.3 * 24.0 * f.thickness / 1000.0 * span * length / 1e6;     // on its foil
    h.use = std::max({h.bearing / h.bearingRd, h.mesh / h.meshRd, h.all / h.rubs});
    return h;
}

std::optional<EdgeCheck> checkEdge(const EdgeStrip& s, const FloorSlab& f, double height, double longest, double gate, double soil) {
    const double fck = strengthOf(f.concrete);
    if (fck <= 0.0 || s.width < 200.0 || s.width > 1000.0 || height < 200.0 || longest <= 0.0 || soil <= 0.0 || f.ground <= 0.0) return std::nullopt;
    EdgeCheck c;
    c.height = height, c.longest = longest;
    // Its own weight lies on the ground, with a metre of the slab.
    c.pressure = 1.35 * 25.0 * (height / 1000.0 + f.thickness / 1000.0 * 1000.0 / s.width);
    if (gate > 0.0) c.wheel = f.wheelLoad();
    const double E = 22000.0 * std::pow((fck + 8.0) / 10.0, 0.3), k = f.ground / 1000.0 * s.width, I = s.width * std::pow(height, 3.0) / 12.0;
    const double lambda = std::pow(k / (4.0 * E * I), 0.25);
    // A wheel on it: a beam on the ground, but no more than from one block to the other without it.
    c.moment = std::min(c.wheel / (4.0 * lambda) / 1000.0, c.wheel * longest / 4000.0);
    c.shear = c.wheel;
    const double d = height - 50.0 - 8.0 - 10.0, fctm = tensileOf(fck);
    c.steel = std::max(c.moment * 1e6 / (0.9 * d * kFyd), std::max(0.26 * fctm / 500.0, 0.0013) * s.width * d);
    bool found = false;
    for (const auto& [n, bar] : std::vector<std::pair<int, int>>{{2, 12}, {2, 14}, {2, 16}, {3, 16}, {2, 20}, {3, 20}, {3, 25}, {4, 25}}) {
        if (n * bar + (n - 1) * std::max(bar, 25) > s.width - 2.0 * (50.0 + 10.0)) continue;
        c.bars = n, c.d = bar, c.given = n * kPi * bar * bar / 4.0;
        if ((found = c.given >= c.steel)) break;
    }
    c.momentRd = c.given * kFyd * 0.9 * d / 1e6;
    // 6.2.2 without its hoops, 6.2.3 with them at 45°; 9.2.2 for the least of them.
    const double size = std::min(1.0 + std::sqrt(200.0 / d), 2.0), rho = std::min(c.given / (s.width * d), 0.02);
    const double plain = std::max(0.12 * size * std::cbrt(100.0 * rho * fck), 0.035 * std::pow(size, 1.5) * std::sqrt(fck)) * s.width * d / 1000.0;
    for (const auto& [link, pitch] : std::vector<std::pair<int, int>>{{8, 300}, {8, 250}, {8, 200}, {8, 150}, {8, 100}, {10, 100}}) {
        c.link = link, c.pitch = pitch;
        const double area = 2.0 * kPi * c.link * c.link / 4.0 / pitch;
        c.shearRd = plain >= c.shear ? plain : area * 0.9 * d * kFyd / 1000.0;
        if (area >= 0.08 * std::sqrt(fck) / 500.0 * s.width && pitch <= 0.75 * d && c.shearRd >= c.shear) break;
    }
    c.sides = std::max(0, static_cast<int>(std::ceil(height / 350.0)) - 1);
    c.anchorage = std::ceil(held(c.d, kFyd * std::min(c.steel / c.given, 1.0), fck, 1.0) / 50.0) * 50.0;
    c.use = std::max({c.steel / c.given, c.shear / c.shearRd, c.pressure / soil, found ? 0.0 : 1.01});
    return c;
}

double bendRadius(int d) { return (d <= 16 ? 2.5 : 4.0) * d; }

double Rebar::cut() const {
    // Each right bend is a quarter of its circle for the two sides it takes away.
    const double r = bendRadius(d), bend = 2.0 * r - kPi * r / 2.0;
    switch (shape) {
        case BarShape::Straight: return a;
        case BarShape::Hooked: return a + b - d - bend;
        case BarShape::U: return a + 2.0 * b - 2.0 * d - 2.0 * bend;
        case BarShape::Hoop: return 2.0 * (a + b) - 4.0 * d - 4.0 * bend + 2.0 * std::max(10.0 * d, 70.0);
    }
    return a;
}
double Rebar::mass() const { return static_cast<double>(places.size()) * cut() / 1000.0 * d * d * kPi / 4.0 * 0.00785; }
std::string Rebar::name() const {
    const std::string head = "Bar " + std::to_string(d);
    switch (shape) {
        case BarShape::Straight: return head + " straight " + digits(a);
        case BarShape::Hooked: return head + " hooked " + digits(a) + " x " + digits(b);
        case BarShape::U: return head + " U-shaped " + digits(a) + " x " + digits(b);
        case BarShape::Hoop: return head + " hoop " + digits(a) + " x " + digits(b);
    }
    return head;
}

std::vector<Rebar> stripBars(const EdgeStrip& s, const EdgeCheck& c, double piece) {
    const double cover = 50.0, inside = s.width / 2.0 - cover - c.link;
    std::vector<Rebar> out;
    // Into the blocks at both ends.
    Rebar main{BarShape::Straight, c.d, piece + 2.0 * c.anchorage, 0.0, {}}, side{BarShape::Straight, 10, piece + 2.0 * c.anchorage, 0.0, {}};
    const double low = -c.height + cover + c.link + c.d / 2.0, high = -cover - c.link - c.d / 2.0, reach = inside - c.d / 2.0;
    for (const double y : {low, high})
        for (int i = 0; i < c.bars; ++i) main.places.push_back({1, 0, 0, 0, 0, 1, 0, y, 0, 0, 1, -reach + 2.0 * reach * i / (c.bars - 1)});
    for (int k = 1; k <= c.sides; ++k)
        for (const double z : {-1.0, 1.0}) side.places.push_back({1, 0, 0, 0, 0, 1, 0, low + (high - low) * k / (c.sides + 1), 0, 0, 1, z * (inside - 5.0)});
    out.push_back(main);
    if (!side.places.empty()) out.push_back(side);
    // The hoops upright across it, the first and the last 50 off the blocks.
    Rebar hoop{BarShape::Hoop, c.link, c.height - 2.0 * cover, s.width - 2.0 * cover, {}};
    const double run = piece - 100.0;
    const int n = std::max(1, static_cast<int>(std::ceil(run / c.pitch - 1e-6)));
    for (int i = 0; i <= n; ++i) hoop.places.push_back({0, 0, 1, -run / 2.0 + run * i / n, 1, 0, 0, -c.height / 2.0, 0, 1, 0, 0});
    out.push_back(hoop);
    return out;
}

std::vector<Rebar> blockBars(const Footing& f, const FootingCheck& c, double deep) {
    const double cover = 50.0, hoop = 10.0, d = c.bar, L = f.length / 2.0, W = f.width / 2.0;
    const double zT = L - c.base.cx, wa = f.base.wa / 2.0, rod = [&] {
        for (const BoltSize& b : boltSizes()) if (b.name == f.base.anchor) return b.d;
        return 20.0;
    }();
    std::vector<Rebar> out;
    const double top = -std::max(cover, deep > 0.0 ? deep + 25.0 : 0.0);        // where the legs end and the upper mesh lies
    const double low = -f.depth + cover;
    // So many as the pitch asks for between -reach and reach, clear of what stands at ± 'off'.
    const auto rows = [&](double reach, double pitch, double off, double thick) {
        std::vector<double> at;
        const int n = std::max(1, static_cast<int>(std::ceil(2.0 * reach / pitch - 1e-6)));
        const double clear = rod / 2.0 + thick / 2.0 + 8.0;
        for (int i = 0; i <= n; ++i) {
            double x = -reach + 2.0 * reach * i / n;
            if (off > 0.0 && std::fabs(std::fabs(x) - off) < clear) x = (x < 0.0 ? -1.0 : 1.0) * (off + (std::fabs(x) < off ? -clear : clear));
            at.push_back(x);
        }
        return at;
    };
    const double legX = L - cover - hoop - d / 2.0, legZ = W - cover - hoop - d / 2.0;
    const double insideX = legX - d - 5.0, insideZ = legZ - d - 5.0;
    // Its own x, y and z axes with its origin at the middle of the straight, under it the bend's outside.
    Rebar along{BarShape::U, c.bar, 2.0 * legX + d, top - low, {}}, across{BarShape::U, c.bar, 2.0 * legZ + d, top - low - d, {}};
    for (const double z : rows(insideZ, c.pitch, 0.0, d)) along.places.push_back({1, 0, 0, 0, 0, 1, 0, low, 0, 0, 1, z});
    for (const double x : rows(insideX, c.pitch, 0.0, d)) across.places.push_back({0, 0, -1, x, 0, 1, 0, low + d, 1, 0, 0, 0});
    out.push_back(along), out.push_back(across);
    // The upper mesh: what the block weighs on its anchors when the wind lifts it.
    const double t = 10.0, first = top - t / 2.0;
    Rebar over{BarShape::Straight, 10, 2.0 * insideX, 0.0, {}}, under{BarShape::Straight, 10, 2.0 * insideZ, 0.0, {}};
    for (const double z : rows(insideZ - 20.0, 200.0, wa, t)) over.places.push_back({1, 0, 0, 0, 0, 1, 0, first, 0, 0, 1, z});
    for (const double x : rows(insideX - 20.0, 200.0, zT, t)) under.places.push_back({0, 0, -1, x, 0, 1, 0, first - t, 1, 0, 0, 0});
    out.push_back(over), out.push_back(under);
    // Round the legs, one over the other.
    Rebar round{BarShape::Hoop, 10, f.length - 2.0 * cover, f.width - 2.0 * cover, {}};
    const double from = low + 2.0 * d + 100.0, to = top - 3.0 * t - 20.0;
    const int n = std::max(1, static_cast<int>(std::ceil((to - from) / 250.0)));
    for (int i = 0; i <= n; ++i) round.places.push_back({1, 0, 0, 0, 0, 0, 1, from + (to - from) * i / n, 0, -1, 0, 0});
    out.push_back(round);
    // Of a square block some are the same both ways.
    std::vector<Rebar> kinds;
    for (Rebar& each : out) {
        const auto known = std::find_if(kinds.begin(), kinds.end(), [&](const Rebar& k) { return k.name() == each.name(); });
        if (known == kinds.end()) kinds.push_back(std::move(each));
        else known->places.insert(known->places.end(), each.places.begin(), each.places.end());
    }
    return kinds;
}

}  // namespace ctrl3d::core
