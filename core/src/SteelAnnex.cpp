#include "ctrl3d/core/SteelAnnex.h"

#include <algorithm>
#include <cmath>

namespace ctrl3d::core {

namespace {

constexpr double kPi = 3.14159265358979323846, kE = 210000.0;

// Table 7.6: a canopy of one slope, the overall force coefficients: the most down, the most up with
// nothing under it and with goods stacked under it.
std::array<double, 3> canopyForce(double slope) {
    static const std::array<std::array<double, 4>, 7> table = {{{0, 0.2, -0.5, -1.3}, {5, 0.4, -0.7, -1.4}, {10, 0.5, -0.9, -1.4}, {15, 0.7, -1.1, -1.4}, {20, 0.8, -1.3, -1.4}, {25, 1.0, -1.6, -1.4}, {30, 1.2, -1.8, -1.4}}};
    const double a = std::clamp(slope, 0.0, 30.0);
    for (std::size_t i = 1; i < table.size(); ++i)
        if (a <= table[i][0]) {
            const double t = (a - table[i - 1][0]) / 5.0;
            std::array<double, 3> out{};
            for (std::size_t k = 0; k < 3; ++k) out[k] = table[i - 1][k + 1] + (table[i][k + 1] - table[i - 1][k + 1]) * t;
            return out;
        }
    return {table.back()[1], table.back()[2], table.back()[3]};
}

// A bar on two supports L m apart under w(x) kN/m, x from its first end.
struct Simple {
    double M = 0.0, first = 0.0, second = 0.0;
};
template <typename Load>
Simple simple(double L, const Load& w) {
    constexpr int n = 200;
    Simple out;
    const double d = L / n;
    std::array<double, n> part{};
    for (int i = 0; i < n; ++i) {
        const double x = (i + 0.5) * d;
        part[static_cast<std::size_t>(i)] = w(x) * d;
        out.first += part[static_cast<std::size_t>(i)] * (L - x) / L, out.second += part[static_cast<std::size_t>(i)] * x / L;
    }
    double V = out.first, M = 0.0;
    for (int i = 0; i < n; ++i) {
        M += (V - part[static_cast<std::size_t>(i)] / 2.0) * d, V -= part[static_cast<std::size_t>(i)];
        if (std::fabs(M) > std::fabs(out.M)) out.M = M;
    }
    return out;
}

}  // namespace

double SteelAnnex::tanOf() const { return std::tan(slope * kPi / 180.0); }

std::optional<AnnexCheck> checkAnnex(const SteelAnnex& a, const AnnexSite& site) {
    const PortalFrame f = site.frame.settled();
    const auto raf = rolledDimensions(a.rafterKind, a.rafterSize), col = rolledDimensions(a.columnKind, a.columnSize), hall = rolledDimensions(f.columnKind, f.columnSize);
    const auto rv = toolboxSection(a.rafterKind, a.rafterSize), cv = toolboxSection(a.columnKind, a.columnSize), pv = toolboxSection(site.purlin.kind, site.purlin.size);
    if (!raf || !col || !hall || !rv || !cv || !pv || a.where < 1 || a.where > 2 || a.width < 1500.0 || a.width > 20000.0 || a.slope < 0.0 || a.slope > 30.0) return std::nullopt;
    AnnexCheck c;
    const double slope = a.slope * kPi / 180.0, cos = std::cos(slope), sin = std::sin(slope), B = f.spacing / 1000.0, L = (a.width - hall->h / 2.0) / 1000.0;
    const double edge = a.where == 1 ? f.eaves : f.rightEaves();
    if (a.height > edge - 1000.0) return c.refuses = "the lean-to's roof runs into the hall's: a lower one", c.worst = 99.0, c;
    if (a.own() < 2000.0) return c.refuses = "the lean-to's roof comes too low over its own columns: a higher or a flatter one", c.worst = 99.0, c;
    const auto decides = [&](double use, const char* what) { if (use > c.worst) c.worst = use, c.decides = what; };
    // --- The snow: off the hall's roof and blown against its wall -------------------------------------
    HigherBuilding tall;
    tall.where = 1, tall.rise = edge - a.height, tall.width = f.width(), tall.slope = f.slope;
    c.drift = snowDrift(tall, a.width, a.slope, f.snow);
    const double ground = f.exposure * f.snow;
    // --- The wind -------------------------------------------------------------------------------------
    c.qp = windPressure(f.wind, f.terrain, f.top()).qp;
    if (a.closed) {
        const MonoPressure across = monopitchAcross(a.slope);
        const auto along = monopitchAlong(a.slope);
        c.down = std::max(across.high[1], 0.0) - f.insideSuction;
        // Over a rafter's length: its first tenth of e by the edge, the rest inside; with the wind along it a frame but the first has zone H.
        const double e = std::min(f.hallLength(), 2.0 * a.height), strip = std::min(1.0, e / 10.0 / a.width);
        c.up = std::min({strip * across.low[1] + (1.0 - strip) * across.low[2], strip * across.back[1] + (1.0 - strip) * across.back[2], along[3]}) - f.insidePressure;
    } else {
        const auto force = canopyForce(a.slope);
        c.down = force[0], c.up = std::min(force[1], force[2]);
    }
    // --- The purlins, as the hall's, near enough for the drift ------------------------------------------
    const double highOf1 = rolledDimensions(site.purlin.kind, site.purlin.size) ? rolledDimensions(site.purlin.kind, site.purlin.size)->b : 80.0;
    const double reach = (a.width - hall->h / 2.0 - site.beyond - highOf1 / 2.0 - 40.0) / cos;     // up to the hall's wall
    if (reach < 800.0) return std::nullopt;
    for (int spaces = std::max(1, static_cast<int>(std::ceil(reach / std::max(site.purlin.pitch, 500.0) - 1e-6))); spaces < 40; ++spaces) {
        Purlin p = site.purlin;
        p.sagRods = std::max(p.sagRods, c.sagRods);
        p.pitch = reach / spaces, p.slope = a.slope, p.mono = true, p.drift = 1.0;
        const double shape = snowShape(a.slope);
        // The one by the wall has half a strip, the next a whole one.
        if (shape > 0.0) p.drift = std::max(1.0, std::max(c.drift.mean(site.beyond + p.pitch * 0.5, site.beyond + p.pitch * 1.5), 0.6 * c.drift.at(site.beyond)) / shape);
        const auto k = checkPurlin(p);
        if (!k) return std::nullopt;
        c.purlin = *k, c.pitch = p.pitch, c.purlins = spaces + 1;
        if (k->worst <= 1.0) break;
        // A steeper roof bends them across: rods first, then more of them.
        if (p.sagRods < 3) c.sagRods = p.sagRods + 1, --spaces;
        else if (p.pitch < 600.0) break;
    }
    decides(c.purlin.worst, "the lean-to's purlins");
    // --- A rafter from the hall's column to its own --------------------------------------------------------
    // The wind along the hall on its end: half goes to its own columns' crosses, half to the hall's.
    const HallBracing& b = site.bracing;
    const double mean = (a.own() + a.height) / 2.0 / 1000.0, W = a.width / 1000.0, length = f.hallLength() / 1000.0;
    const double end = a.closed ? 1.1 * c.qp * W * mean / 2.0 : 1.3 * c.qp * W * 0.4, rubs = 0.04 * c.qp * std::max(0.0, length - 4.0 * mean) * (a.closed ? W + mean / 2.0 : 2.0 * W);
    c.panels = std::max(1, static_cast<int>(std::lround(a.width / (1.3 * b.spacing))));
    const double blown = f.gammaQ * (end + rubs) / b.braced / 2.0, cell = a.width / c.panels, chord = blown * W * 1000.0 / b.spacing;       // kN, in the braced bay's rafters
    const double own = rv->mass * 9.81 / 1000.0 * 1.1, lying = pv->mass * 9.81 / 1000.0 / (c.pitch / 1000.0);     // kN/m, kN/m²
    const double dead = ((site.purlin.cladding + lying) * B + own) / cos, wind = c.qp * B;
    const auto snow = [&](double x) { return c.drift.at(x * 1000.0) * ground * B; };
    const Simple G = simple(L, [&](double) { return dead; }), S = simple(L, snow), one = simple(L, [&](double) { return 1.0; });
    const double pushes = c.down * wind, pulls = -c.up * wind;       // kN/m on the plan
    const double M = std::max(f.gammaG * G.M + f.gammaQ * S.M + f.gammaQ * f.psiWind * pushes * one.M, f.gammaG * G.M + f.gammaQ * f.imposed * B * one.M);
    const double lifted = f.gammaQ * pulls * one.M - f.gammaGinf * G.M;
    c.M = M;
    c.V = std::max({f.gammaG * G.first + f.gammaQ * S.first + f.gammaQ * f.psiWind * pushes * one.first, f.gammaG * G.second + f.gammaQ * S.second + f.gammaQ * f.psiWind * pushes * one.second});
    c.lift = std::max(0.0, f.gammaQ * pulls * one.first - f.gammaGinf * G.first);
    const double flat = L * 1000.0 / cos;
    const auto down = checkMember(a.rafterKind, a.rafterSize, a.grade, {.N = c.V * sin + chord, .My = M, .Vz = c.V, .LcrY = flat, .LcrZ = c.pitch, .LcrLT = c.pitch, .C1 = 1.0});
    auto up = checkMember(a.rafterKind, a.rafterSize, a.grade, {.N = std::max(chord, 0.001), .My = std::max(lifted, 0.001), .Vz = c.lift, .LcrY = flat, .LcrZ = flat, .LcrLT = flat, .C1 = 1.13});
    // A deep one gets fly braces at some of its purlins, evenly.
    for (int n = 1; up && up->worst > 1.0 && raf->h >= 295.0 && n < std::min(6, c.purlins - 1); ++n) {
        c.flyAt.clear();
        for (int i = 1; i <= n; ++i) c.flyAt.push_back(static_cast<int>(std::lround(i * (c.purlins - 1) / (n + 1.0))));
        int widest = 0;
        for (int i = 0; i <= n; ++i) widest = std::max(widest, (i < n ? c.flyAt[static_cast<std::size_t>(i)] : c.purlins - 1) - (i > 0 ? c.flyAt[static_cast<std::size_t>(i - 1)] : 0));
        const double free = widest * c.pitch + (hall->h / 2.0 + site.beyond) / cos;
        up = checkMember(a.rafterKind, a.rafterSize, a.grade, {.N = std::max(chord, 0.001), .My = std::max(lifted, 0.001), .Vz = c.lift, .LcrY = flat, .LcrZ = free, .LcrLT = free, .C1 = 1.0});
    }
    if (!down || !up) return std::nullopt;
    c.pressed = *down, c.lifted = *up;
    decides(c.pressed.worst, "the lean-to's rafters");
    decides(c.lifted.worst, "the lean-to's rafters lifted by the wind");
    const double service = G.M + S.M;
    c.sag = 5.0 / 48.0 * service * 1e6 * flat * flat / (kE * rv->Iy);
    c.useSag = c.sag / (flat / f.sagLimit);
    decides(c.useSag, "the sag of the lean-to's rafters");
    // --- Its column --------------------------------------------------------------------------------------------
    const double high = a.own() - raf->h / 2.0 / cos, h = high / 1000.0;
    const double load = f.gammaG * G.second + f.gammaQ * S.second + f.gammaQ * f.psiWind * pushes * one.second;
    c.N = load + f.gammaG * (cv->mass * 9.81 / 1000.0 + (a.closed ? site.wall * B : 0.0)) * h;
    const double onWall = a.closed ? f.gammaQ * std::max(0.8 - f.insideSuction, 1.2 + f.insidePressure) * c.qp * B : 0.0;
    c.bent = onWall * h * h / 8.0;
    const auto stands = checkMember(a.columnKind, a.columnSize, a.grade, {.N = c.N, .My = std::max(c.bent, 0.05 * c.N), .Vz = onWall * h / 2.0, .LcrY = high, .LcrZ = high, .LcrLT = high, .C1 = 1.13});
    if (!stands) return std::nullopt;
    c.column = *stands;
    decides(c.column.worst, "the lean-to's columns");
    // --- What the hall takes, characteristic --------------------------------------------------------------------
    SideRoof& r = c.onHall;
    r.where = a.where, r.height = a.height;
    r.weight = G.first + G.second + f.snowFactor(2) * (S.first + S.second) + (a.closed ? site.wall * B * h : 0.0);
    r.dead = G.first, r.snow = S.first, r.down = pushes * one.first, r.up = pulls * one.first;
    const double level = a.tanOf() * L, wallHalf = a.closed ? 0.5 * h : 0.0;      // m, of the roof seen from the side; of the wall
    r.push = c.qp * B * ((0.8 - f.insideSuction) * wallHalf + pushes / std::max(wind, 1e-9) * level), r.pull = c.qp * B * ((0.5 + f.insidePressure) * wallHalf + pulls / std::max(wind, 1e-9) * level);
    // --- The rafter on the hall's column: a plate with two rows, hinged ---------------------------------------------
    EndPlateJoint& j = c.joint;
    j.beamKind = a.rafterKind, j.beamSize = a.rafterSize, j.beamGrade = j.plateGrade = a.grade;
    j.column = true, j.columnKind = f.columnKind, j.columnSize = f.columnSize, j.columnGrade = f.grade;
    j.extended = false, j.innerRows = j.shearRows = 1, j.stiffeners = false, j.slope = -a.slope, j.beta = 1.0;
    for (const auto& [name, d, washer, hole] : std::vector<std::tuple<std::string, double, double, double>>{{"M12", 12, 24, 14}, {"M16", 16, 30, 18}, {"M20", 20, 37, 22}, {"M24", 24, 44, 26}}) {
        j.size = name, j.boltClass = "8.8", j.tp = std::max(10.0, std::ceil(0.6 * d));
        j.af = std::max(4.0, std::ceil(0.5 * raf->tf)), j.aw = std::max(3.0, std::ceil(0.5 * raf->tw));
        const double clear = std::max(raf->tw + 2.0 * j.aw * std::sqrt(2.0), hall->tw + 2.0 * hall->r);
        j.w = std::max(std::ceil((clear + washer + 4.0) / 10.0) * 10.0, std::ceil((2.4 * hole + 20.0) / 10.0) * 10.0);
        j.bp = std::max(std::ceil(raf->b / 10.0) * 10.0, std::ceil((j.w + 2.6 * hole) / 10.0) * 10.0);
        j.d1 = std::max(std::ceil((j.af * std::sqrt(2.0) + washer / 2.0 + 8.0) / 5.0) * 5.0, 1.5 * hole);
        j.p = std::ceil(3.0 * hole / 10.0) * 10.0;
        // It is made for the shear; what little it holds in bending is a tenth of the span's.
        j.moment = 0.0, j.shear = c.V, j.axial = 0.0;
        EndPlateJoint tried = j;
        tried.moment = 1.0, tried.axial = -f.gammaQ * r.pull;
        const auto k = checkEndPlate(tried);
        c.useJoint = k && k->clash.empty() ? k->worst : 99.0;
        if (c.useJoint <= 1.0) {
            j = tried;
            break;
        }
    }
    decides(c.useJoint, "the lean-to's joint on the hall's column");
    // The rafter lies on its column's head, four bolts beside its web hold it down.
    c.headBolt = raf->b >= 140.0 ? "M16" : "M12";
    const auto bolt = std::find_if(boltSizes().begin(), boltSizes().end(), [&](const BoltSize& b) { return b.name == c.headBolt; });
    const double tension = 0.9 * 800.0 * bolt->As / 1.25 / 1000.0, shear = 0.6 * 800.0 * bolt->As / 1.25 / 1000.0;
    c.useHead = c.lift / (4.0 * 0.6 * tension) / 1.4 + (c.V * sin + onWall * h / 2.0) / (4.0 * shear);     // prying by 0.6
    decides(c.useHead, "the lean-to's columns' heads");
    // --- Its crosses ---------------------------------------------------------------------------------------------
    c.along = blown + 0.005 * c.N * (f.bays + 1) / b.braced;
    r.along = c.along * b.braced / b.gammaCrane;
    c.roofBar = pulledBar(b, "Lean-to's roof diagonal", true, std::hypot(cell, b.spacing), c.along * std::hypot(cell, b.spacing) / b.spacing);
    c.wallBar = pulledBar(b, "Lean-to's wall diagonal", false, std::hypot(high, b.spacing), c.along * std::hypot(high, b.spacing) / b.spacing);
    decides(std::max({c.roofBar.use, c.roofBar.useJoint, c.wallBar.use, c.wallBar.useJoint}), "the lean-to's crosses");
    const double lean = c.along * high / b.spacing;            // up and down in the braced bay's columns
    // --- Its foot ------------------------------------------------------------------------------------------------------
    const double level1 = onWall * h / 2.0;
    const std::vector<std::array<double, 4>> feet = {{level1, c.N + lean, 0.0, c.along}, {level1, 0.9 * G.second - f.gammaQ * pulls * one.second - lean, 0.0, c.along}};
    c.useBase = designBase(c.base, a.columnKind, a.columnSize, a.grade, false, feet);
    decides(c.useBase, "the lean-to's bases");
    if (c.useBase < 99.0) {
        Footing ft;
        ft.base = c.base, ft.loads = feet, ft.soil = site.soil;
        ft.depth = std::max(site.depth, std::ceil((c.base.hef + 150.0) / 50.0) * 50.0);
        ft.tied = ft.held = site.tied, ft.tieDepth = site.tied ? 100.0 : 0.0;
        c.footing = designFooting(ft);
        if (c.footing) c.block = *checkFooting(*c.footing);
        decides(c.footing ? c.block.worst : 99.0, "the lean-to's foundations");
    }
    // --- The studs of its end walls --------------------------------------------------------------------------------------
    if (a.closed) {
        const double by = a.width - hall->h / 2.0 - site.beyond - 80.0;       // the one by the hall's wall
        const int first = std::max(1, static_cast<int>(std::ceil(by / (1.05 * f.longestBay()) - 1e-6)));
        c.useStuds = 99.0;
        for (int spaces = first; spaces < first + 4 && c.useStuds > 1.0; ++spaces) {
            c.studsAt.clear(), c.useStuds = 99.0;
            for (int i = 1; i <= spaces; ++i) c.studsAt.push_back(by * i / spaces);
            for (const std::string& size : toolboxSizes(ToolboxKind::IBeam)) {
                GablePost p;
                p.size = size, p.bolt = "M12", p.finWidth = 80.0, p.lever = 50.0;
                const auto d = rolledDimensions(p.kind, size);
                if (!d || d->h < 120.0) continue;
                p.width = by / spaces, p.from = by / 2.0, p.length = a.own() + by * a.tanOf() - raf->h / 2.0 / cos;
                p.hallLength = f.hallLength(), p.hallSpan = f.width(), p.height = f.top(), p.wind = f.wind, p.terrain = f.terrain;
                p.insidePressure = f.insidePressure, p.insideSuction = f.insideSuction, p.cladding = site.wall, p.railPitch = site.railPitch;
                const auto k = checkGablePost(p);
                if (!k) continue;
                // The post itself and its head; its foot is on two anchors M12 in the floor, 12 kN of shear each.
                const double use = std::max({k->in.worst, k->out.worst, k->useSag, k->useBolts, k->useBearing, k->useFin, k->useWeld, k->V / 24.0});
                if (use < c.useStuds) c.stud = p, c.studCheck = *k, c.useStuds = use;
                if (use <= 1.0) break;
            }
        }
        decides(c.useStuds, "the studs of the lean-to's end walls");
    }
    const double frames = f.bays + 1.0;
    c.steel = frames * (flat / 1000.0 * rv->mass + h * cv->mass) * 1.1 + c.purlins * length * pv->mass + b.braced * (2.0 * c.panels * c.roofBar.length * toolboxSection(b.roofKind, b.roofSize)->mass + 2.0 * c.wallBar.length * toolboxSection(b.wallKind, b.wallSize)->mass) / 1000.0;
    if (a.closed) c.steel += 2.0 * static_cast<double>(c.studsAt.size()) * c.stud.length / 1000.0 * toolboxSection(c.stud.kind, c.stud.size)->mass;
    return c;
}

std::optional<SteelAnnex> designAnnex(const SteelAnnex& given, const AnnexSite& site) {
    SteelAnnex a = given;
    const auto ordered = [](ToolboxKind kind, double least) {
        std::vector<std::pair<double, std::string>> out;
        for (const std::string& size : toolboxSizes(kind))
            if (const auto v = toolboxSection(kind, size))
                if (const auto d = rolledDimensions(kind, size); d && d->h >= least) out.push_back({v->mass, size});
        std::sort(out.begin(), out.end());
        return out;
    };
    const auto rafters = ordered(a.rafterKind, 155.0), columns = ordered(a.columnKind, 130.0);
    std::size_t i = 0, j = 0;
    while (i < rafters.size() && j < columns.size()) {
        a.rafterSize = rafters[i].second, a.columnSize = columns[j].second;
        const auto c = checkAnnex(a, site);
        if (!c) return std::nullopt;
        if (!c->refuses.empty()) return a;
        if (c->worst <= 1.0) return a;
        const bool rafter = std::max({c->pressed.worst, c->lifted.worst, c->useSag, c->useJoint, c->useHead}) > 1.0, column = std::max(c->column.worst, c->useBase) > 1.0;
        if (!rafter && !column) return a;       // the crosses, purlins and blocks are not found here
        if (rafter) ++i;
        if (column) ++j;
    }
    return std::nullopt;
}

}  // namespace ctrl3d::core
