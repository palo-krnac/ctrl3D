#include "ctrl3d/core/SteelBracing.h"

#include <algorithm>
#include <cmath>

#include "ctrl3d/core/PlaneFrame.h"

namespace ctrl3d::core {

namespace {
constexpr double kPi = 3.14159265358979323846, kE = 210000.0;
}

BraceJoint bracingJoint(const HallBracing& b, const BracingBar& bar, bool roof) {
    BraceJoint j;
    j.braceKind = roof ? b.roofKind : b.wallKind;
    j.braceSize = roof ? b.roofSize : b.wallSize;
    j.braceGrade = j.gussetGrade = b.grade;
    j.size = b.bolt;
    j.boltClass = b.boltClass;
    j.support = BraceSupport::Unknown;
    const auto size = std::find_if(boltSizes().begin(), boltSizes().end(), [&](const BoltSize& each) { return each.name == b.bolt; });
    const double d0 = size == boltSizes().end() ? 22.0 : size->d0;
    j.p1 = std::ceil(3.0 * d0 / 5.0) * 5.0;
    j.p2 = j.p1;
    j.e1 = std::ceil(2.0 * d0 / 5.0) * 5.0;
    j.e2 = std::ceil(1.7 * d0 / 5.0) * 5.0;
    j.rows = std::max(bar.bolts, 1);
    j.force = bar.force;
    return j;
}

BracingBar pulledBar(const HallBracing& b, const std::string& name, bool isRoof, double len, double force) {
    const auto v = toolboxSection(isRoof ? b.roofKind : b.wallKind, isRoof ? b.roofSize : b.wallSize);
    const SteelGrade* grade = findSteelGrade(b.grade);
    BracingBar out{name, len, force, v && grade != nullptr ? v->area * grade->fy40 / 1000.0 : 0.0, "6.2.3", 0.0, 0, 0.0, 0.0, 10.0};
    out.use = out.resistance > 0.0 ? force / out.resistance : 99.0;
    double best = 0.0;
    for (int n = 1; n <= 6; ++n) {
        out.bolts = n;
        BraceJoint j = bracingJoint(b, out, isRoof);
        for (const double thick : {8.0, 10.0, 12.0, 15.0}) {
            j.tg = j.tt = thick;
            const auto joint = checkBrace(j);
            if (!joint || !braceClash(j).empty()) continue;
            if (joint->tension > best + 0.1) best = joint->tension, out.gusset = thick;
            if (best >= force) break;
        }
        out.jointResistance = best;
        if (best >= force) break;
    }
    out.useJoint = best > 0.0 ? force / best : 99.0;
    return out;
}

namespace {

// With the wind on the gables, or with the earthquake along the hall instead.
std::optional<BracingCheck> bracedFor(const HallBracing& b, bool quake) {
    const auto roof = toolboxSection(b.roofKind, b.roofSize), wall = toolboxSection(b.wallKind, b.wallSize), post = toolboxSection(b.postKind, b.postSize);
    if (!roof || !wall || !post || findSteelGrade(b.grade) == nullptr || b.span < 2000.0 || b.eaves < 1000.0 || b.slope < 0.0 || b.slope > 45.0 || b.spacing < 1000.0 || b.bays < 1 ||
        b.braced < 1 || b.braced > b.bays || b.panels < 2 || b.panels % 2 != 0 || b.panels > 40 || b.tiers < 1 || b.tiers > 6 || b.rafterHeight <= 0.0) return std::nullopt;
    BracingCheck c;
    const double slope = b.slope * kPi / 180.0, height = b.eaves + b.span / 2.0 * std::tan(slope), length = b.bays * b.spacing;
    const double along = b.span / std::cos(slope);  // the rafters rolled out flat
    c.pressure = windPressure(b.wind, b.terrain, height);
    // Table 7.1 with the wind along the hall: d is its length.
    const double hd = height / length;
    const double D = 0.7 + 0.1 * std::clamp((hd - 0.25) / 0.75, 0.0, 1.0), E = hd <= 1.0 ? 0.3 + 0.2 * std::clamp((hd - 0.25) / 0.75, 0.0, 1.0) : 0.5;
    c.gable = (D + E) * c.pressure.qp;
    // 7.5: past the smaller of 2 b and 4 h from the front, ribs across the wind rub with 0.04.
    if (b.friction) {
        const double past = std::max(0.0, length - std::min(2.0 * b.span, 4.0 * height));
        c.rubbing = 0.04 * c.pressure.qp * past * (2.0 * b.eaves + along) / 1e6;
    }
    const int posts = b.panels + 1;
    const double pitch = along / b.panels;
    // On each post the wind of its strip of the gable, from half its height up.
    std::vector<double> onPost(static_cast<std::size_t>(posts), 0.0);
    double total = 0.0;
    for (int i = 0; i < posts; ++i) {
        const double x = b.span * i / b.panels, tall = b.eaves + std::min(x, b.span - x) * std::tan(slope);
        const double wide = b.span / b.panels * (i == 0 || i == b.panels ? 0.5 : 1.0);
        const double rub = c.rubbing / b.braced * (i == 0 || i == b.panels ? 0.5 : 1.0) / b.panels;
        onPost[static_cast<std::size_t>(i)] = quake ? b.quake / b.braced * (i == 0 || i == b.panels ? 0.5 : 1.0) / b.panels : b.gammaQ * (c.gable * wide * tall / 2.0 / 1e6 / b.braced + rub);
        total += onPost[static_cast<std::size_t>(i)];
    }
    c.windLoad = total / (along / 1000.0);

    // 5.3.3: the rafters' pressed flanges bow out by e0; each braced bay steadies its share of them.
    const double flange = b.rafterMoment * 1000.0 / b.rafterHeight + b.rafterAxial / 2.0;  // kN
    const double m = static_cast<double>(b.bays + 1) / b.braced, alphaM = std::sqrt(0.5 * (1.0 + 1.0 / m));
    c.bow = alphaM * along / 500.0;

    // The girder: two rafters as chords, posts, one diagonal in each panel, the one that is pulled.
    PlaneFrame truss;
    const auto node = [&](int i, bool far) { return 2 * i + (far ? 1 : 0); };
    for (int i = 0; i < posts; ++i) {
        truss.nodes.push_back({pitch * i, 0.0});
        truss.nodes.push_back({pitch * i, b.spacing});
    }
    truss.nodes.front().holdX = truss.nodes.front().holdY = true;
    truss.nodes[static_cast<std::size_t>(node(b.panels, false))].holdY = true;
    const double chord = kE * 5000.0;  // a rafter's section: its size hardly shows in the forces
    const auto bar = [&](int a, int z, double EA) { truss.bars.push_back({a, z, EA, kE * 1e4, true, true}); };
    for (int i = 0; i < b.panels; ++i) {
        bar(node(i, false), node(i + 1, false), chord);
        bar(node(i, true), node(i + 1, true), chord);
        // The load comes from the far side towards the near one, which stands on the walls at its ends.
        const bool left = i < b.panels / 2;
        bar(node(left ? i : i + 1, true), node(left ? i + 1 : i, false), kE * roof->area);
    }
    for (int i = 0; i < posts; ++i) bar(node(i, false), node(i, true), kE * post->area);
    std::optional<FrameResult> result;
    for (int round = 0; round < 30; ++round) {
        // The bow and the girder's own deflection push it on, evenly: 8 N (e0 + δ) / L².
        const double steady = m * flange * 8.0 * (c.bow + c.sag) / (along * along) * 1000.0;  // kN/m
        FrameLoad load = truss.noLoad();
        for (int i = 0; i < posts; ++i) {
            const double share = steady * pitch / 1000.0 * (i == 0 || i == b.panels ? 0.5 : 1.0);
            load.nodes[static_cast<std::size_t>(node(i, true))][1] = -(onPost[static_cast<std::size_t>(i)] + share) * 1000.0;
        }
        result = truss.solve(load);
        if (!result) return std::nullopt;
        double sag = 0.0;
        for (int i = 0; i < posts; ++i) sag = std::max(sag, -result->moves[static_cast<std::size_t>(node(i, false))][1]);
        const bool settled = std::fabs(steady - c.steady) < 1e-4 * std::max(steady, 1e-3);
        c.steady = steady;
        c.sag = sag;
        if (settled) break;
        if (sag > along / 20.0) return std::nullopt;  // it does not steady anything
    }
    c.reaction = (c.windLoad + c.steady) * along / 2000.0;
    double diagonal = 0.0, pushed = 0.0;
    for (std::size_t i = 0; i < truss.bars.size(); ++i) {
        const FrameBar& each = truss.bars[i];
        const FrameNode &p = truss.nodes[static_cast<std::size_t>(each.a)], &q = truss.nodes[static_cast<std::size_t>(each.b)];
        const double force = -result->bars[i][0].N / 1000.0;
        c.plan.push_back({p.x, p.y, q.x, q.y, force});
        if (std::fabs(p.x - q.x) < 1.0) pushed = std::max(pushed, -force);
        else if (std::fabs(p.y - q.y) > 1.0) diagonal = std::max(diagonal, force);
    }

    const SteelGrade* grade = findSteelGrade(b.grade);
    const auto decides = [&](double use, const std::string& what) {
        if (use > c.worst) c.worst = use, c.decides = what;
    };
    const auto pulled = [&](const char* name, bool isRoof, double len, double force) {
        const BracingBar out = pulledBar(b, name, isRoof, len, force);
        decides(out.use, std::string(name) + ": the bar");
        decides(out.useJoint, std::string(name) + ": its bolts and net section");
        c.bars.push_back(out);
    };
    pulled("Roof diagonal", true, std::hypot(pitch, b.spacing), diagonal);
    const auto pressed = [&](const char* name, double force) {
        const auto check = checkMember(b.postKind, b.postSize, b.grade, {.N = std::max(force, 0.001), .LcrY = b.spacing, .LcrZ = b.spacing});
        if (!check) return false;
        BracingBar out{name, b.spacing, -force, std::min(check->NbRdY, check->NbRdZ), "6.3.1", check->useAxial, 0, 0.0, 0.0, 10.0};
        decides(out.use, std::string(name) + ": buckling");
        c.bars.push_back(out);
        return true;
    };
    if (!pressed("Roof post", pushed)) return std::nullopt;

    // --- The wall ----------------------------------------------------------------------------
    // The columns lean by φ (5.3.2): their loads push on the bracing of their wall.
    const double alphaH = std::clamp(2.0 / std::sqrt(b.eaves / 1000.0), 2.0 / 3.0, 1.0), columns = b.bays + 1.0;
    const double phi = alphaH * std::sqrt(0.5 * (1.0 + 1.0 / columns)) / 200.0;
    c.sway = phi * b.columnAxial * columns / b.braced;
    c.wallForce = c.reaction + c.sway + (quake ? 0.0 : b.gammaCrane * b.crane / b.braced);
    const double tall = b.eaves / b.tiers, wallLength = std::hypot(tall, b.spacing);
    // Each tier's shear by its diagonal's stretch.
    const double k = kE * wall->area * std::pow(b.spacing / wallLength, 2.0) / wallLength / 1000.0;  // kN/mm of a tier
    if (b.heat > 0.0) {
        // Between two braced bays the bars want to be longer or shorter: what the bolts' holes do not give the walls' crosses are bent by.
        c.stretch = kSteelStretch * b.heat * b.spacing;
        if (b.braced > 1 && !quake) {
            const double left = std::max(0.0, c.stretch - b.slack) * (b.bays - b.braced) / (b.braced - 1.0);
            c.heatForce = left * k / b.tiers / 2.0;
            c.wallForce += b.gammaQ * 0.6 * c.heatForce;
        }
    }
    const double wallDiagonal = c.wallForce * wallLength / b.spacing;
    pulled("Wall diagonal", false, wallLength, wallDiagonal);
    if (!pressed("Eaves strut", c.wallForce)) return std::nullopt;
    c.columnMore = c.wallForce * b.eaves / b.spacing;
    c.drift = c.wallForce / b.gammaQ / k * b.tiers;
    if (quake) c.drift *= b.gammaQ * b.quakeSway;   // ν q (4.4.3.2)
    c.useDrift = c.drift / (quake ? 0.0075 * b.eaves : b.eaves / b.swayLimit);
    decides(c.useDrift, "the wall's sway");
    const double slender = wallLength / (2.0 * std::max(wall->iv, 1.0));
    if (slender > 300.0) c.notes.push_back("the wall's diagonal is slender: it rattles and sags unless drawn tight");
    if (std::atan2(tall, b.spacing) * 180.0 / kPi > 60.0) c.notes.push_back("the wall's diagonals stand steeper than 60°: more tiers");
    c.notes.push_back("the diagonals work in tension alone; of each cross the pressed one is left out");
    c.notes.push_back("the full wind stands beside the rafters' and columns' largest forces: on the safe side");
    if (b.braced == 1) c.notes.push_back("one braced bay: the purlins and rails take the wind of the far gable to it");
    if (!b.counted) c.notes.push_back("the columns of the braced bay and their anchors have this much more to carry, up and down");
    return c;
}

}  // namespace

std::optional<BracingCheck> checkBracing(const HallBracing& b) {
    auto c = bracedFor(b, false);
    if (!c || b.quake <= 0.0) return c;
    const auto shaken = bracedFor(b, true);
    if (!shaken) return std::nullopt;
    // Each bar as the worse of the two asks for it.
    c->quakeWall = shaken->wallForce, c->quakeColumn = shaken->columnMore, c->quakeDrift = shaken->drift, c->useQuakeDrift = shaken->useDrift;
    for (const BracingCheck::Drawn& each : shaken->plan)
        if (std::fabs(each.y0 - each.y1) < 1.0) c->quakeChord = std::max(c->quakeChord, std::fabs(each.force));
    for (std::size_t i = 0; i < c->bars.size(); ++i)
        if (std::fabs(shaken->bars[i].force) > std::fabs(c->bars[i].force)) c->bars[i] = shaken->bars[i];
    if (shaken->worst > c->worst) c->worst = shaken->worst, c->decides = shaken->decides;
    return c;
}

std::optional<HallBracing> designBracing(const HallBracing& given) {
    HallBracing b = given;
    const auto ordered = [](ToolboxKind kind) {
        std::vector<std::pair<double, std::string>> out;
        for (const std::string& size : toolboxSizes(kind))
            if (const auto v = toolboxSection(kind, size); v && v->area > 480.0) out.push_back({v->mass, size});
        std::sort(out.begin(), out.end());
        return out;
    };
    const auto roofs = ordered(b.roofKind), walls = ordered(b.wallKind), posts = ordered(b.postKind);
    if (roofs.empty() || walls.empty() || posts.empty()) return std::nullopt;
    std::size_t i = 0, j = 0, k = 0;
    while (true) {
        b.roofSize = roofs[i].second, b.wallSize = walls[j].second, b.postSize = posts[k].second;
        const auto c = checkBracing(b);
        if (c && c->worst <= 1.0) return b;
        bool more = false;
        const auto next = [&](std::size_t& at, const auto& all) {
            if (at + 1 < all.size()) ++at, more = true;
        };
        const auto over = [&](std::size_t bar) { return c && (c->bars[bar].use > 1.0 || c->bars[bar].useJoint > 1.0); };
        if (!c || over(0)) next(i, roofs);
        if (c && (over(1) || over(3))) next(k, posts);
        if (c && (over(2) || c->useDrift > 1.0)) next(j, walls);
        if (!more) return std::nullopt;
    }
}

}  // namespace ctrl3d::core
