#include "ctrl3d/core/SteelAccess.h"

#include <algorithm>
#include <cmath>

namespace ctrl3d::core {

namespace {

constexpr double kPi = 3.14159265358979323846, kE = 210000.0;

const BoltSize* sizeOf(const std::string& name) {
    const auto at = std::find_if(boltSizes().begin(), boltSizes().end(), [&](const BoltSize& b) { return b.name == name; });
    return at == boltSizes().end() ? nullptr : &*at;
}
const BoltClass* classOf(const std::string& name) {
    const auto at = std::find_if(boltClasses().begin(), boltClasses().end(), [&](const BoltClass& b) { return b.name == name; });
    return at == boltClasses().end() ? nullptr : &*at;
}
std::vector<std::string> byMass(ToolboxKind kind) {
    std::vector<std::pair<double, std::string>> all;
    for (const std::string& size : toolboxSizes(kind))
        if (const auto v = toolboxSection(kind, size)) all.push_back({v->mass, size});
    std::sort(all.begin(), all.end());
    std::vector<std::string> out;
    for (auto& [mass, size] : all) out.push_back(std::move(size));
    return out;
}

}  // namespace

// --- The beam on a wall -------------------------------------------------------------------------

FinPlateJoint finOf(const WallPlate& p) {
    FinPlateJoint j;
    j.size = p.bolt, j.boltClass = p.boltClass, j.plateGrade = j.beamGrade = p.grade;
    j.beamKind = p.beamKind, j.beamSize = p.beamSize;
    j.bolts = p.bolts, j.p1 = p.p1, j.tp = p.fin, j.a = p.finWeld, j.z = p.line;
    const BoltSize* b = sizeOf(p.bolt);
    const double edge = b != nullptr ? std::ceil(1.7 * b->d0 / 5.0) * 5.0 : 40.0;
    j.e1 = j.e2 = j.e2b = edge;
    j.shear = p.shear, j.axial = p.pull;
    return j;
}

std::optional<WallPlateCheck> checkWallPlate(const WallPlate& p) {
    const BoltSize* size = sizeOf(p.anchor);
    const BoltClass* cls = classOf(p.anchorClass);
    const SteelGrade* grade = findSteelGrade(p.grade);
    const auto concrete = std::find_if(concreteClasses().begin(), concreteClasses().end(), [&](const auto& each) { return each.first == p.concrete; });
    const auto fin = checkFinPlate(finOf(p));
    if (size == nullptr || cls == nullptr || grade == nullptr || concrete == concreteClasses().end() || !fin || p.rows < 2 || p.rows > 5 || p.pitch < 3.0 * size->d || p.gauge < 3.0 * size->d ||
        p.width < p.gauge + 2.4 * size->d0 || p.tp < 5.0 || p.hef < 40.0 || p.shear < 0.0) return std::nullopt;
    WallPlateCheck c;
    c.fin = fin;
    const double d = size->d, fck = concrete->second, fuk = cls->fub, fyk = cls->fyb;
    const double edge = std::ceil(1.8 * size->d0 / 5.0) * 5.0;
    const double finHeight = (p.bolts - 1) * p.p1 + 2.0 * finOf(p).e1;
    c.height = std::max((p.rows - 1) * p.pitch + 2.0 * edge, finHeight + 20.0);
    const double over = (c.height - (p.rows - 1) * p.pitch) / 2.0;    // the top row from the plate's top
    c.arm = p.line + p.tp;
    c.moment = p.shear * c.arm / 1000.0;
    // The plate turns about the pressed strip at its foot; the rows above it pull as their distance.
    const double fcd = 0.85 * fck / 1.5;
    std::vector<double> level;             // of each row over the plate's foot
    for (int i = 0; i < p.rows; ++i) level.push_back(c.height - over - i * p.pitch);
    double zone = 0.1 * c.height;
    for (int round = 0; round < 60; ++round) {
        c.pulls.assign(level.size(), 0.0);
        double sum = 0.0;
        for (const double y : level) sum += std::pow(std::max(y - zone / 2.0, 0.0), 2.0);
        // The moment about the pressed strip's middle, the pull along the beam in the plate's middle.
        const double M = c.moment * 1000.0 + p.pull * (c.height / 2.0 - zone / 2.0);   // kN·mm
        double pulled = 0.0;
        for (std::size_t i = 0; i < level.size(); ++i) {
            c.pulls[i] = std::max(0.0, M) * std::max(level[i] - zone / 2.0, 0.0) / sum / 2.0;
            pulled += 2.0 * c.pulls[i];
        }
        const double press = std::max(pulled - p.pull, 0.0);
        const double next = std::clamp(press * 1000.0 / (p.width * fcd), 2.0, 0.5 * c.height);
        c.usePress = press * 1000.0 / (p.width * 0.5 * c.height * fcd);
        if (std::fabs(next - zone) < 1e-6) break;
        zone = (zone + next) / 2.0;
    }
    if (p.pull > 0.0 && c.moment <= 1e-9)
        for (double& each : c.pulls) each = p.pull / (2.0 * p.rows);
    c.pressed = zone;
    // --- EN 1992-4, as at a column's base ------------------------------------------------------------
    const double gMs = std::max(1.2 / (fyk / fuk), 1.4), gMc = 1.5;
    c.NRds = size->As * fuk / gMs / 1000.0;
    const double dh = p.head > 0.0 ? p.head : 1.7 * d, Ah = kPi / 4.0 * (dh * dh - d * d);
    c.NRdp = (p.cracked ? 7.5 : 10.5) * Ah * fck / gMc / 1000.0;
    const double hef = p.hef, ccr = 1.5 * hef, scr = 3.0 * hef, far = 1e9;
    const double side = p.side > 0.0 ? p.side : far, below = p.below > 0.0 ? p.below : far;
    const double N0 = (p.cracked ? 8.9 : 12.7) * std::sqrt(fck) * std::pow(hef, 1.5) / 1000.0;
    std::vector<std::pair<double, double>> pulledRows;   // level, force
    for (std::size_t i = 0; i < level.size(); ++i)
        if (c.pulls[i] > 1e-6) pulledRows.push_back({level[i], c.pulls[i]});
    c.NEd = *std::max_element(c.pulls.begin(), c.pulls.end());
    double psiEc = 1.0, high = ccr, low = ccr, tall = 0.0;
    if (pulledRows.empty()) pulledRows.push_back({level.front(), 0.0});
    for (std::size_t i = 1; i < pulledRows.size(); ++i) tall += std::min(pulledRows[i - 1].first - pulledRows[i].first, scr);
    low = std::min(ccr, pulledRows.back().first - level.back() + below);
    double weighted = 0.0, middle = 0.0;
    for (const auto& [y, force] : pulledRows) {
        c.NEdg += 2.0 * force;
        weighted += 2.0 * force * y;
        middle += y / static_cast<double>(pulledRows.size());
    }
    if (c.NEdg > 0.0) psiEc = 1.0 / (1.0 + 2.0 * std::fabs(weighted / c.NEdg - middle) / scr);
    const double wide = 2.0 * std::min(ccr, side) + std::min(p.gauge, scr);
    const double psiS = std::min(1.0, 0.7 + 0.3 * std::min(side, below) / ccr), psiRe = hef >= 100.0 ? 1.0 : 0.5 + hef / 200.0;
    c.NRdc = N0 * (high + tall + low) * wide / (scr * scr) * psiS * psiRe * psiEc / gMc;
    const double gMsV = (fuk <= 800.0 && fyk / fuk <= 0.8) ? std::max(1.0 / (fyk / fuk), 1.25) : 1.5;
    c.VRds = (fuk <= 500.0 ? 0.6 : 0.5) * size->As * fuk / gMsV / 1000.0;
    c.VEd = p.shear / (2.0 * p.rows);
    const double allTall = ccr + (p.rows - 1) * std::min(p.pitch, scr) + std::min(ccr, below);
    c.VRdcp = 2.0 * N0 * allTall * wide / (scr * scr) * psiS * psiRe / gMc;
    if (p.below > 0.0) {
        const double c1 = p.below, lf = std::min(hef, 12.0 * d), hw = p.wall;
        const double alpha = 0.1 * std::sqrt(lf / c1), beta = 0.1 * std::pow(d / c1, 0.2);
        const double V0 = (p.cracked ? 1.7 : 2.4) * std::pow(d, alpha) * std::pow(lf, beta) * std::sqrt(fck) * std::pow(c1, 1.5) / 1000.0;
        const double across = 2.0 * std::min(side, 1.5 * c1) + std::min(p.gauge, 3.0 * c1);
        c.VRdc = V0 * across * std::min(1.5 * c1, hw) / (4.5 * c1 * c1) * std::min(0.7 + 0.3 * side / (1.5 * c1), 1.0) * std::max(std::sqrt(1.5 * c1 / hw), 1.0) / gMc;
    }
    c.useSteelN = c.NEd / c.NRds;
    c.usePull = c.NEd / c.NRdp;
    c.useCone = c.NEdg / c.NRdc;
    c.useSteelV = c.VEd / c.VRds;
    c.usePry = p.shear / c.VRdcp;
    // The lowest row goes to the edge first and takes its share alone.
    c.useEdge = c.VRdc > 0.0 ? p.shear / p.rows / c.VRdc : 0.0;
    c.useBothSteel = c.useSteelN * c.useSteelN + c.useSteelV * c.useSteelV;
    c.useBoth = std::pow(std::max(c.usePull, c.useCone), 1.5) + std::pow(std::max(c.usePry, c.useEdge), 1.5);
    // --- The plate, bent by the top row about the fin and over the pressed foot ----------------------------
    const double fy = p.tp <= 40.0 ? grade->fy40 : grade->fy80;
    const double acrossArm = std::max(p.gauge / 2.0 - p.fin / 2.0 - 0.8 * p.finWeld * std::sqrt(2.0), 1.0);
    const double strip = std::min(2.0 * acrossArm + 1.25 * (p.width - p.gauge) / 2.0, over + p.pitch / 2.0);   // of one anchor (Tab. 6.6)
    c.plateMoment = c.NEd * acrossArm / 1000.0;
    c.plateRd = strip * p.tp * p.tp / 4.0 * fy / 1e6;
    c.usePlate = c.plateMoment / c.plateRd;
    const auto decides = [&](double use, const std::string& what) { if (use > c.worst) c.worst = use, c.decides = what; };
    decides(fin->use, "the fin plate");
    decides(c.useSteelN, "anchor steel in tension");
    decides(c.usePull, "pull-out");
    decides(c.useCone, "concrete cone");
    decides(c.useSteelV, "anchor steel in shear");
    decides(c.usePry, "pry-out");
    decides(c.useEdge, "concrete edge");
    decides(c.useBothSteel, "steel, tension and shear");
    decides(c.useBoth, "concrete, tension and shear");
    decides(c.usePlate, "the plate in bending");
    decides(c.usePress, "the concrete pressed under the plate");
    if (p.wall < p.hef + 2.0 * d + 25.0) {
        c.worst = std::max(c.worst, 1.01);
        c.notes.push_back("the wall is too thin for the anchors: hef, the head and the cover");
    }
    if (p.pull < 0.0) c.notes.push_back("a push along the beam goes straight into the wall: only its shear is in the anchors");
    c.notes.push_back("anchors cast in with heads; drilled ones go by their maker's approval (ETA)");
    c.notes.push_back("the plate is taken stiff, flat on the wall without grout; with grout the anchors bend as well");
    c.notes.push_back("EN 1992-4: splitting is taken as prevented by the reinforcement; no supplementary reinforcement counted");
    return c;
}

// --- Stairs -------------------------------------------------------------------------------------

std::optional<StairsCheck> checkStairs(const SteelStairs& s) {
    const auto v = toolboxSection(s.kind, s.size), post = toolboxSection(s.postKind, s.postSize), rail = toolboxSection(ToolboxKind::RoundTube, s.railSize);
    const SteelGrade* grade = findSteelGrade(s.grade);
    if (!v || !post || !rail || grade == nullptr || s.rise < 300.0 || s.width < 300.0 || s.angle < 15.0 || s.angle > 60.0 || s.landing < 0.0 || s.barHeight < 10.0 || s.barThick < 1.0 || s.barPitch < 5.0 ||
        s.railing < 500.0 || s.posts < 200.0 || s.steps < 0 || s.going < 0.0 || s.limit <= 0.0) return std::nullopt;
    StairsCheck c;
    // The steps: h and g along the angle asked for with 2h + g near 630.
    const double t = std::tan(s.angle * kPi / 180.0), best = s.going > 0.0 ? s.going * t : 630.0 * t / (1.0 + 2.0 * t);
    c.steps = s.steps > 0 ? s.steps : std::max(2, static_cast<int>(std::lround(s.rise / best)));
    c.riser = s.rise / c.steps;
    c.going = s.going > 0.0 ? s.going : std::round(std::clamp(630.0 - 2.0 * c.riser, 150.0, 400.0) / 5.0) * 5.0;
    c.stride = 2.0 * c.riser + c.going;
    c.angle = std::atan2(c.riser, c.going) * 180.0 / kPi;
    c.run = (c.steps - 1) * c.going;       // the top step is the floor itself
    const double rad = c.angle * kPi / 180.0;
    c.flight = c.run / std::cos(rad);
    c.span = c.run + s.landing;
    const auto rule = [&](const char* name, double value, bool kept, const std::string& limit, const char* clause) { c.rules.push_back({name, limit, value, kept, clause}); };
    if (s.publicUse) {
        rule("riser", c.riser, c.riser <= 180.0, "\xE2\x89\xA4 180", "");
        rule("2h + g", c.stride, c.stride >= 600.0 && c.stride <= 650.0, "600 - 650", "");
        rule("clear width", s.width, s.width >= 1100.0, "\xE2\x89\xA5 1100", "");
        rule("steps in one flight", c.steps, c.steps <= 18, "\xE2\x89\xA4 18", "");
        rule("railing's height", s.railing, s.railing >= 1000.0, "\xE2\x89\xA5 1000", "");
    } else {
        rule("riser", c.riser, c.riser <= 225.0, "\xE2\x89\xA4 225", "EN ISO 14122-3");
        rule("2h + g", c.stride, c.stride >= 600.0 && c.stride <= 660.0, "600 - 660", "EN ISO 14122-3");
        rule("angle", c.angle, c.angle > 20.0 && c.angle <= 45.0, "20 - 45", "EN ISO 14122-1");
        rule("clear width", s.width, s.width >= 600.0, "\xE2\x89\xA5 600", "EN ISO 14122-3");
        rule("height of one flight", s.rise, s.rise <= 4000.0, "\xE2\x89\xA4 4000", "EN ISO 14122-3");
        rule("railing's height", s.railing, s.railing >= 1100.0, "\xE2\x89\xA5 1100", "EN ISO 14122-3");
    }
    const double postsOn = c.flight + s.landing;
    c.railPosts = std::max(2, static_cast<int>(std::ceil(postsOn / s.posts)) + 1);
    c.postSpacing = postsOn / (c.railPosts - 1);
    rule("between the posts", c.postSpacing, c.postSpacing <= 1500.0, "\xE2\x89\xA4 1500", s.publicUse ? "" : "EN ISO 14122-3");

    // --- A stringer: a simple beam with a bend, over the plan ----------------------------------------------
    const double bars = 1000.0 / s.barPitch, grating = (bars * s.barHeight * s.barThick * 1000.0 + 1000.0 / 38.1 * 30.0 * 1000.0) * 7.85e-9 * 9.81;   // kN/m²
    const double slopeShare = c.run / std::max(c.span, 1.0);
    c.dead = v->mass * 9.81 / 1000.0 * (slopeShare / std::cos(rad) + 1.0 - slopeShare) + grating * 1.15 * s.width / 2000.0 +
             2.0 * rail->mass * 9.81 / 1000.0 / std::cos(rad) + post->mass * s.railing / 1000.0 * 9.81 / 1000.0 / (c.postSpacing / 1000.0);
    const double q = s.gammaG * c.dead + s.gammaQ * s.load * s.width / 2000.0, L = c.span / 1000.0;
    c.my = q * L * L / 8.0;
    c.v = q * L / 2.0;
    c.n = c.v * std::sin(rad);
    c.reaction = c.v;
    // The railing's push twists the stringer; the treads' bolts take it over the pair of them.
    const auto m = checkMember(s.kind, s.size, s.grade, {.My = c.my, .Vz = c.v});
    if (!m) return std::nullopt;
    c.stringer = *m;
    const double use = std::fabs(c.my) / m->McRdY + c.n / m->NplRd;
    c.sag = 5.0 / 384.0 * (c.dead + s.load * s.width / 2000.0) * std::pow(c.span, 4.0) / (kE * v->Iy);
    c.useSag = c.sag / (c.span / s.limit);
    // --- A tread: the bars under a footprint of 200 mm; the point load, or the whole surface ----------------
    {
        const double fy = 235.0, W = s.barThick * s.barHeight * s.barHeight / 6.0, I = W * s.barHeight / 2.0;
        const double under = std::min(200.0, c.going) / s.barPitch, all = c.going / s.barPitch, w = s.width;
        const double Mp = s.gammaQ * s.point * 1000.0 * (w - 100.0) / 4.0 / under, Mq = s.gammaQ * s.load * c.going * w * w / 8.0 / 1000.0 / all;
        c.treadUse = std::max(Mp, Mq) / (W * fy);
        c.treadSag = std::max(s.point * 1000.0 * std::pow(w, 3.0) / (48.0 * kE * I * under), 5.0 / 384.0 * s.load / 1000.0 * c.going * std::pow(w, 4.0) / (kE * I * all));
        c.treadSagUse = c.treadSag / std::min(w / 300.0, 4.0 * w / 300.0);
    }
    // --- The railing: each post a cantilever from the stringer --------------------------------------------------
    {
        const double depth = [&] {
            const auto d = rolledDimensions(s.kind, s.size);
            return d ? d->h : std::sqrt(12.0 * v->Iy / v->area);
        }();
        const double F = s.push * c.postSpacing / 1000.0, h = s.railing;
        c.postMoment = s.gammaQ * F * h / 1000.0;
        const auto pm = checkMember(s.postKind, s.postSize, s.grade, {.My = c.postMoment, .Vz = s.gammaQ * F});
        const auto rm = checkMember(ToolboxKind::RoundTube, s.railSize, s.grade, {.My = s.gammaQ * s.push * std::pow(c.postSpacing / 1000.0, 2.0) / 8.0});
        if (!pm || !rm) return std::nullopt;
        c.usePost = pm->worst;
        c.useRail = rm->worst;
        c.postMove = F * 1000.0 * std::pow(h, 3.0) / (3.0 * kE * post->Iy);
        c.usePostMove = c.postMove / 30.0;
        // Two M12 one over the other through the stringer's web.
        const double apart = std::max(depth - 80.0, 50.0);
        c.postBolt = c.postMoment * 1000.0 / apart + s.gammaQ * F / 2.0;
        c.usePostBolt = c.postBolt / (0.9 * 800.0 * 84.3 / 1.25 / 1000.0);
    }
    // --- Its plates at the foot and at the top -----------------------------------------------------------------
    {
        // The push on the handrail along the flight goes into the two ends: across, and as a pair up and down on the stringers.
        const double across = s.gammaQ * s.push * c.flight / 1000.0 / 2.0, pair = across * s.railing / (s.width + 60.0);
        const double least = c.dead * L / 2.0;              // what holds it down
        c.footShear = std::hypot(across / 2.0, 0.1 * c.reaction), c.footPull = std::max(0.0, pair - 0.9 * least);
        c.topShear = std::hypot(c.reaction + pair, across / 2.0);
        const double fck = std::max(20.0, std::atof(s.concrete.c_str() + 1));
        for (const auto& [size, As, hef] : {std::tuple{"M12", 84.3, 70.0}, std::tuple{"M16", 157.0, 100.0}}) {
            c.fixing = size, c.embedded = hef;
            // EN 1992-4 7.2.1.4 in cracked concrete, 60 mm between the two; steel 5.8 in shear; the pry-out twice the cone.
            c.footConeRd = 7.7 * std::sqrt(fck) * std::pow(hef, 1.5) / 1000.0 / 1.5 * (3.0 * hef + 60.0) / (3.0 * hef);
            const double steel = 2.0 * 0.6 * 500.0 * As / 1000.0 / 1.25;
            c.useFoot = std::max({c.footPull / c.footConeRd, c.footShear / steel, c.footShear / (2.0 * c.footConeRd), (c.footPull / c.footConeRd + c.footShear / std::min(steel, 2.0 * c.footConeRd)) / 1.2});
            c.topPull = c.reaction * s.topArm / 50.0;
            const double shearRd = 0.6 * 800.0 * As / 1.25 / 1000.0, pullRd = 0.9 * 800.0 * As / 1.25 / 1000.0;
            c.useTop = std::max(c.topPull / pullRd, c.topShear / 2.0 / shearRd + c.topPull / (1.4 * pullRd));
            if (std::max(c.useFoot, c.useTop) <= 1.0) break;
        }
    }
    // The end of a tread, its back lower edge square to the slope.
    const double treadDeep = (c.going + 20.0) * std::sin(rad) + s.barHeight * std::cos(rad);
    const double deep = rolledDimensions(s.kind, s.size) ? rolledDimensions(s.kind, s.size)->h : 0.0;
    if (deep > 0.0 && deep < treadDeep) c.notes.push_back("the stringers do not cover the treads' ends: they stand out " + std::to_string(static_cast<int>(std::ceil(treadDeep - deep))) + " mm under them");
    const auto decides = [&](double each, const char* what) { if (each > c.worst) c.worst = each, c.decides = what; };
    decides(use, "the stringer in bending");
    c.stringer.useBendingY = use;
    decides(m->useShear, "the stringer in shear");
    decides(c.useSag, "the stringer's deflection");
    decides(c.treadUse, "a tread's bars");
    decides(c.treadSagUse, "a tread's deflection");
    decides(c.usePost, "a railing's post");
    decides(c.usePostMove, "the handrail's give");
    decides(c.usePostBolt, "a post's bolts");
    decides(c.useRail, "the handrail");
    decides(c.useFoot, "the anchors at its foot");
    decides(c.useTop, "the bolts at its top");
    for (const auto& each : c.rules)
        if (!each.kept) decides(1.01, "a rule for safe steps");
    c.notes.push_back("the stringers are held sideways by the treads bolted to both; the first and the last tread are bolted to brackets");
    if (s.landing > 0.0) c.notes.push_back("the landing hangs on the same stringers, bent at the knee: a full strength weld there");
    if (!s.publicUse) c.notes.push_back("a stair to machinery (EN ISO 14122-3); a building's way out goes by the building rules of the country");
    else c.notes.push_back("the steps' limits are common ones of building rules: the country's own decide");
    c.notes.push_back("headroom of 2300 mm over the steps, a knee rail and a toe plate of 100 mm on the landing are to be kept");
    return c;
}

std::optional<StairsHead> stairsHead(const SteelStairs& s, const StairsCheck& c) {
    const auto d = rolledDimensions(s.kind, s.size);
    if (!d || s.landing > 100.0) return std::nullopt;
    const bool channel = s.kind == ToolboxKind::Channel || s.kind == ToolboxKind::ChannelN;
    const double half = s.width / 2.0, deep = d->h / std::cos(c.angle * kPi / 180.0), top = 20.0;
    return StairsHead{half, half + d->b, half + (channel ? (d->tw + d->b) / 2.0 : d->b / 2.0 + d->tw / 2.0 + d->r + 12.0), deep / 2.0 - top - 25.0, deep / 2.0 - top + 25.0, c.fixing, 10.0};
}

std::optional<SteelStairs> designStairs(const SteelStairs& given) {
    SteelStairs s = given;
    for (const std::string& size : byMass(s.kind)) {
        const auto d = rolledDimensions(s.kind, size);
        if (d && d->h < 120.0) continue;
        s.size = size;
        const auto c = checkStairs(s);
        if (!c) return std::nullopt;
        // The treads' ends need a stringer as deep as a step square to the slope.
        const double slope = c->angle * kPi / 180.0;
        if (d && d->h < (c->going + 20.0) * std::sin(slope) + s.barHeight * std::cos(slope)) continue;
        if (std::max({c->stringer.useBendingY, c->stringer.useShear, c->useSag}) <= 1.0) break;
    }
    for (const double high : {25.0, 30.0, 35.0, 40.0, 50.0}) {
        s.barHeight = high;
        s.barThick = high > 35.0 ? 4.0 : 3.0;
        const auto c = checkStairs(s);
        if (c && c->treadUse <= 1.0 && c->treadSagUse <= 1.0) break;
    }
    for (const std::string& size : byMass(s.postKind)) {
        const auto v = toolboxSection(s.postKind, size);
        if (v->iy < 13.0) continue;        // nothing thinner is a post
        s.postSize = size;
        const auto c = checkStairs(s);
        if (c && std::max({c->usePost, c->usePostMove}) <= 1.0) break;
    }
    const auto c = checkStairs(s);
    return c && c->worst <= 1.0 ? std::optional<SteelStairs>(s) : std::nullopt;
}

// --- A platform ---------------------------------------------------------------------------------

namespace {

// The fin plate that carries this shear, from two bolts up.
double findFin(FinPlateJoint& j, double depth) {
    double least = 99.0;
    FinPlateJoint best = j;
    const BoltSize* b = sizeOf(j.size);
    const double p = std::ceil(3.0 * b->d0 / 5.0) * 5.0, e = std::ceil(1.7 * b->d0 / 5.0) * 5.0;
    // As the bolts like it; then as near one another as they may be, for a low beam's notched end.
    const double pTight = std::ceil(2.2 * b->d0 / 5.0) * 5.0, eTight = std::ceil(1.2 * b->d0 / 5.0) * 5.0;
    for (const bool tight : {false, true})
    for (int n = 2; n <= 8; ++n) {
        for (const double tp : {8.0, 10.0, 12.0}) {
            j.bolts = n;
            j.tp = tp;
            j.p1 = tight ? pTight : p, j.e1 = tight ? eTight : e, j.e2 = j.e2b = e;
            j.z = e + 10.0;
            j.a = std::ceil(0.5 * tp);
            if ((n - 1) * j.p1 + 2.0 * j.e1 > depth) break;
            const auto c = checkFinPlate(j);
            if (!c || (c->girder && !c->girder->clash.empty())) continue;
            if (c->use < least) least = c->use, best = j;
            if (c->use <= 1.0) return c->use;
        }
    }
    j = best;
    return least;
}

}  // namespace

double platformBeside(const SteelPlatform& p, const PlatformCheck& c) {
    return rolledDimensions(p.columnKind, p.column)->h / 2.0 + c.mainFin.z + c.mainFin.e2 + rolledDimensions(p.joistKind, p.joist)->b / 2.0 + 25.0;
}

std::optional<PlatformCheck> checkPlatform(const SteelPlatform& p) {
    const auto joist = toolboxSection(p.joistKind, p.joist), main = toolboxSection(p.mainKind, p.main), column = toolboxSection(p.columnKind, p.column);
    const auto jd = rolledDimensions(p.joistKind, p.joist), md = rolledDimensions(p.mainKind, p.main);
    if (!joist || !main || !column || !jd || !md || findSteelGrade(p.grade) == nullptr || sizeOf(p.bolt) == nullptr || classOf(p.boltClass) == nullptr || p.length < 1000.0 || p.width < 500.0 ||
        p.height < 500.0 || p.bays < 1 || p.bays > 20 || p.joists < 200.0 || p.limit <= 0.0) return std::nullopt;
    PlatformCheck c;
    const double bay = p.length / p.bays;
    const int spaces = std::max(1, static_cast<int>(std::ceil(bay / p.joists - 1e-9)));
    c.joists = spaces + 1;
    c.pitch = bay / spaces;
    const double W = p.width / 1000.0, B = bay / 1000.0, a = c.pitch / 1000.0, g = 9.81 / 1000.0;
    const double qk = p.floor * a + joist->mass * g, q = p.gammaG * qk + p.gammaQ * p.load * a;
    c.joistMoment = std::max(q * W * W / 8.0, p.gammaG * qk * W * W / 8.0 + p.gammaQ * p.point * W / 4.0);
    c.joistShear = std::max(q * W / 2.0, p.gammaG * qk * W / 2.0 + p.gammaQ * p.point);
    const auto jm = checkMember(p.joistKind, p.joist, p.grade, {.My = c.joistMoment, .Vz = c.joistShear, .LcrLT = p.width, .C1 = 1.13, .loadLevel = 1});
    // The mains carry the joists as an even load: near enough from three spaces on, safe with two.
    const double edge = (p.floor * W / 2.0 + joist->mass * g * W / 2.0 / a + main->mass * g), Q = p.gammaG * edge + p.gammaQ * p.load * W / 2.0;
    const double uneven = spaces == 2 ? 2.0 : spaces == 1 ? 1.0 : 1.0 + 1.0 / (spaces * spaces);
    c.mainMoment = Q * B * B / 8.0 * (spaces == 2 ? 1.0 : uneven) * 1.0;
    c.mainShear = Q * B / 2.0;
    const auto mm = checkMember(p.mainKind, p.main, p.grade, {.My = c.mainMoment, .Vz = c.mainShear, .LcrLT = c.pitch, .C1 = 1.0});
    c.columnForce = c.mainShear * (p.bays > 1 ? 2.0 : 1.0) + p.gammaG * column->mass * g * p.height / 1000.0;
    // What pushes sideways: a leaning of 1/200 and a tenth of the load for what is pulled along it.
    c.sideForce = 0.1 * p.gammaQ * p.load * W * B / 2.0;
    if (p.braced) {
        // Each long side in one bay, and each end: half of all that pushes that way.
        const double all = 0.1 * p.gammaQ * p.load * W * p.length / 1000.0 + (p.gammaG * p.floor + p.gammaQ * p.load) * W * p.length / 1000.0 / 200.0;
        c.sideForce = c.endForce = all / 2.0;
        c.braceTall = p.height - 30.0 - md->h - 150.0 - 260.0;
        if (c.braceTall < 500.0) return std::nullopt;
        HallBracing& b = c.bracing;
        b.roofKind = b.wallKind = ToolboxKind::EqualAngle, b.roofSize = b.wallSize = p.brace, b.grade = p.grade, b.bolt = "M16", b.boltClass = p.boltClass;
        if (!toolboxSection(b.wallKind, p.brace)) return std::nullopt;
        const double side = std::hypot(bay, c.braceTall), end = std::hypot(p.width, c.braceTall);
        c.sideBrace = pulledBar(b, "Side's diagonal", true, side, c.sideForce * side / bay);
        c.endBrace = pulledBar(b, "End's diagonal", false, end, c.endForce * end / p.width);
        c.braceMore = std::max(c.sideForce * c.braceTall / bay, c.endForce * c.braceTall / p.width);
        if (p.quake.ground > 0.0) {
            // 4.3.3.2 on one mass, the floor's: each way two crosses, of each the bar that is pulled.
            const QuakeSpectrum spectrum = quakeSpectrum(p.quake);
            const double plan = W * p.length / 1000.0, steel = p.bays * (spaces * p.width + p.width / p.bays) / 1000.0 * joist->mass + 2.0 * p.length / 1000.0 * main->mass + (p.bays + 1) * p.height / 1000.0 * column->mass;
            c.quakeWeight = (p.floor + p.quakeLoad * p.load) * plan + steel * g;
            const double area = toolboxSection(b.wallKind, p.brace)->area;
            const auto pushed = [&](double level, double long1, double& period, double& force) {
                const double stiff = 2.0 * kE * area * level * level / (long1 * long1 * long1);     // N/mm
                period = 2.0 * kPi * std::sqrt(c.quakeWeight * 1000.0 / 9810.0 / stiff);
                force = 1.3 * spectrum.design(period) * c.quakeWeight / 2.0;                        // 4.3.3.2.4: 1 + 0.6 x / L at its edge
                return (p.quake.importance >= 2 ? 0.4 : 0.5) * spectrum.q * 2.0 * force * 1000.0 / stiff;
            };
            c.quakeDrift = std::max(pushed(bay, side, c.periodSide, c.quakeSide), pushed(p.width, end, c.periodEnd, c.quakeEnd));
            c.useQuakeDrift = c.quakeDrift / (0.0075 * p.height);
            // 4.3.3.5.1: all of one way with 0.3 of the other.
            const double one = c.quakeSide * c.braceTall / bay, two = c.quakeEnd * c.braceTall / p.width;
            c.quakeMore = std::max(one + 0.3 * two, two + 0.3 * one);
            const double field = W / 2.0 * B * (p.bays > 1 ? 1.0 : 0.5), own = steel * g / (2.0 * (p.bays + 1));
            c.quakeColumn = (p.floor + p.quakeLoad * p.load) * field + own;
            c.quakeLeast = p.floor * W / 2.0 * B * 0.5 + own;           // at its corner, the floor empty
            if (c.quakeSide > c.sideForce) c.sideBrace = pulledBar(b, "Side's diagonal", true, side, c.quakeSide * side / bay);
            if (c.quakeEnd > c.endForce) c.endBrace = pulledBar(b, "End's diagonal", false, end, c.quakeEnd * end / p.width);
        }
    }
    const auto columnBy = [&](double N, double onFin) { return checkMember(p.columnKind, p.column, p.grade, {.N = N, .My = onFin * 0.1, .LcrY = p.height, .LcrZ = p.height, .LcrLT = p.height, .C1 = 1.77}); };
    const auto cm = columnBy(c.columnForce + c.braceMore, c.columnForce);
    if (!jm || !mm || !cm) return std::nullopt;
    c.joist = *jm, c.main = *mm, c.column = *cm;
    if (c.quakeWeight > 0.0)
        if (const auto shaken = columnBy(c.quakeColumn + c.quakeMore, c.quakeColumn); shaken && shaken->worst > c.column.worst) c.column = *shaken;
    c.joistSag = 5.0 / 384.0 * (qk + p.load * a) * std::pow(p.width, 4.0) / (kE * joist->Iy);
    c.mainSag = 5.0 / 384.0 * (edge + p.load * W / 2.0) * std::pow(bay, 4.0) / (kE * main->Iy);
    c.useJoistSag = c.joistSag / (p.width / p.limit);
    c.useMainSag = c.mainSag / (bay / p.limit);
    c.floorHz = 18.0 / std::sqrt(5.0 / 384.0 * (qk + 0.3 * p.load * a) * std::pow(p.width, 4.0) / (kE * joist->Iy) + 5.0 / 384.0 * (edge + 0.3 * p.load * W / 2.0) * std::pow(bay, 4.0) / (kE * main->Iy));
    // The joists level with the mains on fins across their webs; the mains on the columns' flanges.
    const auto fin = [&](ToolboxKind kind, const std::string& size, const RolledDimensions& d, double shear, bool onMain) {
        FinPlateJoint j;
        if (onMain) j.girder.on = true, j.girder.kind = p.mainKind, j.girder.size = p.main, j.girder.grade = p.grade;
        j.size = p.bolt, j.boltClass = p.boltClass, j.plateGrade = j.beamGrade = p.grade;
        j.beamKind = kind, j.beamSize = size, j.shear = shear;
        const double use = findFin(j, d.h - 2.0 * d.tf - 2.0 * d.r);
        return std::pair{j, use};
    };
    std::tie(c.joistFin, c.useJoistFin) = fin(p.joistKind, p.joist, *jd, c.joistShear, true);
    std::tie(c.mainFin, c.useMainFin) = fin(p.mainKind, p.main, *md, c.mainShear, false);
    c.mass = p.bays * (spaces * p.width + p.width / p.bays) / 1000.0 * joist->mass + 2.0 * p.length / 1000.0 * main->mass + 2.0 * (p.bays + 1) * p.height / 1000.0 * column->mass;
    const auto decides = [&](double use, const char* what) { if (use > c.worst) c.worst = use, c.decides = what; };
    decides(c.joist.worst, "a joist");
    decides(c.useJoistSag, "a joist's deflection");
    decides(c.main.worst, "a main beam");
    decides(c.useMainSag, "a main beam's deflection");
    decides(c.column.worst, "a column");
    decides(c.useJoistFin, "a joist's joint");
    decides(c.useMainFin, "a main beam's joint");
    if (p.braced) decides(std::max({c.sideBrace.use, c.sideBrace.useJoint, c.endBrace.use, c.endBrace.useJoint}), "the bracing");
    if (c.quakeWeight > 0.0) decides(c.useQuakeDrift, "its sway in an earthquake");
    if (c.floorHz < 4.0) c.notes.push_back("the floor swings under 4 Hz: steps are felt on it");
    if (p.braced) c.notes.push_back("the bracing's diagonals work in tension alone; it takes a leaning of 1/200 and a tenth of the load sideways");
    else c.notes.push_back("the platform is braced both ways, or held by the building: its columns do not sway; the sideways force is given for that");
    c.notes.push_back("the joists' top flanges are free between the main beams; a grating clipped on does not hold them");
    c.notes.push_back("the beams hang on the columns with 100 mm of eccentricity");
    return c;
}

std::optional<SteelPlatform> designPlatform(const SteelPlatform& given) {
    SteelPlatform p = given;
    const auto joists = byMass(p.joistKind), mains = byMass(p.mainKind), columns = byMass(p.columnKind);
    std::size_t i = 0, j = 0, k = 0;
    std::vector<std::pair<double, std::string>> angles;
    for (const std::string& size : toolboxSizes(ToolboxKind::EqualAngle))
        if (const auto v = toolboxSection(ToolboxKind::EqualAngle, size); v && v->area > 470.0) angles.push_back({v->mass, size});
    std::sort(angles.begin(), angles.end());
    std::size_t l = 0;
    while (i < joists.size() && j < mains.size() && k < columns.size() && l < angles.size()) {
        if (p.braced) p.brace = angles[l].second;
        p.joist = joists[i], p.main = mains[j], p.column = columns[k];
        const auto c = checkPlatform(p);
        if (!c) return std::nullopt;
        if (c->worst <= 1.0) {
            // The joists come level into the mains: no deeper than they are.
            if (rolledDimensions(p.joistKind, p.joist)->h <= rolledDimensions(p.mainKind, p.main)->h) return p;
            ++j;
            continue;
        }
        // A joist's fin on a main beam no deeper than it is finds no room there: a deeper main beam, not a joist.
        const bool deeper = rolledDimensions(p.joistKind, p.joist)->h > rolledDimensions(p.mainKind, p.main)->h - 1.0;
        const bool joist = std::max(c->joist.worst, c->useJoistSag) > 1.0;
        if (joist || (c->useJoistFin > 1.0 && !deeper)) ++i;
        if (std::max({c->main.worst, c->useMainSag, c->useMainFin}) > 1.0 || (c->useJoistFin > 1.0 && deeper && !joist)) ++j;
        if (c->column.worst > 1.0) ++k;
        if (p.braced && std::max({c->sideBrace.use, c->sideBrace.useJoint, c->endBrace.use, c->endBrace.useJoint}) > 1.0) ++l;
    }
    return std::nullopt;
}

}  // namespace ctrl3d::core
