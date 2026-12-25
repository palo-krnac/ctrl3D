#include "ctrl3d/core/SteelPurlin.h"

#include <algorithm>
#include <cmath>

namespace ctrl3d::core {

namespace {

constexpr double kPi = 3.14159265358979323846;

// Table 7.4a, b: cpe,1 of a duopitch roof's zones, the worse of the wind across and along.
double roofSuctionSmall(double slope, PurlinZone zone) {
    const auto at = [&](std::array<double, 4> v) {  // at 5, 15, 30, 45 degrees
        const std::array<double, 4> x = {5.0, 15.0, 30.0, 45.0};
        const double s = std::clamp(slope, 5.0, 45.0);
        for (std::size_t i = 1; i < 4; ++i)
            if (s <= x[i]) return v[i - 1] + (v[i] - v[i - 1]) * (s - x[i - 1]) / (x[i] - x[i - 1]);
        return v[3];
    };
    return zone == PurlinZone::Corner ? at({-2.5, -2.0, -1.5, -1.5}) : zone == PurlinZone::Edge ? at({-2.0, -2.0, -2.0, -2.0}) : at({-1.2, -1.2, -1.2, -1.2});
}

}  // namespace

std::optional<PurlinCheck> checkPurlin(const Purlin& given) {
    Purlin p = given;
    const auto cold = coldSection(p.kind, p.size);
    if (cold) p.spans = 1;   // from frame to frame: running on asks for the maker's own sleeves
    const auto v = toolboxSection(p.kind, p.size);
    const SteelGrade* grade = findSteelGrade(p.grade);
    const auto bolt = std::find_if(boltSizes().begin(), boltSizes().end(), [&](const BoltSize& b) { return b.name == p.bolt; });
    const auto strength = std::find_if(boltClasses().begin(), boltClasses().end(), [&](const BoltClass& b) { return b.name == p.boltClass; });
    if (!v || grade == nullptr || bolt == boltSizes().end() || strength == boltClasses().end() || p.span < 500.0 || p.pitch < 100.0 || p.slope < 0.0 || p.slope > 60.0 ||
        p.spans < 1 || p.spans > 3 || p.sagRods < 0 || p.sagRods > 3 || p.limit <= 0.0 || p.cleat < 3.0 || p.cleatWidth < 40.0) return std::nullopt;
    const auto d = rolledDimensions(p.kind, p.size);
    PurlinCheck c;
    c.cold = cold;
    const double stiff = cold ? cold->Ieff : v->Iy;
    const double slope = p.slope * kPi / 180.0, L = p.span / 1000.0, B = p.pitch / 1000.0;
    c.pressure = windPressure(p.wind, p.terrain, p.height);
    c.own = v->mass * 9.81 / 1000.0;
    c.snowOnRoof = p.rail ? 0.0 : snowShape(p.slope) * p.exposure * p.snow * std::max(p.drift, 1.0);
    // 7.2.1: between 1 and 10 m² the coefficients go by the logarithm of the area.
    const double area = std::clamp(L * B, 1.0, 10.0);
    const auto byArea = [&](double one, double ten) { return one - (one - ten) * std::log10(area); };
    double down = 0.0, up = 0.0;
    if (p.rail) {
        const double hd = p.height / p.hallSpan, ten = 0.7 + 0.1 * std::clamp((hd - 0.25) / 0.75, 0.0, 1.0);
        down = byArea(1.0, ten);
        up = p.zone == PurlinZone::Middle ? byArea(-1.1, -0.8) : byArea(-1.4, -1.2);
    } else if (p.mono) {
        // Tables 7.3a, b; F and G of cpe,1: -2.5, -2.0 on the low eaves, -2.5 to -2.8, -2.0 to -2.3 on the high ones.
        const MonoPressure across = monopitchAcross(p.slope);
        const auto along = monopitchAlong(p.slope);
        const std::size_t zone = p.zone == PurlinZone::Corner ? 0 : p.zone == PurlinZone::Edge ? 1 : 2;
        down = std::max(across.high[zone], 0.0);
        const double ten = std::min({across.low[zone], across.back[zone], zone == 0 ? std::min(along[0], along[1]) : along[zone + 1]});
        up = byArea(std::min(zone == 0 ? -2.9 : zone == 1 ? -2.5 : -1.2, ten), ten);
    } else {
        const RoofPressure across = duopitchAcross(p.slope);
        const auto along = duopitchAlong(p.slope);
        const std::size_t zone = p.zone == PurlinZone::Corner ? 0 : p.zone == PurlinZone::Edge ? 1 : 2;
        down = std::max({across.high[zone], p.zone == PurlinZone::Middle ? std::max(across.high[3], across.high[4]) : 0.0, 0.0});
        double ten = std::min(across.low[zone], along[zone]);
        if (p.zone != PurlinZone::Corner) ten = std::min(ten, across.low[4]);  // J beside the ridge
        up = byArea(std::min(roofSuctionSmall(p.slope, p.zone), ten), ten);
    }
    c.cpDown = down - p.insideSuction;
    c.cpUp = up - p.insidePressure;

    // Loads in kN/m: upright ones by the slope into the web's direction and across it.
    const double dead = p.cladding * B + c.own, snow = c.snowOnRoof * B * std::cos(slope), imposed = p.rail ? 0.0 : p.imposed * B * std::cos(slope);
    const double pushes = c.cpDown * c.pressure.qp * B, pulls = c.cpUp * c.pressure.qp * B;
    struct Mix {
        std::string name;
        double upright, wind;
        bool service;
    };
    const auto text = [](double f) {
        std::string t = std::to_string(f);
        t.erase(t.find_last_not_of('0') + 1);
        if (t.back() == '.') t.pop_back();
        return t == "1" ? std::string() : t + " ";
    };
    std::vector<Mix> mixes;
    const double gG = p.gammaG, gQ = p.gammaQ;
    for (const bool service : {false, true}) {
        const double g = service ? 1.0 : gG, low = service ? 1.0 : p.gammaGinf, q = service ? 1.0 : gQ;
        if (p.rail) {
            mixes.push_back({text(g) + "G + " + text(q) + "W+", g * dead, q * pushes, service});
            mixes.push_back({text(g) + "G + " + text(q) + "W-", g * dead, q * pulls, service});
            continue;
        }
        if (imposed > 0.0) mixes.push_back({text(g) + "G + " + text(q) + "Q", g * dead + q * imposed, 0.0, service});
        // EN 1991-1-1 Table 6.10: a man, 1 kN, in mid-span bends as much as 2 P / L over all of it.
        mixes.push_back({text(g) + "G + " + text(q) + "P", g * dead + q * 2.0 / L, 0.0, service});
        if (snow > 0.0) mixes.push_back({text(g) + "G + " + text(q) + "S + " + text(q * p.psiWind) + "W+", g * dead + q * snow, q * p.psiWind * pushes, service});
        if (p.wind > 0.0) {
            mixes.push_back({text(g) + "G + " + text(q) + "W+ + " + text(q * p.psiSnow) + "S", g * dead + q * p.psiSnow * snow, q * pushes, service});
            mixes.push_back({text(low) + "G + " + text(q) + "W-", low * dead, q * pulls, service});
        }
        if (snow <= 0.0 && p.wind <= 0.0) mixes.push_back({text(g) + "G", g * dead, 0.0, service});
    }
    // By how many spans it runs over: moments q L², shear and support q L, deflection q L⁴ / EI.
    struct Factors {
        double field, support, shear, reaction, sag, C1;
    };
    const Factors k = p.spans == 1 ? Factors{0.125, 0.0, 0.5, 1.0, 5.0 / 384.0, 1.13} : p.spans == 2 ? Factors{0.0703, 0.125, 0.625, 1.25, 1.0 / 185.0, 1.0} : Factors{0.080, 0.100, 0.600, 1.10, 1.0 / 145.0, 1.0};
    const double weak = L / (p.sagRods + 1);
    const double weakField = p.sagRods == 0 ? k.field + (p.spans > 1 ? k.support - k.field : 0.0) : p.sagRods == 1 ? 0.125 : 0.100;
    const double E = 210000.0;
    const auto decides = [&](double use, const char* what) {
        if (use > c.worst) c.worst = use, c.decides = what;
    };
    for (const Mix& mix : mixes) {
        PurlinCase one;
        one.name = mix.name;
        one.qz = p.rail ? mix.wind : mix.upright * std::cos(slope) + mix.wind;
        one.qy = p.rail ? mix.upright : mix.upright * std::sin(slope);
        if (mix.service) {
            const double sagZ = k.sag * std::fabs(one.qz) * std::pow(p.span, 4.0) / (E * stiff);
            if (sagZ > c.deflection) c.deflection = sagZ, c.deflectionCase = one.name;
            continue;
        }
        one.field = k.field * one.qz * L * L;
        one.support = k.support * one.qz * L * L;
        one.across = weakField * std::fabs(one.qy) * weak * weak;
        one.shear = k.shear * std::fabs(one.qz) * L;
        one.reaction = k.reaction * one.qz * L;
        one.reactionAcross = p.sagRods > 0 ? 1.1 * std::fabs(one.qy) * weak : k.reaction * std::fabs(one.qy) * L;
        // The flange on the cladding is pressed in the field when the load presses, over the
        // support when it pulls; the other one is held by the sag rods and the cleats alone.
        const double free = weak * 1000.0;
        if (cold) {
            const auto u = coldUse(p.kind, p.size, p.span, free, one.qz, p.held);
            if (!u) return std::nullopt;
            one.cold = *u, one.use = u->worst;
            one.member.fy = kColdYield, one.member.sectionClass = 4;
            one.member.McRdY = cold->Weff * kColdYield / 1e6;
            one.member.MbRd = u->worst > 0.0 ? std::min(one.member.McRdY, std::fabs(one.field) / u->worst) : one.member.McRdY;
            one.member.VplRd = cold->Vb;
            one.member.worst = u->worst;
            if (c.cases.empty() || one.use > c.cases[static_cast<std::size_t>(c.worstCase)].use) c.worstCase = static_cast<int>(c.cases.size());
            decides(one.use, "the section and its buckling");
            c.cases.push_back(std::move(one));
            continue;
        }
        MemberLoads loads;
        loads.N = p.axial;
        loads.Mz = one.across;
        loads.LcrY = p.span;
        loads.LcrZ = p.held ? 0.0 : free;
        if (p.axial > 0.0 && p.held) loads.LcrZ = free;  // as a post it is held by nothing else
        const bool presses = one.qz >= 0.0;
        double worst = -1.0;
        for (const bool atSupport : {false, true}) {
            if (atSupport && k.support == 0.0) continue;
            loads.My = std::fabs(atSupport ? one.support : one.field);
            loads.Vz = atSupport ? one.shear : 0.0;
            const bool claddingSide = presses != atSupport;
            loads.LcrLT = claddingSide && p.held ? 0.0 : atSupport ? std::min(free, 0.25 * p.span) : free;
            loads.C1 = p.sagRods > 0 || atSupport ? 1.0 : k.C1;
            loads.loadLevel = claddingSide && !p.held ? 1 : 0;
            const auto m = checkMember(p.kind, p.size, p.grade, loads);
            if (!m) return std::nullopt;
            if (m->worst > worst) worst = m->worst, one.member = *m;
        }
        one.use = worst;
        if (c.cases.empty() || one.use > c.cases[static_cast<std::size_t>(c.worstCase)].use) c.worstCase = static_cast<int>(c.cases.size());
        decides(one.use, "the section and its buckling");
        c.cases.push_back(std::move(one));
    }
    c.useDeflection = c.deflection / (p.span / p.limit);
    decides(c.useDeflection, "the deflection");

    // --- The cleat: two bolts one over the other through the web -------------------------------
    const double h = d ? d->h : std::sqrt(12.0 * v->Iy / v->area), tw = d ? d->tw : 4.0;
    double R = 0.0, T = 0.0;
    for (const PurlinCase& each : c.cases) {
        const double pull = std::hypot(each.reaction, each.reactionAcross);
        if (pull > std::hypot(R, T)) R = std::fabs(each.reaction), T = each.reactionAcross;
    }
    double mostAcross = 0.0;
    for (const PurlinCase& each : c.cases) mostAcross = std::max(mostAcross, each.reactionAcross);
    // R lies along the web: the bolts in shear; T across it: the cleat bends, a bolt pulls.
    const double fu = cold ? std::min(grade->fu, kColdUltimate) : grade->fu, d0 = bolt->d0, plateT = std::min(tw, p.cleat);
    const double alphaV = p.boltClass == "10.9" || p.boltClass == "4.8" || p.boltClass == "5.8" || p.boltClass == "6.8" ? 0.5 : 0.6;
    c.boltForce = R / 2.0;
    c.bolts = alphaV * strength->fub * bolt->As / 1.25 / 1000.0;
    const double e1 = 1.5 * d0, ab = std::min({e1 / (3.0 * d0), strength->fub / fu, 1.0}), k1 = std::min(2.8 * 1.5 - 1.7, 2.5);
    c.bearing = k1 * ab * fu * bolt->d * plateT / 1.25 / 1000.0;
    if (cold) {
        // EN 1993-1-3 Table 8.4 in its thin web, EN 1993-1-8 in the cleat.
        const double kt = cold->t <= 1.25 ? (0.8 * cold->t + 1.5) / 2.5 : 1.0, web = 2.5 * std::min(1.0, e1 / (3.0 * bolt->d)) * kt * kColdUltimate * bolt->d * cold->t / 1.25 / 1000.0;
        c.bearing = std::min(web, k1 * std::min({e1 / (3.0 * d0), strength->fub / grade->fu, 1.0}) * grade->fu * bolt->d * p.cleat / 1.25 / 1000.0);
    }
    c.useBolts = c.boltForce / c.bolts;
    c.useBearing = c.boltForce / c.bearing;
    c.cleatMoment = mostAcross * h / 2.0 / 1000.0;
    c.cleatBending = p.cleatWidth * p.cleat * p.cleat / 6.0 * grade->fy40 / 1e6;
    c.useCleat = c.cleatMoment / c.cleatBending;
    // Its two fillets along the frame: the moment as a couple between them, the pull and the shear.
    const double fvw = fu / (std::sqrt(3.0) * (p.grade == "S235" ? 0.8 : p.grade == "S275" ? 0.85 : p.grade == "S355" ? 0.9 : 1.0) * 1.25);
    c.welds = p.weld * fvw / 1000.0;
    const double perWeld = c.cleatMoment * 1e3 / (p.cleat + p.weld) / p.cleatWidth + std::hypot(R, mostAcross) / (2.0 * p.cleatWidth);
    c.useWelds = perWeld / c.welds;
    decides(c.useBolts, "the cleat's bolts in shear");
    decides(c.useBearing, "bearing on the web or the cleat");
    decides(c.useCleat, "the cleat bent across");
    decides(c.useWelds, "the cleat's welds");

    if (cold) {
        c.notes.push_back("a cold-formed purlin of the general run in S350GD+Z, 275 g/m² of zinc; a maker's own section goes by the maker's tables");
        c.notes.push_back("what goes down the slope is taken by the sheets into the ridge, the cleats or the sag rods");
        if (given.spans > 1) c.notes.push_back("a cold-formed purlin is taken from frame to frame: one that runs on needs the maker's sleeves or laps");
    }
    if (p.held) c.notes.push_back("the cladding has to be of a kind that holds: a trapezoidal sheet screwed in every trough; standing seams and glass do not");
    if (p.held && !p.rail && !cold) c.notes.push_back("under suction the free flange is held by the sag rods and the cleats alone; the cladding's help against twisting is not counted");
    if (p.sagRods > 0 && !p.rail) c.notes.push_back("the sag rods have to end in the ridge or a strut there: their pull goes over it to the other side");
    if (p.spans == 3) c.notes.push_back("running on over three spans or more, all loaded; the splices off the supports take the moment there");
    if (p.axial > 0.0) c.notes.push_back("as a post of the bracing it is taken pinned at the frames, buckling between them and between the sag rods");
    if (p.kind == ToolboxKind::Channel || p.kind == ToolboxKind::ChannelN) c.notes.push_back("a channel's load beside its shear centre twists it: the cladding and the cleats have to hold it");
    return c;
}

std::optional<Purlin> designPurlin(const Purlin& given) {
    Purlin p = given;
    std::vector<std::pair<double, std::string>> sizes;
    for (const std::string& size : toolboxSizes(p.kind))
        if (const auto v = toolboxSection(p.kind, size)) sizes.push_back({v->mass, size});
    std::sort(sizes.begin(), sizes.end());
    for (const auto& [mass, size] : sizes) {
        p.size = size;
        for (const auto& [bolt, cleat] : std::vector<std::pair<const char*, double>>{{"M12", 6.0}, {"M12", 8.0}, {"M12", 10.0}, {"M16", 10.0}, {"M16", 12.0}, {"M16", 15.0}, {"M20", 20.0}}) {
            p.bolt = bolt;
            p.cleat = cleat;
            p.weld = std::max(3.0, std::ceil(0.45 * cleat));
            const auto c = checkPurlin(p);
            if (!c) continue;
            if (c->worst <= 1.0) return p;
            if (c->cases[static_cast<std::size_t>(c->worstCase)].use > 1.0 || c->useDeflection > 1.0) break;  // the section itself
        }
    }
    return std::nullopt;
}

}  // namespace ctrl3d::core
