#include <algorithm>
#include <cmath>

#include "ctrl3d/core/SteelHall.h"

namespace ctrl3d::core {

std::optional<MezzanineCheck> checkMezzanine(const SteelHall& h, const HallCheck& hall) {
    const HallMezzanine& m = h.mezzanine;
    const PortalFrame& f = h.frame;
    MezzanineCheck c;
    const auto decides = [&](double use, const std::string& what) { if (use > c.worst) c.worst = use, c.decides = what; };
    const auto no = [&](const char* why) { return c.refuses = why, c.worst = 99.0, c; };
    c.as = m.platform, c.as.foot.reset(), c.as.quake = f.quake;
    // Its columns stand on the floor's level with their grout under it, as the hall's.
    const double grout = ColumnBase{}.grout;
    c.as.height = m.platform.height + grout;
    const auto p = checkPlatform(c.as);
    if (!p) return std::nullopt;
    c.platform = *p;
    decides(p->worst, "the mezzanine: " + p->decides);
    const auto col = rolledDimensions(c.as.columnKind, c.as.column), main = rolledDimensions(c.as.mainKind, c.as.main), hallCol = rolledDimensions(f.columnKind, f.columnSize);
    if (!col || !main || !hallCol) return std::nullopt;
    // --- Its feet: pressed; pushed sideways at the braced ones, both ways ---
    const double N = p->columnForce, more = p->braceMore, H = std::max(p->sideForce, p->endForce);
    std::vector<std::array<double, 4>> feet = {{0.0, N + more, 0.0, H}, {H, N + more, 0.0, 0.0}, {H, std::min(0.0, 0.25 * N - more), 0.0, 0.0}};
    if (p->quakeWeight > 0.0) {
        // One diagonal brings its force to one foot; all of one way with 0.3 of the other.
        const double E = std::max(p->quakeSide, p->quakeEnd);
        for (const auto& [x, z] : {std::pair{E, 0.3 * E}, std::pair{0.3 * E, E}})
            for (const double down : {p->quakeColumn + p->quakeMore, std::min(0.0, p->quakeLeast - p->quakeMore)}) feet.push_back({x, down, 0.0, z});
    }
    c.useBase = designBase(c.base, c.as.columnKind, c.as.column, c.as.grade, false, feet);
    decides(c.useBase, "the mezzanine's bases");
    if (c.useBase >= 99.0) return c;
    if (h.foundations) {
        Footing ft;
        ft.base = c.base, ft.loads = feet, ft.soil = h.soil;
        ft.depth = std::max(500.0, std::ceil((c.base.hef + 150.0) / 50.0) * 50.0);
        ft.tied = ft.held = h.floor.on && h.tied, ft.tieDepth = ft.tied ? h.floor.thickness / 2.0 : 0.0;
        c.footing = designFooting(ft);
        if (c.footing) c.block = *checkFooting(*c.footing), c.base = c.block.base;
        decides(c.footing ? c.block.worst : 99.0, "the mezzanine's foundations");
    }
    c.as.foot = c.base;
    // --- Where it stands: its blocks clear of the hall's ---
    const double wide = c.footing ? c.footing->length : 600.0, deep = c.footing ? c.footing->width : 600.0, own = std::max(wide, deep) / 2.0;
    const auto up = [](double v) { return std::ceil(v / 50.0) * 50.0; };
    c.across = up(std::max(hallCol->h / 2.0 + 350.0, (hall.columnFooting ? hall.columnFooting->length / 2.0 : 0.0) + own + 50.0));
    c.along = up(std::max(600.0, (hall.postFooting ? hall.postFooting->length / 2.0 : hall.columnFooting ? hall.columnFooting->width / 2.0 : 0.0) + own + 150.0));
    const double most = f.aisles > 1 ? f.span - (hall.innerFooting ? hall.innerFooting->length / 2.0 : 0.0) - own - 50.0 : f.width() - c.across;
    if (c.across + m.platform.width > most) return no("the mezzanine is too wide for the hall beside its columns' blocks");
    // --- Its headroom ---
    const double floor = m.platform.height, x0 = c.across - 200.0, x1 = c.across + m.platform.width + 200.0;
    const auto roofOver = [&](double x) { return rafterUnderside(f, m.where == 1 ? x : f.width() - x); };
    c.under = floor - 30.0 - main->h, c.over = std::min(roofOver(x0), roofOver(x1)) - floor;
    if (f.crane.height > 0.0 && floor + 1100.0 > f.crane.height - 500.0) return no("the crane runs into the mezzanine: a lower one or none");
    if (c.under < 2100.0) return no("the mezzanine leaves less than 2100 mm under its beams: a higher one");
    if (c.over < 2100.0) return no("the mezzanine leaves less than 2100 mm under the hall's rafters: a lower one");
    // --- The stairs at its open end ---
    const auto last = rolledDimensions(c.as.joistKind, c.as.joist);
    c.end = platformBeside(c.as, c.platform) - last->b / 2.0 - (m.stairs ? kStairsPlate : 0.0);
    double run = 0.0;
    c.steel = c.platform.mass;
    if (m.stairs) {
        c.steps = m.steps;
        c.steps.rise = floor, c.steps.landing = 0.0, c.steps.topArm = last->b / 2.0 + kStairsPlate, c.steps.concrete = h.floor.concrete;
        c.stairs = checkStairs(c.steps);
        const auto s = rolledDimensions(c.steps.kind, c.steps.size);
        if (!c.stairs || !s) return std::nullopt;
        run = c.stairs->run;
        c.as.stairs = stairsHead(c.steps, *c.stairs);
        decides(c.stairs->worst, "the mezzanine's stairs");
        // They end on its last joist, which carries half of a field of the floor.
        const double W = m.platform.width / 1000.0, off = std::max(0.0, (W - c.steps.width / 1000.0) / 2.0);
        c.useEnd = (c.platform.joistMoment / 2.0 + c.stairs->reaction * off) / std::max(c.platform.joist.MbRd, 1e-9);
        decides(c.useEnd, "the mezzanine's joist with the stairs on it");
        if (c.steps.width / 2.0 + s->b + 60.0 > m.platform.width / 2.0 - col->b / 2.0) return no("the mezzanine is too narrow for its stairs between two columns");
        if (c.as.braced) {
            // Over the crossed angles of its end.
            const double slope = std::atan2(c.stairs->riser, c.stairs->going), low = floor - c.end * std::tan(slope) + 20.0 - s->h / std::cos(slope);
            const double cross = 260.0 - grout + c.platform.braceTall * (0.5 + (c.steps.width / 2.0 + 80.0) / m.platform.width) + 70.0;
            if (low < cross) return no("the mezzanine's stairs run into the bracing of its end: a wider one");
        }
        c.steel += 2.0 * (c.stairs->flight + 300.0) / 1000.0 * toolboxSection(c.steps.kind, c.steps.size)->mass;
    }
    // --- Its sway and the hall's in an earthquake: clear of each other (EN 1998-1 4.4.2.7) ---
    if (c.platform.quakeWeight > 0.0) {
        c.apart = c.across - hallCol->h / 2.0 - std::max(main->b, col->h) / 2.0;
        c.needed = std::hypot(c.platform.quakeDrift, hall.frame.quakeDrift) / (f.quake.importance >= 2 ? 0.4 : 0.5);
        decides(c.needed / std::max(c.apart, 1.0), "the mezzanine sways against the hall's columns");
    }
    if (c.along + m.platform.length + run + 800.0 > f.hallLength() - (hall.postFooting ? hall.postFooting->length / 2.0 : 0.0)) return no("the mezzanine with its stairs is longer than the hall");
    return c;
}

std::optional<HallMezzanine> designMezzanine(const HallMezzanine& given) {
    HallMezzanine out = given;
    out.platform.height += ColumnBase{}.grout;
    if (given.stairs) {
        out.steps.rise = given.platform.height, out.steps.landing = 0.0;
        const auto steps = designStairs(out.steps);
        if (!steps) return std::nullopt;
        out.steps = *steps;
    }
    const auto found = designPlatform(out.platform);
    if (!found) return std::nullopt;
    out.platform = *found;
    if (given.stairs) {
        // Deeper joists where the last one with the stairs on it asks for them, the main beams no lower than they are.
        const auto stairs = checkStairs(out.steps);
        const double off = std::max(0.0, (given.platform.width - out.steps.width) / 2000.0);
        const auto heavier = [](ToolboxKind kind, std::string& size) {
            const double now = toolboxSection(kind, size)->mass;
            std::string next;
            double least = 1e9;
            for (const std::string& each : toolboxSizes(kind))
                if (const auto v = toolboxSection(kind, each); v && v->mass > now && v->mass < least) least = v->mass, next = each;
            if (next.empty()) return false;
            size = next;
            return true;
        };
        for (int i = 0; i < 40; ++i) {
            const auto c = checkPlatform(out.platform);
            if (!c) return std::nullopt;
            SteelPlatform& p = out.platform;
            if ((c->joistMoment / 2.0 + stairs->reaction * off) / c->joist.MbRd > 1.0) {
                if (!heavier(p.joistKind, p.joist)) return std::nullopt;
            } else if (rolledDimensions(p.joistKind, p.joist)->h > rolledDimensions(p.mainKind, p.main)->h || std::max(c->useJoistFin, c->useMainFin) > 1.0 || c->main.worst > 1.0) {
                if (!heavier(p.mainKind, p.main)) return std::nullopt;
            } else if (c->column.worst > 1.0) {
                if (!heavier(p.columnKind, p.column)) return std::nullopt;
            } else {
                break;
            }
        }
    }
    out.platform.height = given.platform.height;
    return out;
}

}  // namespace ctrl3d::core
