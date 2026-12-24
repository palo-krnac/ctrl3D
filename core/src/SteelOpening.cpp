#include "ctrl3d/core/SteelOpening.h"

#include <algorithm>
#include <cmath>

namespace ctrl3d::core {

std::optional<OpeningCheck> checkOpening(const HallOpening& o, const HallOpenings& all, const Purlin& rail, const PurlinCheck& checked) {
    const auto v = toolboxSection(ToolboxKind::Channel, all.jamb);
    const auto d = rolledDimensions(ToolboxKind::Channel, all.jamb);
    const auto railSection = toolboxSection(rail.kind, rail.size);
    const SteelGrade* grade = findSteelGrade(all.grade);
    if (!v || !d || !railSection || grade == nullptr || o.width < 300.0 || o.high - o.low < 300.0 || o.to <= o.high || o.span <= o.width || checked.cases.empty()) return std::nullopt;
    OpeningCheck c;
    double most = 0.0;
    for (const PurlinCase& each : checked.cases) most = std::max(most, std::fabs(each.qz));
    c.wind = most / (rail.pitch / 1000.0);
    // Each jamb: half of the opening and half of the rails that stop at it.
    const double beside = (o.span - o.width) / 2.0, L = o.to - o.from;
    c.jambLoad = c.wind * (o.width + beside) / 2.0 / 1000.0;
    c.M = c.jambLoad * L * L / 8e6;
    c.V = c.jambLoad * L / 2000.0;
    const double leaf = all.leaf * o.width / 1000.0 * (o.high - o.low) / 1000.0;
    c.N = 1.35 * (leaf / 2.0 + v->mass * 9.81 / 1000.0 * L / 1000.0);
    const auto jamb = checkMember(ToolboxKind::Channel, all.jamb, all.grade, {.N = c.N, .My = c.M, .Vz = c.V, .LcrY = L, .LcrZ = L, .LcrLT = L, .C1 = 1.13});
    if (!jamb) return std::nullopt;
    c.jamb = *jamb;
    c.sag = 5.0 / 384.0 * c.jambLoad / 1.5 * std::pow(L, 4.0) / (210000.0 * v->Iy);
    c.useSag = c.sag / (L / 200.0);
    // Over it: half of the leaf's height with half of the way to the next rail; the sheets and a leaf
    // that hangs from it across its weak way.
    const double W = o.width / 1000.0, strip = std::min((o.high - o.low) / 2.0, o.width / 2.0) / 1000.0 + (o.to - o.high) / 2000.0;
    c.headerMoment = c.wind * strip * W * W / 8.0;
    c.headerAcross = 1.35 * (v->mass * 9.81 / 1000.0 + rail.cladding * (o.to - o.high) / 1000.0 + (o.kind == OpeningKind::Window ? 0.0 : all.leaf * (o.high - o.low) / 1000.0)) * W * W / 8.0;
    const auto header = checkMember(ToolboxKind::Channel, all.jamb, all.grade, {.My = c.headerMoment, .Mz = c.headerAcross, .Vz = c.wind * strip * W / 2.0, .LcrLT = o.width, .C1 = 1.13});
    if (!header) return std::nullopt;
    c.header = *header;
    // The rail that runs through has the jambs' ends on it, as far from the frames as they stand.
    const double S = o.span / 1000.0, a = beside / 1000.0;
    c.railMoment = most * S * S / 8.0 + c.V * a;
    const PurlinCase& w = checked.cases[static_cast<std::size_t>(checked.worstCase)];
    c.railRd = w.member.MbRd > 0.0 ? w.member.MbRd : w.member.McRdY;
    c.useRail = c.railRd > 0.0 ? c.railMoment / c.railRd : 99.0;
    // Two M12 8.8 at each end of a jamb, by shear and bearing in the thinnest part.
    c.boltForce = c.V / 2.0;
    const double t = std::min(d->tw, 8.0);
    c.boltRd = std::min(0.6 * 800.0 * 84.3 / 1.25, 2.5 * 0.6 * grade->fu * 12.0 * t / 1.25) / 1000.0;
    c.useBolt = c.boltForce / c.boltRd;
    const auto decides = [&](double use, const char* what) { if (use > c.worst) c.worst = use, c.decides = what; };
    decides(c.jamb.worst, "the jambs");
    decides(c.useSag, "the jambs' deflection");
    decides(c.header.worst, "the beam over the opening");
    decides(c.useRail, "the rail that takes the jambs");
    decides(c.useBolt, "the jambs' bolts");
    return c;
}

}  // namespace ctrl3d::core
