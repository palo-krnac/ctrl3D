#include "ctrl3d/core/SteelHall.h"

#include <algorithm>
#include <cmath>

namespace ctrl3d::core {

namespace {
constexpr double kPi = 3.14159265358979323846;
}

SteelHall hallTogether(const SteelHall& given, const PortalCheck* c) {
    SteelHall h = given;
    const PortalFrame& f = h.frame;
    const double ridge = f.eaves + f.span / 2.0 * std::tan(f.slope * kPi / 180.0);
    for (Purlin* p : {&h.purlin, &h.rail}) {
        p->rail = p == &h.rail;
        p->span = f.spacing;
        p->slope = f.slope;
        p->snow = f.snow, p->exposure = f.exposure, p->imposed = f.imposed;
        p->wind = f.wind, p->terrain = f.terrain, p->height = ridge, p->hallSpan = f.span;
        p->insidePressure = f.insidePressure, p->insideSuction = f.insideSuction;
        p->spans = 1;  // each from frame to frame
    }
    h.purlin.pitch = f.purlins;
    h.rail.pitch = h.railPitch;
    if (c != nullptr && c->purlinsAt.size() > 1) h.purlin.pitch = c->purlinsAt[1] - c->purlinsAt[0];
    HallBracing& b = h.bracing;
    b.span = f.span, b.eaves = f.eaves, b.slope = f.slope, b.spacing = f.spacing, b.bays = f.bays;
    b.braced = std::clamp(b.braced, 1, f.bays);
    b.wind = f.wind, b.terrain = f.terrain;
    if (c != nullptr && c->refuses.empty()) {
        b.rafterMoment = c->rafter.M;
        b.rafterAxial = std::max(c->rafter.N, 0.0);
        b.columnAxial = std::max(c->column.N, 1.0);
    }
    if (const auto d = rolledDimensions(f.rafterKind, f.rafterSize)) b.rafterHeight = d->h;
    return h;
}

std::optional<HallCheck> checkHall(const SteelHall& given) {
    HallCheck out;
    const auto frame = checkPortal(given.frame);
    if (!frame) return std::nullopt;
    out.frame = *frame;
    const SteelHall h = hallTogether(given, &out.frame);
    const auto purlin = checkPurlin(h.purlin), rail = checkPurlin(h.rail);
    const auto bracing = checkBracing(h.bracing);
    if (!purlin || !rail || !bracing || h.railPitch < 300.0) return std::nullopt;
    out.purlin = *purlin, out.rail = *rail, out.bracing = *bracing;
    out.joints = portalJoints(h.frame, out.frame);
    // From 300 over the base to under the eaves.
    const double top = h.frame.eaves - 250.0, low = 300.0;
    const int spaces = std::max(1, static_cast<int>(std::ceil((top - low) / h.railPitch - 1e-6)));
    for (int i = 0; i <= spaces; ++i) out.railsAt.push_back(low + (top - low) * i / spaces);
    const auto decides = [&](double use, const std::string& what) { if (use > out.worst) out.worst = use, out.decides = what; };
    decides(out.frame.worst, "the frame");
    decides(out.joints.useCorner, "the corner");
    decides(out.joints.useRidge, "the ridge");
    decides(out.joints.useBase, "the base");
    decides(out.purlin.worst, "the purlins");
    decides(out.rail.worst, "the rails");
    decides(out.bracing.worst, "the bracing");
    const auto mass = [](ToolboxKind kind, const std::string& size) { return toolboxSection(kind, size)->mass; };
    const double length = h.frame.bays * h.frame.spacing / 1000.0;
    out.steel = out.frame.ownWeight / 9.81 * 1000.0 * (h.frame.bays + 1) + 2.0 * static_cast<double>(out.frame.purlinsAt.size()) * length * mass(h.purlin.kind, h.purlin.size) +
                2.0 * static_cast<double>(out.railsAt.size()) * length * mass(h.rail.kind, h.rail.size);
    const HallBracing& b = h.bracing;
    out.steel += b.braced * (2.0 * b.panels * out.bracing.bars[0].length / 1000.0 * mass(b.roofKind, b.roofSize) + 4.0 * b.tiers * out.bracing.bars[2].length / 1000.0 * mass(b.wallKind, b.wallSize) +
                             (b.panels + 1) * b.spacing / 1000.0 * mass(b.postKind, b.postSize));
    return out;
}

std::optional<SteelHall> designHall(const SteelHall& given) {
    SteelHall h = given;
    const auto frame = designPortal(h.frame);
    if (!frame) return std::nullopt;
    h.frame = *frame;
    auto c = checkPortal(h.frame);
    // The joints may ask for a deeper haunch than the members do.
    for (int i = 0; i < 6 && c; ++i) {
        const PortalJoints j = portalJoints(h.frame, *c);
        if (j.useCorner <= 1.0 && j.useRidge <= 1.0) break;
        if (j.useCorner > 1.0) h.frame.haunchDepth += 50.0, h.frame.haunchLength = std::max(h.frame.haunchLength, 1.5 * h.frame.haunchDepth);
        if (j.useRidge > 1.0) h.frame.ridgeDepth += 100.0, h.frame.ridgeLength = std::max(h.frame.ridgeLength, 3.0 * h.frame.ridgeDepth);
        c = checkPortal(h.frame);
    }
    if (!c) return std::nullopt;
    h = hallTogether(h, &*c);
    const auto purlin = designPurlin(h.purlin), rail = designPurlin(h.rail);
    const auto bracing = designBracing(h.bracing);
    if (!purlin || !rail || !bracing) return std::nullopt;
    h.purlin = *purlin, h.rail = *rail, h.bracing = *bracing;
    const auto whole = checkHall(h);
    return whole && whole->worst <= 1.0 ? std::optional<SteelHall>(h) : std::nullopt;
}

}  // namespace ctrl3d::core
