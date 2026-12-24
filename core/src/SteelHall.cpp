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

double rafterUnderside(const PortalFrame& f, double x) {
    const auto d = rolledDimensions(f.rafterKind, f.rafterSize), col = rolledDimensions(f.columnKind, f.columnSize);
    if (!d || !col) return 0.0;
    const double slope = f.slope * kPi / 180.0, at = std::min(x, f.span - x), fromFace = at - col->h / 2.0, fromRidge = f.span / 2.0 - at;
    double haunch = 0.0;   // square to the rafter
    if (f.haunchDepth > 0.0 && f.haunchLength > 0.0) haunch = std::max(haunch, f.haunchDepth * (1.0 - fromFace / std::cos(slope) / f.haunchLength));
    if (f.ridgeDepth > 0.0 && f.ridgeLength > 0.0) haunch = std::max(haunch, f.ridgeDepth * (1.0 - fromRidge / std::cos(slope) / f.ridgeLength));
    return f.eaves + at * std::tan(slope) - (d->h / 2.0 + haunch) / std::cos(slope);
}

namespace {

// Frames and bracing by turns: the bracing takes the rafters' forces, the frames what it gives back.
bool agree(const SteelHall& given, HallCheck& out) {
    SteelHall h = given;
    h.bracing.counted = true;
    double column = given.frame.bracedColumn, chord = given.frame.bracedRafter;
    for (out.rounds = 1; out.rounds <= 8; ++out.rounds) {
        h.frame.bracedColumn = column, h.frame.bracedRafter = chord;
        const auto frame = checkPortal(h.frame);
        if (!frame) return false;
        out.frame = *frame;
        out.together = hallTogether(h, &out.frame);
        const auto bracing = checkBracing(out.together.bracing);
        if (!bracing) return false;
        out.bracing = *bracing;
        double most = 0.0;
        for (const BracingCheck::Drawn& each : bracing->plan)
            if (std::fabs(each.y0 - each.y1) < 1.0) most = std::max(most, std::fabs(each.force));
        const double nextColumn = bracing->columnMore / h.bracing.gammaQ, nextChord = most / h.bracing.gammaQ;
        const bool settled = std::fabs(nextColumn - column) < 0.005 * std::max(nextColumn, 1.0) && std::fabs(nextChord - chord) < 0.005 * std::max(nextChord, 1.0);
        if (settled || !frame->refuses.empty()) return true;
        column = nextColumn, chord = nextChord;
    }
    return true;
}

// Where the posts of the left half stand: evenly, but clear of the haunches.
std::vector<GablePost> postsOf(const SteelHall& h, double& widest) {
    const PortalFrame& f = h.frame;
    std::vector<GablePost> out;
    const int n = h.gablePosts;
    widest = f.span;
    if (n < 2) return out;
    const auto col = rolledDimensions(f.columnKind, f.columnSize);
    const double cos = std::cos(f.slope * kPi / 180.0);
    const double low = f.haunchDepth > 0.0 ? col->h / 2.0 + f.haunchLength * cos + 250.0 : 0.0, high = f.span / 2.0 - (f.ridgeDepth > 0.0 ? f.ridgeLength * cos : 0.0) - 250.0;
    std::vector<double> at = {0.0};
    for (int i = 1; i <= n / 2; ++i) at.push_back(std::clamp(f.span * i / (n + 1.0), std::min(low, high), high));
    at.push_back(f.span - at.back());
    widest = 0.0;
    for (std::size_t i = 0; i + 1 < at.size(); ++i) widest = std::max(widest, at[i + 1] - at[i]);
    const double ridge = f.eaves + f.span / 2.0 * std::tan(f.slope * kPi / 180.0);
    for (std::size_t i = 1; i + 1 < at.size(); ++i) {
        GablePost p = h.post;
        p.from = at[i];
        p.width = (at[i + 1] - at[i - 1]) / 2.0;
        p.length = rafterUnderside(f, at[i]);
        p.hallLength = f.bays * f.spacing, p.hallSpan = f.span, p.height = ridge;
        p.wind = f.wind, p.terrain = f.terrain, p.insidePressure = f.insidePressure, p.insideSuction = f.insideSuction;
        p.cladding = f.wall, p.railPitch = h.railPitch;
        out.push_back(p);
    }
    return out;
}

int postsFor(const PortalFrame& f) {   // so that the gable's rails span no more than the walls' do
    int n = 2;
    while (n < 20 && f.span / (n + 1) > 1.05 * f.spacing) n += 2;
    return n;
}

FlyBrace flyOf(const SteelHall& h, double height, double pressed) {
    FlyBrace b = h.fly;
    b.rise = std::max(height - 60.0, 60.0);
    b.pressed = pressed;
    b.purlinSpan = h.frame.spacing;
    return b;
}
double most(const std::vector<double>& all) { return all.empty() ? 0.0 : *std::max_element(all.begin(), all.end()); }

}  // namespace

std::optional<HallCheck> checkHall(const SteelHall& given) {
    HallCheck out;
    const auto col = rolledDimensions(given.frame.columnKind, given.frame.columnSize), raf = rolledDimensions(given.frame.rafterKind, given.frame.rafterSize);
    if (!col || !raf || given.gablePosts < 0 || given.gablePosts > 20 || given.gablePosts % 2 != 0 || given.railPitch < 300.0) return std::nullopt;
    if (!agree(given, out)) return std::nullopt;
    const SteelHall& h = out.together;
    const auto purlin = checkPurlin(h.purlin), rail = checkPurlin(h.rail);
    if (!purlin || !rail) return std::nullopt;
    out.purlin = *purlin, out.rail = *rail;
    out.joints = portalJoints(h.frame, out.frame);
    // From 300 over the base to under the eaves, and one wherever the column's inside flange is held.
    const double top = h.frame.eaves - 250.0;
    std::vector<double> fixed = {300.0};
    if (!out.frame.holdsColumn.empty())
        for (std::size_t i = 1; i < out.frame.holdsColumn.size(); ++i) {
            // The last one under the corner's end plate.
            const double y = out.frame.holdsColumn[i] - (i + 1 == out.frame.holdsColumn.size() ? 130.0 : 0.0);
            if (y > fixed.back() + 250.0 && y < top - 150.0) out.railHolds.push_back(0), fixed.push_back(y);
        }
    fixed.push_back(top);
    for (std::size_t i = 0; i + 1 < fixed.size(); ++i) {
        const int spaces = std::max(1, static_cast<int>(std::ceil((fixed[i + 1] - fixed[i]) / h.railPitch - 1e-6)));
        if (i > 0) out.railHolds[i - 1] = static_cast<int>(out.railsAt.size());
        for (int k = 0; k < spaces; ++k) out.railsAt.push_back(fixed[i] + (fixed[i + 1] - fixed[i]) * k / spaces);
    }
    out.railsAt.push_back(top);
    const auto decides = [&](double use, const std::string& what) { if (use > out.worst) out.worst = use, out.decides = what; };
    decides(out.frame.worst, "the frame");
    decides(out.joints.useCorner, "the corner");
    decides(out.joints.useRidge, "the ridge");
    decides(out.joints.useBase, "the base");
    decides(out.purlin.worst, "the purlins");
    decides(out.rail.worst, "the rails");
    decides(out.bracing.worst, "the bracing");
    // --- The gables ---------------------------------------------------------------------------------
    out.posts = postsOf(h, out.gableSpan);
    double postMetres = 0.0;
    for (const GablePost& p : out.posts) {
        const auto c = checkGablePost(p);
        if (!c) return std::nullopt;
        if (c->worst >= out.post.worst) out.post = *c;
        postMetres += p.length / 1000.0;
    }
    if (!out.posts.empty()) {
        decides(out.post.worst, "the gable's posts");
        if (out.gableSpan > h.frame.spacing + 1.0) {
            Purlin wide = h.rail;
            wide.span = out.gableSpan;
            const auto c = checkPurlin(wide);
            if (!c) return std::nullopt;
            out.gableRail = *c;
            decides(c->worst, "the gable's rails");
        }
    }
    // --- The fly braces -----------------------------------------------------------------------------
    if (out.frame.refuses.empty()) {
        const auto one = checkFlyBrace(flyOf(h, raf->h, most(out.frame.flyForce))), two = checkFlyBrace(flyOf(h, col->h, most(out.frame.holdForce)));
        if (!one || !two) return std::nullopt;
        if (!out.frame.flyAt.empty()) {
            out.flyRafter = *one;
            const PurlinCase& w = out.purlin.cases[static_cast<std::size_t>(out.purlin.worstCase)];
            out.usePurlinFly = w.use + (w.member.McRdY > 0.0 ? one->purlinMoment / w.member.McRdY : 0.0);
            decides(one->worst, "the fly braces");
            decides(out.usePurlinFly, "the purlins");
        }
        if (!out.railHolds.empty()) out.flyColumn = *two, decides(two->worst, "the fly braces");
    }
    const auto mass = [](ToolboxKind kind, const std::string& size) { return toolboxSection(kind, size)->mass; };
    const double length = h.frame.bays * h.frame.spacing / 1000.0;
    out.steel = out.frame.ownWeight / 9.81 * 1000.0 * (h.frame.bays + 1) + 2.0 * static_cast<double>(out.frame.purlinsAt.size()) * length * mass(h.purlin.kind, h.purlin.size) +
                2.0 * static_cast<double>(out.railsAt.size()) * length * mass(h.rail.kind, h.rail.size);
    if (!out.posts.empty()) out.steel += 4.0 * postMetres * mass(h.post.kind, h.post.size) + 2.0 * static_cast<double>(out.railsAt.size()) * h.frame.span / 1000.0 * mass(h.rail.kind, h.rail.size);
    const HallBracing& b = h.bracing;
    out.steel += b.braced * (2.0 * b.panels * out.bracing.bars[0].length / 1000.0 * mass(b.roofKind, b.roofSize) + 4.0 * b.tiers * out.bracing.bars[2].length / 1000.0 * mass(b.wallKind, b.wallSize) +
                             (b.panels + 1) * b.spacing / 1000.0 * mass(b.postKind, b.postSize));
    return out;
}

std::optional<SteelHall> designHall(const SteelHall& given) {
    SteelHall h = given;
    h.frame.bracedColumn = h.frame.bracedRafter = 0.0;
    if (h.gablePosts > 0) {
        h.gablePosts = postsFor(h.frame);
        // The posts' heads at the nodes of the roof's girder.
        const int step = h.gablePosts + 1;
        while (h.bracing.panels % (2 * step) != 0) ++h.bracing.panels;
    }
    for (int round = 0; round < 6; ++round) {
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
        const SteelHall whole = hallTogether(h, &*c);
        const auto bracing = designBracing(whole.bracing);
        if (!bracing) return std::nullopt;
        h.bracing = *bracing;
        // What the bracing gives back may ask for more of the frames.
        HallCheck both;
        if (!agree(h, both)) return std::nullopt;
        h.frame.bracedColumn = both.together.frame.bracedColumn, h.frame.bracedRafter = both.together.frame.bracedRafter;
        if (both.frame.worst <= 1.0 && both.frame.refuses.empty() && both.bracing.worst <= 1.0) {
            const PortalJoints j = portalJoints(both.together.frame, both.frame);
            if (std::max({j.useCorner, j.useRidge, j.useBase}) <= 1.0) break;
        }
    }
    HallCheck both;
    if (!agree(h, both)) return std::nullopt;
    const SteelHall whole = both.together;
    const auto purlin = designPurlin(whole.purlin);
    double widest = 0.0;
    auto posts = postsOf(whole, widest);
    Purlin wall = whole.rail;
    if (!posts.empty()) wall.span = std::max(wall.span, widest);
    const auto rail = designPurlin(wall);
    const auto col = rolledDimensions(h.frame.columnKind, h.frame.columnSize), raf = rolledDimensions(h.frame.rafterKind, h.frame.rafterSize);
    const auto fly = designFlyBrace(flyOf(whole, std::max(raf->h, col->h), std::max(most(both.frame.flyForce), most(both.frame.holdForce))));
    if (!purlin || !rail || !fly) return std::nullopt;
    h.purlin = *purlin, h.rail = *rail;
    h.rail.span = h.frame.spacing;
    h.fly.kind = fly->kind, h.fly.size = fly->size, h.fly.bolt = fly->bolt;
    // The longest post with the widest strip of the wall decides for all of them.
    if (!posts.empty()) {
        GablePost worst = posts.front();
        for (const GablePost& p : posts) worst.length = std::max(worst.length, p.length), worst.width = std::max(worst.width, p.width), worst.from = std::min(worst.from, p.from);
        const auto post = designGablePost(worst);
        if (!post) return std::nullopt;
        h.post = *post;
    }
    // The purlins with the braces' pull as well.
    std::vector<std::pair<double, std::string>> sizes;
    for (const std::string& size : toolboxSizes(h.purlin.kind))
        if (const auto v = toolboxSection(h.purlin.kind, size)) sizes.push_back({v->mass, size});
    std::sort(sizes.begin(), sizes.end());
    auto c = checkHall(h);
    for (const auto& [mass, size] : sizes) {
        if (!c || c->usePurlinFly <= 1.0) break;
        if (mass <= toolboxSection(h.purlin.kind, h.purlin.size)->mass) continue;
        h.purlin.size = size;
        c = checkHall(h);
    }
    h.frame.bracedColumn = h.frame.bracedRafter = 0.0;   // each check finds them itself
    return c && c->worst <= 1.0 ? std::optional<SteelHall>(h) : std::nullopt;
}

}  // namespace ctrl3d::core
