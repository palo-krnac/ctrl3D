#include "ctrl3d/core/SteelHall.h"

#include <algorithm>
#include <cmath>

#include "ctrl3d/core/TubeJoint.h"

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
        h.frame.bracedFoot = column * h.frame.spacing / h.frame.eaves;   // the diagonal's other share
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
double highOf(const Purlin& p) {
    if (const auto d = rolledDimensions(p.kind, p.size)) return d->h;
    if (const auto t = tubeSize(p.kind, p.size)) return t->h;
    return 100.0;
}
double wideOf(const Purlin& p) {
    if (const auto d = rolledDimensions(p.kind, p.size)) return d->b;
    if (const auto t = tubeSize(p.kind, p.size)) return t->b;
    return 60.0;
}

// The gates, doors and windows asked for, each with the rails it stops and those its jambs end at.
std::vector<HallOpening> openingsOf(const SteelHall& h, const HallCheck& c, std::string& refuses) {
    std::vector<HallOpening> out;
    const HallOpenings& o = h.openings;
    const auto jamb = rolledDimensions(ToolboxKind::Channel, o.jamb);
    const int bays = h.frame.bays, posts = 2 * static_cast<int>(c.posts.size());
    if (!jamb) {
        if (o.gateWidth > 0.0 || o.doorWidth > 0.0 || o.windowWidth > 0.0) refuses = "the channels round the openings are unknown";
        return out;
    }
    const auto braced = [&](int bay) {
        for (int i = 0; i < h.bracing.braced; ++i)
            if ((i % 2 == 0 ? i / 2 : bays - 1 - i / 2) == bay) return true;
        return false;
    };
    const auto taken = [&](HallSide side, int cell) { return std::any_of(out.begin(), out.end(), [&](const HallOpening& each) { return each.side == side && each.cell == cell; }); };
    const auto add = [&](OpeningKind kind, HallSide side, int cell, double width, double low, double high) {
        HallOpening each;
        each.kind = kind, each.side = side, each.cell = cell, each.width = width, each.low = low, each.high = high;
        const bool gable = side == HallSide::Start || side == HallSide::End;
        std::vector<double> rows = c.railsAt;
        if (gable) {
            if (posts == 0) return refuses.empty() ? void(refuses = "a gable without posts has no rails to frame an opening with") : void();
            std::vector<double> at = {0.0};
            for (const GablePost& p : c.posts) at.push_back(p.from);
            for (std::size_t i = c.posts.size(); i-- > 0;) at.push_back(h.frame.span - c.posts[i].from);
            at.push_back(h.frame.span);
            each.span = at[static_cast<std::size_t>(cell) + 1] - at[static_cast<std::size_t>(cell)];
            rows = gableRows(h, c, cell);
        } else {
            each.span = h.frame.spacing;
        }
        const double clear = jamb->b + wideOf(h.rail) / 2.0 + 15.0;
        if (width > each.span - 2.0 * (jamb->b + 350.0)) return refuses.empty() ? void(refuses = "an opening is too wide for its place") : void();
        for (int i = 0; i < static_cast<int>(rows.size()); ++i) {
            const double y = rows[static_cast<std::size_t>(i)];
            if (y >= high + clear) {
                each.over = i, each.to = y;
                break;
            }
            if (low <= 0.0 || y > low - clear) each.cut.push_back(i);
            else each.under = i, each.from = y;
        }
        if (each.over < 0) return refuses.empty() ? void(refuses = "no rail runs over an opening: it is too high") : void();
        if (low > 0.0 && each.under < 0) return refuses.empty() ? void(refuses = "no rail runs under a window: it is too low") : void();
        out.push_back(std::move(each));
    };
    // 0 front gable, 1 back, 2 both, 3 left wall, 4 right, 5 both.
    const auto place = [&](OpeningKind kind, int where, int bay, double width, double height) {
        if (width <= 0.0) return;
        for (const auto& [side, code] : std::vector<std::pair<HallSide, int>>{{HallSide::End, 0}, {HallSide::Start, 1}, {HallSide::Left, 3}, {HallSide::Right, 4}}) {
            if (where != code && where != (code < 2 ? 2 : 5)) continue;
            if (code < 2) {
                int cell = posts / 2;
                if (taken(side, cell)) cell = posts > 0 ? cell - 1 : cell;
                add(kind, side, cell, width, 0.0, height);
            } else {
                int cell = bays - std::clamp(bay, 1, bays);   // counted from the front
                if (braced(cell) || taken(side, cell)) {
                    // The nearest bay that is free.
                    int found = -1;
                    for (int off = 1; off < bays && found < 0; ++off)
                        for (const int each : {cell + off, cell - off})
                            if (found < 0 && each >= 0 && each < bays && !braced(each) && !taken(side, each)) found = each;
                    if (found < 0) {
                        if (refuses.empty()) refuses = "every bay of the wall is braced or taken: no place for an opening";
                        continue;
                    }
                    cell = found;
                }
                add(kind, side, cell, width, 0.0, height);
            }
        }
    };
    place(OpeningKind::Gate, o.gateWhere, o.gateBay, o.gateWidth, o.gateHeight);
    place(OpeningKind::Door, o.doorWhere, o.doorBay, o.doorWidth, o.doorHeight);
    if (o.windowWidth > 0.0)
        for (const auto& [side, code] : std::vector<std::pair<HallSide, int>>{{HallSide::Left, 0}, {HallSide::Right, 1}})
            if (o.windowWhere == code || o.windowWhere == 2)
                for (int bay = 0; bay < bays; ++bay)
                    if (!braced(bay) && !taken(side, bay)) add(OpeningKind::Window, side, bay, o.windowWidth, o.windowSill, o.windowSill + o.windowHeight);
    return out;
}

double most(const std::vector<double>& all) { return all.empty() ? 0.0 : *std::max_element(all.begin(), all.end()); }

}  // namespace

std::vector<double> gableRows(const SteelHall& h, const HallCheck& c, int cell) {
    std::vector<double> rows = c.railsAt;
    const int posts = 2 * static_cast<int>(c.posts.size()), left = std::min(cell, posts - cell);   // 0 by a column
    if (left <= 0) return rows;
    // Two posts of one half, or the two on both sides of the ridge.
    const std::size_t lower = static_cast<std::size_t>(std::min(left, static_cast<int>(c.posts.size()))) - 1;
    const double top = c.posts[lower].length - wideOf(h.rail) / 2.0 - 45.0;
    for (double y = c.railsAt.back() + h.railPitch; y < top; y += h.railPitch) rows.push_back(y);
    return rows;
}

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
    if (out.joints.useCorner < 99.0) {
        // The column's end is level, the roof falls away over it to its outer flange.
        const double slope = h.frame.slope * 3.14159265358979323846 / 180.0;
        out.purlinLeast = std::cos(slope) * ((col->h + out.joints.corner.tp) * std::tan(slope) + out.joints.corner.columnTop + out.joints.corner.cap + 3.0);
        out.purlinHigh = highOf(h.purlin);
        decides(out.purlinLeast / out.purlinHigh, "the purlins over the columns' ends");
    }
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
    // --- Gates, doors, windows ----------------------------------------------------------------------
    out.openings = openingsOf(h, out, out.openingRefuses);
    for (const HallOpening& each : out.openings) {
        const auto c = checkOpening(each, h.openings, h.rail, out.rail);
        if (!c) return std::nullopt;
        out.openingChecks.push_back(*c);
        decides(c->worst, "an opening's frame");
    }
    if (!out.openingRefuses.empty()) decides(99.0, out.openingRefuses);
    // --- Foundations --------------------------------------------------------------------------------
    if (h.foundations && out.frame.refuses.empty() && out.joints.useBase < 99.0) {
        const auto under = [&](const ColumnBase& base, std::vector<std::array<double, 4>> loads, double beside, std::optional<Footing>& block, FootingCheck& check) {
            Footing f;
            f.base = base, f.loads = std::move(loads), f.soil = h.soil, f.depth = h.footingDepth, f.tied = h.tied, f.beside = beside;
            // Along the hall no tie runs: there it is the slab itself that holds the block.
            f.held = h.tied && h.floor.on, f.tieDepth = h.tied ? (h.floor.on ? h.floor.thickness / 2.0 : 100.0) : 0.0;
            // A block as deep as the anchors ask for, if they go deeper than the frost does.
            f.depth = std::max(f.depth, std::ceil((base.hef + 150.0) / 50.0) * 50.0);
            block = designFooting(f);
            if (block) check = *checkFooting(*block);
            decides(block ? check.worst : 99.0, "a foundation");
        };
        std::vector<std::array<double, 4>> feet;
        for (const FrameCombination& each : out.frame.combinations)
            if (!each.service)
                for (const auto& b : {each.baseLeft, each.baseRight}) {
                    // One that asks no more in any way is left out.
                    const std::array<double, 4> one = {std::fabs(b[0]), b[1], std::fabs(b[2]), each.foot};
                    if (std::none_of(feet.begin(), feet.end(), [&](const auto& k) { return k[0] >= one[0] - 0.2 && std::fabs(k[1] - one[1]) < 2.0 && k[2] >= one[2] - 0.2 && k[3] >= one[3] - 0.2; })) feet.push_back(one);
                }
        // A truck in the gate stands on the strip between two blocks: all of its wheel may come to one.
        const bool strip = h.floor.on && h.edge.on, inGable = h.openings.gateWhere < 3;
        const double wheel = strip && h.openings.gateWidth > 0.0 ? h.floor.wheelLoad() : 0.0;
        under(out.joints.base, feet, !inGable || out.posts.empty() ? wheel : 0.0, out.columnFooting, out.columnBlock);
        if (!out.posts.empty()) under(out.post.base, {{out.post.V, out.post.N, 0.0}, {out.post.V, 0.0, 0.0}}, inGable ? wheel : 0.0, out.postFooting, out.postBlock);
    }
    // --- The floor with its ties; the rain ------------------------------------------------------------
    const double hallLong = h.frame.bays * h.frame.spacing;
    if (h.floor.on) {
        out.floor = checkFloor(h.floor, h.frame.span, h.frame.spacing, h.frame.bays);
        if (!out.floor) return std::nullopt;
        decides(out.floor->worst, "the floor");
        if (h.tied && out.columnFooting) {
            out.tie = designTie(out.columnBlock.slide, h.frame.span, out.columnFooting->length / 2.0 - 60.0, out.columnFooting->concrete);
            decides(out.tie ? out.tie->use : 99.0, "the ties in the floor");
        }
        if (h.tied && out.postFooting) {
            out.loop = designLoop(out.postBlock.slide, h.floor.concrete);
            decides(out.loop ? out.loop->use : 99.0, "the ties in the floor");
        }
        if (h.tied && out.columnFooting) {
            const Footing& block = *out.columnFooting;
            out.hold = checkHold(h.floor, *out.floor, out.columnBlock.along, 2 * h.bracing.braced, out.postFooting ? out.postBlock.slide * 4.0 * static_cast<double>(out.posts.size()) : 0.0, block.length / 2.0,
                                 h.floor.thickness - block.base.grout, h.frame.span, hallLong);
            decides(out.hold ? out.hold->use : 99.0, "the floor that holds the braced columns' feet");
        }
        if (h.edge.on && out.columnFooting && (out.posts.empty() || out.postFooting)) {
            // The widest between two blocks: along the walls and in the gables.
            const Footing& block = *out.columnFooting;
            double longest = h.frame.spacing - block.width, last = block.length / 2.0;
            for (const GablePost& p : out.posts) longest = std::max(longest, p.from - out.postFooting->width / 2.0 - last), last = p.from + out.postFooting->width / 2.0;
            longest = std::max(longest, h.frame.span - 2.0 * last);
            out.edge = checkEdge(h.edge, h.floor, h.footingDepth + block.base.grout - h.floor.thickness, longest, h.openings.gateWidth, h.soil);
            decides(out.edge ? out.edge->use : 99.0, "the frost strip");
        }
    }
    if (h.gutters) {
        RoofDrain r;
        r.width = (h.frame.span / 2.0 + col->h / 2.0 + 400.0) / 1000.0;
        const double beyond = 0.4;
        for (int k = 0; k <= h.frame.bays; ++k) r.frames.push_back(k * h.frame.spacing / 1000.0);
        r.from = -beyond, r.to = hallLong / 1000.0 + beyond, r.rain = h.rain, r.pipes = h.downpipes;
        out.drain = designRoofDrain(r);
        decides(out.drain ? out.drain->worst : 99.0, "the gutters");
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
    h.frame.bracedColumn = h.frame.bracedRafter = h.frame.bracedFoot = 0.0;
    if (h.gablePosts > 0) {
        h.gablePosts = postsFor(h.frame);
        // A gate in a gable stands between its two middle posts, with a jamb and a hand's room on each side.
        double widest = 0.0;
        if (h.openings.gateWhere < 3) widest = std::max(widest, h.openings.gateWidth);
        if (h.openings.doorWhere < 3) widest = std::max(widest, h.openings.doorWidth);
        while (h.gablePosts > 2 && h.frame.span / (h.gablePosts + 1) < widest + 900.0) h.gablePosts -= 2;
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
        h.frame.bracedColumn = both.together.frame.bracedColumn, h.frame.bracedRafter = both.together.frame.bracedRafter, h.frame.bracedFoot = both.together.frame.bracedFoot;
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
    // The channels round the openings: the lightest that do, near the rails' height.
    {
        const auto wall = rolledDimensions(h.rail.kind, h.rail.size);
        const auto tube = tubeSize(h.rail.kind, h.rail.size);
        const double high = wall ? wall->h : tube ? tube->h : 160.0;
        // Flush with the rail outside it may stand out inside, as far as two bolts still go into the rail.
        const double most1 = std::min(1.6 * high, 2.0 * (high - (wall ? wall->tf + wall->r + 3.0 : 0.0) - 34.0));
        std::vector<std::pair<double, std::string>> channels;
        for (const std::string& size : toolboxSizes(ToolboxKind::Channel))
            if (const auto d = rolledDimensions(ToolboxKind::Channel, size); d && d->h > 0.79 * high && d->h < most1) channels.push_back({d->h, size});
        std::sort(channels.begin(), channels.end());
        for (const auto& [height, size] : channels) {
            h.openings.jamb = size;
            const auto c = checkHall(h);
            double worst = 0.0;
            if (c)
                for (const OpeningCheck& each : c->openingChecks) worst = std::max({worst, each.jamb.worst, each.useSag, each.header.worst, each.useBolt});
            if (c && worst <= 1.0) break;
        }
        // A rail that takes the jambs too, on the walls and in the gables.
        std::vector<std::pair<double, std::string>> rails;
        for (const std::string& size : toolboxSizes(h.rail.kind))
            if (const auto v = toolboxSection(h.rail.kind, size)) rails.push_back({v->mass, size});
        std::sort(rails.begin(), rails.end());
        auto next = rails.begin();
        while (next != rails.end()) {
            const auto c = checkHall(h);
            double worst = 0.0;
            if (c) {
                worst = std::max(c->rail.worst, c->gableRail ? c->gableRail->worst : 0.0);
                for (const OpeningCheck& each : c->openingChecks) worst = std::max(worst, each.useRail);
            }
            if (!c || worst <= 1.0) break;
            // A heavier one only hangs heavier on its cleat: that asks for sag rods.
            if (h.rail.sagRods < 3 && std::max(c->rail.useCleat, c->gableRail ? c->gableRail->useCleat : 0.0) > 1.0) {
                ++h.rail.sagRods;
                continue;
            }
            const double now = toolboxSection(h.rail.kind, h.rail.size)->mass;
            while (next != rails.end() && next->first <= now) ++next;
            if (next != rails.end()) h.rail.size = next->second;
        }
    }
    // The purlins with the braces' pull as well.
    std::vector<std::pair<double, std::string>> sizes;
    for (const std::string& size : toolboxSizes(h.purlin.kind))
        if (const auto v = toolboxSection(h.purlin.kind, size)) sizes.push_back({v->mass, size});
    std::sort(sizes.begin(), sizes.end());
    auto c = checkHall(h);
    for (const auto& [mass, size] : sizes) {
        if (!c || (c->usePurlinFly <= 1.0 && c->purlinLeast <= highOf(h.purlin))) break;
        if (mass <= toolboxSection(h.purlin.kind, h.purlin.size)->mass) continue;
        h.purlin.size = size;
        c = checkHall(h);
    }
    while (h.floor.on && h.floor.thickness < 600.0) {
        const auto f = checkFloor(h.floor, h.frame.span, h.frame.spacing, h.frame.bays);
        if (!f || f->worst <= 1.0) break;
        h.floor.thickness += 10.0;
    }
    // The strip as wide as it takes, the slab as heavy as holds the bracing.
    c = checkHall(h);
    while (c && c->edge && c->edge->use > 1.0 && h.edge.width < 600.0) h.edge.width += 50.0, c = checkHall(h);
    while (c && c->hold && c->hold->use > 1.0 && h.floor.thickness < 600.0) h.floor.thickness += 20.0, c = checkHall(h);
    if (h.gutters && c && !c->drain) h.downpipes = 0;
    c = checkHall(h);
    h.frame.bracedColumn = h.frame.bracedRafter = h.frame.bracedFoot = 0.0;   // each check finds them itself
    // An opening without a place is for the user to change: the sizes stand, the check says which and why.
    return c && (c->worst <= 1.0 || !c->openingRefuses.empty()) ? std::optional<SteelHall>(h) : std::nullopt;
}

}  // namespace ctrl3d::core
