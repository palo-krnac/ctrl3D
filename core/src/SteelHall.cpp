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
    h.frame = given.frame.settled();
    const PortalFrame& f = h.frame;
    const double ridge = f.top();
    for (Purlin* p : {&h.purlin, &h.rail}) {
        p->rail = p == &h.rail;
        p->span = f.longestBay();
        p->slope = f.slope, p->mono = f.mono;
        p->snow = f.snow, p->exposure = f.exposure, p->imposed = f.imposed;
        p->wind = f.wind, p->terrain = f.terrain, p->height = ridge, p->hallSpan = f.width();
        p->insidePressure = f.insidePressure, p->insideSuction = f.insideSuction;
        p->spans = 1;  // each from frame to frame
        p->psiSnow = f.snowFactor(0);
    }
    h.purlin.pitch = f.purlins;
    h.rail.pitch = h.railPitch;
    if (c != nullptr && c->purlinsAt.size() > 1) h.purlin.pitch = c->purlinsAt[1] - c->purlinsAt[0];
    HallBracing& b = h.bracing;
    b.span = f.span, b.eaves = f.eaves, b.slope = f.slope, b.bays = f.bays;
    b.braced = std::clamp(b.braced, 1, f.bays);
    b.mono = f.mono, b.aisles = f.aisles, b.length = f.hallLength();
    b.spacing = 0.0, b.shortest = 1e9;
    for (const int bay : bracedBays(b)) b.spacing = std::max(b.spacing, f.bayAt(bay)), b.shortest = std::min(b.shortest, f.bayAt(bay));
    b.wind = f.wind, b.terrain = f.terrain;
    if (c != nullptr && c->refuses.empty()) {
        b.rafterMoment = c->rafter.M;
        b.rafterAxial = std::max(c->rafter.N, 0.0);
        b.columnAxial = std::max(c->column.N, 1.0);
        b.innerAxial = c->inner.N;
    }
    if (const auto d = rolledDimensions(f.rafterKind, f.rafterSize)) b.rafterHeight = d->h;
    if (c != nullptr && c->drift && c->drift->least > 0.0) {
        // The purlin that has the most of the drift: by a wall the second one with its whole strip, at a gable
        // one of the first bay, as much all along as a third of the way from the building.
        const double mu = f.building.where < 3 ? c->drift->mean(0.5 * h.purlin.pitch, 1.5 * h.purlin.pitch) : c->drift->at(f.spacing / 3.0);
        h.purlin.drift = std::max(1.0, mu / c->drift->least);
    }
    if (f.aisles > 1) {
        // The first purlin with a whole strip by the valley.
        const double most = valleyShape(f.slope), least = snowShape(f.slope);
        h.purlin.drift = std::max(h.purlin.drift, (most + (least - most) * h.purlin.pitch / (f.span / 2.0)) / least);
    }
    b.heat = f.heat;
    if (const auto bolt = std::find_if(boltSizes().begin(), boltSizes().end(), [&](const BoltSize& each) { return each.name == h.rail.bolt; }); bolt != boltSizes().end()) b.slack = 2.0 * (bolt->d0 - bolt->d);
    b.quake = 0.0;
    if (c != nullptr && f.quake.ground > 0.0) {
        const QuakeSpectrum s = quakeSpectrum(f.quake);
        const double plan = f.width() * f.hallLength() / 1e6, tan = std::tan(f.slope * kPi / 180.0);
        const double walls = (f.hallLength() * (f.eaves + f.rightEaves()) + 2.0 * f.width() * (f.eaves + (f.mono ? f.span / 2.0 : f.span / 4.0) * tan)) / 1e6;
        const double weight = plan * (f.roof / std::cos(f.slope * kPi / 180.0) + f.services + f.snowFactor(2) * c->snowOnRoof) + walls * f.wall + (f.bays + 1) * c->ownWeight;
        // Without its own period: the flat top of the spectrum. The two walls stand half the span off the middle (4.3.3.2.4).
        b.quake = s.plateau() * weight * 1.3;
        b.quakeSway = (f.quake.importance >= 2 ? 0.4 : 0.5) * s.q;
    }
    return h;
}

double rafterUnderside(const PortalFrame& f, double x) {
    const auto d = rolledDimensions(f.rafterKind, f.rafterSize), col = rolledDimensions(f.columnKind, f.columnSize);
    if (!d || !col) return 0.0;
    const double slope = f.slope * kPi / 180.0, in = f.mono ? x : x - f.span * std::clamp(std::floor(x / f.span), 0.0, f.aisles - 1.0);
    const double at = std::min(in, f.span - in), fromFace = at - col->h / 2.0, fromRidge = f.span / 2.0 - at;
    double haunch = 0.0;   // square to the rafter
    if (f.haunchDepth > 0.0 && f.haunchLength > 0.0) haunch = std::max(haunch, f.haunchDepth * (1.0 - fromFace / std::cos(slope) / f.haunchLength));
    if (!f.mono && f.ridgeDepth > 0.0 && f.ridgeLength > 0.0) haunch = std::max(haunch, f.ridgeDepth * (1.0 - fromRidge / std::cos(slope) / f.ridgeLength));
    return f.axisAt(x) - (d->h / 2.0 + haunch) / std::cos(slope);
}

std::vector<GableLine> gableLines(const SteelHall& h, const HallCheck& c) {
    std::vector<GableLine> out = {{0.0, -1}};
    const PortalFrame& f = h.frame;
    const int n = static_cast<int>(c.posts.size());
    for (int a = 0; a < (f.mono ? 1 : f.aisles); ++a) {
        for (int i = 0; i < n; ++i) out.push_back({a * f.span + c.posts[static_cast<std::size_t>(i)].from, i});
        if (!f.mono)
            for (int i = n; i-- > 0;) out.push_back({(a + 1) * f.span - c.posts[static_cast<std::size_t>(i)].from, i});
        out.push_back({(a + 1) * f.span, -1});
    }
    return out;
}

namespace {

// Frames and bracing by turns: the bracing takes the rafters' forces, the frames what it gives back.
bool agree(const SteelHall& given, HallCheck& out) {
    SteelHall h = given;
    h.bracing.counted = true;
    double column = given.frame.bracedColumn, chord = given.frame.bracedRafter, shaken = 0.0, shakenChord = 0.0, inner = given.frame.bracedInner, shakenInner = 0.0;
    double foot = given.frame.bracedFoot, innerFoot = given.frame.innerFoot;
    for (out.rounds = 1; out.rounds <= 8; ++out.rounds) {
        h.frame.bracedColumn = column, h.frame.bracedRafter = chord;
        h.frame.bracedInner = inner;
        h.frame.bracedFoot = foot, h.frame.innerFoot = innerFoot;        // the diagonal's other share
        h.frame.quakeColumn = shaken, h.frame.quakeRafter = shakenChord, h.frame.quakeInner = shakenInner;
        const auto frame = checkPortal(h.frame);
        if (!frame) return false;
        out.frame = *frame;
        out.together = hallTogether(h, &out.frame);
        const auto bracing = checkBracing(out.together.bracing);
        if (!bracing) return false;
        out.bracing = *bracing;
        const double nextColumn = bracing->columnMore / h.bracing.gammaQ, nextChord = bracing->chord / h.bracing.gammaQ, nextInner = bracing->innerMore / h.bracing.gammaQ;
        const bool settled = std::fabs(nextColumn - column) < 0.005 * std::max(nextColumn, 1.0) && std::fabs(nextChord - chord) < 0.005 * std::max(nextChord, 1.0) &&
                             std::fabs(bracing->quakeColumn - shaken) < 0.005 * std::max(shaken, 1.0) && std::fabs(nextInner - inner) < 0.005 * std::max(nextInner, 1.0) && std::fabs(bracing->quakeInner - shakenInner) < 0.005 * std::max(shakenInner, 1.0);
        if (settled || !frame->refuses.empty()) return true;
        column = nextColumn, chord = nextChord, shaken = bracing->quakeColumn, shakenChord = bracing->quakeChord, inner = nextInner, shakenInner = bracing->quakeInner;
        foot = bracing->outerForce / h.bracing.gammaQ, innerFoot = bracing->innerForce / h.bracing.gammaQ;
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
    const double low = f.haunchDepth > 0.0 ? col->h / 2.0 + f.haunchLength * cos + 250.0 : 0.0, room = std::max(h.openings.gateWhere < 3 ? h.openings.gateWidth : 0.0, h.openings.doorWhere < 3 ? h.openings.doorWidth : 0.0),
                 high = f.span / 2.0 - std::max((!f.mono && f.ridgeDepth > 0.0 ? f.ridgeLength * cos : 0.0) + 250.0, room > 0.0 ? room / 2.0 + 450.0 : 0.0);   // the gate stands between the two middle ones
    std::vector<double> at = {0.0};
    for (int i = 1; i <= n / 2; ++i) at.push_back(std::clamp(f.span * i / (n + 1.0), std::min(low, high), high));
    if (f.mono)
        for (int i = n / 2; i > 0; --i) at.push_back(f.span - at[static_cast<std::size_t>(i)]);
    at.push_back(f.mono ? f.span : f.span - at.back());
    widest = 0.0;
    for (std::size_t i = 0; i + 1 < at.size(); ++i) widest = std::max(widest, at[i + 1] - at[i]);
    const double ridge = f.top();
    for (std::size_t i = 1; i + 1 < at.size(); ++i) {
        GablePost p = h.post;
        p.from = at[i];
        p.width = (at[i + 1] - at[i - 1]) / 2.0;
        p.length = rafterUnderside(f, at[i]);
        p.hallLength = f.hallLength(), p.hallSpan = f.width(), p.height = ridge;
        p.wind = f.wind, p.terrain = f.terrain, p.insidePressure = f.insidePressure, p.insideSuction = f.insideSuction;
        p.cladding = f.wall, p.railPitch = h.railPitch;
        out.push_back(p);
    }
    return out;
}

int postsFor(const PortalFrame& f) {   // so that the gable's rails span no more than the walls' do
    int n = 2;
    while (n < 20 && f.span / (n + 1) > 1.05 * f.longestBay()) n += 2;
    return n;
}

double highOf(const Purlin& p) {
    if (const auto d = rolledDimensions(p.kind, p.size)) return d->h;
    if (const auto t = tubeSize(p.kind, p.size)) return t->h;
    return 100.0;
}
FlyBrace flyOf(const SteelHall& h, double height, double pressed) {
    FlyBrace b = h.fly;
    b.rise = std::max(height - 60.0, 60.0) + (isColdFormed(h.purlin.kind) ? highOf(h.purlin) / 2.0 : 0.0);   // to the web of a thin purlin
    b.pressed = pressed;
    b.purlinSpan = h.frame.longestBay();
    return b;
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
    const int bays = h.frame.bays, posts = (h.frame.mono ? 1 : 2) * static_cast<int>(c.posts.size());     // in one aisle
    const std::vector<GableLine> lines = gableLines(h, c);
    if (!jamb) {
        if (o.gateWidth > 0.0 || o.doorWidth > 0.0 || o.windowWidth > 0.0) refuses = "the channels round the openings are unknown";
        return out;
    }
    const auto braced = [&](int bay) {
        const std::vector<int> all = bracedBays(h.bracing);
        return std::find(all.begin(), all.end(), bay) != all.end();
    };
    const auto taken = [&](HallSide side, int cell) { return std::any_of(out.begin(), out.end(), [&](const HallOpening& each) { return each.side == side && each.cell == cell; }); };
    const auto add = [&](OpeningKind kind, HallSide side, int cell, double width, double low, double high) {
        HallOpening each;
        each.kind = kind, each.side = side, each.cell = cell, each.width = width, each.low = low, each.high = high;
        const bool gable = side == HallSide::Start || side == HallSide::End;
        std::vector<double> rows = side == HallSide::Right ? c.railsRight : c.railsAt;
        if (gable) {
            if (posts == 0) return refuses.empty() ? void(refuses = "a gable without posts has no rails to frame an opening with") : void();
            each.span = lines[static_cast<std::size_t>(cell) + 1].x - lines[static_cast<std::size_t>(cell)].x;
            rows = gableRows(h, c, cell);
        } else {
            each.span = h.frame.bayAt(cell);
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
                // A gate for every aisle, one door.
                for (int a = 0; a < (kind == OpeningKind::Gate ? h.frame.aisles : 1); ++a) {
                    int cell = a * (posts + 1) + posts / 2;
                    if (taken(side, cell)) cell = posts > 0 ? cell - 1 : cell;
                    add(kind, side, cell, width, 0.0, height);
                }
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

constexpr double kValleyWide = 500.0;    // mm, the box gutter between two roofs
// From the inner columns' heads up to the sheets' ends over the gutter's edge.
double valleyRoom(const SteelHall& h, const HallCheck& c) {
    const auto raf = rolledDimensions(h.frame.rafterKind, h.frame.rafterSize), in = rolledDimensions(h.frame.innerKind, h.frame.innerSize);
    if (!c.joints.inner || !raf || !in) return 0.0;
    const double slope = h.frame.slope * kPi / 180.0, tan = std::tan(slope), at = in->h / 2.0 + c.joints.inner->tp;
    return (kValleyWide / 2.0 - at) * tan + highOf(h.purlin) / std::cos(slope) - c.joints.inner->columnTop - c.joints.inner->cap - 12.0;
}

double most(const std::vector<double>& all) { return all.empty() ? 0.0 : *std::max_element(all.begin(), all.end()); }

}  // namespace

std::vector<double> gableRows(const SteelHall& h, const HallCheck& c, int cell) {
    const std::vector<GableLine> lines = gableLines(h, c);
    const auto topOf = [&](const GableLine& line) {
        if (line.post >= 0) return c.posts[static_cast<std::size_t>(line.post)].length - wideOf(h.rail) / 2.0 - 45.0;
        return (h.frame.mono && line.x > 1.0 ? c.railsRight : c.railsAt).back() + 1.0;
    };
    const double top = std::min(topOf(lines[static_cast<std::size_t>(cell)]), topOf(lines[static_cast<std::size_t>(cell) + 1]));
    std::vector<double> rows;
    for (const double y : c.railsRight)
        if (y < top) rows.push_back(y);
    if (rows.size() == c.railsRight.size())
        for (double y = c.railsRight.back() + h.railPitch; y < top; y += h.railPitch) rows.push_back(y);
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
    out.railsRight = out.railsAt, out.holdsRight = out.railHolds;
    if (h.frame.mono && h.frame.rightEaves() > h.frame.eaves + 400.0) {
        // On from the left wall's last one, held again under the high corner.
        const double under = out.frame.holdsRight.empty() ? 0.0 : out.frame.holdsRight.back() - 130.0, highest = h.frame.rightEaves() - 250.0;
        std::vector<double> stops = {top};
        if (under > top + 250.0 && under < highest - 150.0) stops.push_back(under);
        stops.push_back(highest);
        for (std::size_t i = 0; i + 1 < stops.size(); ++i) {
            const int spaces = std::max(1, static_cast<int>(std::ceil((stops[i + 1] - stops[i]) / h.railPitch - 1e-6)));
            for (int k = 1; k <= spaces; ++k) out.railsRight.push_back(stops[i] + (stops[i + 1] - stops[i]) * k / spaces);
            if (i + 2 < stops.size()) out.holdsRight.push_back(static_cast<int>(out.railsRight.size()) - 1);
        }
    }
    const auto decides = [&](double use, const std::string& what) { if (use > out.worst) out.worst = use, out.decides = what; };
    decides(out.frame.worst, "the frame");
    decides(out.joints.useCorner, "the corner");
    decides(out.joints.useRidge, "the ridge");
    decides(out.joints.useBase, "the base");
    decides(out.joints.useInner, "the corners between two aisles");
    decides(out.joints.useInnerBase, "the base between two aisles");
    decides(out.joints.useHigh, "the corner at the high eaves");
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
        if (out.gableSpan > h.frame.longestBay() + 1.0) {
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
    Purlin framing = h.rail;
    if (const auto one = coldDimensions(h.rail.kind, h.rail.size), other = coldDimensions(h.rail.kind, h.openings.rail); one && other && one->h == other->h) framing.size = h.openings.rail;
    const auto framed = framing.size == h.rail.size ? std::optional<PurlinCheck>(out.rail) : checkPurlin(framing);
    if (!framed) return std::nullopt;
    for (const HallOpening& each : out.openings) {
        const auto c = checkOpening(each, h.openings, framing, *framed);
        if (!c) return std::nullopt;
        out.openingChecks.push_back(*c);
        decides(c->worst, "an opening's frame");
    }
    if (!out.openingRefuses.empty()) decides(99.0, out.openingRefuses);
    // --- The panels and the daylight ----------------------------------------------------------------
    if (h.cladding.kind > 0) {
        const auto of = [&](bool onRoof, const Purlin& p, const PurlinCheck& c) {
            double q = 0.0;
            for (const PurlinCase& each : c.cases) q = std::max(q, std::fabs(each.qz));
            return checkPanel(h.cladding, onRoof, p.pitch, q / (p.pitch / 1000.0));
        };
        out.roofPanel = of(true, h.purlin, out.purlin), out.wallPanel = of(false, h.rail, out.rail);
        decides(out.roofPanel->worst, "the roof's panels");
        decides(out.wallPanel->worst, "the walls' panels");
        const auto over = [](double weight, double given1) { return given1 > 0.0 ? weight / given1 : 99.0; };
        // The frame's roof has the purlins in it too.
        const double purlins = toolboxSection(h.purlin.kind, h.purlin.size)->mass * 9.81 / h.purlin.pitch, rails = toolboxSection(h.rail.kind, h.rail.size)->mass * 9.81 / h.railPitch;
        out.usePanelWeight = std::max({over(out.roofPanel->weight, h.purlin.cladding), over(out.wallPanel->weight, h.rail.cladding), over(out.roofPanel->weight + purlins, h.frame.roof), over(out.wallPanel->weight + rails, h.frame.wall)});
        decides(out.usePanelWeight, "the panels are heavier than the cladding as given");
    }
    out.lights = roofLights(h.cladding, h.frame.span, h.frame.hallLength(), (h.frame.mono ? h.frame.span : h.frame.span / 2.0) / std::cos(h.frame.slope * kPi / 180.0), 1000.0, h.purlin.pitch, h.frame.bays, h.frame.mono ? 1 : 2);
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
        std::vector<std::array<double, 4>> feet, inner;
        const auto stand = [](std::vector<std::array<double, 4>>& all, const std::array<double, 3>& b, double along) {
            // One that asks no more in any way is left out.
            const std::array<double, 4> one = {std::fabs(b[0]), b[1], std::fabs(b[2]), along};
            if (std::none_of(all.begin(), all.end(), [&](const auto& k) { return k[0] >= one[0] - 0.2 && std::fabs(k[1] - one[1]) < 2.0 && k[2] >= one[2] - 0.2 && k[3] >= one[3] - 0.2; })) all.push_back(one);
        };
        for (const FrameCombination& each : out.frame.combinations) {
            if (each.service) continue;
            for (const auto& b : {each.baseLeft, each.baseRight}) stand(feet, b, each.foot);
            for (const auto& b : each.baseInner) stand(inner, b, each.innerFoot);
        }
        // A truck in the gate stands on the strip between two blocks: all of its wheel may come to one.
        const bool strip = h.floor.on && h.edge.on, inGable = h.openings.gateWhere < 3;
        const double wheel = strip && h.openings.gateWidth > 0.0 ? h.floor.wheelLoad() : 0.0;
        under(out.joints.base, feet, !inGable || out.posts.empty() ? wheel : 0.0, out.columnFooting, out.columnBlock);
        if (h.frame.aisles > 1 && out.joints.innerBase) under(*out.joints.innerBase, inner, 0.0, out.innerFooting, out.innerBlock);
        if (!out.posts.empty()) under(out.post.base, {{out.post.V, out.post.N, 0.0}, {out.post.V, 0.0, 0.0}}, inGable ? wheel : 0.0, out.postFooting, out.postBlock);
    }
    // --- The floor with its ties; the rain ------------------------------------------------------------
    const double hallLong = h.frame.hallLength(), postsAll = (h.frame.mono ? 2.0 : 4.0 * h.frame.aisles) * static_cast<double>(out.posts.size());
    if (h.floor.on) {
        out.floor = checkFloor(h.floor, h.frame.width(), h.frame.longestBay(), h.frame.bays);
        if (!out.floor) return std::nullopt;
        decides(out.floor->worst, "the floor");
        if (h.tied && out.columnFooting) {
            out.tie = designTie(out.columnBlock.slide, h.frame.width(), out.columnFooting->length / 2.0 - 60.0, out.columnFooting->concrete);
            decides(out.tie ? out.tie->use : 99.0, "the ties in the floor");
        }
        if (h.tied && out.postFooting) {
            out.loop = designLoop(out.postBlock.slide, h.floor.concrete);
            decides(out.loop ? out.loop->use : 99.0, "the ties in the floor");
        }
        if (h.tied && out.columnFooting) {
            const Footing& block = *out.columnFooting;
            out.hold = checkHold(h.floor, *out.floor, std::max(out.columnBlock.along, out.innerBlock.along), (h.frame.aisles + 1) * h.bracing.braced, out.postFooting ? out.postBlock.slide * postsAll : 0.0, block.length / 2.0,
                                 h.floor.thickness - block.base.grout, h.frame.width(), hallLong);
            decides(out.hold ? out.hold->use : 99.0, "the floor that holds the braced columns' feet");
        }
        if (h.edge.on && out.columnFooting && (out.posts.empty() || out.postFooting)) {
            // The widest between two blocks: along the walls and in the gables.
            const Footing& block = *out.columnFooting;
            double longest = h.frame.longestBay() - block.width, last = block.length / 2.0;
            for (const GableLine& line : gableLines(h, out)) {
                if (line.x <= 0.0) continue;
                const double half = line.post >= 0 ? out.postFooting->width / 2.0 : (line.x > h.frame.width() - 1.0 || !out.innerFooting ? block.length : out.innerFooting->length) / 2.0;
                longest = std::max(longest, line.x - half - last), last = line.x + half;
            }
            out.edge = checkEdge(h.edge, h.floor, h.footingDepth + block.base.grout - h.floor.thickness, longest, h.openings.gateWidth, h.soil);
            decides(out.edge ? out.edge->use : 99.0, "the frost strip");
        }
    }
    if (h.gutters) {
        RoofDrain r;
        r.width = ((h.frame.mono ? h.frame.span : h.frame.span / 2.0) + col->h / 2.0 + 400.0) / 1000.0;
        const double beyond = 0.4;
        for (int k = 0; k <= h.frame.bays; ++k) r.frames.push_back(h.frame.frameAt(k) / 1000.0);
        r.from = -beyond, r.to = hallLong / 1000.0 + beyond, r.rain = h.rain, r.pipes = h.downpipes;
        out.drain = designRoofDrain(r);
        decides(out.drain ? out.drain->worst : 99.0, "the gutters");
        if (h.frame.aisles > 1) {
            // Over the columns' heads, under the sheets' ends.
            out.valley = designValleyDrain({h.frame.span / 1000.0, r.frames, h.rain, kValleyWide, valleyRoom(h, out)});
            decides(out.valley ? out.valley->worst : 99.0, "the gutters between the aisles");
        }
    }
    const auto mass = [](ToolboxKind kind, const std::string& size) { return toolboxSection(kind, size)->mass; };
    const double length = h.frame.hallLength() / 1000.0, slopes = h.frame.mono ? 1.0 : 2.0 * h.frame.aisles;
    out.steel = out.frame.ownWeight / 9.81 * 1000.0 * (h.frame.bays + 1) + slopes * static_cast<double>(out.frame.purlinsAt.size()) * length * mass(h.purlin.kind, h.purlin.size) +
                static_cast<double>(out.railsAt.size() + out.railsRight.size()) * length * mass(h.rail.kind, h.rail.size);
    if (!out.posts.empty()) out.steel += postsAll / static_cast<double>(out.posts.size()) * postMetres * mass(h.post.kind, h.post.size) + 2.0 * static_cast<double>(out.railsAt.size()) * h.frame.width() / 1000.0 * mass(h.rail.kind, h.rail.size);
    const HallBracing& b = h.bracing;
    out.steel += b.braced * (2.0 * b.aisles * b.panels * out.bracing.bars[0].length / 1000.0 * mass(b.roofKind, b.roofSize) + 2.0 * (b.aisles + 1) * b.tiers * out.bracing.bars[2].length / 1000.0 * mass(b.wallKind, b.wallSize) +
                             b.aisles * (b.panels + 1) * b.spacing / 1000.0 * mass(b.postKind, b.postSize));
    // --- A fire ------------------------------------------------------------------------------------------
    if (h.fire.minutes > 0 && out.frame.refuses.empty()) {
        const FireMaterial* material = fireMaterial(h.fire.protection);
        FireDesign fire = h.fire;
        if (fire.reduction <= 0.0) {
            // (2.5): what the roof weighs with ψ1 of the snow (0 of people on it) against both cold.
            // The wind's share is smaller still; a crane keeps most of its load.
            const PortalFrame& f = h.frame;
            const double dead = f.roof + f.services + out.frame.ownWeight / (f.width() * f.spacing / 1e6), snow = out.frame.snowOnRoof, more = std::max(snow, f.imposed);
            fire.reduction = (dead + (snow >= f.imposed ? f.snowFactor(1) * snow : 0.0)) / (f.gammaG * dead + f.gammaQ * more);
            if (f.crane.height > 0.0) fire.reduction = std::max(fire.reduction, 0.65);
        }
        out.fireLoads = fire.reduction;
        const auto stands = [&](const char* name, ToolboxKind kind, const std::string& size, const std::string& grade, double use, double axial, std::vector<FireMember::Way> ways, double alphaCr, double joint, double metres) {
            const auto one = checkFire(fire, {name, kind, size, grade, use, axial, std::move(ways), alphaCr, joint});
            if (!one) return;
            out.fire.push_back(*one);
            if (one->painted || one->thickness > 0.0) out.fireArea += (material != nullptr && material->box ? one->shape.box : one->shape.factor) * toolboxSection(kind, size)->area * 1e-6 * metres;
            decides(one->use, "a fire");
        };
        const auto waysOf = [](const MemberCheck& m) {
            std::vector<FireMember::Way> ways;
            if (m.McrLT > 0.0) ways.push_back({m.lambdaLT, m.chiLT});
            if (m.chiY < 1.0) ways.push_back({m.lambdaY, m.chiY});
            if (m.chiZ < 1.0) ways.push_back({m.lambdaZ, m.chiZ});
            return ways;
        };
        const PortalFrame& f = h.frame;
        const double frames = f.bays + 1.0, hall = length;
        for (const FrameMemberCheck* m : {&out.frame.column, &out.frame.rafter, &out.frame.inner}) {
            const bool column = m == &out.frame.column, between = m == &out.frame.inner;
            if (between && f.aisles < 2) continue;
            stands(between ? "Columns between two aisles" : column ? "Columns" : "Rafters", between ? f.innerKind : column ? f.columnKind : f.rafterKind, between ? f.innerSize : column ? f.columnSize : f.rafterSize, f.grade, m->worst, m->N, {{m->lambdaLT, m->chiLT}, {m->lambdaZ, m->chiZ}}, out.frame.alphaCr, 0.0,
                   frames * (between ? (f.aisles - 1) * f.eaves : column ? f.eaves + f.rightEaves() : f.width() / std::cos(f.slope * kPi / 180.0)) / 1000.0);
        }
        if (h.fireAll) {
            const auto bent = [&](const char* name, const Purlin& p, const PurlinCheck& c, double more, double metres) {
                const auto most = std::max_element(c.cases.begin(), c.cases.end(), [](const PurlinCase& a, const PurlinCase& b) { return a.use < b.use; });
                if (most != c.cases.end()) stands(name, p.kind, p.size, p.grade, std::max(most->use, more), 0.0, waysOf(most->member), 0.0, c.useBolts, metres);
            };
            bent("Purlins", h.purlin, out.purlin, out.usePurlinFly, slopes * static_cast<double>(out.frame.purlinsAt.size()) * hall);
            const bool wide = out.gableRail && out.gableRail->worst > out.rail.worst;
            bent("Wall rails", h.rail, wide ? *out.gableRail : out.rail, 0.0, static_cast<double>(out.railsAt.size() + out.railsRight.size()) * (hall + (out.posts.empty() ? 0.0 : f.width() / 1000.0)));
        }
        if (!out.posts.empty()) {
            const MemberCheck& m = out.post.in.worst > out.post.out.worst ? out.post.in : out.post.out;
            stands("Gable posts", h.post.kind, h.post.size, h.post.grade, m.worst, out.post.N, waysOf(m), 0.0, out.post.useBolts, postsAll / static_cast<double>(out.posts.size()) * postMetres);
        }
        const auto pulled = [&](const char* name, ToolboxKind kind, const std::string& size, const BracingBar& bar, double metres) { stands(name, kind, size, b.grade, bar.use, 0.0, {}, 0.0, bar.useJoint, metres); };
        pulled("Roof diagonals", b.roofKind, b.roofSize, out.bracing.bars[0], b.braced * 2.0 * b.aisles * b.panels * out.bracing.bars[0].length / 1000.0);
        pulled("Wall diagonals", b.wallKind, b.wallSize, out.bracing.bars[2], b.braced * 2.0 * (b.aisles + 1) * b.tiers * out.bracing.bars[2].length / 1000.0);
        const BracingBar& strut = out.bracing.bars[1].use > out.bracing.bars[3].use ? out.bracing.bars[1] : out.bracing.bars[3];
        if (const auto m = checkMember(b.postKind, b.postSize, b.grade, {.N = std::max(-strut.force, 0.001), .LcrY = b.spacing, .LcrZ = b.spacing}))
            stands("Posts and eaves struts", b.postKind, b.postSize, b.grade, strut.use, -strut.force, waysOf(*m), 0.0, 0.0, b.braced * b.aisles * (b.panels + 1) * b.spacing / 1000.0);
    }
    return out;
}

std::optional<SteelHall> designHall(const SteelHall& given) {
    SteelHall h = given;
    h.frame = given.frame.settled();
    h.fire.minutes = 0;   // the sizes come from the cold loads, the protection from the sizes
    if (h.cladding.kind > 0) {
        // The loads no less than the panels weigh, with the bars they lie on.
        const auto up = [](double v) { return std::ceil(v * 50.0 - 1e-9) / 50.0; };
        const double roof = panelWeight(h.cladding, true), wall = panelWeight(h.cladding, false);
        h.purlin.cladding = std::max(h.purlin.cladding, up(roof)), h.rail.cladding = std::max(h.rail.cladding, up(wall));
        h.frame.roof = std::max(h.frame.roof, up(roof + 0.14)), h.frame.wall = std::max(h.frame.wall, up(wall + 0.16));
    }
    h.frame.bracedColumn = h.frame.bracedRafter = h.frame.bracedFoot = h.frame.quakeColumn = h.frame.quakeRafter = h.frame.bracedInner = h.frame.innerFoot = h.frame.quakeInner = 0.0;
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
            const double corner = std::max({j.useCorner, j.useInner, j.useHigh});
            if (corner <= 1.0 && j.useRidge <= 1.0) break;
            if (corner > 1.0) h.frame.haunchDepth += 50.0, h.frame.haunchLength = std::max(h.frame.haunchLength, 1.5 * h.frame.haunchDepth);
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
        h.frame.bracedInner = both.together.frame.bracedInner, h.frame.innerFoot = both.together.frame.innerFoot, h.frame.quakeInner = both.together.frame.quakeInner;
        h.frame.quakeColumn = both.together.frame.quakeColumn, h.frame.quakeRafter = both.together.frame.quakeRafter;
        if (both.frame.worst <= 1.0 && both.frame.refuses.empty() && both.bracing.worst <= 1.0) {
            const PortalJoints j = portalJoints(both.together.frame, both.frame);
            if (j.worst() <= 1.0) break;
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
    h.rail.span = h.frame.longestBay();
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
        h.openings.rail.clear();
        while (next != rails.end()) {
            const auto c = checkHall(h);
            double worst = 0.0;
            if (c) {
                worst = std::max(c->rail.worst, c->gableRail ? c->gableRail->worst : 0.0);
                for (const OpeningCheck& each : c->openingChecks) worst = std::max(worst, each.useRail);
            }
            if (!c || worst <= 1.0) break;
            // A thin rail is of thicker sheet where the jambs end on it, before all of them are.
            if (std::max(c->rail.worst, c->gableRail ? c->gableRail->worst : 0.0) <= 1.0) {
                const auto of = coldDimensions(h.rail.kind, h.rail.size), now1 = coldDimensions(h.rail.kind, h.openings.rail.empty() ? h.rail.size : h.openings.rail);
                std::string thicker;
                if (of && now1)
                    for (const std::string& size : toolboxSizes(h.rail.kind))
                        if (const auto d = coldDimensions(h.rail.kind, size); d && d->h == of->h && d->t > now1->t && thicker.empty()) thicker = size;
                if (!thicker.empty()) {
                    h.openings.rail = thicker;
                    continue;
                }
            }
            h.openings.rail.clear();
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
        if (!c || (c->usePurlinFly <= 1.0 && c->purlinLeast <= highOf(h.purlin) && (h.frame.aisles < 2 || !h.gutters || c->valley))) break;
        if (mass <= toolboxSection(h.purlin.kind, h.purlin.size)->mass) continue;
        h.purlin.size = size;
        c = checkHall(h);
    }
    while (h.floor.on && h.floor.thickness < 600.0) {
        const auto f = checkFloor(h.floor, h.frame.width(), h.frame.longestBay(), h.frame.bays);
        if (!f || f->worst <= 1.0) break;
        h.floor.thickness += 10.0;
    }
    // The strip as wide as it takes, the slab as heavy as holds the bracing.
    c = checkHall(h);
    while (c && c->edge && c->edge->use > 1.0 && h.edge.width < 600.0) h.edge.width += 50.0, c = checkHall(h);
    while (c && c->hold && c->hold->use > 1.0 && h.floor.thickness < 600.0) h.floor.thickness += 20.0, c = checkHall(h);
    if (h.gutters && c && !c->drain) h.downpipes = 0;
    h.fire.minutes = given.fire.minutes;
    c = checkHall(h);
    if (c && h.fire.protection == FireProtection::None && std::any_of(c->fire.begin(), c->fire.end(), [](const FireCheck& each) { return each.use > 1.0; })) h.fire.protection = FireProtection::Paint, c = checkHall(h);
    h.frame.bracedColumn = h.frame.bracedRafter = h.frame.bracedFoot = h.frame.quakeColumn = h.frame.quakeRafter = h.frame.bracedInner = h.frame.innerFoot = h.frame.quakeInner = 0.0;   // each check finds them itself
    // An opening without a place is for the user to change: the sizes stand, the check says which and why.
    return c && (c->worst <= 1.0 || !c->openingRefuses.empty()) ? std::optional<SteelHall>(h) : std::nullopt;
}

}  // namespace ctrl3d::core
