// The portal frame and the whole hall as solids.
//
// The world here: X across the hall from the left columns' axis, Y up from the underside of the base
// plates, Z along the hall. The right half of a frame is the left one turned round the upright line in
// the middle of the span.

#include <algorithm>
#include <cmath>
#include <functional>
#include <map>
#include <tuple>

#include "HallParts.h"
#include "JointParts.h"
#include "ReportWriter.h"
#include "StudyParts.h"
#include "ctrl3d/core/SteelHall.h"

namespace ctrl3d::core {

using namespace parts;

namespace {

#define FIELD(text) QT_TRANSLATE_NOOP("Joint", text)

const char* const kNames[] = {
    FIELD("Wall sheet with an opening %1"), FIELD("Gable sheet with an opening %1"),
    // Before the plain rails and posts: the first that fits is taken.
    FIELD("%1 gable rail"), FIELD("%1 gable rail %2"), FIELD("%1 gable post"), FIELD("%1 gable post %2"),
    FIELD("Portal frame %1"), FIELD("Hall %1"), FIELD("Bracing of a hall %1"), FIELD("Purlin %1"), FIELD("Wall rail %1"), FIELD("%1 rafter"), FIELD("%1 purlin"), FIELD("%1 rail"), FIELD("%1 diagonal"),
    FIELD("%1 post"), FIELD("%1 strut"), FIELD("Purlin cleat"), FIELD("Rail cleat"), FIELD("Flange notch"), FIELD("Post holes"), FIELD("Diagonal"), FIELD("Post"), FIELD("Purlin"), FIELD("Rail"), FIELD("Cleat %1"),
    FIELD("%1 rafter %2"), FIELD("%1 column %2"), FIELD("%1 purlin %2"), FIELD("%1 rail %2"), FIELD("%1 fly brace"), FIELD("%1 fly brace %2"),
    FIELD("Fly brace plate"), FIELD("Fly brace"), FIELD("Corner bracket"), FIELD("Head fin"), FIELD("Gable post"), FIELD("Rafter stiffener"), FIELD("Trapezoidal sheet"), FIELD("Sandwich panel"), FIELD("Roof light"), FIELD("Kerb"),
    FIELD("Roof sheet with an opening %1"), FIELD("Roof panel with an opening %1"), FIELD("Wall panel with an opening %1"), FIELD("Gable panel with an opening %1"),
    FIELD("Roof panel %1"), FIELD("Wall panel %1"), FIELD("Gable panel %1"), FIELD("Roof light %1"), FIELD("Roof window %1"),
    FIELD("Grout under the gable posts"), FIELD("Ridge cap %1"), FIELD("Roof sheet %1"), FIELD("Wall sheet %1"), FIELD("Gable sheet %1"), FIELD("Corner's end plate"), FIELD("Ridge's end plate"), FIELD("Column's base plate"), FIELD("Gable post's base plate"),
    FIELD("%1 jamb"), FIELD("%1 jamb %2"), FIELD("%1 beam at an opening"), FIELD("%1 beam at an opening %2"), FIELD("Jamb"), FIELD("Jamb's plate"), FIELD("Jamb's cleat"), FIELD("Jamb's angle %1"), FIELD("Jamb's angle"), FIELD("Jamb's foot plate"), FIELD("Opening's beam"),
    FIELD("Foundation under the columns"), FIELD("Foundation under the gable posts"), FIELD("Foundations %1"), FIELD("Cladding %1"), FIELD("Steel structure %1"), FIELD("Slanted end"),
    FIELD("Gutter with an outlet %1"), FIELD("Gutter end %1"), FIELD("Gutter bracket %1"), FIELD("Gutter funnel %1"), FIELD("Gutter %1"), FIELD("Downpipe %1"), FIELD("Pipe clip %1"), FIELD("Gutter"), FIELD("Downpipe"), FIELD("Outlet"),
    FIELD("Frost strip %1"), FIELD("Reinforcement of the frost strip %1 - %2 pieces"), FIELD("Floor slab %1"), FIELD("Floor %1"), FIELD("Room of the blocks"), FIELD("Room of the grout"), FIELD("Reinforcing bar"),
    FIELD("Reinforcement under the columns - %1 blocks"), FIELD("Reinforcement under the gable posts - %1 blocks"),
    FIELD("Bar %1 straight %2"), FIELD("Bar %1 hooked %2"), FIELD("Bar %1 U-shaped %2"), FIELD("Bar %1 hoop %2"), FIELD("cut length %1 mm"),
    FIELD("Corner flashing %1"), FIELD("Verge flashing %1"), FIELD("Trim of an opening %1"), 
    FIELD("Gate %1"), FIELD("Door %1"), FIELD("Window %1"), FIELD("Gate leaf"), FIELD("Glazing"), FIELD("Opening"),
    FIELD("welded on the rafter"), FIELD("welded on the column"), FIELD("welded on the gable post"),
};
const char* const kNotes[] = {
    FIELD("the frame has no answer: %1"),
    FIELD("where a block is narrower than the frost strip's bars reach they run through it and lap with the next strip's"),
    FIELD("none of the bolts and plates tried carries one of the frame's joints"),
    FIELD("the gussets of the bracing are parts of their own: they are welded to the frames' webs"),
    FIELD("the cladding is not modelled: 'sheets' puts it in"),
    FIELD("the sheets are drawn as they cover, butted: their laps and the drip at the foot are left out"),
    FIELD("the jambs of gates and doors stand on the floor with two anchors M12 each; the gate, door and windows themselves are bought"),
    FIELD("no block of a sensible size carries a foundation: a deeper one, ties in the floor or better ground"),
    FIELD("the channels round the openings do not fit the rails: one of about their height"),
    FIELD("a gable without posts has no rails to frame an opening with"), FIELD("an opening is too wide for its place"), FIELD("the channels round the openings are unknown"), FIELD("no rail runs over an opening: it is too high"),
    FIELD("no rail runs under a window: it is too low"), FIELD("every bay of the wall is braced or taken: no place for an opening"),
    FIELD("the gables' rails come up to the last height that fits between two posts; over it the sheets hang on the rafter's edge strip"),
    FIELD("where the bracing's gussets hold the rafter no fly brace stands beside them"),
    FIELD("the gable's post does not fit under the rafter there: a deeper one"),
    FIELD("the bracing's diagonals are modelled of angles alone"),
    FIELD("the bracing meets the frames near its nodes, not in them: clear of the haunch, the ridge and the base"),
    // Why a piece has no NC file (geom/NcExport.cpp).
    FIELD("a plane through it gives no outline"), FIELD("it is in more pieces than one"), FIELD("its section is unknown"), FIELD("it is no straight extrusion"),
    FIELD("a round tube with holes or shaped ends: its cut is on the drawing"), FIELD("it is neither a plate nor a profile of the tables"),
    FIELD("it has features other than extrusions and cuts"), FIELD("nothing of it is left"), FIELD("it is no ctrl3D part"), FIELD("its file has %1 kg and the part %2 kg: check it"),
    FIELD("one of the braced bays; the frames beside it are plain profiles, only to show where it sits"),
    FIELD("a purlin of I section has its flange notched beside the cleat"),
};

const Vec kHall = {0, 0, 1};

void bolted(JointModel& model, BoltSet&& bolts) {
    JointModel own;
    bolts.moveTo(own);
    put(model, std::move(own.parts), {Transform{}});
}

struct FrameSolids {
    JointPart column, rafter;            // each in its own coordinates
    Transform columnAt, rafterAt;        // of the left ones
    std::vector<JointPart> fixings;      // bolts, anchors, grout of one frame, all placed
    Vec top{}, ridge{};                  // the column's highest corner, the ridge's
    double ridgeAxis = 0.0;
    double eaves = 0.0, slope = 0.0;
    std::vector<JointView> details;      // the corner, the ridge and the base, with their own drawings' dimensions
};

// What a joint's own drawing says in its first view, put on a detail of the hall's.
JointView detailOf(const JointModel& joint, const Transform& stands, const Vec& about, double radius, char letter) {
    JointView out = seen("front");
    out.about = about, out.radius = radius, out.letter = letter, out.denominator = 10.0;
    const auto within = [&](const Vec3d& p) { return std::hypot(p[0] - about[0], p[1] - about[1]) < 0.92 * radius; };
    if (joint.views.empty()) return out;
    const JointView& own = joint.views.front();
    for (JointDimension each : own.dimensions) {
        std::vector<Vec3d> kept;
        for (const Vec3d& p : each.points)
            if (const Vec3d q = stands.apply(p); within(q)) kept.push_back(q);
        if (kept.size() < 2 || kept.size() < each.points.size()) continue;
        each.points = std::move(kept);
        if (!each.vertical) each.before = true;   // the detail's letter stands over it
        out.dimensions.push_back(std::move(each));
    }
    // The plate's height with its rows of bolts, from the view onto it.
    if (letter != 'C' && joint.views.size() > 1)
        for (JointDimension each : joint.views[1].dimensions) {
            if (!each.vertical || each.points.size() < 4) continue;
            for (Vec3d& p : each.points) p = stands.apply(p);
            if (!std::all_of(each.points.begin(), each.points.end(), within)) continue;
            each.near = false, each.before = false;
            out.dimensions.push_back(std::move(each));
            break;
        }
    for (JointWeld each : own.welds)
        if (each.at = stands.apply(each.at); within(each.at)) out.welds.push_back(std::move(each));
    for (JointCallout each : own.callouts)
        if (each.at = stands.apply(each.at); within(each.at)) out.callouts.push_back(std::move(each));
    return out;
}

Transform turnedRound(double span) { return Transform::translation(span, 0, 0) * Transform::rotation(0, 1, 0, kPi); }

std::optional<FrameSolids> frameSolids(const PortalFrame& f, const PortalJoints& joints, std::string* error) {
    const auto col = rolledDimensions(f.columnKind, f.columnSize), raf = rolledDimensions(f.rafterKind, f.rafterSize);
    if (!col || !raf) return refuse<FrameSolids>(error, "the column is unknown");
    FrameSolids out;
    const double slope = f.slope * kPi / 180.0, tan = std::tan(slope), cos = std::cos(slope);
    const EndPlateJoint &corner = joints.corner, &ridge = joints.ridge;
    const ColumnBase& base = joints.base;
    out.eaves = f.eaves, out.slope = slope;
    const double plate = col->h / 2.0 + corner.tp, atPlate = f.eaves + plate * tan;       // the corner's plate and the axis there
    const double toRidge = f.span / 2.0 - ridge.tp, atRidge = f.eaves + toRidge * tan;
    const double along1 = (toRidge - plate) / cos + raf->h * tan / 2.0 + 0.4 * raf->h;     // past the ridge's plate, cut off there
    const auto cornerModel = endPlateModel(corner, along1, error, atPlate - base.tp);
    if (!cornerModel) return std::nullopt;
    const auto ridgeModel = endPlateModel(ridge, 0.0, error);
    if (!ridgeModel) return std::nullopt;
    const auto baseModel = columnBaseModel(base, 0.0, error);
    if (!baseModel) return std::nullopt;
    // From the corner's own coordinates (the beam along z from its plate) into the hall's.
    const Transform fromCorner = placedBy({0, 0, -1}, {0, 1, 0}, {1, 0, 0}, {plate, atPlate, 0});
    const Transform fromRidge = placedBy({0, 0, 1}, {0, 1, 0}, {-1, 0, 0}, {toRidge, atRidge, 0});
    const Transform fromBase = placedBy({0, 0, 1}, {1, 0, 0}, {0, 1, 0}, {0, base.tp, 0});
    out.columnAt = out.rafterAt = fromCorner;
    const double around = std::max(1.25 * raf->h, 0.8 * (raf->h + f.haunchDepth));
    out.details.push_back(detailOf(*cornerModel, fromCorner, {plate, atPlate - 0.5 * f.haunchDepth, 0}, around, 'A'));
    out.details.push_back(detailOf(*ridgeModel, fromRidge, {f.span / 2.0, atRidge, 0}, 0.9 * raf->h, 'B'));
    out.details.push_back(detailOf(*baseModel, placedBy({0, 0, -1}, {0, 1, 0}, {1, 0, 0}, {0, base.tp, 0}), {0, 0, 0}, std::max(1.3 * col->h, 1.1 * base.hef), 'C'));
    const Transform round = turnedRound(f.span);
    for (const JointPart& each : cornerModel->parts) {
        if (each.name.find(" with haunch") != std::string::npos || each.name.find(" with end plate") != std::string::npos) out.rafter = each;
        else if (each.name.find(" column") != std::string::npos) out.column = each;
        else {
            JointPart copy = each;
            copy.places.clear();
            for (const Transform& p : each.places) {
                copy.places.push_back(fromCorner * p);
                copy.places.push_back(round * fromCorner * p);
            }
            out.fixings.push_back(std::move(copy));
        }
    }
    graft(out.rafter.part, ridgeModel->parts.front().part, fromCorner.inverse() * fromRidge, {"Beam"});
    graft(out.column.part, baseModel->parts.front().part, fromCorner.inverse() * fromBase, {"Column"});
    JointModel joined;
    put(joined, std::move(out.fixings), {Transform{}});
    std::vector<JointPart> bolts(std::next(ridgeModel->parts.begin()), ridgeModel->parts.end());
    put(joined, std::move(bolts), {fromRidge});
    // The base's other parts stand in its own assembly, y up.
    std::vector<JointPart> under;
    for (std::size_t i = 1; i < baseModel->parts.size(); ++i)
        {
            under.push_back(baseModel->parts[i]);
            if (under.back().name == "Foundation") under.back().name = "Foundation under the columns", under.back().part.setName(under.back().name);
        }
    const Transform stood = placedBy({0, 0, 1}, {0, 1, 0}, {-1, 0, 0}, {0, base.tp, 0});
    put(joined, std::move(under), {stood, round * stood});
    out.fixings = std::move(joined.parts);
    const std::string rafterName = beamName(f.rafterKind, f.rafterSize) + " rafter";
    out.rafter.name = rafterName;
    out.rafter.part.setName(rafterName);
    out.rafter.places.clear();
    out.column.places.clear();
    // Each along Z of its own, so that it lies on the workshop's paper.
    const auto lain = [&](JointPart& part, Transform& stands, const Transform& own) {
        JointPart moved = piece(part.name);
        graft(moved.part, part.part, own.inverse() * stands, {});
        part = std::move(moved);
        stands = own;
    };
    lain(out.rafter, out.rafterAt, placedBy({0, 0, -1}, {-std::sin(slope), cos, 0}, {cos, std::sin(slope), 0}, {plate, atPlate, 0}));
    lain(out.column, out.columnAt, placedBy({0, 0, -1}, {-1, 0, 0}, {0, 1, 0}, {0, 0, 0}));
    for (JointPart* each : {&out.rafter, &out.column}) forWorkshop(*each, "right", f.grade), each->corners = true;
        out.column.plateAlso = "bottom";  // the holes in its flange
    // The highest corners there are, for the drawing: of the column's cap and of the ridge's plate.
    const auto highest = [](const Document& part, const Transform& t, const std::string& but) {
        Vec best = {0, -1e9, 0};
        for (const Feature& each : part.features()) {
            if (each.type != FeatureType::Extrude || each.name == but) continue;
            const Feature* drawn = each.sketches.empty() ? nullptr : part.find(each.sketches.front());
            if (drawn == nullptr || !drawn->sketch || !drawn->sketch->frame) continue;
            const double depth = each.params.count("depth") ? each.params.at("depth") : 0.0;
            for (const auto& line : drawn->sketch->lines)
                for (const double up : {0.0, depth}) {
                    const Vec at = t.apply(drawn->sketch->frame->point(line.a, up));
                    if (at[1] > best[1] + 1e-6 || (at[1] > best[1] - 1e-6 && at[0] < best[0])) best = at;
                }
        }
        return best;
    };
    out.top = highest(out.column.part, out.columnAt, "");
    out.ridge = highest(ridgeModel->parts.front().part, fromRidge, "Beam");
    out.ridgeAxis = f.eaves + f.span / 2.0 * tan;
    return out;
}

// --- Purlins and rails on their cleats ---------------------------------------------------------------

// Its web's back on the line, its flanges to one side.
bool isBacked(ToolboxKind kind) { return kind == ToolboxKind::Channel || kind == ToolboxKind::ChannelN || kind == ToolboxKind::CPurlin; }
// Which way of its web the cleat stands: under the way it would slide, but a Z is turned round, its upper
// flange up the slope over the cleat.
Vec cleatWay(const Purlin& p, const Vec& d) { return p.kind == ToolboxKind::ZPurlin ? Vec{-d[0], -d[1], -d[2]} : d; }

struct CleatBolts {
    double z = 0.0, apart = 0.0;   // from the frame's plane; one over the other
    double plate = 0.0, high = 0.0;  // the cleat's half width along the hall, its height
};
CleatBolts cleatBolts(const Purlin& p) {
    const BoltSize* b = boltOf(p.bolt);
    const auto d = rolledDimensions(p.kind, p.size);
    const double h = d ? d->h : [&] {
        const auto t = tubeSize(p.kind, p.size);
        return t ? t->h : 100.0;
    }();
    CleatBolts out;
    const double edge = std::ceil(2.0 * b->d0 / 5.0) * 5.0;
    out.z = 5.0 + edge;
    out.apart = std::max(std::ceil(2.4 * b->d0 / 5.0) * 5.0, std::min(h - 2.0 * (d ? d->tf + d->r : 10.0) - 2.4 * b->d0, 3.0 * b->d0 + 20.0));
    out.plate = std::max(p.cleatWidth / 2.0, out.z + edge);
    if (isColdFormed(p.kind)) out.apart = std::min(h - 2.0 * (d->tf + d->r + 5.0) - 3.0 * b->d0, 3.0 * b->d0 + 20.0);
    out.high = h / 2.0 + out.apart / 2.0 + 1.5 * b->d0;
    if (p.kind == ToolboxKind::ZPurlin) out.high = std::min(out.high, h - d->tf - d->r - 3.0);
    return out;
}

// The cleat welded on a frame's member, in the member's own coordinates: 'on' is on its flange under
// the purlin's web, n away from the flange, d the way the purlin would slide: the cleat stands there.
void addCleat(Document& part, const Transform& into, const Purlin& p, const Vec& on, const Vec& n, const Vec& d, const std::string& name) {
    const CleatBolts c = cleatBolts(p);
    const auto s = rolledDimensions(p.kind, p.size);
    const auto t = tubeSize(p.kind, p.size);
    const bool channel = isBacked(p.kind);
    const double web = channel ? 0.0 : s ? s->tw / 2.0 : t ? t->b / 2.0 : 0.0;    // the web's face from the line
    const BoltSize* b = boltOf(p.bolt);
    const double h = s ? s->h : t ? t->h : 100.0;
    // Drawn on the plane by the web, growing the way d.
    const bool right = dot(cross(n, kHall), d) > 0.0;
    Sketch plate = right ? at(plus(on, d, web), n, kHall) : at(plus(on, d, web), kHall, n);
    const auto point = [&](double up, double z) { return right ? Point2{up, z} : Point2{z, up}; };
    outline(plate, {point(0, -c.plate), point(c.high, -c.plate), point(c.high, c.plate), point(0, c.plate)});
    for (const double z : {-c.z, c.z})
        for (const double up : {-0.5, 0.5}) plate.circles.push_back({point(h / 2.0 + up * c.apart, z), b->d0 / 2.0});
    Document own(DocumentType::Part, name);
    extrude(own, std::move(plate), p.cleat, name);
    // Its two fillets along the hall.
    const double leg = p.weld * std::sqrt(2.0);
    for (const double side : {0.0, 1.0}) {
        const Vec foot = plus(plus(on, d, web + (side > 0.0 ? p.cleat : 0.0)), kHall, -c.plate);
        const Vec away = side > 0.0 ? d : Vec{-d[0], -d[1], -d[2]};
        const bool turn = dot(cross(away, n), kHall) > 0.0;
        Sketch weld = turn ? at(foot, away, n) : at(foot, n, away);
        outline(weld, {{0, 0}, {leg, 0}, {0, leg}});
        if (side > 0.0) extrude(own, std::move(weld), 2.0 * c.plate, "Weld");   // the other one would be under the purlin's flange
    }
    graft(part, own, into, {});
}

// The purlin from frame to frame, in coordinates of its own: Z along it from the frame's plane, Y its
// height from the flange it lies on, X against the way it would slide.
struct PurlinEnds {
    std::array<double, 2> over{0.0, 0.0};      // how far past the frame's plane it reaches (0: it stops short of it)
    std::array<bool, 2> fly{false, false};     // a fly brace's plate under it by that end
    // By an opening in the middle of its span: 1 stops at the opening's near jamb, 2 begins at its far
    // one, 0 runs through; then it may have the plates the jambs' ends are bolted to, up and down.
    double open = 0.0;                         // mm, how wide
    int part = 0;
    bool up = false, down = false;
    bool operator<(const PurlinEnds& o) const { return std::tie(open, part, up, down, over, fly) < std::tie(o.open, o.part, o.up, o.down, o.over, o.fly); }
};

// The channels round an opening against the rails: out from the rails' inside plane.
struct JambShape {
    bool on = false;
    RolledDimensions d{};
    double rail = 160.0, railWide = 80.0;      // the rail's height and width
    double lower = 0.0, upper = 0.0;           // of the rail's web from its line, down and up
    double tipLow = 0.0, tipHigh = 0.0;        // of its flanges, the same
    double middle = 0.0;                       // the channel's middle, out from the rails' plane
    double wide = 100.0, gauge = 60.0;         // mm: of the plates between the flanges, of their two bolts
    double t = 8.0, edge = 28.0, d0 = 14.0;
    std::string rail1;                         // the size of a thin rail the jambs end on, when it is another
    double more = 0.0;                         // mm, how much thicker its sheet is
    bool angles = false;                       // bolted on a rail too thin to weld on
};
JambShape jambShape(const HallOpenings& o, const Purlin& rail) {
    JambShape out;
    const auto d = rolledDimensions(ToolboxKind::Channel, o.jamb);
    const auto s = rolledDimensions(rail.kind, rail.size);
    const auto t = tubeSize(rail.kind, rail.size);
    const BoltSize* bolt = boltOf("M12");
    if (!d || (!s && !t)) return out;
    const bool channel = isBacked(rail.kind);
    out.d = *d;
    out.rail = s ? s->h : t->h, out.railWide = s ? s->b : t->b;
    out.lower = channel ? 0.0 : s ? s->tw / 2.0 : t->b / 2.0;
    out.upper = channel ? s->tw : out.lower;
    out.tipLow = channel ? 0.0 : out.railWide / 2.0, out.tipHigh = channel ? out.railWide : out.railWide / 2.0;
    out.middle = out.rail - d->h / 2.0;       // flush with the rails outside, where the sheets are
    out.d0 = bolt->d0, out.edge = std::ceil(2.0 * bolt->d0);
    out.angles = isColdFormed(rail.kind);
    if (const auto one = coldDimensions(rail.kind, rail.size), other = coldDimensions(rail.kind, o.rail); one && other && one->h == other->h && o.rail != rail.size) out.rail1 = o.rail, out.more = other->t - one->t;
    const double inRail = out.angles ? coldDimensions(rail.kind, rail.size)->c + 4.0 : s ? s->tf + s->r + 3.0 : 0.0, inJamb = d->tf + d->r + 3.0;
    const double low = std::max(inRail, out.rail - d->h + inJamb), high = out.rail - std::max(inRail, inJamb);
    out.wide = 2.0 * std::min(out.middle - low, high - out.middle);
    out.gauge = std::min(80.0, out.wide - 3.0 * bolt->d0);
    out.on = out.gauge >= 2.2 * bolt->d0;
    return out;
}

// A fly brace beside a member: in the plane of the purlin's web, z along the hall from the member's web
// and n up from its outside flange. Its two bolts and the plates they go through.
struct FlyShape {
    bool on = false;
    double t = 8.0, g = 0.0, e1 = 0.0, length = 0.0, d0 = 0.0, off = 0.0;   // 'off': the plane from the purlin's line
    Point2 low, high, along;              // (z, n)
    std::vector<Point2> onMember, onPurlin;
    double web = 0.0;                     // mm: bolted on the purlin's own web, this thick, both on its cleat's side (0: on a plate under it)
    RolledDimensions angle{};
};
FlyShape flyShape(const FlyBrace& b, const RolledDimensions& m, const Purlin& p) {
    FlyShape out;
    const auto s = rolledDimensions(b.kind, b.size);
    const BoltSize* bolt = boltOf(b.bolt);
    if (!s || bolt == nullptr) return out;
    out.angle = *s;
    const double leg = std::max(s->h, s->b), edge = std::ceil(1.7 * bolt->d0), r = std::sqrt(0.5);
    out.t = b.plate, out.g = flyGauge(b), out.d0 = bolt->d0;
    out.e1 = std::ceil(2.0 * bolt->d0 / 5.0) * 5.0;
    if (isBacked(p.kind)) out.off = -0.3 * rolledDimensions(p.kind, p.size)->b;
    const auto cold = coldDimensions(p.kind, p.size);
    if (cold) out.web = cold->t, out.off = (p.kind == ToolboxKind::ZPurlin ? cold->t / 2.0 : 0.0) - b.plate / 2.0;
    const double reach = (out.e1 + std::max(out.g, leg - out.g)) * r;
    out.along = {r, r};
    out.low = {std::max(0.35 * m.b, m.tw / 2.0 + reach + 12.0), -m.h + m.tf + reach + 6.0};
    const double top = cold ? cold->h / 2.0 : -(reach + 6.0);
    out.high = {out.low.x + top - out.low.y, top};
    out.length = (out.high.x - out.low.x) / r + 2.0 * out.e1;
    const double foot = -m.h + m.tf, far = out.low.x + edge, up = out.low.y + edge, snip = m.r + 2.0;
    out.onMember = {{m.tw / 2.0 + snip, foot}, {std::min(m.b / 2.0, far), foot}};
    if (far > m.b / 2.0 + 1.0) out.onMember.push_back({far, std::max(foot, out.low.y - edge)});
    out.onMember.insert(out.onMember.end(), {{far, up}, {m.tw / 2.0, up}, {m.tw / 2.0, foot + snip}});
    const double wide = std::max(40.0, 1.4 * edge);
    if (!cold) out.onPurlin = {{out.high.x - wide, 0.0}, {out.high.x - edge, top - edge}, {out.high.x + edge, top - edge}, {out.high.x + wide, 0.0}};
    out.on = true;
    return out;
}
// A plate standing in the plane of n and the hall's way through 'on', its corners and hole (z, n), in the
// middle of that plane, and its two welds to the flange it stands on.
void flyPlate(Document& part, const Transform& into, const FlyShape& f, const Vec& on, const Vec& n, const Vec& d, const std::vector<Point2>& corners, const Point2& hole, double from, double way) {
    const bool right = dot(cross(n, kHall), d) > 0.0;
    const Vec o = plus(on, d, f.off - f.t / 2.0);
    Sketch plate = right ? at(o, n, kHall) : at(o, kHall, n);
    const auto point = [&](const Point2& p) { return right ? Point2{p.y, from + way * p.x} : Point2{from + way * p.x, p.y}; };
    std::vector<Point2> drawn;
    for (const Point2& each : corners) drawn.push_back(point(each));
    outline(plate, drawn);
    plate.circles.push_back({point(hole), f.d0 / 2.0});
    Document own(DocumentType::Part, "plate");
    extrude(own, std::move(plate), f.t, "Fly brace plate");
    graft(part, own, into, {});
}

constexpr double kAngleFoot = 60.0;   // mm of a jamb's angle along the rail
// Of its feet on the rail: (Y, Z).
std::vector<Point2> jambAngleHoles(const Purlin& p, const PurlinEnds& ends, const JambShape& jamb) {
    std::vector<Point2> out;
    for (const double way : {-1.0, 1.0})
        for (const double side : {-0.5, 0.5}) out.push_back({jamb.middle + side * jamb.gauge, p.span / 2.0 + way * (ends.open / 2.0 + jamb.d.tw + kAngleFoot - 22.0)});
    return out;
}

JointPart purlinPart(const Purlin& p, const std::string& name, const std::string& what, const PurlinEnds& ends = {}, const FlyShape& fly = {}, const JambShape& jamb = {}) {
    const auto s = rolledDimensions(p.kind, p.size);
    const auto t = tubeSize(p.kind, p.size);
    const double h = s ? s->h : t ? t->h : 100.0, w = s ? s->tw : t ? t->b : 5.0;
    const CleatBolts c = cleatBolts(p);
    const BoltSize* b = boltOf(p.bolt);
    JointPart out = piece(name);
    const double gap = 5.0, near = (p.span - ends.open) / 2.0 - jamb.d.b - 10.0, far = p.span - near;     // its ends beside an opening
    const std::array<bool, 2> has = {ends.part != 2, ends.part != 1};                                       // that end, on its cleat
    const double start = !has[0] ? far : ends.over[0] > 0.0 ? -ends.over[0] : gap, stop = !has[1] ? near : p.span + (ends.over[1] > 0.0 ? ends.over[1] : -gap);
    // Of thicker sheet than the others it keeps its face on the cleat.
    const double aside = p.kind == ToolboxKind::ZPurlin && !jamb.rail1.empty() && p.size == jamb.rail1 ? jamb.more / 2.0 : 0.0;
    barOn(out.part, p.kind, p.size, {aside, h / 2.0, start}, {0, 0, 1}, {0, 1, 0}, stop - start, what);
    Sketch holes = at({w + 200.0, 0, 0}, {0, 1, 0}, {0, 0, 1});
    std::vector<double> across = {has[0] ? c.z : far + jamb.edge, has[1] ? p.span - c.z : near - jamb.edge};
    if (has[0] && ends.over[0] > 0.0) across.push_back(-c.z);     // it runs through over the cleat
    if (has[1] && ends.over[1] > 0.0) across.push_back(p.span + c.z);
    for (const double z : across)
        for (const double up : {-0.5, 0.5}) holes.circles.push_back({{h / 2.0 + up * c.apart, z}, b->d0 / 2.0});
    feature(out.part, FeatureType::Cut, std::move(holes), 2.0 * (w + 200.0), "Bolt holes");
    const bool channel = isBacked(p.kind);
    if (s && !channel) {
        // The cleat stands by the web: its flange goes there, and the root radius.
        for (const std::size_t end : {std::size_t{0}, std::size_t{1}}) {
            if (!has[end]) continue;
            const double out0 = ends.over[end] > 0.0 ? c.plate + 5.0 : -gap + 1.0;     // from the frame's plane outwards
            const double z0 = end == 0 ? -out0 : p.span - c.plate - 5.0, z1 = end == 0 ? c.plate + 5.0 : p.span + out0;
            Sketch notch = at({-s->tw / 2.0, 0, 0}, {0, 1, 0}, {0, 0, 1});
            rectangle(notch, -1.0, z0, s->tf + s->r, z1);
            feature(out.part, FeatureType::Cut, std::move(notch), s->b, "Flange notch");
        }
    }
    if (fly.on)
        for (const std::size_t end : {std::size_t{0}, std::size_t{1}})
            if (ends.fly[end] && has[end] && fly.web > 0.0) {
                Sketch hole = at({w + 200.0, 0, 0}, {0, 1, 0}, {0, 0, 1});
                hole.circles.push_back({{fly.high.y, end == 0 ? fly.high.x : p.span - fly.high.x}, fly.d0 / 2.0});
                feature(out.part, FeatureType::Cut, std::move(hole), 2.0 * (w + 200.0), "Bolt holes");
            } else if (ends.fly[end] && has[end]) flyPlate(out.part, Transform{}, fly, {0, 0, 0}, {0, 1, 0}, {-1, 0, 0}, fly.onPurlin, fly.high, end == 0 ? 0.0 : p.span, end == 0 ? 1.0 : -1.0);
    if (jamb.angles && (ends.up || ends.down)) {
        Sketch round = at({w + 200.0, 0, 0}, {0, 1, 0}, {0, 0, 1});
        for (const Point2& each : jambAngleHoles(p, ends, jamb)) round.circles.push_back({each, jamb.d0 / 2.0});
        feature(out.part, FeatureType::Cut, std::move(round), 2.0 * (w + 200.0), "Bolt holes");
    }
    // What an opening's jambs are bolted to: between its flanges on the web, past their tips.
    for (const bool up : {false, true}) {
        if (jamb.angles) break;
        if (!jamb.on || !(up ? ends.up : ends.down)) continue;
        const double web = up ? jamb.upper : -jamb.lower, tip = (up ? jamb.tipHigh : -jamb.tipLow) + (up ? 1.0 : -1.0) * (10.0 + 2.0 * (jamb.edge - 4.0)), hole = tip - (up ? 1.0 : -1.0) * (jamb.edge - 4.0);
        for (const double z : {(p.span - ends.open) / 2.0 - jamb.d.tw - jamb.t, (p.span + ends.open) / 2.0 + jamb.d.tw}) {
            Sketch plate = at({0, 0, z}, {1, 0, 0}, {0, 1, 0});
            rectangle(plate, std::min(web, tip), jamb.middle - jamb.wide / 2.0, std::max(web, tip), jamb.middle + jamb.wide / 2.0);
            for (const double side : {-0.5, 0.5}) plate.circles.push_back({{hole, jamb.middle + side * jamb.gauge}, jamb.d0 / 2.0});
            extrude(out.part, std::move(plate), jamb.t, "Jamb's plate");
        }
    }
    forWorkshop(out, "right", isColdFormed(p.kind) ? kColdGrade : p.grade);
    if (ends.up || ends.down) out.corners = true;
    return out;
}
// The angle a jamb's end is bolted to on a thin rail: one leg on its web, the other past its flanges'
// tips. Along X of the rail from its web, Y its height, Z along it; 'first' the one by the bay's start.
JointPart jambAngle(const JambShape& jamb, bool up, double way, Transform& stands, const Purlin& p, const PurlinEnds& ends, bool first) {
    const double turn = (p.kind == ToolboxKind::ZPurlin ? -1.0 : 1.0) * (up ? 1.0 : -1.0);     // up on the wall in the rail's own X
    const bool far = !jamb.rail1.empty() && p.size == jamb.rail1 && (p.kind == ToolboxKind::ZPurlin ? !up : up);   // the web's face away from its cleat
    const double web = (up ? jamb.upper : jamb.lower) + (far ? jamb.more : 0.0), tip = (up ? jamb.tipHigh : jamb.tipLow) + 10.0 + 2.0 * (jamb.edge - 4.0), long1 = tip - web;
    const double z = first ? (p.span - ends.open) / 2.0 - jamb.d.tw : (p.span + ends.open) / 2.0 + jamb.d.tw;                 // the face the jamb's web lies on
    JointPart out = piece("Jamb's angle " + text(jamb.t) + " x " + text(std::round(long1)) + " x " + text(std::round(jamb.wide)));
    static_cast<void>(way);
    // Two plates welded: X away from the web, Y along the rail away from the jamb, Z the rail's height.
    Sketch leg = at({0, jamb.t, 0}, {1, 0, 0}, {0, 0, 1}), foot = at({0, 0, 0}, {0, 1, 0}, {0, 0, 1});
    rectangle(leg, 0.0, 0.0, long1, jamb.wide);
    rectangle(foot, jamb.t, 0.0, kAngleFoot, jamb.wide);
    for (const double side : {-0.5, 0.5}) {
        leg.circles.push_back({{long1 - (jamb.edge - 4.0), jamb.wide / 2.0 + side * jamb.gauge}, jamb.d0 / 2.0});
        foot.circles.push_back({{kAngleFoot - 22.0, jamb.wide / 2.0 + side * jamb.gauge}, jamb.d0 / 2.0});
    }
    extrude(out.part, std::move(leg), jamb.t, "Jamb's angle");
    extrude(out.part, std::move(foot), jamb.t, "Jamb's angle");
    forWorkshop(out, "front", p.grade);
    const Vec x = {turn, 0, 0}, y = {0, 0, first ? -1.0 : 1.0}, high = cross(x, y);
    stands = placedBy(x, y, high, {turn * web, jamb.middle - high[1] * jamb.wide / 2.0, z});
    return out;
}

// The bars of one profile, those that are alike together; named and numbered when all are there.
struct PurlinKinds {
    std::map<std::pair<long, PurlinEnds>, std::vector<Transform>> all;
    void finish(JointModel& model, const Purlin& p, const std::string& name, const std::string& what, const FlyShape& fly, const JambShape& jamb, bool fasteners) {
        int number = 0;
        std::vector<JointPart> angles;
        BoltSet feet("M12", "8.8");
        for (auto& [key, places] : all) {
            Purlin one = p;
            one.span = static_cast<double>(key.first) / 10.0;
            const bool framing = !jamb.rail1.empty() && (key.second.up || key.second.down);
            if (framing) one.size = jamb.rail1;
            JointPart bar = purlinPart(one, all.size() > 1 ? (framing ? beamName(one.kind, one.size) + name.substr(beamName(p.kind, p.size).size()) : name) + " " + std::to_string(++number) : name, what, key.second, fly, jamb);
            if (jamb.angles && (key.second.up || key.second.down)) {
                for (const bool up : {false, true}) {
                    if (!(up ? key.second.up : key.second.down)) continue;
                    for (const bool first : {true, false}) {
                        Transform stands;
                        JointPart made = jambAngle(jamb, up, 1.0, stands, one, key.second, first);
                        auto known = std::find_if(angles.begin(), angles.end(), [&](const JointPart& each) { return each.name == made.name; });
                        if (known == angles.end()) angles.push_back(std::move(made)), known = std::prev(angles.end());
                        for (const Transform& place : places) {
                            const Transform whole = place * stands;
                            known->places.push_back(whole);
                            if (!fasteners) continue;
                            for (const double side : {-0.5, 0.5}) feet.add(whole.apply({jamb.t, kAngleFoot - 22.0, jamb.wide / 2.0 + side * jamb.gauge}), turned(whole, {1, 0, 0}), jamb.t + rolledDimensions(one.kind, one.size)->tw);
                        }
                    }
                }
            }
            bar.places = std::move(places);
            put(model, {bar}, {Transform{}});
        }
        if (!angles.empty()) put(model, std::move(angles), {Transform{}});
        if (fasteners && jamb.angles) bolted(model, std::move(feet));
        all.clear();
    }
};

// Puts purlins on every frame at 'on' (their web's foot on the flange) and their bolts.
// 'endsOf' says what a line's bar has at its two ends, the one by the bay's first frame first.
using EndsOf = std::function<std::vector<PurlinEnds>(std::size_t line, int bay, bool back)>;
void placePurlins(JointModel& model, PurlinKinds& kinds, const Purlin& p, const std::vector<std::array<Vec, 3>>& lines, int bays, double spacing, bool fasteners, const std::vector<Transform>& halves,
                  const EndsOf& endsOf = {}, const JambShape& jamb = {}) {
    const CleatBolts c = cleatBolts(p);
    const auto s = rolledDimensions(p.kind, p.size);
    const auto t = tubeSize(p.kind, p.size);
    const bool channel = isBacked(p.kind);
    const double h = s ? s->h : t ? t->h : 100.0;
    const double web = channel ? 0.0 : s ? s->tw / 2.0 : t ? t->b / 2.0 : 0.0, thick = channel ? s->tw : 2.0 * web;
    BoltSet bolts(p.bolt, p.boltClass);
    for (const Transform& half : halves) {
        // The right half is turned round: its bays run the other way from the hall's other end.
        const bool back = turned(half, kHall)[2] < 0.0;
        for (std::size_t line = 0; line < lines.size(); ++line) {
            const auto& [on, n, d] = lines[line];
            const Vec against = {-d[0], -d[1], -d[2]};
            // X × Y = Z has to hold: seen the other way round the purlin is turned end for end.
            const bool right = dot(cross(against, n), kHall) > 0.0;
            for (int bay = 0; bay < bays; ++bay) {
                const double z0 = (back ? -1.0 : 1.0) * bay * spacing - (back ? spacing : 0.0);
                const Vec start = plus(on, kHall, right ? z0 : z0 + spacing);
                const Vec along1 = right ? kHall : Vec{0, 0, -1};
                for (const PurlinEnds& world : endsOf ? endsOf(line, bay, back) : std::vector<PurlinEnds>{{}}) {
                PurlinEnds own = world;
                const double sheet = !jamb.rail1.empty() && (world.up || world.down) ? rolledDimensions(p.kind, jamb.rail1)->tw : thick;
                if (right == back) {
                    std::swap(own.over[0], own.over[1]), std::swap(own.fly[0], own.fly[1]);
                    if (own.part != 0) own.part = 3 - own.part;
                }
                kinds.all[{std::lround(p.span * 10.0), own}].push_back(half * placedBy(against, n, along1, start));
                if (!fasteners) continue;
                const double near = (spacing - world.open) / 2.0 - jamb.d.b - 10.0;
                // As the bays run in the half's own coordinates: a half turned round has its far end first.
                PurlinEnds mine = world;
                if (back) {
                    std::swap(mine.over[0], mine.over[1]);
                    if (mine.part != 0) mine.part = 3 - mine.part;
                }
                std::vector<double> across = {mine.part == 2 ? spacing - near + jamb.edge : c.z, mine.part == 1 ? near - jamb.edge : spacing - c.z};
                if (mine.part != 2 && mine.over[0] > 0.0) across.push_back(-c.z);
                if (mine.part != 1 && mine.over[1] > 0.0) across.push_back(spacing + c.z);
                for (const double z : across) {
                    for (const double up : {-0.5, 0.5}) {
                        const Vec head = plus(plus(plus(on, n, h / 2.0 + up * c.apart), kHall, z0 + z), d, web + p.cleat);
                        bolts.add(half.apply(head), turned(half, d), p.cleat + sheet);
                    }
                }
                }
            }
        }
    }
    if (fasteners) bolted(model, std::move(bolts));
}

// --- Bracing ---------------------------------------------------------------------------------------------

std::vector<Point2> hullOf(std::vector<Point2> p) {
    std::sort(p.begin(), p.end(), [](const Point2& a, const Point2& b) { return a.x < b.x || (a.x == b.x && a.y < b.y); });
    std::vector<Point2> h(2 * p.size() + 1);
    std::size_t k = 0;
    const auto turn = [](const Point2& o, const Point2& a, const Point2& b) { return (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x); };
    for (std::size_t i = 0; i < p.size(); ++i) {
        while (k >= 2 && turn(h[k - 2], h[k - 1], p[i]) <= 1e-9) --k;
        h[k++] = p[i];
    }
    for (std::size_t i = p.size() - 1, low = k + 1; i-- > 0;) {
        while (k >= low && turn(h[k - 2], h[k - 1], p[i]) <= 1e-9) --k;
        h[k++] = p[i];
    }
    h.resize(k - 1);
    return h;
}

}  // namespace

bool crossBraces(JointModel& model, const HallBracing& b, const BracingBar& bar, bool roof, const BracePlane& plane, const std::vector<double>& nodes, bool fasteners, const std::vector<Transform>& places, std::string* error) {
    const BraceJoint j = bracingJoint(b, bar, roof);
    const auto g = braceGeometry(j);
    if (!g || (j.braceKind != ToolboxKind::EqualAngle && j.braceKind != ToolboxKind::UnequalAngle)) {
        if (error != nullptr) *error = "the bracing's diagonals are modelled of angles alone";
        return false;
    }
    const BoltSize* bolt = boltOf(j.size);
    const auto s = rolledDimensions(j.braceKind, j.braceSize);
    const double t = bar.gusset, S = plane.spacing, leg = std::max(s->h, s->b);
    const auto world = [&](double a, double z, double n) { return plus(plus(plus(plane.from, plane.e, a), kHall, z), plane.n, n); };
    std::map<std::pair<int, bool>, std::vector<Point2>> corners;       // of a gusset at a node, near or far: (a, z)
    std::map<std::pair<int, bool>, std::vector<Point2>> holes;
    BoltSet bolts(j.size, j.boltClass);
    const std::string profile = beamName(j.braceKind, j.braceSize);
    std::vector<JointPart> bars;
    for (std::size_t i = 0; i + 1 < nodes.size(); ++i) {
        for (const bool up : {true, false}) {
            const std::size_t first = up ? i : i + 1, second = up ? i + 1 : i;
            const double da = nodes[second] - nodes[first], L = std::hypot(da, S);
            const Point2 u{da / L, S / L};                                  // along the bar in (a, z)
            // The bar's end clear of the web by 15 with all its width.
            double end = (std::max(plane.web / 2.0 + 15.0, plane.clear) + leg * std::fabs(u.x)) / u.y;
            // Where two bars of neighbouring cells come to one node, each has the nuts of the other beside it.
            if (const double sin2 = 2.0 * std::fabs(u.x) * u.y; nodes.size() > 2 && std::fabs(u.x) < u.y && sin2 > 0.05)
                end = std::max(end, (std::max(g->g, leg - g->g) + fastenerOf(j.size)->washerOuter / 2.0 + 4.0) / sin2 - j.e1);
            const Vec dir = plus({plane.e[0] * u.x, plane.e[1] * u.x, plane.e[2] * u.x}, kHall, u.y);
            const Vec off = up ? plane.n : Vec{-plane.n[0], -plane.n[1], -plane.n[2]};
            const Vec flat = cross(off, dir);                               // the leg's way across the bar
            const double lift = up ? t / 2.0 : -t / 2.0;
            const Vec line = world(nodes[first], 0.0, lift);
            const double length = L - 2.0 * end;
            const std::string name = profile + " diagonal " + text(std::round(length));
            auto part = std::find_if(bars.begin(), bars.end(), [&](const JointPart& p) { return p.name == name; });
            if (part == bars.end()) {
                JointPart made = piece(name);
                // Along Z of its own, the leg on the gusset flat on x = 0 with the bolts' line on y = 0.
                barOn(made.part, j.braceKind, j.braceSize, {0, g->g, 0}, {0, 0, 1}, {1, 0, 0}, length, "Diagonal");
                Sketch round = at({s->tw + 1.0, 0, 0}, {0, 1, 0}, {0, 0, 1});
                for (int k = 0; k < j.rows; ++k)
                    for (const double z : {j.e1 + k * j.p1, length - j.e1 - k * j.p1}) round.circles.push_back({{0.0, z}, bolt->d0 / 2.0});
                feature(made.part, FeatureType::Cut, std::move(round), s->tw + 2.0, "Bolt holes");
                forWorkshop(made, "right", b.grade);
                bars.push_back(std::move(made));
                part = std::prev(bars.end());
            }
            part->places.push_back(placedBy(off, cross(dir, off), dir, plus(line, dir, end)));
            for (const bool far : {false, true}) {
                const auto key = std::pair{static_cast<int>(far ? second : first), far};
                const double z0 = far ? S : 0.0, a0 = nodes[far ? second : first], way = far ? -1.0 : 1.0;
                const double last = end + 2.0 * j.e1 + (j.rows - 1) * j.p1;
                for (const double side : {-1.0, 1.0}) corners[key].push_back({a0 + way * u.x * last - side * u.y * j.e2, z0 + way * u.y * last + side * u.x * j.e2});
                // On the web, as wide as the bar where it would meet it.
                for (const double side : {-1.0, 1.0}) corners[key].push_back({a0 + way * u.x * end + side * (j.e2 + 20.0), z0 + way * plane.web / 2.0});
                for (int k = 0; k < j.rows; ++k) {
                    const double r = end + j.e1 + k * j.p1;
                    const Point2 at{a0 + way * u.x * r, z0 + way * u.y * r};
                    holes[key].push_back(at);
                    // From the angle's side; the nut on the gusset's far one.
                    if (fasteners)
                        for (const Transform& p : places) bolts.add(p.apply(plus(world(at.x, at.y, lift), off, s->tw)), turned(p, off), s->tw + t);
                }
            }
        }
    }
    put(model, std::move(bars), places);
    int number = 0;
    for (const auto& [key, points] : corners) {
        JointPart plate = piece(std::string(roof ? "Gusset plate R" : "Gusset plate W") + std::to_string(++number) + " t" + text(t));
        // In the plane's own coordinates; the outline runs so that it grows towards n.
        const bool right = dot(cross(plane.e, kHall), plane.n) > 0.0;
        const Vec o = world(0.0, 0.0, -t / 2.0);
        Sketch body = right ? at(o, plane.e, kHall) : at(o, kHall, plane.e);
        std::vector<Point2> around = hullOf(points);
        if (!right)
            for (Point2& each : around) std::swap(each.x, each.y);
        outline(body, around);
        std::vector<Point2> kept;
        for (const Point2& each : holes[key]) {
            if (std::any_of(kept.begin(), kept.end(), [&](const Point2& k) { return std::hypot(k.x - each.x, k.y - each.y) < 1.0; })) continue;
            kept.push_back(each);
            body.circles.push_back({right ? each : Point2{each.y, each.x}, bolt->d0 / 2.0});
        }
        // In coordinates of its own, flat on the paper.
        const SketchFrame lies = *body.frame;
        body.frame = SketchFrame{{0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
        extrude(plate.part, std::move(body), t, "Loose plate");
        plate.places = {placedBy(lies.x, lies.y, lies.normal, lies.origin)};
        plate.plateFrom = "front", plate.grade = b.grade, plate.corners = true;
        put(model, {plate}, places);
    }
    if (fasteners) bolted(model, std::move(bolts));
    return true;
}

namespace {

// A post between two webs: a tube with an end plate at each end, bolted through the webs.
JointPart postPart(const HallBracing& b, double clear, const std::string& name, double& apart) {
    const auto t = tubeSize(b.postKind, b.postSize);
    const BoltSize* bolt = boltOf("M16");
    const double tp = 10.0;
    apart = t->h + 2.0 * 1.8 * bolt->d0;       // between its two bolts, along the member
    JointPart out = piece(name);
    barOn(out.part, b.postKind, b.postSize, {0, 0, tp}, {0, 0, 1}, {1, 0, 0}, clear - 2.0 * tp, "Post");
    for (const double z : {0.0, clear - tp}) {
        Sketch plate = at({0, 0, z}, {1, 0, 0}, {0, 1, 0});
        const double x = apart / 2.0 + 1.6 * bolt->d0, y = std::max(t->b / 2.0 + 5.0, 30.0);
        rectangle(plate, -x, -y, x, y);
        for (const double side : {-0.5, 0.5}) plate.circles.push_back({{side * apart, 0.0}, bolt->d0 / 2.0});
        extrude(out.part, std::move(plate), tp, "End plate");
    }
    forWorkshop(out, "right", b.grade);
    out.plateAlso = "front";          // the end plate
    return out;
}

// What the bracing has to know of the frames it stands between.
struct Braced {
    double eaves = 0.0, slope = 0.0, span = 0.0, spacing = 0.0;
    RolledDimensions col{}, raf{};
    double cornerPlate = 0.0, ridgePlate = 0.0, haunch = 0.0;   // mm
    bool webPlate = false;
    std::vector<double> held;      // mm over the base: fly braces at the column's inside flange, for the gussets to keep clear of
};
// Where the diagonals meet the rafter (from the eaves along it) and the column (over the base).
std::vector<double> roofNodes(const HallBracing& b, const Braced& f) {
    std::vector<double> nodes;
    const double cos = std::cos(f.slope), length = f.span / 2.0 / cos, first = f.col.h / 2.0 / cos + f.cornerPlate + 260.0, last = length - f.ridgePlate - 260.0;
    for (int i = 0; i <= b.panels / 2; ++i) nodes.push_back(std::clamp(length * 2.0 * i / b.panels, first, last));
    return nodes;
}
std::vector<double> wallNodes(const HallBracing& b, const Braced& f) {
    std::vector<double> tiers;
    double top = f.eaves + f.col.h / 2.0 * std::tan(f.slope) - f.raf.h / 2.0 / std::cos(f.slope) - f.haunch - 200.0;
    if (!f.held.empty() && top - f.held.back() < 390.0) top = f.held.back() - 390.0;
    for (int i = 0; i <= b.tiers; ++i) {
        double y = 260.0 + (top - 260.0) * i / b.tiers;
        for (const double at : f.held)
            if (i > 0 && i < b.tiers && std::fabs(y - at) < 390.0) y = at - 390.0;
        tiers.push_back(y);
    }
    return tiers;
}
std::vector<int> bracedBays(const HallBracing& b) {              // the first, the last, then from the front
    std::vector<int> out;
    for (int i = 0; i < b.braced; ++i) out.push_back(i % 2 == 0 ? i / 2 : b.bays - 1 - i / 2);
    return out;
}

// The roof's and the walls' crosses with their posts and gussets in these bays; the posts' holes in
// the rafter and the column of the frames beside them.
bool placeBracing(JointModel& model, const HallBracing& b, const BracingCheck& c, const Braced& f, Document& rafter, const Transform& rafterAt, Document& column, const Transform& columnAt, bool fasteners, std::string* error) {
    const RolledDimensions &col = f.col, &raf = f.raf;
    const double cos = std::cos(f.slope), sin = std::sin(f.slope);
    const Vec up = {-sin, cos, 0}, e = {cos, sin, 0};
    const Transform round = turnedRound(f.span);
    const auto post = tubeSize(b.postKind, b.postSize);
    if (!post) {
        if (error != nullptr) *error = "the column is unknown";
        return false;
    }
    // Under a diagonal's standing leg the flange, over the other one's the posts.
    const auto leg = rolledDimensions(b.roofKind, b.roofSize);
    const double low = -(raf.h / 2.0 - raf.tf - raf.r - (leg ? std::max(leg->h, leg->b) : 80.0) - 15.0), high = std::min(raf.h / 2.0 - raf.tf - raf.r - post->b / 2.0 - 12.0, raf.h / 4.0);
    const std::vector<double> nodes = roofNodes(b, f), tiers = wallNodes(b, f);
    // --- The posts and the eaves struts -----------------------------------------------------------------------
    const std::string tube = beamName(b.postKind, b.postSize);
    double apart = 0.0;
    const double stiff = f.eaves + col.h / 4.0 * std::tan(f.slope);        // between the corner's stiffeners
    const double webHalf = col.tw / 2.0 + (f.webPlate ? col.tw : 0.0);
    JointPart strut = postPart(b, f.spacing - raf.tw, tube + " post", apart);
    JointPart eaves = postPart(b, f.spacing - 2.0 * webHalf, tube + " strut", apart);
    const BoltSize* m16 = boltOf("M16");
    std::vector<Vec> postsAt;
    {
        Document own(DocumentType::Part, "holes");
        Sketch holes = at({0, 0, raf.tw}, {1, 0, 0}, {0, 1, 0});
        for (std::size_t i = 1; i < nodes.size(); ++i) {
            const double a = nodes[i] + (i + 1 == nodes.size() ? -110.0 : 0.0);
            const Vec o = {a * cos - sin * high, f.eaves + a * sin + cos * high, 0};
            postsAt.push_back(o);
            for (const double side : {-0.5, 0.5}) holes.circles.push_back({{o[0] + side * apart * cos, o[1] + side * apart * sin}, m16->d0 / 2.0});
        }
        feature(own, FeatureType::Cut, std::move(holes), 2.0 * raf.tw, "Post holes");
        graft(rafter, own, rafterAt.inverse(), {});
        Document other(DocumentType::Part, "holes");
        Sketch pair = at({0, 0, 3.0 * col.tw}, {1, 0, 0}, {0, 1, 0});
        for (const double side : {-0.5, 0.5}) pair.circles.push_back({{side * apart, stiff}, m16->d0 / 2.0});
        feature(other, FeatureType::Cut, std::move(pair), 6.0 * col.tw, "Post holes");
        graft(column, other, columnAt.inverse(), {});
    }
    std::vector<Transform> bays;
    for (const int bay : bracedBays(b)) {
        bays.push_back(Transform::translation(0, 0, bay * f.spacing));
        // The other side is turned round: its bay is the one that lands on the same frames.
        bays.push_back(Transform::translation(0, 0, (bay + 1) * f.spacing) * round);
    }
    BoltSet ends("M16", "8.8");
    // Between two braced bays beside each other one bolt goes through the plates of both.
    const std::vector<int> all = bracedBays(b);
    const auto through = [&](const Vec& head, const Vec& way, double grip, double both) {
        const int frame = static_cast<int>(std::lround(head[2] / f.spacing));
        const bool shared = std::count(all.begin(), all.end(), frame) > 0 && std::count(all.begin(), all.end(), frame - 1) > 0;
        if (!shared) ends.add(head, way, grip);
        else if (way[2] > 0.0) ends.add(head, way, both);
    };
    for (const Transform& bay : bays) {
        for (const Vec& o : postsAt) {
            strut.places.push_back(bay * placedBy(e, cross(kHall, e), kHall, plus(o, kHall, raf.tw / 2.0)));
            for (const double side : {-0.5, 0.5})
                for (const double z : {0.0, 1.0}) {
                    const Vec way = {0, 0, z > 0.0 ? -1.0 : 1.0};
                    const Vec head = plus(plus(plus(o, e, side * apart), kHall, z * f.spacing), way, raf.tw / 2.0 + 10.0);
                    if (fasteners) through(bay.apply(head), turned(bay, way), raf.tw + 10.0, raf.tw + 20.0);
                }
        }
        eaves.places.push_back(bay * placedBy({1, 0, 0}, {0, 1, 0}, kHall, {0, stiff, webHalf}));
        for (const double side : {-0.5, 0.5})
            for (const double z : {0.0, 1.0}) {
                const Vec way = {0, 0, z > 0.0 ? -1.0 : 1.0};
                const Vec head = plus({side * apart, stiff, z * f.spacing}, way, webHalf + 10.0);
                if (fasteners) through(bay.apply(head), turned(bay, way), webHalf + 10.0 + col.tw / 2.0, 2.0 * webHalf + 20.0);
            }
    }
    put(model, {strut, eaves}, {Transform{}});
    if (fasteners) bolted(model, std::move(ends));
    const Vec origin = plus({0, f.eaves, 0}, up, low);
    if (!crossBraces(model, b, c.bars[0], true, {origin, e, up, raf.tw, f.spacing, 0.0}, nodes, fasteners, bays, error)) return false;
    if (!crossBraces(model, b, c.bars[2], false, {{0, 0, 0}, {0, 1, 0}, {-1, 0, 0}, col.tw, f.spacing, 0.0}, tiers, fasteners, bays, error)) return false;
    return true;
}

// The frame's dimensions for its drawing, seen along the hall.
void frameDimensions(JointView& view, const PortalFrame& f, const FrameSolids& s, double z) {
    view.dimensions.push_back({false, {{0, 0, z}, {f.span, 0, z}}, 0, true});
    view.dimensions.push_back({true, {{0, 0, z}, {0, f.eaves, z}}, 0, true});
    view.dimensions.push_back({true, {{0, 0, z}, {s.top[0], s.top[1], z}}, 1, true});
    view.dimensions.push_back({true, {{0, 0, z}, {s.ridge[0], s.ridge[1], z}}, 2, true});
    // The members' axes, what the statics goes by.
    for (const double side : {0.0, f.span}) {
        view.axes.push_back({Vec3d{side, 0, z}, Vec3d{side, f.eaves, z}});
        view.axes.push_back({Vec3d{side, f.eaves, z}, Vec3d{f.span / 2.0, s.ridgeAxis, z}});
    }
}

std::string metresText(const PortalFrame& f) { return text(f.span / 1000.0) + " x " + text(f.eaves / 1000.0) + " m"; }

std::optional<PortalJoints> jointsFor(const PortalFrame& f, const PortalCheck& c, std::string* error) {
    if (!c.refuses.empty()) return refuse<PortalJoints>(error, "the frame has no answer: " + c.refuses);
    const PortalJoints joints = portalJoints(f, c);
    if (std::max({joints.useCorner, joints.useRidge, joints.useBase}) >= 99.0) return refuse<PortalJoints>(error, "none of the bolts and plates tried carries one of the frame's joints");
    return joints;
}

// --- Fly braces, the gables' posts, the cladding ------------------------------------------------------------

// A plate of a part, by its feature's name, as a drawing of its own: it lies flat on the paper.
std::optional<JointPart> plateOf(const Document& part, const std::string& feature, std::size_t which, const std::string& name, const std::string& grade, const std::string& on) {
    std::size_t seenSoFar = 0;
    for (const Feature& each : part.features()) {
        if (each.type != FeatureType::Extrude || each.name != feature || each.sketches.empty()) continue;
        if (seenSoFar++ != which) continue;
        const Feature* drawn = part.find(each.sketches.front());
        if (drawn == nullptr || !drawn->sketch) return std::nullopt;
        JointPart out = piece(name);
        Sketch flat = *drawn->sketch;
        flat.frame = SketchFrame{{0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
        extrude(out.part, std::move(flat), each.params.at("depth"), "Loose plate");
        out.plateFrom = "front", out.grade = grade, out.remark = on;
        return out;
    }
    return std::nullopt;
}
void platesOfFrame(JointModel& model, const PortalFrame& f, const FrameSolids& s) {
    const auto add = [&](const std::optional<JointPart>& p) { if (p) model.parts.push_back(*p); };
    add(plateOf(s.rafter.part, "End plate", 0, "Corner's end plate", f.grade, "welded on the rafter"));
    add(plateOf(s.rafter.part, "End plate", 1, "Ridge's end plate", f.grade, "welded on the rafter"));
    add(plateOf(s.column.part, "Base plate", 0, "Column's base plate", f.grade, "welded on the column"));
}

// The brace itself, along Z of its own, the leg on the plates flat on x = 0 and its bolts on y = 0.
JointPart flyPart(const FlyBrace& b, const FlyShape& f, const std::string& name) {
    JointPart out = piece(name);
    barOn(out.part, b.kind, b.size, {0, f.g, 0}, {0, 0, 1}, {1, 0, 0}, f.length, "Fly brace");
    Sketch round = at({f.angle.tw + 1.0, 0, 0}, {0, 1, 0}, {0, 0, 1});
    for (const double z : {f.e1, f.length - f.e1}) round.circles.push_back({{0.0, z}, f.d0 / 2.0});
    feature(out.part, FeatureType::Cut, std::move(round), f.angle.tw + 2.0, "Bolt holes");
    forWorkshop(out, "right", b.grade);
    return out;
}
// Where it stands on the side 'way' (+1 or -1 along the hall) of the member at 'on'; its bolts.
Transform flyPlace(const FlyShape& f, const Vec& on, const Vec& n, const Vec& d, double way, BoltSet* bolts, const Transform& half) {
    const double side = f.web > 0.0 ? 1.0 : way;
    const Vec mid = plus(on, d, f.off), off = {d[0] * side, d[1] * side, d[2] * side};
    const auto world = [&](const Point2& p) { return plus(plus(plus(mid, kHall, way * p.x), n, p.y), off, f.t / 2.0); };
    const Vec dir = plus({n[0] * f.along.y, n[1] * f.along.y, n[2] * f.along.y}, kHall, way * f.along.x);
    if (bolts != nullptr)
        for (const Point2& each : {f.low, f.high}) bolts->add(half.apply(plus(world(each), off, f.angle.tw)), turned(half, off), f.angle.tw + (f.web > 0.0 && &each != &f.low && each.y > 0.0 ? f.web : f.t));
    return half * placedBy(off, cross(dir, off), dir, plus(world(f.low), dir, -f.e1));
}

// What the hall's end needs to know: the rails' plane off the frame's, the post's middle and the bolts of
// its head, all on the outside (positive) or inside of the frame's plane.
struct GableEnd {
    double bracket = 8.0;          // mm, the plate over the column's flange tips
    double plane = 0.0;            // the rails' inside flange
    double middle = 0.0;           // the post's axis
    double head = 0.0;             // the fin's middle from the post's
    bool fits = false;
};
GableEnd gableEnd(const GablePost& p, const RolledDimensions& col, const RolledDimensions& raf) {
    GableEnd out;
    const auto d = rolledDimensions(p.kind, p.size);
    if (!d) return out;
    out.plane = col.b / 2.0 + out.bracket;
    out.middle = out.plane - d->h / 2.0;
    const double room = d->h / 2.0 - d->tf - d->r - p.finWidth / 2.0, edge = std::max(raf.b / 2.0 - p.finWidth / 2.0, 0.0);
    if (room < 0.0) return out;
    out.head = std::clamp(std::clamp(out.middle, -edge, edge) - out.middle, -room, room);
    out.fits = std::fabs(out.middle + out.head) <= edge + 25.0;
    return out;
}
// The wall's own coordinates (outside is -X, along it Z) into the gable's at the end g of the hall (-1 its
// front, +1 its back), its Z = 0 at X = 0.
Transform gableTurn(double g) { return placedBy({0, 0, -g}, {0, 1, 0}, {g, 0, 0}, {0, 0, 0}); }

// The post along Z of its own from its base plate's underside, its height along Y, outside is +Y.
JointPart gablePostPart(const GablePost& p, const GableEnd& e, const Document& foot, const Purlin& rail, const std::vector<double>& rows, const std::string& name) {
    const auto d = rolledDimensions(p.kind, p.size);
    const BoltSize* bolt = boltOf(p.bolt);
    JointPart out = piece(name);
    const double tp = p.fin;   // of the head; the plate's thickness is the base's
    double base = 0.0;
    for (const Feature& each : foot.features())
        if (each.name == "Base plate") base = each.params.at("depth");
    graft(out.part, foot, Transform::translation(0, 0, base), {"Column"});
    const double top = p.length - 25.0;
    barOn(out.part, p.kind, p.size, {0, 0, base}, {0, 0, 1}, {0, 1, 0}, top - base, "Gable post");
    Sketch holes = at({d->tw + 20.0, 0, 0}, {0, 1, 0}, {0, 0, 1});
    for (const double side : {-0.5, 0.5}) holes.circles.push_back({{e.head + side * (p.finWidth - 3.0 * bolt->d0), p.length - p.lever}, bolt->d0 / 2.0});
    feature(out.part, FeatureType::Cut, std::move(holes), 2.0 * d->tw + 40.0, "Bolt holes");
    const Transform into = placedBy({0, -1, 0}, {0, 0, 1}, {-1, 0, 0}, {0, 0, 0});
    for (const double y : rows) addCleat(out.part, into, rail, {-d->h / 2.0, y, 0}, {-1, 0, 0}, cleatWay(rail, {0, -1, 0}), "Rail cleat");
    static_cast<void>(tp);
    forWorkshop(out, "right", p.grade);
    out.corners = true;
    out.plateAlso = "bottom";
    return out;
}

// Under a rafter the fin a post's head is bolted to, and the stiffener over it on the outside.
void gableHead(Document& rafter, const Transform& into, const PortalFrame& f, const RolledDimensions& raf, const GablePost& p, const GableEnd& e, double g) {
    const auto d = rolledDimensions(p.kind, p.size);
    const BoltSize* bolt = boltOf(p.bolt);
    const double slope = f.slope * kPi / 180.0, side = -g, face = p.from + side * d->tw / 2.0;     // the fin's face on the post's web
    const double x0 = std::min(face, face + side * p.fin), under = p.length, mid = g * (e.middle + e.head);
    const double high = rafterUnderside(f, x0 + p.fin) + 0.5, low = under - p.lever - 20.0 - 1.6 * bolt->d0;
    Document own(DocumentType::Part, "head");
    Sketch fin = at({x0, 0, 0}, {0, 1, 0}, {0, 0, 1});
    rectangle(fin, low, mid - p.finWidth / 2.0, high, mid + p.finWidth / 2.0);
    for (const double s : {-0.5, 0.5}) {
        // Upright slots: the rafter comes down on its way, not on the post.
        const double z = mid + s * (p.finWidth - 3.0 * bolt->d0), r = bolt->d0 / 2.0, y0 = under - p.lever - 15.0, y1 = under - p.lever + 15.0;
        fin.lines.push_back({{y0, z - r}, {y1, z - r}});
        fin.arcs.push_back({{y1, z}, {y1, z - r}, {y1, z + r}});
        fin.lines.push_back({{y1, z + r}, {y0, z + r}});
        fin.arcs.push_back({{y0, z}, {y0, z + r}, {y0, z - r}});
    }
    extrude(own, std::move(fin), p.fin, "Head fin");
    const double leg = p.finWeld * std::sqrt(2.0);
    for (const double s : {-1.0, 1.0}) {
        const double x = s < 0.0 ? x0 : x0 + p.fin, y = rafterUnderside(f, x);
        const Vec foot = {x, y, mid - p.finWidth / 2.0}, out = {s * std::cos(slope), s * std::sin(slope), 0}, down = {0, -1, 0};
        const bool turn = dot(cross(out, down), kHall) > 0.0;
        Sketch weld = turn ? at(foot, out, down) : at(foot, down, out);
        outline(weld, {{0, 0}, {leg, 0}, {0, leg}});
        extrude(own, std::move(weld), p.finWidth, "Weld");
    }
    // Over it, square to the rafter, on the side away from the bracing.
    const double t = 8.0, middle = x0 + p.fin / 2.0;
    const Vec along = {std::cos(slope), std::sin(slope), 0}, up = {-std::sin(slope), std::cos(slope), 0};
    const Vec axis = plus({middle, rafterUnderside(f, middle), 0}, up, raf.h / 2.0);
    const double y = raf.h / 2.0 - raf.tf, z0 = g * raf.tw / 2.0, z1 = g * (raf.b / 2.0 - 2.0), snip = raf.r + 2.0;
    Sketch rib = at(plus(axis, along, -t / 2.0), up, kHall);
    if (dot(cross(up, kHall), along) < 0.0) rib = at(plus(axis, along, t / 2.0), up, kHall);
    outline(rib, {{-y, z0 + g * snip}, {-y, z1}, {y, z1}, {y, z0 + g * snip}, {y - snip, z0}, {-y + snip, z0}});
    extrude(own, std::move(rib), t, "Rafter stiffener");
    graft(rafter, own, into, {});
}

// --- Gates, doors, windows ------------------------------------------------------------------------------------

struct OpeningPlace {
    HallOpening opening;
    Transform at;                    // from the wall's own coordinates: outside is -X, Z from the cell's start
    double plane = 0.0;              // the rails' inside plane is at -X of this
    std::vector<double> rows;        // the heights of the rails it stops
};

// The jambs with their cleats, the beams between them and their bolts.
void frameOpenings(JointModel& model, const HallOpenings& o, const Purlin& rail, const JambShape& j, const std::vector<OpeningPlace>& all, bool fasteners) {
    if (all.empty() || !j.on) return;
    const std::string profile = beamName(ToolboxKind::Channel, o.jamb);
    const double tw = j.d.tw, b = j.d.b, plate = 8.0;
    BoltSet bolts("M12", "8.8"), railBolts(rail.bolt, rail.boltClass);
    std::map<std::string, JointPart> jambs, beams;
    const CleatBolts cleat = cleatBolts(rail);
    const BoltSize* railBolt = boltOf(rail.bolt);
    for (const OpeningPlace& p : all) {
        const HallOpening& q = p.opening;
        const double z0 = (q.span - q.width) / 2.0, x = -(p.plane + j.middle), inner = j.d.h / 2.0 - j.d.tf - j.d.r - 2.0;
        const bool ground = q.under < 0;
        const double foot = 10.0, y0 = ground ? foot : q.from + j.tipHigh + 10.0, y1 = q.to - j.tipLow - 10.0;
        // The beams' bolts, off the cleats of the rails that stop here.
        const auto cleatAt = [&](double row) { return rail.kind == ToolboxKind::ZPurlin ? row + j.upper : row - j.lower - rail.cleat; };   // its underside
        const auto clearOf = [&](double y, double way) {
            for (const double row : p.rows)
                if (y > cleatAt(row) - 15.0 && y < cleatAt(row) + rail.cleat + 15.0) y = way > 0.0 ? cleatAt(row) + rail.cleat + 16.0 : cleatAt(row) - 16.0;
            return y;
        };
        const double overAt = clearOf(q.high + tw + std::min(30.0, b / 2.0), 1.0), underAt = clearOf(q.low - tw - std::min(30.0, b / 2.0), -1.0);
        for (const double a : {-1.0, 1.0}) {          // the side its flanges point to
            const double face = a < 0.0 ? z0 : z0 + q.width;
            const Transform stands = a < 0.0 ? placedBy({0, 0, -1}, {-1, 0, 0}, {0, 1, 0}, {x, y0, face}) : placedBy({0, 0, 1}, {-1, 0, 0}, {0, -1, 0}, {x, y1, face});
            std::string key = std::to_string(a) + "|" + text(y0) + "|" + text(y1) + "|" + text(q.high) + "|" + text(q.low);
            for (const double row : p.rows) key += "|" + text(row);
            JointPart& jamb = jambs[key];
            if (jamb.places.empty()) {
                jamb = piece(profile + " jamb");
                barOn(jamb.part, ToolboxKind::Channel, o.jamb, {0, 0, 0}, {0, 0, 1}, {0, 1, 0}, y1 - y0, "Jamb");
                Document own(DocumentType::Part, "jamb");
                Sketch holes = at({0, 0, std::max(face, face + a * tw) + 5.0}, {1, 0, 0}, {0, 1, 0});
                std::vector<double> levels = {y1 - (j.edge - 4.0), overAt};
                if (!ground) levels.push_back(y0 + (j.edge - 4.0)), levels.push_back(underAt);
                for (const double y : levels)
                    for (const double side : {-0.5, 0.5}) holes.circles.push_back({{x + side * j.gauge, y}, j.d0 / 2.0});
                feature(own, FeatureType::Cut, std::move(holes), tw + 10.0, "Bolt holes");
                for (const double row : p.rows) {
                    // Under the rail's web (a Z's over it), from the channel's web past its flanges.
                    Sketch out = at({0, cleatAt(row), 0}, {0, 0, 1}, {1, 0, 0});
                    const double from = face + a * tw, to = face + a * (b + 10.0 + 2.0 * j.edge);
                    rectangle(out, std::min(from, to), x - j.wide / 2.0, std::max(from, to), x + j.wide / 2.0);
                    for (const double side : {-0.5, 0.5}) out.circles.push_back({{face + a * (b + 10.0 + j.edge), -(p.plane + j.rail / 2.0 + side * cleat.apart)}, railBolt->d0 / 2.0});
                    extrude(own, std::move(out), rail.cleat, "Jamb's cleat");
                }
                if (ground) {
                    Sketch base = at({0, 0, 0}, {0, 0, 1}, {1, 0, 0});
                    const double from = face, to = face + a * (b + 70.0);
                    rectangle(base, std::min(from, to), x - j.d.h / 2.0, std::max(from, to), x + j.d.h / 2.0);
                    for (const double side : {-1.0, 1.0}) base.circles.push_back({{face + a * (b + 38.0), x + side * (j.d.h / 2.0 - 32.0)}, j.d0 / 2.0});
                    extrude(own, std::move(base), foot, "Jamb's foot plate");
                }
                graft(jamb.part, own, stands.inverse(), {});
                forWorkshop(jamb, "right", o.grade), jamb.corners = true;
                jamb.plateAlso = "bottom";
            }
            jamb.places.push_back(p.at * stands);
            if (!fasteners) continue;
            const Vec into = {0, 0, -a};        // out of the web into the opening
            for (const double side : {-0.5, 0.5}) {
                std::vector<double> ends = {y1 - (j.edge - 4.0)};
                if (!ground) ends.push_back(y0 + (j.edge - 4.0));
                for (const double y : ends) bolts.add(p.at.apply({x + side * j.gauge, y, face}), turned(p.at, into), tw + j.t);
                std::vector<double> level = {overAt};
                if (!ground) level.push_back(underAt);
                for (const double y : level) bolts.add(p.at.apply({x + side * j.gauge, y, face - a * plate}), turned(p.at, into), tw + plate);
            }
        }
        // The beam over it with its flat web to the opening; under a window the same turned over.
        for (const bool under : {false, true}) {
            if (under && ground) continue;
            const double hole = under ? q.low - underAt : overAt - q.high;
            JointPart& beam = beams[text(q.width) + "|" + text(hole)];
            if (beam.places.empty()) {
                beam = piece(profile + " beam at an opening");
                barOn(beam.part, ToolboxKind::Channel, o.jamb, {0, 0, plate}, {0, 0, 1}, {0, 1, 0}, q.width - 2.0 * plate, "Opening's beam");
                for (const double z : {0.0, q.width - plate}) {
                    Sketch endPlate = at({0, 0, z}, {1, 0, 0}, {0, 1, 0});
                    rectangle(endPlate, 0.0, -inner - j.d.r, std::max(b, hole + 1.6 * j.d0), inner + j.d.r);
                    for (const double side : {-0.5, 0.5}) endPlate.circles.push_back({{hole, side * j.gauge}, j.d0 / 2.0});
                    extrude(beam.part, std::move(endPlate), plate, "End plate");
                }
                forWorkshop(beam, "right", o.grade);
                beam.plateAlso = "front";
            }
            beam.places.push_back(p.at * (under ? placedBy({0, -1, 0}, {-1, 0, 0}, {0, 0, -1}, {x, q.low, z0 + q.width}) : placedBy({0, 1, 0}, {-1, 0, 0}, {0, 0, 1}, {x, q.high, z0})));
        }
    }
    for (auto* kinds : {&jambs, &beams}) {
        int number = 0;
        for (auto& [key, part] : *kinds) {
            if (kinds->size() > 1) part.name += " " + std::to_string(++number);
            part.part.setName(part.name);
            model.parts.push_back(part);
        }
    }
    if (fasteners) bolted(model, std::move(bolts));
}

// What stands in the openings, as a plain leaf: it is bought.
void openingLeaves(JointModel& model, const std::vector<OpeningPlace>& all, double railHigh) {
    std::vector<JointPart> made;
    for (const OpeningPlace& p : all) {
        const HallOpening& q = p.opening;
        const double low = std::max(q.low, 0.0) + 10.0, high = q.high - 10.0, w = q.width - 20.0, thick = q.kind == OpeningKind::Window ? 24.0 : 40.0;
        const std::string name = std::string(q.kind == OpeningKind::Gate ? "Gate " : q.kind == OpeningKind::Door ? "Door " : "Window ") + text(q.width) + " x " + text(q.high - q.low);
        auto known = std::find_if(made.begin(), made.end(), [&](const JointPart& each) { return each.name == name; });
        if (known == made.end()) {
            JointPart leaf = piece(name);
            Sketch body = at({0, 0, 0}, {1, 0, 0}, {0, 1, 0});
            rectangle(body, 0.0, 0.0, w, high - low);
            extrude(leaf.part, std::move(body), thick, q.kind == OpeningKind::Window ? "Glazing" : "Gate leaf");
            Appearance look;
            look.material = "steel";
            look.color = q.kind == OpeningKind::Window ? 0xFF9CC4DE : q.kind == OpeningKind::Gate ? 0xFF35506B : 0xFF7A8794;
            if (q.kind == OpeningKind::Window) look.opacity = 45;
            leaf.part.setAppearance(look);
            made.push_back(std::move(leaf));
            known = std::prev(made.end());
        }
        // Its own X along Z: the thickness then grows inwards.
        const double x = -(p.plane + railHigh - 20.0);
        known->places.push_back(p.at * placedBy({0, 0, -1}, {0, 1, 0}, {1, 0, 0}, {x, low, (q.span + q.width) / 2.0 - 10.0}));
    }
    for (JointPart& each : made) model.parts.push_back(std::move(each));
}

// The blocks and anchors alone, seen from above with the grid's distances, and one of each kind larger.
// 'strip': how wide and high the frost strip is and its outer face, across the hall (no width: none).
JointModel foundationPlan(const JointModel& hall, const PortalFrame& f, const std::vector<GablePost>& posts, double postsOff, const std::array<double, 3>& strip) {
    JointModel out;
    out.name = "Foundations " + hall.name.substr(5);
    out.large = true;
    for (const JointPart& each : hall.parts) {
        const bool anchor = each.name.rfind("Anchor ", 0) == 0, block = each.name.rfind("Foundation ", 0) == 0 || each.name.rfind("Frost strip ", 0) == 0;
        if (!anchor && !block) continue;
        JointPart copy = each;
        copy.plateFrom.clear();
        out.parts.push_back(std::move(copy));
    }
    const double length = f.bays * f.spacing;
    const auto cornersOf = [&](const std::string& name, const Vec& about, double radius) {
        // The outline of the block round this place and the anchors in it.
        std::vector<Vec3d> found;
        for (const JointPart& each : out.parts) {
            const bool block = each.name == name;
            if (!block && each.name.rfind("Anchor ", 0) != 0) continue;
            for (const Transform& place : each.places) {
                if (!block) {
                    const Vec3d at1 = place.apply({0, 0, 0});
                    if (std::hypot(at1[0] - about[0], at1[2] - about[2]) < radius) found.push_back(at1);
                    continue;
                }
                const Vec3d middle = place.apply({0, 0, 0});
                if (std::hypot(middle[0] - about[0], middle[2] - about[2]) > 50.0) continue;
                for (const Feature& made : each.part.features()) {
                    if (made.type != FeatureType::Extrude || made.name != "Concrete" || made.sketches.empty()) continue;
                    const Feature* drawn = each.part.find(made.sketches.front());
                    for (const auto& line : drawn->sketch->lines) found.push_back(place.apply(drawn->sketch->frame->point(line.a, made.params.at("depth"))));
                }
            }
        }
        return found;
    };
    JointView plan = seen("top");
    std::vector<Vec3d> along1, across1;
    for (int k = 0; k <= f.bays; ++k) along1.push_back({0, 0, k * f.spacing});
    across1.push_back({0, 0, length});
    for (const GablePost& p : posts) across1.push_back({p.from, 0, length + postsOff});
    for (std::size_t i = posts.size(); i-- > 0;) across1.push_back({f.span - posts[i].from, 0, length + postsOff});
    across1.push_back({f.span, 0, length});
    plan.dimensions.push_back({true, along1, 0, true});
    plan.dimensions.push_back({true, {along1.front(), along1.back()}, 1, true});
    plan.dimensions.push_back({false, across1, 0, true});
    plan.dimensions.push_back({false, {across1.front(), across1.back()}, 1, true});
    for (const Vec3d& at1 : along1) plan.axes.push_back({Vec3d{-900, 0, at1[2]}, Vec3d{f.span + 900.0, 0, at1[2]}});
    for (const double x : {0.0, f.span}) plan.axes.push_back({Vec3d{x, 0, -900}, Vec3d{x, 0, length + 900.0}});
    for (const Vec3d& at1 : across1)
        if (at1[0] > 0.0 && at1[0] < f.span)
            for (const double z : {-postsOff, length + postsOff}) plan.axes.push_back({Vec3d{at1[0], 0, z - 900.0}, Vec3d{at1[0], 0, z + 900.0}}), plan.axes.push_back({Vec3d{at1[0] - 900.0, 0, z}, Vec3d{at1[0] + 900.0, 0, z}});
    if (strip[0] > 0.0) plan.callouts.push_back({{f.span - strip[2] - strip[0], 0, f.spacing * 0.5}, text(strip[0]) + " \xC3\x97 " + text(strip[1]), {-14.0, 10.0}});
    out.views = {plan};
    char letter = 'A';
    const auto detail = [&](const std::string& name, const Vec& about) {
        const std::vector<Vec3d> all = cornersOf(name, about, 1200.0);
        if (all.size() < 6) return;
        double far = 0.0;
        for (const Vec3d& p : all) far = std::max(far, std::hypot(p[0] - about[0], p[2] - about[2]));
        JointView view = seen("top");
        view.about = {about[0], 0, about[2]}, view.radius = far + 120.0, view.letter = letter++, view.denominator = 20.0;
        std::vector<Vec3d> x = all, z = all;
        std::sort(x.begin(), x.end(), [](const Vec3d& a, const Vec3d& b) { return a[0] < b[0]; });
        std::sort(z.begin(), z.end(), [](const Vec3d& a, const Vec3d& b) { return a[2] < b[2]; });
        const auto thin = [](std::vector<Vec3d>& p, std::size_t axis) { p.erase(std::unique(p.begin(), p.end(), [axis](const Vec3d& a, const Vec3d& b) { return std::fabs(a[axis] - b[axis]) < 1.0; }), p.end()); };
        thin(x, 0), thin(z, 2);
        view.dimensions.push_back({false, x, 0, true});
        view.dimensions.push_back({false, {x.front(), x.back()}, 1, true});
        view.dimensions.push_back({true, z, 0, false});
        view.dimensions.push_back({true, {z.front(), z.back()}, 1, false});
        // The strip against the column's axis, over the block.
        if (strip[0] > 0.0 && name == "Foundation under the columns") {
            const double at1 = z.front()[2];
            view.axes.push_back({Vec3d{0, 0, at1 - 80.0}, Vec3d{0, 0, z.back()[2] + 80.0}});
            view.dimensions.push_back({false, {{strip[2], 0, at1}, {strip[2] + strip[0], 0, at1}, {0, 0, at1}}, 0, false, true});
        }
        out.views.push_back(std::move(view));
    };
    detail("Foundation under the columns", {0, 0, f.spacing});
    if (!posts.empty()) detail("Foundation under the gable posts", {posts.front().from, 0, length + postsOff});
    JointView side = seen("front");
    out.views.push_back(side);
    return out;
}

// The cladding alone with its sheets as flat panels: ribs 35 mm apart are black on the paper.
JointModel claddingPlan(const JointModel& hall, std::size_t from, std::size_t to, const PortalFrame& f, const std::vector<OpeningPlace>& openings) {
    JointModel out;
    out.name = "Cladding " + hall.name.substr(5);
    out.large = out.apart = true;
    Vec low = {1e9, 1e9, 1e9}, high = {-1e9, -1e9, -1e9};
    std::vector<Vec3d> points, corners;       // of all, of the corners' flashings: from those it is measured
    for (std::size_t i = from; i < to; ++i) {
        const JointPart& each = hall.parts[i];
        // Pipes and funnels as they are.
        if (std::any_of(each.part.features().begin(), each.part.features().end(), [](const Feature& k) { return k.type == FeatureType::Sweep || k.type == FeatureType::Loft; })) {
            out.parts.push_back(each);
            out.parts.back().bar = true;
            continue;
        }
        JointPart flat = piece(each.name);
        flat.places = each.places, flat.bar = true;
        flat.part.setAppearance(each.part.appearance());
        bool first = true;
        for (const Feature& made : each.part.features()) {
            if (made.sketches.empty()) continue;
            Sketch drawn = *each.part.find(made.sketches.front())->sketch;
            if (first && drawn.lines.size() > 20) {
                Point2 a{1e9, 1e9}, b{-1e9, -1e9};
                for (const auto& line : drawn.lines) a = {std::min(a.x, line.a.x), std::min(a.y, line.a.y)}, b = {std::max(b.x, line.a.x), std::max(b.y, line.a.y)};
                drawn.lines.clear();
                rectangle(drawn, a.x, a.y, b.x, b.y);
            }
            if (first)
                for (const auto& line : drawn.lines)
                    for (const Transform& place : each.places)
                        for (const double up : {0.0, made.params.at("depth")}) {
                            const Vec3d at1 = place.apply(drawn.frame->point(line.a, up));
                            points.push_back(at1);
                            if (each.name.rfind("Corner flashing", 0) == 0) corners.push_back(at1);
                            for (std::size_t k = 0; k < 3; ++k) low[k] = std::min(low[k], at1[k]), high[k] = std::max(high[k], at1[k]);
                        }
            first = false;
            feature(flat.part, made.type, std::move(drawn), made.params.at("depth"), made.name);
        }
        out.parts.push_back(std::move(flat));
    }
    if (corners.empty()) corners = points;
    // Each side with its openings from its corners.
    for (const auto& [side, from1] : std::vector<std::pair<HallSide, const char*>>{{HallSide::End, "front"}, {HallSide::Right, "right"}, {HallSide::Start, "back"}, {HallSide::Left, "left"}}) {
        const bool gable = side == HallSide::End || side == HallSide::Start, main = side == HallSide::End || side == HallSide::Right;
        const bool any = std::any_of(openings.begin(), openings.end(), [&](const OpeningPlace& o) { return o.opening.side == side; });
        if (!main && !any) continue;
        JointView view = seen(from1);
        const double off = side == HallSide::End ? high[2] : side == HallSide::Start ? low[2] : side == HallSide::Right ? high[0] : low[0];
        const auto on = [&](double along1, double y) { return gable ? Vec3d{along1, y, off} : Vec3d{off, y, along1}; };
        // On what is drawn: the lowest of the corner's flashing, the floor's line, the openings' own corners.
        const std::size_t way = gable ? 0 : 2;
        const auto lowest = [&](double along1) {
            double y = 1e9;
            for (const Vec3d& p : corners) if (std::fabs(p[way] - along1) < 1.0) y = std::min(y, p[1]);
            return y;
        };
        const auto highest = [&] { return *std::max_element(points.begin(), points.end(), [](const Vec3d& a, const Vec3d& b) { return a[1] < b[1]; }); }();
        const auto [least, most] = std::minmax_element(corners.begin(), corners.end(), [&](const Vec3d& a, const Vec3d& b) { return a[way] < b[way]; });
        std::vector<double> stops = {(*least)[way], (*most)[way]}, heights = {0.0}, doors = {0.0};
        for (const OpeningPlace& o : openings) {
            if (o.opening.side != side) continue;
            const double z0 = (o.opening.span - o.opening.width) / 2.0;
            for (const double z : {z0, z0 + o.opening.width}) stops.push_back(o.at.apply({0, 0, z})[gable ? 0 : 2]);
            if (o.opening.low > 0.0) heights.push_back(o.opening.low);
            (o.opening.low > 0.0 ? heights : doors).push_back(o.opening.high);
        }
        const auto sorted = [](std::vector<double>& v) { std::sort(v.begin(), v.end()), v.erase(std::unique(v.begin(), v.end(), [](double a, double b) { return b - a < 1.0; }), v.end()); };
        sorted(stops), sorted(heights), sorted(doors);
        std::vector<Vec3d> row, column;
        for (const double each : stops) {
            double y = lowest(each);
            for (const OpeningPlace& o : openings)
                if (o.opening.side == side)
                    for (const double z : {-1.0, 1.0})
                        if (std::fabs(o.at.apply({0, 0, (o.opening.span + z * o.opening.width) / 2.0})[way] - each) < 1.0) y = o.opening.low > 0.0 ? o.opening.low : o.opening.high;
            row.push_back(on(each, y));
        }
        view.axes.push_back({on(stops.front() - 400.0, 0.0), on(stops.back() + 400.0, 0.0)});   // the floor
        // The heights are taken at the opening nearest the sheet's left edge.
        const bool turned1 = side == HallSide::Right || side == HallSide::Start;
        const auto edge = [&](bool window, double height) {
            double best = turned1 ? -1e18 : 1e18;
            for (const OpeningPlace& o : openings) {
                if (o.opening.side != side || (o.opening.low > 0.0) != window || (std::fabs(o.opening.high - height) > 1.0 && std::fabs(o.opening.low - height) > 1.0)) continue;
                for (const double z : {-1.0, 1.0}) {
                    const double at1 = o.at.apply({0, 0, (o.opening.span + z * o.opening.width) / 2.0})[way];
                    best = turned1 ? std::max(best, at1) : std::min(best, at1);
                }
            }
            return best;
        };
        const double corner = turned1 ? stops.back() : stops.front();
        double top = highest[way];
        for (const Vec3d& p : points)
            if (!gable && p[1] > highest[1] - 0.1) top = turned1 ? std::max(top, p[2]) : std::min(top, p[2]);
        for (const double each : heights) column.push_back(on(each > 0.0 ? edge(true, each) : corner, each));
        std::vector<Vec3d> tall;
        for (const double each : doors) tall.push_back(on(each > 0.0 ? edge(false, each) : corner, each));
        if (row.size() > 2) view.dimensions.push_back({false, row, 0, true});
        view.dimensions.push_back({false, {row.front(), row.back()}, 1, true});
        if (column.size() > 1) view.dimensions.push_back({true, column, 0, true});
        const int second = column.size() > 1 && tall.size() > 1 ? 2 : 1;
        if (tall.size() > 1) view.dimensions.push_back({true, tall, second - 1, true});
        view.dimensions.push_back({true, {on(corner, 0.0), on(top, highest[1])}, second, true});
        out.views.push_back(std::move(view));
    }
    out.views.push_back(seen("isometric"));
    return out;
}

// Out of a sheet as sheetPart makes it: x0, z0, x1, z1.
void sheetHole(Document& part, const std::array<double, 4>& hole, double deep = 45.0) {
    Sketch box = at({0, deep + 15.0, 0}, {0, 0, 1}, {1, 0, 0});
    rectangle(box, hole[1], hole[0], hole[3], hole[2]);
    feature(part, FeatureType::Cut, std::move(box), deep + 35.0, "Opening");
}

// A sandwich panel, its ribs outside when it lies on the roof: along X its width, along Z its length, on y = 0.
JointPart panelPart(const std::string& name, double width, double length, double thick, bool ribs, const char* made) {
    JointPart out = piece(name);
    std::vector<Point2> around = {{0.0, 0.0}, {width, 0.0}, {width, thick}};
    if (ribs) {
        const int waves = std::max(1, static_cast<int>(std::lround(width / 333.0)));
        const double pitch = width / waves;
        for (int i = waves; i-- > 0;) {
            const double x = (i + 0.5) * pitch;
            around.insert(around.end(), {{x + 35.0, thick}, {x + 18.0, thick + 35.0}, {x - 18.0, thick + 35.0}, {x - 35.0, thick}});
        }
    }
    around.push_back({0.0, thick});
    Sketch s = at({0, 0, 0}, {1, 0, 0}, {0, 1, 0});
    outline(s, around);
    extrude(out.part, std::move(s), length, made);
    return out;
}

// A trapezoidal sheet, 45 deep and 0.75 thick: its width along X, its length along Z, standing on y = 0.
JointPart sheetPart(const std::string& name, double width, double length) {
    JointPart out = piece(name);
    const double deep = 45.0, thick = 0.75;
    const int waves = std::max(1, static_cast<int>(std::lround(width / 200.0)));
    const double pitch = width / waves;
    std::vector<Point2> under;
    for (int i = 0; i < waves; ++i) {
        const double x = i * pitch;
        for (const auto& [at1, y] : std::vector<std::pair<double, double>>{{0.0, 0.0}, {0.175, 0.0}, {0.325, 1.0}, {0.675, 1.0}, {0.825, 0.0}}) under.push_back({x + at1 * pitch, y * (deep - thick)});
    }
    under.push_back({width, 0.0});
    std::vector<Point2> around = under;
    for (std::size_t i = under.size(); i-- > 0;) around.push_back({under[i].x, under[i].y + thick * 1.35});
    Sketch s = at({0, 0, 0}, {1, 0, 0}, {0, 1, 0});
    outline(s, around);
    extrude(out.part, std::move(s), length, "Trapezoidal sheet");
    return out;
}

}  // namespace

std::optional<JointModel> portalModel(const PortalFrame& f, std::string* error) {
    const auto c = checkPortal(f);
    if (!c) return refuse<JointModel>(error, "the column is unknown");
    const auto joints = jointsFor(f, *c, error);
    if (!joints) return std::nullopt;
    auto s = frameSolids(f, *joints, error);
    if (!s) return std::nullopt;
    JointModel model;
    model.name = "Portal frame " + metresText(f);
    model.large = true;
    const Transform round = turnedRound(f.span);
    s->column.places = {s->columnAt, round * s->columnAt};
    s->rafter.places = {s->rafterAt, round * s->rafterAt};
    platesOfFrame(model, f, *s);
    model.parts.insert(model.parts.begin(), {s->column, s->rafter});
    put(model, std::move(s->fixings), {Transform{}});
    JointView front = seen("front");
    frameDimensions(front, f, *s, 0.0);
    model.views = {front, seen("isometric")};
    model.views.insert(model.views.end(), s->details.begin(), s->details.end());
    return model;
}

std::optional<JointModel> purlinModel(const Purlin& p, std::string* error) {
    const auto c = checkPurlin(p);
    if (!c) return refuse<JointModel>(error, "the column is unknown");
    JointModel model;
    const std::string profile = beamName(p.kind, p.size);
    model.name = (p.rail ? "Wall rail " : "Purlin ") + profile;
    // On two cleats, each on a plate of its own that stands for the frame's flange.
    const Vec on = {0, 0, 0}, n = {0, 1, 0}, d = cleatWay(p, {1, 0, 0});
    JointPart cleat = piece("Cleat " + p.bolt);
    addCleat(cleat.part, Transform{}, p, on, n, d, p.rail ? "Rail cleat" : "Purlin cleat");
    cleat.places = {Transform{}, Transform::translation(0, 0, p.span)};
    model.parts = {cleat};
    PurlinKinds kinds;
    placePurlins(model, kinds, p, {{on, n, d}}, 1, p.span, true, {Transform{}});
    kinds.finish(model, p, profile + (p.rail ? " rail" : " purlin"), p.rail ? "Rail" : "Purlin", {}, {}, true);
    model.large = p.span > 2500.0;
    const CleatBolts b = cleatBolts(p);
    JointView side = seen("right");
    side.dimensions.push_back({false, {{0, 0, 0}, {0, 0, p.span}}, 1, true});
    side.dimensions.push_back({false, {{0, 0, 0}, {0, 0, b.z}, {0, 0, p.span - b.z}, {0, 0, p.span}}, 0, true});
    side.callouts.push_back({{p.cleat, b.high / 2.0, b.z}, boltsText(model), {20.0, 24.0}});
    model.views = {side, seen("front"), seen("isometric")};
    if (rolledDimensions(p.kind, p.size) && !isBacked(p.kind) && !isColdFormed(p.kind)) model.notes.push_back("a purlin of I section has its flange notched beside the cleat");
    return model;
}

std::optional<JointModel> hallModel(const SteelHall& given, std::string* error) {
    const auto c = checkHall(given);
    if (!c) return refuse<JointModel>(error, "the column is unknown");
    const SteelHall& h = c->together;
    const PortalFrame& f = h.frame;
    if (!c->frame.refuses.empty() || std::max({c->joints.useCorner, c->joints.useRidge, c->joints.useBase}) >= 99.0) {
        const auto none = jointsFor(f, c->frame, error);
        if (!none) return std::nullopt;
    }
    if (!c->openingRefuses.empty()) return refuse<JointModel>(error, c->openingRefuses);
    PortalJoints joints = c->joints;
    if (h.foundations && (!c->columnFooting || (!c->posts.empty() && !c->postFooting))) return refuse<JointModel>(error, "no block of a sensible size carries a foundation: a deeper one, ties in the floor or better ground");
    if (c->columnFooting) joints.base.cx = c->columnBlock.base.cx, joints.base.cy = c->columnBlock.base.cy, joints.base.foundation = c->columnBlock.base.foundation;
    auto s = frameSolids(f, joints, error);
    if (!s) return std::nullopt;
    const auto col = rolledDimensions(f.columnKind, f.columnSize), raf = rolledDimensions(f.rafterKind, f.rafterSize);
    JointModel model;
    model.large = true;
    const double length = f.bays * f.spacing;
    model.name = "Hall " + text(f.span / 1000.0) + " x " + text(length / 1000.0) + " m";
    const Transform round = turnedRound(f.span);
    const double cos = std::cos(s->slope), sin = std::sin(s->slope);
    const bool gables = !c->posts.empty();
    const GableEnd end = gables ? gableEnd(h.post, *col, *raf) : GableEnd{};
    if (gables && (!end.fits || c->post.useBase >= 99.0)) return refuse<JointModel>(error, "the gable's post does not fit under the rafter there: a deeper one");
    // --- The cleats: on the rafter's top flange, on the column's outer one ------------------------------
    const Vec up = {-sin, cos, 0}, down = cleatWay(h.purlin, {-cos, -sin, 0});
    std::vector<std::array<Vec, 3>> onRoof, onWall;
    std::vector<double> roofAt;
    const Transform intoRafter = s->rafterAt.inverse(), intoColumn = s->columnAt.inverse();
    const auto purlinSize = rolledDimensions(h.purlin.kind, h.purlin.size), railSize = rolledDimensions(h.rail.kind, h.rail.size);
    const auto purlinTube = tubeSize(h.purlin.kind, h.purlin.size), railTube = tubeSize(h.rail.kind, h.rail.size);
    const double firstHalf = purlinSize ? purlinSize->b / 2.0 : purlinTube ? purlinTube->b / 2.0 : 50.0;
    const double purlinHigh = purlinSize ? purlinSize->h : purlinTube ? purlinTube->h : 100.0, railHigh = railSize ? railSize->h : railTube ? railTube->h : 100.0, railWide = railSize ? railSize->b : railTube ? railTube->b : 60.0;
    for (const double at1 : c->frame.purlinsAt) {
        // Past the corner's plate, and past the column's end, which leans in over the rafter's top the more the roof slopes.
        const EndPlateJoint& cornerAt = c->joints.corner;
        const double plateAt = (col->h / 2.0 + cornerAt.tp) / cos, leans = raf->h / 2.0 * std::tan(s->slope) + (cornerAt.columnTop + cornerAt.cap) * sin + 15.0;
        const double clear = plateAt + std::max(45.0, leans) + firstHalf, at = std::clamp(at1, clear, c->frame.purlinsAt.back());
        const Vec on = {at * cos - sin * raf->h / 2.0, f.eaves + at * sin + cos * raf->h / 2.0, 0};
        onRoof.push_back({on, up, down});
        roofAt.push_back(at);
        addCleat(s->rafter.part, intoRafter, h.purlin, on, up, down, "Purlin cleat");
    }
    for (const double y : c->railsAt) {
        const Vec on = {-col->h / 2.0, y, 0}, out = {-1, 0, 0}, under = cleatWay(h.rail, {0, -1, 0});
        onWall.push_back({on, out, under});
        addCleat(s->column.part, intoColumn, h.rail, on, out, under, "Rail cleat");
    }
    platesOfFrame(model, f, *s);
    // --- The bracing, with its holes in the members of the frames beside it ------------------------------------
    const HallBracing& b = h.bracing;
    const std::vector<int> bays = bracedBays(b);
    const auto isBraced = [&](int bay) { return std::find(bays.begin(), bays.end(), bay) != bays.end(); };
    Braced braced{f.eaves, s->slope, f.span, f.spacing, *col, *raf, c->joints.corner.tp, c->joints.ridge.tp, f.haunchDepth, c->joints.corner.webPlate, {}};
    for (const int i : c->railHolds) braced.held.push_back(c->railsAt[static_cast<std::size_t>(i)]);
    JointPart rafterBraced = s->rafter, columnBraced = s->column;
    if (!placeBracing(model, b, c->bracing, braced, rafterBraced.part, s->rafterAt, columnBraced.part, s->columnAt, h.fasteners, error)) return std::nullopt;
    // --- The fly braces: which stand where ------------------------------------------------------------------------
    const FlyShape flyRoof = flyShape(h.fly, *raf, h.purlin), flyWall = flyShape(h.fly, *col, h.rail);
    const std::vector<double> nodes = roofNodes(b, braced);
    bool skipped = false;
    // On the side of a frame that looks into this bay; none by the gussets, which hold the rafter there.
    const auto flyRafter = [&](int fly, int bay) {
        if (bay < 0 || bay >= f.bays || !flyRoof.on) return false;
        if (!isBraced(bay)) return true;
        const double s0 = roofAt[static_cast<std::size_t>(c->frame.flyAt[static_cast<std::size_t>(fly)])];
        for (const double n : nodes)
            if (std::fabs(n - s0) < 480.0) return skipped = true, false;
        return true;
    };
    const auto flyColumn = [&](int bay) { return bay >= 0 && bay < f.bays && flyWall.on; };
    const auto flyOfPurlin = [&](std::size_t line) {
        const auto at = std::find(c->frame.flyAt.begin(), c->frame.flyAt.end(), static_cast<int>(line));
        return at == c->frame.flyAt.end() ? -1 : static_cast<int>(at - c->frame.flyAt.begin());
    };
    const auto holdsAt = [&](std::size_t rail) { return std::find(c->railHolds.begin(), c->railHolds.end(), static_cast<int>(rail)) != c->railHolds.end(); };
    // --- The gables' posts, in the left half's coordinates ---------------------------------------------------------
    std::vector<std::vector<double>> rowsOf;      // the rails' heights on each post
    std::vector<double> higher;                   // over the walls' last one
    if (gables) {
        for (double y = c->railsAt.back() + h.railPitch; y < c->posts.back().length - railWide / 2.0 - 45.0; y += h.railPitch) higher.push_back(y);
        for (const GablePost& p : c->posts) {
            std::vector<double> rows = c->railsAt;
            for (const double y : higher)
                if (y < p.length - railWide / 2.0 - 45.0) rows.push_back(y);
            rowsOf.push_back(std::move(rows));
        }
    }
    const auto gabled = [&](Document& rafter, Document& column, double g) {
        for (const GablePost& p : c->posts) gableHead(rafter, intoRafter, f, *raf, p, end, g);
        // A plate over the column's two flange tips behind each rail, its cleat on it.
        const double half = std::max(railWide / 2.0 + 25.0, 60.0);
        Document own(DocumentType::Part, "corner");
        for (const double y : c->railsAt) {
            Sketch plate = at({0, 0, g > 0.0 ? col->b / 2.0 : -end.plane}, {1, 0, 0}, {0, 1, 0});
            rectangle(plate, -col->h / 2.0, y - half, col->h / 2.0, y + half);
            extrude(own, std::move(plate), end.bracket, "Corner bracket");
            addCleat(own, gableTurn(g), h.rail, {-end.plane, y, 0}, {-1, 0, 0}, cleatWay(h.rail, {0, -1, 0}), "Rail cleat");
        }
        graft(column, own, intoColumn, {});
    };
    // --- The frames along the hall: a member is of one kind with all that have the same on it ---------------------------
    std::map<std::string, JointPart> rafters, columns;
    std::vector<JointPart> flyParts;
    BoltSet flyBolts(h.fly.bolt, h.fly.boltClass);
    BoltSet* const flyBolt = h.fasteners ? &flyBolts : nullptr;
    const std::string flyName = beamName(h.fly.kind, h.fly.size) + " fly brace";
    JointPart roofFly = flyPart(h.fly, flyRoof, flyName + " 1"), wallFly = flyPart(h.fly, flyWall, flyName + " 2");
    for (int k = 0; k <= f.bays; ++k) {
        const Transform z = Transform::translation(0, 0, k * f.spacing);
        const bool with = isBraced(k - 1) || isBraced(k);
        for (const bool right : {false, true}) {
            const Transform half = right ? round : Transform{};
            const auto bayOn = [&](double way) { return way * (right ? -1.0 : 1.0) > 0.0 ? k : k - 1; };   // on that side of its own
            const double g = !gables || (k > 0 && k < f.bays) ? 0.0 : (k == 0 ? -1.0 : 1.0) * (right ? -1.0 : 1.0);
            std::string key = (with ? "b" : "a") + std::to_string(static_cast<int>(g)), other = key;
            for (int i = 0; i < static_cast<int>(c->frame.flyAt.size()); ++i)
                for (const double way : {-1.0, 1.0}) key += flyRafter(i, bayOn(way)) ? "1" : "0";
            for (const double way : {-1.0, 1.0}) other += flyColumn(bayOn(way)) && !c->railHolds.empty() ? "1" : "0";
            auto [rafter, newRafter] = rafters.try_emplace(key, with ? rafterBraced : s->rafter);
            auto [column, newColumn] = columns.try_emplace(other, with ? columnBraced : s->column);
            for (std::size_t i = 0; i < c->frame.flyAt.size(); ++i) {
                const auto& [on, n, d] = onRoof[static_cast<std::size_t>(c->frame.flyAt[i])];
                for (const double way : {-1.0, 1.0}) {
                    if (!flyRafter(static_cast<int>(i), bayOn(way))) continue;
                    if (newRafter) flyPlate(rafter->second.part, intoRafter, flyRoof, on, n, d, flyRoof.onMember, flyRoof.low, 0.0, way);
                    roofFly.places.push_back(flyPlace(flyRoof, on, n, d, way, flyBolt, z * half));
                }
            }
            for (const int i : c->railHolds) {
                const auto& [on, n, d] = onWall[static_cast<std::size_t>(i)];
                for (const double way : {-1.0, 1.0}) {
                    if (!flyColumn(bayOn(way))) continue;
                    if (newColumn) flyPlate(column->second.part, intoColumn, flyWall, on, n, d, flyWall.onMember, flyWall.low, 0.0, way);
                    wallFly.places.push_back(flyPlace(flyWall, on, n, d, way, flyBolt, z * half));
                }
            }
            if (g != 0.0) {
                Document none(DocumentType::Part, "none");
                if (newRafter && newColumn) gabled(rafter->second.part, column->second.part, g);
                else if (newRafter) gabled(rafter->second.part, none, g);
                else if (newColumn) gabled(none, column->second.part, g);
            }
            rafter->second.places.push_back(z * half * s->rafterAt);
            column->second.places.push_back(z * half * s->columnAt);
        }
    }
    for (auto* kinds : {&columns, &rafters}) {
        int number = 0;
        for (auto& [key, part] : *kinds) {
            if (kinds->size() > 1) part.name += " " + std::to_string(++number);
            part.part.setName(part.name);
            model.parts.push_back(part);
        }
    }
    std::vector<JointPart> braces;
    for (const JointPart* each : {&roofFly, &wallFly})
        if (!each->places.empty()) braces.push_back(*each);
    put(model, std::move(braces), {Transform{}});
    if (h.fasteners) bolted(model, std::move(flyBolts));
    std::vector<Transform> frames;
    for (int k = 0; k <= f.bays; ++k) frames.push_back(Transform::translation(0, 0, k * f.spacing));
    put(model, s->fixings, frames);
    // --- Purlins and rails; the last ones reach over the gable to its sheets --------------------------------------------
    const double verge = gables ? end.plane + railHigh : 0.0;
    const std::string purlinName = beamName(h.purlin.kind, h.purlin.size) + " purlin", railName = beamName(h.rail.kind, h.rail.size) + " rail";
    const std::vector<Transform> halves = {Transform{}, round};
    const auto over = [&](int bay) {
        PurlinEnds e;
        if (bay == 0) e.over[0] = verge;
        if (bay == f.bays - 1) e.over[1] = verge;
        return e;
    };
    // The bays of the half that is turned round count from the hall's front as well.
    PurlinKinds roofBars, wallBars;
    placePurlins(model, roofBars, h.purlin, onRoof, f.bays, f.spacing, h.fasteners, halves, [&](std::size_t line, int bay, bool) {
        PurlinEnds e = over(bay);
        if (const int fly = flyOfPurlin(line); fly >= 0) e.fly = {flyRafter(fly, bay), flyRafter(fly, bay)};
        return std::vector<PurlinEnds>{e};
    });
    roofBars.finish(model, h.purlin, purlinName, "Purlin", flyRoof, {}, h.fasteners);
    const JambShape jamb = jambShape(h.openings, h.rail);
    if (!c->openings.empty() && !jamb.on) return refuse<JointModel>(error, "the channels round the openings do not fit the rails: one of about their height");
    // The bar of a rail's row in a cell, or its two pieces beside an opening.
    const auto pieces = [&](HallSide side, int cell, int row, const PurlinEnds& whole) {
        const auto o = std::find_if(c->openings.begin(), c->openings.end(), [&](const HallOpening& each) { return each.side == side && each.cell == cell; });
        PurlinEnds e = whole;
        if (o == c->openings.end()) return std::vector<PurlinEnds>{e};
        if (std::find(o->cut.begin(), o->cut.end(), row) != o->cut.end()) {
            e.open = o->width;
            PurlinEnds other = e;
            e.part = 1, e.over[1] = 0.0, e.fly[1] = false;
            other.part = 2, other.over[0] = 0.0, other.fly[0] = false;
            return std::vector<PurlinEnds>{e, other};
        }
        e.down = row == o->over, e.up = row == o->under;
        if (e.down || e.up) e.open = o->width;
        return std::vector<PurlinEnds>{e};
    };
    placePurlins(model, wallBars, h.rail, onWall, f.bays, f.spacing, h.fasteners, halves, [&](std::size_t line, int bay, bool back) {
        PurlinEnds e = over(bay);
        if (holdsAt(line)) e.fly = {flyColumn(bay), flyColumn(bay)};
        return pieces(back ? HallSide::Right : HallSide::Left, bay, static_cast<int>(line), e);
    }, jamb);
    wallBars.finish(model, h.rail, railName, "Rail", flyWall, jamb, h.fasteners);
    // --- The gables --------------------------------------------------------------------------------------------------
    if (gables) {
        ColumnBase postBase = c->post.base;
        if (c->postFooting) postBase.cx = c->postBlock.base.cx, postBase.cy = c->postBlock.base.cy, postBase.foundation = c->postBlock.base.foundation;
        const auto foot = columnBaseModel(postBase, 0.0, error);
        if (!foot) return std::nullopt;
        const Transform atBack = Transform::translation(0, 0, length);
        std::vector<Transform> stands;
        BoltSet heads(h.post.bolt, h.post.boltClass);
        const auto d = rolledDimensions(h.post.kind, h.post.size);
        const BoltSize* bolt = boltOf(h.post.bolt);
        for (std::size_t i = 0; i < c->posts.size(); ++i) {
            const GablePost& p = c->posts[i];
            JointPart post = gablePostPart(p, end, foot->parts.front().part, h.rail, rowsOf[i], beamName(p.kind, p.size) + " gable post" + (c->posts.size() > 1 ? " " + std::to_string(i + 1) : ""));
            if (i == 0)
                if (const auto plate = plateOf(post.part, "Base plate", 0, "Gable post's base plate", p.grade, "welded on the gable post")) model.parts.push_back(*plate);
            for (const bool back : {false, true})
                for (const bool right : {false, true}) {
                    const Transform half = (back ? atBack : Transform{}) * (right ? round : Transform{});
                    const double g = (back ? 1.0 : -1.0) * (right ? -1.0 : 1.0);
                    const Vec out = {0, 0, g}, side = {-g, 0, 0};
                    post.places.push_back(half * placedBy(side, out, {0, 1, 0}, {p.from, 0, g * end.middle}));
                    stands.push_back(half * placedBy(side, {0, 1, 0}, {0, 0, -g}, {p.from, c->post.base.tp, g * end.middle}));
                    if (h.fasteners)
                        for (const double way : {-0.5, 0.5}) {
                            const Vec head = {p.from + side[0] * (d->tw / 2.0 + p.fin), p.length - p.lever, g * (end.middle + end.head) + way * (p.finWidth - 3.0 * bolt->d0)};
                            heads.add(half.apply(head), turned(half, side), p.fin + d->tw);
                        }
                }
            put(model, {post}, {Transform{}});
        }
        if (h.fasteners) bolted(model, std::move(heads));
        std::vector<JointPart> under;
        for (std::size_t i = 1; i < foot->parts.size(); ++i)
            {
                under.push_back(foot->parts[i]);
                if (under.back().name == "Foundation") under.back().name = "Foundation under the gable posts", under.back().part.setName(under.back().name);
                if (under.back().name == "Grout") under.back().name = "Grout under the gable posts", under.back().part.setName(under.back().name);
            }
        put(model, std::move(under), stands);
        // The rails between them; those of one length are one part.
        std::vector<double> at = {0.0};
        for (const GablePost& p : c->posts) at.push_back(p.from);
        for (std::size_t i = c->posts.size(); i-- > 0;) at.push_back(f.span - c->posts[i].from);
        at.push_back(f.span);
        const Transform front = Transform::translation(f.span, 0, 0) * gableTurn(-1.0), rear = Transform::translation(f.span, 0, length) * Transform::rotation(0, 1, 0, kPi) * front;
        PurlinKinds bars;
        const int cells = static_cast<int>(at.size()) - 1;
        for (int cell = 0; cell < cells; ++cell) {
            const std::size_t i = static_cast<std::size_t>(cell);
            Purlin rail = h.rail;
            rail.span = at[i + 1] - at[i];
            const Transform in = Transform::translation(0, 0, f.span - at[i + 1]);
            std::vector<std::array<Vec, 3>> lines;
            for (const double y : gableRows(h, *c, cell)) lines.push_back({Vec{-end.plane, y, 0}, Vec{-1, 0, 0}, cleatWay(h.rail, {0, -1, 0})});
            for (const bool back : {false, true})
                placePurlins(model, bars, rail, lines, 1, rail.span, h.fasteners, {(back ? rear : front) * in}, [&](std::size_t line, int, bool) {
                    return pieces(back ? HallSide::End : HallSide::Start, back ? cells - 1 - cell : cell, static_cast<int>(line), {});
                }, jamb);
        }
        bars.finish(model, h.rail, beamName(h.rail.kind, h.rail.size) + " gable rail", "Rail", {}, jamb, h.fasteners);
    }
    // --- The frames of the openings ----------------------------------------------------------------------------------------
    std::vector<OpeningPlace> placed;
    {
        std::vector<double> at = {0.0};
        for (const GablePost& p : c->posts) at.push_back(p.from);
        for (std::size_t i = c->posts.size(); i-- > 0;) at.push_back(f.span - c->posts[i].from);
        at.push_back(f.span);
        const Transform front = Transform::translation(f.span, 0, 0) * gableTurn(-1.0), rear = Transform::translation(f.span, 0, length) * Transform::rotation(0, 1, 0, kPi) * front;
        for (const HallOpening& o : c->openings) {
            OpeningPlace one;
            one.opening = o;
            const std::size_t cell = static_cast<std::size_t>(o.cell);
            if (o.side == HallSide::Left) one.at = Transform::translation(0, 0, o.cell * f.spacing);
            else if (o.side == HallSide::Right) one.at = Transform::translation(0, 0, (o.cell + 1) * f.spacing) * round;
            else if (o.side == HallSide::Start) one.at = front * Transform::translation(0, 0, f.span - at[cell + 1]);
            else one.at = rear * Transform::translation(0, 0, at[cell]);
            const bool gable = o.side == HallSide::Start || o.side == HallSide::End;
            one.plane = gable ? end.plane : col->h / 2.0;
            for (const int row : o.cut) one.rows.push_back(gable ? gableRows(h, *c, o.cell)[static_cast<std::size_t>(row)] : c->railsAt[static_cast<std::size_t>(row)]);
            placed.push_back(std::move(one));
        }
        frameOpenings(model, h.openings, h.rail, jamb, placed, h.fasteners);
    }
    const std::size_t steelParts = model.parts.size();
    std::vector<double> frameAt;
    for (int k = 0; k <= f.bays; ++k) frameAt.push_back(k * f.spacing);
    // --- The sheets ------------------------------------------------------------------------------------------------------
    if (h.sheets) {
        const HallCladding& clad = h.cladding;
        const double side = col->h / 2.0 + railHigh, deep = clad.deep(false), roofDeep = clad.deep(true), wide = length + 2.0 * verge + (gables ? 2.0 * deep : 0.0), from = -(wide - length) / 2.0;
        const int sheets = std::max(1, static_cast<int>(std::ceil(wide / 1000.0 - 1e-6)));
        const double cover = wide / sheets;
        const auto material = [](JointPart& p, std::uint32_t colour) {
            Appearance look;
            look.material = "steel", look.color = colour;
            p.part.setAppearance(look);
        };
        const double lift = raf->h / 2.0 + purlinHigh, eave = (side + deep + 60.0) / cos;
        const double slopeLong = f.span / 2.0 / cos + eave - 15.0;
        const auto skin = [&](const char* where, double width, double long1) {
            const bool onRoof = std::string(where) == "Roof";
            const std::string size = text(std::round(long1));
            return clad.kind == 0 ? sheetPart(std::string(where) + " sheet 45-0.75 x " + size, width, long1)
                                  : panelPart(std::string(where) + " panel " + clad.core() + " " + text(onRoof ? clad.roof : clad.wall) + " x " + size, width, long1, onRoof ? clad.roof : clad.wall, onRoof, "Sandwich panel");
        };
        JointPart roof = skin("Roof", cover, slopeLong);
        material(roof, 0xFF8C9AA6);
        // The daylight: which sheets have a clear piece, or which windows stand between the purlins.
        const RoofLights& lights = c->lights;
        std::vector<int> clear;
        std::vector<std::array<double, 4>> windows;      // along the hall and up from the sheets' foot
        const double lightFrom = std::round((slopeLong - eave) * 0.55 + eave - lights.length / 2.0);
        if (clad.lights == 1)
            for (int k = 0; k < lights.each; ++k) clear.push_back(static_cast<int>((k + 0.5) * sheets / lights.each));
        if (clad.lights == 2)
            for (int k = 0; k < lights.each; ++k) {
                const int row = k / f.bays, inRow = std::min(lights.each - row * f.bays, f.bays), n = k % f.bays, bay = static_cast<int>((n + 0.5) * f.bays / inRow);
                const std::size_t line = roofAt.size() > static_cast<std::size_t>(3 + 2 * row) ? roofAt.size() - static_cast<std::size_t>(3 + 2 * row) : 1;
                const double middle = (bay + 0.5) * f.spacing, low = roofAt[line] + 10.0 + eave;
                windows.push_back({middle - lights.width / 2.0, low, middle + lights.width / 2.0, low + (roofAt[line + 1] - roofAt[line]) - 20.0});
            }
        JointPart lowRoof = skin("Roof", cover, std::max(lightFrom, 100.0)), highRoof = skin("Roof", cover, std::max(slopeLong - lightFrom - lights.length, 100.0));
        material(lowRoof, 0xFF8C9AA6), material(highRoof, 0xFF8C9AA6);
        const std::string lightName = "Roof light " + text(std::round(cover)) + " x " + text(lights.length);
        JointPart light = clad.kind == 0 ? sheetPart(lightName, cover, std::max(lights.length, 100.0)) : panelPart(lightName, cover, std::max(lights.length, 100.0), clad.roof, true, "Roof light");
        {
            Appearance look;
            look.color = 0xFFDDEBF2, look.opacity = 45;
            light.part.setAppearance(look);
        }
        std::map<std::vector<std::array<double, 4>>, JointPart> cutRoofs;
        const auto topAt = [&](double x) { return f.eaves + x * std::tan(s->slope) + lift / cos - 12.0; };
        JointPart wall = skin("Wall", cover, topAt(-side - deep) - 60.0);
        material(wall, 0xFFD9DEE2);
        std::map<std::vector<std::array<double, 4>>, JointPart> cutWalls;
        for (int i = 0; i < sheets; ++i) {
            const double z = from + i * cover;
            for (const Transform& half : {Transform{}, Transform::translation(0, 0, length) * round}) {
                const Vec e = {cos, sin, 0};
                // Along the slope from the eaves; its width along the hall the way that keeps it right-handed.
                const Vec foot = plus(plus(plus({0, f.eaves, 0}, up, lift + 0.1), e, -eave), kHall, z);
                const bool rises = dot(cross(kHall, up), e) > 0.0;
                const auto lay = [&](double from1, double long1) { return half * placedBy(kHall, up, cross(kHall, up), plus(foot, e, rises ? from1 : from1 + long1)); };
                std::vector<std::array<double, 4>> taken;
                for (const auto& w : windows) {
                    const double a = turned(half, kHall)[2] < 0.0 ? length - w[2] : w[0], a1 = a + w[2] - w[0];
                    if (a1 - z > 0.5 && a - z < cover - 0.5) taken.push_back({std::max(a - z - 5.0, -5.0), (rises ? w[1] : slopeLong - w[3]) - 5.0, std::min(a1 - z + 5.0, cover + 5.0), (rises ? w[3] : slopeLong - w[1]) + 5.0});
                }
                if (std::find(clear.begin(), clear.end(), i) != clear.end()) {
                    lowRoof.places.push_back(lay(0.0, lightFrom));
                    light.places.push_back(lay(lightFrom, lights.length));
                    highRoof.places.push_back(lay(lightFrom + lights.length, slopeLong - lightFrom - lights.length));
                } else if (!taken.empty()) {
                    JointPart& mine = cutRoofs[taken];
                    if (mine.places.empty()) {
                        mine = skin("Roof", cover, slopeLong);
                        mine.name = std::string(clad.kind == 0 ? "Roof sheet" : "Roof panel") + " with an opening " + std::to_string(cutRoofs.size()), mine.part.setName(mine.name);
                        for (const auto& each : taken) sheetHole(mine.part, each, roofDeep);
                        material(mine, 0xFF8C9AA6);
                    }
                    mine.places.push_back(lay(0.0, slopeLong));
                } else {
                    roof.places.push_back(lay(0.0, slopeLong));
                }
                const Vec out = {-1, 0, 0}, high = cross(kHall, out);
                const Transform stood = placedBy(kHall, out, high, {-side - 0.1, high[1] > 0.0 ? 60.0 : topAt(-side - deep), z});
                // What the openings of this wall take out of it.
                std::vector<std::array<double, 4>> holes;     // over its width and its length
                const bool onRight = turned(half, kHall)[2] < 0.0;
                for (const OpeningPlace& o : placed) {
                    if (o.opening.side != (onRight ? HallSide::Right : HallSide::Left)) continue;
                    const double middle = (o.opening.cell + 0.5) * f.spacing, own = onRight ? length - middle : middle;
                    const double a0 = own - o.opening.width / 2.0 - z, a1 = own + o.opening.width / 2.0 - z;
                    const double tall = topAt(-side - deep) - 60.0;
                    const double b0 = high[1] > 0.0 ? o.opening.low - 60.0 : tall - (o.opening.high - 60.0), b1 = high[1] > 0.0 ? o.opening.high - 60.0 : tall - (o.opening.low - 60.0);
                    if (a1 > 0.5 && a0 < cover - 0.5) holes.push_back({std::max(a0, -5.0), std::max(b0, -5.0), std::min(a1, cover + 5.0), std::min(b1, tall + 5.0)});
                }
                if (holes.empty()) {
                    wall.places.push_back(half * stood);
                } else {
                    JointPart& mine = cutWalls[holes];
                    if (mine.places.empty()) {
                        mine = skin("Wall", cover, topAt(-side - deep) - 60.0);
                        mine.name = std::string(clad.kind == 0 ? "Wall sheet" : "Wall panel") + " with an opening " + std::to_string(cutWalls.size()), mine.part.setName(mine.name);
                        for (const auto& each : holes) sheetHole(mine.part, each, deep);
                        material(mine, 0xFFD9DEE2);
                    }
                    mine.places.push_back(half * stood);
                }
            }
        }
        put(model, {roof, wall}, {Transform{}});
        for (auto& [holes, part] : cutWalls) model.parts.push_back(part);
        for (auto& [holes, part] : cutRoofs) model.parts.push_back(part);
        if (!clear.empty()) put(model, {lowRoof, light, highRoof}, {Transform{}});
        if (!windows.empty()) {
            // A kerb on the two purlins with its lid.
            const double w = lights.width, l = windows.front()[3] - windows.front()[1], high = roofDeep + 200.0;
            JointPart window = piece("Roof window " + text(w) + " x " + text(std::round(l)));
            Sketch frame = at({0, 0, 0}, {0, 0, 1}, {1, 0, 0}), inside = at({0, high - 30.0, 0}, {0, 0, 1}, {1, 0, 0}), lid = at({0, high + 0.0, 0}, {0, 0, 1}, {1, 0, 0});
            rectangle(frame, 0.0, 0.0, l, w), rectangle(inside, 50.0, 50.0, l - 50.0, w - 50.0), rectangle(lid, -20.0, -20.0, l + 20.0, w + 20.0);
            extrude(window.part, std::move(frame), high, "Kerb");
            feature(window.part, FeatureType::Cut, std::move(inside), high, "Opening");
            extrude(window.part, std::move(lid), 30.0, "Glazing");
            Appearance look;
            look.color = 0xFFB9D6E4;
            window.part.setAppearance(look);
            for (const Transform& half : {Transform{}, Transform::translation(0, 0, length) * round})
                for (const auto& each : windows) {
                    const double a = turned(half, kHall)[2] < 0.0 ? length - each[2] : each[0];
                    const Vec e = {cos, sin, 0}, foot = plus(plus(plus({0, f.eaves, 0}, up, lift + 0.2), e, each[1] - eave), kHall, a);
                    const bool rises = dot(cross(kHall, up), e) > 0.0;
                    window.places.push_back(half * placedBy(kHall, up, cross(kHall, up), rises ? foot : plus(foot, e, l)));
                }
            model.parts.push_back(std::move(window));
        }
        {
            // Over the gap at the ridge, on the ribs' tops.
            const int caps = std::max(1, static_cast<int>(std::ceil(wide / 3000.0 - 1e-6)));
            JointPart cap = piece("Ridge cap " + text(std::round(wide / caps)));
            Sketch bent = at({0, 0, 0}, {1, 0, 0}, {0, 1, 0});
            const double w = 220.0, fall = w * std::tan(s->slope), thick = 0.75;
            outline(bent, {{-w, -fall}, {0, 0}, {w, -fall}, {w, -fall + thick}, {0, thick}, {-w, -fall + thick}});
            extrude(cap.part, std::move(bent), wide / caps, "Trapezoidal sheet");
            material(cap, 0xFF8C9AA6);
            const double top = f.eaves + f.span / 2.0 * std::tan(s->slope) + (lift + roofDeep + 4.0) / cos;
            for (int i = 0; i < caps; ++i) cap.places.push_back(Transform::translation(f.span / 2.0, top, from + i * wide / caps));
            put(model, {cap}, {Transform{}});
        }
        if (gables) {
            const double whole = f.span + 2.0 * side;
            const int half = std::max(1, static_cast<int>(std::ceil(whole / 2000.0 - 1e-6)));
            const double w = whole / 2.0 / half, plane = verge + 0.1;
            int cutGables = 0;
            for (int i = 0; i < 2 * half; ++i) {
                // Seen from outside, X to the right along the front's left-handed way: the front looks to -Z.
                const double x0 = -side + i * w, x1 = x0 + w;
                const auto top = [&](double x) { return topAt(std::min(x, f.span - x)); };
                const double most = std::max({top(x0), top(x1), top((x0 + x1) / 2.0)}) - 60.0;
                JointPart sheet = skin("Gable", w, most);
                sheet.name = std::string(clad.kind == 0 ? "Gable sheet " : "Gable panel ") + std::to_string(i + 1), sheet.part.setName(sheet.name);
                material(sheet, 0xFFD9DEE2);
                // Own X runs against the hall's X on the front, so that out × ... stays right-handed.
                const Transform stands = placedBy({-1, 0, 0}, {0, 0, -1}, cross({-1, 0, 0}, {0, 0, -1}), {x1, cross({-1, 0, 0}, {0, 0, -1})[1] > 0.0 ? 60.0 : 60.0 + most, -plane});
                const double y0 = top(x0), y1 = top(x1);
                Vec n = unit({-(y1 - y0), w, 0});
                trim(sheet.part, stands.inverse().apply({x0, y0, -plane}), turned(stands.inverse(), n), 3.0 * w + 500.0, "Slanted end");
                const Transform turn = Transform::translation(f.span, 0, length) * Transform::rotation(0, 1, 0, kPi);
                // One with an opening is of its own gable alone.
                for (const bool back : {false, true}) {
                    std::vector<std::array<double, 4>> holes;
                    for (const OpeningPlace& o : placed) {
                        if (o.opening.side != (back ? HallSide::End : HallSide::Start)) continue;
                        const double x = o.at.apply({0, 0, o.opening.span / 2.0})[0], own = back ? f.span - x : x;
                        const bool up = turned(stands, {0, 0, 1})[1] > 0.0;
                        const double a0 = x1 - own - o.opening.width / 2.0, a1 = x1 - own + o.opening.width / 2.0, b0 = o.opening.low - 60.0, b1 = o.opening.high - 60.0;
                        if (a1 > 0.5 && a0 < w - 0.5) holes.push_back({std::max(a0, -5.0), std::max(up ? b0 : most - b1, -5.0), std::min(a1, w + 5.0), std::min(up ? b1 : most - b0, most + 5.0)});
                    }
                    if (holes.empty()) {
                        sheet.places.push_back(back ? turn * stands : stands);
                    } else {
                        JointPart cut = sheet;
                        cut.name = std::string(clad.kind == 0 ? "Gable sheet" : "Gable panel") + " with an opening " + std::to_string(++cutGables), cut.part.setName(cut.name);
                        for (const auto& each : holes) sheetHole(cut.part, each, deep);
                        cut.places = {back ? turn * stands : stands};
                        model.parts.push_back(std::move(cut));
                    }
                }
                if (!sheet.places.empty()) put(model, {sheet}, {Transform{}});
            }
        }
        // --- The flashings: at the corners, along the verges, round the openings ----------------------------
        std::vector<JointPart> strips;
        const auto strip = [&](const std::string& what, double leg, const Vec& corner, Vec a, Vec b1, const Vec& along2, double long1, const Transform& put1) {
            // An angle of thin sheet from its corner along a and b.
            if (dot(cross(a, b1), along2) < 0.0) std::swap(a, b1);
            const std::string name = what + " " + text(std::round(long1));
            auto known = std::find_if(strips.begin(), strips.end(), [&](const JointPart& p) { return p.name == name; });
            if (known == strips.end()) {
                JointPart made = piece(name);
                Sketch bent = at({0, 0, 0}, {1, 0, 0}, {0, 1, 0});
                outline(bent, {{0, 0}, {leg, 0}, {leg, 0.75}, {0.75, 0.75}, {0.75, leg}, {0, leg}});
                extrude(made.part, std::move(bent), long1, "Trapezoidal sheet");
                material(made, 0xFF5F6B76);
                strips.push_back(std::move(made));
                known = std::prev(strips.end());
            }
            known->places.push_back(put1 * placedBy(a, b1, along2, corner));
        };
        const double outX = side + deep + 1.0, outZ = verge + deep + 1.0, tall = topAt(-side - deep) - 60.0;
        if (gables) {
            const Transform farEnd = Transform::translation(0, 0, length);
            for (const bool right : {false, true})
                for (const bool back : {false, true}) {
                    const double sx = right ? 1.0 : -1.0, sz = back ? 1.0 : -1.0;
                    strip("Corner flashing", std::max(150.0, deep + 60.0), {(right ? f.span : 0.0) + sx * (outX + 0.75), 60.0, (back ? length : 0.0) + sz * (outZ + 0.75)}, {-sx, 0, 0}, {0, 0, -sz}, {0, 1, 0}, tall, Transform{});
                    // Over the roof's edge, down on the gable's sheets.
                    const Vec e = {-sx * cos, sin, 0}, n = {sx * sin, cos, 0};
                    const Vec foot = {(right ? f.span : 0.0), f.eaves, (back ? length : 0.0) + sz * (outZ + 1.6)};
                    const Vec corner = plus(plus(foot, n, lift + roofDeep + 2.0), e, -eave);
                    strip("Verge flashing", std::max(150.0, roofDeep + 60.0), corner, {-n[0], -n[1], 0}, {0, 0, -sz}, e, slopeLong - 30.0, Transform{});
                }
        }
        for (const OpeningPlace& o : placed) {
            const double z0 = (o.opening.span - o.opening.width) / 2.0, z1 = z0 + o.opening.width, x = -(o.plane + railHigh + deep + 1.2), low = std::max(o.opening.low, 60.0);
            const Vec in = {1, 0, 0};
            strip("Trim of an opening", 60.0, {x - 0.75, low, z0 + 0.8}, in, {0, 0, -1}, {0, 1, 0}, o.opening.high - low, o.at);
            strip("Trim of an opening", 60.0, {x - 0.75, low, z1 - 0.8}, in, {0, 0, 1}, {0, 1, 0}, o.opening.high - low, o.at);
            strip("Trim of an opening", 60.0, {x - 0.75, o.opening.high - 0.8, z0 + 1.0}, in, {0, 1, 0}, kHall, o.opening.width - 2.0, o.at);
            if (o.opening.low > 0.0) strip("Trim of an opening", 60.0, {x - 0.75, o.opening.low + 0.8, z0 + 1.0}, in, {0, -1, 0}, kHall, o.opening.width - 2.0, o.at);
        }
        for (JointPart& each : strips) model.parts.push_back(std::move(each));
        openingLeaves(model, placed, railHigh);
        if (c->drain) {
            // The roof sheets' lower edge at their underside.
            const double edgeX = -sin * (lift + 0.1) - cos * eave, edgeY = f.eaves + cos * (lift + 0.1) - sin * eave;
            placeGutters(model, *c->drain, frameAt, edgeX, edgeY, -(side + deep + 2.5), from + 1.0, wide - 2.0, {Transform{}, Transform::translation(0, 0, length) * round});
        }
    }
    const std::size_t cladParts = model.parts.size();
    // --- The floor -------------------------------------------------------------------------------------------------------
    FloorGround ground;
    ground.span = f.span, ground.spacing = f.spacing, ground.bays = f.bays, ground.postsOff = gables ? end.middle : 0.0;
    ground.x0 = -(col->h / 2.0 + railHigh), ground.x1 = f.span - ground.x0;
    ground.z0 = gables ? -verge : -col->b / 2.0, ground.z1 = length - ground.z0;
    for (const GablePost& p : c->posts) ground.posts.push_back(p.from);
    for (std::size_t i = c->posts.size(); i-- > 0;) ground.posts.push_back(f.span - c->posts[i].from);
    if (c->floor) model.parts.push_back(floorSlab(model, h.floor, ground));
    std::vector<StripPiece> strips;
    if (c->edge) strips = edgeStrips(h.edge, *c->edge, h.floor, ground, *c->columnFooting, c->postFooting);
    for (const StripPiece& each : strips) model.parts.push_back(each.part);
    JointView front = seen("front"), side = seen("right");
    frameDimensions(front, f, *s, length);
    side.dimensions.push_back({false, {{f.span, 0, 0}, {f.span, 0, length}}, 1, true});
    std::vector<Vec3d> axes;
    for (int k = 0; k <= f.bays; ++k) axes.push_back({f.span, 0, k * f.spacing});
    side.dimensions.push_back({false, axes, 0, true});
    model.views = {front, side, seen("isometric")};
    model.views.insert(model.views.end(), s->details.begin(), s->details.end());
    model.notes = {"the gussets of the bracing are parts of their own: they are welded to the frames' webs", "the bracing meets the frames near its nodes, not in them: clear of the haunch, the ridge and the base"};
    if (skipped) model.notes.push_back("where the bracing's gussets hold the rafter no fly brace stands beside them");
    if (gables) model.notes.push_back("the gables' rails come up to the last height that fits between two posts; over it the sheets hang on the rafter's edge strip");
    model.notes.push_back(h.sheets ? "the sheets are drawn as they cover, butted: their laps and the drip at the foot are left out" : "the cladding is not modelled: 'sheets' puts it in");
    if (!placed.empty()) model.notes.push_back("the jambs of gates and doors stand on the floor with two anchors M12 each; the gate, door and windows themselves are bought");
    if (h.foundations) {
        model.also.push_back(foundationPlan(model, f, c->posts, end.middle, c->edge ? std::array<double, 3>{h.edge.width, c->edge->height, ground.x0} : std::array<double, 3>{}));
        const auto anchorOf = [&](const Footing& block) -> const JointPart* {
            for (const JointPart& each : model.parts)
                if (each.name.rfind("Anchor " + block.base.anchor + " x ", 0) == 0) return &each;
            return nullptr;
        };
        const auto deep = [&](const Footing& block) { return h.floor.on && h.tied ? h.floor.thickness / 2.0 - block.base.grout : 0.0; };
        model.also.push_back(blockPlan("Reinforcement under the columns - " + std::to_string(2 * (f.bays + 1)) + " blocks", *c->columnFooting, c->columnBlock, deep(*c->columnFooting), anchorOf(*c->columnFooting)));
        if (c->postFooting) model.also.push_back(blockPlan("Reinforcement under the gable posts - " + std::to_string(4 * c->posts.size()) + " blocks", *c->postFooting, c->postBlock, deep(*c->postFooting), anchorOf(*c->postFooting)));
    }
    if (c->edge && c->postFooting && c->edge->anchorage > c->postFooting->width) model.notes.push_back("where a block is narrower than the frost strip's bars reach they run through it and lap with the next strip's");
    // The strip's bars, by the length of its pieces; stubs at the corners are cast with their neighbours.
    bool first = true;
    for (const StripPiece& each : strips) {
        if (each.length < 600.0) continue;
        JointModel own = stripPlan("Reinforcement of the frost strip " + text(std::round(each.length)) + " - " + std::to_string(each.part.places.size()) + " pieces", h.edge, *c->edge, each.length);
        // Its hoops are the same in all of them: bent bars are drawn with the longest.
        if (!std::exchange(first, false)) for (JointPart& bar : own.parts) bar.plateFrom.clear();
        model.also.push_back(std::move(own));
    }
    if (c->floor && (c->tie || c->loop)) model.also.push_back(floorPlan("Floor " + model.name.substr(5), h.floor, *c->floor, ground, c->columnFooting, c->postFooting, c->tie, c->loop));
    if (h.sheets || c->floor) {
        // Its drawing shows the steel; the cladding has sheets of its own, its ribs left off.
        JointModel steel;
        steel.name = "Steel structure " + model.name.substr(5);
        steel.parts.assign(model.parts.begin(), model.parts.begin() + static_cast<std::ptrdiff_t>(steelParts));
        std::erase_if(steel.parts, [](const JointPart& p) { return p.places.empty(); });
        model.drawnAs = steel.name;
        if (h.sheets) model.also.push_back(claddingPlan(model, steelParts, cladParts, f, placed));
        model.also.push_back(std::move(steel));
    }
    return model;
}

std::optional<JointModel> bracingModel(const HallBracing& b, std::string* error) {
    const auto c = checkBracing(b);
    if (!c) return refuse<JointModel>(error, "the column is unknown");
    // The frames beside it as plain profiles: a rafter of its height, a column of three quarters of it.
    const auto nearest = [](ToolboxKind kind, double h) {
        std::string best;
        double least = 1e9;
        for (const std::string& size : toolboxSizes(kind)) {
            const auto d = rolledDimensions(kind, size);
            if (d && std::fabs(d->h - h) < least) least = std::fabs(d->h - h), best = size;
        }
        return best;
    };
    const std::string rafterSize = nearest(ToolboxKind::IBeam, b.rafterHeight), columnSize = nearest(ToolboxKind::WideBeamA, 0.75 * b.rafterHeight);
    const auto raf = rolledDimensions(ToolboxKind::IBeam, rafterSize), col = rolledDimensions(ToolboxKind::WideBeamA, columnSize);
    const double slope = b.slope * kPi / 180.0, cos = std::cos(slope), sin = std::sin(slope);
    JointModel model;
    model.name = "Bracing of a hall " + text(b.span / 1000.0) + " x " + text(b.bays * b.spacing / 1000.0) + " m";
    model.large = true;
    // One of the braced bays.
    HallBracing one = b;
    one.bays = one.braced = 1;
    JointPart rafter = piece(beamName(ToolboxKind::IBeam, rafterSize) + " rafter"), column = piece(beamName(ToolboxKind::WideBeamA, columnSize) + " column");
    const double from = col->h / 2.0 / cos + raf->h / 2.0 * std::tan(slope) + 5.0, to = b.span / 2.0 / cos - raf->h / 2.0 * std::tan(slope) - 2.0;
    barOn(rafter.part, ToolboxKind::IBeam, rafterSize, {from * cos, b.eaves + from * sin, 0}, {cos, sin, 0}, {-sin, cos, 0}, to - from, "Beam");
    barOn(column.part, ToolboxKind::WideBeamA, columnSize, {0, 0, 0}, {0, 1, 0}, {1, 0, 0}, b.eaves + raf->h / 2.0 / cos, "Column");
    const Braced frames{b.eaves, slope, b.span, b.spacing, *col, *raf, 0.0, 0.0, 0.0, false, {}};
    if (!placeBracing(model, one, *c, frames, rafter.part, Transform{}, column.part, Transform{}, true, error)) return std::nullopt;
    const Transform round = turnedRound(b.span), next = Transform::translation(0, 0, b.spacing);
    rafter.places = column.places = {Transform{}, round, next, next * round};
    model.parts.insert(model.parts.begin(), {column, rafter});
    JointView front = seen("front"), side = seen("right");
    front.dimensions.push_back({false, {{0, 0, b.spacing}, {b.span, 0, b.spacing}}, 0, true});
    front.dimensions.push_back({true, {{0, 0, b.spacing}, {0, b.eaves, b.spacing}}, 0, true});
    side.dimensions.push_back({false, {{b.span, 0, 0}, {b.span, 0, b.spacing}}, 0, true});
    for (const double at1 : {0.0, b.span}) {
        front.axes.push_back({Vec3d{at1, 0, b.spacing}, Vec3d{at1, b.eaves, b.spacing}});
        front.axes.push_back({Vec3d{at1, b.eaves, b.spacing}, Vec3d{b.span / 2.0, b.eaves + b.span / 2.0 * std::tan(slope), b.spacing}});
    }
    model.views = {front, side, seen("top"), seen("isometric")};
    model.notes = {"one of the braced bays; the frames beside it are plain profiles, only to show where it sits"};
    model.notes.push_back("the gussets of the bracing are parts of their own: they are welded to the frames' webs");
    return model;
}

void addHallNames(std::vector<const char*>& names, std::vector<const char*>& notes) {
    names.insert(names.end(), std::begin(kNames), std::end(kNames));
    notes.insert(notes.end(), std::begin(kNotes), std::end(kNotes));
}

}  // namespace ctrl3d::core
