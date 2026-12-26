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
#include "StudyParts.h"

namespace ctrl3d::core {

using namespace parts;

namespace {

#define FIELD(text) QT_TRANSLATE_NOOP("Joint", text)

const char* const kNames[] = {
    // What stands beside the hall and in it: its own name follows (nameIn).
    FIELD("Lean-to - %1"), FIELD("Mezzanine - %1"), FIELD("Stairs - %1"),
    FIELD("Barrier post %1"), FIELD("Barrier post"), FIELD("Filling of a barrier post"), FIELD("Foundation under the barriers"), FIELD("Room of the tube"),
    FIELD("%1 bracket of the sag rods"), FIELD("%1 bracket of a tie"), FIELD("Bracket"), FIELD("Threaded rod %1"), FIELD("Threaded rod"), FIELD("Spacer tube %1"), FIELD("Spacer tube"), FIELD("Tie %1"), FIELD("Taper washer %1"), FIELD("Taper washer"),
    FIELD("Anchor holes"),
    FIELD("Lean-to's %1 column"), FIELD("Lean-to's %1 column %2"), FIELD("%1 stud"), FIELD("%1 stud %2"), FIELD("%1 end rail"), FIELD("%1 end rail %2"), FIELD("Wall flashing %1"), FIELD("Rafter's end plate"), FIELD("Column's cap plate"),
    FIELD("Reinforcement under the lean-to's columns - %1 blocks"), FIELD("Reinforcement under the mezzanine's columns - %1 blocks"),
    FIELD("Wall sheet with an opening %1"), FIELD("Gable sheet with an opening %1"),
    // Before the plain rails and posts: the first that fits is taken.
    FIELD("%1 gable rail"), FIELD("%1 gable rail %2"), FIELD("%1 gable post"), FIELD("%1 gable post %2"),
    FIELD("Portal frame %1"), FIELD("Hall %1"), FIELD("Bracing of a hall %1"), FIELD("Purlin %1"), FIELD("Wall rail %1"), FIELD("%1 rafter"), FIELD("%1 purlin"), FIELD("%1 rail"), FIELD("%1 diagonal"),
    FIELD("%1 strut %2"), FIELD("%1 rafter to a middle column"), FIELD("%1 rafter to a middle column %2"), FIELD("%1 middle column"), FIELD("%1 middle column %2"), FIELD("%1 high column"), FIELD("%1 high column %2"),
    FIELD("High corner's end plate"), FIELD("End plate at a middle column"), FIELD("Middle column's base plate"), FIELD("Foundation between two aisles"), FIELD("Grout between two aisles"), FIELD("Flashing of the high eaves %1"), FIELD("Reinforcement between two aisles - %1 blocks"),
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
    FIELD("the studs of the lean-to's end walls stand on the floor with two anchors M12 each"),
    FIELD("the lean-to's roof runs into the hall's: a lower one"), FIELD("the lean-to's roof comes too low over its own columns: a higher or a flatter one"), FIELD("the lean-to's rafters do not fit between two of the wall's rails: rails further apart"),
    FIELD("an opening reaches into the lean-to's roof"),
    FIELD("the lean-to's blocks run into the hall's: a wider one"), FIELD("the mezzanine is too wide for the hall beside its columns' blocks"), FIELD("the crane runs into the mezzanine: a lower one or none"), FIELD("the mezzanine leaves less than 2100 mm under its beams: a higher one"),
    FIELD("the mezzanine leaves less than 2100 mm under the hall's rafters: a lower one"), FIELD("the mezzanine is too narrow for its stairs between two columns"), FIELD("the mezzanine's stairs run into the bracing of its end: a wider one"), FIELD("the mezzanine with its stairs is longer than the hall"),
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
    FIELD("the columns between two aisles are wider than the outer ones: the gables' rails do not pass them"), FIELD("a bar longer than twelve metres: ordered to length, or spliced where little moment is"),
    FIELD("the box gutters between the aisles hang on brackets from the purlins and need an overflow at both ends"),
    FIELD("the gable's post does not fit under the rafter there: a deeper one"),
    FIELD("the bracing's diagonals are modelled of angles alone"),
    FIELD("the bracing meets the frames near its nodes, not in them: clear of the haunch, the ridge and the base"),
    // Why a piece has no NC file (geom/NcExport.cpp).
    FIELD("a plane through it gives no outline"), FIELD("it is in more pieces than one"), FIELD("its section is unknown"), FIELD("it is no straight extrusion"),
    FIELD("a round tube with holes or shaped ends: its cut is on the drawing"), FIELD("it is neither a plate nor a profile of the tables"),
    FIELD("it has features other than extrusions and cuts"), FIELD("nothing of it is left"), FIELD("it is no ctrl3CAD part"), FIELD("its file has %1 kg and the part %2 kg: check it"),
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
    std::vector<JointPart> corner, base, middle;     // bolts; anchors, grout, block; the ridge's bolts: of the left half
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

// The left half with its column; 'high': of a roof of one slope the right column with its corner, seen turned
// round; 'inner': a half that ends on a column between two aisles.
enum class FrameEnd { Outer, Inner, High };
std::optional<FrameSolids> frameSolids(const PortalFrame& given, const PortalJoints& joints, std::string* error, FrameEnd end = FrameEnd::Outer) {
    PortalFrame f = given;
    if (end == FrameEnd::Inner) f.columnKind = f.innerKind, f.columnSize = f.innerSize;
    if (end == FrameEnd::High) f.eaves = given.rightEaves(), f.slope = -given.slope;
    const auto col = rolledDimensions(f.columnKind, f.columnSize), raf = rolledDimensions(f.rafterKind, f.rafterSize);
    if (!col || !raf) return refuse<FrameSolids>(error, "the column is unknown");
    FrameSolids out;
    const double slope = f.slope * kPi / 180.0, tan = std::tan(slope), cos = std::cos(slope);
    const EndPlateJoint &corner = end == FrameEnd::Inner ? *joints.inner : end == FrameEnd::High ? *joints.high : joints.corner, &ridge = joints.ridge;
    const ColumnBase& base = end == FrameEnd::Inner ? *joints.innerBase : joints.base;
    out.eaves = f.eaves, out.slope = slope;
    const double plate = col->h / 2.0 + corner.tp, atPlate = f.eaves + plate * tan;       // the corner's plate and the axis there
    // As far as the ridge, or on a roof of one slope as the other corner's plate.
    const double toRidge = f.mono ? f.span - col->h / 2.0 - (end == FrameEnd::High ? joints.corner.tp : joints.high->tp) : f.span / 2.0 - ridge.tp, atRidge = f.eaves + toRidge * tan;
    const double along1 = (toRidge - plate) / cos + (f.mono ? 0.0 : raf->h * tan / 2.0 + 0.4 * raf->h) + (f.mono && std::fabs(tan) > 1e-9 ? raf->h * std::fabs(tan) + 1.0 : 0.0);     // past the ridge's plate, cut off there
    const auto cornerModel = endPlateModel(corner, along1, error, atPlate - base.tp);
    if (!cornerModel) return std::nullopt;
    const auto baseModel = columnBaseModel(base, 0.0, error);
    if (!baseModel) return std::nullopt;
    // From the corner's own coordinates (the beam along z from its plate) into the hall's.
    const Transform fromCorner = placedBy({0, 0, -1}, {0, 1, 0}, {1, 0, 0}, {plate, atPlate, 0});
    const Transform fromRidge = placedBy({0, 0, 1}, {0, 1, 0}, {-1, 0, 0}, {toRidge, atRidge, 0});
    const Transform fromBase = placedBy({0, 0, 1}, {1, 0, 0}, {0, 1, 0}, {0, base.tp, 0});
    out.columnAt = out.rafterAt = fromCorner;
    const double around = std::max(1.25 * raf->h, 0.8 * (raf->h + f.haunchDepth));
    out.details.push_back(detailOf(*cornerModel, fromCorner, {plate, atPlate - 0.5 * f.haunchDepth, 0}, around, 'A'));
    for (const JointPart& each : cornerModel->parts) {
        if (each.name.find(" with haunch") != std::string::npos || each.name.find(" with end plate") != std::string::npos) out.rafter = each;
        else if (each.name.find(" column") != std::string::npos) out.column = each;
        else {
            JointPart copy = each;
            for (Transform& p : copy.places) p = fromCorner * p;
            out.corner.push_back(std::move(copy));
        }
    }
    std::optional<JointModel> ridgeModel;
    if (!f.mono) {
        ridgeModel = endPlateModel(ridge, 0.0, error);
        if (!ridgeModel) return std::nullopt;
        out.details.push_back(detailOf(*ridgeModel, fromRidge, {f.span / 2.0, atRidge, 0}, 0.9 * raf->h, 'B'));
        graft(out.rafter.part, ridgeModel->parts.front().part, fromCorner.inverse() * fromRidge, {"Beam"});
        std::vector<JointPart> bolts(std::next(ridgeModel->parts.begin()), ridgeModel->parts.end());
        for (JointPart& each : bolts)
            for (Transform& p : each.places) p = fromRidge * p;
        out.middle = std::move(bolts);
    } else if (end == FrameEnd::Outer) {
        // The other end of the same bar.
        const auto other = endPlateModel(*joints.high, 0.0, error);
        if (!other) return std::nullopt;
        const double tall = given.rightEaves(), rightPlate = col->h / 2.0 + joints.high->tp;
        const Transform fromHigh = turnedRound(f.span) * placedBy({0, 0, -1}, {0, 1, 0}, {1, 0, 0}, {rightPlate, tall - rightPlate * tan, 0});
        for (const JointPart& each : other->parts)
            if (each.name.find(" with haunch") != std::string::npos || each.name.find(" with end plate") != std::string::npos) graft(out.rafter.part, each.part, fromCorner.inverse() * fromHigh, {"Beam"});
    }
    out.details.push_back(detailOf(*baseModel, placedBy({0, 0, -1}, {0, 1, 0}, {1, 0, 0}, {0, base.tp, 0}), {0, 0, 0}, std::max(1.3 * col->h, 1.1 * base.hef), 'C'));
    graft(out.column.part, baseModel->parts.front().part, fromCorner.inverse() * fromBase, {"Column"});
    // The base's other parts stand in its own assembly, y up.
    const Transform stood = placedBy({0, 0, 1}, {0, 1, 0}, {-1, 0, 0}, {0, base.tp, 0});
    for (std::size_t i = 1; i < baseModel->parts.size(); ++i) {
        JointPart each = baseModel->parts[i];
        if (each.name == "Foundation") each.name = end == FrameEnd::Inner ? "Foundation between two aisles" : "Foundation under the columns", each.part.setName(each.name);
        if (each.name == "Grout" && end == FrameEnd::Inner) each.name = "Grout between two aisles", each.part.setName(each.name);
        for (Transform& p : each.places) p = stood * p;
        out.base.push_back(std::move(each));
    }
    if (end == FrameEnd::Inner) {
        // The other aisle's corner is the same on its other flange: its holes there.
        std::vector<std::string> but;
        for (const Feature& each : out.column.part.features())
            if (each.name != "Bolt holes") but.push_back(each.name);
        const Document once = out.column.part;
        const Transform own = fromCorner.inverse() * Transform::rotation(0, 1, 0, kPi) * fromCorner;
        graft(out.column.part, once, own, but);
    }
    const std::string rafterName = beamName(f.rafterKind, f.rafterSize) + (end == FrameEnd::Inner ? " rafter to a middle column" : " rafter");
    if (end == FrameEnd::Inner) out.column.name = beamName(f.columnKind, f.columnSize) + " middle column";
    if (end == FrameEnd::High) out.column.name = beamName(f.columnKind, f.columnSize) + " high column";
    out.column.part.setName(out.column.name);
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
    out.ridge = ridgeModel ? highest(ridgeModel->parts.front().part, fromRidge, "Beam") : out.top;
    out.ridgeAxis = given.top();
    return out;
}

// All of a frame: its halves, each from the left one's coordinates, and which kind each is.
struct FrameHalf {
    Transform at;
    bool right = false, inner = false;       // turned round; ending on a column between two aisles
    int aisle = 0;
};
struct WholeFrame {
    FrameSolids outer;
    std::optional<FrameSolids> inner, high;
    std::vector<FrameHalf> halves;           // of the roof
    Transform other;                         // where the right column's own coordinates stand
    const FrameSolids& of(const FrameHalf& half) const { return half.inner ? *inner : outer; }
    const FrameSolids& rightWall() const { return high ? *high : outer; }
};
std::vector<FrameHalf> halvesOf(const PortalFrame& f) {
    std::vector<FrameHalf> out;
    if (f.mono) return {{Transform{}, false, false, 0}};
    for (int a = 0; a < f.aisles; ++a) {
        const Transform along1 = a == 0 ? Transform{} : Transform::translation(a * f.span, 0, 0);
        out.push_back({along1, false, a > 0, a});
        out.push_back({along1 * turnedRound(f.span), true, a + 1 < f.aisles, a});
    }
    return out;
}
std::optional<WholeFrame> wholeFrame(const PortalFrame& f, const PortalJoints& joints, std::string* error) {
    WholeFrame out;
    auto outer = frameSolids(f, joints, error);
    if (!outer) return std::nullopt;
    out.outer = std::move(*outer);
    if (f.aisles > 1) {
        out.inner = frameSolids(f, joints, error, FrameEnd::Inner);
        if (!out.inner) return std::nullopt;
    }
    if (f.mono) {
        out.high = frameSolids(f, joints, error, FrameEnd::High);
        if (!out.high) return std::nullopt;
    }
    out.halves = halvesOf(f);
    out.other = turnedRound(f.width());
    return out;
}
// Its bolts, anchors, grout and blocks.
void fixFrame(JointModel& model, const WholeFrame& w, const std::vector<Transform>& frames) {
    const auto lay = [&](const std::vector<JointPart>& parts, const Transform& at1) {
        std::vector<Transform> places;
        for (const Transform& z : frames) places.push_back(z * at1);
        put(model, parts, places);
    };
    for (const FrameHalf& half : w.halves) {
        lay(w.of(half).corner, half.at);
        if (!half.right) lay(w.outer.middle, half.at);
        if (half.inner && !half.right) lay(w.inner->base, half.at);
    }
    if (w.high) lay(w.high->corner, w.other);
    lay(w.outer.base, Transform{}), lay(w.outer.base, w.other);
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
    bool sag = false, ties = false;            // holes for the sag rods; for the brackets of their flats
    bool operator<(const PurlinEnds& o) const { return std::tie(open, part, up, down, over, fly, sag, ties) < std::tie(o.open, o.part, o.up, o.down, o.over, o.fly, o.sag, o.ties); }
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
    if (cold) out.web = cold->t, out.off = (p.kind == ToolboxKind::ZPurlin ? cold->t / 2.0 : 0.0) - b.plate / 2.0 + 0.02;   // a hair off the web: they touch, no more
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

// The sag rods of a run of purlins or rails.
constexpr double kSagAside = 22.0;             // mm, two fields' rods from the middle between them
struct SagLay {
    int each = 0;                              // 0: none
    SagCheck check;
    double d0 = 14.0;                          // mm, the webs' holes
    std::function<bool(std::size_t field, int bay)> free;   // no opening between two lines there
    bool ties() const { return each > 0 && check.ties; }
    // The run of fields under the uppermost line that has one: its lines from the lowest on.
    std::pair<std::size_t, std::size_t> run(std::size_t lines, int bay) const {
        if (each < 1 || lines < 2) return {0, 0};
        const auto open = [&](std::size_t field) { return !free || free(field, bay); };
        std::size_t top = lines - 1;
        while (top > 0 && !open(top - 1)) --top;
        std::size_t low = top;
        while (low > 0 && open(low - 1)) --low;
        return {low, top};
    }
    // Where its flats end by a frame, one after the other.
    std::vector<double> tiesAt() const {
        std::vector<double> out = {kTieFirst};
        if (each > 2) out.push_back(kTieFirst + kTieNext);
        return out;
    }
};
// Of those found by the check, for bars that take them: webs, deep enough for the brackets.
SagLay sagLay(const std::optional<SagCheck>& check, int each, const Purlin& p, double slope) {
    SagLay out;
    const auto d = rolledDimensions(p.kind, p.size);
    if (!check || each < 1 || !d) return out;
    out.each = each, out.check = *check;
    // Over a ridge the rod goes through the web aslant.
    const BoltSize* b = boltOf(check->rod);
    out.d0 = b->d0 + (check->ties ? 0.0 : std::ceil(d->tw * std::tan(slope)));
    if (d->h < 135.0) out.check.ties = false;
    return out;
}

JointPart purlinPart(const Purlin& p, const std::string& name, const std::string& what, const PurlinEnds& ends = {}, const FlyShape& fly = {}, const JambShape& jamb = {}, const SagLay& sag = {}) {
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
    if (ends.sag)
        for (int k = 1; k <= sag.each; ++k)
            for (const double aside1 : {-kSagAside, kSagAside}) holes.circles.push_back({{h / 2.0, p.span * k / (sag.each + 1) + aside1}, sag.d0 / 2.0});
    if (ends.ties)
        for (const double at1 : sag.tiesAt())
            for (const double way : {-32.0, 32.0})
                for (const double z : {at1 + way, p.span - at1 + way}) holes.circles.push_back({{h / 2.0, z}, boltOf(sag.check.bolt)->d0 / 2.0});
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
    void finish(JointModel& model, const Purlin& p, const std::string& name, const std::string& what, const FlyShape& fly, const JambShape& jamb, bool fasteners, const SagLay& sag = {}) {
        int number = 0;
        std::vector<JointPart> angles;
        BoltSet feet("M12", "8.8");
        for (auto& [key, places] : all) {
            Purlin one = p;
            one.span = static_cast<double>(key.first) / 10.0;
            const bool framing = !jamb.rail1.empty() && (key.second.up || key.second.down);
            if (framing) one.size = jamb.rail1;
            JointPart bar = purlinPart(one, all.size() > 1 ? (framing ? beamName(one.kind, one.size) + name.substr(beamName(p.kind, p.size).size()) : name) + " " + std::to_string(++number) : name, what, key.second, fly, jamb, sag);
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
void placePurlins(JointModel& model, PurlinKinds& kinds, const Purlin& p, const std::vector<std::array<Vec, 3>>& lines, const std::vector<double>& frames, bool fasteners, const std::vector<Transform>& halves,
                  const EndsOf& endsOf = {}, const JambShape& jamb = {}, const SagLay& sag = {}) {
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
            for (int bay = 0; bay + 1 < static_cast<int>(frames.size()); ++bay) {
                const double from1 = frames[static_cast<std::size_t>(bay)], spacing = frames[static_cast<std::size_t>(bay) + 1] - from1;
                const double z0 = back ? -from1 - spacing : from1;
                const Vec start = plus(on, kHall, right ? z0 : z0 + spacing);
                const Vec along1 = right ? kHall : Vec{0, 0, -1};
                for (const PurlinEnds& world : endsOf ? endsOf(line, bay, back) : std::vector<PurlinEnds>{{}}) {
                PurlinEnds own = world;
                if (sag.each > 0 && own.part == 0) own.sag = true, own.ties = sag.ties() && sag.run(lines.size(), bay).second == line && sag.run(lines.size(), bay).first < line;
                const double sheet = !jamb.rail1.empty() && (world.up || world.down) ? rolledDimensions(p.kind, jamb.rail1)->tw : thick;
                if (right == back) {
                    std::swap(own.over[0], own.over[1]), std::swap(own.fly[0], own.fly[1]);
                    if (own.part != 0) own.part = 3 - own.part;
                }
                kinds.all[{std::lround(spacing * 10.0), own}].push_back(half * placedBy(against, n, along1, start));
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

// --- The sag rods of purlins and rails ------------------------------------------------------------------------
// A round rod of its own along 'n' from 'point'; those of one length are one part.
void addRod(std::vector<JointPart>& rods, const BoltSize& bolt, double length, const Vec& point, const Vec& n, const Transform& half) {
    const double whole = std::ceil(length);
    const std::string name = "Threaded rod " + bolt.name + " x " + text(whole) + " - 4.6";
    auto known = std::find_if(rods.begin(), rods.end(), [&](const JointPart& each) { return each.name == name; });
    if (known == rods.end()) {
        JointPart made = piece(name);
        Sketch round = level(0.0);
        round.circles.push_back({{0.0, 0.0}, bolt.d / 2.0});
        extrude(made.part, std::move(round), whole, "Threaded rod");
        rods.push_back(std::move(made)), known = std::prev(rods.end());
    }
    known->places.push_back(half * along(plus(point, n, (length - whole) / 2.0), n));
}

// Between the lines of placePurlins, from the lowest one that has a field over it up; 'crown' when the
// last line's rods go on over the ridge.
void placeSag(JointModel& model, const SagLay& sag, const Purlin& p, const std::vector<std::array<Vec, 3>>& lines, const std::vector<double>& frames, bool fasteners, const std::vector<Transform>& halves) {
    const auto s = rolledDimensions(p.kind, p.size);
    if (sag.each < 1 || !s || lines.size() < 2) return;
    const BoltSize& rod = *boltOf(sag.check.rod);
    const BoltSize& tieBolt = *boltOf(sag.check.bolt);
    const Fastener& row = *fastenerOf(sag.check.rod);
    const double past = row.washer + row.nut + 6.0;
    const double ends = tieEnd(sag.check.bolt);
    std::vector<JointPart> rods;
    JointPart nuts = nutPart(rod, row), washers = washerPart(rod, row);
    // The brackets: Y up along the web from the heel, X the way the other leg stands out, Z along the hall.
    const auto angle = rolledDimensions(ToolboxKind::EqualAngle, sag.check.angle);
    const double g = sagGauge(sag.check.angle), t = angle->tw;
    const auto bracket = [&](const char* what, double wide, const std::vector<double>& onWeb, double d0, const std::vector<double>& onLeg) {
        JointPart out = piece(beamName(ToolboxKind::EqualAngle, sag.check.angle) + " " + what);
        barOn(out.part, ToolboxKind::EqualAngle, sag.check.angle, {0, 0, -wide / 2.0}, {0, 0, 1}, {0, 1, 0}, wide, "Bracket");
        Sketch web = at({200, 0, 0}, {0, 1, 0}, {0, 0, 1}), leg = at({0, 200, 0}, {0, 0, 1}, {1, 0, 0});
        for (const double z : onWeb) web.circles.push_back({{g, z}, d0 / 2.0});
        for (const double z : onLeg) leg.circles.push_back({{z, g}, tieBolt.d0 / 2.0});
        feature(out.part, FeatureType::Cut, std::move(web), 400.0, "Bolt holes");
        feature(out.part, FeatureType::Cut, std::move(leg), 400.0, "Bolt holes");
        forWorkshop(out, "right", "S235");
        return out;
    };
    const bool tied = sag.ties();
    JointPart low = bracket("bracket of the sag rods", 170.0, {-kSagAside, kSagAside}, rod.d0, {-55.0, 55.0}), high = bracket("bracket of a tie", 110.0, {-32.0, 32.0}, tieBolt.d0, {0.0});
    BoltSet bolts(sag.check.bolt, "8.8"), spare(sag.check.rod, "8.8");
    const double flatThick = std::atof(sag.check.flat.c_str() + sag.check.flat.rfind(' ')), flatWide = std::atof(sag.check.flat.c_str());
    for (const Transform& half : halves) {
        const bool back = turned(half, kHall)[2] < 0.0;
        for (int bay = 0; bay + 1 < static_cast<int>(frames.size()); ++bay) {
            const auto [first, top] = sag.run(lines.size(), bay);
            if (first >= top) continue;
            const double from = frames[static_cast<std::size_t>(bay)], spacing = frames[static_cast<std::size_t>(bay) + 1] - from, z0 = back ? -from - spacing : from;
            // The web's middle of a line, its two faces along the way up.
            const auto middle = [&](std::size_t i, double z) { return plus(plus(lines[i][0], lines[i][1], s->h / 2.0), kHall, z); };
            const Vec up = unit(plus(lines[top][0], lines[first][0], -1.0)), n = lines[top][1];
            const auto faces = [&](std::size_t i) {
                const double against = -dot(lines[i][2], up);
                if (!isBacked(p.kind)) return std::array<double, 2>{-s->tw / 2.0, s->tw / 2.0};
                return against > 0.0 ? std::array<double, 2>{0.0, s->tw} : std::array<double, 2>{-s->tw, 0.0};
            };
            const auto nut = [&](const Vec& on, const Vec& way) {
                if (!fasteners) return;
                washers.places.push_back(half * along(on, way)), nuts.places.push_back(half * along(plus(on, way, row.washer), way));
            };
            const Vec down = {-up[0], -up[1], -up[2]};
            for (int k = 1; k <= sag.each; ++k) {
                const double at1 = spacing * k / (sag.each + 1);
                for (std::size_t field = first; field < top; ++field) {
                    const double z = z0 + at1 + (field % 2 == 0 ? -kSagAside : kSagAside) * (back ? -1.0 : 1.0);
                    const bool last = tied && field + 1 == top;
                    const double end = faces(field + 1)[1] + (tied && field + 2 == top ? t : 0.0);      // through the bracket there
                    const Vec a = plus(middle(field, z), up, faces(field)[0]), b = plus(middle(field + 1, z), up, end);
                    addRod(rods, rod, lengthOf(plus(b, a, -1.0)) + 2.0 * past, plus(a, down, past), up, half);
                    nut(a, down), nut(b, up);
                    const Vec inside = plus(middle(field, z), up, faces(field)[1]), other = plus(middle(field + 1, z), up, faces(field + 1)[0]);
                    if (!last) {
                        nut(inside, up), nut(other, down);
                        continue;
                    }
                    // The last field's rod in a tube from the bracket to the web over it.
                    const Vec foot = plus(inside, up, t);
                    const double length = lengthOf(plus(other, foot, -1.0));
                    JointPart tube = piece("Spacer tube " + sag.check.tube + " x " + text(std::round(length)));
                    barOn(tube.part, ToolboxKind::RoundTube, sag.check.tube, {0, 0, 0}, {0, 1, 0}, {0, 0, 1}, length, "Spacer tube");
                    forWorkshop(tube, "front", "S235");
                    tube.places = {half * along(foot, up)};
                    put(model, {tube}, {Transform{}});
                    // Under one field alone the bracket's second hole has a bolt.
                    if (field == first && fasteners) spare.add(half.apply(plus(plus(middle(field, 2.0 * (z0 + at1) - z), up, faces(field)[1]), up, t)), turned(half, up), t + s->tw);
                }
                if (!tied) continue;
                const Vec stands = plus(plus(middle(top - 1, z0 + at1), up, faces(top - 1)[1]), n, -g);
                low.places.push_back(half * placedBy(up, n, cross(up, n), stands));
                const bool both = std::fabs(2.0 * at1 - spacing) < 1.0;
                const double in = kTieFirst + (k <= sag.each / 2 ? k - 1 : sag.each - k) * kTieNext;
                for (const double way : {-1.0, 1.0}) {
                    if (!both && (way < 0.0) != (at1 < spacing / 2.0)) continue;
                    const double zb = z0 + (way < 0.0 ? in : spacing - in);
                    const Vec heel = plus(plus(middle(top, zb), up, faces(top)[0]), n, -g);
                    high.places.push_back(half * placedBy(down, n, cross(down, n), heel));
                    const Vec a = plus(plus(stands, kHall, way * 55.0), up, g), b = plus(heel, down, g), run = plus(b, a, -1.0), dir = unit(run);
                    const double length = std::round((lengthOf(run) + 2.0 * ends) * 10.0) / 10.0;
                    JointPart flat = loosePlate("Tie", "S235", 0.0, length, -flatWide / 2.0, flatWide / 2.0, flatThick, {{ends, 0.0}, {length - ends, 0.0}}, tieBolt.d0);
                    flat.places = {half * placedBy(cross(n, dir), n, dir, plus(plus(a, dir, -ends), n, -flatThick))};
                    put(model, {flat}, {Transform{}});
                    if (!fasteners) continue;
                    const Vec under = turned(half, {-n[0], -n[1], -n[2]});
                    for (const Vec& each : {a, b}) bolts.add(half.apply(plus(each, n, -flatThick)), under, flatThick + t);
                    for (const double aside : {-32.0, 32.0}) bolts.add(half.apply(plus(plus(plus(heel, n, g), down, t), kHall, aside)), turned(half, down), t + s->tw);
                }
            }
        }
    }
    put(model, std::move(rods), {Transform{}});
    if (!low.places.empty()) put(model, {low, high}, {Transform{}});
    if (!fasteners) return;
    if (!nuts.places.empty()) put(model, {nuts, washers}, {Transform{}});
    bolted(model, std::move(bolts)), bolted(model, std::move(spare));
}

// From the last purlin of one slope to the other's, straight through their webs, on tapered washers.
void ridgeRods(JointModel& model, const SagLay& sag, const Purlin& p, const std::array<Vec, 3>& line, std::size_t lines, double span, double slope, const std::vector<double>& frames, bool fasteners, const std::vector<Transform>& halves) {
    const auto s = rolledDimensions(p.kind, p.size);
    if (sag.each < 1 || !s || lines < 2) return;
    const BoltSize& rod = *boltOf(sag.check.rod);
    const Fastener& row = *fastenerOf(sag.check.rod);
    const double tan = std::tan(slope), half1 = row.washerOuter / 2.0 + 2.0, thick = std::ceil(half1 * tan + 3.0), past = thick + row.washer + row.nut + 6.0;
    const Vec up = {std::cos(slope), std::sin(slope), 0}, on = plus(line[0], line[1], s->h / 2.0);
    const double face = !isBacked(p.kind) ? s->tw / 2.0 : -dot(line[2], up) > 0.0 ? 0.0 : s->tw;         // of the web's lower side
    const double x0 = on[0] - face / std::cos(slope), x1 = span - x0;
    if (x1 - x0 < 60.0) return;
    JointPart wedge = piece("Taper washer " + rod.name + " x " + text(std::round(slope * 1800.0 / kPi) / 10.0) + "\xC2\xB0");
    Sketch side = at({0, 0, -half1}, {1, 0, 0}, {0, 1, 0});
    outline(side, {{-half1, -half1 * tan}, {half1, half1 * tan}, {half1, thick}, {-half1, thick}});
    extrude(wedge.part, std::move(side), 2.0 * half1, "Taper washer");
    Sketch hole = level(100.0);
    hole.circles.push_back({{0.0, 0.0}, rod.d0 / 2.0});
    feature(wedge.part, FeatureType::Cut, std::move(hole), 200.0, "Bolt holes");
    std::vector<JointPart> rods;
    JointPart nuts = nutPart(rod, row), washers = washerPart(rod, row);
    for (const Transform& half : halves)
        for (std::size_t bay = 0; bay + 1 < frames.size(); ++bay)
            for (int k = 1; k <= sag.each; ++k) {
                // On the free side of the rods that come up from below.
                const double z = frames[bay] + (frames[bay + 1] - frames[bay]) * k / (sag.each + 1) + ((lines - 2) % 2 == 0 ? kSagAside : -kSagAside);
                addRod(rods, rod, x1 - x0 + 2.0 * past, {x0 - past, on[1], z}, {1, 0, 0}, half);
                if (!fasteners) continue;
                for (const double way : {-1.0, 1.0}) {
                    const Vec out = {way, 0, 0}, at1 = {way < 0.0 ? x0 : x1, on[1], z};
                    wedge.places.push_back(half * placedBy({0, 1, 0}, out, cross({0, 1, 0}, out), at1));
                    washers.places.push_back(half * along(plus(at1, out, thick), out)), nuts.places.push_back(half * along(plus(at1, out, thick + row.washer), out));
                }
            }
    put(model, std::move(rods), {Transform{}});
    if (fasteners) put(model, {wedge, nuts, washers}, {Transform{}});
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
    const std::string gusset = roof ? "Gusset plate R" : "Gusset plate W";
    int number = static_cast<int>(std::count_if(model.parts.begin(), model.parts.end(), [&](const JointPart& p) { return p.name.rfind(gusset, 0) == 0; }));
    for (const auto& [key, points] : corners) {
        JointPart plate = piece(gusset + std::to_string(++number) + " t" + text(t));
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
JointPart postPart(const HallBracing& b, double clear, const std::string& name, double& apart, bool upright = false) {
    const auto t = tubeSize(b.postKind, b.postSize);
    const BoltSize* bolt = boltOf("M16");
    const double tp = 10.0;
    apart = t->h + 2.0 * 1.8 * bolt->d0;       // between its two bolts, along the member
    JointPart out = piece(name);
    barOn(out.part, b.postKind, b.postSize, {0, 0, tp}, {0, 0, 1}, {1, 0, 0}, clear - 2.0 * tp, "Post");
    for (const double z : {0.0, clear - tp}) {
        Sketch plate = at({0, 0, z}, {1, 0, 0}, {0, 1, 0});
        const double x = apart / 2.0 + 1.6 * bolt->d0, y = std::max(t->b / 2.0 + 5.0, 30.0);
        if (upright) rectangle(plate, -y, -x, y, x);
        else rectangle(plate, -x, -y, x, y);
        for (const double side : {-0.5, 0.5}) plate.circles.push_back({upright ? Point2{0.0, side * apart} : Point2{side * apart, 0.0}, bolt->d0 / 2.0});
        extrude(out.part, std::move(plate), tp, "End plate");
    }
    forWorkshop(out, "right", b.grade);
    out.plateAlso = "front";          // the end plate
    return out;
}

// What the bracing has to know of the frames it stands between.
struct Braced {
    double eaves = 0.0, slope = 0.0, span = 0.0;
    std::vector<double> frames;    // along the hall
    RolledDimensions col{}, raf{};
    double cornerPlate = 0.0, ridgePlate = 0.0, haunch = 0.0;   // mm
    bool webPlate = false;
    double strut = 0.0;            // mm over the base: another strut there, where a lean-to's crosses end (0: none)
    std::vector<double> held;      // mm over the base: fly braces at the column's inside flange, for the gussets to keep clear of
};
// How far apart the braced bays' frames stand, each distance once, and the bays that are so.
std::vector<std::pair<double, std::vector<int>>> braceBays(const HallBracing& b, const Braced& f) {
    std::vector<std::pair<double, std::vector<int>>> out;
    for (const int bay : bracedBays(b)) {
        const double own = f.frames[static_cast<std::size_t>(bay) + 1] - f.frames[static_cast<std::size_t>(bay)];
        auto at1 = std::find_if(out.begin(), out.end(), [&](const auto& each) { return std::fabs(each.first - own) < 0.5; });
        if (at1 == out.end()) at1 = out.insert(out.end(), {own, {}});
        at1->second.push_back(bay);
    }
    return out;
}
// A half's bays: turned round it begins at the bay's other frame.
std::vector<Transform> placesOf(const std::vector<int>& bays, const Braced& f, const std::vector<Transform>& halves) {
    std::vector<Transform> out;
    for (const int bay : bays)
        for (const Transform& half : halves) out.push_back(Transform::translation(0, 0, f.frames[static_cast<std::size_t>(bay) + (turned(half, kHall)[2] < 0.0 ? 1 : 0)]) * half);
    return out;
}
// Where the diagonals meet the rafter (from the eaves along it) and the column (over the base).
std::vector<double> roofNodes(const HallBracing& b, const Braced& f) {
    std::vector<double> nodes;
    const double cos = std::cos(f.slope), length = (b.mono ? f.span : f.span / 2.0) / cos, first = f.col.h / 2.0 / cos + f.cornerPlate + 260.0, last = length - f.ridgePlate - 260.0 - (b.mono ? f.col.h / 2.0 / cos : 0.0);
    const int panels = b.mono ? b.panels : b.panels / 2;
    for (int i = 0; i <= panels; ++i) nodes.push_back(std::clamp(length * i / panels, first, last));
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
// The crosses of a wall one over the other; a lean-to's strut goes across between two of them.
std::vector<std::vector<double>> wallCrosses(const HallBracing& b, const Braced& f) {
    const std::vector<double> tiers = wallNodes(b, f);
    if (f.strut <= 0.0) return {tiers};
    double low = f.strut - 330.0, high = f.strut + 330.0;
    for (const double at : f.held) {
        if (std::fabs(low - at) < 390.0) low = at - 390.0;
        if (std::fabs(high - at) < 390.0) high = at + 390.0;
    }
    std::vector<double> under, over;
    for (const double y : tiers) (y < f.strut ? under : over).push_back(y);
    while (under.size() > 1 && under.back() > low - 900.0) under.pop_back();
    while (over.size() > 1 && over.front() < high + 900.0) over.erase(over.begin());
    under.push_back(low);
    if (over.empty() || high > over.front() - 200.0) return {under};
    over.insert(over.begin(), high);
    return {under, over};
}
// One bolt through a frame's web, or through the plates on both of its sides where two braced bays meet.
void throughWeb(BoltSet& ends, const HallBracing& b, const Braced& f, const Vec& head, const Vec& way, double grip, double both) {
    const std::vector<int> all = bracedBays(b);
    int frame = 0;
    for (std::size_t k = 0; k < f.frames.size(); ++k)
        if (std::fabs(f.frames[k] - head[2]) < std::fabs(f.frames[static_cast<std::size_t>(frame)] - head[2])) frame = static_cast<int>(k);
    const bool shared = std::count(all.begin(), all.end(), frame) > 0 && std::count(all.begin(), all.end(), frame - 1) > 0;
    if (!shared) ends.add(head, way, grip);
    else if (way[2] > 0.0) ends.add(head, way, both);
}

// The roof's crosses with their posts and gussets on these halves; the posts' holes in their rafter.
bool braceRoof(JointModel& model, const HallBracing& b, const BracingCheck& c, const Braced& f, Document& rafter, const Transform& rafterAt, const std::vector<Transform>& halves, bool fasteners, std::string* error) {
    const RolledDimensions& raf = f.raf;
    const double cos = std::cos(f.slope), sin = std::sin(f.slope);
    const Vec up = {-sin, cos, 0}, e = {cos, sin, 0};
    const auto post = tubeSize(b.postKind, b.postSize);
    if (!post) {
        if (error != nullptr) *error = "the column is unknown";
        return false;
    }
    // Under a diagonal's standing leg the flange, over the other one's the posts.
    const auto leg = rolledDimensions(b.roofKind, b.roofSize);
    const double low = -(raf.h / 2.0 - raf.tf - raf.r - (leg ? std::max(leg->h, leg->b) : 80.0) - 15.0), high = std::min(raf.h / 2.0 - raf.tf - raf.r - post->b / 2.0 - 12.0, raf.h / 4.0);
    const std::vector<double> nodes = roofNodes(b, f);
    const std::string tube = beamName(b.postKind, b.postSize);
    double apart = 0.0;
    postPart(b, 1000.0, tube, apart);
    const BoltSize* m16 = boltOf("M16");
    std::vector<Vec> postsAt;
    Document own(DocumentType::Part, "holes");
    Sketch holes = at({0, 0, raf.tw}, {1, 0, 0}, {0, 1, 0});
    for (std::size_t i = 1; i < nodes.size(); ++i) {
        if (b.mono && i + 1 == nodes.size()) continue;     // the high wall has a strut of its own
        const double a = nodes[i] + (!b.mono && i + 1 == nodes.size() ? -110.0 : 0.0);
        const Vec o = {a * cos - sin * high, f.eaves + a * sin + cos * high, 0};
        postsAt.push_back(o);
        for (const double side : {-0.5, 0.5}) holes.circles.push_back({{o[0] + side * apart * cos, o[1] + side * apart * sin}, m16->d0 / 2.0});
    }
    if (!postsAt.empty()) {
        feature(own, FeatureType::Cut, std::move(holes), 2.0 * raf.tw, "Post holes");
        graft(rafter, own, rafterAt.inverse(), {});
    }
    BoltSet ends("M16", "8.8");
    const std::vector<std::pair<double, std::vector<int>>> kinds = braceBays(b, f);
    for (const auto& [spacing, bays] : kinds) {
        JointPart strut = postPart(b, spacing - raf.tw, tube + " post" + (kinds.size() > 1 ? " " + text(std::round(spacing)) : ""), apart);
        const std::vector<Transform> places = placesOf(bays, f, halves);
        for (const Transform& bay : places)
            for (const Vec& o : postsAt) {
                strut.places.push_back(bay * placedBy(e, cross(kHall, e), kHall, plus(o, kHall, raf.tw / 2.0)));
                for (const double side : {-0.5, 0.5})
                    for (const double z : {0.0, 1.0}) {
                        const Vec way = {0, 0, z > 0.0 ? -1.0 : 1.0};
                        const Vec head = plus(plus(plus(o, e, side * apart), kHall, z * spacing), way, raf.tw / 2.0 + 10.0);
                        if (fasteners) throughWeb(ends, b, f, bay.apply(head), turned(bay, way), raf.tw + 10.0, raf.tw + 20.0);
                    }
            }
        if (!strut.places.empty()) put(model, {strut}, {Transform{}});
        if (!crossBraces(model, b, c.bars[0], true, {plus({0, f.eaves, 0}, up, low), e, up, raf.tw, spacing, 0.0}, nodes, fasteners, places, error)) return false;
    }
    if (fasteners) bolted(model, std::move(ends));
    return true;
}

// A row of columns: its crosses and the strut at the eaves with its holes in the columns' webs.
bool braceWall(JointModel& model, const HallBracing& b, const BracingCheck& c, const Braced& f, Document& column, const Transform& columnAt, const std::vector<Transform>& halves, bool fasteners, std::string* error) {
    const RolledDimensions& col = f.col;
    std::vector<double> struts = {f.eaves + col.h / 4.0 * std::tan(f.slope)};        // between the corner's stiffeners
    if (f.strut > 0.0) struts.push_back(f.strut);
    const double webHalf = col.tw / 2.0 + (f.webPlate ? col.tw : 0.0);
    const std::string tube = beamName(b.postKind, b.postSize);
    double apart = 0.0;
    postPart(b, 1000.0, tube, apart);
    // Between a small column's flanges its bolts stand over each other.
    const bool upright = apart / 2.0 + 1.6 * boltOf("M16")->d0 > col.h / 2.0 - col.tf - col.r - 2.0;
    const auto holeAt = [&](double stiff, double side) { return upright ? Point2{0.0, stiff + side * apart} : Point2{side * apart, stiff}; };
    Document other(DocumentType::Part, "holes");
    Sketch pair = at({0, 0, 3.0 * col.tw}, {1, 0, 0}, {0, 1, 0});
    for (const double stiff : struts)
        for (const double side : {-0.5, 0.5}) pair.circles.push_back({holeAt(stiff, side), boltOf("M16")->d0 / 2.0});
    feature(other, FeatureType::Cut, std::move(pair), 6.0 * col.tw, "Post holes");
    graft(column, other, columnAt.inverse(), {});
    BoltSet ends("M16", "8.8");
    const std::vector<std::vector<double>> crosses = wallCrosses(b, f);
    // Where the flanges leave no room for the diagonals' legs those begin outside of them.
    const auto leg = rolledDimensions(b.wallKind, b.wallSize);
    const double clear0 = leg && col.h / 2.0 - col.tf < std::max(leg->h, leg->b) + 12.0 ? col.b / 2.0 + 12.0 : 0.0;
    for (const auto& [spacing, bays] : braceBays(b, f)) {
        const double clear = spacing - 2.0 * webHalf;
        JointPart eaves = postPart(b, clear, tube + " strut " + text(std::round(clear * 10.0) / 10.0) + (upright ? " - 2" : ""), apart, upright);
        const std::vector<Transform> places = placesOf(bays, f, halves);
        for (const Transform& bay : places)
            for (const double stiff : struts) {
            eaves.places.push_back(bay * placedBy({1, 0, 0}, {0, 1, 0}, kHall, {0, stiff, webHalf}));
            for (const double side : {-0.5, 0.5})
                for (const double z : {0.0, 1.0}) {
                    const Vec way = {0, 0, z > 0.0 ? -1.0 : 1.0};
                    const Vec head = plus({holeAt(stiff, side).x, holeAt(stiff, side).y, z * spacing}, way, webHalf + 10.0);
                    if (fasteners) throughWeb(ends, b, f, bay.apply(head), turned(bay, way), webHalf + 10.0 + col.tw / 2.0, 2.0 * webHalf + 20.0);
                }
        }
        put(model, {eaves}, {Transform{}});
        for (const std::vector<double>& tiers : crosses)
            if (!crossBraces(model, b, c.bars[2], false, {{0, 0, 0}, {0, 1, 0}, {-1, 0, 0}, col.tw, spacing, clear0}, tiers, fasteners, places, error)) return false;
    }
    if (fasteners) bolted(model, std::move(ends));
    return true;
}

// The frame's dimensions for its drawing, seen along the hall.
void frameDimensions(JointView& view, const PortalFrame& f, const WholeFrame& w, double z) {
    const FrameSolids& s = w.outer;
    std::vector<Vec3d> rows;
    for (int a = 0; a <= f.aisles; ++a) rows.push_back({a * f.span, 0, z});
    view.dimensions.push_back({false, rows, 0, true});
    if (f.aisles > 1) view.dimensions.push_back({false, {rows.front(), rows.back()}, 1, true});
    view.dimensions.push_back({true, {{0, 0, z}, {0, f.eaves, z}}, 0, true});
    view.dimensions.push_back({true, {{0, 0, z}, {s.top[0], s.top[1], z}}, 1, true});
    if (w.high) {
        const Vec top = w.other.apply(w.high->top);
        view.dimensions.push_back({true, {{f.span, 0, z}, {f.span, f.rightEaves(), z}}, 0, false});
        view.dimensions.push_back({true, {{f.span, 0, z}, {top[0], top[1], z}}, 1, false});
    } else {
        view.dimensions.push_back({true, {{0, 0, z}, {s.ridge[0], s.ridge[1], z}}, 2, true});
    }
    // The members' axes, what the statics goes by.
    for (int a = 0; a <= f.aisles; ++a) view.axes.push_back({Vec3d{a * f.span, 0, z}, Vec3d{a * f.span, a == f.aisles ? f.rightEaves() : f.eaves, z}});
    if (f.mono) view.axes.push_back({Vec3d{0, f.eaves, z}, Vec3d{f.span, f.rightEaves(), z}});
    else
        for (int a = 0; a < f.aisles; ++a)
            for (const double side : {0.0, 1.0}) view.axes.push_back({Vec3d{(a + side) * f.span, f.eaves, z}, Vec3d{(a + 0.5) * f.span, s.ridgeAxis, z}});
}

std::string metresText(const PortalFrame& f) { return text(f.span / 1000.0) + " x " + text(f.eaves / 1000.0) + " m"; }

std::optional<PortalJoints> jointsFor(const PortalFrame& f, const PortalCheck& c, std::string* error) {
    if (!c.refuses.empty()) return refuse<PortalJoints>(error, "the frame has no answer: " + c.refuses);
    const PortalJoints joints = portalJoints(f, c);
    if (joints.worst() >= 99.0) return refuse<PortalJoints>(error, "none of the bolts and plates tried carries one of the frame's joints");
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
void platesOfFrame(JointModel& model, const PortalFrame& f, const WholeFrame& w) {
    const auto add = [&](const std::optional<JointPart>& p) { if (p) model.parts.push_back(*p); };
    add(plateOf(w.outer.rafter.part, "End plate", 0, "Corner's end plate", f.grade, "welded on the rafter"));
    add(plateOf(w.outer.rafter.part, "End plate", 1, w.high ? "High corner's end plate" : "Ridge's end plate", f.grade, "welded on the rafter"));
    add(plateOf(w.outer.column.part, "Base plate", 0, "Column's base plate", f.grade, "welded on the column"));
    if (!w.inner) return;
    add(plateOf(w.inner->rafter.part, "End plate", 0, "End plate at a middle column", f.grade, "welded on the rafter"));
    add(plateOf(w.inner->column.part, "Base plate", 0, "Middle column's base plate", f.grade, "welded on the column"));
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
            look.material = q.kind == OpeningKind::Window ? "insulating-glass" : "steel";
            if (q.kind != OpeningKind::Window) look.color = q.kind == OpeningKind::Gate ? 0xFF35506B : 0xFF7A8794;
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

const char* const kBarrierBlock = "Foundation under the barriers";

// The blocks and anchors alone, seen from above with the grid's distances, and one of each kind larger.
// 'strip': how wide and high the frost strip is and its outer face, across the hall (no width: none).
JointModel foundationPlan(const JointModel& hall, const FloorGround& g, const std::array<double, 3>& strip) {
    const double span = g.span, postsOff = g.postsOff;
    JointModel out;
    out.name = "Foundations " + hall.name.substr(5);
    out.large = true;
    for (const JointPart& each : hall.parts) {
        const std::string name = bareName(each.name);
        const bool anchor = name.rfind("Anchor ", 0) == 0, block = name.rfind("Foundation ", 0) == 0 || name.rfind("Frost strip ", 0) == 0;
        if (!anchor && !block) continue;
        JointPart copy = each;
        copy.plateFrom.clear();
        out.parts.push_back(std::move(copy));
    }
    const double length = g.length();
    const auto cornersOf = [&](const std::string& name, const Vec& about, double radius) {
        // The outline of the block round this place and the anchors in it.
        std::vector<Vec3d> found;
        for (const JointPart& each : out.parts) {
            const bool block = each.name == name;
            if (!block && bareName(each.name).rfind("Anchor ", 0) != 0) continue;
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
    for (const double z : g.frames) along1.push_back({std::min(0.0, g.annex), 0, z});
    across1.push_back({0, 0, length});
    for (const double x : g.posts) across1.push_back({x, 0, length + postsOff});
    for (const double x : g.inner) across1.push_back({x, 0, length});
    if (g.annex != 0.0) across1.push_back({g.annex, 0, length});
    across1.push_back({span, 0, length});
    std::sort(across1.begin(), across1.end(), [](const Vec3d& a, const Vec3d& b) { return a[0] < b[0]; });
    plan.dimensions.push_back({true, along1, 0, true});
    plan.dimensions.push_back({true, {along1.front(), along1.back()}, 1, true});
    plan.dimensions.push_back({false, across1, 0, true});
    plan.dimensions.push_back({false, {across1.front(), across1.back()}, 1, true});
    for (const Vec3d& at1 : along1) plan.axes.push_back({Vec3d{std::min(0.0, g.annex) - 900.0, 0, at1[2]}, Vec3d{std::max(span, g.annex) + 900.0, 0, at1[2]}});
    std::vector<double> columns = g.inner;
    columns.push_back(0.0), columns.push_back(span);
    if (g.annex != 0.0) columns.push_back(g.annex);
    for (const double x : columns) plan.axes.push_back({Vec3d{x, 0, -900}, Vec3d{x, 0, length + 900.0}});
    for (const Vec3d& at1 : across1)
        if (std::find(g.posts.begin(), g.posts.end(), at1[0]) != g.posts.end())
            for (const double z : {-postsOff, length + postsOff}) plan.axes.push_back({Vec3d{at1[0], 0, z - 900.0}, Vec3d{at1[0], 0, z + 900.0}}), plan.axes.push_back({Vec3d{at1[0] - 900.0, 0, z}, Vec3d{at1[0] + 900.0, 0, z}});
    if (strip[0] > 0.0) plan.callouts.push_back({{span - strip[2] - strip[0], 0, g.frames[1] * 0.5}, text(strip[0]) + " \xC3\x97 " + text(strip[1]), {-14.0, 10.0}});
    out.views = {plan};
    char letter = 'A';
    const auto detail = [&](const std::string& name, const Vec& about) {
        const std::vector<Vec3d> all = cornersOf(name, about, name == kBarrierBlock ? 10.0 : 1200.0);
        if (all.size() < (name == kBarrierBlock ? 4u : 6u)) return;      // a bollard's has no anchors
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
        if (x.size() > 2) view.dimensions.push_back({false, {x.front(), x.back()}, 1, true});
        view.dimensions.push_back({true, z, 0, false});
        if (z.size() > 2) view.dimensions.push_back({true, {z.front(), z.back()}, 1, false});
        // The strip against the column's axis, over the block.
        if (strip[0] > 0.0 && name == "Foundation under the columns") {
            const double at1 = z.front()[2];
            view.axes.push_back({Vec3d{0, 0, at1 - 80.0}, Vec3d{0, 0, z.back()[2] + 80.0}});
            view.dimensions.push_back({false, {{strip[2], 0, at1}, {strip[2] + strip[0], 0, at1}, {0, 0, at1}}, 0, false, true});
        }
        out.views.push_back(std::move(view));
    };
    detail("Foundation under the columns", {0, 0, g.frames[1]});
    if (!g.inner.empty()) detail("Foundation between two aisles", {g.inner.front(), 0, g.frames[1]});
    if (!g.mezzanineAlong.empty()) {
        // Its own axes, measured from the hall's by the back gable.
        std::vector<Vec3d> x = {{g.mezzanineAcross[0] < span / 2.0 ? 0.0 : span, 0, 0}}, z = {{span, 0, 0}};
        for (const double each : g.mezzanineAcross) x.push_back({each, 0, 0}), plan.axes.push_back({Vec3d{each, 0, g.mezzanineAlong.front() - 900.0}, Vec3d{each, 0, g.mezzanineAlong.back() + 900.0}});
        for (const double each : g.mezzanineAlong) z.push_back({span, 0, each}), plan.axes.push_back({Vec3d{g.mezzanineAcross[0] - 900.0, 0, each}, Vec3d{g.mezzanineAcross[1] + 900.0, 0, each}});
        std::sort(x.begin(), x.end(), [](const Vec3d& a, const Vec3d& b) { return a[0] < b[0]; });
        plan.dimensions.push_back({false, x, 0, false});
        plan.dimensions.push_back({true, z, 0, false});
        out.views.front() = plan;
        detail("Mezzanine - Foundation under the columns", {g.mezzanineAcross[0], 0, g.mezzanineAlong[0]});
    }
    if (g.annex != 0.0) detail("Lean-to - Foundation under the columns", {g.annex, 0, g.frames[1]});
    if (!g.posts.empty()) detail("Foundation under the gable posts", {g.posts.front(), 0, length + postsOff});
    // The bollards from the hall's corner axes, all across and all along: beyond the grid's own distances.
    for (const JointPart& each : hall.parts) {
        if (each.name != kBarrierBlock || each.places.empty()) continue;
        std::vector<Vec3d> x = {{0, 0, length}, {span, 0, length}}, z = {{0, 0, 0}, {0, 0, length}};
        for (const Transform& place : each.places) {
            const Vec3d at1 = place.apply({0, 0, 0});
            x.push_back({at1[0], 0, at1[2]}), z.push_back({at1[0], 0, at1[2]});
            plan.axes.push_back({Vec3d{at1[0] - 600.0, 0, at1[2]}, Vec3d{at1[0] + 600.0, 0, at1[2]}}), plan.axes.push_back({Vec3d{at1[0], 0, at1[2] - 600.0}, Vec3d{at1[0], 0, at1[2] + 600.0}});
        }
        const auto thinned = [](std::vector<Vec3d>& p, std::size_t axis) {
            // Of two in one line the one nearer to where it is measured: whole tens apart, or alike.
            std::sort(p.begin(), p.end(), [axis](const Vec3d& a, const Vec3d& b) { return std::lround(a[axis]) != std::lround(b[axis]) ? a[axis] < b[axis] : axis == 0 ? a[2] > b[2] : a[0] < b[0]; });
            p.erase(std::unique(p.begin(), p.end(), [axis](const Vec3d& a, const Vec3d& b) { return std::fabs(a[axis] - b[axis]) < 1.0; }), p.end());
        };
        thinned(x, 0), thinned(z, 2);
        plan.dimensions.push_back({false, x, 2, true});
        plan.dimensions.push_back({true, z, 2, true});
        out.views.front() = plan;
        const Vec3d first = each.places.front().apply({0, 0, 0});
        detail(kBarrierBlock, {first[0], 0, first[2]});
    }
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
                            if (bareName(each.name).rfind("Corner flashing", 0) == 0) corners.push_back(at1);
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

// How far the hall's wall reaches out from its columns.
double siteBeyond(const SteelHall& h) {
    const auto d = rolledDimensions(h.rail.kind, h.rail.size);
    const auto t = tubeSize(h.rail.kind, h.rail.size);
    return (d ? d->h : t ? t->h : 100.0) + h.cladding.deep(false);
}
void paintSteel(JointPart& p, std::uint32_t colour) {
    Appearance look;
    look.material = "steel", look.color = colour;
    p.part.setAppearance(look);
}
JointPart skinPart(const HallCladding& clad, const char* where, double wideOne, double long1) {
    const bool onRoof = std::string(where) == "Roof";
    const std::string size = text(std::round(long1));
    return clad.kind == 0 ? sheetPart(std::string(where) + " sheet 45-0.75 x " + size, wideOne, long1)
                          : panelPart(std::string(where) + " panel " + clad.core() + " " + text(onRoof ? clad.roof : clad.wall) + " x " + size, wideOne, long1, onRoof ? clad.roof : clad.wall, onRoof, "Sandwich panel");
}
// An angle of thin sheet from its corner along a and b.
void addStrip(std::vector<JointPart>& strips, const std::string& what, double leg, const Vec& corner, Vec a, Vec b1, const Vec& along2, double long1, const Transform& put1 = {}) {
    if (dot(cross(a, b1), along2) < 0.0) std::swap(a, b1);
    const std::string name = what + " " + text(std::round(long1));
    auto known = std::find_if(strips.begin(), strips.end(), [&](const JointPart& p) { return p.name == name; });
    if (known == strips.end()) {
        JointPart made = piece(name);
        Sketch bent = at({0, 0, 0}, {1, 0, 0}, {0, 1, 0});
        outline(bent, {{0, 0}, {leg, 0}, {leg, 0.75}, {0.75, 0.75}, {0.75, leg}, {0, leg}});
        extrude(made.part, std::move(bent), long1, "Trapezoidal sheet");
        paintSteel(made, 0xFF5F6B76);
        strips.push_back(std::move(made));
        known = std::prev(strips.end());
    }
    known->places.push_back(put1 * placedBy(a, b1, along2, corner));
}
// Round an opening.
void trimsOf(std::vector<JointPart>& strips, const OpeningPlace& o, double railHigh, double deep) {
    const double z0 = (o.opening.span - o.opening.width) / 2.0, z1 = z0 + o.opening.width, x = -(o.plane + railHigh + deep + 1.2), low = std::max(o.opening.low, 60.0);
    const Vec in = {1, 0, 0};
    addStrip(strips, "Trim of an opening", 60.0, {x - 0.75, low, z0 + 0.8}, in, {0, 0, -1}, {0, 1, 0}, o.opening.high - low, o.at);
    addStrip(strips, "Trim of an opening", 60.0, {x - 0.75, low, z1 - 0.8}, in, {0, 0, 1}, {0, 1, 0}, o.opening.high - low, o.at);
    addStrip(strips, "Trim of an opening", 60.0, {x - 0.75, o.opening.high - 0.8, z0 + 1.0}, in, {0, 1, 0}, kHall, o.opening.width - 2.0, o.at);
    if (o.opening.low > 0.0) addStrip(strips, "Trim of an opening", 60.0, {x - 0.75, o.opening.low + 0.8, z0 + 1.0}, in, {0, -1, 0}, kHall, o.opening.width - 2.0, o.at);
}
// The bar of a rail's row in a cell with an opening: whole, or its two pieces beside it.
std::vector<PurlinEnds> railPieces(const HallOpening& o, int row, PurlinEnds e) {
    if (std::find(o.cut.begin(), o.cut.end(), row) != o.cut.end()) {
        e.open = o.width;
        PurlinEnds other = e;
        e.part = 1, e.over[1] = 0.0, e.fly[1] = false;
        other.part = 2, other.over[0] = 0.0, other.fly[0] = false;
        return {e, other};
    }
    e.down = row == o.over, e.up = row == o.under;
    if (e.down || e.up) e.open = o.width;
    return {e};
}
// At a gable a plate over the column's two flange tips behind each rail, its cleat on it.
void gableBrackets(Document& column, const Transform& into, double g, const RolledDimensions& own1, const std::vector<double>& rows, const GableEnd& end, const Purlin& rail) {
    const auto d = rolledDimensions(rail.kind, rail.size);
    const auto t = tubeSize(rail.kind, rail.size);
    const double half = std::max((d ? d->b : t ? t->b : 60.0) / 2.0 + 25.0, 60.0), thick = end.plane - own1.b / 2.0;
    Document own(DocumentType::Part, "corner");
    for (const double y : rows) {
        Sketch plate = at({0, 0, g > 0.0 ? own1.b / 2.0 : -end.plane}, {1, 0, 0}, {0, 1, 0});
        rectangle(plate, -own1.h / 2.0, y - half, own1.h / 2.0, y + half);
        extrude(own, std::move(plate), thick, "Corner bracket");
        addCleat(own, gableTurn(g), rail, {-end.plane, y, 0}, {-1, 0, 0}, cleatWay(rail, {0, -1, 0}), "Rail cleat");
    }
    graft(column, own, into, {});
}

// --- A lean-to or a canopy along a side wall --------------------------------------------------------------------

// What of it is the hall's: the holes in the columns of that side, the strut between them, the holes its
// rafters need in the wall.
struct AnnexSolids {
    JointPart rafter, column;                    // in their own coordinates
    Transform rafterAt, columnAt;
    std::vector<JointPart> bolts, base;          // of one frame, in the lean-to's coordinates
    std::vector<std::array<Vec, 3>> purlins, rails;
    Document holes{DocumentType::Part, "holes"}; // of the hall's column, in the hall's wall's coordinates
    double strut = 0.0;                          // mm over the base, between the hall's braced columns
    double low = 0.0, high = 0.0, wide = 0.0;    // of a rafter where it comes through the wall
    double head = 0.0;                           // mm, how far the columns' caps reach out from their axis
    double top = 0.0;                            // of its columns
    PortalFrame as;                              // as a frame of one slope, for what is hung on it
};

// Its coordinates: X from the axis of its own columns up to the hall's at 'width', Y up, Z along the hall.
std::optional<AnnexSolids> annexSolids(const SteelHall& h, const HallCheck& c, std::string* error) {
    const SteelAnnex& a = c.annexAs;
    const AnnexCheck& k = *c.annex;
    const auto raf = rolledDimensions(a.rafterKind, a.rafterSize), col = rolledDimensions(a.columnKind, a.columnSize), hall = rolledDimensions(h.frame.columnKind, h.frame.columnSize);
    AnnexSolids out;
    out.as = h.frame, out.as.side = {}, out.as.mono = true, out.as.aisles = 1;
    out.as.span = a.width, out.as.eaves = a.own(), out.as.slope = a.slope, out.as.haunchDepth = out.as.ridgeDepth = 0.0;
    out.as.columnKind = a.columnKind, out.as.columnSize = a.columnSize, out.as.rafterKind = a.rafterKind, out.as.rafterSize = a.rafterSize;
    const double slope = a.slope * kPi / 180.0, cos = std::cos(slope), sin = std::sin(slope), tan = std::tan(slope);
    const Vec e = {cos, sin, 0}, up = {-sin, cos, 0};
    const BoltSize* head = boltOf(k.headBolt);
    const double cap = 15.0, outBy = col->h / 2.0 / cos + (head->d0 < 16.0 ? 32.0 : 38.0), half = outBy + 1.6 * head->d0;
    out.head = half * cos + cap * sin;
    // --- The rafter: its plate on the hall's column, its other end past the cap's ---
    const double xp = a.width - hall->h / 2.0 - k.joint.tp, yp = a.own() + xp * tan;
    const auto joint = endPlateModel(k.joint, (xp + half) / cos, error);
    if (!joint) return std::nullopt;
    const Transform stands = placedBy(kHall, {0, 1, 0}, {-1, 0, 0}, {xp, yp, 0});
    for (const JointPart& each : joint->parts) {
        if (each.name.find(" with end plate") != std::string::npos) out.rafter = each;
        else if (each.name.find(" column") != std::string::npos) {
            std::vector<std::string> but;
            for (const Feature& f : each.part.features())
                if (f.name != "Bolt holes") but.push_back(f.name);
            graft(out.holes, each.part, Transform::translation(-a.width, 0, 0) * stands, but);
        } else {
            JointPart copy = each;
            for (Transform& p : copy.places) p = stands * p;
            out.bolts.push_back(std::move(copy));
        }
    }
    out.rafterAt = placedBy({0, 0, -1}, up, e, {0, a.own(), 0});
    const std::string rafterName = beamName(a.rafterKind, a.rafterSize) + " rafter", columnName = beamName(a.columnKind, a.columnSize) + " column";
    {
        JointPart moved = piece(rafterName);
        graft(moved.part, out.rafter.part, out.rafterAt.inverse() * stands, {});
        out.rafter = std::move(moved);
    }
    // --- The purlins' cleats and the bolts on the column's head ---
    const Vec down = cleatWay(h.purlin, {-cos, -sin, 0});
    for (int i = 0; i < k.purlins; ++i) {
        const Vec on = plus(plus({0, a.own(), 0}, e, i * k.pitch), up, raf->h / 2.0);
        out.purlins.push_back({on, up, down});
        addCleat(out.rafter.part, out.rafterAt.inverse(), h.purlin, on, up, down, "Purlin cleat");
    }
    const double gauge = std::max(std::ceil((raf->tw + 2.0 * raf->r + fastenerOf(k.headBolt)->washerOuter + 4.0) / 5.0) * 5.0, 2.4 * head->d0);
    const Vec under = {0, a.own() - raf->h / 2.0 / cos, 0};       // on the rafter's underside over the column's axis
    BoltSet bolts(k.headBolt, "8.8");
    Document own(DocumentType::Part, "holes");
    Sketch through = at(plus(under, up, raf->tf + 2.0), kHall, e);
    Sketch plate = at(plus(under, up, -cap), kHall, e);
    const double capWide = std::max({col->b, gauge + 3.0 * head->d0, raf->b});
    rectangle(plate, -capWide / 2.0, -half, capWide / 2.0, half);
    for (const double x : {-gauge / 2.0, gauge / 2.0})
        for (const double y : {-outBy, outBy}) {
            through.circles.push_back({{x, y}, head->d0 / 2.0}), plate.circles.push_back({{x, y}, head->d0 / 2.0});
            bolts.add(plus(plus(plus(under, up, -cap), kHall, x), e, y), {-up[0], -up[1], -up[2]}, cap + raf->tf);
        }
    feature(own, FeatureType::Cut, std::move(through), raf->tf + 4.0, "Bolt holes");
    graft(out.rafter.part, own, out.rafterAt.inverse(), {});
    if (h.fasteners) {
        JointModel held;
        bolts.moveTo(held);
        for (JointPart& each : held.parts) out.bolts.push_back(std::move(each));
    }
    // --- Its column under the cap, on its base ---
    ColumnBase base = k.base;
    if (k.footing) base.cx = k.block.base.cx, base.cy = k.block.base.cy, base.foundation = k.block.base.foundation;
    const auto foot = columnBaseModel(base, 0.0, error);
    if (!foot) return std::nullopt;
    out.columnAt = placedBy({0, 0, -1}, {-1, 0, 0}, {0, 1, 0}, {0, 0, 0});
    const Transform into = out.columnAt.inverse();
    out.column = piece(columnName);
    graft(out.column.part, foot->parts.front().part, into * placedBy({0, 0, 1}, {1, 0, 0}, {0, 1, 0}, {0, base.tp, 0}), {"Column"});
    {
        Document bar(DocumentType::Part, "column");
        const double tall = under[1] + col->h / 2.0 * tan + 5.0;
        barOn(bar, a.columnKind, a.columnSize, {0, base.tp, 0}, {0, 1, 0}, {1, 0, 0}, tall - base.tp, "Column");
        trim(bar, plus(under, up, -cap), up, 2.0 * col->h + 200.0, "Slanted end");
        extrude(bar, std::move(plate), cap, "Cap plate");
        graft(out.column.part, bar, into, {});
    }
    out.top = under[1] - cap / cos - col->h / 2.0 * tan;
    const Transform stood = placedBy({0, 0, 1}, {0, 1, 0}, {-1, 0, 0}, {0, base.tp, 0});
    for (std::size_t i = 1; i < foot->parts.size(); ++i) {
        JointPart each = foot->parts[i];
        if (each.name == "Foundation") each.name = "Foundation under the columns", each.part.setName(each.name);
        for (Transform& p : each.places) p = stood * p;
        out.base.push_back(std::move(each));
    }
    // --- The rails of its wall ---
    for (const double y : c.annexRails) {
        out.rails.push_back({Vec{-col->h / 2.0, y, 0}, Vec{-1, 0, 0}, cleatWay(h.rail, {0, -1, 0})});
        addCleat(out.column.part, into, h.rail, out.rails.back()[0], out.rails.back()[1], out.rails.back()[2], "Rail cleat");
    }
    for (JointPart* each : {&out.rafter, &out.column}) forWorkshop(*each, "right", a.grade), each->corners = true, each->plateAlso = "bottom";
    // --- What the hall has of it ---
    out.strut = a.height - hall->h / 2.0 * tan;
    const double past = hall->h / 2.0 + siteBeyond(h);
    out.low = a.height - past * tan - raf->h / 2.0 / cos - 12.0, out.high = a.height - hall->h / 2.0 * tan + raf->h / 2.0 / cos + 12.0, out.wide = raf->b + 20.0;
    return out;
}

const char* const kAnnexOf = "Lean-to - ";

// All of it in its own coordinates: the steel, the sheets, the floor with its strip.
struct AnnexParts {
    JointModel steel, clad, floor;
    std::vector<StripPiece> strips;
    std::vector<OpeningPlace> placed;
};
std::optional<AnnexParts> annexParts(const SteelHall& h, const HallCheck& c, AnnexSolids& s, const std::vector<double>& frameAt, const JointModel& hall, const Transform& toHall, std::string* error) {
    const SteelAnnex& a = c.annexAs;
    const AnnexCheck& k = *c.annex;
    const auto raf = rolledDimensions(a.rafterKind, a.rafterSize), col = rolledDimensions(a.columnKind, a.columnSize), main = rolledDimensions(h.frame.columnKind, h.frame.columnSize);
    const auto highOf = [](const Purlin& p) {
        const auto d = rolledDimensions(p.kind, p.size);
        const auto t = tubeSize(p.kind, p.size);
        return d ? d->h : t ? t->h : 100.0;
    };
    const double slope = a.slope * kPi / 180.0, cos = std::cos(slope), sin = std::sin(slope), tan = std::tan(slope), length = frameAt.back();
    const double purlinHigh = highOf(h.purlin), railHigh = highOf(h.rail), beyond = siteBeyond(h);
    const Vec e = {cos, sin, 0}, up = {-sin, cos, 0};
    const GableEnd end = a.closed ? gableEnd(k.stud, *col, *raf) : GableEnd{};
    if (a.closed && !end.fits) return refuse<AnnexParts>(error, "the gable's post does not fit under the rafter there: a deeper one");
    const double verge = a.closed ? end.plane + railHigh : 150.0;
    AnnexParts out;
    // --- The crosses with their struts, their holes in the members beside them ---
    HallBracing b = h.bracing;
    b.mono = true, b.panels = k.panels, b.tiers = 1, b.span = a.width, b.turned = a.where == 2;
    const std::vector<int> bays = bracedBays(b);
    BracingCheck bars;
    bars.bars = {k.roofBar, k.roofBar, k.wallBar};
    JointPart rafterBraced = s.rafter, columnBraced = s.column;
    Braced roof{a.own(), slope, a.width, frameAt, *col, *raf, 0.0, k.joint.tp + (main->h - col->h) / 2.0 / cos + beyond / cos, 0.0, false, 0.0, {}};      // its last crosses end outside of the hall's wall
    if (!braceRoof(out.steel, b, bars, roof, rafterBraced.part, s.rafterAt, {Transform{}}, h.fasteners, error)) return std::nullopt;
    Braced wall = roof;
    wall.eaves = s.top - 130.0, wall.slope = 0.0, wall.raf.h = 0.0, wall.haunch = 80.0;
    if (!braceWall(out.steel, b, bars, wall, columnBraced.part, s.columnAt, {Transform{}}, h.fasteners, error)) return std::nullopt;
    // --- Its frames ---
    std::vector<double> rows = c.annexRails;       // of the end walls: as many as fit under the rafter's lower end
    const auto isBraced = [&](int bay) { return std::find(bays.begin(), bays.end(), bay) != bays.end(); };
    std::map<std::string, JointPart> rafters, columns;
    // Fly braces to a deep rafter's lower flange, on each side of it that has a bay; none by the crosses' gussets.
    const FlyShape fly = flyShape(h.fly, *raf, h.purlin);
    const std::vector<double> nodes = roofNodes(b, roof);
    BoltSet flyBolts(h.fly.bolt, h.fly.boltClass);
    JointPart flyOne = flyPart(h.fly, fly, beamName(h.fly.kind, h.fly.size) + " fly brace");
    const auto flies = [&](int line, int bay) {
        if (!fly.on || bay < 0 || bay + 2 > static_cast<int>(frameAt.size()) || std::find(k.flyAt.begin(), k.flyAt.end(), line) == k.flyAt.end()) return false;
        return !isBraced(bay) || std::none_of(nodes.begin(), nodes.end(), [&](double n) { return std::fabs(n - line * k.pitch) < 480.0; });
    };
    for (int i = 0; i < static_cast<int>(frameAt.size()); ++i) {
        const bool with = isBraced(i - 1) || isBraced(i);
        const double g = !a.closed ? 0.0 : i == 0 ? -1.0 : i + 1 == static_cast<int>(frameAt.size()) ? 1.0 : 0.0;
        const std::string key = std::string(with ? "b" : "a") + std::to_string(static_cast<int>(g));
        const Transform z = Transform::translation(0, 0, frameAt[static_cast<std::size_t>(i)]);
        std::string own = key;
        for (const int line : k.flyAt)
            for (const int side : {-1, 0}) own += flies(line, i + side) ? "1" : "0";
        auto [rafter, fresh] = rafters.try_emplace(own, with ? rafterBraced : s.rafter);
        for (const int line : k.flyAt)
            for (const int side : {-1, 0}) {
                if (!flies(line, i + side)) continue;
                const auto& [on, n, d] = s.purlins[static_cast<std::size_t>(line)];
                const double way = side < 0 ? -1.0 : 1.0;
                if (fresh) flyPlate(rafter->second.part, s.rafterAt.inverse(), fly, on, n, d, fly.onMember, fly.low, 0.0, way);
                flyOne.places.push_back(flyPlace(fly, on, n, d, way, h.fasteners ? &flyBolts : nullptr, z));
            }
        auto [column, fresh1] = columns.try_emplace(key, with ? columnBraced : s.column);
        if (fresh && g != 0.0) {
            for (const double x : k.studsAt) {
                GablePost p = k.stud;
                p.from = x, p.length = rafterUnderside(s.as, x);
                gableHead(rafter->second.part, s.rafterAt.inverse(), s.as, *raf, p, end, g);
            }
        }
        if (fresh1 && g != 0.0) gableBrackets(column->second.part, s.columnAt.inverse(), g, *col, rows, end, h.rail);
        rafter->second.places.push_back(z * s.rafterAt), column->second.places.push_back(z * s.columnAt);
    }
    for (auto* kinds : {&columns, &rafters}) {
        int number = 0;
        for (auto& [key, part] : *kinds) {
            if (kinds->size() > 1) part.name += " " + std::to_string(++number);
            part.part.setName(part.name);
            out.steel.parts.push_back(part);
        }
    }
    std::vector<Transform> frames;
    for (const double z : frameAt) frames.push_back(Transform::translation(0, 0, z));
    put(out.steel, s.bolts, frames), put(out.steel, s.base, frames);
    if (const auto plate = plateOf(s.rafter.part, "End plate", 0, "Rafter's end plate", a.grade, "welded on the rafter")) out.steel.parts.push_back(*plate);
    if (const auto plate = plateOf(s.column.part, "Cap plate", 0, "Column's cap plate", a.grade, "welded on the column")) out.steel.parts.push_back(*plate);
    if (const auto plate = plateOf(s.column.part, "Base plate", 0, "Column's base plate", a.grade, "welded on the column")) out.steel.parts.push_back(*plate);
    // --- Purlins, rails, the studs of the end walls ---
    const auto over = [&](int bay) {
        PurlinEnds one;
        if (bay == 0) one.over[0] = verge;
        if (bay + 2 == static_cast<int>(frameAt.size())) one.over[1] = verge;
        return one;
    };
    if (!flyOne.places.empty()) {
        put(out.steel, {flyOne}, {Transform{}});
        if (h.fasteners) bolted(out.steel, std::move(flyBolts));
    }
    PurlinKinds roofBars, wallBars;
    const SagLay roofSag = sagLay(c.sagAnnex, k.sagRods, h.purlin, slope);
    SagLay wallSag = sagLay(c.sagWall, h.rail.sagRods, h.rail, 0.0);
    placePurlins(out.steel, roofBars, h.purlin, s.purlins, frameAt, h.fasteners, {Transform{}}, [&](std::size_t line, int bay, bool) {
        PurlinEnds one = over(bay);
        if (flies(static_cast<int>(line), bay)) one.fly = {true, true};
        return std::vector<PurlinEnds>{one};
    }, {}, roofSag);
    placeSag(out.steel, roofSag, h.purlin, s.purlins, frameAt, h.fasteners, {Transform{}});
    roofBars.finish(out.steel, h.purlin, beamName(h.purlin.kind, h.purlin.size) + " purlin", "Purlin", fly, {}, h.fasteners, roofSag);
    const JambShape jamb = jambShape(h.openings, h.rail);
    if (c.annexGate) {
        OpeningPlace one;
        one.opening = *c.annexGate;
        if (a.where == 2) one.opening.cell = static_cast<int>(frameAt.size()) - 2 - one.opening.cell;
        one.at = Transform::translation(0, 0, frameAt[static_cast<std::size_t>(one.opening.cell)]);
        one.plane = col->h / 2.0;
        for (const int row : one.opening.cut) one.rows.push_back(c.annexRails[static_cast<std::size_t>(row)]);
        out.placed.push_back(std::move(one));
        if (!jamb.on) return refuse<AnnexParts>(error, "the channels round the openings do not fit the rails: one of about their height");
    }
    if (a.closed) {
        wallSag.free = [&](std::size_t field, int bay) {
            return out.placed.empty() || out.placed.front().opening.cell != bay || out.placed.front().opening.high < c.annexRails[field] - 60.0;
        };
        placePurlins(out.steel, wallBars, h.rail, s.rails, frameAt, h.fasteners, {Transform{}}, [&](std::size_t line, int bay, bool) {
            const PurlinEnds whole = over(bay);
            return out.placed.empty() || out.placed.front().opening.cell != bay ? std::vector<PurlinEnds>{whole} : railPieces(out.placed.front().opening, static_cast<int>(line), whole);
        }, jamb, wallSag);
        placeSag(out.steel, wallSag, h.rail, s.rails, frameAt, h.fasteners, {Transform{}});
        wallBars.finish(out.steel, h.rail, beamName(h.rail.kind, h.rail.size) + " rail", "Rail", {}, jamb, h.fasteners, wallSag);
        wallSag.free = {};
        // On the floor with a plate and two anchors, as the jambs; their heads on the rafter's fins.
        const auto d = rolledDimensions(k.stud.kind, k.stud.size);
        const BoltSize* bolt = boltOf(k.stud.bolt);
        BoltSet heads(k.stud.bolt, k.stud.boltClass);
        std::vector<double> at1 = {0.0};
        for (std::size_t i = 0; i < k.studsAt.size(); ++i) {
            GablePost p = k.stud;
            p.from = k.studsAt[i], p.length = rafterUnderside(s.as, p.from);
            at1.push_back(p.from);
            Document foot(DocumentType::Part, "foot");
            Sketch plate = at({0, 0, -10}, {1, 0, 0}, {0, 1, 0});
            const double wide = d->b / 2.0 + 45.0;
            rectangle(plate, -wide, -d->h / 2.0, wide, d->h / 2.0);
            for (const double way : {-1.0, 1.0}) plate.circles.push_back({{way * (wide - 22.0), 0.0}, 7.0});
            extrude(foot, std::move(plate), 10.0, "Base plate");
            JointPart stud = gablePostPart(p, end, foot, h.rail, rows, beamName(p.kind, p.size) + " stud" + (k.studsAt.size() > 1 ? " " + std::to_string(i + 1) : ""));
            for (const double g : {-1.0, 1.0}) {
                const Transform z = Transform::translation(0, 0, g < 0.0 ? 0.0 : length);
                const Vec outside = {0, 0, g}, side = {-g, 0, 0};
                stud.places.push_back(z * placedBy(side, outside, {0, 1, 0}, {p.from, 0, g * end.middle}));
                if (!h.fasteners) continue;
                for (const double way : {-0.5, 0.5}) {
                    const Vec head = {p.from + side[0] * (d->tw / 2.0 + p.fin), p.length - p.lever, g * (end.middle + end.head) + way * (p.finWidth - 3.0 * bolt->d0)};
                    heads.add(z.apply(head), side, p.fin + d->tw);
                }
            }
            put(out.steel, {stud}, {Transform{}});
        }
        if (h.fasteners) bolted(out.steel, std::move(heads));
        PurlinKinds ends;
        const Transform front1 = Transform::translation(a.width, 0, 0) * gableTurn(-1.0), rear1 = Transform::translation(a.width, 0, length) * Transform::rotation(0, 1, 0, kPi) * front1;
        for (std::size_t cell = 0; cell + 1 < at1.size(); ++cell) {
            Purlin rail = h.rail;
            rail.span = at1[cell + 1] - at1[cell];
            std::vector<std::array<Vec, 3>> on;
            for (const double y : rows) on.push_back({Vec{-end.plane, y, 0}, Vec{-1, 0, 0}, cleatWay(h.rail, {0, -1, 0})});
            // Short ones hold themselves.
            const SagLay own = rail.span < h.rail.span / (h.rail.sagRods + 1) + 300.0 ? SagLay{} : wallSag;
            for (const bool back : {false, true}) {
                const std::vector<Transform> stands = {back ? rear1 * Transform::translation(0, 0, at1[cell]) : front1 * Transform::translation(0, 0, a.width - at1[cell + 1])};
                placePurlins(out.steel, ends, rail, on, {0.0, rail.span}, h.fasteners, stands, {}, {}, own);
                placeSag(out.steel, own, rail, on, {0.0, rail.span}, h.fasteners, stands);
            }
        }
        ends.finish(out.steel, h.rail, beamName(h.rail.kind, h.rail.size) + " end rail", "Rail", {}, {}, h.fasteners, wallSag);
        frameOpenings(out.steel, h.openings, h.rail, jamb, out.placed, h.fasteners);
    }
    // --- The sheets ---
    if (h.sheets) {
        const HallCladding& clad = h.cladding;
        const double deep = a.closed ? clad.deep(false) : 0.0, roofDeep = clad.deep(true), side = col->h / 2.0 + (a.closed ? railHigh : 100.0);
        const double wide = length + 2.0 * verge + 2.0 * deep, from = -verge - deep, lift = raf->h / 2.0 + purlinHigh;
        const int sheets = std::max(1, static_cast<int>(std::ceil(wide / 1000.0 - 1e-6)));
        const double cover = wide / sheets, eave = (side + deep + 60.0) / cos;
        const double wallX = a.width - main->h / 2.0 - beyond;                     // the hall's wall outside
        // Its upper end stays off the wall.
        const double slopeLong = (wallX - 8.0 + sin * lift) / cos + eave;
        JointPart roofSheet = skinPart(clad, "Roof", cover, slopeLong);
        paintSteel(roofSheet, 0xFF8C9AA6);
        const bool rises = dot(cross(kHall, up), e) > 0.0;
        for (int i = 0; i < sheets; ++i) {
            const Vec foot = plus(plus(plus({0, a.own(), 0}, up, lift + 0.1), e, -eave), kHall, from + i * cover);
            roofSheet.places.push_back(placedBy(kHall, up, cross(kHall, up), rises ? foot : plus(foot, e, slopeLong)));
        }
        put(out.clad, {roofSheet}, {Transform{}});
        std::vector<JointPart> strips;
        const double outX = side + deep + 1.0, outZ = verge + deep + 1.0;
        const auto topAt = [&](double x) { return a.own() + x * tan + lift / cos - 12.0; };
        // Up the hall's wall and out over the roof's ribs.
        {
            const double leg = 150.0, x = wallX - 2.6;
            addStrip(strips, "Wall flashing", leg, {x, topAt(x) + 12.0 + (roofDeep + 3.0) / cos, from + 2.0}, {0, 1, 0}, {-1, 0, 0}, kHall, wide - 4.0);
        }
        for (const bool back : {false, true}) {
            // Over the roof's edge at its ends.
            const double sz = back ? 1.0 : -1.0;
            const Vec foot = {0, a.own(), (back ? length : 0.0) + sz * (outZ + 1.6)};
            addStrip(strips, "Verge flashing", std::max(150.0, roofDeep + 60.0), plus(plus(foot, up, lift + roofDeep + 2.0), e, -eave), {-up[0], -up[1], 0}, {0, 0, -sz}, e, slopeLong - 160.0 / cos - 10.0);
            if (a.closed) addStrip(strips, "Corner flashing", std::max(150.0, deep + 60.0), {-(outX + 0.75), 60.0, (back ? length : 0.0) + sz * (outZ + 0.75)}, {1, 0, 0}, {0, 0, -sz}, {0, 1, 0}, topAt(-side - deep) - 60.0);
        }
        if (a.closed) {
            // The long wall, its gate cut out of it.
            const double tall = topAt(-side - deep) - 60.0;
            JointPart whole = skinPart(clad, "Wall", cover, tall);
            paintSteel(whole, 0xFFD9DEE2);
            std::map<std::string, JointPart> cut;
            const Vec outside = {-1, 0, 0}, high = cross(kHall, outside);
            for (int i = 0; i < sheets; ++i) {
                const double z = from + i * cover;
                const Transform stood = placedBy(kHall, outside, high, {-side - 0.1, high[1] > 0.0 ? 60.0 : 60.0 + tall, z});
                std::vector<std::array<double, 4>> holes;
                std::string key;
                for (const OpeningPlace& o : out.placed) {
                    const double middle = o.at.apply({0, 0, o.opening.span / 2.0})[2], a0 = middle - o.opening.width / 2.0 - z, a1 = middle + o.opening.width / 2.0 - z;
                    if (a1 <= 0.5 || a0 >= cover - 0.5) continue;
                    const double b0 = high[1] > 0.0 ? -65.0 : tall - (o.opening.high - 60.0), b1 = high[1] > 0.0 ? o.opening.high - 60.0 : tall + 5.0;
                    holes.push_back({std::max(a0, -5.0), std::max(b0, -5.0), std::min(a1, cover + 5.0), std::min(b1, tall + 5.0)});
                    for (const double v : holes.back()) key += "|" + text(v);
                }
                if (holes.empty()) {
                    whole.places.push_back(stood);
                    continue;
                }
                JointPart& mine = cut[key];
                if (mine.places.empty()) {
                    mine = skinPart(clad, "Wall", cover, tall);
                    mine.name = std::string(clad.kind == 0 ? "Wall sheet" : "Wall panel") + " with an opening " + std::to_string(cut.size()), mine.part.setName(mine.name);
                    for (const auto& hole : holes) sheetHole(mine.part, hole, deep);
                    paintSteel(mine, 0xFFD9DEE2);
                }
                mine.places.push_back(stood);
            }
            put(out.clad, {whole}, {Transform{}});
            for (auto& [key, part] : cut) out.clad.parts.push_back(part);
            // Its end walls, up to the hall's.
            const double last = wallX - 4.0;
            const int many = std::max(1, static_cast<int>(std::ceil((last + side) / 1000.0 - 1e-6)));
            const double one = (last + side) / many, plane = verge + 0.1;
            for (int i = 0; i < many; ++i) {
                const double x0 = -side + i * one, x1 = x0 + one, y0 = topAt(x0), y1 = topAt(x1), most = y1 - 60.0;
                for (const bool back : {false, true}) {
                    const double zAt = back ? length + plane : -plane, way = back ? 1.0 : -1.0;
                    const Vec long1 = cross({way, 0, 0}, {0, 0, way});
                    const Transform stood = placedBy({way, 0, 0}, {0, 0, way}, long1, {back ? x0 : x1, long1[1] > 0.0 ? 60.0 : 60.0 + most, zAt});
                    JointPart sheet = skinPart(clad, "Gable", one, most);
                    sheet.name = std::string(clad.kind == 0 ? "Gable sheet " : "Gable panel ") + std::to_string(i + 1) + (back ? "b" : ""), sheet.part.setName(sheet.name);
                    paintSteel(sheet, 0xFFD9DEE2);
                    trim(sheet.part, stood.inverse().apply({x0, y0, zAt}), turned(stood.inverse(), unit({-(y1 - y0), one, 0})), 3.0 * one + 500.0, "Slanted end");
                    sheet.places = {stood};
                    out.clad.parts.push_back(std::move(sheet));
                }
            }
            for (const OpeningPlace& o : out.placed) trimsOf(strips, o, railHigh, deep);
        }
        for (JointPart& each : strips) out.clad.parts.push_back(std::move(each));
        openingLeaves(out.clad, out.placed, railHigh);
        if (c.annexDrain) {
            const double edgeX = -sin * (lift + 0.1) - cos * eave, edgeY = a.own() + cos * (lift + 0.1) - sin * eave;
            // A canopy's pipes go down along its columns, clear of their heads.
            GutterRoom room;
            if (!a.closed) room.reach = s.head + 6.0 - col->h / 2.0, room.below = s.top - 60.0;
            placeGutters(out.clad, *c.annexDrain, frameAt, edgeX, edgeY, a.closed ? -(side + deep + 2.5) : -(s.head + 6.0), from + 1.0, wide - 2.0, {Transform{}}, {}, room);
        }
    }
    // --- Its floor, up to the hall's -----------------------------------------------------------------------
    if (a.closed && c.floor) {
        FloorGround ground;
        ground.span = a.width, ground.frames = frameAt;
        ground.x0 = -(col->h / 2.0 + railHigh), ground.x1 = a.width - main->h / 2.0 - railHigh;
        ground.z0 = -verge, ground.z1 = length + verge;
        // The hall's blocks reach under it as well.
        JointModel all;
        const Transform back = toHall.inverse();
        for (const JointPart& each : hall.parts) {
            if (each.name.rfind("Foundation", 0) != 0 && each.name.rfind("Barrier post", 0) != 0) continue;
            JointPart copy = each;
            std::erase_if(copy.places, [&](Transform& p) {
                p = back * p;
                return p.apply({0, 0, 0})[0] < 0.0 || p.apply({0, 0, 0})[0] > a.width + main->h;
            });
            if (!copy.places.empty()) all.parts.push_back(std::move(copy));
        }
        all.parts.insert(all.parts.end(), out.steel.parts.begin(), out.steel.parts.end());
        out.floor.parts.push_back(floorSlab(all, h.floor, ground));
        if (c.edge && k.footing) {
            const Footing& own = *k.footing;
            out.strips = edgeStrips(h.edge, *c.edge, h.floor, ground, own, std::nullopt, &*c.columnFooting);
            for (const StripPiece& each : out.strips) out.floor.parts.push_back(each.part);
        }
    }
    // Everything by its own name in the hall's; bolts are bolts.
    for (JointModel* each : {&out.steel, &out.clad, &out.floor})
        for (JointPart& part : each->parts) {
            for (Transform& p : part.places) p = toHall * p;
            if (part.name.rfind("Hex ", 0) == 0 || part.name.rfind("Washer ", 0) == 0) continue;
            part.name = kAnnexOf + part.name, part.part.setName(part.name);
        }
    for (OpeningPlace& each : out.placed) each.at = toHall * each.at;
    return out;
}

}  // namespace

std::optional<JointModel> portalModel(const PortalFrame& given, std::string* error) {
    const PortalFrame f = given.settled();
    const auto c = checkPortal(f);
    if (!c) return refuse<JointModel>(error, "the column is unknown");
    const auto joints = jointsFor(f, *c, error);
    if (!joints) return std::nullopt;
    auto w = wholeFrame(f, *joints, error);
    if (!w) return std::nullopt;
    JointModel model;
    model.name = "Portal frame " + metresText(f);
    model.large = true;
    std::vector<JointPart> bars = {w->outer.column, w->outer.rafter};
    bars[0].places = {w->outer.columnAt};
    if (!w->high) bars[0].places.push_back(w->other * w->outer.columnAt);
    if (w->high) bars.push_back(w->high->column), bars.back().places = {w->other * w->high->columnAt};
    if (w->inner) bars.push_back(w->inner->column), bars.push_back(w->inner->rafter);
    for (const FrameHalf& half : w->halves) {
        (half.inner ? bars[3] : bars[1]).places.push_back(half.at * w->of(half).rafterAt);
        if (half.inner && !half.right) bars[2].places.push_back(half.at * w->inner->columnAt);
    }
    platesOfFrame(model, f, *w);
    model.parts.insert(model.parts.begin(), bars.begin(), bars.end());
    fixFrame(model, *w, {Transform{}});
    JointView front = seen("front");
    frameDimensions(front, f, *w, 0.0);
    model.views = {front, seen("isometric")};
    model.views.insert(model.views.end(), w->outer.details.begin(), w->outer.details.end());
    if (f.mono && c->members.size() > 1 && c->members[1].length > 12000.0) model.notes.push_back("a bar longer than twelve metres: ordered to length, or spliced where little moment is");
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
    placePurlins(model, kinds, p, {{on, n, d}}, {0.0, p.span}, true, {Transform{}});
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

// The purlins' lines on a half of the roof: how far from its eaves, and where they lie.
struct RoofLines {
    std::vector<double> at;
    std::vector<std::array<Vec, 3>> on;
};
// A wall with its row of columns: its rails, and from where it is seen as the left one.
struct WallSide {
    Transform half;
    bool right = false;
    const FrameSolids* frame = nullptr;
    const std::vector<double>* rails = nullptr;
    const std::vector<int>* holds = nullptr;
    std::vector<std::array<Vec, 3>> on;
    double eaves = 0.0, slope = 0.0;            // its own
    std::size_t kind = 0;                       // of its columns: 0 the left ones, 1 the high ones, 3 those with a lean-to
};

std::optional<JointModel> hallModel(const SteelHall& given, std::string* error) {
    const auto c = checkHall(given);
    if (!c) return refuse<JointModel>(error, "the column is unknown");
    const SteelHall& h = c->together;
    const PortalFrame& f = h.frame;
    if (!c->frame.refuses.empty() || c->joints.worst() >= 99.0) {
        const auto none = jointsFor(f, c->frame, error);
        if (!none) return std::nullopt;
    }
    if (!c->openingRefuses.empty()) return refuse<JointModel>(error, c->openingRefuses);
    PortalJoints joints = c->joints;
    if (h.foundations && (!c->columnFooting || (!c->posts.empty() && !c->postFooting) || (f.aisles > 1 && !c->innerFooting))) return refuse<JointModel>(error, "no block of a sensible size carries a foundation: a deeper one, ties in the floor or better ground");
    if (c->columnFooting) joints.base.cx = c->columnBlock.base.cx, joints.base.cy = c->columnBlock.base.cy, joints.base.foundation = c->columnBlock.base.foundation;
    if (c->innerFooting) joints.innerBase->cx = c->innerBlock.base.cx, joints.innerBase->cy = c->innerBlock.base.cy, joints.innerBase->foundation = c->innerBlock.base.foundation;
    auto w = wholeFrame(f, joints, error);
    if (!w) return std::nullopt;
    const auto col = rolledDimensions(f.columnKind, f.columnSize), raf = rolledDimensions(f.rafterKind, f.rafterSize), mid = rolledDimensions(f.innerKind, f.innerSize);
    JointModel model;
    model.large = true;
    const double length = f.hallLength(), width = f.width();
    std::vector<double> frameAt;
    for (int k = 0; k <= f.bays; ++k) frameAt.push_back(f.frameAt(k));
    model.name = "Hall " + text(width / 1000.0) + " x " + text(length / 1000.0) + " m";
    const double slope = f.slope * kPi / 180.0, cos = std::cos(slope), sin = std::sin(slope), tan = std::tan(slope);
    const bool gables = !c->posts.empty();
    const GableEnd end = gables ? gableEnd(h.post, *col, *raf) : GableEnd{}, endMid = gables && w->inner ? gableEnd(h.post, *mid, *raf) : end;
    if (gables && (!end.fits || c->post.useBase >= 99.0)) return refuse<JointModel>(error, "the gable's post does not fit under the rafter there: a deeper one");
    // --- The cleats: on the rafter's top flange, on the column's outer one ------------------------------
    const Vec up = {-sin, cos, 0}, down = cleatWay(h.purlin, {-cos, -sin, 0});
    const auto purlinSize = rolledDimensions(h.purlin.kind, h.purlin.size), railSize = rolledDimensions(h.rail.kind, h.rail.size);
    const auto purlinTube = tubeSize(h.purlin.kind, h.purlin.size), railTube = tubeSize(h.rail.kind, h.rail.size);
    const double firstHalf = purlinSize ? purlinSize->b / 2.0 : purlinTube ? purlinTube->b / 2.0 : 50.0;
    const double purlinHigh = purlinSize ? purlinSize->h : purlinTube ? purlinTube->h : 100.0, railHigh = railSize ? railSize->h : railTube ? railTube->h : 100.0, railWide = railSize ? railSize->b : railTube ? railTube->b : 60.0;
    constexpr double kValley = 500.0;       // mm, the box gutter between two roofs, as it was checked
    std::map<bool, RoofLines> roofOf;       // by whether the half ends on a column between two aisles
    for (const bool inner : {false, true}) {
        if (inner && !w->inner) continue;
        FrameSolids& s = inner ? *w->inner : w->outer;
        RoofLines& lines = roofOf[inner];
        const double low = inner ? mid->h : col->h;
        const EndPlateJoint& cornerAt = inner ? *joints.inner : joints.corner;
        // Past the corner's plate, and past the column's end, which leans in over the rafter's top the more the roof slopes.
        const double plateAt = (low / 2.0 + cornerAt.tp) / cos, leans = raf->h / 2.0 * tan + (cornerAt.columnTop + cornerAt.cap) * sin + 15.0;
        double clear = plateAt + std::max(45.0, leans) + firstHalf;
        if (inner) clear = std::max(clear, (kValley / 2.0 + 15.0) / cos + purlinHigh * tan + firstHalf);
        double far = c->frame.purlinsAt.back();
        if (w->high) far = std::min(far, f.span / cos - (low / 2.0 + joints.high->tp) / cos - 45.0 - firstHalf);
        for (const double at1 : c->frame.purlinsAt) {
            const double at = std::clamp(at1, clear, far);
            const Vec on = {at * cos - sin * raf->h / 2.0, f.eaves + at * sin + cos * raf->h / 2.0, 0};
            lines.on.push_back({on, up, down});
            lines.at.push_back(at);
            addCleat(s.rafter.part, s.rafterAt.inverse(), h.purlin, on, up, down, "Purlin cleat");
        }
    }
    std::vector<WallSide> walls(2);
    walls[0] = {Transform{}, false, &w->outer, &c->railsAt, &c->railHolds, {}, f.eaves, slope};
    walls[1] = {w->other, true, &w->rightWall(), &c->railsRight, &c->holdsRight, {}, f.rightEaves(), f.mono ? -slope : slope};
    if (w->high) walls[1].kind = 1;
    // The columns a lean-to hangs on have its holes; on a roof of two slopes they are then not as the others.
    std::optional<AnnexSolids> lean;
    FrameSolids leant;
    if (c->annex) {
        if (!c->annex->refuses.empty()) return refuse<JointModel>(error, c->annex->refuses);
        if (h.foundations && !c->annex->footing) return refuse<JointModel>(error, "no block of a sensible size carries a foundation: a deeper one, ties in the floor or better ground");
        lean = annexSolids(h, *c, error);
        if (!lean) return std::nullopt;
    }
    for (WallSide& wall : walls) {
        for (const double y : *wall.rails) wall.on.push_back({Vec{-col->h / 2.0, y, 0}, Vec{-1, 0, 0}, cleatWay(h.rail, {0, -1, 0})});
        if (wall.right && !w->high) continue;       // the same columns
        FrameSolids& s = wall.right ? *w->high : w->outer;
        for (const auto& [on, out, under] : wall.on) addCleat(s.column.part, s.columnAt.inverse(), h.rail, on, out, under, "Rail cleat");
    }
    platesOfFrame(model, f, *w);
    if (lean) {
        WallSide& wall = walls[static_cast<std::size_t>(h.annex.where - 1)];
        FrameSolids* own = wall.kind == 1 ? &*w->high : &w->outer;
        if (!w->high) leant = w->outer, leant.column.name = "Lean-to's " + leant.column.name, own = &leant, wall.kind = 3, wall.frame = &leant;
        graft(own->column.part, lean->holes, own->columnAt.inverse(), {});
    }
    // --- The bracing, with its holes in the members of the frames beside it ------------------------------------
    const HallBracing& b = h.bracing;
    const std::vector<int> bays = bracedBays(b);
    const auto isBraced = [&](int bay) { return std::find(bays.begin(), bays.end(), bay) != bays.end(); };
    const auto bracedOf = [&](const WallSide* wall, bool inner) {
        const EndPlateJoint& corner = inner ? *joints.inner : wall != nullptr && wall->right && w->high ? *joints.high : joints.corner;
        Braced out{wall != nullptr ? wall->eaves : f.eaves, wall != nullptr ? wall->slope : slope, f.span, frameAt, inner ? *mid : *col, *raf, corner.tp, w->high ? joints.high->tp : joints.ridge.tp, f.haunchDepth, corner.webPlate, 0.0, {}};
        if (wall != nullptr)
            for (const int i : *wall->holds) out.held.push_back((*wall->rails)[static_cast<std::size_t>(i)]);
        if (wall != nullptr && lean && wall == &walls[static_cast<std::size_t>(h.annex.where - 1)]) out.strut = lean->strut;
        return out;
    };
    // Each kind of rafter and of column, without the bracing's holes and with them.
    std::map<bool, JointPart> rafterPlain, rafterBraced;
    std::array<JointPart, 4> columnPlain, columnBraced;         // left, right on a roof of one slope, between two aisles, with a lean-to
    for (const bool inner : {false, true}) {
        if (inner && !w->inner) continue;
        const FrameSolids& s = inner ? *w->inner : w->outer;
        rafterPlain[inner] = rafterBraced[inner] = s.rafter;
        std::vector<Transform> halves;
        for (const FrameHalf& half : w->halves)
            if (half.inner == inner) halves.push_back(half.at);
        if (!braceRoof(model, b, c->bracing, bracedOf(nullptr, inner), rafterBraced[inner].part, s.rafterAt, halves, h.fasteners, error)) return std::nullopt;
    }
    for (const int kind : {0, 1, 2, 3}) {
        const auto k = static_cast<std::size_t>(kind);
        std::vector<Transform> halves;
        const WallSide* of = nullptr;
        for (const WallSide& wall : walls)
            if (wall.kind == k && kind != 2) halves.push_back(wall.half), of = of == nullptr ? &wall : of;
        if (kind == 2)
            for (const FrameHalf& half : w->halves)
                if (half.inner && !half.right) halves.push_back(half.at);
        if (halves.empty()) continue;
        const FrameSolids& s = kind == 2 ? *w->inner : *of->frame;
        columnPlain[k] = columnBraced[k] = s.column;
        if (!braceWall(model, b, c->bracing, bracedOf(of, kind == 2), columnBraced[k].part, s.columnAt, halves, h.fasteners, error)) return std::nullopt;
    }
    // --- The fly braces: which stand where ------------------------------------------------------------------------
    const FlyShape flyRoof = flyShape(h.fly, *raf, h.purlin), flyWall = flyShape(h.fly, *col, h.rail);
    std::map<bool, std::vector<double>> nodesOf;
    for (const auto& [inner, lines] : roofOf) nodesOf[inner] = roofNodes(b, bracedOf(nullptr, inner));
    bool skipped = false;
    // On the side of a frame that looks into this bay; none by the gussets, which hold the rafter there.
    const auto flyRafter = [&](int fly, int bay, bool inner) {
        if (bay < 0 || bay >= f.bays || !flyRoof.on) return false;
        if (!isBraced(bay)) return true;
        const double s0 = roofOf[inner].at[static_cast<std::size_t>(c->frame.flyAt[static_cast<std::size_t>(fly)])];
        for (const double n : nodesOf[inner])
            if (std::fabs(n - s0) < 480.0) return skipped = true, false;
        return true;
    };
    const auto flyColumn = [&](int bay) { return bay >= 0 && bay < f.bays && flyWall.on; };
    const auto flyOfPurlin = [&](std::size_t line) {
        const auto at = std::find(c->frame.flyAt.begin(), c->frame.flyAt.end(), static_cast<int>(line));
        return at == c->frame.flyAt.end() ? -1 : static_cast<int>(at - c->frame.flyAt.begin());
    };
    const auto holdsAt = [&](const WallSide& wall, std::size_t rail) { return std::find(wall.holds->begin(), wall.holds->end(), static_cast<int>(rail)) != wall.holds->end(); };
    // --- What stands in the gables --------------------------------------------------------------------------------
    const std::vector<GableLine> lines = gables ? gableLines(h, *c) : std::vector<GableLine>{};
    std::vector<std::vector<double>> cells;       // the rails' heights between each two of them
    for (std::size_t i = 0; i + 1 < lines.size(); ++i) cells.push_back(gableRows(h, *c, static_cast<int>(i)));
    // On a post or a column all that end there.
    const auto rowsAt = [&](std::size_t line) {
        std::vector<double> rows;
        for (const std::size_t cell : {line - 1, line})
            if (cell < cells.size())
                for (const double y : cells[cell])
                    if (std::none_of(rows.begin(), rows.end(), [&](double k) { return std::fabs(k - y) < 0.5; })) rows.push_back(y);
        std::sort(rows.begin(), rows.end());
        return rows;
    };
    const auto lineOf = [&](double x) {
        std::size_t best = 0;
        for (std::size_t i = 0; i < lines.size(); ++i)
            if (std::fabs(lines[i].x - x) < std::fabs(lines[best].x - x)) best = i;
        return best;
    };
    const auto gableRafter = [&](Document& rafter, const Transform& into, double g) {
        for (const GablePost& p : c->posts) gableHead(rafter, into, f, *raf, p, end, g);
    };
    const auto gableColumn = [&](Document& column, const Transform& into, double g, const RolledDimensions& own1, const std::vector<double>& rows) { gableBrackets(column, into, g, own1, rows, end, h.rail); };
    static_cast<void>(endMid);
    if (gables && w->inner && end.plane - mid->b / 2.0 < 6.0) return refuse<JointModel>(error, "the columns between two aisles are wider than the outer ones: the gables' rails do not pass them");
    // --- The frames along the hall: a member is of one kind with all that have the same on it ---------------------------
    std::map<std::string, JointPart> rafters, columns;
    std::vector<JointPart> flyParts;
    BoltSet flyBolts(h.fly.bolt, h.fly.boltClass);
    BoltSet* const flyBolt = h.fasteners ? &flyBolts : nullptr;
    const std::string flyName = beamName(h.fly.kind, h.fly.size) + " fly brace";
    JointPart roofFly = flyPart(h.fly, flyRoof, flyName + " 1"), wallFly = flyPart(h.fly, flyWall, flyName + " 2");
    for (int k = 0; k <= f.bays; ++k) {
        const Transform z = Transform::translation(0, 0, frameAt[static_cast<std::size_t>(k)]);
        const bool with = isBraced(k - 1) || isBraced(k);
        // Turned round a half sees the bays the other way; at the hall's end the gable is on its far or near side.
        const auto bayOn = [&](double way, bool right) { return way * (right ? -1.0 : 1.0) > 0.0 ? k : k - 1; };
        const auto gableOf = [&](bool right) { return !gables || (k > 0 && k < f.bays) ? 0.0 : (k == 0 ? -1.0 : 1.0) * (right ? -1.0 : 1.0); };
        for (const FrameHalf& half : w->halves) {
            const FrameSolids& s = w->of(half);
            const double g = gableOf(half.right);
            std::string key = std::string(half.inner ? "m" : "a") + (with ? "b" : "a") + std::to_string(static_cast<int>(g));
            for (int i = 0; i < static_cast<int>(c->frame.flyAt.size()); ++i)
                for (const double way : {-1.0, 1.0}) key += flyRafter(i, bayOn(way, half.right), half.inner) ? "1" : "0";
            auto [rafter, fresh] = rafters.try_emplace(key, with ? rafterBraced[half.inner] : rafterPlain[half.inner]);
            for (std::size_t i = 0; i < c->frame.flyAt.size(); ++i) {
                const auto& [on, n, d] = roofOf[half.inner].on[static_cast<std::size_t>(c->frame.flyAt[i])];
                for (const double way : {-1.0, 1.0}) {
                    if (!flyRafter(static_cast<int>(i), bayOn(way, half.right), half.inner)) continue;
                    if (fresh) flyPlate(rafter->second.part, s.rafterAt.inverse(), flyRoof, on, n, d, flyRoof.onMember, flyRoof.low, 0.0, way);
                    roofFly.places.push_back(flyPlace(flyRoof, on, n, d, way, flyBolt, z * half.at));
                }
            }
            if (fresh && g != 0.0) gableRafter(rafter->second.part, s.rafterAt.inverse(), g);
            rafter->second.places.push_back(z * half.at * s.rafterAt);
            if (!half.inner || half.right) continue;
            // The column under it, between two aisles.
            auto [column, fresh1] = columns.try_emplace(std::string("m") + (with ? "b" : "a") + std::to_string(static_cast<int>(g)), columnPlain[2]);
            if (fresh1) {
                if (with) column->second = columnBraced[2];
                if (g != 0.0) gableColumn(column->second.part, s.columnAt.inverse(), g, *mid, rowsAt(lineOf(half.aisle * f.span)));
            }
            column->second.places.push_back(z * half.at * s.columnAt);
        }
        for (const WallSide& wall : walls) {
            const FrameSolids& s = *wall.frame;
            const double g = gableOf(wall.right);
            const std::size_t kind = wall.kind;
            std::string key = std::string(kind == 1 ? "h" : kind == 3 ? "l" : "a") + (with ? "b" : "a") + std::to_string(static_cast<int>(g));
            for (const double way : {-1.0, 1.0}) key += flyColumn(bayOn(way, wall.right)) && !wall.holds->empty() ? "1" : "0";
            auto [column, fresh] = columns.try_emplace(key, with ? columnBraced[kind] : columnPlain[kind]);
            for (const int i : *wall.holds) {
                const auto& [on, n, d] = wall.on[static_cast<std::size_t>(i)];
                for (const double way : {-1.0, 1.0}) {
                    if (!flyColumn(bayOn(way, wall.right))) continue;
                    if (fresh) flyPlate(column->second.part, s.columnAt.inverse(), flyWall, on, n, d, flyWall.onMember, flyWall.low, 0.0, way);
                    wallFly.places.push_back(flyPlace(flyWall, on, n, d, way, flyBolt, z * wall.half));
                }
            }
            if (fresh && g != 0.0) gableColumn(column->second.part, s.columnAt.inverse(), g, *col, rowsAt(wall.right ? lines.size() - 1 : 0));
            column->second.places.push_back(z * wall.half * s.columnAt);
        }
    }
    for (auto* kinds : {&columns, &rafters}) {
        std::map<std::string, int> many, number;
        for (const auto& [key, part] : *kinds) ++many[part.name];
        for (auto& [key, part] : *kinds) {
            const std::string plain = part.name;
            if (many[plain] > 1) part.name += " " + std::to_string(++number[plain]);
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
    for (const double z : frameAt) frames.push_back(Transform::translation(0, 0, z));
    fixFrame(model, *w, frames);
    // --- Purlins and rails; the last ones reach over the gable to its sheets --------------------------------------------
    const double verge = gables ? end.plane + railHigh : 0.0;
    const std::string purlinName = beamName(h.purlin.kind, h.purlin.size) + " purlin", railName = beamName(h.rail.kind, h.rail.size) + " rail";
    const auto over = [&](int bay) {
        PurlinEnds e;
        if (bay == 0) e.over[0] = verge;
        if (bay == f.bays - 1) e.over[1] = verge;
        return e;
    };
    // The bays of the half that is turned round count from the hall's front as well.
    PurlinKinds roofBars, wallBars;
    const SagLay roofSag = sagLay(c->sagRoof, h.purlin.sagRods, h.purlin, slope);
    SagLay wallSag = sagLay(c->sagWall, h.rail.sagRods, h.rail, 0.0);
    // No rod through an opening of that wall.
    const auto freeOf = [&](HallSide side, int cell, const std::vector<double>& rows, std::size_t field) {
        return std::none_of(c->openings.begin(), c->openings.end(), [&](const HallOpening& o) { return o.side == side && o.cell == cell && o.low < rows[field + 1] + 60.0 && o.high > rows[field] - 60.0; });
    };
    for (const auto& [inner, own] : roofOf) {
        std::vector<Transform> halves;
        for (const FrameHalf& half : w->halves)
            if (half.inner == inner) halves.push_back(half.at);
        placePurlins(model, roofBars, h.purlin, own.on, frameAt, h.fasteners, halves, [&](std::size_t line, int bay, bool) {
            PurlinEnds e = over(bay);
            if (const int fly = flyOfPurlin(line); fly >= 0) e.fly = {flyRafter(fly, bay, inner), flyRafter(fly, bay, inner)};
            return std::vector<PurlinEnds>{e};
        }, {}, roofSag);
        placeSag(model, roofSag, h.purlin, own.on, frameAt, h.fasteners, halves);
        // Over the ridge once for each aisle, from its left half.
        std::vector<Transform> lefts;
        for (const FrameHalf& half : w->halves)
            if (half.inner == inner && !half.right) lefts.push_back(half.at);
        if (!f.mono) ridgeRods(model, roofSag, h.purlin, own.on.back(), own.on.size(), f.span, slope, frameAt, h.fasteners, lefts);
    }
    roofBars.finish(model, h.purlin, purlinName, "Purlin", flyRoof, {}, h.fasteners, roofSag);
    const JambShape jamb = jambShape(h.openings, h.rail);
    if (!c->openings.empty() && !jamb.on) return refuse<JointModel>(error, "the channels round the openings do not fit the rails: one of about their height");
    // The bar of a rail's row in a cell, or its two pieces beside an opening.
    const auto pieces = [&](HallSide side, int cell, int row, const PurlinEnds& whole) {
        const auto o = std::find_if(c->openings.begin(), c->openings.end(), [&](const HallOpening& each) { return each.side == side && each.cell == cell; });
        return o == c->openings.end() ? std::vector<PurlinEnds>{whole} : railPieces(*o, row, whole);
    };
    for (const WallSide& wall : walls) {
        wallSag.free = [&](std::size_t field, int bay) { return freeOf(wall.right ? HallSide::Right : HallSide::Left, bay, *wall.rails, field); };
        placePurlins(model, wallBars, h.rail, wall.on, frameAt, h.fasteners, {wall.half}, [&](std::size_t line, int bay, bool) {
            PurlinEnds e = over(bay);
            if (holdsAt(wall, line)) e.fly = {flyColumn(bay), flyColumn(bay)};
            return pieces(wall.right ? HallSide::Right : HallSide::Left, bay, static_cast<int>(line), e);
        }, jamb, wallSag);
        placeSag(model, wallSag, h.rail, wall.on, frameAt, h.fasteners, {wall.half});
    }
    wallBars.finish(model, h.rail, railName, "Rail", flyWall, jamb, h.fasteners, wallSag);
    // --- The gables --------------------------------------------------------------------------------------------------
    // The gable's wall from its own coordinates: on the front Z runs from the right corner, on the back from the left one.
    const Transform front1 = Transform::translation(width, 0, 0) * gableTurn(-1.0), rear1 = Transform::translation(width, 0, length) * Transform::rotation(0, 1, 0, kPi) * front1;
    const auto cellAt = [&](bool back, std::size_t cell) { return back ? rear1 * Transform::translation(0, 0, lines[cell].x) : front1 * Transform::translation(0, 0, width - lines[cell + 1].x); };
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
            JointPart post = gablePostPart(p, end, foot->parts.front().part, h.rail, rowsAt(lineOf(p.from)), beamName(p.kind, p.size) + " gable post" + (c->posts.size() > 1 ? " " + std::to_string(i + 1) : ""));
            if (i == 0)
                if (const auto plate = plateOf(post.part, "Base plate", 0, "Gable post's base plate", p.grade, "welded on the gable post")) model.parts.push_back(*plate);
            for (const bool back : {false, true})
                for (const FrameHalf& each : w->halves) {
                    const Transform half = (back ? atBack : Transform{}) * each.at;
                    const double g = (back ? 1.0 : -1.0) * (each.right ? -1.0 : 1.0);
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
        for (std::size_t i = 1; i < foot->parts.size(); ++i) {
            under.push_back(foot->parts[i]);
            if (under.back().name == "Foundation") under.back().name = "Foundation under the gable posts", under.back().part.setName(under.back().name);
            if (under.back().name == "Grout") under.back().name = "Grout under the gable posts", under.back().part.setName(under.back().name);
        }
        put(model, std::move(under), stands);
        // The rails between them; those of one length are one part.
        PurlinKinds bars;
        for (std::size_t cell = 0; cell < cells.size(); ++cell) {
            Purlin rail = h.rail;
            rail.span = lines[cell + 1].x - lines[cell].x;
            std::vector<std::array<Vec, 3>> on;
            for (const double y : cells[cell]) on.push_back({Vec{-end.plane, y, 0}, Vec{-1, 0, 0}, cleatWay(h.rail, {0, -1, 0})});
            for (const bool back : {false, true}) {
                wallSag.free = [&](std::size_t field, int) { return freeOf(back ? HallSide::End : HallSide::Start, static_cast<int>(cell), cells[cell], field); };
                placePurlins(model, bars, rail, on, {0.0, rail.span}, h.fasteners, {cellAt(back, cell)}, [&](std::size_t line, int, bool) {
                    return pieces(back ? HallSide::End : HallSide::Start, static_cast<int>(cell), static_cast<int>(line), {});
                }, jamb, wallSag);
                placeSag(model, wallSag, rail, on, {0.0, rail.span}, h.fasteners, {cellAt(back, cell)});
            }
        }
        bars.finish(model, h.rail, beamName(h.rail.kind, h.rail.size) + " gable rail", "Rail", {}, jamb, h.fasteners, wallSag);
    }
    // --- The frames of the openings ----------------------------------------------------------------------------------------
    std::vector<OpeningPlace> placed;
    for (const HallOpening& o : c->openings) {
        OpeningPlace one;
        one.opening = o;
        const std::size_t cell = static_cast<std::size_t>(o.cell);
        const bool gable = o.side == HallSide::Start || o.side == HallSide::End;
        if (o.side == HallSide::Left) one.at = Transform::translation(0, 0, frameAt[cell]);
        else if (o.side == HallSide::Right) one.at = Transform::translation(0, 0, frameAt[cell + 1]) * w->other;
        else one.at = cellAt(o.side == HallSide::End, cell);
        one.plane = gable ? end.plane : col->h / 2.0;
        const std::vector<double>& rows = gable ? cells[cell] : o.side == HallSide::Right ? c->railsRight : c->railsAt;
        for (const int row : o.cut) one.rows.push_back(rows[static_cast<std::size_t>(row)]);
        placed.push_back(std::move(one));
    }
    frameOpenings(model, h.openings, h.rail, jamb, placed, h.fasteners);
    if (c->barrier && !c->barriers.empty()) {
        const Barrier& one = *c->barrierAs;
        const auto tube = tubeSize(ToolboxKind::RoundTube, one.tube);
        const double top = -ColumnBase{}.grout, foot1 = top - c->barrier->embedded, high = c->barrier->height - foot1;
        JointPart bollard = piece("Barrier post " + one.tube + " x " + text(high));
        barOn(bollard.part, ToolboxKind::RoundTube, one.tube, {0, foot1, 0}, {0, 1, 0}, {0, 0, 1}, high, "Barrier post");
        paintSteel(bollard, 0xFFF2B705);
        forWorkshop(bollard, "front", "S235");
        const auto concrete = [](const std::string& name) {
            JointPart made = piece(name);
            Appearance look;
            look.material = "concrete";
            made.part.setAppearance(look);
            return made;
        };
        JointPart filling = concrete("Filling of a barrier post"), block = concrete("Foundation under the barriers");
        Sketch core = level(foot1), body = level(top - one.depth), hole = level(top);
        core.circles.push_back({{0.0, 0.0}, tube->h / 2.0 - tube->t}), hole.circles.push_back({{0.0, 0.0}, tube->h / 2.0});
        rectangle(body, -one.block / 2.0, -one.block / 2.0, one.block / 2.0, one.block / 2.0);
        extrude(filling.part, std::move(core), high, "Concrete"), extrude(block.part, std::move(body), one.depth, "Concrete");
        feature(block.part, FeatureType::Cut, std::move(hole), c->barrier->embedded, "Room of the tube");
        for (const BarrierPlace& each : c->barriers)
            for (JointPart* part : {&bollard, &filling, &block}) part->places.push_back(Transform::translation(each.x, 0, each.z));
        put(model, {bollard, filling, block}, {Transform{}});
    }
    std::optional<AnnexParts> beside;
    Transform toHall;
    if (lean) {
        // Seen from its own side: along the right wall it is turned round.
        const bool right = h.annex.where == 2;
        toHall = (right ? Transform::translation(0, 0, length) * w->other : Transform{}) * Transform::translation(-h.annex.width, 0, 0);
        std::vector<double> own = frameAt;
        if (right) {
            for (double& z : own) z = length - z;
            std::reverse(own.begin(), own.end());
        }
        beside = annexParts(h, *c, *lean, own, model, toHall, error);
        if (!beside) return std::nullopt;
        put(model, std::move(beside->steel.parts), {Transform{}});
    }
    std::vector<double> mezzanineAcross, mezzanineAlong;
    if (c->mezzanine) {
        const MezzanineCheck& k = *c->mezzanine;
        if (!k.refuses.empty()) return refuse<JointModel>(error, k.refuses);
        if (h.foundations && !k.footing) return refuse<JointModel>(error, "no block of a sensible size carries a foundation: a deeper one, ties in the floor or better ground");
        const auto prefixed = [](std::vector<JointPart> parts, const char* of) {
            for (JointPart& each : parts)
                if (each.name == "Foundation") each.name = "Foundation under the columns";
            for (JointPart& each : parts)
                if (each.name.rfind("Hex ", 0) != 0 && each.name.rfind("Washer ", 0) != 0) each.name = of + each.name, each.part.setName(each.name);
            return parts;
        };
        const SteelPlatform& p = k.as;
        const auto floor1 = platformModel(p, error);
        if (!floor1) return std::nullopt;
        const double middle = k.across + p.width / 2.0, x = h.mezzanine.where == 1 ? middle : width - middle;
        put(model, prefixed(floor1->parts, "Mezzanine - "), {placedBy(kHall, {0, 1, 0}, {-1, 0, 0}, {x, -k.base.grout, k.along})});
        if (k.stairs) {
            const auto stairs = stairsModel(k.steps, error);
            if (!stairs) return std::nullopt;
            put(model, prefixed(stairs->parts, "Stairs - "), {placedBy({-1, 0, 0}, {0, 1, 0}, {0, 0, -1}, {x, 0, k.along + p.length - k.end + k.stairs->run})});
        }
        mezzanineAcross = {x - p.width / 2.0, x + p.width / 2.0};
        for (int i = 0; i <= p.bays; ++i) mezzanineAlong.push_back(k.along + i * p.length / p.bays);
    }
    const std::size_t steelParts = model.parts.size();
    // --- The sheets ------------------------------------------------------------------------------------------------------
    if (h.sheets) {
        const HallCladding& clad = h.cladding;
        const double side = col->h / 2.0 + railHigh, deep = clad.deep(false), roofDeep = clad.deep(true), wide = length + 2.0 * verge + (gables ? 2.0 * deep : 0.0), from = -(wide - length) / 2.0;
        const int sheets = std::max(1, static_cast<int>(std::ceil(wide / 1000.0 - 1e-6)));
        const double cover = wide / sheets;
        const auto material = [](JointPart& p, std::uint32_t colour) { paintSteel(p, colour); };
        const double lift = raf->h / 2.0 + purlinHigh, eaveOut = (side + deep + 60.0) / cos, eaveIn = -(kValley / 2.0 - 45.0) / cos;
        const auto skin = [&](const char* where, double wideOne, double long1) {
            return skinPart(clad, where, wideOne, long1);
        };
        // The sheets' underside over the base, 12 lower for the walls to end under it.
        const auto topAt = [&](double x) {
            const double in = f.mono ? x : x - f.span * std::clamp(std::floor(x / f.span), 0.0, f.aisles - 1.0);
            return f.eaves + (f.mono ? in : std::min(in, f.span - in)) * tan + lift / cos - 12.0;
        };
        std::vector<JointPart> skins;
        std::map<std::string, JointPart> cutRoofs, cutWalls;
        const auto turnedOver = Transform::translation(0, 0, length);
        const RoofLights& lights = c->lights;
        // --- The roof, half by half ---
        for (const FrameHalf& half : w->halves) {
            const double eave = half.inner ? eaveIn : eaveOut;
            const double slopeLong = (f.mono ? f.span : f.span / 2.0) / cos + eave + (f.mono ? eaveOut : -15.0);
            const std::vector<double>& roofAt = roofOf[half.inner].at;
            // The daylight: which sheets have a clear piece, or which windows stand between the purlins.
            std::vector<int> clear;
            std::vector<std::array<double, 4>> windows;      // along the hall and up from the sheets' foot
            const double lightFrom = std::round((slopeLong - eave) * 0.55 + eave - lights.length / 2.0);
            if (clad.lights == 1)
                for (int k = 0; k < lights.each; ++k) clear.push_back(static_cast<int>((k + 0.5) * sheets / lights.each));
            if (clad.lights == 2)
                for (int k = 0; k < lights.each; ++k) {
                    const int row = k / f.bays, inRow = std::min(lights.each - row * f.bays, f.bays), n = k % f.bays, bay = static_cast<int>((n + 0.5) * f.bays / inRow);
                    const std::size_t line = roofAt.size() > static_cast<std::size_t>(3 + 2 * row) ? roofAt.size() - static_cast<std::size_t>(3 + 2 * row) : 1;
                    const double middle = (frameAt[static_cast<std::size_t>(bay)] + frameAt[static_cast<std::size_t>(bay) + 1]) / 2.0, low = roofAt[line] + 10.0 + eave;
                    windows.push_back({middle - lights.width / 2.0, low, middle + lights.width / 2.0, low + (roofAt[line + 1] - roofAt[line]) - 20.0});
                }
            JointPart roof = skin("Roof", cover, slopeLong), lowRoof = skin("Roof", cover, std::max(lightFrom, 100.0)), highRoof = skin("Roof", cover, std::max(slopeLong - lightFrom - lights.length, 100.0));
            material(roof, 0xFF8C9AA6), material(lowRoof, 0xFF8C9AA6), material(highRoof, 0xFF8C9AA6);
            const std::string lightName = "Roof light " + text(std::round(cover)) + " x " + text(lights.length);
            JointPart light = clad.kind == 0 ? sheetPart(lightName, cover, std::max(lights.length, 100.0)) : panelPart(lightName, cover, std::max(lights.length, 100.0), clad.roof, true, "Roof light");
            {
                Appearance look;
                if (clad.kind == 0) look.material = "polycarbonate";
                else look.color = 0xFFDDEBF2, look.opacity = 45;
                light.part.setAppearance(look);
            }
            const Transform stand = half.right ? turnedOver * half.at : half.at;
            const bool rises = dot(cross(kHall, up), {cos, sin, 0}) > 0.0, flipped = turned(stand, kHall)[2] < 0.0;
            const Vec e = {cos, sin, 0};
            for (int i = 0; i < sheets; ++i) {
                const double z = from + i * cover;
                // Along the slope from the eaves; its width along the hall the way that keeps it right-handed.
                const Vec foot = plus(plus(plus({0, f.eaves, 0}, up, lift + 0.1), e, -eave), kHall, z);
                const auto lay = [&](double from1, double long1) { return stand * placedBy(kHall, up, cross(kHall, up), plus(foot, e, rises ? from1 : from1 + long1)); };
                std::vector<std::array<double, 4>> taken;
                std::string key = half.inner ? "m" : "a";
                for (const auto& each : windows) {
                    const double a = flipped ? length - each[2] : each[0], a1 = a + each[2] - each[0];
                    if (a1 - z <= 0.5 || a - z >= cover - 0.5) continue;
                    taken.push_back({std::max(a - z - 5.0, -5.0), (rises ? each[1] : slopeLong - each[3]) - 5.0, std::min(a1 - z + 5.0, cover + 5.0), (rises ? each[3] : slopeLong - each[1]) + 5.0});
                    for (const double v : taken.back()) key += "|" + text(v);
                }
                if (std::find(clear.begin(), clear.end(), i) != clear.end()) {
                    lowRoof.places.push_back(lay(0.0, lightFrom));
                    light.places.push_back(lay(lightFrom, lights.length));
                    highRoof.places.push_back(lay(lightFrom + lights.length, slopeLong - lightFrom - lights.length));
                } else if (!taken.empty()) {
                    JointPart& mine = cutRoofs[key];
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
            }
            for (JointPart* each : {&roof, &lowRoof, &light, &highRoof})
                if (!each->places.empty()) put(model, {*each}, {Transform{}});
            if (!windows.empty()) {
                // A kerb on the two purlins with its lid.
                const double wideOne = lights.width, l = windows.front()[3] - windows.front()[1], high = roofDeep + 200.0;
                JointPart window = piece("Roof window " + text(wideOne) + " x " + text(std::round(l)));
                Sketch frame = at({0, 0, 0}, {0, 0, 1}, {1, 0, 0}), inside = at({0, high - 30.0, 0}, {0, 0, 1}, {1, 0, 0}), lid = at({0, high + 0.0, 0}, {0, 0, 1}, {1, 0, 0});
                rectangle(frame, 0.0, 0.0, l, wideOne), rectangle(inside, 50.0, 50.0, l - 50.0, wideOne - 50.0), rectangle(lid, -20.0, -20.0, l + 20.0, wideOne + 20.0);
                extrude(window.part, std::move(frame), high, "Kerb");
                feature(window.part, FeatureType::Cut, std::move(inside), high, "Opening");
                extrude(window.part, std::move(lid), 30.0, "Glazing");
                Appearance look;
                look.color = 0xFFB9D6E4;
                window.part.setAppearance(look);
                for (const auto& each : windows) {
                    const double a = flipped ? length - each[2] : each[0];
                    const Vec foot = plus(plus(plus({0, f.eaves, 0}, up, lift + 0.2), e, each[1] - eave), kHall, a);
                    window.places.push_back(stand * placedBy(kHall, up, cross(kHall, up), rises ? foot : plus(foot, e, l)));
                }
                put(model, {window}, {Transform{}});
            }
            if (half.right || f.mono) continue;
            // Over the gap at the ridge, on the ribs' tops.
            const int caps = std::max(1, static_cast<int>(std::ceil(wide / 3000.0 - 1e-6)));
            JointPart cap = piece("Ridge cap " + text(std::round(wide / caps)));
            Sketch bent = at({0, 0, 0}, {1, 0, 0}, {0, 1, 0});
            const double reach = 220.0, fall = reach * tan, thick = 0.75;
            outline(bent, {{-reach, -fall}, {0, 0}, {reach, -fall}, {reach, -fall + thick}, {0, thick}, {-reach, -fall + thick}});
            extrude(cap.part, std::move(bent), wide / caps, "Trapezoidal sheet");
            material(cap, 0xFF8C9AA6);
            const double top = f.eaves + f.span / 2.0 * tan + (lift + roofDeep + 4.0) / cos;
            for (int i = 0; i < caps; ++i) cap.places.push_back(half.at * Transform::translation(f.span / 2.0, top, from + i * wide / caps));
            put(model, {cap}, {Transform{}});
        }
        // --- The walls ---
        const auto wallTall = [&](bool right) { return topAt(right ? width + side + deep : -side - deep) - 60.0; };
        for (const WallSide& each : walls) {
            const double tall = f.mono || !each.right ? wallTall(each.right) : wallTall(false);
            JointPart wall = skin("Wall", cover, tall);
            material(wall, 0xFFD9DEE2);
            const Transform stand = each.right ? turnedOver * each.half : each.half;
            for (int i = 0; i < sheets; ++i) {
                const double z = from + i * cover;
                const Vec out = {-1, 0, 0}, high = cross(kHall, out);
                const Transform stood = placedBy(kHall, out, high, {-side - 0.1, high[1] > 0.0 ? 60.0 : 60.0 + tall, z});
                // What the openings of this wall take out of it.
                std::vector<std::array<double, 4>> holes;     // over its width and its length
                std::string key = f.mono && each.right ? "h" : "a";
                for (const OpeningPlace& o : placed) {
                    if (o.opening.side != (each.right ? HallSide::Right : HallSide::Left)) continue;
                    const double middle = (frameAt[static_cast<std::size_t>(o.opening.cell)] + frameAt[static_cast<std::size_t>(o.opening.cell) + 1]) / 2.0, own = each.right ? length - middle : middle;
                    const double a0 = own - o.opening.width / 2.0 - z, a1 = own + o.opening.width / 2.0 - z;
                    const double b0 = high[1] > 0.0 ? o.opening.low - 60.0 : tall - (o.opening.high - 60.0), b1 = high[1] > 0.0 ? o.opening.high - 60.0 : tall - (o.opening.low - 60.0);
                    if (a1 <= 0.5 || a0 >= cover - 0.5) continue;
                    holes.push_back({std::max(a0, -5.0), std::max(b0, -5.0), std::min(a1, cover + 5.0), std::min(b1, tall + 5.0)});
                    for (const double v : holes.back()) key += "|" + text(v);
                }
                if (lean && h.annex.where == (each.right ? 2 : 1))
                    for (const double at1 : frameAt) {
                        const double own = each.right ? length - at1 : at1, a0 = own - lean->wide / 2.0 - z, a1 = own + lean->wide / 2.0 - z;
                        if (a1 <= 0.5 || a0 >= cover - 0.5) continue;
                        holes.push_back({std::max(a0, -5.0), high[1] > 0.0 ? lean->low - 60.0 : tall - (lean->high - 60.0), std::min(a1, cover + 5.0), high[1] > 0.0 ? lean->high - 60.0 : tall - (lean->low - 60.0)});
                        key += "r";
                        for (const double v : holes.back()) key += "|" + text(v);
                    }
                if (holes.empty()) {
                    wall.places.push_back(stand * stood);
                } else {
                    JointPart& mine = cutWalls[key];
                    if (mine.places.empty()) {
                        mine = skin("Wall", cover, tall);
                        mine.name = std::string(clad.kind == 0 ? "Wall sheet" : "Wall panel") + " with an opening " + std::to_string(cutWalls.size()), mine.part.setName(mine.name);
                        for (const auto& hole : holes) sheetHole(mine.part, hole, deep);
                        material(mine, 0xFFD9DEE2);
                    }
                    mine.places.push_back(stand * stood);
                }
            }
            if (!wall.places.empty()) put(model, {wall}, {Transform{}});
        }
        for (auto* kinds : {&cutWalls, &cutRoofs})
            for (auto& [key, part] : *kinds) model.parts.push_back(part);
        if (gables) {
            // From one bend of the roof to the next, each sheet under one slope of it.
            std::vector<double> stops = {-side};
            if (!f.mono)
                for (int a = 0; a < f.aisles; ++a) {
                    stops.push_back((a + 0.5) * f.span);
                    if (a + 1 < f.aisles) stops.push_back((a + 1) * f.span);
                }
            stops.push_back(width + side);
            const double plane = verge + 0.1;
            int cutGables = 0, number = 0;
            for (std::size_t run = 0; run + 1 < stops.size(); ++run) {
                const int many = std::max(1, static_cast<int>(std::ceil((stops[run + 1] - stops[run]) / 1000.0 - 1e-6)));
                const double wideOne = (stops[run + 1] - stops[run]) / many;
                for (int i = 0; i < many; ++i) {
                    // Seen from outside, X to the right along the front's left-handed way: the front looks to -Z.
                    const double x0 = stops[run] + i * wideOne, x1 = x0 + wideOne;
                    // Just inside its ends: at a valley the next roof begins.
                    const double y0 = topAt(x0 + 0.01), y1 = topAt(x1 - 0.01), most = std::max(y0, y1) - 60.0;
                    JointPart sheet = skin("Gable", wideOne, most);
                    sheet.name = std::string(clad.kind == 0 ? "Gable sheet " : "Gable panel ") + std::to_string(++number), sheet.part.setName(sheet.name);
                    material(sheet, 0xFFD9DEE2);
                    // Own X runs against the hall's X on the front, so that out × ... stays right-handed.
                    const Vec long1 = cross({-1, 0, 0}, {0, 0, -1});
                    const Transform stands = placedBy({-1, 0, 0}, {0, 0, -1}, long1, {x1, long1[1] > 0.0 ? 60.0 : 60.0 + most, -plane});
                    trim(sheet.part, stands.inverse().apply({x0, y0, -plane}), turned(stands.inverse(), unit({-(y1 - y0), wideOne, 0})), 3.0 * wideOne + 500.0, "Slanted end");
                    // On the back turned round, behind the roof's other side; under one slope a mirrored one of its own.
                    const Transform turn = Transform::translation(width, 0, length) * Transform::rotation(0, 1, 0, kPi);
                    const Vec long2 = cross({1, 0, 0}, {0, 0, 1});
                    const Transform behind = placedBy({1, 0, 0}, {0, 0, 1}, long2, {x0, long2[1] > 0.0 ? 60.0 : 60.0 + most, length + plane});
                    for (const bool back : {false, true}) {
                        const Transform at1 = !back ? stands : f.mono ? behind : turn * stands;
                        JointPart own = sheet;
                        if (back && f.mono) {
                            own = skin("Gable", wideOne, most);
                            own.name = sheet.name + "b", own.part.setName(own.name);
                            material(own, 0xFFD9DEE2);
                            trim(own.part, at1.inverse().apply({x0, y0, length + plane}), turned(at1.inverse(), unit({-(y1 - y0), wideOne, 0})), 3.0 * wideOne + 500.0, "Slanted end");
                        }
                        std::vector<std::array<double, 4>> holes;
                        for (const OpeningPlace& o : placed) {
                            if (o.opening.side != (back ? HallSide::End : HallSide::Start)) continue;
                            const double x = o.at.apply({0, 0, o.opening.span / 2.0})[0];
                            const bool stood = turned(at1, {0, 0, 1})[1] > 0.0;
                            const double a = !back ? x1 - x : f.mono ? x - x0 : x1 - (width - x), a0 = a - o.opening.width / 2.0, a1 = a + o.opening.width / 2.0, b0 = o.opening.low - 60.0, b1 = o.opening.high - 60.0;
                            if (a1 > 0.5 && a0 < wideOne - 0.5) holes.push_back({std::max(a0, -5.0), std::max(stood ? b0 : most - b1, -5.0), std::min(a1, wideOne + 5.0), std::min(stood ? b1 : most - b0, most + 5.0)});
                        }
                        if (!holes.empty()) {
                            own.name = std::string(clad.kind == 0 ? "Gable sheet" : "Gable panel") + " with an opening " + std::to_string(++cutGables), own.part.setName(own.name);
                            for (const auto& each : holes) sheetHole(own.part, each, deep);
                        }
                        own.places = {at1};
                        if (holes.empty()) put(model, {std::move(own)}, {Transform{}});
                        else model.parts.push_back(std::move(own));
                    }
                }
            }
        }
        // --- The flashings: at the corners, along the verges, round the openings ----------------------------
        std::vector<JointPart> strips;
        const auto strip = [&](const std::string& what, double leg, const Vec& corner, const Vec& a, const Vec& b1, const Vec& along2, double long1, const Transform& put1) {
            addStrip(strips, what, leg, corner, a, b1, along2, long1, put1);
        };
        const double outX = side + deep + 1.0, outZ = verge + deep + 1.0;
        if (gables) {
            for (const bool right : {false, true})
                for (const bool back : {false, true}) {
                    const double sx = right ? 1.0 : -1.0, sz = back ? 1.0 : -1.0;
                    strip("Corner flashing", std::max(150.0, deep + 60.0), {(right ? width : 0.0) + sx * (outX + 0.75), 60.0, (back ? length : 0.0) + sz * (outZ + 0.75)}, {-sx, 0, 0}, {0, 0, -sz}, {0, 1, 0}, wallTall(right && f.mono), Transform{});
                }
            for (const FrameHalf& half : w->halves)
                for (const bool back : {false, true}) {
                    // Over the roof's edge, down on the gable's sheets.
                    const double sx = half.right ? 1.0 : -1.0, sz = back ? 1.0 : -1.0, eave = half.inner ? eaveIn : eaveOut;
                    const double slopeLong = (f.mono ? f.span : f.span / 2.0) / cos + eave + (f.mono ? eaveOut : -15.0);
                    const Vec e = {-sx * cos, sin, 0}, n = {sx * sin, cos, 0};
                    const Vec foot = {(half.aisle + (half.right ? 1.0 : 0.0)) * f.span, f.eaves, (back ? length : 0.0) + sz * (outZ + 1.6)};
                    const Vec corner = plus(plus(foot, n, lift + roofDeep + 2.0), e, -eave);
                    strip("Verge flashing", std::max(150.0, roofDeep + 60.0), corner, {-n[0], -n[1], 0}, {0, 0, -sz}, e, slopeLong - 30.0, Transform{});
                }
        }
        if (f.mono) {
            // Along the high eaves, over the roof's edge and down on the wall.
            const double edge = f.span / cos + eaveOut;
            const Vec corner = plus(plus({0, f.eaves, from + 2.0}, up, lift + roofDeep + 4.0), {cos, sin, 0}, edge + 2.0);
            strip("Flashing of the high eaves", std::max(150.0, roofDeep + 60.0), corner, {-cos, -sin, 0}, {sin, -cos, 0}, kHall, wide - 4.0, Transform{});
        }
        for (const OpeningPlace& o : placed) trimsOf(strips, o, railHigh, deep);
        for (JointPart& each : strips) model.parts.push_back(std::move(each));
        openingLeaves(model, placed, railHigh);
        if (c->drain) {
            // The roof sheets' lower edge at their underside.
            const double edgeX = -sin * (lift + 0.1) - cos * eaveOut, edgeY = f.eaves + cos * (lift + 0.1) - sin * eaveOut;
            const bool alike = f.lengths.empty();
            const double wallX = -(side + deep + 2.5);
            GutterRoom over;       // the pipes over a lean-to end on its roof
            if (lean) over.ground = c->annexAs.height - (side + deep) * std::tan(c->annexAs.slope * kPi / 180.0) + (rolledDimensions(h.annex.rafterKind, h.annex.rafterSize)->h / 2.0 + purlinHigh + roofDeep) / std::cos(c->annexAs.slope * kPi / 180.0) + 30.0;
            std::vector<double> other;
            for (const double z : frameAt) other.push_back(length - z);
            const bool leftLean = lean && h.annex.where == 1, rightLean = lean && h.annex.where == 2 && !f.mono;
            if (f.mono || !alike || leftLean || rightLean) {
                placeGutters(model, *c->drain, frameAt, edgeX, edgeY, wallX, from + 1.0, wide - 2.0, {Transform{}}, alike ? "" : " a", leftLean ? over : GutterRoom{});
                if (!f.mono) placeGutters(model, *c->drain, other, edgeX, edgeY, wallX, from + 1.0, wide - 2.0, {turnedOver * w->other}, alike ? "" : " b", rightLean ? over : GutterRoom{});
            } else {
                placeGutters(model, *c->drain, frameAt, edgeX, edgeY, wallX, from + 1.0, wide - 2.0, {Transform{}, turnedOver * w->other}, "");
            }
        }
        if (c->valley) {
            // On the heads of the columns between, under the sheets' ends.
            const EndPlateJoint& at1 = *joints.inner;
            const double plateAt = mid->h / 2.0 + at1.tp, bottom = f.eaves + plateAt * tan + raf->h / 2.0 / cos + at1.columnTop + at1.cap + 3.0;
            const double room = topAt(kValley / 2.0) + 12.0 - bottom - 6.0;
            std::vector<double> rows;
            for (int a = 1; a < f.aisles; ++a) rows.push_back(a * f.span);
            placeValley(model, *c->valley, frameAt, kValley, room, bottom, kValley / 2.0 - c->valley->pipe / 2.0 - 12.0, std::max(mid->b, raf->b) / 2.0 + c->valley->pipe / 2.0 + 60.0, 1.0 - verge, length + 2.0 * verge - 2.0, rows);
        }
    }
    if (beside) put(model, std::move(beside->clad.parts), {Transform{}});
    const std::size_t cladParts = model.parts.size();
    // --- The floor -------------------------------------------------------------------------------------------------------
    FloorGround ground;
    ground.span = width, ground.frames = frameAt, ground.postsOff = gables ? end.middle : 0.0;
    ground.x0 = -(col->h / 2.0 + railHigh), ground.x1 = width - ground.x0;
    ground.z0 = gables ? -verge : -col->b / 2.0, ground.z1 = length - ground.z0;
    for (const GableLine& line : lines)
        if (line.post >= 0) ground.posts.push_back(line.x);
    for (int a = 1; a < f.aisles; ++a) ground.inner.push_back(a * f.span);
    ground.between = c->innerFooting;
    ground.mezzanineAcross = mezzanineAcross, ground.mezzanineAlong = mezzanineAlong;
    if (c->floor) model.parts.push_back(floorSlab(model, h.floor, ground));
    std::vector<StripPiece> strips;
    if (c->edge) strips = edgeStrips(h.edge, *c->edge, h.floor, ground, *c->columnFooting, c->postFooting);
    for (const StripPiece& each : strips) model.parts.push_back(each.part);
    if (beside) {
        for (JointPart& each : beside->floor.parts) model.parts.push_back(std::move(each));
        ground.annex = h.annex.where == 1 ? -h.annex.width : width + h.annex.width;
        // Their bars are drawn with the hall's own strips'.
        for (const StripPiece& each : beside->strips) {
            const auto known = std::find_if(strips.begin(), strips.end(), [&](const StripPiece& p) { return std::fabs(p.length - each.length) < 0.6; });
            if (known == strips.end()) strips.push_back(each);
            else known->part.places.insert(known->part.places.end(), each.part.places.begin(), each.part.places.end());
        }
    }
    JointView front = seen("front"), side = seen("right");
    frameDimensions(front, f, *w, length);
    if (lean) {
        // Its columns' axis, its roof's axis over them and at the hall's.
        const bool left = h.annex.where == 1;
        const double x = ground.annex, by = left ? 0.0 : width, own = c->annexAs.own();
        front.dimensions.push_back({false, {{std::min(x, by), 0, length}, {std::max(x, by), 0, length}}, 0, true});
        front.dimensions.push_back({true, {{x, 0, length}, {x, own, length}}, left ? 3 : w->high ? 2 : 0, left});
        front.dimensions.push_back({true, {{x, 0, length}, {by, c->annexAs.height, length}}, left ? 4 : w->high ? 3 : 1, left});
        front.axes.push_back({Vec3d{x, 0, length}, Vec3d{x, own, length}});
        front.axes.push_back({Vec3d{x, own, length}, Vec3d{by, c->annexAs.height, length}});
    }
    side.dimensions.push_back({false, {{width, 0, 0}, {width, 0, length}}, 1, true});
    std::vector<Vec3d> axes;
    for (const double z : frameAt) axes.push_back({width, 0, z});
    side.dimensions.push_back({false, axes, 0, true});
    model.views = {front, side, seen("isometric")};
    model.views.insert(model.views.end(), w->outer.details.begin(), w->outer.details.end());
    model.notes = {"the gussets of the bracing are parts of their own: they are welded to the frames' webs", "the bracing meets the frames near its nodes, not in them: clear of the haunch, the ridge and the base"};
    if (skipped) model.notes.push_back("where the bracing's gussets hold the rafter no fly brace stands beside them");
    if (gables) model.notes.push_back("the gables' rails come up to the last height that fits between two posts; over it the sheets hang on the rafter's edge strip");
    if (beside && h.annex.closed) model.notes.push_back("the studs of the lean-to's end walls stand on the floor with two anchors M12 each");
    model.notes.push_back(h.sheets ? "the sheets are drawn as they cover, butted: their laps and the drip at the foot are left out" : "the cladding is not modelled: 'sheets' puts it in");
    if (!placed.empty()) model.notes.push_back("the jambs of gates and doors stand on the floor with two anchors M12 each; the gate, door and windows themselves are bought");
    if (f.mono && f.span / cos > 12000.0) model.notes.push_back("a bar longer than twelve metres: ordered to length, or spliced where little moment is");
    if (c->valley && h.sheets) model.notes.push_back("the box gutters between the aisles hang on brackets from the purlins and need an overflow at both ends");
    if (h.foundations) {
        model.also.push_back(foundationPlan(model, ground, c->edge ? std::array<double, 3>{h.edge.width, c->edge->height, ground.x0} : std::array<double, 3>{}));
        const auto anchorOf = [&](const Footing& block) -> const JointPart* {
            for (const JointPart& each : model.parts)
                if (bareName(each.name).rfind("Anchor " + block.base.anchor + " x ", 0) == 0) return &each;
            return nullptr;
        };
        const auto deep = [&](const Footing& block) { return h.floor.on && h.tied ? h.floor.thickness / 2.0 - block.base.grout : 0.0; };
        model.also.push_back(blockPlan("Reinforcement under the columns - " + std::to_string(2 * (f.bays + 1)) + " blocks", *c->columnFooting, c->columnBlock, deep(*c->columnFooting), anchorOf(*c->columnFooting)));
        if (c->innerFooting) model.also.push_back(blockPlan("Reinforcement between two aisles - " + std::to_string((f.aisles - 1) * (f.bays + 1)) + " blocks", *c->innerFooting, c->innerBlock, deep(*c->innerFooting), anchorOf(*c->innerFooting)));
        if (c->annex && c->annex->footing) model.also.push_back(blockPlan("Reinforcement under the lean-to's columns - " + std::to_string(f.bays + 1) + " blocks", *c->annex->footing, c->annex->block, h.annex.closed ? deep(*c->annex->footing) : 0.0, anchorOf(*c->annex->footing)));
        if (c->mezzanine && c->mezzanine->footing) model.also.push_back(blockPlan("Reinforcement under the mezzanine's columns - " + std::to_string(2 * mezzanineAlong.size()) + " blocks", *c->mezzanine->footing, c->mezzanine->block, deep(*c->mezzanine->footing), anchorOf(*c->mezzanine->footing)));
        if (c->postFooting) model.also.push_back(blockPlan("Reinforcement under the gable posts - " + std::to_string(2 * ground.posts.size()) + " blocks", *c->postFooting, c->postBlock, deep(*c->postFooting), anchorOf(*c->postFooting)));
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
        if (h.sheets) {
            // Behind a closed lean-to the wall's own openings are not seen; its gate is.
            std::vector<OpeningPlace> outside = placed;
            if (beside && h.annex.closed) {
                std::erase_if(outside, [&](const OpeningPlace& o) { return o.opening.side == (h.annex.where == 1 ? HallSide::Left : HallSide::Right); });
                outside.insert(outside.end(), beside->placed.begin(), beside->placed.end());
            }
            model.also.push_back(claddingPlan(model, steelParts, cladParts, f, outside));
        }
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
    const Braced frames{b.eaves, slope, b.span, {0.0, b.spacing}, *col, *raf, 0.0, 0.0, 0.0, false, 0.0, {}};
    const Transform round = turnedRound(b.span);
    if (!braceRoof(model, one, *c, frames, rafter.part, Transform{}, {Transform{}, round}, true, error) || !braceWall(model, one, *c, frames, column.part, Transform{}, {Transform{}, round}, true, error)) return std::nullopt;
    const Transform next = Transform::translation(0, 0, b.spacing);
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
