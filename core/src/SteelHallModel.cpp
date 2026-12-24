// The portal frame and the whole hall as solids.
//
// The world here: X across the hall from the left columns' axis, Y up from the underside of the base
// plates, Z along the hall. The right half of a frame is the left one turned round the upright line in
// the middle of the span.

#include <algorithm>
#include <cmath>
#include <map>

#include "JointParts.h"
#include "ReportWriter.h"
#include "StudyParts.h"
#include "ctrl3d/core/SteelHall.h"

namespace ctrl3d::core {

using namespace parts;

namespace {

#define FIELD(text) QT_TRANSLATE_NOOP("Joint", text)

const char* const kNames[] = {
    FIELD("Portal frame %1"), FIELD("Hall %1"), FIELD("Bracing of a hall %1"), FIELD("Purlin %1"), FIELD("Wall rail %1"), FIELD("%1 rafter, braced"), FIELD("%1 rafter"), FIELD("%1 column, braced"), FIELD("%1 purlin"), FIELD("%1 rail"), FIELD("%1 diagonal"),
    FIELD("%1 post"), FIELD("%1 strut"), FIELD("Purlin cleat"), FIELD("Rail cleat"), FIELD("Flange notch"), FIELD("Post holes"), FIELD("Diagonal"), FIELD("Post"), FIELD("Purlin"), FIELD("Rail"), FIELD("Cleat %1"),
};
const char* const kNotes[] = {
    FIELD("the frame has no answer: %1"),
    FIELD("none of the bolts and plates tried carries one of the frame's joints"),
    FIELD("the gussets of the bracing are parts of their own: they are welded to the frames' webs"),
    FIELD("the fly braces, the cladding and the gables' own posts are not modelled"),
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
        if (baseModel->parts[i].name != "Foundation") under.push_back(baseModel->parts[i]);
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
    out.high = h / 2.0 + out.apart / 2.0 + 1.5 * b->d0;
    return out;
}

// The cleat welded on a frame's member, in the member's own coordinates: 'on' is on its flange under
// the purlin's web, n away from the flange, d the way the purlin would slide: the cleat stands there.
void addCleat(Document& part, const Transform& into, const Purlin& p, const Vec& on, const Vec& n, const Vec& d, const std::string& name) {
    const CleatBolts c = cleatBolts(p);
    const auto s = rolledDimensions(p.kind, p.size);
    const auto t = tubeSize(p.kind, p.size);
    const bool channel = p.kind == ToolboxKind::Channel || p.kind == ToolboxKind::ChannelN;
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
JointPart purlinPart(const Purlin& p, const std::string& name, const std::string& what) {
    const auto s = rolledDimensions(p.kind, p.size);
    const auto t = tubeSize(p.kind, p.size);
    const double h = s ? s->h : t ? t->h : 100.0, w = s ? s->tw : t ? t->b : 5.0;
    const CleatBolts c = cleatBolts(p);
    const BoltSize* b = boltOf(p.bolt);
    JointPart out = piece(name);
    const double gap = 5.0, L = p.span - 2.0 * gap;
    barOn(out.part, p.kind, p.size, {0, h / 2.0, gap}, {0, 0, 1}, {0, 1, 0}, L, what);
    Sketch holes = at({w + 200.0, 0, 0}, {0, 1, 0}, {0, 0, 1});
    for (const double z : {c.z, p.span - c.z})
        for (const double up : {-0.5, 0.5}) holes.circles.push_back({{h / 2.0 + up * c.apart, z}, b->d0 / 2.0});
    feature(out.part, FeatureType::Cut, std::move(holes), 2.0 * (w + 200.0), "Bolt holes");
    const bool channel = p.kind == ToolboxKind::Channel || p.kind == ToolboxKind::ChannelN;
    if (s && !channel) {
        // The cleat stands by the web: its flange goes there, and the root radius.
        for (const double z0 : {gap - 1.0, p.span - c.plate - 5.0}) {
            Sketch notch = at({-s->tw / 2.0, 0, 0}, {0, 1, 0}, {0, 0, 1});
            rectangle(notch, -1.0, z0, s->tf + s->r, z0 + c.plate + 6.0 - gap);
            feature(out.part, FeatureType::Cut, std::move(notch), s->b, "Flange notch");
        }
    }
    forWorkshop(out, "right", p.grade);
    return out;
}

// Puts purlins on every frame at 'on' (their web's foot on the flange) and their bolts.
void placePurlins(JointModel& model, const Purlin& p, const JointPart& bar, const std::vector<std::array<Vec, 3>>& lines, int bays, double spacing, bool fasteners, const std::vector<Transform>& halves) {
    const CleatBolts c = cleatBolts(p);
    const auto s = rolledDimensions(p.kind, p.size);
    const auto t = tubeSize(p.kind, p.size);
    const bool channel = p.kind == ToolboxKind::Channel || p.kind == ToolboxKind::ChannelN;
    const double h = s ? s->h : t ? t->h : 100.0;
    const double web = channel ? 0.0 : s ? s->tw / 2.0 : t ? t->b / 2.0 : 0.0, thick = channel ? s->tw : 2.0 * web;
    JointPart placed = bar;
    placed.places.clear();
    BoltSet bolts(p.bolt, p.boltClass);
    for (const Transform& half : halves) {
        // The right half is turned round: its bays run the other way from the hall's other end.
        const bool back = turned(half, kHall)[2] < 0.0;
        for (const auto& [on, n, d] : lines) {
            const Vec against = {-d[0], -d[1], -d[2]};
            // X × Y = Z has to hold: seen the other way round the purlin is turned end for end.
            const bool right = dot(cross(against, n), kHall) > 0.0;
            for (int bay = 0; bay < bays; ++bay) {
                const double z0 = (back ? -1.0 : 1.0) * bay * spacing - (back ? spacing : 0.0);
                const Vec start = plus(on, kHall, right ? z0 : z0 + spacing);
                const Vec along1 = right ? kHall : Vec{0, 0, -1};
                placed.places.push_back(half * placedBy(against, n, along1, start));
                if (!fasteners) continue;
                for (const double z : {c.z, spacing - c.z}) {
                    for (const double up : {-0.5, 0.5}) {
                        const Vec head = plus(plus(plus(on, n, h / 2.0 + up * c.apart), kHall, z0 + z), d, web + p.cleat);
                        bolts.add(half.apply(head), turned(half, d), p.cleat + thick);
                    }
                }
            }
        }
    }
    put(model, {placed}, {Transform{}});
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

// Crossed angles in a plane between two frames: 'from' the point of the first frame's plane where a
// is 0, 'e' the way a runs, n off the plane; the cells between each two of 'nodes'.
struct BracePlane {
    Vec from, e, n;
    double web = 0.0;      // of the frames' members, thick
    double spacing = 0.0;
};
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
            const double end = (plane.web / 2.0 + 15.0 + leg * std::fabs(u.x)) / u.y;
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
};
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
    std::vector<double> nodes;
    const double length = f.span / 2.0 / cos, first = col.h / 2.0 / cos + f.cornerPlate + 260.0, last = length - f.ridgePlate - 260.0;
    for (int i = 0; i <= b.panels / 2; ++i) nodes.push_back(std::clamp(length * 2.0 * i / b.panels, first, last));
    const double under = f.eaves + col.h / 2.0 * std::tan(f.slope) - raf.h / 2.0 / cos - f.haunch;
    std::vector<double> tiers;
    for (int i = 0; i <= b.tiers; ++i) tiers.push_back(260.0 + (under - 200.0 - 260.0) * i / b.tiers);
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
    for (const Transform& bay : bays) {
        for (const Vec& o : postsAt) {
            strut.places.push_back(bay * placedBy(e, cross(kHall, e), kHall, plus(o, kHall, raf.tw / 2.0)));
            for (const double side : {-0.5, 0.5})
                for (const double z : {0.0, 1.0}) {
                    const Vec way = {0, 0, z > 0.0 ? -1.0 : 1.0};
                    const Vec head = plus(plus(plus(o, e, side * apart), kHall, z * f.spacing), way, raf.tw / 2.0 + 10.0);
                    if (fasteners) ends.add(bay.apply(head), turned(bay, way), raf.tw + 10.0);
                }
        }
        eaves.places.push_back(bay * placedBy({1, 0, 0}, {0, 1, 0}, kHall, {0, stiff, webHalf}));
        for (const double side : {-0.5, 0.5})
            for (const double z : {0.0, 1.0}) {
                const Vec way = {0, 0, z > 0.0 ? -1.0 : 1.0};
                const Vec head = plus({side * apart, stiff, z * f.spacing}, way, webHalf + 10.0);
                if (fasteners) ends.add(bay.apply(head), turned(bay, way), webHalf + 10.0 + col.tw / 2.0);
            }
    }
    put(model, {strut, eaves}, {Transform{}});
    if (fasteners) bolted(model, std::move(ends));
    const Vec origin = plus({0, f.eaves, 0}, up, low);
    if (!crossBraces(model, b, c.bars[0], true, {origin, e, up, raf.tw, f.spacing}, nodes, fasteners, bays, error)) return false;
    if (!crossBraces(model, b, c.bars[2], false, {{0, 0, 0}, {0, 1, 0}, {-1, 0, 0}, col.tw, f.spacing}, tiers, fasteners, bays, error)) return false;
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
    model.parts = {s->column, s->rafter};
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
    const JointPart bar = purlinPart(p, profile + (p.rail ? " rail" : " purlin"), p.rail ? "Rail" : "Purlin");
    const Vec on = {0, 0, 0}, n = {0, 1, 0}, d = {1, 0, 0};
    JointPart cleat = piece("Cleat " + p.bolt);
    addCleat(cleat.part, Transform{}, p, on, n, d, p.rail ? "Rail cleat" : "Purlin cleat");
    cleat.places = {Transform{}, Transform::translation(0, 0, p.span)};
    model.parts = {cleat};
    placePurlins(model, p, bar, {{on, n, d}}, 1, p.span, true, {Transform{}});
    model.large = p.span > 2500.0;
    const CleatBolts b = cleatBolts(p);
    JointView side = seen("right");
    side.dimensions.push_back({false, {{0, 0, 0}, {0, 0, p.span}}, 1, true});
    side.dimensions.push_back({false, {{0, 0, 0}, {0, 0, b.z}, {0, 0, p.span - b.z}, {0, 0, p.span}}, 0, true});
    side.callouts.push_back({{p.cleat, b.high / 2.0, b.z}, boltsText(model), {20.0, 24.0}});
    model.views = {side, seen("front"), seen("isometric")};
    if (rolledDimensions(p.kind, p.size) && p.kind != ToolboxKind::Channel && p.kind != ToolboxKind::ChannelN) model.notes.push_back("a purlin of I section has its flange notched beside the cleat");
    return model;
}

std::optional<JointModel> hallModel(const SteelHall& given, std::string* error) {
    const auto c = checkHall(given);
    if (!c) return refuse<JointModel>(error, "the column is unknown");
    const SteelHall h = hallTogether(given, &c->frame);
    const PortalFrame& f = h.frame;
    if (!c->frame.refuses.empty() || std::max({c->joints.useCorner, c->joints.useRidge, c->joints.useBase}) >= 99.0) {
        const auto none = jointsFor(f, c->frame, error);
        if (!none) return std::nullopt;
    }
    auto s = frameSolids(f, c->joints, error);
    if (!s) return std::nullopt;
    const auto col = rolledDimensions(f.columnKind, f.columnSize), raf = rolledDimensions(f.rafterKind, f.rafterSize);
    JointModel model;
    model.large = true;
    model.name = "Hall " + text(f.span / 1000.0) + " x " + text(f.bays * f.spacing / 1000.0) + " m";
    const Transform round = turnedRound(f.span);
    const double cos = std::cos(s->slope), sin = std::sin(s->slope);
    // --- The cleats: on the rafter's top flange, on the column's outer one ------------------------------
    const Vec up = {-sin, cos, 0}, down = {-cos, -sin, 0};
    std::vector<std::array<Vec, 3>> onRoof, onWall;
    const Transform intoRafter = s->rafterAt.inverse(), intoColumn = s->columnAt.inverse();
    const auto purlinSize = rolledDimensions(h.purlin.kind, h.purlin.size);
    const auto purlinTube = tubeSize(h.purlin.kind, h.purlin.size);
    const double firstHalf = purlinSize ? purlinSize->b / 2.0 : purlinTube ? purlinTube->b / 2.0 : 50.0;
    for (const double at1 : c->frame.purlinsAt) {
        // The first one past the column's end and the bolts over the rafter there.
        const double clear = (col->h / 2.0 + c->joints.corner.tp) / cos + 45.0 + firstHalf, at = std::clamp(at1, clear, c->frame.purlinsAt.back());
        const Vec on = {at * cos - sin * raf->h / 2.0, f.eaves + at * sin + cos * raf->h / 2.0, 0};
        onRoof.push_back({on, up, down});
        addCleat(s->rafter.part, intoRafter, h.purlin, on, up, down, "Purlin cleat");
    }
    for (const double y : c->railsAt) {
        const Vec on = {-col->h / 2.0, y, 0}, out = {-1, 0, 0}, under = {0, -1, 0};
        onWall.push_back({on, out, under});
        addCleat(s->column.part, intoColumn, h.rail, on, out, under, "Rail cleat");
    }
    const HallBracing& b = h.bracing;
    std::vector<bool> holed(static_cast<std::size_t>(f.bays + 1), false);
    for (const int bay : bracedBays(b)) holed[static_cast<std::size_t>(bay)] = holed[static_cast<std::size_t>(bay + 1)] = true;
    JointPart rafterBraced = s->rafter, columnBraced = s->column;
    rafterBraced.name += ", braced";
    columnBraced.name += ", braced";
    rafterBraced.part.setName(rafterBraced.name);
    columnBraced.part.setName(columnBraced.name);
    const Braced braced{f.eaves, s->slope, f.span, f.spacing, *col, *raf, c->joints.corner.tp, c->joints.ridge.tp, f.haunchDepth, c->joints.corner.webPlate};
    if (!placeBracing(model, b, c->bracing, braced, rafterBraced.part, s->rafterAt, columnBraced.part, s->columnAt, h.fasteners, error)) return std::nullopt;
    // --- All of it along the hall --------------------------------------------------------------------------------
    for (int k = 0; k <= f.bays; ++k) {
        const Transform z = Transform::translation(0, 0, k * f.spacing);
        const bool with = holed[static_cast<std::size_t>(k)];
        for (const Transform& half : {Transform{}, round}) {
            (with ? rafterBraced : s->rafter).places.push_back(z * half * s->rafterAt);
            (with ? columnBraced : s->column).places.push_back(z * half * s->columnAt);
        }
    }
    for (JointPart* each : {&s->column, &columnBraced, &s->rafter, &rafterBraced})
        if (!each->places.empty()) model.parts.push_back(*each);
    std::vector<Transform> frames;
    for (int k = 0; k <= f.bays; ++k) frames.push_back(Transform::translation(0, 0, k * f.spacing));
    put(model, s->fixings, frames);
    const std::string purlinName = beamName(h.purlin.kind, h.purlin.size) + " purlin", railName = beamName(h.rail.kind, h.rail.size) + " rail";
    const std::vector<Transform> halves = {Transform{}, round};
    placePurlins(model, h.purlin, purlinPart(h.purlin, purlinName, "Purlin"), onRoof, f.bays, f.spacing, h.fasteners, halves);
    placePurlins(model, h.rail, purlinPart(h.rail, railName, "Rail"), onWall, f.bays, f.spacing, h.fasteners, halves);
    JointView front = seen("front"), side = seen("right");
    frameDimensions(front, f, *s, f.bays * f.spacing);
    side.dimensions.push_back({false, {{f.span, 0, 0}, {f.span, 0, f.bays * f.spacing}}, 1, true});
    std::vector<Vec3d> axes;
    for (int k = 0; k <= f.bays; ++k) axes.push_back({f.span, 0, k * f.spacing});
    side.dimensions.push_back({false, axes, 0, true});
    model.views = {front, side, seen("isometric")};
    model.views.insert(model.views.end(), s->details.begin(), s->details.end());
    model.notes = {"the gussets of the bracing are parts of their own: they are welded to the frames' webs", "the fly braces, the cladding and the gables' own posts are not modelled",
                   "the bracing meets the frames near its nodes, not in them: clear of the haunch, the ridge and the base"};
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
    const Braced frames{b.eaves, slope, b.span, b.spacing, *col, *raf, 0.0, 0.0, 0.0, false};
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
