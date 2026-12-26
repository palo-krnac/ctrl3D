// The hall's other parts as solids: tube joints and trusses, a crane's runway, a beam on a wall,
// stairs and platforms with their railings.

#include <algorithm>
#include <cmath>
#include <map>

#include "HallParts.h"
#include "JointParts.h"
#include "ReportWriter.h"
#include "StudyParts.h"

namespace ctrl3d::core {

using namespace parts;

namespace {

#define FIELD(text) QT_TRANSLATE_NOOP("Joint", text)

const char* const kNames[] = {
    FIELD("%1 joist at the stairs"), FIELD("Plate for the stairs"), FIELD("Fixing anchor %1"),
    FIELD("Holder plate"),
    FIELD("Tube joint %1"), FIELD("Truss %1"), FIELD("Crane runway %1"), FIELD("Beam on a wall %1"), FIELD("Stairs %1"), FIELD("Platform %1"),
    FIELD("%1 chord"), FIELD("%1 brace %2"), FIELD("%1 top chord"), FIELD("%1 bottom chord"), FIELD("%1 diagonal %2"), FIELD("%1 post %2"), FIELD("Stringer"), FIELD("Toe board"), FIELD("%1 runway girder"), FIELD("%1 column with bracket"),
    FIELD("Crane rail %1"), FIELD("Concrete wall"), FIELD("Wall plate %1"), FIELD("%1 stringer, flight, %2"), FIELD("%1 stringer, landing, %2"), FIELD("right"), FIELD("left"),
    FIELD("Tread %1"), FIELD("Landing grating %1"), FIELD("Floor grating %1"), FIELD("Railing post %1"), FIELD("%1 handrail %2"), FIELD("%1 knee rail %2"), FIELD("Toe board %1"),
    FIELD("%1 main beam"), FIELD("%1 joist"), FIELD("%1 joist at the end"), FIELD("%1 joist at the open end"), FIELD("Chord"), FIELD("Brace"), FIELD("Trimmed to the chord"), FIELD("Trimmed to the other brace"), FIELD("Mitre"), FIELD("Bracket"),
    FIELD("Bracket stiffener"), FIELD("Column stiffener"), FIELD("End stiffener"), FIELD("Bearing bars"), FIELD("Cross rods"), FIELD("Post plate"), FIELD("Foot plate"), FIELD("Handrail"), FIELD("Trimmed to the handrail"),
    FIELD("Cut to the floor"), FIELD("Grating"),
};
const char* const kNotes[] = {
    FIELD("the welds round the braces are on the drawing, not modelled: a%1"),
    FIELD("the welds round the diagonals are on the drawing, not modelled"),
    FIELD("the truss ends in plates for bolting to the columns: their bolts are to be checked"),
    FIELD("the wall is a block round the plate; its reinforcement is not modelled"),
    FIELD("the treads are welded to these stringers: only a channel's web takes their bolts"),
    FIELD("the anchors at the stairs' foot are checked with common values: the approval of those bought decides"),
    FIELD("one end is left open for the stairs"),
    FIELD("the gussets of the bracing are parts of their own: they are welded to the columns"),
    FIELD("the floor's grating is modelled as its outline"),
    FIELD("the joists' joint does not fit the main beam: %1"),
    FIELD("the profile is unknown"),
    FIELD("the check refuses it"),
};

void bolted(JointModel& model, BoltSet&& bolts) {
    JointModel own;
    bolts.moveTo(own);
    put(model, std::move(own.parts), {Transform{}});
}

// What lies inside a tube's outline from 'from' along dir taken off the part.
void trimBy(Document& part, const TubeSize& tube, const Vec& from, const Vec& dir, const Vec& up, double length, const std::string& name) {
    Sketch shape = at(plus(from, dir, length), up, cross(dir, up));
    if (tube.round) shape.circles.push_back({{0, 0}, tube.h / 2.0});
    else rectangle(shape, -tube.h / 2.0, -tube.b / 2.0, tube.h / 2.0, tube.b / 2.0);
    feature(part, FeatureType::Cut, std::move(shape), length, name);
}
Vec minus(const Vec& a) { return {-a[0], -a[1], -a[2]}; }

}  // namespace

// --- Tubes --------------------------------------------------------------------------------------------------

std::optional<JointModel> tubeJointModel(const TubeJoint& j, std::string* error) {
    const auto c = checkTubeJoint(j);
    const auto chord = tubeSize(j.chordKind, j.chordSize), one = tubeSize(j.braceKind, j.brace1), two = tubeSize(j.braceKind, j.brace2);
    if (!c || !chord || !one || !two) return refuse<JointModel>(error, "the check refuses it");
    JointModel model;
    const std::string chordName = beamName(j.chordKind, j.chordSize);
    model.name = "Tube joint " + chordName;
    const bool pair = j.type == TubeJointKind::K, crossed = j.type == TubeJointKind::X;
    const double a1 = j.angle1 * kPi / 180.0, a2 = j.angle2 * kPi / 180.0, foot1 = one->h / std::sin(a1), foot2 = two->h / std::sin(a2);
    const double x1 = pair ? -(j.gap + foot1) / 2.0 - 0.0 : 0.0, x2 = pair ? x1 + foot1 / 2.0 + j.gap + foot2 / 2.0 : 0.0;
    const double stub = std::max(4.0 * std::max(one->h, two->h), 350.0);
    const double half = std::max(std::fabs(x1) + foot1 / 2.0, x2 + foot2 / 2.0) + 2.0 * chord->h;
    JointPart main = piece(chordName + " chord");
    if (!barOn(main.part, j.chordKind, j.chordSize, {-half, 0, 0}, {1, 0, 0}, {0, 1, 0}, 2.0 * half, "Chord")) return refuse<JointModel>(error, "the profile is unknown");
    main.places = {Transform{}};
    model.parts.push_back(std::move(main));
    const Vec d1 = {-std::cos(a1), std::sin(a1), 0}, d2 = {std::cos(a2), std::sin(a2), 0};
    const auto brace = [&](int number, const std::string& size, const Vec& dir, double x, double angle) {
        const Vec from = {x - dir[0] / std::sin(angle) * chord->h / 2.0, 0, 0};
        const Vec up = {-dir[1], dir[0], 0};
        JointPart out = piece(beamName(j.braceKind, size) + " brace " + std::to_string(number));
        barOn(out.part, j.braceKind, size, from, dir, up, chord->h / 2.0 / std::sin(angle) + stub, "Brace");
        trimBy(out.part, *chord, {-half, 0, 0}, {1, 0, 0}, {0, 1, 0}, 2.0 * half, "Trimmed to the chord");
        if (number == 2 && pair && j.gap < 0.0) trimBy(out.part, *one, {x1 - d1[0] / std::sin(a1) * chord->h / 2.0, 0, 0}, d1, {-d1[1], d1[0], 0}, 2.0 * stub, "Trimmed to the other brace");
        out.places = {Transform{}};
        model.parts.push_back(std::move(out));
    };
    brace(1, j.brace1, d1, x1, a1);
    if (pair) brace(2, j.brace2, d2, x2, a2);
    if (crossed) brace(2, j.brace1, minus(d1), 0.0, a1);
    JointView front = seen("front");
    const double face = chord->h / 2.0;
    const auto point = [&](double x, const Vec& d, double r) { return Vec{x + d[0] * r, face + d[1] * r, 0}; };
    front.axes.push_back({Vec{-half, 0, 0}, Vec{half, 0, 0}});
    front.axes.push_back({point(x1, d1, -face / std::sin(a1)), point(x1, d1, stub)});
    front.angles.push_back({{point(x1, d1, 0), point(x1, d1, stub)}, {Vec{x1, face, 0}, Vec{-half, face, 0}}, plus({x1, face, 0}, unit(plus(d1, {-1, 0, 0})), 0.85 * stub)});
    if (pair) {
        front.axes.push_back({point(x2, d2, -face / std::sin(a2)), point(x2, d2, stub)});
        front.angles.push_back({{point(x2, d2, 0), point(x2, d2, stub)}, {Vec{x2, face, 0}, Vec{half, face, 0}}, plus({x2, face, 0}, unit(plus(d2, {1, 0, 0})), 0.85 * stub)});
        front.dimensions.push_back({false, {{x1 - foot1 / 2.0, face, 0}, {x1 + foot1 / 2.0, face, 0}, {x2 - foot2 / 2.0, face, 0}, {x2 + foot2 / 2.0, face, 0}}, 0, true});
        front.welds.push_back({{x2 + foot2 / 2.0, face, 0}, fillet(j.weld), {}, true, {18.0, 14.0}});
    }
    front.welds.push_back({{x1 - foot1 / 2.0, face, 0}, fillet(j.weld), {}, true, {-18.0, 14.0}});
    front.axes.push_back({Vec3d{x1, face, 0}, Vec3d{-half, face, 0}});
    if (pair) front.axes.push_back({Vec3d{x2, face, 0}, Vec3d{half, face, 0}});
    front.dimensions.push_back({true, {{half, -face, 0}, {half, face, 0}}, 0, false});
    JointView side = seen("right");
    side.dimensions.push_back({false, {{half, 0, -chord->b / 2.0}, {half, 0, chord->b / 2.0}}, 0, true});
    model.views = {front, side, seen("isometric")};
    model.notes = {"the welds round the braces are on the drawing, not modelled: a" + text(j.weld)};
    return model;
}

std::optional<JointModel> trussModel(const TubeTruss& g, std::string* error) {
    const auto c = checkTruss(g);
    const auto top = tubeSize(g.topKind, g.top), bottom = tubeSize(g.bottomKind, g.bottom), web = tubeSize(g.webKind, g.web);
    if (!c || !top || !bottom || !web) return refuse<JointModel>(error, "the check refuses it");
    JointModel model;
    model.name = "Truss " + text(g.span / 1000.0) + " m";
    model.large = true;
    const double mid = g.span / 2.0, slope = std::atan2(g.rise, mid), out = 100.0, tp = 15.0;
    const auto topAt = [&](double x) { return g.height + g.rise * (1.0 - std::fabs(x - mid) / mid); };
    const Transform round = Transform::translation(g.span, 0, 0) * Transform::rotation(0, 1, 0, kPi);
    const std::string topName = beamName(g.topKind, g.top), bottomName = beamName(g.bottomKind, g.bottom), webName = beamName(g.webKind, g.web);
    // --- The chords -----------------------------------------------------------------------------------------
    JointPart upper = piece(topName + " top chord"), lower = piece(bottomName + " bottom chord");
    const Vec along1 = {std::cos(slope), std::sin(slope), 0}, over = {-std::sin(slope), std::cos(slope), 0};
    const bool level1 = g.rise <= 1e-6;
    const Vec start = plus({0, topAt(0.0), 0}, along1, -out);
    barOn(upper.part, g.topKind, g.top, start, along1, over, level1 ? g.span + 2.0 * out : mid / std::cos(slope) + out + top->h * std::tan(slope), "Chord");
    if (!level1) trim(upper.part, {mid, topAt(mid), 0}, {1, 0, 0}, 4.0 * top->h, "Mitre");
    // The plate it hangs on, square to it, with four holes.
    const auto endPlate = [&](const Vec& at0, const Vec& x, const Vec& y) {
        Sketch plate = at(at0, x, y);
        const double w = top->b / 2.0 + 60.0, h = top->h / 2.0 + 60.0;
        rectangle(plate, -w, -h, w, h);
        for (const double u : {-1.0, 1.0})
            for (const double v : {-1.0, 1.0}) plate.circles.push_back({{u * (w - 30.0), v * (h - 30.0)}, 9.0});
        extrude(upper.part, std::move(plate), tp, "End plate");
    };
    endPlate(start, cross(over, minus(along1)), over);
    if (level1) endPlate({g.span + out, topAt(0.0), 0}, {0, 0, -1}, {0, 1, 0});
    upper.places = level1 ? std::vector<Transform>{Transform{}} : std::vector<Transform>{Transform{}, round};
    forWorkshop(upper, "front", g.grade);
    const double pitch = g.span / g.panels, reach = 0.35 * pitch;
    barOn(lower.part, g.bottomKind, g.bottom, {pitch / 2.0 - reach, 0, 0}, {1, 0, 0}, {0, 1, 0}, g.span - pitch + 2.0 * reach, "Chord");
    lower.places = {Transform{}};
    forWorkshop(lower, "front", g.grade);
    model.parts = {upper, lower};
    // --- What is between them: each from its place on the bottom chord's face to that on the top one's ----------
    std::map<std::string, std::size_t> known;
    std::vector<JointPart> bars;
    int number = 0;
    double throat = 0.0;
    for (const TrussNodeCheck& each : c->joints) throat = std::max(throat, each.joint.weld);
    for (const TrussBar& bar : c->bars) {
        if (bar.role != "diagonal" && bar.role != "post") continue;
        const auto node = [&](int i) { return c->nodes[static_cast<std::size_t>(i)]; };
        FrameNode low = node(bar.a), high = node(bar.b);
        if (low.y > high.y) std::swap(low, high);
        const bool post = bar.role == "post";
        const double way = high.x > low.x ? 1.0 : -1.0;          // from the bottom up
        const Vec topWay = high.x < mid - 1e-6 || (std::fabs(high.x - mid) < 1e-6 && way > 0.0) ? along1 : Vec{along1[0], -along1[1], 0};
        const Vec axis0 = unit({high.x - low.x, high.y - low.y, 0});
        // How far along each chord's face its foot is moved off the node.
        const auto offset = [&](const TubeSize& chord, const Vec& chordWay, bool single) {
            const double cos = std::fabs(dot(axis0, chordWay)), sin = std::sqrt(1.0 - cos * cos);
            if (post) return 0.0;
            const double foot = web->h / sin;
            if (single) return std::max(chord.h / 2.0 * cos / sin, 0.0);
            return g.posts ? web->h / 2.0 + g.gap + foot / 2.0 : (g.gap + foot) / 2.0;
        };
        const bool endNode = high.x < 1e-6 || high.x > g.span - 1e-6;
        const double s0 = offset(*bottom, {1, 0, 0}, false) * way, s1 = offset(*top, topWay, endNode) * -way;
        const Vec foot0 = {low.x + s0, bottom->h / 2.0, 0};
        const Vec under = {-topWay[1], topWay[0], 0};
        Vec foot1 = plus(plus({high.x, high.y, 0}, topWay, s1), under, -top->h / 2.0);
        if (post) foot1 = {high.x, high.y - top->h / 2.0 / std::cos(slope), 0};
        const Vec dir = unit({foot1[0] - foot0[0], foot1[1] - foot0[1], 0});
        const double more0 = bottom->h / 2.0 / std::max(dir[1], 0.2), more1 = top->h / 2.0 / std::max(std::fabs(dot(dir, under)), 0.2);
        const double clear = lengthOf({foot1[0] - foot0[0], foot1[1] - foot0[1], 0});
        const Vec up = way > 0.0 ? Vec{-dir[1], dir[0], 0} : Vec{dir[1], -dir[0], 0};
        char key[96];
        std::snprintf(key, sizeof key, "%.1f %.4f %.4f", clear, dir[1], std::fabs(dot(dir, topWay)) * (post ? 0.0 : 1.0));
        const Vec from = plus(foot0, dir, -more0);
        const Transform place = placedBy(cross(up, dir), up, dir, from);
        if (const auto found = known.find(key); found != known.end()) {
            bars[found->second].places.push_back(place);
            continue;
        }
        JointPart made = piece(webName + (post ? " post " : " diagonal ") + std::to_string(++number));
        barOn(made.part, g.webKind, g.web, from, dir, up, more0 + clear + more1, post ? "Post" : "Diagonal");
        trimBy(made.part, *bottom, {foot0[0] - 600.0, 0, 0}, {1, 0, 0}, {0, 1, 0}, 1200.0, "Trimmed to the chord");
        if (post && !level1 && std::fabs(high.x - mid) < 1e-6) {
            // At the ridge both halves of the chord.
            trimBy(made.part, *top, plus({mid, topAt(mid), 0}, along1, -600.0), along1, over, 600.0, "Trimmed to the chord");
            trimBy(made.part, *top, plus({mid, topAt(mid), 0}, {-along1[0], along1[1], 0}, -600.0), {-along1[0], along1[1], 0}, {-over[0], over[1], 0}, 600.0, "Trimmed to the chord");
        } else {
            trimBy(made.part, *top, plus({high.x, high.y, 0}, topWay, -600.0), topWay, under, 1200.0, "Trimmed to the chord");
        }
        forWorkshop(made, "right", g.grade);
        known[key] = bars.size();
        bars.push_back(ownFrame(made, place));
    }
    model.parts.insert(model.parts.end(), bars.begin(), bars.end());
    JointView front = seen("front");
    std::vector<Vec3d> nodes;
    for (int i = 0; i <= g.panels; ++i) nodes.push_back({pitch * i, topAt(pitch * i), 0});
    front.dimensions.push_back({false, nodes, 0, false});
    front.dimensions.push_back({false, {{0, topAt(0), 0}, {g.span, topAt(0), 0}}, 1, false});
    front.dimensions.push_back({true, {{pitch / 2.0, 0, 0}, {0, g.height, 0}}, 0, true});
    if (!level1) front.dimensions.push_back({true, {{pitch / 2.0, 0, 0}, {mid, topAt(mid), 0}}, 1, true});
    for (const TrussBar& bar : c->bars) {
        const FrameNode &a = c->nodes[static_cast<std::size_t>(bar.a)], &b = c->nodes[static_cast<std::size_t>(bar.b)];
        front.axes.push_back({Vec3d{a.x, a.y, 0}, Vec3d{b.x, b.y, 0}});
    }
    JointView detail = seen("front");
    detail.about = {pitch / 2.0, 0, 0};
    detail.radius = std::max(2.2 * std::max(bottom->h, web->h), 180.0);
    detail.denominator = 10.0;
    detail.welds.push_back({{pitch / 2.0 - g.gap / 2.0 - web->h / std::sin(std::atan2(g.height, pitch / 2.0)) + (g.posts ? -web->h / 2.0 - g.gap / 2.0 : 0.0), bottom->h / 2.0, 0}, fillet(throat), {}, true, {-16.0, 14.0}});
    model.views = {front, seen("isometric"), detail};
    model.notes = {"the welds round the diagonals are on the drawing, not modelled", "the truss ends in plates for bolting to the columns: their bolts are to be checked"};
    return model;
}

// --- The crane's runway ----------------------------------------------------------------------------------------

std::optional<JointModel> runwayModel(const CraneRunway& r, std::string* error) {
    const auto c = checkRunway(r);
    const auto g = rolledDimensions(r.kind, r.size), b = rolledDimensions(r.bracketKind, r.bracketSize), col = rolledDimensions(r.columnKind, r.columnSize);
    if (!c || !g || !b || !col) return refuse<JointModel>(error, "the check refuses it");
    JointModel model;
    const std::string girderName = beamName(r.kind, r.size), columnName = beamName(r.columnKind, r.columnSize);
    model.name = "Crane runway " + girderName;
    model.large = true;
    const std::string bolt = "M20";
    const BoltSize* size = boltOf(bolt);
    // Y = 0 on the bracket; the column's axis at X = 0; the girder along Z.
    const double face = col->h / 2.0, reach = r.off + std::max(g->b / 2.0, 60.0) + 20.0, gauge = std::max(g->tw / 2.0 + g->r + 24.0, g->b / 4.0), over = 5.0 + 45.0;
    if (reach - face < 50.0 || gauge + 25.0 > g->b / 2.0 || b->b / 2.0 < over + 25.0) return refuse<JointModel>(error, "the check refuses it");
    JointPart column = piece(columnName + " column with bracket");
    const double below = b->h + 700.0, above = g->h + 500.0;
    barOn(column.part, r.columnKind, r.columnSize, {0, -below, 0}, {0, 1, 0}, {1, 0, 0}, below + above, "Column");
    barOn(column.part, r.bracketKind, r.bracketSize, {face, -b->h / 2.0, 0}, {1, 0, 0}, {0, 1, 0}, reach - face, "Bracket");
    {
        // The girder's bolts, whichever side it comes from.
        Sketch holes = at({0, 0, 0}, {0, 0, 1}, {1, 0, 0});
        for (const double z : {-over, over})
            for (const double x : {-gauge, gauge}) holes.circles.push_back({{z, r.off + x}, size->d0 / 2.0});
        feature(column.part, FeatureType::Cut, std::move(holes), b->tf, "Bolt holes");
        // Under the girder's web the bracket's own web is stiffened; in the column at its flanges.
        const double t = std::max(std::ceil(b->tf / 5.0) * 5.0, 10.0), inner = b->h - 2.0 * b->tf;
        for (const double side : {-1.0, 1.0}) {
            Sketch rib = at({r.off - t / 2.0, -b->tf - inner, 0}, {0, 1, 0}, {0, 0, 1});
            const double z0 = side * b->tw / 2.0, z1 = side * (b->b / 2.0 - 2.0), snip = b->r + 2.0;
            outline(rib, {{0, z0 + side * snip}, {0, z1}, {inner, z1}, {inner, z0 + side * snip}, {inner - snip, z0}, {snip, z0}});
            extrude(column.part, std::move(rib), t, "Bracket stiffener");
            for (const double y : {-b->tf / 2.0, -b->h + b->tf / 2.0}) {
                Sketch plate = at({0, y - t / 2.0, 0}, {0, 0, 1}, {1, 0, 0});
                const double x = col->h / 2.0 - col->tf, w0 = side * col->tw / 2.0, w1 = side * (col->b / 2.0 - 2.0), cut = col->r + 2.0;
                outline(plate, {{w0, -x + cut}, {w0 + side * cut, -x}, {w1, -x}, {w1, x}, {w0 + side * cut, x}, {w0, x - cut}});
                extrude(column.part, std::move(plate), t, "Column stiffener");
            }
        }
        // The bracket's welds, on its own section's outline.
        Document welds(DocumentType::Part, "welds");
        weldSection(welds, *b, r.bracketFlange, r.bracketWeb, r.bracketKind != ToolboxKind::IBeamN);
        graft(column.part, welds, placedBy({0, 0, -1}, {0, 1, 0}, {1, 0, 0}, {face, -b->h / 2.0, 0}), {});
    }
    // Under the top flange, between the girders' end stiffeners, to the column's face.
    const double hold = g->h - g->tf - c->holdPlate, reachHold = r.off - gauge + 1.6 * size->d0, halfHold = c->holdWide / 2.0;
    const bool stiffened = halfHold > 85.0;
    if (stiffened) return refuse<JointModel>(error, "the check refuses it");
    {
        Sketch plate = at({0, hold, 0}, {0, 0, 1}, {1, 0, 0});
        rectangle(plate, -halfHold, face, halfHold, std::min(reachHold, r.off - g->tw / 2.0 - g->r - 2.0));
        const double x = r.off - gauge, r0 = size->d0 / 2.0, run = 10.0;      // long holes along the girder
        for (const double z : {-over, over}) {
            plate.lines.push_back({{z - run, x - r0}, {z + run, x - r0}});
            plate.arcs.push_back({{z + run, x}, {z + run, x - r0}, {z + run, x + r0}});
            plate.lines.push_back({{z + run, x + r0}, {z - run, x + r0}});
            plate.arcs.push_back({{z - run, x}, {z - run, x + r0}, {z - run, x - r0}});
        }
        extrude(column.part, std::move(plate), c->holdPlate, "Holder plate");
        const double leg = 4.0 * std::sqrt(2.0);
        for (const double side : {1.0, -1.0}) {
            Sketch weld = at({face, side > 0.0 ? hold + c->holdPlate : hold, -halfHold}, {1, 0, 0}, {0, 1, 0});
            outline(weld, {{0, 0}, {leg, 0}, {0, side * leg}});
            extrude(column.part, std::move(weld), 2.0 * halfHold, "Weld");
        }
    }
    column.places = {Transform{}, Transform::translation(0, 0, r.span)};
    JointPart girder = piece(girderName + " runway girder");
    const double gap = 5.0, L = r.span - 2.0 * gap;
    barOn(girder.part, r.kind, r.size, {r.off, g->h / 2.0, gap}, {0, 0, 1}, {0, 1, 0}, L, "Girder");
    {
        Sketch holes = at({0, g->tf, 0}, {0, 0, 1}, {1, 0, 0});
        for (const double z : {over, r.span - over})
            for (const double x : {-gauge, gauge}) holes.circles.push_back({{z, r.off + x}, size->d0 / 2.0});
        feature(girder.part, FeatureType::Cut, std::move(holes), g->tf, "Bolt holes");
        Sketch top = at({0, g->h, 0}, {0, 0, 1}, {1, 0, 0});
        for (const double z : {over, r.span - over}) top.circles.push_back({{z, r.off - gauge}, size->d0 / 2.0});
        feature(girder.part, FeatureType::Cut, std::move(top), g->tf, "Bolt holes");
        const double t = 12.0, inner = g->h - 2.0 * g->tf, snip = g->r + 2.0;
        for (const double z : {gap + 95.0, r.span - gap - 95.0 - t})
            for (const double side : {-1.0, 1.0}) {
                Sketch rib = at({r.off, g->tf, z}, {1, 0, 0}, {0, 1, 0});
                const double x0 = side * g->tw / 2.0, x1 = side * (g->b / 2.0 - 2.0);
                outline(rib, {{x0 + side * snip, 0}, {x1, 0}, {x1, inner}, {x0 + side * snip, inner}, {x0, inner - snip}, {x0, snip}});
                extrude(girder.part, std::move(rib), t, "End stiffener");
            }
    }
    girder.places = {Transform{}};
    forWorkshop(girder, "right", r.grade);
    forWorkshop(column, "front", r.grade);
    JointPart rail = piece("Crane rail " + text(r.railWidth) + " x " + text(r.railHeight));
    Sketch block = at({r.off, g->h, gap}, {1, 0, 0}, {0, 1, 0});
    rectangle(block, -r.railWidth / 2.0, 0, r.railWidth / 2.0, r.railHeight);
    extrude(rail.part, std::move(block), L, "Rail");
    rail.places = {Transform{}};
    forWorkshop(rail, "right", r.grade);
    model.parts = {column, girder, rail};
    BoltSet bolts(bolt, "8.8");
    for (const double z : {over, r.span - over})
        for (const double x : {-gauge, gauge}) bolts.add({r.off + x, g->tf, z}, {0, 1, 0}, g->tf + b->tf);
    for (const double z : {over, r.span - over}) bolts.add({r.off - gauge, g->h, z}, {0, 1, 0}, g->tf + c->holdPlate);
    bolted(model, std::move(bolts));
    JointView front = seen("front"), side = seen("right");
    const double z = r.span + col->b / 2.0;
    front.dimensions.push_back({false, {{0, -below, z}, {r.off, 0, z}}, 0, true});
    front.dimensions.push_back({true, {{r.off, -b->h, z}, {r.off, 0, z}, {r.off, g->h, z}, {r.off, g->h + r.railHeight, z}}, 0, false});
    front.welds.push_back({{face, r.bracketFlange * std::sqrt(2.0) / 2.0, z}, fillet(r.bracketFlange), fillet(r.bracketFlange), false, {-20.0, 26.0}});
    side.dimensions.push_back({false, {{r.off, 0, 0}, {r.off, 0, r.span}}, 0, true});
    model.views = {front, side, seen("isometric")};
    return model;
}

// --- A beam on a concrete wall ------------------------------------------------------------------------------------

std::optional<JointModel> wallPlateModel(const WallPlate& p, std::string* error) {
    const auto c = checkWallPlate(p);
    const BoltSize* anchor = boltOf(p.anchor);
    const Fastener* row = fastenerOf(p.anchor);
    if (!c || anchor == nullptr || row == nullptr) return refuse<JointModel>(error, "the check refuses it");
    auto fin = finPlateModel(finOf(p), 0.0, error);
    if (!fin) return std::nullopt;
    JointModel model = std::move(*fin);
    model.notes.clear();
    model.name = "Beam on a wall " + beamName(p.beamKind, p.beamSize);
    const double H = c->height, head = p.head > 0.0 ? p.head : 1.7 * anchor->d, thick = 0.7 * anchor->d;
    std::vector<Point2> holes;                     // x, y: the fin stands beside the beam's axis, the plate round the fin
    const auto beam = rolledDimensions(p.beamKind, p.beamSize);
    const double middle = beam->tw / 2.0 + p.fin / 2.0;
    for (int i = 0; i < p.rows; ++i)
        for (const double side : {-0.5, 0.5}) holes.push_back({middle + side * p.gauge, ((p.rows - 1) / 2.0 - i) * p.pitch});
    const auto drilled = [&](double z, double across) {
        Sketch out = at({0, 0, z}, {1, 0, 0}, {0, 1, 0});
        if (across > 0.0)
            for (const Point2& each : holes) out.circles.push_back({each, across / 2.0});
        return out;
    };
    JointPart plate = piece("Wall plate " + text(p.width) + " x " + text(H) + " x " + text(p.tp));
    Sketch body = drilled(-p.tp, anchor->d0);
    rectangle(body, middle - p.width / 2.0, -H / 2.0, middle + p.width / 2.0, H / 2.0);
    extrude(plate.part, std::move(body), p.tp, "Loose plate");
    plate.places = {Transform{}};
    plate.plateFrom = "front";
    plate.grade = p.grade;
    model.parts.push_back(std::move(plate));
    JointPart wall = piece("Concrete wall");
    Appearance look;
    look.material = "concrete";
    wall.part.setAppearance(look);
    const double w = p.side > 0.0 ? p.gauge / 2.0 + p.side : p.width / 2.0 + 300.0, low = p.below > 0.0 ? (p.rows - 1) * p.pitch / 2.0 + p.below : H / 2.0 + 300.0;
    Sketch block = at({0, 0, -p.tp - p.wall}, {1, 0, 0}, {0, 1, 0});
    rectangle(block, middle - w, -low, middle + w, H / 2.0 + 300.0);
    extrude(wall.part, std::move(block), p.wall, "Concrete");
    feature(wall.part, FeatureType::Cut, drilled(-p.tp, anchor->d), p.hef, "Anchor rods");
    feature(wall.part, FeatureType::Cut, drilled(-p.tp - p.hef, head), thick, "Anchor heads");
    wall.places = {Transform{}};
    model.parts.push_back(std::move(wall));
    const double out = std::ceil((p.tp + row->washer + row->nut + 3.0 * row->pitch) / 5.0) * 5.0;
    const std::string anchorName = "Anchor " + p.anchor + " x " + text(out + p.hef + thick) + " - " + p.anchorClass;
    JointPart rod = piece(anchorName);
    Sketch shank = level(-p.hef);
    shank.circles.push_back({{0, 0}, anchor->d / 2.0});
    extrude(rod.part, std::move(shank), out + p.hef, "Anchor rod");
    Sketch end = level(-p.hef - thick);
    end.circles.push_back({{0, 0}, head / 2.0});
    extrude(rod.part, std::move(end), thick, "Head");
    JointPart nut = nutPart(*anchor, *row), washer = washerPart(*anchor, *row);
    for (const Point2& each : holes) {
        rod.places.push_back(along({each.x, each.y, -p.tp}, {0, 0, 1}));
        washer.places.push_back(along({each.x, each.y, 0}, {0, 0, 1}));
        nut.places.push_back(along({each.x, each.y, row->washer}, {0, 0, 1}));
    }
    put(model, {rod, nut, washer}, {Transform{}});
    // The plate as it is seen from the beam's side.
    JointView face = seen("front");
    std::vector<Vec3d> up = {{middle - p.width / 2.0, H / 2.0, 0}}, across = {{middle - p.width / 2.0, -H / 2.0, 0}, {holes[0].x, -H / 2.0, 0}, {holes[1].x, -H / 2.0, 0}, {middle + p.width / 2.0, -H / 2.0, 0}};
    for (int i = 0; i < p.rows; ++i) up.push_back({middle - p.width / 2.0, holes[static_cast<std::size_t>(2 * i)].y, 0});
    up.push_back({middle - p.width / 2.0, -H / 2.0, 0});
    face.dimensions.push_back({true, up, 0, true, true});
    face.dimensions.push_back({false, across, 0, true, true});
    model.views.front().dimensions.push_back({false, {{0, -low, -p.tp - p.wall}, {0, -low, -p.tp}}, 2, true});
    model.views.front().dimensions.push_back({false, {{0, -low, -p.tp - p.hef}, {0, -low, -p.tp}}, 1, true});
    model.views.front().hiddenLines = true;
    model.views = {model.views.front(), face, seen("isometric")};
    model.notes = {"the wall is a block round the plate; its reinforcement is not modelled"};
    return model;
}

// --- Railings and gratings -----------------------------------------------------------------------------------------------

namespace {

constexpr double kPostPlate = 8.0, kTongue = 12.0;   // mm

// A railing over a beam: along 'dir' from 'from' on the line people walk on, its posts hung on plates
// between the beam's flange tips.
struct Railing {
    Vec from{}, dir{1, 0, 0}, out{0, 0, 1};   // unit; out: level, off the way
    double length = 0.0;
    double face = 0.0;                        // from the line to the beam's outer flange tips
    double axis = 0.0, depth = 0.0;           // the beam's axis off the line, square to it (+ up); its height
    std::vector<double> posts;                // mm along it
    double height = 1100.0;
    ToolboxKind postKind = ToolboxKind::RoundTube;
    std::string post = "42.4 x 3.2", rail = "42.4 x 3.2";
    double before = 0.0, after = 0.0;         // of the handrail past the line's ends
    std::string grade = "S235";
    double kneeShort = 0.0;                   // the knee rail shorter than that at both ends
    std::optional<Vec> mitreStart, mitreEnd;  // outward normals of the handrail's cuts there
};
double railingOff(const Railing& r) { return r.face + kPostPlate + kTongue / 2.0; }

// 'beam' gets the post plates (in the world's coordinates, through 'into').
void placeRailing(JointModel& model, Document& beam, const Transform& into, const Railing& r, const std::string& side) {
    const auto post = tubeSize(r.postKind, r.post), rail = tubeSize(ToolboxKind::RoundTube, r.rail);
    const Vec up = {0, 1, 0};
    const Vec level1 = unit({r.dir[0], 0, r.dir[2]});
    const double sin = r.dir[1], cos = std::sqrt(1.0 - sin * sin);
    const Vec n = {-level1[0] * sin, cos, -level1[2] * sin};       // square to the beam, up
    const double apart = std::max(r.depth - 80.0, 50.0), off = railingOff(r);
    const BoltSize* m12 = boltOf("M12");
    BoltSet bolts("M12", "8.8");
    // The handrail's axis over the line: its top at 'height'.
    const double railAt = r.height - rail->h / 2.0 / cos, kneeAt = r.height / 2.0;
    const Vec railFrom = plus(plus(r.from, up, railAt), r.out, off);
    for (const double s : r.posts) {
        const Vec on = plus(r.from, r.dir, s);
        const Vec axis = plus(on, up, r.axis / cos);             // the beam's axis under the post
        // The plate on the flange tips.
        Document own(DocumentType::Part, "plate");
        const bool right = dot(cross(r.dir, n), r.out) > 0.0;
        Sketch plate = right ? at(plus(axis, r.out, r.face), r.dir, n) : at(plus(axis, r.out, r.face), n, r.dir);
        const double w = 50.0 + apart / 2.0 * std::fabs(sin), h = r.depth / 2.0;
        if (right) rectangle(plate, -w, -h, w, h);
        else rectangle(plate, -h, -w, h, w);
        for (const double y : {-0.5, 0.5}) {
            const double a = y * apart * sin, b = y * apart * cos;
            plate.circles.push_back({right ? Point2{a, b} : Point2{b, a}, m12->d0 / 2.0});
        }
        extrude(own, std::move(plate), kPostPlate, "Post plate");
        graft(beam, own, into, {});
        // The post: its own Y up from the line, X outwards.
        const Transform place = placedBy(r.out, up, cross(r.out, up), on);
        const Vec localDir = {0, sin, dot(r.dir, cross(r.out, up))};
        const double beamTop = (r.axis + r.depth / 2.0) / cos + std::fabs(sin / cos) * post->h / 2.0 + 10.0, foot = r.axis / cos - apart / 2.0 - 25.0;
        const std::string name = "Railing post " + beamName(r.postKind, r.post) + " x " + text(std::round(railAt - beamTop)) + " - " + text(r.depth) + (std::fabs(sin) > 1e-6 ? " " + side : std::string());
        JointPart made = piece(name);
        const Vec onAxis = {off, beamTop, 0};
        if (post->round) barOn(made.part, r.postKind, r.post, onAxis, up, {1, 0, 0}, railAt - beamTop, "Post");
        else barOn(made.part, r.postKind, r.post, onAxis, up, {1, 0, 0}, railAt - beamTop, "Post");
        trimBy(made.part, *rail, plus({off, railAt, 0}, localDir, -300.0), localDir, {1, 0, 0}, 600.0, "Trimmed to the handrail");
        Sketch tongue = at({off + kTongue / 2.0, 0, 0}, {0, 0, 1}, {0, 1, 0});     // grows inwards
        rectangle(tongue, -25.0, foot, 25.0, beamTop);
        for (const double y : {-0.5, 0.5}) tongue.circles.push_back({{0.0, r.axis / cos + y * apart}, m12->d0 / 2.0});
        extrude(made.part, std::move(tongue), kTongue, "Post plate");
        made.places = {place};
        forWorkshop(made, "front", r.grade);
        put(model, {made}, {Transform{}});
        for (const double y : {-0.5, 0.5}) bolts.add(plus(plus(axis, up, y * apart), r.out, r.face + kPostPlate + kTongue), r.out, kPostPlate + kTongue);
    }
    bolted(model, std::move(bolts));
    const auto bar = [&](const std::string& size, const Vec& from, const std::string& what, double shorter) {
        const double start = r.mitreStart ? 100.0 : r.before - shorter, end = r.mitreEnd ? 100.0 : r.after - shorter, L = start + r.length + end;
        JointPart made = piece("x");
        const Vec at0 = plus(from, r.dir, -start);
        barOn(made.part, ToolboxKind::RoundTube, size, at0, r.dir, r.out, L, "Handrail");
        if (r.mitreStart) trim(made.part, from, *r.mitreStart, 400.0, "Mitre");
        if (r.mitreEnd) trim(made.part, plus(from, r.dir, r.length), *r.mitreEnd, 400.0, "Mitre");
        made.name = beamName(ToolboxKind::RoundTube, size) + what + text(std::round(L - (r.mitreStart ? 100.0 : 0.0) - (r.mitreEnd ? 100.0 : 0.0)));
        // A round bar is the same on both sides: put in coordinates of its own, along Z.
        const Transform place = placedBy(cross(n, r.dir), n, r.dir, at0);
        JointPart own = ownFrame(made, place);
        own.part.setName(own.name);
        forWorkshop(own, "right", r.grade);
        put(model, {own}, {Transform{}});
    };
    bar(r.rail, railFrom, " handrail ", 0.0);
    const std::string knee = tubeSize(ToolboxKind::RoundTube, "26.9 x 2.6") ? "26.9 x 2.6" : r.rail;
    const auto small = tubeSize(ToolboxKind::RoundTube, knee);
    bar(knee, plus(plus(r.from, up, kneeAt), r.out, off - post->h / 2.0 - small->h / 2.0), " knee rail ", r.kneeShort);
}

// A piece of grating: its bars along X from 0 to 'span', 'wide' along Z, its top on Y = 0; with end
// plates and their holes where it is a tread.
JointPart gratingPart(const std::string& name, double span, double wide, double high, double thick, double pitch, double endPlate, double plateHigh, const std::vector<Point2>& holes, double rods) {
    JointPart out = piece(name);
    const double x0 = endPlate, x1 = span - endPlate;
    Sketch bars = at({x0, 0, 0}, {0, 1, 0}, {0, 0, 1});
    const int count = std::max(1, static_cast<int>(std::floor((wide - thick) / pitch + 1e-6)));
    const double step = (wide - thick) / count;
    for (int i = 0; i <= count; ++i) rectangle(bars, -high, i * step, 0, i * step + thick);
    extrude(out.part, std::move(bars), x1 - x0, "Bearing bars");
    // The rods across them, level with the top.
    Sketch cross1 = at({0, 0, 0}, {1, 0, 0}, {0, 1, 0});
    const int lines = std::max(1, static_cast<int>((x1 - x0) / rods));
    for (int i = 0; i <= lines; ++i) {
        const double x = x0 + (x1 - x0 - 6.0) * i / lines;
        rectangle(cross1, x, -6.0, x + 6.0, 0.0);
    }
    extrude(out.part, std::move(cross1), wide, "Cross rods");
    if (endPlate > 0.0) {
        for (const double x : {0.0, span - endPlate}) {
            Sketch plate = at({x, 0, 0}, {0, 1, 0}, {0, 0, 1});
            rectangle(plate, -plateHigh, 0, 0, wide);
            for (const Point2& each : holes) plate.circles.push_back({{each.y, each.x}, 7.0});
            extrude(out.part, std::move(plate), endPlate, "End plate");
        }
    }
    return out;
}

}  // namespace

std::optional<JointModel> stairsModel(const SteelStairs& s, std::string* error) {
    const auto c = checkStairs(s);
    if (!c) return refuse<JointModel>(error, "the check refuses it");
    const auto d = rolledDimensions(s.kind, s.size);
    const auto t = tubeSize(s.kind, s.size);
    if (!d && !t) return refuse<JointModel>(error, "the profile is unknown");
    const bool channel = s.kind == ToolboxKind::Channel || s.kind == ToolboxKind::ChannelN;
    const double h = d ? d->h : t->h, b = d ? d->b : t->b;
    JointModel model;
    model.name = "Stairs " + text(std::round(s.rise)) + " x " + text(std::round(s.width)) + " mm";
    model.large = true;
    // Z the way up, Y up, X = 0 in the middle. The line through the nosings: Y = r at Z = 0.
    const double r = c->riser, g = c->going, half = s.width / 2.0, a = std::atan2(r, g), sin = std::sin(a), cos = std::cos(a), top = 20.0;
    const double run = (c->steps - 1) * g, offAxis = top - h / 2.0;
    const Vec knee = {0, s.rise, run}, dir = {0, sin, cos}, n = {0, cos, -sin}, mitre = unit(plus(dir, {0, 0, 1}));
    const bool landing = s.landing > 100.0;
    const std::string profile = beamName(s.kind, s.size);
    const double fixed = boltOf(c->fixing)->d0 / 2.0;
    const double foot = 10.0, end = run + (landing ? s.landing : 0.0);
    // --- The holes for the treads' bolts: in the web, clear of its radii ---------------------------------
    const double deep = g + 20.0, down = s.barHeight + 18.0, clear = d ? d->tf + d->r + 14.0 : 0.0;
    const double nearest = std::max(35.0, (clear - top - down * cos) / sin), farthest = std::min(deep - 35.0, (h - top - clear - down * cos) / sin);
    const bool boltedTreads = channel && farthest - nearest >= 36.0;
    std::vector<Point2> treadHoles, landingHoles;                 // {z, y} from the nosing's edge
    if (boltedTreads) treadHoles = {{nearest, -down}, {farthest, -down}};
    // Without a landing the last one ends at the floor's edge: it does not reach under a next one.
    const double lastDeep = landing ? deep : g - 1.0;
    std::vector<Point2> lastHoles = treadHoles;
    if (!landing)
        for (Point2& each : lastHoles) each.x = std::min(each.x, lastDeep - 30.0);
    const auto holesOf = [&](int i) -> const std::vector<Point2>& { return i + 1 == c->steps ? lastHoles : treadHoles; };
    const int panels = landing ? std::max(1, static_cast<int>(std::ceil((s.landing - foot) / 1000.0 - 1e-9))) : 0;
    const double panel = landing ? (s.landing - foot) / panels : 0.0;
    if (boltedTreads && landing) landingHoles = {{60.0, -down}, {panel - 60.0, -down}};
    // --- Stringers, the right one and the left one ----------------------------------------------------------
    std::vector<JointPart> stringers;
    std::vector<Railing> rails;
    std::vector<double> flightPosts, landingPosts;
    {
        const double flight = c->flight, whole = flight + (landing ? s.landing : 0.0);
        const int count = std::max(2, c->railPosts);
        for (int i = 0; i < count; ++i) {
            const double at1 = 60.0 + (whole - 120.0) * i / (count - 1);
            // Clear of the mitre.
            if (at1 <= flight) flightPosts.push_back(std::min(at1, flight - (landing ? 130.0 : 55.0 + std::max(h - 80.0, 50.0) / 2.0 * sin + h / 2.0 * sin / cos)));
            else landingPosts.push_back(std::max(at1 - flight, 130.0));
        }
    }
    for (const double side : {1.0, -1.0}) {
        const std::string which = side > 0.0 ? "right" : "left";
        const double x = side * (channel ? half : half + b / 2.0);
        const Vec under = {x, knee[1] + n[1] * offAxis, knee[2] + n[2] * offAxis};
        const double low = (under[1] + h) / sin;                      // down to under the floor
        JointPart one = piece(profile + " stringer, flight, " + which);
        if (side > 0.0) barOn(one.part, s.kind, s.size, plus(under, dir, -low), dir, n, low + h, "Stringer");
        else barOn(one.part, s.kind, s.size, plus(under, dir, h), minus(dir), n, low + h, "Stringer");
        trim(one.part, {x, foot, 0}, {0, -1, 0}, 3.0 * h + 500.0, "Cut to the floor");
        if (landing) trim(one.part, {x, knee[1], knee[2]}, mitre, 3.0 * h, "Mitre");
        else trim(one.part, {x, knee[1], run - foot}, {0, 0, 1}, 3.0 * h, "Mitre");
        // The foot's plate with two holes, between the flanges.
        const double zc = under[2] - (under[1] - foot) / sin * cos, reach = h / 2.0 / sin;
        const double inner = channel ? half : half, outer = half + b;
        Sketch plate = level(0.0);
        rectangle(plate, zc - reach - 10.0, std::min(side * inner, side * (outer + 10.0)), zc + reach + 10.0, std::max(side * inner, side * (outer + 10.0)));
        if (d)
            for (const double z : {-30.0, 30.0}) plate.circles.push_back({{zc + z, side * (channel ? half + (d->tw + b) / 2.0 + 5.0 : half + b / 2.0 + d->tw / 2.0 + d->r + 12.0)}, fixed});
        extrude(one.part, std::move(plate), foot, "Foot plate");
        // The plate at the top.
        const auto topPlate = [&](Document& part) {
            Sketch last = at({0, s.rise, end - foot}, {1, 0, 0}, {0, 1, 0});
            const double half1 = landing ? h : h / cos;
            rectangle(last, std::min(side * inner, side * outer), top - half1, std::max(side * inner, side * outer), top);
            if (d)
                for (const double y : {-25.0, 25.0}) last.circles.push_back({{side * (channel ? half + (d->tw + b) / 2.0 : half + b / 2.0 + d->tw / 2.0 + d->r + 12.0), top - half1 / 2.0 + y}, fixed});
            extrude(part, std::move(last), foot, "End plate");
        };
        JointPart two = piece(profile + " stringer, landing, " + which);
        if (landing) {
            const Vec on = {x, s.rise + offAxis, run};
            if (side > 0.0) barOn(two.part, s.kind, s.size, plus(on, {0, 0, -1}, h), {0, 0, 1}, {0, 1, 0}, h + s.landing - foot, "Stringer");
            else barOn(two.part, s.kind, s.size, plus(on, {0, 0, 1}, s.landing - foot), {0, 0, -1}, {0, 1, 0}, h + s.landing - foot, "Stringer");
            trim(two.part, {x, knee[1], knee[2]}, minus(mitre), 3.0 * h, "Mitre");
            topPlate(two.part);
        } else {
            topPlate(one.part);
        }
        if (boltedTreads) {
            Sketch holes = at({side > 0.0 ? half + d->tw : -half, 0, 0}, {0, 1, 0}, {0, 0, 1});
            for (int i = 1; i < c->steps; ++i)
                for (const Point2& each : holesOf(i)) holes.circles.push_back({{i * r + each.y, (i - 1) * g + each.x}, 7.0});
            feature(one.part, FeatureType::Cut, std::move(holes), d->tw, "Bolt holes");
            if (landing) {
                Sketch more = at({side > 0.0 ? half + d->tw : -half, 0, 0}, {0, 1, 0}, {0, 0, 1});
                for (int i = 0; i < panels; ++i)
                    for (const Point2& each : landingHoles) more.circles.push_back({{s.rise + each.y, run + i * panel + each.x}, 7.0});
                feature(two.part, FeatureType::Cut, std::move(more), d->tw, "Bolt holes");
            }
        }
        Railing rail;
        rail.from = plus(knee, dir, -c->flight), rail.dir = dir, rail.out = {side, 0, 0};
        rail.length = c->flight, rail.face = half + b, rail.axis = offAxis, rail.depth = h, rail.posts = flightPosts, rail.height = s.railing;
        rail.grade = s.grade, rail.postKind = s.postKind, rail.post = s.postSize, rail.rail = s.railSize;
        if (landing) rail.mitreEnd = mitre;
        else rail.after = 60.0;
        placeRailing(model, one.part, Transform{}, rail, which);
        if (landing) {
            rail.from = knee, rail.dir = {0, 0, 1}, rail.length = s.landing, rail.posts = landingPosts;
            rail.mitreEnd.reset(), rail.mitreStart = minus(mitre);
            placeRailing(model, two.part, Transform{}, rail, which);
            JointPart toe = piece("Toe board 100 x 6 x " + text(std::round(s.landing - 40.0)));
            Sketch board = at({0, 0, 0}, {1, 0, 0}, {0, 1, 0});
            rectangle(board, 0, 0, 6.0, 100.0 - top);
            extrude(toe.part, std::move(board), s.landing - 40.0, "Toe board");
            toe.places = {Transform::translation(side > 0.0 ? half : -half - 6.0, s.rise + top, run + 40.0)};
            forWorkshop(toe, "right", s.grade);
            put(model, {toe}, {Transform{}});
        }
        for (JointPart* each : {&one, &two}) {
            if (each == &two && !landing) continue;
            each->places = {Transform{}};
            forWorkshop(*each, "right", s.grade);
            stringers.push_back(std::move(*each));
        }
    }
    model.parts.insert(model.parts.begin(), stringers.begin(), stringers.end());
    // --- Treads and the landing's grating -----------------------------------------------------------------------
    const double plateHigh = down + 18.0;
    BoltSet bolts("M12", "8.8");
    const auto fix = [&](double y, double z, const std::vector<Point2>& holes) {
        for (const double side : {1.0, -1.0})
            for (const Point2& each : holes) bolts.add({side * (half + d->tw), y + each.y, z + each.x}, {side, 0, 0}, d->tw + 5.0);
    };
    JointPart tread = gratingPart("Tread " + text(std::round(s.width)) + " x " + text(std::round(deep)), s.width, deep, s.barHeight, s.barThick, s.barPitch, 5.0, plateHigh, treadHoles, 230.0);
    JointPart shorter = gratingPart("Tread " + text(std::round(s.width)) + " x " + text(std::round(lastDeep)), s.width, lastDeep, s.barHeight, s.barThick, s.barPitch, 5.0, plateHigh, lastHoles, 230.0);
    for (int i = 1; i < c->steps; ++i) {
        (!landing && i + 1 == c->steps ? shorter : tread).places.push_back(Transform::translation(-half, i * r, (i - 1) * g));
        if (boltedTreads) fix(i * r, (i - 1) * g, holesOf(i));
    }
    forWorkshop(tread, "top", s.grade), forWorkshop(shorter, "top", s.grade);
    put(model, {tread}, {Transform{}});
    if (!shorter.places.empty()) put(model, {shorter}, {Transform{}});
    if (landing) {
        JointPart floor = gratingPart("Landing grating " + text(std::round(s.width)) + " x " + text(std::round(panel - 2.0)), s.width, panel - 2.0, s.barHeight, s.barThick, s.barPitch, 5.0, plateHigh, landingHoles, 230.0);
        for (int i = 0; i < panels; ++i) {
            floor.places.push_back(Transform::translation(-half, s.rise, run + i * panel));
            if (boltedTreads) fix(s.rise, run + i * panel, landingHoles);
        }
        forWorkshop(floor, "top", s.grade);
        put(model, {floor}, {Transform{}});
    }
    if (boltedTreads) bolted(model, std::move(bolts));
    if (d) {
        // Two anchors through each foot plate.
        const BoltSize& size = *boltOf(c->fixing);
        const Fastener& row = *fastenerOf(c->fixing);
        const double above = std::ceil(foot + row.washer + row.nut + 5.0);
        JointPart anchor = piece("Fixing anchor " + c->fixing + " x " + text(c->embedded + above) + " - 5.8");
        Sketch rod = level(-c->embedded);
        rod.circles.push_back({{0.0, 0.0}, size.d / 2.0});
        extrude(anchor.part, std::move(rod), c->embedded + above, "Anchor rod");
        JointPart nuts = nutPart(size, row), washers = washerPart(size, row);
        const double zc = knee[2] + n[2] * offAxis - (knee[1] + n[1] * offAxis - foot) / sin * cos;
        for (const double side : {1.0, -1.0})
            for (const double z : {-30.0, 30.0}) {
                const double x = side * (channel ? half + (d->tw + b) / 2.0 + 5.0 : half + b / 2.0 + d->tw / 2.0 + d->r + 12.0);
                anchor.places.push_back(Transform::translation(x, 0, zc + z)), washers.places.push_back(Transform::translation(x, foot, zc + z)), nuts.places.push_back(Transform::translation(x, foot + row.washer, zc + z));
            }
        put(model, {anchor, nuts, washers}, {Transform{}});
    }
    JointView side = seen("right"), front = seen("back");
    const double out1 = half + b + kPostPlate + kTongue;
    // The line through the nosings, on the floor's level in front of the first one and over the landing.
    side.axes.push_back({Vec3d{out1, 0, 0}, Vec3d{out1, r, 0}});
    side.axes.push_back({Vec3d{out1, r, 0}, Vec3d{out1, s.rise, run}});
    if (landing) side.axes.push_back({Vec3d{out1, s.rise, run}, Vec3d{out1, s.rise, end}});
    side.dimensions.push_back({false, landing ? std::vector<Vec3d>{{out1, 0, 0}, {out1, s.rise, run}, {out1, s.rise, end}} : std::vector<Vec3d>{{out1, 0, 0}, {out1, s.rise, run}}, 0, true});
    side.dimensions.push_back({true, {{out1, 0, 0}, {out1, r, 0}, {out1, s.rise, run}}, 0, true});
    side.dimensions.push_back({true, {{out1, 0, 0}, {out1, s.rise, run}}, 1, true});
    side.angles.push_back({{Vec{out1, r, 0}, Vec{out1, s.rise, run}}, {Vec{out1, r, 0}, Vec{out1, r, 0.5 * run}}, Vec{out1, r + 0.35 * run * std::sin(a / 2.0), 0.35 * run * std::cos(a / 2.0)}});
    side.axes.push_back({Vec3d{out1, r, 0}, Vec3d{out1, r, 0.5 * run}});
    front.dimensions.push_back({false, {{-half, 0, 0}, {half, 0, 0}}, 0, true});
    model.views = {side, front, seen("isometric")};
    model.notes = {"the anchors at the stairs' foot are checked with common values: the approval of those bought decides"};
    if (!boltedTreads) model.notes.push_back("the treads are welded to these stringers: only a channel's web takes their bolts");
    return model;
}

// --- The platform ---------------------------------------------------------------------------------------------------------

std::optional<JointModel> platformModel(const SteelPlatform& p, std::string* error) {
    const auto c = checkPlatform(p);
    const auto m = rolledDimensions(p.mainKind, p.main), js = rolledDimensions(p.joistKind, p.joist), col = rolledDimensions(p.columnKind, p.column);
    if (!c || !m || !js || !col || c->useJoistFin >= 99.0 || c->useMainFin >= 99.0) return refuse<JointModel>(error, "the check refuses it");
    JointModel model;
    model.name = "Platform " + text(p.length / 1000.0) + " x " + text(p.width / 1000.0) + " m";
    model.large = true;
    // X along the main beams from the first columns' axis, Z across with 0 in the middle, Y = 0 the
    // foundations' top; the floor's top at 'height'.
    const double bay = p.length / p.bays, grating = 30.0, under = p.height - grating, half = p.width / 2.0;
    const Vec X = {1, 0, 0}, Y = {0, 1, 0}, Z = {0, 0, 1};
    // --- Columns on their plates --------------------------------------------------------------------------------
    ColumnBase base;
    base.columnKind = p.columnKind, base.columnSize = p.column, base.columnGrade = base.plateGrade = p.grade;
    base.anchor = "M16", base.ea = 45.0, base.tp = 20.0, base.af = 5.0, base.aw = 4.0, base.hef = 150.0;
    base.lp = std::ceil((col->h + 180.0) / 10.0) * 10.0, base.bp = std::ceil((col->b + 80.0) / 10.0) * 10.0, base.wa = std::ceil(col->b / 20.0) * 10.0 + 20.0;
    base.axial = c->columnForce + c->braceMore;
    if (p.foot) base = *p.foot;
    const double onPlate = base.grout + base.tp;
    const auto feet = columnBaseModel(base, 0.0, error);
    if (!feet) return std::nullopt;
    JointPart column = piece(beamName(p.columnKind, p.column) + " column");
    barOn(column.part, p.columnKind, p.column, {0, onPlate, 0}, Y, X, under - onPlate, "Column");
    graft(column.part, feet->parts.front().part, placedBy(Z, X, Y, {0, onPlate, 0}), {"Column"});
    for (int i = 0; i <= p.bays; ++i)
        for (const double side : {-1.0, 1.0}) column.places.push_back(Transform::translation(i * bay, 0, side * half));
    std::vector<JointPart> anchors(std::next(feet->parts.begin()), feet->parts.end());
    const Transform stood = placedBy(Z, Y, minus(X), {0, onPlate, 0});
    // --- The main beams on fins on the columns' flanges ----------------------------------------------------------
    FinPlateJoint mainFin = c->mainFin;
    const double clear = bay - col->h, gap = mainFin.z - mainFin.e2b;
    const auto mainEnd = finPlateModel(mainFin, clear - 2.0 * gap, error);
    if (!mainEnd) return std::nullopt;
    JointPart main = mainEnd->parts.front();
    main.name = beamName(p.mainKind, p.main) + " main beam";
    main.part.setName(main.name);
    main.places.clear();
    forWorkshop(main, "right", p.grade);
    forWorkshop(column, "front", p.grade);
    const Transform other = Transform::translation(0, 0, clear) * Transform::rotation(0, 1, 0, kPi);
    graft(main.part, mainEnd->parts.front().part, other, {"Beam"});
    const double mainAxis = under - m->h / 2.0;
    std::vector<JointPart> mainFixings(std::next(mainEnd->parts.begin()), mainEnd->parts.end());
    std::vector<Transform> mainAt;
    for (int i = 0; i < p.bays; ++i) {
        // Along Z of its own from the column's face; on the far side turned round, so that both are alike.
        mainAt.push_back(placedBy(minus(Z), Y, X, {i * bay + col->h / 2.0, mainAxis, half}));
        mainAt.push_back(placedBy(Z, Y, minus(X), {(i + 1) * bay - col->h / 2.0, mainAxis, -half}));
    }
    main.places = mainAt;
    for (const Transform& each : mainAt) put(model, mainFixings, {each, each * other});
    // --- The joists on the main beams' webs --------------------------------------------------------------------------
    const FinPlateJoint& fin = c->joistFin;
    const double between = p.width - m->tw;
    std::string why;
    const auto joistEnd = finPlateModel(fin, between - 2.0 * (fin.z - fin.e2b), &why);
    if (!joistEnd) return refuse<JointModel>(error, "the joists' joint does not fit the main beam: " + why);
    const auto onGirder = checkFinPlate(fin);
    const double axis = onGirder->girder->first + (fin.bolts - 1) * fin.p1 / 2.0 - js->h / 2.0, joistY = under - (axis + js->h / 2.0);
    const Transform far = Transform::translation(0, 0, between) * Transform::rotation(0, 1, 0, kPi);
    JointPart joist = piece(beamName(p.joistKind, p.joist) + " joist");
    graft(joist.part, joistEnd->parts.front().part, Transform{}, {});
    graft(joist.part, joistEnd->parts.front().part, far, {"Beam"});
    forWorkshop(joist, "right", p.grade);
    std::vector<JointPart> joistFixings;
    for (std::size_t i = 1; i < joistEnd->parts.size(); ++i)
        if (joistEnd->parts[i].name.find(" girder") == std::string::npos) joistFixings.push_back(joistEnd->parts[i]);
    // By the columns they stand beside them, clear of the main beams' own fins.
    const double beside = platformBeside(p, *c);
    std::vector<double> xs;
    for (int i = 0; i < p.bays; ++i)
        for (int k = 0; k < c->joists; ++k) xs.push_back(i * bay + std::clamp(k * c->pitch, beside, bay - beside));
    JointPart closed = joist;
    closed.name = joist.name + " at the end";
    closed.part.setName(closed.name);
    const auto joistPlace = [&](double x) { return placedBy(X, Y, Z, {x, joistY, -half + m->tw / 2.0}); };
    JointPart open = joist;
    open.name = joist.name + " at the stairs";
    open.part.setName(open.name);
    if (p.stairs) {
        // Plates on its flanges' tips for the stringers' ones, a bolt's edge under the lower holes at least.
        const StairsHead& at1 = *p.stairs;
        const BoltSize& size = *boltOf(at1.size);
        const double face = xs.back() + js->b / 2.0, thick = 10.0, foot1 = std::min(under - js->h, p.height - at1.low - 1.5 * size.d0 - 5.0);
        Document plates(DocumentType::Part, "plates");
        BoltSet bolts(at1.size, "8.8");
        for (const double way : {-1.0, 1.0}) {
            Sketch one = at({face, 0, 0}, Y, Z);
            rectangle(one, foot1, std::min(way * (at1.inner - 5.0), way * (at1.outer + 5.0)), under, std::max(way * (at1.inner - 5.0), way * (at1.outer + 5.0)));
            for (const double down : {at1.high, at1.low}) {
                one.circles.push_back({{p.height - down, way * at1.bolt}, size.d0 / 2.0});
                bolts.add({face + thick + at1.thick, p.height - down, way * at1.bolt}, X, thick + at1.thick);
            }
            extrude(plates, std::move(one), thick, "Plate for the stairs");
        }
        graft(open.part, plates, joistPlace(xs.back()).inverse(), {});
        bolted(model, std::move(bolts));
    }
    for (std::size_t i = 0; i < xs.size(); ++i) {
        const Transform place = joistPlace(xs[i]);
        (i == 0 ? closed : i + 1 == xs.size() && p.stairs ? open : joist).places.push_back(place);
        put(model, joistFixings, {place, place * far});
    }
    // --- The railing: both long sides and the end of the first joist -----------------------------------------------------
    const double first = xs.front(), last = xs.back();
    Railing rail;
    rail.grade = p.grade;
    rail.axis = -grating - m->h / 2.0, rail.depth = m->h, rail.face = m->b / 2.0;
    const double endLine = first - (js->b / 2.0 + kPostPlate + kTongue / 2.0);
    {
        // Each bay's main beam has the same posts, so that they stay alike.
        const double from = beside, to = bay - beside;
        const int count = std::max(2, static_cast<int>(std::ceil((to - from) / 1200.0 - 1e-9)) + 1);
        std::vector<double> posts;
        for (int k = 0; k < count; ++k) posts.push_back(from + 90.0 + (to - from - 180.0) * k / (count - 1));
        JointPart scrap = piece("scrap");
        for (const double side : {1.0, -1.0}) {
            rail.from = {0, p.height, side * half}, rail.dir = X, rail.out = {0, 0, side}, rail.length = last + js->b / 2.0;
            rail.before = -endLine, rail.after = 0.0;
            rail.posts.clear();
            for (int i = 0; i < p.bays; ++i)
                for (const double each : posts) rail.posts.push_back(i * bay + each);
            placeRailing(model, scrap.part, Transform{}, rail, "");
        }
        // The plates of one beam, on the one part all of them are.
        JointModel none;
        rail.from = {0, p.height, half}, rail.out = Z, rail.posts = posts;
        placeRailing(none, main.part, mainAt.front().inverse(), rail, "");
    }
    {
        Railing across;
        across.grade = p.grade;
        across.axis = -grating - js->h / 2.0, across.depth = js->h, across.face = js->b / 2.0;
        const double line = half + railingOff(rail);
        across.from = {first, p.height, -line}, across.dir = Z, across.out = minus(X), across.length = 2.0 * line;
        const double from = line - half + m->b / 2.0 + 90.0, to = 2.0 * line - from;
        const int count = std::max(2, static_cast<int>(std::ceil((to - from) / 1200.0 - 1e-9)) + 1);
        for (int k = 0; k < count; ++k) across.posts.push_back(from + (to - from) * k / (count - 1));
        const auto tube = tubeSize(ToolboxKind::RoundTube, across.rail);
        across.before = across.after = -tube->h / 2.0;
        across.kneeShort = tubeSize(across.postKind, across.post)->h / 2.0 + 26.9 - tube->h / 2.0;
        placeRailing(model, closed.part, joistPlace(first).inverse(), across, "");
    }
    // --- The floor ---------------------------------------------------------------------------------------------------------
    {
        const double x0 = first - js->b / 2.0 + 15.0, x1 = last + js->b / 2.0 - 15.0, w = 2.0 * (half + m->b / 2.0 - 15.0);
        const int count = std::max(1, static_cast<int>(std::ceil(w / 1000.0 - 1e-9)));
        const double wide = w / count;
        // Its outline alone: with every bar a large floor is slow to draw and black on the paper.
        JointPart floor = piece("Floor grating " + text(std::round(x1 - x0)) + " x " + text(std::round(wide - 4.0)));
        Sketch slab = at({0, -grating, 0}, {0, 0, 1}, {1, 0, 0});
        rectangle(slab, 0.0, 0.0, wide - 4.0, x1 - x0);
        extrude(floor.part, std::move(slab), grating, "Grating");
        for (int i = 0; i < count; ++i) floor.places.push_back(Transform::translation(x0, p.height, -w / 2.0 + i * wide + 2.0));
        put(model, {floor}, {Transform{}});
    }
    if (p.braced) {
        const std::vector<double> nodes = {260.0, 260.0 + c->braceTall};
        // At the ends between the columns' webs, in the sides between their flanges.
        if (!crossBraces(model, c->bracing, c->endBrace, false, {{0, 0, 0}, Y, minus(X), col->tw, p.width, col->b / 2.0 + 10.0}, nodes, true, {Transform::translation(0, 0, -half), Transform::translation(p.length, 0, -half)}, error)) return std::nullopt;
        std::vector<Transform> sides;
        for (const double side : {-half, half}) sides.push_back(placedBy(minus(Z), Y, X, {(p.bays / 2) * bay, 0, side}));
        if (!crossBraces(model, c->bracing, c->sideBrace, true, {{0, 0, 0}, Y, minus(X), col->h, bay, 0.0}, nodes, true, sides, error)) return std::nullopt;
    }
    std::vector<JointPart> bars = {column, main, closed, joist};
    if (p.stairs) bars.push_back(open);
    model.parts.insert(model.parts.begin(), bars.begin(), bars.end());
    for (const Transform& place : model.parts.front().places) put(model, anchors, {place * stood});
    JointView front = seen("front"), side = seen("right"), plan = seen("top");
    std::vector<Vec3d> axes, joists;
    for (int i = 0; i <= p.bays; ++i) axes.push_back({i * bay, 0, half});
    front.dimensions.push_back({false, axes, 0, true});
    if (p.bays > 1) front.dimensions.push_back({false, {axes.front(), axes.back()}, 1, true});
    front.dimensions.push_back({true, {{0, 0, half}, {0, p.height, half}}, 0, true});
    front.dimensions.push_back({true, {{p.length, p.height, half}, {p.length, p.height + 1100.0, half}}, 0, false});
    front.axes.push_back({Vec3d{0, p.height, half}, Vec3d{p.length, p.height, half}});
    front.axes.push_back({Vec3d{p.length, p.height + 1100.0, half}, Vec3d{p.length - 200.0, p.height + 1100.0, half}});
    for (const Vec3d& each : axes) front.axes.push_back({each, Vec3d{each[0], p.height, half}});
    side.dimensions.push_back({false, {{0, 0, -half}, {0, 0, half}}, 0, true});
    joists.push_back({0, p.height, half});
    for (const double x : xs) joists.push_back({x, p.height, half});
    joists.push_back({p.length, p.height, half});
    plan.dimensions.push_back({false, joists, 0, true});
    for (const Vec3d& each : joists) plan.axes.push_back({each, Vec3d{each[0], p.height, -half}});
    model.views = {front, side, plan, seen("isometric")};
    model.notes = {"one end is left open for the stairs", "the floor's grating is modelled as its outline"};
    if (p.braced) model.notes.push_back("the gussets of the bracing are parts of their own: they are welded to the columns");
    return model;
}

void addModelNames(std::vector<const char*>& names, std::vector<const char*>& notes) {
    names.insert(names.end(), std::begin(kNames), std::end(kNames));
    notes.insert(notes.end(), std::begin(kNotes), std::end(kNotes));
}

}  // namespace ctrl3d::core
