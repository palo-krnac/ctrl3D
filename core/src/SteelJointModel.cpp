#include "ctrl3d/core/SteelJointModel.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <utility>

namespace ctrl3d::core {

namespace {

using Vec = std::array<double, 3>;
constexpr double kPi = 3.14159265358979323846;

Vec cross(const Vec& a, const Vec& b) {
    return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
}

std::string text(double value) {
    std::string out = std::to_string(value);
    out.erase(out.find_last_not_of('0') + 1);
    if (!out.empty() && out.back() == '.') out.pop_back();
    return out;
}

template <typename T>
std::optional<T> refuse(std::string* error, const std::string& why) {
    if (error != nullptr) *error = why;
    return std::nullopt;
}

// A sketch on the plane through 'origin' with these axes; what is extruded grows along x × y.
Sketch at(const Vec& origin, const Vec& x, const Vec& y) {
    Sketch sketch;
    sketch.frame = SketchFrame{origin, x, y, cross(x, y)};
    return sketch;
}

void outline(Sketch& sketch, const std::vector<Point2>& points) {
    for (std::size_t i = 0; i < points.size(); ++i) sketch.lines.push_back({points[i], points[(i + 1) % points.size()]});
}

void rectangle(Sketch& sketch, double x0, double y0, double x1, double y1) {
    outline(sketch, {{x0, y0}, {x1, y0}, {x1, y1}, {x0, y1}});
}

FeatureId feature(Document& part, FeatureType type, Sketch sketch, double depth, const std::string& name) {
    Feature drawn;
    drawn.type = FeatureType::Sketch;
    drawn.sketch = std::move(sketch);
    Feature made;
    made.type = type;
    made.name = name;
    made.sketches = {part.addFeature(std::move(drawn))};
    made.params = {{"depth", depth}};
    return part.addFeature(std::move(made));
}

FeatureId extrude(Document& part, Sketch sketch, double depth, const std::string& name) {
    return feature(part, FeatureType::Extrude, std::move(sketch), depth, name);
}

Document steelPart(const std::string& name) {
    Document part(DocumentType::Part, name);
    Appearance look;
    look.material = "steel";
    part.setAppearance(look);
    return part;
}

// The section of a rolled beam, drawn on the plane through 'origin'.
std::optional<Sketch> section(ToolboxKind kind, const std::string& size, const Vec& origin, const Vec& x, const Vec& y) {
    const auto profile = toolboxPart(Standard::Iso, kind, size, 0.0);
    if (!profile) return std::nullopt;
    for (const Feature& each : profile->features()) {
        if (!each.sketch) continue;
        Sketch sketch = *each.sketch;
        sketch.frame = SketchFrame{origin, x, y, cross(x, y)};
        return sketch;
    }
    return std::nullopt;
}

// Stands a part whose axis is Y at 'point', its Y along the unit vector n.
Transform along(const Vec& point, const Vec& n) {
    const Vec helper = std::fabs(n[0]) < 0.9 ? Vec{1, 0, 0} : Vec{0, 0, 1};
    Vec z = cross(helper, n);
    const double length = std::sqrt(z[0] * z[0] + z[1] * z[1] + z[2] * z[2]);
    for (double& each : z) each /= length;
    const Vec x = cross(n, z);
    Transform t;
    t.m = {x[0], n[0], z[0], point[0], x[1], n[1], z[1], point[1], x[2], n[2], z[2], point[2]};
    return t;
}

// ISO 4014 heads, ISO 4032 nuts, ISO 7089 washers, ISO 261 pitches.
struct Fastener {
    const char* size;
    double head, nut, washerBore, washerOuter, washer, pitch;
};
const Fastener* fastenerOf(const std::string& size) {
    static const std::vector<Fastener> rows = {
        {"M12", 7.5, 10.8, 13, 24, 2.5, 1.75}, {"M14", 8.8, 12.8, 15, 28, 2.5, 2.0}, {"M16", 10.0, 14.8, 17, 30, 3, 2.0},
        {"M18", 11.5, 15.8, 19, 34, 3, 2.5},   {"M20", 12.5, 18.0, 21, 37, 3, 2.5},  {"M22", 14.0, 19.4, 23, 39, 3, 2.5},
        {"M24", 15.0, 21.5, 25, 44, 4, 3.0},   {"M27", 17.0, 23.8, 28, 50, 4, 3.0},  {"M30", 18.7, 25.6, 31, 56, 4, 3.5},
        {"M36", 22.5, 31.0, 37, 66, 5, 4.0}};
    const auto row = std::find_if(rows.begin(), rows.end(), [&](const Fastener& each) { return size == each.size; });
    return row == rows.end() ? nullptr : &*row;
}

const BoltSize* boltOf(const std::string& size) {
    const auto row = std::find_if(boltSizes().begin(), boltSizes().end(), [&](const BoltSize& each) { return each.name == size; });
    return row == boltSizes().end() ? nullptr : &*row;
}

// Horizontal plane at height y, growing up.
Sketch level(double y) { return at({0, y, 0}, {0, 0, 1}, {1, 0, 0}); }

void hexagon(Sketch& sketch, double flats) {
    std::vector<Point2> corners;
    for (int i = 0; i < 6; ++i)
        corners.push_back({flats / std::sqrt(3.0) * std::cos(kPi / 3.0 * i), flats / std::sqrt(3.0) * std::sin(kPi / 3.0 * i)});
    outline(sketch, corners);
}

JointPart nutPart(const BoltSize& bolt, const Fastener& row) {
    JointPart out{"Hex nut ISO 4032 - " + bolt.name, steelPart("Hex nut ISO 4032 - " + bolt.name), {}};
    Sketch body = level(0.0);
    hexagon(body, bolt.acrossFlats);
    body.circles.push_back({{0.0, 0.0}, bolt.d / 2.0 + 0.1});  // clear of the bolt: no thread is modelled
    extrude(out.part, std::move(body), row.nut, "Nut");
    return out;
}

JointPart washerPart(const BoltSize& bolt, const Fastener& row) {
    JointPart out{"Washer ISO 7089 - " + bolt.name, steelPart("Washer ISO 7089 - " + bolt.name), {}};
    Sketch body = level(0.0);
    body.circles.push_back({{0.0, 0.0}, row.washerOuter / 2.0});
    body.circles.push_back({{0.0, 0.0}, row.washerBore / 2.0});
    extrude(out.part, std::move(body), row.washer, "Washer");
    return out;
}

// The bolts of a joint, collected by length: head at 'point' with its outward direction n, the
// plates 'grip' thick, a washer and the nut on the far side. Threads are left off: they would only
// weigh the model down.
// The bolt for a grip: its washer, its nut and two threads past it.
double boltLength(const Fastener& row, double grip) {
    const double least = grip + row.washer + row.nut + 2.0 * row.pitch;
    for (const double each : {30, 35, 40, 45, 50, 55, 60, 65, 70, 80, 90, 100, 110, 120, 130, 140, 150, 160, 180, 200, 220, 240, 260, 280, 300, 320, 340, 360, 380, 400})
        if (each >= least) return each;
    return std::ceil(least / 20.0) * 20.0;
}

// Two bolts at right angles in an angle's legs, nut against nut on the inside: 'toFirst' and
// 'toSecond' are from the corner to them, the nuts standing on legs t thick. Each is a washer, a nut
// and the shank's end past it.
bool nutsMeet(const BoltSize& bolt, const Fastener& row, double t, double toFirst, double gripFirst, double toSecond, double gripSecond) {
    const auto steps = [&](double grip) {
        return std::array<std::array<double, 2>, 3>{{{row.washerOuter / 2.0, row.washer}, {bolt.acrossFlats / std::sqrt(3.0), row.washer + row.nut},
                                                    {bolt.d / 2.0, boltLength(row, grip) - grip}}};
    };
    for (const auto& a : steps(gripFirst))
        for (const auto& b : steps(gripSecond))
            if (t + a[1] + 1.0 > toSecond - b[0] && t + b[1] + 1.0 > toFirst - a[0]) return true;
    return false;
}

class BoltSet {
public:
    BoltSet(const std::string& size, std::string strength)
        : m_bolt(*boltOf(size)), m_row(*fastenerOf(size)), m_strength(std::move(strength)),
          m_nuts(nutPart(m_bolt, m_row)), m_washers(washerPart(m_bolt, m_row)) {}

    void add(const Vec& point, const Vec& n, double grip) {
        const double length = boltLength(m_row, grip);
        const std::string name = "Hex bolt ISO 4014 - " + m_bolt.name + " x " + text(length) + " - " + m_strength;
        auto found = std::find_if(m_bolts.begin(), m_bolts.end(), [&](const JointPart& each) { return each.name == name; });
        if (found == m_bolts.end()) {
            JointPart made{name, steelPart(name), {}};
            Sketch head = level(0.0);
            hexagon(head, m_bolt.acrossFlats);
            extrude(made.part, std::move(head), m_row.head, "Head");
            Sketch shank = level(-length);
            shank.circles.push_back({{0.0, 0.0}, m_bolt.d / 2.0});
            extrude(made.part, std::move(shank), length, "Shank");
            m_bolts.push_back(std::move(made));
            found = std::prev(m_bolts.end());
        }
        found->places.push_back(along(point, n));
        const auto beyond = [&](double by) { return Vec{point[0] - n[0] * by, point[1] - n[1] * by, point[2] - n[2] * by}; };
        const Vec back = {-n[0], -n[1], -n[2]};
        m_washers.places.push_back(along(beyond(grip), back));
        m_nuts.places.push_back(along(beyond(grip + m_row.washer), back));
    }

    void moveTo(JointModel& model) {
        for (JointPart& each : m_bolts) model.parts.push_back(std::move(each));
        if (!m_nuts.places.empty()) {
            model.parts.push_back(std::move(m_nuts));
            model.parts.push_back(std::move(m_washers));
        }
    }

private:
    BoltSize m_bolt;
    Fastener m_row;
    std::string m_strength;
    std::vector<JointPart> m_bolts;
    JointPart m_nuts, m_washers;
};

// The fillet welds of an I section standing on the plate at z = 0 (the section in x and y, the
// member growing along +z): outside the flanges over their width, inside them and along the web
// between the root radii.
void weldSection(Document& part, const RolledDimensions& s, double af, double aw, bool insideFlanges) {
    const double lf = af * std::sqrt(2.0), lw = aw * std::sqrt(2.0);
    const double inner = s.tw / 2.0 + s.r;
    for (const double side : {1.0, -1.0}) {
        // In the plane of y and z, growing along x.
        Sketch out = at({-s.b / 2.0, 0, 0}, {0, 1, 0}, {0, 0, 1});
        const double y = side * s.h / 2.0;
        outline(out, {{y, 0}, {y + side * lf, 0}, {y, lf}});
        extrude(part, std::move(out), s.b, "Flange weld");
        if (insideFlanges) {
            for (const double from : {-s.b / 2.0, inner}) {
                Sketch in = at({from, 0, 0}, {0, 1, 0}, {0, 0, 1});
                const double yi = side * (s.h / 2.0 - s.tf);
                outline(in, {{yi, 0}, {yi - side * lf, 0}, {yi, lf}});
                extrude(part, std::move(in), s.b / 2.0 - inner, "Flange weld");
            }
        }
        // In the plane of z and x, growing along y.
        const double half = s.h / 2.0 - s.tf - s.r;
        Sketch web = at({0, -half, 0}, {0, 0, 1}, {1, 0, 0});
        const double x = side * s.tw / 2.0;
        outline(web, {{0, x}, {0, x + side * lw}, {lw, x}});
        extrude(part, std::move(web), 2.0 * half, "Web weld");
    }
}

WeldSide fillet(double a) { return {WeldKind::Fillet, "a" + text(a), {}, WeldContour::None}; }

// A loose plate lying on y = 0 and growing up: u0 to u1 along z, x0 to x1 across, its holes at {z, x}.
JointPart loosePlate(const std::string& what, const std::string& grade, double u0, double u1, double x0, double x1, double thick, const std::vector<Point2>& holes, double d0) {
    const std::string named = what + " " + text(u1 - u0) + " x " + text(x1 - x0) + " x " + text(thick);
    JointPart out{named, steelPart(named), {}};
    Sketch body = level(0.0);
    rectangle(body, u0, x0, u1, x1);
    for (const Point2& each : holes) body.circles.push_back({each, d0 / 2.0});
    extrude(out.part, std::move(body), thick, "Loose plate");
    out.plateFrom = "top";
    out.grade = grade;
    return out;
}

// "8x M20 x 60 - 8.8" of the bolts of a model.
std::string boltsText(const JointModel& model) {
    std::string out;
    for (const JointPart& each : model.parts) {
        const std::string head = "Hex bolt ISO 4014 - ";
        if (each.name.rfind(head, 0) != 0) continue;
        out += (out.empty() ? "" : "\n") + std::to_string(each.places.size()) + "\xC3\x97 " + each.name.substr(head.size());
    }
    return out;
}

double stubOf(double stub, double h) { return stub > 0.0 ? stub : std::max(500.0, 2.5 * h); }

std::string beamName(ToolboxKind kind, const std::string& size) { return toolboxDesignation(Standard::Iso, kind, size, 0.0); }

// How much of the beam is shown: less of it at a column's web, where it is seen from above too.
double beamStub(double stub, double h, const std::optional<GirderCheck>& on) {
    return stub <= 0.0 && on && on->upright ? std::max(400.0, 1.5 * h) : stubOf(stub, h);
}

// Where the beam's axis is over the bolts' middle: 0 but on a girder.
double axisOver(const std::optional<GirderCheck>& on, double h, int n, double p1) {
    return on ? on->first + (n - 1) * p1 / 2.0 - h / 2.0 : 0.0;
}

// The beam's flanges cut back from its end at z = 'end' to the notches' own, with round inner corners.
void cutNotches(Document& beam, const GirderCheck& on, const RolledDimensions& s, double axis, double end) {
    for (const double way : {1.0, -1.0}) {
        const double depth = way > 0.0 ? on.top : on.bottom;
        if (depth <= 0.0) continue;
        const double outer = axis + way * (s.h / 2.0 + 1.0), inner = axis + way * (s.h / 2.0 - depth), far = end + on.length;
        const double round = std::min({10.0, depth / 2.0, on.length / 2.0});
        Sketch cut = at({s.b / 2.0, 0, 0}, {0, 1, 0}, {0, 0, 1});
        const Point2 p0{outer, end - 1.0}, p1{outer, far}, p2{inner + way * round, far}, p3{inner, far - round}, p4{inner, end - 1.0};
        const Point2 center{inner + way * round, far - round};
        cut.lines = {{p0, p1}, {p1, p2}, {p3, p4}, {p4, p0}};
        cut.arcs.push_back(way > 0.0 ? SketchArc{center, p2, p3} : SketchArc{center, p3, p2});  // counter-clockwise
        feature(beam, FeatureType::Cut, std::move(cut), s.b, way > 0.0 ? "Top notch" : "Bottom notch");
    }
}

// The beam's flanges trimmed from its end on to the width that goes between a column's.
void trimFlanges(Document& beam, const GirderCheck& on, const RolledDimensions& s, double axis, double end) {
    if (on.length <= 0.0 || on.trim <= 0.0) return;
    const double inner = on.trim / 2.0, outer = s.b / 2.0 + 1.0, far = end + on.length, round = std::min({10.0, 0.7 * (s.b / 2.0 - inner), on.length / 2.0});
    for (const double way : {1.0, -1.0}) {
        // Seen from under the beam: x across, z along it; the cut goes up through both flanges.
        Sketch cut = at({0, axis + s.h / 2.0 + 1.0, 0}, {0, 0, 1}, {1, 0, 0});
        const Point2 p0{end - 1.0, way * inner}, p1{end - 1.0, way * outer}, p2{far, way * outer}, p3{far, way * (inner + round)}, p4{far - round, way * inner};
        const Point2 center{far - round, way * (inner + round)};
        cut.lines = {{p0, p1}, {p1, p2}, {p4, p0}};
        cut.lines.push_back({p2, p3});
        cut.arcs.push_back(way > 0.0 ? SketchArc{center, p4, p3} : SketchArc{center, p3, p4});  // counter-clockwise
        feature(beam, FeatureType::Cut, std::move(cut), s.h + 2.0, "Trimmed flanges");
    }
}

// The girder across the beam's end, or the column, its web's face on the plane z = 0.
std::optional<JointPart> girderPart(const GirderSupport& g, const RolledDimensions& beam, double axis) {
    const auto s = rolledDimensions(g.kind, g.size);
    if (!s) return std::nullopt;
    if (g.upright) {
        const std::string title = beamName(g.kind, g.size) + " column";
        JointPart column{title, steelPart(title), {Transform{}}};
        const double reach = beam.h / 2.0 + stubOf(0.0, s->h) / 2.0;
        auto profile = section(g.kind, g.size, {0, axis - reach, -s->tw / 2.0}, {0, 0, 1}, {1, 0, 0});
        if (!profile) return std::nullopt;
        extrude(column.part, std::move(*profile), 2.0 * reach, "Column");
        return column;
    }
    const std::string name = beamName(g.kind, g.size) + " girder";
    JointPart girder{name, steelPart(name), {Transform{}}};
    const double across = std::max(600.0, 3.0 * beam.b);
    auto profile = section(g.kind, g.size, {-across / 2.0, axis + beam.h / 2.0 + g.drop - s->h / 2.0, -s->tw / 2.0}, {0, 0, -1}, {0, 1, 0});
    if (!profile) return std::nullopt;
    extrude(girder.part, std::move(*profile), across, "Girder");
    return girder;
}

// The beam and its joint on the web's other side: the same parts turned about the middle of the
// web, the beam half round upright and the rest half round the line across the beam, so that plates,
// angles and bolts lie in line on both sides.
Transform beamOpposite(double web) {
    Transform t;
    t.m = {-1, 0, 0, 0, 0, 1, 0, 0, 0, 0, -1, -web};
    return t;
}
Transform jointOpposite(double web) {
    Transform t;
    t.m = {1, 0, 0, 0, 0, -1, 0, 0, 0, 0, -1, -web};
    return t;
}

// The notches, the first bolt under the beam's top and the step between the two tops; those along
// the beam's height from 'row' on.
void girderDimensions(JointView& side, const GirderCheck& on, const GirderSupport& g, const RolledDimensions& beam, double axis, double end, const Vec3d& bolt, int row) {
    const double top = axis + beam.h / 2.0, low = axis - beam.h / 2.0, b = beam.b / 2.0;
    if (on.upright) {
        side.dimensions.push_back({true, {{b, top, end}, bolt}, row, true, true});
        return;
    }
    const double past = end + std::max(on.length, 0.0);
    if (on.top > 0.0) {
        side.dimensions.push_back({false, {{b, top - on.top, end}, {b, top, past}}, 1, false});
        side.dimensions.push_back({true, {{b, top, past}, {b, top - on.top, past - 10.0}}, row, true, true});
    }
    if (on.bottom > 0.0) {
        if (on.top <= 0.0) side.dimensions.push_back({false, {{b, low + on.bottom, end}, {b, low, past}}, 1, true});
        side.dimensions.push_back({true, {{b, low + on.bottom, past - 10.0}, {b, low, past}}, row, true, true});
    }
    side.dimensions.push_back({true, {{b, top, past}, bolt}, row + 1, true, true});
    if (std::fabs(g.drop) > 0.01) side.dimensions.push_back({true, {{0, top + g.drop, 0}, {b, top, past}}, 0, false});
}

// On a column's web the column's flanges hide the joint: it is seen in a section just inside the
// near one, and the trimmed flanges from above. 'end' is where the beam ends.
void betweenFlanges(JointModel& model, const GirderCheck& on, const GirderSupport& g, const RolledDimensions& beam, double axis, double end) {
    if (!on.upright || model.views.size() < 2) return;
    const auto column = rolledDimensions(g.kind, g.size);
    if (!column) return;
    std::swap(model.views[0], model.views[1]);  // the section's parent leads
    const double x = column->h / 2.0 - column->tf - 1.0, far = beam.h + stubOf(0.0, column->h);
    // Over the leading view stand the section's letters, over the section its name: the dimensions
    // there make room, those of the section go under it.
    for (JointDimension& each : model.views[0].dimensions)
        if (!each.vertical && !each.before) ++each.row;
    for (JointDimension& each : model.views[1].dimensions) {
        if (each.vertical || each.near) continue;
        if (!each.before) {
            each.before = true;
            ++each.row;
            for (Vec3d& p : each.points) p[1] = -p[1];
        }
    }
    model.views[1].cut = std::array<Vec3d, 2>{{{x, axis - far / 2.0 - 10.0, 0}, {x, axis + far / 2.0 + 10.0, 0}}};
    JointView above{"top", false, {}, {}, {}};
    const double top = axis + beam.h / 2.0;
    if (on.length > 0.0) {
        const double half = on.trim / 2.0, wide = beam.b / 2.0, past = end + on.length;
        above.dimensions.push_back({true, {{half, top, end}, {wide, top, past}}, 0, false});
        above.dimensions.push_back({false, {{-half, top, past - 10.0}, {half, top, past - 10.0}}, 0, true, true});
        above.dimensions.push_back({false, {{-wide, top, past + 20.0}, {wide, top, past + 20.0}}, 0, true});
    } else {
        above.dimensions.push_back({false, {{-beam.b / 2.0, top, end + 100.0}, {beam.b / 2.0, top, end + 100.0}}, 0, true});
    }
    model.views.insert(model.views.begin() + 2, std::move(above));
}

// What a joint's model is called after its support.
std::string supportText(const GirderSupport& g, bool column, ToolboxKind kind, const std::string& size) {
    if (g.on) return (g.upright ? " on the web of " : " on ") + beamName(g.kind, g.size);
    return column ? " on " + beamName(kind, size) : "";
}

}  // namespace

std::optional<JointModel> endPlateModel(const EndPlateJoint& j, double stub, std::string* error) {
    const auto check = checkEndPlate(j);
    if (!check) return refuse<JointModel>(error, "the end plate does not fit the beam, or a size is unknown");
    if (!check->clash.empty()) return refuse<JointModel>(error, check->clash);
    const auto s = rolledDimensions(j.beamKind, j.beamSize);
    const BoltSize* bolt = boltOf(j.size);
    if (!s || bolt == nullptr) return refuse<JointModel>(error, "the beam or the bolt is unknown");
    const bool haunched = j.haunchDepth > 0.0;
    const HaunchShape shape = haunchShape(j, *s);
    const double lean = shape.lean, up = std::cos(lean), rise = std::sin(lean);
    // The beam's top, the bottom of all of it and the top flange's thickness where the plate cuts it.
    const double half = shape.top, foot0 = shape.foot, tfCut = s->tf / up, leg = j.af * std::sqrt(2.0), legW = j.aw * std::sqrt(2.0);
    // The rows from the top: above the flange, below it, and the shear rows from the bottom flange up.
    std::vector<double> rows;
    // At the ridge it is the bottom flange that has them.
    const bool over = j.extended && !j.ridge, below = j.extended && j.ridge;
    const int high0 = j.ridge ? j.shearRows : j.innerRows, low0 = j.ridge ? j.innerRows : j.shearRows;
    if (over) rows.push_back(half + j.x);
    for (int i = 0; i < high0; ++i) rows.push_back(half - tfCut - j.d1 - i * j.p);
    for (int i = low0 - 1; i >= 0; --i) rows.push_back(foot0 + shape.tb + j.d1 + i * j.p);
    if (below) rows.push_back(foot0 - j.x);
    for (std::size_t i = 1; i < rows.size(); ++i) {
        if (rows[i - 1] - rows[i] < 2.2 * bolt->d0)
            return refuse<JointModel>(error, "the bolt rows run into each other: " + text(rows[i - 1] - rows[i]) + " mm apart, 2.2 d0 is " +
                                                 text(2.2 * bolt->d0) + " mm");
    }
    JointModel model;
    model.name = (j.ridge ? "Ridge joint " : haunched ? "Frame corner " : "End plate ") + beamName(j.beamKind, j.beamSize) + (j.column && !j.ridge ? " on " + beamName(j.columnKind, j.columnSize) : "");
    // The beam with its plate, one welded piece.
    const std::string beamPart = beamName(j.beamKind, j.beamSize) + (haunched ? " with haunch" : " with end plate");
    JointPart beam{beamPart, steelPart(beamPart), {Transform{}}};
    // A sloping one starts behind the plate and is cut by it.
    const double back = std::fabs(rise) > 1e-9 ? s->h * std::fabs(shape.tan) + 1.0 : 0.0;
    auto profile = section(j.beamKind, j.beamSize, {0, -back * rise, -back * up}, {1, 0, 0}, {0, up, -rise});
    if (!profile) return refuse<JointModel>(error, "the beam is unknown");
    const double shown = haunched ? std::max(stubOf(stub, s->h), j.haunchLength / up + 0.8 * s->h) : stubOf(stub, s->h);
    extrude(beam.part, std::move(*profile), back + shown, "Beam");
    if (back > 0.0) {
        Sketch off = at({0, 0, 0}, {1, 0, 0}, {0, 1, 0});
        rectangle(off, -s->b, -2.0 * s->h, s->b, 2.0 * s->h);
        feature(beam.part, FeatureType::Cut, std::move(off), 2.0 * back + s->h, "Cut to the plate");
    }
    if (haunched) {
        const double th = j.haunchTw > 0.0 ? j.haunchTw : s->tw, L = j.haunchLength, in = shape.inner, high = foot0 + shape.tb;
        const auto under = [&](double z) { return shape.under + z * shape.tan; };
        Sketch web = at({-th / 2.0, 0, 0}, {0, 1, 0}, {0, 0, 1});
        outline(web, {{under(0.0), 0.0}, {high, 0.0}, {under(in), in}});
        extrude(beam.part, std::move(web), th, "Haunch web");
        Sketch flange = at({-s->b / 2.0, 0, 0}, {0, 1, 0}, {0, 0, 1});
        outline(flange, {{foot0, 0.0}, {high, 0.0}, {under(in), in}, {under(L), L}});
        extrude(beam.part, std::move(flange), s->b, "Haunch flange");
        // Its welds: along the beam's flange, on the plate, under its own flange.
        const double run = in * (1.0 - 2.0 * legW / (shape.under - high)) / up, upright = shape.under - high;
        for (const double side : {1.0, -1.0}) {
            const double x = side * th / 2.0;
            Sketch along = at({0, shape.under, 0}, {1, 0, 0}, {0, up, -rise});
            outline(along, {{x, 0.0}, {x + side * legW, 0.0}, {x, -legW}});
            extrude(beam.part, std::move(along), run, "Haunch weld");
            Sketch post = at({0, high, 0}, {0, 0, 1}, {1, 0, 0});
            outline(post, {{0.0, x}, {0.0, x + side * legW}, {legW, x}});
            extrude(beam.part, std::move(post), upright, "Haunch weld");
        }
        const double steep = j.haunchDepth / L + shape.tan;
        Sketch outside = at({-s->b / 2.0, 0, 0}, {0, 1, 0}, {0, 0, 1});
        outline(outside, {{foot0, 0.0}, {foot0 - leg, 0.0}, {foot0 + leg * steep, leg}});
        extrude(beam.part, std::move(outside), s->b, "Haunch weld");
        if (j.tipStiffeners) {
            const double ts = j.ts > 0.0 ? j.ts : s->tf, deep = s->h / 2.0 - s->tf, snip = s->r;
            // Square to the beam, over the haunch's end.
            const double z = L / up + (s->h / 2.0) * shape.tan - ts / 2.0;
            for (const double side : {1.0, -1.0}) {
                Sketch rib = at({0, z * rise, z * up}, {1, 0, 0}, {0, up, -rise});
                const double x0 = side * s->tw / 2.0, x1 = side * s->b / 2.0;
                outline(rib, {{x0, -deep + snip}, {x0 + side * snip, -deep}, {x1, -deep}, {x1, deep}, {x0 + side * snip, deep}, {x0, deep - snip}});
                extrude(beam.part, std::move(rib), ts, "Haunch stiffener");
            }
        }
    }
    Sketch plate = at({0, 0, -j.tp}, {1, 0, 0}, {0, 1, 0});
    const double top = half + (over ? j.x + j.ex : std::max(15.0, leg + 5.0));
    const double bottom = foot0 - (below ? j.x + j.ex : std::max({15.0, leg + 5.0, j.tp}));
    rectangle(plate, -j.bp / 2.0, bottom, j.bp / 2.0, top);
    for (const double y : rows)
        for (const double x : {-j.w / 2.0, j.w / 2.0}) plate.circles.push_back({{x, y}, bolt->d0 / 2.0});
    extrude(beam.part, std::move(plate), j.tp, "End plate");
    RolledDimensions cutBeam = *s;  // as the plate sees it
    cutBeam.h = 2.0 * half;
    cutBeam.tf = tfCut;
    weldSection(beam.part, cutBeam, j.af, j.aw, j.beamKind != ToolboxKind::IBeamN);
    // At the ridge the other beam is the same one turned over, plate to plate.
    if (j.ridge) beam.places.push_back(Transform::translation(0, 0, -2.0 * j.tp) * Transform::rotation(0, 1, 0, kPi));
    model.parts.push_back(std::move(beam));
    // The drawing: the elevation from the side, the plate from the beam's side.
    JointView side{"right", false, {}, {}, {}}, face{"front", false, {}, {}, {}};
    const double gripBack = -j.tp;
    side.dimensions.push_back({false, {{0, top, gripBack}, {0, top, 0}}, 0, false});
    side.welds.push_back({{0, half + leg / 2.0, leg / 2.0}, fillet(j.af), fillet(j.af), false, {-16.0, 14.0}});
    side.welds.push_back({{0, 0, 0}, fillet(j.aw), fillet(j.aw), false, {-22.0, -6.0}});
    {
        std::vector<Vec3d> up = {{j.bp / 2.0, top, 0}};
        const std::size_t inside = rows.size() - (below ? 1 : 0);
        for (std::size_t i = 0; i < inside; ++i) up.push_back({j.w / 2.0, rows[i], 0});
        if (!below) up.push_back({j.bp / 2.0, bottom, 0});
        face.dimensions.push_back({true, up, 0, false});
        // The row under the ridge's flange in a line of its own, clear of the pitch over it.
        if (below) face.dimensions.push_back({true, {{j.w / 2.0, rows[inside - 1], 0}, {j.w / 2.0, rows.back(), 0}, {j.bp / 2.0, bottom, 0}}, 1, false});
        face.dimensions.push_back({true, {{j.bp / 2.0, top, 0}, {j.bp / 2.0, bottom, 0}}, below ? 2 : 1, false});
        face.dimensions.push_back({true, haunched ? std::vector<Vec3d>{{-s->b / 2.0, half, 0}, {-s->b / 2.0, shape.under, 0}, {-s->b / 2.0, foot0, 0}}
                                                 : std::vector<Vec3d>{{-s->b / 2.0, half, 0}, {-s->b / 2.0, foot0, 0}}, 0, true});
        // Under a section, whose letters are over it.
        const bool low = haunched || back > 0.0;
        const double row = low ? rows.back() : rows.front(), edge = low ? bottom : top;
        face.dimensions.push_back({false, {{-j.w / 2.0, row, 0}, {j.w / 2.0, row, 0}}, 0, low});
        face.dimensions.push_back({false, {{-j.bp / 2.0, edge, 0}, {j.bp / 2.0, edge, 0}}, 1, low});
    }
    if (haunched || back > 0.0) {
        // Seen from close to the plate, not over the end of a rising beam.
        const double close = std::min(40.0, haunched ? shape.inner / 2.0 : 40.0);
        face.cut = std::array<Vec3d, 2>{{{0, bottom - 60.0, close}, {0, top + (j.ridge ? 150.0 : 60.0), close}}};
    }
    if (haunched) {
        const double tip = shape.under + j.haunchLength * shape.tan, mid = shape.inner / 2.0;
        side.dimensions.push_back({false, {{0, foot0, 0}, {0, tip, j.haunchLength}}, 0, true});
        side.welds.push_back({{0, shape.under + mid * shape.tan, mid}, fillet(j.aw), fillet(j.aw), false, {-14.0, -30.0}});
        const double low = 0.3 * j.haunchLength, deep = 0.18 * j.haunchLength, tfh = j.haunchTf > 0.0 ? j.haunchTf : s->tf;
        const auto foot = [&](double z) { return foot0 + z * (tip - foot0) / j.haunchLength; };
        side.callouts.push_back({{0, foot(low), low}, text(s->b) + " x " + text(tfh), {-5.0, tip - foot0 > 0.25 * j.haunchLength ? -18.0 : -32.0}});
        side.callouts.push_back({{0, foot(deep) + 0.35 * j.haunchDepth, deep}, "t" + text(j.haunchTw > 0.0 ? j.haunchTw : s->tw), {-3.0, -40.0}});
        if (j.tipStiffeners)
            side.callouts.push_back({{s->b / 2.0, tip + 0.6 * s->h, j.haunchLength - 0.6 * s->h * shape.tan}, "2\xC3\x97 t" + text(j.ts > 0.0 ? j.ts : s->tf), {-14.0, 26.0}});
    }
    if (std::fabs(rise) > 1e-9) {
        // Between the beam's top edge and the plate's.
        JointAngle slopes;
        slopes.a = {Vec3d{0, half, 0}, Vec3d{0, shown * rise + s->h / 2.0 * up, shown * up - s->h / 2.0 * rise}};
        slopes.b = {Vec3d{0, half, 0}, Vec3d{0, top, 0}};
        const double middle = (kPi / 2.0 + lean) / 2.0, far = 0.42 * shown;
        slopes.at = {0, half + far * std::sin(middle), far * std::cos(middle)};
        side.angles.push_back(slopes);
    }
    if (j.ridge) {
        BoltSet bolts(j.size, j.boltClass);
        for (const double y : rows)
            for (const double x : {-j.w / 2.0, j.w / 2.0}) bolts.add({x, y, 0.0}, {0, 0, 1}, 2.0 * j.tp);
        bolts.moveTo(model);
        side.dimensions.front().points.push_back({0, top, -2.0 * j.tp});
        face.callouts.push_back({{-j.w / 2.0, rows.front(), 0}, boltsText(model), {-30.0, 8.0}});
        model.views = {side, face, {"isometric", false, {}, {}, {}}};
        return model;
    }
    if (!j.column) {
        model.notes.push_back("the support is not known: the beam and its plate alone, without bolts");
        model.views = {side, face, {"isometric", false, {}, {}, {}}};
        return model;
    }
    // The column behind the plate, its flange on the plate's back.
    const auto col = rolledDimensions(j.columnKind, j.columnSize);
    if (!col) return refuse<JointModel>(error, "the column is unknown");
    const std::string columnName = beamName(j.columnKind, j.columnSize) + " column";
    JointPart column{columnName, steelPart(columnName), {Transform{}}};
    const bool ends = j.columnTop > 0.0;
    const double reach = ends ? half + j.columnTop : top + stubOf(0.0, col->h) / 2.0, foot = -bottom + stubOf(0.0, col->h) / 2.0;
    const double middle = -j.tp - col->h / 2.0;
    auto upright = section(j.columnKind, j.columnSize, {0, reach, middle}, {1, 0, 0}, {0, 0, 1});
    if (!upright) return refuse<JointModel>(error, "the column is unknown");
    extrude(column.part, std::move(*upright), reach + foot, "Column");
    if (ends && j.cap > 0.0) {
        Sketch cap = at({0, reach, middle}, {0, 0, 1}, {1, 0, 0});
        rectangle(cap, -col->h / 2.0, -col->b / 2.0, col->h / 2.0, col->b / 2.0);
        extrude(column.part, std::move(cap), j.cap, "Cap plate");
    }
    Sketch holes = at({0, 0, -j.tp}, {1, 0, 0}, {0, 1, 0});
    for (const double y : rows)
        for (const double x : {-j.w / 2.0, j.w / 2.0}) holes.circles.push_back({{x, y}, bolt->d0 / 2.0});
    feature(column.part, FeatureType::Cut, std::move(holes), col->tf, "Bolt holes");
    const double clear = col->h / 2.0 - col->tf;  // from the column's axis to the inside of its flange
    if (j.webPlate) {
        const double deep = clear - col->r;
        Sketch cover = at({col->tw / 2.0, 0, middle}, {0, 1, 0}, {0, 0, 1});
        rectangle(cover, bottom, -deep, std::min(top, reach), deep);
        extrude(column.part, std::move(cover), col->tw, "Web plate");
    }
    if (j.stiffeners) {
        const double ts = j.ts > 0.0 ? j.ts : s->tf;
        const double snip = col->r;
        for (const double y : {half - tfCut / 2.0, foot0 + shape.tb / 2.0}) {
            for (const double side : {1.0, -1.0}) {
                const double from = col->tw / 2.0 + (j.webPlate && side > 0.0 ? col->tw : 0.0);
                Sketch rib = at({0, y - ts / 2.0, middle}, {0, 0, 1}, {1, 0, 0});
                const double to = col->b / 2.0;
                outline(rib, {{-clear + snip, side * from}, {clear - snip, side * from}, {clear, side * (from + snip)},
                              {clear, side * to}, {-clear, side * to}, {-clear, side * (from + snip)}});
                extrude(column.part, std::move(rib), ts, "Stiffener");
            }
        }
    }
    model.parts.push_back(std::move(column));
    BoltSet bolts(j.size, j.boltClass);
    for (const double y : rows)
        for (const double x : {-j.w / 2.0, j.w / 2.0}) bolts.add({x, y, 0.0}, {0, 0, 1}, j.tp + col->tf);
    bolts.moveTo(model);
    side.dimensions.front().points.push_back({0, reach, -j.tp - col->h});
    // Its texts clear of the column.
    const double past = 14.0 + col->h / 10.0;
    if (j.stiffeners) {
        side.welds.push_back({{col->b / 2.0, foot0 + shape.tb / 2.0, middle}, fillet(j.as), fillet(j.as), true, {past, -14.0}});
        const double ts = j.ts > 0.0 ? j.ts : s->tf;
        side.callouts.push_back({{col->b / 2.0, half - tfCut / 2.0, middle}, "4\xC3\x97 t" + text(ts), {past, 14.0}});
    }
    face.callouts.push_back({{-j.w / 2.0, rows.back(), 0}, boltsText(model), {haunched ? -30.0 : -24.0, haunched ? 8.0 : -22.0}});
    model.views = {side, face, {"isometric", false, {}, {}, {}}};
    return model;
}

std::optional<JointModel> finPlateModel(const FinPlateJoint& j, double stub, std::string* error) {
    const auto check = checkFinPlate(j);
    if (!check) return refuse<JointModel>(error, "the fin plate does not fit the beam, or a size is unknown");
    const auto s = rolledDimensions(j.beamKind, j.beamSize);
    const BoltSize* bolt = boltOf(j.size);
    if (!s || bolt == nullptr) return refuse<JointModel>(error, "the beam or the bolt is unknown");
    const double height = 2.0 * j.e1 + (j.bolts - 1) * j.p1;
    const auto& on = check->girder;
    if (on && !on->clash.empty()) return refuse<JointModel>(error, on->clash);
    const double axis = axisOver(on, s->h, j.bolts, j.p1);
    // The girder's web between two beams (0: one beam).
    const double between = on && j.girder.both ? rolledDimensions(j.girder.kind, j.girder.size)->tw : 0.0;
    if (!on && height > s->h - 2.0 * (s->tf + s->r)) return refuse<JointModel>(error, "the plate is taller than the beam's web between the root radii");
    if (j.z < j.e2b) return refuse<JointModel>(error, "the beam's end would run into the support: z is less than e2b");
    if (j.bolts > 1 && j.p1 < 2.2 * bolt->d0) return refuse<JointModel>(error, "the bolts are nearer each other than 2.2 d0");
    JointModel model;
    model.name = "Fin plate " + beamName(j.beamKind, j.beamSize) + supportText(j.girder, j.column, j.columnKind, j.columnSize);
    const auto y = [&](int i) { return ((j.bolts - 1) / 2.0 - i) * j.p1; };
    JointPart beam{beamName(j.beamKind, j.beamSize) + " beam", steelPart(beamName(j.beamKind, j.beamSize) + " beam"), {Transform{}}};
    auto profile = section(j.beamKind, j.beamSize, {0, axis, j.z - j.e2b}, {1, 0, 0}, {0, 1, 0});
    if (!profile) return refuse<JointModel>(error, "the beam is unknown");
    extrude(beam.part, std::move(*profile), beamStub(stub, s->h, on), "Beam");
    Sketch holes = at({s->tw / 2.0, 0, 0}, {0, 1, 0}, {0, 0, 1});
    for (int i = 0; i < j.bolts; ++i) holes.circles.push_back({{y(i), j.z}, bolt->d0 / 2.0});
    feature(beam.part, FeatureType::Cut, holes, s->tw, "Bolt holes");
    if (on) cutNotches(beam.part, *on, *s, axis, j.z - j.e2b);
    if (on) trimFlanges(beam.part, *on, *s, axis, j.z - j.e2b);
    if (between > 0.0) beam.places.push_back(beamOpposite(between));
    model.parts.push_back(std::move(beam));
    if (on) {
        auto girder = girderPart(j.girder, *s, axis);
        if (!girder) return refuse<JointModel>(error, j.girder.upright ? "the column is unknown" : "the girder is unknown");
        model.parts.push_back(std::move(*girder));
    } else if (j.column) {
        const auto col = rolledDimensions(j.columnKind, j.columnSize);
        const std::string columnName = beamName(j.columnKind, j.columnSize) + " column";
        JointPart column{columnName, steelPart(columnName), {Transform{}}};
        const double reach = s->h / 2.0 + stubOf(0.0, col->h) / 2.0;
        auto upright = section(j.columnKind, j.columnSize, {0, reach, -col->h / 2.0}, {1, 0, 0}, {0, 0, 1});
        if (!upright) return refuse<JointModel>(error, "the column is unknown");
        extrude(column.part, std::move(*upright), 2.0 * reach, "Column");
        model.parts.push_back(std::move(column));
    }
    JointPart plate{"Fin plate " + text(j.z + j.e2) + " x " + text(height) + " x " + text(j.tp), steelPart("Fin plate"), {Transform{}}};
    Sketch body = holes;
    rectangle(body, -height / 2.0, 0.0, height / 2.0, j.z + j.e2);
    extrude(plate.part, std::move(body), j.tp, "Loose plate");
    const double leg = j.a * std::sqrt(2.0);
    for (const double side : {1.0, -1.0}) {
        const double face = s->tw / 2.0 + (side > 0.0 ? j.tp : 0.0);
        // The weld by the web fits only the gap before the beam's end.
        const double size = side > 0.0 ? leg : std::min(leg, std::max(j.z - j.e2b - 1.0, 0.0));
        if (size <= 0.0) continue;
        Sketch weld = at({0, -height / 2.0, 0}, {0, 0, 1}, {1, 0, 0});
        outline(weld, {{0, face}, {0, face + side * size}, {size, face}});
        extrude(plate.part, std::move(weld), height, "Weld");
    }
    if (leg > j.z - j.e2b) model.notes.push_back("the weld on the beam's side is larger than the gap before the beam's end: shown smaller");
    plate.part.setName(plate.name);
    plate.plateFrom = "right";
    plate.grade = j.plateGrade;
    if (between > 0.0) plate.places.push_back(jointOpposite(between));
    model.parts.push_back(std::move(plate));
    BoltSet bolts(j.size, j.boltClass);
    for (int i = 0; i < j.bolts; ++i) bolts.add({s->tw / 2.0 + j.tp, y(i), j.z}, {1, 0, 0}, j.tp + s->tw);
    if (between > 0.0)
        for (int i = 0; i < j.bolts; ++i) bolts.add({s->tw / 2.0 + j.tp, y(i), -between - j.z}, {1, 0, 0}, j.tp + s->tw);
    bolts.moveTo(model);
    {
        const double x = s->tw / 2.0 + j.tp;
        JointView side{"right", false, {}, {}, {}};
        std::vector<Vec3d> up = {{x, height / 2.0, 0}};
        for (int i = 0; i < j.bolts; ++i) up.push_back({x, y(i), j.z});
        up.push_back({x, -height / 2.0, 0});
        // Beside the plate; with a beam on the other side too, over the beam itself.
        const bool near = between > 0.0;
        if (near) up.front()[2] = up.back()[2] = j.z + j.e2;
        side.dimensions.push_back({true, up, 0, near, near});
        side.dimensions.push_back({true, {up.front(), up.back()}, 1, near, near});
        side.dimensions.push_back({false, {{x, height / 2.0, 0}, {x, y(0), j.z}, {x, height / 2.0, j.z + j.e2}}, 0, false});
        side.dimensions.push_back({false, {{x, -height / 2.0, 0}, {x, on ? axis - s->h / 2.0 + on->bottom : -s->h / 2.0, j.z - j.e2b}}, 0, true});
        if (on) girderDimensions(side, *on, j.girder, *s, axis, j.z - j.e2b, {x, y(0), j.z}, near ? 2 : 0);
        side.callouts.push_back({{x, y(j.bolts - 1), j.z}, boltsText(model), {-28.0, -20.0}});
        JointView end{on || j.column ? "front" : "back", false, {}, {}, {}};  // from the side the joint is seen from
        end.dimensions.push_back({false, {{s->tw / 2.0, height / 2.0, 0}, {x, height / 2.0, 0}}, 0, false});
        end.dimensions.push_back({true, {{-s->b / 2.0, axis + s->h / 2.0, 0}, {-s->b / 2.0, axis - s->h / 2.0, 0}}, 0, false});
        end.welds.push_back({{x, 0, 0}, fillet(j.a), fillet(j.a), false, {-14.0, 10.0}});
        model.views = {side, end, {"isometric", false, {}, {}, {}}};
        if (on) betweenFlanges(model, *on, j.girder, *s, axis, j.z - j.e2b);
    }
    if (!on && !j.column) model.notes.push_back("the support is not known: the plate's welded edge lies on the plane z = 0");
    return model;
}

std::string cleatClash(const CleatJoint& j) {
    const BoltSize* bolt = boltOf(j.size);
    const Fastener* row = fastenerOf(j.size);
    const auto s = rolledDimensions(j.beamKind, j.beamSize);
    const auto angle = rolledDimensions(j.angleKind, j.angleSize);
    if (bolt == nullptr || row == nullptr || !s || !angle) return {};
    const double corner = bolt->acrossFlats / std::sqrt(3.0), washer = row->washerOuter / 2.0, ta = angle->tw;
    if (!j.girder.on && 2.0 * j.e1 + (j.bolts - 1) * j.p1 > s->h - 2.0 * (s->tf + s->r)) return "the angles are taller than the beam's web between the root radii";
    if (j.g - corner < ta + angle->r || j.z - washer < ta + angle->r) return "a bolt's head or washer sits on the angle's root radius";
    // The heads on the support's leg stand up to here; the web's bolts, nuts and washers begin past it.
    if (j.z - std::max(corner, washer) < ta + row->head + 1.0) return "the web's bolts run into the heads of the support's bolts: a larger z";
    if (j.girder.on && j.girder.both) {
        // The nuts of the bolts through the girder's web stand in the angles opposite.
        const auto girder = rolledDimensions(j.girder.kind, j.girder.size);
        if (girder && nutsMeet(*bolt, *row, ta, j.g, 2.0 * ta + girder->tw, j.z, 2.0 * ta + s->tw)) return j.girder.upright ? "the nuts of the bolts through the column's web run into the beam's: a larger z or gauge" : "the nuts of the bolts through the girder run into the web's bolts: a larger z or gauge";
    }
    if (j.column && !j.girder.on) {
        const auto col = rolledDimensions(j.columnKind, j.columnSize);
        if (col && s->tw / 2.0 + j.g - washer < col->tw / 2.0 + col->r) return "the washers sit on the column's root radius: a larger gauge";
    }
    return {};
}

std::optional<JointModel> cleatModel(const CleatJoint& j, double stub, std::string* error) {
    const auto check = checkCleats(j);
    if (!check) return refuse<JointModel>(error, "the angles do not fit the beam or the column, or a size is unknown");
    if (const std::string clash = cleatClash(j); !clash.empty()) return refuse<JointModel>(error, clash);
    const auto s = rolledDimensions(j.beamKind, j.beamSize);
    const auto a = rolledDimensions(j.angleKind, j.angleSize);
    const BoltSize* bolt = boltOf(j.size);
    const auto& on = check->girder;
    if (on && !on->clash.empty()) return refuse<JointModel>(error, on->clash);
    const double axis = axisOver(on, s->h, j.bolts, j.p1);
    // The girder's web between two beams (0: one beam).
    const double between = on && j.girder.both ? rolledDimensions(j.girder.kind, j.girder.size)->tw : 0.0;
    if (j.bolts > 1 && j.p1 < 2.2 * bolt->d0) return refuse<JointModel>(error, "the bolts are nearer each other than 2.2 d0");
    const double height = 2.0 * j.e1 + (j.bolts - 1) * j.p1, face = s->tw / 2.0, ta = a->tw;
    const double onBeam = j.longOnBeam ? a->h : a->b, onSupport = j.longOnBeam ? a->b : a->h;
    const auto y = [&](int i) { return ((j.bolts - 1) / 2.0 - i) * j.p1; };
    JointModel model;
    model.name = "Web angles " + beamName(j.beamKind, j.beamSize) + supportText(j.girder, j.column, j.columnKind, j.columnSize);
    const std::string beamTitle = beamName(j.beamKind, j.beamSize) + " beam";
    JointPart beam{beamTitle, steelPart(beamTitle), {Transform{}}};
    auto profile = section(j.beamKind, j.beamSize, {0, axis, j.gap}, {1, 0, 0}, {0, 1, 0});
    if (!profile) return refuse<JointModel>(error, "the beam is unknown");
    extrude(beam.part, std::move(*profile), beamStub(stub, s->h, on), "Beam");
    Sketch webHoles = at({face, 0, 0}, {0, 1, 0}, {0, 0, 1});
    for (int i = 0; i < j.bolts; ++i) webHoles.circles.push_back({{y(i), j.z}, bolt->d0 / 2.0});
    feature(beam.part, FeatureType::Cut, webHoles, s->tw, "Bolt holes");
    if (on) cutNotches(beam.part, *on, *s, axis, j.gap);
    if (on) trimFlanges(beam.part, *on, *s, axis, j.gap);
    if (between > 0.0) beam.places.push_back(beamOpposite(between));
    model.parts.push_back(std::move(beam));
    // One angle, its corner on the web's face at the support; the other is it turned half round the
    // beam's axis. The section's long leg stands along its second axis.
    const std::string angleName = "Angle L " + j.angleSize + " x " + text(height);
    JointPart cleat{angleName, steelPart(angleName), {Transform{}, Transform{}}};
    cleat.places[1].m = {-1, 0, 0, 0, 0, -1, 0, 0, 0, 0, 1, 0};
    if (between > 0.0)
        for (int i = 0; i < 2; ++i) cleat.places.push_back(jointOpposite(between) * Transform(cleat.places[i]));
    // Grown along x × y of the sketch: up with the long leg on the support, down with it on the web.
    auto body = j.longOnBeam ? section(j.angleKind, j.angleSize, {face, height / 2.0, 0}, {1, 0, 0}, {0, 0, 1})
                             : section(j.angleKind, j.angleSize, {face, -height / 2.0, 0}, {0, 0, 1}, {1, 0, 0});
    if (!body) return refuse<JointModel>(error, "the angle is unknown");
    extrude(cleat.part, std::move(*body), height, "Angle bar");
    Sketch inWeb = at({face + ta, 0, 0}, {0, 1, 0}, {0, 0, 1});
    inWeb.circles = webHoles.circles;
    feature(cleat.part, FeatureType::Cut, std::move(inWeb), ta, "Bolt holes");
    Sketch inFace = at({0, 0, ta}, {1, 0, 0}, {0, 1, 0});
    for (int i = 0; i < j.bolts; ++i) inFace.circles.push_back({{face + j.g, y(i)}, bolt->d0 / 2.0});
    feature(cleat.part, FeatureType::Cut, std::move(inFace), ta, "Bolt holes");
    cleat.plateFrom = "right";
    cleat.plateAlso = "front";
    model.plates = "angles";
    cleat.grade = j.angleGrade;
    model.parts.push_back(std::move(cleat));

    BoltSet bolts(j.size, j.boltClass);
    for (int i = 0; i < j.bolts; ++i) bolts.add({face + ta, y(i), j.z}, {1, 0, 0}, 2.0 * ta + s->tw);
    if (between > 0.0)
        for (int i = 0; i < j.bolts; ++i) bolts.add({face + ta, y(i), -between - j.z}, {1, 0, 0}, 2.0 * ta + s->tw);
    const double x = face + ta, top = height / 2.0;
    JointView side{"right", false, {}, {}, {}}, front{"front", false, {}, {}, {}};
    std::vector<Vec3d> up = {{x, top, onBeam}};
    for (int i = 0; i < j.bolts; ++i) up.push_back({x, y(i), j.z});
    up.push_back({x, -top, onBeam});
    side.dimensions.push_back({true, up, 0, true, true});
    side.dimensions.push_back({true, {up.front(), up.back()}, 1, true, true});
    side.dimensions.push_back({false, {{x, top, 0}, {x, y(0), j.z}, {x, top, onBeam}}, 0, false});
    side.dimensions.push_back({false, {{x, -top, 0}, {x, on ? axis - s->h / 2.0 + on->bottom : -s->h / 2.0, j.gap}}, 0, true});
    const double across = face + j.g;
    front.dimensions.push_back({true, {{-s->b / 2.0, axis + s->h / 2.0, 0}, {-s->b / 2.0, axis - s->h / 2.0, 0}}, 0, true});
    if (on) girderDimensions(side, *on, j.girder, *s, axis, j.gap, {x, y(0), j.z}, 2);
    if (on) {
        auto girder = girderPart(j.girder, *s, axis);
        const auto web = rolledDimensions(j.girder.kind, j.girder.size);
        if (!girder || !web) return refuse<JointModel>(error, j.girder.upright ? "the column is unknown" : "the girder is unknown");
        Sketch holes = at({0, 0, 0}, {1, 0, 0}, {0, 1, 0});
        for (int i = 0; i < j.bolts; ++i)
            for (const double side1 : {-across, across}) {
                holes.circles.push_back({{side1, y(i)}, bolt->d0 / 2.0});
                bolts.add({side1, y(i), ta}, {0, 0, 1}, (between > 0.0 ? 2.0 : 1.0) * ta + web->tw);
            }
        feature(girder->part, FeatureType::Cut, std::move(holes), web->tw, "Bolt holes");
        model.parts.insert(model.parts.begin() + 1, std::move(*girder));
        front.dimensions.push_back({false, {{-across, y(0), ta}, {across, y(0), ta}}, 0, false});
    } else if (j.column) {
        const auto col = rolledDimensions(j.columnKind, j.columnSize);
        const std::string columnName = beamName(j.columnKind, j.columnSize) + " column";
        JointPart column{columnName, steelPart(columnName), {Transform{}}};
        const double reach = s->h / 2.0 + stubOf(0.0, col->h) / 2.0;
        auto upright = section(j.columnKind, j.columnSize, {0, reach, -col->h / 2.0}, {1, 0, 0}, {0, 0, 1});
        if (!upright) return refuse<JointModel>(error, "the column is unknown");
        extrude(column.part, std::move(*upright), 2.0 * reach, "Column");
        Sketch holes = at({0, 0, 0}, {1, 0, 0}, {0, 1, 0});
        for (int i = 0; i < j.bolts; ++i)
            for (const double side1 : {-across, across}) holes.circles.push_back({{side1, y(i)}, bolt->d0 / 2.0});
        feature(column.part, FeatureType::Cut, std::move(holes), col->tf, "Bolt holes");
        model.parts.insert(model.parts.begin() + 1, std::move(column));
        for (int i = 0; i < j.bolts; ++i)
            for (const double side1 : {-across, across}) bolts.add({side1, y(i), ta}, {0, 0, 1}, ta + col->tf);
        front.dimensions.push_back({false, {{-across, y(0), ta}, {across, y(0), ta}}, 0, false});
    } else {
        model.notes.push_back("the support is not known: the angles' backs lie on the plane z = 0, without bolts to it");
        front.dimensions.push_back({false, {{-across, y(0), 0}, {across, y(0), 0}}, 0, false});
    }
    front.dimensions.push_back({false, {{-face - onSupport, top, 0}, {face + onSupport, top, 0}}, 1, false});
    bolts.moveTo(model);
    std::vector<std::string> named;
    for (const JointPart& each : model.parts)
        if (const std::string head = "Hex bolt ISO 4014 - "; each.name.rfind(head, 0) == 0) named.push_back(each.name.substr(head.size()));
    side.callouts.push_back({{x, y(j.bolts - 1), j.z}, std::to_string((between > 0.0 ? 2 : 1) * j.bolts) + "\xC3\x97 " + named.front(), {-30.0, -(j.e1 + s->h / 2.0 - top) / 5.0 - 8.0}});
    // Its text under the girder, clear of its edge.
    const double under = on && !on->upright ? -(axis + s->h / 2.0 + j.girder.drop - rolledDimensions(j.girder.kind, j.girder.size)->h - y(j.bolts - 1)) / 5.0 + 8.0 : 24.0;
    if (on || j.column)
        front.callouts.push_back({{-across, y(j.bolts - 1), ta}, std::to_string(2 * j.bolts) + "\xC3\x97 " + named.back(), {-26.0, -under}});
    model.views = {side, front, {"isometric", false, {}, {}, {}}};
    if (on) betweenFlanges(model, *on, j.girder, *s, axis, j.gap);
    return model;
}

std::string headerPlateClash(const HeaderPlateJoint& j) {
    const Fastener* row = fastenerOf(j.size);
    const auto s = rolledDimensions(j.beamKind, j.beamSize);
    if (row == nullptr || !s) return {};
    const double washer = row->washerOuter / 2.0;
    if (!j.girder.on && 2.0 * j.e1 + (j.bolts - 1) * j.p1 > s->h - 2.0 * (s->tf + s->r)) return "the plate is taller than the beam's web between the root radii";
    if (j.w / 2.0 - washer < s->tw / 2.0 + std::sqrt(2.0) * j.a) return "the washers sit on the welds: the lines of bolts further apart";
    if (j.column && !j.girder.on) {
        const auto col = rolledDimensions(j.columnKind, j.columnSize);
        if (col && j.w / 2.0 - washer < col->tw / 2.0 + col->r) return "the washers sit on the column's root radius: a larger gauge";
    }
    return {};
}

std::optional<JointModel> headerPlateModel(const HeaderPlateJoint& j, double stub, std::string* error) {
    const auto check = checkHeaderPlate(j);
    if (!check) return refuse<JointModel>(error, "the plate does not fit the beam or the column, or a size is unknown");
    if (const std::string clash = headerPlateClash(j); !clash.empty()) return refuse<JointModel>(error, clash);
    const auto s = rolledDimensions(j.beamKind, j.beamSize);
    const BoltSize* bolt = boltOf(j.size);
    const auto& on = check->girder;
    if (on && !on->clash.empty()) return refuse<JointModel>(error, on->clash);
    if (j.bolts > 1 && j.p1 < 2.2 * bolt->d0) return refuse<JointModel>(error, "the bolts are nearer each other than 2.2 d0");
    const double axis = axisOver(on, s->h, j.bolts, j.p1), height = check->height, half = check->width / 2.0, across = j.w / 2.0;
    // The girder's web between two beams (0: one beam).
    const double between = on && j.girder.both ? rolledDimensions(j.girder.kind, j.girder.size)->tw : 0.0;
    const auto y = [&](int i) { return ((j.bolts - 1) / 2.0 - i) * j.p1; };
    JointModel model;
    model.name = "Header plate " + beamName(j.beamKind, j.beamSize) + supportText(j.girder, j.column, j.columnKind, j.columnSize);
    const std::string beamTitle = beamName(j.beamKind, j.beamSize) + " beam";
    JointPart beam{beamTitle, steelPart(beamTitle), {Transform{}}};
    auto profile = section(j.beamKind, j.beamSize, {0, axis, j.tp}, {1, 0, 0}, {0, 1, 0});
    if (!profile) return refuse<JointModel>(error, "the beam is unknown");
    extrude(beam.part, std::move(*profile), beamStub(stub, s->h, on), "Beam");
    if (on) cutNotches(beam.part, *on, *s, axis, j.tp);
    if (on) trimFlanges(beam.part, *on, *s, axis, j.tp);
    if (between > 0.0) beam.places.push_back(beamOpposite(between));
    model.parts.push_back(std::move(beam));
    // What the bolts go through: the support, its holes and the grip.
    const auto holesAt = [&](double z) {
        Sketch holes = at({0, 0, z}, {1, 0, 0}, {0, 1, 0});
        for (int i = 0; i < j.bolts; ++i)
            for (const double x : {-across, across}) holes.circles.push_back({{x, y(i)}, bolt->d0 / 2.0});
        return holes;
    };
    double grip = 0.0;
    if (on) {
        auto girder = girderPart(j.girder, *s, axis);
        if (!girder) return refuse<JointModel>(error, j.girder.upright ? "the column is unknown" : "the girder is unknown");
        const double web = rolledDimensions(j.girder.kind, j.girder.size)->tw;
        feature(girder->part, FeatureType::Cut, holesAt(0.0), web, "Bolt holes");
        model.parts.push_back(std::move(*girder));
        grip = web + (between > 0.0 ? 2.0 : 1.0) * j.tp;
    } else if (j.column) {
        const auto col = rolledDimensions(j.columnKind, j.columnSize);
        const std::string columnName = beamName(j.columnKind, j.columnSize) + " column";
        JointPart column{columnName, steelPart(columnName), {Transform{}}};
        const double reach = s->h / 2.0 + stubOf(0.0, col->h) / 2.0;
        auto upright = section(j.columnKind, j.columnSize, {0, reach, -col->h / 2.0}, {1, 0, 0}, {0, 0, 1});
        if (!upright) return refuse<JointModel>(error, "the column is unknown");
        extrude(column.part, std::move(*upright), 2.0 * reach, "Column");
        feature(column.part, FeatureType::Cut, holesAt(0.0), col->tf, "Bolt holes");
        model.parts.push_back(std::move(column));
        grip = col->tf + j.tp;
    } else {
        model.notes.push_back("the support is not known: the plate's back lies on the plane z = 0, without bolts");
    }
    JointPart plate{"Header plate " + text(check->width) + " x " + text(height) + " x " + text(j.tp), steelPart("Header plate"), {Transform{}}};
    Sketch body = holesAt(0.0);
    rectangle(body, -half, -height / 2.0, half, height / 2.0);
    extrude(plate.part, std::move(body), j.tp, "Loose plate");
    const double leg = j.a * std::sqrt(2.0);
    for (const double side : {1.0, -1.0}) {
        const double face = side * s->tw / 2.0;
        Sketch weld = at({0, -height / 2.0, 0}, {0, 0, 1}, {1, 0, 0});
        outline(weld, {{j.tp, face}, {j.tp, face + side * leg}, {j.tp + leg, face}});
        extrude(plate.part, std::move(weld), height, "Weld");
    }
    plate.part.setName(plate.name);
    plate.plateFrom = "back";  // the face without the welds
    plate.grade = j.plateGrade;
    if (between > 0.0) plate.places.push_back(jointOpposite(between));
    model.parts.push_back(std::move(plate));
    BoltSet bolts(j.size, j.boltClass);
    if (grip > 0.0)
        for (int i = 0; i < j.bolts; ++i)
            for (const double x : {-across, across}) bolts.add({x, y(i), j.tp}, {0, 0, 1}, grip);
    bolts.moveTo(model);
    JointView side{"right", false, {}, {}, {}}, front{"front", false, {}, {}, {}};
    const double top = height / 2.0;
    std::vector<Vec3d> up = {{half, top, j.tp}};
    for (int i = 0; i < j.bolts; ++i) up.push_back({across, y(i), j.tp});
    up.push_back({half, -top, j.tp});
    side.dimensions.push_back({true, up, 0, true, true});
    side.dimensions.push_back({true, {up.front(), up.back()}, 1, true, true});
    side.dimensions.push_back({false, {{half, -top, 0}, {half, -top, j.tp}}, 0, true});
    if (on) girderDimensions(side, *on, j.girder, *s, axis, j.tp, {across, y(0), j.tp}, 2);
    // Between two bolts; on a girder its symbol stands over the flanges.
    const double at1 = y(0) - (j.bolts > 1 ? j.p1 / 2.0 : 0.0);
    const double over = on && !on->upright ? (std::max(axis + s->h / 2.0, axis + s->h / 2.0 + j.girder.drop) - at1) / 5.0 + 12.0 : 16.0;
    side.welds.push_back({{s->tw / 2.0, at1, j.tp + leg / 2.0}, fillet(j.a), fillet(j.a), false, {14.0, over}});
    front.dimensions.push_back({true, {{-s->b / 2.0, axis + s->h / 2.0, 0}, {-s->b / 2.0, axis - s->h / 2.0, 0}}, 0, true});
    front.dimensions.push_back({false, {{-across, y(0), j.tp}, {across, y(0), j.tp}}, 0, false});
    front.dimensions.push_back({false, {{-half, top, 0}, {half, top, 0}}, 1, false});
    // The bolts' text under the girder, clear of its edge.
    const double under = on && !on->upright ? -(axis + s->h / 2.0 + j.girder.drop - rolledDimensions(j.girder.kind, j.girder.size)->h - y(j.bolts - 1)) / 5.0 + 8.0 : 24.0;
    if (grip > 0.0) front.callouts.push_back({{-across, y(j.bolts - 1), j.tp}, boltsText(model), {-26.0, -under}});
    model.views = {side, front, {"isometric", false, {}, {}, {}}};
    if (on) betweenFlanges(model, *on, j.girder, *s, axis, j.tp);
    return model;
}

std::string braceClash(const BraceJoint& j) {
    const BoltSize* bolt = boltOf(j.size);
    const Fastener* row = fastenerOf(j.size);
    const auto at = braceGeometry(j);
    if (bolt == nullptr || row == nullptr || !at) return {};
    const double corner = bolt->acrossFlats / std::sqrt(3.0), washer = row->washerOuter / 2.0;
    if (at->tube) {
        if (at->tongueWidth < at->depth + 2.0 * j.at * std::sqrt(2.0)) return "the tongue plate is not wider than the tube with its welds";
        if (j.e1 + 10.0 < washer) return "the bolts run into the tube's end";
        double h = 0.0, b = 0.0, t = 0.0;
        if (j.cross && std::sscanf(j.braceSize.c_str(), "%lf x %lf x %lf", &h, &b, &t) >= 2) {
            // The centre plate passes the tube beside its axis: its welds on the wall's flat, a round one's sides.
            const double outside = j.tg + j.tt / 2.0 + j.a * std::sqrt(2.0);
            const double flat = j.braceKind == ToolboxKind::RoundTube ? 0.4 * h : b / 2.0 - 2.0 * t;
            if (outside > flat) return "the tube is too narrow for the centre plate beside its axis";
        }
    } else {
        const auto angle = rolledDimensions(j.braceKind, j.braceSize);
        if (at->g - std::max(corner, washer) < angle->tw + angle->r) return "a bolt's head or washer sits on the angle's root radius";
    }
    return {};
}

namespace {

// Where the bolts of a brace's end lie: along it from the corner, and aside.
std::vector<Point2> braceHoles(const BraceJoint& j, double first) {
    std::vector<Point2> holes;
    for (int i = 0; i < j.rows; ++i)
        for (int k = 0; k < j.columns; ++k) holes.push_back({first + i * j.p1, (k - (j.columns - 1) / 2.0) * j.p2});
    return holes;
}

JointPart gussetPart(const BraceJoint& j, const BraceGeometry& g, const std::vector<Point2>& holes) {
    double width = 0.0, height = 0.0, low = 0.0;
    for (const Point2& each : g.gusset) {
        width = std::max(width, each.x);
        height = std::max(height, each.y);
        low = std::min(low, each.y);
    }
    const std::string name = "Gusset plate " + text(std::ceil(width)) + " x " + text(std::ceil(height - low)) + " x " + text(j.tg);
    JointPart gusset{name, steelPart(name), {Transform{}}};
    Sketch body = at({-j.tg / 2.0, 0, 0}, {0, 1, 0}, {0, 0, 1});
    std::vector<Point2> turned;
    for (const Point2& each : g.gusset) turned.push_back({each.y, each.x});
    outline(body, turned);
    const double turn = j.angle * kPi / 180.0, cosA = std::cos(turn), sinA = std::sin(turn);
    for (const Point2& each : holes)
        body.circles.push_back({{each.x * sinA + each.y * cosA, each.x * cosA - each.y * sinA}, boltOf(j.size)->d0 / 2.0});
    extrude(gusset.part, std::move(body), j.tg, "Loose plate");
    gusset.plateFrom = "right";
    gusset.grade = j.gussetGrade;
    gusset.corners = true;
    return gusset;
}

// The plate in a tube's slot, drawn flat from its free end; tongueLay puts it on the gusset's face,
// its x down the joint, its thickness across, its length along the brace from 'start'.
JointPart tonguePart(const BraceJoint& j, const BraceGeometry& g, const std::vector<Point2>& holes) {
    const double length = g.tubeEnd + g.slot - g.end;
    const std::string name = "Tongue plate " + text(length) + " x " + text(g.tongueWidth) + " x " + text(j.tt);
    JointPart tongue{name, steelPart(name), {}};
    Sketch flat = level(0.0);
    rectangle(flat, 0.0, -g.tongueWidth / 2.0, length, g.tongueWidth / 2.0);
    for (const Point2& each : holes) flat.circles.push_back({{each.x - g.end, each.y}, boltOf(j.size)->d0 / 2.0});
    extrude(tongue.part, std::move(flat), j.tt, "Loose plate");
    tongue.plateFrom = "top";
    tongue.grade = j.gussetGrade;
    return tongue;
}
Transform tongueLay(double across, double start) {
    Transform lay;
    lay.m = {0, 1, 0, across, -1, 0, 0, 0, 0, 0, 1, start};
    return lay;
}

// How high a tube's wall stands off its middle where a fillet 'leg' beyond x ends.
double wallAt(const BraceJoint& j, double depth, double x) {
    return j.braceKind == ToolboxKind::RoundTube ? std::sqrt(std::max(depth * depth / 4.0 - x * x, 0.0)) : depth / 2.0;
}

// A tube's end at z = 'end' slotted for the tongue, with its four fillets; 'way' into the tube.
void tubeEnd(Document& part, const BraceJoint& j, const BraceGeometry& g, double middle, double end, double way) {
    const double past = g.slot + 2.0, from = way > 0.0 ? end : end - g.slot;  // a little past the tongue
    Sketch slit = at({0, 0, way > 0.0 ? end + past : end}, {1, 0, 0}, {0, 1, 0});
    rectangle(slit, middle - j.tt / 2.0 - 0.5, -g.depth, middle + j.tt / 2.0 + 0.5, g.depth);
    feature(part, FeatureType::Cut, std::move(slit), past, "Tube slot");
    const double leg = j.at * std::sqrt(2.0);
    // On a round tube the fillet starts where its far toe meets the wall.
    const double wall = wallAt(j, g.depth, j.tt / 2.0 + leg);
    for (const double side : {1.0, -1.0})
        for (const double over : {1.0, -1.0}) {
            Sketch weld = at({0, 0, from}, {1, 0, 0}, {0, 1, 0});
            const double x = middle + side * j.tt / 2.0;
            outline(weld, {{x, over * wall}, {x + side * leg, over * wall}, {x, over * (g.depth / 2.0 + leg)}});
            extrude(part, std::move(weld), g.slot, "Weld");
        }
}

// Into the model; pieces of a part already there join it.
void join(JointModel& model, JointPart part) {
    const auto same = std::find_if(model.parts.begin(), model.parts.end(), [&](const JointPart& each) { return each.name == part.name; });
    if (same == model.parts.end()) model.parts.push_back(std::move(part));
    else same->places.insert(same->places.end(), part.places.begin(), part.places.end());
}

// The joint of the beam to the column in the brace's frame: the beam's top at y = 0.
std::optional<JointModel> beamJointModel(const BraceJoint& j, std::string* error) {
    return j.finPlate ? finPlateModel(*j.finPlate, 0.0, error) : j.cleats ? cleatModel(*j.cleats, 0.0, error) : headerPlateModel(*j.headerPlate, 0.0, error);
}
// Its holes: in the beam's web at both ends (or, 'width' 0, the near one; none with a header plate), in the column's flange at
// the beams' heights.
void beamJointHoles(const BraceJoint& j, double width, const std::vector<double>& middles, Document& beam, Document& column) {
    const auto s = rolledDimensions(j.beamKind, j.beamSize);
    const auto& h = j.headerPlate;
    const int bolts = j.finPlate ? j.finPlate->bolts : j.cleats ? j.cleats->bolts : h->bolts;
    const double p1 = j.finPlate ? j.finPlate->p1 : j.cleats ? j.cleats->p1 : h->p1, z = j.finPlate ? j.finPlate->z : j.cleats ? j.cleats->z : 0.0;
    const double hole = boltOf(j.finPlate ? j.finPlate->size : j.cleats ? j.cleats->size : h->size)->d0 / 2.0;
    const auto y = [&](int i) { return ((bolts - 1) / 2.0 - i) * p1; };
    Sketch web = at({s->tw / 2.0, 0, 0}, {0, 1, 0}, {0, 0, 1});
    for (int i = 0; i < bolts; ++i) {
        web.circles.push_back({{-s->h / 2.0 + y(i), z}, hole});
        if (width > 0.0) web.circles.push_back({{-s->h / 2.0 + y(i), width - z}, hole});
    }
    if (!h) feature(beam, FeatureType::Cut, std::move(web), s->tw, "Web holes");
    if (j.finPlate) return;
    Sketch flange = at({0, 0, 0}, {1, 0, 0}, {0, 1, 0});
    const double across = h ? h->w / 2.0 : s->tw / 2.0 + j.cleats->g;
    for (const double middle : middles)
        for (int i = 0; i < bolts; ++i)
            for (const double x : {-across, across}) flange.circles.push_back({{x, middle + y(i)}, hole});
    feature(column, FeatureType::Cut, std::move(flange), rolledDimensions(j.columnKind, j.columnSize)->tf, "Flange holes");
}
// Its plate or angles and bolts at each of the corners, and a detail of it.
void joinBeamJoint(JointModel& model, const BraceJoint& j, JointModel made, const std::vector<Transform>& corners, double denominator, char letter) {
    const double h = rolledDimensions(j.beamKind, j.beamSize)->h;
    const Transform down = Transform::translation(0, -h / 2.0, 0);
    made.parts.erase(made.parts.begin(), made.parts.begin() + (j.finPlate && !j.finPlate->column ? 1 : 2));  // the beam and the column are ours
    for (JointPart& part : made.parts) {
        std::vector<Transform> places;
        for (const Transform& corner : corners)
            for (const Transform& each : part.places) places.push_back(corner * down * each);
        part.places = std::move(places);
        join(model, std::move(part));
    }
    JointView detail = made.views.front();
    const auto lower = [&](Vec3d& p) { p[1] -= h / 2.0; };
    for (JointDimension& each : detail.dimensions) {
        std::for_each(each.points.begin(), each.points.end(), lower);
        if (!each.vertical && !each.before) {  // over a detail stands its letter
            each.before = true;
            each.row = 1;
        }
    }
    for (JointCallout& each : detail.callouts) lower(each.at);
    for (auto& each : detail.welds) {  // their symbols clear of the detail's circle
        lower(each.at);
        each.lean = {0.4 * h / denominator, 0.62 * h / denominator};
    }
    detail.about = {0, -h / 2.0, 0.1 * h};
    detail.radius = 0.62 * h;
    detail.denominator = denominator;
    detail.letter = letter;
    model.views.insert(model.views.end() - 1, std::move(detail));
}

// Two braces crossing in a bay: its columns, beams, gussets and both braces.
std::optional<JointModel> crossModel(const BraceJoint& given, std::string* error) {
    const BraceJoint j = braceInBay(given);
    if (!checkBrace(given)) return refuse<JointModel>(error, "the brace does not fit its gusset, or a size is unknown");
    if (const std::string clash = braceClash(given); !clash.empty()) return refuse<JointModel>(error, clash);
    const BraceGeometry g = *braceGeometry(given);
    const BoltSize* bolt = boltOf(j.size);
    if ((j.rows > 1 && j.p1 < 2.2 * bolt->d0) || (j.columns > 1 && j.p2 < 2.2 * bolt->d0))
        return refuse<JointModel>(error, "the bolts are nearer each other than 2.2 d0");
    std::optional<JointModel> beamJoint;
    if (j.beamHeld()) {
        if (checkBrace(given)->beamJoint <= 0.0) return refuse<JointModel>(error, "the beam's joint to the column does not fit the beam or the column");
        beamJoint = beamJointModel(j, error);
        if (!beamJoint) return std::nullopt;
    }
    const double turn = j.angle * kPi / 180.0, cosA = std::cos(turn), sinA = std::sin(turn), face = j.tg / 2.0;
    const double W = j.bay, H = j.storey, L = g.diagonal;
    const Transform lean = Transform::rotation(1, 0, 0, -turn);
    // The bay's half turns: about the upright axis through its middle, and about the one square to it.
    const Transform about = Transform::translation(0, 0, W) * Transform::rotation(0, 1, 0, kPi);
    const Transform over = Transform::translation(0, H, W) * Transform::rotation(1, 0, 0, kPi);
    const std::vector<Transform> corners = {Transform{}, about, over, over * about};
    const std::vector<Point2> holes = braceHoles(j, g.first);
    const std::string braceName = beamName(j.braceKind, j.braceSize);
    JointModel model;
    model.large = true;
    model.bars = "braces";
    model.name = "Cross bracing " + braceName + " - " + text(W) + " x " + text(H);

    const auto col = rolledDimensions(j.columnKind, j.columnSize);
    const auto beam = rolledDimensions(j.beamKind, j.beamSize);
    const double leg = j.a * std::sqrt(2.0), past = beam->h + 150.0;
    const std::string columnName = beamName(j.columnKind, j.columnSize) + " column", beamTitle = beamName(j.beamKind, j.beamSize) + " beam";
    JointPart column{columnName, steelPart(columnName), {Transform{}, about}};
    auto upright = section(j.columnKind, j.columnSize, {0, H + past, -col->h / 2.0}, {1, 0, 0}, {0, 0, 1});
    if (!upright) return refuse<JointModel>(error, "the column is unknown");
    extrude(column.part, std::move(*upright), H + 2.0 * past, "Column");
    JointPart lying{beamTitle, steelPart(beamTitle), {Transform{}, over}};
    auto flat = section(j.beamKind, j.beamSize, {0, -beam->h / 2.0, j.gap}, {1, 0, 0}, {0, 1, 0});
    if (!flat) return refuse<JointModel>(error, "the beam is unknown");
    extrude(lying.part, std::move(*flat), W - 2.0 * j.gap, "Beam");
    for (const double side : {1.0, -1.0}) {
        for (const double from : {g.snipe, H - g.onColumn}) {
            Sketch weld = at({0, from, 0}, {0, 0, 1}, {1, 0, 0});
            outline(weld, {{0, side * face}, {0, side * (face + leg)}, {leg, side * face}});
            extrude(column.part, std::move(weld), g.onColumn - g.snipe, "Weld");
        }
        for (const double from : {g.snipe, W - g.onBeam}) {
            Sketch weld = at({0, 0, from}, {1, 0, 0}, {0, 1, 0});
            outline(weld, {{side * face, 0}, {side * (face + leg), 0}, {side * face, leg}});
            extrude(lying.part, std::move(weld), g.onBeam - g.snipe, "Weld");
        }
    }
    if (beamJoint) beamJointHoles(j, W, {-beam->h / 2.0, H + beam->h / 2.0}, lying.part, column.part);
    model.parts.push_back(std::move(column));
    model.parts.push_back(std::move(lying));
    JointPart gusset = gussetPart(j, g, holes);
    gusset.places = corners;
    model.parts.push_back(std::move(gusset));

    BoltSet bolts(j.size, j.boltClass);
    // A bolt of the first brace by its place along and aside; the second's is that turned about.
    const auto put = [&](double across, double aside, double along1) {
        return Vec{across, along1 * sinA + aside * cosA, along1 * cosA - aside * sinA};
    };
    const auto pair = [&](double across, const Point2& at1, double grip) {
        const Vec p = put(across, at1.y, at1.x);
        bolts.add(p, {1, 0, 0}, grip);
        bolts.add({-p[0], p[1], W - p[2]}, {-1, 0, 0}, grip);
    };
    if (g.tube) {
        const double middle = face + j.tt / 2.0;
        const auto tubeOf = [&](double from, double to, bool whole) {
            const std::string name = braceName + " brace x " + text(std::round((to - from) * 10.0) / 10.0);
            JointPart bar{name, steelPart(name), {}};
            auto profile = section(j.braceKind, j.braceSize, {middle, 0, from}, {0, 1, 0}, {-1, 0, 0});
            extrude(bar.part, std::move(*profile), to - from, "Brace");
            tubeEnd(bar.part, j, g, middle, from, 1.0);
            tubeEnd(bar.part, j, g, middle, to, -1.0);
            bar.plateFrom = "right";
            bar.bar = bar.corners = true;
            bar.remark = whole && j.tt != j.tg ? "slots " + text(j.tt + 1.0) + " mm wide, in the middle " + text(j.tg + 1.0) + " mm"
                                               : "slots " + text(j.tt + 1.0) + " mm wide";
            bar.grade = j.braceGrade;
            return bar;
        };
        // The one that runs through, with the centre plate's slots and welds.
        JointPart whole = tubeOf(g.tubeEnd, L - g.tubeEnd, true);
        whole.places = {lean};
        // The other's direction seen in this one's frame: aside and along.
        const double sin2 = std::sin(2.0 * turn), cos2 = -std::cos(2.0 * turn);
        const double reach = (g.depth / 2.0 + g.gussetWidth) / sin2 + 5.0, wide = g.gussetWidth / 2.0;
        Sketch through = at({face + 0.5, 0, 0}, {0, 1, 0}, {0, 0, 1});
        std::vector<Point2> window;
        for (const auto& [a, w] : std::vector<std::pair<double, double>>{{-reach, -wide}, {reach, -wide}, {reach, wide}, {-reach, wide}})
            window.push_back({a * sin2 - w * cos2, L / 2.0 + a * cos2 + w * sin2});
        outline(through, window);
        feature(whole.part, FeatureType::Cut, std::move(through), j.tg + 1.0, "Tube slot");
        for (const double up : {1.0, -1.0})
            for (const double side : {1.0, -1.0}) {
                const double x = side * face, wall = wallAt(j, g.depth, std::max(std::fabs(x - middle), std::fabs(x + side * leg - middle)));
                const double top = std::max(wallAt(j, g.depth, std::fabs(x - middle)), wall) + leg;
                Sketch weld = at({0, 0, L / 2.0 + up * g.depth / 2.0 * cos2 / sin2 - g.centreSlot / 2.0}, {1, 0, 0}, {0, 1, 0});
                outline(weld, {{x, up * wall}, {x + side * leg, up * wall}, {x, up * top}});
                extrude(whole.part, std::move(weld), g.centreSlot, "Weld");
            }
        // The other in two halves, one part four times turned: its tongues at both ends alike.
        const double inner = L / 2.0 - g.centreHalf - 10.0;
        JointPart half = tubeOf(g.tubeEnd, inner, false);
        const Transform second = about * lean, back = Transform::translation(0, 0, L) * Transform::rotation(1, 0, 0, kPi);
        half.places = {second, second * back};
        JointPart tongue = tonguePart(j, g, holes);
        const Transform outer = tongueLay(face, g.end);
        // The inner tongue: the outer one turned end for end about the half's middle.
        const Transform inside = Transform::translation(0, 0, g.end + L / 2.0 - g.centreEnd) * Transform::rotation(1, 0, 0, kPi);
        for (const Transform& each : {lean, lean * back, second, second * back, second * inside, second * back * inside})
            tongue.places.push_back(each * outer);
        const std::string centreName = "Centre plate " + text(2.0 * g.centreHalf) + " x " + text(g.gussetWidth) + " x " + text(j.tg);
        JointPart centre{centreName, steelPart(centreName), {}};
        Sketch sheet = level(0.0);
        rectangle(sheet, -g.centreHalf, -wide, g.centreHalf, wide);
        for (const Point2& each : braceHoles(j, g.centreFirst))
            for (const double side : {1.0, -1.0}) sheet.circles.push_back({{side * each.x, each.y}, bolt->d0 / 2.0});
        extrude(centre.part, std::move(sheet), j.tg, "Loose plate");
        centre.places = {second * tongueLay(-face, L / 2.0)};
        centre.plateFrom = "top";
        centre.grade = j.gussetGrade;
        for (JointPart* each : {&whole, &half, &tongue, &centre}) model.parts.push_back(std::move(*each));
        for (const Point2& each : holes) {
            pair(face + j.tt, each, j.tg + j.tt);
            pair(face + j.tt, {L - each.x, each.y}, j.tg + j.tt);
        }
        for (const Point2& each : braceHoles(j, g.centreFirst))
            for (const double side : {1.0, -1.0}) {
                const Vec p = put(face + j.tt, each.y, L / 2.0 + side * each.x);
                bolts.add({-p[0], p[1], W - p[2]}, {-1, 0, 0}, j.tg + j.tt);
            }
    } else {
        const auto angle = rolledDimensions(j.braceKind, j.braceSize);
        const double ta = angle->tw, length = L - 2.0 * g.end;
        const std::string name = braceName + " brace x " + text(std::round(length * 10.0) / 10.0);
        JointPart bar{name, steelPart(name), {lean, about * lean}};
        const Vec out = {1, 0, 0}, down = {0, -1, 0};
        const Vec& x = j.longOnGusset ? out : down;
        const Vec& y = j.longOnGusset ? down : out;
        auto profile = section(j.braceKind, j.braceSize, {face, g.g, cross(x, y)[2] > 0.0 ? g.end : L - g.end}, x, y);
        extrude(bar.part, std::move(*profile), length, "Brace");
        Sketch in = at({face + ta, 0, 0}, {0, 1, 0}, {0, 0, 1});
        in.circles.push_back({{0.0, L / 2.0}, bolt->d0 / 2.0});
        for (const Point2& each : holes)
            for (const double along1 : {each.x, L - each.x}) in.circles.push_back({{each.y, along1}, bolt->d0 / 2.0});
        feature(bar.part, FeatureType::Cut, std::move(in), ta, "Bolt holes");
        bar.plateFrom = "right";
        bar.bar = true;
        bar.grade = j.braceGrade;
        model.parts.push_back(std::move(bar));
        const std::string packName = "Pack " + text(2.0 * j.e1) + " x " + text(2.0 * j.e1) + " x " + text(j.tg);
        JointPart pack{packName, steelPart(packName), {lean * tongueLay(-face, L / 2.0)}};
        Sketch square = level(0.0);
        rectangle(square, -j.e1, -j.e1, j.e1, j.e1);
        square.circles.push_back({{0.0, 0.0}, bolt->d0 / 2.0});
        extrude(pack.part, std::move(square), j.tg, "Loose plate");
        pack.plateFrom = "top";
        pack.grade = j.gussetGrade;
        model.parts.push_back(std::move(pack));
        for (const Point2& each : holes) {
            pair(face + ta, each, j.tg + ta);
            pair(face + ta, {L - each.x, each.y}, j.tg + ta);
        }
        bolts.add(put(face + ta, 0.0, L / 2.0), {1, 0, 0}, j.tg + 2.0 * ta);
    }
    bolts.moveTo(model);
    if (!beamJoint) model.notes.push_back("the joint of the beam to the column is not in the model");

    const auto on = [&](double along1, double aside) { const Vec p = put(face, aside, along1); return Vec3d{p[0], p[1], p[2]}; };
    JointView side;
    side.from = "right";
    side.dimensions.push_back({false, {{face, -beam->h, 0}, {face, -beam->h, W}}, 0, true});
    side.dimensions.push_back({true, {{face, 0, 0}, {face, H, 0}}, 0, false});
    side.axes.push_back({on(0.0, 0.0), on(L, 0.0)});
    side.axes.push_back({Vec3d{face, 0, W}, Vec3d{face, H, 0}});
    // The corner and the crossing, larger.
    JointView corner;
    corner.from = "right";
    corner.radius = 1.15 * std::hypot(g.onColumn, g.onBeam) / 1.4 + 60.0;
    corner.about = {face, 0.42 * g.onColumn, 0.42 * g.onBeam};
    corner.letter = 'A';
    const double line = (j.columns - 1) * j.p2 / 2.0;
    const double outer = std::max({g.gussetWidth / 2.0, g.tube ? g.tongueWidth / 2.0 : std::max(g.g, g.leg - g.g)});
    JointDimension chain{false, {on(g.end, line)}, 0, true, false, true, outer - line};
    for (int i = 0; i < j.rows; ++i) chain.points.push_back(on(g.first + i * j.p1, line));
    chain.points.push_back(on(g.gussetEnd, line));
    corner.dimensions.push_back(chain);
    corner.dimensions.push_back({false, {on(0.0, 0.0), on(g.end, 0.0)}, 1, true, false, true, outer});
    corner.welds.push_back({{face, g.onColumn * 0.8, 0}, fillet(j.a), fillet(j.a), false, {12.0, 14.0}});
    corner.welds.push_back({{face, 0, g.onBeam * 0.35}, fillet(j.a), fillet(j.a), false, {-10.0, -18.0}});
    JointView middle;
    middle.from = "right";
    middle.letter = 'B';
    middle.about = {face, H / 2.0, W / 2.0};
    middle.radius = g.tube ? g.centreHalf + 40.0 : std::max(2.0 * j.e1, 1.5 * g.leg);
    if (g.tube) {
        // The interrupted brace's bolts, from the crossing out.
        const auto across1 = [&](double along1, double aside) { const Vec p = put(face, aside, along1); return Vec3d{-p[0], p[1], W - p[2]}; };
        JointDimension half{false, {across1(L / 2.0 - g.centreHalf, line)}, 0, false, false, true, outer - line};
        for (int i = j.rows - 1; i >= 0; --i) half.points.push_back(across1(L / 2.0 - g.centreFirst - i * j.p1, line));
        half.points.push_back(across1(L / 2.0 - g.centreEnd, line));
        middle.dimensions.push_back(half);
    }
    model.views = {side, corner, middle, {"isometric", false, {}, {}, {}, {}, {}}};
    if (beamJoint) joinBeamJoint(model, j, std::move(*beamJoint), corners, 5.0, 'C');
    return model;
}

}  // namespace

std::optional<JointModel> braceModel(const BraceJoint& given, double stub, std::string* error) {
    if (given.cross) return crossModel(given, error);
    const BraceJoint j = braceInBay(given);
    if (!checkBrace(j)) return refuse<JointModel>(error, "the brace does not fit its gusset, or a size is unknown");
    if (const std::string clash = braceClash(j); !clash.empty()) return refuse<JointModel>(error, clash);
    std::optional<JointModel> beamJoint;
    if (j.beamHeld()) {
        if (checkBrace(j)->beamJoint <= 0.0) return refuse<JointModel>(error, "the beam's joint to the column does not fit the beam or the column");
        beamJoint = beamJointModel(j, error);
        if (!beamJoint) return std::nullopt;
    }
    const BraceGeometry at0 = *braceGeometry(j);
    const BoltSize* bolt = boltOf(j.size);
    if ((j.rows > 1 && j.p1 < 2.2 * bolt->d0) || (j.columns > 1 && j.p2 < 2.2 * bolt->d0))
        return refuse<JointModel>(error, "the bolts are nearer each other than 2.2 d0");
    const bool tube = at0.tube, corner = j.support == BraceSupport::Corner, both = !tube && j.two;
    const double turn = j.angle * kPi / 180.0, cosA = std::cos(turn), sinA = std::sin(turn), face = j.tg / 2.0;
    // Across the joint, off the system line and along it: into the joint's own x, y (up), z (level).
    const auto put = [&](double across, double aside, double along1) {
        return Vec{across, along1 * sinA + aside * cosA, along1 * cosA - aside * sinA};
    };
    const Transform lean = Transform::rotation(1, 0, 0, -turn);
    std::vector<Point2> holes;  // along, aside
    for (int i = 0; i < j.rows; ++i)
        for (int k = 0; k < j.columns; ++k) holes.push_back({at0.first + i * j.p1, (k - (j.columns - 1) / 2.0) * j.p2});
    const std::string braceName = beamName(j.braceKind, j.braceSize);
    JointModel model;
    model.name = "Brace " + braceName + (j.support == BraceSupport::Unknown ? "" : " on " + beamName(j.columnKind, j.columnSize));

    double height = 0.0, low = 0.0;
    for (const Point2& each : at0.gusset) {
        height = std::max(height, each.y);
        low = std::min(low, each.y);
    }
    JointPart gusset = gussetPart(j, at0, holes);
    const double leg = j.a * std::sqrt(2.0);
    // Along a column's face from y0 to y1, both sides of the gusset.
    const auto uprightWelds = [&](Document& part, double y0, double y1) {
        for (const double side : {1.0, -1.0}) {
            Sketch weld = at({0, y0, 0}, {0, 0, 1}, {1, 0, 0});
            outline(weld, {{0, side * face}, {0, side * (face + leg)}, {leg, side * face}});
            extrude(part, std::move(weld), y1 - y0, "Weld");
        }
    };

    // The brace, built along z and leant.
    std::vector<JointPart> brace;
    BoltSet bolts(j.size, j.boltClass);
    double reach = 0.0;  // along the system line, what is shown
    if (tube) {
        const auto profile = section(j.braceKind, j.braceSize, {face + j.tt / 2.0, 0, at0.tubeEnd}, {0, 1, 0}, {-1, 0, 0});
        if (!profile) return refuse<JointModel>(error, "the brace is unknown");
        const double length = std::max(stub, at0.slot + std::max(250.0, 2.0 * at0.depth)), middle = face + j.tt / 2.0;
        reach = at0.tubeEnd + length;
        JointPart bar{braceName + " brace", steelPart(braceName + " brace"), {lean}};
        extrude(bar.part, *profile, length, "Brace");
        tubeEnd(bar.part, j, at0, middle, at0.tubeEnd, 1.0);
        brace.push_back(std::move(bar));
        JointPart tongue = tonguePart(j, at0, holes);
        tongue.places = {lean * tongueLay(face, at0.end)};
        brace.push_back(std::move(tongue));
        for (const Point2& each : holes) bolts.add(put(face + j.tt, each.y, each.x), {1, 0, 0}, j.tg + j.tt);
    } else {
        const auto angle = rolledDimensions(j.braceKind, j.braceSize);
        const double ta = angle->tw, length = std::max(stub, at0.gussetEnd - at0.end + std::max(250.0, 3.0 * at0.leg));
        reach = at0.end + length;
        for (const double side : both ? std::vector<double>{1.0, -1.0} : std::vector<double>{1.0}) {
            const std::string named = braceName + " brace" + (side < 0.0 ? ", mirrored" : "");
            JointPart bar{named, steelPart(named), {lean}};
            // The heel on the upper side, the free leg away from the gusset. The section's long leg
            // stands along its second axis; it grows along the first axis cross the second.
            const Vec out = {side, 0, 0}, down = {0, -1, 0};
            const Vec& x = j.longOnGusset ? out : down;
            const Vec& y = j.longOnGusset ? down : out;
            const double grows = cross(x, y)[2];
            auto profile = section(j.braceKind, j.braceSize, {side * face, at0.g, grows > 0.0 ? at0.end : at0.end + length}, x, y);
            if (!profile) return refuse<JointModel>(error, "the brace is unknown");
            extrude(bar.part, std::move(*profile), length, "Brace");
            Sketch in = at({side > 0.0 ? face + ta : -face, 0, 0}, {0, 1, 0}, {0, 0, 1});
            for (const Point2& each : holes) in.circles.push_back({{each.y, each.x}, bolt->d0 / 2.0});
            feature(bar.part, FeatureType::Cut, std::move(in), ta, "Bolt holes");
            brace.push_back(std::move(bar));
        }
        for (const Point2& each : holes) bolts.add(put(face + ta, each.y, each.x), {1, 0, 0}, j.tg + (both ? 2.0 : 1.0) * ta);
    }

    const double top = std::max(height, put(0.0, 0.0, reach)[1]);
    if (j.support != BraceSupport::Unknown) {
        const auto col = rolledDimensions(j.columnKind, j.columnSize);
        const auto beam = rolledDimensions(j.beamKind, j.beamSize);
        const std::string columnName = beamName(j.columnKind, j.columnSize) + " column";
        JointPart column{columnName, steelPart(columnName), {Transform{}}};
        const double bottom = corner ? -beam->h - 150.0 : low - 150.0;
        auto upright = section(j.columnKind, j.columnSize, {0, top + 50.0, -col->h / 2.0}, {1, 0, 0}, {0, 0, 1});
        if (!upright) return refuse<JointModel>(error, "the column is unknown");
        extrude(column.part, std::move(*upright), top + 50.0 - bottom, "Column");
        if (corner) uprightWelds(column.part, at0.snipe, at0.onColumn);
        else uprightWelds(column.part, -at0.onColumn / 2.0, at0.onColumn / 2.0);
        model.parts.push_back(std::move(column));
        if (corner) {
            const std::string beamTitle = beamName(j.beamKind, j.beamSize) + " beam";
            JointPart level1{beamTitle, steelPart(beamTitle), {Transform{}}};
            auto lying = section(j.beamKind, j.beamSize, {0, -beam->h / 2.0, j.gap}, {1, 0, 0}, {0, 1, 0});
            if (!lying) return refuse<JointModel>(error, "the beam is unknown");
            extrude(level1.part, std::move(*lying), std::max({stub, at0.onBeam + 150.0, put(0.0, 0.0, reach)[2] + 50.0}) - j.gap, "Beam");
            for (const double side : {1.0, -1.0}) {
                Sketch weld = at({0, 0, at0.snipe}, {1, 0, 0}, {0, 1, 0});
                outline(weld, {{side * face, 0}, {side * (face + leg), 0}, {side * face, leg}});
                extrude(level1.part, std::move(weld), at0.onBeam - at0.snipe, "Weld");
            }
            if (beamJoint) beamJointHoles(j, 0.0, {-beam->h / 2.0}, level1.part, model.parts.back().part);
            model.parts.push_back(std::move(level1));
            if (!beamJoint) model.notes.push_back("the joint of the beam to the column is not in the model");
        }
    } else {
        model.notes.push_back("the support is not known: the plate's welded edge lies on the plane z = 0");
    }
    model.parts.push_back(std::move(gusset));
    for (JointPart& each : brace) model.parts.push_back(std::move(each));
    bolts.moveTo(model);

    JointView side{"right", false, {}, {}, {}, {}, {}};
    const auto on = [&](double along1, double aside) { const Vec p = put(face, aside, along1); return Vec3d{p[0], p[1], p[2]}; };
    const double outer = std::max({at0.gussetWidth / 2.0, tube ? at0.tongueWidth / 2.0 : std::max(at0.g, at0.leg - at0.g)});
    // Through a line of the bolts, the upper one.
    const double line = (j.columns - 1) * j.p2 / 2.0;
    JointDimension chain{false, {}, 0, true, false, true, outer - line};
    chain.points.push_back(on(at0.end, line));
    for (int i = 0; i < j.rows; ++i) chain.points.push_back(on(at0.first + i * j.p1, line));
    chain.points.push_back(on(at0.gussetEnd, line));
    side.dimensions.push_back(chain);
    side.dimensions.push_back({false, {on(0.0, 0.0), on(at0.end, 0.0)}, 1, true, false, true, outer});
    side.axes.push_back({on(0.0, 0.0), on(reach, 0.0)});
    if (corner) {
        side.dimensions.push_back({true, {{face, 0, 0}, {face, at0.onColumn, 0}}, 0, false});
        side.dimensions.push_back({false, {{face, 0, 0}, {face, 0, at0.onBeam}}, 0, true});
        side.welds.push_back({{face, at0.onColumn * 0.8, 0}, fillet(j.a), fillet(j.a), false, {12.0, 14.0}});
        side.welds.push_back({{face, 0, at0.onBeam * 0.35}, fillet(j.a), fillet(j.a), false, {-10.0, -38.0}});
    } else {
        side.dimensions.push_back({true, {{face, -at0.onColumn / 2.0, 0}, {face, 0, 0}, {face, at0.onColumn / 2.0, 0}}, 0, false});
        side.welds.push_back({{face, -at0.onColumn * 0.3, 0}, fillet(j.a), fillet(j.a), false, {12.0, -14.0}});
    }
    if (j.angle > 1e-6) {
        // On the brace's own edge: from the beam's flange, or from the face it is welded to.
        const double far = at0.gussetEnd + 0.85 * (reach - at0.gussetEnd), from = tube ? at0.tubeEnd : at0.end;
        const double under = tube ? at0.depth / 2.0 : at0.leg - at0.g, over = tube ? at0.depth / 2.0 : at0.g;
        if (corner) {
            side.angles.push_back({{Vec3d{face, 0, j.gap}, Vec3d{face, 0, at0.onBeam}}, {on(from, -under), on(reach, -under)},
                                   Vec3d{face, far * std::sin(turn / 2.0), far * std::cos(turn / 2.0)}});
        } else {
            const double middle = (turn + kPi / 2.0) / 2.0;
            side.angles.push_back({{Vec3d{face, 0, 0}, Vec3d{face, at0.onColumn / 2.0, 0}}, {on(from, over), on(reach, over)},
                                   Vec3d{face, far * std::sin(middle), far * std::cos(middle)}});
        }
    }
    if (tube) {
        side.dimensions.push_back({false, {on(at0.tubeEnd, at0.depth / 2.0), on(at0.tubeEnd + at0.slot, at0.depth / 2.0)}, 0, true, false, true, outer - at0.depth / 2.0});
        const Vec p = put(face, -at0.depth / 2.0, at0.tubeEnd + at0.slot * 0.6);
        side.welds.push_back({{p[0], p[1], p[2]}, fillet(j.at), fillet(j.at), false, {-5.0, -14.0}});
    }
    const Vec3d last = on(at0.last, -(j.columns - 1) * j.p2 / 2.0);
    side.callouts.push_back({last, boltsText(model), {-18.0, corner ? -last[1] / 5.0 - 14.0 : -20.0}});
    JointView front{"front", false, {}, {}, {}, {}, {}};
    model.views = {side, front, {"isometric", false, {}, {}, {}, {}, {}}};
    if (beamJoint) joinBeamJoint(model, j, std::move(*beamJoint), {Transform{}}, 5.0, 'A');
    return model;
}

std::optional<JointModel> beamSpliceModel(const BeamSplice& j, double stub, std::string* error) {
    const auto check = checkBeamSplice(j);
    if (!check) return refuse<JointModel>(error, "the splice does not fit the beam, or a size is unknown");
    const auto s = rolledDimensions(j.beamKind, j.beamSize);
    const BoltSize* bolt = boltOf(j.size);
    if (!s || bolt == nullptr) return refuse<JointModel>(error, "the beam or the bolt is unknown");
    const double half = s->h / 2.0, gap = j.gap / 2.0;
    const double inside = s->tw / 2.0 + s->r;
    const double hp = check->webPlateHeight;
    if (hp > s->h - 2.0 * (s->tf + s->r)) return refuse<JointModel>(error, "the web plates are taller than the web between the root radii");
    if (j.innerPlates && (j.wf / 2.0 - bolt->d0 / 2.0 < inside || hp / 2.0 > half - s->tf - j.tfi))
        return refuse<JointModel>(error, "the inner flange plates run into the root radii or the web plates");
    if ((j.flangeRows > 1 && j.fp1 < 2.2 * bolt->d0) || (j.webRows > 1 && j.wp1 < 2.2 * bolt->d0) || (j.webColumns > 1 && j.wp2 < 2.2 * bolt->d0))
        return refuse<JointModel>(error, "the bolts are nearer each other than 2.2 d0");
    JointModel model;
    model.name = "Splice " + beamName(j.beamKind, j.beamSize);
    const double reach = 2.0 * std::max(j.fe1 + (j.flangeRows - 1) * j.fp1, j.we2 + (j.webColumns - 1) * j.wp2);
    const std::string name = beamName(j.beamKind, j.beamSize) + " beam";
    // One beam, used twice: its end at z = 0, turned about the upright axis for the other side.
    JointPart beam{name, steelPart(name),
                   {Transform::translation(0, 0, gap), Transform::translation(0, 0, -gap) * Transform::rotation(0, 1, 0, kPi)}};
    auto profile = section(j.beamKind, j.beamSize, {0, 0, 0}, {1, 0, 0}, {0, 1, 0});
    if (!profile) return refuse<JointModel>(error, "the beam is unknown");
    extrude(beam.part, std::move(*profile), std::max(stubOf(stub, s->h), reach), "Beam");
    for (const double side : {1.0, -1.0}) {
        Sketch holes = side > 0.0 ? at({0, half, 0}, {0, 0, 1}, {1, 0, 0}) : at({0, -half, 0}, {0, 0, 1}, {-1, 0, 0});
        for (int i = 0; i < j.flangeRows; ++i)
            for (const double x : {-j.wf / 2.0, j.wf / 2.0}) holes.circles.push_back({{j.fe1 + i * j.fp1, x}, bolt->d0 / 2.0});
        feature(beam.part, FeatureType::Cut, std::move(holes), s->tf, "Flange holes");
    }
    const auto webAt = [&](int row) { return ((j.webRows - 1) / 2.0 - row) * j.wp1; };
    Sketch webHoles = at({s->tw / 2.0, 0, 0}, {0, 1, 0}, {0, 0, 1});
    for (int row = 0; row < j.webRows; ++row)
        for (int column = 0; column < j.webColumns; ++column) webHoles.circles.push_back({{webAt(row), j.we2 + column * j.wp2}, bolt->d0 / 2.0});
    feature(beam.part, FeatureType::Cut, std::move(webHoles), s->tw, "Web holes");
    model.parts.push_back(std::move(beam));

    // The plates lie flat on y = 0, growing up, and are put on the beam from there.
    const double flangeLength = 2.0 * (2.0 * j.fe1 + (j.flangeRows - 1) * j.fp1) + j.gap;
    const double webLength = 2.0 * (2.0 * j.we2 + (j.webColumns - 1) * j.wp2) + j.gap;
    const auto coverPart = [&](const std::string& what, double length, double x0, double x1, double thick, const std::vector<Point2>& holes) {
        return loosePlate(what, j.plateGrade, -length / 2.0, length / 2.0, x0, x1, thick, holes, bolt->d0);
    };
    std::vector<Point2> outer, inner;
    for (const double end : {1.0, -1.0}) {
        for (int i = 0; i < j.flangeRows; ++i) {
            const double z = end * (gap + j.fe1 + i * j.fp1);
            outer.push_back({z, -j.wf / 2.0});
            outer.push_back({z, j.wf / 2.0});
            inner.push_back({z, j.wf / 2.0});
        }
    }
    const double bo = j.bfo > 0.0 ? j.bfo : s->b;
    const Transform over = Transform::rotation(0, 0, 1, kPi);  // upside down, about the beam's axis
    JointPart outerPlate = coverPart("Outer flange plate", flangeLength, -bo / 2.0, bo / 2.0, j.tfo, outer);
    outerPlate.places = {Transform::translation(0, half, 0), Transform::translation(0, -half, 0) * over};
    model.parts.push_back(std::move(outerPlate));
    if (j.innerPlates) {
        // Drawn on the +x side; the holes are symmetric along the beam, so half a turn makes the other side.
        JointPart innerPlate = coverPart("Inner flange plate", flangeLength, inside, s->b / 2.0, j.tfi, inner);
        const Transform turn = Transform::rotation(0, 1, 0, kPi);
        const Transform up = Transform::translation(0, half - s->tf - j.tfi, 0), down = Transform::translation(0, -half + s->tf, 0);
        innerPlate.places = {up, up * turn, down, down * turn};
        model.parts.push_back(std::move(innerPlate));
    }
    std::vector<Point2> web;
    for (const double end : {1.0, -1.0})
        for (int row = 0; row < j.webRows; ++row)
            for (int column = 0; column < j.webColumns; ++column) web.push_back({end * (gap + j.we2 + column * j.wp2), webAt(row)});
    JointPart webPlate = coverPart("Web plate", webLength, -hp / 2.0, hp / 2.0, j.twp, web);
    webPlate.places = {Transform::translation(s->tw / 2.0, 0, 0) * Transform::rotation(0, 0, 1, -kPi / 2.0),
                       Transform::translation(-s->tw / 2.0, 0, 0) * Transform::rotation(0, 0, 1, kPi / 2.0)};
    model.parts.push_back(std::move(webPlate));

    BoltSet bolts(j.size, j.boltClass);
    const double flangeGrip = j.tfo + s->tf + (j.innerPlates ? j.tfi : 0.0);
    for (const Point2& each : outer) {
        bolts.add({each.y, half + j.tfo, each.x}, {0, 1, 0}, flangeGrip);
        bolts.add({each.y, -half - j.tfo, each.x}, {0, -1, 0}, flangeGrip);
    }
    for (const Point2& each : web) bolts.add({s->tw / 2.0 + j.twp, each.y, each.x}, {1, 0, 0}, s->tw + 2.0 * j.twp);
    bolts.moveTo(model);
    {
        // One side's half is dimensioned, the other is its mirror; the whole lengths outside.
        const double x = s->tw / 2.0 + j.twp, y = half + j.tfo;
        const double endWeb = webLength / 2.0, endFlange = flangeLength / 2.0;
        JointView side{"right", false, {}, {}, {}}, plan{"top", false, {}, {}, {}}, end{"front", false, {}, {}, {}};
        std::vector<Vec3d> up = {{x, hp / 2.0, endWeb}};
        for (int row = 0; row < j.webRows; ++row) up.push_back({x, webAt(row), endWeb});
        up.push_back({x, -hp / 2.0, endWeb});
        side.dimensions.push_back({true, up, 0, true, true});
        std::vector<Vec3d> on = {{x, -hp / 2.0, endWeb}};
        for (int column = j.webColumns - 1; column >= 0; --column) on.push_back({x, -hp / 2.0, gap + j.we2 + column * j.wp2});
        for (int column = 0; column < j.webColumns; ++column) on.push_back({x, -hp / 2.0, -gap - j.we2 - column * j.wp2});
        on.push_back({x, -hp / 2.0, -endWeb});
        side.dimensions.push_back({false, on, 0, true});
        side.dimensions.push_back({false, {on.front(), on.back()}, 1, true});
        // The flanges' bolts and the web's, by their own count and length.
        std::vector<std::string> bolts;
        for (const JointPart& each : model.parts)
            if (const std::string head = "Hex bolt ISO 4014 - "; each.name.rfind(head, 0) == 0) bolts.push_back(each.name.substr(head.size()));
        if (!bolts.empty()) {
            side.callouts.push_back({{j.wf / 2.0, y + 12.0, -gap - j.fe1 - (j.flangeRows - 1) * j.fp1},
                                     std::to_string(8 * j.flangeRows) + "\xC3\x97 " + bolts.front(), {14.0, 12.0}});
            side.callouts.push_back({{x, webAt(j.webRows - 1), -gap - j.we2 - (j.webColumns - 1) * j.wp2},
                                     std::to_string(2 * j.webRows * j.webColumns) + "\xC3\x97 " + bolts.back(), {22.0, 6.0}});
        }
        std::vector<Vec3d> over = {{bo / 2.0, y, endFlange}};
        for (int i = j.flangeRows - 1; i >= 0; --i) over.push_back({bo / 2.0, y, gap + j.fe1 + i * j.fp1});
        for (int i = 0; i < j.flangeRows; ++i) over.push_back({bo / 2.0, y, -gap - j.fe1 - i * j.fp1});
        over.push_back({bo / 2.0, y, -endFlange});
        plan.dimensions.push_back({false, over, 0, true});
        plan.dimensions.push_back({false, {over.front(), over.back()}, 1, true});
        plan.dimensions.push_back({true, {{-bo / 2.0, y, -endFlange}, {-j.wf / 2.0, y, -endFlange}, {j.wf / 2.0, y, -endFlange}, {bo / 2.0, y, -endFlange}}, 0, false, true});
        end.dimensions.push_back({true, {{bo / 2.0, y, 0}, {bo / 2.0, half, 0}, {bo / 2.0, -half, 0}, {bo / 2.0, -y, 0}}, 0, false});
        end.dimensions.push_back({false, {{-x, -y, 0}, {x, -y, 0}}, 0, true});
        model.views = {side, plan, end, {"isometric", false, {}, {}, {}}};
    }
    if (j.beamKind == ToolboxKind::IBeamN) model.notes.push_back("the IPN's flanges slope 14 %: taper washers are not in the model");
    return model;
}

namespace {

// Two columns stand along z here, the joint at z = 0; stood up in the end (z becomes y).
const Transform& stoodUp() {
    static const Transform stand = Transform::rotation(1, 0, 0, -kPi / 2.0);
    return stand;
}
Vec stood(double x, double y, double z) { return {x, z, -y}; }

// One column growing from z = 0, with what 'work' does to it; the lower one, where it is the same,
// is the upper one turned over.
template <typename Work>
bool splicedColumns(JointModel& model, const ColumnSplice& j, const std::string& with, double stub, double least, double off, Work work) {
    const bool same = j.upperKind == j.lowerKind && j.upperSize == j.lowerSize;
    const Transform up = stoodUp() * Transform::translation(0, 0, off), down = stoodUp() * Transform::translation(0, 0, -off) * Transform::rotation(0, 1, 0, kPi);
    for (const bool upper : {true, false}) {
        if (!upper && same) break;
        const ToolboxKind kind = upper ? j.upperKind : j.lowerKind;
        const std::string& size = upper ? j.upperSize : j.lowerSize;
        const auto s = rolledDimensions(kind, size);
        auto profile = section(kind, size, {0, 0, 0}, {1, 0, 0}, {0, 1, 0});
        if (!s || !profile) return false;
        const std::string name = beamName(kind, size) + with;
        JointPart column{name, steelPart(name), {}};
        extrude(column.part, std::move(*profile), std::max(stubOf(stub, s->h), least), "Column");
        work(column.part, *s, kind);
        if (upper) column.places.push_back(up);
        if (!upper || same) column.places.push_back(down);
        model.parts.push_back(std::move(column));
    }
    return true;
}

// Packs under this are left out: two parts of a ply may differ by 2 mm (EN 1090-2 8.1).
constexpr double kLeastPack = 1.0;

std::optional<JointModel> coveredColumns(const ColumnSplice& j, const ColumnSpliceCheck& c, const RolledDimensions& u, const RolledDimensions& l, const BoltSize& bolt, double stub, std::string* error) {
    JointModel model;
    const double d0 = bolt.d0, gap = j.contact ? 0.0 : j.gap / 2.0, outer = l.h / 2.0, face = std::max(u.tw, l.tw) / 2.0;
    const double hp = c.webPlateHeight, inside = u.tw / 2.0 + u.r;
    const double reachF = gap + 2.0 * j.fe1 + (j.flangeRows - 1) * j.fp1, reachW = gap + 2.0 * j.we1 + (j.webRows - 1) * j.wp1;
    const auto rowF = [&](int i) { return gap + j.fe1 + i * j.fp1; };
    const auto rowW = [&](int i) { return gap + j.we1 + i * j.wp1; };
    const auto line = [&](int k) { return (k - (j.webLines - 1) / 2.0) * j.wp2; };
    const bool made = splicedColumns(model, j, " column", stub, 1.5 * std::max(reachF, reachW), gap, [&](Document& part, const RolledDimensions& s, ToolboxKind) {
        for (const double side : {1.0, -1.0}) {
            Sketch holes = side > 0.0 ? at({0, s.h / 2.0, 0}, {0, 0, 1}, {1, 0, 0}) : at({0, -s.h / 2.0, 0}, {0, 0, 1}, {-1, 0, 0});
            for (int i = 0; i < j.flangeRows; ++i)
                for (const double x : {-j.wf / 2.0, j.wf / 2.0}) holes.circles.push_back({{j.fe1 + i * j.fp1, x}, d0 / 2.0});
            feature(part, FeatureType::Cut, std::move(holes), s.tf, "Flange holes");
        }
        Sketch web = at({s.tw / 2.0, 0, 0}, {0, 1, 0}, {0, 0, 1});
        for (int i = 0; i < j.webRows; ++i)
            for (int k = 0; k < j.webLines; ++k) web.circles.push_back({{line(k), j.we1 + i * j.wp1}, d0 / 2.0});
        feature(part, FeatureType::Cut, std::move(web), s.tw, "Web holes");
    });
    if (!made) return refuse<JointModel>(error, "the column is unknown");

    // The holes at {z, x}: of the upper half, and of both.
    std::vector<Point2> flangeUp, flange, right, webUp, web;
    for (int i = 0; i < j.flangeRows; ++i)
        for (const double x : {-j.wf / 2.0, j.wf / 2.0}) flangeUp.push_back({rowF(i), x});
    for (int i = 0; i < j.webRows; ++i)
        for (int k = 0; k < j.webLines; ++k) webUp.push_back({rowW(i), line(k)});
    const auto mirrored = [](std::vector<Point2> from) {
        const std::size_t n = from.size();
        for (std::size_t i = 0; i < n; ++i) from.push_back({-from[i].x, from[i].y});
        return from;
    };
    flange = mirrored(flangeUp);
    web = mirrored(webUp);
    for (const Point2& each : flange)
        if (each.y > 0.0) right.push_back(each);
    const Transform over = Transform::rotation(0, 0, 1, kPi);
    const auto onFlanges = [&](JointPart part, double y) {
        part.places = {stoodUp() * Transform::translation(0, y, 0), stoodUp() * Transform::translation(0, -y, 0) * over};
        model.parts.push_back(std::move(part));
    };
    const auto onWeb = [&](JointPart part, double x, const Transform& first) {
        part.places = {stoodUp() * Transform::translation(x, 0, 0) * Transform::rotation(0, 0, 1, -kPi / 2.0) * first,
                       stoodUp() * Transform::translation(-x, 0, 0) * Transform::rotation(0, 0, 1, kPi / 2.0) * first};
        model.parts.push_back(std::move(part));
    };
    onFlanges(loosePlate("Outer flange plate", j.plateGrade, -reachF, reachF, -u.b / 2.0, u.b / 2.0, j.tfo, flange, d0), outer);
    if (c.packFlange > kLeastPack - 0.01) onFlanges(loosePlate("Flange pack", j.plateGrade, gap, reachF, -u.b / 2.0, u.b / 2.0, c.packFlange, flangeUp, d0), u.h / 2.0);
    if (j.innerPlates) {
        JointPart inner = loosePlate("Inner flange plate", j.plateGrade, -reachF, reachF, inside, u.b / 2.0, j.tfi, right, d0);
        const Transform turn = Transform::rotation(0, 1, 0, kPi);
        const Transform up = stoodUp() * Transform::translation(0, u.h / 2.0 - u.tf - j.tfi, 0), down = stoodUp() * Transform::translation(0, -u.h / 2.0 + u.tf, 0);
        inner.places = {up, up * turn, down, down * turn};
        model.parts.push_back(std::move(inner));
    }
    onWeb(loosePlate("Web plate", j.plateGrade, -reachW, reachW, -hp / 2.0, hp / 2.0, j.twp, web, d0), face, Transform());
    if (c.packWeb > kLeastPack - 0.01) {
        // Of the upper half; half a turn makes it the lower one's.
        const bool onUpper = u.tw < l.tw;
        onWeb(loosePlate("Web pack", j.plateGrade, gap, reachW, -hp / 2.0, hp / 2.0, c.packWeb, webUp, d0), std::min(u.tw, l.tw) / 2.0,
              onUpper ? Transform() : Transform::rotation(0, 1, 0, kPi));
    } else if (c.packWeb > 0.01) {
        model.notes.push_back("the webs differ by less than 2 mm: no packs under the web plates");
    }

    BoltSet bolts(j.size, j.boltClass);
    for (const Point2& each : flange) {
        const double grip = j.tfo + (each.x > 0.0 ? c.packFlange + u.tf : l.tf) + (j.innerPlates ? j.tfi : 0.0);
        bolts.add(stood(each.y, outer + j.tfo, each.x), {0, 0, -1}, grip);
        bolts.add(stood(each.y, -outer - j.tfo, each.x), {0, 0, 1}, grip);
    }
    for (const Point2& each : web) bolts.add(stood(face + j.twp, each.y, each.x), {1, 0, 0}, 2.0 * (face + j.twp));
    bolts.moveTo(model);

    // The web's plates from the side, the flange's from the front, the section from above.
    const double x = face + j.twp, z = outer + j.tfo, b = u.b / 2.0;
    JointView side{"right", false, {}, {}, {}}, front{"front", false, {}, {}, {}}, plan{"top", false, {}, {}, {}};
    std::vector<Vec3d> up = {{x, -reachW, hp / 2.0}}, over_ = {{b, -reachF, z}};
    for (int i = j.webRows - 1; i >= 0; --i) up.push_back({x, -rowW(i), hp / 2.0});
    for (int i = 0; i < j.webRows; ++i) up.push_back({x, rowW(i), hp / 2.0});
    up.push_back({x, reachW, hp / 2.0});
    side.dimensions.push_back({true, up, 0, true});
    side.dimensions.push_back({true, {up.front(), up.back()}, 1, true});
    // The web plate's width from above, clear of the flanges' nuts.
    std::vector<Vec3d> across = {{x, reachW, -hp / 2.0}};
    for (int k = 0; k < j.webLines; ++k) across.push_back({x, reachW, line(k)});
    across.push_back({x, reachW, hp / 2.0});
    plan.dimensions.push_back({false, across, 0, true});
    if (gap > 0.0) side.dimensions.push_back({true, {{b, -gap, -l.h / 2.0}, {b, gap, -u.h / 2.0}}, 0, false});
    for (int i = j.flangeRows - 1; i >= 0; --i) over_.push_back({b, -rowF(i), z});
    for (int i = 0; i < j.flangeRows; ++i) over_.push_back({b, rowF(i), z});
    over_.push_back({b, reachF, z});
    front.dimensions.push_back({true, over_, 0, false});
    front.dimensions.push_back({true, {over_.front(), over_.back()}, 1, false});
    front.dimensions.push_back({false, {{-b, -reachF, z}, {-j.wf / 2.0, -reachF, z}, {j.wf / 2.0, -reachF, z}, {b, -reachF, z}}, 0, true, true});
    // The flanges' bolts by what they are, the web's too: their counts by where they sit.
    const auto named = [&](const Vec3d& head) {
        for (const JointPart& each : model.parts) {
            const std::string start = "Hex bolt ISO 4014 - ";
            if (each.name.rfind(start, 0) != 0) continue;
            for (const Transform& place : each.places) {
                const auto at = place.apply({0, 0, 0});
                if (std::hypot(at[0] - head[0], at[1] - head[1], at[2] - head[2]) < 0.01) return each.name.substr(start.size());
            }
        }
        return std::string();
    };
    const auto callout = [&](JointView& view, const Vec3d& head, int count, const Point2& lean) {
        view.callouts.push_back({head, std::to_string(count) + "\xC3\x97 " + named(head), lean});
    };
    const Vec3d webHead{x, rowW(j.webRows - 1), -line(0)}, high{j.wf / 2.0, rowF(j.flangeRows - 1), z}, low{j.wf / 2.0, -rowF(j.flangeRows - 1), z};
    callout(side, webHead, 2 * j.webRows * j.webLines, {-(z + 1.2 * bolt.d - webHead[2]) / 5.0 - 4.0, 26.0});  // clear of the flange bolts at 1:5
    if (named(high) == named(low)) {
        callout(front, high, 8 * j.flangeRows, {18.0, 26.0});
    } else {
        callout(front, high, 4 * j.flangeRows, {18.0, 26.0});
        callout(front, low, 4 * j.flangeRows, {18.0, -26.0});
    }
    model.views = {side, front, plan, {"isometric", false, {}, {}, {}}};
    if (c.packFlange > kLeastPack - 0.01) model.notes.push_back("the packs are loose plates, held by the bolts alone");
    return model;
}

std::optional<JointModel> platedColumns(const ColumnSplice& j, const RolledDimensions& u, const RolledDimensions& l, const BoltSize& bolt, double stub, std::string* error) {
    JointModel model;
    const double zT = j.outside ? u.h / 2.0 + j.ea : u.h / 2.0 - u.tf - j.ea, x = j.w / 2.0;
    const std::array<std::array<double, 2>, 4> corners{{{-x, -zT}, {x, -zT}, {x, zT}, {-x, zT}}};
    const bool made = splicedColumns(model, j, " with end plate", stub, 0.0, j.tp, [&](Document& part, const RolledDimensions& s, ToolboxKind kind) {
        Sketch plate = at({0, 0, -j.tp}, {1, 0, 0}, {0, 1, 0});
        rectangle(plate, -j.bp / 2.0, -j.lp / 2.0, j.bp / 2.0, j.lp / 2.0);
        for (const auto& each : corners) plate.circles.push_back({{each[0], each[1]}, bolt.d0 / 2.0});
        extrude(part, std::move(plate), j.tp, "End plate");
        weldSection(part, s, j.af, j.aw, kind != ToolboxKind::IBeamN);
    });
    if (!made) return refuse<JointModel>(error, "the column is unknown");
    BoltSet bolts(j.size, j.boltClass);
    for (const auto& each : corners) bolts.add(stood(each[0], each[1], j.tp), {0, 1, 0}, 2.0 * j.tp);
    bolts.moveTo(model);

    const double b = j.bp / 2.0, z = j.lp / 2.0, leg = j.af * std::sqrt(2.0);
    JointView side{"right", false, {}, {}, {}}, plan{"top", false, {}, {}, {}};
    side.dimensions.push_back({true, {{b, -j.tp, -z}, {b, 0, -z}, {b, j.tp, -z}}, 0, false});
    side.welds.push_back({{0, j.tp + leg / 2.0, u.h / 2.0 + leg / 2.0}, fillet(j.af), fillet(j.af), false, {-16.0, 16.0}});
    side.welds.push_back({{u.tw / 2.0, j.tp, 0}, fillet(j.aw), fillet(j.aw), false, {-34.0, 34.0}});
    side.welds.push_back({{0, -j.tp - leg / 2.0, l.h / 2.0 + leg / 2.0}, fillet(j.af), fillet(j.af), false, {-16.0, -16.0}});
    side.welds.push_back({{l.tw / 2.0, -j.tp, 0}, fillet(j.aw), fillet(j.aw), false, {-34.0, -34.0}});
    side.callouts.push_back({{x, j.tp + 6.0, -zT}, boltsText(model), {10.0, 28.0}});
    plan.dimensions.push_back({false, {{b, j.tp, -z}, {x, j.tp, -zT}, {x, j.tp, zT}, {b, j.tp, z}}, 0, true});
    plan.dimensions.push_back({false, {{b, j.tp, -z}, {b, j.tp, z}}, 1, true});
    plan.dimensions.push_back({true, {{-b, j.tp, -z}, {-x, j.tp, -zT}, {x, j.tp, -zT}, {b, j.tp, -z}}, 0, false});
    plan.dimensions.push_back({true, {{-b, j.tp, -z}, {b, j.tp, -z}}, 1, false});
    model.views = {side, plan, {"isometric", false, {}, {}, {}}};
    return model;
}

}  // namespace

std::optional<JointModel> columnSpliceModel(const ColumnSplice& j, double stub, std::string* error) {
    const auto check = checkColumnSplice(j);
    if (!check) return refuse<JointModel>(error, "the splice does not fit the column, or a size is unknown");
    if (!check->clash.empty()) return refuse<JointModel>(error, check->clash);
    const auto u = rolledDimensions(j.upperKind, j.upperSize), l = rolledDimensions(j.lowerKind, j.lowerSize);
    const BoltSize* bolt = boltOf(j.size);
    if (!u || !l || bolt == nullptr) return refuse<JointModel>(error, "the column or the bolt is unknown");
    auto model = j.endPlates ? platedColumns(j, *u, *l, *bolt, stub, error) : coveredColumns(j, *check, *u, *l, *bolt, stub, error);
    if (!model) return std::nullopt;
    const std::string upper = beamName(j.upperKind, j.upperSize), lower = beamName(j.lowerKind, j.lowerSize);
    model->name = "Column splice " + upper + (upper == lower ? "" : " on " + lower);
    if (!j.endPlates && (j.upperKind == ToolboxKind::IBeamN || j.lowerKind == ToolboxKind::IBeamN))
        model->notes.push_back("the IPN's flanges slope 14 %: taper washers are not in the model");
    return model;
}

std::optional<JointModel> columnBaseModel(const ColumnBase& j, double stub, std::string* error) {
    if (!checkColumnBase(j)) return refuse<JointModel>(error, "the base does not fit the column, or a size is unknown");
    const auto s = rolledDimensions(j.columnKind, j.columnSize);
    const BoltSize* bolt = boltOf(j.anchor);
    const Fastener* row = fastenerOf(j.anchor);
    if (!s || bolt == nullptr || row == nullptr) return refuse<JointModel>(error, "the column or the anchor is unknown");
    const double half = s->h / 2.0;
    const double zT = j.outside ? half + j.ea : half - s->tf - j.ea;
    if (!j.outside && 2.0 * zT < 2.2 * bolt->d0) return refuse<JointModel>(error, "the anchors run into each other between the flanges");
    const std::string columnName = beamName(j.columnKind, j.columnSize);
    JointModel model;
    model.name = "Column base " + columnName;
    // Built with the column along z, as the other joints' beams; stood up here (z becomes y).
    const Transform stand = Transform::rotation(1, 0, 0, -kPi / 2.0);
    const auto corners = {std::pair{-j.wa / 2.0, -zT}, std::pair{j.wa / 2.0, -zT}, std::pair{j.wa / 2.0, zT}, std::pair{-j.wa / 2.0, zT}};

    JointPart column{columnName + " with base plate", steelPart(columnName + " with base plate"), {stand}};
    auto profile = section(j.columnKind, j.columnSize, {0, 0, 0}, {1, 0, 0}, {0, 1, 0});
    if (!profile) return refuse<JointModel>(error, "the column is unknown");
    extrude(column.part, std::move(*profile), stubOf(stub, s->h), "Column");
    const auto slab = [&](double z, double x, double y, double hole) {
        Sketch sketch = at({0, 0, z}, {1, 0, 0}, {0, 1, 0});
        rectangle(sketch, -x, -y, x, y);
        if (hole > 0.0)
            for (const auto& [cx, cy] : corners) sketch.circles.push_back({{cx, cy}, hole / 2.0});
        return sketch;
    };
    extrude(column.part, slab(-j.tp, j.bp / 2.0, j.lp / 2.0, bolt->d0), j.tp, "Base plate");
    weldSection(column.part, *s, j.af, j.aw, j.columnKind != ToolboxKind::IBeamN);
    model.parts.push_back(std::move(column));

    const auto concretePart = [&](const std::string& name) {
        Document part(DocumentType::Part, name);
        Appearance look;
        look.material = "concrete";
        part.setAppearance(look);
        return part;
    };
    if (j.grout > 0.0) {
        JointPart grout{"Grout", concretePart("Grout"), {stand}};
        extrude(grout.part, slab(-j.tp - j.grout, j.bp / 2.0, j.lp / 2.0, bolt->d0), j.grout, "Grout");
        model.parts.push_back(std::move(grout));
    }
    // The anchor: a rod with a round head cast in; its axis Y, y = 0 at the top of the concrete.
    const double headAcross = j.dh > 0.0 ? j.dh : 1.7 * bolt->d, headThick = 0.7 * bolt->d;
    const double above = std::ceil((j.grout + j.tp + row->washer + row->nut + 3.0 * row->pitch) / 5.0) * 5.0;
    const std::string anchorName = "Anchor " + j.anchor + " x " + text(above + j.hef + headThick) + " - " + j.anchorClass;
    JointPart anchor{anchorName, steelPart(anchorName), {}};
    Sketch rod = level(-j.hef);
    rod.circles.push_back({{0.0, 0.0}, bolt->d / 2.0});
    extrude(anchor.part, std::move(rod), above + j.hef, "Anchor rod");
    Sketch head = level(-j.hef - headThick);
    head.circles.push_back({{0.0, 0.0}, headAcross / 2.0});
    extrude(anchor.part, std::move(head), headThick, "Head");
    JointPart nuts = nutPart(*bolt, *row), washers = washerPart(*bolt, *row);
    for (const auto& [cx, cy] : corners) {
        const Vec up = {0, 1, 0};
        // (x, y, z) stood up is (x, z, -y).
        anchor.places.push_back(along({cx, -j.tp - j.grout, -cy}, up));
        washers.places.push_back(along({cx, 0.0, -cy}, up));
        nuts.places.push_back(along({cx, row->washer, -cy}, up));
    }
    model.parts.push_back(std::move(anchor));
    model.parts.push_back(std::move(nuts));
    model.parts.push_back(std::move(washers));

    {
        const double under = -j.tp - j.grout, leg = j.af * std::sqrt(2.0);
        const bool founded = j.cx > 0.0 && j.cy > 0.0 && j.foundation > 0.0;
        const double edgeX = founded ? j.wa / 2.0 + j.cy : j.bp / 2.0, edgeZ = founded ? zT + j.cx : j.lp / 2.0;
        // Looked at along x the web is seen flat and the plate's length lies along the paper.
        JointView side{"right", true, {}, {}, {}}, plan{"top", false, {}, {}, {}};
        side.dimensions.push_back({true, {{j.bp / 2.0, 0, -j.lp / 2.0}, {j.bp / 2.0, -j.tp, -j.lp / 2.0}}, 0, false});
        side.dimensions.push_back({true, {{edgeX, under, -edgeZ}, {j.wa / 2.0, under - j.hef, -zT - headAcross / 2.0}}, 0, false});
        if (j.grout > 0.0) side.dimensions.push_back({true, {{j.bp / 2.0, -j.tp, j.lp / 2.0}, {j.bp / 2.0, under, j.lp / 2.0}}, 0, true});
        if (founded) side.dimensions.push_back({true, {{edgeX, under, -edgeZ}, {edgeX, under - j.foundation, -edgeZ}}, 1, false});
        side.welds.push_back({{0, leg / 2.0, half + leg / 2.0}, fillet(j.af), fillet(j.af), false, {-16.0, 16.0}});
        side.welds.push_back({{s->tw / 2.0, 0, 0}, fillet(j.aw), fillet(j.aw), false, {26.0, 26.0}});
        side.callouts.push_back({{j.wa / 2.0, under - j.hef * 0.6, zT}, "4\xC3\x97 " + j.anchor + " - " + j.anchorClass, {-24.0, -10.0}});
        plan.dimensions.push_back({false, {{j.bp / 2.0, 0, -j.lp / 2.0}, {j.wa / 2.0, 0, -zT}, {j.wa / 2.0, 0, zT}, {j.bp / 2.0, 0, j.lp / 2.0}}, 0, true});
        plan.dimensions.push_back({false, {{j.bp / 2.0, 0, -j.lp / 2.0}, {j.bp / 2.0, 0, j.lp / 2.0}}, 1, true});
        plan.dimensions.push_back({true, {{-j.bp / 2.0, 0, -j.lp / 2.0}, {-j.wa / 2.0, 0, -zT}, {j.wa / 2.0, 0, -zT}, {j.bp / 2.0, 0, -j.lp / 2.0}}, 0, false});
        plan.dimensions.push_back({true, {{-j.bp / 2.0, 0, -j.lp / 2.0}, {j.bp / 2.0, 0, -j.lp / 2.0}}, 1, false});
        if (founded) {
            plan.dimensions.push_back({true, {{-edgeX, under, edgeZ}, {edgeX, under, edgeZ}}, 0, true});
            plan.dimensions.push_back({false, {{-edgeX, under, -edgeZ}, {-edgeX, under, edgeZ}}, 0, false});
        }
        model.views = {side, plan, {"isometric", false, {}, {}, {}}};
    }

    if (j.cx > 0.0 && j.cy > 0.0 && j.foundation > 0.0) {
        const double embedded = j.hef + headThick;
        if (j.foundation <= embedded) return refuse<JointModel>(error, "the foundation is not as deep as the anchors");
        const double x = j.wa / 2.0 + j.cy, y = zT + j.cx, surface = -j.tp - j.grout;
        if (x < j.bp / 2.0 || y < j.lp / 2.0) return refuse<JointModel>(error, "the base plate reaches past the foundation's edges");
        // One block with the room of the rods and, under it, of their heads.
        JointPart block{"Foundation", concretePart("Foundation"), {stand}};
        extrude(block.part, slab(surface - j.foundation, x, y, 0.0), j.foundation, "Concrete");
        const auto room = [&](double top, double across, double depth, const std::string& name) {
            Sketch sketch = at({0, 0, top}, {1, 0, 0}, {0, 1, 0});
            for (const auto& [cx, cy] : corners) sketch.circles.push_back({{cx, cy}, across / 2.0});
            feature(block.part, FeatureType::Cut, std::move(sketch), depth, name);
        };
        room(surface, bolt->d, j.hef, "Anchor rods");
        room(surface - j.hef, headAcross, headThick, "Anchor heads");
        model.parts.push_back(std::move(block));
    } else {
        model.notes.push_back("the foundation is left out: give its edges both ways and its depth to have it");
    }
    return model;
}

}  // namespace ctrl3d::core
