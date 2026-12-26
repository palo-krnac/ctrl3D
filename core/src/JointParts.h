#pragma once

// What the modelled joints and halls are put together from: sketches on planes, extruded plates and
// profiles, bolts with their nuts and washers, welds. For the sources of core alone.

#include <algorithm>
#include <array>
#include <cmath>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "ctrl3d/core/SteelJointModel.h"

namespace ctrl3d::core::parts {

using Vec = std::array<double, 3>;
constexpr double kPi = 3.14159265358979323846;

inline Vec cross(const Vec& a, const Vec& b) {
    return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
}

inline std::string text(double value) {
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
inline Sketch at(const Vec& origin, const Vec& x, const Vec& y) {
    Sketch sketch;
    sketch.frame = SketchFrame{origin, x, y, cross(x, y)};
    return sketch;
}

inline void outline(Sketch& sketch, const std::vector<Point2>& points) {
    for (std::size_t i = 0; i < points.size(); ++i) sketch.lines.push_back({points[i], points[(i + 1) % points.size()]});
}

inline void rectangle(Sketch& sketch, double x0, double y0, double x1, double y1) {
    outline(sketch, {{x0, y0}, {x1, y0}, {x1, y1}, {x0, y1}});
}

inline FeatureId feature(Document& part, FeatureType type, Sketch sketch, double depth, const std::string& name) {
    Feature drawn;
    drawn.type = FeatureType::Sketch;
    drawn.sketch = std::move(sketch);
    Feature made;
    made.type = type;
    made.name = name;
    made.sketches = {part.addFeature(std::move(drawn))};
    made.params = {{"depth", depth}};
    // For the NC files, whatever the names are translated to: 0 a weld, no piece of its own; -1 on a
    // part that is bought.
    if (type == FeatureType::Extrude) {
        static const std::vector<std::string> bought = {"Head", "Nut", "Washer", "Anchor rod", "Threaded rod", "Taper washer", "Bearing bars", "Grating", "Trapezoidal sheet", "Sandwich panel", "Roof light", "Kerb", "Gate leaf", "Glazing", "Gutter", "Downpipe"};
        if (name.find("eld") != std::string::npos) made.params["nc"] = 0.0;
        else if (std::find(bought.begin(), bought.end(), name) != bought.end()) made.params["nc"] = -1.0;
    }
    return part.addFeature(std::move(made));
}

inline FeatureId extrude(Document& part, Sketch sketch, double depth, const std::string& name) {
    return feature(part, FeatureType::Extrude, std::move(sketch), depth, name);
}

inline Document steelPart(const std::string& name) {
    Document part(DocumentType::Part, name);
    Appearance look;
    look.material = "steel";
    part.setAppearance(look);
    return part;
}

// The section of a rolled beam, drawn on the plane through 'origin'.
inline std::optional<Sketch> section(ToolboxKind kind, const std::string& size, const Vec& origin, const Vec& x, const Vec& y) {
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
inline Transform along(const Vec& point, const Vec& n) {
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
inline const Fastener* fastenerOf(const std::string& size) {
    static const std::vector<Fastener> rows = {
        {"M12", 7.5, 10.8, 13, 24, 2.5, 1.75}, {"M14", 8.8, 12.8, 15, 28, 2.5, 2.0}, {"M16", 10.0, 14.8, 17, 30, 3, 2.0},
        {"M18", 11.5, 15.8, 19, 34, 3, 2.5},   {"M20", 12.5, 18.0, 21, 37, 3, 2.5},  {"M22", 14.0, 19.4, 23, 39, 3, 2.5},
        {"M24", 15.0, 21.5, 25, 44, 4, 3.0},   {"M27", 17.0, 23.8, 28, 50, 4, 3.0},  {"M30", 18.7, 25.6, 31, 56, 4, 3.5},
        {"M36", 22.5, 31.0, 37, 66, 5, 4.0}};
    const auto row = std::find_if(rows.begin(), rows.end(), [&](const Fastener& each) { return size == each.size; });
    return row == rows.end() ? nullptr : &*row;
}

inline const BoltSize* boltOf(const std::string& size) {
    const auto row = std::find_if(boltSizes().begin(), boltSizes().end(), [&](const BoltSize& each) { return each.name == size; });
    return row == boltSizes().end() ? nullptr : &*row;
}

// Horizontal plane at height y, growing up.
inline Sketch level(double y) { return at({0, y, 0}, {0, 0, 1}, {1, 0, 0}); }

inline void hexagon(Sketch& sketch, double flats) {
    std::vector<Point2> corners;
    for (int i = 0; i < 6; ++i)
        corners.push_back({flats / std::sqrt(3.0) * std::cos(kPi / 3.0 * i), flats / std::sqrt(3.0) * std::sin(kPi / 3.0 * i)});
    outline(sketch, corners);
}

inline JointPart nutPart(const BoltSize& bolt, const Fastener& row) {
    JointPart out{"Hex nut ISO 4032 - " + bolt.name, steelPart("Hex nut ISO 4032 - " + bolt.name), {}};
    Sketch body = level(0.0);
    hexagon(body, bolt.acrossFlats);
    body.circles.push_back({{0.0, 0.0}, bolt.d / 2.0 + 0.1});  // clear of the bolt: no thread is modelled
    extrude(out.part, std::move(body), row.nut, "Nut");
    return out;
}

inline JointPart washerPart(const BoltSize& bolt, const Fastener& row) {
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
inline double boltLength(const Fastener& row, double grip) {
    const double least = grip + row.washer + row.nut + 2.0 * row.pitch;
    for (const double each : {30, 35, 40, 45, 50, 55, 60, 65, 70, 80, 90, 100, 110, 120, 130, 140, 150, 160, 180, 200, 220, 240, 260, 280, 300, 320, 340, 360, 380, 400})
        if (each >= least) return each;
    return std::ceil(least / 20.0) * 20.0;
}

// Two bolts at right angles in an angle's legs, nut against nut on the inside: 'toFirst' and
// 'toSecond' are from the corner to them, the nuts standing on legs t thick. Each is a washer, a nut
// and the shank's end past it.
inline bool nutsMeet(const BoltSize& bolt, const Fastener& row, double t, double toFirst, double gripFirst, double toSecond, double gripSecond) {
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
inline void weldSection(Document& part, const RolledDimensions& s, double af, double aw, bool insideFlanges) {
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

inline WeldSide fillet(double a) { return {WeldKind::Fillet, "a" + text(a), {}, WeldContour::None}; }

// A loose plate lying on y = 0 and growing up: u0 to u1 along z, x0 to x1 across, its holes at {z, x}.
inline JointPart loosePlate(const std::string& what, const std::string& grade, double u0, double u1, double x0, double x1, double thick, const std::vector<Point2>& holes, double d0) {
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
inline std::string boltsText(const JointModel& model) {
    std::string out;
    for (const JointPart& each : model.parts) {
        const std::string head = "Hex bolt ISO 4014 - ";
        if (each.name.rfind(head, 0) != 0) continue;
        out += (out.empty() ? "" : "\n") + std::to_string(each.places.size()) + "\xC3\x97 " + each.name.substr(head.size());
    }
    return out;
}

inline std::string beamName(ToolboxKind kind, const std::string& size) { return toolboxDesignation(Standard::Iso, kind, size, 0.0); }

// A direction turned as 't' turns it, without its shift.
inline Vec turned(const Transform& t, const Vec& v) {
    const Vec o = t.apply({0, 0, 0}), p = t.apply(v);
    return {p[0] - o[0], p[1] - o[1], p[2] - o[2]};
}

// Another part's features on this one, placed by 't': all but those with a name in 'without'.
inline void graft(Document& onto, const Document& from, const Transform& t, const std::vector<std::string>& without) {
    for (const Feature& each : from.features()) {
        if (each.type != FeatureType::Extrude && each.type != FeatureType::Cut) continue;
        if (std::find(without.begin(), without.end(), each.name) != without.end()) continue;
        Feature copy = each;
        copy.id = 0;
        copy.sketches.clear();
        for (const FeatureId id : each.sketches) {
            const Feature* drawn = from.find(id);
            if (drawn == nullptr || !drawn->sketch) continue;
            Feature moved;
            moved.type = FeatureType::Sketch;
            moved.sketch = drawn->sketch;
            if (moved.sketch->frame) {
                SketchFrame f = *moved.sketch->frame;
                f.origin = t.apply(f.origin);
                f.x = turned(t, f.x), f.y = turned(t, f.y), f.normal = turned(t, f.normal);
                moved.sketch->frame = f;
            }
            copy.sketches.push_back(onto.addFeature(std::move(moved)));
        }
        onto.addFeature(std::move(copy));
    }
}

// A bar of a profile from 'from' along the unit vector 'dir', its height along the unit vector 'up'.
// An angle has its corner on the line, one leg along 'up', the other along up × dir.
inline bool barOn(Document& part, ToolboxKind kind, const std::string& size, const Vec& from, const Vec& dir, const Vec& up, double length, const std::string& name) {
    const bool lying = kind == ToolboxKind::SquareTube || kind == ToolboxKind::RectTube || kind == ToolboxKind::HotSquareTube || kind == ToolboxKind::HotRectTube || kind == ToolboxKind::FlatBar;
    auto profile = lying ? section(kind, size, from, up, cross(dir, up)) : section(kind, size, from, cross(up, dir), up);
    if (!profile) return false;
    extrude(part, std::move(*profile), length, name);
    return true;
}
inline Vec plus(const Vec& a, const Vec& b, double k = 1.0) { return {a[0] + k * b[0], a[1] + k * b[1], a[2] + k * b[2]}; }
inline double dot(const Vec& a, const Vec& b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
inline double lengthOf(const Vec& a) { return std::sqrt(dot(a, a)); }
inline Vec unit(const Vec& a) { return {a[0] / lengthOf(a), a[1] / lengthOf(a), a[2] / lengthOf(a)}; }
// Its own rows from three columns.
inline Transform placedBy(const Vec& x, const Vec& y, const Vec& z, const Vec& at) {
    Transform t;
    t.m = {x[0], y[0], z[0], at[0], x[1], y[1], z[1], at[1], x[2], y[2], z[2], at[2]};
    return t;
}

// Everything of the part on the side of the plane through 'point' where n points, as far as 'far'.
inline void trim(Document& part, const Vec& point, const Vec& n, double far, const std::string& name) {
    const Vec x = unit(std::fabs(n[0]) < 0.9 ? cross({1, 0, 0}, n) : cross({0, 0, 1}, n));
    Sketch box = at(plus(point, n, far), x, cross(n, x));
    rectangle(box, -far, -far, far, far);
    feature(part, FeatureType::Cut, std::move(box), far, name);
}
inline JointPart piece(const std::string& name) {
    JointPart out;
    out.name = name;
    out.part = steelPart(name);
    return out;
}
// A model's parts put into another's; the pieces of the same name together.
inline void put(JointModel& model, std::vector<JointPart> parts, const std::vector<Transform>& places) {
    for (JointPart& each : parts) {
        std::vector<Transform> at;
        for (const Transform& p : places)
            for (const Transform& own : each.places) at.push_back(p * own);
        const auto known = std::find_if(model.parts.begin(), model.parts.end(), [&](const JointPart& m) { return m.name == each.name; });
        if (known != model.parts.end()) {
            known->places.insert(known->places.end(), at.begin(), at.end());
        } else {
            each.places = std::move(at);
            model.parts.push_back(std::move(each));
        }
    }
}
// Drawn on the sheet of bars, seen from there, of this steel.
inline void forWorkshop(JointPart& part, const std::string& from, const std::string& grade) {
    part.bar = true;
    part.plateFrom = from;
    part.grade = grade;
}
// The same part put into coordinates of its own; it then stands at 'place'.
inline JointPart ownFrame(const JointPart& from, const Transform& place) {
    JointPart out = piece(from.name);
    graft(out.part, from.part, place.inverse(), {});
    out.bar = from.bar, out.corners = from.corners, out.plateFrom = from.plateFrom, out.grade = from.grade;
    out.places = {place};
    return out;
}
inline JointView seen(const std::string& from) {
    JointView out;
    out.from = from;
    return out;
}

}  // namespace ctrl3d::core::parts
