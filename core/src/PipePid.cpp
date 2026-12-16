// The piping and instrumentation diagram (P&ID) of an assembly's routes: each route a line
// schematic, not to scale, with the symbols of ISO 10628-2 and the instrument bubbles of ISO 14617
// / ISA-5.1 - the main run straight across, each branch square off where its tee sits, the valves,
// instruments, reducers, expansion joints, vents and drains in the order they lie along the pipe,
// the line's label and the flow's direction; a legend under it and the line list on its own sheet.
#include <algorithm>
#include <cctype>
#include <cmath>
#include <sstream>
#include <cstdio>
#include <cstring>
#include <functional>
#include <map>
#include <memory>
#include <string>

#include "ctrl3d/core/Piping.h"

namespace ctrl3d::core::piping {

namespace {

using Vec3 = std::array<double, 3>;
constexpr double kPi = 3.14159265358979323846;

Vec3 sub(const Vec3& a, const Vec3& b) { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }
double dot(const Vec3& a, const Vec3& b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
double norm(const Vec3& a) { return std::sqrt(dot(a, a)); }
Point2 plus(const Point2& a, const Point2& b, double k = 1.0) { return {a.x + k * b.x, a.y + k * b.y}; }
Point2 left(const Point2& d) { return {-d.y, d.x}; }

struct Picture {
    Underlay drawn;
    void line(std::vector<Point2> points, const char* layer, double width = 0.0, int kind = 1, bool closed = false, bool filled = false) {
        Underlay::Path path;
        path.points = std::move(points);
        path.layer = layer;
        path.width = width;
        path.line = kind;
        path.closed = closed;
        path.filled = filled;
        drawn.paths.push_back(std::move(path));
    }
    void circle(const Point2& at, double radius, const char* layer, bool filled = false, double width = 0.0) {
        std::vector<Point2> points;
        for (int i = 0; i < 32; ++i) {
            const double a = 2.0 * kPi * i / 32.0;
            points.push_back({at.x + radius * std::cos(a), at.y + radius * std::sin(a)});
        }
        line(std::move(points), layer, width, 1, true, filled);
    }
    void text(const Point2& at, std::string text, double height, double angle, int align, int valign, const char* layer) {
        Underlay::Text t;
        t.at = at;
        t.text = std::move(text);
        t.height = height;
        t.angle = angle;
        t.align = align;
        t.valign = valign;
        t.layer = layer;
        drawn.texts.push_back(std::move(t));
    }
};

// What lies along a run, at its distance from the run's start.
struct Event {
    double station = 0.0;
    std::string kind;  // "valve", "instrument", "branch", "compensator", "vent", "drain"
    std::string type;  // the valve's or instrument's type
    int child = -1;    // a branch's run; an edit's index
};

// A run's corners a millimetre apart at least.
std::vector<Vec3> cornersOf(const PipeRun& run) {
    std::vector<Vec3> points;
    for (const auto& p : run.points) {
        if (points.empty() || norm(sub(p, points.back())) > 1.0) points.push_back(p);
    }
    return points;
}

// How far along a run a point lies, if it lies on it (within a millimetre).
bool stationOf(const std::vector<Vec3>& points, const Vec3& p, double& station) {
    double walked = 0.0;
    for (std::size_t i = 0; i + 1 < points.size(); ++i) {
        const Vec3 d = sub(points[i + 1], points[i]);
        const double l = norm(d);
        if (l < 1e-9) continue;
        const double t = std::clamp(dot(sub(p, points[i]), d) / (l * l), 0.0, 1.0);
        const Vec3 foot{points[i][0] + d[0] * t, points[i][1] + d[1] * t, points[i][2] + d[2] * t};
        if (norm(sub(p, foot)) < 1.0) {
            station = walked + t * l;
            return true;
        }
        walked += l;
    }
    return false;
}

constexpr double kStep = 20.0;    // paper mm between two things on a line
constexpr double kBranch = 12.0;  // a branch's first stretch before its first thing

// The symbols, centred on 'at', along 'along' (a unit vector on the paper).
void valveSymbol(Picture& p, const std::string& type, const Point2& at, const Point2& along) {
    const Point2 across = left(along);
    const double half = 3.0, wide = 2.0;
    const Point2 a = plus(at, along, -half), b = plus(at, along, half);
    if (type == "strainer") {
        // A Y-strainer: a box with its screen across.
        const std::vector<Point2> box = {plus(a, across, -wide), plus(b, across, -wide), plus(b, across, wide), plus(a, across, wide)};
        p.line(box, "PIPE", 0.35, 1, true);
        p.line({plus(a, across, -wide), plus(b, across, wide)}, "PIPE", 0.25, 2);
        return;
    }
    if (type == "flowmeter") {
        const std::vector<Point2> box = {plus(a, across, -wide), plus(b, across, -wide), plus(b, across, wide), plus(a, across, wide)};
        p.line(box, "PIPE", 0.35, 1, true);
        return;
    }
    // Two triangles point to point.
    const std::vector<Point2> first = {plus(a, across, -wide), plus(a, across, wide), at};
    const std::vector<Point2> second = {plus(b, across, -wide), plus(b, across, wide), at};
    p.line(first, "PIPE", 0.35, 1, true, type == "check");
    p.line(second, "PIPE", 0.35, 1, true);
    if (type == "globe") p.circle(at, 0.9, "PIPE", true);
    if (type == "ball") p.circle(at, 1.1, "PIPE", false, 0.35);
    if (type == "butterfly") p.line({plus(at, across, -wide - 0.8), plus(at, across, wide + 0.8)}, "PIPE", 0.35);
    if (type != "check") {
        // The hand wheel's stem.
        p.line({plus(at, across, wide * 0.0), plus(at, across, 3.6)}, "PIPE", 0.25);
        p.line({plus(plus(at, across, 3.6), along, -1.4), plus(plus(at, across, 3.6), along, 1.4)}, "PIPE", 0.35);
    } else {
        // The flow it lets through.
        p.line({plus(plus(at, across, 3.6), along, -2.0), plus(plus(at, across, 3.6), along, 2.0)}, "PIPE", 0.25);
        p.line({plus(plus(at, across, 3.6), along, 2.0), plus(plus(plus(at, across, 3.6), along, 1.0), across, 0.6)}, "PIPE", 0.25);
    }
}

// An instrument's bubble (field mounted) on a leader, its letters over its number.
void bubble(Picture& p, const Point2& on, const Point2& out, const std::string& letters, const std::string& number) {
    const Point2 centre = plus(on, out, 9.5);
    p.line({on, plus(on, out, 5.5)}, "TEXT", 0.25, 3);
    p.circle(centre, 4.0, "TEXT", false, 0.35);
    p.text({centre.x, centre.y + 0.4}, letters, 2.0, 0.0, 1, 0, "TEXT");
    p.text({centre.x, centre.y - 0.4}, number, 1.8, 0.0, 1, 2, "TEXT");
}

// A tag's letters and number ("FIC-101" -> "FIC", "101").
std::pair<std::string, std::string> tagParts(const std::string& tag) {
    const auto dash = tag.find('-');
    if (dash == std::string::npos) {
        std::size_t i = 0;
        while (i < tag.size() && std::isalpha(static_cast<unsigned char>(tag[i]))) ++i;
        return {tag.substr(0, i), tag.substr(i)};
    }
    return {tag.substr(0, dash), tag.substr(dash + 1)};
}

// An ISA-5.1 bubble at 'centre': in the field a plain circle, on the control room's panel a line
// across it, on a local panel two, in the DCS (shared display) in a square.
void isaBubble(Picture& p, const Point2& centre, const std::string& tag, const std::string& location) {
    const double r = 4.0;
    p.circle(centre, r, "TEXT", false, 0.35);
    if (location == "panel") p.line({{centre.x - r, centre.y}, {centre.x + r, centre.y}}, "TEXT", 0.25);
    if (location == "local") {
        for (const double dy : {-0.5, 0.5}) {
            const double half = std::sqrt(r * r - dy * dy);
            p.line({{centre.x - half, centre.y + dy}, {centre.x + half, centre.y + dy}}, "TEXT", 0.18, 2);
        }
    }
    if (location == "dcs") {
        p.line({{centre.x - r, centre.y - r}, {centre.x + r, centre.y - r}, {centre.x + r, centre.y + r}, {centre.x - r, centre.y + r}}, "TEXT",
               0.25, 1, true);
    }
    const auto [letters, number] = tagParts(tag);
    p.text({centre.x, centre.y + 0.5}, letters, letters.size() > 3 ? 1.6 : 2.0, 0.0, 1, 0, "TEXT");
    p.text({centre.x, centre.y - 0.5}, number, 1.8, 0.0, 1, 2, "TEXT");
}

// A control valve: a globe body, its stem up to a diaphragm actuator (a dome); the way it fails
// beside it. Returns the actuator's top, where its signal comes in.
Point2 controlValveSymbol(Picture& p, const Point2& at, const Point2& along, const std::string& tag, const std::string& fail) {
    const Point2 across = left(along);
    const double half = 3.0, wide = 2.0;
    const Point2 a = plus(at, along, -half), b = plus(at, along, half);
    p.line({plus(a, across, -wide), plus(a, across, wide), at}, "PIPE", 0.35, 1, true);
    p.line({plus(b, across, -wide), plus(b, across, wide), at}, "PIPE", 0.35, 1, true);
    const Point2 base = plus(at, across, 5.5);
    p.line({at, base}, "PIPE", 0.25);
    std::vector<Point2> dome = {plus(base, along, -3.2)};
    for (int i = 0; i <= 12; ++i) {
        const double t = kPi * i / 12.0;
        dome.push_back(plus(plus(base, along, -3.2 * std::cos(t)), across, 2.6 * std::sin(t)));
    }
    p.line(dome, "PIPE", 0.35, 1, true);
    p.text(plus(plus(base, along, 4.0), across, 1.6), tag, 2.0, 0.0, 0, 1, "TEXT");
    if (!fail.empty()) p.text(plus(plus(at, along, 3.6), across, -2.6), fail, 1.8, 0.0, 0, 1, "TEXT");
    return plus(base, across, 2.6);
}

// An on/off (block) valve: a ball valve's body, its stem up to a piston actuator (a box); its tag and
// the way it fails beside it. Returns the actuator's top.
Point2 onoffValveSymbol(Picture& p, const Point2& at, const Point2& along, const std::string& tag, const std::string& fail) {
    const Point2 across = left(along);
    const double half = 3.0, wide = 2.0;
    const Point2 a = plus(at, along, -half), b = plus(at, along, half);
    p.line({plus(a, across, -wide), plus(a, across, wide), at}, "PIPE", 0.35, 1, true);
    p.line({plus(b, across, -wide), plus(b, across, wide), at}, "PIPE", 0.35, 1, true);
    p.circle(at, 1.1, "PIPE", false, 0.35);
    const Point2 base = plus(at, across, 4.0);
    p.line({plus(at, across, 1.1), base}, "PIPE", 0.25);
    p.line({plus(base, along, -2.6), plus(base, along, 2.6), plus(plus(base, along, 2.6), across, 3.4), plus(plus(base, along, -2.6), across, 3.4)},
           "PIPE", 0.35, 1, true);
    if (!tag.empty()) p.text(plus(plus(base, along, 3.6), across, 1.7), tag, 2.0, 0.0, 0, 1, "TEXT");
    if (!fail.empty()) p.text(plus(plus(at, along, 3.6), across, -2.6), fail, 1.8, 0.0, 0, 1, "TEXT");
    return plus(base, across, 3.4);
}

void reducerSymbol(Picture& p, const Point2& at, const Point2& along) {
    const Point2 across = left(along);
    p.line({plus(plus(at, along, -2.5), across, -2.2), plus(plus(at, along, 2.5), across, -1.3), plus(plus(at, along, 2.5), across, 1.3),
            plus(plus(at, along, -2.5), across, 2.2)},
           "PIPE", 0.35, 1, true);
}

void compensatorSymbol(Picture& p, const Point2& at, const Point2& along) {
    const Point2 across = left(along);
    for (const double s : {-3.0, 3.0}) p.line({plus(plus(at, along, s), across, -2.4), plus(plus(at, along, s), across, 2.4)}, "PIPE", 0.35);
    std::vector<Point2> zig;
    for (int i = 0; i <= 6; ++i) zig.push_back(plus(plus(at, along, -3.0 + i), across, i % 2 ? 1.8 : -1.8));
    p.line(zig, "PIPE", 0.25);
}

void endSymbol(Picture& p, const std::string& kind, const Point2& at, const Point2& outward) {
    const Point2 across = left(outward);
    if (kind == "flange" || kind == "nozzle") {
        for (const double back : {0.0, -1.0}) {
            const Point2 c = plus(at, outward, back);
            p.line({plus(c, across, -2.6), plus(c, across, 2.6)}, "PIPE", 0.5);
        }
    } else if (kind == "cap") {
        std::vector<Point2> arc;
        for (int i = 0; i <= 12; ++i) {
            const double a = kPi * i / 12.0;
            arc.push_back(plus(plus(at, across, 2.0 * std::cos(a)), outward, 2.0 * std::sin(a) - 2.0));
        }
        p.line(arc, "PIPE", 0.5);
    } else {
        // Open: where it goes on, an arrow-shaped box (an off-sheet connector).
        const Point2 a = plus(at, outward, 0.0), b = plus(at, outward, 8.0), tip = plus(at, outward, 10.5);
        p.line({plus(a, across, -2.0), plus(b, across, -2.0), tip, plus(b, across, 2.0), plus(a, across, 2.0)}, "PIPE", 0.25, 1, true);
    }
}

void flowArrow(Picture& p, const Point2& at, const Point2& along) {
    const Point2 across = left(along);
    p.line({plus(at, along, 1.6), plus(plus(at, along, -1.6), across, 1.1), plus(plus(at, along, -1.6), across, -1.1)}, "PIPE", 0.0, 1, true, true);
}

std::string number(int n) { return std::to_string(n); }

// A piece of equipment (ISO 10628-2) where a line ends at 'at', going on 'outward', its name under it.
void equipmentSymbol(Picture& p, const PidEquipment& e, const Point2& at, const Point2& outward) {
    const Point2 across = left(outward);
    const double r = 6.0;
    const Point2 c = plus(at, outward, r);
    if (e.kind == "pump") {
        // A circle, the delivery tangent out of its top, its feet under it.
        p.circle(c, r, "PIPE", false, 0.5);
        p.line({{c.x - r * 0.6, c.y + r * 0.8}, {c.x + r * 0.6, c.y + r * 0.8}}, "PIPE", 0.35);
        p.line({{c.x - r * 0.8, c.y - r * 0.6}, {c.x - r, c.y - r - 1.5}, {c.x + r, c.y - r - 1.5}, {c.x + r * 0.8, c.y - r * 0.6}}, "PIPE", 0.35);
    } else if (e.kind == "compressor") {
        p.circle(c, r, "PIPE", false, 0.5);
        p.line({plus(plus(c, outward, -r * 0.8), across, r * 0.55), plus(plus(c, outward, r * 0.8), across, r * 0.3)}, "PIPE", 0.35);
        p.line({plus(plus(c, outward, -r * 0.8), across, -r * 0.55), plus(plus(c, outward, r * 0.8), across, -r * 0.3)}, "PIPE", 0.35);
    } else if (e.kind == "exchanger") {
        p.circle(c, r, "PIPE", false, 0.5);
        std::vector<Point2> zig;
        for (int i = 0; i <= 6; ++i) zig.push_back(plus(plus(c, outward, -r + i * r / 3.0), across, i % 2 ? 2.2 : -2.2));
        p.line(zig, "PIPE", 0.35);
    } else if (e.kind == "vessel" || e.kind == "mixer") {
        // Upright, with dished ends; a mixer's agitator (its motor, shaft and blades) from its top.
        const double w = 6.0, h = 10.0;
        std::vector<Point2> outline;
        for (int i = 0; i <= 12; ++i) {
            const double a = kPi * i / 12.0;
            outline.push_back({c.x + w * std::cos(a), c.y + h + 3.0 * std::sin(a)});
        }
        for (int i = 0; i <= 12; ++i) {
            const double a = kPi + kPi * i / 12.0;
            outline.push_back({c.x + w * std::cos(a), c.y - h + 3.0 * std::sin(a)});
        }
        p.line(outline, "PIPE", 0.5, 1, true);
        if (e.kind == "mixer") {
            p.circle({c.x, c.y + h + 6.5}, 2.2, "PIPE", false, 0.35);
            p.text({c.x, c.y + h + 6.5}, "M", 2.0, 0.0, 1, 1, "TEXT");
            p.line({{c.x, c.y + h + 4.3}, {c.x, c.y - h + 2.0}}, "PIPE", 0.25);
            p.line({{c.x - 3.0, c.y - h + 2.0}, {c.x + 3.0, c.y - h + 2.0}}, "PIPE", 0.5);
        }
    } else if (e.kind == "filter") {
        p.line({{c.x - r, c.y - r * 0.7}, {c.x + r, c.y - r * 0.7}, {c.x + r, c.y + r * 0.7}, {c.x - r, c.y + r * 0.7}}, "PIPE", 0.5, 1, true);
        p.line({{c.x - r, c.y - r * 0.7}, {c.x + r, c.y + r * 0.7}}, "PIPE", 0.25, 2);
    } else {
        p.line({{c.x - r, c.y - r * 0.7}, {c.x + r, c.y - r * 0.7}, {c.x + r, c.y + r * 0.7}, {c.x - r, c.y + r * 0.7}}, "PIPE", 0.5, 1, true);
    }
    const double under = e.kind == "vessel" || e.kind == "mixer" ? 14.5 : r + 3.0;
    p.text({c.x, c.y - under}, e.name, 2.2, 0.0, 1, 2, "TEXT");
}

// The legend: three columns of eight under 'top', from 'areaLeft'.
void drawLegend(Picture& p, double areaLeft, double top) {
    {
        p.text({areaLeft - 6.0, top}, "Legend (ISO 10628-2, ISO 14617 / ISA-5.1). Not to scale: things in the order they lie along each line.", 2.5,
               0.0, 0, 0, "TEXT");
        struct Item {
            const char* name;
            std::function<void(const Point2&)> draw;
        };
        const Point2 x{1, 0};
        const std::vector<Item> items = {
            {"Gate valve", [&](const Point2& at) { valveSymbol(p, "gate", at, x); }},
            {"Globe valve", [&](const Point2& at) { valveSymbol(p, "globe", at, x); }},
            {"Ball valve", [&](const Point2& at) { valveSymbol(p, "ball", at, x); }},
            {"Butterfly valve", [&](const Point2& at) { valveSymbol(p, "butterfly", at, x); }},
            {"Check valve", [&](const Point2& at) { valveSymbol(p, "check", at, x); }},
            {"Strainer", [&](const Point2& at) { valveSymbol(p, "strainer", at, x); }},
            {"Flowmeter (FE)", [&](const Point2& at) { valveSymbol(p, "flowmeter", at, x); }},
            {"Reducer", [&](const Point2& at) { reducerSymbol(p, at, x); }},
            {"Expansion joint", [&](const Point2& at) { compensatorSymbol(p, at, x); }},
            {"Flanged end", [&](const Point2& at) { endSymbol(p, "flange", plus(at, x, 2.0), x); }},
            {"Cap", [&](const Point2& at) { endSymbol(p, "cap", plus(at, x, 2.0), x); }},
            {"Continues", [&](const Point2& at) { endSymbol(p, "open", plus(at, x, -4.0), x); }},
            {"Flow", [&](const Point2& at) { flowArrow(p, at, x); }},
            {"Instrument (TI, PI)", [&](const Point2& at) { p.circle(at, 2.6, "TEXT", false, 0.35); }},
            {"Vent (V), drain (D)", [&](const Point2& at) {
                 p.line({{at.x, at.y - 2.0}, {at.x, at.y + 2.5}}, "PIPE", 0.35);
                 p.line({{at.x - 1.5, at.y + 2.5}, {at.x + 1.5, at.y + 2.5}}, "PIPE", 0.5);
             }},
            {"Pump", [&](const Point2& at) {
                 p.circle(at, 2.6, "PIPE", false, 0.35);
                 p.line({{at.x - 1.6, at.y + 2.0}, {at.x + 1.6, at.y + 2.0}}, "PIPE", 0.25);
             }},
            {"Vessel, tank", [&](const Point2& at) {
                 p.line({{at.x - 2.0, at.y - 2.6}, {at.x + 2.0, at.y - 2.6}, {at.x + 2.0, at.y + 2.6}, {at.x - 2.0, at.y + 2.6}}, "PIPE", 0.35, 1, true);
             }},
            {"Heat exchanger", [&](const Point2& at) {
                 p.circle(at, 2.6, "PIPE", false, 0.35);
                 p.line({{at.x - 2.6, at.y}, {at.x - 1.3, at.y + 1.2}, {at.x, at.y - 1.2}, {at.x + 1.3, at.y + 1.2}, {at.x + 2.6, at.y}}, "PIPE", 0.25);
             }},
            {"Line: size-line-class(-I insulated)", [&](const Point2& at) { p.line({{at.x - 5.0, at.y}, {at.x + 5.0, at.y}}, "PIPE", 0.7); }},
            {"Control valve (fails closed FC, open FO)", [&](const Point2& at) {
                 p.line({{at.x - 2.0, at.y - 1.3}, {at.x - 2.0, at.y + 1.3}, {at.x, at.y}}, "PIPE", 0.35, 1, true);
                 p.line({{at.x + 2.0, at.y - 1.3}, {at.x + 2.0, at.y + 1.3}, {at.x, at.y}}, "PIPE", 0.35, 1, true);
                 std::vector<Point2> dome;
                 for (int i = 0; i <= 8; ++i) dome.push_back({at.x - 2.0 * std::cos(kPi * i / 8.0), at.y + 1.6 + 1.4 * std::sin(kPi * i / 8.0)});
                 p.line(dome, "PIPE", 0.25, 1, true);
             }},
            {"Instrument: field, panel, DCS", [&](const Point2& at) {
                 p.circle({at.x - 3.5, at.y}, 1.6, "TEXT", false, 0.25);
                 p.circle({at.x + 0.5, at.y}, 1.6, "TEXT", false, 0.25);
                 p.line({{at.x - 1.1, at.y}, {at.x + 2.1, at.y}}, "TEXT", 0.2);
                 p.circle({at.x + 4.5, at.y}, 1.6, "TEXT", false, 0.25);
                 p.line({{at.x + 2.9, at.y - 1.6}, {at.x + 6.1, at.y - 1.6}, {at.x + 6.1, at.y + 1.6}, {at.x + 2.9, at.y + 1.6}}, "TEXT", 0.2, 1, true);
             }},
            {"On/off valve (piston actuator)", [&](const Point2& at) { onoffValveSymbol(p, at, x, "", ""); }},
            {"Mixing vessel (agitator)", [&](const Point2& at) {
                 p.line({{at.x - 2.0, at.y - 2.6}, {at.x + 2.0, at.y - 2.6}, {at.x + 2.0, at.y + 1.6}, {at.x - 2.0, at.y + 1.6}}, "PIPE", 0.35, 1, true);
                 p.line({{at.x, at.y + 1.6}, {at.x, at.y - 1.6}}, "PIPE", 0.25);
                 p.line({{at.x - 1.2, at.y - 1.6}, {at.x + 1.2, at.y - 1.6}}, "PIPE", 0.35);
                 p.circle({at.x, at.y + 2.6}, 1.0, "PIPE", false, 0.25);
             }},
            {"Signal: electric, pneumatic", [&](const Point2& at) {
                 p.line({{at.x - 6.0, at.y + 1.0}, {at.x + 6.0, at.y + 1.0}}, "TEXT", 0.25, 2);
                 p.line({{at.x - 6.0, at.y - 1.2}, {at.x + 6.0, at.y - 1.2}}, "TEXT", 0.25);
                 for (const double k : {-0.6, 0.6}) p.line({{at.x + k - 0.6, at.y - 2.2}, {at.x + k + 0.6, at.y - 0.2}}, "TEXT", 0.2);
             }},
        };
        for (std::size_t i = 0; i < items.size(); ++i) {
            // Three columns of eight, clear of the title block.
            const double column = static_cast<double>(i / 8), row = static_cast<double>(i % 8);
            const Point2 at{areaLeft + column * 68.0, top - 5.5 - row * 5.6};
            p.line({{at.x - 7.0, at.y}, {at.x + 7.0, at.y}}, "PIPE", 0.35);
            items[i].draw(at);
            p.text({at.x + 11.0, at.y}, items[i].name, 2.0, 0.0, 0, 1, "TEXT");
        }
    }
}

}  // namespace

std::string equipmentKind(const std::string& name) {
    std::string low;
    for (const unsigned char ch : name) low += static_cast<char>(std::tolower(ch));
    // The capitals with accents the program's languages use, lowered too (UTF-8).
    static const std::pair<const char*, const char*> capitals[] = {
        {"Č", "č"}, {"Š", "š"}, {"Ž", "ž"}, {"Ý", "ý"}, {"Á", "á"}, {"É", "é"}, {"Í", "í"}, {"Ó", "ó"}, {"Ú", "ú"},
        {"Ň", "ň"}, {"Ť", "ť"}, {"Ď", "ď"}, {"Ľ", "ľ"}, {"Ř", "ř"}, {"Ő", "ő"}, {"Ű", "ű"}, {"Ä", "ä"}, {"Ö", "ö"},
        {"Ü", "ü"}, {"Ł", "ł"}, {"Ś", "ś"}, {"Ź", "ź"}, {"Ż", "ż"}, {"Ô", "ô"}, {"Ů", "ů"}, {"Ě", "ě"}};
    for (const auto& [upper, lower] : capitals) {
        for (std::size_t at = low.find(upper); at != std::string::npos; at = low.find(upper, at)) low.replace(at, std::strlen(upper), lower);
    }
    const auto has = [&](std::initializer_list<const char*> words) {
        for (const char* w : words) {
            if (low.find(w) != std::string::npos) return true;
        }
        return false;
    };
    if (has({"compressor", "kompresor", "kompressor", "compresseur", "compresor", "compressore", "sprężarka", "sprezarka"})) return "compressor";
    if (has({"pump", "čerpad", "cerpad", "pumpe", "bomba", "pompe", "pompa", "szivatty"})) return "pump";
    if (has({"mixer", "mixing", "miešač", "miesac", "miešadl", "miesadl", "míchač", "michac", "mischer", "rührwerk", "ruhrwerk", "agitat",
             "reactor", "reaktor", "mélangeur", "melangeur", "mezclador", "miscelatore", "mieszalnik", "keverő", "kevero"})) return "mixer";
    if (has({"exchanger", "výmenník", "vymennik", "výměník", "vymenik", "tauscher", "intercambiador", "échangeur", "echangeur", "hőcserél",
             "hocserel", "scambiatore", "wymiennik"})) return "exchanger";
    if (has({"tank", "vessel", "nádrž", "nadrz", "nádob", "nadob", "zásobník", "zasobnik", "behälter", "behalter", "kessel", "boiler",
             "kotol", "kotel", "depósito", "deposito", "réservoir", "reservoir", "cuve", "tartály", "tartaly", "serbatoio", "zbiornik"})) return "vessel";
    if (has({"filter", "filtr", "filtro", "filtre", "szűrő"})) return "filter";
    return "equipment";
}

std::string pidEditsText(const PidEdits& edits) {
    std::ostringstream out;
    const auto num = [](double v) {
        char buffer[32];
        std::snprintf(buffer, sizeof buffer, "%.4g", v);
        return std::string(buffer);
    };
    for (const PidInstrument& i : edits.instruments) {
        out << "instrument|" << i.tag << "|" << i.route << "|" << i.run << "|" << num(i.at) << "|" << i.location << "|" << (i.online ? 1 : 0) << "|"
            << i.equipment << "\n";
    }
    for (const PidControlValve& v : edits.valves) {
        out << "valve|" << v.tag << "|" << v.route << "|" << v.run << "|" << num(v.at) << "|" << v.fail << "|" << (v.onoff ? 1 : 0) << "\n";
    }
    for (const PidSignal& g : edits.links) out << "signal|" << g.from << "|" << g.to << "|" << g.kind << "\n";
    for (const PidNote& n : edits.notes) {
        std::string text = n.text;
        for (std::size_t at = text.find('\n'); at != std::string::npos; at = text.find('\n', at)) text.replace(at, 1, "\\n");
        out << "note|" << n.sheet << "|" << num(n.x) << "|" << num(n.y) << "|" << text << "\n";
    }
    for (const PidMove& m : edits.moves) out << "move|" << m.route << "|" << num(m.dx) << "|" << num(m.dy) << "\n";
    return out.str();
}

PidEdits pidEditsFromText(const std::string& text) {
    PidEdits edits;
    std::istringstream in(text);
    for (std::string line; std::getline(in, line);) {
        std::vector<std::string> f;
        std::size_t from = 0;
        for (std::size_t bar = line.find('|'); ; bar = line.find('|', from)) {
            f.push_back(line.substr(from, bar == std::string::npos ? std::string::npos : bar - from));
            if (bar == std::string::npos) break;
            from = bar + 1;
            if (f.front() == "note" && f.size() == 4) {  // a note's text may hold bars
                f.push_back(line.substr(from));
                break;
            }
        }
        if (f.empty()) continue;
        if (f[0] == "instrument" && f.size() >= 7) {
            edits.instruments.push_back({f[1], f[2], std::atoi(f[3].c_str()), std::atof(f[4].c_str()), f[5], f[6] != "0", f.size() >= 8 ? f[7] : std::string()});
        } else if (f[0] == "valve" && f.size() >= 6) {
            edits.valves.push_back({f[1], f[2], std::atoi(f[3].c_str()), std::atof(f[4].c_str()), f[5], f.size() >= 7 && f[6] == "1"});
        } else if (f[0] == "signal" && f.size() >= 4) {
            edits.links.push_back({f[1], f[2], f[3]});
        } else if (f[0] == "note" && f.size() >= 5) {
            std::string t = f[4];
            for (std::size_t at = t.find("\\n"); at != std::string::npos; at = t.find("\\n", at)) t.replace(at, 2, "\n");
            edits.notes.push_back({std::atoi(f[1].c_str()), std::atof(f[2].c_str()), std::atof(f[3].c_str()), t});
        } else if (f[0] == "move" && f.size() >= 4) {
            edits.moves.push_back({f[1], std::atof(f[2].c_str()), std::atof(f[3].c_str())});
        }
    }
    return edits;
}

std::string instrumentFunction(const std::string& tag) {
    const std::string letters = tagParts(tag).first;
    if (letters.empty()) return std::string();
    static const std::map<char, const char*> first = {
        {'A', "Analysis"}, {'B', "Burner"}, {'C', "Conductivity"}, {'D', "Density"}, {'E', "Voltage"}, {'F', "Flow"}, {'H', "Hand"},
        {'I', "Current"}, {'J', "Power"}, {'K', "Time"}, {'L', "Level"}, {'M', "Moisture"}, {'P', "Pressure"}, {'Q', "Quantity"},
        {'R', "Radiation"}, {'S', "Speed"}, {'T', "Temperature"}, {'U', "Multivariable"}, {'V', "Vibration"}, {'W', "Weight"},
        {'X', "Unclassified"}, {'Y', "Event"}, {'Z', "Position"}};
    static const std::map<char, const char*> then = {
        {'A', "alarm"}, {'C', "controller"}, {'E', "element"}, {'G', "gauge"}, {'H', "high"}, {'I', "indicating"}, {'K', "control station"},
        {'L', "low"}, {'R', "recording"}, {'S', "switch"}, {'T', "transmitter"}, {'V', "valve"}, {'W', "well"}, {'Y', "relay"}, {'Z', "driver"}};
    const auto f = first.find(static_cast<char>(std::toupper(static_cast<unsigned char>(letters[0]))));
    std::string out = f != first.end() ? f->second : letters.substr(0, 1);
    std::size_t i = 1;
    // A modifier straight after the first letter: differential, ratio, totalizing.
    if (letters.size() > 2 || (letters.size() == 2 && (letters[1] == 'D' || letters[1] == 'Q'))) {
        const char m = letters[1];
        if (m == 'D') {
            out = "Differential " + std::string(1, static_cast<char>(std::tolower(out[0]))) + out.substr(1);
            ++i;
        } else if (m == 'Q') {
            out += " totalizing";
            ++i;
        } else if (m == 'F' && out == "Flow") {
            out += " ratio";
            ++i;
        }
    }
    for (; i < letters.size(); ++i) {
        const auto t = then.find(static_cast<char>(std::toupper(static_cast<unsigned char>(letters[i]))));
        if (t != then.end()) out += std::string(" ") + t->second;
    }
    return out;
}

Document routesPid(const std::vector<PipeRoute>& allRoutes, const std::string& title, const std::vector<PidEquipment>& equipment,
                   const PidEdits& edits) {
    // Cable trays are not process lines.
    std::vector<PipeRoute> routes;
    for (const PipeRoute& r : allRoutes) {
        if (!isTrayRoute(r) && !isDuctRoute(r)) routes.push_back(r);
    }
    Drawing drawing;
    Sheet blank = drawing.sheets.front();
    blank.format = SheetFormat::A3;
    blank.landscape = true;
    blank.titleBlock.fields["title"] = title;
    blank.titleBlock.fields["number"] = "P&ID";
    const double sheetWidth = blank.size()[0], sheetHeight = blank.size()[1];
    const double areaLeft = 30.0, areaRight = sheetWidth - 30.0, areaTop = sheetHeight - 18.0, areaBottom = 66.0;

    int tag = 100;
    std::map<std::string, std::pair<std::size_t, Point2>> centres;  // a tag: its sheet's picture, where its signal meets it
    // Each piece of equipment drawn once, where its first line meets it; the other lines that
    // meet it end in a connector that names it and the line it is drawn at.
    std::map<std::string, std::string> drawnAt;  // equipment -> its line
    const std::string* currentLine = nullptr;
    const auto equipmentEnd = [&](Picture& p, const PidEquipment& e, const Point2& at, const Point2& outward, bool start) {
        const auto drawn = drawnAt.find(e.name);
        if (drawn == drawnAt.end()) {
            equipmentSymbol(p, e, at, outward);
            drawnAt[e.name] = currentLine ? *currentLine : std::string();
            return;
        }
        endSymbol(p, "open", at, outward);
        const std::string text = std::string(start ? "from " : "to ") + e.name + (drawn->second.empty() || (currentLine && drawn->second == *currentLine)
                                                                                     ? std::string()
                                                                                     : " (at " + drawn->second + ")");
        const Point2 tip = plus(at, outward, 12.5);
        if (std::fabs(outward.x) > 0.5) {
            p.text(tip, text, 2.0, 0.0, outward.x > 0 ? 0 : 2, 1, "TEXT");
        } else {
            p.text({tip.x, tip.y + (outward.y > 0 ? 0.0 : -1.0)}, text, 2.0, 0.0, 1, outward.y > 0 ? 0 : 2, "TEXT");
        }
    };
    std::vector<Picture> pictures(1);
    double cursor = areaTop;  // the top of the next route's lane

    for (const PipeRoute& route : routes) {
        currentLine = &route.name;
        std::map<std::string, std::string> spec;
        for (const PipingField& field : routeFields(route.spec)) spec[field.id] = field.value;
        const std::size_t count = route.runs.size();
        std::vector<std::vector<Vec3>> corners(count);
        std::vector<double> lengths(count, 0.0);
        for (std::size_t r = 0; r < count; ++r) {
            corners[r] = cornersOf(route.runs[r]);
            for (std::size_t i = 0; i + 1 < corners[r].size(); ++i) lengths[r] += norm(sub(corners[r][i + 1], corners[r][i]));
        }
        // What lies along each run.
        std::vector<std::vector<Event>> events(count);
        std::vector<int> parent(count, -1);
        for (std::size_t r = 0; r < count; ++r) {
            const PipeRun& run = route.runs[r];
            if (corners[r].size() < 2) continue;
            for (std::size_t k = 0; k < run.points.size(); ++k) {
                double at = 0.0;
                if (!stationOf(corners[r], run.points[k], at)) continue;
                if (!run.valveAt(k).empty()) events[r].push_back({at, "valve", run.valveAt(k)});
                if (!run.instrumentAt(k).empty()) events[r].push_back({at, "instrument", run.instrumentAt(k)});
                if (run.fixingAt(k) == "compensator") events[r].push_back({at, "compensator", ""});
            }
            for (std::size_t i = 0; i < edits.instruments.size(); ++i) {
                const PidInstrument& in = edits.instruments[i];
                if (in.route == route.name && in.run == static_cast<int>(r)) {
                    events[r].push_back({std::clamp(in.at, 0.0, 1.0) * lengths[r], in.online ? "tag" : "controller", in.tag, static_cast<int>(i)});
                }
            }
            for (std::size_t i = 0; i < edits.valves.size(); ++i) {
                const PidControlValve& v = edits.valves[i];
                if (v.route == route.name && v.run == static_cast<int>(r)) {
                    events[r].push_back({std::clamp(v.at, 0.0, 1.0) * lengths[r], "cvalve", v.tag, static_cast<int>(i)});
                }
            }
            for (std::size_t b = r + 1; b < count; ++b) {
                if (parent[b] >= 0 || corners[b].empty()) continue;
                double at = 0.0;
                if (stationOf(corners[r], corners[b].front(), at) && at > 0.5 && at < lengths[r] - 0.5) {
                    parent[b] = static_cast<int>(r);
                    events[r].push_back({at, "branch", "", static_cast<int>(b)});
                }
            }
        }
        if (spec["ventsDrains"] == "add") {
            for (const RouteHighLow& hl : routeHighLows(route)) {
                if (hl.run < 0 || static_cast<std::size_t>(hl.run) >= count) continue;
                const PipeRun& run = route.runs[static_cast<std::size_t>(hl.run)];
                const std::size_t k = static_cast<std::size_t>((hl.from + hl.to) / 2);
                double at = 0.0;
                if (k < run.points.size() && stationOf(corners[static_cast<std::size_t>(hl.run)], run.points[k], at)) {
                    events[static_cast<std::size_t>(hl.run)].push_back({at, hl.high ? "vent" : "drain", ""});
                }
            }
        }
        for (auto& list : events) std::stable_sort(list.begin(), list.end(), [](const Event& a, const Event& b) { return a.station < b.station; });

        // Each run's layout along its own direction: where each thing sits, how long it is, and how
        // far its branches reach to its left and right. A branch goes to the left or right of its
        // run in turn, the first to the left (up from a main run drawn to the right).
        struct Layout {
            std::vector<double> at;
            std::vector<int> side;  // +1 left, -1 right, per event
            double length = 0.0, toLeft = 0.0, toRight = 0.0;
        };
        std::vector<Layout> layouts(count);
        // The equipment a run ends at.
        const auto equipmentAt = [&](std::size_t r, bool start) -> const PidEquipment* {
            for (const PidEquipment& e : equipment) {
                if (e.route == route.name && e.run == static_cast<int>(r) && e.atStart == start) return &e;
            }
            return nullptr;
        };
        std::function<void(std::size_t)> measure = [&](std::size_t r) {
            Layout& layout = layouts[r];
            double x = parent[r] >= 0 ? kBranch : kStep;
            int turn = 1;
            for (const Event& e : events[r]) {
                int side = 0;
                double before = 0.0, after = 0.0;
                if (e.kind == "branch") {
                    measure(static_cast<std::size_t>(e.child));
                    side = turn;
                    turn = -turn;
                    const Layout& c = layouts[static_cast<std::size_t>(e.child)];
                    // Turned left, its left reaches back along this run; turned right, forward.
                    before = side > 0 ? c.toLeft : c.toRight;
                    after = side > 0 ? c.toRight : c.toLeft;
                    layout.toLeft = side > 0 ? std::max(layout.toLeft, c.length) : layout.toLeft;
                    layout.toRight = side < 0 ? std::max(layout.toRight, c.length) : layout.toRight;
                } else if (e.kind == "instrument" || e.kind == "tag" || (e.kind == "valve" && e.type == "flowmeter")) {
                    layout.toLeft = std::max(layout.toLeft, 16.0);
                } else if (e.kind == "controller") {
                    layout.toLeft = std::max(layout.toLeft, 30.0);
                } else if (e.kind == "cvalve") {
                    layout.toLeft = std::max(layout.toLeft, 12.0);
                } else if (e.kind == "vent") {
                    layout.toLeft = std::max(layout.toLeft, 9.0);
                } else if (e.kind == "drain") {
                    layout.toRight = std::max(layout.toRight, 9.0);
                } else {
                    layout.toLeft = std::max(layout.toLeft, 6.0);
                }
                x += before;
                layout.at.push_back(x);
                layout.side.push_back(side);
                x += after + kStep;
            }
            layout.length = std::max(x, parent[r] >= 0 ? 24.0 : 60.0);
            const bool held = equipmentAt(r, false) != nullptr || (parent[r] < 0 && equipmentAt(r, true) != nullptr);
            if (equipmentAt(r, false) != nullptr) layout.length += 14.0;  // its symbol and name past the end
            if (held) {
                layout.toLeft = std::max(layout.toLeft, 15.0);
                layout.toRight = std::max(layout.toRight, 18.0);
            }
            layout.toLeft = std::max(layout.toLeft, 8.0);   // the line's label
            layout.toRight = std::max(layout.toRight, 4.0);
        };
        if (count == 0 || corners[0].size() < 2) continue;
        measure(0);
        const Layout& main = layouts[0];
        // Squeezed along to fit across the sheet; the symbols keep their size.
        // Equipment before the start, or the connector to it with its name.
        const PidEquipment* first = equipmentAt(0, true);
        const double lead = first == nullptr ? 0.0 : drawnAt.count(first->name) ? 12.5 + 2.0 * (first->name.size() + 12) * 0.55 : 14.0;
        const double room = areaRight - areaLeft - 24.0 - lead;
        // Squeezed (or stretched, to twice) along to fit across the sheet and under its height; the
        // symbols keep their size.
        const double across = main.toLeft + main.toRight;
        double squeeze = std::min({2.0, room / main.length, (areaTop - areaBottom - 14.0) / across});
        // Stretched no more than the room left on this sheet allows, before going on to another.
        const double roomLeft = (cursor - areaBottom - 14.0) / across;
        const bool hasBranch = std::any_of(events[0].begin(), events[0].end(), [](const Event& e) { return e.kind == "branch"; });
        if (hasBranch && cursor < areaTop && roomLeft >= 1.0) squeeze = std::min(squeeze, std::max(roomLeft, std::min(squeeze, 1.0)));
        if (cursor < areaTop && across * (hasBranch ? std::max(squeeze, 1.0) : 1.0) + 14.0 > cursor - areaBottom) {
            pictures.emplace_back();
            cursor = areaTop;
            squeeze = std::min({2.0, room / main.length, (areaTop - areaBottom - 14.0) / across});
        }
        // Stretched, only its branches reach further across; its symbols and labels keep their size.
        const bool branched = std::any_of(events[0].begin(), events[0].end(), [](const Event& e) { return e.kind == "branch"; });
        const double grown = branched ? std::max(squeeze, 1.0) : 1.0;
        const double lane = across * grown + 14.0;
        Picture& picture = pictures.back();
        Point2 origin{areaLeft + 8.0 + lead, cursor - main.toLeft * grown - 6.0};
        for (const PidMove& m : edits.moves) {
            if (m.route == route.name) origin = {origin.x + m.dx, origin.y + m.dy};
        }
        cursor -= lane;

        std::function<void(std::size_t, Point2, Point2)> draw = [&](std::size_t r, Point2 start, Point2 along) {
            const Layout& layout = layouts[r];
            const PipeRun& run = route.runs[r];
            const Point2 end = plus(start, along, layout.length * squeeze);
            picture.line({start, end}, "PIPE", r == 0 ? 0.7 : 0.5);
            // The line's label: size - line - class, over its start.
            const std::string size = run.size.empty() ? spec["size"] : run.size;
            std::string label = size + "-" + route.name + "-" + (spec["system"] == "butt-weld" || spec["system"].empty() ? spec["flangeRating"]
                                                                                                                       : pipingOptionName("system", spec["system"]));
            if (!spec["insulation"].empty() && spec["insulation"] != "none") label += "-I";
            // Beside the line on its right, where no stem or bubble stands, reading upward or to the right.
            {
                const Point2 right{along.y, -along.x};
                const Point2 anchor = plus(plus(start, along, parent[r] >= 0 ? 3.0 : 4.0), right, 2.4);
                const bool horizontal = std::fabs(along.x) > 0.5;
                const bool forward = horizontal ? along.x > 0.0 : along.y > 0.0;  // reads the way the line goes
                const bool below = horizontal ? right.y < 0.0 : right.x > 0.0;   // the glyphs under the baseline
                picture.text(anchor, label, 2.2, horizontal ? 0.0 : 90.0, forward ? 0 : 2, below ? 2 : 0, "TEXT");
            }
            // Its ends: the start of a branch is its tee; a reducer after it when it is smaller.
            if (parent[r] < 0) {
                if (const PidEquipment* e = equipmentAt(r, true)) {
                    equipmentEnd(picture, *e, start, {-along.x, -along.y}, true);
                } else {
                    endSymbol(picture, run.start, start, {-along.x, -along.y});
                }
            }
            if (const PidEquipment* e = equipmentAt(r, false)) {
                equipmentEnd(picture, *e, end, along, false);
            } else {
                endSymbol(picture, run.finish, end, along);
            }
            if (parent[r] >= 0 && !run.size.empty()) {
                const std::string parentSize = route.runs[static_cast<std::size_t>(parent[r])].size.empty()
                                                   ? spec["size"]
                                                   : route.runs[static_cast<std::size_t>(parent[r])].size;
                if (parentSize != run.size) reducerSymbol(picture, plus(start, along, kBranch * squeeze * 0.5), along);
            }
            // The flow: from the start to the finish, an arrow before the first thing and at the end.
            flowArrow(picture, plus(start, along, std::min(kStep, layout.length) * squeeze * 0.5 + (parent[r] >= 0 ? 2.0 : 0.0)), along);
            flowArrow(picture, plus(end, along, -6.0), along);
            for (std::size_t i = 0; i < events[r].size(); ++i) {
                const Event& e = events[r][i];
                const Point2 at = plus(start, along, layout.at[i] * squeeze);
                if (e.kind == "branch") {
                    const Point2 out = layout.side[i] > 0 ? left(along) : Point2{along.y, -along.x};
                    draw(static_cast<std::size_t>(e.child), at, out);
                } else if (e.kind == "valve") {
                    valveSymbol(picture, e.type, at, along);
                    if (e.type == "flowmeter") bubble(picture, plus(at, left(along), 2.0), left(along), "FE", number(++tag));
                } else if (e.kind == "instrument") {
                    picture.circle(at, 0.6, "PIPE", true);
                    bubble(picture, at, left(along), e.type == "thermometer" ? "TI" : "PI", number(++tag));
                } else if (e.kind == "tag" || e.kind == "controller") {
                    const PidInstrument& in = edits.instruments[static_cast<std::size_t>(e.child)];
                    const Point2 out = left(along);
                    Point2 centre;
                    if (e.kind == "tag") {
                        // On the line: its process connection, a leader to its bubble.
                        picture.circle(at, 0.6, "PIPE", true);
                        picture.line({at, plus(at, out, 5.5)}, "TEXT", 0.25, 3);
                        centre = plus(at, out, 9.5);
                    } else {
                        centre = plus(at, out, 24.0);  // off the line: a controller over it
                    }
                    isaBubble(picture, centre, in.tag, in.location);
                    centres[in.tag] = {pictures.size() - 1, centre};
                } else if (e.kind == "cvalve") {
                    const PidControlValve& v = edits.valves[static_cast<std::size_t>(e.child)];
                    centres[v.tag] = {pictures.size() - 1, v.onoff ? onoffValveSymbol(picture, at, along, v.tag, v.fail)
                                                                   : controlValveSymbol(picture, at, along, v.tag, v.fail)};
                } else if (e.kind == "compensator") {
                    compensatorSymbol(picture, at, along);
                } else {
                    // A vent up, a drain down: a stub with a plug.
                    const Point2 out = e.kind == "vent" ? left(along) : Point2{along.y, -along.x};
                    picture.line({at, plus(at, out, 6.0)}, "PIPE", 0.35);
                    picture.line({plus(plus(at, out, 6.0), along, -1.5), plus(plus(at, out, 6.0), along, 1.5)}, "PIPE", 0.5);
                    picture.text(plus(plus(at, out, 7.5), along, 0.0), e.kind == "vent" ? "V" : "D", 1.8, 0.0, 1, e.kind == "vent" ? 0 : 2, "TEXT");
                }
            }
        };
        draw(0, origin, {1.0, 0.0});
        // The line's name and medium over its start.
        std::string medium = pipingOptionName("medium", spec["medium"]);
        picture.text({origin.x - 4.0 - lead, origin.y + (lead > 0.0 ? 8.5 : 4.5)}, route.name + (medium.empty() ? std::string() : "  " + medium), 3.0, 0.0, 0, 0, "TEXT");
    }

    // The signal lines of the control loops: square, from tag to tag on the same sheet (ISA-5.1:
    // electric dashed, pneumatic with strokes across, data with small circles); off-sheet a note.
    for (const PidSignal& sg : edits.links) {
        const auto a = centres.find(sg.from), b = centres.find(sg.to);
        if (a == centres.end() || b == centres.end()) continue;
        if (a->second.first != b->second.first) {
            Picture& p = pictures[a->second.first];
            p.text(plus(a->second.second, {1.0, 0.0}, 5.0), "to " + sg.to + " (sheet " + std::to_string(b->second.first + 1) + ")", 1.8, 0.0, 0, 1, "TEXT");
            continue;
        }
        Picture& p = pictures[a->second.first];
        const Point2 from = a->second.second, to = b->second.second;
        // Out of the first's bubble sideways, across, into the second from above or below.
        const Point2 start{from.x + (to.x >= from.x ? 4.0 : -4.0), from.y};
        const Point2 corner{to.x, from.y};
        const Point2 end{to.x, to.y + (from.y > to.y ? 4.0 : -4.0)};
        std::vector<Point2> path = {start, corner, end};
        if (std::fabs(to.x - from.x) < 0.5) path = {{from.x, from.y + (to.y > from.y ? 4.0 : -4.0)}, end};
        p.line(path, "TEXT", 0.25, sg.kind == "electric" ? 2 : 1);
        for (std::size_t i = 0; i + 1 < path.size(); ++i) {
            const Point2 d{path[i + 1].x - path[i].x, path[i + 1].y - path[i].y};
            const double l = std::hypot(d.x, d.y);
            if (l < 1e-6) continue;
            const Point2 u{d.x / l, d.y / l}, n = left(u);
            for (double s = 4.0; s < l - 2.0; s += 8.0) {
                const Point2 c = plus(path[i], u, s);
                if (sg.kind == "pneumatic") {
                    for (const double k : {-0.6, 0.6}) p.line({plus(plus(c, u, k - 0.7), n, -1.2), plus(plus(c, u, k + 0.7), n, 1.2)}, "TEXT", 0.2);
                } else if (sg.kind == "data") {
                    p.circle(c, 0.6, "TEXT");
                }
            }
        }
    }
    for (const PidNote& note : edits.notes) {
        if (note.sheet < 1 || static_cast<std::size_t>(note.sheet) > pictures.size()) continue;
        std::istringstream lines(note.text);
        double y = note.y;
        for (std::string line; std::getline(lines, line); y -= 3.6) pictures[static_cast<std::size_t>(note.sheet - 1)].text({note.x, y}, line, 2.5, 0.0, 0, 0, "TEXT");
    }

    // The legend under the diagram on each sheet.
    const auto legend = [&](Picture& p) { drawLegend(p, areaLeft, 58.0); };

    drawing.sheets.clear();
    for (std::size_t i = 0; i < pictures.size(); ++i) {
        Sheet sheet = blank;
        sheet.name = pictures.size() > 1 ? "Diagram " + std::to_string(i + 1) : "Diagram";
        legend(pictures[i]);
        pictures[i].drawn.source.clear();
        pictures[i].drawn.measure();
        Annotation lines;
        lines.kind = AnnotationKind::Underlay;
        lines.view = 0;
        lines.id = drawing.nextAnnotationId++;
        lines.place = {0.0, 0.0};
        lines.radius = 1.0;
        lines.underlay = std::make_shared<const Underlay>(std::move(pictures[i].drawn));
        sheet.annotations.push_back(std::move(lines));
        drawing.sheets.push_back(std::move(sheet));
    }
    // The line list.
    Sheet lineSheet = blank;
    lineSheet.name = "Lines";
    lineSheet.titleBlock.fields["title"] = title + " - line list";
    DrawingTable table;
    table.id = 1;
    table.widths = {26.0, 40.0, 100.0, 28.0, 22.0, 20.0, 40.0, 18.0, 38.0, 38.0};
    table.cells.push_back({"Line", "Sizes", "Class", "Medium", "Pressure", "Temp.", "Insulation", "Pipe m", "From", "To"});
    // Where each line comes from and goes to: the equipment at its ends.
    const auto ends = [&](const std::string& line, bool start) {
        std::string names;
        for (const PidEquipment& e : equipment) {
            if (e.route != line || e.atStart != start || names.find(e.name) != std::string::npos) continue;
            names += (names.empty() ? "" : ", ") + e.name;
        }
        return names;
    };
    for (const LineListRow& row : lineList(routes)) {
        char metres[32];
        std::snprintf(metres, sizeof metres, "%.1f", row.pipeLength / 1000.0);
        table.cells.push_back({row.line, row.sizes, row.pipeClass, row.medium, row.pressure, row.temperature, row.insulation, metres,
                               ends(row.line, true), ends(row.line, false)});
    }
    table.at = {25.0, lineSheet.size()[1] - 20.0 - table.rowHeight * static_cast<double>(table.cells.size())};
    lineSheet.tables = {table};
    drawing.sheets.push_back(std::move(lineSheet));

    Document document(DocumentType::Drawing, title);
    document.setDrawing(std::move(drawing));
    return document;
}


namespace {

// A piece of equipment on the plant's sheet: its symbol filling a box (w x h, paper mm) round 'c',
// its name under it.
void plantName(Picture& p, const std::string& name, const Point2& at, double width) {
    // Its tag over the rest of its name.
    const auto space = name.find(' ');
    if (space == std::string::npos) {
        p.text(at, name, 2.5, 0.0, 1, 2, "TEXT");
        return;
    }
    p.text(at, name.substr(0, space), 2.5, 0.0, 1, 2, "TEXT");
    // The rest in lines no wider than its symbol (a few words at least).
    std::istringstream words(name.substr(space + 1));
    std::string line;
    double y = at.y - 3.4;
    for (std::string word; words >> word;) {
        if (!line.empty() && (line.size() + 1 + word.size()) * 1.2 > std::max(width * 0.85, 20.0)) {
            p.text({at.x, y}, line, 2.0, 0.0, 1, 2, "TEXT");
            y -= 2.8;
            line.clear();
        }
        line += (line.empty() ? "" : " ") + word;
    }
    if (!line.empty()) p.text({at.x, y}, line, 2.0, 0.0, 1, 2, "TEXT");
}

void plantEquipmentSymbol(Picture& p, const PidEquipment& e, const Point2& c, double w, double h) {
    if (e.kind == "pump" || e.kind == "compressor" || e.kind == "exchanger") {
        const double r = std::clamp(std::min(w, h) / 2.0, 3.5, 9.0);
        p.circle(c, r, "PIPE", false, 0.5);
        if (e.kind == "pump") {
            p.line({{c.x - r * 0.6, c.y + r * 0.8}, {c.x + r * 0.6, c.y + r * 0.8}}, "PIPE", 0.35);
            p.line({{c.x - r * 0.8, c.y - r * 0.6}, {c.x - r, c.y - r - 1.5}, {c.x + r, c.y - r - 1.5}, {c.x + r * 0.8, c.y - r * 0.6}}, "PIPE", 0.35);
        } else if (e.kind == "exchanger") {
            std::vector<Point2> zig;
            for (int i = 0; i <= 6; ++i) zig.push_back({c.x - r + i * r / 3.0, c.y + (i % 2 ? 0.4 * r : -0.4 * r)});
            p.line(zig, "PIPE", 0.35);
        } else {
            p.line({{c.x - r * 0.8, c.y + r * 0.55}, {c.x + r * 0.8, c.y + r * 0.3}}, "PIPE", 0.35);
            p.line({{c.x - r * 0.8, c.y - r * 0.55}, {c.x + r * 0.8, c.y - r * 0.3}}, "PIPE", 0.35);
        }
        plantName(p, e.name, {c.x, c.y - r - 3.0}, 2.0 * r + 8.0);
        return;
    }
    const double hw = std::max(w, 8.0) / 2.0, hh = std::max(h, 8.0) / 2.0;
    if (e.kind == "vessel" || e.kind == "mixer") {
        // Upright, with dished ends.
        const double dish = std::min(hw * 0.5, hh * 0.3);
        std::vector<Point2> outline;
        for (int i = 0; i <= 12; ++i) {
            const double a = kPi * i / 12.0;
            outline.push_back({c.x + hw * std::cos(a), c.y + hh - dish + dish * std::sin(a)});
        }
        for (int i = 0; i <= 12; ++i) {
            const double a = kPi + kPi * i / 12.0;
            outline.push_back({c.x + hw * std::cos(a), c.y - hh + dish + dish * std::sin(a)});
        }
        p.line(outline, "PIPE", 0.5, 1, true);
        if (e.kind == "mixer") {
            const double r = std::clamp(hw * 0.25, 1.8, 3.0);
            p.circle({c.x, c.y + hh + r + 2.0}, r, "PIPE", false, 0.35);
            p.text({c.x, c.y + hh + r + 2.0}, "M", r, 0.0, 1, 1, "TEXT");
            p.line({{c.x, c.y + hh + 2.0}, {c.x, c.y - hh + dish + 1.5}}, "PIPE", 0.25);
            p.line({{c.x - hw * 0.45, c.y - hh + dish + 1.5}, {c.x + hw * 0.45, c.y - hh + dish + 1.5}}, "PIPE", 0.5);
        }
    } else {
        p.line({{c.x - hw, c.y - hh}, {c.x + hw, c.y - hh}, {c.x + hw, c.y + hh}, {c.x - hw, c.y + hh}}, "PIPE", 0.5, 1, true);
        if (e.kind == "filter") p.line({{c.x - hw, c.y - hh}, {c.x + hw, c.y + hh}}, "PIPE", 0.25, 2);
    }
    plantName(p, e.name, {c.x, c.y - hh - 2.5}, 2.0 * hw);
}

}  // namespace

Document plantPid(const std::vector<PipeRoute>& allRoutes, const std::string& title, const std::vector<PidEquipment>& equipment,
                  const PidEdits& edits) {
    std::vector<PipeRoute> routes;
    for (const PipeRoute& r : allRoutes) {
        if (!isTrayRoute(r) && !isDuctRoute(r)) routes.push_back(r);
    }
    // Seen from the front, as a flowsheet is: along X, up the paper with the height (Y). Not to scale: the
    // heights are stretched up to twice as much as the lengths, for the levels to read apart.
    const auto view = [](const Vec3& p) { return Point2{p[0], p[1]}; };
    // Each piece of equipment once, its box from above.
    struct Unit {
        PidEquipment e;
        Point2 low, high;
    };
    std::vector<Unit> units;
    for (const PidEquipment& e : equipment) {
        if (std::any_of(units.begin(), units.end(), [&](const Unit& u) { return u.e.name == e.name; })) continue;
        if (e.high[0] < e.low[0]) continue;
        const Point2 a = view(e.low), b = view(e.high);
        units.push_back({e, {std::min(a.x, b.x), std::min(a.y, b.y)}, {std::max(a.x, b.x), std::max(a.y, b.y)}});
    }
    double minX = 1e300, minY = 1e300, maxX = -1e300, maxY = -1e300;
    const auto grow = [&](const Point2& q) {
        minX = std::min(minX, q.x), minY = std::min(minY, q.y), maxX = std::max(maxX, q.x), maxY = std::max(maxY, q.y);
    };
    for (const PipeRoute& route : routes) {
        for (const PipeRun& run : route.runs) {
            for (const auto& q : run.points) grow(view(q));
        }
    }
    for (const Unit& u : units) {
        grow(u.low);
        grow(u.high);
    }
    Drawing drawing;
    Sheet sheet = drawing.sheets.front();
    sheet.landscape = true;
    sheet.titleBlock.fields["title"] = title;
    sheet.titleBlock.fields["number"] = "P&ID";
    sheet.name = "Plant";
    // The smallest sheet on which a metre along is 10 mm at least (A0 at most).
    double scaleX = 0.0, scaleY = 0.0;
    const double spanX = std::max(1.0, maxX - minX), spanY = std::max(1.0, maxY - minY);
    for (const SheetFormat format : {SheetFormat::A3, SheetFormat::A2, SheetFormat::A1, SheetFormat::A0}) {
        sheet.format = format;
        const double width = sheet.size()[0] - 140.0, height = sheet.size()[1] - 18.0 - 66.0 - 40.0;
        scaleX = width / spanX;
        scaleY = std::min(height / spanY, 2.0 * scaleX);
        scaleX = std::min(scaleX, height / spanY * 4.0);
        if (scaleX >= 0.010) break;
    }
    const double areaLeft = 30.0, areaBottom = 66.0 + 20.0;
    // Room at the sides for the connectors' names.
    const double width = sheet.size()[0] - 140.0, height = sheet.size()[1] - 18.0 - 66.0 - 40.0;
    const Point2 offset{areaLeft + 45.0 + (width - spanX * scaleX) / 2.0 - minX * scaleX,
                        areaBottom + (height - spanY * scaleY) / 2.0 - minY * scaleY};
    const auto paper = [&](const Vec3& p) {
        const Point2 v = view(p);
        return Point2{offset.x + v.x * scaleX, offset.y + v.y * scaleY};
    };
    Picture picture;
    // The equipment's symbols' boxes on the paper: lines stop at their edges.
    struct Placed {
        const Unit* unit;
        Point2 centre;
        double w, h;
    };
    std::vector<Placed> placed;
    for (const Unit& u : units) {
        const Point2 a{offset.x + u.low.x * scaleX, offset.y + u.low.y * scaleY}, b{offset.x + u.high.x * scaleX, offset.y + u.high.y * scaleY};
        placed.push_back({&u, {(a.x + b.x) / 2.0, (a.y + b.y) / 2.0}, std::max(b.x - a.x, 6.0), std::max(b.y - a.y, 6.0)});
    }
    const auto symbolBox = [&](const Placed& pl) {
        if (pl.unit->e.kind == "pump" || pl.unit->e.kind == "compressor" || pl.unit->e.kind == "exchanger") {
            const double r = std::clamp(std::min(pl.w, pl.h) / 2.0, 3.5, 9.0);
            return std::pair<double, double>{r, r};
        }
        return std::pair<double, double>{std::max(pl.w, 8.0) / 2.0, std::max(pl.h, 8.0) / 2.0};
    };
    // An end inside a symbol: brought back to its edge along the line.
    const auto clip = [&](Point2 end, const Point2& toward) {
        for (const Placed& pl : placed) {
            const auto [hx, hy] = symbolBox(pl);
            if (std::fabs(end.x - pl.centre.x) > hx || std::fabs(end.y - pl.centre.y) > hy) continue;
            const Point2 d{toward.x - end.x, toward.y - end.y};
            const double l = std::hypot(d.x, d.y);
            if (l < 1e-9) return end;
            for (double t = 0.0; t <= l; t += 0.25) {
                const Point2 q = plus(end, {d.x / l, d.y / l}, t);
                if (std::fabs(q.x - pl.centre.x) > hx || std::fabs(q.y - pl.centre.y) > hy) return q;
            }
        }
        return end;
    };
    std::vector<Point2> symbols;  // where symbols sit, to keep the next ones clear of them
    const auto clearSpot = [&](Point2 at, const Point2& along) {
        for (int tries = 0; tries < 8; ++tries) {
            bool near = false;
            for (const Point2& s : symbols) near = near || std::hypot(s.x - at.x, s.y - at.y) < 7.0;
            if (!near) break;
            at = plus(at, along, 8.0);
        }
        symbols.push_back(at);
        return at;
    };
    std::map<std::string, Point2> centres;  // a tag: where its signal meets it
    int tag = 100;
    // The labels written so far: one that would run over another is left out.
    std::vector<std::array<double, 4>> labels;
    const auto freeFor = [&](const Point2& at, double length, double size, bool vertical, int align) {
        double x0 = at.x, x1 = at.x + length, y0 = at.y - size * 0.3, y1 = at.y + size * 1.2;
        if (align == 2) x0 = at.x - length, x1 = at.x;
        if (vertical) {
            const double a0 = at.y + (x0 - at.x), a1 = at.y + (x1 - at.x);
            x0 = at.x - size * 1.2, x1 = at.x + size * 0.3, y0 = a0, y1 = a1;
        }
        for (const auto& r : labels) {
            if (x0 < r[2] && r[0] < x1 && y0 < r[3] && r[1] < y1) return false;
        }
        // Nor over a symbol or a piece of equipment.
        for (const Point2& q : symbols) {
            if (q.x + 2.5 > x0 && q.x - 2.5 < x1 && q.y + 2.5 > y0 && q.y - 2.5 < y1) return false;
        }
        for (const Placed& pl : placed) {
            const auto [hx, hy] = symbolBox(pl);
            if (pl.centre.x + hx > x0 && pl.centre.x - hx < x1 && pl.centre.y + hy > y0 && pl.centre.y - hy < y1) return false;
        }
        labels.push_back({x0, y0, x1, y1});
        return true;
    };
    const auto textLength = [](const std::string& text, double size) { return static_cast<double>(text.size()) * size * 0.62; };
    for (const PipeRoute& route : routes) {
        std::map<std::string, std::string> spec;
        for (const PipingField& field : routeFields(route.spec)) spec[field.id] = field.value;
        const auto service = route.spec.find("service");
        const std::string serviceName = service != route.spec.end() ? service->second : std::string();
        for (std::size_t r = 0; r < route.runs.size(); ++r) {
            const PipeRun& run = route.runs[r];
            const std::vector<Vec3> corners = cornersOf(run);
            if (corners.size() < 2) continue;
            std::vector<Point2> line;
            for (const Vec3& c : corners) line.push_back(paper(c));
            // Its ends at equipment stop at the symbol; open ends keep their place.
            const bool startsOnRun = [&] {
                for (std::size_t o = 0; o < route.runs.size(); ++o) {
                    double at = 0.0;
                    if (o != r && stationOf(cornersOf(route.runs[o]), corners.front(), at)) return true;
                }
                return false;
            }();
            const auto atEquipment = [&](bool start) {
                for (const PidEquipment& e : equipment) {
                    if (e.route == route.name && e.run == static_cast<int>(r) && e.atStart == start) return true;
                }
                return false;
            };
            const bool startHeld = atEquipment(true), endHeld = atEquipment(false);
            // The first and last points apart from their neighbours on the paper.
            const auto neighbour = [&](bool start) {
                if (start) {
                    for (std::size_t i = 1; i < line.size(); ++i) {
                        if (std::hypot(line[i].x - line[0].x, line[i].y - line[0].y) > 0.1) return line[i];
                    }
                    return line[0];
                }
                for (std::size_t i = line.size() - 1; i-- > 0;) {
                    if (std::hypot(line[i].x - line.back().x, line[i].y - line.back().y) > 0.1) return line[i];
                }
                return line.back();
            };
            if (startHeld) line.front() = clip(line.front(), neighbour(true));
            if (endHeld) line.back() = clip(line.back(), neighbour(false));
            picture.line(line, "PIPE", r == 0 ? 0.7 : 0.5);
            // Its open ends: a connector with the line's service (or its name), a flange, a cap.
            for (const bool start : {true, false}) {
                if ((start && (startHeld || startsOnRun)) || (!start && endHeld)) continue;
                const Point2 at = start ? line.front() : line.back(), from = neighbour(start);
                Point2 out{at.x - from.x, at.y - from.y};
                const double l = std::hypot(out.x, out.y);
                if (l < 1e-9) continue;
                out = {out.x / l, out.y / l};
                const std::string kind = start ? run.start : run.finish;
                if (kind == "cap") {
                    endSymbol(picture, "cap", at, out);
                    continue;
                }
                const bool labelled = kind == "open" || kind.empty() || kind == "flange" || kind == "nozzle";
                if (kind == "flange" || kind == "nozzle") endSymbol(picture, "flange", at, out);
                if (labelled) {
                    const Point2 from2 = plus(at, out, kind == "flange" || kind == "nozzle" ? 1.0 : 0.0);
                    endSymbol(picture, "open", from2, out);
                    // Where it comes from or goes, by its service; the line's name where that has no room.
                    const Point2 tip = plus(from2, out, 12.0);
                    const bool across = std::fabs(out.x) >= std::fabs(out.y);
                    const int align = (across ? out.x : out.y) > 0 ? 0 : 2;
                    for (const std::string& text : {(start ? "from " : "to ") + (serviceName.empty() ? route.name : serviceName), route.name}) {
                        if (freeFor(tip, textLength(text, 2.2), 2.2, !across, align)) {
                            picture.text(tip, text, 2.2, across ? 0.0 : 90.0, align, 1, "TEXT");
                            break;
                        }
                    }
                }
            }
            // The longest stretch on the paper: the line's label over it, the flow's arrow on it.
            std::size_t longest = 0;
            double most = -1.0;
            for (std::size_t i = 0; i + 1 < line.size(); ++i) {
                const double l = std::hypot(line[i + 1].x - line[i].x, line[i + 1].y - line[i].y);
                if (l > most) most = l, longest = i;
            }
            if (most > 4.0) {
                const Point2 a = line[longest], b = line[longest + 1];
                const Point2 along{(b.x - a.x) / most, (b.y - a.y) / most};
                flowArrow(picture, plus(a, along, most * 0.5), along);
                if (most > 25.0) {
                    const std::string size = run.size.empty() ? spec["size"] : run.size;
                    std::string label = size + "-" + route.name + "-" + (spec["system"] == "butt-weld" || spec["system"].empty()
                                                                             ? spec["flangeRating"]
                                                                             : pipingOptionName("system", spec["system"]));
                    if (!spec["insulation"].empty() && spec["insulation"] != "none") label += "-I";
                    if (r == 0 && !serviceName.empty()) label += "  " + serviceName;
                    const bool horizontal = std::fabs(along.x) >= std::fabs(along.y);
                    // Written left to right, or upwards.
                    const Point2 first = (horizontal ? along.x : along.y) >= 0.0 ? a : b;
                    const Point2 up{std::fabs(along.x), std::fabs(along.y)};
                    const Point2 at = plus(plus(first, up, most * 0.2), horizontal ? Point2{0.0, 1.0} : Point2{-1.0, 0.0}, 1.6);
                    if (textLength(label, 1.8) < most * 0.75 && freeFor(at, textLength(label, 1.8), 1.8, !horizontal, 0)) {
                        picture.text(at, label, 1.8, horizontal ? 0.0 : 90.0, 0, 0, "TEXT");
                    }
                }
            }
            // What lies along it, where it lies seen from above (on a riser, where the riser stands).
            double runLength = 0.0;
            for (std::size_t i = 0; i + 1 < corners.size(); ++i) runLength += norm(sub(corners[i + 1], corners[i]));
            const auto placeAt = [&](double station, Point2& at, Point2& along) {
                double walked = 0.0;
                std::size_t seg = 0;
                double t = 0.0;
                for (std::size_t i = 0; i + 1 < corners.size(); ++i) {
                    const double l = norm(sub(corners[i + 1], corners[i]));
                    if (station <= walked + l || i + 2 == corners.size()) {
                        seg = i;
                        t = l > 1e-9 ? std::clamp((station - walked) / l, 0.0, 1.0) : 0.0;
                        break;
                    }
                    walked += l;
                }
                const Point2 a = paper(corners[seg]), b = paper(corners[seg + 1]);
                at = {a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t};
                // Its direction: its own stretch's, else the nearest stretch's that shows from above.
                for (std::size_t k = 0; k < corners.size(); ++k) {
                    for (const std::size_t i : {seg + k, seg >= k ? seg - k : corners.size()}) {
                        if (i + 1 >= corners.size()) continue;
                        const Point2 p0 = paper(corners[i]), p1 = paper(corners[i + 1]);
                        const double l = std::hypot(p1.x - p0.x, p1.y - p0.y);
                        if (l > 0.5) {
                            along = {(p1.x - p0.x) / l, (p1.y - p0.y) / l};
                            return;
                        }
                    }
                }
                along = {1.0, 0.0};
            };
            for (std::size_t k = 0; k < run.points.size(); ++k) {
                double station = 0.0;
                if (!stationOf(corners, run.points[k], station)) continue;
                Point2 at, along;
                if (!run.valveAt(k).empty()) {
                    placeAt(station, at, along);
                    at = clearSpot(at, along);
                    valveSymbol(picture, run.valveAt(k), at, along);
                    if (run.valveAt(k) == "flowmeter") bubble(picture, plus(at, left(along), 2.0), left(along), "FE", number(++tag));
                }
                if (!run.instrumentAt(k).empty()) {
                    placeAt(station, at, along);
                    at = clearSpot(at, along);
                    picture.circle(at, 0.6, "PIPE", true);
                    bubble(picture, at, left(along), run.instrumentAt(k) == "thermometer" ? "TI" : "PI", number(++tag));
                }
                if (run.fixingAt(k) == "compensator") {
                    placeAt(station, at, along);
                    compensatorSymbol(picture, clearSpot(at, along), along);
                }
            }
            for (const PidInstrument& in : edits.instruments) {
                if (in.route != route.name || in.run != static_cast<int>(r) || !in.equipment.empty()) continue;
                Point2 at, along;
                placeAt(std::clamp(in.at, 0.0, 1.0) * runLength, at, along);
                const Point2 out = left(along);
                Point2 centre;
                if (in.online) {
                    at = clearSpot(at, along);
                    picture.circle(at, 0.6, "PIPE", true);
                    picture.line({at, plus(at, out, 5.5)}, "TEXT", 0.25, 3);
                    centre = plus(at, out, 9.5);
                } else {
                    // Off the line: its bubble over it, a dashed signal to where it measures.
                    centre = plus(at, out, 14.0);
                    picture.line({at, plus(centre, out, -4.0)}, "TEXT", 0.25, 2);
                }
                isaBubble(picture, centre, in.tag, in.location);
                centres[in.tag] = centre;
            }
            for (const PidControlValve& v : edits.valves) {
                if (v.route != route.name || v.run != static_cast<int>(r)) continue;
                Point2 at, along;
                placeAt(std::clamp(v.at, 0.0, 1.0) * runLength, at, along);
                at = clearSpot(at, along);
                centres[v.tag] = v.onoff ? onoffValveSymbol(picture, at, along, v.tag, v.fail) : controlValveSymbol(picture, at, along, v.tag, v.fail);
            }
            // A smaller branch: its reducer after the tee.
            if (startsOnRun && !run.size.empty() && run.size != spec["size"]) {
                const Point2 a = line.front(), b = neighbour(true);
                const double l = std::hypot(b.x - a.x, b.y - a.y);
                if (l > 8.0) reducerSymbol(picture, plus(a, {(b.x - a.x) / l, (b.y - a.y) / l}, 4.0), {(b.x - a.x) / l, (b.y - a.y) / l});
            }
        }
    }
    // The equipment over the lines, its instruments round it.
    std::map<std::string, int> around;
    for (const Placed& pl : placed) {
        const auto [hx, hy] = symbolBox(pl);
        plantEquipmentSymbol(picture, pl.unit->e, pl.centre, 2.0 * hx, 2.0 * hy);
        (void)hy;
    }
    for (const PidInstrument& in : edits.instruments) {
        if (in.equipment.empty()) continue;
        const auto pl = std::find_if(placed.begin(), placed.end(), [&](const Placed& q) { return q.unit->e.name == in.equipment; });
        if (pl == placed.end()) continue;
        const auto [hx, hy] = symbolBox(*pl);
        const int k = around[in.equipment]++;
        // Down its left side: a dashed leader to its shell (a pump's from its top).
        const double top = pl->unit->e.kind == "pump" ? hy + 8.0 : hy * 0.6;
        const Point2 on{pl->centre.x - hx, pl->centre.y + top - k * 11.0};
        const Point2 centre{on.x - 9.0, on.y};
        picture.line({on, {centre.x + 4.0, centre.y}}, "TEXT", 0.25, 2);
        isaBubble(picture, centre, in.tag, in.location);
        centres[in.tag] = centre;
    }
    // The signal lines (ISA-5.1): electric dashed, pneumatic with strokes, data with small circles.
    for (const PidSignal& sg : edits.links) {
        const auto a = centres.find(sg.from), b = centres.find(sg.to);
        if (a == centres.end() || b == centres.end()) continue;
        const Point2 from = a->second, to = b->second;
        std::vector<Point2> path = {{from.x + (to.x >= from.x ? 4.0 : -4.0), from.y}, {to.x, from.y}, {to.x, to.y + (from.y > to.y ? 4.0 : -4.0)}};
        if (std::fabs(to.x - from.x) < 0.5) path = {{from.x, from.y + (to.y > from.y ? 4.0 : -4.0)}, path.back()};
        picture.line(path, "TEXT", 0.25, sg.kind == "electric" ? 2 : 1);
        for (std::size_t i = 0; i + 1 < path.size(); ++i) {
            const Point2 d{path[i + 1].x - path[i].x, path[i + 1].y - path[i].y};
            const double l = std::hypot(d.x, d.y);
            if (l < 1e-6) continue;
            const Point2 u{d.x / l, d.y / l}, n = left(u);
            for (double s = 4.0; s < l - 2.0; s += 8.0) {
                const Point2 c = plus(path[i], u, s);
                if (sg.kind == "pneumatic") {
                    for (const double k : {-0.6, 0.6}) picture.line({plus(plus(c, u, k - 0.7), n, -1.2), plus(plus(c, u, k + 0.7), n, 1.2)}, "TEXT", 0.2);
                } else if (sg.kind == "data") {
                    picture.circle(c, 0.6, "TEXT");
                }
            }
        }
    }
    for (const PidNote& note : edits.notes) {
        if (note.sheet != 1) continue;
        std::istringstream lines(note.text);
        double y = note.y;
        for (std::string text; std::getline(lines, text); y -= 3.6) picture.text({note.x, y}, text, 2.5, 0.0, 0, 0, "TEXT");
    }
    drawLegend(picture, areaLeft, 58.0);
    picture.drawn.source.clear();
    picture.drawn.measure();
    Annotation drawn;
    drawn.kind = AnnotationKind::Underlay;
    drawn.view = 0;
    drawn.id = drawing.nextAnnotationId++;
    drawn.place = {0.0, 0.0};
    drawn.radius = 1.0;
    drawn.underlay = std::make_shared<const Underlay>(std::move(picture.drawn));
    sheet.annotations.push_back(std::move(drawn));
    drawing.sheets = {sheet};
    // The line list, as the lines' diagram has it.
    const Document lines = routesPid(routes, title, equipment, PidEdits{});
    if (!lines.drawing().sheets.empty()) drawing.sheets.push_back(lines.drawing().sheets.back());
    Document document(DocumentType::Drawing, title);
    document.setDrawing(std::move(drawing));
    return document;
}

}  // namespace ctrl3d::core::piping
