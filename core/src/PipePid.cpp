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
#include <set>
#include <map>
#include <queue>
#include <memory>
#include <string>
#include <tuple>

#include "ctrl3d/core/Motion.h"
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
Point2 controlValveSymbol(Picture& p, const Point2& at, const Point2& along, const std::string& tag, const std::string& fail, bool tagLeft = false) {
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
    p.text(plus(plus(base, along, tagLeft ? -4.0 : 4.0), across, 1.6), tag, 2.0, 0.0, tagLeft ? 2 : 0, 1, "TEXT");
    if (!fail.empty()) p.text(plus(plus(at, along, 3.6), across, -2.6), fail, 1.8, 0.0, 0, 1, "TEXT");
    return plus(base, across, 2.6);
}

// An on/off (block) valve: a ball valve's body, its stem up to a piston actuator (a box); its tag and
// the way it fails beside it. Returns the actuator's top.
Point2 onoffValveSymbol(Picture& p, const Point2& at, const Point2& along, const std::string& tag, const std::string& fail, bool tagLeft = false) {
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
    if (!tag.empty()) p.text(plus(plus(base, along, tagLeft ? -3.6 : 3.6), across, 1.7), tag, 2.0, 0.0, tagLeft ? 2 : 0, 1, "TEXT");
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
    for (const auto& [key, value] : edits.titleBlock) out << "field|" << key << "|" << value << "\n";
    for (const PidEquipmentStyle& e : edits.styles) {
        out << "style|" << e.name << "|" << e.top << "|" << e.bottom << "|" << e.insulated << "|" << e.sprayball << "|" << e.manhole << "|" << e.jacket
            << "|" << e.agitators << "|" << e.light << "|" << e.loadCells << "\n";
    }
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
        } else if (f[0] == "field" && f.size() >= 3) {
            edits.titleBlock[f[1]] = f[2];
        } else if (f[0] == "style" && f.size() >= 11) {
            PidEquipmentStyle e;
            e.name = f[1];
            e.top = f[2];
            e.bottom = f[3];
            e.insulated = f[4] == "1";
            e.sprayball = f[5] == "1";
            e.manhole = f[6] == "1";
            e.jacket = f[7] == "1";
            e.agitators = std::atoi(f[8].c_str());
            e.light = f[9] == "1";
            e.loadCells = f[10] == "1";
            edits.styles.push_back(e);
        }
    }
    return edits;
}

PidEquipmentStyle pidStyleOf(const PidEdits& edits, const std::string& name, const std::string& kind) {
    for (const PidEquipmentStyle& e : edits.styles) {
        if (e.name == name) return e;
    }
    PidEquipmentStyle e;
    e.name = name;
    if (kind == "mixer") e.jacket = true, e.agitators = 1;
    return e;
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
    for (Sheet& sheet : drawing.sheets) {
        for (const auto& [key, value] : edits.titleBlock) sheet.titleBlock.fields[key] = value;
    }

    Document document(DocumentType::Drawing, title);
    document.setDrawing(std::move(drawing));
    return document;
}


namespace {

// ---- The whole plant as a flowsheet: the equipment laid out by the way the product flows, the lines
// found between it on a grid, as a designer draws them. ----

// "MIX 1 mixing vessel" -> "MIX 1", "mixing vessel"; "T-101 Tank Glycerol 30 m3" -> "T-101", "Tank Glycerol 30 m3".
std::pair<std::string, std::string> splitTag(const std::string& name) {
    std::istringstream in(name);
    std::string tag, rest, word;
    bool tagging = true;
    while (in >> word) {
        const bool upper = std::all_of(word.begin(), word.end(), [](unsigned char c) {
            return std::isupper(c) || std::isdigit(c) || c == '-' || c == '_' || c == '/' || c == '.';
        });
        const bool digits = std::any_of(word.begin(), word.end(), [](unsigned char c) { return std::isdigit(c); });
        if (tagging && upper && (tag.empty() || digits)) {
            tag += (tag.empty() ? "" : " ") + word;
            continue;
        }
        tagging = false;
        rest += (rest.empty() ? "" : " ") + word;
    }
    if (tag.empty()) return {name, std::string()};
    return {tag, rest};
}

double textWidth(const std::string& text, double height) { return static_cast<double>(text.size()) * height * 0.62; }

std::vector<std::string> wrapWords(const std::string& text, double width, double height) {
    std::vector<std::string> lines;
    std::istringstream words(text);
    std::string line;
    for (std::string word; words >> word;) {
        if (!line.empty() && textWidth(line + " " + word, height) > width) {
            lines.push_back(line);
            line.clear();
        }
        line += (line.empty() ? "" : " ") + word;
    }
    if (!line.empty()) lines.push_back(line);
    return lines;
}

bool roundKind(const std::string& kind) { return kind == "pump" || kind == "compressor" || kind == "exchanger"; }
bool vesselKind(const std::string& kind) { return kind == "vessel" || kind == "mixer"; }

struct PlantUnit {
    PidEquipment e;
    std::string tag, rest;
    bool boxed = false;
    double w = 0.0, h = 0.0, dishTop = 0.0, dishBottom = 0.0;
    PidEquipmentStyle style;
    std::vector<double> motors;  // along its top (0 left .. 1 right)
    Point2 c{};
    int rank = 0, host = -1, column = -1;
    std::vector<int> feeds;  // a pump fed from outside alone: the units it fills, it stands under them
    double marginLeft = 12.0, marginRight = 12.0, marginTop = 26.0;
    double top() const { return c.y + h / 2.0; }
    double bottom() const { return c.y - h / 2.0; }
    double leftX() const { return c.x - w / 2.0; }
    double rightX() const { return c.x + w / 2.0; }
};

// Where an edge meets a piece of equipment: its side (0 top, 1 right, 2 bottom, 3 left), how far along it.
struct PlantPort {
    int unit = -1, side = 0, route = -1;
    double along = 0.5;
    Point2 at{}, out{};
};

// The end of a line that leaves the sheet: an arrow-shaped flag with what it carries in it.
struct PlantFlag {
    std::string text;
    bool inbound = true;  // the product comes in through it
    Point2 end{}, dir{};  // where the line meets it, the way the flag runs from there
    double length = 0.0;
    int key = -1;
    bool tanker = false;  // a road tanker, its hose to the line
    // Its box: along from the end, below and above the line.
    double below() const { return tanker ? 14.0 : 3.0; }
    double above() const { return tanker ? 18.0 : 3.0; }
};

// A road tanker at a line's end: a hose, its tank, its cab.
void plantTanker(Picture& p, const PlantFlag& f) {
    const Point2 d = f.dir;
    const auto at = [&](double x, double y) { return Point2{f.end.x + d.x * x, f.end.y + d.y * x + y}; };
    // The hose: a wave.
    std::vector<Point2> hose;
    for (int k = 0; k <= 24; ++k) hose.push_back(at(10.0 * k / 24.0, 0.9 * std::sin(k * kPi / 3.0)));
    p.line(hose, "PIPE", 0.3);
    const double x0 = 10.0;
    // The chassis and its wheels.
    p.line({at(x0, -3.0), at(x0 + 62.0, -3.0), at(x0 + 62.0, -5.0), at(x0, -5.0)}, "PIPE", 0.35, 1, true);
    for (const double x : {x0 + 9.0, x0 + 20.0, x0 + 53.0}) {
        p.circle(at(x, -9.0), 4.0, "PIPE", false, 0.4);
        p.circle(at(x, -9.0), 1.6, "PIPE", false, 0.3);
    }
    // The tank: a long drum, rounded at its ends.
    std::vector<Point2> drum;
    const double r = 8.0, a0 = x0 + 1.0 + r, a1 = x0 + 40.0 - r, yc = 5.5;
    for (int k = 0; k <= 12; ++k) {
        const double t = kPi / 2.0 + kPi * k / 12.0;
        drum.push_back(at(a0 + r * std::cos(t) * 0.6, yc + r * std::sin(t)));
    }
    for (int k = 0; k <= 12; ++k) {
        const double t = -kPi / 2.0 + kPi * k / 12.0;
        drum.push_back(at(a1 + r * std::cos(t) * 0.6, yc + r * std::sin(t)));
    }
    p.line(drum, "PIPE", 0.4, 1, true);
    p.line({at(x0 + 18.0, yc + r), at(x0 + 18.0, yc + r + 1.5), at(x0 + 24.0, yc + r + 1.5), at(x0 + 24.0, yc + r)}, "PIPE", 0.3);
    // Its outlet to the hose.
    p.line({at(0.0, 0.0), at(x0 + 1.0, 0.0)}, "PIPE", 0.35);
    // The cab, its window.
    p.line({at(x0 + 44.0, -3.0), at(x0 + 44.0, 15.0), at(x0 + 56.0, 15.0), at(x0 + 62.0, 6.0), at(x0 + 62.0, -3.0)}, "PIPE", 0.4);
    p.line({at(x0 + 47.0, 6.5), at(x0 + 47.0, 13.0), at(x0 + 55.0, 13.0), at(x0 + 59.0, 6.5)}, "PIPE", 0.3, 1, true);
    p.text(at(x0 + 31.0, -16.5), f.text, 2.0, 0.0, 1, 1, "TEXT");
}

struct PlantEdge {
    int route = 0, run = 0;
    PlantPort a, b;   // a unit's, or unit -1
    int flagA = -1, flagB = -1;
    bool header = false;  // its start is a header's (run 0's) start
    std::vector<Point2> path;
    double length = 0.0, tailFrom = 0.0;
    std::vector<Point2> crossings;
};

void plantFlag(Picture& p, const PlantFlag& f) {
    const Point2 d = f.dir, across = left(d);
    const double hh = 2.6, nose = 2.6;
    const Point2 a = f.end, b = plus(f.end, d, f.length);
    std::vector<Point2> outline;
    if (f.inbound) {
        // Its point at the line, the way the product goes.
        outline = {a, plus(plus(a, d, nose), across, hh), plus(b, across, hh), plus(b, across, -hh), plus(plus(a, d, nose), across, -hh)};
    } else {
        outline = {plus(a, across, hh), plus(plus(b, d, -nose), across, hh), b, plus(plus(b, d, -nose), across, -hh), plus(a, across, -hh)};
    }
    p.line(outline, "PIPE", 0.3, 1, true);
    const Point2 mid = plus(a, d, f.length / 2.0 + (f.inbound ? nose / 2.0 : -nose / 2.0));
    p.text(mid, f.text, 2.0, 0.0, 1, 1, "TEXT");
}

// A vessel's outline: straight sides, its heads dished, coned or flat; its y on a head at x.
double headY(const PlantUnit& u, double x, bool top) {
    const double t = std::clamp((x - u.c.x) / (u.w / 2.0), -1.0, 1.0);
    const std::string& kind = top ? u.style.top : u.style.bottom;
    const double depth = top ? u.dishTop : u.dishBottom;
    const double bulge = kind == "cone" ? depth * (1.0 - std::fabs(t)) : depth * std::sqrt(std::max(0.0, 1.0 - t * t));
    return top ? u.top() - depth + bulge : u.bottom() + depth - bulge;
}

// A head's depth by its kind.
double headDepth(const std::string& kind, double w, double h) {
    if (kind == "flat") return 0.0;
    if (kind == "cone") return std::min(w * 0.2, h * 0.18);
    return std::min(w * 0.22, h * 0.15);
}

// A closed outline grown outward by 'by' (a convex one: each point along its corner's mean normal).
std::vector<Point2> grownRing(const std::vector<Point2>& ring, double by) {
    std::vector<Point2> out;
    const std::size_t n = ring.size();
    double area = 0.0;
    for (std::size_t i = 0; i < n; ++i) area += ring[i].x * ring[(i + 1) % n].y - ring[(i + 1) % n].x * ring[i].y;
    const double side = area > 0.0 ? 1.0 : -1.0;  // outward: right of the way round when anticlockwise
    for (std::size_t i = 0; i < n; ++i) {
        const Point2 a = ring[(i + n - 1) % n], b = ring[i], c = ring[(i + 1) % n];
        const auto normal = [&](const Point2& p, const Point2& q) {
            const double l = std::max(1e-9, std::hypot(q.x - p.x, q.y - p.y));
            return Point2{side * (q.y - p.y) / l, -side * (q.x - p.x) / l};
        };
        const Point2 n1 = normal(a, b), n2 = normal(b, c);
        Point2 m{n1.x + n2.x, n1.y + n2.y};
        const double l = std::max(1e-9, std::hypot(m.x, m.y));
        m = {m.x / l, m.y / l};
        const double cosine = std::max(0.3, m.x * n1.x + m.y * n1.y);
        out.push_back(plus(b, m, by / cosine));
    }
    return out;
}

// Points every 'step' along a polyline.
std::vector<Point2> resampled(const std::vector<Point2>& line, double step) {
    std::vector<Point2> out;
    if (line.empty()) return out;
    out.push_back(line.front());
    double carry = 0.0;
    for (std::size_t i = 0; i + 1 < line.size(); ++i) {
        const Point2 a = line[i], b = line[i + 1];
        const double l = std::hypot(b.x - a.x, b.y - a.y);
        if (l < 1e-9) continue;
        double s = step - carry;
        for (; s <= l; s += step) out.push_back({a.x + (b.x - a.x) * s / l, a.y + (b.y - a.y) * s / l});
        carry = l - (s - step);
    }
    return out;
}

void plantUnitSymbol(Picture& p, const PlantUnit& u, const std::string& power) {
    if (roundKind(u.e.kind)) {
        const double r = u.w / 2.0;
        p.circle(u.c, r, "PIPE", false, 0.4);
        if (u.e.kind == "pump") {
            // The impeller's way: a triangle at its outlet.
            p.line({{u.c.x - r * 0.45, u.c.y + r * 0.55}, {u.c.x + r * 0.65, u.c.y}, {u.c.x - r * 0.45, u.c.y - r * 0.55}}, "PIPE", 0.0, 1, true, true);
            // Its motor.
            const Point2 m{u.c.x - r - 3.2, u.c.y + r + 2.4};
            p.circle(m, 2.2, "PIPE", false, 0.3);
            p.text(m, "M", 2.0, 0.0, 1, 1, "TEXT");
            p.line({plus(m, {0.75, -0.65}, 2.2), plus(u.c, {-0.75, 0.65}, r)}, "PIPE", 0.25);
            if (!power.empty()) p.text({m.x + 2.8, m.y + 0.8}, power, 1.6, 0.0, 0, 0, "TEXT");
        } else if (u.e.kind == "exchanger") {
            std::vector<Point2> zig;
            for (int i = 0; i <= 6; ++i) zig.push_back({u.c.x - r + i * r / 3.0, u.c.y + (i % 2 ? 0.4 * r : -0.4 * r)});
            p.line(zig, "PIPE", 0.3);
        } else {
            p.line({{u.c.x - r * 0.8, u.c.y + r * 0.55}, {u.c.x + r * 0.8, u.c.y + r * 0.3}}, "PIPE", 0.3);
            p.line({{u.c.x - r * 0.8, u.c.y - r * 0.55}, {u.c.x + r * 0.8, u.c.y - r * 0.3}}, "PIPE", 0.3);
        }
        p.text({u.c.x, u.bottom() - 2.0}, u.tag, 2.5, 0.0, 1, 2, "TEXT");
        const std::string rest = power.empty() ? u.rest : u.rest.substr(0, u.rest.find(power));
        double y = u.bottom() - 5.2;
        for (const std::string& line : wrapWords(rest, 22.0, 1.8)) {
            p.text({u.c.x, y}, line, 1.8, 0.0, 1, 2, "TEXT");
            y -= 2.6;
        }
        return;
    }
    if (vesselKind(u.e.kind)) {
        const PidEquipmentStyle& st = u.style;
        // Clockwise from the top left: the top head, down the right, the bottom head back, up the left.
        std::vector<Point2> ring;
        for (int i = 0; i <= 16; ++i) {
            const double x = u.leftX() + u.w * i / 16.0;
            ring.push_back({x, headY(u, x, true)});
        }
        for (int i = 16; i >= 0; --i) {
            const double x = u.leftX() + u.w * i / 16.0;
            ring.push_back({x, headY(u, x, false)});
        }
        p.line(ring, "PIPE", 0.5, 1, true);
        if (st.insulated) {
            // Its insulation: a cross-hatched band round it.
            const double band = 2.0;
            const std::vector<Point2> outer = grownRing(ring, band);
            p.line(outer, "PIPE", 0.3, 1, true);
            std::vector<Point2> closedInner = ring, closedOuter = outer;
            closedInner.push_back(ring.front());
            closedOuter.push_back(outer.front());
            const std::vector<Point2> in = resampled(closedInner, 2.4);
            std::vector<Point2> out;
            for (const Point2& q : in) {
                // The outer point nearest each inner one.
                Point2 best = outer.front();
                double d = 1e300;
                for (const Point2& o : resampled(closedOuter, 0.6)) {
                    const double e = std::hypot(o.x - q.x, o.y - q.y);
                    if (e < d) d = e, best = o;
                }
                out.push_back(best);
            }
            for (std::size_t i = 0; i + 1 < in.size(); ++i) {
                p.line({in[i], out[i + 1]}, "PIPE", 0.2);
                p.line({out[i], in[i + 1]}, "PIPE", 0.2);
            }
        }
        if (st.jacket) {
            // A jacket round its lower part, dashed.
            const double gap = std::min(2.2, u.w * 0.06) + (st.insulated ? 2.0 : 0.0);
            std::vector<Point2> jacket = {{u.leftX() - gap, u.c.y + u.h * 0.15}};
            for (int i = 0; i <= 16; ++i) {
                const double x = u.leftX() + u.w * i / 16.0;
                jacket.push_back({x + (i == 0 ? -gap : i == 16 ? gap : 0.0), headY(u, x, false) - gap});
            }
            jacket.push_back({u.rightX() + gap, u.c.y + u.h * 0.15});
            p.line(jacket, "PIPE", 0.3, 2);
        }
        // The agitators: a motor on top each, the middle one's shaft with a bottom blade, the others' with paddles.
        for (std::size_t k = 0; k < u.motors.size(); ++k) {
            const double x = u.leftX() + u.motors[k] * u.w;
            const Point2 m{x, u.top() + 4.6};
            p.circle(m, 2.8, "PIPE", false, 0.35);
            p.text(m, "M", 2.4, 0.0, 1, 1, "TEXT");
            const double from = headY(u, x, true);
            p.line({{x, m.y - 2.8}, {x, from}}, "PIPE", 0.3);
            const bool middle = std::fabs(u.motors[k] - 0.5) < 0.05;
            const double low = middle ? u.bottom() + u.dishBottom + 2.5 : u.bottom() + u.dishBottom + u.h * 0.12;
            // The shaft, clear of the name in the middle.
            if (middle) {
                p.line({{x, from}, {x, u.c.y + u.h * 0.18}}, "PIPE", 0.3, 3);
                p.line({{x, u.c.y - u.h * 0.2}, {x, low}}, "PIPE", 0.3, 3);
                const double blade = u.w * 0.32;
                p.line({{x - blade, low + 3.0}, {x - blade, low}, {x + blade, low}, {x + blade, low + 3.0}}, "PIPE", 0.4);
            } else {
                p.line({{x, from}, {x, low}}, "PIPE", 0.3, 3);
                for (const double y : {low, low + u.h * 0.32}) p.line({{x - 2.5, y}, {x + 2.5, y}}, "PIPE", 0.4);
            }
        }
        if (st.sprayball) {
            // A spray ball under its top, its jets down.
            const Point2 b{u.c.x, u.top() - u.dishTop - 5.0};
            p.circle(b, 1.6, "PIPE", false, 0.3);
            p.line({{b.x, b.y + 1.6}, {b.x, headY(u, b.x, true)}}, "PIPE", 0.3);
            for (int k = 0; k < 9; ++k) {
                const double a = kPi * (1.1 + 0.8 * k / 8.0);
                const Point2 d{std::cos(a), std::sin(a)};
                p.line({plus(b, d, 2.6), plus(b, d, std::min(10.0, u.w * 0.2))}, "PIPE", 0.2, 2);
            }
        }
        if (st.manhole) p.circle({u.c.x, u.bottom() + u.dishBottom + std::max(5.0, u.w * 0.1)}, std::max(2.5, u.w * 0.08), "PIPE", false, 0.3);
        if (st.light) {
            // A status light (beacon) on its top's left: three lamps on a post.
            const double x = u.leftX() + u.w * 0.12, y0 = headY(u, x, true) + (st.insulated ? 2.0 : 0.0);
            p.line({{x, y0}, {x, y0 + 2.0}}, "PIPE", 0.3);
            for (int k = 0; k < 3; ++k) {
                const double y = y0 + 2.0 + k * 2.2;
                p.line({{x - 1.4, y}, {x + 1.4, y}, {x + 1.4, y + 2.2}, {x - 1.4, y + 2.2}}, "PIPE", 0.25, 1, true, k == 1);
            }
        }
        if (st.loadCells) {
            // On legs, a load cell under each.
            for (const double side : {-1.0, 1.0}) {
                const double x = u.c.x + side * u.w * 0.38, y = headY(u, x, false);
                const double foot = u.bottom() - 4.0;
                p.line({{x, y}, {x, foot + 1.8}}, "PIPE", 0.4);
                p.line({{x - 1.6, foot}, {x + 1.6, foot}, {x, foot + 1.8}}, "PIPE", 0.3, 1, true);
                p.line({{x - 2.6, foot - 0.4}, {x + 2.6, foot - 0.4}}, "PIPE", 0.5);
            }
        }
        // Its tag in it, big, the rest of its name under the tag.
        const double big = std::clamp(u.w * 0.11, 3.0, 5.0);
        double y = u.c.y + big * 0.6;
        p.text({u.c.x, y}, u.tag, big, 0.0, 1, 1, "TEXT");
        y -= big * 1.6;
        const double small = std::clamp(big * 0.6, 2.0, 3.0);
        for (const std::string& line : wrapWords(u.rest, u.w * 0.85, small)) {
            p.text({u.c.x, y}, line, small, 0.0, 1, 1, "TEXT");
            y -= small * 1.5;
        }
        return;
    }
    p.line({{u.leftX(), u.bottom()}, {u.rightX(), u.bottom()}, {u.rightX(), u.top()}, {u.leftX(), u.top()}}, "PIPE", 0.5, 1, true);
    if (u.e.kind == "filter") p.line({{u.leftX(), u.bottom()}, {u.rightX(), u.top()}}, "PIPE", 0.25, 2);
    p.text({u.c.x, u.c.y + 1.2}, u.tag, 3.0, 0.0, 1, 1, "TEXT");
    double y = u.c.y - 2.8;
    for (const std::string& line : wrapWords(u.rest, u.w * 0.9, 2.0)) {
        p.text({u.c.x, y}, line, 2.0, 0.0, 1, 1, "TEXT");
        y -= 2.8;
    }
}

// Where on a vessel's top lines may come in: the widest stretch between its motors, the right one first.
std::pair<double, double> topBand(const PlantUnit& u) {
    if (u.motors.empty()) return {0.15, 0.85};
    std::vector<double> edges = {0.06};
    const double half = 4.2 / std::max(1.0, u.w);
    for (const double m : u.motors) edges.push_back(m - half), edges.push_back(m + half);
    edges.push_back(0.94);
    std::pair<double, double> best{0.5, 0.5};
    double width = -1.0;
    for (std::size_t i = 0; i + 1 < edges.size(); i += 2) {
        const double w = edges[i + 1] - edges[i] + (edges[i] >= 0.5 ? 0.02 : 0.0);
        if (w > width) width = w, best = {edges[i], edges[i + 1]};
    }
    return best;
}

// "5.5 kW" out of a name.
std::string powerOf(const std::string& name) {
    std::istringstream in(name);
    std::vector<std::string> words;
    for (std::string w; in >> w;) words.push_back(w);
    for (std::size_t i = 0; i < words.size(); ++i) {
        std::string w = words[i];
        std::transform(w.begin(), w.end(), w.begin(), [](unsigned char c) { return std::tolower(c); });
        if (w == "kw" && i > 0 && std::isdigit(static_cast<unsigned char>(words[i - 1][0]))) return words[i - 1] + " " + words[i];
        if (w.size() > 2 && w.compare(w.size() - 2, 2, "kw") == 0 && std::isdigit(static_cast<unsigned char>(w[0]))) return words[i];
    }
    return {};
}

// A grid the lines are found on: obstacles, which line runs where and which way.
struct PlantGrid {
    double step = 2.5, x0 = 0.0, y0 = 0.0;
    int nx = 0, ny = 0;
    std::vector<unsigned char> blocked;
    std::vector<int> along, across;  // the route (+1) running horizontally, vertically in a cell
    int index(int i, int j) const { return j * nx + i; }
    bool inside(int i, int j) const { return i >= 0 && j >= 0 && i < nx && j < ny; }
    int col(double x) const { return static_cast<int>(std::lround((x - x0) / step)); }
    int row(double y) const { return static_cast<int>(std::lround((y - y0) / step)); }
    Point2 centre(int i, int j) const { return {x0 + i * step, y0 + j * step}; }
    void block(double xa, double ya, double xb, double yb) {
        for (int j = std::max(0, row(std::min(ya, yb))); j <= std::min(ny - 1, row(std::max(ya, yb))); ++j) {
            for (int i = std::max(0, col(std::min(xa, xb))); i <= std::min(nx - 1, col(std::max(xa, xb))); ++i) blocked[index(i, j)] = 1;
        }
    }
};

const int kDi[4] = {1, 0, -1, 0}, kDj[4] = {0, 1, 0, -1};  // right, up, left, down

int dirOf(const Point2& d) {
    if (std::fabs(d.x) >= std::fabs(d.y)) return d.x >= 0.0 ? 0 : 2;
    return d.y >= 0.0 ? 1 : 3;
}

// The cheapest way on the grid from 'from' (leaving its way 'outA') to 'to' (coming in against
// 'outB'): few bends, running along its own route's other lines, never along another's.
std::vector<std::pair<int, int>> plantRoute(const PlantGrid& g, int route, std::pair<int, int> from, int startDir, std::pair<int, int> to, int endDir) {
    const int me = route + 1;
    const int states = g.nx * g.ny * 4;
    std::vector<float> cost(static_cast<std::size_t>(states), 1e30f);
    std::vector<int> previous(static_cast<std::size_t>(states), -1);
    using Item = std::pair<float, int>;
    std::priority_queue<Item, std::vector<Item>, std::greater<Item>> open;
    const auto stateOf = [&](int i, int j, int d) { return (g.index(i, j)) * 4 + d; };
    const auto guess = [&](int i, int j) { return 0.5f * static_cast<float>(std::abs(i - to.first) + std::abs(j - to.second)); };
    if (!g.inside(from.first, from.second) || !g.inside(to.first, to.second)) return {};
    const int start = stateOf(from.first, from.second, startDir);
    cost[static_cast<std::size_t>(start)] = 0.0f;
    open.push({guess(from.first, from.second), start});
    int goal = -1;
    while (!open.empty()) {
        const auto [f, s] = open.top();
        open.pop();
        const int d = s % 4, cell = s / 4, i = cell % g.nx, j = cell / g.nx;
        const float here = cost[static_cast<std::size_t>(s)];
        if (f - guess(i, j) > here + 1e-3f) continue;
        if (i == to.first && j == to.second && d == endDir) {
            goal = s;
            break;
        }
        for (int nd = 0; nd < 4; ++nd) {
            if (nd == (d + 2) % 4 || (s == start && nd != d)) continue;
            const int ni = i + kDi[nd], nj = j + kDj[nd];
            if (!g.inside(ni, nj)) continue;
            const int ncell = g.index(ni, nj);
            const bool goalCell = ni == to.first && nj == to.second;
            if (g.blocked[static_cast<std::size_t>(ncell)] && !goalCell) continue;
            float step = 1.0f;
            if (nd != d) {
                // Turning here: nobody else's line may run through this cell.
                const int a = g.along[static_cast<std::size_t>(cell)], c = g.across[static_cast<std::size_t>(cell)];
                if ((a != 0 && a != me) || (c != 0 && c != me)) continue;
                step += 6.0f;
            }
            const bool horizontal = nd % 2 == 0;
            const int same = horizontal ? g.along[static_cast<std::size_t>(ncell)] : g.across[static_cast<std::size_t>(ncell)];
            const int other = horizontal ? g.across[static_cast<std::size_t>(ncell)] : g.along[static_cast<std::size_t>(ncell)];
            if (same != 0 && same != me) continue;
            if (same == me) step = nd != d ? step - 0.5f : 0.5f;
            if (other != 0 && other != me) step += 3.0f;
            // Kept a step clear of other lines running beside it.
            for (const int side : {-1, 1}) {
                const int si = ni + (horizontal ? 0 : side), sj = nj + (horizontal ? side : 0);
                if (!g.inside(si, sj)) continue;
                const int by = horizontal ? g.along[static_cast<std::size_t>(g.index(si, sj))] : g.across[static_cast<std::size_t>(g.index(si, sj))];
                if (by != 0 && by != me) step += 1.5f;
            }
            const int ns = stateOf(ni, nj, nd);
            if (here + step < cost[static_cast<std::size_t>(ns)]) {
                cost[static_cast<std::size_t>(ns)] = here + step;
                previous[static_cast<std::size_t>(ns)] = s;
                open.push({here + step + guess(ni, nj), ns});
            }
        }
    }
    std::vector<std::pair<int, int>> cells;
    for (int s = goal; s >= 0; s = previous[static_cast<std::size_t>(s)]) {
        const int cell = s / 4;
        if (cells.empty() || cells.back() != std::pair<int, int>{cell % g.nx, cell / g.nx}) cells.push_back({cell % g.nx, cell / g.nx});
        if (s == start) break;
    }
    std::reverse(cells.begin(), cells.end());
    return cells;
}

double polylineLength(const std::vector<Point2>& path) {
    double l = 0.0;
    for (std::size_t i = 0; i + 1 < path.size(); ++i) l += std::hypot(path[i + 1].x - path[i].x, path[i + 1].y - path[i].y);
    return l;
}

// The point 's' along a path, its direction, kept off its corners where its stretch allows.
std::pair<Point2, Point2> pointOn(const std::vector<Point2>& path, double s) {
    double walked = 0.0;
    std::size_t best = 0;
    double bestAt = 0.0, bestScore = 1e300;
    for (std::size_t i = 0; i + 1 < path.size(); ++i) {
        const double l = std::hypot(path[i + 1].x - path[i].x, path[i + 1].y - path[i].y);
        if (l < 1e-6) continue;
        // On this stretch, at least 4.5 mm from its ends.
        const double lo = walked + std::min(4.5, l / 2.0), hi = walked + l - std::min(4.5, l / 2.0);
        const double at = std::clamp(s, lo, hi);
        const double score = std::fabs(at - s) + (l < 9.0 ? 20.0 : 0.0);
        if (score < bestScore) bestScore = score, best = i, bestAt = at - walked;
        walked += l;
    }
    if (path.size() < 2) return {path.empty() ? Point2{} : path[0], {1.0, 0.0}};
    const Point2 a = path[best], b = path[best + 1];
    const double l = std::max(1e-9, std::hypot(b.x - a.x, b.y - a.y));
    const Point2 d{(b.x - a.x) / l, (b.y - a.y) / l};
    return {plus(a, d, bestAt), d};
}

}  // namespace

Document plantPid(const std::vector<PipeRoute>& allRoutes, const std::string& title, const std::vector<PidEquipment>& equipment,
                  const PidEdits& edits) {
    std::vector<PipeRoute> routes;
    for (const PipeRoute& r : allRoutes) {
        if (!isTrayRoute(r) && !isDuctRoute(r)) routes.push_back(r);
    }
    // The equipment, each piece once.
    std::vector<PlantUnit> units;
    const auto unitOf = [&](const std::string& name) {
        for (std::size_t i = 0; i < units.size(); ++i) {
            if (units[i].e.name == name) return static_cast<int>(i);
        }
        return -1;
    };
    for (const PidEquipment& e : equipment) {
        if (unitOf(e.name) >= 0) continue;
        PlantUnit u;
        u.e = e;
        std::tie(u.tag, u.rest) = splitTag(e.name);
        u.boxed = e.high[0] > e.low[0] && e.high[1] > e.low[1];
        units.push_back(u);
    }
    // Sizes: the vessels by their height (the tallest 105 mm), the rest as symbols.
    double tallest = 1.0;
    for (const PlantUnit& u : units) {
        if (vesselKind(u.e.kind) && u.boxed) tallest = std::max(tallest, u.e.high[1] - u.e.low[1]);
    }
    for (PlantUnit& u : units) {
        if (roundKind(u.e.kind)) {
            u.w = u.h = 12.0;
        } else if (vesselKind(u.e.kind)) {
            const double height = u.boxed ? u.e.high[1] - u.e.low[1] : tallest;
            const double across = u.boxed ? std::max(u.e.high[0] - u.e.low[0], u.e.high[2] - u.e.low[2]) : height * 0.5;
            u.h = std::max(42.0, 105.0 * std::sqrt(height / tallest));
            u.w = std::clamp(u.h * across / height, std::max(30.0, u.h * 0.35), u.h * 1.3);
            u.style = pidStyleOf(edits, u.e.name, u.e.kind);
            u.dishTop = headDepth(u.style.top, u.w, u.h);
            u.dishBottom = headDepth(u.style.bottom, u.w, u.h);
            if (u.style.agitators > 1) u.w = std::max(u.w, u.style.agitators >= 3 ? 68.0 : 56.0), u.dishTop = headDepth(u.style.top, u.w, u.h), u.dishBottom = headDepth(u.style.bottom, u.w, u.h);
            if (u.style.agitators == 1) u.motors = {0.5};
            if (u.style.agitators == 2) u.motors = {0.25, 0.5};
            if (u.style.agitators >= 3) u.motors = {0.15, 0.5, 0.85};
        } else {
            u.w = 34.0;
            u.h = 22.0;
        }
    }
    // The lines between them: each run from where it starts to where it ends; a header's branches
    // from the header's start.
    std::vector<PlantEdge> edges;
    std::vector<PlantFlag> flags;
    std::map<std::pair<int, int>, int> sharedFlags;  // a route's header start: its flag
    const auto equipmentAt = [&](const std::string& route, int run, bool start) {
        for (const PidEquipment& e : equipment) {
            if (e.route == route && e.run == run && e.atStart == start) return unitOf(e.name);
        }
        return -1;
    };
    // A port on a unit, from where the line meets it in 3D.
    const auto portAt = [&](int unit, const Vec3& p) {
        PlantPort port;
        port.unit = unit;
        const PlantUnit& u = units[static_cast<std::size_t>(unit)];
        double rx = 0.5, ry = 0.5;
        if (u.boxed) {
            const double dx = u.e.high[0] - u.e.low[0], dz = u.e.high[2] - u.e.low[2];
            rx = dx >= dz * 0.2 ? (p[0] - u.e.low[0]) / std::max(1.0, dx) : (p[2] - u.e.low[2]) / std::max(1.0, dz);
            ry = (p[1] - u.e.low[1]) / std::max(1.0, u.e.high[1] - u.e.low[1]);
        }
        if (roundKind(u.e.kind) || !vesselKind(u.e.kind)) {
            const double ox = rx - 0.5, oy = ry - 0.5;
            port.side = std::fabs(oy) > std::fabs(ox) ? (oy > 0 ? 0 : 2) : (ox > 0 ? 1 : 3);
            port.along = 0.5;
        } else if (ry > 0.8) {
            port.side = 0;
            port.along = std::clamp(rx, 0.15, 0.85);
        } else if (ry < 0.2) {
            port.side = 2;
            port.along = u.style.bottom == "cone" ? 0.5 : std::clamp(rx, 0.2, 0.8);
        } else {
            port.side = rx < 0.5 ? 3 : 1;
            port.along = std::clamp(ry, 0.15, 0.85);
        }
        if (port.side == 0 && !u.motors.empty()) {
            // Clear of its motors.
            const auto [lo, hi] = topBand(u);
            port.along = std::clamp(port.along, lo, hi);
        }
        return port;
    };
    const auto serviceOf = [&](const PipeRoute& route) {
        const auto s = route.spec.find("service");
        return s != route.spec.end() && !s->second.empty() ? s->second : route.name;
    };
    for (std::size_t r = 0; r < routes.size(); ++r) {
        const PipeRoute& route = routes[r];
        for (std::size_t k = 0; k < route.runs.size(); ++k) {
            const PipeRun& run = route.runs[k];
            const std::vector<Vec3> corners = cornersOf(run);
            if (corners.size() < 2) continue;
            PlantEdge edge;
            edge.route = static_cast<int>(r);
            edge.run = static_cast<int>(k);
            // Where it starts: a unit, the header it branches off (and so where that starts), a flag.
            int from = equipmentAt(route.name, static_cast<int>(k), true);
            Vec3 fromAt = corners.front();
            bool branch = false;
            if (from < 0 && k > 0) {
                double station = 0.0;
                if (stationOf(cornersOf(route.runs[0]), corners.front(), station)) {
                    branch = true;
                    from = equipmentAt(route.name, 0, true);
                    fromAt = cornersOf(route.runs[0]).front();
                }
            }
            int to = equipmentAt(route.name, static_cast<int>(k), false);
            // Both ends in one piece's box (a drain off its bottom ending by its legs): an open end.
            if (to >= 0 && to == from && !branch) to = -1;
            // A header ending in a cap with branches: drawn by its branches.
            bool hasBranches = false;
            for (std::size_t o = 1; o < route.runs.size() && k == 0; ++o) {
                double station = 0.0;
                if (stationOf(corners, cornersOf(route.runs[o]).front(), station)) hasBranches = true;
            }
            if (to < 0 && hasBranches) continue;
            edge.header = branch;
            if (from >= 0) edge.a = portAt(from, fromAt);
            if (to >= 0) edge.b = portAt(to, corners.back());
            edge.a.route = edge.b.route = static_cast<int>(r);
            const bool startOpen = branch ? route.runs[0].start != "cap" : run.start != "cap";
            if (from < 0 && startOpen) {
                const auto key = std::pair<int, int>{static_cast<int>(r), branch ? -1 : static_cast<int>(k)};
                const auto found = sharedFlags.find(key);
                if (found != sharedFlags.end()) {
                    edge.flagA = found->second;
                } else {
                    flags.push_back({"from " + serviceOf(route), true});
                    edge.flagA = static_cast<int>(flags.size()) - 1;
                    sharedFlags[key] = edge.flagA;
                }
            }
            if (to < 0 && run.finish != "cap") {
                flags.push_back({"to " + serviceOf(route), false});
                edge.flagB = static_cast<int>(flags.size()) - 1;
            }
            if ((from < 0 && edge.flagA < 0) || (to < 0 && edge.flagB < 0)) continue;
            edges.push_back(edge);
        }
    }
    for (PlantFlag& f : flags) {
        std::string lower = f.text;
        std::transform(lower.begin(), lower.end(), lower.begin(), [](unsigned char c) { return std::tolower(c); });
        f.tanker = lower.find("tanker") != std::string::npos || lower.find("truck") != std::string::npos || lower.find("cistern") != std::string::npos;
        f.length = f.tanker ? 74.0 : textWidth(f.text, 2.0) * 1.2 + 7.0;
    }
    // The flow's order: each unit a step after the units feeding it.
    for (int pass = 0; pass < static_cast<int>(units.size()) + 1; ++pass) {
        bool moved = false;
        for (const PlantEdge& e : edges) {
            if (e.a.unit < 0 || e.b.unit < 0 || e.a.unit == e.b.unit) continue;
            PlantUnit& down = units[static_cast<std::size_t>(e.b.unit)];
            if (down.rank < units[static_cast<std::size_t>(e.a.unit)].rank + 1 && down.rank < static_cast<int>(units.size())) {
                down.rank = units[static_cast<std::size_t>(e.a.unit)].rank + 1;
                moved = true;
            }
        }
        if (!moved) break;
    }
    // A pump fed by one vessel alone stands under it.
    for (std::size_t i = 0; i < units.size(); ++i) {
        if (!roundKind(units[i].e.kind)) continue;
        std::vector<int> feeders;
        for (const PlantEdge& e : edges) {
            if (e.b.unit == static_cast<int>(i) && e.a.unit >= 0 && std::find(feeders.begin(), feeders.end(), e.a.unit) == feeders.end()) feeders.push_back(e.a.unit);
        }
        if (feeders.size() != 1 || !vesselKind(units[static_cast<std::size_t>(feeders[0])].e.kind)) continue;
        const int host = feeders[0];
        if (std::any_of(units.begin(), units.end(), [&](const PlantUnit& u) { return u.host == host; })) continue;
        units[i].host = host;
    }
    // A pump fed from outside alone (unloading a tanker, say) stands under the units it fills.
    for (std::size_t i = 0; i < units.size(); ++i) {
        if (!roundKind(units[i].e.kind) || units[i].host >= 0) continue;
        bool fed = false;
        std::vector<int> fills;
        for (const PlantEdge& e : edges) {
            if (e.b.unit == static_cast<int>(i) && e.a.unit >= 0) fed = true;
            if (e.a.unit == static_cast<int>(i) && e.b.unit >= 0 && std::find(fills.begin(), fills.end(), e.b.unit) == fills.end()) fills.push_back(e.b.unit);
        }
        if (fed || fills.empty()) continue;
        if (std::any_of(fills.begin(), fills.end(), [&](int f) { return roundKind(units[static_cast<std::size_t>(f)].e.kind); })) continue;
        units[i].feeds = fills;
    }
    // Ports' margins: room beside a unit for the flags at its sides.
    const auto sideFlagRoom = [&](int unit, int side) {
        double room = 0.0;
        for (const PlantEdge& e : edges) {
            if (e.a.unit == unit && e.a.side == side && e.flagB >= 0) room = std::max(room, flags[static_cast<std::size_t>(e.flagB)].length + 26.0);
            if (e.b.unit == unit && e.b.side == side && e.flagA >= 0) room = std::max(room, flags[static_cast<std::size_t>(e.flagA)].length + 26.0);
        }
        return room;
    };
    for (std::size_t i = 0; i < units.size(); ++i) {
        PlantUnit& u = units[i];
        u.marginLeft = std::max(16.0, sideFlagRoom(static_cast<int>(i), 3));
        u.marginRight = std::max(16.0, sideFlagRoom(static_cast<int>(i), 1));
        if (std::any_of(units.begin(), units.end(), [&](const PlantUnit& p) { return p.host == static_cast<int>(i); })) u.marginRight += 14.0;
        // Room over it for its inlets' valves, one above the other.
        int inlets = 0;
        for (const PlantEdge& e : edges) inlets += e.b.unit == static_cast<int>(i) && e.b.side == 0 ? 1 : 0;
        u.marginTop = 30.0 + 12.0 * std::max(0, inlets - 1);
    }
    // The columns, left to right in the flow's order; in each, its units in a grid near as tall as wide.
    std::vector<int> ranks;
    for (const PlantUnit& u : units) {
        if (u.host < 0 && u.feeds.empty()) ranks.push_back(u.rank);
    }
    std::sort(ranks.begin(), ranks.end());
    ranks.erase(std::unique(ranks.begin(), ranks.end()), ranks.end());
    double x = 0.0, lowest = 0.0;
    std::vector<std::vector<int>> columns(ranks.size());
    for (std::size_t i = 0; i < units.size(); ++i) {
        if (units[i].host >= 0 || !units[i].feeds.empty()) continue;
        const auto at = std::lower_bound(ranks.begin(), ranks.end(), units[i].rank) - ranks.begin();
        units[i].column = static_cast<int>(at);
        columns[static_cast<std::size_t>(at)].push_back(static_cast<int>(i));
    }
    for (auto& column : columns) {
        // In the order they stand along X, then Z.
        std::sort(column.begin(), column.end(), [&](int a, int b) {
            const auto& ea = units[static_cast<std::size_t>(a)].e;
            const auto& eb = units[static_cast<std::size_t>(b)].e;
            if (std::fabs(ea.low[0] - eb.low[0]) > 1.0) return ea.low[0] < eb.low[0];
            return ea.low[2] < eb.low[2];
        });
    }
    std::vector<double> columnBottom(columns.size(), 0.0);
    bool anyVessels = false;
    for (std::size_t c = 0; c < columns.size(); ++c) {
        const auto& column = columns[c];
        double cellW = 0.0, cellH = 0.0;
        for (const int i : column) {
            const PlantUnit& u = units[static_cast<std::size_t>(i)];
            cellW = std::max(cellW, u.w + u.marginLeft + u.marginRight);
            const bool hosts = std::any_of(units.begin(), units.end(), [&](const PlantUnit& p) { return p.host == i; });
            cellH = std::max(cellH, u.h + u.marginTop + 14.0 + (hosts ? 34.0 : 0.0));
        }
        const int n = static_cast<int>(column.size());
        int rows = 1;
        double best = 1e300;
        for (int r = 1; r <= n; ++r) {
            const int cols = (n + r - 1) / r;
            const double score = std::max(cols * cellW, r * cellH);
            if (score < best - 1e-6) best = score, rows = r;
        }
        const int cols = (n + rows - 1) / rows;
        for (int k = 0; k < n; ++k) {
            PlantUnit& u = units[static_cast<std::size_t>(column[static_cast<std::size_t>(k)])];
            const int row = k / cols, colIndex = k % cols;
            u.c = {x + colIndex * cellW + u.marginLeft + u.w / 2.0, -row * cellH - u.marginTop - u.h / 2.0};
            anyVessels = anyVessels || !roundKind(u.e.kind);
        }
        columnBottom[c] = -rows * cellH;
        lowest = std::min(lowest, columnBottom[c]);
        x += cols * cellW + 14.0;
    }
    // Columns of small things alone (pumps, say) stand down at the floor.
    for (std::size_t c = 0; c < columns.size(); ++c) {
        if (!anyVessels) break;
        const bool small = std::all_of(columns[c].begin(), columns[c].end(), [&](int i) { return roundKind(units[static_cast<std::size_t>(i)].e.kind); });
        if (!small) continue;
        double top = 0.0;
        for (std::size_t o = 0; o < columns.size(); ++o) {
            if (o != c) top = std::min(top, columnBottom[o]);
        }
        const double shift = top - columnBottom[c] + 0.0;
        for (const int i : columns[c]) units[static_cast<std::size_t>(i)].c.y += shift + 0.0 * top;
        // To the floor: its last row where the vessels' bottoms are.
        double floor = 0.0;
        for (const PlantUnit& u : units) {
            if (!roundKind(u.e.kind) && u.host < 0) floor = std::min(floor, u.bottom());
        }
        double mine = 0.0;
        for (const int i : columns[c]) mine = std::min(mine, units[static_cast<std::size_t>(i)].bottom());
        for (const int i : columns[c]) units[static_cast<std::size_t>(i)].c.y += floor - mine - 22.0;
    }
    for (PlantUnit& u : units) {
        if (u.host < 0) continue;
        const PlantUnit& v = units[static_cast<std::size_t>(u.host)];
        u.c = {v.rightX() + 9.0, v.bottom() - 20.0};
    }
    for (PlantUnit& u : units) {
        if (u.feeds.empty()) continue;
        // Under the middle of what it fills, below them and their pumps.
        double x0 = 0.0, below = 0.0;
        for (const int f : u.feeds) x0 += units[static_cast<std::size_t>(f)].c.x;
        x0 /= static_cast<double>(u.feeds.size());
        for (const PlantUnit& v : units) {
            const bool near = std::any_of(u.feeds.begin(), u.feeds.end(), [&](int f) {
                return &units[static_cast<std::size_t>(f)] == &v || v.host == f;
            });
            if (near) below = std::min(below, v.bottom() - (roundKind(v.e.kind) ? 9.0 : 0.0));
        }
        u.c = {x0, below - 34.0};
    }
    // The ports where they are on the paper, spread a little where several meet at one side.
    const auto placePort = [&](PlantPort& p) {
        if (p.unit < 0) return;
        const PlantUnit& u = units[static_cast<std::size_t>(p.unit)];
        const Point2 outs[4] = {{0, 1}, {1, 0}, {0, -1}, {-1, 0}};
        p.out = outs[p.side];
        if (roundKind(u.e.kind)) {
            p.at = plus(u.c, p.out, u.w / 2.0);
            return;
        }
        if (p.side == 0 || p.side == 2) {
            const double xx = u.leftX() + p.along * u.w;
            p.at = {xx, vesselKind(u.e.kind) ? headY(u, xx, p.side == 0) : (p.side == 0 ? u.top() : u.bottom())};
        } else {
            const double low = u.bottom() + u.dishBottom, high = u.top() - u.dishTop;
            p.at = {p.side == 1 ? u.rightX() : u.leftX(), low + p.along * (high - low)};
        }
    };
    {
        std::map<std::pair<int, int>, std::vector<PlantPort*>> sides;
        for (PlantEdge& e : edges) {
            for (PlantPort* p : {&e.a, &e.b}) {
                if (p->unit >= 0) sides[{p->unit, p->side}].push_back(p);
            }
        }
        for (auto& [key, ports] : sides) {
            const PlantUnit& u = units[static_cast<std::size_t>(key.first)];
            // The same point twice (a header's branches from one nozzle): one port.
            std::vector<PlantPort*> distinct;
            std::vector<PlantPort*> twin(ports.size(), nullptr);  // the port each shares
            for (std::size_t i = 0; i < ports.size(); ++i) {
                for (PlantPort* q : distinct) {
                    if (q->route == ports[i]->route && std::fabs(q->along - ports[i]->along) < 1e-9) twin[i] = q;
                }
                if (twin[i] == nullptr) distinct.push_back(ports[i]);
            }
            // Several lines into one nozzle: side by side, in the order of their routes.
            std::stable_sort(distinct.begin(), distinct.end(), [](PlantPort* a, PlantPort* b) {
                return a->along < b->along - 1e-9 || (std::fabs(a->along - b->along) < 1e-9 && a->route < b->route);
            });
            const double length = roundKind(u.e.kind) ? 0.0 : (key.second % 2 == 0 ? u.w : u.h - u.dishTop - u.dishBottom);
            if (distinct.size() > 1 && length > 1.0) {
                const bool motor = key.second == 0 && !u.motors.empty();
                const auto band = motor ? topBand(u) : std::pair<double, double>{0.1, 0.88};
                const double gap = std::min(6.0 / length, (band.second - band.first) / static_cast<double>(distinct.size() - 1));
                std::vector<double> at;
                for (PlantPort* p : distinct) at.push_back(at.empty() ? p->along : std::max(p->along, at.back() + gap));
                const double over = at.back() - band.second;
                for (double& a : at) a = std::max(band.first, a - std::max(0.0, over));
                for (std::size_t i = 0; i < distinct.size(); ++i) distinct[i]->along = at[i];
                for (std::size_t i = 0; i < ports.size(); ++i) {
                    if (twin[i] != nullptr) ports[i]->along = twin[i]->along;
                }
            }
            for (PlantPort* p : ports) placePort(*p);
        }
    }
    // The flags beside the ports their lines go to.
    std::vector<bool> flagPlaced(flags.size(), false);
    for (PlantEdge& e : edges) {
        for (const bool start : {true, false}) {
            const int f = start ? e.flagA : e.flagB;
            if (f < 0 || flagPlaced[static_cast<std::size_t>(f)]) continue;
            const PlantPort& p = start ? e.b : e.a;
            PlantFlag& flag = flags[static_cast<std::size_t>(f)];
            if (p.unit < 0) {
                flag.end = {0.0, lowest - 40.0 - 10.0 * f};
                flag.dir = {start ? -1.0 : 1.0, 0.0};
                if (!start) flag.end.x += 120.0;
            } else if (p.side % 2 == 1) {
                flag.end = plus(p.at, p.out, 22.0);
                flag.dir = p.out;
            } else {
                flag.end = plus(plus(p.at, p.out, 14.0), {-1.0, 0.0}, 10.0);
                flag.dir = {-1.0, 0.0};
            }
            flagPlaced[static_cast<std::size_t>(f)] = true;
        }
    }
    // The instruments on the equipment: by the shell, the levels high, temperatures and pressures low.
    Picture picture;
    std::vector<std::array<double, 4>> taken;  // rectangles kept clear: bubbles, labels
    std::map<std::string, Point2> centres;
    std::map<std::pair<int, int>, int> stacked;
    for (const PidInstrument& in : edits.instruments) {
        if (in.equipment.empty()) continue;
        const int ui = unitOf(in.equipment);
        if (ui < 0) continue;
        const PlantUnit& u = units[static_cast<std::size_t>(ui)];
        const char first = in.tag.empty() ? 'X' : static_cast<char>(std::toupper(static_cast<unsigned char>(in.tag[0])));
        const int band = first == 'L' ? 0 : (first == 'W' || first == 'Q' || first == 'A') ? 1 : 2;
        const int k = stacked[{ui, band}]++;
        double y = band == 0 ? u.top() - u.dishTop - 5.0 - k * 10.0
                   : band == 1 ? (u.style.loadCells ? u.bottom() - 1.0 + k * 10.0 : u.c.y - k * 10.0)
                               : u.bottom() + u.dishBottom + 5.0 + k * 10.0;
        // Off the sides its lines come in at: left, else right, else a step up.
        const auto clearAt = [&](int sideIndex, double yy) {
            for (const PlantEdge& e : edges) {
                for (const PlantPort* p : {&e.a, &e.b}) {
                    if (p->unit == ui && p->side == sideIndex && std::fabs(p->at.y - yy) < 7.0) return false;
                }
            }
            for (const auto& t : taken) {
                const double cx = sideIndex == 3 ? u.leftX() - 9.0 : u.rightX() + 9.0;
                if (std::fabs((t[0] + t[2]) / 2.0 - cx) < 8.0 && std::fabs((t[1] + t[3]) / 2.0 - yy) < 8.5) return false;
            }
            return true;
        };
        double side = -1.0;
        for (int tries = 0; tries < 8; ++tries) {
            if (clearAt(3, y)) break;
            if (clearAt(1, y)) {
                side = 1.0;
                break;
            }
            y += band == 2 ? 9.0 : -9.0;
        }
        const double shell = side < 0 ? u.leftX() : u.rightX();
        const Point2 centre{shell + side * 9.0, y};
        picture.line({{shell, y}, {centre.x - side * 4.0, y}}, "TEXT", 0.25);
        isaBubble(picture, centre, in.tag, in.location);
        centres[in.tag] = centre;
        taken.push_back({centre.x - 4.5, centre.y - 4.5, centre.x + 4.5, centre.y + 4.5});
    }
    // The grid over everything, its obstacles.
    double minX = 1e300, minY = 1e300, maxX = -1e300, maxY = -1e300;
    const auto grow = [&](double xa, double ya) {
        minX = std::min(minX, xa), maxX = std::max(maxX, xa), minY = std::min(minY, ya), maxY = std::max(maxY, ya);
    };
    for (const PlantUnit& u : units) {
        grow(u.leftX() - 20.0, u.bottom() - 12.0);
        grow(u.rightX() + 20.0, u.top() + 12.0);
    }
    for (const PlantFlag& f : flags) {
        grow(f.end.x, f.end.y - f.below());
        grow(f.end.x + f.dir.x * f.length, f.end.y + f.above());
    }
    if (minX > maxX) grow(0.0, 0.0), grow(100.0, 100.0);
    PlantGrid grid;
    grid.x0 = minX - 40.0;
    grid.y0 = minY - 40.0;
    grid.nx = static_cast<int>((maxX - minX + 80.0) / grid.step) + 1;
    grid.ny = static_cast<int>((maxY - minY + 80.0) / grid.step) + 1;
    grid.blocked.assign(static_cast<std::size_t>(grid.nx * grid.ny), 0);
    grid.along.assign(grid.blocked.size(), 0);
    grid.across.assign(grid.blocked.size(), 0);
    for (const PlantUnit& u : units) {
        const bool round = roundKind(u.e.kind);
        const double skin = u.style.insulated ? 3.5 : (u.style.jacket ? 3.2 : 1.5);
        grid.block(u.leftX() - skin, u.bottom() - (round ? 1.5 : skin), u.rightX() + skin, u.top() + std::max(1.5, skin - 1.0));
        for (const double m : u.motors) grid.block(u.leftX() + m * u.w - 3.5, u.top(), u.leftX() + m * u.w + 3.5, u.top() + 8.0);
        if (u.style.light) grid.block(u.leftX() + u.w * 0.12 - 2.0, u.top() - 1.0, u.leftX() + u.w * 0.12 + 2.0, u.top() + 10.0);
        if (u.style.loadCells) grid.block(u.c.x - u.w * 0.38 - 3.0, u.bottom() - 5.0, u.c.x + u.w * 0.38 + 3.0, u.bottom());
        // Its name under it (a pump's, a box's), its motor.
        if (round) grid.block(u.c.x - 9.0, u.bottom() - 9.0, u.c.x + 9.0, u.bottom() - 1.0);
        if (u.e.kind == "pump") grid.block(u.leftX() - 6.0, u.top(), u.leftX(), u.top() + 6.0);
    }
    for (const auto& t : taken) grid.block(t[0], t[1], t[2], t[3]);
    for (const PlantFlag& f : flags) {
        const Point2 far = plus(f.end, f.dir, f.length);
        grid.block(std::min(f.end.x, far.x) + (f.dir.x > 0 ? 1.0 : -1.0) * 1.0, f.end.y - f.below() - 0.5, std::max(f.end.x, far.x), f.end.y + f.above() + 0.5);
    }
    // The lines: the routes with most branches first, each branch after its header's first.
    std::vector<std::size_t> order(edges.size());
    for (std::size_t i = 0; i < order.size(); ++i) order[i] = i;
    std::map<int, int> perRoute;
    for (const PlantEdge& e : edges) perRoute[e.route]++;
    std::stable_sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) { return perRoute[edges[a].route] > perRoute[edges[b].route]; });
    const auto endOf = [&](const PlantEdge& e, bool start, Point2& at, Point2& out) {
        const PlantPort& p = start ? e.a : e.b;
        if (p.unit >= 0) {
            at = p.at;
            out = p.out;
            return;
        }
        const PlantFlag& f = flags[static_cast<std::size_t>(start ? e.flagA : e.flagB)];
        at = f.end;
        out = {-f.dir.x, -f.dir.y};
    };
    for (const std::size_t index : order) {
        PlantEdge& e = edges[index];
        Point2 pa, oa, pb, ob;
        endOf(e, true, pa, oa);
        endOf(e, false, pb, ob);
        // Out of the port clear of its unit (a head's port near its edge lies below the head's top).
        const auto stub = [&](const PlantPort& port, const Point2& at, const Point2& out) {
            Point2 q = plus(at, out, 5.0);
            if (port.unit < 0) return q;
            const PlantUnit& u = units[static_cast<std::size_t>(port.unit)];
            if (port.side == 0) q.y = std::max(q.y, u.top() + 4.0);
            if (port.side == 2) q.y = std::min(q.y, u.bottom() - 4.0);
            if (port.side == 1) q.x = std::max(q.x, u.rightX() + 4.0);
            if (port.side == 3) q.x = std::min(q.x, u.leftX() - 4.0);
            return q;
        };
        // Further out while the grid there is taken (a leg, a jacket, a motor).
        const auto clearStub = [&](Point2 q, const Point2& out) {
            for (int k = 0; k < 8; ++k) {
                const int i = grid.col(q.x), j = grid.row(q.y);
                if (!grid.inside(i, j) || !grid.blocked[static_cast<std::size_t>(grid.index(i, j))]) break;
                q = plus(q, out, grid.step);
            }
            return q;
        };
        const Point2 sa = clearStub(stub(e.a, pa, oa), oa), sb = clearStub(stub(e.b, pb, ob), ob);
        const std::pair<int, int> ca{grid.col(sa.x), grid.row(sa.y)}, cb{grid.col(sb.x), grid.row(sb.y)};
        // Their stubs free to leave.
        for (const auto& c : {ca, cb}) {
            if (grid.inside(c.first, c.second)) grid.blocked[static_cast<std::size_t>(grid.index(c.first, c.second))] = 0;
        }
        const std::vector<std::pair<int, int>> cells = plantRoute(grid, e.route, ca, dirOf(oa), cb, dirOf({-ob.x, -ob.y}));
        const int me = e.route + 1;
        std::vector<Point2> path = {pa};
        if (cells.empty()) {
            // No way found: straight across, one bend.
            path.push_back(sa);
            path.push_back({sb.x, sa.y});
            path.push_back(sb);
        } else {
            // The cells' corners, the first and last stretches in line with their ports.
            std::vector<Point2> corners = {grid.centre(cells.front().first, cells.front().second)};
            for (std::size_t i = 1; i + 1 < cells.size(); ++i) {
                const auto& p0 = cells[i - 1];
                const auto& p1 = cells[i];
                const auto& p2 = cells[i + 1];
                if ((p1.first - p0.first) != (p2.first - p1.first) || (p1.second - p0.second) != (p2.second - p1.second)) {
                    corners.push_back(grid.centre(p1.first, p1.second));
                }
            }
            if (cells.size() > 1) corners.push_back(grid.centre(cells.back().first, cells.back().second));
            // In line with the ports: the first stretch at the start port's level, the last at the end's.
            bool startAcross = std::fabs(oa.x) > 0.5, endAcross = std::fabs(ob.x) > 0.5;
            if (corners.size() >= 2) {
                startAcross = std::fabs(corners[1].x - corners[0].x) > std::fabs(corners[1].y - corners[0].y);
                const Point2 a = corners[corners.size() - 2], b = corners.back();
                endAcross = std::fabs(b.x - a.x) > std::fabs(b.y - a.y);
            }
            std::size_t firstBend = 1;
            while (firstBend + 1 < corners.size() && false) ++firstBend;
            if (corners.size() >= 2) {
                for (std::size_t i = 0; i < 2 && i < corners.size(); ++i) {
                    if (startAcross) corners[i].y = pa.y;
                    else corners[i].x = pa.x;
                }
                const std::size_t n = corners.size();
                for (std::size_t i = n >= 2 ? n - 2 : 0; i < n; ++i) {
                    if (i < 2 && n <= 2) break;
                    if (endAcross) corners[i].y = pb.y;
                    else corners[i].x = pb.x;
                }
                if (n == 2 && ((startAcross && std::fabs(pa.y - pb.y) > 0.05) || (!startAcross && std::fabs(pa.x - pb.x) > 0.05))) {
                    // A straight line between ports out of line: a jog halfway.
                    const Point2 a = corners[0], b = corners[1];
                    corners = startAcross ? std::vector<Point2>{{a.x, pa.y}, {(a.x + b.x) / 2.0, pa.y}, {(a.x + b.x) / 2.0, pb.y}, {b.x, pb.y}}
                                          : std::vector<Point2>{{pa.x, a.y}, {pa.x, (a.y + b.y) / 2.0}, {pb.x, (a.y + b.y) / 2.0}, {pb.x, b.y}};
                }
            } else {
                corners[0] = startAcross ? Point2{corners[0].x, pa.y} : Point2{pa.x, corners[0].y};
            }
            for (const Point2& c : corners) path.push_back(c);
        }
        path.push_back(pb);
        // Drop repeated points and points on a straight line.
        std::vector<Point2> clean;
        for (const Point2& p : path) {
            if (!clean.empty() && std::hypot(p.x - clean.back().x, p.y - clean.back().y) < 0.01) continue;
            if (clean.size() >= 2) {
                const Point2 a = clean[clean.size() - 2], b = clean.back();
                const double cross = (b.x - a.x) * (p.y - b.y) - (b.y - a.y) * (p.x - b.x);
                const double dotp = (b.x - a.x) * (p.x - b.x) + (b.y - a.y) * (p.y - b.y);
                if (std::fabs(cross) < 1e-6 && dotp >= 0.0) clean.back() = p;
                else clean.push_back(p);
                continue;
            }
            clean.push_back(p);
        }
        e.path = clean;
        e.length = polylineLength(clean);
        // Where it leaves its route's lines laid before it: its own part, a branch's.
        std::size_t lastShared = 0;
        bool shared = false;
        for (std::size_t i = 0; i < cells.size(); ++i) {
            const int c = grid.index(cells[i].first, cells[i].second);
            if (grid.along[static_cast<std::size_t>(c)] == me || grid.across[static_cast<std::size_t>(c)] == me) lastShared = i, shared = true;
        }
        e.tailFrom = shared ? std::min(e.length * 0.9, 5.0 + static_cast<double>(lastShared) * grid.step) : 0.0;
        // Its crossings of other lines, for the hops; then its cells taken.
        for (std::size_t i = 0; i < cells.size(); ++i) {
            const int c = grid.index(cells[i].first, cells[i].second);
            const bool horizontal = (i + 1 < cells.size() && cells[i + 1].second == cells[i].second) || (i > 0 && cells[i - 1].second == cells[i].second);
            const bool vertical = (i + 1 < cells.size() && cells[i + 1].first == cells[i].first) || (i > 0 && cells[i - 1].first == cells[i].first);
            const int otherAcross = grid.across[static_cast<std::size_t>(c)], otherAlong = grid.along[static_cast<std::size_t>(c)];
            if (horizontal && !vertical && otherAcross != 0 && otherAcross != me) e.crossings.push_back(grid.centre(cells[i].first, cells[i].second));
            if (vertical && !horizontal && otherAlong != 0 && otherAlong != me) e.crossings.push_back(grid.centre(cells[i].first, cells[i].second));
        }
        for (std::size_t i = 0; i < cells.size(); ++i) {
            const int c = grid.index(cells[i].first, cells[i].second);
            const bool before = i > 0, after = i + 1 < cells.size();
            if ((before && cells[i - 1].second == cells[i].second) || (after && cells[i + 1].second == cells[i].second)) {
                if (grid.along[static_cast<std::size_t>(c)] == 0) grid.along[static_cast<std::size_t>(c)] = me;
            }
            if ((before && cells[i - 1].first == cells[i].first) || (after && cells[i + 1].first == cells[i].first)) {
                if (grid.across[static_cast<std::size_t>(c)] == 0) grid.across[static_cast<std::size_t>(c)] = me;
            }
        }
    }
    // The lines drawn, with a hop where they cross another.
    for (const PlantEdge& e : edges) {
        std::vector<Point2> drawn;
        for (std::size_t i = 0; i + 1 < e.path.size(); ++i) {
            const Point2 a = e.path[i], b = e.path[i + 1];
            drawn.push_back(a);
            const double l = std::hypot(b.x - a.x, b.y - a.y);
            if (l < 1e-6) continue;
            const Point2 d{(b.x - a.x) / l, (b.y - a.y) / l};
            std::vector<double> at;
            for (const Point2& c : e.crossings) {
                const double s = (c.x - a.x) * d.x + (c.y - a.y) * d.y;
                const double off = std::fabs((c.x - a.x) * d.y - (c.y - a.y) * d.x);
                if (off < grid.step * 0.6 && s > 2.0 && s < l - 2.0) at.push_back(s);
            }
            std::sort(at.begin(), at.end());
            for (const double s : at) {
                const Point2 c = plus(a, d, s), up = std::fabs(d.x) > 0.5 ? Point2{0.0, 1.0} : Point2{-1.0, 0.0};
                for (int k = 0; k <= 8; ++k) {
                    const double t = kPi * k / 8.0;
                    drawn.push_back(plus(plus(c, d, -1.3 * std::cos(t)), up, 1.3 * std::sin(t)));
                }
            }
        }
        if (!e.path.empty()) drawn.push_back(e.path.back());
        // Dashed where its route says (a hose, a temporary line).
        const auto style = routes[static_cast<std::size_t>(e.route)].spec.find("pidLine");
        const bool dashed = style != routes[static_cast<std::size_t>(e.route)].spec.end() && style->second == "dashed";
        picture.line(drawn, "PIPE", 0.35, dashed ? 2 : 1);
    }
    for (const PlantFlag& f : flags) {
        if (f.tanker) plantTanker(picture, f);
        else plantFlag(picture, f);
    }
    // The equipment over the lines.
    for (const PlantUnit& u : units) plantUnitSymbol(picture, u, u.e.kind == "pump" ? powerOf(u.e.name) : std::string());
    // What lies along the lines: on a run's own part, or a header's on its first branch's start.
    std::vector<Point2> symbols;
    // A spot on a run's line (a branch's own part past where it leaves the header; a header's on its
    // first branch's start), moved along the line, not off it, till 'room' clear of what is placed.
    int manifold = -1;                          // the unit whose inlets' row the last spot is in
    std::map<int, std::vector<Point2>> manifolds;  // a unit's inlet valves, one above the other
    const auto placeOnRun = [&](int route, int run, double fraction, Point2& at, Point2& along, double room) {
        manifold = -1;
        const PlantEdge* own = nullptr;
        const PlantEdge* branch = nullptr;
        for (const PlantEdge& e : edges) {
            if (e.route != route) continue;
            if (e.run == run && own == nullptr) own = &e;
            if (run == 0 && e.header && branch == nullptr) branch = &e;
        }
        const PlantEdge* on = own != nullptr ? own : branch;
        if (on == nullptr) return false;
        const double lo = own != nullptr && own->header ? own->tailFrom : 0.0;
        const double hi = own != nullptr ? own->length : branch->length * 0.5;
        double wanted = lo + std::clamp(fraction, 0.0, 1.0) * (hi - lo);
        // Near the end of a line into a unit's top beside others (a mixer's inlets): the valves one
        // above the other, a step per inlet, in a row like a manifold's.
        if (own != nullptr && own->b.unit >= 0 && own->b.side == 0 && fraction >= 0.6) {
            int rank = 0, count = 0;
            for (const PlantEdge& e : edges) {
                if (e.b.unit != own->b.unit || e.b.side != 0) continue;
                ++count;
                if (e.b.along < own->b.along - 1e-9) ++rank;
            }
            if (count > 1) {
                wanted = std::max(lo + 2.0, own->length - 14.0 - 9.0 * rank);
                manifold = own->b.unit;
            }
        }
        std::tie(at, along) = pointOn(on->path, wanted);
        if (room <= 0.0) return true;
        for (int k = 0; k < 13; ++k) {
            const double shift = (k + 1) / 2 * room * (k % 2 == 1 ? 1.0 : -1.0);
            const double s = std::clamp(wanted + shift, lo + 2.0, std::max(lo + 2.0, hi - 2.0));
            const auto [p, d] = pointOn(on->path, s);
            bool near = false;
            for (const Point2& q : symbols) near = near || std::hypot(q.x - p.x, q.y - p.y) < room;
            if (!near) {
                at = p;
                along = d;
                break;
            }
        }
        symbols.push_back(at);
        return true;
    };
    // Which side of a line a bubble goes: the one clear of the equipment and what is placed.
    const auto clearBox = [&](double xa, double ya, double xb, double yb) {
        for (const PlantUnit& u : units) {
            if (u.rightX() + 1.0 > xa && u.leftX() - 1.0 < xb && u.top() + 9.0 > ya && u.bottom() - 1.0 < yb) return false;
        }
        for (const auto& t : taken) {
            if (xa < t[2] && t[0] < xb && ya < t[3] && t[1] < yb) return false;
        }
        return true;
    };
    const auto outFor = [&](const Point2& at, const Point2& along, double reach) {
        const Point2 first = std::fabs(along.x) > 0.5 ? Point2{0.0, 1.0} : Point2{-1.0, 0.0};
        for (const Point2 out : {first, Point2{-first.x, -first.y}}) {
            const Point2 c = plus(at, out, reach);
            if (clearBox(c.x - 4.5, c.y - 4.5, c.x + 4.5, c.y + 4.5)) {
                taken.push_back({c.x - 4.5, c.y - 4.5, c.x + 4.5, c.y + 4.5});
                return out;
            }
        }
        return first;
    };
    int tag = 100;
    for (std::size_t r = 0; r < routes.size(); ++r) {
        const PipeRoute& route = routes[r];
        for (std::size_t k = 0; k < route.runs.size(); ++k) {
            const PipeRun& run = route.runs[k];
            const std::vector<Vec3> corners = cornersOf(run);
            double length = 0.0;
            for (std::size_t i = 0; i + 1 < corners.size(); ++i) length += norm(sub(corners[i + 1], corners[i]));
            if (length < 1e-6) continue;
            for (std::size_t q = 0; q < run.points.size(); ++q) {
                double station = 0.0;
                if (!stationOf(corners, run.points[q], station)) continue;
                Point2 at, along;
                const bool valve = !run.valveAt(q).empty(), meter = !run.instrumentAt(q).empty(), joint = run.fixingAt(q) == "compensator";
                if (!valve && !meter && !joint) continue;
                if (!placeOnRun(static_cast<int>(r), static_cast<int>(k), station / length, at, along, 8.0)) continue;
                if (valve) {
                    valveSymbol(picture, run.valveAt(q), at, along);
                    if (run.valveAt(q) == "flowmeter") {
                        const Point2 out = outFor(at, along, 11.5);
                        bubble(picture, plus(at, out, 2.0), out, "FE", number(++tag));
                    }
                } else if (meter) {
                    picture.circle(at, 0.6, "PIPE", true);
                    bubble(picture, at, outFor(at, along, 9.5), run.instrumentAt(q) == "thermometer" ? "TI" : "PI",
                           number(++tag));
                } else {
                    compensatorSymbol(picture, at, along);
                }
            }
        }
    }
    for (const PidControlValve& v : edits.valves) {
        int r = -1;
        for (std::size_t i = 0; i < routes.size(); ++i) {
            if (routes[i].name == v.route) r = static_cast<int>(i);
        }
        Point2 at, along;
        if (r < 0 || !placeOnRun(r, v.run, v.at, at, along, 9.0)) continue;
        // Its actuator up (or to the left of a riser).
        const Point2 d = std::fabs(along.x) > 0.5 ? Point2{1.0, 0.0} : Point2{0.0, -1.0};
        // Its tag on the side away from the nearest equipment.
        bool tagLeft = false;
        for (const PlantUnit& u : units) {
            if (std::fabs(d.x) > 0.5 && u.leftX() > at.x && u.leftX() - at.x < 16.0 && std::fabs(u.c.y - at.y) < u.h / 2.0) tagLeft = true;
        }
        centres[v.tag] = v.onoff ? onoffValveSymbol(picture, at, d, v.tag, v.fail, tagLeft) : controlValveSymbol(picture, at, d, v.tag, v.fail, tagLeft);
        if (manifold >= 0) manifolds[manifold].push_back(at);
    }
    // A unit's inlet valves in a row: one valve block, framed.
    for (const auto& [unit, points] : manifolds) {
        if (points.size() < 2) continue;
        double x0 = 1e300, y0 = 1e300, x1 = -1e300, y1 = -1e300;
        for (const Point2& q : points) x0 = std::min(x0, q.x), x1 = std::max(x1, q.x), y0 = std::min(y0, q.y), y1 = std::max(y1, q.y);
        x0 -= 4.0, x1 += 4.0, y0 -= 4.0, y1 += 4.0;
        picture.line({{x0, y0}, {x1, y0}, {x1, y1}, {x0, y1}}, "PIPE", 0.25, 2, true);
        picture.text({x0 - 1.0, y1}, "VB-" + units[static_cast<std::size_t>(unit)].tag, 1.8, 0.0, 2, 2, "TEXT");
        taken.push_back({x0, y0, x1, y1});
    }
    for (const PidInstrument& in : edits.instruments) {
        if (!in.equipment.empty()) continue;
        int r = -1;
        for (std::size_t i = 0; i < routes.size(); ++i) {
            if (routes[i].name == in.route) r = static_cast<int>(i);
        }
        Point2 at, along;
        if (r < 0 || !placeOnRun(r, in.run, in.at, at, along, in.online ? 8.0 : 0.0)) continue;
        const Point2 out = outFor(at, along, in.online ? 9.5 : 14.0);
        Point2 centre;
        if (in.online) {
            picture.circle(at, 0.6, "PIPE", true);
            picture.line({at, plus(at, out, 5.5)}, "TEXT", 0.25, 3);
            centre = plus(at, out, 9.5);
        } else {
            centre = plus(at, out, 14.0);
            picture.line({at, plus(centre, out, -4.0)}, "TEXT", 0.25, 2);
        }
        isaBubble(picture, centre, in.tag, in.location);
        centres[in.tag] = centre;
        taken.push_back({centre.x - 4.5, centre.y - 4.5, centre.x + 4.5, centre.y + 4.5});
    }
    // A flow arrow on each line's own part, a label on each route's longest stretch: where they are free.
    const auto free = [&](double xa, double ya, double xb, double yb) {
        for (const auto& t : taken) {
            if (xa < t[2] && t[0] < xb && ya < t[3] && t[1] < yb) return false;
        }
        for (const Point2& s : symbols) {
            if (s.x + 4.0 > xa && s.x - 4.0 < xb && s.y + 4.0 > ya && s.y - 4.0 < yb) return false;
        }
        for (const PlantUnit& u : units) {
            if (u.rightX() + 1.0 > xa && u.leftX() - 1.0 < xb && u.top() + 1.0 > ya && u.bottom() - 1.0 < yb) return false;
        }
        for (const PlantFlag& f : flags) {
            const Point2 far = plus(f.end, f.dir, f.length);
            if (std::max(f.end.x, far.x) > xa && std::min(f.end.x, far.x) < xb && f.end.y + f.above() > ya && f.end.y - f.below() < yb) return false;
        }
        taken.push_back({xa, ya, xb, yb});
        return true;
    };
    std::map<int, bool> labelled;
    for (const PlantEdge& e : edges) {
        // The longest stretch of its own part.
        double walked = 0.0, most = 0.0;
        Point2 a{}, b{};
        for (std::size_t i = 0; i + 1 < e.path.size(); ++i) {
            const double l = std::hypot(e.path[i + 1].x - e.path[i].x, e.path[i + 1].y - e.path[i].y);
            if (walked + l > e.tailFrom && l > most) most = l, a = e.path[i], b = e.path[i + 1];
            walked += l;
        }
        if (most < 14.0) continue;
        const Point2 d{(b.x - a.x) / most, (b.y - a.y) / most};
        const Point2 mid = plus(a, d, most * 0.5);
        bool nearSymbol = false;
        for (const Point2& s : symbols) nearSymbol = nearSymbol || std::hypot(s.x - mid.x, s.y - mid.y) < 7.0;
        if (!nearSymbol) flowArrow(picture, mid, d);
        if (labelled[e.route] || most < 30.0) continue;
        const PipeRoute& route = routes[static_cast<std::size_t>(e.route)];
        std::map<std::string, std::string> spec;
        for (const PipingField& field : routeFields(route.spec)) spec[field.id] = field.value;
        const PipeRun& run = route.runs[static_cast<std::size_t>(e.run)];
        const std::string label = (run.size.empty() ? spec["size"] : run.size) + "-" + route.name;
        const double h = 1.8, len = textWidth(label, h);
        const bool horizontal = std::fabs(d.x) > 0.5;
        const Point2 first = (horizontal ? d.x : d.y) >= 0.0 ? a : b;
        const Point2 at = horizontal ? Point2{first.x + most * 0.15, first.y + 1.2} : Point2{first.x - 1.2, first.y + most * 0.15};
        const bool ok = horizontal ? free(at.x, at.y, at.x + len, at.y + h * 1.3) : free(at.x - h * 1.3, at.y, at.x, at.y + len);
        if (ok && len < most * 0.7) {
            picture.text(at, label, h, horizontal ? 0.0 : 90.0, 0, 0, "TEXT");
            labelled[e.route] = true;
        }
    }
    // The signal lines (ISA-5.1): electric dashed, pneumatic with strokes, data with small circles.
    for (const PidSignal& sg : edits.links) {
        const auto a = centres.find(sg.from), b = centres.find(sg.to);
        if (a == centres.end() || b == centres.end()) continue;
        const Point2 from = a->second, to = b->second;
        std::vector<Point2> path = {{from.x + (to.x >= from.x ? 4.0 : -4.0), from.y}, {to.x, from.y}, {to.x, to.y + (from.y > to.y ? 0.0 : -4.0)}};
        if (std::fabs(to.x - from.x) < 4.5) path = {{from.x, from.y + (to.y > from.y ? 4.0 : -4.0)}, {from.x, to.y}};
        picture.line(path, "TEXT", 0.25, sg.kind == "electric" ? 2 : 1);
        if (sg.kind == "pneumatic" || sg.kind == "data") {
            for (std::size_t i = 0; i + 1 < path.size(); ++i) {
                const double l = std::hypot(path[i + 1].x - path[i].x, path[i + 1].y - path[i].y);
                if (l < 1e-6) continue;
                const Point2 u{(path[i + 1].x - path[i].x) / l, (path[i + 1].y - path[i].y) / l}, n = left(u);
                for (double s = 4.0; s < l - 2.0; s += 8.0) {
                    const Point2 c = plus(path[i], u, s);
                    if (sg.kind == "pneumatic") {
                        for (const double k : {-0.6, 0.6}) picture.line({plus(plus(c, u, k - 0.7), n, -1.2), plus(plus(c, u, k + 0.7), n, 1.2)}, "TEXT", 0.2);
                    } else {
                        picture.circle(c, 0.6, "TEXT");
                    }
                }
            }
        }
    }
    // Onto a sheet: the smallest that takes it whole above the legend and title block (A0 at most,
    // smaller there).
    double lx = 1e300, ly = 1e300, hx = -1e300, hy = -1e300;
    for (const auto& path : picture.drawn.paths) {
        for (const Point2& q : path.points) lx = std::min(lx, q.x), hx = std::max(hx, q.x), ly = std::min(ly, q.y), hy = std::max(hy, q.y);
    }
    for (const auto& t : picture.drawn.texts) {
        const double half = textWidth(t.text, t.height) / 2.0 + 1.0;
        lx = std::min(lx, t.at.x - half), hx = std::max(hx, t.at.x + half), ly = std::min(ly, t.at.y - t.height), hy = std::max(hy, t.at.y + t.height);
    }
    if (lx > hx) lx = ly = 0.0, hx = hy = 10.0;
    Drawing drawing;
    Sheet sheet = drawing.sheets.front();
    sheet.landscape = true;
    sheet.titleBlock.fields["title"] = title;
    sheet.titleBlock.fields["number"] = "P&ID";
    sheet.titleBlock.fields["scale"] = "-";
    sheet.name = "Plant";
    double s = 1.0;
    for (const SheetFormat format : {SheetFormat::A3, SheetFormat::A2, SheetFormat::A1, SheetFormat::A0}) {
        sheet.format = format;
        const double width = sheet.size()[0] - 60.0, height = sheet.size()[1] - 20.0 - 72.0;
        // Drawn a little smaller rather than on a sheet twice the size.
        s = std::min({1.0, width / (hx - lx), height / (hy - ly)});
        if (s >= 0.7) break;
    }
    const double width = sheet.size()[0] - 60.0, height = sheet.size()[1] - 20.0 - 72.0;
    const Point2 shift{30.0 + (width - (hx - lx) * s) / 2.0 - lx * s, 72.0 + (height - (hy - ly) * s) / 2.0 - ly * s};
    for (auto& path : picture.drawn.paths) {
        for (Point2& q : path.points) q = {shift.x + q.x * s, shift.y + q.y * s};
        path.width *= s;
    }
    for (auto& t : picture.drawn.texts) {
        t.at = {shift.x + t.at.x * s, shift.y + t.at.y * s};
        t.height *= s;
    }
    for (const PidNote& note : edits.notes) {
        if (note.sheet != 1) continue;
        std::istringstream lines(note.text);
        double y = note.y;
        for (std::string text; std::getline(lines, text); y -= 3.6) picture.text({note.x, y}, text, 2.5, 0.0, 0, 0, "TEXT");
    }
    drawLegend(picture, 30.0, 58.0);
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
    for (Sheet& sheet : drawing.sheets) {
        for (const auto& [key, value] : edits.titleBlock) sheet.titleBlock.fields[key] = value;
    }
    Document document(DocumentType::Drawing, title);
    document.setDrawing(std::move(drawing));
    return document;
}


namespace {

// A run's width seen from above or the side: a pipe's outside, a duct's or tray's width.
double runWidth(const PipeRoute& route, const PipeRun& run) {
    std::map<std::string, std::string> spec;
    for (const PipingField& f : routeFields(route.spec)) spec[f.id] = f.value;
    const std::string system = spec["system"];
    const std::string size = run.size.empty() ? spec["size"] : run.size;
    if (system == "tray") return std::atof(spec["width"].c_str());
    if (system == "duct") {
        if (!run.size.empty()) {
            const auto x = run.size.find_first_of("xX");
            return std::atof(run.size.substr(0, x).c_str());
        }
        return spec["shape"] == "rect" ? std::atof(spec["width"].c_str()) : std::atof(spec["diameter"].c_str());
    }
    for (const char* standard : {spec["standard"].c_str(), "en10220", "en10255"}) {
        if (const auto s = findPipeSize(standard, size)) return s->outside;
    }
    return std::atof(size.c_str());
}

std::string levelText(double mm) {
    char buffer[32];
    std::snprintf(buffer, sizeof buffer, "%s%.3f", mm >= 0.0 ? "+" : "-", std::fabs(mm) / 1000.0);
    return buffer;
}

std::string gridLetter(int i) {
    std::string out;
    do {
        out.insert(out.begin(), static_cast<char>('A' + i % 26));
        i = i / 26 - 1;
    } while (i >= 0);
    return out;
}

}  // namespace

Document layoutDrawing(const std::vector<PipeRoute>& routes, const std::vector<LayoutItem>& items, const std::string& title, double grid) {
    grid = grid > 100.0 ? grid : 6000.0;
    Drawing drawing;
    std::vector<Sheet> sheets;
    for (const bool plan : {true, false}) {
        // Plan: X across, up the paper against Z. Elevation: X across, Y up.
        const auto view = [&](const Vec3& p) { return plan ? Point2{p[0], -p[2]} : Point2{p[0], p[1]}; };
        double lx = 1e300, ly = 1e300, hx = -1e300, hy = -1e300;
        const auto grow = [&](const Point2& q) { lx = std::min(lx, q.x), hx = std::max(hx, q.x), ly = std::min(ly, q.y), hy = std::max(hy, q.y); };
        for (const LayoutItem& item : items) {
            grow(view(item.low));
            grow(view(item.high));
        }
        for (const PipeRoute& route : routes) {
            for (const PipeRun& run : route.runs) {
                for (const auto& q : run.points) grow(view(q));
            }
        }
        if (lx > hx) lx = ly = 0.0, hx = hy = 1000.0;
        if (!plan) ly = std::min(ly, 0.0);
        // The grid's lines round it.
        const int i0 = static_cast<int>(std::floor(lx / grid)), i1 = static_cast<int>(std::ceil(hx / grid));
        const int j0 = static_cast<int>(std::floor(ly / grid)), j1 = static_cast<int>(std::ceil(hy / grid));
        const double gx0 = i0 * grid, gx1 = i1 * grid, gy0 = plan ? j0 * grid : ly, gy1 = plan ? j1 * grid : hy;
        // The smallest sheet that takes it at a usual scale of 1:100 or larger (A0 at any scale).
        Sheet sheet = drawing.sheets.front();
        sheet.landscape = true;
        double den = 0.0;
        const std::vector<double> scales = {10, 20, 25, 50, 100, 200, 250, 500, 1000, 2000};
        for (const SheetFormat format : {SheetFormat::A3, SheetFormat::A2, SheetFormat::A1, SheetFormat::A0}) {
            sheet.format = format;
            const double w = sheet.size()[0] - 70.0, h = sheet.size()[1] - 20.0 - 80.0;
            for (const double d : scales) {
                if ((gx1 - gx0) / d <= w && (gy1 - gy0) / d <= h) {
                    den = d;
                    break;
                }
            }
            if (den > 0.0 && (den <= 100.0 || format == SheetFormat::A0)) break;
            den = 0.0;
        }
        if (den == 0.0) den = 5000.0;
        const double k = 1.0 / den;
        const double w = sheet.size()[0] - 70.0, h = sheet.size()[1] - 20.0 - 80.0;
        const Point2 offset{40.0 + (w - (gx1 - gx0) * k) / 2.0 - gx0 * k, 80.0 + (h - (gy1 - gy0) * k) / 2.0 - gy0 * k};
        const auto paper = [&](const Point2& v) { return Point2{offset.x + v.x * k, offset.y + v.y * k}; };
        Picture picture;
        // The grid: dash-dot lines, numbered across, lettered up (in plan), the bays dimensioned.
        const double top = paper({0, gy1}).y + 6.0, left = paper({gx0, 0}).x - 6.0, bottom = paper({0, gy0}).y;
        for (int i = i0; i <= i1; ++i) {
            const Point2 a = paper({i * grid, gy0}), b = paper({i * grid, gy1});
            picture.line({{a.x, bottom - 3.0}, {b.x, top}}, "TEXT", 0.18, 3);
            picture.circle({b.x, top + 4.5}, 4.5, "TEXT", false, 0.25);
            picture.text({b.x, top + 4.5}, std::to_string(i - i0 + 1), 3.5, 0.0, 1, 1, "TEXT");
            if (i < i1) {
                const Point2 c = paper({(i + 0.5) * grid, gy1});
                picture.line({{a.x, top - 2.5}, {paper({(i + 1) * grid, 0}).x, top - 2.5}}, "TEXT", 0.18);
                for (const double x : {a.x, paper({(i + 1) * grid, 0}).x}) picture.line({{x - 1.0, top - 3.5}, {x + 1.0, top - 1.5}}, "TEXT", 0.25);
                picture.text({c.x, top - 1.6}, number(grid), 2.5, 0.0, 1, 0, "TEXT");
            }
        }
        if (plan) {
            for (int j = j0; j <= j1; ++j) {
                const Point2 a = paper({gx0, j * grid}), b = paper({gx1, j * grid});
                picture.line({{left, a.y}, {b.x + 3.0, b.y}}, "TEXT", 0.18, 3);
                picture.circle({left - 4.5, a.y}, 4.5, "TEXT", false, 0.25);
                picture.text({left - 4.5, a.y}, gridLetter(j1 - j), 3.5, 0.0, 1, 1, "TEXT");
            }
        } else {
            // The ground and the top level.
            for (const double y : {0.0, hy}) {
                const Point2 a = paper({gx0, y}), b = paper({gx1, y});
                picture.line({{a.x - 8.0, a.y}, {b.x + 3.0, b.y}}, "TEXT", y == 0.0 ? 0.5 : 0.18, y == 0.0 ? 1 : 3);
                picture.line({{a.x - 12.0, a.y + 3.0}, {a.x - 10.0, a.y}, {a.x - 8.0, a.y + 3.0}}, "TEXT", 0.25, 1, true);
                picture.text({a.x - 10.0, a.y + 4.0}, y == 0.0 ? "±0.000" : levelText(y), 2.5, 0.0, 1, 0, "TEXT");
            }
        }
        // The equipment, racks and panels: their outlines (an upright cylinder a circle in plan), their tags.
        for (const LayoutItem& item : items) {
            const Point2 a = paper(view(item.low)), b = paper(view(item.high));
            const double x0 = std::min(a.x, b.x), x1 = std::max(a.x, b.x), y0 = std::min(a.y, b.y), y1 = std::max(a.y, b.y);
            const double dx = item.high[0] - item.low[0], dz = item.high[2] - item.low[2];
            const bool round = plan && (item.kind == "vessel" || item.kind == "mixer") && std::fabs(dx - dz) < 0.1 * std::max(dx, dz);
            const int kind = item.kind == "rack" ? 2 : 1;
            if (round) picture.circle({(x0 + x1) / 2.0, (y0 + y1) / 2.0}, (x1 - x0) / 2.0, "PIPE", false, 0.5);
            else picture.line({{x0, y0}, {x1, y0}, {x1, y1}, {x0, y1}}, "PIPE", item.kind == "rack" ? 0.25 : 0.5, kind, true);
            const auto [tag, rest] = splitTag(item.name);
            const double size = std::clamp(std::min(x1 - x0, y1 - y0) * 0.18, 1.8, 3.5);
            picture.text({(x0 + x1) / 2.0, (y0 + y1) / 2.0 + (rest.empty() ? 0.0 : size * 0.4)}, tag, size, 0.0, 1, 1, "TEXT");
            if (!rest.empty() && textWidth(rest, size * 0.7) < (x1 - x0) * 0.95) {
                picture.text({(x0 + x1) / 2.0, (y0 + y1) / 2.0 - size}, rest, size * 0.7, 0.0, 1, 1, "TEXT");
            }
        }
        // The routes: their lines as wide as they are (a riser seen from above: its circle), labelled.
        for (const PipeRoute& route : routes) {
            const bool tray = isTrayRoute(route), duct = isDuctRoute(route);
            for (std::size_t r = 0; r < route.runs.size(); ++r) {
                const PipeRun& run = route.runs[r];
                const double width = runWidth(route, run);
                const double paperWidth = std::max(0.3, width * k);
                std::vector<Point2> line;
                for (const auto& q : run.points) {
                    const Point2 p = paper(view(q));
                    if (line.empty() || std::hypot(p.x - line.back().x, p.y - line.back().y) > 0.05) line.push_back(p);
                    else if (plan) picture.circle(p, std::max(0.6, width * k / 2.0), "PIPE", false, 0.25);
                }
                if (line.size() < 2) continue;
                if ((tray || duct) && paperWidth > 1.2) {
                    // Two edges.
                    for (const double side : {-0.5, 0.5}) {
                        std::vector<Point2> edge;
                        for (std::size_t i = 0; i < line.size(); ++i) {
                            const Point2 a = line[i == 0 ? 0 : i - 1], b = line[i == 0 ? 1 : i];
                            const double l = std::max(1e-9, std::hypot(b.x - a.x, b.y - a.y));
                            edge.push_back({line[i].x - (b.y - a.y) / l * side * width * k, line[i].y + (b.x - a.x) / l * side * width * k});
                        }
                        picture.line(edge, "PIPE", 0.3, duct ? 1 : 2);
                    }
                } else {
                    picture.line(line, "PIPE", paperWidth);
                }
                // Its label on its longest stretch: name, size, level (in plan).
                std::size_t best = 0;
                double most = 0.0;
                for (std::size_t i = 0; i + 1 < line.size(); ++i) {
                    const double l = std::hypot(line[i + 1].x - line[i].x, line[i + 1].y - line[i].y);
                    if (l > most) most = l, best = i;
                }
                if (r > 0 && most < 25.0) continue;
                std::map<std::string, std::string> spec;
                for (const PipingField& f : routeFields(route.spec)) spec[f.id] = f.value;
                std::string label = route.name + " " + (run.size.empty() ? spec["size"] : run.size);
                if (plan) label += " EL" + levelText(run.points[best][1]);
                const Point2 a = line[best], b = line[best + 1];
                const bool across = std::fabs(b.x - a.x) >= std::fabs(b.y - a.y);
                const Point2 first = across ? (a.x < b.x ? a : b) : (a.y < b.y ? a : b);
                const double off = paperWidth / 2.0 + 1.0;
                if (textWidth(label, 2.0) < most * 0.9) {
                    picture.text(across ? Point2{first.x + most * 0.05, first.y + off} : Point2{first.x - off, first.y + most * 0.05}, label, 2.0,
                                 across ? 0.0 : 90.0, 0, 0, "TEXT");
                }
            }
        }
        // A north arrow in plan.
        if (plan) {
            const Point2 n{sheet.size()[0] - 25.0, sheet.size()[1] - 25.0};
            picture.line({{n.x, n.y + 8.0}, {n.x - 3.5, n.y - 5.0}, {n.x, n.y - 2.0}}, "TEXT", 0.0, 1, true, true);
            picture.line({{n.x, n.y + 8.0}, {n.x + 3.5, n.y - 5.0}, {n.x, n.y - 2.0}}, "TEXT", 0.3, 1, true);
            picture.text({n.x, n.y + 11.0}, "N", 3.5, 0.0, 1, 0, "TEXT");
        }
        picture.text({20.0, sheet.size()[1] - 18.0}, plan ? "PLAN" : "ELEVATION (seen from the front)", 5.0, 0.0, 0, 0, "TEXT");
        picture.drawn.source.clear();
        picture.drawn.measure();
        Annotation drawn;
        drawn.kind = AnnotationKind::Underlay;
        drawn.view = 0;
        drawn.id = drawing.nextAnnotationId++;
        drawn.place = {0.0, 0.0};
        drawn.radius = 1.0;
        drawn.underlay = std::make_shared<const Underlay>(std::move(picture.drawn));
        sheet.annotations.clear();
        sheet.annotations.push_back(std::move(drawn));
        sheet.titleBlock.fields["title"] = title;
        sheet.titleBlock.fields["number"] = plan ? "LAYOUT-1" : "LAYOUT-2";
        sheet.name = plan ? "Plan" : "Elevation";
        sheet.scaleNumerator = 1.0;
        sheet.scaleDenominator = den;
        sheets.push_back(sheet);
    }
    drawing.sheets = sheets;
    Document document(DocumentType::Drawing, title);
    document.setDrawing(std::move(drawing));
    return document;
}

namespace {

void arrowTo(Picture& p, const Point2& from, const Point2& to) {
    const double dx = to.x - from.x, dy = to.y - from.y, l = std::hypot(dx, dy);
    if (l < 1e-9) return;
    const Point2 u{dx / l, dy / l}, n{-u.y, u.x};
    const Point2 base{to.x - 2.2 * u.x, to.y - 2.2 * u.y};
    p.line({from, base}, "PIPE", 0.25);
    p.line({to, {base.x + 0.9 * n.x, base.y + 0.9 * n.y}, {base.x - 0.9 * n.x, base.y - 0.9 * n.y}}, "PIPE", 0.0, 1, true, true);
}
void blocked(Picture& p, const Point2& port, double inward) {
    p.line({port, {port.x, port.y + inward}}, "PIPE", 0.25);
    p.line({{port.x - 1.2, port.y + inward}, {port.x + 1.2, port.y + inward}}, "PIPE", 0.25);
}
void tankSymbol(Picture& p, double x, double y) { p.line({{x - 5, y + 4}, {x - 5, y}, {x + 5, y}, {x + 5, y + 4}}, "PIPE", 0.35); }
void filterSymbol(Picture& p, double x, double y) {
    p.line({{x, y - 3.5}, {x + 3.5, y}, {x, y + 3.5}, {x - 3.5, y}}, "PIPE", 0.35, 1, true);
    p.line({{x - 3.5, y}, {x + 3.5, y}}, "PIPE", 0.25, 2);
}
void springSymbol(Picture& p, double x0, double x1, double y) {
    std::vector<Point2> zig = {{x0, y}};
    for (int k = 1; k < 6; ++k) zig.push_back({x0 + (x1 - x0) * k / 6.0, y + (k % 2 ? 2.0 : -2.0)});
    zig.push_back({x1, y});
    p.line(zig, "PIPE", 0.25);
}
void solenoidSymbol(Picture& p, double x0, double x1, double y) {
    p.line({{x0, y - 4}, {x1, y - 4}, {x1, y + 4}, {x0, y + 4}}, "PIPE", 0.35, 1, true);
    p.line({{std::min(x0, x1), y - 4}, {std::max(x0, x1), y + 4}}, "PIPE", 0.25);
}

// A sheet the smallest that takes the picture whole above its title block, drawn smaller rather than
// on a sheet twice the size.
Document onSheet(Picture picture, const std::string& title, const std::string& number, const std::string& name, const PidEdits& edits) {
    double lx = 1e300, ly = 1e300, hx = -1e300, hy = -1e300;
    for (const auto& path : picture.drawn.paths) {
        for (const Point2& q : path.points) lx = std::min(lx, q.x), hx = std::max(hx, q.x), ly = std::min(ly, q.y), hy = std::max(hy, q.y);
    }
    for (const auto& t : picture.drawn.texts) {
        const double half = textWidth(t.text, t.height) + 1.0;
        lx = std::min(lx, t.at.x - half), hx = std::max(hx, t.at.x + half), ly = std::min(ly, t.at.y - t.height), hy = std::max(hy, t.at.y + t.height);
    }
    if (lx > hx) lx = ly = 0.0, hx = hy = 10.0;
    Drawing drawing;
    Sheet sheet = drawing.sheets.front();
    sheet.landscape = true;
    sheet.titleBlock.fields["title"] = title;
    sheet.titleBlock.fields["number"] = number;
    sheet.titleBlock.fields["scale"] = "-";
    sheet.name = name;
    double s = 1.0;
    for (const SheetFormat format : {SheetFormat::A3, SheetFormat::A2, SheetFormat::A1, SheetFormat::A0}) {
        sheet.format = format;
        const double width = sheet.size()[0] - 60.0, height = sheet.size()[1] - 20.0 - 72.0;
        s = std::min({1.6, width / (hx - lx), height / (hy - ly)});
        if (s >= 0.7) break;
    }
    const double width = sheet.size()[0] - 60.0, height = sheet.size()[1] - 20.0 - 72.0;
    const Point2 shift{30.0 + (width - (hx - lx) * s) / 2.0 - lx * s, 72.0 + (height - (hy - ly) * s) / 2.0 - ly * s};
    for (auto& path : picture.drawn.paths) {
        for (Point2& q : path.points) q = {shift.x + q.x * s, shift.y + q.y * s};
        path.width *= s;
    }
    for (auto& t : picture.drawn.texts) {
        t.at = {shift.x + t.at.x * s, shift.y + t.at.y * s};
        t.height *= s;
    }
    for (const PidNote& note : edits.notes) {
        if (note.sheet != 1) continue;
        std::istringstream lines(note.text);
        double y = note.y;
        for (std::string text; std::getline(lines, text); y -= 3.6) picture.text({note.x, y}, text, 2.5, 0.0, 0, 0, "TEXT");
    }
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
    for (const auto& [key, value] : edits.titleBlock) sheet.titleBlock.fields[key] = value;
    drawing.sheets = {sheet};
    Document document(DocumentType::Drawing, title);
    document.setDrawing(std::move(drawing));
    return document;
}

}  // namespace

Document hydraulicSchematic(const PipingChoice& unit, const std::vector<HydConsumer>& consumers, const std::string& title, const PidEdits& edits) {
    const auto fields = pipingFields(PipingKind::PowerUnit, unit);
    const auto value = [&](const std::string& id) {
        for (const PipingField& f : fields) {
            if (f.id == id) return f.value;
        }
        return std::string();
    };
    const int stations = std::clamp(std::atoi(value("stations").c_str()), 1, 8);
    const std::string centre = value("centre");
    const double flow = std::atof(value("pump").c_str()) * 1450.0 * 0.95 / 1000.0;
    Picture p;
    const auto dot = [&](double x, double y) { p.circle({x, y}, 0.7, "PIPE", true); };
    const auto label = [&](double x, double y, const std::string& text, int align = 0) { p.text({x, y}, text, 2.5, 0.0, align, 1, "TEXT"); };
    // The unit's frame round its parts (ISO 1219-2: dash-dot).
    const double pitch = 75.0, first = 75.0, last = first + pitch * (stations - 1);
    p.line({{-32, -4}, {last + 40, -4}, {last + 40, 117}, {-32, 117}}, "PIPE", 0.25, 3, true);
    label(-30, 120, "Power unit " + value("tank") + " l", 0);
    // Tank, strainer, pump and motor.
    tankSymbol(p, 15, 0);
    filterSymbol(p, 15, 11);
    p.line({{15, 1}, {15, 7.5}}, "PIPE", 0.35);
    p.line({{15, 14.5}, {15, 19}}, "PIPE", 0.35);
    p.circle({15, 25}, 6.0, "PIPE", false, 0.35);
    p.line({{15, 31}, {12.6, 27.4}, {17.4, 27.4}}, "PIPE", 0.0, 1, true, true);
    p.circle({-4, 25}, 6.0, "PIPE", false, 0.35);
    p.text({-4, 25}, "M", 3.5, 0.0, 1, 1, "TEXT");
    p.line({{2, 25.6}, {9, 25.6}}, "PIPE", 0.25);
    p.line({{2, 24.4}, {9, 24.4}}, "PIPE", 0.25);
    label(-4, 33, "-M1", 1);
    label(24, 21, "-P1", 0);
    // The pressure line: check valve, gauge, relief valve, up to the block.
    p.line({{15, 31}, {15, 38}}, "PIPE", 0.35);
    p.line({{12.5, 42.5}, {15, 38}, {17.5, 42.5}}, "PIPE", 0.35);
    p.circle({15, 41.5}, 1.8, "PIPE");
    p.line({{15, 43.3}, {15, 80}}, "PIPE", 0.35);
    // Gauge.
    dot(15, 52);
    p.line({{15, 52}, {23, 52}}, "PIPE", 0.35);
    p.circle({26.5, 52}, 3.5, "PIPE", false, 0.35);
    arrowTo(p, {24.3, 49.8}, {28.9, 54.4});
    // Relief valve: normally closed, its pilot from the inlet, its spring set.
    dot(15, 64);
    p.line({{15, 64}, {-15, 64}, {-15, 58}}, "PIPE", 0.35);
    p.line({{-20, 44}, {-10, 44}, {-10, 58}, {-20, 58}}, "PIPE", 0.35, 1, true);
    arrowTo(p, {-17, 56}, {-17, 46});
    p.line({{-15, 58}, {-15, 56.5}}, "PIPE", 0.25);
    p.line({{-15, 44}, {-15, 45.5}}, "PIPE", 0.25);
    springSymbol(p, -10, -3, 51);
    p.line({{-8, 47}, {-4, 55}}, "PIPE", 0.25);
    p.line({{-15, 61}, {-24, 61}, {-24, 51}, {-20, 51}}, "PIPE", 0.25, 2);
    p.line({{-15, 44}, {-15, 1}}, "PIPE", 0.35);
    tankSymbol(p, -15, 0);
    label(-18, 40, value("pressure") + " bar", 2);
    label(-18, 36, "-V0", 2);
    // The return line: its filter into the tank.
    p.line({{35, 72}, {35, 38.5}}, "PIPE", 0.35);
    filterSymbol(p, 35, 35);
    p.line({{35, 31.5}, {35, 1}}, "PIPE", 0.35);
    tankSymbol(p, 35, 0);
    label(39, 35, "-Z1", 0);
    // The P and T lines along the block.
    p.line({{15, 80}, {last - 3.5 + (centre == "4/2" ? 7.0 : 0.0), 80}}, "PIPE", 0.35);
    p.line({{35, 72}, {last + 3.5 + (centre == "4/2" ? 7.0 : 0.0), 72}}, "PIPE", 0.35);
    label(8, 80, "P", 2);
    label(28, 72, "T", 2);
    // The stations.
    for (int i = 0; i < stations; ++i) {
        const HydConsumer consumer = i < static_cast<int>(consumers.size()) ? consumers[i] : HydConsumer{"Consumer " + std::to_string(i + 1)};
        const double x = first + pitch * i;
        const bool twoWay = centre == "4/2";
        const double cx = twoWay ? x + 7.0 : x;  // the square the lines go into
        const double y0 = 94.0, y1 = 106.0;
        const double left = twoWay ? x - 14.0 : x - 21.0, right = twoWay ? x + 14.0 : x + 21.0;
        // P and T up into it.
        if (i + 1 < stations) dot(cx - 3.5, 80);
        if (i + 1 < stations) dot(cx + 3.5, 72);
        p.line({{cx - 3.5, 80}, {cx - 3.5, y0}}, "PIPE", 0.35);
        p.line({{cx + 3.5, 72}, {cx + 3.5, y0}}, "PIPE", 0.35);
        // The squares.
        for (double sx = left; sx < right - 1.0; sx += 14.0) p.line({{sx, y0}, {sx + 14, y0}, {sx + 14, y1}, {sx, y1}}, "PIPE", 0.35, 1, true);
        // Position a (left): P to A, B to T.
        const double a0 = left;
        arrowTo(p, {a0 + 3.5, y0}, {a0 + 3.5, y1});
        arrowTo(p, {a0 + 10.5, y1}, {a0 + 10.5, y0});
        // Position b (right): P to B, A to T.
        const double b0 = right - 14.0;
        arrowTo(p, {b0 + 3.5, y0}, {b0 + 10.5, y1});
        arrowTo(p, {b0 + 3.5, y1}, {b0 + 10.5, y0});
        if (!twoWay) {
            // The middle (rest) position.
            const double m0 = x - 7.0, mid = (y0 + y1) / 2.0;
            if (centre == "float") {
                blocked(p, {m0 + 3.5, y0}, 2.5);
                p.line({{m0 + 3.5, y1}, {m0 + 3.5, mid}, {m0 + 10.5, mid}, {m0 + 10.5, y1}}, "PIPE", 0.25);
                p.line({{m0 + 10.5, y0}, {m0 + 10.5, mid}}, "PIPE", 0.25);
            } else if (centre == "tandem") {
                p.line({{m0 + 3.5, y0}, {m0 + 3.5, mid}, {m0 + 10.5, mid}, {m0 + 10.5, y0}}, "PIPE", 0.25);
                blocked(p, {m0 + 3.5, y1}, -2.5);
                blocked(p, {m0 + 10.5, y1}, -2.5);
            } else {
                blocked(p, {m0 + 3.5, y0}, 2.5);
                blocked(p, {m0 + 10.5, y0}, 2.5);
                blocked(p, {m0 + 3.5, y1}, -2.5);
                blocked(p, {m0 + 10.5, y1}, -2.5);
            }
        }
        // Solenoids and springs: both ends for a 4/3, the solenoid at a and the spring at b for a 4/2.
        const std::string n = std::to_string(i + 1);
        springSymbol(p, left - 5.0, left, 100);
        solenoidSymbol(p, left - 10.0, left - 5.0, 100);
        label(left - 7.5, 90, "Y" + n + "a", 1);
        if (twoWay) {
            springSymbol(p, right, right + 6.0, 100);
        } else {
            springSymbol(p, right, right + 5.0, 100);
            solenoidSymbol(p, right + 5.0, right + 10.0, 100);
            label(right + 7.5, 90, "Y" + n + "b", 1);
        }
        label(x, 110, "-V" + n, 1);
        // A and B out of the unit to the consumer.
        dot(cx - 3.5, 117);
        dot(cx + 3.5, 117);
        p.text({cx - 5.0, 112.0}, "A", 2.0, 0.0, 2, 1, "TEXT");
        p.text({cx + 5.0, 112.0}, "B", 2.0, 0.0, 0, 1, "TEXT");
        const double cy = 150.0;
        if (consumer.type == "motor") {
            p.line({{cx - 3.5, y1}, {cx - 3.5, 138}, {x - 8.0, 138}, {x - 8.0, cy}}, "PIPE", 0.35);
            p.line({{cx + 3.5, y1}, {cx + 3.5, 138}, {x + 8.0, 138}, {x + 8.0, cy}}, "PIPE", 0.35);
            p.circle({x, cy + 6.0}, 8.0, "PIPE", false, 0.35);
            p.line({{x - 8.0, cy}, {x - 5.6, cy + 0.3}}, "PIPE", 0.35);
            p.line({{x - 7.4, cy + 6.0}, {x - 4.0, cy + 8.0}, {x - 4.0, cy + 4.0}}, "PIPE", 0.0, 1, true, true);
            p.line({{x + 7.4, cy + 6.0}, {x + 4.0, cy + 8.0}, {x + 4.0, cy + 4.0}}, "PIPE", 0.0, 1, true, true);
        } else {
            // A double-acting cylinder, its rod out to the right.
            const double c0 = x - 16.0, c1 = x + 14.0;
            p.line({{cx - 3.5, y1}, {cx - 3.5, 132}, {c0 + 3.0, 132}, {c0 + 3.0, cy}}, "PIPE", 0.35);
            p.line({{cx + 3.5, y1}, {cx + 3.5, 136}, {c1 - 3.0, 136}, {c1 - 3.0, cy}}, "PIPE", 0.35);
            p.line({{c0, cy}, {c1, cy}, {c1, cy + 10.0}, {c0, cy + 10.0}}, "PIPE", 0.35, 1, true);
            p.line({{c0 + 9.0, cy}, {c0 + 9.0, cy + 10.0}}, "PIPE", 0.5);
            p.line({{c0 + 9.0, cy + 5.0}, {c1 + 12.0, cy + 5.0}}, "PIPE", 0.7);
        }
        if (!consumer.lineA.empty()) p.text({cx - 5.0, 124.0}, consumer.lineA, 2.0, 90.0, 1, 1, "TEXT");
        if (!consumer.lineB.empty()) p.text({cx + 5.5, 124.0}, consumer.lineB, 2.0, 90.0, 1, 1, "TEXT");
        label(x, cy + 23.0, consumer.name, 1);
        label(x, cy + 18.5, consumer.type == "motor" ? "-M" + std::to_string(i + 2) : "-C" + n, 1);
    }
    // The unit's data.
    const std::vector<std::string> data = {
        "M1: " + value("motor") + " kW, 1450 min-1",
        "P1: " + value("pump") + " cm3/rev = " + [&] {
                   std::ostringstream out;
                   out << std::round(flow * 10.0) / 10.0;
                   return out.str();
               }() + " l/min",
        "V0: relief valve set to " + value("pressure") + " bar",
        "Z1: return filter 10 um",
        "Tank " + value("tank") + " l, HLP 46 (ISO VG 46)",
        std::string("Valves ") + (value("valve") == "ng10" ? "NG10 (ISO 4401-05)" : "NG6 (ISO 4401-03)") + ", 24 V DC"};
    for (std::size_t k = 0; k < data.size(); ++k) label(-30, -10.0 - 4.0 * static_cast<double>(k), data[k], 0);
    return onSheet(std::move(p), title, "HYD-1", "Hydraulics", edits);
}

namespace {

// A picture already drawn on paper (mm) put on a sheet of 'format', in the middle above the title block.
Sheet placedSheet(Picture picture, SheetFormat format, Drawing& drawing, const std::string& title, const std::string& number, const std::string& name,
                  double den) {
    double lx = 1e300, ly = 1e300, hx = -1e300, hy = -1e300;
    for (const auto& path : picture.drawn.paths) {
        for (const Point2& q : path.points) lx = std::min(lx, q.x), hx = std::max(hx, q.x), ly = std::min(ly, q.y), hy = std::max(hy, q.y);
    }
    if (lx > hx) lx = ly = 0.0, hx = hy = 10.0;
    Sheet sheet = drawing.sheets.front();
    sheet.annotations.clear();
    sheet.landscape = true;
    sheet.format = format;
    const double width = sheet.size()[0] - 60.0, height = sheet.size()[1] - 20.0 - 72.0;
    const Point2 shift{30.0 + (width - (hx - lx)) / 2.0 - lx, 72.0 + (height - (hy - ly)) / 2.0 - ly};
    for (auto& path : picture.drawn.paths) {
        for (Point2& q : path.points) q = {shift.x + q.x, shift.y + q.y};
    }
    for (auto& t : picture.drawn.texts) t.at = {shift.x + t.at.x, shift.y + t.at.y};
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
    sheet.titleBlock.fields["title"] = title;
    sheet.titleBlock.fields["number"] = number;
    sheet.name = name;
    if (den > 0.0) {
        sheet.scaleNumerator = 1.0;
        sheet.scaleDenominator = den;
    } else {
        sheet.titleBlock.fields["scale"] = "-";
    }
    return sheet;
}

std::string mm(double v) {
    std::ostringstream out;
    out << std::round(v * 10.0) / 10.0;
    return out.str();
}

// A dimension on paper between a and b (level or plumb), its line 'off' out to the left / below.
void dimension(Picture& p, const Point2& a, const Point2& b, double off, const std::string& text) {
    const bool level = std::fabs(a.y - b.y) < 1e-6;
    const Point2 n = level ? Point2{0, -1} : Point2{-1, 0};
    const Point2 da{a.x + n.x * off, a.y + n.y * off}, db{b.x + n.x * off, b.y + n.y * off};
    p.line({{a.x + n.x * 1.0, a.y + n.y * 1.0}, {da.x + n.x * 2.0, da.y + n.y * 2.0}}, "TEXT", 0.18);
    p.line({{b.x + n.x * 1.0, b.y + n.y * 1.0}, {db.x + n.x * 2.0, db.y + n.y * 2.0}}, "TEXT", 0.18);
    p.line({da, db}, "TEXT", 0.18);
    const double l = std::hypot(db.x - da.x, db.y - da.y);
    if (l > 1e-6) {
        const Point2 u{(db.x - da.x) / l, (db.y - da.y) / l}, v{-u.y, u.x};
        for (const auto& [tip, dir] : std::vector<std::pair<Point2, double>>{{da, 1.0}, {db, -1.0}}) {
            const Point2 base{tip.x + u.x * 2.5 * dir, tip.y + u.y * 2.5 * dir};
            p.line({tip, {base.x + v.x * 0.6, base.y + v.y * 0.6}, {base.x - v.x * 0.6, base.y - v.y * 0.6}}, "TEXT", 0.0, 1, true, true);
        }
    }
    const Point2 mid{(da.x + db.x) / 2.0 + (level ? 0.0 : -1.2), (da.y + db.y) / 2.0 + (level ? 1.2 : 0.0)};
    p.text(mid, text, 2.5, level ? 0.0 : 90.0, 1, 0, "TEXT");
}

// Rows of a table on paper from 'top' down, each column its width; the first row the head.
void table(Picture& p, double top, const std::vector<double>& widths, const std::vector<std::vector<std::string>>& rows, double rowHeight = 5.0) {
    double total = 0.0;
    for (const double w : widths) total += w;
    for (std::size_t r = 0; r < rows.size(); ++r) {
        const double y = top - rowHeight * static_cast<double>(r);
        const bool strip = rows[r].size() == 1;  // a heading across the table
        p.line({{0, y}, {total, y}}, "TEXT", r == 0 || r == 1 ? 0.35 : 0.18);
        double x = 0.0;
        for (std::size_t c = 0; c < widths.size(); ++c) {
            if (!strip || c == 0) {
                if (c < rows[r].size()) p.text({x + 1.2, y - rowHeight / 2.0}, rows[r][c], strip ? 2.8 : 2.5, 0.0, 0, 1, "TEXT");
            }
            if (!strip || c == 0) p.line({{x, y}, {x, y - rowHeight}}, "TEXT", 0.18);
            x += widths[c];
        }
        p.line({{total, y}, {total, y - rowHeight}}, "TEXT", 0.18);
    }
    p.line({{0, top - rowHeight * static_cast<double>(rows.size())}, {total, top - rowHeight * static_cast<double>(rows.size())}}, "TEXT", 0.35);
}

}  // namespace

Document panelDrawing(const PanelSpec& panel, const PanelPlan& plan, const std::string& title, const PidEdits& edits) {
    const auto box = pipingFields(PipingKind::PanelEnclosure, panel.enclosure);
    double w = 600.0, h = 800.0;
    for (const PipingField& f : box) {
        if (f.id == "width") w = std::atof(f.value.c_str());
        if (f.id == "height") h = std::atof(f.value.c_str());
    }
    Drawing drawing;
    // The front at the smallest usual scale that takes it on the smallest sheet.
    SheetFormat format = SheetFormat::A0;
    double den = 20.0;
    {
        Sheet probe = drawing.sheets.front();
        probe.landscape = true;
        bool found = false;
        // 1:5 or larger on the smallest sheet that takes it (A1 at most), else 1:10 or 1:20.
        for (const std::vector<double>& dens : {std::vector<double>{1.0, 2.0, 2.5, 5.0}, std::vector<double>{10.0, 20.0}}) {
            for (const SheetFormat f : {SheetFormat::A3, SheetFormat::A2, SheetFormat::A1}) {
                probe.format = f;
                const double width = probe.size()[0] - 60.0 - 80.0, height = probe.size()[1] - 92.0 - 40.0;
                for (const double d : dens) {
                    if (w / d <= width && h / d <= height) {
                        format = f, den = d, found = true;
                        break;
                    }
                }
                if (found) break;
            }
            if (found) break;
        }
    }
    Picture p;
    const auto at = [&](double x, double y) { return Point2{x / den, y / den}; };
    const auto rect = [&](double x0, double y0, double x1, double y1, double width, int kind = 1) {
        p.line({at(x0, y0), at(x1, y0), at(x1, y1), at(x0, y1)}, "PIPE", width, kind, true);
    };
    rect(0, 0, w, h, 0.5);
    rect(20, 20, w - 20, h - 20, 0.18);
    rect(25, 25, w - 25, h - 25, 0.25, 2);
    // The ducts, slotted, their names and fill.
    for (const PanelDuct& d : plan.ducts) {
        rect(d.x0, d.y0, d.x1, d.y1, 0.25);
        const bool level = d.x1 - d.x0 > d.y1 - d.y0;
        const double length = level ? d.x1 - d.x0 : d.y1 - d.y0;
        for (double s = 12.5; s < length - 5.0; s += 25.0) {
            if (level) {
                p.line({at(d.x0 + s, d.y0), at(d.x0 + s, d.y0 + d.width * 0.25)}, "PIPE", 0.13);
                p.line({at(d.x0 + s, d.y1), at(d.x0 + s, d.y1 - d.width * 0.25)}, "PIPE", 0.13);
            } else {
                p.line({at(d.x0, d.y0 + s), at(d.x0 + d.width * 0.25, d.y0 + s)}, "PIPE", 0.13);
                p.line({at(d.x1, d.y0 + s), at(d.x1 - d.width * 0.25, d.y0 + s)}, "PIPE", 0.13);
            }
        }
        const std::string label = d.name + (d.wires > 0 ? "  " + std::to_string(static_cast<int>(std::round(d.fill * 100.0))) + " %" : std::string());
        const Point2 c = at((d.x0 + d.x1) / 2.0, (d.y0 + d.y1) / 2.0);
        p.text(c, label, std::min(2.5, d.width / den * 0.6), level ? 0.0 : 90.0, 1, 1, "TEXT");
    }
    // The rails and devices.
    if (!plan.ducts.empty()) {
        const double railLeft = plan.ducts.front().x0 + 5.0;
        for (const double y : plan.railY) rect(railLeft, y - 17.5, railLeft + plan.railLength, y + 17.5, 0.18);
    }
    std::map<std::string, std::pair<double, double>> strips;  // a terminal strip's left and right
    std::map<std::string, double> stripY;
    for (const PanelPlace& place : plan.places) {
        rect(place.left, place.middle - place.height / 2.0, place.left + place.width, place.middle + place.height / 2.0, 0.35);
        if (place.device.rfind("terminal", 0) == 0 || place.device == "end_stop") {
            const std::string strip = place.tag.substr(0, place.tag.rfind(':') == std::string::npos ? place.tag.size() : place.tag.rfind(':'));
            auto [it, fresh] = strips.emplace(strip, std::make_pair(place.left, place.left + place.width));
            if (!fresh) it->second = {std::min(it->second.first, place.left), std::max(it->second.second, place.left + place.width)};
            stripY[strip] = place.middle + place.height / 2.0;
            continue;
        }
        const double paperWidth = place.width / den;
        p.text(at(place.left + place.width / 2.0, place.middle), place.tag, std::min(2.5, std::max(1.2, paperWidth > 9.0 ? 2.5 : paperWidth * 0.7)),
               paperWidth > 9.0 ? 0.0 : 90.0, 1, 1, "TEXT");
    }
    for (const auto& [strip, span] : strips) {
        const Point2 a = at(span.first, stripY[strip] + 3.0 * den / den), b = at(span.second, stripY[strip]);
        p.text({(a.x + b.x) / 2.0, b.y + 1.5}, strip, 2.5, 0.0, 1, 0, "TEXT");
    }
    // Dimensioned: its width and height, each rail's middle from its bottom.
    dimension(p, at(0, 0), at(w, 0), 10.0, mm(w));
    dimension(p, at(0, 0), at(0, h), 10.0, mm(h));
    for (const double y : plan.railY) {
        const Point2 e = at(w, y);
        p.line({{e.x + 1.0, e.y}, {e.x + 12.0, e.y}}, "TEXT", 0.18);
        p.text({e.x + 13.0, e.y}, mm(y), 2.5, 0.0, 0, 1, "TEXT");
    }
    {
        const Point2 e = at(w, 0);
        p.line({{e.x + 1.0, e.y}, {e.x + 12.0, e.y}}, "TEXT", 0.18);
        p.text({e.x + 13.0, e.y}, "0", 2.5, 0.0, 0, 1, "TEXT");
    }
    std::string enclosure = pipingDesignation(PipingKind::PanelEnclosure, panel.enclosure);
    p.text({0.0, -22.0}, enclosure, 2.5, 0.0, 0, 1, "TEXT");
    if (!plan.ducts.empty()) {
        p.text({0.0, -26.5},
               "Ducts " + mm(plan.ducts.front().width) + " x " + mm(plan.ducts.front().depth) + " (fill: wires' section over the duct's, 70 % at most); rails TS 35 x 7.5, L = " +
                   mm(plan.railLength),
               2.5, 0.0, 0, 1, "TEXT");
    }
    drawing.sheets = {placedSheet(std::move(p), format, drawing, title, "PANEL-1", "Front", den)};
    // The wire list, a sheet each 34 wires.
    std::vector<std::vector<std::string>> rows;
    for (const PanelWireRun& run : plan.wires) {
        std::string ducts;
        for (const std::string& d : run.ducts) ducts += (ducts.empty() ? "" : " - ") + d;
        rows.push_back({std::to_string(run.number), run.wire.from, run.wire.to, run.wire.section, run.wire.color, mm(run.length), ducts});
    }
    // The terminal strips: each terminal, the wires on its upper and lower clamp.
    std::vector<std::vector<std::string>> terminals;
    for (const auto& [strip, span] : strips) {
        terminals.push_back({"Terminal strip " + strip});
        for (const PanelPlace& place : plan.places) {
            if (place.device.rfind("terminal", 0) != 0) continue;
            if (place.tag.substr(0, place.tag.rfind(':') == std::string::npos ? place.tag.size() : place.tag.rfind(':')) != strip) continue;
            std::string upper, lower;
            for (const PanelWireRun& run : plan.wires) {
                for (const bool fromEnd : {true, false}) {
                    const std::string& end = fromEnd ? run.wire.from : run.wire.to;
                    const std::string& other = fromEnd ? run.wire.to : run.wire.from;
                    if (end != place.tag && end.rfind(place.tag + ":", 0) != 0) continue;
                    const std::string clamp = end.size() > place.tag.size() ? end.substr(place.tag.size() + 1) : "1";
                    std::string& to = (clamp.empty() || (std::isdigit(static_cast<unsigned char>(clamp.back())) && (clamp.back() - '0') % 2 == 0)) ? lower : upper;
                    to += (to.empty() ? "" : ", ") + std::to_string(run.number) + " > " + other;
                }
            }
            std::string type = place.name;
            if (type.size() > 1 && type.back() == ')' && type.rfind(" (") != std::string::npos) type = type.substr(0, type.rfind(" ("));
            if (type.size() > 32) type = type.substr(0, 30) + "..";
            terminals.push_back({place.tag, type, upper, lower});
        }
    }
    const std::vector<double> listWidths = {12, 45, 45, 14, 16, 20, 60};
    const std::vector<std::string> listHead = {"No.", "From", "To", "mm2", "Colour", "Length", "Ducts"};
    const std::vector<double> stripWidths = {30, 62, 70, 70};
    const std::vector<std::string> stripHead = {"Terminal", "Type", "Upper clamp (wire > to)", "Lower clamp (wire > to)"};
    int number = 1;
    const auto sheets = [&](const std::vector<std::vector<std::string>>& all, const std::vector<double>& widths, const std::vector<std::string>& head,
                            const std::string& name) {
        for (std::size_t from = 0; from < all.size() || (from == 0 && all.empty()); from += 34) {
            std::vector<std::vector<std::string>> part = {head};
            for (std::size_t i = from; i < std::min(all.size(), from + 34); ++i) part.push_back(all[i]);
            Picture t;
            t.text({0, 6}, name + (all.size() > 34 ? " (" + std::to_string(from / 34 + 1) + ")" : std::string()), 3.5, 0.0, 0, 0, "TEXT");
            table(t, 0.0, widths, part);
            drawing.sheets.push_back(placedSheet(std::move(t), SheetFormat::A3, drawing, title, "PANEL-" + std::to_string(++number), name, 0.0));
            if (all.empty()) break;
        }
    };
    sheets(rows, listWidths, listHead, "Wire list " + panel.name);
    if (!terminals.empty()) sheets(terminals, stripWidths, stripHead, "Terminal strips " + panel.name);
    for (Sheet& sheet : drawing.sheets) {
        for (const auto& [key, value] : edits.titleBlock) sheet.titleBlock.fields[key] = value;
        sheet.titleBlock.fields["title"] = title;
    }
    Document document(DocumentType::Drawing, title);
    document.setDrawing(std::move(drawing));
    return document;
}

}  // namespace ctrl3d::core::piping

namespace ctrl3d::core::motion {

namespace {



double slotWidth(ElementType t) {
    switch (t) {
        case ElementType::Motor: return 34;
        case ElementType::Coupling: return 22;
        case ElementType::Brake: return 22;
        case ElementType::Gearbox: return 50;
        case ElementType::Screw: return 72;
        case ElementType::Rack: return 52;
        case ElementType::Belt: return 64;
        case ElementType::Winder: return 50;
        case ElementType::Roll: return 40;
        case ElementType::RotaryLoad: return 30;
        case ElementType::LinearLoad: return 36;
    }
    return 30;
}

std::string decimal(double v, int places) {
    char b[32];
    std::snprintf(b, sizeof b, "%.*f", places, v);
    std::string s = b;
    for (char& c : s) {
        if (c == '.') c = ',';
    }
    return s;
}
std::string value(double v) {
    const double a = std::fabs(v);
    return decimal(v, a >= 100.0 ? 0 : a >= 10.0 ? 1 : 2);
}

// The ground under something: a line and its hatch.
void ground(piping::Picture& p, double x0, double x1, double y) {
    p.line({{x0, y}, {x1, y}}, "PIPE", 0.35);
    for (double x = x0 + 1.5; x <= x1; x += 3.0) p.line({{x, y}, {x - 2.0, y - 2.5}}, "PIPE", 0.18);
}
void shaft(piping::Picture& p, double x0, double x1, double y) { p.line({{x0, y}, {x1, y}}, "PIPE", 0.7); }
void arrowBoth(piping::Picture& p, double x0, double x1, double y) {
    p.line({{x0 + 2.0, y}, {x1 - 2.0, y}}, "PIPE", 0.25);
    p.line({{x0, y}, {x0 + 2.2, y + 0.9}, {x0 + 2.2, y - 0.9}}, "PIPE", 0.0, 1, true, true);
    p.line({{x1, y}, {x1 - 2.2, y + 0.9}, {x1 - 2.2, y - 0.9}}, "PIPE", 0.0, 1, true, true);
}
void bearing(piping::Picture& p, double x, double y) {
    for (const double s : {1.0, -1.0}) {
        p.line({{x - 1.5, y + s * 2.0}, {x + 1.5, y + s * 2.0}}, "PIPE", 0.25);
        p.line({{x - 1.5, y + s * 3.2}, {x + 1.5, y + s * 3.2}}, "PIPE", 0.25);
    }
}

// The symbol of an element in its slot from x on a shaft at y; where its output leaves.
double symbol(piping::Picture& p, const Element& e, double x, double y) {
    const double w = slotWidth(e.type), mid = x + w / 2.0;
    switch (e.type) {
        case ElementType::Motor: {
            p.circle({x + 12.0, y}, 9.0, "PIPE", false, 0.5);
            p.text({x + 12.0, y}, e.kind == "servo" ? "M~" : e.kind == "stepper" ? "MS" : e.kind == "dc" ? "M=" : "M", 3.5, 0.0, 1, 1, "TEXT");
            if (e.kind == "servo") p.line({{x + 3.0, y + 9.0}, {x + 3.0, y + 12.0}, {x + 21.0, y + 12.0}, {x + 21.0, y + 9.0}}, "PIPE", 0.25);
            p.line({{x + 12.0, y - 9.0}, {x + 12.0, y - 12.0}}, "PIPE", 0.35);
            ground(p, x + 3.0, x + 21.0, y - 12.0);
            shaft(p, x + 21.0, x + w, y);
            return x + w;
        }
        case ElementType::Coupling: {
            shaft(p, x, mid - 2.0, y);
            shaft(p, mid + 2.0, x + w, y);
            if (e.kind == "rigid") {
                p.line({{mid - 2.0, y - 6.0}, {mid - 2.0, y + 6.0}}, "PIPE", 0.7);
                p.line({{mid + 2.0, y - 6.0}, {mid + 2.0, y + 6.0}}, "PIPE", 0.7);
                p.line({{mid - 2.0, y + 4.0}, {mid + 2.0, y + 4.0}}, "PIPE", 0.25);
                p.line({{mid - 2.0, y - 4.0}, {mid + 2.0, y - 4.0}}, "PIPE", 0.25);
            } else if (e.kind == "slip") {
                p.line({{mid - 2.0, y - 6.0}, {mid - 2.0, y + 6.0}}, "PIPE", 0.7);
                p.line({{mid + 2.0, y - 6.0}, {mid + 2.0, y + 6.0}}, "PIPE", 0.7);
                p.line({{mid - 0.6, y - 5.0}, {mid - 0.6, y + 5.0}}, "PIPE", 0.25);
                p.line({{mid + 0.6, y - 5.0}, {mid + 0.6, y + 5.0}}, "PIPE", 0.25);
            } else {
                p.line({{mid - 3.0, y - 6.0}, {mid - 3.0, y + 6.0}}, "PIPE", 0.7);
                p.line({{mid + 3.0, y - 6.0}, {mid + 3.0, y + 6.0}}, "PIPE", 0.7);
                p.line({{mid - 3.0, y}, {mid - 2.0, y + 2.5}, {mid - 1.0, y - 2.5}, {mid, y + 2.5}, {mid + 1.0, y - 2.5}, {mid + 2.0, y + 2.5}, {mid + 3.0, y}},
                       "PIPE", 0.25);
            }
            return x + w;
        }
        case ElementType::Brake: {
            shaft(p, x, x + w, y);
            p.line({{mid - 1.0, y - 7.0}, {mid - 1.0, y + 7.0}}, "PIPE", 0.7);
            for (const double s : {1.0, -1.0}) {
                p.line({{mid + 1.0, y + s * 3.0}, {mid + 4.0, y + s * 3.0}, {mid + 4.0, y + s * 7.0}, {mid + 1.0, y + s * 7.0}}, "PIPE", 0.35, 1, true);
            }
            return x + w;
        }
        case ElementType::Gearbox: {
            const double h0 = x + 7.0, h1 = x + w - 7.0;
            shaft(p, x, h0 + 9.0, y);
            p.line({{h0, y - 15.0}, {h1, y - 15.0}, {h1, y + 15.0}, {h0, y + 15.0}}, "PIPE", 0.35, 1, true);
            bearing(p, h0, y);
            bearing(p, h1, y);
            const double c = (h0 + h1) / 2.0;
            if (e.kind == "planetary") {
                p.line({{c - 9.0, y - 5.0}, {c - 5.0, y - 5.0}, {c - 5.0, y + 5.0}, {c - 9.0, y + 5.0}}, "PIPE", 0.35, 1, true);
                for (const double s : {1.0, -1.0}) {
                    p.line({{c - 3.0, y + s * 6.0}, {c + 3.0, y + s * 6.0}, {c + 3.0, y + s * 11.0}, {c - 3.0, y + s * 11.0}}, "PIPE", 0.35, 1, true);
                    p.line({{c - 5.0, y + s * 12.5}, {c + 5.0, y + s * 12.5}}, "PIPE", 0.7);
                    p.line({{c, y + s * 12.5}, {c, y + s * 15.0}}, "PIPE", 0.25);
                    p.line({{c + 3.0, y + s * 8.5}, {c + 8.0, y + s * 8.5}}, "PIPE", 0.25);
                }
                p.line({{c + 8.0, y - 8.5}, {c + 8.0, y + 8.5}}, "PIPE", 0.35);
                shaft(p, c + 8.0, x + w, y);
            } else if (e.kind == "worm") {
                p.circle({c + 3.0, y}, 7.0, "PIPE", false, 0.35);
                p.line({{c - 8.0, y + 7.0}, {c + 8.0, y + 7.0}, {c + 8.0, y + 10.5}, {c - 8.0, y + 10.5}}, "PIPE", 0.35, 1, true);
                for (double k = c - 6.0; k <= c + 6.0; k += 3.0) p.line({{k, y + 7.0}, {k + 1.5, y + 10.5}}, "PIPE", 0.18);
                shaft(p, c + 3.0, x + w, y);
            } else if (e.kind == "bevel") {
                p.line({{c - 6.0, y - 8.0}, {c - 2.0, y - 4.0}, {c - 2.0, y + 4.0}, {c - 6.0, y + 8.0}}, "PIPE", 0.35, 1, true);
                p.line({{c - 1.0, y + 5.0}, {c + 3.0, y + 1.0}, {c + 7.0, y + 1.0}, {c + 11.0, y + 5.0}}, "PIPE", 0.35, 1, true);
                p.line({{c + 4.0, y + 1.0}, {c + 4.0, y}}, "PIPE", 0.35);
                shaft(p, c + 4.0, x + w, y);
            } else if (e.kind == "belt" || e.kind == "chain") {
                p.circle({c - 5.0, y}, 3.5, "PIPE", false, 0.35);
                p.circle({c + 5.0, y}, 6.0, "PIPE", false, 0.35);
                p.line({{c - 5.0, y + 3.5}, {c + 5.0, y + 6.0}}, "PIPE", 0.25, e.kind == "chain" ? 2 : 1);
                p.line({{c - 5.0, y - 3.5}, {c + 5.0, y - 6.0}}, "PIPE", 0.25, e.kind == "chain" ? 2 : 1);
                shaft(p, c + 5.0, x + w, y);
            } else {
                // Spur or helical: two stages on a middle shaft.
                p.line({{c - 9.0, y - 3.0}, {c - 5.0, y - 3.0}, {c - 5.0, y + 3.0}, {c - 9.0, y + 3.0}}, "PIPE", 0.35, 1, true);
                p.line({{c - 9.0, y + 3.0}, {c - 5.0, y + 3.0}, {c - 5.0, y + 11.0}, {c - 9.0, y + 11.0}}, "PIPE", 0.35, 1, true);
                p.line({{c + 3.0, y + 5.0}, {c + 7.0, y + 5.0}, {c + 7.0, y + 11.0}, {c + 3.0, y + 11.0}}, "PIPE", 0.35, 1, true);
                p.line({{c + 3.0, y - 5.0}, {c + 7.0, y - 5.0}, {c + 7.0, y + 5.0}, {c + 3.0, y + 5.0}}, "PIPE", 0.35, 1, true);
                p.line({{c - 7.0, y + 8.0}, {c + 5.0, y + 8.0}}, "PIPE", 0.5);
                if (e.kind == "helical") {
                    p.line({{c - 8.5, y + 3.5}, {c - 5.5, y + 10.5}}, "PIPE", 0.18);
                    p.line({{c + 3.5, y - 4.5}, {c + 6.5, y + 4.5}}, "PIPE", 0.18);
                }
                shaft(p, c + 5.0, x + w, y);
            }
            return x + w;
        }
        case ElementType::Screw: {
            shaft(p, x, x + 8.0, y);
            bearing(p, x + 5.0, y);
            p.line({{x + 8.0, y + 1.6}, {x + w - 6.0, y + 1.6}}, "PIPE", 0.35);
            p.line({{x + 8.0, y - 1.6}, {x + w - 6.0, y - 1.6}}, "PIPE", 0.35);
            for (double k = x + 9.0; k < x + w - 7.0; k += 2.5) p.line({{k, y - 1.6}, {k + 1.5, y + 1.6}}, "PIPE", 0.18);
            bearing(p, x + w - 5.0, y);
            const double n0 = mid - 7.0, n1 = mid + 7.0;
            p.line({{n0, y - 5.0}, {n1, y - 5.0}, {n1, y + 5.0}, {n0, y + 5.0}}, "PIPE", 0.5, 1, true);
            p.line({{mid, y + 5.0}, {mid, y + 10.0}}, "PIPE", 0.35);
            arrowBoth(p, mid - 12.0, mid + 12.0, y + 12.5);
            return x + w;  // the linear output: from the nut
        }
        case ElementType::Rack: {
            shaft(p, x, mid, y);
            p.circle({mid, y}, 7.0, "PIPE", false, 0.35);
            p.line({{x + 4.0, y - 8.0}, {x + w - 2.0, y - 8.0}}, "PIPE", 0.5);
            for (double k = x + 5.0; k < x + w - 2.0; k += 2.5) p.line({{k, y - 8.0}, {k, y - 10.0}}, "PIPE", 0.18);
            arrowBoth(p, x + 8.0, x + w - 6.0, y - 13.0);
            return x + w;
        }
        case ElementType::Belt: {
            shaft(p, x, x + 14.0, y);
            p.circle({x + 14.0, y}, 5.0, "PIPE", false, 0.35);
            p.circle({x + w - 8.0, y}, 5.0, "PIPE", false, 0.35);
            p.line({{x + 14.0, y + 5.0}, {x + w - 8.0, y + 5.0}}, "PIPE", 0.35);
            p.line({{x + 14.0, y - 5.0}, {x + w - 8.0, y - 5.0}}, "PIPE", 0.35);
            p.line({{mid - 6.0, y + 5.0}, {mid + 6.0, y + 5.0}, {mid + 6.0, y + 9.0}, {mid - 6.0, y + 9.0}}, "PIPE", 0.5, 1, true);
            arrowBoth(p, mid - 12.0, mid + 12.0, y + 12.0);
            return x + w;
        }
        case ElementType::Winder: {
            shaft(p, x, mid, y);
            p.circle({mid + 6.0, y}, 14.0, "PIPE", false, 0.5);
            p.circle({mid + 6.0, y}, 3.5, "PIPE", false, 0.25);
            const bool unwind = e.kind == "unwinding";
            p.line({{mid + 6.0, y + 14.0}, {x + w + 14.0, y + 14.0}}, "PIPE", 0.25);
            const double ax = x + w + 8.0;
            if (unwind) p.line({{ax + 4.0, y + 14.0}, {ax + 1.8, y + 14.9}, {ax + 1.8, y + 13.1}}, "PIPE", 0.0, 1, true, true);
            else p.line({{ax - 2.0, y + 14.0}, {ax + 0.2, y + 14.9}, {ax + 0.2, y + 13.1}}, "PIPE", 0.0, 1, true, true);
            return x + w;
        }
        case ElementType::Roll: {
            shaft(p, x, mid, y);
            p.circle({mid + 4.0, y}, 9.0, "PIPE", false, 0.5);
            p.line({{x - 2.0, y + 9.0}, {x + w + 6.0, y + 9.0}}, "PIPE", 0.25);
            return x + w;
        }
        case ElementType::RotaryLoad: {
            shaft(p, x, mid - 4.0, y);
            p.line({{mid - 4.0, y - 10.0}, {mid + 4.0, y - 10.0}, {mid + 4.0, y + 10.0}, {mid - 4.0, y + 10.0}}, "PIPE", 0.5, 1, true);
            p.line({{mid - 4.0, y - 10.0}, {mid + 4.0, y + 10.0}}, "PIPE", 0.18);
            return x + w;
        }
        case ElementType::LinearLoad: {
            // The carriage the linear axis drives: a mass on the ground (its slope as written).
            p.line({{x, y}, {x + 6.0, y}}, "PIPE", 0.25, 2);
            p.line({{x + 6.0, y - 6.0}, {x + w - 4.0, y - 6.0}, {x + w - 4.0, y + 6.0}, {x + 6.0, y + 6.0}}, "PIPE", 0.5, 1, true);
            p.text({x + w / 2.0 + 1.0, y}, "m", 3.0, 0.0, 1, 1, "TEXT");
            if (e.param("angle") > 45.0) {
                // A lift: hung, its weight down.
                p.line({{x + w / 2.0 + 1.0, y - 6.0}, {x + w / 2.0 + 1.0, y - 12.0}}, "PIPE", 0.25);
                p.line({{x + w / 2.0 + 1.0, y - 14.0}, {x + w / 2.0 + 0.1, y - 11.8}, {x + w / 2.0 + 1.9, y - 11.8}}, "PIPE", 0.0, 1, true, true);
            } else {
                ground(p, x + 4.0, x + w - 2.0, y - 6.0);
            }
            return x + w;
        }
    }
    return x + w;
}

// Its main value under its tag.
std::string mainValue(const Element& e) {
    switch (e.type) {
        case ElementType::Motor: return value(e.param("P")) + " kW, " + value(e.param("nN")) + " min-1";
        case ElementType::Coupling: return e.kind.empty() ? "" : e.kind;
        case ElementType::Brake: return value(e.param("Mb")) + " Nm";
        case ElementType::Gearbox: return "i = " + value(e.param("i"));
        case ElementType::Screw: return "P = " + value(e.param("lead")) + " mm";
        case ElementType::Rack:
        case ElementType::Belt: return "d = " + value(e.param("d")) + " mm";
        case ElementType::Winder: return "D " + value(e.param("D")) + ", T " + value(e.param("T")) + " N";
        case ElementType::Roll: return "D " + value(e.param("D")) + " mm";
        case ElementType::RotaryLoad: return value(e.param("M")) + " Nm";
        case ElementType::LinearLoad: return value(e.param("m")) + " kg";
    }
    return "";
}

std::string stateText(const AxisState& s) {
    if (s.linear) return value(s.speed) + " m/s, " + value(s.load) + " N";
    return value(s.speed) + " min-1, " + value(s.load) + " Nm";
}

}  // namespace

Document schematic(const Model& model, const Result& result, const std::string& title) {
    piping::Picture p;
    std::map<std::string, std::vector<std::size_t>> children;
    std::vector<std::size_t> roots;
    for (std::size_t i = 0; i < model.elements.size(); ++i) {
        if (model.elements[i].type == ElementType::Motor || model.elements[i].from.empty()) roots.push_back(i);
        else children[model.elements[i].from].push_back(i);
    }
    int rows = 0;
    std::set<std::size_t> drawn;
    // Each element in its slot; its first follower on along the row, the others each on a row below.
    std::function<void(std::size_t, double, int)> place = [&](std::size_t i, double x, int row) {
        if (!drawn.insert(i).second) return;
        const Element& e = model.elements[i];
        const double y = -60.0 * row;
        const double end = symbol(p, e, x, y);
        const double mid = x + slotWidth(e.type) / 2.0;
        p.text({mid, y - 21.0}, e.tag, 3.0, 0.0, 1, 1, "TEXT");
        const std::string main = mainValue(e);
        if (!main.empty()) p.text({mid, y - 25.5}, main, 2.2, 0.0, 1, 1, "TEXT");
        if (const ElementResult* r = result.of(e.tag)) {
            if (e.type != ElementType::Coupling && e.type != ElementType::Brake) {
                p.text({mid, y - 29.5}, stateText(e.type == ElementType::LinearLoad || e.type == ElementType::RotaryLoad ? r->in : r->out), 2.2, 0.0, 1, 1, "TEXT");
            }
            if (!r->warnings.empty()) p.text({mid, y + 22.0}, "!", 4.0, 0.0, 1, 1, "TEXT");
        }
        const auto& next = children[e.tag];
        for (std::size_t k = 0; k < next.size(); ++k) {
            if (k == 0) {
                place(next[k], end, row);
                continue;
            }
            const int below = ++rows;
            const double y2 = -60.0 * below;
            // The branch: down from the output, then on along its own row.
            p.line({{end - 3.0, y}, {end - 3.0, y2}, {end, y2}}, "PIPE", 0.7);
            p.circle({end - 3.0, y}, 0.9, "PIPE", true);
            place(next[k], end, below);
        }
    };
    for (const std::size_t root : roots) {
        place(root, 0.0, rows);
        ++rows;
    }
    // Its warnings under it.
    double y = -60.0 * rows - 6.0;
    for (const std::string& w : result.problems) p.text({0.0, y -= 4.0}, "! " + w, 2.5, 0.0, 0, 1, "TEXT");
    for (const std::string& w : result.warnings) p.text({0.0, y -= 4.0}, "! " + w, 2.5, 0.0, 0, 1, "TEXT");
    return piping::onSheet(std::move(p), title, "MOT-1", "Motion", piping::PidEdits{});
}

}  // namespace ctrl3d::core::motion
