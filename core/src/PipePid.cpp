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
    } else if (e.kind == "vessel") {
        // Upright, with dished ends.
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
    } else if (e.kind == "filter") {
        p.line({{c.x - r, c.y - r * 0.7}, {c.x + r, c.y - r * 0.7}, {c.x + r, c.y + r * 0.7}, {c.x - r, c.y + r * 0.7}}, "PIPE", 0.5, 1, true);
        p.line({{c.x - r, c.y - r * 0.7}, {c.x + r, c.y + r * 0.7}}, "PIPE", 0.25, 2);
    } else {
        p.line({{c.x - r, c.y - r * 0.7}, {c.x + r, c.y - r * 0.7}, {c.x + r, c.y + r * 0.7}, {c.x - r, c.y + r * 0.7}}, "PIPE", 0.5, 1, true);
    }
    const double under = e.kind == "vessel" ? 14.5 : r + 3.0;
    p.text({c.x, c.y - under}, e.name, 2.2, 0.0, 1, 2, "TEXT");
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
        out << "instrument|" << i.tag << "|" << i.route << "|" << i.run << "|" << num(i.at) << "|" << i.location << "|" << (i.online ? 1 : 0) << "\n";
    }
    for (const PidControlValve& v : edits.valves) out << "valve|" << v.tag << "|" << v.route << "|" << v.run << "|" << num(v.at) << "|" << v.fail << "\n";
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
            edits.instruments.push_back({f[1], f[2], std::atoi(f[3].c_str()), std::atof(f[4].c_str()), f[5], f[6] != "0"});
        } else if (f[0] == "valve" && f.size() >= 6) {
            edits.valves.push_back({f[1], f[2], std::atoi(f[3].c_str()), std::atof(f[4].c_str()), f[5]});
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
                    centres[v.tag] = {pictures.size() - 1, controlValveSymbol(picture, at, along, v.tag, v.fail)};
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
    const auto legend = [&](Picture& p) {
        const double top = 58.0;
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
    };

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

}  // namespace ctrl3d::core::piping
