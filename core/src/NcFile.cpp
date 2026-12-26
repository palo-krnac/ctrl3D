#include "ctrl3d/core/NcFile.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <map>
#include <sstream>

namespace ctrl3d::core {

namespace {

constexpr double kPi = 3.14159265358979323846;

std::string number(double value, int width = 10, int decimals = 2) {
    char out[64];
    std::snprintf(out, sizeof out, "%*.*f", width, decimals, std::fabs(value) < 0.5 * std::pow(10.0, -decimals) ? 0.0 : value);
    return out;
}
// One line of a text field: these files are plain ASCII.
std::string plain(const std::string& text) {
    std::string out;
    for (const char c : text)
        if (static_cast<unsigned char>(c) >= 32 && static_cast<unsigned char>(c) < 127) out += c;
    return out;
}
std::string trimmed(const std::string& line) {
    const auto a = line.find_first_not_of(" \t\r"), b = line.find_last_not_of(" \t\r");
    return a == std::string::npos ? std::string() : line.substr(a, b - a + 1);
}

// The area a contour holds, its arcs too.
double areaOf(const std::vector<NcPoint>& p) {
    double sum = 0.0, bulge = 0.0;
    for (std::size_t i = 0; i < p.size(); ++i) {
        const NcPoint &a = p[i], &b = p[(i + 1) % p.size()];
        sum += (a.x * b.y - b.x * a.y) / 2.0;
        if (a.r != 0.0) {
            const double r = std::fabs(a.r), c = std::min(std::hypot(b.x - a.x, b.y - a.y), 2.0 * r);
            const double half = std::asin(c / 2.0 / r);
            bulge += (a.r > 0.0 ? 1.0 : -1.0) * r * r * (half - std::sin(half) * std::cos(half));
        }
    }
    return std::fabs(sum) + bulge;
}

}  // namespace

std::string ncText(const NcPiece& p) {
    std::string out = "ST\n** ctrl3CAD\n";
    const auto line = [&](const std::string& text) { out += "  " + (text.empty() ? std::string("-") : text) + "\n"; };
    line(plain(p.order));
    line(plain(p.drawing));
    line("1");                                   // the phase
    line(plain(p.name));
    line(plain(p.grade));
    line(std::to_string(p.quantity));
    line(plain(p.profile));
    line(p.code);
    line(number(p.length) + "," + number(p.length));   // and the length to saw
    for (const double each : {p.height, p.width, p.flange, p.web, p.radius}) line(number(each));
    line(number(p.mass, 10, 3));
    line(number(p.surface, 10, 3));
    for (int i = 0; i < 4; ++i) line(number(0.0, 10, 3));   // slanted ends are in the contours
    line(plain(p.remark));
    for (int i = 0; i < 3; ++i) line("");
    if (!p.holes.empty()) {
        out += "BO\n";
        for (const NcHole& h : p.holes) out += std::string("  ") + h.face + number(h.x) + (h.face == 'v' || h.face == 'h' ? "u" : "s") + number(h.y) + number(h.d) + number(0.0) + "\n";
    }
    for (const NcContour& c : p.contours) {
        if (c.points.empty()) continue;
        out += c.inner ? "IK\n" : "AK\n";
        for (std::size_t i = 0; i <= c.points.size(); ++i) {
            const NcPoint& at = c.points[i % c.points.size()];
            const char mark = c.face == 'v' || c.face == 'h' ? 'u' : 's';
            out += (i == 0 ? std::string("  ") + c.face : std::string("   ")) + number(at.x) + (i == 0 ? std::string(1, mark) : std::string(" ")) + number(at.y) + number(i < c.points.size() ? at.r : 0.0) + "\n";
        }
    }
    out += "EN\n";
    return out;
}

std::optional<NcPiece> ncFrom(const std::string& text, std::string* error) {
    const auto refuse = [&](const std::string& why) -> std::optional<NcPiece> {
        if (error != nullptr) *error = why;
        return std::nullopt;
    };
    std::istringstream in(text);
    std::string raw;
    NcPiece p;
    std::vector<std::string> head;
    std::string block;
    NcContour contour;
    bool ended = false;
    int at = 0;
    const auto close = [&] {
        if ((block == "AK" || block == "IK") && !contour.points.empty()) {
            // The first point is written again at the end.
            if (contour.points.size() > 1 && std::hypot(contour.points.front().x - contour.points.back().x, contour.points.front().y - contour.points.back().y) < 0.006) contour.points.pop_back();
            contour.inner = block == "IK";
            p.contours.push_back(contour);
        }
        contour = {};
    };
    while (std::getline(in, raw)) {
        ++at;
        if (raw.rfind("**", 0) == 0 || trimmed(raw).empty()) continue;
        if (raw[0] != ' ' && raw[0] != '\t') {
            close();
            block = trimmed(raw).substr(0, 2);
            if (block == "EN") {
                ended = true;
                break;
            }
            continue;
        }
        if (block == "ST") {
            head.push_back(trimmed(raw));
            continue;
        }
        if (block != "BO" && block != "AK" && block != "IK") continue;   // marks, text, bends...
        std::string rest = trimmed(raw);
        char face = 0;
        if (std::isalpha(static_cast<unsigned char>(rest[0]))) face = rest[0], rest.erase(0, 1);
        for (char& c : rest)
            if (std::isalpha(static_cast<unsigned char>(c))) c = ' ';
        std::istringstream values(rest);
        double x = 0.0, y = 0.0, third = 0.0;
        if (!(values >> x >> y)) return refuse("line " + std::to_string(at) + " has no two numbers");
        values >> third;
        if (block == "BO") {
            if (face == 0) return refuse("line " + std::to_string(at) + " names no face");
            p.holes.push_back({face, x, y, third});
        } else {
            if (face != 0) {
                if (!contour.points.empty() && contour.face != face) close();
                contour.face = face;
            }
            contour.points.push_back({x, y, third});
        }
    }
    if (head.size() < 16) return refuse("it has no whole ST block");
    if (!ended) return refuse("it has no EN line");
    const auto value = [&](std::size_t i) { return std::strtod(head[i].c_str(), nullptr); };
    const auto word = [&](std::size_t i) { return head[i] == "-" ? std::string() : head[i]; };
    p.order = word(0), p.drawing = word(1), p.name = word(3), p.grade = word(4), p.profile = word(6), p.code = word(7);
    p.quantity = static_cast<int>(value(5));
    p.length = value(8), p.height = value(9), p.width = value(10), p.flange = value(11), p.web = value(12), p.radius = value(13), p.mass = value(14), p.surface = value(15);
    if (head.size() > 20) p.remark = word(20);
    if (p.length <= 0.0) return refuse("its length is not over 0");
    return p;
}

double ncWeight(const NcPiece& p) {
    const auto off = [&](char face, double full, double thick) {
        double gone = 0.0;
        for (const NcContour& c : p.contours) {
            if (c.face != face) continue;
            gone += c.inner ? areaOf(c.points) : full - areaOf(c.points);
        }
        for (const NcHole& h : p.holes)
            if (h.face == face) gone += kPi / 4.0 * h.d * h.d;
        return gone * thick * 7.85e-6;
    };
    if (p.code == "B") return (p.length * p.height * p.web * 7.85e-6) - off('v', p.length * p.height, p.web);
    double out = p.mass * p.length / 1000.0;
    if (p.code == "M") return out - off('v', p.length * p.height, p.web) - off('h', p.length * p.height, p.web) - off('o', p.length * p.width, p.web) - off('u', p.length * p.width, p.web);
    out -= off('v', p.length * p.height, p.web) + off('u', p.length * p.width, p.flange);
    return p.code == "L" ? out : out - off('o', p.length * p.width, p.flange);
}

std::optional<std::pair<ToolboxKind, std::string>> profileOfSketch(const Sketch& sketch) {
    // By how many lines, arcs and circles it has and where the first ones lie.
    const auto keyOf = [](const Sketch& s) {
        std::string key = std::to_string(s.lines.size()) + " " + std::to_string(s.arcs.size()) + " " + std::to_string(s.circles.size());
        char part[96];
        const auto point = [&](const Point2& p) {
            std::snprintf(part, sizeof part, " %.3f %.3f", p.x + 0.0, p.y + 0.0);
            key += part;
        };
        for (std::size_t i = 0; i < std::min<std::size_t>(s.lines.size(), 3); ++i) point(s.lines[i].a), point(s.lines[i].b);
        if (!s.lines.empty()) point(s.lines.back().a), point(s.lines[s.lines.size() / 2].a);
        for (const SketchArc& each : s.arcs) point(each.center), point(each.a);
        for (const SketchCircle& each : s.circles) {
            point(each.center);
            std::snprintf(part, sizeof part, " %.3f", each.radius);
            key += part;
        }
        return key;
    };
    static const std::map<std::string, std::pair<ToolboxKind, std::string>> known = [&] {
        std::map<std::string, std::pair<ToolboxKind, std::string>> out;
        for (const ToolboxEntry& entry : toolboxKinds()) {
            if (!entry.sketchOnly) continue;
            for (const std::string& size : toolboxSizes(entry.kind)) {
                const auto part = toolboxPart(Standard::Iso, entry.kind, size, 0.0);
                if (!part) continue;
                for (const Feature& each : part->features()) {
                    if (!each.sketch) continue;
                    out.try_emplace(keyOf(*each.sketch), entry.kind, size);
                    break;
                }
            }
        }
        return out;
    }();
    const auto found = known.find(keyOf(sketch));
    return found == known.end() ? std::nullopt : std::optional(found->second);
}

}  // namespace ctrl3d::core
