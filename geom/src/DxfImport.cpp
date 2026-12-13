#include "ctrl3d/geom/DxfImport.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <map>
#include <set>
#include <sstream>

#include "ctrl3d/geom/DrawingExport.h"

namespace ctrl3d::geom {

namespace {

constexpr double kPi = 3.14159265358979323846;
using core::Point2;
using core::Underlay;

// One group: its code and value as written.
struct Group {
    int code;
    std::string value;
};

// One entity (or table record): its type and its groups after the type.
struct Entity {
    std::string type;
    std::vector<Group> groups;

    const std::string* find(int code) const {
        for (const Group& g : groups) {
            if (g.code == code) {
                return &g.value;
            }
        }
        return nullptr;
    }
    double number(int code, double otherwise = 0.0) const {
        const std::string* v = find(code);
        return v != nullptr ? std::strtod(v->c_str(), nullptr) : otherwise;
    }
    int integer(int code, int otherwise = 0) const {
        const std::string* v = find(code);
        return v != nullptr ? static_cast<int>(std::strtol(v->c_str(), nullptr, 10)) : otherwise;
    }
    std::string text(int code) const {
        const std::string* v = find(code);
        return v != nullptr ? *v : std::string();
    }
    std::vector<double> all(int code) const {
        std::vector<double> out;
        for (const Group& g : groups) {
            if (g.code == code) {
                out.push_back(std::strtod(g.value.c_str(), nullptr));
            }
        }
        return out;
    }
};

std::string trim(const std::string& text) {
    std::size_t a = 0, b = text.size();
    while (a < b && std::isspace(static_cast<unsigned char>(text[a]))) {
        ++a;
    }
    while (b > a && std::isspace(static_cast<unsigned char>(text[b - 1]))) {
        --b;
    }
    return text.substr(a, b - a);
}

std::string upper(std::string text) {
    std::transform(text.begin(), text.end(), text.begin(), [](unsigned char c) { return static_cast<char>(std::toupper(c)); });
    return text;
}

void appendUtf8(std::string& out, unsigned code) {
    if (code < 0x80) {
        out += static_cast<char>(code);
    } else if (code < 0x800) {
        out += static_cast<char>(0xC0 | (code >> 6));
        out += static_cast<char>(0x80 | (code & 0x3F));
    } else if (code < 0x10000) {
        out += static_cast<char>(0xE0 | (code >> 12));
        out += static_cast<char>(0x80 | ((code >> 6) & 0x3F));
        out += static_cast<char>(0x80 | (code & 0x3F));
    } else {
        out += static_cast<char>(0xF0 | (code >> 18));
        out += static_cast<char>(0x80 | ((code >> 12) & 0x3F));
        out += static_cast<char>(0x80 | ((code >> 6) & 0x3F));
        out += static_cast<char>(0x80 | (code & 0x3F));
    }
}

bool validUtf8(const std::string& text) {
    for (std::size_t i = 0; i < text.size();) {
        const unsigned char c = static_cast<unsigned char>(text[i]);
        const int more = c < 0x80 ? 0 : (c >> 5) == 6 ? 1 : (c >> 4) == 14 ? 2 : (c >> 3) == 30 ? 3 : -1;
        if (more < 0) {
            return false;
        }
        for (int k = 1; k <= more; ++k) {
            if (i + k >= text.size() || (static_cast<unsigned char>(text[i + k]) >> 6) != 2) {
                return false;
            }
        }
        i += static_cast<std::size_t>(more) + 1;
    }
    return true;
}

// Windows code pages 1250 (central Europe) and 1252 (western Europe), 0x80..0xFF.
constexpr unsigned short kCp1250[128] = {
    0x20AC, 0x0081, 0x201A, 0x0083, 0x201E, 0x2026, 0x2020, 0x2021, 0x0088, 0x2030, 0x0160, 0x2039, 0x015A, 0x0164, 0x017D, 0x0179,
    0x0090, 0x2018, 0x2019, 0x201C, 0x201D, 0x2022, 0x2013, 0x2014, 0x0098, 0x2122, 0x0161, 0x203A, 0x015B, 0x0165, 0x017E, 0x017A,
    0x00A0, 0x02C7, 0x02D8, 0x0141, 0x00A4, 0x0104, 0x00A6, 0x00A7, 0x00A8, 0x00A9, 0x015E, 0x00AB, 0x00AC, 0x00AD, 0x00AE, 0x017B,
    0x00B0, 0x00B1, 0x02DB, 0x0142, 0x00B4, 0x00B5, 0x00B6, 0x00B7, 0x00B8, 0x0105, 0x015F, 0x00BB, 0x013D, 0x02DD, 0x013E, 0x017C,
    0x0154, 0x00C1, 0x00C2, 0x0102, 0x00C4, 0x0139, 0x0106, 0x00C7, 0x010C, 0x00C9, 0x0118, 0x00CB, 0x011A, 0x00CD, 0x00CE, 0x010E,
    0x0110, 0x0143, 0x0147, 0x00D3, 0x00D4, 0x0150, 0x00D6, 0x00D7, 0x0158, 0x016E, 0x00DA, 0x0170, 0x00DC, 0x00DD, 0x0162, 0x00DF,
    0x0155, 0x00E1, 0x00E2, 0x0103, 0x00E4, 0x013A, 0x0107, 0x00E7, 0x010D, 0x00E9, 0x0119, 0x00EB, 0x011B, 0x00ED, 0x00EE, 0x010F,
    0x0111, 0x0144, 0x0148, 0x00F3, 0x00F4, 0x0151, 0x00F6, 0x00F7, 0x0159, 0x016F, 0x00FA, 0x0171, 0x00FC, 0x00FD, 0x0163, 0x02D9};
constexpr unsigned short kCp1252[32] = {0x20AC, 0x0081, 0x201A, 0x0192, 0x201E, 0x2026, 0x2020, 0x2021, 0x02C6, 0x2030, 0x0160,
                                        0x2039, 0x0152, 0x008D, 0x017D, 0x008F, 0x0090, 0x2018, 0x2019, 0x201C, 0x201D, 0x2022,
                                        0x2013, 0x2014, 0x02DC, 0x2122, 0x0161, 0x203A, 0x0153, 0x009D, 0x017E, 0x0178};

std::string fromCodePage(const std::string& text, bool centralEurope) {
    if (validUtf8(text)) {
        return text;
    }
    std::string out;
    for (const char ch : text) {
        const unsigned char c = static_cast<unsigned char>(ch);
        if (c < 0x80) {
            out += ch;
        } else if (centralEurope) {
            appendUtf8(out, kCp1250[c - 0x80]);
        } else {
            appendUtf8(out, c < 0xA0 ? kCp1252[c - 0x80] : c);
        }
    }
    return out;
}

// \U+00E1 written for a character, and the %% codes of a text.
std::string decodeText(const std::string& text) {
    std::string out;
    for (std::size_t i = 0; i < text.size(); ++i) {
        if (i + 7 <= text.size() && text.compare(i, 3, "\\U+") == 0) {
            const std::string hex = text.substr(i + 3, 4);
            if (std::all_of(hex.begin(), hex.end(), [](unsigned char c) { return std::isxdigit(c) != 0; })) {
                appendUtf8(out, static_cast<unsigned>(std::strtoul(hex.c_str(), nullptr, 16)));
                i += 6;
                continue;
            }
        }
        if (text[i] == '%' && i + 2 < text.size() && text[i + 1] == '%') {
            const char c = static_cast<char>(std::tolower(static_cast<unsigned char>(text[i + 2])));
            if (c == 'c') {
                out += "⌀";
            } else if (c == 'd') {
                out += "°";
            } else if (c == 'p') {
                out += "±";
            } else if (c == '%') {
                out += '%';
            } else if (c != 'u' && c != 'o' && c != 'k') {
                if (std::isdigit(static_cast<unsigned char>(text[i + 2]))) {
                    // %%nnn: a character by its number.
                    std::size_t j = i + 2;
                    unsigned code = 0;
                    while (j < text.size() && j < i + 5 && std::isdigit(static_cast<unsigned char>(text[j]))) {
                        code = code * 10 + static_cast<unsigned>(text[j] - '0');
                        ++j;
                    }
                    appendUtf8(out, code);
                    i = j - 1;
                    continue;
                }
                out += text.substr(i, 3);
            }
            i += 2;
            continue;
        }
        out += text[i];
    }
    return out;
}

// A multiline text's formatting taken out: \P a new line, \S a^b; stacked as a/b, fonts,
// heights, colours and braces dropped.
std::string plainMText(const std::string& text) {
    std::string out;
    for (std::size_t i = 0; i < text.size(); ++i) {
        const char c = text[i];
        if (c == '{' || c == '}') {
            continue;
        }
        if (c != '\\' || i + 1 >= text.size()) {
            out += c;
            continue;
        }
        const char k = text[i + 1];
        if (k == 'P' || k == 'n') {
            out += '\n';
            ++i;
        } else if (k == '~') {
            out += ' ';
            ++i;
        } else if (k == '\\' || k == '{' || k == '}') {
            out += k;
            ++i;
        } else if (k == 'U' && i + 2 < text.size() && text[i + 2] == '+') {
            out += c;  // left for decodeText
        } else if (k == 'S') {
            const std::size_t end = text.find(';', i + 2);
            std::string stack = text.substr(i + 2, end == std::string::npos ? std::string::npos : end - i - 2);
            std::replace(stack.begin(), stack.end(), '^', '/');
            std::replace(stack.begin(), stack.end(), '#', '/');
            out += stack;
            i = end == std::string::npos ? text.size() : end;
        } else if (std::string("fFHWQTACcpb").find(k) != std::string::npos) {
            const std::size_t end = text.find(';', i + 2);
            i = end == std::string::npos ? text.size() : end;
        } else {
            ++i;  // \L \l \O \o \K \k and the like: on and off, nothing written
        }
    }
    return out;
}

// The AutoCAD colour index as RGB: the nine standard colours, 24 hues in five shades full and
// half saturated, and six greys. -1 for white and black (drawn black on the paper).
int aciColour(int index) {
    static constexpr int basic[10] = {-1, 0xFF0000, 0xFFFF00, 0x00FF00, 0x00FFFF, 0x0000FF, 0xFF00FF, -1, 0x808080, 0xC0C0C0};
    if (index <= 0 || index > 255) {
        return -1;
    }
    if (index < 10) {
        return basic[index];
    }
    if (index >= 250) {
        static constexpr int greys[6] = {0x333333, 0x5B5B5B, 0x848484, 0xADADAD, 0xD6D6D6, -1};
        return greys[index - 250];
    }
    const double hue = (index - 10) / 10 * 15.0;
    static constexpr double values[5] = {1.0, 0.8, 0.6, 0.5, 0.3};
    const double v = values[(index % 10) / 2], s = index % 2 == 0 ? 1.0 : 0.5;
    const double c = v * s, h = hue / 60.0, x = c * (1.0 - std::fabs(std::fmod(h, 2.0) - 1.0)), m = v - c;
    double r = 0, g = 0, b = 0;
    if (h < 1) { r = c; g = x; }
    else if (h < 2) { r = x; g = c; }
    else if (h < 3) { g = c; b = x; }
    else if (h < 4) { g = x; b = c; }
    else if (h < 5) { r = x; b = c; }
    else { r = c; b = x; }
    const auto to = [&](double t) { return static_cast<int>(std::lround((t + m) * 255.0)); };
    return (to(r) << 16) | (to(g) << 8) | to(b);
}

// The line a line type's name stands for: 1 thin, 2 dashed, 3 chain, 4 double chain.
int lineOf(const std::string& name) {
    const std::string n = upper(name);
    if (n.empty() || n == "CONTINUOUS" || n == "BYLAYER" || n == "BYBLOCK") {
        return 1;
    }
    if (n.find("PHANTOM") != std::string::npos || n.find("DIVIDE") != std::string::npos || n.find("ISO05") != std::string::npos ||
        n.find("ISO09") != std::string::npos) {
        return 4;
    }
    if (n.find("CENT") != std::string::npos || n.find("DASHDOT") != std::string::npos || n.find("CHAIN") != std::string::npos ||
        n.find("ISO04") != std::string::npos || n.find("ISO08") != std::string::npos || n.find("ISO10") != std::string::npos) {
        return 3;
    }
    if (n.find("HIDDEN") != std::string::npos || n.find("DASH") != std::string::npos || n.find("ISO02") != std::string::npos ||
        n.find("DOT") != std::string::npos) {
        return 2;
    }
    return 1;
}

// x' = a x + b y + e, y' = c x + d y + f.
struct Xform {
    double a = 1, b = 0, c = 0, d = 1, e = 0, f = 0;
    Point2 apply(Point2 p) const { return {a * p.x + b * p.y + e, c * p.x + d * p.y + f}; }
    Xform then(const Xform& o) const {  // this first, then o
        return {o.a * a + o.b * c, o.a * b + o.b * d, o.c * a + o.d * c, o.c * b + o.d * d, o.a * e + o.b * f + o.e,
                o.c * e + o.d * f + o.f};
    }
    double scale() const { return std::sqrt(std::fabs(a * d - b * c)); }
    double angle() const { return std::atan2(c, a) * 180.0 / kPi; }
    bool mirrored() const { return a * d - b * c < 0.0; }
};
Xform translate(double x, double y) { return {1, 0, 0, 1, x, y}; }
Xform rotate(double degrees) {
    const double r = degrees * kPi / 180.0;
    return {std::cos(r), -std::sin(r), std::sin(r), std::cos(r), 0, 0};
}
Xform scaled(double x, double y) { return {x, 0, 0, y, 0, 0}; }

struct Layer {
    int colour = -1;
    int line = 1;
    double width = 0.0;
    bool off = false;
};

// What an entity inherits from the insert it is drawn by: its layer, colour, line and width
// where it says BYBLOCK (or layer "0").
struct Style {
    std::string layer = "0";
    int colour = -1;
    int line = 1;
    double width = 0.0;
};

struct Block {
    Point2 base{};
    std::vector<Entity> entities;
};

class Reader {
public:
    std::map<std::string, Layer> layers;
    std::map<std::string, int> linetypes;  // name -> line
    std::map<std::string, Block> blocks;
    std::shared_ptr<Underlay> out = std::make_shared<Underlay>();
    double unit = 1.0;
    bool centralEurope = false;
    int depth = 0;

    std::string textOf(const std::string& raw) const { return decodeText(fromCodePage(raw, centralEurope)); }

    // The style an entity is drawn in, its BYLAYER and BYBLOCK settled.
    bool styleOf(const Entity& e, const Style& outer, Style& own) const {
        std::string layer = e.text(8);
        if (layer.empty() || layer == "0") {
            layer = outer.layer;
        }
        const auto found = layers.find(layer);
        const Layer layerOf = found != layers.end() ? found->second : Layer{};
        if (layerOf.off) {
            return false;
        }
        own.layer = layer;
        const int index = e.integer(62, 256);
        if (index < 0) {
            return false;  // hidden
        }
        if (const std::string* rgb = e.find(420)) {
            own.colour = static_cast<int>(std::strtol(rgb->c_str(), nullptr, 10)) & 0xFFFFFF;
            if (own.colour == 0xFFFFFF || own.colour == 0) {
                own.colour = -1;
            }
        } else {
            own.colour = index == 256 ? layerOf.colour : index == 0 ? outer.colour : aciColour(index);
        }
        const std::string type = upper(e.text(6));
        if (type.empty() || type == "BYLAYER") {
            own.line = layerOf.line;
        } else if (type == "BYBLOCK") {
            own.line = outer.line;
        } else {
            const auto lt = linetypes.find(type);
            own.line = lt != linetypes.end() ? lt->second : lineOf(type);
        }
        const int weight = e.integer(370, -1);
        own.width = weight > 0 ? weight / 100.0 : weight == -2 ? outer.width : layerOf.width;
        return true;
    }

    void path(std::vector<Point2> points, bool closed, const Style& style, const Xform& xf, bool filled = false) {
        if (points.size() < 2) {
            return;
        }
        Underlay::Path p;
        for (const Point2& q : points) {
            const Point2 t = xf.apply(q);
            p.points.push_back({t.x * unit, t.y * unit});
        }
        p.closed = closed;
        p.filled = filled;
        p.layer = style.layer;
        p.colour = style.colour;
        p.line = style.line;
        p.width = style.width;
        out->paths.push_back(std::move(p));
    }

    // The points along an arc (radians, counter-clockwise from 'from' to 'to').
    static std::vector<Point2> arcPoints(Point2 c, double r, double from, double to) {
        while (to <= from) {
            to += 2.0 * kPi;
        }
        const double sweep = to - from;
        const int n = std::clamp(static_cast<int>(std::ceil(sweep / (2.0 * kPi) * std::clamp(16.0 + 2.0 * r, 32.0, 128.0))), 4, 256);
        std::vector<Point2> pts;
        for (int i = 0; i <= n; ++i) {
            const double t = from + sweep * i / n;
            pts.push_back({c.x + r * std::cos(t), c.y + r * std::sin(t)});
        }
        return pts;
    }

    // A polyline's vertices with their bulges (arcs from each to the next).
    static std::vector<Point2> bulged(const std::vector<Point2>& v, const std::vector<double>& bulge, bool closed) {
        std::vector<Point2> pts;
        const std::size_t n = v.size();
        for (std::size_t i = 0; i < n; ++i) {
            pts.push_back(v[i]);
            if (i + 1 == n && !closed) {
                break;
            }
            const double b = i < bulge.size() ? bulge[i] : 0.0;
            if (std::fabs(b) < 1e-9) {
                continue;
            }
            const Point2 p = v[i], q = v[(i + 1) % n];
            const double dx = q.x - p.x, dy = q.y - p.y, chord = std::hypot(dx, dy);
            if (chord < 1e-12) {
                continue;
            }
            const double theta = 4.0 * std::atan(b);  // the arc's sweep, counter-clockwise when positive
            const double r = chord / (2.0 * std::sin(std::fabs(theta) / 2.0));
            // The centre off the chord's middle: to its left for a counter-clockwise arc (to its
            // right when the arc is more than half a circle).
            const double off = r * std::cos(theta / 2.0) * (b > 0 ? 1.0 : -1.0);
            const Point2 mid{(p.x + q.x) / 2.0, (p.y + q.y) / 2.0};
            const Point2 c{mid.x - dy / chord * off, mid.y + dx / chord * off};
            const double a0 = std::atan2(p.y - c.y, p.x - c.x);
            const int steps = std::clamp(static_cast<int>(std::ceil(std::fabs(theta) / (kPi / 18.0))), 2, 72);
            for (int k = 1; k < steps; ++k) {
                const double t = a0 + theta * k / steps;
                pts.push_back({c.x + r * std::cos(t), c.y + r * std::sin(t)});
            }
        }
        return pts;
    }

    void text(const std::string& words, Point2 at, double height, double angle, int align, int valign, const Style& style,
              const Xform& xf) {
        if (words.empty() || height <= 0.0) {
            return;
        }
        Underlay::Text t;
        const Point2 p = xf.apply(at);
        t.at = {p.x * unit, p.y * unit};
        t.height = height * xf.scale() * unit;
        t.angle = angle + xf.angle();
        t.text = words;
        t.align = align;
        t.valign = valign;
        t.layer = style.layer;
        t.colour = style.colour;
        out->texts.push_back(std::move(t));
    }

    // The entity's own coordinate system: seen from below (extrusion 0,0,-1) its x runs the other way.
    static Xform ocs(const Entity& e) { return e.number(230, 1.0) < 0.0 ? scaled(-1.0, 1.0) : Xform{}; }

    void entities(const std::vector<Entity>& list, const Style& outer, const Xform& xf, bool paperSpace);
    void entity(const std::vector<Entity>& list, std::size_t& i, const Style& outer, const Xform& xf);
    void insert(const Entity& e, const Style& style, const Xform& xf);
};

void splinePoints(const Entity& e, std::vector<Point2>& out) {
    const int degree = e.integer(71, 3);
    const std::vector<double> knots = e.all(40), xs = e.all(10), ys = e.all(20), weights = e.all(41);
    const std::size_t n = std::min(xs.size(), ys.size());
    if (n >= 2 && knots.size() == n + static_cast<std::size_t>(degree) + 1 && degree >= 1) {
        const double t0 = knots[degree], t1 = knots[n];
        const int samples = static_cast<int>(std::clamp<std::size_t>(n * 8, 16, 400));
        for (int s = 0; s <= samples; ++s) {
            double t = t0 + (t1 - t0) * s / samples;
            std::size_t k = static_cast<std::size_t>(degree);
            while (k + 1 < n && t >= knots[k + 1]) {
                ++k;
            }
            if (s == samples) {
                t = t1;
                k = n - 1;
                while (k > static_cast<std::size_t>(degree) && knots[k] >= t1) {
                    --k;
                }
            }
            // de Boor with weights.
            std::vector<double> px(degree + 1), py(degree + 1), pw(degree + 1);
            for (int j = 0; j <= degree; ++j) {
                const std::size_t idx = k - degree + j;
                const double w = idx < weights.size() ? weights[idx] : 1.0;
                px[j] = xs[idx] * w;
                py[j] = ys[idx] * w;
                pw[j] = w;
            }
            for (int r = 1; r <= degree; ++r) {
                for (int j = degree; j >= r; --j) {
                    const std::size_t idx = k - degree + j;
                    const double den = knots[idx + degree - r + 1] - knots[idx];
                    const double alpha = den > 1e-15 ? (t - knots[idx]) / den : 0.0;
                    px[j] = (1.0 - alpha) * px[j - 1] + alpha * px[j];
                    py[j] = (1.0 - alpha) * py[j - 1] + alpha * py[j];
                    pw[j] = (1.0 - alpha) * pw[j - 1] + alpha * pw[j];
                }
            }
            const double w = std::fabs(pw[degree]) > 1e-15 ? pw[degree] : 1.0;
            out.push_back({px[degree] / w, py[degree] / w});
        }
        return;
    }
    const std::vector<double> fx = e.all(11), fy = e.all(21);
    for (std::size_t i = 0; i < std::min(fx.size(), fy.size()); ++i) {
        out.push_back({fx[i], fy[i]});
    }
    if (out.empty()) {
        for (std::size_t i = 0; i < n; ++i) {
            out.push_back({xs[i], ys[i]});
        }
    }
}

void Reader::insert(const Entity& e, const Style& style, const Xform& xf) {
    const auto found = blocks.find(e.text(2));
    if (found == blocks.end() || depth > 16) {
        return;
    }
    const Block& block = found->second;
    const double sx = e.number(41, 1.0), sy = e.number(42, 1.0);
    const int columns = std::max(1, e.integer(70, 1)), rows = std::max(1, e.integer(71, 1));
    const double dc = e.number(44), dr = e.number(45), rot = e.number(50);
    for (int r = 0; r < std::min(rows, 100); ++r) {
        for (int c = 0; c < std::min(columns, 100); ++c) {
            const Xform local = translate(-block.base.x, -block.base.y)
                                    .then(scaled(sx == 0.0 ? 1.0 : sx, sy == 0.0 ? 1.0 : sy))
                                    .then(translate(c * dc, r * dr))
                                    .then(rotate(rot))
                                    .then(translate(e.number(10), e.number(20)))
                                    .then(ocs(e));
            ++depth;
            entities(block.entities, style, local.then(xf), false);
            --depth;
        }
    }
}

void Reader::entity(const std::vector<Entity>& list, std::size_t& i, const Style& outer, const Xform& xf) {
    const Entity& e = list[i];
    Style style;
    if (e.type == "SEQEND" || e.type == "VERTEX" || e.type == "ATTRIB") {
        return;
    }
    if (!styleOf(e, outer, style)) {
        // Still skip a polyline's vertices and an insert's attributes.
        if (e.type == "POLYLINE" || (e.type == "INSERT" && e.integer(66) == 1)) {
            while (i + 1 < list.size() && list[i + 1].type != "SEQEND" &&
                   (list[i + 1].type == "VERTEX" || list[i + 1].type == "ATTRIB")) {
                ++i;
            }
        }
        return;
    }
    const Xform own = ocs(e).then(xf);
    const std::string& t = e.type;
    if (t == "LINE") {
        path({{e.number(10), e.number(20)}, {e.number(11), e.number(21)}}, false, style, xf);
    } else if (t == "LWPOLYLINE") {
        std::vector<Point2> v;
        std::vector<double> bulge;
        // Bulges follow their vertex; a vertex without one has none.
        for (const Group& g : e.groups) {
            if (g.code == 10) {
                v.push_back({std::strtod(g.value.c_str(), nullptr), 0.0});
                bulge.push_back(0.0);
            } else if (g.code == 20 && !v.empty()) {
                v.back().y = std::strtod(g.value.c_str(), nullptr);
            } else if (g.code == 42 && !bulge.empty()) {
                bulge.back() = std::strtod(g.value.c_str(), nullptr);
            }
        }
        const bool closed = (e.integer(70) & 1) != 0;
        path(bulged(v, bulge, closed), closed, style, own);
    } else if (t == "POLYLINE") {
        const int flags = e.integer(70);
        std::vector<Point2> v;
        std::vector<double> bulge;
        while (i + 1 < list.size() && list[i + 1].type == "VERTEX") {
            ++i;
            const Entity& vertex = list[i];
            if ((vertex.integer(70) & (16 | 64 | 128)) == 128) {
                continue;  // a face record of a mesh
            }
            v.push_back({vertex.number(10), vertex.number(20)});
            bulge.push_back(vertex.number(42));
        }
        const bool closed = (flags & 1) != 0;
        if ((flags & (16 | 64)) == 0) {
            path(bulged(v, bulge, closed), closed, style, (flags & 8) != 0 ? xf : own);
        }
    } else if (t == "CIRCLE") {
        path(arcPoints({e.number(10), e.number(20)}, e.number(40), 0.0, 2.0 * kPi), true, style, own);
    } else if (t == "ARC") {
        path(arcPoints({e.number(10), e.number(20)}, e.number(40), e.number(50) * kPi / 180.0, e.number(51) * kPi / 180.0), false,
             style, own);
    } else if (t == "ELLIPSE") {
        const Point2 c{e.number(10), e.number(20)}, m{e.number(11), e.number(21)};
        const double ratio = e.number(40, 1.0);
        double from = e.number(41, 0.0), to = e.number(42, 2.0 * kPi);
        while (to <= from) {
            to += 2.0 * kPi;
        }
        const Point2 minor{-m.y * ratio, m.x * ratio};
        const int n = std::clamp(static_cast<int>((to - from) / (2.0 * kPi) * 72.0), 8, 144);
        std::vector<Point2> pts;
        for (int k = 0; k <= n; ++k) {
            const double a = from + (to - from) * k / n;
            pts.push_back({c.x + m.x * std::cos(a) + minor.x * std::sin(a), c.y + m.y * std::cos(a) + minor.y * std::sin(a)});
        }
        path(pts, to - from >= 2.0 * kPi - 1e-9, style, own);
    } else if (t == "SPLINE") {
        std::vector<Point2> pts;
        splinePoints(e, pts);
        path(pts, (e.integer(70) & 1) != 0, style, own);
    } else if (t == "SOLID" || t == "TRACE" || t == "3DFACE") {
        std::vector<Point2> pts{{e.number(10), e.number(20)}, {e.number(11), e.number(21)}};
        const Point2 p3{e.number(13, e.number(12)), e.number(23, e.number(22))}, p2{e.number(12), e.number(22)};
        if (t == "3DFACE") {
            pts.push_back(p2);
            pts.push_back(p3);
        } else {
            pts.push_back(p3);
            pts.push_back(p2);
        }
        path(pts, true, style, t == "3DFACE" ? xf : own, t != "3DFACE");
    } else if (t == "LEADER") {
        std::vector<Point2> pts;
        const std::vector<double> xs = e.all(10), ys = e.all(20);
        for (std::size_t k = 0; k < std::min(xs.size(), ys.size()); ++k) {
            pts.push_back({xs[k], ys[k]});
        }
        path(pts, false, style, xf);
    } else if (t == "TEXT") {
        const int h = e.integer(72), v = e.integer(73);
        const bool aligned = h != 0 || v != 0;
        const Point2 at = aligned && e.find(11) != nullptr ? Point2{e.number(11), e.number(21)} : Point2{e.number(10), e.number(20)};
        int align = h == 1 || h == 4 ? 1 : h == 2 ? 2 : 0, valign = v == 2 || h == 4 ? 1 : v == 3 ? 2 : 0;
        if (h == 3 || h == 5) {
            align = 0;  // aligned and fit: from the first point
        }
        text(textOf(e.text(1)), h == 3 || h == 5 ? Point2{e.number(10), e.number(20)} : at, e.number(40, 2.5), e.number(50), align,
             valign, style, own);
    } else if (t == "MTEXT") {
        std::string raw;
        for (const Group& g : e.groups) {
            if (g.code == 3) {
                raw += g.value;
            }
        }
        raw += e.text(1);
        const std::string words = textOf(plainMText(raw));
        const int attach = std::clamp(e.integer(71, 1), 1, 9);
        const double height = e.number(40, 2.5);
        double angle = e.number(50);
        if (e.find(11) != nullptr) {
            angle = std::atan2(e.number(21), e.number(11)) * 180.0 / kPi;
        }
        std::vector<std::string> lines;
        std::stringstream split(words);
        for (std::string line; std::getline(split, line);) {
            lines.push_back(line);
        }
        const int align = (attach - 1) % 3, row = (attach - 1) / 3;  // row 0 top, 1 middle, 2 bottom
        const double step = height * 5.0 / 3.0, a = angle * kPi / 180.0;
        const std::size_t n = lines.size();
        for (std::size_t k = 0; k < n; ++k) {
            // How far down the line's reference stands from the insertion point.
            const double down = row == 0   ? static_cast<double>(k) * step
                                : row == 1 ? (static_cast<double>(k) - (static_cast<double>(n) - 1.0) / 2.0) * step
                                           : (static_cast<double>(k) - (static_cast<double>(n) - 1.0)) * step;
            const Point2 at{e.number(10) + down * std::sin(a), e.number(20) - down * std::cos(a)};
            text(lines[k], at, height, angle, align, row == 0 ? 2 : row == 1 ? 1 : 0, style, xf);
        }
    } else if (t == "INSERT") {
        insert(e, style, xf);
        if (e.integer(66) == 1) {
            // Its attributes, where they stand already.
            while (i + 1 < list.size() && list[i + 1].type == "ATTRIB") {
                ++i;
                const Entity& attrib = list[i];
                Style own2;
                if ((attrib.integer(70) & 1) != 0 || !styleOf(attrib, style, own2)) {
                    continue;
                }
                const int h = attrib.integer(72), v = attrib.integer(74);
                const bool aligned = h != 0 || v != 0;
                const Point2 at = aligned && attrib.find(11) != nullptr ? Point2{attrib.number(11), attrib.number(21)}
                                                                         : Point2{attrib.number(10), attrib.number(20)};
                text(textOf(attrib.text(1)), at, attrib.number(40, 2.5), attrib.number(50), h == 1 || h == 4 ? 1 : h == 2 ? 2 : 0,
                     v == 2 || h == 4 ? 1 : v == 3 ? 2 : 0, own2, ocs(attrib).then(xf));
            }
        }
    } else if (t == "DIMENSION") {
        // Its picture: an anonymous block drawn where it stands.
        const auto found = blocks.find(e.text(2));
        if (found != blocks.end() && depth <= 16) {
            ++depth;
            entities(found->second.entities, style, xf, false);
            --depth;
        }
    }
}

void Reader::entities(const std::vector<Entity>& list, const Style& outer, const Xform& xf, bool paperSpace) {
    for (std::size_t i = 0; i < list.size(); ++i) {
        if (paperSpace != (list[i].integer(67) == 1) && depth == 0) {
            // Skip what belongs to the other space, with its vertices and attributes.
            while (i + 1 < list.size() && (list[i + 1].type == "VERTEX" || list[i + 1].type == "ATTRIB" || list[i + 1].type == "SEQEND")) {
                ++i;
            }
            continue;
        }
        entity(list, i, outer, xf);
    }
}

}  // namespace

std::shared_ptr<core::Underlay> parseDxf(const std::string& text, std::string& error) {
    if (text.rfind("AutoCAD Binary DXF", 0) == 0) {
        error = "a binary DXF; save it as an ASCII DXF";
        return nullptr;
    }
    // The groups: a code line and a value line, again and again.
    std::vector<Group> groups;
    {
        std::size_t pos = 0;
        const auto nextLine = [&](std::string& line) {
            if (pos >= text.size()) {
                return false;
            }
            const std::size_t end = text.find('\n', pos);
            line = text.substr(pos, end == std::string::npos ? std::string::npos : end - pos);
            if (!line.empty() && line.back() == '\r') {
                line.pop_back();
            }
            pos = end == std::string::npos ? text.size() : end + 1;
            return true;
        };
        std::string code, value;
        while (nextLine(code) && nextLine(value)) {
            const std::string c = trim(code);
            if (c.empty() || !(std::isdigit(static_cast<unsigned char>(c[0])) || c[0] == '-')) {
                error = "not a DXF file";
                return nullptr;
            }
            const int number = static_cast<int>(std::strtol(c.c_str(), nullptr, 10));
            // Text values keep their spaces; the others are trimmed.
            groups.push_back({number, (number == 1 || number == 3) ? value : trim(value)});
        }
    }
    // Entities and records: each starts at a group 0.
    struct Section {
        std::string name;
        std::vector<Entity> items;
    };
    std::vector<Section> sections;
    std::map<std::string, std::string> header;
    for (std::size_t i = 0; i < groups.size(); ++i) {
        if (groups[i].code == 0 && groups[i].value == "SECTION" && i + 1 < groups.size() && groups[i + 1].code == 2) {
            Section section{groups[i + 1].value, {}};
            i += 2;
            std::string variable;
            for (; i < groups.size() && !(groups[i].code == 0 && groups[i].value == "ENDSEC"); ++i) {
                if (section.name == "HEADER") {
                    if (groups[i].code == 9) {
                        variable = groups[i].value;
                    } else if (!variable.empty() && header.count(variable) == 0) {
                        header[variable] = groups[i].value;
                    }
                    continue;
                }
                if (groups[i].code == 0) {
                    section.items.push_back({groups[i].value, {}});
                } else if (!section.items.empty()) {
                    section.items.back().groups.push_back(groups[i]);
                }
            }
            sections.push_back(std::move(section));
        }
    }
    if (sections.empty()) {
        error = "not a DXF file: it has no sections";
        return nullptr;
    }
    Reader reader;
    switch (header.count("$INSUNITS") != 0 ? std::atoi(header["$INSUNITS"].c_str()) : 4) {
        case 1: reader.unit = 25.4; break;
        case 2: reader.unit = 304.8; break;
        case 5: reader.unit = 10.0; break;
        case 6: reader.unit = 1000.0; break;
        case 8: reader.unit = 25.4e-6; break;
        case 9: reader.unit = 0.0254; break;
        case 10: reader.unit = 914.4; break;
        case 14: reader.unit = 100.0; break;
        default: reader.unit = 1.0; break;
    }
    const std::string page = upper(header["$DWGCODEPAGE"]);
    reader.centralEurope = page.find("1250") != std::string::npos;
    std::vector<Entity> entities;
    for (Section& section : sections) {
        if (section.name == "TABLES") {
            for (const Entity& record : section.items) {
                if (record.type == "LTYPE") {
                    reader.linetypes[upper(record.text(2))] = lineOf(record.text(2));
                }
            }
            for (const Entity& record : section.items) {
                if (record.type != "LAYER") {
                    continue;
                }
                Layer layer;
                const int index = record.integer(62, 7);
                layer.off = index < 0 || (record.integer(70) & 1) != 0;
                layer.colour = record.find(420) != nullptr ? (record.integer(420) & 0xFFFFFF) : aciColour(std::abs(index));
                if (layer.colour == 0xFFFFFF || layer.colour == 0) {
                    layer.colour = -1;
                }
                const std::string type = upper(record.text(6));
                const auto lt = reader.linetypes.find(type);
                layer.line = lt != reader.linetypes.end() ? lt->second : lineOf(type);
                const int weight = record.integer(370, -3);
                layer.width = weight > 0 ? weight / 100.0 : 0.0;
                reader.layers[record.text(2)] = layer;
            }
        } else if (section.name == "BLOCKS") {
            Block* open = nullptr;
            for (Entity& item : section.items) {
                if (item.type == "BLOCK") {
                    open = &reader.blocks[item.text(2)];
                    open->base = {item.number(10), item.number(20)};
                } else if (item.type == "ENDBLK") {
                    open = nullptr;
                } else if (open != nullptr) {
                    open->entities.push_back(std::move(item));
                }
            }
        } else if (section.name == "ENTITIES") {
            entities = std::move(section.items);
        }
    }
    const Style none;
    reader.entities(entities, none, Xform{}, false);
    if (reader.out->paths.empty() && reader.out->texts.empty()) {
        reader.entities(entities, none, Xform{}, true);
    }
    if (reader.out->paths.empty() && reader.out->texts.empty()) {
        error = "the DXF draws nothing";
        return nullptr;
    }
    reader.out->measure();
    return reader.out;
}

std::shared_ptr<core::Underlay> readUnderlay(const std::string& path, std::string& error, const std::string& converter) {
    const std::filesystem::path file(std::u8string(path.begin(), path.end()));
    const std::string ext = upper(file.extension().string());
    std::filesystem::path read = file;
    std::filesystem::path work;
    if (ext == ".DWG") {
        std::error_code failed;
        work = std::filesystem::temp_directory_path(failed) /
               ("ctrl3d-dwg-in-" + std::to_string(std::hash<std::string>{}(path)) + std::to_string(std::rand()));
        std::filesystem::create_directories(work, failed);
        read = work / "drawing.dxf";
        const std::u8string target = read.u8string();
        if (!dwgToDxf(path, std::string(target.begin(), target.end()), error, converter)) {
            std::filesystem::remove_all(work, failed);
            return nullptr;
        }
    }
    std::string text;
    {
        std::ifstream in(read, std::ios::binary);
        if (!in) {
            error = "cannot open " + path;
            return nullptr;
        }
        std::stringstream all;
        all << in.rdbuf();
        text = all.str();
    }
    if (!work.empty()) {
        std::error_code ignored;
        std::filesystem::remove_all(work, ignored);
    }
    auto underlay = parseDxf(text, error);
    if (underlay) {
        underlay->source = path;
    }
    return underlay;
}

void placeUnderlay(core::Annotation& annotation, const core::Sheet& sheet, bool fit) {
    if (!annotation.underlay) {
        return;
    }
    const core::Underlay& u = *annotation.underlay;
    const core::DrawingStyle style = core::styleOf(sheet.standard);
    const auto [paperW, paperH] = sheet.size();
    const double frameW = paperW - style.leftMargin - style.margin, frameH = paperH - 2.0 * style.margin;
    const double w = std::max(u.high.x - u.low.x, 1e-6), h = std::max(u.high.y - u.low.y, 1e-6);
    double scale = 1.0;
    if (fit || w > frameW || h > frameH) {
        scale = std::min(frameW / w, frameH / h) * (fit ? 1.0 : 0.95);
    }
    annotation.radius = scale;
    annotation.upper = 0.0;
    if (!fit && w * scale <= 0.6 * frameW && h * scale <= 0.5 * frameH) {
        // A title block: its lower right corner into the frame's.
        annotation.place = {paperW - style.margin - u.high.x * scale, style.margin - u.low.y * scale};
    } else {
        annotation.place = {style.leftMargin + frameW / 2.0 - (u.low.x + w / 2.0) * scale,
                            style.margin + frameH / 2.0 - (u.low.y + h / 2.0) * scale};
    }
}

}  // namespace ctrl3d::geom
