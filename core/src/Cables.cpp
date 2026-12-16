// The cable schedule led over the cable trays.

#include "ctrl3d/core/Cables.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <limits>
#include <queue>
#include <sstream>

namespace ctrl3d::core::piping {

namespace {

using Vec3 = std::array<double, 3>;
constexpr double kPi = 3.14159265358979323846;

Vec3 sub(const Vec3& a, const Vec3& b) { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }
Vec3 add(const Vec3& a, const Vec3& b, double k = 1.0) { return {a[0] + k * b[0], a[1] + k * b[1], a[2] + k * b[2]}; }
double dot(const Vec3& a, const Vec3& b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
double norm(const Vec3& a) { return std::sqrt(dot(a, a)); }
std::string fixed(double v, int digits) {
    char buffer[48];
    std::snprintf(buffer, sizeof buffer, "%.*f", digits, v);
    return buffer;
}
std::string trim(std::string s) {
    while (!s.empty() && std::isspace(static_cast<unsigned char>(s.back()))) s.pop_back();
    std::size_t i = 0;
    while (i < s.size() && std::isspace(static_cast<unsigned char>(s[i]))) ++i;
    return s.substr(i);
}
// The nearest point to p on the segment a-b, and how far along (0..1).
double nearestOn(const Vec3& a, const Vec3& b, const Vec3& p, Vec3& at) {
    const Vec3 d = sub(b, a);
    const double l2 = dot(d, d);
    const double t = l2 > 1e-12 ? std::clamp(dot(sub(p, a), d) / l2, 0.0, 1.0) : 0.0;
    at = add(a, d, t);
    return t;
}

}  // namespace

std::string TrayStretch::label() const { return route + " run " + std::to_string(run + 1) + " leg " + std::to_string(leg + 1); }

std::string cablesToText(const std::vector<CableEntry>& cables) {
    std::string out;
    for (const CableEntry& c : cables) {
        out += c.tag + "\t" + c.from + "\t" + c.to + "\t" + c.type + "\t" + fixed(c.diameter, 1) + "\t" + fixed(c.mass, 3) + "\n";
    }
    return out;
}

std::vector<CableEntry> cablesFromText(const std::string& text) {
    std::vector<CableEntry> out;
    std::istringstream in(text);
    std::string line;
    while (std::getline(in, line)) {
        if (trim(line).empty()) continue;
        std::vector<std::string> cells;
        std::string cell;
        std::istringstream row(line);
        while (std::getline(row, cell, '\t')) cells.push_back(trim(cell));
        cells.resize(std::max<std::size_t>(cells.size(), 6));
        CableEntry c;
        c.tag = cells[0];
        c.from = cells[1];
        c.to = cells[2];
        c.type = cells[3];
        c.diameter = std::atof(cells[4].c_str());
        c.mass = std::atof(cells[5].c_str());
        out.push_back(c);
    }
    return out;
}

CableRouting routeCables(const std::vector<PipeRoute>& routes, const std::vector<CableEntry>& cables,
                         const std::map<std::string, Vec3>& places, double reserve, double fillLimit) {
    CableRouting out;
    // The stretches: each leg of each tray route's runs.
    for (const PipeRoute& route : routes) {
        if (!isTrayRoute(route)) continue;
        std::map<std::string, std::string> spec;
        for (const PipingField& f : routeFields(route.spec)) spec[f.id] = f.value;
        const double width = std::atof(spec["width"].c_str()), height = std::atof(spec["height"].c_str());
        for (std::size_t r = 0; r < route.runs.size(); ++r) {
            const auto& pts = route.runs[r].points;
            const double w = route.runs[r].size.empty() ? width : std::atof(route.runs[r].size.c_str());
            for (std::size_t i = 0; i + 1 < pts.size(); ++i) {
                if (norm(sub(pts[i + 1], pts[i])) < 1.0) continue;
                out.stretches.push_back({route.name, static_cast<int>(r), i, pts[i], pts[i + 1], w > 0.0 ? w : width, height});
            }
        }
    }
    if (out.stretches.empty()) {
        out.ok = false;
        out.lines.push_back("No cable trays in the assembly to lay the cables on");
        return out;
    }
    // The network: the stretches' ends, and where one stretch's end lies on another (a branch's
    // tee), that one split there.
    std::vector<Vec3> nodes;
    const auto nodeAt = [&](const Vec3& p) {
        for (std::size_t i = 0; i < nodes.size(); ++i) {
            if (norm(sub(nodes[i], p)) < 1.0) return i;
        }
        nodes.push_back(p);
        return nodes.size() - 1;
    };
    struct Edge {
        std::size_t a, b;
        double length;
        int stretch;
    };
    std::vector<Edge> edges;
    std::vector<std::vector<double>> cuts(out.stretches.size());
    for (std::size_t s = 0; s < out.stretches.size(); ++s) {
        for (const TrayStretch& other : out.stretches) {
            for (const Vec3& p : {other.a, other.b}) {
                Vec3 at;
                const double t = nearestOn(out.stretches[s].a, out.stretches[s].b, p, at);
                if (norm(sub(at, p)) < 1.0 && t > 1e-6 && t < 1.0 - 1e-6) cuts[s].push_back(t);
            }
        }
    }
    // The cables' ends: each joins the network at the nearest point of the nearest stretch.
    struct End {
        bool found = false;
        Vec3 point{}, on{};
        int stretch = -1;
        double t = 0.0;
    };
    const auto placeOf = [&](const std::string& name, Vec3& p) {
        const auto it = places.find(name);
        if (it != places.end()) {
            p = it->second;
            return true;
        }
        std::istringstream in(name);
        double x = 0, y = 0, z = 0;
        if (in >> x >> y >> z) {
            p = {x, y, z};
            return true;
        }
        return false;
    };
    std::vector<std::array<End, 2>> ends(cables.size());
    for (std::size_t c = 0; c < cables.size(); ++c) {
        for (int e = 0; e < 2; ++e) {
            End& end = ends[c][e];
            if (!placeOf(e == 0 ? cables[c].from : cables[c].to, end.point)) continue;
            end.found = true;
            double best = std::numeric_limits<double>::max();
            for (std::size_t s = 0; s < out.stretches.size(); ++s) {
                Vec3 at;
                const double t = nearestOn(out.stretches[s].a, out.stretches[s].b, end.point, at);
                const double d = norm(sub(at, end.point));
                if (d < best) {
                    best = d;
                    end.on = at;
                    end.stretch = static_cast<int>(s);
                    end.t = t;
                }
            }
            if (end.t > 1e-6 && end.t < 1.0 - 1e-6) cuts[static_cast<std::size_t>(end.stretch)].push_back(end.t);
        }
    }
    for (std::size_t s = 0; s < out.stretches.size(); ++s) {
        auto& c = cuts[s];
        c.push_back(0.0);
        c.push_back(1.0);
        std::sort(c.begin(), c.end());
        const TrayStretch& st = out.stretches[s];
        const Vec3 d = sub(st.b, st.a);
        const double length = norm(d);
        for (std::size_t i = 0; i + 1 < c.size(); ++i) {
            if ((c[i + 1] - c[i]) * length < 1.0) continue;
            edges.push_back({nodeAt(add(st.a, d, c[i])), nodeAt(add(st.a, d, c[i + 1])), (c[i + 1] - c[i]) * length, static_cast<int>(s)});
        }
    }
    std::vector<std::vector<std::size_t>> touching(nodes.size());
    for (std::size_t e = 0; e < edges.size(); ++e) {
        touching[edges[e].a].push_back(e);
        touching[edges[e].b].push_back(e);
    }
    std::map<int, StretchFill> fills;
    for (std::size_t c = 0; c < cables.size(); ++c) {
        RoutedCable routed;
        routed.cable = cables[c];
        const auto& [start, finish] = ends[c];
        if (!start.found || !finish.found) {
            routed.problem = std::string("no ") + (!start.found ? "'" + cables[c].from + "'" : "'" + cables[c].to + "'") + " in the assembly";
            out.cables.push_back(routed);
            continue;
        }
        // Dijkstra from where it joins the trays to where it leaves them.
        const std::size_t from = nodeAt(start.on), to = nodeAt(finish.on);
        if (touching.size() < nodes.size()) touching.resize(nodes.size());
        std::vector<double> dist(nodes.size(), std::numeric_limits<double>::max());
        std::vector<long> via(nodes.size(), -1);
        using Item = std::pair<double, std::size_t>;
        std::priority_queue<Item, std::vector<Item>, std::greater<Item>> open;
        dist[from] = 0.0;
        open.push({0.0, from});
        while (!open.empty()) {
            const auto [d, n] = open.top();
            open.pop();
            if (d > dist[n]) continue;
            if (n == to) break;
            for (const std::size_t e : touching[n]) {
                const std::size_t m = edges[e].a == n ? edges[e].b : edges[e].a;
                if (d + edges[e].length < dist[m]) {
                    dist[m] = d + edges[e].length;
                    via[m] = static_cast<long>(e);
                    open.push({dist[m], m});
                }
            }
        }
        if (dist[to] == std::numeric_limits<double>::max()) {
            routed.problem = "the trays near its ends do not join up";
            out.cables.push_back(routed);
            continue;
        }
        std::vector<std::size_t> chain{to};
        for (std::size_t n = to; n != from;) {
            const Edge& e = edges[static_cast<std::size_t>(via[n])];
            n = e.a == n ? e.b : e.a;
            chain.push_back(n);
            if (routed.stretches.empty() || routed.stretches.back() != e.stretch) routed.stretches.push_back(e.stretch);
        }
        std::reverse(chain.begin(), chain.end());
        std::reverse(routed.stretches.begin(), routed.stretches.end());
        routed.path.push_back(start.point);
        for (const std::size_t n : chain) routed.path.push_back(nodes[n]);
        routed.path.push_back(finish.point);
        routed.ok = true;
        routed.tray = dist[to] / 1000.0;
        routed.drops = (norm(sub(start.point, start.on)) + norm(sub(finish.point, finish.on))) / 1000.0;
        routed.reserve = 2.0 * reserve;
        routed.length = std::ceil((routed.tray + routed.drops + routed.reserve) * 1.05);  // 5 % for its bends and sag, whole metres
        out.total += routed.length;
        const double area = kPi / 4.0 * cables[c].diameter * cables[c].diameter;
        const double mass = cables[c].mass > 0.0 ? cables[c].mass : 0.0021 * cables[c].diameter * cables[c].diameter;
        for (const int s : routed.stretches) {
            StretchFill& f = fills[s];
            f.stretch = s;
            f.tags.push_back(cables[c].tag);
            f.area += area;
            f.mass += mass;
        }
        out.cables.push_back(routed);
    }
    for (auto& [s, f] : fills) {
        const TrayStretch& st = out.stretches[static_cast<std::size_t>(s)];
        f.fill = 100.0 * f.area / std::max(1.0, st.width * std::max(1.0, st.height - 5.0));
        f.ok = f.fill <= fillLimit + 1e-9;
        if (!f.ok) {
            out.ok = false;
            out.lines.push_back(st.label() + " (" + fixed(st.width, 0) + " x " + fixed(st.height, 0) + "): " + std::to_string(f.tags.size()) +
                                " cables fill " + fixed(f.fill, 0) + " % (at most " + fixed(fillLimit, 0) + " %) - a wider tray or a second one");
        }
        out.fills.push_back(f);
    }
    int laid = 0;
    for (const RoutedCable& r : out.cables) {
        if (r.ok) ++laid;
        else {
            out.ok = false;
            out.lines.push_back(r.cable.tag + ": " + r.problem);
        }
    }
    double worst = 0.0;
    std::string worstAt;
    for (const StretchFill& f : out.fills) {
        if (f.fill > worst) {
            worst = f.fill;
            worstAt = out.stretches[static_cast<std::size_t>(f.stretch)].label();
        }
    }
    out.lines.insert(out.lines.begin(), std::to_string(laid) + " of " + std::to_string(cables.size()) + " cables laid, " + fixed(out.total, 0) +
                                            " m in all" + (worstAt.empty() ? std::string() : "; the fullest tray " + worstAt + " at " + fixed(worst, 0) + " %"));
    return out;
}

}  // namespace ctrl3d::core::piping
