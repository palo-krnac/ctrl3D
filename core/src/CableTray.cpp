// Cable tray routes: straights, bends, tees, connectors and supports laid along a route's points
// as pipes are; the fill and the load of its cables.

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <map>
#include <sstream>

#include "ctrl3d/core/Piping.h"

namespace ctrl3d::core::piping {

namespace {

using Vec3 = std::array<double, 3>;
constexpr double kPi = 3.14159265358979323846;

Vec3 sub(const Vec3& a, const Vec3& b) { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }
Vec3 add(const Vec3& a, const Vec3& b, double k = 1.0) { return {a[0] + k * b[0], a[1] + k * b[1], a[2] + k * b[2]}; }
Vec3 scale(const Vec3& a, double k) { return {a[0] * k, a[1] * k, a[2] * k}; }
double dot(const Vec3& a, const Vec3& b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
double norm(const Vec3& a) { return std::sqrt(dot(a, a)); }
Vec3 unit(const Vec3& a) {
    const double n = norm(a);
    return n > 1e-12 ? scale(a, 1.0 / n) : Vec3{0, 0, 0};
}
Vec3 cross(const Vec3& a, const Vec3& b) { return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]}; }
Transform placedAt(const Vec3& origin, const Vec3& x, const Vec3& y) {
    const Vec3 z = cross(x, y);
    Transform t;
    t.m = {x[0], y[0], z[0], origin[0], x[1], y[1], z[1], origin[1], x[2], y[2], z[2], origin[2]};
    return t;
}
std::string fixed(double v, int digits) {
    char buffer[48];
    std::snprintf(buffer, sizeof buffer, "%.*f", digits, v);
    return buffer;
}

std::map<std::string, std::string> specOf(const PipeRoute& route) {
    std::map<std::string, std::string> spec;
    for (const PipingField& field : routeFields(route.spec)) spec[field.id] = field.value;
    const auto cables = route.spec.find("cables");
    if (cables != route.spec.end()) spec["cables"] = cables->second;
    return spec;
}

// "10x14.5, 4x22, 18": how many cables of which outside diameter.
std::vector<std::pair<int, double>> cablesOf(const std::string& text) {
    std::vector<std::pair<int, double>> out;
    std::string item;
    std::istringstream in(text);
    while (std::getline(in, item, ',')) {
        for (char& c : item) {
            if (c == ';') c = ' ';
        }
        const auto x = item.find_first_of("xX*×");
        int count = 1;
        double d = 0.0;
        if (x != std::string::npos && item.find("×") != x) {
            count = std::atoi(item.substr(0, x).c_str());
            d = std::atof(item.substr(x + 1).c_str());
        } else if (item.find("×") != std::string::npos) {
            const auto at = item.find("×");
            count = std::atoi(item.substr(0, at).c_str());
            d = std::atof(item.substr(at + std::string("×").size()).c_str());
        } else {
            d = std::atof(item.c_str());
        }
        if (count > 0 && d > 0.0) out.push_back({count, d});
    }
    return out;
}

}  // namespace

bool isTrayRoute(const PipeRoute& route) {
    const auto system = route.spec.find("system");
    return system != route.spec.end() && system->second == "tray";
}

// The class's tray fields after its "system".
std::vector<PipingField> trayRouteFields(const PipingChoice& chosen, const PipingField& system) {
    std::vector<PipingField> fields = {system};
    for (PipingField f : pipingFields(PipingKind::Tray, chosen)) {
        if (f.id != "length") fields.push_back(f);
    }
    const auto choose = [&](PipingField& field, const std::string& fallback) {
        const auto given = chosen.find(field.id);
        field.value = given != chosen.end() && std::find(field.options.begin(), field.options.end(), given->second) != field.options.end()
                          ? given->second
                          : fallback;
    };
    PipingField supports;
    supports.id = "supports";
    supports.label = "Supports";
    supports.options = {"ceiling", "wall", "floor", "none"};
    choose(supports, "ceiling");
    fields.push_back(supports);
    if (supports.value != "none") {
        PipingField spacing;
        spacing.id = "supportSpan";
        spacing.label = "Support spacing";
        spacing.options = {"1000", "1200", "1500", "2000", "2500", "3000"};
        choose(spacing, "1500");
        fields.push_back(spacing);
        if (supports.value == "ceiling") {
            PipingField rod;
            rod.id = "rod";
            rod.label = "Rods to the ceiling";
            rod.options = {"200", "300", "500", "800", "1000", "1500", "2000", "3000"};
            choose(rod, "800");
            fields.push_back(rod);
        } else if (supports.value == "wall") {
            PipingField side;
            side.id = "wallSide";
            side.label = "Wall on the";
            side.options = {"left", "right"};
            choose(side, "left");
            fields.push_back(side);
        } else {
            PipingField post;
            post.id = "post";
            post.label = "Post to the floor";
            post.options = {"100", "200", "300", "500", "800", "1000", "1500"};
            choose(post, "300");
            fields.push_back(post);
        }
    }
    PipingField fill;
    fill.id = "fillLimit";
    fill.label = "Fill at most";
    fill.options = {"30", "40", "50", "60"};
    choose(fill, "40");
    fields.push_back(fill);
    return fields;
}

RoutePlan planTrayRoute(const PipeRoute& route) {
    RoutePlan plan;
    const auto spec = specOf(route);
    const auto get = [&](const char* k) {
        const auto it = spec.find(k);
        return it == spec.end() ? std::string() : it->second;
    };
    const PipingChoice profile = {{"type", get("type")}, {"width", get("width")}, {"height", get("height")}, {"finish", get("finish")},
                                  {"cover", get("cover")}};
    const double width = std::atof(get("width").c_str()), height = std::atof(get("height").c_str());
    const double spacing = std::atof(get("supportSpan").c_str());
    const std::string supports = get("supports");
    const Vec3 up0 = {0, 1, 0};
    // Its pieces at a place: a straight, a fitting, a connector, a support.
    const auto put = [&](PipingKind kind, PipingChoice choice, const Vec3& origin, const Vec3& x, const Vec3& y, int run) {
        RoutePiece piece;
        piece.kind = kind;
        piece.choice = completeChoice(kind, choice);
        piece.name = pipingDesignation(kind, piece.choice);
        piece.placement = placedAt(origin, x, y);
        piece.run = run;
        plan.pieces.push_back(piece);
    };
    const auto withProfile = [&](PipingChoice c, double w) {
        for (const auto& [k, v] : profile) c.emplace(k, v);
        c["width"] = fixed(w, 0);
        return c;
    };
    const auto bendRadius = [&](double w, const std::string& type) {
        return type == "flat" ? w / 2.0 + std::max(150.0, w / 2.0) : 300.0 + (type == "down" ? height : 0.0);
    };
    // Where runs branch off: on which run's which leg, how far along, which way, how wide.
    struct Branch {
        std::size_t leg;
        double at;
        Vec3 way;
        double width;
        int run;
    };
    std::vector<std::vector<Branch>> branches(route.runs.size());
    std::vector<Vec3> startUp(route.runs.size(), up0);
    std::vector<double> startCut(route.runs.size(), 0.0);
    std::vector<std::vector<Vec3>> legUps(route.runs.size());
    const auto widthOf = [&](const PipeRun& run) {
        const double w = run.size.empty() ? width : std::atof(run.size.c_str());
        return w > 0.0 ? w : width;
    };
    for (std::size_t r = 0; r < route.runs.size(); ++r) {
        const PipeRun& run = route.runs[r];
        std::vector<Vec3> pts;
        for (const auto& p : run.points) {
            if (pts.empty() || norm(sub(p, pts.back())) > 1.0) pts.push_back(p);
        }
        const std::string label = route.runs.size() > 1 ? "run " + std::to_string(r + 1) + ": " : std::string();
        if (pts.size() < 2) {
            plan.problems.push_back(label + "two points at least");
            continue;
        }
        const double w = widthOf(run);
        const int ri = static_cast<int>(r);
        // Its legs, the up of each (the tray's open side), the bends between them.
        std::vector<Vec3> dirs;
        std::vector<double> lengths;
        for (std::size_t i = 0; i + 1 < pts.size(); ++i) {
            dirs.push_back(unit(sub(pts[i + 1], pts[i])));
            lengths.push_back(norm(sub(pts[i + 1], pts[i])));
        }
        std::vector<Vec3> ups(dirs.size());
        ups[0] = startUp[r];
        if (std::fabs(dot(dirs[0], ups[0])) > 0.9) {
            // Starting up a riser: its back to the wall it climbs, away from where it goes next.
            Vec3 next = dirs.size() > 1 ? dirs[1] : Vec3{1, 0, 0};
            next = unit(sub(next, scale(dirs[0], dot(next, dirs[0]))));
            ups[0] = norm(next) > 0.5 ? scale(next, -1.0) : Vec3{1, 0, 0};
        }
        std::vector<double> cutIn(dirs.size(), 0.0), cutOut(dirs.size(), 0.0);
        cutIn[0] = startCut[r];
        for (std::size_t i = 1; i < dirs.size(); ++i) {
            const Vec3 d1 = dirs[i - 1], d2 = dirs[i], u = ups[i - 1];
            const double angle = std::acos(std::clamp(dot(d1, d2), -1.0, 1.0));
            const std::string at = label + "point " + std::to_string(i + 1);
            if (angle < 0.5 * kPi / 180.0) {
                ups[i] = u;
                continue;
            }
            const Vec3 side = cross(d1, u);  // the part's +Z
            std::string type;
            if (std::fabs(dot(d2, u)) < 1e-3) type = "flat";
            else if (std::fabs(dot(d2, side)) < 1e-3) type = dot(d2, u) > 0.0 ? "up" : "down";
            else {
                plan.problems.push_back(at + ": the tray turns two ways at once - split it into a flat and a riser bend");
                ups[i] = u;
                continue;
            }
            const double r0 = bendRadius(w, type);
            const double tangent = r0 * std::tan(angle / 2.0);
            cutOut[i - 1] = tangent;
            cutIn[i] = tangent;
            std::string degrees = fixed(angle * 180.0 / kPi, 1);
            if (degrees.size() > 2 && degrees.substr(degrees.size() - 2) == ".0") degrees.resize(degrees.size() - 2);
            const PipingChoice bend = withProfile({{"fitting", type}, {"angle", degrees}}, w);
            const Vec3 corner = pts[i];
            if (type == "flat") {
                ups[i] = u;
                if (dot(d2, side) > 0.0) put(PipingKind::TrayFitting, bend, add(corner, d1, -tangent), d1, u, ri);
                else put(PipingKind::TrayFitting, bend, add(corner, d2, tangent), scale(d2, -1.0), u, ri);
            } else {
                put(PipingKind::TrayFitting, bend, add(corner, d1, -tangent), d1, u, ri);
                ups[i] = type == "up" ? unit(sub(scale(u, std::cos(angle)), scale(d1, std::sin(angle))))
                                      : unit(add(scale(u, std::cos(angle)), d1, std::sin(angle)));
            }
            // A level leg the wrong way up.
            if (std::fabs(dirs[i][1]) < 0.1 && ups[i][1] < 0.9) {
                plan.problems.push_back(at + ": after it the tray would lie on its side or upside down - turn it with a flat bend "
                                             "before the riser instead");
            }
        }
        legUps[r] = ups;
        // The runs that branch off this one: their tees, cut out of its legs.
        for (std::size_t b = r + 1; b < route.runs.size(); ++b) {
            const PipeRun& other = route.runs[b];
            if (other.points.size() < 2) continue;
            const Vec3 p = other.points.front();
            for (std::size_t i = 0; i < dirs.size(); ++i) {
                const Vec3 rel = sub(p, pts[i]);
                const double s = dot(rel, dirs[i]);
                if (s < 0.0 || s > lengths[i] || norm(sub(rel, scale(dirs[i], s))) > 1.0) continue;
                if (s < 1.0 || s > lengths[i] - 1.0) break;  // off its end: a run going on, not a branch
                const Vec3 way = unit(sub(other.points[1], p));
                if (std::fabs(dot(way, ups[i])) > 1e-3 || std::fabs(dot(way, dirs[i])) > 1e-3) {
                    plan.problems.push_back("run " + std::to_string(b + 1) + ": a branch leaves its tray level and square to it");
                    break;
                }
                branches[r].push_back({i, s, way, widthOf(other), static_cast<int>(b)});
                startUp[b] = ups[i];
                startCut[b] = w / 2.0 + 150.0;
                break;
            }
        }
        // The straights between the bends (and the tees): 3 m lengths and the rest, a connector at
        // each joint; supports along the way.
        for (std::size_t i = 0; i < dirs.size(); ++i) {
            const Vec3 d = dirs[i], u = ups[i];
            std::vector<std::pair<double, double>> free = {{cutIn[i], lengths[i] - cutOut[i]}};
            if (free.front().second - free.front().first < -1.0) {
                plan.problems.push_back(label + "leg " + std::to_string(i + 1) + " is " + fixed(-(free.front().second - free.front().first), 0) +
                                        " mm too short for its bends");
                continue;
            }
            for (const Branch& br : branches[r]) {
                if (br.leg != i) continue;
                const double half = (br.width + 2.0 * 150.0) / 2.0;
                const Vec3 centre = add(pts[i], d, br.at);
                const PipingChoice tee = withProfile({{"fitting", "tee"}, {"branch", fixed(br.width, 0)}}, w);
                const Vec3 side = cross(d, u);
                if (dot(br.way, side) > 0.0) put(PipingKind::TrayFitting, tee, add(centre, d, -half), d, u, ri);
                else put(PipingKind::TrayFitting, tee, add(centre, d, half), scale(d, -1.0), u, ri);
                // Split the free stretch round it.
                std::vector<std::pair<double, double>> split;
                for (const auto& [a, b] : free) {
                    if (br.at - half <= a || br.at + half >= b) {
                        if (br.at + half <= a || br.at - half >= b) split.push_back({a, b});
                        else plan.problems.push_back(label + "a branch at " + fixed(br.at, 0) + " mm on leg " + std::to_string(i + 1) +
                                                     " is too near a bend for its tee");
                        continue;
                    }
                    split.push_back({a, br.at - half});
                    split.push_back({br.at + half, b});
                }
                free = split;
            }
            const PipingChoice connector = withProfile({{"fitting", "connector"}}, w);
            for (const auto& [a, b] : free) {
                // A connector at each joint: where a bend or a tee meets it, between its lengths, at
                // the next leg's straight; none at the run's own ends.
                if (a > 0.5) put(PipingKind::TrayFitting, connector, add(pts[i], d, a), d, u, ri);
                double at = a;
                while (b - at > 0.5) {
                    const double piece = std::min(3000.0, b - at);
                    if (at > a) put(PipingKind::TrayFitting, connector, add(pts[i], d, at), d, u, ri);
                    put(PipingKind::Tray, withProfile({{"length", fixed(piece, 0)}}, w), add(pts[i], d, at), d, u, ri);
                    plan.pipeLength += piece;
                    at += piece;
                }
                if (b < lengths[i] - 0.5 || i + 1 < dirs.size()) put(PipingKind::TrayFitting, connector, add(pts[i], d, b), d, u, ri);
            }
            // Supports: spread evenly along the leg's straights at no more than the spacing.
            if (supports == "none" || !(spacing > 0.0)) continue;
            const bool riser = std::fabs(d[1]) > 0.9;
            const bool level = std::fabs(d[1]) < 0.1 && u[1] > 0.9;
            if (!riser && !level) continue;
            const double span = riser ? std::min(spacing, 1500.0) : spacing;
            for (const auto& [a, b] : free) {
                if (b - a < 1.0) continue;
                const int n = std::max(1, static_cast<int>(std::ceil((b - a) / span - 1e-9)));
                for (int k = 0; k < n; ++k) {
                    const double s = a + (k + 0.5) * (b - a) / n;
                    PipingChoice support = {{"support", riser ? "riser" : supports}, {"width", fixed(w, 0)}, {"height", fixed(height, 0)},
                                            {"finish", get("finish") == "stainless" ? "stainless" : "hdg"}};
                    if (supports == "ceiling") support["rod"] = get("rod");
                    if (supports == "floor") support["post"] = get("post");
                    const bool left = supports == "wall" && get("wallSide") == "left" && !riser;
                    put(PipingKind::TraySupport, support, add(pts[i], d, s), left ? scale(d, -1.0) : d, u, ri);
                }
            }
        }
    }
    return plan;
}

TrayCheck routeTrayCheck(const PipeRoute& route) {
    TrayCheck c;
    const auto spec = specOf(route);
    const auto get = [&](const char* k) {
        const auto it = spec.find(k);
        return it == spec.end() ? std::string() : it->second;
    };
    const double w = std::atof(get("width").c_str()), h = std::atof(get("height").c_str());
    // The space for cables: the width by the side's height less what the lips and the bottom take.
    c.area = w * std::max(0.0, h - 5.0);
    for (const auto& [n, d] : cablesOf(get("cables"))) {
        c.count += n;
        c.cables += n * kPi / 4.0 * d * d;
        // About the weight of copper-cored PVC cables of that outside diameter.
        c.cableMass += n * 0.0021 * d * d;
    }
    c.fill = c.area > 0.0 ? 100.0 * c.cables / c.area : 0.0;
    c.limit = std::atof(get("fillLimit").c_str());
    // The tray's own weight per metre.
    const double t = get("type") == "mesh" ? 0.0 : w <= 100.0 ? 0.75 : w <= 300.0 ? 1.0 : w <= 500.0 ? 1.25 : 1.5;
    if (get("type") == "mesh") c.trayMass = ((w + 2.0 * h) / 50.0 + 1.0 + (w + 2.0 * h) * 10.0 / 1000.0) * kPi / 4.0 * 16.0 * 1e-6 * 7850.0;
    else c.trayMass = (w + 2.0 * h + 16.0) * (get("type") == "ladder" ? 1.5 * 0.7 : t) * 1e-6 * 7850.0 * (get("type") == "perforated" ? 0.85 : 1.0);
    if (get("cover") == "yes") c.trayMass += (w + 30.0) * std::max(0.75, t) * 1e-6 * 7850.0;
    c.spacing = std::atof(get("supportSpan").c_str());
    c.perSupport = (c.trayMass + c.cableMass) * 9.81 * c.spacing / 1000.0;
    if (c.count > 0) {
        c.ok = c.fill <= c.limit;
        c.lines.push_back(std::to_string(c.count) + " cables fill " + fixed(c.fill, 0) + " % of the tray " + fixed(w, 0) + " x " + fixed(h, 0) +
                          " (at most " + fixed(c.limit, 0) + " %)" + (c.ok ? "" : " - too full: a wider or a higher tray, or a second one"));
    }
    c.lines.push_back("Load " + fixed(c.trayMass + c.cableMass, 1) + " kg/m (tray " + fixed(c.trayMass, 1) + ", cables " + fixed(c.cableMass, 1) + ")" +
                      (c.spacing > 0.0 ? ", " + fixed(c.perSupport / 1000.0, 2) + " kN on each support at " + fixed(c.spacing / 1000.0, 1) +
                                             " m - within the maker's safe working load for that span (EN 61537)?"
                                       : std::string()));
    return c;
}

}  // namespace ctrl3d::core::piping
