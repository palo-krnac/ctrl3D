// HVAC duct routes: straights, bends, tees, reducers, dampers, outlets and hangers laid along a
// route's points as pipes are; the air's velocities and pressure drops.

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <functional>
#include <map>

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
// Turns v about the unit axis n by angle (Rodrigues).
Vec3 turn(const Vec3& v, const Vec3& n, double angle) {
    const double c = std::cos(angle), s = std::sin(angle);
    return add(add(scale(v, c), cross(n, v), s), n, dot(n, v) * (1.0 - c));
}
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
    const auto flows = route.spec.find("flows");
    if (flows != route.spec.end()) spec["flows"] = flows->second;
    return spec;
}

// A run's duct: round (its diameter) or rectangular (its width across, its height up).
struct Size {
    bool round = true;
    double d = 0.0, w = 0.0, h = 0.0;
    double area() const { return round ? kPi / 4.0 * d * d * 1e-6 : w * h * 1e-6; }  // m²
    double hydraulic() const { return round ? d : 2.0 * w * h / (w + h); }             // mm
    std::string name() const {
        return round ? "Ø" + fixed(d, 0) : fixed(w, 0) + "x" + fixed(h, 0);
    }
    PipingChoice choice(const std::string& material) const {
        PipingChoice c{{"shape", round ? "round" : "rect"}, {"material", material}};
        if (round) c["diameter"] = fixed(d, 0);
        else {
            c["width"] = fixed(w, 0);
            c["height"] = fixed(h, 0);
        }
        return c;
    }
};

// The size a run takes: its own ("250", "400x200") or the route's.
Size sizeOf(const std::map<std::string, std::string>& spec, const PipeRun& run) {
    const auto get = [&](const char* k) {
        const auto it = spec.find(k);
        return it == spec.end() ? std::string() : it->second;
    };
    Size s;
    s.round = get("shape") != "rect";
    s.d = std::atof(get("diameter").c_str());
    s.w = std::atof(get("width").c_str());
    s.h = std::atof(get("height").c_str());
    if (!run.size.empty()) {
        const auto x = run.size.find_first_of("xX");
        if (x != std::string::npos) {
            s.round = false;
            s.w = std::atof(run.size.substr(0, x).c_str());
            s.h = std::atof(run.size.substr(x + 1).c_str());
        } else {
            s.round = true;
            s.d = std::atof(run.size.c_str() + (run.size.rfind("Ø", 0) == 0 ? std::string("Ø").size() : 0));
        }
    }
    if (s.round && !(s.d > 0.0)) s.d = 250.0;
    if (!s.round && !(s.w > 0.0 && s.h > 0.0)) {
        s.w = 400.0;
        s.h = 200.0;
    }
    return s;
}

double bendRadius(const Size& s, double inPlane) { return s.round ? std::max(s.d, 100.0) : inPlane / 2.0 + 100.0; }

// The route's tree: which run starts where on which (a branch off a leg, or going on from an end).
struct Link {
    int parent = -1;
    std::size_t leg = 0;
    double at = 0.0;
    bool goesOn = false;  // from its parent's end
};
std::vector<Link> linksOf(const PipeRoute& route) {
    std::vector<Link> links(route.runs.size());
    for (std::size_t b = 1; b < route.runs.size(); ++b) {
        if (route.runs[b].points.empty()) continue;
        const Vec3 p = route.runs[b].points.front();
        for (std::size_t r = 0; r < b && links[b].parent < 0; ++r) {
            const auto& pts = route.runs[r].points;
            for (std::size_t i = 0; i + 1 < pts.size(); ++i) {
                const Vec3 d = sub(pts[i + 1], pts[i]);
                const double l = norm(d);
                if (l < 1e-6) continue;
                const double s = dot(sub(p, pts[i]), d) / l;
                if (s < -1.0 || s > l + 1.0 || norm(sub(sub(p, pts[i]), scale(d, s / l))) > 1.0) continue;
                links[b].parent = static_cast<int>(r);
                links[b].leg = i;
                links[b].at = s;
                links[b].goesOn = i + 2 == pts.size() && s > l - 1.0;
                break;
            }
        }
    }
    return links;
}

}  // namespace

bool isDuctRoute(const PipeRoute& route) {
    const auto system = route.spec.find("system");
    return system != route.spec.end() && system->second == "duct";
}

// The class's duct fields after its "system".
std::vector<PipingField> ductRouteFields(const PipingChoice& chosen, const PipingField& system) {
    std::vector<PipingField> fields = {system};
    for (PipingField f : pipingFields(PipingKind::Duct, chosen)) {
        if (f.id != "length") fields.push_back(f);
    }
    const auto choose = [&](PipingField& field, const std::string& fallback) {
        const auto given = chosen.find(field.id);
        field.value = given != chosen.end() && std::find(field.options.begin(), field.options.end(), given->second) != field.options.end()
                          ? given->second
                          : fallback;
    };
    const auto add = [&](const char* id, const char* label, std::vector<std::string> options, const char* fallback) {
        PipingField f;
        f.id = id;
        f.label = label;
        f.options = std::move(options);
        choose(f, fallback);
        fields.push_back(f);
        return f.value;
    };
    add("airflow", "Airflow", {"100", "150", "200", "300", "400", "500", "600", "800", "1000", "1200", "1500", "2000", "2500", "3000", "4000",
                               "5000", "6000", "8000", "10000", "12000", "15000", "20000", "25000", "30000"},
        "1000");
    add("terminals", "Outlets on the ends", {"auto", "none", "cap"}, "auto");
    add("dampers", "Dampers", {"branches", "none"}, "branches");
    add("silencer", "Silencer at the start", {"none", "600", "900", "1200", "1500"}, "none");
    add("maxVelocity", "Velocity at most", {"3", "4", "5", "6", "7", "8", "10", "12"}, "6");
    if (add("hangers", "Hangers", {"ceiling", "none"}, "ceiling") == "ceiling") {
        add("hangerSpan", "Hanger spacing", {"1500", "2000", "2500", "3000"}, "2500");
        add("rod", "Rods to the ceiling", {"100", "200", "300", "500", "800", "1000", "1500", "2000"}, "500");
    }
    return fields;
}

RoutePlan planDuctRoute(const PipeRoute& route) {
    RoutePlan plan;
    const auto spec = specOf(route);
    const auto get = [&](const char* k) {
        const auto it = spec.find(k);
        return it == spec.end() ? std::string() : it->second;
    };
    const std::string material = get("material");
    const auto put = [&](PipingKind kind, PipingChoice choice, const Vec3& origin, const Vec3& x, const Vec3& y, int run) {
        RoutePiece piece;
        piece.kind = kind;
        piece.choice = completeChoice(kind, choice);
        piece.name = pipingDesignation(kind, piece.choice);
        piece.placement = placedAt(origin, x, y);
        piece.run = run;
        plan.pieces.push_back(piece);
    };
    const std::vector<Link> links = linksOf(route);
    std::vector<Vec3> startUp(route.runs.size(), {0, 1, 0});
    std::vector<double> startCut(route.runs.size(), 0.0);
    std::vector<bool> continued(route.runs.size(), false);
    for (std::size_t b = 0; b < route.runs.size(); ++b) {
        if (links[b].parent >= 0 && links[b].goesOn) continued[static_cast<std::size_t>(links[b].parent)] = true;
    }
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
        const Size size = sizeOf(spec, run);
        const int ri = static_cast<int>(r);
        std::vector<Vec3> dirs;
        std::vector<double> lengths;
        for (std::size_t i = 0; i + 1 < pts.size(); ++i) {
            dirs.push_back(unit(sub(pts[i + 1], pts[i])));
            lengths.push_back(norm(sub(pts[i + 1], pts[i])));
        }
        // Its "up" (a rectangular duct's height) along the legs, carried round the bends.
        std::vector<Vec3> ups(dirs.size());
        ups[0] = startUp[r];
        if (std::fabs(dot(dirs[0], ups[0])) > 0.9) {
            Vec3 next = dirs.size() > 1 ? dirs[1] : Vec3{1, 0, 0};
            next = unit(sub(next, scale(dirs[0], dot(next, dirs[0]))));
            ups[0] = norm(next) > 0.5 ? next : Vec3{1, 0, 0};
        }
        ups[0] = unit(sub(ups[0], scale(dirs[0], dot(ups[0], dirs[0]))));
        std::vector<double> cutIn(dirs.size(), 0.0), cutOut(dirs.size(), 0.0);
        cutIn[0] = startCut[r];
        // A silencer at the first run's start (after the fan).
        if (r == 0 && links[r].parent < 0 && get("silencer") != "none" && !get("silencer").empty()) {
            PipingChoice silencer = size.choice(material);
            silencer["fitting"] = "silencer";
            silencer["length"] = get("silencer");
            put(PipingKind::DuctFitting, silencer, add(pts[0], dirs[0], cutIn[0]), dirs[0], ups[0], ri);
            cutIn[0] += std::atof(get("silencer").c_str());
        }
        // Its start on its parent: a reducer where it goes on smaller; a damper on a branch.
        if (links[r].parent >= 0) {
            const Size parent = sizeOf(spec, route.runs[static_cast<std::size_t>(links[r].parent)]);
            if (links[r].goesOn && (parent.round != size.round || std::fabs(parent.d - size.d) > 0.5 || std::fabs(parent.w - size.w) > 0.5 ||
                                    std::fabs(parent.h - size.h) > 0.5)) {
                if (parent.round != size.round) {
                    plan.problems.push_back(label + "a round duct cannot go on from a rectangular one here - add a transition by hand");
                } else {
                    PipingChoice reducer = parent.choice(material);
                    reducer["fitting"] = "reducer";
                    if (size.round) reducer["small"] = fixed(size.d, 0);
                    else {
                        reducer["smallWidth"] = fixed(size.w, 0);
                        reducer["smallHeight"] = fixed(size.h, 0);
                    }
                    put(PipingKind::DuctFitting, reducer, pts[0], dirs[0], ups[0], ri);
                    cutIn[0] += 300.0;
                }
            }
            if (!links[r].goesOn && get("dampers") == "branches") {
                put(PipingKind::DuctDamper, size.choice(material), add(pts[0], dirs[0], cutIn[0]), dirs[0], ups[0], ri);
                cutIn[0] += 200.0;
            }
        }
        for (std::size_t i = 1; i < dirs.size(); ++i) {
            const Vec3 d1 = dirs[i - 1], d2 = dirs[i], u = ups[i - 1];
            const double angle = std::acos(std::clamp(dot(d1, d2), -1.0, 1.0));
            if (angle < 0.5 * kPi / 180.0) {
                ups[i] = u;
                continue;
            }
            const Vec3 toward = unit(sub(d2, scale(d1, dot(d1, d2))));  // the part's +Z
            const Vec3 side = cross(d1, u);
            PipingChoice bend = size.choice(material);
            double inPlane = size.d;
            Vec3 y = cross(toward, d1);
            if (!size.round) {
                if (std::fabs(dot(toward, side)) > 0.999) {
                    inPlane = size.w;
                } else if (std::fabs(dot(toward, u)) > 0.999) {
                    // Turning up or down: the height lies in the bend's plane.
                    inPlane = size.h;
                    bend["width"] = fixed(size.h, 0);
                    bend["height"] = fixed(size.w, 0);
                } else {
                    plan.problems.push_back(label + "point " + std::to_string(i + 1) +
                                            ": the rectangular duct turns two ways at once - split it into two bends");
                    ups[i] = u;
                    continue;
                }
            }
            const double r0 = bendRadius(size, inPlane);
            const double tangent = r0 * std::tan(angle / 2.0);
            cutOut[i - 1] = tangent;
            cutIn[i] = tangent;
            std::string degrees = fixed(angle * 180.0 / kPi, 1);
            if (degrees.size() > 2 && degrees.substr(degrees.size() - 2) == ".0") degrees.resize(degrees.size() - 2);
            bend["fitting"] = "bend";
            bend["angle"] = degrees;
            put(PipingKind::DuctFitting, bend, add(pts[i], d1, -tangent), d1, y, ri);
            ups[i] = unit(turn(u, unit(cross(d1, d2)), angle));
        }
        // The runs branching off it: their tees, cut out of its legs.
        struct Tee {
            std::size_t leg;
            double at;
            Vec3 way;
            double branch;          // a round one's diameter
            double bx = 0.0, by = 0.0;  // a rectangular one's: along the main, across it
        };
        std::vector<Tee> tees;
        for (std::size_t b = r + 1; b < route.runs.size(); ++b) {
            if (links[b].parent != ri || links[b].goesOn) continue;
            const Size other = sizeOf(spec, route.runs[b]);
            const Link& link = links[b];
            const auto& op = route.runs[b].points;
            if (op.size() < 2) continue;
            const Vec3 way = unit(sub(op[1], op[0]));
            if (std::fabs(dot(way, dirs[link.leg])) > 1e-3) {
                plan.problems.push_back("run " + std::to_string(b + 1) + ": a branch leaves its duct square to it");
                continue;
            }
            startUp[b] = std::fabs(dot(ups[link.leg], way)) > 0.9 ? dirs[link.leg] : ups[link.leg];
            if (!size.round && !other.round) {
                // A rectangular branch off a rectangular duct: its height along its up (the main's up
                // off a side, the main's axis off the top or the bottom).
                const bool top = std::fabs(dot(ups[link.leg], way)) > 0.9;
                const double bx = top ? other.h : other.w, by = top ? other.w : other.h;
                const double across = top ? size.w : size.h;
                if (by > across + 0.5) {
                    plan.problems.push_back("run " + std::to_string(b + 1) + ": the branch is bigger than the duct it leaves");
                    continue;
                }
                tees.push_back({link.leg, link.at, way, 0.0, bx, by});
            } else {
                // A round branch (a rectangular one off a round duct takes the round one of its smaller side).
                const double branch = other.round ? other.d : std::min(other.w, other.h);
                const double limit = size.round ? size.d : std::min(size.w, size.h);
                if (branch > limit + 0.5) {
                    plan.problems.push_back("run " + std::to_string(b + 1) + ": the branch is bigger than the duct it leaves");
                    continue;
                }
                tees.push_back({link.leg, link.at, way, branch});
            }
            startCut[b] = (size.round ? size.d : (std::fabs(dot(way, ups[link.leg])) > 0.9 ? size.h : size.w)) / 2.0 + 100.0;
        }
        for (std::size_t b = r + 1; b < route.runs.size(); ++b) {
            if (links[b].parent == ri && links[b].goesOn) startUp[b] = ups.back();
        }
        const double piece = size.round ? 3000.0 : 1500.0;
        const double span = std::atof(get("hangerSpan").c_str());
        for (std::size_t i = 0; i < dirs.size(); ++i) {
            const Vec3 d = dirs[i], u = ups[i];
            std::vector<std::pair<double, double>> free = {{cutIn[i], lengths[i] - cutOut[i]}};
            if (free.front().second - free.front().first < -1.0) {
                plan.problems.push_back(label + "leg " + std::to_string(i + 1) + " is " + fixed(-(free.front().second - free.front().first), 0) +
                                        " mm too short for its fittings");
                continue;
            }
            for (const Tee& t : tees) {
                if (t.leg != i) continue;
                const double half = ((t.bx > 0.0 ? t.bx : t.branch) + 200.0) / 2.0;
                const Vec3 centre = add(pts[i], d, t.at);
                PipingChoice tee = size.choice(material);
                tee["fitting"] = "tee";
                if (t.bx > 0.0) {
                    tee["branchShape"] = "rect";
                    tee["branchWidth"] = fixed(t.bx, 0);
                    tee["branchHeight"] = fixed(t.by, 0);
                } else {
                    tee["branch"] = fixed(t.branch, 0);
                }
                // The branch out of the side it leaves: a rectangular duct's width or height.
                if (!size.round && std::fabs(dot(t.way, u)) > 0.9) {
                    tee["width"] = fixed(size.h, 0);
                    tee["height"] = fixed(size.w, 0);
                }
                put(PipingKind::DuctFitting, tee, add(centre, d, -half), d, cross(t.way, d), ri);
                std::vector<std::pair<double, double>> split;
                for (const auto& [a, b] : free) {
                    if (t.at - half <= a || t.at + half >= b) {
                        if (t.at + half <= a || t.at - half >= b) split.push_back({a, b});
                        else plan.problems.push_back(label + "a branch at " + fixed(t.at, 0) + " mm on leg " + std::to_string(i + 1) +
                                                     " is too near a fitting for its tee");
                        continue;
                    }
                    split.push_back({a, t.at - half});
                    split.push_back({t.at + half, b});
                }
                free = split;
            }
            for (const auto& [a, b] : free) {
                double at = a;
                while (b - at > 0.5) {
                    const double l = std::min(piece, b - at);
                    PipingChoice straight = size.choice(material);
                    straight["length"] = fixed(l, 0);
                    put(PipingKind::Duct, straight, add(pts[i], d, at), d, u, ri);
                    plan.pipeLength += l;
                    at += l;
                }
            }
            // Hangers on its level legs, spread evenly.
            if (get("hangers") != "ceiling" || !(span > 0.0) || std::fabs(d[1]) > 0.1 || u[1] < 0.9) continue;
            for (const auto& [a, b] : free) {
                if (b - a < 300.0) continue;
                const int n = std::max(1, static_cast<int>(std::ceil((b - a) / span - 1e-9)));
                for (int k = 0; k < n; ++k) {
                    PipingChoice hanger = size.choice(material);
                    hanger["rod"] = get("rod");
                    put(PipingKind::DuctHanger, hanger, add(pts[i], d, a + (k + 0.5) * (b - a) / n), d, u, ri);
                }
            }
        }
        // Its end: an outlet (or a cap) unless another run goes on from it.
        const std::string terminals = get("terminals");
        if (!continued[r] && terminals != "none" && run.finish != "nozzle" && run.finish != "flange") {
            const Vec3 end = pts.back(), d = dirs.back();
            PipingChoice c = size.choice(material);
            if (terminals == "cap") {
                c["fitting"] = "cap";
                put(PipingKind::DuctFitting, c, add(end, d, -60.0), d, ups.back(), ri);
            } else {
                c["terminal"] = size.round ? (size.d <= 200.0 && std::fabs(d[1]) > 0.9 ? "valve" : "diffuser") : "grille";
                put(PipingKind::DuctTerminal, c, add(end, d, size.round && c["terminal"] == "diffuser" ? -120.0 : -60.0), d, ups.back(), ri);
            }
        }
    }
    return plan;
}

DuctCheck routeDuctCheck(const PipeRoute& route) {
    DuctCheck c;
    const auto spec = specOf(route);
    const auto get = [&](const char* k) {
        const auto it = spec.find(k);
        return it == spec.end() ? std::string() : it->second;
    };
    const double flow = std::atof(get("airflow").c_str()) / 3600.0;  // m³/s
    const double limit = std::atof(get("maxVelocity").c_str());
    c.airflow = flow * 3600.0;
    const std::vector<Link> links = linksOf(route);
    const std::size_t n = route.runs.size();
    // Each open end (an outlet) takes air by its duct's area; a run carries what flows past it.
    std::vector<Size> sizes(n);
    std::vector<bool> outlet(n, true);
    for (std::size_t r = 0; r < n; ++r) {
        sizes[r] = sizeOf(spec, route.runs[r]);
        if (links[r].parent >= 0 && links[r].goesOn) outlet[static_cast<std::size_t>(links[r].parent)] = false;
    }
    // The outlets' own airflows: those given ("2:300, 3:450" - run: m³/h), the rest sharing what is
    // left by their ducts' areas.
    std::map<std::size_t, double> given;
    {
        std::string item;
        const std::string text = get("flows");
        std::size_t from = 0;
        while (from <= text.size()) {
            const std::size_t comma = text.find_first_of(",;", from);
            item = text.substr(from, comma == std::string::npos ? std::string::npos : comma - from);
            const auto colon = item.find(':');
            if (colon != std::string::npos) {
                const int run = std::atoi(item.substr(0, colon).c_str());
                const double q = std::atof(item.substr(colon + 1).c_str());
                if (run >= 1 && static_cast<std::size_t>(run) <= n && q > 0.0) given[static_cast<std::size_t>(run - 1)] = q / 3600.0;
            }
            if (comma == std::string::npos) break;
            from = comma + 1;
        }
    }
    double fixedFlow = 0.0, freeArea = 0.0;
    for (std::size_t r = 0; r < n; ++r) {
        if (!outlet[r]) continue;
        const auto g = given.find(r);
        if (g != given.end()) fixedFlow += g->second;
        else freeArea += sizes[r].area();
    }
    double share = 0.0;
    if (freeArea > 0.0) {
        if (fixedFlow > flow + 1e-9) c.lines.push_back("The outlets given take " + fixed(fixedFlow * 3600.0, 0) + " m³/h, more than the " + fixed(flow * 3600.0, 0) + " m³/h of the route");
        share = std::max(0.0, flow - fixedFlow) / freeArea;
    } else if (fixedFlow > 0.0 && std::fabs(fixedFlow - flow) > 1e-6) {
        c.lines.push_back("The outlets add up to " + fixed(fixedFlow * 3600.0, 0) + " m³/h (the route's airflow says " + fixed(flow * 3600.0, 0) + ")");
        c.airflow = fixedFlow * 3600.0;
    }
    std::vector<double> weight(n, 0.0);
    std::function<double(std::size_t)> total = [&](std::size_t r) {
        double q = 0.0;
        if (outlet[r]) {
            const auto g = given.find(r);
            q = g != given.end() ? g->second : sizes[r].area() * share;
        }
        for (std::size_t b = 0; b < n; ++b) {
            if (links[b].parent == static_cast<int>(r)) q += total(b);
        }
        weight[r] = q;
        return q;
    };
    double all = 0.0;
    for (std::size_t r = 0; r < n; ++r) {
        if (links[r].parent < 0) all += total(r);
    }
    if (!(all > 0.0)) return c;
    const double perWeight = 1.0;
    const double rho = 1.2, nu = 15.1e-6, roughness = 0.15e-3;  // air at 20 °C; galvanized sheet
    // Friction per metre (Pa/m) for a flow through a size (Darcy, Swamee-Jain).
    const auto friction = [&](double q, const Size& s) {
        const double v = q / s.area(), dh = s.hydraulic() / 1000.0;
        const double re = std::max(1.0, v * dh / nu);
        const double lambda = re < 2300.0 ? 64.0 / re : 0.25 / std::pow(std::log10(roughness / (3.7 * dh) + 5.74 / std::pow(re, 0.9)), 2.0);
        return lambda / dh * rho * v * v / 2.0;
    };
    const auto dynamic = [&](double q, const Size& s) {
        const double v = q / s.area();
        return rho * v * v / 2.0;
    };
    // The pressure at each run's start, from the fan; then down each run to its end.
    std::vector<double> atStart(n, 0.0);
    std::vector<double> ductPart(n, 0.0), fittingPart(n, 0.0);
    struct Outlet {
        std::size_t run;
        double pressure, ducts, fittings, outlet;
    };
    std::vector<Outlet> outlets;
    for (std::size_t r = 0; r < n; ++r) {
        const auto& pts = route.runs[r].points;
        if (pts.size() < 2) continue;
        const Size& s = sizes[r];
        const double q0 = weight[r] * perWeight;
        double p = 0.0, ducts = 0.0, fittings = 0.0;
        if (links[r].parent >= 0) {
            const std::size_t parent = static_cast<std::size_t>(links[r].parent);
            p = atStart[r];
            ducts = ductPart[r];
            fittings = fittingPart[r];
            if (!(fittings > 0.0 || ducts > 0.0) && route.runs[parent].points.size() < 2) continue;
            if (!links[r].goesOn) {
                // Into the branch (ζ 0.8 on its velocity), through its damper (ζ 0.5 open).
                fittings += (0.8 + (get("dampers") == "branches" ? 0.5 : 0.0)) * dynamic(q0, s);
            }
        }
        // Its legs: the flow drops after each branch taken off it.
        std::vector<std::pair<double, double>> offtakes;  // (distance along, flow)
        double along = 0.0;
        std::vector<double> legStart;
        for (std::size_t i = 0; i + 1 < pts.size(); ++i) {
            legStart.push_back(along);
            along += norm(sub(pts[i + 1], pts[i]));
        }
        for (std::size_t b = 0; b < n; ++b) {
            if (links[b].parent == static_cast<int>(r) && !links[b].goesOn) offtakes.push_back({legStart[links[b].leg] + links[b].at, weight[b] * perWeight});
        }
        std::sort(offtakes.begin(), offtakes.end());
        if (r == 0 && links[r].parent < 0 && get("silencer") != "none" && !get("silencer").empty()) {
            // A silencer: ζ 0.5 round (straight through), 1.5 rectangular (between its splitters).
            fittings += (s.round ? 0.5 : 1.5) * dynamic(q0, s);
        }
        double q = q0, s0 = 0.0;
        double vMax = q0 / s.area();
        const auto stretch = [&](double s1) {
            const double l = (s1 - s0) / 1000.0;
            ducts += friction(q, s) * l;
            s0 = s1;
        };
        std::size_t next = 0;
        for (std::size_t i = 0; i + 1 < pts.size(); ++i) {
            const double legEnd = legStart[i] + norm(sub(pts[i + 1], pts[i]));
            while (next < offtakes.size() && offtakes[next].first <= legEnd + 1e-6) {
                stretch(offtakes[next].first);
                fittings += 0.15 * dynamic(q, s);  // straight through a tee
                // Where the branch starts: its pressure is this point's.
                for (std::size_t b = 0; b < n; ++b) {
                    if (links[b].parent == static_cast<int>(r) && !links[b].goesOn && std::fabs(legStart[links[b].leg] + links[b].at - offtakes[next].first) < 1e-6 &&
                        atStart[b] == 0.0 && ductPart[b] == 0.0) {
                        ductPart[b] = ducts;
                        fittingPart[b] = fittings;
                        atStart[b] = p;
                    }
                }
                q -= offtakes[next].second;
                ++next;
            }
            stretch(legEnd);
            if (i + 2 < pts.size()) {
                const Vec3 d1 = unit(sub(pts[i + 1], pts[i])), d2 = unit(sub(pts[i + 2], pts[i + 1]));
                const double angle = std::acos(std::clamp(dot(d1, d2), -1.0, 1.0)) * 180.0 / kPi;
                // A bend: ζ 0.21 (round, R = D) or 0.25 (rectangular) at 90°, less for less.
                fittings += (s.round ? 0.21 : 0.25) * std::min(1.0, angle / 90.0) * dynamic(q, s);
            }
        }
        vMax = std::max(vMax, q / s.area());
        DuctRunAir air;
        air.run = static_cast<int>(r);
        air.size = s.name();
        air.flow = q0 * 3600.0;
        air.velocity = q0 / s.area();
        air.friction = friction(q0, s);
        air.ok = !(limit > 0.0) || air.velocity <= limit + 1e-9;
        c.runs.push_back(air);
        // Going on: what the next run starts with (a reducer's ζ 0.1 on the small end).
        for (std::size_t b = 0; b < n; ++b) {
            if (links[b].parent == static_cast<int>(r) && links[b].goesOn) {
                ductPart[b] = ducts;
                fittingPart[b] = fittings + 0.1 * dynamic(weight[b] * perWeight, sizes[b]);
                atStart[b] = p;
            }
        }
        if (outlet[r]) {
            const std::string terminals = get("terminals");
            const double outletLoss = terminals == "auto" ? (s.round ? 25.0 : 20.0) : 0.0;
            outlets.push_back({r, ducts + fittings + outletLoss, ducts, fittings, outletLoss});
        }
    }
    for (const DuctRunAir& a : c.runs) {
        const std::string label = n > 1 ? "Run " + std::to_string(a.run + 1) + " " : std::string("Duct ");
        std::string line = label + a.size + ": " + fixed(a.flow, 0) + " m³/h, " + fixed(a.velocity, 1) + " m/s, " + fixed(a.friction, 2) + " Pa/m";
        if (!a.ok) {
            c.ok = false;
            const Size& s = sizes[static_cast<std::size_t>(a.run)];
            const double needed = s.round ? std::sqrt(4.0 * a.flow / 3600.0 / (kPi * limit)) * 1000.0 : 0.0;
            line += " - faster than " + fixed(limit, 0) + " m/s" + (s.round ? ": Ø" + fixed(needed, 0) + " at least" : ": a bigger section");
        }
        c.lines.push_back(line);
    }
    if (!outlets.empty()) {
        const auto worst = std::max_element(outlets.begin(), outlets.end(), [](const Outlet& a, const Outlet& b) { return a.pressure < b.pressure; });
        c.pressure = worst->pressure;
        c.index = static_cast<int>(worst->run);
        c.lines.push_back("Pressure drop to the farthest outlet (" + (n > 1 ? "run " + std::to_string(worst->run + 1) + " end" : std::string("the end")) +
                          "): " + fixed(worst->pressure, 0) + " Pa (ducts " + fixed(worst->ducts, 0) + ", fittings " + fixed(worst->fittings, 0) +
                          ", outlet " + fixed(worst->outlet, 0) + ")");
        c.lines.push_back("The fan: " + fixed(c.airflow, 0) + " m³/h at " + fixed(worst->pressure, 0) +
                          " Pa for this network, plus the air handling unit's own and its other side's");
        // How far apart the outlets are: more than 10-15 % of the drop wants balancing dampers.
        double least = worst->pressure;
        for (const Outlet& o : outlets) least = std::min(least, o.pressure);
        if (outlets.size() > 1 && worst->pressure - least > 0.15 * worst->pressure) {
            c.lines.push_back("The outlets differ by " + fixed(worst->pressure - least, 0) + " Pa: set the dampers to balance them");
        }
    }
    for (std::size_t r = 0; r < n; ++r) {
        if (links[r].parent >= 0 && !links[r].goesOn && !sizes[r].round && sizes[static_cast<std::size_t>(links[r].parent)].round) {
            c.lines.push_back("Run " + std::to_string(r + 1) + " " + sizes[r].name() + ": its tee's spigot is round (Ø" +
                              fixed(std::min(sizes[r].w, sizes[r].h), 0) + ") - fit a round-to-rectangular transition after it");
        }
    }
    return c;
}

}  // namespace ctrl3d::core::piping
