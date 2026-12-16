// Spring supports: the loads on a route's supports, the movement warming up, and the variable
// spring or constant hanger each moving support needs (MSS SP-58 / EN 13480-3 practice).

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <map>
#include <optional>

#include "ctrl3d/core/Piping.h"

namespace ctrl3d::core::piping {

namespace {

using Vec3 = std::array<double, 3>;
constexpr double kPi = 3.14159265358979323846;
constexpr double kG = 9.81;

Vec3 sub(const Vec3& a, const Vec3& b) { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }
Vec3 add(const Vec3& a, const Vec3& b, double k = 1.0) { return {a[0] + k * b[0], a[1] + k * b[1], a[2] + k * b[2]}; }
double dot(const Vec3& a, const Vec3& b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
double norm(const Vec3& a) { return std::sqrt(dot(a, a)); }
Vec3 unit(const Vec3& a) {
    const double n = norm(a);
    return n > 1e-12 ? Vec3{a[0] / n, a[1] / n, a[2] / n} : Vec3{0, 0, 0};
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
// Three significant figures.
double round3(double v) {
    if (!(v > 0.0)) return v;
    const double scale = std::pow(10.0, std::floor(std::log10(v)) - 2.0);
    return std::round(v / scale) * scale;
}
std::string kN(double n) { return fixed(n / 1000.0, n < 10000.0 ? 2 : 1) + " kN"; }

// A run's centre line, its points' distances from its start.
struct Line {
    std::vector<Vec3> points;
    std::vector<double> at;
    double length() const { return at.empty() ? 0.0 : at.back(); }
    Vec3 pointAt(double s) const {
        for (std::size_t i = 0; i + 1 < points.size(); ++i) {
            if (s <= at[i + 1] + 1e-9) return add(points[i], unit(sub(points[i + 1], points[i])), s - at[i]);
        }
        return points.back();
    }
    // The nearest place on it: its distance along, and how far off.
    double project(const Vec3& p, double* off = nullptr) const {
        double best = 0.0, miss = 1e300;
        for (std::size_t i = 0; i + 1 < points.size(); ++i) {
            const Vec3 d = sub(points[i + 1], points[i]);
            const double l = norm(d);
            if (l < 1e-9) continue;
            const double t = std::clamp(dot(sub(p, points[i]), d) / (l * l), 0.0, 1.0);
            const double m = norm(sub(p, add(points[i], d, t)));
            if (m < miss) {
                miss = m;
                best = at[i] + t * l;
            }
        }
        if (off != nullptr) *off = miss;
        return best;
    }
};

double contentsDensity(const std::string& medium) {
    if (medium == "steam") return 10.0;
    if (medium == "compressed air" || medium == "gas") return 10.0;
    if (medium == "condensate") return 950.0;
    if (medium == "heating water") return 960.0;
    if (medium == "oil") return 870.0;
    return 1000.0;
}

double steelDensity(const std::map<std::string, std::string>& spec) {
    const auto at = [&](const char* k) {
        const auto it = spec.find(k);
        return it == spec.end() ? std::string() : it->second;
    };
    const std::string system = at("system");
    if (system == "pe-ef") return 960.0;
    if (system == "pvc-sc") return 1400.0;
    if (system == "press") return 8930.0;
    return 7850.0;
}

// What a piece weighs, kg, beside the pipe it sits on (whose weight runs along the line).
double pieceMass(const RoutePiece& piece, double density) {
    const auto get = [&](const char* k) {
        const auto it = piece.choice.find(k);
        return it == piece.choice.end() ? std::string() : it->second;
    };
    if (piece.kind == PipingKind::Flange) {
        const auto d = flangeDims(get("standard"), get("type"), get("rating"), get("size"), get("facing"));
        if (!d) return 0.0;
        const double bore = d->pipeOutside > 0.0 ? d->pipeOutside : d->outside * 0.4;
        const double plate = kPi / 4.0 * (d->outside * d->outside - bore * bore) * d->thickness;
        const double hub = d->hub > bore ? kPi / 4.0 * (d->hub * d->hub - bore * bore) * std::max(0.0, d->length - d->thickness) * 0.6 : 0.0;
        return (plate + hub) * 1e-9 * density;
    }
    if (piece.kind == PipingKind::Valve) {
        // Two flanges' worth and a body (its length, half again the pipe), a bonnet on the gate and globe.
        PipingChoice flange = {{"standard", get("standard") == "en558" ? "en1092-1" : "asme-b16.5"},
                               {"type", get("standard") == "en558" ? "11" : "wn"},
                               {"rating", get("rating")},
                               {"size", get("size")},
                               {"facing", get("facing")}};
        RoutePiece f;
        f.kind = PipingKind::Flange;
        f.choice = flange;
        const double ends = 2.0 * pieceMass(f, 7850.0);
        double length = 0.0, outside = 0.0;
        for (const PipingPort& port : pipingPorts(piece.kind, piece.choice)) {
            length = std::max(length, norm(port.point));
            outside = std::max(outside, port.outside);
        }
        const double body = kPi / 4.0 * (std::pow(1.5 * outside, 2) - std::pow(0.8 * outside, 2)) * 2.0 * length * 0.5 * 1e-9 * 7300.0;
        const std::string type = get("type");
        const double bonnet = type == "gate" || type == "globe" ? 0.6 : type == "butterfly" ? -0.4 : 0.2;
        return std::max(1.0, (ends + body) * (1.0 + bonnet));
    }
    if (piece.kind == PipingKind::Studs) {
        // A joint's set: its studs and nuts, about 5 % of the flanges.
        return 0.0;
    }
    if (piece.kind == PipingKind::Instrument) return 3.0;
    if (piece.kind == PipingKind::ExpansionJoint) return 0.0;
    return 0.0;
}

struct Carrier {
    double s = 0.0;
    std::size_t piece = static_cast<std::size_t>(-1);
    std::string kind;  // "support", "start", "end", "tee"
    double load = 0.0;
};

// A run's model: its line, its weight per mm, its point loads, its carriers.
struct RunModel {
    Line line;
    double outside = 0.0, wall = 0.0, perMm = 0.0;  // N/mm
    std::vector<std::pair<double, double>> points;  // (s, N)
    std::vector<Carrier> carriers;
    int parent = -1;
    double parentAt = 0.0;  // where on its parent it starts
    std::vector<std::pair<double, double>> fixedAt;  // (s, movement) of its fixed points
};

std::map<std::string, std::string> specOf(const PipeRoute& route) {
    std::map<std::string, std::string> spec;
    for (const PipingField& field : routeFields(route.spec)) spec[field.id] = field.value;
    return spec;
}

double alphaOf(const std::map<std::string, std::string>& spec) {
    const auto get = [&](const char* k) {
        const auto it = spec.find(k);
        return it == spec.end() ? std::string() : it->second;
    };
    const std::string system = get("system");
    if (system == "pe-ef") return 200e-6;
    if (system == "pvc-sc") return 80e-6;
    if (system == "press") return 17e-6;
    if (get("standard") == "en10253-4" || get("standard") == "mss-sp43") return 16.5e-6;
    return 12e-6;
}

bool carries(const RoutePiece& piece) {
    if (piece.kind == PipingKind::Spring) return true;
    if (piece.kind != PipingKind::Support) return false;
    const auto type = piece.choice.find("type");
    return type == piece.choice.end() || type->second != "guide";  // a guide only steers
}

std::vector<RunModel> modelOf(const PipeRoute& route, const RoutePlan& plan, const std::map<std::string, std::string>& spec, double dT) {
    std::vector<RunModel> runs(route.runs.size());
    const double density = steelDensity(spec);
    const auto get = [&](const char* k) {
        const auto it = spec.find(k);
        return it == spec.end() ? std::string() : it->second;
    };
    const double alpha = alphaOf(spec);
    for (std::size_t r = 0; r < route.runs.size(); ++r) {
        RunModel& m = runs[r];
        for (const auto& p : route.runs[r].points) {
            if (m.line.points.empty() || norm(sub(p, m.line.points.back())) > 1.0) m.line.points.push_back(p);
        }
        double total = 0.0;
        for (std::size_t i = 0; i < m.line.points.size(); ++i) {
            if (i > 0) total += norm(sub(m.line.points[i], m.line.points[i - 1]));
            m.line.at.push_back(total);
        }
        for (const RoutePiece& piece : plan.pieces) {
            if (piece.run != static_cast<int>(r) || (piece.kind != PipingKind::Pipe && piece.kind != PipingKind::BentPipe)) continue;
            for (const PipingPort& port : pipingPorts(piece.kind, piece.choice)) {
                m.outside = port.outside;
                m.wall = port.wall;
            }
            break;
        }
        if (!(m.outside > 0.0)) continue;
        // The weight per metre: the pipe, its contents, its insulation and cladding.
        const double inside = m.outside - 2.0 * m.wall;
        double kg = pipeMassPerMetre(m.outside, m.wall, density);
        kg += kPi / 4.0 * inside * inside * 1e-6 * contentsDensity(get("medium"));
        const std::string insulation = get("insulation");
        if (!insulation.empty() && insulation != "none") {
            const double t = get("insulationThickness") == "auto" || get("insulationThickness").empty()
                                 ? insulationThickness(get("service"), m.outside, m.wall)
                                 : std::atof(get("insulationThickness").c_str());
            const double rho = insulation == "mineral-wool" ? 110.0 : insulation == "elastomer" ? 65.0 : 50.0;
            const double outer = m.outside + 2.0 * t;
            kg += kPi / 4.0 * (outer * outer - m.outside * m.outside) * 1e-6 * rho;
            const std::string cladding = get("cladding");
            if (cladding == "aluminium") kg += kPi * outer * 1e-3 * 0.8e-3 * 2700.0;
            else if (cladding == "galvanized") kg += kPi * outer * 1e-3 * 0.75e-3 * 7850.0;
            else if (cladding == "stainless") kg += kPi * outer * 1e-3 * 0.6e-3 * 7900.0;
        }
        m.perMm = kg * kG / 1000.0;
        // The pieces sitting on it.
        for (const RoutePiece& piece : plan.pieces) {
            if (piece.run != static_cast<int>(r)) continue;
            const double mass = pieceMass(piece, density);
            if (mass > 0.0) {
                Vec3 centre = piece.placement.apply({0, 0, 0});
                if (piece.kind == PipingKind::Valve) {
                    double reach = 0.0;
                    for (const PipingPort& port : pipingPorts(piece.kind, piece.choice)) reach = std::max(reach, port.point[1]);
                    centre = piece.placement.apply({0, reach / 2.0, 0});
                }
                m.points.push_back({m.line.project(centre), mass * kG});
            }
            if (carries(piece)) {
                double off = 0.0;
                const double s = m.line.project(piece.placement.apply({0, 0, 0}), &off);
                if (off < m.outside + 50.0) m.carriers.push_back({s, static_cast<std::size_t>(&piece - plan.pieces.data()), "support", 0.0});
            }
        }
        const PipeRun& run = route.runs[r];
        const auto held = [](const std::string& end) { return end == "nozzle" || end == "flange"; };
        // Its start on an earlier run (a branch on its tee, or going on from its open end).
        if (r > 0 && !m.line.points.empty()) {
            for (std::size_t j = 0; j < r && m.parent < 0; ++j) {
                if (runs[j].line.points.size() < 2) continue;
                double off = 0.0;
                const double s = runs[j].line.project(m.line.points.front(), &off);
                if (off < 1.0) {
                    m.parent = static_cast<int>(j);
                    m.parentAt = s;
                }
            }
        }
        if (m.parent >= 0) m.carriers.push_back({0.0, static_cast<std::size_t>(-1), "tee", 0.0});
        else if (held(run.start)) m.carriers.push_back({0.0, static_cast<std::size_t>(-1), "start", 0.0});
        if (held(run.finish)) m.carriers.push_back({m.line.length(), static_cast<std::size_t>(-1), "end", 0.0});
        std::sort(m.carriers.begin(), m.carriers.end(), [](const Carrier& a, const Carrier& b) { return a.s < b.s; });
        // Its fixed points: the ends held by equipment, the anchors.
        if (held(run.start) && m.parent < 0) m.fixedAt.push_back({0.0, 0.0});
        if (held(run.finish)) m.fixedAt.push_back({m.line.length(), 0.0});
        for (std::size_t k = 0; k < run.points.size(); ++k) {
            if (run.fixingAt(k) == "anchor") m.fixedAt.push_back({m.line.project(run.points[k]), 0.0});
        }
        (void)alpha;
        (void)dT;
    }
    return runs;
}

// The vertical movement at a place along a run: free growth from its fixed points (alpha dT times
// the height over them), weighed by the way to each on either side.
double movementAt(const std::vector<RunModel>& runs, std::size_t r, double s, double alphaDt, std::map<std::size_t, double>& startMove) {
    const RunModel& m = runs[r];
    const Vec3 p = m.line.pointAt(s);
    std::vector<std::pair<double, double>> fixedAt = m.fixedAt;  // (s, movement)
    if (m.parent >= 0) {
        // A branch moves with its tee.
        const auto known = startMove.find(r);
        const double at = known != startMove.end() ? known->second
                                                   : movementAt(runs, static_cast<std::size_t>(m.parent), m.parentAt, alphaDt, startMove);
        startMove[r] = at;
        fixedAt.push_back({0.0, at});
    }
    if (fixedAt.empty()) fixedAt.push_back({0.0, 0.0});  // nothing holds it: from its start
    const auto grow = [&](const std::pair<double, double>& f) {
        return f.second + alphaDt * (p[1] - m.line.pointAt(f.first)[1]);
    };
    const std::pair<double, double>* before = nullptr;
    const std::pair<double, double>* after = nullptr;
    for (const auto& f : fixedAt) {
        if (f.first <= s + 1e-9 && (before == nullptr || f.first > before->first)) before = &f;
        if (f.first >= s - 1e-9 && (after == nullptr || f.first < after->first)) after = &f;
    }
    if (before != nullptr && after != nullptr && after->first - before->first > 1e-6) {
        const double w = (after->first - s) / (after->first - before->first);
        return w * grow(*before) + (1.0 - w) * grow(*after);
    }
    return grow(before != nullptr ? *before : *after);
}

// The loads: each run's weight shared out between its carriers as on simple spans, an overhang
// to the carrier next to it; a branch's load at its tee goes onto its parent.
void shareLoads(std::vector<RunModel>& runs) {
    for (std::size_t back = runs.size(); back-- > 0;) {
        RunModel& m = runs[back];
        if (m.carriers.empty() || !(m.perMm > 0.0)) continue;
        const double length = m.line.length();
        auto& c = m.carriers;
        // The distributed weight between each pair, and past the outer ones.
        for (std::size_t i = 0; i + 1 < c.size(); ++i) {
            const double half = m.perMm * (c[i + 1].s - c[i].s) / 2.0;
            c[i].load += half;
            c[i + 1].load += half;
        }
        c.front().load += m.perMm * c.front().s;
        c.back().load += m.perMm * (length - c.back().s);
        for (const auto& [s, w] : m.points) {
            std::size_t i = 0;
            while (i + 1 < c.size() && c[i + 1].s < s) ++i;
            if (s <= c.front().s) c.front().load += w;
            else if (s >= c.back().s) c.back().load += w;
            else {
                const double span = c[i + 1].s - c[i].s;
                const double t = span > 1e-9 ? (s - c[i].s) / span : 0.5;
                c[i].load += w * (1.0 - t);
                c[i + 1].load += w * t;
            }
        }
        // A branch's tee load: onto its parent.
        if (m.parent >= 0) {
            for (const Carrier& carrier : c) {
                if (carrier.kind == "tee") runs[static_cast<std::size_t>(m.parent)].points.push_back({m.parentAt, carrier.load});
            }
        }
    }
}

std::string supportType(const RoutePiece& piece) {
    if (piece.kind == PipingKind::Spring) {
        const auto t = piece.choice.find("type");
        return t != piece.choice.end() && t->second == "constant" ? "constant hanger" : "variable spring";
    }
    const auto t = piece.choice.find("type");
    return t == piece.choice.end() ? std::string("support") : t->second;
}

}  // namespace

const std::vector<SpringSize>& variableSpringSizes() {
    static const std::vector<SpringSize> sizes = [] {
        // Size 7 works from 1745 N to 2990 N; each size 1.339 times the one before.
        static const char* names[] = {"000", "00", "0", "1", "2", "3", "4", "5", "6", "7", "8", "9", "10",
                                      "11", "12", "13", "14", "15", "16", "17", "18", "19", "20", "21", "22"};
        std::vector<SpringSize> out;
        for (int i = 0; i < 25; ++i) {
            const double low = 1744.0 * std::pow(1.3393, i - 9);
            out.push_back({names[i], round3(low), round3(low * 1.7143)});
        }
        return out;
    }();
    return sizes;
}

double springSeriesTravel(const std::string& series) {
    return series == "S" ? 30.0 : series == "L" ? 120.0 : 60.0;
}

const std::vector<double>& constantHangerTravels() {
    static const std::vector<double> travels = {50, 75, 100, 125, 150, 175, 200, 250, 300, 350, 400, 450, 500};
    return travels;
}

double constantHangerCapacity(int size) {
    return 30.0 * std::pow(1.5, size - 1);
}

std::pair<double, double> springCasing(const std::string& size, const std::string& series) {
    const auto& sizes = variableSpringSizes();
    int i = 9;
    for (std::size_t k = 0; k < sizes.size(); ++k) {
        if (sizes[k].size == size) i = static_cast<int>(k);
    }
    const double diameter = 76.0 + 14.0 * i;
    return {diameter, std::round(2.4 * springSeriesTravel(series) + 0.5 * diameter + 90.0)};
}

std::string hangerRod(double load) {
    static const std::vector<std::pair<const char*, double>> rods = {
        {"M12", 84.3}, {"M16", 157.0}, {"M20", 245.0}, {"M24", 353.0}, {"M30", 561.0}, {"M36", 817.0},
        {"M42", 1121.0}, {"M48", 1473.0}, {"M56", 2030.0}, {"M64", 2676.0}, {"M72", 3460.0}, {"M80", 4340.0}};
    for (const auto& [name, area] : rods) {
        if (0.9 * area * 62.0 >= load) return name;
    }
    return "M90";
}

SpringSelection selectSpring(double hot, double movement, double variability, const std::string& type) {
    SpringSelection out;
    out.hot = hot;
    out.movement = movement;
    const double move = std::fabs(movement);
    if (type != "constant") {
        const auto& sizes = variableSpringSizes();
        std::optional<SpringSelection> best;
        double bestScore = 1e300;
        for (const std::string series : {"S", "M", "L"}) {
            const double travel = springSeriesTravel(series);
            if (move > travel) continue;
            for (const SpringSize& size : sizes) {
                if (hot < size.low || hot > size.high) continue;
                const double rate = (size.high - size.low) / travel;
                const double cold = hot + rate * movement;
                const double var = rate * move / hot;
                if (cold < size.low || cold > size.high || var > variability + 1e-9) continue;
                // The shortest series; in it, the hot load nearest the middle of the range.
                const double middle = std::fabs(hot - (size.low + size.high) / 2.0) / (size.high - size.low);
                const double score = travel * 10.0 + middle;
                if (score < bestScore) {
                    bestScore = score;
                    SpringSelection s;
                    s.ok = true;
                    s.type = "variable";
                    s.size = size.size;
                    s.series = series;
                    s.rate = round3(rate);
                    s.hot = hot;
                    s.cold = cold;
                    s.movement = movement;
                    s.variability = var;
                    s.travel = travel;
                    best = s;
                }
            }
        }
        if (best) return *best;
        if (type == "variable") {
            out.text = "no variable spring carries " + kN(hot) + " through " + fixed(move, 1) + " mm within " +
                       fixed(variability * 100.0, 0) + " % variability: a constant hanger";
            return out;
        }
    }
    // A constant hanger: its travel the movement and 20 % more, 25 mm at least.
    const double need = std::max(move * 1.2, move + 25.0);
    double travel = 0.0;
    for (const double t : constantHangerTravels()) {
        if (t >= need) {
            travel = t;
            break;
        }
    }
    if (travel == 0.0) {
        out.text = "a movement of " + fixed(move, 0) + " mm is more than a constant hanger travels (500 mm)";
        return out;
    }
    const double moment = hot * travel / 1000.0;  // N m
    for (int size = 1; size <= 40; ++size) {
        if (constantHangerCapacity(size) >= moment) {
            out.ok = true;
            out.type = "constant";
            out.size = std::to_string(size);
            out.travel = travel;
            out.cold = hot;
            out.variability = 0.0;
            return out;
        }
    }
    out.text = "the load is more than a constant hanger carries";
    return out;
}

std::vector<SupportLoad> routeSupportLoads(const PipeRoute& route, const RoutePlan& plan) {
    if (isTrayRoute(route) || isDuctRoute(route)) return {};
    std::vector<SupportLoad> out;
    const auto spec = specOf(route);
    const auto get = [&](const char* k) {
        const auto it = spec.find(k);
        return it == spec.end() ? std::string() : it->second;
    };
    const double temperature = get("temperature").empty() || get("temperature") == "none" ? 10.0 : std::atof(get("temperature").c_str());
    const double alphaDt = alphaOf(spec) * (temperature - 10.0);
    std::vector<RunModel> runs = modelOf(route, plan, spec, temperature - 10.0);
    shareLoads(runs);
    std::map<std::size_t, double> starts;
    int mark = 0;
    for (std::size_t r = 0; r < runs.size(); ++r) {
        for (const Carrier& c : runs[r].carriers) {
            if (c.kind == "tee") continue;
            SupportLoad l;
            l.run = static_cast<int>(r);
            l.piece = c.piece;
            l.point = runs[r].line.pointAt(c.s);
            l.load = c.load;
            l.movement = movementAt(runs, r, c.s, alphaDt, starts);
            if (c.piece != static_cast<std::size_t>(-1)) {
                const RoutePiece& piece = plan.pieces[c.piece];
                l.mark = "H" + std::to_string(++mark);
                l.what = supportType(piece);
                l.point = piece.placement.apply({0, 0, 0});
                if (piece.kind == PipingKind::Spring) {
                    const auto get2 = [&](const char* k) {
                        const auto it = piece.choice.find(k);
                        return it == piece.choice.end() ? std::string() : it->second;
                    };
                    l.mount = get2("mount");
                    l.count = l.mount == "riser" ? 2 : 1;
                    l.spring = selectSpring(l.load / l.count, l.movement, std::atof(get("springVariability").c_str()) / 100.0,
                                            get2("type"));
                    l.rod = hangerRod(l.load / l.count);
                    l.ok = l.spring.ok;
                }
            } else {
                const std::string end = c.kind == "start" ? route.runs[r].start : route.runs[r].finish;
                l.mark = c.kind;
                l.what = end == "nozzle" ? "nozzle" : "flanged end";
            }
            out.push_back(l);
        }
    }
    // What each says.
    for (SupportLoad& l : out) {
        std::string text = l.mark + " " + l.what + ": " + kN(l.load);
        if (std::fabs(l.movement) >= 0.05) text += ", moves " + fixed(std::fabs(l.movement), 1) + " mm " + (l.movement > 0 ? "up" : "down");
        if (l.spring.ok && l.spring.type == "variable") {
            text += " - variable spring size " + l.spring.size + " " + l.spring.series + (l.count > 1 ? " (2 x)" : "") +
                    ", rate " + fixed(l.spring.rate, 1) + " N/mm, hot " + kN(l.spring.hot) + ", cold (set) " + kN(l.spring.cold) +
                    ", variability " + fixed(l.spring.variability * 100.0, 1) + " %, rod " + l.rod;
        } else if (l.spring.ok) {
            text += " - constant hanger size " + l.spring.size + ", travel " + fixed(l.spring.travel, 0) + " mm" +
                    (l.count > 1 ? " (2 x)" : "") + ", load " + kN(l.spring.hot) + ", rod " + l.rod;
        } else if (!l.spring.text.empty()) {
            text += " - " + l.spring.text;
        }
        l.text = text;
    }
    return out;
}

// The supports that move more than the class allows get springs: a variable spring hanger over
// the pipe (or a spring support under it on a beam, or two on a riser's clamp), a constant hanger
// where no variable one keeps within the variability.
void laySprings(const PipeRoute& route, RoutePlan& plan) {
    if (isTrayRoute(route) || isDuctRoute(route)) return;
    const auto spec = specOf(route);
    const auto get = [&](const char* k) {
        const auto it = spec.find(k);
        return it == spec.end() ? std::string() : it->second;
    };
    if (get("springs") != "auto" || get("temperature").empty() || get("temperature") == "none") return;
    const double above = std::atof(get("springAbove").c_str());
    const double variability = std::atof(get("springVariability").c_str()) / 100.0;
    const std::string type = get("springType").empty() ? "auto" : get("springType");
    const std::vector<SupportLoad> loads = routeSupportLoads(route, plan);
    for (const SupportLoad& l : loads) {
        if (l.piece == static_cast<std::size_t>(-1) || std::fabs(l.movement) <= above) continue;
        RoutePiece& piece = plan.pieces[l.piece];
        if (piece.kind != PipingKind::Support) continue;
        const std::string was = supportType(piece);
        if (was == "anchor" || was == "guide") continue;
        // How it stands: on a beam under it (a shoe with its height), on a riser, or hung from above.
        const Vec3 o = piece.placement.apply({0, 0, 0});
        const Vec3 up = sub(piece.placement.apply({1, 0, 0}), o);
        const Vec3 along = sub(piece.placement.apply({0, 1, 0}), o);
        const bool riser = std::fabs(along[1]) > 0.7;
        const auto height = piece.choice.find("height");
        const std::string mount = riser ? "riser" : height != piece.choice.end() ? "base" : "hanger";
        const int count = riser ? 2 : 1;
        const SpringSelection s = selectSpring(l.load / count, l.movement, variability, type);
        if (!s.ok) {
            plan.problems.push_back("support at " + fixed(o[0], 0) + ", " + fixed(o[1], 0) + ", " + fixed(o[2], 0) + ": " + s.text);
            continue;
        }
        if (mount == "base" && s.type == "variable") {
            const double room = std::atof(height->second.c_str());
            const double needs = springCasing(s.size, s.series).second + 80.0;
            if (room < needs) {
                plan.problems.push_back("support at " + fixed(o[0], 0) + ", " + fixed(o[1], 0) + ", " + fixed(o[2], 0) +
                                        ": a spring support needs " + fixed(needs, 0) + " mm under the pipe, there are " +
                                        fixed(room, 0) + " mm - hang it from above or raise the line");
                continue;
            }
        }
        double outside = 0.0;
        for (const RoutePiece& p : plan.pieces) {
            if (p.run == piece.run && (p.kind == PipingKind::Pipe || p.kind == PipingKind::BentPipe)) {
                for (const PipingPort& port : pipingPorts(p.kind, p.choice)) outside = port.outside;
                break;
            }
        }
        PipingChoice choice = {{"type", s.type},
                               {"mount", mount},
                               {"size", s.size},
                               {"outside", fixed(outside, 1)},
                               {"load", fixed(std::round(s.hot), 0)},
                               {"cold", fixed(std::round(s.cold), 0)},
                               {"movement", fixed(l.movement, 1)}};
        if (s.type == "variable") choice["series"] = s.series;
        else choice["travel"] = fixed(s.travel, 0);
        if (mount == "base") choice["height"] = height->second;
        RoutePiece spring;
        spring.kind = PipingKind::Spring;
        spring.choice = completeChoice(PipingKind::Spring, choice);
        spring.name = pipingDesignation(PipingKind::Spring, spring.choice);
        spring.run = piece.run;
        spring.quantity = 1;
        // A riser's: its part's Y up, the lugs across; else as the support stood (X up, Y along).
        spring.placement = riser ? placedAt(o, unit(Vec3{up[0], 0.0, up[2]}), Vec3{0, 1, 0}) : piece.placement;
        if (riser && norm(Vec3{up[0], 0.0, up[2]}) < 1e-6) spring.placement = placedAt(o, Vec3{1, 0, 0}, Vec3{0, 1, 0});
        piece = spring;
    }
}


// --- Loads on the equipment's nozzles -----------------------------------------------------------

std::vector<EndLoad> routeEndLoads(const PipeRoute& route, const RoutePlan& plan) {
    if (isTrayRoute(route) || isDuctRoute(route)) return {};
    std::vector<EndLoad> out;
    const auto spec = specOf(route);
    const auto get = [&](const char* k) {
        const auto it = spec.find(k);
        return it == spec.end() ? std::string() : it->second;
    };
    const bool hot = !get("temperature").empty() && get("temperature") != "none";
    const double dT = hot ? std::atof(get("temperature").c_str()) - 10.0 : 0.0;
    const double alpha = alphaOf(spec);
    const std::string system = get("system");
    const double e = system == "pe-ef" ? 800.0 : system == "pvc-sc" ? 3000.0 : system == "press" ? 120000.0
                     : (get("standard") == "en10253-4" || get("standard") == "mss-sp43") ? 195000.0 : 203000.0;
    std::vector<RunModel> runs = modelOf(route, plan, spec, dT);
    shareLoads(runs);
    const auto held = [](const std::string& end) { return end == "nozzle" || end == "flange"; };
    for (std::size_t r = 0; r < runs.size(); ++r) {
        const RunModel& m = runs[r];
        const PipeRun& run = route.runs[r];
        if (m.line.points.size() < 2 || !(m.outside > 0.0)) continue;
        const double di = m.outside - 2.0 * m.wall;
        const double inertia = kPi / 64.0 * (std::pow(m.outside, 4) - std::pow(di, 4));
        const double area = kPi / 4.0 * (m.outside * m.outside - di * di);
        bool anchored = false;
        for (std::size_t k = 0; k < run.points.size(); ++k) anchored = anchored || run.fixingAt(k) == "anchor";
        for (const bool atStart : {true, false}) {
            if (!held(atStart ? run.start : run.finish) || (atStart && m.parent >= 0)) continue;
            EndLoad load;
            load.run = static_cast<int>(r);
            load.atStart = atStart;
            load.size = run.size.empty() ? get("size") : run.size;
            std::vector<Vec3> pts = m.line.points;
            if (!atStart) std::reverse(pts.begin(), pts.end());
            load.point = pts.front();
            // The weight on it.
            for (const Carrier& c : m.carriers) {
                if (c.kind == (atStart ? "start" : "end")) load.force[1] -= c.load;
            }
            // Warmed up, held further on: the legs' bending.
            const bool otherHeld = held(atStart ? run.finish : run.start) || anchored || (!atStart && m.parent >= 0);
            if (dT != 0.0 && otherHeld) {
                std::vector<double> legs;
                std::vector<Vec3> dirs;
                for (std::size_t i = 0; i + 1 < pts.size(); ++i) {
                    legs.push_back(norm(sub(pts[i + 1], pts[i])));
                    dirs.push_back(unit(sub(pts[i + 1], pts[i])));
                }
                const double la = legs[0];
                const Vec3 da = dirs[0];
                if (legs.size() == 1) {
                    // Straight to the next fixed point: nothing gives.
                    load.force = add(load.force, da, e * area * alpha * dT);
                } else {
                    const double lb = legs[1];
                    const Vec3 db = dirs[1];
                    // The next leg's growth, shared with the leg after it by stiffness.
                    const double kA = 1.0 / (la * la * la), kC = legs.size() > 2 ? 1.0 / std::pow(legs[2], 3) : 0.0;
                    const double growthB = alpha * dT * lb * kA / (kA + kC);
                    const double lateral = 12.0 * e * inertia * growthB / (la * la * la);
                    const double axial = 12.0 * e * inertia * alpha * dT * la / (lb * lb * lb);
                    load.force = add(load.force, db, -lateral);
                    load.force = add(load.force, da, -axial);
                    const Vec3 turn = unit(cross(da, Vec3{-db[0], -db[1], -db[2]}));
                    load.moment = add(load.moment, turn, 6.0 * e * inertia * growthB / (la * la) / 1000.0);
                }
            }
            out.push_back(load);
        }
    }
    return out;
}

std::optional<NozzleAllowable> api610Allowable(const std::string& size, const std::string& position) {
    // API 610 table 5 (SI), DN 50 80 100 150 200 250 300 350 400.
    static const int sizes[] = {50, 80, 100, 150, 200, 250, 300, 350, 400};
    static const double a[] = {710, 1070, 1420, 2490, 3780, 5340, 6670, 7120, 8450};     // the largest horizontal
    static const double b[] = {580, 890, 1160, 2050, 3110, 4450, 5340, 5780, 6670};      // the smaller
    static const double c[] = {890, 1330, 1780, 3110, 4890, 6670, 8000, 8900, 10230};    // the largest
    static const double fr[] = {1280, 1930, 2560, 4480, 6920, 9630, 11700, 12780, 14850};
    static const double mx[] = {460, 950, 1330, 2300, 3530, 5020, 6100, 6370, 7320};
    static const double my[] = {230, 470, 680, 1180, 1760, 2440, 2980, 3120, 3660};
    static const double mz[] = {350, 720, 1000, 1760, 2580, 3800, 4610, 4750, 5420};
    static const double mr[] = {620, 1280, 1800, 3130, 4710, 6750, 8210, 8540, 9820};
    int dn = std::atoi(size.c_str() + (size.rfind("DN", 0) == 0 ? 2 : 0));
    if (size.rfind("DN", 0) != 0) {
        // An NPS: 2 3 4 6 8 10 12 14 16.
        static const std::map<std::string, int> nps = {{"2", 50}, {"3", 80}, {"4", 100}, {"6", 150}, {"8", 200}, {"10", 250},
                                                        {"12", 300}, {"14", 350}, {"16", 400}};
        const auto found = nps.find(size);
        dn = found == nps.end() ? 0 : found->second;
    }
    for (int i = 0; i < 9; ++i) {
        if (sizes[i] != dn) continue;
        NozzleAllowable al;
        if (position == "top") al = {a[i], b[i], c[i], fr[i], mx[i], my[i], mz[i], mr[i]};
        else if (position == "side") al = {a[i], c[i], b[i], fr[i], mx[i], my[i], mz[i], mr[i]};
        else al = {c[i], a[i], b[i], fr[i], mx[i], my[i], mz[i], mr[i]};
        return al;
    }
    return std::nullopt;
}

NozzleCheck checkPumpNozzle(const Vec3& force, const Vec3& moment, const std::string& size, const std::string& position, double factor) {
    NozzleCheck out;
    const auto al = api610Allowable(size, position);
    if (!al) {
        out.text = "API 610 table 5 has no " + size + " nozzle (DN 50 - 400)";
        return out;
    }
    out.known = true;
    const std::pair<const char*, std::pair<double, double>> parts[] = {
        {"FX", {std::fabs(force[0]), al->fx}}, {"FY", {std::fabs(force[1]), al->fy}}, {"FZ", {std::fabs(force[2]), al->fz}},
        {"FR", {norm(force), al->fr}},          {"MX", {std::fabs(moment[0]), al->mx}}, {"MY", {std::fabs(moment[1]), al->my}},
        {"MZ", {std::fabs(moment[2]), al->mz}}, {"MR", {norm(moment), al->mr}}};
    for (const auto& [name, values] : parts) {
        const double ratio = values.first / (values.second * factor);
        if (ratio > out.ratio) {
            out.ratio = ratio;
            out.worst = name;
        }
    }
    out.ok = out.ratio <= 1.0;
    out.text = "API 610 " + position + " nozzle " + size + (factor > 1.0 ? " (annex F x" + fixed(factor, 0) + ")" : std::string()) + ": " +
               fixed(out.ratio * 100.0, 0) + " % of its allowable (" + out.worst + ")" +
               (out.ok ? "" : " - too much: a spring or an anchor near it, a longer leg off it");
    return out;
}

// --- The pressure test -----------------------------------------------------------------------------

PressureTest routePressureTest(const PipeRoute& route, const RoutePlan& plan) {
    if (isTrayRoute(route) || isDuctRoute(route)) return {};
    PressureTest out;
    const auto spec = specOf(route);
    const auto get = [&](const char* k) {
        const auto it = spec.find(k);
        return it == spec.end() ? std::string() : it->second;
    };
    const bool asme = get("designCode") == "asme-b31.3";
    const std::string material = get("standard") == "en10253-4" || get("standard") == "mss-sp43" ? "stainless" : "steel";
    const bool hot = !get("temperature").empty() && get("temperature") != "none";
    const double temperature = hot ? std::atof(get("temperature").c_str()) : 20.0;
    const std::string system = get("system");
    const bool steel = system.empty() || system == "butt-weld" || system == "threaded";
    out.design = get("designPressure").empty() || get("designPressure") == "none" ? 0.0 : std::atof(get("designPressure").c_str());
    std::string from = "design pressure";
    if (!(out.design > 0.0)) {
        out.design = flangeRatingPressure(get("flangeRating"));
        from = "flange rating " + get("flangeRating") + " (no design pressure given)";
    }
    if (!(out.design > 0.0)) {
        out.design = system == "press" ? 16.0 : system == "pe-ef" || system == "pvc-sc" ? 10.0 : 10.0;
        from = "a nominal " + fixed(out.design, 0) + " bar (no design pressure given)";
    }
    if (steel) {
        const double f20 = pipeAllowableStress(material, asme ? "asme-b31.3" : "en13480", 20.0);
        const double ft = pipeAllowableStress(material, asme ? "asme-b31.3" : "en13480", temperature);
        const double ratio = ft > 0.0 ? f20 / ft : 1.0;
        if (asme) {
            out.test = 1.5 * out.design * std::min(ratio, 6.5);
            out.basis = "ASME B31.3 345.4.2: 1.5 x " + fixed(out.design, 1) + " bar x ST/S " + fixed(ratio, 2) + " (" + from + ")";
        } else {
            const double a = 1.25 * out.design * ratio, b = 1.43 * out.design;
            out.test = std::max(a, b);
            out.basis = "EN 13480-5 9.3.2: max(1.25 x " + fixed(out.design, 1) + " bar x f20/ft " + fixed(ratio, 2) + ", 1.43 x " +
                        fixed(out.design, 1) + " bar) (" + from + ")";
        }
    } else if (system == "press") {
        out.test = 1.5 * out.design;
        out.basis = "1.5 x " + fixed(out.design, 1) + " bar (copper press, the fittings' maker's rule) (" + from + ")";
    } else {
        out.test = 1.5 * out.design;
        out.basis = "1.5 x " + fixed(out.design, 1) + " bar (EN 805 for plastic, its 30 min main test) (" + from + ")";
    }
    out.test = std::ceil(out.test * 10.0) / 10.0;
    // The water: each run's bore over its length.
    std::vector<RunModel> runs = modelOf(route, plan, spec, 0.0);
    for (const RunModel& m : runs) {
        if (!(m.outside > 0.0)) continue;
        const double di = m.outside - 2.0 * m.wall;
        out.volume += kPi / 4.0 * di * di * m.line.length() * 1e-6;  // l
    }
    out.water = out.volume;
    for (const RoutePiece& piece : plan.pieces) {
        if (piece.kind != PipingKind::Olet) continue;
        const Vec3 up = sub(piece.placement.apply({0, 1, 0}), piece.placement.apply({0, 0, 0}));
        if (up[1] > 0.7) ++out.vents;
        else if (up[1] < -0.7) ++out.drains;
    }
    out.lines.push_back("Test pressure " + fixed(out.test, 1) + " bar at the lowest point (" + out.basis + ").");
    out.lines.push_back("Water " + fixed(out.volume, 0) + " l (" + fixed(out.water, 0) + " kg); at least 5 °C, clean, for stainless low in chlorides.");
    out.lines.push_back(std::to_string(out.vents) + " vents to bleed the air off as it fills, " + std::to_string(out.drains) +
                        " drains to empty it" + (out.vents + out.drains == 0 ? " - none: add them (class: vents and drains)" : "") + ".");
    // The ends to blind off: on equipment and the flanged ones.
    int blinds = 0;
    for (const PipeRun& run : route.runs) {
        for (const std::string& end : {run.start, run.finish}) blinds += end == "nozzle" || end == "flange" ? 1 : 0;
    }
    if (blinds > 0) {
        out.lines.push_back(std::to_string(blinds) + " flanged ends to blind off (a test blind or a spade between the flanges, the equipment kept out of the test).");
    }
    // The water's weight on the supports, against what they carry in use; springs locked.
    if (get("medium") != "water" && get("medium") != "heating water" && get("medium") != "condensate") {
        PipeRoute full = route;
        full.spec["medium"] = "water";
        const RoutePlan same = plan;
        const auto inUse = routeSupportLoads(route, plan);
        const auto filled = routeSupportLoads(full, same);
        double worst = 1.0;
        std::string where;
        for (std::size_t i = 0; i < inUse.size() && i < filled.size(); ++i) {
            if (inUse[i].load > 1.0 && filled[i].load / inUse[i].load > worst) {
                worst = filled[i].load / inUse[i].load;
                where = filled[i].mark;
            }
        }
        if (worst > 1.05) {
            out.lines.push_back("Full of water the supports carry up to " + fixed(worst, 1) + " times their load in use (" + where +
                                "): check them and the steel for it, or add temporary supports.");
        }
    }
    const bool springs = std::any_of(plan.pieces.begin(), plan.pieces.end(), [](const RoutePiece& p) { return p.kind == PipingKind::Spring; });
    if (springs) out.lines.push_back("Springs locked with their travel stops for the test; take the stops out after it, before start-up.");
    const bool joints = std::any_of(plan.pieces.begin(), plan.pieces.end(), [](const RoutePiece& p) { return p.kind == PipingKind::ExpansionJoint; });
    if (joints) out.lines.push_back("Expansion joints held by their transport bars or the anchors fit for the test thrust.");
    out.lines.push_back(std::string("Hold the pressure ") + (asme ? "at least 10 min (ASME B31.3 345.2.2)" : "at least 30 min") +
                        ", then look over every joint at the design pressure; no leak, no fall in pressure.");
    return out;
}

// --- The basic stress check -----------------------------------------------------------------

namespace {

std::string mpa(double v) { return fixed(v, 0) + " MPa"; }

}  // namespace

std::vector<StressCheck> routeStressChecks(const PipeRoute& route, const RoutePlan& plan) {
    if (isTrayRoute(route) || isDuctRoute(route)) return {};
    std::vector<StressCheck> out;
    const auto spec = specOf(route);
    const auto get = [&](const char* k) {
        const auto it = spec.find(k);
        return it == spec.end() ? std::string() : it->second;
    };
    const std::string system = get("system");
    if (!system.empty() && system != "butt-weld") return out;  // steel lines: plastics and copper go by their makers' rules
    const bool asme = get("designCode") == "asme-b31.3";
    const std::string code = asme ? "asme-b31.3" : "en13480";
    const std::string material = get("standard") == "en10253-4" || get("standard") == "mss-sp43" ? "stainless" : "steel";
    const bool hot = !get("temperature").empty() && get("temperature") != "none";
    const double temperature = hot ? std::atof(get("temperature").c_str()) : 20.0;
    const double fh = pipeAllowableStress(material, code, temperature), fc = pipeAllowableStress(material, code, 20.0);
    if (!(fh > 0.0)) return out;
    const double pressure = get("designPressure").empty() || get("designPressure") == "none" ? 0.0 : std::atof(get("designPressure").c_str()) / 10.0;  // MPa
    const double corrosion = get("corrosion").empty() ? 0.0 : std::atof(get("corrosion").c_str());
    const double e = material == "stainless" ? 195000.0 : 203000.0;  // MPa, cold
    const double bendRadius = get("bends") == "bent5d" ? 5.0 : get("bends") == "bent3d" ? 3.0 : 1.5;
    std::vector<RunModel> runs = modelOf(route, plan, spec, temperature - 10.0);
    shareLoads(runs);
    // The marks the support list gives (H1, H2...), by piece.
    std::map<std::size_t, std::string> marks;
    for (const SupportLoad& l : routeSupportLoads(route, plan)) {
        if (l.piece != static_cast<std::size_t>(-1)) marks[l.piece] = l.mark;
    }
    for (std::size_t r = 0; r < runs.size(); ++r) {
        const RunModel& m = runs[r];
        if (!(m.outside > 0.0) || !(m.wall > 0.0)) continue;
        const double en = std::max(0.1, m.wall * 0.875 - corrosion);
        const double di = m.outside - 2.0 * en;
        const double z = kPi * (std::pow(m.outside, 4) - std::pow(di, 4)) / (32.0 * m.outside);
        const double rm = (m.outside - en) / 2.0;
        const double h = en * bendRadius * m.outside / (rm * rm);
        const double elbowSif = std::max(1.0, 0.9 / std::pow(h, 2.0 / 3.0));
        const double pressureStress = pressure * m.outside / (4.0 * en);
        const std::string label = route.runs.size() > 1 ? "run " + std::to_string(r + 1) + ": " : std::string();
        // The corners (elbows) along the run.
        std::vector<double> corners;
        for (std::size_t i = 1; i + 1 < m.line.points.size(); ++i) corners.push_back(m.line.at[i]);
        const auto elbowIn = [&](double a, double b) {
            return std::any_of(corners.begin(), corners.end(), [&](double c) { return c > a - 1.0 && c < b + 1.0; });
        };
        const auto nameOf = [&](const Carrier& c) {
            if (c.piece != static_cast<std::size_t>(-1)) {
                const auto mark = marks.find(c.piece);
                if (mark != marks.end()) return mark->second;
            }
            return c.kind == "tee" ? std::string("tee") : c.kind == "start" ? std::string("start") : std::string("end");
        };
        // Sustained: each span's weight moment.
        const auto& c = m.carriers;
        double worst = 0.0;
        std::vector<StressCheck> spans;
        const auto sustained = [&](double moment, double sif, const std::string& where) {
            StressCheck s;
            s.run = static_cast<int>(r);
            s.kind = "sustained";
            s.where = where;
            s.sif = sif;
            s.stress = pressureStress + (asme ? sif : std::max(1.0, 0.75 * sif)) * moment / z;
            s.allowed = fh;
            s.ok = s.stress <= s.allowed;
            s.text = label + "sustained, " + where + ": " + mpa(s.stress) + " (pressure " + mpa(pressureStress) + ", weight " +
                     mpa(s.stress - pressureStress) + (sif > 1.0 ? ", elbow i " + fixed(sif, 2) : std::string()) + ") of " + mpa(s.allowed) +
                     (s.ok ? "" : " - too much: support it closer or heavier wall");
            worst = std::max(worst, s.stress);
            spans.push_back(s);
        };
        if (c.empty()) {
            // Nothing holds it: as a cantilever from its start.
            const double l = m.line.length();
            double moment = m.perMm * l * l / 2.0;
            for (const auto& [s, w] : m.points) moment += w * s;
            sustained(moment, elbowIn(0.0, l) ? elbowSif : 1.0, "no support");
        } else {
            for (std::size_t i = 0; i + 1 < c.size(); ++i) {
                const double a = c[i].s, b = c[i + 1].s, l = b - a;
                if (l < 1.0) continue;
                const bool end = i == 0 || i + 2 == c.size();
                double moment = m.perMm * l * l / (end ? 8.0 : 10.0);
                for (const auto& [s, w] : m.points) {
                    if (s > a && s < b) moment += w * (s - a) * (b - s) / l;
                }
                sustained(moment, elbowIn(a, b) ? elbowSif : 1.0, "span " + nameOf(c[i]) + " - " + nameOf(c[i + 1]));
            }
            // The overhangs past the outer carriers.
            for (const bool first : {true, false}) {
                const double a = first ? c.front().s : m.line.length() - c.back().s;
                if (a < 1.0) continue;
                double moment = m.perMm * a * a / 2.0;
                for (const auto& [s, w] : m.points) {
                    const double arm = first ? c.front().s - s : s - c.back().s;
                    if (arm > 0.0) moment += w * arm;
                }
                sustained(moment, elbowIn(first ? 0.0 : c.back().s, first ? c.front().s : m.line.length()) ? elbowSif : 1.0,
                          std::string("overhang past ") + nameOf(first ? c.front() : c.back()));
            }
        }
        // The worst span of each run, and every span that fails.
        const auto most = std::max_element(spans.begin(), spans.end(), [](const auto& x, const auto& y) { return x.stress < y.stress; });
        for (std::size_t i = 0; i < spans.size(); ++i) {
            if (!spans[i].ok || static_cast<long>(i) == most - spans.begin()) out.push_back(spans[i]);
        }
        // Expansion.
        if (!hot) continue;
        const double fa = 1.25 * fc + 0.25 * fh + std::max(0.0, fh - worst);
        for (const ExpansionCheck& x : routeExpansion(route).checks) {
            if (x.run != static_cast<int>(r)) continue;
            StressCheck s;
            s.run = static_cast<int>(r);
            s.kind = "expansion";
            s.allowed = fa;
            if (x.what == "leg" && x.side > 0.0) {
                s.where = "leg " + std::to_string(x.from) + " - " + std::to_string(x.to);
                s.sif = elbowSif;
                s.stress = elbowSif * 3.0 * e * m.outside * x.growth / (x.side * x.side);
            } else if (x.what == "straight" && x.growth >= 0.5) {
                s.where = "straight " + std::to_string(x.from) + " - " + std::to_string(x.to);
                s.stress = e * x.growth / std::max(1.0, x.length);  // held at both ends: E alpha dT
            } else {
                continue;
            }
            s.ok = s.stress <= s.allowed;
            s.text = label + "expansion, " + s.where + ": " + mpa(s.stress) + (s.sif > 1.0 ? " (elbow i " + fixed(s.sif, 2) + ")" : std::string()) +
                     " of " + mpa(s.allowed) + (s.ok ? "" : " - too much: a longer side leg, a U-loop or an expansion joint");
            out.push_back(s);
        }
    }
    return out;
}


// --- The finite element analysis ---------------------------------------------------------------

namespace {

Vec3 scaledBy(const Vec3& a, double k) { return {a[0] * k, a[1] * k, a[2] * k}; }

// A beam element between two nodes.
struct FemElement {
    std::size_t a = 0, b = 0;
    int run = 0;
    double outside = 0.0, wall = 0.0, en = 0.0;  // its pipe; en its wall less tolerance and corrosion
    double flex = 1.0, sif = 1.0;                // an elbow's flexibility and stress factors
    double perMm = 0.0;                          // N/mm
    bool bend = false;
};
// A restraint at a node: which ways it holds.
struct FemHold {
    std::size_t node = 0;
    std::string mark, what;
    std::vector<Vec3> ways;  // translations held (unit vectors)
    bool rotations = false;  // an anchor's
    bool oneWay = false;     // a shoe only pushes up
    bool spring = false;
    double rate = 0.0;       // a spring's, N/mm (0: constant)
    bool sliding = false;    // a shoe's or a guide's: friction against the line's movement
    bool active = true;      // false once a shoe has lifted off
    Vec3 friction{};         // N on the pipe, hot
};

// A symmetric matrix kept as its lower triangle's rows from each row's first non-zero (a skyline):
// the nodes numbered along the runs keep the rows short.
struct Skyline {
    std::vector<std::size_t> first;
    std::vector<std::vector<double>> rows;
    explicit Skyline(std::vector<std::size_t> f) : first(std::move(f)), rows(first.size()) {
        for (std::size_t i = 0; i < first.size(); ++i) rows[i].assign(i - first[i] + 1, 0.0);
    }
    double& at(std::size_t i, std::size_t j) { return rows[i][j - first[i]]; }  // j <= i, j >= first[i]
    void add(std::size_t i, std::size_t j, double v) {
        if (j > i) std::swap(i, j);
        at(i, j) += v;
    }
};

// Factors a symmetric positive definite K in place (Cholesky in the skyline), then solves
// K x = f for as many f as asked.
bool factorSkyline(Skyline& k) {
    const std::size_t n = k.first.size();
    for (std::size_t i = 0; i < n; ++i) {
        for (std::size_t j = k.first[i]; j <= i; ++j) {
            double sum = k.at(i, j);
            const std::size_t from = std::max(k.first[i], k.first[j]);
            const double* ri = k.rows[i].data() - k.first[i];
            const double* rj = k.rows[j].data() - k.first[j];
            for (std::size_t p = from; p < j; ++p) sum -= ri[p] * rj[p];
            if (i == j) {
                if (!(sum > 0.0)) return false;
                k.at(i, i) = std::sqrt(sum);
            } else {
                k.at(i, j) = sum / k.at(j, j);
            }
        }
    }
    return true;
}
void substituteSkyline(Skyline& k, std::vector<double>& f) {
    const std::size_t n = f.size();
    for (std::size_t i = 0; i < n; ++i) {
        double sum = f[i];
        for (std::size_t p = k.first[i]; p < i; ++p) sum -= k.at(i, p) * f[p];
        f[i] = sum / k.at(i, i);
    }
    for (std::size_t ii = n; ii-- > 0;) {
        f[ii] /= k.at(ii, ii);
        for (std::size_t p = k.first[ii]; p < ii; ++p) f[p] -= k.at(ii, p) * f[ii];
    }
}
bool solveSkyline(Skyline& k, std::vector<double>& f) {
    if (!factorSkyline(k)) return false;
    substituteSkyline(k, f);
    return true;
}

// An element's local axes (rows): x along it, y and z across.
std::array<Vec3, 3> axesOf(const Vec3& a, const Vec3& b) {
    const Vec3 x = unit(sub(b, a));
    const Vec3 up{0, 1, 0};
    Vec3 y = std::abs(dot(x, up)) < 0.99 ? unit(cross(up, x)) : unit(cross({1, 0, 0}, x));
    const Vec3 z = cross(x, y);
    return {x, y, z};
}

// The 12 x 12 stiffness of a straight pipe beam in its local axes (N, mm, rad).
std::array<double, 144> localStiffness(double e, double length, double area, double inertia, double flex) {
    std::array<double, 144> k{};
    const double g = e / 2.6, l = length, ii = inertia / flex, j = 2.0 * inertia;
    const auto put = [&](int r, int c, double v) {
        k[r * 12 + c] += v;
        if (r != c) k[c * 12 + r] += v;
    };
    put(0, 0, e * area / l);
    put(6, 6, e * area / l);
    put(0, 6, -e * area / l);
    put(3, 3, g * j / l);
    put(9, 9, g * j / l);
    put(3, 9, -g * j / l);
    const double a = 12.0 * e * ii / (l * l * l), b = 6.0 * e * ii / (l * l), c = 4.0 * e * ii / l, d = 2.0 * e * ii / l;
    // Bending in the local x-y plane (v, rz).
    put(1, 1, a); put(7, 7, a); put(1, 7, -a);
    put(1, 5, b); put(1, 11, b); put(5, 7, -b); put(7, 11, -b);
    put(5, 5, c); put(11, 11, c); put(5, 11, d);
    // In the x-z plane (w, ry).
    put(2, 2, a); put(8, 8, a); put(2, 8, -a);
    put(2, 4, -b); put(2, 10, -b); put(4, 8, b); put(8, 10, b);
    put(4, 4, c); put(10, 10, c); put(4, 10, d);
    return k;
}

// The loads at an element's ends (local) that stand for a uniform load q (local, N/mm).
std::array<double, 12> uniformEnds(const Vec3& q, double l) {
    std::array<double, 12> f{};
    f[0] = q[0] * l / 2.0;
    f[6] = q[0] * l / 2.0;
    f[1] = q[1] * l / 2.0;
    f[7] = q[1] * l / 2.0;
    f[5] = q[1] * l * l / 12.0;
    f[11] = -q[1] * l * l / 12.0;
    f[2] = q[2] * l / 2.0;
    f[8] = q[2] * l / 2.0;
    f[4] = -q[2] * l * l / 12.0;
    f[10] = q[2] * l * l / 12.0;
    return f;
}

std::array<double, 12> toLocal(const std::array<Vec3, 3>& ax, const std::array<double, 12>& g) {
    std::array<double, 12> l{};
    for (int blk = 0; blk < 4; ++blk) {
        for (int r = 0; r < 3; ++r) l[blk * 3 + r] = dot(ax[r], {g[blk * 3], g[blk * 3 + 1], g[blk * 3 + 2]});
    }
    return l;
}
std::array<double, 12> toGlobal(const std::array<Vec3, 3>& ax, const std::array<double, 12>& l) {
    std::array<double, 12> g{};
    for (int blk = 0; blk < 4; ++blk) {
        for (int c = 0; c < 3; ++c) {
            for (int r = 0; r < 3; ++r) g[blk * 3 + c] += ax[r][c] * l[blk * 3 + r];
        }
    }
    return g;
}

}  // namespace

FemResult routeFem(const PipeRoute& route, const RoutePlan& plan) {
    FemResult out;
    if (isTrayRoute(route) || isDuctRoute(route) || route.runs.empty()) return out;
    const auto spec = specOf(route);
    const auto get = [&](const char* k) {
        const auto it = spec.find(k);
        return it == spec.end() ? std::string() : it->second;
    };
    const std::string system = get("system");
    if (!system.empty() && system != "butt-weld") {
        out.lines.push_back("The analysis is for steel butt-welded lines; plastics and copper go by their makers' rules");
        return out;
    }
    const bool asme = get("designCode") == "asme-b31.3";
    const std::string code = asme ? "asme-b31.3" : "en13480";
    const std::string material = get("standard") == "en10253-4" || get("standard") == "mss-sp43" ? "stainless" : "steel";
    const bool hot = !get("temperature").empty() && get("temperature") != "none";
    const double temperature = hot ? std::atof(get("temperature").c_str()) : 20.0;
    const double fh = pipeAllowableStress(material, code, temperature), fc = pipeAllowableStress(material, code, 20.0);
    const double pressure = get("designPressure").empty() || get("designPressure") == "none" ? 0.0 : std::atof(get("designPressure").c_str()) / 10.0;
    const double corrosion = get("corrosion").empty() ? 0.0 : std::atof(get("corrosion").c_str());
    const double e = material == "stainless" ? 195000.0 : 203000.0;  // MPa, cold (the code's basis for the expansion range)
    const double alpha = alphaOf(spec), dT = temperature - 20.0;
    const double bendRadius = get("bends") == "bent5d" ? 5.0 : get("bends") == "bent3d" ? 3.0 : 1.5;
    out.temperature = temperature;
    out.pressure = pressure * 10.0;

    std::vector<RunModel> runs = modelOf(route, plan, spec, dT);
    // The marks of the supports (H1...) and the springs' rates.
    std::map<std::size_t, SupportLoad> loads;
    for (const SupportLoad& l : routeSupportLoads(route, plan)) {
        if (l.piece != static_cast<std::size_t>(-1)) loads[l.piece] = l;
    }

    std::vector<Vec3> nodes;
    std::vector<int> nodeRun;
    std::vector<double> nodeSif;
    const auto nodeAt = [&](const Vec3& p, int run) {
        for (std::size_t i = 0; i < nodes.size(); ++i) {
            if (norm(sub(nodes[i], p)) < 0.5) return i;
        }
        nodes.push_back(p);
        nodeRun.push_back(run);
        nodeSif.push_back(1.0);
        return nodes.size() - 1;
    };
    std::vector<FemElement> elements;
    std::vector<FemHold> holds;
    std::vector<std::pair<std::size_t, double>> pointLoads;  // node, N down

    // The branches' starts on their parents' lines: a node there, the tee's factor on it.
    // Elements a metre long at most (longer on a long route, to keep the model small and quick).
    double totalLength = 0.0;
    for (const RunModel& m : runs) totalLength += m.line.length();
    const double step = std::max(1000.0, totalLength / 2000.0);
    std::vector<std::vector<Vec3>> stations(runs.size());
    for (std::size_t r = 0; r < runs.size(); ++r) {
        if (runs[r].parent >= 0 && !runs[r].line.points.empty()) stations[static_cast<std::size_t>(runs[r].parent)].push_back(runs[r].line.points.front());
    }
    for (std::size_t r = 0; r < runs.size(); ++r) {
        const RunModel& m = runs[r];
        const auto& p = m.line.points;
        if (!(m.outside > 0.0) || !(m.wall > 0.0) || p.size() < 2) continue;
        const double en = std::max(0.1, m.wall * 0.875 - corrosion);
        const double rm = (m.outside - en) / 2.0;
        FemElement base;
        base.run = static_cast<int>(r);
        base.outside = m.outside;
        base.wall = m.wall;
        base.en = en;
        base.perMm = m.perMm;
        // The corners' bends: their tangent lengths.
        std::vector<double> tangent(p.size(), 0.0);
        std::vector<double> radius(p.size(), 0.0);
        for (std::size_t i = 1; i + 1 < p.size(); ++i) {
            const Vec3 d1 = unit(sub(p[i], p[i - 1])), d2 = unit(sub(p[i + 1], p[i]));
            const double angle = std::acos(std::clamp(dot(d1, d2), -1.0, 1.0));
            if (angle < 0.02) continue;
            double r0 = bendRadius * m.outside, t = r0 * std::tan(angle / 2.0);
            const double room = 0.45 * std::min(norm(sub(p[i], p[i - 1])), norm(sub(p[i + 1], p[i])));
            if (t > room) {
                t = room;
                r0 = t / std::tan(angle / 2.0);
            }
            tangent[i] = t;
            radius[i] = r0;
        }
        // The supports on this run, where they are along it.
        std::vector<std::pair<double, std::size_t>> carried;
        for (const Carrier& c : m.carriers) {
            if (c.kind == "support" && c.piece != static_cast<std::size_t>(-1)) carried.push_back({c.s, c.piece});
        }
        std::vector<std::size_t> along;  // the run's nodes in order (for its ends)
        for (std::size_t i = 0; i + 1 < p.size(); ++i) {
            const Vec3 d = unit(sub(p[i + 1], p[i]));
            const double from = m.line.at[i] + tangent[i], to = m.line.at[i + 1] - tangent[i + 1];
            std::vector<double> s{from, to};
            for (const auto& [at, piece] : carried) {
                if (at > from + 1.0 && at < to - 1.0) s.push_back(at);
            }
            for (const Vec3& q : stations[r]) {
                double off = 0.0;
                const double at = m.line.project(q, &off);
                if (off < 1.0 && at > from + 1.0 && at < to - 1.0) s.push_back(at);
            }
            std::sort(s.begin(), s.end());
            std::vector<double> fine;
            for (std::size_t k = 0; k < s.size(); ++k) {
                if (!fine.empty() && s[k] - fine.back() < 1.0) continue;
                if (!fine.empty()) {
                    const int parts = static_cast<int>(std::ceil((s[k] - fine.back()) / step));
                    const double a = fine.back();
                    for (int q = 1; q < parts; ++q) fine.push_back(a + (s[k] - a) * q / parts);
                }
                fine.push_back(s[k]);
            }
            for (std::size_t k = 0; k < fine.size(); ++k) {
                const std::size_t n = nodeAt(add(p[i], d, fine[k] - m.line.at[i]), static_cast<int>(r));
                if (!along.empty() && along.back() != n) {
                    FemElement el = base;
                    el.a = along.back();
                    el.b = n;
                    elements.push_back(el);
                }
                if (along.empty() || along.back() != n) along.push_back(n);
            }
            // The bend at the next corner, in four pieces.
            if (tangent[i + 1] > 0.0) {
                const Vec3 c = p[i + 1], d1 = d, d2 = unit(sub(p[i + 2], p[i + 1]));
                const double angle = std::acos(std::clamp(dot(d1, d2), -1.0, 1.0)), r0 = radius[i + 1];
                const Vec3 start = add(c, d1, -tangent[i + 1]);
                const Vec3 inward = unit(sub(d2, scaledBy(d1, dot(d1, d2))));
                const Vec3 centre = add(start, inward, r0);
                const double h = en * r0 / (rm * rm);
                FemElement el = base;
                el.bend = true;
                el.flex = std::max(1.0, 1.65 / h);
                el.sif = std::max(1.0, 0.9 / std::pow(h, 2.0 / 3.0));
                for (int q = 1; q <= 4; ++q) {
                    const double phi = angle * q / 4.0;
                    const Vec3 at = add(add(centre, inward, -r0 * std::cos(phi)), d1, r0 * std::sin(phi));
                    const std::size_t n = nodeAt(at, static_cast<int>(r));
                    el.a = along.back();
                    el.b = n;
                    elements.push_back(el);
                    along.push_back(n);
                }
            }
        }
        // The tee's factor where a branch leaves (EN 13480-3 / B31.3 welded tee: h = 4.4 en / rm).
        const double teeSif = std::max(1.0, 0.9 / std::pow(4.4 * en / rm, 2.0 / 3.0));
        for (const Vec3& q : stations[r]) {
            const std::size_t n = nodeAt(q, static_cast<int>(r));
            nodeSif[n] = std::max(nodeSif[n], teeSif);
        }
        if (m.parent >= 0) {
            const std::size_t n = nodeAt(p.front(), static_cast<int>(r));
            nodeSif[n] = std::max(nodeSif[n], teeSif);
        }
        // The heavy pieces on it.
        for (const auto& [s, w] : m.points) {
            const Vec3 at = m.line.pointAt(s);
            std::size_t best = along.front();
            for (const std::size_t n : along) {
                if (norm(sub(nodes[n], at)) < norm(sub(nodes[best], at))) best = n;
            }
            pointLoads.push_back({best, w});
        }
        // Its supports.
        const auto nearest = [&](const Vec3& at) {
            std::size_t best = along.front();
            for (const std::size_t n : along) {
                if (norm(sub(nodes[n], at)) < norm(sub(nodes[best], at))) best = n;
            }
            return best;
        };
        for (const auto& [s, pieceIndex] : carried) {
            const RoutePiece& piece = plan.pieces[pieceIndex];
            FemHold hold;
            hold.node = nearest(m.line.pointAt(s));
            const auto mark = loads.find(pieceIndex);
            hold.mark = mark != loads.end() ? mark->second.mark : "support";
            const Vec3 up{0, 1, 0};
            // The line's direction there.
            const Vec3 axis = unit(sub(m.line.pointAt(std::min(m.line.length(), s + 1.0)), m.line.pointAt(std::max(0.0, s - 1.0))));
            const bool riser = std::abs(dot(axis, up)) > 0.7;
            const Vec3 side = riser ? Vec3{1, 0, 0} : unit(cross(up, axis));
            const Vec3 other = riser ? Vec3{0, 0, 1} : up;
            if (piece.kind == PipingKind::Spring) {
                hold.what = mark != loads.end() ? mark->second.what : "spring";
                hold.spring = true;
                hold.rate = mark != loads.end() ? mark->second.spring.rate * std::max(1, mark->second.count) : 0.0;
                hold.ways = {up};
            } else {
                const auto t = piece.choice.find("type");
                const std::string type = t == piece.choice.end() ? "clamp" : t->second;
                hold.what = type;
                hold.sliding = type == "shoe" || type == "guide" || type == "ubolt";
                if (type == "anchor") {
                    hold.ways = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
                    hold.rotations = true;
                } else if (type == "guide") {
                    hold.ways = riser ? std::vector<Vec3>{side, other} : std::vector<Vec3>{side, up};
                } else if (type == "ubolt") {
                    hold.ways = riser ? std::vector<Vec3>{side, other} : std::vector<Vec3>{side, up};
                } else {
                    // A shoe rests on its beam, a clamp hangs on its rod: up and down only (a riser's
                    // clamp carries the line's weight on its lugs).
                    hold.ways = {up};
                    hold.oneWay = type == "shoe";
                }
            }
            holds.push_back(hold);
        }
        // Its held ends: a nozzle's or a flange's, anchors.
        const PipeRun& run = route.runs[r];
        const std::string label = route.runs.size() > 1 ? " " + std::to_string(r + 1) : std::string();
        for (const bool first : {true, false}) {
            const std::string end = first ? run.start : run.finish;
            if (end != "nozzle" && end != "flange") continue;
            if (first && m.parent >= 0) continue;
            FemHold hold;
            hold.node = first ? along.front() : along.back();
            hold.mark = (first ? "start" : "end") + label;
            hold.what = end == "nozzle" ? "nozzle" : "flanged end";
            hold.ways = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
            hold.rotations = true;
            holds.push_back(hold);
        }
    }
    const std::size_t count = nodes.size(), n = 6 * count;
    out.elementCount = static_cast<int>(elements.size());
    for (const FemElement& el : elements) out.elements.push_back({static_cast<int>(el.a), static_cast<int>(el.b)});
    if (elements.empty()) {
        out.lines.push_back("Nothing to analyse: the route has no pipe");
        return out;
    }
    if (count > 5000) {
        out.lines.push_back("Too big a model (" + std::to_string(count) + " nodes): analyse it in parts");
        return out;
    }

    // Assembly: K for weight (springs as rigid supports, the cold design) and for heat (springs by
    // their rates).
    // Each row's first column: the lowest node it is joined to.
    std::vector<std::size_t> firstNode(count);
    for (std::size_t i = 0; i < count; ++i) firstNode[i] = i;
    for (const FemElement& el : elements) {
        const std::size_t lo = std::min(el.a, el.b);
        firstNode[el.a] = std::min(firstNode[el.a], lo);
        firstNode[el.b] = std::min(firstNode[el.b], lo);
    }
    std::vector<std::size_t> firstDof(n);
    for (std::size_t i = 0; i < n; ++i) firstDof[i] = 6 * firstNode[i / 6];
    Skyline kw(firstDof);
    std::vector<double> fw(n, 0.0), ft(n, 0.0);
    std::vector<std::array<Vec3, 3>> axes(elements.size());
    std::vector<std::array<double, 144>> locals(elements.size());
    std::vector<std::array<double, 12>> fixedW(elements.size()), fixedT(elements.size());
    for (std::size_t i = 0; i < elements.size(); ++i) {
        const FemElement& el = elements[i];
        const double l = norm(sub(nodes[el.b], nodes[el.a]));
        const double di = el.outside - 2.0 * el.wall;
        const double area = kPi / 4.0 * (el.outside * el.outside - di * di);
        const double inertia = kPi / 64.0 * (std::pow(el.outside, 4) - std::pow(di, 4));
        axes[i] = axesOf(nodes[el.a], nodes[el.b]);
        locals[i] = localStiffness(e, l, area, inertia, el.flex);
        // The weight along it, and its free growth with heat held back.
        fixedW[i] = uniformEnds({dot(axes[i][0], {0, -el.perMm, 0}), dot(axes[i][1], {0, -el.perMm, 0}), dot(axes[i][2], {0, -el.perMm, 0})}, l);
        fixedT[i] = {};
        const double push = e * area * alpha * dT;
        fixedT[i][0] = -push;
        fixedT[i][6] = push;
        // Into the global matrix.
        std::array<double, 144> g{};
        for (int r = 0; r < 12; ++r) {
            for (int c = 0; c < 12; ++c) {
                double sum = 0.0;
                const int br = r / 3, bc = c / 3, ir = r % 3, ic = c % 3;
                // T^T k T: T is block-diagonal with the axes as rows.
                for (int a = 0; a < 3; ++a) {
                    for (int b = 0; b < 3; ++b) sum += axes[i][a][ir] * locals[i][(br * 3 + a) * 12 + bc * 3 + b] * axes[i][b][ic];
                }
                g[r * 12 + c] = sum;
            }
        }
        const std::size_t dof[2] = {6 * el.a, 6 * el.b};
        for (int r = 0; r < 12; ++r) {
            for (int c = 0; c < 12; ++c) {
                const std::size_t row = dof[r / 6] + r % 6, col = dof[c / 6] + c % 6;
                if (col <= row) kw.at(row, col) += g[r * 12 + c];
            }
        }
        const auto gw = toGlobal(axes[i], fixedW[i]), gt = toGlobal(axes[i], fixedT[i]);
        for (int r = 0; r < 12; ++r) {
            fw[dof[r / 6] + r % 6] += gw[r];
            ft[dof[r / 6] + r % 6] += gt[r];
        }
    }
    for (const auto& [node, w] : pointLoads) fw[6 * node + 1] -= w;
    const Skyline bare = kw;
    const double stiff = 1e12;
    const auto holdIn = [&](Skyline& k, const FemHold& h, bool heat) {
        const double rate = h.spring ? (heat ? h.rate : stiff) : stiff;
        for (const Vec3& w : h.ways) {
            for (int a = 0; a < 3; ++a) {
                for (int b = 0; b <= a; ++b) k.at(6 * h.node + a, 6 * h.node + b) += rate * w[a] * w[b];
            }
        }
        if (h.rotations) {
            for (int a = 3; a < 6; ++a) k.at(6 * h.node + a, 6 * h.node + a) += stiff * 1000.0;
        }
    };
    // Solved again until it settles: a shoe the line would pull down on lets go (it lifts off), and
    // the shoes and guides it slides on hold it back by their friction (mu times what they carry).
    const double mu = get("friction") == "none" || get("friction").empty() ? 0.0 : std::atof(get("friction").c_str());
    std::vector<double> uw, ut;
    for (int round = 0; round < 25; ++round) {
        Skyline kw1 = bare, kt1 = bare;
        for (const FemHold& h : holds) {
            if (!h.active) continue;
            holdIn(kw1, h, false);
            holdIn(kt1, h, true);
        }
        // A soft hold everywhere, so that a line free to move somewhere still solves (and shows it).
        for (std::size_t i = 0; i < n; ++i) {
            kw1.at(i, i) += i % 6 < 3 ? 1e-3 : 1e2;
            kt1.at(i, i) += i % 6 < 3 ? 1e-3 : 1e2;
        }
        uw = fw;
        ut = ft;
        for (const FemHold& h : holds) {
            if (!h.active) continue;
            for (int a = 0; a < 3; ++a) ut[6 * h.node + a] += h.friction[a];
        }
        if (!solveSkyline(kw1, uw) || (hot && !solveSkyline(kt1, ut))) {
            out.lines.push_back("The model could not be solved");
            return out;
        }
        if (!hot) std::fill(ut.begin(), ut.end(), 0.0);
        bool changed = false;
        double moved = 0.0;
        for (FemHold& h : holds) {
            if (!h.active || h.spring) continue;
            const Vec3 w{uw[6 * h.node], uw[6 * h.node + 1], uw[6 * h.node + 2]};
            const Vec3 t{ut[6 * h.node], ut[6 * h.node + 1], ut[6 * h.node + 2]};
            if (h.oneWay && -stiff * (w[1] + t[1]) < -1.0) {
                h.active = false;
                h.friction = {};
                changed = true;
                continue;
            }
            if (!(mu > 0.0) || !h.sliding || !hot) continue;
            // What it carries hot, and which way the line slides on it.
            double load = 0.0;
            Vec3 slide = add(w, t);
            for (const Vec3& way : h.ways) {
                load += std::pow(stiff * dot(add(w, t), way), 2);
                slide = add(slide, way, -dot(slide, way));
            }
            load = std::sqrt(load);
            const Vec3 target = norm(slide) > 0.01 ? scaledBy(unit(slide), -mu * load) : Vec3{0, 0, 0};
            const Vec3 next = add(scaledBy(h.friction, 0.5), target, 0.5);
            moved = std::max(moved, norm(sub(next, h.friction)) / std::max(1.0, mu * load));
            h.friction = next;
        }
        if (!changed && moved < 0.01) break;
    }

    // Each element's end forces, the stresses at its ends.
    const double moveLimit = 1e4;
    double worstW = 0.0, worstT = 0.0;
    std::size_t worstWNode = 0, worstTNode = 0;
    out.nodes.resize(count);
    for (std::size_t i = 0; i < count; ++i) {
        FemNode& node = out.nodes[i];
        node.run = nodeRun[i];
        node.point = nodes[i];
        node.label = "N" + std::to_string(i + 1);
        for (int a = 0; a < 3; ++a) {
            node.weight[a] = uw[6 * i + a];
            node.thermal[a] = ut[6 * i + a];
        }
        node.sif = nodeSif[i];
        if (norm(node.weight) > worstW) {
            worstW = norm(node.weight);
            worstWNode = i;
        }
        if (norm(node.thermal) > worstT) {
            worstT = norm(node.thermal);
            worstTNode = i;
        }
    }
    for (const FemHold& h : holds) {
        out.nodes[h.node].label = h.mark;
    }
    if (worstW > moveLimit || worstT > moveLimit) {
        out.ok = false;
        out.lines.push_back("The line is not held: it can move freely at " + out.nodes[worstW > moveLimit ? worstWNode : worstTNode].label +
                            " - add an anchor, guides or supports");
        return out;
    }
    // Wind (EN 1991-1-4, simplified: q_p = 1/2 rho v_b^2 c_e with c_e 2.0, c_f 1.2 on the pipe's
    // outside), an occasional load on the weight's model, from each way asked for.
    const double windSpeed = get("wind").empty() || get("wind") == "none" ? 0.0 : std::atof(get("wind").c_str());
    std::vector<std::vector<double>> winds;
    std::vector<std::vector<std::array<double, 12>>> fixedWinds;
    if (windSpeed > 0.0) {
        const double qp = 0.5 * 1.25 * windSpeed * windSpeed * 2.0 * 1e-6;  // N/mm²
        std::vector<Vec3> ways;
        if (get("windFrom") != "z") ways.push_back({1, 0, 0});
        if (get("windFrom") != "x") ways.push_back({0, 0, 1});
        Skyline kwind = bare;
        for (const FemHold& h : holds) {
            if (h.active) holdIn(kwind, h, false);
        }
        for (std::size_t i = 0; i < n; ++i) kwind.at(i, i) += i % 6 < 3 ? 1e-3 : 1e2;
        bool factored = false;
        for (const Vec3& way : ways) {
            std::vector<double> f(n, 0.0);
            std::vector<std::array<double, 12>> fixedWind(elements.size());
            for (std::size_t i = 0; i < elements.size(); ++i) {
                const FemElement& el = elements[i];
                const double l = norm(sub(nodes[el.b], nodes[el.a]));
                const Vec3 q = scaledBy(way, qp * 1.2 * el.outside);
                fixedWind[i] = uniformEnds({0.0, dot(axes[i][1], q), dot(axes[i][2], q)}, l);
                const auto g = toGlobal(axes[i], fixedWind[i]);
                for (int r = 0; r < 12; ++r) f[6 * (r < 6 ? el.a : el.b) + r % 6] += g[r];
            }
            if (!factored) {
                factored = factorSkyline(kwind);
                if (!factored) break;
            }
            substituteSkyline(kwind, f);
            winds.push_back(f);
            fixedWinds.push_back(fixedWind);
        }
    }
    for (std::size_t i = 0; i < elements.size(); ++i) {
        const FemElement& el = elements[i];
        std::array<double, 12> gw{}, gt{};
        for (int r = 0; r < 12; ++r) {
            const std::size_t d = 6 * (r < 6 ? el.a : el.b) + r % 6;
            gw[r] = uw[d];
            gt[r] = ut[d];
        }
        const auto lw = toLocal(axes[i], gw), lt = toLocal(axes[i], gt);
        std::array<double, 12> sw{}, st{};
        for (int r = 0; r < 12; ++r) {
            for (int c = 0; c < 12; ++c) {
                sw[r] += locals[i][r * 12 + c] * lw[c];
                st[r] += locals[i][r * 12 + c] * lt[c];
            }
            sw[r] -= fixedW[i][r];
            st[r] -= fixedT[i][r];
        }
        const double di = el.outside - 2.0 * el.en;
        const double z = kPi * (std::pow(el.outside, 4) - std::pow(di, 4)) / (32.0 * el.outside);
        const double pressureStress = pressure * el.outside / (4.0 * el.en);
        for (const int end : {0, 1}) {
            const std::size_t node = end == 0 ? el.a : el.b;
            const int o = end * 6 + 3;
            const double mw = std::sqrt(sw[o] * sw[o] + sw[o + 1] * sw[o + 1] + sw[o + 2] * sw[o + 2]);
            const double mt = std::sqrt(st[o] * st[o] + st[o + 1] * st[o + 1] + st[o + 2] * st[o + 2]);
            const double sif = std::max(el.sif, nodeSif[node]);
            const double sustained = pressureStress + (asme ? sif : std::max(1.0, 0.75 * sif)) * mw / z;
            const double expansion = sif * mt / z;
            FemNode& out1 = out.nodes[node];
            out1.sif = std::max(out1.sif, sif);
            out1.sustained = std::max(out1.sustained, sustained);
            out1.expansion = std::max(out1.expansion, expansion);
            // Occasional: the weight's moment and the wind's added (EN 13480-3 12.3.3 / B31.3 302.3.6).
            for (std::size_t w = 0; w < winds.size(); ++w) {
                std::array<double, 12> gq{};
                for (int r = 0; r < 12; ++r) gq[r] = winds[w][6 * (r < 6 ? el.a : el.b) + r % 6];
                const auto lq = toLocal(axes[i], gq);
                double mq[3] = {0.0, 0.0, 0.0};
                for (int a = 0; a < 3; ++a) {
                    for (int c = 0; c < 12; ++c) mq[a] += locals[i][(o + a) * 12 + c] * lq[c];
                    mq[a] -= fixedWinds[w][i][o + a];
                }
                const double mwind = std::sqrt(mq[0] * mq[0] + mq[1] * mq[1] + mq[2] * mq[2]);
                const double occasional = pressureStress + (asme ? sif : std::max(1.0, 0.75 * sif)) * (mw + mwind) / z;
                out1.occasional = std::max(out1.occasional, occasional);
            }
        }
    }
    for (FemNode& node : out.nodes) {
        node.sustainedAllowed = fh;
        // EN 13480-3 (12.3.4) / B31.3 (302.3.5): 1.25 fc + 0.25 fh, plus what the sustained stress
        // leaves of fh.
        node.expansionAllowed = 1.25 * fc + 0.25 * fh + std::max(0.0, fh - node.sustained);
        node.occasionalAllowed = winds.empty() ? 0.0 : (asme ? 1.33 : 1.15) * fh;
        if (!winds.empty() && node.occasional / node.occasionalAllowed > out.occasionalRatio) {
            out.occasionalRatio = node.occasional / node.occasionalAllowed;
            out.occasionalAt = node.label;
        }
        const double rs = node.sustained / fh, re = hot ? node.expansion / node.expansionAllowed : 0.0;
        if (rs > out.sustainedRatio) {
            out.sustainedRatio = rs;
            out.sustainedAt = node.label;
        }
        if (re > out.expansionRatio) {
            out.expansionRatio = re;
            out.expansionAt = node.label;
        }
    }
    // The restraints' loads: what each holds back (on the pipe, so the support carries the opposite).
    for (const FemHold& h : holds) {
        FemRestraint r;
        if (!h.active) {
            r.mark = h.mark;
            r.what = h.what;
            r.point = nodes[h.node];
            r.liftsOff = true;
            out.restraints.push_back(r);
            continue;
        }
        r.mark = h.mark;
        r.what = h.what;
        r.point = nodes[h.node];
        const Vec3 w{uw[6 * h.node], uw[6 * h.node + 1], uw[6 * h.node + 2]};
        const Vec3 t{ut[6 * h.node], ut[6 * h.node + 1], ut[6 * h.node + 2]};
        for (const Vec3& way : h.ways) {
            const double rw = h.spring ? 0.0 : -stiff * dot(w, way);
            const double rt = h.spring ? -h.rate * dot(t, way) : -stiff * dot(t, way);
            r.weight = add(r.weight, way, rw);
            r.operating = add(r.operating, way, rw + rt);
        }
        if (h.spring) {
            // A spring carries its share of the weight as its hot load: what the rigid model gives.
            const double share = -stiff * dot(w, {0, 1, 0});
            r.weight = {0, share, 0};
            r.operating = {0, share - h.rate * t[1], 0};
        }
        if (h.rotations) {
            for (int a = 0; a < 3; ++a) {
                r.momentWeight[a] = -stiff * 1000.0 * uw[6 * h.node + 3 + a] / 1000.0;
                r.momentOperating[a] = -stiff * 1000.0 * (uw[6 * h.node + 3 + a] + ut[6 * h.node + 3 + a]) / 1000.0;
            }
        }
        r.operating = add(r.operating, h.friction);
        r.friction = h.friction;
        for (const auto& u : winds) {
            Vec3 f{0, 0, 0};
            for (const Vec3& way : h.ways) f = add(f, way, -stiff * dot({u[6 * h.node], u[6 * h.node + 1], u[6 * h.node + 2]}, way));
            if (norm(f) > norm(r.wind)) r.wind = f;
        }
        if (h.spring) {
            // A variable spring set to its hot load: its cold (installed) load, and how much it varies.
            r.movement = t[1];
            r.coldLoad = r.weight[1] + h.rate * t[1];
        }
        // A shoe the pipe rests on cold but lifts from hot.
        r.liftsOff = h.oneWay && (r.weight[1] < -1.0 || r.operating[1] < -1.0);
        out.restraints.push_back(r);
    }

    // The summary.
    out.ok = out.sustainedRatio <= 1.0 && out.expansionRatio <= 1.0;
    out.lines.push_back(std::to_string(count) + " nodes, " + std::to_string(elements.size()) + " elements, " + std::to_string(holds.size()) +
                        " restraints; " + (asme ? "ASME B31.3" : "EN 13480-3") + ", " + fixed(temperature, 0) + " °C, " + fixed(pressure * 10.0, 1) +
                        " bar");
    const auto where = [&](const std::string& label) {
        for (const FemNode& node : out.nodes) {
            if (node.label == label && label.size() > 1 && label[0] == 'N' && std::isdigit(static_cast<unsigned char>(label[1]))) {
                return label + " (" + fixed(node.point[0], 0) + ", " + fixed(node.point[1], 0) + ", " + fixed(node.point[2], 0) + ")";
            }
        }
        return label;
    };
    double peakS = 0.0, peakE = 0.0, allowS = fh, allowE = 0.0;
    for (const FemNode& node : out.nodes) {
        if (node.label == out.sustainedAt) peakS = node.sustained, allowS = node.sustainedAllowed;
        if (node.label == out.expansionAt) peakE = node.expansion, allowE = node.expansionAllowed;
    }
    out.lines.push_back("Sustained (weight and pressure): " + mpa(peakS) + " of " + mpa(allowS) + " at " + where(out.sustainedAt) + " (" +
                        fixed(100.0 * out.sustainedRatio, 0) + " %)" + (out.sustainedRatio > 1.0 ? " - too much: support it closer" : ""));
    if (hot) {
        out.lines.push_back("Expansion (20 to " + fixed(temperature, 0) + " °C): " + mpa(peakE) + " of " + mpa(allowE) + " at " + where(out.expansionAt) +
                            " (" + fixed(100.0 * out.expansionRatio, 0) + " %)" +
                            (out.expansionRatio > 1.0 ? " - too stiff: a loop, a bend more or a joint, or move an anchor" : ""));
    }
    if (!winds.empty()) {
        double peak = 0.0, allow = 0.0;
        for (const FemNode& node : out.nodes) {
            if (node.label == out.occasionalAt) peak = node.occasional, allow = node.occasionalAllowed;
        }
        out.lines.push_back("Occasional (weight, pressure and wind " + fixed(windSpeed, 0) + " m/s): " + mpa(peak) + " of " + mpa(allow) + " at " +
                            where(out.occasionalAt) + " (" + fixed(100.0 * out.occasionalRatio, 0) + " %)" +
                            (out.occasionalRatio > 1.0 ? " - guide it against the wind" : ""));
    }
    out.lines.push_back("Largest movement: " + fixed(worstW, 1) + " mm under its weight at " + where(out.nodes[worstWNode].label) +
                        (hot ? ", " + fixed(worstT, 1) + " mm with heat at " + where(out.nodes[worstTNode].label) : std::string()));
    // The heaviest-loaded restraint, and what the held ends take (for the equipment's maker).
    const FemRestraint* heaviest = nullptr;
    for (const FemRestraint& r : out.restraints) {
        if (heaviest == nullptr || norm(r.operating) > norm(heaviest->operating)) heaviest = &r;
        if (r.what == "nozzle" || r.what == "flanged end") {
            out.lines.push_back(r.mark + " (" + r.what + ") operating: " + kN(norm(r.operating)) + ", " +
                                fixed(norm(r.momentOperating) / 1000.0, 2) + " kN m");
        }
    }
    if (heaviest != nullptr && norm(heaviest->operating) > 50000.0) {
        out.lines.push_back(heaviest->mark + " takes " + kN(norm(heaviest->operating)) +
                            " hot: it stops the line's growth - a spring, a guide instead, or room to move there");
    }
    for (const FemRestraint& r : out.restraints) {
        if (r.liftsOff) out.lines.push_back(r.mark + " lifts off: the pipe rises from the shoe - a hanger or a spring there");
    }
    for (const FemRestraint& r : out.restraints) {
        if (r.what.find("spring") == std::string::npos || !(r.weight[1] > 0.0)) continue;
        const double variation = std::abs(r.coldLoad - r.weight[1]) / r.weight[1];
        out.lines.push_back(r.mark + " spring: hot " + kN(r.weight[1]) + ", moves " + fixed(r.movement, 1) + " mm, cold " + kN(r.coldLoad) + ", varies " +
                            fixed(100.0 * variation, 0) + " %" + (variation > 0.25 ? " - over 25 %: a softer spring or a constant hanger" : ""));
    }
    if (mu > 0.0 && hot) {
        const FemRestraint* most = nullptr;
        for (const FemRestraint& r : out.restraints) {
            if (most == nullptr || norm(r.friction) > norm(most->friction)) most = &r;
        }
        if (most != nullptr && norm(most->friction) > 1.0) {
            out.lines.push_back("Friction " + fixed(mu, 1) + " at the shoes and guides: at most " + kN(norm(most->friction)) + " at " + most->mark);
        }
    }
    return out;
}

}  // namespace ctrl3d::core::piping
