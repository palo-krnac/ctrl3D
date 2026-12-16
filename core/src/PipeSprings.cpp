// Spring supports: the loads on a route's supports, the movement warming up, and the variable
// spring or constant hanger each moving support needs (MSS SP-58 / EN 13480-3 practice).

#include <algorithm>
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
    if (isTrayRoute(route)) return {};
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
    if (isTrayRoute(route)) return;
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
    if (isTrayRoute(route)) return {};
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
    if (isTrayRoute(route)) return {};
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
    if (isTrayRoute(route)) return {};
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

}  // namespace ctrl3d::core::piping
