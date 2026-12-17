// Pipe routes: polylines turned into pipes cut to length, elbows at the bends, tees where a run
// branches off another, and flanges or caps at the ends, each placed where it lies.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <set>
#include <sstream>
#include <string>

#include "ctrl3d/core/Piping.h"

namespace ctrl3d::core::piping {

namespace {

using Vec3 = std::array<double, 3>;
constexpr double kPi = 3.14159265358979323846;

Vec3 add(const Vec3& a, const Vec3& b, double k = 1.0) { return {a[0] + k * b[0], a[1] + k * b[1], a[2] + k * b[2]}; }
Vec3 sub(const Vec3& a, const Vec3& b) { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }
double dot(const Vec3& a, const Vec3& b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
Vec3 cross(const Vec3& a, const Vec3& b) {
    return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
}
double norm(const Vec3& a) { return std::sqrt(dot(a, a)); }
Vec3 unit(const Vec3& a) {
    const double l = norm(a);
    return l > 1e-12 ? Vec3{a[0] / l, a[1] / l, a[2] / l} : Vec3{0, 0, 0};
}

std::string number(double value) {
    char buffer[32];
    std::snprintf(buffer, sizeof buffer, "%.6g", std::round(value * 1000.0) / 1000.0);
    return buffer;
}

// The placement that takes a part's X and Y axes to 'x' and 'y' (unit, square to each other) and
// its origin to 'origin'.
Transform placed(const Vec3& origin, const Vec3& x, const Vec3& y) {
    const Vec3 z = cross(x, y);
    Transform t;
    t.m = {x[0], y[0], z[0], origin[0], x[1], y[1], z[1], origin[1], x[2], y[2], z[2], origin[2]};
    return t;
}
// Some direction square to 'y': level when it can be (a flange's holes then straddle the
// vertical, as they are drawn).
Vec3 squareTo(const Vec3& y) {
    const Vec3 up{0, 0, 1};
    Vec3 x = cross(y, up);
    if (norm(x) < 1e-6) x = cross(y, Vec3{0, 1, 0});
    return unit(x);
}

// A fitting's ports as a part lies, without making it.
std::vector<PipingPort> portsOf(PipingKind kind, const PipingChoice& choice) { return pipingPorts(kind, choice); }

// The joined systems a route can be made in: butt-welded steel, or socket fittings.
const std::vector<std::string>& routeSystems() {
    static const std::vector<std::string> systems = {"butt-weld", "pe-ef", "pvc-sc", "threaded", "press", "hyd-l", "hyd-s", "tray", "duct"};
    return systems;
}
std::string systemPipeStandard(const std::string& system) {
    if (system == "pe-ef") return "en12201";
    if (system == "pvc-sc") return "iso1452";
    if (system == "threaded") return "en10255";
    if (system == "press") return "en1057";
    if (system == "hyd-l" || system == "hyd-s") return "en10305-4";
    return {};
}
PipingKind systemKind(const std::string& system) {
    return system == "threaded" ? PipingKind::ThreadedFitting : system == "press" ? PipingKind::PressFitting
         : system == "hyd-l" || system == "hyd-s"                                   ? PipingKind::ConeFitting
                                                                                    : PipingKind::PlasticFitting;
}
std::string systemFittingStandard(const std::string& system) {
    if (system == "threaded") return "en10242";
    if (system == "press") return "en1254-7";
    if (system == "hyd-l") return "iso8434-1-l";
    if (system == "hyd-s") return "iso8434-1-s";
    return system;
}
// A threaded fitting's size for a tube's DN (EN 10255 / ISO 7).
std::string fittingSizeFor(const std::string& system, const std::string& pipeSize) {
    if (system != "threaded") return pipeSize;
    static const std::map<std::string, std::string> inches = {{"DN6", "1/8"},  {"DN8", "1/4"},     {"DN10", "3/8"},     {"DN15", "1/2"},
                                                              {"DN20", "3/4"}, {"DN25", "1"},      {"DN32", "1 1/4"},   {"DN40", "1 1/2"},
                                                              {"DN50", "2"},   {"DN65", "2 1/2"},  {"DN80", "3"},       {"DN100", "4"}};
    const auto found = inches.find(pipeSize);
    return found != inches.end() ? found->second : std::string();
}

// What stands at one end of a straight: how far it reaches into it, and whether a piece is there
// (a weld at its end) or the run is left open.
struct Stop {
    double reach = 0.0;
    bool piece = false;
};

}  // namespace

std::vector<PipingField> trayRouteFields(const PipingChoice& chosen, const PipingField& system);  // CableTray.cpp
RoutePlan planTrayRoute(const PipeRoute& route);
std::vector<PipingField> ductRouteFields(const PipingChoice& chosen, const PipingField& system);  // Duct.cpp
RoutePlan planDuctRoute(const PipeRoute& route);

std::vector<PipingField> routeFields(const PipingChoice& chosen) {
    const auto choose = [&](PipingField& field, const std::string& fallback) {
        const auto given = chosen.find(field.id);
        field.value = given != chosen.end() && std::find(field.options.begin(), field.options.end(), given->second) != field.options.end()
                          ? given->second
                          : std::find(field.options.begin(), field.options.end(), fallback) != field.options.end() ? fallback
                          : field.options.empty() ? std::string() : field.options.front();
    };
    // How it is joined: butt-welded steel (the fields below) or a socket system.
    PipingField system;
    system.id = "system";
    system.label = "System";
    system.options = routeSystems();
    choose(system, "butt-weld");
    // Supports laid along the route by the longest span.
    const auto addSupports = [&](std::vector<PipingField>& fields) {
        // What flows in it, for the line list.
        PipingField medium;
        medium.id = "medium";
        medium.label = "Medium";
        medium.options = {"water", "heating water", "chilled water", "steam", "condensate", "compressed air", "gas", "oil", "other"};
        choose(medium, "water");
        fields.push_back(medium);
        // The fall of the level straights (for draining) and vents and drains at high and low points.
        PipingField slope;
        slope.id = "slope";
        slope.label = "Slope";
        slope.options = {"none", "0.2", "0.5", "1", "2"};
        choose(slope, "none");
        fields.push_back(slope);
        PipingField vents;
        vents.id = "ventsDrains";
        vents.label = "Vents and drains";
        vents.options = {"none", "add", "valve"};
        if (system.value != "butt-weld") vents.options = {"none"};
        choose(vents, "none");
        fields.push_back(vents);
        // The operating temperature, for the expansion between the fixed points.
        PipingField temperature;
        temperature.id = "temperature";
        temperature.label = "Operating temperature";
        temperature.options = {"none", "40", "60", "90", "120", "150", "200", "250", "300", "400"};
        choose(temperature, "none");
        fields.push_back(temperature);
        // Friction at the shoes and guides the line slides on when it grows (the FE analysis).
        if (system.value == "butt-weld") {
            PipingField friction;
            friction.id = "friction";
            friction.label = "Friction at supports";
            friction.options = {"none", "0.1", "0.3"};
            choose(friction, "0.3");
            fields.push_back(friction);
            // Wind on the line (an occasional load): the basic speed, from which way.
            PipingField wind;
            wind.id = "wind";
            wind.label = "Wind";
            wind.options = {"none", "22", "24", "26", "28", "30"};
            choose(wind, "none");
            fields.push_back(wind);
            if (wind.value != "none") {
                PipingField from;
                from.id = "windFrom";
                from.label = "Wind from";
                from.options = {"both", "x", "z"};
                choose(from, "both");
                fields.push_back(from);
            }
        }
        // The design pressure, for the wall it needs (EN 13480-3 or ASME B31.3) and the flange's rating.
        PipingField pressure;
        pressure.id = "designPressure";
        pressure.label = "Design pressure";
        pressure.options = {"none", "1", "2.5", "4", "6", "10", "16", "25", "40", "63", "100", "160"};
        choose(pressure, "none");
        fields.push_back(pressure);
        const bool steel = system.value == "butt-weld" || system.value == "threaded";
        if (pressure.value != "none" && steel) {
            PipingField code;
            code.id = "designCode";
            code.label = "Design code";
            code.options = {"en13480", "asme-b31.3"};
            const auto standard = chosen.find("standard");
            const bool asme = system.value == "butt-weld" && standard != chosen.end() &&
                             (standard->second.rfind("asme", 0) == 0 || standard->second == "mss-sp43");
            choose(code, asme ? "asme-b31.3" : "en13480");
            fields.push_back(code);
            PipingField corrosion;
            corrosion.id = "corrosion";
            corrosion.label = "Corrosion allowance";
            corrosion.options = {"0", "0.5", "1", "1.5", "2", "3"};
            choose(corrosion, "1");
            fields.push_back(corrosion);
        }
        // Insulation: its material, the service it is for (or a thickness) and its cladding.
        PipingField insulation;
        insulation.id = "insulation";
        insulation.label = "Insulation";
        insulation.options = {"none", "mineral-wool", "elastomer", "pu-foam"};
        choose(insulation, "none");
        fields.push_back(insulation);
        if (insulation.value != "none") {
            PipingField service;
            service.id = "service";
            service.label = "Service";
            service.options = {"heating", "hot", "steam", "cold"};
            choose(service, insulation.value == "elastomer" ? "cold" : "heating");
            fields.push_back(service);
            PipingField thickness;
            thickness.id = "insulationThickness";
            thickness.label = "Insulation thickness";
            thickness.options = {"auto", "9", "13", "19", "25", "30", "40", "50", "60", "80", "100", "120", "150", "200"};
            choose(thickness, "auto");
            fields.push_back(thickness);
            PipingField cladding;
            cladding.id = "cladding";
            cladding.label = "Cladding";
            cladding.options = {"none", "aluminium", "galvanized", "stainless"};
            choose(cladding, insulation.value == "mineral-wool" ? "aluminium" : "none");
            fields.push_back(cladding);
        }
        PipingField supports;
        supports.id = "supports";
        supports.label = "Supports";
        supports.options = {"none"};
        for (const std::string& type : supportTypes()) {
            if (type == "anchor" || type == "guide") continue;  // set at points, not laid along
            if (system.value == "butt-weld" || type == "clamp") supports.options.push_back(type);
        }
        choose(supports, "none");
        fields.push_back(supports);
        if (supports.value != "none") {
            PipingField span;
            span.id = "supportSpan";
            span.label = "Support span";
            span.options = {"auto", "500", "750", "1000", "1500", "2000", "2500", "3000", "4000", "5000", "6000"};
            choose(span, "auto");
            fields.push_back(span);
            // Springs where the pipe moves up or down warming (it needs the temperature).
            if (temperature.value != "none") {
                PipingField springs;
                springs.id = "springs";
                springs.label = "Spring supports";
                springs.options = {"auto", "none"};
                choose(springs, "auto");
                fields.push_back(springs);
                if (springs.value == "auto") {
                    PipingField kind;
                    kind.id = "springType";
                    kind.label = "Spring type";
                    kind.options = {"auto", "variable", "constant"};
                    choose(kind, "auto");
                    fields.push_back(kind);
                    PipingField variability;
                    variability.id = "springVariability";
                    variability.label = "Variability at most";
                    variability.options = {"25", "20", "15", "10", "6"};
                    choose(variability, "25");
                    fields.push_back(variability);
                    PipingField above;
                    above.id = "springAbove";
                    above.label = "Spring where it moves more than";
                    above.options = {"2", "3", "5", "10", "15"};
                    choose(above, "5");
                    fields.push_back(above);
                }
            }
        }
    };
    if (system.value == "tray") return trayRouteFields(chosen, system);
    if (system.value == "duct") return ductRouteFields(chosen, system);
    if (system.value != "butt-weld") {
        // A socket system: the pipe's size and wall; the fittings go with them.
        std::vector<PipingField> fields = {system};
        const std::string pipeStandard = systemPipeStandard(system.value);
        const PipingKind kind = systemKind(system.value);
        const std::vector<PipingField> fitting =
            pipingFields(kind, {{"standard", systemFittingStandard(system.value)}, {"type", kind == PipingKind::ThreadedFitting ? "socket" : "coupler"}});
        const auto& made = fitting[2].options;
        PipingField size;
        size.id = "size";
        size.label = "Size";
        for (const PipeSize& p : pipeSizes(pipeStandard)) {
            if (std::find(made.begin(), made.end(), fittingSizeFor(system.value, p.name)) != made.end()) size.options.push_back(p.name);
        }
        choose(size, system.value == "threaded" ? "DN25" : system.value == "press" ? "22" : system.value == "hyd-l" || system.value == "hyd-s" ? "12" : "63");
        fields.push_back(size);
        PipingField wall;
        wall.id = "wall";
        wall.label = system.value == "pe-ef" || system.value == "pvc-sc" ? "SDR" : "Wall";
        for (const PipeWall& w : pipeWalls(pipeStandard, size.value)) wall.options.push_back(w.name);
        choose(wall, wall.options.empty() ? std::string() : wall.options.front());
        fields.push_back(wall);
        if (system.value == "threaded") {
            PipingField finish;
            finish.id = "material";
            finish.label = "Material";
            finish.options = {"galvanized", "black"};
            choose(finish, "galvanized");
            fields.push_back(finish);
        }
        if (system.value == "hyd-l" || system.value == "hyd-s") {
            // Hydraulic tube: elbows, or the tube bent between its fittings.
            PipingField bends;
            bends.id = "bends";
            bends.label = "Bends";
            bends.options = {"elbows", "bent3d", "bent5d"};
            choose(bends, "elbows");
            fields.push_back(bends);
        }
        addSupports(fields);
        return fields;
    }
    // The pipe class: the elbow's fields (standard, size, wall, radius, ends) and the flange's.
    std::vector<PipingField> fields = {system};
    for (const PipingField& field : pipingFields(PipingKind::Elbow, chosen)) {
        if (field.id == "angle") continue;
        fields.push_back(field);
    }
    // Bends: welded elbows, or the pipe bent (radius 3 or 5 times its outside).
    PipingField bends;
    bends.id = "bends";
    bends.label = "Bends";
    bends.options = {"elbows", "bent3d", "bent5d"};
    choose(bends, "elbows");
    fields.push_back(bends);
    // Smaller branches: reducing tees, weldolets, or set in (stub-in).
    PipingField branches;
    branches.id = "branches";
    branches.label = "Branches";
    branches.options = {"tees", "olets", "stub-in"};
    choose(branches, "tees");
    fields.push_back(branches);
    // How many of the butt welds are radiographed or ultrasonically tested.
    PipingField ndt;
    ndt.id = "ndt";
    ndt.label = "Volumetric testing of welds";
    ndt.options = {"auto", "0", "5", "10", "25", "100"};
    choose(ndt, "auto");
    fields.push_back(ndt);
    std::string standard, size, ends;
    for (const PipingField& field : fields) {
        if (field.id == "standard") standard = field.value;
        if (field.id == "size") size = field.value;
        if (field.id == "ends") ends = field.value;
    }
    const bool metric = size.rfind("DN", 0) == 0;
    const std::string flangeStandard = metric ? "en1092-1" : "asme-b16.5";
    PipingChoice flange;
    flange["standard"] = flangeStandard;
    for (const char* id : {"type", "rating", "facing"}) {
        const std::string key = std::string("flange") + static_cast<char>(std::toupper(id[0])) + (id + 1);
        if (const auto given = chosen.find(key); given != chosen.end()) flange[id] = given->second;
    }
    if (flange.count("type") == 0) flange["type"] = metric ? "11" : "wn";
    if (flange["type"] != "11" && flange["type"] != "wn" && flange["type"] != "01" && flange["type"] != "so") {
        flange["type"] = metric ? "11" : "wn";
    }
    flange["size"] = size;
    for (PipingField field : pipingFields(PipingKind::Flange, flange)) {
        if (field.id == "type") {
            field.options = metric ? std::vector<std::string>{"11", "01"} : std::vector<std::string>{"wn", "so"};
        } else if (field.id != "rating" && field.id != "facing") {
            continue;
        }
        field.id = std::string("flange") + static_cast<char>(std::toupper(field.id[0])) + field.id.substr(1);
        field.label = field.id == "flangeType" ? "Flanges" : field.label;
        fields.push_back(field);
    }
    addSupports(fields);
    return fields;
}

static std::vector<std::pair<double, double>> bearerCrossings(const std::vector<RouteBearer>& bearers, const Vec3& from, const Vec3& d,
                                                              double length, double outside, double reach);

namespace {

// A route of socket fittings: pipes cut to their sockets' bottoms, an elbow (90° or 45°) at each
// bend, a tee where a branch starts (a smaller branch: a short pipe and a reducer on), a reducer
// where a run goes on in another size, caps; couplers at field joints, unions (threaded) at
// "flanged" joints. Every socket is a joint of the system's kind.
RoutePlan planSocketRoute(const PipeRoute& route, std::map<std::string, std::string> spec) {
    RoutePlan plan;
    const std::string system = spec["system"];
    const PipingKind kind = systemKind(system);
    const std::string pipeStandard = systemPipeStandard(system);
    const bool cone = system == "hyd-l" || system == "hyd-s";
    const std::string joint = system == "pe-ef" ? "EF" : system == "pvc-sc" ? "SC" : system == "threaded" ? "TH" : cone ? "CF" : "PR";
    const std::string systemName = system == "pe-ef" ? "PE electrofusion" : system == "pvc-sc" ? "PVC-U" : system == "threaded" ? "threaded"
                                   : cone ? "24° cone" : "press";
    const auto fitting = [&](const std::string& type, const std::string& size, const std::string& small = {}) {
        PipingChoice c = {{"standard", systemFittingStandard(system)}, {"type", type}, {"size", fittingSizeFor(system, size)}};
        if (!small.empty()) c["small"] = fittingSizeFor(system, small);
        if (system == "threaded") c["material"] = spec["material"];
        return c;
    };
    // How far each arm takes a pipe: from the centre to its socket's bottom.
    const auto takes = [&](const PipingChoice& c) {
        std::vector<double> out;
        for (const PipingPort& p : pipingPorts(kind, c)) out.push_back(norm(p.point) - p.socket);
        return out;
    };
    const auto made = [&](const PipingChoice& c, std::size_t arms) {
        const PipingChoice full = completeChoice(kind, c);
        return pipingPorts(kind, c).size() == arms && full.at("size") == c.at("size") &&
               (c.count("small") == 0 || (full.count("small") && full.at("small") == c.at("small")));
    };
    const auto addPiece = [&](const PipingChoice& c, const Transform& placement, int run) {
        RoutePiece piece;
        piece.kind = kind;
        piece.choice = completeChoice(kind, c);
        piece.name = pipingDesignation(kind, c);
        piece.placement = placement;
        piece.run = run;
        plan.pieces.push_back(piece);
    };
    struct Straight {
        Vec3 from, to, direction;
        double length = 0.0;
        Stop head, tail;
        bool bentHead = false, bentTail = false;  // a bend of the bent tube at its start / end
        struct On { double at, reach; bool field = false; };
        std::vector<On> on;
    };
    std::vector<std::vector<Straight>> straights(route.runs.size());
    std::vector<std::string> runSize(route.runs.size());
    std::vector<double> outsideOf(route.runs.size(), 0.0);
    std::vector<std::string> wallOf(route.runs.size());

    for (std::size_t r = 0; r < route.runs.size(); ++r) {
        const PipeRun& run = route.runs[r];
        const std::string label = "run " + std::to_string(r + 1);
        const std::string size = run.size.empty() ? spec["size"] : run.size;
        const auto pipe = findPipeSize(pipeStandard, size);
        if (!pipe || !made(fitting(system == "threaded" ? "socket" : "coupler", size), 2)) {
            plan.problems.push_back(label + ": no " + systemName + " size " + size);
            continue;
        }
        runSize[r] = size;
        outsideOf[r] = pipe->outside;
        wallOf[r] = spec["wall"];
        const auto walls = pipeWalls(pipeStandard, size);
        if (std::none_of(walls.begin(), walls.end(), [&](const PipeWall& w) { return w.name == wallOf[r]; }) && !walls.empty()) {
            wallOf[r] = walls.front().name;
        }
        std::vector<Vec3> points;
        for (const auto& p : run.points) {
            if (points.empty() || norm(sub(p, points.back())) > 1.0) points.push_back(p);
        }
        for (std::size_t i = 1; i + 1 < points.size();) {
            const Vec3 a = unit(sub(points[i], points[i - 1])), b = unit(sub(points[i + 1], points[i]));
            if (dot(a, b) > std::cos(0.25 * kPi / 180.0)) points.erase(points.begin() + static_cast<long>(i));
            else ++i;
        }
        if (points.size() < 2) {
            plan.problems.push_back(label + ": needs two points");
            runSize[r].clear();
            continue;
        }
        std::vector<Straight>& line = straights[r];
        for (std::size_t i = 0; i + 1 < points.size(); ++i) {
            Straight st;
            st.from = points[i];
            st.to = points[i + 1];
            st.direction = unit(sub(st.to, st.from));
            st.length = norm(sub(st.to, st.from));
            line.push_back(st);
        }
        // The bends: 90° or 45° elbows, their centre on the corner; or the tube bent there (any angle).
        const bool bending = cone && (spec["bends"] == "bent3d" || spec["bends"] == "bent5d");
        for (std::size_t i = 1; i < line.size(); ++i) {
            const Vec3 in = line[i - 1].direction, out = line[i].direction;
            if (bending) {
                line[i - 1].bentTail = true;
                line[i].bentHead = true;
                continue;
            }
            const double angle = std::acos(std::clamp(dot(in, out), -1.0, 1.0)) * 180.0 / kPi;
            const std::string type = std::fabs(angle - 90.0) < 0.5 ? "elbow90" : std::fabs(angle - 45.0) < 0.5 ? "elbow45" : "";
            if (type.empty()) {
                plan.problems.push_back(label + ": a " + systemName + " bend is 90° or 45°, not " + number(std::round(angle * 10.0) / 10.0) +
                                        "° (point " + std::to_string(i + 1) + ")");
                continue;
            }
            const PipingChoice c = fitting(type, size);
            const auto t = takes(c);
            if (t.size() != 2) continue;
            const Vec3 x = unit(sub(out, Vec3{in[0] * dot(out, in), in[1] * dot(out, in), in[2] * dot(out, in)}));
            addPiece(c, placed(line[i].from, x, in), static_cast<int>(r));
            line[i - 1].tail = {t[0], true};
            line[i].head = {t[1], true};
        }
        // The ends: a cap, or open.
        const auto finishEnd = [&](const std::string& end, bool atStart) {
            if (end == "open") return;
            if (end != "cap") {
                plan.problems.push_back(label + ": a " + systemName + " run ends open or with a cap");
                return;
            }
            Straight& st = atStart ? line.front() : line.back();
            const Vec3 point = atStart ? st.from : st.to;
            const Vec3 outward = atStart ? Vec3{-st.direction[0], -st.direction[1], -st.direction[2]} : st.direction;
            const PipingChoice c = fitting("cap", size);
            const auto t = takes(c);
            if (t.empty()) return;
            // The cap's socket faces back into the pipe (its arm is the part's -Y).
            addPiece(c, placed(point, squareTo(outward), outward), static_cast<int>(r));
            (atStart ? st.head : st.tail) = Stop{t[0], true};
        };
        finishEnd(run.start, true);
        finishEnd(run.finish, false);
        // Couplers at field joints; unions (threaded) at flanged joints; no valves.
        for (std::size_t k = 0; k < run.points.size(); ++k) {
            const bool union_ = run.flangedAt(k), coupler = run.fieldWeldAt(k);
            if (!run.valveAt(k).empty()) {
                plan.problems.push_back(label + ": valves go on flanged steel runs (point " + std::to_string(k + 1) + ")");
                continue;
            }
            if (!union_ && !coupler) continue;
            if (union_ && system != "threaded") {
                plan.problems.push_back(label + ": a flanged joint on a " + systemName + " run: use a field joint (a coupler)");
                continue;
            }
            bool on = false;
            for (Straight& st : line) {
                const double along = dot(sub(run.points[k], st.from), st.direction);
                if (along > 1.0 && along < st.length - 1.0 && norm(sub(run.points[k], add(st.from, st.direction, along))) < 1.0) {
                    const PipingChoice c = fitting(union_ ? "union" : system == "threaded" ? "socket" : "coupler", size);
                    const auto t = takes(c);
                    if (t.size() != 2) break;
                    addPiece(c, placed(run.points[k], squareTo(st.direction), st.direction), static_cast<int>(r));
                    st.on.push_back({along, t[0], coupler && !union_});
                    on = true;
                    break;
                }
            }
            if (!on) plan.problems.push_back(label + ": the joint at point " + std::to_string(k + 1) + " is not on a straight");
        }
        for (std::size_t k = 0; k < run.points.size(); ++k) {
            if (!run.instrumentAt(k).empty()) {
                plan.problems.push_back(label + ": instruments go on welded steel runs (point " + std::to_string(k + 1) + ")");
            }
        }
        // Anchors and guides at their points (an expansion joint goes on a welded steel run).
        for (std::size_t k = 0; k < run.points.size(); ++k) {
            const std::string fixing = run.fixingAt(k);
            if (fixing.empty()) continue;
            if (fixing == "compensator") {
                plan.problems.push_back(label + ": an expansion joint goes on a welded steel run (point " + std::to_string(k + 1) + ")");
                continue;
            }
            const Straight* on = nullptr;
            for (const Straight& st : line) {
                const double along = dot(sub(run.points[k], st.from), st.direction);
                if (along > 1.0 && along < st.length - 1.0 && norm(sub(run.points[k], add(st.from, st.direction, along))) < 1.0) on = &st;
            }
            if (on == nullptr) {
                plan.problems.push_back(label + ": the " + fixing + " at point " + std::to_string(k + 1) + " is not on a straight");
                continue;
            }
            const Vec3 d = on->direction;
            Vec3 up = std::fabs(d[1]) > 0.7 ? Vec3{1, 0, 0} : sub(Vec3{0, 1, 0}, Vec3{d[0] * d[1], d[1] * d[1], d[2] * d[1]});
            if (std::fabs(d[1]) > 0.7) up = sub(up, Vec3{d[0] * d[0], d[1] * d[0], d[2] * d[0]});
            up = norm(up) > 1e-6 ? unit(up) : squareTo(d);
            const PipingChoice choice = {{"type", fixing}, {"standard", pipeStandard}, {"size", size}};
            RoutePiece piece;
            piece.kind = PipingKind::Support;
            piece.choice = completeChoice(PipingKind::Support, choice);
            piece.name = pipingDesignation(PipingKind::Support, choice);
            piece.placement = placed(run.points[k], up, d);
            piece.run = static_cast<int>(r);
            plan.pieces.push_back(piece);
        }
    }

    // Branches and runs going on from another's end.
    for (std::size_t r = 1; r < route.runs.size(); ++r) {
        if (runSize[r].empty() || straights[r].empty()) continue;
        const std::string label = "run " + std::to_string(r + 1);
        const Vec3 start = straights[r].front().from, branch = straights[r].front().direction;
        bool done = false;
        for (std::size_t j = 0; j < r && !done; ++j) {
            if (runSize[j].empty() || straights[j].empty()) continue;
            Straight& last = straights[j].back();
            if (norm(sub(last.to, start)) < 1.0 && route.runs[j].finish == "open") {
                done = true;
                if (dot(last.direction, branch) < std::cos(0.5 * kPi / 180.0)) {
                    plan.problems.push_back(label + ": a run that goes on from the end of another goes on straight");
                    break;
                }
                if (runSize[j] == runSize[r]) {
                    const PipingChoice c = fitting(system == "threaded" ? "socket" : "coupler", runSize[r]);
                    const auto t = takes(c);
                    addPiece(c, placed(start, squareTo(branch), branch), static_cast<int>(j));
                    last.tail = {t[0], true};
                    straights[r].front().head = {t[1], true};
                    break;
                }
                const bool smaller = outsideOf[r] < outsideOf[j];
                const std::string big = smaller ? runSize[j] : runSize[r], small = smaller ? runSize[r] : runSize[j];
                const PipingChoice c = fitting("reducer", big, small);
                if (!made(c, 2)) {
                    plan.problems.push_back(label + ": no " + systemName + " reducer " + big + " x " + small);
                    break;
                }
                const auto t = takes(c);  // big, small
                const Vec3 y = smaller ? branch : Vec3{-branch[0], -branch[1], -branch[2]};
                addPiece(c, placed(start, squareTo(y), y), static_cast<int>(j));
                last.tail = {smaller ? t[0] : t[1], true};
                straights[r].front().head = {smaller ? t[1] : t[0], true};
                break;
            }
            for (Straight& st : straights[j]) {
                const double along = dot(sub(start, st.from), st.direction);
                const Vec3 foot = add(st.from, st.direction, along);
                if (along <= 1.0 || along >= st.length - 1.0 || norm(sub(start, foot)) > 1.0) continue;
                done = true;
                if (std::fabs(dot(branch, st.direction)) > std::sin(0.5 * kPi / 180.0)) {
                    plan.problems.push_back(label + ": a tee's branch is square to its run");
                    break;
                }
                if (outsideOf[r] > outsideOf[j]) {
                    plan.problems.push_back(label + ": a branch is no larger than its run");
                    break;
                }
                const PipingChoice tee = fitting("tee", runSize[j]);
                const auto t = takes(tee);  // run, run, branch
                if (t.size() != 3) break;
                addPiece(tee, placed(foot, branch, st.direction), static_cast<int>(j));
                st.on.push_back({along, t[0]});
                double reach = t[2];
                if (runSize[j] != runSize[r]) {
                    // A short pipe out of the tee's branch into a reducer.
                    const PipingChoice c = fitting("reducer", runSize[j], runSize[r]);
                    if (!made(c, 2)) {
                        plan.problems.push_back(label + ": no " + systemName + " reducer " + runSize[j] + " x " + runSize[r]);
                        break;
                    }
                    const auto rt = takes(c);
                    const auto teePorts = pipingPorts(kind, tee);
                    const auto reducerPorts = pipingPorts(kind, c);
                    const double nipple = std::round(teePorts[2].socket + reducerPorts[0].socket + 10.0);
                    RoutePiece piece;
                    piece.kind = PipingKind::Pipe;
                    piece.choice = completeChoice(PipingKind::Pipe, {{"standard", pipeStandard}, {"size", runSize[j]}, {"wall", wallOf[j]},
                                                                     {"length", number(nipple)},
                                                                     {"end1", system == "threaded" ? "threaded" : "plain"},
                                                                     {"end2", system == "threaded" ? "threaded" : "plain"}});
                    piece.name = pipingDesignation(PipingKind::Pipe, piece.choice);
                    piece.length = nipple;
                    piece.placement = placed(add(foot, branch, reach), squareTo(branch), branch);
                    piece.run = static_cast<int>(r);
                    plan.pieces.push_back(piece);
                    plan.pipeLength += nipple;
                    plan.welds.push_back({add(foot, branch, reach), branch, outsideOf[j], static_cast<int>(r), false, joint});
                    plan.welds.push_back({add(foot, branch, reach + nipple), branch, outsideOf[j], static_cast<int>(r), false, joint});
                    reach += nipple + rt[0];
                    addPiece(c, placed(add(foot, branch, reach), squareTo(branch), branch), static_cast<int>(r));
                    reach += rt[1];
                }
                straights[r].front().head = {reach, true};
                break;
            }
        }
    }

    // The pipes between the fittings, a joint at each end that goes into one; the supports.
    struct Made {
        std::size_t piece, straight;
        bool head, tail;  // starts / ends at a bend of the bent tube
        Vec3 a, b;
    };
    std::vector<std::vector<Made>> madePipes(route.runs.size());
    for (std::size_t r = 0; r < route.runs.size(); ++r) {
        if (runSize[r].empty()) continue;
        for (std::size_t i = 0; i < straights[r].size(); ++i) {
            const Straight& st = straights[r][i];
            std::vector<std::pair<double, double>> taken = {{0.0, st.head.reach}};
            std::vector<bool> pieces = {st.head.piece}, fields = {false};
            auto on = st.on;
            std::sort(on.begin(), on.end(), [](const auto& a, const auto& b) { return a.at < b.at; });
            for (const auto& o : on) {
                taken.push_back({o.at - o.reach, o.at + o.reach});
                pieces.push_back(true);
                fields.push_back(o.field);
            }
            taken.push_back({st.length - st.tail.reach, st.length});
            pieces.push_back(st.tail.piece);
            fields.push_back(false);
            for (std::size_t k = 0; k + 1 < taken.size(); ++k) {
                const double from = taken[k].second, to = taken[k + 1].first;
                if (to < from + 2.0) {
                    plan.problems.push_back("run " + std::to_string(r + 1) + ", straight " + std::to_string(i + 1) + " is " +
                                            number(from + 2.0 - to) + " mm too short for its fittings");
                    continue;
                }
                const double length = std::round((to - from) * 10.0) / 10.0;
                const Vec3 a = add(st.from, st.direction, from), b = add(st.from, st.direction, to);
                RoutePiece piece;
                piece.kind = PipingKind::Pipe;
                piece.choice = completeChoice(PipingKind::Pipe, {{"standard", pipeStandard}, {"size", runSize[r]}, {"wall", wallOf[r]},
                                                                 {"length", number(length)},
                                                                 {"end1", pieces[k] && system == "threaded" ? "threaded" : "plain"},
                                                                 {"end2", pieces[k + 1] && system == "threaded" ? "threaded" : "plain"}});
                piece.name = pipingDesignation(PipingKind::Pipe, piece.choice);
                piece.length = length;
                piece.placement = placed(a, squareTo(st.direction), st.direction);
                piece.run = static_cast<int>(r);
                madePipes[r].push_back({plan.pieces.size(), i, k == 0 && st.bentHead, k + 2 == taken.size() && st.bentTail, a, b});
                plan.pieces.push_back(piece);
                plan.pipeLength += length;
                if (pieces[k]) plan.welds.push_back({a, st.direction, outsideOf[r], static_cast<int>(r), fields[k], joint});
                if (pieces[k + 1]) plan.welds.push_back({b, st.direction, outsideOf[r], static_cast<int>(r), fields[k + 1], joint});
            }
            // Clamps at most a span apart: plastic and copper need them closer than steel.
            if (spec["supports"].empty() || spec["supports"] == "none") continue;
            const double d = outsideOf[r];
            const double span = spec["supportSpan"] != "auto" && !spec["supportSpan"].empty() ? std::atof(spec["supportSpan"].c_str())
                                : system == "pe-ef"    ? std::clamp(12.0 * d, 500.0, 3000.0)
                                : system == "pvc-sc"   ? std::clamp(15.0 * d, 500.0, 3000.0)
                                : system == "press"    ? std::clamp(1000.0 + 32.0 * d, 1250.0, 3500.0)
                                                       : supportSpan(d);
            std::vector<std::pair<double, double>> free;
            for (std::size_t k = 0; k + 1 < taken.size(); ++k) {
                const double a = taken[k].second + 40.0, b = taken[k + 1].first - 40.0;
                if (b >= a) free.push_back({a, b});
            }
            if (free.empty()) continue;
            const Vec3 dir = st.direction;
            const bool vertical = std::fabs(dir[1]) > 0.7;
            Vec3 up = vertical ? Vec3{1, 0, 0} : sub(Vec3{0, 1, 0}, Vec3{dir[0] * dir[1], dir[1] * dir[1], dir[2] * dir[1]});
            if (vertical) up = sub(up, Vec3{dir[0] * dir[0], dir[1] * dir[0], dir[2] * dir[0]});
            up = norm(up) > 1e-6 ? unit(up) : squareTo(dir);
            const int n = std::max(1, static_cast<int>(std::ceil(st.length / span - 1e-9)));
            std::vector<double> at;
            const std::string metal = system == "press" || system == "threaded" ? "galvanized" : "steel";
            // Over a rack: on each beam it crosses - a U-bolt where it lies on the beam, else a
            // shoe as high as the gap - and by the span out from the first and last.
            std::vector<double> wanted;
            const auto crossings = vertical ? std::vector<std::pair<double, double>>{}
                                            : bearerCrossings(route.bearers, st.from, dir, st.length, outsideOf[r], span);
            if (!crossings.empty()) {
                for (const auto& [x, gap] : crossings) {
                    if (x < 0.0 || x > st.length) continue;
                    if (!std::any_of(free.begin(), free.end(), [&](const auto& f) { return x >= f.first && x <= f.second; })) continue;
                    PipingChoice rest = {{"type", gap < 50.0 ? "ubolt" : "shoe"}, {"standard", pipeStandard}, {"size", runSize[r]}, {"material", metal}};
                    if (gap >= 50.0) rest["height"] = number(std::round(gap));
                    RoutePiece piece;
                    piece.kind = PipingKind::Support;
                    piece.choice = completeChoice(PipingKind::Support, rest);
                    piece.name = pipingDesignation(PipingKind::Support, rest);
                    // A U-bolt's bar under the pipe on the beam: its legs down 40 mm past the pipe.
                    piece.placement = placed(add(st.from, dir, x), up, dir);
                    piece.run = static_cast<int>(r);
                    plan.pieces.push_back(piece);
                    at.push_back(x);
                }
                for (double x = crossings.front().first - span; x > 0.0; x -= span) wanted.push_back(x);
                for (double x = crossings.back().first + span; x < st.length; x += span) wanted.push_back(x);
            } else {
                for (int m = 0; m < n; ++m) wanted.push_back(st.length * (m + 0.5) / n);
            }
            for (const double want : wanted) {
                double best = -1.0, miss = 1e18;
                for (const auto& [a, b] : free) {
                    const double x = std::clamp(want, a, b);
                    if (std::fabs(x - want) < miss) {
                        miss = std::fabs(x - want);
                        best = x;
                    }
                }
                if (best < 0.0 || std::any_of(at.begin(), at.end(), [&](double o) { return std::fabs(o - best) < 80.0; })) continue;
                at.push_back(best);
                const PipingChoice clamp = {{"type", "clamp"}, {"standard", pipeStandard}, {"size", runSize[r]}, {"material", metal}};
                RoutePiece piece;
                piece.kind = PipingKind::Support;
                piece.choice = completeChoice(PipingKind::Support, clamp);
                piece.name = pipingDesignation(PipingKind::Support, clamp);
                piece.placement = placed(add(st.from, dir, best), up, dir);
                piece.run = static_cast<int>(r);
                plan.pieces.push_back(piece);
            }
        }
    }
    // Bent tube: the pipes that meet round a bend made one tube, cut to its developed length and bent.
    std::vector<bool> joined(plan.pieces.size(), false);
    std::vector<RoutePiece> bentTubes;
    for (std::size_t r = 0; r < route.runs.size(); ++r) {
        const auto& made = madePipes[r];
        for (std::size_t first = 0; first < made.size();) {
            std::size_t last = first;
            std::vector<Vec3> corners = {made[first].a};
            while (last + 1 < made.size() && made[last].tail && made[last + 1].head && made[last + 1].straight == made[last].straight + 1) {
                corners.push_back(straights[r][made[last + 1].straight].from);
                ++last;
            }
            if (last > first) {
                corners.push_back(made[last].b);
                const double radius = (spec["bends"] == "bent5d" ? 5.0 : 3.0) * outsideOf[r];
                const Vec3 y = unit(sub(corners[1], corners[0])), x = squareTo(y);
                const Vec3 z = cross(x, y);
                std::vector<std::array<double, 3>> local;
                for (const Vec3& c : corners) {
                    const Vec3 d = sub(c, corners[0]);
                    local.push_back({dot(d, x), dot(d, y), dot(d, z)});
                }
                const BendTable table = bendTable(local, radius);
                for (const std::string& problem : table.problems) plan.problems.push_back("run " + std::to_string(r + 1) + ": " + problem);
                PipingChoice choice = {{"standard", pipeStandard}, {"size", runSize[r]}, {"wall", wallOf[r]}, {"radius", number(radius)},
                                       {"path", bendPathText(local)}};
                RoutePiece piece;
                piece.kind = PipingKind::BentPipe;
                piece.choice = completeChoice(PipingKind::BentPipe, choice);
                piece.name = pipingDesignation(PipingKind::BentPipe, choice);
                piece.placement = placed(corners[0], x, y);
                piece.length = std::round(table.developed * 10.0) / 10.0;
                piece.run = static_cast<int>(r);
                for (std::size_t k = first; k <= last; ++k) {
                    joined[made[k].piece] = true;
                    plan.pipeLength -= plan.pieces[made[k].piece].length;
                }
                plan.pipeLength += piece.length;
                bentTubes.push_back(piece);
            }
            first = last + 1;
        }
    }
    if (!bentTubes.empty()) {
        std::vector<RoutePiece> kept;
        for (std::size_t i = 0; i < plan.pieces.size(); ++i) {
            if (!joined[i]) kept.push_back(plan.pieces[i]);
        }
        kept.insert(kept.end(), bentTubes.begin(), bentTubes.end());
        plan.pieces = std::move(kept);
    }
    return plan;
}

}  // namespace

// Where a level straight crosses over a bearer: how far along it, and the gap from the pipe's
// bottom down to the bearer's top (0 to 1.5 m).
// 'reach' lets it count beams up to that far past the straight's ends (where the pipe is held next).
static std::vector<std::pair<double, double>> bearerCrossings(const std::vector<RouteBearer>& bearers, const Vec3& from, const Vec3& d,
                                                              double length, double outside, double reach = 0.0) {
    std::vector<std::pair<double, double>> out;
    if (std::fabs(d[1]) > 0.05) return out;
    for (const RouteBearer& bearer : bearers) {
        const Vec3 e = sub(bearer.b, bearer.a);
        // In plan (X, Z): from + t d = a + u e.
        const double det = d[0] * (-e[2]) - d[2] * (-e[0]);
        if (std::fabs(det) < 1e-9) continue;
        const double rx = bearer.a[0] - from[0], rz = bearer.a[2] - from[2];
        const double t = (rx * (-e[2]) - rz * (-e[0])) / det;
        const double u = (d[0] * rz - d[2] * rx) / det;
        if (t < -reach || t > length + reach || u < 0.0 || u > 1.0) continue;
        const double top = bearer.a[1] + u * e[1];
        const double gap = from[1] + t * d[1] - outside / 2.0 - top;
        if (gap < -1.0 || gap > 1500.0) continue;
        out.push_back({t, std::max(gap, 0.0)});
    }
    std::sort(out.begin(), out.end());
    return out;
}

static RoutePlan planRouteParts(const PipeRoute& route) {
    RoutePlan plan;
    std::map<std::string, std::string> spec;
    for (const PipingField& field : routeFields(route.spec)) spec[field.id] = field.value;
    if (spec["system"] == "tray") return planTrayRoute(route);
    if (spec["system"] == "duct") return planDuctRoute(route);
    if (spec["system"] != "butt-weld") return planSocketRoute(route, spec);
    const FittingStandard* fitting = nullptr;
    for (const FittingStandard& each : fittingStandards()) {
        if (spec["standard"] == each.id) fitting = &each;
    }
    if (fitting == nullptr) {
        plan.problems.push_back("no such pipe standard");
        return plan;
    }
    const bool metric = spec["size"].rfind("DN", 0) == 0;
    const std::string flangeStandard = metric ? "en1092-1" : "asme-b16.5";

    // The choices of the pieces of a size.
    struct Sized {
        std::string size;
        PipeSize pipe;
        std::string wallName;
        double wall = 0.0;
        PipingChoice elbow, pipeChoice, flange, cap;
    };
    std::map<std::string, Sized> sizes;
    const auto sized = [&](std::string size) -> const Sized* {
        if (size.empty()) size = spec["size"];
        if (const auto found = sizes.find(size); found != sizes.end()) return &found->second;
        const auto pipe = findPipeSize(fitting->pipe, size);
        if (!pipe) return nullptr;
        Sized s;
        s.size = size;
        s.pipe = *pipe;
        // The route's wall at its own size; the same schedule, or the usual wall, at another.
        s.wallName = spec["wall"];
        bool found = false;
        for (const PipeWall& w : pipeWalls(fitting->pipe, size)) {
            // Metric pipe of another size takes its own usual wall (as a reducing tee's branch does).
            if (w.name == s.wallName && (!metric || size == spec["size"])) {
                s.wall = w.thickness;
                found = true;
            }
        }
        if (!found) {
            const auto walls = pipeWalls(fitting->pipe, size);
            if (walls.empty()) return nullptr;
            const std::string schedule = s.wallName.substr(0, s.wallName.find(" /"));
            const auto same = std::find_if(walls.begin(), walls.end(), [&](const PipeWall& w) {
                return !metric && w.name.find(schedule) != std::string::npos;
            });
            s.wallName = same != walls.end() ? same->name : walls.front().name;
            s.wall = same != walls.end() ? same->thickness : walls.front().thickness;
        }
        s.elbow = {{"standard", spec["standard"]}, {"size", size}, {"wall", s.wallName}, {"radius", spec["radius"]}, {"ends", spec["ends"]}};
        s.pipeChoice = {{"standard", fitting->pipe}, {"size", size}, {"wall", s.wallName}};
        s.flange = {{"standard", flangeStandard}, {"type", spec["flangeType"]}, {"rating", spec["flangeRating"]},
                    {"size", size}, {"facing", spec["flangeFacing"]}, {"wall", s.wallName}, {"end", spec["ends"]}};
        s.cap = {{"standard", spec["standard"]}, {"size", size}, {"wall", s.wallName}, {"ends", spec["ends"]}};
        return &sizes.emplace(size, s).first->second;
    };

    // Each run's straights, and what stands at the ends of each and on it (tees).
    struct Straight {
        Vec3 from, to, direction;
        double length = 0.0;
        Stop head, tail;  // at 'from' and at 'to'
        struct Tee { double at, reach; bool slipOn = false; };
        std::vector<Tee> tees;
        struct Hole { double at; Vec3 direction; double diameter; };
        std::vector<Hole> holes;  // for olets and set-in branches
    };
    std::vector<std::vector<Straight>> straights(route.runs.size());
    std::vector<const Sized*> runSize(route.runs.size(), nullptr);
    std::vector<std::set<std::size_t>> bentAt(route.runs.size());  // the straights a bend starts (its index)
    // The pipes in the order they lie along each run, to be joined round the bends.
    struct Segment {
        std::size_t piece, straight;
        bool head, tail;
        Vec3 a, b;
    };
    std::vector<std::vector<Segment>> segments(route.runs.size());
    constexpr std::size_t kNone = static_cast<std::size_t>(-1);

    const auto addWeld = [&](const Vec3& point, const Vec3& direction, double outside, int run) {
        plan.welds.push_back({point, direction, outside, run});
    };

    for (std::size_t r = 0; r < route.runs.size(); ++r) {
        const PipeRun& run = route.runs[r];
        const Sized* s = sized(run.size);
        runSize[r] = s;
        const std::string label = "run " + std::to_string(r + 1);
        if (s == nullptr) {
            plan.problems.push_back(label + ": no such size " + run.size);
            continue;
        }
        // Points closer than a millimetre are one.
        std::vector<Vec3> points;
        for (const auto& p : run.points) {
            if (points.empty() || norm(sub(p, points.back())) > 1.0) points.push_back(p);
        }
        // Points on a straight line are no bend.
        for (std::size_t i = 1; i + 1 < points.size();) {
            const Vec3 a = unit(sub(points[i], points[i - 1])), b = unit(sub(points[i + 1], points[i]));
            if (dot(a, b) > std::cos(0.25 * kPi / 180.0)) points.erase(points.begin() + static_cast<long>(i));
            else ++i;
        }
        if (points.size() < 2) {
            plan.problems.push_back(label + ": needs two points");
            continue;
        }
        std::vector<Straight>& line = straights[r];
        for (std::size_t i = 0; i + 1 < points.size(); ++i) {
            Straight st;
            st.from = points[i];
            st.to = points[i + 1];
            st.direction = unit(sub(st.to, st.from));
            st.length = norm(sub(st.to, st.from));
            line.push_back(st);
        }
        // The bends: an elbow at each, its legs reaching into the straights on both sides.
        for (std::size_t i = 1; i < line.size(); ++i) {
            const Vec3 in = line[i - 1].direction, out = line[i].direction;
            const double angle = std::acos(std::clamp(dot(in, out), -1.0, 1.0)) * 180.0 / kPi;
            if (angle > 179.5) {
                plan.problems.push_back(label + ": turns back on itself at point " + std::to_string(i + 1));
                continue;
            }
            if (spec["bends"] == "bent3d" || spec["bends"] == "bent5d") {
                // Bent, not welded: the pipe runs on round the bend; its legs give up the tangents.
                const double radius = (spec["bends"] == "bent5d" ? 5.0 : 3.0) * s->pipe.outside;
                const double tangent = radius * std::tan(angle * kPi / 360.0);
                line[i - 1].tail = {tangent, false};
                line[i].head = {tangent, false};
                bentAt[r].insert(i);
                continue;
            }
            PipingChoice elbow = s->elbow;
            elbow["angle"] = number(std::round(angle * 100.0) / 100.0);
            const auto ports = portsOf(PipingKind::Elbow, elbow);
            if (ports.size() != 2) {
                plan.problems.push_back(label + ": no elbow of " + elbow["angle"] + "° at point " + std::to_string(i + 1));
                continue;
            }
            // Where the legs meet: on the part's Y axis, as far up as the second end's line reaches it.
            const Vec3 e = ports[1].point, t = ports[1].direction;
            const double up = std::fabs(t[0]) > 1e-9 ? e[1] - e[0] / t[0] * t[1] : e[1];
            const double second = norm(sub(e, Vec3{0, up, 0}));
            const Vec3 x = unit(sub(out, Vec3{in[0] * dot(out, in), in[1] * dot(out, in), in[2] * dot(out, in)}));
            const Vec3 vertex = line[i].from;
            RoutePiece piece;
            piece.kind = PipingKind::Elbow;
            piece.choice = completeChoice(PipingKind::Elbow, elbow);
            piece.name = pipingDesignation(PipingKind::Elbow, elbow);
            piece.placement = placed(add(vertex, in, -up), x, in);
            piece.run = static_cast<int>(r);
            plan.pieces.push_back(piece);
            line[i - 1].tail = {up, true};
            line[i].head = {second, true};
        }
        // The ends: a flange or a cap, or left open.
        const auto finishEnd = [&](const std::string& kind, bool atStart) {
            Straight& st = atStart ? line.front() : line.back();
            const Vec3 point = atStart ? st.from : st.to;
            const Vec3 inward = atStart ? st.direction : Vec3{-st.direction[0], -st.direction[1], -st.direction[2]};
            Stop& stop = atStart ? st.head : st.tail;
            if (kind == "flange") {
                const auto ports = portsOf(PipingKind::Flange, s->flange);
                std::string error;
                if (ports.size() < 2 || !pipingPart(PipingKind::Flange, s->flange, &error)) {
                    plan.problems.push_back(label + ": no flange " + s->size + " " + spec["flangeRating"]);
                    return;
                }
                RoutePiece piece;
                piece.kind = PipingKind::Flange;
                piece.choice = completeChoice(PipingKind::Flange, s->flange);
                piece.name = pipingDesignation(PipingKind::Flange, s->flange);
                piece.placement = placed(point, squareTo(inward), inward);
                piece.run = static_cast<int>(r);
                plan.pieces.push_back(piece);
                stop = {ports[1].point[1], true};
            } else if (kind == "nozzle") {
                // On an equipment's nozzle: the route's flange a gasket off its face, the gasket on
                // the face, the joint's studs through both.
                const auto ports = portsOf(PipingKind::Flange, s->flange);
                std::string error;
                if (ports.size() < 2 || !pipingPart(PipingKind::Flange, s->flange, &error)) {
                    plan.problems.push_back(label + ": no flange " + s->size + " " + spec["flangeRating"]);
                    return;
                }
                const bool en = flangeStandard == "en1092-1";
                const double gap = en ? 2.0 : 1.6;
                const PipingChoice flangeChoice = completeChoice(PipingKind::Flange, s->flange);
                const std::string facing = flangeChoice.count("facing") ? flangeChoice.at("facing") : std::string();
                const Vec3 x = squareTo(inward);
                RoutePiece piece;
                piece.kind = PipingKind::Flange;
                piece.choice = flangeChoice;
                piece.name = pipingDesignation(PipingKind::Flange, s->flange);
                piece.placement = placed(add(point, inward, gap), x, inward);
                piece.run = static_cast<int>(r);
                plan.pieces.push_back(piece);
                const PipingChoice gasket = {{"standard", en ? "en1514-1" : "asme-b16.21"}, {"rating", spec["flangeRating"]}, {"size", s->size},
                                             {"type", "ibc"}, {"thickness", en ? "2" : "1.6"}};
                RoutePiece seal;
                seal.kind = PipingKind::Gasket;
                seal.choice = completeChoice(PipingKind::Gasket, gasket);
                seal.name = pipingDesignation(PipingKind::Gasket, gasket);
                seal.placement = placed(point, x, inward);
                seal.run = static_cast<int>(r);
                plan.pieces.push_back(seal);
                const auto set = studSet(flangeStandard, spec["flangeType"], spec["flangeRating"], s->size, facing, gap);
                if (set) {
                    const PipingChoice studs = {{"standard", flangeStandard}, {"type", spec["flangeType"]}, {"rating", spec["flangeRating"]},
                                                {"size", s->size}, {"facing", facing}, {"gasket", number(gap)}, {"set", "joint"}};
                    RoutePiece stud;
                    stud.kind = PipingKind::Studs;
                    stud.choice = completeChoice(PipingKind::Studs, studs);
                    stud.name = pipingDesignation(PipingKind::Studs, studs);
                    stud.placement = placed(add(point, inward, gap / 2.0), x, inward);
                    stud.run = static_cast<int>(r);
                    stud.quantity = set->count;
                    plan.pieces.push_back(stud);
                }
                stop = {gap + ports[1].point[1], true};
            } else if (kind == "cap") {
                RoutePiece piece;
                piece.kind = PipingKind::Cap;
                piece.choice = completeChoice(PipingKind::Cap, s->cap);
                piece.name = pipingDesignation(PipingKind::Cap, s->cap);
                const Vec3 outward{-inward[0], -inward[1], -inward[2]};
                piece.placement = placed(point, squareTo(outward), outward);
                piece.run = static_cast<int>(r);
                plan.pieces.push_back(piece);
                stop = {0.0, true};
            }
        };
        finishEnd(run.start, true);
        finishEnd(run.finish, false);

        // Field welds: the pipe parted there, welded on site.
        for (std::size_t k = 0; k < run.points.size(); ++k) {
            if (!run.fieldWeldAt(k) || run.flangedAt(k) || !run.valveAt(k).empty()) continue;
            bool on = false;
            for (Straight& st : line) {
                const double along = dot(sub(run.points[k], st.from), st.direction);
                if (along > 1.0 && along < st.length - 1.0 && norm(sub(run.points[k], add(st.from, st.direction, along))) < 1.0) {
                    st.tees.push_back({along, 0.0, false});
                    on = true;
                    break;
                }
            }
            if (!on) plan.problems.push_back(label + ": the field weld at point " + std::to_string(k + 1) + " is not on a straight");
        }

        // Vents on top at the high points, drains below at the low ones: a thredolet and its plug.
        if (spec["ventsDrains"] == "add" || spec["ventsDrains"] == "valve") {
            PipeRoute one;
            one.runs = {run};
            for (const RouteHighLow& hl : routeHighLows(one)) {
                // On a level straight of the stretch, or the level one beside the vertex.
                int straight = -1;
                for (int k = hl.from; k < hl.to && straight < 0; ++k) {
                    if (std::fabs(line[static_cast<std::size_t>(k)].direction[1]) < 0.05) straight = k;
                }
                if (straight < 0 && hl.from == hl.to) {
                    for (const int k : {hl.from - 1, hl.from}) {
                        if (k >= 0 && k < static_cast<int>(line.size()) && std::fabs(line[static_cast<std::size_t>(k)].direction[1]) < 0.05 &&
                            straight < 0) {
                            straight = k;
                        }
                    }
                }
                if (straight < 0) {
                    plan.problems.push_back(label + ": no level pipe at the " + (hl.high ? "high" : "low") + " point " + std::to_string(hl.from + 1) +
                                            " for a " + (hl.high ? "vent" : "drain"));
                    continue;
                }
                Straight& st = line[static_cast<std::size_t>(straight)];
                // Near the vertex (past its elbow), or in the middle of a level stretch.
                double along = st.length / 2.0;
                if (hl.from == hl.to) {
                    along = straight == hl.from ? st.head.reach + 0.5 * s->pipe.outside + 60.0 : st.length - st.tail.reach - 0.5 * s->pipe.outside - 60.0;
                }
                const Vec3 up{0, hl.high ? 1.0 : -1.0, 0};
                const PipingChoice olet = {{"type", "thredolet"}, {"standard", fitting->pipe}, {"size", s->size},
                                           {"branch", metric ? "DN15" : "NPS 1/2"}};
                const auto ports = pipingPorts(PipingKind::Olet, olet);
                const PipingChoice full = completeChoice(PipingKind::Olet, olet);
                if (ports.empty() || full.at("size") != s->size || full.at("branch") != olet.at("branch")) {
                    plan.problems.push_back(label + ": no " + std::string(hl.high ? "vent" : "drain") + " outlet on " + s->size);
                    continue;
                }
                const Vec3 foot = add(st.from, st.direction, along);
                RoutePiece piece;
                piece.kind = PipingKind::Olet;
                piece.choice = full;
                piece.name = pipingDesignation(PipingKind::Olet, olet);
                piece.placement = placed(foot, unit(cross(up, st.direction)), up);
                piece.run = static_cast<int>(r);
                plan.pieces.push_back(piece);
                addWeld(foot, up, 21.3, static_cast<int>(r));
                st.holes.push_back({along, up, 12.0});
                const PipingChoice plug = {{"standard", "en10242"}, {"type", "plug"}, {"size", "1/2"}};
                RoutePiece cap;
                cap.kind = PipingKind::ThreadedFitting;
                cap.choice = completeChoice(PipingKind::ThreadedFitting, plug);
                cap.name = pipingDesignation(PipingKind::ThreadedFitting, plug);
                Vec3 mouth = add(foot, up, ports[0].point[1]);
                if (spec["ventsDrains"] == "valve") {
                    // A hexagon nipple screwed in, a ball valve on it, the plug in the valve's far end.
                    const double engage = ports[0].socket > 0.0 ? ports[0].socket : 13.0;
                    const auto threaded = [&](const std::string& type, const Vec3& lowMouth) {
                        const PipingChoice c = {{"standard", "en10242"}, {"type", type}, {"size", "1/2"}};
                        const auto p = pipingPorts(PipingKind::ThreadedFitting, c);
                        RoutePiece piece;
                        piece.kind = PipingKind::ThreadedFitting;
                        piece.choice = completeChoice(PipingKind::ThreadedFitting, c);
                        piece.name = pipingDesignation(PipingKind::ThreadedFitting, c);
                        // The lower end: a male end goes 'engage' into the mouth below; a female one's mouth sits on it.
                        const double reach = p.empty() ? 20.0 : -p[0].point[1];
                        const double shift = type == "nipple" ? reach - engage : reach;
                        piece.placement = placed(add(lowMouth, up, shift), squareTo(up), up);
                        piece.run = static_cast<int>(r);
                        plan.pieces.push_back(piece);
                        const double top = p.size() > 1 ? p[1].point[1] : reach;
                        return add(lowMouth, up, shift + top);
                    };
                    const Vec3 nippleEnd = threaded("nipple", mouth);
                    mouth = threaded("ballvalve", add(nippleEnd, up, -engage));
                }
                cap.placement = placed(mouth, squareTo(up), up);
                cap.run = static_cast<int>(r);
                plan.pieces.push_back(cap);
            }
        }

        // Instruments on thredolets: up on a level straight, to the side on a vertical one.
        for (std::size_t k = 0; k < run.points.size(); ++k) {
            const std::string instrument = run.instrumentAt(k);
            if (instrument.empty()) continue;
            Straight* on = nullptr;
            double along = 0.0;
            for (Straight& st : line) {
                along = dot(sub(run.points[k], st.from), st.direction);
                if (along > 1.0 && along < st.length - 1.0 && norm(sub(run.points[k], add(st.from, st.direction, along))) < 1.0) {
                    on = &st;
                    break;
                }
            }
            if (on == nullptr) {
                plan.problems.push_back(label + ": the " + instrument + " at point " + std::to_string(k + 1) + " is not on a straight");
                continue;
            }
            const Vec3 d = on->direction;
            Vec3 up = std::fabs(d[1]) > 0.7 ? Vec3{1, 0, 0} : sub(Vec3{0, 1, 0}, Vec3{d[0] * d[1], d[1] * d[1], d[2] * d[1]});
            if (std::fabs(d[1]) > 0.7) up = sub(up, Vec3{d[0] * d[0], d[1] * d[0], d[2] * d[0]});
            up = norm(up) > 1e-6 ? unit(up) : squareTo(d);
            const PipingChoice olet = {{"type", "thredolet"}, {"standard", fitting->pipe}, {"size", s->size}, {"branch", metric ? "DN15" : "NPS 1/2"}};
            const PipingChoice full = completeChoice(PipingKind::Olet, olet);
            const auto ports = pipingPorts(PipingKind::Olet, olet);
            if (ports.empty() || full.at("size") != s->size || full.at("branch") != olet.at("branch")) {
                plan.problems.push_back(label + ": no instrument boss on " + s->size);
                continue;
            }
            RoutePiece boss;
            boss.kind = PipingKind::Olet;
            boss.choice = full;
            boss.name = pipingDesignation(PipingKind::Olet, olet);
            boss.placement = placed(run.points[k], unit(cross(up, d)), up);
            boss.run = static_cast<int>(r);
            plan.pieces.push_back(boss);
            addWeld(run.points[k], up, 21.3, static_cast<int>(r));
            on->holes.push_back({along, up, 12.0});
            const double top = ports[0].point[1];
            PipingChoice choice = {{"type", instrument}};
            if (instrument == "thermometer") choice["stem"] = number(std::max(30.0, std::round(top - 10.0)));
            RoutePiece piece;
            piece.kind = PipingKind::Instrument;
            piece.choice = completeChoice(PipingKind::Instrument, choice);
            piece.name = pipingDesignation(PipingKind::Instrument, choice);
            piece.placement = placed(add(run.points[k], up, top), d, up);
            piece.run = static_cast<int>(r);
            plan.pieces.push_back(piece);
        }

        // What holds it at its points: an expansion joint in the straight, an anchor or a guide under it.
        for (std::size_t k = 0; k < run.points.size(); ++k) {
            const std::string fixing = run.fixingAt(k);
            if (fixing.empty()) continue;
            Straight* on = nullptr;
            double along = 0.0;
            for (Straight& st : line) {
                along = dot(sub(run.points[k], st.from), st.direction);
                if (along > 1.0 && along < st.length - 1.0 && norm(sub(run.points[k], add(st.from, st.direction, along))) < 1.0) {
                    on = &st;
                    break;
                }
            }
            if (on == nullptr) {
                plan.problems.push_back(label + ": the " + fixing + " at point " + std::to_string(k + 1) + " is not on a straight");
                continue;
            }
            const Vec3 d = on->direction;
            if (fixing == "compensator") {
                const PipingChoice joint = {{"standard", fitting->pipe}, {"size", s->size},
                                            {"rating", spec["flangeRating"].rfind("PN", 0) == 0 ? spec["flangeRating"] : "PN16"}};
                const auto ports = pipingPorts(PipingKind::ExpansionJoint, joint);
                if (ports.size() != 2) {
                    plan.problems.push_back(label + ": no expansion joint " + s->size);
                    continue;
                }
                const double l = ports[1].point[1];
                RoutePiece piece;
                piece.kind = PipingKind::ExpansionJoint;
                piece.choice = completeChoice(PipingKind::ExpansionJoint, joint);
                piece.name = pipingDesignation(PipingKind::ExpansionJoint, joint);
                piece.placement = placed(add(run.points[k], d, -l / 2.0), squareTo(d), d);
                piece.run = static_cast<int>(r);
                plan.pieces.push_back(piece);
                on->tees.push_back({along, l / 2.0, false});
                continue;
            }
            Vec3 up = std::fabs(d[1]) > 0.7 ? Vec3{1, 0, 0} : sub(Vec3{0, 1, 0}, Vec3{d[0] * d[1], d[1] * d[1], d[2] * d[1]});
            if (std::fabs(d[1]) > 0.7) up = sub(up, Vec3{d[0] * d[0], d[1] * d[0], d[2] * d[0]});
            up = norm(up) > 1e-6 ? unit(up) : squareTo(d);
            const PipingChoice choice = {{"type", fixing}, {"standard", fitting->pipe}, {"size", s->size}};
            RoutePiece piece;
            piece.kind = PipingKind::Support;
            piece.choice = completeChoice(PipingKind::Support, choice);
            piece.name = pipingDesignation(PipingKind::Support, choice);
            piece.placement = placed(run.points[k], up, d);
            piece.run = static_cast<int>(r);
            plan.pieces.push_back(piece);
        }

        // Flanged joints and valves on the straights: two flanges face to face with a gasket and the
        // studs, or a valve between two flanges (a gasket and studs on each side; a wafer valve
        // between the flanges, long studs through both).
        for (std::size_t k = 0; k < run.points.size(); ++k) {
            const std::string valveType = run.valveAt(k);
            if (!run.flangedAt(k) && valveType.empty()) continue;
            const std::string what = valveType.empty() ? "the flanged joint" : "the valve";
            const Vec3 at = run.points[k];
            Straight* on = nullptr;
            double along = 0.0;
            for (Straight& st : line) {
                along = dot(sub(at, st.from), st.direction);
                if (along > 1.0 && along < st.length - 1.0 && norm(sub(at, add(st.from, st.direction, along))) < 1.0) {
                    on = &st;
                    break;
                }
            }
            if (on == nullptr) {
                plan.problems.push_back(label + ": " + what + " at point " + std::to_string(k + 1) + " is not on a straight");
                continue;
            }
            const auto ports = portsOf(PipingKind::Flange, s->flange);
            if (ports.size() < 2) {
                plan.problems.push_back(label + ": no flange " + s->size + " " + spec["flangeRating"]);
                continue;
            }
            const bool en = flangeStandard == "en1092-1";
            const double gap = en ? 2.0 : 1.6;
            const PipingChoice gasket = {{"standard", en ? "en1514-1" : "asme-b16.21"}, {"rating", spec["flangeRating"]}, {"size", s->size},
                                         {"type", "ibc"}, {"thickness", en ? "2" : "1.6"}};
            const PipingChoice flangeChoice = completeChoice(PipingKind::Flange, s->flange);
            const std::string facing = flangeChoice.count("facing") ? flangeChoice.at("facing") : std::string();
            const Vec3 d = on->direction;
            const Vec3 back{-d[0], -d[1], -d[2]};
            const Vec3 x = squareTo(d);
            // The valve between the gaskets: its length, and up (its stem) where the pipe lies level.
            double body = 0.0;
            bool wafer = false;
            if (!valveType.empty()) {
                PipingChoice valve = {{"standard", en ? "en558" : "asme-b16.10"}, {"type", valveType}, {"rating", spec["flangeRating"]},
                                      {"size", s->size}, {"facing", facing}};
                const auto valvePorts = portsOf(PipingKind::Valve, valve);
                const PipingChoice made = completeChoice(PipingKind::Valve, valve);
                if (valvePorts.size() < 2 || made.at("size") != s->size || made.at("rating") != spec["flangeRating"]) {
                    plan.problems.push_back(label + ": no " + valveType + " valve " + s->size + " " + spec["flangeRating"]);
                    continue;
                }
                body = valvePorts[1].point[1];
                wafer = valveType == "butterfly";
                Vec3 up = sub(Vec3{0, 1, 0}, Vec3{d[0] * d[1], d[1] * d[1], d[2] * d[1]});
                up = norm(up) > 1e-6 ? unit(up) : squareTo(d);
                RoutePiece piece;
                piece.kind = PipingKind::Valve;
                piece.choice = made;
                piece.name = pipingDesignation(PipingKind::Valve, made);
                piece.placement = placed(add(at, d, -body / 2.0), up, d);
                piece.run = static_cast<int>(r);
                plan.pieces.push_back(piece);
            }
            // The flanges' faces: at the gasket(s) on either side of the valve, or of the joint.
            const double face = valveType.empty() ? gap / 2.0 : body / 2.0 + gap;
            for (const int side : {-1, 1}) {
                RoutePiece piece;
                piece.kind = PipingKind::Flange;
                piece.choice = flangeChoice;
                piece.name = pipingDesignation(PipingKind::Flange, s->flange);
                piece.placement = placed(add(at, d, side * face), x, side < 0 ? back : d);
                piece.run = static_cast<int>(r);
                plan.pieces.push_back(piece);
            }
            std::vector<double> gaskets;  // where each gasket starts along d
            if (valveType.empty()) gaskets = {-gap / 2.0};
            else gaskets = {-body / 2.0 - gap, body / 2.0};
            for (const double g : gaskets) {
                RoutePiece seal;
                seal.kind = PipingKind::Gasket;
                seal.choice = completeChoice(PipingKind::Gasket, gasket);
                seal.name = pipingDesignation(PipingKind::Gasket, gasket);
                seal.placement = placed(add(at, d, g), x, d);
                seal.run = static_cast<int>(r);
                plan.pieces.push_back(seal);
            }
            // The studs, one at each hole (between the centre lines, as the flanges drill them): a
            // set on each side of a flanged valve; through both flanges and the wafer otherwise.
            const auto dims = flangeDims(flangeStandard, spec["flangeType"], spec["flangeRating"], s->size, facing);
            std::vector<std::pair<double, double>> sets;  // the middle of a set along d, and what lies between its flanges
            if (valveType.empty()) sets = {{0.0, gap}};
            else if (wafer) sets = {{0.0, body + 2.0 * gap}};
            else sets = {{-body / 2.0 - gap / 2.0, gap}, {body / 2.0 + gap / 2.0, gap}};
            for (const auto& [middle, between] : sets) {
                // A flanged valve's flange is about as thick as the mating one: the joint's studs.
                const auto set = studSet(flangeStandard, spec["flangeType"], spec["flangeRating"], s->size, facing, between);
                if (!set || !dims) continue;
                // The joint's whole set, its nuts too, as one light piece (a route has hundreds of studs).
                const PipingChoice studs = {{"standard", flangeStandard}, {"type", spec["flangeType"]}, {"rating", spec["flangeRating"]},
                                            {"size", s->size}, {"facing", facing}, {"gasket", number(between)}, {"set", "joint"}};
                RoutePiece stud;
                stud.kind = PipingKind::Studs;
                stud.choice = completeChoice(PipingKind::Studs, studs);
                stud.name = pipingDesignation(PipingKind::Studs, studs);
                stud.placement = placed(add(at, d, middle), x, d);
                stud.run = static_cast<int>(r);
                stud.quantity = set->count;
                plan.pieces.push_back(stud);
            }
            const bool slipOn = spec["flangeType"] == "01" || spec["flangeType"] == "so";
            on->tees.push_back({along, face + ports[1].point[1], slipOn});
        }
    }

    // Branches: a run that starts on a straight of an earlier one takes a tee there.
    for (std::size_t r = 1; r < route.runs.size(); ++r) {
        if (straights[r].empty() || runSize[r] == nullptr) continue;
        const Vec3 start = straights[r].front().from;
        const Vec3 branch = straights[r].front().direction;
        // A run that goes on from the open end of an earlier one: welded on, through a reducer when
        // its size is another.
        for (std::size_t j = 0; j < r; ++j) {
            if (runSize[j] == nullptr || straights[j].empty() || route.runs[j].finish != "open") continue;
            Straight& last = straights[j].back();
            if (norm(sub(start, last.to)) > 1.0) continue;
            const std::string label = "run " + std::to_string(r + 1);
            if (dot(branch, last.direction) < std::cos(0.5 * kPi / 180.0)) {
                plan.problems.push_back(label + ": a run that goes on from the end of another goes on straight");
                goto next;
            }
            const Sized* before = runSize[j];
            const Sized* after = runSize[r];
            if (before->size == after->size) {
                last.tail = {0.0, true};
                straights[r].front().head = {0.0, true};
                goto next;
            }
            const bool smaller = after->pipe.outside < before->pipe.outside;
            const Sized* large = smaller ? before : after;
            const Sized* small = smaller ? after : before;
            const auto h = reducerLength(large->pipe.nps, small->pipe.nps);
            if (!h) {
                plan.problems.push_back(label + ": no reducer " + large->size + " / " + small->size);
                goto next;
            }
            PipingChoice reducer = {{"standard", spec["standard"]}, {"size", large->size}, {"small", small->size},
                                    {"wall", large->wallName}, {"type", "concentric"}, {"ends", spec["ends"]}};
            RoutePiece piece;
            piece.kind = PipingKind::Reducer;
            piece.choice = completeChoice(PipingKind::Reducer, reducer);
            piece.name = pipingDesignation(PipingKind::Reducer, reducer);
            const Vec3 along = smaller ? branch : Vec3{-branch[0], -branch[1], -branch[2]};
            piece.placement = placed(start, squareTo(along), along);
            piece.run = static_cast<int>(j);
            plan.pieces.push_back(piece);
            if (smaller) {
                last.tail = {0.0, true};
                straights[r].front().head = {*h, true};
            } else {
                last.tail = {*h, true};
                straights[r].front().head = {0.0, true};
            }
            goto next;
        }
        for (std::size_t j = 0; j < r; ++j) {
            if (runSize[j] == nullptr) continue;
            for (Straight& st : straights[j]) {
                const double along = dot(sub(start, st.from), st.direction);
                const Vec3 foot = add(st.from, st.direction, along);
                if (along <= 1.0 || along >= st.length - 1.0 || norm(sub(start, foot)) > 1.0) continue;
                const std::string label = "run " + std::to_string(r + 1);
                if (std::fabs(dot(branch, st.direction)) > std::sin(0.5 * kPi / 180.0)) {
                    plan.problems.push_back(label + ": a tee's branch is square to its run");
                    goto next;
                }
                {
                    const Sized* main = runSize[j];
                    const Sized* side = runSize[r];
                    // A smaller branch on an olet or set in (stub-in), as the class says: a hole in the run pipe.
                    if (spec["branches"] != "tees" && side->pipe.outside < main->pipe.outside - 1.0) {
                        const double rr = main->pipe.outside / 2.0, rb = side->pipe.outside / 2.0;
                        const double bore = side->pipe.outside - 2.0 * side->wall;
                        if (spec["branches"] == "olets") {
                            const PipingChoice olet = {{"type", "weldolet"}, {"standard", fitting->pipe}, {"size", main->size}, {"branch", side->size}};
                            const PipingChoice full = completeChoice(PipingKind::Olet, olet);
                            const auto ports = pipingPorts(PipingKind::Olet, olet);
                            if (!ports.empty() && full.at("size") == main->size && full.at("branch") == side->size) {
                                RoutePiece piece;
                                piece.kind = PipingKind::Olet;
                                piece.choice = full;
                                piece.name = pipingDesignation(PipingKind::Olet, olet);
                                piece.placement = placed(foot, unit(cross(branch, st.direction)), branch);
                                piece.run = static_cast<int>(j);
                                plan.pieces.push_back(piece);
                                addWeld(foot, branch, side->pipe.outside, static_cast<int>(r));  // onto the run pipe
                                st.holes.push_back({along, branch, bore});
                                straights[r].front().head = {ports[0].point[1], true};
                                goto next;
                            }
                        } else {
                            // Set in: the branch's end meets the run pipe's outside, welded round.
                            st.holes.push_back({along, branch, bore});
                            straights[r].front().head = {std::sqrt(std::max(rr * rr - rb * rb, 0.0)), true};
                            goto next;
                        }
                    }
                    PipingChoice tee = {{"standard", spec["standard"]}, {"size", main->size}, {"branch", side->size},
                                        {"wall", main->wallName}, {"ends", spec["ends"]}};
                    const auto cm = reducingTee(main->pipe.nps, side->pipe.nps);
                    if (!cm) {
                        plan.problems.push_back(label + ": no tee " + main->size + " / " + side->size);
                        goto next;
                    }
                    RoutePiece piece;
                    piece.kind = PipingKind::Tee;
                    piece.choice = completeChoice(PipingKind::Tee, tee);
                    piece.name = pipingDesignation(PipingKind::Tee, tee);
                    piece.placement = placed(foot, branch, st.direction);
                    piece.run = static_cast<int>(j);
                    plan.pieces.push_back(piece);
                    st.tees.push_back({along, (*cm)[0]});
                    straights[r].front().head = {(*cm)[1], true};
                }
                goto next;
            }
        }
    next:;
    }

    // The supports: at most a span apart along each straight, on the pipe between its fittings
    // (clear of them), up against gravity (+Y); a vertical straight is held by clamps.
    const auto laySupports = [&](const Straight& st, const std::vector<std::pair<double, double>>& taken, const Sized& s, int run) {
        if (spec["supports"].empty() || spec["supports"] == "none") return;
        const double span = spec["supportSpan"] == "auto" || spec["supportSpan"].empty() ? supportSpan(s.pipe.outside)
                                                                                           : std::atof(spec["supportSpan"].c_str());
        if (!(span > 0.0)) return;
        const Vec3 d = st.direction;
        const bool vertical = std::fabs(d[1]) > 0.7;
        const std::string type = vertical ? std::string("clamp") : spec["supports"];
        PipingChoice choice = {{"type", type}, {"standard", fitting->pipe}, {"size", s.size}};
        const double clear = type == "shoe" ? (s.pipe.outside <= 170.0 ? 150.0 : s.pipe.outside <= 325.0 ? 200.0 : 250.0) + 20.0 : 50.0;
        std::vector<std::pair<double, double>> free;
        for (std::size_t k = 0; k + 1 < taken.size(); ++k) {
            const double a = taken[k].second + clear, b = taken[k + 1].first - clear;
            if (b >= a) free.push_back({a, b});
        }
        if (free.empty()) return;
        const int n = std::max(1, static_cast<int>(std::ceil(st.length / span - 1e-9)));
        Vec3 up = vertical ? Vec3{1, 0, 0} : sub(Vec3{0, 1, 0}, Vec3{d[0] * d[1], d[1] * d[1], d[2] * d[1]});
        if (vertical) up = sub(up, Vec3{d[0] * d[0], d[1] * d[0], d[2] * d[0]});
        up = norm(up) > 1e-6 ? unit(up) : squareTo(d);
        std::vector<double> placedAt;
        const auto nearestFree = [&](double want) {
            double best = -1.0, miss = 1e18;
            for (const auto& [a, b] : free) {
                const double at = std::clamp(want, a, b);
                if (std::fabs(at - want) < miss) {
                    miss = std::fabs(at - want);
                    best = at;
                }
            }
            return best;
        };
        // Over a rack: a shoe on each beam it crosses, as high as the gap; the rest by the span
        // out from the first and last beam.
        const auto crossings =
            vertical ? std::vector<std::pair<double, double>>{} : bearerCrossings(route.bearers, st.from, d, st.length, s.pipe.outside, span);
        std::vector<double> wanted;
        if (!crossings.empty()) {
            const std::string onRack = type == "anchor" || type == "guide" ? type : std::string("shoe");
            for (const auto& [at, gap] : crossings) {
                if (at < 0.0 || at > st.length) continue;  // a beam past the end: only holds the pipe beyond
                if (gap < 50.0) continue;  // resting on the beam itself
                const bool fits = std::any_of(free.begin(), free.end(), [&](const auto& f) { return at >= f.first && at <= f.second; });
                if (!fits) continue;
                PipingChoice rest = {{"type", onRack}, {"standard", fitting->pipe}, {"size", s.size}, {"height", number(std::round(gap))}};
                RoutePiece piece;
                piece.kind = PipingKind::Support;
                piece.choice = completeChoice(PipingKind::Support, rest);
                piece.name = pipingDesignation(PipingKind::Support, rest);
                piece.placement = placed(add(st.from, d, at), up, d);
                piece.run = run;
                plan.pieces.push_back(piece);
                placedAt.push_back(at);
            }
            for (double at = crossings.front().first - span; at > 0.0; at -= span) wanted.push_back(at);
            for (double at = crossings.back().first + span; at < st.length; at += span) wanted.push_back(at);
        } else {
            for (int i = 0; i < n; ++i) wanted.push_back(st.length * (i + 0.5) / n);
        }
        for (const double want : wanted) {
            const double best = nearestFree(want);
            if (best < 0.0) continue;
            bool twice = false;
            for (const double other : placedAt) twice = twice || std::fabs(other - best) < 2.0 * clear;
            if (twice) continue;
            placedAt.push_back(best);
            RoutePiece piece;
            piece.kind = PipingKind::Support;
            piece.choice = completeChoice(PipingKind::Support, choice);
            piece.name = pipingDesignation(PipingKind::Support, choice);
            piece.placement = placed(add(st.from, d, best), up, d);
            piece.run = run;
            plan.pieces.push_back(piece);
        }
    };

    // The pipes: between whatever stands on each straight.
    for (std::size_t r = 0; r < route.runs.size(); ++r) {
        const Sized* s = runSize[r];
        if (s == nullptr) continue;
        for (std::size_t i = 0; i < straights[r].size(); ++i) {
            const Straight& st = straights[r][i];
            // What is taken, in order: the head, the tees, the tail.
            std::vector<std::pair<double, double>> taken;  // [from, to] along the straight
            std::vector<bool> pieces, slips;
            taken.push_back({0.0, st.head.reach});
            pieces.push_back(st.head.piece);
            slips.push_back(false);
            std::vector<Straight::Tee> tees = st.tees;
            std::sort(tees.begin(), tees.end(), [](const auto& a, const auto& b) { return a.at < b.at; });
            for (const auto& tee : tees) {
                taken.push_back({tee.at - tee.reach, tee.at + tee.reach});
                pieces.push_back(true);
                slips.push_back(tee.slipOn);
            }
            taken.push_back({st.length - st.tail.reach, st.length});
            pieces.push_back(st.tail.piece);
            slips.push_back(false);
            laySupports(st, taken, *s, static_cast<int>(r));
            for (std::size_t k = 0; k + 1 < taken.size(); ++k) {
                const double from = taken[k].second, to = taken[k + 1].first;
                const std::string label = "run " + std::to_string(r + 1) + ", straight " + std::to_string(i + 1);
                if (to < from - 0.5) {
                    plan.problems.push_back(label + " is " + number(from - to) + " mm too short for its fittings");
                    continue;
                }
                const Vec3 a = add(st.from, st.direction, from), b = add(st.from, st.direction, to);
                if (to - from < 0.5) {
                    // Two fittings welded straight together.
                    if (pieces[k] && pieces[k + 1]) addWeld(a, st.direction, s->pipe.outside, static_cast<int>(r));
                    segments[r].push_back({kNone, i, k == 0, k + 2 == taken.size(), a, b});
                    continue;
                }
                segments[r].push_back({plan.pieces.size(), i, k == 0, k + 2 == taken.size(), a, b});
                const double length = std::round((to - from) * 10.0) / 10.0;
                PipingChoice pipe = s->pipeChoice;
                const bool slipOnBefore = slips[k] || (k == 0 && i == 0 && (route.runs[r].start == "flange" || route.runs[r].start == "nozzle") &&
                                                       (spec["flangeType"] == "01" || spec["flangeType"] == "so"));
                const bool slipOnAfter = slips[k + 1] || (k + 2 == taken.size() && i + 1 == straights[r].size() &&
                                                          (route.runs[r].finish == "flange" || route.runs[r].finish == "nozzle") &&
                                                          (spec["flangeType"] == "01" || spec["flangeType"] == "so"));
                pipe["end1"] = pieces[k] && !slipOnBefore ? spec["ends"] : "plain";
                pipe["end2"] = pieces[k + 1] && !slipOnAfter ? spec["ends"] : "plain";
                pipe["length"] = number(length);
                {
                    // The branch holes in this length: where along it, which way out (its own X, Z).
                    const Vec3 x = squareTo(st.direction), z = cross(x, st.direction);
                    std::string holes;
                    for (const auto& hole : st.holes) {
                        if (hole.at <= from || hole.at >= to) continue;
                        holes += (holes.empty() ? "" : ";") + number(hole.at - from) + " " + number(dot(hole.direction, x)) + " " +
                                 number(dot(hole.direction, z)) + " " + number(hole.diameter);
                    }
                    if (!holes.empty()) pipe["holes"] = holes;
                }
                RoutePiece piece;
                piece.kind = PipingKind::Pipe;
                piece.choice = completeChoice(PipingKind::Pipe, pipe);
                piece.name = pipingDesignation(PipingKind::Pipe, pipe);
                piece.placement = placed(a, squareTo(st.direction), st.direction);
                piece.length = length;
                piece.run = static_cast<int>(r);
                plan.pieces.push_back(piece);
                plan.pipeLength += length;
                if (pieces[k]) addWeld(a, st.direction, s->pipe.outside, static_cast<int>(r));
                if (pieces[k + 1]) addWeld(b, st.direction, s->pipe.outside, static_cast<int>(r));
            }
        }
    }
    // Bent: the pipes that meet round a bend made one bent pipe, cut to its developed length.
    std::vector<bool> joined(plan.pieces.size(), false);
    std::vector<RoutePiece> bent;
    for (std::size_t r = 0; r < route.runs.size(); ++r) {
        const auto& segs = segments[r];
        const Sized* s = runSize[r];
        if (s == nullptr || bentAt[r].empty()) continue;
        for (std::size_t first = 0; first < segs.size();) {
            std::size_t last = first;
            std::vector<Vec3> corners = {segs[first].a};
            // (A pipe with a branch's hole stays straight: the bent pipe would lose the hole.)
            const auto holed = [&](std::size_t k) { return segs[k].piece != kNone && plan.pieces[segs[k].piece].choice.count("holes") > 0; };
            while (last + 1 < segs.size() && segs[last].tail && segs[last + 1].head && segs[last + 1].straight == segs[last].straight + 1 &&
                   bentAt[r].count(segs[last + 1].straight) && !holed(last) && !holed(last + 1)) {
                corners.push_back(straights[r][segs[last + 1].straight].from);
                ++last;
            }
            if (last > first) {
                corners.push_back(segs[last].b);
                const double radius = (spec["bends"] == "bent5d" ? 5.0 : 3.0) * s->pipe.outside;
                const Vec3 y = unit(sub(corners[1], corners[0])), x = squareTo(y), z = cross(x, y);
                std::vector<std::array<double, 3>> local;
                for (const Vec3& c : corners) {
                    const Vec3 d = sub(c, corners[0]);
                    local.push_back({dot(d, x), dot(d, y), dot(d, z)});
                }
                PipingChoice choice = {{"standard", fitting->pipe}, {"size", s->size}, {"wall", s->wallName}, {"radius", number(radius)},
                                       {"path", bendPathText(local)}};
                RoutePiece piece;
                piece.kind = PipingKind::BentPipe;
                piece.choice = completeChoice(PipingKind::BentPipe, choice);
                piece.name = pipingDesignation(PipingKind::BentPipe, choice);
                piece.placement = placed(corners[0], x, y);
                piece.length = std::round(bendTable(local, radius).developed * 10.0) / 10.0;
                piece.run = static_cast<int>(r);
                for (std::size_t k = first; k <= last; ++k) {
                    if (segs[k].piece == kNone) continue;
                    joined[segs[k].piece] = true;
                    plan.pipeLength -= plan.pieces[segs[k].piece].length;
                }
                plan.pipeLength += piece.length;
                bent.push_back(piece);
            }
            first = last + 1;
        }
    }
    if (!bent.empty()) {
        std::vector<RoutePiece> kept;
        for (std::size_t i = 0; i < plan.pieces.size(); ++i) {
            if (!joined[i]) kept.push_back(plan.pieces[i]);
        }
        kept.insert(kept.end(), bent.begin(), bent.end());
        plan.pieces = std::move(kept);
    }
    // A joint is welded once, whichever pieces meet there.
    std::vector<RouteWeld> welds;
    for (const RouteWeld& weld : plan.welds) {
        if (std::none_of(welds.begin(), welds.end(), [&](const RouteWeld& w) { return norm(sub(w.point, weld.point)) < 0.5; })) {
            welds.push_back(weld);
        }
    }
    plan.welds = std::move(welds);
    for (const PipeRun& run : route.runs) {
        for (std::size_t k = 0; k < run.points.size(); ++k) {
            if (!run.fieldWeldAt(k)) continue;
            for (RouteWeld& weld : plan.welds) {
                if (norm(sub(weld.point, run.points[k])) < 0.5) weld.field = true;
            }
        }
    }
    return plan;
}

namespace {

// Insulation along each run's centre line, but clear of flanges and valves (the bolts must come
// out) and starting a branch at its run pipe's insulation; round the bends as the pipe goes.
void addInsulation(const PipeRoute& route, RoutePlan& plan) {
    std::map<std::string, std::string> spec;
    for (const PipingField& field : routeFields(route.spec)) spec[field.id] = field.value;
    if (spec["insulation"].empty() || spec["insulation"] == "none") return;
    // Each run: its corners, the cumulative distance to each, its pipe.
    struct Line {
        std::vector<Vec3> points;
        std::vector<double> at;
        double outside = 0.0, wall = 0.0, thickness = 0.0;
    };
    std::vector<Line> lines(route.runs.size());
    for (std::size_t r = 0; r < route.runs.size(); ++r) {
        Line& line = lines[r];
        for (const auto& p : route.runs[r].points) {
            if (line.points.empty() || norm(sub(p, line.points.back())) > 1.0) line.points.push_back(p);
        }
        for (std::size_t i = 1; i + 1 < line.points.size();) {
            const Vec3 a = unit(sub(line.points[i], line.points[i - 1])), b = unit(sub(line.points[i + 1], line.points[i]));
            if (dot(a, b) > std::cos(0.25 * kPi / 180.0)) line.points.erase(line.points.begin() + static_cast<long>(i));
            else ++i;
        }
        double total = 0.0;
        for (std::size_t i = 0; i < line.points.size(); ++i) {
            if (i > 0) total += norm(sub(line.points[i], line.points[i - 1]));
            line.at.push_back(total);
        }
        for (const RoutePiece& piece : plan.pieces) {
            if (piece.run != static_cast<int>(r) || (piece.kind != PipingKind::Pipe && piece.kind != PipingKind::BentPipe)) continue;
            for (const PipingPort& port : pipingPorts(piece.kind, piece.choice)) {
                line.outside = port.outside;
                line.wall = port.wall;
            }
            break;
        }
        line.thickness = spec["insulationThickness"] == "auto" || spec["insulationThickness"].empty()
                             ? insulationThickness(spec["service"], line.outside, line.wall)
                             : std::atof(spec["insulationThickness"].c_str());
    }
    // Where a point lies along a run (its distance from the start), if on it.
    const auto along = [&](const Line& line, const Vec3& p, double& s) {
        for (std::size_t i = 0; i + 1 < line.points.size(); ++i) {
            const Vec3 d = sub(line.points[i + 1], line.points[i]);
            const double l = norm(d);
            const double t = dot(sub(p, line.points[i]), d) / (l * l);
            if (t >= -1e-6 && t <= 1.0 + 1e-6 && norm(sub(p, add(line.points[i], d, t))) < 1.0) {
                s = line.at[i] + t * l;
                return true;
            }
        }
        return false;
    };
    const auto pointAt = [&](const Line& line, double s) {
        for (std::size_t i = 0; i + 1 < line.points.size(); ++i) {
            if (s <= line.at[i + 1] + 1e-9) return add(line.points[i], unit(sub(line.points[i + 1], line.points[i])), s - line.at[i]);
        }
        return line.points.back();
    };
    const double bentRadius = spec["bends"] == "bent5d" ? 5.0 : spec["bends"] == "bent3d" ? 3.0 : 1.5;
    for (std::size_t r = 0; r < route.runs.size(); ++r) {
        const Line& line = lines[r];
        if (line.points.size() < 2 || !(line.outside > 0.0) || !(line.thickness > 0.0)) continue;
        std::vector<std::pair<double, double>> clear;
        for (const RoutePiece& piece : plan.pieces) {
            if (piece.run != static_cast<int>(r) && piece.kind != PipingKind::Flange && piece.kind != PipingKind::Valve) continue;
            if (piece.kind != PipingKind::Flange && piece.kind != PipingKind::Valve) continue;
            // From the piece's origin along its axis to its far port, and room for the bolts.
            const Vec3 o = piece.placement.apply({0, 0, 0});
            double reach = 0.0;
            for (const PipingPort& port : pipingPorts(piece.kind, piece.choice)) reach = std::max(reach, norm(port.point));
            const Vec3 far = piece.placement.apply({0, reach, 0});
            double s0 = 0.0, s1 = 0.0;
            if (!along(line, o, s0) || !along(line, far, s1)) continue;
            const double room = piece.kind == PipingKind::Flange ? 80.0 + 0.4 * line.outside : 10.0;
            clear.push_back({std::min(s0, s1) - room, std::max(s0, s1) + room});
        }
        // A branch starts at its run pipe's insulation.
        for (std::size_t j = 0; j < r; ++j) {
            double s = 0.0;
            if (lines[j].points.size() >= 2 && along(lines[j], line.points.front(), s) && s > 1.0 && s < lines[j].at.back() - 1.0) {
                clear.push_back({-1.0, lines[j].outside / 2.0 + lines[j].thickness});
            }
        }
        std::sort(clear.begin(), clear.end());
        std::vector<std::pair<double, double>> lengths;
        double from = 0.0;
        for (const auto& [a, b] : clear) {
            if (a > from + 20.0) lengths.push_back({from, std::min(a, line.at.back())});
            from = std::max(from, b);
        }
        if (line.at.back() > from + 20.0) lengths.push_back({from, line.at.back()});
        const double outer = line.outside / 2.0 + line.thickness;
        for (const auto& [a, b] : lengths) {
            if (b - a < 20.0) continue;
            std::vector<Vec3> corners = {pointAt(line, a)};
            for (std::size_t i = 1; i + 1 < line.points.size(); ++i) {
                if (line.at[i] > a + 1e-6 && line.at[i] < b - 1e-6) corners.push_back(line.points[i]);
            }
            corners.push_back(pointAt(line, b));
            // Round the bends as the pipe goes, at least clear of the insulation's own size; as
            // tight as the legs allow.
            double radius = std::max(bentRadius * line.outside, outer + 2.0);
            const Vec3 y = unit(sub(corners[1], corners[0])), x = squareTo(y), z = cross(x, y);
            std::vector<std::array<double, 3>> local;
            for (const Vec3& c : corners) {
                const Vec3 d = sub(c, corners[0]);
                local.push_back({dot(d, x), dot(d, y), dot(d, z)});
            }
            while (!bendTable(local, radius).problems.empty() && radius > outer + 2.0) radius = std::max(outer + 2.0, radius * 0.8);
            if (!bendTable(local, radius).problems.empty()) continue;
            const PipingChoice choice = {{"material", spec["insulation"]}, {"outside", number(line.outside)},
                                         {"thickness", number(line.thickness)}, {"cladding", spec["cladding"].empty() ? "none" : spec["cladding"]},
                                         {"radius", number(radius)}, {"path", bendPathText(local)}};
            RoutePiece piece;
            piece.kind = PipingKind::Insulation;
            piece.choice = completeChoice(PipingKind::Insulation, choice);
            piece.name = pipingDesignation(PipingKind::Insulation, choice);
            piece.placement = placed(corners[0], x, y);
            piece.length = std::round(bendTable(local, radius).developed * 10.0) / 10.0;
            piece.run = static_cast<int>(r);
            plan.pieces.push_back(piece);
        }
    }
}

}  // namespace

void laySprings(const PipeRoute& route, RoutePlan& plan);  // PipeSprings.cpp

RoutePlan planRoute(const PipeRoute& route) {
    RoutePlan plan = planRouteParts(route);
    addInsulation(route, plan);
    laySprings(route, plan);
    return plan;
}

std::vector<RouteHighLow> routeHighLows(const PipeRoute& route) {
    if (isTrayRoute(route) || isDuctRoute(route)) return {};
    std::vector<RouteHighLow> out;
    for (std::size_t r = 0; r < route.runs.size(); ++r) {
        std::vector<Vec3> points;
        for (const auto& p : route.runs[r].points) {
            if (points.empty() || norm(sub(p, points.back())) > 1.0) points.push_back(p);
        }
        for (std::size_t i = 1; i + 1 < points.size();) {
            const Vec3 a = unit(sub(points[i], points[i - 1])), b = unit(sub(points[i + 1], points[i]));
            if (dot(a, b) > std::cos(0.25 * kPi / 180.0)) points.erase(points.begin() + static_cast<long>(i));
            else ++i;
        }
        const std::size_t n = points.size();
        for (std::size_t i = 1; i + 1 < n;) {
            // The stretch at one height from i.
            std::size_t j = i;
            while (j + 1 < n && std::fabs(points[j + 1][1] - points[i][1]) < 1.0) ++j;
            if (j + 1 >= n) break;  // reaches the run's end
            const double before = points[i - 1][1], after = points[j + 1][1], here = points[i][1];
            if (before < here - 1.0 && after < here - 1.0) out.push_back({static_cast<int>(r), true, static_cast<int>(i), static_cast<int>(j)});
            if (before > here + 1.0 && after > here + 1.0) out.push_back({static_cast<int>(r), false, static_cast<int>(i), static_cast<int>(j)});
            i = j + 1;
        }
    }
    return out;
}

PipeRun slopedRun(const PipeRun& run, double slope) {
    PipeRun out = run;
    double drop = 0.0;
    for (std::size_t i = 1; i < run.points.size(); ++i) {
        const Vec3 d = sub(run.points[i], run.points[i - 1]);
        const double level = std::hypot(d[0], d[2]);
        if (level >= 1.0 && std::fabs(d[1]) <= level) drop += std::max(0.0, slope * level + d[1]);  // what it lacks of falling
        out.points[i][1] = run.points[i][1] - drop;
    }
    return out;
}

std::vector<std::string> routeWarnings(const PipeRoute& route) {
    if (isTrayRoute(route)) return routeTrayCheck(route).lines;
    if (isDuctRoute(route)) return routeDuctCheck(route).lines;
    std::vector<std::string> out;
    std::map<std::string, std::string> spec;
    for (const PipingField& field : routeFields(route.spec)) spec[field.id] = field.value;
    const double slope = spec["slope"] == "none" || spec["slope"].empty() ? 0.0 : std::atof(spec["slope"].c_str()) / 100.0;
    for (std::size_t r = 0; r < route.runs.size() && slope > 0.0; ++r) {
        const auto& p = route.runs[r].points;
        for (std::size_t i = 0; i + 1 < p.size(); ++i) {
            const Vec3 d = sub(p[i + 1], p[i]);
            const double level = std::hypot(d[0], d[2]);
            if (level < 1.0 || std::fabs(d[1]) > level) continue;  // vertical (steeper than 45°) needs none
            const double fall = std::fabs(d[1]) / level;
            if (fall + 1e-9 < slope) {
                char buffer[256];
                std::snprintf(buffer, sizeof buffer, "run %zu: straight %zu-%zu falls %.2f %%, less than %.1f %% (%.0f mm short)", r + 1, i + 1, i + 2,
                              fall * 100.0, slope * 100.0, (slope - fall) * level);
                out.push_back(buffer);
            }
        }
    }
    // Over a rack: a pipe whose beams lie farther apart than its span.
    if (!route.bearers.empty() && spec["supports"] != "none" && !spec["supports"].empty()) {
        for (std::size_t r = 0; r < route.runs.size(); ++r) {
            const std::string size = route.runs[r].size.empty() ? spec["size"] : route.runs[r].size;
            const std::string system = spec["system"].empty() ? std::string("butt-weld") : spec["system"];
            std::string pipeStandard = "en10220";
            if (system != "butt-weld") {
                pipeStandard = systemPipeStandard(system);
            } else {
                for (const FittingStandard& each : fittingStandards()) {
                    if (spec["standard"] == each.id) pipeStandard = each.pipe;
                }
            }
            const auto pipe = findPipeSize(pipeStandard, size);
            if (!pipe) continue;
            // The span as the supports are laid: plastic and copper closer than steel.
            const double o = pipe->outside;
            const double span = spec["supportSpan"] != "auto" && !spec["supportSpan"].empty() ? std::atof(spec["supportSpan"].c_str())
                                : system == "pe-ef"                                     ? std::clamp(12.0 * o, 500.0, 3000.0)
                                : system == "pvc-sc"                                    ? std::clamp(15.0 * o, 500.0, 3000.0)
                                : system == "press"                                     ? std::clamp(1000.0 + 32.0 * o, 1250.0, 3500.0)
                                                                                        : supportSpan(o);
            const auto& p = route.runs[r].points;
            for (std::size_t i = 0; i + 1 < p.size(); ++i) {
                const Vec3 d = sub(p[i + 1], p[i]);
                const double length = norm(d);
                if (length < 1.0) continue;
                const auto crossings = bearerCrossings(route.bearers, p[i], unit(d), length, pipe->outside, span);
                for (std::size_t k = 0; k + 1 < crossings.size(); ++k) {
                    const double apart = crossings[k + 1].first - crossings[k].first;
                    if (apart > span * 1.05) {
                        char buffer[256];
                        std::snprintf(buffer, sizeof buffer, "run %zu: straight %zu-%zu rests on rack beams %.0f mm apart, more than its %.0f mm span", r + 1,
                                      i + 1, i + 2, apart, span);
                        out.push_back(buffer);
                        break;
                    }
                }
            }
        }
    }
    if (spec["ventsDrains"] != "add" && spec["ventsDrains"] != "valve") {
        for (const RouteHighLow& hl : routeHighLows(route)) {
            out.push_back("run " + std::to_string(hl.run + 1) + ": a " + (hl.high ? "high" : "low") + " point at point " + std::to_string(hl.from + 1) +
                          (hl.to != hl.from ? "-" + std::to_string(hl.to + 1) : std::string()) + " needs a " + (hl.high ? "vent" : "drain"));
        }
    }
    return out;
}

std::vector<RouteBillLine> routeBill(const RoutePlan& plan) {
    std::vector<RouteBillLine> lines;
    for (const RoutePiece& piece : plan.pieces) {
        std::string name = piece.name;
        if (piece.kind == PipingKind::Pipe) {
            name = name.substr(0, name.rfind(" - "));  // without its length
        }
        int quantity = 1;
        if (piece.kind == PipingKind::Studs && piece.choice.count("set") && piece.choice.at("set") == "joint") {
            // A joint's set: its studs counted one by one, as one stud's designation.
            PipingChoice one = piece.choice;
            one["set"] = "one";
            name = pipingDesignation(PipingKind::Studs, one);
            quantity = piece.quantity;
        }
        if (piece.kind == PipingKind::Insulation) {
            // By the metre; its cladding by the square metre.
            name = name.substr(0, name.rfind(" - "));
            name = name.substr(0, name.rfind(" - "));
            const auto cut = name.find(" - ", name.find(" - pipe ") + 1);
            const std::string cladding = cut != std::string::npos ? name.substr(cut + 3) : std::string();
            name = name.substr(0, cut);
            if (!cladding.empty()) {
                const double outer = std::atof(piece.choice.at("outside").c_str()) + 2.0 * std::atof(piece.choice.at("thickness").c_str());
                const std::string sheet = "Cladding " + cladding.substr(0, cladding.find(" cladding")) + " sheet - " + number(outer) + " outside";
                auto line = std::find_if(lines.begin(), lines.end(), [&](const RouteBillLine& l) { return l.name == sheet; });
                if (line == lines.end()) {
                    lines.push_back({sheet, 0, 0.0, 0.0});
                    line = lines.end() - 1;
                }
                ++line->count;
                line->area += kPi * outer * piece.length / 1e6;
            }
        }
        auto line = std::find_if(lines.begin(), lines.end(), [&](const RouteBillLine& l) { return l.name == name; });
        if (line == lines.end()) {
            lines.push_back({name, 0, 0.0, 0.0});
            line = lines.end() - 1;
        }
        line->count += quantity;
        line->length += piece.length;
    }
    // Two nuts on every stud: ISO 4032 hexagon nuts on metric studs, ASME heavy hex nuts (2H) on inch ones.
    for (std::size_t i = 0, n = lines.size(); i < n; ++i) {
        if (lines[i].name.rfind("Stud bolt ", 0) != 0) continue;
        const std::string rest = lines[i].name.substr(10);
        const std::string thread = rest.substr(0, rest.find(" x "));
        const std::string nut = thread[0] == 'M' ? "Hexagon nut ISO 4032 - " + thread : "Heavy hex nut ASME B18.2.2 2H - " + thread;
        auto found = std::find_if(lines.begin(), lines.end(), [&](const RouteBillLine& l) { return l.name == nut; });
        if (found == lines.end()) {
            lines.push_back({nut, 0, 0.0});
            found = lines.end() - 1;
        }
        found->count += 2 * lines[i].count;
    }
    return lines;
}

std::vector<RouteCut> routeCuts(const RoutePlan& plan) {
    std::vector<RouteCut> cuts;
    for (const RoutePiece& piece : plan.pieces) {
        if (piece.kind != PipingKind::Pipe && piece.kind != PipingKind::BentPipe) continue;
        // A bent pipe is cut straight to its developed length, then bent.
        const std::string pipe = piece.kind == PipingKind::Pipe ? piece.name.substr(0, piece.name.rfind(" - "))
                                                                 : "Pipe " + piece.name.substr(10, piece.name.find(" - R") - 10) + " (bent)";
        auto cut = std::find_if(cuts.begin(), cuts.end(), [&](const RouteCut& c) {
            return c.pipe == pipe && std::fabs(c.length - piece.length) < 0.05;
        });
        if (cut == cuts.end()) {
            cuts.push_back({pipe, piece.length, 0});
            cut = cuts.end() - 1;
        }
        ++cut->count;
    }
    std::sort(cuts.begin(), cuts.end(), [](const RouteCut& a, const RouteCut& b) {
        return a.pipe != b.pipe ? a.pipe < b.pipe : a.length > b.length;
    });
    return cuts;
}

// name=...; spec lines "key=value"; each run: "run size start finish" and its points "x y z".
std::string routeText(const PipeRoute& route) {
    std::ostringstream out;
    out << "route " << route.name << "\n";
    for (const auto& [key, value] : route.spec) out << "spec " << key << "=" << value << "\n";
    for (const PipeRun& run : route.runs) {
        out << "run " << (run.size.empty() ? "-" : run.size) << ";" << run.start << ";" << run.finish << "\n";
        for (std::size_t i = 0; i < run.points.size(); ++i) {
            const auto& p = run.points[i];
            out << "point " << number(p[0]) << " " << number(p[1]) << " " << number(p[2]) << (run.flangedAt(i) ? " flange" : "")
                << (run.valveAt(i).empty() ? "" : " valve=" + run.valveAt(i)) << (run.fieldWeldAt(i) ? " field" : "")
                << (run.fixingAt(i).empty() ? "" : " fix=" + run.fixingAt(i))
                << (run.instrumentAt(i).empty() ? "" : " inst=" + run.instrumentAt(i)) << "\n";
        }
    }
    return out.str();
}

std::optional<PipeRoute> routeFromText(const std::string& text) {
    PipeRoute route;
    std::istringstream in(text);
    bool named = false;
    for (std::string line; std::getline(in, line);) {
        if (line.rfind("route ", 0) == 0) {
            route.name = line.substr(6);
            named = true;
        } else if (line.rfind("spec ", 0) == 0) {
            const std::size_t eq = line.find('=');
            if (eq == std::string::npos) return std::nullopt;
            route.spec[line.substr(5, eq - 5)] = line.substr(eq + 1);
        } else if (line.rfind("run ", 0) == 0) {
            PipeRun run;
            std::istringstream parts(line.substr(4));
            std::string size, start, finish;
            std::getline(parts, size, ';');
            std::getline(parts, start, ';');
            std::getline(parts, finish, ';');
            run.size = size == "-" ? std::string() : size;
            run.start = start.empty() ? "open" : start;
            run.finish = finish.empty() ? "open" : finish;
            route.runs.push_back(run);
        } else if (line.rfind("point ", 0) == 0) {
            if (route.runs.empty()) return std::nullopt;
            std::istringstream parts(line.substr(6));
            std::array<double, 3> p{};
            if (!(parts >> p[0] >> p[1] >> p[2])) return std::nullopt;
            PipeRun& run = route.runs.back();
            run.points.push_back(p);
            run.flanges.resize(run.points.size(), false);
            run.valves.resize(run.points.size());
            run.fieldWelds.resize(run.points.size(), false);
            run.fixings.resize(run.points.size());
            run.instruments.resize(run.points.size());
            for (std::string mark; parts >> mark;) {
                if (mark == "flange") run.flanges.back() = true;
                else if (mark == "field") run.fieldWelds.back() = true;
                else if (mark.rfind("fix=", 0) == 0) run.fixings.back() = mark.substr(4);
                else if (mark.rfind("inst=", 0) == 0) run.instruments.back() = mark.substr(5);
                else if (mark.rfind("valve=", 0) == 0) run.valves.back() = mark.substr(6);
            }
        } else if (!line.empty()) {
            return std::nullopt;
        }
    }
    if (!named) return std::nullopt;
    return route;
}

}  // namespace ctrl3d::core::piping
