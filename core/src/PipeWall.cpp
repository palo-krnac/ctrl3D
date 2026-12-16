// The wall a pipe needs for its design pressure and temperature, by EN 13480-3 or ASME B31.3,
// checked against the wall of the route's pipe class; and the flange's rating against the pressure.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <set>
#include <string>

#include "ctrl3d/core/Piping.h"

namespace ctrl3d::core::piping {

namespace {

struct StressPoint {
    double temperature;  // °C
    double stress;       // MPa
};

double interpolate(const std::vector<StressPoint>& table, double temperature) {
    if (temperature <= table.front().temperature) return table.front().stress;
    for (std::size_t i = 1; i < table.size(); ++i) {
        if (temperature <= table[i].temperature) {
            const auto& a = table[i - 1];
            const auto& b = table[i];
            return a.stress + (b.stress - a.stress) * (temperature - a.temperature) / (b.temperature - a.temperature);
        }
    }
    return 0.0;  // above the table: no value
}

constexpr double kKsi = 6.894757;

std::string fixed(double value, int decimals) {
    char buffer[32];
    std::snprintf(buffer, sizeof buffer, "%.*f", decimals, value + 0.0);
    return buffer;
}

}  // namespace

const char* wallMaterialName(const std::string& material, const std::string& code) {
    const bool asme = code == "asme-b31.3";
    if (material == "stainless") return asme ? "A312 TP304" : "1.4301 (EN 10216-5)";
    if (material == "threaded") return asme ? "A53 Gr. B" : "S195T (EN 10255)";
    return asme ? "A106 Gr. B" : "P235GH (EN 10216-2)";
}

double pipeAllowableStress(const std::string& material, const std::string& code, double temperature) {
    if (code == "asme-b31.3") {
        // ASME B31.3 Table A-1 (ksi at 100, 200 ... 800 °F).
        static const std::vector<StressPoint> carbon = {
            {38, 20.0 * kKsi},  {93, 20.0 * kKsi},  {149, 20.0 * kKsi}, {204, 20.0 * kKsi}, {260, 18.9 * kKsi},
            {316, 17.3 * kKsi}, {343, 17.0 * kKsi}, {371, 16.5 * kKsi}, {399, 13.0 * kKsi}, {427, 10.8 * kKsi}};
        static const std::vector<StressPoint> stainless = {
            {38, 20.0 * kKsi},  {93, 16.7 * kKsi},  {149, 15.0 * kKsi}, {204, 13.8 * kKsi}, {260, 12.9 * kKsi},
            {316, 12.3 * kKsi}, {343, 12.0 * kKsi}, {371, 11.7 * kKsi}, {399, 11.5 * kKsi}, {427, 11.2 * kKsi}};
        return interpolate(material == "stainless" ? stainless : carbon, temperature);
    }
    // EN 13480-3: ferritic f = min(ReH,t / 1.5, Rm / 2.4); austenitic taken as Rp1.0,t / 1.5
    // (on the safe side, without the A >= 35 % rule).
    if (material == "stainless") {
        static const std::vector<StressPoint> rp10 = {{20, 230}, {100, 191}, {150, 172}, {200, 157}, {250, 145},
                                                      {300, 135}, {350, 129}, {400, 125}};
        const double r = interpolate(rp10, temperature);
        return r / 1.5;
    }
    static const std::vector<StressPoint> reh = {{20, 235}, {100, 198}, {150, 187}, {200, 170}, {250, 150},
                                                 {300, 132}, {350, 120}, {400, 112}};
    const double r = interpolate(reh, temperature);
    if (r <= 0.0) return 0.0;
    if (material == "threaded") {
        // S195T (Rm 320, ReH 195), falling with temperature as P235GH does.
        return std::min(195.0 * r / 235.0 / 1.5, 320.0 / 2.4);
    }
    return std::min(r / 1.5, 360.0 / 2.4);
}

double requiredWall(const std::string& code, double pressure, double outside, double stress) {
    const double p = pressure / 10.0;  // bar to MPa
    if (stress <= 0.0) return 0.0;
    if (code == "asme-b31.3") {
        // t = P D / (2 (S E W + P Y)), E = W = 1 (seamless), Y = 0.4.
        return p * outside / (2.0 * (stress + p * 0.4));
    }
    // EN 13480-3 (6.1-1): e = p Do / (2 f z + p), z = 1.
    return p * outside / (2.0 * stress + p);
}

double flangeRatingPressure(const std::string& rating) {
    if (rating.rfind("PN", 0) == 0) return std::atof(rating.c_str() + 2);
    // ASME B16.5 group 1.1 at 38 °C.
    static const std::map<std::string, double> classes = {{"Class 150", 19.6},  {"Class 300", 51.1},   {"Class 600", 102.1},
                                                          {"Class 900", 153.2}, {"Class 1500", 255.3}, {"Class 2500", 425.5}};
    const auto found = classes.find(rating);
    return found != classes.end() ? found->second : 0.0;
}

std::vector<WallCheck> routeWallChecks(const PipeRoute& route, const RoutePlan& plan) {
    if (isTrayRoute(route) || isDuctRoute(route)) return {};
    std::vector<WallCheck> out;
    std::map<std::string, std::string> spec;
    for (const PipingField& field : routeFields(route.spec)) spec[field.id] = field.value;
    if (spec["designPressure"].empty() || spec["designPressure"] == "none") return out;
    const double pressure = std::atof(spec["designPressure"].c_str());
    const double temperature = spec["temperature"].empty() || spec["temperature"] == "none" ? 20.0 : std::atof(spec["temperature"].c_str());
    const std::string code = spec["designCode"];
    const double corrosion = std::atof(spec["corrosion"].c_str());
    const std::string pressureText = fixed(pressure, pressure == std::floor(pressure) ? 0 : 1) + " bar at " + fixed(temperature, 0) + " °C";
    std::set<std::string> seen;
    for (const RoutePiece& piece : plan.pieces) {
        if (piece.kind != PipingKind::Pipe && piece.kind != PipingKind::BentPipe) continue;
        const std::string standard = piece.choice.count("standard") ? piece.choice.at("standard") : std::string();
        const std::string size = piece.choice.count("size") ? piece.choice.at("size") : std::string();
        const std::string wallName = piece.choice.count("wall") ? piece.choice.at("wall") : std::string();
        if (!seen.insert(standard + "|" + size + "|" + wallName).second) continue;
        const PipeStandard* made = findPipeStandard(standard);
        const auto pipe = findPipeSize(standard, size);
        if (!made || !pipe) continue;
        const auto walls = pipeWalls(standard, size);
        const auto own = std::find_if(walls.begin(), walls.end(), [&](const PipeWall& w) { return w.name == wallName; });
        if (own == walls.end()) continue;
        WallCheck check;
        check.size = pipe->name;
        check.wallName = own->name;
        check.wall = own->thickness;
        check.outside = pipe->outside;
        const std::string material = made->material;
        const std::string label = check.size + " x " + fixed(check.wall, 1) + " mm";
        if (material == "pe" || material == "pvc") {
            // A plastic pipe by its SDR's nominal pressure, lowered with temperature
            // (PE 100: 30 °C 0.87, 40 °C 0.74; PVC-U: 35 °C 0.8, 45 °C 0.63).
            double factor = 1.0;
            if (material == "pe") factor = temperature <= 20 ? 1.0 : temperature <= 30 ? 0.87 : temperature <= 40 ? 0.74 : 0.0;
            else factor = temperature <= 25 ? 1.0 : temperature <= 35 ? 0.8 : temperature <= 45 ? 0.63 : 0.0;
            check.basis = std::string(material == "pe" ? "EN 12201" : "EN ISO 1452") + ", " + own->name;
            check.allowed = own->pressure * factor;
            check.ok = factor > 0.0 && check.allowed + 1e-9 >= pressure;
            for (const PipeWall& w : walls) {
                if (w.pressure * factor + 1e-9 >= pressure && factor > 0.0) {
                    check.suggested = w.name;
                    break;
                }
            }
            check.text = label + " (" + own->name + "): " +
                         (factor > 0.0 ? "good for " + fixed(check.allowed, 1) + " bar at " + fixed(temperature, 0) + " °C"
                                       : "not for " + fixed(temperature, 0) + " °C") +
                         (check.ok ? ", enough for " : ", too weak for ") + pressureText;
            if (!check.ok && !check.suggested.empty()) check.text += " - use " + check.suggested;
            out.push_back(check);
            continue;
        }
        if (material != "steel" && material != "stainless") continue;  // copper, press: by the system's own rating
        const std::string grade = standard == "en10255" ? "threaded" : material;
        check.stress = pipeAllowableStress(grade, code, temperature);
        check.basis = std::string(code == "asme-b31.3" ? "ASME B31.3" : "EN 13480-3") + ", " + wallMaterialName(grade, code);
        if (check.stress <= 0.0) {
            check.ok = false;
            check.text = label + ": " + wallMaterialName(grade, code) + " has no allowable stress at " + fixed(temperature, 0) + " °C";
            out.push_back(check);
            continue;
        }
        check.pressureWall = requiredWall(code, pressure, check.outside, check.stress);
        // A thread takes its depth off the wall (0.64 of its pitch).
        double thread = 0.0;
        if (standard == "en10255") {
            if (const auto t = pipeThread(pipe->dn)) thread = 0.64 * t->pitch;
        }
        // The nominal wall must leave it after the mill's 12.5 % under-tolerance and the allowances.
        check.required = (check.pressureWall + corrosion + thread) / (1.0 - 0.125);
        check.ok = check.wall + 1e-9 >= check.required;
        for (const PipeWall& w : walls) {
            if (w.thickness + 1e-9 >= check.required && (check.suggested.empty() || w.thickness < check.suggestedWall)) {
                check.suggested = w.name;
                check.suggestedWall = w.thickness;
            }
        }
        check.text = label + ": needs " + fixed(check.required, 2) + " mm (" + fixed(check.pressureWall, 2) + " for " + pressureText + ", f " +
                     fixed(check.stress, 0) + " MPa" + (corrosion > 0.0 ? " + " + fixed(corrosion, 1) + " corrosion" : std::string()) +
                     (thread > 0.0 ? " + " + fixed(thread, 2) + " thread" : std::string()) + ", 12.5 % tolerance) - " +
                     (check.ok ? "OK" : "too thin") + (check.ok || check.suggested.empty() ? std::string() : ", use " + check.suggested);
        out.push_back(check);
    }
    // The flange's rating (at room temperature) against the pressure.
    if (spec["system"] == "butt-weld" || spec["system"].empty()) {
        bool flanged = false;
        for (const RoutePiece& piece : plan.pieces) flanged = flanged || piece.kind == PipingKind::Flange;
        const double rated = flangeRatingPressure(spec["flangeRating"]);
        if (flanged && rated > 0.0) {
            WallCheck check;
            check.size = "flanges";
            check.basis = spec["flangeRating"];
            check.allowed = rated;
            check.ok = rated + 1e-9 >= pressure;
            check.text = "Flanges " + spec["flangeRating"] + ": " + fixed(rated, 1) + " bar at room temperature" +
                         (check.ok ? ", enough for " : ", too low for ") + fixed(pressure, pressure == std::floor(pressure) ? 0 : 1) + " bar" +
                         (temperature > 50.0 ? " (less when hot: see EN 1092-1 / ASME B16.5 tables)" : "");
            out.push_back(check);
        }
    }
    return out;
}

}  // namespace ctrl3d::core::piping
