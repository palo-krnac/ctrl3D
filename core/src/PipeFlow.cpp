// Flow in pipes: the fluid's density and viscosity, Darcy-Weisbach with Colebrook's friction
// factor, the loss coefficients of fittings and valves, the sizes a flow fits, and a route's runs.
#include <algorithm>
#include <cmath>
#include <string>

#include "ctrl3d/core/Piping.h"

namespace ctrl3d::core::piping {

namespace {

constexpr double kPi = 3.14159265358979323846;

double between(const std::vector<std::pair<double, double>>& table, double x) {
    if (x <= table.front().first) return table.front().second;
    for (std::size_t i = 0; i + 1 < table.size(); ++i) {
        if (x <= table[i + 1].first) {
            const double t = (x - table[i].first) / (table[i + 1].first - table[i].first);
            return table[i].second + t * (table[i + 1].second - table[i].second);
        }
    }
    return table.back().second;
}

// Water at 1 bar (the pressure hardly matters): density kg/m³ and viscosity mPa s by °C.
const std::vector<std::pair<double, double>> kWaterDensity = {{0, 999.8},  {10, 999.7}, {20, 998.2}, {30, 995.7},
                                                              {40, 992.2}, {50, 988.0}, {60, 983.2}, {70, 977.8},
                                                              {80, 971.8}, {90, 965.3}, {100, 958.4}};
const std::vector<std::pair<double, double>> kWaterViscosity = {{0, 1.792},  {10, 1.307}, {20, 1.002}, {30, 0.798},
                                                                {40, 0.653}, {50, 0.547}, {60, 0.467}, {70, 0.404},
                                                                {80, 0.355}, {90, 0.315}, {100, 0.282}};
// Saturated steam by pressure (bar absolute): its temperature and density.
const std::vector<std::pair<double, double>> kSteamTemperature = {{1, 99.6},   {2, 120.2},  {3, 133.5},  {4, 143.6},
                                                                  {5, 151.8},  {6, 158.8},  {8, 170.4},  {10, 179.9},
                                                                  {15, 198.3}, {20, 212.4}, {30, 233.9}, {40, 250.4}};
const std::vector<std::pair<double, double>> kSteamDensity = {{1, 0.590},  {2, 1.129},  {3, 1.651},  {4, 2.163},
                                                              {5, 2.669},  {6, 3.170},  {8, 4.161},  {10, 5.145},
                                                              {15, 7.593}, {20, 10.04}, {30, 15.00}, {40, 20.09}};

std::string number1(double v) {
    char buffer[32];
    std::snprintf(buffer, sizeof buffer, "%.1f", v);
    return buffer;
}

}  // namespace

const std::vector<std::string>& flowFluids() {
    static const std::vector<std::string> fluids = {"water", "air", "steam", "oil", "oil-return", "oil-suction"};
    return fluids;
}

FluidState fluidState(const std::string& fluid, double temperature, double pressure) {
    FluidState s;
    s.fluid = fluid;
    s.temperature = temperature;
    s.pressure = pressure;
    if (!(pressure > 0.0)) {
        s.problem = "the pressure (absolute) must be above 0";
        return s;
    }
    if (fluid == "water") {
        if (temperature < 0.0 || temperature > 100.0) s.problem = "water is taken from 0 to 100 °C";
        s.density = between(kWaterDensity, temperature);
        s.viscosity = between(kWaterViscosity, temperature) * 1e-3;
    } else if (fluid == "air") {
        const double t = temperature + 273.15;
        s.density = pressure * 1e5 / (287.05 * t);
        s.viscosity = 1.716e-5 * std::pow(t / 273.15, 1.5) * (273.15 + 110.4) / (t + 110.4);
    } else if (fluid == "steam") {
        if (pressure < 1.0 || pressure > 40.0) s.problem = "steam is taken from 1 to 40 bar absolute";
        const double saturated = between(kSteamTemperature, pressure);
        const double rho = between(kSteamDensity, pressure);
        if (temperature <= saturated + 0.5) {
            s.temperature = saturated;
            s.density = rho;
        } else {
            // Superheated: as a gas, with the saturated state's departure from the ideal one.
            const double ideal = pressure * 1e5 / (461.5 * (saturated + 273.15));
            s.density = pressure * 1e5 / (461.5 * (temperature + 273.15)) * (rho / ideal);
        }
        s.viscosity = (12.0 + (s.temperature - 100.0) * 0.036) * 1e-6;
    } else if (fluid == "oil" || fluid == "oil-return" || fluid == "oil-suction") {
        // Hydraulic oil HLP 46 (ISO VG 46): 46 mm²/s at 40 °C, 6.8 at 100 °C (Walther, ASTM D341);
        // 870 kg/m³ at 15 °C.
        if (temperature < -20.0 || temperature > 120.0) s.problem = "hydraulic oil is taken from -20 to 120 °C";
        const double t1 = std::log10(313.15), t2 = std::log10(373.15);
        const double w1 = std::log10(std::log10(46.0 + 0.7)), w2 = std::log10(std::log10(6.8 + 0.7));
        const double b = (w1 - w2) / (t2 - t1), a = w1 + b * t1;
        const double nu = std::pow(10.0, std::pow(10.0, a - b * std::log10(temperature + 273.15))) - 0.7;  // mm²/s
        s.density = 870.0 * (1.0 - 0.00065 * (temperature - 15.0));
        s.viscosity = nu * 1e-6 * s.density;
    } else {
        s.problem = "no such fluid";
    }
    return s;
}

double flowVelocityLimit(const std::string& fluid) {
    if (fluid == "air") return 20.0;
    if (fluid == "steam") return 30.0;
    // Hydraulics: pressure lines 5 m/s, return lines 3, suction lines 1.2 (DIN 24346 / ISO 4413 practice).
    if (fluid == "oil") return 5.0;
    if (fluid == "oil-return") return 3.0;
    if (fluid == "oil-suction") return 1.2;
    return 2.0;
}

double pipeRoughness(const std::string& standard) {
    if (standard == "asme-b36.19" || standard == "iso1127" || standard == "din11850") return 0.015;
    if (standard == "en12201" || standard == "iso1452") return 0.007;
    if (standard == "en1057" || standard == "en10305-4") return 0.0015;
    if (standard == "en10255") return 0.15;  // galvanized threaded tube
    return 0.045;
}

FlowResult pipeFlow(const FlowInput& in) {
    FlowResult r;
    r.state = fluidState(in.fluid, in.temperature, in.pressure);
    if (!r.state.problem.empty()) r.notes.push_back(r.state.problem);
    r.velocityLimit = flowVelocityLimit(in.fluid);
    if (!(in.inside > 0.0) || !(r.state.density > 0.0)) return r;
    const double d = in.inside / 1000.0, area = kPi * d * d / 4.0;
    const double q = in.volumeFlow > 0.0 ? in.volumeFlow / 3600.0 : in.massFlow / 3600.0 / r.state.density;  // m³/s
    r.velocity = q / area;
    r.reynolds = r.state.density * r.velocity * d / r.state.viscosity;
    const double e = in.roughness / 1000.0 / d;
    if (r.reynolds <= 0.0) {
        r.regime = "none";
    } else if (r.reynolds < 2300.0) {
        r.regime = "laminar";
        r.friction = 64.0 / r.reynolds;
    } else {
        r.regime = r.reynolds < 4000.0 ? "transitional" : "turbulent";
        // Colebrook-White, from Swamee and Jain's explicit guess.
        double f = 0.25 / std::pow(std::log10(e / 3.7 + 5.74 / std::pow(r.reynolds, 0.9)), 2.0);
        for (int i = 0; i < 50; ++i) {
            const double next = 1.0 / std::pow(-2.0 * std::log10(e / 3.7 + 2.51 / (r.reynolds * std::sqrt(f))), 2.0);
            const bool settled = std::fabs(next - f) < 1e-12;
            f = next;
            if (settled) break;
        }
        r.friction = f;
        if (r.regime == "transitional") r.notes.push_back("the flow is between laminar and turbulent: the loss is uncertain");
    }
    const double dynamic = r.state.density * r.velocity * r.velocity / 2.0;
    r.pressureDropPipe = r.friction * in.length / d * dynamic;
    r.pressureDropFittings = in.k * dynamic;
    r.pressureDrop = r.pressureDropPipe + r.pressureDropFittings;
    r.perHundred = r.friction * 100.0 / d * dynamic;
    if (r.velocity > r.velocityLimit) {
        r.notes.push_back("the velocity " + number1(r.velocity) + " m/s is over the usual " + number1(r.velocityLimit) + " m/s");
    }
    const bool oil = in.fluid.rfind("oil", 0) == 0;
    if (!oil && in.fluid != "water" && r.pressureDrop > 0.1 * in.pressure * 1e5) {
        r.notes.push_back("the gas loses over a tenth of its pressure: it expands along the line; work it out in shorter lengths");
    }
    return r;
}

std::vector<FlowSize> flowBySize(const FlowInput& input, const std::string& standard) {
    std::vector<FlowSize> out;
    bool chosen = false;
    for (const PipeSize& size : pipeSizes(standard)) {
        const auto walls = pipeWalls(standard, size.name);
        if (walls.empty()) continue;
        FlowInput in = input;
        in.inside = size.outside - 2.0 * walls.front().thickness;
        in.length = 100.0;
        in.k = 0.0;
        const FlowResult r = pipeFlow(in);
        FlowSize s;
        s.size = size.name;
        s.inside = in.inside;
        s.velocity = r.velocity;
        s.perHundred = r.perHundred;
        s.withinLimit = r.velocity <= r.velocityLimit;
        if (s.withinLimit && !chosen && r.velocity > 0.0) s.chosen = chosen = true;
        out.push_back(s);
    }
    return out;
}

double pieceLossCoefficient(const RoutePiece& piece) {
    const auto value = [&](const char* key) {
        const auto found = piece.choice.find(key);
        return found != piece.choice.end() ? found->second : std::string();
    };
    switch (piece.kind) {
        case PipingKind::Elbow: {
            const double angle = std::atof(value("angle").c_str());
            const std::string radius = value("radius");
            // 90° long radius 0.2 (14 fT), short radius 0.3, 3D 0.17, 5D 0.15; in proportion to the angle up to 90°, a 180° return 0.33.
            double k90 = radius == "sr" ? 0.3 : radius == "3d" ? 0.17 : radius == "5d" ? 0.15 : 0.2;
            if (angle >= 179.0) return 1.65 * k90;
            return k90 * std::clamp(angle > 0.0 ? angle : 90.0, 0.0, 90.0) / 90.0;
        }
        case PipingKind::PlasticFitting:
        case PipingKind::ThreadedFitting:
        case PipingKind::PressFitting: {
            // Socket fittings turn sharper than butt-welding ones (threaded elbow 0.7, press 0.5).
            const std::string type = value("type");
            const bool threaded = piece.kind == PipingKind::ThreadedFitting;
            if (type == "elbow90") return threaded ? 0.7 : 0.5;
            if (type == "elbow45") return threaded ? 0.35 : 0.3;
            if (type == "tee") return threaded ? 0.6 : 0.4;
            if (type == "reducer") return 0.15;
            if (type == "union" || type == "coupler" || type == "socket") return 0.05;
            return 0.0;
        }
        case PipingKind::BentPipe: {
            // Each bend: 3D 0.17, 5D 0.15 at 90°, in proportion to its angle.
            const double radius = std::atof(value("radius").c_str());
            const auto corners = bendPathFrom(value("path"));
            const auto table = bendTable(corners, radius);
            double k = 0.0, outside = 0.0;
            for (const PipingPort& port : pipingPorts(piece.kind, piece.choice)) outside = port.outside;
            const double k90 = outside > 0.0 && radius / outside >= 4.5 ? 0.15 : 0.17;
            for (const BendStep& step : table.steps) k += k90 * std::min(step.angle, 90.0) / 90.0;
            return k;
        }
        case PipingKind::Tee: return 0.2;  // through the run
        case PipingKind::Reducer: return 0.1;
        case PipingKind::Valve: {
            const std::string type = value("type");
            if (type == "gate") return 0.15;
            if (type == "globe") return 6.0;
            if (type == "ball") return 0.05;
            if (type == "butterfly") return 0.6;
            if (type == "check") return 2.0;
            if (type == "strainer") return 2.5;
            return 0.0;
        }
        default: return 0.0;
    }
}

std::vector<RunFlow> routeFlow(const PipeRoute& route, const FlowInput& input, const std::map<int, double>& runFlows) {
    if (isTrayRoute(route) || isDuctRoute(route)) return {};
    const RoutePlan plan = planRoute(route);
    std::vector<RunFlow> out;
    std::string standard;
    for (const PipingField& field : routeFields(route.spec)) {
        if (field.id == "standard") standard = field.value;
    }
    std::string pipeStandard = "en10220";
    for (const FittingStandard& f : fittingStandards()) {
        if (f.id == standard) pipeStandard = f.pipe;
    }
    std::string system;
    for (const PipingField& field : routeFields(route.spec)) {
        if (field.id == "system") system = field.value;
    }
    if (system == "pe-ef") pipeStandard = "en12201";
    if (system == "pvc-sc") pipeStandard = "iso1452";
    if (system == "threaded") pipeStandard = "en10255";
    if (system == "press") pipeStandard = "en1057";
    if (system == "hyd-l" || system == "hyd-s") pipeStandard = "en10305-4";
    for (std::size_t r = 0; r < route.runs.size(); ++r) {
        RunFlow run;
        run.run = static_cast<int>(r);
        const PipeRun& pr = route.runs[r];
        for (std::size_t i = 0; i + 1 < pr.points.size(); ++i) {
            const auto& a = pr.points[i];
            const auto& b = pr.points[i + 1];
            run.length += std::sqrt((b[0] - a[0]) * (b[0] - a[0]) + (b[1] - a[1]) * (b[1] - a[1]) + (b[2] - a[2]) * (b[2] - a[2])) / 1000.0;
        }
        double inside = 0.0;
        for (const RoutePiece& piece : plan.pieces) {
            if (piece.run != run.run) continue;
            run.k += pieceLossCoefficient(piece);
            if ((piece.kind == PipingKind::Pipe || piece.kind == PipingKind::BentPipe) && inside == 0.0) {
                const auto size = findPipeSize(piece.choice.count("standard") ? piece.choice.at("standard") : pipeStandard,
                                               piece.choice.count("size") ? piece.choice.at("size") : std::string());
                double wall = 0.0;
                if (size) {
                    for (const PipeWall& w : pipeWalls(piece.choice.at("standard"), size->name)) {
                        if (w.name == piece.choice.at("wall")) wall = w.thickness;
                    }
                    inside = size->outside - 2.0 * wall;
                }
            }
        }
        // Into a branch from its tee's side.
        for (const RoutePiece& piece : plan.pieces) {
            const bool tee = piece.kind == PipingKind::Tee || piece.kind == PipingKind::Olet ||
                             (piece.choice.count("type") && piece.choice.at("type") == "tee" && piece.kind != PipingKind::Support);
            if (!tee || pr.points.empty()) continue;
            const auto o = piece.placement.apply({0, 0, 0});
            const auto& p = pr.points.front();
            if (std::hypot(o[0] - p[0], o[1] - p[1], o[2] - p[2]) < 1.0) run.k += 1.0;
        }
        FlowInput in = input;
        in.inside = inside;
        in.length = run.length;
        in.k = run.k;
        in.roughness = pipeRoughness(pipeStandard);
        if (const auto own = runFlows.find(run.run); own != runFlows.end()) {
            if (input.volumeFlow > 0.0) in.volumeFlow = own->second;
            else in.massFlow = own->second;
        }
        run.result = pipeFlow(in);
        out.push_back(run);
    }
    return out;
}

double pumpHead(const PumpCurve& p, double q) {
    // Lagrange through (0, H0), (Qr, Hr), (Qm, Hm).
    const double x0 = 0.0, x1 = p.ratedFlow, x2 = p.maxFlow;
    if (!(x1 > 0.0) || !(x2 > x1)) return p.shutoffHead;
    const double l0 = (q - x1) * (q - x2) / ((x0 - x1) * (x0 - x2));
    const double l1 = (q - x0) * (q - x2) / ((x1 - x0) * (x1 - x2));
    const double l2 = (q - x0) * (q - x1) / ((x2 - x0) * (x2 - x1));
    return p.shutoffHead * l0 + p.ratedHead * l1 + p.maxHead * l2;
}

double pumpNpshRequired(const PumpCurve& p, double q) {
    if (!(p.npshRequired > 0.0) || !(p.ratedFlow > 0.0)) return 0.0;
    return std::max(0.5 * p.npshRequired, p.npshRequired * (q / p.ratedFlow) * (q / p.ratedFlow));
}

double waterVapourPressure(double t) {
    const double mmHg = std::pow(10.0, 8.07131 - 1730.63 / (233.426 + t));
    return mmHg * 133.322 / 1e5;
}

double pipeSystemHead(const FlowInput& input, double flow, double staticHead) {
    FlowInput in = input;
    in.volumeFlow = flow;
    in.massFlow = 0.0;
    const FlowResult r = pipeFlow(in);
    return staticHead + (r.state.density > 0.0 ? r.pressureDrop / (r.state.density * 9.81) : 0.0);
}

double routeSystemHead(const PipeRoute& route, const FlowInput& input, double flow, double staticHead) {
    if (isTrayRoute(route) || isDuctRoute(route)) return 0.0;
    FlowInput in = input;
    in.volumeFlow = flow;
    in.massFlow = 0.0;
    const auto runs = routeFlow(route, in);
    if (runs.empty()) return staticHead;
    const FlowResult& r = runs.front().result;
    return staticHead + (r.state.density > 0.0 ? r.pressureDrop / (r.state.density * 9.81) : 0.0);
}

PumpPoint pumpPoint(const PumpCurve& pump, const std::function<double(double)>& systemHead, const FluidState& fluid, const PumpSuction& suction) {
    PumpPoint out;
    const double top = pump.maxFlow > 0.0 ? pump.maxFlow : pump.ratedFlow * 1.5;
    for (int i = 0; i <= 40; ++i) {
        const double q = top * i / 40.0;
        out.curves.push_back({q, pumpHead(pump, q), systemHead(q)});
    }
    // Bisection on pump - system from no flow to the largest.
    const auto gap = [&](double q) { return pumpHead(pump, q) - systemHead(q); };
    double a = 0.0, b = top;
    if (gap(a) <= 0.0) {
        out.notes.push_back("the pump's shut-off head does not reach the system's static head: no flow");
        return out;
    }
    if (gap(b) > 0.0) {
        out.notes.push_back("the pump runs out past its largest flow: the system asks less than its curve gives");
        out.flow = b;
        out.head = pumpHead(pump, b);
    } else {
        for (int i = 0; i < 80; ++i) {
            const double m = 0.5 * (a + b);
            (gap(m) > 0.0 ? a : b) = m;
        }
        out.flow = 0.5 * (a + b);
        out.head = pumpHead(pump, out.flow);
    }
    out.found = true;
    if (pump.ratedFlow > 0.0 && (out.flow < 0.7 * pump.ratedFlow || out.flow > 1.2 * pump.ratedFlow)) {
        out.notes.push_back("the pump runs far from its rated flow (70 - 120 % is good): choose another pump or impeller");
    }
    // NPSH available: the suction pressure and height, less the suction line's loss (with the
    // flow squared) and the vapour pressure, as head.
    if (fluid.fluid == "water" && fluid.density > 0.0) {
        const double rho = fluid.density, g = 9.81;
        const double loss = pump.ratedFlow > 0.0 ? suction.loss * (out.flow / pump.ratedFlow) * (out.flow / pump.ratedFlow) : suction.loss;
        out.npshAvailable = (suction.pressure - waterVapourPressure(fluid.temperature)) * 1e5 / (rho * g) + suction.staticHead - loss;
        out.npshRequired = pumpNpshRequired(pump, out.flow);
        if (out.npshRequired > 0.0 && out.npshAvailable < out.npshRequired + 0.5) {
            out.notes.push_back("NPSH available is less than needed plus 0.5 m: the pump cavitates - raise the tank, lower the pump, shorten or widen the suction line");
        }
    }
    return out;
}

}  // namespace ctrl3d::core::piping
