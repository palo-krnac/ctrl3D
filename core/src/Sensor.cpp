// Sensors: what each senses and how far; where they switch on an axis; their signals.

#include "ctrl3d/core/Sensor.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <sstream>

namespace ctrl3d::core::sensor {

namespace {

std::string num(double v, int digits = 4) {
    char buffer[40];
    std::snprintf(buffer, sizeof buffer, "%.*g", digits, v);
    return buffer;
}

struct TypeInfo {
    SensorType type;
    const char* name;
    std::vector<std::string> kinds;
    std::vector<ParamSpec> params;
};

const std::vector<TypeInfo>& types() {
    // Delays and frequencies are a type's usual ones; a part from the Toolbox gives its own.
    static const std::vector<TypeInfo> all = {
        {SensorType::Limit, "limit", {"plunger", "roller plunger", "roller lever"},
         {{"pre", "Pretravel", "mm", 1.5}, {"over", "Overtravel", "mm", 4.0}, {"diff", "Differential travel", "mm", 0.3},
          {"ton", "Switch-on delay", "ms", 2.0}, {"toff", "Switch-off delay", "ms", 2.0}}},
        {SensorType::Inductive, "inductive", {"flush", "non-flush"},
         {{"Sn", "Rated operating distance", "mm", 4.0}, {"H", "Hysteresis", "", 0.1}, {"d", "Sensing face", "mm", 12.0},
          {"f", "Switching frequency", "Hz", 800.0}, {"ton", "Switch-on delay", "ms", 0.6}, {"toff", "Switch-off delay", "ms", 0.6}}},
        {SensorType::Capacitive, "capacitive", {"flush", "non-flush"},
         {{"Sn", "Rated operating distance", "mm", 8.0}, {"H", "Hysteresis", "", 0.15}, {"d", "Sensing face", "mm", 18.0},
          {"f", "Switching frequency", "Hz", 50.0}, {"ton", "Switch-on delay", "ms", 10.0}, {"toff", "Switch-off delay", "ms", 10.0}}},
        {SensorType::Optical, "optical", {"diffuse", "background suppression", "retro-reflective", "through-beam"},
         {{"Sn", "Sensing range", "mm", 400.0}, {"H", "Hysteresis", "", 0.1}, {"d", "Light spot", "mm", 6.0},
          {"f", "Switching frequency", "Hz", 1000.0}, {"ton", "Switch-on delay", "ms", 0.5}, {"toff", "Switch-off delay", "ms", 0.5}}},
        {SensorType::Magnetic, "magnetic", {"reed", "electronic"},
         {{"Sn", "Sensing distance to the magnet", "mm", 3.0}, {"H", "Hysteresis", "mm", 1.5}, {"d", "Operating range", "mm", 10.0},
          {"f", "Switching frequency", "Hz", 500.0}, {"ton", "Switch-on delay", "ms", 1.0}, {"toff", "Switch-off delay", "ms", 0.5}}},
        {SensorType::Encoder, "encoder", {"incremental", "absolute singleturn", "absolute multiturn"},
         {{"ppr", "Pulses per revolution", "", 1024.0}, {"bits", "Bits per revolution", "", 13.0}, {"turns", "Revolutions (multiturn bits)", "", 12.0},
          {"fmax", "Output frequency", "kHz", 300.0}, {"nmax", "Maximum speed", "min-1", 6000.0}}},
        {SensorType::Distance, "distance", {"laser", "ultrasonic"},
         {{"min", "Range from", "mm", 30.0}, {"max", "Range to", "mm", 300.0}, {"res", "Resolution", "mm", 0.1}, {"t", "Response time", "ms", 2.0}}},
        {SensorType::LoadCell, "load cell", {"measuring roll", "S-type", "bending beam"},
         {{"Fn", "Rated force", "N", 500.0}, {"acc", "Accuracy", "%", 0.1}, {"t", "Response time", "ms", 5.0}}},
    };
    return all;
}

const TypeInfo& infoOf(SensorType type) {
    for (const TypeInfo& t : types()) {
        if (t.type == type) return t;
    }
    return types().front();
}

std::vector<std::string> split(const std::string& text, char by) {
    std::vector<std::string> out;
    std::istringstream in(text);
    for (std::string part; std::getline(in, part, by);) out.push_back(part);
    if (!text.empty() && text.back() == by) out.push_back(std::string());
    return out;
}

// Along the axis: half the length over which the cam and the sensor's face overlap, and the
// travel the sensor's hysteresis adds before it lets go.
double halfZone(const AxisSetup& setup, const AxisSensor& s) {
    if (s.sensor.type == SensorType::Limit) return std::max(0.0, setup.cam / 2.0 - s.sensor.param("pre"));
    return (setup.cam + s.sensor.param("d")) / 2.0;
}
double travelHysteresis(const AxisSensor& s) {
    switch (s.sensor.type) {
        case SensorType::Limit: return s.sensor.param("diff");
        case SensorType::Magnetic: return s.sensor.param("H");
        default: return s.sensor.param("H") * s.sensor.param("d");
    }
}
bool reaches(const AxisSetup& setup, const AxisSensor& s, bool wasOn) {
    if (s.sensor.type == SensorType::Limit) return s.gap >= s.sensor.param("pre");  // gap: how deep the cam presses it
    return sensing(s.sensor, s.gap, wasOn, setup.camMaterial);
}
std::string bare(const std::string& tag) {
    std::string out;
    for (const char c : tag) {
        if (std::isalnum(static_cast<unsigned char>(c))) out += c;
    }
    return out.empty() ? "B" : out;
}

}  // namespace

const std::vector<ParamSpec>& paramsOf(SensorType type) { return infoOf(type).params; }
const std::vector<std::string>& kindsOf(SensorType type) { return infoOf(type).kinds; }
std::string typeName(SensorType type) { return infoOf(type).name; }
std::optional<SensorType> typeFromName(const std::string& name) {
    for (const TypeInfo& t : types()) {
        if (name == t.name) return t.type;
    }
    return std::nullopt;
}
std::vector<SensorType> allTypes() {
    std::vector<SensorType> out;
    for (const TypeInfo& t : types()) out.push_back(t.type);
    return out;
}

double Sensor::param(const std::string& id) const {
    const auto found = params.find(id);
    if (found != params.end()) return found->second;
    for (const ParamSpec& p : paramsOf(type)) {
        if (id == p.id) return p.value;
    }
    return 0.0;
}
bool Sensor::switching() const { return type != SensorType::Encoder && type != SensorType::Distance && type != SensorType::LoadCell; }

std::string sensorText(const Sensor& sensor) {
    std::string out = typeName(sensor.type) + "|" + sensor.kind + "|" + sensor.output;
    for (const auto& [id, value] : sensor.params) out += "|" + id + "=" + num(value, 6);
    return out;
}
std::optional<Sensor> sensorFromText(const std::string& text) {
    const auto f = split(text, '|');
    if (f.empty()) return std::nullopt;
    const auto type = typeFromName(f[0]);
    if (!type) return std::nullopt;
    Sensor s;
    s.type = *type;
    if (f.size() > 1) s.kind = f[1];
    if (f.size() > 2) s.output = f[2];
    if (s.kind.empty()) s.kind = kindsOf(s.type).front();
    for (std::size_t k = 3; k < f.size(); ++k) {
        const auto eq = f[k].find('=');
        if (eq != std::string::npos) s.params[f[k].substr(0, eq)] = std::atof(f[k].c_str() + eq + 1);
    }
    return s;
}

double materialFactor(SensorType type, const std::string& m) {
    if (type == SensorType::Inductive) {
        // Reduction factors of non-ferrous and stainless targets (EN 60947-5-2, typical values).
        if (m == "steel") return 1.0;
        if (m == "stainless") return 0.7;
        if (m == "titanium") return 0.6;
        if (m == "brass") return 0.5;
        if (m == "bronze") return 0.45;
        if (m == "aluminium") return 0.4;
        if (m == "copper") return 0.35;
        if (m == "abs" || m == "pla" || m == "petg" || m == "nylon" || m == "pom" || m == "rubber" || m == "pe" || m == "pvc" || m == "wood" ||
            m == "elastomer")
            return 0.0;  // not a metal: not sensed
        return 1.0;
    }
    if (type == SensorType::Capacitive) {
        // By permittivity: metals and water fully, plastics and wood partly.
        if (m == "wood") return 0.5;
        if (m == "nylon" || m == "rubber") return 0.45;
        if (m == "pom" || m == "pvc") return 0.4;
        if (m == "abs" || m == "pla" || m == "petg") return 0.35;
        if (m == "pe" || m == "elastomer") return 0.3;
        return 1.0;
    }
    return 1.0;
}

Distances distancesOf(const Sensor& s, const std::string& material) {
    Distances d;
    if (s.type == SensorType::Limit) {
        d.rated = d.real = d.assured = s.param("pre");
        d.release = s.param("pre") - s.param("diff");
        return d;
    }
    if (s.type == SensorType::Distance) {
        d.rated = d.real = d.assured = d.release = s.param("max");
        return d;
    }
    const double sn = s.param("Sn"), factor = materialFactor(s.type, material);
    d.rated = sn;
    d.real = sn * factor;
    d.assured = 0.81 * d.real;
    d.release = s.type == SensorType::Magnetic ? d.real + s.param("H") : d.real * (1.0 + s.param("H"));
    return d;
}

bool sensing(const Sensor& s, double distance, bool wasOn, const std::string& material) {
    const Distances d = distancesOf(s, material);
    if (s.type == SensorType::Limit) return wasOn ? distance >= d.release : distance >= d.real;  // distance: how deep it is pressed
    if (d.real <= 0.0) return false;
    return distance <= (wasOn ? d.release : d.real);
}

AxisCheck checkAxis(const AxisSetup& setup) {
    AxisCheck out;
    const double v = setup.speed * 1000.0;  // mm/s
    out.stoppingDistance = setup.decel > 0.0 ? setup.speed * setup.speed / (2.0 * setup.decel) * 1000.0 : 0.0;
    for (const AxisSensor& s : setup.sensors) {
        SensorOnAxis r;
        r.tag = s.sensor.tag;
        r.role = s.role;
        const std::string who = s.sensor.tag + (s.role.empty() ? "" : " (" + s.role + ")");
        if (s.sensor.type == SensorType::Encoder) {
            const double ppr = s.sensor.param("ppr");
            if (setup.lead > 0.0 && ppr > 0.0) {
                r.resolution = setup.lead / (4.0 * ppr);
                r.frequency = v / setup.lead * ppr / 1000.0;
                const double rpm = v / setup.lead * 60.0;
                if (r.frequency > s.sensor.param("fmax")) {
                    out.warnings.push_back(who + ": " + num(r.frequency, 3) + " kHz at speed, over its " + num(s.sensor.param("fmax")) + " kHz");
                }
                if (rpm > s.sensor.param("nmax")) out.warnings.push_back(who + ": " + num(rpm, 4) + " min-1, over its " + num(s.sensor.param("nmax")) + " min-1");
            }
            out.sensors.push_back(r);
            continue;
        }
        if (!s.sensor.switching()) {
            out.sensors.push_back(r);
            continue;
        }
        const double half = halfZone(setup, s), hyst = travelHysteresis(s);
        const double ton = s.sensor.param("ton") / 1000.0, toff = s.sensor.param("toff") / 1000.0;
        r.onPlus = s.at - half + v * ton;
        r.onMinus = s.at + half - v * ton;
        r.offPlus = s.at + half + hyst + v * toff;
        r.offMinus = s.at - half - hyst - v * toff;
        r.pulse = v > 0.0 ? 2.0 * half / v * 1000.0 : 0.0;
        if (s.sensor.type == SensorType::Limit) {
            r.reaches = s.gap >= s.sensor.param("pre");
            if (!r.reaches) out.warnings.push_back(who + ": the cam presses it " + num(s.gap, 3) + " mm, under its pretravel " + num(s.sensor.param("pre")) + " mm");
            else if (s.gap > s.sensor.param("pre") + s.sensor.param("over")) {
                out.warnings.push_back(who + ": pressed " + num(s.gap, 3) + " mm, past its pretravel and overtravel");
            }
        } else {
            const Distances d = distancesOf(s.sensor, setup.camMaterial);
            r.reaches = s.gap <= d.assured;
            if (d.real <= 0.0) out.warnings.push_back(who + ": does not sense " + setup.camMaterial);
            else if (s.gap > d.real) out.warnings.push_back(who + ": its gap " + num(s.gap, 3) + " mm over its real distance " + num(d.real, 3) + " mm: it never switches");
            else if (s.gap > d.assured) out.warnings.push_back(who + ": its gap " + num(s.gap, 3) + " mm over its assured distance " + num(d.assured, 3) + " mm: not every sensor switches");
        }
        if (r.pulse > 0.0 && r.pulse < 10.0) {
            out.warnings.push_back(who + ": on for " + num(r.pulse, 2) + " ms passing at speed, under a 10 ms PLC cycle: a fast input or a longer cam");
        }
        const double fmin = s.sensor.param("f") > 0.0 ? 1000.0 / (2.0 * s.sensor.param("f")) : 0.0;
        if (r.pulse > 0.0 && fmin > 0.0 && r.pulse < fmin) out.warnings.push_back(who + ": a pulse shorter than its switching frequency allows");
        const bool inside = s.at + half >= setup.softMin && s.at - half <= setup.softMax;
        if (s.role == "limit-") {
            r.stop = r.onMinus - out.stoppingDistance;
            r.margin = r.stop - setup.hardMin;
            if (inside) out.warnings.push_back(who + ": on inside the travel (from " + num(setup.softMin) + " mm)");
            if (r.margin < 0.0) out.warnings.push_back(who + ": the axis stops " + num(-r.margin, 3) + " mm past its end: move it in or brake harder");
        } else if (s.role == "limit+") {
            r.stop = r.onPlus + out.stoppingDistance;
            r.margin = setup.hardMax - r.stop;
            if (inside) out.warnings.push_back(who + ": on inside the travel (to " + num(setup.softMax) + " mm)");
            if (r.margin < 0.0) out.warnings.push_back(who + ": the axis stops " + num(-r.margin, 3) + " mm past its end: move it in or brake harder");
        } else if (s.role == "home") {
            if (r.onMinus < setup.hardMin || r.onMinus > setup.hardMax) out.warnings.push_back(who + ": the axis cannot reach it");
        }
        out.sensors.push_back(r);
    }
    // The limits in order: the minus one before the home, the home before the plus one.
    const auto find = [&](const std::string& role) -> const SensorOnAxis* {
        for (const SensorOnAxis& r : out.sensors) {
            if (r.role == role) return &r;
        }
        return nullptr;
    };
    const SensorOnAxis *lo = find("limit-"), *hi = find("limit+"), *home = find("home");
    if (lo && hi && lo->onMinus >= hi->onPlus) out.warnings.push_back("the limit switches are the wrong way round");
    if (setup.softMin >= setup.softMax) out.warnings.push_back("the software limits are the wrong way round");
    if (home && lo && home->onMinus <= lo->onMinus) out.warnings.push_back("the home sensor is past the minus limit switch");
    return out;
}

std::map<std::string, bool> statesAt(const AxisSetup& setup, double p, const std::map<std::string, bool>& previous) {
    std::map<std::string, bool> out;
    for (const AxisSensor& s : setup.sensors) {
        if (!s.sensor.switching()) continue;
        const auto was = previous.find(s.sensor.tag);
        const bool wasOn = was != previous.end() && was->second;
        const double reach = halfZone(setup, s) + (wasOn ? travelHysteresis(s) : 0.0);
        out[s.sensor.tag] = std::fabs(p - s.at) <= reach && reaches(setup, s, wasOn);
    }
    return out;
}

std::vector<Edge> sweep(const AxisSetup& setup, double from, double to) {
    std::vector<Edge> edges;
    const double v = setup.speed * 1000.0;
    if (v <= 0.0 || from == to) return edges;
    const bool plus = to > from;
    const auto start = statesAt(setup, from);
    for (const AxisSensor& s : setup.sensors) {
        if (!s.sensor.switching() || !reaches(setup, s, false)) continue;
        const double half = halfZone(setup, s), hyst = travelHysteresis(s);
        const double onAt = plus ? s.at - half : s.at + half;
        const double offAt = plus ? s.at + half + hyst : s.at - half - hyst;
        const auto within = [&](double x) { return plus ? x > from && x <= to : x < from && x >= to; };
        const auto add = [&](bool on, double x) {
            const double delay = (on ? s.sensor.param("ton") : s.sensor.param("toff")) / 1000.0;
            Edge e;
            e.tag = s.sensor.tag;
            e.on = on;
            e.time = std::fabs(x - from) / v + delay;
            const double moved = std::min(std::fabs(to - from), std::fabs(x - from) + v * delay);
            e.position = from + (plus ? moved : -moved);
            edges.push_back(e);
        };
        const bool on0 = start.count(s.sensor.tag) && start.at(s.sensor.tag);
        if (!on0 && within(onAt)) add(true, onAt);
        if ((on0 || within(onAt)) && within(offAt)) add(false, offAt);
    }
    std::sort(edges.begin(), edges.end(), [](const Edge& a, const Edge& b) { return a.time < b.time; });
    return edges;
}

std::string axisSetupText(const AxisSetup& s) {
    std::ostringstream out;
    out << "axis|" << s.axis << "\ncam|" << num(s.cam, 6) << "|" << s.camMaterial << "\nsoft|" << num(s.softMin, 7) << "|" << num(s.softMax, 7) << "\nhard|"
        << num(s.hardMin, 7) << "|" << num(s.hardMax, 7) << "\nmove|" << num(s.speed, 6) << "|" << num(s.decel, 6) << "|" << num(s.lead, 6) << "\n";
    for (const AxisSensor& a : s.sensors) {
        out << "sensor|" << a.role << "|" << num(a.at, 7) << "|" << num(a.gap, 6) << "|" << a.sensor.tag << "|" << a.sensor.component << "|"
            << sensorText(a.sensor) << "\n";
    }
    return out.str();
}

std::optional<AxisSetup> axisSetupFromText(const std::string& text) {
    AxisSetup s;
    s.sensors.clear();
    bool named = false;
    std::istringstream in(text);
    for (std::string line; std::getline(in, line);) {
        const auto f = split(line, '|');
        if (f.empty()) continue;
        const auto d = [&](std::size_t i) { return i < f.size() ? std::atof(f[i].c_str()) : 0.0; };
        if (f[0] == "axis" && f.size() >= 2) s.axis = f[1], named = true;
        else if (f[0] == "cam" && f.size() >= 3) s.cam = d(1), s.camMaterial = f[2];
        else if (f[0] == "soft") s.softMin = d(1), s.softMax = d(2);
        else if (f[0] == "hard") s.hardMin = d(1), s.hardMax = d(2);
        else if (f[0] == "move") s.speed = d(1), s.decel = d(2), s.lead = d(3);
        else if (f[0] == "sensor" && f.size() >= 7) {
            std::string rest;
            for (std::size_t k = 6; k < f.size(); ++k) rest += (k > 6 ? "|" : "") + f[k];
            auto sensor = sensorFromText(rest);
            if (!sensor) continue;
            sensor->tag = f[4];
            sensor->component = f[5];
            s.sensors.push_back({*sensor, f[1], d(2), d(3)});
        }
    }
    if (!named) return std::nullopt;
    return s;
}

double windingDiameter(double centreDistance, double measured) { return std::max(0.0, 2.0 * (centreDistance - measured)); }
double webTension(double rollForce, double wrapDeg) {
    const double s = std::sin(wrapDeg * 3.14159265358979323846 / 360.0);
    return s > 1e-9 ? rollForce / (2.0 * s) : 0.0;
}

std::vector<Signal> signalsOf(const Sensor& s, const std::string& role) {
    const std::string base = bare(s.tag);
    std::string r;
    for (const char c : role) r += c == '-' ? std::string("_minus") : c == '+' ? std::string("_plus") : std::string(1, c);
    const std::string what = s.name.empty() ? typeName(s.type) + " " + s.kind : s.name;
    switch (s.type) {
        case SensorType::Encoder:
            if (s.kind == "incremental") {
                return {{base + "_count", "DINT", "input", what + ": counts (x4)"}, {base + "_zero", "BOOL", "input", what + ": zero pulse"}};
            }
            return {{base + "_position", "DINT", "input", what + ": position (SSI)"}};
        case SensorType::Distance: return {{base + "_distance", "REAL", "input", what + ": mm"}};
        case SensorType::LoadCell: return {{base + "_force", "REAL", "input", what + ": N"}};
        default: break;
    }
    const bool nc = s.output.find("NC") != std::string::npos && s.output.find("NO") == std::string::npos;
    return {{base + (r.empty() ? "" : "_" + (r[0] == '_' ? r.substr(1) : r)), "BOOL", "input",
             what + (s.output.empty() || what.find(s.output) != std::string::npos ? "" : ", " + s.output) + (nc ? " (0: active)" : "")}};
}

double lookRange(const Sensor& s) {
    switch (s.type) {
        case SensorType::Limit: return s.param("reach") + 1.0;
        case SensorType::Distance: return s.param("max") * 1.2;
        case SensorType::Encoder:
        case SensorType::LoadCell: return 0.0;
        case SensorType::Magnetic: return s.param("Sn") + s.param("H") + 1.0;
        default: return s.param("Sn") * (1.0 + s.param("H")) * 1.05 + 0.5;
    }
}
double lookRadius(const Sensor& s) {
    switch (s.type) {
        case SensorType::Limit: return 3.0;
        case SensorType::Optical: return s.param("d") / 2.0;
        case SensorType::Magnetic: return 1.5;
        default: return s.param("d") > 0.0 ? s.param("d") / 2.0 : 2.0;
    }
}
Reading readAt(const PlacedSensor& placed, double distance, ComponentId target, const std::string& material, bool wasOn) {
    Reading r;
    r.tag = placed.sensor.tag;
    r.component = placed.component;
    r.distance = distance;
    r.target = distance >= 0.0 ? target : 0;
    r.material = material;
    const Sensor& s = placed.sensor;
    if (distance < 0.0) return r;
    if (s.type == SensorType::Limit) {
        const double depth = s.param("reach") - distance;
        r.on = sensing(s, depth, wasOn);
        r.value = depth;
    } else if (s.type == SensorType::Distance) {
        r.on = distance >= s.param("min") && distance <= s.param("max");
        r.value = distance;
    } else if (s.switching()) {
        r.on = sensing(s, distance, wasOn, material.empty() ? "steel" : material);
        r.value = distance;
    }
    return r;
}

}  // namespace ctrl3d::core::sensor
