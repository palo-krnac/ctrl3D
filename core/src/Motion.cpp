// Motion: a drive train's elements, their parameters, its steady state.

#include "ctrl3d/core/Motion.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <functional>
#include <set>
#include <sstream>

namespace ctrl3d::core::motion {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kG = 9.81;

std::string num(double v, int digits = 4) {
    char buffer[40];
    std::snprintf(buffer, sizeof buffer, "%.*g", digits, v);
    return buffer;
}

struct TypeInfo {
    ElementType type;
    const char* name;
    const char* letter;
    std::vector<std::string> kinds;
    std::vector<ParamSpec> params;
};

const std::vector<TypeInfo>& types() {
    static const std::vector<TypeInfo> all = {
        {ElementType::Motor, "motor", "M", {"asynchronous", "servo", "stepper", "dc"},
         {{"n", "Speed", "min-1", 1450}, {"P", "Rated power", "kW", 4}, {"nN", "Rated speed", "min-1", 1450},
          {"Mmax", "Maximum torque", "Nm", 0}, {"nmax", "Maximum speed", "min-1", 3000}, {"J", "Rotor inertia", "kgm2", 0.011}}},
        {ElementType::Coupling, "coupling", "C", {"rigid", "elastic", "jaw", "disc", "slip"},
         {{"eta", "Efficiency", "", 1.0}, {"TKN", "Rated torque", "Nm", 0}, {"nmax", "Maximum speed", "min-1", 0}, {"J", "Inertia", "kgm2", 0}}},
        {ElementType::Gearbox, "gearbox", "G", {"planetary", "spur", "helical", "worm", "bevel", "belt", "chain"},
         {{"i", "Ratio", "", 10}, {"eta", "Efficiency", "", 0.97}, {"T2N", "Rated output torque", "Nm", 0}, {"T2B", "Maximum output torque", "Nm", 0},
          {"n1max", "Maximum input speed", "min-1", 0}, {"J1", "Inertia at the input", "kgm2", 0}}},
        {ElementType::Screw, "screw", "W", {"ball", "trapezoidal"},
         {{"lead", "Lead", "mm", 5}, {"eta", "Efficiency", "", 0.9}, {"Fmax", "Rated axial force", "N", 0}, {"J", "Inertia of the screw", "kgm2", 0}}},
        {ElementType::Rack, "rack", "W", {"rack and pinion"}, {{"d", "Pinion pitch diameter", "mm", 50}, {"eta", "Efficiency", "", 0.97}, {"Fmax", "Rated force", "N", 0}, {"J", "Inertia of the pinion", "kgm2", 0}}},
        {ElementType::Belt, "belt", "W", {"toothed belt"}, {{"d", "Pulley diameter", "mm", 50}, {"eta", "Efficiency", "", 0.95}, {"Fmax", "Rated force", "N", 0}, {"J", "Inertia of the pulleys", "kgm2", 0}}},
        {ElementType::Winder, "winder", "W", {"winding", "unwinding"},
         {{"D", "Roll diameter", "mm", 400}, {"T", "Web tension", "N", 200}, {"D0", "Core diameter", "mm", 76}, {"Dmax", "Largest diameter", "mm", 800},
          {"taper", "Tension taper", "", 0}, {"b", "Web width", "mm", 1000}, {"h", "Web thickness", "mm", 0.1}, {"rho", "Roll density", "kg/m3", 900},
          {"Jc", "Inertia of the core and shaft", "kgm2", 0.05}}},
        {ElementType::Roll, "roll", "W", {"driven", "pull", "conveyor drum"}, {{"D", "Diameter", "mm", 150}, {"F", "Circumferential force", "N", 300}, {"J", "Inertia", "kgm2", 0}}},
        {ElementType::RotaryLoad, "rotary load", "R", {"load"}, {{"M", "Torque", "Nm", 10}, {"J", "Inertia", "kgm2", 0}}},
        {ElementType::LinearLoad, "linear load", "R", {"load", "carriage", "lift"},
         {{"F", "Force", "N", 0}, {"m", "Mass", "kg", 50}, {"mu", "Friction", "", 0.01}, {"angle", "Incline", "deg", 0}}},
        {ElementType::Brake, "brake", "Q", {"spring applied", "disc"}, {{"Mb", "Braking torque", "Nm", 20}}},
    };
    return all;
}

const TypeInfo& infoOf(ElementType type) {
    for (const TypeInfo& t : types()) {
        if (t.type == type) return t;
    }
    return types().front();
}

// Whether a type's output is linear (a screw, rack or belt drives a carriage).
bool linearOut(ElementType t) { return t == ElementType::Screw || t == ElementType::Rack || t == ElementType::Belt; }
bool linearIn(ElementType t) { return t == ElementType::LinearLoad; }
bool terminal(ElementType t) {
    return t == ElementType::Winder || t == ElementType::Roll || t == ElementType::RotaryLoad || t == ElementType::LinearLoad;
}

}  // namespace

const std::vector<ParamSpec>& paramsOf(ElementType type) { return infoOf(type).params; }
const std::vector<std::string>& kindsOf(ElementType type) { return infoOf(type).kinds; }
std::string typeName(ElementType type) { return infoOf(type).name; }
std::string tagLetter(ElementType type) { return infoOf(type).letter; }
std::optional<ElementType> typeFromName(const std::string& name) {
    for (const TypeInfo& t : types()) {
        if (name == t.name) return t.type;
    }
    return std::nullopt;
}

double Element::param(const std::string& id) const {
    const auto found = params.find(id);
    if (found != params.end()) return found->second;
    for (const ParamSpec& p : paramsOf(type)) {
        if (id == p.id) return p.value;
    }
    return 0.0;
}

const ElementResult* Result::of(const std::string& tag) const {
    for (const ElementResult& e : elements) {
        if (e.tag == tag) return &e;
    }
    return nullptr;
}

Result solve(const Model& model) {
    Result out;
    std::map<std::string, std::size_t> index;
    for (std::size_t i = 0; i < model.elements.size(); ++i) {
        const Element& e = model.elements[i];
        if (e.tag.empty() || !index.emplace(e.tag, i).second) out.problems.push_back("element " + std::to_string(i + 1) + ": its tag is empty or taken");
    }
    std::vector<std::vector<std::size_t>> children(model.elements.size());
    std::vector<std::size_t> roots;
    for (std::size_t i = 0; i < model.elements.size(); ++i) {
        const Element& e = model.elements[i];
        if (e.type == ElementType::Motor) {
            if (!e.from.empty()) out.problems.push_back(e.tag + ": a motor is driven by nothing");
            roots.push_back(i);
            continue;
        }
        const auto parent = index.find(e.from);
        if (parent == index.end()) {
            out.problems.push_back(e.tag + ": no element " + (e.from.empty() ? std::string("drives it") : e.from));
            continue;
        }
        const Element& p = model.elements[parent->second];
        if (terminal(p.type)) out.problems.push_back(e.tag + ": " + p.tag + " drives nothing on");
        if (linearOut(p.type) != linearIn(e.type)) {
            out.problems.push_back(e.tag + (linearOut(p.type) ? ": a linear axis drives only a linear load" : ": a linear load is driven by a screw, rack or belt"));
        }
        children[parent->second].push_back(i);
    }
    if (roots.empty() && !model.elements.empty()) out.problems.push_back("no motor drives it");
    out.elements.resize(model.elements.size());
    for (std::size_t i = 0; i < model.elements.size(); ++i) out.elements[i].tag = model.elements[i].tag;
    if (!out.problems.empty()) return out;
    std::vector<int> seen(model.elements.size(), 0);
    // Forward: each element's input is its driver's output speed.
    std::function<void(std::size_t, const AxisState&)> forward = [&](std::size_t i, const AxisState& in) {
        if (seen[i]++ > 0) {
            out.problems.push_back(model.elements[i].tag + ": driven twice (a loop)");
            return;
        }
        const Element& e = model.elements[i];
        ElementResult& r = out.elements[i];
        r.in = in;
        r.out = in;
        switch (e.type) {
            case ElementType::Motor: r.in.speed = r.out.speed = e.param("n"); break;
            case ElementType::Gearbox: r.out.speed = in.speed / std::max(1e-9, e.param("i")); break;
            case ElementType::Screw:
                r.out.linear = true;
                r.out.speed = in.speed * e.param("lead") / 60000.0;
                break;
            case ElementType::Rack:
            case ElementType::Belt:
                r.out.linear = true;
                r.out.speed = kPi * e.param("d") * in.speed / 60000.0;
                break;
            case ElementType::Winder:
            case ElementType::Roll:
                // The web's speed at its surface.
                r.out.linear = true;
                r.out.speed = kPi * e.param("D") * in.speed / 60000.0;
                break;
            default: break;
        }
        for (const std::size_t c : children[i]) forward(c, r.out);
    };
    for (const std::size_t root : roots) forward(root, AxisState{});
    if (!out.problems.empty()) return out;
    // Back: each element's load at its output is what the ones after it take at their inputs.
    std::function<void(std::size_t)> back = [&](std::size_t i) {
        const Element& e = model.elements[i];
        ElementResult& r = out.elements[i];
        double load = 0.0;
        for (const std::size_t c : children[i]) {
            back(c);
            load += out.elements[c].in.load;
        }
        const auto through = [&](double value, double eta) { return value >= 0.0 ? value / std::max(0.01, eta) : value * eta; };
        switch (e.type) {
            case ElementType::Motor:
            case ElementType::Coupling:
            case ElementType::Brake:
                r.out.load = load;
                r.in.load = through(load, e.type == ElementType::Coupling ? e.param("eta") : 1.0);
                break;
            case ElementType::Gearbox:
                r.out.load = load;
                r.in.load = through(load, e.param("eta")) / std::max(1e-9, e.param("i"));
                break;
            case ElementType::Screw:
                r.out.load = load;
                r.in.load = through(load * e.param("lead") / 1000.0 / (2.0 * kPi), e.param("eta"));
                break;
            case ElementType::Rack:
            case ElementType::Belt:
                r.out.load = load;
                r.in.load = through(load * e.param("d") / 2000.0, e.param("eta"));
                break;
            case ElementType::Winder: {
                // Winding takes the web's tension at the roll's radius; unwinding brakes it (the motor generates).
                const double t = e.param("T") * (e.kind == "unwinding" ? -1.0 : 1.0);
                r.out.load = t;
                r.in.load = t * e.param("D") / 2000.0;
                break;
            }
            case ElementType::Roll:
                r.out.load = e.param("F");
                r.in.load = e.param("F") * e.param("D") / 2000.0;
                break;
            case ElementType::RotaryLoad: r.in.load = r.out.load = e.param("M"); break;
            case ElementType::LinearLoad: {
                const double a = e.param("angle") * kPi / 180.0, m = e.param("m");
                r.in.load = r.out.load = e.param("F") + m * kG * (std::sin(a) + e.param("mu") * std::cos(a));
                break;
            }
        }
        const auto power = [](const AxisState& s) { return s.linear ? s.load * s.speed : s.load * s.speed * 2.0 * kPi / 60.0; };
        r.in.power = power(r.in);
        r.out.power = power(r.out);
        r.loss = std::fabs(r.in.power - r.out.power);
        // Checks against its ratings.
        const auto warn = [&](const std::string& text) { r.warnings.push_back(text); };
        switch (e.type) {
            case ElementType::Motor: {
                const double mn = 9550.0 * e.param("P") / std::max(1.0, e.param("nN"));
                const double mmax = e.param("Mmax") > 0.0 ? e.param("Mmax") : 2.5 * mn;
                r.use = std::fabs(r.out.load) / mn;
                if (std::fabs(r.out.load) > mmax) warn("torque " + num(r.out.load) + " Nm over its maximum " + num(mmax) + " Nm");
                else if (r.use > 1.0) warn("torque " + num(r.out.load) + " Nm over its rated " + num(mn) + " Nm (" + num(r.use * 100.0, 3) + " %)");
                if (e.param("nmax") > 0.0 && std::fabs(r.out.speed) > e.param("nmax")) warn("speed over its maximum " + num(e.param("nmax")) + " min-1");
                break;
            }
            case ElementType::Coupling:
                if (e.param("TKN") > 0.0) {
                    r.use = std::fabs(r.in.load) / e.param("TKN");
                    if (r.use > 1.0) warn("torque over its rated " + num(e.param("TKN")) + " Nm");
                }
                if (e.param("nmax") > 0.0 && std::fabs(r.in.speed) > e.param("nmax")) warn("speed over its maximum " + num(e.param("nmax")) + " min-1");
                break;
            case ElementType::Gearbox:
                if (e.param("T2N") > 0.0) {
                    r.use = std::fabs(r.out.load) / e.param("T2N");
                    if (r.use > 1.0) warn("output torque " + num(r.out.load) + " Nm over its rated T2N " + num(e.param("T2N")) + " Nm");
                }
                if (e.param("T2B") > 0.0 && std::fabs(r.out.load) > e.param("T2B")) warn("output torque over its maximum T2B " + num(e.param("T2B")) + " Nm");
                if (e.param("n1max") > 0.0 && std::fabs(r.in.speed) > e.param("n1max")) warn("input speed over its maximum n1max " + num(e.param("n1max")) + " min-1");
                break;
            case ElementType::Screw:
            case ElementType::Rack:
            case ElementType::Belt:
                if (e.param("Fmax") > 0.0) {
                    r.use = std::fabs(r.out.load) / e.param("Fmax");
                    if (r.use > 1.0) warn("force " + num(r.out.load) + " N over its rated " + num(e.param("Fmax")) + " N");
                }
                break;
            case ElementType::Winder:
                if (e.param("D") < e.param("D0") || e.param("D") > e.param("Dmax")) warn("its diameter is outside " + num(e.param("D0")) + " - " + num(e.param("Dmax")) + " mm");
                break;
            default: break;
        }
    };
    for (const std::size_t root : roots) back(root);
    for (const ElementResult& r : out.elements) {
        for (const std::string& w : r.warnings) out.warnings.push_back(r.tag + ": " + w);
    }
    return out;
}

std::string modelText(const Model& model) {
    std::ostringstream out;
    out << "motion|" << model.name << "\n";
    for (const Element& e : model.elements) {
        out << "element|" << e.tag << "|" << typeName(e.type) << "|" << e.kind << "|" << e.from << "|" << e.component << "|" << e.name;
        for (const auto& [k, v] : e.params) out << "|" << k << "=" << num(v, 10);
        out << "\n";
    }
    return out.str();
}

std::optional<Model> modelFromText(const std::string& text) {
    Model model;
    bool named = false;
    std::istringstream in(text);
    for (std::string line; std::getline(in, line);) {
        std::vector<std::string> f;
        std::istringstream parts(line);
        for (std::string part; std::getline(parts, part, '|');) f.push_back(part);
        if (f.size() >= 2 && f[0] == "motion") model.name = f[1], named = true;
        if (f.size() < 5 || f[0] != "element") continue;  // the empty fields at its end are not split off
        f.resize(std::max<std::size_t>(f.size(), 7));
        const auto type = typeFromName(f[2]);
        if (!type) continue;
        Element e;
        e.tag = f[1];
        e.type = *type;
        e.kind = f[3];
        e.from = f[4];
        e.component = f[5];
        e.name = f[6];
        for (std::size_t k = 7; k < f.size(); ++k) {
            const auto eq = f[k].find('=');
            if (eq != std::string::npos) e.params[f[k].substr(0, eq)] = std::atof(f[k].c_str() + eq + 1);
        }
        model.elements.push_back(e);
    }
    if (!named) return std::nullopt;
    return model;
}

std::string nextTag(const Model& model, ElementType type) {
    const std::string prefix = "-" + tagLetter(type);
    std::set<std::string> taken;
    for (const Element& e : model.elements) taken.insert(e.tag);
    for (int n = 1;; ++n) {
        const std::string tag = prefix + std::to_string(n);
        if (taken.count(tag) == 0) return tag;
    }
}

}  // namespace ctrl3d::core::motion
