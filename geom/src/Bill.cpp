#include "ctrl3d/geom/Bill.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <string>

#include "ctrl3d/geom/Model.h"
#include "ctrl3d/geom/NcExport.h"

namespace ctrl3d::geom {

namespace {

bool begins(const std::string& text, const char* with) { return text.rfind(with, 0) == 0; }

// The numbers of a name: "Bar 16 U-shaped 1980 x 675" gives 16, 1980, 675.
std::vector<double> numbersOf(const std::string& name) {
    std::vector<double> out;
    for (std::size_t i = 0; i < name.size();) {
        const auto digit = [&](std::size_t k) { return k < name.size() && name[k] >= '0' && name[k] <= '9'; };
        if (!digit(i)) {
            ++i;
            continue;
        }
        double value = 0.0, place = 0.0;
        for (; digit(i) || (place == 0.0 && name[i] == '.' && digit(i + 1)); ++i) {
            if (name[i] == '.') place = 1.0;
            else if (place > 0.0) place /= 10.0, value += (name[i] - '0') * place;
            else value = value * 10.0 + (name[i] - '0');
        }
        out.push_back(value);
    }
    return out;
}

// The plate a piece is cut out of: 9.4 mm (a haunch as thick as the rafter's web) comes out of 10.
double soldPlate(double thickness) {
    for (const double t : {1.0, 1.5, 2.0, 2.5, 3.0, 4.0, 5.0, 6.0, 8.0, 10.0, 12.0, 14.0, 15.0, 16.0, 18.0, 20.0, 22.0, 25.0, 28.0, 30.0, 35.0, 40.0, 45.0, 50.0, 60.0, 70.0, 80.0, 90.0, 100.0})
        if (thickness <= t + 0.05) return t;
    return std::ceil(thickness);
}

// What a bought thing is priced as; empty: a bar or a plate of steel.
std::string boughtAs(const core::JointPart& part) {
    const std::string name = core::bareName(part.name);
    if (part.part.appearance().material == "concrete") return begins(name, "Grout") ? "grout" : "concrete";
    for (const core::Feature& each : part.part.features()) {
        const std::string& n = each.name;
        if (n == "Anchor rod") return "anchors";
        if (n == "Head" || n == "Nut" || n == "Washer" || n == "Threaded rod" || n == "Taper washer") return "fasteners";
        if (n == "Grating" || n == "Bearing bars") return "gratings";
        if (n == "Kerb") return "roof_windows";
        if (begins(name, "Roof light")) return "roof_lights";
        if (n == "Sandwich panel") return "panels";
        if (n == "Trapezoidal sheet") return name.find("sheet") != std::string::npos ? "sheets" : "flashings";
        if (n == "Gutter") return begins(name, "Gutter with") || (name.size() > 7 && name[7] >= '0' && name[7] <= '9') ? "gutters" : "gutter_parts";
        if (n == "Downpipe") return begins(name, "Downpipe") ? "downpipes" : "gutter_parts";
        if (n == "Gate leaf" || n == "Glazing") return begins(name, "Gate") ? "gates" : begins(name, "Door") ? "doors" : "windows";
    }
    return {};
}

}  // namespace

core::TakeOff takeOff(Kernel& kernel, const core::JointModel& model, const std::function<bool(int, int)>& go) {
    core::TakeOff out;
    out.name = model.name;
    // One line of each kind and name.
    const auto add = [](std::vector<core::BillLine>& to, const std::string& kind, const std::string& name, double quantity, double net = 0.0) {
        auto at = std::find_if(to.begin(), to.end(), [&](const core::BillLine& l) { return l.kind == kind && l.name == name; });
        if (at == to.end()) at = to.insert(std::find_if(to.begin(), to.end(), [&](const core::BillLine& l) { return l.kind == kind && l.name > name; }), {kind, name, 0.0, 0.0});
        at->quantity += quantity, at->net += net > 0.0 ? net : quantity;
    };
    // --- Bars and plates, as they are cut -----------------------------------------------------------
    const NcJob job = ncJob(kernel, model, go);
    std::map<std::string, core::TakeOff::Profile> profiles;
    for (const core::NcPiece& p : job.pieces) {
        const double each = core::ncWeight(p), all = each * p.quantity;
        const std::string name = p.profile + " " + p.grade;
        const bool plate = p.code == "B", cold = p.code == "C" || p.code == "SO", hollow = p.code == "M" || p.code == "RO";
        out.steel += all;
        out.pieces.push_back({p.name + " - " + name + (plate ? "" : " x " + std::to_string(std::lround(p.length))), plate ? "plates" : cold ? "cold" : hollow ? "hollow" : "profiles", p.quantity, each});
        if (plate) {
            const double bought = soldPlate(p.web);
            char size[32];
            std::snprintf(size, sizeof size, "PL%g ", bought);
            add(out.plates, "plates", size + p.grade, all * bought / std::max(p.web, 0.1), all);
            if (p.mass > 0.0) out.surface += all / p.mass * 2.0;
            continue;
        }
        core::TakeOff::Profile& of = profiles[name];
        of.name = name, of.mass = p.mass, of.hollow = hollow, of.cold = cold, of.net += all;
        of.needs.push_back({p.name, p.length, p.quantity});
        if (cold) out.cold += all;
        else out.surface += p.surface * p.length / 1000.0 * p.quantity;
    }
    for (const TubeTemplate& t : job.tubes) {
        const std::string name = t.profile + " " + t.grade;
        core::TakeOff::Profile& of = profiles[name];
        of.name = name, of.mass = std::max(of.mass, t.length > 0.0 ? t.mass / t.length * 1000.0 : 0.0), of.hollow = true, of.net += t.mass * t.quantity;
        of.needs.push_back({t.name, t.length, t.quantity});
        out.steel += t.mass * t.quantity, out.surface += 3.14159265358979323846 * t.diameter * t.length / 1e6 * t.quantity;
        out.pieces.push_back({t.name + " - " + name + " x " + std::to_string(std::lround(t.length)), "hollow", t.quantity, t.mass});
    }
    for (auto& [name, of] : profiles) out.profiles.push_back(std::move(of));
    out.left = job.left;
    // --- What is bought, and concrete ---------------------------------------------------------------
    for (const core::JointPart& part : model.parts) {
        const int count = static_cast<int>(part.places.size());
        const std::string kind = count > 0 ? boughtAs(part) : std::string();
        if (kind.empty()) continue;
        const BuildResult built = buildModel(kernel, part.part);
        if (built.shape.isNull()) continue;
        double each = 1.0;
        std::string which;
        const double volume = kernel.properties(built.shape).volume;
        std::array<double, 3> size{0.0, 0.0, 0.0};
        if (const auto box = kernel.boundingBox(built.shape)) size = {(*box)[3] - (*box)[0], (*box)[4] - (*box)[1], (*box)[5] - (*box)[2]};
        std::sort(size.begin(), size.end());
        const std::vector<double> said = numbersOf(part.name);
        if (kind == "concrete" || kind == "grout") each = volume / 1e9;
        else if (kind == "fasteners" || kind == "anchors") each = volume * 7.85e-6;
        else if (kind == "sheets" || kind == "panels" || kind == "roof_lights" || kind == "gratings") each = size[1] * size[2] / 1e6;      // as they cover: openings are cut out of whole ones
        else if (kind == "flashings" || kind == "gutters") each = size[2] / 1000.0;
        else if (kind == "downpipes") each = (said.size() > 1 ? said.back() : size[2]) / 1000.0;
        else if (kind == "gates" || kind == "doors" || kind == "windows" || kind == "roof_windows") each = said.size() > 1 ? said[0] * said[1] / 1e6 : size[1] * size[2] / 1e6;
        if (kind == "fasteners" || kind == "anchors") which = core::bareName(part.name);
        if (kind == "panels") {   // "Roof panel PIR 100 x 9240": which panel it is, not how long
            for (const char* core : {" PIR ", " MW "})
                if (const std::size_t at = part.name.find(core); at != std::string::npos && !said.empty()) which = core + 1 + std::to_string(std::lround(said[0]));
            if (which.empty()) which = "";
        }
        out.pieces.push_back({part.name, kind, count, each});
        add(out.others, kind, which, each * count);
    }
    // --- The bars in the concrete, on sheets of their own: "... - 14 blocks" ----------------------------
    for (const core::JointModel& plan : model.also) {
        int times = 1;
        if (begins(plan.name, "Reinforcement")) {
            const std::size_t dash = plan.name.rfind(" - ");
            times = dash == std::string::npos ? 1 : std::max(1, std::atoi(plan.name.c_str() + dash + 3));
        } else if (!begins(plan.name, "Floor")) {
            continue;
        }
        for (const core::JointPart& part : plan.parts) {
            const std::vector<double> said = numbersOf(part.name), cut = numbersOf(part.remark);
            if (!begins(part.name, "Bar ") || said.empty() || cut.empty()) continue;
            const double each = 3.14159265358979323846 * said[0] * said[0] / 4.0 * cut.back() * 7.85e-6;
            const int count = static_cast<int>(part.places.size()) * times;
            out.pieces.push_back({part.name, "rebar", count, each});
            add(out.others, "rebar", "\xC3\x98" + std::to_string(static_cast<int>(said[0])), each * count);
        }
    }
    return out;
}

}  // namespace ctrl3d::geom
