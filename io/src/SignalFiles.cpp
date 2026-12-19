// The signal bus of an assembly.

#include "ctrl3d/io/SignalFiles.h"

#include <algorithm>
#include <cctype>
#include <filesystem>
#include <fstream>
#include <map>
#include <set>
#include <sstream>

#include "ctrl3d/core/RobotProgram.h"
#include "ctrl3d/io/PipeRouteFiles.h"
#include "ctrl3d/io/RobotFiles.h"
#include "ctrl3d/io/Xlsx.h"

namespace ctrl3d::io {

namespace sg = core::bus;

namespace {
std::string bare(std::string tag) {
    tag.erase(std::remove(tag.begin(), tag.end(), '-'), tag.end());
    for (char& c : tag) {
        if (!std::isalnum(static_cast<unsigned char>(c)) && c != '_') c = '_';
    }
    return tag;
}
}  // namespace

std::vector<sg::Signal> modelSignals(const core::Document& assembly) {
    std::vector<sg::Signal> out;
    // Sensors, with their roles on their axes.
    std::map<std::string, std::string> roles;
    for (const auto& setup : sensorSetupsOf(assembly)) {
        for (const auto& a : setup.sensors) roles[a.sensor.component] = a.role;
    }
    for (const auto& p : sensorsOf(assembly)) {
        const std::string role = roles.count(p.componentName) ? roles[p.componentName] : std::string();
        for (const auto& s : core::sensor::signalsOf(p.sensor, role)) {
            sg::Signal g;
            g.name = s.name, g.type = s.type, g.direction = s.direction, g.comment = s.comment, g.source = p.sensor.tag;
            out.push_back(g);
        }
    }
    // Drives: an axis per motor, as a CiA 402 / PROFIdrive drive is seen.
    for (const auto& m : motionModelsOf(assembly)) {
        for (const auto& e : m.elements) {
            if (e.type != core::motion::ElementType::Motor) continue;
            const std::string base = bare(e.tag);
            const std::string src = m.name + " " + e.tag;
            const struct {
                const char* suffix;
                const char* type;
                const char* dir;
                const char* comment;
            } words[] = {{"_ControlWord", "WORD", "output", "control word (CiA 402 6040h / PROFIdrive STW1)"},
                         {"_StatusWord", "WORD", "input", "status word (CiA 402 6041h / PROFIdrive ZSW1)"},
                         {"_TargetPosition", "DINT", "output", "target position, increments (607Ah)"},
                         {"_ActualPosition", "DINT", "input", "actual position, increments (6064h)"},
                         {"_TargetVelocity", "DINT", "output", "target speed (60FFh / NSOLL)"},
                         {"_ActualVelocity", "DINT", "input", "actual speed (606Ch / NIST)"},
                         {"_ModesOfOperation", "SINT", "output", "mode of operation (6060h): 1 profile position, 3 velocity, 6 homing, 8 CSP"}};
            for (const auto& w : words) {
                sg::Signal g;
                g.name = base + w.suffix, g.type = w.type, g.direction = w.dir, g.source = src, g.comment = e.tag + ": " + w.comment;
                out.push_back(g);
            }
        }
    }
    // Robots: the outputs their programs switch (inputs to the PLC) and the inputs they wait for.
    for (const auto& r : robotsOf(assembly)) {
        std::set<int> outs, ins;
        for (const auto& p : programsOf(assembly)) {
            if (p.robot != r.name) continue;
            for (const auto& st : p.steps) {
                using T = core::robot::StepType;
                if (st.type == T::Output || st.type == T::Grip || st.type == T::Release) outs.insert(st.output);
                if (st.type == T::WaitInput) ins.insert(st.output);
            }
        }
        for (const int n : outs) {
            sg::Signal g;
            g.name = r.name + "_DO" + std::to_string(n), g.direction = "input", g.source = r.name, g.comment = r.name + ": robot output " + std::to_string(n);
            out.push_back(g);
        }
        for (const int n : ins) {
            sg::Signal g;
            g.name = r.name + "_DI" + std::to_string(n), g.direction = "output", g.source = r.name, g.comment = r.name + ": robot input " + std::to_string(n);
            out.push_back(g);
        }
    }
    return out;
}

sg::Bus busOf(const core::Document& assembly) {
    const auto found = assembly.properties().find(sg::kBusProperty);
    if (found == assembly.properties().end()) return {};
    if (auto b = sg::busFromText(found->second)) return *b;
    return {};
}

bool writeBus(const sg::Bus& bus, const std::string& path, const std::string& formatIn, std::string* error, const sg::Ctrl32Link& link) {
    std::string format = formatIn;
    const std::string ext = std::filesystem::path(path).extension().string();
    if (format.empty())
        format = ext == ".xlsx" ? "tia" : ext == ".xml" ? "plcopen" : ext == ".json" ? "ctrl32" : ext == ".yaml" ? "ctrl32-project" : "csv";
    if (format == "tia") {
        XlsxSheet sheet;
        sheet.name = "PLC Tags";
        for (const auto& row : sg::tiaRows(bus)) {
            std::vector<XlsxCell> cells(row.begin(), row.end());
            sheet.rows.push_back(cells);
        }
        std::string e;
        if (!writeXlsx(path, {sheet}, e)) {
            if (error) *error = e;
            return false;
        }
        return true;
    }
    std::string text;
    if (format == "plcopen") text = sg::plcopenXml(bus);
    else if (format == "ctrl32") text = sg::ctrl32Json(bus);
    else if (format == "ctrl32-project") text = sg::ctrl32Project(bus, link);
    else if (format == "plan32") text = sg::plan32Json(bus);
    else if (format == "csv") text = sg::busCsv(bus);
    else {
        if (error) *error = "No format " + format + " (tia, plcopen, ctrl32, ctrl32-project, plan32, csv)";
        return false;
    }
    std::ofstream out(path, std::ios::binary);
    out << text;
    if (!out) {
        if (error) *error = "Cannot write " + path;
        return false;
    }
    return true;
}

std::optional<sg::Bus> readBus(const std::string& path, std::string* error) {
    const std::string ext = std::filesystem::path(path).extension().string();
    if (ext == ".xlsx") {
        const auto rows = readXlsxRows(path, error);
        if (!rows) return std::nullopt;
        return sg::fromTiaRows(*rows, error);
    }
    std::ifstream in(path, std::ios::binary);
    if (!in) {
        if (error) *error = "Cannot read " + path;
        return std::nullopt;
    }
    const std::string text((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    if (ext == ".xml" || text.find("plcopen.org") != std::string::npos) return sg::fromPlcopenXml(text, error);
    return sg::fromCsv(text, error);
}

}  // namespace ctrl3d::io
