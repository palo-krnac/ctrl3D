#include "ctrl3d/io/GearFiles.h"

#include <cctype>
#include <filesystem>
#include <map>

#include "ctrl3d/io/DocumentFile.h"
#include "ctrl3d/io/Dxf.h"

namespace ctrl3d::io {

namespace {

namespace fs = std::filesystem;
fs::path pathOf(const std::string& utf8) { return fs::path(std::u8string(utf8.begin(), utf8.end())); }
std::string utf8Of(const fs::path& path) {
    const std::u8string text = path.u8string();
    return std::string(text.begin(), text.end());
}

}  // namespace

bool writeGearDxf(const core::gear::Spec& gear, const std::string& path, std::string& error, double tolerance) {
    const std::string why = core::gear::problem(gear);
    if (!why.empty()) {
        error = why;
        return false;
    }
    const core::Profile cut = core::gear::outline(gear, tolerance);
    core::FlatDrawing drawing;
    drawing.outlines.push_back(cut.outer);
    for (const core::Loop& hole : cut.holes) drawing.outlines.push_back(hole);
    if (!writeDxf(drawing, path)) {
        error = "the file could not be written: " + path;
        return false;
    }
    return true;
}

namespace {

// A plain file name: letters, digits, dots and dashes; β as b, the degree sign dropped.
std::string fileNameOf(const std::string& name) {
    std::string file;
    for (std::size_t k = 0; k < name.size(); ++k) {
        const unsigned char c = static_cast<unsigned char>(name[k]);
        if (name.compare(k, 2, "\xCE\xB2") == 0) { file += 'b'; ++k; continue; }
        if (name.compare(k, 2, "\xC2\xB0") == 0) { ++k; continue; }
        file += std::isalnum(c) || c == '.' || c == '-' ? static_cast<char>(c) : '_';
    }
    return file;
}

// One part per different gear in 'folder', each with the table's properties against its first mate;
// the components in the order of the gears. Empty on failure.
std::vector<core::Component> gearComponents(const std::vector<core::gear::Placed>& gears, const std::string& folder,
                                            std::vector<std::string>& written, std::string& error) {
    std::error_code ec;
    fs::create_directories(pathOf(folder), ec);
    std::map<std::string, std::string> files;  // designation (with the bore) -> file
    std::vector<core::Component> components;
    for (std::size_t i = 0; i < gears.size(); ++i) {
        const core::gear::Spec& g = gears[i].gear;
        const std::string name = core::gear::designation(g);
        std::string key = name;
        if (g.bore > 0.0) key += " bore " + std::to_string(g.bore);
        if (!files.count(key)) {
            const core::gear::Spec* mate = nullptr;
            for (std::size_t j = 0; j < gears.size(); ++j) {
                if (j != i && core::gear::designation(gears[j].gear) != name) {
                    mate = &gears[j].gear;
                    break;
                }
            }
            const core::Document part = core::gear::part(g, mate);
            const std::string path = utf8Of(pathOf(folder) / pathOf(fileNameOf(name) + ".ctrl3d"));
            if (!save(part, path, error)) return {};
            files[key] = path;
            written.push_back(path);
        }
        core::Component c;
        c.name = gears[i].name;
        c.path = files[key];
        c.placement = gears[i].placement;
        components.push_back(c);
    }
    return components;
}

}  // namespace

std::vector<std::string> saveGearSet(const std::vector<core::gear::Placed>& gears, const std::string& folder,
                                     const std::string& assembly, std::string& error) {
    std::vector<std::string> written;
    std::vector<core::Component> components = gearComponents(gears, folder, written, error);
    if (components.empty()) return {};
    components.front().fixed = true;
    core::Document set(core::DocumentType::Assembly, utf8Of(pathOf(assembly).stem()));
    set.setAssembly(components, {});
    if (!save(set, assembly, error)) return {};
    written.push_back(assembly);
    return written;
}

std::vector<std::string> saveGearTrain(const core::gear::Train& train, const std::string& folder,
                                       const std::string& assembly, std::string& error) {
    namespace gr = core::gear;
    std::vector<std::string> written;
    std::vector<core::Component> components = gearComponents(train.gears, folder, written, error);
    if (components.empty()) return {};
    const auto part = [&](const core::Document& doc, const std::string& file) -> std::string {
        const std::string path = utf8Of(pathOf(folder) / pathOf(file));
        if (!save(doc, path, error)) return {};
        written.push_back(path);
        return path;
    };
    gr::TrainAssembly parts = gr::assemble(train);
    for (std::size_t i = 0; i < components.size(); ++i) parts.components[i].path = components[i].path;
    parts.components[train.gears.size()].path = part(gr::framePart(train), "Frame.ctrl3d");
    if (parts.components[train.gears.size()].path.empty()) return {};
    if (train.carrier) {
        parts.components[train.gears.size() + 1].path = part(gr::carrierPart(train), "Carrier.ctrl3d");
        if (parts.components[train.gears.size() + 1].path.empty()) return {};
    }
    core::Document set(core::DocumentType::Assembly, utf8Of(pathOf(assembly).stem()));
    if (!set.setAssembly(parts.components, {}) || !set.setJoints(parts.joints)) {
        error = "the gears' joints could not be made";
        return {};
    }
    // The start and the input turned until the output has gone round once (a rack: run its travel).
    double turn = 360.0 * std::max(1.0, std::abs(train.ratio));
    if (!train.joints.empty() && train.joints.size() > 1 && train.joints[1].slides) turn = train.joints.front().high;
    core::Pose start, round;
    start.name = "Start";
    start.seconds = 0.0;
    start.values = {{1, 0.0}};
    round.name = train.joints.size() > 1 && train.joints[1].slides ? "Along the rack" : "One turn of the " + train.output;
    round.seconds = 4.0;
    round.values = {{1, turn}};
    set.setPoses({start, round});
    if (!save(set, assembly, error)) return {};
    written.push_back(assembly);
    return written;
}

}  // namespace ctrl3d::io
