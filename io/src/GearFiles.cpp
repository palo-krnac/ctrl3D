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

std::vector<std::string> saveGearSet(const std::vector<core::gear::Placed>& gears, const std::string& folder,
                                     const std::string& assembly, std::string& error) {
    std::vector<std::string> written;
    std::error_code ec;
    fs::create_directories(pathOf(folder), ec);
    // The mate of each gear for its drawing table: the first other gear it meshes with.
    std::map<std::string, std::string> files;  // designation -> file
    std::vector<core::Component> components;
    for (std::size_t i = 0; i < gears.size(); ++i) {
        const core::gear::Spec& g = gears[i].gear;
        const std::string name = core::gear::designation(g);
        if (!files.count(name)) {
            const core::gear::Spec* mate = nullptr;
            for (std::size_t j = 0; j < gears.size(); ++j) {
                if (j != i && core::gear::designation(gears[j].gear) != name) {
                    mate = &gears[j].gear;
                    break;
                }
            }
            core::Document part = core::gear::part(g, mate);
            // A plain file name: letters, digits, dots and dashes; β as b, the degree sign dropped.
            std::string file;
            for (std::size_t k = 0; k < name.size(); ++k) {
                const unsigned char c = static_cast<unsigned char>(name[k]);
                if (name.compare(k, 2, "\xCE\xB2") == 0) { file += 'b'; ++k; continue; }
                if (name.compare(k, 2, "\xC2\xB0") == 0) { ++k; continue; }
                file += std::isalnum(c) || c == '.' || c == '-' ? static_cast<char>(c) : '_';
            }
            const std::string path = utf8Of(pathOf(folder) / pathOf(file + ".ctrl3d"));
            if (!save(part, path, error)) return {};
            files[name] = path;
            written.push_back(path);
        }
        core::Component c;
        c.name = gears[i].name;
        c.path = files[name];
        c.placement = gears[i].placement;
        c.fixed = i == 0;
        components.push_back(c);
    }
    core::Document set(core::DocumentType::Assembly, utf8Of(pathOf(assembly).stem()));
    set.setAssembly(components, {});
    if (!save(set, assembly, error)) return {};
    written.push_back(assembly);
    return written;
}

}  // namespace ctrl3d::io
