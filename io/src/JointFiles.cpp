#include "ctrl3d/io/JointFiles.h"

#include <filesystem>
#include <system_error>

#include "ctrl3d/core/BuildingKind.h"
#include "ctrl3d/io/DocumentFile.h"

namespace ctrl3d::io {

namespace {

namespace fs = std::filesystem;
fs::path pathOf(const std::string& utf8) { return fs::path(std::u8string(utf8.begin(), utf8.end())); }
std::string utf8Of(const fs::path& path) {
    const std::u8string text = path.u8string();
    return std::string(text.begin(), text.end());
}

}  // namespace

std::string writeJointModel(const core::JointModel& given, const std::string& folder, std::string& error) {
    core::JointModel model = given;
    core::markBuildingKinds(model);
    std::error_code code;
    fs::path home = pathOf(folder) / pathOf(model.name);
    for (int number = 2; fs::exists(home, code); ++number) home = pathOf(folder) / pathOf(model.name + " " + std::to_string(number));
    fs::create_directories(home, code);
    if (code) {
        error = "the folder could not be made: " + utf8Of(home);
        return {};
    }
    // The assembly of the parts; the files of the parts themselves are written once.
    const auto put = [&](const core::JointModel& model, bool files, const fs::path& home) -> std::string {
    core::Document assembly(core::DocumentType::Assembly, model.name);
    for (const core::JointPart& part : model.parts) {
        const std::string path = utf8Of(home / pathOf(part.name + ".ctrl3d"));
        if (files && !save(part.part, path, error)) return {};
        for (std::size_t i = 0; i < part.places.size(); ++i) {
            core::Component component;
            component.path = path;
            component.name = part.places.size() > 1 ? part.name + " <" + std::to_string(i + 1) + ">" : part.name;
            component.placement = part.places[i];
            component.fixed = true;  // everything stands where the joint puts it
            assembly.addComponent(std::move(component));
        }
    }
    const std::string path = utf8Of(home / pathOf(model.name + ".ctrl3dasm"));
    if (!save(assembly, path, error)) return {};
    return path;
    };
    for (const core::JointModel& each : model.also)
    {
        const fs::path at = each.apart ? home / pathOf(each.name) : home;
        if (each.apart) fs::create_directories(at, code);
        if (put(each, each.apart, at).empty()) return {};
    }
    return put(model, true, home);
}

}  // namespace ctrl3d::io
