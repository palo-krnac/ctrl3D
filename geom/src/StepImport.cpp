#include "ctrl3d/geom/StepImport.h"

#include <algorithm>
#include <cctype>
#include <filesystem>
#include <fstream>
#include <set>
#include <vector>

namespace ctrl3d::geom {

namespace {

namespace fs = std::filesystem;

fs::path pathOf(const std::string& utf8) { return fs::path(std::u8string(utf8.begin(), utf8.end())); }
std::string textOf(const fs::path& path) {
    const std::u8string text = path.u8string();
    return {text.begin(), text.end()};
}

// A name every system takes for a file.
std::string fileNameOf(const std::string& name) {
    std::string out;
    for (const char c : name) out += static_cast<unsigned char>(c) < 32 || std::string("<>:\"/\\|?*").find(c) != std::string::npos ? '_' : c;
    if (out.size() > 100) {
        std::size_t end = 100;
        while (end > 0 && (static_cast<unsigned char>(out[end]) & 0xC0) == 0x80) --end;      // not within a letter
        out.resize(end);
    }
    while (!out.empty() && (out.back() == '.' || out.back() == ' ')) out.pop_back();
    while (!out.empty() && out.front() == ' ') out.erase(out.begin());
    std::string stem = out.substr(0, out.find('.'));
    for (char& c : stem) c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
    static const std::set<std::string> taken = {"CON", "PRN", "AUX", "NUL"};
    const bool port = stem.size() == 4 && (stem.rfind("COM", 0) == 0 || stem.rfind("LPT", 0) == 0) && std::isdigit(static_cast<unsigned char>(stem[3])) != 0;
    return out.empty() ? std::string("Part") : taken.count(stem) != 0 || port ? "_" + out : out;
}

// What programs write where a component has no name of its own.
bool isNoName(const std::string& name) {
    if (name.empty()) return true;
    for (const char* each : {"NAUO", "NEXT_ASSEMBLY", "=>["})
        if (name.rfind(each, 0) == 0) return true;
    return std::all_of(name.begin(), name.end(), [](char c) { return std::isdigit(static_cast<unsigned char>(c)) != 0 || c == ' '; });
}

}  // namespace

bool isStepAssembly(const std::string& path) {
    std::ifstream in(pathOf(path), std::ios::binary);
    const std::string wanted = "NEXT_ASSEMBLY_USAGE_OCCURRENCE";
    std::string block(1 << 20, '\0');
    std::size_t kept = 0;
    while (in) {
        in.read(block.data() + kept, static_cast<std::streamsize>(block.size() - kept));
        const std::size_t have = kept + static_cast<std::size_t>(in.gcount());
        if (std::string_view(block.data(), have).find(wanted) != std::string_view::npos) return true;
        kept = std::min(have, wanted.size() - 1);
        std::copy(block.begin() + static_cast<std::ptrdiff_t>(have - kept), block.begin() + static_cast<std::ptrdiff_t>(have), block.begin());
    }
    return false;
}

bool importStepAssembly(Kernel& kernel, const std::string& path, const std::string& given, const DocumentSaver& save, core::Document& assembly, StepImportStats& stats, std::string& error) {
    stats = {};
    StepTree tree;
    if (!kernel.importStep(path, tree)) return error = kernel.isExact() ? "the file could not be read: " + path : "importing geometry needs Open CASCADE", false;
    if (tree.assemblies.empty() || tree.assemblies.front().pieces.empty()) return error = "there are no parts in the file", false;
    std::error_code failed;
    const fs::path target = fs::absolute(pathOf(given), failed);
    const fs::path folder = target.parent_path() / pathOf(textOf(target.stem()) + ".parts");
    fs::create_directories(folder, failed);
    if (!fs::is_directory(folder)) return error = "the folder could not be made: " + textOf(folder), false;
    // Two of one name are different things: the second one gets a number.
    std::set<std::string> used;
    const auto freeName = [&](const std::string& name) {
        const std::string wanted = fileNameOf(name);
        for (int k = 1;; ++k) {
            const std::string one = k == 1 ? wanted : wanted + " (" + std::to_string(k) + ")";
            std::string low = one;
            for (char& c : low) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
            if (used.insert(low).second) return one;
        }
    };
    std::vector<std::string> partFiles(tree.parts.size()), wholeFiles(tree.assemblies.size());
    for (std::size_t i = 0; i < tree.parts.size(); ++i) {
        const StepTree::Part& part = tree.parts[i];
        if (part.shape.isNull()) continue;
        const std::string name = part.name.empty() ? "Part " + std::to_string(i + 1) : part.name;
        const std::string file = textOf(folder / pathOf(freeName(name)));
        if (!kernel.exportBrep(part.shape, file + ".brep")) return error = "the file could not be written: " + file + ".brep", false;
        core::Document made(core::DocumentType::Part, name);
        core::Feature body;
        body.type = core::FeatureType::Import, body.path = file + ".brep";
        made.addFeature(std::move(body));
        core::Appearance look;
        look.color = part.colour;
        made.setAppearance(look);
        made.setFaceColors(part.faces);
        partFiles[i] = file + ".ctrl3d";
        if (!save(made, partFiles[i], error)) return false;
        ++stats.parts;
    }
    // The innermost are written first, for the others to name them.
    for (const std::size_t i : tree.innermostFirst()) {
        const StepTree::Assembly& each = tree.assemblies[i];
        core::Document made(core::DocumentType::Assembly, i == 0 ? textOf(target.stem()) : each.name.empty() ? "Assembly " + std::to_string(i) : each.name);
        std::map<std::string, int> counted;
        for (const StepTree::Piece& piece : each.pieces) {
            const bool nested = piece.assembly >= 0;
            const std::string& file = nested ? wholeFiles[static_cast<std::size_t>(piece.assembly)] : partFiles[static_cast<std::size_t>(piece.part)];
            if (file.empty()) {
                ++stats.skipped;
                continue;
            }
            const std::string& of = nested ? tree.assemblies[static_cast<std::size_t>(piece.assembly)].name : tree.parts[static_cast<std::size_t>(piece.part)].name;
            core::Component one;
            one.path = file, one.placement = piece.placement, one.color = piece.colour;
            one.fixed = true;            // it stands where the file has it until it is freed
            const std::string base = of.empty() ? textOf(pathOf(file).stem()) : of;
            const int count = ++counted[base];
            one.name = isNoName(piece.name) || piece.name == of ? base + " <" + std::to_string(count) + ">" : piece.name;
            made.addComponent(std::move(one));
            ++stats.components;
        }
        if (made.components().empty()) continue;
        const std::string file = i == 0 ? textOf(target) : textOf(folder / pathOf(freeName(made.name()))) + ".ctrl3dasm";
        if (!save(made, file, error)) return false;
        wholeFiles[i] = file;
        if (i > 0) ++stats.assemblies;
        else assembly = std::move(made);
    }
    if (wholeFiles.front().empty()) return error = "there are no parts in the file", false;
    return true;
}

}  // namespace ctrl3d::geom
