#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <set>
#include <string>

#include "ctrl3d/core/BuildingKind.h"
#include "ctrl3d/core/SteelHall.h"
#include "ctrl3d/core/SteelJointModel.h"
#include "ctrl3d/core/Toolbox.h"
#include "ctrl3d/geom/AssemblyModel.h"
#include "ctrl3d/geom/IfcExport.h"
#include "ctrl3d/geom/StepImport.h"
#include "ctrl3d/io/DocumentFile.h"

using namespace ctrl3d;
using namespace ctrl3d::core;
using Catch::Approx;

namespace {

namespace fs = std::filesystem;

bool readDocument(const std::string& path, Document& out, std::string& why) { return io::load(path, out, why); }

std::string textOf(const fs::path& path) {
    std::ifstream in(path, std::ios::binary);
    return {std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
}
int count(const std::string& text, const std::string& what) {
    int out = 0;
    for (std::size_t at = 0; (at = text.find(what, at)) != std::string::npos; at += what.size()) ++out;
    return out;
}

// A frame of two columns and a beam in it, as an assembly in an assembly, one beam painted.
struct Files {
    fs::path folder = fs::temp_directory_path() / "ctrl3d_ifc_test";
    std::string whole;
    Files() {
        fs::remove_all(folder);
        fs::create_directories(folder);
        std::string error;
        JointModel bars;
        const auto bar = [&](const char* name, ToolboxKind kind, const char* size, double length, const char* grade) {
            Feature drawn, made;
            const auto profile = toolboxPart(Standard::Iso, kind, size, 0.0);
            REQUIRE(profile);
            for (const Feature& each : profile->features())
                if (each.sketch) drawn.sketch = each.sketch;
            JointPart part{name, Document(DocumentType::Part, name), {Transform{}}};
            drawn.type = FeatureType::Sketch;
            made.type = FeatureType::Extrude, made.sketches = {part.part.addFeature(std::move(drawn))}, made.params = {{"depth", length}};
            part.part.addFeature(std::move(made));
            part.grade = grade;
            bars.parts.push_back(part);
        };
        bar("HEA 200 column", ToolboxKind::WideBeamA, "200", 3000.0, "S355");
        bar("IPE 160 purlin", ToolboxKind::IBeam, "160", 5000.0, "");
        markBuildingKinds(bars);
        // Named as its owner would: what it is stays with it.
        const char* const names[] = {"Stĺp", "Väznica"};
        for (std::size_t i = 0; i < 2; ++i) {
            bars.parts[i].part.setName(names[i]);
            REQUIRE(io::save(bars.parts[i].part, at(i == 0 ? "column.ctrl3d" : "purlin.ctrl3d"), error));
        }
        Document frame(DocumentType::Assembly, "Rám");
        const auto place = [&](Document& in, const char* file, const char* name, const Transform& where, std::uint32_t colour = 0) {
            Component one;
            one.path = at(file), one.name = name, one.placement = where, one.color = colour;
            in.addComponent(std::move(one));
        };
        place(frame, "column.ctrl3d", "Stĺp <1>", Transform{});
        place(frame, "column.ctrl3d", "Stĺp <2>", Transform::translation(4000, 0, 0));
        REQUIRE(io::save(frame, at("frame.ctrl3dasm"), error));
        Document all(DocumentType::Assembly, "Prístrešok");
        place(all, "frame.ctrl3dasm", "Rám <1>", Transform{});
        place(all, "frame.ctrl3dasm", "Rám <2>", Transform::translation(0, 0, 5000));
        place(all, "purlin.ctrl3d", "Väznica <1>", Transform::translation(0, 3000, 0) * Transform::rotation(0, 1, 0, 0.3), 0xFFC86428);
        whole = at("whole.ctrl3dasm");
        REQUIRE(io::save(all, whole, error));
    }
    ~Files() {
        std::error_code code;
        fs::remove_all(folder, code);
    }
    std::string at(const char* name) const {
        const std::u8string text = (folder / name).u8string();
        return {text.begin(), text.end()};
    }
};

}  // namespace

TEST_CASE("Every part of a hall is told what it is in a building") {
    CHECK(buildingKind("Lean-to - IPE 160 purlin 5990 <3>") == BuildingKind::Purlin);
    CHECK(buildingKind("HEA 300 middle column 2") == BuildingKind::Column);
    CHECK(buildingKind("Middle column's base plate") == BuildingKind::BasePlate);
    CHECK(buildingKind("Rafter's end plate") == BuildingKind::Plate);
    CHECK(buildingKind("Mezzanine - Stairs - UPE 200 stringer, flight, left") == BuildingKind::Stringer);
    CHECK(buildingKind("Gutter bracket 120") == BuildingKind::Accessory);
    CHECK(buildingKind("L 60 x 6 bracket of a tie") == BuildingKind::Bracket);
    CHECK(buildingKind("Motor") == BuildingKind::Unknown);
    SteelHall hall;
    hall.sheets = true, hall.gutters = true;
    hall.mezzanine.where = 1;
    std::string error;
    auto model = hallModel(hall, &error);
    INFO(error);
    REQUIRE(model);
    markBuildingKinds(*model);
    std::set<std::string> unknown;
    std::set<BuildingKind> met;
    for (const JointPart& part : model->parts) {
        const BuildingKind kind = buildingKindOf(part.part);
        met.insert(kind);
        if (kind == BuildingKind::Unknown) unknown.insert(part.name);
    }
    INFO((unknown.empty() ? std::string() : *unknown.begin()));
    CHECK(unknown.empty());
    for (const BuildingKind kind : {BuildingKind::Column, BuildingKind::Rafter, BuildingKind::Purlin, BuildingKind::Roofing, BuildingKind::Bolt, BuildingKind::Footing, BuildingKind::Gate, BuildingKind::Railing}) CHECK(met.count(kind) == 1);
}

TEST_CASE("An assembly as a building model, IFC4") {
    const Files files;
    const auto kernel = geom::createKernel();
    geom::AssemblyBuilder builder(*kernel, readDocument);
    Document all;
    std::string error;
    REQUIRE(io::load(files.whole, all, error));
    geom::IfcOptions options;
    options.created = "2026-12-26T10:00:00";
    geom::IfcSummary told;
    const std::string path = files.at("out.ifc");
    if (!kernel->isExact()) {
        CHECK_FALSE(geom::exportIfc(builder, all, readDocument, path, options, told, error));
        CHECK_FALSE(fs::exists(files.folder / "out.ifc"));
        return;
    }
    const bool written = geom::exportIfc(builder, all, readDocument, path, options, told, error);
    INFO(error << (told.missing.empty() ? std::string() : "; " + told.missing.front()));
    REQUIRE(written);
    CHECK(told.elements == 7);       // two frames, four columns, a purlin
    CHECK(told.kinds == 2);
    CHECK(told.members == 5);
    CHECK(told.missing.empty());
    const std::string text = textOf(files.folder / "out.ifc");
    CHECK(text.rfind("ISO-10303-21;", 0) == 0);
    CHECK(text.find("FILE_SCHEMA(('IFC4'));") != std::string::npos);
    CHECK(count(text, "=IFCCOLUMN(") == 4);
    CHECK(count(text, "=IFCMEMBER(") == 1);
    CHECK(count(text, ".PURLIN.") == 2);          // it and its type
    CHECK(count(text, "=IFCELEMENTASSEMBLY(") == 2);
    CHECK(count(text, "=IFCTRIANGULATEDFACESET(") == 2);   // each shape once
    CHECK(count(text, "=IFCISHAPEPROFILEDEF(.AREA.,'HEA 200',$,200.,190.,6.5,10.,18.,$,$)") == 1);
    CHECK(text.find("IFCMATERIAL('S355',$,'steel')") != std::string::npos);   // the column's own
    CHECK(text.find("IFCMATERIAL('S235',$,'steel')") != std::string::npos);   // what was asked for
    CHECK(text.find("IFCQUANTITYLENGTH('Length',$,$,3000.,$)") != std::string::npos);
    CHECK(text.find("St\\X2\\013A\\X0\\p") != std::string::npos);             // Stĺp
    for (const char c : text) REQUIRE(static_cast<unsigned char>(c) < 127);
    // The same model again is the same file: its numbers stay.
    REQUIRE(geom::exportIfc(builder, all, readDocument, files.at("again.ifc"), options, told, error));
    std::string again = textOf(files.folder / "again.ifc");
    again.replace(again.find("again.ifc"), 9, "out.ifc");
    CHECK(again == text);
}

TEST_CASE("An assembly in a STEP file keeps its names and its structure") {
    const Files files;
    const auto kernel = geom::createKernel();
    if (!kernel->isExact()) return;
    geom::AssemblyBuilder builder(*kernel, readDocument);
    Document all;
    std::string error;
    REQUIRE(io::load(files.whole, all, error));
    std::vector<std::string> errors;
    const std::string path = files.at("out.step");
    REQUIRE(builder.exportStep(all, path, errors));
    CHECK(errors.empty());
    std::string text = textOf(files.folder / "out.step");
    text.erase(std::remove(text.begin(), text.end(), '\n'), text.end());
    CHECK(count(text, "MANIFOLD_SOLID_BREP(") == 2);                     // each part once
    CHECK(count(text, "NEXT_ASSEMBLY_USAGE_OCCURRENCE(") == 5);          // 2 + 2 in the frame + 1
    CHECK(text.find("St\\X2\\013A\\X0\\p") != std::string::npos);
    CHECK(text.find("COLOUR_RGB") != std::string::npos);
    // Read back it is the same steel in the same places.
    const geom::Shape back = kernel->importStep(path), here = builder.solids(all, errors);
    REQUIRE_FALSE(back.isNull());
    CHECK(kernel->volume(back) == Approx(kernel->volume(here)).epsilon(1e-6));
    const auto a = kernel->boundingBox(back), b = kernel->boundingBox(here);
    REQUIRE((a && b));
    for (std::size_t i = 0; i < 6; ++i) CHECK((*a)[i] == Approx((*b)[i]).margin(0.5));
}

TEST_CASE("A STEP file of an assembly comes back taken apart") {
    const Files files;
    const auto kernel = geom::createKernel();
    if (!kernel->isExact()) return;
    geom::AssemblyBuilder builder(*kernel, readDocument);
    Document all;
    std::string error;
    REQUIRE(io::load(files.whole, all, error));
    // The frame also stands in another assembly, which is met after it.
    Document shed(DocumentType::Assembly, "Sklad: 1/2");
    Component one;
    one.path = files.at("frame.ctrl3dasm"), one.name = "Rám <1>";
    shed.addComponent(one);
    REQUIRE(io::save(shed, files.at("shed.ctrl3dasm"), error));
    one.path = files.at("shed.ctrl3dasm"), one.name = "Sklad <1>", one.placement = Transform::translation(0, 0, -5000);
    all.addComponent(one);
    std::vector<std::string> errors;
    const std::string path = files.at("out.step"), target = files.at("Dovoz.ctrl3dasm");
    REQUIRE(builder.exportStep(all, path, errors));
    CHECK(geom::isStepAssembly(path));
    CHECK_FALSE(geom::isStepAssembly(files.at("frame.ctrl3dasm")));
    const geom::DocumentSaver save = [](const Document& each, const std::string& to, std::string& why) { return io::save(each, to, why); };
    geom::StepImportStats stats;
    Document back;
    const bool read = geom::importStepAssembly(*kernel, path, target, save, back, stats, error);
    INFO(error);
    REQUIRE(read);
    CHECK(stats.parts == 2);
    CHECK(stats.assemblies == 2);
    CHECK(stats.components == 4 + 2 + 1);
    CHECK(stats.skipped == 0);
    REQUIRE(back.components().size() == 4);
    CHECK(back.components()[0].name == "Rám <1>");
    CHECK(back.components()[2].name == "Väznica <1>");
    CHECK(back.components()[2].color == 0xFFC86428);
    CHECK(fs::exists(files.folder / "Dovoz.parts" / std::u8string(u8"Stĺp.ctrl3d")));
    CHECK(fs::exists(files.folder / "Dovoz.parts" / std::u8string(u8"Sklad_ 1_2.ctrl3dasm")));
    // As it is on the disk it is the same steel in the same places.
    Document again;
    REQUIRE(io::load(target, again, error));
    geom::AssemblyBuilder fresh(*kernel, readDocument);
    const geom::Shape a = builder.solids(all, errors), b = fresh.solids(again, errors);
    CHECK(errors.empty());
    CHECK(kernel->volume(b) == Approx(kernel->volume(a)).epsilon(1e-6));
    const auto boxA = kernel->boundingBox(a), boxB = kernel->boundingBox(b);
    REQUIRE((boxA && boxB));
    for (std::size_t i = 0; i < 6; ++i) CHECK((*boxA)[i] == Approx((*boxB)[i]).margin(0.5));
    CHECK_FALSE(geom::importStepAssembly(*kernel, files.at("none.step"), target, save, back, stats, error));
}
