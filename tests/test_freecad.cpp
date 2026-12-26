#include <cmath>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <string>
#include <utility>
#include <vector>

#include "../io/src/Zip.h"
#include "ctrl3d/geom/Kernel.h"
#include "ctrl3d/geom/Model.h"
#include "ctrl3d/io/DocumentFile.h"
#include "ctrl3d/io/FreeCadImport.h"

using namespace ctrl3d;
using Catch::Approx;

namespace {

void put16(std::string& out, unsigned value) {
    out.push_back(static_cast<char>(value & 0xFF));
    out.push_back(static_cast<char>((value >> 8) & 0xFF));
}

void put32(std::string& out, unsigned long value) {
    put16(out, static_cast<unsigned>(value & 0xFFFF));
    put16(out, static_cast<unsigned>((value >> 16) & 0xFFFF));
}

// A ZIP archive with stored (uncompressed) entries. The checksums are left
// at zero; the reader does not check them.
std::string makeZip(const std::vector<std::pair<std::string, std::string>>& files) {
    std::string out, directory;
    for (const auto& [name, content] : files) {
        const unsigned long offset = static_cast<unsigned long>(out.size());
        put32(out, 0x04034b50ul);
        put16(out, 20); put16(out, 0); put16(out, 0); put16(out, 0); put16(out, 0);
        put32(out, 0); put32(out, static_cast<unsigned long>(content.size()));
        put32(out, static_cast<unsigned long>(content.size()));
        put16(out, static_cast<unsigned>(name.size())); put16(out, 0);
        out += name;
        out += content;

        put32(directory, 0x02014b50ul);
        put16(directory, 20); put16(directory, 20); put16(directory, 0); put16(directory, 0);
        put16(directory, 0); put16(directory, 0);
        put32(directory, 0); put32(directory, static_cast<unsigned long>(content.size()));
        put32(directory, static_cast<unsigned long>(content.size()));
        put16(directory, static_cast<unsigned>(name.size())); put16(directory, 0); put16(directory, 0);
        put16(directory, 0); put16(directory, 0); put32(directory, 0);
        put32(directory, offset);
        directory += name;
    }
    const unsigned long directoryOffset = static_cast<unsigned long>(out.size());
    out += directory;
    put32(out, 0x06054b50ul);
    put16(out, 0); put16(out, 0);
    put16(out, static_cast<unsigned>(files.size())); put16(out, static_cast<unsigned>(files.size()));
    put32(out, static_cast<unsigned long>(directory.size()));
    put32(out, directoryOffset);
    put16(out, 0);
    return out;
}

std::string placement(double x, double y, double z, double q2 = 0.0, double q3 = 1.0) {
    return "<PropertyPlacement Px=\"" + std::to_string(x) + "\" Py=\"" + std::to_string(y) +
           "\" Pz=\"" + std::to_string(z) + "\" Q0=\"0\" Q1=\"0\" Q2=\"" + std::to_string(q2) +
           "\" Q3=\"" + std::to_string(q3) + "\" A=\"0\" Ox=\"0\" Oy=\"0\" Oz=\"1\"/>";
}

std::string property(const std::string& name, const std::string& body) {
    return "<Property name=\"" + name + "\" type=\"x\">" + body + "</Property>\n";
}

std::string objectData(const std::string& name, const std::string& properties) {
    return "<Object name=\"" + name + "\"><Properties Count=\"1\" TransientCount=\"0\">\n" +
           properties + "</Properties></Object>\n";
}

std::string group(std::initializer_list<const char*> names) {
    std::string out = "<LinkList count=\"" + std::to_string(names.size()) + "\">";
    for (const char* name : names) {
        out += std::string("<Link value=\"") + name + "\"/>";
    }
    return out + "</LinkList>";
}

const std::string kShape(200, 'x');  // stands in for a B-rep file

void writeFile(const std::filesystem::path& path, const std::string& bytes) {
    std::ofstream out(path, std::ios::binary);
    out.write(bytes.data(), static_cast<std::streamsize>(bytes.size()));
}

}  // namespace

TEST_CASE("deflated data is unpacked") {
    // "ctrl3D reads FreeCAD documents. " forty times, packed by zlib.
    const unsigned char packed[] = {75,  46,  41,  202, 49,  118, 81,  40,  74,  77,  76,  41,
                                    86,  112, 43,  74,  77,  117, 118, 116, 81,  72,  201, 79,
                                    46,  205, 77,  205, 43,  41,  214, 83,  72,  30,  149, 31,
                                    149, 31,  149, 31,  149, 31,  166, 242, 0};
    std::string out;
    REQUIRE(io::inflate(packed, sizeof(packed), out));
    REQUIRE(out.size() == 1280);
    CHECK(out.substr(0, 32) == "ctrl3D reads FreeCAD documents. ");
    CHECK(out.substr(1248) == "ctrl3D reads FreeCAD documents. ");

    std::string damaged;
    CHECK_FALSE(io::inflate(packed, 10, damaged));  // cut short
}

TEST_CASE("a FreeCAD document becomes an assembly of placed shapes") {
    const std::filesystem::path folder =
        std::filesystem::temp_directory_path() / "ctrl3d_freecad_test";
    std::error_code ignored;
    std::filesystem::remove_all(folder, ignored);
    std::filesystem::create_directories(folder);

    // A part container holding a body, a link to that body turned a quarter
    // about Z, a hidden feature, a red box, and a compound built from a
    // helper box that is hidden.
    const std::string document =
        "<?xml version='1.0' encoding='utf-8'?>\n<!-- FreeCAD Document -->\n"
        "<Document SchemaVersion=\"4\" ProgramVersion=\"1.0\" FileVersion=\"1\">\n"
        "<Objects Count=\"9\">\n"
        "<Object type=\"App::Part\" name=\"Part\" id=\"1\"/>\n"
        "<Object type=\"App::Origin\" name=\"Origin\"/>\n"
        "<Object type=\"PartDesign::Body\" name=\"Body\"/>\n"
        "<Object type=\"Sketcher::SketchObject\" name=\"Sketch\"/>\n"
        "<Object type=\"PartDesign::Pad\" name=\"Pad\"/>\n"
        "<Object type=\"App::Link\" name=\"Link\"/>\n"
        "<Object type=\"Part::Feature\" name=\"Hidden\"/>\n"
        "<Object type=\"Part::Box\" name=\"Box\"/>\n"
        "<Object type=\"Part::Box\" name=\"Tool\"/>\n"
        "</Objects>\n<ObjectData Count=\"9\">\n" +
        objectData("Part", property("Label", "<String value=\"Dr&#382;iak &amp; spol\"/>") +
                               property("Placement", placement(100, 0, 0)) +
                               property("Group", group({"Body", "Origin"}))) +
        objectData("Body", property("Label", "<String value=\"Teleso\"/>") +
                               property("Placement", placement(0, 10, 0)) +
                               property("Shape", "<Part ElementMap=\"\" file=\"Body.Shape.brp\"/>") +
                               property("Group", group({"Sketch", "Pad"}))) +
        objectData("Sketch", property("Shape", "<Part file=\"Sketch.Shape.brp\"/>")) +
        objectData("Pad", property("Shape", "<Part file=\"Pad.Shape.brp\"/>")) +
        objectData("Link", property("Label", "<String value=\"Kópia\"/>") +
                               property("LinkedObject", "<XLink file=\"\" stamp=\"\" name=\"Body\"/>") +
                               property("LinkPlacement", placement(0, 0, 50, 0.70710678, 0.70710678)) +
                               property("Placement", placement(0, 0, 50, 0.70710678, 0.70710678))) +
        objectData("Hidden", property("Shape", "<Part file=\"Hidden.Shape.brp\"/>")) +
        objectData("Box", property("Label", "<String value=\"Box\"/>") +
                              property("Placement", placement(1, 2, 3)) +
                              property("Shape", "<Part file=\"Box.Shape.brp\"/>")) +
        objectData("Tool", property("Shape", "<Part file=\"Tool.Shape.brp\"/>")) +
        "</ObjectData>\n</Document>\n";
    const auto view = [](const char* name, bool visible, const char* color = nullptr) {
        std::string out = std::string("<ViewProvider name=\"") + name + "\" expanded=\"0\"><Properties>" +
                          property("Visibility", visible ? "<Bool value=\"true\"/>" : "<Bool value=\"false\"/>");
        if (color != nullptr) {
            out += property("ShapeColor", std::string("<PropertyColor value=\"") + color + "\"/>");
        }
        return out + "</Properties></ViewProvider>\n";
    };
    const std::string gui =
        "<Document SchemaVersion=\"1\"><ViewProviderData Count=\"9\">\n" + view("Part", true) +
        view("Body", true, "3435973887") + view("Sketch", false) + view("Pad", true) +
        view("Link", true) + view("Hidden", false) + view("Box", true, "4278190335") +
        view("Tool", false) + "</ViewProviderData></Document>\n";

    const std::string source = (folder / "holder.FCStd").generic_string();
    writeFile(folder / "holder.FCStd",
              makeZip({{"Document.xml", document},
                       {"GuiDocument.xml", gui},
                       {"Body.Shape.brp", kShape},
                       {"Pad.Shape.brp", kShape},
                       {"Sketch.Shape.brp", kShape},
                       {"Hidden.Shape.brp", kShape},
                       {"Box.Shape.brp", kShape},
                       {"Tool.Shape.brp", kShape}}));

    core::Document assembly;
    std::vector<std::string> warnings;
    std::string error;
    const std::string target = (folder / "out" / "holder.ctrl3dasm").generic_string();
    std::filesystem::create_directories(folder / "out");
    REQUIRE(io::importFreeCad(source, target, assembly, warnings, error));
    CHECK(warnings.empty());
    CHECK(assembly.type() == core::DocumentType::Assembly);
    CHECK(assembly.name() == "holder");

    // The body inside the part, the linked copy, and the box. Not the pad
    // (inside the body), the sketch, or the hidden ones.
    const auto& components = assembly.components();
    REQUIRE(components.size() == 3);

    CHECK(components[0].name == "Dr\xC5\xBEiak & spol / Teleso");
    CHECK(components[0].placement.m[3] == Approx(100.0));  // the part's placement...
    CHECK(components[0].placement.m[7] == Approx(10.0));   // ...and the body's inside it
    CHECK(components[0].color == 0);                       // FreeCAD's default grey

    // The link puts the body where the link is, not where the body sits.
    CHECK(components[1].name == "K\xC3\xB3pia");
    CHECK(components[1].placement.m[3] == Approx(0.0).margin(1e-9));
    CHECK(components[1].placement.m[7] == Approx(0.0).margin(1e-9));
    CHECK(components[1].placement.m[11] == Approx(50.0));
    // A quarter turn about Z: X goes to Y.
    CHECK(components[1].placement.m[0] == Approx(0.0).margin(1e-6));
    CHECK(components[1].placement.m[4] == Approx(1.0).margin(1e-6));
    // Both use the same shape file: two instances of one part.
    CHECK(components[0].path == components[1].path);

    CHECK(components[2].name == "Box");
    CHECK(components[2].color == 0xFFFF0000);
    CHECK(components[2].placement.m[11] == Approx(3.0));

    // The shapes sit in a folder next to the assembly, and the assembly file exists.
    CHECK(std::filesystem::exists(folder / "out" / "holder.parts" / "holder_Body.brep"));
    CHECK(std::filesystem::exists(folder / "out" / "holder.parts" / "holder_Box.brep"));
    CHECK_FALSE(std::filesystem::exists(folder / "out" / "holder.parts" / "holder_Pad.brep"));
    CHECK(std::filesystem::exists(folder / "out" / "holder.ctrl3dasm"));

    // Not a FreeCAD file.
    writeFile(folder / "plain.FCStd", "this is not a zip archive at all");
    CHECK_FALSE(io::importFreeCad((folder / "plain.FCStd").generic_string(), target, assembly,
                                  warnings, error));
    CHECK_FALSE(error.empty());
    std::filesystem::remove_all(folder, ignored);
}

TEST_CASE("a link to another FreeCAD file brings that file's part in") {
    const std::filesystem::path folder =
        std::filesystem::temp_directory_path() / "ctrl3d_freecad_link_test";
    std::error_code ignored;
    std::filesystem::remove_all(folder, ignored);
    std::filesystem::create_directories(folder / "parts");

    const std::string part =
        "<Document><Objects Count=\"1\"><Object type=\"Part::Feature\" name=\"Screw\"/></Objects>"
        "<ObjectData>" +
        objectData("Screw", property("Label", "<String value=\"M6\"/>") +
                                property("Placement", placement(7, 7, 7)) +
                                property("Visibility", "<Bool value=\"false\"/>") +
                                property("Shape", "<Part file=\"Screw.Shape.brp\"/>")) +
        "</ObjectData></Document>";
    writeFile(folder / "parts" / "screw.FCStd",
              makeZip({{"Document.xml", part}, {"Screw.Shape.brp", kShape}}));

    // An Assembly4 style model: a container with two links to the screw file
    // and one to a file that is missing.
    const std::string model =
        "<Document><Objects Count=\"4\">"
        "<Object type=\"App::Part\" name=\"Model\"/><Object type=\"App::Link\" name=\"A\"/>"
        "<Object type=\"App::Link\" name=\"B\"/><Object type=\"App::Link\" name=\"C\"/></Objects>"
        "<ObjectData>" +
        objectData("Model", property("Label", "<String value=\"Model\"/>") +
                                property("Group", group({"A", "B", "C"}))) +
        objectData("A", property("Label", "<String value=\"Screw A\"/>") +
                            property("LinkedObject", "<XLink file=\"parts/screw.FCStd\" name=\"Screw\"/>") +
                            property("LinkPlacement", placement(10, 0, 0))) +
        objectData("B", property("Label", "<String value=\"Screw B\"/>") +
                            property("LinkedObject", "<XLink file=\"parts/screw.FCStd\" name=\"Screw\"/>") +
                            property("LinkPlacement", placement(20, 0, 0))) +
        objectData("C", property("Label", "<String value=\"Gone\"/>") +
                            property("LinkedObject", "<XLink file=\"parts/gone.FCStd\" name=\"X\"/>")) +
        "</ObjectData></Document>";
    writeFile(folder / "machine.FCStd", makeZip({{"Document.xml", model}}));

    core::Document assembly;
    std::vector<std::string> warnings;
    std::string error;
    REQUIRE(io::importFreeCad((folder / "machine.FCStd").generic_string(),
                              (folder / "machine.ctrl3dasm").generic_string(), assembly, warnings,
                              error));
    REQUIRE(assembly.components().size() == 2);
    CHECK(assembly.components()[0].name == "Model / Screw A");
    CHECK(assembly.components()[0].placement.m[3] == Approx(10.0));
    CHECK(assembly.components()[1].placement.m[3] == Approx(20.0));
    CHECK(assembly.components()[0].path == assembly.components()[1].path);
    CHECK(std::filesystem::exists(folder / "machine.parts" / "screw_Screw.brep"));
    REQUIRE(warnings.size() == 1);
    CHECK(warnings[0].find("gone.FCStd") != std::string::npos);
    std::filesystem::remove_all(folder, ignored);
}


namespace {

std::string lineGeometry(double x1, double y1, double x2, double y2, bool construction = false) {
    return std::string("<Geometry type=\"Part::GeomLineSegment\" id=\"1\">") +
           "<GeoExtensions count=\"1\"><GeoExtension type=\"Sketcher::SketchGeometryExtension\" "
           "geometryModeFlags=\"000000000000000000000000000000" + (construction ? "10" : "00") +
           "\"/></GeoExtensions><LineSegment StartX=\"" + std::to_string(x1) + "\" StartY=\"" +
           std::to_string(y1) + "\" StartZ=\"0\" EndX=\"" + std::to_string(x2) + "\" EndY=\"" +
           std::to_string(y2) + "\" EndZ=\"0\"/><Construction value=\"0\"/></Geometry>";
}

std::string circleGeometry(double x, double y, double radius) {
    return "<Geometry type=\"Part::GeomCircle\"><Circle CenterX=\"" + std::to_string(x) +
           "\" CenterY=\"" + std::to_string(y) + "\" CenterZ=\"0\" NormalX=\"0\" NormalY=\"0\" "
           "NormalZ=\"1\" AngleXU=\"0\" Radius=\"" + std::to_string(radius) + "\"/></Geometry>";
}

std::string rectangleGeometry(double x1, double y1, double x2, double y2) {
    return lineGeometry(x1, y1, x2, y1) + lineGeometry(x2, y1, x2, y2) + lineGeometry(x2, y2, x1, y2) +
           lineGeometry(x1, y2, x1, y1);
}

std::string constraint(int type, double value, int first, int firstPos = 0, int second = -2000,
                       int secondPos = 0) {
    return "<Constrain Name=\"\" Type=\"" + std::to_string(type) + "\" Value=\"" +
           std::to_string(value) + "\" IsDriving=\"1\" IsActive=\"1\" First=\"" + std::to_string(first) +
           "\" FirstPos=\"" + std::to_string(firstPos) + "\" Second=\"" + std::to_string(second) +
           "\" SecondPos=\"" + std::to_string(secondPos) + "\" Third=\"-2000\" ThirdPos=\"0\"/>";
}

std::string sketchData(const std::string& name, const std::string& placementXml,
                       const std::string& geometry, const std::string& constraints = {}) {
    return objectData(name, property("Label", "<String value=\"" + name + "\"/>") +
                                property("Placement", placementXml) +
                                property("Shape", "<Part file=\"" + name + ".Shape.brp\"/>") +
                                property("Geometry", "<GeometryList count=\"1\">" + geometry + "</GeometryList>") +
                                property("Constraints", "<ConstraintList count=\"1\">" + constraints + "</ConstraintList>"));
}

std::string sweepData(const std::string& name, const std::string& sketch, double length, int type,
                      bool reversed) {
    return objectData(name, property("Label", "<String value=\"" + name + "\"/>") +
                                property("Profile", "<LinkSub value=\"" + sketch + "\" count=\"1\"><Sub value=\"\"/></LinkSub>") +
                                property("Length", "<Float value=\"" + std::to_string(length) + "\"/>") +
                                property("Type", "<Integer value=\"" + std::to_string(type) + "\"/>") +
                                property("Reversed", reversed ? "<Bool value=\"true\"/>" : "<Bool value=\"false\"/>") +
                                property("Midplane", "<Bool value=\"false\"/>") +
                                property("TaperAngle", "<Float value=\"0\"/>") +
                                property("Shape", "<Part file=\"" + name + ".Shape.brp\"/>"));
}

std::string bodyData(std::initializer_list<const char*> members, const char* tip) {
    return objectData("Body", property("Label", "<String value=\"Bracket\"/>") +
                                  property("Placement", placement(5, 0, 0)) +
                                  property("Shape", "<Part file=\"Body.Shape.brp\"/>") +
                                  property("Group", group(members)) +
                                  property("Tip", std::string("<Link value=\"") + tip + "\"/>"));
}

std::string objectList(const std::vector<std::pair<const char*, const char*>>& objects) {
    std::string out = "<Objects Count=\"1\">";
    for (const auto& [type, name] : objects) {
        out += std::string("<Object type=\"") + type + "\" name=\"" + name + "\"/>";
    }
    return out + "</Objects>";
}

std::string readFile(const std::filesystem::path& path) {
    std::ifstream file(path, std::ios::binary);
    return std::string((std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>());
}

const core::Feature* lastOfType(const core::Document& part, core::FeatureType type) {
    const core::Feature* found = nullptr;
    for (const core::Feature& feature : part.features()) {
        if (feature.type == type) {
            found = &feature;
        }
    }
    return found;
}

// A shape file that carries a placement: the last line names location 1.
const std::string kPlacedShape = std::string(200, 'x') + "\n+1 1\n";

}  // namespace

TEST_CASE("the history of a FreeCAD body becomes a ctrl3CAD feature tree") {
    const std::filesystem::path folder =
        std::filesystem::temp_directory_path() / "ctrl3d_freecad_history_test";
    std::error_code ignored;
    std::filesystem::remove_all(folder, ignored);
    std::filesystem::create_directories(folder);

    // A sketch on FreeCAD's XZ plane (turned a quarter about X: its normal is
    // -Y), padded; a circle on the XY plane pocketed through; two edges filleted.
    const std::string onXZ = "<PropertyPlacement Px=\"0\" Py=\"0\" Pz=\"0\" Q0=\"0.70710678118\" "
                             "Q1=\"0\" Q2=\"0\" Q3=\"0.70710678118\"/>";
    const std::string document =
        "<Document>" +
        objectList({{"PartDesign::Body", "Body"}, {"Sketcher::SketchObject", "Sketch"},
                    {"PartDesign::Pad", "Pad"}, {"Sketcher::SketchObject", "Sketch001"},
                    {"PartDesign::Pocket", "Pocket"}, {"PartDesign::Fillet", "Fillet"},
                    {"PartDesign::Pad", "AfterTip"}}) +
        "<ObjectData>" + bodyData({"Sketch", "Pad", "Sketch001", "Pocket", "Fillet", "AfterTip"}, "Fillet") +
        sketchData("Sketch", onXZ,
                   rectangleGeometry(0, 0, 40, 30) + lineGeometry(0, 0, 40, 30, true),
                   constraint(2, 0, 0) + constraint(6, 40, 0) + constraint(1, 0, 0, 2, 1, 1) +
                       constraint(8, 30, 1) + constraint(2, 0, 4)) +
        sweepData("Pad", "Sketch", 10, 0, false) +
        sketchData("Sketch001", placement(0, 0, 0), circleGeometry(20, -5, 4), constraint(11, 4, 0)) +
        sweepData("Pocket", "Sketch001", 5, 1, false) +
        objectData("Fillet", property("Label", "<String value=\"Fillet\"/>") +
                                 property("Base", "<LinkSub value=\"Pocket\" count=\"2\"><Sub value=\"Edge3\"/><Sub value=\"Edge7\"/></LinkSub>") +
                                 property("Radius", "<Float value=\"2\"/>") +
                                 property("Shape", "<Part file=\"Fillet.Shape.brp\"/>")) +
        sweepData("AfterTip", "Sketch", 99, 0, false) + "</ObjectData></Document>";
    writeFile(folder / "bracket.FCStd",
              makeZip({{"Document.xml", document}, {"Body.Shape.brp", kPlacedShape},
                       {"Pad.Shape.brp", kShape}, {"Pocket.Shape.brp", kShape},
                       {"Fillet.Shape.brp", kShape}, {"AfterTip.Shape.brp", kShape},
                       {"Sketch.Shape.brp", kShape}, {"Sketch001.Shape.brp", kShape}}));

    // A check that refuses the first idea for the pad (the flipped one), to
    // see the importer try the next.
    int asked = 0;
    const io::SolidCheck check = [&](const core::Document& part, const std::string& reference) {
        ++asked;
        CHECK(std::filesystem::exists(reference));
        const core::Feature& last = part.features().back();
        return !(last.type == core::FeatureType::Extrude && last.params.count("flip") != 0);
    };

    core::Document assembly;
    std::vector<std::string> warnings;
    std::string error;
    io::FreeCadImportStats stats;
    REQUIRE(io::importFreeCad((folder / "bracket.FCStd").generic_string(),
                              (folder / "bracket.ctrl3dasm").generic_string(), assembly, warnings,
                              error, check, &stats));
    CHECK(stats.components == 1);
    CHECK(stats.partsWithHistory == 1);
    CHECK(stats.featuresConverted == 3);
    CHECK(stats.featuresAsSolid == 0);
    CHECK(asked == 5);  // pad twice, pocket, fillet, and the finished body

    REQUIRE(assembly.components().size() == 1);
    const core::Component& component = assembly.components()[0];
    CHECK(component.name == "Bracket");
    CHECK(component.placement.m[3] == Approx(5.0));  // the body's placement stays on the component
    REQUIRE(component.path.size() > 7);
    CHECK(component.path.substr(component.path.size() - 7) == ".ctrl3d");
    // The check files are gone again.
    for (const auto& entry : std::filesystem::directory_iterator(folder / "bracket.parts")) {
        CHECK(entry.path().filename().string().rfind("_check_", 0) != 0);
    }

    core::Document part;
    REQUIRE(io::load(component.path, part, error));
    CHECK(part.name() == "Bracket");
    const auto& features = part.features();
    REQUIRE(features.size() == core::Document::kBaseFeatureCount + 5);
    const core::Feature& sketch = features[core::Document::kBaseFeatureCount];
    const core::Feature& pad = features[core::Document::kBaseFeatureCount + 1];
    const core::Feature& hole = features[core::Document::kBaseFeatureCount + 2];
    const core::Feature& pocket = features[core::Document::kBaseFeatureCount + 3];
    const core::Feature& fillet = features[core::Document::kBaseFeatureCount + 4];

    // The XZ sketch lands on our Top plane; FreeCAD's sketch Y is world Z,
    // which is minus our plane's y. The construction line is dropped.
    REQUIRE(sketch.sketch.has_value());
    CHECK(sketch.sketch->plane == core::SketchPlane::Top);
    CHECK(sketch.sketch->offset == Approx(0.0).margin(1e-9));
    REQUIRE(sketch.sketch->lines.size() == 4);
    CHECK(sketch.sketch->lines[0].b.x == Approx(40.0));
    CHECK(sketch.sketch->lines[1].b.y == Approx(-30.0));
    // Horizontal, the length of the first line and the height of the second;
    // the coincidence and the constraint on the construction line are left out.
    REQUIRE(sketch.sketch->constraints.size() == 3);
    CHECK(sketch.sketch->constraints[0].type == core::ConstraintType::Horizontal);
    CHECK(sketch.sketch->constraints[1].type == core::ConstraintType::Length);
    CHECK(sketch.sketch->constraints[1].value == Approx(40.0));
    CHECK(sketch.sketch->constraints[2].type == core::ConstraintType::DistanceY);
    CHECK(sketch.sketch->constraints[2].value == Approx(30.0));
    CHECK(core::measure(*sketch.sketch, sketch.sketch->constraints[2]) == Approx(30.0));

    CHECK(pad.type == core::FeatureType::Extrude);
    CHECK(pad.name == "Pad");
    CHECK(pad.params.at("depth") == Approx(10.0));
    CHECK(pad.params.count("flip") == 0);  // the second idea was taken
    CHECK(pad.params.at("sketch") == static_cast<double>(sketch.id));

    REQUIRE(hole.sketch.has_value());
    CHECK(hole.sketch->plane == core::SketchPlane::Front);
    REQUIRE(hole.sketch->circles.size() == 1);
    CHECK(hole.sketch->circles[0].center.y == Approx(-5.0));
    REQUIRE(hole.sketch->constraints.size() == 1);
    CHECK(hole.sketch->constraints[0].type == core::ConstraintType::Diameter);
    CHECK(hole.sketch->constraints[0].value == Approx(8.0));

    CHECK(pocket.type == core::FeatureType::Cut);
    CHECK(pocket.params.at("through") == 1.0);
    CHECK(fillet.type == core::FeatureType::Fillet);
    CHECK(fillet.params.at("radius") == Approx(2.0));
    CHECK(fillet.edges == std::vector<int>{2, 6});
    std::filesystem::remove_all(folder, ignored);
}

TEST_CASE("a feature that cannot be rebuilt becomes the solid the history starts from") {
    const std::filesystem::path folder =
        std::filesystem::temp_directory_path() / "ctrl3d_freecad_fold_test";
    std::error_code ignored;
    std::filesystem::remove_all(folder, ignored);
    std::filesystem::create_directories(folder);

    const std::string document =
        "<Document>" +
        objectList({{"PartDesign::Body", "Body"}, {"Sketcher::SketchObject", "Sketch"},
                    {"PartDesign::Pad", "Pad"}, {"PartDesign::Revolution", "Revolution"},
                    {"Sketcher::SketchObject", "Sketch001"}, {"PartDesign::Pocket", "Pocket"}}) +
        "<ObjectData>" + bodyData({"Sketch", "Pad", "Revolution", "Sketch001", "Pocket"}, "Pocket") +
        sketchData("Sketch", placement(0, 0, 0), rectangleGeometry(0, 0, 40, 30)) +
        sweepData("Pad", "Sketch", 10, 0, false) +
        objectData("Revolution", property("Label", "<String value=\"Revolution\"/>") +
                                     property("Shape", "<Part file=\"Revolution.Shape.brp\"/>")) +
        sketchData("Sketch001", placement(0, 0, 10), circleGeometry(20, 15, 4)) +
        sweepData("Pocket", "Sketch001", 5, 0, false) + "</ObjectData></Document>";
    writeFile(folder / "shaft.FCStd",
              makeZip({{"Document.xml", document}, {"Body.Shape.brp", kPlacedShape},
                       {"Pad.Shape.brp", kShape}, {"Revolution.Shape.brp", kPlacedShape},
                       {"Pocket.Shape.brp", kShape}}));

    const io::SolidCheck always = [](const core::Document&, const std::string&) { return true; };
    core::Document assembly;
    std::vector<std::string> warnings;
    std::string error;
    io::FreeCadImportStats stats;
    REQUIRE(io::importFreeCad((folder / "shaft.FCStd").generic_string(),
                              (folder / "shaft.ctrl3dasm").generic_string(), assembly, warnings, error,
                              always, &stats));
    CHECK(stats.partsWithHistory == 1);
    CHECK(stats.featuresConverted == 1);  // the pocket
    CHECK(stats.featuresAsSolid == 2);    // the pad and the revolution

    core::Document part;
    REQUIRE(io::load(assembly.components()[0].path, part, error));
    const auto& features = part.features();
    REQUIRE(features.size() == core::Document::kBaseFeatureCount + 3);
    const core::Feature& base = features[core::Document::kBaseFeatureCount];
    CHECK(base.type == core::FeatureType::Import);
    CHECK(base.name == "Revolution");
    // The base solid sits beside the part, without the placement FreeCAD wrote into it.
    REQUIRE(std::filesystem::exists(base.path));
    const std::string solid = readFile(base.path);
    CHECK(solid.substr(solid.size() - 5) == "+1 0\n");
    CHECK(features[core::Document::kBaseFeatureCount + 1].sketch->offset == Approx(10.0));
    CHECK(features[core::Document::kBaseFeatureCount + 2].type == core::FeatureType::Cut);
    CHECK(features[core::Document::kBaseFeatureCount + 2].params.at("depth") == Approx(5.0));

    // Without a check nothing is converted: the body comes in as a solid.
    REQUIRE(io::importFreeCad((folder / "shaft.FCStd").generic_string(),
                              (folder / "plain.ctrl3dasm").generic_string(), assembly, warnings, error));
    const std::string& path = assembly.components()[0].path;
    CHECK(path.substr(path.size() - 5) == ".brep");
    // And a check that never agrees gives the same.
    const io::SolidCheck never = [](const core::Document&, const std::string&) { return false; };
    REQUIRE(io::importFreeCad((folder / "shaft.FCStd").generic_string(),
                              (folder / "never.ctrl3dasm").generic_string(), assembly, warnings, error,
                              never, &stats));
    CHECK(stats.partsWithHistory == 0);
    CHECK(assembly.components()[0].path.substr(assembly.components()[0].path.size() - 5) == ".brep");
    std::filesystem::remove_all(folder, ignored);
}

TEST_CASE("an imported body rebuilds into the same solid with the real kernel") {
    const auto kernel = geom::createKernel();
    if (!kernel->isExact()) {
        return;  // needs solid modelling
    }
    const std::filesystem::path folder =
        std::filesystem::temp_directory_path() / "ctrl3d_freecad_exact_test";
    std::error_code ignored;
    std::filesystem::remove_all(folder, ignored);
    std::filesystem::create_directories(folder);
    const double pi = 3.14159265358979323846;

    // The reference shapes, made the way FreeCAD would have: a 40 x 30 plate
    // padded 10 up from the XY plane, then a hole of radius 5 pocketed 4 deep
    // from its top face.
    core::Document reference;
    core::Feature plate;
    plate.type = core::FeatureType::Sketch;
    plate.sketch = core::Sketch{};
    plate.sketch->lines = {{{0, 0}, {40, 0}}, {{40, 0}, {40, 30}}, {{40, 30}, {0, 30}}, {{0, 30}, {0, 0}}};
    const core::FeatureId plateId = reference.addFeature(plate);
    reference.addFeature(core::FeatureType::Extrude, "",
                         {{"sketch", static_cast<double>(plateId)}, {"depth", 10.0}});
    const geom::Shape padded = geom::buildModel(*kernel, reference).shape;
    core::Feature hole;
    hole.type = core::FeatureType::Sketch;
    hole.sketch = core::Sketch{};
    hole.sketch->offset = 10.0;
    hole.sketch->circles = {{{20, 15}, 5}};
    const core::FeatureId holeId = reference.addFeature(hole);
    reference.addFeature(core::FeatureType::Cut, "",
                         {{"sketch", static_cast<double>(holeId)}, {"depth", 4.0}});
    const geom::Shape pocketed = geom::buildModel(*kernel, reference).shape;
    REQUIRE_FALSE(padded.isNull());
    REQUIRE_FALSE(pocketed.isNull());
    REQUIRE(kernel->exportBrep(padded, (folder / "pad.brep").generic_string()));
    REQUIRE(kernel->exportBrep(pocketed, (folder / "pocket.brep").generic_string()));
    const std::string padShape = readFile(folder / "pad.brep");
    const std::string pocketShape = readFile(folder / "pocket.brep");

    const io::SolidCheck check = [&](const core::Document& part, const std::string& brep) {
        return geom::sameSolid(*kernel, part, brep);
    };
    // Once described the way FreeCAD does, and once with both directions
    // stated the wrong way round: the check must still find the right ones.
    for (const bool wrongWay : {false, true}) {
        const std::string document =
            "<Document>" +
            objectList({{"PartDesign::Body", "Body"}, {"Sketcher::SketchObject", "Sketch"},
                        {"PartDesign::Pad", "Pad"}, {"Sketcher::SketchObject", "Sketch001"},
                        {"PartDesign::Pocket", "Pocket"}}) +
            "<ObjectData>" + bodyData({"Sketch", "Pad", "Sketch001", "Pocket"}, "Pocket") +
            sketchData("Sketch", placement(0, 0, 0), rectangleGeometry(0, 0, 40, 30)) +
            sweepData("Pad", "Sketch", 10, 0, wrongWay) +
            sketchData("Sketch001", placement(0, 0, 10), circleGeometry(20, 15, 5)) +
            sweepData("Pocket", "Sketch001", 4, 0, wrongWay) + "</ObjectData></Document>";
        const std::string name = wrongWay ? "wrong" : "right";
        writeFile(folder / (name + ".FCStd"),
                  makeZip({{"Document.xml", document}, {"Body.Shape.brp", pocketShape},
                           {"Pad.Shape.brp", padShape}, {"Pocket.Shape.brp", pocketShape}}));

        core::Document assembly;
        std::vector<std::string> warnings;
        std::string error;
        io::FreeCadImportStats stats;
        REQUIRE(io::importFreeCad((folder / (name + ".FCStd")).generic_string(),
                                  (folder / (name + ".ctrl3dasm")).generic_string(), assembly,
                                  warnings, error, check, &stats));
        INFO("described the wrong way round: " << wrongWay);
        CHECK(stats.partsWithHistory == 1);
        CHECK(stats.featuresConverted == 2);
        CHECK(stats.featuresAsSolid == 0);

        core::Document part;
        REQUIRE(io::load(assembly.components()[0].path, part, error));
        REQUIRE(lastOfType(part, core::FeatureType::Extrude) != nullptr);
        REQUIRE(lastOfType(part, core::FeatureType::Cut) != nullptr);
        const geom::BuildResult rebuilt = geom::buildModel(*kernel, part);
        REQUIRE(rebuilt.errors.empty());
        CHECK(kernel->volume(rebuilt.shape) == Approx(40.0 * 30.0 * 10.0 - pi * 25.0 * 4.0).epsilon(1e-6));
    }
    std::filesystem::remove_all(folder, ignored);
}

TEST_CASE("revolutions and grooves come in as revolve features") {
    const std::filesystem::path folder =
        std::filesystem::temp_directory_path() / "ctrl3d_freecad_revolve_test";
    std::error_code ignored;
    std::filesystem::remove_all(folder, ignored);
    std::filesystem::create_directories(folder);

    const auto turnData = [](const std::string& name, const std::string& sketch,
                             const std::string& axisObject, const std::string& axisSub, double angle) {
        return objectData(name, property("Label", "<String value=\"" + name + "\"/>") +
                                    property("Profile", "<LinkSub value=\"" + sketch + "\" count=\"1\"><Sub value=\"\"/></LinkSub>") +
                                    property("ReferenceAxis", "<LinkSub value=\"" + axisObject + "\" count=\"1\"><Sub value=\"" + axisSub + "\"/></LinkSub>") +
                                    property("Angle", "<Float value=\"" + std::to_string(angle) + "\"/>") +
                                    property("Midplane", "<Bool value=\"false\"/>") +
                                    property("Reversed", "<Bool value=\"false\"/>") +
                                    property("Shape", "<Part file=\"" + name + ".Shape.brp\"/>"));
    };
    const std::string document =
        "<Document>" +
        objectList({{"PartDesign::Body", "Body"}, {"Sketcher::SketchObject", "Sketch"},
                    {"PartDesign::Revolution", "Revolution"},
                    {"Sketcher::SketchObject", "Sketch001"}, {"PartDesign::Groove", "Groove"}}) +
        "<ObjectData>" + bodyData({"Sketch", "Revolution", "Sketch001", "Groove"}, "Groove") +
        sketchData("Sketch", placement(0, 0, 0), rectangleGeometry(10, 0, 20, 30)) +
        turnData("Revolution", "Sketch", "Sketch", "V_Axis", 360) +
        sketchData("Sketch001", placement(0, 0, 0),
                   rectangleGeometry(18, 10, 20, 14) + lineGeometry(0, 5, 0, 25, true)) +
        turnData("Groove", "Sketch001", "Sketch001", "Axis0", 90) + "</ObjectData></Document>";
    writeFile(folder / "shaft.FCStd",
              makeZip({{"Document.xml", document}, {"Body.Shape.brp", kShape},
                       {"Revolution.Shape.brp", kShape}, {"Groove.Shape.brp", kShape}}));

    const io::SolidCheck always = [](const core::Document&, const std::string&) { return true; };
    core::Document assembly;
    std::vector<std::string> warnings;
    std::string error;
    io::FreeCadImportStats stats;
    REQUIRE(io::importFreeCad((folder / "shaft.FCStd").generic_string(),
                              (folder / "shaft.ctrl3dasm").generic_string(), assembly, warnings, error,
                              always, &stats));
    CHECK(stats.featuresConverted == 2);
    CHECK(stats.featuresAsSolid == 0);

    core::Document part;
    REQUIRE(io::load(assembly.components()[0].path, part, error));
    const auto& features = part.features();
    REQUIRE(features.size() == core::Document::kBaseFeatureCount + 4);
    const core::Feature& revolution = features[core::Document::kBaseFeatureCount + 1];
    CHECK(revolution.type == core::FeatureType::Revolve);
    CHECK(revolution.params.at("angle") == Approx(360.0));
    CHECK(revolution.params.at("axisX") == Approx(0.0));
    CHECK(revolution.params.at("axisDirX") == Approx(0.0));
    CHECK(revolution.params.at("axisDirY") == Approx(1.0));
    CHECK(revolution.params.count("cut") == 0);
    const core::Feature& groove = features[core::Document::kBaseFeatureCount + 3];
    CHECK(groove.type == core::FeatureType::Revolve);
    CHECK(groove.params.at("cut") == Approx(1.0));
    CHECK(groove.params.at("angle") == Approx(90.0));
    // The axis is the construction line, which is not part of the profile.
    CHECK(groove.params.at("axisY") == Approx(5.0));
    CHECK(groove.params.at("axisDirY") == Approx(20.0));
    CHECK(features[core::Document::kBaseFeatureCount + 2].sketch->lines.size() == 4);
    std::filesystem::remove_all(folder, ignored);
}

TEST_CASE("patterns and mirrors come in with the features they repeat") {
    const std::filesystem::path folder =
        std::filesystem::temp_directory_path() / "ctrl3d_freecad_pattern_test";
    std::error_code ignored;
    std::filesystem::remove_all(folder, ignored);
    std::filesystem::create_directories(folder);

    const auto repeatData = [](const std::string& name, const std::string& original,
                               const std::string& link, const std::string& target,
                               const std::string& sub, const std::string& more) {
        return objectData(name, property("Label", "<String value=\"" + name + "\"/>") +
                                    property("Originals", "<LinkList count=\"1\"><Link value=\"" + original + "\"/></LinkList>") +
                                    property(link, "<LinkSub value=\"" + target + "\" count=\"1\"><Sub value=\"" + sub + "\"/></LinkSub>") +
                                    more + property("Shape", "<Part file=\"" + name + ".Shape.brp\"/>"));
    };
    const std::string document =
        "<Document>" +
        objectList({{"PartDesign::Body", "Body"}, {"Sketcher::SketchObject", "Sketch"},
                    {"PartDesign::Pad", "Pad"}, {"Sketcher::SketchObject", "Sketch001"},
                    {"PartDesign::Pocket", "Pocket"}, {"PartDesign::LinearPattern", "Row"},
                    {"PartDesign::PolarPattern", "Ring"}, {"PartDesign::Mirrored", "Mirrored"}}) +
        "<ObjectData>" +
        bodyData({"Sketch", "Pad", "Sketch001", "Pocket", "Row", "Ring", "Mirrored"}, "Mirrored") +
        sketchData("Sketch", placement(0, 0, 0), rectangleGeometry(0, 0, 100, 60)) +
        sweepData("Pad", "Sketch", 10, 0, false) +
        sketchData("Sketch001", placement(5, 0, 10), circleGeometry(10, 10, 3)) +
        sweepData("Pocket", "Sketch001", 5, 1, false) +
        repeatData("Row", "Pocket", "Direction", "Sketch001", "H_Axis",
                   property("Length", "<Float value=\"40\"/>") +
                       property("Occurrences", "<Integer value=\"3\"/>") +
                       property("Reversed", "<Bool value=\"false\"/>")) +
        repeatData("Ring", "Row", "Axis", "Sketch001", "N_Axis",
                   property("Angle", "<Float value=\"360\"/>") +
                       property("Occurrences", "<Integer value=\"4\"/>") +
                       property("Reversed", "<Bool value=\"true\"/>")) +
        repeatData("Mirrored", "Pocket", "MirrorPlane", "YZ_Plane001", "", "") +
        "</ObjectData></Document>";
    writeFile(folder / "plate.FCStd",
              makeZip({{"Document.xml", document}, {"Body.Shape.brp", kShape},
                       {"Pad.Shape.brp", kShape}, {"Pocket.Shape.brp", kShape},
                       {"Row.Shape.brp", kShape}, {"Ring.Shape.brp", kShape},
                       {"Mirrored.Shape.brp", kShape}}));

    const io::SolidCheck always = [](const core::Document&, const std::string&) { return true; };
    core::Document assembly;
    std::vector<std::string> warnings;
    std::string error;
    io::FreeCadImportStats stats;
    REQUIRE(io::importFreeCad((folder / "plate.FCStd").generic_string(),
                              (folder / "plate.ctrl3dasm").generic_string(), assembly, warnings, error,
                              always, &stats));
    CHECK(stats.featuresConverted == 5);
    CHECK(stats.featuresAsSolid == 0);

    core::Document part;
    REQUIRE(io::load(assembly.components()[0].path, part, error));
    const auto& features = part.features();
    REQUIRE(features.size() == core::Document::kBaseFeatureCount + 7);
    const core::Feature& pocket = features[core::Document::kBaseFeatureCount + 3];
    const core::Feature& row = features[core::Document::kBaseFeatureCount + 4];
    const core::Feature& ring = features[core::Document::kBaseFeatureCount + 5];
    const core::Feature& mirrored = features[core::Document::kBaseFeatureCount + 6];
    REQUIRE(pocket.type == core::FeatureType::Cut);
    CHECK(row.type == core::FeatureType::LinearPattern);
    CHECK(row.sources == std::vector<core::FeatureId>{pocket.id});
    CHECK(row.params.at("count") == Approx(3.0));
    CHECK(row.params.at("spacing") == Approx(20.0));  // 40 mm over three instances
    CHECK(row.params.at("dirX") == Approx(1.0));
    CHECK(ring.type == core::FeatureType::CircularPattern);
    CHECK(ring.sources == std::vector<core::FeatureId>{row.id});
    CHECK(ring.params.at("angle") == Approx(-360.0));  // reversed
    CHECK(ring.params.at("pointX") == Approx(5.0));    // through the sketch's origin
    CHECK(ring.params.at("pointZ") == Approx(10.0));
    CHECK(ring.params.at("dirZ") == Approx(1.0));
    CHECK(mirrored.type == core::FeatureType::Mirror);
    CHECK(mirrored.sources == std::vector<core::FeatureId>{pocket.id});
    CHECK(mirrored.params.at("dirX") == Approx(1.0));
    CHECK(mirrored.params.at("pointX") == Approx(0.0));
    std::filesystem::remove_all(folder, ignored);
}

TEST_CASE("a sketch on a slanted plane comes in on a plane of its own") {
    const std::filesystem::path folder =
        std::filesystem::temp_directory_path() / "ctrl3d_freecad_slant_test";
    std::error_code ignored;
    std::filesystem::remove_all(folder, ignored);
    std::filesystem::create_directories(folder);

    // The sketch is turned 45 degrees about Y and sits at (5, 0, 10).
    const std::string document =
        "<Document>" +
        objectList({{"PartDesign::Body", "Body"}, {"Sketcher::SketchObject", "Sketch"},
                    {"PartDesign::Pad", "Pad"}}) +
        "<ObjectData>" + bodyData({"Sketch", "Pad"}, "Pad") +
        sketchData("Sketch",
                   "<PropertyPlacement Px=\"5\" Py=\"0\" Pz=\"10\" Q0=\"0\" Q1=\"0.3826834324\" "
                   "Q2=\"0\" Q3=\"0.9238795325\" A=\"0\" Ox=\"0\" Oy=\"0\" Oz=\"1\"/>",
                   rectangleGeometry(0, 0, 40, 30)) +
        sweepData("Pad", "Sketch", 10, 0, false) + "</ObjectData></Document>";
    writeFile(folder / "wedge.FCStd",
              makeZip({{"Document.xml", document}, {"Body.Shape.brp", kShape},
                       {"Pad.Shape.brp", kShape}}));

    const io::SolidCheck always = [](const core::Document&, const std::string&) { return true; };
    core::Document assembly;
    std::vector<std::string> warnings;
    std::string error;
    io::FreeCadImportStats stats;
    REQUIRE(io::importFreeCad((folder / "wedge.FCStd").generic_string(),
                              (folder / "wedge.ctrl3dasm").generic_string(), assembly, warnings, error,
                              always, &stats));
    CHECK(stats.featuresConverted == 1);
    core::Document part;
    REQUIRE(io::load(assembly.components()[0].path, part, error));
    const core::Feature& sketch = part.features()[core::Document::kBaseFeatureCount];
    REQUIRE(sketch.sketch);
    REQUIRE(sketch.sketch->frame);
    const double s = std::sqrt(0.5);
    CHECK(sketch.sketch->frame->origin[0] == Approx(5.0));
    CHECK(sketch.sketch->frame->origin[2] == Approx(10.0));
    CHECK(sketch.sketch->frame->normal[0] == Approx(s).margin(1e-6));
    CHECK(sketch.sketch->frame->normal[2] == Approx(s).margin(1e-6));
    // The geometry keeps FreeCAD's own sketch coordinates.
    REQUIRE(sketch.sketch->lines.size() == 4);
    CHECK(sketch.sketch->lines[0].b.x == Approx(40.0));
    CHECK(sketch.sketch->lines[1].b.y == Approx(30.0));
    const core::Feature& pad = part.features()[core::Document::kBaseFeatureCount + 1];
    CHECK(pad.type == core::FeatureType::Extrude);
    CHECK(pad.params.count("flip") == 0);  // along the sketch normal, as in FreeCAD
    std::filesystem::remove_all(folder, ignored);
}

TEST_CASE("the colour of a FreeCAD 1.0 object is read from its appearance file") {
    const std::filesystem::path folder =
        std::filesystem::temp_directory_path() / "ctrl3d_freecad_colour_test";
    std::error_code ignored;
    std::filesystem::remove_all(folder, ignored);
    std::filesystem::create_directories(folder);

    const std::string document =
        "<Document>" + objectList({{"Part::Feature", "Green"}, {"Part::Feature", "Plain"}}) +
        "<ObjectData>" +
        objectData("Green", property("Shape", "<Part file=\"Green.Shape.brp\"/>")) +
        objectData("Plain", property("Shape", "<Part file=\"Plain.Shape.brp\"/>")) +
        "</ObjectData></Document>";
    const auto view = [](const std::string& name, const std::string& file) {
        return "<ViewProvider name=\"" + name + "\" expanded=\"0\"><Properties>" +
               property("Visibility", "<Bool value=\"true\"/>") +
               property("ShapeAppearance", "<MaterialList file=\"" + file + "\" version=\"3\"/>") +
               "</Properties></ViewProvider>\n";
    };
    const std::string gui = "<Document SchemaVersion=\"1\"><ViewProviderData Count=\"2\">\n" +
                            view("Green", "ShapeAppearance") + view("Plain", "ShapeAppearance1") +
                            "</ViewProviderData></Document>\n";
    // One material: count, then ambient, diffuse, specular and emissive as
    // packed red-green-blue-alpha stored low byte first, shininess, transparency.
    const auto material = [](unsigned char r, unsigned char g, unsigned char b) {
        std::string bytes;
        bytes += std::string("\x01\x00\x00\x00", 4);
        bytes += std::string("\xFF\x55\x55\x55", 4);                            // ambient
        bytes += std::string{static_cast<char>(0xFF), static_cast<char>(b), static_cast<char>(g),
                             static_cast<char>(r)};                             // diffuse
        bytes += std::string(8, '\0');                                          // specular, emissive
        bytes += std::string(8, '\0');                                          // two floats
        bytes += std::string(12, '\0');                                         // three empty strings
        return bytes;
    };
    writeFile(folder / "new.FCStd",
              makeZip({{"Document.xml", document},
                       {"GuiDocument.xml", gui},
                       {"Green.Shape.brp", kShape},
                       {"Plain.Shape.brp", kShape},
                       {"ShapeAppearance", material(0x10, 0xA0, 0x30)},
                       {"ShapeAppearance1", material(0xCC, 0xCC, 0xCC)}}));

    core::Document assembly;
    std::vector<std::string> warnings;
    std::string error;
    REQUIRE(io::importFreeCad((folder / "new.FCStd").generic_string(),
                              (folder / "new.ctrl3dasm").generic_string(), assembly, warnings, error));
    REQUIRE(assembly.components().size() == 2);
    CHECK(assembly.components()[0].color == 0xFF10A030);
    CHECK(assembly.components()[1].color == 0);  // FreeCAD's default grey
    std::filesystem::remove_all(folder, ignored);
}

// A plate with a row of pockets, each a feature of its own: the import must
// keep every one, and the time it takes must grow with their number, not
// with its square.
TEST_CASE("a body with many features comes in feature by feature") {
    const auto kernel = geom::createKernel();
    if (!kernel->isExact()) {
        return;  // needs solid modelling
    }
    const std::filesystem::path folder =
        std::filesystem::temp_directory_path() / "ctrl3d_freecad_many_test";
    std::error_code ignored;
    std::filesystem::remove_all(folder, ignored);
    std::filesystem::create_directories(folder);
    const char* asked = std::getenv("CTRL3D_IMPORT_POCKETS");
    const int pockets = asked != nullptr ? std::atoi(asked) : 12;
    const double length = 12.0 * pockets + 8.0;

    core::Document reference;
    core::Feature plate;
    plate.type = core::FeatureType::Sketch;
    plate.sketch = core::Sketch{};
    plate.sketch->lines = {{{0, 0}, {length, 0}}, {{length, 0}, {length, 30}}, {{length, 30}, {0, 30}}, {{0, 30}, {0, 0}}};
    const core::FeatureId plateId = reference.addFeature(plate);
    reference.addFeature(core::FeatureType::Extrude, "", {{"sketch", static_cast<double>(plateId)}, {"depth", 10.0}});

    std::vector<std::string> names = {"Sketch", "Pad"};
    std::vector<std::pair<std::string, std::string>> files;
    std::string objects = "<Objects Count=\"1\"><Object type=\"PartDesign::Body\" name=\"Body\"/>"
                          "<Object type=\"Sketcher::SketchObject\" name=\"Sketch\"/>"
                          "<Object type=\"PartDesign::Pad\" name=\"Pad\"/>";
    std::string data = sketchData("Sketch", placement(0, 0, 0), rectangleGeometry(0, 0, length, 30)) +
                       sweepData("Pad", "Sketch", 10, 0, false);
    const auto store = [&](const std::string& name) {
        const geom::Shape shape = geom::buildModel(*kernel, reference).shape;
        REQUIRE_FALSE(shape.isNull());
        REQUIRE(kernel->exportBrep(shape, (folder / "step.brep").generic_string()));
        files.push_back({name + ".Shape.brp", readFile(folder / "step.brep")});
    };
    store("Pad");
    for (int i = 0; i < pockets; ++i) {
        const double x = 10.0 + 12.0 * i;
        core::Feature hole;
        hole.type = core::FeatureType::Sketch;
        hole.sketch = core::Sketch{};
        hole.sketch->offset = 10.0;
        hole.sketch->circles = {{{x, 15}, 4}};
        const core::FeatureId holeId = reference.addFeature(hole);
        reference.addFeature(core::FeatureType::Cut, "", {{"sketch", static_cast<double>(holeId)}, {"depth", 4.0}});
        const std::string sketch = "Sketch" + std::to_string(i + 1), pocket = "Pocket" + std::to_string(i + 1);
        objects += "<Object type=\"Sketcher::SketchObject\" name=\"" + sketch + "\"/>"
                   "<Object type=\"PartDesign::Pocket\" name=\"" + pocket + "\"/>";
        data += sketchData(sketch, placement(0, 0, 10), circleGeometry(x, 15, 4)) + sweepData(pocket, sketch, 4, 0, false);
        names.push_back(sketch);
        names.push_back(pocket);
        store(pocket);
    }
    files.push_back({"Body.Shape.brp", files.back().second});
    std::string members = "<LinkList count=\"" + std::to_string(names.size()) + "\">";
    for (const std::string& name : names) {
        members += "<Link value=\"" + name + "\"/>";
    }
    members += "</LinkList>";
    const std::string body =
        objectData("Body", property("Label", "<String value=\"Rail\"/>") + property("Placement", placement(0, 0, 0)) +
                               property("Shape", "<Part file=\"Body.Shape.brp\"/>") + property("Group", members) +
                               property("Tip", "<Link value=\"" + names.back() + "\"/>"));
    files.insert(files.begin(), {"Document.xml", "<Document>" + objects + "</Objects><ObjectData>" + body + data + "</ObjectData></Document>"});
    writeFile(folder / "rail.FCStd", makeZip(files));

    int checks = 0;
    const io::SolidCheck check = [&](const core::Document& part, const std::string& brep) {
        ++checks;
        return geom::sameSolid(*kernel, part, brep);
    };
    core::Document assembly;
    std::vector<std::string> warnings;
    std::string error;
    io::FreeCadImportStats stats;
    const auto started = std::chrono::steady_clock::now();
    REQUIRE(io::importFreeCad((folder / "rail.FCStd").generic_string(), (folder / "rail.ctrl3dasm").generic_string(),
                              assembly, warnings, error, check, &stats));
    const double seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
    WARN("imported " << pockets << " pockets in " << seconds << " s with " << checks << " checks");
    CHECK(stats.partsWithHistory == 1);
    CHECK(stats.featuresConverted == pockets + 1);
    CHECK(stats.featuresAsSolid == 0);

    core::Document part;
    REQUIRE(io::load(assembly.components()[0].path, part, error));
    const geom::BuildResult rebuilt = geom::buildModel(*kernel, part);
    REQUIRE(rebuilt.errors.empty());
    const double pi = 3.14159265358979323846;
    CHECK(kernel->volume(rebuilt.shape) == Approx(length * 30.0 * 10.0 - pockets * pi * 16.0 * 4.0).epsilon(1e-6));
    // Nothing of the checking is left behind in the parts folder.
    for (const auto& entry : std::filesystem::directory_iterator(folder / "rail.parts")) {
        CHECK(entry.path().filename().string().rfind("_check_", 0) != 0);
    }
    std::filesystem::remove_all(folder, ignored);
}
