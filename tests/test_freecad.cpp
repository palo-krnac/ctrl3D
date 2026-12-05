#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cstdint>
#include <filesystem>
#include <fstream>
#include <string>
#include <utility>
#include <vector>

#include "../io/src/Zip.h"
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
