#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <map>
#include <memory>

#include "ctrl3d/core/Document.h"
#include "ctrl3d/core/History.h"
#include "ctrl3d/geom/AssemblyModel.h"
#include "ctrl3d/io/DocumentFile.h"

using namespace ctrl3d;
using namespace ctrl3d::core;
using Catch::Approx;

namespace {

// A kernel that turns every extrude into one triangle at the origin, so the
// assembly logic can be tested without real solid modelling.
class TriangleKernel final : public geom::Kernel {
public:
    std::string name() const override { return "triangle"; }
    bool isExact() const override { return false; }
    geom::Shape makeBox(double, double, double) override { return triangle(); }
    geom::Shape extrude(const std::vector<Profile>&, SketchPlane, double, double) override {
        return triangle();
    }
    geom::Shape fuse(const geom::Shape& a, const geom::Shape& b) override { return a.isNull() ? b : a; }
    geom::Shape cut(const geom::Shape& a, const geom::Shape&) override { return a; }
    geom::Shape fillet(const geom::Shape& s, const std::vector<int>&, double) override { return s; }
    geom::Shape chamfer(const geom::Shape& s, const std::vector<int>&, double) override { return s; }
    double volume(const geom::Shape& s) override { return s.isNull() ? 0.0 : 1000.0; }
    geom::ShapeProperties properties(const geom::Shape& s) override {
        geom::ShapeProperties result;
        result.volume = volume(s);
        return result;
    }
    geom::Mesh tessellate(const geom::Shape& s, const geom::MeshQuality&) override {
        return s.isNull() ? geom::Mesh{} : *std::static_pointer_cast<geom::Mesh>(s.impl());
    }
    bool exportStep(const geom::Shape&, const std::string&) override { return false; }
    geom::Shape importStep(const std::string&) override { return triangle(); }
    geom::Shape importBrep(const std::string&) override { return triangle(); }
    bool exportBrep(const geom::Shape&, const std::string&) override { return false; }

private:
    static geom::Shape triangle() {
        auto mesh = std::make_shared<geom::Mesh>();
        mesh->positions = {0, 0, 0, 10, 0, 0, 0, 10, 0};
        mesh->indices = {0, 1, 2};
        mesh->triangleFace = {0};
        mesh->edges = {{0, 0, 0, 10, 0, 0}};
        return geom::Shape(mesh);
    }
};

// A part with one extruded rectangle.
Document simplePart(const std::string& material = {}) {
    Document part;
    Feature sketch;
    sketch.type = FeatureType::Sketch;
    sketch.sketch = Sketch{};
    sketch.sketch->lines = {{{0, 0}, {10, 0}}, {{10, 0}, {10, 10}}, {{10, 10}, {0, 10}}, {{0, 10}, {0, 0}}};
    const FeatureId id = part.addFeature(sketch);
    part.addFeature(FeatureType::Extrude, "", {{"sketch", static_cast<double>(id)}, {"depth", 5.0}});
    if (!material.empty()) {
        Appearance look;
        look.material = material;
        part.setAppearance(look);
    }
    return part;
}

Component componentAt(const std::string& path, double x, double y, double z) {
    Component component;
    component.path = path;
    component.placement = Transform::translation(x, y, z);
    return component;
}

}  // namespace

TEST_CASE("placements compose, rotate and invert") {
    const double quarter = std::acos(-1.0) / 2.0;
    const Transform turn = Transform::rotation(0, 0, 2, quarter);  // about Z, axis not unit length
    auto p = turn.apply({1, 0, 0});
    CHECK(p[0] == Approx(0.0).margin(1e-12));
    CHECK(p[1] == Approx(1.0));

    // Move first, then turn.
    const Transform both = turn * Transform::translation(1, 0, 0);
    p = both.apply({0, 0, 0});
    CHECK(p[0] == Approx(0.0).margin(1e-12));
    CHECK(p[1] == Approx(1.0));

    const Transform back = both.inverse() * both;
    for (std::size_t i = 0; i < 12; ++i) {
        CHECK(back.m[i] == Approx(Transform{}.m[i]).margin(1e-12));
    }
}

TEST_CASE("components are named after their file, numbered per instance") {
    Document assembly(DocumentType::Assembly, "Assembly1");
    const ComponentId first = assembly.addComponent(componentAt("/parts/bracket.ctrl3d", 0, 0, 0));
    const ComponentId second = assembly.addComponent(componentAt("/parts/bracket.ctrl3d", 50, 0, 0));
    const ComponentId third = assembly.addComponent(componentAt("C:\\parts\\motor.step", 0, 0, 0));
    CHECK(assembly.findComponent(first)->name == "bracket<1>");
    CHECK(assembly.findComponent(second)->name == "bracket<2>");
    CHECK(assembly.findComponent(third)->name == "motor<1>");
    CHECK(componentKind("a/b.CTRL3D") == ComponentKind::Part);
    CHECK(componentKind("sub.ctrl3dasm") == ComponentKind::Assembly);
    CHECK(componentKind("x.brp") == ComponentKind::Solid);
    CHECK(componentKind("notes.txt") == ComponentKind::Unknown);
}

TEST_CASE("inserting, moving and removing a component can be undone") {
    Document assembly(DocumentType::Assembly, "Assembly1");
    History history;
    auto add = std::make_unique<AddComponentCommand>(componentAt("/p/a.ctrl3d", 0, 0, 0));
    AddComponentCommand* added = add.get();
    REQUIRE(history.execute(assembly, std::move(add)));
    const ComponentId id = added->id();
    REQUIRE(assembly.components().size() == 1);

    Component moved = *assembly.findComponent(id);
    moved.placement = Transform::translation(5, 6, 7);
    REQUIRE(history.execute(assembly, std::make_unique<SetComponentCommand>(id, moved)));
    CHECK(assembly.findComponent(id)->placement.m[3] == 5.0);
    history.undo(assembly);
    CHECK(assembly.findComponent(id)->placement.m[3] == 0.0);
    history.redo(assembly);

    REQUIRE(history.execute(assembly, std::make_unique<RemoveComponentCommand>(id)));
    CHECK(assembly.components().empty());
    history.undo(assembly);
    REQUIRE(assembly.findComponent(id) != nullptr);
    CHECK(assembly.findComponent(id)->placement.m[7] == 6.0);

    // Undo everything, then redo the insert: the same id comes back.
    history.undo(assembly);
    history.undo(assembly);
    CHECK(assembly.components().empty());
    history.redo(assembly);
    REQUIRE(assembly.findComponent(id) != nullptr);
    CHECK_FALSE(history.execute(assembly, std::make_unique<AddComponentCommand>(Component{})));
}

TEST_CASE("an assembly places every instance of a part and loads the file once") {
    TriangleKernel kernel;
    int loads = 0;
    geom::AssemblyBuilder builder(kernel, [&](const std::string& path, Document& out, std::string& error) {
        ++loads;
        if (path.find("missing") != std::string::npos) {
            error = "no such file";
            return false;
        }
        out = simplePart(path.find("steel") != std::string::npos ? "steel" : "");
        return true;
    });

    Document assembly(DocumentType::Assembly, "Assembly1");
    const ComponentId a = assembly.addComponent(componentAt("/p/plate.ctrl3d", 0, 0, 0));
    const ComponentId b = assembly.addComponent(componentAt("/p/plate.ctrl3d", 100, 0, 0));
    Component red = componentAt("/p/steel-pin.ctrl3d", 0, 0, 50);
    red.color = 0xFFFF0000;
    const ComponentId c = assembly.addComponent(red);
    Component hidden = componentAt("/p/plate.ctrl3d", 0, 0, 200);
    hidden.hidden = true;
    assembly.addComponent(hidden);

    geom::AssemblyResult result = builder.build(assembly);
    CHECK(result.errors.empty());
    CHECK(loads == 2);  // two files, however many instances
    REQUIRE(result.mesh.indices.size() == 9);  // three visible triangles
    REQUIRE(result.faceComponent.size() == 3);
    CHECK(result.faceComponent[0] == a);
    CHECK(result.faceComponent[1] == b);
    CHECK(result.faceComponent[2] == c);
    // The second instance is 100 mm along X, the third 50 mm up.
    CHECK(result.mesh.positions[9] == Approx(100.0));
    CHECK(result.mesh.positions[12] == Approx(110.0));
    CHECK(result.mesh.positions[20] == Approx(50.0));
    CHECK(result.mesh.indices[3] == 3);
    CHECK(result.mesh.triangleFace[2] == 2);
    // Colours: none, none, the component's red over the steel of the part.
    REQUIRE(result.mesh.faceColor.size() == 3);
    CHECK(result.mesh.faceColor[0] == 0);
    CHECK(result.mesh.faceColor[2] == 0xFFFF0000);
    CHECK(result.mesh.edges.size() == 3);
    CHECK(result.mesh.edges[1][0] == Approx(100.0));
    // Volume counts the hidden one too; only the steel part has a mass.
    CHECK(result.volume == Approx(4000.0));
    CHECK(result.massGrams == Approx(7.85));

    builder.build(assembly);
    CHECK(loads == 2);  // still cached

    assembly.addComponent(componentAt("/p/missing.ctrl3d", 0, 0, 0));
    result = builder.build(assembly);
    REQUIRE(result.errors.size() == 1);
    CHECK(result.errors[0].find("no such file") != std::string::npos);
    CHECK(result.mesh.indices.size() == 9);
}

TEST_CASE("a sub-assembly is placed as a whole and an assembly inside itself is refused") {
    TriangleKernel kernel;
    geom::AssemblyBuilder builder(kernel, [&](const std::string& path, Document& out, std::string&) {
        if (componentKind(path) == ComponentKind::Assembly) {
            Document nested(DocumentType::Assembly, "Sub");
            if (path.find("loop") != std::string::npos) {
                nested.addComponent(componentAt(path, 1, 0, 0));  // contains itself
            } else {
                nested.addComponent(componentAt("/p/plate.ctrl3d", 0, 0, 0));
                nested.addComponent(componentAt("/p/plate.ctrl3d", 0, 30, 0));
            }
            out = nested;
        } else {
            out = simplePart();
        }
        return true;
    });

    Document assembly(DocumentType::Assembly, "Top");
    const ComponentId sub = assembly.addComponent(componentAt("/p/sub.ctrl3dasm", 0, 0, 500));
    geom::AssemblyResult result = builder.build(assembly);
    CHECK(result.errors.empty());
    REQUIRE(result.mesh.indices.size() == 6);
    // Both triangles of the sub-assembly belong to the one top-level component.
    REQUIRE(result.faceComponent.size() == 2);
    CHECK(result.faceComponent[0] == sub);
    CHECK(result.faceComponent[1] == sub);
    CHECK(result.mesh.positions[2] == Approx(500.0));
    CHECK(result.mesh.positions[10] == Approx(30.0));
    CHECK(result.mesh.positions[11] == Approx(500.0));

    Document looping(DocumentType::Assembly, "Top");
    looping.addComponent(componentAt("/p/loop.ctrl3dasm", 0, 0, 0));
    result = builder.build(looping);
    CHECK_FALSE(result.errors.empty());
}

TEST_CASE("an assembly file keeps its components with paths relative to the file") {
    const std::filesystem::path folder =
        std::filesystem::temp_directory_path() / "ctrl3d_assembly_test";
    std::filesystem::remove_all(folder);
    std::filesystem::create_directories(folder / "parts");
    const std::string partPath = (folder / "parts" / "plate.ctrl3d").generic_string();
    const std::string assemblyPath = (folder / "machine.ctrl3dasm").generic_string();
    std::string error;
    REQUIRE(io::save(simplePart("brass"), partPath, error));

    Document assembly(DocumentType::Assembly, "machine");
    Component component = componentAt(partPath, 1, 2, 3);
    component.color = 0xFF336699;
    component.fixed = true;
    const ComponentId id = assembly.addComponent(component);
    REQUIRE(io::save(assembly, assemblyPath, error));

    // On disk the path is relative.
    std::string text;
    {
        // Closed before the folder is removed: Windows keeps open files locked.
        std::ifstream file(assemblyPath);
        text.assign((std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>());
    }
    CHECK(text.find("\"parts/plate.ctrl3d\"") != std::string::npos);
    CHECK(text.find("\"Assembly\"") != std::string::npos);

    Document loaded;
    REQUIRE(io::load(assemblyPath, loaded, error));
    CHECK(loaded.type() == DocumentType::Assembly);
    CHECK_FALSE(loaded.modified());
    REQUIRE(loaded.components().size() == 1);
    const Component& read = loaded.components()[0];
    CHECK(read.id == id);
    CHECK(read.name == "plate<1>");
    CHECK(read.color == 0xFF336699);
    CHECK(read.fixed);
    CHECK(read.placement.m[11] == 3.0);
    // In memory it is absolute again and points at the same file.
    CHECK(std::filesystem::path(read.path).is_absolute());
    CHECK(std::filesystem::equivalent(std::filesystem::path(read.path), std::filesystem::path(partPath)));

    // The builder with the real loader reads the part from disk.
    TriangleKernel kernel;
    geom::AssemblyBuilder builder(kernel, [](const std::string& path, Document& out, std::string& why) {
        return io::load(path, out, why);
    });
    const geom::AssemblyResult result = builder.build(loaded);
    CHECK(result.errors.empty());
    CHECK(result.mesh.indices.size() == 3);
    CHECK(result.mesh.positions[0] == Approx(1.0));
    std::error_code ignored;
    std::filesystem::remove_all(folder, ignored);
}
