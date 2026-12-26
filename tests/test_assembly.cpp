#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <chrono>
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
    geom::Shape extrude(const std::vector<Profile>&, const core::SketchFrame&, double, double) override {
        return triangle();
    }
    geom::Shape revolve(const std::vector<Profile>&, const core::SketchFrame&, const Point2&, const Point2&,
                        double, double) override {
        return triangle();
    }
    geom::Shape sweep(const std::vector<Profile>&, const core::SketchFrame&, const core::Path&,
                      const core::SketchFrame&) override {
        return triangle();
    }
    geom::Shape loft(const std::vector<core::Loop>&, const std::vector<core::SketchFrame>&, bool) override {
        return triangle();
    }
    geom::Shape transformed(const geom::Shape& s, const core::Transform&) override { return s; }
    geom::Shape compound(const std::vector<geom::Shape>& shapes) override {
        ++compounds;
        compoundSizes.push_back(static_cast<int>(shapes.size()));
        return shapes.empty() ? geom::Shape() : triangle();
    }
    int compounds = 0;
    std::vector<int> compoundSizes;
    geom::Shape fuse(const geom::Shape& a, const geom::Shape& b) override { return a.isNull() ? b : a; }
    geom::Shape cut(const geom::Shape& a, const geom::Shape&) override { return a; }
    geom::Shape fillet(const geom::Shape& s, const std::vector<int>&, double) override { return s; }
    geom::Shape chamfer(const geom::Shape& s, const std::vector<int>&, double) override { return s; }
    geom::Shape shell(const geom::Shape& s, const std::vector<int>&, double, bool) override { return s; }
    geom::Shape draft(const geom::Shape& s, const std::vector<int>&, int, double) override { return s; }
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

    // For export: the three visible solids side by side, the missing one reported.
    std::vector<std::string> problems;
    const geom::Shape solids = builder.solids(assembly, problems);
    CHECK_FALSE(solids.isNull());
    REQUIRE_FALSE(kernel.compoundSizes.empty());
    CHECK(kernel.compoundSizes.back() == 3);
    CHECK(problems.size() == 1);
    CHECK(loads == 3);  // nothing was read again for it
    Document empty(DocumentType::Assembly, "Empty");
    CHECK(builder.solids(empty, problems).isNull());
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
    // The component's own run of the mesh, for moving it without a rebuild.
    REQUIRE(result.parts.size() == 1);
    CHECK(result.parts[0].component == id);
    CHECK(result.parts[0].firstVertex == 0);
    CHECK(result.parts[0].vertices == result.mesh.positions.size() / 3);
    CHECK(result.parts[0].triangles == 1);
    CHECK(result.parts[0].edges == result.mesh.edges.size());

    // With a mesh cache the part is meshed once and found again by a later
    // builder: this one is given a loader that reads the part as empty, so
    // a mesh can only have come from the cache.
    const std::string cache = (folder / "cache").generic_string();
    {
        geom::AssemblyBuilder first(kernel, [](const std::string& path, Document& out, std::string& why) {
            return io::load(path, out, why);
        });
        first.setMeshCache(cache);
        CHECK(first.build(loaded).mesh.indices.size() == 3);
    }
    const auto emptyLoader = [](const std::string&, Document& out, std::string&) {
        out = Document(DocumentType::Part, "empty");
        return true;
    };
    {
        geom::AssemblyBuilder second(kernel, emptyLoader);
        second.setMeshCache(cache);
        const geom::AssemblyResult again = second.build(loaded);
        CHECK(again.errors.empty());
        REQUIRE(again.mesh.indices.size() == 3);
        CHECK(again.mesh.positions == result.mesh.positions);
        CHECK(again.mesh.edges == result.mesh.edges);
        CHECK(again.faceComponent == result.faceComponent);
    }
    {
        // The solid was not read with the mesh; an export fetches it.
        geom::AssemblyBuilder third(kernel, [](const std::string& path, Document& out, std::string& why) {
            return io::load(path, out, why);
        });
        third.setMeshCache(cache);
        third.build(loaded);
        std::vector<std::string> problems;
        const int before = kernel.compounds;
        CHECK_FALSE(third.solids(loaded, problems).isNull());
        CHECK(kernel.compounds == before + 1);
        CHECK(kernel.compoundSizes.back() == 1);
    }
    {
        // A file changed since is not taken from the cache.
        std::error_code failed;
        const auto path = std::filesystem::path(read.path);
        std::filesystem::last_write_time(path, std::filesystem::last_write_time(path) + std::chrono::seconds(10), failed);
        REQUIRE_FALSE(failed);
        geom::AssemblyBuilder fourth(kernel, emptyLoader);
        fourth.setMeshCache(cache);
        CHECK(fourth.build(loaded).mesh.indices.empty());
    }
    std::error_code ignored;
    std::filesystem::remove_all(folder, ignored);
}

namespace {

MateAnchor plane(ComponentId component, std::array<double, 3> point, std::array<double, 3> normal) {
    MateAnchor anchor;
    anchor.component = component;
    anchor.kind = MateAnchor::Kind::Plane;
    anchor.point = point;
    anchor.direction = normal;
    return anchor;
}

MateAnchor axis(ComponentId component, std::array<double, 3> point, std::array<double, 3> direction) {
    MateAnchor anchor = plane(component, point, direction);
    anchor.kind = MateAnchor::Kind::Axis;
    return anchor;
}

Component free(ComponentId id, const Transform& placement, bool fixed = false) {
    Component component;
    component.id = id;
    component.path = "/p/part.ctrl3d";
    component.placement = placement;
    component.fixed = fixed;
    return component;
}

}  // namespace

TEST_CASE("a coincident mate brings two faces together, facing each other") {
    // A fixed block with its top at z = 10; a second block somewhere else,
    // tilted, whose bottom face (z = 0, looking down) should sit on it.
    std::vector<Component> components = {
        free(1, Transform{}, true),
        free(2, Transform::translation(30, 5, 80) * Transform::rotation(1, 0, 0, 0.4))};
    Mate mate;
    mate.type = Mate::Type::Coincident;
    mate.a = plane(1, {0, 0, 10}, {0, 0, 1});
    mate.b = plane(2, {0, 0, 0}, {0, 0, -1});
    std::string error;
    REQUIRE(solveMates(components, {mate}, 0, &error));

    const Transform& placed = components[1].placement;
    // Its bottom looks straight down again and lies at z = 10.
    CHECK(placed.m[10] == Approx(1.0).margin(1e-6));
    CHECK(placed.apply({0, 0, 0})[2] == Approx(10.0).margin(1e-6));
    CHECK(placed.apply({25, -7, 0})[2] == Approx(10.0).margin(1e-6));
    // It only moved as much as it had to: it did not slide sideways.
    CHECK(placed.m[3] == Approx(30.0).margin(1e-3));
    CHECK(components[0].placement == Transform{});

    // The same with a gap of 4 mm.
    mate.type = Mate::Type::Distance;
    mate.distance = 4.0;
    REQUIRE(solveMates(components, {mate}));
    CHECK(components[1].placement.apply({0, 0, 0})[2] == Approx(14.0).margin(1e-6));

    // Aligned: the faces look the same way, so the second block hangs below.
    mate.type = Mate::Type::Coincident;
    mate.aligned = true;
    REQUIRE(solveMates(components, {mate}));
    CHECK(components[1].placement.m[10] == Approx(-1.0).margin(1e-6));
}

TEST_CASE("concentric and coincident together seat a pin in a hole") {
    // A plate with a hole along Z at (40, 20); a pin whose axis is its own X
    // axis and whose shoulder is the plane x = 0 looking along -X.
    std::vector<Component> components = {
        free(1, Transform{}, true),
        free(2, Transform::translation(-50, 70, 15) * Transform::rotation(0, 1, 1, 0.9))};
    Mate round;
    round.id = 1;
    round.type = Mate::Type::Concentric;
    round.a = axis(1, {40, 20, 0}, {0, 0, 1});
    round.b = axis(2, {0, 0, 0}, {1, 0, 0});
    Mate seat;
    seat.id = 2;
    seat.type = Mate::Type::Coincident;
    seat.a = plane(1, {0, 0, 10}, {0, 0, 1});
    seat.b = plane(2, {0, 0, 0}, {-1, 0, 0});
    std::string error;
    REQUIRE(solveMates(components, {round, seat}, 0, &error));

    const Transform& pin = components[1].placement;
    const auto origin = pin.apply({0, 0, 0});
    CHECK(origin[0] == Approx(40.0).margin(1e-5));
    CHECK(origin[1] == Approx(20.0).margin(1e-5));
    CHECK(origin[2] == Approx(10.0).margin(1e-5));
    // The pin's X axis points up, out of the plate.
    const auto tip = pin.apply({1, 0, 0});
    CHECK(tip[2] - origin[2] == Approx(1.0).margin(1e-5));
    // The placement is still a rigid one.
    const Transform identity = pin.inverse() * pin;
    for (std::size_t i = 0; i < 12; ++i) {
        CHECK(identity.m[i] == Approx(Transform{}.m[i]).margin(1e-9));
    }
}

TEST_CASE("mates that cannot hold are refused and nothing moves") {
    std::vector<Component> components = {free(1, Transform{}, true),
                                         free(2, Transform::translation(0, 0, 50), true),
                                         free(3, Transform::translation(5, 5, 5))};
    Mate fixedOnes;
    fixedOnes.a = plane(1, {0, 0, 0}, {0, 0, 1});
    fixedOnes.b = plane(2, {0, 0, 0}, {0, 0, -1});
    std::string error;
    CHECK_FALSE(solveMates(components, {fixedOnes}, 0, &error));
    CHECK_FALSE(error.empty());
    CHECK(components[1].placement.m[11] == 50.0);

    // One face asked to be at two heights at once.
    Mate low, high;
    low.type = Mate::Type::Distance;
    low.distance = 1.0;
    low.a = plane(1, {0, 0, 0}, {0, 0, 1});
    low.b = plane(3, {0, 0, 0}, {0, 0, -1});
    high = low;
    high.distance = 9.0;
    const Transform before = components[2].placement;
    CHECK_FALSE(solveMates(components, {low, high}));
    CHECK(components[2].placement == before);

    // A suppressed mate does not count.
    high.suppressed = true;
    CHECK(solveMates(components, {low, high}));
    CHECK(components[2].placement.apply({0, 0, 0})[2] == Approx(1.0).margin(1e-6));
}

TEST_CASE("the held component stays put and the other one comes to it") {
    std::vector<Component> components = {free(1, Transform{}),
                                         free(2, Transform::translation(0, 0, 100))};
    Mate mate;
    mate.a = plane(1, {0, 0, 10}, {0, 0, 1});
    mate.b = plane(2, {0, 0, 0}, {0, 0, -1});
    // Without a held one they meet half way.
    std::vector<Component> shared = components;
    REQUIRE(solveMates(shared, {mate}));
    CHECK(shared[0].placement.m[11] == Approx(45.0).margin(1e-4));
    CHECK(shared[1].placement.m[11] == Approx(55.0).margin(1e-4));
    // Holding the second: the first travels the whole way.
    REQUIRE(solveMates(components, {mate}, 2));
    CHECK(components[1].placement.m[11] == Approx(100.0).margin(1e-3));
    CHECK(components[0].placement.m[11] == Approx(90.0).margin(1e-3));
}

TEST_CASE("a mesh face gives a plane or an axis for a mate") {
    geom::Mesh mesh;
    // Face 0: a square in the plane z = 5, wound to look up.
    mesh.positions = {0, 0, 5, 10, 0, 5, 10, 10, 5, 0, 10, 5};
    mesh.indices = {0, 1, 2, 0, 2, 3};
    mesh.triangleFace = {0, 0};
    // Face 1: a cylinder of radius 4 about the line x = 20, y = 30, along Z.
    const int segments = 24;
    const auto first = static_cast<std::uint32_t>(mesh.positions.size() / 3);
    for (int i = 0; i < segments; ++i) {
        const double angle = 2.0 * std::acos(-1.0) * i / segments;
        for (const double z : {0.0, 12.0}) {
            mesh.positions.push_back(static_cast<float>(20.0 + 4.0 * std::cos(angle)));
            mesh.positions.push_back(static_cast<float>(30.0 + 4.0 * std::sin(angle)));
            mesh.positions.push_back(static_cast<float>(z));
        }
    }
    for (int i = 0; i < segments; ++i) {
        const std::uint32_t a = first + static_cast<std::uint32_t>(i) * 2;
        const std::uint32_t b = first + static_cast<std::uint32_t>((i + 1) % segments) * 2;
        mesh.indices.insert(mesh.indices.end(), {a, b, a + 1, b, b + 1, a + 1});
        mesh.triangleFace.push_back(1);
        mesh.triangleFace.push_back(1);
    }
    // Face 2: two facets that are neither flat together nor round.
    const auto odd = static_cast<std::uint32_t>(mesh.positions.size() / 3);
    mesh.positions.insert(mesh.positions.end(), {0, 0, 0, 1, 0, 0, 0, 1, 0.3f, 1, 1, 2});
    mesh.indices.insert(mesh.indices.end(), {odd, odd + 1, odd + 2, odd + 1, odd + 3, odd + 2});
    mesh.triangleFace.push_back(2);
    mesh.triangleFace.push_back(2);

    const auto flat = geom::faceAnchor(mesh, 0);
    REQUIRE(flat.has_value());
    CHECK(flat->kind == MateAnchor::Kind::Plane);
    CHECK(flat->direction[2] == Approx(1.0));
    CHECK(flat->point[0] == Approx(5.0));
    CHECK(flat->point[2] == Approx(5.0));

    const auto round = geom::faceAnchor(mesh, 1);
    REQUIRE(round.has_value());
    CHECK(round->kind == MateAnchor::Kind::Axis);
    CHECK(std::abs(round->direction[2]) == Approx(1.0).margin(1e-6));
    CHECK(round->point[0] == Approx(20.0).margin(1e-4));
    CHECK(round->point[1] == Approx(30.0).margin(1e-4));
    CHECK(round->point[2] == Approx(6.0).margin(1e-4));
    CHECK(round->radius == Approx(4.0).margin(1e-4));
    CHECK(flat->radius == 0.0);

    CHECK_FALSE(geom::faceAnchor(mesh, 2).has_value());
    CHECK_FALSE(geom::faceAnchor(mesh, 99).has_value());
}

TEST_CASE("mates are saved with the assembly and undone with one step") {
    Document assembly(DocumentType::Assembly, "A");
    const ComponentId a = assembly.addComponent(componentAt("/p/a.ctrl3d", 0, 0, 0));
    const ComponentId b = assembly.addComponent(componentAt("/p/b.ctrl3d", 0, 0, 50));
    History history;

    Mate mate;
    mate.type = Mate::Type::Distance;
    mate.distance = 3.0;
    mate.a = plane(a, {0, 0, 10}, {0, 0, 1});
    mate.b = plane(b, {0, 0, 0}, {0, 0, -1});
    std::vector<Component> placed = assembly.components();
    placed[0].fixed = true;
    REQUIRE(solveMates(placed, {mate}));
    REQUIRE(history.execute(assembly, std::make_unique<SetAssemblyCommand>(placed, std::vector<Mate>{mate})));
    REQUIRE(assembly.mates().size() == 1);
    CHECK(assembly.mates()[0].id != 0);
    CHECK(assembly.mates()[0].name == "Distance1");
    CHECK(assembly.findComponent(b)->placement.m[11] == Approx(13.0).margin(1e-6));

    const std::string text = io::toJson(assembly);
    Document loaded;
    std::string error;
    REQUIRE(io::fromJson(text, loaded, error));
    REQUIRE(loaded.mates().size() == 1);
    CHECK(loaded.mates()[0] == assembly.mates()[0]);

    history.undo(assembly);
    CHECK(assembly.mates().empty());
    CHECK(assembly.findComponent(b)->placement.m[11] == 50.0);
    history.redo(assembly);
    CHECK(assembly.mates().size() == 1);
    CHECK(assembly.mates()[0].name == "Distance1");
}

TEST_CASE("parallel, perpendicular and angle mates only turn a component") {
    // The direction that part 2's Z axis points in after solving.
    const auto axisOf = [](const Transform& t) {
        return std::array<double, 3>{t.m[2], t.m[6], t.m[10]};
    };
    const auto start = [] {
        return std::vector<Component>{
            free(1, Transform{}, true),
            free(2, Transform::translation(30, 5, 80) * Transform::rotation(1, 0, 0, 0.4))};
    };
    Mate mate;
    mate.a = plane(1, {0, 0, 10}, {0, 0, 1});
    mate.b = plane(2, {0, 0, 0}, {0, 0, 1});
    std::string error;

    std::vector<Component> components = start();
    mate.type = Mate::Type::Parallel;
    REQUIRE(solveMates(components, {mate}, 0, &error));
    CHECK(std::abs(axisOf(components[1].placement)[2]) == Approx(1.0).margin(1e-6));
    // It turned where it was: its origin did not move.
    CHECK(components[1].placement.m[3] == Approx(30.0).margin(1e-6));
    CHECK(components[1].placement.m[11] == Approx(80.0).margin(1e-6));

    components = start();
    mate.type = Mate::Type::Perpendicular;
    REQUIRE(solveMates(components, {mate}, 0, &error));
    CHECK(axisOf(components[1].placement)[2] == Approx(0.0).margin(1e-6));

    components = start();
    mate.type = Mate::Type::Angle;
    mate.angle = 30.0;
    REQUIRE(solveMates(components, {mate}, 0, &error));
    CHECK(axisOf(components[1].placement)[2] == Approx(std::cos(30.0 * 3.14159265358979 / 180.0)).margin(1e-6));

    // Starting exactly in line, where there is no telling which way to tip.
    components = {free(1, Transform{}, true), free(2, Transform::translation(0, 0, 50))};
    mate.type = Mate::Type::Perpendicular;
    REQUIRE(solveMates(components, {mate}, 0, &error));
    CHECK(axisOf(components[1].placement)[2] == Approx(0.0).margin(1e-6));

    // The names used in files.
    Mate::Type type = Mate::Type::Coincident;
    REQUIRE(mateTypeFromString("Angle", type));
    CHECK(type == Mate::Type::Angle);
    CHECK(std::string(toString(Mate::Type::Perpendicular)) == "Perpendicular");
    CHECK_FALSE(mateTypeFromString("Welded", type));
}

TEST_CASE("a tangent mate lays a roller on a plate and against another roller") {
    // A fixed plate with its top at z = 10. A roller of radius 6 whose axis
    // is its own X axis, somewhere above and askew.
    std::vector<Component> components = {
        free(1, Transform{}, true),
        free(2, Transform::translation(20, 30, 50) * Transform::rotation(0, 1, 0, 0.5))};
    Mate onPlate;
    onPlate.id = 1;
    onPlate.type = Mate::Type::Tangent;
    onPlate.a = plane(1, {0, 0, 10}, {0, 0, 1});
    onPlate.b = axis(2, {0, 0, 0}, {1, 0, 0});
    onPlate.b.radius = 6.0;
    std::string error;
    REQUIRE(solveMates(components, {onPlate}, 0, &error));
    const Transform& roller = components[1].placement;
    // Its axis is level and one radius above the plate.
    CHECK(roller.apply({0, 0, 0})[2] == Approx(16.0).margin(1e-5));
    CHECK(roller.apply({40, 0, 0})[2] == Approx(16.0).margin(1e-5));
    CHECK(components[0].placement == Transform{});

    // The same with the round face named first.
    std::vector<Component> other = {
        free(1, Transform{}, true),
        free(2, Transform::translation(20, 30, 50) * Transform::rotation(0, 1, 0, 0.5))};
    Mate swapped = onPlate;
    std::swap(swapped.a, swapped.b);
    REQUIRE(solveMates(other, {swapped}, 0, &error));
    CHECK(other[1].placement.apply({0, 0, 0})[2] == Approx(16.0).margin(1e-5));

    // Against a fixed post of radius 10 that stands along Z at (0, 0): the
    // roller's own Z axis becomes parallel to it, 16 away.
    std::vector<Component> pair = {
        free(1, Transform{}, true),
        free(2, Transform::translation(40, 5, 3) * Transform::rotation(1, 0, 0, 0.3))};
    Mate touching;
    touching.type = Mate::Type::Tangent;
    touching.a = axis(1, {0, 0, 0}, {0, 0, 1});
    touching.a.radius = 10.0;
    touching.b = axis(2, {0, 0, 0}, {0, 0, 1});
    touching.b.radius = 6.0;
    REQUIRE(solveMates(pair, {touching}, 0, &error));
    const auto base = pair[1].placement.apply({0, 0, 0});
    const auto top = pair[1].placement.apply({0, 0, 25});
    CHECK(std::hypot(base[0], base[1]) == Approx(16.0).margin(1e-5));
    CHECK(std::hypot(top[0], top[1]) == Approx(16.0).margin(1e-5));

    // From within: a pin of radius 6 inside a bore of radius 10 sits 4 off centre.
    touching.aligned = true;
    REQUIRE(solveMates(pair, {touching}, 0, &error));
    const auto inside = pair[1].placement.apply({0, 0, 0});
    CHECK(std::hypot(inside[0], inside[1]) == Approx(4.0).margin(1e-5));

    // The radius goes into the file with the mate.
    Document assembly(DocumentType::Assembly, "A");
    const ComponentId post = assembly.addComponent(componentAt("/p/a.ctrl3d", 0, 0, 0));
    const ComponentId pin = assembly.addComponent(componentAt("/p/b.ctrl3d", 16, 0, 0));
    touching.a.component = post;
    touching.b.component = pin;
    REQUIRE(assembly.setAssembly(assembly.components(), {touching}));
    Document loaded;
    REQUIRE(io::fromJson(io::toJson(assembly), loaded, error));
    REQUIRE(loaded.mates().size() == 1);
    CHECK(loaded.mates()[0] == assembly.mates()[0]);
    CHECK(loaded.mates()[0].a.radius == 10.0);
    CHECK(loaded.mates()[0].name == "Tangent1");

    Mate::Type type = Mate::Type::Coincident;
    REQUIRE(mateTypeFromString("Tangent", type));
    CHECK(type == Mate::Type::Tangent);
}

TEST_CASE("a revolute joint turns a component about an axis of its base") {
    Document assembly(DocumentType::Assembly, "A");
    const ComponentId base = assembly.addComponent(componentAt("/p/a.ctrl3d", 10, 0, 0));
    const ComponentId arm = assembly.addComponent(componentAt("/p/b.ctrl3d", 30, 0, 0));
    // About the vertical line through x = 10: the arm stands 20 away from it.
    Joint joint = makeJoint(Joint::Type::Revolute, *assembly.findComponent(base), *assembly.findComponent(arm),
                            {10, 0, 0}, {0, 0, 1});
    joint.value = 90.0;
    REQUIRE(assembly.setJoints({joint}));
    REQUIRE(assembly.joints().size() == 1);
    CHECK(assembly.joints()[0].id != 0);
    CHECK(assembly.joints()[0].name == "Revolute1");
    const Transform& placed = assembly.findComponent(arm)->placement;
    CHECK(placed.m[3] == Approx(10.0).margin(1e-9));
    CHECK(placed.m[7] == Approx(20.0).margin(1e-9));
    CHECK(placed.m[11] == Approx(0.0).margin(1e-9));
    // Its own x axis now looks along y.
    const std::array<double, 3> tip = placed.apply({1, 0, 0});
    CHECK(tip[0] == Approx(10.0).margin(1e-9));
    CHECK(tip[1] == Approx(21.0).margin(1e-9));

    // A value past the limits stops at the limit.
    Joint far = assembly.joints()[0];
    far.value = 500.0;
    REQUIRE(assembly.setJoints({far}));
    CHECK(assembly.joints()[0].value == 180.0);
    CHECK(assembly.findComponent(arm)->placement.m[3] == Approx(-10.0).margin(1e-9));
}

TEST_CASE("a prismatic joint slides a component along an axis of its base") {
    Document assembly(DocumentType::Assembly, "A");
    const ComponentId base = assembly.addComponent(componentAt("/p/a.ctrl3d", 0, 0, 0));
    const ComponentId slide = assembly.addComponent(componentAt("/p/b.ctrl3d", 5, 6, 7));
    Joint joint = makeJoint(Joint::Type::Prismatic, *assembly.findComponent(base), *assembly.findComponent(slide),
                            {0, 0, 0}, {0, 0, 10});
    joint.value = 25.0;
    REQUIRE(assembly.setJoints({joint}));
    const Transform& placed = assembly.findComponent(slide)->placement;
    CHECK(placed.m[3] == Approx(5.0));
    CHECK(placed.m[7] == Approx(6.0));
    CHECK(placed.m[11] == Approx(32.0));  // the length of the direction does not matter
}

TEST_CASE("joints in a row make an arm: what hangs on a link moves with it") {
    Document assembly(DocumentType::Assembly, "Arm");
    const ComponentId foot = assembly.addComponent(componentAt("/p/a.ctrl3d", 0, 0, 0));
    const ComponentId upper = assembly.addComponent(componentAt("/p/b.ctrl3d", 0, 0, 0));
    const ComponentId lower = assembly.addComponent(componentAt("/p/c.ctrl3d", 100, 0, 0));
    Joint shoulder = makeJoint(Joint::Type::Revolute, *assembly.findComponent(foot), *assembly.findComponent(upper),
                               {0, 0, 0}, {0, 0, 1});
    Joint elbow = makeJoint(Joint::Type::Revolute, *assembly.findComponent(upper), *assembly.findComponent(lower),
                            {100, 0, 0}, {0, 0, 1});
    shoulder.value = 90.0;
    elbow.value = 90.0;
    // Given elbow first: the order of the list does not matter.
    REQUIRE(assembly.setJoints({elbow, shoulder}));
    // The elbow sits at (0, 100) after the shoulder turned; the forearm
    // points back along -x from there.
    const Transform& placed = assembly.findComponent(lower)->placement;
    CHECK(placed.m[3] == Approx(0.0).margin(1e-9));
    CHECK(placed.m[7] == Approx(100.0).margin(1e-9));
    const std::array<double, 3> tip = placed.apply({50, 0, 0});
    CHECK(tip[0] == Approx(-50.0).margin(1e-9));
    CHECK(tip[1] == Approx(100.0).margin(1e-9));

    // Moving the foot carries the whole arm.
    std::vector<Component> components = assembly.components();
    components[0].placement.m[11] = 40.0;
    REQUIRE(assembly.setAssembly(components, {}));
    CHECK(assembly.findComponent(lower)->placement.m[11] == Approx(40.0));

    // Two joints cannot move the same component.
    Joint second = shoulder;
    second.id = 0;
    CHECK_FALSE(assembly.setJoints({shoulder, second}));

    // A removed component takes its joints along.
    components = assembly.components();
    components.erase(components.begin() + 1);
    History history;
    REQUIRE(history.execute(assembly, std::make_unique<SetAssemblyCommand>(components, std::vector<Mate>{})));
    CHECK(assembly.joints().empty());
    history.undo(assembly);
    CHECK(assembly.components().size() == 3);
    CHECK(assembly.joints().size() == 2);
}

TEST_CASE("joints are saved with the assembly and undone with one step") {
    Document assembly(DocumentType::Assembly, "A");
    const ComponentId base = assembly.addComponent(componentAt("/p/a.ctrl3d", 0, 0, 0));
    const ComponentId arm = assembly.addComponent(componentAt("/p/b.ctrl3d", 20, 0, 0));
    History history;
    Joint joint = makeJoint(Joint::Type::Revolute, *assembly.findComponent(base), *assembly.findComponent(arm),
                            {0, 0, 0}, {0, 0, 1});
    joint.value = 90.0;
    joint.low = -45.0;
    joint.high = 120.0;
    REQUIRE(history.execute(assembly, std::make_unique<SetJointsCommand>(std::vector<Joint>{joint})));
    CHECK(assembly.findComponent(arm)->placement.m[7] == Approx(20.0));

    Document loaded;
    std::string error;
    REQUIRE(io::fromJson(io::toJson(assembly), loaded, error));
    REQUIRE(loaded.joints().size() == 1);
    CHECK(loaded.joints()[0] == assembly.joints()[0]);
    CHECK(loaded.findComponent(arm)->placement.m[7] == Approx(20.0));

    history.undo(assembly);
    CHECK(assembly.joints().empty());
    CHECK(assembly.findComponent(arm)->placement.m[3] == 20.0);
    CHECK(assembly.findComponent(arm)->placement.m[7] == 0.0);
    history.redo(assembly);
    REQUIRE(assembly.joints().size() == 1);
    CHECK(assembly.findComponent(arm)->placement.m[7] == Approx(20.0));
}

TEST_CASE("poses in a row are a motion: joints go evenly from one to the next") {
    Document assembly(DocumentType::Assembly, "A");
    const ComponentId base = assembly.addComponent(componentAt("/p/a.ctrl3d", 0, 0, 0));
    const ComponentId arm = assembly.addComponent(componentAt("/p/b.ctrl3d", 20, 0, 0));
    const ComponentId slide = assembly.addComponent(componentAt("/p/c.ctrl3d", 0, 0, 0));
    REQUIRE(assembly.setJoints({makeJoint(Joint::Type::Revolute, *assembly.findComponent(base),
                                          *assembly.findComponent(arm), {0, 0, 0}, {0, 0, 1}),
                                makeJoint(Joint::Type::Prismatic, *assembly.findComponent(base),
                                          *assembly.findComponent(slide), {0, 0, 0}, {1, 0, 0})}));
    const JointId turn = assembly.joints()[0].id;
    const JointId travel = assembly.joints()[1].id;

    Pose home;
    home.values = {{turn, 0.0}, {travel, 0.0}};
    Pose reach;
    reach.seconds = 2.0;
    reach.values = {{turn, 90.0}, {travel, 500.0}};  // past the slide's limit of 100
    Pose back;
    back.seconds = 1.0;
    back.values = {{turn, 30.0}};  // says nothing of the slide
    History history;
    REQUIRE(history.execute(assembly, std::make_unique<SetPosesCommand>(std::vector<Pose>{home, reach, back})));
    REQUIRE(assembly.poses().size() == 3);
    CHECK(assembly.poses()[0].name == "Pose1");
    CHECK(motionSeconds(assembly.poses()) == 3.0);

    std::vector<Joint> now = jointsAt(assembly.joints(), assembly.poses(), 1.0);
    CHECK(now[0].value == Approx(45.0));
    CHECK(now[1].value == Approx(50.0));
    // A quarter of the way in time is less than a quarter of the way there: it starts gently.
    now = jointsAt(assembly.joints(), assembly.poses(), 0.5);
    CHECK(now[0].value == Approx(90.0 * 0.15625));
    now = jointsAt(assembly.joints(), assembly.poses(), 1.5);
    CHECK(now[0].value == Approx(90.0 * (1.0 - 0.15625)));
    now = jointsAt(assembly.joints(), assembly.poses(), 2.0);
    CHECK(now[0].value == Approx(90.0));
    CHECK(now[1].value == Approx(100.0));
    now = jointsAt(assembly.joints(), assembly.poses(), 2.5);
    CHECK(now[0].value == Approx(60.0));
    CHECK(now[1].value == Approx(100.0));  // no key for it any more: it stays where it was
    now = jointsAt(assembly.joints(), assembly.poses(), 99.0);
    CHECK(now[0].value == Approx(30.0));
    CHECK(jointsAt(assembly.joints(), assembly.poses(), -1.0)[0].value == 0.0);

    Document loaded;
    std::string error;
    REQUIRE(io::fromJson(io::toJson(assembly), loaded, error));
    CHECK(loaded.poses() == assembly.poses());

    history.undo(assembly);
    CHECK(assembly.poses().empty());
}

TEST_CASE("an arm reaches for a point: the joints are found from where its end should be") {
    Document assembly(DocumentType::Assembly, "Arm");
    const ComponentId foot = assembly.addComponent(componentAt("/p/a.ctrl3d", 0, 0, 0));
    const ComponentId upper = assembly.addComponent(componentAt("/p/b.ctrl3d", 0, 0, 0));
    const ComponentId lower = assembly.addComponent(componentAt("/p/c.ctrl3d", 100, 0, 0));
    // Two links of 100 in the plane z = 0; the hand is the far end of the second.
    REQUIRE(assembly.setJoints({makeJoint(Joint::Type::Revolute, *assembly.findComponent(foot),
                                          *assembly.findComponent(upper), {0, 0, 0}, {0, 0, 1}),
                                makeJoint(Joint::Type::Revolute, *assembly.findComponent(upper),
                                          *assembly.findComponent(lower), {100, 0, 0}, {0, 0, 1})}));
    const std::array<double, 3> hand = {100, 0, 0};
    CHECK(jointChainLength(assembly.joints(), lower) == 2);
    CHECK(jointChainLength(assembly.joints(), foot) == 0);
    const auto handAt = [&](const std::vector<Joint>& joints) {
        std::vector<Component> placed = assembly.components();
        applyJoints(placed, joints);
        return placed[2].placement.apply(hand);
    };

    std::vector<Joint> joints = assembly.joints();
    CHECK(reachPoint(joints, assembly.components(), lower, hand, {100, 100, 0}) < 0.01);
    CHECK(handAt(joints)[0] == Approx(100.0).margin(0.01));
    CHECK(handAt(joints)[1] == Approx(100.0).margin(0.01));

    // Straight at a point on its own line: the arm has to bend first.
    joints = assembly.joints();
    CHECK(reachPoint(joints, assembly.components(), lower, hand, {150, 0, 0}) < 0.05);

    // Out of reach: it stretches towards the point and says how much is missing.
    joints = assembly.joints();
    CHECK(reachPoint(joints, assembly.components(), lower, hand, {0, 300, 0}) == Approx(100.0).margin(0.5));
    CHECK(handAt(joints)[1] == Approx(200.0).margin(0.5));

    // Limits hold: with the shoulder kept within 10 degrees the point is not reached.
    joints = assembly.joints();
    joints[0].low = -10.0;
    joints[0].high = 10.0;
    joints[1].low = -20.0;
    joints[1].high = 20.0;
    CHECK(reachPoint(joints, assembly.components(), lower, hand, {0, 150, 0}) > 50.0);
    CHECK(joints[0].value <= 10.0);
    CHECK(joints[1].value <= 20.0);

    // A slide on top of a turning column: both kinds work together.
    Document crane(DocumentType::Assembly, "Crane");
    const ComponentId ground = crane.addComponent(componentAt("/p/a.ctrl3d", 0, 0, 0));
    const ComponentId column = crane.addComponent(componentAt("/p/b.ctrl3d", 0, 0, 0));
    const ComponentId trolley = crane.addComponent(componentAt("/p/c.ctrl3d", 50, 0, 0));
    Joint slide = makeJoint(Joint::Type::Prismatic, *crane.findComponent(column), *crane.findComponent(trolley),
                            {0, 0, 0}, {1, 0, 0});
    slide.high = 200.0;
    REQUIRE(crane.setJoints({makeJoint(Joint::Type::Revolute, *crane.findComponent(ground),
                                       *crane.findComponent(column), {0, 0, 0}, {0, 0, 1}),
                             slide}));
    joints = crane.joints();
    CHECK(reachPoint(joints, crane.components(), trolley, {0, 0, 0}, {0, 120, 0}) < 0.01);
    CHECK(joints[0].value == Approx(90.0).margin(0.01));
    CHECK(joints[1].value == Approx(70.0).margin(0.01));
}

TEST_CASE("coupled joints follow their driver: gears, a screw, and a chain of them") {
    Document assembly(DocumentType::Assembly, "Gearbox");
    const ComponentId frame = assembly.addComponent(componentAt("/p/a.ctrl3d", 0, 0, 0));
    const ComponentId pinion = assembly.addComponent(componentAt("/p/b.ctrl3d", 0, 0, 0));
    const ComponentId wheel = assembly.addComponent(componentAt("/p/c.ctrl3d", 60, 0, 0));
    const ComponentId nut = assembly.addComponent(componentAt("/p/d.ctrl3d", 60, 0, 10));
    Joint drive = makeJoint(Joint::Type::Revolute, *assembly.findComponent(frame), *assembly.findComponent(pinion),
                            {0, 0, 0}, {0, 0, 1});
    drive.low = -3600.0;
    drive.high = 3600.0;
    Joint driven = makeJoint(Joint::Type::Revolute, *assembly.findComponent(frame), *assembly.findComponent(wheel),
                             {60, 0, 0}, {0, 0, 1});
    Joint travel = makeJoint(Joint::Type::Prismatic, *assembly.findComponent(frame), *assembly.findComponent(nut),
                             {60, 0, 0}, {0, 0, 1});
    REQUIRE(assembly.setJoints({drive, driven, travel}));
    std::vector<Joint> joints = assembly.joints();
    const JointId first = joints[0].id, second = joints[1].id, third = joints[2].id;
    // 20 teeth drive 40: half the angle, the other way. The wheel's shaft is a screw of 5 mm lead.
    joints[1].driver = first;
    joints[1].ratio = -0.5;
    joints[2].driver = second;
    joints[2].ratio = 5.0 / 360.0;
    joints[2].low = -100.0;
    driveJoint(joints, first, 90.0);
    REQUIRE(assembly.setJoints(joints));
    CHECK(assembly.joints()[1].value == Approx(-45.0));
    CHECK(assembly.joints()[2].value == Approx(-0.625));
    CHECK(assembly.findComponent(nut)->placement.m[11] == Approx(10.0 - 0.625));
    // The wheel really turned: its own x axis looks 45 degrees down.
    const std::array<double, 3> tip = assembly.findComponent(wheel)->placement.apply({1, 0, 0});
    CHECK(tip[1] == Approx(-std::sqrt(0.5)));

    // Asking for the end of the chain moves the motor at its start.
    joints = assembly.joints();
    driveJoint(joints, third, 5.0);
    CHECK(joints[1].value == Approx(180.0));  // the wheel stops at its limit, short of the 360 asked for
    CHECK(joints[0].value == Approx(-360.0));
    CHECK(joints[2].value == Approx(2.5));

    // Saved and read back with its couplings.
    Document loaded;
    std::string error;
    REQUIRE(io::fromJson(io::toJson(assembly), loaded, error));
    CHECK(loaded.joints() == assembly.joints());

    // Drivers in a circle are refused; a driver that is removed frees what it drove.
    joints = assembly.joints();
    joints[0].driver = third;
    CHECK_FALSE(assembly.setJoints(joints));
    joints = assembly.joints();
    joints.erase(joints.begin());
    REQUIRE(assembly.setJoints(joints));
    CHECK(assembly.joints()[0].driver == 0);
    CHECK(assembly.joints()[1].driver == second);
}

TEST_CASE("a face coloured in the part keeps its colour in the assembly") {
    TriangleKernel kernel;
    geom::AssemblyBuilder builder(kernel, [&](const std::string&, Document& out, std::string&) {
        out = simplePart("");
        out.setFaceColors({{0, 0xFF2F80ED}});
        return true;
    });
    Document assembly(DocumentType::Assembly, "Assembly1");
    assembly.addComponent(componentAt("/p/plate.ctrl3d", 0, 0, 0));
    Component red = componentAt("/p/plate.ctrl3d", 100, 0, 0);
    red.color = 0xFFFF0000;
    assembly.addComponent(red);
    const geom::AssemblyResult result = builder.build(assembly);
    CHECK(result.errors.empty());
    REQUIRE(result.mesh.faceColor.size() == 2);
    CHECK(result.mesh.faceColor[0] == 0xFF2F80ED);
    // A colour set on the component itself still wins.
    CHECK(result.mesh.faceColor[1] == 0xFFFF0000);
}

TEST_CASE("mates hold on to edges and corners") {
    using Kind = MateAnchor::Kind;
    const auto point = [](const Transform& t, const std::array<double, 3>& p) { return t.apply(p); };
    const auto held = [](ComponentId id, Kind kind, std::array<double, 3> at, std::array<double, 3> way = {0, 0, 1}, double radius = 0.0) {
        MateAnchor anchor;
        anchor.component = id, anchor.kind = kind, anchor.point = at, anchor.direction = way, anchor.radius = radius;
        return anchor;
    };
    std::vector<Component> parts(2);
    parts[0].id = 1, parts[0].fixed = true, parts[1].id = 2;
    parts[1].placement = Transform::translation(40, -25, 60) * Transform::rotation(1, 2, 3, 0.7);
    const auto solve = [&](Mate::Type type, const MateAnchor& a, const MateAnchor& b, double distance = 0.0, bool aligned = false, double angle = 0.0) {
        Mate mate;
        mate.id = 1, mate.type = type, mate.a = a, mate.b = b, mate.distance = distance, mate.aligned = aligned, mate.angle = angle;
        REQUIRE(mateProblem(type, a, b) == nullptr);
        std::vector<Component> placed = parts;
        std::string error;
        const bool ok = solveMates(placed, {mate}, 0, &error);
        INFO(error);
        REQUIRE(ok);
        return placed[1].placement;
    };
    const auto away = [](const std::array<double, 3>& a, const std::array<double, 3>& b) {
        return std::sqrt((a[0] - b[0]) * (a[0] - b[0]) + (a[1] - b[1]) * (a[1] - b[1]) + (a[2] - b[2]) * (a[2] - b[2]));
    };
    const auto turned = [&](const Transform& t, const std::array<double, 3>& way) {
        const auto o = t.apply({0, 0, 0}), p = t.apply(way);
        return std::array<double, 3>{p[0] - o[0], p[1] - o[1], p[2] - o[2]};
    };
    const std::array<double, 3> corner = {10, 0, 5}, own = {-3, 4, 8};
    // Corner on corner, and a length apart, also from where they already meet.
    CHECK(away(point(solve(Mate::Type::Coincident, held(1, Kind::Point, corner), held(2, Kind::Point, own)), own), corner) < 1e-5);
    // It is only moved there, not tilted on the way.
    const Transform moved = solve(Mate::Type::Coincident, held(1, Kind::Point, corner), held(2, Kind::Point, own));
    for (const int k : {0, 1, 2, 4, 5, 6, 8, 9, 10}) {
        CHECK(moved.m[static_cast<std::size_t>(k)] == Approx(parts[1].placement.m[static_cast<std::size_t>(k)]).margin(1e-9));
    }
    CHECK(away(point(solve(Mate::Type::Distance, held(1, Kind::Point, corner), held(2, Kind::Point, own), 12.5), own), corner) == Approx(12.5).margin(1e-5));
    parts[1].placement = {};
    CHECK(away(point(solve(Mate::Type::Distance, held(1, Kind::Point, corner), held(2, Kind::Point, corner), 7.0), corner), corner) == Approx(7.0).margin(1e-5));
    parts[1].placement = Transform::translation(40, -25, 60) * Transform::rotation(1, 2, 3, 0.7);
    // A corner on an edge along Z through (10, 0), and beside it.
    const MateAnchor edge = held(1, Kind::Line, corner, {0, 0, 1});
    auto at = point(solve(Mate::Type::Coincident, edge, held(2, Kind::Point, own)), own);
    CHECK(std::hypot(at[0] - 10.0, at[1]) < 1e-5);
    at = point(solve(Mate::Type::Distance, held(2, Kind::Point, own), edge, 3.0), own);
    CHECK(std::hypot(at[0] - 10.0, at[1]) == Approx(3.0).margin(1e-5));
    // A corner in the face z = 5, over it and under it.
    const MateAnchor face = held(1, Kind::Plane, {0, 0, 5}, {0, 0, 1});
    CHECK(point(solve(Mate::Type::Coincident, face, held(2, Kind::Point, own)), own)[2] == Approx(5.0).margin(1e-5));
    CHECK(point(solve(Mate::Type::Distance, face, held(2, Kind::Point, own), 4.0), own)[2] == Approx(9.0).margin(1e-5));
    CHECK(point(solve(Mate::Type::Distance, held(2, Kind::Point, own), face, 4.0, true), own)[2] == Approx(1.0).margin(1e-5));
    // Edge on edge, edge beside edge, edge in a face, even from square to it.
    const MateAnchor mine = held(2, Kind::Line, own, {1, 0, 0});
    Transform t = solve(Mate::Type::Coincident, edge, mine);
    CHECK(std::hypot(point(t, own)[0] - 10.0, point(t, own)[1]) < 1e-5);
    CHECK(std::abs(turned(t, {1, 0, 0})[2]) == Approx(1.0).margin(1e-6));
    t = solve(Mate::Type::Distance, edge, mine, 20.0);
    CHECK(std::hypot(point(t, own)[0] - 10.0, point(t, own)[1]) == Approx(20.0).margin(1e-5));
    CHECK(std::abs(turned(t, {1, 0, 0})[2]) == Approx(1.0).margin(1e-6));
    parts[1].placement = Transform::rotation(0, 1, 0, 1.5707963267948966);
    t = solve(Mate::Type::Coincident, face, mine);
    CHECK(turned(t, {1, 0, 0})[2] == Approx(0.0).margin(1e-6));
    CHECK(point(t, own)[2] == Approx(5.0).margin(1e-5));
    // An edge against a face as one sees it; the axis of an old file against its normal.
    CHECK(turned(solve(Mate::Type::Parallel, face, mine), {1, 0, 0})[2] == Approx(0.0).margin(1e-6));
    CHECK(std::abs(turned(solve(Mate::Type::Perpendicular, face, mine), {1, 0, 0})[2]) == Approx(1.0).margin(1e-6));
    CHECK(turned(solve(Mate::Type::Angle, face, mine, 0.0, false, 30.0), {1, 0, 0})[2] == Approx(0.5).margin(1e-6));
    CHECK(std::abs(turned(solve(Mate::Type::Parallel, face, held(2, Kind::Axis, own, {1, 0, 0}, 3.0)), {1, 0, 0})[2]) == Approx(1.0).margin(1e-6));
    // A corner on an axis.
    at = point(solve(Mate::Type::Concentric, held(1, Kind::Axis, corner, {0, 0, 1}, 6.0), held(2, Kind::Point, own)), own);
    CHECK(std::hypot(at[0] - 10.0, at[1]) < 1e-5);
    CHECK(mateProblem(Mate::Type::Parallel, edge, held(2, Kind::Point, own)) != nullptr);
    CHECK(mateProblem(Mate::Type::Concentric, face, held(2, Kind::Axis, own)) != nullptr);
    CHECK(mateProblem(Mate::Type::Tangent, face, mine) != nullptr);
}

TEST_CASE("an edge gives a mate a line or a circle") {
    geom::Mesh mesh;
    mesh.edges.push_back({0, 0, 0, 0, 0, 40});
    std::vector<float> circle, arc, wave;
    for (int i = 0; i <= 24; ++i) {
        const double a = 2.0 * 3.14159265358979 * i / 24.0;
        circle.insert(circle.end(), {static_cast<float>(20 + 8 * std::cos(a)), 5.0f, static_cast<float>(-3 + 8 * std::sin(a))});
        arc.insert(arc.end(), {static_cast<float>(20 + 8 * std::cos(a / 5)), 5.0f, static_cast<float>(-3 + 8 * std::sin(a / 5))});
        wave.insert(wave.end(), {static_cast<float>(i), static_cast<float>(std::sin(a)), 0.0f});
    }
    mesh.edges.push_back(circle), mesh.edges.push_back(arc), mesh.edges.push_back(wave), mesh.edges.push_back({});
    const auto line = geom::edgeAnchor(mesh, 0);
    REQUIRE(line);
    CHECK(line->kind == MateAnchor::Kind::Line);
    CHECK(line->point[2] == Approx(20.0));
    CHECK(std::abs(line->direction[2]) == Approx(1.0));
    for (const int edge : {1, 2}) {
        const auto round = geom::edgeAnchor(mesh, edge);
        REQUIRE(round);
        CHECK(round->kind == MateAnchor::Kind::Axis);
        CHECK(round->radius == Approx(8.0).margin(1e-3));
        CHECK(round->point[0] == Approx(20.0).margin(1e-3));
        CHECK(round->point[2] == Approx(-3.0).margin(1e-3));
        CHECK(std::abs(round->direction[1]) == Approx(1.0).margin(1e-5));
    }
    CHECK_FALSE(geom::edgeAnchor(mesh, 3));
    CHECK_FALSE(geom::edgeAnchor(mesh, 4));
    CHECK_FALSE(geom::edgeAnchor(mesh, 9));
}
