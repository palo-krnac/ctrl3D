#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <filesystem>
#include <string>

#include "ctrl3d/core/Document.h"
#include "ctrl3d/core/Material.h"
#include "ctrl3d/io/DocumentFile.h"
#include "ctrl3d/io/Xlsx.h"
#include "../io/src/Zip.h"

using namespace ctrl3d::core;
using Catch::Approx;

namespace {

// A plate with a dimensioned hole, an extrude, a cut, a fillet and an import.
Document sampleDocument() {
    Document doc(DocumentType::Part, "Držiak");

    Feature plate;
    plate.type = FeatureType::Sketch;
    plate.sketch = Sketch{};
    plate.sketch->lines = {{{0, 0}, {100, 0}}, {{100, 0}, {100, 60}}, {{100, 60}, {0, 60}}, {{0, 60}, {0, 0}}};
    for (int i = 0; i < 4; ++i) {
        SketchConstraint constraint;
        constraint.type = i % 2 == 0 ? ConstraintType::Horizontal : ConstraintType::Vertical;
        constraint.entity = i;
        plate.sketch->constraints.push_back(constraint);
    }
    SketchConstraint width;
    width.type = ConstraintType::Length;
    width.entity = 0;
    width.value = 100.0;
    width.label = {50.0, -12.5};
    plate.sketch->constraints.push_back(width);
    const FeatureId plateId = doc.addFeature(plate);

    Feature extrude;
    extrude.type = FeatureType::Extrude;
    extrude.sketches = {plateId};
    extrude.params = {{"depth", 40.0}};
    doc.addFeature(extrude);

    Feature hole;
    hole.type = FeatureType::Sketch;
    hole.sketch = Sketch{};
    hole.sketch->plane = SketchPlane::Top;
    hole.sketch->offset = 60.0;
    hole.sketch->flipped = true;
    hole.sketch->circles.push_back({{50, -20}, 7.5});
    SketchConstraint diameter;
    diameter.type = ConstraintType::Diameter;
    diameter.entity = 0;
    diameter.value = 15.0;
    diameter.label = {70.0, -5.0};
    hole.sketch->constraints.push_back(diameter);
    SketchConstraint distance;
    distance.type = ConstraintType::DistanceX;
    distance.a = {PointKind::Origin, -1};
    distance.b = {PointKind::CircleCenter, 0};
    distance.value = 50.0;
    distance.label = {25.0, 10.0};
    hole.sketch->constraints.push_back(distance);
    const FeatureId holeId = doc.addFeature(hole);

    Feature cut;
    cut.type = FeatureType::Cut;
    cut.name = "Diera pre skrutku";
    cut.sketches = {holeId};
    cut.params = {{"depth", 10.0}, {"through", 1.0}};
    doc.addFeature(cut);

    Feature fillet;
    fillet.type = FeatureType::Fillet;
    fillet.params = {{"radius", 2.0}};
    fillet.edges = {0, 3, 7};
    fillet.suppressed = true;
    doc.addFeature(fillet);

    Feature stepFile;
    stepFile.type = FeatureType::Import;
    stepFile.path = "C:/modely/ložisko.step";
    doc.addFeature(stepFile);
    return doc;
}

}  // namespace

TEST_CASE("a document survives a round trip through JSON") {
    const Document original = sampleDocument();
    const std::string text = ctrl3d::io::toJson(original);

    Document loaded;
    std::string error;
    REQUIRE(ctrl3d::io::fromJson(text, loaded, error));
    CHECK(error.empty());
    CHECK(loaded.name() == "Držiak");
    CHECK_FALSE(loaded.modified());
    REQUIRE(loaded.features().size() == original.features().size());

    for (std::size_t i = 0; i < original.features().size(); ++i) {
        const Feature& a = original.features()[i];
        const Feature& b = loaded.features()[i];
        CHECK(a.id == b.id);
        CHECK(a.type == b.type);
        CHECK(a.name == b.name);
        CHECK(a.suppressed == b.suppressed);
        CHECK(a.params == b.params);
        CHECK(a.edges == b.edges);
        CHECK(a.sketches == b.sketches);
        CHECK(a.path == b.path);
        REQUIRE(a.sketch.has_value() == b.sketch.has_value());
    }

    const Sketch& hole = *loaded.features()[6].sketch;
    CHECK(hole.plane == SketchPlane::Top);
    CHECK(hole.offset == 60.0);
    CHECK(hole.flipped);
    REQUIRE(hole.circles.size() == 1);
    CHECK(hole.circles[0].radius == 7.5);
    REQUIRE(hole.constraints.size() == 2);
    CHECK(hole.constraints[0].type == ConstraintType::Diameter);
    CHECK(hole.constraints[0].value == 15.0);
    CHECK(hole.constraints[0].label.x == 70.0);
    CHECK(hole.constraints[1].b.kind == PointKind::CircleCenter);

    const Sketch& plate = *loaded.features()[4].sketch;
    CHECK(plate.lines.size() == 4);
    CHECK(plate.constraints.size() == 5);
    CHECK(plate.constraints[4].label.y == -12.5);

    // Saving what was loaded gives the same text.
    CHECK(ctrl3d::io::toJson(loaded) == text);
}

TEST_CASE("new features after loading get fresh ids and names") {
    Document loaded;
    std::string error;
    REQUIRE(ctrl3d::io::fromJson(ctrl3d::io::toJson(sampleDocument()), loaded, error));

    FeatureId highest = 0;
    for (const Feature& feature : loaded.features()) {
        highest = std::max(highest, feature.id);
    }
    const FeatureId sketch = loaded.addFeature(FeatureType::Sketch);
    const FeatureId extrude = loaded.addFeature(FeatureType::Extrude);
    CHECK(sketch > highest);
    CHECK(loaded.find(sketch)->name == "Sketch3");
    CHECK(loaded.find(extrude)->name == "Extrude2");
}

TEST_CASE("bad files are rejected with a reason and leave the document alone") {
    Document doc;
    doc.addFeature(FeatureType::Sketch);
    std::string error;

    CHECK_FALSE(ctrl3d::io::fromJson("this is not json", doc, error));
    CHECK_FALSE(error.empty());
    CHECK_FALSE(ctrl3d::io::fromJson(R"({"format":"other"})", doc, error));
    CHECK_FALSE(ctrl3d::io::fromJson(R"({"format":"ctrl3d","version":99,"features":[]})", doc, error));
    CHECK(error.find("newer") != std::string::npos);
    CHECK_FALSE(ctrl3d::io::fromJson(
        R"({"format":"ctrl3d","version":1,"features":[{"id":9,"type":"Bogus","name":"x"}]})", doc,
        error));
    CHECK_FALSE(ctrl3d::io::fromJson(
        R"({"format":"ctrl3d","version":1,"features":[
            {"id":9,"type":"Sketch","name":"a"},{"id":9,"type":"Sketch","name":"b"}]})",
        doc, error));
    CHECK_FALSE(ctrl3d::io::fromJson(
        R"({"format":"ctrl3d","version":1,"features":[{"id":9,"type":"Sketch","name":"a",
            "sketch":{"plane":"Front","lines":[[0,0,1,1]],
                      "constraints":[{"type":"Length","entity":5,"value":3}]}}]})",
        doc, error));

    CHECK(doc.features().size() == Document::kBaseFeatureCount + 1);
}

TEST_CASE("documents are saved to and loaded from a file") {
    const std::string path =
        (std::filesystem::temp_directory_path() / "ctrl3d_io_test.ctrl3d").string();
    std::string error;
    REQUIRE(ctrl3d::io::save(sampleDocument(), path, error));

    Document loaded;
    REQUIRE(ctrl3d::io::load(path, loaded, error));
    CHECK(loaded.features().size() == sampleDocument().features().size());
    std::filesystem::remove(path);

    CHECK_FALSE(ctrl3d::io::load(path, loaded, error));
    CHECK_FALSE(error.empty());
}

TEST_CASE("sketch relations survive a round trip") {
    Sketch sketch;
    sketch.lines = {{{0, 5}, {10, 5}}, {{0, 10}, {10, 10}}};
    sketch.circles = {{{5, 20}, 2}, {{5, 20}, 4}};
    const auto relation = [](ConstraintType type, int first, int second) {
        SketchConstraint constraint;
        constraint.type = type;
        constraint.entity = first;
        constraint.entity2 = second;
        return constraint;
    };
    sketch.constraints.push_back(relation(ConstraintType::Parallel, 0, 1));
    sketch.constraints.push_back(relation(ConstraintType::Concentric, 0, 1));
    sketch.constraints.push_back(relation(ConstraintType::Tangent, 1, 0));
    SketchConstraint join;
    join.type = ConstraintType::Coincident;
    join.a = {PointKind::LineEnd, 0};
    join.b = {PointKind::CircleCenter, 1};
    sketch.constraints.push_back(join);

    Document original;
    Feature feature;
    feature.type = FeatureType::Sketch;
    feature.name = "Sketch1";
    feature.sketch = sketch;
    original.addFeature(feature);

    Document loaded;
    std::string error;
    REQUIRE(ctrl3d::io::fromJson(ctrl3d::io::toJson(original), loaded, error));
    REQUIRE(loaded.features().back().sketch.has_value());
    const Sketch& read = *loaded.features().back().sketch;
    REQUIRE(read.constraints.size() == 4);
    CHECK(read.constraints[0].type == ConstraintType::Parallel);
    CHECK(read.constraints[0].entity2 == 1);
    CHECK(read.constraints[2].type == ConstraintType::Tangent);
    CHECK(read.constraints[2].entity == 1);
    CHECK(read.constraints[2].entity2 == 0);
    CHECK(read.constraints[3].b.kind == PointKind::CircleCenter);
    CHECK(read.constraints[3].b.index == 1);
}

TEST_CASE("material and colour survive a round trip") {
    Document original;
    ctrl3d::core::Appearance look;
    look.material = "brass";
    look.color = 0xFF112233;
    original.setAppearance(look);

    Document loaded;
    std::string error;
    REQUIRE(ctrl3d::io::fromJson(ctrl3d::io::toJson(original), loaded, error));
    CHECK(loaded.appearance().material == "brass");
    CHECK(loaded.appearance().color == 0xFF112233);
    CHECK_FALSE(loaded.modified());

    // A plain part stores no appearance at all.
    CHECK(ctrl3d::io::toJson(Document()).find("appearance") == std::string::npos);
}

TEST_CASE("the new dimension types survive a round trip through JSON") {
    Document doc(DocumentType::Part, "Angles");
    Feature feature;
    feature.type = FeatureType::Sketch;
    feature.sketch = Sketch{};
    feature.sketch->lines = {{{0, 0}, {100, 0}}, {{0, 0}, {50, 50}}};
    SketchConstraint angle;
    angle.type = ConstraintType::Angle;
    angle.entity = 0;
    angle.entity2 = 1;
    angle.value = 135.0;
    angle.sector = 1;
    angle.label = {-20.0, 15.0};
    feature.sketch->constraints.push_back(angle);
    SketchConstraint gap;
    gap.type = ConstraintType::LineDistance;
    gap.entity = 0;
    gap.a = {PointKind::LineEnd, 1};
    gap.value = 50.0;
    feature.sketch->constraints.push_back(gap);
    SketchConstraint aligned;
    aligned.type = ConstraintType::Distance;
    aligned.a = {PointKind::Origin, -1};
    aligned.b = {PointKind::LineEnd, 1};
    aligned.value = 70.7;
    feature.sketch->constraints.push_back(aligned);
    feature.sketch->constraints.back().driven = true;  // the aligned distance only reports
    feature.sketch->supportFace = 3;
    SketchConstraint fromEdge;
    fromEdge.type = ConstraintType::EdgeDistance;
    fromEdge.a = {PointKind::LineEnd, 1, {}};
    fromEdge.b = {PointKind::Fixed, -1, {5.0, 80.0}, {ModelRef::Part::Edge, 7}};
    fromEdge.axis = {60.0, -2.5};
    fromEdge.value = 30.0;
    feature.sketch->constraints.push_back(fromEdge);
    doc.addFeature(feature);

    Document loaded;
    std::string error;
    REQUIRE(ctrl3d::io::fromJson(ctrl3d::io::toJson(doc), loaded, error));
    const Sketch& sketch = *loaded.features().back().sketch;
    REQUIRE(sketch.constraints.size() == 4);
    CHECK(sketch.constraints[3].type == ConstraintType::EdgeDistance);
    CHECK(sketch.constraints[3].b.kind == PointKind::Fixed);
    CHECK(sketch.constraints[3].b.at.y == 80.0);
    CHECK(sketch.constraints[3].axis.x == 60.0);
    CHECK(sketch.constraints[3].axis.y == -2.5);
    CHECK(sketch.constraints[2].driven);
    CHECK_FALSE(sketch.constraints[0].driven);
    CHECK(sketch.supportFace == 3);
    CHECK(sketch.constraints[3].b.model.part == ModelRef::Part::Edge);
    CHECK(sketch.constraints[3].b.model.edge == 7);
    CHECK(sketch.constraints[0].type == ConstraintType::Angle);
    CHECK(sketch.constraints[0].entity2 == 1);
    CHECK(sketch.constraints[0].sector == 1);
    CHECK(sketch.constraints[0].value == 135.0);
    CHECK(sketch.constraints[1].type == ConstraintType::LineDistance);
    CHECK(sketch.constraints[1].entity == 0);
    CHECK(sketch.constraints[1].a.kind == PointKind::LineEnd);
    CHECK(sketch.constraints[2].type == ConstraintType::Distance);
    CHECK(sketch.constraints[2].b.index == 1);
}

TEST_CASE("a part's opacity is kept and carried in its colour's alpha") {
    ctrl3d::core::Document part(ctrl3d::core::DocumentType::Part, "Cover");
    ctrl3d::core::Appearance look;
    look.material = "aluminium";
    look.opacity = 40;
    part.setAppearance(look);
    const std::uint32_t shown = ctrl3d::core::displayColor(part.appearance());
    CHECK((shown >> 24) == 40u * 255u / 100u);
    look.opacity = 100;
    CHECK((ctrl3d::core::displayColor(look) >> 24) == 0xFFu);
    const std::string path = (std::filesystem::temp_directory_path() / "ctrl3d_opacity.ctrl3d").string();
    std::string error;
    REQUIRE(ctrl3d::io::save(part, path, error));
    ctrl3d::core::Document loaded;
    REQUIRE(ctrl3d::io::load(path, loaded, error));
    CHECK(loaded.appearance().opacity == 40);
    std::filesystem::remove(path);
}

TEST_CASE("a spreadsheet is written as an xlsx workbook") {
    using namespace ctrl3d::io;
    XlsxSheet sheet;
    sheet.name = "Weld log L/1";
    sheet.rows = {{std::string("Weld"), std::string("OD mm")}, {std::string("W1 & <shop>"), 88.9}};
    const std::string bytes = xlsxBytes({sheet, XlsxSheet{"MTO", {{std::string("Item")}}}});
    const std::filesystem::path path = std::filesystem::temp_directory_path() / "ctrl3d_test.xlsx";
    std::string error;
    REQUIRE(writeXlsx(path.string(), {sheet}, error));
    ZipArchive zip;
    REQUIRE(zip.openBytes(std::vector<unsigned char>(bytes.begin(), bytes.end()), error));
    const auto names = zip.names();
    for (const char* n : {"[Content_Types].xml", "xl/workbook.xml", "xl/worksheets/sheet1.xml", "xl/worksheets/sheet2.xml", "xl/styles.xml"}) {
        CHECK(std::find(names.begin(), names.end(), n) != names.end());
    }
    std::string content;
    REQUIRE(zip.read("xl/worksheets/sheet1.xml", content, error));
    CHECK(content.find("W1 &amp; &lt;shop&gt;") != std::string::npos);
    CHECK(content.find("<v>88.9</v>") != std::string::npos);
    std::string workbook;
    REQUIRE(zip.read("xl/workbook.xml", workbook, error));
    CHECK(workbook.find("name=\"Weld log L1\"") != std::string::npos);  // no slash in a sheet's name
    std::filesystem::remove(path);
}
