#include <catch2/catch_test_macros.hpp>

#include <catch2/catch_approx.hpp>

#include <memory>

#include "ctrl3d/core/Document.h"
#include "ctrl3d/core/History.h"

using namespace ctrl3d::core;

TEST_CASE("a new part starts with three planes and the origin") {
    Document doc;
    REQUIRE(doc.type() == DocumentType::Part);
    REQUIRE(doc.features().size() == Document::kBaseFeatureCount);
    CHECK(doc.features()[0].name == "Front Plane");
    CHECK(doc.features()[1].name == "Top Plane");
    CHECK(doc.features()[2].name == "Right Plane");
    CHECK(doc.features()[3].type == FeatureType::Origin);
    CHECK_FALSE(doc.modified());
}

TEST_CASE("a drawing has no base features") {
    Document doc(DocumentType::Drawing, "Drawing1");
    CHECK(doc.features().empty());
}

TEST_CASE("features get automatic names per type") {
    Document doc;
    const FeatureId sketch = doc.addFeature(FeatureType::Sketch);
    const FeatureId extrude1 = doc.addFeature(FeatureType::Extrude, {}, {{"depth", 10.0}});
    const FeatureId extrude2 = doc.addFeature(FeatureType::Extrude);

    CHECK(doc.find(sketch)->name == "Sketch1");
    CHECK(doc.find(extrude1)->name == "Extrude1");
    CHECK(doc.find(extrude2)->name == "Extrude2");
    CHECK(doc.find(extrude1)->params.at("depth") == 10.0);
    CHECK(doc.modified());
}

TEST_CASE("base features cannot be removed, others can") {
    Document doc;
    const FeatureId plane = doc.features()[0].id;
    const FeatureId sketch = doc.addFeature(FeatureType::Sketch);

    CHECK_FALSE(doc.removeFeature(plane));
    CHECK(doc.removeFeature(sketch));
    CHECK(doc.find(sketch) == nullptr);
    CHECK(doc.features().size() == Document::kBaseFeatureCount);
}

TEST_CASE("rollback bar decides which features are active") {
    Document doc;
    const FeatureId sketch = doc.addFeature(FeatureType::Sketch);
    const FeatureId extrude = doc.addFeature(FeatureType::Extrude);
    const FeatureId fillet = doc.addFeature(FeatureType::Fillet);

    doc.setRollback(Document::kBaseFeatureCount + 2);
    CHECK(doc.isActive(sketch));
    CHECK(doc.isActive(extrude));
    CHECK_FALSE(doc.isActive(fillet));

    SECTION("a feature added while rolled back lands before the bar") {
        const FeatureId chamfer = doc.addFeature(FeatureType::Chamfer);
        CHECK(doc.isActive(chamfer));
        CHECK(doc.features().back().id == fillet);
    }

    SECTION("the bar cannot go above the base features") {
        doc.setRollback(0);
        CHECK(doc.rollback() == Document::kBaseFeatureCount);
    }

    SECTION("a suppressed feature is not active") {
        REQUIRE(doc.setSuppressed(sketch, true));
        CHECK_FALSE(doc.isActive(sketch));
    }
}

TEST_CASE("materials give a part its colour and mass") {
    using namespace ctrl3d::core;
    REQUIRE(findMaterial("steel") != nullptr);
    CHECK(findMaterial("unobtainium") == nullptr);

    Appearance look;
    CHECK(displayColor(look) == 0);
    CHECK(massGrams(look, 1000.0) == 0.0);
    look.material = "steel";
    CHECK(displayColor(look) == findMaterial("steel")->color);
    // A steel cube of 10 mm: 1 cm3 at 7.85 g/cm3.
    CHECK(massGrams(look, 1000.0) == Catch::Approx(7.85));
    look.color = 0x00FF8800;  // the user's colour wins and becomes opaque
    CHECK(displayColor(look) == 0xFFFF8800);
}

TEST_CASE("setting the appearance is undoable and marks the document modified") {
    using namespace ctrl3d::core;
    Document doc;
    History history;
    doc.markSaved();
    Appearance look;
    look.material = "aluminium";
    REQUIRE(history.execute(doc, std::make_unique<SetAppearanceCommand>(look)));
    CHECK(doc.appearance().material == "aluminium");
    CHECK(doc.modified());
    history.undo(doc);
    CHECK(doc.appearance().material.empty());
    history.redo(doc);
    CHECK(doc.appearance().material == "aluminium");

    Appearance unknown;
    unknown.material = "unobtainium";
    CHECK_FALSE(history.execute(doc, std::make_unique<SetAppearanceCommand>(unknown)));
    CHECK(doc.appearance().material == "aluminium");
}
