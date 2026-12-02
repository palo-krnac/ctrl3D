#include <catch2/catch_test_macros.hpp>

#include <memory>

#include "ctrl3d/core/History.h"

using namespace ctrl3d::core;

namespace {

FeatureId add(History& history, Document& doc, FeatureType type) {
    auto command = std::make_unique<AddFeatureCommand>(type);
    AddFeatureCommand* raw = command.get();
    REQUIRE(history.execute(doc, std::move(command)));
    return raw->featureId();
}

}  // namespace

TEST_CASE("adding a feature can be undone and redone with the same id") {
    Document doc;
    History history;

    const FeatureId sketch = add(history, doc, FeatureType::Sketch);
    REQUIRE(doc.find(sketch) != nullptr);
    CHECK(history.undoName() == "Add feature");

    REQUIRE(history.undo(doc));
    CHECK(doc.find(sketch) == nullptr);
    CHECK(doc.features().size() == Document::kBaseFeatureCount);
    CHECK(history.canRedo());

    REQUIRE(history.redo(doc));
    REQUIRE(doc.find(sketch) != nullptr);
    CHECK(doc.find(sketch)->name == "Sketch1");
    CHECK(doc.isActive(sketch));
}

TEST_CASE("a removed feature comes back at the same place") {
    Document doc;
    History history;
    const FeatureId sketch = add(history, doc, FeatureType::Sketch);
    const FeatureId extrude = add(history, doc, FeatureType::Extrude);
    const FeatureId fillet = add(history, doc, FeatureType::Fillet);

    REQUIRE(history.execute(doc, std::make_unique<RemoveFeatureCommand>(extrude)));
    CHECK(doc.find(extrude) == nullptr);

    REQUIRE(history.undo(doc));
    REQUIRE(doc.indexOf(extrude).has_value());
    CHECK(*doc.indexOf(sketch) + 1 == *doc.indexOf(extrude));
    CHECK(*doc.indexOf(extrude) + 1 == *doc.indexOf(fillet));
    CHECK(doc.isActive(extrude));
    CHECK(doc.isActive(fillet));
}

TEST_CASE("undoing a removal keeps the feature on its side of the rollback bar") {
    Document doc;
    History history;
    const FeatureId sketch = add(history, doc, FeatureType::Sketch);
    const FeatureId extrude = add(history, doc, FeatureType::Extrude);
    doc.setRollback(Document::kBaseFeatureCount + 1);  // only the sketch is active
    REQUIRE_FALSE(doc.isActive(extrude));

    REQUIRE(history.execute(doc, std::make_unique<RemoveFeatureCommand>(extrude)));
    REQUIRE(history.undo(doc));
    CHECK(doc.isActive(sketch));
    CHECK_FALSE(doc.isActive(extrude));
    CHECK(doc.rollback() == Document::kBaseFeatureCount + 1);
}

TEST_CASE("base features cannot be removed through a command") {
    Document doc;
    History history;
    const FeatureId plane = doc.features()[0].id;

    CHECK_FALSE(history.execute(doc, std::make_unique<RemoveFeatureCommand>(plane)));
    CHECK_FALSE(history.canUndo());
    CHECK(doc.features().size() == Document::kBaseFeatureCount);
}

TEST_CASE("rename and suppress are undoable") {
    Document doc;
    History history;
    const FeatureId sketch = add(history, doc, FeatureType::Sketch);

    REQUIRE(history.execute(doc, std::make_unique<RenameFeatureCommand>(sketch, "Base profile")));
    REQUIRE(history.execute(doc, std::make_unique<SuppressFeatureCommand>(sketch, true)));
    CHECK(doc.find(sketch)->name == "Base profile");
    CHECK_FALSE(doc.isActive(sketch));

    REQUIRE(history.undo(doc));
    CHECK(doc.isActive(sketch));
    REQUIRE(history.undo(doc));
    CHECK(doc.find(sketch)->name == "Sketch1");

    CHECK_FALSE(history.execute(doc, std::make_unique<RenameFeatureCommand>(sketch, "")));
    CHECK(history.canRedo());  // a rejected command does not clear the redo stack
}

TEST_CASE("a new command clears the redo stack") {
    Document doc;
    History history;
    add(history, doc, FeatureType::Sketch);
    REQUIRE(history.undo(doc));
    REQUIRE(history.canRedo());

    add(history, doc, FeatureType::Extrude);
    CHECK_FALSE(history.canRedo());
    CHECK_FALSE(history.redo(doc));
    CHECK(history.undoCount() == 1);
}
