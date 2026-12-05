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

TEST_CASE("duplicating a feature copies its sketches too, in one undo step") {
    Document doc;
    History history;

    Sketch profile;
    profile.circles.push_back({{0, 0}, 10});
    auto addSketch = std::make_unique<AddFeatureCommand>(FeatureType::Sketch, "",
                                                          std::map<std::string, double>{}, profile);
    AddFeatureCommand* sketchCommand = addSketch.get();
    REQUIRE(history.execute(doc, std::move(addSketch)));
    const FeatureId sketch = sketchCommand->featureId();

    auto addExtrude = std::make_unique<AddFeatureCommand>(
        FeatureType::Extrude, "", std::map<std::string, double>{{"depth", 25.0}});
    addExtrude->setSketches({sketch});
    AddFeatureCommand* extrudeCommand = addExtrude.get();
    REQUIRE(history.execute(doc, std::move(addExtrude)));
    const FeatureId extrude = extrudeCommand->featureId();
    const std::size_t before = doc.features().size();

    auto duplicate = std::make_unique<DuplicateFeatureCommand>(extrude);
    DuplicateFeatureCommand* raw = duplicate.get();
    REQUIRE(history.execute(doc, std::move(duplicate)));
    REQUIRE(doc.features().size() == before + 2);
    const Feature* copy = doc.find(raw->featureId());
    REQUIRE(copy != nullptr);
    CHECK(copy->type == FeatureType::Extrude);
    CHECK(copy->name == "Extrude2");
    CHECK(copy->params.at("depth") == 25.0);
    REQUIRE(copy->sketches.size() == 1);
    CHECK(copy->sketches[0] != sketch);
    const Feature* copiedSketch = doc.find(copy->sketches[0]);
    REQUIRE(copiedSketch != nullptr);
    REQUIRE(copiedSketch->sketch);
    CHECK(copiedSketch->sketch->circles.size() == 1);
    const FeatureId copyId = copy->id;
    const FeatureId copiedSketchId = copiedSketch->id;

    REQUIRE(history.undo(doc));
    CHECK(doc.features().size() == before);
    REQUIRE(history.redo(doc));
    CHECK(doc.features().size() == before + 2);
    CHECK(doc.find(copyId) != nullptr);
    CHECK(doc.find(copiedSketchId) != nullptr);

    // A sketch on its own is copied alone; base features are refused.
    REQUIRE(history.execute(doc, std::make_unique<DuplicateFeatureCommand>(sketch)));
    CHECK(doc.features().size() == before + 3);
    CHECK_FALSE(DuplicateFeatureCommand::canDuplicate(doc, doc.features().front().id));
    CHECK_FALSE(history.execute(doc, std::make_unique<DuplicateFeatureCommand>(doc.features()[1].id)));
}
