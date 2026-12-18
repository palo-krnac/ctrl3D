#include "ctrl3d/core/History.h"

#include <utility>

namespace ctrl3d::core {

bool History::execute(Document& document, std::unique_ptr<Command> command) {
    if (command == nullptr || !command->redo(document)) {
        return false;
    }
    m_done.push_back(std::move(command));
    m_undone.clear();
    return true;
}

bool History::undo(Document& document) {
    if (m_done.empty()) {
        return false;
    }
    std::unique_ptr<Command> command = std::move(m_done.back());
    m_done.pop_back();
    command->undo(document);
    m_undone.push_back(std::move(command));
    return true;
}

bool History::redo(Document& document) {
    if (m_undone.empty()) {
        return false;
    }
    if (!m_undone.back()->redo(document)) {
        // The document no longer allows this change; later redos depend on it.
        m_undone.clear();
        return false;
    }
    m_done.push_back(std::move(m_undone.back()));
    m_undone.pop_back();
    return true;
}

std::string History::undoName() const {
    return m_done.empty() ? std::string() : m_done.back()->name();
}

std::string History::redoName() const {
    return m_undone.empty() ? std::string() : m_undone.back()->name();
}

void History::clear() {
    m_done.clear();
    m_undone.clear();
}

AddFeatureCommand::AddFeatureCommand(FeatureType type, std::string name,
                                     std::map<std::string, double> params,
                                     std::optional<Sketch> sketch) {
    m_feature.type = type;
    m_feature.name = std::move(name);
    m_feature.params = std::move(params);
    if (type == FeatureType::Sketch) {
        m_feature.sketch = sketch ? std::move(*sketch) : Sketch{};
    }
}

bool AddFeatureCommand::redo(Document& document) {
    if (m_feature.id == 0) {
        // First run: the document assigns the id and the automatic name.
        const FeatureId id = document.addFeature(m_feature);
        m_feature = *document.find(id);
        m_index = *document.indexOf(id);
        return true;
    }
    // Redo: put the same feature back, so its id stays valid for later commands.
    return document.insertFeature(m_index, m_feature, true);
}

void AddFeatureCommand::undo(Document& document) {
    document.removeFeature(m_feature.id);
}

bool DuplicateFeatureCommand::canDuplicate(const Document& document, FeatureId id) {
    const Feature* feature = document.find(id);
    const auto index = document.indexOf(id);
    if (feature == nullptr || !index || *index < Document::kBaseFeatureCount) {
        return false;
    }
    switch (feature->type) {
        case FeatureType::Sketch:
        case FeatureType::Plane:
        case FeatureType::Extrude:
        case FeatureType::Cut:
        case FeatureType::Revolve:
        case FeatureType::Hole:
        case FeatureType::Sweep:
        case FeatureType::Loft:
        case FeatureType::Rib:
        case FeatureType::BaseFlange:
        case FeatureType::SketchedBend:
        case FeatureType::Form:
        case FeatureType::StructuralMember:
            return true;
        default:
            return false;
    }
}

bool DuplicateFeatureCommand::redo(Document& document) {
    if (!m_added.empty()) {
        // Redo: the same copies back in the same places, ids kept.
        for (std::size_t i = 0; i < m_added.size(); ++i) {
            if (!document.insertFeature(m_indices[i], m_added[i], true)) {
                return false;
            }
        }
        return true;
    }
    if (!canDuplicate(document, m_source)) {
        return false;
    }
    Feature copy = *document.find(m_source);
    const auto add = [&](Feature feature) {
        feature.id = 0;
        feature.name.clear();  // an automatic name such as "Sketch3"
        const FeatureId id = document.addFeature(std::move(feature));
        m_added.push_back(*document.find(id));
        m_indices.push_back(*document.indexOf(id));
        return id;
    };
    // The sketches the feature is made from, listed or named by "sketch".
    std::vector<FeatureId> sketches = copy.sketches;
    const auto single = copy.params.find("sketch");
    if (sketches.empty() && single != copy.params.end()) {
        sketches.push_back(static_cast<FeatureId>(single->second));
    }
    std::vector<FeatureId> copies;
    for (const FeatureId sketchId : sketches) {
        const Feature* sketch = document.find(sketchId);
        copies.push_back(sketch != nullptr && sketch->sketch ? add(*sketch) : sketchId);
    }
    if (!copy.sketches.empty()) {
        copy.sketches = copies;
    } else if (!copies.empty()) {
        copy.params["sketch"] = static_cast<double>(copies.front());
    }
    add(std::move(copy));
    return true;
}

void DuplicateFeatureCommand::undo(Document& document) {
    for (auto it = m_added.rbegin(); it != m_added.rend(); ++it) {
        document.removeFeature(it->id);
    }
}

bool RemoveFeatureCommand::redo(Document& document) {
    const Feature* feature = document.find(m_id);
    const auto index = document.indexOf(m_id);
    if (feature == nullptr || !index) {
        return false;
    }
    const Feature copy = *feature;
    const bool beforeRollback = *index < document.rollback();
    if (!document.removeFeature(m_id)) {
        return false;  // base feature
    }
    m_feature = copy;
    m_index = *index;
    m_beforeRollback = beforeRollback;
    return true;
}

void RemoveFeatureCommand::undo(Document& document) {
    document.insertFeature(m_index, m_feature, m_beforeRollback);
}

bool RenameFeatureCommand::redo(Document& document) {
    const Feature* feature = document.find(m_id);
    if (feature == nullptr) {
        return false;
    }
    const std::string oldName = feature->name;
    if (!document.rename(m_id, m_name)) {
        return false;
    }
    m_oldName = oldName;
    return true;
}

void RenameFeatureCommand::undo(Document& document) {
    document.rename(m_id, m_oldName);
}

bool AddComponentCommand::redo(Document& document) {
    if (m_component.id != 0) {
        // Redo after undo: back at the end with the id it had.
        return document.insertComponent(document.components().size(), m_component);
    }
    if (m_component.path.empty()) {
        return false;
    }
    const ComponentId id = document.addComponent(m_component);
    m_component = *document.findComponent(id);
    return true;
}

void AddComponentCommand::undo(Document& document) {
    document.removeComponent(m_component.id);
}

bool RemoveComponentCommand::redo(Document& document) {
    const auto index = document.componentIndex(m_id);
    if (!index) {
        return false;
    }
    m_index = *index;
    m_removed = document.components()[*index];
    m_oldJoints = document.joints();
    return document.removeComponent(m_id);
}

void RemoveComponentCommand::undo(Document& document) {
    document.insertComponent(m_index, m_removed);
    if (!(document.joints() == m_oldJoints)) {
        document.setJoints(m_oldJoints);
    }
}

bool SetComponentCommand::redo(Document& document) {
    const Component* current = document.findComponent(m_id);
    if (current == nullptr) {
        return false;
    }
    m_old = *current;
    return document.setComponent(m_id, m_component);
}

void SetComponentCommand::undo(Document& document) {
    document.setComponent(m_id, m_old);
}

bool SetAssemblyCommand::redo(Document& document) {
    m_oldComponents = document.components();
    m_oldMates = document.mates();
    m_oldJoints = document.joints();
    if (!document.setAssembly(m_components, m_mates)) {
        return false;
    }
    // Keep the ids and names the document gave, so a redo repeats them.
    m_components = document.components();
    m_mates = document.mates();
    return true;
}

void SetAssemblyCommand::undo(Document& document) {
    document.setAssembly(m_oldComponents, m_oldMates);
    if (!(document.joints() == m_oldJoints)) {
        document.setJoints(m_oldJoints);
    }
}

bool SetPosesCommand::redo(Document& document) {
    m_old = document.poses();
    if (!document.setPoses(m_poses)) {
        return false;
    }
    m_poses = document.poses();
    return true;
}

void SetPosesCommand::undo(Document& document) {
    document.setPoses(m_old);
}

bool SetJointsCommand::redo(Document& document) {
    m_oldJoints = document.joints();
    m_oldComponents = document.components();
    if (!m_placements.empty()) {
        // The free components first, so that joints on them (a delta's flange) follow.
        auto components = document.components();
        for (const auto& [id, placement] : m_placements) {
            for (auto& c : components) {
                if (c.id == id) c.placement = placement;
            }
        }
        document.setAssembly(components, document.mates());
    }
    if (!document.setJoints(m_joints)) {
        document.setAssembly(m_oldComponents, document.mates());
        return false;
    }
    m_joints = document.joints();
    return true;
}

void SetJointsCommand::undo(Document& document) {
    document.setJoints(m_oldJoints);
    document.setAssembly(m_oldComponents, document.mates());
}

bool SetAppearanceCommand::redo(Document& document) {
    if (!m_appearance.material.empty() && findMaterial(m_appearance.material) == nullptr) {
        return false;
    }
    m_old = document.appearance();
    document.setAppearance(m_appearance);
    return true;
}

void SetAppearanceCommand::undo(Document& document) {
    document.setAppearance(m_old);
}

bool SetRouteCommand::redo(Document& document) {
    m_old = document.properties();
    if (!m_assembly.redo(document)) {
        return false;
    }
    document.setProperties(m_properties);
    return true;
}

void SetRouteCommand::undo(Document& document) {
    document.setProperties(m_old);
    m_assembly.undo(document);
}

bool SetPropertiesCommand::redo(Document& document) {
    if (document.type() == DocumentType::Drawing) {
        return false;
    }
    m_old = document.properties();
    document.setProperties(m_properties);
    return true;
}

void SetPropertiesCommand::undo(Document& document) {
    document.setProperties(m_old);
}

bool SetDrawingCommand::redo(Document& document) {
    if (document.type() != DocumentType::Drawing) {
        return false;
    }
    m_old = document.drawing();
    document.setDrawing(m_drawing);
    return true;
}

void SetDrawingCommand::undo(Document& document) {
    document.setDrawing(m_old);
}

bool SuppressFeatureCommand::redo(Document& document) {
    const Feature* feature = document.find(m_id);
    if (feature == nullptr) {
        return false;
    }
    m_oldSuppressed = feature->suppressed;
    return document.setSuppressed(m_id, m_suppressed);
}

void SuppressFeatureCommand::undo(Document& document) {
    document.setSuppressed(m_id, m_oldSuppressed);
}

bool SetParamCommand::redo(Document& document) {
    const Feature* feature = document.find(m_id);
    if (feature == nullptr) {
        return false;
    }
    m_oldParams = feature->params;
    std::map<std::string, double> params = m_oldParams;
    params[m_key] = m_value;
    return document.setParams(m_id, std::move(params));
}

void SetParamCommand::undo(Document& document) {
    document.setParams(m_id, m_oldParams);
}

bool SetParamsCommand::redo(Document& document) {
    const Feature* feature = document.find(m_id);
    if (feature == nullptr) {
        return false;
    }
    m_oldParams = feature->params;
    return document.setParams(m_id, m_params);
}

void SetParamsCommand::undo(Document& document) {
    document.setParams(m_id, m_oldParams);
}

bool SetFaceColorCommand::redo(Document& document) {
    m_old = document.faceColors();
    std::map<int, std::uint32_t> colors = m_old;
    for (const int face : m_faces) {
        if (face < 0) {
            continue;
        }
        if (m_color == 0) {
            colors.erase(face);
        } else {
            colors[face] = 0xFF000000u | (m_color & 0xFFFFFFu);
        }
    }
    if (colors == m_old) {
        return false;
    }
    document.setFaceColors(std::move(colors));
    return true;
}

void SetFaceColorCommand::undo(Document& document) {
    document.setFaceColors(m_old);
}

bool MoveFeatureCommand::redo(Document& document) {
    m_old = document.order();
    return document.moveFeature(m_id, m_before, &m_why);
}

void MoveFeatureCommand::undo(Document& document) {
    document.setOrder(m_old);
}

bool ConvertFeatureCommand::redo(Document& document) {
    const Feature* feature = document.find(m_id);
    if (feature == nullptr) {
        return false;
    }
    m_oldType = feature->type;
    m_oldParams = feature->params;
    m_oldName = feature->name;
    if (!document.setType(m_id, m_type, m_params, m_name)) {
        return false;
    }
    m_name = document.find(m_id)->name;
    return true;
}

void ConvertFeatureCommand::undo(Document& document) {
    document.setType(m_id, m_oldType, m_oldParams, m_oldName);
}

bool SheetFromBodyCommand::redo(Document& document) {
    for (const FeatureId id : m_made) {
        document.setSuppressed(id, true);
    }
    if (m_sketch.id == 0) {
        Feature sketch;
        sketch.type = FeatureType::Sketch;
        sketch.sketch = m_outline;
        const FeatureId sketchId = document.addFeature(sketch);
        Feature flange;
        flange.type = FeatureType::BaseFlange;
        flange.sketches = {sketchId};
        flange.params = {{"thickness", m_thickness}, {"flip", m_flip ? 1.0 : 0.0}};
        const FeatureId flangeId = document.addFeature(flange);
        m_sketch = *document.find(sketchId);
        m_flange = *document.find(flangeId);
        m_index = *document.indexOf(sketchId);
        return true;
    }
    return document.insertFeature(m_index, m_sketch, true) && document.insertFeature(m_index + 1, m_flange, true);
}

void SheetFromBodyCommand::undo(Document& document) {
    document.removeFeature(m_flange.id);
    document.removeFeature(m_sketch.id);
    for (const FeatureId id : m_made) {
        document.setSuppressed(id, false);
    }
}

bool SetSketchCommand::redo(Document& document) {
    const Feature* feature = document.find(m_id);
    if (feature == nullptr || feature->type != FeatureType::Sketch) {
        return false;
    }
    m_oldSketch = feature->sketch.value_or(Sketch{});
    return document.setSketch(m_id, m_sketch);
}

void SetSketchCommand::undo(Document& document) {
    document.setSketch(m_id, m_oldSketch);
}

}  // namespace ctrl3d::core
