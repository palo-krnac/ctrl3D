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
    return document.removeComponent(m_id);
}

void RemoveComponentCommand::undo(Document& document) {
    document.insertComponent(m_index, m_removed);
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
