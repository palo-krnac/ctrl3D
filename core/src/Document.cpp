#include "ctrl3d/core/Document.h"

#include <algorithm>
#include <utility>

namespace ctrl3d::core {

std::string_view toString(FeatureType type) {
    switch (type) {
        case FeatureType::Origin:  return "Origin";
        case FeatureType::Plane:   return "Plane";
        case FeatureType::Sketch:  return "Sketch";
        case FeatureType::Extrude: return "Extrude";
        case FeatureType::Cut:     return "Cut";
        case FeatureType::Revolve: return "Revolve";
        case FeatureType::Fillet:  return "Fillet";
        case FeatureType::Chamfer: return "Chamfer";
        case FeatureType::Import:  return "Import";
    }
    return "Feature";
}

std::optional<FeatureType> featureTypeFromString(std::string_view text) {
    for (const FeatureType type :
         {FeatureType::Origin, FeatureType::Plane, FeatureType::Sketch, FeatureType::Extrude,
          FeatureType::Cut, FeatureType::Revolve, FeatureType::Fillet, FeatureType::Chamfer,
          FeatureType::Import}) {
        if (toString(type) == text) {
            return type;
        }
    }
    return std::nullopt;
}

Document::Document(DocumentType type, std::string name)
    : m_type(type), m_name(std::move(name)) {
    if (m_type != DocumentType::Drawing) {
        addFeature(FeatureType::Plane, "Front Plane");
        addFeature(FeatureType::Plane, "Top Plane");
        addFeature(FeatureType::Plane, "Right Plane");
        addFeature(FeatureType::Origin, "Origin");
    }
    m_baseCount = m_features.size();
    m_counters.clear();
    m_modified = false;
}

void Document::setName(std::string name) {
    m_name = std::move(name);
    m_modified = true;
}

const Feature* Document::find(FeatureId id) const {
    auto it = std::find_if(m_features.begin(), m_features.end(),
                           [id](const Feature& f) { return f.id == id; });
    return it == m_features.end() ? nullptr : &*it;
}

Feature* Document::findMutable(FeatureId id) {
    return const_cast<Feature*>(std::as_const(*this).find(id));
}

std::string Document::autoName(FeatureType type) {
    return std::string(toString(type)) + std::to_string(++m_counters[type]);
}

FeatureId Document::addFeature(FeatureType type, std::string name,
                               std::map<std::string, double> params) {
    Feature feature;
    feature.type = type;
    feature.name = std::move(name);
    feature.params = std::move(params);
    return addFeature(std::move(feature));
}

FeatureId Document::addFeature(Feature feature) {
    feature.id = m_nextId++;
    if (feature.name.empty()) {
        feature.name = autoName(feature.type);
    }
    if (feature.type != FeatureType::Sketch) {
        feature.sketch.reset();
    }

    const FeatureId id = feature.id;
    m_features.insert(m_features.begin() + static_cast<std::ptrdiff_t>(m_rollback),
                      std::move(feature));
    ++m_rollback;
    m_modified = true;
    return id;
}

bool Document::removeFeature(FeatureId id) {
    auto it = std::find_if(m_features.begin(), m_features.end(),
                           [id](const Feature& f) { return f.id == id; });
    if (it == m_features.end()) {
        return false;
    }
    const auto index = static_cast<std::size_t>(it - m_features.begin());
    if (index < m_baseCount) {
        return false;
    }
    m_features.erase(it);
    if (index < m_rollback) {
        --m_rollback;
    }
    m_modified = true;
    return true;
}

std::optional<std::size_t> Document::indexOf(FeatureId id) const {
    for (std::size_t i = 0; i < m_features.size(); ++i) {
        if (m_features[i].id == id) {
            return i;
        }
    }
    return std::nullopt;
}

bool Document::insertFeature(std::size_t index, Feature feature, bool beforeRollback) {
    if (index < m_baseCount || index > m_features.size() || feature.id == 0 ||
        find(feature.id) != nullptr) {
        return false;
    }
    if (index < m_rollback || (index == m_rollback && beforeRollback)) {
        ++m_rollback;
    }
    m_nextId = std::max(m_nextId, feature.id + 1);
    m_features.insert(m_features.begin() + static_cast<std::ptrdiff_t>(index), std::move(feature));
    m_modified = true;
    return true;
}

bool Document::rename(FeatureId id, std::string name) {
    Feature* feature = findMutable(id);
    if (feature == nullptr || name.empty()) {
        return false;
    }
    feature->name = std::move(name);
    m_modified = true;
    return true;
}

bool Document::setSuppressed(FeatureId id, bool suppressed) {
    Feature* feature = findMutable(id);
    if (feature == nullptr) {
        return false;
    }
    feature->suppressed = suppressed;
    m_modified = true;
    return true;
}

bool Document::setParams(FeatureId id, std::map<std::string, double> params) {
    Feature* feature = findMutable(id);
    if (feature == nullptr) {
        return false;
    }
    feature->params = std::move(params);
    m_modified = true;
    return true;
}

bool Document::setSketch(FeatureId id, Sketch sketch) {
    Feature* feature = findMutable(id);
    if (feature == nullptr || feature->type != FeatureType::Sketch) {
        return false;
    }
    feature->sketch = std::move(sketch);
    m_modified = true;
    return true;
}

void Document::setRollback(std::size_t position) {
    m_rollback = std::clamp(position, m_baseCount, m_features.size());
}

bool Document::isActive(FeatureId id) const {
    for (std::size_t i = 0; i < m_rollback; ++i) {
        if (m_features[i].id == id) {
            return !m_features[i].suppressed;
        }
    }
    return false;
}

}  // namespace ctrl3d::core
