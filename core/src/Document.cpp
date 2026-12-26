#include "ctrl3d/core/Document.h"

#include <algorithm>
#include <utility>

namespace ctrl3d::core {

std::optional<SketchFrame> planeFrameOf(const Feature& feature) {
    if (feature.type != FeatureType::Plane) {
        return std::nullopt;
    }
    const auto triple = [&](const char* prefix, std::array<double, 3>& out) {
        const char* axes[] = {"X", "Y", "Z"};
        for (std::size_t i = 0; i < 3; ++i) {
            const auto found = feature.params.find(std::string(prefix) + axes[i]);
            if (found == feature.params.end()) {
                return false;
            }
            out[i] = found->second;
        }
        return true;
    };
    std::array<double, 3> origin{}, x{}, y{};
    if (triple("origin", origin) && triple("x", x) && triple("y", y)) {
        return makeFrame(origin, x, y);
    }
    Sketch base;
    if (feature.name == "Top Plane") {
        base.plane = SketchPlane::Top;
    } else if (feature.name == "Right Plane") {
        base.plane = SketchPlane::Right;
    } else if (feature.name != "Front Plane") {
        return std::nullopt;
    }
    return frameOf(base);
}

std::map<std::string, double> planeParams(const SketchFrame& frame) {
    std::map<std::string, double> params;
    const char* axes[] = {"X", "Y", "Z"};
    for (std::size_t i = 0; i < 3; ++i) {
        params[std::string("origin") + axes[i]] = frame.origin[i];
        params[std::string("x") + axes[i]] = frame.x[i];
        params[std::string("y") + axes[i]] = frame.y[i];
    }
    return params;
}

std::string_view toString(FeatureType type) {
    switch (type) {
        case FeatureType::Origin:  return "Origin";
        case FeatureType::Plane:   return "Plane";
        case FeatureType::Sketch:  return "Sketch";
        case FeatureType::Extrude: return "Extrude";
        case FeatureType::Cut:     return "Cut";
        case FeatureType::Revolve: return "Revolve";
        case FeatureType::LinearPattern:   return "LinearPattern";
        case FeatureType::CircularPattern: return "CircularPattern";
        case FeatureType::Mirror:  return "Mirror";
        case FeatureType::Shell:   return "Shell";
        case FeatureType::Hole:    return "Hole";
        case FeatureType::Sweep:   return "Sweep";
        case FeatureType::Loft:    return "Loft";
        case FeatureType::Draft:   return "Draft";
        case FeatureType::Rib:     return "Rib";
        case FeatureType::BaseFlange: return "BaseFlange";
        case FeatureType::EdgeFlange: return "EdgeFlange";
        case FeatureType::SketchedBend: return "SketchedBend";
        case FeatureType::Form: return "Form";
        case FeatureType::FlatPattern: return "FlatPattern";
        case FeatureType::StructuralMember: return "StructuralMember";
        case FeatureType::Thread: return "Thread";
        case FeatureType::Fillet:  return "Fillet";
        case FeatureType::Chamfer: return "Chamfer";
        case FeatureType::Import:  return "Import";
        case FeatureType::Gear:    return "Gear";
        case FeatureType::EndCap:  return "EndCap";
        case FeatureType::Gusset:  return "Gusset";
    }
    return "Feature";
}

std::optional<FeatureType> featureTypeFromString(std::string_view text) {
    for (const FeatureType type :
         {FeatureType::Origin, FeatureType::Plane, FeatureType::Sketch, FeatureType::Extrude,
          FeatureType::Cut, FeatureType::Revolve, FeatureType::LinearPattern,
          FeatureType::CircularPattern, FeatureType::Mirror, FeatureType::Shell, FeatureType::Hole, FeatureType::Sweep, FeatureType::Loft, FeatureType::Draft, FeatureType::Rib, FeatureType::BaseFlange, FeatureType::EdgeFlange, FeatureType::SketchedBend, FeatureType::Form, FeatureType::FlatPattern, FeatureType::StructuralMember, FeatureType::Thread,
          FeatureType::Fillet, FeatureType::Chamfer,
          FeatureType::Import, FeatureType::Gear, FeatureType::EndCap, FeatureType::Gusset}) {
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

const Component* Document::findComponent(ComponentId id) const {
    for (const Component& component : m_components) {
        if (component.id == id) {
            return &component;
        }
    }
    return nullptr;
}

std::optional<std::size_t> Document::componentIndex(ComponentId id) const {
    for (std::size_t i = 0; i < m_components.size(); ++i) {
        if (m_components[i].id == id) {
            return i;
        }
    }
    return std::nullopt;
}

ComponentId Document::addComponent(Component component) {
    component.id = m_nextComponentId++;
    if (component.name.empty()) {
        // The file name without folders and extension, numbered per instance.
        std::string base = component.path;
        const std::size_t slash = base.find_last_of("/\\");
        if (slash != std::string::npos) {
            base = base.substr(slash + 1);
        }
        const std::size_t dot = base.find_last_of('.');
        if (dot != std::string::npos && dot > 0) {
            base = base.substr(0, dot);
        }
        if (base.empty()) {
            base = "Component";
        }
        int instance = 1;
        for (const Component& other : m_components) {
            if (other.path == component.path) {
                ++instance;
            }
        }
        component.name = base + "<" + std::to_string(instance) + ">";
    }
    m_components.push_back(std::move(component));
    m_modified = true;
    return m_components.back().id;
}

bool Document::insertComponent(std::size_t index, Component component) {
    if (component.id == 0 || findComponent(component.id) != nullptr || index > m_components.size()) {
        return false;
    }
    m_nextComponentId = std::max(m_nextComponentId, component.id + 1);
    m_components.insert(m_components.begin() + static_cast<std::ptrdiff_t>(index),
                        std::move(component));
    m_modified = true;
    return true;
}

bool Document::removeComponent(ComponentId id) {
    const auto index = componentIndex(id);
    if (!index) {
        return false;
    }
    m_components.erase(m_components.begin() + static_cast<std::ptrdiff_t>(*index));
    // Its joints go with it.
    std::erase_if(m_joints, [id](const Joint& joint) { return joint.base == id || joint.moving == id; });
    m_modified = true;
    return true;
}

bool Document::setComponent(ComponentId id, Component component) {
    const auto index = componentIndex(id);
    if (!index) {
        return false;
    }
    component.id = id;
    if (!(m_components[*index] == component)) {
        m_components[*index] = std::move(component);
        // What hangs on it by a joint follows; what a joint moves stays put.
        applyJoints(m_components, m_joints);
        m_modified = true;
    }
    return true;
}

bool Document::restoreComponents(std::vector<Component> components) {
    ComponentId next = 1;
    for (std::size_t i = 0; i < components.size(); ++i) {
        if (components[i].id == 0) {
            return false;
        }
        for (std::size_t j = 0; j < i; ++j) {
            if (components[j].id == components[i].id) {
                return false;
            }
        }
        next = std::max(next, components[i].id + 1);
    }
    m_components = std::move(components);
    m_nextComponentId = next;
    m_modified = true;
    return true;
}

const Mate* Document::findMate(MateId id) const {
    for (const Mate& mate : m_mates) {
        if (mate.id == id) {
            return &mate;
        }
    }
    return nullptr;
}

bool Document::setAssembly(std::vector<Component> components, std::vector<Mate> mates) {
    for (std::size_t i = 0; i < components.size(); ++i) {
        for (std::size_t j = 0; j < i; ++j) {
            if (components[i].id != 0 && components[i].id == components[j].id) {
                return false;
            }
        }
    }
    for (std::size_t i = 0; i < mates.size(); ++i) {
        for (std::size_t j = 0; j < i; ++j) {
            if (mates[i].id != 0 && mates[i].id == mates[j].id) {
                return false;
            }
        }
    }
    for (const Component& component : components) {
        m_nextComponentId = std::max(m_nextComponentId, component.id + 1);
    }
    for (Component& component : components) {
        if (component.id == 0) {
            component.id = m_nextComponentId++;
        }
    }
    for (const Mate& mate : mates) {
        m_nextMateId = std::max(m_nextMateId, mate.id + 1);
    }
    for (Mate& mate : mates) {
        if (mate.id == 0) {
            mate.id = m_nextMateId++;
        }
        if (mate.name.empty()) {
            // Named after its kind: "Tangent3".
            mate.name = toString(mate.type) + std::to_string(mate.id);
        }
    }
    // Joints of components that are gone go with them; the rest carry
    // their components to where the bases now are.
    std::vector<Joint> joints = m_joints;
    std::erase_if(joints, [&](const Joint& joint) {
        const auto has = [&](ComponentId id) {
            return std::any_of(components.begin(), components.end(), [&](const Component& c) { return c.id == id; });
        };
        return !has(joint.base) || !has(joint.moving);
    });
    applyJoints(components, joints);
    if (!(components == m_components) || !(mates == m_mates) || !(joints == m_joints)) {
        m_components = std::move(components);
        m_mates = std::move(mates);
        m_joints = std::move(joints);
        m_modified = true;
    }
    return true;
}

const Joint* Document::findJoint(JointId id) const {
    for (const Joint& joint : m_joints) {
        if (joint.id == id) {
            return &joint;
        }
    }
    return nullptr;
}

const Pose* Document::findPose(PoseId id) const {
    for (const Pose& pose : m_poses) {
        if (pose.id == id) {
            return &pose;
        }
    }
    return nullptr;
}

bool Document::setPoses(std::vector<Pose> poses) {
    for (std::size_t i = 0; i < poses.size(); ++i) {
        for (std::size_t j = 0; j < i; ++j) {
            if (poses[i].id != 0 && poses[i].id == poses[j].id) {
                return false;
            }
        }
    }
    for (const Pose& pose : poses) {
        m_nextPoseId = std::max(m_nextPoseId, pose.id + 1);
    }
    for (Pose& pose : poses) {
        if (pose.id == 0) {
            pose.id = m_nextPoseId++;
        }
        if (pose.name.empty()) {
            pose.name = "Pose" + std::to_string(pose.id);
        }
        pose.seconds = std::max(pose.seconds, 0.0);
        pose.hold = std::max(pose.hold, 0.0);
    }
    if (!(poses == m_poses)) {
        m_poses = std::move(poses);
        m_modified = true;
    }
    return true;
}

bool Document::setJoints(std::vector<Joint> joints) {
    for (std::size_t i = 0; i < joints.size(); ++i) {
        for (std::size_t j = 0; j < i; ++j) {
            if ((joints[i].id != 0 && joints[i].id == joints[j].id) || joints[i].moving == joints[j].moving) {
                return false;
            }
        }
    }
    std::erase_if(joints, [&](const Joint& joint) {
        return findComponent(joint.base) == nullptr || findComponent(joint.moving) == nullptr;
    });
    for (const Joint& joint : joints) {
        m_nextJointId = std::max(m_nextJointId, joint.id + 1);
    }
    for (Joint& joint : joints) {
        if (joint.id == 0) {
            joint.id = m_nextJointId++;
        }
        if (joint.name.empty()) {
            joint.name = toString(joint.type) + std::to_string(joint.id);
        }
        joint.value = std::clamp(joint.value, std::min(joint.low, joint.high), std::max(joint.low, joint.high));
    }
    // A driver that is gone frees its joint; drivers may not go in a circle.
    for (Joint& joint : joints) {
        const bool there = std::any_of(joints.begin(), joints.end(), [&](const Joint& each) {
            return each.id == joint.driver && each.id != joint.id;
        });
        if (!there) {
            joint.driver = 0;
        }
    }
    for (const Joint& start : joints) {
        JointId at = start.driver;
        for (std::size_t step = 0; at != 0; ++step) {
            if (step > joints.size()) {
                return false;
            }
            JointId next = 0;
            for (const Joint& each : joints) {
                if (each.id == at) {
                    next = each.driver;
                }
            }
            at = next;
        }
    }
    resolveDrivenJoints(joints);
    std::vector<Component> components = m_components;
    applyJoints(components, joints);
    if (!(joints == m_joints) || !(components == m_components)) {
        m_joints = std::move(joints);
        m_components = std::move(components);
        m_modified = true;
    }
    return true;
}

void Document::setFaceColors(std::map<int, std::uint32_t> colors) {
    if (colors != m_faceColors) {
        m_faceColors = std::move(colors);
        m_modified = true;
    }
}

void Document::setProperties(std::map<std::string, std::string> properties) {
    std::erase_if(properties, [](const auto& each) { return each.first.empty() || each.second.empty(); });
    if (properties != m_properties) {
        m_properties = std::move(properties);
        m_modified = true;
    }
}

void Document::setAppearance(Appearance appearance) {
    if (!(appearance == m_appearance)) {
        m_appearance = std::move(appearance);
        m_modified = true;
    }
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
    // With a flat pattern in the tree: what is made while the sheet is shown flat is made on
    // the flat sheet and follows the flat pattern; everything else belongs to the bent part and
    // goes before it, so that the flat pattern unfolds it too.
    std::size_t at = m_rollback;
    if (feature.type != FeatureType::FlatPattern) {
        for (std::size_t i = m_baseCount; i < m_rollback; ++i) {
            if (m_features[i].type != FeatureType::FlatPattern) {
                continue;
            }
            const bool sheet = feature.type == FeatureType::BaseFlange || feature.type == FeatureType::EdgeFlange ||
                               feature.type == FeatureType::SketchedBend || feature.type == FeatureType::Form;
            if (m_features[i].suppressed || sheet) {
                at = i;
            } else {
                feature.params[kParamOnFlat] = 1.0;
            }
            break;
        }
    }
    m_features.insert(m_features.begin() + static_cast<std::ptrdiff_t>(at), std::move(feature));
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

bool Document::restore(std::vector<Feature> features) {
    std::vector<FeatureId> seen;
    for (std::size_t i = 0; i < m_baseCount; ++i) {
        seen.push_back(m_features[i].id);
    }
    for (const Feature& feature : features) {
        if (feature.id == 0 || std::find(seen.begin(), seen.end(), feature.id) != seen.end()) {
            return false;
        }
        seen.push_back(feature.id);
    }

    m_features.resize(m_baseCount);
    m_counters.clear();
    for (Feature& feature : features) {
        m_nextId = std::max(m_nextId, feature.id + 1);
        // Keep automatic names unique: "Extrude3" means the next is Extrude4.
        const std::string prefix(toString(feature.type));
        if (feature.name.size() > prefix.size() && feature.name.compare(0, prefix.size(), prefix) == 0) {
            const std::string digits = feature.name.substr(prefix.size());
            if (digits.find_first_not_of("0123456789") == std::string::npos && digits.size() < 9) {
                m_counters[feature.type] = std::max(m_counters[feature.type], std::stoi(digits));
            }
        }
        if (feature.type != FeatureType::Sketch) {
            feature.sketch.reset();
        }
        m_features.push_back(std::move(feature));
    }
    // A file from before features could be made on the flat sheet: what follows its flat
    // pattern was made on the bent part, and goes before it.
    for (std::size_t i = m_baseCount; i < m_features.size(); ++i) {
        if (m_features[i].type == FeatureType::FlatPattern) {
            std::stable_partition(m_features.begin() + static_cast<std::ptrdiff_t>(i), m_features.end(),
                                  [](const Feature& f) {
                                      return f.type != FeatureType::FlatPattern && f.params.count(kParamOnFlat) == 0;
                                  });
            break;
        }
    }
    m_rollback = m_features.size();
    m_modified = false;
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

std::vector<FeatureId> Document::order() const {
    std::vector<FeatureId> ids;
    for (std::size_t i = m_baseCount; i < m_features.size(); ++i) {
        ids.push_back(m_features[i].id);
    }
    return ids;
}

bool Document::setOrder(const std::vector<FeatureId>& ids) {
    if (ids.size() != m_features.size() - m_baseCount) {
        return false;
    }
    std::vector<Feature> sorted;
    for (const FeatureId id : ids) {
        const auto found = std::find_if(m_features.begin() + static_cast<std::ptrdiff_t>(m_baseCount), m_features.end(),
                                        [&](const Feature& f) { return f.id == id; });
        if (found == m_features.end() ||
            std::any_of(sorted.begin(), sorted.end(), [&](const Feature& f) { return f.id == id; })) {
            return false;
        }
        sorted.push_back(*found);
    }
    std::copy(sorted.begin(), sorted.end(), m_features.begin() + static_cast<std::ptrdiff_t>(m_baseCount));
    m_modified = true;
    return true;
}

bool Document::moveFeature(FeatureId id, FeatureId before, std::string* why) {
    const auto refuse = [&](const std::string& reason) {
        if (why != nullptr) {
            *why = reason;
        }
        return false;
    };
    // What a feature was made from or stands on: its sketches, the features it repeats, the wall
    // it stands on.
    const auto needs = [](const Feature& feature) {
        std::vector<FeatureId> ids = feature.sketches;
        ids.insert(ids.end(), feature.sources.begin(), feature.sources.end());
        for (const char* key : {"sketch", "parent"}) {
            const auto found = feature.params.find(key);
            if (found != feature.params.end() && found->second > 0.0) {
                ids.push_back(static_cast<FeatureId>(found->second));
            }
        }
        return ids;
    };
    const std::vector<FeatureId> was = order();
    if (std::find(was.begin(), was.end(), id) == was.end() || id == before ||
        (before != 0 && std::find(was.begin(), was.end(), before) == was.end())) {
        return refuse("there is no such feature to move");
    }
    // The feature and the sketches that are its alone go together, as do those of the one it is
    // put before.
    const auto with = [&](FeatureId which) {
        std::vector<FeatureId> block;
        const Feature* feature = find(which);
        for (const FeatureId drawn : feature != nullptr ? needs(*feature) : std::vector<FeatureId>{}) {
            const Feature* sketch = find(drawn);
            if (sketch == nullptr || sketch->type != FeatureType::Sketch) {
                continue;
            }
            bool shared = false;
            for (std::size_t i = m_baseCount; i < m_features.size(); ++i) {
                const std::vector<FeatureId> others = needs(m_features[i]);
                shared = shared || (m_features[i].id != which &&
                                    std::find(others.begin(), others.end(), drawn) != others.end());
            }
            if (!shared) {
                block.push_back(drawn);
            }
        }
        block.push_back(which);
        return block;
    };
    const std::vector<FeatureId> moved = with(id);
    std::vector<FeatureId> rest;
    for (const FeatureId each : was) {
        if (std::find(moved.begin(), moved.end(), each) == moved.end()) {
            rest.push_back(each);
        }
    }
    std::size_t at = rest.size();
    if (before != 0) {
        for (const FeatureId each : with(before)) {
            const auto found = std::find(rest.begin(), rest.end(), each);
            if (found != rest.end()) {
                at = std::min(at, static_cast<std::size_t>(found - rest.begin()));
            }
        }
    }
    std::vector<FeatureId> now(rest.begin(), rest.begin() + static_cast<std::ptrdiff_t>(at));
    for (const FeatureId each : was) {  // the block in the order it had
        if (std::find(moved.begin(), moved.end(), each) != moved.end()) {
            now.push_back(each);
        }
    }
    now.insert(now.end(), rest.begin() + static_cast<std::ptrdiff_t>(at), rest.end());
    if (now == was) {
        return refuse("it is there already");
    }
    // Nothing may come before what it needs.
    for (std::size_t i = 0; i < now.size(); ++i) {
        const Feature* feature = find(now[i]);
        for (const FeatureId needed : needs(*feature)) {
            const auto where = std::find(now.begin(), now.end(), needed);
            if (where != now.end() && static_cast<std::size_t>(where - now.begin()) > i) {
                const Feature* other = find(needed);
                return refuse(feature->name + " is made from " + (other != nullptr ? other->name : "a feature") +
                              ", which would come after it");
            }
        }
    }
    // What works on the body (a cut, a wall, a fillet, a pattern) cannot come before the first
    // feature that makes one, if it did not before.
    const auto firstWorker = [&](const std::vector<FeatureId>& ids, const Feature*& maker) {
        const Feature* worker = nullptr;
        maker = nullptr;
        for (const FeatureId each : ids) {
            const Feature* feature = find(each);
            const bool makes = feature->type == FeatureType::Extrude || feature->type == FeatureType::Revolve ||
                               feature->type == FeatureType::Sweep || feature->type == FeatureType::Loft ||
                               feature->type == FeatureType::BaseFlange || feature->type == FeatureType::Import ||
                               feature->type == FeatureType::StructuralMember || feature->type == FeatureType::Gear;
            if (makes) {
                maker = feature;
                break;
            }
            if (feature->type != FeatureType::Sketch && feature->type != FeatureType::Plane && worker == nullptr) {
                worker = feature;
            }
        }
        return maker != nullptr ? worker : nullptr;
    };
    const Feature* makerBefore = nullptr;
    const Feature* makerNow = nullptr;
    const Feature* early = firstWorker(now, makerNow);
    if (early != nullptr && firstWorker(was, makerBefore) == nullptr) {
        return refuse(early->name + " needs a body to work on: it cannot come before " + makerNow->name);
    }
    return setOrder(now);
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

bool Document::setType(FeatureId id, FeatureType type, std::map<std::string, double> params, std::string name) {
    Feature* feature = findMutable(id);
    if (feature == nullptr || feature->type == FeatureType::Sketch || type == FeatureType::Sketch) {
        return false;
    }
    feature->type = type;
    feature->params = std::move(params);
    feature->name = name.empty() ? autoName(type) : std::move(name);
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

void Document::setDrawing(Drawing drawing) {
    m_drawing = std::move(drawing);
    m_modified = true;
}

}  // namespace ctrl3d::core
