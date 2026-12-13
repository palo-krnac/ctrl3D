#pragma once

#include <cstddef>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "ctrl3d/core/Assembly.h"
#include "ctrl3d/core/Drawing.h"
#include "ctrl3d/core/Feature.h"
#include "ctrl3d/core/Material.h"

namespace ctrl3d::core {

enum class DocumentType { Part, Assembly, Drawing };

// A document owns the ordered feature tree. This class has no dependency on
// Qt or on the geometry kernel, so it can be tested and reused on its own.
class Document {
public:
    explicit Document(DocumentType type = DocumentType::Part, std::string name = "Part1");

    DocumentType type() const { return m_type; }
    const std::string& name() const { return m_name; }
    void setName(std::string name);

    const std::vector<Feature>& features() const { return m_features; }
    const Feature* find(FeatureId id) const;

    // Appends a feature at the rollback position. An empty name gets an
    // automatic one such as "Extrude1".
    FeatureId addFeature(FeatureType type, std::string name = {},
                         std::map<std::string, double> params = {});
    // Same, taking every field of the feature except its id.
    FeatureId addFeature(Feature feature);

    // The origin and the three base planes cannot be removed.
    bool removeFeature(FeatureId id);

    // Puts back a feature that was removed earlier, keeping its id. Used by
    // undo. beforeRollback says on which side of the rollback bar it lands
    // when the index is exactly at the bar.
    bool insertFeature(std::size_t index, Feature feature, bool beforeRollback);
    std::optional<std::size_t> indexOf(FeatureId id) const;
    bool rename(FeatureId id, std::string name);
    bool setSuppressed(FeatureId id, bool suppressed);
    bool setParams(FeatureId id, std::map<std::string, double> params);
    // Makes a feature one of another kind, with the parameters of that kind, in its place in
    // the tree and under the same id: a plate that was extruded becomes a base flange. An empty
    // name gives it the next one of its new kind.
    bool setType(FeatureId id, FeatureType type, std::map<std::string, double> params, std::string name = {});
    // Replaces the geometry of a Sketch feature.
    bool setSketch(FeatureId id, Sketch sketch);

    // Replaces everything after the base features with the given ones,
    // keeping their ids, as when a file is opened. Returns false and changes
    // nothing when an id is zero, repeated or taken by a base feature.
    bool restore(std::vector<Feature> features);

    // Moves a feature, with the sketches only it was made from, to stand just before another
    // (0: to the end of the tree). Refused, with the reason in 'why', when something would then
    // come before what it was made from or stands on.
    bool moveFeature(FeatureId id, FeatureId before, std::string* why = nullptr);
    // The features after the base ones, in tree order; and the same ones put in another order.
    std::vector<FeatureId> order() const;
    bool setOrder(const std::vector<FeatureId>& ids);

    // Rollback bar: features [0, rollback) are built, the rest are skipped.
    std::size_t rollback() const { return m_rollback; }
    void setRollback(std::size_t position);
    bool isActive(FeatureId id) const;

    // Components of an assembly, in tree order. Parts have none.
    const std::vector<Component>& components() const { return m_components; }
    const Component* findComponent(ComponentId id) const;
    // Appends a component; an empty name gets one from its file. Returns its id.
    ComponentId addComponent(Component component);
    // Puts back a removed component at its old place, keeping its id (undo).
    bool insertComponent(std::size_t index, Component component);
    std::optional<std::size_t> componentIndex(ComponentId id) const;
    bool removeComponent(ComponentId id);
    // Replaces everything but the id of a component.
    bool setComponent(ComponentId id, Component component);
    // Replaces all components, keeping their ids, as when a file is opened.
    bool restoreComponents(std::vector<Component> components);

    // Mates between the components of an assembly.
    const std::vector<Mate>& mates() const { return m_mates; }
    const Mate* findMate(MateId id) const;
    // Replaces the components and mates of an assembly in one go, keeping the
    // ids they carry; entries with id 0 get a new one, and a mate without a
    // name gets one. Returns false when two entries share an id.
    bool setAssembly(std::vector<Component> components, std::vector<Mate> mates);
    // Joints between the components: see Joint. Setting them (ids and names
    // are given to new ones) moves the components they carry into place;
    // setAssembly does the same after it, so what hangs on a joint follows
    // its base. A joint of a component that is gone is dropped; false when
    // two joints share an id or move the same component.
    const std::vector<Joint>& joints() const { return m_joints; }
    const Joint* findJoint(JointId id) const;
    bool setJoints(std::vector<Joint> joints);
    // Poses of the joints, in the order of the motion. Setting them gives
    // new ones an id and a name; false when two share an id.
    const std::vector<Pose>& poses() const { return m_poses; }
    const Pose* findPose(PoseId id) const;
    bool setPoses(std::vector<Pose> poses);

    // Material and colour of the part.
    const Appearance& appearance() const { return m_appearance; }
    void setAppearance(Appearance appearance);
    // Faces given a colour of their own (0xFFRRGGBB), by the number of the face in the body.
    const std::map<int, std::uint32_t>& faceColors() const { return m_faceColors; }
    void setFaceColors(std::map<int, std::uint32_t> colors);

    // Custom properties of a part or an assembly (part number, description, supplier...), for
    // drawings to write in notes and the title block. An empty value removes one.
    const std::map<std::string, std::string>& properties() const { return m_properties; }
    void setProperties(std::map<std::string, std::string> properties);

    // The sheets and views of a drawing. Parts and assemblies have an empty one.
    const Drawing& drawing() const { return m_drawing; }
    void setDrawing(Drawing drawing);
    bool modified() const { return m_modified; }
    void markSaved() { m_modified = false; }

    // Number of features every new part starts with (origin + 3 planes).
    static constexpr std::size_t kBaseFeatureCount = 4;

private:
    Feature* findMutable(FeatureId id);
    std::string autoName(FeatureType type);

    DocumentType m_type;
    std::string m_name;
    Appearance m_appearance;
    std::map<int, std::uint32_t> m_faceColors;
    std::map<std::string, std::string> m_properties;
    std::vector<Component> m_components;
    ComponentId m_nextComponentId = 1;
    std::vector<Mate> m_mates;
    MateId m_nextMateId = 1;
    std::vector<Joint> m_joints;
    JointId m_nextJointId = 1;
    std::vector<Pose> m_poses;
    Drawing m_drawing;
    PoseId m_nextPoseId = 1;
    std::vector<Feature> m_features;
    std::map<FeatureType, int> m_counters;
    std::size_t m_rollback = 0;
    std::size_t m_baseCount = 0;
    FeatureId m_nextId = 1;
    bool m_modified = false;
};

}  // namespace ctrl3d::core
