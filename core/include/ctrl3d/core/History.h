#pragma once

#include <cstddef>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "ctrl3d/core/Document.h"

namespace ctrl3d::core {

// One undoable change of a document. Every edit made from the UI goes
// through a command, so that Undo and Redo work for all of them.
class Command {
public:
    virtual ~Command() = default;

    // Short English name, for example "Add feature". The UI translates it.
    virtual std::string name() const = 0;

    // Applies the change. Called for the first execution and for every redo.
    // Returns false when the change cannot be applied; the document must
    // then be left untouched.
    virtual bool redo(Document& document) = 0;
    virtual void undo(Document& document) = 0;
};

// Undo and redo stacks of one document.
class History {
public:
    // Runs the command and, when it succeeds, makes it undoable. A new
    // command clears the redo stack.
    bool execute(Document& document, std::unique_ptr<Command> command);

    bool canUndo() const { return !m_done.empty(); }
    bool canRedo() const { return !m_undone.empty(); }
    bool undo(Document& document);
    bool redo(Document& document);

    // Name of the command the next undo or redo would affect, or empty.
    std::string undoName() const;
    std::string redoName() const;

    std::size_t undoCount() const { return m_done.size(); }
    void clear();

private:
    std::vector<std::unique_ptr<Command>> m_done;
    std::vector<std::unique_ptr<Command>> m_undone;
};

class AddFeatureCommand final : public Command {
public:
    explicit AddFeatureCommand(FeatureType type, std::string name = {},
                               std::map<std::string, double> params = {},
                               std::optional<Sketch> sketch = std::nullopt);

    std::string name() const override { return "Add feature"; }
    bool redo(Document& document) override;
    void undo(Document& document) override;

    // Sketches an Extrude or Cut uses. Call before the command runs.
    void setSketches(std::vector<FeatureId> sketches) { m_feature.sketches = std::move(sketches); }

    // Features a pattern or mirror repeats. Call before the command runs.
    void setSources(std::vector<FeatureId> sources) { m_feature.sources = std::move(sources); }

    // File an Import feature reads. Call before the command runs.
    void setPath(std::string path) { m_feature.path = std::move(path); }

    // Edges a Fillet or Chamfer applies to. Call before the command runs.
    void setEdges(std::vector<int> edges) { m_feature.edges = std::move(edges); }

    // Faces a Shell opens. Call before the command runs.
    void setFaces(std::vector<int> faces) { m_feature.faces = std::move(faces); }

    // Id of the added feature; 0 until the command has run.
    FeatureId featureId() const { return m_feature.id; }

private:
    Feature m_feature;
    std::size_t m_index = 0;
};

class RemoveFeatureCommand final : public Command {
public:
    explicit RemoveFeatureCommand(FeatureId id) : m_id(id) {}

    std::string name() const override { return "Delete feature"; }
    bool redo(Document& document) override;
    void undo(Document& document) override;

private:
    FeatureId m_id;
    Feature m_feature;
    std::size_t m_index = 0;
    bool m_beforeRollback = false;
};

// Adds a copy of a sketch, a reference plane or a feature made from sketches
// (extrude, cut, revolve, hole, sweep, loft). A feature gets copies of its
// sketches too, so the copy can be changed without touching the original.
// Refused for the base features and for features that only make sense on the
// body they were made on (fillet, shell, patterns...).
class DuplicateFeatureCommand final : public Command {
public:
    explicit DuplicateFeatureCommand(FeatureId id) : m_source(id) {}

    std::string name() const override { return "Duplicate feature"; }
    bool redo(Document& document) override;
    void undo(Document& document) override;

    // Id of the copy; 0 until the command has run.
    FeatureId featureId() const { return m_added.empty() ? 0 : m_added.back().id; }

    static bool canDuplicate(const Document& document, FeatureId id);

private:
    FeatureId m_source;
    std::vector<Feature> m_added;       // the copies, sketches first
    std::vector<std::size_t> m_indices;  // where each one sits
};

class RenameFeatureCommand final : public Command {
public:
    RenameFeatureCommand(FeatureId id, std::string name) : m_id(id), m_name(std::move(name)) {}

    std::string name() const override { return "Rename feature"; }
    bool redo(Document& document) override;
    void undo(Document& document) override;

private:
    FeatureId m_id;
    std::string m_name;
    std::string m_oldName;
};

// Places a new component in an assembly.
class AddComponentCommand final : public Command {
public:
    explicit AddComponentCommand(Component component) : m_component(std::move(component)) {}

    std::string name() const override { return "Insert component"; }
    bool redo(Document& document) override;
    void undo(Document& document) override;
    ComponentId id() const { return m_component.id; }

private:
    Component m_component;
};

class RemoveComponentCommand final : public Command {
public:
    explicit RemoveComponentCommand(ComponentId id) : m_id(id) {}

    std::string name() const override { return "Remove component"; }
    bool redo(Document& document) override;
    void undo(Document& document) override;

private:
    ComponentId m_id;
    Component m_removed;
    std::size_t m_index = 0;
    std::vector<Joint> m_oldJoints;  // its joints go with it and come back with it
};

// Changes a component: its placement, name, colour, fixed or hidden state.
class SetComponentCommand final : public Command {
public:
    SetComponentCommand(ComponentId id, Component component)
        : m_id(id), m_component(std::move(component)) {}

    std::string name() const override { return "Change component"; }
    bool redo(Document& document) override;
    void undo(Document& document) override;

private:
    ComponentId m_id;
    Component m_component;
    Component m_old;
};

// Replaces the components and mates of an assembly: adding or removing a
// mate, moving components to where their mates put them, and so on.
class SetAssemblyCommand final : public Command {
public:
    SetAssemblyCommand(std::vector<Component> components, std::vector<Mate> mates,
                       std::string name = "Change assembly")
        : m_components(std::move(components)), m_mates(std::move(mates)), m_name(std::move(name)) {}

    std::string name() const override { return m_name; }
    bool redo(Document& document) override;
    void undo(Document& document) override;

private:
    std::vector<Component> m_components;
    std::vector<Mate> m_mates;
    std::vector<Component> m_oldComponents;
    std::vector<Mate> m_oldMates;
    std::vector<Joint> m_oldJoints;  // a removed component takes its joints along
    std::string m_name;
};

// Replaces the poses of an assembly: one saved, renamed, retimed or removed.
class SetPosesCommand final : public Command {
public:
    explicit SetPosesCommand(std::vector<Pose> poses, std::string name = "Change poses")
        : m_poses(std::move(poses)), m_name(std::move(name)) {}

    std::string name() const override { return m_name; }
    bool redo(Document& document) override;
    void undo(Document& document) override;

private:
    std::vector<Pose> m_poses;
    std::vector<Pose> m_old;
    std::string m_name;
};

// Replaces the joints of an assembly (a new joint, a new value or limits, one
// removed); the components they carry move with them.
class SetJointsCommand final : public Command {
public:
    explicit SetJointsCommand(std::vector<Joint> joints, std::string name = "Change joints")
        : m_joints(std::move(joints)), m_name(std::move(name)) {}
    // With components no joint places set too (a delta robot's rods and platform).
    SetJointsCommand(std::vector<Joint> joints, std::string name, std::vector<std::pair<ComponentId, Transform>> placements)
        : m_joints(std::move(joints)), m_name(std::move(name)), m_placements(std::move(placements)) {}

    std::string name() const override { return m_name; }
    bool redo(Document& document) override;
    void undo(Document& document) override;

private:
    std::vector<Joint> m_joints;
    std::vector<Joint> m_oldJoints;
    std::vector<Component> m_oldComponents;
    std::string m_name;
    std::vector<std::pair<ComponentId, Transform>> m_placements;
};

// Changes the material and colour of the part.
class SetAppearanceCommand final : public Command {
public:
    explicit SetAppearanceCommand(Appearance appearance) : m_appearance(std::move(appearance)) {}

    std::string name() const override { return "Set appearance"; }
    bool redo(Document& document) override;
    void undo(Document& document) override;

private:
    Appearance m_appearance;
    Appearance m_old;
};

// The custom properties of a part or an assembly, all at once.
// An assembly's components and mates with its properties at once: a pipe route, whose parts and
// definition change together.
class SetRouteCommand final : public Command {
public:
    SetRouteCommand(std::vector<Component> components, std::vector<Mate> mates, std::map<std::string, std::string> properties,
                    std::string name)
        : m_assembly(std::move(components), std::move(mates), name), m_properties(std::move(properties)), m_name(std::move(name)) {}

    std::string name() const override { return m_name; }
    bool redo(Document& document) override;
    void undo(Document& document) override;

private:
    SetAssemblyCommand m_assembly;
    std::map<std::string, std::string> m_properties;
    std::map<std::string, std::string> m_old;
    std::string m_name;
};

class SetPropertiesCommand final : public Command {
public:
    explicit SetPropertiesCommand(std::map<std::string, std::string> properties) : m_properties(std::move(properties)) {}

    std::string name() const override { return "Set properties"; }
    bool redo(Document& document) override;
    void undo(Document& document) override;

private:
    std::map<std::string, std::string> m_properties;
    std::map<std::string, std::string> m_old;
};

// Any change of a drawing's sheets and views: the drawing as it is to be, with a name for the
// Undo menu ("Add view", "Move view", ...).
class SetDrawingCommand final : public Command {
public:
    SetDrawingCommand(Drawing drawing, std::string name) : m_drawing(std::move(drawing)), m_name(std::move(name)) {}

    std::string name() const override { return m_name; }
    bool redo(Document& document) override;
    void undo(Document& document) override;

private:
    Drawing m_drawing;
    Drawing m_old;
    std::string m_name;
};

class SuppressFeatureCommand final : public Command {
public:
    SuppressFeatureCommand(FeatureId id, bool suppressed) : m_id(id), m_suppressed(suppressed) {}

    std::string name() const override { return m_suppressed ? "Suppress" : "Unsuppress"; }
    bool redo(Document& document) override;
    void undo(Document& document) override;

private:
    FeatureId m_id;
    bool m_suppressed;
    bool m_oldSuppressed = false;
};

// Changes one numeric parameter of a feature, for example an extrude depth.
class SetParamCommand final : public Command {
public:
    SetParamCommand(FeatureId id, std::string key, double value)
        : m_id(id), m_key(std::move(key)), m_value(value) {}

    std::string name() const override { return "Edit feature"; }
    bool redo(Document& document) override;
    void undo(Document& document) override;

private:
    FeatureId m_id;
    std::string m_key;
    double m_value;
    std::map<std::string, double> m_oldParams;
};

// Replaces all numeric parameters of a feature in one undo step.
class SetParamsCommand final : public Command {
public:
    SetParamsCommand(FeatureId id, std::map<std::string, double> params)
        : m_id(id), m_params(std::move(params)) {}

    std::string name() const override { return "Edit feature"; }
    bool redo(Document& document) override;
    void undo(Document& document) override;

private:
    FeatureId m_id;
    std::map<std::string, double> m_params;
    std::map<std::string, double> m_oldParams;
};

// Gives faces of the body a colour of their own, or (colour 0) takes it from them again.
class SetFaceColorCommand final : public Command {
public:
    SetFaceColorCommand(std::vector<int> faces, std::uint32_t color) : m_faces(std::move(faces)), m_color(color) {}

    std::string name() const override { return "Colour faces"; }
    bool redo(Document& document) override;
    void undo(Document& document) override;

private:
    std::vector<int> m_faces;
    std::uint32_t m_color;
    std::map<int, std::uint32_t> m_old;
};

// Moves a feature in the tree, to stand just before another (0: to the end).
class MoveFeatureCommand final : public Command {
public:
    MoveFeatureCommand(FeatureId id, FeatureId before) : m_id(id), m_before(before) {}

    std::string name() const override { return "Move feature"; }
    bool redo(Document& document) override;
    void undo(Document& document) override;
    const std::string& why() const { return m_why; }

private:
    FeatureId m_id;
    FeatureId m_before;
    std::vector<FeatureId> m_old;
    std::string m_why;
};

// Makes a feature one of another kind in its place: an extruded plate becomes a base flange.
class ConvertFeatureCommand final : public Command {
public:
    ConvertFeatureCommand(FeatureId id, FeatureType type, std::map<std::string, double> params)
        : m_id(id), m_type(type), m_params(std::move(params)) {}

    std::string name() const override { return "Convert feature"; }
    bool redo(Document& document) override;
    void undo(Document& document) override;

private:
    FeatureId m_id;
    FeatureType m_type;
    std::map<std::string, double> m_params;
    std::string m_name;  // the name it got, kept for a redo
    FeatureType m_oldType = FeatureType::Extrude;
    std::map<std::string, double> m_oldParams;
    std::string m_oldName;
};

// Makes a sheet of a body as it stands: the features that made the body are switched off, and
// in their place come a sketch of its outline and a base flange of its thickness.
class SheetFromBodyCommand final : public Command {
public:
    SheetFromBodyCommand(std::vector<FeatureId> made, Sketch outline, double thickness, bool flip)
        : m_made(std::move(made)), m_outline(std::move(outline)), m_thickness(thickness), m_flip(flip) {}

    std::string name() const override { return "Sheet from body"; }
    bool redo(Document& document) override;
    void undo(Document& document) override;
    FeatureId flangeId() const { return m_flange.id; }

private:
    std::vector<FeatureId> m_made;
    Sketch m_outline;
    double m_thickness;
    bool m_flip;
    Feature m_sketch, m_flange;  // as the document made them, to put the same ones back on a redo
    std::size_t m_index = 0;
};

// Replaces the geometry of a sketch, for example after drawing a line.
class SetSketchCommand final : public Command {
public:
    SetSketchCommand(FeatureId id, Sketch sketch) : m_id(id), m_sketch(std::move(sketch)) {}

    std::string name() const override { return "Edit sketch"; }
    bool redo(Document& document) override;
    void undo(Document& document) override;

private:
    FeatureId m_id;
    Sketch m_sketch;
    Sketch m_oldSketch;
};

}  // namespace ctrl3d::core
