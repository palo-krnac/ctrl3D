#pragma once

// Motion: a drive train as elements on axes - a motor, couplings, gearboxes, a ball screw, a rack,
// a belt, a winder, loads - each fed by the one before it (a gearbox may feed several: a branch).
// Its steady state: speeds from the motors forward, loads from the working ends back, the losses on
// the way; each element checked against its ratings.

#include <map>
#include <optional>
#include <string>
#include <vector>

#include "ctrl3d/core/Document.h"

namespace ctrl3d::core::piping {
struct PidEdits;
}

namespace ctrl3d::core::motion {

enum class ElementType { Motor, Coupling, Gearbox, Screw, Rack, Belt, Winder, Roll, RotaryLoad, LinearLoad, Brake };

// A parameter an element of a type takes: its id, label, unit and the value it has unless given.
struct ParamSpec {
    const char* id;
    const char* label;
    const char* unit;
    double value;
};
const std::vector<ParamSpec>& paramsOf(ElementType type);
// The kinds within a type (a motor: asynchronous, servo...; a gearbox: planetary, spur...).
const std::vector<std::string>& kindsOf(ElementType type);
std::string typeName(ElementType type);  // "motor", "gearbox"...
std::optional<ElementType> typeFromName(const std::string& name);
// The letter its tag takes (IEC 81346-2): M a motor, G a gearbox, C a coupling...
std::string tagLetter(ElementType type);

struct Element {
    std::string tag;   // "-M1"
    ElementType type = ElementType::Motor;
    std::string kind;  // "planetary"
    std::string from;  // the tag of the element that drives it; none for a motor
    std::map<std::string, double> params;
    std::string name;       // its description (its part)
    std::string component;  // the component in the assembly it stands for, if any
    double param(const std::string& id) const;  // given, or the type's default
};

struct Model {
    std::string name;
    std::vector<Element> elements;
};

// An axis's state: a shaft's speed (min^-1) and torque (Nm), or a linear one's speed (m/s) and force (N).
struct AxisState {
    bool linear = false;
    double speed = 0.0, load = 0.0, power = 0.0;  // power in W
};
struct ElementResult {
    std::string tag;
    AxisState in, out;  // its input (from the element before) and output (to the ones after)
    double loss = 0.0;  // W
    double use = 0.0;   // of its rating (torque, force): 1 is all of it; 0 when unrated
    std::vector<std::string> warnings;
};
struct Result {
    std::vector<ElementResult> elements;  // in the model's order
    std::vector<std::string> problems;    // the model's own faults: no motor, a loop, a shaft into a linear axis...
    std::vector<std::string> warnings;    // every element's, tagged
    const ElementResult* of(const std::string& tag) const;
};
Result solve(const Model& model);

std::string modelText(const Model& model);
std::optional<Model> modelFromText(const std::string& text);
constexpr const char* kMotionProperty = "Motion ";
// The next free tag of a type in a model: "-G2".
std::string nextTag(const Model& model, ElementType type);

// The motion schematic: a kinematic single-line diagram (ISO 3952-1 symbols) of the model, the
// elements on their shafts left to right (a branch a row below), each with its tag (IEC 81346) and
// its main value under it, each shaft's speed and torque over it.
Document schematic(const Model& model, const Result& result, const std::string& title);

}  // namespace ctrl3d::core::motion
