#pragma once

// What a part of a steel structure is in a building model (IFC): told by its English name before that is
// translated, and kept with the part from then on.

#include <string>

namespace ctrl3d::core {

class Document;
struct JointModel;

enum class BuildingKind {
    Unknown = 0,
    Column, Beam, Rafter, Purlin, Joist, Member, Brace, Post, Stringer, Stud,   // bars
    Plate, Gusset, BasePlate,                                             // plates
    Bolt, Nut, Washer, Anchor, Rod, Bracket, Accessory,                   // what holds them
    Footing, StripFooting, Slab, Grout,                                   // concrete
    Roofing, Cladding, Flashing, Grating, Tread, Railing,
    Door, Gate, Window, RoofWindow, Gutter, Downpipe,
};
BuildingKind buildingKind(const std::string& englishName);
// Marks each part of the model that is not marked yet; its steel with it.
void markBuildingKinds(JointModel& model);
BuildingKind buildingKindOf(const Document& part);
// "S235" as marked; empty: nothing said.
std::string markedGrade(const Document& part);

}  // namespace ctrl3d::core
