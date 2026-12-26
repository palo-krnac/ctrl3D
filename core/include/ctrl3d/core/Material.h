#pragma once

#include <cstdint>
#include <functional>
#include <string>
#include <vector>

namespace ctrl3d::core {

// A material of the built-in library.
struct Material {
    std::string id;      // stable key stored in files, e.g. "steel"
    std::string name;    // display name
    double density;      // kg/m3
    std::uint32_t color; // 0xFFRRGGBB, the look of a part made of it
};

// The built-in materials, in display order.
const std::vector<Material>& materialLibrary();
// Gives the materials their display names in another language: called once, before anything else
// asks for them. 'name' gets each material's id and answers its name (empty: as it is).
void nameMaterials(const std::function<std::string(const std::string& id)>& name);
// The material with the given id, or nullptr.
const Material* findMaterial(const std::string& id);

// How a part looks and what it is made of.
struct Appearance {
    std::string material;     // id from the library; empty when none is set
    std::uint32_t color = 0;  // 0xFFRRGGBB chosen by the user; 0 = the material's colour
    // Not cut in a section of an assembly drawing (ISO 128-50): a shaft, a screw, a pin, a key.
    // Parts with a thread on their outside are left whole anyway.
    bool wholeInSections = false;
    // How much it hides what lies behind it, in percent: 100 solid; less shows through (insulation).
    int opacity = 100;

    bool operator==(const Appearance&) const = default;
};

// 1 + a material's place in the library; 0 for one that is not in it.
std::uint8_t materialNumber(const std::string& id);
// Whether light goes through it, glass and its like.
bool isClear(const std::string& id);
// The colour a part is drawn in: the user's colour, else the material's,
// else 0 for the default grey.
std::uint32_t displayColor(const Appearance& appearance);
// Density in kg/m3, or 0 when no material is set.
double densityOf(const Appearance& appearance);
// Mass in grams of a body with the given volume in mm3; 0 without a material.
double massGrams(const Appearance& appearance, double volumeMm3);

}  // namespace ctrl3d::core
