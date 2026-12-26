#include <algorithm>
#include "ctrl3d/core/Material.h"

namespace ctrl3d::core {

namespace {
std::vector<Material>& library() {
    static std::vector<Material> library = {
        {"steel", "Steel", 7850.0, 0xFF8A9099},
        {"stainless", "Stainless steel", 7900.0, 0xFFB4B9BF},
        {"cast-iron", "Cast iron", 7200.0, 0xFF5E6266},
        {"aluminium", "Aluminium", 2700.0, 0xFFC9CDD2},
        {"brass", "Brass", 8500.0, 0xFFC9A54A},
        {"copper", "Copper", 8960.0, 0xFFB87345},
        {"bronze", "Bronze", 8800.0, 0xFFA9783C},
        {"titanium", "Titanium", 4500.0, 0xFF9A9FA6},
        {"abs", "ABS plastic", 1050.0, 0xFF3C3F44},
        {"pla", "PLA plastic", 1240.0, 0xFFE8E4DA},
        {"petg", "PETG plastic", 1270.0, 0xFFD9E3EA},
        {"nylon", "Polyamide (PA)", 1140.0, 0xFFE6E0D0},
        {"pom", "Polyacetal (POM)", 1410.0, 0xFFF2F2F0},
        {"rubber", "Rubber", 1200.0, 0xFF2A2A2A},
        {"pe", "Polyethylene (PE)", 955.0, 0xFF2B2D30},
        {"pvc", "PVC", 1400.0, 0xFF8E9399},
        {"concrete", "Concrete", 2400.0, 0xFFB5B3AD},
        {"wood", "Wood (beech)", 720.0, 0xFFB98D5E},
        {"mineral-wool", "Mineral wool", 100.0, 0xFFD8C27A},
        {"elastomer", "Rubber insulation (elastomer)", 60.0, 0xFF1F2124},
        {"pu-foam", "Polyurethane foam (PUR)", 50.0, 0xFFE4DBB2},
        // Clear ones: their colour's alpha is how they are shown, the render follows the light through them.
        {"glass", "Glass", 2500.0, 0x60D3E8E1},
        {"insulating-glass", "Insulating glass (4-16-4)", 850.0, 0x60CFE3EA},
        {"acrylic", "Acrylic glass (PMMA)", 1190.0, 0x50EEF3F6},
        {"polycarbonate", "Polycarbonate (PC)", 1200.0, 0x58E6EDF2},
    };
    return library;
}
}  // namespace

const std::vector<Material>& materialLibrary() { return library(); }

void nameMaterials(const std::function<std::string(const std::string& id)>& name) {
    for (Material& material : library()) {
        if (std::string own = name(material.id); !own.empty()) material.name = std::move(own);
    }
}

const Material* findMaterial(const std::string& id) {
    for (const Material& material : materialLibrary()) {
        if (material.id == id) {
            return &material;
        }
    }
    return nullptr;
}

std::uint8_t materialNumber(const std::string& id) {
    const std::vector<Material>& all = materialLibrary();
    for (std::size_t i = 0; i < all.size() && i < 255; ++i) {
        if (all[i].id == id) return static_cast<std::uint8_t>(i + 1);
    }
    return 0;
}

bool isClear(const std::string& id) { return id == "glass" || id == "insulating-glass" || id == "acrylic" || id == "polycarbonate"; }

std::uint32_t displayColor(const Appearance& appearance) {
    std::uint32_t color = 0;
    if (appearance.color != 0) {
        color = appearance.color | 0xFF000000u;
        // Coloured glass stays clear.
        if (const Material* material = findMaterial(appearance.material); isClear(appearance.material)) color = (color & 0xFFFFFFu) | (material->color & 0xFF000000u);
    } else {
        const Material* material = findMaterial(appearance.material);
        color = material != nullptr ? material->color : 0;
    }
    // A see-through part carries its opacity in the colour's alpha (a colour of its own when none is set).
    if (appearance.opacity < 100) {
        if (color == 0) color = 0xFFC8C8C8u;
        const std::uint32_t alpha = static_cast<std::uint32_t>(std::clamp(appearance.opacity, 5, 100) * 255 / 100);
        color = (color & 0xFFFFFFu) | (alpha << 24);
    }
    return color;
}

double densityOf(const Appearance& appearance) {
    const Material* material = findMaterial(appearance.material);
    return material != nullptr ? material->density : 0.0;
}

double massGrams(const Appearance& appearance, double volumeMm3) {
    // kg/m3 times mm3 is 1e-9 kg, that is 1e-6 g.
    return densityOf(appearance) * volumeMm3 * 1e-6;
}

}  // namespace ctrl3d::core
