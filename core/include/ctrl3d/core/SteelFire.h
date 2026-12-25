#pragma once

// Steel in a fire by EN 1993-1-2: the ISO 834 curve (EN 1991-1-2), how fast a bar heats bare or
// behind a protection (4.2.5), how hot it may get with what it carries then (4.2.3, 4.2.4), and how
// thick the protection has to be for the time asked for.

#include <optional>
#include <string>
#include <vector>

#include "ctrl3d/core/Toolbox.h"

namespace ctrl3d::core {

enum class FireProtection { None, Paint, Gypsum, Silicate, Spray };
struct FireDesign {
    int minutes = 0;                    // R 15 to R 120; 0: not asked for
    double reduction = 0.0;             // ηfi of the loads at normal temperature, 2.4.2(3); 0: found from them
    FireProtection protection = FireProtection::None;
};
// What protects by its thickness: its heat's way through (W/mK), its store (J/kgK), kg/m³, and if it
// is a box round the bar or lies on its outline. Nothing for a paint: its maker's tables say it.
struct FireMaterial {
    double conductivity = 0.2, heat = 1700.0, density = 800.0;
    bool box = true;
    std::vector<double> thickness;      // mm it comes in
};
const FireMaterial* fireMaterial(FireProtection protection);

double fireGas(double minutes);         // °C, ISO 834
struct FireReduction {
    double ky = 1.0, kE = 1.0, kb = 1.0;    // yield, stiffness (Table 3.1), bolts (Table D.1)
};
FireReduction fireReduction(double steel);
double steelHeat(double steel);         // J/kgK, 3.4.1.2

struct FireShape {
    double factor = 0.0, box = 0.0;     // 1/m: Am/V all round its outline, and of the box round it
    double shadow = 1.0;                // ksh, 4.2.5.1
};
std::optional<FireShape> fireShape(ToolboxKind kind, const std::string& size);
double bareSteel(const FireShape& shape, double minutes);       // °C
double protectedSteel(const FireShape& shape, const FireMaterial& material, double thickness, double minutes);

// A bar with its use at normal temperature and how slender it is there.
struct FireMember {
    std::string name;                   // English
    ToolboxKind kind = ToolboxKind::IBeam;
    std::string size, grade = "S235";
    double use = 0.0;                   // the largest of its own checks
    double axial = 0.0;                 // kN pressing it, for the web's class
    // Each way it may buckle: λ̄ and the χ counted then. A flexural one takes χ,fi of 4.2.3.2.
    struct Way {
        double slenderness = 0.0, chi = 1.0;
    };
    std::vector<Way> ways;
    double alphaCr = 0.0;               // of the frame it sways with (0: it does not)
    double joint = 0.0;                 // the use of its bolted ends (0: not counted)
};
struct FireCheck {
    std::string name;
    FireShape shape;
    int sectionClass = 1;               // in the fire, 4.2.2
    double load = 0.0;                  // ηfi · use
    double critical = 0.0;              // °C
    double bare = 0.0;                  // °C at the time asked for
    double lasts = 0.0;                 // minutes it stands without protection (at most 240)
    double thickness = 0.0;             // mm of the protection (0: needs none, or a paint)
    double reached = 0.0;               // °C at the time asked for, with its protection
    bool painted = false;               // the paint's maker gives the thickness for 'critical'
    double use = 0.0;                   // reached over critical
};
// How hot it may get with 'reduction' of its loads, °C (20: it does not stand at all).
double criticalSteel(const FireMember& member, double reduction, int* sectionClass = nullptr);
std::optional<FireCheck> checkFire(const FireDesign& design, const FireMember& member);

}  // namespace ctrl3d::core
