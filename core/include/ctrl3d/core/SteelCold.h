#pragma once

// Cold-formed Z and C purlins and rails held by the sheets screwed on them (EN 1993-1-3): the
// effective section in bending, and the free flange that bends sideways and may buckle (10.1).

#include <optional>
#include <string>

#include "ctrl3d/core/Toolbox.h"

namespace ctrl3d::core {

bool isColdFormed(ToolboxKind kind);   // ZPurlin, CPurlin
constexpr double kColdYield = 350.0, kColdUltimate = 420.0;   // S350GD+Z, EN 10346
constexpr const char* kColdGrade = "S350GD+Z";

struct ColdSection {
    double t = 0.0;                  // mm, the steel under the zinc
    double bp = 0.0, cp = 0.0, hp = 0.0;   // mm, between the middle lines
    double flange = 1.0, lip = 1.0;  // ρ of the pressed flange and its lip
    double stiffener = 1.0;          // χd: distortional buckling of the edge
    double web = 1.0;                // ρ of the web's pressed part
    double Weff = 0.0, Ieff = 0.0;   // mm³, mm⁴
    double Wgross = 0.0, Igross = 0.0;
    double Vb = 0.0;                 // kN, 6.1.5
    // The free flange with its lip and a fifth of the web, about the upright axis.
    double Ifz = 0.0, Wfz = 0.0, ifz = 0.0;
};
std::optional<ColdSection> coldSection(ToolboxKind kind, const std::string& size);
ColdSection coldSection(const ColdDimensions& dimensions);   // with sharp corners

struct ColdUse {
    double kh = 0.0;                 // the free flange's share of the load, sideways
    double K = 0.0, R = 0.0;         // N/mm², what the sheet and the web hold it with; (10.7)
    double Mfz = 0.0;                // kN·m in the free flange
    double length = 0.0, chi = 1.0;  // mm, its buckling length; its reduction
    double held = 0.0, free = 0.0, buckling = 0.0, shear = 0.0;   // the uses
    double worst = 0.0;
};
// Simply supported over 'span' mm, 'between' mm between the holds of its free flange (sag rods), under q
// kN/m square to the sheets (+ onto the frames). Not held by a sheet its free flange stands alone.
std::optional<ColdUse> coldUse(ToolboxKind kind, const std::string& size, double span, double between, double q, bool held);

}  // namespace ctrl3d::core
