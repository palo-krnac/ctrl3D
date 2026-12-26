#pragma once

// The portal frame of a steel hall: two columns and two rafters meeting at the ridge, with haunches
// at the eaves and, if wanted, at the ridge. Its actions (EN 1991-1-1, -1-3, -1-4), their
// combinations (EN 1990), the forces by second order theory on the imperfect frame (EN 1993-1-1
// 5.2, 5.3), its columns and rafters in section and stability (6.2, 6.3), its sway and sag, and
// what its joints and foundations are to carry.

#include <algorithm>
#include <array>
#include <cmath>
#include <optional>
#include <string>
#include <vector>

#include "ctrl3d/core/PlaneFrame.h"
#include "ctrl3d/core/SteelActions.h"
#include "ctrl3d/core/SteelJoint.h"
#include "ctrl3d/core/Toolbox.h"

namespace ctrl3d::core {

// The wind by EN 1991-1-4: 'terrain' 0 to 4, the height mm above ground.
struct WindPressure {
    double vb = 0.0, vm = 0.0;   // m/s
    double cr = 0.0, Iv = 0.0;   // roughness, turbulence
    double qb = 0.0, qp = 0.0;   // kN/m²
};
WindPressure windPressure(double vb, int terrain, double height);
// 5.3.2 (Table 5.2): the shape factor of a roof the snow can slide off, by its slope in degrees.
double snowShape(double slope);
// Table 7.4a, cpe,10 of a duopitch roof with the wind on its eaves, zones F G H I J: the suctions
// and the pressures; under 5° the flat roof's (Table 7.2). By the slope in degrees.
struct RoofPressure {
    std::array<double, 5> low{}, high{};
};
RoofPressure duopitchAcross(double slope);
std::array<double, 4> duopitchAlong(double slope);  // Table 7.4b, zones F G H I
// Table 7.3a, a monopitch roof: zones F G H with the wind on its low eaves (low, high) and on its high ones;
// Table 7.3b with the wind along them: Fup, Flow, G, H, I.
struct MonoPressure {
    std::array<double, 3> low{}, high{}, back{};
};
MonoPressure monopitchAcross(double slope);
std::array<double, 5> monopitchAlong(double slope);
// 5.3.4 (Table 5.2): the snow in the valley between two roofs.
double valleyShape(double slope);

struct CraneOnFrame {
    double height = 0.0;         // mm, the rail's bracket over the base (0: no crane)
    double off = 0.0;            // mm, the reaction from the column's axis inwards
    double most = 0.0, least = 0.0;  // kN, the reactions of the runway on the column by the crab and on the far one
    double across = 0.0;         // kN on each column, level
    double height2 = 0.0;        // mm, where it acts (0: at the bracket)
};

// A lower roof beside the hall that hangs on its columns: kN on one of them, characteristic.
struct SideRoof {
    int where = 0;               // 0 none, 1 on the left columns, 2 on the right ones
    double height = 0.0;         // mm over the base
    double dead = 0.0, snow = 0.0, down = 0.0, up = 0.0;     // on their outer flange
    double push = 0.0, pull = 0.0;   // level, onto the hall and off it
    double along = 0.0;          // along the hall, on the whole wall
    double weight = 0.0;         // of all of it at one frame: what an earthquake shakes
};

struct PortalFrame {
    double span = 18000.0, eaves = 6000.0, slope = 6.0;  // mm between the columns' axes, to where the axes meet; degrees
    double spacing = 6000.0;     // mm between the frames
    int bays = 6;                // of the hall: its length is bays × spacing
    std::vector<double> lengths; // mm, the bays from the hall's front where they are not alike (then 'bays' and 'spacing' come from them)
    int aisles = 1;              // so many spans beside each other, a row of columns between two of them
    ToolboxKind innerKind = ToolboxKind::WideBeamA;
    std::string innerSize = "240";
    bool mono = false;           // one slope, from the left eaves up to the right ones (one aisle)
    ToolboxKind columnKind = ToolboxKind::WideBeamA, rafterKind = ToolboxKind::IBeam;
    std::string columnSize = "320", rafterSize = "450", grade = "S235";
    double haunchDepth = 450.0, haunchLength = 1800.0;   // at the eaves, by the rafter (0: none)
    double ridgeDepth = 0.0, ridgeLength = 0.0;          // at the ridge
    bool fixedBase = false;
    // What keeps them from going sideways: purlins on the rafters' top flange this far apart along
    // the slope; every 'flyEvery'th also holds the bottom flange (fly braces; 0: none between the
    // eaves and the ridge), and so many holds of both flanges between a column's base and its haunch.
    double purlins = 2000.0;
    int flyEvery = 2;
    int columnHolds = 0;
    // Along the hall, from its back (z = 0): where frame k stands, a bay's length.
    double bayAt(int i) const { return lengths.empty() ? spacing : lengths[lengths.size() - 1 - static_cast<std::size_t>(i)]; }
    double frameAt(int k) const {
        double z = 0.0;
        for (int i = 0; i < k; ++i) z += bayAt(i);
        return z;
    }
    double hallLength() const { return frameAt(bays); }
    double longestBay() const {
        double most = 0.0;
        for (int i = 0; i < bays; ++i) most = std::max(most, bayAt(i));
        return most;
    }
    // With 'bays' and 'spacing' as the lengths ask for: the widest strip a frame carries.
    PortalFrame settled() const;
    double width() const { return aisles * span; }
    double rightEaves() const { return mono ? eaves + span * std::tan(slope * 3.14159265358979323846 / 180.0) : eaves; }
    double top() const { return mono ? rightEaves() : eaves + span / 2.0 * std::tan(slope * 3.14159265358979323846 / 180.0); }
    // The rafters' axis over the base.
    double axisAt(double x) const {
        const double tan = std::tan(slope * 3.14159265358979323846 / 180.0);
        if (mono) return eaves + std::clamp(x, 0.0, span) * tan;
        const double in = x - span * std::clamp(std::floor(x / span), 0.0, aisles - 1.0);
        return eaves + std::clamp(std::min(in, span - in), 0.0, span / 2.0) * tan;
    }
    // The actions, kN/m² (the frame's own weight is added).
    double roof = 0.35, wall = 0.25, services = 0.10;
    double imposed = 0.40;       // category H, on the plan; not with snow or wind
    double snow = 1.0;           // sk on the ground
    double exposure = 1.0;       // Ce Ct
    double wind = 26.0;          // vb, m/s
    int terrain = 2;             // 0 to 4
    double insidePressure = 0.2, insideSuction = -0.3;   // cpi
    CraneOnFrame crane;
    SideRoof side;
    bool high = false;           // over 1000 m above the sea: the snow lies longer (ψ0 0.7, ψ1 0.5, ψ2 0.2)
    HigherBuilding building;     // against the hall
    Earthquake quake;
    double heat = 0.0;           // K, warmer and colder than when it was put up (0: not asked for)
    int vehicle = 0;             // what may run into a column (vehicleForce)
    // What the hall's bracing adds in the frames of a braced bay with the wind along the hall, kN,
    // characteristic: in the columns up or down, in the rafters (chords of the roof's girder) by the ridge.
    double bracedColumn = 0.0, bracedRafter = 0.0;
    double bracedInner = 0.0, innerFoot = 0.0;   // the same in the rows of columns between two aisles
    double bracedFoot = 0.0;     // along the hall at the foot of the column its diagonal lifts
    double quakeColumn = 0.0, quakeRafter = 0.0, quakeInner = 0.0;   // the same of an earthquake along the hall, design
    // EN 1990: partial and combination factors.
    double gammaG = 1.35, gammaGinf = 1.0, gammaQ = 1.5, gammaCrane = 1.35;
    double psiSnow = 0.5, psiWind = 0.6, psiCrane = 1.0, psiHeat = 0.6;
    double snowFactor(int which) const { return which == 0 ? (high ? std::max(psiSnow, 0.7) : psiSnow) : which == 1 ? (high ? 0.5 : 0.2) : (high ? 0.2 : 0.0); }  // ψ0, ψ1, ψ2
    double swayLimit = 150.0, sagLimit = 200.0;          // H / , L /
};

// The frame's own sections, what it is checked with.
struct FrameSection {
    double A = 0.0, I = 0.0, W = 0.0, Wpl = 0.0, Av = 0.0, h = 0.0;  // mm, about the strong axis
};

struct FrameStation {
    double x = 0.0, y = 0.0;     // mm in the frame
    int member = 0;              // PortalCheck::members
    double s = 0.0;              // mm along its member from its start (a column's base, a rafter's eaves)
    double N = 0.0, V = 0.0, M = 0.0;  // kN + compression, kN, kN·m + pulls the inside
};
struct FrameCombination {
    std::string name;            // "1.35 G + 1.5 S1 + 0.9 W3"
    bool service = false;
    bool accident = false;       // a vehicle or an earthquake, EN 1990 (6.11), (6.12)
    double alphaCr = 0.0;        // 0: not worked out (it is not among the most pressed)
    // Along the frame from the left base over the ridges to the right base, two at each step; then up
    // each column between two aisles.
    std::vector<FrameStation> stations;
    std::array<double, 3> baseLeft{}, baseRight{};  // kN level (inwards +), kN up (+ presses), kN·m
    double foot = 0.0;           // kN along the hall at both bases, from the bracing
    double sway = 0.0, sag = 0.0;  // mm, the larger eaves' move, the ridge down
    std::vector<std::array<double, 2>> moved;  // mm, of each station
    // {moment, shear, axial} at the left and right corner (+ pulls the top) and the ridge (+ the bottom).
    std::array<std::array<double, 3>, 3> joints{};
    std::vector<std::array<double, 3>> ridges;       // every one's
    // Of the columns between two aisles: the corners on their left and right, the base.
    std::vector<std::array<std::array<double, 3>, 2>> inner;
    std::vector<std::array<double, 3>> baseInner;    // kN level, kN up, kN·m
    double innerFoot = 0.0;
};
// What one member is used to, and by which combination.
struct FrameUse {
    std::string name;            // of the check, English
    double acting = 0.0, resistance = 0.0;  // 0 resistance: an interaction
    std::string unit;
    double use = 0.0;
    std::string clause;
    int combination = -1;
    double at = 0.0;             // mm along the member
};
struct FrameMemberCheck {
    std::string name;            // "Column", "Rafter"
    int sectionClass = 1;
    double N = 0.0, V = 0.0, M = 0.0;  // the largest of each, kN, kN·m
    std::vector<FrameUse> uses;  // the worst of each check
    // The decisive stretch between holds, for the report.
    double length = 0.0, Mcr = 0.0, lambdaLT = 0.0, chiLT = 1.0, lambdaZ = 0.0, chiZ = 1.0, C1 = 1.0, MbRd = 0.0, NbRd = 0.0, k = 1.0;
    double worst = 0.0;
};
struct JointForces {             // at the joint's face, kN, kN·m
    double moment = 0.0, shear = 0.0, axial = 0.0;
    int combination = -1;
};
struct FrameCase {
    std::string symbol, text;    // "W1", "wind from the left: ..."
};
struct FrameMember {
    enum class Kind { Column, Rafter, Inner } kind = Kind::Column;
    bool right = false;          // seen turned round: the right column, the right half's rafter
    int aisle = 0;
    double length = 0.0;         // mm
    double face = 0.0, farFace = 0.0;   // mm along a rafter to the column's face at its start (and its end, on a roof of one slope)
    double under = 0.0;          // mm of a column to the haunch's underside
};
struct PortalCheck {
    std::vector<FrameMember> members;
    double height = 0.0;         // mm, of the ridge
    WindPressure pressure;
    double snowOnRoof = 0.0;     // kN/m² on the plan
    double ownWeight = 0.0;      // kN, the frame
    bool lopsided = false;       // something stands on one side: the other is not its mirror
    std::optional<SnowDrift> drift;                // of the snow against the higher building
    // The earthquake: the frame's own period, its spectrum, what it is pushed with; how far the eaves move.
    double period = 0.0, quakeWeight = 0.0, quakeForce = 0.0, quakeShare = 1.0;   // s, kN, kN, for the hall's twist
    QuakeSpectrum spectrum;
    double quakeDrift = 0.0, useQuakeDrift = 0.0;  // mm, with ν
    // A vehicle into a column along the hall: bending about its weak axis, kN·m, and what its foot takes, kN.
    double hitMoment = 0.0, hitFoot = 0.0, useHit = 0.0;
    double alphaCr = 0.0;        // the least of all combinations
    int alphaCombination = -1;
    double sway0 = 0.0;          // φ, the initial sway
    double bowColumn = 0.0, bowRafter = 0.0;  // mm, the initial bows
    std::vector<FrameCase> cases;
    std::vector<FrameCombination> combinations;
    FrameMemberCheck column, rafter, inner;        // the last one with more aisles alone
    double sway = 0.0, sag = 0.0;                  // mm, the worst
    double useSway = 0.0, useSag = 0.0;
    int swayCombination = -1, sagCombination = -1;
    // The haunch's face at the column (+ pulls the top), the ridge (+ pulls the bottom); each with
    // the largest moment one way and the other.
    JointForces corner, cornerUp, ridge, ridgeUp;
    std::vector<double> purlinsAt;                 // mm along the rafter from the eaves
    std::vector<double> holdsRafter, holdsColumn;  // mm, where both flanges are held
    std::vector<double> holdsRight;                // of the right column, higher on a roof of one slope
    // The purlins with a fly brace to the rafter's bottom flange, and the most that flange is
    // pressed there, kN; of the columns' holds between the base and the corner the same.
    std::vector<int> flyAt;
    std::vector<double> flyForce, holdForce;
    double worst = 0.0;
    std::string decides;
    std::string refuses;         // why there is no answer: the frame buckles under a combination
    std::vector<std::string> notes;
};
// Nothing for a frame that makes no sense (an unknown section, no height, a slope over 45°...).
std::optional<PortalCheck> checkPortal(const PortalFrame& frame);

// The lightest sections of the frame's own kinds that carry it, the haunch as deep as the rafter
// and a tenth of the span long; nothing when none of them does.
std::optional<PortalFrame> designPortal(const PortalFrame& frame);

// Its joints, found by trying bolts, plates and stiffeners from the light ones up under every
// combination; each with the forces it is used to the most by. 'use' is over 1 when none carries.
struct PortalJoints {
    EndPlateJoint corner, ridge;
    ColumnBase base;
    double useCorner = 99.0, useRidge = 99.0, useBase = 99.0;
    // On both sides of a column between two aisles, and its base; the high corner of a roof of one slope.
    std::optional<EndPlateJoint> inner, high;
    std::optional<ColumnBase> innerBase;
    double useInner = 0.0, useInnerBase = 0.0, useHigh = 0.0;
    double worst() const { return std::max({useCorner, useRidge, useBase, useInner, useInnerBase, useHigh}); }
};
// The lightest anchors and plate under a column of this kind for all of these: level kN, down kN, kN·m, level across it kN;
// its use, over 1 when none does.
double designBase(ColumnBase& base, ToolboxKind kind, const std::string& size, const std::string& grade, bool fixed, const std::vector<std::array<double, 4>>& feet);
PortalJoints portalJoints(const PortalFrame& frame, const PortalCheck& check);

}  // namespace ctrl3d::core
