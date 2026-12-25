#pragma once

// Joints of steel structures by EN 1993-1-8: a bolted lap or splice (shear, bearing, tension,
// punching, the two together, the net section of the plate, the spacings of Table 3.3) and fillet
// welds (the simplified method of 4.5.3.3 for a load along the weld, the directional method of
// 4.5.3.2 for a load across it). γM2 = 1.25, γM0 = 1.0 as the National Annexes mostly set.

#include <optional>
#include <string>
#include <vector>

#include "ctrl3d/core/Sketch.h"
#include "ctrl3d/core/Toolbox.h"

namespace ctrl3d::core {

// Table 3.1: the bolt classes, fyb and fub N/mm².
struct BoltClass {
    std::string name;
    double fyb = 0.0, fub = 0.0;
};
const std::vector<BoltClass>& boltClasses();
// The metric sizes with their stress area As (ISO 898-1) and normal hole d0 (EN 1090-2).
struct BoltSize {
    std::string name;  // "M16"
    double d = 0.0, As = 0.0, d0 = 0.0, acrossFlats = 0.0;
};
const std::vector<BoltSize>& boltSizes();

// A bolted joint: 'rows' bolts one behind the other along the force, 'columns' side by side across
// it; e1 and p1 along the force, e2 and p2 across (mm); the thinner of the plates that bear one way
// (t, mm) of the steel 'grade'; 'width' of that plate across the force (0: no net section check).
struct BoltedJoint {
    std::string size = "M16", boltClass = "8.8", grade = "S235";
    int rows = 2, columns = 1, shearPlanes = 1;
    bool threadsInShear = true;
    double t = 10.0, e1 = 30.0, e2 = 30.0, p1 = 50.0, p2 = 0.0, width = 0.0;
    double shear = 0.0;    // kN on the whole group, along the plates
    double tension = 0.0;  // kN on the whole group, along the bolts
};

struct BoltedCheck {
    double d0 = 0.0;
    double FvRd = 0.0;                 // kN per bolt, all its shear planes
    double FbRdEnd = 0.0, FbRdInner = 0.0;   // kN per bolt, the first row and the others
    double FtRd = 0.0, BpRd = 0.0;     // kN per bolt
    double groupShear = 0.0;           // kN: what the group carries along the plates (3.7)
    double NnetRd = 0.0, NplRd = 0.0;  // kN: the plate, net and gross (0: not checked)
    double useShear = 0.0, useTension = 0.0, useTogether = 0.0, usePlate = 0.0;
    double worst = 0.0;
    std::vector<std::string> notes;
};
std::optional<BoltedCheck> checkBolts(const BoltedJoint& joint);

// Fillet welds: throat a and length (each weld's, mm; 'welds' of them), the weaker steel joined,
// the force on all of them (kN) along the welds or across them.
struct FilletWeld {
    std::string grade = "S235";
    double a = 4.0, length = 100.0;
    int welds = 2;
    bool endsReturned = false;  // full size round the ends: the whole length counts
    double force = 0.0;
    bool across = false;        // the force square to the welds' length (4.5.3.2)
};

struct WeldCheck {
    double fvwd = 0.0;                 // N/mm², the design shear strength (4.4)
    double effectiveLength = 0.0;      // mm, each weld
    double FwRd = 0.0;                 // kN: what the welds carry
    double sigma = 0.0, tauPerp = 0.0; // N/mm² across, in the throat
    double use = 0.0;
    std::vector<std::string> notes;
};
std::optional<WeldCheck> checkWeld(const FilletWeld& weld);

// 6.2.4: an equivalent T-stub in tension: its effective lengths (mm) for mode 1 (the least of the
// circular and the other patterns) and mode 2 (the other patterns), m and e (mm), the flange or
// plate t (mm) and fy, the bolts in it and each bolt's tension resistance (kN, the punching taken
// in). Method 1, no backing plates, prying forces may develop.
struct TStub {
    double leff1 = 0.0, leff2 = 0.0, m = 0.0, e = 0.0, t = 0.0, fy = 235.0;
    int bolts = 2;
    double FtRd = 0.0;
};
struct TStubResistance {
    double FT1 = 0.0, FT2 = 0.0, FT3 = 0.0, FTRd = 0.0;  // kN, the modes and the least
    int mode = 0;                                        // 1, 2 or 3: the one that governs
};
TStubResistance tStub(const TStub& stub);

// A bolted end plate welded to the end of an I or H beam and bolted with two bolts a row to a
// support: the moment resistance by the component method of 6.2.7.2 with the bolt rows' T-stubs
// (Table 6.6, rows alone and in groups), the beam web in tension (6.2.6.8) and the beam flange and
// web in compression (6.2.6.7), and the shear. The support is rigid, or the flange of an
// unstiffened rolled column that runs on past the joint: its web panel in shear (6.2.6.1), its web
// in transverse compression (6.2.6.2) and tension (6.2.6.3), its flange in bending (6.2.6.4,
// Table 6.4, rows alone and in groups across the beam's flange).
struct EndPlateJoint {
    ToolboxKind beamKind = ToolboxKind::IBeam;
    std::string beamSize = "300", beamGrade = "S235";
    std::string plateGrade = "S235", size = "M20", boltClass = "8.8";
    double tp = 15.0, bp = 150.0;          // the plate's thickness and width, mm
    double w = 90.0;                       // the gauge between the two bolts of a row, mm
    double af = 7.0, aw = 4.0;             // the throats of the flange and web welds, mm
    bool extended = true;                  // a row above the tension flange
    double ex = 40.0, x = 45.0;            // that row's end distance (plate edge) and its distance from the flange's outer face
    int innerRows = 1;                     // rows below the tension flange
    double d1 = 45.0, p = 70.0;            // the first one from the flange's inner face, the pitch of the others
    int shearRows = 1;                     // rows by the compression flange that carry shear only
    double alpha = 0.0;                    // Figure 6.11 for the row by the flange (0: worked out)
    double moment = 0.0, shear = 0.0;      // kN·m, kN
    // The column the plate is bolted to, unstiffened (else the support is taken as rigid): its
    // flange in bending, its web in tension, in compression and its panel in shear (6.2.6.1-4).
    bool column = false;
    ToolboxKind columnKind = ToolboxKind::WideBeamB;
    std::string columnSize = "300", columnGrade = "S235";
    double beta = 1.0;                     // Table 5.4: 1 a beam on one side, 0 balanced on two
    double sigmaCom = 0.0;                 // N/mm², the column web's longitudinal compression (kwc)
    // Stiffening of the column: transverse stiffeners level with both beam flanges ('ts' thick, 0:
    // as the beam's flange, welded with 'af' throats) and one supplementary web plate as thick as
    // the web, welded all round (6.2.6.1(6), 6.2.6.2(6)).
    bool stiffeners = false;
    double ts = 0.0;
    double as = 5.0;                       // the throat of the stiffeners' fillet welds to the column's web
    bool webPlate = false;
    // A stiffener on each side of the web from the one flange's to the other's across the panel, mm
    // thick (0: none): it carries part of the panel's shear as a strut (6.2.6.1(7)).
    double diagonal = 0.0;
    // The classification by stiffness (5.2.2.5): the beam's span mm (0: not classified) and the frame
    // braced (kb = 8) or not (kb = 25).
    double beamLength = 0.0;
    bool braced = false;
    // A portal frame's corner: a haunch under the beam, 'haunchDepth' under its bottom flange at the
    // plate (0: none) and 'haunchLength' along from it, made of a web and a flange as wide as the
    // beam's (0 thick: as the beam's); the beam rising from the column by 'slope' degrees; the force
    // along it kN (+ compression), given at the plate square to it; the column ending 'columnTop' mm
    // over the beam's top (0: it runs on) under a plate 'cap' thick (0: none); two stiffeners in the
    // beam where the haunch ends. The moment pulls the top.
    double haunchDepth = 0.0, haunchLength = 0.0, haunchTf = 0.0, haunchTw = 0.0;
    double slope = 0.0, axial = 0.0;
    double columnTop = 0.0, cap = 0.0;
    bool tipStiffeners = false;
    // The ridge of the frame: two equal beams plate to plate, each falling away by 'slope', no column.
    // There the moment pulls the bottom, and the rows above are counted from it: 'extended' under the
    // lowest flange, 'innerRows' over it, 'shearRows' at the top.
    bool ridge = false;
    // Wind that lifts the roof turns the moment: kN·m that pull the other side, with their shear and
    // axial force. The 'shearRows' take the pull then.
    double momentUp = 0.0, shearUp = 0.0, axialUp = 0.0;
};
// What limits a bolt row of an end plate.
enum class EndPlateLimit { Plate, BeamWeb, Group, GroupWeb, StiffRow, Compression, ColumnFlange, ColumnWeb, ColumnGroup,
                           ColumnGroupWeb, WebPanel, ColumnCompression };
struct EndPlateRow {
    double h = 0.0;          // mm, its lever arm to the compression flange's centre
    double Ft = 0.0;         // kN, what it carries in the distribution
    double alone = 0.0;      // kN, its resistance on its own
    std::string governs;     // the component that limits it, in words
    EndPlateLimit limit = EndPlateLimit::Plate;
    int mode = 0;                    // the T-stub's mode where the plate limits it
    int groupFirst = 0, groupLast = 0;  // the rows of the group (from 1, as 'rows') where a group limits it
    double k = 0.0;                  // mm, its effective stiffness coefficient keff,r (6.3.3.1)
};
struct EndPlateCheck {
    std::vector<EndPlateRow> rows;  // from the top
    double alpha = 0.0;             // the α used for the row by the flange
    double FcRd = 0.0;              // kN, the compression: the beam's flange and web, the column's web
    double FcfbRd = 0.0;            // kN, the beam flange and web in compression (6.2.6.7)
    double FcwcRd = 0.0;            // kN, the column web in compression (6.2.6.2; 0: no column)
    double VwpRd = 0.0;             // kN, the column web panel in shear (6.2.6.1; 0: no column)
    double beffCwc = 0.0, omegaC = 0.0, rhoC = 0.0, kwc = 0.0;  // the column web in compression
    double MjRd = 0.0;              // kN·m
    double VRd = 0.0;               // kN
    // The stiffness (6.3): k1 the web panel, k2 the web in compression (mm, 0: rigid), the
    // equivalent lever arm and stiffness of the tension rows, Sj,ini and Sj at the moment (kN·m/rad).
    double k1 = 0.0, k2 = 0.0, zeq = 0.0, keq = 0.0;
    double SjIni = 0.0, Sj = 0.0;
    // 5.2.2.5 and 5.2.3: the limits (kN·m/rad; 0: no span given) and the classes.
    double rigidLimit = 0.0, pinnedLimit = 0.0;
    std::string stiffnessClass;     // "rigid", "semi-rigid", "nominally pinned" ("": no span)
    double MplRd = 0.0;             // kN·m, what a full-strength joint must carry
    std::string strengthClass;      // "full strength", "partial strength", "nominally pinned"
    // The welds of the plate to the beam and of the stiffeners to the column (4.5.3.2, the
    // directional method). The flange's two fillets (outside b, inside b − tw − 2r) carry the
    // rows by the flange (above it and the first below) across them; the web's two fillets the shear along them and the
    // tension of the rows below the one by the flange across them, over the tension zone; the
    // stiffeners' four fillets (two plates, both faces) on the web what the web in compression does
    // not carry, along them. Each at the moment and, as 6.2.3(4) asks, at Mj,Rd.
    struct Welds {
        double fuw = 0.0;                     // N/mm², fu / (βw γM2): the limit of the combined stress
        double flangeLength = 0.0;            // mm, both fillets together
        double flangeRd = 0.0;                // kN across
        double flangeEd = 0.0, flangeAtMj = 0.0;  // kN, the flange's force at the moment, at Mj,Rd
        bool flangeFullStrength = false;      // they carry the flange's b tf fy
        double webLength = 0.0;               // mm, each fillet
        double webZone = 0.0;                 // mm, the length of the tension zone
        double webStress = 0.0, webStressAtMj = 0.0;  // N/mm², √(σ⊥² + 3(τ⊥² + τ∥²))
        double stiffenerForce = 0.0, stiffenerForceAtMj = 0.0;  // kN on the compression stiffeners
        double stiffenerLength = 0.0;         // mm, each fillet
        double stiffenerRd = 0.0;             // kN, the four fillets along
        double stiffenerFlangeRd = 0.0;       // kN, the four across, on the flange that is pushed
        double use = 0.0, useAtMj = 0.0;      // the worst at the moment and at Mj,Rd
    } welds;
    double useMoment = 0.0, useShear = 0.0, worst = 0.0;
    double depth = 0.0;             // mm, the beam with its haunch at the plate
    double momentThere = 0.0;       // kN·m, less what the axial force brings about the compression's centre
    double FcEd = 0.0, useCompression = 0.0;  // kN, the push on the bottom flange, the use of it
    // Where the haunch ends its flange pushes into the beam's web (6.2.6.7(2)): the angle between the
    // two flanges, the push across and what the web (with stiffeners) carries; the haunch's welds to
    // the beam's flange along its length.
    double haunchAngle = 0.0, tipForce = 0.0, tipRd = 0.0, useTip = 0.0;
    double haunchWeldForce = 0.0, haunchWeldRd = 0.0, useHaunchWeld = 0.0;
    std::string clash;              // why the corner does not fit ("": it does)
    bool pullsTop = true;           // which side the moment pulls
    std::vector<EndPlateCheck> turned;  // the same joint under the turned moment, when one is given
    std::vector<std::string> notes;
};
// The haunch in the plane of the joint: u along z from the plate, v up from the beam's axis there.
struct HaunchShape {
    double top = 0.0, under = 0.0, foot = 0.0;  // the beam's top and bottom and the haunch's, at the plate
    double tb = 0.0;                // its flange's thickness measured straight up
    double inner = 0.0;             // where its flange's inner side meets the beam
    double lean = 0.0, tan = 0.0;   // the beam's slope from the plate, up +, radians and its tangent
};
HaunchShape haunchShape(const EndPlateJoint& joint, const RolledDimensions& beam);
std::optional<EndPlateCheck> checkEndPlate(const EndPlateJoint& joint);

// Figure 6.11: α of a bolt row by a stiffener or a flange, from λ1 = m1/(m1 + e) and
// λ2 = m2/(m1 + e); between 4.45 and 8.
double alphaFigure611(double lambda1, double lambda2);

// A pinned joint under a force along its beam (+ pulls it off the support): what each part carries of
// it alone, and with the shear acting beside it.
struct AlongRow {
    std::string name;
    double pull = 0.0, push = 0.0;           // kN (0: does not count that way)
    std::string clause;
};
struct TogetherRow {
    std::string name;
    double use = 0.0;
    std::string clause;
};
struct AlongCheck {
    std::vector<AlongRow> rows;
    std::vector<TogetherRow> together;       // only when both forces act
    double pull = 0.0, push = 0.0;           // kN: the joint's NRd each way
    std::string governsPull, governsPush;
};

// A girder that carries the beam's end on its web. The beam's flanges are cut back (notched) where
// they would run into the girder's; the joint sits in the web that is left.
//
// Or 'upright' a column: the beam comes in between its flanges, onto its web. Where the beam is wider
// than the room between them its own flanges are trimmed there, narrower; nothing is notched.
struct GirderSupport {
    bool on = false;
    bool upright = false;
    ToolboxKind kind = ToolboxKind::IBeam;
    std::string size = "400", grade = "S235";
    double drop = 0.0;                       // the beam's top under the girder's, mm (0: level)
    double notchTop = 0.0, notchBottom = 0.0, notchLength = 0.0;  // depths, and the length from the beam's end (0: worked out)
    double trim = 0.0;                       // a column's: the width left of the beam's flanges over notchLength (0: worked out)
    double first = 0.0;                      // from the beam's top to the first bolt (0: worked out)
    bool both = false;                       // the same beam and joint on the web's other side too,
    double otherShear = 0.0, otherAxial = 0.0;  // with these forces, kN (+ pulls that beam off the web)
};
struct GirderCheck {
    bool upright = false;                    // a column's web: the notches, their limits and what they carry are none
    double trim = 0.0;                       // the width left of the beam's flanges over 'length' (0: whole)
    double top = 0.0, bottom = 0.0, length = 0.0;  // the notches, mm
    double reach = 0.0;                      // from the girder's web to the notch's end
    double first = 0.0;                      // from the beam's top to the first bolt
    double left = 0.0;                       // the beam's height left over the notch
    std::string clash;                       // why the joint does not fit ("": it does)
    double notchShear = 0.0, notchTearing = 0.0, notchBending = 0.0;  // kN, the notched beam (0: no notch)
    double lengthLimit = 0.0, depthLimit = 0.0;  // mm: up to here the web beside the notch does not buckle (SCI P358)
    double webShear = 0.0, webBearing = 0.0; // kN: the girder's web round the joint, at the angles' bolts (0: none)
    double webOut = 0.0;                     // kN along the beam: the girder's web bent out of its plane
    bool both = false;                       // a beam on each side: the web carries the two together,
    double onWeb = 0.0, across = 0.0;        // kN: their shears' sum, and what of their pulls does not cancel out
    double webUse = 0.0;                     // of the web under them
    double otherUse = 0.0;                   // of the other beam's joint
    std::string otherDecides;
};

// A fin plate: a plate welded to the support and bolted with one line of 'bolts' to the beam's
// web, a simple (pinned) joint carrying a shear. The bolt group with the eccentricity z, bearing on
// the plate and the web, the plate in shear, block tearing (3.10.2) and bending, the web in
// shear, the welds of the plate to the support.
struct FinPlateJoint {
    std::string size = "M20", boltClass = "8.8", plateGrade = "S235";
    ToolboxKind beamKind = ToolboxKind::IBeam;
    std::string beamSize = "300", beamGrade = "S235";
    int bolts = 3;
    double p1 = 70.0, e1 = 40.0, e2 = 40.0;  // the plate: the pitch, its top and bottom edge, its edge from the bolt line
    double tp = 10.0;                        // the plate's thickness
    double z = 50.0;                         // from the support (the welds) to the bolt line
    double e2b = 40.0;                       // the beam's end from the bolt line
    double a = 5.0;                          // the throat of the plate's two fillet welds
    bool column = false;                     // onto a column's flange, in line with its web; else an unknown support
    ToolboxKind columnKind = ToolboxKind::WideBeamB;
    std::string columnSize = "200", columnGrade = "S235";
    GirderSupport girder;                    // onto a girder's web instead ('column' is then left out)
    double shear = 0.0;                      // kN
    double axial = 0.0;                      // kN along the beam, + pulls it off the support
};
struct FinPlateCheck {
    double FvRd = 0.0;                       // kN per bolt
    double boltGroup = 0.0;                  // kN: the bolts in shear with the eccentricity
    double plateBearing = 0.0, webBearing = 0.0;
    double plateShear = 0.0, blockTearing = 0.0, plateBending = 0.0;  // 0 plateBending: not needed
    double webShear = 0.0, welds = 0.0;
    double VRd = 0.0;
    std::string governs;
    std::optional<GirderCheck> girder;
    AlongCheck along;
    double use = 0.0;
    std::string decides;                     // what the use is of
    std::vector<std::string> notes;
};
std::optional<FinPlateCheck> checkFinPlate(const FinPlateJoint& joint);

// Two web angles: a pinned beam end, an angle on each side of the web, bolted through it (double
// shear) and to the support with a line of bolts in each other leg. Both legs have the same rows.
// The web's bolts carry the shear off the support's face by z, each angle's bolts to the support
// half of it off the web by its gauge: elastic groups, on the safe side.
struct CleatJoint {
    std::string size = "M20", boltClass = "8.8";
    ToolboxKind beamKind = ToolboxKind::IBeam;
    std::string beamSize = "300", beamGrade = "S235";
    ToolboxKind angleKind = ToolboxKind::EqualAngle;
    std::string angleSize = "90 x 9", angleGrade = "S235";
    bool longOnBeam = true;                  // the longer leg of an unequal angle on the beam's web
    int bolts = 3;                           // rows
    double p1 = 70.0, e1 = 40.0;             // the pitch, the angles' top and bottom edge
    double z = 55.0;                         // from the support to the web's bolts
    double g = 50.0;                         // from the web's face to the support's bolts
    double gap = 10.0;                       // from the support to the beam's end
    bool column = true;                      // onto a column's flange; else an unknown support
    ToolboxKind columnKind = ToolboxKind::WideBeamB;
    std::string columnSize = "200", columnGrade = "S235";
    GirderSupport girder;                    // onto a girder's web instead ('column' is then left out)
    double shear = 0.0;                      // kN
    double axial = 0.0;                      // kN along the beam, + pulls it off the support
};
struct CleatCheck {
    double length = 0.0;                     // mm, of the angles
    double FvRd = 0.0;                       // kN per bolt and shear plane
    double webBolts = 0.0, supportBolts = 0.0;  // kN: each group with its eccentricity
    double webBearing = 0.0, angleBearingWeb = 0.0, angleBearingSupport = 0.0;
    double columnBearing = 0.0;              // kN (0: no column)
    double angleShear = 0.0, blockTearing = 0.0, angleBending = 0.0;  // both angles; 0 bending: not needed
    double webShear = 0.0;                   // kN, the beam's web, gross and net
    double VRd = 0.0;
    std::string governs;
    std::optional<GirderCheck> girder;
    AlongCheck along;
    double use = 0.0;
    std::string decides;                     // what the use is of
    std::vector<std::string> notes;
};
// Nothing for an unknown size or grade, or bolts off their legs, the web or the column's flange.
std::optional<CleatCheck> checkCleats(const CleatJoint& joint);
// Why the bolts of the two legs, or their nuts and washers, do not fit beside each other ("": they do).
std::string cleatClash(const CleatJoint& joint);

// A header plate: a pinned beam end, a plate lower than the beam welded to its web alone and bolted
// to the support with a line of bolts on each side of the web. It bends between the lines, which is
// what lets the beam's end turn.
struct HeaderPlateJoint {
    std::string size = "M20", boltClass = "8.8";
    ToolboxKind beamKind = ToolboxKind::IBeam;
    std::string beamSize = "300", beamGrade = "S235";
    std::string plateGrade = "S235";
    double tp = 10.0;                        // the plate's thickness, the beam ends on it
    int bolts = 3;                           // rows, two bolts in each
    double p1 = 70.0, e1 = 40.0;             // the pitch, the plate's top and bottom edge
    double w = 100.0, e2 = 40.0;             // between the two lines, the plate's side edges
    double a = 4.0;                          // the throat of the two fillet welds to the web
    bool column = true;                      // onto a column's flange; else an unknown support
    ToolboxKind columnKind = ToolboxKind::WideBeamB;
    std::string columnSize = "200", columnGrade = "S235";
    GirderSupport girder;                    // onto a girder's web instead ('column' is then left out)
    double shear = 0.0;                      // kN
    double axial = 0.0;                      // kN along the beam, + pulls it off the support
};
struct HeaderPlateCheck {
    double height = 0.0, width = 0.0;        // mm, the plate
    double FvRd = 0.0;                       // kN per bolt
    double supportBolts = 0.0;               // kN, 0.8 of their shear (the plate's bending pulls on them, SCI P358)
    double plateBearing = 0.0, columnBearing = 0.0;  // kN (0: no column)
    double plateShear = 0.0, blockTearing = 0.0, plateBending = 0.0;  // both sides; 0 bending: not needed
    double webShear = 0.0, welds = 0.0;      // kN, the beam's web over the plate's height, the welds
    double VRd = 0.0;
    std::string governs;
    std::optional<GirderCheck> girder;
    AlongCheck along;
    double use = 0.0;
    std::string decides;                     // what the use is of
    std::vector<std::string> notes;
};
// Nothing for an unknown size or grade, or bolts off the plate or the column's flange.
std::optional<HeaderPlateCheck> checkHeaderPlate(const HeaderPlateJoint& joint);
// Why the plate or its bolts do not fit the beam or the column ("": they do).
std::string headerPlateClash(const HeaderPlateJoint& joint);

// The end of a brace: one or two angles, or a tube with a tongue plate welded into its slotted end,
// bolted to a gusset plate that is welded into the corner of a column and a beam, or to a column's
// flange (or an unknown support) alone. The bolts lie on the system line, the brace's.
//
// In the corner the line meets the corner of the column's flange and the beam's top flange: the
// welds along the two carry the force's upright and level parts as shears alone, which is in
// equilibrium with it (the lower bound theorem). On one edge the line meets the weld's middle.
enum class BraceSupport { Corner, Column, Unknown };
struct BraceJoint {
    ToolboxKind braceKind = ToolboxKind::EqualAngle;  // an angle, or a square, rectangular or round tube
    std::string braceSize = "80 x 8", braceGrade = "S235";
    bool two = false;                        // an angle on each side of the gusset
    bool longOnGusset = true;                // the longer leg of an unequal angle on the gusset
    std::string size = "M20", boltClass = "8.8";
    int rows = 3, columns = 1;               // along the brace; side by side (a tube's tongue: 1 or 2)
    double p1 = 60.0, p2 = 60.0, e1 = 40.0;  // the pitches; the ends of the brace and the gusset
    double e2 = 40.0;                        // the gusset's side edge at its outer end
    double g = 0.0;                          // an angle's gauge from its heel (0: the usual one)
    std::string gussetGrade = "S235";
    double tg = 10.0, a = 5.0;               // the gusset and the throat of its two fillets
    double tt = 10.0, bt = 0.0;              // a tube's tongue: thickness, width (0: the tube's and its welds)
    double at = 4.0, slot = 0.0;             // the throat of its four fillets and their length (0: worked out)
    double angle = 45.0;                     // the brace from the level, degrees
    BraceSupport support = BraceSupport::Corner;
    ToolboxKind columnKind = ToolboxKind::WideBeamB, beamKind = ToolboxKind::IBeam;
    std::string columnSize = "200", columnGrade = "S235", beamSize = "300", beamGrade = "S235";
    double clear = 20.0;                     // from the brace's end to the column and the beam
    double gap = 10.0;                       // from the column to the beam's end
    double hg = 0.0;                         // the welded edge on a column or an unknown support (0: worked out)
    double force = 0.0;                      // kN (+ tension)
    // The brace itself in compression: between the nodes at its two ends (mm, 0: not checked), the
    // same joint at both; the buckling length over it, and how many packs hold two angles together
    // between the gussets.
    double length = 0.0, lengthFactor = 1.0;
    int packs = 0;
    // Two braces crossing in a bay, 'bay' wide between the columns' flanges and 'storey' high between
    // the beams' (mm): they give the angle and the length, the corner is the support. Angles run
    // through on the two faces of the gussets, a pack between them and a bolt through all three where
    // they cross; of two tubes one runs through, with a plate welded through its slots that the two
    // halves of the other are bolted to. 'otherForce' is what the other brace carries (+ tension).
    bool cross = false;
    double bay = 6000.0, storey = 4000.0, otherForce = 0.0;
    // How the beam is held by the column in a corner: a fin plate, web angles or a header plate (or
    // none: left out). The beam, the column and the gap at the beam's end are the brace's own.
    std::optional<FinPlateJoint> finPlate;
    std::optional<CleatJoint> cleats;
    std::optional<HeaderPlateJoint> headerPlate;
    bool beamHeld() const { return finPlate || cleats || headerPlate; }
};
// The joint with what the bay says of it, and its beam's joint with the brace's beam and column.
BraceJoint braceInBay(const BraceJoint& joint);
// Where it all lies, mm: 'along' the brace from the point the system line meets the support at;
// the gusset's outline in the plane of the joint (level away from the column, up).
struct BraceGeometry {
    bool tube = false;
    double g = 0.0, leg = 0.0, depth = 0.0;  // the angle's gauge and leg; the tube's height in the plane
    double end = 0.0, first = 0.0, last = 0.0;  // the brace's (its tongue's) end, the bolts nearest and farthest
    double gussetEnd = 0.0, gussetWidth = 0.0;
    double tubeEnd = 0.0, slot = 0.0, tongueWidth = 0.0;
    double onColumn = 0.0, onBeam = 0.0;     // the welded edges
    double snipe = 0.0;                      // the gusset's cut corner
    std::vector<Point2> gusset;
    double whitmore = 0.0;                   // the width the bolts spread to by 30 degrees
    double strut = 0.0;                      // the gusset's free length behind it, the mean of three
    // A cross: the braces' length between the corners; along a brace from the crossing the ends of
    // the interrupted tube's tongue, its nearest bolts, the centre plate's end (a pack's half side),
    // and how long the slot is in the tube that runs through.
    double diagonal = 0.0, centreEnd = 0.0, centreFirst = 0.0, centreHalf = 0.0, centreSlot = 0.0;
};
std::optional<BraceGeometry> braceGeometry(const BraceJoint& joint);
struct BraceCheck {
    BraceGeometry at;
    double FvRd = 0.0;                       // kN per bolt, all its planes
    double bolts = 0.0, braceBearing = 0.0, gussetBearing = 0.0;  // kN, the group
    // Tension only: the brace gross and net (3.10.3; a tube at its slot), block tearing, the gusset.
    double braceGross = 0.0, braceNet = 0.0, braceBlock = 0.0;
    double gussetSection = 0.0, gussetBlock = 0.0;
    double gussetBuckling = 0.0, tongueBuckling = 0.0;            // compression only
    double tongueSection = 0.0, tongueWelds = 0.0, tubeWalls = 0.0;  // a tube's
    double columnWelds = 0.0, beamWelds = 0.0;
    double gussetEdge = 0.0;                 // the gusset along its welds
    double columnWeb = 0.0;                  // the column's web behind the gusset (not in a corner)
    double lag = 1.0;                        // a tube's shear lag factor
    double slenderness = 0.0, chi = 1.0;     // the gusset's
    // The brace buckling between its nodes (0: no length given), with the clause it goes by: one
    // angle held by two bolts or more by Annex BB.1.2, by one bolt with its eccentricity; two angles
    // as one member when their packs are near enough (6.4.4), else one by one; a tube with half the
    // lap's eccentricity (6.3.3).
    double member = 0.0, memberSlenderness = 0.0, memberChi = 1.0;
    std::string memberClause;
    // A cross: the buckling lengths in the plane of the bay and out of it (DIN 18800-2 Table 15), the
    // brace through its hole or slot at the crossing pulled and pushed, the centre plate.
    double lengthIn = 0.0, lengthOut = 0.0;
    double crossing = 0.0, crossingPushed = 0.0;
    double centrePlate = 0.0, centreBuckling = 0.0;
    double tension = 0.0, compression = 0.0; // kN, the joint's resistances (the brace's with its length)
    std::string governsTension, governsCompression;
    // The beam's joint to the column: its shear, what it carries, what governs it.
    double beamAxial = 0.0, beamJointAlong = 0.0, beamJointUse = 99.0;  // the force along the beam, its resistance; both forces
    double beamShear = 0.0, beamJoint = 0.0;
    std::string governsBeam;
    double use = 0.0;                        // by the force's sign, or the beam's joint
    std::vector<std::string> notes;
};
std::optional<BraceCheck> checkBrace(const BraceJoint& joint);
// Why its bolts do not fit, or its tongue the tube ("": they do).
std::string braceClash(const BraceJoint& joint);

// A bolted splice of an I or H beam with cover plates, bearing type (category A): on each flange
// an outer plate (and two inner ones beside the web, in double shear), 'flangeRows' rows of two
// bolts each side of the joint; on the web two plates in double shear, 'webRows' by 'webColumns'
// bolts each side. The moment shared by the flanges and the web as their second moments, the axial
// force as their areas; the web's bolts take the shear at their eccentricity from the joint and
// the web's moment by the polar method. Checks the bolts (shear, bearing, 3.7), the plates (gross,
// net, the web plates' combined stress) and the beam's flange net in tension (6.2.5(4)).
struct BeamSplice {
    ToolboxKind beamKind = ToolboxKind::IBeam;
    std::string beamSize = "300", beamGrade = "S235", plateGrade = "S235";
    std::string size = "M20", boltClass = "8.8";
    bool threadsInShear = true;
    int flangeRows = 3;
    double fp1 = 70.0, fe1 = 40.0;   // along the beam: the pitch, the ends of the plate and the beam
    double wf = 90.0;                // the gauge of the two bolts across a flange
    double tfo = 12.0, bfo = 0.0;    // the outer plate: thickness, width (0: the flange's)
    bool innerPlates = false;
    double tfi = 10.0;               // the inner plates' thickness (each (b − tw − 2r)/2 wide)
    int webRows = 3, webColumns = 1;
    double wp1 = 70.0, wp2 = 60.0;   // the web's bolts: vertical pitch, horizontal pitch
    double we1 = 40.0, we2 = 40.0;   // the web plates' top and bottom edge; the bolts' end distance
    double twp = 8.0, hwp = 0.0;     // the web plates' thickness and height (0: as the bolts need)
    double gap = 10.0;               // between the beams' ends
    double moment = 0.0, shear = 0.0, axial = 0.0;  // kN·m, kN, kN (+ tension)
};
struct BeamSpliceCheck {
    double Mf = 0.0, Mw = 0.0;               // kN·m, the flanges' and the web's share
    double Ff = 0.0;                         // kN, the larger flange force
    double Nw = 0.0, Vw = 0.0, ecc = 0.0;    // the web: kN, kN, mm from the joint to its bolt group
    double flangeBolts = 0.0;                // kN, one side's bolts of a flange (3.7)
    double flangePlates = 0.0;               // kN, its plates, gross or net
    double flangeNet = 0.0;                  // kN, the beam's flange with its holes (tension)
    double FvRd = 0.0;                       // kN per bolt, all its shear planes
    double webBoltForce = 0.0, webBoltRd = 0.0;  // kN on the worst web bolt and what it carries
    double webPlateHeight = 0.0;
    double webPlateStress = 0.0, webPlateLimit = 0.0;  // N/mm² √(σ² + 3τ²) on the net section
    double webPlateShear = 0.0;              // kN, gross and net in shear
    double useFlange = 0.0, useWeb = 0.0, worst = 0.0;
    std::vector<std::string> notes;
};
std::optional<BeamSpliceCheck> checkBeamSplice(const BeamSplice& splice);

// A column base by EN 1993-1-8 (6.2.5, 6.2.6.9–12, 6.2.8, 6.3.4) with EN 1992-1-1 6.7: an I or H
// column welded to a base plate on grout and concrete, held down by two anchors each side, outside
// the flanges or between them. Compression under a flange: the T-stub of 6.2.5 (c = tp √(fy /
// (3 fjd γM0)), fjd = βj α fcd), capped by the column's flange and web (6.2.6.7); tension at the
// anchors: the plate's T-stub (Table 6.6), with no prying where the anchors are long (Lb > Lb*,
// 6.2.4.1(2)); the moment from the lever arms of Table 6.7 for the axial force at hand; shear by
// friction and the anchors (6.2.2); the stiffness of 6.3.4 with its eccentricity.
const std::vector<std::pair<std::string, double>>& concreteClasses();  // "C25/30", fck
struct ColumnBase {
    ToolboxKind columnKind = ToolboxKind::WideBeamB;
    std::string columnSize = "200", columnGrade = "S235", plateGrade = "S235";
    double lp = 400.0, bp = 300.0, tp = 25.0;   // the plate: along the web, across, thick
    std::string concrete = "C25/30";
    double alpha = 1.5;                          // EN 1992-1-1 6.7: √(Ac1 / Ac0), 1 to 3
    double grout = 30.0;                         // mm
    std::string anchor = "M20", anchorClass = "5.6";
    bool outside = true;                         // the anchors beyond the flanges (else between them)
    double ea = 50.0;                            // the anchors from the flange's face (outer or inner)
    double wa = 200.0;                           // the gauge of the two anchors across
    double af = 8.0, aw = 5.0;                   // the throats of the column's welds to the plate
    double axial = 0.0, moment = 0.0, shear = 0.0;  // kN (+ compression), kN·m, kN
    double columnLength = 0.0;                   // mm, for the stiffness class (0: not classified)
    // About the weak axis: its moment (kN·m), checked with the strong axis's by a linear interaction.
    double momentZ = 0.0;
    double shearZ = 0.0;                         // kN across the web, with 'shear' as one force
    // The anchors in the concrete by EN 1992-4 (headed, cast in): the embedment hef, the head's
    // diameter (0: 1.7 d), cracked concrete or not; the foundation's edges from the anchors' axes
    // along the web and across it (0: far), its depth.
    double hef = 200.0, dh = 0.0;
    bool cracked = true;
    double cx = 0.0, cy = 0.0, foundation = 0.0;
};
struct ColumnBaseCheck {
    double fjd = 0.0, c = 0.0;                   // N/mm², mm
    double beff = 0.0, leff = 0.0;               // mm, the compression T-stub under a flange
    double FcRd = 0.0;                           // kN under a flange (the column flange caps it)
    double NjRd = 0.0;                           // kN, the plate in compression alone (flanges and web)
    double m = 0.0, leffT = 0.0;                 // the tension T-stub
    double Lb = 0.0, LbStar = 0.0;
    bool prying = true;
    double FtRd = 0.0;                           // kN at the anchors of one side
    int mode = 0;                                // 1, 2, 3, or 12 (no prying)
    double zT = 0.0, zC = 0.0;                   // mm from the column's axis
    double Ft = 0.0, Fc = 0.0;                   // kN on the tension side and the compression side
    std::string state;                           // "one side in tension", "both in compression", "both in tension"
    double MjRd = 0.0;                           // kN·m at this axial force
    double VRd = 0.0, friction = 0.0, anchorsShear = 0.0;  // kN
    double weldRd = 0.0;                         // kN, the tension flange's welds across
    double SjIni = 0.0;                          // kN·m/rad
    double rigidLimit = 0.0;                     // kN·m/rad, 30 E Ic / Lc (0: no length)
    std::string stiffnessClass;
    double useTension = 0.0, useCompression = 0.0, useShear = 0.0, useWeld = 0.0, worst = 0.0;
    // The weak axis (the column's z): the compression under the two flanges' tips, the tension at
    // the anchors of one side across; its state, forces and Mj,Rd,z at this axial force; the two
    // moments together My/Mj,Rd,y + Mz/Mj,Rd,z ≤ 1 (a safe, linear interaction).
    double zTz = 0.0, zCz = 0.0, FtRdZ = 0.0, FcRdZ = 0.0, FtZ = 0.0, FcZ = 0.0, MjRdZ = 0.0;
    std::string stateZ;
    double useBiaxial = 0.0;
    // EN 1992-4 (γMc 1.5 for cast-in anchors): per anchor the steel NRd,s and pull-out NRd,p, the
    // tension anchors' concrete cone NRd,c (with Ac,N / A0c,N of
    // all that are pulled together, ψs,N, ψre,N, ψec,N); in shear the steel
    // VRd,s per anchor, the pry-out VRd,cp of the four and the front anchors' concrete edge VRd,c
    // (towards cx; 0: far); the loads on them and the interactions (7.2.3).
    struct Anchorage {
        double NRds = 0.0, NRdp = 0.0, NRdc = 0.0;
        double AcN = 0.0, A0cN = 0.0, psiS = 1.0, psiRe = 1.0, psiEc = 1.0;
        double VRds = 0.0, VRdcp = 0.0, VRdc = 0.0;
        double NEd1 = 0.0, NEdg = 0.0, VEd1 = 0.0, VEdg = 0.0;  // kN: the worst anchor, the group
        double betaNs = 0.0, betaNp = 0.0, betaNc = 0.0, betaVs = 0.0, betaVcp = 0.0, betaVc = 0.0;
        double steel = 0.0, concrete = 0.0;  // βN,s² + βV,s², βN^1.5 + βV^1.5
        double use = 0.0;
        std::string governs;
    } anchorage;
    std::vector<std::string> notes;
};
std::optional<ColumnBaseCheck> checkColumnBase(const ColumnBase& base);

// A column of a braced frame under its beams, in simple construction: the beams' reactions act off
// its faces (NCCI SN005: 100 mm unless given), what they turn it with is shared by its lengths
// below and above the floor as their stiffness, and falls to nothing at the next floor. Each length
// is checked where the beams are (EN 1993-1-1 6.2.9) and in buckling with both moments (6.3.3).
struct ColumnBeam {
    double shear = 0.0;                      // kN, its reaction (0: no beam)
    double off = 100.0;                      // mm, from the column's face to the line it acts on
};
struct ColumnUnderBeams {
    ToolboxKind kind = ToolboxKind::WideBeamB;
    std::string size = "200", grade = "S235";
    double above = 0.0;                      // kN from the storeys above (+ compression)
    ColumnBeam flangeA, flangeB;             // on the two flanges: they bend it about the strong axis
    ColumnBeam webA, webB;                   // on the web's two sides: about the weak one
    double momentY = 0.0, momentZ = 0.0;     // kN·m at the floor besides, turning as the beams A do
    double below = 4000.0;                   // mm, the column's length to the next floor or the base
    double over = 0.0;                       // and up to the floor above (0: the column ends here)
    double factorY = 1.0, factorZ = 1.0;     // the buckling lengths over these
};
struct ColumnLength {
    double N = 0.0, My = 0.0, Mz = 0.0;      // kN, kN·m where the beams are
    double section = 0.0;                    // the use of the section there (6.2.9)
    MemberCheck member;                      // and of the length in buckling
};
struct ColumnUnderBeamsCheck {
    double beams = 0.0;                      // kN, the reactions together
    double armA = 0.0, armB = 0.0;           // mm from the column's axis, the beams on the flanges
    double armWebA = 0.0, armWebB = 0.0;     // and on the web
    double My = 0.0, Mz = 0.0;               // kN·m at the floor, both lengths together
    double share = 1.0;                      // of them in the length below
    ColumnLength below;
    std::optional<ColumnLength> over;
    double use = 0.0;
    std::string decides;
    std::vector<std::string> notes;
};
std::optional<ColumnUnderBeamsCheck> checkColumnUnderBeams(const ColumnUnderBeams& column);

// A column's splice on site, the upper column no larger than the lower one: cover plates on the
// flanges and both sides of the web, with packs where the columns differ, or end plates welded to
// the two and bolted together. Machined for contact the compression goes straight through and what
// joins them takes 25 % of it at least; with a gap it takes everything, the moments not less than
// 25 % of the section's and the shears 2.5 % of its axial resistance (EN 1993-1-8 6.2.7.1(13), (14)).
struct ColumnSplice {
    ToolboxKind upperKind = ToolboxKind::WideBeamB, lowerKind = ToolboxKind::WideBeamB;
    std::string upperSize = "200", lowerSize = "200", grade = "S235", plateGrade = "S235";
    bool endPlates = false;                  // else cover plates
    std::string size = "M20", boltClass = "8.8";  // the threads in the shear planes
    // Cover plates: on each flange 'flangeRows' rows of two bolts at the gauge wf each side of the
    // joint; on the web 'webRows' rows of 'webLines' bolts.
    bool contact = true;
    double gap = 10.0;                       // between the columns without contact
    int flangeRows = 2;
    double fp1 = 70.0, fe1 = 40.0, wf = 120.0;
    double tfo = 12.0;                       // the outer plates, as wide as the upper flange
    bool innerPlates = false;                // two more inside each flange (columns of one size)
    double tfi = 10.0;
    int webRows = 1, webLines = 2;
    double wp1 = 70.0, we1 = 40.0;           // along the column: the pitch, the ends
    double wp2 = 60.0, we2 = 35.0;           // across: the pitch, the plates' edges
    double twp = 8.0;                        // each of the two
    // End plates: lp along the web, bp across, tp thick, four bolts 'ea' off the upper column's
    // flanges, outside them or between them, at the gauge w.
    double lp = 230.0, bp = 230.0, tp = 20.0, ea = 45.0, w = 110.0;
    bool outside = false;
    double af = 6.0, aw = 4.0;
    // kN (+ compression), kN·m about the strong and the weak axis, kN along the web and across it.
    double axial = 0.0, momentY = 0.0, momentZ = 0.0, shearZ = 0.0, shearY = 0.0;
    // Of a braced column: mm between the floors that hold it (0: its buckling is not counted) and the
    // splice above the lower one. The compression bows it by the imperfection its buckling curve
    // stands for (EN 1993-1-1 5.3.2(11)), a half sine wave about one axis at a time, and makes the
    // given moments larger.
    double length = 0.0, above = 500.0;
};
struct SpliceRow {
    std::string name;
    double acting = 0.0, resistance = 0.0;   // 0 resistance: an interaction, its use alone
    std::string unit;
    double use = 0.0;
    std::string clause;
};
struct ColumnSpliceCheck {
    double packFlange = 0.0, packWeb = 0.0;  // mm, each
    double webPlateHeight = 0.0;
    double FvRd = 0.0, betaPack = 1.0;       // kN per flange bolt, all its planes; for the packs
    double flangeForce = 0.0;                // kN in the plates of one flange (or the bolts of one side)
    double webForce = 0.0, webMoment = 0.0;  // kN, kN·m in the web's
    bool pulled = false;                     // something parts: not all of the section stays pressed
    double m = 0.0, FtRd = 0.0;              // end plates: mm, kN, the T-stub of one side's two bolts
    // From the column's buckling, at the splice, each about one axis: kN·m, the kN of shear with it,
    // the bow e0 mm, and how much larger the given moments get, 1 / (1 - N / Ncr).
    double bowY = 0.0, bowZ = 0.0, bowShearZ = 0.0, bowShearY = 0.0, e0Y = 0.0, e0Z = 0.0, growY = 1.0, growZ = 1.0;
    std::vector<SpliceRow> rows;
    std::string clash;                       // why it does not fit ("": it does)
    double use = 0.0;
    std::string decides;
    std::vector<std::string> notes;
};
std::optional<ColumnSpliceCheck> checkColumnSplice(const ColumnSplice& splice);

}  // namespace ctrl3d::core
