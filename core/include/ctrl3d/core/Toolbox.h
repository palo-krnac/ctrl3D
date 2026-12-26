#pragma once

#include <optional>
#include <string>
#include <vector>

#include "ctrl3d/core/Document.h"

// The toolbox: standard parts made to size. Each one is an ordinary part,
// built from sketches and features, so it can be opened and changed.
namespace ctrl3d::core {

// Whose numbers the parts go by. The sizes differ in places: a DIN hexagon
// for M10, M12 and M14 is 1 mm wider than the ISO one, DIN nuts are lower.
enum class Standard { Iso = 0, Din = 1 };

enum class ToolboxKind {
    HexBolt,           // hexagon head screw, threaded to the head
    SocketCapScrew,    // cylinder head with a hexagon socket
    CountersunkScrew,  // countersunk head with a hexagon socket
    SetScrew,          // headless, hexagon socket, flat point
    HexNut,
    Washer,
    ParallelPin,
    ParallelKey,       // round-ended key for a shaft
    ExternalCirclip,   // retaining ring for a shaft
    InternalCirclip,   // retaining ring for a bore
    BallBearing,       // deep groove ball bearing: rings, balls and cage
    // Appended, so that the numbers of the kinds above stay as they were.
    HexBoltPartial,    // hexagon head bolt with a plain shank under the head
    ButtonHeadScrew,   // low domed head with a hexagon socket
    SlottedCheeseScrew,
    SetScrewCone,      // set screw with a cone point
    ThreadedRod,
    ThinNut,
    LockNut,           // with a nylon ring
    LargeWasher,
    SpringWasher,
    InsertBearing,     // UC: ball bearing with a spherical outside for a housing
    PillowBlock,       // UCP: bearing unit on a foot
    FlangeUnit4,       // UCF: square flange, four bolts
    FlangeUnit2,       // UCFL: oval flange, two bolts
    TakeUpUnit,        // UCT: slides in a frame to tension a belt
    IBeam,             // IPE
    WideBeamA,         // HEA
    WideBeamB,         // HEB
    WideBeamM,         // HEM: thick flanges
    IBeamN,            // IPN: flanges that taper 14 %
    Channel,           // UPE
    ChannelN,          // UPN: flanges that taper
    EqualAngle,        // L
    UnequalAngle,      // L with two different legs
    SquareTube,        // square hollow section
    RectTube,          // rectangular hollow section
    HotSquareTube,     // square hollow section, hot finished (EN 10210)
    HotRectTube,       // rectangular hollow section, hot finished
    FlatBar,           // FL (EN 10058)
    RoundTube,
    StepperMotor,      // NEMA 17, 23, 34
    ServoMotor,        // AC servo motor with a square flange of 40, 60 or 80 mm
    PlanetaryGearbox,  // in line, round output flange, frames 40 to 120
    ZPurlin,           // cold-formed Z with lips, galvanized: purlins
    CPurlin,           // cold-formed C with lips
};

enum class ToolboxGroup { Screws, Nuts, Washers, Pins, Rings, Bearings, Units, Profiles, Motors, Gearboxes };

struct ToolboxEntry {
    ToolboxKind kind;
    const char* id;    // stable name, for files and tools: "hex_bolt"
    const char* name;  // English display name
    bool hasLength;    // the part comes in lengths
    ToolboxGroup group;
    // A profile: the part is only its cross-section as a sketch, to be
    // extruded to whatever length is needed.
    bool sketchOnly;
};

// Every kind of part, in display order.
const std::vector<ToolboxEntry>& toolboxKinds();
const ToolboxEntry* findToolboxKind(const std::string& id);

// The sizes a kind comes in: "M8", "6" (a pin), "8 x 7" (a key), "6204".
std::vector<std::string> toolboxSizes(ToolboxKind kind);
// The cross-section values of a profile, as the steel tables give them (EN 10365, EN 10219,
// EN 1993-1-1), in mm: y-y is the strong axis (across the height), z-z the weak one.
struct SectionValues {
    double area = 0.0;                 // A, mm²
    double mass = 0.0;                 // G, kg/m (steel, 7850 kg/m³)
    double surface = 0.0;              // AL, painted surface, m²/m
    double Iy = 0.0, Iz = 0.0;         // second moments of area, mm⁴
    double Wely = 0.0, Welz = 0.0;     // elastic section moduli, mm³
    double Wply = 0.0, Wplz = 0.0;     // plastic section moduli, mm³
    double iy = 0.0, iz = 0.0;         // radii of gyration, mm
    double It = 0.0;                   // torsion constant, mm⁴
    double Wt = 0.0;                   // torsion modulus of a closed section, mm³ (0: open)
    double Iw = 0.0;                   // warping constant, mm⁶
    double Avz = 0.0;                  // shear area along the height, mm²
    double cy = 0.0, cz = 0.0;         // the centroid from the profile's own origin, mm
    double Iyz = 0.0;                  // product of area about the centroid, mm⁴ (an angle's)
    double Iv = 0.0, iv = 0.0;         // the least principal second moment (mm⁴) and its radius (mm)
};
// Of any profile (a sketch's region): area, centroid, second moments, elastic and plastic moduli
// (about axes through the centroid parallel to the sketch's), radii, painted surface; the height
// along the sketch's Y unless 'heightAlongX'. Torsion and shear are left to the tables.
SectionValues sectionValues(const Profile& profile, bool heightAlongX = false);
// Of a rolled or hollow profile of the toolbox: all of them, the torsion and warping constants
// and the shear area by the tables' formulas; nothing for another kind.
std::optional<SectionValues> toolboxSection(ToolboxKind kind, const std::string& size);
// The table dimensions of a rolled section (IPE, HE, IPN, UPE, UPN, L), mm: height, width, web,
// flange, root radius; nothing for another kind.
struct RolledDimensions {
    double h = 0.0, b = 0.0, tw = 0.0, tf = 0.0, r = 0.0;
};
std::optional<RolledDimensions> rolledDimensions(ToolboxKind kind, const std::string& size);
// Of a cold-formed purlin: height, one flange's width, lip, sheet and the bends' inside radius, mm. As a
// rolled section it is given with its sheet as web and flange, a Z as wide as both its flanges.
struct ColdDimensions {
    double h = 0.0, b = 0.0, c = 0.0, t = 0.0, r = 0.0;
};
std::optional<ColdDimensions> coldDimensions(ToolboxKind kind, const std::string& size);

// A steel grade of EN 10025 / EN 10210 / EN 10219 for EN 1993-1-1: yield and ultimate strength,
// N/mm², up to 40 mm thick (fy40) and from 40 to 80 mm (fy80).
struct SteelGrade {
    std::string name;
    double fy40 = 235.0, fy80 = 215.0, fu = 360.0;
};
const std::vector<SteelGrade>& steelGrades();
const SteelGrade* findSteelGrade(const std::string& name);

// What a member carries (EN 1993-1-1): N kN (compression positive, tension negative), My about the
// strong axis and Mz about the weak one kN·m, Vz kN along the height; the buckling lengths mm
// (0: no buckling about that axis).
struct MemberLoads {
    double N = 0.0, My = 0.0, Mz = 0.0, Vz = 0.0;
    double LcrY = 0.0, LcrZ = 0.0;
    // Lateral torsional buckling of an I, H or channel in bending: the length between the holds of
    // the compressed flange mm (0: held all along) and C1 of the moment's shape (1.0 a uniform
    // moment, 1.13 a uniform load, 1.35 a load at the middle, 1.77 a moment falling to nothing).
    double LcrLT = 0.0, C1 = 1.0;
    // Where a transverse load acts: 0 at the shear centre, +1 on the top (compressed) flange, which
    // lowers Mcr, -1 hanging from the bottom one, which raises it.
    int loadLevel = 0;
};
// The check of a toolbox profile: its class (Table 5.2), the resistances (γM0 = γM1 = 1.0), the
// flexural buckling reduction by the curves of Table 6.2, lateral torsional buckling of rolled I, H
// and channels (6.3.2.3, Mcr of a doubly symmetric beam with its load at the shear centre), the use
// of each and of them together (6.61 and 6.62 with the factors of Annex B under compression, the
// plain sum otherwise), and what it leaves out.
struct MemberCheck {
    int sectionClass = 0;              // 1 to 4
    double fy = 0.0;                   // N/mm²
    double NplRd = 0.0, NbRdY = 0.0, NbRdZ = 0.0;   // kN
    double chiY = 1.0, chiZ = 1.0, lambdaY = 0.0, lambdaZ = 0.0;
    char curveY = 'a', curveZ = 'b';
    double McRdY = 0.0, McRdZ = 0.0;   // kN·m
    double VplRd = 0.0;                // kN
    double Aeff = 0.0, WeffY = 0.0, WeffZ = 0.0;  // class 4: the effective area mm², moduli mm³ (EN 1993-1-5 4.4)
    double rhoShear = 0.0;             // 6.2.8: a shear over half Vpl,Rd lowers Mc,y,Rd by ρ (0: not)
    double NbRdV = 0.0, chiV = 1.0, lambdaV = 0.0;   // an angle about its weakest axis v-v
    double McrLT = 0.0;                // the elastic critical moment, kN·m (0: no lateral torsional buckling)
    double lambdaLT = 0.0, chiLT = 1.0;
    char curveLT = 'b';
    double MbRd = 0.0;                 // kN·m: the bending resistance with lateral torsional buckling
    double useLTB = 0.0;
    // With compression and bending, Annex B (method 2): the interaction factors and the uses by
    // (6.61) and (6.62); the moments' shape factor Cm from C1.
    double Cm = 1.0, kyy = 0.0, kyz = 0.0, kzy = 0.0, kzz = 0.0;
    double use661 = 0.0, use662 = 0.0;
    double useAxial = 0.0, useBendingY = 0.0, useBendingZ = 0.0, useShear = 0.0, useTogether = 0.0;  // useTogether with Mb,Rd
    double worst = 0.0;                // the largest use; over 1: it does not carry it
    std::vector<std::string> notes;
};
std::optional<MemberCheck> checkMember(ToolboxKind kind, const std::string& size, const std::string& grade,
                                       const MemberLoads& loads);

// The lengths a size comes in, mm; empty for parts without a length.
std::vector<double> toolboxLengths(ToolboxKind kind, const std::string& size);

// What a drive can do, for choosing one by the load: its torque, the speed
// it gives that torque at and its power. A stepper motor has a holding
// torque and no rated speed or power (zero). Typical values of the size, not
// of one maker's motor.
struct DriveData {
    double torque = 0.0;  // N·m: rated (servo) or holding (stepper)
    double speed = 0.0;   // rpm, rated
    double power = 0.0;   // W, rated
    bool holding = false; // the torque is a holding torque
    double inertia = 0.0; // kg·m2, of the rotor (a motor)
    double frame = 0.0;   // mm: the flange of a motor, the frame of a gearbox
    // A gearbox: how many turns in for one turn out, and how much of the
    // power comes through. Its torque is the one allowed at the output.
    double ratio = 0.0;
    double efficiency = 1.0;
};
// Nothing for a kind that is not a drive.
std::optional<DriveData> toolboxDriveData(ToolboxKind kind, const std::string& size, double length);

// What the part is called on a drawing: "ISO 4762 - M8 x 30".
std::string toolboxDesignation(Standard standard, ToolboxKind kind, const std::string& size,
                               double length);

// The part itself. The axis of a fastener is the model's Y axis; the shaft
// of a bearing unit runs along Z, its foot or flange as it would be bolted
// down. A profile is one sketch on the Front plane. Nothing, with 'error'
// set, for a size or length the kind does not come in.
std::optional<Document> toolboxPart(Standard standard, ToolboxKind kind, const std::string& size,
                                    double length, std::string* error = nullptr);

// The coarse pitch of a metric thread of this nominal diameter, mm; 0 when
// the diameter is not a standard one.
double coarsePitch(double diameter);

// The wall of a thread, seen in a section through the axis: points
// (radius, height) from 'from' to 'to' along the axis, in that order, that
// swing between the crests and the roots, one tooth per pitch. 'internal' is
// the thread of a nut or a hole, whose crests are the smaller radius. The
// teeth are rings, not one helix: the look and the sizes of a thread.
std::vector<Point2> threadWall(double diameter, double pitch, double from, double to, bool internal);

}  // namespace ctrl3d::core
