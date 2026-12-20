#pragma once

// Gears (R10): cylindrical gears cut by a rack the way a hob cuts them, so the flank is the exact
// involute and the root the trochoid the rack's rounded tip leaves (ISO 53 basic rack, ISO 21771
// geometry), with profile shift, helix and the tooth thinned for backlash; internal gears, racks
// and planetary sets; the pair worked out (centre distance, working pressure angle, contact and
// overlap ratio, clearance, backlash, undercut, interference) and rated to ISO 6336 (contact and
// bending, method B, KV by method C); the data of a drawing's gear table (ISO 1340) with the span
// measurement over k teeth.
//
// Lengths are millimetres, angles degrees where a person gives them, forces newtons, torques
// newton metres, stresses N/mm2.

#include <array>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "ctrl3d/core/Assembly.h"
#include "ctrl3d/core/Document.h"
#include "ctrl3d/core/Drawing.h"
#include "ctrl3d/core/Sketch.h"

namespace ctrl3d::core::gear {

// A bevel gear is straight (its teeth run to the apex of its pitch cone); it needs its mate's teeth
// and the angle between the shafts for its cone.
// A worm (ZA, DIN 3975 / ISO 14521: a straight-sided axial section) drives its worm wheel at 90°.
enum class Kind { External, Internal, Rack, Bevel, Worm, WormWheel };
const char* kindName(Kind kind);  // "external", "internal", "rack", "bevel", "worm", "worm-wheel"
std::optional<Kind> kindFrom(const std::string& name);

// Which way the teeth run from the plane they stand on: from it (0 to b), back (-b to 0), or across
// it (-b/2 to b/2). The hubs go with them.
enum class Direction { Forward, Reverse, Symmetric };
// Where a hub stands out of the teeth: none, on the front (+Z) face, the back face, or both.
enum class Hub { None, Front, Back, Both };
// What the hole in the middle takes. 'bore' gives its size: the shaft's diameter (a square, a
// hexagon: across flats; a straight-sided spline: its minor diameter d; an involute spline: its
// reference diameter dB). Without a bore there is no hole.
enum class Shaft {
    Bore,           // a plain round hole
    Keyway,         // with a keyway for a parallel key, DIN 6885-1 / ISO 773
    TwoKeyways,     // two, opposite
    DFlat,          // a round hole with one flat
    DoubleD,        // two flats, opposite
    Square,
    Hexagon,
    SplineIso14,    // straight-sided spline hub, ISO 14 (light or medium series)
    SplineDin5480,  // involute spline hub, DIN 5480 (30°)
};
const char* shaftName(Shaft shaft);  // "bore", "keyway", "two-keyways", "d-flat", "double-d", ...
std::optional<Shaft> shaftFrom(const std::string& name);
const char* hubName(Hub hub);        // "none", "front", "back", "both"
std::optional<Hub> hubFrom(const std::string& name);
const char* directionName(Direction direction);  // "forward", "reverse", "symmetric"
std::optional<Direction> directionFrom(const std::string& name);

// One gear. A helix angle above zero is a right-hand helix, below zero a left-hand one.
struct Spec {
    Kind kind = Kind::External;
    double module = 2.0;         // normal module mn
    int teeth = 20;              // z; a rack: how many teeth along it
    double pressureAngle = 20.0; // normal pressure angle αn, degrees
    double helixAngle = 0.0;     // β, degrees
    double shift = 0.0;          // profile shift coefficient x (an internal gear: + gives thicker teeth)
    double width = 20.0;         // face width b
    // The basic rack (ISO 53 profile A: 1, 1.25, 0.38), as multiples of the module.
    double addendum = 1.0;       // haP*
    double dedendum = 1.25;      // hfP*
    double rootRadius = 0.38;    // ρfP*
    // How much thinner each tooth is cut than the nominal tooth, across the tooth on the reference
    // circle (normal section), for backlash: the tooth thickness allowance.
    double thinning = 0.0;
    double bore = 0.0;           // a hole through the middle (not an internal gear)
    double rim = 0.0;            // an internal gear: its outer diameter (0: 6 modules below the root);
                                 // a rack: its height under the teeth' root (0: 2 modules)

    // The body round the teeth (0 where a size is given means the usual one).
    Direction direction = Direction::Forward;
    Hub hub = Hub::None;
    double hubDiameter = 0.0;    // 0: 1.8 x the bore, kept under the root circle
    double hubLength = 0.0;      // how far each hub stands out of the teeth; 0: as the bore, at least b/2
    Shaft shaft = Shaft::Bore;
    double flat = 0.0;           // D or double D: across the flat(s); 0: 0.9 or 0.8 x the bore
    int splineSeries = 0;        // ISO 14: 0 light, 1 medium
    double splineModule = 0.0;   // DIN 5480: its module; 0: the usual one for the size
    double setScrew = 0.0;       // a tapped hole for a set screw in the hub (or the rim): its thread M; 0: none
    double setScrewAngle = 0.0;  // where it points, degrees from +Y (over the keyway)
    double toothChamfer = 0.0;   // 45° chamfers on the teeth's tips at both faces, mm
    double boreChamfer = 0.0;    // on the hole's edges
    double hubChamfer = 0.0;     // on the hubs' outer edges
    bool web = false;            // a thin web between the rim and the hub, recessed from both faces
    double webThickness = 0.0;   // 0: b / 3, at least 2 mn
    double rimThickness = 0.0;   // under the root; 0: 3 mn
    int webHoles = 0;            // lightening holes through the web
    double webHoleDiameter = 0.0;  // 0: as large as fits
    int rackHoles = 0;           // a rack: counterbored holes for cap screws (ISO 4762) along it
    double rackScrew = 0.0;      // their thread M; 0: by the module
    // A bevel gear: 'module' is the outer transverse module (at the heel), 'width' the face width along
    // the cone; its mate's teeth and the shaft angle Σ give its pitch cone. Its apex is the origin, its
    // axis +Z, the heel further out than the toe. A hub stands on its back face.
    int mateTeeth = 0;
    double shaftAngle = 90.0;
    // A worm and its wheel: 'module' is the axial module mx, a worm's 'teeth' its starts z1 and its
    // 'width' its length; its diameter is q mx. A worm wheel's 'mateTeeth' are the worm's starts;
    // both need the same q. The lead angle γ = atan(z1 / q) is their helix angle (right-hand).
    double diameterQuotient = 10.0;

    bool operator==(const Spec&) const = default;
};

// What follows from a gear's numbers. Diameters of an internal gear are given as positive numbers:
// its tip is the smaller circle.
struct Geometry {
    double transverseModule = 0.0;
    double transversePressureAngle = 0.0;  // αt, degrees
    double baseHelixAngle = 0.0;           // βb, degrees
    double reference = 0.0;                // d
    double base = 0.0;                     // db
    double tip = 0.0;                      // da
    double root = 0.0;                     // df
    double form = 0.0;                     // dFf: where the involute starts, above the root fillet
    double toothThickness = 0.0;           // sn on the reference circle, normal section, thinning taken off
    double tipThickness = 0.0;             // san on the tip circle (transverse x cos βb ~ normal)
    double lead = 0.0;                     // pz: how far the helix rises in one turn (0: spur)
    double virtualTeeth = 0.0;             // zn
    bool undercut = false;                 // the rack's tip cuts into the involute
    double minShift = 0.0;                 // the least shift without undercut
    bool pointed = false;                  // the tip is narrower than 0.2 mn
    // The span over k teeth (ISO 1340, measured square to the flanks) for checking the thickness.
    int spanTeeth = 0;
    double span = 0.0;
};
Geometry geometry(const Spec& gear);

// A straight bevel gear's cones (ISO 23509, DIN 3971): angles in degrees, lengths in mm; the tooth
// shapes on its back cone are those of its virtual cylindrical gear (Tredgold).
struct BevelGeometry {
    double pitchAngle = 0.0;           // δ
    double coneDistance = 0.0;         // Re, outer
    double meanConeDistance = 0.0;     // Rm
    double innerConeDistance = 0.0;    // Ri = Re - b
    double addendum = 0.0, dedendum = 0.0;  // hae, hfe at the heel
    double addendumAngle = 0.0, dedendumAngle = 0.0;  // θa, θf
    double faceAngle = 0.0, rootAngle = 0.0;          // δa, δf
    double outerTip = 0.0;             // dae
    double meanPitch = 0.0;            // dm
    double meanModule = 0.0;           // mm
    double virtualTeeth = 0.0;         // zv = z / cos δ
    double crown = 0.0;                // from the apex to the crown point (the heel's tip), along the axis
    double front = 0.0, back = 0.0;    // the flat front and back faces, from the apex along the axis
};
BevelGeometry bevel(const Spec& gear);
// The section of a bevel gear's teeth on the plane z = 'height' (square to its axis): where the
// lines from the apex through its tooth flanks on the back cone meet the plane. Every section is the
// same loop scaled by its height. Counter-clockwise, a tooth on +Y.
Loop bevelSection(const Spec& gear, double height, int perFlank = 12);
// One tooth of that section down to the axis, between the middles of the spaces either side of it
// (at 90° ± 180° / z): a slice whose copies make the gear.
Loop bevelToothSection(const Spec& gear, double height, int perFlank = 12);

// A worm and its wheel (DIN 3975): lengths in mm, angles in degrees.
struct WormGeometry {
    double leadAngle = 0.0;           // γ
    double axialPitch = 0.0;          // px = π mx
    double lead = 0.0;                // pz = z1 px
    double wormPitch = 0.0;           // d1 = q mx
    double wormTip = 0.0, wormRoot = 0.0;  // da1, df1
    double wheelPitch = 0.0;          // d2 = z2 mx
    double wheelThroat = 0.0;         // da2, at the middle of the face
    double wheelOutside = 0.0;        // de2, at the faces
    double wheelRoot = 0.0;           // df2
    double throatRadius = 0.0;        // rk: the hollow round the worm
    double centreDistance = 0.0;      // a = (d1 + d2) / 2 + x2 mx
    double normalModule = 0.0;        // mn = mx cos γ
    double normalPressureAngle = 0.0; // tan αn = tan αx cos γ
};
// From a worm (its mate's teeth in 'mateTeeth') or a worm wheel (the worm's starts in 'mateTeeth').
WormGeometry worm(const Spec& gear);
// A worm wheel as the helical gear it is cut like, tip at the outside diameter (the throat is cut
// out of it round the worm afterwards): its normal module, pressure angle and helix.
Spec wormWheelAsHelical(const Spec& wheel);

// The sizes the body comes to, with the usual ones filled in, and what the shaft hole is called
// ("Ø20 H7, keyway DIN 6885 6 x 6", "ISO 14 - 6 x 23 x 26", "DIN 5480 - N25 x 1.25 x 18 x 9H").
struct Body {
    double from = 0.0, to = 0.0;           // the teeth along Z
    double hubDiameter = 0.0;              // 0: no hub
    double frontHub = 0.0, backHub = 0.0;  // how far each stands out
    double webOuter = 0.0, webInner = 0.0, webThickness = 0.0;  // the recess (none when 0)
    int webHoles = 0;
    double webHoleDiameter = 0.0, webHoleCircle = 0.0;
    double keyWidth = 0.0, keyHeight = 0.0, hubDepth = 0.0;      // a keyway: b x h, t2 in the hub
    double flat = 0.0;
    double tapDrill = 0.0;                 // for the set screw
    double setScrewAt = 0.0;               // where along Z it goes
    std::string shaft;                     // what the hole is called
    std::vector<std::string> problems;
};
Body body(const Spec& gear);

// The hole for the shaft across the axis, counter-clockwise (made a hole of the gear by the caller).
// Empty without a bore.
Loop shaftLoop(const Spec& gear);

// A parallel key and its keyway by the shaft diameter (DIN 6885-1): b x h, t1 in the shaft, t2 in
// the hub. Nothing outside 6 to 230 mm.
struct Keyway {
    double over = 0.0, upTo = 0.0;  // shafts over 'over' up to 'upTo'
    double width = 0.0, height = 0.0, shaftDepth = 0.0, hubDepth = 0.0;
};
std::optional<Keyway> keywayFor(double shaft);
// A straight-sided spline (ISO 14): N x d x D x B.
struct StraightSpline {
    int splines = 0;
    double minor = 0.0, major = 0.0, width = 0.0;
};
std::optional<StraightSpline> straightSplineFor(double minor, int series);
const std::vector<StraightSpline>& straightSplines(int series);
// An involute spline (DIN 5480) of reference diameter dB and module m: its teeth and shift, and the
// hub's internal gear.
struct InvoluteSpline {
    double reference = 0.0, module = 0.0;
    int teeth = 0;
    double shift = 0.0;
};
InvoluteSpline involuteSplineFor(double reference, double module = 0.0);
Spec splineHub(const InvoluteSpline& spline);
// Tap drill, counterbore and head of a metric screw M (ISO 4762, DIN 974-1).
struct Screw {
    double size = 0.0, tapDrill = 0.0, clearance = 0.0, counterbore = 0.0, counterboreDepth = 0.0;
};
std::optional<Screw> screwFor(double size);

// The outline of the gear across its axis, centred on the origin, a tooth on +y. The flank and the
// root fillet of each side of a tooth space are one smooth run of edges (LoopEdge::smooth), the tip
// and the root are arcs. 'perFlank' says how many points describe each run. An internal gear: its
// tooth spaces as the hole of a ring, the ring's outline a circle; a rack: its teeth along x from 0,
// the reference line at y = 0, teeth upwards. Empty when the numbers make no gear.
Profile profile(const Spec& gear, int perFlank = 24);

// One tooth of an external gear on +y as a piece of its rim: from the middle of the space on its
// right to the middle of the space on its left, down to a circle of radius 'inner'. z of them turned
// by the pitch are the rim; with 'inner' 0 a slice of the whole gear down to the axis. Empty for
// other kinds.
Profile toothSector(const Spec& gear, double inner, int perFlank = 24);

// The same outline as short straight lines within 'tolerance' mm of the true curve, for a cutting
// machine (wire, laser, water jet) and the DXF file.
Profile outline(const Spec& gear, double tolerance = 0.002);

// Why the numbers make no gear, or nothing.
std::string problem(const Spec& gear);

// The material of a gear for ISO 6336: its stiffness and the stresses it endures for long life.
struct Material {
    std::string name;
    double youngs = 206000.0;  // E, N/mm2
    double poisson = 0.3;
    double contactLimit = 1500.0;  // σHlim
    double bendingLimit = 430.0;   // σFlim
};
// Steels and an iron with typical ISO 6336-5 values (quality MQ).
const std::vector<Material>& materials();
const Material* findMaterial(const std::string& name);

// Two gears in mesh (gear 2 an internal gear meshes inside it, or a rack), with what they carry.
struct Pair {
    Spec pinion;
    Spec wheel;
    // The centre distance they are mounted at; 0: the one their shifts give.
    double centreDistance = 0.0;
    double torque = 0.0;   // on the pinion, N m
    double speed = 0.0;    // of the pinion, rpm
    std::string pinionMaterial = "16MnCr5 case hardened";
    std::string wheelMaterial = "16MnCr5 case hardened";
    double application = 1.0;  // KA
    int quality = 7;           // ISO 1328-1 accuracy grade
    double faceLoad = 1.15;    // KHβ = KFβ
    bool operator==(const Pair&) const = default;
};

struct Rating {
    // The mesh.
    double ratio = 0.0;                // z2 / z1
    double referenceDistance = 0.0;    // a, from the reference circles
    double centreDistance = 0.0;       // aw
    double shiftSum = 0.0;             // x1 + x2 that this centre distance asks for
    double workingPressureAngle = 0.0; // αwt, degrees
    double workingPitch1 = 0.0, workingPitch2 = 0.0;  // dw
    double contactRatio = 0.0;         // εα
    double overlapRatio = 0.0;         // εβ
    double totalRatio = 0.0;           // εγ
    double clearance1 = 0.0, clearance2 = 0.0;  // between a tip and the mate's root
    double backlash = 0.0;             // jt, circumferential on the working pitch circle
    double normalBacklash = 0.0;       // jbn, along the line of action
    bool interference = false;         // a tip meets its mate below where the mate's involute starts
    // The load.
    double pitchSpeed = 0.0;           // m/s
    double tangentialForce = 0.0, radialForce = 0.0, axialForce = 0.0;  // N
    double dynamic = 1.0;              // KV
    double contactStress = 0.0;        // σH, N/mm2
    double contactSafety1 = 0.0, contactSafety2 = 0.0;   // SH
    double bendingStress1 = 0.0, bendingStress2 = 0.0;   // σF
    double bendingSafety1 = 0.0, bendingSafety2 = 0.0;   // SF
    double formFactor1 = 0.0, formFactor2 = 0.0;         // YF
    double stressFactor1 = 0.0, stressFactor2 = 0.0;     // YS
    // A worm pair: the lead angle, the sliding speed, the friction (AGMA, steel worm on a bronze
    // wheel), the efficiency driving from the worm, whether the wheel cannot drive the worm back, and
    // the torque that comes out on the wheel.
    double leadAngle = 0.0;            // γ, degrees
    double slidingSpeed = 0.0;         // vg, m/s
    double friction = 0.0;             // μ
    double efficiency = 0.0;           // η = tan γ / tan(γ + ρ')
    bool selfLocking = false;
    double outputTorque = 0.0;         // N·m on the wheel
    // Its load capacity after AGMA 6034 (a hardened steel worm, a bronze wheel): the tangential
    // force the wheel's flanks carry for long life (wear and pitting), its safety against it (taken
    // as contactSafety2, with KA), the wheel's root stress and safety (bendingStress2, bendingSafety2)
    // and the power that goes to heat in the mesh.
    double allowedForce = 0.0;         // Wt allowed, N
    double powerLoss = 0.0;            // W
    // What a person must know: a gear that is not a gear, interference, undercut, a pointed tip,
    // a contact ratio under 1.1, a safety under 1 (contact) or 1.4 (bending).
    std::vector<std::string> problems;
    std::vector<std::string> warnings;
};
Rating rate(const Pair& pair);

// The shift sum two gears need for a centre distance (external: x1 + x2, internal: x2 - x1).
double shiftSumFor(const Spec& pinion, const Spec& wheel, double centreDistance);

// A planetary set: a sun inside a ring, planets between them on a carrier; the ring held, the sun
// driving, the carrier driven.
struct Planetary {
    int sun = 20, planet = 16, ring = 52;
    int planets = 3;
    double module = 1.0;
    double pressureAngle = 20.0;
    double width = 10.0;
    double sunShift = 0.0, planetShift = 0.0, ringShift = 0.0;
    // The ring's tooth is cut shorter than the basic rack's, as rings usually are: with a full
    // addendum its tips would meet the planets below their base circle (involute interference).
    double ringAddendum = 0.8;
    double thinning = 0.0;  // every gear's tooth thinned this much for backlash
};
struct PlanetaryCheck {
    double ratio = 0.0;          // sun turns per carrier turn: 1 + ring / sun
    double sunPlanet = 0.0;      // centre distance sun - planet
    double planetRing = 0.0;     // centre distance planet - ring
    bool coaxial = false;        // the two are the same (within 0.001 mm)
    bool assembles = false;      // (sun + ring) / planets is whole: equal spacing works
    bool clear = false;          // neighbouring planets' tips do not touch
    double planetGap = 0.0;      // between neighbouring planets' tip circles
    std::vector<double> angles;  // where each planet sits round the sun, degrees
    std::vector<std::string> problems;
};
PlanetaryCheck checkPlanetary(const Planetary& set);
Spec sunOf(const Planetary& set);
Spec planetOf(const Planetary& set);
Spec ringOf(const Planetary& set);

// The rows of a drawing's gear table (ISO 1340): what each says and its value as it is printed.
std::vector<std::pair<std::string, std::string>> dataRows(const Spec& gear, const Spec* mate = nullptr,
                                                         double centreDistance = 0.0, int quality = 7);
// The part's custom properties the table links to ("Gear module" ...), and the table's keys.
std::map<std::string, std::string> properties(const Spec& gear, const Spec* mate = nullptr,
                                              double centreDistance = 0.0, int quality = 7);
// The table itself for a drawing sheet, its values linked to those properties ($PRP).
DrawingTable table(const Spec& gear, const Spec* mate = nullptr, double centreDistance = 0.0, int quality = 7);
// The table for a sheet from a part's properties alone (as a drawing view sees the model): as many rows
// as the part carries, in the sheet's upper right corner inside the frame (width x height of the paper).
// Nothing when the part is not a gear.
std::optional<DrawingTable> tableOf(const std::map<std::string, std::string>& properties, double sheetWidth,
                                    double sheetHeight);
// A Spec back from those properties (a part made earlier); nothing when they are not a gear's.
std::optional<Spec> fromProperties(const std::map<std::string, std::string>& properties);

// A Gear feature's numeric parameters and back (keys "kind" 0 external, 1 internal, 2 rack,
// "module", "teeth", "pressureAngle", "helixAngle", "shift", "width", "addendum", "dedendum",
// "rootRadius", "thinning", "bore", "rim"); missing keys keep the defaults.
std::map<std::string, double> paramsOf(const Spec& gear);
Spec specOf(const std::map<std::string, double>& params);

// What a gear is called: "Gear m2 z20", "Helical gear m2 z23 β20° R", "Internal gear m1.5 z48",
// "Rack m2 x10".
std::string designation(const Spec& gear);
// A part that is the gear: one Gear feature, steel (bronze for a wheel cut from it), the gear's
// properties for a drawing's table, named by its designation.
Document part(const Spec& gear, const Spec* mate = nullptr, double centreDistance = 0.0, int quality = 7,
              const std::string& material = "steel");

// Gears placed in mesh: each with where it lies (its axis along Z) and its name.
struct Placed {
    Spec gear;
    Transform placement;
    std::string name;
};
// A pair: the pinion on the origin turned so a tooth space faces +X, the wheel beside it on +X
// (an internal wheel round the origin with the pinion inside it on +X, a rack under the pinion),
// teeth in each other's spaces.
std::vector<Placed> layout(const Pair& pair);
// A planetary set: sun and ring on the origin, the planets round them at their angles, each turned
// to mesh with both.
std::vector<Placed> layout(const Planetary& set);

// Gears in mesh that turn: an assembly with a frame, a joint for each gear about its own axis
// (a rack's slide along X), a planetary set's planets on a carrier. The input joint is free; every
// other follows it by its ratio, so the teeth stay in each other's spaces at every turn.
enum class Held { Ring, Carrier, Sun };  // the member of a planetary set that stands still
const char* heldName(Held held);         // "ring", "carrier", "sun"
std::optional<Held> heldFrom(const std::string& name);
inline constexpr int kFrame = -1, kCarrier = -2;
struct TrainJoint {
    std::string name;
    int moving = 0;                         // a gear (its index in Train::gears) or kCarrier
    int base = kFrame;                      // kFrame or kCarrier
    bool slides = false;                    // a rack: along 'direction'
    std::array<double, 3> point{0, 0, 0};   // the axis in the assembly's coordinates
    std::array<double, 3> direction{0, 0, 1};
    int driver = -1;                        // the joint it follows (index in Train::joints); -1: the input
    double ratio = 1.0;                     // degrees (a rack: mm) per degree of the input
    double low = -36000.0, high = 36000.0;  // a hundred turns each way
};
struct Train {
    std::vector<Placed> gears;              // as in mesh at value 0 (a planetary set's planets with a bore for their pins)
    std::vector<TrainJoint> joints;         // the input first
    std::vector<int> held;                  // gears that stand in the frame
    bool carrier = false, carrierHeld = false;
    double carrierOrbit = 0.0;              // the planets' centres from the axis
    double width = 0.0;                     // the teeth from z = 0 up to it
    std::string input, output;
    double ratio = 0.0;                     // input turns per output turn, signed (a rack: mm per input turn)
};
Train train(const Pair& pair);
Train train(const Planetary& set, Held held = Held::Ring);
// The assembly of a train without its files: the gears' components first (ids 1, 2 ...), then the
// frame and the carrier; the joints (ids 1 ... in the train's order) coupled to the input.
struct TrainAssembly {
    std::vector<Component> components;
    std::vector<Joint> joints;
};
TrainAssembly assemble(const Train& train);
// The parts round the gears: a frame plate behind them (below z = 0) with a bore at each turning
// gear's axis, and a planetary set's carrier in front of them with a pin in each planet.
Document framePart(const Train& train);
Document carrierPart(const Train& train);

// inv α = tan α - α (radians), and its inverse.
double involute(double angle);
double inverseInvolute(double value);

}  // namespace ctrl3d::core::gear
