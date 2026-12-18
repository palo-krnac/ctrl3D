#pragma once

#include <array>
#include <functional>
#include <map>
#include <limits>
#include <optional>
#include <string>
#include <vector>

#include "ctrl3d/core/Assembly.h"
#include "ctrl3d/core/Document.h"
#include "ctrl3d/core/Sensor.h"

// Piping: pipes, fittings and flanges made to the standards, each an ordinary part built from
// sketches and features (so it can be opened and changed), chosen field by field: the standard,
// the size, the wall, the ends...
namespace ctrl3d::core::piping {

// What a piping part is.
enum class PipingKind {
    Pipe,
    Elbow,    // 15° to 180°, long or short radius, 3D, 5D (ASME B16.9, EN 10253)
    Tee,      // equal or reducing
    Reducer,  // concentric or eccentric
    Cap,      // dished end
    StubEnd,  // lap joint stub end, long (ASME B16.9) or short (MSS SP-43) pattern
    Flange,   // EN 1092-1 (types 01, 02, 05, 11, 12, 13), ASME B16.5 (WN, SO, SW, THD, LJ, BL), or any
    Gasket,   // EN 1514-1, ASME B16.21 flat; ASME B16.20 ring joint
    Studs,    // the stud bolts of a flanged joint
    Valve,    // flanged gate, globe, ball, butterfly (wafer), check valve or Y strainer (EN 558, ASME B16.10)
    Support,  // a pipe clamp on a hanger rod, a welded pipe shoe or a U-bolt (DIN 3570)
    PlasticFitting,   // PE 100 electrofusion or PVC-U solvent cement socket fittings
    ThreadedFitting,  // malleable iron threaded fittings (EN 10242): elbow, tee, socket, nipple, plug, cap, union
    PressFitting,     // copper press fittings (EN 1254-7)
    ConeFitting,      // 24° cone fittings for hydraulic tube (ISO 8434-1, DIN 2353), L or S series
    Hose,             // a hydraulic hose (EN 853 1SN / 2SN, EN 856 4SP / 4SH) with its crimped ends
    BentPipe,         // a pipe bent along a path of corners (a route's run bent instead of welded elbows)
    Olet,             // a branch outlet welded on a run pipe (MSS SP-97): weldolet, sockolet, thredolet
    Insulation,       // the insulation round a pipe along a path (with its cladding)
    ExpansionJoint,   // an axial bellows expansion joint with weld ends
    Instrument,       // a dial thermometer in its thermowell or a pressure gauge with its valve, G 1/2
    RackMember,       // a pipe rack's member: an HEA, HEB, IPE or angle cut to length, or a base plate
    Equipment,        // a pump (EN 733), vessel, tank, heat exchanger or compressor with flanged nozzles
    Spring,           // a variable spring hanger or support, or a constant hanger, with its clamp and rod
    Tray,             // a cable tray's straight (EN 61537): perforated, solid, ladder or wire mesh
    TrayFitting,      // a cable tray's bend (flat, up, down), tee or connector
    TraySupport,      // a cable tray's ceiling trapeze, wall bracket, floor stand or riser fixing
    AccessPlatform,   // a steel platform: channel frame, grating or chequer plate, legs, guard rails (EN ISO 14122-2/3)
    AccessStair,      // a steel stair: stringers, grating treads, handrails (EN ISO 14122-3)
    AccessLadder,     // a fixed ladder with its safety cage (EN ISO 14122-4)
    AccessRail,       // a guard rail: posts, handrail, knee rail, toe board (EN ISO 14122-3)
    Duct,             // an HVAC duct: spiral round (EN 1506) or rectangular (EN 1505)
    DuctFitting,      // a duct's bend, tee (round branch), reducer or end cap
    DuctDamper,       // a volume damper (by hand or motor) or a fire damper (EN 15650)
    DuctTerminal,     // an air outlet: grille, square ceiling diffuser, disc valve
    DuctHanger,       // a duct's band or trapeze hanger
    PanelEnclosure,   // an electrical enclosure (wall or floor, EN 62208) with its mounting plate
    DinRail,          // a DIN rail TS 35 (EN 60715)
    WireDuct,         // a slotted wiring duct with its cover
    PanelDevice,      // a modular device on a DIN rail (DIN 43880): breakers, RCDs, contactors, terminals, PLCs
    PowerUnit,        // a hydraulic power unit: tank, motor and pump, valve block with its directional valves
    LinearRail,       // a profile rail of a linear guide, cut to length, its holes at their pitch
    LinearCarriage,   // a ball carriage (block) on a profile rail: narrow or flanged, standard or long
    BallScrew,        // a ball screw (ISO 3408) with its ends machined for its supports
    BallNut,          // a flanged ball nut (DIN 69051)
    ScrewSupport,     // a ball screw's support unit: fixed (BK, angular contact pair) or floating (BF)
    LinearPlate,      // a plate or block: a table, a spacer, a nut bracket (with a bore for the screw)
    DriveMotor,       // a three-phase IEC motor (IEC 60072), foot or flange mounted
    ServoMotor,       // a servo motor with a square flange
    JawCoupling,      // an elastic jaw coupling: two hubs and a spider
    PlanetaryGearbox, // a planetary gearbox, one or two stages, square flanges
    InductiveSensor,  // a cylindrical inductive proximity sensor M8 to M30 (EN 60947-5-2) with its nuts
    CapacitiveSensor, // a cylindrical capacitive proximity sensor
    PositionSwitch,   // a position (limit) switch EN 50041: plunger, roller plunger, roller lever
    PhotoSensor,      // a photoelectric sensor: diffuse, background suppression, retro-reflective, through-beam
    CylinderSensor,   // a magnetic sensor for a cylinder's T or C slot
    RotaryEncoder,    // a rotary encoder D 58: incremental or absolute, clamping or synchro flange
};

struct PipingKindEntry {
    PipingKind kind;
    const char* id;    // stable name, for files and tools: "pipe"
    const char* name;  // English display name
};
const std::vector<PipingKindEntry>& pipingKinds();
const PipingKindEntry* findPipingKind(const std::string& id);

// One choice of a part, in the order the dialog asks them; a later field's options follow from
// the earlier ones. A field with no options is a number typed in (a length, an angle).
struct PipingField {
    std::string id;     // "standard", "size", "wall", "end1"...
    std::string label;  // English: "Standard"
    std::vector<std::string> options;  // the values it can take, as written in the part's name
    std::string value;  // the one chosen (the first option, or the default, when none was)
    bool number = false;
    double low = 0.0, high = 0.0;  // a number's range
    std::string unit;              // "mm", "°"
};
using PipingChoice = std::map<std::string, std::string>;

// What an option of a field reads as (English): a standard or an end by its name ("bevel-asme" is
// "Bevel 37.5° (ASME B16.25)"); other values as they are.
std::string pipingOptionName(const std::string& field, const std::string& value);

// The fields of a kind with what 'chosen' sets in them (a value an earlier field rules out falls
// back to that field's default).
std::vector<PipingField> pipingFields(PipingKind kind, const PipingChoice& chosen = {});
// The choice with every field filled in.
PipingChoice completeChoice(PipingKind kind, const PipingChoice& chosen);

// What the part is called on a drawing and in a parts list: "Pipe EN 10220 - 60.3 x 2.9 - 1000".
std::string pipingDesignation(PipingKind kind, const PipingChoice& chosen);

// The part itself. A pipe or a fitting runs along the model's Y axis from y = 0 (a flange's
// face lies at y = 0, its bore along +Y). Nothing, with 'error' set, for a choice that makes no
// part.
std::optional<Document> pipingPart(PipingKind kind, const PipingChoice& chosen, std::string* error = nullptr);

// Where a piping part joins the next one: the centre of its end, the direction out of the part,
// and the pipe it takes (outside diameter, wall, the size's name).
struct PipingPort {
    std::array<double, 3> point{};
    std::array<double, 3> direction{0, -1, 0};
    double outside = 0.0, wall = 0.0;
    std::string size;
    double socket = 0.0;  // how deep the pipe goes in past the point (a socket fitting's mouth); 0 butt-welded
    std::string name;     // an equipment's nozzle: "N1 suction"
};
std::vector<PipingPort> pipingPorts(PipingKind kind, const PipingChoice& chosen);

// --- Valves (EN 558, ASME B16.10) --------------------------------------------------------------

// The kinds of valve: "gate", "globe", "ball", "butterfly", "check", "strainer".
const std::vector<std::string>& valveTypes();
// A valve type's name ("Gate valve"), as the parts list writes it.
const char* valveTypeName(const std::string& type);
// The face-to-face length of a valve: EN 558 basic series (14, 15 gate; 1 globe, check, strainer;
// 27 ball; 20 wafer butterfly) by DN, or ASME B16.10 by NPS and Class (150, 300); nothing for
// one not made. 'pattern' picks between a short and a long one where there are both ("short",
// "long").
std::optional<double> valveLength(const std::string& standard, const std::string& type, const std::string& rating,
                                  const std::string& size, const std::string& pattern = {});
// The EN 558 basic series a valve is made in.
int valveSeries(const std::string& type, const std::string& pattern);

// --- Pipe supports ----------------------------------------------------------------------------

// The kinds of support: "clamp" (a two-bolt clamp on a hanger rod), "shoe" (a welded T shoe a
// line slides on), "ubolt" (a U-bolt, DIN 3570, on a plate).
const std::vector<std::string>& supportTypes();
const char* supportTypeName(const std::string& type);
// The longest span between the supports of a steel pipe of 'outside' mm full of water (ASME
// B31.1 table 121.5, between its sizes in proportion), mm.
double supportSpan(double outside);

// --- Bent pipes ----------------------------------------------------------------------------------

// A bent pipe's path: its corners in the part's own coordinates, the first at the origin and the
// first leg along +Y, as "x y z;x y z;...". Its bends have the radius 'radius' (mm, at the centre
// line). The bender's table (YBC): before each bend the straight fed (Y), the turn of the pipe
// about its axis from the last bend's plane (B, degrees) and the bend (C, degrees); the last row
// the straight after the last bend; and the developed length the pipe is cut to.
struct BendStep {
    double feed = 0.0, rotation = 0.0, angle = 0.0;  // the last step: angle 0
};
struct BendTable {
    std::vector<BendStep> steps;
    double developed = 0.0;
    std::vector<std::string> problems;  // legs too short for their bends
};
BendTable bendTable(const std::vector<std::array<double, 3>>& corners, double radius);
std::string bendPathText(const std::vector<std::array<double, 3>>& corners);
std::vector<std::array<double, 3>> bendPathFrom(const std::string& text);

// --- Insulation -----------------------------------------------------------------------------------

// The thickness (mm) of pipe insulation for a pipe of 'outside' and 'wall' in a service:
// "heating" (to 90 °C, the GEG rule: 20 mm to a bore of 22, 30 to 35, the bore to 100, then 100),
// "hot" (to 180 °C: one and a half times that), "steam" (twice, at most 200) or "cold" (chilled
// water, closed-cell elastomer against condensation: 13 to 32 mm); rounded up to a made one.
double insulationThickness(const std::string& service, double outside, double wall);

// --- Pipe routes ------------------------------------------------------------------------------

// A run of a route: a polyline through its points (mm, in the assembly). A run that starts on a
// straight of an earlier run branches off it with a tee (square to it); its own size, when it has
// one, makes that a reducing tee. Its ends are left open, get a flange or a cap.
struct PipeRun {
    std::vector<std::array<double, 3>> points;
    std::string size;               // empty: the route's
    std::string start = "open";     // "open", "flange", "cap"
    std::string finish = "open";
    // A flanged joint at a point (true at its index): two flanges face to face with a gasket and
    // the stud bolts, on a straight (the point is no bend).
    std::vector<bool> flanges;
    bool flangedAt(std::size_t i) const { return i < flanges.size() && flanges[i]; }
    // A valve at a point (its type at its index, empty for none), between flanges like a joint.
    std::vector<std::string> valves;
    std::string valveAt(std::size_t i) const { return i < valves.size() ? valves[i] : std::string(); }
    // A field weld at a point of a straight: the pipe is cut there and welded on site, so the
    // spools part there.
    std::vector<bool> fieldWelds;
    bool fieldWeldAt(std::size_t i) const { return i < fieldWelds.size() && fieldWelds[i]; }
    // What holds the pipe at a point: "anchor" (a fixed point), "guide", "compensator" (an axial
    // expansion joint in the straight); empty for nothing.
    std::vector<std::string> fixings;
    std::string fixingAt(std::size_t i) const { return i < fixings.size() ? fixings[i] : std::string(); }
    // An instrument on the pipe at a point: "thermometer" or "gauge" (on a thredolet).
    std::vector<std::string> instruments;
    std::string instrumentAt(std::size_t i) const { return i < instruments.size() ? instruments[i] : std::string(); }
};
// A route: its runs and the pipe class they are made in (the fields of routeFields: fitting
// standard, size, wall, elbow radius, welding ends; the flange's type, pressure and facing).
// A level beam's top a route's pipes can rest on (a pipe rack's cross beam), from end to end.
struct RouteBearer {
    std::array<double, 3> a{}, b{};
};
struct PipeRoute {
    std::string name = "Route1";
    PipingChoice spec;
    std::vector<PipeRun> runs;
    // Not kept with it: the beams under it, filled in when it is laid. Its level straights' supports
    // go where they cross one (shoes as high as the gap), the rest by the span as before.
    std::vector<RouteBearer> bearers;
};
std::vector<PipingField> routeFields(const PipingChoice& chosen = {});

// What a route is made of: each piece with its part's choice and where it lies, every weld, and
// what could not be made.
struct RoutePiece {
    PipingKind kind = PipingKind::Pipe;
    PipingChoice choice;
    std::string name;     // the part's designation
    Transform placement;  // from the part's own coordinates into the assembly
    double length = 0.0;  // a pipe's cut length
    int run = 0;
    int quantity = 1;     // a joint's stud bolts are one piece: how many studs it holds
};
struct RouteWeld {
    std::array<double, 3> point{};
    std::array<double, 3> direction{0, 1, 0};  // along the pipe
    double outside = 0.0;
    int run = 0;
    bool field = false;  // welded on site (a field weld), not in the shop
    // How it is joined: "BW" butt weld, "EF" electrofusion, "SC" solvent cement, "TH" thread, "PR" press.
    std::string joint = "BW";
};
struct RoutePlan {
    std::vector<RoutePiece> pieces;
    std::vector<RouteWeld> welds;
    std::vector<std::string> problems;
    double pipeLength = 0.0;
};
RoutePlan planRoute(const PipeRoute& route);

// An electrical panel laid out: its enclosure, DIN rails across its mounting plate with wiring ducts
// above and below each and up its sides, its devices along the rails in their order (terminals from
// the bottom rail up), part of each rail kept free ('reserve') for later.
struct PanelDeviceEntry {
    std::string tag;      // "-Q1"; with a count, the next ones numbered on: -Q1, -Q2...
    PipingChoice device;  // the panel device's fields: "device", "modules", "product"
    int count = 1;
};
// A wire between two devices' terminals: "<tag>:<terminal>" ("-Q1:2", "-K1:A1", "-X1:3"; a terminal
// block's tag alone, or its terminal 1, its upper clamp, 2 its lower), its cross-section (mm²) and
// colour (IEC 60757: BK, BU, RD, GNYE...).
struct PanelWire {
    std::string from, to;
    std::string section = "1.5";
    std::string color = "BK";
};
struct PanelSpec {
    std::string name;
    PipingChoice enclosure;  // the enclosure's fields: "mounting", "width", "height", "depth", "door"
    std::vector<PanelDeviceEntry> devices;
    std::vector<PanelWire> wires;
    double reserve = 0.2;
    std::array<double, 3> at{};  // where its back's lower left corner stands in the assembly
};
struct PanelPlace {
    std::string tag, name, device;
    int rail = 0;          // from the top, 1 on
    double x = 0.0;        // from the rail's left end, mm
    double width = 0.0;
    double left = 0.0, middle = 0.0, height = 0.0;  // on the enclosure's back: its left side, its rail's middle (from the bottom), its height
};
// A wiring duct on the plate (enclosure coordinates: x from its left side, y up from its bottom).
struct PanelDuct {
    std::string name;  // "D1" the top one down, "DL" / "DR" up the sides
    double x0 = 0.0, y0 = 0.0, x1 = 0.0, y1 = 0.0;
    double width = 0.0, depth = 0.0;
    double fill = 0.0;  // its wires' cross-section over its own
    int wires = 0;
};
// A wire laid: numbered, its way through the ducts (the points on the plate) and its length cut
// (the way and 100 mm at each end to strip and dress).
struct PanelWireRun {
    int number = 0;
    PanelWire wire;
    std::vector<std::array<double, 2>> path;
    std::vector<std::string> ducts;
    double length = 0.0;
};
struct PanelPlan {
    RoutePlan plan;  // its pieces placed in the assembly, its problems
    std::vector<PanelPlace> places;
    int rails = 0;
    double railLength = 0.0;
    std::vector<double> railUsed;  // mm of each rail taken
    std::vector<double> railY;     // each rail's middle, from the enclosure's bottom
    std::vector<PanelDuct> ducts;
    std::vector<PanelWireRun> wires;
    std::vector<std::string> warnings;  // ducts filled past 70 %
};
PanelPlan planPanel(const PanelSpec& panel);
std::string panelText(const PanelSpec& panel);
std::optional<PanelSpec> panelFromText(const std::string& text);
constexpr const char* kPanelProperty = "Panel ";
// The devices and parts of a panel for plan32 (its ECAD): JSON.
std::string panelPlan32(const PanelSpec& panel, const PanelPlan& plan);
// The outside diameter of a single-core wire (H07V-K, H05V-K below 1 mm²) of a cross-section.
double wireOutside(const std::string& section);
// The panel devices offered ("mcb_1p"...), a device's width on its rail and height on the plate.
std::vector<std::string> panelDeviceIds();
double panelDeviceWidth(const PipingChoice& device);
double panelDeviceHeight(const std::string& device);

// --- Linear motion ----------------------------------------------------------------------------
// Profile rail guides in the usual sizes (15 to 45) and ball screws (12 to 40), with the load
// ratings of their size class (typical catalogue values: enter the maker's own where they differ).
struct LinearGuideSize {
    int size = 0;
    double railWidth = 0, railHeight = 0, pitch = 0, hole = 0, counterbore = 0, counterboreDepth = 0;
    const char* bolt = "";
    double heightNarrow = 0, heightFlange = 0, clearance = 0;  // rail bottom to carriage top; carriage bottom
    double widthNarrow = 0, widthFlange = 0, length = 0;       // the standard carriage's length
    double bNarrow = 0, cNarrow = 0, bFlange = 0, cFlange = 0; // its mounting holes across (B) and along (C)
    const char* threadNarrow = "";
    const char* threadFlange = "";
    double dynamic = 0, staticLoad = 0;  // C, C0 (kN) of the standard carriage
    double rollMoment = 0, pitchMoment = 0;  // static MR, MP = MY (kNm)
    double carriageMass = 0, railMass = 0;   // kg; kg/m
};
const std::vector<LinearGuideSize>& linearGuideSizes();
const LinearGuideSize* linearGuideSize(int size);
struct BallScrewSize {
    double diameter = 0;
    std::vector<double> leads;
    double nutDiameter = 0, flangeDiameter = 0, flangeThickness = 0, boltCircle = 0, nutLength = 0, boltHole = 0;
    double dynamic = 0, staticLoad = 0;  // Ca, C0a (kN) at a 5 mm lead
    int support = 0;                     // its support units' size (journal diameter): BK12 / BF12
};
const std::vector<BallScrewSize>& ballScrewSizes();
const BallScrewSize* ballScrewSize(double diameter);
// The load ratings of a nut of this lead (longer leads, fewer balls).
std::pair<double, double> ballScrewRatings(const BallScrewSize& size, double lead);
struct ScrewSupportSize {
    int size = 0;  // the journal's diameter
    double fixedLength = 0, floatingLength = 0, width = 0, height = 0, centre = 0, boltSpacing = 0, boltHole = 0, drive = 0;
};
const std::vector<ScrewSupportSize>& screwSupportSizes();
const ScrewSupportSize* screwSupportSize(int size);

// A guide's carriages under a load: each carriage's share (N), the life (km, ISO 14728-1:
// L = (C / (fw P))^3 x 50 km), in hours at its stroke and cycles, the static safety C0 / P.
struct LinearGuideInput {
    int size = 20;
    bool longCarriage = false;
    int rails = 2, carriages = 2;                       // carriages on each rail
    double railSpacing = 200.0, carriageSpacing = 150.0;
    double load = 1000.0;          // N, down
    double atAlong = 0.0, atAcross = 0.0;  // where it acts from the carriages' middle, mm
    double stroke = 500.0, cyclesPerMinute = 6.0;  // a cycle: there and back
    double loadFactor = 1.2;       // fw: 1.0-1.2 smooth, 1.2-1.5 normal, 1.5-3 shocks
};
struct LinearGuideResult {
    std::vector<double> loads;  // each carriage, rail by rail
    double maxLoad = 0.0, life = 0.0, hours = 0.0, staticSafety = 0.0;
    double rollMoment = 0.0;  // on a single rail: the moment about it, Nm
    std::vector<std::string> warnings;
};
LinearGuideResult linearGuideCheck(const LinearGuideInput& in);
// A ball screw driving an axis: its speed and drive torque, its life (ISO 3408-5:
// L = (Ca / (fw Fa))^3 x 10^6 turns), the critical speed and buckling load of its span.
struct BallScrewInput {
    double diameter = 16.0, lead = 5.0;
    double span = 600.0;                   // between its supports, mm
    std::string mounting = "fixed-supported";  // fixed-fixed, fixed-supported, supported-supported, fixed-free
    double axialLoad = 500.0;              // N
    double speed = 0.25;                   // m/s of the nut
    double stroke = 500.0, cyclesPerMinute = 6.0;
    double loadFactor = 1.2, efficiency = 0.9;
};
struct BallScrewResult {
    double rpm = 0.0, torque = 0.0, power = 0.0;  // min^-1, Nm, W
    double life = 0.0, hours = 0.0;               // turns, h
    double rootDiameter = 0.0, criticalSpeed = 0.0, allowedSpeed = 0.0, bucklingLoad = 0.0, allowedLoad = 0.0;
    std::vector<std::string> warnings;
};
BallScrewResult ballScrewCheck(const BallScrewInput& in);

// A linear axis laid out at once: two rails (or one) with their carriages, a table on them, a ball
// screw between the rails in its fixed and floating supports, its nut under the table on a bracket;
// spacers under the rails where the nut needs the room. From 'at' along its direction (+X: its base
// on Y = at[1]; +Y: standing up, its base facing -X; +Z: its base on Y = at[1]).
struct LinearAxisSpec {
    std::string name;
    int size = 20;
    std::string carriage = "flange";  // narrow, flange
    bool longCarriage = false;
    int rails = 2, carriages = 2;
    double railSpacing = 0.0, carriageSpacing = 0.0;  // 0: the usual for the size
    double stroke = 500.0;
    double screw = 0.0, lead = 5.0;                  // 0: the screw that goes with the size
    double load = 0.0, atAlong = 0.0, atAcross = 0.0, speed = 0.25, cyclesPerMinute = 6.0;
    std::array<double, 3> at{};
    std::string direction = "x";  // its travel along X, Y or Z (laid along X and turned)
    // Its limit switches and home sensor: inductive M12 sensors on brackets beside the table, a steel
    // flag under its edge; 'decel' (m/s2) the stop at a limit switch.
    bool sensors = false;
    double decel = 5.0;
};
struct LinearAxisPlan {
    RoutePlan plan;
    double railLength = 0.0, screwLength = 0.0, span = 0.0, tableLength = 0.0, tableWidth = 0.0, height = 0.0, raise = 0.0;
    std::vector<std::size_t> moving;  // the pieces that move with the table (carriages, table, nut, bracket)
    LinearGuideResult guide;
    BallScrewResult screw;
    sensor::AxisSetup sensorSetup;  // its sensors (none unless asked for), their tags -B1...
    sensor::AxisCheck sensorCheck;
};
LinearAxisPlan planLinearAxis(const LinearAxisSpec& spec);
std::string linearAxisText(const LinearAxisSpec& spec);
std::optional<LinearAxisSpec> linearAxisFromText(const std::string& text);
constexpr const char* kAxisProperty = "Axis ";

// The parts list of a plan (each part and how many; pipes by their size and wall with the whole
// length) and its cut list (each length of pipe and how many, longest first).
struct RouteBillLine {
    std::string name;
    int count = 0;
    double length = 0.0;  // pipes: the whole length
    double area = 0.0;    // cladding: m²
};
std::vector<RouteBillLine> routeBill(const RoutePlan& plan);
struct RouteCut {
    std::string pipe;  // "Pipe EN 10220 - 114.3 x 3.6"
    double length = 0.0;
    int count = 0;
};
std::vector<RouteCut> routeCuts(const RoutePlan& plan);

// A route as text, kept in its assembly's properties ("Pipe route <name>"), and back.
std::string routeText(const PipeRoute& route);
std::optional<PipeRoute> routeFromText(const std::string& text);
constexpr const char* kRouteProperty = "Pipe route ";

// The spools: the pieces welded together in the shop, parted at bolted joints (flanges, valves)
// and field welds. Each holds the indices of its pieces and welds in the plan; supports, gaskets,
// studs and valves are in none. The weld list: every weld numbered as the isometric numbers
// them (W1, W2...), its spool, shop or field, butt (BW) or fillet (FW, a slip-on flange), the
// pipe and the two pieces it joins.
struct RouteSpool {
    std::string name;  // "<route>-S1"
    std::vector<std::size_t> pieces, welds;
};
// The bent pipes of a plan with their benders' tables.
struct RouteBend {
    std::string name;
    double radius = 0.0;
    BendTable table;
};
std::vector<RouteBend> routeBends(const RoutePlan& plan);
std::vector<RouteSpool> routeSpools(const PipeRoute& route, const RoutePlan& plan);
struct RouteWeldLine {
    std::string number, spool, joins;
    bool field = false;
    std::string type;  // "BW", "FW"
    double outside = 0.0;
};
std::vector<RouteWeldLine> routeWeldList(const PipeRoute& route, const RoutePlan& plan);
// The weld log: each weld of the list with what the welder and the inspector need - the thickness,
// the material and its ISO/TR 15608 group, the process (ISO 4063: 141 TIG, 111 MMA), a WPS
// number, its inch-dia, the testing (VT 100 %, and RT/UT on the share the class's "ndt" or the
// code asks: EN 13480-5 by the PED category of the line, ASME B31.3 5 % random for normal fluid,
// spread along the line), whether it needs post-weld heat treatment (EN 13480-4: group 1 over
// 35 mm; ASME B31.3: P-No. 1 over 19 mm); welder, date and result left to fill in.
struct WeldRecord {
    std::string number, spool, joins, type;  // "BW", "FW"
    bool field = false;
    double outside = 0.0, thickness = 0.0, inchDia = 0.0;  // mm, mm, in
    std::string material, group, process, wps, testing;
    bool volumetric = false;  // picked for RT / UT
    bool pwht = false;
};
struct WeldLog {
    std::vector<WeldRecord> welds;
    std::string category;  // the line's PED category ("SEP", "I"...) or the B31.3 fluid service
    double share = 0.0;    // % of the butt welds tested volumetrically
    double inchDia = 0.0;  // the whole
};
WeldLog routeWeldLog(const PipeRoute& route, const RoutePlan& plan);
// A line of a material take-off (geom::materialTakeOff fills the masses from the parts).
struct MtoLine {
    std::string route, item;
    int count = 0;
    double length = 0.0;  // mm, pipes
    double area = 0.0;    // m², cladding
    double mass = 0.0;    // kg, all of them
};
// The spool drawings: the whole route's isometric, the weld list, then a sheet for each spool
// (the route drawn thin, the spool thick, its own parts list, cut list and welds).
Document routeSpoolDrawing(const PipeRoute& route, const std::string& title);

// The isometric drawing of a route (ISO 6412-2 single lines, not to scale): one A3 sheet with the
// pipes, flanges and caps, the welds numbered, every straight dimensioned, each piece's item
// number, the ends' coordinates, and the parts list and cut list.
// --- Checking a route ---------------------------------------------------------------------------

// A run's high and low points (by Y, up): a vertex or a level stretch with lower pipe on both
// sides (higher, for a low point). Not at the run's ends.
struct RouteHighLow {
    int run = 0;
    bool high = true;
    int from = 0, to = 0;  // the points (0-based) of the stretch, the same for a single vertex
};
std::vector<RouteHighLow> routeHighLows(const PipeRoute& route);
// What is wrong with a route besides what cannot be made: straights not falling by the class's
// 'slope' (vertical ones aside), high points without a vent and low points without a drain (the
// class's "ventsDrains" is "none"). One line each.
std::vector<std::string> routeWarnings(const PipeRoute& route);
// The run given a fall: each level straight (flatter than 45°) drops by 'slope' (0.005 for
// 0.5 %) of its length the way the run goes, the points after it with it; steeper ones as they are.
PipeRun slopedRun(const PipeRun& run, double slope);

// --- Thermal expansion -------------------------------------------------------------------------------

// A route warmed from 10 °C to its operating temperature (the class's "temperature"): between its
// fixed points (anchors, and flanged ends taken as fixed to their equipment) each straight grows
// by alpha dT L. Its side legs take that up if they are as long as a guided cantilever needs,
// L = sqrt(3 E D dL / S); else it needs a U-loop (legs of half that) or an expansion joint, whose
// travel must cover it. Free ends just move.
struct ExpansionCheck {
    int run = 0;
    std::string what;     // "free", "leg", "straight", "compensator"
    int from = 0, to = 0; // the points (1-based) the leg or section runs between
    double length = 0.0, growth = 0.0, needed = 0.0;  // mm
    double side = 0.0;    // a leg's: the longer leg beside it, that bends taking up its growth
    bool ok = true;
    std::string text;     // one line saying it
};
struct RouteExpansion {
    double temperature = 0.0, alpha = 0.0;  // °C, 1/K
    std::vector<ExpansionCheck> checks;
};
RouteExpansion routeExpansion(const PipeRoute& route);

// The wall a route's pipes need for the class's "designPressure" (bar) at its "temperature", by
// its "designCode": EN 13480-3 e = p Do / (2 f z + p) or ASME B31.3 t = P D / (2 (S E W + P Y)),
// seamless (z = E = 1), plus the "corrosion" allowance (and a thread's depth), over the mill's
// 12.5 % under-tolerance; steel P235GH / A106 B, stainless 1.4301 / TP304. A plastic pipe by its
// SDR's pressure lowered with temperature. One line per pipe size and wall, and one for the
// flanges' rating (PN, or Class of B16.5 group 1.1 at 38 °C).
struct WallCheck {
    std::string size, wallName, basis, suggested;
    double outside = 0.0, wall = 0.0;
    double stress = 0.0;        // allowable, MPa
    double pressureWall = 0.0;  // for the pressure alone, mm
    double required = 0.0;      // the nominal wall it needs, mm
    double allowed = 0.0;       // a plastic pipe's or flange's pressure, bar
    double suggestedWall = 0.0;
    bool ok = true;
    std::string text;
};
std::vector<WallCheck> routeWallChecks(const PipeRoute& route, const RoutePlan& plan);
double pipeAllowableStress(const std::string& material, const std::string& code, double temperature);  // "steel", "stainless", "threaded"
const char* wallMaterialName(const std::string& material, const std::string& code);
double requiredWall(const std::string& code, double pressure, double outside, double stress);  // bar, mm, MPa
double flangeRatingPressure(const std::string& rating);

// A route as a Piping Component File (PCF) for Isogen, other isometric tools and benders: each
// piece with its end points (east = X, north = -Z, up = Y; bores in mm), centre and branch
// points, bends with angle and radius, SKEYs.
std::string routePcf(const PipeRoute& route);
// The line list of an assembly's routes: each line (route) with its sizes, class, medium,
// pressure, temperature, insulation, pipe length and welds.
struct LineListRow {
    std::string line, sizes, pipeClass, medium, pressure, temperature, insulation;
    double pipeLength = 0.0;
    int welds = 0, problems = 0;
};
std::vector<LineListRow> lineList(const std::vector<PipeRoute>& routes);

// --- Pipe racks -----------------------------------------------------------------------------------

// A pipe rack: portal frames along the level line from 'start' to 'end' (their feet, on the
// ground), as many bays as the most a bay may be ("bay") asks, each frame two columns "width"
// apart and "height" high with one to three "levels" of cross beams ("levelSpacing" apart, the
// highest's top at the height); longitudinal beams between the frames ("top", "all" levels or
// "none"), X bracing of L 60 x 6 in the end bays, base plates under the columns. HEA, HEB or IPE.
struct PipeRack {
    std::string name = "Rack1";
    PipingChoice spec;
    std::array<double, 3> start{0, 0, 0}, end{6000, 0, 0};
};
std::vector<PipingField> rackFields(const PipingChoice& chosen = {});
std::vector<PipingField> rackMemberFields(const PipingChoice& chosen);
std::string rackMemberName(const PipingChoice& chosen);
std::optional<Document> makeRackMember(const PipingChoice& chosen, std::string* error);
// Its members as pieces (kind RackMember), as a route's plan holds them.
RoutePlan planRack(const PipeRack& rack);
// The tops of its cross beams, for the routes over it to rest on.
std::vector<RouteBearer> rackBearers(const PipeRack& rack);
std::string rackText(const PipeRack& rack);
std::optional<PipeRack> rackFromText(const std::string& text);
constexpr const char* kRackProperty = "Pipe rack ";
// The rack that carries routes: along the way most of their level straights run (X or Z), 500 mm
// past their ends, as wide as they lie with room for the columns, its top a shoe ("shoe" in
// 'spec', 100 mm) under the lowest pipe, its feet at 'ground'. Nothing, with 'why', when the
// routes have no level straights or lie less than a metre over the ground.
std::optional<PipeRack> rackUnder(const std::vector<PipeRoute>& routes, const PipingChoice& spec, double ground, std::string* why = nullptr);

// --- The pressure test (EN 13480-5 9.3.2, ASME B31.3 345.4.2) ------------------------------------

// A route's hydrostatic test: its test pressure (EN: max(1.25 PS f20 / ft, 1.43 PS); ASME: 1.5 P
// ST / S, at most 6.5 P), the water it takes and what that weighs, the vents and drains it has, the
// ends to blind off, and the supports and springs the water's weight comes on (springs locked).
struct PressureTest {
    double design = 0.0, test = 0.0;  // bar
    std::string basis;                // how the test pressure was found
    double volume = 0.0, water = 0.0; // l, kg
    int vents = 0, drains = 0;
    std::vector<std::string> lines;   // what to do, one each
};
PressureTest routePressureTest(const PipeRoute& route, const RoutePlan& plan);

// --- Cable tray routes ------------------------------------------------------------------------------

// A route whose class's "system" is "tray": a cable tray along its points (the line its cables lie
// on, the tray's bottom), straights in 3 m lengths with connectors, flat and riser bends at its
// corners, tees where a run branches off, and supports at the class's spacing (ceiling trapezes,
// wall brackets, floor stands; wall fixings up a riser). Its class's "cables" ("10x14.5, 4x22":
// how many of what outside diameter) fill it: their area against the tray's (the class's limit),
// their weight and the tray's per metre and per support.
bool isTrayRoute(const PipeRoute& route);

// HVAC duct routes (system "duct"): round or rectangular ducts, bends, tees, reducers where a run
// goes on smaller, dampers on the branches, outlets on the ends, hangers. The air: each outlet's
// share of the airflow by its duct's area, each run's velocity and friction (Darcy with Swamee-Jain,
// galvanized sheet), the fittings' losses, the pressure drop to the farthest outlet.
bool isDuctRoute(const PipeRoute& route);
struct DuctRunAir {
    int run = 0;
    std::string size;
    double flow = 0.0, velocity = 0.0, friction = 0.0;  // m³/h, m/s, Pa/m
    bool ok = true;
};
struct DuctCheck {
    double airflow = 0.0, pressure = 0.0;  // m³/h, Pa to the farthest outlet
    int index = -1;                        // that outlet's run
    std::vector<DuctRunAir> runs;
    std::vector<std::string> lines;
    bool ok = true;
};
DuctCheck routeDuctCheck(const PipeRoute& route);

// What EN ISO 14122 asks of a platform, stair, fixed ladder or guard rail as chosen: its figures
// and anything outside the standard.
std::vector<std::string> accessChecks(PipingKind kind, const PipingChoice& chosen);
// A platform's way up (its "access" a stair or a ladder): that part's kind and choice, and where it
// stands in the platform's own coordinates - a stair climbing to the opening in its rail, a ladder
// before it, both down to the floor its legs stand on. None for other parts, or a platform without.
struct AccessCompanion {
    PipingKind kind = PipingKind::AccessStair;
    PipingChoice choice;
    Transform placement;
};
std::optional<AccessCompanion> accessCompanion(PipingKind kind, const PipingChoice& chosen);
struct TrayCheck {
    double area = 0.0, cables = 0.0, fill = 0.0, limit = 0.0;  // mm², mm², %, %
    double trayMass = 0.0, cableMass = 0.0;                    // kg/m
    double spacing = 0.0, perSupport = 0.0;                    // mm, N
    int count = 0;                                             // cables
    std::vector<std::string> lines;                            // what it says
    bool ok = true;
};
TrayCheck routeTrayCheck(const PipeRoute& route);

// --- A basic stress check (EN 13480-3 section 12.3, ASME B31.3 302.3.5, by the class's "designCode") --

// Sustained: the longitudinal stress from pressure and weight, p do / (4 en) + 0.75 i M / Z, at
// most the hot allowable f_h (ASME: P D / (4 t) + i M / Z <= S_h); the weight's moment on each span
// between the supports as on a continuous beam (w L² / 10 inside, / 8 at an end, a load P a b / L,
// an overhang w a² / 2 + P a), i of an elbow on the span (0.9 / h^2/3, h = en R / rm²). Expansion:
// each leg that takes up a straight's growth bends as a guided cantilever, i 3 E do dL / L², within
// f_a = 1.25 f_c + 0.25 f_h (plus f_h - the sustained stress); a straight held at both ends without a
// leg or joint pushes E alpha dT. Simplified: hand rules, not a stress program.
struct StressCheck {
    int run = 0;
    std::string kind;      // "sustained", "expansion"
    std::string where;     // "span H2 - H3", "leg 2 - 3"
    double stress = 0.0, allowed = 0.0;  // MPa
    double sif = 1.0;
    bool ok = true;
    std::string text;
};
std::vector<StressCheck> routeStressChecks(const PipeRoute& route, const RoutePlan& plan);

// --- Loads on the equipment's nozzles --------------------------------------------------------

// What a run's end held by equipment (a nozzle or a flanged end) carries: the weight on it (as the
// support list shares it out) and, warmed up, the thermal force and moment of its first leg bent
// as a guided cantilever by the next leg's growth (12 E I d / L³, 6 E I d / L², the growth shared
// with the leg after by stiffness) and its own growth pushed back by the next leg (12 E I d / L³);
// a straight from fixed point to fixed point pushes E A alpha dT. World axes; on the nozzle.
struct EndLoad {
    int run = 0;
    bool atStart = true;
    std::array<double, 3> point{};
    std::array<double, 3> force{};   // N
    std::array<double, 3> moment{};  // N m
    std::string size;                // the run's
};
std::vector<EndLoad> routeEndLoads(const PipeRoute& route, const RoutePlan& plan);

// --- The finite element analysis (EN 13480-3 / ASME B31.3) ------------------------------------
// The route as a 3D frame of pipe beams: its elbows flexible (k = 1.65 / h) with their stress
// factors, its tees' factors, its supports (a shoe or a clamp holds up, a guide across, a U-bolt
// both, an anchor everything, a spring by its rate when hot), its nozzles and flanged ends held.
// Weight (pipe, contents, insulation, valves and flanges) gives the sustained stresses with the
// pressure, heating from 20 °C the expansion range; each node's displacements, stresses and their
// limits, each restraint's loads.
struct FemNode {
    int run = 0;
    std::string label;  // "N12", or the support's mark
    std::array<double, 3> point{};
    std::array<double, 3> weight{}, thermal{};  // displacement, mm
    double sustained = 0.0, sustainedAllowed = 0.0, expansion = 0.0, expansionAllowed = 0.0;  // MPa
    double occasional = 0.0, occasionalAllowed = 0.0;                                       // with wind
    double sif = 1.0;
};
struct FemRestraint {
    std::string mark, what;
    std::array<double, 3> point{};
    std::array<double, 3> weight{}, operating{};              // on the pipe, N
    std::array<double, 3> momentWeight{}, momentOperating{};  // N m (an anchor's, a nozzle's)
    std::array<double, 3> friction{};                          // hot, N (in 'operating' too)
    std::array<double, 3> wind{};                              // N, from the worse way
    double movement = 0.0, coldLoad = 0.0;                     // a spring's: up hot (mm), its installed load (N)
    bool liftsOff = false;  // a shoe the pipe lifts from (then left out of the model)
};
struct FemResult {
    std::vector<FemNode> nodes;
    std::vector<FemRestraint> restraints;
    std::vector<std::array<int, 2>> elements;  // which nodes each element joins
    std::vector<std::string> lines;
    int elementCount = 0;
    double temperature = 20.0, pressure = 0.0;  // °C, bar
    double sustainedRatio = 0.0, expansionRatio = 0.0, occasionalRatio = 0.0;
    std::string sustainedAt, expansionAt, occasionalAt;
    bool ok = true;
};
FemResult routeFem(const PipeRoute& route, const RoutePlan& plan);

// API 610 (ISO 13709) table 5: what a pump's nozzle may carry, by its size (DN 50 - 400) and where
// it is ("top", "side", "end"), in the pump's axes (X the shaft, Z up, Y across). 'factor' 2 is
// annex F's (with the pump's maker agreeing). Each force and moment, and their resultants, at most.
struct NozzleAllowable {
    double fx = 0, fy = 0, fz = 0, fr = 0;  // N
    double mx = 0, my = 0, mz = 0, mr = 0;  // N m
};
std::optional<NozzleAllowable> api610Allowable(const std::string& size, const std::string& position);
struct NozzleCheck {
    bool known = false;  // a size the table has
    double ratio = 0.0;  // the largest load over its allowable
    std::string worst;   // "FX", "MR"...
    bool ok = true;
    std::string text;
};
NozzleCheck checkPumpNozzle(const std::array<double, 3>& force, const std::array<double, 3>& moment, const std::string& size,
                            const std::string& position, double factor = 1.0);

// --- Spring supports (MSS SP-58 / EN 13480-3 practice) --------------------------------------------

// Variable spring sizes 000 - 22: the recommended working range of each (N), a size's top past
// the next one's bottom; three travel series (working travel S 30, M 60, L 120 mm), the rate the
// range over the travel. A spring is set cold at the cold (installation) load, carries the hot
// (operating) load hot: cold = hot + rate x movement (up +); variability |rate x movement| / hot.
struct SpringSize {
    std::string size;  // "000" ... "22"
    double low = 0.0, high = 0.0;  // N
};
const std::vector<SpringSize>& variableSpringSizes();
double springSeriesTravel(const std::string& series);  // "S", "M", "L": mm
// Constant hangers: a size by its load x total travel (N m), 1.5 times the one before; the total
// travel the movement and 20 % more, at least 25 mm more (MSS SP-58), in steps.
const std::vector<double>& constantHangerTravels();
double constantHangerCapacity(int size);  // N m
struct SpringSelection {
    bool ok = false;
    std::string type;    // "variable", "constant"
    std::string size;    // "7"
    std::string series;  // variable: "S", "M", "L"
    double rate = 0.0;   // N/mm
    double hot = 0.0, cold = 0.0, movement = 0.0, variability = 0.0, travel = 0.0;  // N, N, mm, -, mm
    std::string text;    // why none fits
};
// The smallest spring that carries 'hot' (N) through 'movement' (mm, + up) within 'variability'
// (0.25): "variable", "constant", or "auto" (a variable spring when one does, else constant).
SpringSelection selectSpring(double hot, double movement, double variability, const std::string& type = "auto");
// A spring can's casing for a size and series (an envelope as makers build them): diameter and
// height, mm; a base-mounted support needs its height and 80 mm under the pipe.
std::pair<double, double> springCasing(const std::string& size, const std::string& series);
// A hanger rod's size for a load (MSS SP-58: 62 MPa over the thread's root): "M12" ... "M64".
std::string hangerRod(double load);

// Each support's load and its pipe's vertical movement warming up, and the spring it gets: the
// weight (pipe, contents, insulation and cladding, flanges, valves) shared out between the supports
// and the ends held by equipment, along each run as on simple spans (a branch hangs on its tee);
// the movement alpha dT times the height over the nearest fixed points (anchors, ends on
// equipment), weighed by the way to each. A support moving more than the class's "springAbove"
// gets a spring ("springs" auto); the ends' loads are what the equipment's nozzles carry.
struct SupportLoad {
    int run = 0;
    std::size_t piece = static_cast<std::size_t>(-1);  // in the plan; none for an end
    std::string mark;      // "H1" ... along the route; an end: "start" / "end"
    std::string what;      // "shoe", "clamp", "variable spring", "constant hanger", "nozzle", "flanged end"
    std::string mount;     // a spring's: "hanger", "base", "riser"
    std::array<double, 3> point{};
    double load = 0.0;      // hot, N
    double movement = 0.0;  // mm, + up
    SpringSelection spring; // a spring's
    int count = 1;          // springs at it (a riser's two)
    std::string rod;        // a hanger's rod
    bool ok = true;
    std::string text;
};
std::vector<SupportLoad> routeSupportLoads(const PipeRoute& route, const RoutePlan& plan);

// Finding a route: the shortest way along X, Y and Z from one point to another (an equipment's
// nozzle: off its face along its axis first, onto the other's face along its axis last) around
// the obstacles (boxes: the equipment, the other routes, the racks' steel), the pipe's outside and
// a clearance away from them (the racks' steel only the outside: the pipe lies on it), each bend
// costing as much as 'bendCost' mm of pipe (0: 10 D, at least 500), the way along the corridors
// (over a rack's beams, at its levels) half as dear.
struct RouteBox {
    std::array<double, 3> low{}, high{};
    bool rack = false;  // a rack's steel: the pipe may touch it
};
struct AutoRouteRequest {
    std::array<double, 3> from{}, to{};
    std::array<double, 3> fromDirection{}, toDirection{};  // a nozzle's outward axis; zero for a free point
    double outside = 100.0, clearance = 50.0, bendCost = 0.0;
    double minLeg = 0.0;  // the shortest straight between two bends (0: room for two long-radius elbows, 3.2 D)
    std::vector<RouteBox> obstacles, corridors;
    // Nothing goes lower (the ground): NaN for the lowest of the ends and the obstacles.
    double floor = std::numeric_limits<double>::quiet_NaN();
};
struct AutoRouteResult {
    std::vector<std::array<double, 3>> points;  // from 'from' to 'to', its corners between
    double length = 0.0;
    int bends = 0;
    std::string problem;  // why none was found
};
AutoRouteResult autoRoute(const AutoRouteRequest& request);
// Several routes found together: the biggest first (they take the best ways and the rack's middle),
// each laid then standing in the way of the ones after it (its pipe a box round each leg), so they
// lie side by side on a rack and never through each other. The results in the requests' order.
std::vector<AutoRouteResult> autoRouteMany(const std::vector<AutoRouteRequest>& requests);
// A rack's corridors: over each level of its beams, the pipe on them ('shoe' mm higher).
std::vector<RouteBox> rackCorridors(const PipeRack& rack, double outside, double shoe);

Document routeIsometric(const PipeRoute& route, const std::string& title);
// The P&ID of routes (ISO 10628-2 symbols, ISO 14617 / ISA-5.1 instrument bubbles), not to
// scale: each route's main run straight across, its branches square off where their tees sit, the
// valves, instruments (tagged TI / PI / FE from 101), reducers, expansion joints, vents and drains
// in their order along the pipe, the line labels (size-line-class, -I insulated) and the flow
// arrows; the routes one under another on A3 sheets with a legend, and a sheet with the line list.
// A piece of equipment a route's run ends at (a pump, a vessel, a heat exchanger...): drawn there
// in its ISO 10628-2 symbol with its name. 'kind' as equipmentKind gives it.
struct PidEquipment {
    std::string name, kind;
    std::string route;
    int run = 0;
    bool atStart = false;  // or at its finish
    std::array<double, 3> low{}, high{};  // its box in the assembly (for the whole plant's diagram)
};
// From a component's name in any of the program's languages: "pump", "mixer" (a vessel with an
// agitator), "vessel", "exchanger", "compressor", "filter" or "equipment".
std::string equipmentKind(const std::string& name);
// What is added to a P&ID by hand, kept in its assembly (kPidProperty) and drawn each time it is
// made again: instruments (ISA-5.1 tags "FT-101": the letters say what it is) on a line, at a
// fraction of a run's length - on the line (a process connection) or off it (a controller), in
// the field, on a panel or in the DCS; control valves (a diaphragm actuator, failing closed or
// open); signal lines between tags (electric, pneumatic or data) making control loops; notes; and a
// line's drawing moved by hand.
struct PidInstrument {
    std::string tag;         // "FT-101", "FIC-101"
    std::string route;
    int run = 0;
    double at = 0.5;         // along the run, 0 - 1
    std::string location = "field";  // "field", "panel", "local", "dcs"
    bool online = true;      // on the line; false: off it (a controller)
    std::string equipment;   // or on a piece of equipment (its name; then no route): a level, a weight
};
struct PidControlValve {
    std::string tag;         // "FV-101"
    std::string route;
    int run = 0;
    double at = 0.5;
    std::string fail = "FC"; // "FC", "FO", "FL" (fails closed, open, locked)
    bool onoff = false;      // an on/off (block) valve with a piston actuator, not a control valve
};
struct PidSignal {
    std::string from, to;    // tags
    std::string kind = "electric";  // "electric", "pneumatic", "data"
};
struct PidNote {
    int sheet = 1;
    double x = 0.0, y = 0.0;  // mm on the sheet
    std::string text;
};
struct PidMove {
    std::string route;
    double dx = 0.0, dy = 0.0;  // mm
};
// How a piece of equipment is drawn on the plant's P&ID: its heads, what it carries.
struct PidEquipmentStyle {
    std::string name;
    std::string top = "dished", bottom = "dished";  // "dished", "cone", "flat"
    bool insulated = false;  // cross-hatched shell
    bool sprayball = false;  // a cleaning (CIP) spray ball inside, under its top
    bool manhole = false;
    bool jacket = false;     // a heating/cooling jacket round its lower part
    int agitators = 0;       // motors on its top (a mixer has one by default)
    bool light = false;      // a status light (beacon) on its top
    bool loadCells = false;  // on legs with load cells
};
struct PidEdits {
    std::vector<PidInstrument> instruments;
    std::vector<PidControlValve> valves;
    std::vector<PidSignal> links;  // signal lines ("signals" is a Qt word)
    std::vector<PidNote> notes;
    std::vector<PidMove> moves;
    std::vector<PidEquipmentStyle> styles;
    std::map<std::string, std::string> titleBlock;  // its sheets' title block: company, drawnBy, checkedBy, approvedBy, date, revision...
    bool empty() const {
        return instruments.empty() && valves.empty() && links.empty() && notes.empty() && moves.empty() && styles.empty() && titleBlock.empty();
    }
};
// A piece of equipment's style: the one set, else its kind's (a mixer with a jacket and an agitator).
// The layout of a plant: a plan and an elevation (seen from the front) of its equipment, racks
// and panels (their outlines, an upright vessel a circle in plan, their tags) and its routes (as
// wide as their pipes, ducts and trays; risers as circles in plan; labelled with their name, size and
// level), on a grid every 'grid' mm (numbered, lettered, dimensioned), each on the smallest sheet
// at a usual scale.
struct LayoutItem {
    std::string name, kind;  // kind: equipmentKind's, or "rack", "panel"
    std::array<double, 3> low{}, high{};
};
// A hydraulic circuit diagram (ISO 1219-1 symbols, ISO 1219-2 layout) of a power unit (PowerUnit
// choice): its tank, motor and pump, suction strainer, check valve, relief valve, gauge, return filter,
// the P and T lines along its valve block, and a station each: the directional valve with its
// solenoids (Y1a, Y1b, ...) and springs, and the consumer it works (a double-acting cylinder or a
// motor), its A and B lines named if given. One sheet, the smallest that takes it.
struct HydConsumer {
    std::string name;
    std::string type = "cylinder";  // "cylinder" or "motor"
    std::string lineA, lineB;       // the lines' names (routes), if any
};
Document hydraulicSchematic(const PipingChoice& unit, const std::vector<HydConsumer>& consumers, const std::string& title,
                            const PidEdits& edits = {});

// The panel's drawing: the plate seen from the front at a usual scale - enclosure, ducts with their
// fill, rails, devices with their tags, dimensioned - and its wire list and terminal strips.
Document panelDrawing(const PanelSpec& panel, const PanelPlan& plan, const std::string& title, const PidEdits& edits = {});
Document layoutDrawing(const std::vector<PipeRoute>& routes, const std::vector<LayoutItem>& items, const std::string& title, double grid = 6000.0);

PidEquipmentStyle pidStyleOf(const PidEdits& edits, const std::string& name, const std::string& kind);
std::string pidEditsText(const PidEdits& edits);
PidEdits pidEditsFromText(const std::string& text);
constexpr const char* kPidProperty = "P&ID edits";
// What an instrument's letters say (ISA-5.1): "FIC" -> "Flow indicating controller".
std::string instrumentFunction(const std::string& tag);
Document routesPid(const std::vector<PipeRoute>& routes, const std::string& title, const std::vector<PidEquipment>& equipment = {},
                   const PidEdits& edits = {});
// The whole plant on one sheet: the lines where they run seen from above (risers folded away),
// joined at their tees and at the equipment, each piece of equipment once where it stands; the
// symbols, instruments (on the lines or on the equipment), control and on/off valves, signal lines
// and notes; open ends as connectors named by the line's service (its spec's "service"). The sheet
// (A3 to A0) is the smallest the plant fits on readably. The line list follows.
Document plantPid(const std::vector<PipeRoute>& routes, const std::string& title, const std::vector<PidEquipment>& equipment = {},
                  const PidEdits& edits = {});

// --- Flow in pipes (Darcy-Weisbach, Colebrook) ---------------------------------------------------

// A fluid at a temperature (°C) and pressure (bar absolute): "water" (0 - 100 °C), "air" (an
// ideal gas, Sutherland's viscosity) or "steam" (saturated at the pressure, 1 - 40 bar; hotter
// than that, superheated as a gas). 'problem' tells what is out of range.
struct FluidState {
    std::string fluid;
    double temperature = 20.0, pressure = 1.0;
    double density = 0.0;    // kg/m³
    double viscosity = 0.0;  // Pa s
    std::string problem;
};
FluidState fluidState(const std::string& fluid, double temperature, double pressure);
const std::vector<std::string>& flowFluids();

struct FlowInput {
    std::string fluid = "water";
    double temperature = 20.0, pressure = 1.0;  // °C, bar absolute
    double volumeFlow = 0.0;  // m³/h at the line's state; or
    double massFlow = 0.0;    // kg/h (used when the volume flow is 0)
    double inside = 0.0;      // the pipe's bore, mm
    double length = 0.0;      // m of straight pipe
    double k = 0.0;           // the fittings' and valves' loss coefficients, summed
    double roughness = 0.045; // mm (steel 0.045, stainless 0.015, plastic 0.007, copper 0.0015)
};
struct FlowResult {
    FluidState state;
    double velocity = 0.0;  // m/s
    double reynolds = 0.0;
    double friction = 0.0;  // Darcy
    std::string regime;     // "laminar", "transitional", "turbulent"
    double pressureDropPipe = 0.0, pressureDropFittings = 0.0, pressureDrop = 0.0;  // Pa
    double perHundred = 0.0;     // Pa per 100 m of straight pipe
    double velocityLimit = 0.0;  // m/s, the usual upper bound for the fluid
    std::vector<std::string> notes;
};
FlowResult pipeFlow(const FlowInput& input);
// The usual highest velocity in a line: water 2 m/s, air 20 m/s, steam 30 m/s.
double flowVelocityLimit(const std::string& fluid);
// The roughness of a pipe standard's material (mm).
double pipeRoughness(const std::string& standard);

// The flow through each size of a standard (its usual wall): velocity and pressure drop per
// 100 m; 'chosen' marks the smallest within the velocity limit.
struct FlowSize {
    std::string size;
    double inside = 0.0, velocity = 0.0, perHundred = 0.0;
    bool withinLimit = false, chosen = false;
};
std::vector<FlowSize> flowBySize(const FlowInput& input, const std::string& standard);

// --- Pumps -------------------------------------------------------------------------------------

// A pump's curve from three points of its data sheet: the head at no flow, at its rated flow and
// at its largest flow (a parabola through them; m and m³/h), and the NPSH it needs at its rated
// flow (m; it grows with the flow squared, at least half of it).
struct PumpCurve {
    double shutoffHead = 0.0, ratedFlow = 0.0, ratedHead = 0.0, maxFlow = 0.0, maxHead = 0.0, npshRequired = 0.0;
};
double pumpHead(const PumpCurve& pump, double flow);
double pumpNpshRequired(const PumpCurve& pump, double flow);
// Water's vapour pressure (bar) at a temperature (°C, Antoine).
double waterVapourPressure(double temperature);
// The suction side: the pressure on the liquid it draws from (bar absolute), how high that liquid
// stands over the pump (m, negative when it lifts) and the suction line's loss at the rated flow (m).
struct PumpSuction {
    double pressure = 1.013, staticHead = 0.0, loss = 0.0;
};
// Where the pump's curve meets the system's (its head at a flow: static head plus the line's
// losses), the NPSH there, and both curves sampled for a chart (flow, pump head, system head).
struct PumpPoint {
    bool found = false;
    double flow = 0.0, head = 0.0;  // m³/h, m
    double npshAvailable = 0.0, npshRequired = 0.0;
    std::vector<std::array<double, 3>> curves;
    std::vector<std::string> notes;
};
PumpPoint pumpPoint(const PumpCurve& pump, const std::function<double(double)>& systemHead, const FluidState& fluid,
                    const PumpSuction& suction);
// The system head of one pipe (as 'input' gives it, its flow ignored) or of a route's main run at a
// flow (m³/h): the static head plus the pressure drop as head.
double pipeSystemHead(const FlowInput& input, double flow, double staticHead);
double routeSystemHead(const PipeRoute& route, const FlowInput& input, double flow, double staticHead);

// The loss coefficient K of a route's piece (ASME/Crane typical values): an elbow by its angle
// and radius, a tee's run (its branch takes 1.0), a reducer, a valve by its type; 0 for pipe,
// flanges, gaskets and supports.
double pieceLossCoefficient(const RoutePiece& piece);
// Each run of a route with the flow (the same through every run unless 'runFlows' gives a
// run's own, m³/h or kg/h as the input says): its straight length along the centre line, its
// fittings' K and the result; a branch adds a tee's branch K = 1.
struct RunFlow {
    int run = 0;
    double length = 0.0, k = 0.0;
    FlowResult result;
};
std::vector<RunFlow> routeFlow(const PipeRoute& route, const FlowInput& input, const std::map<int, double>& runFlows = {});

// --- Butt-welding fittings (ASME B16.9, MSS SP-43, EN 10253) --------------------------------

// The fitting standards and the pipe standard whose sizes and walls each takes.
struct FittingStandard {
    const char* id;     // "asme-b16.9"
    const char* name;   // "ASME B16.9 - steel (B36.10M walls)"
    const char* short_; // "ASME B16.9"
    const char* pipe;   // "asme-b36.10"
};
const std::vector<FittingStandard>& fittingStandards();

// The centre-to-end and length sizes of butt-welding fittings of an NPS (mm, ASME B16.9; 0 where
// it is not made): elbows (long radius 90° A and 45° B, short radius 90°, 3D 90° and 45°), the
// equal tee (C and M), the cap (E), stub ends (long and short F, lap G, fillet R).
struct ButtWeldSizes {
    const char* nps;
    double longRadius90, longRadius45, shortRadius90, threeD90, threeD45;
    double teeRun, teeOutlet, cap;
    double stubLong, stubShort, lap, lapRadius;
};
const ButtWeldSizes* buttWeldSizes(const std::string& nps);
// A reducing tee's run and outlet centre-to-end (C, M) and a reducer's length H, by NPS; nothing
// for a pair that is not made.
std::optional<std::array<double, 2>> reducingTee(const std::string& run, const std::string& branch);
std::optional<double> reducerLength(const std::string& large, const std::string& small);

// --- Flanges (EN 1092-1, ASME B16.5) -------------------------------------------------------

// The sizes of a flange, mm. The thickness and the length include the raised face; a flange
// lies with its face at y = 0 and its bore along +Y.
struct FlangeDims {
    std::string standard;  // "en1092-1", "asme-b16.5", "custom"
    std::string type;      // EN "01", "02", "05", "11", "12", "13"; ASME "wn", "so", "sw", "thd", "lj", "bl"
    std::string rating;    // "PN16", "Class 300"
    std::string size;      // "DN50", "NPS 2"
    int dn = 0;
    std::string nps;
    double pipeOutside = 0.0;  // the pipe it takes (EN A, ASME OD)
    double outside = 0.0;      // D (O)
    double boltCircle = 0.0;   // K (W)
    int holes = 0;
    double hole = 0.0;         // L
    std::string bolt;          // "M16", "5/8\""
    double boltDiameter = 0.0;
    double thickness = 0.0;    // C (tf)
    double raisedFace = 0.0;   // d1 (R)
    double raisedHeight = 0.0; // f1
    double length = 0.0;       // face to the end of the hub (H2, Y); the thickness when it has none
    double hub = 0.0;          // N1 (X): the hub at the back of the flange
    double neck = 0.0;         // where a weld neck's hub ends: the pipe's outside
    double straight = 0.0;     // H3: the straight neck at the welding end
    double wall = 0.0;         // S: the neck's wall
    double bore = 0.0;         // B: slip-on, loose and socket bores; 0: a weld neck's is the pipe's, a blind has none
    double socketDepth = 0.0;
    double radius = 0.0;       // R1, or a lap joint flange's corner at the bore
    double studLength = 0.0;   // ASME B16.5 raised face stud length; 0: worked out
    std::string thread;        // a threaded flange's: "Rp 1/2", "NPT 1/2"
    // A ring joint's groove (ASME B16.5): ring number, pitch diameter, depth, width, bottom radius,
    // and the diameter of the raised portion.
    std::string ring;
    double ringPitch = 0.0, ringDepth = 0.0, ringWidth = 0.0, ringRadius = 0.0, ringFace = 0.0;
    // EN 1092-1 facings C to H: a ring (tongue C, O-ring spigot G... from 'inner' to 'outer'; a
    // spigot E from the bore) standing 'height' above the face, or one cut 'height' deep into
    // it (groove D, recess F, O-ring groove H: height < 0).
    double faceInner = 0.0, faceOuter = 0.0, faceHeight = 0.0;
};
std::vector<std::string> flangeTypes(const std::string& standard);
std::vector<std::string> flangeRatings(const std::string& standard, const std::string& type);
std::vector<std::string> flangeSizes(const std::string& standard, const std::string& type, const std::string& rating);
std::vector<std::string> flangeFacings(const std::string& standard, const std::string& type, const std::string& rating);
// The sizes of a flange with its facing ("A", "B1", "B2"; "rf", "ff", "rtj"), nothing for one not made.
std::optional<FlangeDims> flangeDims(const std::string& standard, const std::string& type, const std::string& rating,
                                     const std::string& size, const std::string& facing = {});

// A gasket's sizes: inside and outside diameters, thickness; a full face one's holes; a ring's
// pitch diameter, width and height.
struct GasketDims {
    std::string standard, type, name;
    double inside = 0.0, outside = 0.0, thickness = 0.0;
    // A spiral wound gasket (ASME B16.20): its inner ring's inside (0: none), the winding's inside
    // and outside, the centering ring's outside, the rings' thickness.
    double innerRing = 0.0, windingInside = 0.0, windingOutside = 0.0, centeringRing = 0.0, ringThickness = 0.0;
    int holes = 0;
    double hole = 0.0, boltCircle = 0.0;
    double ringPitch = 0.0, ringWidth = 0.0, ringHeight = 0.0;
};
std::optional<GasketDims> gasketDims(const std::string& standard, const std::string& type, const std::string& rating,
                                     const std::string& size, double thickness);

// The stud bolts of a joint of two flanges: how many, their thread and length (the length to
// the next 5 mm, or as ASME B16.5 gives it).
struct StudSet {
    int count = 0;
    std::string thread;  // "M16", "5/8\""
    double diameter = 0.0, pitch = 0.0, length = 0.0, nut = 0.0;  // nut: its height
};
std::optional<StudSet> studSet(const std::string& standard, const std::string& type, const std::string& rating,
                               const std::string& size, const std::string& facing, double gasket);

// --- Pipes --------------------------------------------------------------------------------

// The standards a pipe is made to.
struct PipeStandard {
    const char* id;     // "en10220"
    const char* name;   // "EN 10220 / ISO 4200 (steel)"
    const char* short_; // what the designation calls it: "EN 10220"
    const char* material;  // a material of the library: "steel"
};
const std::vector<PipeStandard>& pipeStandards();
const PipeStandard* findPipeStandard(const std::string& id);

// A size of a standard: its name ("DN50", "NPS 2", "63"), nominal size and outside diameter.
struct PipeSize {
    std::string name;
    int dn = 0;          // DN, 0 when the standard has none (a copper or plastic pipe goes by its outside)
    std::string nps;     // inch size, "2" or "1-1/2"; empty when it has none
    double outside = 0.0;  // mm
};
std::vector<PipeSize> pipeSizes(const std::string& standard);
std::optional<PipeSize> findPipeSize(const std::string& standard, const std::string& size);

// A wall a size comes in: its name ("Sch 40", "2.9", "SDR 11") and thickness, the usual one
// first; 'pressure' the nominal pressure (bar) a plastic pipe of that SDR is good for.
struct PipeWall {
    std::string name;
    double thickness = 0.0;  // mm
    double pressure = 0.0;
};
std::vector<PipeWall> pipeWalls(const std::string& standard, const std::string& size);

// The nominal sizes of the series: DN 6 to DN 1200 with their inch sizes and the outside
// diameters of steel pipe by ISO 4200 / EN 10220 (series 1) and ASME B36.10M.
struct NominalSize {
    int dn;
    const char* nps;
    double isoOutside;   // 0: not in ISO 4200 series 1
    double asmeOutside;  // 0: no NPS
};
const std::vector<NominalSize>& nominalSizes();

// --- Weld ends ----------------------------------------------------------------------------

// How a pipe end is prepared.
enum class EndKind {
    Plain,        // cut square
    BevelIso,     // single V, EN ISO 9692-1 (1.3): 30° bevel, root face 1 mm; square up to 3 mm wall
    BevelAsme,    // ASME B16.25: 37.5° and a 1.6 mm land; over 22 mm wall 37.5° then 10° from 19 mm
    JBevel,       // J (U groove), EN ISO 9692-1 (1.9) and ASME B16.25 fig. 4: 10°, radius 6, land 1.6
    Threaded,     // a taper pipe thread (ISO 7-1, R) on the end; for threaded pipe (EN 10255)
};
const char* endId(EndKind kind);            // "bevel-iso"...
const char* endName(EndKind kind);          // English
std::optional<EndKind> endFrom(const std::string& id);

// The outline of a prepared end, seen in a half section: radii and how far back from the end
// each lies, from the bore out. Plain: the bore and the outside at 0.
struct EndProfile {
    std::vector<Point2> points;  // x: radius, y: set back from the end along the pipe (≥ 0)
};
EndProfile endProfile(EndKind kind, double outside, double wall);

// The size of a taper pipe thread (ISO 7-1) for a nominal size: its outside diameter at the gauge
// plane, threads per inch and the length that is screwed in. Nothing above DN 150.
struct PipeThread {
    const char* name;   // "R 1/2"
    double diameter;    // mm
    double pitch;       // mm
    double length;      // useful length, mm
};
std::optional<PipeThread> pipeThread(int dn);

// The mass of a metre of a pipe, kg: from its outside, wall and the density of its material.
double pipeMassPerMetre(double outside, double wall, double density);

}  // namespace ctrl3d::core::piping
