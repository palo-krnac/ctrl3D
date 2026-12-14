#pragma once

#include <array>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "ctrl3d/core/Document.h"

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
};
std::vector<PipingPort> pipingPorts(PipingKind kind, const PipingChoice& chosen);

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
