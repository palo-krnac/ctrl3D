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
    Channel,           // UPE
    ChannelN,          // UPN: flanges that taper
    EqualAngle,        // L
    UnequalAngle,      // L with two different legs
    SquareTube,        // square hollow section
    RectTube,          // rectangular hollow section
    RoundTube,
};

enum class ToolboxGroup { Screws, Nuts, Washers, Pins, Rings, Bearings, Units, Profiles };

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
// The lengths a size comes in, mm; empty for parts without a length.
std::vector<double> toolboxLengths(ToolboxKind kind, const std::string& size);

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
