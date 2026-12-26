#pragma once

#include <optional>
#include <string>
#include <vector>

#include "ctrl3d/core/Sketch.h"
#include "ctrl3d/core/Toolbox.h"

namespace ctrl3d::core {

// The shapes of bar a structural member can be cut from.
enum class MemberKind {
    RectTube = 0,   // hollow rectangle: width x height, wall
    RoundTube = 1,  // hollow circle: width is the outer diameter, wall
    Angle = 2,      // L: legs width and height, wall
    FlatBar = 3,    // solid rectangle: width x height
    RoundBar = 4,   // solid circle: width is the diameter
    IBeam = 5,      // I or H: flanges as wide as width, height, web in 'wall', flanges in 'flange'
    Channel = 6,    // U: the web on the left, flanges as wide as width
};

struct MemberProfile {
    MemberKind kind = MemberKind::RectTube;
    double width = 40.0;   // across, in the plane of the sketch, mm
    double height = 40.0;  // square to the plane of the sketch, mm
    double wall = 3.0;     // mm
    double flange = 0.0;   // I and U: the flanges' thickness, mm
    double root = 0.0;     // I and U: the radius between the web and a flange, mm
    double turn = 0.0;     // the section turned about the bar, degrees, counter-clockwise as it is seen from its end
};
// How wide the bar is in the plane of the sketch, as it is turned, mm.
double widthInPlane(const MemberProfile& profile);

// "40 x 40 x 3" and the like: the sizes that name the bar, in mm.
std::string sizeText(const MemberProfile& profile);

// English: "Rectangular tube".
const char* memberKindName(MemberKind kind);
// An I beam or a channel of the toolbox ("ipe", "hea", "upe"... by its kind) in a size of its table.
std::optional<MemberProfile> standardMember(ToolboxKind kind, const std::string& size);

// The cross-section, centred on the origin: x across, y square to the sketch
// plane. Nothing, with 'error' set, when the sizes make no bar.
std::optional<Profile> memberSection(const MemberProfile& profile, std::string* error = nullptr);

// How a member ends.
struct MemberEnd {
    // Cut along a plane to fit another member: mitred to the one other
    // member that ends at the same point, or trimmed to the side of the
    // member whose line it ends on. Otherwise cut square at the sketched end.
    bool mitred = false;
    Point2 normal;           // of the cut, unit, pointing out of the member
    double back = 0.0;       // how far the cut lies before the sketched end, along the normal, mm
    double angle = 90.0;     // of the cut to the axis of the member, degrees
    double extension = 0.0;  // how far the long side runs past the sketched end (negative: stops short), mm
};

// One bar: it runs along a sketched line.
struct Member {
    Point2 a, b;
    MemberEnd start, end;
    double length = 0.0;  // to cut the bar to, along its longest side, mm
};

// A member for every line of the sketch that is not a construction line.
// With 'miter', two members that meet at a point, and no third, are cut along
// the plane that halves the corner, and a member that ends on the line of
// another stops at its side. Nothing, with 'error' set, when the
// sketch has no line.
std::vector<Member> membersOf(const Sketch& sketch, const MemberProfile& profile, bool miter,
                              std::string* error = nullptr);

// One line of a cut list: equal bars together.
struct CutRow {
    MemberProfile profile;
    double length = 0.0;      // mm
    double startAngle = 90.0; // of the cuts, degrees
    double endAngle = 90.0;
    int count = 0;
};

// Adds the members to a cut list, bars of the same profile, length and end
// cuts on one row. Rows stay sorted by profile, longest first.
void addToCutList(std::vector<CutRow>& rows, const std::vector<Member>& members,
                  const MemberProfile& profile);

}  // namespace ctrl3d::core
