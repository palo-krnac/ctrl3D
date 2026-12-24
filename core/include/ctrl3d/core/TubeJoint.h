#pragma once

// Welded joints of hollow sections (EN 1993-1-8 chapter 7): one or two braces on a chord, T, Y, X,
// K and N, with a gap or an overlap; and the truss girder made of them.

#include <optional>
#include <string>
#include <vector>

#include "ctrl3d/core/PlaneFrame.h"
#include "ctrl3d/core/SteelFrame.h"
#include "ctrl3d/core/Toolbox.h"

namespace ctrl3d::core {

struct TubeSize {                // of a hollow section, mm; round: h = b = its diameter
    bool round = false;
    double h = 0.0, b = 0.0, t = 0.0;
};
std::optional<TubeSize> tubeSize(ToolboxKind kind, const std::string& size);

enum class TubeJointKind { Y, X, K };   // T is a Y at 90°, N a K with one brace at 90°
struct TubeJoint {
    TubeJointKind type = TubeJointKind::K;
    ToolboxKind chordKind = ToolboxKind::SquareTube, braceKind = ToolboxKind::SquareTube;
    std::string chordSize = "100 x 100 x 5", brace1 = "60 x 60 x 4", brace2 = "60 x 60 x 4", grade = "S355";
    double angle1 = 45.0, angle2 = 45.0;   // degrees from the chord
    double gap = 20.0;           // mm along the chord's face between the braces' toes (- they overlap)
    double force1 = -100.0, force2 = 100.0;    // kN, + pulls
    double chordForce = -150.0;  // kN, the larger beside the joint, + pulls
    double chordMoment = 0.0;    // kN·m there, in the plane
    double weld = 4.0;           // throat, mm
};
struct TubeMode {
    std::string name;
    double resistance1 = 0.0, resistance2 = 0.0;  // kN, of brace 1 and 2 (0: not asked)
    std::string clause;
};
struct TubeCheck {
    double beta = 0.0, gamma = 0.0;
    double n = 0.0, k = 1.0;     // the chord's stress over its strength, its effect kn or kp
    double eccentricity = 0.0;   // mm, + away from the braces
    double overlap = 0.0;        // %, 0: a gap
    double moment = 0.0;         // kN·m from the eccentricity
    std::vector<TubeMode> modes;
    double resistance1 = 0.0, resistance2 = 0.0;
    std::string governs1, governs2;
    double throat = 0.0;         // mm, a weld as strong as the brace (4.5.3)
    double chordUse = 0.0;       // of the chord at the gap or beside the joint
    std::vector<std::string> outside;   // what is out of the range of validity (Tables 7.1, 7.8)
    double use1 = 0.0, use2 = 0.0, useWeld = 0.0, worst = 0.0;
    std::string decides;
    std::vector<std::string> notes;
};
std::optional<TubeCheck> checkTubeJoint(const TubeJoint& joint);

// A truss girder of hollow sections, simply supported at its top chord's ends: the chords run
// through, the diagonals and posts are hinged; loaded in the top chord's nodes and between them.
struct TubeTruss {
    double span = 18000.0, height = 1500.0;   // mm between the chords' axes at the ends
    double rise = 0.0;           // mm, the top chord higher in the middle (a duopitch)
    int panels = 8;              // of the top chord, even
    bool posts = false;          // Warren with posts too
    ToolboxKind topKind = ToolboxKind::SquareTube, bottomKind = ToolboxKind::SquareTube, webKind = ToolboxKind::SquareTube;
    std::string top = "120 x 120 x 5", bottom = "100 x 100 x 5", web = "60 x 60 x 4", grade = "S355";
    double load = 9.0, uplift = -4.0;   // kN/m on the top chord, design, down +; the wind's lift as -
    double service = 6.0;        // kN/m, characteristic
    double purlins = 0.0;        // mm between the holds of the top chord (0: every node)
    double bottomHolds = 6000.0; // mm between the holds of the bottom chord
    double gap = 15.0;           // mm asked for between the diagonals' toes
    double limit = 250.0;        // deflection: span divided by
};
struct TrussBar {
    int a = 0, b = 0;
    std::string role;            // "top", "bottom", "diagonal", "post"
    double length = 0.0;
    double force = 0.0, forceUp = 0.0;    // kN, + pulls, under the load and the lift
    double moment = 0.0;         // kN·m, the larger
    double use = 0.0;
};
struct TrussNodeCheck {
    int node = 0;
    TubeJoint joint;
    TubeCheck check;
};
struct TrussCheck {
    std::vector<FrameNode> nodes;
    std::vector<TrussBar> bars;
    std::vector<TrussNodeCheck> joints;   // one for each node with two diagonals
    double topUse = 0.0, bottomUse = 0.0, webUse = 0.0, jointUse = 0.0;
    int worstJoint = -1;
    double deflection = 0.0, useDeflection = 0.0;
    double reaction = 0.0, reactionUp = 0.0;
    double mass = 0.0;           // kg
    double worst = 0.0;
    std::string decides;
    std::vector<std::string> notes;
};
std::optional<TrussCheck> checkTruss(const TubeTruss& truss);
std::optional<TubeTruss> designTruss(const TubeTruss& truss);

}  // namespace ctrl3d::core
