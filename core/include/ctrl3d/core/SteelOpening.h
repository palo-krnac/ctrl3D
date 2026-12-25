#pragma once

// Gates, doors and windows in the walls of a hall: two channels as jambs from the ground or a rail
// up to the next rail that runs through, a channel over the opening and one under a window, and what
// all of that does to the rails (EN 1993-1-1, -1-8, wind of EN 1991-1-4 as on the rails).

#include <optional>
#include <string>
#include <vector>

#include "ctrl3d/core/SteelPurlin.h"

namespace ctrl3d::core {

// The gable at the model's Z = 0 and the one at its other end, which the front view looks at and which is
// called the front one; the two walls.
enum class HallSide { Start, End, Left, Right };
enum class OpeningKind { Gate, Door, Window };

struct HallOpenings {
    double gateWidth = 4000.0, gateHeight = 4000.0;   // mm; no width: none
    int gateWhere = 0;             // 0 front gable, 1 back, 2 both, 3 left wall, 4 right, 5 both
    int gateBay = 3;               // of a wall, from the front
    double doorWidth = 1000.0, doorHeight = 2100.0;
    int doorWhere = 4, doorBay = 3;
    double windowWidth = 0.0, windowHeight = 1200.0, windowSill = 1500.0;
    int windowWhere = 2;           // 0 left wall, 1 right, 2 both: in every bay of them that is not braced and has nothing else
    std::string jamb = "200", grade = "S235";   // UPE
    std::string rail;              // a thin rail's size where jambs end on it: as high as the others, of thicker sheet (empty: the same)
    double leaf = 0.30;            // kN/m², a gate, door or window with its frame
};
// One of them in the middle of its cell: between two posts of a gable or two frames of a wall.
struct HallOpening {
    OpeningKind kind = OpeningKind::Gate;
    HallSide side = HallSide::End;
    int cell = 0;                  // along the hall from its start, across it from the left
    double span = 6000.0;          // mm, the cell's
    double width = 0.0, low = 0.0, high = 0.0;   // mm, clear; over the base plates' underside
    double from = 0.0, to = 0.0;   // where the jambs end: the ground or the rails' middles
    std::vector<int> cut;          // the rails' numbers that stop at the jambs
    int under = -1, over = -1;     // the rails the jambs stand on and end at (-1: the ground)
};
struct OpeningCheck {
    double wind = 0.0;             // kN/m² on it, design
    double jambLoad = 0.0;         // kN/m
    double M = 0.0, V = 0.0, N = 0.0;
    MemberCheck jamb;
    double sag = 0.0, useSag = 0.0;
    MemberCheck header;            // bent both ways: by the wind and by what stands on it
    double headerMoment = 0.0, headerAcross = 0.0;
    double railMoment = 0.0, railRd = 0.0, useRail = 0.0;   // the rail over it (or under a window)
    double boltForce = 0.0, boltRd = 0.0, useBolt = 0.0;    // M12, two at every end
    double worst = 0.0;
    std::string decides;
};
// 'rail' as it was checked on the walls; its section carries the opening's jambs too.
std::optional<OpeningCheck> checkOpening(const HallOpening& opening, const HallOpenings& all, const Purlin& rail, const PurlinCheck& checked);

}  // namespace ctrl3d::core
