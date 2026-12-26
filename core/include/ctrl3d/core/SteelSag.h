#pragma once

// The sag rods of purlins and rails: threaded rods from web to web that hold them in the plane of the
// cladding. What they collect goes over the ridge to the other slope, or, on a roof of one slope and on
// a wall, by two flats from the last bar but one up to the cleats, the last field stiffened by tubes
// over the rods (EN 1993-1-1, -1-8).

#include <string>

namespace ctrl3d::core {

struct SagRods {
    int each = 0;                // in each span
    double span = 6000.0;        // mm, between the frames
    double pitch = 2000.0;       // mm, between the bars
    int rows = 2;                // bars that hang on one line of rods
    double along = 0.0;          // kN/m, design: what one bar carries in the cladding's plane
    bool ridge = false;          // the lines of both slopes meet there
};
struct SagCheck {
    double row = 0.0;            // kN a bar gives to a rod
    double force = 0.0;          // kN in the uppermost rod
    std::string rod = "M12";     // threaded, 4.6
    double rodForce = 0.0, rodRd = 0.0, useRod = 0.0;   // with the angle's prying where it stands on one
    // Up to the cleats:
    bool ties = false;
    double tie = 0.0;            // kN in a flat
    std::string flat = "40 x 5"; // with one bolt 8.8 at each end
    std::string bolt = "M12";    // of the flats and the upper brackets
    double tieRd = 0.0, useTie = 0.0;
    std::string angle = "60 x 6";    // the brackets on the webs
    double useAngle = 0.0;
    std::string tube = "33.7 x 3.2";     // over the rods of the last field
    double tubeRd = 0.0, useTube = 0.0;
    double worst = 0.0;
};
// The rod, the flats and the angles are found; where none does the use is over 1.
SagCheck checkSag(const SagRods& rods);
// Where along a span its flats end: mm from the frame's plane, the ones from the middle further in.
constexpr double kTieFirst = 175.0, kTieNext = 150.0;
// How far a flat goes on past its bolt.
inline double tieEnd(const std::string& bolt) { return bolt == "M12" ? 25.0 : 30.0; }
// The gauge of an angle's holes from its heel, mm.
double sagGauge(const std::string& angle);

}  // namespace ctrl3d::core
