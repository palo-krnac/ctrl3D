#pragma once

// The actions a hall meets less often: snow drifting against a higher building (EN 1991-1-3 5.3.6),
// an earthquake (EN 1998-1, lateral forces), the frame's temperature (EN 1991-1-5) and a vehicle
// running into a column (EN 1991-1-7 4.3, 4.4).

namespace ctrl3d::core {

// A building taller than the hall that stands against it.
struct HigherBuilding {
    int where = 0;               // 0 none, 1 by the left wall, 2 by the right, 3 at the front gable, 4 at the back
    double rise = 4000.0;        // mm, its edge over the hall's roof there
    double width = 15000.0;      // mm, its own depth away from the hall
    double slope = 0.0;          // degrees, of its roof falling towards the hall (0: none does)
};
struct SnowDrift {
    double least = 0.8;          // μ1, past the drift
    double slid = 0.0, blown = 0.0;  // μs, μw
    double most = 0.8;           // μ2 at the higher building
    double length = 5000.0;      // mm, ls
    double at(double x) const;   // μ at x mm from it
    double mean(double from, double to) const;
};
// 'own' mm of the hall's roof away from the building, its slope in degrees, sk kN/m².
SnowDrift snowDrift(const HigherBuilding& building, double own, double slope, double sk);

struct Earthquake {
    double ground = 0.0;         // agR in g (0: none asked for)
    int soil = 1;                // 0 to 4: ground types A to E
    int spectrum = 0;            // 0 type 1, 1 type 2 (magnitudes under 5.5)
    int importance = 1;          // class I to IV
    double q = 1.5;              // the behaviour factor of a structure that hardly yields (DCL)
};
struct QuakeSpectrum {
    double S = 1.0, TB = 0.15, TC = 0.4, TD = 2.0;   // Tables 3.2, 3.3
    double ag = 0.0;             // g, γI agR
    double importance = 1.0;     // γI
    double q = 1.5;
    double design(double T) const;   // Sd(T), g
    double plateau() const;          // the most of it
};
QuakeSpectrum quakeSpectrum(const Earthquake& quake);

// What may run into a column: 0 nothing, 1 to 6 a forklift FL1 to FL6, 7 a car, 8 a lorry in a yard, 9 a lorry in a town's street.
struct VehicleForce {
    double force = 0.0;          // kN, design
    double height = 0.0;         // mm over the floor
};
VehicleForce vehicleForce(int vehicle);

constexpr double kSteelStretch = 12e-6;   // 1/K

}  // namespace ctrl3d::core
