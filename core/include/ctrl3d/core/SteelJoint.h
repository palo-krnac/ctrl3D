#pragma once

// Joints of steel structures by EN 1993-1-8: a bolted lap or splice (shear, bearing, tension,
// punching, the two together, the net section of the plate, the spacings of Table 3.3) and fillet
// welds (the simplified method of 4.5.3.3 for a load along the weld, the directional method of
// 4.5.3.2 for a load across it). γM2 = 1.25, γM0 = 1.0 as the National Annexes mostly set.

#include <optional>
#include <string>
#include <vector>

namespace ctrl3d::core {

// Table 3.1: the bolt classes, fyb and fub N/mm².
struct BoltClass {
    std::string name;
    double fyb = 0.0, fub = 0.0;
};
const std::vector<BoltClass>& boltClasses();
// The metric sizes with their stress area As (ISO 898-1) and normal hole d0 (EN 1090-2).
struct BoltSize {
    std::string name;  // "M16"
    double d = 0.0, As = 0.0, d0 = 0.0, acrossFlats = 0.0;
};
const std::vector<BoltSize>& boltSizes();

// A bolted joint: 'rows' bolts one behind the other along the force, 'columns' side by side across
// it; e1 and p1 along the force, e2 and p2 across (mm); the thinner of the plates that bear one way
// (t, mm) of the steel 'grade'; 'width' of that plate across the force (0: no net section check).
struct BoltedJoint {
    std::string size = "M16", boltClass = "8.8", grade = "S235";
    int rows = 2, columns = 1, shearPlanes = 1;
    bool threadsInShear = true;
    double t = 10.0, e1 = 30.0, e2 = 30.0, p1 = 50.0, p2 = 0.0, width = 0.0;
    double shear = 0.0;    // kN on the whole group, along the plates
    double tension = 0.0;  // kN on the whole group, along the bolts
};

struct BoltedCheck {
    double d0 = 0.0;
    double FvRd = 0.0;                 // kN per bolt, all its shear planes
    double FbRdEnd = 0.0, FbRdInner = 0.0;   // kN per bolt, the first row and the others
    double FtRd = 0.0, BpRd = 0.0;     // kN per bolt
    double groupShear = 0.0;           // kN: what the group carries along the plates (3.7)
    double NnetRd = 0.0, NplRd = 0.0;  // kN: the plate, net and gross (0: not checked)
    double useShear = 0.0, useTension = 0.0, useTogether = 0.0, usePlate = 0.0;
    double worst = 0.0;
    std::vector<std::string> notes;
};
std::optional<BoltedCheck> checkBolts(const BoltedJoint& joint);

// Fillet welds: throat a and length (each weld's, mm; 'welds' of them), the weaker steel joined,
// the force on all of them (kN) along the welds or across them.
struct FilletWeld {
    std::string grade = "S235";
    double a = 4.0, length = 100.0;
    int welds = 2;
    bool endsReturned = false;  // full size round the ends: the whole length counts
    double force = 0.0;
    bool across = false;        // the force square to the welds' length (4.5.3.2)
};

struct WeldCheck {
    double fvwd = 0.0;                 // N/mm², the design shear strength (4.4)
    double effectiveLength = 0.0;      // mm, each weld
    double FwRd = 0.0;                 // kN: what the welds carry
    double sigma = 0.0, tauPerp = 0.0; // N/mm² across, in the throat
    double use = 0.0;
    std::vector<std::string> notes;
};
std::optional<WeldCheck> checkWeld(const FilletWeld& weld);

}  // namespace ctrl3d::core
