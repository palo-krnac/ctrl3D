#include "ctrl3d/core/Toolbox.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <map>
#include <mutex>
#include <tuple>
#include <utility>

namespace ctrl3d::core {
namespace {

constexpr double kPi = 3.14159265358979323846;

std::string number(double value) {
    char text[32];
    std::snprintf(text, sizeof text, "%.6g", value);
    return text;
}

// Metric sizes: the nominal diameter and everything that hangs on it.
struct Metric {
    double d;
    double pitch;
    double hexIso, hexDin;      // width across flats of a hexagon head or nut
    double headHeight;          // hexagon head
    double nutIso, nutDin;      // nut height
    double capHead, capSocket, capSocketDepth;          // socket cap screw: head diameter, socket, depth
    double sunkHead, sunkHeight, sunkSocket, sunkDepth; // countersunk screw
    double setSocket, setDepth;                         // set screw
    double washerBore, washerOuter, washerHeight;
};

const std::vector<Metric>& metric() {
    static const std::vector<Metric> table = {
        // d  pitch  sISO sDIN k     mISO  mDIN  dk   s    t    dk   k    s    t    s    t    d1    d2  h
        {3, 0.5, 5.5, 5.5, 2.0, 2.4, 2.4, 5.5, 2.5, 1.3, 6, 1.7, 2, 1.2, 1.5, 2.0, 3.2, 7, 0.5},
        {4, 0.7, 7, 7, 2.8, 3.2, 3.2, 7, 3, 2.0, 8, 2.3, 2.5, 1.8, 2, 2.5, 4.3, 9, 0.8},
        {5, 0.8, 8, 8, 3.5, 4.7, 4.0, 8.5, 4, 2.5, 10, 2.8, 3, 2.3, 2.5, 3.0, 5.3, 10, 1.0},
        {6, 1.0, 10, 10, 4.0, 5.2, 5.0, 10, 5, 3.0, 12, 3.3, 4, 2.5, 3, 3.5, 6.4, 12, 1.6},
        {8, 1.25, 13, 13, 5.3, 6.8, 6.5, 13, 6, 4.0, 16, 4.4, 5, 3.5, 4, 5.0, 8.4, 16, 1.6},
        {10, 1.5, 16, 17, 6.4, 8.4, 8.0, 16, 8, 5.0, 20, 5.5, 6, 4.4, 5, 6.0, 10.5, 20, 2.0},
        {12, 1.75, 18, 19, 7.5, 10.8, 10.0, 18, 10, 6.0, 24, 6.5, 8, 4.6, 6, 8.0, 13, 24, 2.5},
        {14, 2.0, 21, 22, 8.8, 12.8, 11.0, 21, 12, 7.0, 27, 7.0, 10, 4.8, 6, 8.0, 15, 28, 2.5},
        {16, 2.0, 24, 24, 10.0, 14.8, 13.0, 24, 14, 8.0, 30, 7.5, 10, 5.3, 8, 10.0, 17, 30, 3.0},
        {20, 2.5, 30, 30, 12.5, 18.0, 16.0, 30, 17, 10.0, 36, 8.5, 12, 5.9, 10, 12.0, 21, 37, 3.0},
        {24, 3.0, 36, 36, 15.0, 21.5, 19.0, 36, 19, 12.0, 39, 14.0, 14, 10.3, 12, 15.0, 25, 44, 4.0},
    };
    return table;
}

const Metric* metricOf(const std::string& size) {
    for (const Metric& row : metric()) {
        if (size == "M" + number(row.d)) {
            return &row;
        }
    }
    return nullptr;
}

struct Key {
    double width, height;
};
const std::vector<Key>& keys() {
    static const std::vector<Key> table = {{4, 4},  {5, 5},  {6, 6},   {8, 7},   {10, 8},
                                           {12, 8}, {14, 9}, {16, 10}, {18, 11}, {20, 12}};
    return table;
}

// Retaining rings: the shaft or bore they are for, their thickness, the
// diameter they spring to and how wide the ring is.
struct Circlip {
    double nominal, thickness, free, width, lug, hole;  // lug: its radial size; hole: for the pliers
};
const std::vector<Circlip>& circlips(bool internal) {
    static const std::vector<Circlip> shaft = {
        {10, 1.0, 9.3, 1.8, 3.3, 1.5},  {12, 1.0, 11.0, 1.8, 3.3, 1.7}, {15, 1.0, 13.8, 2.2, 3.6, 1.7},
        {17, 1.0, 15.7, 2.3, 3.8, 1.7}, {20, 1.2, 18.5, 2.6, 4.0, 2.0}, {25, 1.2, 23.2, 3.0, 4.4, 2.0},
        {30, 1.5, 27.9, 3.5, 5.0, 2.0}, {35, 1.5, 32.2, 3.9, 5.6, 2.5}, {40, 1.75, 36.5, 4.4, 6.0, 2.5},
        {50, 2.0, 45.8, 5.1, 6.9, 2.5}};
    static const std::vector<Circlip> bore = {
        {10, 1.0, 10.8, 1.4, 3.2, 1.2}, {12, 1.0, 13.0, 1.7, 3.4, 1.5}, {15, 1.0, 16.2, 2.0, 3.7, 1.7},
        {17, 1.0, 18.3, 2.1, 3.9, 1.7}, {20, 1.0, 21.5, 2.3, 4.2, 2.0}, {25, 1.2, 26.9, 2.7, 4.5, 2.0},
        {30, 1.2, 32.1, 3.0, 4.8, 2.0}, {35, 1.5, 37.8, 3.4, 5.4, 2.5}, {40, 1.75, 43.5, 3.9, 5.8, 2.5},
        {50, 2.0, 54.2, 4.6, 6.5, 2.5}};
    return internal ? bore : shaft;
}

struct Bearing {
    const char* name;
    double bore, outer, width;
    double ball;  // ball diameter and how many there are, as bearing makers list them
    int balls;
};
const std::vector<Bearing>& bearings() {
    static const std::vector<Bearing> table = {
        {"625", 5, 16, 5, 3.175, 6},     {"626", 6, 19, 6, 3.175, 8},     {"608", 8, 22, 7, 3.969, 7},
        {"6000", 10, 26, 8, 4.762, 7},   {"6001", 12, 28, 8, 4.762, 8},   {"6002", 15, 32, 9, 4.762, 9},
        {"6003", 17, 35, 10, 4.762, 10}, {"6004", 20, 42, 12, 6.35, 9},   {"6005", 25, 47, 12, 6.35, 10},
        {"6006", 30, 55, 13, 7.144, 11}, {"6200", 10, 30, 9, 5.556, 7},   {"6201", 12, 32, 10, 5.953, 7},
        {"6202", 15, 35, 11, 5.953, 8},  {"6203", 17, 40, 12, 6.747, 8},  {"6204", 20, 47, 14, 7.938, 8},
        {"6205", 25, 52, 15, 7.938, 9},  {"6206", 30, 62, 16, 9.525, 9}};
    return table;
}

// More that hangs on a metric size, by nominal diameter.
struct Button { double head, height, socket, depth; };          // ISO 7380-1
const std::map<double, Button>& buttons() {
    static const std::map<double, Button> table = {
        {3, {5.7, 1.65, 2, 1.04}},  {4, {7.6, 2.2, 2.5, 1.3}},   {5, {9.5, 2.75, 3, 1.56}},
        {6, {10.5, 3.3, 4, 2.08}},  {8, {14, 4.4, 5, 2.6}},      {10, {17.5, 5.5, 6, 3.12}},
        {12, {21, 6.6, 8, 4.16}},   {16, {28, 8.8, 10, 5.2}}};
    return table;
}
struct Cheese { double head, height, slot, depth; };            // ISO 1207, DIN 84
const std::map<double, Cheese>& cheeses() {
    static const std::map<double, Cheese> table = {
        {3, {5.5, 2.0, 0.8, 0.85}}, {4, {7, 2.6, 1.2, 1.1}}, {5, {8.5, 3.3, 1.2, 1.3}},
        {6, {10, 3.9, 1.6, 1.6}},   {8, {13, 5.0, 2.0, 2.0}}, {10, {16, 6.0, 2.5, 2.4}}};
    return table;
}
struct Sunk { double head, depth; };                            // ISO 10642: the sharp-edged head
const std::map<double, Sunk>& sunkIso() {
    static const std::map<double, Sunk> table = {
        {3, {6.72, 1.1}},  {4, {8.96, 1.4}},   {5, {11.2, 1.75}}, {6, {13.44, 2.2}}, {8, {17.92, 2.9}},
        {10, {22.4, 3.5}}, {12, {26.88, 4.3}}, {14, {30.8, 4.5}}, {16, {33.6, 4.8}}, {20, {40.32, 5.6}}};
    return table;
}
struct Flat { double bore, outer, height; };
const std::map<double, Flat>& largeWashers() {                  // ISO 7093, DIN 9021
    static const std::map<double, Flat> table = {
        {3, {3.2, 9, 0.8}},   {4, {4.3, 12, 1.0}},  {5, {5.3, 15, 1.2}}, {6, {6.4, 18, 1.6}},
        {8, {8.4, 24, 2.0}},  {10, {10.5, 30, 2.5}}, {12, {13, 37, 3.0}}, {14, {15, 44, 3.0}},
        {16, {17, 50, 3.0}},  {20, {21, 60, 4.0}},  {24, {25, 72, 5.0}}};
    return table;
}
const std::map<double, Flat>& springWashers() {                 // DIN 127 B
    static const std::map<double, Flat> table = {
        {3, {3.1, 6.2, 0.8}},   {4, {4.1, 7.6, 0.9}},    {5, {5.1, 9.2, 1.2}},   {6, {6.1, 11.8, 1.6}},
        {8, {8.1, 14.8, 2.0}},  {10, {10.2, 18.1, 2.2}}, {12, {12.2, 21.1, 2.5}}, {14, {14.2, 24.1, 3.0}},
        {16, {16.2, 27.4, 3.5}}, {20, {20.2, 33.6, 4.0}}, {24, {24.5, 40.0, 5.0}}};
    return table;
}
const std::map<double, double>& thinNuts() {                    // ISO 4035, DIN 439
    static const std::map<double, double> table = {{3, 1.8}, {4, 2.2}, {5, 2.7}, {6, 3.2}, {8, 4},  {10, 5},
                                                   {12, 6},  {14, 7},  {16, 8},  {20, 10}, {24, 12}};
    return table;
}
const std::map<double, double>& lockNuts(bool iso) {            // ISO 7040, DIN 985
    static const std::map<double, double> high = {{3, 4.5},   {4, 6},     {5, 6.8},  {6, 8},     {8, 9.5}, {10, 11.9},
                                                  {12, 14.9}, {14, 17.0}, {16, 19.1}, {20, 22.8}, {24, 27.1}};
    static const std::map<double, double> low = {{3, 4},   {4, 5},   {5, 5},   {6, 6},   {8, 8},  {10, 10},
                                                 {12, 12}, {14, 14}, {16, 16}, {20, 20}, {24, 24}};
    return iso ? high : low;
}
const std::map<double, double>& conePoints() {                  // ISO 4027: the flat left at the tip
    static const std::map<double, double> table = {{3, 0},  {4, 0},  {5, 0},  {6, 1.5}, {8, 2},  {10, 2.5},
                                                   {12, 3}, {14, 4}, {16, 4}, {20, 5},  {24, 6}};
    return table;
}
const std::map<double, double>& shortestBolt() {                // ISO 4014: below this they are threaded to the head
    static const std::map<double, double> table = {{3, 20},  {4, 25},  {5, 25},  {6, 30},  {8, 40}, {10, 45},
                                                   {12, 50}, {14, 60}, {16, 65}, {20, 80}, {24, 90}};
    return table;
}

// Insert bearings and the housings they sit in, by bore code (204 is 20 mm).
struct Unit {
    const char* name;
    double d, D, B, S, C;                             // UC insert: bore, sphere, inner ring width, raceway from its end, outer ring width
    double pH, pL, pJ, pA, pN, pN1, pH1, pH2;         // UCP
    double fL, fJ, fN, fA1, fA, fA2;                  // UCF
    double lH, lL, lJ, lN, lA1;                       // UCFL (A, A2 as UCF)
    double tA, tA1, tA2, tH, tH1, tL, tL1, tL2, tL3, tN, tN1, tN2;  // UCT
};
const std::vector<Unit>& units() {
    static const std::vector<Unit> table = {
        {"204", 20, 47, 31.0, 12.7, 17, 33.3, 127, 95, 38, 13, 19, 14, 65,  86, 64, 12, 11, 25.5, 15,
         113, 60, 90, 12, 11,  32, 12, 21, 89, 76, 94, 61, 10, 51, 19, 16, 32},
        {"205", 25, 52, 34.1, 14.3, 17, 36.5, 140, 105, 38, 13, 19, 15, 71,  95, 70, 12, 13, 27, 16,
         130, 68, 99, 16, 13,  32, 12, 24, 89, 76, 97, 62, 10, 51, 19, 16, 32},
        {"206", 30, 62, 38.1, 15.9, 19, 42.9, 165, 121, 48, 17, 20, 17, 84,  108, 83, 12, 13, 31, 18,
         148, 80, 117, 16, 13,  37, 12, 28, 102, 89, 113, 70, 10, 57, 22, 16, 37},
        {"207", 35, 72, 42.9, 17.5, 20, 47.6, 167, 127, 48, 17, 20, 18, 93,  117, 92, 14, 15, 34, 19,
         161, 90, 130, 16, 14,  37, 12, 30, 102, 89, 129, 78, 13, 64, 22, 16, 37},
        {"208", 40, 80, 49.2, 19.0, 21, 49.2, 184, 137, 54, 17, 20, 18, 98,  130, 102, 16, 15, 36, 21,
         175, 100, 144, 16, 14,  49, 16, 33, 114, 102, 144, 88, 16, 83, 29, 19, 49},
        {"209", 45, 85, 49.2, 19.0, 22, 54.0, 190, 146, 54, 17, 20, 20, 106,  137, 105, 16, 16, 38, 22,
         188, 108, 148, 19, 15,  49, 16, 35, 117, 102, 144, 87, 16, 83, 29, 19, 49},
        {"210", 50, 90, 51.6, 19.0, 23, 57.2, 206, 159, 60, 20, 23, 21, 114,  143, 111, 16, 16, 40, 22,
         197, 115, 157, 19, 15,  49, 16, 37, 117, 102, 149, 90, 16, 86, 29, 19, 49},
    };
    return table;
}

// Rolled sections: height, width, web, flange, root radius.
struct Section { const char* name; double h, b, tw, tf, r, toe = 0.0; };
const std::vector<Section>& sections(ToolboxKind kind) {
    static const std::vector<Section> ipe = {
        {"80", 80, 46, 3.8, 5.2, 5},     {"100", 100, 55, 4.1, 5.7, 7},   {"120", 120, 64, 4.4, 6.3, 7},
        {"140", 140, 73, 4.7, 6.9, 7},   {"160", 160, 82, 5.0, 7.4, 9},   {"180", 180, 91, 5.3, 8.0, 9},
        {"200", 200, 100, 5.6, 8.5, 12}, {"220", 220, 110, 5.9, 9.2, 12}, {"240", 240, 120, 6.2, 9.8, 15},
        {"270", 270, 135, 6.6, 10.2, 15}, {"300", 300, 150, 7.1, 10.7, 15}, {"330", 330, 160, 7.5, 11.5, 18},
        {"360", 360, 170, 8.0, 12.7, 18}, {"400", 400, 180, 8.6, 13.5, 21}, {"450", 450, 190, 9.4, 14.6, 21},
        {"500", 500, 200, 10.2, 16, 21},  {"550", 550, 210, 11.1, 17.2, 24}, {"600", 600, 220, 12, 19, 24}};
    static const std::vector<Section> hea = {
        {"100", 96, 100, 5, 8, 12},      {"120", 114, 120, 5, 8, 12},     {"140", 133, 140, 5.5, 8.5, 12},
        {"160", 152, 160, 6, 9, 15},     {"180", 171, 180, 6, 9.5, 15},   {"200", 190, 200, 6.5, 10, 18},
        {"220", 210, 220, 7, 11, 18},    {"240", 230, 240, 7.5, 12, 21},  {"260", 250, 260, 7.5, 12.5, 24},
        {"280", 270, 280, 8, 13, 24},    {"300", 290, 300, 8.5, 14, 27},  {"320", 310, 300, 9, 15.5, 27},
        {"340", 330, 300, 9.5, 16.5, 27}, {"360", 350, 300, 10, 17.5, 27}, {"400", 390, 300, 11, 19, 27},
        {"450", 440, 300, 11.5, 21, 27}, {"500", 490, 300, 12, 23, 27},   {"550", 540, 300, 12.5, 24, 27},
        {"600", 590, 300, 13, 25, 27}};
    static const std::vector<Section> heb = {
        {"100", 100, 100, 6, 10, 12},    {"120", 120, 120, 6.5, 11, 12},  {"140", 140, 140, 7, 12, 12},
        {"160", 160, 160, 8, 13, 15},    {"180", 180, 180, 8.5, 14, 15},  {"200", 200, 200, 9, 15, 18},
        {"220", 220, 220, 9.5, 16, 18},  {"240", 240, 240, 10, 17, 21},   {"260", 260, 260, 10, 17.5, 24},
        {"280", 280, 280, 10.5, 18, 24}, {"300", 300, 300, 11, 19, 27},  {"320", 320, 300, 11.5, 20.5, 27},
        {"340", 340, 300, 12, 21.5, 27}, {"360", 360, 300, 12.5, 22.5, 27}, {"400", 400, 300, 13.5, 24, 27},
        {"450", 450, 300, 14, 26, 27},   {"500", 500, 300, 14.5, 28, 27}, {"550", 550, 300, 15, 29, 27},
        {"600", 600, 300, 15.5, 30, 27}};
    // Taper flange I-beams: the flange is 'tf' thick a quarter of the width in from its edge and
    // slopes 14 %; 'toe' rounds its edge.
    static const std::vector<Section> ipn = {
        {"80", 80, 42, 3.9, 5.9, 3.9, 2.3},       {"100", 100, 50, 4.5, 6.8, 4.5, 2.7},    {"120", 120, 58, 5.1, 7.7, 5.1, 3.1},
        {"140", 140, 66, 5.7, 8.6, 5.7, 3.4},     {"160", 160, 74, 6.3, 9.5, 6.3, 3.8},    {"180", 180, 82, 6.9, 10.4, 6.9, 4.1},
        {"200", 200, 90, 7.5, 11.3, 7.5, 4.5},    {"220", 220, 98, 8.1, 12.2, 8.1, 4.9},   {"240", 240, 106, 8.7, 13.1, 8.7, 5.2},
        {"260", 260, 113, 9.4, 14.1, 9.4, 5.6},   {"280", 280, 119, 10.1, 15.2, 10.1, 6.1}, {"300", 300, 125, 10.8, 16.2, 10.8, 6.5},
        {"320", 320, 131, 11.5, 17.3, 11.5, 6.9}, {"340", 340, 137, 12.2, 18.3, 12.2, 7.3}, {"360", 360, 143, 13, 19.5, 13, 7.8},
        {"380", 380, 149, 13.7, 20.5, 13.7, 8.2}, {"400", 400, 155, 14.4, 21.6, 14.4, 8.6}};
    static const std::vector<Section> hem = {
        {"100", 120, 106, 12, 20, 12},   {"120", 140, 126, 12.5, 21, 12}, {"140", 160, 146, 13, 22, 12},
        {"160", 180, 166, 14, 23, 15},   {"180", 200, 186, 14.5, 24, 15}, {"200", 220, 206, 15, 25, 18},
        {"220", 240, 226, 15.5, 26, 18}, {"240", 270, 248, 18, 32, 21},   {"260", 290, 268, 18, 32.5, 24},
        {"280", 310, 288, 18.5, 33, 24}, {"300", 340, 310, 21, 39, 27}};
    static const std::vector<Section> upe = {
        {"80", 80, 50, 4, 7, 10},        {"100", 100, 55, 4.5, 7.5, 10},  {"120", 120, 60, 5, 8, 12},
        {"140", 140, 65, 5, 9, 12},      {"160", 160, 70, 5.5, 9.5, 12},  {"180", 180, 75, 5.5, 10.5, 12},
        {"200", 200, 80, 6, 11, 13},     {"220", 220, 85, 6.5, 12, 13},   {"240", 240, 90, 7, 12.5, 15},
        {"270", 270, 95, 7.5, 13.5, 15}, {"300", 300, 100, 9.5, 15, 15},  {"330", 330, 105, 11, 16, 18},
        {"360", 360, 110, 12, 17, 18},   {"400", 400, 115, 13.5, 18, 18}};
    // Taper flange channels: the flange is 'tf' thick half way out and
    // slopes 8 %; 'toe' rounds its edge.
    static const std::vector<Section> upn = {
        {"50", 50, 38, 5, 7, 7, 3.5},         {"65", 65, 42, 5.5, 7.5, 7.5, 4},     {"80", 80, 45, 6, 8, 8, 4},
        {"100", 100, 50, 6, 8.5, 8.5, 4.5},   {"120", 120, 55, 7, 9, 9, 4.5},       {"140", 140, 60, 7, 10, 10, 5},
        {"160", 160, 65, 7.5, 10.5, 10.5, 5.5}, {"180", 180, 70, 8, 11, 11, 5.5},   {"200", 200, 75, 8.5, 11.5, 11.5, 6},
        {"220", 220, 80, 9, 12.5, 12.5, 6.5}, {"240", 240, 85, 9.5, 13, 13, 6.5}};
    // Unequal angles: h the long leg, b the short one, tw the thickness, r the root radius.
    static const std::vector<Section> unequal = {
        {"30 x 20 x 3", 30, 20, 3, 3, 4},     {"40 x 20 x 4", 40, 20, 4, 4, 4},     {"40 x 25 x 4", 40, 25, 4, 4, 4},
        {"45 x 30 x 4", 45, 30, 4, 4, 4.5},   {"50 x 30 x 5", 50, 30, 5, 5, 5},     {"60 x 30 x 5", 60, 30, 5, 5, 6},
        {"60 x 40 x 5", 60, 40, 5, 5, 6},     {"60 x 40 x 6", 60, 40, 6, 6, 6},     {"65 x 50 x 5", 65, 50, 5, 5, 6},
        {"70 x 50 x 6", 70, 50, 6, 6, 7},     {"75 x 50 x 6", 75, 50, 6, 6, 7},     {"80 x 40 x 6", 80, 40, 6, 6, 7},
        {"80 x 60 x 7", 80, 60, 7, 7, 8},     {"100 x 50 x 6", 100, 50, 6, 6, 8},   {"100 x 50 x 8", 100, 50, 8, 8, 8},
        {"100 x 65 x 7", 100, 65, 7, 7, 10},  {"100 x 75 x 8", 100, 75, 8, 8, 10},  {"120 x 80 x 8", 120, 80, 8, 8, 11},
        {"150 x 100 x 10", 150, 100, 10, 10, 12}};
    // Equal angles: h and b the leg, tw the thickness, r the root radius.
    static const std::vector<Section> angles = {
        {"20 x 3", 20, 20, 3, 3, 3.5},   {"25 x 3", 25, 25, 3, 3, 3.5},   {"30 x 3", 30, 30, 3, 3, 5},
        {"40 x 4", 40, 40, 4, 4, 6},     {"50 x 5", 50, 50, 5, 5, 7},     {"60 x 6", 60, 60, 6, 6, 8},
        {"70 x 7", 70, 70, 7, 7, 9},     {"80 x 8", 80, 80, 8, 8, 10},    {"90 x 9", 90, 90, 9, 9, 11},     {"100 x 10", 100, 100, 10, 10, 12},
        {"120 x 12", 120, 120, 12, 12, 13}, {"150 x 15", 150, 150, 15, 15, 16}};
    switch (kind) {
        case ToolboxKind::IBeam:     return ipe;
        case ToolboxKind::WideBeamA: return hea;
        case ToolboxKind::WideBeamB: return heb;
        case ToolboxKind::WideBeamM: return hem;
        case ToolboxKind::IBeamN:    return ipn;
        case ToolboxKind::Channel:   return upe;
        case ToolboxKind::ChannelN:  return upn;
        case ToolboxKind::UnequalAngle: return unequal;
        default:                     return angles;
    }
}

// Cold-formed Z and C: the general run of heights and sheets; a maker's own differ by a few millimetres.
struct Cold { std::string name; ColdDimensions d; };
const std::vector<Cold>& colds() {
    static const std::vector<Cold> all = [] {
        std::vector<Cold> out;
        for (const auto& [h, b, c, sheets] : std::vector<std::tuple<double, double, double, std::vector<double>>>{{100, 50, 15, {1.5, 2.0}}, {120, 50, 18, {1.5, 2.0}}, {150, 60, 20, {1.5, 2.0, 2.5}},
                 {175, 65, 20, {1.5, 2.0, 2.5}}, {200, 70, 20, {1.5, 2.0, 2.5, 3.0}}, {225, 75, 20, {2.0, 2.5, 3.0}}, {250, 75, 25, {2.0, 2.5, 3.0}}, {300, 85, 25, {2.0, 2.5, 3.0}}, {350, 90, 30, {2.5, 3.0}}})
            for (const double t : sheets) out.push_back({number(h) + " x " + number(t), {h, b, c, t, 3.0}});
        return out;
    }();
    return all;
}

// Hollow sections: outside sizes and wall; for a round tube, b is unused.
struct Hollow { double h, b, t; };
const std::vector<Hollow>& hollows(ToolboxKind kind) {
    // EN 10219-2 (cold formed): the usual range of the stockists.
    static const std::vector<Hollow> square = {
        {20, 20, 2}, {20, 20, 2.5}, {25, 25, 2}, {25, 25, 2.5}, {25, 25, 3}, {30, 30, 2},
        {30, 30, 2.5}, {30, 30, 3}, {40, 40, 2}, {40, 40, 2.5}, {40, 40, 3}, {40, 40, 4},
        {50, 50, 2}, {50, 50, 2.5}, {50, 50, 3}, {50, 50, 4}, {50, 50, 5}, {60, 60, 2.5},
        {60, 60, 3}, {60, 60, 4}, {60, 60, 5}, {60, 60, 6}, {70, 70, 3}, {70, 70, 4},
        {70, 70, 5}, {80, 80, 3}, {80, 80, 4}, {80, 80, 5}, {80, 80, 6}, {90, 90, 4},
        {90, 90, 5}, {90, 90, 6}, {100, 100, 3}, {100, 100, 4}, {100, 100, 5}, {100, 100, 6},
        {100, 100, 8}, {100, 100, 10}, {120, 120, 4}, {120, 120, 5}, {120, 120, 6}, {120, 120, 8},
        {120, 120, 10}, {140, 140, 5}, {140, 140, 6}, {140, 140, 8}, {140, 140, 10}, {150, 150, 5},
        {150, 150, 6}, {150, 150, 8}, {150, 150, 10}, {160, 160, 5}, {160, 160, 6}, {160, 160, 8},
        {160, 160, 10}, {180, 180, 6}, {180, 180, 8}, {180, 180, 10}, {200, 200, 6}, {200, 200, 8},
        {200, 200, 10}, {200, 200, 12.5}, {250, 250, 8}, {250, 250, 10}, {250, 250, 12.5}, {300, 300, 8},
        {300, 300, 10}, {300, 300, 12.5}};
    static const std::vector<Hollow> rect = {
        {30, 20, 2}, {40, 20, 2}, {40, 20, 3}, {40, 30, 2}, {40, 30, 3}, {50, 25, 2},
        {50, 25, 3}, {50, 30, 2}, {50, 30, 3}, {50, 30, 4}, {60, 30, 3}, {60, 40, 2},
        {60, 40, 3}, {60, 40, 4}, {70, 40, 3}, {70, 40, 4}, {80, 40, 3}, {80, 40, 4},
        {80, 40, 5}, {80, 60, 3}, {80, 60, 4}, {80, 60, 5}, {90, 50, 4}, {100, 40, 4},
        {100, 50, 3}, {100, 50, 4}, {100, 50, 5}, {100, 50, 6}, {100, 60, 4}, {100, 60, 5},
        {100, 60, 6}, {100, 80, 4}, {100, 80, 5}, {120, 60, 4}, {120, 60, 5}, {120, 60, 6},
        {120, 80, 4}, {120, 80, 5}, {120, 80, 6}, {120, 80, 8}, {140, 80, 5}, {140, 80, 6},
        {150, 100, 5}, {150, 100, 6}, {150, 100, 8}, {150, 100, 10}, {160, 80, 5}, {160, 80, 6},
        {160, 80, 8}, {180, 100, 6}, {180, 100, 8}, {200, 100, 6}, {200, 100, 8}, {200, 100, 10},
        {200, 120, 6}, {200, 120, 8}, {250, 150, 8}, {250, 150, 10}, {300, 200, 8}, {300, 200, 10}};
    static const std::vector<Hollow> round = {
        {21.3, 0, 2.6}, {26.9, 0, 2.6}, {33.7, 0, 3.2}, {42.4, 0, 3.2}, {48.3, 0, 3.2}, {48.3, 0, 4},
        {60.3, 0, 3.6}, {60.3, 0, 4}, {76.1, 0, 3.6}, {76.1, 0, 4}, {88.9, 0, 4}, {88.9, 0, 5},
        {101.6, 0, 4}, {101.6, 0, 5}, {114.3, 0, 4.5}, {114.3, 0, 5}, {114.3, 0, 6.3}, {139.7, 0, 5},
        {139.7, 0, 6.3}, {168.3, 0, 5}, {168.3, 0, 6.3}, {168.3, 0, 8}, {193.7, 0, 6.3}, {219.1, 0, 6.3},
        {219.1, 0, 8}, {273, 0, 8}, {323.9, 0, 8}};
    // EN 10210-2 (hot finished): the stockists' range, walls of the hot series.
    static const std::vector<Hollow> hotSquare = [] {
        std::vector<Hollow> rows;
        const std::vector<std::pair<double, std::vector<double>>> sizes = {
            {40, {3, 4, 5}}, {50, {3, 4, 5, 6.3}}, {60, {4, 5, 6.3, 8}}, {70, {4, 5, 6.3, 8}}, {80, {4, 5, 6.3, 8}},
            {90, {5, 6.3, 8}}, {100, {5, 6.3, 8, 10}}, {120, {5, 6.3, 8, 10, 12.5}}, {140, {6.3, 8, 10, 12.5}},
            {150, {6.3, 8, 10, 12.5, 16}}, {160, {6.3, 8, 10, 12.5, 16}}, {180, {8, 10, 12.5, 16}},
            {200, {8, 10, 12.5, 16}}, {250, {10, 12.5, 16}}, {300, {10, 12.5, 16}}};
        for (const auto& [side, walls] : sizes) {
            for (const double t : walls) rows.push_back({side, side, t});
        }
        return rows;
    }();
    static const std::vector<Hollow> hotRect = [] {
        std::vector<Hollow> rows;
        const std::vector<std::tuple<double, double, std::vector<double>>> sizes = {
            {50, 30, {3, 4}}, {60, 40, {4, 5}}, {80, 40, {4, 5}}, {100, 50, {4, 5, 6.3}}, {100, 60, {5, 6.3}},
            {120, 60, {5, 6.3}}, {120, 80, {5, 6.3, 8}}, {150, 100, {5, 6.3, 8, 10}}, {160, 80, {5, 6.3, 8}},
            {200, 100, {6.3, 8, 10, 12.5}}, {200, 120, {6.3, 8, 10}}, {250, 150, {8, 10, 12.5, 16}},
            {300, 200, {8, 10, 12.5, 16}}};
        for (const auto& [h, b, walls] : sizes) {
            for (const double t : walls) rows.push_back({h, b, t});
        }
        return rows;
    }();
    // EN 10058 flat bars: width x thickness.
    static const std::vector<Hollow> flat = [] {
        std::vector<Hollow> rows;
        for (const double w : {20, 25, 30, 35, 40, 45, 50, 60, 70, 80, 90, 100, 120, 140, 150, 160, 180, 200}) {
            for (const double t : {3, 4, 5, 6, 8, 10, 12, 15, 20, 25, 30}) {
                if (t <= w / 2.0) rows.push_back({w, t, 0.0});
            }
        }
        return rows;
    }();
    switch (kind) {
        case ToolboxKind::SquareTube:    return square;
        case ToolboxKind::RectTube:      return rect;
        case ToolboxKind::HotSquareTube: return hotSquare;
        case ToolboxKind::HotRectTube:   return hotRect;
        case ToolboxKind::FlatBar:       return flat;
        default:                         return round;
    }
}
std::string hollowName(ToolboxKind kind, const Hollow& each) {
    if (kind == ToolboxKind::FlatBar) return number(each.h) + " x " + number(each.b);
    return kind == ToolboxKind::RoundTube ? number(each.h) + " x " + number(each.t)
                                          : number(each.h) + " x " + number(each.b) + " x " + number(each.t);
}

// Motors, as they mount: a square flange with four holes on a square of
// 'spacing', a pilot that centres the motor and the shaft, all measured
// from the mounting face. The body lengths and what each can do.
struct Motor {
    const char* name;
    double flange, spacing, hole;      // hole: its diameter
    double pilot, pilotHeight;
    double shaft, shaftLength;
    double plate;                      // thickness of the flange
    struct Length { double body, torque, speed, power, inertia; };  // inertia of the rotor, kg·cm2
    std::vector<Length> lengths;
};
const std::vector<Motor>& motors(ToolboxKind kind) {
    // NEMA ICS 16: the flange, hole square and pilot are the standard; the
    // lengths and holding torques are the usual ones of two-phase motors.
    static const std::vector<Motor> steppers = {
        {"NEMA 17", 42.3, 31.0, 3.0, 22.0, 2.0, 5.0, 24.0, 4.5,
         {{34, 0.28, 0, 0, 0.034}, {40, 0.45, 0, 0, 0.054}, {48, 0.59, 0, 0, 0.068}, {60, 0.8, 0, 0, 0.11}}},
        {"NEMA 23", 56.4, 47.14, 5.0, 38.1, 1.6, 6.35, 21.0, 5.0,
         {{41, 0.6, 0, 0, 0.12}, {56, 1.26, 0, 0, 0.3}, {76, 1.9, 0, 0, 0.48}, {112, 3.0, 0, 0, 0.8}}},
        {"NEMA 34", 86.0, 69.6, 6.5, 73.0, 1.6, 14.0, 37.0, 10.0,
         {{66, 3.4, 0, 0, 1.0}, {80, 4.5, 0, 0, 1.4}, {98, 6.0, 0, 0, 2.0}, {118, 8.5, 0, 0, 2.7}, {150, 12.0, 0, 0, 4.0}}},
    };
    // AC servo motors with the square flanges most makers share: the hole
    // circle 46, 70, 90 mm becomes the square the holes stand on.
    static const std::vector<Motor> servos = {
        {"40 - 100 W", 40, 46.0 / 1.41421356237, 4.5, 30, 3, 8, 25, 5, {{68, 0.32, 3000, 100, 0.048}}},
        {"60 - 200 W", 60, 70.0 / 1.41421356237, 5.5, 50, 3, 14, 30, 6.5, {{72, 0.64, 3000, 200, 0.14}}},
        {"60 - 400 W", 60, 70.0 / 1.41421356237, 5.5, 50, 3, 14, 30, 6.5, {{89, 1.27, 3000, 400, 0.27}}},
        {"80 - 750 W", 80, 90.0 / 1.41421356237, 6.5, 70, 3, 19, 35, 8, {{91, 2.39, 3000, 750, 0.96}}},
        {"80 - 1000 W", 80, 90.0 / 1.41421356237, 6.5, 70, 3, 19, 35, 8, {{104, 3.18, 3000, 1000, 1.26}}},
    };
    return kind == ToolboxKind::StepperMotor ? steppers : servos;
}
const Motor* motorOf(ToolboxKind kind, const std::string& size) {
    for (const Motor& each : motors(kind)) {
        if (size == each.name) {
            return &each;
        }
    }
    return nullptr;
}
const Motor::Length* motorLength(ToolboxKind kind, const Motor& motor, double length) {
    if (kind == ToolboxKind::ServoMotor) {
        return &motor.lengths.front();  // a servo's size says its length
    }
    for (const Motor::Length& each : motor.lengths) {
        if (std::abs(each.body - length) < 1e-9) {
            return &each;
        }
    }
    return nullptr;
}

// Planetary gearboxes in line with the motor, with a round output flange:
// the four frames most makers share. Per frame the output (shaft, centring,
// circle of the four threads), the housing and its length for one and two
// stages, and the torque allowed at the output for every ratio.
struct Gearbox {
    double frame;                          // housing diameter, mm
    double shaft, shaftLength, centring, circle, thread;
    double length1, length2;               // housing, one and two stages
    double torque[6];                      // one stage: i = 3, 4, 5, 7, 8, 10
    double torque2;                        // two stages, every ratio
};
const std::vector<Gearbox>& gearboxes() {
    static const std::vector<Gearbox> table = {
        {40, 10, 26, 26, 34, 4, 39, 52, {11, 15, 14, 8.5, 6, 5}, 20},
        {60, 14, 35, 40, 52, 5, 47, 59.5, {28, 38, 40, 25, 18, 15}, 44},
        {80, 20, 40, 60, 70, 6, 60, 77.5, {85, 115, 110, 65, 50, 38}, 120},
        {120, 25, 55, 80, 100, 10, 74, 101.5, {115, 155, 195, 135, 120, 95}, 240},
    };
    return table;
}
const std::vector<int>& gearRatios() {
    static const std::vector<int> ratios = {3, 4, 5, 7, 8, 10, 12, 16, 20, 25, 40, 50, 100};
    return ratios;
}
std::string gearboxName(const Gearbox& box, int ratio) {
    return number(box.frame) + " - i " + std::to_string(ratio);
}
// The gearbox and ratio a size names; false when it names none.
bool gearboxOf(const std::string& size, const Gearbox*& box, int& ratio) {
    for (const Gearbox& each : gearboxes()) {
        for (const int i : gearRatios()) {
            if (size == gearboxName(each, i)) {
                box = &each;
                ratio = i;
                return true;
            }
        }
    }
    return false;
}

const std::vector<double>& pinDiameters() {
    static const std::vector<double> table = {2, 3, 4, 5, 6, 8, 10, 12, 16, 20};
    return table;
}

const std::vector<double>& lengths() {
    static const std::vector<double> table = {4,  5,  6,  8,  10, 12, 16, 20,  25,  30,  35,  40, 45,
                                              50, 55, 60, 70, 80, 90, 100, 110, 120, 130, 140, 150};
    return table;
}

// --- drawing the parts -------------------------------------------------

Sketch on(SketchPlane plane, double offset = 0.0) {
    Sketch sketch;
    sketch.plane = plane;
    sketch.offset = offset;
    return sketch;
}

void polygon(Sketch& sketch, const std::vector<Point2>& points) {
    for (std::size_t i = 0; i < points.size(); ++i) {
        sketch.lines.push_back({points[i], points[(i + 1) % points.size()]});
    }
}

// A closed outline through the points, the corners with a radius rounded.
void rounded(Sketch& sketch, const std::vector<Point2>& points, const std::vector<double>& radii) {
    const std::size_t count = points.size();
    std::vector<Point2> leave(count), arrive(count);  // where the outline leaves and reaches each corner
    for (std::size_t i = 0; i < count; ++i) {
        const Point2& p = points[i];
        const Point2& before = points[(i + count - 1) % count];
        const Point2& after = points[(i + 1) % count];
        const double radius = i < radii.size() ? radii[i] : 0.0;
        leave[i] = arrive[i] = p;
        if (radius <= 0.0) {
            continue;
        }
        const double lu = std::hypot(before.x - p.x, before.y - p.y), lv = std::hypot(after.x - p.x, after.y - p.y);
        const Point2 u = {(before.x - p.x) / lu, (before.y - p.y) / lu};
        const Point2 v = {(after.x - p.x) / lv, (after.y - p.y) / lv};
        const double angle = std::acos(std::clamp(u.x * v.x + u.y * v.y, -1.0, 1.0));
        const double run = radius / std::tan(angle / 2.0);
        const double out = radius / std::sin(angle / 2.0);
        const double sum = std::hypot(u.x + v.x, u.y + v.y);
        const Point2 centre = {p.x + (u.x + v.x) / sum * out, p.y + (u.y + v.y) / sum * out};
        arrive[i] = {p.x + u.x * run, p.y + u.y * run};
        leave[i] = {p.x + v.x * run, p.y + v.y * run};
        // An arc of a sketch runs counter-clockwise from its first end.
        const double turn = (arrive[i].x - centre.x) * (leave[i].y - centre.y) -
                            (arrive[i].y - centre.y) * (leave[i].x - centre.x);
        if (turn > 0.0) {
            sketch.arcs.push_back({centre, arrive[i], leave[i]});
        } else {
            sketch.arcs.push_back({centre, leave[i], arrive[i]});
        }
    }
    for (std::size_t i = 0; i < count; ++i) {
        sketch.lines.push_back({leave[i], arrive[(i + 1) % count]});
    }
}

// A hexagon 'flats' wide across its flats, centred on the origin.
void hexagon(Sketch& sketch, double flats) {
    std::vector<Point2> corners;
    const double radius = flats / std::sqrt(3.0);
    for (int i = 0; i < 6; ++i) {
        const double angle = kPi / 3.0 * i;
        corners.push_back({radius * std::cos(angle), radius * std::sin(angle)});
    }
    polygon(sketch, corners);
}

FeatureId addSketch(Document& part, Sketch sketch) {
    Feature feature;
    feature.type = FeatureType::Sketch;
    feature.sketch = std::move(sketch);
    return part.addFeature(std::move(feature));
}

FeatureId addFeature(Document& part, FeatureType type, FeatureId sketch, std::map<std::string, double> params) {
    Feature feature;
    feature.type = type;
    feature.sketches = {sketch};
    feature.params = std::move(params);
    return part.addFeature(std::move(feature));
}

FeatureId extrude(Document& part, Sketch sketch, double depth, bool bothWays = false) {
    std::map<std::string, double> params = {{"depth", depth}};
    if (bothWays) {
        params["symmetric"] = 1.0;
    }
    return addFeature(part, FeatureType::Extrude, addSketch(part, std::move(sketch)), std::move(params));
}

void cutThrough(Document& part, Sketch sketch, double depth) {
    addFeature(part, FeatureType::Cut, addSketch(part, std::move(sketch)), {{"depth", depth}, {"through", 1.0}});
}

// Turns a half section drawn on the Front plane about the Y axis.
FeatureId turn(Document& part, Sketch sketch, bool removes = false) {
    std::map<std::string, double> params = {
        {"angle", 360.0}, {"axisX", 0.0}, {"axisY", 0.0}, {"axisDirX", 0.0}, {"axisDirY", 1.0}};
    if (removes) {
        params["cut"] = 1.0;
    }
    return addFeature(part, FeatureType::Revolve, addSketch(part, std::move(sketch)), std::move(params));
}
FeatureId turn(Document& part, const std::vector<Point2>& section, bool removes = false) {
    Sketch sketch = on(SketchPlane::Front);
    polygon(sketch, section);
    return turn(part, std::move(sketch), removes);
}

// The half section of a shank that hangs from y = 0 down to -length. 'top'
// is what comes before the shank on the way from the axis: the outline of a
// head, or just the axis.
std::vector<Point2> shank(const std::vector<Point2>& top, double diameter, double length) {
    std::vector<Point2> section = top;
    const double radius = diameter / 2.0;
    if (section.back().x > 1e-9) {
        section.push_back({radius, 0.0});  // under a head
    } else {
        section = {{0.0, 0.0}, {radius, 0.0}};
    }
    section.push_back({radius, -length});
    section.push_back({0.0, -length});
    return section;
}

// A helical thread on the shank that ends at height 'end' and is threaded
// for 'threaded' up from there, or in a bore that starts there.
void thread(Document& part, double diameter, double pitch, double end, double threaded, bool internal) {
    Sketch sketch = on(SketchPlane::Top, end);
    sketch.circles.push_back({{0.0, 0.0}, diameter / 2.0});
    std::map<std::string, double> params = {
        {"diameter", diameter}, {"pitch", pitch}, {"depth", threaded}, {"flip", 1.0}};
    if (internal) {
        params["internal"] = 1.0;
    }
    addFeature(part, FeatureType::Thread, addSketch(part, std::move(sketch)), std::move(params));
}

// A hexagon socket sunk into the face that looks up at height 'top'.
void socket(Document& part, double flats, double depth, double top) {
    Sketch sketch = on(SketchPlane::Top, top);
    hexagon(sketch, flats);
    addFeature(part, FeatureType::Cut, addSketch(part, std::move(sketch)), {{"depth", depth}});
}

// A nut: a hexagon 'height' high, bored to the tap drill size and threaded.
void nutBody(Document& part, double flats, double height, double d, double pitch) {
    Sketch body = on(SketchPlane::Top);
    hexagon(body, flats);
    extrude(part, std::move(body), height);
    Sketch bore = on(SketchPlane::Top);
    bore.circles.push_back({{0.0, 0.0}, d / 2.0 - 0.5413 * pitch});
    cutThrough(part, std::move(bore), height);
    thread(part, d, pitch, 0.0, height + pitch, true);
}

// A flat ring.
void ring(Document& part, double bore, double outer, double height) {
    Sketch sketch = on(SketchPlane::Top);
    sketch.circles.push_back({{0.0, 0.0}, outer / 2.0});
    sketch.circles.push_back({{0.0, 0.0}, bore / 2.0});
    extrude(part, std::move(sketch), height);
}

// --- ball bearings -------------------------------------------------------

// Where a bearing stands: its axis is the model's Y axis, or its Z axis at
// height 'along' on it. A point of the half section is given as (distance
// from the axis, height along the axis from the middle of the raceway).
struct Stand {
    bool alongZ = false;
    double along = 0.0;

    Sketch sketch() const { return on(alongZ ? SketchPlane::Right : SketchPlane::Front); }
    // The Right plane runs its first axis against Z: a quarter turn of the
    // section, which keeps the sense of its arcs.
    Point2 at(double radial, double axial) const {
        return alongZ ? Point2{-(axial + along), radial} : Point2{radial, axial + along};
    }
    std::map<std::string, double> about(double radial) const {
        const Point2 through = at(radial, 0.0);
        return {{"angle", 360.0}, {"axisX", through.x}, {"axisY", through.y},
                {"axisDirX", alongZ ? 1.0 : 0.0}, {"axisDirY", alongZ ? 0.0 : 1.0}};
    }
};

// A deep groove ball bearing: two rings with raceways, the balls between
// them and a cage that spaces them. The inner ring reaches from 'innerFrom'
// to 'innerTo' along the axis, the outer one is 'outerWidth' wide; with
// 'sphere' its outside is a ball, to swivel in a housing.
void bearing(Document& part, const Stand& stand, double bore, double outside, double innerFrom,
             double innerTo, double outerWidth, bool sphere) {
    const double pitch = (bore + outside) / 4.0;         // radius of the circle of ball centres
    // The balls as the makers list them where the size is in the table (an
    // insert bearing has the inside of the 62 series), else in proportion.
    const auto listed = std::find_if(bearings().begin(), bearings().end(), [&](const Bearing& each) {
        return std::abs(each.bore - bore) < 1e-9 && std::abs(each.outer - outside) < 1e-9;
    });
    const bool known = listed != bearings().end();
    const double ball = known ? listed->ball : 0.3 * (outside - bore);
    const double shoulder = 0.32 * ball;                 // how far the rings stand off the ball centres
    const double groove = 0.52 * ball;                   // raceway radius, a little more than the ball's
    const double rise = std::sqrt(groove * groove - shoulder * shoulder);
    const auto line = [&](Sketch& sketch, double r1, double a1, double r2, double a2) {
        sketch.lines.push_back({stand.at(r1, a1), stand.at(r2, a2)});
    };

    // Inner ring: its raceway is hollowed towards the axis.
    Sketch inner = stand.sketch();
    const double ri = bore / 2.0, ro = pitch - shoulder;
    line(inner, ri, innerFrom, ro, innerFrom);
    line(inner, ro, innerFrom, ro, -rise);
    inner.arcs.push_back({stand.at(pitch, 0.0), stand.at(ro, rise), stand.at(ro, -rise)});
    line(inner, ro, rise, ro, innerTo);
    line(inner, ro, innerTo, ri, innerTo);
    line(inner, ri, innerTo, ri, innerFrom);
    addFeature(part, FeatureType::Revolve, addSketch(part, std::move(inner)), stand.about(0.0));

    // Outer ring.
    Sketch outer = stand.sketch();
    const double qi = pitch + shoulder, half = outerWidth / 2.0;
    const double qo = sphere ? std::sqrt(outside * outside / 4.0 - half * half) : outside / 2.0;
    line(outer, qi, -half, qo, -half);
    if (sphere) {
        outer.arcs.push_back({stand.at(0.0, 0.0), stand.at(qo, -half), stand.at(qo, half)});
    } else {
        line(outer, qo, -half, qo, half);
    }
    line(outer, qo, half, qi, half);
    line(outer, qi, half, qi, rise);
    outer.arcs.push_back({stand.at(pitch, 0.0), stand.at(qi, -rise), stand.at(qi, rise)});
    line(outer, qi, -rise, qi, -half);
    addFeature(part, FeatureType::Revolve, addSketch(part, std::move(outer)), stand.about(0.0));

    // The cage: a thin band through the balls.
    Sketch cage = stand.sketch();
    const double band = 0.07 * ball, wide = 0.3 * ball;
    line(cage, pitch - band, -wide, pitch + band, -wide);
    line(cage, pitch + band, -wide, pitch + band, wide);
    line(cage, pitch + band, wide, pitch - band, wide);
    line(cage, pitch - band, wide, pitch - band, -wide);
    addFeature(part, FeatureType::Revolve, addSketch(part, std::move(cage)), stand.about(0.0));

    // One ball, turned about its own axis, and the rest of them round the bearing.
    Sketch round = stand.sketch();
    round.arcs.push_back({stand.at(pitch, 0.0), stand.at(pitch, -ball / 2.0), stand.at(pitch, ball / 2.0)});
    round.lines.push_back({stand.at(pitch, ball / 2.0), stand.at(pitch, -ball / 2.0)});
    const FeatureId first = addFeature(part, FeatureType::Revolve, addSketch(part, std::move(round)),
                                       stand.about(pitch));
    const int count =
        known ? listed->balls : std::max(5, static_cast<int>(std::floor(2.0 * kPi * pitch / (1.55 * ball))));
    Feature all;
    all.type = FeatureType::CircularPattern;
    all.sources = {first};
    all.params = {{"count", static_cast<double>(count)}, {"angle", 360.0},
                  {"dirX", 0.0}, {"dirY", stand.alongZ ? 0.0 : 1.0}, {"dirZ", stand.alongZ ? 1.0 : 0.0},
                  {"pointX", 0.0}, {"pointY", 0.0}, {"pointZ", 0.0}};
    part.addFeature(std::move(all));
}

// The seat of an insert bearing in a housing: a ball-shaped bore about the
// Z axis at height 'along', a hair larger than the bearing so that the two
// stay separate bodies.
void seat(Document& part, double along, double outside, double width) {
    const Stand stand{true, along};
    const double radius = outside / 2.0 + 0.05;
    const double half = std::min(width / 2.0 + 0.5, radius * 0.9);
    const double edge = std::sqrt(radius * radius - half * half);
    Sketch bore = stand.sketch();
    bore.lines.push_back({stand.at(0.0, -half), stand.at(edge, -half)});
    bore.arcs.push_back({stand.at(0.0, 0.0), stand.at(edge, -half), stand.at(edge, half)});
    bore.lines.push_back({stand.at(edge, half), stand.at(0.0, half)});
    bore.lines.push_back({stand.at(0.0, half), stand.at(0.0, -half)});
    std::map<std::string, double> params = stand.about(0.0);
    params["cut"] = 1.0;
    addFeature(part, FeatureType::Revolve, addSketch(part, std::move(bore)), std::move(params));
}

// A slot for a bolt: 'width' wide, 'length' long between its round ends'
// outsides, lying along x and centred on (x, y).
void slot(Sketch& sketch, double x, double y, double width, double length) {
    const double half = width / 2.0, reach = std::max(length / 2.0 - half, 0.01);
    sketch.lines.push_back({{x - reach, y - half}, {x + reach, y - half}});
    sketch.lines.push_back({{x + reach, y + half}, {x - reach, y + half}});
    sketch.arcs.push_back({{x + reach, y}, {x + reach, y - half}, {x + reach, y + half}});
    sketch.arcs.push_back({{x - reach, y}, {x - reach, y + half}, {x - reach, y - half}});
}

void insert(Document& part, const Unit& unit, double along) {
    bearing(part, Stand{true, along}, unit.d, unit.D, -unit.S, unit.B - unit.S, unit.C, true);
}

bool refuse(std::string* error, const std::string& reason) {
    if (error != nullptr) {
        *error = reason;
    }
    return false;
}

bool listed(const std::vector<double>& values, double value) {
    return std::any_of(values.begin(), values.end(), [&](double each) { return std::abs(each - value) < 1e-9; });
}

template <typename Row>
std::vector<std::string> sizesIn(const std::map<double, Row>& table) {
    std::vector<std::string> sizes;
    for (const auto& [d, row] : table) {
        sizes.push_back("M" + number(d));
    }
    return sizes;
}

double diameterOf(const std::string& size) { return size.size() > 1 ? std::atof(size.c_str() + 1) : 0.0; }

}  // namespace

const std::vector<ToolboxEntry>& toolboxKinds() {
    using G = ToolboxGroup;
    static const std::vector<ToolboxEntry> kinds = {
        {ToolboxKind::HexBolt, "hex_bolt", "Hexagon head screw", true, G::Screws, false},
        {ToolboxKind::HexBoltPartial, "hex_bolt_partial", "Hexagon head bolt, part thread", true, G::Screws, false},
        {ToolboxKind::SocketCapScrew, "socket_cap_screw", "Socket head cap screw", true, G::Screws, false},
        {ToolboxKind::ButtonHeadScrew, "button_head_screw", "Button head socket screw", true, G::Screws, false},
        {ToolboxKind::CountersunkScrew, "countersunk_screw", "Countersunk socket screw", true, G::Screws, false},
        {ToolboxKind::SlottedCheeseScrew, "slotted_cheese_screw", "Slotted cheese head screw", true, G::Screws, false},
        {ToolboxKind::SetScrew, "set_screw", "Set screw", true, G::Screws, false},
        {ToolboxKind::SetScrewCone, "set_screw_cone", "Set screw, cone point", true, G::Screws, false},
        {ToolboxKind::ThreadedRod, "threaded_rod", "Threaded rod", true, G::Screws, false},
        {ToolboxKind::HexNut, "hex_nut", "Hexagon nut", false, G::Nuts, false},
        {ToolboxKind::ThinNut, "thin_nut", "Thin hexagon nut", false, G::Nuts, false},
        {ToolboxKind::LockNut, "lock_nut", "Lock nut with nylon ring", false, G::Nuts, false},
        {ToolboxKind::Washer, "washer", "Plain washer", false, G::Washers, false},
        {ToolboxKind::LargeWasher, "large_washer", "Large washer", false, G::Washers, false},
        {ToolboxKind::SpringWasher, "spring_washer", "Spring washer", false, G::Washers, false},
        {ToolboxKind::ParallelPin, "parallel_pin", "Parallel pin", true, G::Pins, false},
        {ToolboxKind::ParallelKey, "parallel_key", "Parallel key", true, G::Pins, false},
        {ToolboxKind::ExternalCirclip, "external_circlip", "Retaining ring for shafts", false, G::Rings, false},
        {ToolboxKind::InternalCirclip, "internal_circlip", "Retaining ring for bores", false, G::Rings, false},
        {ToolboxKind::BallBearing, "ball_bearing", "Deep groove ball bearing", false, G::Bearings, false},
        {ToolboxKind::InsertBearing, "insert_bearing", "Insert bearing UC", false, G::Bearings, false},
        {ToolboxKind::PillowBlock, "pillow_block", "Pillow block unit UCP", false, G::Units, false},
        {ToolboxKind::FlangeUnit4, "flange_unit_4", "Square flange unit UCF", false, G::Units, false},
        {ToolboxKind::FlangeUnit2, "flange_unit_2", "Oval flange unit UCFL", false, G::Units, false},
        {ToolboxKind::TakeUpUnit, "take_up_unit", "Take-up unit UCT", false, G::Units, false},
        {ToolboxKind::IBeam, "i_beam", "I-beam IPE", false, G::Profiles, true},
        {ToolboxKind::WideBeamA, "wide_beam_a", "Wide flange beam HEA", false, G::Profiles, true},
        {ToolboxKind::WideBeamB, "wide_beam_b", "Wide flange beam HEB", false, G::Profiles, true},
        {ToolboxKind::WideBeamM, "wide_beam_m", "Wide flange beam HEM", false, G::Profiles, true},
        {ToolboxKind::IBeamN, "i_beam_n", "I-beam IPN", false, G::Profiles, true},
        {ToolboxKind::Channel, "channel", "Channel UPE", false, G::Profiles, true},
        {ToolboxKind::ChannelN, "channel_n", "Channel UPN", false, G::Profiles, true},
        {ToolboxKind::ZPurlin, "z_purlin", "Purlin Z, cold-formed", false, G::Profiles, true},
        {ToolboxKind::CPurlin, "c_purlin", "Purlin C, cold-formed", false, G::Profiles, true},
        {ToolboxKind::EqualAngle, "equal_angle", "Equal angle L", false, G::Profiles, true},
        {ToolboxKind::UnequalAngle, "unequal_angle", "Unequal angle L", false, G::Profiles, true},
        {ToolboxKind::SquareTube, "square_tube", "Square hollow section", false, G::Profiles, true},
        {ToolboxKind::RectTube, "rect_tube", "Rectangular hollow section", false, G::Profiles, true},
        {ToolboxKind::HotSquareTube, "square_tube_hot", "Square hollow section, hot finished", false, G::Profiles, true},
        {ToolboxKind::HotRectTube, "rect_tube_hot", "Rectangular hollow section, hot finished", false, G::Profiles, true},
        {ToolboxKind::FlatBar, "flat_bar", "Flat bar FL", false, G::Profiles, true},
        {ToolboxKind::RoundTube, "round_tube", "Round tube", false, G::Profiles, true},
        {ToolboxKind::StepperMotor, "stepper_motor", "Stepper motor NEMA", true, G::Motors, false},
        {ToolboxKind::ServoMotor, "servo_motor", "Servo motor", false, G::Motors, false},
        {ToolboxKind::PlanetaryGearbox, "planetary_gearbox", "Planetary gearbox", false, G::Gearboxes, false},
    };
    return kinds;
}

const ToolboxEntry* findToolboxKind(const std::string& id) {
    for (const ToolboxEntry& entry : toolboxKinds()) {
        if (id == entry.id) {
            return &entry;
        }
    }
    return nullptr;
}

double coarsePitch(double diameter) {
    static const std::map<double, double> more = {{1.6, 0.35}, {2.0, 0.4}, {2.5, 0.45}};
    for (const Metric& row : metric()) {
        if (std::abs(row.d - diameter) < 1e-9) {
            return row.pitch;
        }
    }
    for (const auto& [d, pitch] : more) {
        if (std::abs(d - diameter) < 1e-9) {
            return pitch;
        }
    }
    return 0.0;
}

std::vector<Point2> threadWall(double diameter, double pitch, double from, double to, bool internal) {
    // The ISO profile: an outside thread is cut 0.6134 of the pitch deep,
    // an inside one stands 0.5413 of the pitch proud.
    const double outer = diameter / 2.0;
    const double inner = outer - pitch * (internal ? 0.5413 : 0.6134);
    const double crest = internal ? inner : outer;
    const double root = internal ? outer : inner;
    const double way = to > from ? 1.0 : -1.0;
    const double span = std::abs(to - from);
    std::vector<Point2> wall;
    wall.push_back({crest, from});
    if (pitch <= 0.0 || inner <= 0.0) {
        wall.push_back({crest, to});
        return wall;
    }
    // Whole teeth: crest, root half a pitch on, crest again.
    const int teeth = static_cast<int>(std::floor(span / pitch + 1e-9));
    for (int i = 0; i < teeth; ++i) {
        wall.push_back({root, from + way * (i + 0.5) * pitch});
        wall.push_back({crest, from + way * (i + 1.0) * pitch});
    }
    if (span - teeth * pitch > 1e-6) {
        wall.push_back({crest, to});
    }
    return wall;
}

std::vector<std::string> toolboxSizes(ToolboxKind kind) {
    std::vector<std::string> sizes;
    const auto allMetric = [&](double upTo) {
        for (const Metric& row : metric()) {
            if (row.d <= upTo) {
                sizes.push_back("M" + number(row.d));
            }
        }
    };
    switch (kind) {
        case ToolboxKind::HexBolt:
        case ToolboxKind::HexBoltPartial:
        case ToolboxKind::SocketCapScrew:
        case ToolboxKind::SetScrew:
        case ToolboxKind::SetScrewCone:
        case ToolboxKind::ThreadedRod:
        case ToolboxKind::HexNut:
        case ToolboxKind::ThinNut:
        case ToolboxKind::LockNut:
        case ToolboxKind::Washer:
        case ToolboxKind::LargeWasher:
        case ToolboxKind::SpringWasher:
            allMetric(24);
            break;
        case ToolboxKind::CountersunkScrew:
            allMetric(20);  // the standards end at M20
            break;
        case ToolboxKind::ButtonHeadScrew:
            sizes = sizesIn(buttons());
            break;
        case ToolboxKind::SlottedCheeseScrew:
            sizes = sizesIn(cheeses());
            break;
        case ToolboxKind::ParallelPin:
            for (const double d : pinDiameters()) {
                sizes.push_back(number(d));
            }
            break;
        case ToolboxKind::ParallelKey:
            for (const Key& key : keys()) {
                sizes.push_back(number(key.width) + " x " + number(key.height));
            }
            break;
        case ToolboxKind::ExternalCirclip:
        case ToolboxKind::InternalCirclip:
            for (const Circlip& each : circlips(kind == ToolboxKind::InternalCirclip)) {
                sizes.push_back(number(each.nominal));
            }
            break;
        case ToolboxKind::BallBearing:
            for (const Bearing& each : bearings()) {
                sizes.push_back(each.name);
            }
            break;
        case ToolboxKind::InsertBearing:
        case ToolboxKind::PillowBlock:
        case ToolboxKind::FlangeUnit4:
        case ToolboxKind::FlangeUnit2:
        case ToolboxKind::TakeUpUnit:
            for (const Unit& unit : units()) {
                sizes.push_back(unit.name);
            }
            break;
        case ToolboxKind::IBeam:
        case ToolboxKind::WideBeamA:
        case ToolboxKind::WideBeamB:
        case ToolboxKind::WideBeamM:
        case ToolboxKind::IBeamN:
        case ToolboxKind::Channel:
        case ToolboxKind::ChannelN:
        case ToolboxKind::EqualAngle:
        case ToolboxKind::UnequalAngle:
            for (const Section& each : sections(kind)) {
                sizes.push_back(each.name);
            }
            break;
        case ToolboxKind::ZPurlin:
        case ToolboxKind::CPurlin:
            for (const Cold& each : colds()) sizes.push_back(each.name);
            break;
        case ToolboxKind::SquareTube:
        case ToolboxKind::RectTube:
        case ToolboxKind::HotSquareTube:
        case ToolboxKind::HotRectTube:
        case ToolboxKind::FlatBar:
        case ToolboxKind::RoundTube:
            for (const Hollow& each : hollows(kind)) {
                sizes.push_back(hollowName(kind, each));
            }
            break;
        case ToolboxKind::StepperMotor:
        case ToolboxKind::ServoMotor:
            for (const Motor& each : motors(kind)) {
                sizes.push_back(each.name);
            }
            break;
        case ToolboxKind::PlanetaryGearbox:
            for (const Gearbox& each : gearboxes()) {
                for (const int ratio : gearRatios()) {
                    sizes.push_back(gearboxName(each, ratio));
                }
            }
            break;
    }
    return sizes;
}

std::optional<DriveData> toolboxDriveData(ToolboxKind kind, const std::string& size, double length) {
    if (kind == ToolboxKind::PlanetaryGearbox) {
        const Gearbox* box = nullptr;
        int ratio = 0;
        if (!gearboxOf(size, box, ratio)) {
            return std::nullopt;
        }
        DriveData data;
        data.frame = box->frame;
        data.ratio = ratio;
        const auto& ratios = gearRatios();
        const std::size_t index = static_cast<std::size_t>(std::find(ratios.begin(), ratios.end(), ratio) - ratios.begin());
        data.torque = index < 6 ? box->torque[index] : box->torque2;
        data.efficiency = index < 6 ? 0.96 : 0.94;
        return data;
    }
    if (kind != ToolboxKind::StepperMotor && kind != ToolboxKind::ServoMotor) {
        return std::nullopt;
    }
    const Motor* motor = motorOf(kind, size);
    const Motor::Length* row = motor != nullptr ? motorLength(kind, *motor, length) : nullptr;
    if (row == nullptr) {
        return std::nullopt;
    }
    DriveData data;
    data.torque = row->torque;
    data.speed = row->speed;
    data.power = row->power;
    data.holding = kind == ToolboxKind::StepperMotor;
    data.inertia = row->inertia * 1e-4;
    data.frame = motor->flange;
    return data;
}

std::vector<double> toolboxLengths(ToolboxKind kind, const std::string& size) {
    std::vector<double> fitting;
    if (kind == ToolboxKind::StepperMotor) {
        // A motor comes in the body lengths of its table, not in a series.
        if (const Motor* motor = motorOf(kind, size)) {
            for (const Motor::Length& each : motor->lengths) {
                fitting.push_back(each.body);
            }
        }
        return fitting;
    }
    double low = 0.0, high = 0.0;
    const double d = diameterOf(size);
    switch (kind) {
        case ToolboxKind::HexBolt:
        case ToolboxKind::SocketCapScrew:
            low = d * 1.5;
            high = d * 12.0;
            break;
        case ToolboxKind::HexBoltPartial: {
            const auto found = shortestBolt().find(d);
            low = found != shortestBolt().end() ? found->second : d * 4.0;
            high = d * 12.0;
            break;
        }
        case ToolboxKind::ButtonHeadScrew:
        case ToolboxKind::SlottedCheeseScrew:
            low = d * 1.5;
            high = d * 8.0;
            break;
        case ToolboxKind::CountersunkScrew:
            low = d * 2.0;
            high = d * 10.0;
            break;
        case ToolboxKind::SetScrew:
        case ToolboxKind::SetScrewCone:
            low = d;
            high = d * 5.0;
            break;
        case ToolboxKind::ThreadedRod:
            low = d * 2.0;
            high = 1e9;
            break;
        case ToolboxKind::ParallelPin:
        case ToolboxKind::ParallelKey: {
            const double width = std::atof(size.c_str());
            low = width * 2.0;
            high = width * 10.0;
            break;
        }
        default:
            return fitting;
    }
    for (const double length : lengths()) {
        if (length >= low - 1e-9 && length <= high + 1e-9) {
            fitting.push_back(length);
        }
    }
    return fitting;
}

std::string toolboxDesignation(Standard standard, ToolboxKind kind, const std::string& size, double length) {
    const bool iso = standard == Standard::Iso;
    std::string norm;
    switch (kind) {
        case ToolboxKind::HexBolt:            norm = iso ? "ISO 4017" : "DIN 933"; break;
        case ToolboxKind::HexBoltPartial:     norm = iso ? "ISO 4014" : "DIN 931"; break;
        case ToolboxKind::SocketCapScrew:     norm = iso ? "ISO 4762" : "DIN 912"; break;
        case ToolboxKind::ButtonHeadScrew:    norm = "ISO 7380"; break;
        case ToolboxKind::CountersunkScrew:   norm = iso ? "ISO 10642" : "DIN 7991"; break;
        case ToolboxKind::SlottedCheeseScrew: norm = iso ? "ISO 1207" : "DIN 84"; break;
        case ToolboxKind::SetScrew:           norm = iso ? "ISO 4026" : "DIN 913"; break;
        case ToolboxKind::SetScrewCone:       norm = iso ? "ISO 4027" : "DIN 914"; break;
        case ToolboxKind::ThreadedRod:        norm = "DIN 976"; break;
        case ToolboxKind::HexNut:             norm = iso ? "ISO 4032" : "DIN 934"; break;
        case ToolboxKind::ThinNut:            norm = iso ? "ISO 4035" : "DIN 439"; break;
        case ToolboxKind::LockNut:            norm = iso ? "ISO 7040" : "DIN 985"; break;
        case ToolboxKind::Washer:             norm = iso ? "ISO 7089" : "DIN 125"; break;
        case ToolboxKind::LargeWasher:        norm = iso ? "ISO 7093" : "DIN 9021"; break;
        case ToolboxKind::SpringWasher:       norm = "DIN 127"; break;
        case ToolboxKind::ParallelPin:        norm = iso ? "ISO 2338" : "DIN 7"; break;
        case ToolboxKind::ParallelKey:        norm = iso ? "ISO 773" : "DIN 6885"; break;
        case ToolboxKind::ExternalCirclip:    norm = "DIN 471"; break;  // ISO has no standard of its own
        case ToolboxKind::InternalCirclip:    norm = "DIN 472"; break;
        case ToolboxKind::BallBearing:        norm = iso ? "ISO 15" : "DIN 625"; break;
        case ToolboxKind::InsertBearing:      return "UC " + size;
        case ToolboxKind::PillowBlock:        return "UCP " + size;
        case ToolboxKind::FlangeUnit4:        return "UCF " + size;
        case ToolboxKind::FlangeUnit2:        return "UCFL " + size;
        case ToolboxKind::TakeUpUnit:         return "UCT " + size;
        case ToolboxKind::IBeam:              return "IPE " + size;
        case ToolboxKind::WideBeamA:          return "HEA " + size;
        case ToolboxKind::WideBeamB:          return "HEB " + size;
        case ToolboxKind::WideBeamM:          return "HEM " + size;
        case ToolboxKind::IBeamN:             return "IPN " + size;
        case ToolboxKind::HotSquareTube:
        case ToolboxKind::HotRectTube:        return "EN 10210 - " + size;
        case ToolboxKind::FlatBar:            return "FL " + size;
        case ToolboxKind::Channel:            return "UPE " + size;
        case ToolboxKind::ChannelN:           return "UPN " + size;
        case ToolboxKind::ZPurlin:            return "Z " + size;
        case ToolboxKind::CPurlin:            return "C " + size;
        case ToolboxKind::EqualAngle:
        case ToolboxKind::UnequalAngle:       return "L " + size;
        case ToolboxKind::SquareTube:
        case ToolboxKind::RectTube:           return "EN 10219 - " + size;
        case ToolboxKind::RoundTube:          return "EN 10220 - " + size;
        case ToolboxKind::StepperMotor:       return size + " x " + number(length);
        case ToolboxKind::ServoMotor:         return "Servo " + size;
        case ToolboxKind::PlanetaryGearbox:   return "Gearbox " + size;
    }
    std::string text = norm + " - " + size;
    for (const ToolboxEntry& entry : toolboxKinds()) {
        if (entry.kind == kind && entry.hasLength) {
            text += " x " + number(length);
        }
    }
    return text;
}

std::optional<Document> toolboxPart(Standard standard, ToolboxKind kind, const std::string& size,
                                    double length, std::string* error) {
    const std::vector<std::string> sizes = toolboxSizes(kind);
    if (std::find(sizes.begin(), sizes.end(), size) == sizes.end()) {
        refuse(error, "there is no size '" + size + "' of this part");
        return std::nullopt;
    }
    const std::vector<double> fitting = toolboxLengths(kind, size);
    if (!fitting.empty() && !listed(fitting, length)) {
        refuse(error, "size " + size + " does not come " + number(length) + " mm long");
        return std::nullopt;
    }
    const bool iso = standard == Standard::Iso;
    Document part(DocumentType::Part, toolboxDesignation(standard, kind, size, length));
    Appearance steel;
    steel.material = "steel";
    part.setAppearance(steel);
    const Metric* m = metricOf(size);
    const double d = diameterOf(size);
    const double hex = m != nullptr ? (iso ? m->hexIso : m->hexDin) : 0.0;
    const auto unit = std::find_if(units().begin(), units().end(), [&](const Unit& each) { return size == each.name; });
    const auto castIron = [&] {
        Appearance iron;
        iron.material = "cast-iron";
        part.setAppearance(iron);
    };

    switch (kind) {
        case ToolboxKind::HexBolt:
        case ToolboxKind::HexBoltPartial: {
            Sketch head = on(SketchPlane::Top);
            hexagon(head, hex);
            extrude(part, std::move(head), m->headHeight);
            turn(part, shank({{0.0, 0.0}}, m->d, length));
            // A bolt is threaded for twice its diameter and 6 mm more (12 mm
            // more when longer than 125 mm); a screw up to the head.
            const double threaded = kind == ToolboxKind::HexBolt ? length
                                                                 : 2.0 * m->d + (length > 125.0 ? 12.0 : 6.0);
            thread(part, m->d, m->pitch, -length, std::min(threaded, length - m->pitch), false);
            break;
        }
        case ToolboxKind::SocketCapScrew: {
            // Threaded for twice the diameter and 12 mm more, or all the way when short.
            const double threaded = 2.0 * m->d + 12.0;
            turn(part, shank({{0.0, m->d}, {m->capHead / 2.0, m->d}, {m->capHead / 2.0, 0.0}}, m->d, length));
            socket(part, m->capSocket, m->capSocketDepth, m->d);
            thread(part, m->d, m->pitch, -length, std::min(threaded, length - m->pitch), false);
            break;
        }
        case ToolboxKind::ButtonHeadScrew: {
            const Button& head = buttons().at(d);
            // A low dome over a short straight rim.
            const double rim = 0.3 * head.height, half = head.head / 2.0;
            const double centre = (half * half + rim * rim - head.height * head.height) / (2.0 * (rim - head.height));
            Sketch section = on(SketchPlane::Front);
            section.lines.push_back({{0.0, -length}, {m->d / 2.0, -length}});
            section.lines.push_back({{m->d / 2.0, -length}, {m->d / 2.0, 0.0}});
            section.lines.push_back({{m->d / 2.0, 0.0}, {half, 0.0}});
            section.lines.push_back({{half, 0.0}, {half, rim}});
            section.arcs.push_back({{0.0, centre}, {half, rim}, {0.0, head.height}});
            section.lines.push_back({{0.0, head.height}, {0.0, -length}});
            turn(part, std::move(section));
            socket(part, head.socket, head.depth, head.height);
            thread(part, m->d, m->pitch, -length, length - m->pitch, false);
            break;
        }
        case ToolboxKind::CountersunkScrew: {
            // The length of a countersunk screw counts its head: a 90 degree
            // cone, sharp-edged by ISO, with a narrow rim by DIN.
            const double headDiameter = iso ? sunkIso().at(d).head : m->sunkHead;
            const double cone = headDiameter / 2.0 - m->d / 2.0;
            const double rim = iso ? 0.0 : std::max(m->sunkHeight - cone, 0.0);
            std::vector<Point2> section = {{0.0, 0.0}, {headDiameter / 2.0, 0.0}};
            if (rim > 1e-9) {
                section.push_back({headDiameter / 2.0, -rim});
            }
            section.push_back({m->d / 2.0, -rim - cone});
            section.push_back({m->d / 2.0, -length});
            section.push_back({0.0, -length});
            turn(part, section);
            socket(part, m->sunkSocket, iso ? sunkIso().at(d).depth : m->sunkDepth, 0.0);
            thread(part, m->d, m->pitch, -length, length - rim - cone - m->pitch, false);
            break;
        }
        case ToolboxKind::SlottedCheeseScrew: {
            const Cheese& head = cheeses().at(d);
            turn(part, shank({{0.0, head.height}, {head.head / 2.0, head.height}, {head.head / 2.0, 0.0}}, m->d, length));
            Sketch groove = on(SketchPlane::Top, head.height);
            polygon(groove, {{-head.head, -head.slot / 2.0}, {head.head, -head.slot / 2.0},
                             {head.head, head.slot / 2.0}, {-head.head, head.slot / 2.0}});
            addFeature(part, FeatureType::Cut, addSketch(part, std::move(groove)), {{"depth", head.depth}});
            thread(part, m->d, m->pitch, -length, length - m->pitch, false);
            break;
        }
        case ToolboxKind::SetScrew: {
            turn(part, shank({{0.0, 0.0}}, m->d, length));
            socket(part, m->setSocket, std::min(m->setDepth, length * 0.6), 0.0);
            thread(part, m->d, m->pitch, -length, length + m->pitch, false);
            break;
        }
        case ToolboxKind::SetScrewCone: {
            // A 90 degree point with a small flat.
            const double flat = conePoints().at(d) / 2.0;
            const double cone = m->d / 2.0 - flat;
            std::vector<Point2> section = {{0.0, 0.0}, {m->d / 2.0, 0.0}, {m->d / 2.0, -length + cone}};
            if (flat > 1e-9) {
                section.push_back({flat, -length});
            }
            section.push_back({0.0, -length});
            turn(part, section);
            socket(part, m->setSocket, std::min(m->setDepth, (length - cone) * 0.6), 0.0);
            thread(part, m->d, m->pitch, -length + cone, length - cone + m->pitch, false);
            break;
        }
        case ToolboxKind::ThreadedRod: {
            turn(part, shank({{0.0, 0.0}}, m->d, length));
            thread(part, m->d, m->pitch, -length, length + m->pitch, false);
            break;
        }
        case ToolboxKind::HexNut:
            nutBody(part, hex, iso ? m->nutIso : m->nutDin, m->d, m->pitch);
            break;
        case ToolboxKind::ThinNut:
            nutBody(part, hex, thinNuts().at(d), m->d, m->pitch);
            break;
        case ToolboxKind::LockNut: {
            // The hexagon carries the thread; the collar above it holds the nylon ring.
            const double height = lockNuts(iso).at(d);
            const double body = height * 0.68;
            nutBody(part, hex, body, m->d, m->pitch);
            Sketch collar = on(SketchPlane::Top, body);
            collar.circles.push_back({{0.0, 0.0}, hex * 0.45});
            collar.circles.push_back({{0.0, 0.0}, m->d / 2.0});
            extrude(part, std::move(collar), height - body);
            break;
        }
        case ToolboxKind::Washer:
            ring(part, m->washerBore, m->washerOuter, m->washerHeight);
            break;
        case ToolboxKind::LargeWasher: {
            const Flat& flat = largeWashers().at(d);
            ring(part, flat.bore, flat.outer, flat.height);
            break;
        }
        case ToolboxKind::SpringWasher: {
            // Shown flat: a split ring of square wire.
            const Flat& flat = springWashers().at(d);
            ring(part, flat.bore, flat.outer, flat.height);
            Sketch split = on(SketchPlane::Top);
            const double gap = flat.height * 0.4;
            polygon(split, {{0.0, -gap / 2.0}, {flat.outer, -gap / 2.0}, {flat.outer, gap / 2.0}, {0.0, gap / 2.0}});
            cutThrough(part, std::move(split), flat.height);
            break;
        }
        case ToolboxKind::ParallelPin: {
            Sketch round = on(SketchPlane::Top);
            round.circles.push_back({{0.0, 0.0}, std::atof(size.c_str()) / 2.0});
            extrude(part, std::move(round), length);
            break;
        }
        case ToolboxKind::ParallelKey: {
            const auto row = std::find_if(keys().begin(), keys().end(), [&](const Key& key) {
                return size == number(key.width) + " x " + number(key.height);
            });
            Sketch outline = on(SketchPlane::Top);
            slot(outline, 0.0, 0.0, row->width, length);
            extrude(part, std::move(outline), row->height);
            break;
        }
        case ToolboxKind::ExternalCirclip:
        case ToolboxKind::InternalCirclip: {
            const bool internal = kind == ToolboxKind::InternalCirclip;
            const auto& table = circlips(internal);
            const auto row = std::find_if(table.begin(), table.end(),
                                          [&](const Circlip& each) { return size == number(each.nominal); });
            const double inner = internal ? row->free / 2.0 - row->width : row->free / 2.0;
            const double outer = inner + row->width;
            ring(part, inner * 2.0, outer * 2.0, row->thickness);
            // The two lugs at the gap, with the holes for the pliers: on the
            // outside of a ring for a shaft, on the inside of one for a bore.
            const double gap = row->lug * 0.7;
            const double lug = row->lug / 2.0;
            const double centre = internal ? outer - lug : inner + lug;
            const double aside = gap / 2.0 + lug * 0.8;
            const double out = std::sqrt(centre * centre - aside * aside);
            Sketch lugs = on(SketchPlane::Top);
            lugs.circles.push_back({{out, aside}, lug});
            lugs.circles.push_back({{out, -aside}, lug});
            extrude(part, std::move(lugs), row->thickness);
            Sketch opening = on(SketchPlane::Top);
            polygon(opening, {{0.0, -gap / 2.0}, {outer * 2.0, -gap / 2.0}, {outer * 2.0, gap / 2.0}, {0.0, gap / 2.0}});
            cutThrough(part, std::move(opening), row->thickness);
            Sketch holes = on(SketchPlane::Top);
            holes.circles.push_back({{out, aside + lug * 0.1}, row->hole / 2.0});
            holes.circles.push_back({{out, -aside - lug * 0.1}, row->hole / 2.0});
            cutThrough(part, std::move(holes), row->thickness);
            break;
        }
        case ToolboxKind::BallBearing: {
            const auto row = std::find_if(bearings().begin(), bearings().end(),
                                          [&](const Bearing& each) { return size == each.name; });
            bearing(part, Stand{}, row->bore, row->outer, -row->width / 2.0, row->width / 2.0, row->width, false);
            break;
        }
        case ToolboxKind::InsertBearing:
            insert(part, *unit, 0.0);
            break;
        case ToolboxKind::PillowBlock: {
            castIron();
            const double barrel = unit->pH2 - unit->pH;  // from the shaft to the top
            const double width = unit->C + 8.0;
            // The foot, the barrel round the bearing and the neck between them.
            Sketch foot = on(SketchPlane::Front);
            polygon(foot, {{-unit->pL / 2.0, -unit->pH}, {unit->pL / 2.0, -unit->pH},
                           {unit->pL / 2.0, -unit->pH + unit->pH1}, {-unit->pL / 2.0, -unit->pH + unit->pH1}});
            extrude(part, std::move(foot), unit->pA, true);
            Sketch round = on(SketchPlane::Front);
            round.circles.push_back({{0.0, 0.0}, barrel});
            extrude(part, std::move(round), width, true);
            Sketch neck = on(SketchPlane::Front);
            polygon(neck, {{-barrel * 1.25, -unit->pH + unit->pH1 * 0.5}, {barrel * 1.25, -unit->pH + unit->pH1 * 0.5},
                           {barrel * 0.95, -barrel * 0.2}, {-barrel * 0.95, -barrel * 0.2}});
            extrude(part, std::move(neck), width, true);
            // Slots for the two bolts, down through the foot.
            Sketch slots = on(SketchPlane::Top, -unit->pH + unit->pH1);
            slot(slots, unit->pJ / 2.0, 0.0, unit->pN, unit->pN1);
            slot(slots, -unit->pJ / 2.0, 0.0, unit->pN, unit->pN1);
            cutThrough(part, std::move(slots), unit->pH1);
            seat(part, 0.0, unit->D, width);
            insert(part, *unit, 0.0);
            break;
        }
        case ToolboxKind::FlangeUnit4:
        case ToolboxKind::FlangeUnit2: {
            castIron();
            // The flange stands on the Front plane; the shaft runs out of it along Z.
            const bool square = kind == ToolboxKind::FlangeUnit4;
            const double barrel = unit->D / 2.0 + std::max(5.0, 0.11 * unit->D);
            const double thickness = square ? unit->fA1 : unit->lA1;
            Sketch flange = on(SketchPlane::Front);
            Sketch holes = on(SketchPlane::Front);
            if (square) {
                const double half = unit->fL / 2.0, corner = unit->fN;
                rounded(flange, {{-half, -half}, {half, -half}, {half, half}, {-half, half}},
                        {corner, corner, corner, corner});
                for (const double x : {-1.0, 1.0}) {
                    for (const double y : {-1.0, 1.0}) {
                        holes.circles.push_back({{x * unit->fJ / 2.0, y * unit->fJ / 2.0}, unit->fN / 2.0});
                    }
                }
            } else {
                // A middle round the bearing and a round ear at each bolt,
                // joined by straight sides.
                const double middle = unit->lL / 2.0, ear = (unit->lH - unit->lJ) / 2.0, away = unit->lJ / 2.0;
                const double lean = std::asin((middle - ear) / away);
                const double cx = std::cos(lean), sy = std::sin(lean);
                const Point2 m1{middle * cx, middle * sy}, m2{-middle * cx, middle * sy};
                const Point2 m3{-middle * cx, -middle * sy}, m4{middle * cx, -middle * sy};
                const Point2 e1{ear * cx, away + ear * sy}, e2{-ear * cx, away + ear * sy};
                const Point2 e3{-ear * cx, -away - ear * sy}, e4{ear * cx, -away - ear * sy};
                flange.lines.push_back({m1, e1});
                flange.arcs.push_back({{0.0, away}, e1, e2});
                flange.lines.push_back({e2, m2});
                flange.arcs.push_back({{0.0, 0.0}, m2, m3});
                flange.lines.push_back({m3, e3});
                flange.arcs.push_back({{0.0, -away}, e3, e4});
                flange.lines.push_back({e4, m4});
                flange.arcs.push_back({{0.0, 0.0}, m4, m1});
                holes.circles.push_back({{0.0, away}, unit->lN / 2.0});
                holes.circles.push_back({{0.0, -away}, unit->lN / 2.0});
            }
            extrude(part, std::move(flange), thickness);
            Sketch round = on(SketchPlane::Front);
            round.circles.push_back({{0.0, 0.0}, barrel});
            extrude(part, std::move(round), unit->fA);
            cutThrough(part, std::move(holes), thickness);
            // Open at the back for the shaft, and the ball seat.
            Sketch back = on(SketchPlane::Front);
            back.circles.push_back({{0.0, 0.0}, unit->d / 2.0 + 0.3 * (unit->D - unit->d) / 2.0});
            cutThrough(part, std::move(back), unit->fA);
            seat(part, unit->fA2, unit->D, unit->C + 4.0);
            insert(part, *unit, unit->fA2);
            break;
        }
        case ToolboxKind::TakeUpUnit: {
            castIron();
            // The barrel round the bearing and, to one side, the frame that
            // slides in its guides and takes the adjusting screw.
            const double barrel = unit->tL - unit->tL1;
            const double start = std::max(unit->tL1 - unit->tL2 - unit->tL3, 0.0);
            const double width = std::max(unit->tA2, unit->C + 4.0);
            Sketch round = on(SketchPlane::Front);
            round.circles.push_back({{0.0, 0.0}, barrel});
            extrude(part, std::move(round), width, true);
            Sketch frame = on(SketchPlane::Front);
            polygon(frame, {{start, -unit->tH / 2.0}, {unit->tL1, -unit->tH / 2.0}, {unit->tL1, unit->tH / 2.0},
                            {start, unit->tH / 2.0}});
            extrude(part, std::move(frame), unit->tA, true);
            // The guide grooves along the top and the bottom.
            const double deep = (unit->tH - unit->tH1) / 2.0;
            for (const double side : {1.0, -1.0}) {
                Sketch groove = on(SketchPlane::Top, side * unit->tH / 2.0);
                polygon(groove, {{start - 1.0, -unit->tA1 / 2.0}, {unit->tL1 - unit->tL2, -unit->tA1 / 2.0},
                                 {unit->tL1 - unit->tL2, unit->tA1 / 2.0}, {start - 1.0, unit->tA1 / 2.0}});
                addFeature(part, FeatureType::Cut, addSketch(part, std::move(groove)), {{"depth", deep}});
            }
            // The pocket for the nut of the adjusting screw and the hole for the screw.
            Sketch pocket = on(SketchPlane::Front);
            polygon(pocket, {{unit->tL1 - unit->tL2 - unit->tN1, -unit->tN2 / 2.0},
                             {unit->tL1 - unit->tL2, -unit->tN2 / 2.0},
                             {unit->tL1 - unit->tL2, unit->tN2 / 2.0},
                             {unit->tL1 - unit->tL2 - unit->tN1, unit->tN2 / 2.0}});
            cutThrough(part, std::move(pocket), unit->tA);
            Sketch screw = on(SketchPlane::Right, unit->tL1);
            screw.circles.push_back({{0.0, 0.0}, unit->tN / 2.0});
            addFeature(part, FeatureType::Cut, addSketch(part, std::move(screw)), {{"depth", unit->tL2 + 1.0}});
            seat(part, 0.0, unit->D, width);
            insert(part, *unit, 0.0);
            break;
        }
        case ToolboxKind::IBeam:
        case ToolboxKind::WideBeamA:
        case ToolboxKind::WideBeamB:
        case ToolboxKind::WideBeamM: {
            const auto& table = sections(kind);
            const auto row = std::find_if(table.begin(), table.end(), [&](const Section& each) { return size == each.name; });
            const double h = row->h / 2.0, b = row->b / 2.0, w = row->tw / 2.0, f = row->tf, r = row->r;
            Sketch outline = on(SketchPlane::Front);
            rounded(outline,
                    {{-b, -h}, {b, -h}, {b, -h + f}, {w, -h + f}, {w, h - f}, {b, h - f},
                     {b, h},   {-b, h}, {-b, h - f}, {-w, h - f}, {-w, -h + f}, {-b, -h + f}},
                    {0, 0, 0, r, r, 0, 0, 0, 0, r, r, 0});
            addSketch(part, std::move(outline));
            break;
        }
        case ToolboxKind::Channel: {
            const auto& table = sections(kind);
            const auto row = std::find_if(table.begin(), table.end(), [&](const Section& each) { return size == each.name; });
            const double h = row->h / 2.0, b = row->b, w = row->tw, f = row->tf, r = row->r;
            Sketch outline = on(SketchPlane::Front);
            rounded(outline, {{0, -h}, {b, -h}, {b, -h + f}, {w, -h + f}, {w, h - f}, {b, h - f}, {b, h}, {0, h}},
                    {0, 0, 0, r, r, 0, 0, 0});
            addSketch(part, std::move(outline));
            break;
        }
        case ToolboxKind::ChannelN: {
            const auto& table = sections(kind);
            const auto row = std::find_if(table.begin(), table.end(), [&](const Section& each) { return size == each.name; });
            const double h = row->h / 2.0, b = row->b, w = row->tw;
            // The flange has its table thickness half way out and slopes 8 %.
            const double atToe = row->tf - 0.08 * (b / 2.0), atWeb = row->tf + 0.08 * (b / 2.0 - w);
            Sketch outline = on(SketchPlane::Front);
            rounded(outline,
                    {{0, -h}, {b, -h}, {b, -h + atToe}, {w, -h + atWeb}, {w, h - atWeb}, {b, h - atToe}, {b, h}, {0, h}},
                    {0, 0, row->toe, row->r, row->r, row->toe, 0, 0});
            addSketch(part, std::move(outline));
            break;
        }
        case ToolboxKind::ZPurlin:
        case ToolboxKind::CPurlin: {
            const auto d = coldDimensions(kind, size);
            const double h = d->h / 2.0, b = d->b, c = d->c, t = d->t, in = d->r, out = in + t;
            Sketch outline = on(SketchPlane::Front);
            if (kind == ToolboxKind::CPurlin) {
                rounded(outline, {{0, -h}, {b, -h}, {b, -h + c}, {b - t, -h + c}, {b - t, -h + t}, {t, -h + t}, {t, h - t}, {b - t, h - t}, {b - t, h - c}, {b, h - c}, {b, h}, {0, h}},
                        {out, out, 0, 0, in, in, in, in, 0, 0, out, out});
            } else {
                // The web on the line, the lower flange to the right, the upper one to the left.
                const double w = t / 2.0, e = b - w;
                rounded(outline, {{-w, -h}, {e, -h}, {e, -h + c}, {e - t, -h + c}, {e - t, -h + t}, {w, -h + t}, {w, h}, {-e, h}, {-e, h - c}, {-e + t, h - c}, {-e + t, h - t}, {-w, h - t}},
                        {out, out, 0, 0, in, in, out, out, 0, 0, in, in});
            }
            addSketch(part, std::move(outline));
            break;
        }
        case ToolboxKind::EqualAngle:
        case ToolboxKind::UnequalAngle: {
            const auto& table = sections(kind);
            const auto row = std::find_if(table.begin(), table.end(), [&](const Section& each) { return size == each.name; });
            const double a = row->h, c = row->b, t = row->tw;
            Sketch outline = on(SketchPlane::Front);
            // The root is rounded, and the toes with half its radius. The long leg stands up.
            rounded(outline, {{0, 0}, {c, 0}, {c, t}, {t, t}, {t, a}, {0, a}},
                    {0, 0, row->r / 2.0, row->r, row->r / 2.0, 0});
            addSketch(part, std::move(outline));
            break;
        }
        case ToolboxKind::FlatBar: {
            const auto& table = hollows(kind);
            const auto row = std::find_if(table.begin(), table.end(),
                                          [&](const Hollow& each) { return size == hollowName(kind, each); });
            const double w = row->h / 2.0, t = row->b / 2.0;
            Sketch outline = on(SketchPlane::Front);
            rounded(outline, {{-w, -t}, {w, -t}, {w, t}, {-w, t}}, {0, 0, 0, 0});
            addSketch(part, std::move(outline));
            break;
        }
        case ToolboxKind::IBeamN: {
            const auto& table = sections(kind);
            const auto row = std::find_if(table.begin(), table.end(), [&](const Section& each) { return size == each.name; });
            const double h = row->h / 2.0, b = row->b / 2.0, w = row->tw / 2.0;
            // The flange has its table thickness a quarter of the width in from its edge and slopes 14 %.
            const double atToe = row->tf - 0.14 * (row->b / 4.0), atWeb = row->tf + 0.14 * (row->b / 4.0 - w);
            Sketch outline = on(SketchPlane::Front);
            rounded(outline,
                    {{-b, -h}, {b, -h}, {b, -h + atToe}, {w, -h + atWeb}, {w, h - atWeb}, {b, h - atToe},
                     {b, h},   {-b, h}, {-b, h - atToe}, {-w, h - atWeb}, {-w, -h + atWeb}, {-b, -h + atToe}},
                    {0, 0, row->toe, row->r, row->r, row->toe, 0, 0, row->toe, row->r, row->r, row->toe});
            addSketch(part, std::move(outline));
            break;
        }
        case ToolboxKind::SquareTube:
        case ToolboxKind::RectTube:
        case ToolboxKind::HotSquareTube:
        case ToolboxKind::HotRectTube: {
            const auto& table = hollows(kind);
            const auto row = std::find_if(table.begin(), table.end(),
                                          [&](const Hollow& each) { return size == hollowName(kind, each); });
            // Cold formed (EN 10219-2): the outside corner radius twice the wall, up to 10 mm walls;
            // 2.4 times above. Hot finished (EN 10210-2): 1.5 times outside, the wall inside.
            const bool hot = kind == ToolboxKind::HotSquareTube || kind == ToolboxKind::HotRectTube;
            const double h = row->h / 2.0, b = row->b / 2.0, t = row->t;
            const double outer = hot ? 1.5 * t : (t > 10.0 ? 2.4 : 2.0) * t, inner = hot ? t : outer - t;
            Sketch outline = on(SketchPlane::Front);
            rounded(outline, {{-h, -b}, {h, -b}, {h, b}, {-h, b}}, {outer, outer, outer, outer});
            rounded(outline, {{-h + t, -b + t}, {h - t, -b + t}, {h - t, b - t}, {-h + t, b - t}},
                    {inner, inner, inner, inner});
            addSketch(part, std::move(outline));
            break;
        }
        case ToolboxKind::RoundTube: {
            const auto& table = hollows(kind);
            const auto row = std::find_if(table.begin(), table.end(),
                                          [&](const Hollow& each) { return size == hollowName(kind, each); });
            Sketch outline = on(SketchPlane::Front);
            outline.circles.push_back({{0.0, 0.0}, row->h / 2.0});
            outline.circles.push_back({{0.0, 0.0}, row->h / 2.0 - row->t});
            addSketch(part, std::move(outline));
            break;
        }
        case ToolboxKind::PlanetaryGearbox: {
            // Like a motor: the output shaft along Z, the output face the
            // Front plane, the housing behind it and the motor behind that.
            const Gearbox* box = nullptr;
            int ratio = 0;
            gearboxOf(size, box, ratio);
            const double housing = ratio <= 10 ? box->length1 : box->length2;
            Sketch body = on(SketchPlane::Front, -housing);
            body.circles.push_back({{0.0, 0.0}, box->frame / 2.0});
            extrude(part, std::move(body), housing);
            // The square flange the motor is bolted to.
            const double half = box->frame / 2.0, adapter = box->frame * 0.3;
            Sketch flange = on(SketchPlane::Front, -housing - adapter);
            const double corner = box->frame * 0.08;
            rounded(flange, {{-half, -half}, {half, -half}, {half, half}, {-half, half}}, {corner, corner, corner, corner});
            extrude(part, std::move(flange), adapter);
            Sketch centring = on(SketchPlane::Front);
            centring.circles.push_back({{0.0, 0.0}, box->centring / 2.0});
            extrude(part, std::move(centring), 3.0);
            Sketch shaft = on(SketchPlane::Front);
            shaft.circles.push_back({{0.0, 0.0}, box->shaft / 2.0});
            extrude(part, std::move(shaft), box->shaftLength);
            // Four threads in the output face, on their circle.
            Sketch threads = on(SketchPlane::Front);
            const double reach = box->circle / 2.0 / std::sqrt(2.0);
            for (const double x : {-1.0, 1.0}) {
                for (const double y : {-1.0, 1.0}) {
                    threads.circles.push_back({{x * reach, y * reach}, box->thread / 2.0});
                }
            }
            addFeature(part, FeatureType::Cut, addSketch(part, std::move(threads)), {{"depth", box->thread * 2.0}});
            break;
        }
        case ToolboxKind::StepperMotor:
        case ToolboxKind::ServoMotor: {
            // The shaft runs along Z and the mounting face is the Front
            // plane: the body lies behind it, pilot and shaft in front.
            const Motor* motor = motorOf(kind, size);
            const Motor::Length* row = motorLength(kind, *motor, length);
            const double half = motor->flange / 2.0, body = row->body;
            castIron();
            // The flange plate, its corners rounded.
            Sketch plate = on(SketchPlane::Front, -motor->plate);
            const double corner = motor->flange * 0.06;
            rounded(plate, {{-half, -half}, {half, -half}, {half, half}, {-half, half}}, {corner, corner, corner, corner});
            extrude(part, std::move(plate), motor->plate);
            // The body behind it, its corners cut away where the screws go.
            const double cut = motor->flange * 0.2;
            Sketch housing = on(SketchPlane::Front, -body);
            polygon(housing, {{-half + cut, -half}, {half - cut, -half}, {half, -half + cut}, {half, half - cut},
                              {half - cut, half}, {-half + cut, half}, {-half, half - cut}, {-half, -half + cut}});
            extrude(part, std::move(housing), body - motor->plate);
            Sketch pilot = on(SketchPlane::Front);
            pilot.circles.push_back({{0.0, 0.0}, motor->pilot / 2.0});
            extrude(part, std::move(pilot), motor->pilotHeight);
            Sketch shaft = on(SketchPlane::Front);
            shaft.circles.push_back({{0.0, 0.0}, motor->shaft / 2.0});
            extrude(part, std::move(shaft), motor->shaftLength);
            // The four mounting holes through the flange.
            Sketch holes = on(SketchPlane::Front);
            for (const double x : {-1.0, 1.0}) {
                for (const double y : {-1.0, 1.0}) {
                    holes.circles.push_back({{x * motor->spacing / 2.0, y * motor->spacing / 2.0}, motor->hole / 2.0});
                }
            }
            addFeature(part, FeatureType::Cut, addSketch(part, std::move(holes)), {{"depth", motor->plate}});
            break;
        }
    }
    // Screws, nuts, washers, pins and keys are not cut in sections (ISO 128-50).
    if (const auto entry = std::find_if(toolboxKinds().begin(), toolboxKinds().end(),
                                        [kind](const ToolboxEntry& each) { return each.kind == kind; });
        entry != toolboxKinds().end() &&
        (entry->group == ToolboxGroup::Screws || entry->group == ToolboxGroup::Nuts ||
         entry->group == ToolboxGroup::Washers || entry->group == ToolboxGroup::Pins)) {
        Appearance appearance = part.appearance();
        appearance.wholeInSections = true;
        part.setAppearance(appearance);
    }
    return part;
}

namespace {

using Polygon = std::vector<Point2>;

// The polygons of a region, the outer one counter-clockwise and the holes clockwise, so that every
// integral over them is the region's.
std::vector<Polygon> polygonsOf(const Profile& profile) {
    std::vector<Polygon> out;
    const auto add = [&](const Loop& loop, bool outer) {
        Polygon points = outline(loop, 0.01);
        double twice = 0.0;
        for (std::size_t i = 0; i < points.size(); ++i) {
            const Point2& a = points[i];
            const Point2& b = points[(i + 1) % points.size()];
            twice += a.x * b.y - b.x * a.y;
        }
        if ((twice > 0.0) != outer) std::reverse(points.begin(), points.end());
        out.push_back(std::move(points));
    };
    add(profile.outer, true);
    for (const Loop& hole : profile.holes) add(hole, false);
    return out;
}

// Area, first and second moments about the origin (Green's theorem over the polygons).
struct Moments { double a = 0, sx = 0, sy = 0, ixx = 0, iyy = 0, ixy = 0; };  // sx = ∫y, ixx = ∫y², ixy = ∫xy
Moments momentsOf(const std::vector<Polygon>& polygons) {
    Moments m;
    for (const Polygon& p : polygons) {
        for (std::size_t i = 0; i < p.size(); ++i) {
            const Point2& a = p[i];
            const Point2& b = p[(i + 1) % p.size()];
            const double c = a.x * b.y - b.x * a.y;
            m.a += c / 2.0;
            m.sy += (a.x + b.x) * c / 6.0;
            m.sx += (a.y + b.y) * c / 6.0;
            m.iyy += (a.x * a.x + a.x * b.x + b.x * b.x) * c / 12.0;
            m.ixx += (a.y * a.y + a.y * b.y + b.y * b.y) * c / 12.0;
            m.ixy += (a.x * b.y + 2.0 * a.x * a.y + 2.0 * b.x * b.y + b.x * a.y) * c / 24.0;
        }
    }
    return m;
}

// The part of the polygons with y above a line (Sutherland-Hodgman against one half-plane).
std::vector<Polygon> above(const std::vector<Polygon>& polygons, double line) {
    std::vector<Polygon> out;
    for (const Polygon& p : polygons) {
        Polygon kept;
        for (std::size_t i = 0; i < p.size(); ++i) {
            const Point2& a = p[i];
            const Point2& b = p[(i + 1) % p.size()];
            const bool ina = a.y >= line, inb = b.y >= line;
            if (ina) kept.push_back(a);
            if (ina != inb) {
                const double t = (line - a.y) / (b.y - a.y);
                kept.push_back({a.x + (b.x - a.x) * t, line});
            }
        }
        if (kept.size() >= 3) out.push_back(std::move(kept));
    }
    return out;
}

std::vector<Polygon> swapped(const std::vector<Polygon>& polygons) {
    std::vector<Polygon> out = polygons;
    for (Polygon& p : out) {
        for (Point2& q : p) std::swap(q.x, q.y);
        std::reverse(p.begin(), p.end());  // a mirror turns the direction round
    }
    return out;
}

// The plastic modulus about a horizontal axis: the line that halves the area, the first moments of
// the two halves about it.
double plasticAboutX(const std::vector<Polygon>& polygons, double area) {
    double low = 1e300, high = -1e300;
    for (const Polygon& p : polygons) {
        for (const Point2& q : p) {
            low = std::min(low, q.y);
            high = std::max(high, q.y);
        }
    }
    for (int i = 0; i < 80; ++i) {
        const double mid = (low + high) / 2.0;
        (momentsOf(above(polygons, mid)).a > area / 2.0 ? low : high) = mid;
    }
    const double line = (low + high) / 2.0;
    const Moments top = momentsOf(above(polygons, line));
    const Moments all = momentsOf(polygons);
    const double bottomA = all.a - top.a, bottomS = all.sx - top.sx;
    return (top.sx - line * top.a) + (line * bottomA - bottomS);
}

}  // namespace

SectionValues sectionValues(const Profile& profile, bool heightAlongX) {
    SectionValues v;
    std::vector<Polygon> polygons = polygonsOf(profile);
    if (heightAlongX) polygons = swapped(polygons);  // the height up
    const Moments m = momentsOf(polygons);
    if (m.a <= 1e-12) return v;
    v.area = m.a;
    v.mass = m.a * 7.85e-3;
    v.cz = m.sx / m.a;
    v.cy = m.sy / m.a;
    v.Iy = m.ixx - m.a * v.cz * v.cz;
    v.Iz = m.iyy - m.a * v.cy * v.cy;
    v.Iyz = m.ixy - m.a * v.cy * v.cz;
    v.Iv = (v.Iy + v.Iz) / 2.0 - std::sqrt((v.Iy - v.Iz) * (v.Iy - v.Iz) / 4.0 + v.Iyz * v.Iyz);
    v.iv = std::sqrt(std::max(v.Iv, 0.0) / m.a);
    double minY = 1e300, maxY = -1e300, minX = 1e300, maxX = -1e300;
    for (const Point2& q : polygons.front()) {
        minY = std::min(minY, q.y);
        maxY = std::max(maxY, q.y);
        minX = std::min(minX, q.x);
        maxX = std::max(maxX, q.x);
    }
    v.Wely = v.Iy / std::max(maxY - v.cz, v.cz - minY);
    v.Welz = v.Iz / std::max(maxX - v.cy, v.cy - minX);
    v.Wply = plasticAboutX(polygons, m.a);
    v.Wplz = plasticAboutX(swapped(polygons), m.a);
    v.iy = std::sqrt(v.Iy / m.a);
    v.iz = std::sqrt(v.Iz / m.a);
    double around = 0.0;
    const Polygon& outer = polygons.front();
    for (std::size_t i = 0; i < outer.size(); ++i) {
        const Point2& a = outer[i];
        const Point2& b = outer[(i + 1) % outer.size()];
        around += std::hypot(b.x - a.x, b.y - a.y);
    }
    v.surface = around / 1000.0;
    if (heightAlongX) std::swap(v.cy, v.cz);
    return v;
}

namespace {
std::optional<SectionValues> workedOutSection(ToolboxKind kind, const std::string& size) {
    const bool boxed = kind == ToolboxKind::SquareTube || kind == ToolboxKind::RectTube ||
                       kind == ToolboxKind::HotSquareTube || kind == ToolboxKind::HotRectTube;
    const bool hollow = boxed || kind == ToolboxKind::RoundTube || kind == ToolboxKind::FlatBar;
    const bool rolled = kind == ToolboxKind::IBeam || kind == ToolboxKind::WideBeamA || kind == ToolboxKind::WideBeamB ||
                        kind == ToolboxKind::WideBeamM || kind == ToolboxKind::IBeamN || kind == ToolboxKind::Channel ||
                        kind == ToolboxKind::ChannelN ||
                        kind == ToolboxKind::EqualAngle || kind == ToolboxKind::UnequalAngle;
    const bool cold = kind == ToolboxKind::ZPurlin || kind == ToolboxKind::CPurlin;
    if (!hollow && !rolled && !cold) return std::nullopt;
    if (cold && !coldDimensions(kind, size)) return std::nullopt;
    const auto part = toolboxPart(Standard::Iso, kind, size, 0.0);
    if (!part || part->features().empty() || !part->features().back().sketch) return std::nullopt;
    const std::vector<Profile> profiles = findProfiles(*part->features().back().sketch);
    if (profiles.empty()) return std::nullopt;
    // The hollow sections lie with their height along X.
    SectionValues v = sectionValues(profiles.front(), boxed || kind == ToolboxKind::FlatBar);  // the height along X
    if (cold) {
        const ColdDimensions d = *coldDimensions(kind, size);
        v.It = v.area * d.t * d.t / 3.0;
        v.Avz = d.h * d.t;
        return v;
    }
    if (rolled) {
        const auto& table = sections(kind);
        const auto row = std::find_if(table.begin(), table.end(), [&](const Section& each) { return size == each.name; });
        if (row == table.end()) return std::nullopt;
        const double h = row->h, b = row->b, tw = row->tw, tf = row->tf, r = row->r;
        if (kind == ToolboxKind::EqualAngle || kind == ToolboxKind::UnequalAngle) {
            // Two thin legs (the root's fillet adds a little); no warping to speak of.
            v.It = (h + b - tw) * tw * tw * tw / 3.0;
            v.Avz = h * tw;
            v.Iw = 0.0;
        } else if (kind == ToolboxKind::Channel || kind == ToolboxKind::ChannelN) {
            v.It = (2.0 * b * tf * tf * tf + (h - 2.0 * tf) * tw * tw * tw) / 3.0;
            v.Avz = std::max(v.area - 2.0 * b * tf + (tw + r) * tf, (h - 2.0 * tf) * tw);
            const double hs = h - tf, bs = b - tw / 2.0;  // between the middle lines
            v.Iw = tf * bs * bs * bs * hs * hs / 12.0 * (3.0 * bs * tf + 2.0 * hs * tw) / (6.0 * bs * tf + hs * tw);
        } else {
            // I and H: the flanges, the web and the fillets where they meet (EN 10365, after Kollbrunner).
            const double alpha = -0.042 + 0.2204 * tw / tf + 0.1355 * r / tf - 0.0865 * r * tw / (tf * tf) -
                                 0.0725 * tw * tw / (tf * tf);
            const double d = ((tf + r) * (tf + r) + tw * (r + tw / 4.0)) / (2.0 * r + tf);
            v.It = 2.0 / 3.0 * b * tf * tf * tf + (h - 2.0 * tf) * tw * tw * tw / 3.0 + 2.0 * alpha * std::pow(d, 4.0) -
                   0.420 * std::pow(tf, 4.0);
            v.Iw = v.Iz * (h - tf) * (h - tf) / 4.0;
            v.Avz = std::max(v.area - 2.0 * b * tf + (tw + 2.0 * r) * tf, (h - 2.0 * tf) * tw);
        }
        return v;
    }
    const auto& table = hollows(kind);
    const auto row = std::find_if(table.begin(), table.end(), [&](const Hollow& each) { return size == hollowName(kind, each); });
    if (row == table.end()) return std::nullopt;
    const double t = row->t;
    if (kind == ToolboxKind::FlatBar) {
        // A thin rectangle lying flat (the width along X): St. Venant with the end correction.
        const double w = row->h, th = row->b;
        v.It = w * th * th * th / 3.0 * (1.0 - 0.63 * th / w);
        v.Avz = v.area;
        return v;
    }
    if (kind == ToolboxKind::RoundTube) {
        v.It = 2.0 * v.Iy;
        v.Wt = 2.0 * v.Wely;
        v.Avz = 2.0 * v.area / kPi;
    } else {
        // EN 10219-2 Annex B: the middle line round the corners of radius Rc.
        const bool hot = kind == ToolboxKind::HotSquareTube || kind == ToolboxKind::HotRectTube;
        const double hh = row->h, bb = row->b, rc = hot ? 1.25 * t : (t > 10.0 ? 2.4 : 2.0) * t - t / 2.0;
        const double around = 2.0 * ((bb - t) + (hh - t)) - 2.0 * rc * (4.0 - kPi);
        const double inside = (bb - t) * (hh - t) - rc * rc * (4.0 - kPi);
        const double k = 2.0 * inside * t / around;
        v.It = t * t * t * around / 3.0 + 2.0 * k * inside;
        v.Wt = v.It / (t + k / t);
        v.Avz = v.area * hh / (bb + hh);
    }
    v.Iw = 0.0;
    return v;
}

}  // namespace

// The checks ask for the same few sections thousands of times: each is worked out once.
std::optional<SectionValues> toolboxSection(ToolboxKind kind, const std::string& size) {
    static std::mutex guard;
    static std::map<std::pair<ToolboxKind, std::string>, std::optional<SectionValues>> known;
    const std::lock_guard<std::mutex> lock(guard);
    const auto [at, fresh] = known.try_emplace({kind, size});
    if (fresh) at->second = workedOutSection(kind, size);
    return at->second;
}

std::optional<ColdDimensions> coldDimensions(ToolboxKind kind, const std::string& size) {
    if (kind != ToolboxKind::ZPurlin && kind != ToolboxKind::CPurlin) return std::nullopt;
    for (const Cold& each : colds())
        if (each.name == size) return each.d;
    return std::nullopt;
}

std::optional<RolledDimensions> rolledDimensions(ToolboxKind kind, const std::string& size) {
    if (const auto d = coldDimensions(kind, size)) return RolledDimensions{d->h, kind == ToolboxKind::ZPurlin ? 2.0 * d->b - d->t : d->b, d->t, d->t, d->r};
    const auto& table = sections(kind);
    const auto row = std::find_if(table.begin(), table.end(), [&](const Section& each) { return size == each.name; });
    if (row == table.end()) return std::nullopt;
    return RolledDimensions{row->h, row->b, row->tw, row->tf, row->r};
}

const std::vector<SteelGrade>& steelGrades() {
    // EN 1993-1-1 Table 3.1 (EN 10025-2; hollow sections EN 10210 / EN 10219 the same).
    static const std::vector<SteelGrade> grades = {
        {"S235", 235.0, 215.0, 360.0}, {"S275", 275.0, 255.0, 430.0}, {"S355", 355.0, 335.0, 490.0},
        {"S420", 420.0, 390.0, 520.0}, {"S460", 460.0, 430.0, 540.0}};
    return grades;
}

const SteelGrade* findSteelGrade(const std::string& name) {
    for (const SteelGrade& g : steelGrades()) {
        if (g.name == name) return &g;
    }
    return nullptr;
}

std::optional<MemberCheck> checkMember(ToolboxKind kind, const std::string& size, const std::string& gradeName,
                                       const MemberLoads& loads) {
    const auto v = toolboxSection(kind, size);
    const SteelGrade* grade = findSteelGrade(gradeName);
    if (!v || grade == nullptr || kind == ToolboxKind::ZPurlin || kind == ToolboxKind::CPurlin) return std::nullopt;   // those by SteelCold.h
    MemberCheck c;
    const bool iShape = kind == ToolboxKind::IBeam || kind == ToolboxKind::WideBeamA || kind == ToolboxKind::WideBeamB ||
                        kind == ToolboxKind::WideBeamM || kind == ToolboxKind::IBeamN;
    const bool channel = kind == ToolboxKind::Channel || kind == ToolboxKind::ChannelN;
    const bool angle = kind == ToolboxKind::EqualAngle || kind == ToolboxKind::UnequalAngle;
    const bool hotBox = kind == ToolboxKind::HotSquareTube || kind == ToolboxKind::HotRectTube;
    const bool coldBox = kind == ToolboxKind::SquareTube || kind == ToolboxKind::RectTube;
    const bool tube = kind == ToolboxKind::RoundTube;
    // The thickest part decides the yield strength.
    double thick = 0.0, h = 0.0, b = 0.0, tw = 0.0, tf = 0.0, r = 0.0;
    if (iShape || channel || angle) {
        const auto& table = sections(kind);
        const auto row = std::find_if(table.begin(), table.end(), [&](const Section& each) { return size == each.name; });
        h = row->h, b = row->b, tw = row->tw, tf = row->tf, r = row->r;
        thick = std::max(tw, tf);
    } else {
        const auto& table = hollows(kind);
        const auto row = std::find_if(table.begin(), table.end(), [&](const Hollow& each) { return size == hollowName(kind, each); });
        h = row->h;
        b = kind == ToolboxKind::FlatBar ? row->b : (tube ? row->h : row->b);
        thick = kind == ToolboxKind::FlatBar ? row->b : row->t;
        tw = tf = thick;
    }
    c.fy = thick <= 40.0 ? grade->fy40 : grade->fy80;
    if (thick > 80.0) c.notes.push_back("over 80 mm thick: the yield strength is taken as for 80 mm");
    const double fy = c.fy, eps = std::sqrt(235.0 / fy);
    const bool compressed = loads.N > 0.0;
    // Table 5.2: the slenderest part's class.
    const auto classOf = [](double ratio, double l1, double l2, double l3) { return ratio <= l1 ? 1 : ratio <= l2 ? 2 : ratio <= l3 ? 3 : 4; };
    if (iShape || channel) {
        const double outstand = iShape ? (b - tw - 2.0 * r) / 2.0 : b - tw - r;
        const int flange = classOf(outstand / tf, 9.0 * eps, 10.0 * eps, 14.0 * eps);
        const double web = (h - 2.0 * tf - 2.0 * r) / tw;
        const int webClass = compressed ? classOf(web, 33.0 * eps, 38.0 * eps, 42.0 * eps) : classOf(web, 72.0 * eps, 83.0 * eps, 124.0 * eps);
        c.sectionClass = std::max(flange, webClass);
    } else if (coldBox || hotBox) {
        const double flat = (std::min(h, b) - 3.0 * thick) / thick, deep = (std::max(h, b) - 3.0 * thick) / thick;
        const int flange = classOf(flat, 33.0 * eps, 38.0 * eps, 42.0 * eps);
        const int webClass = compressed ? classOf(deep, 33.0 * eps, 38.0 * eps, 42.0 * eps) : classOf(deep, 72.0 * eps, 83.0 * eps, 124.0 * eps);
        c.sectionClass = std::max(flange, webClass);
    } else if (tube) {
        c.sectionClass = classOf(h / thick, 50.0 * eps * eps, 70.0 * eps * eps, 90.0 * eps * eps);
    } else if (angle) {
        c.sectionClass = h / tw <= 15.0 * eps && (h + b) / (2.0 * tw) <= 11.5 * eps ? 3 : 4;
    } else {
        c.sectionClass = 1;  // a solid flat bar
    }
    // Class 4 (EN 1993-1-5 4.4): each slender plate keeps an effective width ρ c; under compression
    // (ψ 1) internal plates kσ 4, outstands 0.43; a web in bending (ψ -1) kσ 23.9.
    const auto rhoInternal = [&](double ct, double psi) {
        const double k = psi > 0.0 ? 4.0 : 23.9;
        const double lp = ct / (28.4 * eps * std::sqrt(k));
        return lp <= 0.5 + std::sqrt(0.085 - 0.055 * psi) ? 1.0 : std::min(1.0, (lp - 0.055 * (3.0 + psi)) / (lp * lp));
    };
    const auto rhoOutstand = [&](double ct) {
        const double lp = ct / (28.4 * eps * std::sqrt(0.43));
        return lp <= 0.748 ? 1.0 : std::min(1.0, (lp - 0.188) / (lp * lp));
    };
    c.Aeff = v->area;
    c.WeffY = v->Wely;
    c.WeffZ = v->Welz;
    // The modulus left when strips (area, height from the centroid toward the compressed side) go:
    // the rest's second moment about its own centroid, to the farther fibre.
    const auto modulusWithout = [&](const std::vector<std::pair<double, double>>& strips, double inertia, double depth) {
        double gone = 0.0, moment = 0.0;
        for (const auto& [area, z] : strips) {
            gone += area;
            moment += area * z;
            inertia -= area * z * z;
        }
        const double shift = -moment / (v->area - gone);  // the centroid moves away from the compression
        inertia -= (v->area - gone) * shift * shift;
        return inertia / (depth / 2.0 + std::fabs(shift));
    };
    if (c.sectionClass == 4) {
        std::vector<std::pair<double, double>> lost, lostZ;
        if (iShape || channel) {
            const double cw = h - 2.0 * tf - 2.0 * r, cf = iShape ? (b - tw - 2.0 * r) / 2.0 : b - tw - r;
            const int outstands = iShape ? 4 : 2;
            const double rw = rhoInternal(cw / tw, 1.0), rf = rhoOutstand(cf / tf);
            c.Aeff = v->area - (1.0 - rw) * cw * tw - outstands * (1.0 - rf) * cf * tf;
            lost.push_back({outstands / 2 * (1.0 - rf) * cf * tf, h / 2.0 - tf / 2.0});
            lost.push_back({(1.0 - rhoInternal(cw / tw, -1.0)) * cw / 2.0 * tw, cw / 4.0});
        } else if (coldBox || hotBox) {
            const double cb = b - 3.0 * thick, ch = h - 3.0 * thick;
            const double rb = rhoInternal(cb / thick, 1.0), rh = rhoInternal(ch / thick, 1.0);
            c.Aeff = v->area - 2.0 * (1.0 - rb) * cb * thick - 2.0 * (1.0 - rh) * ch * thick;
            lost.push_back({(1.0 - rb) * cb * thick, h / 2.0 - thick / 2.0});
            lost.push_back({2.0 * (1.0 - rhoInternal(ch / thick, -1.0)) * ch / 2.0 * thick, ch / 4.0});
            lostZ.push_back({(1.0 - rh) * ch * thick, b / 2.0 - thick / 2.0});  // about z the sides swap
            lostZ.push_back({2.0 * (1.0 - rhoInternal(cb / thick, -1.0)) * cb / 2.0 * thick, cb / 4.0});
        } else if (angle) {
            c.Aeff = v->area - (1.0 - rhoOutstand((h - tw) / tw)) * (h - tw) * tw - (1.0 - rhoOutstand((b - tw) / tw)) * (b - tw) * tw;
            c.notes.push_back("class 4 angle: the effective area for compression; its bending is taken elastic");
        } else if (tube) {
            c.notes.push_back("class 4 round tube: shell buckling (EN 1993-1-6) is not checked; the full section is used, which overrates it");
        }
        if (!lost.empty()) {
            c.WeffY = modulusWithout(lost, v->Iy, h);
            if (!lostZ.empty()) {
                c.WeffZ = modulusWithout(lostZ, v->Iz, b);
                c.notes.push_back("class 4: effective area and moduli by EN 1993-1-5 4.4 (the bending strips placed by the plates' middles)");
            } else {
                c.notes.push_back("class 4: effective area and Weff,y by EN 1993-1-5 4.4 (the bending strips placed by the plates' middles); Weff,z taken as Wel,z");
            }
        }
    }
    // Resistances (γM0 = γM1 = 1.0, as the National Annexes mostly set).
    c.NplRd = (compressed ? c.Aeff : v->area) * fy / 1000.0;
    const bool plastic = c.sectionClass <= 2;
    c.McRdY = (plastic ? v->Wply : c.sectionClass == 3 ? v->Wely : c.WeffY) * fy / 1e6;
    c.McRdZ = (plastic ? v->Wplz : c.sectionClass == 3 ? v->Welz : c.WeffZ) * fy / 1e6;
    c.VplRd = v->Avz * fy / std::sqrt(3.0) / 1000.0;
    // 6.2.8: a shear over half the shear resistance takes ρ = (2V/Vpl - 1)² of the shear area's strength.
    if (std::fabs(loads.Vz) > 0.5 * c.VplRd) {
        const double rho = std::pow(2.0 * std::fabs(loads.Vz) / c.VplRd - 1.0, 2.0);
        c.rhoShear = rho;
        double reduced = c.McRdY;
        if ((iShape || channel) && plastic) {
            const double aw = (h - 2.0 * tf) * tw;  // (6.30)
            reduced = (v->Wply - rho * aw * aw / (4.0 * tw)) * fy / 1e6;
        } else {
            reduced = c.McRdY * (1.0 - rho * v->Avz / v->area);  // the shear area's share, weakened
        }
        c.McRdY = std::max(0.0, std::min(c.McRdY, reduced));
    }
    // Table 6.2: the buckling curves.
    const bool s460 = grade->fy40 >= 460.0;
    if (iShape) {
        if (h / b > 1.2) {
            c.curveY = tf <= 40.0 ? (s460 ? '0' : 'a') : (s460 ? 'a' : 'b');
            c.curveZ = tf <= 40.0 ? (s460 ? '0' : 'b') : (s460 ? 'a' : 'c');
        } else {
            c.curveY = tf <= 100.0 ? (s460 ? 'a' : 'b') : 'd';
            c.curveZ = tf <= 100.0 ? (s460 ? 'a' : 'c') : 'd';
        }
    } else if (hotBox || tube) {
        c.curveY = c.curveZ = s460 ? '0' : 'a';  // a round tube: hot finished or cold formed, curve c then
        if (tube) {
            c.curveY = c.curveZ = 'c';
            c.notes.push_back("a round tube is taken as cold formed (curve c); hot finished ones may use curve a");
        }
    } else if (angle) {
        c.curveY = c.curveZ = 'b';  // L sections: b about every axis
    } else {
        c.curveY = c.curveZ = 'c';  // cold formed hollow, channels, solid
    }
    const auto alphaOf = [](char curve) {
        switch (curve) {
            case '0': return 0.13;
            case 'a': return 0.21;
            case 'b': return 0.34;
            case 'c': return 0.49;
            default:  return 0.76;
        }
    };
    const double lambda1 = kPi * std::sqrt(210000.0 / fy);
    const auto chiOf = [&](double length, double radius, char curve, double& lambda) {
        if (length <= 0.0) {
            lambda = 0.0;
            return 1.0;
        }
        lambda = length / radius / lambda1 * std::sqrt(c.Aeff / v->area);  // class 4: Aeff fy / Ncr
        if (lambda <= 0.2) return 1.0;
        const double phi = 0.5 * (1.0 + alphaOf(curve) * (lambda - 0.2) + lambda * lambda);
        return std::min(1.0, 1.0 / (phi + std::sqrt(phi * phi - lambda * lambda)));
    };
    c.chiY = chiOf(loads.LcrY, v->iy, c.curveY, c.lambdaY);
    c.chiZ = chiOf(loads.LcrZ, v->iz, c.curveZ, c.lambdaZ);
    c.NbRdY = c.chiY * c.NplRd;
    c.NbRdZ = c.chiZ * c.NplRd;
    double Nb = compressed ? std::min(c.NbRdY, c.NbRdZ) : c.NplRd;
    if (angle) {
        // About the weakest principal axis v-v, over the shorter of the two lengths given.
        const double l = loads.LcrY > 0.0 && loads.LcrZ > 0.0 ? std::min(loads.LcrY, loads.LcrZ) : std::max(loads.LcrY, loads.LcrZ);
        c.chiV = chiOf(l, v->iv, 'b', c.lambdaV);
        c.NbRdV = c.chiV * c.NplRd;
        if (compressed) Nb = std::min(Nb, c.NbRdV);
        c.notes.push_back("an angle loaded through one leg (bolted or welded) has its own slenderness by Annex BB.1.2; the plain member is checked here");
    }
    c.useAxial = std::fabs(loads.N) / Nb;
    c.useBendingY = std::fabs(loads.My) / c.McRdY;
    c.useBendingZ = c.McRdZ > 0.0 ? std::fabs(loads.Mz) / c.McRdZ : 0.0;
    c.useShear = std::fabs(loads.Vz) / c.VplRd;
    // Lateral torsional buckling (6.3.2): open sections bent about their strong axis.
    c.MbRd = c.McRdY;
    if ((iShape || channel) && loads.LcrLT > 0.0) {
        constexpr double E = 210000.0, G = 81000.0;
        const double L = loads.LcrLT, C1 = std::max(loads.C1, 1.0);
        const double euler = kPi * kPi * E * v->Iz / (L * L);
        // C2 zg: a load on the compressed flange helps it twist (C2 0.454 uniform, 0.553 at the middle;
        // nothing for end moments).
        const double C2 = C1 > 1.3 && C1 < 1.5 ? 0.553 : C1 > 1.05 && C1 < 1.2 ? 0.454 : 0.0;
        const double zg = loads.loadLevel * h / 2.0, c2zg = C2 * zg;
        c.McrLT = C1 * euler *
                  (std::sqrt(v->Iw / v->Iz + L * L * G * v->It / (kPi * kPi * E * v->Iz) + c2zg * c2zg) - c2zg) / 1e6;
        const double wy = plastic ? v->Wply : v->Wely;
        c.lambdaLT = std::sqrt(wy * fy / (c.McrLT * 1e6));
        if (iShape) {
            // Rolled I and H (6.3.2.3): λLT,0 0.4, β 0.75; curve b up to h/b 2, c over; f for the moment's shape.
            c.curveLT = h / b <= 2.0 ? 'b' : 'c';
            const double lam = c.lambdaLT;
            if (lam <= 0.4) {
                c.chiLT = 1.0;
            } else {
                const double phi = 0.5 * (1.0 + alphaOf(c.curveLT) * (lam - 0.4) + 0.75 * lam * lam);
                c.chiLT = std::min({1.0, 1.0 / (phi + std::sqrt(phi * phi - 0.75 * lam * lam)), 1.0 / (lam * lam)});
                const double kc = 1.0 / std::sqrt(C1);  // Table 6.6, near enough
                const double f = std::min(1.0, 1.0 - 0.5 * (1.0 - kc) * (1.0 - 2.0 * (lam - 0.8) * (lam - 0.8)));
                c.chiLT = std::min({1.0, c.chiLT / f, 1.0 / (lam * lam)});
            }
        } else {
            // Channels (6.3.2.2, the general case): curve d; Mcr as for a doubly symmetric section.
            c.curveLT = 'd';
            const double lam = c.lambdaLT;
            const double phi = 0.5 * (1.0 + alphaOf('d') * (lam - 0.2) + lam * lam);
            c.chiLT = lam <= 0.2 ? 1.0 : std::min(1.0, 1.0 / (phi + std::sqrt(phi * phi - lam * lam)));
            c.notes.push_back("a channel's lateral torsional buckling takes Mcr as for a doubly symmetric section, its load through the shear centre");
        }
        c.MbRd = c.chiLT * c.McRdY;
        c.useLTB = std::fabs(loads.My) / c.MbRd;
    } else if (std::fabs(loads.My) > 0.0 && (iShape || channel)) {
        c.notes.push_back("lateral torsional buckling: the compressed flange is taken as held sideways all along");
    } else if (std::fabs(loads.My) > 0.0 && angle) {
        c.notes.push_back("an angle's lateral torsional buckling is not checked");
    }
    c.useTogether = c.useAxial + std::fabs(loads.My) / c.MbRd + c.useBendingZ;
    if (compressed && (std::fabs(loads.My) > 0.0 || std::fabs(loads.Mz) > 0.0)) {
        // Annex B, method 2. Cm by the moment's shape (Table B.3: 1.0 uniform, 0.95 a uniform load,
        // 0.90 a load at the middle, 0.6 a moment falling to nothing).
        const double C1 = loads.C1;
        c.Cm = C1 < 1.05 ? 1.0 : C1 < 1.2 ? 0.95 : C1 < 1.5 ? 0.90 : 0.6;
        const double nY = loads.N / c.NbRdY, nZ = loads.N / c.NbRdZ;
        const double ly = c.lambdaY, lz = c.lambdaZ, cm = c.Cm;
        const bool twisting = (iShape || channel) && loads.LcrLT > 0.0;  // susceptible to torsional deformation
        if (plastic) {
            c.kyy = cm * std::min(1.0 + (ly - 0.2) * nY, 1.0 + 0.8 * nY);
            c.kzz = iShape || channel ? cm * std::min(1.0 + (2.0 * lz - 0.6) * nZ, 1.0 + 1.4 * nZ)
                                      : cm * std::min(1.0 + (lz - 0.2) * nZ, 1.0 + 0.8 * nZ);
            c.kyz = 0.6 * c.kzz;
            if (!twisting) {
                c.kzy = 0.6 * c.kyy;
            } else if (lz < 0.4) {
                c.kzy = std::min(0.6 + lz, 1.0 - 0.1 * lz * nZ / (cm - 0.25));
            } else {
                c.kzy = std::max(1.0 - 0.1 * lz * nZ / (cm - 0.25), 1.0 - 0.1 * nZ / (cm - 0.25));
            }
        } else {
            c.kyy = cm * std::min(1.0 + 0.6 * ly * nY, 1.0 + 0.6 * nY);
            c.kzz = cm * std::min(1.0 + 0.6 * lz * nZ, 1.0 + 0.6 * nZ);
            c.kyz = c.kzz;
            c.kzy = twisting ? std::max(1.0 - 0.05 * lz * nZ / (cm - 0.25), 1.0 - 0.05 * nZ / (cm - 0.25)) : 0.8 * c.kyy;
        }
        const double my = std::fabs(loads.My) / c.MbRd, mz = c.McRdZ > 0.0 ? std::fabs(loads.Mz) / c.McRdZ : 0.0;
        c.use661 = loads.N / c.NbRdY + c.kyy * my + c.kyz * mz;
        c.use662 = loads.N / c.NbRdZ + c.kzy * my + c.kzz * mz;
        c.useTogether = std::max(c.use661, c.use662);
    }
    if (c.rhoShear > 0.0) c.notes.push_back("the shear is over half the shear resistance: Mc,y,Rd lowered by 6.2.8");
    c.worst = std::max({c.useAxial, c.useBendingY, c.useBendingZ, c.useShear, c.useLTB, c.useTogether});
    return c;
}

}  // namespace ctrl3d::core
