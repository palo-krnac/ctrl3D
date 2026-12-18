#include "ctrl3d/core/Piping.h"

#include <cstdint>
#include <tuple>
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <functional>
#include <sstream>

#include "ctrl3d/core/Material.h"

namespace ctrl3d::core::piping {

namespace {

constexpr double kPi = 3.14159265358979323846;

// A number as a part's name writes it: "60.3", "2.9", "1000".
std::string number(double value) {
    char text[32];
    std::snprintf(text, sizeof text, "%.2f", value);
    std::string out = text;
    while (!out.empty() && out.back() == '0') out.pop_back();
    if (!out.empty() && out.back() == '.') out.pop_back();
    return out;
}

bool refuse(std::string* error, const std::string& why) {
    if (error != nullptr) {
        *error = why;
    }
    return false;
}

// --- sizes ----------------------------------------------------------------------------------

// The walls of a schedule table: a wall and the schedules that give it.
struct Scheduled {
    const char* names;  // "Sch 40 / STD / 40S"
    double wall;
};
struct AsmeRow {
    const char* nps;
    std::vector<Scheduled> walls;  // thinnest first
};

// ASME B36.10M (welded and seamless wrought steel pipe) and B36.19M (stainless): the walls of
// each NPS by schedule, mm. 40S and 80S are the stainless names of the same walls as STD and XS
// up to NPS 8 (40S keeps 9.53 at NPS 12 and 80S 12.70 at NPS 10 and 12).
const std::vector<AsmeRow>& asmeTable() {
    static const std::vector<AsmeRow> rows = {
        {"1/8", {{"10S", 1.24}, {"Sch 30", 1.45}, {"Sch 40 / STD / 40S", 1.73}, {"Sch 80 / XS / 80S", 2.41}}},
        {"1/4", {{"10S", 1.65}, {"Sch 30", 1.85}, {"Sch 40 / STD / 40S", 2.24}, {"Sch 80 / XS / 80S", 3.02}}},
        {"3/8", {{"10S", 1.65}, {"Sch 30", 1.85}, {"Sch 40 / STD / 40S", 2.31}, {"Sch 80 / XS / 80S", 3.20}}},
        {"1/2", {{"5S", 1.65}, {"10S", 2.11}, {"Sch 30", 2.41}, {"Sch 40 / STD / 40S", 2.77}, {"Sch 80 / XS / 80S", 3.73},
                 {"Sch 160", 4.78}, {"XXS", 7.47}}},
        {"3/4", {{"5S", 1.65}, {"10S", 2.11}, {"Sch 30", 2.41}, {"Sch 40 / STD / 40S", 2.87}, {"Sch 80 / XS / 80S", 3.91},
                 {"Sch 160", 5.56}, {"XXS", 7.82}}},
        {"1", {{"5S", 1.65}, {"10S", 2.77}, {"Sch 30", 2.90}, {"Sch 40 / STD / 40S", 3.38}, {"Sch 80 / XS / 80S", 4.55},
               {"Sch 160", 6.35}, {"XXS", 9.09}}},
        {"1-1/4", {{"5S", 1.65}, {"10S", 2.77}, {"Sch 30", 2.97}, {"Sch 40 / STD / 40S", 3.56}, {"Sch 80 / XS / 80S", 4.85},
                   {"Sch 160", 6.35}, {"XXS", 9.70}}},
        {"1-1/2", {{"5S", 1.65}, {"10S", 2.77}, {"Sch 30", 3.18}, {"Sch 40 / STD / 40S", 3.68}, {"Sch 80 / XS / 80S", 5.08},
                   {"Sch 160", 7.14}, {"XXS", 10.15}}},
        {"2", {{"5S", 1.65}, {"10S", 2.77}, {"Sch 30", 3.18}, {"Sch 40 / STD / 40S", 3.91}, {"Sch 80 / XS / 80S", 5.54},
               {"Sch 160", 8.74}, {"XXS", 11.07}}},
        {"2-1/2", {{"5S", 2.11}, {"10S", 3.05}, {"Sch 30", 4.78}, {"Sch 40 / STD / 40S", 5.16}, {"Sch 80 / XS / 80S", 7.01},
                   {"Sch 160", 9.53}, {"XXS", 14.02}}},
        {"3", {{"5S", 2.11}, {"10S", 3.05}, {"Sch 30", 4.78}, {"Sch 40 / STD / 40S", 5.49}, {"Sch 80 / XS / 80S", 7.62},
               {"Sch 160", 11.13}, {"XXS", 15.24}}},
        {"3-1/2", {{"5S", 2.11}, {"10S", 3.05}, {"Sch 30", 4.78}, {"Sch 40 / STD / 40S", 5.74}, {"Sch 80 / XS / 80S", 8.08},
                   {"XXS", 16.15}}},
        {"4", {{"5S", 2.11}, {"10S", 3.05}, {"Sch 30", 4.78}, {"Sch 40 / STD / 40S", 6.02}, {"Sch 80 / XS / 80S", 8.56},
               {"Sch 120", 11.13}, {"Sch 160", 13.49}, {"XXS", 17.12}}},
        {"5", {{"5S", 2.77}, {"10S", 3.40}, {"Sch 40 / STD / 40S", 6.55}, {"Sch 80 / XS / 80S", 9.53}, {"Sch 120", 12.70},
               {"Sch 160", 15.88}, {"XXS", 19.05}}},
        {"6", {{"5S", 2.77}, {"10S", 3.40}, {"Sch 40 / STD / 40S", 7.11}, {"Sch 80 / XS / 80S", 10.97}, {"Sch 120", 14.27},
               {"Sch 160", 18.26}, {"XXS", 21.95}}},
        {"8", {{"5S", 2.77}, {"10S", 3.76}, {"Sch 20", 6.35}, {"Sch 30", 7.04}, {"Sch 40 / STD / 40S", 8.18}, {"Sch 60", 10.31},
               {"Sch 80 / XS / 80S", 12.70}, {"Sch 100", 15.09}, {"Sch 120", 18.26}, {"Sch 140", 20.62}, {"XXS", 22.23},
               {"Sch 160", 23.01}}},
        {"10", {{"5S", 3.40}, {"10S", 4.19}, {"Sch 20", 6.35}, {"Sch 30", 7.80}, {"Sch 40 / STD / 40S", 9.27},
                {"Sch 60 / XS / 80S", 12.70}, {"Sch 80", 15.09}, {"Sch 100", 18.26}, {"Sch 120", 21.44}, {"Sch 140 / XXS", 25.40},
                {"Sch 160", 28.58}}},
        {"12", {{"5S", 3.96}, {"10S", 4.57}, {"Sch 20", 6.35}, {"Sch 30", 8.38}, {"STD / 40S", 9.53}, {"Sch 40", 10.31},
                {"XS / 80S", 12.70}, {"Sch 60", 14.27}, {"Sch 80", 17.48}, {"Sch 100", 21.44}, {"Sch 120 / XXS", 25.40},
                {"Sch 140", 28.58}, {"Sch 160", 33.32}}},
        {"14", {{"5S", 3.96}, {"10S", 4.78}, {"Sch 10", 6.35}, {"Sch 20", 7.92}, {"Sch 30 / STD", 9.53}, {"Sch 40", 11.13},
                {"XS", 12.70}, {"Sch 60", 15.09}, {"Sch 80", 19.05}, {"Sch 100", 23.83}, {"Sch 120", 27.79}, {"Sch 140", 31.75},
                {"Sch 160", 35.71}}},
        {"16", {{"5S", 4.19}, {"10S", 4.78}, {"Sch 10", 6.35}, {"Sch 20", 7.92}, {"Sch 30 / STD", 9.53}, {"Sch 40 / XS", 12.70},
                {"Sch 60", 16.66}, {"Sch 80", 21.44}, {"Sch 100", 26.19}, {"Sch 120", 30.96}, {"Sch 140", 36.53},
                {"Sch 160", 40.49}}},
        {"18", {{"5S", 4.19}, {"10S", 4.78}, {"Sch 10", 6.35}, {"Sch 20", 7.92}, {"STD", 9.53}, {"Sch 30", 11.13}, {"XS", 12.70},
                {"Sch 40", 14.27}, {"Sch 60", 19.05}, {"Sch 80", 23.83}, {"Sch 100", 29.36}, {"Sch 120", 34.93},
                {"Sch 140", 39.67}, {"Sch 160", 45.24}}},
        {"20", {{"5S", 4.78}, {"10S", 5.54}, {"Sch 10", 6.35}, {"Sch 20 / STD", 9.53}, {"Sch 30 / XS", 12.70}, {"Sch 40", 15.09},
                {"Sch 60", 20.62}, {"Sch 80", 26.19}, {"Sch 100", 32.54}, {"Sch 120", 38.10}, {"Sch 140", 44.45},
                {"Sch 160", 50.01}}},
        {"22", {{"5S", 4.78}, {"10S", 5.54}, {"Sch 10", 6.35}, {"Sch 20 / STD", 9.53}, {"Sch 30 / XS", 12.70}, {"Sch 60", 22.23},
                {"Sch 80", 28.58}, {"Sch 100", 34.93}, {"Sch 120", 41.28}, {"Sch 140", 47.63}, {"Sch 160", 53.98}}},
        {"24", {{"5S", 5.54}, {"Sch 10 / 10S", 6.35}, {"Sch 20 / STD", 9.53}, {"XS", 12.70}, {"Sch 30", 14.27},
                {"Sch 40", 17.48}, {"Sch 60", 24.61}, {"Sch 80", 30.96}, {"Sch 100", 38.89}, {"Sch 120", 46.02},
                {"Sch 140", 52.37}, {"Sch 160", 59.54}}},
        {"26", {{"Sch 10", 7.92}, {"STD", 9.53}, {"Sch 20 / XS", 12.70}}},
        {"28", {{"Sch 10", 7.92}, {"STD", 9.53}, {"Sch 20 / XS", 12.70}, {"Sch 30", 15.88}}},
        {"30", {{"5S", 6.35}, {"Sch 10 / 10S", 7.92}, {"STD", 9.53}, {"Sch 20 / XS", 12.70}, {"Sch 30", 15.88}}},
        {"32", {{"Sch 10", 7.92}, {"STD", 9.53}, {"Sch 20 / XS", 12.70}, {"Sch 30", 15.88}, {"Sch 40", 17.48}}},
        {"34", {{"Sch 10", 7.92}, {"STD", 9.53}, {"Sch 20 / XS", 12.70}, {"Sch 30", 15.88}, {"Sch 40", 17.48}}},
        {"36", {{"Sch 10", 7.92}, {"STD", 9.53}, {"Sch 20 / XS", 12.70}, {"Sch 30", 15.88}, {"Sch 40", 19.05}}},
        {"40", {{"STD", 9.53}, {"XS", 12.70}}},
        {"42", {{"STD", 9.53}, {"XS", 12.70}}},
        {"48", {{"STD", 9.53}, {"XS", 12.70}}},
    };
    return rows;
}

const AsmeRow* asmeRow(const std::string& nps) {
    for (const AsmeRow& row : asmeTable()) {
        if (row.nps == nps) {
            return &row;
        }
    }
    return nullptr;
}

// The wall thicknesses steel pipe is made in (EN 10220, the preferred series), mm.
const std::vector<double>& steelWalls() {
    static const std::vector<double> walls = {1.6, 1.8, 2.0, 2.3, 2.6, 2.9, 3.2, 3.6, 4.0, 4.5, 5.0, 5.6, 6.3, 7.1,
                                              8.0, 8.8, 10.0, 11.0, 12.5, 14.2, 16.0, 17.5, 20.0, 22.2, 25.0, 28.0,
                                              30.0, 32.0, 36.0, 40.0, 45.0, 50.0, 55.0, 60.0, 65.0};
    return walls;
}

// The usual wall of steel pipe of a nominal size: DIN 2448 (seamless) "normal" walls, as EN 10216
// and EN 10217 keep them; DIN 2458 (welded) has 5.9 at DN 200.
double normalWall(int dn, bool welded) {
    static const std::map<int, double> walls = {
        {6, 1.6},   {8, 1.8},   {10, 1.8},  {15, 2.0},  {20, 2.3},  {25, 2.6},   {32, 2.6},   {40, 2.6},
        {50, 2.9},  {65, 2.9},  {80, 3.2},  {90, 3.6},  {100, 3.6}, {125, 4.0},  {150, 4.5},  {200, 6.3},
        {250, 6.3}, {300, 7.1}, {350, 8.0}, {400, 8.8}, {450, 10.0}, {500, 11.0}, {550, 12.5}, {600, 12.5},
        {650, 12.5}, {700, 14.2}, {750, 14.2}, {800, 16.0}, {850, 16.0}, {900, 17.5}, {1000, 20.0}, {1050, 20.0},
        {1200, 22.2}};
    if (welded && dn == 200) {
        return 5.9;
    }
    const auto found = walls.find(dn);
    return found != walls.end() ? found->second : 0.0;
}

// The usual wall of stainless pipe by EN ISO 1127 (thin, for process lines).
double stainlessWall(double outside) {
    return outside <= 13.5 ? 1.6 : outside <= 219.1 ? 2.0 : outside <= 323.9 ? 2.6 : outside <= 406.4 ? 3.2 : 4.0;
}

struct Threaded {
    int dn;
    double light, medium, heavy;  // EN 10255 series L, M and H
};
const std::vector<Threaded>& threadedPipes() {  // EN 10255 (DIN 2440, DIN 2441), outside 165.1 at DN 150
    static const std::vector<Threaded> rows = {
        {6, 1.8, 2.0, 2.6},   {8, 2.0, 2.3, 2.9},   {10, 2.0, 2.3, 2.9},  {15, 2.3, 2.6, 3.2},  {20, 2.3, 2.6, 3.2},
        {25, 2.9, 3.2, 4.0},  {32, 2.9, 3.2, 4.0},  {40, 2.9, 3.2, 4.0},  {50, 3.2, 3.6, 4.5},  {65, 3.2, 3.6, 4.5},
        {80, 3.6, 4.0, 5.0},  {100, 4.0, 4.5, 5.4}, {125, 0.0, 5.0, 5.4}, {150, 0.0, 5.0, 5.4}};
    return rows;
}

struct Food {
    int dn;
    double outside, wall;
};
const std::vector<Food>& foodPipes() {  // DIN 11850 series 2, for DIN 11851 and DIN 11864 fittings
    static const std::vector<Food> rows = {{10, 13.0, 1.5}, {15, 19.0, 1.5},  {20, 23.0, 1.5},  {25, 29.0, 1.5},
                                           {32, 35.0, 1.5}, {40, 41.0, 1.5},  {50, 53.0, 1.5},  {65, 70.0, 2.0},
                                           {80, 85.0, 2.0}, {100, 104.0, 2.0}, {125, 129.0, 2.0}, {150, 154.0, 2.0}};
    return rows;
}

struct Copper {
    double outside, wall;  // the usual wall (EN 1057, R250 half hard)
};
const std::vector<Copper>& copperPipes() {
    static const std::vector<Copper> rows = {{6, 1.0},    {8, 1.0},    {10, 1.0},   {12, 1.0},  {15, 1.0},
                                             {18, 1.0},   {22, 1.0},   {28, 1.0},   {35, 1.2},  {42, 1.2},
                                             {54, 1.5},   {64, 2.0},   {76.1, 2.0}, {88.9, 2.0}, {108, 2.5},
                                             {133, 3.0},  {159, 3.0},  {219, 4.0},  {267, 5.0}};
    return rows;
}

// Precision steel tube for hydraulics (EN 10305-4, E235 +N): its outsides and the walls made.
struct Precision {
    double outside;
    std::vector<double> walls;
};
const std::vector<Precision>& precisionTubes() {
    static const std::vector<Precision> rows = {
        {6, {1.0, 1.5}},           {8, {1.0, 1.5, 2.0}},      {10, {1.0, 1.5, 2.0}},     {12, {1.0, 1.5, 2.0}},
        {14, {1.5, 2.0}},          {15, {1.5, 2.0}},          {16, {1.5, 2.0, 2.5, 3.0}}, {18, {1.5, 2.0, 2.5}},
        {20, {2.0, 2.5, 3.0}},     {22, {1.5, 2.0, 2.5, 3.0}}, {25, {2.0, 2.5, 3.0, 4.0}}, {28, {2.0, 2.5, 3.0}},
        {30, {2.5, 3.0, 4.0}},     {35, {2.5, 3.0, 4.0}},     {38, {3.0, 4.0, 5.0}},     {42, {3.0, 4.0}}};
    return rows;
}

// Plastic pipe goes by its outside and SDR (outside / wall): PE 100 by EN 12201 / ISO 4427,
// PVC-U by EN ISO 1452.
const std::vector<double>& peOutsides() {
    static const std::vector<double> sizes = {16,  20,  25,  32,  40,  50,  63,  75,  90,  110, 125, 140, 160,
                                              180, 200, 225, 250, 280, 315, 355, 400, 450, 500, 560, 630};
    return sizes;
}
const std::vector<double>& pvcOutsides() {
    static const std::vector<double> sizes = {12,  16,  20,  25,  32,  40,  50,  63,  75,  90,  110, 125,
                                              140, 160, 200, 225, 250, 280, 315, 355, 400, 450, 500, 630};
    return sizes;
}

// The wall of a plastic pipe of an SDR: the outside over the SDR, rounded up to 0.1 mm (no
// thinner than the standard's least wall).
double sdrWall(double outside, double sdr, double least) {
    return std::max(least, std::ceil(outside / sdr * 10.0 - 1e-9) / 10.0);
}

// The highest nominal pressure (bar) at most 'pressure'.
double nominalPressure(double pressure) {
    static const double steps[] = {2.5, 3.2, 4.0, 5.0, 6.0, 8.0, 10.0, 12.5, 16.0, 20.0, 25.0, 32.0};
    double best = 0.0;
    for (const double step : steps) {
        if (step <= pressure + 1e-6) {
            best = step;
        }
    }
    return best;
}

std::string npsName(const std::string& nps) { return "NPS " + nps; }

}  // namespace

// --- kinds and standards --------------------------------------------------------------------

const std::vector<PipingKindEntry>& pipingKinds() {
    static const std::vector<PipingKindEntry> kinds = {
        {PipingKind::Pipe, "pipe", "Pipe"},       {PipingKind::Elbow, "elbow", "Elbow"},
        {PipingKind::Tee, "tee", "Tee"},          {PipingKind::Reducer, "reducer", "Reducer"},
        {PipingKind::Cap, "cap", "Cap"},          {PipingKind::StubEnd, "stub_end", "Stub end"},
        {PipingKind::Flange, "flange", "Flange"}, {PipingKind::Gasket, "gasket", "Gasket"},
        {PipingKind::Studs, "studs", "Stud bolts"}, {PipingKind::Valve, "valve", "Valve"},
        {PipingKind::Support, "support", "Pipe support"},
        {PipingKind::PlasticFitting, "plastic_fitting", "Plastic fitting"},
        {PipingKind::ThreadedFitting, "threaded_fitting", "Threaded fitting"},
        {PipingKind::PressFitting, "press_fitting", "Press fitting"},
        {PipingKind::ConeFitting, "cone_fitting", "24° cone fitting"},
        {PipingKind::Hose, "hose", "Hydraulic hose"},
        {PipingKind::BentPipe, "bent_pipe", "Bent pipe"},
        {PipingKind::Olet, "olet", "Branch outlet (olet)"},
        {PipingKind::Insulation, "insulation", "Pipe insulation"},
        {PipingKind::ExpansionJoint, "expansion_joint", "Expansion joint"},
        {PipingKind::Instrument, "instrument", "Instrument"},
        {PipingKind::RackMember, "rack_member", "Pipe rack member"},
        {PipingKind::Equipment, "equipment", "Equipment"},
        {PipingKind::Spring, "spring", "Spring support"},
        {PipingKind::Tray, "tray", "Cable tray"},
        {PipingKind::TrayFitting, "tray_fitting", "Cable tray fitting"},
        {PipingKind::TraySupport, "tray_support", "Cable tray support"},
        {PipingKind::AccessPlatform, "access_platform", "Platform"},
        {PipingKind::AccessStair, "access_stair", "Stair"},
        {PipingKind::AccessLadder, "access_ladder", "Fixed ladder"},
        {PipingKind::AccessRail, "access_rail", "Guard rail"},
        {PipingKind::Duct, "duct", "Duct"},
        {PipingKind::DuctFitting, "duct_fitting", "Duct fitting"},
        {PipingKind::DuctDamper, "duct_damper", "Damper"},
        {PipingKind::DuctTerminal, "duct_terminal", "Air outlet"},
        {PipingKind::DuctHanger, "duct_hanger", "Duct hanger"},
        {PipingKind::PanelEnclosure, "panel_enclosure", "Enclosure"},
        {PipingKind::DinRail, "panel_rail", "DIN rail"},
        {PipingKind::WireDuct, "panel_duct", "Wiring duct"},
        {PipingKind::PanelDevice, "panel_device", "Modular device"},
        {PipingKind::PowerUnit, "power_unit", "Hydraulic power unit"},
        {PipingKind::LinearRail, "linear_rail", "Profile rail"},
        {PipingKind::LinearCarriage, "linear_carriage", "Ball carriage"},
        {PipingKind::BallScrew, "linear_screw", "Ball screw"},
        {PipingKind::BallNut, "linear_nut", "Ball nut"},
        {PipingKind::ScrewSupport, "linear_support", "Screw support"},
        {PipingKind::LinearPlate, "linear_plate", "Plate"},
        {PipingKind::DriveMotor, "drive_motor", "Three-phase motor"},
        {PipingKind::ServoMotor, "drive_servo", "Servo motor"},
        {PipingKind::JawCoupling, "drive_coupling", "Jaw coupling"},
        {PipingKind::PlanetaryGearbox, "drive_gearbox", "Planetary gearbox"},
        {PipingKind::InductiveSensor, "sensor_inductive", "Inductive sensor"},
        {PipingKind::CapacitiveSensor, "sensor_capacitive", "Capacitive sensor"},
        {PipingKind::PositionSwitch, "sensor_limit", "Position switch"},
        {PipingKind::PhotoSensor, "sensor_optical", "Photoelectric sensor"},
        {PipingKind::CylinderSensor, "sensor_magnetic", "Cylinder sensor"},
        {PipingKind::RotaryEncoder, "sensor_encoder", "Rotary encoder"}};
    return kinds;
}

const PipingKindEntry* findPipingKind(const std::string& id) {
    for (const PipingKindEntry& entry : pipingKinds()) {
        if (id == entry.id) {
            return &entry;
        }
    }
    return nullptr;
}

const std::vector<PipeStandard>& pipeStandards() {
    static const std::vector<PipeStandard> standards = {
        {"en10220", "EN 10220 / ISO 4200 - steel (EN 10216, EN 10217)", "EN 10220", "steel"},
        {"asme-b36.10", "ASME B36.10M - steel, schedules", "ASME B36.10M", "steel"},
        {"asme-b36.19", "ASME B36.19M - stainless, schedules", "ASME B36.19M", "stainless"},
        {"iso1127", "EN ISO 1127 - stainless (EN 10216-5, EN 10217-7)", "EN ISO 1127", "stainless"},
        {"din11850", "DIN 11850 - stainless, food and pharma (series 2)", "DIN 11850", "stainless"},
        {"en10255", "EN 10255 - threaded steel (DIN 2440, DIN 2441)", "EN 10255", "steel"},
        {"en1057", "EN 1057 - copper", "EN 1057", "copper"},
        {"en10305-4", "EN 10305-4 - precision steel tube for hydraulics", "EN 10305-4", "steel"},
        {"en12201", "EN 12201 / ISO 4427 - PE 100", "EN 12201", "pe"},
        {"iso1452", "EN ISO 1452 - PVC-U", "EN ISO 1452", "pvc"},
    };
    return standards;
}

const PipeStandard* findPipeStandard(const std::string& id) {
    for (const PipeStandard& standard : pipeStandards()) {
        if (id == standard.id) {
            return &standard;
        }
    }
    return nullptr;
}

const std::vector<NominalSize>& nominalSizes() {
    static const std::vector<NominalSize> sizes = {
        {6, "1/8", 10.2, 10.3},      {8, "1/4", 13.5, 13.7},      {10, "3/8", 17.2, 17.1},     {15, "1/2", 21.3, 21.3},
        {20, "3/4", 26.9, 26.7},     {25, "1", 33.7, 33.4},       {32, "1-1/4", 42.4, 42.2},   {40, "1-1/2", 48.3, 48.3},
        {50, "2", 60.3, 60.3},       {65, "2-1/2", 76.1, 73.0},   {80, "3", 88.9, 88.9},       {90, "3-1/2", 101.6, 101.6},
        {100, "4", 114.3, 114.3},    {125, "5", 139.7, 141.3},    {150, "6", 168.3, 168.3},    {200, "8", 219.1, 219.1},
        {250, "10", 273.0, 273.1},   {300, "12", 323.9, 323.8},   {350, "14", 355.6, 355.6},   {400, "16", 406.4, 406.4},
        {450, "18", 457.0, 457.0},   {500, "20", 508.0, 508.0},   {550, "22", 559.0, 559.0},   {600, "24", 610.0, 610.0},
        {650, "26", 660.0, 660.0},   {700, "28", 711.0, 711.0},   {750, "30", 762.0, 762.0},   {800, "32", 813.0, 813.0},
        {850, "34", 864.0, 864.0},   {900, "36", 914.0, 914.0},   {1000, "40", 1016.0, 1016.0}, {1050, "42", 1067.0, 1067.0},
        {1200, "48", 1219.0, 1219.0}};
    return sizes;
}

std::vector<PipeSize> pipeSizes(const std::string& standard) {
    std::vector<PipeSize> out;
    const auto dnName = [](int dn) { return "DN" + std::to_string(dn); };
    if (standard == "en10220" || standard == "iso1127") {
        for (const NominalSize& n : nominalSizes()) {
            if (n.isoOutside > 0.0 && (standard == "en10220" || n.dn <= 600)) {
                out.push_back({dnName(n.dn), n.dn, n.nps, n.isoOutside});
            }
        }
    } else if (standard == "asme-b36.10" || standard == "asme-b36.19") {
        for (const NominalSize& n : nominalSizes()) {
            const AsmeRow* row = asmeRow(n.nps);
            if (row == nullptr) {
                continue;
            }
            // Stainless (B36.19M) only where an S schedule is made: 5S, 10S, 40S, 80S.
            if (standard == "asme-b36.19" && std::none_of(row->walls.begin(), row->walls.end(), [](const Scheduled& s) {
                    const std::string names = s.names;
                    return names.find("5S") != std::string::npos || names.find("0S") != std::string::npos;
                })) {
                continue;
            }
            out.push_back({npsName(n.nps), n.dn, n.nps, n.asmeOutside});
        }
    } else if (standard == "en10255") {
        for (const Threaded& t : threadedPipes()) {
            for (const NominalSize& n : nominalSizes()) {
                if (n.dn == t.dn) {
                    out.push_back({dnName(n.dn), n.dn, n.nps, n.dn == 150 ? 165.1 : n.isoOutside});
                }
            }
        }
    } else if (standard == "din11850") {
        for (const Food& f : foodPipes()) {
            out.push_back({dnName(f.dn), f.dn, "", f.outside});
        }
    } else if (standard == "en1057") {
        for (const Copper& c : copperPipes()) {
            out.push_back({number(c.outside), 0, "", c.outside});
        }
    } else if (standard == "en10305-4") {
        for (const Precision& p : precisionTubes()) {
            out.push_back({number(p.outside), 0, "", p.outside});
        }
    } else if (standard == "en12201") {
        for (const double d : peOutsides()) {
            out.push_back({number(d), 0, "", d});
        }
    } else if (standard == "iso1452") {
        for (const double d : pvcOutsides()) {
            out.push_back({number(d), 0, "", d});
        }
    }
    return out;
}

std::optional<PipeSize> findPipeSize(const std::string& standard, const std::string& size) {
    for (const PipeSize& each : pipeSizes(standard)) {
        if (each.name == size) {
            return each;
        }
    }
    return std::nullopt;
}

std::vector<PipeWall> pipeWalls(const std::string& standard, const std::string& sizeName) {
    std::vector<PipeWall> out;
    const auto size = findPipeSize(standard, sizeName);
    if (!size) {
        return out;
    }
    const double od = size->outside;
    // A series of walls with the usual one moved to the front.
    const auto series = [&](double usual, double least, double most) {
        if (usual > 0.0) {
            out.push_back({number(usual), usual, 0.0});
        }
        for (const double wall : steelWalls()) {
            if (wall >= least - 1e-9 && wall <= most + 1e-9 && std::fabs(wall - usual) > 1e-9) {
                out.push_back({number(wall), wall, 0.0});
            }
        }
    };
    if (standard == "en10220") {
        // EN 10220: from about 0.5 % to a quarter of the outside, as the mills roll them.
        series(normalWall(size->dn, false), od <= 60.3 ? 1.6 : od <= 168.3 ? 2.0 : od <= 406.4 ? 2.6 : 4.0,
               std::min(65.0, od * 0.25));
    } else if (standard == "iso1127") {
        series(stainlessWall(od), 1.0, std::min(od <= 60.3 ? 5.0 : od <= 168.3 ? 8.0 : 12.5, od * 0.2));
        // EN ISO 1127 also keeps 1.0 and 1.2 for the smallest.
        if (od <= 33.7) {
            out.insert(out.begin() + 1, {{"1", 1.0, 0.0}, {"1.2", 1.2, 0.0}});
        }
    } else if (standard == "asme-b36.10" || standard == "asme-b36.19") {
        const AsmeRow* row = asmeRow(size->nps);
        if (row == nullptr) {
            return out;
        }
        const bool stainless = standard == "asme-b36.19";
        for (const Scheduled& s : row->walls) {
            std::string names = s.names;
            if (stainless) {
                // Only the S schedules: 5S, 10S, 40S, 80S.
                std::string kept;
                std::istringstream parts(names);
                for (std::string part; std::getline(parts, part, '/');) {
                    while (!part.empty() && part.front() == ' ') part.erase(0, 1);
                    while (!part.empty() && part.back() == ' ') part.pop_back();
                    if (part.size() >= 2 && part.back() == 'S' && std::isdigit(static_cast<unsigned char>(part.front()))) {
                        kept += (kept.empty() ? "" : " / ") + part;
                    }
                }
                if (kept.empty()) {
                    continue;
                }
                names = kept;
            } else {
                // The carbon steel names: no S schedules.
                std::string kept;
                std::istringstream parts(names);
                for (std::string part; std::getline(parts, part, '/');) {
                    while (!part.empty() && part.front() == ' ') part.erase(0, 1);
                    while (!part.empty() && part.back() == ' ') part.pop_back();
                    if (!(part.size() >= 2 && part.back() == 'S' && std::isdigit(static_cast<unsigned char>(part.front())))) {
                        kept += (kept.empty() ? "" : " / ") + part;
                    }
                }
                if (kept.empty()) {
                    continue;
                }
                names = kept;
            }
            out.push_back({names, s.wall, 0.0});
        }
        // The usual one first: Sch 40 (STD over NPS 10), 10S for stainless.
        const auto usual = std::find_if(out.begin(), out.end(), [&](const PipeWall& w) {
            if (stainless) {
                return w.name.find("10S") != std::string::npos;
            }
            return w.name.find(size->nps == "12" || std::atof(size->nps.c_str()) > 10.0 ? "STD" : "Sch 40") != std::string::npos;
        });
        if (usual != out.end()) {
            std::rotate(out.begin(), usual, usual + 1);
        }
    } else if (standard == "en10255") {
        for (const Threaded& t : threadedPipes()) {
            if (t.dn == size->dn) {
                out.push_back({"M " + number(t.medium), t.medium, 0.0});
                if (t.light > 0.0) out.push_back({"L " + number(t.light), t.light, 0.0});
                out.push_back({"H " + number(t.heavy), t.heavy, 0.0});
            }
        }
    } else if (standard == "din11850") {
        for (const Food& f : foodPipes()) {
            if (f.dn == size->dn) {
                out.push_back({number(f.wall), f.wall, 0.0});
                for (const double other : {1.0, 2.0, 2.6}) {
                    if (std::fabs(other - f.wall) > 1e-9) out.push_back({number(other), other, 0.0});
                }
            }
        }
    } else if (standard == "en10305-4") {
        for (const Precision& p : precisionTubes()) {
            if (std::fabs(p.outside - od) < 1e-9) {
                for (const double w : p.walls) out.push_back({number(w), w, 0.0});
            }
        }
    } else if (standard == "en1057") {
        for (const Copper& c : copperPipes()) {
            if (std::fabs(c.outside - od) < 1e-9) {
                out.push_back({number(c.wall), c.wall, 0.0});
                for (const double other : {0.6, 0.8, 1.0, 1.2, 1.5, 2.0, 2.5, 3.0, 4.0, 5.0}) {
                    if (std::fabs(other - c.wall) > 1e-9 && other >= od * 0.04 && other <= od * 0.12) {
                        out.push_back({number(other), other, 0.0});
                    }
                }
            }
        }
    } else if (standard == "en12201") {
        // PE 100: MRS 10 MPa with a design factor of 1.25, so PN = 16 / (SDR - 1) MPa.
        for (const double sdr : {11.0, 17.0, 26.0, 33.0, 21.0, 13.6, 9.0, 7.4}) {
            const double wall = sdrWall(od, sdr, 2.0);
            if (wall > od * 0.2) {
                continue;
            }
            const double pn = nominalPressure(160.0 / (sdr - 1.0));
            out.push_back({"SDR " + number(sdr) + " (PN " + number(pn) + ")", wall, pn});
        }
    } else if (standard == "iso1452") {
        // PVC-U: MRS 25 MPa, design factor 2.5 up to 90 mm and 2.0 over it.
        for (const double sdr : {21.0, 26.0, 33.0, 41.0, 17.0, 13.6, 11.0}) {
            const double wall = sdrWall(od, sdr, 1.5);
            const double sigma = od <= 90.0 ? 10.0 : 12.5;
            const double pn = nominalPressure(20.0 * sigma / (sdr - 1.0));
            out.push_back({"SDR " + number(sdr) + " (PN " + number(pn) + ")", wall, pn});
        }
    }
    return out;
}

// --- ends -----------------------------------------------------------------------------------

const char* endId(EndKind kind) {
    switch (kind) {
        case EndKind::Plain: return "plain";
        case EndKind::BevelIso: return "bevel-iso";
        case EndKind::BevelAsme: return "bevel-asme";
        case EndKind::JBevel: return "j-bevel";
        case EndKind::Threaded: return "threaded";
    }
    return "plain";
}

const char* endName(EndKind kind) {
    switch (kind) {
        case EndKind::Plain: return "Plain (square cut)";
        case EndKind::BevelIso: return "V bevel 30° (EN ISO 9692-1)";
        case EndKind::BevelAsme: return "Bevel 37.5° (ASME B16.25)";
        case EndKind::JBevel: return "J bevel (U groove)";
        case EndKind::Threaded: return "Pipe thread (ISO 7-1)";
    }
    return "";
}

std::optional<EndKind> endFrom(const std::string& id) {
    for (const EndKind kind : {EndKind::Plain, EndKind::BevelIso, EndKind::BevelAsme, EndKind::JBevel, EndKind::Threaded}) {
        if (id == endId(kind)) {
            return kind;
        }
    }
    return std::nullopt;
}

EndProfile endProfile(EndKind kind, double outside, double wall) {
    const double ro = outside / 2.0, ri = ro - wall;
    EndProfile out;
    const auto square = [&] { out.points = {{ri, 0.0}, {ro, 0.0}}; };
    const double deg = kPi / 180.0;
    switch (kind) {
        case EndKind::Plain:
        case EndKind::Threaded:
            square();
            break;
        case EndKind::BevelIso: {
            // Up to 3 mm the edges are only squared (1.2.1, I butt); then a V of 60° (30° a side)
            // with a 1 mm root face.
            if (wall <= 3.0) {
                square();
                break;
            }
            const double land = 1.0;
            out.points = {{ri, 0.0}, {ri + land, 0.0}, {ro, (wall - land) * std::tan(30.0 * deg)}};
            break;
        }
        case EndKind::BevelAsme: {
            // B16.25: square up to 3 mm (a slight chamfer is allowed), 37.5° with a 1.6 mm land up to
            // 22 mm, and over 22 mm 37.5° for the first 19 mm from the bore, then 10°.
            if (wall <= 3.0) {
                square();
                break;
            }
            const double land = 1.6;
            if (wall <= 22.0) {
                out.points = {{ri, 0.0}, {ri + land, 0.0}, {ro, (wall - land) * std::tan(37.5 * deg)}};
            } else {
                const double knee = (19.0 - land) * std::tan(37.5 * deg);
                out.points = {{ri, 0.0}, {ri + land, 0.0}, {ri + 19.0, knee}, {ro, knee + (wall - 19.0) * std::tan(10.0 * deg)}};
            }
            break;
        }
        case EndKind::JBevel: {
            // A J: land 1.6 mm, a radius of 6 mm (3 mm for walls up to 20 mm) at its root, then 10°
            // out to the outside. Below 10 mm a J makes no sense: a 37.5° bevel instead.
            if (wall < 10.0) {
                return endProfile(EndKind::BevelAsme, outside, wall);
            }
            const double land = 1.6, radius = wall <= 20.0 ? 3.0 : 6.0;
            // From the land's edge the groove's bottom bends from running along the pipe round
            // to the flank, which leans 10° from the end's plane: an arc about a centre on the
            // end's plane, 'radius' further out.
            const double cx = ri + land + radius;
            std::vector<Point2> points = {{ri, 0.0}, {ri + land, 0.0}};
            const int steps = 8;
            for (int i = 1; i <= steps; ++i) {
                const double theta = (180.0 - 80.0 * i / steps) * deg;
                points.push_back({cx + radius * std::cos(theta), radius * std::sin(theta)});
            }
            const Point2 last = points.back();
            points.push_back({ro, last.y + (ro - last.x) * std::tan(10.0 * deg)});
            out.points = std::move(points);
            break;
        }
    }
    return out;
}

std::optional<PipeThread> pipeThread(int dn) {
    static const std::map<int, PipeThread> threads = {
        {6, {"R 1/8", 9.728, 25.4 / 28.0, 6.5}},      {8, {"R 1/4", 13.157, 25.4 / 19.0, 9.7}},
        {10, {"R 3/8", 16.662, 25.4 / 19.0, 10.1}},   {15, {"R 1/2", 20.955, 25.4 / 14.0, 13.2}},
        {20, {"R 3/4", 26.441, 25.4 / 14.0, 14.5}},   {25, {"R 1", 33.249, 25.4 / 11.0, 16.8}},
        {32, {"R 1 1/4", 41.910, 25.4 / 11.0, 19.1}}, {40, {"R 1 1/2", 47.803, 25.4 / 11.0, 19.1}},
        {50, {"R 2", 59.614, 25.4 / 11.0, 23.4}},     {65, {"R 2 1/2", 75.184, 25.4 / 11.0, 26.7}},
        {80, {"R 3", 87.884, 25.4 / 11.0, 29.8}},     {100, {"R 4", 113.030, 25.4 / 11.0, 35.8}},
        {125, {"R 5", 138.430, 25.4 / 11.0, 40.1}},   {150, {"R 6", 163.830, 25.4 / 11.0, 40.1}}};
    const auto found = threads.find(dn);
    if (found == threads.end()) {
        return std::nullopt;
    }
    return found->second;
}

double pipeMassPerMetre(double outside, double wall, double density) {
    return kPi * (outside - wall) * wall * 1e-6 * density;
}

// --- fields, names and parts ----------------------------------------------------------------

namespace {

PipingField choiceField(std::string id, std::string label, std::vector<std::string> options = {}) {
    PipingField field;
    field.id = std::move(id);
    field.label = std::move(label);
    field.options = std::move(options);
    return field;
}
PipingField numberField(std::string id, std::string label, double low, double high, std::string unit) {
    PipingField field = choiceField(std::move(id), std::move(label));
    field.number = true;
    field.low = low;
    field.high = high;
    field.unit = std::move(unit);
    return field;
}

std::vector<PipingField> pipeFields(const PipingChoice& chosen) {
    std::vector<PipingField> fields;
    const auto pick = [&](PipingField& field, const std::string& fallback) {
        const auto given = chosen.find(field.id);
        if (given != chosen.end() &&
            (field.number || std::find(field.options.begin(), field.options.end(), given->second) != field.options.end())) {
            field.value = given->second;
        } else {
            field.value = fallback.empty() && !field.options.empty() ? field.options.front() : fallback;
        }
    };
    PipingField standard = choiceField("standard", "Standard");
    for (const PipeStandard& s : pipeStandards()) standard.options.push_back(s.id);
    pick(standard, "en10220");
    fields.push_back(standard);

    PipingField size = choiceField("size", "Size");
    for (const PipeSize& s : pipeSizes(standard.value)) size.options.push_back(s.name);
    const bool plastic = standard.value == "en12201" || standard.value == "iso1452";
    const std::string usualSize = standard.value.rfind("asme", 0) == 0 ? "NPS 2"
                                  : standard.value == "en1057"         ? "22"
                                  : plastic                            ? "63"
                                                                       : "DN50";
    pick(size, std::find(size.options.begin(), size.options.end(), usualSize) != size.options.end() ? usualSize : "");
    fields.push_back(size);

    PipingField wall = choiceField("wall", plastic ? "SDR" : "Wall");
    for (const PipeWall& w : pipeWalls(standard.value, size.value)) wall.options.push_back(w.name);
    pick(wall, "");
    fields.push_back(wall);

    std::vector<std::string> ends;
    if (standard.value == "en10255") {
        ends = {endId(EndKind::Threaded), endId(EndKind::Plain), endId(EndKind::BevelIso)};
    } else if (plastic || standard.value == "en1057" || standard.value == "din11850") {
        ends = {endId(EndKind::Plain)};
    } else {
        ends = {endId(standard.value.rfind("asme", 0) == 0 ? EndKind::BevelAsme : EndKind::BevelIso), endId(EndKind::Plain),
                endId(standard.value.rfind("asme", 0) == 0 ? EndKind::BevelIso : EndKind::BevelAsme), endId(EndKind::JBevel)};
    }
    PipingField first = choiceField("end1", "First end", ends);
    pick(first, "");
    fields.push_back(first);
    PipingField second = choiceField("end2", "Second end", ends);
    pick(second, first.value);
    fields.push_back(second);

    PipingField length = numberField("length", "Length", 1.0, 24000.0, "mm");
    pick(length, "1000");
    fields.push_back(length);
    // Holes for branches set on or into it (a route's olets and stub-ins): "y ax az d;..." - how
    // far along, the direction out (in the pipe's X and Z) and the diameter.
    PipingField holes = choiceField("holes", "Holes");
    const auto given = chosen.find("holes");
    holes.options = {given != chosen.end() ? given->second : std::string()};
    holes.value = holes.options.front();
    if (!holes.value.empty()) fields.push_back(holes);
    return fields;
}

std::string valueOf(const std::vector<PipingField>& fields, const std::string& id) {
    for (const PipingField& field : fields) {
        if (field.id == id) {
            return field.value;
        }
    }
    return {};
}

}  // namespace

// --- butt-welding fittings -----------------------------------------------------------------

const std::vector<FittingStandard>& fittingStandards() {
    static const std::vector<FittingStandard> standards = {
        {"en10253-2", "EN 10253-2 - steel (EN 10220 sizes)", "EN 10253-2", "en10220"},
        {"asme-b16.9", "ASME B16.9 - steel (B36.10M schedules)", "ASME B16.9", "asme-b36.10"},
        {"en10253-4", "EN 10253-4 - stainless (EN ISO 1127 sizes)", "EN 10253-4", "iso1127"},
        {"mss-sp43", "MSS SP-43 / ASME B16.9 - stainless (5S, 10S, 40S, 80S)", "MSS SP-43", "asme-b36.19"},
    };
    return standards;
}

namespace {

const FittingStandard* findFittingStandard(const std::string& id) {
    for (const FittingStandard& standard : fittingStandards()) {
        if (id == standard.id) {
            return &standard;
        }
    }
    return nullptr;
}

// ASME B16.9 (and MSS SP-43 to NPS 24), mm.
const std::vector<ButtWeldSizes>& buttWeldTable() {
    static const std::vector<ButtWeldSizes> rows = {
        // nps     LR90  LR45 SR90  3D90  3D45  teeC teeM cap  stubL stubS lap  R
        {"1/2", 38, 16, 0, 0, 0, 25, 25, 25, 76, 51, 35, 3},
        {"3/4", 38, 19, 0, 57, 24, 29, 29, 25, 76, 51, 43, 3},
        {"1", 38, 22, 25, 76, 31, 38, 38, 38, 102, 51, 51, 3},
        {"1-1/4", 48, 25, 32, 95, 39, 48, 48, 38, 102, 51, 64, 5},
        {"1-1/2", 57, 29, 38, 114, 47, 57, 57, 38, 102, 51, 73, 6},
        {"2", 76, 35, 51, 152, 63, 64, 64, 38, 152, 64, 92, 8},
        {"2-1/2", 95, 44, 64, 190, 79, 76, 76, 38, 152, 64, 105, 8},
        {"3", 114, 51, 76, 229, 95, 86, 86, 51, 152, 64, 127, 10},
        {"3-1/2", 133, 57, 89, 267, 111, 95, 95, 64, 152, 76, 140, 10},
        {"4", 152, 64, 102, 305, 127, 105, 105, 64, 152, 76, 157, 11},
        {"5", 190, 79, 127, 381, 157, 124, 124, 76, 203, 76, 186, 11},
        {"6", 229, 95, 152, 457, 189, 143, 143, 89, 203, 89, 216, 13},
        {"8", 305, 127, 203, 610, 252, 178, 178, 102, 203, 102, 270, 13},
        {"10", 381, 159, 254, 762, 316, 216, 216, 127, 254, 127, 324, 13},
        {"12", 457, 190, 305, 914, 378, 254, 254, 152, 254, 152, 381, 13},
        {"14", 533, 222, 356, 1067, 441, 279, 279, 165, 305, 152, 413, 13},
        {"16", 610, 254, 406, 1219, 505, 305, 305, 178, 305, 152, 470, 13},
        {"18", 686, 286, 457, 1372, 568, 343, 343, 203, 305, 152, 533, 13},
        {"20", 762, 318, 508, 1524, 632, 381, 381, 229, 305, 152, 584, 13},
        {"22", 838, 343, 559, 1676, 694, 419, 419, 254, 305, 152, 641, 13},
        {"24", 914, 381, 610, 1829, 757, 432, 432, 267, 305, 152, 692, 13},
        {"26", 991, 406, 0, 1981, 821, 495, 495, 267, 0, 0, 0, 0},
        {"28", 1067, 438, 0, 2134, 883, 521, 521, 267, 0, 0, 0, 0},
        {"30", 1143, 470, 0, 2286, 946, 559, 559, 267, 0, 0, 0, 0},
        {"32", 1219, 502, 0, 2438, 1010, 597, 597, 267, 0, 0, 0, 0},
        {"34", 1295, 533, 0, 2591, 1073, 635, 635, 267, 0, 0, 0, 0},
        {"36", 1372, 565, 0, 2743, 1135, 673, 673, 267, 0, 0, 0, 0},
        {"40", 1524, 632, 0, 3048, 1264, 749, 749, 305, 0, 0, 0, 0},
        {"42", 1600, 660, 0, 3200, 1326, 762, 711, 305, 0, 0, 0, 0},
        {"48", 1829, 759, 0, 3658, 1516, 889, 838, 343, 0, 0, 0, 0},
    };
    return rows;
}

// ASME B16.9 reducing outlet tees: run, outlet, C, M.
struct TeeRow {
    const char* run;
    const char* branch;
    double c, m;
};
const std::vector<TeeRow>& teeTable() {
    static const std::vector<TeeRow> rows = {
        {"3/4", "1/2", 29, 29}, {"1", "1/2", 38, 38}, {"1", "3/4", 38, 38}, {"1-1/4", "1/2", 48, 48},
        {"1-1/4", "3/4", 48, 48}, {"1-1/4", "1", 48, 48}, {"1-1/2", "1/2", 57, 57}, {"1-1/2", "3/4", 57, 57},
        {"1-1/2", "1", 57, 57}, {"1-1/2", "1-1/4", 57, 57}, {"2", "3/4", 64, 44}, {"2", "1", 64, 51},
        {"2", "1-1/4", 64, 57}, {"2", "1-1/2", 64, 60}, {"2-1/2", "1", 76, 57}, {"2-1/2", "1-1/4", 76, 64},
        {"2-1/2", "1-1/2", 76, 67}, {"2-1/2", "2", 76, 70}, {"3", "1-1/4", 86, 70}, {"3", "1-1/2", 86, 73},
        {"3", "2", 86, 76}, {"3", "2-1/2", 86, 83}, {"3-1/2", "1-1/2", 95, 79}, {"3-1/2", "2", 95, 83},
        {"3-1/2", "2-1/2", 95, 89}, {"3-1/2", "3", 95, 92}, {"4", "1-1/2", 105, 86}, {"4", "2", 105, 89},
        {"4", "2-1/2", 105, 95}, {"4", "3", 105, 98}, {"4", "3-1/2", 105, 102}, {"5", "2", 124, 105},
        {"5", "2-1/2", 124, 108}, {"5", "3", 124, 111}, {"5", "3-1/2", 124, 114}, {"5", "4", 124, 117},
        {"6", "2-1/2", 143, 121}, {"6", "3", 143, 124}, {"6", "3-1/2", 143, 127}, {"6", "4", 143, 130},
        {"6", "5", 143, 137}, {"8", "3-1/2", 178, 152}, {"8", "4", 178, 156}, {"8", "5", 178, 162},
        {"8", "6", 178, 168}, {"10", "4", 216, 184}, {"10", "5", 216, 191}, {"10", "6", 216, 194},
        {"10", "8", 216, 203}, {"12", "5", 254, 216}, {"12", "6", 254, 219}, {"12", "8", 254, 229},
        {"12", "10", 254, 241}, {"14", "6", 279, 238}, {"14", "8", 279, 248}, {"14", "10", 279, 257},
        {"14", "12", 279, 270}, {"16", "6", 305, 264}, {"16", "8", 305, 273}, {"16", "10", 305, 283},
        {"16", "12", 305, 295}, {"16", "14", 305, 305}, {"18", "8", 343, 298}, {"18", "10", 343, 308},
        {"18", "12", 343, 321}, {"18", "14", 343, 330}, {"18", "16", 343, 330}, {"20", "8", 381, 324},
        {"20", "10", 381, 333}, {"20", "12", 381, 346}, {"20", "14", 381, 356}, {"20", "16", 381, 356},
        {"20", "18", 381, 368}, {"22", "10", 419, 359}, {"22", "12", 419, 371}, {"22", "14", 419, 381},
        {"22", "16", 419, 381}, {"22", "18", 419, 394}, {"22", "20", 419, 406}, {"24", "10", 432, 384},
        {"24", "12", 432, 397}, {"24", "14", 432, 406}, {"24", "16", 432, 406}, {"24", "18", 432, 419},
        {"24", "20", 432, 432}, {"24", "22", 432, 432}, {"26", "12", 495, 422}, {"26", "14", 495, 432},
        {"26", "16", 495, 432}, {"26", "18", 495, 444}, {"26", "20", 495, 457}, {"26", "22", 495, 470},
        {"26", "24", 495, 483}, {"28", "12", 521, 448}, {"28", "14", 521, 457}, {"28", "16", 521, 457},
        {"28", "18", 521, 470}, {"28", "20", 521, 483}, {"28", "22", 521, 495}, {"28", "24", 521, 508},
        {"28", "26", 521, 521}, {"30", "10", 559, 460}, {"30", "12", 559, 473}, {"30", "14", 559, 483},
        {"30", "16", 559, 483}, {"30", "18", 559, 495}, {"30", "20", 559, 508}, {"30", "22", 559, 521},
        {"30", "24", 559, 533}, {"30", "26", 559, 546}, {"30", "28", 559, 546}, {"32", "14", 597, 508},
        {"32", "16", 597, 508}, {"32", "18", 597, 521}, {"32", "20", 597, 533}, {"32", "22", 597, 546},
        {"32", "24", 597, 559}, {"32", "26", 597, 572}, {"32", "28", 597, 572}, {"32", "30", 597, 584},
        {"34", "16", 635, 533}, {"34", "18", 635, 546}, {"34", "20", 635, 559}, {"34", "22", 635, 572},
        {"34", "24", 635, 584}, {"34", "26", 635, 597}, {"34", "28", 635, 597}, {"34", "30", 635, 610},
        {"34", "32", 635, 622}, {"36", "16", 673, 559}, {"36", "18", 673, 572}, {"36", "20", 673, 584},
        {"36", "22", 673, 597}, {"36", "24", 673, 610}, {"36", "26", 673, 622}, {"36", "28", 673, 622},
        {"36", "30", 673, 635}, {"36", "32", 673, 648}, {"36", "34", 673, 660}, {"40", "18", 749, 622},
        {"40", "20", 749, 635}, {"40", "22", 749, 648}, {"40", "24", 749, 660}, {"40", "26", 749, 673},
        {"40", "28", 749, 673}, {"40", "30", 749, 698}, {"40", "32", 749, 711}, {"40", "34", 749, 724},
        {"40", "36", 749, 737}, {"42", "16", 762, 635}, {"42", "18", 762, 648}, {"42", "20", 762, 660},
        {"42", "22", 762, 660}, {"42", "24", 762, 660}, {"42", "26", 762, 698}, {"42", "28", 762, 698},
        {"42", "30", 762, 711}, {"42", "32", 762, 711}, {"42", "34", 762, 711}, {"42", "36", 762, 711},
        {"42", "40", 762, 711}, {"48", "22", 889, 737}, {"48", "24", 889, 737}, {"48", "26", 889, 762},
        {"48", "28", 889, 762}, {"48", "30", 889, 762}, {"48", "32", 889, 787}, {"48", "34", 889, 787},
        {"48", "36", 889, 787}, {"48", "40", 889, 813}, {"48", "42", 889, 813},
    };
    return rows;
}

// ASME B16.9 concentric and eccentric reducers: large end, small end, H.
struct ReducerRow {
    const char* large;
    const char* small;
    double h;
};
const std::vector<ReducerRow>& reducerTable() {
    static const std::vector<ReducerRow> rows = {
        {"3/4", "1/2", 38}, {"1", "1/2", 51}, {"1", "3/4", 51}, {"1-1/4", "1/2", 51}, {"1-1/4", "3/4", 51},
        {"1-1/4", "1", 51}, {"1-1/2", "1/2", 64}, {"1-1/2", "3/4", 64}, {"1-1/2", "1", 64}, {"1-1/2", "1-1/4", 64},
        {"2", "3/4", 76}, {"2", "1", 76}, {"2", "1-1/4", 76}, {"2", "1-1/2", 76}, {"2-1/2", "1", 89},
        {"2-1/2", "1-1/4", 89}, {"2-1/2", "1-1/2", 89}, {"2-1/2", "2", 89}, {"3", "1-1/4", 89}, {"3", "1-1/2", 89},
        {"3", "2", 89}, {"3", "2-1/2", 89}, {"3-1/2", "1-1/4", 102}, {"3-1/2", "1-1/2", 102}, {"3-1/2", "2", 102},
        {"3-1/2", "2-1/2", 102}, {"3-1/2", "3", 102}, {"4", "1-1/2", 102}, {"4", "2", 102}, {"4", "2-1/2", 102},
        {"4", "3", 102}, {"4", "3-1/2", 102}, {"5", "2", 127}, {"5", "2-1/2", 127}, {"5", "3", 127},
        {"5", "3-1/2", 127}, {"5", "4", 127}, {"6", "2-1/2", 140}, {"6", "3", 140}, {"6", "3-1/2", 140},
        {"6", "4", 140}, {"6", "5", 140}, {"8", "3-1/2", 152}, {"8", "4", 152}, {"8", "5", 152}, {"8", "6", 152},
        {"10", "4", 178}, {"10", "5", 178}, {"10", "6", 178}, {"10", "8", 178}, {"12", "5", 203}, {"12", "6", 203},
        {"12", "8", 203}, {"12", "10", 203}, {"14", "6", 330}, {"14", "8", 330}, {"14", "10", 330}, {"14", "12", 330},
        {"16", "8", 356}, {"16", "10", 356}, {"16", "12", 356}, {"16", "14", 356}, {"18", "10", 381},
        {"18", "12", 381}, {"18", "14", 381}, {"18", "16", 381}, {"20", "12", 508}, {"20", "14", 508},
        {"20", "16", 508}, {"20", "18", 508}, {"22", "14", 508}, {"22", "16", 508}, {"22", "18", 508},
        {"22", "20", 508}, {"24", "16", 508}, {"24", "18", 508}, {"24", "20", 508}, {"24", "22", 508},
        {"26", "18", 610}, {"26", "20", 610}, {"26", "22", 610}, {"26", "24", 610}, {"28", "18", 610},
        {"28", "20", 610}, {"28", "24", 610}, {"28", "26", 610}, {"30", "20", 610}, {"30", "24", 610},
        {"30", "26", 610}, {"30", "28", 610}, {"32", "24", 610}, {"32", "26", 610}, {"32", "28", 610},
        {"32", "30", 610}, {"34", "24", 610}, {"34", "26", 610}, {"34", "30", 610}, {"34", "32", 610},
        {"36", "24", 610}, {"36", "26", 610}, {"36", "30", 610}, {"36", "32", 610}, {"36", "34", 610},
        {"40", "30", 610}, {"40", "32", 610}, {"40", "34", 610}, {"40", "36", 610},
    };
    return rows;
}

double npsInches(const std::string& nps) {
    // "1-1/2" = 1.5, "3/4" = 0.75, "2" = 2.
    double whole = 0.0, num = 0.0, den = 1.0;
    const std::size_t dash = nps.find('-');
    std::string fraction = nps;
    if (dash != std::string::npos) {
        whole = std::atof(nps.substr(0, dash).c_str());
        fraction = nps.substr(dash + 1);
    }
    const std::size_t slash = fraction.find('/');
    if (slash == std::string::npos) {
        return whole + std::atof(fraction.c_str());
    }
    num = std::atof(fraction.substr(0, slash).c_str());
    den = std::atof(fraction.substr(slash + 1).c_str());
    return whole + (den > 0.0 ? num / den : 0.0);
}

}  // namespace

const ButtWeldSizes* buttWeldSizes(const std::string& nps) {
    for (const ButtWeldSizes& row : buttWeldTable()) {
        if (nps == row.nps) {
            return &row;
        }
    }
    return nullptr;
}

std::optional<std::array<double, 2>> reducingTee(const std::string& run, const std::string& branch) {
    if (run == branch) {
        if (const ButtWeldSizes* row = buttWeldSizes(run)) {
            return std::array<double, 2>{row->teeRun, row->teeOutlet};
        }
        return std::nullopt;
    }
    for (const TeeRow& row : teeTable()) {
        if (run == row.run && branch == row.branch) {
            return std::array<double, 2>{row.c, row.m};
        }
    }
    return std::nullopt;
}

std::optional<double> reducerLength(const std::string& large, const std::string& small) {
    for (const ReducerRow& row : reducerTable()) {
        if (large == row.large && small == row.small) {
            return row.h;
        }
    }
    return std::nullopt;
}

namespace {

// --- building blocks of the parts ---

using Vec3 = std::array<double, 3>;
Vec3 add(const Vec3& a, const Vec3& b, double k = 1.0) { return {a[0] + k * b[0], a[1] + k * b[1], a[2] + k * b[2]}; }
Vec3 cross(const Vec3& a, const Vec3& b) {
    return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
}
Vec3 sub(const Vec3& a, const Vec3& b) { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }
Vec3 scaled(const Vec3& a, double k) { return {a[0] * k, a[1] * k, a[2] * k}; }
double dot(const Vec3& a, const Vec3& b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
double norm(const Vec3& a) { return std::sqrt(dot(a, a)); }
Vec3 unitOf(const Vec3& a) {
    const double l = norm(a);
    return l > 1e-12 ? Vec3{a[0] / l, a[1] / l, a[2] / l} : Vec3{0, 0, 0};
}
// Any unit vector square to a unit 'axis'.
Vec3 squareTo(const Vec3& axis) {
    const Vec3 helper = std::fabs(axis[2]) < 0.9 ? Vec3{0, 0, 1} : Vec3{1, 0, 0};
    Vec3 x = cross(helper, axis);
    const double l = std::sqrt(x[0] * x[0] + x[1] * x[1] + x[2] * x[2]);
    return {x[0] / l, x[1] / l, x[2] / l};
}
// A plane through 'origin' facing 'normal' (unit).
SketchFrame frameAt(const Vec3& origin, const Vec3& normal) {
    SketchFrame frame;
    frame.origin = origin;
    frame.normal = normal;
    frame.x = squareTo(normal);
    frame.y = cross(normal, frame.x);
    return frame;
}
// A plane through 'origin' that holds 'axis' (its y) and 'radial' (its x).
SketchFrame frameAlong(const Vec3& origin, const Vec3& axis, const Vec3& radial) {
    SketchFrame frame;
    frame.origin = origin;
    frame.x = radial;
    frame.y = axis;
    frame.normal = cross(radial, axis);
    return frame;
}

FeatureId sketchOn(Document& part, const SketchFrame& frame, Sketch sketch) {
    sketch.frame = frame;
    Feature feature;
    feature.type = FeatureType::Sketch;
    feature.sketch = std::move(sketch);
    return part.addFeature(std::move(feature));
}
Sketch discs(const std::vector<std::pair<Point2, double>>& circles) {
    Sketch sketch;
    for (const auto& [centre, radius] : circles) {
        sketch.circles.push_back({centre, radius});
    }
    return sketch;
}
void extrudeOn(Document& part, const SketchFrame& frame, Sketch sketch, double depth, bool cut = false) {
    const FeatureId id = sketchOn(part, frame, std::move(sketch));
    Feature feature;
    feature.type = cut ? FeatureType::Cut : FeatureType::Extrude;
    feature.sketches = {id};
    feature.params = {{"depth", depth}};
    part.addFeature(std::move(feature));
}
// Turns a closed outline drawn on 'frame' about the line through 'through' along 'direction'
// (sketch coordinates) by 'angle' degrees.
void revolveOn(Document& part, const SketchFrame& frame, Sketch sketch, Point2 through, Point2 direction, double angle,
               bool cut = false) {
    const FeatureId id = sketchOn(part, frame, std::move(sketch));
    Feature feature;
    feature.type = FeatureType::Revolve;
    feature.sketches = {id};
    feature.params = {{"angle", angle}, {"axisX", through.x}, {"axisY", through.y}, {"axisDirX", direction.x},
                      {"axisDirY", direction.y}};
    if (cut) {
        feature.params["cut"] = 1.0;
    }
    part.addFeature(std::move(feature));
}
Sketch outline(const std::vector<Point2>& points) {
    Sketch sketch;
    for (std::size_t i = 0; i < points.size(); ++i) {
        const Point2& a = points[i];
        const Point2& b = points[(i + 1) % points.size()];
        if (std::hypot(b.x - a.x, b.y - a.y) > 1e-9) {
            sketch.lines.push_back({a, b});
        }
    }
    return sketch;
}

// Prepares a welding end: what its bevel takes away, turned about the end's axis. 'axis' points
// from the end into the part.
void bevelEnd(Document& part, const Vec3& centre, const Vec3& axis, double outside, double wall, EndKind kind) {
    const EndProfile profile = endProfile(kind, outside, wall);
    if (profile.points.size() < 3 || kind == EndKind::Threaded) {
        return;  // square
    }
    // From where the bevel starts on the end's face, along the bevel and past the outside, back over
    // the end.
    std::vector<Point2> cut;
    std::size_t start = 0;
    while (start + 1 < profile.points.size() && profile.points[start + 1].y <= 1e-9) {
        ++start;
    }
    const double ro = outside / 2.0;
    for (std::size_t i = start; i < profile.points.size(); ++i) {
        cut.push_back(profile.points[i]);
    }
    const Point2 last = cut.back();
    const Point2 before = cut[cut.size() - 2];
    const double slope = (last.y - before.y) / std::max(1e-9, last.x - before.x);
    const double past = std::max(1.0, wall * 0.2);
    cut.push_back({ro + past, last.y + slope * past});
    cut.push_back({ro + past, -past});
    cut.push_back({cut.front().x, -past});
    revolveOn(part, frameAlong(centre, axis, squareTo(axis)), outline(cut), {0.0, 0.0}, {0.0, 1.0}, 360.0, true);
}

// The material and the properties of a fitting.
void finish(Document& part, const std::string& material, std::map<std::string, std::string> properties) {
    Appearance look;
    look.material = material;
    part.setAppearance(look);
    part.setProperties(std::move(properties));
}


double wallNamed(const std::string& standard, const std::string& size, const std::string& name) {
    for (const PipeWall& w : pipeWalls(standard, size)) {
        if (w.name == name) return w.thickness;
    }
    return 0.0;
}

// The wall of another size of the same line: the same schedule, else that size's usual wall.
std::pair<std::string, double> matchingWall(const std::string& standard, const std::string& size, const std::string& name) {
    const auto walls = pipeWalls(standard, size);
    // Metric walls are numbers: the other size takes its own usual wall.
    const bool scheduled = std::any_of(name.begin(), name.end(), [](char c) { return std::isalpha(static_cast<unsigned char>(c)) != 0; });
    if (!scheduled) {
        if (walls.empty()) return {"", 0.0};
        return {walls.front().name, walls.front().thickness};
    }
    for (const PipeWall& w : walls) {
        if (w.name == name) return {w.name, w.thickness};
    }
    // A schedule named in a combined name ("Sch 40 / STD").
    const std::string head = name.substr(0, name.find(" /"));
    for (const PipeWall& w : walls) {
        if (w.name.find(head) != std::string::npos) return {w.name, w.thickness};
    }
    if (walls.empty()) return {"", 0.0};
    return {walls.front().name, walls.front().thickness};
}

const std::vector<std::string>& angleOptions() {
    static const std::vector<std::string> angles = {"90", "45", "180", "60", "30", "15"};
    return angles;
}
const std::vector<std::string>& radiusOptions() {
    static const std::vector<std::string> radii = {"lr", "sr", "3d", "5d"};
    return radii;
}

std::string nameOfSize(const FittingStandard& standard, const PipeSize& size, const std::string& wallName, double wall) {
    if (std::string(standard.pipe).rfind("asme", 0) == 0) {
        return size.name + " " + wallName.substr(0, wallName.find(" /"));
    }
    return number(size.outside) + " x " + number(wall);
}

bool metric(const FittingStandard& standard) { return std::string(standard.pipe).rfind("asme", 0) != 0; }

}  // namespace

namespace {

struct PanelDeviceType {
    const char* id;
    const char* name;
    double width;   // mm across the rail (a module, TE, is 17.5)
    double height;  // mm up the plate
    double depth;   // mm out from the rail
    bool modular;   // the stepped DIN 43880 shape (its front 45 mm tall), else a box
    std::uint32_t colour;
};
const std::vector<PanelDeviceType>& panelDeviceTypes() {
    static const std::vector<PanelDeviceType> types = {
        {"mcb_1p", "Circuit breaker 1P", 17.5, 90.0, 70.0, true, 0xFFF0F0F0},
        {"mcb_2p", "Circuit breaker 2P", 35.0, 90.0, 70.0, true, 0xFFF0F0F0},
        {"mcb_3p", "Circuit breaker 3P", 52.5, 90.0, 70.0, true, 0xFFF0F0F0},
        {"mcb_4p", "Circuit breaker 4P", 70.0, 90.0, 70.0, true, 0xFFF0F0F0},
        {"rcd_2p", "Residual current device 2P", 35.0, 90.0, 70.0, true, 0xFFF0F0F0},
        {"rcd_4p", "Residual current device 4P", 70.0, 90.0, 70.0, true, 0xFFF0F0F0},
        {"rcbo", "RCBO 1P+N", 35.0, 90.0, 70.0, true, 0xFFF0F0F0},
        {"spd", "Surge protective device T1+T2 3P+N", 70.0, 90.0, 70.0, true, 0xFFF0F0F0},
        {"switch_3p", "Main switch 3P", 52.5, 90.0, 70.0, true, 0xFFE0E0E0},
        {"contactor", "Contactor 3P", 45.0, 82.0, 90.0, false, 0xFFDADADA},
        {"motor_cb", "Motor protection circuit breaker", 45.0, 90.0, 80.0, false, 0xFFDADADA},
        {"relay", "Interface relay", 16.0, 80.0, 75.0, false, 0xFF8A8A8A},
        {"psu", "Power supply 24 V DC", 70.0, 90.0, 60.0, true, 0xFFB8B8B8},
        {"plc", "PLC", 105.0, 100.0, 75.0, true, 0xFF5A5A5A},
        {"inovaea", "inovaea module", 70.0, 90.0, 60.0, true, 0xFF2F3A44},
        {"module", "Modular device", 35.0, 90.0, 70.0, true, 0xFFE8E8E8},
        {"terminal", "Terminal 2.5 mm²", 5.2, 50.0, 42.0, false, 0xFFB0B0B0},
        {"terminal_n", "Terminal 2.5 mm² N (blue)", 5.2, 50.0, 42.0, false, 0xFF2F6FD6},
        {"terminal_pe", "Terminal 2.5 mm² PE", 5.2, 50.0, 42.0, false, 0xFF3FA34D},
        {"end_stop", "End stop", 9.5, 40.0, 35.0, false, 0xFF707070}};
    return types;
}
const PanelDeviceType* findPanelDevice(const std::string& id) {
    for (const PanelDeviceType& t : panelDeviceTypes()) {
        if (id == t.id) return &t;
    }
    return nullptr;
}

}  // namespace

std::vector<std::string> panelDeviceIds() {
    std::vector<std::string> ids;
    for (const PanelDeviceType& t : panelDeviceTypes()) ids.push_back(t.id);
    return ids;
}
double panelDeviceHeight(const std::string& device) {
    const PanelDeviceType* t = findPanelDevice(device);
    return t != nullptr ? t->height : 90.0;
}

std::string pipingOptionName(const std::string& field, const std::string& value) {
    if (field == "type" && (value == "1sn" || value == "2sn")) return value == "1sn" ? "EN 853 1SN (one steel braid)" : "EN 853 2SN (two steel braids)";
    if (field == "type" && (value == "4sp" || value == "4sh")) return value == "4sp" ? "EN 856 4SP (four spirals)" : "EN 856 4SH (four spirals, heavy)";
    if (field == "mounting" && (value == "floor" || value == "wall")) return value == "floor" ? "Floor-standing (with plinth)" : "Wall-mounting";
    if (field == "mounting" && (value == "flush" || value == "non-flush")) return value == "flush" ? "Flush" : "Non-flush";
    if (field == "connection") return value == "connector" ? "Connector" : "Cable";
    if (field == "actuator") return value == "plunger" ? "Plunger" : value == "roller plunger" ? "Roller plunger" : "Roller lever";
    if (field == "body") return value == "metal" ? "Metal" : "Plastic";
    if (field == "slot") return value == "T" ? "T-slot" : "C-slot";
    if (field == "flange" && (value == "clamping" || value == "synchro")) return value == "clamping" ? "Clamping flange" : "Synchro flange";
    if (field == "type") {
        static const std::map<std::string, std::string> sensorTypes = {
            {"diffuse", "Diffuse"},           {"background suppression", "Background suppression"}, {"retro-reflective", "Retro-reflective"},
            {"through-beam", "Through-beam"}, {"electronic", "Electronic (magnetoresistive)"},       {"reed", "Reed contact"},
            {"incremental", "Incremental"},   {"absolute singleturn", "Absolute singleturn"},        {"absolute multiturn", "Absolute multiturn"}};
        const auto found = sensorTypes.find(value);
        if (found != sensorTypes.end()) return found->second;
    }
    if (field == "door") return value == "closed" ? "Closed" : "None (the inside shown)";
    if (field == "type" && (value == "flange" || value == "narrow")) return value == "flange" ? "Flanged" : "Narrow";
    if (field == "type" && (value == "fixed" || value == "floating")) return value == "fixed" ? "Fixed (BK)" : "Floating (BF)";
    if (field == "length" && (value == "standard" || value == "long")) return value == "long" ? "Long" : "Standard";
    if (field == "groove") return value == "modelled" ? "Modelled" : "Plain";
    if (field == "mounting" && (value == "foot" || value == "flange")) return value == "foot" ? "Foot (B3)" : "Flange (B5)";
    if (field == "brake") return value == "yes" ? "Yes" : "No";
    if (field == "use") {
        return value == "table"            ? "Table"
               : value == "spacer"         ? "Rail spacer"
               : value == "bracket"        ? "Nut bracket"
               : value == "flag"           ? "Switching flag"
               : value == "sensor bracket" ? "Sensor bracket"
                                           : "Plate";
    }
    if (field == "rail") return value == "ts35x15" ? "TS 35 x 15" : "TS 35 x 7.5";
    if (field == "device") {
        if (const PanelDeviceType* t = findPanelDevice(value)) return t->name;
    }
    if (field == "standard") {
        if (const PipeStandard* standard = findPipeStandard(value)) return standard->name;
        if (const FittingStandard* standard = findFittingStandard(value)) return standard->name;
    }
    if (field == "end1" || field == "end2" || field == "ends") {
        if (const auto end = endFrom(value)) return endName(*end);
    }
    if (field == "radius") {
        if (value == "lr") return "Long radius 1.5D (LR, EN 10253 type 3D)";
        if (value == "sr") return "Short radius 1D (SR, EN 10253 type 2D)";
        if (value == "3d") return "3D (R = 3 x NPS)";
        if (value == "5d") return "5D (R = 5 x NPS)";
    }
    if (field == "angle") return value + "°";
    if (field == "series") {
        if (value == "short") return "Short pattern (ASME B16.10)";
        if (value == "long") return "Long pattern (full bore, ASME B16.10)";
        return value == "15" ? "EN 558 series 15 (long, DIN 3202 F5)" : "EN 558 series 14 (short, DIN 3202 F4)";
    }
    if (field == "type") {
        if (value == "perforated") return "Perforated tray";
        if (value == "solid") return "Solid tray (trunking)";
        if (value == "ladder") return "Cable ladder";
        if (value == "mesh") return "Wire mesh tray";
    }
    if (field == "finish") {
        if (value == "sendzimir") return "Pre-galvanized (Sendzimir, EN 10346)";
        if (value == "hdg") return "Hot-dip galvanized (EN ISO 1461)";
        if (value == "stainless") return "Stainless steel 1.4301";
        if (value == "powder") return "Powder coated RAL 7035";
    }
    if (field == "cover" || field == "online") return value == "yes" ? "Yes" : "No";
    if (field == "fitting") {
        if (value == "flat") return "Flat bend";
        if (value == "up") return "Riser bend, inside (up)";
        if (value == "down") return "Riser bend, outside (down)";
        if (value == "tee") return "Tee";
        if (value == "connector") return "Connector (splice plates)";
    }
    if (field == "support") {
        if (value == "ceiling") return "Ceiling trapeze";
        if (value == "wall") return "Wall bracket";
        if (value == "floor") return "Floor stand";
        if (value == "riser") return "Riser wall fixing";
    }
    if (field == "shape" || field == "branchShape") return value == "rect" ? "Rectangular (EN 1505)" : "Round (spiral, EN 1506)";
    if (field == "silencer") return value == "none" ? "None" : value + " mm";
    if (field == "wind") return value == "none" ? "None" : value + " m/s";
    if (field == "windFrom") return value == "both" ? "Along X and along Z" : value == "x" ? "Along X" : "Along Z";
    if (field == "access") return value == "stair" ? "Stair" : value == "ladder" ? "Fixed ladder" : "None";
    if (field == "landing" || field == "stairLanding") {
        return value == "auto" ? "Every 3 m at most, straight on" : value == "straight" ? "Straight on" : value == "return" ? "Turning back" : "None";
    }
    if (field == "accessSide") return value == "front" ? "In front" : value == "back" ? "At the back" : value == "left" ? "Left" : "Right";
    if (field == "gate") return value == "yes" ? "Yes" : "No";
    if (field == "friction") return value == "none" ? "None" : value == "0.1" ? "0.1 (PTFE slide plates)" : "0.3 (steel on steel)";
    if (field == "material" && value == "galvanized") return "Galvanized steel";
    if (field == "fitting") {
        if (value == "bend") return "Bend";
        if (value == "reducer") return "Reducer";
        if (value == "cap") return "End cap";
        if (value == "silencer") return "Silencer";
    }
    if (field == "damper") return value == "fire" ? "Fire damper (EN 15650)" : value == "motor" ? "Volume damper with actuator" : "Volume damper";
    if (field == "terminal") return value == "grille" ? "Grille" : value == "valve" ? "Disc valve" : "Square ceiling diffuser";
    if (field == "terminals") return value == "auto" ? "By the duct: diffuser, valve or grille" : value == "cap" ? "End caps" : "None";
    if (field == "dampers") return value == "branches" ? "On each branch" : "None";
    if (field == "hangers") return value == "ceiling" ? "From the ceiling" : "None";
    if (field == "airflow") return value + " m³/h";
    if (field == "maxVelocity") return value + " m/s";
    if (field == "hangerSpan") return value + " mm";
    if ((field == "diameter" || field == "small") && !value.empty() && std::isdigit(static_cast<unsigned char>(value[0]))) return "Ø" + value;
    if (field == "floor") return value == "chequer" ? "Chequer plate" : "Grating (press-locked 34 x 38)";
    if (field == "finish" && value == "painted") return "Painted";
    if (field == "rails") {
        if (value == "both") return "Both sides";
        if (value == "left") return "Left";
        if (value == "right") return "Right";
        return "None";
    }
    if (field == "cage") return value == "auto" ? "Automatic above 3 m" : value == "yes" ? "Yes" : "No";
    if (field == "railFront" || field == "railBack" || field == "railLeft" || field == "railRight" || field == "toeBoard") return value == "yes" ? "Yes" : "No";
    if (field == "wallSide") return value == "left" ? "Left (along the route)" : "Right (along the route)";
    if (field == "fillLimit") return value + " %";
    if (field == "rod" || field == "post" || field == "branch") return value + " mm";
    if (field == "type") {
        if (value == "concentric") return "Concentric";
        if (value == "eccentric") return "Eccentric";
    }
    if (field == "standard") {
        if (value == "en1092-1") return "EN 1092-1 - steel flanges, PN";
        if (value == "asme-b16.5") return "ASME B16.5 - flanges NPS 1/2 to 24, Class";
        if (value == "custom") return "Own sizes (flange generator)";
        if (value == "en1514-1") return "EN 1514-1 - flat gaskets for PN flanges";
        if (value == "asme-b16.21") return "ASME B16.21 - flat gaskets for Class flanges";
        if (value == "asme-b16.20") return "ASME B16.20 - ring joint gaskets";
        if (value == "asme-b16.20-sw") return "ASME B16.20 - spiral wound gaskets";
        if (value == "en558") return "EN 558 - PN valves (flanged)";
        if (value == "asme-b16.10") return "ASME B16.10 - Class valves (flanged)";
    }
    if (field == "type") {
        if (value == "11") return "Type 11 - weld neck";
        if (value == "01") return "Type 01 - plate for welding";
        if (value == "02") return "Type 02 - loose plate";
        if (value == "05") return "Type 05 - blind";
        if (value == "12") return "Type 12 - hubbed slip-on";
        if (value == "13") return "Type 13 - hubbed threaded";
        if (value == "wn") return "Weld neck (WN)";
        if (value == "so") return "Slip-on (SO)";
        if (value == "sw") return "Socket welding (SW)";
        if (value == "thd") return "Threaded (THD)";
        if (value == "lj") return "Lap joint (LJ)";
        if (value == "bl") return "Blind (BL)";
        if (value == "plate") return "Plate";
        if (value == "blind") return "Blind";
        if (value == "ibc") return "Inside the bolts (IBC)";
        if (value == "ff") return "Full face (FF)";
        if (value == "octagonal") return "Octagonal ring";
        if (value == "oval") return "Oval ring";
        if (value == "cg") return "With centering ring (CG)";
        if (value == "gate") return "Gate valve";
        if (value == "globe") return "Globe valve";
        if (value == "ball") return "Ball valve";
        if (value == "butterfly") return "Butterfly valve (wafer)";
        if (value == "check") return "Swing check valve";
        if (value == "strainer") return "Y strainer";
        if (value == "flowmeter") return "Magnetic flowmeter (ISO 13359)";
        if (value == "thermometer") return "Dial thermometer in a thermowell";
        if (value == "gauge") return "Pressure gauge with gauge valve";
        if (value == "clamp") return "Pipe clamp with hanger rod";
        if (value == "shoe") return "Pipe shoe";
        if (value == "ubolt") return "U-bolt (DIN 3570)";
        if (value == "cgi") return "With centering and inner ring (CGI)";
    }
    if (field == "facing") {
        if (value == "A") return "Type A - flat face";
        if (value == "B1") return "Type B1 - raised face";
        if (value == "B2") return "Type B2 - raised face, fine finish";
        if (value == "rf") return "Raised face (RF)";
        if (value == "ff") return "Flat face (FF)";
        if (value == "rtj") return "Ring joint (RTJ)";
        if (value == "raised") return "Raised face";
        if (value == "flat") return "Flat face";
        if (value == "C") return "Type C - tongue";
        if (value == "D") return "Type D - groove";
        if (value == "E") return "Type E - spigot";
        if (value == "F") return "Type F - recess";
        if (value == "G") return "Type G - O-ring spigot";
        if (value == "H") return "Type H - O-ring groove";
    }
    if (field == "type") {
        if (value == "pump") return "Centrifugal pump (EN 733)";
        if (value == "variable") return "Variable spring";
        if (value == "constant") return "Constant hanger";
        if (value == "vessel") return "Vertical vessel";
        if (value == "tank") return "Tank";
        if (value == "exchanger") return "Shell and tube heat exchanger";
        if (value == "compressor") return "Compressor";
        if (value == "elbow90") return "Elbow 90°";
        if (value == "elbow45") return "Elbow 45°";
        if (value == "coupler") return "Coupler";
        if (value == "socket") return "Socket (coupling)";
        if (value == "nipple") return "Hexagon nipple";
        if (value == "plug") return "Plug";
        if (value == "union") return "Union";
        if (value == "ballvalve") return "Ball valve (female threads)";
        if (value == "weldolet") return "Weldolet (butt weld)";
        if (value == "sockolet") return "Sockolet (socket weld, 3000)";
        if (value == "thredolet") return "Thredolet (threaded, 3000)";
        if (value == "tee") return "Tee";
        if (value == "reducer") return "Reducer";
        if (value == "cap") return "Cap";
    }
    if (field == "standard") {
        if (value == "pe-ef") return "PE 100 electrofusion (EN 12201-3, EN 1555-3)";
        if (value == "pvc-sc") return "PVC-U solvent cement (EN ISO 1452-3)";
        if (value == "en10242") return "EN 10242 - malleable iron, Rp threads";
        if (value == "en1254-7") return "EN 1254-7 - copper press";
        if (value == "iso8434-1-l") return "ISO 8434-1 / DIN 2353 - 24° cone, light (L)";
        if (value == "iso8434-1-s") return "ISO 8434-1 / DIN 2353 - 24° cone, heavy (S)";
    }
    if (field == "material") {
        if (value == "pe") return "PE 100";
        if (value == "pvc") return "PVC-U";
        if (value == "black") return "Black";
        if (value == "copper") return "Copper";
    }
    if (field == "branches") {
        if (value == "tees") return "Tees";
        if (value == "olets") return "Weldolets on the run pipe";
        if (value == "stub-in") return "Set in (stub-in)";
    }
    if (field == "bends") {
        if (value == "elbows") return "Welded elbows";
        if (value == "bent3d") return "Bent pipe, R = 3 D";
        if (value == "bent5d") return "Bent pipe, R = 5 D";
    }
    if (field == "system") {
        if (value == "butt-weld") return "Steel, butt welded";
        if (value == "pe-ef") return "PE 100, electrofusion";
        if (value == "pvc-sc") return "PVC-U, solvent cement";
        if (value == "threaded") return "Steel tube EN 10255, threaded (EN 10242)";
        if (value == "press") return "Copper EN 1057, press (EN 1254-7)";
        if (value == "hyd-l") return "Hydraulic tube EN 10305-4, 24° cone fittings L";
        if (value == "hyd-s") return "Hydraulic tube EN 10305-4, 24° cone fittings S";
        if (value == "tray") return "Cable tray (EN 61537)";
        if (value == "duct") return "HVAC duct (EN 1505 / EN 1506)";
    }
    if (field == "supports") {
        if (value == "none") return "None";
        if (value == "ceiling") return "Ceiling trapezes (two rods and a strut)";
        if (value == "wall") return "Wall brackets";
        if (value == "floor") return "Floor stands";
        return supportTypeName(value);
    }
    if (field == "supportSpan") {
        if (value == "auto") return "By the pipe (ASME B31.1)";
        return value + " mm";
    }
    if (field == "insulation" || field == "material") {
        if (value == "none") return "None";
        if (value == "mineral-wool") return "Mineral wool";
        if (value == "elastomer") return "Elastomer (closed cell)";
        if (value == "pu-foam") return "PU foam";
    }
    if (field == "service") {
        if (value == "heating") return "Heating, hot water (to 90 °C)";
        if (value == "hot") return "Hot (to 180 °C)";
        if (value == "steam") return "Steam (over 180 °C)";
        if (value == "cold") return "Chilled water";
    }
    if (field == "cladding") {
        if (value == "none") return "None";
        if (value == "aluminium") return "Aluminium sheet";
        if (value == "galvanized") return "Galvanized sheet";
        if (value == "stainless") return "Stainless sheet";
    }
    if (field == "set") return value == "joint" ? "The joint's set with its nuts" : "One stud (threaded)";
    if (field == "medium") {
        if (value == "water") return "Water";
        if (value == "heating water") return "Heating water";
        if (value == "chilled water") return "Chilled water";
        if (value == "steam") return "Steam";
        if (value == "condensate") return "Condensate";
        if (value == "compressed air") return "Compressed air";
        if (value == "gas") return "Gas";
        if (value == "oil") return "Oil";
        if (value == "other") return "Other";
    }
    if (field == "side" && value == "none") return "None";
    if (field == "springs") return value == "auto" ? "Where the pipe moves" : "None";
    if (field == "springType") return value == "variable" ? "Variable" : value == "constant" ? "Constant" : "Variable, constant where it must";
    if (field == "springVariability") return value + " %";
    if (field == "springAbove") return value + " mm";
    if (field == "ndt") return value == "auto" ? "By the code (EN 13480-5 / ASME B31.3)" : value + " %";
    if (field == "series") return value == "S" ? "S (30 mm)" : value == "L" ? "L (120 mm)" : "M (60 mm)";
    if (field == "mount") return value == "base" ? "Support on the steel below" : value == "riser" ? "Riser (two under its clamp)" : "Hanger (from above)";
    if (field == "travel") return value + " mm";
    if (field == "slope") return value == "none" ? "None" : value + " %";
    if (field == "ventsDrains") return value == "add" ? "Add (thredolet and plug)" : value == "valve" ? "Add with a valve (thredolet, nipple, ball valve, plug)" : "None";
    if (field == "temperature") return value == "none" ? "None (no expansion check)" : value + " °C";
    if (field == "rackprofile") return value == "heb" ? "HEB" : value == "ipe" ? "IPE" : "HEA";
    if (field == "racklongitudinal") return value == "all" ? "At every level" : value == "none" ? "None" : "At the top level";
    if (field == "rackbracing") return value == "none" ? "None" : "X bracing in the end bays";
    if (field == "rackbasePlates") return value == "no" ? "No" : "Yes";
    if (field == "designPressure") return value == "none" ? "None (no wall check)" : value + " bar";
    if (field == "designCode") return value == "asme-b31.3" ? "ASME B31.3 (process piping)" : "EN 13480-3 (industrial piping)";
    if (field == "corrosion") return value + " mm";
    if (field == "insulationThickness" && value == "auto") return "By the service and the pipe";
    if (field == "insulationThickness") return value + " mm";
    if (field == "material") {
        if (value == "steel") return "Carbon steel";
        if (value == "stainless") return "Stainless steel";
        if (value == "cast-iron") return "Cast iron";
        if (value == "galvanized") return "Galvanized steel";
    }
    if (field == "end") {
        if (const auto end = endFrom(value)) return endName(*end);
    }
    if (field == "pattern") {
        if (value == "long") return "Long (ASME B16.9)";
        if (value == "short") return "Short (MSS SP-43)";
    }
    return value;
}

namespace {

void pick(PipingField& field, const PipingChoice& chosen, const std::string& fallback = {}) {
    const auto given = chosen.find(field.id);
    const auto offered = [&](const std::string& value) {
        return field.number || std::find(field.options.begin(), field.options.end(), value) != field.options.end();
    };
    if (given != chosen.end() && offered(given->second)) {
        field.value = given->second;
    } else if (!fallback.empty() && offered(fallback)) {
        field.value = fallback;
    } else {
        field.value = field.options.empty() ? fallback : field.options.front();
    }
}

// The sizes of a fitting standard: those of its pipes that B16.9 makes.
std::vector<PipeSize> fittingSizes(const FittingStandard& standard) {
    std::vector<PipeSize> out;
    for (const PipeSize& size : pipeSizes(standard.pipe)) {
        if (!size.nps.empty() && buttWeldSizes(size.nps) != nullptr) {
            out.push_back(size);
        }
    }
    return out;
}

std::vector<PipingField> fittingFields(PipingKind kind, const PipingChoice& chosen) {
    std::vector<PipingField> fields;
    PipingField standard = choiceField("standard", "Standard");
    for (const FittingStandard& each : fittingStandards()) standard.options.push_back(each.id);
    pick(standard, chosen, "en10253-2");
    fields.push_back(standard);
    const FittingStandard& fs = *findFittingStandard(standard.value);
    const std::vector<PipeSize> sizes = fittingSizes(fs);

    PipingField size = choiceField("size", "Size");
    for (const PipeSize& each : sizes) {
        const ButtWeldSizes* row = buttWeldSizes(each.nps);
        bool made = true;
        if (kind == PipingKind::StubEnd) {
            made = row->stubLong > 0.0;
        } else if (kind == PipingKind::Reducer) {
            made = std::any_of(sizes.begin(), sizes.end(),
                               [&](const PipeSize& small) { return reducerLength(each.nps, small.nps).has_value(); });
        }
        if (made) size.options.push_back(each.name);
    }
    pick(size, chosen, metric(fs) ? "DN100" : "NPS 4");
    fields.push_back(size);
    const PipeSize chosenSize = *findPipeSize(fs.pipe, size.value);

    if (kind == PipingKind::Tee || kind == PipingKind::Reducer) {
        PipingField other = kind == PipingKind::Tee ? choiceField("branch", "Branch") : choiceField("small", "Small end");
        for (const PipeSize& each : sizes) {
            const bool made = kind == PipingKind::Tee ? reducingTee(chosenSize.nps, each.nps).has_value()
                                                      : reducerLength(chosenSize.nps, each.nps).has_value();
            if (made) other.options.push_back(each.name);
        }
        // Largest first: an equal tee, the next size down for a reducer.
        std::reverse(other.options.begin(), other.options.end());
        pick(other, chosen);
        fields.push_back(other);
    }

    PipingField wall = choiceField("wall", "Wall");
    for (const PipeWall& each : pipeWalls(fs.pipe, size.value)) wall.options.push_back(each.name);
    pick(wall, chosen);
    fields.push_back(wall);

    const ButtWeldSizes* row = buttWeldSizes(chosenSize.nps);
    if (kind == PipingKind::Elbow) {
        PipingField angle = choiceField("angle", "Angle", angleOptions());
        // Any other angle up to 180° is cut from an elbow (as a route needs it).
        if (const auto given = chosen.find("angle"); given != chosen.end()) {
            const double a = std::atof(given->second.c_str());
            if (a > 0.0 && a <= 180.0 && std::find(angle.options.begin(), angle.options.end(), given->second) == angle.options.end()) {
                angle.options.push_back(given->second);
            }
        }
        pick(angle, chosen, "90");
        fields.push_back(angle);
        PipingField radius = choiceField("radius", "Radius");
        for (const std::string& id : radiusOptions()) {
            if ((id == "sr" && row->shortRadius90 <= 0.0) || (id == "3d" && row->threeD90 <= 0.0)) {
                continue;
            }
            radius.options.push_back(id);
        }
        pick(radius, chosen, "lr");
        fields.push_back(radius);
    } else if (kind == PipingKind::Reducer) {
        PipingField type = choiceField("type", "Type", {"concentric", "eccentric"});
        pick(type, chosen);
        fields.push_back(type);
    } else if (kind == PipingKind::StubEnd) {
        PipingField pattern = choiceField("pattern", "Pattern", {"long", "short"});
        pick(pattern, chosen);
        fields.push_back(pattern);
    }
    const EndKind usual = metric(fs) ? EndKind::BevelIso : EndKind::BevelAsme;
    PipingField ends = choiceField("ends", "Ends",
                                   {endId(usual), endId(EndKind::Plain),
                                    endId(usual == EndKind::BevelIso ? EndKind::BevelAsme : EndKind::BevelIso), endId(EndKind::JBevel)});
    pick(ends, chosen);
    fields.push_back(ends);
    return fields;
}

// What a fitting's fields resolve to.
struct Resolved {
    const FittingStandard* standard = nullptr;
    PipeSize size, other;
    std::string wallName, otherWallName;
    double wall = 0.0, otherWall = 0.0;
    const ButtWeldSizes* row = nullptr;
    EndKind end = EndKind::Plain;
    PipingChoice values;
};

std::optional<Resolved> resolve(PipingKind kind, const PipingChoice& chosen, std::string* error) {
    Resolved out;
    for (const PipingField& field : fittingFields(kind, chosen)) out.values[field.id] = field.value;
    out.standard = findFittingStandard(out.values["standard"]);
    const auto size = out.standard ? findPipeSize(out.standard->pipe, out.values["size"]) : std::nullopt;
    if (!size) {
        refuse(error, "no such standard or size");
        return std::nullopt;
    }
    out.size = *size;
    out.row = buttWeldSizes(size->nps);
    out.wallName = out.values["wall"];
    out.wall = wallNamed(out.standard->pipe, size->name, out.wallName);
    if (!(out.wall > 0.0) || out.wall * 2.0 >= size->outside) {
        refuse(error, "no such wall");
        return std::nullopt;
    }
    const std::string otherId = kind == PipingKind::Tee ? "branch" : "small";
    if (out.values.count(otherId) != 0) {
        const auto other = findPipeSize(out.standard->pipe, out.values[otherId]);
        if (!other) {
            refuse(error, "no such " + otherId + " size");
            return std::nullopt;
        }
        out.other = *other;
        const auto [name, wall] = matchingWall(out.standard->pipe, other->name, out.wallName);
        out.otherWallName = name;
        out.otherWall = wall;
    }
    out.end = endFrom(out.values["ends"]).value_or(EndKind::Plain);
    return out;
}

constexpr double kDeg = kPi / 180.0;

// An elbow's bend radius and the straight run at each end (a 45° long radius elbow of B16.9 is a
// little longer than its arc).
std::pair<double, double> elbowRadius(const Resolved& r, double angle, const std::string& radius) {
    const double inches = npsInches(r.size.nps);
    const bool en = metric(*r.standard);
    double bend = 0.0, table45 = 0.0;
    if (radius == "lr") {
        bend = en ? (inches < 1.0 ? 38.1 : 1.5 * inches * 25.4) : r.row->longRadius90;
        table45 = r.row->longRadius45;
    } else if (radius == "sr") {
        bend = en ? inches * 25.4 : r.row->shortRadius90;
    } else if (radius == "3d") {
        bend = en ? 3.0 * inches * 25.4 : r.row->threeD90;
        table45 = r.row->threeD45;
    } else {
        bend = 5.0 * inches * 25.4;
    }
    double straight = 0.0;
    if (std::fabs(angle - 45.0) < 1e-9 && table45 > 0.0) {
        straight = std::max(0.0, table45 - bend * std::tan(22.5 * kDeg));
    }
    return {bend, straight};
}

std::map<std::string, std::string> fittingProperties(const Resolved& r, const std::string& name) {
    std::map<std::string, std::string> properties;
    properties["Description"] = name;
    properties["Standard"] = r.standard->short_;
    properties["Size"] = r.size.name;
    properties["Outside diameter"] = number(r.size.outside);
    properties["Wall"] = number(r.wall);
    properties["Ends"] = endName(r.end);
    return properties;
}

const char* materialOf(const Resolved& r) {
    const PipeStandard* pipe = findPipeStandard(r.standard->pipe);
    return pipe != nullptr ? pipe->material : "steel";
}

std::string fittingName(PipingKind kind, const Resolved& r) {
    const std::string sizes = nameOfSize(*r.standard, r.size, r.wallName, r.wall);
    const std::string by = std::string(" ") + r.standard->short_ + " - ";
    switch (kind) {
        case PipingKind::Elbow: {
            const std::string radius = r.values.at("radius");
            const std::string kindName = radius == "lr" ? "LR" : radius == "sr" ? "SR" : radius == "3d" ? "3D" : "5D";
            return "Elbow " + r.values.at("angle") + "° " + kindName + by + sizes;
        }
        case PipingKind::Tee:
            if (r.other.name == r.size.name) return "Tee" + by + sizes;
            return "Tee reducing" + by + sizes + " / " + nameOfSize(*r.standard, r.other, r.otherWallName, r.otherWall);
        case PipingKind::Reducer:
            return std::string("Reducer ") + r.values.at("type") + by + sizes + " / " +
                   nameOfSize(*r.standard, r.other, r.otherWallName, r.otherWall);
        case PipingKind::Cap: return "Cap" + by + sizes;
        case PipingKind::StubEnd: return std::string("Stub end ") + r.values.at("pattern") + by + sizes;
        default: break;
    }
    return {};
}

// --- the fittings themselves ---

std::optional<Document> makeElbow(const Resolved& r, std::string* error) {
    const double angle = std::atof(r.values.at("angle").c_str());
    const auto [bend, straight] = elbowRadius(r, angle, r.values.at("radius"));
    const double ro = r.size.outside / 2.0, ri = ro - r.wall;
    if (!(bend > ro)) {
        refuse(error, "the bend is tighter than the pipe");
        return std::nullopt;
    }
    Document part(DocumentType::Part, fittingName(PipingKind::Elbow, r));
    const Sketch ring = discs({{{0.0, 0.0}, ro}, {{0.0, 0.0}, ri}});
    // In along +Y from the origin, a straight run, then the bend towards +X about an axis along Z.
    if (straight > 1e-6) {
        extrudeOn(part, frameAt({0, 0, 0}, {0, 1, 0}), ring, straight);
    }
    SketchFrame start;
    start.origin = {0.0, straight, 0.0};
    start.x = {1, 0, 0};
    start.y = {0, 0, -1};
    start.normal = {0, 1, 0};
    revolveOn(part, start, ring, {bend, 0.0}, {0.0, 1.0}, angle);
    const double a = angle * kDeg;
    const Vec3 bendEnd{bend - bend * std::cos(a), straight + bend * std::sin(a), 0.0};
    const Vec3 tangent{std::sin(a), std::cos(a), 0.0};
    if (straight > 1e-6) {
        extrudeOn(part, frameAt(bendEnd, tangent), ring, straight);
    }
    const Vec3 end = add(bendEnd, tangent, straight);
    bevelEnd(part, {0, 0, 0}, {0, 1, 0}, r.size.outside, r.wall, r.end);
    bevelEnd(part, end, {-tangent[0], -tangent[1], -tangent[2]}, r.size.outside, r.wall, r.end);
    auto properties = fittingProperties(r, part.name());
    properties["Bend radius"] = number(bend);
    properties["Angle"] = r.values.at("angle");
    finish(part, materialOf(r), properties);
    return part;
}

std::optional<Document> makeTee(const Resolved& r, std::string* error) {
    const auto cm = reducingTee(r.size.nps, r.other.nps);
    if (!cm) {
        refuse(error, "no such tee");
        return std::nullopt;
    }
    const double c = (*cm)[0], m = (*cm)[1];
    const double ro = r.size.outside / 2.0, ri = ro - r.wall;
    const double bo = r.other.outside / 2.0, bi = bo - r.otherWall;
    Document part(DocumentType::Part, fittingName(PipingKind::Tee, r));
    // The run along Y from -C to C, the branch along +X to M.
    extrudeOn(part, frameAt({0, -c, 0}, {0, 1, 0}), discs({{{0, 0}, ro}}), 2.0 * c);
    extrudeOn(part, frameAt({0, 0, 0}, {1, 0, 0}), discs({{{0, 0}, bo}}), m);
    // A cut goes into the body, against its sketch's normal: the bores from the far ends.
    extrudeOn(part, frameAt({0, c, 0}, {0, 1, 0}), discs({{{0, 0}, ri}}), 2.0 * c, true);
    extrudeOn(part, frameAt({m, 0, 0}, {1, 0, 0}), discs({{{0, 0}, bi}}), m, true);
    bevelEnd(part, {0, -c, 0}, {0, 1, 0}, r.size.outside, r.wall, r.end);
    bevelEnd(part, {0, c, 0}, {0, -1, 0}, r.size.outside, r.wall, r.end);
    bevelEnd(part, {m, 0, 0}, {-1, 0, 0}, r.other.outside, r.otherWall, r.end);
    auto properties = fittingProperties(r, part.name());
    properties["Branch"] = r.other.name;
    properties["Run centre to end C"] = number(c);
    properties["Branch centre to end M"] = number(m);
    finish(part, materialOf(r), properties);
    return part;
}

// A circle on a level of the Y axis (sketch x along X, y against Z), its centre 'x' along X.
std::pair<SketchFrame, Sketch> levelDisc(double y, double x, double radius) {
    SketchFrame frame;
    frame.origin = {0, y, 0};
    frame.x = {1, 0, 0};
    frame.y = {0, 0, -1};
    frame.normal = {0, 1, 0};
    return {frame, discs({{{x, 0}, radius}})};
}

std::optional<Document> makeReducer(const Resolved& r, std::string* error) {
    const auto length = reducerLength(r.size.nps, r.other.nps);
    if (!length) {
        refuse(error, "no such reducer");
        return std::nullopt;
    }
    const double h = *length, s = h * 0.15;
    const double ro1 = r.size.outside / 2.0, ri1 = ro1 - r.wall;
    const double ro2 = r.other.outside / 2.0, ri2 = ro2 - r.otherWall;
    Document part(DocumentType::Part, fittingName(PipingKind::Reducer, r));
    const bool eccentric = r.values.at("type") == "eccentric";
    double shift = 0.0;  // where the small end's axis stands along X: an eccentric one is flat along -X
    if (!eccentric) {
        Sketch half = outline({{ri1, 0}, {ro1, 0}, {ro1, s}, {ro2, h - s}, {ro2, h}, {ri2, h}, {ri2, h - s}, {ri1, s}});
        revolveOn(part, SketchFrame{}, half, {0, 0}, {0, 1}, 360.0);
    } else {
        shift = -(ro1 - ro2);
        const auto loftBetween = [&](double r1, double r2, bool cut) {
            const auto first = levelDisc(s, 0.0, r1);
            const auto second = levelDisc(h - s, shift, r2);
            const FeatureId a = sketchOn(part, first.first, first.second);
            const FeatureId b = sketchOn(part, second.first, second.second);
            Feature loft;
            loft.type = FeatureType::Loft;
            loft.sketches = {a, b};
            loft.params = {{"ruled", 1.0}};
            if (cut) loft.params["cut"] = 1.0;
            part.addFeature(std::move(loft));
        };
        const auto big = levelDisc(0.0, 0.0, ro1);
        extrudeOn(part, big.first, big.second, s);
        loftBetween(ro1, ro2, false);
        const auto small = levelDisc(h - s, shift, ro2);
        extrudeOn(part, small.first, small.second, s);
        // A cut goes into the body, against its sketch's normal (+Y): each bore from its upper end.
        const auto bigBore = levelDisc(s, 0.0, ri1);
        extrudeOn(part, bigBore.first, bigBore.second, s + 0.01, true);
        loftBetween(ri1, ri2, true);
        const auto smallBore = levelDisc(h + 0.01, shift, ri2);
        extrudeOn(part, smallBore.first, smallBore.second, s + 0.02, true);
    }
    bevelEnd(part, {0, 0, 0}, {0, 1, 0}, r.size.outside, r.wall, r.end);
    bevelEnd(part, {shift, h, 0}, {0, -1, 0}, r.other.outside, r.otherWall, r.end);
    auto properties = fittingProperties(r, part.name());
    properties["Small end"] = r.other.name;
    properties["Length H"] = number(h);
    finish(part, materialOf(r), properties);
    return part;
}

std::optional<Document> makeCap(const Resolved& r, std::string* error) {
    const double e = r.row->cap;
    const double d = r.size.outside, ro = d / 2.0, ri = ro - r.wall, t = r.wall;
    // A dished end close to a 2:1 ellipse: crown 0.9 D, knuckle 0.17 D (torispherical).
    const double crown = 0.9 * d, knuckle = 0.17 * d, a = ro - knuckle;
    const double rise = std::sqrt((crown - knuckle) * (crown - knuckle) - a * a);
    const double depth = crown - rise;
    const double y0 = e - depth;  // where the straight part ends
    if (y0 < 0.0 || t >= knuckle) {
        refuse(error, "the cap's wall is too thick for its size");
        return std::nullopt;
    }
    const double yc = y0 - rise;  // the crown's centre on the axis
    // Where the knuckle meets the crown: on the line from the crown's centre through the knuckle's.
    const double ux = a / (crown - knuckle), uy = rise / (crown - knuckle);
    const Point2 meetOut{a + knuckle * ux, y0 + knuckle * uy};
    const Point2 meetIn{a + (knuckle - t) * ux, y0 + (knuckle - t) * uy};
    Sketch half;
    half.lines.push_back({{ri, 0}, {ro, 0}});
    half.lines.push_back({{ro, 0}, {ro, y0}});
    half.arcs.push_back({{a, y0}, {ro, y0}, meetOut});
    half.arcs.push_back({{0, yc}, meetOut, {0, e}});
    half.lines.push_back({{0, e}, {0, e - t}});
    half.arcs.push_back({{0, yc}, meetIn, {0, e - t}});
    half.arcs.push_back({{a, y0}, {ri, y0}, meetIn});
    half.lines.push_back({{ri, y0}, {ri, 0}});
    Document part(DocumentType::Part, fittingName(PipingKind::Cap, r));
    revolveOn(part, SketchFrame{}, half, {0, 0}, {0, 1}, 360.0);
    bevelEnd(part, {0, 0, 0}, {0, 1, 0}, r.size.outside, r.wall, r.end);
    auto properties = fittingProperties(r, part.name());
    properties["Length E"] = number(e);
    finish(part, materialOf(r), properties);
    return part;
}

std::optional<Document> makeStubEnd(const Resolved& r, std::string* error) {
    const bool longPattern = r.values.at("pattern") == "long";
    const double f = longPattern ? r.row->stubLong : r.row->stubShort;
    const double g = r.row->lap, fillet = r.row->lapRadius;
    const double ro = r.size.outside / 2.0, ri = ro - r.wall, t = r.wall;
    if (!(f > t + 2.0) || !(g / 2.0 > ro)) {
        refuse(error, "no such stub end");
        return std::nullopt;
    }
    // The barrel from the welding end up, the lap at the top, its face at y = F; a fillet under the lap.
    const double rad = std::min(fillet, std::max(0.0, f - t - 1.0));
    Sketch half;
    half.lines.push_back({{ri, 0}, {ro, 0}});
    half.lines.push_back({{ro, 0}, {ro, f - t - rad}});
    if (rad > 1e-6) {
        half.arcs.push_back({{ro + rad, f - t - rad}, {ro + rad, f - t}, {ro, f - t - rad}});
    }
    half.lines.push_back({{ro + rad, f - t}, {g / 2.0, f - t}});
    half.lines.push_back({{g / 2.0, f - t}, {g / 2.0, f}});
    half.lines.push_back({{g / 2.0, f}, {ri, f}});
    half.lines.push_back({{ri, f}, {ri, 0}});
    Document part(DocumentType::Part, fittingName(PipingKind::StubEnd, r));
    revolveOn(part, SketchFrame{}, half, {0, 0}, {0, 1}, 360.0);
    bevelEnd(part, {0, 0, 0}, {0, 1, 0}, r.size.outside, r.wall, r.end);
    auto properties = fittingProperties(r, part.name());
    properties["Length F"] = number(f);
    properties["Lap diameter G"] = number(g);
    finish(part, materialOf(r), properties);
    return part;
}

}  // namespace

// --- flanges, gaskets and stud bolts ---

namespace {

constexpr double kFlankTan = 0.42447481620960476;  // tan 23°, a ring groove's flanks

std::string wallText(const std::string& name) { return name.substr(0, name.find(" /")); }

std::vector<PipingField> flangeFields(const PipingChoice& chosen) {
    std::vector<PipingField> fields;
    PipingField standard = choiceField("standard", "Standard", {"en1092-1", "asme-b16.5", "custom"});
    pick(standard, chosen);
    fields.push_back(standard);
    const bool en = standard.value == "en1092-1", custom = standard.value == "custom";

    PipingField type = choiceField("type", "Type", flangeTypes(standard.value));
    pick(type, chosen);
    fields.push_back(type);

    if (!custom) {
        PipingField rating = choiceField("rating", en ? "Pressure (PN)" : "Class", flangeRatings(standard.value, type.value));
        pick(rating, chosen, en ? "PN16" : "Class 150");
        fields.push_back(rating);
        PipingField size = choiceField("size", "Size", flangeSizes(standard.value, type.value, rating.value));
        pick(size, chosen, en ? "DN50" : "NPS 2");
        fields.push_back(size);
        PipingField facing = choiceField("facing", "Facing", flangeFacings(standard.value, type.value, rating.value));
        pick(facing, chosen);
        // A ring joint the size is not made with falls back to the raised face.
        if (!flangeDims(standard.value, type.value, rating.value, size.value, facing.value)) facing.value = facing.options.front();
        fields.push_back(facing);
        const bool neck = type.value == "11" || type.value == "wn" || type.value == "sw";
        if (neck) {
            PipingField wall = choiceField("wall", "Wall");
            if (const auto d = flangeDims(standard.value, type.value, rating.value, size.value, facing.value)) {
                if (en) {
                    wall.options.push_back(number(d->wall));
                    if (const auto pipe = findPipeSize("en10220", size.value); pipe && std::fabs(pipe->outside - d->pipeOutside) < 0.05) {
                        for (const PipeWall& w : pipeWalls("en10220", size.value)) {
                            if (w.name != wall.options.front()) wall.options.push_back(w.name);
                        }
                    }
                } else {
                    for (const PipeWall& w : pipeWalls("asme-b36.10", size.value)) wall.options.push_back(w.name);
                }
            }
            pick(wall, chosen);
            fields.push_back(wall);
        }
        if (type.value == "11" || type.value == "wn") {
            PipingField end = choiceField("end", "Welding end",
                                          {endId(en ? EndKind::BevelIso : EndKind::BevelAsme), endId(en ? EndKind::BevelAsme : EndKind::BevelIso),
                                           endId(EndKind::JBevel), endId(EndKind::Plain)});
            pick(end, chosen);
            fields.push_back(end);
        }
    } else {
        PipingField facing = choiceField("facing", "Facing", flangeFacings("custom", type.value, {}));
        pick(facing, chosen);
        fields.push_back(facing);
        // The flange generator: every size typed in; the first values are those of EN 1092-1 PN 16 DN 50.
        const auto add = [&](const char* id, const char* label, double low, double high, const char* unit, const char* usual) {
            PipingField field = numberField(id, label, low, high, unit);
            pick(field, chosen, usual);
            fields.push_back(field);
        };
        add("outside", "Outside diameter D", 10, 5000, "mm", "165");
        add("boltCircle", "Bolt circle K", 5, 4900, "mm", "125");
        add("holes", "Holes", 0, 128, "", "4");
        add("hole", "Hole diameter L", 1, 200, "mm", "18");
        add("thickness", "Thickness C", 1, 500, "mm", "18");
        if (facing.value == "raised") {
            add("raisedFace", "Raised face d1", 5, 4900, "mm", "102");
            add("raisedHeight", "Raised face height f1", 0.5, 20, "mm", "3");
        }
        if (type.value != "blind") add("pipe", "Pipe outside", 3, 4800, "mm", "60.3");
        if (type.value == "wn") {
            add("wall", "Wall", 0.5, 200, "mm", "2.9");
            add("hub", "Hub diameter N1", 5, 4900, "mm", "74");
            add("length", "Length H", 1, 1000, "mm", "45");
            add("straight", "Straight neck H3", 0, 500, "mm", "8");
        } else if (type.value == "so") {
            add("bore", "Bore B", 3, 4800, "mm", "61.5");
            add("hub", "Hub diameter", 5, 4900, "mm", "84");
            add("length", "Length H", 1, 1000, "mm", "28");
        } else if (type.value == "plate") {
            add("bore", "Bore B", 3, 4800, "mm", "61.5");
        }
    }
    PipingField material = choiceField("material", "Material", {"steel", "stainless"});
    pick(material, chosen);
    fields.push_back(material);
    return fields;
}

std::vector<PipingField> gasketFields(const PipingChoice& chosen) {
    std::vector<PipingField> fields;
    PipingField standard = choiceField("standard", "Standard", {"en1514-1", "asme-b16.21", "asme-b16.20", "asme-b16.20-sw"});
    pick(standard, chosen);
    fields.push_back(standard);
    const bool en = standard.value == "en1514-1", ring = standard.value == "asme-b16.20";
    const bool spiral = standard.value == "asme-b16.20-sw";
    const std::string flangeStandard = en ? "en1092-1" : "asme-b16.5";
    PipingField rating = choiceField("rating", en ? "Pressure (PN)" : "Class", flangeRatings(flangeStandard, en ? "11" : "wn"));
    pick(rating, chosen, en ? "PN16" : "Class 150");
    fields.push_back(rating);
    PipingField size = choiceField("size", "Size");
    for (const std::string& s : flangeSizes(flangeStandard, en ? "11" : "wn", rating.value)) {
        if (spiral ? gasketDims("asme-b16.20-sw", "cg", rating.value, s, 0.0).has_value()
                   : !ring || flangeDims(flangeStandard, "wn", rating.value, s, "rtj")) {
            size.options.push_back(s);
        }
    }
    pick(size, chosen, en ? "DN50" : "NPS 2");
    fields.push_back(size);
    PipingField type = choiceField("type", "Type", ring     ? std::vector<std::string>{"octagonal", "oval"}
                                                   : spiral ? std::vector<std::string>{"cg", "cgi"}
                                                            : std::vector<std::string>{"ibc", "ff"});
    pick(type, chosen);
    fields.push_back(type);
    if (!ring && !spiral) {
        PipingField thickness = choiceField("thickness", "Thickness", en ? std::vector<std::string>{"2", "1.5", "3"}
                                                                          : std::vector<std::string>{"1.6", "3.2"});
        pick(thickness, chosen);
        fields.push_back(thickness);
    }
    return fields;
}

std::vector<PipingField> studFields(const PipingChoice& chosen) {
    std::vector<PipingField> fields;
    PipingField standard = choiceField("standard", "Standard", {"en1092-1", "asme-b16.5"});
    pick(standard, chosen);
    fields.push_back(standard);
    const bool en = standard.value == "en1092-1";
    PipingField type = choiceField("type", "Flanges", flangeTypes(standard.value));
    pick(type, chosen);
    fields.push_back(type);
    PipingField rating = choiceField("rating", en ? "Pressure (PN)" : "Class", flangeRatings(standard.value, type.value));
    pick(rating, chosen, en ? "PN16" : "Class 150");
    fields.push_back(rating);
    PipingField size = choiceField("size", "Size", flangeSizes(standard.value, type.value, rating.value));
    pick(size, chosen, en ? "DN50" : "NPS 2");
    fields.push_back(size);
    PipingField facing = choiceField("facing", "Facing", flangeFacings(standard.value, type.value, rating.value));
    pick(facing, chosen);
    if (!flangeDims(standard.value, type.value, rating.value, size.value, facing.value)) facing.value = facing.options.front();
    fields.push_back(facing);
    PipingField gasket = numberField("gasket", "Gasket thickness", 0, 20, "mm");
    pick(gasket, chosen, en ? "2" : "1.6");
    fields.push_back(gasket);
    // One stud with its modelled thread, or the joint's whole set with its nuts (plain, light: a
    // pipe route's joints).
    PipingField set = choiceField("set", "Studs", {"one", "joint"});
    pick(set, chosen);
    fields.push_back(set);
    return fields;
}

double numberOf(const std::vector<PipingField>& fields, const std::string& id) {
    return std::atof(valueOf(fields, id).c_str());
}

// The flange a choice makes: its sizes, the pipe's wall at the neck and how its end is prepared.
struct FlangeMade {
    FlangeDims dims;
    std::string facing, wallName, material;
    double wall = 0.0;
    EndKind end = EndKind::Plain;
};

std::optional<FlangeMade> flangeMade(const PipingChoice& chosen, std::string* error) {
    const std::vector<PipingField> fields = flangeFields(chosen);
    FlangeMade made;
    made.facing = valueOf(fields, "facing");
    made.material = valueOf(fields, "material");
    const std::string standard = valueOf(fields, "standard"), type = valueOf(fields, "type");
    if (standard == "custom") {
        FlangeDims& d = made.dims;
        d.standard = standard;
        d.type = type;
        d.outside = numberOf(fields, "outside");
        d.boltCircle = numberOf(fields, "boltCircle");
        d.holes = static_cast<int>(std::lround(numberOf(fields, "holes")));
        d.hole = numberOf(fields, "hole");
        d.thickness = d.length = numberOf(fields, "thickness");
        if (made.facing == "raised") {
            d.raisedFace = numberOf(fields, "raisedFace");
            d.raisedHeight = numberOf(fields, "raisedHeight");
        }
        d.pipeOutside = numberOf(fields, "pipe");
        if (type == "wn") {
            made.wall = d.wall = numberOf(fields, "wall");
            made.wallName = number(made.wall);
            d.neck = d.pipeOutside;
            d.hub = numberOf(fields, "hub");
            d.length = numberOf(fields, "length");
            d.straight = numberOf(fields, "straight");
            made.end = EndKind::BevelIso;
        } else if (type == "so") {
            d.bore = numberOf(fields, "bore");
            d.hub = numberOf(fields, "hub");
            d.length = numberOf(fields, "length");
        } else if (type == "plate") {
            d.bore = numberOf(fields, "bore");
        }
        d.size = "D" + number(d.outside);
        const double inner = type == "wn" ? d.neck - 2.0 * d.wall : type == "blind" ? 0.0 : d.bore;
        const double outer = std::max({d.raisedFace, d.hub, inner});
        std::string why;
        if (d.boltCircle + d.hole > d.outside + 1e-9) why = "the holes reach past the outside";
        else if (d.holes > 0 && d.boltCircle - d.hole < outer - 1e-9) why = "the holes cut into the raised face, the hub or the bore";
        else if (d.raisedFace > 0.0 && d.raisedFace >= d.outside) why = "the raised face is larger than the flange";
        else if (d.raisedHeight >= d.thickness) why = "the raised face is as high as the flange is thick";
        else if (type == "wn" && !(d.wall > 0.0 && 2.0 * d.wall < d.neck)) why = "no such wall";
        else if (type == "wn" && (d.hub <= d.neck || d.length <= d.thickness + d.straight)) why = "the hub must be larger than the pipe and longer than the flange";
        else if ((type == "so" || type == "plate") && (d.bore < d.pipeOutside || d.bore >= std::max(d.raisedFace, d.boltCircle - d.hole)))
            why = "the bore must take the pipe and stay inside the face";
        else if (type == "so" && (d.hub <= d.bore || d.length <= d.thickness)) why = "the hub must be larger than the bore and longer than the flange";
        if (!why.empty()) {
            refuse(error, why);
            return std::nullopt;
        }
        return made;
    }
    const auto d = flangeDims(standard, type, valueOf(fields, "rating"), valueOf(fields, "size"), made.facing);
    if (!d) {
        refuse(error, "no such flange");
        return std::nullopt;
    }
    made.dims = *d;
    if (type == "11" || type == "wn" || type == "sw") {
        made.wallName = valueOf(fields, "wall");
        if (standard == "en1092-1") {
            made.wall = std::atof(made.wallName.c_str());
        } else {
            made.wall = wallNamed("asme-b36.10", d->size, made.wallName);
        }
        if (!(made.wall > 0.0) || 2.0 * made.wall >= d->pipeOutside) {
            refuse(error, "no such wall");
            return std::nullopt;
        }
    }
    if (type == "11" || type == "wn") {
        made.end = endFrom(valueOf(fields, "end")).value_or(EndKind::Plain);
    }
    return made;
}

std::string flangeName(const FlangeMade& m) {
    const FlangeDims& d = m.dims;
    std::string name;
    if (d.standard == "en1092-1") {
        name = "Flange EN 1092-1/" + d.type + "/" + m.facing + "/" + d.size;
        if (d.type == "11") name += " x " + number(m.wall);
        name += "/" + d.rating;
    } else if (d.standard == "asme-b16.5") {
        std::string type = d.type;
        for (char& c : type) c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
        std::string facing = m.facing;
        for (char& c : facing) c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
        name = "Flange ASME B16.5 " + type + " " + facing + " " + d.size + " " + d.rating;
        if (!m.wallName.empty()) name += " " + wallText(m.wallName);
    } else {
        name = "Flange " + number(d.outside) + " x " + number(d.thickness) + " - " + std::to_string(d.holes) + " x " +
               number(d.hole) + " on " + number(d.boltCircle);
        if (d.type == "wn") name += " - " + number(d.pipeOutside) + " x " + number(d.wall);
        else if (d.type != "blind") name += " - bore " + number(d.bore);
    }
    if (m.material == "stainless") name += " - stainless";
    return name;
}

// Bolt holes through the flange from its back (y = 'back') to its face, between the centre lines.
void boltHoles(Document& part, double back, double circle, int count, double hole) {
    if (count <= 0 || !(hole > 0.0)) return;
    std::vector<std::pair<Point2, double>> holes;
    for (int i = 0; i < count; ++i) {
        const double a = (2.0 * i + 1.0) * kPi / count;
        holes.push_back({{circle / 2.0 * std::cos(a), circle / 2.0 * std::sin(a)}, hole / 2.0});
    }
    extrudeOn(part, frameAt({0, back, 0}, {0, 1, 0}), discs(holes), back + 1.0, true);
}

std::optional<Document> makeFlange(const PipingChoice& chosen, std::string* error) {
    const auto made = flangeMade(chosen, error);
    if (!made) return std::nullopt;
    const FlangeDims& d = made->dims;
    const std::string& type = d.type;
    const bool weldNeck = type == "11" || type == "wn";
    const bool blind = type == "05" || type == "bl" || type == "blind";
    const double c = d.thickness, f = d.raisedHeight, ro = d.outside / 2.0;
    double ri = blind ? 0.0 : weldNeck ? d.neck / 2.0 - made->wall : d.bore / 2.0;
    if (type == "sw") ri = d.pipeOutside / 2.0 - made->wall;
    std::vector<Point2> half;
    const double lap = type == "lj" ? std::min(d.radius, c / 3.0) : 0.0;
    half.push_back({ri + lap, 0.0});
    if (f > 0.0) {
        half.push_back({d.raisedFace / 2.0, 0.0});
        half.push_back({d.raisedFace / 2.0, f});
        half.push_back({ro, f});
    } else {
        half.push_back({ro, 0.0});
    }
    half.push_back({ro, c});
    double top = c;  // where the bore comes out at the back
    if (d.hub > 0.0 && d.length > c + 1e-9) {
        half.push_back({d.hub / 2.0, c});
        if (weldNeck) {
            double straight = d.straight;
            if (made->end != EndKind::Plain) {
                straight = std::max(straight, endProfile(made->end, d.neck, made->wall).points.back().y + 2.0);
            }
            straight = std::min(straight, (d.length - c) * 0.6);
            half.push_back({d.neck / 2.0, d.length - straight});
            half.push_back({d.neck / 2.0, d.length});
        } else {
            // A slip-on hub narrows by 7° to its end.
            const double narrower = std::max(ri + 1.0, d.hub / 2.0 - (d.length - c) * 0.12278);
            half.push_back({narrower, d.length});
        }
        top = d.length;
    }
    if (type == "sw") {
        half.push_back({d.bore / 2.0, top});
        half.push_back({d.bore / 2.0, top - d.socketDepth});
        half.push_back({ri, top - d.socketDepth});
    } else {
        half.push_back({ri, top});
    }
    if (lap > 0.0) half.push_back({ri, lap});
    Document part(DocumentType::Part, flangeName(*made));
    if (blind) {
        // From the axis: drop the bore's points.
        half.front() = {0.0, 0.0};
        half.back() = {0.0, top};
    }
    revolveOn(part, SketchFrame{}, outline(half), {0, 0}, {0, 1}, 360.0);
    if (d.faceHeight != 0.0) {
        // A tongue or spigot on the face, or a groove or recess in it.
        const double inner = std::max(d.faceInner / 2.0, ri), outer = d.faceOuter / 2.0, h = d.faceHeight;
        const std::vector<Point2> ringSection = h > 0.0 ? std::vector<Point2>{{inner, -h}, {outer, -h}, {outer, 0.0}, {inner, 0.0}}
                                                         : std::vector<Point2>{{inner, -0.5}, {outer, -0.5}, {outer, -h}, {inner, -h}};
        revolveOn(part, SketchFrame{}, outline(ringSection), {0, 0}, {0, 1}, 360.0, h < 0.0);
    }
    if (!d.ring.empty()) {
        const double p = d.ringPitch / 2.0, w = d.ringWidth / 2.0, e = d.ringDepth, lift = 0.5;
        const std::vector<Point2> groove = {{p - w - lift * kFlankTan, -lift}, {p + w + lift * kFlankTan, -lift},
                                            {p + w - e * kFlankTan, e}, {p - w + e * kFlankTan, e}};
        revolveOn(part, SketchFrame{}, outline(groove), {0, 0}, {0, 1}, 360.0, true);
    }
    boltHoles(part, c, d.boltCircle, d.holes, d.hole);
    if (weldNeck) bevelEnd(part, {0, d.length, 0}, {0, -1, 0}, d.neck, made->wall, made->end);
    std::map<std::string, std::string> properties;
    properties["Description"] = part.name();
    if (d.standard != "custom") {
        properties["Standard"] = d.standard == "en1092-1" ? "EN 1092-1" : "ASME B16.5";
        properties["Size"] = d.size;
        properties["Pressure"] = d.rating;
    }
    properties["Type"] = pipingOptionName("type", type);
    properties["Facing"] = pipingOptionName("facing", made->facing);
    properties["Outside diameter D"] = number(d.outside);
    properties["Bolt circle K"] = number(d.boltCircle);
    properties["Holes"] = std::to_string(d.holes) + " x " + number(d.hole);
    if (!d.bolt.empty()) properties["Bolts"] = std::to_string(d.holes) + " x " + d.bolt;
    properties["Thickness C"] = number(c);
    if (d.length > c) properties["Length H"] = number(d.length);
    if (f > 0.0) properties["Raised face"] = number(d.raisedFace) + " x " + number(f);
    if (!d.thread.empty()) properties["Thread"] = d.thread;
    if (!d.ring.empty()) properties["Ring"] = d.ring;
    if (d.pipeOutside > 0.0 && !blind) properties["Pipe outside"] = number(d.pipeOutside);
    if (made->wall > 0.0) properties["Wall"] = number(made->wall);
    if (weldNeck) properties["Welding end"] = endName(made->end);
    finish(part, made->material, properties);
    return part;
}

std::vector<PipingPort> flangePorts(const PipingChoice& chosen) {
    std::vector<PipingPort> ports;
    const auto made = flangeMade(chosen, nullptr);
    if (!made) return ports;
    const FlangeDims& d = made->dims;
    const std::string& type = d.type;
    ports.push_back({{0, 0, 0}, {0, -1, 0}, d.pipeOutside, made->wall, d.size});
    if (type == "11" || type == "wn") {
        ports.push_back({{0, d.length, 0}, {0, 1, 0}, d.pipeOutside, made->wall, d.size});
    } else if (type == "sw") {
        ports.push_back({{0, d.length - d.socketDepth + 1.6, 0}, {0, 1, 0}, d.pipeOutside, made->wall, d.size});
    } else if (type == "01" || type == "12" || type == "so" || type == "plate") {
        // A slip-on: the pipe ends a little inside the face, where it is welded.
        ports.push_back({{0, std::min(6.0, d.thickness / 3.0), 0}, {0, 1, 0}, d.pipeOutside, 0.0, d.size});
    } else if (type == "13" || type == "thd") {
        const auto thread = pipeThread(d.dn);
        const double screwed = thread ? std::min(thread->length, d.length * 0.8) : d.length / 2.0;
        ports.push_back({{0, d.length - screwed, 0}, {0, 1, 0}, d.pipeOutside, 0.0, d.size});
    }
    return ports;
}

std::optional<Document> makeGasket(const PipingChoice& chosen, std::string* error) {
    const std::vector<PipingField> fields = gasketFields(chosen);
    const std::string standard = valueOf(fields, "standard");
    const auto g = gasketDims(standard, valueOf(fields, "type"), valueOf(fields, "rating"), valueOf(fields, "size"),
                              numberOf(fields, "thickness"));
    if (!g) {
        refuse(error, "no such gasket");
        return std::nullopt;
    }
    const bool ring = standard == "asme-b16.20", spiral = standard == "asme-b16.20-sw";
    const std::string name = ring || spiral ? g->name : g->name + " - " + number(g->thickness);
    Document part(DocumentType::Part, name);
    if (spiral) {
        // The winding its full thickness; the centering ring (and the inner ring) thinner, in its middle.
        const double t = g->thickness, r0 = (t - g->ringThickness) / 2.0, r1 = r0 + g->ringThickness;
        std::vector<Point2> section;
        const double in = (g->innerRing > 0.0 ? g->innerRing : g->windingInside) / 2.0;
        section.push_back({in, r0});
        if (g->innerRing > 0.0) section.push_back({g->windingInside / 2.0, r0});
        section.push_back({g->windingInside / 2.0, 0.0});
        section.push_back({g->windingOutside / 2.0, 0.0});
        section.push_back({g->windingOutside / 2.0, r0});
        section.push_back({g->centeringRing / 2.0, r0});
        section.push_back({g->centeringRing / 2.0, r1});
        section.push_back({g->windingOutside / 2.0, r1});
        section.push_back({g->windingOutside / 2.0, t});
        section.push_back({g->windingInside / 2.0, t});
        if (g->innerRing > 0.0) {
            section.push_back({g->windingInside / 2.0, r1});
            section.push_back({in, r1});
        } else {
            section.back() = {in, t};
            section[0] = {in, 0.0};
            section.erase(section.begin() + 1);  // the winding is the inside: no step
        }
        revolveOn(part, SketchFrame{}, outline(section), {0, 0}, {0, 1}, 360.0);
    } else if (ring) {
        const double p = g->ringPitch / 2.0, w = g->ringWidth / 2.0, h = g->ringHeight;
        std::vector<Point2> section;
        if (valueOf(fields, "type") == "oval") {
            for (int i = 0; i < 24; ++i) {
                const double a = 2.0 * kPi * i / 24.0;
                section.push_back({p + w * std::cos(a), h / 2.0 + h / 2.0 * std::sin(a)});
            }
        } else {
            const double side = 0.25 * g->ringWidth, rise = side / kFlankTan;  // flanks at 23°, as the groove's
            section = {{p - w + side, 0}, {p + w - side, 0}, {p + w, rise}, {p + w, h - rise},
                       {p + w - side, h}, {p - w + side, h}, {p - w, h - rise}, {p - w, rise}};
        }
        revolveOn(part, SketchFrame{}, outline(section), {0, 0}, {0, 1}, 360.0);
    } else {
        const std::vector<Point2> section = {{g->inside / 2.0, 0}, {g->outside / 2.0, 0}, {g->outside / 2.0, g->thickness},
                                             {g->inside / 2.0, g->thickness}};
        revolveOn(part, SketchFrame{}, outline(section), {0, 0}, {0, 1}, 360.0);
        boltHoles(part, g->thickness, g->boltCircle, g->holes, g->hole);
    }
    std::map<std::string, std::string> properties;
    properties["Description"] = name;
    properties["Standard"] = standard == "en1514-1" ? "EN 1514-1" : standard == "asme-b16.21" ? "ASME B16.21" : "ASME B16.20";
    if (spiral) {
        properties["Winding"] = number(g->windingInside) + " - " + number(g->windingOutside);
        properties["Centering ring"] = number(g->centeringRing);
        if (g->innerRing > 0.0) properties["Inner ring"] = number(g->innerRing);
    }
    properties["Size"] = valueOf(fields, "size");
    properties["Pressure"] = valueOf(fields, "rating");
    properties["Inside diameter"] = number(g->inside);
    properties["Outside diameter"] = number(g->outside);
    properties["Thickness"] = number(g->thickness);
    finish(part, ring || spiral ? "steel" : "rubber", properties);
    return part;
}

std::string studName(const std::vector<PipingField>& fields, const StudSet& s) {
    const bool en = valueOf(fields, "standard") == "en1092-1";
    if (valueOf(fields, "set") == "joint") {
        return "Stud bolts " + std::to_string(s.count) + " x " + s.thread + " x " + number(s.length) + " with nuts (" + (en ? "EN 1092-1 " : "ASME B16.5 ") +
               valueOf(fields, "size") + " " + valueOf(fields, "rating") + ")";
    }
    // One stud of the joint's set (the parts list counts them; the set's count is a property).
    return "Stud bolt " + s.thread + " x " + number(s.length) + " (" + (en ? "EN 1092-1 " : "ASME B16.5 ") + valueOf(fields, "size") +
           " " + valueOf(fields, "rating") + ")";
}

std::optional<Document> makeStuds(const PipingChoice& chosen, std::string* error) {
    const std::vector<PipingField> fields = studFields(chosen);
    const auto s = studSet(valueOf(fields, "standard"), valueOf(fields, "type"), valueOf(fields, "rating"),
                           valueOf(fields, "size"), valueOf(fields, "facing"), numberOf(fields, "gasket"));
    if (!s) {
        refuse(error, "no such joint");
        return std::nullopt;
    }
    // One stud, threaded all along, with its ends chamfered; the parts list counts them.
    const double r = s->diameter / 2.0, k = std::min(s->pitch, r / 2.0);
    Document part(DocumentType::Part, studName(fields, *s));
    if (valueOf(fields, "set") == "joint") {
        // The joint's set about its middle (the gasket's): the studs round the bolt circle along Y,
        // a nut on each against the flanges' backs. Plain: a route has hundreds.
        const auto dims = flangeDims(valueOf(fields, "standard"), valueOf(fields, "type"), valueOf(fields, "rating"), valueOf(fields, "size"),
                                     valueOf(fields, "facing"));
        if (!dims) {
            refuse(error, "no such joint");
            return std::nullopt;
        }
        const double between = numberOf(fields, "gasket");
        const double flats = s->diameter <= 12.0 ? 1.6 * s->diameter + 0.5 : 1.5 * s->diameter;
        std::vector<std::pair<Point2, double>> studs;
        std::vector<Point2> centres;
        for (int h = 0; h < s->count; ++h) {
            const double a = (2.0 * h + 1.0) * kPi / s->count;
            centres.push_back({dims->boltCircle / 2.0 * std::cos(a), dims->boltCircle / 2.0 * std::sin(a)});
            studs.push_back({centres.back(), r});
        }
        // Studs: discs in the plane square to Y (frame normal +Y: in-plane x = -X, y = Z).
        extrudeOn(part, frameAt({0, -s->length / 2.0, 0}, {0, 1, 0}), discs(studs), s->length);
        Sketch nuts;
        for (const Point2& c : centres) {
            const double corner = flats / std::sqrt(3.0);
            std::vector<Point2> hex;
            for (int i = 0; i < 6; ++i) hex.push_back({c.x + corner * std::cos(kPi / 3.0 * i + kPi / 6.0), c.y + corner * std::sin(kPi / 3.0 * i + kPi / 6.0)});
            const Sketch one = outline(hex);
            nuts.lines.insert(nuts.lines.end(), one.lines.begin(), one.lines.end());
        }
        const double back = between / 2.0 + dims->thickness;
        extrudeOn(part, frameAt({0, back, 0}, {0, 1, 0}), nuts, s->nut);
        extrudeOn(part, frameAt({0, -back - s->nut, 0}, {0, 1, 0}), nuts, s->nut);
        std::map<std::string, std::string> properties;
        properties["Description"] = part.name();
        properties["Thread"] = s->thread;
        properties["Length"] = number(s->length);
        properties["Quantity"] = std::to_string(s->count);
        properties["Nuts"] = std::to_string(2 * s->count) + " x " + s->thread;
        finish(part, "steel", properties);
        return part;
    }
    revolveOn(part, SketchFrame{}, outline({{0, 0}, {r - k, 0}, {r, k}, {r, s->length - k}, {r - k, s->length}, {0, s->length}}),
              {0, 0}, {0, 1}, 360.0);
    Feature sketch;
    sketch.type = FeatureType::Sketch;
    sketch.sketch = Sketch{};
    sketch.sketch->plane = SketchPlane::Top;
    sketch.sketch->circles.push_back({{0.0, 0.0}, r});
    const FeatureId id = part.addFeature(std::move(sketch));
    Feature thread;
    thread.type = FeatureType::Thread;
    thread.sketches = {id};
    thread.params = {{"diameter", s->diameter}, {"pitch", s->pitch}, {"depth", s->length}, {"flip", 1.0}};
    part.addFeature(std::move(thread));
    std::map<std::string, std::string> properties;
    properties["Description"] = part.name();
    properties["Thread"] = s->thread;
    properties["Length"] = number(s->length);
    properties["Quantity"] = std::to_string(s->count);
    properties["Nuts"] = std::to_string(2 * s->count) + " x " + s->thread + " (" + number(s->nut) + " high)";
    finish(part, "steel", properties);
    return part;
}

}  // namespace

// --- valves ---

namespace {

std::vector<PipingField> valveFields(const PipingChoice& chosen) {
    std::vector<PipingField> fields;
    PipingField standard = choiceField("standard", "Standard", {"en558", "asme-b16.10"});
    pick(standard, chosen);
    fields.push_back(standard);
    const bool en = standard.value == "en558";
    const std::string flangeStandard = en ? "en1092-1" : "asme-b16.5";
    PipingField type = choiceField("type", "Type", valveTypes());
    pick(type, chosen);
    fields.push_back(type);
    if (type.value == "gate" && en) {
        PipingField series = choiceField("series", "Face to face", {"14", "15"});
        pick(series, chosen);
        fields.push_back(series);
    }
    if (type.value == "ball" && !en) {
        // Short pattern (as the gate) or long (full bore, from NPS 6 longer).
        PipingField series = choiceField("series", "Face to face", {"short", "long"});
        pick(series, chosen);
        fields.push_back(series);
    }
    const std::string series = valueOf(fields, "series");
    const std::string pattern = series == "15" || series == "long" ? "long" : "short";
    PipingField rating = choiceField("rating", en ? "Pressure (PN)" : "Class");
    for (const std::string& r : flangeRatings(flangeStandard, "11")) {
        if (en ? (std::atof(r.c_str() + 2) >= 6 && std::atof(r.c_str() + 2) <= 40) : (r == "Class 150" || r == "Class 300")) rating.options.push_back(r);
    }
    pick(rating, chosen, en ? "PN16" : "Class 150");
    fields.push_back(rating);
    PipingField size = choiceField("size", "Size");
    for (const std::string& s : flangeSizes(flangeStandard, en ? "11" : "wn", rating.value)) {
        if (valveLength(standard.value, type.value, rating.value, s, pattern)) size.options.push_back(s);
    }
    pick(size, chosen, en ? "DN100" : "NPS 4");
    fields.push_back(size);
    if (type.value != "butterfly") {
        std::vector<std::string> facings;
        for (const std::string& f : flangeFacings(flangeStandard, en ? "11" : "wn", rating.value)) {
            if (f == "B1" || f == "B2" || f == "A" || f == "rf" || f == "ff") facings.push_back(f);
        }
        PipingField facing = choiceField("facing", "Facing", facings);
        pick(facing, chosen);
        fields.push_back(facing);
    }
    PipingField material = choiceField("material", "Material", {"steel", "stainless", "cast-iron"});
    pick(material, chosen);
    fields.push_back(material);
    return fields;
}

}  // namespace

const char* valveTypeName(const std::string& type) {
    if (type == "gate") return "Gate valve";
    if (type == "globe") return "Globe valve";
    if (type == "ball") return "Ball valve";
    if (type == "butterfly") return "Butterfly valve";
    if (type == "check") return "Swing check valve";
    if (type == "flowmeter") return "Magnetic flowmeter";
    return "Y strainer";
}

namespace {

struct ValveMade {
    std::string standard, type, pattern, rating, size, facing, material;
    double length = 0.0;
    FlangeDims flange;  // the end flanges' sizes (a wafer valve: the flanges it sits between)
    double bore = 0.0, pipe = 0.0;
};

std::optional<ValveMade> valveMade(const PipingChoice& chosen, std::string* error) {
    const std::vector<PipingField> fields = valveFields(chosen);
    ValveMade v;
    v.standard = valueOf(fields, "standard");
    v.type = valueOf(fields, "type");
    v.pattern = valueOf(fields, "series") == "15" || valueOf(fields, "series") == "long" ? "long" : "short";
    v.rating = valueOf(fields, "rating");
    v.size = valueOf(fields, "size");
    v.facing = valueOf(fields, "facing");
    v.material = valueOf(fields, "material");
    const bool en = v.standard == "en558";
    const auto length = valveLength(v.standard, v.type, v.rating, v.size, v.pattern);
    const auto flange = flangeDims(en ? "en1092-1" : "asme-b16.5", en ? "11" : "wn", v.rating, v.size, v.facing);
    if (!length || !flange) {
        refuse(error, "no such valve");
        return std::nullopt;
    }
    v.length = *length;
    v.flange = *flange;
    v.pipe = flange->pipeOutside;
    double wall = flange->wall;
    if (!en) {
        const auto walls = pipeWalls("asme-b36.10", v.size);
        wall = walls.empty() ? flange->pipeOutside * 0.06 : walls.front().thickness;
    }
    v.bore = v.pipe - 2.0 * wall;
    if (v.type != "butterfly" && 2.0 * flange->thickness + 4.0 > v.length) {
        refuse(error, "the valve is shorter than its flanges");
        return std::nullopt;
    }
    return v;
}

std::string valveName(const ValveMade& v) {
    std::string name = valveTypeName(v.type);
    if (v.type == "flowmeter") {
        name += " ISO 13359 - " + v.size + " " + v.rating;
    } else if (v.standard == "en558") {
        name += " EN 558 series " + std::to_string(valveSeries(v.type, v.pattern)) + " - " + v.size + " " + v.rating;
    } else {
        name += std::string(" ASME B16.10") + (v.type == "ball" && v.pattern == "long" ? " long pattern" : "") + " - " + v.size + " " + v.rating;
    }
    if (!v.facing.empty() && v.facing != "B1" && v.facing != "rf") name += " " + v.facing;
    if (v.material != "steel") name += " - " + v.material;
    return name;
}

// Holes through a flange from 'top' down 'depth' along -Y.
void holesDown(Document& part, double top, double depth, double circle, int count, double hole) {
    if (count <= 0 || !(hole > 0.0)) return;
    std::vector<std::pair<Point2, double>> holes;
    for (int i = 0; i < count; ++i) {
        const double a = (2.0 * i + 1.0) * kPi / count;
        holes.push_back({{circle / 2.0 * std::cos(a), circle / 2.0 * std::sin(a)}, hole / 2.0});
    }
    extrudeOn(part, frameAt({0, top, 0}, {0, 1, 0}), discs(holes), depth, true);
}

// A cylinder along +X from 'from' (its base's centre), 'radius' and 'height'.
void upright(Document& part, const Vec3& from, double radius, double height) {
    extrudeOn(part, frameAt(from, {1, 0, 0}), discs({{{0.0, 0.0}, radius}}), height);
}

std::optional<Document> makeValve(const PipingChoice& chosen, std::string* error) {
    const auto made = valveMade(chosen, error);
    if (!made) return std::nullopt;
    const ValveMade& v = *made;
    const FlangeDims& f = v.flange;
    const double l = v.length, p = v.pipe, rb = v.bore / 2.0, mid = l / 2.0;
    Document part(DocumentType::Part, valveName(v));
    if (v.type == "butterfly") {
        // A wafer body inside the bolts, the neck and a lever box on top, the disc in the bore.
        const double ro = (f.boltCircle - f.hole) / 2.0 - 1.0;
        revolveOn(part, SketchFrame{}, outline({{rb, 0}, {ro, 0}, {ro, l}, {rb, l}}), {0, 0}, {0, 1}, 360.0);
        upright(part, {ro - 2.0, mid, 0}, std::max(0.18 * p, 8.0), 0.55 * p + 20.0);
        const double top = ro + 0.55 * p + 18.0;
        // The gearbox: along the pipe (the frame's first axis is the part's Y), across it.
        const double along = 0.35 * p + 15.0, across = 0.2 * p + 10.0;
        extrudeOn(part, frameAt({top, mid, 0}, {1, 0, 0}),
                  outline({{-along, -across}, {along, -across}, {along, across}, {-along, across}}), 0.25 * p + 12.0);
        extrudeOn(part, frameAt({0, mid - 0.04 * p - 1.0, 0}, {0, 1, 0}), discs({{{0.0, 0.0}, rb - 0.5}}), 0.08 * p + 2.0);
    } else {
        // The two flanges and the body between, turned about the bore.
        const double c = f.thickness, rf = f.raisedHeight, d1 = f.raisedFace / 2.0, ro = f.outside / 2.0;
        std::vector<Point2> half;
        half.push_back({rb, 0});
        if (rf > 0.0) {
            half.insert(half.end(), {{d1, 0}, {d1, rf}, {ro, rf}});
        } else {
            half.push_back({ro, 0});
        }
        half.push_back({ro, c});
        // The body's outline between the flanges.
        const double neck = std::max(0.62 * p, rb + 0.08 * p + 2.0);
        const double bulge = v.type == "globe" ? 0.95 * p : v.type == "check" ? 1.0 * p : v.type == "ball" ? 0.85 * p : neck;
        const int steps = 8;
        for (int i = 0; i <= steps; ++i) {
            const double t = static_cast<double>(i) / steps;
            const double y = c + (l - 2.0 * c) * t;
            half.push_back({neck + (bulge - neck) * std::sin(kPi * t), y});
        }
        half.push_back({ro, l - c});
        if (rf > 0.0) {
            half.insert(half.end(), {{ro, l - rf}, {d1, l - rf}, {d1, l}});
        } else {
            half.push_back({ro, l});
        }
        half.push_back({rb, l});
        revolveOn(part, SketchFrame{}, outline(half), {0, 0}, {0, 1}, 360.0);
        holesDown(part, c, c + 1.0, f.boltCircle, f.holes, f.hole);
        holesDown(part, l + 1.0, c + 1.0, f.boltCircle, f.holes, f.hole);
        if (v.type == "gate" || v.type == "globe") {
            // Bonnet, stem and handwheel on top.
            const double bonnet = v.type == "gate" ? 1.5 * p : 0.9 * p, hb = v.type == "gate" ? 0.42 * p : 0.48 * p;
            upright(part, {0.5 * p, mid, 0}, hb, bonnet);
            const double stemTop = 0.5 * p + bonnet + 0.9 * p;
            upright(part, {0.5 * p + bonnet - 1.0, mid, 0}, std::max(0.06 * p, 4.0), stemTop - (0.5 * p + bonnet) + 1.0);
            Sketch wheel = discs({{{0.0, 0.0}, 0.95 * p + 10.0}, {{0.0, 0.0}, 0.82 * p + 8.0}});
            extrudeOn(part, frameAt({stemTop - 0.06 * p - 3.0, mid, 0}, {1, 0, 0}), wheel, 0.06 * p + 3.0);
            extrudeOn(part, frameAt({stemTop - 0.06 * p - 3.0, mid, 0}, {1, 0, 0}),
                      outline({{-0.9 * p - 9.0, -0.03 * p - 1.5}, {0.9 * p + 9.0, -0.03 * p - 1.5}, {0.9 * p + 9.0, 0.03 * p + 1.5}, {-0.9 * p - 9.0, 0.03 * p + 1.5}}),
                      0.06 * p + 3.0);
        } else if (v.type == "ball") {
            // Stem and lever along the pipe.
            const double top = 0.85 * p + 0.35 * p + 10.0;
            upright(part, {0.7 * p, mid, 0}, std::max(0.12 * p, 6.0), top - 0.7 * p);
            // The lever lies along the pipe: open.
            const double w = 0.06 * p + 4.0;
            extrudeOn(part, frameAt({top, mid, 0}, {1, 0, 0}),
                      outline({{-0.15 * p - 6.0, -w}, {2.6 * p + 60.0, -w}, {2.6 * p + 60.0, w}, {-0.15 * p - 6.0, w}}), 0.05 * p + 4.0);
        } else if (v.type == "check") {
            upright(part, {0.6 * p, mid, 0}, 0.55 * p, 0.55 * p);  // the cover over the disc's hinge
        } else if (v.type == "flowmeter") {
            // The converter on a neck on top.
            upright(part, {0.55 * p, mid, 0}, std::max(0.12 * p, 12.0), 0.5 * p + 30.0);
            const double top = 0.55 * p + 0.5 * p + 28.0;
            extrudeOn(part, frameAt({top, mid, 0}, {1, 0, 0}), outline({{-70.0, -55.0}, {70.0, -55.0}, {70.0, 55.0}, {-70.0, 55.0}}), 90.0);
            upright(part, {top + 90.0 - 1.0, mid, 0}, 48.0, 8.0);  // the display's window
        } else if (v.type == "strainer") {
            // The screen's leg at 45° below, with its cap.
            const Vec3 axis{-std::sqrt(0.5), std::sqrt(0.5), 0.0};
            const double legLength = 1.4 * p + 20.0, legRadius = 0.42 * p;
            extrudeOn(part, frameAt({0, mid - 0.25 * p, 0}, axis), discs({{{0.0, 0.0}, legRadius}}), legLength);
            const Vec3 end = add({0, mid - 0.25 * p, 0}, axis, legLength);
            extrudeOn(part, frameAt(end, axis), discs({{{0.0, 0.0}, legRadius * 0.7}}), 0.2 * p + 8.0);
        }
        // The bore through again (what the bonnet and the screen's leg closed).
        revolveOn(part, SketchFrame{}, outline({{0.0, -1.0}, {rb, -1.0}, {rb, l + 1.0}, {0.0, l + 1.0}}), {0, 0}, {0, 1}, 360.0, true);
    }
    std::map<std::string, std::string> properties;
    properties["Description"] = part.name();
    properties["Standard"] = v.type == "flowmeter" ? "ISO 13359" : v.standard == "en558" ? "EN 558 series " + std::to_string(valveSeries(v.type, v.pattern)) : "ASME B16.10";
    properties["Type"] = valveTypeName(v.type);
    properties["Size"] = v.size;
    properties["Pressure"] = v.rating;
    properties["Face to face"] = number(l);
    properties["Flanges"] = v.standard == "en558" ? "EN 1092-1" : "ASME B16.5";
    finish(part, v.material, properties);
    return part;
}

std::vector<PipingPort> valvePorts(const PipingChoice& chosen) {
    std::vector<PipingPort> ports;
    const auto v = valveMade(chosen, nullptr);
    if (!v) return ports;
    ports.push_back({{0, 0, 0}, {0, -1, 0}, v->pipe, 0.0, v->size});
    ports.push_back({{0, v->length, 0}, {0, 1, 0}, v->pipe, 0.0, v->size});
    return ports;
}

// --- Pipe supports ----------------------------------------------------------------------------

struct SupportMade {
    std::string type, standard, size, material;
    double outside = 0.0;
    int thread = 0;          // the rod's or U-bolt's M size
    double band = 0.0, bandThick = 0.0;    // clamp
    double height = 0.0, length = 0.0, base = 0.0, plate = 0.0;  // shoe; U-bolt plate
};

// The M size of a rod or U-bolt for a pipe (DIN 3570 for U-bolts; clamps the same).
int supportThread(double outside) {
    if (outside <= 62.0) return 10;
    if (outside <= 170.0) return 12;
    if (outside <= 325.0) return 16;
    if (outside <= 610.0) return 20;
    return 24;
}

std::vector<PipingField> supportFields(const PipingChoice& chosen) {
    std::vector<PipingField> fields;
    PipingField type = choiceField("type", "Type", supportTypes());
    pick(type, chosen);
    fields.push_back(type);
    PipingField standard = choiceField("standard", "Standard");
    for (const PipeStandard& s : pipeStandards()) standard.options.push_back(s.id);
    pick(standard, chosen, "en10220");
    fields.push_back(standard);
    PipingField size = choiceField("size", "Size");
    for (const PipeSize& s : pipeSizes(standard.value)) {
        if (s.outside >= 10.0 && s.outside <= 1220.0) size.options.push_back(s.name);
    }
    pick(size, chosen, standard.value == "en10220" ? "DN100" : standard.value.rfind("asme", 0) == 0 ? "NPS 4" : "");
    fields.push_back(size);
    PipingField material = choiceField("material", "Material", {"steel", "galvanized", "stainless"});
    pick(material, chosen);
    fields.push_back(material);
    if (type.value == "shoe" || type.value == "anchor" || type.value == "guide") {
        // From the pipe's bottom to the steel it stands on; by the size unless set (a rack's beam lower).
        const auto pipe = findPipeSize(standard.value, size.value);
        const double d = pipe ? pipe->outside : 114.3;
        PipingField height = numberField("height", "Height", 50.0, 1500.0, "mm");
        pick(height, chosen, number(d <= 170.0 ? 100.0 : d <= 325.0 ? 150.0 : 200.0));
        height.value = number(std::clamp(std::atof(height.value.c_str()), 50.0, 1500.0));
        fields.push_back(height);
    }
    return fields;
}

std::optional<SupportMade> supportMade(const PipingChoice& chosen, std::string* error) {
    const std::vector<PipingField> fields = supportFields(chosen);
    SupportMade m;
    m.type = valueOf(fields, "type");
    m.standard = valueOf(fields, "standard");
    m.size = valueOf(fields, "size");
    m.material = valueOf(fields, "material");
    const auto pipe = findPipeSize(m.standard, m.size);
    if (!pipe) {
        refuse(error, "no such pipe size");
        return std::nullopt;
    }
    const double d = pipe->outside;
    m.outside = d;
    m.thread = supportThread(d);
    m.band = d <= 62.0 ? 30.0 : d <= 170.0 ? 40.0 : d <= 325.0 ? 50.0 : 60.0;
    m.bandThick = d <= 62.0 ? 4.0 : d <= 170.0 ? 6.0 : d <= 325.0 ? 8.0 : 10.0;
    m.height = d <= 170.0 ? 100.0 : d <= 325.0 ? 150.0 : 200.0;
    if (const std::string h = valueOf(fields, "height"); !h.empty()) m.height = std::atof(h.c_str());
    m.length = d <= 170.0 ? 300.0 : d <= 325.0 ? 400.0 : 500.0;
    m.base = std::max(100.0, std::round(0.6 * d / 10.0) * 10.0);
    m.plate = d <= 170.0 ? 10.0 : d <= 325.0 ? 12.0 : 15.0;
    return m;
}

std::string supportName(const SupportMade& m) {
    const std::string pipe = number(m.outside);
    std::string name;
    if (m.type == "clamp") {
        name = "Pipe clamp " + pipe + " with hanger rod M" + std::to_string(m.thread);
    } else if (m.type == "shoe") {
        name = "Pipe shoe " + pipe + " - H" + number(m.height) + " x " + number(m.length);
    } else if (m.type == "anchor") {
        name = "Anchor " + pipe + " - H" + number(m.height) + " x " + number(m.length);
    } else if (m.type == "guide") {
        name = "Guide " + pipe + " - H" + number(m.height) + " x " + number(m.length);
    } else {
        name = "U-bolt DIN 3570 - " + pipe + " M" + std::to_string(m.thread);
    }
    if (m.material != "steel") name += " - " + m.material;
    return name;
}

// A support stands at the origin around a pipe along Y; up is +X (the rod goes up, the shoe
// lies below).
std::optional<Document> makeSupport(const PipingChoice& chosen, std::string* error) {
    const auto made = supportMade(chosen, error);
    if (!made) return std::nullopt;
    const SupportMade& m = *made;
    const double r = m.outside / 2.0, rod = m.thread / 2.0;
    Document part(DocumentType::Part, supportName(m));
    if (m.type == "clamp") {
        // The band round the pipe, its two lugs either side, a bolt through them, the rod up.
        const double w = m.band, t = m.bandThick;
        revolveOn(part, SketchFrame{}, outline({{r, -w / 2.0}, {r + t, -w / 2.0}, {r + t, w / 2.0}, {r, w / 2.0}}), {0, 0}, {0, 1}, 360.0);
        const double lug = 2.5 * m.thread + 10.0;
        for (const double side : {-1.0, 1.0}) {
            const double inner = side > 0 ? r + t * 0.5 : -(r + t * 0.5 + lug), outer = side > 0 ? r + t * 0.5 + lug : -(r + t * 0.5);
            extrudeOn(part, frameAt({-t, 0, 0}, {1, 0, 0}),
                      outline({{-w / 2.0, inner}, {w / 2.0, inner}, {w / 2.0, outer}, {-w / 2.0, outer}}), 2.0 * t);
            // The bolt across the lugs (along X, through both plates of the lug).
            extrudeOn(part, frameAt({-t - 3.0, 0, 0}, {1, 0, 0}), discs({{{0.0, side * (r + t + lug / 2.0)}, rod * 0.8}}), 2.0 * t + 6.0);
        }
        // The eye on top and the rod.
        upright(part, {r + t - 1.0, 0, 0}, rod + 4.0, 2.0 * rod + 6.0);
        upright(part, {r + t + 2.0 * rod + 4.0, 0, 0}, rod, 300.0);
    } else if (m.type == "shoe" || m.type == "anchor" || m.type == "guide") {
        // A T: the base plate and the web up to the pipe's underside.
        const double l = m.length, tw = m.plate, bottom = -(r + m.height);
        const double b = m.type == "shoe" ? m.base : std::round(1.6 * m.base);
        extrudeOn(part, frameAt({bottom, 0, 0}, {1, 0, 0}), outline({{-l / 2.0, -b / 2.0}, {l / 2.0, -b / 2.0}, {l / 2.0, b / 2.0}, {-l / 2.0, b / 2.0}}), m.plate);
        const double top = -std::sqrt(std::max(r * r - tw * tw / 4.0, 1.0));
        extrudeOn(part, frameAt({bottom + m.plate - 0.01, 0, 0}, {1, 0, 0}),
                  outline({{-l / 2.0, -tw / 2.0}, {l / 2.0, -tw / 2.0}, {l / 2.0, tw / 2.0}, {-l / 2.0, tw / 2.0}}), top - bottom - m.plate + 0.01);
        if (m.type == "anchor") {
            // Welded to the pipe: a collar at each end of the shoe, the plate bolted down at its corners.
            for (const double y : {-l / 2.0, l / 2.0 - 15.0}) {
                revolveOn(part, SketchFrame{}, outline({{r, y}, {r + 10.0, y}, {r + 10.0, y + 15.0}, {r, y + 15.0}}), {0, 0}, {0, 1}, 360.0);
            }
            std::vector<std::pair<Point2, double>> holes;
            for (const double u : {-l / 2.0 + 25.0, l / 2.0 - 25.0}) {
                for (const double v : {-b / 2.0 + 25.0, b / 2.0 - 25.0}) holes.push_back({{u, v}, 9.0});
            }
            extrudeOn(part, frameAt({bottom + m.plate + 1.0, 0, 0}, {1, 0, 0}), discs(holes), m.plate + 2.0, true);
        } else if (m.type == "guide") {
            // Two stops on the plate either side of the web: the shoe slides along, not across.
            for (const double side : {-1.0, 1.0}) {
                const double inner = side * (tw / 2.0 + 3.0), outer = side * (tw / 2.0 + 3.0 + 12.0);
                extrudeOn(part, frameAt({bottom + m.plate - 0.01, 0, 0}, {1, 0, 0}),
                          outline({{-l / 2.0 + 20.0, std::min(inner, outer)}, {l / 2.0 - 20.0, std::min(inner, outer)},
                                   {l / 2.0 - 20.0, std::max(inner, outer)}, {-l / 2.0 + 20.0, std::max(inner, outer)}}),
                          0.4 * m.height);
            }
        }
    } else {
        // The U round the top of the pipe, its two legs down through a flat bar.
        const double bend = r + rod + 1.0, below = r + 40.0;
        revolveOn(part, frameAlong({0, 0, 0}, {0, 1, 0}, {0, 0, 1}), discs({{{bend, 0.0}, rod}}), {0, 0}, {0, 1}, 180.0);
        for (const double side : {-1.0, 1.0}) {
            extrudeOn(part, frameAt({-below, 0, 0}, {1, 0, 0}), discs({{{0.0, side * bend}, rod}}), below);
        }
        const double bar = 2.0 * m.thread + 20.0, thick = m.thread * 0.8 + 2.0;
        extrudeOn(part, frameAt({-below + 2.0 * thick, 0, 0}, {1, 0, 0}),
                  outline({{-bar / 2.0, -bend - bar / 2.0}, {bar / 2.0, -bend - bar / 2.0}, {bar / 2.0, bend + bar / 2.0}, {-bar / 2.0, bend + bar / 2.0}}), thick);
    }
    std::map<std::string, std::string> properties;
    properties["Description"] = part.name();
    properties["Type"] = supportTypeName(m.type);
    properties["Size"] = m.size;
    properties["Outside diameter"] = number(m.outside);
    properties["Thread"] = m.type == "shoe" ? std::string() : "M" + std::to_string(m.thread);
    if (m.type == "ubolt") properties["Standard"] = "DIN 3570";
    finish(part, m.material == "galvanized" ? "steel" : m.material, properties);
    return part;
}

// --- Socket fittings: plastic (PE electrofusion, PVC-U solvent cement), threaded (EN 10242),
// copper press (EN 1254-7). Typical sizes of the makers' ranges, built from arms out of the
// centre: each arm a sleeve with the socket the pipe goes into. -----------------------------------

struct SocketRow {
    std::string size;   // "110", "1/2"
    double pipe = 0.0;  // the pipe's outside (the thread's major diameter for a threaded one)
    double z = 0.0;     // centre to the socket's bottom, a 90° elbow or a tee
    double depth = 0.0; // the socket
    double outside = 0.0;
};

// PE 100 electrofusion (EN 12201-3, EN 1555-3): socket ~ fusion zone and cold zones.
const std::vector<SocketRow>& peRows() {
    static const std::vector<SocketRow> rows = [] {
        std::vector<SocketRow> out;
        const std::vector<std::pair<double, double>> lengths = {{20, 72}, {25, 80}, {32, 84}, {40, 96}, {50, 106}, {63, 122}, {75, 140},
                                                                {90, 160}, {110, 184}, {125, 196}, {160, 220}, {200, 240}, {225, 260},
                                                                {250, 280}, {315, 320}};
        for (const auto& [d, coupler] : lengths) {
            out.push_back({number(d), d, 0.35 * d + 6.0, coupler / 2.0 - 3.0, std::round(d * 1.18 + 8.0)});
        }
        return out;
    }();
    return rows;
}
// PVC-U solvent cement (EN ISO 1452-3): the socket at least 0.5 d + 6.
const std::vector<SocketRow>& pvcRows() {
    static const std::vector<SocketRow> rows = [] {
        std::vector<SocketRow> out;
        for (const double d : {16.0, 20.0, 25.0, 32.0, 40.0, 50.0, 63.0, 75.0, 90.0, 110.0, 125.0, 140.0, 160.0, 200.0, 225.0, 250.0, 315.0}) {
            out.push_back({number(d), d, 0.5 * d + 1.0, 0.5 * d + 6.0, std::round(d * 1.15 + 4.0)});
        }
        return out;
    }();
    return rows;
}
// Malleable iron (EN 10242), Rp threads (ISO 7-1): the thread's major diameter, centre to the end
// a of A1 / B1 (the thread's length taken off for z), its length, and the body.
struct ThreadRow {
    const char* size;
    double major, a, thread, socket;  // socket: the M2 coupling's length
};
const std::vector<ThreadRow>& threadRows() {
    static const std::vector<ThreadRow> rows = {
        {"1/8", 9.728, 19, 7, 22},     {"1/4", 13.157, 21, 9, 26},  {"3/8", 16.662, 25, 10, 30},  {"1/2", 20.955, 28, 13, 34},
        {"3/4", 26.441, 33, 14, 39},   {"1", 33.249, 38, 16, 45},   {"1 1/4", 41.910, 45, 19, 50}, {"1 1/2", 47.803, 50, 19, 55},
        {"2", 59.614, 58, 23, 65},     {"2 1/2", 75.184, 69, 26, 74}, {"3", 87.884, 78, 29, 80},  {"4", 113.03, 96, 35, 94}};
    return rows;
}
// Copper press (EN 1254-7), tube outside d: the press socket's depth and the bead.
const std::vector<SocketRow>& pressRows() {
    static const std::vector<SocketRow> rows = {{"12", 12, 10, 18, 15},  {"15", 15, 12, 20, 18},  {"18", 18, 14, 21, 21.4},
                                                {"22", 22, 16, 23, 25.6}, {"28", 28, 20, 25, 32},  {"35", 35, 26, 28, 39.6},
                                                {"42", 42, 31, 33, 47},   {"54", 54, 40, 37, 59.6}};
    return rows;
}

// 24° cone fittings (ISO 8434-1, DIN 2353), light (L) or heavy (S) series, tube outside d: centre to
// the tube's stop, the tube's way in, the nut across its flats; its thread.
struct ConeRow {
    double tube, z, depth, nut;
    const char* thread;
};
const std::vector<ConeRow>& coneRows(bool heavy) {
    static const std::vector<ConeRow> light = {{6, 12, 7, 14, "M12x1.5"},  {8, 13, 7, 17, "M14x1.5"},  {10, 14, 7, 19, "M16x1.5"},
                                               {12, 15, 7, 22, "M18x1.5"}, {15, 17, 7, 27, "M22x1.5"}, {18, 18, 7.5, 32, "M26x1.5"},
                                               {22, 20, 7.5, 36, "M30x2"},  {28, 21, 7.5, 41, "M36x2"},  {35, 24, 10.5, 50, "M45x2"},
                                               {42, 26, 11, 60, "M52x2"}};
    static const std::vector<ConeRow> heavyRows = {{6, 15, 7, 17, "M14x1.5"},  {8, 15, 7, 19, "M16x1.5"},  {10, 17, 7.5, 22, "M18x1.5"},
                                                   {12, 18, 7.5, 24, "M20x1.5"}, {14, 20, 8, 27, "M22x1.5"},  {16, 21, 8.5, 30, "M24x1.5"},
                                                   {20, 25, 10.5, 36, "M30x2"},  {25, 28, 12, 46, "M36x2"},   {30, 31, 13.5, 50, "M42x2"},
                                                   {38, 35, 16, 60, "M52x2"}};
    return heavy ? heavyRows : light;
}
std::vector<SocketRow> coneSocketRows(const std::string& standard) {
    std::vector<SocketRow> out;
    for (const ConeRow& r : coneRows(standard == "iso8434-1-s")) out.push_back({number(r.tube), r.tube, r.z, r.depth, r.nut * 0.92});
    return out;
}
const ConeRow* coneRow(const std::string& standard, const std::string& size) {
    for (const ConeRow& r : coneRows(standard == "iso8434-1-s")) {
        if (number(r.tube) == size) return &r;
    }
    return nullptr;
}

const std::vector<std::string>& socketTypes(PipingKind kind) {
    static const std::vector<std::string> plastic = {"elbow90", "elbow45", "tee", "coupler", "reducer", "cap"};
    static const std::vector<std::string> threaded = {"elbow90", "elbow45", "tee", "socket", "reducer", "nipple", "plug", "cap", "union", "ballvalve"};
    static const std::vector<std::string> cone = {"elbow90", "elbow45", "tee", "coupler", "reducer", "cap"};
    return kind == PipingKind::ThreadedFitting ? threaded : kind == PipingKind::ConeFitting ? cone : plastic;
}

std::string socketTypeName(const std::string& type) {
    if (type == "elbow90") return "Elbow 90°";
    if (type == "elbow45") return "Elbow 45°";
    if (type == "tee") return "Tee";
    if (type == "coupler") return "Coupler";
    if (type == "socket") return "Socket";
    if (type == "reducer") return "Reducer";
    if (type == "nipple") return "Hexagon nipple";
    if (type == "plug") return "Plug";
    if (type == "cap") return "Cap";
    if (type == "union") return "Union";
    if (type == "ballvalve") return "Ball valve";
    return type;
}

std::vector<SocketRow> socketRowsOf(PipingKind kind, const std::string& standard) {
    if (kind == PipingKind::PressFitting) return pressRows();
    if (kind == PipingKind::ConeFitting) return coneSocketRows(standard);
    if (kind == PipingKind::PlasticFitting) return standard == "pvc-sc" ? pvcRows() : peRows();
    std::vector<SocketRow> out;
    for (const ThreadRow& t : threadRows()) {
        out.push_back({t.size, t.major, t.a - t.thread, t.thread + 1.0, std::round(1.22 * t.major + 6.0)});
    }
    return out;
}

std::vector<PipingField> socketFields(PipingKind kind, const PipingChoice& chosen) {
    std::vector<PipingField> fields;
    PipingField standard = choiceField("standard", "Standard");
    if (kind == PipingKind::PlasticFitting) standard.options = {"pe-ef", "pvc-sc"};
    else if (kind == PipingKind::ThreadedFitting) standard.options = {"en10242"};
    else if (kind == PipingKind::ConeFitting) standard.options = {"iso8434-1-l", "iso8434-1-s"};
    else standard.options = {"en1254-7"};
    pick(standard, chosen);
    fields.push_back(standard);
    PipingField type = choiceField("type", "Type", socketTypes(kind));
    pick(type, chosen);
    fields.push_back(type);
    const std::vector<SocketRow> rows = socketRowsOf(kind, standard.value);
    PipingField size = choiceField("size", "Size");
    for (const SocketRow& r : rows) size.options.push_back(r.size);
    if (type.value == "reducer") size.options.erase(size.options.begin());
    pick(size, chosen, kind == PipingKind::ThreadedFitting ? "1/2" : kind == PipingKind::PressFitting ? "22" : kind == PipingKind::ConeFitting ? "12" : "63");
    fields.push_back(size);
    if (type.value == "reducer") {
        PipingField small = choiceField("small", "Small end");
        for (const SocketRow& r : rows) {
            if (r.size == size.value) break;
            small.options.push_back(r.size);
        }
        pick(small, chosen, small.options.empty() ? std::string() : small.options.back());
        fields.push_back(small);
    }
    PipingField material = choiceField("material", "Material");
    if (kind == PipingKind::PlasticFitting) material.options = {standard.value == "pvc-sc" ? "pvc" : "pe"};
    else if (kind == PipingKind::ThreadedFitting) material.options = {"black", "galvanized"};
    else if (kind == PipingKind::ConeFitting) material.options = {"steel", "stainless"};
    else material.options = {"copper"};
    pick(material, chosen);
    fields.push_back(material);
    return fields;
}

struct SocketMade {
    PipingKind kind = PipingKind::PlasticFitting;
    std::string standard, type, size, small, material;
    SocketRow row, smallRow;
    bool threaded = false;
};

std::optional<SocketMade> socketMade(PipingKind kind, const PipingChoice& chosen, std::string* error) {
    const std::vector<PipingField> fields = socketFields(kind, chosen);
    SocketMade m;
    m.kind = kind;
    m.standard = valueOf(fields, "standard");
    m.type = valueOf(fields, "type");
    m.size = valueOf(fields, "size");
    m.small = valueOf(fields, "small");
    m.material = valueOf(fields, "material");
    m.threaded = kind == PipingKind::ThreadedFitting;
    bool found = false, foundSmall = m.small.empty();
    for (const SocketRow& r : socketRowsOf(kind, m.standard)) {
        if (r.size == m.size) {
            m.row = r;
            found = true;
        }
        if (r.size == m.small) {
            m.smallRow = r;
            foundSmall = true;
        }
    }
    if (!found || !foundSmall) {
        refuse(error, "no such size");
        return std::nullopt;
    }
    return m;
}

std::string socketName(const SocketMade& m) {
    std::string name;
    const std::string sizes = m.small.empty() ? m.size : m.size + " x " + m.small;
    if (m.kind == PipingKind::PlasticFitting) {
        name = socketTypeName(m.type) + (m.standard == "pvc-sc" ? " PVC-U solvent cement EN ISO 1452-3 - d" : " PE 100 electrofusion - d") + sizes;
    } else if (m.kind == PipingKind::ThreadedFitting) {
        static const std::map<std::string, std::string> figures = {{"elbow90", "A1"}, {"elbow45", "A1/45°"}, {"tee", "B1"},
                                                                   {"socket", "M2"},  {"reducer", "M2 R-L"}, {"nipple", "N8"},
                                                                   {"plug", "T9"},    {"cap", "T1"},         {"union", "U1"}};
        if (m.type == "ballvalve") return "Ball valve, female threads EN 13547 - Rp " + sizes;
        name = socketTypeName(m.type) + " EN 10242 " + figures.at(m.type) + " - " + sizes;
        if (m.material == "galvanized") name += " - galvanized";
    } else if (m.kind == PipingKind::ConeFitting) {
        static const std::map<std::string, std::string> codes = {{"elbow90", "W"}, {"elbow45", "VW"}, {"tee", "T"}, {"coupler", "G"},
                                                                 {"reducer", "GR"}, {"cap", "M"}};
        const std::string series = m.standard == "iso8434-1-s" ? "S" : "L";
        name = "24° cone " + socketTypeName(m.type) + " ISO 8434-1 " + codes.at(m.type) + " " + m.size + series +
               (m.small.empty() ? std::string() : " x " + m.small + series) + (m.material == "stainless" ? " - 1.4571" : " - steel, Zn-Ni");
    } else {
        name = "Press " + socketTypeName(m.type) + " EN 1254-7 - " + sizes;
        name[6] = static_cast<char>(std::tolower(name[6]));
    }
    return name;
}

// An arm out of the centre: its direction, the sleeve's outside, how far its mouth lies, the
// socket (its bore and depth; none for a male end), and the through bore.
struct Arm {
    Vec3 direction;
    double outside, reach, socket, depth, bore;
    bool male = false;
};

std::vector<Arm> armsOf(const SocketMade& m) {
    const SocketRow& r = m.row;
    const SocketRow& s = m.small.empty() ? m.row : m.smallRow;
    const double gap = m.threaded ? 0.0 : 0.3;  // the pipe's clearance in a socket
    const double bore = m.threaded ? r.pipe - 2.0 * (r.pipe * 0.11 + 1.0) : r.pipe - 2.0 * std::max(1.5, r.pipe * 0.06);
    const auto arm = [&](const Vec3& d, const SocketRow& row, double z) {
        const double b = m.threaded ? row.pipe - 2.0 * (row.pipe * 0.11 + 1.0) : row.pipe - 2.0 * std::max(1.5, row.pipe * 0.06);
        return Arm{d, row.outside, z + row.depth, (m.threaded ? row.pipe * 0.94 : row.pipe) + gap, row.depth, b, false};
    };
    const double s45 = std::sqrt(0.5);
    if (m.type == "elbow90") return {arm({0, -1, 0}, r, r.z), arm({1, 0, 0}, r, r.z)};
    if (m.type == "elbow45") return {arm({0, -1, 0}, r, 0.45 * r.z), arm({s45, s45, 0}, r, 0.45 * r.z)};
    if (m.type == "tee") return {arm({0, -1, 0}, r, r.z), arm({0, 1, 0}, r, r.z), arm({1, 0, 0}, r, r.z)};
    if (m.type == "ballvalve") {
        // A full-bore brass ball valve: its two female ends a body's length apart.
        Arm a = arm({0, -1, 0}, r, 0.9 * r.pipe + 8.0);
        Arm b = arm({0, 1, 0}, r, 0.9 * r.pipe + 8.0);
        a.outside = b.outside = 1.2 * r.pipe + 6.0;
        return {a, b};
    }
    if (m.type == "coupler" || m.type == "socket" || m.type == "union") {
        const double stop = m.type == "union" ? 0.3 * r.pipe + 6.0 : m.threaded ? 1.0 : 2.0;
        return {arm({0, -1, 0}, r, stop), arm({0, 1, 0}, r, stop)};
    }
    if (m.type == "reducer") {
        const double stop = 0.25 * (r.pipe - s.pipe) + 3.0;
        return {arm({0, -1, 0}, r, stop), arm({0, 1, 0}, s, stop)};
    }
    if (m.type == "cap") return {arm({0, -1, 0}, r, 2.0)};
    if (m.type == "nipple") {
        Arm a{{0, -1, 0}, r.pipe, r.depth + 0.3 * r.pipe, 0.0, 0.0, bore, true};
        Arm b = a;
        b.direction = {0, 1, 0};
        return {a, b};
    }
    if (m.type == "plug") return {Arm{{0, -1, 0}, r.pipe, r.depth + 1.0, 0.0, 0.0, 0.0, true}};
    return {};
}

std::optional<Document> makeSocketFitting(PipingKind kind, const PipingChoice& chosen, std::string* error) {
    const auto made = socketMade(kind, chosen, error);
    if (!made) return std::nullopt;
    const SocketMade& m = *made;
    Document part(DocumentType::Part, socketName(m));
    const std::vector<Arm> arms = armsOf(m);
    const auto along = [&](const Arm& a) { return frameAlong({0, 0, 0}, a.direction, squareTo(a.direction)); };
    // The sleeves, and a ball where they meet (a bend's or tee's body).
    for (const Arm& a : arms) {
        revolveOn(part, along(a), outline({{0.0, 0.0}, {a.outside / 2.0, 0.0}, {a.outside / 2.0, a.reach}, {0.0, a.reach}}), {0, 0}, {0, 1}, 360.0);
    }
    const SocketRow& r = m.row;
    if (m.type == "elbow90" || m.type == "elbow45" || m.type == "tee") {
        std::vector<Point2> half;
        for (int i = 0; i <= 12; ++i) {
            const double t = -kPi / 2.0 + kPi * i / 12.0;
            half.push_back({r.outside / 2.0 * std::cos(t), r.outside / 2.0 * std::sin(t)});
        }
        revolveOn(part, SketchFrame{}, outline(half), {0, 0}, {0, 1}, 360.0);
    }
    if (m.type == "ballvalve") {
        // The body round the ball, the stem and the lever across.
        const double ball = 0.75 * r.pipe + 6.0;
        std::vector<Point2> half;
        for (int i = 0; i <= 12; ++i) {
            const double t = -kPi / 2.0 + kPi * i / 12.0;
            half.push_back({ball * std::cos(t), ball * std::sin(t)});
        }
        revolveOn(part, SketchFrame{}, outline(half), {0, 0}, {0, 1}, 360.0);
        const double stemTop = ball + 0.45 * r.pipe + 8.0;
        extrudeOn(part, frameAt({0, 0, ball - 2.0}, {0, 0, 1}), discs({{{0.0, 0.0}, 0.12 * r.pipe + 3.0}}), stemTop - ball + 2.0);
        const double lever = 3.2 * r.pipe + 40.0, width = 0.35 * r.pipe + 8.0;
        extrudeOn(part, frameAt({0, 0, stemTop}, {0, 0, 1}),
                  outline({{-width / 2.0, -width / 2.0}, {lever, -width / 2.0}, {lever, width / 2.0}, {-width / 2.0, width / 2.0}}), 3.0);
    }
    if (m.type == "cap") {
        // The closed end: a short dome over the socket's bottom.
        revolveOn(part, SketchFrame{}, outline({{0.0, 0.0}, {r.outside / 2.0, 0.0}, {r.outside / 2.0 - 2.0, 0.12 * r.pipe + 3.0}, {0.0, 0.15 * r.pipe + 4.0}}),
                  {0, 0}, {0, 1}, 360.0);
    }
    if (m.threaded && (m.type == "nipple" || m.type == "plug" || m.type == "union" || m.type == "ballvalve")) {
        // The hexagon a spanner takes.
        const double flats = m.type == "union" ? 1.45 * r.pipe + 8.0 : m.type == "ballvalve" ? 1.3 * r.pipe + 6.0 : 1.12 * r.pipe + 4.0;
        const double height = m.type == "plug" ? 0.45 * r.pipe + 5.0 : m.type == "union" ? 0.55 * r.pipe + 6.0 : m.type == "ballvalve" ? 1.8 * r.pipe + 16.0
                                                                                                                  : 0.3 * r.pipe + 4.0;
        const double corner = flats / std::sqrt(3.0);
        std::vector<Point2> hex;
        for (int i = 0; i < 6; ++i) hex.push_back({corner * std::cos(kPi / 3.0 * i), corner * std::sin(kPi / 3.0 * i)});
        const double from = m.type == "plug" ? 0.0 : -height / 2.0;
        extrudeOn(part, frameAt({0, from, 0}, {0, 1, 0}), outline(hex), height);
    }
    if (m.kind == PipingKind::PressFitting) {
        // The bead round each socket where its O-ring lies.
        for (const Arm& a : arms) {
            const double at = a.reach - 0.35 * a.depth;
            std::vector<Point2> bead;
            for (int i = 0; i <= 10; ++i) {
                const double t = kPi * i / 10.0;
                bead.push_back({a.outside / 2.0 - 0.5 + 2.6 * std::sin(t), at - 3.0 * std::cos(t)});
            }
            revolveOn(part, along(a), outline(bead), {0, 0}, {0, 1}, 360.0);
        }
    }
    if (m.kind == PipingKind::ConeFitting) {
        // A nut on each arm (a cap's is the plug): a hexagon across its flats.
        for (const Arm& a : arms) {
            const ConeRow* row = coneRow(m.standard, a.direction[1] > 0.5 && !m.small.empty() ? m.small : m.size);
            if (row == nullptr) continue;
            const double corner = row->nut / std::sqrt(3.0), length = 0.55 * row->nut + 2.0;
            std::vector<Point2> hex;
            for (int i = 0; i < 6; ++i) hex.push_back({corner * std::cos(kPi / 3.0 * i), corner * std::sin(kPi / 3.0 * i)});
            const Vec3 base = {a.direction[0] * (a.reach - length + 1.0), a.direction[1] * (a.reach - length + 1.0), a.direction[2] * (a.reach - length + 1.0)};
            extrudeOn(part, frameAt(base, a.direction), outline(hex), length);
        }
    }
    if (m.kind == PipingKind::PlasticFitting && m.standard == "pe-ef") {
        // The terminals for the welding unit's plugs, on top of the sleeve.
        for (const Arm& a : arms) {
            const Vec3 up{0, 0, 1};  // square to every arm (they lie in the XY plane)
            const Vec3 base{a.direction[0] * (a.reach - 0.5 * a.depth), a.direction[1] * (a.reach - 0.5 * a.depth), a.outside / 2.0 - 1.0};
            extrudeOn(part, frameAt(base, up), discs({{{0.0, 0.0}, 0.06 * r.pipe + 4.0}}), 0.08 * r.pipe + 9.0);
        }
    }
    // The sockets and the bore through.
    for (const Arm& a : arms) {
        if (a.socket > 0.0) {
            revolveOn(part, along(a), outline({{0.0, a.reach - a.depth}, {a.socket / 2.0, a.reach - a.depth}, {a.socket / 2.0, a.reach + 1.0}, {0.0, a.reach + 1.0}}),
                      {0, 0}, {0, 1}, 360.0, true);
        }
        if (a.bore > 0.0) {
            revolveOn(part, along(a), outline({{0.0, -0.01}, {a.bore / 2.0, -0.01}, {a.bore / 2.0, a.reach + 1.0}, {0.0, a.reach + 1.0}}),
                      {0, 0}, {0, 1}, 360.0, true);
        }
    }
    std::map<std::string, std::string> properties;
    properties["Description"] = part.name();
    properties["Type"] = socketTypeName(m.type);
    properties["Size"] = m.small.empty() ? m.size : m.size + " x " + m.small;
    if (m.kind == PipingKind::ConeFitting) {
        if (const ConeRow* row = coneRow(m.standard, m.size)) properties["Thread"] = row->thread;
        // The series' range (Parker EO, catalogue 4100-7): L 160 - 500 bar, S 315 - 800 bar, 20S - 38S 420 bar; the size's
        // own from the maker.
        const double d = std::atof(m.size.c_str());
        properties["Nominal pressure"] = m.standard == "iso8434-1-s" ? (d >= 20.0 ? "420 bar (S series)" : "315 - 800 bar by size (S series)")
                                                                     : "160 - 500 bar by size (L series)";
    }
    properties["Standard"] = m.kind == PipingKind::ConeFitting ? "ISO 8434-1" : m.type == "ballvalve" ? "EN 13547" : m.kind == PipingKind::ThreadedFitting ? "EN 10242" : m.kind == PipingKind::PressFitting ? "EN 1254-7"
                             : m.standard == "pvc-sc" ? "EN ISO 1452-3" : "EN 12201-3";
    if (m.threaded) properties["Thread"] = "Rp " + m.size;
    const std::string material = m.type == "ballvalve" ? "brass" : m.kind == PipingKind::PressFitting ? "copper"
                                 : m.kind == PipingKind::ConeFitting ? (m.material == "stainless" ? "stainless" : "steel")
                                 : m.threaded ? "steel" : "plastic";
    finish(part, material, properties);
    return part;
}

std::vector<PipingPort> socketPorts(PipingKind kind, const PipingChoice& chosen) {
    std::vector<PipingPort> ports;
    const auto made = socketMade(kind, chosen, nullptr);
    if (!made) return ports;
    for (const Arm& a : armsOf(*made)) {
        const double d = a.direction[1] > 0.5 && !made->small.empty() ? made->smallRow.pipe : made->row.pipe;
        ports.push_back({{a.direction[0] * a.reach, a.direction[1] * a.reach, a.direction[2] * a.reach}, {a.direction[0], a.direction[1], a.direction[2]}, d, 0.0,
                         a.direction[1] > 0.5 && !made->small.empty() ? made->small : made->size, a.male ? 0.0 : a.depth});
    }
    return ports;
}


// --- Hydraulic hoses: EN 853 1SN / 2SN (one or two steel braids), EN 856 4SP / 4SH (four spirals),
// by their DN; a crimped end with a swivel nut (24° cone, DKOL, ISO 12151-2) at each end. ----------
struct HoseRow {
    int dn;
    double outside, pressure, bend;  // the hose's outside, its working pressure (bar), its least bend radius
};
const std::vector<HoseRow>& hoseRows(const std::string& type) {
    static const std::vector<HoseRow> sn1 = {{6, 13.4, 225, 100}, {8, 15.0, 215, 115}, {10, 17.5, 180, 130}, {12, 21.0, 160, 180},
                                             {16, 24.0, 130, 200}, {19, 28.0, 105, 240}, {25, 36.0, 88, 300}, {31, 44.0, 63, 420},
                                             {38, 51.0, 50, 500}};
    static const std::vector<HoseRow> sn2 = {{6, 15.0, 400, 100}, {8, 17.0, 350, 115}, {10, 19.5, 330, 130}, {12, 23.0, 275, 180},
                                             {16, 26.0, 250, 200}, {19, 30.0, 215, 240}, {25, 38.5, 165, 300}, {31, 49.0, 125, 420},
                                             {38, 56.0, 90, 500}};
    static const std::vector<HoseRow> sp4 = {{10, 21.5, 445, 180}, {12, 25.0, 415, 230}, {16, 28.5, 350, 250}, {19, 32.0, 350, 300},
                                             {25, 39.0, 280, 340}};
    static const std::vector<HoseRow> sh4 = {{19, 32.0, 420, 280}, {25, 38.0, 380, 340}, {31, 45.0, 325, 460}, {38, 53.0, 290, 560}};
    if (type == "1sn") return sn1;
    if (type == "4sp") return sp4;
    if (type == "4sh") return sh4;
    return sn2;
}
// The tube (L series up to 250 bar, else S) a hose's DN takes at its ends.
std::string hoseEnd(int dn, double pressure) {
    static const std::map<int, std::pair<std::string, std::string>> ends = {{6, {"10L", "8S"}},   {8, {"12L", "10S"}},  {10, {"15L", "12S"}},
                                                                            {12, {"18L", "16S"}}, {16, {"22L", "20S"}}, {19, {"28L", "25S"}},
                                                                            {25, {"35L", "30S"}}, {31, {"42L", "38S"}}, {38, {"42L", "38S"}}};
    const auto e = ends.find(dn);
    if (e == ends.end()) return {};
    return pressure > 250.0 ? e->second.second : e->second.first;
}
std::vector<PipingField> hoseFields(const PipingChoice& chosen) {
    std::vector<PipingField> fields;
    PipingField type = choiceField("type", "Hose", {"1sn", "2sn", "4sp", "4sh"});
    pick(type, chosen, "2sn");
    fields.push_back(type);
    PipingField size = choiceField("size", "Size");
    for (const HoseRow& r : hoseRows(type.value)) size.options.push_back("DN" + std::to_string(r.dn));
    pick(size, chosen, "DN12");
    fields.push_back(size);
    PipingField length = numberField("length", "Length", 150.0, 20000.0, "mm");
    pick(length, chosen, "1000");
    fields.push_back(length);
    return fields;
}
const HoseRow* hoseRowOf(const std::vector<PipingField>& f) {
    for (const HoseRow& r : hoseRows(valueOf(f, "type"))) {
        if ("DN" + std::to_string(r.dn) == valueOf(f, "size")) return &r;
    }
    return nullptr;
}
std::string hoseName(const PipingChoice& chosen) {
    const auto f = hoseFields(chosen);
    const HoseRow* r = hoseRowOf(f);
    std::string type = valueOf(f, "type");
    std::transform(type.begin(), type.end(), type.begin(), [](unsigned char c) { return std::toupper(c); });
    const std::string standard = type == "4SP" || type == "4SH" ? "EN 856 " : "EN 853 ";
    return "Hydraulic hose " + standard + type + " " + valueOf(f, "size") + " - L = " + valueOf(f, "length") + ", 2 x DKOL " +
           (r != nullptr ? hoseEnd(r->dn, r->pressure) : std::string()) + (r != nullptr ? " - " + number(r->pressure) + " bar" : std::string());
}
// Along Y from its one end's sealing face (0) to the other's (its length): the hose, a ferrule and a nut at each end.
std::optional<Document> makeHose(const PipingChoice& chosen) {
    const auto f = hoseFields(chosen);
    const HoseRow* r = hoseRowOf(f);
    if (r == nullptr) return std::nullopt;
    const double length = std::atof(valueOf(f, "length").c_str());
    Document part(DocumentType::Part, hoseName(chosen));
    const double ferrule = 1.25 * r->outside + 4.0, ferruleLength = 1.6 * r->outside + 18.0, nut = 1.3 * r->outside + 8.0;
    const SketchFrame axis = frameAlong({0, 0, 0}, {0, 1, 0}, {1, 0, 0});
    revolveOn(part, axis, outline({{0.0, ferruleLength - 1.0}, {r->outside / 2.0, ferruleLength - 1.0}, {r->outside / 2.0, length - ferruleLength + 1.0},
                                    {0.0, length - ferruleLength + 1.0}}),
              {0, 0}, {0, 1}, 360.0);
    for (const bool far : {false, true}) {
        const double a = far ? length - ferruleLength : 0.0, b = far ? length : ferruleLength;
        const double nutFrom = far ? length - 0.45 * nut : 0.0, nutTo = far ? length : 0.45 * nut;
        revolveOn(part, axis, outline({{0.0, a}, {ferrule / 2.0, a}, {ferrule / 2.0, b}, {0.0, b}}), {0, 0}, {0, 1}, 360.0);
        const double corner = nut / std::sqrt(3.0);
        std::vector<Point2> hex;
        for (int i = 0; i < 6; ++i) hex.push_back({corner * std::cos(kPi / 3.0 * i), corner * std::sin(kPi / 3.0 * i)});
        extrudeOn(part, frameAt({0, nutFrom, 0}, {0, 1, 0}), outline(hex), nutTo - nutFrom);
    }
    std::string type = valueOf(f, "type");
    std::transform(type.begin(), type.end(), type.begin(), [](unsigned char c) { return std::toupper(c); });
    finish(part, "rubber", {{"Description", hoseName(chosen)}, {"Standard", type == "4SP" || type == "4SH" ? "EN 856" : "EN 853"},
                            {"Working pressure", number(r->pressure) + " bar"}, {"Least bend radius", number(r->bend) + " mm"},
                            {"Ends", "DKOL " + hoseEnd(r->dn, r->pressure) + " (ISO 12151-2, 24° cone with O-ring)"}});
    Appearance look;
    look.material = "rubber";
    look.color = 0xFF222222;
    part.setAppearance(look);
    return part;
}
std::vector<PipingPort> hosePorts(const PipingChoice& chosen) {
    const auto f = hoseFields(chosen);
    const HoseRow* r = hoseRowOf(f);
    if (r == nullptr) return {};
    const double length = std::atof(valueOf(f, "length").c_str());
    const std::string end = hoseEnd(r->dn, r->pressure);
    return {{{0, 0, 0}, {0, -1, 0}, r->outside, 0.0, end, 0.0}, {{0, length, 0}, {0, 1, 0}, r->outside, 0.0, end, 0.0}};
}

// --- Bent pipes ------------------------------------------------------------------------------------

std::vector<PipingField> bentFields(const PipingChoice& chosen) {
    std::vector<PipingField> fields;
    PipingField standard = choiceField("standard", "Standard");
    for (const PipeStandard& s : pipeStandards()) standard.options.push_back(s.id);
    pick(standard, chosen, "en10220");
    fields.push_back(standard);
    PipingField size = choiceField("size", "Size");
    for (const PipeSize& s : pipeSizes(standard.value)) size.options.push_back(s.name);
    pick(size, chosen, standard.value == "en10220" ? "DN50" : "");
    fields.push_back(size);
    PipingField wall = choiceField("wall", "Wall");
    for (const PipeWall& w : pipeWalls(standard.value, size.value)) wall.options.push_back(w.name);
    pick(wall, chosen);
    fields.push_back(wall);
    const auto pipe = findPipeSize(standard.value, size.value);
    PipingField radius = numberField("radius", "Bend radius", 5.0, 20000.0, "mm");
    pick(radius, chosen, number(3.0 * (pipe ? pipe->outside : 60.3)));
    fields.push_back(radius);
    PipingField path = choiceField("path", "Path");
    const auto given = chosen.find("path");
    path.options = {given != chosen.end() && bendPathFrom(given->second).size() >= 2 ? given->second
                                                                                    : std::string("0 0 0;0 600 0;600 600 0;600 600 600")};
    pick(path, chosen);
    fields.push_back(path);
    return fields;
}

struct BentMade {
    std::string standard, size, wallName;
    double outside = 0.0, wall = 0.0, radius = 0.0;
    std::vector<Vec3> corners;
    BendTable table;
};

std::optional<BentMade> bentMade(const PipingChoice& chosen, std::string* error) {
    const std::vector<PipingField> fields = bentFields(chosen);
    BentMade m;
    m.standard = valueOf(fields, "standard");
    m.size = valueOf(fields, "size");
    m.wallName = valueOf(fields, "wall");
    m.radius = std::atof(valueOf(fields, "radius").c_str());
    const auto pipe = findPipeSize(m.standard, m.size);
    if (!pipe) {
        refuse(error, "no such pipe size");
        return std::nullopt;
    }
    m.outside = pipe->outside;
    for (const PipeWall& w : pipeWalls(m.standard, m.size)) {
        if (w.name == m.wallName) m.wall = w.thickness;
    }
    for (const auto& c : bendPathFrom(valueOf(fields, "path"))) m.corners.push_back(c);
    m.table = bendTable(m.corners, m.radius);
    if (!m.table.problems.empty()) {
        refuse(error, m.table.problems.front());
        return std::nullopt;
    }
    if (m.radius < m.outside / 2.0 + 1.0) {
        refuse(error, "the bend radius is smaller than the pipe");
        return std::nullopt;
    }
    return m;
}

std::string bentName(const BentMade& m) {
    const PipeStandard* standard = findPipeStandard(m.standard);
    // The path's own short mark: two bent pipes of one size and length differ in it.
    std::uint32_t hash = 2166136261u;
    for (const Vec3& c : m.corners) {
        for (const double v : c) {
            const long q = std::lround(v * 10.0);
            for (int b = 0; b < 8; ++b) hash = (hash ^ static_cast<std::uint32_t>((q >> (8 * b)) & 0xff)) * 16777619u;
        }
    }
    char mark[8];
    std::snprintf(mark, sizeof mark, "%04X", static_cast<unsigned>(hash & 0xffff));
    return std::string("Bent pipe ") + (standard ? standard->short_ : m.standard.c_str()) + " - " + number(m.outside) + " x " + number(m.wall) +
           " - R" + number(m.radius) + " - " + number(std::round(m.table.developed * 10.0) / 10.0) + " - " + mark;
}

// Straights between the bends' tangent points and an arc at each bend, the bore through.
std::optional<Document> makeBentPipe(const PipingChoice& chosen, std::string* error) {
    const auto made = bentMade(chosen, error);
    if (!made) return std::nullopt;
    const BentMade& m = *made;
    Document part(DocumentType::Part, bentName(m));
    const auto& c = m.corners;
    const std::size_t n = c.size();
    std::vector<Vec3> dir(n - 1);
    for (std::size_t i = 0; i + 1 < n; ++i) dir[i] = unitOf(sub(c[i + 1], c[i]));
    std::vector<double> tangent(n, 0.0);
    for (std::size_t i = 1; i + 1 < n; ++i) {
        const double angle = std::acos(std::clamp(dot(dir[i - 1], dir[i]), -1.0, 1.0));
        tangent[i] = m.radius * std::tan(angle / 2.0);
    }
    for (const bool cut : {false, true}) {
        const double r = cut ? m.outside / 2.0 - m.wall : m.outside / 2.0;
        if (!(r > 0.0)) continue;
        for (std::size_t i = 0; i + 1 < n; ++i) {
            const double from = tangent[i], to = norm(sub(c[i + 1], c[i])) - tangent[i + 1];
            const double extra = cut ? 0.5 : 0.0;
            const double start = from - (cut && i == 0 ? 1.0 : extra), length = to - from + (cut && i + 2 == n ? 1.0 : extra) + (cut ? extra : 0.0);
            // (A cut goes against its plane's normal.)
            if (length > 1e-6) extrudeOn(part, frameAt(add(c[i], dir[i], start), cut ? scaled(dir[i], -1.0) : dir[i]), discs({{{0.0, 0.0}, r}}), length, cut);
            if (i + 2 < n) {
                // The bend: the section at the tangent point turned about the bend's axis.
                const Vec3 in = dir[i], out = dir[i + 1];
                const double cosine = std::clamp(dot(in, out), -1.0, 1.0);
                const double angle = std::acos(cosine) * 180.0 / kPi;
                if (angle < 0.01) continue;
                const Vec3 inward = unitOf(sub(out, scaled(in, cosine)));
                const Vec3 axis = unitOf(cross(in, inward));
                const Vec3 at = add(c[i + 1], in, -tangent[i + 1]);
                revolveOn(part, frameAlong(at, axis, inward), discs({{{0.0, 0.0}, r}}), {m.radius, 0.0}, {0.0, 1.0}, angle, cut);
            }
        }
    }
    std::map<std::string, std::string> properties;
    properties["Description"] = part.name();
    properties["Standard"] = findPipeStandard(m.standard) ? findPipeStandard(m.standard)->short_ : m.standard;
    properties["Size"] = m.size;
    properties["Outside diameter"] = number(m.outside);
    properties["Wall"] = number(m.wall);
    properties["Bend radius"] = number(m.radius);
    properties["Developed length"] = number(std::round(m.table.developed * 10.0) / 10.0);
    properties["Bends"] = std::to_string(m.table.steps.size() - 1);
    std::string ybc;
    for (const BendStep& step : m.table.steps) {
        ybc += (ybc.empty() ? "" : "; ") + number(std::round(step.feed * 10.0) / 10.0);
        if (step.angle > 0.0) ybc += " / " + number(std::round(step.rotation * 10.0) / 10.0) + " / " + number(std::round(step.angle * 10.0) / 10.0);
    }
    properties["Bending (Y / B / C)"] = ybc;
    const PipeStandard* standard = findPipeStandard(m.standard);
    finish(part, standard ? standard->material : "steel", properties);
    return part;
}

std::vector<PipingPort> bentPorts(const PipingChoice& chosen) {
    std::vector<PipingPort> ports;
    const auto made = bentMade(chosen, nullptr);
    if (!made) return ports;
    const auto& c = made->corners;
    const Vec3 first = unitOf(sub(c[1], c[0])), last = unitOf(sub(c.back(), c[c.size() - 2]));
    ports.push_back({c.front(), {-first[0], -first[1], -first[2]}, made->outside, made->wall, made->size});
    ports.push_back({c.back(), last, made->outside, made->wall, made->size});
    return ports;
}

// --- Branch outlets (MSS SP-97) -----------------------------------------------------------------

// By the branch's NPS (MSS SP-97, Bonney Forge tables): the height from the run pipe's outside to
// the outlet's end (weldolet, standard weight; sockolet and thredolet, class 3000), the socket's
// depth (ASME B16.11) and a thredolet's thread (NPT effective length above NPS 2).
struct OletRow {
    const char* nps;
    double weld, socket, thread, depth, threadDepth;  // 0: not made
};
const std::vector<OletRow>& oletRows() {
    static const std::vector<OletRow> rows = {
        {"1/4", 15.9, 25.4, 25.4, 10, 0},  {"3/8", 19.1, 25.4, 25.4, 10, 0}, {"1/2", 19.1, 25.4, 25.4, 10, 0},
        {"3/4", 22.2, 27.0, 27.0, 13, 0},  {"1", 27.0, 33.3, 33.3, 13, 0},   {"1-1/4", 31.8, 33.3, 33.3, 13, 0},
        {"1-1/2", 33.3, 34.9, 34.9, 13, 0}, {"2", 38.1, 38.1, 38.1, 16, 0},  {"2-1/2", 41.3, 0, 48.4, 0, 28.9},
        {"3", 44.5, 0, 50.8, 0, 30.5},     {"4", 50.8, 0, 57.2, 0, 33.0},    {"5", 57.2, 0, 0, 0, 0},
        {"6", 60.3, 0, 0, 0, 0},           {"8", 69.9, 0, 0, 0, 0},          {"10", 77.8, 0, 0, 0, 0},
        {"12", 85.7, 0, 0, 0, 0}};
    return rows;
}
double oletHeight(const OletRow& r, const std::string& type) { return type == "weldolet" ? r.weld : type == "thredolet" ? r.thread : r.socket; }

std::vector<PipingField> oletFields(const PipingChoice& chosen) {
    std::vector<PipingField> fields;
    PipingField type = choiceField("type", "Type", {"weldolet", "sockolet", "thredolet"});
    pick(type, chosen);
    fields.push_back(type);
    PipingField standard = choiceField("standard", "Standard", {"en10220", "asme-b36.10", "iso1127", "asme-b36.19"});
    pick(standard, chosen);
    fields.push_back(standard);
    const auto row = [&](const PipeSize& p) -> const OletRow* {
        for (const OletRow& r : oletRows()) {
            if (p.nps == r.nps && oletHeight(r, type.value) > 0.0) return &r;
        }
        return nullptr;
    };
    PipingField branch = choiceField("branch", "Branch");
    for (const PipeSize& p : pipeSizes(standard.value)) {
        if (row(p)) branch.options.push_back(p.name);
    }
    PipingField size = choiceField("size", "Run pipe");
    // The run pipe: larger than the branch.
    const std::vector<PipeSize> sizes = pipeSizes(standard.value);
    pick(branch, chosen, standard.value == "en10220" || standard.value == "iso1127" ? "DN25" : "NPS 1");
    double branchOutside = 0.0;
    for (const PipeSize& p : sizes) {
        if (p.name == branch.value) branchOutside = p.outside;
    }
    for (const PipeSize& p : sizes) {
        if (p.outside > branchOutside + 1.0 && p.outside <= 1220.0) size.options.push_back(p.name);
    }
    pick(size, chosen, standard.value == "en10220" || standard.value == "iso1127" ? "DN100" : "NPS 4");
    fields.push_back(size);
    fields.push_back(branch);
    PipingField material = choiceField("material", "Material", {"steel", "stainless"});
    pick(material, chosen, standard.value == "iso1127" || standard.value == "asme-b36.19" ? "stainless" : "steel");
    fields.push_back(material);
    return fields;
}

struct OletMade {
    std::string type, standard, size, branch, material;
    double run = 0.0, outside = 0.0, bore = 0.0, height = 0.0, depth = 0.0;
};

std::optional<OletMade> oletMade(const PipingChoice& chosen, std::string* error) {
    const std::vector<PipingField> fields = oletFields(chosen);
    OletMade m;
    m.type = valueOf(fields, "type");
    m.standard = valueOf(fields, "standard");
    m.size = valueOf(fields, "size");
    m.branch = valueOf(fields, "branch");
    m.material = valueOf(fields, "material");
    const auto run = findPipeSize(m.standard, m.size);
    const auto branch = findPipeSize(m.standard, m.branch);
    if (!run || !branch || !(run->outside > branch->outside)) {
        refuse(error, "an olet's branch is smaller than its run pipe");
        return std::nullopt;
    }
    m.run = run->outside;
    m.outside = branch->outside;
    const auto walls = pipeWalls(m.standard, m.branch);
    m.bore = m.outside - 2.0 * (walls.empty() ? m.outside * 0.06 : walls.front().thickness);
    for (const OletRow& r : oletRows()) {
        if (branch->nps == r.nps) {
            m.height = oletHeight(r, m.type);
            m.depth = m.type == "sockolet" ? r.depth : m.type == "thredolet" ? (r.threadDepth > 0.0 ? r.threadDepth : r.depth + 3.0) : 0.0;
        }
    }
    if (!(m.height > 0.0)) {
        refuse(error, "no such olet size");
        return std::nullopt;
    }
    return m;
}

std::string oletName(const OletMade& m) {
    const std::string type = m.type == "weldolet" ? "Weldolet" : m.type == "sockolet" ? "Sockolet 3000" : "Thredolet 3000";
    return type + " MSS SP-97 - " + m.size + " x " + m.branch + (m.material == "stainless" ? " - stainless" : "");
}

// It stands on the run pipe (its axis the part's Z through the origin), the branch out along +Y.
std::optional<Document> makeOlet(const PipingChoice& chosen, std::string* error) {
    const auto made = oletMade(chosen, error);
    if (!made) return std::nullopt;
    const OletMade& m = *made;
    Document part(DocumentType::Part, oletName(m));
    const double rr = m.run / 2.0, top = rr + m.height;
    const double base = std::min(m.outside / 2.0 + 0.45 * m.outside + 3.0, rr * 0.98);
    const double neck = m.type == "weldolet" ? m.outside / 2.0 : m.outside / 2.0 + 0.25 * m.outside + 3.0;
    const double low = std::sqrt(std::max(rr * rr - base * base, 0.0)) - 2.0;
    // Turned about Y: wide at the run pipe, narrowing to the branch's end (a weldolet's bevel 37.5°).
    std::vector<Point2> outline_;
    outline_.push_back({0.0, low});
    outline_.push_back({base, low});
    outline_.push_back({base, rr + 0.25 * m.height});
    if (m.type == "weldolet") {
        const double bevel = std::max(0.0, (neck - m.bore / 2.0 - 1.6)) * std::tan(37.5 * kPi / 180.0);
        outline_.push_back({neck, top - bevel});
        outline_.push_back({m.bore / 2.0 + 1.6, top});
    } else {
        outline_.push_back({neck, rr + 0.45 * m.height});
        outline_.push_back({neck, top});
    }
    outline_.push_back({0.0, top});
    revolveOn(part, SketchFrame{}, outline(outline_), {0, 0}, {0, 1}, 360.0);
    // The saddle: the run pipe taken out, so it sits on it.
    extrudeOn(part, frameAt({0.0, 0.0, -m.run}, {0.0, 0.0, -1.0}), discs({{{0.0, 0.0}, rr}}), 2.0 * m.run, true);
    // The bore, and the socket (a thredolet's thread as its minor diameter).
    revolveOn(part, SketchFrame{}, outline({{0.0, low - 1.0}, {m.bore / 2.0, low - 1.0}, {m.bore / 2.0, top + 1.0}, {0.0, top + 1.0}}), {0, 0},
              {0, 1}, 360.0, true);
    if (m.depth > 0.0) {
        const double socket = m.type == "sockolet" ? m.outside / 2.0 + 0.4 : m.outside / 2.0 * 0.94;
        revolveOn(part, SketchFrame{}, outline({{0.0, top - m.depth}, {socket, top - m.depth}, {socket, top + 1.0}, {0.0, top + 1.0}}), {0, 0},
                  {0, 1}, 360.0, true);
    }
    std::map<std::string, std::string> properties;
    properties["Description"] = part.name();
    properties["Standard"] = "MSS SP-97";
    properties["Run pipe"] = m.size;
    properties["Branch"] = m.branch;
    properties["Height"] = number(m.height);
    finish(part, m.material, properties);
    return part;
}

std::vector<PipingPort> oletPorts(const PipingChoice& chosen) {
    std::vector<PipingPort> ports;
    const auto m = oletMade(chosen, nullptr);
    if (!m) return ports;
    ports.push_back({{0.0, m->run / 2.0 + m->height, 0.0}, {0, 1, 0}, m->outside, 0.0, m->branch, m->depth});
    return ports;
}

// --- Insulation -------------------------------------------------------------------------------------

std::vector<PipingField> insulationFields(const PipingChoice& chosen) {
    std::vector<PipingField> fields;
    PipingField material = choiceField("material", "Material", {"mineral-wool", "elastomer", "pu-foam"});
    pick(material, chosen);
    fields.push_back(material);
    PipingField outside = numberField("outside", "Pipe outside", 5.0, 2000.0, "mm");
    pick(outside, chosen, "114.3");
    fields.push_back(outside);
    PipingField thickness = numberField("thickness", "Thickness", 5.0, 300.0, "mm");
    pick(thickness, chosen, "50");
    fields.push_back(thickness);
    PipingField cladding = choiceField("cladding", "Cladding", {"none", "aluminium", "galvanized", "stainless"});
    pick(cladding, chosen);
    fields.push_back(cladding);
    PipingField radius = numberField("radius", "Bend radius", 5.0, 20000.0, "mm");
    pick(radius, chosen, "250");
    fields.push_back(radius);
    PipingField path = choiceField("path", "Path");
    const auto given = chosen.find("path");
    path.options = {given != chosen.end() && bendPathFrom(given->second).size() >= 2 ? given->second : std::string("0 0 0;0 1000 0")};
    pick(path, chosen);
    fields.push_back(path);
    return fields;
}

struct InsulationMade {
    std::string material, cladding;
    double outside = 0.0, thickness = 0.0, radius = 0.0;
    std::vector<Vec3> corners;
    BendTable table;
};

std::optional<InsulationMade> insulationMade(const PipingChoice& chosen, std::string* error) {
    const auto fields = insulationFields(chosen);
    InsulationMade m;
    m.material = valueOf(fields, "material");
    m.cladding = valueOf(fields, "cladding");
    m.outside = std::atof(valueOf(fields, "outside").c_str());
    m.thickness = std::atof(valueOf(fields, "thickness").c_str());
    m.radius = std::atof(valueOf(fields, "radius").c_str());
    for (const auto& c : bendPathFrom(valueOf(fields, "path"))) m.corners.push_back(c);
    m.table = bendTable(m.corners, m.radius);
    if (!m.table.problems.empty() || m.corners.size() < 2) {
        refuse(error, m.table.problems.empty() ? "an insulation needs two points" : m.table.problems.front());
        return std::nullopt;
    }
    if (m.corners.size() > 2 && m.radius <= m.outside / 2.0 + m.thickness) {
        refuse(error, "the bend is tighter than the insulation");
        return std::nullopt;
    }
    return m;
}

std::string insulationMaterialName(const std::string& material) {
    return material == "elastomer" ? "elastomer" : material == "pu-foam" ? "PU foam" : "mineral wool";
}

std::string insulationName(const InsulationMade& m) {
    std::uint32_t hash = 2166136261u;
    for (const Vec3& c : m.corners) {
        for (const double v : c) {
            const long q = std::lround(v * 10.0);
            for (int b = 0; b < 8; ++b) hash = (hash ^ static_cast<std::uint32_t>((q >> (8 * b)) & 0xff)) * 16777619u;
        }
    }
    char mark[8];
    std::snprintf(mark, sizeof mark, "%04X", static_cast<unsigned>(hash & 0xffff));
    std::string name = "Insulation " + insulationMaterialName(m.material) + " " + number(m.thickness) + " mm - pipe " + number(m.outside);
    if (m.cladding != "none") name += " - " + m.cladding + " cladding";
    return name + " - " + number(std::round(m.table.developed * 10.0) / 10.0) + " - " + mark;
}

// A tube round the pipe along the path, bent round its corners.
std::optional<Document> makeInsulation(const PipingChoice& chosen, std::string* error) {
    const auto made = insulationMade(chosen, error);
    if (!made) return std::nullopt;
    const InsulationMade& m = *made;
    Document part(DocumentType::Part, insulationName(m));
    const auto& c = m.corners;
    const std::size_t n = c.size();
    std::vector<Vec3> dir(n - 1);
    for (std::size_t i = 0; i + 1 < n; ++i) dir[i] = unitOf(sub(c[i + 1], c[i]));
    std::vector<double> tangent(n, 0.0);
    for (std::size_t i = 1; i + 1 < n; ++i) tangent[i] = m.radius * std::tan(std::acos(std::clamp(dot(dir[i - 1], dir[i]), -1.0, 1.0)) / 2.0);
    const double ro = m.outside / 2.0 + m.thickness, ri = m.outside / 2.0;
    const Sketch ring = discs({{{0.0, 0.0}, ro}, {{0.0, 0.0}, ri}});
    for (std::size_t i = 0; i + 1 < n; ++i) {
        const double from = tangent[i], to = norm(sub(c[i + 1], c[i])) - tangent[i + 1];
        if (to - from > 1e-6) extrudeOn(part, frameAt(add(c[i], dir[i], from), dir[i]), ring, to - from);
        if (i + 2 < n) {
            const Vec3 in = dir[i], out = dir[i + 1];
            const double cosine = std::clamp(dot(in, out), -1.0, 1.0);
            const double angle = std::acos(cosine) * 180.0 / kPi;
            if (angle < 0.01) continue;
            const Vec3 inward = unitOf(sub(out, scaled(in, cosine)));
            revolveOn(part, frameAlong(add(c[i + 1], in, -tangent[i + 1]), unitOf(cross(in, inward)), inward), ring, {m.radius, 0.0}, {0.0, 1.0},
                      angle);
        }
    }
    std::map<std::string, std::string> properties;
    properties["Description"] = part.name();
    properties["Material"] = insulationMaterialName(m.material);
    properties["Thickness"] = number(m.thickness);
    properties["Pipe outside"] = number(m.outside);
    properties["Length"] = number(std::round(m.table.developed * 10.0) / 10.0);
    if (m.cladding != "none") {
        properties["Cladding"] = m.cladding;
        properties["Cladding area"] = number(std::round(kPi * 2.0 * ro * m.table.developed / 1e6 * 100.0) / 100.0) + " m²";
    }
    // Its own material (its mass is the insulation's), in the cladding's colour when it has one.
    finish(part, m.material, properties);
    // See-through, so the pipe and its fittings show inside it.
    Appearance look = part.appearance();
    if (m.cladding == "aluminium") look.color = 0xFFC9CDD2;
    else if (m.cladding == "galvanized") look.color = 0xFF9EA4AA;
    else if (m.cladding == "stainless") look.color = 0xFFB4B9BF;
    look.opacity = 40;
    part.setAppearance(look);
    return part;
}

// --- Axial expansion joints (bellows) -------------------------------------------------------------

std::vector<PipingField> joinFields(const PipingChoice& chosen) {
    std::vector<PipingField> fields;
    PipingField standard = choiceField("standard", "Standard");
    for (const PipeStandard& s : pipeStandards()) standard.options.push_back(s.id);
    pick(standard, chosen, "en10220");
    fields.push_back(standard);
    PipingField size = choiceField("size", "Size");
    for (const PipeSize& p : pipeSizes(standard.value)) {
        if (p.outside >= 20.0 && p.outside <= 1220.0) size.options.push_back(p.name);
    }
    pick(size, chosen, standard.value == "en10220" ? "DN100" : "");
    fields.push_back(size);
    PipingField rating = choiceField("rating", "Pressure (PN)", {"PN6", "PN10", "PN16", "PN25", "PN40"});
    pick(rating, chosen, "PN16");
    fields.push_back(rating);
    PipingField material = choiceField("material", "Material", {"stainless"});
    pick(material, chosen);
    fields.push_back(material);
    return fields;
}

struct JointMade {
    std::string standard, size, rating;
    double outside = 0.0, wall = 0.0, length = 0.0, bellows = 0.0, travel = 0.0, rate = 0.0, area = 0.0;
    int waves = 0;
};

std::optional<JointMade> jointMade(const PipingChoice& chosen, std::string* error) {
    const auto fields = joinFields(chosen);
    JointMade m;
    m.standard = valueOf(fields, "standard");
    m.size = valueOf(fields, "size");
    m.rating = valueOf(fields, "rating");
    const auto pipe = findPipeSize(m.standard, m.size);
    if (!pipe) {
        refuse(error, "no such pipe size");
        return std::nullopt;
    }
    const double d = pipe->outside;
    m.outside = d;
    const auto walls = pipeWalls(m.standard, m.size);
    m.wall = walls.empty() ? 0.05 * d : walls.front().thickness;
    // Typical makers' axial joints with weld ends: length, bellows, travel (±, mm) and spring rate.
    m.length = d <= 62.0 ? 200.0 : d <= 115.0 ? 250.0 : d <= 220.0 ? 300.0 : d <= 330.0 ? 350.0 : 400.0;
    m.travel = d <= 62.0 ? 15.0 : d <= 115.0 ? 20.0 : d <= 220.0 ? 25.0 : 30.0;
    const double pn = std::atof(m.rating.c_str() + 2);
    m.bellows = std::round(d * 1.3 + 20.0);
    m.waves = static_cast<int>(std::clamp(std::round(m.length * 0.45 / (0.12 * d + 10.0)), 4.0, 14.0));
    m.rate = std::round(2.0 * d * (1.0 + pn / 40.0));
    const double mean = (d + m.bellows) / 2.0;
    m.area = kPi * mean * mean / 4.0;  // mm², the pressure thrust is p A
    return m;
}

std::string jointName(const JointMade& m) {
    return "Axial expansion joint " + m.size + " " + m.rating + " - L" + number(m.length) + " ±" + number(m.travel);
}

// Along +Y from the origin: a weld end, the bellows' waves, a weld end.
std::optional<Document> makeExpansionJoint(const PipingChoice& chosen, std::string* error) {
    const auto made = jointMade(chosen, error);
    if (!made) return std::nullopt;
    const JointMade& m = *made;
    Document part(DocumentType::Part, jointName(m));
    const double ro = m.outside / 2.0, ri = ro - m.wall, rb = m.bellows / 2.0, l = m.length;
    const double end = 0.25 * l, span = l - 2.0 * end;
    std::vector<Point2> half = {{ri, 0.0}, {ro, 0.0}, {ro, end}};
    const int steps = m.waves * 8;
    for (int i = 0; i <= steps; ++i) {
        const double t = static_cast<double>(i) / steps;
        const double wave = 0.5 - 0.5 * std::cos(2.0 * kPi * m.waves * t);
        half.push_back({ro + 2.0 + (rb - ro - 2.0) * wave, end + span * t});
    }
    half.push_back({ro, l - end});
    half.push_back({ro, l});
    half.push_back({ri, l});
    revolveOn(part, SketchFrame{}, outline(half), {0, 0}, {0, 1}, 360.0);
    std::map<std::string, std::string> properties;
    properties["Description"] = part.name();
    properties["Size"] = m.size;
    properties["Pressure"] = m.rating;
    properties["Axial travel"] = "±" + number(m.travel) + " mm";
    properties["Spring rate"] = number(m.rate) + " N/mm";
    properties["Effective area"] = number(std::round(m.area / 100.0)) + " cm²";
    finish(part, "stainless", properties);
    return part;
}

std::vector<PipingPort> jointPorts(const PipingChoice& chosen) {
    std::vector<PipingPort> ports;
    const auto m = jointMade(chosen, nullptr);
    if (!m) return ports;
    ports.push_back({{0, 0, 0}, {0, -1, 0}, m->outside, m->wall, m->size});
    ports.push_back({{0, m->length, 0}, {0, 1, 0}, m->outside, m->wall, m->size});
    return ports;
}

// --- Instruments on the pipe --------------------------------------------------------------------------

std::vector<PipingField> instrumentFields(const PipingChoice& chosen) {
    std::vector<PipingField> fields;
    PipingField type = choiceField("type", "Type", {"thermometer", "gauge"});
    pick(type, chosen);
    fields.push_back(type);
    PipingField dial = choiceField("dial", "Dial", {"100", "63", "160"});
    pick(dial, chosen);
    fields.push_back(dial);
    PipingField range = choiceField("range", "Range");
    range.options = type.value == "thermometer" ? std::vector<std::string>{"0-120 °C", "0-60 °C", "0-160 °C", "0-250 °C", "0-400 °C"}
                                                : std::vector<std::string>{"0-10 bar", "0-4 bar", "0-6 bar", "0-16 bar", "0-25 bar", "0-40 bar"};
    pick(range, chosen);
    fields.push_back(range);
    PipingField stem = numberField("stem", "Stem", 20.0, 1000.0, "mm");
    pick(stem, chosen, "100");
    if (type.value == "thermometer") fields.push_back(stem);
    return fields;
}

std::string instrumentName(const std::vector<PipingField>& f) {
    const std::string type = valueOf(f, "type");
    if (type == "thermometer") {
        return "Dial thermometer D" + valueOf(f, "dial") + " " + valueOf(f, "range") + " - well G 1/2 x " + valueOf(f, "stem");
    }
    return "Pressure gauge D" + valueOf(f, "dial") + " " + valueOf(f, "range") + " - G 1/2, valve";
}

// It screws into a G 1/2 boss at the origin, outwards along +Y (a thermowell's stem down -Y into the pipe).
std::optional<Document> makeInstrument(const PipingChoice& chosen, std::string* error) {
    (void)error;
    const auto f = instrumentFields(chosen);
    Document part(DocumentType::Part, instrumentName(f));
    const double dial = std::atof(valueOf(f, "dial").c_str());
    const double hex = 27.0 / std::sqrt(3.0);  // 27 across the flats
    std::vector<Point2> hexagon;
    for (int i = 0; i < 6; ++i) hexagon.push_back({hex * std::cos(kPi / 3.0 * i), hex * std::sin(kPi / 3.0 * i)});
    if (valueOf(f, "type") == "thermometer") {
        const double stem = std::atof(valueOf(f, "stem").c_str());
        // The thermowell: its stem into the pipe, the thread, the hexagon; the thermometer's case on top, dial up.
        revolveOn(part, SketchFrame{}, outline({{0.0, -stem}, {4.5, -stem}, {6.0, -stem + 10.0}, {6.0, 0.0}, {10.4, 0.0}, {10.4, 14.0}, {0.0, 14.0}}), {0, 0},
                  {0, 1}, 360.0);
        extrudeOn(part, frameAt({0, 14.0, 0}, {0, 1, 0}), outline(hexagon), 12.0);
        extrudeOn(part, frameAt({0, 26.0, 0}, {0, 1, 0}), discs({{{0.0, 0.0}, 6.0}}), 30.0);
        extrudeOn(part, frameAt({0, 56.0, 0}, {0, 1, 0}), discs({{{0.0, 0.0}, dial / 2.0 + 3.0}}), 0.45 * dial);
    } else {
        // The gauge valve's body and handle, the siphon-less stem, the case standing up, dial towards +Z.
        extrudeOn(part, frameAt({0, 0, 0}, {0, 1, 0}), outline(hexagon), 14.0);
        extrudeOn(part, frameAt({0, 14.0, 0}, {0, 1, 0}), outline({{-14.0, -14.0}, {14.0, -14.0}, {14.0, 14.0}, {-14.0, 14.0}}), 36.0);
        extrudeOn(part, frameAt({0, 32.0, 14.0}, {0, 0, 1}), discs({{{0.0, 0.0}, 4.0}}), 30.0);
        extrudeOn(part, frameAt({0, 50.0, 0}, {0, 1, 0}), discs({{{0.0, 0.0}, 7.0}}), 30.0);
        extrudeOn(part, frameAt({0, 80.0 + dial / 2.0, -0.18 * dial}, {0, 0, 1}), discs({{{0.0, 0.0}, dial / 2.0 + 3.0}}), 0.36 * dial);
    }
    std::map<std::string, std::string> properties;
    properties["Description"] = part.name();
    properties["Range"] = valueOf(f, "range");
    properties["Dial"] = valueOf(f, "dial");
    properties["Connection"] = "G 1/2";
    properties["Standard"] = valueOf(f, "type") == "thermometer" ? "EN 13190, thermowell DIN 43772" : "EN 837-1";
    finish(part, "stainless", properties);
    return part;
}


// --- Equipment: a centrifugal pump to EN 733, a vertical vessel, a flat-bottomed tank, a
// shell and tube heat exchanger, a compressor - each with its flanged nozzles (EN 1092-1 type 11,
// raised face), whose faces are the equipment's ports: where routes start and end. -------------

// EN 733 (10 bar end suction pumps): the suction (axial) and discharge (radial, up) nozzles, and
// the main sizes - a: the suction face to the discharge's centre line, f: the discharge's centre
// line to the shaft's end, h1: the shaft over the feet, h2: the discharge face over the shaft.
struct Pump733 {
    const char* size;
    int suction, discharge;
    double a, f, h1, h2;
};
const std::vector<Pump733>& pumps733() {
    static const std::vector<Pump733> rows = {
        {"32-125", 50, 32, 80, 360, 112, 140},   {"32-160", 50, 32, 80, 360, 132, 160},   {"32-200", 50, 32, 80, 360, 160, 180},
        {"32-250", 50, 32, 100, 360, 180, 225},  {"40-125", 65, 40, 80, 360, 112, 140},   {"40-160", 65, 40, 80, 360, 132, 160},
        {"40-200", 65, 40, 100, 360, 160, 180},  {"40-250", 65, 40, 100, 360, 180, 225},  {"40-315", 65, 40, 125, 470, 225, 250},
        {"50-125", 65, 50, 100, 360, 132, 160},  {"50-160", 65, 50, 100, 360, 160, 180},  {"50-200", 65, 50, 100, 360, 160, 200},
        {"50-250", 65, 50, 100, 360, 180, 225},  {"50-315", 65, 50, 125, 470, 225, 280},  {"65-125", 80, 65, 100, 360, 160, 180},
        {"65-160", 80, 65, 100, 360, 160, 200},  {"65-200", 80, 65, 100, 360, 180, 225},  {"65-250", 80, 65, 100, 470, 200, 250},
        {"65-315", 80, 65, 125, 470, 225, 280},  {"80-160", 100, 80, 125, 360, 180, 225}, {"80-200", 100, 80, 125, 360, 180, 250},
        {"80-250", 100, 80, 125, 470, 200, 280}, {"80-315", 100, 80, 125, 470, 250, 315}, {"100-200", 125, 100, 125, 470, 200, 280},
        {"100-250", 125, 100, 140, 470, 225, 280}, {"100-315", 125, 100, 140, 470, 250, 315}, {"100-400", 125, 100, 140, 530, 280, 355},
        {"125-250", 150, 125, 140, 470, 250, 355}};
    return rows;
}

const std::vector<std::string>& nozzleSizes() {
    static const std::vector<std::string> sizes = {"DN15", "DN20", "DN25", "DN32", "DN40", "DN50", "DN65", "DN80", "DN100",
                                                   "DN125", "DN150", "DN200", "DN250", "DN300"};
    return sizes;
}

std::vector<PipingField> equipmentFields(const PipingChoice& chosen) {
    std::vector<PipingField> fields;
    PipingField type = choiceField("type", "Equipment", {"pump", "vessel", "tank", "exchanger", "compressor"});
    pick(type, chosen);
    fields.push_back(type);
    const auto dn = [&](const std::string& id, const std::string& label, const std::string& fallback, bool optional) {
        std::vector<std::string> options = nozzleSizes();
        if (optional) options.insert(options.begin(), "none");
        PipingField f = choiceField(id, label, options);
        pick(f, chosen, fallback);
        fields.push_back(f);
    };
    if (type.value == "pump") {
        std::vector<std::string> sizes;
        for (const Pump733& p : pumps733()) sizes.push_back(p.size);
        PipingField size = choiceField("size", "Size (EN 733)", sizes);
        pick(size, chosen, "50-160");
        fields.push_back(size);
    } else if (type.value == "vessel" || type.value == "tank") {
        PipingField diameter = choiceField("diameter", "Diameter", {"400", "500", "600", "800", "1000", "1200", "1400", "1600", "2000", "2400", "3000"});
        pick(diameter, chosen, "1000");
        fields.push_back(diameter);
        PipingField height = numberField("height", type.value == "vessel" ? "Height (tangent to tangent)" : "Height", 500.0, 15000.0, "mm");
        pick(height, chosen, "2000");
        fields.push_back(height);
        dn("inlet", "Inlet", "DN80", false);
        dn("outlet", "Outlet", "DN80", false);
        dn("side", "Side nozzle", "none", true);
    } else if (type.value == "exchanger") {
        PipingField shell = choiceField("shell", "Shell", {"DN150", "DN200", "DN250", "DN300", "DN400", "DN500", "DN600", "DN800", "DN1000"});
        pick(shell, chosen, "DN300");
        fields.push_back(shell);
        PipingField length = numberField("length", "Tube length", 1000.0, 9000.0, "mm");
        pick(length, chosen, "3000");
        fields.push_back(length);
        dn("shellNozzles", "Shell nozzles", "DN80", false);
        dn("tubeNozzles", "Tube nozzles", "DN65", false);
    } else {
        dn("inlet", "Suction", "DN100", false);
        dn("outlet", "Discharge", "DN80", false);
    }
    PipingField rating = choiceField("rating", "Nozzle flanges", {"PN10", "PN16", "PN25", "PN40"});
    pick(rating, chosen, "PN16");
    fields.push_back(rating);
    return fields;
}

// A nozzle: where its flange's face is, which way it looks, its size.
struct Nozzle {
    std::string name;  // "N1 suction"
    Vec3 face, out;
    std::string size;
};

double shellOutside(const std::string& dn) {
    const auto pipe = findPipeSize("en10220", dn);
    return pipe ? pipe->outside : std::atof(dn.c_str() + 2) * 1.05;
}

// The equipment's nozzles and its body's main sizes, as its fields give them.
struct EquipmentMade {
    std::string type, name, rating;
    std::vector<Nozzle> nozzles;
    const Pump733* pump = nullptr;
    double diameter = 0.0, height = 0.0, legs = 0.0, length = 0.0;
};
EquipmentMade equipmentMade(const PipingChoice& chosen) {
    const auto f = equipmentFields(chosen);
    EquipmentMade m;
    m.type = valueOf(f, "type");
    m.rating = valueOf(f, "rating");
    const auto stub = [&](const std::string& dn) {
        // A nozzle stands out of the body: its neck at least 150 mm, more for big ones.
        return std::max(150.0, shellOutside(dn) * 0.8 + 80.0);
    };
    if (m.type == "pump") {
        for (const Pump733& p : pumps733()) {
            if (valueOf(f, "size") == p.size) m.pump = &p;
        }
        const Pump733& p = *m.pump;
        m.nozzles = {{"N1 suction", {-p.a, 0, 0}, {-1, 0, 0}, "DN" + std::to_string(p.suction)},
                     {"N2 discharge", {0, p.h2, 0}, {0, 1, 0}, "DN" + std::to_string(p.discharge)}};
        m.name = std::string("Centrifugal pump EN 733 - ") + p.size + " - " + m.rating;
    } else if (m.type == "vessel" || m.type == "tank") {
        m.diameter = std::atof(valueOf(f, "diameter").c_str());
        m.height = std::atof(valueOf(f, "height").c_str());
        const double r = m.diameter / 2.0;
        const std::string in = valueOf(f, "inlet"), out = valueOf(f, "outlet"), side = valueOf(f, "side");
        if (m.type == "vessel") {
            // Standing on legs, its dished heads (EN 13445 torispherical, about D/4 deep) above and below.
            m.legs = std::max(600.0, stub(out) + 250.0);
            const double head = m.diameter * 0.255;
            m.nozzles = {{"N1 inlet", {0, m.legs + head + m.height + head + stub(in) * 0.6, 0}, {0, 1, 0}, in},
                         {"N2 outlet", {0, m.legs - stub(out) * 0.6, 0}, {0, -1, 0}, out}};
            if (side != "none") m.nozzles.push_back({"N3", {r + stub(side), m.legs + head + m.height * 0.5, 0}, {1, 0, 0}, side});
            m.name = "Vertical vessel D" + number(m.diameter) + " x " + number(m.height) + " - " + m.rating;
        } else {
            // A flat bottom on the ground, a cone roof (1:5); the outlet low in the side.
            const double roof = r / 5.0;
            m.nozzles = {{"N1 inlet", {0, m.height + roof + stub(in) * 0.6, 0}, {0, 1, 0}, in},
                         {"N2 outlet", {r + stub(out), std::max(250.0, shellOutside(out)), 0}, {1, 0, 0}, out}};
            if (side != "none") m.nozzles.push_back({"N3", {-r - stub(side), m.height * 0.5, 0}, {-1, 0, 0}, side});
            m.name = "Tank D" + number(m.diameter) + " x " + number(m.height) + " - " + m.rating;
        }
    } else if (m.type == "exchanger") {
        m.diameter = shellOutside(valueOf(f, "shell"));
        m.length = std::atof(valueOf(f, "length").c_str());
        const double r = m.diameter / 2.0, axis = m.diameter * 0.6 + 350.0;  // on saddles
        const std::string shell = valueOf(f, "shellNozzles"), tube = valueOf(f, "tubeNozzles");
        const double channel = std::max(300.0, m.diameter * 0.8);
        m.height = axis;
        // Along X: the channel (tube side) from 0 to 'channel', the shell from there to its end.
        m.nozzles = {{"N1 shell inlet", {channel + 250.0, axis + r + stub(shell), 0}, {0, 1, 0}, shell},
                     {"N2 shell outlet", {channel + m.length - 250.0, axis - r - stub(shell) * 0.5, 0}, {0, -1, 0}, shell},
                     {"N3 tube inlet", {channel * 0.5, axis - r - stub(tube) * 0.5, 0}, {0, -1, 0}, tube},
                     {"N4 tube outlet", {channel * 0.5, axis + r + stub(tube), 0}, {0, 1, 0}, tube}};
        m.name = "Shell and tube heat exchanger " + valueOf(f, "shell") + " x " + number(m.length) + " - " + m.rating;
    } else {
        const std::string in = valueOf(f, "inlet"), out = valueOf(f, "outlet");
        const double size = std::max(shellOutside(in), shellOutside(out));
        m.length = 1200.0 + 6.0 * size;
        m.height = 600.0 + 3.0 * size;
        m.diameter = 800.0 + 3.0 * size;  // the skid's width
        m.nozzles = {{"N1 suction", {m.length * 0.3, m.height + stub(in), 0}, {0, 1, 0}, in},
                     {"N2 discharge", {m.length * 0.3, m.height * 0.55, m.diameter / 2.0 + stub(out)}, {0, 0, 1}, out}};
        m.name = "Compressor - " + in + " / " + out + " - " + m.rating;
    }
    return m;
}

// A nozzle's neck from the body to its flange, and the flange (raised face, drilled).
void nozzleOn(Document& part, const Nozzle& n, const std::string& rating, double reach) {
    const auto dims = flangeDims("en1092-1", "11", rating, n.size, "B1");
    const auto pipe = findPipeSize("en10220", n.size);
    const double ro = pipe ? pipe->outside / 2.0 : 50.0;
    const Vec3 back{-n.out[0], -n.out[1], -n.out[2]};
    const double flange = dims ? dims->length : 50.0;
    // The neck: from inside the body out to the flange's hub.
    extrudeOn(part, frameAt(add(n.face, back, reach), n.out), discs({{{0.0, 0.0}, ro}}), reach - flange + 1.0);
    if (!dims) return;
    // The flange: its plate, then its hub to the neck; the face's ring standing out of the plate.
    extrudeOn(part, frameAt(add(n.face, back, dims->thickness), n.out), discs({{{0.0, 0.0}, dims->outside / 2.0}}), dims->thickness - dims->raisedHeight);
    extrudeOn(part, frameAt(add(n.face, back, dims->raisedHeight), n.out), discs({{{0.0, 0.0}, dims->raisedFace / 2.0}}), dims->raisedHeight);
    extrudeOn(part, frameAt(add(n.face, back, flange), n.out), discs({{{0.0, 0.0}, std::max(ro, dims->hub / 2.0)}}), flange - dims->thickness + 0.5);
    std::vector<std::pair<Point2, double>> holes;
    for (int i = 0; i < dims->holes; ++i) {
        const double a = 2.0 * kPi * (i + 0.5) / dims->holes;
        holes.push_back({{dims->boltCircle / 2.0 * std::cos(a), dims->boltCircle / 2.0 * std::sin(a)}, dims->hole / 2.0});
    }
    extrudeOn(part, frameAt(add(n.face, n.out, 1.0), back), discs(holes), dims->thickness + 2.0, true);
    // The bore through the face.
    const double bore = pipe ? ro - wallNamed("en10220", n.size, pipeWalls("en10220", n.size).front().name) : ro * 0.9;
    extrudeOn(part, frameAt(add(n.face, n.out, 1.0), back), discs({{{0.0, 0.0}, bore}}), reach * 0.6, true);
}

std::optional<Document> makeEquipment(const PipingChoice& chosen, std::string* error) {
    const EquipmentMade m = equipmentMade(chosen);
    if (m.type == "pump" && m.pump == nullptr) {
        if (error) *error = "no such pump";
        return std::nullopt;
    }
    Document part(DocumentType::Part, m.name);
    // A box between two corners, its sides along the axes.
    const auto block = [&](const Vec3& low, const Vec3& high) {
        // Sketched on the plane y = low.y facing up: frameAt gives its x along -X... so a square
        // outline about the middle, drawn the same either way.
        const double cx = (low[0] + high[0]) / 2.0, cz = (low[2] + high[2]) / 2.0;
        const double hx = (high[0] - low[0]) / 2.0, hz = (high[2] - low[2]) / 2.0;
        const SketchFrame frame = frameAt({cx, low[1], cz}, {0, 1, 0});
        // frame.x and frame.y lie in the XZ plane: project the half sizes on them.
        const double ux = std::fabs(frame.x[0]) > 0.5 ? hx : hz, uy = std::fabs(frame.y[0]) > 0.5 ? hx : hz;
        extrudeOn(part, frame, outline({{-ux, -uy}, {ux, -uy}, {ux, uy}, {-ux, uy}}), high[1] - low[1]);
    };
    const auto cylinder = [&](const Vec3& from, const Vec3& axis, double radius, double length) {
        extrudeOn(part, frameAt(from, axis), discs({{{0.0, 0.0}, radius}}), length);
    };
    std::string material = "steel";
    std::uint32_t colour = 0;
    if (m.type == "pump") {
        const Pump733& p = *m.pump;
        const auto ds = findPipeSize("en10220", "DN" + std::to_string(p.suction));
        const auto dd = findPipeSize("en10220", "DN" + std::to_string(p.discharge));
        const double rs = ds ? ds->outside / 2.0 : 40.0, rd = dd ? dd->outside / 2.0 : 30.0;
        // The volute: a disc about the shaft (X), the impeller's size and a bit.
        const double impeller = std::atof(std::string(p.size).substr(std::string(p.size).find('-') + 1).c_str());
        const double rv = std::max(impeller * 0.62, p.h2 * 0.55);
        const double depth = std::max(p.a * 0.8, rs * 2.2);
        cylinder({-depth * 0.55, 0, 0}, {1, 0, 0}, rv, depth);
        // The suction: along the shaft to its face; the discharge up to its face.
        nozzleOn(part, m.nozzles[0], m.rating, p.a - depth * 0.55 + rs);
        nozzleOn(part, m.nozzles[1], m.rating, p.h2 - rv * 0.5);
        // The bearing bracket and the shaft's end.
        const double bracket = std::max(45.0, p.h1 * 0.34);
        cylinder({depth * 0.45, 0, 0}, {1, 0, 0}, bracket, p.f * 0.82 - depth * 0.45);
        cylinder({p.f * 0.82, 0, 0}, {1, 0, 0}, p.h1 * 0.12 + 8.0, p.f * 0.18);
        // The feet under the volute and the bracket, down to h1.
        block({-depth * 0.4, -p.h1, -rv * 0.75}, {depth * 0.4, -rv * 0.7, rv * 0.75});
        block({p.f * 0.55, -p.h1, -bracket * 1.6}, {p.f * 0.75, -bracket * 0.8, bracket * 1.6});
        // The coupling, the motor (IEC frame about h1 high) and the base plate under them.
        const double motor = p.h1 * 2.6 + 200.0, rm = p.h1 * 0.85;
        cylinder({p.f, 0, 0}, {1, 0, 0}, p.h1 * 0.25 + 20.0, 110.0);
        cylinder({p.f + 110.0, 0, 0}, {1, 0, 0}, rm, motor);
        block({p.f + 110.0 + motor * 0.1, -p.h1, -rm * 0.9}, {p.f + 110.0 + motor * 0.9, -rm * 0.75, rm * 0.9});
        block({-p.a - 60.0, -p.h1 - 120.0, -std::max(rv, rm) - 80.0}, {p.f + 110.0 + motor + 80.0, -p.h1, std::max(rv, rm) + 80.0});
        material = "cast-iron";
        colour = 0xFF2F5FA0;
    } else if (m.type == "vessel" || m.type == "tank") {
        const double r = m.diameter / 2.0;
        if (m.type == "vessel") {
            const double head = m.diameter * 0.255, bottom = m.legs + head;
            cylinder({0, bottom, 0}, {0, 1, 0}, r, m.height);
            // Torispherical heads, as an elliptical outline turned about the axis.
            for (const int top : {0, 1}) {
                std::vector<Point2> profile = {{0.0, 0.0}};
                for (int i = 0; i <= 12; ++i) {
                    const double a = (kPi / 2.0) * i / 12.0;
                    profile.push_back({r * std::cos(a), head * std::sin(a)});
                }
                const Vec3 at = top ? Vec3{0, bottom + m.height, 0} : Vec3{0, bottom, 0};
                const Vec3 axis = top ? Vec3{0, 1, 0} : Vec3{0, -1, 0};
                std::reverse(profile.begin() + 1, profile.end());
                revolveOn(part, frameAlong(at, axis, {1, 0, 0}), outline(profile), {0, 0}, {0, 1}, 360.0);
            }
            // Four legs of angle (as square tubes) from the ground to the shell.
            const double leg = std::max(80.0, m.diameter * 0.08);
            for (int i = 0; i < 4; ++i) {
                const double a = kPi / 4.0 + i * kPi / 2.0;
                const double x = (r - leg * 0.3) * std::cos(a), z = (r - leg * 0.3) * std::sin(a);
                block({x - leg / 2.0, 0.0, z - leg / 2.0}, {x + leg / 2.0, bottom + m.height * 0.15, z + leg / 2.0});
            }
            nozzleOn(part, m.nozzles[0], m.rating, m.nozzles[0].face[1] - (bottom + m.height + head * 0.6));
            nozzleOn(part, m.nozzles[1], m.rating, m.legs + head * 0.6 - m.nozzles[1].face[1]);
            if (m.nozzles.size() > 2) nozzleOn(part, m.nozzles[2], m.rating, m.nozzles[2].face[0] - r + 20.0);
        } else {
            const double roof = r / 5.0;
            cylinder({0, 0, 0}, {0, 1, 0}, r, m.height);
            revolveOn(part, frameAlong({0, m.height, 0}, {0, 1, 0}, {1, 0, 0}), outline({{0.0, 0.0}, {r + 30.0, 0.0}, {0.0, roof}}), {0, 0}, {0, 1}, 360.0);
            nozzleOn(part, m.nozzles[0], m.rating, m.nozzles[0].face[1] - m.height - roof + 30.0);
            nozzleOn(part, m.nozzles[1], m.rating, m.nozzles[1].face[0] - r + 20.0);
            if (m.nozzles.size() > 2) nozzleOn(part, m.nozzles[2], m.rating, -m.nozzles[2].face[0] - r + 20.0);
        }
        colour = 0xFFB9C0C6;
    } else if (m.type == "exchanger") {
        const double r = m.diameter / 2.0, axis = m.height, channel = std::max(300.0, m.diameter * 0.8);
        // The channel, the tube sheets' flanges, the shell, the rear head.
        cylinder({0, axis, 0}, {1, 0, 0}, r, channel);
        cylinder({channel - 40.0, axis, 0}, {1, 0, 0}, r + 60.0, 80.0);
        cylinder({channel, axis, 0}, {1, 0, 0}, r, m.length);
        cylinder({channel + m.length - 40.0, axis, 0}, {1, 0, 0}, r + 60.0, 80.0);
        cylinder({channel + m.length, axis, 0}, {1, 0, 0}, r, std::max(200.0, r * 0.8));
        // Two saddles.
        for (const double x : {channel + m.length * 0.2, channel + m.length * 0.8}) {
            block({x - 100.0, 0.0, -r * 0.85}, {x + 100.0, axis - r * 0.6, r * 0.85});
        }
        nozzleOn(part, m.nozzles[0], m.rating, m.nozzles[0].face[1] - axis);
        nozzleOn(part, m.nozzles[1], m.rating, axis - m.nozzles[1].face[1]);
        nozzleOn(part, m.nozzles[2], m.rating, axis - m.nozzles[2].face[1]);
        nozzleOn(part, m.nozzles[3], m.rating, m.nozzles[3].face[1] - axis);
        colour = 0xFF9DA7AF;
    } else {
        // The skid, the casing, the motor beside it.
        block({0.0, 0.0, -m.diameter / 2.0}, {m.length, 150.0, m.diameter / 2.0});
        block({m.length * 0.05, 150.0, -m.diameter * 0.35}, {m.length * 0.55, m.height, m.diameter * 0.35});
        cylinder({m.length * 0.6, m.height * 0.5, 0}, {1, 0, 0}, m.height * 0.32, m.length * 0.36);
        nozzleOn(part, m.nozzles[0], m.rating, m.nozzles[0].face[1] - m.height + 20.0);
        nozzleOn(part, m.nozzles[1], m.rating, m.nozzles[1].face[2] - m.diameter * 0.35 + 20.0);
        colour = 0xFF4F8A55;
    }
    std::map<std::string, std::string> properties;
    properties["Description"] = m.name;
    properties["Equipment"] = m.type;
    properties["Nozzle flanges"] = "EN 1092-1 type 11 " + m.rating;
    for (std::size_t i = 0; i < m.nozzles.size(); ++i) {
        const Nozzle& n = m.nozzles[i];
        // "x y z dx dy dz size name": what a route needs to start at it.
        properties["Nozzle " + std::to_string(i + 1)] = number(n.face[0]) + " " + number(n.face[1]) + " " + number(n.face[2]) + " " +
                                                        number(n.out[0]) + " " + number(n.out[1]) + " " + number(n.out[2]) + " " + n.size + " " +
                                                        m.rating + " " + n.name;
    }
    finish(part, material, properties);
    Appearance look = part.appearance();
    look.color = colour;
    part.setAppearance(look);
    return part;
}

std::vector<PipingPort> equipmentPorts(const PipingChoice& chosen) {
    std::vector<PipingPort> ports;
    const EquipmentMade m = equipmentMade(chosen);
    for (const Nozzle& n : m.nozzles) {
        const auto pipe = findPipeSize("en10220", n.size);
        PipingPort port;
        port.point = n.face;
        port.direction = n.out;
        port.outside = pipe ? pipe->outside : 0.0;
        port.size = n.size;
        port.name = n.name;
        ports.push_back(port);
    }
    return ports;
}


// --- Springs: a variable spring hanger (a can over the pipe on its rod and clamp), a variable spring
// support (the can on the steel under the pipe, its load column up to a slide plate), two on a
// riser's clamp, or a constant hanger (a frame with the spring and the bell crank) - their sizes as
// selectSpring gives them, their dimensions an envelope as makers build them. -----------------

std::vector<PipingField> springFields(const PipingChoice& chosen) {
    std::vector<PipingField> fields;
    PipingField type = choiceField("type", "Spring", {"variable", "constant"});
    pick(type, chosen, "variable");
    fields.push_back(type);
    PipingField mount = choiceField("mount", "Mounting", {"hanger", "base", "riser"});
    pick(mount, chosen, "hanger");
    fields.push_back(mount);
    std::vector<std::string> sizes;
    if (type.value == "variable") {
        for (const SpringSize& s : variableSpringSizes()) sizes.push_back(s.size);
    } else {
        for (int i = 1; i <= 30; ++i) sizes.push_back(std::to_string(i));
    }
    PipingField size = choiceField("size", "Size", sizes);
    pick(size, chosen, type.value == "variable" ? "7" : "8");
    fields.push_back(size);
    if (type.value == "variable") {
        PipingField series = choiceField("series", "Travel series", {"S", "M", "L"});
        pick(series, chosen, "M");
        fields.push_back(series);
    } else {
        std::vector<std::string> travels;
        for (const double t : constantHangerTravels()) travels.push_back(number(t));
        PipingField travel = choiceField("travel", "Total travel", travels);
        pick(travel, chosen, "150");
        fields.push_back(travel);
    }
    PipingField outside = numberField("outside", "Pipe outside", 10.0, 1600.0, "mm");
    pick(outside, chosen, "114.3");
    fields.push_back(outside);
    PipingField load = numberField("load", "Hot load", 10.0, 1e6, "N");
    pick(load, chosen, "2000");
    fields.push_back(load);
    if (type.value == "variable") {
        PipingField cold = numberField("cold", "Cold load", 10.0, 1e6, "N");
        pick(cold, chosen, load.value);
        fields.push_back(cold);
    }
    PipingField movement = numberField("movement", "Movement (up +)", -500.0, 500.0, "mm");
    pick(movement, chosen, "0");
    fields.push_back(movement);
    if (mount.value == "hanger") {
        PipingField rod = numberField("rod", "Rod length", 100.0, 5000.0, "mm");
        pick(rod, chosen, "500");
        fields.push_back(rod);
    } else {
        PipingField height = numberField("height", "Height under the pipe", 50.0, 3000.0, "mm");
        pick(height, chosen, "450");
        fields.push_back(height);
    }
    return fields;
}

std::string springName(const PipingChoice& chosen) {
    const auto f = springFields(chosen);
    const std::string type = valueOf(f, "type"), mount = valueOf(f, "mount");
    const double load = std::atof(valueOf(f, "load").c_str());
    const std::string riser = mount == "riser" ? " x2 riser" : "";
    if (type == "constant") {
        return std::string(mount == "hanger" ? "Constant hanger " : "Constant support ") + valueOf(f, "size") + "-" + valueOf(f, "travel") + riser +
               " - " + number(load / 1000.0) + " kN";
    }
    return std::string(mount == "hanger" ? "Variable spring hanger " : "Variable spring support ") + valueOf(f, "size") + " " +
           valueOf(f, "series") + riser + " - " + number(load / 1000.0) + "/" + number(std::atof(valueOf(f, "cold").c_str()) / 1000.0) + " kN";
}

std::optional<Document> makeSpring(const PipingChoice& chosen, std::string* error) {
    (void)error;
    const auto f = springFields(chosen);
    const std::string type = valueOf(f, "type"), mount = valueOf(f, "mount"), size = valueOf(f, "size");
    const double r = std::atof(valueOf(f, "outside").c_str()) / 2.0;
    const double load = std::atof(valueOf(f, "load").c_str());
    Document part(DocumentType::Part, springName(chosen));
    const double bw = std::clamp(0.8 * r, 40.0, 120.0), t = std::clamp(0.12 * r, 6.0, 16.0);
    const std::string rodName = hangerRod(load);
    const double rodRadius = std::atof(rodName.c_str() + 1) / 2.0;
    // A box between two corners (its sides along the part's axes), a cylinder along an axis.
    const auto block = [&](const Vec3& low, const Vec3& high) {
        // Drawn on the plane z = low (x along X, y along Y), out along +Z.
        extrudeOn(part, frameAlong({low[0], low[1], low[2]}, {0, 1, 0}, {1, 0, 0}),
                  outline({{0.0, 0.0}, {high[0] - low[0], 0.0}, {high[0] - low[0], high[1] - low[1]}, {0.0, high[1] - low[1]}}),
                  high[2] - low[2]);
    };
    const auto cylinder = [&](const Vec3& from, const Vec3& axis, double radius, double length) {
        extrudeOn(part, frameAt(from, axis), discs({{{0.0, 0.0}, radius}}), length);
    };
    // A ring about an axis through 'at': from radius a to b, 'width' along the axis.
    const auto ring = [&](const Vec3& at, const Vec3& axis, const Vec3& radial, double a, double b, double width) {
        revolveOn(part, frameAlong(at, axis, radial), outline({{a, 0.0}, {b, 0.0}, {b, width}, {a, width}}), {0.0, 0.0}, {0.0, 1.0}, 360.0);
    };
    // The spring can: casing, end plates; 'up' the way its load column or rod leaves.
    double canD = 0.0, canH = 0.0;
    if (type == "variable") {
        std::tie(canD, canH) = springCasing(size, valueOf(f, "series"));
    } else {
        const int n = std::atoi(size.c_str());
        canD = 110.0 + 9.0 * n;
        canH = 260.0 + 0.9 * std::atof(valueOf(f, "travel").c_str()) + 14.0 * n;
    }
    const auto can = [&](const Vec3& bottom, const Vec3& up, double d, double h) {
        cylinder(bottom, up, d / 2.0, h);
        // End plates standing out, and the load scale's window on its side.
        cylinder(bottom, up, d / 2.0 + 8.0, 10.0);
        cylinder(add(bottom, up, h - 10.0), up, d / 2.0 + 8.0, 10.0);
    };
    if (mount == "hanger" || mount == "base") {
        // The pipe clamp (two halves bolted at the ears) or, under the pipe, a slide plate.
        if (mount == "hanger") {
            ring({0, -bw / 2.0, 0}, {0, 1, 0}, {1, 0, 0}, r, r + t, bw);
            for (const double side : {-1.0, 1.0}) {
                block({r, -bw / 2.0, side > 0 ? rodRadius + 4.0 : -rodRadius - 4.0 - t}, {r + t + rodRadius * 2.0 + 40.0, bw / 2.0, side > 0 ? rodRadius + 4.0 + t : -rodRadius - 4.0});
            }
            cylinder({r + t + rodRadius + 20.0, 0, -rodRadius - t - 12.0}, {0, 0, 1}, rodRadius * 0.9, 2.0 * (rodRadius + t + 12.0));
        }
        if (type == "variable" && mount == "hanger") {
            const double rod = std::atof(valueOf(f, "rod").c_str());
            const double bottom = r + t + rodRadius + 20.0;
            const double canAt = bottom + rod;
            // The rod with its turnbuckle, into the can's bottom.
            cylinder({bottom, 0, 0}, {1, 0, 0}, rodRadius, rod + 20.0);
            block({bottom + rod * 0.4, -rodRadius * 1.6, -rodRadius * 1.6}, {bottom + rod * 0.4 + 6.0 * rodRadius, rodRadius * 1.6, rodRadius * 1.6});
            can({canAt, 0, 0}, {1, 0, 0}, canD, canH);
            // The load scale on its side, and the top lug with its pin.
            block({canAt + canH * 0.2, -canD / 2.0 - 6.0, -18.0}, {canAt + canH * 0.8, -canD / 2.0 + 4.0, 18.0});
            block({canAt + canH, -12.0, -rodRadius * 2.0 - 10.0}, {canAt + canH + rodRadius * 4.0 + 30.0, 12.0, rodRadius * 2.0 + 10.0});
            cylinder({canAt + canH + rodRadius * 2.0 + 12.0, -25.0, 0}, {0, 1, 0}, rodRadius * 0.9, 50.0);
        } else if (type == "variable") {
            // On the steel: base plate, the can, its load column up to the slide plate under the pipe.
            const double height = std::atof(valueOf(f, "height").c_str());
            const double steel = -r - height;
            const double plate = canD + 60.0;
            block({steel, -plate / 2.0, -plate / 2.0}, {steel + 15.0, plate / 2.0, plate / 2.0});
            can({steel + 15.0, 0, 0}, {1, 0, 0}, canD, canH);
            const double top = steel + 15.0 + canH;
            cylinder({top, 0, 0}, {1, 0, 0}, std::max(rodRadius * 2.0, canD * 0.22), std::max(1.0, -r - 20.0 - top));
            block({-r - 20.0, -std::max(bw, 1.2 * r), -std::max(0.7 * r, 60.0)}, {-r, std::max(bw, 1.2 * r), std::max(0.7 * r, 60.0)});
            block({steel + 15.0 + canH * 0.2, -canD / 2.0 - 6.0, -18.0}, {steel + 15.0 + canH * 0.8, -canD / 2.0 + 4.0, 18.0});
        } else {
            // A constant hanger over the pipe (or a constant support under it): the frame's two side
            // plates, the spring tube along it, the lever's pin where the rod or column takes the load.
            const int n = std::atoi(size.c_str());
            const double travel = std::atof(valueOf(f, "travel").c_str());
            const double length = 320.0 + 0.8 * travel + 22.0 * n, width = 120.0 + 7.0 * n, high = 0.45 * length;
            const bool over = mount == "hanger";
            const double rodLength = over ? std::atof(valueOf(f, "rod").c_str()) : std::atof(valueOf(f, "height").c_str()) - high - 40.0;
            const double near = over ? r + t + rodRadius + 20.0 : -r - 20.0;
            const double frame = over ? near + std::max(100.0, rodLength) : near - std::max(60.0, rodLength) - high;
            if (over) cylinder({near, 0, 0}, {1, 0, 0}, rodRadius, frame - near + 30.0);
            else {
                cylinder({frame + high - 30.0, 0, 0}, {1, 0, 0}, std::max(rodRadius * 2.0, 25.0), near - frame - high + 30.0);
                block({-r - 20.0, -std::max(bw, 1.2 * r), -std::max(0.7 * r, 60.0)}, {-r, std::max(bw, 1.2 * r), std::max(0.7 * r, 60.0)});
            }
            for (const double side : {-1.0, 1.0}) {
                block({frame, -length * 0.3, side > 0 ? width / 2.0 - 12.0 : -width / 2.0}, {frame + high, length * 0.7, side > 0 ? width / 2.0 : -width / 2.0 + 12.0});
            }
            cylinder({frame + high * 0.55, -length * 0.25, 0}, {0, 1, 0}, std::min(width / 2.0 - 16.0, high * 0.3), length * 0.9);
            cylinder({frame + high * 0.2, 0, -width / 2.0 - 10.0}, {0, 0, 1}, rodRadius + 6.0, width + 20.0);
            if (over) block({frame + high, -40.0, -width / 2.0}, {frame + high + 20.0, 40.0, width / 2.0});
            else block({frame - 20.0, -length * 0.3, -width / 2.0 - 40.0}, {frame, length * 0.7, width / 2.0 + 40.0});
        }
    } else {
        // A riser: its clamp about the vertical pipe (the part's Y up), two lugs across (X), a spring
        // under each standing on the steel.
        ring({0, -bw / 2.0, 0}, {0, 1, 0}, {1, 0, 0}, r, r + t, bw);
        const double arm = r + t + canD / 2.0 + 30.0;
        for (const double side : {-1.0, 1.0}) {
            block({side > 0 ? r : -arm - canD / 2.0 - 10.0, -bw / 2.0, -40.0}, {side > 0 ? arm + canD / 2.0 + 10.0 : -r, -bw / 2.0 + 20.0, 40.0});
            const double columnTop = -bw / 2.0;
            const double column = 40.0;
            const Vec3 under = {side * arm, columnTop - column - canH, 0};
            cylinder(add(under, {0, 1, 0}, canH), {0, 1, 0}, std::max(15.0, canD * 0.2), column);
            can(under, {0, 1, 0}, canD, canH);
            block({side * arm - canD / 2.0 - 30.0, under[1] - 15.0, -canD / 2.0 - 30.0}, {side * arm + canD / 2.0 + 30.0, under[1], canD / 2.0 + 30.0});
        }
    }
    std::map<std::string, std::string> properties;
    properties["Description"] = springName(chosen);
    properties["Hot load"] = valueOf(f, "load") + " N";
    if (type == "variable") {
        properties["Cold load"] = valueOf(f, "cold") + " N";
        properties["Travel series"] = valueOf(f, "series");
    } else {
        properties["Total travel"] = valueOf(f, "travel") + " mm";
    }
    properties["Movement"] = valueOf(f, "movement") + " mm";
    properties["Rod"] = rodName;
    finish(part, "steel", properties);
    Appearance look = part.appearance();
    look.color = type == "variable" ? 0xFF3C6EB4 : 0xFFD9822B;
    part.setAppearance(look);
    return part;
}


// --- Cable trays (EN 61537): a straight, its fittings (flat and vertical bends, tees, the
// connector at a joint) and its supports (a ceiling trapeze, a wall bracket, a floor stand, a
// riser's wall fixing). In a tray's own coordinates X runs along it, Y up out of its open side, Z
// across; the origin is on its bottom's centre line, where the cables lie. -------------------

const std::vector<std::string>& trayWidths() {
    static const std::vector<std::string> widths = {"50", "75", "100", "150", "200", "300", "400", "500", "600"};
    return widths;
}

// The fields every tray piece has: its type, width, side height, finish and cover.
void trayProfileFields(std::vector<PipingField>& fields, const PipingChoice& chosen) {
    PipingField type = choiceField("type", "Tray", {"perforated", "solid", "ladder", "mesh"});
    pick(type, chosen, "perforated");
    fields.push_back(type);
    PipingField width = choiceField("width", "Width", trayWidths());
    pick(width, chosen, "200");
    fields.push_back(width);
    PipingField height = choiceField("height", "Side height", type.value == "ladder" ? std::vector<std::string>{"60", "85", "110", "160"}
                                                                                      : std::vector<std::string>{"35", "60", "85", "110"});
    pick(height, chosen, "60");
    fields.push_back(height);
    PipingField finish = choiceField("finish", "Finish", {"sendzimir", "hdg", "stainless", "powder"});
    pick(finish, chosen, "sendzimir");
    fields.push_back(finish);
    PipingField cover = choiceField("cover", "Cover", {"no", "yes"});
    pick(cover, chosen, "no");
    fields.push_back(cover);
}

struct TrayMade {
    std::string type, finish;
    double w = 200.0, h = 60.0, t = 1.0;
    bool cover = false;
};
TrayMade trayMade(const std::vector<PipingField>& f) {
    TrayMade m;
    m.type = valueOf(f, "type");
    m.finish = valueOf(f, "finish");
    m.w = std::atof(valueOf(f, "width").c_str());
    m.h = std::atof(valueOf(f, "height").c_str());
    m.cover = valueOf(f, "cover") == "yes";
    // The sheet: thicker for the wider trays.
    m.t = m.type == "mesh" ? 4.0 : m.w <= 100.0 ? 0.75 : m.w <= 300.0 ? 1.0 : m.w <= 500.0 ? 1.25 : 1.5;
    if (m.type == "ladder") m.t = 1.5;
    return m;
}

std::string trayTypeName(const std::string& type) {
    return type == "solid" ? "Cable trunking tray" : type == "ladder" ? "Cable ladder" : type == "mesh" ? "Wire mesh tray" : "Perforated cable tray";
}
std::string trayFinishName(const std::string& finish) {
    return finish == "hdg" ? "HDG" : finish == "stainless" ? "1.4301" : finish == "powder" ? "RAL 7035" : "Sendzimir";
}
std::string traySizeName(const TrayMade& m) { return number(m.w) + "x" + number(m.h); }

// The profile across it, (across, up): the bottom and its two sides with lips turned in (a
// ladder's two rails, a mesh's wires come apart).
std::vector<std::vector<Point2>> trayProfile(const TrayMade& m) {
    const double w = m.w / 2.0, h = m.h, t = m.t;
    if (m.type == "ladder") {
        // Two C rails, their flanges turned in at the top and the bottom.
        std::vector<std::vector<Point2>> rails;
        for (const double side : {-1.0, 1.0}) {
            const double in = side * w, out = side * (w + t);
            const double f = side * (w - 15.0);
            rails.push_back({{out, -t}, {f, -t}, {f, 0.0}, {in, 0.0}, {in, h - t}, {f, h - t}, {f, h}, {out, h}});
        }
        return rails;
    }
    const double lip = 8.0;
    return {{{-w - t, -t}, {w + t, -t}, {w + t, h}, {w - lip, h}, {w - lip, h - t}, {w, h - t}, {w, 0.0}, {-w, 0.0}, {-w, h - t},
             {-w + lip, h - t}, {-w + lip, h}, {-w - t, h}}};
}
// Its cover: a lid over the sides with lips down.
std::vector<Point2> trayCoverProfile(const TrayMade& m) {
    const double w = m.w / 2.0 + m.t + 1.0, h = m.h, t = std::max(0.75, m.t);
    return {{-w - t, h - 12.0}, {-w - t, h + t}, {w + t, h + t}, {w + t, h - 12.0}, {w, h - 12.0}, {w, h}, {-w, h}, {-w, h - 12.0}};
}

std::uint32_t trayColour(const TrayMade& m) {
    return m.finish == "hdg" ? 0xFF9FA6ACu : m.finish == "stainless" ? 0xFFD7DBDFu : m.finish == "powder" ? 0xFFC5C7C4u : 0xFFC8CDD2u;
}

// Swept along a straight from x = 0 to 'length': the profile (and the cover); a ladder's rungs and a
// mesh's wires one by one.
void trayStraightOn(Document& part, const TrayMade& m, double x0, double length) {
    // Drawn on the plane x = x0 (sketch x across reversed, y up), out along +X.
    const SketchFrame frame = frameAlong({x0, 0, 0}, {0, 1, 0}, {0, 0, -1});
    const auto mirrored = [](std::vector<Point2> p) {
        for (auto& q : p) q.x = -q.x;
        std::reverse(p.begin(), p.end());
        return p;
    };
    const double w = m.w / 2.0;
    if (m.type == "mesh") {
        // Longitudinal wires along the bottom and up the sides, U's of wire across every 100 mm.
        const double r = 2.0;
        std::vector<std::pair<Point2, double>> wires;
        for (double s = -w; s <= w + 0.1; s += 50.0) wires.push_back({{-s, r}, r});
        for (double y = 50.0; y <= m.h + 0.1; y += 50.0) {
            wires.push_back({{-w, y}, r});
            wires.push_back({{w, y}, r});
        }
        wires.push_back({{-w, m.h}, r});
        wires.push_back({{w, m.h}, r});
        extrudeOn(part, frame, discs(wires), length);
        for (double x = x0 + 50.0; x < x0 + length; x += 100.0) {
            extrudeOn(part, frameAt({x, r, -w}, {0, 0, 1}), discs({{{0.0, 0.0}, r}}), 2.0 * w);
            for (const double side : {-1.0, 1.0}) extrudeOn(part, frameAt({x, 0, side * w}, {0, 1, 0}), discs({{{0.0, 0.0}, r}}), m.h);
        }
        return;
    }
    for (const auto& p : trayProfile(m)) extrudeOn(part, frame, outline(mirrored(p)), length);
    if (m.type == "ladder") {
        for (double x = x0 + 150.0; x < x0 + length - 20.0; x += 300.0) {
            extrudeOn(part, frameAt({x - 12.5, -m.t - 12.0, -w}, {0, 0, 1}),
                      outline({{0.0, 0.0}, {25.0, 0.0}, {25.0, 12.0}, {0.0, 12.0}}), 2.0 * w);
        }
    }
    if (m.cover) extrudeOn(part, frame, outline(mirrored(trayCoverProfile(m))), length);
}

// Turned about an axis: the profile at radius 'radius' (where the line runs), 'toward' the side of
// the profile that faces the axis ("across" or "up"), by 'angle' degrees.
void trayBendOn(Document& part, const TrayMade& m, const Vec3& centre, const Vec3& axis, const Vec3& radial, double radius,
                const std::string& toward, double angle) {
    // A profile point (s across, y up) at its place in the sketch: x the radius, y along the axis.
    const auto place = [&](const Point2& q) {
        if (toward == "across") return Point2{radius - q.x, -q.y};       // turning toward +Z (the axis down): across closer
        if (toward == "up") return Point2{radius - q.y, q.x};            // toward the open side
        return Point2{radius + q.y, q.x};                                // away from it
    };
    const auto profiled = [&](const std::vector<Point2>& p) {
        std::vector<Point2> out;
        for (const auto& q : p) out.push_back(place(q));
        return out;
    };
    const SketchFrame frame = frameAlong(centre, axis, radial);
    if (m.type == "mesh") {
        std::vector<std::pair<Point2, double>> wires;
        const double w = m.w / 2.0, r = 2.0;
        for (double s = -w; s <= w + 0.1; s += 50.0) wires.push_back({place({s, r}), r});
        for (double y = 50.0; y <= m.h + 0.1; y += 50.0) {
            wires.push_back({place({-w, y}), r});
            wires.push_back({place({w, y}), r});
        }
        revolveOn(part, frame, discs(wires), {0.0, 0.0}, {0.0, 1.0}, angle);
        return;
    }
    for (const auto& p : trayProfile(m)) revolveOn(part, frame, outline(profiled(p)), {0.0, 0.0}, {0.0, 1.0}, angle);
    if (m.cover) revolveOn(part, frame, outline(profiled(trayCoverProfile(m))), {0.0, 0.0}, {0.0, 1.0}, angle);
}

std::vector<PipingField> trayFields(const PipingChoice& chosen) {
    std::vector<PipingField> fields;
    trayProfileFields(fields, chosen);
    PipingField length = numberField("length", "Length", 50.0, 6000.0, "mm");
    pick(length, chosen, "3000");
    fields.push_back(length);
    return fields;
}

std::string trayName(const PipingChoice& chosen) {
    const auto f = trayFields(chosen);
    const TrayMade m = trayMade(f);
    return trayTypeName(m.type) + " " + traySizeName(m) + " - " + trayFinishName(m.finish) + (m.cover ? " - covered" : "") + " - " +
           valueOf(f, "length") + " mm";
}

std::optional<Document> makeTray(const PipingChoice& chosen) {
    const auto f = trayFields(chosen);
    const TrayMade m = trayMade(f);
    Document part(DocumentType::Part, trayName(chosen));
    trayStraightOn(part, m, 0.0, std::atof(valueOf(f, "length").c_str()));
    finish(part, m.finish == "stainless" ? "stainless" : "steel", {{"Description", trayName(chosen)}, {"Standard", "EN 61537"}});
    Appearance look = part.appearance();
    look.color = trayColour(m);
    part.setAppearance(look);
    return part;
}

std::vector<PipingPort> trayPorts(const PipingChoice& chosen) {
    const auto f = trayFields(chosen);
    const TrayMade m = trayMade(f);
    const double l = std::atof(valueOf(f, "length").c_str());
    PipingPort a, b;
    a.point = {0, 0, 0};
    a.direction = {-1, 0, 0};
    b.point = {l, 0, 0};
    b.direction = {1, 0, 0};
    a.outside = b.outside = m.w;
    a.size = b.size = traySizeName(m);
    return {a, b};
}

// The radius a bend's line turns on: a flat bend's inner side 150 mm from its centre (more for the
// wide ones), a vertical bend's 300 mm.
double trayBendRadius(const TrayMade& m, const std::string& type) {
    return type == "flat" ? m.w / 2.0 + std::max(150.0, m.w / 2.0) : 300.0 + (type == "down" ? m.h : 0.0);
}
// A tee's main length and the branch's reach from the main line.
double trayTeeLength(double main, double branch) { return branch + 2.0 * 150.0 + 0.0 * main; }
double trayTeeReach(double main, double branch) { return main / 2.0 + 150.0 + 0.0 * branch; }

std::vector<PipingField> trayFittingFields(const PipingChoice& chosen) {
    std::vector<PipingField> fields;
    PipingField type = choiceField("fitting", "Fitting", {"flat", "up", "down", "tee", "connector"});
    pick(type, chosen, "flat");
    fields.push_back(type);
    trayProfileFields(fields, chosen);
    if (type.value == "flat" || type.value == "up" || type.value == "down") {
        PipingField angle = numberField("angle", "Angle", 1.0, 90.0, "°");
        pick(angle, chosen, "90");
        fields.push_back(angle);
    }
    if (type.value == "tee") {
        PipingField branch = choiceField("branch", "Branch width", trayWidths());
        pick(branch, chosen, valueOf(fields, "width"));
        fields.push_back(branch);
    }
    return fields;
}

std::string trayFittingName(const PipingChoice& chosen) {
    const auto f = trayFittingFields(chosen);
    const TrayMade m = trayMade(f);
    const std::string type = valueOf(f, "fitting");
    const std::string base = " " + traySizeName(m) + " - " + trayFinishName(m.finish) + (m.cover ? " - covered" : "");
    if (type == "tee") return "Tray tee" + base + (valueOf(f, "branch") != valueOf(f, "width") ? " / " + valueOf(f, "branch") : "");
    if (type == "connector") return "Tray connector" + base;
    const std::string what = type == "flat" ? "Tray flat bend " : type == "up" ? "Tray riser bend, inside " : "Tray riser bend, outside ";
    return what + valueOf(f, "angle") + "°" + base;
}

std::optional<Document> makeTrayFitting(const PipingChoice& chosen) {
    const auto f = trayFittingFields(chosen);
    const TrayMade m = trayMade(f);
    const std::string type = valueOf(f, "fitting");
    Document part(DocumentType::Part, trayFittingName(chosen));
    if (type == "connector") {
        // Splice plates over the two sides' joint, bolted (a ladder's rails: the same).
        for (const double side : {-1.0, 1.0}) {
            const double z = side * (m.w / 2.0 + m.t);
            extrudeOn(part, frameAt({-50.0, -m.t, z + (side > 0 ? 0.0 : -1.5)}, {0, 0, 1}),
                      outline({{0.0, 0.0}, {100.0, 0.0}, {100.0, std::min(m.h, 50.0)}, {0.0, std::min(m.h, 50.0)}}), 1.5);
            for (const double x : {-25.0, 25.0}) {
                extrudeOn(part, frameAt({x, std::min(m.h, 50.0) / 2.0, z - side * 4.0}, {0, 0, side}), discs({{{0.0, 0.0}, 5.0}}), 14.0);
            }
        }
    } else if (type == "tee") {
        const double wb = std::atof(valueOf(f, "branch").c_str());
        const double length = trayTeeLength(m.w, wb), reach = trayTeeReach(m.w, wb);
        // The main through it, the branch's arm off its +Z side.
        trayStraightOn(part, m, 0.0, length);
        TrayMade arm = m;
        arm.w = wb;
        arm.cover = false;
        // The main's side opened where the branch comes in, the branch's arm out along +Z.
        // (A cut goes against its plane's normal: this one's is -Z, so it cuts out through the wall.)
        extrudeOn(part, frameAlong({length / 2.0, 0, m.w / 2.0 - 2.0}, {0, 1, 0}, {-1, 0, 0}),
                  outline({{-wb / 2.0, -0.5}, {wb / 2.0, -0.5}, {wb / 2.0, m.h + 5.0}, {-wb / 2.0, m.h + 5.0}}), m.t + 4.0, true);
        const SketchFrame side = frameAlong({length / 2.0, 0, m.w / 2.0 - 1.0}, {0, 1, 0}, {1, 0, 0});  // out along +Z
        for (const auto& p : trayProfile(arm)) extrudeOn(part, side, outline(p), reach - m.w / 2.0 + 1.0);
    } else {
        const double angle = std::atof(valueOf(f, "angle").c_str());
        const double r = trayBendRadius(m, type);
        if (type == "flat") trayBendOn(part, m, {0, 0, r}, {0, -1, 0}, {0, 0, -1}, r, "across", angle);
        else if (type == "up") trayBendOn(part, m, {0, r, 0}, {0, 0, 1}, {0, -1, 0}, r, "up", angle);
        else trayBendOn(part, m, {0, -r, 0}, {0, 0, -1}, {0, 1, 0}, r, "down", angle);
    }
    finish(part, m.finish == "stainless" ? "stainless" : "steel", {{"Description", trayFittingName(chosen)}, {"Standard", "EN 61537"}});
    Appearance look = part.appearance();
    look.color = trayColour(m);
    part.setAppearance(look);
    return part;
}

std::vector<PipingPort> trayFittingPorts(const PipingChoice& chosen) {
    const auto f = trayFittingFields(chosen);
    const TrayMade m = trayMade(f);
    const std::string type = valueOf(f, "fitting");
    PipingPort a;
    a.point = {0, 0, 0};
    a.direction = {-1, 0, 0};
    a.outside = m.w;
    a.size = traySizeName(m);
    if (type == "connector") return {};
    if (type == "tee") {
        const double wb = std::atof(valueOf(f, "branch").c_str());
        const double length = trayTeeLength(m.w, wb), reach = trayTeeReach(m.w, wb);
        PipingPort b = a, c = a;
        b.point = {length, 0, 0};
        b.direction = {1, 0, 0};
        c.point = {length / 2.0, 0, reach};
        c.direction = {0, 0, 1};
        c.outside = wb;
        TrayMade arm = m;
        arm.w = wb;
        c.size = traySizeName(arm);
        return {a, b, c};
    }
    const double angle = std::atof(valueOf(f, "angle").c_str()) * kPi / 180.0;
    const double r = trayBendRadius(m, type);
    PipingPort b = a;
    const double s = std::sin(angle), c = std::cos(angle);
    if (type == "flat") {
        b.point = {r * s, 0, r - r * c};
        b.direction = {c, 0, s};
    } else if (type == "up") {
        b.point = {r * s, r - r * c, 0};
        b.direction = {c, s, 0};
    } else {
        b.point = {r * s, -(r - r * c), 0};
        b.direction = {c, -s, 0};
    }
    return {a, b};
}

std::vector<PipingField> traySupportFields(const PipingChoice& chosen) {
    std::vector<PipingField> fields;
    PipingField type = choiceField("support", "Support", {"ceiling", "wall", "floor", "riser"});
    pick(type, chosen, "ceiling");
    fields.push_back(type);
    PipingField width = choiceField("width", "Tray width", trayWidths());
    pick(width, chosen, "200");
    fields.push_back(width);
    PipingField height = choiceField("height", "Side height", {"35", "60", "85", "110", "160"});
    pick(height, chosen, "60");
    fields.push_back(height);
    PipingField finish = choiceField("finish", "Finish", {"sendzimir", "hdg", "stainless", "powder"});
    pick(finish, chosen, "hdg");
    fields.push_back(finish);
    if (type.value == "ceiling") {
        PipingField rod = numberField("rod", "Rods to the ceiling", 50.0, 6000.0, "mm");
        pick(rod, chosen, "800");
        fields.push_back(rod);
    } else if (type.value == "floor") {
        PipingField post = numberField("post", "Post to the floor", 50.0, 3000.0, "mm");
        pick(post, chosen, "300");
        fields.push_back(post);
    }
    return fields;
}

std::string traySupportName(const PipingChoice& chosen) {
    const auto f = traySupportFields(chosen);
    const std::string type = valueOf(f, "support"), w = valueOf(f, "width");
    const std::string fin = trayFinishName(valueOf(f, "finish"));
    if (type == "ceiling") return "Tray ceiling trapeze " + w + " - 2 x M10 x " + valueOf(f, "rod") + " - " + fin;
    if (type == "wall") return "Tray wall bracket " + w + " - " + fin;
    if (type == "floor") return "Tray floor stand " + w + " - " + valueOf(f, "post") + " mm - " + fin;
    return "Tray riser wall fixing " + w + " - " + fin;
}

std::optional<Document> makeTraySupport(const PipingChoice& chosen) {
    const auto f = traySupportFields(chosen);
    const std::string type = valueOf(f, "support");
    const double w = std::atof(valueOf(f, "width").c_str()) / 2.0, h = std::atof(valueOf(f, "height").c_str());
    Document part(DocumentType::Part, traySupportName(chosen));
    const double t = 2.0;  // under the tray's bottom sheet
    // A strut channel (41 x 41) between two points along an axis.
    const auto strut = [&](const Vec3& from, const Vec3& axis, const Vec3& side, double length) {
        extrudeOn(part, frameAlong(from, cross(axis, side), side),
                  outline({{-20.5, -20.5}, {20.5, -20.5}, {20.5, 20.5}, {9.0, 20.5}, {9.0, 18.0}, {18.0, 18.0}, {18.0, -18.0},
                           {-18.0, -18.0}, {-18.0, 18.0}, {-9.0, 18.0}, {-9.0, 20.5}, {-20.5, 20.5}}),
                  length);
    };
    const auto plate = [&](const Vec3& low, const Vec3& size) {
        extrudeOn(part, frameAlong({low[0], low[1], low[2]}, {0, 1, 0}, {1, 0, 0}),
                  outline({{0.0, 0.0}, {size[0], 0.0}, {size[0], size[1]}, {0.0, size[1]}}), size[2]);
    };
    if (type == "ceiling") {
        const double rod = std::atof(valueOf(f, "rod").c_str());
        // The strut across under the tray, two M10 rods up from its ends to the ceiling's anchors.
        strut({0, -t - 20.5, -(w + 70.0)}, {0, 0, 1}, {1, 0, 0}, 2.0 * (w + 70.0));
        for (const double side : {-1.0, 1.0}) {
            extrudeOn(part, frameAt({0, -t - 45.0, side * (w + 40.0)}, {0, 1, 0}), discs({{{0.0, 0.0}, 5.0}}), rod + 45.0);
            plate({-25.0, rod, side * (w + 40.0) - 25.0}, {50.0, 6.0, 50.0});
        }
    } else if (type == "wall") {
        // An arm out from the wall on the +Z side under the tray, its wall plate.
        strut({0, -t - 20.5, w + 60.0}, {0, 0, -1}, {1, 0, 0}, 2.0 * w + 70.0);
        plate({-30.0, -t - 130.0, w + 60.0}, {60.0, 180.0, 8.0});
    } else if (type == "floor") {
        const double post = std::atof(valueOf(f, "post").c_str());
        strut({0, -t - 20.5, -(w + 30.0)}, {0, 0, 1}, {1, 0, 0}, 2.0 * (w + 30.0));
        strut({0, -t - 41.0, 0}, {0, -1, 0}, {1, 0, 0}, post - 41.0);
        plate({-75.0, -t - post - 10.0, -75.0}, {150.0, 10.0, 150.0});
    } else {
        // A riser's: a strut across behind its bottom (its -Y side), fixed to the wall there.
        strut({0, -t - 20.5, -(w + 50.0)}, {0, 0, 1}, {1, 0, 0}, 2.0 * (w + 50.0));
        for (const double side : {-1.0, 1.0}) plate({-30.0, -t - 49.0, side * (w + 35.0) - 30.0}, {60.0, 8.0, 60.0});
    }
    (void)h;
    finish(part, valueOf(f, "finish") == "stainless" ? "stainless" : "steel", {{"Description", traySupportName(chosen)}});
    return part;
}

// --- HVAC ducts: circular (EN 1506) and rectangular (EN 1505) ---------------------------------

std::vector<std::string> ductDiameters() {
    return {"63", "80", "100", "125", "160", "200", "250", "315", "355", "400", "450", "500", "560", "630", "710", "800", "900", "1000", "1120", "1250"};
}
std::vector<std::string> ductSides() {
    return {"100", "150", "200", "250", "300", "400", "500", "600", "700", "800", "1000", "1200", "1400", "1600", "1800", "2000"};
}
// The sheet's thickness (galvanized steel) by size, as makers build them to EN 1505 / EN 1506.
double ductSheet(bool round, double a, double b) {
    if (round) return a <= 200.0 ? 0.5 : a <= 400.0 ? 0.6 : a <= 800.0 ? 0.8 : 1.0;
    const double side = std::max(a, b);
    return side <= 500.0 ? 0.6 : side <= 1000.0 ? 0.8 : 1.0;
}
struct DuctSize {
    bool round = true;
    double d = 250.0, w = 0.0, h = 0.0, t = 0.6;
    std::string name() const {
        return round ? "Ø" + number(d) : number(w) + "x" + number(h);
    }
    double across() const { return round ? d : w; }   // in the part's Z
    double tall() const { return round ? d : h; }     // in its Y
};
void ductSizeFields(std::vector<PipingField>& fields, const PipingChoice& chosen) {
    PipingField shape = choiceField("shape", "Shape", {"round", "rect"});
    pick(shape, chosen, "round");
    fields.push_back(shape);
    if (shape.value == "round") {
        PipingField d = choiceField("diameter", "Diameter", ductDiameters());
        pick(d, chosen, "250");
        fields.push_back(d);
    } else {
        PipingField w = choiceField("width", "Width", ductSides());
        pick(w, chosen, "400");
        fields.push_back(w);
        PipingField h = choiceField("height", "Height", ductSides());
        pick(h, chosen, "200");
        fields.push_back(h);
    }
    PipingField material = choiceField("material", "Material", {"galvanized", "stainless"});
    pick(material, chosen, "galvanized");
    fields.push_back(material);
}
DuctSize ductSizeOf(const std::vector<PipingField>& f) {
    DuctSize s;
    s.round = valueOf(f, "shape") != "rect";
    if (s.round) s.d = std::atof(valueOf(f, "diameter").c_str());
    else {
        s.w = std::atof(valueOf(f, "width").c_str());
        s.h = std::atof(valueOf(f, "height").c_str());
    }
    s.t = ductSheet(s.round, s.round ? s.d : s.w, s.h);
    return s;
}
std::string ductMaterialName(const std::string& v) { return v == "stainless" ? "stainless steel" : "galvanized"; }

// The duct's wall (a ring or a rectangular frame) as a sketch, a 'grow' larger all round.
Sketch ductRing(const DuctSize& s, double grow = 0.0) {
    if (s.round) return discs({{{0.0, 0.0}, s.d / 2.0 + s.t + grow}, {{0.0, 0.0}, s.d / 2.0}});
    const double a = s.w / 2.0, b = s.h / 2.0, o = s.t + grow;
    Sketch sketch = outline({{-a - o, -b - o}, {a + o, -b - o}, {a + o, b + o}, {-a - o, b + o}});
    const Sketch inner = outline({{-a, -b}, {a, -b}, {a, b}, {-a, b}});
    sketch.lines.insert(sketch.lines.end(), inner.lines.begin(), inner.lines.end());
    return sketch;
}
// A plane square to the duct's axis (X) at x: sketch x along the part's Z, y along its Y.
SketchFrame ductSection(double x) {
    SketchFrame frame = frameAt({x, 0, 0}, {1, 0, 0});
    frame.x = {0, 0, -1};
    frame.y = {0, 1, 0};
    return frame;
}
// A straight length of it from x0 along X; a rectangular one with its 20 mm flange frames.
void ductStraight(Document& part, const DuctSize& s, double x0, double length, bool frames) {
    extrudeOn(part, ductSection(x0), ductRing(s), length);
    if (!s.round && frames && length > 80.0) {
        for (const double x : {x0, x0 + length - 30.0}) extrudeOn(part, ductSection(x), ductRing(s, 20.0), 30.0);
    }
}
PipingPort ductPort(const Vec3& at, const Vec3& dir, const DuctSize& s) {
    PipingPort p;
    p.point = at;
    p.direction = dir;
    p.outside = s.round ? s.d : s.w;
    p.wall = s.t;
    p.size = s.name();
    return p;
}

std::vector<PipingField> ductFields(const PipingChoice& chosen) {
    std::vector<PipingField> fields;
    ductSizeFields(fields, chosen);
    PipingField length = numberField("length", "Length", 50.0, 6000.0, "mm");
    pick(length, chosen, valueOf(fields, "shape") == "round" ? "3000" : "1500");
    fields.push_back(length);
    return fields;
}
std::string ductName(const PipingChoice& chosen) {
    const auto f = ductFields(chosen);
    const DuctSize s = ductSizeOf(f);
    return std::string(s.round ? "Spiral duct EN 1506 " : "Rectangular duct EN 1505 ") + s.name() + " - " + valueOf(f, "length") + " mm - " +
           ductMaterialName(valueOf(f, "material"));
}
std::optional<Document> makeDuct(const PipingChoice& chosen) {
    const auto f = ductFields(chosen);
    const DuctSize s = ductSizeOf(f);
    Document part(DocumentType::Part, ductName(chosen));
    ductStraight(part, s, 0.0, std::atof(valueOf(f, "length").c_str()), true);
    finish(part, valueOf(f, "material") == "stainless" ? "stainless" : "steel", {{"Description", ductName(chosen)}});
    return part;
}
std::vector<PipingPort> ductPorts(const PipingChoice& chosen) {
    const auto f = ductFields(chosen);
    const DuctSize s = ductSizeOf(f);
    const double l = std::atof(valueOf(f, "length").c_str());
    return {ductPort({0, 0, 0}, {-1, 0, 0}, s), ductPort({l, 0, 0}, {1, 0, 0}, s)};
}

// Fittings: a bend turning toward +Z, a tee with a round branch along +Z, a reducer, an end cap.
double ductBendRadius(const DuctSize& s) { return s.round ? std::max(s.d, 100.0) : s.w / 2.0 + 100.0; }
double ductTeeLength(double branch) { return branch + 200.0; }
double ductTeeReach(const DuctSize& s) { return s.across() / 2.0 + 100.0; }
std::vector<PipingField> ductFittingFields(const PipingChoice& chosen) {
    std::vector<PipingField> fields;
    ductSizeFields(fields, chosen);
    const bool round = valueOf(fields, "shape") == "round";
    PipingField fitting = choiceField("fitting", "Fitting", {"bend", "tee", "reducer", "cap", "silencer"});
    pick(fitting, chosen, "bend");
    fields.push_back(fitting);
    if (fitting.value == "bend") {
        PipingField angle = numberField("angle", "Angle", 1.0, 90.0, "°");
        pick(angle, chosen, "90");
        fields.push_back(angle);
    } else if (fitting.value == "tee" && !round && chosen.count("branchShape") != 0 && chosen.at("branchShape") == "rect") {
        // A rectangular branch: its width along the main, its height across it (at most the main's).
        PipingField shape = choiceField("branchShape", "Branch", {"round", "rect"});
        shape.value = "rect";
        fields.push_back(shape);
        PipingField bw = choiceField("branchWidth", "Branch width", ductSides());
        pick(bw, chosen, "200");
        fields.push_back(bw);
        PipingField bh = choiceField("branchHeight", "Branch height");
        for (const std::string& v : ductSides()) {
            if (std::atof(v.c_str()) <= std::atof(valueOf(fields, "height").c_str()) + 1e-6) bh.options.push_back(v);
        }
        pick(bh, chosen, bh.options.empty() ? "" : bh.options.back());
        fields.push_back(bh);
    } else if (fitting.value == "silencer") {
        PipingField length = choiceField("length", "Length", {"600", "900", "1200", "1500"});
        pick(length, chosen, "900");
        fields.push_back(length);
    } else if (fitting.value == "tee") {
        if (!round) {
            PipingField shape = choiceField("branchShape", "Branch", {"round", "rect"});
            shape.value = "round";
            fields.push_back(shape);
        }
        PipingField branch = choiceField("branch", "Branch diameter");
        const double limit = round ? std::atof(valueOf(fields, "diameter").c_str()) : std::min(std::atof(valueOf(fields, "width").c_str()),
                                                                                              std::atof(valueOf(fields, "height").c_str()));
        for (const std::string& d : ductDiameters()) {
            if (std::atof(d.c_str()) <= limit + 1e-6) branch.options.push_back(d);
        }
        pick(branch, chosen, branch.options.empty() ? "" : branch.options.back());
        fields.push_back(branch);
    } else if (fitting.value == "reducer") {
        if (round) {
            PipingField small = choiceField("small", "Small end");
            for (const std::string& d : ductDiameters()) {
                if (std::atof(d.c_str()) < std::atof(valueOf(fields, "diameter").c_str())) small.options.push_back(d);
            }
            if (small.options.empty()) small.options.push_back(valueOf(fields, "diameter"));
            pick(small, chosen, small.options.back());
            fields.push_back(small);
        } else {
            PipingField sw = choiceField("smallWidth", "Small end width", ductSides());
            pick(sw, chosen, valueOf(fields, "width"));
            fields.push_back(sw);
            PipingField sh = choiceField("smallHeight", "Small end height", ductSides());
            pick(sh, chosen, valueOf(fields, "height"));
            fields.push_back(sh);
        }
    }
    return fields;
}
DuctSize ductSmallEnd(const std::vector<PipingField>& f) {
    DuctSize s = ductSizeOf(f);
    if (s.round) s.d = std::atof(valueOf(f, "small").c_str());
    else {
        s.w = std::atof(valueOf(f, "smallWidth").c_str());
        s.h = std::atof(valueOf(f, "smallHeight").c_str());
    }
    s.t = ductSheet(s.round, s.round ? s.d : s.w, s.h);
    return s;
}
std::string ductFittingName(const PipingChoice& chosen) {
    const auto f = ductFittingFields(chosen);
    const DuctSize s = ductSizeOf(f);
    const std::string type = valueOf(f, "fitting"), mat = ductMaterialName(valueOf(f, "material"));
    if (type == "bend") return "Duct bend " + valueOf(f, "angle") + "° " + s.name() + " - " + mat;
    if (type == "tee" && valueOf(f, "branchShape") == "rect")
        return "Duct tee " + s.name() + " / " + valueOf(f, "branchWidth") + "x" + valueOf(f, "branchHeight") + " - " + mat;
    if (type == "tee") return "Duct tee " + s.name() + " / Ø" + valueOf(f, "branch") + " - " + mat;
    if (type == "silencer") return std::string(s.round ? "Circular duct silencer " : "Splitter silencer ") + s.name() + " - " + valueOf(f, "length") + " mm";
    if (type == "reducer") return "Duct reducer " + s.name() + " / " + ductSmallEnd(f).name() + " - " + mat;
    return "Duct end cap " + s.name() + " - " + mat;
}
std::optional<Document> makeDuctFitting(const PipingChoice& chosen) {
    const auto f = ductFittingFields(chosen);
    const DuctSize s = ductSizeOf(f);
    const std::string type = valueOf(f, "fitting");
    Document part(DocumentType::Part, ductFittingName(chosen));
    if (type == "bend") {
        const double r = ductBendRadius(s), angle = std::atof(valueOf(f, "angle").c_str());
        // About the line through (0, 0, r) along -Y: starting square to X at the origin.
        const SketchFrame frame = frameAlong({0, 0, r}, {0, -1, 0}, {0, 0, -1});
        Sketch ring;
        if (s.round) ring = discs({{{r, 0.0}, s.d / 2.0 + s.t}, {{r, 0.0}, s.d / 2.0}});
        else {
            const double a = s.w / 2.0, b = s.h / 2.0, t = s.t;
            ring = outline({{r - a - t, -b - t}, {r + a + t, -b - t}, {r + a + t, b + t}, {r - a - t, b + t}});
            const Sketch inner = outline({{r - a, -b}, {r + a, -b}, {r + a, b}, {r - a, b}});
            ring.lines.insert(ring.lines.end(), inner.lines.begin(), inner.lines.end());
        }
        revolveOn(part, frame, ring, {0.0, 0.0}, {0.0, 1.0}, angle);
    } else if (type == "tee" && valueOf(f, "branchShape") == "rect") {
        const double bw = std::atof(valueOf(f, "branchWidth").c_str()), bh = std::atof(valueOf(f, "branchHeight").c_str());
        const double length = ductTeeLength(bw), reach = ductTeeReach(s);
        ductStraight(part, s, 0.0, length, false);
        // The opening in its +Z side (a cut goes against its plane's normal), the branch's collar out of it.
        extrudeOn(part, frameAlong({length / 2.0, 0, 0}, {0, 1, 0}, {-1, 0, 0}),
                  outline({{-bw / 2.0, -bh / 2.0}, {bw / 2.0, -bh / 2.0}, {bw / 2.0, bh / 2.0}, {-bw / 2.0, bh / 2.0}}), s.w / 2.0 + s.t + 1.0, true);
        const double t = ductSheet(false, bw, bh);
        Sketch collar = outline({{-bw / 2.0 - t, -bh / 2.0 - t}, {bw / 2.0 + t, -bh / 2.0 - t}, {bw / 2.0 + t, bh / 2.0 + t}, {-bw / 2.0 - t, bh / 2.0 + t}});
        const Sketch inner = outline({{-bw / 2.0, -bh / 2.0}, {bw / 2.0, -bh / 2.0}, {bw / 2.0, bh / 2.0}, {-bw / 2.0, bh / 2.0}});
        collar.lines.insert(collar.lines.end(), inner.lines.begin(), inner.lines.end());
        extrudeOn(part, frameAlong({length / 2.0, 0, s.w / 2.0}, {0, 1, 0}, {1, 0, 0}), collar, reach - s.w / 2.0);
    } else if (type == "silencer") {
        const double length = std::atof(valueOf(f, "length").c_str());
        if (s.round) {
            // A casing 100 bigger (its absorber between), end plates, the spigots and the perforated
            // inner tube through.
            DuctSize casing = s;
            casing.d = s.d + 100.0;
            casing.t = 0.8;
            ductStraight(part, casing, 60.0, length - 120.0, false);
            ductStraight(part, s, 0.0, length, false);
            for (const double x : {60.0, length - 61.0}) {
                extrudeOn(part, ductSection(x), discs({{{0.0, 0.0}, casing.d / 2.0 + casing.t}, {{0.0, 0.0}, s.d / 2.0 + s.t / 2.0}}), 1.0);
            }
        } else {
            ductStraight(part, s, 0.0, length, true);
            // Splitters of mineral wool in perforated sheet, 100 thick, as many as the width takes.
            const int splitters = std::max(1, static_cast<int>(std::lround(s.w / 300.0)));
            const double pitch = s.w / splitters;
            Sketch blades;
            for (int i = 0; i < splitters; ++i) {
                const double z = -s.w / 2.0 + pitch * (i + 0.5);
                // Its perforated sheet (0.8) round the wool, shown hollow.
                const Sketch one = outline({{z - 50.0, -s.h / 2.0 - 0.5}, {z + 50.0, -s.h / 2.0 - 0.5}, {z + 50.0, s.h / 2.0 + 0.5}, {z - 50.0, s.h / 2.0 + 0.5}});
                const Sketch in = outline({{z - 49.2, -s.h / 2.0 + 0.8}, {z + 49.2, -s.h / 2.0 + 0.8}, {z + 49.2, s.h / 2.0 - 0.8}, {z - 49.2, s.h / 2.0 - 0.8}});
                blades.lines.insert(blades.lines.end(), one.lines.begin(), one.lines.end());
                blades.lines.insert(blades.lines.end(), in.lines.begin(), in.lines.end());
            }
            extrudeOn(part, ductSection(60.0), blades, length - 120.0);
        }
    } else if (type == "tee") {
        const double branch = std::atof(valueOf(f, "branch").c_str()), length = ductTeeLength(branch), reach = ductTeeReach(s);
        ductStraight(part, s, 0.0, length, false);
        // The opening in its +Z side, the branch's spigot out of it.
        // (A cut goes against its sketch plane's normal.)
        extrudeOn(part, frameAt({length / 2.0, 0, 0}, {0, 0, -1}), discs({{{0.0, 0.0}, branch / 2.0}}), s.across() / 2.0 + s.t + 1.0, true);
        const DuctSize b{true, branch, 0.0, 0.0, ductSheet(true, branch, 0.0)};
        const double from = s.round ? std::sqrt(std::max(0.0, s.d * s.d / 4.0 - branch * branch / 4.0)) : s.w / 2.0;
        extrudeOn(part, frameAt({length / 2.0, 0, from}, {0, 0, 1}), discs({{{0.0, 0.0}, b.d / 2.0 + b.t}, {{0.0, 0.0}, b.d / 2.0}}), reach - from);
    } else if (type == "reducer") {
        const DuctSize small = ductSmallEnd(f);
        const double length = 300.0;
        if (s.round) {
            revolveOn(part, frameAlong({0, 0, 0}, {1, 0, 0}, {0, 1, 0}),
                      outline({{s.d / 2.0, 0.0}, {s.d / 2.0 + s.t, 0.0}, {small.d / 2.0 + small.t, length}, {small.d / 2.0, length}}), {0.0, 0.0},
                      {0.0, 1.0}, 360.0);
        } else {
            // Two ruled lofts: the outside, then the inside taken out.
            const auto loft = [&](double grow, double x0, double x1, bool cut) {
                const auto section = [&](double x, double w, double h) {
                    return sketchOn(part, ductSection(x), outline({{-w / 2.0 - grow, -h / 2.0 - grow}, {w / 2.0 + grow, -h / 2.0 - grow},
                                                                    {w / 2.0 + grow, h / 2.0 + grow}, {-w / 2.0 - grow, h / 2.0 + grow}}));
                };
                const auto lerp = [&](double a, double b, double x) { return a + (b - a) * x / length; };
                const FeatureId a = section(x0, lerp(s.w, small.w, x0), lerp(s.h, small.h, x0));
                const FeatureId b = section(x1, lerp(s.w, small.w, x1), lerp(s.h, small.h, x1));
                Feature feature;
                feature.type = FeatureType::Loft;
                feature.sketches = {a, b};
                feature.params = {{"ruled", 1.0}};
                if (cut) feature.params["cut"] = 1.0;
                part.addFeature(std::move(feature));
            };
            loft(s.t, 0.0, length, false);
            loft(0.0, -1.0, length + 1.0, true);
        }
    } else {
        ductStraight(part, s, 0.0, 60.0, false);
        extrudeOn(part, ductSection(60.0), s.round ? discs({{{0.0, 0.0}, s.d / 2.0 + s.t}}) : outline({{-s.w / 2.0 - s.t, -s.h / 2.0 - s.t},
                                                                                                    {s.w / 2.0 + s.t, -s.h / 2.0 - s.t},
                                                                                                    {s.w / 2.0 + s.t, s.h / 2.0 + s.t},
                                                                                                    {-s.w / 2.0 - s.t, s.h / 2.0 + s.t}}),
                  s.t + 0.5);
    }
    finish(part, valueOf(f, "material") == "stainless" ? "stainless" : "steel", {{"Description", ductFittingName(chosen)}});
    return part;
}
std::vector<PipingPort> ductFittingPorts(const PipingChoice& chosen) {
    const auto f = ductFittingFields(chosen);
    const DuctSize s = ductSizeOf(f);
    const std::string type = valueOf(f, "fitting");
    std::vector<PipingPort> ports{ductPort({0, 0, 0}, {-1, 0, 0}, s)};
    if (type == "bend") {
        const double r = ductBendRadius(s), a = std::atof(valueOf(f, "angle").c_str()) * kPi / 180.0;
        ports.push_back(ductPort({r * std::sin(a), 0, r - r * std::cos(a)}, {std::cos(a), 0, std::sin(a)}, s));
    } else if (type == "tee" && valueOf(f, "branchShape") == "rect") {
        const double bw = std::atof(valueOf(f, "branchWidth").c_str()), bh = std::atof(valueOf(f, "branchHeight").c_str());
        const double length = ductTeeLength(bw);
        ports.push_back(ductPort({length, 0, 0}, {1, 0, 0}, s));
        const DuctSize b{false, 0.0, bw, bh, ductSheet(false, bw, bh)};
        ports.push_back(ductPort({length / 2.0, 0, ductTeeReach(s)}, {0, 0, 1}, b));
    } else if (type == "silencer") {
        ports.push_back(ductPort({std::atof(valueOf(f, "length").c_str()), 0, 0}, {1, 0, 0}, s));
    } else if (type == "tee") {
        const double branch = std::atof(valueOf(f, "branch").c_str()), length = ductTeeLength(branch);
        ports.push_back(ductPort({length, 0, 0}, {1, 0, 0}, s));
        const DuctSize b{true, branch, 0.0, 0.0, ductSheet(true, branch, 0.0)};
        ports.push_back(ductPort({length / 2.0, 0, ductTeeReach(s)}, {0, 0, 1}, b));
    } else if (type == "reducer") {
        ports.push_back(ductPort({300.0, 0, 0}, {1, 0, 0}, ductSmallEnd(f)));
    }
    return ports;
}

// A volume damper (hand or motor) or a fire damper (EN 15650, EI 90) in the line.
double ductDamperLength(const std::string& type) { return type == "fire" ? 500.0 : 200.0; }
std::vector<PipingField> ductDamperFields(const PipingChoice& chosen) {
    std::vector<PipingField> fields;
    ductSizeFields(fields, chosen);
    PipingField type = choiceField("damper", "Damper", {"volume", "motor", "fire"});
    pick(type, chosen, "volume");
    fields.push_back(type);
    return fields;
}
std::string ductDamperName(const PipingChoice& chosen) {
    const auto f = ductDamperFields(chosen);
    const std::string type = valueOf(f, "damper");
    return std::string(type == "fire" ? "Fire damper EN 15650 EI 90 " : type == "motor" ? "Volume damper with actuator " : "Volume damper ") +
           ductSizeOf(f).name();
}
std::optional<Document> makeDuctDamper(const PipingChoice& chosen) {
    const auto f = ductDamperFields(chosen);
    const DuctSize s = ductSizeOf(f);
    const std::string type = valueOf(f, "damper");
    const double length = ductDamperLength(type);
    Document part(DocumentType::Part, ductDamperName(chosen));
    DuctSize casing = s;
    casing.t = type == "fire" ? 1.5 : 1.0;
    ductStraight(part, casing, 0.0, length, false);
    for (const double x : {0.0, length - 10.0}) extrudeOn(part, ductSection(x), ductRing(casing, 25.0), 10.0);
    // The blade, a little open, on its shaft across (Z).
    const double half = s.round ? s.d / 2.0 - 2.0 : s.h / 2.0 - 2.0, across = s.round ? s.d / 2.0 - 2.0 : s.w / 2.0 - 2.0;
    SketchFrame blade = frameAt({length / 2.0, 0, -across}, {0, 0, 1});
    blade.x = unitOf({std::cos(0.3), std::sin(0.3), 0.0});
    blade.y = cross(blade.normal, blade.x);
    extrudeOn(part, blade, outline({{-half, -1.0}, {half, -1.0}, {half, 1.0}, {-half, 1.0}}), 2.0 * across);
    extrudeOn(part, frameAt({length / 2.0, 0, -across - casing.t - 40.0}, {0, 0, 1}), discs({{{0.0, 0.0}, 6.0}}), 2.0 * across + 2.0 * casing.t + 90.0);
    if (type != "volume") {
        // The actuator (or the fire damper's spring-return one) on the shaft outside.
        const double z = (s.round ? s.d / 2.0 : s.w / 2.0) + casing.t + 40.0;
        extrudeOn(part, frameAlong({length / 2.0 - 40.0, -60.0, z}, {0, 1, 0}, {1, 0, 0}), outline({{0.0, 0.0}, {80.0, 0.0}, {80.0, 180.0}, {0.0, 180.0}}), 70.0);
    } else {
        const double z = (s.round ? s.d / 2.0 : s.w / 2.0) + casing.t + 40.0;
        extrudeOn(part, frameAlong({length / 2.0 - 15.0, -10.0, z}, {0, 1, 0}, {1, 0, 0}), outline({{0.0, 0.0}, {30.0, 0.0}, {30.0, 120.0}, {0.0, 120.0}}), 8.0);
    }
    finish(part, "steel", {{"Description", ductDamperName(chosen)}});
    return part;
}
std::vector<PipingPort> ductDamperPorts(const PipingChoice& chosen) {
    const auto f = ductDamperFields(chosen);
    const DuctSize s = ductSizeOf(f);
    return {ductPort({0, 0, 0}, {-1, 0, 0}, s), ductPort({ductDamperLength(valueOf(f, "damper")), 0, 0}, {1, 0, 0}, s)};
}

// Outlets on a duct's end: a grille (on a rectangular one), a square ceiling diffuser or a disc
// valve (on a round one). Its neck at the origin, its face out along +X.
std::vector<PipingField> ductTerminalFields(const PipingChoice& chosen) {
    std::vector<PipingField> fields;
    ductSizeFields(fields, chosen);
    PipingField type = choiceField("terminal", "Outlet", valueOf(fields, "shape") == "round" ? std::vector<std::string>{"diffuser", "valve"}
                                                                                              : std::vector<std::string>{"grille"});
    pick(type, chosen, type.options.front());
    fields.push_back(type);
    return fields;
}
std::string ductTerminalName(const PipingChoice& chosen) {
    const auto f = ductTerminalFields(chosen);
    const DuctSize s = ductSizeOf(f);
    const std::string type = valueOf(f, "terminal");
    if (type == "grille") return "Supply grille, double deflection " + number(s.w + 50.0) + "x" + number(s.h + 50.0) + " (neck " + s.name() + ")";
    if (type == "valve") return "Disc valve " + s.name();
    const double face = s.d <= 250.0 ? 600.0 : 625.0;
    return "Square ceiling diffuser " + number(face) + "x" + number(face) + " (neck " + s.name() + ")";
}
std::optional<Document> makeDuctTerminal(const PipingChoice& chosen) {
    const auto f = ductTerminalFields(chosen);
    const DuctSize s = ductSizeOf(f);
    const std::string type = valueOf(f, "terminal");
    Document part(DocumentType::Part, ductTerminalName(chosen));
    if (type == "grille") {
        ductStraight(part, s, 0.0, 60.0, false);
        DuctSize face = s;
        face.t = 25.0;
        extrudeOn(part, ductSection(60.0), ductRing(face), 12.0);
        // Its louvres.
        Sketch blades;
        for (double y = -s.h / 2.0 + 10.0; y < s.h / 2.0 - 5.0; y += 20.0) {
            const Sketch one = outline({{-s.w / 2.0, y}, {s.w / 2.0, y}, {s.w / 2.0, y + 2.0}, {-s.w / 2.0, y + 2.0}});
            blades.lines.insert(blades.lines.end(), one.lines.begin(), one.lines.end());
        }
        extrudeOn(part, ductSection(50.0), blades, 20.0);
    } else if (type == "valve") {
        ductStraight(part, s, 0.0, 60.0, false);
        extrudeOn(part, ductSection(60.0), discs({{{0.0, 0.0}, s.d / 2.0 + 25.0}, {{0.0, 0.0}, s.d / 2.0}}), 8.0);
        extrudeOn(part, ductSection(90.0), discs({{{0.0, 0.0}, s.d / 2.0 - 10.0}}), 6.0);
        extrudeOn(part, ductSection(40.0), discs({{{0.0, 0.0}, 4.0}}), 52.0);
        // The bar across the neck its spindle is screwed into.
        extrudeOn(part, ductSection(40.0), outline({{-s.d / 2.0 - s.t / 2.0, -4.0}, {s.d / 2.0 + s.t / 2.0, -4.0}, {s.d / 2.0 + s.t / 2.0, 4.0},
                                                     {-s.d / 2.0 - s.t / 2.0, 4.0}}), 10.0);
    } else {
        const double face = s.d <= 250.0 ? 600.0 : 625.0;
        ductStraight(part, s, 0.0, 120.0, false);
        // The plenum box and the face with its square rings.
        extrudeOn(part, ductSection(119.5), outline({{-face / 2.0 + 1.0, -face / 2.0 + 1.0}, {face / 2.0 - 1.0, -face / 2.0 + 1.0},
                                                      {face / 2.0 - 1.0, face / 2.0 - 1.0}, {-face / 2.0 + 1.0, face / 2.0 - 1.0}}),
                  1.0);
        Sketch rings;
        for (int i = 0; i < 4; ++i) {
            const double o = face / 2.0 - i * face / 9.0, in = o - 3.0;
            const Sketch a = outline({{-o, -o}, {o, -o}, {o, o}, {-o, o}});
            const Sketch b = outline({{-in, -in}, {in, -in}, {in, in}, {-in, in}});
            rings.lines.insert(rings.lines.end(), a.lines.begin(), a.lines.end());
            rings.lines.insert(rings.lines.end(), b.lines.begin(), b.lines.end());
        }
        extrudeOn(part, ductSection(120.0), rings, 26.0);
    }
    finish(part, "steel", {{"Description", ductTerminalName(chosen)}});
    Appearance look;
    look.material = "steel";
    look.color = 0xFFF2F2F2;  // white, RAL 9010
    part.setAppearance(look);
    return part;
}
std::vector<PipingPort> ductTerminalPorts(const PipingChoice& chosen) {
    const auto f = ductTerminalFields(chosen);
    return {ductPort({0, 0, 0}, {-1, 0, 0}, ductSizeOf(f))};
}


// ---- Electrical panels: an enclosure with its mounting plate, DIN rails (EN 60715), slotted wiring
// ducts and modular devices (DIN 43880) snapped on the rails. Each part's X along its rail, Y up, Z out
// of the mounting plate. ----

std::vector<std::string> panelSizes(const std::string& mounting, const std::string& what) {
    if (mounting == "floor") {
        if (what == "width") return {"600", "800", "1000", "1200"};
        if (what == "height") return {"1800", "2000", "2200"};
        return {"400", "500", "600"};
    }
    if (what == "width") return {"300", "400", "500", "600", "800", "1000"};
    if (what == "height") return {"300", "400", "500", "600", "700", "800", "1000", "1200"};
    return {"150", "200", "250", "300"};
}

std::vector<PipingField> enclosureFields(const PipingChoice& chosen) {
    std::vector<PipingField> fields;
    PipingField mounting = choiceField("mounting", "Mounting", {"wall", "floor"});
    pick(mounting, chosen, "wall");
    fields.push_back(mounting);
    for (const auto& [id, label, fallback] : std::vector<std::tuple<std::string, std::string, std::string>>{
             {"width", "Width", mounting.value == "floor" ? "800" : "600"},
             {"height", "Height", mounting.value == "floor" ? "2000" : "800"},
             {"depth", "Depth", mounting.value == "floor" ? "500" : "250"}}) {
        PipingField f = choiceField(id, label, panelSizes(mounting.value, id));
        f.unit = "mm";
        pick(f, chosen, fallback);
        fields.push_back(f);
    }
    PipingField door = choiceField("door", "Door", {"none", "closed"});
    pick(door, chosen, "none");
    fields.push_back(door);
    return fields;
}
std::string enclosureName(const PipingChoice& chosen) {
    const auto f = enclosureFields(chosen);
    return std::string(valueOf(f, "mounting") == "floor" ? "Floor-standing enclosure " : "Wall-mounting enclosure ") + valueOf(f, "width") + "x" +
           valueOf(f, "height") + "x" + valueOf(f, "depth") + " IP55 (EN 62208) with mounting plate";
}
// Its back's lower left corner at the origin: X its width, Y up, Z out to its door; its mounting plate
// 3 mm thick, its face 'panelPlateFace' from the back, 25 mm in from its sides.
constexpr double kPlateFace = 23.0;
std::optional<Document> makeEnclosure(const PipingChoice& chosen) {
    const auto f = enclosureFields(chosen);
    const double w = std::atof(valueOf(f, "width").c_str()), h = std::atof(valueOf(f, "height").c_str()),
                 d = std::atof(valueOf(f, "depth").c_str()), t = 1.5;
    Document part(DocumentType::Part, enclosureName(chosen));
    // The body: its back and four sides, open at the front.
    extrudeOn(part, frameAlong({0, 0, 0}, {0, 1, 0}, {1, 0, 0}), outline({{0, 0}, {w, 0}, {w, h}, {0, h}}), t);
    const SketchFrame back = frameAlong({0, 0, t - 0.5}, {0, 1, 0}, {1, 0, 0});
    Sketch sides;
    for (const auto& r : std::vector<std::array<double, 4>>{{0, 0, w, t}, {0, h - t, w, h}}) {
        const Sketch one = outline({{r[0], r[1]}, {r[2], r[1]}, {r[2], r[3]}, {r[0], r[3]}});
        sides.lines.insert(sides.lines.end(), one.lines.begin(), one.lines.end());
    }
    extrudeOn(part, back, sides, d - t + 0.5);
    Sketch walls;
    for (const auto& r : std::vector<std::array<double, 4>>{{0, t - 0.5, t, h - t + 0.5}, {w - t, t - 0.5, w, h - t + 0.5}}) {
        const Sketch one = outline({{r[0], r[1]}, {r[2], r[1]}, {r[2], r[3]}, {r[0], r[3]}});
        walls.lines.insert(walls.lines.end(), one.lines.begin(), one.lines.end());
    }
    extrudeOn(part, back, walls, d - t + 0.5);
    // A folded rim round its opening.
    extrudeOn(part, frameAlong({0, 0, d - 1.0}, {0, 1, 0}, {1, 0, 0}),
              [&] {
                  Sketch rim = outline({{0, 0}, {w, 0}, {w, h}, {0, h}});
                  const Sketch in = outline({{20, 20}, {w - 20, 20}, {w - 20, h - 20}, {20, h - 20}});
                  rim.lines.insert(rim.lines.end(), in.lines.begin(), in.lines.end());
                  return rim;
              }(),
              1.0);
    // The mounting plate on its bolts.
    const Point2 lo{25.0, 25.0}, hi{w - 25.0, h - 25.0};
    extrudeOn(part, frameAlong({0, 0, kPlateFace - 3.0}, {0, 1, 0}, {1, 0, 0}), outline({lo, {hi.x, lo.y}, hi, {lo.x, hi.y}}), 3.0);
    extrudeOn(part, frameAlong({0, 0, t - 0.5}, {0, 1, 0}, {1, 0, 0}),
              discs({{{lo.x + 15.0, lo.y + 15.0}, 5.0}, {{hi.x - 15.0, lo.y + 15.0}, 5.0}, {{lo.x + 15.0, hi.y - 15.0}, 5.0}, {{hi.x - 15.0, hi.y - 15.0}, 5.0}}),
              kPlateFace - 3.0 - t + 1.0);
    if (valueOf(f, "mounting") == "floor") {
        // The plinth, 100 mm.
        extrudeOn(part, frameAlong({0, -100.0, 20.0}, {0, 1, 0}, {1, 0, 0}), outline({{0, 0}, {w, 0}, {w, 100.5}, {0, 100.5}}), d - 40.0);
    }
    if (valueOf(f, "door") == "closed") {
        extrudeOn(part, frameAlong({0, 0, d - 0.5}, {0, 1, 0}, {1, 0, 0}), outline({{0, 0}, {w, 0}, {w, h}, {0, h}}), 2.5);
        extrudeOn(part, frameAlong({w - 40.0, h / 2.0 - 60.0, d + 1.5}, {0, 1, 0}, {1, 0, 0}), outline({{0, 0}, {18, 0}, {18, 120}, {0, 120}}), 18.0);
    }
    finish(part, "steel", {{"Description", enclosureName(chosen)}, {"Panel", "enclosure"},
                           {"Plate", number(lo.x) + " " + number(lo.y) + " " + number(hi.x) + " " + number(hi.y) + " " + number(kPlateFace)}});
    Appearance look;
    look.material = "steel";
    look.color = 0xFFD7D9D2;  // RAL 7035
    part.setAppearance(look);
    return part;
}


// ---- Hydraulic power unit: a steel tank on two feet, its lid carrying the motor on its bell housing
// (the pump inside, under the oil), the filler and breather, the return filter and the valve block
// with one directional valve (CETOP 3 / NG6 or CETOP 5 / NG10) a station. ----

std::vector<PipingField> powerUnitFields(const PipingChoice& chosen) {
    std::vector<PipingField> fields;
    PipingField tank = choiceField("tank", "Tank", {"25", "40", "63", "100", "160", "250", "400"});
    tank.unit = "l";
    pick(tank, chosen, "100");
    fields.push_back(tank);
    PipingField motor = choiceField("motor", "Motor", {"0.75", "1.1", "1.5", "2.2", "3", "4", "5.5", "7.5", "11", "15"});
    motor.unit = "kW";
    pick(motor, chosen, "4");
    fields.push_back(motor);
    PipingField pump = choiceField("pump", "Pump displacement", {"4", "6", "8", "11", "16", "20", "25", "32", "45"});
    pump.unit = "cm3";
    pick(pump, chosen, "11");
    fields.push_back(pump);
    PipingField pressure = numberField("pressure", "Relief valve setting", 20.0, 315.0, "bar");
    pick(pressure, chosen, "160");
    fields.push_back(pressure);
    PipingField valve = choiceField("valve", "Valve size", {"ng6", "ng10"});
    pick(valve, chosen, "ng6");
    fields.push_back(valve);
    PipingField stations = numberField("stations", "Stations", 1.0, 8.0, "");
    pick(stations, chosen, "2");
    fields.push_back(stations);
    PipingField centre = choiceField("centre", "Spool", {"closed", "float", "tandem", "4/2"});
    pick(centre, chosen, "closed");
    fields.push_back(centre);
    return fields;
}

struct PowerUnitSize {
    double tankL, tankW, tankH, feet, lid, motorR, motorH, bellH, motorX, blockX, blockL, blockW, blockH, pitch, valveL, valveW, valveH;
    int stations;
    std::string port;  // the tube size its A, B, P and T take
};
PowerUnitSize powerUnitSize(const std::vector<PipingField>& f) {
    PowerUnitSize z;
    const double volume = std::atof(valueOf(f, "tank").c_str()), kw = std::atof(valueOf(f, "motor").c_str());
    z.stations = std::clamp(std::atoi(valueOf(f, "stations").c_str()), 1, 8);
    const bool ng10 = valueOf(f, "valve") == "ng10";
    // The tank about 1 : 0.6 : 0.55 (its oil a hand's breadth under the lid).
    z.tankL = std::round(std::cbrt(volume * 1.2e6 / 0.33) / 10.0) * 10.0;
    z.tankW = std::round(0.6 * z.tankL / 10.0) * 10.0;
    z.tankH = std::round(0.55 * z.tankL / 10.0) * 10.0;
    z.feet = 60.0;
    z.lid = 15.0;
    z.motorR = std::round(55.0 + 25.0 * std::sqrt(kw));
    z.motorH = std::round(2.4 * z.motorR + 60.0);
    z.bellH = std::round(1.1 * z.motorR + 40.0);
    z.pitch = ng10 ? 75.0 : 55.0;
    z.valveL = ng10 ? 270.0 : 210.0;  // along Z, the solenoids out at both ends
    z.valveW = ng10 ? 70.0 : 48.0;
    z.valveH = ng10 ? 75.0 : 55.0;
    z.blockL = 70.0 + z.pitch * z.stations;
    z.blockW = ng10 ? 110.0 : 80.0;
    z.blockH = ng10 ? 80.0 : 60.0;
    z.motorX = -z.tankL / 2.0 + z.motorR + 40.0;
    z.blockX = std::max(z.motorX + z.motorR + 40.0, z.tankL / 2.0 - z.blockL - 30.0);
    z.port = ng10 ? "18" : "12";
    return z;
}

std::string powerUnitName(const PipingChoice& chosen) {
    const auto f = powerUnitFields(chosen);
    const std::string valve = valueOf(f, "valve") == "ng10" ? "NG10" : "NG6";
    return "Hydraulic power unit " + valueOf(f, "tank") + " l, " + valueOf(f, "motor") + " kW, " + valueOf(f, "pump") + " cm3, " +
           valueOf(f, "pressure") + " bar, " + valueOf(f, "stations") + " x " + valve;
}

// The oil it gives: l/min at 1450 rpm with 95 % volumetric efficiency.
double powerUnitFlow(const std::vector<PipingField>& f) { return std::atof(valueOf(f, "pump").c_str()) * 1450.0 * 0.95 / 1000.0; }

// Its tank's floor centre at the origin: X along its length, Y up, Z out to its front (the valve
// block's ports, the level gauge).
std::optional<Document> makePowerUnit(const PipingChoice& chosen) {
    const auto f = powerUnitFields(chosen);
    const PowerUnitSize z = powerUnitSize(f);
    Document part(DocumentType::Part, powerUnitName(chosen));
    const auto box = [&](double x0, double y0, double z0, double x1, double y1, double z1) {
        // On a level sketch (x along X, y along -Z), made up from y0.
        extrudeOn(part, frameAlong({0, y0, 0}, {0, 0, -1}, {1, 0, 0}), outline({{x0, -z1}, {x1, -z1}, {x1, -z0}, {x0, -z0}}), y1 - y0);
    };
    const auto upright = [&](double x, double y, double zc, double r, double h) {
        extrudeOn(part, frameAt({x, y, zc}, {0, 1, 0}), discs({{{0, 0}, r}}), h);
    };
    const double top = z.feet + z.tankH;
    // The feet, the tank, its lid.
    box(-z.tankL / 2.0 + 20.0, 0.0, -z.tankW / 2.0, -z.tankL / 2.0 + 80.0, z.feet + 0.5, z.tankW / 2.0);
    box(z.tankL / 2.0 - 80.0, 0.0, -z.tankW / 2.0, z.tankL / 2.0 - 20.0, z.feet + 0.5, z.tankW / 2.0);
    // The tank: 5 mm walls, its floor sloping nowhere (a drain plug at its end).
    box(-z.tankL / 2.0, z.feet, -z.tankW / 2.0, z.tankL / 2.0, z.feet + 5.5, z.tankW / 2.0);
    extrudeOn(part, frameAlong({0, z.feet + 5.0, 0}, {0, 0, -1}, {1, 0, 0}),
              [&] {
                  Sketch walls = outline({{-z.tankL / 2.0, -z.tankW / 2.0}, {z.tankL / 2.0, -z.tankW / 2.0}, {z.tankL / 2.0, z.tankW / 2.0},
                                          {-z.tankL / 2.0, z.tankW / 2.0}});
                  const double t = 5.0;
                  const Sketch in = outline({{-z.tankL / 2.0 + t, -z.tankW / 2.0 + t}, {z.tankL / 2.0 - t, -z.tankW / 2.0 + t},
                                             {z.tankL / 2.0 - t, z.tankW / 2.0 - t}, {-z.tankL / 2.0 + t, z.tankW / 2.0 - t}});
                  walls.lines.insert(walls.lines.end(), in.lines.begin(), in.lines.end());
                  return walls;
              }(),
              z.tankH - 5.0 + 0.5);
    box(-z.tankL / 2.0 - 10.0, top, -z.tankW / 2.0 - 10.0, z.tankL / 2.0 + 10.0, top + z.lid, z.tankW / 2.0 + 10.0);
    const double lid = top + z.lid;
    // The level and temperature gauge on its front.
    box(z.motorX - 15.0, z.feet + 0.3 * z.tankH, z.tankW / 2.0 - 0.5, z.motorX + 15.0, z.feet + 0.85 * z.tankH, z.tankW / 2.0 + 18.0);
    // The bell housing, the motor (IEC flange, V1) and its fan cover; the terminal box.
    upright(z.motorX, lid - 0.5, 0.0, 0.8 * z.motorR, z.bellH + 0.5);
    upright(z.motorX, lid + z.bellH - 0.5, 0.0, 1.12 * z.motorR, 18.0);
    upright(z.motorX, lid + z.bellH + 17.0, 0.0, z.motorR, z.motorH);
    upright(z.motorX, lid + z.bellH + 17.0 + z.motorH - 0.5, 0.0, 0.93 * z.motorR, 0.35 * z.motorR);
    box(z.motorX - 0.4 * z.motorR, lid + z.bellH + 30.0 + 0.2 * z.motorH, z.motorR - 5.0, z.motorX + 0.4 * z.motorR,
        lid + z.bellH + 30.0 + 0.2 * z.motorH + 0.8 * z.motorR, z.motorR + 0.55 * z.motorR);
    // The filler and breather; the return filter.
    upright(-z.tankL / 2.0 + 60.0, lid - 0.5, -z.tankW / 2.0 + 60.0, 30.0, 45.0);
    const double filterX = std::min(z.blockX - 70.0, z.motorX + z.motorR + 70.0);
    upright(filterX, lid - 0.5, -z.tankW / 2.0 + 75.0, 45.0, 130.0);
    // The valve block (manifold) along X at the front of the lid, the valves across it on top.
    const double bz = z.tankW / 2.0 - z.blockW / 2.0 - 25.0;
    box(z.blockX, lid - 0.5, bz - z.blockW / 2.0, z.blockX + z.blockL, lid + z.blockH, bz + z.blockW / 2.0);
    // Its pressure gauge on the head, looking out.
    extrudeOn(part, frameAlong({z.blockX + 35.0, lid + z.blockH + 50.0, bz - 10.0}, {0, 1, 0}, {1, 0, 0}), discs({{{0, 0}, 32.0}}), 28.0);
    upright(z.blockX + 35.0, lid + z.blockH - 0.5, bz, 6.0, 31.0);
    const double valveTop = lid + z.blockH + z.valveH;
    for (int i = 0; i < z.stations; ++i) {
        const double x = z.blockX + 70.0 + z.pitch * (i + 0.5);
        box(x - z.valveW / 2.0, lid + z.blockH - 0.5, bz - 0.3 * z.valveL, x + z.valveW / 2.0, valveTop, bz + 0.3 * z.valveL);
        // The solenoids, one each end (a 4/2 the one).
        for (const double side : {-1.0, 1.0}) {
            if (side < 0.0 && valueOf(f, "centre") == "4/2") continue;
            extrudeOn(part, frameAlong({x, lid + z.blockH + z.valveH / 2.0, bz + side * 0.3 * z.valveL}, {0, 1, 0}, {side, 0, 0}),
                      discs({{{0, 0}, z.valveW * 0.38}}), 0.2 * z.valveL);
        }
    }
    std::map<std::string, std::string> properties = {{"Description", powerUnitName(chosen)},
                                                     {"Flow", number(std::round(powerUnitFlow(f) * 10.0) / 10.0) + " l/min at 1450 rpm"},
                                                     {"Relief valve", valueOf(f, "pressure") + " bar"},
                                                     {"Oil", "HLP 46 (ISO 6743-4 HM), " + valueOf(f, "tank") + " l"}};
    std::string choice;
    for (const PipingField& field : f) choice += (choice.empty() ? "" : ";") + field.id + "=" + field.value;
    properties["Power unit"] = choice;
    finish(part, "steel", properties);
    Appearance look;
    look.material = "steel";
    look.color = 0xFF2F5D8C;  // RAL 5010-ish blue
    part.setAppearance(look);
    return part;
}

// Its ports on the block's front, looking out (+Z): P and T at its head, A and B a station.
std::vector<PipingPort> powerUnitPorts(const PipingChoice& chosen) {
    const auto f = powerUnitFields(chosen);
    const PowerUnitSize z = powerUnitSize(f);
    const auto tube = findPipeSize("en10305-4", z.port);
    const double outside = tube ? tube->outside : 12.0;
    const double lid = z.feet + z.tankH + z.lid, y = lid + z.blockH / 2.0, front = z.tankW / 2.0 - 25.0;
    std::vector<PipingPort> ports;
    const auto add = [&](double x, const std::string& name) {
        PipingPort port;
        port.point = {x, y, front};
        port.direction = {0, 0, 1};
        port.outside = outside;
        port.size = z.port;
        port.name = name;
        ports.push_back(port);
    };
    add(z.blockX + 20.0, "P");
    add(z.blockX + 50.0, "T");
    for (int i = 0; i < z.stations; ++i) {
        const double x = z.blockX + 70.0 + z.pitch * (i + 0.5);
        add(x - z.pitch * 0.22, "A" + std::to_string(i + 1));
        add(x + z.pitch * 0.22, "B" + std::to_string(i + 1));
    }
    return ports;
}


// ---- Linear motion parts. A rail along X from 0, its bottom on Y = 0, its middle on Z = 0; a
// carriage with its middle at X = 0 on that rail; screws, nuts and supports with their axis along
// their own Y. ----

std::vector<std::string> guideSizeNames() {
    std::vector<std::string> out;
    for (const LinearGuideSize& g : linearGuideSizes()) out.push_back(std::to_string(g.size));
    return out;
}
std::vector<std::string> screwDiameterNames() {
    std::vector<std::string> out;
    for (const BallScrewSize& b : ballScrewSizes()) out.push_back(number(b.diameter));
    return out;
}

std::vector<PipingField> guideRailFields(const PipingChoice& chosen) {
    std::vector<PipingField> fields;
    PipingField size = choiceField("size", "Size", guideSizeNames());
    pick(size, chosen, "20");
    fields.push_back(size);
    PipingField length = numberField("length", "Length", 60.0, 6000.0, "mm");
    pick(length, chosen, "1000");
    fields.push_back(length);
    return fields;
}
// The holes' first from the rail's end: the rest of the length shared out at both ends.
double guideRailEnd(const LinearGuideSize& g, double length) {
    const int gaps = std::max(0, static_cast<int>(std::floor((length - g.pitch / 2.0) / g.pitch)));
    return (length - gaps * g.pitch) / 2.0;
}
std::string guideRailName(const PipingChoice& chosen) {
    const auto f = guideRailFields(chosen);
    const LinearGuideSize* g = linearGuideSize(std::atoi(valueOf(f, "size").c_str()));
    const double length = std::atof(valueOf(f, "length").c_str());
    return "Profile rail " + valueOf(f, "size") + ", L = " + valueOf(f, "length") +
           (g != nullptr ? " (holes " + number(g->pitch) + ", E = " + number(std::round(guideRailEnd(*g, length) * 10.0) / 10.0) + ")" : std::string());
}
std::optional<Document> makeGuideRail(const PipingChoice& chosen) {
    const auto f = guideRailFields(chosen);
    const LinearGuideSize* g = linearGuideSize(std::atoi(valueOf(f, "size").c_str()));
    if (g == nullptr) return std::nullopt;
    const double l = std::atof(valueOf(f, "length").c_str()), w = g->railWidth, h = g->railHeight;
    Document part(DocumentType::Part, guideRailName(chosen));
    // Its section, the ball tracks as grooves in its sides; made along X from its end at X = 0.
    const double gw = std::max(1.0, 0.09 * w), gy = 0.55 * h, gh = 0.12 * h;
    extrudeOn(part, frameAlong({0, 0, 0}, {0, 1, 0}, {0, 0, -1}),
              outline({{-w / 2.0, 0}, {w / 2.0, 0}, {w / 2.0, gy - gh}, {w / 2.0 - gw, gy}, {w / 2.0, gy + gh}, {w / 2.0, h - 1.0},
                       {w / 2.0 - 1.0, h}, {-w / 2.0 + 1.0, h}, {-w / 2.0, h - 1.0}, {-w / 2.0, gy + gh}, {-w / 2.0 + gw, gy},
                       {-w / 2.0, gy - gh}}),
              l);
    // Its holes from the top: through for the bolt, counterbored for its head.
    std::vector<std::pair<Point2, double>> through, heads;
    for (double x = guideRailEnd(*g, l); x < l - 1.0; x += g->pitch) {
        through.push_back({{x, 0.0}, g->hole / 2.0});
        heads.push_back({{x, 0.0}, g->counterbore / 2.0});
    }
    const SketchFrame top = frameAlong({0, h, 0}, {0, 0, -1}, {1, 0, 0});
    extrudeOn(part, top, discs(through), h + 1.0, true);
    extrudeOn(part, top, discs(heads), g->counterboreDepth, true);
    const int holes = static_cast<int>(through.size());
    finish(part, "steel", {{"Description", guideRailName(chosen)},
                           {"Bolts", std::to_string(holes) + " x " + std::string(g->bolt) + " (ISO 4762)"},
                           {"Mass", number(std::round(g->railMass * l / 100.0) / 10.0) + " kg"},
                           {"Linear", "rail " + std::to_string(g->size)}});
    return part;
}

std::vector<PipingField> carriageFields(const PipingChoice& chosen) {
    std::vector<PipingField> fields;
    PipingField size = choiceField("size", "Size", guideSizeNames());
    pick(size, chosen, "20");
    fields.push_back(size);
    PipingField type = choiceField("type", "Type", {"flange", "narrow"});
    pick(type, chosen, "flange");
    fields.push_back(type);
    PipingField length = choiceField("length", "Length", {"standard", "long"});
    pick(length, chosen, "standard");
    fields.push_back(length);
    return fields;
}
std::string carriageName(const PipingChoice& chosen) {
    const auto f = carriageFields(chosen);
    return std::string(valueOf(f, "type") == "narrow" ? "Ball carriage, narrow" : "Ball carriage, flanged") +
           (valueOf(f, "length") == "long" ? ", long" : "") + ", size " + valueOf(f, "size");
}
std::optional<Document> makeCarriage(const PipingChoice& chosen) {
    const auto f = carriageFields(chosen);
    const LinearGuideSize* g = linearGuideSize(std::atoi(valueOf(f, "size").c_str()));
    if (g == nullptr) return std::nullopt;
    const bool flange = valueOf(f, "type") != "narrow", longer = valueOf(f, "length") == "long";
    const double w = flange ? g->widthFlange : g->widthNarrow, top = flange ? g->heightFlange : g->heightNarrow, h1 = g->clearance;
    const double l = g->length * (longer ? 1.3 : 1.0), body = 0.74 * l, cap = (l - body) / 2.0;
    const double cw = g->railWidth / 2.0 + 1.5, ct = g->railHeight + 0.5;
    Document part(DocumentType::Part, carriageName(chosen));
    std::vector<Point2> section;
    if (flange) {
        const double tf = 0.38 * (top - h1), wl = g->railWidth + 0.4 * (w - g->railWidth);
        section = {{-wl / 2.0, h1}, {-cw, h1}, {-cw, ct}, {cw, ct}, {cw, h1}, {wl / 2.0, h1}, {wl / 2.0, top - tf}, {w / 2.0, top - tf},
                   {w / 2.0, top}, {-w / 2.0, top}, {-w / 2.0, top - tf}, {-wl / 2.0, top - tf}};
    } else {
        section = {{-w / 2.0, h1}, {-cw, h1}, {-cw, ct}, {cw, ct}, {cw, h1}, {w / 2.0, h1}, {w / 2.0, top}, {-w / 2.0, top}};
    }
    // The steel body, the end caps with their seals either side of it, a grease nipple at one end.
    extrudeOn(part, frameAlong({-body / 2.0, 0, 0}, {0, 1, 0}, {0, 0, -1}), outline(section), body);
    std::vector<Point2> capSection;
    for (const Point2& q : section) capSection.push_back({q.x * 0.97, q.y < h1 + 0.1 ? q.y : q.y > top - 0.1 ? top - 1.0 : q.y});
    extrudeOn(part, frameAlong({-l / 2.0, 0, 0}, {0, 1, 0}, {0, 0, -1}), outline(capSection), cap + 0.2);
    extrudeOn(part, frameAlong({body / 2.0 - 0.2, 0, 0}, {0, 1, 0}, {0, 0, -1}), outline(capSection), cap + 0.2);
    extrudeOn(part, frameAlong({-l / 2.0 + 0.2, (h1 + top) / 2.0 + 2.0, 0}, {0, 1, 0}, {0, 0, 1}), discs({{{0, 0}, 2.5}}), 7.0);
    // Its mounting holes from the top: through the flange, or threaded blind holes.
    const double b = flange ? g->bFlange : g->bNarrow, c = flange ? g->cFlange : g->cNarrow;
    const double thread = std::atof((flange ? g->threadFlange : g->threadNarrow) + 1);
    std::vector<std::pair<Point2, double>> holes;
    for (const double x : {-c / 2.0, c / 2.0}) {
        for (const double z : {-b / 2.0, b / 2.0}) holes.push_back({{x, -z}, 0.42 * thread});
    }
    const double deep = flange ? 0.38 * (top - h1) + 0.5 : std::min(1.5 * thread, top - ct - 1.0);
    extrudeOn(part, frameAlong({0, top, 0}, {0, 0, -1}, {1, 0, 0}), discs(holes), deep, true);
    const double scale = longer ? 1.21 : 1.0, scale0 = longer ? 1.3 : 1.0;
    finish(part, "steel", {{"Description", carriageName(chosen)},
                           {"Dynamic load rating C", number(std::round(g->dynamic * scale * 100.0) / 100.0) + " kN"},
                           {"Static load rating C0", number(std::round(g->staticLoad * scale0 * 100.0) / 100.0) + " kN"},
                           {"Moments MR, MP, MY", number(g->rollMoment * scale0) + ", " + number(g->pitchMoment * scale0) + ", " +
                                                      number(g->pitchMoment * scale0) + " kNm"},
                           {"Mounting", "4 x " + std::string(flange ? g->threadFlange : g->threadNarrow) + ", " + number(b) + " x " + number(c)},
                           {"Height", number(top) + " mm (rail bottom to carriage top)"},
                           {"Mass", number(std::round(g->carriageMass * (longer ? 1.3 : 1.0) * 100.0) / 100.0) + " kg"},
                           {"Linear", "carriage " + std::to_string(g->size)},
                           {"Ratings", "typical of the size class: enter the maker's"}});
    return part;
}

std::vector<PipingField> screwFields(const PipingChoice& chosen) {
    std::vector<PipingField> fields;
    PipingField diameter = choiceField("diameter", "Diameter", screwDiameterNames());
    diameter.unit = "mm";
    pick(diameter, chosen, "16");
    fields.push_back(diameter);
    PipingField lead = choiceField("lead", "Lead");
    lead.unit = "mm";
    if (const BallScrewSize* b = ballScrewSize(std::atof(diameter.value.c_str()))) {
        for (const double l : b->leads) lead.options.push_back(number(l));
    }
    const bool five = std::find(lead.options.begin(), lead.options.end(), "5") != lead.options.end();
    pick(lead, chosen, five || lead.options.empty() ? std::string("5") : lead.options.front());
    fields.push_back(lead);
    return fields;
}
std::vector<PipingField> ballScrewFields(const PipingChoice& chosen) {
    std::vector<PipingField> fields = screwFields(chosen);
    PipingField length = numberField("length", "Length", 100.0, 6000.0, "mm");
    pick(length, chosen, "700");
    fields.push_back(length);
    PipingField groove = choiceField("groove", "Ball track", {"plain", "modelled"});
    pick(groove, chosen, "plain");
    fields.push_back(groove);
    return fields;
}
std::string ballScrewName(const PipingChoice& chosen) {
    const auto f = ballScrewFields(chosen);
    char code[32];
    std::snprintf(code, sizeof code, "%02d%02d", std::atoi(valueOf(f, "diameter").c_str()), std::atoi(valueOf(f, "lead").c_str()));
    return "Ball screw " + valueOf(f, "diameter") + " x " + valueOf(f, "lead") + " (" + code + "), L = " + valueOf(f, "length") +
           ", ends for fixed and floating supports";
}
// Its parts along its axis: the drive end, the fixed support's journal, the thread, the floating one's.
struct ScrewEnds {
    double drive = 0, driveD = 0, journal = 0, journalD = 0, thread = 0, floating = 0;
};
ScrewEnds screwEnds(const BallScrewSize& b, double length) {
    ScrewEnds e;
    const ScrewSupportSize* s = screwSupportSize(b.support);
    if (s == nullptr) return e;
    e.driveD = s->drive;
    e.drive = 2.0 * s->drive + 5.0;
    e.journalD = s->size;
    e.journal = s->fixedLength + 15.0;
    e.floating = s->floatingLength + 10.0;
    e.thread = std::max(10.0, length - e.drive - e.journal - e.floating);
    return e;
}
std::optional<Document> makeBallScrew(const PipingChoice& chosen) {
    const auto f = ballScrewFields(chosen);
    const BallScrewSize* b = ballScrewSize(std::atof(valueOf(f, "diameter").c_str()));
    if (b == nullptr) return std::nullopt;
    const double length = std::atof(valueOf(f, "length").c_str()), lead = std::atof(valueOf(f, "lead").c_str());
    const ScrewEnds e = screwEnds(*b, length);
    const double r = b->diameter / 2.0, rj = e.journalD / 2.0, rd = e.driveD / 2.0, k = 0.5;
    Document part(DocumentType::Part, ballScrewName(chosen));
    double y = 0.0;
    std::vector<Point2> side = {{0, 0}, {rd - k, 0}, {rd, k}};
    y += e.drive;
    side.push_back({rd, y});
    side.push_back({rj, y});
    y += e.journal;
    side.push_back({rj, y});
    side.push_back({r - k, y});
    side.push_back({r, y + k});
    const double threadFrom = y;
    y += e.thread;
    side.push_back({r, y - k});
    side.push_back({r - k, y});
    side.push_back({rj, y});
    y += e.floating;
    side.push_back({rj, y - k});
    side.push_back({rj - k, y});
    side.push_back({0, y});
    revolveOn(part, SketchFrame{}, outline(side), {0, 0}, {0, 1}, 360.0);
    // The ball track: wound in when asked (a long screw has many turns: slower to build).
    bool modelled = valueOf(f, "groove") == "modelled" && 0.6134 * lead < r - 0.2 * lead && e.thread / lead < 400.0;
    if (modelled) {
        Feature sketch;
        sketch.type = FeatureType::Sketch;
        sketch.sketch = Sketch{};
        sketch.sketch->plane = SketchPlane::Top;
        sketch.sketch->offset = threadFrom;
        sketch.sketch->circles.push_back({{0.0, 0.0}, r});
        const FeatureId id = part.addFeature(std::move(sketch));
        Feature thread;
        thread.type = FeatureType::Thread;
        thread.sketches = {id};
        thread.params = {{"diameter", b->diameter}, {"pitch", lead}, {"depth", e.thread}, {"flip", 1.0}};
        part.addFeature(std::move(thread));
    }
    const auto [ca, c0a] = ballScrewRatings(*b, lead);
    finish(part, "steel", {{"Description", ballScrewName(chosen)},
                           {"Thread length", number(e.thread) + " mm"},
                           {"Journals", "drive d" + number(e.driveD) + ", supports d" + number(e.journalD)},
                           {"Dynamic load rating Ca", number(ca) + " kN"},
                           {"Static load rating C0a", number(c0a) + " kN"},
                           {"Ball track", modelled ? "modelled" : "plain (the maker's model has it)"},
                           {"Linear", "screw " + number(b->diameter)}});
    return part;
}

std::vector<PipingField> ballNutFields(const PipingChoice& chosen) { return screwFields(chosen); }
std::string ballNutName(const PipingChoice& chosen) {
    const auto f = ballNutFields(chosen);
    return "Ball nut, flanged (DIN 69051), " + valueOf(f, "diameter") + " x " + valueOf(f, "lead");
}
std::optional<Document> makeBallNut(const PipingChoice& chosen) {
    const auto f = ballNutFields(chosen);
    const BallScrewSize* b = ballScrewSize(std::atof(valueOf(f, "diameter").c_str()));
    if (b == nullptr) return std::nullopt;
    const double lead = std::atof(valueOf(f, "lead").c_str());
    const double l = b->nutLength + (lead > 5.0 ? 1.6 * (lead - 5.0) : 0.0), t = b->flangeThickness;
    const double ri = b->diameter / 2.0 + 0.5, ro = b->nutDiameter / 2.0, rf = b->flangeDiameter / 2.0;
    Document part(DocumentType::Part, ballNutName(chosen));
    revolveOn(part, SketchFrame{}, outline({{ri, 0}, {ro - 0.5, 0}, {ro, 0.5}, {ro, l - t}, {rf - 0.5, l - t}, {rf, l - t + 0.5}, {rf, l}, {ri, l}}),
              {0, 0}, {0, 1}, 360.0);
    std::vector<std::pair<Point2, double>> holes;
    for (int i = 0; i < 6; ++i) {
        const double a = (30.0 + 60.0 * i) * 3.14159265358979323846 / 180.0;
        holes.push_back({{b->boltCircle / 2.0 * std::cos(a), -b->boltCircle / 2.0 * std::sin(a)}, b->boltHole / 2.0});
    }
    extrudeOn(part, frameAlong({0, l, 0}, {0, 0, -1}, {1, 0, 0}), discs(holes), t + 0.5, true);
    const auto [ca, c0a] = ballScrewRatings(*b, lead);
    finish(part, "steel", {{"Description", ballNutName(chosen)},
                           {"Dynamic load rating Ca", number(ca) + " kN"},
                           {"Static load rating C0a", number(c0a) + " kN"},
                           {"Flange", "D " + number(b->flangeDiameter) + ", 6 holes d" + number(b->boltHole) + " on " + number(b->boltCircle)},
                           {"Linear", "nut " + number(b->diameter)}});
    return part;
}

std::vector<PipingField> screwSupportFields(const PipingChoice& chosen) {
    std::vector<PipingField> fields;
    PipingField type = choiceField("type", "Type", {"fixed", "floating"});
    pick(type, chosen, "fixed");
    fields.push_back(type);
    std::vector<std::string> sizes;
    for (const ScrewSupportSize& s : screwSupportSizes()) sizes.push_back(std::to_string(s.size));
    PipingField size = choiceField("size", "Size", sizes);
    pick(size, chosen, "12");
    fields.push_back(size);
    return fields;
}
std::string screwSupportName(const PipingChoice& chosen) {
    const auto f = screwSupportFields(chosen);
    return valueOf(f, "type") == "floating" ? "Screw support, floating (BF" + valueOf(f, "size") + "), deep groove bearing"
                                            : "Screw support, fixed (BK" + valueOf(f, "size") + "), angular contact pair, lock nut";
}
// Its bore along its own Y from 0, its base on X = -(centre height), across Z.
std::optional<Document> makeScrewSupport(const PipingChoice& chosen) {
    const auto f = screwSupportFields(chosen);
    const ScrewSupportSize* s = screwSupportSize(std::atoi(valueOf(f, "size").c_str()));
    if (s == nullptr) return std::nullopt;
    const bool fixed = valueOf(f, "type") != "floating";
    const double l = fixed ? s->fixedLength : s->floatingLength, w = s->width, h = s->height, c = s->centre, foot = 0.3 * h;
    Document part(DocumentType::Part, screwSupportName(chosen));
    // Sketch x across (Z), y up (X); made along Y.
    extrudeOn(part, frameAlong({0, 0, 0}, {1, 0, 0}, {0, 0, 1}),
              outline({{-w / 2.0, -c}, {w / 2.0, -c}, {w / 2.0, -c + foot}, {0.32 * w, -c + foot}, {0.32 * w, h - c}, {-0.32 * w, h - c},
                       {-0.32 * w, -c + foot}, {-w / 2.0, -c + foot}}),
              l);
    extrudeOn(part, frameAlong({0, l, 0}, {1, 0, 0}, {0, 0, 1}), discs({{{0, 0}, s->size / 2.0 + 0.3}}), l, true);
    extrudeOn(part, frameAlong({-c + foot, 0, 0}, {0, 0, 1}, {0, 1, 0}),
              discs({{{l / 2.0, -s->boltSpacing / 2.0}, s->boltHole / 2.0}, {{l / 2.0, s->boltSpacing / 2.0}, s->boltHole / 2.0}}), foot + 0.5, true);
    finish(part, "steel", {{"Description", screwSupportName(chosen)},
                           {"Centre height", number(c) + " mm"},
                           {"Journal", "d" + std::to_string(s->size)},
                           {"Linear", std::string(fixed ? "support fixed " : "support floating ") + std::to_string(s->size)}});
    return part;
}

std::vector<PipingField> plateFields(const PipingChoice& chosen) {
    std::vector<PipingField> fields;
    for (const auto& [id, label, fallback, low, high] : std::vector<std::tuple<std::string, std::string, std::string, double, double>>{
             {"length", "Length", "300", 5.0, 6000.0}, {"width", "Width", "200", 5.0, 3000.0}, {"thickness", "Thickness", "15", 1.0, 1000.0},
             {"bore", "Bore", "0", 0.0, 500.0}, {"boreHeight", "Bore height", "0", 0.0, 1000.0}}) {
        PipingField field = numberField(id, label, low, high, "mm");
        pick(field, chosen, fallback);
        fields.push_back(field);
    }
    PipingField use = choiceField("use", "Use", {"table", "spacer", "bracket", "plate", "flag", "sensor bracket"});
    pick(use, chosen, "plate");
    fields.push_back(use);
    return fields;
}
std::string plateName(const PipingChoice& chosen) {
    const auto f = plateFields(chosen);
    const std::string use = valueOf(f, "use");
    const std::string what = use == "table"            ? "Table plate"
                             : use == "spacer"         ? "Rail spacer"
                             : use == "bracket"        ? "Nut bracket"
                             : use == "flag"           ? "Switching flag"
                             : use == "sensor bracket" ? "Sensor bracket"
                                                       : "Plate";
    return what + " " + valueOf(f, "length") + " x " + valueOf(f, "width") + " x " + valueOf(f, "thickness") +
           (std::atof(valueOf(f, "bore").c_str()) > 0.0 ? ", bore " + valueOf(f, "bore") : std::string());
}
// Its bottom's middle at the origin: X its length, Z its width, Y its thickness; a bore along X.
std::optional<Document> makePlate(const PipingChoice& chosen) {
    const auto f = plateFields(chosen);
    const double l = std::atof(valueOf(f, "length").c_str()), w = std::atof(valueOf(f, "width").c_str()),
                 t = std::atof(valueOf(f, "thickness").c_str()), bore = std::atof(valueOf(f, "bore").c_str()),
                 at = std::atof(valueOf(f, "boreHeight").c_str());
    Document part(DocumentType::Part, plateName(chosen));
    extrudeOn(part, frameAlong({0, 0, 0}, {0, 0, -1}, {1, 0, 0}), outline({{-l / 2.0, -w / 2.0}, {l / 2.0, -w / 2.0}, {l / 2.0, w / 2.0}, {-l / 2.0, w / 2.0}}),
              t);
    if (bore > 0.0 && bore < w && at > 0.0) {
        extrudeOn(part, frameAlong({l / 2.0, 0, 0}, {0, 1, 0}, {0, 0, -1}), discs({{{0, at}, bore / 2.0}}), l, true);
    }
    const std::string use = valueOf(f, "use");
    finish(part, use == "table" || use == "bracket" || use == "sensor bracket" ? "aluminium" : "steel",
           {{"Description", plateName(chosen)}, {"Linear", valueOf(f, "use")}});
    return part;
}


// ---- Drives: motors, couplings, gearboxes. Their axis along X, the output toward +X; a "Motion"
// property says what they are to the motion model (its type, kind and parameters). ----

struct IecFrame {
    int frame;
    double h, d, e, ac, l, p, m, n, a, b;
    std::vector<std::pair<double, double>> powers;  // kW, rotor inertia kgm2 (4 pole)
};
const std::vector<IecFrame>& iecFrames() {
    static const std::vector<IecFrame> frames = {
        {63, 63, 11, 23, 120, 210, 140, 115, 95, 100, 80, {{0.12, 0.0003}, {0.18, 0.0004}}},
        {71, 71, 14, 30, 138, 240, 160, 130, 110, 112, 90, {{0.25, 0.0007}, {0.37, 0.0009}}},
        {80, 80, 19, 40, 155, 285, 200, 165, 130, 125, 100, {{0.55, 0.0018}, {0.75, 0.0021}}},
        {90, 90, 24, 50, 175, 330, 200, 165, 130, 140, 125, {{1.1, 0.0035}, {1.5, 0.0045}}},
        {100, 100, 28, 60, 195, 370, 250, 215, 180, 160, 140, {{2.2, 0.0087}, {3.0, 0.012}}},
        {112, 112, 28, 60, 220, 390, 250, 215, 180, 190, 140, {{4.0, 0.015}}},
        {132, 132, 38, 80, 260, 470, 300, 265, 230, 216, 178, {{5.5, 0.03}, {7.5, 0.04}}},
        {160, 160, 42, 110, 310, 600, 350, 300, 250, 254, 254, {{11.0, 0.08}, {15.0, 0.1}}},
    };
    return frames;
}
std::vector<PipingField> driveMotorFields(const PipingChoice& chosen) {
    std::vector<PipingField> fields;
    std::vector<std::string> powers;
    for (const IecFrame& f : iecFrames()) {
        for (const auto& [kw, j] : f.powers) powers.push_back(number(kw));
    }
    PipingField power = choiceField("power", "Power", powers);
    power.unit = "kW";
    pick(power, chosen, "4");
    fields.push_back(power);
    PipingField mount = choiceField("mounting", "Mounting", {"foot", "flange"});
    pick(mount, chosen, "foot");
    fields.push_back(mount);
    return fields;
}
std::pair<const IecFrame*, double> iecOf(double kw) {
    for (const IecFrame& f : iecFrames()) {
        for (const auto& [p, j] : f.powers) {
            if (std::fabs(p - kw) < 1e-6) return {&f, j};
        }
    }
    return {&iecFrames()[5], 0.015};
}
std::string driveMotorName(const PipingChoice& chosen) {
    const auto f = driveMotorFields(chosen);
    const auto [frame, j] = iecOf(std::atof(valueOf(f, "power").c_str()));
    return "Three-phase motor " + valueOf(f, "power") + " kW, 4 pole, IEC " + std::to_string(frame->frame) + ", " +
           (valueOf(f, "mounting") == "flange" ? "B5" : "B3");
}
// Turned about X: a disc of radius r from x0 to x1 on the axis at (y, z).
void barX(Document& part, double x0, double x1, double r, double y = 0.0, double z = 0.0) {
    extrudeOn(part, frameAlong({x0, y, z}, {0, 1, 0}, {0, 0, -1}), discs({{{0, 0}, r}}), x1 - x0);
}
void boxXYZ(Document& part, double x0, double y0, double z0, double x1, double y1, double z1) {
    extrudeOn(part, frameAlong({0, y0, 0}, {0, 0, -1}, {1, 0, 0}), outline({{x0, -z1}, {x1, -z1}, {x1, -z0}, {x0, -z0}}), y1 - y0);
}
std::optional<Document> makeDriveMotor(const PipingChoice& chosen) {
    const auto f = driveMotorFields(chosen);
    const double kw = std::atof(valueOf(f, "power").c_str());
    const auto [g, j] = iecOf(kw);
    const bool flange = valueOf(f, "mounting") == "flange";
    Document part(DocumentType::Part, driveMotorName(chosen));
    const double r = g->ac / 2.0, body = g->l - g->e;
    // The shaft out of its front face at X = 0; the body behind it; its fan cover at the back.
    barX(part, -0.5, g->e, g->d / 2.0);
    barX(part, -body + 0.3 * r, 0.0, r);
    barX(part, -body, -body + 0.3 * r + 0.5, 0.92 * r);
    barX(part, -6.0, 0.5, 0.45 * r);
    // Cooling ribs along it.
    for (int k = 0; k < 8; ++k) {
        const double a = (k + 0.5) * 3.14159265358979323846 / 8.0 * 2.0;
        const double y = (r - 1.0) * std::cos(a), z = (r - 1.0) * std::sin(a);
        if (y > 0.5 * r) continue;  // not under the terminal box
        barX(part, -body + 0.3 * r + 10.0, -10.0, 0.07 * r, y, z);
    }
    // The terminal box on top.
    boxXYZ(part, -0.55 * body, r - 4.0, -0.32 * r, -0.2 * body, r + 0.42 * r, 0.32 * r);
    if (flange) {
        barX(part, 0.0, 12.0, g->p / 2.0);
        barX(part, 12.0, 15.0, g->n / 2.0);
        std::vector<std::pair<Point2, double>> holes;
        for (int k = 0; k < 4; ++k) {
            const double a = (45.0 + 90.0 * k) * 3.14159265358979323846 / 180.0;
            holes.push_back({{g->m / 2.0 * std::cos(a), g->m / 2.0 * std::sin(a)}, g->h < 100 ? 5.5 : 7.0});
        }
        extrudeOn(part, frameAlong({12.0, 0, 0}, {0, 1, 0}, {0, 0, -1}), discs(holes), 12.5, true);
        barX(part, 14.5, 15.0 + g->e, g->d / 2.0);
    } else {
        // Its feet: the shaft at height H over their soles.
        for (const double x : {-body + 0.3 * r + 15.0 + g->b, -body + 0.3 * r + 15.0}) {
            boxXYZ(part, x - 20.0, -g->h, -g->a / 2.0 - 15.0, x + 20.0, -r * 0.6, g->a / 2.0 + 15.0);
        }
    }
    const double mn = 9550.0 * kw / 1450.0;
    finish(part, "steel", {{"Description", driveMotorName(chosen)},
                           {"Rated torque", number(std::round(mn * 10.0) / 10.0) + " Nm at 1450 min-1"},
                           {"Shaft", "D " + number(g->d) + " x " + number(g->e) + (flange ? "" : ", height " + number(g->h))},
                           {"Motion", "motor|asynchronous|P=" + number(kw) + "|nN=1450|n=1450|Mmax=" + number(std::round(2.7 * mn * 10.0) / 10.0) +
                                          "|nmax=3000|J=" + number(j)}});
    Appearance look;
    look.color = 0xFF3A6EA5;
    part.setAppearance(look);
    return part;
}

struct ServoFrame {
    int flange;
    double d, e, spigot, holes, hole;
    std::vector<std::pair<double, double>> powers;  // kW, J kgm2
    double speed;
};
const std::vector<ServoFrame>& servoFrames() {
    static const std::vector<ServoFrame> frames = {
        {60, 14, 30, 50, 70, 5.5, {{0.2, 0.000018}, {0.4, 0.00003}}, 3000},
        {80, 19, 35, 70, 90, 6.6, {{0.75, 0.00012}, {1.0, 0.00016}}, 3000},
        {130, 22, 40, 110, 145, 9, {{1.0, 0.0006}, {1.5, 0.0009}, {2.0, 0.0012}}, 2000},
        {180, 35, 79, 114.3, 200, 13.5, {{2.9, 0.0035}, {4.4, 0.0055}, {5.5, 0.007}}, 2000},
    };
    return frames;
}
std::vector<PipingField> servoFields(const PipingChoice& chosen) {
    std::vector<PipingField> fields;
    std::vector<std::string> powers;
    for (const ServoFrame& f : servoFrames()) {
        for (const auto& [kw, j] : f.powers) powers.push_back(number(kw));
    }
    PipingField power = choiceField("power", "Power", powers);
    power.unit = "kW";
    pick(power, chosen, "0.75");
    fields.push_back(power);
    PipingField brake = choiceField("brake", "Brake", {"no", "yes"});
    pick(brake, chosen, "no");
    fields.push_back(brake);
    return fields;
}
std::pair<const ServoFrame*, double> servoOf(double kw) {
    for (const ServoFrame& f : servoFrames()) {
        for (const auto& [p, j] : f.powers) {
            if (std::fabs(p - kw) < 1e-6) return {&f, j};
        }
    }
    return {&servoFrames()[1], 0.00012};
}
std::string servoName(const PipingChoice& chosen) {
    const auto f = servoFields(chosen);
    const auto [s, j] = servoOf(std::atof(valueOf(f, "power").c_str()));
    return "Servo motor " + valueOf(f, "power") + " kW, " + number(s->speed) + " min-1, flange " + std::to_string(s->flange) +
           (valueOf(f, "brake") == "yes" ? ", with brake" : "");
}
std::optional<Document> makeServo(const PipingChoice& chosen) {
    const auto f = servoFields(chosen);
    const double kw = std::atof(valueOf(f, "power").c_str());
    const auto [s, j] = servoOf(kw);
    const bool brake = valueOf(f, "brake") == "yes";
    const double a = s->flange, half = a / 2.0;
    const double length = std::round(1.3 * a + 60.0 * kw / std::max(0.2, s->flange / 100.0)) + (brake ? 0.35 * a : 0.0);
    Document part(DocumentType::Part, servoName(chosen));
    barX(part, -0.5, s->e, s->d / 2.0);
    barX(part, -0.5, 3.0, s->spigot / 2.0);
    boxXYZ(part, -10.0, -half, -half, 0.0, half, half);
    boxXYZ(part, -10.0 - length, -0.42 * a, -0.42 * a, -9.5, 0.42 * a, 0.42 * a);
    barX(part, -10.0 - length - 0.25 * a, -10.0 - length + 0.5, 0.33 * a);  // the encoder's cover
    boxXYZ(part, -10.0 - 0.35 * a, 0.42 * a - 0.5, -0.15 * a, -10.0 - 0.05 * a, 0.42 * a + 0.22 * a, 0.15 * a);  // the connectors
    std::vector<std::pair<Point2, double>> holes;
    for (const double y : {-1.0, 1.0}) {
        for (const double z : {-1.0, 1.0}) holes.push_back({{y * s->holes / 2.0 / std::sqrt(2.0), z * s->holes / 2.0 / std::sqrt(2.0)}, s->hole / 2.0});
    }
    extrudeOn(part, frameAlong({0.0, 0, 0}, {0, 1, 0}, {0, 0, -1}), discs(holes), 10.5, true);
    const double mn = 9550.0 * kw / s->speed;
    finish(part, "steel", {{"Description", servoName(chosen)},
                           {"Rated torque", number(std::round(mn * 100.0) / 100.0) + " Nm"},
                           {"Peak torque", number(std::round(3.0 * mn * 100.0) / 100.0) + " Nm"},
                           {"Shaft", "D " + number(s->d) + " x " + number(s->e)},
                           {"Motion", "motor|servo|P=" + number(kw) + "|nN=" + number(s->speed) + "|n=" + number(s->speed) + "|Mmax=" +
                                          number(std::round(3.0 * mn * 100.0) / 100.0) + "|nmax=" + number(s->speed * 1.5) + "|J=" + number(j)}});
    Appearance look;
    look.color = 0xFF2B2B2B;
    part.setAppearance(look);
    return part;
}

struct JawSize {
    int size;
    double outer, hub, spider, tkn, nmax, maxBore;
};
const std::vector<JawSize>& jawSizes() {
    static const std::vector<JawSize> sizes = {{14, 30, 11, 13, 7.5, 19000, 16}, {19, 40, 25, 16, 10, 14000, 24},   {24, 55, 30, 18, 35, 10600, 28},
                                               {28, 65, 35, 20, 95, 8500, 38},    {38, 80, 45, 24, 190, 7100, 45}, {42, 95, 50, 26, 265, 6000, 55}};
    return sizes;
}
std::vector<PipingField> jawFields(const PipingChoice& chosen) {
    std::vector<PipingField> fields;
    std::vector<std::string> sizes;
    for (const JawSize& j : jawSizes()) sizes.push_back(std::to_string(j.size));
    PipingField size = choiceField("size", "Size", sizes);
    pick(size, chosen, "24");
    fields.push_back(size);
    PipingField d1 = numberField("bore1", "Bore 1", 4.0, 60.0, "mm");
    pick(d1, chosen, "14");
    fields.push_back(d1);
    PipingField d2 = numberField("bore2", "Bore 2", 4.0, 60.0, "mm");
    pick(d2, chosen, "16");
    fields.push_back(d2);
    return fields;
}
const JawSize& jawOf(int size) {
    for (const JawSize& j : jawSizes()) {
        if (j.size == size) return j;
    }
    return jawSizes()[2];
}
std::string jawName(const PipingChoice& chosen) {
    const auto f = jawFields(chosen);
    return "Jaw coupling " + valueOf(f, "size") + ", bores " + valueOf(f, "bore1") + " / " + valueOf(f, "bore2");
}
std::optional<Document> makeJaw(const PipingChoice& chosen) {
    const auto f = jawFields(chosen);
    const JawSize& j = jawOf(std::atoi(valueOf(f, "size").c_str()));
    const double b1 = std::min(j.maxBore, std::atof(valueOf(f, "bore1").c_str())), b2 = std::min(j.maxBore, std::atof(valueOf(f, "bore2").c_str()));
    Document part(DocumentType::Part, jawName(chosen));
    // The hubs either side of the spider; the spider (its jaws as a ring), the bores through.
    const double r = j.outer / 2.0, s = j.spider;
    barX(part, -s / 2.0 - j.hub, -s / 2.0 + 0.2, r);
    barX(part, s / 2.0 - 0.2, s / 2.0 + j.hub, r);
    barX(part, -s / 2.0, s / 2.0, 0.93 * r);
    extrudeOn(part, frameAlong({-s / 2.0 + 0.2, 0, 0}, {0, 1, 0}, {0, 0, -1}), discs({{{0, 0}, b1 / 2.0}}), j.hub + 0.2, true);
    extrudeOn(part, frameAlong({s / 2.0 + j.hub, 0, 0}, {0, 1, 0}, {0, 0, -1}), discs({{{0, 0}, b2 / 2.0}}), j.hub + 0.2, true);
    finish(part, "aluminium", {{"Description", jawName(chosen)},
                               {"Rated torque TKN", number(j.tkn) + " Nm (spider 92 Shore A)"},
                               {"Maximum speed", number(j.nmax) + " min-1"},
                               {"Motion", "coupling|jaw|eta=1|TKN=" + number(j.tkn) + "|nmax=" + number(j.nmax)}});
    return part;
}

struct PlanetarySize {
    int size;
    double d, e, t2n, n1max, spigot;
};
const std::vector<PlanetarySize>& planetarySizes() {
    static const std::vector<PlanetarySize> sizes = {{60, 16, 28, 40, 6000, 50}, {80, 22, 36, 110, 5000, 70}, {120, 32, 58, 280, 4500, 110}, {160, 40, 82, 700, 4000, 130}};
    return sizes;
}
std::vector<PipingField> planetaryFields(const PipingChoice& chosen) {
    std::vector<PipingField> fields;
    std::vector<std::string> sizes;
    for (const PlanetarySize& p : planetarySizes()) sizes.push_back(std::to_string(p.size));
    PipingField size = choiceField("size", "Size", sizes);
    pick(size, chosen, "80");
    fields.push_back(size);
    PipingField ratio = choiceField("ratio", "Ratio", {"3", "4", "5", "7", "10", "15", "20", "25", "35", "40", "50", "70", "100"});
    pick(ratio, chosen, "10");
    fields.push_back(ratio);
    return fields;
}
const PlanetarySize& planetaryOf(int size) {
    for (const PlanetarySize& p : planetarySizes()) {
        if (p.size == size) return p;
    }
    return planetarySizes()[1];
}
std::string planetaryName(const PipingChoice& chosen) {
    const auto f = planetaryFields(chosen);
    const int stages = std::atof(valueOf(f, "ratio").c_str()) > 10.0 ? 2 : 1;
    return "Planetary gearbox " + valueOf(f, "size") + ", i = " + valueOf(f, "ratio") + ", " + std::to_string(stages) + " stage" + (stages > 1 ? "s" : "");
}
std::optional<Document> makePlanetary(const PipingChoice& chosen) {
    const auto f = planetaryFields(chosen);
    const PlanetarySize& p = planetaryOf(std::atoi(valueOf(f, "size").c_str()));
    const double i = std::atof(valueOf(f, "ratio").c_str());
    const int stages = i > 10.0 ? 2 : 1;
    const double a = p.size, half = a / 2.0, body = a * (stages == 1 ? 0.95 : 1.3);
    Document part(DocumentType::Part, planetaryName(chosen));
    // The motor's adapter (square) from X = 0, the round body, the output flange (square), the shaft.
    boxXYZ(part, 0.0, -half, -half, 0.35 * a, half, half);
    barX(part, 0.35 * a - 0.5, 0.35 * a + body, 0.46 * a);
    boxXYZ(part, 0.35 * a + body - 0.5, -half, -half, 0.35 * a + body + 0.15 * a, half, half);
    const double out = 0.35 * a + body + 0.15 * a;
    barX(part, out - 0.5, out + 3.0, p.spigot / 2.0);
    barX(part, out + 2.5, out + 3.0 + p.e, p.d / 2.0);
    std::vector<std::pair<Point2, double>> holes;
    for (const double y : {-1.0, 1.0}) {
        for (const double z : {-1.0, 1.0}) holes.push_back({{y * 0.38 * a, z * 0.38 * a}, a < 100 ? 2.75 : 4.5});
    }
    extrudeOn(part, frameAlong({out - 0.15 * a, 0, 0}, {0, 1, 0}, {0, 0, -1}), discs(holes), 0.15 * a, true);
    const double eta = stages == 1 ? 0.97 : 0.94, t2n = p.t2n * (i >= 40.0 ? 0.8 : 1.0);
    finish(part, "steel", {{"Description", planetaryName(chosen)},
                           {"Rated output torque T2N", number(t2n) + " Nm"},
                           {"Maximum output torque T2B", number(1.8 * t2n) + " Nm"},
                           {"Backlash", std::string(stages == 1 ? "< 8" : "< 10") + " arcmin"},
                           {"Output shaft", "D " + number(p.d) + " x " + number(p.e)},
                           {"Motion", "gearbox|planetary|i=" + number(i) + "|eta=" + number(eta) + "|T2N=" + number(t2n) + "|T2B=" + number(1.8 * t2n) +
                                          "|n1max=" + number(p.n1max)},
                           {"Ratings", "typical of the size class: enter the maker's"}});
    return part;
}

// ---- Sensors: proximity sensors, position switches, photoelectric sensors, cylinder sensors,
// encoders. Each senses along +X, its face (an encoder: its flange) at X = 0, its body behind it; a
// "Sensor" property says what it senses, how far, with what hysteresis and delay. ----

struct ThreadedSize {
    int m;
    double pitch, length, nutFlats, nutThick;
    double snFlush, snNonFlush, fFlush;   // inductive
    double capFlush, capNonFlush;         // capacitive
};
const std::vector<ThreadedSize>& threadedSizes() {
    // Operating distances of the usual cylindrical sensors (EN 60947-5-2 Annex D sizes).
    static const std::vector<ThreadedSize> sizes = {
        {8, 1.0, 40, 13, 4, 1.5, 2.5, 1500, 0, 0},
        {12, 1.0, 45, 17, 4, 2.0, 4.0, 1000, 4, 8},
        {18, 1.0, 50, 24, 4, 5.0, 8.0, 500, 8, 12},
        {30, 1.5, 55, 36, 5, 10.0, 15.0, 300, 15, 25},
    };
    return sizes;
}
const ThreadedSize& threadedOf(int m) {
    for (const ThreadedSize& s : threadedSizes()) {
        if (s.m == m) return s;
    }
    return threadedSizes()[1];
}
const std::vector<std::string>& switchOutputs() {
    static const std::vector<std::string> outputs = {"PNP NO", "PNP NC", "NPN NO", "NPN NC"};
    return outputs;
}
std::vector<PipingField> proximityFields(bool capacitive, const PipingChoice& chosen) {
    std::vector<PipingField> fields;
    std::vector<std::string> sizes;
    for (const ThreadedSize& s : threadedSizes()) {
        if (!capacitive || s.capFlush > 0) sizes.push_back("M" + std::to_string(s.m));
    }
    PipingField size = choiceField("size", "Size", sizes);
    pick(size, chosen, capacitive ? "M18" : "M12");
    fields.push_back(size);
    PipingField mount = choiceField("mounting", "Mounting", {"flush", "non-flush"});
    pick(mount, chosen, "flush");
    fields.push_back(mount);
    PipingField out = choiceField("output", "Output", switchOutputs());
    pick(out, chosen, "PNP NO");
    fields.push_back(out);
    PipingField conn = choiceField("connection", "Connection", {"connector", "cable"});
    pick(conn, chosen, "connector");
    fields.push_back(conn);
    return fields;
}
std::string proximityName(bool capacitive, const PipingChoice& chosen) {
    const auto f = proximityFields(capacitive, chosen);
    const ThreadedSize& s = threadedOf(std::atoi(valueOf(f, "size").c_str() + 1));
    const bool flush = valueOf(f, "mounting") == "flush";
    const double sn = capacitive ? (flush ? s.capFlush : s.capNonFlush) : (flush ? s.snFlush : s.snNonFlush);
    return std::string(capacitive ? "Capacitive" : "Inductive") + " sensor " + valueOf(f, "size") + ", " + valueOf(f, "mounting") + ", Sn " + number(sn) +
           " mm, " + valueOf(f, "output");
}
// A hexagon of 'flats' across its flats, in a sketch's plane.
std::vector<Point2> hexagon(double flats) {
    std::vector<Point2> points;
    const double r = flats / std::sqrt(3.0);
    for (int k = 0; k < 6; ++k) {
        const double a = (30.0 + 60.0 * k) * kPi / 180.0;
        points.push_back({r * std::cos(a), r * std::sin(a)});
    }
    return points;
}
// Its thread from X = x0 back to X = x1 (x1 < x0), turned as a saw-tooth (a real thread's look).
void threadX(Document& part, double x0, double x1, double major, double pitch) {
    const double ro = major / 2.0, ri = ro - 0.6134 * pitch;
    std::vector<Point2> section{{0.0, x1}, {ri, x1}};
    for (double y = x1; y + pitch <= x0 + 1e-9; y += pitch) {
        section.push_back({ro, y + pitch / 2.0});
        section.push_back({ri, y + pitch});
    }
    section.push_back({ri, x0});
    section.push_back({0.0, x0});
    // Sketch y along X, x along Y.
    revolveOn(part, frameAlong({0, 0, 0}, {1, 0, 0}, {0, 1, 0}), outline(section), {0.0, 0.0}, {0.0, 1.0}, 360.0);
}
std::optional<Document> makeProximity(bool capacitive, const PipingChoice& chosen) {
    const auto f = proximityFields(capacitive, chosen);
    const ThreadedSize& s = threadedOf(std::atoi(valueOf(f, "size").c_str() + 1));
    const bool flush = valueOf(f, "mounting") == "flush", connector = valueOf(f, "connection") == "connector";
    Document part(DocumentType::Part, proximityName(capacitive, chosen));
    const double cap = flush ? 0.0 : std::round(0.2 * s.m + 1.0);
    const double l = s.length;
    // The sensing cap ahead of the thread (non-flush), the threaded sleeve, its back end.
    if (cap > 0.0) barX(part, -cap - 0.5, 0.0, 0.42 * s.m);
    threadX(part, -cap, -l, s.m, s.pitch);
    barX(part, -l - 4.0, -l + 0.5, 0.4 * s.m);
    if (connector) {
        const double r = s.m <= 8 ? 4.0 : 6.0;
        threadX(part, -l - 4.0, -l - 4.0 - (s.m <= 8 ? 8.0 : 10.0), 2.0 * r, s.m <= 8 ? 0.5 : 1.0);
    } else {
        barX(part, -l - 34.0, -l - 3.5, s.m <= 8 ? 2.0 : 2.6);
    }
    // Two nuts: the front one a quarter of the way in, the back one 5 mm behind it (a bracket between).
    const double front = -cap - 0.25 * l;
    for (const double x : {front - s.nutThick, front - 2.0 * s.nutThick - 5.0}) {
        extrudeOn(part, frameAlong({x, 0, 0}, {0, 1, 0}, {0, 0, -1}), outline(hexagon(s.nutFlats)), s.nutThick);
    }
    const double sn = capacitive ? (flush ? s.capFlush : s.capNonFlush) : (flush ? s.snFlush : s.snNonFlush);
    const double fHz = capacitive ? (s.m >= 30 ? 30.0 : 50.0) : s.fFlush * (flush ? 1.0 : 0.6);
    const double h = capacitive ? 0.15 : 0.1, t = capacitive ? 10.0 : std::round(500.0 / fHz * 10.0) / 10.0;
    const std::string kind = capacitive ? "capacitive" : "inductive";
    finish(part, "stainless",
           {{"Description", proximityName(capacitive, chosen)},
            {"Operating distance Sn", number(sn) + " mm" + (capacitive ? " (adjustable)" : "")},
            {"Assured operating distance Sa", number(std::round(0.81 * sn * 100.0) / 100.0) + " mm (steel Fe 360)"},
            {"Hysteresis", "< " + number(h * 100.0) + " % of Sr"},
            {"Switching frequency", number(fHz) + " Hz"},
            {"Supply", "10 - 30 V DC"},
            {"Output", valueOf(f, "output")},
            {"Connection", connector ? std::string(s.m <= 8 ? "M8" : "M12") + " connector, 3 pins" : "cable 2 m, 3 x 0.25 mm2"},
            {"Mounting", flush ? "flush in metal" : "non-flush: a free zone of 3 Sn round its face"},
            {"Sensor", kind + "|" + valueOf(f, "mounting") + "|" + valueOf(f, "output") + "|Sn=" + number(sn) + "|H=" + number(h) +
                           "|d=" + number(flush ? s.m : 0.84 * s.m) + "|f=" + number(fHz) + "|ton=" + number(t) + "|toff=" + number(t) +
                           "|nut=" + number(-front)}});
    return part;
}

struct LimitActuator {
    const char* id;
    double pre, over, diff;
};
const std::vector<LimitActuator>& limitActuators() {
    static const std::vector<LimitActuator> all = {{"plunger", 1.5, 5.0, 0.3}, {"roller plunger", 1.5, 5.0, 0.3}, {"roller lever", 4.0, 8.0, 1.0}};
    return all;
}
std::vector<PipingField> limitFields(const PipingChoice& chosen) {
    std::vector<PipingField> fields;
    PipingField act = choiceField("actuator", "Actuator", {"plunger", "roller plunger", "roller lever"});
    pick(act, chosen, "roller plunger");
    fields.push_back(act);
    PipingField contacts = choiceField("contacts", "Contacts", {"1 NO + 1 NC", "2 NC"});
    pick(contacts, chosen, "1 NO + 1 NC");
    fields.push_back(contacts);
    PipingField body = choiceField("body", "Body", {"metal", "plastic"});
    pick(body, chosen, "metal");
    fields.push_back(body);
    return fields;
}
std::string limitName(const PipingChoice& chosen) {
    const auto f = limitFields(chosen);
    return "Position switch EN 50041, " + valueOf(f, "actuator") + ", " + valueOf(f, "contacts") + ", " + valueOf(f, "body");
}
std::optional<Document> makeLimit(const PipingChoice& chosen) {
    const auto f = limitFields(chosen);
    const std::string a = valueOf(f, "actuator");
    LimitActuator act = limitActuators()[1];
    for (const LimitActuator& x : limitActuators()) {
        if (a == x.id) act = x;
    }
    Document part(DocumentType::Part, limitName(chosen));
    const double reach = a == "roller lever" ? 20.0 : 14.0;  // from its head to its actuator's tip
    const double head = -reach, body0 = head - 25.0, body1 = body0 - 72.0;
    // The body (40 x 31), its head, the cable gland at its back.
    boxXYZ(part, body1, -20.0, -15.5, body0, 20.0, 15.5);
    boxXYZ(part, body0 - 0.5, -15.0, -15.5, head, 15.0, 15.5);
    barX(part, body1 - 14.0, body1 + 0.5, 10.0);
    // Its mounting holes, 30 x 60, through it.
    std::vector<std::pair<Point2, double>> holes;
    for (const double x : {body0 - 6.0, body0 - 66.0}) {
        for (const double y : {-15.0, 15.0}) holes.push_back({{x, y}, 2.65});
    }
    extrudeOn(part, frameAlong({0, 0, 15.5}, {0, 1, 0}, {1, 0, 0}), discs(holes), 31.0, true);
    // The actuator, its tip at X = 0.
    const auto rollerZ = [&](double x, double y, double r, double w) {
        extrudeOn(part, frameAlong({0, 0, -w / 2.0}, {0, 1, 0}, {1, 0, 0}), discs({{{x, y}, r}}), w);
    };
    if (a == "plunger") {
        barX(part, head - 0.5, 0.0, 5.0);
    } else if (a == "roller plunger") {
        barX(part, head - 0.5, -10.0, 5.0);
        boxXYZ(part, -12.0, -4.0, -4.0, -6.0, 4.0, 4.0);
        rollerZ(-6.5, 0.0, 6.5, 5.0);
    } else {
        // A lever from a hub on the head out along +Y, its roller (D 18) at its end.
        barX(part, head - 0.5, head + 4.0, 6.0);
        boxXYZ(part, head + 2.0, -3.0, -2.0, -9.0, 32.0, 2.0);
        rollerZ(-9.0, 30.0, 9.0, 7.0);
    }
    const bool plastic = valueOf(f, "body") == "plastic";
    const std::string nc = valueOf(f, "contacts") == "2 NC" ? "contact NC" : "contact NO+NC";
    finish(part, plastic ? "nylon" : "aluminium",
           {{"Description", limitName(chosen)},
            {"Pretravel", number(act.pre) + " mm"},
            {"Overtravel", number(act.over) + " mm"},
            {"Differential travel", number(act.diff) + " mm"},
            {"Contacts", valueOf(f, "contacts") + ", positive opening (EN 60947-5-1 Annex K)"},
            {"Rating", "AC-15 230 V 4 A, DC-13 24 V 2 A"},
            {"Mounting holes", "4 x D 5.3, 30 x 60"},
            {"Sensor", "limit|" + a + "|" + nc + "|pre=" + number(act.pre) + "|over=" + number(act.over) + "|diff=" + number(act.diff) +
                           "|ton=2|toff=2|reach=" + number(reach)}});
    Appearance look;
    look.material = plastic ? "nylon" : "aluminium";
    look.color = plastic ? 0xFFE8B500 : 0xFF9EA4AB;
    part.setAppearance(look);
    return part;
}

struct OpticalType {
    const char* id;
    double range;
    int lenses;
};
const std::vector<OpticalType>& opticalTypes() {
    static const std::vector<OpticalType> all = {
        {"diffuse", 1000, 2}, {"background suppression", 200, 2}, {"retro-reflective", 4000, 1}, {"through-beam", 15000, 1}};
    return all;
}
std::vector<PipingField> opticalFields(const PipingChoice& chosen) {
    std::vector<PipingField> fields;
    PipingField type = choiceField("type", "Type", {"diffuse", "background suppression", "retro-reflective", "through-beam"});
    pick(type, chosen, "diffuse");
    fields.push_back(type);
    PipingField out = choiceField("output", "Output", switchOutputs());
    pick(out, chosen, "PNP NO");
    fields.push_back(out);
    PipingField conn = choiceField("connection", "Connection", {"connector", "cable"});
    pick(conn, chosen, "connector");
    fields.push_back(conn);
    return fields;
}
const OpticalType& opticalOf(const std::string& id) {
    for (const OpticalType& t : opticalTypes()) {
        if (id == t.id) return t;
    }
    return opticalTypes().front();
}
std::string opticalName(const PipingChoice& chosen) {
    const auto f = opticalFields(chosen);
    const OpticalType& t = opticalOf(valueOf(f, "type"));
    const std::string range = t.range >= 1000 ? number(t.range / 1000.0) + " m" : number(t.range) + " mm";
    return "Photoelectric sensor, " + valueOf(f, "type") + ", " + range + ", " + valueOf(f, "output");
}
std::optional<Document> makeOptical(const PipingChoice& chosen) {
    const auto f = opticalFields(chosen);
    const OpticalType& t = opticalOf(valueOf(f, "type"));
    Document part(DocumentType::Part, opticalName(chosen));
    // Its body 20 deep, 31 tall, 11 thick; the lenses on its front.
    boxXYZ(part, -20.0, -15.5, -5.5, -0.6, 15.5, 5.5);
    if (t.lenses == 2) {
        barX(part, -1.0, 0.0, 3.2, 6.5);
        barX(part, -1.0, 0.0, 3.2, -6.5);
    } else {
        barX(part, -1.0, 0.0, 4.0, 3.0);
    }
    // Two holes for M3 screws across it.
    extrudeOn(part, frameAlong({0, 0, 5.5}, {0, 1, 0}, {1, 0, 0}), discs({{{-10.0, 12.0}, 1.6}, {{-10.0, -12.0}, 1.6}}), 11.0, true);
    if (valueOf(f, "connection") == "connector") {
        barX(part, -32.0, -19.5, 4.0, -10.0);
    } else {
        barX(part, -50.0, -19.5, 2.0, -10.0);
    }
    finish(part, "abs",
           {{"Description", opticalName(chosen)},
            {"Sensing range", t.range >= 1000 ? number(t.range / 1000.0) + " m" : number(t.range) + " mm"},
            {"Light", "red LED 660 nm"},
            {"Response time", "0.5 ms"},
            {"Supply", "10 - 30 V DC"},
            {"Output", valueOf(f, "output") + ", light / dark on"},
            {"Connection", valueOf(f, "connection") == "connector" ? "M8 connector, 4 pins" : "cable 2 m"},
            {"Sensor", "optical|" + valueOf(f, "type") + "|" + valueOf(f, "output") + "|Sn=" + number(t.range) + "|H=0.1|d=6|f=1000|ton=0.5|toff=0.5"}});
    Appearance look;
    look.material = "abs";
    look.color = 0xFF2E3034;
    part.setAppearance(look);
    return part;
}

std::vector<PipingField> cylinderSensorFields(const PipingChoice& chosen) {
    std::vector<PipingField> fields;
    PipingField type = choiceField("type", "Type", {"electronic", "reed"});
    pick(type, chosen, "electronic");
    fields.push_back(type);
    PipingField slot = choiceField("slot", "Slot", {"T", "C"});
    pick(slot, chosen, "T");
    fields.push_back(slot);
    PipingField out = choiceField("output", "Output", {"PNP NO", "NPN NO", "2-wire NO"});
    pick(out, chosen, "PNP NO");
    fields.push_back(out);
    return fields;
}
std::string cylinderSensorName(const PipingChoice& chosen) {
    const auto f = cylinderSensorFields(chosen);
    return "Cylinder sensor, " + valueOf(f, "type") + ", " + valueOf(f, "slot") + "-slot, " + valueOf(f, "output");
}
// Its length along Y (the piston's travel), its face toward +X (the magnet), 30 long.
std::optional<Document> makeCylinderSensor(const PipingChoice& chosen) {
    const auto f = cylinderSensorFields(chosen);
    const bool reed = valueOf(f, "type") == "reed";
    const bool tSlot = valueOf(f, "slot") == "T";
    Document part(DocumentType::Part, cylinderSensorName(chosen));
    const double w = tSlot ? 4.5 : 3.2, h = tSlot ? 4.8 : 3.0;
    // Sketch x along -Z, y along Y: its section along X, drawn and pushed along Y.
    boxXYZ(part, -h, -15.0, -w / 2.0, 0.0, 15.0, w / 2.0);
    if (tSlot) boxXYZ(part, -h - 1.8, -14.0, -w / 2.0 - 1.5, -h + 0.1, 14.0, w / 2.0 + 1.5);
    // The cable out of its end.
    extrudeOn(part, frameAlong({-h / 2.0, -35.0, 0.0}, {1, 0, 0}, {0, 0, 1}), discs({{{0.0, 0.0}, 1.5}}), 20.5);
    const double zone = reed ? 10.0 : 7.0, hyst = reed ? 1.5 : 0.5, t = reed ? 1.0 : 0.1;
    finish(part, "nylon",
           {{"Description", cylinderSensorName(chosen)},
            {"Operating range", number(zone) + " mm of the piston's travel"},
            {"Hysteresis", number(hyst) + " mm"},
            {"Supply", reed ? "5 - 30 V AC/DC" : "10 - 30 V DC"},
            {"Output", valueOf(f, "output")},
            {"Connection", "cable 0.3 m with an M8 connector"},
            {"Sensor", "magnetic|" + valueOf(f, "type") + "|" + valueOf(f, "output") + "|Sn=3|H=" + number(hyst) + "|d=" + number(zone) +
                           "|f=" + std::string(reed ? "200" : "1000") + "|ton=" + number(t) + "|toff=" + number(t)}});
    Appearance look;
    look.material = "nylon";
    look.color = 0xFF2B2D31;
    part.setAppearance(look);
    return part;
}

std::vector<PipingField> encoderFields(const PipingChoice& chosen) {
    std::vector<PipingField> fields;
    PipingField type = choiceField("type", "Type", {"incremental", "absolute singleturn", "absolute multiturn"});
    pick(type, chosen, "incremental");
    fields.push_back(type);
    if (valueOf(fields, "type") == "incremental") {
        PipingField ppr = choiceField("ppr", "Pulses per revolution", {"100", "360", "500", "1000", "1024", "2048", "2500", "4096", "5000"});
        pick(ppr, chosen, "1024");
        fields.push_back(ppr);
        PipingField out = choiceField("output", "Output", {"HTL", "TTL (RS422)"});
        pick(out, chosen, "HTL");
        fields.push_back(out);
    } else {
        PipingField bits = choiceField("bits", "Bits per revolution", {"12", "13", "16"});
        pick(bits, chosen, "13");
        fields.push_back(bits);
        PipingField out = choiceField("output", "Output", {"SSI", "PROFINET", "EtherCAT"});
        pick(out, chosen, "SSI");
        fields.push_back(out);
    }
    PipingField flange = choiceField("flange", "Flange", {"clamping", "synchro"});
    pick(flange, chosen, "clamping");
    fields.push_back(flange);
    return fields;
}
std::string encoderName(const PipingChoice& chosen) {
    const auto f = encoderFields(chosen);
    const bool inc = valueOf(f, "type") == "incremental";
    return "Rotary encoder D 58, " + valueOf(f, "type") + ", " + (inc ? valueOf(f, "ppr") + " ppr" : valueOf(f, "bits") + " bit") + ", " +
           valueOf(f, "output") + ", " + valueOf(f, "flange") + " flange";
}
std::optional<Document> makeEncoder(const PipingChoice& chosen) {
    const auto f = encoderFields(chosen);
    const bool clamp = valueOf(f, "flange") == "clamping", inc = valueOf(f, "type") == "incremental";
    Document part(DocumentType::Part, encoderName(chosen));
    const double d = clamp ? 10.0 : 6.0, e = clamp ? 20.0 : 10.0, spigot = clamp ? 36.0 : 50.0;
    // Its housing (D 58), its flange, the spigot, the shaft out along +X; the connector out radially.
    barX(part, -42.0, -6.0, 29.0);
    barX(part, -6.5, -3.0, 29.0);
    barX(part, -3.5, 0.0, spigot / 2.0);
    barX(part, -0.5, e, d / 2.0);
    std::vector<std::pair<Point2, double>> holes;
    const double pitch = clamp ? 24.0 : 21.0, r = clamp ? 1.25 : 1.6;
    for (int k = 0; k < 3; ++k) {
        const double a = (90.0 + 120.0 * k) * kPi / 180.0;
        holes.push_back({{pitch * std::cos(a), pitch * std::sin(a)}, r});
    }
    extrudeOn(part, frameAlong({-3.0, 0, 0}, {0, 1, 0}, {0, 0, -1}), discs(holes), 6.0, true);
    extrudeOn(part, frameAlong({-24.0, 28.0, 0}, {1, 0, 0}, {0, 0, 1}), discs({{{0.0, 0.0}, 9.0}}), 18.0);
    const std::string kind = valueOf(f, "type");
    std::string sensor = "encoder|" + kind + "|" + valueOf(f, "output");
    if (inc) sensor += "|ppr=" + valueOf(f, "ppr") + "|fmax=" + std::string(valueOf(f, "output") == "HTL" ? "200" : "300") + "|nmax=6000";
    else sensor += "|bits=" + valueOf(f, "bits") + "|turns=" + std::string(kind == "absolute multiturn" ? "12" : "0") + "|nmax=6000";
    std::map<std::string, std::string> props{{"Description", encoderName(chosen)},
                                             {"Shaft", "D " + number(d) + " x " + number(e)},
                                             {"Maximum speed", "6000 min-1"},
                                             {"Supply", inc && valueOf(f, "output") == "TTL (RS422)" ? "5 V DC" : "10 - 30 V DC"},
                                             {"Output", valueOf(f, "output")},
                                             {"Connection", "M23 connector, radial"},
                                             {"Protection", "IP 65"},
                                             {"Sensor", sensor}};
    if (inc) props["Resolution"] = valueOf(f, "ppr") + " pulses, x4 = " + std::to_string(4 * std::atoi(valueOf(f, "ppr").c_str())) + " counts per revolution";
    else props["Resolution"] = valueOf(f, "bits") + " bit per revolution" + (kind == "absolute multiturn" ? ", 12 bit revolutions" : "");
    finish(part, "aluminium", props);
    return part;
}

std::vector<PipingField> dinRailFields(const PipingChoice& chosen) {
    std::vector<PipingField> fields;
    PipingField rail = choiceField("rail", "Rail", {"ts35x7.5", "ts35x15"});
    pick(rail, chosen, "ts35x7.5");
    fields.push_back(rail);
    PipingField length = numberField("length", "Length", 20.0, 2000.0, "mm");
    pick(length, chosen, "500");
    fields.push_back(length);
    return fields;
}
std::string dinRailName(const PipingChoice& chosen) {
    const auto f = dinRailFields(chosen);
    return std::string(valueOf(f, "rail") == "ts35x15" ? "DIN rail TS 35 x 15" : "DIN rail TS 35 x 7.5") + " (EN 60715), slotted, L = " +
           valueOf(f, "length");
}
// Along X from 0, its middle on Y = 0, its back on Z = 0.
std::optional<Document> makeDinRail(const PipingChoice& chosen) {
    const auto f = dinRailFields(chosen);
    const double l = std::atof(valueOf(f, "length").c_str());
    const double tall = valueOf(f, "rail") == "ts35x15" ? 15.0 : 7.5, t = 1.0;
    Document part(DocumentType::Part, dinRailName(chosen));
    // Its section: the hat, the flanges out at its top. Sketch x is Z, y is Y; drawn at X = l, made back to 0.
    const SketchFrame end = frameAlong({l, 0, 0}, {0, 1, 0}, {0, 0, 1});
    extrudeOn(part, end,
              outline({{0, -13.5}, {0, 13.5}, {tall - t, 13.5}, {tall - t, 17.5}, {tall, 17.5}, {tall, 13.5 - t}, {t, 13.5 - t}, {t, -13.5 + t},
                       {tall, -13.5 + t}, {tall, -17.5}, {tall - t, -17.5}, {tall - t, -13.5}}),
              l);
    finish(part, "steel", {{"Description", dinRailName(chosen)}, {"Panel", "rail"}, {"Rail top", number(tall)}});
    return part;
}

std::vector<PipingField> wireDuctFields(const PipingChoice& chosen) {
    std::vector<PipingField> fields;
    PipingField width = choiceField("width", "Width", {"25", "40", "60", "80", "100"});
    width.unit = "mm";
    pick(width, chosen, "60");
    fields.push_back(width);
    PipingField height = choiceField("height", "Height", {"40", "60", "80", "100"});
    height.unit = "mm";
    pick(height, chosen, "60");
    fields.push_back(height);
    PipingField length = numberField("length", "Length", 20.0, 2000.0, "mm");
    pick(length, chosen, "500");
    fields.push_back(length);
    return fields;
}
std::string wireDuctName(const PipingChoice& chosen) {
    const auto f = wireDuctFields(chosen);
    return "Slotted wiring duct " + valueOf(f, "width") + "x" + valueOf(f, "height") + " with cover, L = " + valueOf(f, "length");
}
// Along X from 0, its middle on Y = 0, its back on Z = 0, open (its cover on) out along Z.
std::optional<Document> makeWireDuct(const PipingChoice& chosen) {
    const auto f = wireDuctFields(chosen);
    const double w = std::atof(valueOf(f, "width").c_str()), h = std::atof(valueOf(f, "height").c_str()),
                 l = std::atof(valueOf(f, "length").c_str()), t = 1.8;
    Document part(DocumentType::Part, wireDuctName(chosen));
    const SketchFrame end = frameAlong({l, 0, 0}, {0, 1, 0}, {0, 0, 1});
    extrudeOn(part, end,
              outline({{0, -w / 2.0}, {0, w / 2.0}, {h - 2.0, w / 2.0}, {h - 2.0, w / 2.0 - t}, {t, w / 2.0 - t}, {t, -w / 2.0 + t},
                       {h - 2.0, -w / 2.0 + t}, {h - 2.0, -w / 2.0}}),
              l);
    extrudeOn(part, end, outline({{h - 2.5, -w / 2.0 - 0.5}, {h, -w / 2.0 - 0.5}, {h, w / 2.0 + 0.5}, {h - 2.5, w / 2.0 + 0.5}}), l);
    finish(part, "pvc", {{"Description", wireDuctName(chosen)}, {"Panel", "duct"}});
    Appearance look;
    look.material = "pvc";
    look.color = 0xFF9EA3A8;  // grey RAL 7030
    part.setAppearance(look);
    return part;
}

std::vector<PipingField> panelDeviceFields(const PipingChoice& chosen) {
    std::vector<PipingField> fields;
    std::vector<std::string> ids;
    for (const PanelDeviceType& t : panelDeviceTypes()) ids.push_back(t.id);
    PipingField device = choiceField("device", "Device", ids);
    pick(device, chosen, "mcb_1p");
    fields.push_back(device);
    if (device.value == "inovaea") {
        PipingField product = choiceField("product", "Product", {"inoCORE", "inoNODE", "inoMOTION", "inoLED", "inoSWITCH", "inoNET", "inoCAM"});
        pick(product, chosen, "inoCORE");
        fields.push_back(product);
    }
    if (device.value == "plc" || device.value == "inovaea" || device.value == "module" || device.value == "psu") {
        PipingField modules = numberField("modules", "Width in modules (17.5 mm)", 1.0, 24.0, "TE");
        pick(modules, chosen, number(findPanelDevice(device.value)->width / 17.5));
        fields.push_back(modules);
    }
    return fields;
}
double panelDeviceWidth(const std::vector<PipingField>& f) {
    const PanelDeviceType* t = findPanelDevice(valueOf(f, "device"));
    const std::string modules = valueOf(f, "modules");
    if (!modules.empty()) return std::max(1.0, std::atof(modules.c_str())) * 17.5;
    return t != nullptr ? t->width : 17.5;
}
std::string panelDeviceName(const PipingChoice& chosen) {
    const auto f = panelDeviceFields(chosen);
    const PanelDeviceType* t = findPanelDevice(valueOf(f, "device"));
    std::string name = t != nullptr ? t->name : "Modular device";
    if (valueOf(f, "device") == "inovaea") name = valueOf(f, "product") + " module";
    const double width = panelDeviceWidth(f);
    const double te = width / 17.5;
    if (t != nullptr && (t->modular || !valueOf(f, "modules").empty()) && std::fabs(te - std::round(te)) < 1e-6) {
        return name + " (" + number(te) + " TE)";
    }
    return name + " (" + number(width) + " mm)";
}
// On a rail along X from 0 to its width, its middle on Y = 0, its back on Z = 0 (the rail's top).
std::optional<Document> makePanelDevice(const PipingChoice& chosen) {
    const auto f = panelDeviceFields(chosen);
    const PanelDeviceType* t = findPanelDevice(valueOf(f, "device"));
    if (t == nullptr) return std::nullopt;
    const double w = panelDeviceWidth(f) - 0.4, h = t->height, d = t->depth;
    Document part(DocumentType::Part, panelDeviceName(chosen));
    const SketchFrame side = frameAlong({w + 0.2, 0, 0}, {0, 1, 0}, {0, 0, 1});
    if (t->modular) {
        // DIN 43880: the body, the 45 mm front standing out.
        const double step = d * 0.63;
        extrudeOn(part, side,
                  outline({{0, -h / 2.0}, {step, -h / 2.0}, {step, -22.5}, {d, -22.5}, {d, 22.5}, {step, 22.5}, {step, h / 2.0}, {0, h / 2.0}}), w);
    } else {
        extrudeOn(part, side, outline({{0, -h / 2.0}, {d, -h / 2.0}, {d, h / 2.0}, {0, h / 2.0}}), w);
    }
    // Its handle or its label.
    const std::string id = t->id;
    if (id.rfind("mcb", 0) == 0 || id.rfind("rcd", 0) == 0 || id == "rcbo" || id.rfind("switch", 0) == 0) {
        extrudeOn(part, frameAlong({w + 0.2 - 2.0, 0, d - 0.5}, {0, 1, 0}, {0, 0, 1}), outline({{0, -4}, {9, -4}, {9, 4}, {0, 4}}), w - 4.0 > 2.0 ? w - 4.0 : 2.0);
    } else if (id == "contactor" || id == "motor_cb") {
        extrudeOn(part, frameAlong({w + 0.2 - 6.0, 0, d - 0.5}, {0, 1, 0}, {0, 0, 1}), outline({{0, -12}, {5, -12}, {5, 12}, {0, 12}}), w - 12.0);
    }
    std::map<std::string, std::string> properties = {{"Description", panelDeviceName(chosen)}, {"Panel", "device"},
                                                     {"Device", id}, {"Width", number(panelDeviceWidth(f))}};
    if (id == "inovaea") properties["Product"] = valueOf(f, "product");
    finish(part, "plastic", properties);
    Appearance look;
    look.material = "plastic";
    look.color = t->colour;
    part.setAppearance(look);
    return part;
}

}  // namespace

double panelDeviceWidth(const PipingChoice& device) { return panelDeviceWidth(panelDeviceFields(device)); }

namespace {

// A hanger: a band round a round duct on a rod, a rectangular one on a strut and two rods.
std::vector<PipingField> ductHangerFields(const PipingChoice& chosen) {
    std::vector<PipingField> fields;
    ductSizeFields(fields, chosen);
    PipingField rod = numberField("rod", "Rods to the ceiling", 50.0, 6000.0, "mm");
    pick(rod, chosen, "500");
    fields.push_back(rod);
    return fields;
}
std::string ductHangerName(const PipingChoice& chosen) {
    const auto f = ductHangerFields(chosen);
    const DuctSize s = ductSizeOf(f);
    return std::string(s.round ? "Duct band hanger " : "Duct trapeze hanger ") + s.name() + " - M8 x " + valueOf(f, "rod");
}
std::optional<Document> makeDuctHanger(const PipingChoice& chosen) {
    const auto f = ductHangerFields(chosen);
    const DuctSize s = ductSizeOf(f);
    const double rod = std::atof(valueOf(f, "rod").c_str());
    Document part(DocumentType::Part, ductHangerName(chosen));
    const double top = s.tall() / 2.0 + s.t;
    if (s.round) {
        extrudeOn(part, ductSection(-12.5), discs({{{0.0, 0.0}, s.d / 2.0 + s.t + 2.0}, {{0.0, 0.0}, s.d / 2.0 + s.t}}), 25.0);
        extrudeOn(part, frameAlong({-12.5, top, -10.0}, {0, 1, 0}, {1, 0, 0}), outline({{0.0, 0.0}, {25.0, 0.0}, {25.0, 30.0}, {0.0, 30.0}}), 20.0);
        extrudeOn(part, frameAt({0, top + 29.0, 0}, {0, 1, 0}), discs({{{0.0, 0.0}, 4.0}}), rod - 29.0);
        extrudeOn(part, frameAlong({-25.0, top + rod, -25.0}, {0, 1, 0}, {1, 0, 0}), outline({{0.0, 0.0}, {50.0, 0.0}, {50.0, 5.0}, {0.0, 5.0}}), 50.0);
    } else {
        const double a = s.w / 2.0 + s.t, below = -s.h / 2.0 - s.t;
        // The strut (41 x 21) under it across, the rods up from its ends past the duct's sides.
        extrudeOn(part, frameAlong({-20.5, below - 21.0, -a - 60.0}, {0, 1, 0}, {1, 0, 0}), outline({{0.0, 0.0}, {41.0, 0.0}, {41.0, 21.0}, {0.0, 21.0}}),
                  2.0 * a + 120.0);
        for (const double side : {-1.0, 1.0}) {
            extrudeOn(part, frameAt({0, below - 25.0, side * (a + 30.0)}, {0, 1, 0}), discs({{{0.0, 0.0}, 4.0}}), rod + top - below + 25.0);
            extrudeOn(part, frameAlong({-25.0, top + rod, side * (a + 30.0) - 25.0}, {0, 1, 0}, {1, 0, 0}),
                      outline({{0.0, 0.0}, {50.0, 0.0}, {50.0, 5.0}, {0.0, 5.0}}), 50.0);
        }
    }
    finish(part, "steel", {{"Description", ductHangerName(chosen)}});
    return part;
}

// --- Steel access (EN ISO 14122): platforms, stairs, fixed ladders and guard rails.

double num(const std::string& text) { return std::atof(text.c_str()); }
std::string joinedChecks(PipingKind kind, const PipingChoice& chosen) {
    std::string text;
    for (const std::string& line : accessChecks(kind, chosen)) text += (text.empty() ? "" : "; ") + line;
    return text;
}

struct Upn {
    double h, b, tw, tf;
};
std::optional<Upn> upnOf(const std::string& name) {
    static const std::map<std::string, Upn> table = {{"100", {100, 50, 6.0, 8.5}},  {"120", {120, 55, 7.0, 9.0}},
                                                     {"140", {140, 60, 7.0, 10.0}}, {"160", {160, 65, 7.5, 10.5}},
                                                     {"180", {180, 70, 8.0, 11.0}}, {"200", {200, 75, 8.5, 11.5}}};
    const auto it = table.find(name);
    if (it == table.end()) return std::nullopt;
    return it->second;
}
std::vector<std::string> upnSizes() { return {"100", "120", "140", "160", "180", "200"}; }

// Several closed outlines in one sketch: one feature for many bars.
Sketch outlines(const std::vector<std::vector<Point2>>& loops) {
    Sketch sketch;
    for (const auto& loop : loops) {
        const Sketch one = outline(loop);
        sketch.lines.insert(sketch.lines.end(), one.lines.begin(), one.lines.end());
    }
    return sketch;
}
std::vector<Point2> rectangle(double x0, double y0, double x1, double y1) { return {{x0, y0}, {x1, y0}, {x1, y1}, {x0, y1}}; }

// An axis-aligned block from 'low' of 'size'.
void block(Document& part, const Vec3& low, const Vec3& size) {
    extrudeOn(part, frameAlong(low, {0, 1, 0}, {1, 0, 0}), outline(rectangle(0.0, 0.0, size[0], size[1])), size[2]);
}
// A round bar (a tube's outline) between two points.
void rod(Document& part, const Vec3& a, const Vec3& b, double radius) {
    const Vec3 d = sub(b, a);
    const double length = std::sqrt(dot(d, d));
    if (length < 1e-6) return;
    extrudeOn(part, frameAt(a, scaled(d, 1.0 / length)), discs({{{0.0, 0.0}, radius}}), length);
}
// A member of section 'section' (drawn with x toward 'across', y toward 'up') along 'dir' from 'start'.
void member(Document& part, const Vec3& start, const Vec3& dir, double length, const Vec3& across, const Vec3& up,
            const std::vector<Point2>& section) {
    SketchFrame frame = frameAlong(start, up, across);  // its normal is across x up
    if (dot(frame.normal, dir) < 0.0) frame.origin = add(start, dir, length);
    extrudeOn(part, frame, outline(section), length);
}
// A channel's section, its web on x = 0, its flanges toward +x, its top at y = 0.
std::vector<Point2> upnSection(const Upn& u) {
    return {{0.0, -u.h}, {u.b, -u.h}, {u.b, -u.h + u.tf}, {u.tw, -u.h + u.tf}, {u.tw, -u.tf}, {u.b, -u.tf}, {u.b, 0.0}, {0.0, 0.0}};
}

// A hollow square tube's section.
Sketch hollowSquare(double a, double t) {
    return outlines({rectangle(-a / 2.0, -a / 2.0, a / 2.0, a / 2.0), rectangle(-a / 2.0 + t, -a / 2.0 + t, a / 2.0 - t, a / 2.0 - t)});
}
// A guard rail (EN ISO 14122-3) whose posts (50 x 50 x 3) stand on the line from 'from' along 'dir'
// (level or sloped), reaching 'below' under it into what carries them: posts 1.5 m apart at most,
// the handrail (Ø 42.4) 'height' above the line, a knee rail (Ø 33.7) halfway, on level ones a toe
// board (100 x 5, 10 above the floor) inside the posts. 'endPosts' leaves out a post that another
// rail already has at that corner. The rails stop inside the end posts so that two rails meeting at a
// corner never cut each other.
void guardRail(Document& part, const Vec3& from, const Vec3& dir, double length, double height, bool toeBoard, const Vec3& out,
               double below = 30.0, std::pair<bool, bool> endPosts = {true, true}) {
    const int bays = std::max(1, static_cast<int>(std::ceil(length / 1500.0 - 1e-9)));
    const Vec3 up{0, 1, 0};
    const Vec3 across = unitOf(cross(up, out));
    for (int i = 0; i <= bays; ++i) {
        if ((i == 0 && !endPosts.first) || (i == bays && !endPosts.second)) continue;
        const Vec3 foot = add(add(from, dir, length * i / bays), up, -below);
        SketchFrame frame = frameAt(foot, up);
        frame.x = across;
        frame.y = cross(up, across);
        extrudeOn(part, frame, hollowSquare(50.0, 3.0), height + below);
    }
    const Vec3 a = add(from, dir, 24.0), b = add(from, dir, length - 24.0);
    rod(part, add(a, up, height - 21.2), add(b, up, height - 21.2), 21.2);
    rod(part, add(a, up, height / 2.0 + 50.0), add(b, up, height / 2.0 + 50.0), 16.85);
    if (toeBoard) {
        const Vec3 start = add(add(from, dir, 24.0), out, -24.0);
        member(part, add(start, up, 10.0), dir, length - 48.0, scaled(out, -1.0), up, rectangle(0.0, 0.0, 5.0, 100.0));
    }
}

std::vector<PipingField> accessFinish(const PipingChoice& chosen) {
    PipingField finish = choiceField("finish", "Finish", {"hdg", "painted"});
    pick(finish, chosen, "hdg");
    return {finish};
}
std::string accessFinishName(const std::string& v) { return v == "painted" ? "painted" : "HDG"; }
PipingField yesNo(const std::string& id, const std::string& label, const PipingChoice& chosen, const std::string& fallback) {
    PipingField f = choiceField(id, label, {"yes", "no"});
    pick(f, chosen, fallback);
    return f;
}

// Platform: its walking surface at y = 0 from (0, 0, 0) to (length, 0, width).
std::vector<PipingField> platformFields(const PipingChoice& chosen) {
    std::vector<PipingField> fields;
    PipingField length = numberField("length", "Length", 500.0, 12000.0, "mm");
    pick(length, chosen, "3000");
    fields.push_back(length);
    PipingField width = numberField("width", "Width", 500.0, 4000.0, "mm");
    pick(width, chosen, "1000");
    fields.push_back(width);
    PipingField floor = choiceField("floor", "Floor", {"grating", "chequer"});
    pick(floor, chosen, "grating");
    fields.push_back(floor);
    PipingField frame = choiceField("frame", "Frame UPN", upnSizes());
    pick(frame, chosen, "140");
    fields.push_back(frame);
    PipingField legs = numberField("legs", "Legs to the floor", 0.0, 10000.0, "mm");
    pick(legs, chosen, "2500");
    fields.push_back(legs);
    fields.push_back(yesNo("railFront", "Guard rail in front", chosen, "yes"));
    fields.push_back(yesNo("railBack", "Guard rail at the back", chosen, "no"));
    fields.push_back(yesNo("railLeft", "Guard rail on the left", chosen, "yes"));
    fields.push_back(yesNo("railRight", "Guard rail on the right", chosen, "yes"));
    // The way up: a stair or a fixed ladder to one side, the rail opened there.
    PipingField access = choiceField("access", "Way up", {"none", "stair", "ladder"});
    pick(access, chosen, "none");
    fields.push_back(access);
    if (access.value != "none") {
        PipingField side = choiceField("accessSide", "On the side", {"front", "back", "left", "right"});
        pick(side, chosen, "front");
        fields.push_back(side);
        if (access.value == "stair") {
            PipingField w = choiceField("stairWidth", "Stair width", {"600", "700", "800", "900", "1000", "1200"});
            pick(w, chosen, "800");
            fields.push_back(w);
            PipingField landing = choiceField("stairLanding", "Stair landings", {"auto", "straight", "return"});
            pick(landing, chosen, "auto");
            fields.push_back(landing);
        }
        const double along = std::atof(valueOf(fields, side.value == "front" || side.value == "back" ? "length" : "width").c_str());
        const double opening = access.value == "stair" ? std::atof(valueOf(fields, "stairWidth").c_str()) + 100.0 : 700.0;
        PipingField at = numberField("accessAt", "Opening from the side's start", 50.0, std::max(50.0, along - opening - 50.0), "mm");
        pick(at, chosen, number(std::max(50.0, std::round((along - opening) / 2.0))));
        fields.push_back(at);
        if (access.value == "ladder") fields.push_back(yesNo("gate", "Self-closing gate", chosen, "yes"));
    }
    for (const PipingField& f : accessFinish(chosen)) fields.push_back(f);
    return fields;
}
// Where a platform's way up leaves it: the side's start, along it, out of it (its walking
// surface at y = 0); where the opening is along it and how wide.
struct PlatformOpening {
    bool any = false;
    std::string side, access;
    Vec3 start{}, along{}, out{};
    double at = 0.0, width = 0.0, height = 0.0;
};
PlatformOpening platformOpening(const std::vector<PipingField>& f) {
    PlatformOpening o;
    o.access = valueOf(f, "access");
    if (o.access.empty() || o.access == "none") return o;
    o.any = true;
    o.side = valueOf(f, "accessSide");
    const double L = std::atof(valueOf(f, "length").c_str()), W = std::atof(valueOf(f, "width").c_str());
    if (o.side == "front") o.start = {0, 0, W}, o.along = {1, 0, 0}, o.out = {0, 0, 1};
    else if (o.side == "back") o.start = {0, 0, 0}, o.along = {1, 0, 0}, o.out = {0, 0, -1};
    else if (o.side == "left") o.start = {0, 0, 0}, o.along = {0, 0, 1}, o.out = {-1, 0, 0};
    else o.start = {L, 0, 0}, o.along = {0, 0, 1}, o.out = {1, 0, 0};
    o.at = std::atof(valueOf(f, "accessAt").c_str());
    o.width = o.access == "stair" ? std::atof(valueOf(f, "stairWidth").c_str()) + 100.0 : 700.0;
    o.height = std::atof(valueOf(f, "legs").c_str());
    return o;
}
std::string platformName(const PipingChoice& chosen) {
    const auto f = platformFields(chosen);
    const std::string access = valueOf(f, "access");
    return "Platform " + valueOf(f, "length") + " x " + valueOf(f, "width") + (valueOf(f, "floor") == "chequer" ? " chequer plate" : " grating") +
           " - UPN " + valueOf(f, "frame") + (access == "stair" ? " - for a stair" : access == "ladder" ? " - for a ladder" : "") + " - " +
           accessFinishName(valueOf(f, "finish"));
}
std::optional<Document> makePlatform(const PipingChoice& chosen) {
    const auto f = platformFields(chosen);
    const double L = num(valueOf(f, "length")), W = num(valueOf(f, "width")), legs = num(valueOf(f, "legs"));
    const Upn u = *upnOf(valueOf(f, "frame"));
    Document part(DocumentType::Part, platformName(chosen));
    // The frame: four channels, their webs outward, flush with the floor.
    member(part, {0, 0, 0}, {1, 0, 0}, L, {0, 0, 1}, {0, 1, 0}, upnSection(u));
    member(part, {0, 0, W}, {1, 0, 0}, L, {0, 0, -1}, {0, 1, 0}, upnSection(u));
    member(part, {0, 0, u.tw}, {0, 0, 1}, W - 2.0 * u.tw, {1, 0, 0}, {0, 1, 0}, upnSection(u));
    member(part, {L, 0, u.tw}, {0, 0, 1}, W - 2.0 * u.tw, {-1, 0, 0}, {0, 1, 0}, upnSection(u));
    // Cross channels every 1.5 m at most under the floor.
    const int fields = std::max(1, static_cast<int>(std::ceil((L - 2.0 * u.b) / 1500.0 - 1e-9)));
    for (int i = 1; i < fields; ++i) {
        const double x = L * i / fields;
        member(part, {x - u.tw / 2.0, -29.0, u.tw}, {0, 0, 1}, W - 2.0 * u.tw, {1, 0, 0}, {0, 1, 0},
               rectangle(0.0, -u.h + 29.0, u.tw, 0.0));
    }
    // A millimetre into the channels' webs, so the floor is one piece with the frame.
    const double x0 = u.tw - 1.0, x1 = L - u.tw + 1.0, z0 = u.tw - 1.0, z1 = W - u.tw + 1.0;
    if (valueOf(f, "floor") == "chequer") {
        block(part, {x0, -6.0, z0}, {x1 - x0, 6.0, z1 - z0});
    } else {
        // Press-locked grating 34 x 38: bearing bars 30 x 3 across, cross bars 10 x 2 along.
        std::vector<std::vector<Point2>> bars;
        for (double x = x0 + 11.0; x + 3.0 < x1 - 1.0; x += 34.0) bars.push_back(rectangle(x, -30.0, x + 3.0, 0.0));
        extrudeOn(part, frameAlong({0, 0, z0}, {0, 1, 0}, {1, 0, 0}), outlines(bars), z1 - z0);
        // (Its cross bars are left out: crossing every bearing bar they made the part slow to build.)
    }
    if (legs > 1.0) {
        const int spans = std::max(1, static_cast<int>(std::ceil(L / 3000.0 - 1e-9)));
        for (int i = 0; i <= spans; ++i) {
            const double x = std::clamp(L * i / spans, 50.0, L - 50.0);  // under the channels' corners
            for (const double z : {50.0, W - 50.0}) {
                // 100 x 100 x 4 tubes under the frame's corners and every 3 m, on base plates.
                SketchFrame frame = frameAt({x, -legs + 5.0, z}, {0, 1, 0});
                frame.x = {1, 0, 0};
                frame.y = {0, 0, -1};
                extrudeOn(part, frame, hollowSquare(100.0, 4.0), legs - u.h);
                block(part, {x - 100.0, -legs, z - 100.0}, {200.0, 15.0, 200.0});
            }
        }
    }
    // The rails' posts 25 in from the edges; a corner's post belongs to the front or the back rail.
    // The side with the way up has its rail opened there (a ladder's opening closed by a gate).
    const bool front = valueOf(f, "railFront") == "yes", back = valueOf(f, "railBack") == "yes";
    const PlatformOpening opening = platformOpening(f);
    const auto rail = [&](const std::string& side, const Vec3& from, const Vec3& dir, double length, const Vec3& out,
                          std::pair<bool, bool> ends) {
        if (!opening.any || opening.side != side) {
            guardRail(part, from, dir, length, 1100.0, true, out, 30.0, ends);
            return;
        }
        // From 'from' (25 in from the side's start) to the opening, and on from its far side.
        const double a = opening.at - 25.0, b = opening.at + opening.width - 25.0;
        if (a > 100.0) guardRail(part, from, dir, a, 1100.0, true, out, 30.0, {ends.first, true});
        if (length - b > 100.0) guardRail(part, add(from, dir, b), dir, length - b, 1100.0, true, out, 30.0, {true, ends.second});
        if (opening.access == "ladder" && valueOf(f, "gate") == "yes") {
            // A self-closing gate hung on the opening's first post, its two bars across.
            for (const double y : {600.0, 1050.0}) {
                rod(part, add(add(from, dir, a + 24.0), {0, 1, 0}, y), add(add(from, dir, b - 30.0), {0, 1, 0}, y), 16.85);
            }
            rod(part, add(add(from, dir, b - 46.0), {0, 1, 0}, 584.0), add(add(from, dir, b - 46.0), {0, 1, 0}, 1066.0), 16.85);
        }
    };
    if (front) rail("front", {25, 0, W - 25}, {1, 0, 0}, L - 50.0, {0, 0, 1}, {true, true});
    if (back) rail("back", {25, 0, 25}, {1, 0, 0}, L - 50.0, {0, 0, -1}, {true, true});
    if (valueOf(f, "railLeft") == "yes") rail("left", {25, 0, 25}, {0, 0, 1}, W - 50.0, {-1, 0, 0}, {!back, !front});
    if (valueOf(f, "railRight") == "yes") rail("right", {L - 25, 0, 25}, {0, 0, 1}, W - 50.0, {1, 0, 0}, {!back, !front});
    finish(part, "steel", {{"Description", platformName(chosen)}, {"EN ISO 14122", joinedChecks(PipingKind::AccessPlatform, chosen)}});
    return part;
}

// Stair: the first riser at x = 0 on the floor (y = 0), climbing +X to the landing at 'height'; its
// treads from z = 0 to z = width.
struct StairSteps {
    int risers = 0;
    double rise = 0.0, going = 0.0, angle = 0.0, run = 0.0;
};
StairSteps stairSteps(double height, double angle) {
    // The step rule of EN ISO 14122-3: 600 <= g + 2h <= 660, aimed at 630.
    const double t = std::tan(angle * kDeg);
    const double ideal = 630.0 * t / (1.0 + 2.0 * t);
    StairSteps s;
    s.risers = std::max(2, static_cast<int>(std::lround(height / ideal)));
    s.rise = height / s.risers;
    s.going = 630.0 - 2.0 * s.rise;
    s.angle = std::atan(s.rise / s.going) / kDeg;
    s.run = s.going * (s.risers - 1);
    return s;
}
std::vector<PipingField> stairFields(const PipingChoice& chosen) {
    std::vector<PipingField> fields;
    PipingField height = numberField("height", "Height to climb", 300.0, 12000.0, "mm");
    pick(height, chosen, "3000");
    fields.push_back(height);
    PipingField width = choiceField("width", "Clear width", {"600", "700", "800", "900", "1000", "1200"});
    pick(width, chosen, "800");
    fields.push_back(width);
    PipingField angle = numberField("angle", "Pitch", 30.0, 45.0, "°");
    pick(angle, chosen, "38");
    fields.push_back(angle);
    // Landings: a flight climbs 3 m at most (EN ISO 14122-3); straight on, or turning back (dog-leg).
    PipingField landing = choiceField("landing", "Landings", {"auto", "straight", "return", "none"});
    pick(landing, chosen, "auto");
    fields.push_back(landing);
    PipingField stringer = choiceField("stringer", "Stringer UPN", upnSizes());
    pick(stringer, chosen, "180");
    fields.push_back(stringer);
    PipingField rails = choiceField("rails", "Handrails", {"both", "left", "right", "none"});
    pick(rails, chosen, "both");
    fields.push_back(rails);
    for (const PipingField& f : accessFinish(chosen)) fields.push_back(f);
    return fields;
}

// A stair's flights and landings: the first from (0, 0, 0) climbing +X, a straight one's going on
// along X past each landing, a return one's turning back beside the one before (200 apart).
struct StairFlight {
    double x0 = 0.0, y0 = 0.0, z0 = 0.0;
    int dir = 1;
    int risers = 0;
};
struct StairPlan {
    StairSteps steps;
    double width = 0.0, gap = 200.0, landingLength = 0.0;
    bool turns = false;
    std::vector<StairFlight> flights;
    struct Landing {
        double x0, x1, z0, z1, y;
        int dirBefore;  // the flight arriving: its far end is past that one's top
    };
    std::vector<Landing> landings;
    double topX = 0.0, topZ = 0.0;  // where the last flight arrives (its middle), and which way
    int topDir = 1;
};
StairPlan stairPlan(const std::vector<PipingField>& f) {
    StairPlan p;
    const double H = num(valueOf(f, "height"));
    p.width = num(valueOf(f, "width"));
    p.steps = stairSteps(H, num(valueOf(f, "angle")));
    const std::string landing = valueOf(f, "landing");
    p.turns = landing == "return";
    int count = landing == "none" ? 1 : static_cast<int>(std::ceil(H / 3000.0 - 1e-9));
    if (landing == "straight" || landing == "return") count = std::max(2, count);
    count = std::clamp(count, 1, std::max(1, p.steps.risers / 2));
    p.landingLength = std::max(900.0, p.width);
    const double going = p.steps.going, rise = p.steps.rise;
    double x = 0.0, y = 0.0;
    int used = 0;
    for (int i = 0; i < count; ++i) {
        StairFlight fl;
        fl.risers = (p.steps.risers - used) / (count - i);
        fl.dir = p.turns && i % 2 == 1 ? -1 : 1;
        fl.z0 = p.turns && i % 2 == 1 ? p.width + p.gap : 0.0;
        fl.x0 = x;
        fl.y0 = y;
        used += fl.risers;
        p.flights.push_back(fl);
        const double top = x + fl.dir * going * (fl.risers - 1);
        y += rise * fl.risers;
        if (i + 1 < count) {
            StairPlan::Landing l;
            l.y = y;
            l.x0 = fl.dir > 0 ? top : top - p.landingLength;
            l.x1 = fl.dir > 0 ? top + p.landingLength : top;
            l.z0 = 0.0;
            l.z1 = p.turns ? 2.0 * p.width + p.gap : p.width;
            l.dirBefore = fl.dir;
            p.landings.push_back(l);
            x = p.turns ? top : top + p.landingLength;
        } else {
            p.topX = top;
            p.topZ = fl.z0 + p.width / 2.0;
            p.topDir = fl.dir;
        }
    }
    return p;
}

std::string stairName(const PipingChoice& chosen) {
    const auto f = stairFields(chosen);
    const StairPlan p = stairPlan(f);
    const StairSteps& s = p.steps;
    char text[200];
    std::snprintf(text, sizeof text, "Stair %s x %s - %d x %.0f / %.0f - %.1f°", valueOf(f, "height").c_str(), valueOf(f, "width").c_str(),
                  s.risers, s.rise, s.going, s.angle);
    std::string name = text;
    if (p.flights.size() > 1) {
        name += " - " + std::to_string(p.flights.size()) + " flights, " + (p.turns ? "turning back" : "straight");
    }
    return name + " - " + accessFinishName(valueOf(f, "finish"));
}
std::optional<Document> makeStair(const PipingChoice& chosen) {
    const auto f = stairFields(chosen);
    const StairPlan plan = stairPlan(f);
    const double W = plan.width;
    const StairSteps& s = plan.steps;
    const Upn u = *upnOf(valueOf(f, "stringer"));
    const double k = s.rise / s.going, h = s.rise;
    const std::string rails = valueOf(f, "rails");
    Document part(DocumentType::Part, stairName(chosen));
    for (const StairFlight& fl : plan.flights) {
        const double Hf = h * fl.risers, xe = s.going * (fl.risers - 1);
        const double d = fl.dir;
        // Sketches in the plane XY along the flight (x out along it): their extrusions go along +Z
        // for a flight climbing +X, along -Z for one climbing back.
        const auto plane = [&](double z, double depth) { return frameAlong({fl.x0, fl.y0, d > 0 ? z : z + depth}, {0, 1, 0}, {d, 0, 0}); };
        // The stringers: plates of the channel's height along the nosing line, cut level where they
        // stand and at the top.
        const double above = 40.0, below = u.h - above;
        const std::vector<Point2> side{{-(h + above) / k, 0.0}, {below / k, 0.0}, {xe, k * xe - below}, {xe, Hf}, {(Hf - h - above) / k, Hf}};
        for (const double z : {fl.z0 - u.tw, fl.z0 + W}) extrudeOn(part, plane(z, u.tw), outline(side), u.tw);
        // Grating treads (30 x 3 bars, 30 x 30 nosing) between them: all in one sketch.
        std::vector<std::vector<Point2>> bars;
        for (int i = 1; i < fl.risers; ++i) {
            const double x = s.going * (i - 1) - 10.0, y = h * i;
            bars.push_back(rectangle(x, y - 30.0, x + 30.0, y));
            for (double b = x + 40.0; b + 3.0 < x + s.going + 6.0; b += 34.0)  // clear of the back bar bars.push_back(rectangle(b, y - 30.0, b + 3.0, y));
            bars.push_back(rectangle(x + s.going + 7.0, y - 30.0, x + s.going + 10.0, y));
        }
        if (!bars.empty()) extrudeOn(part, plane(fl.z0 - 1.0, W + 2.0), outlines(bars), W + 2.0);
        // Handrails 1000 above the nosings, on the stringers.
        const double slope = std::sqrt(s.going * s.going + h * h);
        const Vec3 dir{d * s.going / slope, h / slope, 0.0};
        const double along = std::hypot(xe, Hf - h);
        const Vec3 start = add({fl.x0, fl.y0 + h, 0}, dir, 60.0);
        // Left and right as one climbs it.
        const double leftZ = d > 0 ? fl.z0 - u.tw - 24.0 : fl.z0 + W + u.tw + 24.0;
        const double rightZ = d > 0 ? fl.z0 + W + u.tw + 24.0 : fl.z0 - u.tw - 24.0;
        if (along > 240.0) {
            if (rails == "both" || rails == "left") guardRail(part, add(start, {0, 0, 1}, leftZ), dir, along - 120.0, 1000.0, false, {0, 0, leftZ < fl.z0 ? -1.0 : 1.0}, 100.0);
            if (rails == "both" || rails == "right") guardRail(part, add(start, {0, 0, 1}, rightZ), dir, along - 120.0, 1000.0, false, {0, 0, rightZ < fl.z0 ? -1.0 : 1.0}, 100.0);
        }
    }
    // The landings: a frame of the stringers' channels, grating, a post to the floor at each corner,
    // guard rails round their open sides.
    for (const StairPlan::Landing& l : plan.landings) {
        const double z0 = l.z0 - u.tw, z1 = l.z1 + u.tw, x0 = l.x0, x1 = l.x1;
        member(part, {x0, l.y, z0}, {1, 0, 0}, x1 - x0, {0, 0, 1}, {0, 1, 0}, upnSection(u));
        member(part, {x0, l.y, z1}, {1, 0, 0}, x1 - x0, {0, 0, -1}, {0, 1, 0}, upnSection(u));
        member(part, {x0, l.y, z0 + u.tw}, {0, 0, 1}, z1 - z0 - 2.0 * u.tw, {1, 0, 0}, {0, 1, 0}, upnSection(u));
        member(part, {x1, l.y, z0 + u.tw}, {0, 0, 1}, z1 - z0 - 2.0 * u.tw, {-1, 0, 0}, {0, 1, 0}, upnSection(u));
        std::vector<std::vector<Point2>> bars;
        for (double x = x0 + u.tw + 10.0; x + 3.0 < x1 - u.tw - 1.0; x += 34.0) bars.push_back(rectangle(x, -30.0, x + 3.0, 0.0));
        extrudeOn(part, frameAlong({0, l.y, z0 + u.tw - 1.0}, {0, 1, 0}, {1, 0, 0}), outlines(bars), z1 - z0 - 2.0 * u.tw + 2.0);
        for (const double x : {x0 + 50.0, x1 - 50.0}) {
            for (const double z : {z0 + 50.0, z1 - 50.0}) {
                SketchFrame frame = frameAt({x, 5.0, z}, {0, 1, 0});
                frame.x = {1, 0, 0};
                frame.y = {0, 0, -1};
                extrudeOn(part, frame, hollowSquare(80.0, 4.0), l.y - u.h);
                block(part, {x - 80.0, 0.0, z - 80.0}, {160.0, 12.0, 160.0});
            }
        }
        if (rails != "none") {
            if (plan.turns) {
                // Round its far end and along its two sides (the flights come and go across its near end).
                const double far = l.dirBefore > 0 ? x1 - 25.0 : x0 + 25.0, near = l.dirBefore > 0 ? x0 + 25.0 : x1 - 25.0;
                guardRail(part, {far, l.y, z0 + 25.0}, {0, 0, 1}, z1 - z0 - 50.0, 1100.0, true, {static_cast<double>(l.dirBefore), 0, 0});
                const double from = std::min(near, far), length = std::fabs(far - near);
                const std::pair<bool, bool> ends = l.dirBefore > 0 ? std::pair<bool, bool>{true, false} : std::pair<bool, bool>{false, true};
                if (length > 150.0) {
                    guardRail(part, {from, l.y, z0 + 25.0}, {1, 0, 0}, length, 1100.0, true, {0, 0, -1}, 30.0, ends);
                    guardRail(part, {from, l.y, z1 - 25.0}, {1, 0, 0}, length, 1100.0, true, {0, 0, 1}, 30.0, ends);
                }
            } else {
                for (const double z : {z0 + 25.0, z1 - 25.0}) {
                    guardRail(part, {x0 + 25.0, l.y, z}, {1, 0, 0}, x1 - x0 - 50.0, 1100.0, true, {0, 0, z < (z0 + z1) / 2.0 ? -1.0 : 1.0});
                }
            }
        }
    }
    finish(part, "steel", {{"Description", stairName(chosen)}, {"EN ISO 14122", joinedChecks(PipingKind::AccessStair, chosen)}});
    return part;
}

// Fixed ladder: its rungs over the line x = 0 from the floor (y = 0) up to the landing at 'height',
// the wall behind it (-X), its stiles at z = +-(width / 2 + 6), going on 1100 past the landing.
std::vector<PipingField> ladderFields(const PipingChoice& chosen) {
    std::vector<PipingField> fields;
    PipingField height = numberField("height", "Height to climb", 500.0, 20000.0, "mm");
    pick(height, chosen, "4000");
    fields.push_back(height);
    PipingField width = choiceField("width", "Clear width", {"400", "450", "500", "550", "600"});
    pick(width, chosen, "500");
    fields.push_back(width);
    PipingField pitch = numberField("pitch", "Rung pitch", 225.0, 300.0, "mm");
    pick(pitch, chosen, "280");
    fields.push_back(pitch);
    PipingField wall = numberField("wall", "From the wall", 200.0, 600.0, "mm");
    pick(wall, chosen, "200");
    fields.push_back(wall);
    PipingField cage = choiceField("cage", "Safety cage", {"auto", "yes", "no"});
    pick(cage, chosen, "auto");
    fields.push_back(cage);
    PipingField start = numberField("cageStart", "Cage from", 2200.0, 3000.0, "mm");
    pick(start, chosen, "2500");
    fields.push_back(start);
    for (const PipingField& f : accessFinish(chosen)) fields.push_back(f);
    return fields;
}
bool ladderCaged(const std::vector<PipingField>& f) {
    const std::string c = valueOf(f, "cage");
    return c == "yes" || (c == "auto" && num(valueOf(f, "height")) > 3000.0);
}
std::string ladderName(const PipingChoice& chosen) {
    const auto f = ladderFields(chosen);
    return "Fixed ladder " + valueOf(f, "height") + " x " + valueOf(f, "width") + (ladderCaged(f) ? " with cage" : "") + " - " +
           accessFinishName(valueOf(f, "finish"));
}
std::optional<Document> makeLadder(const PipingChoice& chosen) {
    const auto f = ladderFields(chosen);
    const double H = num(valueOf(f, "height")), w = num(valueOf(f, "width")) / 2.0, pitch = num(valueOf(f, "pitch"));
    const double wall = num(valueOf(f, "wall")), top = H + 1100.0;
    Document part(DocumentType::Part, ladderName(chosen));
    // Stiles 60 x 12 flat, rungs Ø 25 (square-ish rungs are commoner but round ones read the same).
    for (const double side : {-1.0, 1.0}) block(part, {-30.0, 0.0, side > 0 ? w : -w - 12.0}, {60.0, top, 12.0});
    for (double y = pitch; y < H - pitch / 2.0; y += pitch) rod(part, {0, y, -w - 6.0}, {0, y, w + 6.0}, 12.5);
    rod(part, {0, H, -w - 6.0}, {0, H, w + 6.0}, 12.5);  // the last rung level with the landing
    // Wall brackets every 2 m at most.
    const int brackets = std::max(1, static_cast<int>(std::ceil(top / 2000.0)));
    for (int i = 0; i <= brackets; ++i) {
        const double y = std::clamp(top * i / brackets, 150.0, top - 150.0);
        for (const double side : {-1.0, 1.0}) {
            block(part, {-wall - 4.0, y - 30.0, side > 0 ? w : -w - 12.0}, {wall - 21.0, 60.0, 12.0});
            block(part, {-wall - 8.0, y - 60.0, (side > 0 ? w : -w - 12.0) - 44.0}, {8.0, 120.0, 100.0});
        }
    }
    if (ladderCaged(f)) {
        // EN ISO 14122-4: hoops 1.5 m apart at most from 2.2-3 m up, 650-800 deep; vertical bars
        // 300 apart at most.
        const double r = 350.0, cx = 700.0 - r, from = num(valueOf(f, "cageStart"));
        const int hoops = std::max(1, static_cast<int>(std::ceil((top - from) / 1200.0)));
        for (int i = 0; i <= hoops; ++i) {
            const double y = from + (top - from) * i / hoops - (i == hoops ? 50.0 : 0.0);
            revolveOn(part, frameAlong({cx, y, 0}, {0, 1, 0}, {0, 0, 1}), outline(rectangle(r, 0.0, r + 8.0, 50.0)), {0.0, 0.0}, {0.0, 1.0}, 180.0);
            for (const double side : {-1.0, 1.0}) {
                block(part, {30.0, y, side > 0 ? r : -r - 8.0}, {cx - 29.0, 50.0, 8.0});
                // Out from the stile to it.
                block(part, {20.0, y, side > 0 ? w + 6.0 : -r - 4.0}, {20.0, 50.0, r - w - 2.0});
            }
        }
        for (int i = 0; i <= 4; ++i) {
            const double a = kPi * i / 4.0;
            block(part, {cx + (r + 8.0) * std::sin(a) - 4.0, from, (r + 8.0) * std::cos(a) - 20.0 + (i == 0 ? -12.0 : i == 4 ? 12.0 : 0.0)},
                  {8.0, top - from, 40.0});
        }
    }
    finish(part, "steel", {{"Description", ladderName(chosen)}, {"EN ISO 14122", joinedChecks(PipingKind::AccessLadder, chosen)}});
    return part;
}

// Guard rail on its own: along +X from the origin at floor level, its outside toward +Z.
std::vector<PipingField> railFields(const PipingChoice& chosen) {
    std::vector<PipingField> fields;
    PipingField length = numberField("length", "Length", 300.0, 12000.0, "mm");
    pick(length, chosen, "3000");
    fields.push_back(length);
    PipingField height = choiceField("height", "Handrail height", {"1100", "1000", "900"});
    pick(height, chosen, "1100");
    fields.push_back(height);
    fields.push_back(yesNo("toeBoard", "Toe board", chosen, "yes"));
    for (const PipingField& f : accessFinish(chosen)) fields.push_back(f);
    return fields;
}
std::string railName(const PipingChoice& chosen) {
    const auto f = railFields(chosen);
    return "Guard rail " + valueOf(f, "length") + " x " + valueOf(f, "height") + " - " + accessFinishName(valueOf(f, "finish"));
}
std::optional<Document> makeRail(const PipingChoice& chosen) {
    const auto f = railFields(chosen);
    Document part(DocumentType::Part, railName(chosen));
    guardRail(part, {0, 0, 0}, {1, 0, 0}, num(valueOf(f, "length")), num(valueOf(f, "height")), valueOf(f, "toeBoard") == "yes", {0, 0, 1});
    finish(part, "steel", {{"Description", railName(chosen)}, {"EN ISO 14122", joinedChecks(PipingKind::AccessRail, chosen)}});
    return part;
}

}  // namespace

std::vector<PipingField> pipingFields(PipingKind kind, const PipingChoice& chosen) {
    if (kind == PipingKind::Pipe) {
        return pipeFields(chosen);
    }
    if (kind == PipingKind::Flange) return flangeFields(chosen);
    if (kind == PipingKind::Gasket) return gasketFields(chosen);
    if (kind == PipingKind::Studs) return studFields(chosen);
    if (kind == PipingKind::Valve) return valveFields(chosen);
    if (kind == PipingKind::Support) return supportFields(chosen);
    if (kind == PipingKind::BentPipe) return bentFields(chosen);
    if (kind == PipingKind::Olet) return oletFields(chosen);
    if (kind == PipingKind::Insulation) return insulationFields(chosen);
    if (kind == PipingKind::ExpansionJoint) return joinFields(chosen);
    if (kind == PipingKind::Instrument) return instrumentFields(chosen);
    if (kind == PipingKind::RackMember) return rackMemberFields(chosen);
    if (kind == PipingKind::Equipment) return equipmentFields(chosen);
    if (kind == PipingKind::Spring) return springFields(chosen);
    if (kind == PipingKind::Tray) return trayFields(chosen);
    if (kind == PipingKind::TrayFitting) return trayFittingFields(chosen);
    if (kind == PipingKind::TraySupport) return traySupportFields(chosen);
    if (kind == PipingKind::AccessPlatform) return platformFields(chosen);
    if (kind == PipingKind::AccessStair) return stairFields(chosen);
    if (kind == PipingKind::AccessLadder) return ladderFields(chosen);
    if (kind == PipingKind::AccessRail) return railFields(chosen);
    if (kind == PipingKind::Duct) return ductFields(chosen);
    if (kind == PipingKind::DuctFitting) return ductFittingFields(chosen);
    if (kind == PipingKind::DuctDamper) return ductDamperFields(chosen);
    if (kind == PipingKind::DuctTerminal) return ductTerminalFields(chosen);
    if (kind == PipingKind::DuctHanger) return ductHangerFields(chosen);
    if (kind == PipingKind::PanelEnclosure) return enclosureFields(chosen);
    if (kind == PipingKind::Hose) return hoseFields(chosen);
    if (kind == PipingKind::DinRail) return dinRailFields(chosen);
    if (kind == PipingKind::WireDuct) return wireDuctFields(chosen);
    if (kind == PipingKind::PanelDevice) return panelDeviceFields(chosen);
    if (kind == PipingKind::PowerUnit) return powerUnitFields(chosen);
    if (kind == PipingKind::LinearRail) return guideRailFields(chosen);
    if (kind == PipingKind::LinearCarriage) return carriageFields(chosen);
    if (kind == PipingKind::BallScrew) return ballScrewFields(chosen);
    if (kind == PipingKind::BallNut) return ballNutFields(chosen);
    if (kind == PipingKind::ScrewSupport) return screwSupportFields(chosen);
    if (kind == PipingKind::LinearPlate) return plateFields(chosen);
    if (kind == PipingKind::DriveMotor) return driveMotorFields(chosen);
    if (kind == PipingKind::ServoMotor) return servoFields(chosen);
    if (kind == PipingKind::JawCoupling) return jawFields(chosen);
    if (kind == PipingKind::PlanetaryGearbox) return planetaryFields(chosen);
    if (kind == PipingKind::InductiveSensor) return proximityFields(false, chosen);
    if (kind == PipingKind::CapacitiveSensor) return proximityFields(true, chosen);
    if (kind == PipingKind::PositionSwitch) return limitFields(chosen);
    if (kind == PipingKind::PhotoSensor) return opticalFields(chosen);
    if (kind == PipingKind::CylinderSensor) return cylinderSensorFields(chosen);
    if (kind == PipingKind::RotaryEncoder) return encoderFields(chosen);
    if (kind == PipingKind::PlasticFitting || kind == PipingKind::ThreadedFitting || kind == PipingKind::PressFitting || kind == PipingKind::ConeFitting) {
        return socketFields(kind, chosen);
    }
    return fittingFields(kind, chosen);
}

PipingChoice completeChoice(PipingKind kind, const PipingChoice& chosen) {
    PipingChoice out;
    for (const PipingField& field : pipingFields(kind, chosen)) {
        out[field.id] = field.value;
    }
    return out;
}

std::string pipingDesignation(PipingKind kind, const PipingChoice& chosen) {
    const std::vector<PipingField> fields = pipingFields(kind, chosen);
    switch (kind) {
        case PipingKind::Pipe: {
            const std::string standardId = valueOf(fields, "standard");
            const PipeStandard* standard = findPipeStandard(standardId);
            const auto size = findPipeSize(standardId, valueOf(fields, "size"));
            const std::string wallName = valueOf(fields, "wall");
            double wall = 0.0;
            for (const PipeWall& w : pipeWalls(standardId, valueOf(fields, "size"))) {
                if (w.name == wallName) wall = w.thickness;
            }
            if (standard == nullptr || !size) {
                return "Pipe";
            }
            std::string name = std::string("Pipe ") + standard->short_ + " - ";
            if (standardId.rfind("asme", 0) == 0) {
                name += size->name + " " + wallName.substr(0, wallName.find(" /"));
            } else if (standardId == "en12201" || standardId == "iso1452") {
                name += number(size->outside) + " x " + number(wall) + " " + wallName.substr(0, wallName.find(" ("));
            } else {
                name += number(size->outside) + " x " + number(wall);
            }
            name += " - " + number(std::atof(valueOf(fields, "length").c_str()));
            const std::string holes = valueOf(fields, "holes");
            if (!holes.empty()) {
                // A pipe with holes is a part of its own: the holes and a mark of where they are.
                std::uint32_t hash = 2166136261u;
                for (const char c : holes) hash = (hash ^ static_cast<unsigned char>(c)) * 16777619u;
                char mark[8];
                std::snprintf(mark, sizeof mark, "%04X", static_cast<unsigned>(hash & 0xffff));
                const auto count = 1 + std::count(holes.begin(), holes.end(), ';');
                name += " (" + std::to_string(count) + (count == 1 ? " hole " : " holes ") + mark + ")";
            }
            return name;
        }
        case PipingKind::Flange: {
            const auto made = flangeMade(chosen, nullptr);
            return made ? flangeName(*made) : std::string("Flange");
        }
        case PipingKind::Gasket: {
            const std::vector<PipingField> g = gasketFields(chosen);
            const auto dims = gasketDims(valueOf(g, "standard"), valueOf(g, "type"), valueOf(g, "rating"), valueOf(g, "size"),
                                         numberOf(g, "thickness"));
            if (!dims) return "Gasket";
            const std::string standard = valueOf(g, "standard");
            return standard == "asme-b16.20" || standard == "asme-b16.20-sw" ? dims->name : dims->name + " - " + number(dims->thickness);
        }
        case PipingKind::Valve: {
            const auto made = valveMade(chosen, nullptr);
            return made ? valveName(*made) : std::string("Valve");
        }
        case PipingKind::PlasticFitting:
        case PipingKind::ThreadedFitting:
        case PipingKind::PressFitting:
        case PipingKind::ConeFitting: {
            const auto made = socketMade(kind, chosen, nullptr);
            return made ? socketName(*made) : std::string("Fitting");
        }
        case PipingKind::Instrument: return instrumentName(instrumentFields(chosen));
        case PipingKind::RackMember: return rackMemberName(chosen);
        case PipingKind::Equipment: return equipmentMade(chosen).name;
        case PipingKind::Spring: return springName(chosen);
        case PipingKind::Tray: return trayName(chosen);
        case PipingKind::TrayFitting: return trayFittingName(chosen);
        case PipingKind::TraySupport: return traySupportName(chosen);
        case PipingKind::AccessPlatform: return platformName(chosen);
        case PipingKind::AccessStair: return stairName(chosen);
        case PipingKind::AccessLadder: return ladderName(chosen);
        case PipingKind::AccessRail: return railName(chosen);
        case PipingKind::Duct: return ductName(chosen);
        case PipingKind::DuctFitting: return ductFittingName(chosen);
        case PipingKind::DuctDamper: return ductDamperName(chosen);
        case PipingKind::DuctTerminal: return ductTerminalName(chosen);
        case PipingKind::DuctHanger: return ductHangerName(chosen);
        case PipingKind::PanelEnclosure: return enclosureName(chosen);
        case PipingKind::Hose: return hoseName(chosen);
        case PipingKind::DinRail: return dinRailName(chosen);
        case PipingKind::WireDuct: return wireDuctName(chosen);
        case PipingKind::PanelDevice: return panelDeviceName(chosen);
        case PipingKind::PowerUnit: return powerUnitName(chosen);
        case PipingKind::LinearRail: return guideRailName(chosen);
        case PipingKind::LinearCarriage: return carriageName(chosen);
        case PipingKind::BallScrew: return ballScrewName(chosen);
        case PipingKind::BallNut: return ballNutName(chosen);
        case PipingKind::ScrewSupport: return screwSupportName(chosen);
        case PipingKind::LinearPlate: return plateName(chosen);
        case PipingKind::DriveMotor: return driveMotorName(chosen);
        case PipingKind::ServoMotor: return servoName(chosen);
        case PipingKind::JawCoupling: return jawName(chosen);
        case PipingKind::PlanetaryGearbox: return planetaryName(chosen);
        case PipingKind::InductiveSensor: return proximityName(false, chosen);
        case PipingKind::CapacitiveSensor: return proximityName(true, chosen);
        case PipingKind::PositionSwitch: return limitName(chosen);
        case PipingKind::PhotoSensor: return opticalName(chosen);
        case PipingKind::CylinderSensor: return cylinderSensorName(chosen);
        case PipingKind::RotaryEncoder: return encoderName(chosen);
        case PipingKind::ExpansionJoint: {
            const auto made = jointMade(chosen, nullptr);
            return made ? jointName(*made) : std::string("Expansion joint");
        }
        case PipingKind::Insulation: {
            const auto made = insulationMade(chosen, nullptr);
            return made ? insulationName(*made) : std::string("Insulation");
        }
        case PipingKind::Olet: {
            const auto made = oletMade(chosen, nullptr);
            return made ? oletName(*made) : std::string("Olet");
        }
        case PipingKind::BentPipe: {
            const auto made = bentMade(chosen, nullptr);
            return made ? bentName(*made) : std::string("Bent pipe");
        }
        case PipingKind::Support: {
            const auto made = supportMade(chosen, nullptr);
            return made ? supportName(*made) : std::string("Pipe support");
        }
        case PipingKind::Studs: {
            const std::vector<PipingField> f = studFields(chosen);
            const auto set = studSet(valueOf(f, "standard"), valueOf(f, "type"), valueOf(f, "rating"), valueOf(f, "size"),
                                     valueOf(f, "facing"), numberOf(f, "gasket"));
            return set ? studName(f, *set) : std::string("Stud bolts");
        }
        default: {
            const auto resolved = resolve(kind, chosen, nullptr);
            return resolved ? fittingName(kind, *resolved) : std::string();
        }
    }
    return {};
}

namespace {

// A turned part: a half section drawn on the Front plane (x away from the axis, y along it),
// turned about the Y axis.
void turned(Document& part, const std::vector<Point2>& section) {
    Feature sketch;
    sketch.type = FeatureType::Sketch;
    sketch.sketch = Sketch{};
    sketch.sketch->plane = SketchPlane::Front;
    for (std::size_t i = 0; i < section.size(); ++i) {
        const Point2& a = section[i];
        const Point2& b = section[(i + 1) % section.size()];
        if (std::hypot(b.x - a.x, b.y - a.y) > 1e-9) {
            sketch.sketch->lines.push_back({a, b});
        }
    }
    const FeatureId id = part.addFeature(std::move(sketch));
    Feature revolve;
    revolve.type = FeatureType::Revolve;
    revolve.sketches = {id};
    revolve.params = {{"angle", 360.0}, {"axisX", 0.0}, {"axisY", 0.0}, {"axisDirX", 0.0}, {"axisDirY", 1.0}};
    part.addFeature(std::move(revolve));
}

// A pipe thread on the outside, 'length' long, starting at height 'from' and running up; cut on
// the pipe's own outside (the taper's gauge diameter is within its tolerance).
void outsideThread(Document& part, const PipeThread& thread, double outside, double from) {
    Feature sketch;
    sketch.type = FeatureType::Sketch;
    sketch.sketch = Sketch{};
    sketch.sketch->plane = SketchPlane::Top;
    sketch.sketch->offset = from;
    sketch.sketch->circles.push_back({{0.0, 0.0}, outside / 2.0});
    const FeatureId id = part.addFeature(std::move(sketch));
    Feature feature;
    feature.type = FeatureType::Thread;
    feature.sketches = {id};
    feature.params = {{"diameter", outside}, {"pitch", thread.pitch}, {"depth", thread.length}, {"flip", 1.0}};
    part.addFeature(std::move(feature));
}

std::optional<Document> makePipe(const PipingChoice& chosen, std::string* error) {
    const std::vector<PipingField> fields = pipeFields(chosen);
    const std::string standardId = valueOf(fields, "standard");
    const PipeStandard* standard = findPipeStandard(standardId);
    const auto size = findPipeSize(standardId, valueOf(fields, "size"));
    if (standard == nullptr || !size) {
        refuse(error, "no such standard or size");
        return std::nullopt;
    }
    double wall = 0.0;
    for (const PipeWall& w : pipeWalls(standardId, size->name)) {
        if (w.name == valueOf(fields, "wall")) wall = w.thickness;
    }
    const double length = std::atof(valueOf(fields, "length").c_str());
    if (!(wall > 0.0) || wall * 2.0 >= size->outside) {
        refuse(error, "no such wall");
        return std::nullopt;
    }
    if (!(length >= 1.0)) {
        refuse(error, "the length is at least 1 mm");
        return std::nullopt;
    }
    const auto first = endFrom(valueOf(fields, "end1"));
    const auto second = endFrom(valueOf(fields, "end2"));
    if (!first || !second) {
        refuse(error, "no such end");
        return std::nullopt;
    }
    const std::optional<PipeThread> thread = pipeThread(size->dn);
    if ((*first == EndKind::Threaded || *second == EndKind::Threaded) && (!thread || standardId != "en10255")) {
        refuse(error, "a pipe thread is cut on threaded pipe (EN 10255) up to DN 150");
        return std::nullopt;
    }
    const EndProfile bottom = endProfile(*first, size->outside, wall);
    const EndProfile top = endProfile(*second, size->outside, wall);
    const double setbacks = bottom.points.back().y + top.points.back().y;
    if (setbacks >= length) {
        refuse(error, "the pipe is too short for its bevels");
        return std::nullopt;
    }
    Document part(DocumentType::Part, pipingDesignation(PipingKind::Pipe, chosen));
    // The half section: the first end from the bore out, up the outside, the second end from the
    // outside in, down the bore.
    std::vector<Point2> section;
    for (const Point2& p : bottom.points) section.push_back({p.x, p.y});
    for (auto it = top.points.rbegin(); it != top.points.rend(); ++it) section.push_back({it->x, length - it->y});
    turned(part, section);
    if (*first == EndKind::Threaded) outsideThread(part, *thread, size->outside, 0.0);
    if (*second == EndKind::Threaded) outsideThread(part, *thread, size->outside, length - thread->length);
    // The branch holes, through the wall from the axis out.
    const std::string holes = valueOf(fields, "holes");
    std::size_t at = 0;
    while (!holes.empty() && at <= holes.size()) {
        const std::size_t end = std::min(holes.find(';', at), holes.size());
        double y = 0.0, ax = 0.0, az = 0.0, d = 0.0;
        if (std::sscanf(holes.substr(at, end - at).c_str(), "%lf %lf %lf %lf", &y, &ax, &az, &d) == 4 && d > 0.0) {
            const Vec3 out = unitOf({ax, 0.0, az});
            // A cut goes against its plane's normal: the plane faces in, the cut goes out.
            extrudeOn(part, frameAt({0.0, y, 0.0}, scaled(out, -1.0)), discs({{{0.0, 0.0}, d / 2.0}}), size->outside / 2.0 + 1.0, true);
        }
        at = end + 1;
    }
    Appearance look;
    look.material = standard->material;
    part.setAppearance(look);
    std::map<std::string, std::string> properties;
    properties["Description"] = pipingDesignation(PipingKind::Pipe, chosen);
    properties["Standard"] = standard->short_;
    properties["Size"] = size->name;
    properties["Outside diameter"] = number(size->outside);
    properties["Wall"] = number(wall);
    properties["Length"] = number(length);
    properties["Ends"] = std::string(endName(*first)) + " / " + endName(*second);
    if (const Material* material = findMaterial(standard->material)) {
        properties["Mass per metre"] = number(pipeMassPerMetre(size->outside, wall, material->density)) + " kg/m";
    }
    part.setProperties(properties);
    return part;
}

}  // namespace

std::optional<Document> pipingPart(PipingKind kind, const PipingChoice& chosen, std::string* error) {
    if (kind == PipingKind::Pipe) {
        return makePipe(chosen, error);
    }
    if (kind == PipingKind::Flange) return makeFlange(chosen, error);
    if (kind == PipingKind::Gasket) return makeGasket(chosen, error);
    if (kind == PipingKind::Studs) return makeStuds(chosen, error);
    if (kind == PipingKind::Valve) return makeValve(chosen, error);
    if (kind == PipingKind::Support) return makeSupport(chosen, error);
    if (kind == PipingKind::BentPipe) return makeBentPipe(chosen, error);
    if (kind == PipingKind::Olet) return makeOlet(chosen, error);
    if (kind == PipingKind::Insulation) return makeInsulation(chosen, error);
    if (kind == PipingKind::ExpansionJoint) return makeExpansionJoint(chosen, error);
    if (kind == PipingKind::Instrument) return makeInstrument(chosen, error);
    if (kind == PipingKind::RackMember) return makeRackMember(chosen, error);
    if (kind == PipingKind::Equipment) return makeEquipment(chosen, error);
    if (kind == PipingKind::Spring) return makeSpring(chosen, error);
    if (kind == PipingKind::Tray) return makeTray(chosen);
    if (kind == PipingKind::TrayFitting) return makeTrayFitting(chosen);
    if (kind == PipingKind::TraySupport) return makeTraySupport(chosen);
    if (kind == PipingKind::AccessPlatform) return makePlatform(chosen);
    if (kind == PipingKind::AccessStair) return makeStair(chosen);
    if (kind == PipingKind::AccessLadder) return makeLadder(chosen);
    if (kind == PipingKind::AccessRail) return makeRail(chosen);
    if (kind == PipingKind::Duct) return makeDuct(chosen);
    if (kind == PipingKind::DuctFitting) return makeDuctFitting(chosen);
    if (kind == PipingKind::DuctDamper) return makeDuctDamper(chosen);
    if (kind == PipingKind::DuctTerminal) return makeDuctTerminal(chosen);
    if (kind == PipingKind::DuctHanger) return makeDuctHanger(chosen);
    if (kind == PipingKind::PanelEnclosure) return makeEnclosure(chosen);
    if (kind == PipingKind::Hose) return makeHose(chosen);
    if (kind == PipingKind::DinRail) return makeDinRail(chosen);
    if (kind == PipingKind::WireDuct) return makeWireDuct(chosen);
    if (kind == PipingKind::PanelDevice) return makePanelDevice(chosen);
    if (kind == PipingKind::PowerUnit) return makePowerUnit(chosen);
    if (kind == PipingKind::LinearRail) return makeGuideRail(chosen);
    if (kind == PipingKind::LinearCarriage) return makeCarriage(chosen);
    if (kind == PipingKind::BallScrew) return makeBallScrew(chosen);
    if (kind == PipingKind::BallNut) return makeBallNut(chosen);
    if (kind == PipingKind::ScrewSupport) return makeScrewSupport(chosen);
    if (kind == PipingKind::LinearPlate) return makePlate(chosen);
    if (kind == PipingKind::DriveMotor) return makeDriveMotor(chosen);
    if (kind == PipingKind::ServoMotor) return makeServo(chosen);
    if (kind == PipingKind::JawCoupling) return makeJaw(chosen);
    if (kind == PipingKind::PlanetaryGearbox) return makePlanetary(chosen);
    if (kind == PipingKind::InductiveSensor) return makeProximity(false, chosen);
    if (kind == PipingKind::CapacitiveSensor) return makeProximity(true, chosen);
    if (kind == PipingKind::PositionSwitch) return makeLimit(chosen);
    if (kind == PipingKind::PhotoSensor) return makeOptical(chosen);
    if (kind == PipingKind::CylinderSensor) return makeCylinderSensor(chosen);
    if (kind == PipingKind::RotaryEncoder) return makeEncoder(chosen);
    if (kind == PipingKind::PlasticFitting || kind == PipingKind::ThreadedFitting || kind == PipingKind::PressFitting || kind == PipingKind::ConeFitting) {
        return makeSocketFitting(kind, chosen, error);
    }
    const auto resolved = resolve(kind, chosen, error);
    if (!resolved) {
        return std::nullopt;
    }
    switch (kind) {
        case PipingKind::Elbow: return makeElbow(*resolved, error);
        case PipingKind::Tee: return makeTee(*resolved, error);
        case PipingKind::Reducer: return makeReducer(*resolved, error);
        case PipingKind::Cap: return makeCap(*resolved, error);
        case PipingKind::StubEnd: return makeStubEnd(*resolved, error);
        default: break;
    }
    refuse(error, "no such kind");
    return std::nullopt;
}

std::vector<PipingPort> pipingPorts(PipingKind kind, const PipingChoice& chosen) {
    std::vector<PipingPort> ports;
    if (kind == PipingKind::Pipe) {
        const std::vector<PipingField> fields = pipeFields(chosen);
        const std::string standard = valueOf(fields, "standard");
        const auto size = findPipeSize(standard, valueOf(fields, "size"));
        if (!size) return ports;
        double wall = 0.0;
        for (const PipeWall& w : pipeWalls(standard, size->name)) {
            if (w.name == valueOf(fields, "wall")) wall = w.thickness;
        }
        const double length = std::atof(valueOf(fields, "length").c_str());
        ports.push_back({{0, 0, 0}, {0, -1, 0}, size->outside, wall, size->name});
        ports.push_back({{0, length, 0}, {0, 1, 0}, size->outside, wall, size->name});
        return ports;
    }
    if (kind == PipingKind::Flange) return flangePorts(chosen);
    if (kind == PipingKind::Valve) return valvePorts(chosen);
    if (kind == PipingKind::Gasket || kind == PipingKind::Studs || kind == PipingKind::Support || kind == PipingKind::Insulation || kind == PipingKind::Instrument ||
        kind == PipingKind::RackMember || kind == PipingKind::TraySupport || kind == PipingKind::AccessPlatform ||
        kind == PipingKind::AccessStair || kind == PipingKind::AccessLadder || kind == PipingKind::AccessRail || kind == PipingKind::DuctHanger ||
        kind == PipingKind::PanelEnclosure || kind == PipingKind::DinRail || kind == PipingKind::WireDuct || kind == PipingKind::PanelDevice ||
        kind == PipingKind::LinearRail || kind == PipingKind::LinearCarriage || kind == PipingKind::BallScrew || kind == PipingKind::BallNut ||
        kind == PipingKind::ScrewSupport || kind == PipingKind::LinearPlate || kind == PipingKind::DriveMotor || kind == PipingKind::ServoMotor ||
        kind == PipingKind::JawCoupling || kind == PipingKind::PlanetaryGearbox || kind == PipingKind::InductiveSensor ||
        kind == PipingKind::CapacitiveSensor || kind == PipingKind::PositionSwitch || kind == PipingKind::PhotoSensor ||
        kind == PipingKind::CylinderSensor || kind == PipingKind::RotaryEncoder)
        return ports;
    if (kind == PipingKind::Duct) return ductPorts(chosen);
    if (kind == PipingKind::DuctFitting) return ductFittingPorts(chosen);
    if (kind == PipingKind::DuctDamper) return ductDamperPorts(chosen);
    if (kind == PipingKind::DuctTerminal) return ductTerminalPorts(chosen);
    if (kind == PipingKind::BentPipe) return bentPorts(chosen);
    if (kind == PipingKind::PowerUnit) return powerUnitPorts(chosen);
    if (kind == PipingKind::Equipment) return equipmentPorts(chosen);
    if (kind == PipingKind::Tray) return trayPorts(chosen);
    if (kind == PipingKind::TrayFitting) return trayFittingPorts(chosen);
    if (kind == PipingKind::Hose) return hosePorts(chosen);
    if (kind == PipingKind::Olet) return oletPorts(chosen);
    if (kind == PipingKind::ExpansionJoint) return jointPorts(chosen);
    if (kind == PipingKind::PlasticFitting || kind == PipingKind::ThreadedFitting || kind == PipingKind::PressFitting || kind == PipingKind::ConeFitting) {
        return socketPorts(kind, chosen);
    }
    const auto r = resolve(kind, chosen, nullptr);
    if (!r) return ports;
    const PipingPort first{{0, 0, 0}, {0, -1, 0}, r->size.outside, r->wall, r->size.name};
    switch (kind) {
        case PipingKind::Elbow: {
            const double angle = std::atof(r->values.at("angle").c_str());
            const auto [bend, straight] = elbowRadius(*r, angle, r->values.at("radius"));
            const double a = angle * kDeg;
            const Vec3 tangent{std::sin(a), std::cos(a), 0.0};
            const Vec3 end = add({bend - bend * std::cos(a), straight + bend * std::sin(a), 0.0}, tangent, straight);
            ports.push_back(first);
            ports.push_back({end, tangent, r->size.outside, r->wall, r->size.name});
            break;
        }
        case PipingKind::Tee: {
            const auto cm = reducingTee(r->size.nps, r->other.nps);
            if (!cm) break;
            ports.push_back({{0, -(*cm)[0], 0}, {0, -1, 0}, r->size.outside, r->wall, r->size.name});
            ports.push_back({{0, (*cm)[0], 0}, {0, 1, 0}, r->size.outside, r->wall, r->size.name});
            ports.push_back({{(*cm)[1], 0, 0}, {1, 0, 0}, r->other.outside, r->otherWall, r->other.name});
            break;
        }
        case PipingKind::Reducer: {
            const auto h = reducerLength(r->size.nps, r->other.nps);
            if (!h) break;
            const double shift = r->values.at("type") == "eccentric" ? -(r->size.outside - r->other.outside) / 2.0 : 0.0;
            ports.push_back(first);
            ports.push_back({{shift, *h, 0}, {0, 1, 0}, r->other.outside, r->otherWall, r->other.name});
            break;
        }
        case PipingKind::Cap:
            ports.push_back(first);
            break;
        case PipingKind::StubEnd: {
            ports.push_back(first);
            const double f = r->values.at("pattern") == "long" ? r->row->stubLong : r->row->stubShort;
            ports.push_back({{0, f, 0}, {0, 1, 0}, r->row->lap, r->wall, r->size.name});  // the lap's face
            break;
        }
        default: break;
    }
    return ports;
}

const std::vector<std::string>& supportTypes() {
    static const std::vector<std::string> types = {"clamp", "shoe", "ubolt", "anchor", "guide"};
    return types;
}

const char* supportTypeName(const std::string& type) {
    if (type == "clamp") return "Pipe clamp with hanger rod";
    if (type == "shoe") return "Pipe shoe";
    if (type == "ubolt") return "U-bolt";
    if (type == "anchor") return "Anchor (fixed point)";
    if (type == "guide") return "Guide";
    return "Pipe support";
}

double supportSpan(double outside) {
    // ASME B31.1 table 121.5, water service: NPS 1, 2, 3, 4, 6, 8, 12, 16, 20, 24.
    static const std::vector<std::pair<double, double>> spans = {{33.4, 2100}, {60.3, 3000}, {88.9, 3700}, {114.3, 4300},
                                                                 {168.3, 5200}, {219.1, 5800}, {323.9, 7000}, {406.4, 8200},
                                                                 {508.0, 9100}, {610.0, 9800}};
    if (outside <= spans.front().first) return spans.front().second * outside / spans.front().first;
    for (std::size_t i = 0; i + 1 < spans.size(); ++i) {
        if (outside <= spans[i + 1].first) {
            const double t = (outside - spans[i].first) / (spans[i + 1].first - spans[i].first);
            return std::round(spans[i].second + t * (spans[i + 1].second - spans[i].second));
        }
    }
    return spans.back().second;
}

std::string bendPathText(const std::vector<std::array<double, 3>>& corners) {
    std::string text;
    for (const auto& c : corners) {
        if (!text.empty()) text += ";";
        text += number(std::round(c[0] * 10.0) / 10.0) + " " + number(std::round(c[1] * 10.0) / 10.0) + " " + number(std::round(c[2] * 10.0) / 10.0);
    }
    return text;
}

std::vector<std::array<double, 3>> bendPathFrom(const std::string& text) {
    std::vector<std::array<double, 3>> out;
    std::size_t at = 0;
    while (at <= text.size()) {
        const std::size_t end = std::min(text.find(';', at), text.size());
        std::array<double, 3> p{};
        if (std::sscanf(text.substr(at, end - at).c_str(), "%lf %lf %lf", &p[0], &p[1], &p[2]) == 3) out.push_back(p);
        at = end + 1;
    }
    return out;
}

BendTable bendTable(const std::vector<std::array<double, 3>>& corners, double radius) {
    BendTable t;
    const std::size_t n = corners.size();
    if (n < 2) {
        t.problems.push_back("a bent pipe needs two points");
        return t;
    }
    std::vector<Vec3> dir(n - 1);
    std::vector<double> legs(n - 1);
    for (std::size_t i = 0; i + 1 < n; ++i) {
        legs[i] = norm(sub(corners[i + 1], corners[i]));
        dir[i] = unitOf(sub(corners[i + 1], corners[i]));
    }
    std::vector<double> angle(n, 0.0), tangent(n, 0.0);
    for (std::size_t i = 1; i + 1 < n; ++i) {
        angle[i] = std::acos(std::clamp(dot(dir[i - 1], dir[i]), -1.0, 1.0));
        tangent[i] = radius * std::tan(angle[i] / 2.0);
    }
    Vec3 lastPlane{0, 0, 0};
    for (std::size_t i = 0; i + 1 < n; ++i) {
        BendStep step;
        step.feed = legs[i] - tangent[i] - tangent[i + 1];
        if (step.feed < -0.05) t.problems.push_back("leg " + std::to_string(i + 1) + " is " + number(-step.feed) + " mm too short for its bends");
        t.developed += std::max(step.feed, 0.0);
        if (i + 2 < n) {
            step.angle = angle[i + 1] * 180.0 / kPi;
            t.developed += radius * angle[i + 1];
            const Vec3 plane = unitOf(cross(dir[i], dir[i + 1]));
            if (norm(lastPlane) > 0.5) {
                // The turn about the pipe's axis (dir[i]) from the last bend's plane to this one.
                const double c = std::clamp(dot(lastPlane, plane), -1.0, 1.0);
                const double s = dot(cross(lastPlane, plane), dir[i]);
                step.rotation = std::atan2(s, c) * 180.0 / kPi;
            }
            lastPlane = plane;
        }
        t.steps.push_back(step);
    }
    return t;
}

double insulationThickness(const std::string& service, double outside, double wall) {
    static const std::vector<double> made = {9, 13, 19, 20, 25, 30, 40, 50, 60, 70, 80, 100, 120, 150, 180, 200};
    double t = 0.0;
    if (service == "cold") {
        t = outside <= 28.0 ? 13.0 : outside <= 54.0 ? 19.0 : outside <= 114.3 ? 25.0 : 32.0;
        return t;
    }
    const double bore = outside - 2.0 * wall;
    t = bore <= 22.0 ? 20.0 : bore <= 35.0 ? 30.0 : bore <= 100.0 ? bore : 100.0;
    if (service == "hot") t *= 1.5;
    if (service == "steam") t = std::min(2.0 * t, 200.0);
    for (const double m : made) {
        if (m >= t - 0.01) return m;
    }
    return made.back();
}


std::vector<std::string> accessChecks(PipingKind kind, const PipingChoice& chosen) {
    std::vector<std::string> lines;
    char text[240];
    if (kind == PipingKind::AccessStair) {
        const auto f = stairFields(chosen);
        const double H = num(valueOf(f, "height")), W = num(valueOf(f, "width"));
        const StairSteps s = stairSteps(H, num(valueOf(f, "angle")));
        const double rule = s.going + 2.0 * s.rise;
        std::snprintf(text, sizeof text, "%d risers of %.0f mm, going %.0f mm, pitch %.1f°, g + 2h = %.0f mm (600 to 660)", s.risers, s.rise,
                      s.going, s.angle, rule);
        lines.push_back(text);
        if (s.angle < 30.0 - 0.05 || s.angle > 45.0 + 0.05) lines.push_back("Pitch outside 30° to 45° (EN ISO 14122-3)");
        if (s.angle > 38.5) lines.push_back("Steeper than 38°: only for occasional access (EN ISO 14122-3)");
        const StairPlan plan = stairPlan(f);
        for (const StairFlight& fl : plan.flights) {
            if (fl.risers * s.rise > 3000.0 + 1e-6) {
                lines.push_back("A flight higher than 3 m needs a landing (EN ISO 14122-3)");
                break;
            }
        }
        if (plan.flights.size() > 1) {
            lines.push_back(std::to_string(plan.flights.size()) + " flights, landings " + number(plan.landingLength) + " mm long (at least 800 and the stair's width)");
        }
        const std::string rails = valueOf(f, "rails");
        if (rails == "none" && H > 500.0) lines.push_back("No handrail: at least one is needed (EN ISO 14122-3)");
        if (W >= 1200.0 && rails != "both") lines.push_back("1200 mm wide or more: handrails on both sides (EN ISO 14122-3)");
        if (W < 600.0) lines.push_back("Narrower than 600 mm (EN ISO 14122-3)");
    } else if (kind == PipingKind::AccessLadder) {
        const auto f = ladderFields(chosen);
        const double H = num(valueOf(f, "height"));
        const bool caged = ladderCaged(f);
        if (H > 3000.0 && !caged) lines.push_back("Climbing more than 3 m: a safety cage or a fall arrester is needed (EN ISO 14122-4)");
        if (H > 6000.0) {
            std::snprintf(text, sizeof text, "Climbing %.1f m: rest platforms every 6 m at most, the flights offset (EN ISO 14122-4)", H / 1000.0);
            lines.push_back(text);
        }
        if (H > 10000.0) lines.push_back("A single flight may climb 10 m at most (EN ISO 14122-4)");
        if (num(valueOf(f, "wall")) < 200.0) lines.push_back("Rungs nearer than 200 mm to the wall (EN ISO 14122-4)");
        if (lines.empty()) lines.push_back(std::string("Within EN ISO 14122-4") + (caged ? ", caged" : ""));
    } else if (kind == PipingKind::AccessPlatform) {
        const auto f = platformFields(chosen);
        const double legs = num(valueOf(f, "legs"));
        int open = 0;
        for (const char* side : {"railFront", "railBack", "railLeft", "railRight"}) open += valueOf(f, side) != "yes";
        if (legs > 500.0 && open > 0) {
            std::snprintf(text, sizeof text, "%d side%s without a guard rail with a fall of %.0f mm: guard where open to a fall over 500 mm (EN ISO 14122-3)",
                          open, open == 1 ? "" : "s", legs);
            lines.push_back(text);
        }
        if (num(valueOf(f, "width")) < 600.0) lines.push_back("Walkway narrower than 600 mm (EN ISO 14122-2)");
        if (valueOf(f, "access") == "stair" && legs > 12000.0) lines.push_back("Too high for a stair: ladders with rest platforms");
        if (lines.empty()) lines.push_back("Within EN ISO 14122-2/3");
    } else if (kind == PipingKind::AccessRail) {
        const auto f = railFields(chosen);
        if (num(valueOf(f, "height")) < 1100.0) lines.push_back("Lower than 1100 mm: only where the standard allows it, e.g. on a stair (EN ISO 14122-3)");
        if (valueOf(f, "toeBoard") != "yes") lines.push_back("No toe board: needed on a platform's edge (EN ISO 14122-3)");
        if (lines.empty()) lines.push_back("Within EN ISO 14122-3: handrail 1100, knee rail, toe board 100, posts 1.5 m apart at most");
    }
    return lines;
}


std::optional<AccessCompanion> accessCompanion(PipingKind kind, const PipingChoice& chosen) {
    if (kind != PipingKind::AccessPlatform) return std::nullopt;
    const auto f = platformFields(chosen);
    const PlatformOpening o = platformOpening(f);
    if (!o.any || o.height < 300.0) return std::nullopt;
    const Vec3 up{0, 1, 0};
    const auto place = [](const Vec3& origin, const Vec3& x, const Vec3& y) {
        const Vec3 z = cross(x, y);
        Transform t;
        t.m = {x[0], y[0], z[0], origin[0], x[1], y[1], z[1], origin[1], x[2], y[2], z[2], origin[2]};
        return t;
    };
    AccessCompanion c;
    if (o.access == "stair") {
        if (o.height > 12000.0) return std::nullopt;
        c.kind = PipingKind::AccessStair;
        c.choice = completeChoice(PipingKind::AccessStair, {{"height", number(o.height)}, {"width", valueOf(f, "stairWidth")}, {"landing", valueOf(f, "stairLanding")},
                                                                         {"finish", valueOf(f, "finish")}});
        // Its last flight arrives into the platform (against 'out'), its middle at the opening's.
        const StairPlan plan = stairPlan(stairFields(c.choice));
        const Vec3 x = scaled(o.out, -1.0 * plan.topDir), z = cross(x, up);
        const Vec3 edge = add(o.start, o.along, o.at + o.width / 2.0);
        c.placement = place(add(add(add(edge, x, -plan.topX), up, -o.height), z, -plan.topZ), x, up);
    } else {
        c.kind = PipingKind::AccessLadder;
        c.choice = completeChoice(PipingKind::AccessLadder, {{"height", number(o.height)}, {"finish", valueOf(f, "finish")}});
        const double wall = num(valueOf(ladderFields(c.choice), "wall"));
        c.placement = place(add(add(add(o.start, o.along, o.at + o.width / 2.0), o.out, wall), up, -o.height), o.out, up);
    }
    return c;
}

}  // namespace ctrl3d::core::piping
