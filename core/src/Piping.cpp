#include "ctrl3d/core/Piping.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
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
    static const std::vector<PipingKindEntry> kinds = {{PipingKind::Pipe, "pipe", "Pipe"}};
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

std::vector<PipingField> pipingFields(PipingKind kind, const PipingChoice& chosen) {
    switch (kind) {
        case PipingKind::Pipe: return pipeFields(chosen);
    }
    return {};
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
            return name + " - " + number(std::atof(valueOf(fields, "length").c_str()));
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
    switch (kind) {
        case PipingKind::Pipe: return makePipe(chosen, error);
    }
    refuse(error, "no such kind");
    return std::nullopt;
}

}  // namespace ctrl3d::core::piping
