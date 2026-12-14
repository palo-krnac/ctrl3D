// Valve face-to-face lengths: EN 558 basic series 1, 14, 15, 20, 27 by DN and ASME B16.10
// (gate, ball short and long pattern, globe, swing check and strainer; Class 150 and 300) by NPS.
#include <cstdlib>
#include <string>
#include <vector>

#include "ctrl3d/core/Piping.h"

namespace ctrl3d::core::piping {

namespace {

struct EnRow {
    int dn;
    double s1, s14, s15, s20, s27;  // 0: not in the series
};
const EnRow kEn558[] = {
    {15, 130, 115, 0, 0, 115},     {20, 150, 120, 0, 25, 120},     {25, 160, 125, 120, 25, 125},
    {32, 180, 130, 140, 33, 130},  {40, 200, 140, 240, 33, 140},   {50, 230, 150, 250, 43, 150},
    {65, 290, 170, 270, 46, 170},  {80, 310, 180, 280, 46, 180},   {100, 350, 190, 300, 52, 190},
    {125, 400, 200, 325, 56, 325}, {150, 480, 210, 350, 56, 350},  {200, 600, 230, 400, 60, 400},
    {250, 730, 250, 450, 68, 450}, {300, 850, 270, 500, 78, 500},  {350, 980, 290, 550, 78, 550},
    {400, 1100, 310, 600, 102, 600}, {450, 1200, 330, 650, 114, 650}, {500, 1250, 350, 700, 127, 700},
    {600, 1450, 390, 800, 154, 800}, {700, 0, 430, 900, 165, 0},     {800, 0, 470, 1000, 190, 0},
    {900, 0, 510, 1100, 203, 0},     {1000, 0, 550, 1200, 216, 0},
};

// ASME B16.10, mm, raised face, Class 150 and 300: gate (solid wedge, double disc; the ball
// valve's short pattern), globe and lift check, swing check (and strainer), ball long pattern.
struct AsmeRow {
    const char* nps;
    double gate150, globe150, check150, ball150, gate300, globe300, check300, ball300;
};
const AsmeRow kB1610[] = {
    {"1/2", 108, 108, 108, 108, 140, 152, 0, 140},        {"3/4", 117, 117, 117, 117, 152, 178, 0, 152},
    {"1", 127, 127, 127, 127, 165, 203, 216, 165},        {"1-1/4", 140, 140, 140, 140, 178, 216, 229, 178},
    {"1-1/2", 165, 165, 165, 165, 190, 229, 241, 190},    {"2", 178, 203, 203, 178, 216, 267, 267, 216},
    {"2-1/2", 190, 216, 216, 190, 241, 292, 292, 241},    {"3", 203, 241, 241, 203, 282, 318, 318, 282},
    {"4", 229, 292, 292, 229, 305, 356, 356, 305},        {"5", 254, 356, 330, 0, 381, 400, 400, 0},
    {"6", 267, 406, 356, 394, 403, 444, 444, 403},          {"8", 292, 495, 495, 457, 419, 559, 533, 502},
    {"10", 330, 622, 622, 533, 457, 622, 622, 568},       {"12", 356, 698, 698, 610, 502, 711, 711, 648},
    {"14", 381, 787, 787, 686, 572, 0, 838, 762},         {"16", 406, 914, 864, 762, 610, 0, 864, 838},
    {"18", 432, 0, 978, 864, 660, 0, 978, 914},           {"20", 457, 0, 978, 914, 711, 0, 1016, 991},
    {"24", 508, 0, 1295, 1067, 787, 0, 1346, 1143},
};

}  // namespace

const std::vector<std::string>& valveTypes() {
    static const std::vector<std::string> types = {"gate", "globe", "ball", "butterfly", "check", "strainer", "flowmeter"};
    return types;
}

int valveSeries(const std::string& type, const std::string& pattern) {
    if (type == "gate") return pattern == "long" ? 15 : 14;
    if (type == "ball") return 27;
    if (type == "butterfly") return 20;
    return 1;  // globe, check, strainer
}

std::optional<double> valveLength(const std::string& standard, const std::string& type, const std::string& rating,
                                  const std::string& size, const std::string& pattern) {
    if (type == "flowmeter") {
        // Flanged magnetic flowmeters, ISO 13359 (short): by DN, PN 6 to 40 or Class 150 and 300.
        static const std::vector<std::pair<int, double>> lengths = {{15, 200}, {20, 200}, {25, 200}, {32, 200}, {40, 200}, {50, 200},
                                                                    {65, 200}, {80, 200}, {100, 250}, {125, 250}, {150, 300}, {200, 350},
                                                                    {250, 450}, {300, 500}, {350, 550}, {400, 600}, {500, 650}, {600, 780}};
        int dn = 0;
        if (standard == "en558") {
            if (rating.rfind("PN", 0) != 0) return std::nullopt;
            const double pn = std::atof(rating.c_str() + 2);
            if (pn < 6 || pn > 40) return std::nullopt;
            dn = size.rfind("DN", 0) == 0 ? std::atoi(size.c_str() + 2) : 0;
        } else {
            const int c = rating.rfind("Class ", 0) == 0 ? std::atoi(rating.c_str() + 6) : 0;
            const auto pipe = findPipeSize("asme-b36.10", size);
            if (!pipe || (c != 150 && c != 300)) return std::nullopt;
            dn = pipe->dn;
        }
        for (const auto& [d, l] : lengths) {
            if (d == dn) return l;
        }
        return std::nullopt;
    }
    if (standard == "en558") {
        if (rating.rfind("PN", 0) != 0) return std::nullopt;
        const double pn = std::atof(rating.c_str() + 2);
        if (pn < 6 || pn > 40) return std::nullopt;  // the series for PN 6 to PN 40
        const int dn = size.rfind("DN", 0) == 0 ? std::atoi(size.c_str() + 2) : 0;
        for (const EnRow& row : kEn558) {
            if (row.dn != dn) continue;
            double length = 0.0;
            switch (valveSeries(type, pattern)) {
                case 14: length = row.s14; break;
                case 15: length = row.s15; break;
                case 20: length = row.s20; break;
                case 27: length = row.s27; break;
                default: length = row.s1; break;
            }
            if (length > 0.0) return length;
        }
        return std::nullopt;
    }
    if (standard == "asme-b16.10") {
        const int c = rating.rfind("Class ", 0) == 0 ? std::atoi(rating.c_str() + 6) : 0;
        const std::string nps = size.rfind("NPS ", 0) == 0 ? size.substr(4) : std::string();
        if (type == "butterfly") {
            // Wafer butterfly valves (API 609 category A, MSS SP-67): as EN 558 series 20 by DN.
            const auto pipe = findPipeSize("asme-b36.10", size);
            if (!pipe || (c != 150 && c != 300)) return std::nullopt;
            return valveLength("en558", type, "PN16", "DN" + std::to_string(pipe->dn), pattern);
        }
        for (const AsmeRow& row : kB1610) {
            if (row.nps != nps) continue;
            const bool p150 = c == 150;
            if (c != 150 && c != 300) return std::nullopt;
            double length = 0.0;
            if (type == "gate" || (type == "ball" && pattern != "long")) length = p150 ? row.gate150 : row.gate300;
            else if (type == "ball") length = p150 ? row.ball150 : row.ball300;
            else if (type == "check" || type == "strainer") length = p150 ? row.check150 : row.check300;
            else length = p150 ? row.globe150 : row.globe300;
            if (length > 0.0) return length;
        }
        return std::nullopt;
    }
    return std::nullopt;
}

}  // namespace ctrl3d::core::piping
