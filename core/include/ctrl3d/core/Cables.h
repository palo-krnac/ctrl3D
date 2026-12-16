#pragma once

// A cable schedule: the cables between pieces of equipment, each led over the assembly's cable
// trays by the shortest way, its length, and what each stretch of tray then carries.

#include <array>
#include <map>
#include <string>
#include <vector>

#include "ctrl3d/core/Piping.h"

namespace ctrl3d::core::piping {

struct CableEntry {
    std::string tag;   // "W-101"
    std::string from;  // a component's name, or "x y z" (mm)
    std::string to;
    std::string type;  // "NYY-J 4x16", for the list
    double diameter = 0.0;  // outside, mm
    double mass = 0.0;      // kg/m; 0: about that of a copper-cored PVC cable of its size
};
// One per line: tag, from, to, type, diameter, mass - separated by tabs.
std::string cablesToText(const std::vector<CableEntry>& cables);
std::vector<CableEntry> cablesFromText(const std::string& text);

// A stretch of tray: one leg of one run of a tray route, between its points (bends kept as the
// corner they round).
struct TrayStretch {
    std::string route;
    int run = 0;
    std::size_t leg = 0;
    std::array<double, 3> a{}, b{};
    double width = 0.0, height = 0.0;  // mm
    std::string label() const;  // "KT-1 run 2 leg 1"
};
struct RoutedCable {
    CableEntry cable;
    bool ok = false;
    std::string problem;
    double tray = 0.0, drops = 0.0, reserve = 0.0, length = 0.0;  // m: on the trays, down to its ends, spare, in all
    std::vector<int> stretches;                                   // in order
    std::vector<std::array<double, 3>> path;                      // from its start to its end
};
struct StretchFill {
    int stretch = 0;
    std::vector<std::string> tags;
    double area = 0.0, fill = 0.0, mass = 0.0;  // mm², % of the tray's, kg/m
    bool ok = true;
};
struct CableRouting {
    std::vector<TrayStretch> stretches;
    std::vector<RoutedCable> cables;
    std::vector<StretchFill> fills;  // the stretches that carry anything
    std::vector<std::string> lines;
    double total = 0.0;  // m of cable
    bool ok = true;
};
// 'places': where each component stands (its origin). 'reserve': the length added at each end
// (m) for the connection and the slack; 'fillLimit' in percent.
CableRouting routeCables(const std::vector<PipeRoute>& routes, const std::vector<CableEntry>& cables,
                         const std::map<std::string, std::array<double, 3>>& places, double reserve = 1.0, double fillLimit = 40.0);

}  // namespace ctrl3d::core::piping
