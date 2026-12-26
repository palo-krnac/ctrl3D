#pragma once

// Statics of a plane frame of straight bars: axial force, shear and bending, hinges at the bars'
// ends, supports that hold or spring. First order, or second order with the axial forces acting on
// the deformed shape (each bar's geometric stiffness), and the factor at which the frame buckles.
// Units: N and mm throughout.

#include <array>
#include <optional>
#include <vector>

namespace ctrl3d::core {

struct FrameNode {
    double x = 0.0, y = 0.0;
    bool holdX = false, holdY = false, holdTurn = false;
    double springX = 0.0, springY = 0.0, springTurn = 0.0;  // N/mm, N·mm/rad
};
struct FrameBar {
    int a = 0, b = 0;              // nodes
    double EA = 0.0, EI = 0.0;     // N, N·mm²
    bool hingeA = false, hingeB = false;
};
// Constant along a bar, by its length, in the frame's directions; and forces in the nodes.
struct FrameLoad {
    std::vector<std::array<double, 2>> bars;    // per bar {qx, qy}, N/mm
    std::vector<std::array<double, 3>> nodes;   // per node {Fx, Fy, M}, M counter-clockwise
    std::vector<double> heat;                   // per bar: how much longer it wants to be, of its length (empty: none)
    void add(const FrameLoad& other, double factor);
};
// At a bar's end: N + compression, V, M. Looking from a to b, M is + when it pulls the right side.
struct BarEnd {
    double N = 0.0, V = 0.0, M = 0.0;
};
struct FrameResult {
    std::vector<std::array<double, 3>> moves;      // per node: x, y, turn
    std::vector<std::array<BarEnd, 2>> bars;       // at a and at b
    std::vector<std::array<double, 3>> reactions;  // per node, 0 where nothing holds it
    int rounds = 0;                                // of the second order
};
struct PlaneFrame {
    std::vector<FrameNode> nodes;
    std::vector<FrameBar> bars;

    FrameLoad noLoad() const;
    // Nothing when the frame is a mechanism, or (second order) buckles under the load.
    std::optional<FrameResult> solve(const FrameLoad& load, bool secondOrder = false) const;
    // How many times the load may grow until the frame buckles, its axial forces as given by
    // 'state' (first order); nothing over 'upTo'.
    std::optional<double> buckling(const FrameResult& state, double upTo = 1000.0) const;
    // The frame's shape when it buckles at 'factor': per node x, y, turn, the largest move 1.
    std::vector<std::array<double, 3>> bucklingShape(const FrameResult& state, double factor) const;
};

}  // namespace ctrl3d::core
