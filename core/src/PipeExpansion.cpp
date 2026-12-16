// Thermal expansion of a pipe route between its fixed points: how much each straight grows, and
// whether its side legs, a loop or an expansion joint take it up (guided cantilever method).
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <map>
#include <string>

#include "ctrl3d/core/Piping.h"

namespace ctrl3d::core::piping {

namespace {

using Vec3 = std::array<double, 3>;
constexpr double kPi = 3.14159265358979323846;

Vec3 sub(const Vec3& a, const Vec3& b) { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }
double dot(const Vec3& a, const Vec3& b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
double norm(const Vec3& a) { return std::sqrt(dot(a, a)); }
Vec3 unit(const Vec3& a) {
    const double l = norm(a);
    return l > 1e-12 ? Vec3{a[0] / l, a[1] / l, a[2] / l} : Vec3{0, 0, 0};
}

std::string mm(double v) {
    char buffer[32];
    std::snprintf(buffer, sizeof buffer, "%.0f", v);
    return buffer;
}
std::string tenth(double v) {
    char buffer[32];
    std::snprintf(buffer, sizeof buffer, "%.1f", v);
    return buffer;
}

}  // namespace

RouteExpansion routeExpansion(const PipeRoute& route) {
    if (isTrayRoute(route) || isDuctRoute(route)) return {};
    RouteExpansion out;
    std::map<std::string, std::string> spec;
    for (const PipingField& field : routeFields(route.spec)) spec[field.id] = field.value;
    if (spec["temperature"].empty() || spec["temperature"] == "none") return out;
    out.temperature = std::atof(spec["temperature"].c_str());
    const double dt = out.temperature - 10.0;
    // The material: its expansion, and 3 E / S for the side leg a growth needs.
    std::string material = "steel";
    const std::string system = spec["system"];
    if (system == "pe-ef") material = "pe";
    else if (system == "pvc-sc") material = "pvc";
    else if (system == "press") material = "copper";
    else if (spec["standard"] == "en10253-4" || spec["standard"] == "mss-sp43") material = "stainless";
    out.alpha = material == "pe" ? 200e-6 : material == "pvc" ? 80e-6 : material == "copper" ? 17e-6 : material == "stainless" ? 16.5e-6 : 12e-6;
    const double stiffness = material == "pe" ? 480.0 : material == "pvc" ? 900.0 : material == "copper" ? 8250.0 : material == "stainless" ? 4875.0 : 6000.0;
    const RoutePlan plan = planRoute(route);

    for (std::size_t r = 0; r < route.runs.size(); ++r) {
        const PipeRun& run = route.runs[r];
        // The run's corners with the original index of each, and its pipe's outside.
        std::vector<Vec3> points;
        std::vector<int> index;
        for (std::size_t i = 0; i < run.points.size(); ++i) {
            if (points.empty() || norm(sub(run.points[i], points.back())) > 1.0) {
                points.push_back(run.points[i]);
                index.push_back(static_cast<int>(i));
            }
        }
        if (points.size() < 2) continue;
        double outside = 0.0;
        for (const RoutePiece& piece : plan.pieces) {
            if (piece.run == static_cast<int>(r) && (piece.kind == PipingKind::Pipe || piece.kind == PipingKind::BentPipe)) {
                for (const PipingPort& port : pipingPorts(piece.kind, piece.choice)) outside = port.outside;
                break;
            }
        }
        if (!(outside > 0.0)) continue;
        // Fixed points: anchors, and flanged ends (taken as fixed to their equipment). Points on a
        // straight line are kept here: an anchor or a joint may stand on one.
        std::vector<int> fixed, joints;
        for (std::size_t i = 0; i < points.size(); ++i) {
            const std::string fixing = run.fixingAt(static_cast<std::size_t>(index[i]));
            const auto held = [](const std::string& kind) { return kind == "flange" || kind == "nozzle"; };
            const bool end = i == 0 ? held(run.start) : i + 1 == points.size() ? held(run.finish) : false;
            if (fixing == "anchor" || end) fixed.push_back(static_cast<int>(i));
            if (fixing == "compensator") joints.push_back(static_cast<int>(i));
        }
        // The legs: straight stretches between bends (points on a line joined).
        struct Leg {
            int from, to;  // indices into points
            double length;
            Vec3 direction;
        };
        std::vector<Leg> legs;
        for (std::size_t i = 0; i + 1 < points.size(); ++i) {
            const Vec3 d = unit(sub(points[i + 1], points[i]));
            const double l = norm(sub(points[i + 1], points[i]));
            if (!legs.empty() && dot(legs.back().direction, d) > std::cos(0.25 * kPi / 180.0)) {
                legs.back().to = static_cast<int>(i + 1);
                legs.back().length += l;
            } else {
                legs.push_back({static_cast<int>(i), static_cast<int>(i + 1), l, d});
            }
        }
        const auto add = [&](ExpansionCheck check) {
            check.run = static_cast<int>(r);
            out.checks.push_back(std::move(check));
        };
        const std::string label = "run " + std::to_string(r + 1) + ": ";
        if (fixed.size() < 2) {
            // Not held at both ends: it grows freely from its one fixed point (or its middle).
            double total = 0.0;
            for (const Leg& leg : legs) total += leg.length;
            ExpansionCheck check;
            check.what = "free";
            check.from = index.front() + 1;
            check.to = index.back() + 1;
            check.length = total;
            check.growth = out.alpha * dt * total;
            check.text = label + "free to move: it grows " + tenth(check.growth) + " mm over " + mm(total) + " mm" +
                         (fixed.empty() ? " (no fixed point)" : " from its fixed point");
            add(check);
            continue;
        }
        // Between each two fixed points.
        for (std::size_t f = 0; f + 1 < fixed.size(); ++f) {
            const int a = fixed[f], b = fixed[f + 1];
            int first = -1, last = -1;
            for (std::size_t k = 0; k < legs.size(); ++k) {
                if (legs[k].from <= a && a < legs[k].to && first < 0) first = static_cast<int>(k);
                if (legs[k].from < b && b <= legs[k].to) last = static_cast<int>(k);
            }
            if (first < 0 || last < 0) continue;
            // The legs of this section with the part of each that lies in it.
            std::vector<double> lengths;
            std::vector<int> ids;
            for (int k = first; k <= last; ++k) {
                const Leg& leg = legs[static_cast<std::size_t>(k)];
                const Vec3 start = points[static_cast<std::size_t>(std::max(leg.from, a))];
                const Vec3 end = points[static_cast<std::size_t>(std::min(leg.to, b))];
                lengths.push_back(norm(sub(end, start)));
                ids.push_back(k);
            }
            bool jointHere = false;
            for (const int j : joints) jointHere = jointHere || (j > a && j < b);
            if (jointHere) {
                // The expansion joint takes up the growth of its straight.
                for (const int j : joints) {
                    if (j <= a || j >= b) continue;
                    int k = -1;
                    for (std::size_t q = 0; q < legs.size(); ++q) {
                        if (legs[q].from < j && j < legs[q].to) k = static_cast<int>(q);
                    }
                    double length = 0.0;
                    for (std::size_t m = 0; m < ids.size(); ++m) {
                        if (ids[m] == k) length = lengths[m];
                    }
                    double travel = 0.0;
                    for (const RoutePiece& piece : plan.pieces) {
                        if (piece.kind != PipingKind::ExpansionJoint || piece.run != static_cast<int>(r)) continue;
                        const auto p = piece.placement.apply({0, 0, 0});
                        const double off = norm(sub(p, points[static_cast<std::size_t>(j)]));
                        if (off < 2000.0) {
                            const std::string name = piece.name;
                            const auto at = name.find("±");
                            if (at != std::string::npos) travel = std::atof(name.c_str() + at + 2);
                        }
                    }
                    ExpansionCheck check;
                    check.what = "compensator";
                    check.from = index[static_cast<std::size_t>(a)] + 1;
                    check.to = index[static_cast<std::size_t>(b)] + 1;
                    check.length = length;
                    check.growth = out.alpha * dt * length;
                    check.needed = check.growth;
                    check.ok = travel <= 0.0 || check.growth <= 2.0 * travel;  // ± travel: its whole stroke
                    check.text = label + "the expansion joint at point " + std::to_string(index[static_cast<std::size_t>(j)] + 1) + " takes up " +
                                 tenth(check.growth) + " mm" +
                                 (check.ok ? " (within its travel ±" + mm(travel) + "); guide it at 4 D and 14 D on both sides"
                                           : ": more than its travel ±" + mm(travel) + " - add a joint or an anchor between");
                    add(check);
                }
                continue;
            }
            if (ids.size() <= 1) {
                // Straight from fixed point to fixed point: nothing gives.
                ExpansionCheck check;
                check.what = "straight";
                check.from = index[static_cast<std::size_t>(a)] + 1;
                check.to = index[static_cast<std::size_t>(b)] + 1;
                check.length = lengths.empty() ? 0.0 : lengths.front();
                check.growth = out.alpha * dt * check.length;
                check.needed = std::sqrt(stiffness * outside * check.growth);
                check.ok = check.growth < 0.5;
                check.text = label + "straight from point " + std::to_string(check.from) + " to " + std::to_string(check.to) + " grows " +
                             tenth(check.growth) + " mm with nothing to give: put an expansion joint or a U-loop with legs of " +
                             mm(check.needed / 2.0) + " mm";
                if (check.ok) check.text = label + "straight from point " + std::to_string(check.from) + " to " + std::to_string(check.to) +
                                           " grows only " + tenth(check.growth) + " mm";
                add(check);
                continue;
            }
            // Bends between: each leg's growth bends the legs beside it.
            for (std::size_t m = 0; m < ids.size(); ++m) {
                ExpansionCheck check;
                check.what = "leg";
                const Leg& leg = legs[static_cast<std::size_t>(ids[m])];
                check.from = index[static_cast<std::size_t>(std::max(leg.from, a))] + 1;
                check.to = index[static_cast<std::size_t>(std::min(leg.to, b))] + 1;
                check.length = lengths[m];
                check.growth = out.alpha * dt * lengths[m];
                check.needed = std::sqrt(stiffness * outside * check.growth);
                double side = 0.0;
                if (m > 0) side = std::max(side, lengths[m - 1]);
                if (m + 1 < ids.size()) side = std::max(side, lengths[m + 1]);
                check.ok = side >= check.needed;
                check.side = side;
                check.text = label + "leg " + std::to_string(check.from) + "-" + std::to_string(check.to) + " grows " + tenth(check.growth) +
                             " mm; it needs a side leg of " + mm(check.needed) + " mm" +
                             (check.ok ? " and has " + mm(side) : ", has only " + mm(side) + ": lengthen it, add a U-loop (legs " + mm(check.needed / 2.0) +
                                                                      " mm) or an expansion joint");
                add(check);
            }
        }
    }
    return out;
}

}  // namespace ctrl3d::core::piping
