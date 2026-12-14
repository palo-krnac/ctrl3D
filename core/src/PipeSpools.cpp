// The spools of a pipe route (the pieces welded together in the shop, parted at bolted joints and
// field welds) and its weld list.
#include <algorithm>
#include <cmath>
#include <numeric>
#include <string>

#include "ctrl3d/core/Piping.h"

namespace ctrl3d::core::piping {

namespace {

using Vec3 = std::array<double, 3>;

Vec3 sub(const Vec3& a, const Vec3& b) { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }
double dot(const Vec3& a, const Vec3& b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
double norm(const Vec3& a) { return std::sqrt(dot(a, a)); }

// Pieces welded into a spool: pipes and butt welding fittings, flanges.
bool welded(PipingKind kind) {
    return kind == PipingKind::Pipe || kind == PipingKind::BentPipe || kind == PipingKind::Elbow || kind == PipingKind::Tee || kind == PipingKind::Reducer ||
           kind == PipingKind::Cap || kind == PipingKind::StubEnd || kind == PipingKind::Flange || kind == PipingKind::PlasticFitting ||
           kind == PipingKind::ThreadedFitting || kind == PipingKind::PressFitting || kind == PipingKind::Olet || kind == PipingKind::ExpansionJoint;
}

// The ends of a piece in the assembly.
std::vector<Vec3> endsOf(const RoutePiece& piece) {
    std::vector<Vec3> ends;
    if (piece.kind == PipingKind::Pipe) {
        ends = {piece.placement.apply({0, 0, 0}), piece.placement.apply({0, piece.length, 0})};
    } else {
        // An olet is welded on where it stands (its origin, on the run pipe's axis).
        if (piece.kind == PipingKind::Olet) ends.push_back(piece.placement.apply({0, 0, 0}));
        // A socket's end: where the pipe sits in it, its bottom.
        for (const PipingPort& port : pipingPorts(piece.kind, piece.choice)) {
            ends.push_back(piece.placement.apply({port.point[0] - port.direction[0] * port.socket, port.point[1] - port.direction[1] * port.socket,
                                                  port.point[2] - port.direction[2] * port.socket}));
        }
    }
    return ends;
}

double toSegment(const Vec3& p, const Vec3& a, const Vec3& b) {
    const Vec3 d = sub(b, a);
    const double l = dot(d, d);
    const double t = l > 1e-12 ? std::clamp(dot(sub(p, a), d) / l, 0.0, 1.0) : 0.0;
    return norm(sub(p, {a[0] + d[0] * t, a[1] + d[1] * t, a[2] + d[2] * t}));
}

// The pieces a weld joins: those with an end at it; a flange also where the pipe sits in it (a
// slip-on flange's weld lies between its face and its back).
std::vector<std::size_t> joinedBy(const RoutePlan& plan, const RouteWeld& weld) {
    std::vector<std::size_t> pieces;
    for (std::size_t i = 0; i < plan.pieces.size(); ++i) {
        const RoutePiece& piece = plan.pieces[i];
        if (!welded(piece.kind)) continue;
        const std::vector<Vec3> ends = endsOf(piece);
        bool at = std::any_of(ends.begin(), ends.end(), [&](const Vec3& e) { return norm(sub(e, weld.point)) < 1.0; });
        // A branch set on or into a pipe: the weld lies on it, not at its ends.
        if (!at && piece.kind == PipingKind::Pipe && ends.size() == 2) {
            const auto ports = pipingPorts(piece.kind, piece.choice);
            const double outside = ports.empty() ? 0.0 : ports.front().outside;
            const double along = dot(sub(weld.point, ends[0]), sub(ends[1], ends[0])) / std::max(dot(sub(ends[1], ends[0]), sub(ends[1], ends[0])), 1e-9);
            at = along > 0.0 && along < 1.0 && toSegment(weld.point, ends.front(), ends.back()) < outside / 2.0 + 0.5;
        }
        if (!at && piece.kind == PipingKind::Flange && ends.size() >= 2) at = toSegment(weld.point, ends.front(), ends.back()) < 1.0;
        if (at) pieces.push_back(i);
    }
    return pieces;
}

std::size_t root(std::vector<std::size_t>& parent, std::size_t i) {
    while (parent[i] != i) i = parent[i] = parent[parent[i]];
    return i;
}

}  // namespace

std::vector<RouteSpool> routeSpools(const PipeRoute& route, const RoutePlan& plan) {
    std::vector<std::size_t> parent(plan.pieces.size());
    std::iota(parent.begin(), parent.end(), 0);
    std::vector<std::vector<std::size_t>> joins(plan.welds.size());
    for (std::size_t w = 0; w < plan.welds.size(); ++w) {
        joins[w] = joinedBy(plan, plan.welds[w]);
        if (plan.welds[w].field) continue;
        for (std::size_t k = 1; k < joins[w].size(); ++k) parent[root(parent, joins[w][k])] = root(parent, joins[w][0]);
    }
    std::vector<RouteSpool> spools;
    std::vector<int> spoolOf(plan.pieces.size(), -1);
    for (std::size_t i = 0; i < plan.pieces.size(); ++i) {
        if (!welded(plan.pieces[i].kind)) continue;
        const std::size_t top = root(parent, i);
        if (spoolOf[top] < 0) {
            spoolOf[top] = static_cast<int>(spools.size());
            spools.push_back({route.name + "-S" + std::to_string(spools.size() + 1), {}, {}});
        }
        spools[static_cast<std::size_t>(spoolOf[top])].pieces.push_back(i);
    }
    for (std::size_t w = 0; w < plan.welds.size(); ++w) {
        if (plan.welds[w].field || joins[w].empty()) continue;
        spools[static_cast<std::size_t>(spoolOf[root(parent, joins[w][0])])].welds.push_back(w);
    }
    return spools;
}

std::vector<RouteBend> routeBends(const RoutePlan& plan) {
    std::vector<RouteBend> out;
    for (const RoutePiece& piece : plan.pieces) {
        if (piece.kind != PipingKind::BentPipe) continue;
        const double radius = std::atof(piece.choice.at("radius").c_str());
        out.push_back({piece.name, radius, bendTable(bendPathFrom(piece.choice.at("path")), radius)});
    }
    return out;
}

std::vector<RouteWeldLine> routeWeldList(const PipeRoute& route, const RoutePlan& plan) {
    const std::vector<RouteSpool> spools = routeSpools(route, plan);
    std::vector<std::string> spoolName(plan.pieces.size());
    for (const RouteSpool& spool : spools) {
        for (const std::size_t i : spool.pieces) spoolName[i] = spool.name;
    }
    std::vector<RouteWeldLine> lines;
    for (std::size_t w = 0; w < plan.welds.size(); ++w) {
        const RouteWeld& weld = plan.welds[w];
        RouteWeldLine line;
        line.number = "W" + std::to_string(w + 1);
        line.field = weld.field;
        line.outside = weld.outside;
        line.type = weld.joint;
        std::vector<std::string> names;
        for (const std::size_t i : joinedBy(plan, weld)) {
            const RoutePiece& piece = plan.pieces[i];
            if (piece.kind == PipingKind::Flange) {
                const auto type = piece.choice.find("type");
                if (type != piece.choice.end() && (type->second == "01" || type->second == "12" || type->second == "so" || type->second == "sw")) {
                    line.type = "FW";
                }
            }
            const std::string name = piece.kind == PipingKind::Pipe ? piece.name.substr(0, piece.name.rfind(" - ")) : piece.name;
            names.push_back(name);
            const std::string& s = spoolName[i];
            if (line.spool.find(s) == std::string::npos) line.spool += (line.spool.empty() ? "" : " / ") + s;
        }
        for (std::size_t k = 0; k < names.size(); ++k) line.joins += (k ? " + " : "") + names[k];
        lines.push_back(line);
    }
    return lines;
}

}  // namespace ctrl3d::core::piping
