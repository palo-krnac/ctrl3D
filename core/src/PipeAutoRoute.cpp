// Finding a pipe's way between two points around what stands there: an A* search over the
// lines the obstacles' (grown) faces, the ends and the corridors give, moving along X, Y and Z,
// each bend charged, the way over a rack cheaper.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <optional>
#include <queue>

#include "ctrl3d/core/Piping.h"

namespace ctrl3d::core::piping {

namespace {

using Vec3 = std::array<double, 3>;

Vec3 add(const Vec3& a, const Vec3& b, double k = 1.0) { return {a[0] + k * b[0], a[1] + k * b[1], a[2] + k * b[2]}; }
double dot3(const Vec3& a, const Vec3& b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
double length3(const Vec3& a) { return std::sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]); }

// A grown box: the pipe's centre line may run on its faces, not through it.
struct Grown {
    Vec3 low, high;
};

bool inside(const Grown& b, const Vec3& p) {
    for (int k = 0; k < 3; ++k) {
        if (!(p[k] > b.low[k] + 1e-6 && p[k] < b.high[k] - 1e-6)) return false;
    }
    return true;
}

// An axis line from a to b (they differ along 'axis' only) through a box's inside.
bool crosses(const Grown& b, const Vec3& a, const Vec3& c, int axis) {
    for (int k = 0; k < 3; ++k) {
        if (k == axis) continue;
        if (!(a[k] > b.low[k] + 1e-6 && a[k] < b.high[k] - 1e-6)) return false;
    }
    const double lo = std::min(a[axis], c[axis]), hi = std::max(a[axis], c[axis]);
    return hi > b.low[axis] + 1e-6 && lo < b.high[axis] - 1e-6;
}

// Sorted and without the ones nearer than half a millimetre.
void tidy(std::vector<double>& v) {
    std::sort(v.begin(), v.end());
    std::vector<double> out;
    for (const double x : v) {
        if (out.empty() || x - out.back() > 0.5) out.push_back(x);
    }
    v.swap(out);
}

std::size_t indexOf(const std::vector<double>& v, double x) {
    const auto it = std::lower_bound(v.begin(), v.end(), x - 0.5);
    return static_cast<std::size_t>(it - v.begin());
}

int axisOf(const Vec3& d) {
    int best = 0;
    for (int k = 1; k < 3; ++k) {
        if (std::fabs(d[k]) > std::fabs(d[best])) best = k;
    }
    return best;
}
// A direction as 0..5: +X -X +Y -Y +Z -Z; 6 for none.
int dirOf(const Vec3& d) {
    if (length3(d) < 1e-9) return 6;
    const int k = axisOf(d);
    return 2 * k + (d[k] < 0.0 ? 1 : 0);
}

}  // namespace

std::vector<RouteBox> rackCorridors(const PipeRack& rack, double outside, double shoe) {
    std::map<long, RouteBox> levels;
    for (const RouteBearer& b : rackBearers(rack)) {
        const long key = std::lround(b.a[1]);
        const double y = b.a[1] + outside / 2.0 + shoe;
        auto [it, fresh] = levels.try_emplace(key);
        RouteBox& box = it->second;
        if (fresh) {
            box.low = {std::min(b.a[0], b.b[0]), y - 1.0, std::min(b.a[2], b.b[2])};
            box.high = {std::max(b.a[0], b.b[0]), y + 1.0, std::max(b.a[2], b.b[2])};
        }
        for (const auto& p : {b.a, b.b}) {
            box.low[0] = std::min(box.low[0], p[0]);
            box.low[2] = std::min(box.low[2], p[2]);
            box.high[0] = std::max(box.high[0], p[0]);
            box.high[2] = std::max(box.high[2], p[2]);
        }
    }
    std::vector<RouteBox> out;
    for (auto& [key, box] : levels) {
        // Its middle part across: clear of the columns.
        for (const int k : {0, 2}) {
            const double span = box.high[k] - box.low[k];
            const double keep = std::min(span / 2.0 - 1.0, outside / 2.0 + 150.0);
            if (keep > 0.0 && span > 2.0 * keep + 50.0) {
                // Only the narrow way (across) is inset; the long one runs between the end frames.
                const int other = k == 0 ? 2 : 0;
                if (span < box.high[other] - box.low[other]) {
                    box.low[k] += keep;
                    box.high[k] -= keep;
                }
            }
        }
        out.push_back(box);
    }
    return out;
}

AutoRouteResult autoRoute(const AutoRouteRequest& request) {
    AutoRouteResult result;
    const double r = request.outside / 2.0;
    const double bend = request.bendCost > 0.0 ? request.bendCost : std::max(500.0, 10.0 * request.outside);
    std::vector<Grown> boxes;
    for (const RouteBox& b : request.obstacles) {
        const double grow = r + (b.rack ? 0.0 : request.clearance);
        boxes.push_back({{b.low[0] - grow, b.low[1] - grow, b.low[2] - grow}, {b.high[0] + grow, b.high[1] + grow, b.high[2] + grow}});
    }
    const auto clear = [&](const Vec3& p) {
        return std::none_of(boxes.begin(), boxes.end(), [&](const Grown& b) { return inside(b, p); });
    };
    // Off a nozzle's face along its axis until clear of everything (its own equipment too).
    const auto lead = [&](const Vec3& face, const Vec3& d, const char* which) -> std::optional<Vec3> {
        if (length3(d) < 1e-9) {
            if (!clear(face)) {
                result.problem = std::string("the ") + which + " point lies inside an obstacle";
                return std::nullopt;
            }
            return face;
        }
        const Vec3 u = {d[0] / length3(d), d[1] / length3(d), d[2] / length3(d)};
        for (double s = std::max(300.0, 1.5 * request.outside); s <= 6000.0; s += 50.0) {
            const Vec3 p = add(face, u, s);
            if (clear(p)) return Vec3{std::round(p[0] * 10.0) / 10.0, std::round(p[1] * 10.0) / 10.0, std::round(p[2] * 10.0) / 10.0};
        }
        result.problem = std::string("the ") + which + " nozzle is boxed in: nothing clear along its axis within 6 m";
        return std::nullopt;
    };
    const auto start = lead(request.from, request.fromDirection, "start");
    if (!start) return result;
    const auto goal = lead(request.to, request.toDirection, "end");
    if (!goal) return result;

    // The lines to move along: through the ends, along the grown boxes' faces, on the corridors.
    std::array<std::vector<double>, 3> lines;
    Vec3 low = *start, high = *start;
    for (int k = 0; k < 3; ++k) {
        lines[k] = {(*start)[k], (*goal)[k]};
        low[k] = std::min(low[k], (*goal)[k]);
        high[k] = std::max(high[k], (*goal)[k]);
    }
    for (const Grown& b : boxes) {
        for (int k = 0; k < 3; ++k) {
            lines[k].push_back(b.low[k]);
            lines[k].push_back(b.high[k]);
        }
    }
    for (const RouteBox& c : request.corridors) {
        lines[1].push_back((c.low[1] + c.high[1]) / 2.0);
        for (const int k : {0, 2}) {
            lines[k].push_back(c.low[k]);
            lines[k].push_back(c.high[k]);
        }
    }
    // Nothing under the ground: the lowest of the ends and of what stands there.
    double floor = request.floor;
    if (std::isnan(floor)) {
        floor = std::min(request.from[1], request.to[1]);
        for (const RouteBox& b : request.obstacles) floor = std::min(floor, b.low[1]);
    }
    floor = std::min({floor, (*start)[1], (*goal)[1]});
    // Room to go round it all.
    for (int k = 0; k < 3; ++k) {
        double lo = low[k], hi = high[k];
        for (const Grown& b : boxes) {
            lo = std::min(lo, b.low[k]);
            hi = std::max(hi, b.high[k]);
        }
        lines[k].push_back(lo - 500.0);
        lines[k].push_back(hi + 500.0);
        if (k == 1) {
            lines[k].erase(std::remove_if(lines[k].begin(), lines[k].end(), [&](double y) { return y < floor - 0.5; }), lines[k].end());
        }
        tidy(lines[k]);
    }
    const std::size_t nx = lines[0].size(), ny = lines[1].size(), nz = lines[2].size();
    const std::size_t nodes = nx * ny * nz;
    if (nodes > 600'000) {
        result.problem = "too many obstacles to search among (" + std::to_string(nodes) + " grid points)";
        return result;
    }
    const auto at = [&](std::size_t n) {
        const std::size_t i = n % nx, j = (n / nx) % ny, k = n / (nx * ny);
        return Vec3{lines[0][i], lines[1][j], lines[2][k]};
    };
    const std::size_t s = indexOf(lines[0], (*start)[0]) + nx * (indexOf(lines[1], (*start)[1]) + ny * indexOf(lines[2], (*start)[2]));
    const std::size_t g = indexOf(lines[0], (*goal)[0]) + nx * (indexOf(lines[1], (*goal)[1]) + ny * indexOf(lines[2], (*goal)[2]));
    const int startDir = dirOf(request.fromDirection);
    // Arriving at the goal the way the pipe goes on onto the face: against the nozzle's axis.
    const int goalDir = length3(request.toDirection) < 1e-9 ? 6 : dirOf({-request.toDirection[0], -request.toDirection[1], -request.toDirection[2]});

    const auto inCorridor = [&](const Vec3& a, const Vec3& b) {
        for (const RouteBox& c : request.corridors) {
            bool in = true;
            for (int k = 0; k < 3 && in; ++k) {
                in = std::min(a[k], b[k]) >= c.low[k] - 0.5 && std::max(a[k], b[k]) <= c.high[k] + 0.5;
            }
            if (in) return true;
        }
        return false;
    };
    // Which boxes a line may meet: those it reaches along the line's axis (a quick test first).
    const auto blocked = [&](const Vec3& a, const Vec3& b, int axis) {
        for (const Grown& box : boxes) {
            if (crosses(box, a, b, axis)) return true;
        }
        return false;
    };

    const std::size_t states = nodes * 7;
    // Each state's straight so far (along its best way): a bend needs room for its elbows.
    const double minLeg = request.minLeg > 0.0 ? request.minLeg : 3.2 * request.outside;
    std::vector<float> leg(states, 0.0f);
    std::vector<double> cost(states, std::numeric_limits<double>::infinity());
    std::vector<std::uint32_t> from(states, std::numeric_limits<std::uint32_t>::max());
    using Item = std::pair<double, std::uint32_t>;
    std::priority_queue<Item, std::vector<Item>, std::greater<>> open;
    const auto heuristic = [&](std::size_t n) {
        const Vec3 p = at(n), q = at(g);
        // Half the way: the corridors cost half.
        return 0.5 * (std::fabs(p[0] - q[0]) + std::fabs(p[1] - q[1]) + std::fabs(p[2] - q[2]));
    };
    const std::size_t first = s * 7 + static_cast<std::size_t>(startDir);
    cost[first] = 0.0;
    leg[first] = 1e9f;  // off a nozzle the lead is room enough; a free point bends where it likes
    open.push({heuristic(s), static_cast<std::uint32_t>(first)});
    std::size_t reached = states;
    std::size_t expanded = 0;
    while (!open.empty()) {
        const auto [f, state] = open.top();
        open.pop();
        const std::size_t n = state / 7;
        const int d = static_cast<int>(state % 7);
        const double here = cost[state];
        if (f > here + heuristic(n) + 1e-6) continue;  // a stale entry
        if (n == g) {
            reached = state;
            break;
        }
        if (++expanded > 3'000'000) break;
        const std::size_t i = n % nx, j = (n / nx) % ny, k = n / (nx * ny);
        const Vec3 p = at(n);
        for (int nd = 0; nd < 6; ++nd) {
            if (d < 6 && (nd ^ 1) == d) continue;  // no going back
            const int axis = nd / 2;
            const int step = nd % 2 ? -1 : 1;
            std::size_t ii = i, jj = j, kk = k;
            std::size_t& moving = axis == 0 ? ii : axis == 1 ? jj : kk;
            const std::size_t count = axis == 0 ? nx : axis == 1 ? ny : nz;
            if ((step < 0 && moving == 0) || (step > 0 && moving + 1 >= count)) continue;
            moving = static_cast<std::size_t>(static_cast<long>(moving) + step);
            const std::size_t m = ii + nx * (jj + ny * kk);
            const Vec3 q = at(m);
            const bool turning = d < 6 && nd != d;
            if (turning && leg[state] < minLeg) continue;  // no room for the elbows
            const double length = std::fabs(q[axis] - p[axis]);
            const float legNext = static_cast<float>((turning || d == 6 ? 0.0 : leg[state]) + length);
            if (m == g && goalDir < 6 && nd != goalDir && legNext < minLeg) continue;
            if (m == g && goalDir < 6 && (nd ^ 1) == goalDir) continue;  // it cannot turn back onto the face
            if (blocked(p, q, axis)) continue;
            double c = std::fabs(q[axis] - p[axis]) * (inCorridor(p, q) ? 0.5 : 1.0);
            if (d < 6 && nd != d) c += bend;
            if (m == g && goalDir < 6 && nd != goalDir) c += bend;
            const std::size_t next = m * 7 + static_cast<std::size_t>(nd);
            if (here + c < cost[next] - 1e-9) {
                cost[next] = here + c;
                from[next] = static_cast<std::uint32_t>(state);
                leg[next] = legNext;
                open.push({here + c + heuristic(m), static_cast<std::uint32_t>(next)});
            }
        }
    }
    if (reached == states) {
        if (result.problem.empty()) result.problem = "no way found around the obstacles";
        return result;
    }
    // Back from the goal; only the corners kept.
    std::vector<Vec3> way;
    for (std::size_t state = reached;; state = from[state]) {
        way.push_back(at(state / 7));
        if (from[state] == std::numeric_limits<std::uint32_t>::max()) break;
    }
    std::reverse(way.begin(), way.end());
    std::vector<Vec3> points;
    if (length3(request.fromDirection) > 1e-9) points.push_back(request.from);
    for (const Vec3& p : way) {
        if (points.size() >= 2) {
            const Vec3& a = points[points.size() - 2];
            const Vec3& b = points.back();
            const Vec3 u = {b[0] - a[0], b[1] - a[1], b[2] - a[2]}, v = {p[0] - b[0], p[1] - b[1], p[2] - b[2]};
            const Vec3 x = {u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]};
            if (length3(x) < 1e-6 * std::max(1.0, length3(u) * length3(v)) && u[0] * v[0] + u[1] * v[1] + u[2] * v[2] >= 0.0) {
                points.back() = p;
                continue;
            }
        }
        if (!points.empty() && length3({p[0] - points.back()[0], p[1] - points.back()[1], p[2] - points.back()[2]}) < 0.5) continue;
        points.push_back(p);
    }
    if (length3(request.toDirection) > 1e-9) {
        // Onto the face: straight on when the last leg already runs along the axis.
        const Vec3& b = points.back();
        if (points.size() >= 2) {
            const Vec3& a = points[points.size() - 2];
            const Vec3 u = {b[0] - a[0], b[1] - a[1], b[2] - a[2]};
            const Vec3 v = {request.to[0] - b[0], request.to[1] - b[1], request.to[2] - b[2]};
            const Vec3 x = {u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]};
            if (length3(x) < 1e-6 * std::max(1.0, length3(u) * length3(v)) && dot3(u, v) > 0.0) points.pop_back();
        }
        points.push_back(request.to);
    }
    result.points = points;
    for (std::size_t i = 1; i < points.size(); ++i) {
        result.length += length3({points[i][0] - points[i - 1][0], points[i][1] - points[i - 1][1], points[i][2] - points[i - 1][2]});
    }
    result.bends = static_cast<int>(points.size()) - 2;
    return result;
}

std::vector<AutoRouteResult> autoRouteMany(const std::vector<AutoRouteRequest>& requests) {
    std::vector<AutoRouteResult> out(requests.size());
    std::vector<std::size_t> order(requests.size());
    for (std::size_t i = 0; i < order.size(); ++i) order[i] = i;
    std::stable_sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) { return requests[a].outside > requests[b].outside; });
    std::vector<RouteBox> laid;  // the ways found so far
    // The room off each nozzle along its axis, kept free of the other lines.
    std::vector<std::vector<RouteBox>> leads(requests.size());
    for (std::size_t i = 0; i < requests.size(); ++i) {
        const AutoRouteRequest& q = requests[i];
        const double r = q.outside / 2.0;
        const double reach = std::max(300.0, 1.5 * q.outside) + (q.minLeg > 0.0 ? q.minLeg : 3.2 * q.outside);
        for (const auto& [face, d] : {std::pair{q.from, q.fromDirection}, std::pair{q.to, q.toDirection}}) {
            if (length3(d) < 1e-9) continue;
            const Vec3 tip = add(face, d, reach / length3(d));
            RouteBox box;
            for (int c = 0; c < 3; ++c) {
                box.low[c] = std::min(face[c], tip[c]) - r;
                box.high[c] = std::max(face[c], tip[c]) + r;
            }
            leads[i].push_back(box);
        }
    }
    for (const std::size_t i : order) {
        AutoRouteRequest request = requests[i];
        request.obstacles.insert(request.obstacles.end(), laid.begin(), laid.end());
        for (std::size_t j = 0; j < requests.size(); ++j) {
            if (j != i) request.obstacles.insert(request.obstacles.end(), leads[j].begin(), leads[j].end());
        }
        out[i] = autoRoute(request);
        const double r = requests[i].outside / 2.0;
        const auto& points = out[i].points;
        for (std::size_t k = 1; k < points.size(); ++k) {
            RouteBox box;
            for (int c = 0; c < 3; ++c) {
                box.low[c] = std::min(points[k - 1][c], points[k][c]) - r;
                box.high[c] = std::max(points[k - 1][c], points[k][c]) + r;
            }
            // Its ends on the nozzles stay free for the next one's lead off its own nozzle.
            laid.push_back(box);
        }
    }
    return out;
}

}  // namespace ctrl3d::core::piping
