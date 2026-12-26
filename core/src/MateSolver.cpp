#include "ctrl3d/core/Assembly.h"

#include <algorithm>
#include <cmath>
#include <map>

namespace ctrl3d::core {

namespace {

using Vec3 = std::array<double, 3>;

Vec3 sub(const Vec3& a, const Vec3& b) { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }
double dot(const Vec3& a, const Vec3& b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
Vec3 cross(const Vec3& a, const Vec3& b) {
    return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
}

Vec3 rotate(const Transform& t, const Vec3& v) {
    return {t.m[0] * v[0] + t.m[1] * v[1] + t.m[2] * v[2],
            t.m[4] * v[0] + t.m[5] * v[1] + t.m[6] * v[2],
            t.m[8] * v[0] + t.m[9] * v[1] + t.m[10] * v[2]};
}

Vec3 unit(const Vec3& v) {
    const double length = std::sqrt(dot(v, v));
    return length > 1e-12 ? Vec3{v[0] / length, v[1] / length, v[2] / length} : Vec3{0, 0, 1};
}

// A placement nudged by six small numbers: a shift, and a turn about the
// component's own origin.
Transform nudged(const Transform& base, const double* x) {
    const double angle = std::sqrt(x[3] * x[3] + x[4] * x[4] + x[5] * x[5]);
    Transform out = angle > 1e-15 ? Transform::rotation(x[3], x[4], x[5], angle) * base : base;
    // The turn keeps the origin of the component where it was.
    out.m[3] = base.m[3] + x[0];
    out.m[7] = base.m[7] + x[1];
    out.m[11] = base.m[11] + x[2];
    return out;
}

struct World {
    Vec3 point;
    Vec3 direction;
};

World place(const MateAnchor& anchor, const Transform& placement) {
    return {placement.apply(anchor.point), unit(rotate(placement, anchor.direction))};
}

using Kind = MateAnchor::Kind;

bool isRun(Kind kind) { return kind == Kind::Axis || kind == Kind::Line; }

// A mate that only turns, by the directions it is about: a line against a
// face is parallel to it when it is square to the normal.
struct Turning {
    Mate::Type type;
    double angle;
};
Turning turningOf(const Mate& mate) {
    const bool mixed = (mate.a.kind == Kind::Line && mate.b.kind == Kind::Plane) ||
                       (mate.b.kind == Kind::Line && mate.a.kind == Kind::Plane);
    if (mixed) {
        switch (mate.type) {
            case Mate::Type::Parallel: return {Mate::Type::Perpendicular, 90.0};
            case Mate::Type::Perpendicular: return {Mate::Type::Parallel, 0.0};
            case Mate::Type::Angle: return {Mate::Type::Angle, 90.0 - mate.angle};
            default: break;
        }
    }
    return {mate.type, mate.type == Mate::Type::Angle ? mate.angle : 90.0};
}

// Whether a Coincident or Distance mate is one of two flat faces.
bool twoFaces(const Mate& mate) { return mate.a.kind == Kind::Plane && mate.b.kind == Kind::Plane; }

// What parts a point or a line from the other point or line: the shortest way
// from a's to b's, zero when they meet. Lines are taken as parallel.
Vec3 parting(const Mate& mate, const World& a, const World& b) {
    Vec3 offset = sub(b.point, a.point);
    const World* along = isRun(mate.a.kind) ? &a : isRun(mate.b.kind) ? &b : nullptr;
    if (along != nullptr) {
        const double by = dot(offset, along->direction);
        for (std::size_t k = 0; k < 3; ++k) {
            offset[k] -= by * along->direction[k];
        }
    }
    return offset;
}

// Two numbers that are zero when b runs along a, either way round.
void parallel(const Vec3& a, const Vec3& b, double reach, std::vector<double>& out) {
    Vec3 side = cross(a, {1, 0, 0});
    if (dot(side, side) < 0.1) {
        side = cross(a, {0, 1, 0});
    }
    side = unit(side);
    out.push_back(dot(b, side) * reach);
    out.push_back(dot(b, cross(a, side)) * reach);
}

// How far the mates are from holding, as a list of numbers that are all
// zero when they hold. Lengths in millimetres; directions scaled by 'reach'
// so that a misalignment counts like the gap it opens across the assembly.
void residuals(const std::vector<Mate>& mates, const std::map<ComponentId, Transform>& placements,
               double reach, std::vector<double>& out) {
    out.clear();
    for (const Mate& mate : mates) {
        if (mate.suppressed) {
            continue;
        }
        const auto pa = placements.find(mate.a.component);
        const auto pb = placements.find(mate.b.component);
        if (pa == placements.end() || pb == placements.end()) {
            continue;
        }
        const World a = place(mate.a, pa->second);
        const World b = place(mate.b, pb->second);
        const Turning turning = turningOf(mate);
        const bool placing = mate.type == Mate::Type::Coincident || mate.type == Mate::Type::Distance;
        if (placing && !twoFaces(mate)) {
            const double gap = mate.type == Mate::Type::Distance ? mate.distance : 0.0;
            if (mate.a.kind == Kind::Plane || mate.b.kind == Kind::Plane) {
                const bool flatA = mate.a.kind == Kind::Plane;
                const World& flat = flatA ? a : b;
                const World& other = flatA ? b : a;
                if (isRun(flatA ? mate.b.kind : mate.a.kind)) {
                    out.push_back(dot(other.direction, flat.direction) * reach);
                }
                out.push_back(dot(sub(other.point, flat.point), flat.direction) - (mate.aligned ? -gap : gap));
                continue;
            }
            if (isRun(mate.a.kind) && isRun(mate.b.kind)) {
                parallel(a.direction, b.direction, reach, out);
            }
            const Vec3 apart = parting(mate, a, b);
            if (gap > 0.0) {
                out.push_back(std::sqrt(dot(apart, apart)) - gap);
            } else {
                out.insert(out.end(), apart.begin(), apart.end());
            }
        } else if (mate.type == Mate::Type::Concentric && (mate.a.kind == Kind::Point || mate.b.kind == Kind::Point)) {
            const Vec3 apart = parting(mate, a, b);
            out.insert(out.end(), apart.begin(), apart.end());
        } else if (mate.type == Mate::Type::Concentric) {
            const Vec3 turn = cross(a.direction, b.direction);
            const Vec3 offset = sub(b.point, a.point);
            const double along = dot(offset, a.direction);
            for (int k = 0; k < 3; ++k) {
                out.push_back(turn[k] * reach);
            }
            for (int k = 0; k < 3; ++k) {
                out.push_back(offset[k] - along * a.direction[k]);
            }
        } else if (mate.type == Mate::Type::Tangent) {
            const bool roundA = isRun(mate.a.kind);
            const bool roundB = isRun(mate.b.kind);
            if (roundA != roundB) {
                // A round face on a flat one: its axis runs along the face,
                // one radius out from it.
                const World& flat = roundA ? b : a;
                const World& round = roundA ? a : b;
                const double radius = roundA ? mate.a.radius : mate.b.radius;
                out.push_back(dot(round.direction, flat.direction) * reach);
                out.push_back(dot(sub(round.point, flat.point), flat.direction) - radius);
            } else {
                // Two round faces: parallel axes, the radii apart, or their
                // difference apart when one touches the other from within.
                Vec3 side = cross(a.direction, {1, 0, 0});
                if (dot(side, side) < 0.1) {
                    side = cross(a.direction, {0, 1, 0});
                }
                side = unit(side);
                const Vec3 other = cross(a.direction, side);
                out.push_back(dot(b.direction, side) * reach);
                out.push_back(dot(b.direction, other) * reach);
                const Vec3 offset = sub(b.point, a.point);
                const double along = dot(offset, a.direction);
                const Vec3 across = {offset[0] - along * a.direction[0], offset[1] - along * a.direction[1],
                                     offset[2] - along * a.direction[2]};
                const double apart = mate.aligned ? std::abs(mate.a.radius - mate.b.radius)
                                                  : mate.a.radius + mate.b.radius;
                out.push_back(std::sqrt(dot(across, across)) - apart);
            }
        } else if (turning.type == Mate::Type::Perpendicular || turning.type == Mate::Type::Angle) {
            // The cosine of the angle between the two directions.
            const double wanted = std::cos(turning.angle * 3.14159265358979323846 / 180.0);
            out.push_back((dot(a.direction, b.direction) - wanted) * reach);
        } else {
            // The normals are parallel: b's has no part across a's. Which way
            // round they are is settled before the solver starts.
            parallel(a.direction, b.direction, reach, out);
            if (placing) {
                const double gap = mate.type == Mate::Type::Distance ? mate.distance : 0.0;
                out.push_back(dot(sub(b.point, a.point), a.direction) - gap);
            }
        }
    }
}

// Solves the symmetric system A y = r in place by elimination with pivoting.
bool solveLinear(std::vector<double>& a, std::vector<double>& r, std::size_t n) {
    for (std::size_t column = 0; column < n; ++column) {
        std::size_t pivot = column;
        for (std::size_t row = column + 1; row < n; ++row) {
            if (std::abs(a[row * n + column]) > std::abs(a[pivot * n + column])) {
                pivot = row;
            }
        }
        if (std::abs(a[pivot * n + column]) < 1e-18) {
            return false;
        }
        if (pivot != column) {
            for (std::size_t k = 0; k < n; ++k) {
                std::swap(a[column * n + k], a[pivot * n + k]);
            }
            std::swap(r[column], r[pivot]);
        }
        for (std::size_t row = column + 1; row < n; ++row) {
            const double factor = a[row * n + column] / a[column * n + column];
            if (factor == 0.0) {
                continue;
            }
            for (std::size_t k = column; k < n; ++k) {
                a[row * n + k] -= factor * a[column * n + k];
            }
            r[row] -= factor * r[column];
        }
    }
    for (std::size_t i = n; i-- > 0;) {
        double sum = r[i];
        for (std::size_t k = i + 1; k < n; ++k) {
            sum -= a[i * n + k] * r[k];
        }
        r[i] = sum / a[i * n + i];
    }
    return true;
}

}  // namespace

const char* mateProblem(Mate::Type type, const MateAnchor& a, const MateAnchor& b) {
    const bool point = a.kind == Kind::Point || b.kind == Kind::Point;
    const bool flat = a.kind == Kind::Plane || b.kind == Kind::Plane;
    switch (type) {
        case Mate::Type::Coincident:
        case Mate::Type::Distance: return nullptr;
        case Mate::Type::Concentric:
            if (flat) return "Concentric needs round faces or edges, a flat face has no axis";
            return a.kind == Kind::Point && b.kind == Kind::Point ? "Concentric needs an axis on at least one side" : nullptr;
        case Mate::Type::Tangent:
            if (point) return "Tangent needs faces, not a point";
            return (isRun(a.kind) && a.radius > 0.0) || (isRun(b.kind) && b.radius > 0.0) ? nullptr : "Tangent needs at least one round face";
        case Mate::Type::Parallel:
        case Mate::Type::Perpendicular:
        case Mate::Type::Angle: return point ? "a point has no direction" : nullptr;
    }
    return nullptr;
}

bool solveMates(std::vector<Component>& components, const std::vector<Mate>& mates,
                ComponentId held, std::string* error) {
    const auto fail = [&](const char* text) {
        if (error != nullptr) {
            *error = text;
        }
        return false;
    };
    std::map<ComponentId, Transform> placements;
    std::vector<ComponentId> free;  // the components that may move, in order
    double reach = 1.0;
    for (const Component& component : components) {
        placements[component.id] = component.placement;
        reach = std::max({reach, std::abs(component.placement.m[3]), std::abs(component.placement.m[7]),
                          std::abs(component.placement.m[11])});
    }
    for (const Mate& mate : mates) {
        for (const MateAnchor* anchor : {&mate.a, &mate.b}) {
            reach = std::max({reach, std::abs(anchor->point[0]), std::abs(anchor->point[1]),
                              std::abs(anchor->point[2])});
        }
    }
    // Only components that a mate touches need to be looked at.
    for (const Component& component : components) {
        if (component.fixed) {
            continue;
        }
        for (const Mate& mate : mates) {
            if (!mate.suppressed &&
                (mate.a.component == component.id || mate.b.component == component.id)) {
                free.push_back(component.id);
                break;
            }
        }
    }
    std::vector<double> r;
    residuals(mates, placements, reach, r);
    const auto worst = [](const std::vector<double>& values) {
        double most = 0.0;
        for (const double value : values) {
            most = std::max(most, std::abs(value));
        }
        return most;
    };
    const double tolerance = 1e-7;
    if (r.empty() || worst(r) <= tolerance) {
        return true;
    }
    if (free.empty()) {
        return fail("the mated components are fixed and cannot move");
    }

    // The solver keeps flat faces parallel but cannot tell facing from facing
    // away. So a component whose face looks more away than towards is first
    // turned, the short way, to look the right way.
    const auto isFree = [&](ComponentId id) {
        return std::find(free.begin(), free.end(), id) != free.end();
    };
    for (const Mate& mate : mates) {
        const Mate::Type turning = turningOf(mate).type;
        const bool placing = mate.type == Mate::Type::Coincident || mate.type == Mate::Type::Distance;
        if (mate.suppressed || turning == Mate::Type::Concentric ||
            turning == Mate::Type::Parallel || turning == Mate::Type::Tangent) {
            continue;  // either way round will do
        }
        const auto pa = placements.find(mate.a.component);
        const auto pb = placements.find(mate.b.component);
        if (pa == placements.end() || pb == placements.end()) {
            continue;
        }
        const World a = place(mate.a, pa->second);
        const World b = place(mate.b, pb->second);
        // The one to be moved first: b if it may move (and is not the held one), else a.
        const bool moveB = isFree(mate.b.component) &&
                           (mate.b.component != held || !isFree(mate.a.component));
        if (placing && !twoFaces(mate) && mate.a.kind != Kind::Plane && mate.b.kind != Kind::Plane) {
            // Where they meet exactly the solver cannot tell which way to
            // part them: part them a little first.
            const Vec3 apart = parting(mate, a, b);
            if (mate.type == Mate::Type::Distance && dot(apart, apart) < 1e-12) {
                const ComponentId moved = moveB ? mate.b.component : mate.a.component;
                Vec3 way = {1, 0, 0};
                if (isRun(mate.a.kind) || isRun(mate.b.kind)) {
                    const Vec3& run = isRun(mate.a.kind) ? a.direction : b.direction;
                    way = cross(run, {1, 0, 0});
                    if (dot(way, way) < 0.1) {
                        way = cross(run, {0, 1, 0});
                    }
                    way = unit(way);
                }
                if (isFree(moved)) {
                    const double by = 1e-3 * reach * (moveB ? 1.0 : -1.0);
                    const double x[6] = {way[0] * by, way[1] * by, way[2] * by, 0, 0, 0};
                    placements[moved] = nudged(placements[moved], x);
                }
            }
            continue;
        }
        const bool square = placing && !twoFaces(mate);  // a line in a face: square to its normal
        if (square && !isRun(mate.a.kind) && !isRun(mate.b.kind)) {
            continue;                                    // a point has no way to look
        }
        if (square || turning == Mate::Type::Perpendicular || turning == Mate::Type::Angle) {
            // With the directions exactly in line the solver cannot tell
            // which way to tip them apart: tip one a little first.
            if (std::abs(dot(a.direction, b.direction)) < 0.9999) {
                continue;
            }
            const bool tipB = isFree(mate.b.component) &&
                              (mate.b.component != held || !isFree(mate.a.component));
            const ComponentId tipped = tipB ? mate.b.component : mate.a.component;
            if (!isFree(tipped)) {
                continue;
            }
            Vec3 about = cross(a.direction, {1, 0, 0});
            if (dot(about, about) < 0.1) {
                about = cross(a.direction, {0, 1, 0});
            }
            about = unit(about);
            const double x[6] = {0, 0, 0, about[0] * 0.2, about[1] * 0.2, about[2] * 0.2};
            placements[tipped] = nudged(placements[tipped], x);
            continue;
        }
        const double sign = mate.aligned ? 1.0 : -1.0;  // b should look along sign * a
        const double facing = dot(a.direction, b.direction) * sign;
        if (facing >= 0.0) {
            continue;
        }
        // Turn b if it may move (and is not the held one), else a.
        const bool turnB = isFree(mate.b.component) &&
                           (mate.b.component != held || !isFree(mate.a.component));
        const ComponentId turned = turnB ? mate.b.component : mate.a.component;
        if (!isFree(turned)) {
            continue;
        }
        const Vec3 from = turnB ? b.direction : a.direction;
        const Vec3 to = turnB ? Vec3{a.direction[0] * sign, a.direction[1] * sign, a.direction[2] * sign}
                              : Vec3{b.direction[0] * sign, b.direction[1] * sign, b.direction[2] * sign};
        Vec3 about = cross(from, to);
        if (dot(about, about) < 1e-12) {
            // Exactly the wrong way: any axis square to the normal will do.
            about = cross(from, {1, 0, 0});
            if (dot(about, about) < 0.1) {
                about = cross(from, {0, 1, 0});
            }
        }
        about = unit(about);
        const double angle = std::acos(std::clamp(dot(from, to), -1.0, 1.0));
        const double x[6] = {0, 0, 0, about[0] * angle, about[1] * angle, about[2] * angle};
        placements[turned] = nudged(placements[turned], x);
    }
    residuals(mates, placements, reach, r);

    const std::size_t unknowns = free.size() * 6;
    // The held component gives way last.
    std::vector<double> weight(unknowns, 1.0);
    for (std::size_t i = 0; i < free.size(); ++i) {
        if (free[i] == held) {
            for (std::size_t k = 0; k < 6; ++k) {
                weight[i * 6 + k] = 1e-6;
            }
        }
    }
    // First with shifts alone: a component that need not turn is not tilted on its way. Only when
    // that does not do it may everything turn too.
    const std::map<ComponentId, Transform> origin = placements;
    const std::vector<double> whole = weight;
    for (std::size_t i = 0; i < free.size(); ++i) {
        for (std::size_t k = 0; k < 6; ++k) {
            weight[i * 6 + k] = k < 3 && free[i] != held ? 1.0 : 0.0;
        }
    }
    bool shifting = true;
    const auto turnToo = [&] {
        shifting = false;
        weight = whole;
        placements = origin;
        residuals(mates, placements, reach, r);
    };
    for (int iteration = 0; iteration < 200; ++iteration) {
        if (shifting && iteration == 25) {
            turnToo();
        }
        const std::size_t rows = r.size();
        // The Jacobian by small nudges of each free component.
        std::vector<double> jacobian(rows * unknowns, 0.0);
        std::vector<double> moved;
        for (std::size_t i = 0; i < free.size(); ++i) {
            const Transform base = placements[free[i]];
            for (std::size_t k = 0; k < 6; ++k) {
                double x[6] = {0, 0, 0, 0, 0, 0};
                // Turns are scaled by the reach so every unknown is a length.
                const double step = 1e-6 * reach;
                x[k] = k < 3 ? step : step / reach;
                placements[free[i]] = nudged(base, x);
                residuals(mates, placements, reach, moved);
                for (std::size_t row = 0; row < rows; ++row) {
                    jacobian[row * unknowns + i * 6 + k] = (moved[row] - r[row]) / step;
                }
            }
            placements[free[i]] = base;
        }
        // The smallest weighted move that removes the residuals:
        // dx = W J^T (J W J^T)^-1 (-r), lightly damped.
        std::vector<double> normal(rows * rows, 0.0);
        for (std::size_t a = 0; a < rows; ++a) {
            for (std::size_t b = a; b < rows; ++b) {
                double sum = 0.0;
                for (std::size_t k = 0; k < unknowns; ++k) {
                    sum += jacobian[a * unknowns + k] * weight[k] * jacobian[b * unknowns + k];
                }
                normal[a * rows + b] = sum;
                normal[b * rows + a] = sum;
            }
            normal[a * rows + a] += 1e-9;
        }
        std::vector<double> rhs(rows);
        for (std::size_t a = 0; a < rows; ++a) {
            rhs[a] = -r[a];
        }
        if (!solveLinear(normal, rhs, rows)) {
            if (shifting) {
                turnToo();
                continue;
            }
            return fail("the mates could not be solved");
        }
        std::vector<double> step(unknowns, 0.0);
        for (std::size_t k = 0; k < unknowns; ++k) {
            double sum = 0.0;
            for (std::size_t a = 0; a < rows; ++a) {
                sum += jacobian[a * unknowns + k] * rhs[a];
            }
            step[k] = weight[k] * sum;
        }
        // Shorter steps when a full one would make things worse.
        const auto energy = [](const std::vector<double>& values) {
            double sum = 0.0;
            for (const double value : values) {
                sum += value * value;
            }
            return sum;
        };
        const double before = energy(r);
        const std::map<ComponentId, Transform> start = placements;
        double scale = 1.0;
        bool improved = false;
        for (int attempt = 0; attempt < 20; ++attempt) {
            placements = start;
            for (std::size_t i = 0; i < free.size(); ++i) {
                double x[6];
                for (std::size_t k = 0; k < 6; ++k) {
                    x[k] = step[i * 6 + k] * scale * (k < 3 ? 1.0 : 1.0 / reach);
                }
                placements[free[i]] = nudged(start.at(free[i]), x);
            }
            residuals(mates, placements, reach, moved);
            if (energy(moved) < before) {
                improved = true;
                break;
            }
            scale *= 0.5;
        }
        if (!improved && shifting) {
            turnToo();
            continue;
        }
        if (!improved) {
            placements = start;
            break;
        }
        r = moved;
        if (worst(r) <= tolerance) {
            for (Component& component : components) {
                component.placement = placements[component.id];
            }
            return true;
        }
    }
    return fail("the mates contradict each other or a fixed component is in the way");
}

}  // namespace ctrl3d::core
