#include "ctrl3d/geom/Weldment.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <map>
#include <optional>
#include <set>
#include <tuple>

#include "ctrl3d/core/Material.h"
#include "ctrl3d/core/Toolbox.h"
#include "ctrl3d/geom/AssemblyModel.h"
#include "ctrl3d/geom/Model.h"

namespace ctrl3d::geom {
namespace {

using Vec = std::array<double, 3>;
using core::Point2;
constexpr double kPi = 3.14159265358979323846;

Vec add(const Vec& a, const Vec& b, double by = 1.0) { return {a[0] + b[0] * by, a[1] + b[1] * by, a[2] + b[2] * by}; }
Vec sub(const Vec& a, const Vec& b) { return add(a, b, -1.0); }
double dot(const Vec& a, const Vec& b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
Vec cross(const Vec& a, const Vec& b) { return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]}; }
double length(const Vec& a) { return std::sqrt(dot(a, a)); }
Vec unit(const Vec& a) {
    const double l = length(a);
    return l > 1e-12 ? Vec{a[0] / l, a[1] / l, a[2] / l} : a;
}

double param(const core::Feature& feature, const char* key, double fallback) {
    const auto it = feature.params.find(key);
    return it == feature.params.end() ? fallback : it->second;
}
bool refuse(std::string& error, const std::string& why) {
    error = why;
    return false;
}
bool isRound(core::MemberKind kind) { return kind == core::MemberKind::RoundTube || kind == core::MemberKind::RoundBar; }
bool isRolled(core::MemberKind kind) { return kind == core::MemberKind::IBeam || kind == core::MemberKind::Channel; }

// Half the box round a section, as it is turned: the most of x and of y.
Point2 halfBox(const core::Profile& section) {
    Point2 most;
    for (const Point2& p : core::outline(section.outer)) most.x = std::max(most.x, std::abs(p.x)), most.y = std::max(most.y, std::abs(p.y));
    return most;
}

core::Profile withoutHollow(core::Profile section) {
    section.holes.clear();
    return section;
}

// A plane a bar is sawn at: what lies past it along 'normal' goes.
struct Saw {
    Vec point{}, normal{};
};
Shape sawn(Kernel& kernel, const Shape& bar, const Saw& saw, double reach) {
    const Vec any = std::abs(saw.normal[0]) < 0.9 ? Vec{1, 0, 0} : Vec{0, 1, 0};
    const Vec x = unit(cross(any, saw.normal));
    const auto frame = core::makeFrame(saw.point, x, cross(saw.normal, x));
    if (!frame) return {};
    core::Profile block;
    block.outer.points = {{-reach, -reach}, {reach, -reach}, {reach, reach}, {-reach, reach}};
    return kernel.cut(bar, kernel.extrude({block}, *frame, 0.0, reach));
}

// The largest of the solids of a shape: what is left of a bar that was cut through.
Shape mainPiece(Kernel& kernel, const Shape& shape, const WeldBody& body, const core::Profile& section) {
    if (shape.isNull() || kernel.solids(shape) <= 1) return shape;
    const Point2 on = section.outer.isCircle ? Point2{section.outer.center.x + section.outer.radius, section.outer.center.y} : section.outer.points.front();
    Shape best;
    double most = 0.0;
    for (const double at : {0.5, 0.35, 0.65, 0.2, 0.8, 0.08, 0.92}) {
        const Shape piece = kernel.pieceAt(shape, body.frame.point(on, body.run * at));
        if (piece.isNull()) continue;
        const double volume = kernel.volume(piece);
        if (volume > most) most = volume, best = piece;
    }
    return best.isNull() ? shape : best;
}

struct Bar {
    WeldBody body;
    core::Profile section;
    Point2 half;
    Vec ends[2]{};
    double spare[2] = {0.0, 0.0};     // made longer by, before it is cut
    std::vector<Saw> saws[2];
    double angles[2] = {90.0, 90.0};
};

Shape extruded(Kernel& kernel, const Bar& bar, bool hollow) {
    Shape made = kernel.extrude({hollow ? bar.section : withoutHollow(bar.section)}, bar.body.frame, -bar.spare[0], bar.body.run + bar.spare[1]);
    const double reach = 4.0 * (std::max(bar.half.x, bar.half.y) * 2.0 + std::max(bar.spare[0], bar.spare[1])) + 10.0;
    for (const auto& saws : bar.saws)
        for (const Saw& saw : saws)
            if (!made.isNull()) made = sawn(kernel, made, saw, reach);
    return made;
}

// Where the end of a bar running along 'out' meets the side of another bar that runs past it, when
// that side is flat and wide enough to be sawn along: the plane, and the angle to the bar's axis.
std::optional<std::pair<Saw, double>> sideMet(const Vec& at, const Vec& out, const core::Profile& mine, const core::SketchFrame& mineFrame, const WeldBody& other,
                                              const core::Profile& section) {
    if (isRound(other.profile.kind)) return std::nullopt;
    // In the other's own axes, before it was turned about itself.
    const double turn = other.profile.turn * kPi / 180.0;
    const Vec x = add(Vec{other.frame.x[0] * std::cos(turn), other.frame.x[1] * std::cos(turn), other.frame.x[2] * std::cos(turn)}, other.frame.y, std::sin(turn));
    const Vec y = cross(other.frame.normal, x);
    Point2 low{1e30, 1e30}, high{-1e30, -1e30};
    for (const Point2& p : core::outline(section.outer)) {
        const Vec v = sub(other.frame.point(p), other.frame.origin);
        const double a = dot(v, x), b = dot(v, y);
        low = {std::min(low.x, a), std::min(low.y, b)}, high = {std::max(high.x, a), std::max(high.y, b)};
    }
    const Vec from = sub(at, other.frame.origin);
    const double px = dot(from, x), py = dot(from, y), dx = dot(out, x), dy = dot(out, y);
    // Between the flanges of an I or a U a bar that fits there goes on to the web.
    if (isRolled(other.profile.kind) && std::abs(dx) > std::abs(dy)) {
        double reach = 0.0;
        for (const Point2& p : core::outline(mine.outer)) reach = std::max(reach, std::abs(dot(sub(mineFrame.point(p), mineFrame.origin), y)));
        const double clear = (high.y - low.y) / 2.0 - other.profile.flange - other.profile.root, middle = (low.y + high.y) / 2.0;
        const bool open = other.profile.kind == core::MemberKind::IBeam || dx < 0.0;
        if (open && std::abs(py - middle) + reach <= clear + 1e-6) {
            if (other.profile.kind == core::MemberKind::IBeam) low.x = -other.profile.wall / 2.0, high.x = other.profile.wall / 2.0;
            else high.x = low.x + other.profile.wall;
        }
    }
    double enter = -1e30;
    Vec normal{};
    if (std::abs(dx) > 1e-9) {
        const double t = ((dx > 0.0 ? low.x : high.x) - px) / dx;
        if (t > enter) enter = t, normal = dx > 0.0 ? x : Vec{-x[0], -x[1], -x[2]};
    }
    if (std::abs(dy) > 1e-9) {
        const double t = ((dy > 0.0 ? low.y : high.y) - py) / dy;
        if (t > enter) enter = t, normal = dy > 0.0 ? y : Vec{-y[0], -y[1], -y[2]};
    }
    const double lean = std::asin(std::clamp(dot(out, normal), -1.0, 1.0));
    if (enter < -1e29 || lean < 20.0 * kPi / 180.0) return std::nullopt;
    return std::make_pair(Saw{add(at, out, enter), normal}, lean * 180.0 / kPi);
}

// Whether the point lies in the bar somewhere between its ends (and the bar does not run along 'out').
bool runsPast(const WeldBody& bar, const Point2& half, const Vec& at, const Vec& out) {
    if (std::abs(dot(bar.frame.normal, out)) > std::cos(20.0 * kPi / 180.0)) return false;
    const Vec from = sub(at, bar.frame.origin);
    const double along = dot(from, bar.frame.normal);
    if (along <= 1e-3 || along >= bar.run - 1e-3) return false;
    return std::abs(dot(from, bar.frame.x)) <= half.x + 1e-6 && std::abs(dot(from, bar.frame.y)) <= half.y + 1e-6;
}

struct Cutter {
    const WeldBody* body;
    const core::Profile* section;
};
// Cuts the end 'k' of a bar to the others it runs into.
Shape cutTo(Kernel& kernel, const Shape& shape, WeldBody& body, const core::Profile& section, const Point2& half, int k, const std::vector<Cutter>& cutters) {
    const Vec at = k == 0 ? body.frame.origin : body.frame.point({0, 0}, body.run);
    const Vec out = k == 0 ? Vec{-body.frame.normal[0], -body.frame.normal[1], -body.frame.normal[2]} : body.frame.normal;
    std::optional<std::pair<Saw, double>> one;
    bool plain = true;
    for (const Cutter& cutter : cutters) {
        const auto met = sideMet(at, out, section, body.frame, *cutter.body, *cutter.section);
        if (!met || (one && (dot(met->first.normal, one->first.normal) < 1.0 - 1e-6 || std::abs(dot(sub(met->first.point, one->first.point), one->first.normal)) > 1e-3))) {
            plain = false;
            break;
        }
        one = met;
    }
    if (plain && one) {
        const double reach = 4.0 * (std::max(half.x, half.y) * 2.0 + body.run);
        const Shape made = sawn(kernel, shape, one->first, reach);
        if (!body.sharp.isNull()) body.sharp = sawn(kernel, body.sharp, one->first, reach);
        if (body.angle[k] != 90.0) body.shaped[k] = true;    // cut twice
        else body.angle[k] = one->second;
        return made;
    }
    Shape made = shape;
    for (const Cutter& cutter : cutters) {
        const Shape less = kernel.cut(made, cutter.body->hull);
        if (!less.isNull()) made = less;
    }
    body.sharp = {};
    body.shaped[k] = true;
    return mainPiece(kernel, made, body, section);
}

}  // namespace

bool addMembers(Kernel& kernel, const core::Feature& feature, const core::Sketch& sketch, std::vector<WeldBody>& bodies, Shape& shape, std::vector<Shape>& made, std::string& error) {
    const core::MemberProfile profile = memberProfileOf(feature);
    const auto section = core::memberSection(profile, &error);
    if (!section) return false;
    const int corner = std::clamp(static_cast<int>(std::lround(param(feature, kParamMiter, 1.0))), 0, 3);
    const bool trim = param(feature, kParamTrim, 0.0) != 0.0;
    const std::vector<core::Member> members = core::membersOf(sketch, profile, corner == 1, &error);
    if (members.empty()) return false;
    const std::string failed = kernel.isExact() ? "the kernel could not make the members" : "building the body needs Open CASCADE, which this build does not have";

    const core::SketchFrame plane = core::frameOf(sketch);
    const auto along = [&](const Point2& v) { return add(Vec{plane.x[0] * v.x, plane.x[1] * v.x, plane.x[2] * v.x}, plane.y, v.y); };
    const Point2 half = halfBox(*section);
    std::vector<Bar> bars;
    for (const core::Member& member : members) {
        Bar bar;
        bar.section = *section, bar.half = half;
        bar.body.feature = feature.id, bar.body.profile = profile;
        bar.body.run = std::hypot(member.b.x - member.a.x, member.b.y - member.a.y);
        const Point2 way = {(member.b.x - member.a.x) / bar.body.run, (member.b.y - member.a.y) / bar.body.run};
        // The section stands on the line: its x to the left of the line in the sketch plane, its y along the plane's normal.
        const auto frame = core::makeFrame(plane.point(member.a), along({-way.y, way.x}), plane.normal);
        if (!frame) return refuse(error, failed);
        bar.body.frame = *frame;
        bar.ends[0] = plane.point(member.a), bar.ends[1] = plane.point(member.b);
        bars.push_back(std::move(bar));
    }

    std::vector<std::vector<Cutter>> cutters(bars.size() * 2);
    const double across = 2.0 * std::max(half.x, half.y);
    const auto mitre = [&](Bar& bar, int k, const Vec& normal, double back, double extension, double angle) {
        bar.saws[k].push_back({add(bar.ends[k], normal, -back), normal});
        bar.spare[k] = std::max(bar.spare[k], std::max(extension, 0.0) + across);
        bar.angles[k] = angle;
    };
    const auto outOf = [&](const Bar& bar, int k) { return unit(sub(bar.ends[k], bar.ends[1 - k])); };
    if (!trim) {
        for (std::size_t i = 0; i < bars.size(); ++i) {
            const core::MemberEnd* ends[2] = {&members[i].start, &members[i].end};
            for (int k = 0; k < 2; ++k)
                if (ends[k]->mitred) mitre(bars[i], k, along(ends[k]->normal), ends[k]->back, ends[k]->extension, ends[k]->angle);
        }
    } else {
        for (std::size_t i = 0; i < bars.size(); ++i) {
            for (int k = 0; k < 2; ++k) {
                Bar& bar = bars[i];
                const Vec at = bar.ends[k], out = outOf(bar, k);
                std::vector<Cutter>& cut = cutters[i * 2 + static_cast<std::size_t>(k)];
                for (std::size_t j = 0; j < bars.size(); ++j)
                    if (j != i && runsPast(bars[j].body, bars[j].half, at, out)) cut.push_back({&bars[j].body, &bars[j].section});
                // The bars that end here too, in the order they were drawn.
                std::vector<std::pair<std::size_t, int>> meeting;
                for (std::size_t j = 0; j < bars.size(); ++j)
                    for (int e = 0; e < 2; ++e)
                        if ((j == i && e == k) || (j != i && length(sub(bars[j].ends[e], at)) <= 1e-3)) meeting.push_back({j, e});
                if (meeting.size() < 2) continue;
                // Two of them make the corner: two that run straight on, or else the first two.
                std::pair<std::size_t, int> lead[2] = {meeting[0], meeting[1]};
                bool straight = false;
                for (std::size_t p = 0; p < meeting.size() && !straight; ++p)
                    for (std::size_t q = p + 1; q < meeting.size() && !straight; ++q)
                        if (dot(outOf(bars[meeting[p].first], meeting[p].second), outOf(bars[meeting[q].first], meeting[q].second)) < -1.0 + 1e-9)
                            lead[0] = meeting[p], lead[1] = meeting[q], straight = true;
                const bool first = lead[0].first == i, second = lead[1].first == i;
                if (!first && !second) {
                    for (const auto& [j, e] : meeting)
                        // One that goes on where this one ends is no side to stop at.
                        if ((j < i || j == lead[0].first || j == lead[1].first) && dot(out, outOf(bars[j], e)) > -1.0 + 1e-6) cut.push_back({&bars[j].body, &bars[j].section});
                    continue;
                }
                if (straight || corner == 0) continue;
                const std::pair<std::size_t, int> partner = first ? lead[1] : lead[0];
                const Vec theirs = outOf(bars[partner.first], partner.second);
                const Vec on = {-theirs[0], -theirs[1], -theirs[2]};
                const double turn = std::acos(std::clamp(dot(out, on), -1.0, 1.0));   // how far the corner turns
                if (turn < 1e-6 || turn > 170.0 * kPi / 180.0) continue;
                if (corner == 1) {
                    mitre(bar, k, unit(add(out, on)), 0.0, half.x * std::tan(turn / 2.0), 90.0 - turn * 90.0 / kPi);
                } else if ((corner == 2) == first) {
                    // It runs through: as far as the far side of the other.
                    bar.spare[k] = std::max(bar.spare[k], half.x / std::sin(turn) + half.x * std::abs(std::cos(turn) / std::sin(turn)));
                } else {
                    cut.push_back({&bars[partner.first].body, &bars[partner.first].section});
                }
            }
        }
    }
    for (Bar& bar : bars) {
        bar.body.angle[0] = bar.angles[0], bar.body.angle[1] = bar.angles[1];
        bar.body.shape = extruded(kernel, bar, true);
        bar.body.hull = bar.section.holes.empty() ? bar.body.shape : extruded(kernel, bar, false);
        if (bar.body.shape.isNull() || bar.body.hull.isNull()) return refuse(error, failed);
        if (profile.kind == core::MemberKind::RectTube) {
            Bar plain = bar;
            const double c = std::cos(profile.turn * kPi / 180.0), s = std::sin(profile.turn * kPi / 180.0), x = profile.width / 2.0, y = profile.height / 2.0;
            plain.section = {};
            for (const Point2& p : {Point2{-x, -y}, Point2{x, -y}, Point2{x, y}, Point2{-x, y}}) plain.section.outer.points.push_back({p.x * c - p.y * s, p.x * s + p.y * c});
            bar.body.sharp = extruded(kernel, plain, false);
        }
    }
    if (trim) {
        // To the bars of earlier frames: those it runs into, and those that end where it ends.
        std::map<std::size_t, core::Profile> olds;
        for (std::size_t j = 0; j < bodies.size(); ++j)
            if (bodies[j].kind == WeldBody::Kind::Bar)
                if (const auto other = core::memberSection(bodies[j].profile)) olds[j] = *other;
        for (std::size_t i = 0; i < bars.size(); ++i)
            for (int k = 0; k < 2; ++k) {
                const Vec at = bars[i].ends[k], out = outOf(bars[i], k);
                for (const auto& [j, other] : olds) {
                    const WeldBody& old = bodies[j];
                    const bool ends = length(sub(old.frame.origin, at)) <= 1e-3 || length(sub(old.frame.point({0, 0}, old.run), at)) <= 1e-3;
                    const bool same = std::abs(dot(old.frame.normal, out)) > std::cos(20.0 * kPi / 180.0);
                    if ((ends && !same) || runsPast(old, halfBox(other), at, out)) cutters[i * 2 + static_cast<std::size_t>(k)].push_back({&old, &other});
                }
            }
        std::vector<Shape> cut(bars.size());
        for (std::size_t i = 0; i < bars.size(); ++i) {
            cut[i] = bars[i].body.shape;
            for (int k = 0; k < 2; ++k)
                if (!cutters[i * 2 + static_cast<std::size_t>(k)].empty())
                    cut[i] = cutTo(kernel, cut[i], bars[i].body, bars[i].section, bars[i].half, k, cutters[i * 2 + static_cast<std::size_t>(k)]);
            if (cut[i].isNull()) return refuse(error, "a member could not be cut to the others it meets");
        }
        for (std::size_t i = 0; i < bars.size(); ++i) bars[i].body.shape = cut[i];
        // And the older ones that end on the new ones.
        for (const auto& [j, other] : olds) {
            WeldBody& old = bodies[j];
            for (int k = 0; k < 2; ++k) {
                const Vec at = k == 0 ? old.frame.origin : old.frame.point({0, 0}, old.run);
                const Vec out = k == 0 ? Vec{-old.frame.normal[0], -old.frame.normal[1], -old.frame.normal[2]} : old.frame.normal;
                std::vector<Cutter> met;
                for (const Bar& bar : bars)
                    if (runsPast(bar.body, bar.half, at, out)) met.push_back({&bar.body, &bar.section});
                if (met.empty()) continue;
                const Shape less = cutTo(kernel, old.shape, old, other, halfBox(other), k, met);
                if (less.isNull()) return refuse(error, "an older member could not be cut to the new ones");
                const Shape gone = kernel.cut(old.shape, less);
                if (!gone.isNull() && kernel.volume(gone) > 1e-6 && !shape.isNull()) shape = kernel.cut(shape, gone);
                old.shape = less;
            }
        }
    }
    std::vector<Shape> all;
    for (Bar& bar : bars) all.push_back(bar.body.shape);
    Shape whole = shape.isNull() ? all.front() : shape;
    const std::vector<Shape> rest(all.begin() + (shape.isNull() ? 1 : 0), all.end());
    if (!rest.empty()) whole = kernel.fuseAll(whole, rest);
    if (whole.isNull()) return refuse(error, failed);
    shape = whole;
    for (Bar& bar : bars) bodies.push_back(std::move(bar.body));
    made.insert(made.end(), all.begin(), all.end());
    return true;
}

namespace {

// A flat face of the body by its number: a point in it, and which way it looks.
struct FlatFace {
    Vec point{}, normal{};
    std::vector<Vec> corners;   // of its triangles
};
std::optional<FlatFace> flatFace(const Mesh& mesh, int face) {
    const auto anchor = faceAnchor(mesh, face);
    if (!anchor || anchor->kind != core::MateAnchor::Kind::Plane) return std::nullopt;
    FlatFace out;
    out.normal = unit(anchor->direction);
    double largest = 0.0;
    for (std::size_t t = 0; t < mesh.triangleFace.size(); ++t) {
        if (static_cast<int>(mesh.triangleFace[t]) != face) continue;
        Vec p[3];
        for (std::size_t k = 0; k < 3; ++k) {
            const std::size_t v = static_cast<std::size_t>(mesh.indices[t * 3 + k]) * 3;
            p[k] = {mesh.positions[v], mesh.positions[v + 1], mesh.positions[v + 2]};
            out.corners.push_back(p[k]);
        }
        const double area = length(cross(sub(p[1], p[0]), sub(p[2], p[0])));
        if (area > largest) {
            largest = area;
            for (std::size_t k = 0; k < 3; ++k) out.point[k] = (p[0][k] + p[1][k] + p[2][k]) / 3.0;
        }
    }
    if (out.corners.empty()) return std::nullopt;
    return out;
}

bool holds(const core::Loop& loop, const Point2& at) {
    if (loop.isCircle) return std::hypot(at.x - loop.center.x, at.y - loop.center.y) < loop.radius;
    const std::vector<Point2> around = core::outline(loop);
    bool in = false;
    for (std::size_t i = 0, j = around.size() - 1; i < around.size(); j = i++)
        if ((around[i].y > at.y) != (around[j].y > at.y) &&
            at.x < (around[j].x - around[i].x) * (at.y - around[i].y) / (around[j].y - around[i].y) + around[i].x)
            in = !in;
    return in;
}

std::optional<core::Profile> movedOutline(const core::Loop& loop, double by) {
    if (by == 0.0) {
        core::Profile same;
        same.outer = loop;
        if (!same.outer.isCircle) {
            // An opening runs the other way round than an outline.
            const std::vector<Point2> around = core::outline(loop);
            double area = 0.0;
            for (std::size_t i = 0, j = around.size() - 1; i < around.size(); j = i++) area += around[j].x * around[i].y - around[i].x * around[j].y;
            if (area > 0.0) return same;
        } else {
            return same;
        }
    }
    const auto moved = core::offsetLoop(loop, by == 0.0 ? 1e-7 : by);
    if (!moved) return std::nullopt;
    std::vector<core::Profile> found = core::findProfiles(*moved);
    if (found.size() != 1) return std::nullopt;
    return found.front();
}

void plateSize(WeldBody& body, const core::Profile& outline) {
    double low[2] = {1e30, 1e30}, high[2] = {-1e30, -1e30};
    for (const Point2& p : core::outline(outline.outer)) low[0] = std::min(low[0], p.x), high[0] = std::max(high[0], p.x), low[1] = std::min(low[1], p.y), high[1] = std::max(high[1], p.y);
    body.size[0] = std::max(high[0] - low[0], high[1] - low[1]), body.size[1] = std::min(high[0] - low[0], high[1] - low[1]);
}

}  // namespace

bool addEndCaps(Kernel& kernel, const core::Feature& feature, std::vector<WeldBody>& bodies, Shape& shape, std::vector<Shape>& made, std::string& error) {
    if (!kernel.isExact()) return refuse(error, "building the body needs Open CASCADE, which this build does not have");
    const double thickness = param(feature, kParamThickness, 0.0), inset = std::max(param(feature, kParamInset, 0.0), 0.0), setback = std::max(param(feature, kParamSetback, 0.0), 0.0);
    const int position = static_cast<int>(std::lround(param(feature, kParamPosition, 0.0)));
    if (thickness <= 0.0) return refuse(error, "needs a positive 'thickness'");
    if (shape.isNull() || feature.faces.empty()) return refuse(error, "needs the end faces of bars");
    const Mesh mesh = kernel.tessellate(shape);
    std::vector<WeldBody> caps;
    Shape body = shape;
    for (const int number : feature.faces) {
        const auto face = flatFace(mesh, number);
        if (!face) return refuse(error, "the end of a bar must be a flat face");
        const Vec any = std::abs(face->normal[2]) < 0.9 ? Vec{0, 0, 1} : Vec{1, 0, 0};
        const auto frame = core::makeFrame(face->point, cross(any, face->normal), cross(face->normal, cross(any, face->normal)));
        if (!frame) return refuse(error, "the end of a bar must be a flat face");
        // The bar's section just under the face, square to it.
        core::SketchFrame under = *frame;
        under.origin = add(face->point, face->normal, -1e-3);
        const std::vector<core::Profile> sections = kernel.crossSection(shape, under);
        const core::Profile* section = nullptr;
        for (const core::Profile& each : sections)
            if (holds(each.outer, {0.0, 0.0})) section = &each;
        if (section == nullptr) return refuse(error, "the end face of a bar was not found");
        const core::Loop* loop = &section->outer;
        if (position == 2) {
            if (section->holes.empty()) return refuse(error, "a cap inside needs a hollow bar");
            loop = &section->holes.front();
        }
        // An opening's loop moves outwards from its own middle too: inwards is less in both.
        const auto outline = movedOutline(*loop, -inset);
        if (!outline) return refuse(error, "the cap cannot be made that much smaller than the bar");
        WeldBody cap;
        cap.kind = WeldBody::Kind::EndCap, cap.feature = feature.id, cap.thickness = thickness;
        cap.frame = *frame;
        if (position == 1) cap.frame.origin = add(face->point, face->normal, -thickness);
        if (position == 2) cap.frame.origin = add(face->point, face->normal, -setback - thickness);
        cap.shape = cap.hull = kernel.extrude({*outline}, cap.frame, 0.0, thickness);
        if (cap.shape.isNull()) return refuse(error, "the kernel could not make the end cap");
        if (position == 1) {
            const auto whole = movedOutline(section->outer, 0.01);
            const Shape waste = whole ? kernel.extrude({*whole}, cap.frame, 0.0, thickness + 0.01) : Shape{};
            if (waste.isNull()) return refuse(error, "the bar could not be cut shorter for the cap");
            for (WeldBody& bar : bodies) {
                const Shape less = bar.kind == WeldBody::Kind::Bar ? kernel.cut(bar.shape, waste) : Shape{};
                if (!less.isNull() && kernel.volume(less) > 1e-6 && kernel.volume(less) < kernel.volume(bar.shape) - 1e-6) bar.shape = less;
            }
            body = kernel.cut(body, waste);
        }
        plateSize(cap, *outline);
        caps.push_back(std::move(cap));
    }
    std::vector<Shape> all;
    for (const WeldBody& cap : caps) all.push_back(cap.shape);
    const Shape whole = body.isNull() ? Shape{} : kernel.fuseAll(body, all);
    if (whole.isNull()) return refuse(error, "could not be united with the body");
    shape = whole;
    bodies.insert(bodies.end(), caps.begin(), caps.end());
    made.insert(made.end(), all.begin(), all.end());
    return true;
}

bool addGussets(Kernel& kernel, const core::Feature& feature, std::vector<WeldBody>& bodies, Shape& shape, std::vector<Shape>& made, std::string& error) {
    if (!kernel.isExact()) return refuse(error, "building the body needs Open CASCADE, which this build does not have");
    const double thickness = param(feature, kParamThickness, 0.0), toe = std::max(param(feature, kParamToe, 0.0), 0.0), notch = std::max(param(feature, kParamNotch, 0.0), 0.0);
    const double legs[2] = {param(feature, kParamLeg1, 0.0), param(feature, kParamLeg2, param(feature, kParamLeg1, 0.0))};
    const int count = std::clamp(static_cast<int>(std::lround(param(feature, kParamCount, 1.0))), 1, 100);
    if (thickness <= 0.0 || legs[0] <= 0.0 || legs[1] <= 0.0) return refuse(error, "the thickness and the legs must be greater than zero");
    if (toe >= std::min(legs[0], legs[1]) || notch >= std::min(legs[0], legs[1])) return refuse(error, "the toe and the notch must be smaller than the legs");
    if (shape.isNull() || feature.faces.size() != 2) return refuse(error, "needs two flat faces that meet in a corner");
    const Mesh mesh = kernel.tessellate(shape);
    const auto a = flatFace(mesh, feature.faces[0]), b = flatFace(mesh, feature.faces[1]);
    if (!a || !b) return refuse(error, "needs two flat faces that meet in a corner");
    Vec line = cross(a->normal, b->normal);
    if (length(line) < std::sin(5.0 * kPi / 180.0)) return refuse(error, "the two faces are parallel: a gusset stands in a corner");
    const double sine = length(line);
    line = unit(line);
    // A point where the two planes meet.
    const double da = dot(a->normal, a->point), db = dot(b->normal, b->point), c = dot(a->normal, b->normal);
    const Vec on = add(Vec{a->normal[0] * (da - db * c) / (sine * sine), a->normal[1] * (da - db * c) / (sine * sine), a->normal[2] * (da - db * c) / (sine * sine)},
                       b->normal, (db - da * c) / (sine * sine));
    // Along each face away from the corner, and into the open.
    const auto away = [&](const FlatFace& face, const FlatFace& other) {
        Vec way = unit(cross(face.normal, line));
        double sum = 0.0;
        for (const Vec& p : face.corners) sum += dot(sub(p, on), way);
        if (sum < 0.0) way = {-way[0], -way[1], -way[2]};
        return std::make_pair(way, dot(way, other.normal) > 1e-6);
    };
    const auto [u, openA] = away(*a, *b);
    const auto [v, openB] = away(*b, *a);
    if (!openA || !openB) return refuse(error, "the two faces do not look at each other: a gusset stands in an inside corner");
    double low = -1e30, high = 1e30;
    for (const FlatFace* face : {&*a, &*b}) {
        double l = 1e30, h = -1e30;
        for (const Vec& p : face->corners) l = std::min(l, dot(sub(p, on), line)), h = std::max(h, dot(sub(p, on), line));
        low = std::max(low, l), high = std::min(high, h);
    }
    if (high - low <= 1e-6) return refuse(error, "the two faces do not lie next to each other");
    const double spacing = param(feature, kParamSpacing, 0.0);
    if (count > 1 && spacing < thickness) return refuse(error, "the gussets must stand farther apart than they are thick");
    const double middle = (low + high) / 2.0 + param(feature, kParamOffset, 0.0);
    std::vector<WeldBody> plates;
    std::vector<Shape> all;
    for (int i = 0; i < count; ++i) {
        const double at = middle + (i - (count - 1) / 2.0) * spacing;
        if (at - thickness / 2.0 < low - 1e-6 || at + thickness / 2.0 > high + 1e-6) return refuse(error, "a gusset stands beside the faces: they are not that wide");
        WeldBody plate;
        plate.kind = WeldBody::Kind::Gusset, plate.feature = feature.id, plate.thickness = thickness;
        const auto frame = core::makeFrame(add(on, line, at - thickness / 2.0), u, cross(line, u));
        if (!frame) return refuse(error, "the kernel could not make the gusset");
        plate.frame = *frame;
        const auto place = [&](const Vec& p) { return Point2{dot(p, frame->x), dot(p, frame->y)}; };
        std::vector<Vec> corners;
        if (notch > 0.0) corners = {Vec{v[0] * notch, v[1] * notch, v[2] * notch}, Vec{u[0] * notch, u[1] * notch, u[2] * notch}};
        else corners = {Vec{0, 0, 0}};
        const Vec tip = {u[0] * legs[0], u[1] * legs[0], u[2] * legs[0]}, top = {v[0] * legs[1], v[1] * legs[1], v[2] * legs[1]};
        corners.push_back(tip);
        if (toe > 0.0) corners.push_back(add(tip, a->normal, toe)), corners.push_back(add(top, b->normal, toe));
        corners.push_back(top);
        core::Profile outline;
        for (const Vec& p : corners) outline.outer.points.push_back(place(p));
        double area = 0.0;
        for (std::size_t p = 0, q = corners.size() - 1; p < corners.size(); q = p++) area += outline.outer.points[q].x * outline.outer.points[p].y - outline.outer.points[p].x * outline.outer.points[q].y;
        if (area < 0.0) std::reverse(outline.outer.points.begin(), outline.outer.points.end());
        plate.shape = plate.hull = kernel.extrude({outline}, plate.frame, 0.0, thickness);
        if (plate.shape.isNull()) return refuse(error, "the kernel could not make the gusset");
        plateSize(plate, outline);
        all.push_back(plate.shape);
        plates.push_back(std::move(plate));
    }
    const Shape whole = kernel.fuseAll(shape, all);
    if (whole.isNull()) return refuse(error, "could not be united with the body");
    shape = whole;
    bodies.insert(bodies.end(), plates.begin(), plates.end());
    made.insert(made.end(), all.begin(), all.end());
    return true;
}

namespace {

core::Transform placed(const core::SketchFrame& f, const Vec& origin) {
    core::Transform t;
    for (std::size_t r = 0; r < 3; ++r) t.m[r * 4] = f.x[r], t.m[r * 4 + 1] = f.y[r], t.m[r * 4 + 2] = f.normal[r], t.m[r * 4 + 3] = origin[r];
    return t;
}

// What a piece is known by, in its own axes about the middle of its box: compared to tell equal ones.
struct Mark {
    core::Transform home;          // from its own axes to where it stands
    double volume = 0.0, area = 0.0, size[3] = {0, 0, 0};
    Vec centre{};
    std::vector<Vec> points;
};
Mark markOf(Kernel& kernel, const WeldBody& piece) {
    Mark mark;
    const Mesh mesh = kernel.tessellate(piece.shape);
    const core::Transform back = placed(piece.frame, piece.frame.origin).inverse();
    double low[3] = {1e30, 1e30, 1e30}, high[3] = {-1e30, -1e30, -1e30};
    const bool round = piece.kind == WeldBody::Kind::Bar && isRound(piece.profile.kind);
    for (const std::vector<float>& edge : mesh.edges) {
        std::vector<Vec> points;
        for (std::size_t i = 0; i + 2 < edge.size(); i += 3) points.push_back(back.apply({edge[i], edge[i + 1], edge[i + 2]}));
        if (points.empty()) continue;
        for (const Vec& p : points)
            for (std::size_t k = 0; k < 3; ++k) low[k] = std::min(low[k], p[k]), high[k] = std::max(high[k], p[k]);
        // A round bar's seam lies wherever the bar was started: it says nothing about its shape.
        if (round) continue;
        mark.points.push_back(points.front());
        mark.points.push_back(points.back());
    }
    if (mark.points.empty() && low[0] > high[0]) low[0] = low[1] = low[2] = high[0] = high[1] = high[2] = 0.0;
    const bool bar = piece.kind == WeldBody::Kind::Bar;
    // Across, a bar is measured from its axis: what was cut off its side does not move it.
    const Vec middle = {bar ? 0.0 : (low[0] + high[0]) / 2.0, bar ? 0.0 : (low[1] + high[1]) / 2.0, (low[2] + high[2]) / 2.0};
    for (Vec& p : mark.points) p = sub(p, middle);
    for (std::size_t k = 0; k < 3; ++k) mark.size[k] = high[k] - low[k];
    mark.home = placed(piece.frame, piece.frame.origin) * core::Transform::translation(middle[0], middle[1], middle[2]);
    const ShapeProperties values = kernel.properties(piece.shape);
    mark.volume = values.volume, mark.area = values.area;
    mark.centre = mark.home.inverse().apply({values.center[0], values.center[1], values.center[2]});
    return mark;
}
// How the first is turned in its own axes to be the second; nothing when they differ.
std::optional<core::Transform> turnedInto(const Mark& a, const Mark& b) {
    const auto close = [](double x, double y, double by) { return std::abs(x - y) <= by; };
    if (!close(a.volume, b.volume, 1e-5 * a.volume + 0.01) || !close(a.area, b.area, 1e-5 * a.area + 0.01) || a.points.size() != b.points.size() || !close(a.size[2], b.size[2], 0.01)) return std::nullopt;
    for (int flip = 0; flip < 2; ++flip)
        for (int k = 0; k < 4; ++k) {
            core::Transform t = core::Transform::rotation(0, 0, 1, k * kPi / 2.0);
            if (flip == 1) t = t * core::Transform::rotation(1, 0, 0, kPi);
            const auto near = [](const Vec& p, const Vec& q, double by) { return length(sub(p, q)) <= by; };
            if (!near(t.apply(a.centre), b.centre, 0.02)) continue;
            bool all = true;
            for (const Vec& p : a.points) {
                const Vec moved = t.apply(p);
                if (std::none_of(b.points.begin(), b.points.end(), [&](const Vec& q) { return near(moved, q, 0.02); })) {
                    all = false;
                    break;
                }
            }
            if (all) return t;
        }
    return std::nullopt;
}

double rounded(double value) { return std::round(value * 100.0) / 100.0; }

std::string numberText(double value) {
    char text[32];
    std::snprintf(text, sizeof text, "%.6g", rounded(value));
    return text;
}

double wallOf(const WeldBody& piece) {
    if (piece.kind != WeldBody::Kind::Bar) return piece.thickness > 0.0 ? piece.thickness : 1e30;
    const core::MemberProfile& p = piece.profile;
    switch (p.kind) {
        case core::MemberKind::RoundBar: return p.width / 2.0;
        case core::MemberKind::FlatBar: return std::min(p.width, p.height);
        case core::MemberKind::IBeam:
        case core::MemberKind::Channel: return std::min(p.wall, p.flange);
        default: return p.wall;
    }
}

}  // namespace

std::string sizeText(const WeldItem& item) {
    if (item.kind == WeldBody::Kind::Bar) return core::sizeText(item.profile);
    if (item.kind == WeldBody::Kind::Other) return numberText(item.size[0]) + " x " + numberText(item.size[1]) + " x " + numberText(item.thickness);
    return numberText(item.size[0]) + " x " + numberText(item.size[1]) + " x " + numberText(item.thickness);
}

const char* kindName(const WeldItem& item) {
    switch (item.kind) {
        case WeldBody::Kind::Bar: return core::memberKindName(item.profile.kind);
        case WeldBody::Kind::EndCap: return "End cap";
        case WeldBody::Kind::Gusset: return "Gusset";
        case WeldBody::Kind::Other: return "Other part";
    }
    return "";
}

std::vector<std::string> weldNames(const WeldList& list, const std::function<std::string(const char*)>& say) {
    std::vector<std::string> names;
    for (const WeldItem& item : list.items) {
        std::string name = std::to_string(names.size() + 1) + " " + (say ? say(kindName(item)) : std::string(kindName(item))) + " " + sizeText(item);
        if (item.kind == WeldBody::Kind::Bar) name += " - " + numberText(item.length);
        names.push_back(std::move(name));
    }
    return names;
}

WeldList weldList(Kernel& kernel, const core::Document& document) {
    WeldList list;
    if (!kernel.isExact()) return list;
    BuildResult built = buildModel(kernel, document);
    if (built.bodies.empty() || built.shape.isNull()) return list;
    list.pieces = std::move(built.bodies);
    // Anything else that worked on the body: the pieces are what is left of them in it, and what
    // was added is a piece too.
    bool others = false;
    for (const core::Feature& feature : document.features()) {
        if (!document.isActive(feature.id)) continue;
        switch (feature.type) {
            case core::FeatureType::Origin:
            case core::FeatureType::Plane:
            case core::FeatureType::Sketch:
            case core::FeatureType::StructuralMember:
            case core::FeatureType::EndCap:
            case core::FeatureType::Gusset: break;
            default: others = true;
        }
    }
    if (others) {
        std::vector<WeldBody> kept;
        std::vector<Shape> known;
        for (WeldBody& piece : list.pieces) {
            const Shape left = kernel.common(piece.shape, built.shape);
            if (!left.isNull() && kernel.volume(left) > 1e-3 && kernel.volume(left) < kernel.volume(piece.shape) * (1.0 - 1e-9)) piece.shape = left;
            else if (!left.isNull() && kernel.volume(left) <= 1e-3) continue;
            known.push_back(piece.shape);
            kept.push_back(std::move(piece));
        }
        list.pieces = std::move(kept);
        Shape rest = built.shape;
        for (const Shape& each : known) {
            const Shape less = rest.isNull() ? Shape{} : kernel.cut(rest, each);
            rest = less;
        }
        for (int guard = 0; guard < 300 && !rest.isNull() && kernel.volume(rest) > 1.0; ++guard) {
            const Mesh mesh = kernel.tessellate(rest);
            Shape piece;
            for (std::size_t t = 0; t < mesh.triangleFace.size() && piece.isNull(); ++t) {
                const std::size_t v = static_cast<std::size_t>(mesh.indices[t * 3]) * 3;
                piece = kernel.pieceAt(rest, {mesh.positions[v], mesh.positions[v + 1], mesh.positions[v + 2]});
            }
            if (piece.isNull()) piece = rest;
            const double volume = kernel.volume(piece);
            const Shape less = kernel.cut(rest, piece);
            if (volume > 1.0) {
                WeldBody other;
                other.kind = WeldBody::Kind::Other, other.shape = other.hull = piece;
                list.pieces.push_back(std::move(other));
            }
            if (less.isNull() || kernel.volume(less) > kernel.volume(rest) - volume / 2.0) break;
            rest = less;
        }
    }
    const double density = core::densityOf(document.appearance()) > 0.0 ? core::densityOf(document.appearance()) : 7850.0;
    std::vector<Mark> marks;       // of the first of every item
    for (std::size_t i = 0; i < list.pieces.size(); ++i) {
        const WeldBody& piece = list.pieces[i];
        const Mark mark = markOf(kernel, piece);
        // A bar lies along X as a part of its own, with the way across it upright.
        const core::Transform lying = piece.kind == WeldBody::Kind::Bar ? core::Transform::rotation(0, 1, 0, kPi / 2.0) : core::Transform{};
        bool found = false;
        for (std::size_t k = 0; k < list.items.size() && !found; ++k) {
            WeldItem& item = list.items[k];
            if (item.kind != piece.kind || (piece.kind == WeldBody::Kind::Bar && core::sizeText(item.profile) != core::sizeText(piece.profile))) continue;
            const auto turn = turnedInto(marks[k], mark);
            if (!turn) continue;
            item.pieces.push_back(i);
            item.places.push_back(mark.home * *turn * lying.inverse());
            found = true;
        }
        if (found) continue;
        WeldItem item;
        item.kind = piece.kind, item.profile = piece.profile, item.thickness = piece.thickness;
        item.size[0] = piece.size[0], item.size[1] = piece.size[1];
        if (piece.kind == WeldBody::Kind::Bar) item.length = rounded(mark.size[2]);
        if (piece.kind == WeldBody::Kind::Other) {
            double size[3] = {mark.size[0], mark.size[1], mark.size[2]};
            std::sort(size, size + 3);
            item.size[0] = size[2], item.size[1] = size[1], item.thickness = size[0];
        }
        const int low = piece.angle[0] <= piece.angle[1] ? 0 : 1;
        item.angle[0] = piece.angle[low], item.angle[1] = piece.angle[1 - low];
        item.shaped[0] = piece.shaped[low], item.shaped[1] = piece.shaped[1 - low];
        item.mass = mark.volume * density * 1e-9;
        item.shape = kernel.transformed(piece.shape, lying * mark.home.inverse());
        item.pieces.push_back(i);
        item.places.push_back(mark.home * lying.inverse());
        list.items.push_back(std::move(item));
        marks.push_back(mark);
    }
    std::stable_sort(list.items.begin(), list.items.end(), [](const WeldItem& a, const WeldItem& b) {
        const auto key = [](const WeldItem& i) {
            const bool bar = i.kind == WeldBody::Kind::Bar;
            return std::make_tuple(static_cast<int>(i.kind), bar ? static_cast<int>(i.profile.kind) : 0, bar ? -i.profile.width : 0.0, bar ? -i.profile.height : 0.0, bar ? -i.profile.wall : 0.0,
                                   bar ? -i.length : -i.size[0]);
        };
        return key(a) < key(b);
    });
    for (const WeldItem& item : list.items) list.mass += item.mass * static_cast<double>(item.pieces.size());
    return list;
}

std::vector<WeldSeam> weldSeams(Kernel& kernel, const WeldList& list, double throat) {
    std::vector<WeldSeam> seams;
    std::vector<std::optional<std::array<double, 6>>> boxes;
    for (const WeldBody& piece : list.pieces) boxes.push_back(kernel.boundingBox(piece.shape));
    for (std::size_t a = 0; a < list.pieces.size(); ++a)
        for (std::size_t b = a + 1; b < list.pieces.size(); ++b) {
            if (!boxes[a] || !boxes[b]) continue;
            bool apart = false;
            for (std::size_t k = 0; k < 3; ++k) apart = apart || (*boxes[a])[k] > (*boxes[b])[k + 3] + 0.01 || (*boxes[b])[k] > (*boxes[a])[k + 3] + 0.01;
            if (apart) continue;
            WeldSeam fillet, butt;
            fillet.a = butt.a = a, fillet.b = butt.b = b, butt.fillet = false;
            std::vector<Kernel::ContactEdge> edges = kernel.contactEdges(list.pieces[a].shape, list.pieces[b].shape);
            // A bar that ends on the side of a rectangular tube is welded round its whole end: over
            // the tube's rounded corners the weld fills the gap.
            const auto endsHere = [&](std::size_t k) {
                const WeldBody& piece = list.pieces[k];
                return piece.kind == WeldBody::Kind::Bar && !edges.empty() && std::abs(dot(edges.front().normals.front(), piece.frame.normal)) > 0.3;
            };
            const bool endsA = endsHere(a), endsB = endsHere(b);
            if (endsA && !endsB && !list.pieces[b].sharp.isNull()) edges = kernel.contactEdges(list.pieces[a].shape, list.pieces[b].sharp);
            if (endsB && !endsA && !list.pieces[a].sharp.isNull()) edges = kernel.contactEdges(list.pieces[a].sharp, list.pieces[b].shape);
            for (Kernel::ContactEdge& edge : edges) {
                const std::size_t m = edge.points.size() / 2;
                const Vec at = edge.points.size() == 2 ? Vec{(edge.points[0][0] + edge.points[1][0]) / 2.0, (edge.points[0][1] + edge.points[1][1]) / 2.0, (edge.points[0][2] + edge.points[1][2]) / 2.0}
                                                       : edge.points[m];
                // Just outside the edge on either side of the shared face: open air there is where
                // the torch goes. Inside a hollow bar there is none.
                bool open[2];
                for (int side = 0; side < 2; ++side) {
                    const Vec p = add(add(at, edge.outs[m], 0.05), edge.normals[m], side == 0 ? 0.05 : -0.05);
                    open[side] = true;
                    for (std::size_t k = 0; k < list.pieces.size() && open[side]; ++k) {
                        bool near = boxes[k].has_value();
                        for (std::size_t d = 0; d < 3 && near; ++d) near = p[d] >= (*boxes[k])[d] && p[d] <= (*boxes[k])[d + 3];
                        if (near && !kernel.pieceAt(list.pieces[k].sharp.isNull() || (k == a && endsA) || (k == b && endsB) ? list.pieces[k].hull : list.pieces[k].sharp, p).isNull()) open[side] = false;
                    }
                }
                if (!open[0] && !open[1]) continue;
                if (open[0] == open[1]) {
                    butt.length += edge.length, butt.edges.push_back(std::move(edge));
                } else {
                    // The normals look into the open side.
                    if (!open[0])
                        for (Vec& n : edge.normals) n = {-n[0], -n[1], -n[2]};
                    fillet.length += edge.length, fillet.edges.push_back(std::move(edge));
                }
            }
            const double wall = std::min(wallOf(list.pieces[a]), wallOf(list.pieces[b])), thin = wall < 1e29 ? wall : 3.0;
            fillet.throat = throat > 0.0 ? throat : std::max(std::floor(0.7 * thin * 2.0 + 1e-9) / 2.0, std::min(thin, 2.0));
            butt.throat = thin;
            if (!fillet.edges.empty()) seams.push_back(std::move(fillet));
            if (!butt.edges.empty()) seams.push_back(std::move(butt));
        }
    return seams;
}

std::vector<WeldRow> weldRows(const WeldList& list, const std::vector<WeldSeam>& seams) {
    std::vector<std::size_t> item(list.pieces.size(), 0);
    for (std::size_t i = 0; i < list.items.size(); ++i)
        for (const std::size_t piece : list.items[i].pieces) item[piece] = i;
    std::vector<WeldRow> rows;
    for (const WeldSeam& seam : seams) {
        const std::size_t a = std::min(item[seam.a], item[seam.b]), b = std::max(item[seam.a], item[seam.b]);
        const auto same = std::find_if(rows.begin(), rows.end(), [&](const WeldRow& r) {
            return r.itemA == a && r.itemB == b && r.fillet == seam.fillet && std::abs(r.throat - seam.throat) < 1e-6 && std::abs(r.length - seam.length) < 0.05;
        });
        if (same != rows.end()) ++same->count;
        else rows.push_back({a, b, seam.fillet, seam.throat, rounded(seam.length), 1});
    }
    std::stable_sort(rows.begin(), rows.end(), [](const WeldRow& p, const WeldRow& q) { return std::make_pair(p.itemA, p.itemB) < std::make_pair(q.itemA, q.itemB); });
    return rows;
}

double weldMetal(const std::vector<WeldSeam>& seams) {
    double volume = 0.0;
    // A fillet: an even triangle as high as the throat. A butt weld: a V of 60 degrees through the wall.
    for (const WeldSeam& seam : seams) volume += seam.throat * seam.throat * (seam.fillet ? 1.0 : std::tan(kPi / 6.0)) * seam.length;
    return volume * 7850.0 * 1e-9;
}

Shape weldBeads(Kernel& kernel, const WeldList& list, const std::vector<WeldSeam>& seams) {
    std::vector<Shape> beads;
    for (const WeldSeam& seam : seams) {
        if (!seam.fillet) continue;
        const double leg = seam.throat * std::sqrt(2.0);
        for (const Kernel::ContactEdge& edge : seam.edges)
            for (std::size_t i = 0; i + 1 < edge.points.size(); ++i) {
                const Vec from = edge.points[i], way = sub(edge.points[i + 1], from);
                const double run = length(way);
                if (run < 1e-6) continue;
                const Vec out = edge.outs[i];
                Vec up = edge.normals[i];
                // Along the side of a leaning bar rather than square to the face it stands on.
                for (const std::size_t k : {seam.a, seam.b}) {
                    const WeldBody& piece = list.pieces[k];
                    if (piece.kind != WeldBody::Kind::Bar) continue;
                    const double lean = dot(piece.frame.normal, up);
                    if (std::abs(lean) > 0.3 && std::abs(lean) < 0.999) up = lean > 0.0 ? piece.frame.normal : Vec{-piece.frame.normal[0], -piece.frame.normal[1], -piece.frame.normal[2]};
                }
                const Vec along = unit(way);
                up = unit(add(up, along, -dot(up, along)));
                const auto frame = core::makeFrame(from, out, cross(along, out));
                if (!frame) continue;
                core::Profile bead;
                bead.outer.points = {{0.0, 0.0}, {leg * dot(out, frame->x), leg * dot(out, frame->y)}, {leg * dot(up, frame->x), leg * dot(up, frame->y)}};
                const auto& p = bead.outer.points;
                if (p[1].x * p[2].y - p[1].y * p[2].x < 0.0) std::swap(bead.outer.points[1], bead.outer.points[2]);
                const Shape one = kernel.extrude({bead}, *frame, 0.0, run);
                if (!one.isNull()) beads.push_back(one);
            }
    }
    return beads.empty() ? Shape{} : kernel.compound(beads);
}

std::vector<WeldCutting> weldCutting(const core::Document& document, const WeldList& list, const std::vector<std::string>& names, const std::vector<double>& stock, double saw) {
    const double density = core::densityOf(document.appearance()) > 0.0 ? core::densityOf(document.appearance()) : 7850.0;
    std::vector<WeldCutting> out;
    std::map<std::string, std::vector<core::BarNeed>> needs;
    std::vector<std::string> order;
    for (std::size_t i = 0; i < list.items.size(); ++i) {
        const WeldItem& item = list.items[i];
        if (item.kind != WeldBody::Kind::Bar) continue;
        const std::string key = std::to_string(static_cast<int>(item.profile.kind)) + " " + core::sizeText(item.profile);
        if (needs.count(key) == 0) {
            WeldCutting one;
            one.profile = item.profile, one.profile.turn = 0.0;
            if (const auto section = core::memberSection(one.profile)) {
                const double area = core::sectionValues(*section).area;
                one.massPerMetre = area * density * 1e-6;
            }
            out.push_back(one);
            order.push_back(key);
        }
        needs[key].push_back({i < names.size() ? names[i] : std::to_string(i + 1), item.length, static_cast<int>(item.pieces.size())});
    }
    for (std::size_t i = 0; i < out.size(); ++i) out[i].bars = core::cutBars(needs[order[i]], stock.empty() ? std::vector<double>{6000.0} : stock, saw);
    return out;
}

bool saveWeldAssembly(Kernel& kernel, const core::Document& document, const WeldList& list, const std::vector<std::string>& names, const Shape& beads, const std::string& beadsName,
                      const std::string& target, const std::function<bool(const core::Document&, const std::string&, std::string&)>& save, core::Document& assembly, std::string& error) {
    namespace fs = std::filesystem;
    const auto pathOf = [](const std::string& text) { return fs::path(std::u8string(text.begin(), text.end())); };
    const auto textOf = [](const fs::path& path) {
        const std::u8string text = path.u8string();
        return std::string(text.begin(), text.end());
    };
    if (list.items.empty()) return refuse(error, "the part has no welded frame");
    std::error_code failed;
    const fs::path whole = fs::absolute(pathOf(target), failed), folder = whole.parent_path() / pathOf(textOf(whole.stem()) + ".parts");
    fs::create_directories(folder, failed);
    if (!fs::is_directory(folder)) return refuse(error, "the folder could not be made: " + textOf(folder));
    std::set<std::string> used;
    const auto write = [&](const std::string& name, const Shape& shape, const std::map<std::string, std::string>& properties, std::string& file) {
        std::string safe;
        for (const char c : name) safe += std::string("<>:\"/\\|?*").find(c) != std::string::npos || static_cast<unsigned char>(c) < 32 ? '_' : c;
        while (!safe.empty() && (safe.back() == '.' || safe.back() == ' ')) safe.pop_back();
        std::string one = safe.empty() ? "Part" : safe;
        for (int k = 2; !used.insert(one).second; ++k) one = safe + " (" + std::to_string(k) + ")";
        file = textOf(folder / pathOf(one));
        if (!kernel.exportBrep(shape, file + ".brep")) return refuse(error, "the file could not be written: " + file + ".brep");
        core::Document part(core::DocumentType::Part, name);
        core::Feature body;
        body.type = core::FeatureType::Import, body.path = file + ".brep";
        part.addFeature(std::move(body));
        part.setAppearance(document.appearance());
        part.setProperties(properties);
        file += ".ctrl3d";
        return save(part, file, error);
    };
    core::Document made(core::DocumentType::Assembly, textOf(whole.stem()));
    for (std::size_t i = 0; i < list.items.size(); ++i) {
        const WeldItem& item = list.items[i];
        const std::string name = i < names.size() ? names[i] : std::to_string(i + 1);
        std::string file;
        if (!write(name, item.shape, {{"description", sizeText(item)}}, file)) return false;
        for (std::size_t k = 0; k < item.places.size(); ++k) {
            core::Component one;
            one.path = file, one.placement = item.places[k], one.fixed = true;
            one.name = name + " <" + std::to_string(k + 1) + ">";
            made.addComponent(std::move(one));
        }
    }
    if (!beads.isNull()) {
        std::string file;
        if (!write(beadsName, beads, {}, file)) return false;
        core::Component one;
        one.path = file, one.fixed = true, one.name = beadsName + " <1>";
        made.addComponent(std::move(one));
    }
    if (!save(made, textOf(whole), error)) return false;
    assembly = std::move(made);
    return true;
}

}  // namespace ctrl3d::geom
