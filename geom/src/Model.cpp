#include "ctrl3d/geom/Model.h"
#include "ctrl3d/geom/GearShape.h"

#include "ctrl3d/geom/SketchFollow.h"
#include "ctrl3d/core/SheetMetal.h"
#include "ctrl3d/core/Toolbox.h"
#include "ctrl3d/core/Weldment.h"

#include <algorithm>
#include <memory>
#include <filesystem>
#include <array>
#include <functional>
#include <cmath>
#include <map>
#include <optional>
#include <string>

namespace ctrl3d::geom {
namespace {

constexpr double kThroughAll = 1.0e5;  // mm; longer than any part

double param(const core::Feature& feature, const char* key, double fallback) {
    const auto it = feature.params.find(key);
    return it == feature.params.end() ? fallback : it->second;
}

}  // namespace

std::vector<core::FeatureId> sketchesOf(const core::Feature& feature) {
    if (feature.type != core::FeatureType::Extrude && feature.type != core::FeatureType::Cut &&
        feature.type != core::FeatureType::Revolve && feature.type != core::FeatureType::Hole &&
        feature.type != core::FeatureType::Sweep && feature.type != core::FeatureType::Loft &&
        feature.type != core::FeatureType::Rib && feature.type != core::FeatureType::BaseFlange &&
        feature.type != core::FeatureType::StructuralMember && feature.type != core::FeatureType::Thread &&
        feature.type != core::FeatureType::SketchedBend && feature.type != core::FeatureType::Form) {
        return {};
    }
    if (!feature.sketches.empty()) {
        return feature.sketches;
    }
    const auto it = feature.params.find(kParamSketch);
    if (it == feature.params.end()) {
        return {};
    }
    return {static_cast<core::FeatureId>(it->second)};
}

std::vector<core::Point2> holeSection(const core::Feature& feature, std::string& error, double reach) {
    std::vector<core::Point2> outline;
    const double radius = param(feature, kParamDiameter, 0.0) / 2.0;
    const bool through = param(feature, kParamThrough, 0.0) != 0.0;
    const double depth = through ? kThroughAll : param(feature, kParamDepth, 0.0);
    const int type = static_cast<int>(std::lround(param(feature, kParamHoleType, 0.0)));
    const double headRadius = param(feature, kParamHeadDiameter, 0.0) / 2.0;
    if (radius <= 0.0) {
        error = "the diameter must be greater than zero";
        return outline;
    }
    if (depth <= 0.0) {
        error = "the depth must be greater than zero";
        return outline;
    }
    // Round the axis and down the wall, counter-clockwise seen from the front:
    // bottom on the axis, bottom at the wall, up the wall, the head, the top.
    outline.push_back({0.0, -depth});
    outline.push_back({radius, -depth});
    if (type == 1 || type == 2) {
        double headDepth = param(feature, kParamHeadDepth, 0.0);
        if (type == 2) {
            const double angle = param(feature, kParamHeadAngle, 90.0);
            if (angle <= 0.0 || angle >= 180.0) {
                error = "the countersink angle must be between 0 and 180 degrees";
                outline.clear();
                return outline;
            }
            headDepth = (headRadius - radius) / std::tan(angle * 3.14159265358979323846 / 360.0);
        }
        if (headRadius <= radius) {
            error = "the head must be wider than the hole";
            outline.clear();
            return outline;
        }
        if (headDepth <= 0.0 || headDepth >= depth) {
            error = "the head must be shallower than the hole";
            outline.clear();
            return outline;
        }
        outline.push_back({radius, -headDepth});
        if (type == 1) {
            outline.push_back({headRadius, -headDepth});
        }
        outline.push_back({headRadius, 0.0});
    } else {
        outline.push_back({radius, 0.0});
    }
    outline.push_back({0.0, 0.0});

    // A tapped hole: the wall between the bottom and the head becomes a
    // thread. 'diameter' is then the nominal size of the thread.
    const double pitch = param(feature, kParamPitch, 0.0);
    if (pitch > 0.0) {
        if (pitch >= radius) {
            error = "the pitch of the thread is too coarse for the hole";
            outline.clear();
            return outline;
        }
        const double top = outline[2].y;
        // Through everything, the thread runs as deep as the body is large
        // (but not without end); below it the hole is the tap drill.
        double threaded = top + depth;
        if (through) {
            threaded = std::min(reach > 0.0 ? reach : 200.0 * pitch, 400.0 * pitch);
        }
        const double bottom = top - threaded;
        const std::vector<core::Point2> wall = core::threadWall(2.0 * radius, pitch, bottom, top, true);
        std::vector<core::Point2> tapped = {{0.0, -depth}, {wall.front().x, -depth}};
        // Up the thread; the last point of the wall is on the crest at the
        // top, where the outline goes on to the full radius.
        tapped.insert(tapped.end(), bottom > -depth + 1e-9 ? wall.begin() : wall.begin() + 1, wall.end());
        tapped.insert(tapped.end(), outline.begin() + 2, outline.end());
        outline = std::move(tapped);
    }
    return outline;
}

std::vector<core::Transform> patternPlacements(const core::Feature& feature, std::string& error) {
    using core::Transform;
    std::vector<Transform> placements;
    const auto vector = [&](const char* prefix, std::array<double, 3> fallback) {
        const std::string name(prefix);
        return std::array<double, 3>{param(feature, (name + "X").c_str(), fallback[0]),
                                     param(feature, (name + "Y").c_str(), fallback[1]),
                                     param(feature, (name + "Z").c_str(), fallback[2])};
    };
    const auto unit = [](std::array<double, 3>& v) {
        const double length = std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
        if (length < 1e-12) {
            return false;
        }
        for (double& value : v) {
            value /= length;
        }
        return true;
    };
    const int limit = 2000;
    if (feature.type == core::FeatureType::LinearPattern) {
        std::array<double, 3> first = vector("dir", {1, 0, 0});
        std::array<double, 3> second = vector("dir2", {0, 0, 0});
        const int count = static_cast<int>(std::lround(param(feature, kParamCount, 2.0)));
        int count2 = static_cast<int>(std::lround(param(feature, kParamCount2, 1.0)));
        const double spacing = param(feature, kParamSpacing, 0.0);
        const double spacing2 = param(feature, kParamSpacing2, 0.0);
        if (!unit(first)) {
            error = "the direction has no length";
            return placements;
        }
        if (count2 > 1 && !unit(second)) {
            error = "the second direction has no length";
            return placements;
        }
        if (count < 1 || count2 < 1 || count * count2 < 2) {
            error = "needs at least two instances";
            return placements;
        }
        if (count * count2 > limit) {
            error = "too many instances";
            return placements;
        }
        if ((count > 1 && std::abs(spacing) < 1e-9) || (count2 > 1 && std::abs(spacing2) < 1e-9)) {
            error = "the spacing must not be zero";
            return placements;
        }
        for (int j = 0; j < count2; ++j) {
            for (int i = 0; i < count; ++i) {
                if (i == 0 && j == 0) {
                    continue;
                }
                const double a = i * spacing, b = j * spacing2;
                placements.push_back(Transform::translation(first[0] * a + second[0] * b,
                                                            first[1] * a + second[1] * b,
                                                            first[2] * a + second[2] * b));
            }
        }
    } else if (feature.type == core::FeatureType::CircularPattern) {
        std::array<double, 3> axis = vector("dir", {0, 0, 1});
        const std::array<double, 3> point = vector("point", {0, 0, 0});
        const int count = static_cast<int>(std::lround(param(feature, kParamCount, 2.0)));
        const double degrees = param(feature, kParamAngle, 360.0);
        if (!unit(axis)) {
            error = "the axis has no direction";
            return placements;
        }
        if (count < 2) {
            error = "needs at least two instances";
            return placements;
        }
        if (count > limit) {
            error = "too many instances";
            return placements;
        }
        if (std::abs(degrees) < 1e-9 || std::abs(degrees) > 360.0 + 1e-9) {
            error = "the angle must be between 0 and 360 degrees";
            return placements;
        }
        const double pi = 3.14159265358979323846;
        const bool full = std::abs(degrees) > 360.0 - 1e-9;
        const double step = degrees * pi / 180.0 / (full ? count : count - 1);
        for (int i = 1; i < count; ++i) {
            placements.push_back(Transform::translation(point[0], point[1], point[2]) *
                                 Transform::rotation(axis[0], axis[1], axis[2], step * i) *
                                 Transform::translation(-point[0], -point[1], -point[2]));
        }
    } else if (feature.type == core::FeatureType::Mirror) {
        std::array<double, 3> n = vector("dir", {1, 0, 0});
        const std::array<double, 3> point = vector("point", {0, 0, 0});
        if (!unit(n)) {
            error = "the mirror plane has no normal";
            return placements;
        }
        // x' = x - 2 n (n . (x - p))
        const double along = n[0] * point[0] + n[1] * point[1] + n[2] * point[2];
        Transform mirror;
        for (int row = 0; row < 3; ++row) {
            for (int column = 0; column < 3; ++column) {
                mirror.m[static_cast<std::size_t>(row * 4 + column)] =
                    (row == column ? 1.0 : 0.0) - 2.0 * n[static_cast<std::size_t>(row)] *
                                                      n[static_cast<std::size_t>(column)];
            }
            mirror.m[static_cast<std::size_t>(row * 4 + 3)] = 2.0 * along * n[static_cast<std::size_t>(row)];
        }
        placements.push_back(mirror);
    }
    return placements;
}

namespace {

// The sheet a base flange made.
struct Flange {
    const core::Feature* feature = nullptr;
    std::optional<core::SheetSection> section;  // nothing for a flat plate
    core::SketchFrame frame;
    double from = 0.0, to = 0.0;  // heights above the sketch plane
    // A plate: its outlines as sketched, and as they are with every wall
    // that edge flanges bent up from it laid back flat.
    std::vector<core::Profile> plate;
    std::vector<core::Profile> flat;
    // What cuts and holes made since have taken out of the plate, in its sketch: a bend along
    // a line goes round them like round the openings of the outline itself.
    std::vector<core::Loop> cutOpenings;
    // The same on request, for a wall that looks for a round opening to stand on: what the cuts
    // and holes before a given feature took out. Lent by whoever lays the walls out.
    std::function<std::vector<core::Loop>(core::FeatureId)> openingsBefore;
    // Round openings made by cuts that a collar was since drawn up from: flat, the opening is
    // smaller by what the collar is made of.
    struct Collar {
        core::Point2 centre;
        double radius = 0.0, flat = 0.0;
    };
    std::vector<Collar> collars;
    // Where walls drawn up from round edges lie in the flat sheet: a ring, or a part of one.
    // The sheet is stretched or gathered there, not only bent.
    struct Ring {
        core::Point2 centre;
        double inner = 0.0, outer = 0.0;
        double from = 0.0, swept = 0.0;  // radians; all the way round when |swept| is a full turn
        // The wall as it stands: the frame its section is drawn in where the edge begins (x out
        // of the plate, y the way the wall rises), the radius of the edge and on which side of
        // it the plate lies (out +1: the wall goes away from the middle), its bend and its length.
        bool made = false;
        core::SketchFrame frame;
        double edgeRadius = 0.0, out = 1.0;
        bool up = true;
        double radius = 0.0, bendAngle = 0.0, allowance = 0.0, flat = 0.0;
    };
    std::vector<Ring> rings;
    int walls = 0;
    // An edge a wall can stand on, in the part and in the flat sheet.
    struct Edge {
        std::array<double, 3> p{}, q{};  // its ends on the lower face (of a wall: the outer one)
        std::array<double, 3> out{};     // unit, out of the sheet, away from the edge
        std::array<double, 3> up{};      // unit, across the sheet to the upper (inner) face
        std::size_t profile = 0;         // which outline it is on in the flat sheet
        core::Point2 fp, fq, fout;       // the same edge there
        double flat = 0.0;               // the end of a wall: how far back from it the wall is straight
        std::size_t index = 0;           // a side of the plate: which one of its outline
        // Whether 'up' is up in the flat sheet too, where the plate's upper
        // face is up: 1, or -1 for a wall that was bent down.
        double flatUp = 1.0;
        bool gone = false;  // a side cut at a slant: no wall can stand on it
    };
    std::map<core::FeatureId, Edge> ends;  // the free end of every wall made so far
    std::map<core::FeatureId, std::array<Edge, 2>> sides;  // and the two sides of its straight part
    double thickness = 0.0;
    // A sheet drawn from its edge: the two edges its chain of lines ends at.
    std::optional<Edge> chainStart, chainEnd;
    // And the two sides of each of its straight pieces: where the sheet was drawn, and at its depth.
    std::vector<std::array<Edge, 2>> chainSides;
    // Its rolled parts (each arc drawn in its sketch, which may be taken as several bends in a
    // row): about which point of the sketch, the radius of its sketched face and which way the
    // thickness lies from it (+1 out from the middle), where the arc starts on that face (radians
    // about the middle, in the sketch) and how far it turns (signed, the way the sketch turns),
    // and where it lies along the flat sheet. A wall can stand on either of its two sides.
    struct Arc {
        core::Point2 centre;
        double sketched = 0.0, toThickness = 1.0;
        double from = 0.0, sweep = 0.0;
        double flatFrom = 0.0, flatTo = 0.0;
        double flatUp = 1.0;
    };
    std::vector<Arc> chainArcs;
    // Where walls lie in the flat sheet that a cut drawn there cannot follow into the bent part
    // (the walls on rolled parts): corners of each such strip, lowest and highest.
    std::vector<std::array<core::Point2, 2>> unfollowed;
    // A plate bent along a sketched line. The line lies in the flat plate;
    // what is beyond it, on the side 'towards', has been carried by 'motion'
    // (given in the model as it stood when the bend was made).
    struct Bend {
        core::FeatureId feature = 0;
        core::Point2 at;       // a point of the line
        core::Point2 towards;  // unit, square to the line, to the side that moves
        double half = 0.0;     // half the width the bend takes up of the flat plate
        core::Transform motion;
        // The bend itself, in the plate as it lay flat: the line it turns about, from which
        // direction, its inside radius, and the radius of the layer that keeps its length.
        std::array<double, 3> centre{}, axis{}, start{};
        double radius = 0.0, neutral = 0.0;
    };
    std::vector<Bend> bends;
    // Where gussets are pressed across bends, in the flat sheet: marks for the drawing.
    std::vector<core::Loop> pressed;
    // The walls that stand on sides of the plate, for closing corners between them.
    struct Standing {
        std::size_t profile = 0, index = 0;
        bool up = true;
        double reach = 0.0;       // how far its outer face stands out of the plate's side
        double start = 0.0, end = 0.0;
    };
    std::vector<Standing> standing;
    // Every wall on a side of the plate: which part of the side it takes
    // and how far into the plate it is set.
    struct Taken {
        std::size_t profile = 0, index = 0;
        double start = 0.0, end = 0.0, inset = 0.0;
    };
    std::vector<Taken> taken;
};

// Where an outline runs out along a line and straight back (a wall made longer to close a
// corner lies against the next wall's strip there), that is a slit, not a piece of outline: it
// is taken out of the loop and returned as the cut it is.
std::vector<std::array<core::Point2, 2>> takeSlits(core::Loop& loop) {
    std::vector<std::array<core::Point2, 2>> slits;
    bool again = !loop.isCircle;
    while (again && loop.points.size() > 3) {
        again = false;
        const std::size_t count = loop.points.size();
        const bool edged = loop.edges.size() == count;
        for (std::size_t i = 0; i < count; ++i) {
            const std::size_t before = (i + count - 1) % count, after = (i + 1) % count;
            if (edged && (loop.edges[before].isArc || loop.edges[i].isArc)) {
                continue;
            }
            const core::Point2 prev = loop.points[before], cur = loop.points[i], next = loop.points[after];
            const core::Point2 in{cur.x - prev.x, cur.y - prev.y}, out{next.x - cur.x, next.y - cur.y};
            const double come = std::hypot(in.x, in.y), go = std::hypot(out.x, out.y);
            bool drop = come < 1e-9;  // the same point twice
            if (!drop && go > 1e-9 && std::abs(in.x * out.y - in.y * out.x) < 1e-9 * come * go &&
                in.x * out.x + in.y * out.y < 0.0) {
                slits.push_back(go <= come ? std::array<core::Point2, 2>{next, cur}
                                           : std::array<core::Point2, 2>{prev, cur});
                drop = true;
            }
            if (drop) {
                loop.points.erase(loop.points.begin() + static_cast<std::ptrdiff_t>(i));
                if (edged) {
                    loop.edges.erase(loop.edges.begin() + static_cast<std::ptrdiff_t>(i));
                }
                again = true;
                break;
            }
        }
    }
    return slits;
}

// On which side of a bend a point of the flat plate lies: 1 where it moves,
// -1 where it stays, 0 in the bend itself.
int sideOf(const Flange::Bend& bend, const core::Point2& p) {
    const double across = (p.x - bend.at.x) * bend.towards.x + (p.y - bend.at.y) * bend.towards.y;
    return across > bend.half + 1e-9 ? 1 : across < -bend.half - 1e-9 ? -1 : 0;
}

// Where the first 'count' bends have carried the part of the plate that a
// point of the flat plate is in. Nothing for a point in a bend.
std::optional<core::Transform> carriedBy(const Flange& flange, const core::Point2& p, std::size_t count) {
    core::Transform total;
    for (std::size_t i = 0; i < count && i < flange.bends.size(); ++i) {
        const int side = sideOf(flange.bends[i], p);
        if (side == 0) {
            return std::nullopt;
        }
        if (side > 0) {
            total = flange.bends[i].motion * total;
        }
    }
    return total;
}

bool alike(const core::Transform& a, const core::Transform& b) {
    for (std::size_t i = 0; i < a.m.size(); ++i) {
        if (std::abs(a.m[i] - b.m[i]) > 1e-7) {
            return false;
        }
    }
    return true;
}

// The point of the flat plate that a point of the bent one came from, taking
// the first 'count' bends; 'where' receives how that part was carried.
// Nothing for a point that is not on a flat part of the plate.
std::optional<core::Point2> flatOf(const Flange& flange, const std::array<double, 3>& point, std::size_t count,
                                   core::Transform* where = nullptr) {
    count = std::min(count, flange.bends.size());
    for (std::size_t mask = 0; mask < (std::size_t{1} << count); ++mask) {
        core::Transform total;
        for (std::size_t i = 0; i < count; ++i) {
            if ((mask >> i) & 1U) {
                total = flange.bends[i].motion * total;
            }
        }
        const std::array<double, 3> back = total.inverse().apply(point);
        const double height = flange.frame.height(back);
        if (height < flange.from - 1e-4 || height > flange.to + 1e-4) {
            continue;
        }
        const core::Point2 p = flange.frame.project(back);
        bool fits = true;
        for (std::size_t i = 0; i < count && fits; ++i) {
            fits = sideOf(flange.bends[i], p) == (((mask >> i) & 1U) != 0 ? 1 : -1);
        }
        if (fits) {
            if (where != nullptr) {
                *where = total;
            }
            return p;
        }
    }
    return std::nullopt;
}

using Vec3 = std::array<double, 3>;
double dot3(const std::array<double, 3>& a, const std::array<double, 3>& b);
Vec3 add3(const Vec3& a, const Vec3& b, double scale = 1.0) {
    return {a[0] + b[0] * scale, a[1] + b[1] * scale, a[2] + b[2] * scale};
}

// The edge of the plate that 'a'-'b' names. On a plate bent along a line that crosses this side,
// 'start' and 'end' (how much of the side is left free at its two ends) say which piece of it is
// meant: the edge is then the whole side as that piece of the plate carries it.
// A straight side of the plate is one of its outline or of an opening in it (a window, from
// whose edge a tab is bent). Which loop a side is on is kept as one number: the outline of
// plate n is n, its opening h is n + 1000 * (h + 1).
constexpr std::size_t kOpeningStep = 1000;
template <typename Profiles>
auto loopAt(Profiles& profiles, std::size_t key) -> decltype(&profiles[0].outer) {
    const std::size_t plate = key % kOpeningStep, opening = key / kOpeningStep;
    if (plate >= profiles.size()) {
        return nullptr;
    }
    if (opening == 0) {
        return &profiles[plate].outer;
    }
    return opening - 1 < profiles[plate].holes.size() ? &profiles[plate].holes[opening - 1] : nullptr;
}

std::optional<Flange::Edge> plateEdgeOf(const Flange& flange, const core::Point2& a, const core::Point2& b,
                                        double start = 0.0, double end = 0.0) {
    std::vector<std::size_t> keys;
    for (std::size_t n = 0; n < flange.plate.size() && n < kOpeningStep; ++n) {
        keys.push_back(n);
    }
    for (std::size_t n = 0; n < flange.plate.size() && n < kOpeningStep; ++n) {
        for (std::size_t h = 0; h < flange.plate[n].holes.size(); ++h) {
            keys.push_back(n + kOpeningStep * (h + 1));
        }
    }
    for (const std::size_t i : keys) {
        const core::Loop& outer = *loopAt(flange.plate, i);
        if (outer.isCircle) {
            continue;
        }
        // Of an opening only a side that is one of its own: the nearest side of some opening is
        // not what a wall given by the ends of an outline's side stands on.
        const auto index = core::plateEdge(outer, a, b);
        if (!index) {
            continue;
        }
        Flange::Edge edge;
        const core::Point2 p = outer.points[*index];
        const core::Point2 q = outer.points[(*index + 1) % outer.points.size()];
        if (i >= kOpeningStep) {
            const auto near = [](const core::Point2& u, const core::Point2& v) { return std::hypot(u.x - v.x, u.y - v.y) < 1e-6; };
            if (!((near(a, p) && near(b, q)) || (near(a, q) && near(b, p)))) {
                continue;
            }
        }
        // Out of the plate: out of its outline, into an opening.
        core::Point2 out = core::plateEdgeOutward(outer, *index);
        if (i >= kOpeningStep) {
            out = {-out.x, -out.y};
        }
        edge.p = flange.frame.point(p, flange.from);
        edge.q = flange.frame.point(q, flange.from);
        edge.out = {flange.frame.x[0] * out.x + flange.frame.y[0] * out.y,
                    flange.frame.x[1] * out.x + flange.frame.y[1] * out.y,
                    flange.frame.x[2] * out.x + flange.frame.y[2] * out.y};
        edge.up = flange.frame.normal;
        edge.profile = i;
        edge.index = *index;
        edge.fp = p;
        edge.fq = q;
        edge.fout = out;
        // On a bent plate the side has gone where its part of the plate went.
        const double length = std::hypot(q.x - p.x, q.y - p.y);
        const double from = std::max(start, 0.0), to = length - std::max(end, 0.0);
        if (length < 1e-9 || to - from < 1e-6) {
            return std::nullopt;
        }
        const auto on = [&](double along) {
            return core::Point2{p.x + (q.x - p.x) * along / length, p.y + (q.y - p.y) * along / length};
        };
        const double inside = std::min(1e-6, (to - from) / 4.0);
        const auto atP = carriedBy(flange, on(from + inside), flange.bends.size());
        const auto atQ = carriedBy(flange, on(to - inside), flange.bends.size());
        if (!atP || !atQ || !alike(*atP, *atQ)) {
            return std::nullopt;  // a bend crosses it
        }
        const std::array<double, 3> zero = atP->apply({0.0, 0.0, 0.0});
        const auto turned = [&](const std::array<double, 3>& v) {
            const std::array<double, 3> tip = atP->apply(v);
            return std::array<double, 3>{tip[0] - zero[0], tip[1] - zero[1], tip[2] - zero[2]};
        };
        edge.p = atP->apply(edge.p);
        edge.q = atP->apply(edge.q);
        edge.out = turned(edge.out);
        edge.up = turned(edge.up);
        return edge;
    }
    return std::nullopt;
}

// Between which heights above its sketch plane a plate lies.
void plateHeights(const core::Feature& feature, const core::Sketch& sketch, Flange& made) {
    const double thickness = param(feature, kParamThickness, 0.0);
    const double outward = sketch.flipped ? -1.0 : 1.0;
    const bool flip = param(feature, kParamFlip, 0.0) != 0.0;
    made.from = (flip ? -outward : outward) > 0.0 ? 0.0 : -thickness;
    if (param(feature, kParamSymmetric, 0.0) != 0.0) {
        made.from = -thickness / 2.0;  // half to either side of the sketch, like a plate extruded so
    }
    made.to = made.from + thickness;
}

// What a sketched bend does to the body, for the kernel to carry out.
struct BendWork {
    core::SketchFrame cutter;       // x across the line towards the moving side, y along the line
    double half = 0.0;              // the bend takes -half..half across the line
    core::Transform before;         // where the part of the plate the line lies in has been carried already
    core::Transform motion;         // what carries the moving side now
    core::SketchFrame section;      // where the bend's own section is drawn
    core::Loop outline;
    double from = 0.0, to = 0.0;    // how far along the line the bend runs
    // A side of the plate that crosses the bend at a slant: how much further along the line the
    // bend ends for each unit across it, at 'from' and at 'to' (which are where the line itself
    // meets the sides).
    double fromSlope = 0.0, toSlope = 0.0;
    double radius = 0.0, thickness = 0.0, angle = 0.0;
    std::array<double, 3> centre{}, axis{}, start{};  // the bend's axis, and from where it turns
    // A plate that is not one plain strip through the bend (an opening in the bend, a round or
    // notched side, two arms crossed by one line): the pieces of the strip, each between two
    // places across the line and, along it, between two straight sides. Empty for a plain strip.
    struct Piece {
        double u0 = 0.0, u1 = 0.0;      // across the line, within -half..half
        double from0 = 0.0, from1 = 0.0;  // along the line at u0 and at u1: where it begins
        double to0 = 0.0, to1 = 0.0;      // ... and where it ends
    };
    std::vector<Piece> pieces;
};

// Works out a bend along the line of 'sketch' on a plate, records it, moves
// what stands on the moving side with it and adds its line to 'drawing'.
// Nothing, with 'reason', when the plate cannot be bent there.
// One bend of the plate along the line a-b of the flat sheet. 'up' bends it
// towards the upper face; 'moving', when given, says which side of the line
// moves (by a direction across it) instead of the smaller one.
std::optional<BendWork> bendPlateAt(Flange& flange, const core::Feature& feature, const core::Point2& lineA,
                                    const core::Point2& lineB, bool up, const core::Point2* moving,
                                    std::string& reason, core::FlatDrawing* drawing) {
    const double pi = std::acos(-1.0);
    const auto refuse = [&](const char* why) -> std::optional<BendWork> {
        reason = why;
        return std::nullopt;
    };
    const core::Point2* a = &lineA;
    const core::Point2* b = &lineB;
    const double t = flange.to - flange.from;
    const double radius = param(feature, kParamRadius, t);
    const double degrees = param(feature, kParamAngle, 90.0);
    if (radius < 0.0 || degrees <= 0.5 || degrees >= 179.5) {
        return refuse("the angle must be between 0 and 180 degrees and the radius not negative");
    }
    const double angle = degrees * pi / 180.0;
    const double allowance = angle * (radius + param(*flange.feature, kParamKFactor, 0.44) * t);
    Flange::Bend bend;
    bend.feature = feature.id;
    bend.at = *a;
    bend.half = allowance / 2.0;
    const double length = std::hypot(b->x - a->x, b->y - a->y);
    const core::Point2 run{(b->x - a->x) / length, (b->y - a->y) / length};
    bend.towards = {-run.y, run.x};

    // Which outline it crosses, and that it crosses it cleanly: the two sides
    // of the plate that run through the bend must be straight and square to
    // the line, so that the bend is a plain strip.
    std::optional<std::size_t> which;
    double low = 0.0, high = 0.0, areaTowards = 0.0, areaAway = 0.0;
    double lowSlope = 0.0, highSlope = 0.0;  // of the two sides: along the line for each unit across it
    // The strip of the plate the bend takes up, in pieces: across the line (u) between the
    // corners of the outline and of its openings, each piece between two straight sides.
    struct Strip {
        double u0, u1, low0, low1, high0, high1;
    };
    std::vector<Strip> strips;
    for (std::size_t i = 0; i < flange.plate.size() && !which; ++i) {
        std::vector<std::vector<core::Point2>> rings;  // in (across, along)
        const auto ring = [&](const core::Loop& loop) {
            std::vector<core::Point2> points;
            // Round sides in chords that leave them by a hundredth of a millimetre at most.
            double largest = loop.isCircle ? loop.radius : 0.0;
            for (std::size_t e = 0; e < loop.edges.size() && e < loop.points.size(); ++e) {
                if (loop.edges[e].isArc) {
                    largest = std::max(largest, std::hypot(loop.points[e].x - loop.edges[e].center.x,
                                                           loop.points[e].y - loop.edges[e].center.y));
                }
            }
            const double chord = largest > 0.02 ? std::clamp(2.0 * std::acos(1.0 - 0.01 / largest), 0.03, 0.3) : 0.3;
            for (const core::Point2& p : core::outline(loop, chord)) {
                points.push_back({(p.x - bend.at.x) * bend.towards.x + (p.y - bend.at.y) * bend.towards.y,
                                  (p.x - bend.at.x) * run.x + (p.y - bend.at.y) * run.y});
            }
            rings.push_back(std::move(points));
        };
        ring(flange.plate[i].outer);
        for (const core::Loop& hole : flange.plate[i].holes) {
            ring(hole);
        }
        const std::size_t ofOutline = rings.size();  // the rest are what cuts took out
        for (const core::Loop& hole : flange.cutOpenings) {
            ring(hole);
        }
        std::vector<double> stops = {-bend.half, bend.half};
        // Where sides of different rings cross each other within the bend, too.
        for (std::size_t one = ofOutline; one < rings.size(); ++one) {
            for (std::size_t other = 0; other < one; ++other) {
                for (std::size_t e = 0; e < rings[one].size(); ++e) {
                    const core::Point2& p = rings[one][e];
                    const core::Point2& q = rings[one][(e + 1) % rings[one].size()];
                    if (std::max(p.x, q.x) < -bend.half || std::min(p.x, q.x) > bend.half) {
                        continue;
                    }
                    for (std::size_t f = 0; f < rings[other].size(); ++f) {
                        const core::Point2& r = rings[other][f];
                        const core::Point2& w = rings[other][(f + 1) % rings[other].size()];
                        const double cross = (q.x - p.x) * (w.y - r.y) - (q.y - p.y) * (w.x - r.x);
                        if (std::abs(cross) < 1e-12) {
                            continue;
                        }
                        const double along = ((r.x - p.x) * (w.y - r.y) - (r.y - p.y) * (w.x - r.x)) / cross;
                        const double on = ((r.x - p.x) * (q.y - p.y) - (r.y - p.y) * (q.x - p.x)) / cross;
                        if (along > 0.0 && along < 1.0 && on > 0.0 && on < 1.0) {
                            const double at = p.x + (q.x - p.x) * along;
                            if (at > -bend.half + 1e-9 && at < bend.half - 1e-9) {
                                stops.push_back(at);
                            }
                        }
                    }
                }
            }
        }
        for (const auto& points : rings) {
            for (const core::Point2& p : points) {
                if (p.x > -bend.half + 1e-9 && p.x < bend.half - 1e-9) {
                    stops.push_back(p.x);
                }
            }
        }
        std::sort(stops.begin(), stops.end());
        std::vector<Strip> found;
        std::vector<Strip> open;  // those of the last interval, which the next may carry on
        for (std::size_t k = 0; k + 1 < stops.size(); ++k) {
            const double u0 = stops[k], u1 = stops[k + 1];
            if (u1 - u0 < 1e-9) {
                continue;
            }
            const double um = (u0 + u1) / 2.0;
            struct Side {
                double at0, at1, mid;
                std::size_t ring;
            };
            std::vector<Side> sides;
            for (std::size_t r = 0; r < rings.size(); ++r) {
                const auto& points = rings[r];
                for (std::size_t e = 0; e < points.size(); ++e) {
                    const core::Point2& p = points[e];
                    const core::Point2& q = points[(e + 1) % points.size()];
                    if ((p.x < um) == (q.x < um)) {
                        continue;
                    }
                    const auto at = [&](double u) { return p.y + (q.y - p.y) * (u - p.x) / (q.x - p.x); };
                    sides.push_back({at(u0), at(u1), at(um), r});
                }
            }
            std::sort(sides.begin(), sides.end(), [](const Side& a, const Side& b) { return a.mid < b.mid; });
            std::vector<Strip> now;
            // Sheet is what lies in the outline (and not in an opening of it) and in nothing a cut took out.
            bool inOutline = false;
            std::vector<bool> inCut(rings.size(), false);
            int cuts = 0;
            for (std::size_t e = 0; e + 1 < sides.size(); ++e) {
                const std::size_t r = sides[e].ring;
                if (r < ofOutline) {
                    inOutline = !inOutline;
                } else {
                    inCut[r] = !inCut[r];
                    cuts += inCut[r] ? 1 : -1;
                }
                if (!inOutline || cuts > 0 || sides[e + 1].mid - sides[e].mid < 1e-9) {
                    continue;
                }
                // Carried on from the last one when only a side that changes nothing lay between.
                if (!now.empty() && std::abs(now.back().high0 - sides[e].at0) < 1e-9 &&
                    std::abs(now.back().high1 - sides[e].at1) < 1e-9) {
                    now.back().high0 = sides[e + 1].at0;
                    now.back().high1 = sides[e + 1].at1;
                } else {
                    now.push_back({u0, u1, sides[e].at0, sides[e].at1, sides[e + 1].at0, sides[e + 1].at1});
                }
            }
            // One that goes on where one of the last interval stopped, between the same two
            // straight sides, is the same piece.
            std::vector<Strip> next;
            for (Strip strip : now) {
                for (std::size_t o = 0; o < open.size(); ++o) {
                    const Strip& last = open[o];
                    const double width = last.u1 - last.u0, more = strip.u1 - strip.u0;
                    const bool joins = std::abs(last.u1 - strip.u0) < 1e-9 && std::abs(last.low1 - strip.low0) < 1e-7 &&
                                       std::abs(last.high1 - strip.high0) < 1e-7 &&
                                       std::abs((last.low1 - last.low0) / width - (strip.low1 - strip.low0) / more) < 1e-7 &&
                                       std::abs((last.high1 - last.high0) / width - (strip.high1 - strip.high0) / more) < 1e-7;
                    if (joins) {
                        strip.u0 = last.u0;
                        strip.low0 = last.low0;
                        strip.high0 = last.high0;
                        open.erase(open.begin() + static_cast<std::ptrdiff_t>(o));
                        break;
                    }
                }
                next.push_back(strip);
            }
            found.insert(found.end(), open.begin(), open.end());
            open = std::move(next);
        }
        found.insert(found.end(), open.begin(), open.end());
        // Where the line itself lies on the plate.
        bool crossed = false;
        for (const Strip& strip : found) {
            if (strip.u0 < 1e-9 && strip.u1 > -1e-9) {
                const double part = (0.0 - strip.u0) / (strip.u1 - strip.u0);
                const double lowAt = strip.low0 + (strip.low1 - strip.low0) * part;
                const double highAt = strip.high0 + (strip.high1 - strip.high0) * part;
                low = crossed ? std::min(low, lowAt) : lowAt;
                high = crossed ? std::max(high, highAt) : highAt;
                crossed = true;
            }
        }
        if (!crossed) {
            continue;
        }
        which = i;
        strips = std::move(found);
        if (strips.size() == 1 && strips[0].u0 < -bend.half + 1e-9 && strips[0].u1 > bend.half - 1e-9) {
            // A plain strip: between two straight sides all the way through the bend.
            lowSlope = (strips[0].low1 - strips[0].low0) / (2.0 * bend.half);
            highSlope = (strips[0].high1 - strips[0].high0) / (2.0 * bend.half);
            strips.clear();
        }
        // How much of the plate lies to either side: the outline cut off at the line.
        const std::vector<core::Point2> polygon = core::outline(flange.plate[i].outer);
        std::vector<core::Point2> beyond;
        for (std::size_t k = 0; k < polygon.size(); ++k) {
            const core::Point2& p = polygon[k];
            const core::Point2& q = polygon[(k + 1) % polygon.size()];
            const double dp = (p.x - bend.at.x) * bend.towards.x + (p.y - bend.at.y) * bend.towards.y;
            const double dq = (q.x - bend.at.x) * bend.towards.x + (q.y - bend.at.y) * bend.towards.y;
            if (dp >= 0.0) {
                beyond.push_back(p);
            }
            if ((dp >= 0.0) != (dq >= 0.0)) {
                const double part = dp / (dp - dq);
                beyond.push_back({p.x + (q.x - p.x) * part, p.y + (q.y - p.y) * part});
            }
        }
        double whole = 0.0;
        for (std::size_t k = 0; k < polygon.size(); ++k) {
            const core::Point2& p = polygon[k];
            const core::Point2& q = polygon[(k + 1) % polygon.size()];
            whole += (p.x * q.y - q.x * p.y) / 2.0;
        }
        for (std::size_t k = 0; k < beyond.size(); ++k) {
            const core::Point2& p = beyond[k];
            const core::Point2& q = beyond[(k + 1) % beyond.size()];
            areaTowards += (p.x * q.y - q.x * p.y) / 2.0;
        }
        areaTowards = std::abs(areaTowards);
        areaAway = std::abs(whole) - areaTowards;
    }
    if (!which) {
        return refuse("the line does not cross the plate");
    }
    if (!strips.empty() && radius < 0.01) {
        return refuse("a bend through an opening or across a side that is not straight needs a radius");
    }
    if (strips.size() > 600) {
        return refuse("the plate's outline is too finely shaped where the bend crosses it");
    }
    // The smaller side moves, unless the other one is asked for. (The shares
    // of the outline's area fall to the two sides by where its sides lie.)
    bool swap = std::abs(areaTowards) > std::abs(areaAway);
    if (param(feature, kParamFlip, 0.0) != 0.0) {
        swap = !swap;
    }
    if (moving != nullptr) {
        swap = bend.towards.x * moving->x + bend.towards.y * moving->y < 0.0;
    }
    core::Point2 along = run;
    if (swap) {
        bend.towards = {-bend.towards.x, -bend.towards.y};
        along = {-run.x, -run.y};
        std::swap(low, high);
        low = -low;
        high = -high;
        std::swap(lowSlope, highSlope);  // along and across both turn round: the slants stay as they are
        for (Strip& strip : strips) {
            strip = {-strip.u1, -strip.u0, -strip.high1, -strip.high0, -strip.low1, -strip.low0};
        }
    }
    for (const auto& [wallId, end] : flange.ends) {
        (void)wallId;
        if (sideOf(bend, end.fp) != sideOf(bend, end.fq) || sideOf(bend, end.fp) == 0) {
            return refuse("a wall stands across the line or in its bend, and a standing wall cannot be bent: give the wall a gap "
                          "so that it ends before the bend, or bend the plate first and add the wall after");
        }
    }

    const auto in3 = [&](const core::Point2& v) {
        return std::array<double, 3>{flange.frame.x[0] * v.x + flange.frame.y[0] * v.y,
                                     flange.frame.x[1] * v.x + flange.frame.y[1] * v.y,
                                     flange.frame.x[2] * v.x + flange.frame.y[2] * v.y};
    };
    const std::array<double, 3>& n = flange.frame.normal;
    const std::array<double, 3> rise = up ? n : std::array<double, 3>{-n[0], -n[1], -n[2]};
    const std::array<double, 3> across = in3(bend.towards);
    const std::array<double, 3> axis = {across[1] * rise[2] - across[2] * rise[1], across[2] * rise[0] - across[0] * rise[2],
                                        across[0] * rise[1] - across[1] * rise[0]};
    // In the flat plate the bend begins half its allowance before the line;
    // it turns about a line one radius above the plate there.
    const core::Point2 begin{bend.at.x - bend.towards.x * bend.half, bend.at.y - bend.towards.y * bend.half};
    const std::array<double, 3> foot = flange.frame.point(begin, up ? flange.to : flange.from);
    const std::array<double, 3> centre = {foot[0] + rise[0] * radius, foot[1] + rise[1] * radius, foot[2] + rise[2] * radius};
    const core::Transform unbent =
        core::Transform::translation(centre[0], centre[1], centre[2]) *
        core::Transform::rotation(axis[0], axis[1], axis[2], angle) *
        core::Transform::translation(-centre[0], -centre[1], -centre[2]) *
        core::Transform::translation(-across[0] * allowance, -across[1] * allowance, -across[2] * allowance);

    BendWork work;
    const auto before = carriedBy(flange, begin, flange.bends.size());
    if (!before) {
        return refuse("the line lies in an earlier bend");
    }
    work.before = *before;
    work.motion = *before * unbent * before->inverse();
    work.half = bend.half;
    const auto cutter = core::makeFrame(flange.frame.point(bend.at), across, in3(along));
    const auto section = core::makeFrame(foot, across, rise);
    if (!cutter || !section) {
        return refuse("the line has no direction");
    }
    work.cutter = *cutter;
    work.section = *section;
    // Along the axis the bend runs between the plate's two sides.
    const double sense = (axis[0] * in3(along)[0] + axis[1] * in3(along)[1] + axis[2] * in3(along)[2]) > 0.0 ? 1.0 : -1.0;
    work.from = std::min(low * sense, high * sense);
    work.to = std::max(low * sense, high * sense);
    work.fromSlope = (low * sense <= high * sense ? lowSlope : highSlope) * sense;
    work.toSlope = (low * sense <= high * sense ? highSlope : lowSlope) * sense;
    if ((std::abs(work.fromSlope) > 1e-9 || std::abs(work.toSlope) > 1e-9) && radius < 0.01) {
        return refuse("a bend across slanted sides needs a radius");
    }
    for (const Strip& strip : strips) {
        const double a0 = strip.low0 * sense, a1 = strip.low1 * sense, b0 = strip.high0 * sense, b1 = strip.high1 * sense;
        work.pieces.push_back({strip.u0, strip.u1, std::min(a0, b0), std::min(a1, b1), std::max(a0, b0), std::max(a1, b1)});
    }
    work.radius = radius;
    work.thickness = t;
    work.angle = angle;
    work.centre = centre;
    work.axis = section->normal;
    work.start = {-rise[0], -rise[1], -rise[2]};
    const double turned = -pi / 2.0 + angle;
    const core::Point2 out{std::cos(turned), std::sin(turned)};
    work.outline.points = {{0.0, -t},
                           {out.x * (radius + t), radius + out.y * (radius + t)},
                           {out.x * radius, radius + out.y * radius},
                           {0.0, 0.0}};
    work.outline.edges.assign(4, core::LoopEdge{});
    work.outline.edges[0].isArc = true;
    work.outline.edges[0].center = {0.0, radius};
    if (radius > 1e-9) {
        work.outline.edges[2].isArc = true;
        work.outline.edges[2].center = {0.0, radius};
        work.outline.edges[2].counterClockwise = false;
    } else {
        work.outline.points.erase(work.outline.points.begin() + 2);
        work.outline.edges.erase(work.outline.edges.begin() + 2);
    }

    // Walls that stand on the moving side go with it.
    const std::array<double, 3> zero = work.motion.apply({0.0, 0.0, 0.0});
    const auto turnedBy = [&](const std::array<double, 3>& v) {
        const std::array<double, 3> tip = work.motion.apply(v);
        return std::array<double, 3>{tip[0] - zero[0], tip[1] - zero[1], tip[2] - zero[2]};
    };
    const auto carry = [&](Flange::Edge& end) {
        if (sideOf(bend, end.fp) > 0) {
            end.p = work.motion.apply(end.p);
            end.q = work.motion.apply(end.q);
            end.out = turnedBy(end.out);
            end.up = turnedBy(end.up);
        }
    };
    for (auto& [wallId, end] : flange.ends) {
        (void)wallId;
        carry(end);
    }
    for (auto& [wallId, flanks] : flange.sides) {
        (void)wallId;
        carry(flanks[0]);
        carry(flanks[1]);
    }
    bend.motion = work.motion;
    bend.centre = centre;
    bend.axis = axis;
    bend.start = {-rise[0], -rise[1], -rise[2]};
    bend.radius = radius;
    bend.neutral = angle > 1e-12 ? 2.0 * bend.half / angle : 0.0;
    flange.bends.push_back(bend);
    if (drawing != nullptr) {
        const auto on = [&](double far) {
            return core::Point2{bend.at.x + along.x * far, bend.at.y + along.y * far};
        };
        drawing->bends.resize(drawing->bendLines.size());
        drawing->bendLines.push_back({on(low), on(high)});
        drawing->bends.push_back({degrees, radius, up});
    }
    return work;
}

// The bends a sketched bend makes along its line: one, or for a jog two, the
// second back the other way so that the far side ends parallel to the plate
// and 'jog' above it. Empty, with 'reason', when it cannot be.
// Marks the copy of a wall or a bend that a pattern made and that has no place on the plate.
constexpr const char* kParamRepeatMiss = "repeatMiss";

std::vector<BendWork> addPlateBend(Flange& flange, const core::Feature& feature, const core::Sketch& sketch,
                                   std::string& reason, core::FlatDrawing* drawing) {
    const double pi = std::acos(-1.0);
    const auto refuse = [&](const char* why) {
        reason = why;
        return std::vector<BendWork>{};
    };
    if (param(feature, kParamRepeatMiss, 0.0) != 0.0) {
        return refuse("a copy of the bend line does not stay on the face it was drawn on");
    }
    if (flange.section || flange.plate.empty()) {
        return refuse("only a flat plate can be bent along a line; a sheet drawn from its edge gets its bends "
                      "from its sketch");
    }
    const core::SketchLine* line = nullptr;
    for (const core::SketchLine& each : sketch.lines) {
        if (!each.construction && line == nullptr) {
            line = &each;
        }
    }
    if (line == nullptr || std::hypot(line->b.x - line->a.x, line->b.y - line->a.y) < 1e-9) {
        return refuse("its sketch needs one straight line to bend along");
    }
    // The line in the flat plate.
    const core::SketchFrame drawn = core::frameOf(sketch);
    core::Transform whereA, whereB;
    const auto a = flatOf(flange, drawn.point(line->a), flange.bends.size(), &whereA);
    const auto b = flatOf(flange, drawn.point(line->b), flange.bends.size(), &whereB);
    if (!a || !b || !alike(whereA, whereB)) {
        return refuse("the line must be drawn on one flat face of the plate");
    }
    // Towards the face the line was drawn on, or the other way.
    const std::array<double, 3> origin = whereA.inverse().apply(drawn.point(line->a));
    bool up = std::abs(flange.frame.height(origin) - flange.to) <= std::abs(flange.frame.height(origin) - flange.from);
    if (param(feature, kParamReverse, 0.0) != 0.0) {
        up = !up;
    }
    const double jog = param(feature, kParamJog, 0.0);
    if (jog <= 0.0) {
        const auto one = bendPlateAt(flange, feature, *a, *b, up, nullptr, reason, drawing);
        return one ? std::vector<BendWork>{*one} : std::vector<BendWork>{};
    }
    // A jog: up by the angle, a straight piece, and back down by the angle.
    // The same face ends 'jog' higher: the two bends lift it by
    // (2 r + t)(1 - cos) and the straight piece by its length times sin.
    const double t = flange.to - flange.from;
    const double radius = param(feature, kParamRadius, t);
    const double degrees = param(feature, kParamAngle, 90.0);
    if (radius < 0.0 || degrees <= 0.5 || degrees >= 179.5) {
        return refuse("the angle must be between 0 and 180 degrees and the radius not negative");
    }
    const double angle = degrees * pi / 180.0;
    const double straight = (jog - (2.0 * radius + t) * (1.0 - std::cos(angle))) / std::sin(angle);
    if (straight < 0.01) {
        // Without a straight piece between them the two bends would run into each other.
        return refuse("the offset is too small for this radius and angle: the two bends alone lift the sheet as much or more");
    }
    const double allowance = angle * (radius + param(*flange.feature, kParamKFactor, 0.44) * t);
    const Flange before = flange;
    const std::size_t lines = drawing != nullptr ? drawing->bendLines.size() : 0;
    const std::size_t notes = drawing != nullptr ? drawing->bends.size() : 0;
    const auto undo = [&] {
        flange = before;
        if (drawing != nullptr) {
            drawing->bendLines.resize(lines);
            drawing->bends.resize(notes);
        }
        return std::vector<BendWork>{};
    };
    const auto first = bendPlateAt(flange, feature, *a, *b, up, nullptr, reason, drawing);
    if (!first) {
        return undo();
    }
    const core::Point2 towards = flange.bends.back().towards;
    const double step = allowance + std::max(straight, 0.0);
    const core::Point2 a2{a->x + towards.x * step, a->y + towards.y * step};
    const core::Point2 b2{b->x + towards.x * step, b->y + towards.y * step};
    const auto second = bendPlateAt(flange, feature, a2, b2, !up, &towards, reason, drawing);
    if (!second) {
        if (reason == "the line does not cross the plate" ||
            reason.rfind("the line must cross", 0) == 0) {
            reason = "the jog does not fit: its second bend falls off the plate or where its sides are not straight";
        }
        return undo();
    }
    return {*first, *second};
}

// For a sheet drawn from its edge: its flat outline (a rectangle, the flat
// length along x, the depth along y from 0) and the two edges at the ends of
// its chain, where walls can stand.
void sectionEnds(Flange& made) {
    if (!made.section || made.section->pieces.empty()) {
        return;
    }
    const core::SheetSection& section = *made.section;
    const double depth = made.to - made.from;
    core::Profile flat;
    flat.outer.points = {{0.0, 0.0}, {section.flatLength, 0.0}, {section.flatLength, depth}, {0.0, depth}};
    made.flat = {flat};
    const auto in3 = [&](const core::Point2& v) {
        return std::array<double, 3>{made.frame.x[0] * v.x + made.frame.y[0] * v.y,
                                     made.frame.x[1] * v.x + made.frame.y[1] * v.y,
                                     made.frame.x[2] * v.x + made.frame.y[2] * v.y};
    };
    const core::SheetPiece& first = section.pieces.front();
    const core::SheetPiece& last = section.pieces.back();
    // The thickness is to one side of every piece, the same one all along.
    const double left = (-first.direction.y * section.side.x + first.direction.x * section.side.y) > 0.0 ? 1.0 : -1.0;
    const auto across = [&](const core::Point2& d) { return core::Point2{-d.y * left, d.x * left}; };
    const auto edge = [&](const core::Point2& at, const core::Point2& out, double flatX, double flatOut) {
        Flange::Edge e;
        e.p = made.frame.point(at, made.from);
        e.q = made.frame.point(at, made.to);
        e.out = in3(out);
        e.fp = {flatX, 0.0};
        e.fq = {flatX, depth};
        e.fout = {flatOut, 0.0};
        return e;
    };
    Flange::Edge start = edge(first.from, {-first.direction.x, -first.direction.y}, 0.0, -1.0);
    start.up = in3(across(first.direction));
    const core::Point2 tip{last.from.x + last.direction.x * last.length, last.from.y + last.direction.y * last.length};
    Flange::Edge end = edge(tip, last.direction, section.flatLength, 1.0);
    end.up = in3(across(last.direction));
    // The sheet's own bends are up when they turn left; so are walls that rise to the left.
    start.flatUp = left;
    end.flatUp = left;
    made.chainStart = start;
    made.chainEnd = end;
    // The sides of its straight pieces: along the flat sheet as along the piece, out of it as
    // out of its depth.
    made.chainSides.clear();
    const std::array<double, 3>& n = made.frame.normal;
    for (const core::SheetPiece& piece : section.pieces) {
        const core::Point2 to{piece.from.x + piece.direction.x * piece.length, piece.from.y + piece.direction.y * piece.length};
        std::array<Flange::Edge, 2> sides;
        for (int which = 0; which < 2; ++which) {
            Flange::Edge& e = sides[static_cast<std::size_t>(which)];
            const double height = which == 0 ? made.from : made.to;
            const double sign = which == 0 ? -1.0 : 1.0;
            e.p = made.frame.point(piece.from, height);
            e.q = made.frame.point(to, height);
            e.out = {n[0] * sign, n[1] * sign, n[2] * sign};
            e.up = in3(across(piece.direction));
            e.fp = {piece.flatStart, which == 0 ? 0.0 : depth};
            e.fq = {piece.flatStart + piece.length, which == 0 ? 0.0 : depth};
            e.fout = {0.0, sign};
            e.flatUp = left;
        }
        made.chainSides.push_back(sides);
    }
    // Its rolled parts.
    made.chainArcs.clear();
    const double thickness = made.feature != nullptr ? param(*made.feature, kParamThickness, 0.0) : made.thickness;
    for (std::size_t i = 0; i < section.bends.size();) {
        if (!section.bends[i].rolled) {
            ++i;
            continue;
        }
        // The bends of one drawn arc follow one another with nothing straight between them.
        std::size_t j = i;
        double turn = section.bends[i].angle;
        while (j + 1 < section.bends.size() && section.bends[j + 1].rolled && section.pieces[j + 1].length < 1e-9 &&
               std::abs(section.bends[j + 1].radius - section.bends[i].radius) < 1e-9 &&
               (section.bends[j + 1].angle > 0.0) == (section.bends[i].angle > 0.0)) {
            ++j;
            turn += section.bends[j].angle;
        }
        const core::SheetPiece& before = section.pieces[i];
        const core::Point2 at{before.from.x + before.direction.x * before.length,
                              before.from.y + before.direction.y * before.length};
        const double sweep = turn * std::acos(-1.0) / 180.0;
        const double towards = sweep > 0.0 ? 1.0 : -1.0;  // the middle lies to the left when it turns left
        const core::Point2 toMiddle{-before.direction.y * towards, before.direction.x * towards};
        // The thickness on the side of the middle: the sketched face is the outer one.
        const bool outerSketched = (left > 0.0) == (towards > 0.0);
        Flange::Arc arc;
        arc.sketched = section.bends[i].radius + (outerSketched ? thickness : 0.0);
        arc.toThickness = outerSketched ? -1.0 : 1.0;
        arc.centre = {at.x + toMiddle.x * arc.sketched, at.y + toMiddle.y * arc.sketched};
        arc.from = std::atan2(at.y - arc.centre.y, at.x - arc.centre.x);
        arc.sweep = sweep;
        arc.flatFrom = before.flatStart + before.length;
        arc.flatTo = section.pieces[j + 1].flatStart;
        arc.flatUp = left;
        made.chainArcs.push_back(arc);
        i = j + 1;
    }
}

// What an edge flange makes: where its section is drawn and how far it is pulled.
struct Wall {
    core::SketchFrame frame;
    core::Loop outline;
    double length = 0.0;
    // What is cut off its ends for a mitre: outlines in their frames, pulled 'reach' both ways.
    std::vector<std::pair<core::SketchFrame, core::Loop>> trims;
    double reach = 0.0;
    // What is cut out of the plate first, for a wall set into it: an outline in its frame, pulled from 'low' to 'high'.
    struct Notch {
        core::SketchFrame frame;
        core::Loop outline;
        double low = 0.0, high = 0.0;
    };
    std::optional<Notch> notch;
    // Gussets across its bend: their section in the wall's frame, pulled 'gussetWidth' along
    // the edge from each of 'gussetsAt'.
    // It comes right up to an inner corner of the plate where the next side has a wall too.
    bool crowded = false;
    core::Loop gusset;
    // What pressing it takes out of the bend behind it, a thickness inside its width: the
    // gusset is sheet pushed in, hollow from outside. Empty for one too narrow for that.
    core::Loop gussetDent;
    double gussetInset = 0.0;
    std::vector<double> gussetsAt;
    double gussetWidth = 0.0;
    // On a round edge: its section is turned about the middle of the edge's arc instead of
    // pulled along: the axis in the section's frame (it runs along y), and from what angle to what.
    struct Turn {
        core::Point2 axisPoint;
        core::Point2 axisDirection{0.0, 1.0};
        double from = 0.0, to = 0.0;
    };
    std::optional<Turn> turn;
};

// A wall on a round edge of the plate: a side of its outline that is an arc, or the whole of
// a round plate. The section of a straight wall turned about the arc's middle; laid flat as
// a ring that much wider (the sheet stretches or gathers in such a wall, as in any flange
// formed round a curve). Nothing with no 'reason' when the edge is not a round one.
std::optional<Wall> roundWall(Flange& flange, const core::Feature& edge, const core::EdgeFlangeParams& params,
                              const core::EdgeFlangeSection& section, std::string& reason, core::FlatDrawing* drawing) {
    const double pi = std::acos(-1.0);
    const core::Point2 a{param(edge, kParamEdgeAx, 0.0), param(edge, kParamEdgeAy, 0.0)};
    const core::Point2 b{param(edge, kParamEdgeBx, 0.0), param(edge, kParamEdgeBy, 0.0)};
    const auto near = [](const core::Point2& p, const core::Point2& q) { return std::hypot(p.x - q.x, p.y - q.y) < 1e-6; };
    struct Found {
        std::size_t profile = 0, index = 0;
        bool circle = false;
        core::Point2 centre, from, to;
        double radius = 0.0;
        bool counterClockwise = true, convex = true;
        int hole = -1;  // which opening of the plate; -1 its outline
        bool cut = false;  // an opening that a cut or a hole made, not one of the outline
    };
    std::optional<Found> found;
    // Of the outline, or of an opening in it ('hole' is then which): the plate lies outside an
    // opening, so that what bulges out of the plate there is what bulges into the opening.
    const auto look = [&](std::size_t k, const core::Loop& loop, int hole) {
        if (loop.isCircle) {
            if (std::abs(std::hypot(a.x - loop.center.x, a.y - loop.center.y) - loop.radius) < 1e-6 &&
                std::abs(std::hypot(b.x - loop.center.x, b.y - loop.center.y) - loop.radius) < 1e-6) {
                found = Found{k, 0, true, loop.center, a, a, loop.radius, true, hole < 0, hole};
            }
            return;
        }
        double twice = 0.0;
        for (std::size_t i = 0; i < loop.points.size(); ++i) {
            const core::Point2& p = loop.points[i];
            const core::Point2& q = loop.points[(i + 1) % loop.points.size()];
            twice += p.x * q.y - q.x * p.y;
        }
        for (std::size_t i = 0; i < loop.edges.size() && i < loop.points.size(); ++i) {
            const core::Point2& p = loop.points[i];
            const core::Point2& q = loop.points[(i + 1) % loop.points.size()];
            if (!loop.edges[i].isArc || !((near(a, p) && near(b, q)) || (near(a, q) && near(b, p)))) {
                continue;
            }
            const core::Point2 centre = loop.edges[i].center;
            // An arc that turns the way its loop does bulges out of what the loop encloses.
            const bool outOfLoop = loop.edges[i].counterClockwise == (twice > 0.0);
            found = Found{k, i, false, centre, p, q, std::hypot(p.x - centre.x, p.y - centre.y),
                          loop.edges[i].counterClockwise, outOfLoop == (hole < 0), hole};
            return;
        }
    };
    for (std::size_t k = 0; k < flange.plate.size() && !found; ++k) {
        look(k, flange.plate[k].outer, -1);
        for (std::size_t h = 0; h < flange.plate[k].holes.size() && !found; ++h) {
            look(k, flange.plate[k].holes[h], static_cast<int>(h));
        }
    }
    const auto refuse = [&](const char* why) {
        reason = why;
        return std::optional<Wall>{};
    };
    if (!found && flange.bends.empty()) {
        // A round opening that a cut or a hole made in the plate.
        for (const Flange::Collar& collar : flange.collars) {
            if (std::abs(std::hypot(a.x - collar.centre.x, a.y - collar.centre.y) - collar.radius) < 1e-6 &&
                std::abs(std::hypot(b.x - collar.centre.x, b.y - collar.centre.y) - collar.radius) < 1e-6) {
                return refuse("another wall already stands on this edge");
            }
        }
        if (flange.openingsBefore) {
            for (const core::Loop& loop : flange.openingsBefore(edge.id)) {
                if (loop.isCircle && std::abs(std::hypot(a.x - loop.center.x, a.y - loop.center.y) - loop.radius) < 1e-6 &&
                    std::abs(std::hypot(b.x - loop.center.x, b.y - loop.center.y) - loop.radius) < 1e-6) {
                    found = Found{0, 0, true, loop.center, a, a, loop.radius, true, false, 0, true};
                    break;
                }
            }
        }
    }
    if (!found) {
        return std::nullopt;
    }
    if (!flange.bends.empty()) {
        return refuse("a round edge of a plate that is bent along a line cannot carry a wall");
    }
    for (const char* key : {kParamStart, kParamEnd, kParamMitreStart, kParamMitreEnd, kParamPosition, kParamRelief,
                            kParamGussets, kParamCornerStart, kParamCornerEnd}) {
        if (std::abs(param(edge, key, 0.0)) > 1e-9) {
            return refuse("a wall on a round edge takes the whole edge as it is: no gaps, mitres, reliefs or "
                          "gussets, and it is not set into the plate");
        }
    }
    const double t = params.thickness;
    const double side = param(edge, kParamSide, flange.to) - flange.from;
    bool up = std::abs(side - t) <= std::abs(side);
    if (param(edge, kParamReverse, 0.0) != 0.0) {
        up = !up;
    }
    const double out = found->convex ? 1.0 : -1.0;
    const double width = section.allowance + section.flat;
    double reach = 0.0;  // how far out of the edge the bent wall comes
    for (const core::Point2& p : section.outline.points) {
        reach = std::max(reach, p.x);
    }
    reach = std::max(reach, params.radius + t);
    if (!found->convex && (found->radius < reach + 0.1 || found->radius < width + 0.5)) {
        return refuse("the round edge is too tight for this wall: it would meet itself in the middle");
    }
    // Folded or curled back over a round plate, it comes towards the middle from the other side.
    double back = params.angle >= 270.0 ? params.radius + t : 0.0;
    for (const core::Point2& p : section.outline.points) {
        back = std::max(back, -p.x);
    }
    if (found->convex && back > 1e-9 && found->radius < back + 0.5) {
        return refuse("the round edge is too tight for this wall: it would meet itself in the middle");
    }
    // Laid flat: the edge moved out by the wall's developed width.
    core::Loop none;
    if (found->cut) {
        flange.collars.push_back({found->centre, found->radius, found->radius - width});
    } else if (found->profile >= flange.flat.size() ||
        (found->hole >= 0 && static_cast<std::size_t>(found->hole) >= flange.flat[found->profile].holes.size())) {
        return refuse("the plate has no flat outline to add the wall to");
    }
    core::Loop& flat = found->cut ? none
                       : found->hole < 0 ? flange.flat[found->profile].outer
                                         : flange.flat[found->profile].holes[static_cast<std::size_t>(found->hole)];
    const double wider = found->radius + out * width;
    double swept = 2.0 * pi;  // signed, about the plate's normal: counter-clockwise positive
    if (found->cut) {
        // Its opening is laid flat with the cuts, smaller by the collar noted above.
    } else if (found->circle) {
        if (!flat.isCircle || std::abs(flat.radius - found->radius) > 1e-6) {
            return refuse("another wall already stands on this edge");
        }
        flat.radius = wider;
    } else {
        std::optional<std::size_t> at;
        for (std::size_t i = 0; i < flat.edges.size() && i < flat.points.size(); ++i) {
            if (flat.edges[i].isArc && near(flat.points[i], found->from) &&
                near(flat.points[(i + 1) % flat.points.size()], found->to) && near(flat.edges[i].center, found->centre)) {
                at = i;
            }
        }
        if (!at) {
            return refuse("another wall already stands on this edge");
        }
        const auto moved = [&](const core::Point2& p) {
            return core::Point2{found->centre.x + (p.x - found->centre.x) * wider / found->radius,
                                found->centre.y + (p.y - found->centre.y) * wider / found->radius};
        };
        const core::LoopEdge arc = flat.edges[*at];
        flat.edges[*at] = core::LoopEdge{};
        flat.edges.insert(flat.edges.begin() + static_cast<std::ptrdiff_t>(*at) + 1, {arc, core::LoopEdge{}});
        flat.points.insert(flat.points.begin() + static_cast<std::ptrdiff_t>(*at) + 1, {moved(found->from), moved(found->to)});
        const double from = std::atan2(found->from.y - found->centre.y, found->from.x - found->centre.x);
        const double to = std::atan2(found->to.y - found->centre.y, found->to.x - found->centre.x);
        swept = to - from;
        if (found->counterClockwise) {
            while (swept <= 1e-9) {
                swept += 2.0 * pi;
            }
        } else {
            while (swept >= -1e-9) {
                swept -= 2.0 * pi;
            }
        }
    }
    flange.rings.push_back({found->centre, std::min(found->radius, wider), std::max(found->radius, wider),
                            std::atan2(found->from.y - found->centre.y, found->from.x - found->centre.x), swept});
    if (drawing != nullptr) {
        // The bend's line is an arc: drawn in short straight pieces, all of the one bend.
        const double middle = found->radius + out * section.allowance / 2.0;
        const double from = std::atan2(found->from.y - found->centre.y, found->from.x - found->centre.x);
        const int pieces = std::max(2, static_cast<int>(std::ceil(std::abs(swept) / (pi / 36.0))));
        drawing->bends.resize(drawing->bendLines.size());
        for (int i = 0; i < pieces; ++i) {
            const double one = from + swept * i / pieces, other = from + swept * (i + 1) / pieces;
            drawing->bendLines.push_back({core::Point2{found->centre.x + middle * std::cos(one), found->centre.y + middle * std::sin(one)},
                                          core::Point2{found->centre.x + middle * std::cos(other), found->centre.y + middle * std::sin(other)}});
            core::FlatDrawing::Bend bend{params.angle, params.radius, up};
            bend.part = i > 0;
            drawing->bends.push_back(bend);
        }
    }
    // The section stands at the arc's first end, looking along the edge, and turns about the
    // line through the arc's middle square to the plate.
    const Vec3 normal = flange.frame.normal;
    const Vec3 rise = up ? normal : Vec3{-normal[0], -normal[1], -normal[2]};
    const core::Point2 radial{(found->from.x - found->centre.x) / found->radius * out,
                              (found->from.y - found->centre.y) / found->radius * out};
    const Vec3 outward = {flange.frame.x[0] * radial.x + flange.frame.y[0] * radial.y,
                          flange.frame.x[1] * radial.x + flange.frame.y[1] * radial.y,
                          flange.frame.x[2] * radial.x + flange.frame.y[2] * radial.y};
    const auto frame = core::makeFrame(flange.frame.point(found->from, flange.from + (up ? t : 0.0)), outward, rise);
    if (!frame) {
        return refuse("the edge has no direction");
    }
    ++flange.walls;
    {
        Flange::Ring& ring = flange.rings.back();
        ring.made = true;
        ring.frame = *frame;
        ring.edgeRadius = found->radius;
        ring.out = out;
        ring.up = up;
        ring.radius = params.radius;
        ring.bendAngle = params.angle * pi / 180.0;
        ring.allowance = section.allowance;
        ring.flat = section.flat;
    }
    Wall wall;
    wall.frame = *frame;
    wall.outline = section.outline;
    wall.length = std::abs(swept) * found->radius;
    Wall::Turn turn;
    turn.axisPoint = {-out * found->radius, 0.0};
    const double about = up ? swept : -swept;  // about the way the wall rises
    turn.from = std::min(0.0, about);
    turn.to = std::max(0.0, about);
    wall.turn = turn;
    return wall;
}

// A sheet drawn from its edge as 'feature' makes it from its chain of lines in 'sketch': its
// section, frame, depth, ends and the sides of its pieces and rolled parts. Nothing when the
// sketch is not such a chain.
std::optional<Flange> chainSheetOf(const core::Feature& feature, const core::Sketch& sketch) {
    core::SheetParams sheet;
    sheet.thickness = param(feature, kParamThickness, 0.0);
    sheet.radius = param(feature, kParamRadius, sheet.thickness);
    sheet.kFactor = param(feature, kParamKFactor, 0.44);
    sheet.flip = param(feature, kParamFlip, 0.0) != 0.0;
    const auto path = core::findPath(sketch);
    const auto section = path ? core::sheetSection(*path, sheet) : std::nullopt;
    const double depth = param(feature, kParamDepth, 0.0);
    if (!section || depth <= 0.0) {
        return std::nullopt;
    }
    Flange made;
    made.feature = &feature;
    made.frame = core::frameOf(sketch);
    made.thickness = sheet.thickness;
    made.section = section;
    made.from = sketch.flipped ? -depth : 0.0;
    if (param(feature, kParamSymmetric, 0.0) != 0.0) {
        made.from = -depth / 2.0;
    }
    made.to = made.from + depth;
    sectionEnds(made);
    return made;
}

// A wall on a side of a rolled part of a sheet drawn from its edge: the side is an arc about the
// roll's axis, so the wall's section is turned about that axis, which runs out of the side. Laid
// flat as a strip on that side of the rolled part, as long as the rolled part is there (the
// sheet stretches or gathers in such a wall, as in any flange formed round a curve). It takes
// the arc whole or with gaps at its ends; it is neither mitred, set in, relieved nor stiffened,
// and no further wall stands on it.
std::optional<Wall> arcSideWall(Flange& flange, const core::Feature& edge, const core::EdgeFlangeParams& params,
                                const core::EdgeFlangeSection& section, std::string& reason, core::FlatDrawing* drawing) {
    const auto refuse = [&](const char* why) {
        reason = why;
        return std::optional<Wall>{};
    };
    const auto which = static_cast<std::size_t>(std::lround(param(edge, kParamChainArc, 0.0)));
    const int side = static_cast<int>(param(edge, kParamChainSide, 0.0));
    if (!flange.section || which < 1 || which > flange.chainArcs.size() || (side != 1 && side != 2)) {
        return refuse("the rolled part of the sheet it stood on is no longer there");
    }
    if (param(edge, kParamPosition, 0.0) != 0.0 || param(edge, kParamMitreStart, 0.0) != 0.0 ||
        param(edge, kParamMitreEnd, 0.0) != 0.0 || param(edge, kParamRelief, 0.0) > 0.0 ||
        param(edge, kParamGussets, 0.0) > 0.0 || param(edge, kParamCloseCorners, 0.0) != 0.0) {
        return refuse("a wall on a rolled part of the sheet is not mitred, set in, relieved or stiffened");
    }
    const Flange::Arc& arc = flange.chainArcs[which - 1];
    const double t = params.thickness;
    // Which face it rises from and which way: as on a straight side, 'up' is towards the thickness.
    double sideFrom = param(edge, kParamSide, t);
    bool up = std::abs(sideFrom - t) <= std::abs(sideFrom);
    if (param(edge, kParamReverse, 0.0) != 0.0) {
        up = !up;
    }
    const double face = arc.sketched + (up ? arc.toThickness * t : 0.0);  // the radius it rises from
    const double outward = up ? arc.toThickness : -arc.toThickness;       // +1: away from the axis
    // Turned towards the axis it must not reach it.
    double reach = 0.0;
    for (const core::Point2& point : section.outline.points) {
        reach = std::max(reach, point.y);
    }
    if (outward < 0.0 && reach > face - 0.1) {
        return refuse("the rolled part is too tight for this wall: it would reach its middle");
    }
    // Gaps at its ends, along the face it rises from.
    const double whole = std::abs(arc.sweep);
    const double start = param(edge, kParamStart, 0.0), end = param(edge, kParamEnd, 0.0);
    const double a0 = start / face, a1 = whole - end / face;
    if (a1 - a0 < 1e-6) {
        return refuse("the gaps leave nothing of the rolled part for the wall");
    }
    // The section stands where the wall begins: x out of the side, y the way the wall rises.
    const double turning = arc.sweep > 0.0 ? 1.0 : -1.0;
    const double at = arc.from + turning * a0;
    const core::Point2 radial{std::cos(at), std::sin(at)};
    const double height = side == 1 ? flange.from : flange.to;
    const double outOfSide = side == 1 ? -1.0 : 1.0;
    const Vec3 n = flange.frame.normal;
    const Vec3 out{n[0] * outOfSide, n[1] * outOfSide, n[2] * outOfSide};
    const Vec3 rise{(flange.frame.x[0] * radial.x + flange.frame.y[0] * radial.y) * outward,
                    (flange.frame.x[1] * radial.x + flange.frame.y[1] * radial.y) * outward,
                    (flange.frame.x[2] * radial.x + flange.frame.y[2] * radial.y) * outward};
    const core::Point2 foot{arc.centre.x + radial.x * face, arc.centre.y + radial.y * face};
    const auto frame = core::makeFrame(flange.frame.point(foot, height), out, rise);
    if (!frame) {
        return refuse("the side has no direction");
    }
    // Flat: a strip on that side of the rolled part, its gaps as long there as the arc's.
    const double flatScale = (arc.flatTo - arc.flatFrom) / whole;
    const double flatY = side == 1 ? 0.0 : flange.to - flange.from;
    const core::Point2 fout{0.0, side == 1 ? -1.0 : 1.0};
    const core::Point2 fa{arc.flatFrom + a0 * flatScale, flatY};
    const core::Point2 fb{arc.flatFrom + a1 * flatScale, flatY};
    const double flatUp = up ? arc.flatUp : -arc.flatUp;
    if (loopAt(flange.flat, 0) != nullptr) {
        core::Loop& outer = *loopAt(flange.flat, 0);
        const auto index = core::sideHolding(outer, fa, fb);
        if (!index) {
            return refuse("another wall already stands on this part of the side");
        }
        core::addFlatStrip(outer, *index, fa, fb, fout, section.allowance + section.flat, section.allowance, drawing);
        const double across = (section.allowance + section.flat) * fout.y;
        flange.unfollowed.push_back({core::Point2{fa.x, std::min(flatY, flatY + across)},
                                     core::Point2{fb.x, std::max(flatY, flatY + across)}});
        if (drawing != nullptr) {
            drawing->bends.resize(drawing->bendLines.size() - 1);
            drawing->bends.push_back({params.angle, params.radius, flatUp > 0.0});
        }
    }
    ++flange.walls;
    Wall wall;
    wall.frame = *frame;
    wall.outline = section.outline;
    wall.length = (a1 - a0) * face;
    // The axis runs out of the side, through the arc's middle: along x, 'face' back along y.
    Wall::Turn turn;
    turn.axisPoint = {0.0, -outward * face};
    turn.axisDirection = {1.0, 0.0};
    // Turned the way the arc goes, seen along x.
    const double about = turning * outOfSide * (a1 - a0);
    turn.from = std::min(0.0, about);
    turn.to = std::max(0.0, about);
    wall.turn = turn;
    return wall;
}

// Works out the wall of an edge flange on the plate or on the end of an
// earlier wall, lays it back onto the flat sheet and remembers its free end
// for a wall that may stand on it. Nothing, with 'reason', when it cannot be.
std::optional<Wall> addWall(Flange& flange, const core::Feature& edge, std::string& reason,
                            core::FlatDrawing* drawing) {
    const double pi = std::acos(-1.0);
    if (param(edge, kParamRepeatMiss, 0.0) != 0.0) {
        const double miss = param(edge, kParamRepeatMiss, 0.0);
        reason = miss > 2.5   ? "a copy of the wall does not land on a side of the sheet where the wall stands"
                 : miss > 1.5 ? "a copy of a wall that stands on another wall needs that wall repeated with it"
                              : "a copy of the wall does not land on a straight outer edge of the plate";
        return std::nullopt;
    }
    core::EdgeFlangeParams params;
    params.thickness = flange.thickness > 0.0 ? flange.thickness : flange.to - flange.from;
    params.radius = param(edge, kParamRadius, params.thickness);
    params.kFactor = param(*flange.feature, kParamKFactor, 0.44);
    params.height = param(edge, kParamHeight, 0.0);
    params.angle = param(edge, kParamAngle, 90.0);
    params.toSheet = param(edge, kParamToSheet, 0.0) != 0.0;
    const auto section = core::edgeFlangeSection(params, &reason);
    if (!section) {
        return std::nullopt;
    }
    const double t = params.thickness;
    const auto parentId = static_cast<core::FeatureId>(param(edge, kParamParent, 0.0));
    Flange::Edge foot;
    bool onPlate = false;
    double side = t;  // across the sheet from its lower face: which face the wall rises from
    if (parentId == 0 && flange.section && param(edge, kParamChainArc, 0.0) >= 0.5) {
        return arcSideWall(flange, edge, params, *section, reason, drawing);
    }
    if (parentId == 0 && flange.section && param(edge, kParamChainPiece, 0.0) >= 0.5) {
        const auto piece = static_cast<std::size_t>(std::lround(param(edge, kParamChainPiece, 0.0)));
        const int which = static_cast<int>(param(edge, kParamChainSide, 0.0));
        if (piece < 1 || piece > flange.chainSides.size() || (which != 1 && which != 2) ||
            flange.section->pieces[piece - 1].length < 1e-6) {
            reason = "the piece of the sheet it stood on is no longer there";
            return std::nullopt;
        }
        foot = flange.chainSides[piece - 1][static_cast<std::size_t>(which - 1)];
        side = param(edge, kParamSide, t);
    } else if (parentId == 0 && flange.section) {
        const int which = static_cast<int>(param(edge, kParamChainEnd, 0.0));
        const std::optional<Flange::Edge>& found = which == 1 ? flange.chainStart : flange.chainEnd;
        if ((which != 1 && which != 2) || !found) {
            reason = "it stands on neither end of the sheet";
            return std::nullopt;
        }
        foot = *found;
        side = param(edge, kParamSide, t);
    } else if (parentId == 0) {
        const auto found = plateEdgeOf(flange, {param(edge, kParamEdgeAx, 0.0), param(edge, kParamEdgeAy, 0.0)},
                                       {param(edge, kParamEdgeBx, 0.0), param(edge, kParamEdgeBy, 0.0)},
                                       param(edge, kParamStart, 0.0), param(edge, kParamEnd, 0.0));
        if (!found) {
            if (auto round = roundWall(flange, edge, params, *section, reason, drawing)) {
                return round;
            }
            if (!reason.empty()) {
                return std::nullopt;
            }
            reason = flange.bends.empty()
                         ? "the edge it stood on is no longer a straight outer edge of the plate"
                         : "the edge it stood on is no longer a straight outer edge of the plate, or a bend "
                           "of the plate crosses it: give the wall gaps so that it stands on one side of the bend";
            return std::nullopt;
        }
        foot = *found;
        side = param(edge, kParamSide, flange.to) - flange.from;
        onPlate = true;
    } else {
        const int wallSide = static_cast<int>(param(edge, kParamWallSide, 0.0));
        const auto found = flange.ends.find(parentId);
        const auto flanks = flange.sides.find(parentId);
        if (found == flange.ends.end() || (wallSide != 0 && flanks == flange.sides.end())) {
            reason = "the wall it stood on no longer exists";
            return std::nullopt;
        }
        foot = wallSide == 1 ? flanks->second[0] : wallSide == 2 ? flanks->second[1] : found->second;
        if (foot.gone) {
            reason = "that side of the wall is cut at a slant and cannot carry a wall";
            return std::nullopt;
        }
        side = param(edge, kParamSide, t);
    }
    bool up = std::abs(side - t) <= std::abs(side);
    if (param(edge, kParamReverse, 0.0) != 0.0) {
        up = !up;
    }
    const Vec3 rise = up ? foot.up : Vec3{-foot.up[0], -foot.up[1], -foot.up[2]};
    // The foot of the wall, on the face it rises from, with the gaps taken off its ends.
    const Vec3 p = add3(foot.p, foot.up, up ? t : 0.0);
    const Vec3 q = add3(foot.q, foot.up, up ? t : 0.0);
    const Vec3 run = {q[0] - p[0], q[1] - p[1], q[2] - p[2]};
    const double whole = std::sqrt(dot3(run, run));
    // Gaps at the ends; a negative gap makes the wall longer than its edge.
    double start = param(edge, kParamStart, 0.0);
    double end = param(edge, kParamEnd, 0.0);
    // In an inner corner of the plate shared with another wall the gap follows the bend: a
    // thicker sheet or a larger radius set later does not bring the two walls into each other.
    const double clearOfCorner = std::max(section->allowance, params.radius + t) + std::max(0.2, t / 2.0);
    if (param(edge, kParamCornerStart, 0.0) != 0.0) {
        start = std::max(start, clearOfCorner);
    }
    if (param(edge, kParamCornerEnd, 0.0) != 0.0) {
        end = std::max(end, clearOfCorner);
    }
    // Set into the plate, so that its outer or its inner face is flush with the side.
    const int position = static_cast<int>(param(edge, kParamPosition, 0.0));
    double inset = 0.0;
    if (position == 1 || position == 2) {
        const bool onEnd = parentId != 0 && static_cast<int>(param(edge, kParamWallSide, 0.0)) == 0;
        // A wall bent further than square (a hem, a rolled edge too) reaches as far out as a
        // square one, by its bend: with its outside flush the part stays as long as the plate.
        // Its inner face is nowhere along the side, so only a square wall can have that flush.
        const bool square = std::abs(params.angle - 90.0) < 1e-6;
        if ((!onPlate && !onEnd) || flange.section || (!square && (position == 2 || params.angle < 90.0))) {
            reason = position == 1 && onPlate && !flange.section
                         ? "only a wall bent by 90 degrees or more can be set with its outside flush with the side"
                         : "only a wall bent square on a side of a plate or on the end of a wall can be set flush with it";
            return std::nullopt;
        }
        inset = position == 1 ? params.radius + t : params.radius;
        if (onEnd) {
            // On the end of a wall: that wall is cut back for the bend, over its whole end.
            if (std::abs(start) > 1e-9 || std::abs(end) > 1e-9) {
                reason = "a wall set flush with the end of a wall takes the whole end: no gaps";
                return std::nullopt;
            }
            if (foot.flat < inset + 1e-6) {
                reason = "the wall it stands on is too low to be cut back for the bend";
                return std::nullopt;
            }
            auto flanks = flange.sides.find(parentId);
            if (flanks != flange.sides.end()) {
                // The sides of that wall end where it was cut back.
                Flange::Edge& first = flanks->second[0];
                Flange::Edge& second = flanks->second[1];
                first.q = add3(first.q, foot.out, -inset);
                first.fq = {first.fq.x - foot.fout.x * inset, first.fq.y - foot.fout.y * inset};
                second.p = add3(second.p, foot.out, -inset);
                second.fp = {second.fp.x - foot.fout.x * inset, second.fp.y - foot.fout.y * inset};
            }
        }
    }
    bool crowded = false;
    if (onPlate && loopAt(flange.plate, foot.profile) != nullptr) {
        const core::Loop& outer = *loopAt(flange.plate, foot.profile);
        const std::size_t sides = outer.points.size();
        const core::Point2 along{(foot.fq.x - foot.fp.x), (foot.fq.y - foot.fp.y)};
        const double length = std::hypot(along.x, along.y);
        // Walls on the neighbouring sides that come right up to a shared
        // square corner: where one is set into the plate, the plate is gone
        // there and this wall starts beyond it; and the plate must not be
        // cut away from under one that is not.
        for (const Flange::Taken& other : flange.taken) {
            if (other.profile != foot.profile || length < 1e-9) {
                continue;
            }
            const core::Point2 out = core::plateEdgeOutward(outer, other.index);
            const double turn = (out.x * along.x + out.y * along.y) / length;
            const bool before = other.index == (foot.index + sides - 1) % sides && other.end <= 1e-9 && turn < -1.0 + 1e-6;
            const bool after = other.index == (foot.index + 1) % sides && other.start <= 1e-9 && turn > 1.0 - 1e-6;
            // This wall set into the plate beside one that is not: cut back right up to the
            // corner the plate would be gone from under that wall's last piece. This wall
            // starts a sheet's thickness from the corner instead, and that strip of the plate
            // stays to carry the other wall.
            if (inset > 0.0 && other.inset <= 1e-9) {
                if (before && start > -1e-9 && start < t) {
                    start = t;
                }
                if (after && end > -1e-9 && end < t) {
                    end = t;
                }
            }
            if (before && other.inset > 0.0) {
                start = std::max(start, other.inset);
            }
            if (after && other.inset > 0.0) {
                end = std::max(end, other.inset);
            }
        }
        if (inset > 0.0 && (start < 0.0 || end < 0.0)) {
            reason = "a wall set flush with the side cannot be longer than the side";
            return std::nullopt;
        }
        flange.taken.push_back({foot.profile, foot.index, start, end, inset});
        // Closing corners: where the side before or after this one carries a
        // wall bent the same way that comes right up to the shared corner,
        // and the corner is a square outer one, this wall runs on as far as
        // the outer face of that wall.
        if (param(edge, kParamCloseCorners, 0.0) != 0.0 && inset <= 0.0 && length > 1e-9 &&
            std::abs(params.angle - 90.0) < 1e-6) {
            for (const Flange::Standing& other : flange.standing) {
                if (other.profile != foot.profile || other.up != up) {
                    continue;
                }
                const core::Point2 out = core::plateEdgeOutward(outer, other.index);
                const double turn = (out.x * along.x + out.y * along.y) / length;
                if (other.index == (foot.index + sides - 1) % sides && other.end == 0.0 && start == 0.0 &&
                    turn < -1.0 + 1e-6) {
                    start = -other.reach;
                }
                if (other.index == (foot.index + 1) % sides && other.start == 0.0 && end == 0.0 &&
                    turn > 1.0 - 1e-6) {
                    end = -other.reach;
                }
            }
        }
        // In an inner corner of the plate two walls need the same piece of the sheet.
        for (const Flange::Standing& other : flange.standing) {
            if (other.profile != foot.profile || length < 1e-9) {
                continue;
            }
            const core::Point2 out = core::plateEdgeOutward(outer, other.index);
            const double turn = (out.x * along.x + out.y * along.y) / length;
            const bool before = other.index == (foot.index + sides - 1) % sides && other.end <= 1e-9 && start <= 1e-9 &&
                                turn > 1.0 - 1e-6;
            const bool after = other.index == (foot.index + 1) % sides && other.start <= 1e-9 && end <= 1e-9 &&
                               turn < -1.0 + 1e-6;
            crowded = crowded || before || after;
        }
        Flange::Standing made;
        made.profile = foot.profile;
        made.index = foot.index;
        made.up = up;
        made.reach = std::abs(params.angle - 90.0) < 1e-6 ? params.radius + t - inset : -1.0;
        made.start = start;
        made.end = end;
        if (made.reach > 1e-9) {
            flange.standing.push_back(made);
        }
    }
    // Reliefs beside the ends of a wall set into the plate, where it does not end at a corner.
    const double relief = inset > 0.0 ? std::max(param(edge, kParamRelief, 0.0), 0.0) : 0.0;
    const double reliefStart = start > 1e-9 ? relief : 0.0;
    const double reliefEnd = end > 1e-9 ? relief : 0.0;
    Wall wall;
    wall.length = whole - start - end - reliefStart - reliefEnd;
    if (whole < 1e-9 || wall.length < 1e-6) {
        reason = relief > 0.0 ? "the gaps and reliefs at its ends leave nothing of the edge for the wall"
                              : "the gaps at its ends leave nothing of the edge for the wall";
        return std::nullopt;
    }
    const Vec3 dir = {run[0] / whole, run[1] / whole, run[2] / whole};
    const Vec3 from = add3(add3(p, dir, start + reliefStart), foot.out, -inset);
    const Vec3 to = add3(add3(q, dir, -end - reliefEnd), foot.out, -inset);
    if (inset > 0.0) {
        const auto seen = core::makeFrame(add3(foot.p, dir, start), dir, foot.out);
        if (seen) {
            Wall::Notch notch;
            notch.frame = *seen;
            const double cut = whole - start - end;
            notch.outline.points = {{0.0, -inset}, {cut, -inset}, {cut, 0.0}, {0.0, 0.0}};
            const bool same = dot3(seen->normal, foot.up) > 0.0;
            notch.low = same ? 0.0 : -t;
            notch.high = same ? t : 0.0;
            wall.notch = notch;
        }
    }
    // The section is drawn looking along the edge: out of the sheet to the
    // right, the wall rising; it is pulled along the edge from the end that
    // makes that so.
    const Vec3 along = {foot.out[1] * rise[2] - foot.out[2] * rise[1], foot.out[2] * rise[0] - foot.out[0] * rise[2],
                        foot.out[0] * rise[1] - foot.out[1] * rise[0]};
    const auto frame = core::makeFrame(dot3(along, dir) > 0.0 ? from : to, foot.out, rise);
    if (!frame) {
        reason = "the edge has no direction";
        return std::nullopt;
    }
    wall.frame = *frame;
    wall.outline = section->outline;
    wall.crowded = crowded;

    // Gussets: ribs across the bend, from the plate up to the wall.
    const int gussets = static_cast<int>(std::lround(param(edge, kParamGussets, 0.0)));
    if (gussets > 0) {
        const double degrees = std::min(params.angle, 180.0);
        const double bent = degrees * pi / 180.0;
        const double width = param(edge, kParamGussetWidth, 4.0);
        const double depth = param(edge, kParamGussetDepth, 10.0);
        // From where the inner faces of the plate and the wall would meet in a sharp corner.
        const double corner = params.radius * std::tan(bent / 2.0);
        if (degrees < 30.0 || degrees > 150.0) {
            reason = "gussets go across a bend of 30 to 150 degrees";
            return std::nullopt;
        }
        if (width < 1e-6 || gussets * width > wall.length - 1e-6) {
            reason = "the gussets are wider together than the wall is long";
            return std::nullopt;
        }
        if (depth < corner + 1e-6 || depth - corner > section->flat + 1e-6) {
            reason = "a gusset reaches from the bend up the wall: its depth is between " + std::to_string(corner) +
                     " and " + std::to_string(corner + section->flat);
            return std::nullopt;
        }
        // Its section: along the inner face of the plate, round the bend inside the sheet, up
        // the inner face of the wall and straight back.
        const double mid = params.radius + t / 2.0;
        const core::Point2 upWall{std::cos(bent), std::sin(bent)};
        const core::Point2 intoWall{std::sin(bent), -std::cos(bent)};
        const core::Point2 arcEnd{params.radius * std::sin(bent), params.radius - params.radius * std::cos(bent)};
        const core::Point2 top{arcEnd.x + upWall.x * (depth - corner), arcEnd.y + upWall.y * (depth - corner)};
        wall.gusset.points = {{corner - depth, 0.0}, {corner - depth, -t / 2.0}};
        const int steps = std::max(4, static_cast<int>(std::ceil(degrees / 7.5)));
        for (int i = 0; i <= steps; ++i) {
            const double turn = bent * i / steps;
            wall.gusset.points.push_back({mid * std::sin(turn), params.radius - mid * std::cos(turn)});
        }
        wall.gusset.points.push_back({top.x + intoWall.x * t / 2.0, top.y + intoWall.y * t / 2.0});
        wall.gusset.points.push_back(top);
        wall.gussetInset = t;
        if (width > 2.0 * t + 0.2) {
            // Behind its sloping face, a thickness away: all of the sheet from there outwards.
            const core::Point2 foot = wall.gusset.points.front();
            const double sx = top.x - foot.x, sy = top.y - foot.y;
            const double slope = std::hypot(sx, sy);
            core::Point2 away{sy / slope, -sx / slope};  // square to the slope
            // ... on the side of the bend, where the middle of the bend is.
            const core::Point2 bendAt{mid * std::sin(bent / 2.0), params.radius - mid * std::cos(bent / 2.0)};
            if ((bendAt.x - foot.x) * away.x + (bendAt.y - foot.y) * away.y < 0.0) {
                away = {-away.x, -away.y};
            }
            const double reach = 4.0 * (slope + params.radius + t);
            const core::Point2 a{foot.x + away.x * t - sx / slope * reach, foot.y + away.y * t - sy / slope * reach};
            const core::Point2 b{top.x + away.x * t + sx / slope * reach, top.y + away.y * t + sy / slope * reach};
            wall.gussetDent.points = {a, b, {b.x + away.x * reach, b.y + away.y * reach}, {a.x + away.x * reach, a.y + away.y * reach}};
            const auto turns = [](const core::Loop& loop) {
                double twice = 0.0;
                for (std::size_t i = 0; i < loop.points.size(); ++i) {
                    const core::Point2& p = loop.points[i];
                    const core::Point2& q = loop.points[(i + 1) % loop.points.size()];
                    twice += p.x * q.y - q.x * p.y;
                }
                return twice;
            };
            if ((turns(wall.gussetDent) > 0.0) != (turns(wall.gusset) > 0.0)) {
                std::reverse(wall.gussetDent.points.begin(), wall.gussetDent.points.end());
            }
        }
        wall.gussetWidth = width;
        for (int i = 0; i < gussets; ++i) {
            wall.gussetsAt.push_back(wall.length * (i + 0.5) / gussets - width / 2.0);
        }
    }

    // The free end of the wall, for a wall that may stand on it: where the
    // section ends, the way the wall runs, and across it from outside to inside.
    const double turned = -pi / 2.0 + params.angle * pi / 180.0;
    const core::Point2 outS{std::cos(turned), std::sin(turned)};
    const core::Point2 upS{-std::sin(turned), std::cos(turned)};
    const core::Point2 tip{outS.x * (params.radius + t) + upS.x * section->flat,
                           params.radius + outS.y * (params.radius + t) + upS.y * section->flat};
    const auto lifted = [&](const Vec3& base) { return add3(add3(base, foot.out, tip.x), rise, tip.y); };
    Flange::Edge free;
    free.p = lifted(from);
    free.q = lifted(to);
    free.out = add3(Vec3{foot.out[0] * upS.x, foot.out[1] * upS.x, foot.out[2] * upS.x}, rise, upS.y);
    free.up = add3(Vec3{-foot.out[0] * outS.x, -foot.out[1] * outS.x, -foot.out[2] * outS.x}, rise, -outS.y);
    // In the flat sheet the wall is a strip laid out from its foot.
    const double width = section->allowance + section->flat;
    if (width - inset < 1e-6) {
        reason = "the wall is too low to be set flush with the side";
        return std::nullopt;
    }
    const double flatWhole = std::hypot(foot.fq.x - foot.fp.x, foot.fq.y - foot.fp.y);
    const core::Point2 flatDir{(foot.fq.x - foot.fp.x) / flatWhole, (foot.fq.y - foot.fp.y) / flatWhole};
    const core::Point2 a{foot.fp.x + flatDir.x * start, foot.fp.y + flatDir.y * start};
    const core::Point2 b{foot.fq.x - flatDir.x * end, foot.fq.y - flatDir.y * end};
    free.profile = foot.profile;
    free.fp = {a.x + flatDir.x * reliefStart + foot.fout.x * (width - inset),
               a.y + flatDir.y * reliefStart + foot.fout.y * (width - inset)};
    free.fq = {b.x - flatDir.x * reliefEnd + foot.fout.x * (width - inset),
               b.y - flatDir.y * reliefEnd + foot.fout.y * (width - inset)};
    free.fout = foot.fout;
    free.flat = section->flat;
    free.flatUp = up ? foot.flatUp : -foot.flatUp;
    // The two sides of the wall's straight part, from the bend to its end:
    // a wall can stand on them too (a tab round a corner).
    double mitreStart = 0.0, mitreEnd = 0.0;
    {
        const auto back = [&](const Vec3& tip) { return add3(tip, free.out, -section->flat); };
        const core::Point2 flatBack{-foot.fout.x * section->flat, -foot.fout.y * section->flat};
        Flange::Edge first = free, second = free;
        first.p = back(free.p);
        first.q = free.p;
        first.out = {-dir[0], -dir[1], -dir[2]};
        first.fp = {free.fp.x + flatBack.x, free.fp.y + flatBack.y};
        first.fq = free.fp;
        first.fout = {-flatDir.x, -flatDir.y};
        second.p = free.q;
        second.q = back(free.q);
        second.out = dir;
        second.fp = free.fq;
        second.fq = {free.fq.x + flatBack.x, free.fq.y + flatBack.y};
        second.fout = flatDir;
        // Mitred ends: the straight part is cut at a slant from where the bend ends.
        const double slantStart = param(edge, kParamMitreStart, 0.0);
        const double slantEnd = param(edge, kParamMitreEnd, 0.0);
        if (slantStart < 0.0 || slantEnd < 0.0 || slantStart > 85.0 || slantEnd > 85.0) {
            reason = "a mitre is between 0 and 85 degrees";
            return std::nullopt;
        }
        mitreStart = section->flat * std::tan(slantStart * pi / 180.0);
        mitreEnd = section->flat * std::tan(slantEnd * pi / 180.0);
        if (mitreStart + mitreEnd > wall.length - 1e-6) {
            reason = "the mitres take the whole end of the wall: make them smaller or the wall lower";
            return std::nullopt;
        }
        const double far = 1.0 + section->flat;
        const auto trim = [&](const Vec3& corner, double sign, double taken) {
            // Seen square to the wall: x along the edge, y out to its end.
            const auto seen = core::makeFrame(back(corner), dir, free.out);
            if (!seen || taken < 1e-9) {
                return;
            }
            // Two lips mitred to meet in a corner would touch all along the mitre and be one piece
            // in the body: a ring of sheet with no seam, which nothing that reads the body later
            // (a STEP file of it, say) can lay flat as it was made. The body is cut a hair more
            // slanted than the flat sheet, a few thousandths of a millimetre at the lip's end: they
            // stay two.
            const double asked = std::atan2(taken, section->flat);
            const double slope = asked < 84.9 * pi / 180.0 ? std::tan(asked + 0.005 * pi / 180.0) : taken / section->flat;
            core::Loop cut;
            cut.points = {{0.0, 0.0},
                          {sign * slope * (section->flat + far), section->flat + far},
                          {-sign * far, section->flat + far},
                          {-sign * far, 0.0}};
            wall.trims.push_back({*seen, cut});
        };
        trim(free.p, 1.0, mitreStart);
        trim(free.q, -1.0, mitreEnd);
        wall.reach = t + 1.0;
        first.gone = mitreStart > 1e-9;
        second.gone = mitreEnd > 1e-9;
        flange.sides[edge.id] = {first, second};
        free.p = add3(free.p, dir, mitreStart);
        free.q = add3(free.q, dir, -mitreEnd);
        free.fp = {free.fp.x + flatDir.x * mitreStart, free.fp.y + flatDir.y * mitreStart};
        free.fq = {free.fq.x - flatDir.x * mitreEnd, free.fq.y - flatDir.y * mitreEnd};
    }
    if (loopAt(flange.flat, foot.profile) != nullptr) {
        core::Loop& outer = *loopAt(flange.flat, foot.profile);
        const auto index = core::sideHolding(outer, start < 0.0 ? foot.fp : a, end < 0.0 ? foot.fq : b);
        if (!index) {
            reason = "another wall already stands on this part of the edge";
            return std::nullopt;
        }
        core::addFlatStrip(outer, *index, a, b, foot.fout, width, section->allowance, drawing, mitreStart, mitreEnd, inset,
                           reliefStart, reliefEnd);
        if (drawing != nullptr) {
            drawing->bends.resize(drawing->bendLines.size() - 1);
            drawing->bends.push_back({params.angle, params.radius, free.flatUp > 0.0});
        }
        // Where the gussets are pressed: across the strip the bend takes up.
        for (const double at : wall.gussetsAt) {
            const auto on = [&](double along, double across) {
                return core::Point2{a.x + flatDir.x * (reliefStart + along) + foot.fout.x * (across - inset),
                                    a.y + flatDir.y * (reliefStart + along) + foot.fout.y * (across - inset)};
            };
            core::Loop mark;
            mark.points = {on(at, 0.0), on(at + wall.gussetWidth, 0.0), on(at + wall.gussetWidth, section->allowance),
                           on(at, section->allowance)};
            flange.pressed.push_back(mark);
        }
    }
    flange.ends[edge.id] = free;
    ++flange.walls;
    return wall;
}

// Cuts the groove of a thread into a body: a V wound round the axis, which
// starts at 'origin' and runs 'length' along 'axis'. It begins one pitch
// before the origin, so that the thread runs out at the open end. Null when
// the kernel cannot. The pieces cut away are added to 'cutAway'.
Shape threadGroove(Kernel& kernel, const std::array<double, 3>& origin, const std::array<double, 3>& axis,
                   const std::array<double, 3>& side, double diameter, double pitch, double length,
                   bool internal, const Shape& body, std::vector<Shape>* cutAway) {
    const double outer = diameter / 2.0;
    const double deep = pitch * (internal ? 0.5413 : 0.6134);
    if (pitch <= 0.0 || length <= 0.0 || outer - deep <= pitch * 0.2) {
        return {};
    }
    // A little past the surface it is cut from, and a little narrower than
    // the pitch, so that neighbouring turns do not touch.
    const double over = pitch * 0.1;
    const double half = pitch * 0.47 * (deep + over) / deep;
    std::vector<core::Point2> outline;
    if (internal) {
        outline = {{outer - deep - over, -half}, {outer, 0.0}, {outer - deep - over, half}};
    } else {
        outline = {{outer + over, -half}, {outer - deep, 0.0}, {outer + over, half}};
    }
    const Shape groove = kernel.helix(outline, origin, axis, side, pitch, -pitch, length);
    const Shape cut = groove.isNull() ? Shape{} : kernel.cut(body, groove);
    // A cut that went wrong shows in the volume: it must take a little away.
    if (cut.isNull() || kernel.volume(cut) >= kernel.volume(body) || kernel.volume(cut) <= 0.0) {
        return {};
    }
    if (cutAway != nullptr) {
        cutAway->push_back(groove);
    }
    return cut;
}

std::array<double, 3> inPlane(const core::SketchFrame& plane, const core::Point2& v) {
    return {plane.x[0] * v.x + plane.y[0] * v.y, plane.x[1] * v.x + plane.y[1] * v.y,
            plane.x[2] * v.x + plane.y[2] * v.y};
}
double dot3(const std::array<double, 3>& a, const std::array<double, 3>& b) {
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

// What the cuts and holes after a base flange take out of its sheet, laid
// out flat. For a bent sheet a loop is in (distance along the flat sheet,
// height above the flange's sketch plane); for a plate it is in the
// coordinates of the plate's sketch. Only what is cut square through a flat
// face, clear of the bends, can be laid out; 'missed' counts the rest.
std::vector<core::Loop> cutsOnFlat(const core::Document& document, const Flange& flange, core::FeatureId stopBefore,
                                   const std::function<const core::Sketch&(const core::Feature&)>& sketchOf,
                                   int& missed, bool forms = false,
                                   std::vector<std::array<core::Point2, 2>>* formCuts = nullptr);

std::vector<core::Loop> cutsOnFlat(const core::Document& document, const Flange& flange,
                                   core::FeatureId stopBefore,
                                   const std::function<const core::Sketch&(const core::Feature&)>& sketchOf,
                                   int& missed, bool forms, std::vector<std::array<core::Point2, 2>>* formCuts) {
    std::vector<core::Loop> flat;
    missed = 0;
    const double thickness = param(*flange.feature, kParamThickness, 0.0);
    const std::array<double, 3>& up = flange.frame.normal;
    bool after = false;
    std::size_t bendsSoFar = 0;
    for (const core::Feature& feature : document.features()) {
        if (stopBefore != 0 && feature.id == stopBefore) {
            break;
        }
        if (feature.id == flange.feature->id) {
            after = true;
            continue;
        }
        if (param(feature, core::kParamOnFlat, 0.0) != 0.0) {
            continue;  // made on the flat sheet itself: not something to lay out
        }
        // A cut meets the plate as it was bent when the cut was made.
        if (after && feature.type == core::FeatureType::SketchedBend && document.isActive(feature.id)) {
            for (const Flange::Bend& bend : flange.bends) {
                bendsSoFar += bend.feature == feature.id ? 1 : 0;
            }
        }
        // What changes the body in a way the sheet's own book-keeping does not follow (a
        // pattern of holes, rounded corners, a boss): the flat sheet drawn from it would
        // silently lack it, so it counts as not laid out and the body itself is unfolded.
        // A pattern of nothing but pressed shapes leaves the flat sheet as it is.
        const std::function<bool(const core::Feature&, int)> pressedOnly = [&](const core::Feature& pattern, int deep) {
            bool only = !pattern.sources.empty() && deep < 5;
            for (const core::FeatureId sourceId : pattern.sources) {
                const core::Feature* source = document.find(sourceId);
                const bool nested = source != nullptr && (source->type == core::FeatureType::LinearPattern ||
                                                          source->type == core::FeatureType::CircularPattern ||
                                                          source->type == core::FeatureType::Mirror);
                // Cuts and holes are laid out again where each instance lies, like pressed shapes.
                only = only && source != nullptr &&
                       (source->type == core::FeatureType::Form || source->type == core::FeatureType::EdgeFlange ||
                        source->type == core::FeatureType::SketchedBend ||
                        ((source->type == core::FeatureType::Cut || source->type == core::FeatureType::Hole) &&
                         param(*source, core::kParamOnFlat, 0.0) == 0.0) ||
                        (nested && pressedOnly(*source, deep + 1)));
            }
            return only;
        };
        const bool onlyPressed = pressedOnly(feature, 0);
        if (!forms && after && document.isActive(feature.id) && !onlyPressed) {
            switch (feature.type) {
                case core::FeatureType::Extrude:
                case core::FeatureType::Revolve:
                case core::FeatureType::LinearPattern:
                case core::FeatureType::CircularPattern:
                case core::FeatureType::Mirror:
                case core::FeatureType::Shell:
                case core::FeatureType::Sweep:
                case core::FeatureType::Loft:
                case core::FeatureType::Draft:
                case core::FeatureType::Rib:
                case core::FeatureType::StructuralMember:
                case core::FeatureType::Thread:
                case core::FeatureType::Fillet:
                case core::FeatureType::Chamfer:
                case core::FeatureType::Import:
                case core::FeatureType::Gear:
                    ++missed;
                    break;
                default:
                    break;
            }
        }
        // A pattern or mirror of cuts, holes or shapes pressed into the sheet: each of them again
        // where an instance lies.
        const bool repeats = feature.type == core::FeatureType::LinearPattern ||
                             feature.type == core::FeatureType::CircularPattern ||
                             feature.type == core::FeatureType::Mirror;
        const core::Feature& when = feature;  // a copy is made when its pattern is
        const auto layOut = [&](const core::Feature& feature, const core::Transform* copy) {
        const std::size_t before = flat.size();
        const auto loopsOf = [&](const core::Feature& feature, const core::Transform* copy) {
        const bool hole = !forms && feature.type == core::FeatureType::Hole;
        // What is pressed into the sheet lies on its face: it reaches no deeper than the sheet.
        const bool through = !forms && param(feature, kParamThrough, 0.0) != 0.0;
        const double depth = forms ? thickness : param(feature, kParamDepth, 0.0);
        for (const core::FeatureId sketchId : sketchesOf(feature)) {
            const core::Feature* sketchFeature = document.find(sketchId);
            if (sketchFeature == nullptr || !sketchFeature->sketch || !document.isActive(sketchId)) {
                continue;
            }
            const core::Sketch& sketch = sketchOf(*sketchFeature);
            core::SketchFrame cut = core::frameOf(sketch);
            if (copy != nullptr) {
                // An instance of a pattern: the same sketch, where the instance lies.
                const std::array<double, 3> origin = copy->apply(cut.origin);
                const std::array<double, 3> alongX = copy->apply(add3(cut.origin, cut.x, 1.0));
                const std::array<double, 3> alongY = copy->apply(add3(cut.origin, cut.y, 1.0));
                const auto moved = core::makeFrame(origin, {alongX[0] - origin[0], alongX[1] - origin[1], alongX[2] - origin[2]},
                                                   {alongY[0] - origin[0], alongY[1] - origin[1], alongY[2] - origin[2]});
                if (!moved) {
                    continue;
                }
                cut = *moved;
            }
            std::vector<core::Loop> loops;
            if (hole) {
                for (const core::SketchCircle& circle : sketch.circles) {
                    core::Loop loop;
                    loop.isCircle = true;
                    loop.center = circle.center;
                    loop.radius = param(feature, kParamDiameter, 0.0) / 2.0;
                    loops.push_back(loop);
                }
            } else {
                for (const core::Profile& profile : core::findProfiles(sketch)) {
                    loops.push_back(profile.outer);
                }
            }
            // A loop of the cut, carried to flat coordinates: 'across' and
            // 'rise' say where a model point lies in them.
            const auto carried = [&](const core::Loop& loop, const auto& place) {
                const core::Point2 o = place(cut.point({0.0, 0.0}));
                const core::Point2 ex = place(cut.point({1.0, 0.0}));
                const core::Point2 ey = place(cut.point({0.0, 1.0}));
                const bool mirrored = (ex.x - o.x) * (ey.y - o.y) - (ex.y - o.y) * (ey.x - o.x) < 0.0;
                core::Loop moved = loop;
                moved.center = place(cut.point(loop.center));
                for (core::Point2& p : moved.points) {
                    p = place(cut.point(p));
                }
                for (core::LoopEdge& edge : moved.edges) {
                    if (edge.isArc) {
                        edge.center = place(cut.point(edge.center));
                        edge.counterClockwise = edge.counterClockwise != mirrored;
                    }
                }
                return moved;
            };
            std::vector<bool> placed(loops.size(), false);
            std::vector<bool> crossesWall(loops.size(), false);
            // Where a wall is set into the plate, the strip of the plate along that side is the
            // wall's bend: a cut that reaches into it is not a hole in the flat plate as drawn, and
            // only the body shows what it takes.
            const auto reachesSetInBend = [&](const core::Loop& onPlate) {
                bool inBend = false;
                const std::vector<core::Point2> corners = core::outline(onPlate);
                for (const Flange::Taken& strip : flange.taken) {
                    const core::Loop* side = strip.inset > 1e-9 ? loopAt(flange.plate, strip.profile) : nullptr;
                    if (side == nullptr || side->isCircle || strip.index >= side->points.size()) {
                        continue;
                    }
                    const core::Point2& from = side->points[strip.index];
                    const core::Point2& to = side->points[(strip.index + 1) % side->points.size()];
                    const double length = std::hypot(to.x - from.x, to.y - from.y);
                    if (length < 1e-9) {
                        continue;
                    }
                    const core::Point2 along{(to.x - from.x) / length, (to.y - from.y) / length};
                    const core::Point2 out = core::plateEdgeOutward(*side, strip.index);
                    for (std::size_t k = 0; k < corners.size() && !inBend; ++k) {
                        const core::Point2& a = corners[k];
                        const core::Point2& b = corners[(k + 1) % corners.size()];
                        const int steps = std::clamp(
                            static_cast<int>(std::hypot(b.x - a.x, b.y - a.y) / (strip.inset / 2.0)) + 1, 1, 2000);
                        for (int step = 0; step < steps && !inBend; ++step) {
                            const core::Point2 at{a.x + (b.x - a.x) * step / steps, a.y + (b.y - a.y) * step / steps};
                            const double run = (at.x - from.x) * along.x + (at.y - from.y) * along.y;
                            const double deep = -((at.x - from.x) * out.x + (at.y - from.y) * out.y);
                            inBend = run > strip.start + 1e-6 && run < length - strip.end - 1e-6 && deep > -1e-6 &&
                                     deep < strip.inset - 1e-6;
                        }
                    }
                }
                return inBend;
            };
            if (!flange.section) {
                // A plate: only a cut square to it goes through it. On a
                // bent plate that is the flat part the cut was made on: its
                // points are taken back to where they lay in the flat plate.
                if (bendsSoFar == 0) {
                    if (std::abs(std::abs(dot3(cut.normal, up)) - 1.0) < 1e-6) {
                        for (std::size_t i = 0; i < loops.size(); ++i) {
                            const core::Loop moved = carried(loops[i], [&](const std::array<double, 3>& p) {
                                return flange.frame.project(p);
                            });
                            // A cut that reaches over a side where a wall stands crosses the bend:
                            // what it takes out of the bend and the wall is not this loop laid flat.
                            bool overWall = false;
                            for (std::size_t sheet = 0; sheet < flange.flat.size() && sheet < flange.plate.size(); ++sheet) {
                                core::Profile hole;
                                hole.outer = moved;
                                core::Profile plate;
                                plate.outer = flange.plate[sheet].outer;
                                core::Profile whole;
                                whole.outer = flange.flat[sheet].outer;
                                for (const core::Point2& corner : core::outline(moved)) {
                                    overWall = overWall || (core::insideProfile(whole, corner) &&
                                                            !core::insideProfile(plate, corner) &&
                                                            core::boundaryDistance(plate, corner) > 1e-6);
                                }
                                for (const core::Point2& corner : core::outline(whole.outer)) {
                                    overWall = overWall || (core::insideProfile(hole, corner) &&
                                                            !core::insideProfile(plate, corner) &&
                                                            core::boundaryDistance(plate, corner) > 1e-6);
                                }
                            }
                            if (overWall) {
                                continue;
                            }
                            if (reachesSetInBend(moved)) {
                                crossesWall[i] = true;
                                continue;
                            }
                            flat.push_back(moved);
                            placed[i] = true;
                        }
                    }
                } else {
                    for (std::size_t i = 0; i < loops.size(); ++i) {
                        // Where the loop lies in the model, at the height of each face of the plate.
                        const std::vector<core::Point2> around = core::outline(loops[i]);
                        if (around.empty()) {
                            continue;
                        }
                        // A cut of a given depth is laid out on the first part of the plate it is
                        // square to; one through everything on every such part (both legs of a U).
                        for (std::size_t mask = 0; mask < (std::size_t{1} << bendsSoFar) && (through || !placed[i]);
                             ++mask) {
                            core::Transform where;
                            for (std::size_t k = 0; k < bendsSoFar; ++k) {
                                if ((mask >> k) & 1U) {
                                    where = flange.bends[k].motion * where;
                                }
                            }
                            const std::array<double, 3> zero = where.apply({0.0, 0.0, 0.0});
                            const std::array<double, 3> tip = where.apply(up);
                            const std::array<double, 3> across = {tip[0] - zero[0], tip[1] - zero[1], tip[2] - zero[2]};
                            const core::Transform back = where.inverse();
                            // Whether a point of the flat plate is sheet of this part of it.
                            const auto onPart = [&](const core::Point2& p) {
                                bool on = false;
                                for (const core::Profile& plate : flange.plate) {
                                    on = on || (core::insideProfile(plate, p) && core::boundaryDistance(plate, p) > 1e-6);
                                }
                                for (std::size_t k = 0; k < bendsSoFar && on; ++k) {
                                    on = sideOf(flange.bends[k], p) == (((mask >> k) & 1U) != 0 ? 1 : -1);
                                }
                                return on;
                            };
                            if (std::abs(std::abs(dot3(cut.normal, across)) - 1.0) > 1e-6) {
                                // Not square to this part of the plate. A cut through everything that
                                // passes it takes a slanted piece out of it: only the body shows that.
                                if (through && std::abs(dot3(cut.normal, across)) > 1e-6) {
                                    for (std::size_t k = 0; k < around.size() && !crossesWall[i]; ++k) {
                                        const core::Point2& a = around[k];
                                        const core::Point2& b = around[(k + 1) % around.size()];
                                        for (int step = 0; step < 12 && !crossesWall[i]; ++step) {
                                            const core::Point2 at{a.x + (b.x - a.x) * step / 12.0, a.y + (b.y - a.y) * step / 12.0};
                                            const std::array<double, 3> from = back.apply(cut.point(at));
                                            const std::array<double, 3> ahead = back.apply(add3(cut.point(at), cut.normal, 1.0));
                                            const std::array<double, 3> way = {ahead[0] - from[0], ahead[1] - from[1],
                                                                               ahead[2] - from[2]};
                                            const double climb = dot3(way, up);
                                            for (const double level : {flange.from, flange.to}) {
                                                const std::array<double, 3> hit =
                                                    add3(from, way, (level - flange.frame.height(from)) / climb);
                                                crossesWall[i] = crossesWall[i] || onPart(flange.frame.project(hit));
                                            }
                                        }
                                    }
                                }
                                continue;
                            }
                            const auto place = [&](const std::array<double, 3>& p) {
                                return flange.frame.project(back.apply(p));
                            };
                            bool fits = true;
                            bool some = false;
                            for (const core::Point2& p : core::outline(carried(loops[i], place))) {
                                for (std::size_t k = 0; k < bendsSoFar && fits; ++k) {
                                    fits = sideOf(flange.bends[k], p) == (((mask >> k) & 1U) != 0 ? 1 : -1);
                                }
                                some = some || onPart(p);
                            }
                            const bool inBend = fits && reachesSetInBend(carried(loops[i], place));
                            if (fits && inBend) {
                                crossesWall[i] = true;
                            } else if (fits) {
                                flat.push_back(carried(loops[i], place));
                                placed[i] = true;
                            } else if (through && some) {
                                crossesWall[i] = true;  // partly on this part: it runs into a bend
                            }
                        }
                    }
                }
            } else if (std::abs(dot3(cut.normal, up)) < 1e-6) {
                for (const core::SheetPiece& piece : flange.section->pieces) {
                    const std::array<double, 3> run = inPlane(flange.frame, piece.direction);
                    if (std::abs(dot3(cut.normal, run)) > 1e-6) {
                        continue;  // the cut is not square to this piece
                    }
                    const std::array<double, 3> start = flange.frame.point(piece.from);
                    if (!through) {
                        // Does the cut reach this piece from its sketch plane?
                        const std::array<double, 3> to = {start[0] - cut.origin[0], start[1] - cut.origin[1],
                                                          start[2] - cut.origin[2]};
                        const double near = std::abs(dot3(to, cut.normal));
                        const double side = dot3(inPlane(flange.frame, {-piece.direction.y, piece.direction.x}),
                                                 cut.normal) * thickness;
                        const double far = std::abs(dot3(to, cut.normal) + side);
                        if (std::min(near, far) > depth + 1e-6) {
                            continue;
                        }
                    }
                    const auto place = [&](const std::array<double, 3>& p) {
                        const std::array<double, 3> to = {p[0] - start[0], p[1] - start[1], p[2] - start[2]};
                        return core::Point2{piece.flatStart + dot3(to, run), flange.frame.height(p)};
                    };
                    for (std::size_t i = 0; i < loops.size(); ++i) {
                        const core::Loop moved = carried(loops[i], place);
                        double low = 1e300, high = -1e300;
                        for (const core::Point2& p : core::outline(moved)) {
                            low = std::min(low, p.x);
                            high = std::max(high, p.x);
                        }
                        // All of it on the flat part of the piece, clear of the bends.
                        if (low >= piece.flatStart - 1e-6 && high <= piece.flatStart + piece.length + 1e-6) {
                            flat.push_back(moved);
                            placed[i] = true;
                        }
                    }
                }
            }
            // And through every wall it is square to, where it lies
            // wholly on the wall's straight part and goes right through
            // it. A cut of a given depth goes into the body from its
            // sketch plane, as when the part is built; if it meets
            // nothing that way, the material is on the other side.
            // A wall made after the cut is not cut by it.
            const auto madeLater = [&](core::FeatureId wallId) {
                bool seen = false;
                for (const core::Feature& other : document.features()) {
                    if (other.id == when.id) {
                        seen = true;
                    } else if (other.id == wallId) {
                        return seen;
                    }
                }
                return false;
            };
            const auto throughWalls = [&](double low, double high) {
                int count = 0;
                for (const auto& [wallId, end] : flange.ends) {
                    if (madeLater(wallId)) {
                        continue;
                    }
                    if (std::abs(std::abs(dot3(cut.normal, end.up)) - 1.0) > 1e-6) {
                        // A wall the cut is not square to (one that leans over the plate, say): where
                        // the cut passes through it, what it takes is not its loop laid flat.
                        if (low > -1e299 || end.flat < 1e-9) {
                            continue;
                        }
                        const auto seen = [&](const std::array<double, 3>& p) { return cut.project(p); };
                        core::Loop wall;
                        for (const double lift : {0.0, thickness}) {
                            const std::array<double, 3> p = add3(end.p, end.up, lift);
                            const std::array<double, 3> q = add3(end.q, end.up, lift);
                            for (const std::array<double, 3>& corner :
                                 {p, q, add3(q, end.out, -end.flat), add3(p, end.out, -end.flat)}) {
                                wall.points.push_back(seen(corner));
                            }
                        }
                        // The wall seen along the cut is the hull of its eight corners: two faces, and
                        // the four sides between them.
                        const std::array<std::array<int, 4>, 6> faces = {{{0, 1, 2, 3}, {4, 5, 6, 7}, {0, 1, 5, 4},
                                                                         {1, 2, 6, 5}, {2, 3, 7, 6}, {3, 0, 4, 7}}};
                        for (std::size_t i = 0; i < loops.size(); ++i) {
                            core::Profile hole;
                            hole.outer = loops[i];
                            // Points all along an outline, so that two shapes crossing like a plus sign
                            // are found too.
                            const auto dense = [](const std::vector<core::Point2>& corners) {
                                std::vector<core::Point2> all;
                                for (std::size_t k = 0; k < corners.size(); ++k) {
                                    const core::Point2& a = corners[k];
                                    const core::Point2& b = corners[(k + 1) % corners.size()];
                                    for (int step = 0; step < 12; ++step) {
                                        all.push_back({a.x + (b.x - a.x) * step / 12.0, a.y + (b.y - a.y) * step / 12.0});
                                    }
                                }
                                return all;
                            };
                            const std::vector<core::Point2> around = dense(core::outline(loops[i]));
                            for (const std::array<int, 4>& face : faces) {
                                core::Profile side;
                                for (const int corner : face) {
                                    side.outer.points.push_back(wall.points[static_cast<std::size_t>(corner)]);
                                }
                                double area = 0.0;
                                for (std::size_t k = 0; k < 4; ++k) {
                                    const core::Point2& a = side.outer.points[k];
                                    const core::Point2& b = side.outer.points[(k + 1) % 4];
                                    area += a.x * b.y - b.x * a.y;
                                }
                                if (std::abs(area) < 1e-9) {
                                    continue;  // seen from its edge
                                }
                                bool meets = false;
                                for (const core::Point2& p : around) {
                                    meets = meets || (core::insideProfile(side, p) && core::boundaryDistance(side, p) > 1e-6);
                                }
                                for (const core::Point2& p : dense(side.outer.points)) {
                                    meets = meets || (core::insideProfile(hole, p) && core::boundaryDistance(hole, p) > 1e-6);
                                }
                                crossesWall[i] = crossesWall[i] || meets;
                            }
                        }
                        continue;
                    }
                    const std::array<double, 3> edge = {end.q[0] - end.p[0], end.q[1] - end.p[1],
                                                        end.q[2] - end.p[2]};
                    const double length = std::sqrt(dot3(edge, edge));
                    if (length < 1e-9) {
                        continue;
                    }
                    const std::array<double, 3> along = {edge[0] / length, edge[1] / length, edge[2] / length};
                    const std::array<double, 3> to = {end.p[0] - cut.origin[0], end.p[1] - cut.origin[1],
                                                      end.p[2] - cut.origin[2]};
                    const double one = dot3(to, cut.normal);
                    const double other = one + dot3(end.up, cut.normal) * thickness;
                    if (std::min(one, other) < low - 1e-6 || std::max(one, other) > high + 1e-6) {
                        continue;
                    }
                    // Along the wall's free edge, and back from it towards the bend.
                    const auto onWall = [&](const std::array<double, 3>& p) {
                        const std::array<double, 3> from = {p[0] - end.p[0], p[1] - end.p[1], p[2] - end.p[2]};
                        return core::Point2{dot3(from, along), dot3(from, end.out)};
                    };
                    const core::Point2 flatAlong{(end.fq.x - end.fp.x) / length, (end.fq.y - end.fp.y) / length};
                    for (std::size_t i = 0; i < loops.size(); ++i) {
                        bool inside = true;
                        for (const core::Point2& p : core::outline(carried(loops[i], onWall))) {
                            inside = inside && p.x >= -1e-6 && p.x <= length + 1e-6 && p.y <= 1e-6 &&
                                     p.y >= -end.flat - 1e-6;
                        }
                        if (!inside) {
                            // Partly on the wall (over its end, a side or its bend): what it takes
                            // there changes the outline, which the body itself shows.
                            core::Profile hole;
                            hole.outer = carried(loops[i], onWall);
                            bool meets = false;
                            for (const core::Point2& p : core::outline(hole.outer)) {
                                meets = meets || (p.x > 1e-6 && p.x < length - 1e-6 && p.y < -1e-6 && p.y > -end.flat + 1e-6);
                            }
                            for (int step = 0; step <= 24 && !meets; ++step) {
                                for (const double back : {0.0, end.flat / 2.0, end.flat}) {
                                    const core::Point2 at{length * step / 24.0, -back};
                                    meets = meets || (core::insideProfile(hole, at) && core::boundaryDistance(hole, at) > 1e-6);
                                }
                            }
                            crossesWall[i] = crossesWall[i] || meets;
                            continue;
                        }
                        flat.push_back(carried(loops[i], [&](const std::array<double, 3>& p) {
                            const core::Point2 at = onWall(p);
                            return core::Point2{end.fp.x + flatAlong.x * at.x + end.fout.x * at.y,
                                                end.fp.y + flatAlong.y * at.x + end.fout.y * at.y};
                        }));
                        placed[i] = true;
                        ++count;
                    }
                }
                return count;
            };
            if (through) {
                throughWalls(-1e300, 1e300);
            } else {
                const double outward = sketch.flipped ? -1.0 : 1.0;
                const bool flip = param(feature, kParamFlip, 0.0) != 0.0;
                const bool symmetric = param(feature, kParamSymmetric, 0.0) != 0.0;
                const double direction = flip ? outward : -outward;
                double low = direction > 0.0 ? 0.0 : -depth;
                if (symmetric) {
                    low = -depth / 2.0;
                }
                const bool any = std::count(placed.begin(), placed.end(), true) > 0;
                if (throughWalls(low, low + depth) == 0 && !any && !flip && !symmetric) {
                    throughWalls(low + depth, low + 2.0 * depth);
                }
            }
            for (std::size_t i = 0; i < loops.size(); ++i) {
                missed += !placed[i] || crossesWall[i] ? 1 : 0;
            }
        }
        };
        loopsOf(feature, copy);
        // A louver is cut free along its open side, a bridge along both long sides: lines of
        // the outline as it was laid out (the same choice of side as when it is pressed).
        const double kind = forms && formCuts != nullptr ? param(feature, kParamLouver, 0.0) : 0.0;
        for (std::size_t n = before; kind != 0.0 && n < flat.size(); ++n) {
            const std::vector<core::Point2>& q = flat[n].points;
            if (flat[n].isCircle || q.size() != 4) {
                continue;
            }
            const bool firstLong = std::hypot(q[1].x - q[0].x, q[1].y - q[0].y) >= std::hypot(q[2].x - q[1].x, q[2].y - q[1].y);
            const std::size_t h0 = (firstLong ? 0 : 1) + (param(feature, kParamReverse, 0.0) != 0.0 ? 2 : 0);
            formCuts->push_back({q[(h0 + 2) % 4], q[(h0 + 3) % 4]});
            if (kind == 2.0) {
                formCuts->push_back({q[h0 % 4], q[(h0 + 1) % 4]});
            }
        }
        };
        if (repeats) {
            if (after && document.isActive(feature.id) && onlyPressed) {
                // A pattern repeats what its sources made: a shape itself, or the instances an
                // earlier pattern made of one, each moved on again.
                const std::function<void(const core::Feature&, const core::Transform*, int)> repeat =
                    [&](const core::Feature& pattern, const core::Transform* outer, int deep) {
                        std::string unused;
                        const std::vector<core::Transform> placements = patternPlacements(pattern, unused);
                        for (const core::FeatureId sourceId : pattern.sources) {
                            const core::Feature* source = document.find(sourceId);
                            if (source == nullptr || !document.isActive(sourceId)) {
                                continue;
                            }
                            const bool nested = source->type == core::FeatureType::LinearPattern ||
                                                source->type == core::FeatureType::CircularPattern ||
                                                source->type == core::FeatureType::Mirror;
                            const bool wanted = forms ? source->type == core::FeatureType::Form
                                                      : (source->type == core::FeatureType::Cut ||
                                                         source->type == core::FeatureType::Hole) &&
                                                            param(*source, core::kParamOnFlat, 0.0) == 0.0;
                            if (!wanted && (!nested || deep >= 4)) {
                                continue;
                            }
                            for (const core::Transform& placement : placements) {
                                const core::Transform whole = outer != nullptr ? *outer * placement : placement;
                                if (nested) {
                                    repeat(*source, &whole, deep + 1);
                                } else {
                                    layOut(*source, &whole);
                                }
                            }
                        }
                    };
                repeat(feature, nullptr, 0);
            }
            continue;
        }
        if (!after || !document.isActive(feature.id) ||
            (forms ? feature.type != core::FeatureType::Form
                   : feature.type != core::FeatureType::Cut && feature.type != core::FeatureType::Hole)) {
            continue;
        }
        layOut(feature, nullptr);

    }
    if (!forms) {
        // An opening a collar was drawn up from is that much smaller in the flat sheet.
        for (core::Loop& loop : flat) {
            for (const Flange::Collar& collar : flange.collars) {
                if (loop.isCircle && std::abs(loop.radius - collar.radius) < 1e-6 &&
                    std::hypot(loop.center.x - collar.centre.x, loop.center.y - collar.centre.y) < 1e-6) {
                    loop.radius = collar.flat;
                }
            }
        }
    }
    return flat;
}

}  // namespace

namespace {

// What each feature added to or removed from the body, for patterns.
struct BuildTool {
    Shape shape;
    bool removes = false;
};

// Everything a build carries from one feature to the next.
struct BuildState {
    BuildResult result;
    std::map<core::FeatureId, std::vector<BuildTool>> tools;
    // By how much each shape pressed into the sheet changed the body's volume: a copy of it
    // that lies wholly on the sheet changes it by as much again.
    std::map<core::FeatureId, double> pressedBy;
    std::optional<Flange> flange;
    bool flatShown = false;  // an active flat pattern has rolled the sheet out
};

long long fileStamp(const std::string& path) {
    std::error_code failed;
    const auto time = std::filesystem::last_write_time(
        std::filesystem::path(std::u8string(path.begin(), path.end())), failed);
    return failed ? 0 : static_cast<long long>(time.time_since_epoch().count());
}

}  // namespace

// One entry per feature of the document, in order: the feature as it was,
// and the state of the build after it.
struct BuildCache::Steps {
    struct Step {
        core::Feature feature;
        bool active = true;
        long long stamp = 0;  // of the file an Import feature reads
        BuildState state;
        core::FeatureId flangeFeature = 0;
    };
    std::vector<Step> list;
};

BuildCache::BuildCache() : steps(std::make_unique<Steps>()) {}
BuildCache::~BuildCache() = default;
void BuildCache::clear() {
    steps->list.clear();
}

namespace {

// Whether a pattern repeats nothing but walls and bends of a sheet (or patterns of those): it
// then has no shape of its own to be repeated, its copies are features of their own.
bool wallsOnly(const core::Document& document, const core::Feature& feature, int deep) {
    if (feature.type != core::FeatureType::LinearPattern && feature.type != core::FeatureType::CircularPattern &&
        feature.type != core::FeatureType::Mirror) {
        return false;
    }
    if (feature.sources.empty() || deep > 5) {
        return false;
    }
    for (const core::FeatureId id : feature.sources) {
        const core::Feature* source = document.find(id);
        if (source == nullptr || (source->type != core::FeatureType::EdgeFlange &&
                                  source->type != core::FeatureType::SketchedBend &&
                                  !wallsOnly(document, *source, deep + 1))) {
            return false;
        }
    }
    return true;
}

core::FeatureId repeatedWallId(core::FeatureId pattern, std::size_t instance, std::size_t source) {
    return (pattern << 32) | (static_cast<core::FeatureId>(instance + 1) << 12) | static_cast<core::FeatureId>(source);
}

// Walls among what a pattern or a mirror repeats: each copy is a wall of its own, on the edge
// of the plate where the copy lands, bent and laid flat like any other. The part with those
// walls written out after the pattern; nothing when no pattern repeats a wall.
std::optional<core::Document> withRepeatedWallsOnly(const core::Document& document);
std::optional<core::Document> withCornerGaps(const core::Document& document);

// The part as it is built: with the walls its patterns repeat written out, and with the gaps of
// walls that share an inner corner as the sheet now asks for them. Nothing when the document
// is that already.
std::optional<core::Document> withRepeatedWalls(const core::Document& document) {
    std::optional<core::Document> now = withCornerGaps(document);
    if (auto repeated = withRepeatedWallsOnly(now ? *now : document)) {
        // The copies of walls are written out with the gaps of their sources: nothing more to do.
        return repeated;
    }
    return now;
}

// Walls that gave way to each other in an inner corner of the plate when they were made: the
// gap follows the bends, so with another thickness, radius or height of either wall it is
// what it would be were the walls made now. Nothing when every gap is that already.
std::optional<core::Document> withCornerGaps(const core::Document& document) {
    struct End {
        core::FeatureId wall = 0;
        const char* gap;
        const char* slant;
        const char* mark;
        const char* given;
    };
    std::vector<End> ends;
    for (const core::Feature& feature : document.features()) {
        if (feature.type != core::FeatureType::EdgeFlange || !document.isActive(feature.id)) {
            continue;
        }
        for (const bool atStart : {true, false}) {
            const End end{feature.id, atStart ? kParamStart : kParamEnd, atStart ? kParamMitreStart : kParamMitreEnd,
                          atStart ? kParamCornerStart : kParamCornerEnd, atStart ? kParamCornerStartGap : kParamCornerEndGap};
            const auto given = feature.params.find(end.given);
            // Only a gap that is still the one the corner was given.
            if (param(feature, end.mark, 0.0) != 0.0 && given != feature.params.end() &&
                std::abs(param(feature, end.gap, 0.0) - given->second) < 1e-9) {
                ends.push_back(end);
            }
        }
    }
    if (ends.empty()) {
        return std::nullopt;
    }
    core::Document cleared = document;
    for (const End& end : ends) {
        std::map<std::string, double> params = cleared.find(end.wall)->params;
        params.erase(end.gap);
        params.erase(end.slant);
        params.erase(end.mark);
        params.erase(end.given);
        cleared.setParams(end.wall, params);
    }
    for (const End& end : ends) {
        std::map<std::string, double> params = cleared.find(end.wall)->params;
        for (CornerMitre& fix : mitreInnerCorners(cleared, params)) {
            cleared.setParams(fix.wall, std::move(fix.params));
        }
        cleared.setParams(end.wall, params);
    }
    // A corner that is no longer one (the other wall suppressed, say) keeps what it had.
    bool changed = false;
    for (const End& end : ends) {
        const core::Feature* was = document.find(end.wall);
        std::map<std::string, double> params = cleared.find(end.wall)->params;
        if (params.count(end.mark) == 0) {
            for (const char* key : {end.gap, end.slant, end.mark, end.given}) {
                const auto had = was->params.find(key);
                if (had != was->params.end()) {
                    params[key] = had->second;
                }
            }
            cleared.setParams(end.wall, params);
        }
        for (const char* key : {end.gap, end.slant, end.mark, end.given}) {
            changed = changed || std::abs(param(*was, key, 0.0) - param(*cleared.find(end.wall), key, 0.0)) > 1e-9;
        }
    }
    if (!changed) {
        return std::nullopt;
    }
    return cleared;
}

// Walls among what a pattern or a mirror repeats: each copy is a wall of its own (see above).
std::optional<core::Document> withRepeatedWallsOnly(const core::Document& document) {
    const auto isPattern = [](const core::Feature& feature) {
        return feature.type == core::FeatureType::LinearPattern || feature.type == core::FeatureType::CircularPattern ||
               feature.type == core::FeatureType::Mirror;
    };
    std::vector<core::FeatureId> patterns;
    for (const core::Feature& feature : document.features()) {
        if (!isPattern(feature) || feature.sources.empty() || feature.sources.size() >= 4096 ||
            !document.isActive(feature.id)) {
            continue;
        }
        for (const core::FeatureId sourceId : feature.sources) {
            const core::Feature* source = document.find(sourceId);
            // Walls and bends, or a pattern of them (whose copies are then repeated in turn).
            // (A suppressed wall has nothing to repeat: a pattern of only such walls writes nothing out, and
            // were it counted it would be found not written out again on every build, without end.)
            if (source != nullptr && document.isActive(sourceId) &&
                (source->type == core::FeatureType::EdgeFlange || source->type == core::FeatureType::SketchedBend ||
                 std::find(patterns.begin(), patterns.end(), sourceId) != patterns.end())) {
                bool done = false;  // written out already
                for (const core::Feature& other : document.features()) {
                    done = done || (other.id >> 32) == feature.id;
                }
                if (!done) {
                    patterns.push_back(feature.id);
                }
                break;
            }
        }
    }
    if (patterns.empty()) {
        return std::nullopt;
    }
    core::Document whole = document;
    bool wroteAny = false;
    std::map<core::FeatureId, std::vector<core::FeatureId>> written;  // the copies each pattern made
    for (const core::FeatureId patternId : patterns) {
        core::Feature pattern = *whole.find(patternId);
        // A pattern among what it repeats stands for the copies that pattern made.
        {
            std::vector<core::FeatureId> sources;
            for (const core::FeatureId id : pattern.sources) {
                const auto made = written.find(id);
                if (made != written.end()) {
                    sources.insert(sources.end(), made->second.begin(), made->second.end());
                } else {
                    sources.push_back(id);
                }
            }
            if (sources.size() >= 4096) {
                continue;
            }
            pattern.sources = std::move(sources);
        }
        std::string error;
        const std::vector<core::Transform> placements = patternPlacements(pattern, error);
        // The plate the walls stand on: the last base flange before the pattern.
        const core::Feature* base = nullptr;
        const core::Sketch* outline = nullptr;
        for (const core::Feature& feature : whole.features()) {
            if (feature.id == patternId) {
                break;
            }
            if (feature.type == core::FeatureType::BaseFlange && whole.isActive(feature.id)) {
                const std::vector<core::FeatureId> used = sketchesOf(feature);
                const core::Feature* sketchFeature = used.empty() ? nullptr : whole.find(used.front());
                base = &feature;
                outline = sketchFeature != nullptr && sketchFeature->sketch ? &*sketchFeature->sketch : nullptr;
            }
        }
        const std::vector<core::Profile> plate = outline != nullptr ? core::findProfiles(*outline) : std::vector<core::Profile>{};
        const core::SketchFrame frame = outline != nullptr ? core::frameOf(*outline) : core::SketchFrame{};
        std::vector<core::Feature> copies;
        for (std::size_t instance = 0; instance < placements.size(); ++instance) {
            const core::Transform& placement = placements[instance];
            const bool mirrored = pattern.type == core::FeatureType::Mirror;
            for (std::size_t k = 0; k < pattern.sources.size(); ++k) {
                const core::Feature* source = whole.find(pattern.sources[k]);
                if (source != nullptr && source->type == core::FeatureType::SketchedBend && whole.isActive(source->id)) {
                    // A bend along a line: the line drawn again where the copy is, on the same
                    // face, and a bend along it like one drawn there.
                    const std::vector<core::FeatureId> lines = sketchesOf(*source);
                    const core::Feature* drawn = lines.empty() ? nullptr : whole.find(lines.front());
                    core::Feature bend = *source;
                    bend.id = repeatedWallId(patternId, instance, k);
                    bend.name = pattern.name;
                    if (drawn == nullptr || !drawn->sketch) {
                        bend.params[kParamRepeatMiss] = 1.0;
                        copies.push_back(std::move(bend));
                        continue;
                    }
                    core::Feature line = *drawn;
                    line.id = bend.id | (core::FeatureId{1} << 31);
                    const core::SketchFrame on = core::frameOf(*line.sketch);
                    bool stays = true;
                    const auto moved = [&](const core::Point2& p) {
                        const std::array<double, 3> to = placement.apply(on.point(p));
                        stays = stays && std::abs(on.height(to)) < 1e-6;
                        return on.project(to);
                    };
                    for (core::SketchLine& each : line.sketch->lines) {
                        each.a = moved(each.a);
                        each.b = moved(each.b);
                    }
                    line.sketch->circles.clear();
                    line.sketch->arcs.clear();
                    line.sketch->constraints.clear();
                    const std::array<double, 3> zero = placement.apply({0.0, 0.0, 0.0});
                    const std::array<double, 3> tip = placement.apply(on.normal);
                    stays = stays && (tip[0] - zero[0]) * on.normal[0] + (tip[1] - zero[1]) * on.normal[1] +
                                             (tip[2] - zero[2]) * on.normal[2] > 1.0 - 1e-9;
                    if (!stays) {
                        bend.params[kParamRepeatMiss] = 1.0;
                    }
                    bend.sketches = {line.id};
                    bend.params.erase(kParamSketch);
                    copies.push_back(std::move(line));
                    copies.push_back(std::move(bend));
                    continue;
                }
                if (source == nullptr || source->type != core::FeatureType::EdgeFlange || !whole.isActive(source->id)) {
                    continue;
                }
                core::Feature copy = *source;
                copy.id = repeatedWallId(patternId, instance, k);
                copy.name = pattern.name;
                const auto swapped = [&](const char* one, const char* other) {
                    const auto a = copy.params.find(one), b = copy.params.find(other);
                    const std::optional<double> first = a != copy.params.end() ? std::optional<double>(a->second) : std::nullopt;
                    const std::optional<double> second = b != copy.params.end() ? std::optional<double>(b->second) : std::nullopt;
                    copy.params.erase(one);
                    copy.params.erase(other);
                    if (first) {
                        copy.params[other] = *first;
                    }
                    if (second) {
                        copy.params[one] = *second;
                    }
                };
                const auto turnedRound = [&] {
                    swapped(kParamStart, kParamEnd);
                    swapped(kParamMitreStart, kParamMitreEnd);
                    swapped(kParamCornerStart, kParamCornerEnd);
                    swapped(kParamCornerStartGap, kParamCornerEndGap);
                };
                const auto parentId = static_cast<core::FeatureId>(param(*source, kParamParent, 0.0));
                if (parentId != 0) {
                    // On a wall: it goes with that wall's copy.
                    const auto with = std::find(pattern.sources.begin(), pattern.sources.end(), parentId);
                    if (with == pattern.sources.end()) {
                        copy.params[kParamRepeatMiss] = 2.0;
                    } else {
                        copy.params[kParamParent] = static_cast<double>(
                            repeatedWallId(patternId, instance, static_cast<std::size_t>(with - pattern.sources.begin())));
                        if (mirrored) {
                            turnedRound();
                            const int side = static_cast<int>(param(*source, kParamWallSide, 0.0));
                            if (side == 1 || side == 2) {
                                copy.params[kParamWallSide] = side == 1 ? 2.0 : 1.0;
                            }
                        }
                    }
                    copies.push_back(std::move(copy));
                    continue;
                }
                if (param(*source, kParamChainPiece, 0.0) >= 0.5 || param(*source, kParamChainArc, 0.0) >= 0.5) {
                    // On a side of a piece or of a rolled part of a sheet drawn from its edge: the
                    // copy goes on the side its foot lands on, which may be another piece's or the
                    // other side of the sheet.
                    bool found = false;
                    const core::Feature* sketchFeature = nullptr;
                    if (base != nullptr) {
                        const std::vector<core::FeatureId> used = sketchesOf(*base);
                        sketchFeature = used.empty() ? nullptr : whole.find(used.front());
                    }
                    const auto sheet = sketchFeature != nullptr && sketchFeature->sketch && plate.empty()
                                           ? chainSheetOf(*base, *sketchFeature->sketch)
                                           : std::nullopt;
                    // Each side as its two ends on the sketched face and the way to the thickness there.
                    struct Foot {
                        int piece = 0, arc = 0, side = 0;
                        std::array<double, 3> p{}, q{}, up{};
                    };
                    std::vector<Foot> feet;
                    if (sheet) {
                        for (std::size_t i = 0; i < sheet->chainSides.size(); ++i) {
                            if (sheet->section->pieces[i].length < 1e-6) {
                                continue;
                            }
                            for (int which = 1; which <= 2; ++which) {
                                const Flange::Edge& e = sheet->chainSides[i][static_cast<std::size_t>(which - 1)];
                                feet.push_back({static_cast<int>(i) + 1, 0, which, e.p, e.q, e.up});
                            }
                        }
                        for (std::size_t i = 0; i < sheet->chainArcs.size(); ++i) {
                            const Flange::Arc& arc = sheet->chainArcs[i];
                            for (int which = 1; which <= 2; ++which) {
                                const double height = which == 1 ? sheet->from : sheet->to;
                                const auto on = [&](double angle) {
                                    return sheet->frame.point({arc.centre.x + arc.sketched * std::cos(angle),
                                                               arc.centre.y + arc.sketched * std::sin(angle)}, height);
                                };
                                const std::array<double, 3> mid = sheet->frame.point(arc.centre, height);
                                const std::array<double, 3> p = on(arc.from);
                                std::array<double, 3> up{};
                                for (int c = 0; c < 3; ++c) {
                                    up[c] = (p[c] - mid[c]) / arc.sketched * arc.toThickness;
                                }
                                feet.push_back({0, static_cast<int>(i) + 1, which, p, on(arc.from + arc.sweep), up});
                            }
                        }
                    }
                    const int piece = static_cast<int>(std::lround(param(*source, kParamChainPiece, 0.0)));
                    const int arcOf = static_cast<int>(std::lround(param(*source, kParamChainArc, 0.0)));
                    const int sideOf = static_cast<int>(std::lround(param(*source, kParamChainSide, 0.0)));
                    const double t = base != nullptr ? param(*base, kParamThickness, 0.0) : 0.0;
                    const Foot* mine = nullptr;
                    for (const Foot& foot : feet) {
                        if (foot.piece == (arcOf > 0 ? 0 : piece) && foot.arc == arcOf && foot.side == sideOf) {
                            mine = &foot;
                        }
                    }
                    // A point 'along' mm from a foot's start (on an arc: along its sketched face) and
                    // the way to the thickness there.
                    const auto pointOf = [&](const Foot& foot, double along, std::array<double, 3>& up) {
                        if (foot.arc == 0) {
                            const std::array<double, 3> run{foot.q[0] - foot.p[0], foot.q[1] - foot.p[1], foot.q[2] - foot.p[2]};
                            const double length = std::sqrt(dot3(run, run));
                            up = foot.up;
                            return add3(foot.p, run, along / length);
                        }
                        const Flange::Arc& arc = sheet->chainArcs[static_cast<std::size_t>(foot.arc - 1)];
                        const double angle = arc.from + (arc.sweep > 0.0 ? 1.0 : -1.0) * along / arc.sketched;
                        const double height = foot.side == 1 ? sheet->from : sheet->to;
                        const core::Point2 radial{std::cos(angle), std::sin(angle)};
                        const std::array<double, 3> mid = sheet->frame.point(arc.centre, height);
                        const std::array<double, 3> at =
                            sheet->frame.point({arc.centre.x + radial.x * arc.sketched, arc.centre.y + radial.y * arc.sketched}, height);
                        for (int c = 0; c < 3; ++c) {
                            up[c] = (at[c] - mid[c]) / arc.sketched * arc.toThickness;
                        }
                        return at;
                    };
                    // How far along a foot a point lies, or nothing when it is not on it.
                    const auto alongOf = [&](const Foot& foot, const std::array<double, 3>& at) -> std::optional<double> {
                        const double tolerance = 1e-5;
                        if (foot.arc == 0) {
                            const std::array<double, 3> run{foot.q[0] - foot.p[0], foot.q[1] - foot.p[1], foot.q[2] - foot.p[2]};
                            const double length = std::sqrt(dot3(run, run));
                            const std::array<double, 3> d{at[0] - foot.p[0], at[1] - foot.p[1], at[2] - foot.p[2]};
                            const double s = dot3(d, run) / length;
                            const std::array<double, 3> off = add3(d, run, -s / length);
                            if (std::sqrt(dot3(off, off)) > tolerance || s < -tolerance || s > length + tolerance) {
                                return std::nullopt;
                            }
                            return s;
                        }
                        const Flange::Arc& arc = sheet->chainArcs[static_cast<std::size_t>(foot.arc - 1)];
                        const double height = foot.side == 1 ? sheet->from : sheet->to;
                        if (std::abs(sheet->frame.height(at) - height) > tolerance) {
                            return std::nullopt;
                        }
                        const core::Point2 in = sheet->frame.project(at);
                        if (std::abs(std::hypot(in.x - arc.centre.x, in.y - arc.centre.y) - arc.sketched) > tolerance) {
                            return std::nullopt;
                        }
                        const double angle = std::atan2(in.y - arc.centre.y, in.x - arc.centre.x);
                        const double turned = std::remainder((angle - arc.from) * (arc.sweep > 0.0 ? 1.0 : -1.0) - std::abs(arc.sweep) / 2.0,
                                                             2.0 * std::acos(-1.0)) + std::abs(arc.sweep) / 2.0;
                        if (turned < -tolerance / arc.sketched || turned > std::abs(arc.sweep) + tolerance / arc.sketched) {
                            return std::nullopt;
                        }
                        return turned * arc.sketched;
                    };
                    const auto lengthOf = [&](const Foot& foot) {
                        if (foot.arc == 0) {
                            const std::array<double, 3> run{foot.q[0] - foot.p[0], foot.q[1] - foot.p[1], foot.q[2] - foot.p[2]};
                            return std::sqrt(dot3(run, run));
                        }
                        const Flange::Arc& arc = sheet->chainArcs[static_cast<std::size_t>(foot.arc - 1)];
                        return std::abs(arc.sweep) * arc.sketched;
                    };
                    if (mine != nullptr) {
                        // The gaps are measured on the face the wall rises from; on an arc that is
                        // the sketched face or the one a thickness to the side of it.
                        const double side = param(*source, kParamSide, t);
                        bool up = std::abs(side - t) <= std::abs(side);
                        if (param(*source, kParamReverse, 0.0) != 0.0) {
                            up = !up;
                        }
                        double scale = 1.0;  // from the face it rises from to the sketched face
                        if (mine->arc != 0) {
                            const Flange::Arc& arc = sheet->chainArcs[static_cast<std::size_t>(mine->arc - 1)];
                            scale = arc.sketched / (arc.sketched + (up ? arc.toThickness * t : 0.0));
                        }
                        const double start = param(*source, kParamStart, 0.0) * scale;
                        const double end = param(*source, kParamEnd, 0.0) * scale;
                        std::array<double, 3> up0{}, up1{};
                        const std::array<double, 3> g0 = placement.apply(pointOf(*mine, start, up0));
                        const std::array<double, 3> g1 = placement.apply(pointOf(*mine, lengthOf(*mine) - end, up1));
                        const std::array<double, 3> tip = placement.apply(add3(pointOf(*mine, start, up0), up0, 1.0));
                        const std::array<double, 3> upMoved{tip[0] - g0[0], tip[1] - g0[1], tip[2] - g0[2]};
                        for (const Foot& there : feet) {
                            if ((there.arc == 0) != (mine->arc == 0)) {
                                continue;
                            }
                            const auto s0 = alongOf(there, g0), s1 = alongOf(there, g1);
                            if (!s0 || !s1 || std::abs(*s1 - *s0) < 1e-6) {
                                continue;
                            }
                            std::array<double, 3> upThere{};
                            pointOf(there, *s0, upThere);
                            const bool flipped = dot3(upMoved, upThere) < 0.0;
                            double scaleThere = 1.0;
                            if (there.arc != 0) {
                                const Flange::Arc& arc = sheet->chainArcs[static_cast<std::size_t>(there.arc - 1)];
                                const bool upThereToo = flipped ? !up : up;
                                scaleThere = (arc.sketched + (upThereToo ? arc.toThickness * t : 0.0)) / arc.sketched;
                            }
                            copy.params.erase(kParamChainPiece);
                            copy.params.erase(kParamChainArc);
                            if (there.arc != 0) {
                                copy.params[kParamChainArc] = there.arc;
                            } else {
                                copy.params[kParamChainPiece] = there.piece;
                            }
                            copy.params[kParamChainSide] = there.side;
                            if (*s0 > *s1) {
                                turnedRound();
                            }
                            copy.params.erase(kParamStart);
                            copy.params.erase(kParamEnd);
                            const double from = std::min(*s0, *s1) * scaleThere;
                            const double to = (lengthOf(there) - std::max(*s0, *s1)) * scaleThere;
                            if (std::abs(from) > 1e-7) {
                                copy.params[kParamStart] = from;
                            }
                            if (std::abs(to) > 1e-7) {
                                copy.params[kParamEnd] = to;
                            }
                            if (flipped) {
                                copy.params[kParamSide] = t - side;
                            }
                            found = true;
                            break;
                        }
                    }
                    if (!found) {
                        copy.params[kParamRepeatMiss] = 3.0;
                    }
                    copies.push_back(std::move(copy));
                    continue;
                }
                bool landed = false;
                const core::Point2 a{param(*source, kParamEdgeAx, 0.0), param(*source, kParamEdgeAy, 0.0)};
                const core::Point2 b{param(*source, kParamEdgeBx, 0.0), param(*source, kParamEdgeBy, 0.0)};
                for (const core::Profile& profile : plate) {
                    const auto index = core::plateEdge(profile.outer, a, b);
                    if (!index || base == nullptr) {
                        continue;
                    }
                    const core::Point2 p = profile.outer.points[*index];
                    const core::Point2 q = profile.outer.points[(*index + 1) % profile.outer.points.size()];
                    const double length = std::hypot(q.x - p.x, q.y - p.y);
                    if (length < 1e-9) {
                        break;
                    }
                    const double start = std::max(param(*source, kParamStart, 0.0), 0.0);
                    const double end = std::max(param(*source, kParamEnd, 0.0), 0.0);
                    const auto moved = [&](double along, bool& flat) {
                        const core::Point2 at{p.x + (q.x - p.x) * along / length, p.y + (q.y - p.y) * along / length};
                        const std::array<double, 3> to = placement.apply(frame.point(at));
                        flat = flat && std::abs(frame.height(to)) < 1e-6;
                        return frame.project(to);
                    };
                    bool flat = true;
                    const core::Point2 g0 = moved(start, flat), g1 = moved(length - end, flat);
                    // The plate must stay the same way up, too.
                    const std::array<double, 3> zero = placement.apply({0.0, 0.0, 0.0});
                    const std::array<double, 3> tip = placement.apply(frame.normal);
                    const double same = (tip[0] - zero[0]) * frame.normal[0] + (tip[1] - zero[1]) * frame.normal[1] +
                                        (tip[2] - zero[2]) * frame.normal[2];
                    if (!flat || same < 1.0 - 1e-9) {
                        break;
                    }
                    for (const core::Profile& target : plate) {
                        const std::vector<core::Point2>& points = target.outer.points;
                        for (std::size_t i = 0; i < points.size() && !landed; ++i) {
                            const core::Point2 tp = points[i], tq = points[(i + 1) % points.size()];
                            const double tl = std::hypot(tq.x - tp.x, tq.y - tp.y);
                            if (tl < 1e-9) {
                                continue;
                            }
                            const double dx = (tq.x - tp.x) / tl, dy = (tq.y - tp.y) / tl;
                            const auto along = [&](const core::Point2& g) { return (g.x - tp.x) * dx + (g.y - tp.y) * dy; };
                            const auto off = [&](const core::Point2& g) { return std::abs((g.x - tp.x) * dy - (g.y - tp.y) * dx); };
                            const double t0 = along(g0), t1 = along(g1);
                            const double tolerance = 1e-6;
                            if (off(g0) > tolerance || off(g1) > tolerance || std::min(t0, t1) < -tolerance ||
                                std::max(t0, t1) > tl + tolerance) {
                                continue;
                            }
                            const auto straight = core::plateEdge(target.outer, tp, tq);
                            if (!straight || *straight != i) {
                                continue;
                            }
                            // The wall must rise on the same side of the copy as of the original:
                            // outward of the plate there as here.
                            const core::Point2 out = core::plateEdgeOutward(profile.outer, *index);
                            const core::Point2 outThere = core::plateEdgeOutward(target.outer, i);
                            const std::array<double, 3> o3 = placement.apply(frame.point({out.x, out.y}));
                            const std::array<double, 3> z3 = placement.apply(frame.point({0.0, 0.0}));
                            const core::Point2 oo = frame.project(o3), zz = frame.project(z3);
                            if ((oo.x - zz.x) * outThere.x + (oo.y - zz.y) * outThere.y < 1.0 - 1e-6) {
                                continue;
                            }
                            copy.params[kParamEdgeAx] = tp.x;
                            copy.params[kParamEdgeAy] = tp.y;
                            copy.params[kParamEdgeBx] = tq.x;
                            copy.params[kParamEdgeBy] = tq.y;
                            if (t0 > t1) {
                                turnedRound();
                            }
                            const double from = std::min(t0, t1), to = tl - std::max(t0, t1);
                            copy.params.erase(kParamStart);
                            copy.params.erase(kParamEnd);
                            if (from > 1e-7) {
                                copy.params[kParamStart] = from;
                            }
                            if (to > 1e-7) {
                                copy.params[kParamEnd] = to;
                            }
                            landed = true;
                        }
                    }
                    break;
                }
                if (!landed) {
                    copy.params[kParamRepeatMiss] = 1.0;
                }
                copies.push_back(std::move(copy));
            }
        }
        wroteAny = wroteAny || !copies.empty();
        std::size_t at = *whole.indexOf(patternId) + 1;
        for (core::Feature& copy : copies) {
            if (copy.type != core::FeatureType::Sketch) {
                written[patternId].push_back(copy.id);
            }
            whole.insertFeature(at++, std::move(copy), true);
        }
    }
    if (!wroteAny) {
        return std::nullopt;
    }
    return whole;
}

// A flat part of a bent plate to unfold its body from, so that the flat sheet lies where the
// plate was drawn: a point of the plate's upper face there and the normal out of it, as the
// bends have carried them, and how they were carried.
struct PlateStart {
    std::array<std::array<double, 3>, 2> at{};
    core::Transform carried;
};
std::optional<PlateStart> plateStart(const Flange& flange) {
    if (flange.section || flange.plate.empty() || flange.plate.front().outer.isCircle ||
        flange.plate.front().outer.points.size() < 3) {
        return std::nullopt;
    }
    const std::vector<core::Point2>& outline = flange.plate.front().outer.points;
    double left = outline.front().x, right = left, low = outline.front().y, high = low;
    for (const core::Point2& p : outline) {
        left = std::min(left, p.x);
        right = std::max(right, p.x);
        low = std::min(low, p.y);
        high = std::max(high, p.y);
    }
    const auto inside = [&](const core::Point2& p) {
        bool in = false;
        for (std::size_t i = 0, j = outline.size() - 1; i < outline.size(); j = i++) {
            if ((outline[i].y > p.y) != (outline[j].y > p.y) &&
                p.x < (outline[j].x - outline[i].x) * (p.y - outline[i].y) / (outline[j].y - outline[i].y) +
                          outline[i].x) {
                in = !in;
            }
        }
        return in;
    };
    // The point that lies farthest from every bend, among those of a grid over the plate.
    std::optional<core::Point2> best;
    double clear = 0.0;
    const int steps = 24;
    for (int i = 0; i < steps; ++i) {
        for (int j = 0; j < steps; ++j) {
            const core::Point2 p{left + (right - left) * (i + 0.5) / steps, low + (high - low) * (j + 0.5) / steps};
            if (!inside(p)) {
                continue;
            }
            double room = std::hypot(right - left, high - low);
            for (const Flange::Bend& bend : flange.bends) {
                const double across = (p.x - bend.at.x) * bend.towards.x + (p.y - bend.at.y) * bend.towards.y;
                room = std::min(room, std::abs(across) - bend.half);
            }
            if (room > clear + 1e-9) {
                clear = room;
                best = p;
            }
        }
    }
    const auto carried = best ? carriedBy(flange, *best, flange.bends.size()) : std::nullopt;
    if (!carried) {
        return std::nullopt;
    }
    PlateStart start;
    start.carried = *carried;
    const std::array<double, 3> on = add3(flange.frame.point(*best), flange.frame.normal, flange.to);
    const std::array<double, 3> above = add3(on, flange.frame.normal, 1.0);
    start.at[0] = carried->apply(on);
    const std::array<double, 3> tip = carried->apply(above);
    start.at[1] = {tip[0] - start.at[0][0], tip[1] - start.at[0][1], tip[2] - start.at[0][2]};
    return start;
}

// The frame of a body's unfolding, moved so that the sheet lies where its plate was drawn: the
// piece under the mark goes back to where it lay in the flat plate, and the rest with it.
void layWherePlateWas(SheetUnfold& unfolded, const PlateStart& start) {
    if (!unfolded.marked) {
        return;
    }
    const core::Transform back = start.carried.inverse() * unfolded.marked->inverse();
    if (alike(back, core::Transform{})) {
        return;
    }
    const core::SketchFrame& lies = unfolded.frame;
    const std::array<double, 3> origin = back.apply(lies.origin);
    const std::array<double, 3> alongX = back.apply(add3(lies.origin, lies.x, 1.0));
    const std::array<double, 3> alongY = back.apply(add3(lies.origin, lies.y, 1.0));
    if (const auto moved = core::makeFrame(origin, {alongX[0] - origin[0], alongX[1] - origin[1], alongX[2] - origin[2]},
                                           {alongY[0] - origin[0], alongY[1] - origin[1], alongY[2] - origin[2]})) {
        unfolded.frame = *moved;
    }
}

}  // namespace

std::optional<Shape> flatOfBody(Kernel& kernel, const Shape& bent, double kFactor, bool& partial,
                                const PlateStart* start = nullptr);
Shape cutMadeFlat(Kernel& kernel, const core::Document& document, const core::Feature& feature, const Flange& flange,
                  const Shape& body, int& lost, const core::Transform* copy = nullptr);
Shape bentForUnfolding(Kernel& kernel, const core::Document& document, core::FeatureId before, const Shape& asBuilt);

// How far each thread really runs in the body, from its start: the material between its two
// diameters over its length, divided by the area of that ring. Threads that run in nothing go.
std::vector<BuildResult::ThreadMark> measuredThreads(Kernel& kernel, const Shape& body,
                                                     std::vector<BuildResult::ThreadMark> marks) {
    std::vector<BuildResult::ThreadMark> kept;
    if (body.isNull()) {
        return kept;
    }
    const double whole = kernel.volume(body);
    constexpr double kTurn = 2.0 * 3.14159265358979323846;
    for (BuildResult::ThreadMark mark : marks) {
        const double r = std::min(mark.major, mark.minor) / 2.0, R = std::max(mark.major, mark.minor) / 2.0;
        if (R - r < 1e-6 || mark.length <= 0.0) {
            continue;
        }
        // How long the ring of material runs from the start along 'axis'; -1 when unknown.
        const auto runs = [&](const std::array<double, 3>& axis) {
            core::SketchFrame standing;
            standing.origin = mark.origin;
            standing.y = axis;
            const std::array<double, 3> other = std::abs(axis[0]) < 0.9 ? std::array<double, 3>{1, 0, 0}
                                                                         : std::array<double, 3>{0, 1, 0};
            std::array<double, 3> x{other[1] * axis[2] - other[2] * axis[1], other[2] * axis[0] - other[0] * axis[2],
                                    other[0] * axis[1] - other[1] * axis[0]};
            const double xl = std::sqrt(x[0] * x[0] + x[1] * x[1] + x[2] * x[2]);
            for (double& c : x) {
                c /= xl;
            }
            standing.x = x;
            standing.normal = {x[1] * axis[2] - x[2] * axis[1], x[2] * axis[0] - x[0] * axis[2], x[0] * axis[1] - x[1] * axis[0]};
            core::Profile ring;
            ring.outer.points = {{r, 0.0}, {R, 0.0}, {R, mark.length}, {r, mark.length}};
            const Shape tube = kernel.revolve({ring}, standing, {0.0, 0.0}, {0.0, 1.0}, 0.0, kTurn);
            const Shape rest = tube.isNull() ? Shape{} : kernel.cut(body, tube);
            if (rest.isNull()) {
                return -1.0;
            }
            return std::min(mark.length, (whole - kernel.volume(rest)) / (kTurn / 2.0 * (R * R - r * r)));
        };
        double length = runs(mark.axis);
        if (mark.through) {
            // A through hole's thread may run either way from where it was drawn.
            const std::array<double, 3> back{-mark.axis[0], -mark.axis[1], -mark.axis[2]};
            const double other = runs(back);
            if (other > length) {
                length = other;
                mark.axis = back;
            }
        }
        if (length < 0.0) {
            kept.push_back(mark);
        } else if (length > 0.05 * R) {
            mark.length = length;
            kept.push_back(mark);
        }
    }
    return kept;
}

BuildResult buildModel(Kernel& kernel, const core::Document& document, core::FeatureId stopBefore,
                       BuildCache* cache, const BuildOptions& options) {
    if (const auto whole = withRepeatedWalls(document)) {
        return buildModel(kernel, *whole, stopBefore, cache, options);
    }
    if (options.cosmeticThreads) {
        cache = nullptr;  // its steps have the threads cut
    }
    BuildState state;
    BuildResult& result = state.result;
    using Tool = BuildTool;
    std::map<core::FeatureId, std::vector<Tool>>& tools = state.tools;
    // The sheet the last base flange made, for a flat pattern after it.
    std::optional<Flange>& flange = state.flange;

    // The state after the first 'count' features of the cache, taken back.
    std::vector<BuildCache::Steps::Step>* steps = cache != nullptr ? &cache->steps->list : nullptr;
    const auto restore = [&](std::size_t count) {
        if (count == 0) {
            return;
        }
        const BuildCache::Steps::Step& step = (*steps)[count - 1];
        state = step.state;
        if (state.flange) {
            // The flange names its feature in the document of the build that made it.
            state.flange->feature = document.find(step.flangeFeature);
            if (state.flange->feature == nullptr) {
                state.flange.reset();
            }
        }
    };
    bool replaying = steps != nullptr;  // the features so far are those of the cache
    std::size_t position = 0;           // of the feature in the document

    // A sketch as the build sees it: brought up to date when it is tied to the body.
    const auto sketchOf = [&](const core::Feature& owner) -> const core::Sketch& {
        const auto moved = result.sketches.find(owner.id);
        return moved != result.sketches.end() ? moved->second : *owner.sketch;
    };

    bool hasFlatPattern = false;
    for (const core::Feature& feature : document.features()) {
        hasFlatPattern = hasFlatPattern || feature.type == core::FeatureType::FlatPattern;
    }
    for (const core::Feature& feature : document.features()) {
        if (stopBefore != 0 && feature.id == stopBefore) {
            break;
        }
        const std::size_t index = position++;
        const bool active = document.isActive(feature.id);
        const long long stamp = feature.type == core::FeatureType::Import ? fileStamp(feature.path) : 0;
        if (replaying) {
            if (index < steps->size() && (*steps)[index].active == active && (*steps)[index].stamp == stamp &&
                (*steps)[index].feature == feature) {
                continue;  // as it was: its state is in the cache
            }
            // The first feature that differs: from here on everything is built.
            replaying = false;
            restore(index);
            steps->resize(index);
        }
        // Keeps the state after this feature, however the feature ends.
        struct Keep {
            std::vector<BuildCache::Steps::Step>* steps;
            const core::Feature& feature;
            bool active;
            long long stamp;
            const BuildState& state;
            ~Keep() {
                if (steps != nullptr) {
                    steps->push_back({feature, active, stamp, state,
                                      state.flange && state.flange->feature != nullptr ? state.flange->feature->id : 0});
                }
            }
        } keep{steps, feature, active, stamp, state};
        if (!active) {
            continue;
        }
        const auto fail = [&](const std::string& reason) {
            result.errors.push_back(feature.name + ": " + reason);
        };
        if (feature.type == core::FeatureType::FlatPattern) {
            state.flatShown = true;
        } else if (!state.flatShown && param(feature, core::kParamOnFlat, 0.0) != 0.0) {
            // A cut made on the flat sheet is made in the bent part too, where its place in the
            // sheet stands once bent.
            const bool repeatsCuts = feature.type == core::FeatureType::LinearPattern ||
                                     feature.type == core::FeatureType::CircularPattern ||
                                     feature.type == core::FeatureType::Mirror;
            if ((feature.type == core::FeatureType::Cut || repeatsCuts) && state.flange && kernel.isExact() &&
                !result.shape.isNull()) {
                int lost = 0;
                const Shape less = cutMadeFlat(kernel, document, feature, *state.flange, result.shape, lost);
                if (less.isNull()) {
                    fail("the kernel could not make this cut of the flat sheet in the bent part");
                } else {
                    result.shape = less;
                    if (lost > 0) {
                        fail(std::to_string(lost) + " outline(s) drawn on the flat sheet could not be made in the bent "
                             "part: they are cut in the flat pattern only");
                    }
                }
                continue;
            }
            // Anything else made on the flat sheet: not there while the sheet is bent.
            if (!hasFlatPattern && feature.type != core::FeatureType::Sketch) {
                fail("it was made on the flat sheet, and the flat pattern is no longer in the tree");
            }
            continue;
        }

        if (feature.type == core::FeatureType::Sketch) {
            // A sketch drawn on the body, or dimensioned from it, goes where
            // the body has gone since.
            if (feature.sketch && !result.shape.isNull() && followsModel(*feature.sketch)) {
                core::Sketch sketch = *feature.sketch;
                std::string error;
                if (followModel(kernel.tessellate(result.shape), sketch, &error)) {
                    result.sketches[feature.id] = std::move(sketch);
                }
                if (!error.empty()) {
                    fail(error);
                }
            }
            continue;
        }
        const char* noKernel = "this build has no solid modelling kernel";

        if (feature.type == core::FeatureType::Import) {
            const std::size_t dot = feature.path.find_last_of('.');
            const char first = dot != std::string::npos && dot + 1 < feature.path.size()
                                   ? feature.path[dot + 1] : ' ';
            const bool brep = first == 'b' || first == 'B';  // .brep, .brp
            const Shape imported = brep ? kernel.importBrep(feature.path)
                                        : kernel.importStep(feature.path);
            if (imported.isNull()) {
                fail((kernel.isExact() ? "the imported file could not be read: "
                                       : "importing geometry needs Open CASCADE: ") + feature.path);
            } else if (result.shape.isNull()) {
                result.shape = imported;
            } else {
                const Shape united = kernel.fuse(result.shape, imported);
                if (united.isNull()) {
                    fail("could not be united with the body");
                } else {
                    result.shape = united;
                }
            }
            continue;
        }

        if (feature.type == core::FeatureType::Gear) {
            std::string why;
            const Shape gear = gearSolid(kernel, core::gear::specOf(feature.params), &why);
            if (gear.isNull()) {
                fail(why);
            } else if (result.shape.isNull()) {
                result.shape = gear;
            } else {
                const Shape united = kernel.fuse(result.shape, gear);
                if (united.isNull()) {
                    fail("could not be united with the body");
                } else {
                    result.shape = united;
                }
            }
            continue;
        }

        if (feature.type == core::FeatureType::Fillet ||
            feature.type == core::FeatureType::Chamfer) {
            const bool isFillet = feature.type == core::FeatureType::Fillet;
            const char* key = isFillet ? kParamRadius : kParamDistance;
            const double size = param(feature, key, 0.0);
            if (size <= 0.0) {
                fail(std::string("needs a positive '") + key + "'");
            } else if (result.shape.isNull()) {
                fail("there is no body yet");
            } else {
                const Shape blended = isFillet ? kernel.fillet(result.shape, feature.edges, size)
                                               : kernel.chamfer(result.shape, feature.edges, size);
                if (blended.isNull()) {
                    fail(kernel.isExact() ? "the kernel could not build it on these edges; try a "
                                            "smaller size or fewer edges"
                                          : noKernel);
                } else {
                    result.shape = blended;
                }
            }
            continue;
        }

        if (feature.type == core::FeatureType::Sweep || feature.type == core::FeatureType::Loft) {
            const bool isSweep = feature.type == core::FeatureType::Sweep;
            const bool removes = param(feature, kParamRevolveCut, 0.0) != 0.0;
            const std::vector<core::FeatureId> used = sketchesOf(feature);
            if (used.size() < 2) {
                fail(isSweep ? "needs a profile sketch and a path sketch" : "needs at least two sketches");
                continue;
            }
            std::vector<const core::Sketch*> sketches;
            for (const core::FeatureId sketchId : used) {
                const core::Feature* sketchFeature = document.find(sketchId);
                if (sketchFeature == nullptr || !sketchFeature->sketch) {
                    fail("one of its sketches no longer exists");
                } else if (!document.isActive(sketchId)) {
                    fail("one of its sketches is suppressed or rolled back");
                } else {
                    sketches.push_back(&sketchOf(*sketchFeature));
                }
            }
            if (sketches.size() != used.size()) {
                continue;
            }
            if (removes && result.shape.isNull()) {
                fail("there is no body to cut");
                continue;
            }
            Shape solid;
            if (isSweep) {
                const std::vector<core::Profile> profiles = core::findProfiles(*sketches[0]);
                if (profiles.empty()) {
                    fail("the profile sketch has no closed profile");
                    continue;
                }
                const core::SketchFrame plane = core::frameOf(*sketches[0]);
                const core::SketchFrame pathPlane = core::frameOf(*sketches[1]);
                // The path starts at its end that is nearer to the profile.
                core::Point2 middle{0.0, 0.0};
                const std::vector<core::Point2> around = core::outline(profiles.front().outer);
                for (const core::Point2& p : around) {
                    middle.x += p.x / static_cast<double>(around.size());
                    middle.y += p.y / static_cast<double>(around.size());
                }
                const std::optional<core::Path> path =
                    core::findPath(*sketches[1], pathPlane.project(plane.point(middle)));
                if (!path) {
                    fail("the path sketch must be one chain of lines and arcs");
                    continue;
                }
                solid = kernel.sweep(profiles, plane, *path, pathPlane);
            } else {
                std::vector<core::Loop> sections;
                std::vector<core::SketchFrame> frames;
                for (const core::Sketch* sketch : sketches) {
                    const std::vector<core::Profile> profiles = core::findProfiles(*sketch);
                    if (profiles.empty()) {
                        break;
                    }
                    sections.push_back(profiles.front().outer);
                    frames.push_back(core::frameOf(*sketch));
                }
                if (sections.size() != sketches.size()) {
                    fail("every sketch of a loft needs a closed profile");
                    continue;
                }
                solid = kernel.loft(sections, frames, param(feature, kParamRuled, 0.0) != 0.0);
            }
            if (solid.isNull()) {
                fail(!kernel.isExact() ? noKernel
                     : isSweep     ? "the kernel could not sweep the profile along the path"
                                   : "the kernel could not join the sections");
                continue;
            }
            tools[feature.id].push_back({solid, removes});
            if (result.shape.isNull()) {
                result.shape = solid;
                continue;
            }
            const Shape combined = removes ? kernel.cut(result.shape, solid)
                                           : kernel.fuse(result.shape, solid);
            if (combined.isNull()) {
                fail(removes ? "could not be cut from the body" : "could not be united with the body");
            } else {
                result.shape = combined;
            }
            continue;
        }

        if (feature.type == core::FeatureType::Thread) {
            const double diameter = param(feature, kParamDiameter, 0.0);
            const double pitch = param(feature, kParamPitch, 0.0);
            const double length = param(feature, kParamDepth, 0.0);
            const std::vector<core::FeatureId> placed = sketchesOf(feature);
            const core::Feature* sketchFeature = placed.empty() ? nullptr : document.find(placed.front());
            if (diameter <= 0.0 || pitch <= 0.0 || length <= 0.0) {
                fail("needs a positive 'diameter', 'pitch' and 'depth'");
            } else if (sketchFeature == nullptr || !sketchFeature->sketch) {
                fail("its sketch no longer exists");
            } else if (!document.isActive(sketchFeature->id)) {
                fail("its sketch is suppressed or rolled back");
            } else if (result.shape.isNull()) {
                fail("there is no body to cut the thread in");
            } else {
                const core::Sketch& sketch = sketchOf(*sketchFeature);
                const core::SketchFrame plane = core::frameOf(sketch);
                const double into = (sketch.flipped ? 1.0 : -1.0) *
                                    (param(feature, kParamFlip, 0.0) != 0.0 ? -1.0 : 1.0);
                const std::array<double, 3> axis = {into * plane.normal[0], into * plane.normal[1],
                                                    into * plane.normal[2]};
                if (sketch.circles.empty()) {
                    fail("the sketch has no circle to mark the axis of the thread");
                }
                const bool inside = param(feature, kParamInternal, 0.0) != 0.0;
                if (options.cosmeticThreads) {
                    for (const core::SketchCircle& circle : sketch.circles) {
                        BuildResult::ThreadMark mark;
                        mark.origin = plane.point(circle.center);
                        mark.axis = axis;
                        mark.major = diameter;
                        mark.minor = diameter - (inside ? 1.0825 : 1.2269) * pitch;
                        mark.length = length;
                        mark.internal = inside;
                        mark.through = inside;
                        result.threads.push_back(mark);
                    }
                    continue;
                }
                for (const core::SketchCircle& circle : sketch.circles) {
                    std::vector<Shape> grooves;
                    const Shape cut = threadGroove(kernel, plane.point(circle.center), axis, plane.x, diameter,
                                                   pitch, length, param(feature, kParamInternal, 0.0) != 0.0,
                                                   result.shape, &grooves);
                    if (cut.isNull()) {
                        fail(kernel.isExact() ? "the kernel could not cut the thread" : noKernel);
                        break;
                    }
                    for (const Shape& groove : grooves) {
                        tools[feature.id].push_back({groove, true});
                    }
                    result.shape = cut;
                }
            }
            continue;
        }

        if (feature.type == core::FeatureType::Hole) {
            std::string error;
            const std::vector<core::Point2> section = holeSection(feature, error, kernel.extent(result.shape));
            const std::vector<core::FeatureId> placed = sketchesOf(feature);
            if (section.empty()) {
                fail(error);
                continue;
            }
            if (placed.empty()) {
                fail("has no sketch");
                continue;
            }
            if (result.shape.isNull()) {
                fail("there is no body to drill");
                continue;
            }
            core::Profile profile;
            profile.outer.points = section;
            // A tapped hole is drilled to the size of the tap drill and the
            // thread is then cut as a helix. Where the kernel cannot, the
            // section above, with its ring-shaped teeth, stands in.
            const double pitch = param(feature, kParamPitch, 0.0);
            const double nominal = param(feature, kParamDiameter, 0.0);
            core::Profile bore;
            if (pitch > 0.0) {
                core::Feature plain = feature;
                plain.params.erase(kParamPitch);
                plain.params[kParamDiameter] = nominal - 2.0 * 0.5413 * pitch;
                std::string unused;
                bore.outer.points = holeSection(plain, unused);
            }
            const bool tapped = pitch > 0.0 && !bore.outer.points.empty() && kernel.isExact();
            const bool cosmetic = tapped && options.cosmeticThreads;
            for (const core::FeatureId sketchId : placed) {
                const core::Feature* sketchFeature = document.find(sketchId);
                if (sketchFeature == nullptr || !sketchFeature->sketch) {
                    fail("its sketch no longer exists");
                    continue;
                }
                if (!document.isActive(sketchId)) {
                    fail("its sketch is suppressed or rolled back");
                    continue;
                }
                const core::Sketch& sketch = sketchOf(*sketchFeature);
                if (sketch.circles.empty()) {
                    fail("the sketch has no circle to mark where to drill");
                    continue;
                }
                const core::SketchFrame plane = core::frameOf(sketch);
                // Into the body: against the way the sketched face looks.
                const bool flip = param(feature, kParamFlip, 0.0) != 0.0;
                const double into = (sketch.flipped ? 1.0 : -1.0) * (flip ? -1.0 : 1.0);
                const auto drill = [&](const core::SketchCircle& circle, double direction, bool plainBore = false) {
                    // A frame that stands on the sketch plane at the centre of
                    // the circle: its y runs out of the body, so the section's
                    // depth, which is negative, goes in.
                    core::SketchFrame standing;
                    standing.origin = plane.point(circle.center);
                    standing.x = plane.x;
                    for (std::size_t i = 0; i < 3; ++i) {
                        standing.y[i] = -direction * plane.normal[i];
                    }
                    standing.normal = {standing.x[1] * standing.y[2] - standing.x[2] * standing.y[1],
                                       standing.x[2] * standing.y[0] - standing.x[0] * standing.y[2],
                                       standing.x[0] * standing.y[1] - standing.x[1] * standing.y[0]};
                    return kernel.revolve({plainBore ? bore : profile}, standing, {0.0, 0.0}, {0.0, 1.0}, 0.0,
                                          2.0 * 3.14159265358979323846);
                };
                for (const core::SketchCircle& circle : sketch.circles) {
                    Shape tool = drill(circle, into, tapped);
                    if (tool.isNull()) {
                        fail(kernel.isExact() ? "the kernel could not make the hole" : noKernel);
                        break;
                    }
                    double way = into;
                    Shape remaining = kernel.cut(result.shape, tool);
                    if (remaining.isNull()) {
                        fail("could not be cut from the body");
                        break;
                    }
                    // A sketch on a base plane does not say on which side the
                    // body lies. If nothing was removed, drill the other way.
                    const double before = kernel.volume(result.shape);
                    if (!flip && std::abs(kernel.volume(remaining) - before) <= before * 1e-9) {
                        const Shape otherTool = drill(circle, -into, tapped);
                        const Shape other = otherTool.isNull() ? Shape() : kernel.cut(result.shape, otherTool);
                        if (!other.isNull()) {
                            remaining = other;
                            tool = otherTool;
                            way = -into;
                        }
                    }
                    if (cosmetic) {
                        const bool through = param(feature, kParamThrough, 0.0) != 0.0;
                        BuildResult::ThreadMark mark;
                        mark.origin = plane.point(circle.center);
                        mark.axis = {way * plane.normal[0], way * plane.normal[1], way * plane.normal[2]};
                        mark.major = nominal;
                        mark.minor = nominal - 1.0825 * pitch;
                        mark.length = through ? std::max(kernel.extent(result.shape), pitch) * 2.0
                                              : param(feature, kParamDepth, 0.0) - 0.6 * pitch;
                        mark.internal = true;
                        mark.through = through;
                        result.threads.push_back(mark);
                    } else if (tapped) {
                        const bool through = param(feature, kParamThrough, 0.0) != 0.0;
                        const double length = through ? std::min(std::max(kernel.extent(result.shape), pitch), 400.0 * pitch)
                                                      : param(feature, kParamDepth, 0.0) - 0.6 * pitch;  // clear of the bottom
                        const std::array<double, 3> axis = {way * plane.normal[0], way * plane.normal[1],
                                                            way * plane.normal[2]};
                        std::vector<Shape> grooves;
                        const Shape threaded = threadGroove(kernel, plane.point(circle.center), axis, plane.x,
                                                            nominal, pitch, length, true, remaining, &grooves);
                        if (!threaded.isNull()) {
                            tools[feature.id].push_back({tool, true});
                            for (const Shape& groove : grooves) {
                                tools[feature.id].push_back({groove, true});
                            }
                            result.shape = threaded;
                            continue;
                        }
                        // Rings instead of a helix.
                        const Shape ringed = drill(circle, way);
                        const Shape instead = ringed.isNull() ? Shape{} : kernel.cut(result.shape, ringed);
                        if (!instead.isNull()) {
                            tool = ringed;
                            remaining = instead;
                        }
                    }
                    tools[feature.id].push_back({tool, true});
                    result.shape = remaining;
                }
            }
            continue;
        }

        if (feature.type == core::FeatureType::Draft) {
            const double degrees = param(feature, kParamAngle, 0.0);
            const int neutral = static_cast<int>(std::lround(param(feature, kParamNeutral, -1.0)));
            if (std::abs(degrees) < 1e-9 || std::abs(degrees) > 80.0) {
                fail("the angle must be between 0 and 80 degrees, either way");
            } else if (neutral < 0) {
                fail("needs a flat face to start from");
            } else if (result.shape.isNull()) {
                fail("there is no body yet");
            } else {
                const Shape tilted = kernel.draft(result.shape, feature.faces, neutral,
                                                  degrees * 3.14159265358979323846 / 180.0);
                if (tilted.isNull()) {
                    fail(kernel.isExact() ? "the kernel could not tilt the faces; the face to start "
                                            "from must be flat and the others must stand on it"
                                          : noKernel);
                } else {
                    result.shape = tilted;
                }
            }
            continue;
        }

        if (feature.type == core::FeatureType::BaseFlange) {
            const std::vector<core::FeatureId> used = sketchesOf(feature);
            const core::Feature* sketchFeature = used.empty() ? nullptr : document.find(used.front());
            core::SheetParams sheet;
            sheet.thickness = param(feature, kParamThickness, 0.0);
            sheet.radius = param(feature, kParamRadius, sheet.thickness);
            sheet.kFactor = param(feature, kParamKFactor, 0.44);
            sheet.flip = param(feature, kParamFlip, 0.0) != 0.0;
            if (sheet.thickness <= 0.0) {
                fail("needs a positive 'thickness'");
                continue;
            }
            if (sheet.kFactor < 0.0 || sheet.kFactor > 1.0) {
                fail("the K-factor must be between 0 and 1");
                continue;
            }
            if (sketchFeature == nullptr || !sketchFeature->sketch) {
                fail("its sketch no longer exists");
                continue;
            }
            if (!document.isActive(sketchFeature->id)) {
                fail("its sketch is suppressed or rolled back");
                continue;
            }
            const core::Sketch& sketch = sketchOf(*sketchFeature);
            const core::SketchFrame frame = core::frameOf(sketch);
            const double outward = sketch.flipped ? -1.0 : 1.0;
            Flange made;
            made.frame = frame;
            made.feature = &feature;
            std::vector<core::Profile> profiles = core::findProfiles(sketch);
            if (!profiles.empty()) {
                // A plate: the sketch is its outline.
                made.plate = profiles;
                made.flat = profiles;
                plateHeights(feature, sketch, made);
            } else {
                const auto path = core::findPath(sketch);
                if (!path) {
                    fail("the sketch needs either a closed outline of a plate or one open chain "
                         "of lines: the sheet seen from its edge");
                    continue;
                }
                std::string reason;
                const auto section = core::sheetSection(*path, sheet, &reason);
                if (!section) {
                    fail(reason);
                    continue;
                }
                const double depth = param(feature, kParamDepth, 0.0);
                if (depth <= 0.0) {
                    fail("the depth must be greater than zero");
                    continue;
                }
                made.from = outward > 0.0 ? 0.0 : -depth;
                if (param(feature, kParamSymmetric, 0.0) != 0.0) {
                    made.from = -depth / 2.0;
                }
                made.to = made.from + depth;
                made.section = section;
                sectionEnds(made);
                core::Profile profile;
                profile.outer = section->outline;
                profiles = {profile};
            }
            const Shape solid = kernel.extrude(profiles, frame, made.from, made.to);
            if (solid.isNull()) {
                fail(kernel.isExact() ? "the kernel could not make the sheet" : noKernel);
                continue;
            }
            made.thickness = sheet.thickness;
            flange = made;
            tools[feature.id].push_back({solid, false});
            if (result.shape.isNull()) {
                result.shape = solid;
            } else {
                const Shape united = kernel.fuse(result.shape, solid);
                if (united.isNull()) {
                    fail("could not be united with the body");
                } else {
                    result.shape = united;
                }
            }
            continue;
        }

        if (feature.type == core::FeatureType::EdgeFlange) {
            if (!flange || (!flange->section && flange->plate.empty())) {
                fail("needs a sheet made by a base flange before it");
                continue;
            }
            std::string reason;
            flange->openingsBefore = [&, flange](core::FeatureId before) {
                int unplaced = 0;
                return cutsOnFlat(document, *flange, before, sketchOf, unplaced);
            };
            const auto wall = addWall(*flange, feature, reason, nullptr);
            flange->openingsBefore = nullptr;
            if (!wall) {
                fail(reason);
                continue;
            }
            core::Profile profile;
            profile.outer = wall->outline;
            Shape solid = wall->turn ? kernel.revolve({profile}, wall->frame, wall->turn->axisPoint, wall->turn->axisDirection,
                                                      wall->turn->from, wall->turn->to)
                                     : kernel.extrude({profile}, wall->frame, 0.0, wall->length);
            for (const auto& [seen, cut] : wall->trims) {
                core::Profile corner;
                corner.outer = cut;
                const Shape tool = kernel.extrude({corner}, seen, -wall->reach, wall->reach);
                solid = solid.isNull() || tool.isNull() ? Shape{} : kernel.cut(solid, tool);
            }
            if (solid.isNull()) {
                fail(kernel.isExact() ? "the kernel could not make the wall" : noKernel);
                continue;
            }
            if (wall->notch && !result.shape.isNull()) {
                core::Profile strip;
                strip.outer = wall->notch->outline;
                const Shape tool = kernel.extrude({strip}, wall->notch->frame, wall->notch->low, wall->notch->high);
                const Shape cut = tool.isNull() ? Shape{} : kernel.cut(result.shape, tool);
                if (cut.isNull()) {
                    fail(kernel.isExact() ? "the kernel could not cut the plate back for the wall" : noKernel);
                    continue;
                }
                result.shape = cut;
            }
            const Shape united = result.shape.isNull() ? Shape{} : kernel.fuse(result.shape, solid);
            if (united.isNull()) {
                fail("could not be united with the plate");
                continue;
            }
            // Sheet that takes up less room together than apart lies in itself somewhere.
            const double apart = kernel.volume(result.shape) + kernel.volume(solid);
            if (kernel.isExact() && kernel.volume(united) < apart - std::max(apart * 1e-8, 1e-3)) {
                fail(wall->crowded
                         ? "the wall meets the wall on the next side in an inner corner of the plate: it is made, but "
                           "the part cannot be cut from one sheet like this. Give one of the two a gap at that "
                           "corner as long as the other is high"
                         : "the wall runs into the sheet: it is made, but the part cannot be bent like this");
            }
            result.shape = united;
            tools[feature.id].push_back({solid, false});
            for (const double at : wall->gussetsAt) {
                core::Profile rib;
                rib.outer = wall->gusset;
                const Shape pressed = kernel.extrude({rib}, wall->frame, at, at + wall->gussetWidth);
                const Shape with = pressed.isNull() ? Shape{} : kernel.fuse(result.shape, pressed);
                if (with.isNull()) {
                    fail(kernel.isExact() ? "the kernel could not make a gusset" : noKernel);
                    break;
                }
                result.shape = with;
                if (!wall->gussetDent.points.empty()) {
                    core::Profile dent;
                    dent.outer = wall->gussetDent;
                    const double inset = wall->gussetInset;
                    const Shape behind = kernel.extrude({dent}, wall->frame, at + inset, at + wall->gussetWidth - inset);
                    const Shape hollow = behind.isNull() ? Shape{} : kernel.cut(result.shape, behind);
                    // Left solid where it cannot be hollowed, or where that would part the sheet.
                    if (!hollow.isNull() && kernel.volume(hollow) > 1e-9 &&
                        std::abs(kernel.properties(hollow).volume - kernel.volume(hollow)) < 1e-6) {
                        result.shape = hollow;
                    }
                }
            }
            continue;
        }

        if (feature.type == core::FeatureType::Form) {
            const std::vector<core::FeatureId> used = sketchesOf(feature);
            const core::Feature* sketchFeature = used.empty() ? nullptr : document.find(used.front());
            const double depth = param(feature, kParamDepth, 0.0);
            const double thickness = flange ? flange->thickness : param(feature, kParamThickness, 0.0);
            if (sketchFeature == nullptr || !sketchFeature->sketch) {
                fail("its sketch no longer exists");
                continue;
            }
            if (depth <= 0.0 || thickness <= 0.0) {
                fail(depth <= 0.0 ? "needs a positive 'depth'" : "needs a base flange before it, or the sheet's 'thickness'");
                continue;
            }
            if (result.shape.isNull() || !kernel.isExact()) {
                fail(kernel.isExact() ? "there is no sheet to press it into" : noKernel);
                continue;
            }
            const core::Sketch& drawn = sketchOf(*sketchFeature);
            const core::SketchFrame frame = core::frameOf(drawn);
            const std::vector<core::Profile> profiles = core::findProfiles(drawn);
            if (profiles.empty()) {
                fail("its sketch needs a closed outline");
                continue;
            }
            bool done = true;
            std::string why;
            const double sheetBefore = kernel.volume(result.shape);
            for (const core::Profile& profile : profiles) {
                core::Profile inner;
                inner.outer = profile.outer;
                // A point inside the outline, to see on which side of the sketched face the sheet is.
                const std::vector<core::Point2> around = core::outline(inner.outer);
                std::optional<core::Point2> inside;
                const auto tryPoint = [&](const core::Point2& p) {
                    if (!inside && core::insideProfile(inner, p) && core::boundaryDistance(inner, p) > 1e-4) {
                        inside = p;
                    }
                };
                core::Point2 middle{0.0, 0.0};
                for (const core::Point2& p : around) {
                    middle.x += p.x / static_cast<double>(around.size());
                    middle.y += p.y / static_cast<double>(around.size());
                }
                tryPoint(middle);
                for (std::size_t i = 0; i < around.size() && !inside; ++i) {
                    const core::Point2& a = around[i];
                    const core::Point2& b = around[(i + 1) % around.size()];
                    const core::Point2& c = around[(i + 2) % around.size()];
                    tryPoint({(a.x + b.x + c.x) / 3.0, (a.y + b.y + c.y) / 3.0});
                }
                double side = 0.0;
                if (inside) {
                    if (!kernel.pieceAt(result.shape, frame.point(*inside, thickness / 2.0)).isNull()) {
                        side = 1.0;
                    } else if (!kernel.pieceAt(result.shape, frame.point(*inside, -thickness / 2.0)).isNull()) {
                        side = -1.0;
                    }
                }
                if (side == 0.0) {
                    done = false;
                    why = "its sketch must lie on a flat face of the sheet";
                    break;
                }
                // The whole outline has to lie on the sheet: a tool pressed over the edge would
                // tear the edge and leave a shape nobody drew.
                bool over = false;
                for (std::size_t i = 0; i < around.size() && !over; ++i) {
                    const core::Point2& p = around[i];
                    const core::Point2& next = around[(i + 1) % around.size()];
                    for (const core::Point2& at : {p, core::Point2{(p.x + next.x) / 2.0, (p.y + next.y) / 2.0}}) {
                        // Just inside the outline, so an outline that ends exactly on the edge passes.
                        const double away = std::hypot(inside->x - at.x, inside->y - at.y);
                        const double step = away > 1e-9 ? std::min(0.01, away / 2.0) / away : 0.0;
                        const core::Point2 nudged{at.x + (inside->x - at.x) * step, at.y + (inside->y - at.y) * step};
                        if (kernel.pieceAt(result.shape, frame.point(nudged, side * thickness / 2.0)).isNull()) {
                            over = true;
                            break;
                        }
                    }
                }
                if (over) {
                    done = false;
                    why = "its outline runs over the edge of the sheet or over a hole: draw it wholly on the sheet";
                    break;
                }
                if (param(feature, kParamLouver, 0.0) != 0.0) {
                    // A louver: the rectangle tilted about one long side.
                    const std::vector<core::Point2>& q = inner.outer.points;
                    bool square = q.size() == 4 && !inner.outer.isCircle;
                    for (std::size_t i = 0; square && i < inner.outer.edges.size(); ++i) {
                        square = !inner.outer.edges[i].isArc;
                    }
                    const auto between2 = [&](std::size_t i, std::size_t j) {
                        return core::Point2{q[j].x - q[i].x, q[j].y - q[i].y};
                    };
                    if (square) {
                        const core::Point2 a = between2(0, 1), b = between2(1, 2);
                        square = std::abs(a.x * b.x + a.y * b.y) < 1e-6 * (std::hypot(a.x, a.y) * std::hypot(b.x, b.y) + 1e-12);
                    }
                    if (!square) {
                        done = false;
                        why = param(feature, kParamLouver, 0.0) == 2.0 ? "a bridge needs a rectangle" : "a louver needs a rectangle";
                        break;
                    }
                    // The hinge is a long side: side 0-1 or 1-2, or the one opposite with 'reverse'.
                    const bool firstLong = std::hypot(q[1].x - q[0].x, q[1].y - q[0].y) >=
                                           std::hypot(q[2].x - q[1].x, q[2].y - q[1].y);
                    std::size_t h0 = firstLong ? 0 : 1;
                    if (param(feature, kParamReverse, 0.0) != 0.0) {
                        h0 += 2;
                    }
                    const core::Point2 hinge0 = q[h0 % 4], hinge1 = q[(h0 + 1) % 4], open1 = q[(h0 + 2) % 4];
                    const double length = std::hypot(hinge1.x - hinge0.x, hinge1.y - hinge0.y);
                    const double width = std::hypot(open1.x - hinge1.x, open1.y - hinge1.y);
                    if (length < 2.0 * thickness + 1e-6 || width < 1e-6) {
                        done = false;
                        why = "the louver is too short for the walls at its ends";
                        break;
                    }
                    const core::Point2 alongHinge{(hinge1.x - hinge0.x) / length, (hinge1.y - hinge0.y) / length};
                    const core::Point2 across{(open1.x - hinge1.x) / width, (open1.y - hinge1.y) / width};
                    const bool towards = param(feature, kParamFlip, 0.0) != 0.0;
                    const double start = towards ? side * thickness : 0.0;
                    const double way = towards ? -side : side;
                    const std::array<double, 3> push = {frame.normal[0] * way, frame.normal[1] * way, frame.normal[2] * way};
                    const std::array<double, 3> run = inPlane(frame, alongHinge);
                    if (param(feature, kParamLouver, 0.0) == 2.0) {
                        // A bridge: the strip between the two long sides, cut free along both and
                        // raised; at each end it climbs to its height at 45 degrees.
                        if (length < 2.0 * depth + 2.0 * thickness + 1e-6) {
                            done = false;
                            why = "the bridge is too short for its height: its ends climb as far as it is raised";
                            break;
                        }
                        // Seen across the strip: x along it, y out of the sheet.
                        const auto across3 = inPlane(frame, across);
                        const auto beside = core::makeFrame(frame.point(hinge0, start), run, push);
                        if (!beside) {
                            done = false;
                            why = "the kernel could not place the bridge";
                            break;
                        }
                        const double over = dot3(beside->normal, across3) >= 0.0 ? 1.0 : -1.0;
                        const auto strip = [&](const std::vector<core::Point2>& outline) {
                            core::Profile section;
                            section.outer.points = outline;
                            return kernel.extrude({section}, *beside, std::min(0.0, over * width), std::max(0.0, over * width));
                        };
                        const Shape hole = strip({{0.0, 0.0}, {length, 0.0}, {length, thickness}, {0.0, thickness}});
                        const Shape bridge = strip({{0.0, 0.0}, {depth, depth}, {length - depth, depth}, {length, 0.0},
                                                    {length, thickness}, {length - depth, depth + thickness},
                                                    {depth, depth + thickness}, {0.0, thickness}});
                        Shape whole = hole.isNull() ? Shape{} : kernel.cut(result.shape, hole);
                        whole = whole.isNull() || bridge.isNull() ? Shape{} : kernel.fuse(whole, bridge);
                        if (whole.isNull()) {
                            done = false;
                            why = "the kernel could not press the bridge into the sheet";
                            break;
                        }
                        tools[feature.id].push_back({hole, true});
                        tools[feature.id].push_back({bridge, false});
                        result.shape = whole;
                        continue;
                    }
                    // Seen along the hinge: x across the louver, y out of the sheet.
                    const auto seen = core::makeFrame(frame.point(hinge0, start), inPlane(frame, across), push);
                    if (!seen) {
                        done = false;
                        why = "the kernel could not place the louver";
                        break;
                    }
                    const double turn = dot3(seen->normal, run) >= 0.0 ? 1.0 : -1.0;
                    const auto slab = [&](const std::vector<core::Point2>& outline, double from, double to) {
                        core::Profile section;
                        section.outer.points = outline;
                        return kernel.extrude({section}, *seen, std::min(turn * from, turn * to),
                                              std::max(turn * from, turn * to));
                    };
                    const Shape hole = slab({{0.0, 0.0}, {width, 0.0}, {width, thickness}, {0.0, thickness}}, 0.0, length);
                    const Shape ramp = slab({{0.0, 0.0}, {width, depth}, {width, depth + thickness}, {0.0, thickness}},
                                            0.0, length);
                    const std::vector<core::Point2> cheek = {{0.0, 0.0}, {width, 0.0}, {width, depth + thickness},
                                                             {0.0, thickness}};
                    const Shape near = slab(cheek, 0.0, thickness);
                    const Shape far = slab(cheek, length - thickness, length);
                    Shape whole = hole.isNull() ? Shape{} : kernel.cut(result.shape, hole);
                    for (const Shape* part : {&ramp, &near, &far}) {
                        whole = whole.isNull() || part->isNull() ? Shape{} : kernel.fuse(whole, *part);
                    }
                    if (!whole.isNull()) {
                        // For a pattern: the opening, and the louver as one piece (fewer pieces
                        // to unite when there are many of them).
                        tools[feature.id].push_back({hole, true});
                        const Shape ends = kernel.fuse(near, far);
                        const Shape louver = ends.isNull() ? Shape{} : kernel.fuse(ramp, ends);
                        if (louver.isNull()) {
                            for (const Shape* part : {&ramp, &near, &far}) {
                                tools[feature.id].push_back({*part, false});
                            }
                        } else {
                            tools[feature.id].push_back({louver, false});
                        }
                    }
                    if (whole.isNull()) {
                        done = false;
                        why = "the kernel could not press the louver into the sheet";
                        break;
                    }
                    result.shape = whole;
                    continue;
                }
                // The outline one thickness wider: the outside of the pocket's walls.
                core::Profile outer;
                if (inner.outer.isCircle) {
                    outer.outer = inner.outer;
                    outer.outer.radius += thickness;
                } else {
                    const auto wider = core::offsetLoop(inner.outer, thickness);
                    const std::vector<core::Profile> made = wider ? core::findProfiles(*wider) : std::vector<core::Profile>{};
                    if (made.empty()) {
                        done = false;
                        why = "the outline cannot be widened by the thickness for the pocket's walls: round its "
                              "sharp corners at arcs";
                        break;
                    }
                    outer.outer = made.front().outer;
                }
                // Pressed away from the sketched face, or towards it from the far one.
                const bool towards = param(feature, kParamFlip, 0.0) != 0.0;
                const double start = towards ? side * thickness : 0.0;
                const double way = towards ? -side : side;
                const auto between = [&](const core::Profile& what, double reach) {
                    const double end = start + way * reach;
                    return kernel.extrude({what}, frame, std::min(start, end), std::max(start, end));
                };
                // Rounded: the bottom of the pocket meets its walls in a radius, inside and out.
                const double rounding = param(feature, kParamRadius, 0.0);
                if (rounding > depth - 1e-6) {
                    done = false;
                    why = "the edge radius must be smaller than the depth";
                    break;
                }
                const auto roundedAt = [&](const Shape& tool, double reach, double radius) {
                    if (rounding <= 1e-9 || tool.isNull()) {
                        return tool;
                    }
                    const std::array<double, 3> origin = frame.point({0.0, 0.0}, start + way * reach);
                    const Mesh mesh = kernel.tessellate(tool);
                    std::vector<int> rim;
                    for (std::size_t i = 0; i < mesh.edges.size(); ++i) {
                        bool there = mesh.edges[i].size() >= 3;
                        for (std::size_t k = 0; there && k + 2 < mesh.edges[i].size(); k += 3) {
                            const std::array<double, 3> off = {mesh.edges[i][k] - origin[0], mesh.edges[i][k + 1] - origin[1],
                                                               mesh.edges[i][k + 2] - origin[2]};
                            there = std::abs(dot3(off, frame.normal)) < 1e-6;
                        }
                        if (there) {
                            rim.push_back(static_cast<int>(i));
                        }
                    }
                    return rim.empty() ? Shape{} : kernel.fillet(tool, rim, radius);
                };
                Shape pocket = roundedAt(between(inner, depth), depth, rounding);
                const Shape plainPocket = pocket;
                Shape flaredWalls;
                // (Only where the two radii leave some of the wall straight between them.)
                if (rounding > 1e-9 && !pocket.isNull() && 2.0 * rounding + thickness < depth - 0.05) {
                    // Its mouth is rounded too: the sheet turns into the pocket as it would round a
                    // bend, 'rounding' on the inside and a thickness more on the outside. A plate laid
                    // on the mouth joins the pocket in that radius and is then taken off again.
                    const double outside = rounding + thickness;
                    const auto widened = [&](double by) -> std::optional<core::Profile> {
                        core::Profile wide;
                        if (inner.outer.isCircle) {
                            wide.outer = inner.outer;
                            wide.outer.radius += by;
                            return wide;
                        }
                        const auto wider = core::offsetLoop(inner.outer, by);
                        const std::vector<core::Profile> made = wider ? core::findProfiles(*wider) : std::vector<core::Profile>{};
                        if (made.empty()) {
                            return std::nullopt;
                        }
                        wide.outer = made.front().outer;
                        return wide;
                    };
                    const auto lid = widened(outside + 1.0);
                    const auto cover = widened(outside + 2.0);
                    if (lid && cover) {
                        const auto above = [&](const core::Profile& what, double height) {
                            const double end = start - way * height;
                            return kernel.extrude({what}, frame, std::min(start, end), std::max(start, end));
                        };
                        const Shape plate = above(*lid, 1.0);
                        const Shape joined = plate.isNull() ? Shape{} : kernel.fuse(pocket, plate);
                        std::vector<int> mouth;
                        if (!joined.isNull()) {
                            core::Profile hole;
                            hole.outer = inner.outer;
                            const Mesh mesh = kernel.tessellate(joined);
                            for (std::size_t i = 0; i < mesh.edges.size(); ++i) {
                                bool there = mesh.edges[i].size() >= 3;
                                for (std::size_t k = 0; there && k + 2 < mesh.edges[i].size(); k += 3) {
                                    const std::array<double, 3> at = {mesh.edges[i][k], mesh.edges[i][k + 1], mesh.edges[i][k + 2]};
                                    there = std::abs(frame.height(at) - start) < 1e-6 &&
                                            core::boundaryDistance(hole, frame.project(at)) < 0.02;
                                }
                                if (there) {
                                    mouth.push_back(static_cast<int>(i));
                                }
                            }
                        }
                        const Shape flared = mouth.empty() ? Shape{} : kernel.fillet(joined, mouth, outside);
                        const Shape opened = flared.isNull() ? Shape{} : kernel.cut(flared, above(*cover, 2.0));
                        // Its walls: the pocket a thickness larger all round, joined to the far face of
                        // the sheet in the inside radius, less the pocket itself.
                        const auto edgesAt = [&](const Shape& shape, double height, const core::Loop& along) {
                            core::Profile line;
                            line.outer = along;
                            std::vector<int> found;
                            const Mesh mesh = kernel.tessellate(shape);
                            for (std::size_t i = 0; i < mesh.edges.size(); ++i) {
                                bool there = mesh.edges[i].size() >= 3;
                                for (std::size_t k = 0; there && k + 2 < mesh.edges[i].size(); k += 3) {
                                    const std::array<double, 3> at = {mesh.edges[i][k], mesh.edges[i][k + 1], mesh.edges[i][k + 2]};
                                    there = std::abs(frame.height(at) - height) < 1e-6 &&
                                            core::boundaryDistance(line, frame.project(at)) < 0.02;
                                }
                                if (there) {
                                    found.push_back(static_cast<int>(i));
                                }
                            }
                            return found;
                        };
                        const Shape larger = roundedAt(between(outer, depth + thickness), depth + thickness, rounding + thickness);
                        const double far = start + way * thickness;
                        const auto inSheet = [&](const core::Profile& what) {
                            return kernel.extrude({what}, frame, std::min(start, far), std::max(start, far));
                        };
                        const Shape slab = inSheet(*lid);
                        const Shape both = larger.isNull() || slab.isNull() ? Shape{} : kernel.fuse(larger, slab);
                        const std::vector<int> corner = both.isNull() ? std::vector<int>{} : edgesAt(both, far, outer.outer);
                        const Shape eased = corner.empty() ? Shape{} : kernel.fillet(both, corner, rounding);
                        const Shape core = inSheet(outer);
                        const Shape ring = core.isNull() || slab.isNull() ? Shape{} : kernel.cut(slab, core);
                        const Shape trimmed = eased.isNull() || ring.isNull() ? Shape{} : kernel.cut(eased, ring);
                        const Shape cupped = trimmed.isNull() || opened.isNull() ? Shape{} : kernel.cut(trimmed, opened);
                        if (!cupped.isNull() && kernel.volume(opened) > kernel.volume(pocket)) {
                            pocket = opened;
                            flaredWalls = cupped;
                        }
                    }
                }
                if (rounding > 1e-9) {
                    // Its walls: one thickness outside the rounded pocket all round.
                    Shape walls, pressed;
                    for (int attempt = 0; attempt < 2 && pressed.isNull(); ++attempt) {
                        if (attempt == 1) {
                            pocket = plainPocket;  // the mouth could not be rounded here: left sharp
                        }
                        if (attempt == 0 && !flaredWalls.isNull()) {
                            walls = flaredWalls;
                        } else {
                            walls = pocket.isNull() ? Shape{}
                                                    : kernel.cupOf(pocket, frame.point({0.0, 0.0}, start), frame.normal, thickness);
                            if (walls.isNull() && !pocket.isNull()) {
                                // Where the kernel cannot thicken the pocket: the pocket a thickness
                                // larger all round, less the pocket.
                                const Shape larger = roundedAt(between(outer, depth + thickness), depth + thickness,
                                                               rounding + thickness);
                                walls = larger.isNull() ? Shape{} : kernel.cut(larger, pocket);
                            }
                        }
                        const Shape open = pocket.isNull() ? Shape{} : kernel.cut(result.shape, pocket);
                        pressed = walls.isNull() || open.isNull() ? Shape{} : kernel.fuse(open, walls);
                    }
                    if (pressed.isNull()) {
                        done = false;
                        why = "the edge radius is too large for this outline";
                        break;
                    }
                    tools[feature.id].push_back({pocket, true});
                    tools[feature.id].push_back({walls, false});
                    result.shape = pressed;
                    continue;
                }
                const Shape block = between(outer, depth + thickness);
                const Shape cup = pocket.isNull() || block.isNull() ? Shape{} : kernel.cut(block, pocket);
                const Shape opened = pocket.isNull() ? Shape{} : kernel.cut(result.shape, pocket);
                const Shape whole = cup.isNull() || opened.isNull() ? Shape{} : kernel.fuse(opened, cup);
                if (whole.isNull()) {
                    done = false;
                    why = "the kernel could not press the shape into the sheet";
                    break;
                }
                tools[feature.id].push_back({pocket, true});
                tools[feature.id].push_back({cup, false});
                result.shape = whole;
            }
            if (!done) {
                fail(why);
            } else {
                state.pressedBy[feature.id] = kernel.volume(result.shape) - sheetBefore;
            }
            continue;
        }

        if (feature.type == core::FeatureType::SketchedBend) {
            const std::vector<core::FeatureId> used = sketchesOf(feature);
            const core::Feature* sketchFeature = used.empty() ? nullptr : document.find(used.front());
            if (sketchFeature == nullptr || !sketchFeature->sketch) {
                fail("its sketch no longer exists");
                continue;
            }
            if (!flange) {
                fail("needs a plate made by a base flange before it");
                continue;
            }
            std::string reason;
            {
                int unplaced = 0;
                flange->cutOpenings = cutsOnFlat(document, *flange, feature.id, sketchOf, unplaced);
            }
            const std::vector<BendWork> works = addPlateBend(*flange, feature, sketchOf(*sketchFeature), reason, nullptr);
            flange->cutOpenings.clear();
            if (works.empty()) {
                fail(reason);
                continue;
            }
            bool bent = true, clear = true;
            for (const BendWork& each : works) {
            const BendWork* work = &each;
            // The body is cut at the two edges of the bend: what stays, and
            // what moves; the strip between them gives way to the bend.
            const double far = 1e4;
            const auto slab = [&](double low, double high) {
                core::Profile profile;
                profile.outer.points = {{low, -far}, {high, -far}, {high, far}, {low, far}};
                const Shape tool = kernel.extrude({profile}, work->cutter, -far, far);
                return tool.isNull() ? tool : kernel.transformed(tool, work->before);
            };
            const Shape notStaying = slab(-work->half, far);
            const Shape notMoving = slab(-far, work->half);
            Shape staying, moving;
            {
                // The plate is cut through along the bend, no deeper than it is thick, and falls in
                // pieces: those that reach the far edge of the bend move, the others stay. (What an
                // earlier bend has folded back over this one goes with the side it hangs on; a cut
                // straight through everything above and below the line would slice it.)
                const double way = dot3(work->cutter.normal, flange->frame.normal) >= 0.0 ? 1.0 : -1.0;
                const double low = std::min(way * flange->from, way * flange->to), high = std::max(way * flange->from, way * flange->to);
                core::Profile across;
                across.outer.points = {{-work->half, -far}, {work->half, -far}, {work->half, far}, {-work->half, far}};
                Shape strip = kernel.extrude({across}, work->cutter, low - 1e-4, high + 1e-4);
                strip = strip.isNull() ? strip : kernel.transformed(strip, work->before);
                const Shape parted = strip.isNull() ? Shape{} : kernel.cut(result.shape, strip);
                const double sense = dot3(work->axis, work->cutter.y) >= 0.0 ? 1.0 : -1.0;
                std::vector<std::array<double, 3>> beyond;
                const auto mark = [&](double from, double to) {
                    beyond.push_back(work->before.apply(
                        work->cutter.point({work->half + 1e-4, sense * (from + to) / 2.0}, (low + high) / 2.0)));
                };
                if (work->pieces.empty()) {
                    mark(work->from + work->fromSlope * work->half, work->to + work->toSlope * work->half);
                }
                for (const BendWork::Piece& piece : work->pieces) {
                    if (std::abs(piece.u1 - work->half) < 1e-9 && piece.to1 - piece.from1 > 1e-6) {
                        mark(piece.from1, piece.to1);
                    }
                }
                if (parted.isNull() || beyond.empty() || !kernel.partAt(parted, beyond, moving, staying) || moving.isNull() ||
                    staying.isNull()) {
                    staying = notStaying.isNull() ? Shape{} : kernel.cut(result.shape, notStaying);
                    moving = notMoving.isNull() ? Shape{} : kernel.cut(result.shape, notMoving);
                }
            }
            core::Profile profile;
            profile.outer = work->outline;
            // Sides that cross the bend at a slant end it in helicoids: the bend is made longer
            // and cut off at them.
            const double allowance = 2.0 * work->half;
            const bool slanted = std::abs(work->fromSlope) > 1e-9 || std::abs(work->toSlope) > 1e-9;
            const double longer = slanted ? (std::abs(work->fromSlope) + std::abs(work->toSlope)) * allowance + 1.0 : 0.0;
            Shape bend = work->pieces.empty()
                             ? kernel.extrude({profile}, work->section, work->from - longer, work->to + longer)
                             : Shape{};
            if (!work->pieces.empty()) {
                // In one go: the outline of the pieces together, rolled round the bend.
                struct Edge {
                    core::Point2 a, b;
                    bool used = false;
                };
                std::vector<Edge> rim;
                std::vector<double> stops;
                for (const BendWork::Piece& piece : work->pieces) {
                    rim.push_back({{piece.u0, piece.from0}, {piece.u1, piece.from1}});
                    rim.push_back({{piece.u0, piece.to0}, {piece.u1, piece.to1}});
                    stops.push_back(piece.u0);
                    stops.push_back(piece.u1);
                }
                std::sort(stops.begin(), stops.end());
                for (std::size_t k = 0; k < stops.size(); ++k) {
                    if (k > 0 && stops[k] - stops[k - 1] < 1e-9) {
                        continue;
                    }
                    // Across the bend at this place: the sheet's edge runs where a piece ends on
                    // one side and none carries on on the other.
                    const double u = stops[k];
                    std::vector<std::array<double, 2>> before, after;
                    std::vector<double> marks;
                    for (const BendWork::Piece& piece : work->pieces) {
                        if (std::abs(piece.u1 - u) < 1e-9) {
                            before.push_back({piece.from1, piece.to1});
                            marks.push_back(piece.from1);
                            marks.push_back(piece.to1);
                        }
                        if (std::abs(piece.u0 - u) < 1e-9) {
                            after.push_back({piece.from0, piece.to0});
                            marks.push_back(piece.from0);
                            marks.push_back(piece.to0);
                        }
                    }
                    std::sort(marks.begin(), marks.end());
                    const auto in = [](const std::vector<std::array<double, 2>>& spans, double z) {
                        for (const auto& span : spans) {
                            if (z > span[0] && z < span[1]) {
                                return true;
                            }
                        }
                        return false;
                    };
                    for (std::size_t m = 0; m + 1 < marks.size(); ++m) {
                        if (marks[m + 1] - marks[m] < 1e-8) {
                            continue;
                        }
                        const double mid = (marks[m] + marks[m + 1]) / 2.0;
                        if (in(before, mid) != in(after, mid)) {
                            rim.push_back({{u, marks[m]}, {u, marks[m + 1]}});
                        }
                    }
                }
                std::vector<std::vector<core::Point2>> rings;
                bool closed = true;
                const auto same = [](const core::Point2& p, const core::Point2& q) {
                    return std::abs(p.x - q.x) < 1e-7 && std::abs(p.y - q.y) < 1e-7;
                };
                for (std::size_t first = 0; first < rim.size() && closed; ++first) {
                    if (rim[first].used || same(rim[first].a, rim[first].b)) {
                        continue;
                    }
                    std::vector<core::Point2> ring = {rim[first].a};
                    core::Point2 at = rim[first].b;
                    rim[first].used = true;
                    while (!same(at, ring.front()) && closed) {
                        ring.push_back(at);
                        bool on = false;
                        for (Edge& edge : rim) {
                            if (edge.used || same(edge.a, edge.b)) {
                                continue;
                            }
                            if (same(edge.a, at) || same(edge.b, at)) {
                                at = same(edge.a, at) ? edge.b : edge.a;
                                edge.used = true;
                                on = true;
                                break;
                            }
                        }
                        closed = on && ring.size() < 4096;
                    }
                    // Points along one straight run are not corners.
                    for (std::size_t k = 0; ring.size() > 3 && k < ring.size();) {
                        const core::Point2& p = ring[(k + ring.size() - 1) % ring.size()];
                        const core::Point2& q = ring[k];
                        const core::Point2& r = ring[(k + 1) % ring.size()];
                        const double bent = (q.x - p.x) * (r.y - q.y) - (q.y - p.y) * (r.x - q.x);
                        const double along = (q.x - p.x) * (r.x - q.x) + (q.y - p.y) * (r.y - q.y);
                        if (std::abs(bent) < 1e-9 * (1.0 + std::abs(along)) && along > 0.0) {
                            ring.erase(ring.begin() + static_cast<std::ptrdiff_t>(k));
                        } else {
                            ++k;
                        }
                    }
                    rings.push_back(std::move(ring));
                }
                const auto twice = [](const std::vector<core::Point2>& ring) {
                    double sum = 0.0;
                    for (std::size_t k = 0; k < ring.size(); ++k) {
                        const core::Point2& p = ring[k];
                        const core::Point2& q = ring[(k + 1) % ring.size()];
                        sum += p.x * q.y - q.x * p.y;
                    }
                    return sum;
                };
                const auto inside = [](const std::vector<core::Point2>& ring, const core::Point2& p) {
                    bool in = false;
                    for (std::size_t i = 0, j = ring.size() - 1; i < ring.size(); j = i++) {
                        const core::Point2& a = ring[i];
                        const core::Point2& b = ring[j];
                        if ((a.y > p.y) != (b.y > p.y) && p.x < (b.x - a.x) * (p.y - a.y) / (b.y - a.y) + a.x) {
                            in = !in;
                        }
                    }
                    return in;
                };
                if (closed && !rings.empty()) {
                    // Each outline with the openings in it; an opening is a ring that lies in another.
                    const double perUnit = work->angle / allowance;
                    std::vector<int> holder(rings.size(), -1);
                    for (std::size_t r = 0; r < rings.size(); ++r) {
                        const core::Point2 probe{(rings[r][0].x + rings[r][1].x) / 2.0, (rings[r][0].y + rings[r][1].y) / 2.0};
                        for (std::size_t o = 0; o < rings.size(); ++o) {
                            if (o != r && std::abs(twice(rings[o])) > std::abs(twice(rings[r])) && inside(rings[o], probe)) {
                                holder[r] = static_cast<int>(o);
                            }
                        }
                    }
                    std::vector<Shape> rolled;
                    double flatArea = 0.0;
                    bool all = true;
                    for (std::size_t o = 0; o < rings.size() && all; ++o) {
                        if (holder[o] >= 0) {
                            continue;
                        }
                        std::vector<std::vector<std::array<double, 2>>> loops;
                        const auto add = [&](std::vector<core::Point2> ring, bool counterClockwise) {
                            if ((twice(ring) > 0.0) != counterClockwise) {
                                std::reverse(ring.begin(), ring.end());
                            }
                            std::vector<std::array<double, 2>> loop;
                            for (const core::Point2& p : ring) {
                                loop.push_back({(p.x + work->half) * perUnit, p.y});
                            }
                            loops.push_back(std::move(loop));
                        };
                        add(rings[o], true);
                        flatArea += std::abs(twice(rings[o])) / 2.0;
                        for (std::size_t r = 0; r < rings.size(); ++r) {
                            if (holder[r] == static_cast<int>(o)) {
                                add(rings[r], false);
                                flatArea -= std::abs(twice(rings[r])) / 2.0;
                            }
                        }
                        const Shape one = kernel.rolledSheet(work->centre, work->axis, work->start, work->radius,
                                                             work->thickness, loops);
                        all = !one.isNull();
                        rolled.push_back(one);
                    }
                    if (all && !rolled.empty()) {
                        Shape together = rolled.front();
                        for (std::size_t k = 1; k < rolled.size() && !together.isNull(); ++k) {
                            together = kernel.fuse(together, rolled[k]);
                        }
                        // All of it, and no more: the sheet's area there, as thick, on the bend's middle radius.
                        const double expected = flatArea * perUnit * work->thickness * (work->radius + work->thickness / 2.0);
                        if (!together.isNull() && std::abs(kernel.volume(together) - expected) < 1e-6 * expected + 1e-6) {
                            bend = together;
                        }
                    }
                }
            }
            if (!work->pieces.empty() && bend.isNull() && work->pieces.size() <= 60) {
                // Piece by piece: each a part of the turn, between two sides that end it square
                // or in helicoids.
                const double pi = std::acos(-1.0);
                const double reach = (work->radius + work->thickness) * 1.5 + 1.0;
                std::vector<Shape> made;
                bool all = true;
                for (const BendWork::Piece& piece : work->pieces) {
                    const double turn0 = (piece.u0 + work->half) / allowance * work->angle;
                    const double turn1 = (piece.u1 + work->half) / allowance * work->angle;
                    const auto at = [&](double turn, double distance) {
                        return core::Point2{std::cos(turn - pi / 2.0) * distance,
                                            work->radius + std::sin(turn - pi / 2.0) * distance};
                    };
                    core::Profile sector;
                    const double outer = work->radius + work->thickness;
                    sector.outer.points = {at(turn0, outer), at(turn1, outer), at(turn1, work->radius), at(turn0, work->radius)};
                    sector.outer.edges.assign(4, core::LoopEdge{});
                    sector.outer.edges[0].isArc = true;
                    sector.outer.edges[0].center = {0.0, work->radius};
                    sector.outer.edges[2].isArc = true;
                    sector.outer.edges[2].center = {0.0, work->radius};
                    sector.outer.edges[2].counterClockwise = false;
                    const double fromSlope = (piece.from1 - piece.from0) / (piece.u1 - piece.u0);
                    const double toSlope = (piece.to1 - piece.to0) / (piece.u1 - piece.u0);
                    const bool fromSquare = std::abs(fromSlope) < 1e-9, toSquare = std::abs(toSlope) < 1e-9;
                    const double begin = fromSquare ? piece.from0 : std::min(piece.from0, piece.from1) - 1.0;
                    const double end = toSquare ? piece.to0 : std::max(piece.to0, piece.to1) + 1.0;
                    Shape part = kernel.extrude({sector}, work->section, begin, end);
                    for (const bool atFrom : {true, false}) {
                        if (part.isNull() || (atFrom ? fromSquare : toSquare)) {
                            continue;
                        }
                        const double slope = atFrom ? fromSlope : toSlope;
                        const double first = atFrom ? piece.from0 : piece.to0;
                        // The side's line carried on across the whole bend.
                        part = kernel.cutAtHelicoid(part, work->centre, work->axis, work->start, work->radius / 2.0, reach,
                                                    work->angle, first + slope * (-work->half - piece.u0),
                                                    first + slope * (work->half - piece.u0), atFrom);
                    }
                    all = all && !part.isNull();
                    if (!part.isNull()) {
                        made.push_back(part);
                    }
                }
                if (all && !made.empty()) {
                    bend = made.front();
                    if (made.size() > 1) {
                        const std::vector<Shape> rest(made.begin() + 1, made.end());
                        bend = kernel.fuseAll(bend, rest);
                    }
                }
            }
            if (work->pieces.empty() && slanted && !bend.isNull()) {
                const double reach = (work->radius + work->thickness) * 1.5 + 1.0;
                for (const bool atFrom : {true, false}) {
                    const double slope = atFrom ? work->fromSlope : work->toSlope;
                    const double at = atFrom ? work->from : work->to;
                    if (std::abs(slope) > 1e-9) {
                        bend = bend.isNull() ? bend
                                             : kernel.cutAtHelicoid(bend, work->centre, work->axis, work->start, work->radius / 2.0, reach,
                                                                    work->angle, at - slope * work->half,
                                                                    at + slope * work->half, atFrom);
                    } else if (!bend.isNull()) {
                        // A square end: cut off flat.
                        core::Profile over;
                        const double wide = reach * 4.0;
                        over.outer.points = {{-wide, -wide}, {wide, -wide}, {wide, wide}, {-wide, wide}};
                        const Shape off = kernel.extrude({over}, work->section, atFrom ? at - longer - 1.0 : at,
                                                         atFrom ? at : at + longer + 1.0);
                        bend = off.isNull() ? off : kernel.cut(bend, off);
                    }
                }
            }
            if (!bend.isNull()) {
                bend = kernel.transformed(bend, work->before);
            }
            const Shape moved = moving.isNull() ? Shape{} : kernel.transformed(moving, work->motion);
            Shape whole = staying.isNull() || bend.isNull() ? Shape{} : kernel.fuse(staying, bend);
            if (!whole.isNull() && !moved.isNull()) {
                whole = kernel.fuse(whole, moved);
            }
            if (whole.isNull() || moved.isNull()) {
                bent = false;
                break;
            }
            const double apart = kernel.volume(staying) + kernel.volume(bend) + kernel.volume(moved);
            if (kernel.isExact() && kernel.volume(whole) < apart - std::max(apart * 1e-8, 1e-3)) {
                clear = false;
            }
            result.shape = whole;
            }
            if (!bent) {
                fail(kernel.isExact() ? "the kernel could not bend the plate" : noKernel);
            } else if (!clear) {
                fail("the bent side runs into the sheet: it is made, but the part cannot be bent like this");
            }
            continue;
        }

        if (feature.type == core::FeatureType::StructuralMember) {
            const std::vector<core::FeatureId> used = sketchesOf(feature);
            const core::Feature* sketchFeature = used.empty() ? nullptr : document.find(used.front());
            if (sketchFeature == nullptr || !sketchFeature->sketch) {
                fail("its sketch no longer exists");
                continue;
            }
            if (!document.isActive(sketchFeature->id)) {
                fail("its sketch is suppressed or rolled back");
                continue;
            }
            const core::MemberProfile profile = memberProfileOf(feature);
            std::string reason;
            const auto section = core::memberSection(profile, &reason);
            if (!section) {
                fail(reason);
                continue;
            }
            const core::Sketch& sketch = sketchOf(*sketchFeature);
            const std::vector<core::Member> members =
                core::membersOf(sketch, profile, param(feature, kParamMiter, 1.0) != 0.0, &reason);
            if (members.empty()) {
                fail(reason);
                continue;
            }
            const core::SketchFrame plane = core::frameOf(sketch);
            const auto along = [&](const core::Point2& v) {
                return std::array<double, 3>{plane.x[0] * v.x + plane.y[0] * v.y,
                                             plane.x[1] * v.x + plane.y[1] * v.y,
                                             plane.x[2] * v.x + plane.y[2] * v.y};
            };
            const auto cross = [](const std::array<double, 3>& a, const std::array<double, 3>& b) {
                return std::array<double, 3>{a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2],
                                             a[0] * b[1] - a[1] * b[0]};
            };
            const double across = std::max(profile.width, profile.height);
            bool failed = false;
            for (const core::Member& member : members) {
                const double line = std::hypot(member.b.x - member.a.x, member.b.y - member.a.y);
                const core::Point2 direction = {(member.b.x - member.a.x) / line, (member.b.y - member.a.y) / line};
                // The section stands on the line: its x to the left of the
                // line in the sketch plane, its y along the plane's normal.
                const auto frame = core::makeFrame(plane.point(member.a),
                                                   along({-direction.y, direction.x}), plane.normal);
                if (!frame) {
                    failed = true;
                    break;
                }
                // A mitred end is made too long and then sawn off.
                const auto spare = [&](const core::MemberEnd& end) {
                    return end.mitred ? std::max(end.extension, 0.0) + across : 0.0;
                };
                Shape bar = kernel.extrude({*section}, *frame, -spare(member.start), line + spare(member.end));
                for (const auto& [end, at] : {std::pair<const core::MemberEnd&, const core::Point2&>{member.start, member.a},
                                              {member.end, member.b}}) {
                    if (!end.mitred || bar.isNull()) {
                        continue;
                    }
                    const std::array<double, 3> normal = along(end.normal);
                    const auto sawFrame = core::makeFrame(
                        plane.point({at.x - end.normal.x * end.back, at.y - end.normal.y * end.back}),
                        plane.normal, cross(normal, plane.normal));
                    if (!sawFrame) {
                        continue;
                    }
                    const double reach = (across + end.extension) * 4.0;
                    core::Profile block;
                    block.outer.points = {{-reach, -reach}, {reach, -reach}, {reach, reach}, {-reach, reach}};
                    const Shape waste = kernel.extrude({block}, *sawFrame, 0.0, reach);
                    bar = kernel.cut(bar, waste);
                }
                if (bar.isNull()) {
                    failed = true;
                    break;
                }
                tools[feature.id].push_back({bar, false});
                if (result.shape.isNull()) {
                    result.shape = bar;
                } else {
                    const Shape united = kernel.fuse(result.shape, bar);
                    if (united.isNull()) {
                        failed = true;
                        break;
                    }
                    result.shape = united;
                }
            }
            if (failed) {
                fail(kernel.isExact() ? "the kernel could not make the members" : noKernel);
            }
            continue;
        }

        if (feature.type == core::FeatureType::FlatPattern) {
            if (!flange) {
                // No base flange: the body itself, if it is a bent sheet (an imported part).
                if (result.shape.isNull()) {
                    fail("there is no base flange or body before it to unfold");
                    continue;
                }
                std::string reason;
                const auto unfolded = kernel.unfoldSheet(bentForUnfolding(kernel, document, feature.id, result.shape),
                                                         param(feature, kParamKFactor, 0.44), reason);
                if (!unfolded) {
                    fail(reason);
                    continue;
                }
                core::Profile profile;
                profile.outer = unfolded->drawing.outlines.front();
                profile.holes.assign(unfolded->drawing.outlines.begin() + 1, unfolded->drawing.outlines.end());
                const Shape flat = kernel.extrude({profile}, unfolded->frame, -unfolded->thickness, 0.0);
                if (flat.isNull()) {
                    fail("the kernel could not make the flat sheet");
                    continue;
                }
                result.shape = flat;
                if (unfolded->drawing.overlapping) {
                    fail("the body does not unfold into one piece: only its largest part is shown");
                }
                continue;
            }
            if (!flange->section) {
                if (flange->walls == 0 && flange->bends.empty()) {
                    // A plate is flat already, its cuts with it; only what was pressed into it goes.
                    result.shape = bentForUnfolding(kernel, document, feature.id, result.shape);
                    continue;
                }
                // A plate with walls: the outline with every wall laid back
                // flat, and what was cut through the plate cut again.
                std::vector<core::Profile> sheet = flange->flat;
                for (core::Profile& profile : sheet) {
                    takeSlits(profile.outer);
                }
                Shape flat = kernel.extrude(sheet, flange->frame, flange->from, flange->to);
                if (flat.isNull()) {
                    fail(kernel.isExact() ? "the kernel could not make the flat sheet" : noKernel);
                    continue;
                }
                int missed = 0;
                const double thickness = flange->to - flange->from;
                for (const core::Loop& loop : cutsOnFlat(document, *flange, feature.id, sketchOf, missed)) {
                    core::Profile profile;
                    profile.outer = loop;
                    const Shape tool =
                        kernel.extrude({profile}, flange->frame, flange->from - thickness, flange->to + thickness);
                    const Shape less = tool.isNull() ? Shape{} : kernel.cut(flat, tool);
                    if (less.isNull()) {
                        ++missed;
                    } else {
                        flat = less;
                    }
                }
                if (missed > 0) {
                    // Cuts the plate's own unfolding cannot follow: unfold the bent body instead,
                    // from a flat part of the plate, and lay the sheet where the plate was drawn
                    // (what is drawn on the flat sheet is drawn there).
                    bool partial = false;
                    const std::optional<PlateStart> start = plateStart(*flange);
                    if (const auto whole = flatOfBody(kernel, bentForUnfolding(kernel, document, feature.id, result.shape),
                                                      param(*flange->feature, kParamKFactor, 0.44), partial,
                                                      start ? &*start : nullptr)) {
                        result.shape = *whole;
                        if (partial) {
                            fail("a part of the body is not in the flat pattern: it is not sheet of this thickness, or it "
                             "could not be laid out flat");
                        }
                        continue;
                    }
                }
                result.shape = flat;
                if (missed > 0) {
                    fail(std::to_string(missed) + " cut(s) of the bent sheet are not in the flat pattern: "
                         "only cuts square through the plate are");
                }
                continue;
            }
            // The flat sheet lies where the first piece of the bent one does.
            const core::SheetSection& section = *flange->section;
            const auto corner = [&](double along, double across) {
                return core::Point2{section.start.x + section.along.x * along + section.side.x * across,
                                    section.start.y + section.along.y * along + section.side.y * across};
            };
            const double thickness = param(*flange->feature, kParamThickness, 0.0);
            core::Profile strip;
            strip.outer.points = {corner(0.0, 0.0), corner(section.flatLength, 0.0),
                                  corner(section.flatLength, thickness), corner(0.0, thickness)};
            Shape flat = kernel.extrude({strip}, flange->frame, flange->from, flange->to);
            if (flange->walls > 0 && !flange->flat.empty()) {
                // With walls on its ends the flat sheet is no longer a plain
                // strip: its outline, with the walls laid back, is pulled
                // through the thickness instead.
                const auto lying = core::makeFrame(flange->frame.point(section.start),
                                                   inPlane(flange->frame, section.along), flange->frame.normal);
                core::Profile outline = flange->flat.front();
                takeSlits(outline.outer);
                for (core::Point2& p : outline.outer.points) {
                    p.y += flange->from;
                }
                const bool below =
                    lying && dot3(lying->normal, inPlane(flange->frame, section.side)) < 0.0;
                flat = lying ? kernel.extrude({outline}, *lying, below ? -thickness : 0.0, below ? 0.0 : thickness)
                             : Shape{};
            }
            if (flat.isNull()) {
                fail(kernel.isExact() ? "the kernel could not make the flat sheet" : noKernel);
                continue;
            }
            // What was cut out of the bent sheet is cut out of the flat one.
            int missed = 0;
            const std::vector<core::Loop> cuts = cutsOnFlat(document, *flange, feature.id, sketchOf, missed);
            const auto across = core::makeFrame(flange->frame.point(section.start),
                                                inPlane(flange->frame, section.along), flange->frame.normal);
            for (const core::Loop& loop : cuts) {
                if (!across) {
                    break;
                }
                // A loop is in (along the sheet, above the sketch plane); the
                // sheet lies below this frame, one thickness deep.
                core::Profile profile;
                profile.outer = loop;
                const Shape tool = kernel.extrude({profile}, *across, -2.0 * thickness, thickness);
                const Shape less = tool.isNull() ? Shape{} : kernel.cut(flat, tool);
                if (less.isNull()) {
                    ++missed;
                } else {
                    flat = less;
                }
            }
            if (missed > 0) {
                bool partial = false;
                if (const auto whole = flatOfBody(kernel, bentForUnfolding(kernel, document, feature.id, result.shape),
                                                  param(*flange->feature, kParamKFactor, 0.44), partial)) {
                    result.shape = *whole;
                    if (partial) {
                        fail("a part of the body is not in the flat pattern: it is not sheet of this thickness, or it "
                         "could not be laid out flat");
                    }
                    continue;
                }
            }
            result.shape = flat;
            if (missed > 0) {
                fail(std::to_string(missed) + " cut(s) or other feature(s) of the bent sheet are not in the flat pattern: "
                     "they cross a bend, are not square through a flat face, or are of a kind it cannot follow");
            }
            continue;
        }

        if (feature.type == core::FeatureType::Rib) {
            const double thickness = param(feature, kParamThickness, 0.0);
            const std::vector<core::FeatureId> used = sketchesOf(feature);
            const core::Feature* sketchFeature = used.empty() ? nullptr : document.find(used.front());
            if (thickness <= 0.0) {
                fail("needs a positive 'thickness'");
            } else if (sketchFeature == nullptr || !sketchFeature->sketch) {
                fail("its sketch no longer exists");
            } else if (!document.isActive(sketchFeature->id)) {
                fail("its sketch is suppressed or rolled back");
            } else if (result.shape.isNull()) {
                fail("there is no body for the rib to reach");
            } else if (!kernel.isExact()) {
                fail(noKernel);
            } else {
                const core::Sketch& sketch = sketchOf(*sketchFeature);
                const auto path = core::findPath(sketch);
                if (!path || path->closed || path->points.size() < 2) {
                    fail("the sketch must hold one open line or chain of lines: the free edge of the rib");
                    continue;
                }
                const core::SketchFrame plane = core::frameOf(sketch);
                const core::Point2 first = path->points.front(), last = path->points.back();
                const double chord = std::hypot(last.x - first.x, last.y - first.y);
                if (chord < 1e-9) {
                    fail("the ends of the sketched line lie on each other");
                    continue;
                }
                // The rib fills from the line to one side of it, square to
                // the line between its ends, until it meets the body.
                const core::Point2 left = {-(last.y - first.y) / chord, (last.x - first.x) / chord};
                const double reach = std::max(kernel.extent(result.shape), chord) * 2.0;
                const auto pieceTowards = [&](bool toLeft, double length) {
                    core::Profile profile;
                    core::Loop& loop = profile.outer;
                    // Counter-clockwise: along the path with the fill on its left.
                    std::vector<core::Point2> points = path->points;
                    std::vector<core::LoopEdge> edges = path->edges;
                    edges.resize(points.size() - 1);
                    if (!toLeft) {
                        std::reverse(points.begin(), points.end());
                        std::reverse(edges.begin(), edges.end());
                        for (core::LoopEdge& edge : edges) {
                            edge.counterClockwise = !edge.counterClockwise;
                        }
                    }
                    const double side = toLeft ? 1.0 : -1.0;
                    const core::Point2 away = {left.x * side * length, left.y * side * length};
                    loop.points = points;
                    loop.edges = edges;
                    loop.points.push_back({points.back().x + away.x, points.back().y + away.y});
                    loop.points.push_back({points.front().x + away.x, points.front().y + away.y});
                    loop.edges.resize(loop.points.size());  // the three new sides are straight
                    const Shape wall = kernel.extrude({profile}, plane, -thickness / 2.0, thickness / 2.0);
                    const Shape outside = kernel.cut(wall, result.shape);
                    // The part of the wall that starts at the sketched line.
                    const core::Point2& a = path->points[(path->points.size() - 1) / 2];
                    const core::Point2& b = path->points[(path->points.size() - 1) / 2 + 1];
                    const double step = std::min(thickness, chord) * 0.01;
                    const core::Point2 probe = {(a.x + b.x) / 2.0 + left.x * side * step,
                                                (a.y + b.y) / 2.0 + left.y * side * step};
                    return kernel.pieceAt(outside, plane.point(probe));
                };
                const bool flip = param(feature, kParamFlip, 0.0) != 0.0;
                Shape rib;
                for (const bool toLeft : {!flip, flip}) {
                    const Shape near = pieceTowards(toLeft, reach);
                    if (near.isNull()) {
                        continue;
                    }
                    // A wall that grows when it is given more room never met
                    // the body on this side.
                    const Shape far = pieceTowards(toLeft, reach * 2.0);
                    const double volume = kernel.volume(near);
                    if (far.isNull() || std::abs(kernel.volume(far) - volume) > volume * 1e-6) {
                        continue;
                    }
                    rib = near;
                    break;
                }
                if (rib.isNull()) {
                    fail("the rib does not reach the body: the space between the sketched line "
                         "and the body must be closed in the sketch plane");
                    continue;
                }
                const Shape united = kernel.fuse(result.shape, rib);
                if (united.isNull()) {
                    fail("could not be united with the body");
                } else {
                    tools[feature.id].push_back({rib, false});
                    result.shape = united;
                }
            }
            continue;
        }

        if (feature.type == core::FeatureType::Shell) {
            const double thickness = param(feature, kParamThickness, 0.0);
            if (thickness <= 0.0) {
                fail("needs a positive 'thickness'");
            } else if (feature.faces.empty()) {
                fail("needs at least one face to open");
            } else if (result.shape.isNull()) {
                fail("there is no body yet");
            } else {
                const Shape hollow = kernel.shell(result.shape, feature.faces, thickness,
                                                  param(feature, kParamOutward, 0.0) != 0.0);
                if (hollow.isNull()) {
                    fail(kernel.isExact() ? "the kernel could not hollow the body; try thinner walls "
                                            "or another face"
                                          : noKernel);
                } else {
                    result.shape = hollow;
                }
            }
            continue;
        }

        if (feature.type == core::FeatureType::LinearPattern ||
            feature.type == core::FeatureType::CircularPattern ||
            feature.type == core::FeatureType::Mirror) {
            std::string error;
            const std::vector<core::Transform> placements = patternPlacements(feature, error);
            if (placements.empty()) {
                fail(error);
                continue;
            }
            if (result.shape.isNull()) {
                fail("there is no body yet");
                continue;
            }
            if (feature.sources.empty()) {
                if (feature.type != core::FeatureType::Mirror) {
                    fail("has no features to repeat");
                    continue;
                }
                // The whole body, mirrored and united with itself.
                const Shape other = kernel.transformed(result.shape, placements.front());
                const Shape united = other.isNull() ? Shape() : kernel.fuse(result.shape, other);
                if (united.isNull()) {
                    fail(kernel.isExact() ? "the body could not be mirrored" : noKernel);
                } else {
                    result.shape = united;
                }
                continue;
            }
            std::vector<Tool> repeated;
            bool complete = true;
            for (const core::FeatureId sourceId : feature.sources) {
                const core::Feature* source = document.find(sourceId);
                const auto found = tools.find(sourceId);
                if (source == nullptr) {
                    fail("a feature it repeats no longer exists");
                    complete = false;
                } else if (source->type == core::FeatureType::EdgeFlange ||
                           source->type == core::FeatureType::SketchedBend || wallsOnly(document, *source, 0)) {
                    // Its copies are walls of their own, made right after this feature.
                } else if (source->type == core::FeatureType::Form && !document.isActive(sourceId)) {
                    // A pressed shape that is switched off is not repeated either: so is the
                    // sheet built when it is unfolded, with nothing pressed into it.
                } else if (found == tools.end() || found->second.empty()) {
                    fail("'" + source->name + "' cannot be repeated: it is suppressed, failed, comes "
                         "later in the tree, or is not an extrude, cut, revolve or pattern");
                    complete = false;
                } else {
                    repeated.insert(repeated.end(), found->second.begin(), found->second.end());
                }
            }
            if (!complete || repeated.empty()) {
                continue;
            }
            // Many instances that all take away, or all add: in one operation, which is far
            // quicker than one after another. Tried only where it pays; if the kernel
            // cannot, the instances are made one by one as before.
            bool allRemove = true, allAdd = true;
            for (const Tool& tool : repeated) {
                allRemove = allRemove && tool.removes;
                allAdd = allAdd && !tool.removes;
            }
            // Copies of a cut that all land beside the body change nothing, and nothing shows why.
            const double bodyBefore = kernel.isExact() && allRemove && feature.type == core::FeatureType::LinearPattern
                                          ? kernel.volume(result.shape) : -1.0;
            // Copies of shapes pressed into sheet: each changes the body as its source did, unless
            // it lies over the edge of the sheet or over an opening, where it tears the sheet or
            // hangs in the air.
            double pressedEach = 0.0;
            bool allPressed = kernel.isExact();
            for (const core::FeatureId sourceId : feature.sources) {
                const core::Feature* source = document.find(sourceId);
                const auto by = state.pressedBy.find(sourceId);
                if (source == nullptr || source->type != core::FeatureType::Form || !document.isActive(sourceId) ||
                    by == state.pressedBy.end()) {
                    allPressed = false;
                    break;
                }
                pressedEach += by->second;
            }
            const double pressedBefore = allPressed ? kernel.volume(result.shape) : 0.0;
            const auto told = [&] {
                if (bodyBefore > 0.0 && std::abs(kernel.volume(result.shape) - bodyBefore) < 1e-9 * bodyBefore) {
                    fail("the copies change nothing: they lie off the body. Try the other way (a negative spacing) "
                         "or another direction");
                }
                if (allPressed) {
                    const double expected = pressedEach * static_cast<double>(placements.size());
                    const double changed = kernel.volume(result.shape) - pressedBefore;
                    if (std::abs(changed - expected) > 1e-6 * pressedBefore + 1e-4 * std::abs(expected) + 1e-6) {
                        fail("a copy of a pressed shape does not lie wholly on the sheet (it is over the edge, over an "
                             "opening or in another copy): change the spacing, the count or the direction");
                    }
                }
            };
            if ((allRemove || allAdd) && placements.size() * repeated.size() >= 8) {
                std::vector<Shape> instances;
                bool moved = true;
                for (const core::Transform& placement : placements) {
                    for (const Tool& tool : repeated) {
                        const Shape instance = kernel.transformed(tool.shape, placement);
                        moved = moved && !instance.isNull();
                        instances.push_back(instance);
                    }
                }
                const Shape combined = !moved ? Shape()
                                       : allRemove ? kernel.cutAll(result.shape, instances)
                                                   : kernel.fuseAll(result.shape, instances);
                if (!combined.isNull()) {
                    result.shape = combined;
                    for (const Shape& instance : instances) {
                        tools[feature.id].push_back({instance, allRemove});
                    }
                    told();
                    continue;
                }
            }
            // What takes away first and then adds (a shape pressed into sheet: its opening, then
            // its walls), or adds first and then takes away (a boss with a hole): all that comes
            // first in one operation, then all that comes second. Instances that lie in each
            // other are not what a pattern is for, and are not told apart here.
            std::size_t turns = 0;
            for (std::size_t i = 1; i < repeated.size(); ++i) {
                turns += repeated[i].removes != repeated[i - 1].removes ? 1 : 0;
            }
            if (turns == 1 && placements.size() * repeated.size() >= 8) {
                std::vector<Shape> first, second;
                bool moved = true;
                for (const core::Transform& placement : placements) {
                    for (const Tool& tool : repeated) {
                        const Shape instance = kernel.transformed(tool.shape, placement);
                        moved = moved && !instance.isNull();
                        (tool.removes == repeated.front().removes ? first : second).push_back(instance);
                    }
                }
                const bool removesFirst = repeated.front().removes;
                const Shape half = !moved ? Shape()
                                   : removesFirst ? kernel.cutAll(result.shape, first) : kernel.fuseAll(result.shape, first);
                const Shape combined = half.isNull() ? Shape()
                                       : removesFirst ? kernel.fuseAll(half, second) : kernel.cutAll(half, second);
                if (!combined.isNull()) {
                    result.shape = combined;
                    // Remembered in the order a pattern of this pattern must apply them.
                    for (const Shape& instance : first) {
                        tools[feature.id].push_back({instance, removesFirst});
                    }
                    for (const Shape& instance : second) {
                        tools[feature.id].push_back({instance, !removesFirst});
                    }
                    told();
                    continue;
                }
            }
            for (const core::Transform& placement : placements) {
                for (const Tool& tool : repeated) {
                    const Shape moved = kernel.transformed(tool.shape, placement);
                    const Shape combined = moved.isNull() ? Shape()
                                           : tool.removes ? kernel.cut(result.shape, moved)
                                                          : kernel.fuse(result.shape, moved);
                    if (combined.isNull()) {
                        fail(kernel.isExact() ? "an instance could not be built" : noKernel);
                        complete = false;
                        break;
                    }
                    result.shape = combined;
                    tools[feature.id].push_back({moved, tool.removes});
                }
                if (!complete) {
                    break;
                }
            }
            if (complete) {
                told();
            }
            continue;
        }

        if (feature.type == core::FeatureType::Revolve) {
            const double pi = 3.14159265358979323846;
            const double degrees = param(feature, kParamAngle, 360.0);
            const bool removes = param(feature, kParamRevolveCut, 0.0) != 0.0;
            const core::Point2 axisPoint{param(feature, kParamAxisX, 0.0), param(feature, kParamAxisY, 0.0)};
            const core::Point2 axisDirection{param(feature, kParamAxisDirX, 0.0),
                                             param(feature, kParamAxisDirY, 1.0)};
            const std::vector<core::FeatureId> revolved = sketchesOf(feature);
            if (revolved.empty()) {
                fail("has no sketch");
                continue;
            }
            if (degrees <= 0.0 || degrees > 360.0 + 1e-9) {
                fail("the angle must be between 0 and 360 degrees");
                continue;
            }
            if (removes && result.shape.isNull()) {
                fail("there is no body to cut");
                continue;
            }
            double from = 0.0, to = degrees * pi / 180.0;
            if (param(feature, kParamSymmetric, 0.0) != 0.0) {
                from = -to / 2.0;
                to = to / 2.0;
            } else if (param(feature, kParamFlip, 0.0) != 0.0) {
                from = -to;
                to = 0.0;
            }
            for (const core::FeatureId sketchId : revolved) {
                const core::Feature* sketchFeature = document.find(sketchId);
                if (sketchFeature == nullptr || !sketchFeature->sketch) {
                    fail("its sketch no longer exists");
                    continue;
                }
                if (!document.isActive(sketchId)) {
                    fail("its sketch is suppressed or rolled back");
                    continue;
                }
                const core::Sketch& sketch = sketchOf(*sketchFeature);
                const std::vector<core::Profile> profiles = core::findProfiles(sketch);
                if (profiles.empty()) {
                    fail("the sketch has no closed profile");
                    continue;
                }
                const Shape solid = kernel.revolve(profiles, core::frameOf(sketch), axisPoint,
                                                   axisDirection, from, to);
                if (solid.isNull()) {
                    fail(kernel.isExact() ? "the kernel could not revolve the profile; it must lie on "
                                            "one side of the axis"
                                          : noKernel);
                    continue;
                }
                tools[feature.id].push_back({solid, removes});
                if (result.shape.isNull()) {
                    result.shape = solid;
                    continue;
                }
                const Shape combined = removes ? kernel.cut(result.shape, solid)
                                               : kernel.fuse(result.shape, solid);
                if (combined.isNull()) {
                    fail(removes ? "could not be cut from the body" : "could not be united with the body");
                } else {
                    result.shape = combined;
                }
            }
            continue;
        }

        const bool isCut = feature.type == core::FeatureType::Cut;
        if (feature.type != core::FeatureType::Extrude && !isCut) {
            continue;
        }

        const std::vector<core::FeatureId> sketchIds = sketchesOf(feature);
        const double depth = param(feature, kParamDepth, 0.0);
        const bool flip = param(feature, kParamFlip, 0.0) != 0.0;
        const bool through = isCut && param(feature, kParamThrough, 0.0) != 0.0;
        const bool symmetric = param(feature, kParamSymmetric, 0.0) != 0.0;
        if (sketchIds.empty()) {
            fail("has no sketch");
            continue;
        }
        if (depth <= 0.0 && !through) {
            fail("the depth must be greater than zero");
            continue;
        }
        if (isCut && result.shape.isNull()) {
            fail("there is no body to cut");
            continue;
        }

        for (const core::FeatureId sketchId : sketchIds) {
            const core::Feature* sketchFeature = document.find(sketchId);
            if (sketchFeature == nullptr || !sketchFeature->sketch) {
                fail("its sketch no longer exists");
                continue;
            }
            if (!document.isActive(sketchId)) {
                fail("its sketch is suppressed or rolled back");
                continue;
            }
            const core::Sketch& sketch = sketchOf(*sketchFeature);
            const std::vector<core::Profile> profiles = core::findProfiles(sketch);
            if (profiles.empty()) {
                fail("the sketch has no closed profile");
                continue;
            }

            // "Outward" is the side the sketched face looks to. An extrude
            // grows outward; a cut goes the other way, into the body.
            const double outward = sketch.flipped ? -1.0 : 1.0;
            const core::SketchFrame frame = core::frameOf(sketch);
            const auto sweep = [&](double direction, double length) {
                // Heights above the sketch plane.
                double from = direction > 0.0 ? 0.0 : -length;
                if (symmetric) {
                    from = -length / 2.0;
                }
                return kernel.extrude(profiles, frame, from, from + length);
            };

            if (!isCut) {
                const Shape solid = sweep(flip ? -outward : outward, depth);
                if (solid.isNull()) {
                    fail(kernel.isExact() ? "the kernel could not extrude the profile" : noKernel);
                    continue;
                }
                tools[feature.id].push_back({solid, false});
                if (result.shape.isNull()) {
                    result.shape = solid;
                    continue;
                }
                const Shape united = kernel.fuse(result.shape, solid);
                if (united.isNull()) {
                    fail("could not be united with the body");
                } else {
                    result.shape = united;
                }
                continue;
            }

            Shape tool;
            if (through) {
                tool = kernel.extrude(profiles, frame, -kThroughAll, kThroughAll);
            } else {
                tool = sweep(flip ? outward : -outward, depth);
            }
            if (tool.isNull()) {
                fail(kernel.isExact() ? "the kernel could not extrude the profile" : noKernel);
                continue;
            }
            Shape remaining = kernel.cut(result.shape, tool);
            if (remaining.isNull()) {
                fail("could not be cut from the body");
                continue;
            }
            // A sketch on a base plane does not say on which side the body
            // lies. If nothing was removed, the material is on the other side.
            const double before = kernel.volume(result.shape);
            if (!through && !flip && !symmetric &&
                std::abs(kernel.volume(remaining) - before) <= before * 1e-9) {
                const Shape otherTool = sweep(outward, depth);
                const Shape other = kernel.cut(result.shape, otherTool);
                if (!other.isNull()) {
                    remaining = other;
                    tool = otherTool;
                }
            }
            tools[feature.id].push_back({tool, true});
            if (kernel.isExact() && std::abs(kernel.volume(remaining) - before) <= before * 1e-9) {
                fail("the cut removes nothing: its profile does not meet the body");
            }
            result.shape = remaining;
        }
    }
    if (replaying) {
        // Nothing differed as far as the build went.
        restore(std::min(position, steps->size()));
        if (stopBefore == 0) {
            steps->resize(std::min(position, steps->size()));
        }
    }
    return result;
}

core::MemberProfile memberProfileOf(const core::Feature& feature) {
    core::MemberProfile profile;
    const int kind = static_cast<int>(std::lround(param(feature, kParamProfile, 0.0)));
    profile.kind = static_cast<core::MemberKind>(std::clamp(kind, 0, 4));
    profile.width = param(feature, kParamWidth, 40.0);
    profile.height = param(feature, kParamHeight, profile.width);
    profile.wall = param(feature, kParamWall, 3.0);
    return profile;
}

std::vector<core::CutRow> cutListOf(const core::Document& document) {
    std::vector<core::CutRow> rows;
    for (const core::Feature& feature : document.features()) {
        if (feature.type != core::FeatureType::StructuralMember || !document.isActive(feature.id)) {
            continue;
        }
        const core::MemberProfile profile = memberProfileOf(feature);
        const bool miter = param(feature, kParamMiter, 1.0) != 0.0;
        for (const core::FeatureId id : sketchesOf(feature)) {
            const core::Feature* sketch = document.find(id);
            if (sketch != nullptr && sketch->sketch && document.isActive(id)) {
                core::addToCutList(rows, core::membersOf(*sketch->sketch, profile, miter), profile);
            }
        }
    }
    return rows;
}

// Whether an outline crosses itself: strips of a flat sheet lying over each other.
bool crossesItself(const core::Loop& loop) {
    const std::vector<core::Point2> points = core::outline(loop);
    const std::size_t count = points.size();
    const auto turn = [](const core::Point2& a, const core::Point2& b, const core::Point2& c) {
        return (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
    };
    for (std::size_t i = 0; i < count; ++i) {
        const core::Point2& a = points[i];
        const core::Point2& b = points[(i + 1) % count];
        for (std::size_t j = i + 2; j < count; ++j) {
            if (i == 0 && j == count - 1) {
                continue;  // neighbours round the end
            }
            const core::Point2& c = points[j];
            const core::Point2& d = points[(j + 1) % count];
            const double scale = std::max({std::abs(b.x - a.x), std::abs(b.y - a.y), std::abs(d.x - c.x),
                                           std::abs(d.y - c.y), 1e-9});
            const double eps = 1e-7 * scale * scale;
            const double t1 = turn(a, b, c), t2 = turn(a, b, d), t3 = turn(c, d, a), t4 = turn(c, d, b);
            if (((t1 > eps && t2 < -eps) || (t1 < -eps && t2 > eps)) &&
                ((t3 > eps && t4 < -eps) || (t3 < -eps && t4 > eps))) {
                return true;
            }
            // Two sides on one line, running the same way and sharing a piece of it: the sheet
            // lies on the same side of both, so it lies there twice. (Running opposite ways they
            // are two pieces that only touch, as walls closed on each other do.)
            const double along = (b.x - a.x) * (d.x - c.x) + (b.y - a.y) * (d.y - c.y);
            if (std::abs(t1) <= eps && std::abs(t2) <= eps && along > 0.0) {
                const double length = std::hypot(b.x - a.x, b.y - a.y);
                if (length > 1e-9) {
                    const double from = ((c.x - a.x) * (b.x - a.x) + (c.y - a.y) * (b.y - a.y)) / length;
                    const double to = ((d.x - a.x) * (b.x - a.x) + (d.y - a.y) * (b.y - a.y)) / length;
                    if (std::min(length, to) - std::max(0.0, from) > 1e-6) {
                        return true;
                    }
                }
            }
        }
    }
    return false;
}

// The flat sheet of a bent body, by unfolding its shape: what the kernel
// makes of it, as a solid. Used where the sheet's own book-keeping cannot
// follow a cut (one that crosses a bend). Nothing when the kernel cannot
// unfold it into one piece.
// The bent body as it is unfolded: without what is pressed into it, which the
// flat sheet does not show. 'asBuilt' when nothing is.
// Makes a part ready for its body to be unfolded: takes the gussets off its walls (they are
// pressed in and do not unfold). Whether anything changed.
bool withoutGussets(core::Document& part) {
    bool any = false;
    const std::vector<core::Feature> features = part.features();
    for (const core::Feature& feature : features) {
        if (feature.type != core::FeatureType::EdgeFlange) {
            continue;
        }
        std::map<std::string, double> params = feature.params;
        bool changed = false;
        if (param(feature, kParamGussets, 0.0) >= 0.5) {
            params.erase(kParamGussets);
            changed = true;
        }
        // (Lips mitred to meet in a corner are two pieces in the body as it is: see where a wall's
        // mitres are cut.)
        if (changed) {
            part.setParams(feature.id, std::move(params));
            any = any || part.isActive(feature.id);
        }
    }
    return any;
}

Shape bentForUnfolding(Kernel& kernel, const core::Document& document, core::FeatureId before, const Shape& asBuilt) {
    core::Document bent = document;
    bool pressed = withoutGussets(bent);
    bool past = false;
    for (const core::Feature& feature : document.features()) {
        past = past || feature.id == before;
        if (past || feature.type == core::FeatureType::Form) {
            pressed = pressed || (!past && feature.type == core::FeatureType::Form && document.isActive(feature.id));
            bent.setSuppressed(feature.id, true);
        }
    }
    return pressed ? buildModel(kernel, bent).shape : asBuilt;
}

// Whether a sheet the kernel unfolded from a body holds what the body does. The flat sheet has
// the bent one's material but for what the bends take: along each bend line the bent sheet has
// angle x (radius + t/2) of length where the flat one has angle x (radius + K t). A body
// unfolded wrongly shows in that sum: with more than the body holds (a piece laid out twice) it
// is not to be used at all; with less ('less': a boss beside the sheet, a piece the kernel
// could not lay out) it is the sheet without that part.
bool unfoldingHolds(Kernel& kernel, const Shape& bent, const core::FlatDrawing& drawing, double thickness,
                    double kFactor, bool* less = nullptr) {
    if (!kernel.isExact() || drawing.outlines.empty()) {
        return true;
    }
    double inBends = 0.0;
    for (std::size_t i = 0; i < drawing.bendLines.size() && i < drawing.bends.size(); ++i) {
        const double length = std::hypot(drawing.bendLines[i][1].x - drawing.bendLines[i][0].x,
                                         drawing.bendLines[i][1].y - drawing.bendLines[i][0].y);
        inBends += drawing.bends[i].angle * 3.14159265358979323846 / 180.0 * length * thickness * thickness *
                   (0.5 - kFactor);
    }
    double flat = std::abs(core::area(drawing.outlines.front()));
    for (std::size_t i = 1; i < drawing.outlines.size(); ++i) {
        flat -= std::abs(core::area(drawing.outlines[i]));
    }
    flat *= thickness;
    const double whole = kernel.volume(bent);
    const double slack = 0.01 * whole + 0.5 * std::abs(inBends) + 1e-3;
    if (less != nullptr) {
        *less = flat < whole - inBends - slack;
    }
    return flat < whole - inBends + slack;
}

std::optional<Shape> flatOfBody(Kernel& kernel, const Shape& bent, double kFactor, bool& partial,
                                const PlateStart* start) {
    std::string reason;
    partial = false;
    auto unfolded = kernel.unfoldSheet(bent, kFactor, reason, false, start != nullptr ? &start->at : nullptr);
    if (unfolded && start != nullptr) {
        layWherePlateWas(*unfolded, *start);
    }
    if (!unfolded || unfolded->drawing.overlapping || unfolded->drawing.outlines.empty()) {
        return std::nullopt;
    }
    core::Profile profile;
    profile.outer = unfolded->drawing.outlines.front();
    profile.holes.assign(unfolded->drawing.outlines.begin() + 1, unfolded->drawing.outlines.end());
    const Shape flat = kernel.extrude({profile}, unfolded->frame, -unfolded->thickness, 0.0);
    if (flat.isNull()) {
        return std::nullopt;
    }
    if (!unfoldingHolds(kernel, bent, unfolded->drawing, unfolded->thickness, kFactor, &partial)) {
        return std::nullopt;
    }
    return flat;
}

// What of the region that 'rings' bound (even-odd: an outline, and the islands left standing in
// it) lies in the convex polygon 'within': as polygons without openings, each between two
// chains that run one way across the plane, so that none has a side lying on another of its own.
std::vector<std::vector<core::Point2>> partsWithin(const std::vector<std::vector<core::Point2>>& rings,
                                                   const std::vector<core::Point2>& within) {
    using Polygon = std::vector<core::Point2>;
    struct Side {
        core::Point2 p, q;
        bool fence = false;
    };
    std::vector<Side> sides;
    std::vector<double> stops;
    const auto take = [&](const Polygon& ring, bool fence) {
        for (std::size_t i = 0; i < ring.size(); ++i) {
            sides.push_back({ring[i], ring[(i + 1) % ring.size()], fence});
            stops.push_back(ring[i].x);
        }
    };
    for (const Polygon& ring : rings) {
        take(ring, false);
    }
    take(within, true);
    // Where a side of the outline crosses a side of the fence, the pieces change.
    for (const Side& a : sides) {
        for (const Side& b : sides) {
            if (a.fence || !b.fence) {
                continue;
            }
            const double ax = a.q.x - a.p.x, ay = a.q.y - a.p.y, bx = b.q.x - b.p.x, by = b.q.y - b.p.y;
            const double cross = ax * by - ay * bx;
            if (std::abs(cross) < 1e-14) {
                continue;
            }
            const double s = ((b.p.x - a.p.x) * by - (b.p.y - a.p.y) * bx) / cross;
            const double u = ((b.p.x - a.p.x) * ay - (b.p.y - a.p.y) * ax) / cross;
            if (s >= -1e-12 && s <= 1.0 + 1e-12 && u >= -1e-12 && u <= 1.0 + 1e-12) {
                stops.push_back(a.p.x + ax * s);
            }
        }
    }
    std::sort(stops.begin(), stops.end());
    std::vector<double> at;
    for (const double stop : stops) {
        if (at.empty() || stop - at.back() > 1e-9) {
            at.push_back(stop);
        }
    }
    struct Open {
        Polygon lower, upper;
    };
    std::vector<Open> open;
    std::vector<Polygon> parts;
    const auto close = [&](const Open& piece) {
        Polygon all = piece.lower;
        all.insert(all.end(), piece.upper.rbegin(), piece.upper.rend());
        // Without points that lie on each other or on the line between their neighbours.
        bool changed = true;
        while (changed && all.size() >= 3) {
            changed = false;
            for (std::size_t i = 0; i < all.size() && all.size() >= 3; ++i) {
                const core::Point2& a = all[(i + all.size() - 1) % all.size()];
                const core::Point2& b = all[i];
                const core::Point2& c = all[(i + 1) % all.size()];
                const double ab = std::hypot(b.x - a.x, b.y - a.y), bc = std::hypot(c.x - b.x, c.y - b.y);
                if (ab < 1e-9 || bc < 1e-9 ||
                    (std::abs((b.x - a.x) * (c.y - b.y) - (b.y - a.y) * (c.x - b.x)) < 1e-9 * ab * bc &&
                     (b.x - a.x) * (c.x - b.x) + (b.y - a.y) * (c.y - b.y) > 0.0)) {
                    all.erase(all.begin() + static_cast<std::ptrdiff_t>(i));
                    changed = true;
                    break;
                }
            }
        }
        double twice = 0.0;
        for (std::size_t i = 0; i < all.size(); ++i) {
            const core::Point2& a = all[i];
            const core::Point2& b = all[(i + 1) % all.size()];
            twice += a.x * b.y - b.x * a.y;
        }
        if (all.size() >= 3 && std::abs(twice) > 2e-9) {
            parts.push_back(all);
        }
    };
    for (std::size_t k = 0; k + 1 < at.size(); ++k) {
        const double u0 = at[k], u1 = at[k + 1], middle = (u0 + u1) / 2.0;
        struct Crossing {
            double at0, at1, mid;
            bool fence;
        };
        std::vector<Crossing> crossings;
        for (const Side& side : sides) {
            if ((side.p.x < middle) == (side.q.x < middle)) {
                continue;
            }
            const auto height = [&](double u) { return side.p.y + (side.q.y - side.p.y) * (u - side.p.x) / (side.q.x - side.p.x); };
            crossings.push_back({height(u0), height(u1), height(middle), side.fence});
        }
        std::sort(crossings.begin(), crossings.end(), [](const Crossing& a, const Crossing& b) { return a.mid < b.mid; });
        bool inOutline = false, inFence = false;
        std::vector<Open> next;
        for (std::size_t e = 0; e + 1 < crossings.size(); ++e) {
            (crossings[e].fence ? inFence : inOutline) = !(crossings[e].fence ? inFence : inOutline);
            const Crossing& low = crossings[e];
            const Crossing& high = crossings[e + 1];
            if (!inOutline || !inFence || high.mid - low.mid < 1e-9) {
                continue;
            }
            // Carried on from the slice before, where it ended between these same two sides.
            bool joined = false;
            for (std::size_t o = 0; o < open.size() && !joined; ++o) {
                if (std::abs(open[o].lower.back().y - low.at0) < 1e-7 && std::abs(open[o].upper.back().y - high.at0) < 1e-7) {
                    Open piece = open[o];
                    open.erase(open.begin() + static_cast<std::ptrdiff_t>(o));
                    piece.lower.push_back({u1, low.at1});
                    piece.upper.push_back({u1, high.at1});
                    next.push_back(piece);
                    joined = true;
                }
            }
            if (!joined) {
                next.push_back({{{u0, low.at0}, {u1, low.at1}}, {{u0, high.at0}, {u1, high.at1}}});
            }
        }
        for (const Open& piece : open) {
            close(piece);
        }
        open = std::move(next);
    }
    for (const Open& piece : open) {
        close(piece);
    }
    return parts;
}

// A cut drawn on the flat sheet, made in the bent part: each of its outlines lies on a flat piece
// of the sheet (a part of the plate, or the straight part of a wall), and is cut through the
// sheet where that piece stands once bent. One that lies across a bend, or off the sheet, is
// counted in 'lost'. Returns the body with the cuts, or a null shape when the kernel fails.
Shape cutMadeFlat(Kernel& kernel, const core::Document& document, const core::Feature& feature, const Flange& flange,
                  const Shape& body, int& lost, const core::Transform* copy) {
    Shape result = body;
    // A pattern or mirror made on the flat sheet: each of its cuts again where an instance lies there.
    if (feature.type == core::FeatureType::LinearPattern || feature.type == core::FeatureType::CircularPattern ||
        feature.type == core::FeatureType::Mirror) {
        std::string unused;
        const std::vector<core::Transform> placements = patternPlacements(feature, unused);
        for (const core::FeatureId sourceId : feature.sources) {
            const core::Feature* source = document.find(sourceId);
            if (source == nullptr || !document.isActive(sourceId) || param(*source, core::kParamOnFlat, 0.0) == 0.0) {
                continue;
            }
            for (const core::Transform& placement : placements) {
                const core::Transform whole = copy != nullptr ? *copy * placement : placement;
                result = cutMadeFlat(kernel, document, *source, flange, result, lost, &whole);
                if (result.isNull()) {
                    return result;
                }
            }
        }
        return result;
    }
    if (feature.type != core::FeatureType::Cut) {
        return result;
    }
    const double t = flange.thickness;
    const std::array<double, 3> up = flange.frame.normal;
    for (const core::FeatureId sketchId : sketchesOf(feature)) {
        const core::Feature* drawn = document.find(sketchId);
        if (drawn == nullptr || !drawn->sketch) {
            continue;
        }
        const core::Sketch& sketch = *drawn->sketch;
        core::SketchFrame cut = core::frameOf(sketch);
        if (copy != nullptr) {
            const std::array<double, 3> origin = copy->apply(cut.origin);
            const std::array<double, 3> alongX = copy->apply(add3(cut.origin, cut.x, 1.0));
            const std::array<double, 3> alongY = copy->apply(add3(cut.origin, cut.y, 1.0));
            const auto moved = core::makeFrame(origin, {alongX[0] - origin[0], alongX[1] - origin[1], alongX[2] - origin[2]},
                                               {alongY[0] - origin[0], alongY[1] - origin[1], alongY[2] - origin[2]});
            if (!moved) {
                continue;
            }
            cut = *moved;
        }
        // A sheet drawn from its edge lies flat along its first piece, seen from the side of
        // its thickness: there a point is told by how far along the sheet and how deep it lies.
        const std::array<double, 3> flatUp = flange.section ? inPlane(flange.frame, flange.section->side) : up;
        const std::array<double, 3> stripFrom = flange.section ? flange.frame.point(flange.section->start) : flange.frame.origin;
        const std::array<double, 3> stripAlong = flange.section ? inPlane(flange.frame, flange.section->along) : flange.frame.x;
        if (std::abs(std::abs(dot3(cut.normal, flatUp)) - 1.0) > 1e-6) {
            lost += static_cast<int>(core::findProfiles(sketch).size());
            continue;
        }
        using Polygon = std::vector<core::Point2>;
        const core::Feature* base = flange.feature;
        const double kFactor = base != nullptr ? param(*base, kParamKFactor, 0.44) : 0.44;

        // Every wall: where it lies in the flat sheet, bend and all.
        struct WallPlace {
            const Flange::Edge* end = nullptr;
            double length = 0.0, radius = 0.0, neutral = 0.0, allowance = 0.0;
            core::Point2 along;
            std::array<double, 3> run{};
            double x(const core::Point2& p) const { return (p.x - end->fp.x) * along.x + (p.y - end->fp.y) * along.y; }
            double y(const core::Point2& p) const { return (p.x - end->fp.x) * end->fout.x + (p.y - end->fp.y) * end->fout.y; }
            core::Point2 at(double x, double y) const {
                return {end->fp.x + along.x * x + end->fout.x * y, end->fp.y + along.y * x + end->fout.y * y};
            }
            // How far along its edge the wall reaches where it leaves its bend (mitred ends make
            // its free end shorter than that), and its straight part.
            double x0 = 0.0, x1 = 0.0;
            Polygon straight;
            Polygon rect(double y0, double y1) const { return {at(x0, y0), at(x1, y0), at(x1, y1), at(x0, y1)}; }
        };
        std::vector<WallPlace> wallPlaces;
        for (const auto& [wallId, end] : flange.ends) {
            const core::Feature* made = document.find(wallId);
            WallPlace wall;
            wall.end = &end;
            wall.length = std::hypot(end.fq.x - end.fp.x, end.fq.y - end.fp.y);
            const std::array<double, 3> reach = {end.q[0] - end.p[0], end.q[1] - end.p[1], end.q[2] - end.p[2]};
            const double span = std::sqrt(dot3(reach, reach));
            // (A rolled edge has no straight part, only its bend: it is a wall all the same.)
            if (made == nullptr || wall.length < 1e-9 || span < 1e-9) {
                continue;
            }
            wall.along = {(end.fq.x - end.fp.x) / wall.length, (end.fq.y - end.fp.y) / wall.length};
            wall.run = {reach[0] / span, reach[1] / span, reach[2] / span};
            wall.radius = param(*made, kParamRadius, t);
            wall.neutral = wall.radius + kFactor * t;
            wall.allowance = wall.neutral * param(*made, kParamAngle, 90.0) * 3.14159265358979323846 / 180.0;
            wall.x1 = wall.length;
            const auto flanks = flange.sides.find(wallId);
            if (flanks != flange.sides.end()) {
                wall.x0 = std::min(0.0, wall.x(flanks->second[0].fp));
                wall.x1 = std::max(wall.length, wall.x(flanks->second[1].fq));
            }
            wall.straight = {wall.at(wall.x0, -end.flat), wall.at(wall.x1, -end.flat), wall.at(wall.length, 0.0), wall.at(0.0, 0.0)};
            wallPlaces.push_back(wall);
        }
        // Each outline, and once more where it could not be made on a wall drawn up from a round
        // edge: then with what is too fine for the kernel in its pieces left out (see 'loose') and
        // with their smooth sides in short straight ones.
        const std::vector<core::Profile> outlines = core::findProfiles(sketch);
        bool again = false;
        for (std::size_t at = 0; at < outlines.size(); at += again ? 0 : 1) {
            const core::Profile& profile = outlines[at];
            const double loose = again ? 0.03 : 0.0;
            again = false;
            // The outline where it lies in the flat sheet.
            const auto flatOf = [&](const core::Point2& p) {
                const std::array<double, 3> at = cut.point(p);
                if (!flange.section) {
                    return flange.frame.project(at);
                }
                const std::array<double, 3> from = {at[0] - stripFrom[0], at[1] - stripFrom[1], at[2] - stripFrom[2]};
                return core::Point2{dot3(from, stripAlong), flange.frame.height(at) - flange.from};
            };
            std::vector<core::Point2> around;
            for (const core::Point2& p : core::outline(profile.outer)) {
                around.push_back(flatOf(p));
            }
            if (profile.outer.isCircle) {
                around.clear();
                for (int k = 0; k < 24; ++k) {
                    const double a = 2.0 * 3.14159265358979323846 * k / 24.0;
                    around.push_back(flatOf({profile.outer.center.x + profile.outer.radius * std::cos(a),
                                             profile.outer.center.y + profile.outer.radius * std::sin(a)}));
                }
            }
            // On a wall a cut cannot follow into the bent part: made in the flat pattern only, and said so.
            {
                bool onUnfollowed = false;
                for (const auto& strip : flange.unfollowed) {
                    double lowX = 1e300, highX = -1e300, lowY = 1e300, highY = -1e300;
                    for (const core::Point2& p : around) {
                        lowX = std::min(lowX, p.x);
                        highX = std::max(highX, p.x);
                        lowY = std::min(lowY, p.y);
                        highY = std::max(highY, p.y);
                    }
                    onUnfollowed = onUnfollowed || (lowX < strip[1].x - 1e-6 && highX > strip[0].x + 1e-6 &&
                                                    lowY < strip[1].y - 1e-6 && highY > strip[0].y + 1e-6);
                }
                if (onUnfollowed) {
                    ++lost;
                    continue;
                }
            }
            // Carried by a movement of the plane: 'place' says where a point of the flat sheet lands
            // in the frame the cut is made in.
            const auto carried = [&](const auto& place) {
                const auto moved = [&](core::Loop loop, bool mirrored) {
                    loop.center = place(flatOf(loop.center));
                    for (core::Point2& p : loop.points) {
                        p = place(flatOf(p));
                    }
                    for (core::LoopEdge& edge : loop.edges) {
                        if (edge.isArc) {
                            edge.center = place(flatOf(edge.center));
                            edge.counterClockwise = edge.counterClockwise != mirrored;
                        }
                    }
                    return loop;
                };
                const core::Point2 o = place(flatOf({0.0, 0.0}));
                const core::Point2 ex = place(flatOf({1.0, 0.0}));
                const core::Point2 ey = place(flatOf({0.0, 1.0}));
                const bool mirrored = (ex.x - o.x) * (ey.y - o.y) - (ex.y - o.y) * (ey.x - o.x) < 0.0;
                // Seen from the other side an outline runs the other way round: it is walked
                // backwards then, so that the outline and its islands keep their sense.
                const auto turned = [&](core::Loop loop) {
                    if (!mirrored || loop.isCircle) {
                        return loop;
                    }
                    const std::size_t count = loop.points.size();
                    core::Loop back = loop;
                    for (std::size_t j = 0; j < count; ++j) {
                        back.points[j] = loop.points[count - 1 - j];
                        if (loop.edges.size() == count) {
                            back.edges[j] = loop.edges[(2 * count - 2 - j) % count];
                            back.edges[j].counterClockwise = !back.edges[j].counterClockwise;
                        }
                    }
                    return back;
                };
                core::Profile there;
                there.outer = turned(moved(profile.outer, mirrored));
                for (const core::Loop& island : profile.holes) {
                    there.holes.push_back(turned(moved(island, mirrored)));
                }
                return there;
            };
            // A wall drawn up from a round edge is stretched sheet: what is drawn on it flat has
            // no one place in the bent part.
            bool onRing = false;
            for (const Flange::Ring& ring : flange.rings) {
                const auto within = [&](const core::Point2& p) {
                    const double far = std::hypot(p.x - ring.centre.x, p.y - ring.centre.y);
                    if (far < ring.inner + 1e-6 || far > ring.outer - 1e-6) {
                        return false;
                    }
                    if (std::abs(ring.swept) > 2.0 * 3.14159265358979323846 - 1e-6) {
                        return true;
                    }
                    double turned = std::atan2(p.y - ring.centre.y, p.x - ring.centre.x) - ring.from;
                    const double whole = 2.0 * 3.14159265358979323846;
                    turned = ring.swept > 0.0 ? std::fmod(std::fmod(turned, whole) + whole, whole)
                                              : -std::fmod(std::fmod(-turned, whole) + whole, whole);
                    return std::abs(turned) < std::abs(ring.swept);
                };
                // A point of the outline on the ring, or a point of the ring in the outline.
                for (std::size_t k = 0; k < around.size() && !onRing; ++k) {
                    const core::Point2& a = around[k];
                    const core::Point2& b = around[(k + 1) % around.size()];
                    const int steps = std::max(1, static_cast<int>(std::hypot(b.x - a.x, b.y - a.y) / 0.5));
                    for (int step = 0; step < steps && !onRing; ++step) {
                        onRing = within({a.x + (b.x - a.x) * step / steps, a.y + (b.y - a.y) * step / steps});
                    }
                }
                core::Profile drawnFlat;
                drawnFlat.outer.points = around;
                for (int k = 0; k < 360 && !onRing; ++k) {
                    const double a = ring.from + ring.swept * (k + 0.5) / 360.0;
                    const double middle = (ring.inner + ring.outer) / 2.0;
                    const core::Point2 p{ring.centre.x + middle * std::cos(a), ring.centre.y + middle * std::sin(a)};
                    onRing = core::insideProfile(drawnFlat, p);
                }
            }
            Shape tool;
            // On a part of the plate: between the same bend lines, carried by the same bends.
            const std::size_t bends = flange.bends.size();
            for (std::size_t mask = 0; mask < (std::size_t{1} << bends) && tool.isNull() && !flange.section; ++mask) {
                bool on = !onRing;
                // Where a wall begins the plate has ended, though its sketched outline goes on
                // (a wall set into the plate takes its bend out of it).
                for (const WallPlace& wall : wallPlaces) {
                    double lowAlong = 1e300, highAlong = -1e300, lowBack = 1e300, highBack = -1e300;
                    for (const core::Point2& p : around) {
                        lowAlong = std::min(lowAlong, wall.x(p));
                        highAlong = std::max(highAlong, wall.x(p));
                        lowBack = std::min(lowBack, wall.y(p));
                        highBack = std::max(highBack, wall.y(p));
                    }
                    on = on && !(highAlong > wall.x0 + 1e-9 && lowAlong < wall.x1 - 1e-9 && highBack > -wall.end->flat - wall.allowance + 1e-9 &&
                                 lowBack < -1e-9);
                }
                for (const core::Point2& p : around) {
                    if (!on) {
                        break;
                    }
                    bool inPlate = false;
                    for (const core::Profile& plate : flange.plate) {
                        inPlate = inPlate || core::insideProfile(plate, p);
                    }
                    on = on && inPlate;
                    for (std::size_t k = 0; k < bends && on; ++k) {
                        on = sideOf(flange.bends[k], p) == (((mask >> k) & 1U) != 0 ? 1 : -1);
                    }
                    if (!on) {
                        break;
                    }
                }
                if (!on) {
                    continue;
                }
                core::Transform where;
                for (std::size_t k = 0; k < bends; ++k) {
                    if ((mask >> k) & 1U) {
                        where = flange.bends[k].motion * where;
                    }
                }
                const Shape prism = kernel.extrude({carried([](const core::Point2& p) { return p; })}, flange.frame,
                                                   std::min(flange.from, flange.to) - 1e-3,
                                                   std::max(flange.from, flange.to) + 1e-3);
                tool = prism.isNull() || bends == 0 ? prism : kernel.transformed(prism, where);
            }
            // On the straight part of a wall: as far along its end and back from it as in the flat sheet.
            for (auto wall = flange.ends.begin(); wall != flange.ends.end() && tool.isNull(); ++wall) {
                const Flange::Edge& end = wall->second;
                const double length = std::hypot(end.fq.x - end.fp.x, end.fq.y - end.fp.y);
                if (length < 1e-9 || end.flat < 1e-9) {
                    continue;
                }
                const core::Point2 along{(end.fq.x - end.fp.x) / length, (end.fq.y - end.fp.y) / length};
                bool on = true;
                for (const core::Point2& p : around) {
                    const double x = (p.x - end.fp.x) * along.x + (p.y - end.fp.y) * along.y;
                    const double y = (p.x - end.fp.x) * end.fout.x + (p.y - end.fp.y) * end.fout.y;
                    on = on && x > 1e-6 && x < length - 1e-6 && y < -1e-6 && y > -end.flat + 1e-6;
                }
                if (!on) {
                    continue;
                }
                const std::array<double, 3> reach = {end.q[0] - end.p[0], end.q[1] - end.p[1], end.q[2] - end.p[2]};
                const double span = std::sqrt(dot3(reach, reach));
                if (span < 1e-9) {
                    continue;
                }
                const std::array<double, 3> run = {(end.q[0] - end.p[0]) / span, (end.q[1] - end.p[1]) / span,
                                                   (end.q[2] - end.p[2]) / span};
                const auto face = core::makeFrame(end.p, run, end.out);
                if (!face) {
                    continue;
                }
                const double rise = dot3(face->normal, end.up) >= 0.0 ? 1.0 : -1.0;
                const core::Profile there = carried([&](const core::Point2& p) {
                    const double x = (p.x - end.fp.x) * along.x + (p.y - end.fp.y) * along.y;
                    const double y = (p.x - end.fp.x) * end.fout.x + (p.y - end.fp.y) * end.fout.y;
                    return face->project(add3(add3(end.p, run, x), end.out, y));
                });
                tool = kernel.extrude({there}, *face, std::min(0.0, rise * t) - 1e-3, std::max(0.0, rise * t) + 1e-3);
            }
            if (!tool.isNull()) {
                const Shape less = kernel.cut(result, tool);
                if (less.isNull()) {
                    return Shape{};
                }
                result = less;
                continue;
            }
            // Anywhere else in the sheet: across bends, on a sheet drawn from its edge, partly off
            // the sheet, with islands left standing. Each flat piece of the sheet is cut with what
            // of the outline lies on it, each bend with what lies in it, rolled round as the sheet is.
            using Polygon = std::vector<core::Point2>;
            // The circles the outline's round sides lie on, in the flat sheet: a middle and a radius.
            std::vector<std::pair<core::Point2, double>> rounds;
            const auto ringOf = [&](const core::Loop& loop) {
                Polygon ring;
                if (loop.isCircle) {
                    // In as many short sides as keep them within five thousandths of the circle.
                    const double pi = 3.14159265358979323846;
                    const int sides = loop.radius > 0.005
                                          ? std::min(360, std::max(96, static_cast<int>(std::ceil(pi / std::acos(1.0 - 0.005 / loop.radius)))))
                                          : 96;
                    for (int k = 0; k < sides; ++k) {
                        const double a = 2.0 * pi * k / sides;
                        ring.push_back(flatOf({loop.center.x + loop.radius * std::cos(a), loop.center.y + loop.radius * std::sin(a)}));
                    }
                    rounds.push_back({flatOf(loop.center), loop.radius});
                } else {
                    // Its arcs in sides as short as keep them within five thousandths too.
                    double largest = 0.0;
                    for (std::size_t k = 0; k < loop.points.size() && k < loop.edges.size(); ++k) {
                        if (loop.edges[k].isArc) {
                            const double radius = std::hypot(loop.points[k].x - loop.edges[k].center.x,
                                                             loop.points[k].y - loop.edges[k].center.y);
                            largest = std::max(largest, radius);
                            rounds.push_back({flatOf(loop.edges[k].center), radius});
                        }
                    }
                    const double chord = largest > 0.005 ? std::clamp(2.0 * std::acos(1.0 - 0.005 / largest), 0.01, 0.1) : 0.1;
                    for (const core::Point2& p : core::outline(loop, chord)) {
                        ring.push_back(flatOf(p));
                    }
                }
                return ring;
            };
            std::vector<Polygon> rings = {ringOf(profile.outer)};
            std::vector<bool> ringRound = {profile.outer.isCircle};  // a circle, drawn here in many short sides
            std::vector<core::Point2> ringMiddle = {profile.outer.isCircle ? flatOf(profile.outer.center) : core::Point2{}};
            std::vector<double> ringRadius = {profile.outer.radius};
            for (const core::Loop& island : profile.holes) {
                rings.push_back(ringOf(island));
                ringRound.push_back(island.isCircle);
                ringMiddle.push_back(island.isCircle ? flatOf(island.center) : core::Point2{});
                ringRadius.push_back(island.radius);
            }
            const auto areaOf = [](const Polygon& polygon) {
                double twice = 0.0;
                for (std::size_t k = 0; k < polygon.size(); ++k) {
                    const core::Point2& a = polygon[k];
                    const core::Point2& b = polygon[(k + 1) % polygon.size()];
                    twice += a.x * b.y - b.x * a.y;
                }
                return twice / 2.0;
            };
            // What of a convex polygon lies where 'side' is not negative ('side' is linear across the plane).
            const auto clipped = [](const Polygon& polygon, const auto& side) {
                Polygon kept;
                for (std::size_t k = 0; k < polygon.size(); ++k) {
                    const core::Point2& a = polygon[k];
                    const core::Point2& b = polygon[(k + 1) % polygon.size()];
                    const double sa = side(a), sb = side(b);
                    if (sa >= 0.0) {
                        kept.push_back(a);
                    }
                    if ((sa > 0.0 && sb < 0.0) || (sa < 0.0 && sb > 0.0)) {
                        const double u = sa / (sa - sb);
                        kept.push_back({a.x + (b.x - a.x) * u, a.y + (b.y - a.y) * u});
                    }
                }
                return kept;
            };
            // ... and what of one lies in another.
            const auto clippedBy = [&](Polygon polygon, const Polygon& other) {
                const double way = areaOf(other) >= 0.0 ? 1.0 : -1.0;
                for (std::size_t k = 0; k < other.size() && polygon.size() >= 3; ++k) {
                    const core::Point2 a = other[k], b = other[(k + 1) % other.size()];
                    polygon = clipped(polygon, [&](const core::Point2& p) {
                        return way * ((b.x - a.x) * (p.y - a.y) - (b.y - a.y) * (p.x - a.x));
                    });
                }
                return polygon;
            };
            double lowX = 1e300, lowY = 1e300, highX = -1e300, highY = -1e300;
            for (const core::Point2& p : rings.front()) {
                lowX = std::min(lowX, p.x);
                lowY = std::min(lowY, p.y);
                highX = std::max(highX, p.x);
                highY = std::max(highY, p.y);
            }
            const Polygon box = {{lowX - 1.0, lowY - 1.0}, {highX + 1.0, lowY - 1.0}, {highX + 1.0, highY + 1.0}, {lowX - 1.0, highY + 1.0}};
            const auto areaIn = [&](const Polygon& within) {
                double area = 0.0;
                if (within.size() >= 3) {
                    for (const Polygon& part : partsWithin(rings, within)) {
                        area += std::abs(areaOf(part));
                    }
                }
                return area;
            };
            const double all = areaIn(box);

            std::vector<Shape> tools;
            bool failed = false;
            // A wall drawn up from a round edge: the sheet is turned about the middle of the edge.
            // Its straight part, standing square to the plate, is a piece of a tube: what is drawn
            // on it in the flat sheet is found by how far round the edge and how far up the wall
            // it lies, and is cut there. In its bend, and in a wall that leans, the sheet is
            // stretched in two ways at once: an outline that reaches there stays in the flat pattern.
            std::vector<Shape> ringFences;  // where rings lie in the plate's plane: no plate there
            std::vector<std::array<double, 3>> probes;  // places in the sheet that the pieces of round walls take away
            double onRings = 0.0;           // how much of the outline lies on rings, roughly
            if (onRing && (flange.section || !flange.bends.empty())) {
                ++lost;
                continue;
            }
            for (std::size_t which = 0; onRing && !failed && which < flange.rings.size(); ++which) {
                const Flange::Ring& ring = flange.rings[which];
                const double pi = 3.14159265358979323846;
                const double width = ring.allowance + ring.flat;
                const double span = std::min(std::abs(ring.swept), 2.0 * pi);
                const double way = ring.swept >= 0.0 ? 1.0 : -1.0;
                // How far round the edge a point of the flat sheet lies, from where the edge begins.
                const auto roundOf = [&](const core::Point2& p) {
                    const double turned = way * (std::atan2(p.y - ring.centre.y, p.x - ring.centre.x) - ring.from);
                    return std::fmod(std::fmod(turned, 2.0 * pi) + 2.0 * pi, 2.0 * pi);
                };
                // Where round the edge the outline changes: its corners (of a circle only where it
                // turns back), where it crosses the ends of the wall's parts, and even steps.
                std::vector<double> stops = {0.0, span};
                const double step = std::min(3.0 * pi / 180.0, std::sqrt(0.2 / std::max(ring.outer, 1.0)));
                const int steps = std::max(1, static_cast<int>(std::ceil(span / step)));
                for (int k = 1; k < steps; ++k) {
                    stops.push_back(span * k / steps);
                }
                // The circles about the edge's middle where the wall changes: the edge itself, the
                // end of its bend (and a quarter turn round it, where a longer bend is taken in
                // two), the wall's end.
                const double quarterOut =
                    ring.bendAngle > 1e-9 ? ring.allowance * std::min(1.0, (pi / 2.0) / ring.bendAngle) : ring.allowance;
                const std::vector<double> lines = {ring.edgeRadius, ring.edgeRadius + ring.out * quarterOut,
                                                   ring.edgeRadius + ring.out * ring.allowance, ring.edgeRadius + ring.out * width};
                for (std::size_t which2 = 0; which2 < rings.size(); ++which2) {
                    if (ringRound[which2]) {
                        // A circle as it is: where a ray from the middle only touches it, and where
                        // it crosses those circles.
                        const double mx = ringMiddle[which2].x - ring.centre.x, my = ringMiddle[which2].y - ring.centre.y;
                        const double apart = std::hypot(mx, my), own = ringRadius[which2];
                        const core::Point2 towards = apart > 1e-9 ? core::Point2{mx / apart, my / apart} : core::Point2{1.0, 0.0};
                        const auto at = [&](double aside, double far) {
                            const double c = std::cos(aside), s = std::sin(aside);
                            return roundOf({ring.centre.x + far * (towards.x * c - towards.y * s),
                                            ring.centre.y + far * (towards.x * s + towards.y * c)});
                        };
                        if (apart > own + 1e-9) {
                            const double aside = std::asin(own / apart);
                            stops.push_back(at(aside, apart));
                            stops.push_back(at(-aside, apart));
                        }
                        for (const double far : lines) {
                            if (far > 1e-9 && apart > 1e-9 && apart < far + own && apart > std::abs(far - own)) {
                                const double aside =
                                    std::acos(std::clamp((apart * apart + far * far - own * own) / (2.0 * apart * far), -1.0, 1.0));
                                stops.push_back(at(aside, far));
                                stops.push_back(at(-aside, far));
                            }
                        }
                    }
                    const Polygon& outline = rings[which2];
                    for (std::size_t k = 0; !ringRound[which2] && k < outline.size(); ++k) {
                        const core::Point2& p = outline[k];
                        const core::Point2& q = outline[(k + 1) % outline.size()];
                        const core::Point2& before = outline[(k + outline.size() - 1) % outline.size()];
                        const auto sweep = [&](const core::Point2& a, const core::Point2& b) {
                            return (a.x - ring.centre.x) * (b.y - ring.centre.y) - (a.y - ring.centre.y) * (b.x - ring.centre.x);
                        };
                        if (!ringRound[which2] || sweep(before, p) * sweep(p, q) <= 0.0) {
                            stops.push_back(roundOf(p));
                        }
                        for (const double far : lines) {
                            // Where the side p-q is 'far' from the middle.
                            const double ex = q.x - p.x, ey = q.y - p.y, px = p.x - ring.centre.x, py = p.y - ring.centre.y;
                            const double a = ex * ex + ey * ey, b = 2.0 * (px * ex + py * ey), c = px * px + py * py - far * far;
                            const double under = b * b - 4.0 * a * c;
                            if (a < 1e-18 || under < 0.0 || far <= 0.0) {
                                continue;
                            }
                            for (const double sign : {-1.0, 1.0}) {
                                const double u = (-b + sign * std::sqrt(under)) / (2.0 * a);
                                if (u >= 0.0 && u <= 1.0) {
                                    stops.push_back(roundOf({p.x + ex * u, p.y + ey * u}));
                                }
                            }
                        }
                    }
                }
                // (And at each third of the way round: no piece of the wall is taken wider.)
                stops.push_back(2.0 * pi / 3.0);
                stops.push_back(4.0 * pi / 3.0);
                std::sort(stops.begin(), stops.end());
                std::vector<double> at;
                for (const double stop : stops) {
                    if (stop <= span + 1e-12 && (at.empty() || stop - at.back() > 1e-6)) {
                        at.push_back(std::min(stop, span));
                    }
                }
                // What of the ray from the middle at 'round' lies in the outline, as stretches along
                // the wall (from the edge of the plate), kept to 'from'..'to'.
                const auto stretches = [&](double round, double from, double to) {
                    const double angle = ring.from + way * round;
                    const double dx = std::cos(angle), dy = std::sin(angle);
                    std::vector<double> far;
                    for (std::size_t which2 = 0; which2 < rings.size(); ++which2) {
                        const Polygon& outline = rings[which2];
                        if (ringRound[which2]) {
                            // A circle as it is, not as its many sides.
                            const double mx = ringMiddle[which2].x - ring.centre.x, my = ringMiddle[which2].y - ring.centre.y;
                            const double along = mx * dx + my * dy;
                            const double under = along * along - (mx * mx + my * my - ringRadius[which2] * ringRadius[which2]);
                            if (under > 0.0) {
                                for (const double sign : {-1.0, 1.0}) {
                                    if (along + sign * std::sqrt(under) > 0.0) {
                                        far.push_back(along + sign * std::sqrt(under));
                                    }
                                }
                            }
                            continue;
                        }
                        for (std::size_t k = 0; k < outline.size(); ++k) {
                            const double px = outline[k].x - ring.centre.x, py = outline[k].y - ring.centre.y;
                            const double ex = outline[(k + 1) % outline.size()].x - outline[k].x;
                            const double ey = outline[(k + 1) % outline.size()].y - outline[k].y;
                            const double cross = ex * dy - ey * dx;
                            if (std::abs(cross) < 1e-14) {
                                continue;
                            }
                            const double u = -(px * dy - py * dx) / cross;
                            const double reach = (px + ex * u) * dx + (py + ey * u) * dy;
                            if (u >= 0.0 && u < 1.0 && reach > 0.0) {
                                far.push_back(reach);
                            }
                        }
                    }
                    std::sort(far.begin(), far.end());
                    if (far.size() % 2 == 1) {
                        far.insert(far.begin(), 0.0);  // the middle itself lies in the outline
                    }
                    std::vector<std::array<double, 2>> found;
                    for (std::size_t k = 0; k + 1 < far.size(); k += 2) {
                        double low = ring.out * (far[k] - ring.edgeRadius), high = ring.out * (far[k + 1] - ring.edgeRadius);
                        if (low > high) {
                            std::swap(low, high);
                        }
                        low = std::max(low, from);
                        high = std::min(high, to);
                        if (high - low > 1e-9) {
                            found.push_back({low, high});
                        }
                    }
                    std::sort(found.begin(), found.end());
                    return found;
                };
                // Does the outline reach this wall at all, and where?
                bool inBend = false, onWall = false;
                for (std::size_t k = 0; k + 1 < at.size(); ++k) {
                    const double middle = (at[k] + at[k + 1]) / 2.0;
                    inBend = inBend || !stretches(middle, 1e-6, ring.allowance - 1e-6).empty();
                    onWall = onWall || !stretches(middle, ring.allowance, width).empty();
                }
                if (!inBend && !onWall) {
                    continue;
                }
                if (!ring.made) {
                    failed = true;
                    break;
                }
                // The wall in pieces, each of one kind: its bend is a piece of a ring (the bend's own
                // circle run round the edge's middle), its straight part a piece of a tube when the
                // wall stands square to the plate and of a cone when it leans. A place of the flat
                // sheet lies as far round the middle as it did, and as far round the bend, or up the
                // wall, as it lay out from the edge. (A bend of more than a quarter turn is taken
                // in two, where the ring's own map begins again.)
                struct Zone {
                    double from, to;  // out from the edge, in the flat sheet
                    Kernel::RolledOn::Kind kind;
                    double low, high;  // round the bend (radians) or up the slope, at 'from' and at 'to'
                    bool lying = false;  // a wall folded right back over the plate: flat, a thickness and a bend above it
                };
                std::vector<Zone> zones;
                const double theta = ring.bendAngle;
                if (inBend) {
                    if (ring.radius < 1e-6 || ring.allowance < 1e-9 || theta < 1e-6) {
                        failed = true;
                        break;
                    }
                    const double quarter = ring.allowance * std::min(1.0, (pi / 2.0) / theta);
                    zones.push_back({0.0, quarter, Kernel::RolledOn::Kind::Ring, 1.5 * pi,
                                     1.5 * pi + ring.out * std::min(theta, pi / 2.0)});
                    if (theta > pi / 2.0 + 1e-9) {
                        const double start = ring.out > 0.0 ? 0.0 : pi;
                        // (A curl of more than three quarters of a turn the other way round comes
                        // to where the ring's map begins again once more.)
                        const bool again = ring.out < 0.0 && theta > 1.5 * pi + 1e-9;
                        const double threeQuarters = again ? ring.allowance * (1.5 * pi) / theta : ring.allowance;
                        zones.push_back({quarter, threeQuarters, Kernel::RolledOn::Kind::Ring, start,
                                         start + ring.out * (std::min(theta, 1.5 * pi) - pi / 2.0)});
                        if (again) {
                            zones.push_back({threeQuarters, ring.allowance, Kernel::RolledOn::Kind::Ring, 2.0 * pi,
                                             2.0 * pi - (theta - 1.5 * pi)});
                        }
                    }
                }
                const bool square = std::abs(theta - pi / 2.0) < 1e-9;
                if (onWall) {
                    const bool folded = std::abs(theta - pi) < 1e-9;
                    if (!square && !folded && (theta < 0.002 || std::abs(theta - pi) < 0.002)) {
                        failed = true;  // a wall all but in the plate's plane: neither a cone nor flat
                        break;
                    }
                    zones.push_back({ring.allowance, width, square ? Kernel::RolledOn::Kind::Tube : Kernel::RolledOn::Kind::Cone,
                                     0.0, width - ring.allowance, folded});
                }
                const std::vector<double> stopsAt = at;
                for (const Zone& zone : zones) {
                if (failed) {
                    break;
                }
                at = stopsAt;
                // The steps are made finer where the outline is not straight between one and the next.
                const double from = zone.from, to = zone.to;
                for (std::size_t k = 0; k + 1 < at.size() && at.size() < 3000; ++k) {
                    const double wide = at[k + 1] - at[k];
                    const double shy = std::min(1e-7, wide / 4.0);
                    const auto left = stretches(at[k] + shy, from, to);
                    const auto right = stretches(at[k + 1] - shy, from, to);
                    bool split = left.size() != right.size();
                    if (!split && !left.empty()) {
                        const auto middle = stretches((at[k] + at[k + 1]) / 2.0, from, to);
                        split = middle.size() != left.size();
                        // How far the outline in the middle of the step lies from the straight line
                        // between its two ends, measured square to that line.
                        const double arc = wide * (ring.inner + ring.outer) / 2.0;
                        const auto off = [&](double l, double m, double r) {
                            return std::abs(m - (l + r) / 2.0) * arc / std::hypot(arc, r - l);
                        };
                        for (std::size_t j = 0; j < left.size() && !split; ++j) {
                            split = off(left[j][0], middle[j][0], right[j][0]) > 0.005 || off(left[j][1], middle[j][1], right[j][1]) > 0.005;
                        }
                    }
                    if (split && wide * (ring.inner + ring.outer) / 2.0 > 0.05) {
                        at.insert(at.begin() + static_cast<std::ptrdiff_t>(k) + 1, (at[k] + at[k + 1]) / 2.0);
                        --k;
                    }
                }
                // The tube the wall is a piece of: about the line through the middle of the edge,
                // from the face of the plate the wall rises from.
                const std::array<double, 3> X = ring.frame.x, Y = ring.frame.y;
                std::array<double, 3> middle{}, start{};
                for (std::size_t k = 0; k < 3; ++k) {
                    middle[k] = ring.frame.origin[k] - X[k] * ring.out * ring.edgeRadius;
                    start[k] = X[k] * ring.out;
                }
                const double inner = ring.out > 0.0 ? ring.edgeRadius + ring.radius : ring.edgeRadius - ring.radius - t;
                const double turn = (ring.up ? 1.0 : -1.0) * way;  // about the way the wall rises
                struct Ray {
                    double round, from, to;
                };
                using Path = std::vector<std::array<double, 2>>;  // places of the flat wall: how far round, how far out from the edge
                const bool tube = zone.kind == Kernel::RolledOn::Kind::Tube;
                const bool bend = zone.kind == Kernel::RolledOn::Kind::Ring;
                // How long one step of the second number of the wall's own map is (round the bend it is an angle).
                const double stride = bend ? ring.radius + t : 1.0;
                // A place of the flat wall on the wall's own map: how far round the axis, and how
                // high up the tube, how far round the bend or how far up the slope. What all but
                // reaches an end of this part of the wall reaches it: the piece's side there lies
                // in the end, not a hair's breadth off it.
                const auto mapped = [&](const std::array<double, 2>& place) {
                    const double along = place[1] < zone.from + 2e-4 ? zone.from : place[1] > zone.to - 2e-4 ? zone.to : place[1];
                    return std::array<double, 2>{
                        turn * place[0], tube ? ring.radius + (along - ring.allowance)
                                              : zone.low + (zone.high - zone.low) * (along - zone.from) / (zone.to - zone.from)};
                };
                // One piece of the wall to take away: its outline and the islands left standing in
                // it, and places inside it to see afterwards that the sheet is gone there.
                const auto build = [&](const std::vector<Path>& region, const std::vector<Ray>& inside) {
                    if (region.empty() || failed) {
                        return;
                    }
                    const auto areaOfLoop = [](const Path& loop) {
                        double twice = 0.0;
                        for (std::size_t k = 0; k < loop.size(); ++k) {
                            const auto& a = loop[k];
                            const auto& b = loop[(k + 1) % loop.size()];
                            twice += a[0] * b[1] - b[0] * a[1];
                        }
                        return twice;
                    };
                    std::vector<Path> loops;
                    for (std::size_t which3 = 0; which3 < region.size(); ++which3) {
                        Path rolled;
                        for (const std::array<double, 2>& place : region[which3]) {
                            const std::array<double, 2> p = mapped(place);
                            if (rolled.empty() ||
                                std::hypot((p[0] - rolled.back()[0]) * inner, (p[1] - rolled.back()[1]) * stride) > 1e-6) {
                                rolled.push_back(p);
                            }
                        }
                        while (rolled.size() > 1 && std::hypot((rolled.front()[0] - rolled.back()[0]) * inner,
                                                               (rolled.front()[1] - rolled.back()[1]) * stride) < 1e-6) {
                            rolled.pop_back();
                        }
                        // Corners in the middle of a straight side are none: one side, one face of the
                        // tool (the kernel is the surer for it). No side more than a third of the way round.
                        for (std::size_t k = 0; rolled.size() > 3 && k < rolled.size();) {
                            const auto& before = rolled[(k + rolled.size() - 1) % rolled.size()];
                            const auto& here = rolled[k];
                            const auto& after = rolled[(k + 1) % rolled.size()];
                            const double ax = (here[0] - before[0]) * inner, ay = (here[1] - before[1]) * stride;
                            const double bx = (after[0] - here[0]) * inner, by = (after[1] - here[1]) * stride;
                            if (std::abs(ax * by - ay * bx) < 1e-9 * (1.0 + std::hypot(ax, ay) * std::hypot(bx, by)) &&
                                ax * bx + ay * by > 0.0 && std::abs(after[0] - before[0]) < 2.0) {
                                rolled.erase(rolled.begin() + static_cast<std::ptrdiff_t>(k));
                            } else {
                                ++k;
                            }
                        }
                        // The second time round: a corner that stands out by a few hundredths at the
                        // end of a side as short (an outline's corner just past the end of a bend,
                        // say) is left out. The kernel sometimes takes the whole body with such a piece.
                        for (std::size_t k = 0; loose > 0.0 && rolled.size() > 3 && k < rolled.size();) {
                            const auto& before = rolled[(k + rolled.size() - 1) % rolled.size()];
                            const auto& here = rolled[k];
                            const auto& after = rolled[(k + 1) % rolled.size()];
                            const double ax = (here[0] - before[0]) * inner, ay = (here[1] - before[1]) * stride;
                            const double bx = (after[0] - here[0]) * inner, by = (after[1] - here[1]) * stride;
                            const double cx = ax + bx, cy = ay + by;
                            const double chord = std::hypot(cx, cy);
                            const double off = chord < 1e-9 ? std::hypot(ax, ay) : std::abs(ax * cy - ay * cx) / chord;
                            if (std::min(std::hypot(ax, ay), std::hypot(bx, by)) < 5.0 * loose && off < loose) {
                                rolled.erase(rolled.begin() + static_cast<std::ptrdiff_t>(k));
                            } else {
                                ++k;
                            }
                        }
                        if (rolled.size() < 3 || std::abs(areaOfLoop(rolled)) * inner * stride < 1e-6) {
                            if (which3 == 0) {
                                return;  // nothing with any room in it
                            }
                            continue;  // an island of no size
                        }
                        loops.push_back(rolled);
                    }
                    // The outline counter-clockwise on the wall's map, the islands clockwise.
                    if (areaOfLoop(loops.front()) < 0.0) {
                        std::reverse(loops.front().begin(), loops.front().end());
                    }
                    double twice = areaOfLoop(loops.front());
                    for (std::size_t l = 1; l < loops.size(); ++l) {
                        if (areaOfLoop(loops[l]) > 0.0) {
                            std::reverse(loops[l].begin(), loops[l].end());
                        }
                        twice += areaOfLoop(loops[l]);
                    }
                    // Short sides that follow one smooth line (an outline's round or slanted side,
                    // which is neither straight round the edge nor straight up the wall here) are
                    // one side of the piece: the kernel has one face to cut with there, not dozens.
                    std::vector<std::vector<std::array<double, 5>>> smooth(loops.size());
                    bool anySmooth = false;
                    double bulge = 0.0;  // a smooth side bulges past the short ones it was counted by: so much, at most
                    const double spare = std::min(1e-3, ring.radius / 4.0);
                    const double thick = t + 2.0 * spare;
                    for (std::size_t l = 0; l < loops.size(); ++l) {
                        const Path& rolled = loops[l];
                        const std::size_t count = rolled.size();
                        std::vector<std::array<double, 5>>& marks = smooth[l];
                        marks.assign(count, {0.0, 0.0, 0.0, 0.0, 0.0});
                        const auto sideOf = [&](std::size_t k) {
                            const auto& a = rolled[k];
                            const auto& b = rolled[(k + 1) % count];
                            return std::array<double, 2>{(b[0] - a[0]) * inner, (b[1] - a[1]) * stride};
                        };
                        const auto slanted = [&](std::size_t k) {
                            const auto& a = rolled[k];
                            const auto& b = rolled[(k + 1) % count];
                            return std::abs(a[0] - b[0]) > 1e-12 && std::abs(a[1] - b[1]) > 1e-12;
                        };
                        double run = 1.0;
                        for (std::size_t k = 0; k + 1 < count; ++k) {
                            const std::array<double, 2> one = sideOf(k), next = sideOf(k + 1);
                            const double turned = std::atan2(one[0] * next[1] - one[1] * next[0], one[0] * next[0] + one[1] * next[1]);
                            // (Not round the place where the piece's outline turns back round the edge.)
                            if (slanted(k) && slanted(k + 1) && std::abs(turned) < 0.2 && one[0] * next[0] > 0.0) {
                                if (marks[k][4] < 2.0) {
                                    run += 1.0;
                                    marks[k][4] = run;
                                }
                                marks[k + 1][4] = marks[k][4];
                                anySmooth = true;
                            }
                        }
                        for (std::size_t k = 0; k < count; ++k) {
                            if (marks[k][4] >= 2.0) {
                                const auto& a = rolled[k];
                                const auto& b = rolled[(k + 1) % count];
                                bulge += std::hypot((b[0] - a[0]) * (ring.edgeRadius + width + ring.radius + t), (b[1] - a[1]) * stride) *
                                         0.006 * thick;
                            }
                        }
                    }
                    // The piece, and how much it must hold: over its outline, the sheet's thickness
                    // times how far from the axis its middle lies there.
                    Shape piece;
                    double holds = 0.0;
                    // Where the middle of the sheet is at a place of the piece: out from the axis, and up it.
                    std::function<std::array<double, 2>(double)> placeAt;
                    // Round the outlines: the sum of (what 'gathered' is at a side's ends, averaged along it) x its step round.
                    const auto roundOutline = [&](const std::function<double(double, double)>& along) {
                        double sum = 0.0;
                        for (const Path& rolled : loops) {
                            for (std::size_t k = 0; k < rolled.size(); ++k) {
                                const auto& a = rolled[k];
                                const auto& b = rolled[(k + 1) % rolled.size()];
                                sum += along(a[1], b[1]) * (b[0] - a[0]);
                            }
                        }
                        return std::abs(sum);
                    };
                    // (The second time round the smooth sides are left as the short ones they were counted by:
                    // a shallow round cap just over the start of a bend is a piece the kernel takes nothing with.)
                    const std::vector<std::vector<std::array<double, 5>>>* marked = anySmooth && loose == 0.0 ? &smooth : nullptr;
                    // Each piece goes through the sheet with a thousandth to spare on either face
                    // (as the tools of the flat pieces do): its own faces do not lie in the sheet's.
                    if (zone.lying) {
                        // Folded right back, the wall lies flat over the plate: the outline there,
                        // as far from the middle as the wall has come back, pulled through it.
                        const auto flatLoop = [&](Path rolled, bool counterClockwise) {
                            const auto at = [&](const std::array<double, 2>& p) {
                                const double far = ring.edgeRadius - ring.out * p[1], angle = ring.from + way * p[0] * turn;
                                return core::Point2{ring.centre.x + far * std::cos(angle), ring.centre.y + far * std::sin(angle)};
                            };
                            core::Loop loop;
                            for (int attempt = 0; attempt < 2; ++attempt) {
                                loop = core::Loop{};
                                for (std::size_t k = 0; k < rolled.size(); ++k) {
                                    const auto& a = rolled[k];
                                    const auto& b = rolled[(k + 1) % rolled.size()];
                                    core::LoopEdge edge;
                                    if (std::abs(a[1] - b[1]) < 1e-12 && std::abs(a[0] - b[0]) > 1e-12) {
                                        // As far from the middle all along: an arc about it.
                                        edge.isArc = true;
                                        edge.center = ring.centre;
                                        edge.counterClockwise = way * turn * (b[0] - a[0]) > 0.0;
                                        loop.points.push_back(at(a));
                                        loop.edges.push_back(edge);
                                        continue;
                                    }
                                    // Anything else in pieces that stay within three thousandths of it.
                                    const double far = std::max(ring.edgeRadius + width, 1.0);
                                    const int pieces = std::abs(a[0] - b[0]) < 1e-12
                                                           ? 1
                                                           : std::max(1, static_cast<int>(std::ceil(std::abs(b[0] - a[0]) / std::sqrt(0.024 / far))));
                                    for (int piece = 0; piece < pieces; ++piece) {
                                        const double part = static_cast<double>(piece) / pieces;
                                        loop.points.push_back(at({a[0] + (b[0] - a[0]) * part, a[1] + (b[1] - a[1]) * part}));
                                        loop.edges.push_back(edge);
                                    }
                                }
                                double twiceFlat = 0.0;
                                for (std::size_t k = 0; k < loop.points.size(); ++k) {
                                    const core::Point2& a = loop.points[k];
                                    const core::Point2& b = loop.points[(k + 1) % loop.points.size()];
                                    twiceFlat += a.x * b.y - b.x * a.y;
                                }
                                if ((twiceFlat > 0.0) == counterClockwise) {
                                    break;
                                }
                                std::reverse(rolled.begin(), rolled.end());
                            }
                            return loop;
                        };
                        core::Profile lies;
                        lies.outer = flatLoop(loops.front(), true);
                        for (std::size_t l = 1; l < loops.size(); ++l) {
                            lies.holes.push_back(flatLoop(loops[l], false));
                        }
                        const double base = flange.from + (ring.up ? t : 0.0), rises = ring.up ? 1.0 : -1.0;
                        const double one = base + rises * (2.0 * ring.radius - spare), other = base + rises * (2.0 * ring.radius + t + spare);
                        piece = kernel.extrude({lies}, flange.frame, std::min(one, other), std::max(one, other));
                        holds = piece.isNull() ? 0.0 : kernel.volume(piece);
                        bulge = 0.0;
                        placeAt = [&](double back) {
                            return std::array<double, 2>{ring.edgeRadius - ring.out * back, 2.0 * ring.radius + t / 2.0};
                        };
                    } else if (tube) {
                        piece = kernel.rolledSheet(middle, Y, start, inner - spare, thick, loops, marked);
                        holds = std::abs(twice) / 2.0 * (inner + t / 2.0) * thick;
                        placeAt = [&](double up) { return std::array<double, 2>{inner + t / 2.0, up}; };
                    } else if (bend) {
                        Kernel::RolledOn on;
                        on.kind = Kernel::RolledOn::Kind::Ring;
                        on.major = ring.edgeRadius;
                        std::array<double, 3> ringMiddle{};
                        for (std::size_t k = 0; k < 3; ++k) {
                            ringMiddle[k] = middle[k] + Y[k] * ring.radius;
                        }
                        piece = kernel.rolledSheet(ringMiddle, Y, start, ring.radius - spare, thick, loops, marked, &on);
                        const double r = ring.radius - spare, R = ring.radius + t + spare;
                        const double flatShare = ring.edgeRadius * (R * R - r * r) / 2.0, roundShare = (R * R * R - r * r * r) / 3.0;
                        holds = roundOutline([&](double v1, double v2) {
                            const double turned = std::abs(v2 - v1) > 1e-12 ? (std::cos(v1) - std::cos(v2)) / (v2 - v1) : std::sin(v1);
                            return flatShare * (v1 + v2) / 2.0 + roundShare * turned;
                        });
                        placeAt = [&](double v) {
                            return std::array<double, 2>{ring.edgeRadius + (ring.radius + t / 2.0) * std::cos(v),
                                                         ring.radius + (ring.radius + t / 2.0) * std::sin(v)};
                        };
                    } else {
                        Kernel::RolledOn on;
                        on.kind = Kernel::RolledOn::Kind::Cone;
                        on.angle = ring.out * (pi / 2.0 - theta);
                        const double lean = on.angle, other = ring.out * thick;
                        const double first = ring.edgeRadius + ring.out * (ring.radius - spare) * std::sin(theta);
                        const double base = ring.radius - (ring.radius - spare) * std::cos(theta);
                        std::array<double, 3> foot{};
                        for (std::size_t k = 0; k < 3; ++k) {
                            foot[k] = middle[k] + Y[k] * base;
                        }
                        if (first < 1e-6) {
                            failed = true;
                            return;
                        }
                        piece = kernel.rolledSheet(foot, Y, start, first, other, loops, marked, &on);
                        const double mean = first + other * std::cos(lean) / 2.0;
                        holds = thick * roundOutline([&](double v1, double v2) {
                            return mean * (v1 + v2) / 2.0 + std::sin(lean) * (v1 * v1 + v1 * v2 + v2 * v2) / 6.0;
                        });
                        placeAt = [&, mean, lean, other, base](double v) {
                            return std::array<double, 2>{mean + v * std::sin(lean), base + v * std::cos(lean) - other * std::sin(lean) / 2.0};
                        };
                    }
                    // The piece is a piece of the wall: it holds as much as its outline says.
                    if (piece.isNull() || std::abs(kernel.volume(piece) - holds) > 1e-3 * holds + 1e-6 + bulge) {
                        failed = true;
                        return;
                    }
                    tools.push_back(piece);
                    for (const Ray& mid : inside) {
                        const std::array<double, 2> on = mapped({mid.round, (mid.from + mid.to) / 2.0});
                        const std::array<double, 2> lies = placeAt(on[1]);
                        const std::array<double, 3> side = {Y[1] * start[2] - Y[2] * start[1], Y[2] * start[0] - Y[0] * start[2],
                                                            Y[0] * start[1] - Y[1] * start[0]};
                        std::array<double, 3> probe{};
                        for (std::size_t k = 0; k < 3; ++k) {
                            probe[k] = middle[k] + Y[k] * lies[1] + (start[k] * std::cos(on[0]) + side[k] * std::sin(on[0])) * lies[0];
                        }
                        if (!kernel.pieceAt(result, probe).isNull()) {
                            probes.push_back(probe);
                        }
                    }
                };
                // The outline on this part of the wall, in strips: between one place round the edge
                // and the next, each stretch of the wall that lies in the outline. A strip goes on
                // as long as its stretch does; where the stretches change (an island begins or
                // ends, the outline does) strips end and others begin.
                // No piece goes more than a third of the way round the edge: there the strips are
                // ended, and those that follow begin a hair before (two thousandths of a
                // millimetre), so that the two pieces do not meet in a face.
                const double hair = 0.002 / std::max(ring.edgeRadius, 1.0);
                const auto thirdAt = [&](double round) {
                    return std::abs(round - 2.0 * pi / 3.0) < 1e-9 || std::abs(round - 4.0 * pi / 3.0) < 1e-9;
                };
                const auto within = [](double low, double high, const std::array<double, 2>& of) {
                    return low > of[0] - 2e-4 && high < of[1] + 2e-4;
                };
                std::vector<std::array<double, 2>> firstLeft;
                std::vector<std::vector<Ray>> open, strips;
                for (std::size_t k = 0; k + 1 < at.size() && !failed; ++k) {
                    const double shy = std::min(1e-7, (at[k + 1] - at[k]) / 4.0);
                    auto left = stretches(at[k] + shy, from, to);
                    auto right = stretches(at[k + 1] - shy, from, to);
                    if (k == 0) {
                        firstLeft = left;
                    }
                    const bool third = k > 0 && thirdAt(at[k]);
                    if (left.size() != right.size() || third) {
                        // (Or a step too narrow to tell, the outline's corner falling in it: nothing of any size.)
                        strips.insert(strips.end(), open.begin(), open.end());
                        open.clear();
                        if (left.size() != right.size()) {
                            continue;
                        }
                    }
                    // A stretch that has all but closed is a point: the outline's corner.
                    for (auto* found : {&left, &right}) {
                        for (std::array<double, 2>& one : *found) {
                            if (one[1] - one[0] < 5e-3) {
                                one[0] = one[1] = (one[0] + one[1]) / 2.0;
                            }
                        }
                    }
                    std::vector<std::vector<Ray>> next;
                    for (std::size_t j = 0; j < left.size(); ++j) {
                        bool joined = false;
                        for (std::size_t o = 0; o < open.size() && !joined; ++o) {
                            if (std::abs(open[o].back().from - left[j][0]) < 2e-4 && std::abs(open[o].back().to - left[j][1]) < 2e-4) {
                                std::vector<Ray> run = open[o];
                                open.erase(open.begin() + static_cast<std::ptrdiff_t>(o));
                                // The two looks at this place, from either side of it, are one.
                                run.back().from = (run.back().from + left[j][0]) / 2.0;
                                run.back().to = (run.back().to + left[j][1]) / 2.0;
                                run.push_back({at[k + 1], right[j][0], right[j][1]});
                                next.push_back(run);
                                joined = true;
                            }
                        }
                        if (!joined) {
                            next.push_back({{at[k] - (third ? hair : 0.0), left[j][0], left[j][1]}, {at[k + 1], right[j][0], right[j][1]}});
                        }
                        // What of it lies on the wall, for the plate's share.
                        const auto on = [&](const std::array<double, 2>& one) {
                            const double low = one[0], high = std::min(one[1], width);
                            const double near = ring.edgeRadius + ring.out * low, far = ring.edgeRadius + ring.out * high;
                            return high > low ? std::abs(far * far - near * near) / 2.0 : 0.0;
                        };
                        onRings += (on(left[j]) + on(right[j])) / 2.0 * (at[k + 1] - at[k]);
                    }
                    strips.insert(strips.end(), open.begin(), open.end());
                    open = std::move(next);
                }
                for (std::vector<Ray>& run : open) {
                    // All the way round, the last piece meets the first: it too goes a hair on.
                    for (const std::array<double, 2>& one : firstLeft) {
                        if (span > 2.0 * pi - 1e-9 && run.back().round > span - 1e-9 && run.back().to - run.back().from > 1e-6 &&
                            within(run.back().from, run.back().to, one)) {
                            run.push_back({span + hair, run.back().from, run.back().to});
                            break;
                        }
                    }
                    strips.push_back(run);
                }
                // The strips that meet at one place round the edge are one piece there: what of
                // their ends lies against each other is no side of it. What is left of the ends,
                // with the strips' two long sides, closes into the outlines of the pieces (counter-
                // clockwise as round and out are counted) and of the islands in them (clockwise).
                {
                    std::vector<Path> sides;
                    std::map<double, std::vector<std::array<double, 3>>> ends;  // at a place round: from, to, +1 (up) or -1 (down)
                    for (const std::vector<Ray>& run : strips) {
                        if (run.size() < 2) {
                            continue;
                        }
                        Path lower, upper;
                        for (std::size_t i = 0; i < run.size(); ++i) {
                            lower.push_back({run[i].round, run[i].from});
                        }
                        for (std::size_t i = run.size(); i-- > 0;) {
                            upper.push_back({run[i].round, run[i].to});
                        }
                        sides.push_back(lower);
                        sides.push_back(upper);
                        ends[run.back().round].push_back({run.back().from, run.back().to, 1.0});
                        ends[run.front().round].push_back({run.front().from, run.front().to, -1.0});
                    }
                    for (const auto& [round, found] : ends) {
                        std::vector<double> marks;
                        for (const std::array<double, 3>& one : found) {
                            marks.push_back(one[0]);
                            marks.push_back(one[1]);
                        }
                        std::sort(marks.begin(), marks.end());
                        for (std::size_t k = 0; k + 1 < marks.size(); ++k) {
                            if (marks[k + 1] - marks[k] < 2e-4) {
                                continue;
                            }
                            const double middleOf = (marks[k] + marks[k + 1]) / 2.0;
                            double way2 = 0.0;
                            for (const std::array<double, 3>& one : found) {
                                if (middleOf > one[0] && middleOf < one[1]) {
                                    way2 += one[2];
                                }
                            }
                            if (way2 > 0.5) {
                                sides.push_back({{round, marks[k]}, {round, marks[k + 1]}});
                            } else if (way2 < -0.5) {
                                sides.push_back({{round, marks[k + 1]}, {round, marks[k]}});
                            }
                        }
                    }
                    const auto meet = [](const std::array<double, 2>& a, const std::array<double, 2>& b) {
                        return std::abs(a[0] - b[0]) < 1e-12 && std::abs(a[1] - b[1]) < 4e-4;
                    };
                    std::vector<bool> used(sides.size(), false);
                    std::vector<Path> closed;
                    for (std::size_t first = 0; first < sides.size() && !failed; ++first) {
                        if (used[first]) {
                            continue;
                        }
                        Path loop = sides[first];
                        used[first] = true;
                        bool grew = true;
                        while (grew && !meet(loop.back(), loop.front())) {
                            grew = false;
                            for (std::size_t other = 0; other < sides.size(); ++other) {
                                if (!used[other] && meet(sides[other].front(), loop.back())) {
                                    loop.insert(loop.end(), sides[other].begin() + 1, sides[other].end());
                                    used[other] = true;
                                    grew = true;
                                    break;
                                }
                            }
                        }
                        if (!meet(loop.back(), loop.front())) {
                            // A side with nothing to go on to: a strip of no width (both its long
                            // sides are one line); anything else would be an outline left open.
                            double room = 0.0;
                            for (const std::array<double, 2>& p : loop) {
                                room = std::max(room, std::abs(p[1] - loop.front()[1]));
                            }
                            failed = failed || room > 4e-4;
                            continue;
                        }
                        loop.pop_back();
                        if (loop.size() >= 3) {
                            closed.push_back(loop);
                        }
                    }
                    const auto twiceOf = [](const Path& loop) {
                        double twice = 0.0;
                        for (std::size_t k = 0; k < loop.size(); ++k) {
                            const auto& a = loop[k];
                            const auto& b = loop[(k + 1) % loop.size()];
                            twice += a[0] * b[1] - b[0] * a[1];
                        }
                        return twice;
                    };
                    const auto holds = [](const Path& loop, const std::array<double, 2>& p) {
                        bool in = false;
                        for (std::size_t i = 0, j = loop.size() - 1; i < loop.size(); j = i++) {
                            if ((loop[i][1] > p[1]) != (loop[j][1] > p[1]) &&
                                p[0] < (loop[j][0] - loop[i][0]) * (p[1] - loop[i][1]) / (loop[j][1] - loop[i][1]) + loop[i][0]) {
                                in = !in;
                            }
                        }
                        return in;
                    };
                    for (std::size_t outer = 0; outer < closed.size() && !failed; ++outer) {
                        if (twiceOf(closed[outer]) <= 0.0) {
                            continue;
                        }
                        std::vector<Path> region = {closed[outer]};
                        for (std::size_t island = 0; island < closed.size(); ++island) {
                            // An island lies in the piece its outline lies in: by the middle of one of its sides.
                            if (twiceOf(closed[island]) < 0.0 &&
                                holds(closed[outer], {(closed[island][0][0] + closed[island][1][0]) / 2.0,
                                                      (closed[island][0][1] + closed[island][1][1]) / 2.0})) {
                                region.push_back(closed[island]);
                            }
                        }
                        // In each strip of the piece that is wide and long enough to tell, a place
                        // in its middle. (Between its two ends when it has no more: an end lies on its side.)
                        std::vector<Ray> inside;
                        for (const std::vector<Ray>& run : strips) {
                            if (run.size() < 2) {
                                continue;
                            }
                            Ray mid = run[run.size() / 2];
                            if (run.size() == 2) {
                                mid = {(run[0].round + run[1].round) / 2.0, (run[0].from + run[1].from) / 2.0, (run[0].to + run[1].to) / 2.0};
                            }
                            if (mid.to - mid.from > 0.05 && (run.back().round - run.front().round) * ring.edgeRadius > 0.05 &&
                                holds(closed[outer], {mid.round, (mid.from + mid.to) / 2.0})) {
                                inside.push_back(mid);
                            }
                        }
                        build(region, inside);
                    }
                }
                }  // each zone of the wall
                if (failed) {
                    break;
                }
                // The ring in the plate's plane, a little past the wall's end: the plate's tool keeps out of it.
                const double near = std::max(0.0, std::min(ring.edgeRadius, ring.edgeRadius + ring.out * (width + 1.0)));
                const double far = std::max(ring.edgeRadius, ring.edgeRadius + ring.out * (width + 1.0));
                core::Profile taken;
                if (span > 2.0 * pi - 1e-9) {
                    taken.outer.isCircle = true;
                    taken.outer.center = ring.centre;
                    taken.outer.radius = far;
                    if (near > 1e-6) {
                        core::Loop inside;
                        inside.isCircle = true;
                        inside.center = ring.centre;
                        inside.radius = near;
                        taken.holes.push_back(inside);
                    }
                } else {
                    const auto on = [&](double reach, double round) {
                        const double angle = ring.from + way * round;
                        return core::Point2{ring.centre.x + reach * std::cos(angle), ring.centre.y + reach * std::sin(angle)};
                    };
                    const double least = std::max(near, 1e-3);
                    taken.outer.points = {on(least, 0.0), on(least, span), on(far, span), on(far, 0.0)};
                    core::LoopEdge forth, back;
                    forth.isArc = back.isArc = true;
                    forth.center = back.center = ring.centre;
                    forth.counterClockwise = way > 0.0;
                    back.counterClockwise = way < 0.0;
                    taken.outer.edges = {forth, core::LoopEdge{}, back, core::LoopEdge{}};
                }
                const Shape fence = kernel.extrude({taken}, flange.frame, std::min(flange.from, flange.to) - 1.0,
                                                   std::max(flange.from, flange.to) + 1.0);
                if (fence.isNull()) {
                    failed = true;
                } else {
                    ringFences.push_back(fence);
                }
            }
            const std::size_t roundTools = tools.size();  // so many are pieces of round walls
            // The tool for one flat piece of the sheet: the outline as drawn, pulled through the
            // piece where it stands ('place' takes a point of the flat sheet into 'frame'), and
            // kept to 'region' of the flat sheet. 'fenced' keeps it off where walls begin.
            const auto flatTool = [&](const core::SketchFrame& frame, const std::function<core::Point2(const core::Point2&)>& place,
                                      double low, double high, const Polygon& region, bool fenced) {
                Shape tool;
                if (failed || region.size() < 3) {
                    return tool;
                }
                const double here = areaIn(region);
                if (here < 1e-9) {
                    return tool;
                }
                const auto boxOf = [&](const Polygon& polygon) {
                    core::Profile around;
                    for (const core::Point2& p : polygon) {
                        around.outer.points.push_back(place(p));
                    }
                    if (areaOf(around.outer.points) < 0.0) {
                        std::reverse(around.outer.points.begin(), around.outer.points.end());
                    }
                    return kernel.extrude({around}, frame, low - 1.0, high + 1.0);
                };
                tool = kernel.extrude({carried(place)}, frame, low - 1e-3, high + 1e-3);
                if (!tool.isNull() && here < all - 1e-9 * (1.0 + all)) {
                    const Shape fence = boxOf(region);
                    const Shape outside = fence.isNull() ? Shape{} : kernel.cut(tool, fence);
                    tool = outside.isNull() ? Shape{} : kernel.cut(tool, outside);
                }
                for (std::size_t w = 0; fenced && !tool.isNull() && w < wallPlaces.size(); ++w) {
                    const WallPlace& wall = wallPlaces[w];
                    const Polygon taken = wall.rect(-wall.end->flat - wall.allowance, 0.0);
                    const double shared = areaIn(clippedBy(region, taken));
                    if (shared < 1e-9) {
                        continue;
                    }
                    if (shared > here - 1e-9 * (1.0 + here)) {
                        return Shape{};  // all of it is the wall's
                    }
                    const Shape fence = boxOf(taken);
                    tool = fence.isNull() ? Shape{} : kernel.cut(tool, fence);
                }
                for (std::size_t k = 0; fenced && !tool.isNull() && k < ringFences.size(); ++k) {
                    const Shape less = kernel.cut(tool, ringFences[k]);
                    if (less.isNull() && onRings > 0.97 * here) {
                        return Shape{};  // all of it lies on the round wall
                    }
                    tool = less;
                }
                failed = failed || tool.isNull();
                return tool;
            };
            // The tools for one bend: what of the outline lies in 'zone' of the flat sheet, rolled
            // round the bend ('toRolled' gives how far round and how far along its axis a point is).
            const auto rolledTools = [&](const Polygon& zone, const std::function<std::array<double, 2>(const core::Point2&)>& toRolled,
                                         const std::array<double, 3>& centre, const std::array<double, 3>& axis,
                                         const std::array<double, 3>& start, double radius, const core::Transform* where) {
                if (failed || zone.size() < 3) {
                    return;
                }
                for (const Polygon& part : partsWithin(rings, zone)) {
                    std::vector<std::array<double, 2>> rolled;
                    for (const core::Point2& p : part) {
                        rolled.push_back(toRolled(p));
                    }
                    double twice = 0.0;
                    for (std::size_t k = 0; k < rolled.size(); ++k) {
                        const auto& a = rolled[k];
                        const auto& b = rolled[(k + 1) % rolled.size()];
                        twice += a[0] * b[1] - b[0] * a[1];
                    }
                    if (std::abs(twice) < 1e-12) {
                        continue;
                    }
                    // The round sides of the outline are here in many short ones. Rolled, a circle
                    // of the flat sheet is an ellipse on the bend: each run of short sides along
                    // one circle is given as one round side, so that the opening has one smooth
                    // side in the bend, and meets its round side on the flat faces without a step.
                    std::vector<std::array<double, 5>> arcs;
                    {
                        const std::size_t count = part.size();
                        const double band = 0.0056;
                        std::vector<int> on(count, -1);
                        for (std::size_t k = 0; k < count; ++k) {
                            const core::Point2& a = part[k];
                            const core::Point2& b = part[(k + 1) % count];
                            const core::Point2 m{(a.x + b.x) / 2.0, (a.y + b.y) / 2.0};
                            for (std::size_t c = 0; c < rounds.size() && on[k] < 0; ++c) {
                                const auto near = [&](const core::Point2& p) {
                                    const double far = std::hypot(p.x - rounds[c].first.x, p.y - rounds[c].first.y);
                                    return far > rounds[c].second - band && far < rounds[c].second + 1e-6;
                                };
                                if (rounds[c].second > 0.05 && near(a) && near(b) && near(m) &&
                                    std::hypot(b.x - a.x, b.y - a.y) > 1e-6) {
                                    on[k] = static_cast<int>(c);
                                }
                            }
                        }
                        bool any = false, every = true;
                        for (std::size_t k = 0; k < count; ++k) {
                            any = any || on[k] >= 0;
                            every = every && on[k] == on[0];
                        }
                        // Where a round side ends at a straight one (the edge of this piece of the
                        // sheet, or a straight side of the outline): where that line meets the circle.
                        Polygon exact = part;
                        for (std::size_t k = 0; any && !every && k < count; ++k) {
                            const std::size_t before = (k + count - 1) % count;
                            const int circle = on[before] >= 0 ? on[before] : on[k];
                            if (circle < 0 || (on[before] >= 0 && on[k] >= 0 && on[before] != on[k])) {
                                continue;
                            }
                            const core::Point2& middle = rounds[static_cast<std::size_t>(circle)].first;
                            const double far = rounds[static_cast<std::size_t>(circle)].second;
                            const double dx = part[k].x - middle.x, dy = part[k].y - middle.y;
                            const double out = std::hypot(dx, dy);
                            if (std::abs(out - far) < 1e-9 || out < 1e-9) {
                                continue;
                            }
                            core::Point2 moved{middle.x + dx / out * far, middle.y + dy / out * far};
                            if (on[before] < 0 || on[k] < 0) {
                                const core::Point2& other = on[before] < 0 ? part[before] : part[(k + 1) % count];
                                const double ex = other.x - part[k].x, ey = other.y - part[k].y;
                                const double a = ex * ex + ey * ey, b = 2.0 * (dx * ex + dy * ey), c = dx * dx + dy * dy - far * far;
                                const double under = b * b - 4.0 * a * c;
                                if (a > 1e-18 && under >= 0.0) {
                                    const double one = (-b + std::sqrt(under)) / (2.0 * a), two = (-b - std::sqrt(under)) / (2.0 * a);
                                    const double u = std::abs(one) < std::abs(two) ? one : two;
                                    if (std::abs(u) * std::sqrt(a) < 0.02) {
                                        moved = {part[k].x + ex * u, part[k].y + ey * u};
                                    }
                                }
                            }
                            exact[k] = moved;
                        }
                        // Each run as one round side (no more than a third of a turn in one).
                        std::vector<std::array<double, 2>> corners;
                        std::size_t first = 0;
                        while (any && !every && first < count && on[first] == on[(first + count - 1) % count] && on[first] >= 0) {
                            ++first;
                        }
                        bool sound = any;  // (all of it one circle: from any corner)
                        for (std::size_t step = 0; sound && step < count;) {
                            const std::size_t k = (first + step) % count;
                            std::size_t run = 1;
                            if (on[k] >= 0) {
                                const core::Point2& middle = rounds[static_cast<std::size_t>(on[k])].first;
                                const auto angleOf = [&](const core::Point2& p) { return std::atan2(p.y - middle.y, p.x - middle.x); };
                                const double from = angleOf(exact[k]);
                                while (step + run < count && on[(k + run) % count] == on[k]) {
                                    double turned = std::abs(angleOf(exact[(k + run + 1) % count]) - from);
                                    turned = std::min(turned, 2.0 * 3.14159265358979323846 - turned);
                                    if (turned > 2.0) {
                                        break;
                                    }
                                    ++run;
                                }
                            }
                            const core::Point2& a = exact[k];
                            const core::Point2& b = exact[(k + run) % count];
                            const std::array<double, 2> ra = toRolled(a), rb = toRolled(b);
                            std::array<double, 5> arc{0.0, 0.0, 0.0, 0.0, 0.0};
                            if (on[k] >= 0) {
                                const core::Point2& middle = rounds[static_cast<std::size_t>(on[k])].first;
                                const double far = rounds[static_cast<std::size_t>(on[k])].second;
                                const std::array<double, 2> rm = toRolled(middle);
                                const std::array<double, 2> rx = toRolled({middle.x + far, middle.y});
                                const std::array<double, 2> ry = toRolled({middle.x, middle.y + far});
                                const std::array<double, 2> next = toRolled(exact[(k + 1) % count]);
                                const double ux = rx[0] - rm[0], uy = rx[1] - rm[1], vx = ry[0] - rm[0], vy = ry[1] - rm[1];
                                const double wide = std::hypot(ux, vx), high = std::hypot(uy, vy);
                                // The rolling keeps straight lines straight and its two ways square, or no ellipse.
                                const std::array<double, 2> half = toRolled({(a.x + b.x) / 2.0, (a.y + b.y) / 2.0});
                                const bool even = std::abs(half[0] - (ra[0] + rb[0]) / 2.0) < 1e-9 &&
                                                  std::abs(half[1] - (ra[1] + rb[1]) / 2.0) < 1e-9 &&
                                                  std::abs(ux * uy + vx * vy) < 1e-9 * (1.0 + wide * high);
                                const double sense = (ra[0] - rm[0]) / std::max(wide, 1e-300) * (next[1] - rm[1]) / std::max(high, 1e-300) -
                                                     (ra[1] - rm[1]) / std::max(high, 1e-300) * (next[0] - rm[0]) / std::max(wide, 1e-300);
                                if (!even || wide < 1e-9 || high < 1e-9 || std::abs(sense) < 1e-12) {
                                    sound = false;
                                    break;
                                }
                                arc = {rm[0], rm[1], wide, high, sense > 0.0 ? 1.0 : -1.0};
                            }
                            if (std::hypot(rb[0] - ra[0], rb[1] - ra[1]) < 1e-9) {
                                sound = false;
                                break;
                            }
                            corners.push_back(ra);
                            arcs.push_back(arc);
                            step += run;
                        }
                        if (sound && corners.size() >= 2) {
                            rolled = corners;
                        } else {
                            arcs.clear();
                        }
                    }
                    if (twice < 0.0) {
                        // The other way round: each side from its other end, its sense turned.
                        const std::size_t count = rolled.size();
                        std::reverse(rolled.begin(), rolled.end());
                        std::vector<std::array<double, 5>> back(arcs.size());
                        for (std::size_t k = 0; k < arcs.size(); ++k) {
                            back[k] = arcs[(2 * count - 2 - k) % count];
                            back[k][4] = -back[k][4];
                        }
                        arcs = back;
                    }
                    const std::vector<std::vector<std::array<double, 5>>> round = {arcs};
                    Shape curved = kernel.rolledSheet(centre, axis, start, radius, t, {rolled}, arcs.empty() ? nullptr : &round);
                    if (curved.isNull() && !arcs.empty()) {
                        // As before, in short sides.
                        rolled.clear();
                        for (const core::Point2& p : part) {
                            rolled.push_back(toRolled(p));
                        }
                        if (twice < 0.0) {
                            std::reverse(rolled.begin(), rolled.end());
                        }
                        curved = kernel.rolledSheet(centre, axis, start, radius, t, {rolled});
                    }
                    if (!curved.isNull() && where != nullptr) {
                        curved = kernel.transformed(curved, *where);
                    }
                    if (curved.isNull()) {
                        failed = true;
                        return;
                    }
                    tools.push_back(curved);
                }
            };
            const auto keep = [&](const Shape& tool) {
                if (!tool.isNull()) {
                    tools.push_back(tool);
                }
            };

            // The walls: their straight parts and their bends.
            for (const WallPlace& wall : wallPlaces) {
                const Flange::Edge& end = *wall.end;
                const auto face = core::makeFrame(end.p, wall.run, end.out);
                if (!face) {
                    continue;
                }
                const double rise = dot3(face->normal, end.up) >= 0.0 ? 1.0 : -1.0;
                keep(flatTool(*face,
                              [&](const core::Point2& p) {
                                  return face->project(add3(add3(end.p, wall.run, wall.x(p)), end.out, wall.y(p)));
                              },
                              std::min(0.0, rise * t), std::max(0.0, rise * t), clippedBy(box, wall.straight), false));
                if (wall.allowance < 1e-9) {
                    continue;
                }
                // The bend's axis runs along the edge, through the middle of its curve; from the
                // wall's side of the bend the sheet turns back towards the plate.
                const std::array<double, 3> wallSide = add3(end.p, end.out, -end.flat);
                const std::array<double, 3> centre = add3(wallSide, end.up, t + wall.radius);
                const std::array<double, 3> start = {-end.up[0], -end.up[1], -end.up[2]};
                // Turning about 'run' carries 'start' towards run x start; it must go towards the plate (-out).
                const std::array<double, 3> sideways = {wall.run[1] * start[2] - wall.run[2] * start[1],
                                                       wall.run[2] * start[0] - wall.run[0] * start[2],
                                                       wall.run[0] * start[1] - wall.run[1] * start[0]};
                const double sense = dot3(sideways, end.out) < 0.0 ? 1.0 : -1.0;
                const std::array<double, 3> axis = {wall.run[0] * sense, wall.run[1] * sense, wall.run[2] * sense};
                rolledTools(clippedBy(box, wall.rect(-end.flat - wall.allowance, -end.flat)),
                            [&](const core::Point2& p) {
                                return std::array<double, 2>{(-end.flat - wall.y(p)) / wall.neutral, wall.x(p) * sense};
                            },
                            centre, axis, start, wall.radius, nullptr);
            }
            if (!flange.section) {
                // The plate: each part of it between its bends, where the bends have carried it,
                // and each bend along a line.
                const std::size_t count = flange.bends.size();
                if (count > 10) {
                    ++lost;
                    continue;
                }
                const auto across = [&](std::size_t k, const core::Point2& p) {
                    return (p.x - flange.bends[k].at.x) * flange.bends[k].towards.x + (p.y - flange.bends[k].at.y) * flange.bends[k].towards.y;
                };
                for (std::size_t mask = 0; mask < (std::size_t{1} << count) && !failed; ++mask) {
                    // 'in' -1: a flat part of the plate; else the bend it is the zone of.
                    for (std::size_t in = 0; in <= count && !failed; ++in) {
                        const bool flatPart = in == count;
                        if (!flatPart && ((mask >> in) & 1U) != 0) {
                            continue;
                        }
                        Polygon region = box;
                        core::Transform where;
                        for (std::size_t k = 0; k < count && region.size() >= 3; ++k) {
                            const double half = flange.bends[k].half;
                            if (!flatPart && k == in) {
                                region = clipped(clipped(region, [&](const core::Point2& p) { return across(k, p) + half; }),
                                                 [&](const core::Point2& p) { return half - across(k, p); });
                            } else if ((mask >> k) & 1U) {
                                region = clipped(region, [&](const core::Point2& p) { return across(k, p) - half; });
                                where = flange.bends[k].motion * where;
                            } else {
                                region = clipped(region, [&](const core::Point2& p) { return -half - across(k, p); });
                            }
                        }
                        if (region.size() < 3 || std::abs(areaOf(region)) < 1e-9) {
                            continue;
                        }
                        const bool moved = mask != 0;
                        if (flatPart) {
                            Shape tool = flatTool(flange.frame, [](const core::Point2& p) { return p; },
                                                  std::min(flange.from, flange.to), std::max(flange.from, flange.to), region, true);
                            if (!tool.isNull() && moved) {
                                tool = kernel.transformed(tool, where);
                                failed = failed || tool.isNull();
                            }
                            keep(tool);
                        } else {
                            const Flange::Bend& bend = flange.bends[in];
                            if (bend.neutral < 1e-9) {
                                continue;  // folded sharp with nothing taken up: no sheet lies in it
                            }
                            rolledTools(region,
                                        [&](const core::Point2& p) {
                                            const std::array<double, 3> at = flange.frame.point(p);
                                            const std::array<double, 3> from = {at[0] - bend.centre[0], at[1] - bend.centre[1],
                                                                                at[2] - bend.centre[2]};
                                            return std::array<double, 2>{(across(in, p) + bend.half) / bend.neutral, dot3(from, bend.axis)};
                                        },
                                        bend.centre, bend.axis, bend.start, bend.radius, moved ? &where : nullptr);
                        }
                    }
                }
            } else {
                // A sheet drawn from its edge: its straight pieces and the bends between them.
                const core::SheetSection& section = *flange.section;
                const std::array<double, 3>& n = flange.frame.normal;
                for (std::size_t i = 0; i < section.pieces.size() && !failed; ++i) {
                    const core::SheetPiece& piece = section.pieces[i];
                    const core::Point2 left{-piece.direction.y, piece.direction.x};  // the thickness is to the left
                    if (piece.length > 1e-9) {
                        const auto face = core::makeFrame(flange.frame.point(piece.from), inPlane(flange.frame, piece.direction), n);
                        if (!face) {
                            failed = true;
                            break;
                        }
                        const double rise = dot3(face->normal, inPlane(flange.frame, left)) >= 0.0 ? 1.0 : -1.0;
                        const Polygon region = clipped(clipped(box, [&](const core::Point2& p) { return p.x - piece.flatStart; }),
                                                       [&](const core::Point2& p) { return piece.flatStart + piece.length - p.x; });
                        keep(flatTool(*face,
                                      [&](const core::Point2& p) { return core::Point2{p.x - piece.flatStart, p.y + flange.from}; },
                                      std::min(0.0, rise * t), std::max(0.0, rise * t), region, true));
                    }
                    if (i >= section.bends.size()) {
                        continue;
                    }
                    const core::SheetBend& bend = section.bends[i];
                    const double turn = bend.angle * 3.14159265358979323846 / 180.0;
                    if (bend.allowance < 1e-9 || std::abs(turn) < 1e-9) {
                        continue;
                    }
                    const double neutral = bend.allowance / std::abs(turn);
                    const double begins = bend.position - bend.allowance / 2.0;
                    // The bend turns about a line beside where the piece ends: on the side of the
                    // thickness when it turns that way, and then the sketched face is its outside.
                    const core::Point2 inward{left.x * (turn > 0.0 ? 1.0 : -1.0), left.y * (turn > 0.0 ? 1.0 : -1.0)};
                    const double sketched = turn > 0.0 ? bend.radius + t : bend.radius;
                    const core::Point2 centre2{piece.from.x + piece.direction.x * piece.length + inward.x * sketched,
                                               piece.from.y + piece.direction.y * piece.length + inward.y * sketched};
                    const std::array<double, 3> centre = flange.frame.point(centre2);
                    const std::array<double, 3> start = inPlane(flange.frame, {-inward.x, -inward.y});
                    const std::array<double, 3> forward = inPlane(flange.frame, piece.direction);
                    const std::array<double, 3> axis = {start[1] * forward[2] - start[2] * forward[1],
                                                        start[2] * forward[0] - start[0] * forward[2],
                                                        start[0] * forward[1] - start[1] * forward[0]};
                    const double alongAxis = dot3(axis, n);
                    const Polygon zone = clipped(clipped(box, [&](const core::Point2& p) { return p.x - begins; }),
                                                 [&](const core::Point2& p) { return begins + bend.allowance - p.x; });
                    rolledTools(zone,
                                [&](const core::Point2& p) {
                                    return std::array<double, 2>{(p.x - begins) / neutral, (p.y + flange.from) * alongAxis};
                                },
                                centre, axis, start, bend.radius, nullptr);
                }
            }
            if (failed) {
                if (onRing && loose == 0.0) {
                    again = true;
                    continue;
                }
                ++lost;
                continue;
            }
            // The tools one after another. Pieces of the sheet that meet along a face (the plate
            // and the bend of a wall on its round edge) leave the kernel two faces lying in each
            // other; it then sometimes takes nothing and leaves the piece loose in the body. That
            // shows (nothing taken, one body more), and the tools are tried in the other order.
            const auto made = [&](const std::vector<Shape>& inOrder) {
                Shape less = result;
                for (const Shape& tool : inOrder) {
                    const double before = less.isNull() ? 0.0 : kernel.volume(less);
                    const int bodies = less.isNull() || !kernel.isExact() ? 0 : kernel.solids(less);
                    less = less.isNull() ? less : kernel.cut(less, tool);
                    // A tool takes no more than there is of it: anything else is the kernel gone wrong.
                    if (!less.isNull() && kernel.isExact()) {
                        const double room = kernel.volume(tool);
                        const double taken = before - kernel.volume(less);
                        // (The body's own volume is measured to a few parts in a hundred thousand
                        // once it has smooth curved sides: so much either way says nothing.)
                        if (taken > room * 1.001 + before * 1e-4 + 1e-3 ||
                            (taken < 1e-6 * room && kernel.solids(less) > bodies)) {
                            less = Shape{};
                        }
                    }
                }
                // Where a piece of a round wall was to take the sheet away, it is gone.
                for (std::size_t k = 0; k < probes.size() && !less.isNull(); ++k) {
                    if (!kernel.pieceAt(less, probes[k]).isNull()) {
                        less = Shape{};
                    }
                }
                return less;
            };
            // The flat pieces first, the pieces of round walls after them.
            std::vector<Shape> inOrder(tools.begin() + static_cast<std::ptrdiff_t>(roundTools), tools.end());
            inOrder.insert(inOrder.end(), tools.begin(), tools.begin() + static_cast<std::ptrdiff_t>(roundTools));
            Shape less = made(inOrder);
            if (less.isNull() && inOrder.size() > 1) {
                std::reverse(inOrder.begin(), inOrder.end());
                less = made(inOrder);
            }
            if (less.isNull()) {
                if (onRing && loose == 0.0) {
                    again = true;
                    continue;
                }
                ++lost;
                continue;
            }
            result = less;
        }
    }
    return result;
}

std::vector<CornerMitre> mitreInnerCorners(const core::Document& document, std::map<std::string, double>& params) {
    std::vector<CornerMitre> changed;
    const auto value = [](const std::map<std::string, double>& from, const char* key, double fallback) {
        const auto found = from.find(key);
        return found == from.end() ? fallback : found->second;
    };
    // A wall on a side of the plate, whatever its angle and wherever it stands on the side.
    const auto onSide = [&](const std::map<std::string, double>& wall) {
        return wall.count(kParamEdgeAx) != 0 && value(wall, kParamParent, 0.0) == 0.0 &&
               value(wall, kParamChainEnd, 0.0) == 0.0 && value(wall, kParamChainPiece, 0.0) == 0.0;
    };
    // A hem on a side of the plate, and which way it is folded.
    const auto folded = [&](const std::map<std::string, double>& wall) {
        return wall.count(kParamEdgeAx) != 0 && value(wall, kParamParent, 0.0) == 0.0 &&
               value(wall, kParamChainEnd, 0.0) == 0.0 && value(wall, kParamAngle, 90.0) > 180.0 - 1e-6;
    };
    const auto sameWay = [&](const std::map<std::string, double>& a, const std::map<std::string, double>& b) {
        return (value(a, kParamReverse, 0.0) != 0.0) == (value(b, kParamReverse, 0.0) != 0.0) &&
               value(a, kParamSide, 0.0) == value(b, kParamSide, 0.0);
    };
    // A hem or a rolled edge on the free end of a wall, folded in over the plate.
    const core::Feature* standsOn =
        value(params, kParamParent, 0.0) != 0.0 ? document.find(static_cast<core::FeatureId>(value(params, kParamParent, 0.0))) : nullptr;
    const bool foldedIn = standsOn != nullptr && standsOn->type == core::FeatureType::EdgeFlange && onSide(standsOn->params) &&
                          std::abs(value(standsOn->params, kParamAngle, 90.0) - 90.0) < 1e-6 &&
                          value(params, kParamWallSide, 0.0) == 0.0 && value(params, kParamAngle, 90.0) > 180.0 - 1e-6 &&
                          value(params, kParamReverse, 0.0) == 0.0;
    // A hem folded in on the end of a hem (a double hem) lies between that hem and the sheet: that
    // hem's gap is opened as far as holds it. (Folded the other way it lies on top and needs none.)
    if (standsOn != nullptr && standsOn->type == core::FeatureType::EdgeFlange && document.isActive(standsOn->id) &&
        value(params, kParamWallSide, 0.0) == 0.0 && value(params, kParamReverse, 0.0) == 0.0 &&
        std::abs(value(params, kParamAngle, 90.0) - 180.0) < 0.5 + 1e-9 &&
        std::abs(value(standsOn->params, kParamAngle, 90.0) - 180.0) < 0.5 + 1e-9) {
        const core::Feature* sheet = nullptr;
        for (const core::Feature& feature : document.features()) {
            if (feature.type == core::FeatureType::BaseFlange && document.isActive(feature.id)) {
                sheet = &feature;
            }
        }
        if (sheet != nullptr) {
            const double t = param(*sheet, kParamThickness, 0.0);
            const double needed = value(params, kParamRadius, t) + t / 2.0 + 0.05;
            if (value(standsOn->params, kParamRadius, t) < needed - 1e-9) {
                CornerMitre fix;
                fix.wall = standsOn->id;
                fix.hem = true;
                fix.params = standsOn->params;
                fix.params[kParamRadius] = std::ceil(needed * 100.0 - 1e-6) / 100.0;
                changed.push_back(std::move(fix));
            }
        }
    }
    if (!onSide(params) && !foldedIn) {
        return changed;
    }
    const bool isHem = folded(params);
    const core::Feature* base = nullptr;
    for (const core::Feature& feature : document.features()) {
        if (feature.type == core::FeatureType::BaseFlange && document.isActive(feature.id)) {
            base = &feature;
            break;
        }
    }
    if (base == nullptr) {
        return changed;
    }
    const std::vector<core::FeatureId> drawn = sketchesOf(*base);
    const core::Feature* outline = drawn.empty() ? nullptr : document.find(drawn.front());
    if (outline == nullptr || !outline->sketch) {
        return changed;
    }
    const double thickness = param(*base, kParamThickness, 0.0);
    const auto takenUp = [&](const std::map<std::string, double>& wall) {
        core::EdgeFlangeParams bend;
        bend.thickness = thickness;
        bend.radius = value(wall, kParamRadius, thickness);
        bend.kFactor = param(*base, kParamKFactor, 0.44);
        bend.height = value(wall, kParamHeight, 0.0);
        bend.angle = value(wall, kParamAngle, 90.0);
        bend.toSheet = value(wall, kParamToSheet, 0.0) != 0.0;
        const auto section = core::edgeFlangeSection(bend);
        return std::max(section ? section->allowance : 0.0, bend.radius + thickness);
    };
    const auto same = [](const core::Point2& p, double x, double y) {
        return std::abs(p.x - x) < 1e-6 && std::abs(p.y - y) < 1e-6;
    };
    // Which side of an outline a wall stands on, and whether its 'a' is where the side starts.
    const auto sideOf = [&](const core::Loop& outer, const std::map<std::string, double>& wall, bool& forward) {
        const std::size_t sides = outer.points.size();
        const double ax = value(wall, kParamEdgeAx, 0.0), ay = value(wall, kParamEdgeAy, 0.0);
        const double bx = value(wall, kParamEdgeBx, 0.0), by = value(wall, kParamEdgeBy, 0.0);
        for (std::size_t i = 0; i < sides; ++i) {
            const core::Point2& p = outer.points[i];
            const core::Point2& q = outer.points[(i + 1) % sides];
            if (same(p, ax, ay) && same(q, bx, by)) {
                forward = true;
                return i;
            }
            if (same(p, bx, by) && same(q, ax, ay)) {
                forward = false;
                return i;
            }
        }
        return sides;
    };
    for (const core::Profile& profile : core::findProfiles(*outline->sketch)) {
        const core::Loop& outer = profile.outer;
        const std::size_t sides = outer.points.size();
        bool forward = true;
        const std::size_t index =
            sides < 3 || outer.isCircle ? sides : sideOf(outer, foldedIn ? standsOn->params : params, forward);
        if (index >= sides) {
            continue;
        }
        const auto straight = [&](std::size_t side) { return side >= outer.edges.size() || !outer.edges[side].isArc; };
        const core::Point2& p = outer.points[index];
        const core::Point2& q = outer.points[(index + 1) % sides];
        const double length = std::hypot(q.x - p.x, q.y - p.y);
        if (length < 1e-9 || !straight(index)) {
            continue;
        }
        for (const bool atStart : {true, false}) {
            const std::size_t next = atStart ? (index + sides - 1) % sides : (index + 1) % sides;
            if (!straight(next)) {
                continue;
            }
            if (foldedIn) {
                // Round an outer corner of the plate two walls stand square to each other, and
                // what is folded in from the top of each hangs inside the other's: this one
                // stops short of the neighbour's, which keeps its whole length.
                const core::Point2 outNext = core::plateEdgeOutward(outer, next);
                const double turnNext = (outNext.x * (q.x - p.x) + outNext.y * (q.y - p.y)) / length;
                if (std::abs(turnNext + (atStart ? 1.0 : -1.0)) > 1e-6) {
                    continue;  // not an outer corner
                }
                const char* mine = atStart ? kParamStart : kParamEnd;
                const char* itsCorner = atStart ? kParamEnd : kParamStart;
                if (std::abs(value(params, mine, 0.0)) > 1e-9) {
                    continue;
                }
                for (const core::Feature& wall : document.features()) {
                    bool wallForward = true;
                    if (wall.type != core::FeatureType::EdgeFlange || !document.isActive(wall.id) || !onSide(wall.params) ||
                        std::abs(value(wall.params, kParamAngle, 90.0) - 90.0) > 1e-6 ||
                        !sameWay(standsOn->params, wall.params) || sideOf(outer, wall.params, wallForward) != next) {
                        continue;
                    }
                    // How far from the corner this fold's own wall starts: its gap there, and, beside
                    // an earlier wall set into the plate, what that one is set in by.
                    const int wallPosition = static_cast<int>(value(wall.params, kParamPosition, 0.0));
                    const double wallRadius = value(wall.params, kParamRadius, thickness);
                    double short_ = value(standsOn->params, mine, 0.0);
                    if (wallPosition != 0 && &wall < standsOn) {
                        short_ = std::max(short_, wallPosition == 1 ? wallRadius + thickness : wallRadius);
                    }
                    if (wallPosition == 1) {
                        // That wall stands a thickness inside its side's line, across the way of this fold.
                        const double needed = thickness + std::max(0.2, thickness / 2.0) - short_;
                        if (needed > 1e-9) {
                            params[mine] = std::max(value(params, mine, 0.0), std::ceil(needed * 100.0 - 1e-6) / 100.0);
                        }
                    }
                    for (const core::Feature& its : document.features()) {
                        if (its.type != core::FeatureType::EdgeFlange || !document.isActive(its.id) ||
                            value(its.params, kParamParent, 0.0) != static_cast<double>(wall.id) ||
                            value(its.params, kParamWallSide, 0.0) != 0.0 || value(its.params, kParamReverse, 0.0) != 0.0 ||
                            value(its.params, kParamAngle, 90.0) < 180.0 - 1e-6) {
                            continue;
                        }
                        {
                            // Where the neighbour's fold already stops short of this one, nothing is needed.
                            const int here = static_cast<int>(value(standsOn->params, kParamPosition, 0.0));
                            const double face = here == 1 ? -thickness : here == 2 ? 0.0 : value(standsOn->params, kParamRadius, thickness);
                            const double reach = 2.0 * value(params, kParamRadius, thickness) + thickness - face;
                            if (value(its.params, itsCorner, 0.0) + value(wall.params, itsCorner, 0.0) > reach + 1e-9) {
                                continue;
                            }
                        }
                        // How far in from the side's line the neighbour's fold hangs: its wall's
                        // inner face stands a bend radius outside the line (or, set flush, on it or
                        // a thickness inside), the fold a gap and a thickness further in.
                        const int position = static_cast<int>(value(wall.params, kParamPosition, 0.0));
                        const double innerFace =
                            position == 1 ? -thickness : position == 2 ? 0.0 : value(wall.params, kParamRadius, thickness);
                        const double hangs = 2.0 * value(its.params, kParamRadius, thickness) + thickness - innerFace;
                        // This fold is as long as its wall: where that one already stops short of the corner, so much less is needed.
                        const double needed = hangs + std::max(0.2, thickness / 2.0) - short_;
                        if (needed > 1e-9) {
                            params[mine] = std::max(value(params, mine, 0.0), std::ceil(needed * 100.0 - 1e-6) / 100.0);
                        }
                    }
                }
                continue;
            }
            // An inner corner: the next side looks along this one, towards it. Hems meet in an
            // outer one, where it looks away.
            const core::Point2 out = core::plateEdgeOutward(outer, next);
            const double turn = (out.x * (q.x - p.x) + out.y * (q.y - p.y)) / length;
            // In an inner corner any two walls need the same sheet; in an outer one only hems meet.
            const double inner = atStart ? 1.0 : -1.0;
            const bool innerCorner = std::abs(turn - inner) < 1e-6;
            const bool hem = !innerCorner && isHem && std::abs(turn + inner) < 1e-6;
            if (std::abs(turn + inner) < 1e-6 && std::abs(value(params, kParamAngle, 90.0) - 90.0) < 1e-6) {
                // A square wall round an outer corner from one whose top is folded in: set flush
                // with its side, this wall stands where that fold hangs, so the fold is cut back
                // to clear its inner face. (With its bend outside the side it stands clear already.)
                const int position = static_cast<int>(value(params, kParamPosition, 0.0));
                const double innerFace = position == 1 ? -thickness : position == 2 ? 0.0 : value(params, kParamRadius, thickness);
                const char* itsCorner = atStart ? kParamEnd : kParamStart;
                for (const core::Feature& wall : document.features()) {
                    bool wallForward = true;
                    if (wall.type != core::FeatureType::EdgeFlange || !document.isActive(wall.id) || !onSide(wall.params) ||
                        std::abs(value(wall.params, kParamAngle, 90.0) - 90.0) > 1e-6 || !sameWay(params, wall.params) ||
                        sideOf(outer, wall.params, wallForward) != next) {
                        continue;
                    }
                    const double needed = -innerFace + std::max(0.2, thickness / 2.0) - value(wall.params, itsCorner, 0.0);
                    for (const core::Feature& its : document.features()) {
                        if (needed < 1e-9 || its.type != core::FeatureType::EdgeFlange || !document.isActive(its.id) ||
                            value(its.params, kParamParent, 0.0) != static_cast<double>(wall.id) ||
                            value(its.params, kParamWallSide, 0.0) != 0.0 || value(its.params, kParamReverse, 0.0) != 0.0 ||
                            value(its.params, kParamAngle, 90.0) < 180.0 - 1e-6 ||
                            std::abs(value(its.params, itsCorner, 0.0)) > 1e-9) {
                            continue;
                        }
                        CornerMitre fix;
                        fix.wall = its.id;
                        fix.hem = true;
                        fix.params = its.params;
                        fix.params[itsCorner] = std::ceil(needed * 100.0 - 1e-6) / 100.0;
                        changed.push_back(std::move(fix));
                    }
                }
            }
            if (!innerCorner && !hem) {
                continue;
            }
            // Gaps are counted the way the outline runs, whichever way the wall's edge was given.
            const char* mine = atStart ? kParamStart : kParamEnd;
            const char* mySlant = atStart ? kParamMitreStart : kParamMitreEnd;
            if (std::abs(value(params, mine, 0.0)) > 1e-9 || std::abs(value(params, mySlant, 0.0)) > 1e-9) {
                continue;
            }
            for (const core::Feature& other : document.features()) {
                if (other.type != core::FeatureType::EdgeFlange || !document.isActive(other.id) ||
                    (hem ? !folded(other.params) || !sameWay(params, other.params) : !onSide(other.params))) {
                    continue;
                }
                bool otherForward = true;
                if (sideOf(outer, other.params, otherForward) != next) {
                    continue;
                }
                // The corner is where the side before this one ends, or where the one after it starts.
                const bool cornerAtItsStart = !atStart;
                const char* its = cornerAtItsStart ? kParamStart : kParamEnd;
                const char* itsSlant = cornerAtItsStart ? kParamMitreStart : kParamMitreEnd;
                if (std::abs(value(other.params, its, 0.0)) > 1e-9 || std::abs(value(other.params, itsSlant, 0.0)) > 1e-9) {
                    continue;
                }
                // A little more than the bend takes up, so that the two mitres stand apart in the
                // flat sheet and there is a cut between them, not a line they share.
                const double apart = std::max(0.2, thickness / 2.0);
                const double gap =
                    std::ceil((std::max(takenUp(params), takenUp(other.params)) + apart) * 100.0 - 1e-6) / 100.0;
                // How far a hem's own side of the plate is cut back for it (its outside flush with the side).
                const auto setIn = [&](const std::map<std::string, double>& wall) {
                    return static_cast<int>(value(wall, kParamPosition, 0.0)) == 1 ? value(wall, kParamRadius, thickness) + thickness : 0.0;
                };
                // How far what is folded lies back over the plate, from where its bend starts.
                const auto liesBack = [&](const std::map<std::string, double>& wall) {
                    core::EdgeFlangeParams bend;
                    bend.thickness = thickness;
                    bend.radius = value(wall, kParamRadius, thickness);
                    bend.height = value(wall, kParamHeight, 0.0);
                    bend.angle = value(wall, kParamAngle, 90.0);
                    bend.toSheet = value(wall, kParamToSheet, 0.0) != 0.0;
                    const auto section = core::edgeFlangeSection(bend);
                    if (!section) {
                        return 0.0;
                    }
                    const double past = (bend.angle - 180.0) * 3.14159265358979323846 / 180.0;
                    const double outerRadius = bend.radius + thickness;
                    const double round = past >= 3.14159265358979323846 / 2.0 ? outerRadius : outerRadius * std::sin(past);
                    return std::max(round, outerRadius * std::sin(past) + section->flat * std::cos(past));
                };
                // Rolled edges (and teardrops) curl back over the plate with their bend: no mitre
                // helps there, each stops short of where the other lies.
                const bool curls = hem && (value(params, kParamAngle, 90.0) > 180.0 + 1e-6 ||
                                           value(other.params, kParamAngle, 90.0) > 180.0 + 1e-6);
                const auto rounded = [](double length) { return std::ceil(length * 100.0 - 1e-6) / 100.0; };
                if (!hem) {
                    params[mine] = gap;
                    params[atStart ? kParamCornerStart : kParamCornerEnd] = 1.0;
                    params[atStart ? kParamCornerStartGap : kParamCornerEndGap] = gap;
                } else if (curls) {
                    params[mine] = rounded(setIn(other.params) + liesBack(other.params) + 0.1);
                } else {
                    // Two hems mitred into one corner would lie edge to edge and be one piece in the
                    // body (and in a STEP file of it, where nobody can tell them apart again): this
                    // one starts a hair from the corner, less than any cut is wide. (Past the strip
                    // the other's side is cut back by, when that one's outside is flush with it.)
                    params[mine] = rounded(setIn(other.params) + 0.1);
                }
                if (!curls) {
                    params[mySlant] = 45.0;
                }
                CornerMitre fix;
                fix.wall = other.id;
                fix.hem = hem;
                fix.params = other.params;
                for (const CornerMitre& earlier : changed) {
                    if (earlier.wall == other.id) {
                        fix.params = earlier.params;
                    }
                }
                if (!hem) {
                    fix.params[its] = gap;
                    fix.params[cornerAtItsStart ? kParamCornerStart : kParamCornerEnd] = 1.0;
                    fix.params[cornerAtItsStart ? kParamCornerStartGap : kParamCornerEndGap] = gap;
                } else if (curls) {
                    fix.params[its] = rounded(setIn(params) + liesBack(params) + 0.1);
                } else if (setIn(params) > 0.0) {
                    fix.params[its] = rounded(setIn(params));
                }
                if (!curls) {
                    fix.params[itsSlant] = 45.0;
                }
                changed.erase(std::remove_if(changed.begin(), changed.end(),
                                             [&](const CornerMitre& earlier) { return earlier.wall == other.id; }),
                              changed.end());
                changed.push_back(std::move(fix));
                break;
            }
        }
    }
    return changed;
}

std::vector<SheetEdge> sheetEdgesOf(const core::Document& document) {
    if (const auto whole = withRepeatedWalls(document)) {
        return sheetEdgesOf(*whole);
    }
    std::vector<SheetEdge> edges;
    Flange made;
    for (const core::Feature& feature : document.features()) {
        if (!document.isActive(feature.id)) {
            continue;
        }
        if (feature.type == core::FeatureType::BaseFlange) {
            const std::vector<core::FeatureId> used = sketchesOf(feature);
            const core::Feature* sketchFeature = used.empty() ? nullptr : document.find(used.front());
            if (sketchFeature == nullptr || !sketchFeature->sketch) {
                continue;
            }
            made = Flange{};
            edges.clear();
            made.feature = &feature;
            made.frame = core::frameOf(*sketchFeature->sketch);
            made.plate = core::findProfiles(*sketchFeature->sketch);
            made.flat = made.plate;
            made.thickness = param(feature, kParamThickness, 0.0);
            if (made.plate.empty()) {
                // A sheet drawn from its edge: walls can stand where its chain of lines ends.
                core::SheetParams sheet;
                sheet.thickness = made.thickness;
                sheet.radius = param(feature, kParamRadius, sheet.thickness);
                sheet.kFactor = param(feature, kParamKFactor, 0.44);
                sheet.flip = param(feature, kParamFlip, 0.0) != 0.0;
                const auto path = core::findPath(*sketchFeature->sketch);
                const auto section = path ? core::sheetSection(*path, sheet) : std::nullopt;
                const double depth = param(feature, kParamDepth, 0.0);
                if (!section || depth <= 0.0) {
                    continue;
                }
                made.section = section;
                made.from = sketchFeature->sketch->flipped ? -depth : 0.0;
                if (param(feature, kParamSymmetric, 0.0) != 0.0) {
                    made.from = -depth / 2.0;
                }
                made.to = made.from + depth;
                sectionEnds(made);
                for (int which = 1; which <= 2; ++which) {
                    const Flange::Edge& end = which == 1 ? *made.chainStart : *made.chainEnd;
                    SheetEdge edge;
                    edge.chainEnd = which;
                    edge.a = end.p;
                    edge.b = end.q;
                    edge.up = end.up;
                    edge.thickness = made.thickness;
                    edge.lowerSide = 0.0;
                    edge.upperSide = made.thickness;
                    edges.push_back(edge);
                }
                for (std::size_t piece = 0; piece < made.chainSides.size(); ++piece) {
                    if (made.section->pieces[piece].length < 1e-6) {
                        continue;
                    }
                    for (int which = 1; which <= 2; ++which) {
                        const Flange::Edge& side = made.chainSides[piece][static_cast<std::size_t>(which - 1)];
                        SheetEdge edge;
                        edge.chainPiece = static_cast<int>(piece) + 1;
                        edge.chainSide = which;
                        edge.a = side.p;
                        edge.b = side.q;
                        edge.up = side.up;
                        edge.thickness = made.thickness;
                        edge.lowerSide = 0.0;
                        edge.upperSide = made.thickness;
                        edges.push_back(edge);
                    }
                }
                // The sides of its rolled parts: arcs about the roll's axis, on each of its two faces.
                for (std::size_t k = 0; k < made.chainArcs.size(); ++k) {
                    const Flange::Arc& arc = made.chainArcs[k];
                    for (int which = 1; which <= 2; ++which) {
                        const double height = which == 1 ? made.from : made.to;
                        for (int onFace = 0; onFace < 2; ++onFace) {
                            const double radius = arc.sketched + (onFace == 1 ? arc.toThickness * made.thickness : 0.0);
                            const double last = arc.from + arc.sweep;
                            SheetEdge edge;
                            edge.chainArc = static_cast<int>(k) + 1;
                            edge.chainSide = which;
                            edge.round = true;
                            edge.radius = radius;
                            edge.centre = made.frame.point(arc.centre, height);
                            edge.a = made.frame.point({arc.centre.x + radius * std::cos(arc.from), arc.centre.y + radius * std::sin(arc.from)}, height);
                            edge.b = made.frame.point({arc.centre.x + radius * std::cos(last), arc.centre.y + radius * std::sin(last)}, height);
                            edge.up = made.frame.normal;  // the plane the arc lies in
                            edge.thickness = 0.0;
                            edge.lowerSide = edge.upperSide = onFace == 1 ? made.thickness : 0.0;
                            edges.push_back(edge);
                        }
                    }
                }
                continue;
            }
            plateHeights(feature, *sketchFeature->sketch, made);
        } else if (feature.type == core::FeatureType::SketchedBend && made.feature != nullptr && !made.plate.empty()) {
            const std::vector<core::FeatureId> lines = sketchesOf(feature);
            const core::Feature* lineSketch = lines.empty() ? nullptr : document.find(lines.front());
            std::string reason;
            if (lineSketch != nullptr && lineSketch->sketch) {
                addPlateBend(made, feature, *lineSketch->sketch, reason, nullptr);
            }
        } else if (feature.type == core::FeatureType::EdgeFlange && made.feature != nullptr &&
                   (!made.plate.empty() || made.section)) {
            std::string reason;
            made.openingsBefore = [&](core::FeatureId before) {
                int unplaced = 0;
                return cutsOnFlat(document, made, before,
                                  [](const core::Feature& owner) -> const core::Sketch& { return *owner.sketch; }, unplaced);
            };
            if (!addWall(made, feature, reason, nullptr)) {
                continue;
            }
        }
    }
    // The sides of a plate, where the bends have left them, then the free ends of the walls.
    std::vector<SheetEdge> all;
    if (made.feature != nullptr && !made.section) {
        std::vector<std::size_t> keys;
        for (std::size_t n = 0; n < made.plate.size() && n < kOpeningStep; ++n) {
            keys.push_back(n);
            for (std::size_t h = 0; h < made.plate[n].holes.size(); ++h) {
                keys.push_back(n + kOpeningStep * (h + 1));
            }
        }
        for (const std::size_t key : keys) {
            const core::Loop& outer = *loopAt(made.plate, key);
            for (std::size_t i = 0; !outer.isCircle && i < outer.points.size(); ++i) {
                if (i < outer.edges.size() && outer.edges[i].isArc) {
                    continue;
                }
                const core::Point2 a = outer.points[i];
                const core::Point2 b = outer.points[(i + 1) % outer.points.size()];
                // A side that bends of the plate cross is as many edges as they leave pieces of
                // it: each is the whole side as its piece of the plate carries it, so that a
                // wall on the piece is a wall on this side with gaps.
                const double length = std::hypot(b.x - a.x, b.y - a.y);
                std::vector<double> breaks = {0.0, length};
                for (const Flange::Bend& bend : made.bends) {
                    const double rise = ((b.x - a.x) * bend.towards.x + (b.y - a.y) * bend.towards.y) / std::max(length, 1e-12);
                    const double at = (a.x - bend.at.x) * bend.towards.x + (a.y - bend.at.y) * bend.towards.y;
                    for (const double edgeOfBend : {-bend.half, bend.half}) {
                        const double along = std::abs(rise) > 1e-9 ? (edgeOfBend - at) / rise : -1.0;
                        if (along > 1e-6 && along < length - 1e-6) {
                            breaks.push_back(along);
                        }
                    }
                }
                std::sort(breaks.begin(), breaks.end());
                std::vector<Flange::Edge> pieces;
                for (std::size_t k = 0; k + 1 < breaks.size(); ++k) {
                    if (breaks[k + 1] - breaks[k] < 1e-6) {
                        continue;
                    }
                    const auto found = plateEdgeOf(made, a, b, breaks[k], length - breaks[k + 1]);
                    if (!found || found->index != i || found->profile != key) {
                        continue;  // the bend itself
                    }
                    bool known = false;
                    for (const Flange::Edge& piece : pieces) {
                        known = known || (std::abs(piece.p[0] - found->p[0]) + std::abs(piece.p[1] - found->p[1]) +
                                          std::abs(piece.p[2] - found->p[2]) + std::abs(piece.q[0] - found->q[0]) +
                                          std::abs(piece.q[1] - found->q[1]) + std::abs(piece.q[2] - found->q[2]) < 1e-7);
                    }
                    if (!known) {
                        pieces.push_back(*found);
                    }
                }
                for (const Flange::Edge& found : pieces) {
                    SheetEdge edge;
                    edge.a2 = a;
                    edge.b2 = b;
                    edge.a = found.p;
                    edge.b = found.q;
                    edge.up = found.up;
                    edge.thickness = made.to - made.from;
                    edge.lowerSide = made.from;
                    edge.upperSide = made.to;
                    edge.opening = key >= kOpeningStep;
                    all.push_back(edge);
                }
            }
        }
    }
    // Its round sides, while no wall stands on them (and no bend of the plate is in the way).
    if (made.feature != nullptr && !made.section && made.bends.empty()) {
        std::vector<std::pair<const core::Loop*, const core::Loop*>> loops;  // as drawn, and as laid flat so far
        for (std::size_t k = 0; k < made.plate.size() && k < made.flat.size(); ++k) {
            loops.push_back({&made.plate[k].outer, &made.flat[k].outer});
            for (std::size_t h = 0; h < made.plate[k].holes.size() && h < made.flat[k].holes.size(); ++h) {
                loops.push_back({&made.plate[k].holes[h], &made.flat[k].holes[h]});
            }
        }
        // And the round openings that cuts and holes made, but for those with a collar already.
        int unplaced = 0;
        const std::vector<core::Loop> cutOut = cutsOnFlat(
            document, made, 0, [](const core::Feature& owner) -> const core::Sketch& { return *owner.sketch; }, unplaced);
        for (const core::Loop& loop : cutOut) {
            bool collared = false;
            for (const Flange::Collar& collar : made.collars) {
                collared = collared || std::hypot(loop.center.x - collar.centre.x, loop.center.y - collar.centre.y) < 1e-6;
            }
            if (loop.isCircle && !collared) {
                loops.push_back({&loop, &loop});
            }
        }
        for (const auto& [drawn, laid] : loops) {
            const core::Loop& outer = *drawn;
            const core::Loop& flat = *laid;
            const auto listed = [&](const core::Point2& a, const core::Point2& b, const core::Point2& centre, double radius) {
                SheetEdge edge;
                edge.a2 = a;
                edge.b2 = b;
                edge.a = made.frame.point(a, made.from);
                edge.b = made.frame.point(b, made.from);
                edge.up = made.frame.normal;
                edge.thickness = made.to - made.from;
                edge.lowerSide = made.from;
                edge.upperSide = made.to;
                edge.round = true;
                edge.centre = made.frame.point(centre, made.from);
                edge.radius = radius;
                all.push_back(edge);
            };
            if (outer.isCircle) {
                if (flat.isCircle && std::abs(flat.radius - outer.radius) < 1e-6) {
                    const core::Point2 at{outer.center.x + outer.radius, outer.center.y};
                    listed(at, at, outer.center, outer.radius);
                }
                continue;
            }
            if (drawn == laid) {
                continue;  // a round opening made by a cut, listed whole above
            }
            for (std::size_t i = 0; i < outer.edges.size() && i < outer.points.size(); ++i) {
                if (!outer.edges[i].isArc) {
                    continue;
                }
                const core::Point2 a = outer.points[i];
                const core::Point2 b = outer.points[(i + 1) % outer.points.size()];
                bool free = false;
                for (std::size_t f = 0; f < flat.edges.size() && f < flat.points.size(); ++f) {
                    const core::Point2& p = flat.points[f];
                    const core::Point2& q = flat.points[(f + 1) % flat.points.size()];
                    free = free || (flat.edges[f].isArc && std::hypot(p.x - a.x, p.y - a.y) < 1e-6 &&
                                    std::hypot(q.x - b.x, q.y - b.y) < 1e-6);
                }
                if (free) {
                    listed(a, b, outer.edges[i].center, std::hypot(a.x - outer.edges[i].center.x, a.y - outer.edges[i].center.y));
                }
            }
        }
    }
    all.insert(all.end(), edges.begin(), edges.end());
    const auto wallEdge = [&](core::FeatureId wallId, const Flange::Edge& from, int wallSide) {
        if (from.gone) {
            return;
        }
        SheetEdge edge;
        edge.parent = wallId;
        edge.wallSide = wallSide;
        edge.a = from.p;
        edge.b = from.q;
        edge.up = from.up;
        edge.thickness = made.thickness;
        edge.lowerSide = 0.0;
        edge.upperSide = edge.thickness;
        all.push_back(edge);
    };
    for (const auto& [wallId, free] : made.ends) {
        wallEdge(wallId, free, 0);
    }
    for (const auto& [wallId, flanks] : made.sides) {
        wallEdge(wallId, flanks[0], 1);
        wallEdge(wallId, flanks[1], 2);
    }
    return all;
}

std::optional<core::SketchFrame> flatPatternFrame(const core::Document& document) {
    for (const core::Feature& feature : document.features()) {
        if (feature.type != core::FeatureType::BaseFlange || !document.isActive(feature.id)) {
            continue;
        }
        const std::vector<core::FeatureId> used = sketchesOf(feature);
        const core::Feature* sketchFeature = used.empty() ? nullptr : document.find(used.front());
        if (sketchFeature == nullptr || !sketchFeature->sketch) {
            return std::nullopt;
        }
        const core::Sketch& sketch = *sketchFeature->sketch;
        Flange made;
        made.frame = core::frameOf(sketch);
        if (!core::findProfiles(sketch).empty()) {
            plateHeights(feature, sketch, made);
            core::SketchFrame frame = made.frame;
            frame.origin = made.frame.point({0.0, 0.0}, made.to);
            return frame;
        }
        core::SheetParams sheet;
        sheet.thickness = param(feature, kParamThickness, 0.0);
        sheet.radius = param(feature, kParamRadius, sheet.thickness);
        sheet.kFactor = param(feature, kParamKFactor, 0.44);
        sheet.flip = param(feature, kParamFlip, 0.0) != 0.0;
        const auto path = core::findPath(sketch);
        const auto section = path ? core::sheetSection(*path, sheet) : std::nullopt;
        if (!section) {
            return std::nullopt;
        }
        const double depth = param(feature, kParamDepth, 0.0);
        double from = sketch.flipped ? -depth : 0.0;
        if (param(feature, kParamSymmetric, 0.0) != 0.0) {
            from = -depth / 2.0;
        }
        return core::makeFrame(made.frame.point(section->start, from), inPlane(made.frame, section->along),
                               made.frame.normal);
    }
    return std::nullopt;
}

namespace {
std::optional<core::FlatDrawing> drawingOfSheet(const core::Document& document, std::string* error,
                                                std::optional<PlateStart>* start);
}

std::optional<core::FlatDrawing> flatPatternOf(const core::Document& document, std::string* error) {
    return drawingOfSheet(document, error, nullptr);
}

namespace {
// The flat drawing of the sheet; 'start' receives a flat part of its plate to unfold the body from.
std::optional<core::FlatDrawing> drawingOfSheet(const core::Document& document, std::string* error,
                                                std::optional<PlateStart>* start) {
    if (const auto whole = withRepeatedWalls(document)) {
        return drawingOfSheet(*whole, error, start);
    }
    const auto refuse = [&](const std::string& reason) -> std::optional<core::FlatDrawing> {
        if (error != nullptr) {
            *error = reason;
        }
        return std::nullopt;
    };
    for (const core::Feature& feature : document.features()) {
        if (feature.type != core::FeatureType::BaseFlange || !document.isActive(feature.id)) {
            continue;
        }
        const std::vector<core::FeatureId> used = sketchesOf(feature);
        const core::Feature* sketchFeature = used.empty() ? nullptr : document.find(used.front());
        if (sketchFeature == nullptr || !sketchFeature->sketch) {
            return refuse("the sketch of the base flange no longer exists");
        }
        const core::Sketch& sketch = *sketchFeature->sketch;
        const auto asDrawn = [](const core::Feature& owner) -> const core::Sketch& { return *owner.sketch; };
        Flange made;
        made.feature = &feature;
        made.frame = core::frameOf(sketch);
        const std::vector<core::Profile> profiles = core::findProfiles(sketch);
        if (!profiles.empty()) {
            core::FlatDrawing drawing;
            // Walls bent up from the plate's edges, and from each other's, are laid back flat.
            made.plate = profiles;
            made.flat = profiles;
            plateHeights(feature, sketch, made);
            made.thickness = made.to - made.from;
            for (const core::Feature& edge : document.features()) {
                if (!document.isActive(edge.id)) {
                    continue;
                }
                std::string reason;
                if (edge.type == core::FeatureType::EdgeFlange) {
                    made.openingsBefore = [&](core::FeatureId before) {
                        int unplaced = 0;
                        return cutsOnFlat(document, made, before, asDrawn, unplaced);
                    };
                    addWall(made, edge, reason, &drawing);
                } else if (edge.type == core::FeatureType::SketchedBend) {
                    const std::vector<core::FeatureId> lines = sketchesOf(edge);
                    const core::Feature* lineSketch = lines.empty() ? nullptr : document.find(lines.front());
                    if (lineSketch != nullptr && lineSketch->sketch) {
                        addPlateBend(made, edge, *lineSketch->sketch, reason, &drawing);
                    }
                }
            }
            for (const core::Profile& profile : made.flat) {
                drawing.outlines.push_back(profile.outer);
                for (const auto& slit : takeSlits(drawing.outlines.back())) {
                    drawing.rips.push_back(slit);
                }
                drawing.outlines.insert(drawing.outlines.end(), profile.holes.begin(), profile.holes.end());
            }
            std::vector<core::Loop> cutsDrawn;
            for (const core::Loop& cut : cutsOnFlat(document, made, 0, asDrawn, drawing.missed)) {
                // A hole lies in the sheet. A cut that misses the sheet is nothing to cut; one that
                // runs over its edge changes the outline, which only the body itself shows.
                std::vector<core::Point2> round = cut.points;
                if (cut.isCircle) {
                    for (int i = 0; i < 12; ++i) {
                        const double turn = std::acos(-1.0) * i / 6.0;
                        round.push_back({cut.center.x + cut.radius * std::cos(turn),
                                         cut.center.y + cut.radius * std::sin(turn)});
                    }
                }
                std::size_t within = 0;
                bool onEdge = false;
                for (const core::Point2& point : round) {
                    for (const core::Profile& profile : made.flat) {
                        if (core::insideProfile(profile, point)) {
                            ++within;
                            break;
                        }
                    }
                    // On the outline itself: the cut takes a piece off the edge.
                    for (const core::Profile& profile : made.flat) {
                        const std::vector<core::Point2>& rim = profile.outer.points;
                        for (std::size_t i = 0; i < rim.size() && !onEdge; ++i) {
                            const core::Point2& a = rim[i];
                            const core::Point2& b = rim[(i + 1) % rim.size()];
                            const double length = std::hypot(b.x - a.x, b.y - a.y);
                            if (length < 1e-9) {
                                continue;
                            }
                            const double along = ((point.x - a.x) * (b.x - a.x) + (point.y - a.y) * (b.y - a.y)) / length;
                            const double off = std::abs((point.x - a.x) * (b.y - a.y) - (point.y - a.y) * (b.x - a.x)) / length;
                            onEdge = off < 1e-6 && along > -1e-6 && along < length + 1e-6;
                        }
                    }
                }
                if (onEdge && within > 0) {
                    within = std::min(within, round.size() - 1);
                }
                if (within == 0 && !round.empty()) {
                    continue;
                }
                if (within < round.size()) {
                    ++drawing.missed;
                }
                // Two cuts that run into each other are one opening: the body shows its outline.
                bool meetsEarlier = false;
                core::Profile now;
                now.outer = cut;
                std::vector<core::Loop> openings = cutsDrawn;
                for (const core::Profile& profile : made.flat) {
                    openings.insert(openings.end(), profile.holes.begin(), profile.holes.end());
                }
                // Points all along both outlines: loops that overlap, or only touch, are one opening.
                const auto along = [](const core::Loop& loop) {
                    const std::vector<core::Point2> corners = core::outline(loop);
                    std::vector<core::Point2> all;
                    for (std::size_t k = 0; k < corners.size(); ++k) {
                        const core::Point2& a = corners[k];
                        const core::Point2& b = corners[(k + 1) % corners.size()];
                        for (int step = 0; step < 12; ++step) {
                            all.push_back({a.x + (b.x - a.x) * step / 12.0, a.y + (b.y - a.y) * step / 12.0});
                        }
                    }
                    return all;
                };
                const std::vector<core::Point2> mine = along(cut);
                for (const core::Loop& earlier : openings) {
                    core::Profile then;
                    then.outer = earlier;
                    for (const core::Point2& p : mine) {
                        meetsEarlier = meetsEarlier || core::insideProfile(then, p) || core::boundaryDistance(then, p) < 1e-6;
                    }
                    for (const core::Point2& p : along(earlier)) {
                        meetsEarlier = meetsEarlier || core::insideProfile(now, p) || core::boundaryDistance(now, p) < 1e-6;
                    }
                }
                drawing.joined += meetsEarlier ? 1 : 0;
                cutsDrawn.push_back(cut);
                drawing.outlines.push_back(cut);
            }
            int unplaced = 0;
            drawing.forms = cutsOnFlat(document, made, 0, asDrawn, unplaced, true, &drawing.formCuts);
            drawing.forms.insert(drawing.forms.end(), made.pressed.begin(), made.pressed.end());
            // The outline, and each opening: tabs bent out of a window that are longer than the
            // window has room for lie over each other in its outline.
            drawing.overlapping = false;
            for (const core::Loop& loop : drawing.outlines) {
                drawing.overlapping = drawing.overlapping || (!loop.isCircle && crossesItself(loop));
            }
            // Tabs that fill their window from both sides and more turn its outline inside out:
            // what is left of the opening then runs the other way round.
            for (std::size_t n = 0; n < profiles.size() && n < made.flat.size(); ++n) {
                for (std::size_t h = 0; h < profiles[n].holes.size() && h < made.flat[n].holes.size(); ++h) {
                    if (profiles[n].holes.size() != made.flat[n].holes.size()) {
                        break;
                    }
                    const double before = core::area(profiles[n].holes[h]);
                    const double after = core::area(made.flat[n].holes[h]);
                    drawing.overlapping = drawing.overlapping || (before * after < 0.0 && std::abs(after) > 1e-9);
                }
            }
            if (start != nullptr) {
                *start = plateStart(made);
            }
            return drawing;
        }
        core::SheetParams sheet;
        sheet.thickness = param(feature, kParamThickness, 0.0);
        sheet.radius = param(feature, kParamRadius, sheet.thickness);
        sheet.kFactor = param(feature, kParamKFactor, 0.44);
        sheet.flip = param(feature, kParamFlip, 0.0) != 0.0;
        const auto path = core::findPath(sketch);
        if (!path) {
            return refuse("the sketch of the base flange is neither a plate nor one chain of lines");
        }
        std::string reason;
        const auto section = core::sheetSection(*path, sheet, &reason);
        if (!section) {
            return refuse(reason);
        }
        const double depth = param(feature, kParamDepth, 0.0);
        made.section = section;
        made.from = sketch.flipped ? -depth : 0.0;
        if (param(feature, kParamSymmetric, 0.0) != 0.0) {
            made.from = -depth / 2.0;
        }
        core::FlatDrawing drawing = core::flatDrawing(*section, depth);
        // Walls on the two ends of the sheet are laid back onto it.
        made.to = made.from + depth;
        made.thickness = sheet.thickness;
        sectionEnds(made);
        for (const core::Feature& edge : document.features()) {
            if (edge.type != core::FeatureType::EdgeFlange || !document.isActive(edge.id)) {
                continue;
            }
            std::string unused;
            made.openingsBefore = [&](core::FeatureId before) {
                int unplaced = 0;
                return cutsOnFlat(document, made, before, asDrawn, unplaced);
            };
            addWall(made, edge, unused, &drawing);
        }
        if (!made.flat.empty() && !drawing.outlines.empty()) {
            drawing.outlines.front() = made.flat.front().outer;
            for (const auto& slit : takeSlits(drawing.outlines.front())) {
                drawing.rips.push_back(slit);
            }
        }
        for (core::Loop loop : cutsOnFlat(document, made, 0, asDrawn, drawing.missed)) {
            // From heights above the sketch plane to the drawing, which starts at the edge of the sheet.
            loop.center.y -= made.from;
            for (core::Point2& p : loop.points) {
                p.y -= made.from;
            }
            for (core::LoopEdge& edge : loop.edges) {
                edge.center.y -= made.from;
            }
            drawing.outlines.push_back(loop);
        }
        drawing.overlapping = !drawing.outlines.empty() && crossesItself(drawing.outlines.front());
        return drawing;
    }
    return refuse("the part has no base flange");
}
}  // namespace

namespace {
std::optional<FlatSheet> sheetAsBent(Kernel& kernel, const core::Document& document, std::string* error, bool fromBody);
}

std::optional<FlatSheet> flatSheetOf(Kernel& kernel, const core::Document& document, std::string* error, bool fromBody) {
    if (const auto whole = withRepeatedWalls(document)) {
        return flatSheetOf(kernel, *whole, error, fromBody);
    }
    std::optional<FlatSheet> sheet = sheetAsBent(kernel, document, error, fromBody);
    if (sheet) {
        core::clipBendLines(sheet->drawing);
    }
    if (!sheet || !kernel.isExact()) {
        return sheet;
    }
    // What was made on the flat sheet itself (a cut drawn on the flat pattern): the outline is
    // that of the flat body with it.
    int made = 0;
    core::Document flat = document;
    for (const core::Feature& feature : document.features()) {
        if (feature.type == core::FeatureType::FlatPattern) {
            flat.setSuppressed(feature.id, false);
        } else if (feature.type != core::FeatureType::Sketch && document.isActive(feature.id) &&
                   param(feature, core::kParamOnFlat, 0.0) != 0.0) {
            ++made;
        }
    }
    if (made == 0) {
        return sheet;
    }
    const BuildResult built = buildModel(kernel, flat);
    std::string why;
    const auto face = built.shape.isNull() ? std::nullopt : kernel.unfoldSheet(built.shape, 0.44, why, true);
    if (!face || face->drawing.outlines.empty() ||
        std::abs(std::abs(dot3(face->frame.normal, sheet->frame.normal)) - 1.0) > 1e-9) {
        sheet->drawing.missed += made;
        return sheet;
    }
    const core::SketchFrame& from = face->frame;
    const core::SketchFrame& to = sheet->frame;
    const core::Point2 o = to.project(from.point({0.0, 0.0}));
    const core::Point2 ex = to.project(from.point({1.0, 0.0}));
    const core::Point2 ey = to.project(from.point({0.0, 1.0}));
    const bool mirrored = (ex.x - o.x) * (ey.y - o.y) - (ex.y - o.y) * (ey.x - o.x) < 0.0;
    sheet->drawing.outlines.clear();
    for (core::Loop loop : face->drawing.outlines) {
        loop.center = to.project(from.point(loop.center));
        for (core::Point2& p : loop.points) {
            p = to.project(from.point(p));
        }
        for (core::LoopEdge& edge : loop.edges) {
            if (edge.isArc) {
                edge.center = to.project(from.point(edge.center));
                edge.counterClockwise = edge.counterClockwise != mirrored;
            }
        }
        sheet->drawing.outlines.push_back(std::move(loop));
    }
    core::clipBendLines(sheet->drawing);
    return sheet;
}

namespace {
// Whether a body rolled out by the kernel is all there in the flat sheet: the sheet has the
// volume of the body, less what a bend loses by its neutral layer not lying in the middle.
bool allUnfolded(Kernel& kernel, const Shape& body, const SheetUnfold& unfolded, double kFactor) {
    const core::FlatDrawing& drawing = unfolded.drawing;
    double largest = 0.0, total = 0.0;
    for (const core::Loop& loop : drawing.outlines) {
        const double size = std::abs(core::area(loop));
        largest = std::max(largest, size);
        total += size;
    }
    const double t = unfolded.thickness;
    double expected = kernel.volume(body);
    for (std::size_t i = 0; i < drawing.bends.size() && i < drawing.bendLines.size(); ++i) {
        const auto& line = drawing.bendLines[i];
        const double length = std::hypot(line[1].x - line[0].x, line[1].y - line[0].y);
        expected -= (0.5 - kFactor) * t * t * (drawing.bends[i].angle * std::acos(-1.0) / 180.0) * length;
    }
    // Where an opening goes through at a slant the sheet's side is a wedge: half of it is body.
    expected -= 0.5 * t * drawing.slanted;
    const double flat = (2.0 * largest - total) * t;
    return expected < 1e-9 || std::abs(flat - expected) < 0.005 * expected + 1e-3;
}

// The length of an outline.
double lengthRound(const core::Loop& loop) {
    if (loop.isCircle) {
        return 2.0 * std::acos(-1.0) * loop.radius;
    }
    double length = 0.0;
    const std::size_t count = loop.points.size();
    for (std::size_t i = 0; i < count; ++i) {
        const core::Point2& a = loop.points[i];
        const core::Point2& b = loop.points[(i + 1) % count];
        if (i < loop.edges.size() && loop.edges[i].isArc) {
            const core::Point2& c = loop.edges[i].center;
            const double radius = std::hypot(a.x - c.x, a.y - c.y);
            double turn = std::atan2(b.y - c.y, b.x - c.x) - std::atan2(a.y - c.y, a.x - c.x);
            if (!loop.edges[i].counterClockwise) {
                turn = -turn;
            }
            while (turn <= 1e-12) {
                turn += 2.0 * std::acos(-1.0);
            }
            length += radius * turn;
        } else {
            length += std::hypot(b.x - a.x, b.y - a.y);
        }
    }
    return length;
}

// How the bend lines of a drawing lie to each other: the distances between their middles,
// which do not change with where the sheet lies or which way round.
std::vector<double> bendSpacing(const core::FlatDrawing& drawing) {
    std::vector<double> apart;
    for (std::size_t i = 0; i < drawing.bendLines.size(); ++i) {
        for (std::size_t j = i + 1; j < drawing.bendLines.size(); ++j) {
            const auto& a = drawing.bendLines[i];
            const auto& b = drawing.bendLines[j];
            apart.push_back(std::hypot((a[0].x + a[1].x - b[0].x - b[1].x) / 2.0, (a[0].y + a[1].y - b[0].y - b[1].y) / 2.0));
        }
    }
    std::sort(apart.begin(), apart.end());
    return apart;
}

std::optional<FlatSheet> sheetAsBent(Kernel& kernel, const core::Document& document, std::string* error, bool fromBody) {
    std::string reason;
    // The part without its FlatPattern features: bent.
    const auto bentBody = [&] {
        core::Document bent = document;
        for (const core::Feature& feature : document.features()) {
            // What is pressed into the sheet is not unfolded: the flat sheet is whole there.
            if (feature.type == core::FeatureType::FlatPattern || feature.type == core::FeatureType::Form) {
                bent.setSuppressed(feature.id, true);
            }
        }
        withoutGussets(bent);
        return buildModel(kernel, bent).shape;
    };
    std::optional<PlateStart> start;
    if (auto drawing = drawingOfSheet(document, &reason, &start)) {
        const auto frame = flatPatternFrame(document);
        FlatSheet sheet;
        sheet.drawing = std::move(*drawing);
        sheet.frame = frame ? *frame : core::SketchFrame{};
        sheet.ownSheet = true;
        if ((sheet.drawing.missed > 0 || sheet.drawing.joined > 0 || fromBody) && kernel.isExact()) {
            // Cuts its own unfolding cannot follow (they cross a bend): the bent body unfolded instead.
            double kFactor = 0.44, ownThickness = 0.0;
            for (const core::Feature& feature : document.features()) {
                if (feature.type == core::FeatureType::BaseFlange && document.isActive(feature.id)) {
                    kFactor = param(feature, kParamKFactor, 0.44);
                    ownThickness = param(feature, kParamThickness, 0.0);
                    break;
                }
            }
            std::string why;
            const Shape bent = bentBody();
            // A plate without bends is its own flat sheet: its face, with every hole in it.
            // From a flat part of the plate, and laid where the plate was drawn: what is drawn on
            // the flat sheet, and the slits and pressed shapes of the plate, keep their place.
            auto unfolded = bent.isNull() ? std::nullopt
                                          : kernel.unfoldSheet(bent, kFactor, why, sheet.drawing.bendLines.empty(),
                                                               start ? &start->at : nullptr);
            if (unfolded && start) {
                layWherePlateWas(*unfolded, *start);
            }
            // The body unfolded must have its bends where the sheet's own lay-out has them. It does
            // not where two pieces of the sheet touch and became one in the body (two mitred lips
            // meeting in a corner): then the body is not to be trusted, and the cuts stay missed.
            bool trusted = unfolded.has_value();
            // A sheet rolled round (a half pipe, say) looks to the kernel like a thick plate seen
            // from its end: that is not this sheet unfolded.
            trusted = trusted && (ownThickness <= 0.0 || std::abs(unfolded->thickness - ownThickness) < 1e-3);
            trusted = trusted && unfoldingHolds(kernel, bent, unfolded->drawing, unfolded->thickness, kFactor);
            // Asked only to draw cuts that run into each other as one opening: not at the price
            // of a part of the sheet.
            if (trusted && sheet.drawing.missed == 0 && !fromBody) {
                trusted = allUnfolded(kernel, bent, *unfolded, kFactor);
            }
            if (trusted && unfolded->drawing.bendLines.size() == sheet.drawing.bendLines.size()) {
                const std::vector<double> own = bendSpacing(sheet.drawing), other = bendSpacing(unfolded->drawing);
                for (std::size_t i = 0; i < own.size() && trusted; ++i) {
                    trusted = std::abs(own[i] - other[i]) < 1e-3 + 1e-6 * own[i];
                }
            }
            // And an outline of the same area is the same outline: a piece laid out on the wrong
            // side keeps the area and changes the length round.
            if (trusted && !sheet.drawing.outlines.empty() && !unfolded->drawing.outlines.empty()) {
                const core::Loop& own = sheet.drawing.outlines.front();
                const core::Loop& other = unfolded->drawing.outlines.front();
                if (std::abs(std::abs(core::area(own)) - std::abs(core::area(other))) < 1e-2 &&
                    std::abs(lengthRound(own) - lengthRound(other)) > 0.5) {
                    trusted = false;
                }
            }
            if (!trusted && sheet.drawing.missed == 0 && fromBody) {
                sheet.drawing.missed = 1;  // asked for the body's unfolding, which cannot be had
            }
            if (trusted && !unfolded->drawing.overlapping) {
                // The slits it needs lie on the plate; they keep their place when the body was
                // unfolded from the plate too.
                const core::SketchFrame own = sheet.frame;
                const std::vector<std::array<core::Point2, 2>> rips = sheet.drawing.rips;
                const std::vector<core::Loop> forms = sheet.drawing.forms;
                const std::vector<std::array<core::Point2, 2>> formCuts = sheet.drawing.formCuts;
                sheet.drawing = unfolded->drawing;
                sheet.drawing.partial = !allUnfolded(kernel, bent, *unfolded, kFactor);
                sheet.frame = unfolded->frame;
                sheet.fromBody = true;
                if (std::abs(std::abs(dot3(own.normal, sheet.frame.normal)) - 1.0) < 1e-9) {
                    for (const auto& rip : rips) {
                        sheet.drawing.rips.push_back({sheet.frame.project(own.point(rip[0])),
                                                      sheet.frame.project(own.point(rip[1]))});
                    }
                    for (const auto& cut : formCuts) {
                        sheet.drawing.formCuts.push_back({sheet.frame.project(own.point(cut[0])),
                                                          sheet.frame.project(own.point(cut[1]))});
                    }
                    const core::Point2 o = sheet.frame.project(own.point({0.0, 0.0}));
                    const core::Point2 ex = sheet.frame.project(own.point({1.0, 0.0}));
                    const core::Point2 ey = sheet.frame.project(own.point({0.0, 1.0}));
                    const bool mirrored = (ex.x - o.x) * (ey.y - o.y) - (ex.y - o.y) * (ey.x - o.x) < 0.0;
                    for (core::Loop loop : forms) {
                        loop.center = sheet.frame.project(own.point(loop.center));
                        for (core::Point2& p : loop.points) {
                            p = sheet.frame.project(own.point(p));
                        }
                        for (core::LoopEdge& edge : loop.edges) {
                            if (edge.isArc) {
                                edge.center = sheet.frame.project(own.point(edge.center));
                                edge.counterClockwise = edge.counterClockwise != mirrored;
                            }
                        }
                        sheet.drawing.forms.push_back(loop);
                    }
                }
            }
        }
        return sheet;
    }
    const auto refuse = [&](const std::string& why) -> std::optional<FlatSheet> {
        if (error != nullptr) {
            *error = why;
        }
        return std::nullopt;
    };
    double kFactor = 0.44;
    core::Document bent = document;
    for (const core::Feature& feature : document.features()) {
        if (feature.type == core::FeatureType::BaseFlange && document.isActive(feature.id)) {
            return refuse(reason);  // a sheet of its own making that cannot be laid flat
        }
        if (feature.type == core::FeatureType::FlatPattern) {
            if (!feature.suppressed) {
                kFactor = param(feature, kParamKFactor, 0.44);
            }
            bent.setSuppressed(feature.id, true);
        }
    }
    const BuildResult built = buildModel(kernel, bent);
    if (built.shape.isNull()) {
        return refuse(reason);
    }
    const auto unfolded = kernel.unfoldSheet(built.shape, kFactor, reason);
    if (!unfolded) {
        return refuse(reason);
    }
    FlatSheet sheet;
    sheet.drawing = unfolded->drawing;
    sheet.drawing.partial = !allUnfolded(kernel, built.shape, *unfolded, kFactor);
    sheet.frame = unfolded->frame;
    sheet.fromBody = true;
    return sheet;
}
}  // namespace

bool sameSolid(Kernel& kernel, const core::Document& part, const std::string& brepPath) {
    const BuildResult built = buildModel(kernel, part);
    if (built.shape.isNull() || !built.errors.empty()) {
        return false;
    }
    const Shape reference = kernel.importBrep(brepPath);
    if (reference.isNull()) {
        return false;
    }
    const ShapeProperties mine = kernel.properties(built.shape);
    const ShapeProperties theirs = kernel.properties(reference);
    if (theirs.volume <= 0.0 || mine.volume <= 0.0) {
        return false;
    }
    const double size = std::cbrt(theirs.volume);
    const auto close = [](double a, double b, double tolerance) { return std::abs(a - b) <= tolerance; };
    return close(mine.volume, theirs.volume, theirs.volume * 1e-5) &&
           close(mine.area, theirs.area, std::max(theirs.area, 1.0) * 1e-5) &&
           close(mine.center[0], theirs.center[0], size * 1e-4) &&
           close(mine.center[1], theirs.center[1], size * 1e-4) &&
           close(mine.center[2], theirs.center[2], size * 1e-4);
}

}  // namespace ctrl3d::geom

namespace ctrl3d::geom {

std::optional<PlateOfBody> plateOfBody(Kernel& kernel, const core::Document& document, std::string* reason) {
    const auto refuse = [&](const char* why) {
        if (reason != nullptr) {
            *reason = why;
        }
        return std::optional<PlateOfBody>{};
    };
    PlateOfBody plate;
    for (const core::Feature& feature : document.features()) {
        if (!document.isActive(feature.id)) {
            continue;
        }
        switch (feature.type) {
            case core::FeatureType::BaseFlange:
            case core::FeatureType::EdgeFlange:
            case core::FeatureType::SketchedBend:
            case core::FeatureType::Form:
            case core::FeatureType::FlatPattern:
                return refuse("the part is a sheet already");
            case core::FeatureType::Origin:
            case core::FeatureType::Plane:
            case core::FeatureType::Sketch:
                break;
            default:
                plate.made.push_back(feature.id);
                break;
        }
    }
    const BuildResult built = buildModel(kernel, document);
    if (built.shape.isNull() || plate.made.empty()) {
        return refuse("the part has no body");
    }
    std::string why;
    const auto unfolded = kernel.unfoldSheet(built.shape, 0.44, why, true);
    if (!unfolded || unfolded->drawing.outlines.empty()) {
        return refuse("the body is not a flat plate of even thickness");
    }
    if (!unfolded->drawing.bendLines.empty()) {
        return refuse("the body is bent already: only a flat plate can be made a sheet of");
    }
    plate.thickness = unfolded->thickness;
    plate.flip = true;  // the sheet lies below the face its outline is drawn on
    plate.outline.frame = unfolded->frame;
    for (const core::Loop& loop : unfolded->drawing.outlines) {
        if (loop.isCircle) {
            plate.outline.circles.push_back({loop.center, loop.radius});
            continue;
        }
        for (std::size_t i = 0; i < loop.points.size(); ++i) {
            const core::Point2& p = loop.points[i];
            const core::Point2& q = loop.points[(i + 1) % loop.points.size()];
            if (i < loop.edges.size() && loop.edges[i].isArc) {
                const bool round = loop.edges[i].counterClockwise;
                plate.outline.arcs.push_back({loop.edges[i].center, round ? p : q, round ? q : p});
            } else {
                core::SketchLine line;
                line.a = p;
                line.b = q;
                plate.outline.lines.push_back(line);
            }
        }
    }
    if (core::findProfiles(plate.outline).empty()) {
        return refuse("the outline of the body could not be drawn as a sketch");
    }
    return plate;
}

bool followFaceColors(const Mesh& mesh, FaceColorTrack& track, std::map<int, std::uint32_t>& colors) {
    using FaceMark = FaceColorTrack::Mark;
    auto& m_faceMarks = track.marks;
    if (colors != track.seen) {
        // Set, loaded or taken back since: they are where their numbers say.
        m_faceMarks.clear();
    }
    if (colors.empty() || mesh.triangleFace.empty()) {
        if (colors.empty()) {
            m_faceMarks.clear();
        }
        track.seen = colors;
        return false;
    }
    const std::size_t count =
        static_cast<std::size_t>(*std::max_element(mesh.triangleFace.begin(), mesh.triangleFace.end())) + 1;
    std::vector<FaceMark> now(count);
    std::vector<std::array<double, 3>> first(count);
    std::vector<bool> seen(count, false);
    for (std::size_t t = 0; t < mesh.triangleFace.size() && t * 3 + 2 < mesh.indices.size(); ++t) {
        const std::size_t face = mesh.triangleFace[t];
        std::array<std::array<double, 3>, 3> p{};
        for (std::size_t k = 0; k < 3; ++k) {
            const std::size_t v = static_cast<std::size_t>(mesh.indices[t * 3 + k]) * 3;
            p[k] = {mesh.positions[v], mesh.positions[v + 1], mesh.positions[v + 2]};
        }
        const std::array<double, 3> a = {p[1][0] - p[0][0], p[1][1] - p[0][1], p[1][2] - p[0][2]};
        const std::array<double, 3> b = {p[2][0] - p[0][0], p[2][1] - p[0][1], p[2][2] - p[0][2]};
        const std::array<double, 3> n = {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
        const double twice = std::sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
        FaceMark& mark = now[face];
        for (std::size_t k = 0; k < 3; ++k) {
            mark.centre[k] += (p[0][k] + p[1][k] + p[2][k]) / 3.0 * twice;
            mark.normal[k] += n[k];
        }
        mark.area += twice / 2.0;
        if (!seen[face]) {
            seen[face] = true;
            first[face] = p[0];
        }
    }
    for (FaceMark& mark : now) {
        if (mark.area <= 0.0) {
            continue;
        }
        const double length = std::sqrt(mark.normal[0] * mark.normal[0] + mark.normal[1] * mark.normal[1] +
                                        mark.normal[2] * mark.normal[2]);
        // Flat: its triangles all look the same way, so their normals add up to twice its area.
        mark.flat = length > 2.0 * mark.area * (1.0 - 1e-6);
        for (std::size_t k = 0; k < 3; ++k) {
            mark.centre[k] /= 2.0 * mark.area;
            mark.normal[k] = length > 0.0 ? mark.normal[k] / length : 0.0;
        }
    }
    const auto apart = [](const FaceMark& a, const FaceMark& b) {
        return std::sqrt((a.centre[0] - b.centre[0]) * (a.centre[0] - b.centre[0]) +
                         (a.centre[1] - b.centre[1]) * (a.centre[1] - b.centre[1]) +
                         (a.centre[2] - b.centre[2]) * (a.centre[2] - b.centre[2]));
    };
    // Whether a face of now can be the one marked then.
    const auto same = [&](const FaceMark& then, const FaceMark& mark) {
        if (mark.area <= 0.0 || then.flat != mark.flat) {
            return false;
        }
        if (then.flat) {
            const double facing = then.normal[0] * mark.normal[0] + then.normal[1] * mark.normal[1] + then.normal[2] * mark.normal[2];
            const double off = (mark.centre[0] - then.centre[0]) * then.normal[0] + (mark.centre[1] - then.centre[1]) * then.normal[1] +
                               (mark.centre[2] - then.centre[2]) * then.normal[2];
            return facing > 1.0 - 1e-6 && std::abs(off) < 1e-4;
        }
        return std::abs(mark.area - then.area) < 0.2 * then.area;
    };
    std::map<int, std::uint32_t> colours;
    bool moved = false;
    for (const auto& [face, colour] : colors) {
        const auto then = m_faceMarks.find(face);
        int target = face;
        if (then != m_faceMarks.end() &&
            !(face >= 0 && static_cast<std::size_t>(face) < count && same(then->second, now[static_cast<std::size_t>(face)]) &&
              apart(then->second, now[static_cast<std::size_t>(face)]) < 1e-6)) {
            double nearest = std::numeric_limits<double>::max();
            for (std::size_t other = 0; other < count; ++other) {
                if (same(then->second, now[other]) && apart(then->second, now[other]) < nearest) {
                    nearest = apart(then->second, now[other]);
                    target = static_cast<int>(other);
                }
            }
        }
        moved = moved || target != face;
        colours.emplace(target, colour);
    }
    if (moved) {
        colors = colours;
    }
    m_faceMarks.clear();
    for (const auto& [face, colour] : colors) {
        (void)colour;
        if (face >= 0 && static_cast<std::size_t>(face) < count && now[static_cast<std::size_t>(face)].area > 0.0) {
            m_faceMarks[face] = now[static_cast<std::size_t>(face)];
        }
    }
    track.seen = colors;
    return moved;
}

}  // namespace ctrl3d::geom
