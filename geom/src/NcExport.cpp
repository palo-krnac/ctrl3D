#include "ctrl3d/geom/NcExport.h"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <map>
#include <numbers>

#include "ctrl3d/core/SteelJoint.h"
#include "ctrl3d/core/TubeJoint.h"
#include "ctrl3d/geom/Model.h"

namespace ctrl3d::geom {

namespace {

using core::Feature;
using core::FeatureType;
using core::Loop;
using core::NcContour;
using core::NcPiece;
using core::NcPoint;
using core::Point2;
using core::SketchFrame;
using Vec = std::array<double, 3>;

Vec plus(const Vec& a, const Vec& b, double k) { return {a[0] + k * b[0], a[1] + k * b[1], a[2] + k * b[2]}; }
double dot(const Vec& a, const Vec& b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }

// A loop as the points of a contour, the way it is turned kept: round corners bulge out (+) or cut in (-).
std::vector<NcPoint> pointsOf(const Loop& loop, bool inner) {
    std::vector<NcPoint> out;
    if (loop.isCircle) {
        // Two half circles.
        out = {{loop.center.x - loop.radius, loop.center.y, loop.radius}, {loop.center.x + loop.radius, loop.center.y, loop.radius}};
        return out;
    }
    (void)inner;
    std::vector<Point2> ends = loop.points;
    double turned = 0.0;
    for (std::size_t i = 0; i < ends.size(); ++i) {
        const Point2 &a = ends[i], &b = ends[(i + 1) % ends.size()];
        turned += (a.x * b.y - b.x * a.y) / 2.0;
        // By the arcs too: a slot is mostly arcs.
        if (i < loop.edges.size() && loop.edges[i].isArc) {
            const double r = std::hypot(a.x - loop.edges[i].center.x, a.y - loop.edges[i].center.y);
            const double half = std::asin(std::min(1.0, std::hypot(b.x - a.x, b.y - a.y) / 2.0 / r));
            turned += (loop.edges[i].counterClockwise ? 1.0 : -1.0) * r * r * (half - std::sin(half) * std::cos(half));
        }
    }
    for (std::size_t i = 0; i < ends.size(); ++i) {
        NcPoint at{ends[i].x, ends[i].y, 0.0};
        if (i < loop.edges.size() && loop.edges[i].isArc) {
            const Point2 c = loop.edges[i].center, a = ends[i], b = ends[(i + 1) % ends.size()];
            const double r = std::hypot(a.x - c.x, a.y - c.y);
            const bool ccw = loop.edges[i].counterClockwise;
            double sweep = std::atan2(b.y - c.y, b.x - c.x) - std::atan2(a.y - c.y, a.x - c.x);
            if (ccw && sweep < 0.0) sweep += 2.0 * std::numbers::pi;
            if (!ccw && sweep > 0.0) sweep -= 2.0 * std::numbers::pi;
            const double sign = ccw == (turned > 0.0) ? 1.0 : -1.0;
            // No more than half a turn at once.
            const int parts = std::fabs(sweep) > std::numbers::pi + 1e-6 ? 2 : 1;
            for (int k = 0; k < parts; ++k) {
                const double angle = std::atan2(a.y - c.y, a.x - c.x) + sweep * k / parts;
                out.push_back(k == 0 ? NcPoint{a.x, a.y, sign * r} : NcPoint{c.x + r * std::cos(angle), c.y + r * std::sin(angle), sign * r});
            }
            continue;
        }
        out.push_back(at);
    }
    // Points in one line say nothing.
    for (std::size_t i = 0; i < out.size() && out.size() > 3;) {
        const NcPoint &a = out[(i + out.size() - 1) % out.size()], &b = out[i], &c = out[(i + 1) % out.size()];
        const double l = std::hypot(c.x - a.x, c.y - a.y);
        if (a.r == 0.0 && b.r == 0.0 && l > 1e-9 && std::fabs((b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x)) / l < 1e-3) out.erase(out.begin() + static_cast<std::ptrdiff_t>(i));
        else ++i;
    }
    if (turned < 0.0) {
        // Every contour the same way round, the arcs with the point they now start from.
        std::vector<NcPoint> back;
        for (std::size_t i = out.size(); i-- > 0;) back.push_back({out[i].x, out[i].y, out[(i + out.size() - 1) % out.size()].r});
        out = std::move(back);
    }
    return out;
}

// The outline and the holes of one face; false when the slice is nothing or in pieces.
bool faceOf(NcPiece& piece, Kernel& kernel, const Shape& shape, const SketchFrame& at, char face, double nominal, double snap, std::string& why) {
    std::vector<core::Profile> cut = kernel.crossSection(shape, at);
    if (cut.empty()) return why = "a plane through it gives no outline", false;
    if (cut.size() > 1) return why = "it is in more pieces than one", false;
    NcContour outer{face, false, pointsOf(cut[0].outer, false)};
    if (nominal > 0.0)
        for (NcPoint& p : outer.points) {
            // The rounded edges of a tube or a flange: the outline is that of the whole width.
            if (std::fabs(p.y) < snap) p.y = 0.0;
            if (std::fabs(p.y - nominal) < snap) p.y = nominal;
        }
    piece.contours.push_back(std::move(outer));
    for (const Loop& hole : cut[0].holes) {
        if (hole.isCircle) piece.holes.push_back({face, hole.center.x, hole.center.y, 2.0 * hole.radius});
        else piece.contours.push_back({face, true, pointsOf(hole, true)});
    }
    return true;
}

bool isRectangle(const NcContour& c, double x0, double x1, double y1) {
    if (c.points.size() != 4) return false;
    return std::all_of(c.points.begin(), c.points.end(), [&](const NcPoint& p) {
        return p.r == 0.0 && (std::fabs(p.x - x0) < 0.01 || std::fabs(p.x - x1) < 0.01) && (std::fabs(p.y) < 0.01 || std::fabs(p.y - y1) < 0.01);
    });
}

// Everything moved so that the piece starts at x = 0.
void square(NcPiece& piece) {
    double low = 1e300, high = -1e300;
    for (const NcContour& c : piece.contours)
        for (const NcPoint& p : c.points) low = std::min(low, p.x), high = std::max(high, p.x);
    for (NcContour& c : piece.contours)
        for (NcPoint& p : c.points) p.x -= low;
    for (core::NcHole& h : piece.holes) h.x -= low;
    piece.length = high - low;
    std::sort(piece.holes.begin(), piece.holes.end(), [](const core::NcHole& a, const core::NcHole& b) {
        return std::tuple(a.face, std::round(a.x * 100.0), std::round(a.y * 100.0)) < std::tuple(b.face, std::round(b.x * 100.0), std::round(b.y * 100.0));
    });
}

std::string joined(std::string text) {
    std::erase(text, ' ');
    // "EN10219-100x100x4" is not what a machine calls it.
    for (const std::string norm : {"EN10219-", "EN10210-", "EN10220-"})
        if (text.rfind(norm, 0) == 0) text.erase(0, norm.size());
    return text;
}

const char* const kRolledOut = "a round tube with holes or shaped ends";

// Its outside, line by line along it: where there is steel and where not.
std::optional<TubeTemplate> rolledOut(Kernel& kernel, const Shape& shape, const SketchFrame& f, const core::TubeSize& tube) {
    TubeTemplate out;
    const double r = tube.h / 2.0, at = r - 0.1 * tube.t;
    out.diameter = tube.h;
    const int half = std::clamp(static_cast<int>(std::ceil(std::numbers::pi * tube.h / 2.5 / 2.0)), 36, 120), n = 2 * half;
    std::vector<std::vector<std::array<double, 2>>> steel(static_cast<std::size_t>(n));
    for (int i = 0; i < half; ++i) {
        const double a = std::numbers::pi * i / half;
        const Vec y = plus({f.x[0] * std::cos(a), f.x[1] * std::cos(a), f.x[2] * std::cos(a)}, f.y, std::sin(a)), Z = f.normal;
        const SketchFrame plane{f.origin, Z, y, {Z[1] * y[2] - Z[2] * y[1], Z[2] * y[0] - Z[0] * y[2], Z[0] * y[1] - Z[1] * y[0]}};
        const std::vector<core::Profile> cut = kernel.crossSection(shape, plane);
        if (cut.empty()) return std::nullopt;
        for (const int side : {0, 1}) {
            const double level = side == 0 ? at : -at;
            std::vector<double> met;
            for (const core::Profile& each : cut) {
                const auto cross = [&](const std::vector<Point2>& p) {
                    for (std::size_t k = 0; k < p.size(); ++k) {
                        const Point2 &one = p[k], &two = p[(k + 1) % p.size()];
                        if ((one.y > level) != (two.y > level)) met.push_back(one.x + (two.x - one.x) * (level - one.y) / (two.y - one.y));
                    }
                };
                cross(core::outline(each.outer));
                for (const auto& hole : each.holes) cross(core::outline(hole));
            }
            std::sort(met.begin(), met.end());
            if (met.size() < 2 || met.size() % 2 != 0) return std::nullopt;
            auto& line = steel[static_cast<std::size_t>(i + side * half)];
            for (std::size_t k = 0; k + 1 < met.size(); k += 2) line.push_back({met[k], met[k + 1]});
        }
    }
    double low = 1e300, high = -1e300;
    for (const auto& line : steel) low = std::min(low, line.front()[0]), high = std::max(high, line.back()[1]);
    out.length = high - low;
    const double step = std::numbers::pi * tube.h / n;
    for (int i = 0; i <= n; ++i) {
        const auto& line = steel[static_cast<std::size_t>(i % n)];
        out.start.push_back({i * step, line.front()[0] - low});
        out.stop.push_back({i * step, line.back()[1] - low});
    }
    // The gaps of neighbouring lines that lie beside each other are one hole.
    struct Open {
        std::vector<Point2> lower, upper;
        double a, b;
        int last;
    };
    std::vector<Open> open;
    // From a line without a gap on, so that none is cut by the paper's edge if it can be helped.
    int first = 0;
    for (int i = 0; i < n; ++i)
        if (steel[static_cast<std::size_t>(i)].size() == 1) { first = i; break; }
    for (int k = 0; k < n; ++k) {
        const int i = first + k;
        const auto& line = steel[static_cast<std::size_t>(i % n)];
        for (std::size_t g = 0; g + 1 < line.size(); ++g) {
            const double a = line[g][1] - low, b = line[g + 1][0] - low;
            auto same = std::find_if(open.begin(), open.end(), [&](const Open& o) { return o.last == i - 1 && a < o.b && b > o.a; });
            if (same == open.end()) open.push_back({{}, {}, a, b, i}), same = std::prev(open.end());
            same->lower.push_back({i * step, a}), same->upper.push_back({i * step, b});
            same->a = a, same->b = b, same->last = i;
        }
    }
    for (Open& each : open) {
        std::vector<Point2> closed;
        // Half a step on at both its sides, where it closes.
        closed.push_back({each.lower.front().x - step / 2.0, (each.lower.front().y + each.upper.front().y) / 2.0});
        closed.insert(closed.end(), each.lower.begin(), each.lower.end());
        closed.push_back({each.lower.back().x + step / 2.0, (each.lower.back().y + each.upper.back().y) / 2.0});
        closed.insert(closed.end(), each.upper.rbegin(), each.upper.rend());
        out.holes.push_back(std::move(closed));
    }
    return out;
}

bool profilePiece(NcPiece& piece, Kernel& kernel, const Shape& shape, const SketchFrame& f, core::ToolboxKind kind, const std::string& size, std::string& why) {
    using K = core::ToolboxKind;
    const auto values = core::toolboxSection(kind, size);
    if (!values) return why = "its section is unknown", false;
    piece.mass = values->mass;
    piece.surface = values->surface;
    piece.profile = joined(core::toolboxDesignation(core::Standard::Iso, kind, size, 0.0));
    const Vec Z = f.normal;
    const auto slice = [&](const Vec& origin, const Vec& y) { return SketchFrame{origin, Z, y, {Z[1] * y[2] - Z[2] * y[1], Z[2] * y[0] - Z[0] * y[2], Z[0] * y[1] - Z[1] * y[0]}}; };
    if (const auto tube = core::tubeSize(kind, size)) {
        piece.height = tube->h, piece.width = tube->b, piece.web = piece.flange = tube->t;
        if (tube->round) {
            piece.code = "RO";
            piece.width = 0.0;
            // Along its two sides: square ends are at the same places on both.
            double low = 1e300, high = -1e300, first = 1e300, last = -1e300;
            for (const Vec& way : {f.x, f.y}) {
                const auto cut = kernel.crossSection(shape, slice(f.origin, way));
                if (cut.empty()) return why = "a plane through it gives no outline", false;
                for (const core::Profile& each : cut)
                    for (const Point2& p : each.outer.points) low = std::min(low, p.x), high = std::max(high, p.x);
                for (const core::Profile& each : cut) {
                    double a = 1e300, b = -1e300;
                    for (const Point2& p : each.outer.points) a = std::min(a, p.x), b = std::max(b, p.x);
                    first = first > 1e299 ? a : std::max(first, a);
                    last = last < -1e299 ? b : std::min(last, b);
                }
            }
            for (const Vec& way : {f.x, f.y})
                for (const core::Profile& each : kernel.crossSection(shape, slice(f.origin, way)))
                    if (each.outer.points.size() != 4) return why = kRolledOut, false;
            if (first - low > 0.05 || high - last > 0.05) return why = kRolledOut, false;
            piece.length = high - low;
            return true;
        }
        piece.code = "M";
        // Drawn with its height along the sketch's x: seen from the front y is up.
        const Vec up = f.x, back = {-f.y[0], -f.y[1], -f.y[2]};
        const double h = tube->h / 2.0, b = tube->b / 2.0, t = tube->t / 2.0;
        const Vec foot = plus(f.origin, up, -h), front = plus(f.origin, back, -b);
        if (!faceOf(piece, kernel, shape, slice(plus(foot, back, -b + t), up), 'v', tube->h, 3.0 * tube->t, why) || !faceOf(piece, kernel, shape, slice(plus(front, up, h - t), back), 'o', tube->b, 3.0 * tube->t, why) ||
            !faceOf(piece, kernel, shape, slice(plus(front, up, -h + t), back), 'u', tube->b, 3.0 * tube->t, why) || !faceOf(piece, kernel, shape, slice(plus(foot, back, b - t), up), 'h', tube->h, 3.0 * tube->t, why)) return false;
        square(piece);
        return true;
    }
    const auto d = core::rolledDimensions(kind, size);
    if (!d) return why = "its section is unknown", false;
    piece.height = d->h, piece.width = d->b, piece.flange = d->tf, piece.web = d->tw, piece.radius = d->r;
    const Vec &X = f.x, &Y = f.y;
    if (kind == K::ZPurlin || kind == K::CPurlin) {
        // Rolled out of a coil and punched through its web alone.
        piece.code = kind == K::CPurlin ? "C" : "SO";
        if (!faceOf(piece, kernel, shape, slice(plus(plus(f.origin, Y, -d->h / 2.0), X, kind == K::CPurlin ? 0.5 * d->tw : 0.2 * d->tw), Y), 'v', d->h, 3.0 + d->r, why)) return false;
        square(piece);
        return true;
    }
    const bool angle = kind == K::EqualAngle || kind == K::UnequalAngle, channel = kind == K::Channel || kind == K::ChannelN;
    piece.code = angle ? "L" : channel ? "U" : "I";
    if (angle) {
        piece.flange = piece.web = d->tw;
        if (!faceOf(piece, kernel, shape, slice(plus(f.origin, X, 0.3 * d->tw), Y), 'v', d->h, 1.5 * d->tw, why) || !faceOf(piece, kernel, shape, slice(plus(f.origin, Y, 0.3 * d->tw), X), 'u', d->b, 1.5 * d->tw, why)) return false;
        square(piece);
        return true;
    }
    const Vec foot = plus(f.origin, Y, -d->h / 2.0);
    const Vec front = channel ? f.origin : plus(f.origin, X, -d->b / 2.0);
    const double in = 0.1 * d->tf;
    if (!faceOf(piece, kernel, shape, slice(channel ? plus(foot, X, 0.5 * d->tw) : foot, Y), 'v', d->h, 0.5, why) || !faceOf(piece, kernel, shape, slice(plus(front, Y, d->h / 2.0 - in), X), 'o', d->b, 3.0, why) ||
        !faceOf(piece, kernel, shape, slice(plus(front, Y, -d->h / 2.0 + in), X), 'u', d->b, 3.0, why)) return false;
    square(piece);
    return true;
}

bool platePiece(NcPiece& piece, Kernel& kernel, const Shape& shape, const SketchFrame& f, const Feature& made, std::string& why) {
    const auto depth = made.params.find("depth");
    if (depth == made.params.end() || depth->second <= 0.0) return why = "it is no straight extrusion", false;
    const ShapeProperties whole = kernel.properties(shape);
    const Vec centre = {whole.center[0], whole.center[1], whole.center[2]};
    double t = depth->second;
    // Through the middle of its thickness; a flat bar drawn by its end is cut along instead.
    SketchFrame at = f;
    at.origin = plus(f.origin, f.normal, dot(plus(centre, f.origin, -1.0), f.normal));
    std::vector<core::Profile> cut = kernel.crossSection(shape, at);
    if (cut.size() != 1) return why = cut.empty() ? "a plane through it gives no outline" : "it is in more pieces than one", false;
    const auto span = [](const core::Profile& p) {
        std::array<double, 4> box{1e300, 1e300, -1e300, -1e300};
        for (const Point2& q : core::outline(p.outer)) box = {std::min(box[0], q.x), std::min(box[1], q.y), std::max(box[2], q.x), std::max(box[3], q.y)};
        return box;
    };
    auto box = span(cut[0]);
    // The longest straight side: a strip drawn by its edge (a haunch's flange, a flat bar) is thinner
    // across that than it was extruded.
    {
        const std::vector<Point2>& corners = cut[0].outer.points;
        Point2 u{1.0, 0.0};
        double longest = 0.0;
        for (std::size_t i = 0; i < corners.size() && !cut[0].outer.isCircle; ++i) {
            const Point2 &a = corners[i], &b = corners[(i + 1) % corners.size()];
            const double l = std::hypot(b.x - a.x, b.y - a.y);
            if (l > longest + 1e-6) longest = l, u = {(b.x - a.x) / l, (b.y - a.y) / l};
        }
        double low = 1e300, high = -1e300;
        for (const Point2& q : corners) low = std::min(low, q.y * u.x - q.x * u.y), high = std::max(high, q.y * u.x - q.x * u.y);
        if (longest > 0.0 && high - low < t - 1e-6) {
            if (corners.size() != 4) return why = "it is neither a plate nor a profile of the tables", false;
            t = high - low;
            const Vec y = plus(plus({0, 0, 0}, f.x, u.x), f.y, u.y);
            const Vec& x = f.normal;
            const SketchFrame flat{centre, x, y, {x[1] * y[2] - x[2] * y[1], x[2] * y[0] - x[0] * y[2], x[0] * y[1] - x[1] * y[0]}};
            cut = kernel.crossSection(shape, flat);
            if (cut.size() != 1) return why = "it is in more pieces than one", false;
            box = span(cut[0]);
        }
    }
    // Its longer side along x.
    const bool turn = box[3] - box[1] > box[2] - box[0] + 1e-6;
    const auto lay = [&](NcPoint p) { return turn ? NcPoint{p.y - box[1], box[2] - p.x, p.r} : NcPoint{p.x - box[0], p.y - box[1], p.r}; };
    const auto add = [&](const Loop& loop, bool inner) {
        NcContour c{'v', inner, pointsOf(loop, inner)};
        for (NcPoint& p : c.points) p = lay(p);
        piece.contours.push_back(std::move(c));
    };
    add(cut[0].outer, false);
    for (const Loop& hole : cut[0].holes) {
        if (!hole.isCircle) {
            add(hole, true);
            continue;
        }
        const NcPoint c = lay({hole.center.x, hole.center.y, 0.0});
        piece.holes.push_back({'v', c.x, c.y, 2.0 * hole.radius});
    }
    piece.code = "B";
    piece.height = turn ? box[2] - box[0] : box[3] - box[1];
    piece.flange = piece.web = t;
    piece.mass = 7.85 * t;
    piece.surface = 2.0;
    char name[48];
    std::snprintf(name, sizeof name, "PL%g", std::round(t * 100.0) / 100.0);
    piece.profile = name;
    square(piece);
    return true;
}

// A plate may lie on either face and either way round: the one of the four whose file sorts first.
void settle(NcPiece& plate) {
    std::string best;
    NcPiece chosen;
    for (int way = 0; way < 4; ++way) {
        NcPiece p = plate;
        const bool flipX = (way & 1) != 0, flipY = (way & 2) != 0;
        const auto move = [&](double& x, double& y) {
            if (flipX) x = p.length - x;
            if (flipY) y = p.height - y;
        };
        for (core::NcHole& h : p.holes) move(h.x, h.y);
        for (NcContour& c : p.contours) {
            for (NcPoint& q : c.points) move(q.x, q.y);
            if (flipX != flipY) {
                std::vector<NcPoint> back;
                for (std::size_t i = c.points.size(); i-- > 0;) back.push_back({c.points[i].x, c.points[i].y, c.points[(i + c.points.size() - 1) % c.points.size()].r});
                c.points = std::move(back);
            }
            // From the corner nearest the start.
            const auto first = std::min_element(c.points.begin(), c.points.end(), [](const NcPoint& a, const NcPoint& b) { return std::pair(std::round(a.x * 100.0), std::round(a.y * 100.0)) < std::pair(std::round(b.x * 100.0), std::round(b.y * 100.0)); });
            std::rotate(c.points.begin(), first, c.points.end());
        }
        square(p);
        NcPiece bare = p;
        bare.name.clear(), bare.remark.clear();
        const std::string text = core::ncText(bare);
        if (best.empty() || text < best) best = text, chosen = std::move(p);
    }
    plate = std::move(chosen);
}

bool isWeld(const std::string& name) {
    std::string low = name;
    std::transform(low.begin(), low.end(), low.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return low.find("weld") != std::string::npos;
}

}  // namespace

void addNc(NcJob& job, Kernel& kernel, const core::Document& part, const std::string& name, const std::string& grade, int quantity) {
    const auto& all = part.features();
    const auto left = [&](const std::string& what, const std::string& why) {
        const std::string line = name + (what.empty() ? "" : ", " + what) + ": " + why;
        if (std::find(job.left.begin(), job.left.end(), line) == job.left.end()) job.left.push_back(line);
    };
    // What later features cut off a piece is on it; what they add is a piece of its own.
    for (const Feature& each : all) {
        const bool known = each.type == FeatureType::Extrude || each.type == FeatureType::Cut || each.type == FeatureType::Sketch || !part.isActive(each.id) || each.suppressed || each.type == FeatureType::Origin || each.type == FeatureType::Plane;
        if (!known) return left("", "it has features other than extrusions and cuts");
    }
    for (std::size_t i = 0; i < all.size(); ++i) {
        const Feature& made = all[i];
        if (made.type != FeatureType::Extrude || made.suppressed || !part.isActive(made.id) || isWeld(made.name) || (made.params.count("nc") && made.params.at("nc") <= 0.0)) continue;
        core::Document alone(core::DocumentType::Part, name);
        const auto copy = [&](const Feature& from) {
            Feature one = from;
            one.id = 0;
            std::vector<core::FeatureId> drawn = from.sketches;
            if (drawn.empty())
                if (const auto old = from.params.find("sketch"); old != from.params.end()) drawn = {static_cast<core::FeatureId>(old->second)};
            one.sketches.clear();
            one.params.erase("sketch");
            for (const core::FeatureId id : drawn) {
                const Feature* sketch = part.find(id);
                if (sketch == nullptr) return;
                Feature moved = *sketch;
                moved.id = 0;
                one.sketches.push_back(alone.addFeature(std::move(moved)));
            }
            alone.addFeature(std::move(one));
        };
        copy(made);
        for (std::size_t k = i + 1; k < all.size(); ++k)
            if (all[k].type == FeatureType::Cut && !all[k].suppressed && part.isActive(all[k].id)) copy(all[k]);
        const Feature* drawn = nullptr;
        for (const Feature& each : alone.features())
            if (each.sketch) {
                drawn = &each;
                break;
            }
        if (drawn == nullptr) continue;
        const BuildResult built = buildModel(kernel, alone);
        if (built.shape.isNull()) {
            left(made.name, "nothing of it is left");
            continue;
        }
        NcPiece piece;
        piece.grade = grade;
        piece.quantity = quantity;
        piece.remark = name + (made.name.empty() ? "" : ", " + made.name);
        const SketchFrame frame = core::frameOf(*drawn->sketch);
        std::string why;
        const auto profile = core::profileOfSketch(*drawn->sketch);
        const bool ok = profile && profile->first != core::ToolboxKind::FlatBar ? profilePiece(piece, kernel, built.shape, frame, profile->first, profile->second, why) : platePiece(piece, kernel, built.shape, frame, made, why);
        if (!ok && why == kRolledOut)
            if (auto tube = rolledOut(kernel, built.shape, frame, *core::tubeSize(profile->first, profile->second))) {
                tube->remark = piece.remark, tube->profile = piece.profile, tube->grade = grade, tube->quantity = quantity;
                tube->mass = kernel.properties(built.shape).volume * 7.85e-6;
                job.tubes.push_back(std::move(*tube));
                continue;
            }
        if (!ok) {
            left(made.name, why == kRolledOut ? "a round tube with holes or shaped ends: its cut is on the drawing" : why);
            continue;
        }
        if (piece.code != "B") {
            // A face that is whole says nothing.
            std::erase_if(piece.contours, [&](const NcContour& c) { return !c.inner && isRectangle(c, 0.0, piece.length, c.face == 'v' || c.face == 'h' ? piece.height : piece.width); });
        }
        if (piece.code == "B") settle(piece);
        // The file has to weigh what the solid does: what it cannot say shows here.
        const double solid = kernel.properties(built.shape).volume * 7.85e-6, filed = core::ncWeight(piece);
        if (std::fabs(solid - filed) > 0.02 * solid + 0.03) {
            char kg[64];
            std::snprintf(kg, sizeof kg, "its file has %.2f kg and the part %.2f kg", filed, solid);
            left(made.name, std::string(kg) + ": check it");
        }
        job.pieces.push_back(std::move(piece));
    }
}

void sortNc(NcJob& job, const std::string& order) {
    std::map<std::string, std::size_t> known;
    std::vector<NcPiece> out;
    for (NcPiece& each : job.pieces) {
        NcPiece bare = each;
        bare.remark.clear(), bare.name.clear(), bare.quantity = 1;
        // The same plate turned half round is the same plate; that much is not looked for.
        const auto [at, fresh] = known.try_emplace(core::ncText(bare), out.size());
        if (fresh) {
            out.push_back(std::move(each));
        } else {
            NcPiece& same = out[at->second];
            same.quantity += each.quantity;
            if (same.remark != each.remark && same.remark.find("...") == std::string::npos) same.remark += "...";
        }
    }
    std::stable_sort(out.begin(), out.end(), [](const NcPiece& a, const NcPiece& b) {
        if ((a.code == "B") != (b.code == "B")) return b.code == "B";
        if (a.profile != b.profile) return a.code == "B" ? a.web > b.web : a.mass > b.mass || (a.mass == b.mass && a.profile < b.profile);
        return a.length > b.length;
    });
    int bars = 0, plates = 0;
    for (NcPiece& each : out) {
        each.order = order;
        each.name = each.code == "B" ? "P" + std::to_string(++plates) : "B" + std::to_string(++bars);
        each.drawing = each.name;
    }
    job.pieces = std::move(out);
    // The tubes: alike ones have the same cut to a hundredth.
    std::vector<TubeTemplate> tubes;
    for (TubeTemplate& each : job.tubes) {
        const auto alike = [&](const TubeTemplate& o) {
            if (o.profile != each.profile || o.grade != each.grade || std::fabs(o.length - each.length) > 0.05 || std::fabs(o.mass - each.mass) > 0.001 || o.start.size() != each.start.size() || o.holes.size() != each.holes.size()) return false;
            for (std::size_t i = 0; i < o.holes.size(); ++i)
                if (o.holes[i].size() != each.holes[i].size() || std::hypot(o.holes[i][0].x - each.holes[i][0].x, o.holes[i][0].y - each.holes[i][0].y) > 0.1) return false;
            // Turned round its axis or end for end it is the same; one with holes is only looked at as it lies.
            const std::size_t n = o.start.size() - 1;
            for (const bool ends : {false, true})
                for (std::size_t shift = 0; shift < (o.holes.empty() ? n : 1); ++shift) {
                    bool same = true;
                    for (std::size_t i = 0; i < n && same; ++i) {
                        const std::size_t k = ends ? (n + shift - i) % n : (i + shift) % n;
                        const double a = ends ? each.length - each.stop[k].y : each.start[k].y, b = ends ? each.length - each.start[k].y : each.stop[k].y;
                        same = std::fabs(o.start[i].y - a) < 0.1 && std::fabs(o.stop[i].y - b) < 0.1;
                    }
                    if (same) return true;
                    if (ends && !o.holes.empty()) break;
                }
            return false;
        };
        if (const auto same = std::find_if(tubes.begin(), tubes.end(), alike); same != tubes.end()) {
            same->quantity += each.quantity;
            if (same->remark != each.remark && same->remark.find("...") == std::string::npos) same->remark += "...";
        } else {
            tubes.push_back(std::move(each));
        }
    }
    std::stable_sort(tubes.begin(), tubes.end(), [](const TubeTemplate& a, const TubeTemplate& b) { return a.profile != b.profile ? a.diameter > b.diameter : a.length > b.length; });
    for (std::size_t i = 0; i < tubes.size(); ++i) tubes[i].name = "T" + std::to_string(i + 1);
    job.tubes = std::move(tubes);
}

namespace {
// Concrete, and what is bought by the piece: bolts and what goes with them, gratings.
bool isBought(const core::Document& part) {
    if (part.appearance().material == "concrete") return true;
    static const std::vector<std::string> names = {"Head", "Nut", "Washer", "Anchor rod", "Threaded rod", "Taper washer", "Bearing bars", "Grating", "Trapezoidal sheet", "Sandwich panel", "Roof light", "Kerb", "Gate leaf", "Glazing", "Gutter", "Downpipe"};
    return std::any_of(part.features().begin(), part.features().end(), [](const Feature& each) {
        return (each.type == FeatureType::Extrude || each.type == FeatureType::Sweep || each.type == FeatureType::Loft) && (std::find(names.begin(), names.end(), each.name) != names.end() || (each.params.count("nc") && each.params.at("nc") < 0.0));
    });
}
}  // namespace

NcJob ncJob(Kernel& kernel, const core::JointModel& model, const std::function<bool(int, int)>& go) {
    NcJob job;
    int done = 0;
    for (const core::JointPart& part : model.parts) {
        if (go && !go(done, static_cast<int>(model.parts.size()))) break;
        ++done;
        if (!part.places.empty() && !isBought(part.part)) addNc(job, kernel, part.part, part.name, part.grade.empty() ? "S235" : part.grade, static_cast<int>(part.places.size()));
    }
    sortNc(job, model.name);
    return job;
}

NcJob ncJob(Kernel& kernel, const core::Document& document, const std::string& grade, const NcLoader& load) {
    NcJob job;
    if (document.type() == core::DocumentType::Part) {
        addNc(job, kernel, document, document.name(), grade, 1);
        sortNc(job, document.name());
        return job;
    }
    // Every file once, however many times and however deep it is in the assembly.
    std::map<std::string, int> count;
    std::vector<std::string> order;
    std::map<std::string, core::Document> known;
    const std::function<void(const core::Document&, int, int)> gather = [&](const core::Document& from, int times, int depth) {
        for (const core::Component& each : from.components()) {
            if (depth > 20) return;
            auto at = known.find(each.path);
            if (at == known.end()) {
                core::Document read(core::DocumentType::Part, each.name);
                if (!load(each.path, read)) {
                    if (count[each.path]++ == 0) job.left.push_back(each.name + ": it is no ctrl3CAD part");
                    continue;
                }
                at = known.emplace(each.path, std::move(read)).first;
            }
            if (at->second.type() == core::DocumentType::Assembly) {
                gather(at->second, times, depth + 1);
                continue;
            }
            if (count[each.path] == 0) order.push_back(each.path);
            count[each.path] += times;
        }
    };
    gather(document, 1, 0);
    for (const std::string& path : order) {
        const core::Document& part = known.at(path);
        if (!isBought(part)) addNc(job, kernel, part, part.name(), grade, count[path]);
    }
    sortNc(job, document.name());
    return job;
}

std::string templateDxf(const TubeTemplate& t) {
    std::string out = "0\r\nSECTION\r\n2\r\nHEADER\r\n9\r\n$ACADVER\r\n1\r\nAC1009\r\n9\r\n$INSUNITS\r\n70\r\n4\r\n0\r\nENDSEC\r\n0\r\nSECTION\r\n2\r\nENTITIES\r\n";
    char row[128];
    const auto line = [&](const std::vector<Point2>& points, bool closed, const char* layer, int colour) {
        std::snprintf(row, sizeof row, "0\r\nPOLYLINE\r\n8\r\n%s\r\n62\r\n%d\r\n66\r\n1\r\n70\r\n%d\r\n10\r\n0\r\n20\r\n0\r\n30\r\n0\r\n", layer, colour, closed ? 1 : 0);
        out += row;
        for (const Point2& p : points) {
            std::snprintf(row, sizeof row, "0\r\nVERTEX\r\n8\r\n%s\r\n10\r\n%.4f\r\n20\r\n%.4f\r\n30\r\n0\r\n", layer, p.x, p.y);
            out += row;
        }
        out += "0\r\nSEQEND\r\n";
    };
    // The outline to cut, the holes, and four lines along the tube to lay it on by.
    std::vector<Point2> around = t.start;
    around.insert(around.end(), t.stop.rbegin(), t.stop.rend());
    line(around, true, "CUT", 7);
    for (const auto& hole : t.holes) line(hole, true, "CUT", 7);
    const std::size_t n = t.start.size() - 1;
    for (std::size_t q = 0; q <= 4; ++q) line({t.start[q * n / 4], t.stop[q * n / 4]}, false, "AXES", 1);
    std::string what = t.name + " " + t.profile + " " + t.grade + " " + std::to_string(t.quantity) + "x " + t.remark;
    std::replace_if(what.begin(), what.end(), [](char c) { return c == '\n' || c == '\r'; }, ' ');
    std::snprintf(row, sizeof row, "0\r\nTEXT\r\n8\r\nTEXT\r\n62\r\n8\r\n10\r\n0\r\n20\r\n%.1f\r\n30\r\n0\r\n40\r\n%.1f\r\n1\r\n", -t.diameter / 8.0 - 5.0, std::max(3.0, t.diameter / 20.0));
    out += row + what + "\r\n0\r\nENDSEC\r\n0\r\nEOF\r\n";
    return out;
}

std::vector<std::string> writeNc(const NcJob& job, const std::string& folder, std::string& error) {
    namespace fs = std::filesystem;
    const fs::path home(std::u8string(folder.begin(), folder.end()));
    std::error_code code;
    fs::create_directories(home, code);
    std::vector<std::string> out;
    const auto write = [&](const std::string& name, const std::string& text) {
        const fs::path at = home / name;
        std::ofstream file(at, std::ios::binary);
        file << text;
        if (!file) return false;
        const std::u8string path = at.u8string();
        out.emplace_back(path.begin(), path.end());
        return true;
    };
    std::string list = "\xEF\xBB\xBF" "piece;quantity;profile;grade;length;width;thickness;kg;holes;of\r\n";
    char row[256];
    for (const NcPiece& p : job.pieces) {
        std::string text = core::ncText(p), lines;
        for (const char c : text) lines += c == '\n' ? std::string("\r\n") : std::string(1, c);
        if (!write(p.name + ".nc1", lines)) {
            error = "the file could not be written: " + p.name + ".nc1";
            return {};
        }
        std::snprintf(row, sizeof row, ";%d;%s;%s;%.1f;%.1f;%.1f;%.2f;%zu;", p.quantity, p.profile.c_str(), p.grade.c_str(), p.length, p.code == "B" ? p.height : 0.0, p.code == "B" ? p.web : 0.0, core::ncWeight(p), p.holes.size());
        std::string line = row;
        std::replace(line.begin(), line.end(), '.', ',');
        list += p.name + line + p.remark + "\r\n";
    }
    for (const TubeTemplate& t : job.tubes) {
        if (!write(t.name + ".dxf", templateDxf(t))) {
            error = "the file could not be written: " + t.name + ".dxf";
            return {};
        }
        std::snprintf(row, sizeof row, ";%d;%s;%s;%.1f;%.1f;%.1f;%.2f;%zu;", t.quantity, t.profile.c_str(), t.grade.c_str(), t.length, 0.0, 0.0, t.mass, t.holes.size());
        std::string line = row;
        std::replace(line.begin(), line.end(), '.', ',');
        list += t.name + line + t.remark + "\r\n";
    }
    if (!write("pieces.csv", list)) {
        error = "the file could not be written: pieces.csv";
        return {};
    }
    return out;
}

}  // namespace ctrl3d::geom
