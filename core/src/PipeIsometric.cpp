// The isometric drawing of a pipe route (ISO 6412-2 single lines, not to scale): the pipes as
// thick lines in the program's isometric view, flanges and caps at the ends, the welds as dots
// numbered, every straight dimensioned between its bends and branches, each piece's item number,
// the ends' coordinates, and beside it the parts list and the cut list.
#include <algorithm>
#include <map>
#include <cmath>
#include <cstdio>
#include <memory>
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
Point2 plus(const Point2& a, const Point2& b, double k = 1.0) { return {a.x + k * b.x, a.y + k * b.y}; }
Point2 lerp(const Point2& a, const Point2& b, double t) { return {a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t}; }
double length(const Point2& a) { return std::hypot(a.x, a.y); }
Point2 unit2(const Point2& a) {
    const double l = length(a);
    return l > 1e-12 ? Point2{a.x / l, a.y / l} : Point2{1, 0};
}

// The program's isometric view: from +X, +Y, +Z, Y up.
Point2 iso(const Vec3& v) { return {(v[0] - v[2]) / std::sqrt(2.0), (-v[0] + 2.0 * v[1] - v[2]) / std::sqrt(6.0)}; }

std::string lengthText(double mm) {
    char buffer[32];
    const double rounded = std::round(mm * 10.0) / 10.0;
    std::snprintf(buffer, sizeof buffer, std::fabs(rounded - std::round(rounded)) < 0.05 ? "%.0f" : "%.1f", rounded);
    return buffer;
}

// A run's points as a plan takes them: a millimetre apart at least, no point on a straight line.
std::vector<Vec3> cleaned(const PipeRun& run) {
    std::vector<Vec3> points;
    for (const auto& p : run.points) {
        if (points.empty() || norm(sub(p, points.back())) > 1.0) points.push_back(p);
    }
    for (std::size_t i = 1; i + 1 < points.size();) {
        const Vec3 a = unit(sub(points[i], points[i - 1])), b = unit(sub(points[i + 1], points[i]));
        if (dot(a, b) > std::cos(0.25 * kPi / 180.0)) points.erase(points.begin() + static_cast<long>(i));
        else ++i;
    }
    return points;
}

// An elevation in metres with its sign: "+4.500".
std::string elevationText(double mm) {
    char buffer[32];
    std::snprintf(buffer, sizeof buffer, "%+.3f", mm / 1000.0);
    return buffer;
}

struct Picture {
    Underlay drawn;
    void line(std::vector<Point2> points, const char* layer, double width = 0.0, int kind = 1) {
        Underlay::Path path;
        path.points = std::move(points);
        path.layer = layer;
        path.width = width;
        path.line = kind;
        drawn.paths.push_back(std::move(path));
    }
    void dot(const Point2& at, double radius, const char* layer) {
        Underlay::Path path;
        for (int i = 0; i < 16; ++i) {
            const double a = 2.0 * kPi * i / 16.0;
            path.points.push_back({at.x + radius * std::cos(a), at.y + radius * std::sin(a)});
        }
        path.closed = path.filled = true;
        path.layer = layer;
        drawn.paths.push_back(std::move(path));
    }
    void circle(const Point2& at, double radius, const char* layer) {
        Underlay::Path path;
        for (int i = 0; i < 32; ++i) {
            const double a = 2.0 * kPi * i / 32.0;
            path.points.push_back({at.x + radius * std::cos(a), at.y + radius * std::sin(a)});
        }
        path.closed = true;
        path.layer = layer;
        drawn.paths.push_back(std::move(path));
    }
    void text(const Point2& at, std::string text, double height, double angle, int align, int valign, const char* layer) {
        Underlay::Text t;
        t.at = at;
        t.text = std::move(text);
        t.height = height;
        t.angle = angle;
        t.align = align;
        t.valign = valign;
        t.layer = layer;
        drawn.texts.push_back(std::move(t));
    }
};

// One isometric sheet of a route: the whole of it, or with 'spool' the route thin and the
// spool's pieces thick, with only its welds, items and lists.
void drawIsometric(Drawing& drawing, Sheet& sheet, const PipeRoute& route, const RoutePlan& plan, const std::string& title,
                   const RouteSpool* spool) {
    const double thick = spool != nullptr ? 0.25 : 0.7;
    std::vector<bool> inSpool(plan.pieces.size(), spool == nullptr);
    if (spool != nullptr) {
        for (const std::size_t i : spool->pieces) inSpool[i] = true;
    }
    RoutePlan shown;  // what the lists hold
    for (std::size_t i = 0; i < plan.pieces.size(); ++i) {
        if (inSpool[i]) shown.pieces.push_back(plan.pieces[i]);
    }

    // Each run's straights drawn not to scale: a straight as long as its length to the power 0.7
    // (a long one does not crowd out the short ones), each the way it runs in the isometric view;
    // a branch from where its tee sits on its run.
    struct Run {
        std::vector<Vec3> points;
        std::vector<Point2> drawn;
    };
    std::vector<Run> runs(route.runs.size());
    const auto drawnLength = [](double l) { return std::pow(std::max(l, 1.0), 0.7); };
    // Where a point on a run lies in the drawing: run, straight and how far along it.
    const auto locate = [&](const Vec3& p, std::size_t upTo, Point2& at) {
        for (std::size_t r = 0; r < upTo; ++r) {
            const Run& run = runs[r];
            for (std::size_t i = 0; i + 1 < run.points.size() && i + 1 < run.drawn.size(); ++i) {
                const Vec3 d = sub(run.points[i + 1], run.points[i]);
                const double l = norm(d);
                const double t = dot(sub(p, run.points[i]), d) / (l * l);
                const Vec3 foot{run.points[i][0] + d[0] * t, run.points[i][1] + d[1] * t, run.points[i][2] + d[2] * t};
                if (t >= -1e-6 && t <= 1.0 + 1e-6 && norm(sub(p, foot)) < 1.0) {
                    at = lerp(run.drawn[i], run.drawn[i + 1], std::clamp(t, 0.0, 1.0));
                    return true;
                }
            }
        }
        return false;
    };
    double ratio = 0.0, measured = 0.0;  // drawn per true length, for a run that starts nowhere
    for (std::size_t r = 0; r < route.runs.size(); ++r) {
        Run& run = runs[r];
        run.points = cleaned(route.runs[r]);
        if (run.points.size() < 2) continue;
        Point2 start{0, 0};
        if (!locate(run.points.front(), r, start) && r > 0 && !runs[0].points.empty()) {
            const Point2 off = iso(sub(run.points.front(), runs[0].points.front()));
            const double k = measured > 0.0 ? ratio / measured : 1.0;
            start = plus(runs[0].drawn.front(), off, k);
        }
        run.drawn.push_back(start);
        for (std::size_t i = 0; i + 1 < run.points.size(); ++i) {
            const Vec3 d = sub(run.points[i + 1], run.points[i]);
            const double l = norm(d);
            run.drawn.push_back(plus(run.drawn.back(), iso(unit(d)), drawnLength(l)));
            ratio += drawnLength(l);
            measured += l;
        }
    }

    // Fitted into the sheet left of the lists, upright, as large as it goes.
    sheet.format = SheetFormat::A3;
    sheet.landscape = true;
    sheet.titleBlock.fields["title"] = title;
    sheet.titleBlock.fields["number"] = route.name;
    const Point2 low{45.0, 42.0}, high{235.0, 268.0};
    Point2 min{1e300, 1e300}, max{-1e300, -1e300};
    for (const Run& run : runs) {
        for (const Point2& p : run.drawn) {
            min = {std::min(min.x, p.x), std::min(min.y, p.y)};
            max = {std::max(max.x, p.x), std::max(max.y, p.y)};
        }
    }
    const double scale = max.x > min.x || max.y > min.y
                             ? std::min((high.x - low.x) / std::max(max.x - min.x, 1e-9), (high.y - low.y) / std::max(max.y - min.y, 1e-9))
                             : 1.0;
    const Point2 middle{(low.x + high.x) / 2.0, (low.y + high.y) / 2.0}, centre{(min.x + max.x) / 2.0, (min.y + max.y) / 2.0};
    for (Run& run : runs) {
        for (Point2& p : run.drawn) p = {middle.x + (p.x - centre.x) * scale, middle.y + (p.y - centre.y) * scale};
    }
    const auto paperOf = [&](const Vec3& p, Point2& at) { return locate(p, runs.size(), at); };

    Picture picture;
    // The pipes; the flanges and caps at the runs' ends.
    for (std::size_t r = 0; r < runs.size(); ++r) {
        const Run& run = runs[r];
        if (run.drawn.size() < 2) continue;
        picture.line(run.drawn, "PIPE", thick);
        const auto end = [&](const std::string& kind, const Point2& at, const Point2& inward) {
            const Point2 along = unit2(inward), across{-along.y, along.x};
            if (kind == "flange" || kind == "nozzle") {
                for (const double back : {0.0, 1.2}) {
                    const Point2 c = plus(at, along, back);
                    picture.line({plus(c, across, -3.0), plus(c, across, 3.0)}, "PIPE", thick);
                }
            } else if (kind == "cap") {
                std::vector<Point2> arc;
                for (int i = 0; i <= 12; ++i) {
                    const double a = kPi * i / 12.0;
                    arc.push_back(plus(plus(at, across, 2.5 * std::cos(a)), along, -2.5 * std::sin(a)));
                }
                picture.line(arc, "PIPE", thick);
            }
        };
        end(route.runs[r].start, run.drawn.front(), plus(run.drawn[1], run.drawn.front(), -1.0));
        end(route.runs[r].finish, run.drawn.back(), plus(run.drawn[run.drawn.size() - 2], run.drawn.back(), -1.0));
        // Where it starts and ends, in the assembly's coordinates.
        const auto where = [&](const Vec3& p, const Point2& at, const Point2& inward) {
            // Under the end, or over it when the pipe comes from below.
            const bool over = inward.y < -1e-6 && std::fabs(inward.y) > std::fabs(inward.x);
            picture.text(plus(at, {0.0, over ? 5.0 : -5.0}), "X " + lengthText(p[0]) + "  Y " + lengthText(p[1]) + "  Z " + lengthText(p[2]),
                         1.8, 0.0, 1, over ? 0 : 2, "TEXT");
        };
        Point2 onRun;
        if (r == 0 || !locate(run.points.front(), r, onRun) || route.runs[r].start != "open") {
            where(run.points.front(), run.drawn.front(), plus(run.drawn[1], run.drawn.front(), -1.0));
        }
        where(run.points.back(), run.drawn.back(), plus(run.drawn[run.drawn.size() - 2], run.drawn.back(), -1.0));
    }

    // Flanged joints on the straights: two strokes across the line.
    for (std::size_t r = 0; r < runs.size(); ++r) {
        for (std::size_t k = 0; k < route.runs[r].points.size(); ++k) {
            if (!route.runs[r].flangedAt(k)) continue;
            Point2 at;
            if (!locate(route.runs[r].points[k], runs.size(), at)) continue;
            // The direction of the straight it lies on, on the paper.
            Point2 along{1, 0};
            const Run& run = runs[r];
            for (std::size_t i = 0; i + 1 < run.drawn.size(); ++i) {
                const Vec3 d = sub(run.points[i + 1], run.points[i]);
                const double t = dot(sub(route.runs[r].points[k], run.points[i]), d) / dot(d, d);
                if (t > 0.0 && t < 1.0) along = unit2(plus(run.drawn[i + 1], run.drawn[i], -1.0));
            }
            const Point2 across{-along.y, along.x};
            for (const double off : {-0.7, 0.7}) {
                const Point2 c = plus(at, along, off);
                picture.line({plus(c, across, -3.0), plus(c, across, 3.0)}, "PIPE", thick);
            }
        }
    }

    // Valves: two triangles point to point across the line (ISO 6412-2), the stem's tick for
    // valves worked by a stem, a filled one for a check valve, a leg for a strainer.
    for (std::size_t r = 0; r < runs.size(); ++r) {
        for (std::size_t k = 0; k < route.runs[r].points.size(); ++k) {
            const std::string type = route.runs[r].valveAt(k);
            if (type.empty()) continue;
            bool made = false;  // a valve that could not be made is not drawn
            for (const RoutePiece& piece : plan.pieces) {
                if (piece.kind != PipingKind::Valve) continue;
                const Vec3 o = piece.placement.apply({0, 0, 0});
                const Vec3 axis = sub(piece.placement.apply({0, 1, 0}), o);
                const Vec3 v = sub(route.runs[r].points[k], o);
                const double t = dot(v, axis);
                made = made || (t > 0.0 && t < 2000.0 && norm(sub(v, Vec3{axis[0] * t, axis[1] * t, axis[2] * t})) < 1.0);
            }
            if (!made) continue;
            Point2 at;
            if (!locate(route.runs[r].points[k], runs.size(), at)) continue;
            Point2 along{1, 0};
            const Run& run = runs[r];
            for (std::size_t i = 0; i + 1 < run.drawn.size(); ++i) {
                const Vec3 d = sub(run.points[i + 1], run.points[i]);
                const double t = dot(sub(route.runs[r].points[k], run.points[i]), d) / dot(d, d);
                if (t > 0.0 && t < 1.0) along = unit2(plus(run.drawn[i + 1], run.drawn[i], -1.0));
            }
            const Point2 across{-along.y, along.x};
            const double half = 3.5, wide = 2.2;
            const Point2 a = plus(at, along, -half), b = plus(at, along, half);
            if (type != "flowmeter") {
                picture.line({plus(a, across, -wide), plus(a, across, wide), plus(b, across, -wide), plus(b, across, wide), plus(a, across, -wide)},
                             "PIPE", 0.5);
            }
            if (type == "flowmeter") {
                // A flowmeter: a box over the line, FE.
                picture.line({plus(plus(at, along, -3.5), across, -2.5), plus(plus(at, along, 3.5), across, -2.5), plus(plus(at, along, 3.5), across, 2.5),
                              plus(plus(at, along, -3.5), across, 2.5), plus(plus(at, along, -3.5), across, -2.5)},
                             "PIPE", 0.5);
                picture.text(plus(at, across, 5.0), "FE", 1.8, 0.0, 1, 0, "TEXT");
                continue;
            }
            if (type == "check") {
                Underlay::Path fill;
                fill.points = {plus(a, across, -wide), plus(a, across, wide), at};
                fill.closed = fill.filled = true;
                fill.layer = "PIPE";
                picture.drawn.paths.push_back(fill);
            } else if (type == "strainer") {
                picture.line({at, plus(plus(at, across, -4.0), along, 2.0)}, "PIPE", 0.5);
            } else if (type == "butterfly") {
                picture.line({plus(at, across, -wide), plus(at, across, wide)}, "PIPE", 0.5);
            } else {
                picture.line({at, plus(at, across, 4.0)}, "PIPE", 0.5);
                picture.line({plus(plus(at, across, 4.0), along, -1.5), plus(plus(at, across, 4.0), along, 1.5)}, "PIPE", 0.5);
            }
        }
    }

    // Instruments: a bubble on a leader, TI or PI.
    for (const RoutePiece& piece : plan.pieces) {
        if (piece.kind != PipingKind::Instrument) continue;
        const Vec3 axis = sub(piece.placement.apply({0, 1, 0}), piece.placement.apply({0, 0, 0}));
        const Vec3 base = piece.placement.apply({0, 0, 0});
        // Its boss stands on the pipe's centre line, as far below as the boss is high.
        Point2 at;
        bool found = false;
        for (double back = 0.0; back < 400.0 && !found; back += 1.0) {
            found = paperOf({base[0] - axis[0] * back, base[1] - axis[1] * back, base[2] - axis[2] * back}, at);
        }
        if (!found) continue;
        Point2 out = unit2(iso(axis));
        if (std::fabs(out.x) + std::fabs(out.y) < 1e-6) out = {0, 1};
        const Point2 centre = plus(at, out, 9.0);
        picture.line({at, plus(at, out, 5.5)}, "TEXT", 0.25);
        picture.circle(centre, 3.5, "TEXT");
        picture.text(centre, piece.choice.count("type") && piece.choice.at("type") == "thermometer" ? "TI" : "PI", 2.0, 0.0, 1, 1, "TEXT");
    }
    // Expansion joints: a zigzag across the line.
    for (const RoutePiece& piece : plan.pieces) {
        if (piece.kind != PipingKind::ExpansionJoint) continue;
        Point2 a, b;
        const auto ports = pipingPorts(piece.kind, piece.choice);
        if (ports.size() < 2 || !paperOf(piece.placement.apply(ports[0].point), a) || !paperOf(piece.placement.apply(ports[1].point), b)) continue;
        const Point2 mid = lerp(a, b, 0.5);
        const Point2 along = unit2(plus(b, a, -1.0)), across{-along.y, along.x};
        std::vector<Point2> zig;
        for (int i = 0; i <= 6; ++i) zig.push_back(plus(plus(mid, along, -3.0 + i), across, i % 2 ? 2.2 : -2.2));
        picture.line(zig, "PIPE", 0.5);
    }
    // Supports: a short stroke down from the line onto a base (a hanger's clamp: a stroke up); an
    // anchor a cross in a box, a guide two strokes beside the line; a spring a zigzag up to its
    // hanger or down to its base (two on a riser), a constant hanger's in a box. Each tagged as the
    // support list tags it (H1, H2...), with its elevation; a spring's size under it.
    std::map<std::size_t, const SupportLoad*> tagOf;
    const std::vector<SupportLoad> supportLoads = spool == nullptr ? routeSupportLoads(route, plan) : std::vector<SupportLoad>{};
    for (const SupportLoad& l : supportLoads) {
        if (l.piece != static_cast<std::size_t>(-1)) tagOf[l.piece] = &l;
    }
    const auto spring = [&](const Point2& from, const Point2& to, bool boxed) {
        const Point2 d{to.x - from.x, to.y - from.y};
        const double length = std::hypot(d.x, d.y);
        const Point2 along = unit2(d), across{-along.y, along.x};
        std::vector<Point2> zig = {from, plus(from, along, length * 0.2)};
        for (int i = 1; i <= 6; ++i) zig.push_back(plus(plus(from, along, length * (0.2 + 0.1 * i)), across, i % 2 ? 1.4 : -1.4));
        zig.push_back(plus(from, along, length * 0.9));
        zig.push_back(to);
        picture.line(zig, "PIPE", 0.35);
        picture.line({plus(to, across, -2.2), plus(to, across, 2.2)}, "PIPE", 0.5);
        if (boxed) {
            const Point2 a = plus(plus(from, along, length * 0.15), across, -2.4), b = plus(plus(from, along, length * 0.95), across, 2.4);
            picture.line({a, plus(a, along, length * 0.8), b, plus(b, along, -length * 0.8), a}, "PIPE", 0.25);
        }
    };
    for (std::size_t index = 0; index < plan.pieces.size(); ++index) {
        const RoutePiece& piece = plan.pieces[index];
        if (piece.kind != PipingKind::Support && piece.kind != PipingKind::Spring) continue;
        Point2 at;
        if (!paperOf(piece.placement.apply({0, 0, 0}), at)) continue;
        const std::string supportType = piece.choice.count("type") ? piece.choice.at("type") : std::string();
        Point2 tagAt{at.x + 3.0, at.y - 5.0};
        if (piece.kind == PipingKind::Spring) {
            const std::string mount = piece.choice.count("mount") ? piece.choice.at("mount") : std::string("hanger");
            const bool boxed = supportType == "constant";
            if (mount == "riser") {
                for (const double side : {-1.0, 1.0}) spring({at.x + side * 2.0, at.y}, {at.x + side * 2.0, at.y - 8.0}, boxed);
                tagAt = {at.x + 4.0, at.y - 6.0};
            } else if (mount == "base") {
                spring(at, {at.x, at.y - 9.0}, boxed);
                tagAt = {at.x + 2.5, at.y - 8.0};
            } else {
                spring(at, {at.x, at.y + 9.0}, boxed);
                tagAt = {at.x + 3.0, at.y - 5.0};
            }
        } else if (supportType == "anchor") {
            picture.line({{at.x - 2.5, at.y - 2.5}, {at.x + 2.5, at.y - 2.5}, {at.x + 2.5, at.y + 2.5}, {at.x - 2.5, at.y + 2.5}, {at.x - 2.5, at.y - 2.5}},
                         "PIPE", 0.5);
            picture.line({{at.x - 2.5, at.y - 2.5}, {at.x + 2.5, at.y + 2.5}}, "PIPE", 0.5);
            picture.line({{at.x - 2.5, at.y + 2.5}, {at.x + 2.5, at.y - 2.5}}, "PIPE", 0.5);
        } else if (supportType == "guide") {
            const Vec3 axis = sub(piece.placement.apply({0, 1, 0}), piece.placement.apply({0, 0, 0}));
            const Point2 along = unit2(iso(axis)), across{-along.y, along.x};
            for (const double side : {-1.8, 1.8}) {
                picture.line({plus(plus(at, across, side), along, -2.5), plus(plus(at, across, side), along, 2.5)}, "PIPE", 0.5);
            }
        } else {
            const double sign = supportType == "clamp" ? 1.0 : -1.0;
            const Point2 foot{at.x, at.y + sign * 3.5};
            picture.line({at, foot}, "PIPE", 0.35);
            picture.line({{foot.x - 2.0, foot.y}, {foot.x + 2.0, foot.y}}, "PIPE", 0.5);
            tagAt = {at.x + 3.0, at.y - 5.0};
        }
        // The tag: its mark in a flag, its elevation, a spring's size.
        const auto tag = tagOf.find(index);
        if (tag == tagOf.end()) continue;
        const SupportLoad& l = *tag->second;
        const double w = 2.2 * 0.75 * static_cast<double>(l.mark.size()) + 2.0;
        picture.line({{tagAt.x, tagAt.y - 1.8}, {tagAt.x + w, tagAt.y - 1.8}, {tagAt.x + w + 1.5, tagAt.y}, {tagAt.x + w, tagAt.y + 1.8},
                      {tagAt.x, tagAt.y + 1.8}, {tagAt.x, tagAt.y - 1.8}},
                     "TEXT", 0.18);
        picture.text({tagAt.x + 1.0, tagAt.y}, l.mark, 2.2, 0.0, 0, 1, "TEXT");
        std::string under = "EL " + elevationText(l.point[1]);
        if (l.spring.ok) under += l.spring.type == "variable" ? " VS " + l.spring.size + l.spring.series : " CH " + l.spring.size;
        picture.text({tagAt.x, tagAt.y - 3.4}, under, 1.8, 0.0, 0, 1, "TEXT");
    }

    // The spool over the route: each of its pieces thick along its centre line, a bend through
    // its corner, a tee from its middle to its ends.
    if (spool != nullptr) {
        std::vector<Vec3> corners;
        for (const PipeRun& r : route.runs) {
            for (const auto& p : r.points) corners.push_back(p);
        }
        for (const std::size_t i : spool->pieces) {
            const RoutePiece& piece = plan.pieces[i];
            std::vector<Vec3> ends;
            if (piece.kind == PipingKind::BentPipe) {
                // Through its corners, which lie on the route's lines.
                std::vector<Point2> path;
                for (const auto& c : bendPathFrom(piece.choice.at("path"))) {
                    Point2 at;
                    if (paperOf(piece.placement.apply(c), at)) path.push_back(at);
                }
                if (path.size() >= 2) picture.line(path, "PIPE", 0.9);
                continue;
            }
            if (piece.kind == PipingKind::Pipe) {
                ends = {piece.placement.apply({0, 0, 0}), piece.placement.apply({0, piece.length, 0})};
            } else {
                for (const PipingPort& port : pipingPorts(piece.kind, piece.choice)) ends.push_back(piece.placement.apply(port.point));
            }
            if (ends.size() < 2) continue;
            std::vector<Point2> drawnEnds;
            for (const Vec3& e : ends) {
                Point2 at;
                if (paperOf(e, at)) drawnEnds.push_back(at);
            }
            if (drawnEnds.size() < 2) continue;
            if (piece.kind == PipingKind::Elbow) {
                const Vec3* best = nullptr;
                double nearest = 1e300;
                for (const Vec3& c : corners) {
                    const double d = norm(sub(c, ends[0])) + norm(sub(c, ends[1]));
                    if (d < nearest) {
                        nearest = d;
                        best = &c;
                    }
                }
                Point2 corner;
                if (best != nullptr && paperOf(*best, corner)) {
                    picture.line({drawnEnds[0], corner, drawnEnds[1]}, "PIPE", 0.9);
                    continue;
                }
            }
            if (piece.kind == PipingKind::Tee) {
                Point2 middle;
                if (paperOf(piece.placement.apply({0, 0, 0}), middle)) {
                    for (const Point2& e : drawnEnds) picture.line({middle, e}, "PIPE", 0.9);
                    continue;
                }
            }
            picture.line({drawnEnds.front(), drawnEnds.back()}, "PIPE", 0.9);
        }
    }

    // Dimensions: each straight between its bends and the branches on it, its true length.
    for (std::size_t r = 0; r < runs.size(); ++r) {
        const Run& run = runs[r];
        for (std::size_t i = 0; i + 1 < run.points.size() && i + 1 < run.drawn.size(); ++i) {
            const Vec3 d = sub(run.points[i + 1], run.points[i]);
            const double l = norm(d);
            std::vector<double> marks = {0.0, 1.0};
            for (std::size_t b = r + 1; b < runs.size(); ++b) {
                if (runs[b].points.empty()) continue;
                const double t = dot(sub(runs[b].points.front(), run.points[i]), d) / (l * l);
                const Vec3 foot{run.points[i][0] + d[0] * t, run.points[i][1] + d[1] * t, run.points[i][2] + d[2] * t};
                if (t > 1e-6 && t < 1.0 - 1e-6 && norm(sub(runs[b].points.front(), foot)) < 1.0) marks.push_back(t);
            }
            for (std::size_t k = 0; k < route.runs[r].points.size(); ++k) {
                if (!route.runs[r].flangedAt(k) && route.runs[r].valveAt(k).empty() && !route.runs[r].fieldWeldAt(k)) continue;
                const Vec3& p = route.runs[r].points[k];
                const double t = dot(sub(p, run.points[i]), d) / (l * l);
                const Vec3 foot{run.points[i][0] + d[0] * t, run.points[i][1] + d[1] * t, run.points[i][2] + d[2] * t};
                if (t > 1e-6 && t < 1.0 - 1e-6 && norm(sub(p, foot)) < 1.0) marks.push_back(t);
            }
            std::sort(marks.begin(), marks.end());
            const Point2 a = run.drawn[i], b = run.drawn[i + 1];
            const Point2 along = unit2(plus(b, a, -1.0));
            Point2 across{-along.y, along.x};
            if (across.y < 0.0 || (std::fabs(across.y) < 1e-9 && across.x > 0.0)) across = {-across.x, -across.y};
            const double off = 7.0;
            for (std::size_t m = 0; m + 1 < marks.size(); ++m) {
                const Point2 p0 = lerp(a, b, marks[m]), p1 = lerp(a, b, marks[m + 1]);
                const Point2 q0 = plus(p0, across, off), q1 = plus(p1, across, off);
                picture.line({plus(p0, across, 1.5), plus(q0, across, 1.5)}, "DIM");
                picture.line({plus(p1, across, 1.5), plus(q1, across, 1.5)}, "DIM");
                picture.line({q0, q1}, "DIM");
                for (const Point2& q : {q0, q1}) {  // oblique strokes (ISO 129-1)
                    const Point2 slash = unit2(plus(along, across));
                    picture.line({plus(q, slash, -1.5), plus(q, slash, 1.5)}, "DIM");
                }
                double angle = std::atan2(along.y, along.x) * 180.0 / kPi;
                if (angle > 90.0) angle -= 180.0;
                if (angle < -90.0) angle += 180.0;
                picture.text(plus(lerp(q0, q1, 0.5), across, 0.8), lengthText((marks[m + 1] - marks[m]) * l), 2.5, angle, 1, 0, "DIM");
            }
        }
    }

    // The welds, numbered along the route.
    // Numbered as the weld list numbers them; a field weld a ring. A spool's sheet shows its own
    // welds and the field welds at its ends.
    std::vector<bool> weldShown(plan.welds.size(), spool == nullptr);
    if (spool != nullptr) {
        for (const std::size_t w : spool->welds) weldShown[w] = true;
        for (std::size_t w = 0; w < plan.welds.size(); ++w) {
            if (!plan.welds[w].field) continue;
            for (const std::size_t i : spool->pieces) {
                const RoutePiece& piece = plan.pieces[i];
                if (piece.kind != PipingKind::Pipe) continue;
                for (const double y : {0.0, piece.length}) {
                    if (norm(sub(piece.placement.apply({0, y, 0}), plan.welds[w].point)) < 1.0) weldShown[w] = true;
                }
            }
        }
    }
    int weldNumber = 0;
    for (std::size_t w = 0; w < plan.welds.size(); ++w) {
        const RouteWeld& weld = plan.welds[w];
        ++weldNumber;
        Point2 at;
        if (!weldShown[w] || !paperOf(weld.point, at)) continue;
        if (weld.field) {
            picture.circle(at, 1.2, "WELD");
        } else {
            picture.dot(at, 0.9, "WELD");
        }
        picture.text(plus(at, {1.2, -1.2}), "W" + std::to_string(weldNumber) + (weld.field ? " F" : ""), 1.8, 0.0, 0, 2, "WELD");
    }

    // Each piece's item number, as the parts list numbers it.
    const std::vector<RouteBillLine> bill = routeBill(shown);
    const auto itemOf = [&](const RoutePiece& piece) {
        const std::string name = piece.kind == PipingKind::Pipe ? piece.name.substr(0, piece.name.rfind(" - ")) : piece.name;
        for (std::size_t i = 0; i < bill.size(); ++i) {
            if (bill[i].name == name) return static_cast<int>(i + 1);
        }
        return 0;
    };
    // One balloon for the same item at one spot (the two flanges and gaskets at a valve), and
    // balloons that would overlap moved further out.
    int side = 1;
    std::vector<std::pair<Point2, int>> pointed;
    std::vector<Point2> balloons;
    const auto apart = [](Point2 a, Point2 b) { return std::hypot(a.x - b.x, a.y - b.y); };
    for (std::size_t index = 0; index < plan.pieces.size(); ++index) {
        const RoutePiece& piece = plan.pieces[index];
        if (!inSpool[index] || piece.kind == PipingKind::Studs || piece.kind == PipingKind::Support || piece.kind == PipingKind::Insulation ||
            piece.kind == PipingKind::Instrument) {
            continue;
        }
        Vec3 local = piece.kind == PipingKind::Pipe ? Vec3{0, piece.length / 2.0, 0} : Vec3{0, 0, 0};
        if (piece.kind == PipingKind::BentPipe) {
            // Halfway along its first leg.
            const auto corners = bendPathFrom(piece.choice.at("path"));
            if (corners.size() >= 2) local = {corners[1][0] / 2.0, corners[1][1] / 2.0, corners[1][2] / 2.0};
        }
        Point2 at;
        if (!paperOf(piece.placement.apply(local), at)) continue;
        const int item = itemOf(piece);
        bool twice = false;
        for (const auto& [p, i] : pointed) twice = twice || (i == item && apart(p, at) < 12.0);
        if (twice) continue;
        pointed.push_back({at, item});
        const Vec3 axis = sub(piece.placement.apply({0, 1, 0}), piece.placement.apply({0, 0, 0}));
        const Point2 along = unit2(iso(axis));
        Point2 across{-along.y, along.x};
        across = {across.x * side, across.y * side};
        side = -side;
        Point2 balloon = plus(at, across, 14.0);
        for (double out = 14.0; out < 60.0; out += 8.0) {
            balloon = plus(at, across, out);
            bool free = true;
            for (const Point2& b : balloons) free = free && apart(b, balloon) > 7.0;
            if (free) break;
        }
        balloons.push_back(balloon);
        picture.circle(balloon, 3.2, "ITEM");
        picture.line({plus(at, across, 1.0), plus(balloon, across, -3.2)}, "ITEM");
        picture.text(balloon, std::to_string(itemOf(piece)), 2.5, 0.0, 1, 1, "ITEM");
    }

    // The axes, and what the drawing is.
    const Point2 axes{30.0, 22.0};
    const std::pair<Vec3, const char*> directions[] = {{{1, 0, 0}, "X"}, {{0, 1, 0}, "Y"}, {{0, 0, 1}, "Z"}};
    for (const auto& [direction, name] : directions) {
        const Point2 tip = plus(axes, iso(direction), 10.0);
        picture.line({axes, tip}, "TEXT");
        picture.text(plus(axes, iso(direction), 12.5), name, 2.5, 0.0, 1, 1, "TEXT");
    }
    std::string pipeClass;
    for (const PipingField& field : routeFields(route.spec)) {
        if ((field.id == "system" && field.value != "butt-weld") || field.id == "standard" || field.id == "size" || field.id == "wall" ||
            field.id == "flangeRating") {
            pipeClass += (pipeClass.empty() ? "" : ", ") + pipingOptionName(field.id == "flangeRating" ? "rating" : field.id, field.value);
        }
    }
    picture.text({50.0, 24.0}, "Isometric, not to scale. Dimensions between centre lines in mm.", 2.5, 0.0, 0, 0, "TEXT");
    picture.text({50.0, 19.0}, "Pipe class: " + pipeClass + (plan.welds.empty() || plan.welds.front().joint == "BW" ? ". Welds: " : ". Joints: ") + std::to_string(weldNumber) + ".", 2.5, 0.0, 0, 0, "TEXT");
    if (spool != nullptr) {
        picture.text({50.0, 29.0}, "Spool " + spool->name + " (thick), shop welds " + std::to_string(spool->welds.size()) + "; the rest of the route thin.",
                     2.5, 0.0, 0, 0, "TEXT");
    }
    for (std::size_t i = 0; spool == nullptr && i < plan.problems.size(); ++i) {
        picture.text({50.0, 29.0 + 3.5 * static_cast<double>(i)}, "Not made: " + plan.problems[i], 2.5, 0.0, 0, 0, "TEXT");
    }
    picture.drawn.source.clear();
    picture.drawn.measure();

    Annotation lines;
    lines.kind = AnnotationKind::Underlay;
    lines.view = 0;
    lines.id = drawing.nextAnnotationId++;
    lines.place = {0.0, 0.0};
    lines.radius = 1.0;
    lines.underlay = std::make_shared<const Underlay>(std::move(picture.drawn));
    sheet.annotations.push_back(std::move(lines));

    // The parts list and the cut list on the right, over the title block.
    DrawingTable parts;
    parts.id = 1;
    parts.widths = {10.0, 112.0, 10.0, 18.0};
    parts.cells.push_back({"Item", "Description", "Qty", "Length"});
    for (std::size_t i = 0; i < bill.size(); ++i) {
        parts.cells.push_back({std::to_string(i + 1), bill[i].name, std::to_string(bill[i].count),
                               bill[i].length > 0.0 ? lengthText(bill[i].length)
                               : bill[i].area > 0.0 ? lengthText(std::round(bill[i].area * 100.0) / 100.0) + " m²"
                                                    : std::string()});
    }
    DrawingTable cuts;
    cuts.id = 2;
    cuts.widths = {112.0, 20.0, 18.0};
    cuts.cells.push_back({"Cut list", "Length", "Qty"});
    for (const RouteCut& cut : routeCuts(shown)) {
        cuts.cells.push_back({cut.pipe, lengthText(cut.length), std::to_string(cut.count)});
    }
    const double right = sheet.size()[0] - 10.0;
    cuts.at = {right - 150.0, 52.0};
    parts.at = {right - 150.0, cuts.at.y + cuts.rowHeight * static_cast<double>(cuts.cells.size()) + 6.0};
    sheet.tables = {parts, cuts};

}

// The support list: each support and held end with its place, load and movement, and its spring's
// data (the spring hanger schedule), as many sheets as it takes.
void addSupportSheets(Drawing& drawing, const PipeRoute& route, const RoutePlan& plan, const std::string& title) {
    const bool any = std::any_of(plan.pieces.begin(), plan.pieces.end(),
                                 [](const RoutePiece& p) { return p.kind == PipingKind::Support || p.kind == PipingKind::Spring; });
    if (!any) return;
    const std::vector<SupportLoad> loads = routeSupportLoads(route, plan);
    Sheet blank;
    blank.format = SheetFormat::A3;
    blank.landscape = true;
    blank.titleBlock = drawing.sheets.front().titleBlock;
    constexpr std::size_t kRows = 26;
    const auto kn = [](double n) {
        char buffer[32];
        std::snprintf(buffer, sizeof buffer, "%.2f", n / 1000.0);
        return std::string(buffer);
    };
    const auto mm1 = [](double v) {
        char buffer[32];
        std::snprintf(buffer, sizeof buffer, "%+.1f", v);
        return std::string(buffer);
    };
    for (std::size_t first = 0; first < loads.size(); first += kRows) {
        Sheet sheet = blank;
        sheet.name = "Supports" + (loads.size() > kRows ? " " + std::to_string(first / kRows + 1) : std::string());
        sheet.titleBlock.fields["title"] = title + " - support list";
        DrawingTable table;
        table.id = 1;
        table.widths = {14.0, 64.0, 22.0, 22.0, 22.0, 18.0, 18.0, 52.0, 17.0, 17.0, 14.0, 14.0, 91.0};
        table.cells.push_back({"Mark", "Type", "X", "EL", "Z", "Load kN", "Move mm", "Spring", "Hot kN", "Cold kN", "Var %", "Rod", "Notes"});
        for (std::size_t i = first; i < std::min(loads.size(), first + kRows); ++i) {
            const SupportLoad& l = loads[i];
            std::string springText, hot, cold, var, note;
            if (l.spring.ok && l.spring.type == "variable") {
                springText = "Variable size " + l.spring.size + " " + l.spring.series + (l.count > 1 ? " (2x)" : "");
                hot = kn(l.spring.hot);
                cold = kn(l.spring.cold);
                char buffer[32];
                std::snprintf(buffer, sizeof buffer, "%.1f", l.spring.variability * 100.0);
                var = buffer;
                std::snprintf(buffer, sizeof buffer, "%.1f", l.spring.rate);
                note = std::string("rate ") + buffer + " N/mm; " + (l.mount == "hanger" ? "hung from above" : l.mount == "base" ? "on the steel below" : "two under the riser clamp");
            } else if (l.spring.ok) {
                springText = "Constant size " + l.spring.size + ", travel " + lengthText(l.spring.travel) + (l.count > 1 ? " (2x)" : "");
                hot = cold = kn(l.spring.hot);
                var = "0";
                note = l.mount == "hanger" ? "hung from above" : l.mount == "base" ? "on the steel below" : "two under the riser clamp";
            } else if (l.what == "nozzle" || l.what == "flanged end") {
                note = "carried by the equipment";
            }
            if (!l.ok) note = l.text;
            const std::string type = l.what == "variable spring"   ? std::string(l.mount == "hanger" ? "Variable spring hanger" : "Variable spring support")
                                     : l.what == "constant hanger" ? std::string(l.mount == "hanger" ? "Constant hanger" : "Constant support")
                                     : l.what == "nozzle"          ? std::string("Equipment nozzle")
                                     : l.what == "flanged end"     ? std::string("Flanged end")
                                                                   : std::string(supportTypeName(l.what));
            table.cells.push_back({l.mark == "start" ? "Start" : l.mark == "end" ? "End" : l.mark, type, lengthText(std::round(l.point[0])), elevationText(l.point[1]), lengthText(std::round(l.point[2])), kn(l.load),
                                   mm1(l.movement), springText, hot, cold, var, l.rod, note});
        }
        table.at = {20.0, sheet.size()[1] - 20.0 - table.rowHeight * static_cast<double>(table.cells.size())};
        DrawingTable notes;
        notes.id = 2;
        notes.widths = {365.0};
        notes.cells = {{"Notes"},
                       {"Load: hot (operating) weight carried, in kN. Move: vertical, warming up, + up. A variable spring is set to its cold load;"},
                       {"springs come locked (travel stops) at it: take the stops out after the pressure test, before start-up."}};
        notes.at = {20.0, table.at.y - 6.0 - notes.rowHeight * 3.0};
        sheet.tables = {table, notes};
        drawing.sheets.push_back(sheet);
    }
}

}  // namespace

Document routeIsometric(const PipeRoute& route, const std::string& title) {
    const RoutePlan plan = planRoute(route);
    Drawing drawing;
    drawIsometric(drawing, drawing.sheets.front(), route, plan, title, nullptr);
    addSupportSheets(drawing, route, plan, title);
    Document document(DocumentType::Drawing, title);
    document.setDrawing(std::move(drawing));
    return document;
}

Document routeSpoolDrawing(const PipeRoute& route, const std::string& title) {
    const RoutePlan plan = planRoute(route);
    Drawing drawing;
    drawIsometric(drawing, drawing.sheets.front(), route, plan, title, nullptr);
    drawing.sheets.front().name = "Route";
    const Sheet blank = [&] {
        Sheet sheet;
        sheet.format = SheetFormat::A3;
        sheet.landscape = true;
        sheet.titleBlock = drawing.sheets.front().titleBlock;
        return sheet;
    }();
    // The weld list, as many sheets as it takes.
    const std::vector<RouteWeldLine> welds = routeWeldList(route, plan);
    constexpr std::size_t kRows = 28;
    for (std::size_t first = 0; first < welds.size() || first == 0; first += kRows) {
        Sheet sheet = blank;
        sheet.name = "Welds" + (welds.size() > kRows ? " " + std::to_string(first / kRows + 1) : std::string());
        sheet.titleBlock.fields["title"] = title + " - weld list";
        DrawingTable table;
        table.id = 1;
        table.widths = {14.0, 34.0, 14.0, 12.0, 18.0, 190.0};
        table.cells.push_back({"Weld", "Spool", "Shop", "Type", "Pipe", "Joins"});
        for (std::size_t i = first; i < std::min(welds.size(), first + kRows); ++i) {
            const RouteWeldLine& w = welds[i];
            table.cells.push_back({w.number, w.spool, w.field ? "Field" : "Shop", w.type, lengthText(w.outside), w.joins});
        }
        table.at = {25.0, sheet.size()[1] - 20.0 - table.rowHeight * static_cast<double>(table.cells.size())};
        sheet.tables = {table};
        drawing.sheets.push_back(sheet);
        if (welds.empty()) break;
    }
    // The bending tables of the bent pipes.
    const std::vector<RouteBend> bends = routeBends(plan);
    if (!bends.empty()) {
        Sheet sheet = blank;
        sheet.name = "Bending";
        sheet.titleBlock.fields["title"] = title + " - bending";
        double top = sheet.size()[1] - 20.0;
        int id = 1;
        for (const RouteBend& bend : bends) {
            DrawingTable table;
            table.id = id++;
            table.widths = {150.0, 26.0, 26.0, 26.0, 26.0};
            table.cells.push_back({bend.name + " (R " + lengthText(bend.radius) + ", cut " + lengthText(bend.table.developed) + ")", "Step",
                                   "Y feed", "B turn", "C bend"});
            for (std::size_t i = 0; i < bend.table.steps.size(); ++i) {
                const BendStep& step = bend.table.steps[i];
                table.cells.push_back({"", std::to_string(i + 1), lengthText(step.feed), step.angle > 0.0 ? lengthText(step.rotation) + "°" : "",
                                       step.angle > 0.0 ? lengthText(step.angle) + "°" : ""});
            }
            const double height = table.rowHeight * static_cast<double>(table.cells.size());
            if (top - height < 60.0 && top < sheet.size()[1] - 20.0) {
                drawing.sheets.push_back(sheet);
                sheet.tables.clear();
                top = sheet.size()[1] - 20.0;
            }
            table.at = {25.0, top - height};
            top -= height + 6.0;
            sheet.tables.push_back(table);
        }
        drawing.sheets.push_back(sheet);
    }
    addSupportSheets(drawing, route, plan, title);
    // A sheet for each spool.
    for (const RouteSpool& spool : routeSpools(route, plan)) {
        Sheet sheet = blank;
        sheet.name = spool.name;
        drawing.sheets.push_back(sheet);
        drawIsometric(drawing, drawing.sheets.back(), route, plan, "Spool " + spool.name, &spool);
        drawing.sheets.back().titleBlock.fields["number"] = spool.name;
    }
    Document document(DocumentType::Drawing, title);
    document.setDrawing(std::move(drawing));
    return document;
}

}  // namespace ctrl3d::core::piping
