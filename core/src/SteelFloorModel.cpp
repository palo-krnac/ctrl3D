// The hall's floor, the bars in it and in the blocks, the gutters: as solids, for SteelHallModel.cpp.

#include <algorithm>
#include <cmath>
#include <map>

#include "HallParts.h"
#include "ctrl3d/core/SteelFloor.h"

namespace ctrl3d::core {

using namespace parts;

namespace {

// A path through these points, its corners rounded to this radius.
Sketch roundedPath(Sketch out, const std::vector<Point2>& points, double radius) {
    Point2 from = points.front();
    for (std::size_t i = 1; i + 1 < points.size(); ++i) {
        const Point2 p = points[i], a = points[i - 1], b = points[i + 1];
        const double la = std::hypot(a.x - p.x, a.y - p.y), lb = std::hypot(b.x - p.x, b.y - p.y);
        const Point2 u{(a.x - p.x) / la, (a.y - p.y) / la}, v{(b.x - p.x) / lb, (b.y - p.y) / lb};
        const double half = std::acos(std::clamp(u.x * v.x + u.y * v.y, -1.0, 1.0)) / 2.0, back = radius / std::tan(half);
        const Point2 s{p.x + u.x * back, p.y + u.y * back}, e{p.x + v.x * back, p.y + v.y * back};
        const double mx = u.x + v.x, my = u.y + v.y, m = std::hypot(mx, my), to = radius / std::sin(half);
        const Point2 c{p.x + mx / m * to, p.y + my / m * to};
        out.lines.push_back({from, s});
        const bool left = u.x * v.y - u.y * v.x < 0.0;      // the way it turns
        out.arcs.push_back(left ? SketchArc{c, s, e} : SketchArc{c, e, s});
        from = e;
    }
    out.lines.push_back({from, points.back()});
    return out;
}

void sweep(Document& part, Sketch profile, Sketch path, const std::string& name) {
    Feature made;
    made.type = FeatureType::Sweep;
    made.name = name;
    for (Sketch* each : {&profile, &path}) {
        Feature drawn;
        drawn.type = FeatureType::Sketch;
        drawn.sketch = std::move(*each);
        made.sketches.push_back(part.addFeature(std::move(drawn)));
    }
    made.params["nc"] = -1.0;
    part.addFeature(std::move(made));
}

// Along a path drawn in the plane of x and y, a round section with this radius (and this hole).
void rodAlong(Document& part, const std::vector<Point2>& points, double bend, double radius, double hole, const std::string& name) {
    const Vec dir = unit({points[1].x - points[0].x, points[1].y - points[0].y, 0});
    Sketch round = at({points[0].x, points[0].y, 0}, {0, 0, 1}, cross(dir, {0, 0, 1}));
    round.circles.push_back({{0, 0}, radius});
    if (hole > 0.0) round.circles.push_back({{0, 0}, hole});
    sweep(part, std::move(round), roundedPath(at({0, 0, 0}, {1, 0, 0}, {0, 1, 0}), points, bend), name);
}

JointPart barPart(const Rebar& r) {
    JointPart out = piece(r.name());
    const double a = r.a / 2.0 - r.d / 2.0, low = r.d / 2.0;
    std::vector<Point2> path;
    switch (r.shape) {
        case BarShape::Straight: path = {{-r.a / 2.0, 0}, {r.a / 2.0, 0}}; break;
        case BarShape::Hooked: path = {{-r.a / 2.0, 0}, {a, 0}, {a, r.b - low}}; break;
        case BarShape::U: path = {{-a, r.b}, {-a, low}, {a, low}, {a, r.b}}; break;
        case BarShape::Hoop: {
            const double b = r.b / 2.0 - low;
            path = {{0.5, -b}, {a, -b}, {a, b}, {-a, b}, {-a, -b}, {-0.5, -b}};
            break;
        }
    }
    rodAlong(out.part, path, bendRadius(r.d), r.d / 2.0, 0.0, "Reinforcing bar");
    for (const auto& m : r.places) {
        Transform t;
        t.m = m;
        out.places.push_back(t);
    }
    out.bar = true, out.plateFrom = "front", out.grade = "B500B";
    out.remark = "cut length " + text(std::round(r.cut())) + " mm";
    return out;
}

void paint(JointPart& part, const std::string& material, std::uint32_t colour) {
    Appearance look;
    look.material = material, look.color = colour;
    part.part.setAppearance(look);
}

// Of a part's first body on the ground, where it stands: x0, z0, x1, z1.
std::array<double, 4> footprint(const Document& part, const Transform& place) {
    std::array<double, 4> box{1e9, 1e9, -1e9, -1e9};
    for (const Feature& made : part.features()) {
        if (made.type != FeatureType::Extrude || made.sketches.empty()) continue;
        const Sketch& drawn = *part.find(made.sketches.front())->sketch;
        for (const auto& line : drawn.lines) {
            const Vec3d p = place.apply(drawn.frame->point(line.a, 0.0));
            box = {std::min(box[0], p[0]), std::min(box[1], p[2]), std::max(box[2], p[0]), std::max(box[3], p[2])};
        }
        break;
    }
    return box;
}

}  // namespace

JointPart floorSlab(const JointModel& hall, const FloorSlab& floor, const FloorGround& g) {
    JointPart out = piece("Floor slab " + text(floor.thickness));
    paint(out, "concrete", 0xFFB9B9B4);
    Sketch body = level(-floor.thickness);
    rectangle(body, g.z0, g.x0, g.z1, g.x1);
    extrude(out.part, std::move(body), floor.thickness, "Concrete");
    // Down through it round the grout; under that much as wide as the blocks are.
    for (const bool blocks : {false, true}) {
        double from = 0.0;
        Sketch room = level(0.0);
        for (const JointPart& each : hall.parts) {
            if (bareName(each.name).rfind(blocks ? "Foundation" : "Grout", 0) != 0) continue;
            for (const Transform& place : each.places) {
                if (blocks) {
                    // The block's top: its body grows up from its underside.
                    for (const Feature& made : each.part.features()) {
                        if (made.type != FeatureType::Extrude) continue;
                        const Sketch& drawn = *each.part.find(made.sketches.front())->sketch;
                        from = std::max(place.apply(drawn.frame->point(drawn.lines.front().a, 0.0))[1], place.apply(drawn.frame->point(drawn.lines.front().a, made.params.at("depth")))[1]);
                        break;
                    }
                }
                std::array<double, 4> box = footprint(each.part, place);
                box = {std::max(box[0], g.x0 - 5.0), std::max(box[1], g.z0 - 5.0), std::min(box[2], g.x1 + 5.0), std::min(box[3], g.z1 + 5.0)};
                if (box[2] - box[0] < 1.0 || box[3] - box[1] < 1.0) continue;
                rectangle(room, box[1], box[0], box[3], box[2]);
            }
        }
        if (room.lines.empty() || -from > floor.thickness - 1.0) continue;
        room.frame->origin[1] = from;
        feature(out.part, FeatureType::Cut, std::move(room), floor.thickness + 10.0, blocks ? "Room of the blocks" : "Room of the grout");
    }
    // The anchors set into it from above, the bollards through it.
    for (const JointPart& each : hall.parts) {
        const bool post = bareName(each.name).rfind("Barrier post", 0) == 0;
        if (!post && bareName(each.name).rfind("Fixing anchor", 0) != 0) continue;
        const Feature& rod = *std::find_if(each.part.features().begin(), each.part.features().end(), [](const Feature& f) { return f.type == FeatureType::Extrude; });
        const Sketch& drawn = *each.part.find(rod.sketches.front())->sketch;
        Sketch holes = level(0.0);
        for (const Transform& place : each.places) {
            const Vec3d p = place.apply({0, 0, 0});
            if (p[0] > g.x0 && p[0] < g.x1 && p[2] > g.z0 && p[2] < g.z1) holes.circles.push_back({{p[2], p[0]}, std::max(drawn.circles.front().radius, drawn.circles.back().radius)});
        }
        if (!holes.circles.empty()) feature(out.part, FeatureType::Cut, std::move(holes), post ? floor.thickness + 10.0 : std::min(-drawn.frame->origin[1], floor.thickness), post ? "Room of the tube" : "Anchor holes");
    }
    out.places = {Transform{}};
    return out;
}

JointModel floorPlan(const std::string& name, const FloorSlab& floor, const FloorCheck& check, const FloorGround& g, const std::optional<Footing>& column, const std::optional<Footing>& post, const std::optional<FloorTie>& tie, const std::optional<FloorLoop>& loop) {
    JointModel out;
    out.name = name;
    out.large = out.apart = true;
    const double length = g.length(), y = -floor.thickness / 2.0;
    std::vector<double> beside;                 // the ties from their frame
    if (tie && column) {
        const double most = column->width / 2.0 - 60.0, first = std::min(column->base.wa / 2.0 + 45.0, most);
        for (int i = 0; i < tie->bars / 2; ++i) beside.push_back(std::min(first + 70.0 * i, most) - (first + 70.0 * i > most ? 70.0 * i : 0.0));
        const double reach = column->length / 2.0 - 60.0, whole = g.span + 2.0 * reach;
        int n = 1;
        while ((whole + (n - 1) * tie->lap) / n > 12000.0) ++n;
        const double each = std::ceil((whole + (n - 1) * tie->lap) / n), hook = 13.0 * tie->d + bendRadius(tie->d);
        Rebar end{n == 1 ? BarShape::U : BarShape::Hooked, tie->d, n == 1 ? whole : each, hook, {}}, middle{BarShape::Straight, tie->d, each, 0.0, {}};
        for (const double frame : g.frames)
            for (const double off : beside)
                for (const double side : {-1.0, 1.0}) {
                    const double z = frame + side * off;
                    if (n == 1) {
                        end.places.push_back({1, 0, 0, g.span / 2.0, 0, -1, 0, y + tie->d / 2.0, 0, 0, -1, z});
                        continue;
                    }
                    for (int i = 0; i < n; ++i) {
                        // Each beside the one before it where they lap.
                        const double at1 = -reach + i * (whole - each) / (n - 1) + each / 2.0, zi = z + (i % 2 == 0 ? 0.0 : side * (tie->d + 0.5));
                        if (i == 0) end.places.push_back({-1, 0, 0, at1, 0, -1, 0, y, 0, 0, 1, zi});
                        else if (i == n - 1) end.places.push_back({1, 0, 0, at1, 0, -1, 0, y, 0, 0, -1, zi});
                        else middle.places.push_back({1, 0, 0, at1, 0, 1, 0, y, 0, 0, 1, zi});
                    }
                }
        out.parts.push_back(barPart(end));
        if (!middle.places.empty()) out.parts.push_back(barPart(middle));
    }
    if (loop && post) {
        const double out1 = post->length / 2.0 - 60.0;
        Rebar round{BarShape::U, loop->d, std::min(post->base.wa + 90.0, post->width - 120.0), std::ceil(out1 + post->length / 2.0 + loop->leg), {}};
        const double yl = y - (tie ? tie->d / 2.0 : 0.0) - loop->d / 2.0 - 3.0;
        for (const double x : g.posts)
            for (const double s : {-1.0, 1.0}) round.places.push_back({1, 0, 0, x, 0, 0, s, yl, 0, -s, 0, (s > 0.0 ? length : 0.0) + s * (g.postsOff + out1)});
        out.parts.push_back(barPart(round));
    }
    JointView plan = seen("top"), front = seen("front");
    const auto box = [](double x0, double z0, double x1, double z1) { return JointOutline{{{x0, 0, z0}, {x1, 0, z0}, {x1, 0, z1}, {x0, 0, z1}}, true, false}; };
    const auto upright = [&](double x0, double y0, double x1, double y1) { return JointOutline{{{x0, y0, g.z1}, {x1, y0, g.z1}, {x1, y1, g.z1}, {x0, y1, g.z1}}, true, false}; };
    plan.outlines.push_back(box(g.x0, g.z0, g.x1, g.z1));
    front.outlines.push_back(upright(g.x0, -floor.thickness, g.x1, 0.0));
    if (column)
        for (const double x : {0.0, g.span}) {
            for (const double k : g.frames) plan.outlines.push_back(box(x - column->length / 2.0, k - column->width / 2.0, x + column->length / 2.0, k + column->width / 2.0));
            front.outlines.push_back(upright(x - column->length / 2.0, -column->base.grout - column->depth, x + column->length / 2.0, -column->base.grout));
        }
    if (g.between)
        for (const double x : g.inner) {
            const Footing& b = *g.between;
            for (const double k : g.frames) plan.outlines.push_back(box(x - b.length / 2.0, k - b.width / 2.0, x + b.length / 2.0, k + b.width / 2.0));
            front.outlines.push_back(upright(x - b.length / 2.0, -b.base.grout - b.depth, x + b.length / 2.0, -b.base.grout));
        }
    if (post)
        for (const double x : g.posts) {
            for (const double z : {-g.postsOff, length + g.postsOff}) plan.outlines.push_back(box(x - post->width / 2.0, z - post->length / 2.0, x + post->width / 2.0, z + post->length / 2.0));
            front.outlines.push_back(upright(x - post->width / 2.0, -post->base.grout - post->depth, x + post->width / 2.0, -post->base.grout));
        }
    // The joints: at the frames and between them, across from wall to wall.
    std::vector<Vec3d> across1 = {{g.x0, 0, g.z1}}, along1 = {{g.x0, 0, g.z0}};
    for (int i = 1; i < check.across; ++i) {
        const double x = g.span * i / check.across;
        plan.outlines.push_back({{{x, 0, g.z0}, {x, 0, g.z1}}, false, true});
        across1.push_back({x, 0, g.z1});
    }
    const int perBay = std::max(1, check.along / std::max(1, static_cast<int>(g.frames.size()) - 1));
    for (int i = 0; i <= perBay * (static_cast<int>(g.frames.size()) - 1); ++i) {
        const std::size_t bay = std::min(static_cast<std::size_t>(i / perBay), g.frames.size() - 2);
        const double z = g.frames[bay] + (g.frames[bay + 1] - g.frames[bay]) * (i - static_cast<int>(bay) * perBay) / perBay;
        if (z < g.z0 + 1000.0 || z > g.z1 - 1000.0) continue;
        plan.outlines.push_back({{{g.x0, 0, z}, {g.x1, 0, z}}, false, true});
        along1.push_back({g.x0, 0, z});
    }
    across1.push_back({g.x1, 0, g.z1}), along1.push_back({g.x0, 0, g.z1});
    plan.dimensions.push_back({false, across1, 0, true});
    plan.dimensions.push_back({false, {across1.front(), across1.back()}, 1, true});
    plan.dimensions.push_back({true, along1, 0, true});
    plan.dimensions.push_back({true, {along1.front(), along1.back()}, 1, true});
    const std::string times = "\xC3\x97 \xC3\x98";
    plan.callouts.push_back({{g.span * 0.62, 0, g.frames[1] * 0.5}, floor.concrete + ", " + text(floor.thickness) + " mm\n\xC3\x98" + std::to_string(check.bar) + " / " + std::to_string(check.pitch) + " B500B", {14.0, 10.0}});
    if (check.across > 1) plan.callouts.push_back({{g.span / check.across, 0, g.frames[1] * 0.25}, "3 / " + text(check.jointDepth) + " mm", {12.0, 8.0}});
    if (!beside.empty()) plan.callouts.push_back({{g.span * 0.4, 0, (g.frames.size() > 2 ? g.frames[1] : 0.0) + beside.back()}, std::to_string(tie->bars) + times + std::to_string(tie->d) + " B500B", {12.0, -9.0}});
    front.dimensions.push_back({true, {{g.x0, 0, g.z1}, {g.x0, -floor.thickness, g.z1}}, 0, true});
    out.views = {plan, front};
    if (!beside.empty()) {
        JointView detail = seen("top");
        const double L = column->length / 2.0, W = column->width / 2.0, z = g.frames.size() > 2 ? g.frames[1] : 0.0;
        detail.about = {0, 0, z}, detail.radius = std::hypot(L, W) + 120.0, detail.denominator = 20.0;
        detail.outlines.push_back(box(-L, z - W, L, z + W));
        std::vector<Vec3d> rows = {{L, 0, z - W}};
        for (auto each = beside.rbegin(); each != beside.rend(); ++each) rows.push_back({L, 0, z - *each});
        for (const double each : beside) rows.push_back({L, 0, z + each});
        rows.push_back({L, 0, z + W});
        for (const double each : beside)
            for (const double side : {-1.0, 1.0}) detail.axes.push_back({Vec3d{-L + 60.0, 0, z + side * each}, Vec3d{L + 60.0, 0, z + side * each}});
        detail.dimensions.push_back({true, rows, 0, false});
        detail.dimensions.push_back({true, {rows.front(), rows.back()}, 1, false});
        out.views.push_back(std::move(detail));
    }
    if (out.parts.empty()) out.views.clear();
    return out;
}

std::vector<StripPiece> edgeStrips(const EdgeStrip& strip, const EdgeCheck& check, const FloorSlab& floor, const FloorGround& g, const Footing& column, const std::optional<Footing>& post, const Footing* far) {
    const double w = strip.width, hall = g.length();
    std::vector<std::array<double, 4>> blocks;      // x0, z0, x1, z1
    for (const double x : {0.0, g.span})
        for (const double k : g.frames) {
            const Footing& own = far != nullptr && x > 0.0 ? *far : column;
            blocks.push_back({x - own.length / 2.0, k - own.width / 2.0, x + own.length / 2.0, k + own.width / 2.0});
        }
    if (g.between)
        for (const double x : g.inner)
            for (const double k : {0.0, hall}) blocks.push_back({x - g.between->length / 2.0, k - g.between->width / 2.0, x + g.between->length / 2.0, k + g.between->width / 2.0});
    if (post)
        for (const double x : g.posts)
            for (const double z : {-g.postsOff, hall + g.postsOff}) blocks.push_back({x - post->width / 2.0, z - post->length / 2.0, x + post->width / 2.0, z + post->length / 2.0});
    std::vector<StripPiece> out;
    // What is left of a band between the blocks standing in it.
    const auto run = [&](bool wall, const std::array<double, 4>& band) {
        const std::size_t a = wall ? 1 : 0, b = 1 - a;
        std::vector<std::array<double, 2>> taken;
        for (const auto& each : blocks)
            if (each[b] < band[b + 2] - 1.0 && each[b + 2] > band[b] + 1.0) taken.push_back({each[a], each[a + 2]});
        std::sort(taken.begin(), taken.end());
        taken.push_back({band[a + 2], band[a + 2]});
        double from = band[a];
        for (const auto& [low, high] : taken) {
            const double to = std::min(low, band[a + 2]), length = std::round((to - from) * 10.0) / 10.0;
            if (length > 50.0) {
                auto known = std::find_if(out.begin(), out.end(), [&](const StripPiece& p) { return std::fabs(p.length - length) < 0.6; });
                if (known == out.end()) {
                    StripPiece made{length, piece("Frost strip " + text(w) + " x " + text(check.height) + " x " + text(std::round(length)))};
                    paint(made.part, "concrete", 0xFFA8A8A2);
                    Sketch body = level(-check.height);
                    rectangle(body, -w / 2.0, -length / 2.0, w / 2.0, length / 2.0);
                    extrude(made.part.part, std::move(body), check.height, "Concrete");
                    out.push_back(std::move(made));
                    known = std::prev(out.end());
                }
                const double middle = (from + to) / 2.0, beside = (band[b] + band[b + 2]) / 2.0;
                Transform stands = Transform::translation(middle, -floor.thickness, beside);
                if (wall) stands.m = {0, 0, 1, beside, 0, 1, 0, -floor.thickness, -1, 0, 0, middle};
                known->part.places.push_back(stands);
            }
            from = std::max(from, high);
        }
    };
    const double end = far != nullptr ? g.x1 : g.x1 - w;
    run(true, {g.x0, g.z0, g.x0 + w, g.z1});
    if (far == nullptr) run(true, {g.x1 - w, g.z0, g.x1, g.z1});
    run(false, {g.x0 + w, g.z0, end, g.z0 + w}), run(false, {g.x0 + w, g.z1 - w, end, g.z1});
    std::sort(out.begin(), out.end(), [](const StripPiece& a, const StripPiece& b) { return a.length > b.length; });
    return out;
}

JointModel stripPlan(const std::string& name, const EdgeStrip& strip, const EdgeCheck& c, double length) {
    JointModel out;
    out.name = name;
    out.large = out.apart = true;
    for (const Rebar& each : stripBars(strip, c, length)) out.parts.push_back(barPart(each));
    const double L = length / 2.0, W = strip.width / 2.0, H = c.height, far = L + c.anchorage;
    JointView front = seen("front"), side = seen("right"), top = seen("top");
    front.outlines.push_back({{{-L, -H, W}, {L, -H, W}, {L, 0, W}, {-L, 0, W}}});
    side.outlines.push_back({{{far, -H, -W}, {far, -H, W}, {far, 0, W}, {far, 0, -W}}});
    top.outlines.push_back({{{-L, 0, -W}, {L, 0, -W}, {L, 0, W}, {-L, 0, W}}});
    front.dimensions.push_back({false, {{-far, -H + 50.0 + c.link, W}, {-L, -H, W}, {L, -H, W}, {far, -H + 50.0 + c.link, W}}, 0, true});
    front.dimensions.push_back({true, {{-L, -H, W}, {-L, 0, W}}, 0, true});
    side.dimensions.push_back({false, {{far, -H, -W}, {far, -H, W}}, 0, true});
    const std::string main = std::to_string(c.bars) + "\xC3\x97 \xC3\x98" + std::to_string(c.d);
    side.callouts.push_back({{far, -50.0 - c.link - c.d / 2.0, 0.0}, main, {14.0, 10.0}});
    side.callouts.push_back({{far, -H + 50.0 + c.link + c.d / 2.0, 0.0}, main, {14.0, -10.0}});
    front.callouts.push_back({{L - 50.0, -H * 0.4, W}, "\xC3\x98" + std::to_string(c.link) + " / " + std::to_string(c.pitch), {14.0, 12.0}});
    if (c.sides > 0) front.callouts.push_back({{-L * 0.3, -H / 2.0, W}, std::to_string(2 * c.sides) + "\xC3\x97 \xC3\x98" "10", {-12.0, 14.0}});
    out.views = {front, side, top, seen("isometric")};
    return out;
}

JointModel blockPlan(const std::string& name, const Footing& f, const FootingCheck& c, double deep, const JointPart* anchor) {
    JointModel out;
    out.name = name;
    out.large = out.apart = true;
    for (const Rebar& each : blockBars(f, c, deep)) out.parts.push_back(barPart(each));
    const double L = f.length / 2.0, W = f.width / 2.0, zT = L - c.base.cx;
    if (anchor != nullptr) {
        JointPart own = *anchor;
        own.places.clear(), own.plateFrom.clear();
        for (const double x : {-zT, zT})
            for (const double z : {-0.5, 0.5}) own.places.push_back(along({x, 0, z * f.base.wa}, {0, 1, 0}));
        out.parts.push_back(std::move(own));
    }
    JointView front = seen("front"), side = seen("right"), top = seen("top");
    front.outlines.push_back({{{-L, -f.depth, W}, {L, -f.depth, W}, {L, 0, W}, {-L, 0, W}}});
    side.outlines.push_back({{{L, -f.depth, -W}, {L, -f.depth, W}, {L, 0, W}, {L, 0, -W}}});
    top.outlines.push_back({{{-L, 0, -W}, {L, 0, -W}, {L, 0, W}, {-L, 0, W}}});
    front.dimensions.push_back({false, {{-L, -f.depth, W}, {L, -f.depth, W}}, 0, true});
    front.dimensions.push_back({true, {{-L, -f.depth, W}, {-L, 0, W}}, 0, true});
    side.dimensions.push_back({false, {{L, -f.depth, -W}, {L, -f.depth, W}}, 0, true});
    const std::string mesh = "\xC3\x98" + std::to_string(c.bar) + " / " + std::to_string(c.pitch);
    front.callouts.push_back({{L - 50.0, -f.depth + 200.0, W}, "\xC3\x98" "10 / 250", {16.0, -6.0}});
    side.callouts.push_back({{L, -f.depth + 50.0 + 0.5 * c.bar, 0.0}, mesh, {14.0, -16.0}});
    out.views = {front, side, top, seen("isometric")};
    return out;
}

void placeGutters(JointModel& model, const RoofDrainCheck& drain, const std::vector<double>& frames, double edgeX, double edgeY, double wallX, double from, double wide, const std::vector<Transform>& halves, const std::string& mark, const GutterRoom& room) {
    const std::uint32_t colour = 0xFF5F6B76;
    const double R = drain.across / 2.0, t = 0.8, gap = 4.5;
    // The sheets reach a third over it, as far as the wall lets it.
    const double x = std::min(edgeX + drain.across / 3.0, wallX - gap - 1.0) - R, rim = edgeY - 20.0, P = drain.pipe / 2.0;
    std::vector<double> outlets;
    for (const int k : drain.at) outlets.push_back(frames[static_cast<std::size_t>(k)]);
    // In pieces of six metres, none of them ending by an outlet.
    int n = std::max(1, static_cast<int>(std::ceil(wide / 6000.0 - 1e-6)));
    for (int more = 0; more < 6; ++more, ++n) {
        bool clear = true;
        for (int i = 1; i < n; ++i)
            for (const double z : outlets) clear = clear && std::fabs(from + wide * i / n - z) > drain.funnel / 2.0 + 60.0;
        if (clear) break;
    }
    const double each = wide / n;
    std::map<std::vector<long>, JointPart> kinds;
    std::vector<JointPart> made;
    for (int i = 0; i < n; ++i) {
        const double z0 = from + i * each;
        std::vector<long> holes;
        for (const double z : outlets)
            if (z > z0 && z < z0 + each) holes.push_back(std::lround(z - z0));
        JointPart& part = kinds[holes];
        if (part.places.empty()) {
            const std::string size = std::to_string(drain.gutter) + " x " + text(std::round(each));
            part = piece(holes.empty() ? "Gutter " + size : "Gutter with an outlet " + size + (!mark.empty() || kinds.size() > 2 || (kinds.size() == 2 && !kinds.count({})) ? " - " + std::to_string(kinds.size()) + mark : ""));
            Sketch round = at({0, 0, 0}, {1, 0, 0}, {0, 1, 0});
            round.arcs.push_back({{0, 0}, {-R, 0}, {R, 0}});
            round.arcs.push_back({{0, 0}, {-R + t, 0}, {R - t, 0}});
            round.lines.push_back({{-R, 0}, {-R + t, 0}});
            round.lines.push_back({{R - t, 0}, {R, 0}});
            extrude(part.part, std::move(round), each, "Gutter");
            if (!holes.empty()) {
                Sketch cut = level(0.0);
                for (const long z : holes) cut.circles.push_back({{static_cast<double>(z), 0.0}, P - 1.0});
                feature(part.part, FeatureType::Cut, std::move(cut), R + 20.0, "Outlet");
            }
            paint(part, "steel", colour);
        }
        part.places.push_back(Transform::translation(x, rim, z0));
    }
    for (auto& [key, part] : kinds) made.push_back(part);
    JointPart end = piece("Gutter end " + std::to_string(drain.gutter)), bracket = piece("Gutter bracket " + std::to_string(drain.gutter));
    {
        Sketch half = at({0, 0, 0}, {1, 0, 0}, {0, 1, 0});
        const double r = R - t - 0.2;
        half.arcs.push_back({{0, 0}, {-r, 0}, {r, 0}});
        half.lines.push_back({{r, 0}, {-r, 0}});
        extrude(end.part, std::move(half), 0.8, "Gutter");
        end.places = {Transform::translation(x, rim, from + 0.5), Transform::translation(x, rim, from + wide - 1.3)};
        // A flat bar round it, up to the sheets' underside at the back.
        Sketch strap = at({0, 0, 0}, {1, 0, 0}, {0, 1, 0});
        const double a = R + 0.2, b = R + 0.2 + 4.0, up = 14.0;
        strap.arcs.push_back({{0, 0}, {-b, 0}, {b, 0}});
        strap.arcs.push_back({{0, 0}, {-a, 0}, {a, 0}});
        strap.lines.push_back({{-b, 0}, {-a, 0}});
        strap.lines.push_back({{a, 0}, {a, up}});
        strap.lines.push_back({{a, up}, {b, up}});
        strap.lines.push_back({{b, up}, {b, 0}});
        extrude(bracket.part, std::move(strap), 25.0, "Gutter");
        const int count = std::max(2, static_cast<int>(std::ceil(wide / 900.0)));
        for (int i = 0; i < count; ++i) {
            double z = from + 200.0 + (wide - 425.0) * i / (count - 1);
            for (const double o : outlets)
                if (std::fabs(z + 12.5 - o) < drain.funnel / 2.0 + 25.0) z = o + (z + 12.5 < o ? -1.0 : 1.0) * (drain.funnel / 2.0 + 30.0) - 12.5;
            bracket.places.push_back(Transform::translation(x, rim, z));
        }
        paint(end, "steel", colour), paint(bracket, "steel", colour);
    }
    made.push_back(std::move(end)), made.push_back(std::move(bracket));
    // The outlet's funnel, the pipe back to the wall, down it and out over the ground.
    const double under = rim - R - 0.4, neck = 45.0, wallPipe = wallX - 25.0 - P, top = under - neck;
    JointPart funnel = piece("Gutter funnel " + text(drain.funnel) + " - " + std::to_string(drain.pipe));
    {
        const double wideTop = std::min(drain.funnel / 2.0, R - 2.0);
        const auto ring = [&](double y, double r) {
            Sketch s = level(y);
            s.circles.push_back({{0, 0}, r});
            return s;
        };
        for (const bool hollow : {false, true}) {
            Feature loft;
            loft.type = FeatureType::Loft;
            loft.name = "Gutter";
            for (const auto& [y, r] : std::vector<std::pair<double, double>>{{hollow ? -neck - 0.5 : -neck, P + (hollow ? -1.0 : 0.0)}, {hollow ? 0.5 : 0.0, wideTop - (hollow ? 1.0 : 0.0)}}) {
                Feature drawn;
                drawn.type = FeatureType::Sketch;
                drawn.sketch = ring(y, r);
                loft.sketches.push_back(funnel.part.addFeature(std::move(drawn)));
            }
            loft.params["nc"] = -1.0;
            if (hollow) loft.params["cut"] = 1.0;
            funnel.part.addFeature(std::move(loft));
        }
        paint(funnel, "steel", colour);
    }
    JointPart pipe = piece("Downpipe " + std::to_string(drain.pipe) + " x " + text(std::round(top - room.ground))), clip = piece("Pipe clip " + std::to_string(drain.pipe));
    {
        // From the gutter's middle to the wall, at a slope its bends have room for.
        const double back = wallPipe - x, bend = drain.pipe * 1.0;
        std::vector<Point2> path = {{0, 0}};
        const double foot = room.ground + 90.0 - top, shoe = 130.0;
        double hold = 0.0;                                       // where the upright part begins
        if (std::fabs(back) > 8.0) {
            double lean = 60.0;
            while (lean > 6.0 && (2.0 * bend * std::tan(lean * kPi / 360.0) + 6.0) * std::sin(lean * kPi / 180.0) > std::fabs(back)) lean -= 1.0;
            const double first = bend * std::tan(lean * kPi / 360.0) + 15.0, fall = std::fabs(back) / std::tan(lean * kPi / 180.0);
            path.push_back({0, -first});
            path.push_back({back, -first - fall});
            hold = first + fall + first;
        }
        path.push_back({path.back().x, foot + shoe * 0.7});
        path.push_back({path.back().x - shoe, foot});
        rodAlong(pipe.part, path, bend, P, P - 1.0, "Downpipe");
        paint(pipe, "steel", colour);
        const double at1 = std::fabs(back) > 8.0 ? wallPipe : x;
        Sketch ring = level(0.0);
        ring.circles.push_back({{0, 0}, P + 4.2});
        ring.circles.push_back({{0, 0}, P + 0.2});
        extrude(clip.part, std::move(ring), 25.0, "Downpipe");
        Sketch tab = level(0.0);
        rectangle(tab, -2.0, P + 3.0, 2.0, wallX + room.reach - 0.5 - at1);
        extrude(clip.part, std::move(tab), 25.0, "Downpipe");
        paint(clip, "steel", colour);
        const double high = std::min(top - hold - 100.0, room.below), low = room.ground + 420.0;
        const int count = std::max(2, static_cast<int>(std::ceil((high - low) / 2000.0)) + 1);
        for (const double z : outlets) {
            funnel.places.push_back(Transform::translation(x, under, z));
            pipe.places.push_back(Transform::translation(x, top - 0.2, z));
            for (int i = 0; i < count; ++i) clip.places.push_back(Transform::translation(at1, low + (high - low) * i / (count - 1), z));
        }
    }
    made.push_back(std::move(funnel)), made.push_back(std::move(pipe)), made.push_back(std::move(clip));
    put(model, std::move(made), halves);
}

void placeValley(JointModel& model, const ValleyDrainCheck& drain, const std::vector<double>& frames, double wideBox, double deep, double bottom, double pipeX, double pipeZ, double from, double wide, const std::vector<double>& rows) {
    const std::uint32_t colour = 0xFF5F6B76;
    const double t = 1.5, P = drain.pipe / 2.0;
    std::vector<double> outlets;
    for (const int k : drain.at) {
        const double z = frames[static_cast<std::size_t>(k)];
        outlets.push_back(z + (k + 1 < static_cast<int>(frames.size()) ? pipeZ : -pipeZ));
    }
    int n = std::max(1, static_cast<int>(std::ceil(wide / 6000.0 - 1e-6)));
    for (int more = 0; more < 6; ++more, ++n) {
        bool clear = true;
        for (int i = 1; i < n; ++i)
            for (const double z : outlets) clear = clear && std::fabs(from + wide * i / n - z) > P + 60.0;
        if (clear) break;
    }
    const double each = wide / n;
    std::map<std::vector<long>, JointPart> kinds;
    std::vector<JointPart> made;
    for (int i = 0; i < n; ++i) {
        const double z0 = from + i * each;
        std::vector<long> holes;
        for (const double z : outlets)
            if (z > z0 && z < z0 + each) holes.push_back(std::lround(z - z0));
        JointPart& part = kinds[holes];
        if (part.places.empty()) {
            const std::string size = text(wideBox) + " x " + text(std::floor(deep)) + " x " + text(std::round(each));
            part = piece(holes.empty() ? "Gutter " + size : "Gutter with an outlet " + size + " - " + std::to_string(kinds.size()));
            const double W = wideBox / 2.0, D = deep, lip = 0.0;
            static_cast<void>(lip);
            Sketch bent = at({0, 0, 0}, {1, 0, 0}, {0, 1, 0});
            outline(bent, {{-W, D}, {-W, 0}, {W, 0}, {W, D}, {W - t, D}, {W - t, t}, {-W + t, t}, {-W + t, D}});
            extrude(part.part, std::move(bent), each, "Gutter");
            if (!holes.empty()) {
                Sketch cut = level(t + 5.0);
                for (const long z : holes) cut.circles.push_back({{static_cast<double>(z), pipeX}, P - 1.0});
                feature(part.part, FeatureType::Cut, std::move(cut), t + 20.0, "Outlet");
            }
            paint(part, "steel", colour);
        }
        for (const double x : rows) part.places.push_back(Transform::translation(x, bottom, z0));
    }
    for (auto& [key, part] : kinds) made.push_back(part);
    JointPart end = piece("Gutter end " + text(wideBox) + " x " + text(std::floor(deep)));
    Sketch plate = at({0, 0, 0}, {1, 0, 0}, {0, 1, 0});
    rectangle(plate, -wideBox / 2.0 + t + 0.2, t + 0.2, wideBox / 2.0 - t - 0.2, 0.75 * deep);   // it runs over there first, outside
    extrude(end.part, std::move(plate), t, "Gutter");
    paint(end, "steel", colour);
    const double top = bottom - 0.5, foot = 60.0;
    JointPart pipe = piece("Downpipe " + std::to_string(drain.pipe) + " x " + text(std::round(top - foot)));
    Sketch ring = at({0, 0, 0}, {1, 0, 0}, {0, 1, 0});
    ring.circles.push_back({{0, 0}, P});
    ring.circles.push_back({{0, 0}, P - 1.0});
    extrude(pipe.part, std::move(ring), top - foot, "Downpipe");
    paint(pipe, "steel", colour);
    for (const double x : rows) {
        end.places.push_back(Transform::translation(x, bottom, from + 0.5)), end.places.push_back(Transform::translation(x, bottom, from + wide - 0.5 - t));
        // Its own Z upwards.
        for (const double z : outlets) pipe.places.push_back(placedBy({0, 0, 1}, {1, 0, 0}, {0, 1, 0}, {x + pipeX, foot, z}));
    }
    made.push_back(std::move(end)), made.push_back(std::move(pipe));
    put(model, std::move(made), {Transform{}});
}

}  // namespace ctrl3d::core
