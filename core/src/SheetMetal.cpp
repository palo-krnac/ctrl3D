#include "ctrl3d/core/SheetMetal.h"

#include <algorithm>
#include <cmath>
#include <cstddef>

namespace ctrl3d::core {
namespace {

constexpr double kPi = 3.14159265358979323846;

Point2 sub(const Point2& a, const Point2& b) { return {a.x - b.x, a.y - b.y}; }
Point2 add(const Point2& a, const Point2& b) { return {a.x + b.x, a.y + b.y}; }
Point2 mul(const Point2& a, double s) { return {a.x * s, a.y * s}; }
double length(const Point2& a) { return std::hypot(a.x, a.y); }
Point2 leftOf(const Point2& direction) { return {-direction.y, direction.x}; }

bool fail(std::string* error, const char* reason) {
    if (error != nullptr) {
        *error = reason;
    }
    return false;
}

}  // namespace

std::optional<SheetSection> sheetSection(const Path& path, const SheetParams& params,
                                         std::string* error) {
    const auto refuse = [&](const char* reason) -> std::optional<SheetSection> {
        fail(error, reason);
        return std::nullopt;
    };
    if (path.closed || path.points.size() < 2) {
        return refuse("the sketch must hold one open chain of lines: the sheet seen from its edge");
    }
    if (params.thickness <= 0.0 || params.radius < 0.0) {
        return refuse("the thickness must be positive and the bend radius not negative");
    }

    // With the thickness to the right, walk the line the other way: then it
    // is to the left again.
    std::vector<Point2> drawn = path.points;
    std::vector<LoopEdge> drawnEdges = path.edges;
    if (params.flip) {
        drawn = {path.points.rbegin(), path.points.rend()};
        drawnEdges = {path.edges.rbegin(), path.edges.rend()};
        for (LoopEdge& edge : drawnEdges) {
            edge.counterClockwise = !edge.counterClockwise;
        }
    }
    // A drawn arc is sheet rolled to that radius: taken as bends of that radius on the sketched
    // face, round the corners where the arc's tangents meet (an arc of more than a third of a
    // turn in several). 'rolled' is the radius at each point that is such a corner, 0 at a
    // sharp one, which the feature rounds with its own radius.
    std::vector<Point2> points = {drawn.front()};
    std::vector<double> rolled = {0.0};
    const auto put = [&](const Point2& point, double radius) {
        // A point that only carries the last piece straight on takes that piece's end over.
        if (points.size() >= 2 && rolled.back() == 0.0) {
            const Point2 a = sub(points.back(), points[points.size() - 2]);
            const Point2 b = sub(point, points.back());
            if (length(a) > 1e-9 && length(b) > 1e-9 &&
                std::abs(a.x * b.y - a.y * b.x) < 1e-9 * length(a) * length(b) && a.x * b.x + a.y * b.y > 0.0) {
                points.back() = point;
                rolled.back() = radius;
                return;
            }
        }
        points.push_back(point);
        rolled.push_back(radius);
    };
    for (std::size_t i = 0; i + 1 < drawn.size() && i < drawnEdges.size(); ++i) {
        const LoopEdge& edge = drawnEdges[i];
        if (!edge.isArc) {
            put(drawn[i + 1], 0.0);
            continue;
        }
        const double radius = length(sub(drawn[i], edge.center));
        const double from = std::atan2(drawn[i].y - edge.center.y, drawn[i].x - edge.center.x);
        double swept = std::atan2(drawn[i + 1].y - edge.center.y, drawn[i + 1].x - edge.center.x) - from;
        if (edge.counterClockwise) {
            while (swept <= 1e-12) {
                swept += 2.0 * kPi;
            }
        } else {
            while (swept >= -1e-12) {
                swept -= 2.0 * kPi;
            }
        }
        if (radius < 1e-6) {
            return refuse("an arc of the sketched line has no radius");
        }
        const int parts = std::max(1, static_cast<int>(std::ceil(std::abs(swept) / (2.0 * kPi / 3.0) - 1e-9)));
        const double each = swept / parts;
        for (int k = 0; k < parts; ++k) {
            // Where the tangents at the two ends of this part of the arc meet.
            const double middle = from + each * (k + 0.5);
            const double out = radius / std::cos(each / 2.0);
            put({edge.center.x + out * std::cos(middle), edge.center.y + out * std::sin(middle)}, radius);
            const double end = from + each * (k + 1);
            put(k + 1 == parts ? drawn[i + 1] : Point2{edge.center.x + radius * std::cos(end), edge.center.y + radius * std::sin(end)},
                0.0);
        }
    }
    if (points.size() < 2) {
        return refuse("the sketch must hold one open chain of lines: the sheet seen from its edge");
    }
    const std::size_t pieces = points.size() - 1;
    std::vector<Point2> direction(pieces);
    std::vector<double> size(pieces);
    for (std::size_t i = 0; i < pieces; ++i) {
        const Point2 step = sub(points[i + 1], points[i]);
        size[i] = length(step);
        if (size[i] < 1e-9) {
            return refuse("two points of the sketched line lie on each other");
        }
        direction[i] = mul(step, 1.0 / size[i]);
    }

    // Every corner: how far it turns, where the bend is centred and how much
    // of the two pieces it takes.
    struct Corner {
        double turn = 0.0;     // radians, positive to the left
        double setback = 0.0;  // from the corner to where the bend starts, on the sketched side
        Point2 centre;
        double sketchRadius = 0.0;  // of the bend on the sketched side
        double inside = 0.0;        // its inside radius
        bool rolled = false;        // a drawn arc, not a corner the feature rounds
    };
    std::vector<Corner> corners(pieces - 1);
    const double t = params.thickness, r = params.radius;
    for (std::size_t i = 0; i + 1 < pieces; ++i) {
        Corner& corner = corners[i];
        const Point2& a = direction[i];
        const Point2& b = direction[i + 1];
        corner.turn = std::atan2(a.x * b.y - a.y * b.x, a.x * b.x + a.y * b.y);
        if (std::abs(corner.turn) < 1e-6) {
            return refuse("two pieces of the sketched line run straight on: join them into one");
        }
        if (std::abs(corner.turn) > kPi - 0.05) {
            return refuse("the sheet cannot fold back flat on itself");
        }
        // The thickness is to the left. A turn to the left bends round the
        // other face, so the sketched face is the outside of the bend.
        const bool left = corner.turn > 0.0;
        corner.sketchRadius = left ? r + t : r;
        corner.inside = r;
        if (rolled[i + 1] > 0.0) {
            corner.rolled = true;
            corner.sketchRadius = rolled[i + 1];
            corner.inside = left ? rolled[i + 1] - t : rolled[i + 1];
            if (corner.inside < -1e-9) {
                return refuse("an arc of the sketched line is tighter than the sheet is thick: draw the arc on "
                              "the outside of the roll, or put the material on the other side");
            }
            corner.inside = std::max(corner.inside, 0.0);
        }
        corner.setback = corner.sketchRadius * std::tan(std::abs(corner.turn) / 2.0);
        const Point2 inward = mul(leftOf(a), left ? 1.0 : -1.0);
        corner.centre = add(sub(points[i + 1], mul(a, corner.setback)), mul(inward, corner.sketchRadius));
    }
    for (std::size_t i = 0; i < pieces; ++i) {
        const double taken = (i > 0 ? corners[i - 1].setback : 0.0) +
                             (i + 1 < pieces ? corners[i].setback : 0.0);
        if (taken > size[i] + 1e-9) {
            return refuse("a piece of the sketched line is too short for the bends at its ends");
        }
    }

    SheetSection section;
    Loop& loop = section.outline;
    // The sketched face, start to end.
    std::vector<Point2> face;   // points along the sketched face
    std::vector<LoopEdge> faceEdges;  // edge from face[i] to face[i + 1]
    std::vector<std::size_t> pieceOf;  // which straight piece each point of the face lies on
    const auto same = [](const Point2& a, const Point2& b) { return length(sub(a, b)) < 1e-9; };
    face.push_back(points.front());
    pieceOf.push_back(0);
    for (std::size_t i = 0; i + 1 < pieces; ++i) {
        const Corner& corner = corners[i];
        const Point2 from = sub(points[i + 1], mul(direction[i], corner.setback));
        const Point2 to = add(points[i + 1], mul(direction[i + 1], corner.setback));
        // Nothing straight is left before this bend where the one before it (or the start) ends on it.
        if (!same(face.back(), from)) {
            face.push_back(from);
            pieceOf.push_back(i);
            faceEdges.push_back({});
        }
        LoopEdge bend;
        bend.isArc = true;
        bend.center = corner.centre;
        bend.counterClockwise = corner.turn > 0.0;
        face.push_back(to);
        pieceOf.push_back(i + 1);
        faceEdges.push_back(bend);
    }
    if (!same(face.back(), points.back())) {
        face.push_back(points.back());
        pieceOf.push_back(pieces - 1);
        faceEdges.push_back({});
    }

    // The other face is the same line one thickness to the left; the bends
    // keep their centres.
    const auto across = [&](std::size_t index) {
        return add(face[index], mul(leftOf(direction[pieceOf[index]]), t));
    };
    // Counter-clockwise: along the sketched face, across the end, back along
    // the other face, across the start.
    for (std::size_t i = 0; i < face.size(); ++i) {
        loop.points.push_back(face[i]);
        loop.edges.push_back(i < faceEdges.size() ? faceEdges[i] : LoopEdge{});  // last: across the end
    }
    for (std::size_t k = face.size(); k-- > 0;) {
        loop.points.push_back(across(k));
        if (k > 0) {
            LoopEdge back = faceEdges[k - 1];
            back.counterClockwise = !back.counterClockwise;
            loop.edges.push_back(back);
        } else {
            loop.edges.push_back({});  // across the start, back to the first point
        }
    }

    // Rolled out: the straight pieces as they are, each bend as long as its
    // neutral line.
    double along = 0.0;
    for (std::size_t i = 0; i < pieces; ++i) {
        const double taken = (i > 0 ? corners[i - 1].setback : 0.0) +
                             (i + 1 < pieces ? corners[i].setback : 0.0);
        SheetPiece piece;
        piece.direction = direction[i];
        piece.from = add(points[i], mul(direction[i], i > 0 ? corners[i - 1].setback : 0.0));
        piece.length = std::max(size[i] - taken, 0.0);
        piece.flatStart = along;
        section.pieces.push_back(piece);
        along += piece.length;
        if (i + 1 < pieces) {
            SheetBend bend;
            bend.angle = corners[i].turn * 180.0 / kPi;
            bend.radius = corners[i].inside;
            bend.rolled = corners[i].rolled;
            bend.allowance = std::abs(corners[i].turn) * (corners[i].inside + params.kFactor * t);
            bend.position = along + bend.allowance / 2.0;
            section.bends.push_back(bend);
            along += bend.allowance;
        }
    }
    section.flatLength = along;
    section.start = points.front();
    section.along = direction.front();
    section.side = leftOf(direction.front());
    section.radius = r;
    return section;
}

std::optional<double> kFactorFromDeduction(double thickness, double radius, double deduction) {
    if (thickness <= 0.0 || radius < 0.0) {
        return std::nullopt;
    }
    // Two outside lengths reach to the corner, radius and thickness beyond where the bend
    // starts: flat = A + B - deduction, and flat = (A - r - t) + (B - r - t) + allowance.
    const double allowance = 2.0 * (radius + thickness) - deduction;
    const double k = (allowance / (kPi / 2.0) - radius) / thickness;
    if (k < -1e-9 || k > 1.0 + 1e-9) {
        return std::nullopt;
    }
    return std::clamp(k, 0.0, 1.0);
}

double deductionFromKFactor(double thickness, double radius, double kFactor) {
    return 2.0 * (radius + thickness) - (kPi / 2.0) * (radius + kFactor * thickness);
}

FlatDrawing flatDrawing(const SheetSection& section, double width) {
    FlatDrawing drawing;
    Loop outline;
    outline.points = {{0, 0}, {section.flatLength, 0}, {section.flatLength, width}, {0, width}};
    drawing.outlines.push_back(outline);
    for (const SheetBend& bend : section.bends) {
        if (bend.rolled) {
            continue;  // rolled to a drawn radius, not bent along a line in a press brake
        }
        drawing.bendLines.push_back({Point2{bend.position, 0.0}, Point2{bend.position, width}});
        // The drawing is seen from the side of the thickness: a turn to the left bends towards it.
        drawing.bends.push_back({std::abs(bend.angle), bend.radius, bend.angle > 0.0});
    }
    return drawing;
}

std::optional<EdgeFlangeSection> edgeFlangeSection(const EdgeFlangeParams& params, std::string* error) {
    const auto refuse = [&](const char* reason) -> std::optional<EdgeFlangeSection> {
        if (error != nullptr) {
            *error = reason;
        }
        return std::nullopt;
    };
    const double pi = std::acos(-1.0);
    const double t = params.thickness, r = params.radius;
    if (t <= 0.0 || r < 0.0) {
        return refuse("the thickness must be greater than zero and the bend radius not negative");
    }
    if (params.angle <= 0.5 || params.angle > kMostWallAngle + 1e-9) {
        return refuse("the angle of the wall must be above 0 and at most 330 degrees");
    }
    // At 180 degrees a hem; past it the sheet curls on round: a rolled edge, or with a straight
    // end that comes back down to the sheet, a teardrop.
    const bool hem = params.angle >= 179.5 && params.angle <= 180.0 + 1e-9;
    const bool curled = params.angle > 180.0 + 1e-9;
    if (hem && r < 0.05) {
        return refuse("a hem needs a gap between its two layers of at least 0.1 mm");
    }
    if (curled && r < 0.05) {
        return refuse("a rolled edge needs an inside radius of at least 0.05 mm");
    }
    const double angle = (hem ? 180.0 : params.angle) * pi / 180.0;
    EdgeFlangeSection section;
    // (Folded back or curled, 'height' is measured from the fold's rounded edge; a curl may end with its bend.)
    section.flat = params.height - (r + t) * (hem || curled ? 1.0 : std::tan(angle / 2.0));
    if (curled && params.toSheet) {
        // The straight end runs on from the curl down towards the sheet's upper face (y = 0):
        // as long as brings its lower corner to kTeardropGap above it.
        const double turned = -pi / 2.0 + angle;
        const double low = r + std::min(r * std::sin(turned), (r + t) * std::sin(turned));
        const double sinks = -std::cos(turned);  // how fast it comes down
        section.flat = sinks > 1e-9 ? std::max(0.0, (low - kTeardropGap) / sinks) : 0.0;
    }
    if (curled && section.flat <= 1e-6) {
        section.flat = 0.0;
    } else if (section.flat <= 1e-6) {
        return refuse("the wall is too low: its height must be more than the bend takes (radius plus "
                      "thickness at 90 degrees)");
    }
    section.allowance = angle * (r + params.kFactor * t);
    // The bend turns about a line one radius above the plate's upper face.
    const Point2 centre{0.0, r};
    const double end = -pi / 2.0 + angle;
    const Point2 out{std::cos(end), std::sin(end)};      // from the centre to the end of the bend
    const Point2 up{-std::sin(end), std::cos(end)};      // the way the wall runs on
    const auto at = [&](double radius, double along) {
        return Point2{centre.x + out.x * radius + up.x * along, centre.y + out.y * radius + up.y * along};
    };
    Loop& loop = section.outline;
    if (section.flat <= 0.0) {
        // Nothing straight after the bend: the bend's own end closes the outline.
        loop.points = {{0.0, -t}, at(r + t, 0.0), at(r, 0.0), {0.0, 0.0}};
        loop.edges.assign(4, LoopEdge{});
        loop.edges[0].isArc = true;
        loop.edges[0].center = centre;
        loop.edges[0].counterClockwise = true;
        loop.edges[2].isArc = true;
        loop.edges[2].center = centre;
        loop.edges[2].counterClockwise = false;
        return section;
    }
    loop.points = {{0.0, -t}, at(r + t, 0.0), at(r + t, section.flat), at(r, section.flat), at(r, 0.0), {0.0, 0.0}};
    loop.edges.assign(6, LoopEdge{});
    loop.edges[0].isArc = true;
    loop.edges[0].center = centre;
    loop.edges[0].counterClockwise = true;
    if (r > 1e-9) {
        loop.edges[4].isArc = true;
        loop.edges[4].center = centre;
        loop.edges[4].counterClockwise = false;
    } else {
        // A sharp inside corner: the two inner points are one.
        loop.points.erase(loop.points.begin() + 4);
        loop.edges.erase(loop.edges.begin() + 4);
    }
    return section;
}

std::optional<std::size_t> plateEdge(const Loop& outer, const Point2& a, const Point2& b) {
    if (outer.isCircle || outer.points.size() < 3) {
        return std::nullopt;
    }
    const auto distance = [](const Point2& p, const Point2& q) { return std::hypot(p.x - q.x, p.y - q.y); };
    std::optional<std::size_t> best;
    double least = 0.0;
    for (std::size_t i = 0; i < outer.points.size(); ++i) {
        if (i < outer.edges.size() && outer.edges[i].isArc) {
            continue;
        }
        const Point2& p = outer.points[i];
        const Point2& q = outer.points[(i + 1) % outer.points.size()];
        const double length = distance(p, q);
        const double off = std::min(distance(p, a) + distance(q, b), distance(p, b) + distance(q, a));
        // Near enough to be the side that was meant, even after the plate changed a little.
        if (length > 1e-9 && off < 0.5 * length && (!best || off < least)) {
            best = i;
            least = off;
        }
    }
    return best;
}

Point2 plateEdgeOutward(const Loop& outer, std::size_t index) {
    const Point2& p = outer.points[index];
    const Point2& q = outer.points[(index + 1) % outer.points.size()];
    const double length = std::hypot(q.x - p.x, q.y - p.y);
    if (length < 1e-12) {
        return {0.0, 0.0};
    }
    Point2 out{(q.y - p.y) / length, -(q.x - p.x) / length};
    // Whichever way the outline runs: out is where a step from the middle of the side leaves it.
    const Point2 probe{(p.x + q.x) / 2.0 + out.x * 1e-4 * length, (p.y + q.y) / 2.0 + out.y * 1e-4 * length};
    const std::vector<Point2> polygon = outline(outer);
    bool inside = false;
    for (std::size_t i = 0, j = polygon.size() - 1; i < polygon.size(); j = i++) {
        const Point2& u = polygon[i];
        const Point2& v = polygon[j];
        if ((u.y > probe.y) != (v.y > probe.y) &&
            probe.x < (v.x - u.x) * (probe.y - u.y) / (v.y - u.y) + u.x) {
            inside = !inside;
        }
    }
    if (inside) {
        out = {-out.x, -out.y};
    }
    return out;
}

void addFlatFlange(Loop& outer, std::size_t index, double width, double allowance, FlatDrawing* drawing) {
    if (index >= outer.points.size()) {
        return;
    }
    const Point2 out = plateEdgeOutward(outer, index);
    const Point2 p = outer.points[index];
    const Point2 q = outer.points[(index + 1) % outer.points.size()];
    const auto moved = [&](const Point2& from, double by) { return Point2{from.x + out.x * by, from.y + out.y * by}; };
    if (outer.edges.empty()) {
        outer.edges.assign(outer.points.size(), LoopEdge{});
    }
    // p, then out to the end of the wall, along it, and back in to q.
    outer.points.insert(outer.points.begin() + static_cast<std::ptrdiff_t>(index) + 1, {moved(p, width), moved(q, width)});
    outer.edges.insert(outer.edges.begin() + static_cast<std::ptrdiff_t>(index) + 1, 2, LoopEdge{});
    if (drawing != nullptr) {
        drawing->bendLines.push_back({moved(p, allowance / 2.0), moved(q, allowance / 2.0)});
    }
}

std::optional<std::size_t> sideHolding(const Loop& outer, const Point2& a, const Point2& b) {
    if (outer.isCircle || outer.points.size() < 3) {
        return std::nullopt;
    }
    const auto on = [](const Point2& p, const Point2& q, const Point2& x) {
        const double length = std::hypot(q.x - p.x, q.y - p.y);
        if (length < 1e-9) {
            return false;
        }
        const double off = std::abs((x.x - p.x) * (q.y - p.y) - (x.y - p.y) * (q.x - p.x)) / length;
        const double along = ((x.x - p.x) * (q.x - p.x) + (x.y - p.y) * (q.y - p.y)) / length;
        return off < 1e-6 && along > -1e-6 && along < length + 1e-6;
    };
    for (std::size_t i = 0; i < outer.points.size(); ++i) {
        if (i < outer.edges.size() && outer.edges[i].isArc) {
            continue;
        }
        const Point2& p = outer.points[i];
        const Point2& q = outer.points[(i + 1) % outer.points.size()];
        if (on(p, q, a) && on(p, q, b)) {
            return i;
        }
    }
    return std::nullopt;
}

void addFlatStrip(Loop& outer, std::size_t index, Point2 a, Point2 b, const Point2& out, double width,
                  double allowance, FlatDrawing* drawing, double mitreA, double mitreB, double inset,
                  double reliefA, double reliefB) {
    if (index >= outer.points.size()) {
        return;
    }
    const auto distance = [](const Point2& p, const Point2& q) { return std::hypot(p.x - q.x, p.y - q.y); };
    const Point2 p = outer.points[index];
    const Point2 q = outer.points[(index + 1) % outer.points.size()];
    if (distance(p, a) > distance(p, b)) {
        std::swap(a, b);  // 'a' is the end nearer the start of the side
        std::swap(mitreA, mitreB);
        std::swap(reliefA, reliefB);
    }
    const double span = distance(a, b);
    const Point2 along = span > 1e-12 ? Point2{(b.x - a.x) / span, (b.y - a.y) / span} : Point2{0.0, 0.0};
    const auto moved = [&](const Point2& from, double by) { return Point2{from.x + out.x * by, from.y + out.y * by}; };
    std::vector<Point2> added;
    if (distance(p, a) > 1e-9) {
        added.push_back(a);
    }
    // A wall set into the plate starts 'inset' inside the side: the strip
    // covers what is cut out of the plate for it and stands out that much less.
    // A mitred end: square through the bend, then slanting in to the tip.
    // A relief: beside the end of the bend the plate is cut away 'relief'
    // wide and the wall starts beyond it, so that nothing tears there.
    const bool atQ = distance(q, b) <= 1e-9;
    const bool atP = distance(p, a) <= 1e-9;
    reliefA = inset > 1e-9 && !atP ? std::max(reliefA, 0.0) : 0.0;
    reliefB = inset > 1e-9 && !atQ ? std::max(reliefB, 0.0) : 0.0;
    const Point2 from{a.x + along.x * reliefA, a.y + along.y * reliefA};
    const Point2 to{b.x - along.x * reliefB, b.y - along.y * reliefB};
    const double knee = allowance - inset;
    const bool kneeA = mitreA > 1e-9 && (std::abs(knee) > 1e-9 || reliefA > 1e-9);
    const bool kneeB = mitreB > 1e-9 && (std::abs(knee) > 1e-9 || reliefB > 1e-9);
    if (reliefA > 1e-9) {
        added.push_back(moved(a, -inset));
        added.push_back(moved(from, -inset));
    }
    if (kneeA) {
        added.push_back(moved(from, knee));
    }
    const Point2 tipA = moved(from, width - inset), tipB = moved(to, width - inset);
    added.push_back({tipA.x + along.x * mitreA, tipA.y + along.y * mitreA});
    added.push_back({tipB.x - along.x * mitreB, tipB.y - along.y * mitreB});
    if (kneeB) {
        added.push_back(moved(to, knee));
    }
    if (reliefB > 1e-9) {
        added.push_back(moved(to, -inset));
        added.push_back(moved(b, -inset));
    }
    if (!atQ) {
        added.push_back(b);
    }
    if (outer.edges.empty()) {
        outer.edges.assign(outer.points.size(), LoopEdge{});
    }
    outer.points.insert(outer.points.begin() + static_cast<std::ptrdiff_t>(index) + 1, added.begin(), added.end());
    outer.edges.insert(outer.edges.begin() + static_cast<std::ptrdiff_t>(index) + 1, added.size(), LoopEdge{});
    if (drawing != nullptr) {
        drawing->bendLines.push_back({moved(from, allowance / 2.0 - inset), moved(to, allowance / 2.0 - inset)});
        if (inset > 1e-9 && !atP && reliefA <= 1e-9) {
            drawing->rips.push_back({a, moved(a, -inset)});
        }
        if (inset > 1e-9 && !atQ && reliefB <= 1e-9) {
            drawing->rips.push_back({b, moved(b, -inset)});
        }
    }
    // A knee inside the plate at a corner of the side: where the outline
    // would run back along the neighbouring side, the corner itself goes.
    const auto spike = [&](std::size_t at) {
        const std::size_t count = outer.points.size();
        const Point2 before = outer.points[(at + count - 1) % count], here = outer.points[at],
                     after = outer.points[(at + 1) % count];
        const Point2 in{here.x - before.x, here.y - before.y}, on{after.x - here.x, after.y - here.y};
        const double cross = in.x * on.y - in.y * on.x, dot = in.x * on.x + in.y * on.y;
        if (std::abs(cross) <= 1e-9 * (std::hypot(in.x, in.y) * std::hypot(on.x, on.y) + 1e-300) && dot < 0.0) {
            outer.points.erase(outer.points.begin() + static_cast<std::ptrdiff_t>(at));
            outer.edges.erase(outer.edges.begin() + static_cast<std::ptrdiff_t>(at));
            return true;
        }
        return false;
    };
    if (knee < -1e-9) {
        const std::size_t last = (index + added.size() + 1) % outer.points.size();
        bool gone = false;
        if (kneeB && atQ) {
            gone = spike(last) && last < index;
        }
        if (kneeA && atP) {
            spike(gone ? index - 1 : index);
        }
    }
}

void clipBendLines(FlatDrawing& drawing) {
    if (drawing.outlines.empty() || drawing.bendLines.empty()) {
        return;
    }
    std::vector<std::vector<Point2>> polygons;
    for (const Loop& loop : drawing.outlines) {
        polygons.push_back(outline(loop, 0.02));
    }
    const auto within = [](const std::vector<Point2>& polygon, const Point2& p) {
        bool in = false;
        for (std::size_t i = 0, j = polygon.size() - 1; i < polygon.size(); j = i++) {
            const Point2& a = polygon[i];
            const Point2& b = polygon[j];
            if ((a.y > p.y) != (b.y > p.y) && p.x < (b.x - a.x) * (p.y - a.y) / (b.y - a.y) + a.x) {
                in = !in;
            }
        }
        return in;
    };
    const auto sheetAt = [&](const Point2& p) {
        if (!within(polygons.front(), p)) {
            return false;
        }
        for (std::size_t i = 1; i < polygons.size(); ++i) {
            if (within(polygons[i], p)) {
                return false;
            }
        }
        return true;
    };
    std::vector<std::array<Point2, 2>> lines;
    std::vector<FlatDrawing::Bend> bends;
    const bool listed = drawing.bends.size() == drawing.bendLines.size();
    for (std::size_t n = 0; n < drawing.bendLines.size(); ++n) {
        const Point2 a = drawing.bendLines[n][0], b = drawing.bendLines[n][1];
        const double dx = b.x - a.x, dy = b.y - a.y;
        const double length = std::hypot(dx, dy);
        std::vector<double> stops = {0.0, 1.0};
        if (length > 1e-9) {
            for (const std::vector<Point2>& polygon : polygons) {
                for (std::size_t i = 0; i < polygon.size(); ++i) {
                    const Point2& p = polygon[i];
                    const Point2& q = polygon[(i + 1) % polygon.size()];
                    const double ex = q.x - p.x, ey = q.y - p.y;
                    const double cross = dx * ey - dy * ex;
                    if (std::abs(cross) < 1e-12) {
                        continue;
                    }
                    const double t = ((p.x - a.x) * ey - (p.y - a.y) * ex) / cross;
                    const double u = ((p.x - a.x) * dy - (p.y - a.y) * dx) / cross;
                    if (t > 0.0 && t < 1.0 && u >= 0.0 && u <= 1.0) {
                        stops.push_back(t);
                    }
                }
            }
        }
        std::sort(stops.begin(), stops.end());
        std::vector<std::array<double, 2>> kept;
        for (std::size_t i = 0; i + 1 < stops.size(); ++i) {
            const double from = stops[i], to = stops[i + 1];
            if ((to - from) * length < 1e-4) {
                continue;
            }
            const double mid = (from + to) / 2.0;
            const Point2 m{a.x + dx * mid, a.y + dy * mid};
            // A line that runs along an edge counts as on the sheet when the sheet is on either side of it.
            const double nx = -dy / length * 1e-4, ny = dx / length * 1e-4;
            if (!sheetAt(m) && !sheetAt({m.x + nx, m.y + ny}) && !sheetAt({m.x - nx, m.y - ny})) {
                continue;
            }
            if (!kept.empty() && from - kept.back()[1] < 1e-9) {
                kept.back()[1] = to;
            } else {
                kept.push_back({from, to});
            }
        }
        if (kept.empty()) {
            kept.push_back({0.0, 1.0});  // nothing of it is on the sheet as drawn: left as it was
        }
        for (std::size_t i = 0; i < kept.size(); ++i) {
            lines.push_back({Point2{a.x + dx * kept[i][0], a.y + dy * kept[i][0]},
                             Point2{a.x + dx * kept[i][1], a.y + dy * kept[i][1]}});
            if (listed) {
                FlatDrawing::Bend bend = drawing.bends[n];
                bend.part = bend.part || i > 0;
                bends.push_back(bend);
            }
        }
    }
    drawing.bendLines = std::move(lines);
    if (listed) {
        drawing.bends = std::move(bends);
    }
}

}  // namespace ctrl3d::core
