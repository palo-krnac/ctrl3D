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
    for (const LoopEdge& edge : path.edges) {
        if (edge.isArc) {
            return refuse("the bends are made by the feature: draw the sheet with straight lines "
                          "and sharp corners only");
        }
    }
    if (params.thickness <= 0.0 || params.radius < 0.0) {
        return refuse("the thickness must be positive and the bend radius not negative");
    }

    // With the thickness to the right, walk the line the other way: then it
    // is to the left again.
    std::vector<Point2> points = path.points;
    if (params.flip) {
        points = {path.points.rbegin(), path.points.rend()};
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
    face.push_back(points.front());
    for (std::size_t i = 0; i + 1 < pieces; ++i) {
        const Corner& corner = corners[i];
        const Point2 from = sub(points[i + 1], mul(direction[i], corner.setback));
        const Point2 to = add(points[i + 1], mul(direction[i + 1], corner.setback));
        face.push_back(from);
        faceEdges.push_back({});
        LoopEdge bend;
        bend.isArc = true;
        bend.center = corner.centre;
        bend.counterClockwise = corner.turn > 0.0;
        face.push_back(to);
        faceEdges.push_back(bend);
    }
    face.push_back(points.back());
    faceEdges.push_back({});

    // The other face is the same line one thickness to the left; the bends
    // keep their centres.
    const auto across = [&](std::size_t index) {
        // Which piece the point lies on decides which way "left" is.
        const std::size_t piece = std::min(index / 2, pieces - 1);
        return add(face[index], mul(leftOf(direction[piece]), t));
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
        piece.length = size[i] - taken;
        piece.flatStart = along;
        section.pieces.push_back(piece);
        along += size[i] - taken;
        if (i + 1 < pieces) {
            SheetBend bend;
            bend.angle = corners[i].turn * 180.0 / kPi;
            bend.allowance = std::abs(corners[i].turn) * (r + params.kFactor * t);
            bend.position = along + bend.allowance / 2.0;
            section.bends.push_back(bend);
            along += bend.allowance;
        }
    }
    section.flatLength = along;
    section.start = points.front();
    section.along = direction.front();
    section.side = leftOf(direction.front());
    return section;
}

FlatDrawing flatDrawing(const SheetSection& section, double width) {
    FlatDrawing drawing;
    Loop outline;
    outline.points = {{0, 0}, {section.flatLength, 0}, {section.flatLength, width}, {0, width}};
    drawing.outlines.push_back(outline);
    for (const SheetBend& bend : section.bends) {
        drawing.bendLines.push_back({Point2{bend.position, 0.0}, Point2{bend.position, width}});
    }
    return drawing;
}

}  // namespace ctrl3d::core
