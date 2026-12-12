#include "ctrl3d/core/Nesting.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <numeric>
#include <random>

namespace ctrl3d::core {
namespace {

constexpr double kPi = 3.14159265358979323846;

Point2 turn(const Point2& p, double angle, bool mirrored) {
    const double x = mirrored ? -p.x : p.x;
    const double c = std::cos(angle * kPi / 180.0), s = std::sin(angle * kPi / 180.0);
    return {x * c - p.y * s, x * s + p.y * c};
}

double segmentDistance(double px, double py, const Point2& a, const Point2& b) {
    const double dx = b.x - a.x, dy = b.y - a.y;
    const double l2 = dx * dx + dy * dy;
    const double t = l2 > 0.0 ? std::clamp(((px - a.x) * dx + (py - a.y) * dy) / l2, 0.0, 1.0) : 0.0;
    return std::hypot(px - (a.x + t * dx), py - (a.y + t * dy));
}

// A part turned one way, as the cells it takes on the grid (grown by half the gap): for each
// column the runs of cells it covers, from its lower left corner.
struct Shape {
    double angle = 0.0;
    bool mirrored = false;
    double ox = 0.0, oy = 0.0;      // where the grid's corner is in the turned part's own coordinates
    double maxX = 0.0;              // the turned part's right end, in those coordinates
    int columns = 0, rows = 0;
    std::vector<std::vector<std::array<int, 2>>> runs;  // per column: [from, to] cells, inclusive
    std::vector<int> order;                             // the columns in the order to test them
};

Shape shapeOf(const NestPart& part, double angle, bool mirrored, double grow, double cell) {
    Shape shape;
    shape.angle = angle;
    shape.mirrored = mirrored;
    std::vector<std::vector<Point2>> polygons;
    double minX = 1e300, minY = 1e300, maxX = -1e300, maxY = -1e300;
    for (const Loop& loop : part.drawing.outlines) {
        std::vector<Point2> polygon = outline(loop, 0.05);
        for (Point2& p : polygon) {
            p = turn(p, angle, mirrored);
            minX = std::min(minX, p.x);
            minY = std::min(minY, p.y);
            maxX = std::max(maxX, p.x);
            maxY = std::max(maxY, p.y);
        }
        polygons.push_back(std::move(polygon));
    }
    if (polygons.empty() || maxX < minX) {
        return shape;
    }
    shape.ox = minX - grow;
    shape.oy = minY - grow;
    shape.maxX = maxX;
    shape.columns = static_cast<int>(std::ceil((maxX - minX + 2.0 * grow) / cell)) + 1;
    shape.rows = static_cast<int>(std::ceil((maxY - minY + 2.0 * grow) / cell)) + 1;
    std::vector<std::uint8_t> taken(static_cast<std::size_t>(shape.columns) * shape.rows, 0);
    const auto at = [&](int cx, int cy) -> std::uint8_t& { return taken[static_cast<std::size_t>(cx) * shape.rows + cy]; };
    // Cells whose middle lies in the material (even-odd: the holes lie inside the outline).
    std::vector<double> crossings;
    for (int cx = 0; cx < shape.columns; ++cx) {
        const double x = shape.ox + (cx + 0.5) * cell;
        crossings.clear();
        for (const auto& polygon : polygons) {
            for (std::size_t i = 0; i < polygon.size(); ++i) {
                const Point2& a = polygon[i];
                const Point2& b = polygon[(i + 1) % polygon.size()];
                if ((a.x <= x) != (b.x <= x)) {
                    crossings.push_back(a.y + (x - a.x) / (b.x - a.x) * (b.y - a.y));
                }
            }
        }
        std::sort(crossings.begin(), crossings.end());
        for (std::size_t k = 0; k + 1 < crossings.size(); k += 2) {
            const int from = std::max(0, static_cast<int>(std::ceil((crossings[k] - shape.oy) / cell - 0.5)));
            const int to = std::min(shape.rows - 1, static_cast<int>(std::floor((crossings[k + 1] - shape.oy) / cell - 0.5)));
            for (int cy = from; cy <= to; ++cy) {
                at(cx, cy) = 1;
            }
        }
    }
    // And every cell whose middle is near enough to an edge that some of the grown part reaches
    // into the cell: the shapes never come closer than the gap, whatever the grid.
    const double reach = grow + cell * 0.7072;
    for (const auto& polygon : polygons) {
        for (std::size_t i = 0; i < polygon.size(); ++i) {
            const Point2& a = polygon[i];
            const Point2& b = polygon[(i + 1) % polygon.size()];
            const int x0 = std::max(0, static_cast<int>(std::floor((std::min(a.x, b.x) - reach - shape.ox) / cell)));
            const int x1 = std::min(shape.columns - 1, static_cast<int>(std::ceil((std::max(a.x, b.x) + reach - shape.ox) / cell)));
            const int y0 = std::max(0, static_cast<int>(std::floor((std::min(a.y, b.y) - reach - shape.oy) / cell)));
            const int y1 = std::min(shape.rows - 1, static_cast<int>(std::ceil((std::max(a.y, b.y) + reach - shape.oy) / cell)));
            for (int cx = x0; cx <= x1; ++cx) {
                const double x = shape.ox + (cx + 0.5) * cell;
                for (int cy = y0; cy <= y1; ++cy) {
                    if (!at(cx, cy) && segmentDistance(x, shape.oy + (cy + 0.5) * cell, a, b) <= reach) {
                        at(cx, cy) = 1;
                    }
                }
            }
        }
    }
    shape.runs.resize(static_cast<std::size_t>(shape.columns));
    std::vector<int> tallest(static_cast<std::size_t>(shape.columns), 0);
    for (int cx = 0; cx < shape.columns; ++cx) {
        for (int cy = 0; cy < shape.rows;) {
            if (!at(cx, cy)) {
                ++cy;
                continue;
            }
            int end = cy;
            while (end + 1 < shape.rows && at(cx, end + 1)) {
                ++end;
            }
            shape.runs[static_cast<std::size_t>(cx)].push_back({cy, end});
            tallest[static_cast<std::size_t>(cx)] = std::max(tallest[static_cast<std::size_t>(cx)], end - cy + 1);
            cy = end + 1;
        }
    }
    // The tall columns first: they fail soonest where there is no room.
    shape.order.resize(static_cast<std::size_t>(shape.columns));
    std::iota(shape.order.begin(), shape.order.end(), 0);
    std::stable_sort(shape.order.begin(), shape.order.end(),
                     [&](int a, int b) { return tallest[static_cast<std::size_t>(a)] > tallest[static_cast<std::size_t>(b)]; });
    return shape;
}

// A sheet being filled: its cells, and for every cell how many free ones run up from it.
struct Grid {
    std::size_t stock = 0;
    int columns = 0, rows = 0;
    double x0 = 0.0, y0 = 0.0;  // the grid's corner on the sheet
    std::vector<std::uint8_t> taken;
    std::vector<int> freeUp;
    NestedSheet sheet;

    void reckon(int cx) {
        int run = 0;
        for (int cy = rows - 1; cy >= 0; --cy) {
            const std::size_t i = static_cast<std::size_t>(cx) * rows + cy;
            run = taken[i] ? 0 : run + 1;
            freeUp[i] = run;
        }
    }

    // The leftmost, then lowest, place the shape fits; false when it does not.
    bool find(const Shape& shape, int& outX, int& outY, int limitX) const {
        if (shape.columns > columns || shape.rows > rows) {
            return false;
        }
        const int lastX = std::min(columns - shape.columns, limitX);
        for (int x = 0; x <= lastX; ++x) {
            int y = 0;
            while (y <= rows - shape.rows) {
                bool fits = true;
                for (const int c : shape.order) {
                    const std::size_t column = static_cast<std::size_t>(x + c) * rows;
                    for (const auto& run : shape.runs[static_cast<std::size_t>(c)]) {
                        const int room = freeUp[column + y + run[0]];
                        if (room < run[1] - run[0] + 1) {
                            fits = false;
                            y += room + 1;
                            break;
                        }
                    }
                    if (!fits) {
                        break;
                    }
                }
                if (fits) {
                    outX = x;
                    outY = y;
                    return true;
                }
            }
        }
        return false;
    }

    void put(const Shape& shape, int x, int y) {
        for (int c = 0; c < shape.columns; ++c) {
            for (const auto& run : shape.runs[static_cast<std::size_t>(c)]) {
                for (int cy = run[0]; cy <= run[1]; ++cy) {
                    taken[static_cast<std::size_t>(x + c) * rows + y + cy] = 1;
                }
            }
            reckon(x + c);
        }
    }
};

struct Prepared {
    std::vector<std::vector<Shape>> shapes;  // per part, per way it may lie
    std::vector<double> areas;
};

double materialArea(const NestPart& part) {
    if (part.drawing.outlines.empty()) {
        return 0.0;
    }
    double sum = area(part.drawing.outlines.front());
    for (std::size_t i = 1; i < part.drawing.outlines.size(); ++i) {
        sum -= area(part.drawing.outlines[i]);
    }
    return std::max(0.0, sum);
}

// One go at filling the sheets with the copies in the given order.
NestResult fill(const std::vector<NestPart>& parts, const std::vector<NestStock>& stock, const NestSettings& settings,
                const Prepared& prepared, const std::vector<std::size_t>& copies, double cell) {
    NestResult result;
    std::vector<Grid> grids;
    std::vector<int> used(stock.size(), 0);
    const double edge = std::max(0.0, settings.margin - settings.gap / 2.0);
    const auto open = [&](std::size_t s) {
        Grid grid;
        grid.stock = s;
        grid.x0 = edge;
        grid.y0 = edge;
        grid.columns = std::max(0, static_cast<int>(std::floor((stock[s].width - 2.0 * edge) / cell)));
        grid.rows = std::max(0, static_cast<int>(std::floor((stock[s].height - 2.0 * edge) / cell)));
        grid.taken.assign(static_cast<std::size_t>(grid.columns) * grid.rows, 0);
        grid.freeUp.assign(grid.taken.size(), 0);
        for (int cx = 0; cx < grid.columns; ++cx) {
            grid.reckon(cx);
        }
        grid.sheet.stock = s;
        return grid;
    };
    for (const std::size_t part : copies) {
        const auto& shapes = prepared.shapes[part];
        bool placed = false;
        const auto tryGrid = [&](Grid& grid) {
            int bestX = 0, bestY = 0;
            const Shape* best = nullptr;
            for (const Shape& shape : shapes) {
                int x = 0, y = 0;
                // Only a place left of the best yet can be better.
                const int limit = best == nullptr ? grid.columns : bestX;
                if (grid.find(shape, x, y, limit) && (best == nullptr || x < bestX || (x == bestX && y < bestY))) {
                    best = &shape;
                    bestX = x;
                    bestY = y;
                }
            }
            if (best == nullptr) {
                return false;
            }
            grid.put(*best, bestX, bestY);
            NestPlacement placement;
            placement.part = part;
            placement.angle = best->angle;
            placement.mirrored = best->mirrored;
            placement.x = grid.x0 + bestX * cell - best->ox;
            placement.y = grid.y0 + bestY * cell - best->oy;
            grid.sheet.placements.push_back(placement);
            grid.sheet.partArea += prepared.areas[part];
            grid.sheet.usedLength = std::max(grid.sheet.usedLength, placement.x + best->maxX + settings.gap);
            return true;
        };
        for (Grid& grid : grids) {
            if (tryGrid(grid)) {
                placed = true;
                break;
            }
        }
        // A new sheet: the first kind there is still one of on which the part fits.
        for (std::size_t s = 0; !placed && s < stock.size(); ++s) {
            if (stock[s].count > 0 && used[s] >= stock[s].count) {
                continue;
            }
            Grid grid = open(s);
            if (tryGrid(grid)) {
                ++used[s];
                grids.push_back(std::move(grid));
                placed = true;
            }
        }
        if (!placed) {
            result.unplaced.push_back(part);
        }
    }
    double partArea = 0.0, sheetArea = 0.0;
    for (Grid& grid : grids) {
        const NestStock& kind = stock[grid.stock];
        grid.sheet.utilisation = grid.sheet.partArea / (kind.width * kind.height);
        grid.sheet.usedLength = std::min(grid.sheet.usedLength, kind.width);
        partArea += grid.sheet.partArea;
        sheetArea += kind.width * kind.height;
        result.sheets.push_back(std::move(grid.sheet));
    }
    result.utilisation = sheetArea > 0.0 ? partArea / sheetArea : 0.0;
    return result;
}

// Fewer copies left over, then fewer sheets, then less of the last sheet used.
bool better(const NestResult& a, const NestResult& b) {
    if (a.unplaced.size() != b.unplaced.size()) {
        return a.unplaced.size() < b.unplaced.size();
    }
    if (a.sheets.size() != b.sheets.size()) {
        return a.sheets.size() < b.sheets.size();
    }
    const double la = a.sheets.empty() ? 0.0 : a.sheets.back().usedLength;
    const double lb = b.sheets.empty() ? 0.0 : b.sheets.back().usedLength;
    return la < lb - 1e-9;
}

}  // namespace

double perimeter(const Loop& loop) {
    if (loop.isCircle) {
        return 2.0 * kPi * loop.radius;
    }
    double sum = 0.0;
    const std::size_t n = loop.points.size();
    for (std::size_t i = 0; i < n; ++i) {
        const Point2& a = loop.points[i];
        const Point2& b = loop.points[(i + 1) % n];
        if (i < loop.edges.size() && loop.edges[i].isArc) {
            const LoopEdge& edge = loop.edges[i];
            const double r = std::hypot(a.x - edge.center.x, a.y - edge.center.y);
            double sweep = std::atan2(b.y - edge.center.y, b.x - edge.center.x) - std::atan2(a.y - edge.center.y, a.x - edge.center.x);
            if (edge.counterClockwise) {
                while (sweep <= 0.0) sweep += 2.0 * kPi;
            } else {
                while (sweep >= 0.0) sweep -= 2.0 * kPi;
            }
            sum += r * std::abs(sweep);
        } else {
            sum += std::hypot(b.x - a.x, b.y - a.y);
        }
    }
    return sum;
}

NestResult nest(const std::vector<NestPart>& parts, const std::vector<NestStock>& stock, const NestSettings& settings) {
    NestResult empty;
    if (parts.empty() || stock.empty()) {
        for (std::size_t p = 0; p < parts.size(); ++p) {
            for (int k = 0; k < parts[p].quantity; ++k) {
                empty.unplaced.push_back(p);
            }
        }
        return empty;
    }
    // The grid: fine enough for the shapes, coarse enough to be quick on the biggest sheet.
    double largest = 0.0;
    for (const NestStock& kind : stock) {
        largest = std::max(largest, kind.width * kind.height);
    }
    const double cell = settings.cell > 0.0 ? settings.cell : std::clamp(std::sqrt(largest / 1.5e6), 0.5, 5.0);
    const double grow = settings.gap / 2.0;

    Prepared prepared;
    prepared.shapes.resize(parts.size());
    prepared.areas.resize(parts.size());
    for (std::size_t p = 0; p < parts.size(); ++p) {
        prepared.areas[p] = materialArea(parts[p]);
        const int turns = parts[p].rotate ? std::max(1, settings.turns) : 1;
        for (int mirror = 0; mirror < (parts[p].mirror ? 2 : 1); ++mirror) {
            for (int k = 0; k < turns; ++k) {
                Shape shape = shapeOf(parts[p], 360.0 * k / turns, mirror == 1, grow, cell);
                if (shape.columns > 0) {
                    prepared.shapes[p].push_back(std::move(shape));
                }
            }
        }
    }
    std::vector<std::size_t> copies;
    for (std::size_t p = 0; p < parts.size(); ++p) {
        if (prepared.shapes[p].empty()) {
            for (int k = 0; k < parts[p].quantity; ++k) {
                empty.unplaced.push_back(p);
            }
            continue;
        }
        for (int k = 0; k < parts[p].quantity; ++k) {
            copies.push_back(p);
        }
    }
    // Orders to try: the biggest first by area, by the longer side, by the shorter one; then
    // swaps of those while there is time.
    const auto sideOf = [&](std::size_t p, bool longer) {
        const Shape& shape = prepared.shapes[p].front();
        return longer ? std::max(shape.columns, shape.rows) : std::min(shape.columns, shape.rows);
    };
    std::vector<std::vector<std::size_t>> starts;
    for (int rule = 0; rule < 3; ++rule) {
        std::vector<std::size_t> order = copies;
        std::stable_sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) {
            if (rule == 0) return prepared.areas[a] > prepared.areas[b];
            if (rule == 1) return sideOf(a, true) > sideOf(b, true);
            return sideOf(a, false) > sideOf(b, false);
        });
        starts.push_back(std::move(order));
    }
    const auto begin = std::chrono::steady_clock::now();
    const auto elapsed = [&] { return std::chrono::duration<double>(std::chrono::steady_clock::now() - begin).count(); };
    NestResult best;
    std::vector<std::size_t> bestOrder;
    bool any = false;
    for (const auto& order : starts) {
        NestResult tried = fill(parts, stock, settings, prepared, order, cell);
        if (!any || better(tried, best)) {
            best = std::move(tried);
            bestOrder = order;
            any = true;
        }
    }
    std::mt19937 random(20261212);
    while (copies.size() > 1 && elapsed() < settings.seconds) {
        std::vector<std::size_t> order = bestOrder;
        // A few swaps near each other, mostly among the bigger parts at the start.
        std::uniform_int_distribution<std::size_t> pick(0, order.size() - 1);
        const int swaps = 1 + static_cast<int>(random() % 3);
        for (int s = 0; s < swaps; ++s) {
            const std::size_t i = pick(random);
            const std::size_t j = std::min(order.size() - 1, i + 1 + random() % 4);
            std::swap(order[i], order[j]);
        }
        NestResult tried = fill(parts, stock, settings, prepared, order, cell);
        if (better(tried, best)) {
            best = std::move(tried);
            bestOrder = std::move(order);
        }
    }
    best.unplaced.insert(best.unplaced.end(), empty.unplaced.begin(), empty.unplaced.end());
    for (const NestedSheet& sheet : best.sheets) {
        for (const NestPlacement& placement : sheet.placements) {
            for (const Loop& loop : parts[placement.part].drawing.outlines) {
                best.cutLength += perimeter(loop);
                ++best.pierces;
            }
        }
    }
    return best;
}

FlatDrawing placedDrawing(const NestPart& part, const NestPlacement& placement) {
    const auto move = [&](const Point2& p) {
        const Point2 q = turn(p, placement.angle, placement.mirrored);
        return Point2{q.x + placement.x, q.y + placement.y};
    };
    const auto moveLoop = [&](const Loop& loop) {
        Loop out = loop;
        if (loop.isCircle) {
            out.center = move(loop.center);
            return out;
        }
        for (Point2& p : out.points) {
            p = move(p);
        }
        for (LoopEdge& edge : out.edges) {
            edge.center = move(edge.center);
            if (placement.mirrored) {
                edge.counterClockwise = !edge.counterClockwise;
            }
        }
        return out;
    };
    FlatDrawing out = part.drawing;
    for (Loop& loop : out.outlines) {
        loop = moveLoop(loop);
    }
    for (Loop& loop : out.forms) {
        loop = moveLoop(loop);
    }
    for (auto* lines : {&out.bendLines, &out.rips, &out.formCuts}) {
        for (auto& line : *lines) {
            line = {move(line[0]), move(line[1])};
        }
    }
    if (placement.mirrored) {
        // Laid face down: what bent up now bends down.
        for (FlatDrawing::Bend& bend : out.bends) {
            bend.up = !bend.up;
        }
    }
    return out;
}

}  // namespace ctrl3d::core
