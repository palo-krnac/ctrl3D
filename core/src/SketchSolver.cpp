// Geometric constraint solver for sketches.
//
// Unknowns are the coordinates of the distinct points (line ends that
// coincide share one point, so connected lines stay connected) and the circle
// radii. Each constraint is a residual that must be zero. The solver takes
// minimum-norm Gauss-Newton steps, dx = J^T (J J^T + damping)^-1 (-r), which
// moves the geometry as little as possible and copes with sketches that are
// not fully constrained.

#include "ctrl3d/core/Sketch.h"

#include <algorithm>
#include <cmath>
#include <cstddef>

namespace ctrl3d::core {
namespace {

constexpr double kMergeTolerance = 1e-6;
constexpr int kFixed = -1;  // variable index of a point pinned to the origin

struct System {
    std::vector<double> x;           // unknowns: point coordinates (x, y pairs), then radii
    std::vector<int> lineStart;      // per line: index of the start point's x in 'x', or kFixed
    std::vector<int> lineEnd;
    std::vector<int> circleCenter;
    std::vector<int> circleRadius;   // per circle: index of the radius in 'x'
};

bool near(const Point2& p, const Point2& q) {
    return std::hypot(p.x - q.x, p.y - q.y) <= kMergeTolerance;
}

System buildSystem(const Sketch& sketch) {
    System system;
    std::vector<Point2> points;  // distinct movable points
    const auto indexOf = [&](const Point2& p) {
        if (near(p, {0.0, 0.0})) {
            return kFixed;
        }
        for (std::size_t i = 0; i < points.size(); ++i) {
            if (near(points[i], p)) {
                return static_cast<int>(i * 2);
            }
        }
        points.push_back(p);
        return static_cast<int>((points.size() - 1) * 2);
    };
    for (const SketchLine& line : sketch.lines) {
        system.lineStart.push_back(indexOf(line.a));
        system.lineEnd.push_back(indexOf(line.b));
    }
    for (const SketchCircle& circle : sketch.circles) {
        system.circleCenter.push_back(indexOf(circle.center));
    }
    for (const Point2& p : points) {
        system.x.push_back(p.x);
        system.x.push_back(p.y);
    }
    for (const SketchCircle& circle : sketch.circles) {
        system.circleRadius.push_back(static_cast<int>(system.x.size()));
        system.x.push_back(circle.radius);
    }
    return system;
}

// Index of a referenced point's x coordinate, kFixed for the origin, or -2
// when the reference is invalid.
int variableOf(const System& system, const PointRef& ref) {
    const auto in = [&](const std::vector<int>& list) {
        return ref.index >= 0 && ref.index < static_cast<int>(list.size());
    };
    switch (ref.kind) {
        case PointKind::Origin:       return kFixed;
        case PointKind::LineStart:    return in(system.lineStart) ? system.lineStart[ref.index] : -2;
        case PointKind::LineEnd:      return in(system.lineEnd) ? system.lineEnd[ref.index] : -2;
        case PointKind::CircleCenter: return in(system.circleCenter) ? system.circleCenter[ref.index] : -2;
    }
    return -2;
}

double coordinate(const std::vector<double>& x, int variable, int axis) {
    return variable == kFixed ? 0.0 : x[static_cast<std::size_t>(variable + axis)];
}

// One residual and its sparse gradient (variable index, derivative).
struct Row {
    double residual = 0.0;
    std::vector<std::pair<int, double>> gradient;

    void add(int variable, int axis, double derivative) {
        if (variable != kFixed) {
            gradient.emplace_back(variable + axis, derivative);
        }
    }
};

// The sign each distance dimension keeps, so a point stays on its side.
struct Signs {
    std::vector<double> sign;
};

bool evaluate(const Sketch& sketch, const System& system, const std::vector<double>& x,
              const Signs& signs, std::vector<Row>& rows) {
    rows.clear();
    for (std::size_t c = 0; c < sketch.constraints.size(); ++c) {
        const SketchConstraint& constraint = sketch.constraints[c];
        Row row;
        const bool onLine = constraint.entity >= 0 &&
                            constraint.entity < static_cast<int>(sketch.lines.size());
        switch (constraint.type) {
            case ConstraintType::Horizontal:
            case ConstraintType::Vertical: {
                if (!onLine) {
                    return false;
                }
                const int axis = constraint.type == ConstraintType::Horizontal ? 1 : 0;
                const int a = system.lineStart[constraint.entity];
                const int b = system.lineEnd[constraint.entity];
                row.residual = coordinate(x, b, axis) - coordinate(x, a, axis);
                row.add(b, axis, 1.0);
                row.add(a, axis, -1.0);
                break;
            }
            case ConstraintType::Length: {
                if (!onLine) {
                    return false;
                }
                const int a = system.lineStart[constraint.entity];
                const int b = system.lineEnd[constraint.entity];
                const double dx = coordinate(x, b, 0) - coordinate(x, a, 0);
                const double dy = coordinate(x, b, 1) - coordinate(x, a, 1);
                const double length = std::max(std::hypot(dx, dy), 1e-12);
                row.residual = length - constraint.value;
                row.add(b, 0, dx / length);
                row.add(b, 1, dy / length);
                row.add(a, 0, -dx / length);
                row.add(a, 1, -dy / length);
                break;
            }
            case ConstraintType::Diameter: {
                if (constraint.entity < 0 ||
                    constraint.entity >= static_cast<int>(system.circleRadius.size())) {
                    return false;
                }
                const int r = system.circleRadius[constraint.entity];
                row.residual = 2.0 * x[static_cast<std::size_t>(r)] - constraint.value;
                row.gradient.emplace_back(r, 2.0);
                break;
            }
            case ConstraintType::DistanceX:
            case ConstraintType::DistanceY: {
                const int a = variableOf(system, constraint.a);
                const int b = variableOf(system, constraint.b);
                if (a == -2 || b == -2) {
                    return false;
                }
                const int axis = constraint.type == ConstraintType::DistanceX ? 0 : 1;
                const double s = signs.sign[c];
                row.residual = s * (coordinate(x, b, axis) - coordinate(x, a, axis)) - constraint.value;
                row.add(b, axis, s);
                row.add(a, axis, -s);
                break;
            }
        }
        rows.push_back(std::move(row));
    }
    return true;
}

// Solves the dense system A y = b in place by Gaussian elimination with
// partial pivoting. A is n x n, row-major.
bool solveLinear(std::vector<double>& a, std::vector<double>& b, std::size_t n) {
    for (std::size_t column = 0; column < n; ++column) {
        std::size_t pivot = column;
        for (std::size_t row = column + 1; row < n; ++row) {
            if (std::abs(a[row * n + column]) > std::abs(a[pivot * n + column])) {
                pivot = row;
            }
        }
        if (std::abs(a[pivot * n + column]) < 1e-14) {
            return false;
        }
        if (pivot != column) {
            for (std::size_t k = 0; k < n; ++k) {
                std::swap(a[column * n + k], a[pivot * n + k]);
            }
            std::swap(b[column], b[pivot]);
        }
        for (std::size_t row = column + 1; row < n; ++row) {
            const double factor = a[row * n + column] / a[column * n + column];
            if (factor == 0.0) {
                continue;
            }
            for (std::size_t k = column; k < n; ++k) {
                a[row * n + k] -= factor * a[column * n + k];
            }
            b[row] -= factor * b[column];
        }
    }
    for (std::size_t i = n; i-- > 0;) {
        double sum = b[i];
        for (std::size_t k = i + 1; k < n; ++k) {
            sum -= a[i * n + k] * b[k];
        }
        b[i] = sum / a[i * n + i];
    }
    return true;
}

}  // namespace

Point2 pointOf(const Sketch& sketch, const PointRef& ref) {
    const auto line = [&]() -> const SketchLine* {
        return ref.index >= 0 && ref.index < static_cast<int>(sketch.lines.size())
                   ? &sketch.lines[static_cast<std::size_t>(ref.index)]
                   : nullptr;
    };
    switch (ref.kind) {
        case PointKind::Origin:
            break;
        case PointKind::LineStart:
            if (const SketchLine* l = line()) return l->a;
            break;
        case PointKind::LineEnd:
            if (const SketchLine* l = line()) return l->b;
            break;
        case PointKind::CircleCenter:
            if (ref.index >= 0 && ref.index < static_cast<int>(sketch.circles.size())) {
                return sketch.circles[static_cast<std::size_t>(ref.index)].center;
            }
            break;
    }
    return {0.0, 0.0};
}

double measure(const Sketch& sketch, const SketchConstraint& dimension) {
    switch (dimension.type) {
        case ConstraintType::Length:
            if (dimension.entity >= 0 && dimension.entity < static_cast<int>(sketch.lines.size())) {
                const SketchLine& line = sketch.lines[static_cast<std::size_t>(dimension.entity)];
                return std::hypot(line.b.x - line.a.x, line.b.y - line.a.y);
            }
            break;
        case ConstraintType::Diameter:
            if (dimension.entity >= 0 &&
                dimension.entity < static_cast<int>(sketch.circles.size())) {
                return 2.0 * sketch.circles[static_cast<std::size_t>(dimension.entity)].radius;
            }
            break;
        case ConstraintType::DistanceX:
            return std::abs(pointOf(sketch, dimension.b).x - pointOf(sketch, dimension.a).x);
        case ConstraintType::DistanceY:
            return std::abs(pointOf(sketch, dimension.b).y - pointOf(sketch, dimension.a).y);
        case ConstraintType::Horizontal:
        case ConstraintType::Vertical:
            break;
    }
    return 0.0;
}

bool solve(Sketch& sketch, double tolerance) {
    if (sketch.constraints.empty()) {
        return true;
    }
    for (const SketchConstraint& constraint : sketch.constraints) {
        if (constraint.isDimension() && constraint.value <= 0.0) {
            return false;
        }
    }

    System system = buildSystem(sketch);
    std::vector<double>& x = system.x;

    // A distance dimension keeps its points on the sides they started on.
    Signs signs;
    for (const SketchConstraint& constraint : sketch.constraints) {
        double sign = 1.0;
        if (constraint.type == ConstraintType::DistanceX) {
            sign = pointOf(sketch, constraint.b).x < pointOf(sketch, constraint.a).x ? -1.0 : 1.0;
        } else if (constraint.type == ConstraintType::DistanceY) {
            sign = pointOf(sketch, constraint.b).y < pointOf(sketch, constraint.a).y ? -1.0 : 1.0;
        }
        signs.sign.push_back(sign);
    }

    std::vector<Row> rows;
    bool converged = false;
    for (int iteration = 0; iteration < 60; ++iteration) {
        if (!evaluate(sketch, system, x, signs, rows)) {
            return false;
        }
        double worst = 0.0;
        for (const Row& row : rows) {
            worst = std::max(worst, std::abs(row.residual));
        }
        if (worst < tolerance) {
            converged = true;
            break;
        }

        // Minimum-norm step: (J J^T + damping) y = -r, dx = J^T y.
        const std::size_t m = rows.size();
        std::vector<double> normal(m * m, 0.0);
        std::vector<double> rhs(m, 0.0);
        for (std::size_t i = 0; i < m; ++i) {
            rhs[i] = -rows[i].residual;
            for (std::size_t j = i; j < m; ++j) {
                double sum = 0.0;
                for (const auto& [vi, di] : rows[i].gradient) {
                    for (const auto& [vj, dj] : rows[j].gradient) {
                        if (vi == vj) {
                            sum += di * dj;
                        }
                    }
                }
                normal[i * m + j] = sum;
                normal[j * m + i] = sum;
            }
            normal[i * m + i] += 1e-10;
        }
        if (!solveLinear(normal, rhs, m)) {
            return false;
        }
        for (std::size_t i = 0; i < m; ++i) {
            for (const auto& [variable, derivative] : rows[i].gradient) {
                x[static_cast<std::size_t>(variable)] += derivative * rhs[i];
            }
        }
    }
    if (!converged) {
        return false;
    }
    for (const int radius : system.circleRadius) {
        if (x[static_cast<std::size_t>(radius)] <= 0.0) {
            return false;
        }
    }

    // Write the solution back.
    const auto point = [&](int variable) {
        return Point2{coordinate(x, variable, 0), coordinate(x, variable, 1)};
    };
    for (std::size_t i = 0; i < sketch.lines.size(); ++i) {
        sketch.lines[i].a = point(system.lineStart[i]);
        sketch.lines[i].b = point(system.lineEnd[i]);
    }
    for (std::size_t i = 0; i < sketch.circles.size(); ++i) {
        sketch.circles[i].center = point(system.circleCenter[i]);
        sketch.circles[i].radius = x[static_cast<std::size_t>(system.circleRadius[i])];
    }
    return true;
}

}  // namespace ctrl3d::core
