#include "ctrl3d/geom/SketchFollow.h"

#include <array>
#include <cmath>
#include <cstddef>
#include <optional>
#include <vector>

#include "ctrl3d/geom/Measure.h"

namespace ctrl3d::geom {
namespace {

using Vec = std::array<double, 3>;

std::vector<Vec> pointsOfEdge(const Mesh& mesh, int edge) {
    std::vector<Vec> points;
    if (edge < 0 || edge >= static_cast<int>(mesh.edges.size())) {
        return points;
    }
    const std::vector<float>& line = mesh.edges[static_cast<std::size_t>(edge)];
    for (std::size_t i = 0; i + 2 < line.size(); i += 3) {
        points.push_back({line[i], line[i + 1], line[i + 2]});
    }
    return points;
}

bool differs(const core::Point2& a, const core::Point2& b) {
    return std::hypot(a.x - b.x, a.y - b.y) > 1e-7;
}

// Display meshes are single precision: 39.999998 is 40.
double tidy(double value) { return std::round(value * 1e4) / 1e4; }

}  // namespace

bool followsModel(const core::Sketch& sketch) {
    if (sketch.supportFace >= 0) {
        return true;
    }
    for (const core::SketchConstraint& constraint : sketch.constraints) {
        if (constraint.a.model.part != core::ModelRef::Part::None ||
            constraint.b.model.part != core::ModelRef::Part::None) {
            return true;
        }
    }
    return false;
}

bool followModel(const Mesh& body, core::Sketch& sketch, std::string* error) {
    core::Sketch updated = sketch;
    bool changed = false;

    // 1. The face the sketch lies on.
    if (updated.supportFace >= 0) {
        if (const auto plane = facePlane(body, updated.supportFace)) {
            const core::SketchFrame old = core::frameOf(updated);
            const double along = plane->normal[0] * old.normal[0] + plane->normal[1] * old.normal[1] +
                                 plane->normal[2] * old.normal[2];
            // The side the sketch looks to: its normal, or against it when flipped.
            const double facing = updated.frame ? 1.0 : (updated.flipped ? -1.0 : 1.0);
            if (along * facing > 0.99999) {
                const double height = (plane->point[0] - old.origin[0]) * old.normal[0] +
                                      (plane->point[1] - old.origin[1]) * old.normal[1] +
                                      (plane->point[2] - old.origin[2]) * old.normal[2];
                if (std::abs(height) > 1e-6) {
                    if (updated.frame) {
                        for (int k = 0; k < 3; ++k) {
                            updated.frame->origin[static_cast<std::size_t>(k)] = tidy(
                                old.origin[static_cast<std::size_t>(k)] +
                                old.normal[static_cast<std::size_t>(k)] * height);
                        }
                    } else {
                        updated.offset = tidy(updated.offset + height);
                    }
                    changed = true;
                }
            }
        }
    }

    // 2. The corners and edges its dimensions were taken from.
    const core::SketchFrame frame = core::frameOf(updated);
    const auto place = [&](core::PointRef& ref, core::Point2* axis) {
        if (ref.kind != core::PointKind::Fixed || ref.model.part == core::ModelRef::Part::None) {
            return;
        }
        const std::vector<Vec> points = pointsOfEdge(body, ref.model.edge);
        if (points.size() < 2) {
            return;  // the edge is gone: the point stays where it was
        }
        core::Point2 at = ref.at;
        switch (ref.model.part) {
            case core::ModelRef::Part::Start:
                at = frame.project(points.front());
                break;
            case core::ModelRef::Part::End:
                at = frame.project(points.back());
                break;
            case core::ModelRef::Part::Centre: {
                // The middle of a closed round edge; its last point repeats the first.
                Vec sum{0, 0, 0};
                for (std::size_t i = 0; i + 1 < points.size(); ++i) {
                    for (std::size_t k = 0; k < 3; ++k) {
                        sum[k] += points[i][k];
                    }
                }
                const double count = static_cast<double>(points.size() - 1);
                at = frame.project({sum[0] / count, sum[1] / count, sum[2] / count});
                break;
            }
            case core::ModelRef::Part::Edge: {
                at = frame.project(points.front());
                if (axis != nullptr) {
                    const core::Point2 end = frame.project(points.back());
                    const core::Point2 along = {tidy(end.x) - tidy(at.x), tidy(end.y) - tidy(at.y)};
                    if (std::hypot(along.x, along.y) > 1e-6 && differs(along, *axis)) {
                        *axis = along;
                        changed = true;
                    }
                }
                break;
            }
            case core::ModelRef::Part::None:
                break;
        }
        at = {tidy(at.x), tidy(at.y)};
        if (differs(at, ref.at)) {
            ref.at = at;
            changed = true;
        }
    };
    for (core::SketchConstraint& constraint : updated.constraints) {
        place(constraint.a, nullptr);
        place(constraint.b, &constraint.axis);
    }

    if (!changed) {
        return false;
    }
    // 3. The dimensions hold from the new places.
    core::Sketch solved = updated;
    if (core::solve(solved)) {
        sketch = std::move(solved);
        return true;
    }
    // They cannot: the plane and the references move, the geometry stays, so
    // the user sees the dimension that no longer fits.
    if (error != nullptr) {
        *error = "its dimensions from the model no longer fit";
    }
    sketch = std::move(updated);
    return true;
}

}  // namespace ctrl3d::geom
