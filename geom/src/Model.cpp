#include "ctrl3d/geom/Model.h"

#include <algorithm>
#include <cmath>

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
        feature.type != core::FeatureType::Revolve) {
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

BuildResult buildModel(Kernel& kernel, const core::Document& document) {
    BuildResult result;

    for (const core::Feature& feature : document.features()) {
        if (!document.isActive(feature.id)) {
            continue;
        }
        const auto fail = [&](const std::string& reason) {
            result.errors.push_back(feature.name + ": " + reason);
        };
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
                const core::Sketch& sketch = *sketchFeature->sketch;
                const std::vector<core::Profile> profiles = core::findProfiles(sketch);
                if (profiles.empty()) {
                    fail("the sketch has no closed profile");
                    continue;
                }
                const Shape solid = kernel.revolve(profiles, sketch.plane, sketch.offset, axisPoint,
                                                   axisDirection, from, to);
                if (solid.isNull()) {
                    fail(kernel.isExact() ? "the kernel could not revolve the profile; it must lie on "
                                            "one side of the axis"
                                          : noKernel);
                    continue;
                }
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
            const core::Sketch& sketch = *sketchFeature->sketch;
            const std::vector<core::Profile> profiles = core::findProfiles(sketch);
            if (profiles.empty()) {
                fail("the sketch has no closed profile");
                continue;
            }

            // "Outward" is the side the sketched face looks to. An extrude
            // grows outward; a cut goes the other way, into the body.
            const double outward = sketch.flipped ? -1.0 : 1.0;
            const auto sweep = [&](double direction, double length) {
                double from = direction > 0.0 ? sketch.offset : sketch.offset - length;
                if (symmetric) {
                    from = sketch.offset - length / 2.0;
                }
                return kernel.extrude(profiles, sketch.plane, from, from + length);
            };

            if (!isCut) {
                const Shape solid = sweep(flip ? -outward : outward, depth);
                if (solid.isNull()) {
                    fail(kernel.isExact() ? "the kernel could not extrude the profile" : noKernel);
                    continue;
                }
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
                tool = kernel.extrude(profiles, sketch.plane, sketch.offset - kThroughAll,
                                      sketch.offset + kThroughAll);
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
                const Shape other = kernel.cut(result.shape, sweep(outward, depth));
                if (!other.isNull()) {
                    remaining = other;
                }
            }
            result.shape = remaining;
        }
    }
    return result;
}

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
