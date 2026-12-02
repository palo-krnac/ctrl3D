#include "ctrl3d/geom/Model.h"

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
    if (feature.type != core::FeatureType::Extrude && feature.type != core::FeatureType::Cut) {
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
            const Shape imported = kernel.importStep(feature.path);
            if (imported.isNull()) {
                fail((kernel.isExact() ? "the STEP file could not be read: "
                                       : "STEP import needs Open CASCADE: ") + feature.path);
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

        const bool isCut = feature.type == core::FeatureType::Cut;
        if (feature.type != core::FeatureType::Extrude && !isCut) {
            continue;
        }

        const std::vector<core::FeatureId> sketchIds = sketchesOf(feature);
        const double depth = param(feature, kParamDepth, 0.0);
        const bool flip = param(feature, kParamFlip, 0.0) != 0.0;
        const bool through = isCut && param(feature, kParamThrough, 0.0) != 0.0;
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
                const double from = direction > 0.0 ? sketch.offset : sketch.offset - length;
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
            if (!through && !flip && std::abs(kernel.volume(remaining) - before) <= before * 1e-9) {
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

}  // namespace ctrl3d::geom
