#include "ctrl3d/geom/Model.h"

namespace ctrl3d::geom {

BuildResult buildModel(Kernel& kernel, const core::Document& document) {
    BuildResult result;

    for (const core::Feature& feature : document.features()) {
        if ((feature.type == core::FeatureType::Fillet ||
             feature.type == core::FeatureType::Chamfer) &&
            document.isActive(feature.id)) {
            const bool isFillet = feature.type == core::FeatureType::Fillet;
            const char* key = isFillet ? kParamRadius : kParamDistance;
            const auto size = feature.params.find(key);
            if (size == feature.params.end() || size->second <= 0.0) {
                result.errors.push_back(feature.name + ": needs a positive '" + key + "'");
            } else if (result.shape.isNull()) {
                result.errors.push_back(feature.name + ": there is no body yet");
            } else {
                const Shape blended =
                    isFillet ? kernel.fillet(result.shape, feature.edges, size->second)
                             : kernel.chamfer(result.shape, feature.edges, size->second);
                if (blended.isNull()) {
                    result.errors.push_back(
                        feature.name + (kernel.isExact()
                                            ? ": the kernel could not build it on these edges; "
                                              "try a smaller size or fewer edges"
                                            : ": this build has no solid modelling kernel"));
                } else {
                    result.shape = blended;
                }
            }
            continue;
        }
        if (feature.type == core::FeatureType::Import && document.isActive(feature.id)) {
            const Shape imported = kernel.importStep(feature.path);
            if (imported.isNull()) {
                result.errors.push_back(
                    feature.name + (kernel.isExact() ? ": the STEP file could not be read: "
                                                     : ": STEP import needs Open CASCADE: ") +
                    feature.path);
            } else if (result.shape.isNull()) {
                result.shape = imported;
            } else {
                const Shape united = kernel.fuse(result.shape, imported);
                if (united.isNull()) {
                    result.errors.push_back(feature.name + ": could not be united with the body");
                } else {
                    result.shape = united;
                }
            }
            continue;
        }
        const bool isExtrude = feature.type == core::FeatureType::Extrude;
        const bool isCut = feature.type == core::FeatureType::Cut;
        if ((!isExtrude && !isCut) || !document.isActive(feature.id)) {
            continue;
        }
        const auto fail = [&](const std::string& reason) {
            result.errors.push_back(feature.name + ": " + reason);
        };

        const auto sketchParam = feature.params.find(kParamSketch);
        const auto depthParam = feature.params.find(kParamDepth);
        if (sketchParam == feature.params.end() || depthParam == feature.params.end()) {
            fail("needs the parameters 'sketch' and 'depth'");
            continue;
        }
        const auto sketchId = static_cast<core::FeatureId>(sketchParam->second);
        const core::Feature* sketchFeature = document.find(sketchId);
        if (sketchFeature == nullptr || !sketchFeature->sketch) {
            fail("its sketch no longer exists");
            continue;
        }
        if (!document.isActive(sketchId)) {
            fail("its sketch is suppressed or rolled back");
            continue;
        }
        const double depth = depthParam->second;
        if (depth <= 0.0) {
            fail("the depth must be greater than zero");
            continue;
        }
        const core::Sketch& sketch = *sketchFeature->sketch;
        const std::vector<core::Profile> profiles = core::findProfiles(sketch);
        if (profiles.empty()) {
            fail("the sketch has no closed profile");
            continue;
        }
        if (isCut && result.shape.isNull()) {
            fail("there is no body to cut");
            continue;
        }

        // An extrude adds material away from the face the sketch lies on.
        // A cut removes material on both sides of the sketch plane, so it
        // works whichever way the face looks.
        double from = sketch.offset;
        double to = sketch.offset;
        if (isCut) {
            from -= depth;
            to += depth;
        } else if (sketch.flipped) {
            from -= depth;
        } else {
            to += depth;
        }

        const Shape tool = kernel.extrude(profiles, sketch.plane, from, to);
        if (tool.isNull()) {
            fail(kernel.isExact() ? "the kernel could not extrude the profile"
                                  : "this build has no solid modelling kernel");
            continue;
        }
        if (result.shape.isNull()) {
            result.shape = tool;
            continue;
        }
        const Shape combined = isCut ? kernel.cut(result.shape, tool) : kernel.fuse(result.shape, tool);
        if (combined.isNull()) {
            fail(isCut ? "could not be cut from the body" : "could not be united with the body");
            continue;
        }
        result.shape = combined;
    }
    return result;
}

}  // namespace ctrl3d::geom
