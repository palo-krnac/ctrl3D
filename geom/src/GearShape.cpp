#include "ctrl3d/geom/GearShape.h"

#include <cmath>

namespace ctrl3d::geom {

Shape gearSolid(Kernel& kernel, const core::gear::Spec& gear, std::string* error) {
    const auto failed = [&](const std::string& why) {
        if (error != nullptr) *error = why;
        return Shape();
    };
    const std::string why = core::gear::problem(gear);
    if (!why.empty()) return failed(why);
    if (!kernel.isExact()) return failed("making a gear needs Open CASCADE");
    const core::Profile profile = core::gear::profile(gear);
    if (profile.outer.points.empty() && !profile.outer.isCircle) return failed("the numbers make no tooth");
    const double beta = gear.helixAngle * 3.14159265358979323846 / 180.0;
    const core::SketchFrame base;  // the Front plane: Z up
    Shape shape;
    if (gear.kind == core::gear::Kind::Rack) {
        if (std::fabs(beta) < 1e-12) {
            shape = kernel.extrude({profile}, base, 0.0, gear.width);
        } else {
            // A helical rack: the same section, moved along the rack as it rises.
            core::SketchFrame top;
            top.origin = {gear.width * std::tan(beta), 0.0, gear.width};
            shape = kernel.loft({profile.outer, profile.outer}, {base, top}, true);
        }
    } else {
        const core::gear::Geometry geo = core::gear::geometry(gear);
        const double twist = gear.width * std::tan(beta) / (geo.reference / 2.0);
        shape = kernel.twistedExtrude({profile}, base, gear.width, twist);
    }
    if (shape.isNull()) return failed("the kernel could not make the gear");
    if (error != nullptr) error->clear();
    return shape;
}

}  // namespace ctrl3d::geom
