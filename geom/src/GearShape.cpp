#include "ctrl3d/geom/GearShape.h"

#include <algorithm>
#include <cmath>


namespace ctrl3d::geom {

namespace {

constexpr double kPi = 3.14159265358979323846;
// Points through which each flank and root fillet is drawn as one smooth curve: a cubic through 13
// points of the involute stays within a micrometre of it, and fewer poles make every boolean on
// the teeth quicker.
constexpr int kFlankPoints = 12;

core::Loop circleLoop(double radius, double x = 0.0, double y = 0.0) {
    core::Loop c;
    c.isCircle = true;
    c.center = {x, y};
    c.radius = radius;
    return c;
}

core::Profile disc(double radius, double x = 0.0, double y = 0.0) {
    core::Profile p;
    p.outer = circleLoop(radius, x, y);
    return p;
}

// A frame on the XY plane at height z.
core::SketchFrame at(double z) {
    core::SketchFrame f;
    f.origin = {0.0, 0.0, z};
    return f;
}

// The plane through the axis that holds +X and +Z: sketch x is the radius, sketch y the height.
core::SketchFrame section() {
    core::SketchFrame f;
    f.x = {1.0, 0.0, 0.0};
    f.y = {0.0, 0.0, 1.0};
    f.normal = {0.0, -1.0, 0.0};
    return f;
}

// A ring that cuts a 45° chamfer c off the edge of a circle of radius r lying at height z, in the
// section's coordinates (radius, height): 'outer' when the material lies inside the circle (the tips,
// a hub), else outside it (a hole); 'up' when the face looks to +Z.
core::Profile chamferCut(double r, double z, double c, bool outer, bool up) {
    const double s = up ? 1.0 : -1.0;
    const double e = c + 1.0;  // past the edge, so the cut leaves no sliver
    core::Profile p;
    if (outer) {
        // The chamfer runs from (r - c, z) on the face to (r, z - s c) on the side.
        p.outer.points = {{r - c, z}, {r + e, z - s * (c + e)}, {r + e, z + s * e}, {r - c, z + s * e}};
    } else {
        // From (r + c, z) on the face to (r, z - s c) in the hole; not across the axis.
        const double x0 = std::max(0.0, r - e);
        p.outer.points = {{r + c, z}, {r + c, z + s * e}, {x0, z + s * e}, {x0, z - s * (c + r - x0)}};
    }
    p.outer.edges.assign(p.outer.points.size(), core::LoopEdge{});
    if (core::area(p.outer) < 0.0) {
        std::reverse(p.outer.points.begin(), p.outer.points.end());
    }
    return p;
}

// How near the axis a loop comes: its circle, or the nearest of its corners and straight sides (its
// arcs are about the axis and no nearer than their ends).
double nearestOf(const core::Loop& loop) {
    if (loop.isCircle) return loop.radius;
    double best = 1e9;
    const std::size_t n = loop.points.size();
    for (std::size_t i = 0; i < n; ++i) {
        const core::Point2 a = loop.points[i], b = loop.points[(i + 1) % n];
        best = std::min(best, std::hypot(a.x, a.y));
        if (!loop.edges.empty() && loop.edges[i].isArc) continue;
        const double dx = b.x - a.x, dy = b.y - a.y, len = dx * dx + dy * dy;
        const double t = len > 0.0 ? std::clamp(-(a.x * dx + a.y * dy) / len, 0.0, 1.0) : 0.0;
        best = std::min(best, std::hypot(a.x + t * dx, a.y + t * dy));
    }
    return best;
}

// The set screw's tapped hole: from the axis out to 'reach', where the screw points.
Shape setScrewHole(Kernel& kernel, const core::gear::Spec& gear, const core::gear::Body& body, double reach) {
    const double a = kPi / 2.0 + gear.setScrewAngle * kPi / 180.0;
    core::SketchFrame f;
    f.origin = {0.0, 0.0, body.setScrewAt};
    f.normal = {std::cos(a), std::sin(a), 0.0};
    f.x = {0.0, 0.0, 1.0};
    f.y = {f.normal[1] * f.x[2] - f.normal[2] * f.x[1], f.normal[2] * f.x[0] - f.normal[0] * f.x[2],
           f.normal[0] * f.x[1] - f.normal[1] * f.x[0]};  // normal x X: x, y and the normal turn right-handed
    return kernel.extrude({disc(body.tapDrill / 2.0)}, f, 0.0, reach);
}

}  // namespace

Shape gearSolid(Kernel& kernel, const core::gear::Spec& gear, std::string* error) {
    namespace gr = core::gear;
    const auto failed = [&](const std::string& why) {
        if (error != nullptr) *error = why;
        return Shape();
    };
    const std::string why = gr::problem(gear);
    if (!why.empty()) return failed(why);
    if (!kernel.isExact()) return failed("making a gear needs Open CASCADE");
    const gr::Body body = gr::body(gear);
    const double beta = gear.helixAngle * kPi / 180.0;
    const double width = gear.width;
    Shape shape;
    if (gear.kind == gr::Kind::Rack) {
        const core::Profile profile = gr::profile(gear);
        if (profile.outer.points.empty()) return failed("the numbers make no tooth");
        if (std::fabs(beta) < 1e-12) {
            shape = kernel.extrude({profile}, at(0.0), 0.0, width);
        } else {
            // A helical rack: the same section, moved along the rack as it rises.
            core::SketchFrame top = at(width);
            top.origin[0] = width * std::tan(beta);
            shape = kernel.loft({profile.outer, profile.outer}, {at(0.0), top}, true);
        }
        if (shape.isNull()) return failed("the kernel could not make the rack");
        if (gear.rackHoles > 0) {
            // Counterbored holes for cap screws through the rack's depth, the heads on its front.
            const gr::Screw screw = *gr::screwFor(gear.rackScrew > 0.0 ? gear.rackScrew
                                                  : gear.module <= 1.0 ? 4.0 : gear.module <= 1.5 ? 5.0
                                                  : gear.module <= 2.0 ? 6.0 : gear.module <= 3.0 ? 8.0
                                                  : gear.module <= 4.0 ? 10.0 : 12.0);
            const double pitch = kPi * gear.module / std::cos(beta);
            const double length = gear.teeth * pitch;
            const double hf = gear.dedendum * gear.module;
            double depth = gear.rim;
            if (depth <= 0.0) depth = std::max(2.0 * gear.module, screw.counterbore + 4.0);
            const double y = -hf - depth / 2.0;
            std::vector<Shape> tools;
            for (int i = 0; i < gear.rackHoles; ++i) {
                const double x = length * (i + 0.5) / gear.rackHoles;
                tools.push_back(kernel.extrude({disc(screw.clearance / 2.0, x, y)}, at(0.0), -1.0, width + 1.0));
                tools.push_back(kernel.extrude({disc(screw.counterbore / 2.0, x, y)}, at(0.0), width - screw.counterboreDepth, width + 1.0));
            }
            for (const Shape& t : tools) {
                if (t.isNull()) return failed("the kernel could not make the rack's holes");
            }
            shape = kernel.cutAll(shape, tools);
            if (shape.isNull()) return failed("the kernel could not drill the rack");
        }
        if (error != nullptr) error->clear();
        return shape;
    }

    if (gear.kind == gr::Kind::Worm) {
        // A ZA worm along Z, its middle at the origin: each start's straight-sided axial section swept
        // along its helix (right-hand) past both ends, trimmed to the length, on its core; shaft
        // stubs on its ends, a hole through it.
        const gr::WormGeometry w = gr::worm(gear);
        const double mx = gear.module, half = gear.width / 2.0, ra = w.wormTip / 2.0, rf = w.wormRoot / 2.0;
        const double r1 = w.wormPitch / 2.0, ta = std::tan(gear.pressureAngle * kPi / 180.0);
        // Half the thread's axial width at radius r; the thinning taken off square to the flanks.
        const double thin = gear.thinning / (2.0 * std::cos(w.leadAngle * kPi / 180.0));
        const auto halfWidth = [&](double r) { return w.axialPitch / 4.0 - thin - (r - r1) * ta; };
        const double inside = rf - 0.3 * mx;  // into the core, so the two fuse
        const double from = -w.lead * std::ceil(half / w.lead + 1.0), to = -from;
        std::vector<Shape> threads;
        for (int j = 0; j < gear.teeth; ++j) {
            const double at = j * w.axialPitch;
            const std::vector<core::Point2> section = {{inside, at - halfWidth(inside)},
                                                       {ra, at - halfWidth(ra)},
                                                       {ra, at + halfWidth(ra)},
                                                       {inside, at + halfWidth(inside)}};
            const Shape thread = kernel.helix(section, {0.0, 0.0, 0.0}, {0.0, 0.0, 1.0}, {1.0, 0.0, 0.0}, w.lead, from, to);
            if (thread.isNull()) return failed("the kernel could not sweep the worm's thread");
            threads.push_back(thread);
        }
        const Shape length = kernel.extrude({disc(ra + mx)}, at(-half), 0.0, gear.width);
        Shape thread = threads.front();
        if (threads.size() > 1) {
            thread = kernel.fuseAll(threads.front(), std::vector<Shape>(threads.begin() + 1, threads.end()));
            if (thread.isNull()) return failed("the kernel could not join the worm's starts");
        }
        thread = kernel.common(thread, length);
        if (thread.isNull()) return failed("the kernel could not trim the worm's thread");
        std::vector<Shape> parts = {thread};
        // Shaft stubs: on one end or both.
        double stub = gear.hubDiameter > 0.0 ? gear.hubDiameter : std::floor(0.75 * w.wormRoot);
        const double stubLength = gear.hubLength > 0.0 ? gear.hubLength : std::max(stub, gear.width / 3.0);
        if (gear.hub == gr::Hub::Front || gear.hub == gr::Hub::Both) parts.push_back(kernel.extrude({disc(stub / 2.0)}, at(half), 0.0, stubLength));
        if (gear.hub == gr::Hub::Back || gear.hub == gr::Hub::Both) parts.push_back(kernel.extrude({disc(stub / 2.0)}, at(-half - stubLength), 0.0, stubLength));
        shape = kernel.extrude({disc(rf)}, at(-half), 0.0, gear.width);
        for (const Shape& part : parts) {
            if (part.isNull()) return failed("the kernel could not make the worm's shaft");
        }
        shape = kernel.fuseAll(shape, parts);
        if (shape.isNull()) return failed("the kernel could not put the worm together");
        if (gear.bore > 0.0) {
            core::Profile p;
            p.outer = gr::shaftLoop(gear);
            const double reach = half + stubLength + 1.0;
            const Shape hole = kernel.extrude({p}, at(-reach), 0.0, 2.0 * reach);
            if (hole.isNull()) return failed("the kernel could not make the hole");
            shape = kernel.cutAll(shape, {hole});
            if (shape.isNull()) return failed("the kernel could not drill the worm");
        }
        if (error != nullptr) error->clear();
        return shape;
    }
    if (gear.kind == gr::Kind::WormWheel) {
        // Cut like a helical gear at the lead angle (the hob's teeth meet it as a crossed helical
        // gear's would), its tips taken back to the throat: the hollow round the worm's axis.
        const gr::WormGeometry w = gr::worm(gear);
        const gr::Spec helical = gr::wormWheelAsHelical(gear);
        std::string why;
        shape = gearSolid(kernel, helical, &why);
        if (shape.isNull()) return failed(why);
        const gr::Body hb = gr::body(helical);
        const double zc = hb.from + gear.width / 2.0, rk = w.throatRadius, a = w.centreDistance;
        const double h = std::min(gear.width / 2.0 + 0.5, 0.999 * rk), c = std::sqrt(rk * rk - h * h);
        const double outside = w.wheelOutside / 2.0 + gear.module;
        core::Profile hollow;
        hollow.outer.points = {{a - c, zc - h}, {outside, zc - h}, {outside, zc + h}, {a - c, zc + h}};
        hollow.outer.edges.assign(4, core::LoopEdge{});
        hollow.outer.edges[3].isArc = true;
        hollow.outer.edges[3].center = {a, zc};
        hollow.outer.edges[3].counterClockwise = true;
        const Shape cutter = kernel.revolve({hollow}, section(), {0.0, 0.0}, {0.0, 1.0}, 0.0, 2.0 * kPi);
        if (cutter.isNull()) return failed("the kernel could not make the throat");
        shape = kernel.cutAll(shape, {cutter});
        if (shape.isNull()) return failed("the kernel could not cut the throat");
        if (error != nullptr) error->clear();
        return shape;
    }
    if (gear.kind == gr::Kind::Bevel) {
        // Straight teeth run to the apex: a ruled loft between two sections square to the axis, one
        // past the heel and one inside the toe, each the other scaled about the apex; then the blank
        // between the back cone and the front cone, its flat faces, a hub on the back and the hole.
        const gr::BevelGeometry bv = gr::bevel(gear);
        const double d = bv.pitchAngle * kPi / 180.0, sd = std::sin(d), cd = std::cos(d);
        const double re = bv.coneDistance, ri = bv.innerConeDistance, m = gear.module;
        const double reach = bv.addendum + 2.0 * m;  // past the tips along the back and front cones
        // The heel's section on the back cone reaches from the tip (lowest) to the root (highest);
        // the loft runs from inside the toe to past the heel along every line from the apex.
        const double tipZ = re * cd - reach * sd, rootZ = re * cd + (bv.dedendum + m) * sd;
        const double heel = 1.05 * rootZ, toe = 0.95 * (ri / re) * tipZ;
        const double k = toe / heel;
        // A spiral bevel gear's teeth follow a logarithmic spiral (the same spiral angle all along): a
        // point at distance R from the apex is turned tan β / sin δ ln(R / Rm) about the axis.
        const double spiral = gear.helixAngle * kPi / 180.0;
        const bool curved = std::fabs(spiral) > 1e-9;
        const double meanR = bv.meanConeDistance, rate = std::tan(spiral) / sd;
        // Each point by its own distance: turned by height alone, the wheel's tips (far off its pitch
        // cone, δ large) would be a whole pitch out.
        const auto turnAt = [meanR, rate](double r, double z) {
            const double rho = std::hypot(r, z);
            return rho > 1e-9 ? rate * std::log(rho / meanR) : 0.0;
        };
        const auto lofted = [&](const core::Loop& high) {
            if (!curved) {
                core::Loop low = high;
                for (core::Point2& p : low.points) p = {p.x * k, p.y * k};
                return kernel.loft({low, high}, {at(toe), at(heel)}, true);
            }
            const int steps = 8;
            // Straight edges split, so that each piece turns with its own distance from the apex.
            core::Loop fine;
            const std::size_t n = high.points.size();
            for (std::size_t i = 0; i < n; ++i) {
                const core::LoopEdge& e = high.edges[i];
                const core::Point2 a = high.points[i], b = high.points[(i + 1) % n];
                fine.points.push_back(a);
                fine.edges.push_back(e);
                if (e.isArc || e.smooth != 0) continue;
                const int pieces = std::clamp(static_cast<int>(std::hypot(b.x - a.x, b.y - a.y) / (0.5 * m)), 1, 24);
                for (int k = 1; k < pieces; ++k) {
                    fine.points.push_back({a.x + (b.x - a.x) * k / pieces, a.y + (b.y - a.y) * k / pieces});
                    fine.edges.push_back(e);
                }
            }
            std::vector<core::Loop> sections;
            std::vector<core::SketchFrame> frames;
            for (int i = 0; i <= steps; ++i) {
                const double z = toe + (heel - toe) * i / steps, scale = z / heel;
                core::Loop loop = fine;
                // Each point turned by its own distance from the apex: the tooth's tip and root lie off
                // the pitch cone, the wheel's far off it.
                for (core::Point2& p : loop.points) {
                    const double x = p.x * scale, y = p.y * scale;
                    const double turn = turnAt(std::hypot(x, y), z), c = std::cos(turn), s = std::sin(turn);
                    p = {x * c - y * s, x * s + y * c};
                }
                for (core::LoopEdge& e : loop.edges) {
                    if (e.isArc) e.center = {e.center.x * scale, e.center.y * scale};
                }
                sections.push_back(std::move(loop));
                frames.push_back(at(z));
            }
            return kernel.loft(sections, frames, true);  // ruled: the pieces turn through the same sections
        };
        // The blank in the section's coordinates (radius, height): the front face, the front cone,
        // out past the tips, the back cone, the back face.
        const auto along = [&](double r0, double t) { return core::Point2{r0 * sd + t * cd, r0 * cd - t * sd}; };
        const double toeRatio = ri / re;
        core::Profile blank;
        const core::Point2 frontEdge = along(ri, -bv.dedendum * toeRatio), backEdge = along(re, -(bv.dedendum + m));
        blank.outer.points = {{0.0, bv.front}, frontEdge, along(ri, reach), along(re, reach), backEdge, {0.0, bv.back}};
        blank.outer.edges.assign(blank.outer.points.size(), core::LoopEdge{});
        if (core::area(blank.outer) < 0.0) std::reverse(blank.outer.points.begin(), blank.outer.points.end());
        const Shape turned = kernel.revolve({blank}, section(), {0.0, 0.0}, {0.0, 1.0}, 0.0, 2.0 * kPi);
        if (turned.isNull()) return failed("the kernel could not make the bevel blank");
        // One tooth down to the axis trimmed by the blank (quick: the cones meet one tooth), its
        // copies sewn round; where the kernel cannot, all the teeth trimmed at once.
        const Shape slice = lofted(gr::bevelToothSection(gear, heel, kFlankPoints));
        if (!slice.isNull()) {
            const Shape trimmed = kernel.common(slice, turned);
            if (!trimmed.isNull() && !curved) shape = kernel.ringOfCopies(trimmed, gear.teeth, kPi / 2.0 - kPi / gear.teeth, 0.0, 0.0);
            if (!trimmed.isNull() && curved) {
                shape = kernel.ringOfCopies(trimmed, gear.teeth, kPi / 2.0 - kPi / gear.teeth, 0.0, 0.0, turnAt);
            }
        }
        if (shape.isNull()) {
            const Shape teeth = lofted(gr::bevelSection(gear, heel, kFlankPoints));
            if (teeth.isNull()) return failed("the kernel could not make the bevel teeth");
            shape = kernel.common(teeth, turned);
        }
        if (shape.isNull()) return failed("the kernel could not trim the bevel teeth");
        if (body.frontHub > 0.0 && body.hubDiameter > 0.0) {
            const Shape hub = kernel.extrude({disc(body.hubDiameter / 2.0)}, at(bv.back), 0.0, body.frontHub);
            if (hub.isNull()) return failed("the kernel could not make the hub");
            shape = kernel.fuseTouching(shape, {hub});
        }
        std::vector<Shape> cuts;
        if (gear.bore > 0.0) {
            core::Profile p;
            p.outer = gr::shaftLoop(gear);  // counter-clockwise
            cuts.push_back(kernel.extrude({p}, at(0.0), bv.front - 1.0, bv.back + body.frontHub + 1.0));
        }
        if (body.tapDrill > 0.0) cuts.push_back(setScrewHole(kernel, gear, body, body.hubDiameter / 2.0 + 1.0));
        if (!cuts.empty()) {
            for (const Shape& c : cuts) {
                if (c.isNull()) return failed("the kernel could not make the hole");
            }
            shape = kernel.cutAll(shape, cuts);
            if (shape.isNull()) return failed("the kernel could not drill the bevel gear");
        }
        if (error != nullptr) error->clear();
        return shape;
    }

    // The teeth, without the hole (it goes through the hubs too).
    gr::Spec teeth = gear;
    teeth.bore = 0.0;
    teeth.hub = gr::Hub::None;
    teeth.web = false;
    teeth.setScrew = 0.0;
    teeth.toothChamfer = teeth.boreChamfer = teeth.hubChamfer = 0.0;
    const core::Profile toothed = gr::profile(teeth, kFlankPoints);
    if (toothed.outer.points.empty() && !toothed.outer.isCircle) return failed("the numbers make no tooth");
    if (gear.kind == gr::Kind::Internal) {
        shape = kernel.twistedExtrude({toothed}, at(body.from), width,
                                      width * std::tan(beta) / (gr::geometry(gear).reference / 2.0));
        if (shape.isNull()) return failed("the kernel could not make the gear");
        if (error != nullptr) error->clear();
        return shape;
    }
    const gr::Geometry geo = gr::geometry(gear);
    const double rp = geo.reference / 2.0, ra = geo.tip / 2.0, rf = geo.root / 2.0;
    const double low = body.from - body.backHub, high = body.to + body.frontHub;
    const double twistRate = std::tan(beta) / rp;  // radians per millimetre
    const bool helical = std::fabs(twistRate) > 1e-12;
    const double rh = body.hubDiameter / 2.0;
    const core::Loop hole = gr::shaftLoop(gear);
    const bool hasHole = hole.isCircle || !hole.points.empty();
    const bool roundHole = hole.isCircle;
    const auto teethSolid = [&](const core::Profile& p) {
        return helical ? kernel.twistedExtrude({p}, at(body.from), width, width * twistRate)
                       : kernel.extrude({p}, at(body.from), 0.0, width);
    };

    // The teeth alone, with a plain hole: one extrusion.
    const bool plain = gear.hub == gr::Hub::None && !gear.web && gear.toothChamfer <= 0.0 && gear.boreChamfer <= 0.0 &&
                       gear.setScrew <= 0.0 && (!hasHole || roundHole);
    if (plain) {
        gr::Spec holed = teeth;
        holed.bore = gear.bore;
        shape = teethSolid(gr::profile(holed, kFlankPoints));
        if (shape.isNull()) return failed("the kernel could not make the gear");
        if (error != nullptr) error->clear();
        return shape;
    }

    // Chamfered helical teeth: one tooth's slice of the whole gear, down to the axis, takes the
    // chamfer's cones and the web's recesses (a cone meets one tooth instead of all of them); the
    // copies are sewn round into the gear (a helical slice's curved sides would not glue quickly),
    // the hubs glued on, and the holes cut where they are small.
    const auto finish = [&](Shape body3d) -> Shape {
        gr::Spec hubbed = teeth;
        hubbed.bore = gear.bore;
        const core::Profile withHole = gr::profile(hubbed, kFlankPoints);
        std::vector<Shape> hubs;
        core::Profile hubSection = disc(rh);
        hubSection.holes = withHole.holes;
        if (body.frontHub > 0.0) hubs.push_back(kernel.extrude({hubSection}, at(body.to), 0.0, body.frontHub));
        if (body.backHub > 0.0) hubs.push_back(kernel.extrude({hubSection}, at(body.from), -body.backHub, 0.0));
        for (const Shape& h : hubs) {
            if (h.isNull()) return {};
        }
        if (!hubs.empty()) body3d = kernel.fuseTouching(body3d, hubs);
        if (body3d.isNull()) return {};
        std::vector<Shape> cuts;
        if (hasHole) {
            core::Profile p;
            p.outer = hole;
            cuts.push_back(kernel.extrude({p}, at(low), -1.0, high - low + 1.0));
        }
        for (int i = 0; i < body.webHoles; ++i) {
            const double a = kPi / 2.0 + 2.0 * kPi * (i + 0.5) / body.webHoles;
            const double r = body.webHoleCircle / 2.0;
            cuts.push_back(kernel.extrude({disc(body.webHoleDiameter / 2.0, r * std::cos(a), r * std::sin(a))}, at(body.from),
                                          -1.0, width + 1.0));
        }
        if (body.tapDrill > 0.0) cuts.push_back(setScrewHole(kernel, gear, body, std::max(rh, rf - gear.module)));
        const double holeIn = nearestOf(hole);
        std::vector<core::Profile> turned;
        if (gear.boreChamfer > 0.0 && hasHole) {
            turned.push_back(chamferCut(holeIn, high, gear.boreChamfer, false, true));
            turned.push_back(chamferCut(holeIn, low, gear.boreChamfer, false, false));
        }
        if (gear.hubChamfer > 0.0) {
            if (body.frontHub > 0.0) turned.push_back(chamferCut(rh, high, gear.hubChamfer, true, true));
            if (body.backHub > 0.0) turned.push_back(chamferCut(rh, low, gear.hubChamfer, true, false));
        }
        for (const core::Profile& p : turned) cuts.push_back(kernel.revolve({p}, section(), {0.0, 0.0}, {0.0, 1.0}, 0.0, 2.0 * kPi));
        for (const Shape& t : cuts) {
            if (t.isNull()) return {};
        }
        return cuts.empty() ? body3d : kernel.cutAll(body3d, cuts);
    };
    if (gear.toothChamfer > 0.0 && helical) {
        Shape slice = teethSolid(gr::toothSector(teeth, 0.0, kFlankPoints));
        std::vector<Shape> off;
        for (const bool top : {true, false}) {
            off.push_back(kernel.revolve({chamferCut(ra, top ? body.to : body.from, gear.toothChamfer, true, top)}, section(),
                                         {0.0, 0.0}, {0.0, 1.0}, 0.0, 2.0 * kPi));
        }
        if (gear.web) {
            const double recess = (width - body.webThickness) / 2.0;
            core::Profile annulus = disc(body.webOuter / 2.0);
            annulus.holes.push_back(circleLoop(body.webInner / 2.0));
            off.push_back(kernel.extrude({annulus}, at(body.to), -recess, 1.0));
            off.push_back(kernel.extrude({annulus}, at(body.from), -1.0, recess));
        }
        bool fine = !slice.isNull();
        for (const Shape& o : off) fine = fine && !o.isNull();
        if (fine) slice = kernel.cutAll(slice, off);
        const double pitch = 2.0 * kPi / gear.teeth;
        const Shape ring = slice.isNull() ? Shape() : kernel.ringOfCopies(slice, gear.teeth, kPi / 2.0 - pitch / 2.0, twistRate, body.from);
        if (!ring.isNull()) {
            shape = finish(ring);
            if (!shape.isNull()) {
                if (error != nullptr) error->clear();
                return shape;
            }
        }
        // Where the copies would not sew, the pieces below.
    }

    // A helical gear without a web or chamfered teeth: the teeth with a round hole (or none), the
    // hubs glued to its flat faces, and what goes through cut where it is small and near the axis.
    // (A lofted helix has no true cylinder for a turned core to lie against.)
    if (helical && !gear.web && gear.toothChamfer <= 0.0) {
        gr::Spec holed = teeth;
        if (roundHole) holed.bore = gear.bore;
        shape = teethSolid(gr::profile(holed, kFlankPoints));
        if (shape.isNull()) return failed("the kernel could not make the gear");
        gr::Spec hubbed = teeth;
        hubbed.bore = gear.bore;
        const core::Profile withHole = gr::profile(hubbed, kFlankPoints);
        std::vector<Shape> hubs;
        core::Profile hubSection = disc(rh);
        hubSection.holes = withHole.holes;
        if (body.frontHub > 0.0) hubs.push_back(kernel.extrude({hubSection}, at(body.to), 0.0, body.frontHub));
        if (body.backHub > 0.0) hubs.push_back(kernel.extrude({hubSection}, at(body.from), -body.backHub, 0.0));
        for (const Shape& h : hubs) {
            if (h.isNull()) return failed("the kernel could not make the hub");
        }
        if (!hubs.empty()) shape = kernel.fuseTouching(shape, hubs);
        if (shape.isNull()) return failed("the kernel could not join the hub");
        std::vector<Shape> cuts;
        if (hasHole && !roundHole) {
            core::Profile p;
            p.outer = hole;
            cuts.push_back(kernel.extrude({p}, at(low), -1.0, high - low + 1.0));
        }
        if (body.tapDrill > 0.0) cuts.push_back(setScrewHole(kernel, gear, body, std::max(rh, rf - gear.module)));
        const double holeIn = nearestOf(hole);
        std::vector<core::Profile> turned;
        if (gear.boreChamfer > 0.0 && hasHole) {
            turned.push_back(chamferCut(holeIn, high, gear.boreChamfer, false, true));
            turned.push_back(chamferCut(holeIn, low, gear.boreChamfer, false, false));
        }
        if (gear.hubChamfer > 0.0) {
            if (body.frontHub > 0.0) turned.push_back(chamferCut(rh, high, gear.hubChamfer, true, true));
            if (body.backHub > 0.0) turned.push_back(chamferCut(rh, low, gear.hubChamfer, true, false));
        }
        for (const core::Profile& p : turned) cuts.push_back(kernel.revolve({p}, section(), {0.0, 0.0}, {0.0, 1.0}, 0.0, 2.0 * kPi));
        for (const Shape& t : cuts) {
            if (t.isNull()) return failed("the kernel could not make the gear's holes");
        }
        if (!cuts.empty()) shape = kernel.cutAll(shape, cuts);
        if (shape.isNull()) return failed("the kernel could not make the gear's holes");
        if (error != nullptr) error->clear();
        return shape;
    }

    // Otherwise the gear is put together from pieces that only touch, joined in one glued union
    // (booleans on the toothed solid itself cost seconds): the rim with the teeth, and the turned
    // core inside it - the web and its recesses, the hubs, the chamfers of the hole and the hubs -
    // into which the shaft's hole, the web's holes and the set screw are cut while it is small.
    const double rimIn = gear.web ? body.webOuter / 2.0 : rf - gear.module;
    std::vector<Shape> pieces;
    if (gear.toothChamfer > 0.0 && helical) {
        // A helical rim: the cone cut off it whole (its teeth's sides are not planes that copies of
        // one tooth could be glued along).
        core::Profile rim = toothed;
        rim.holes.push_back(circleLoop(rimIn));
        Shape whole = teethSolid(rim);
        if (whole.isNull()) return failed("the kernel could not make the gear");
        std::vector<Shape> cones;
        for (const bool top : {true, false}) {
            cones.push_back(kernel.revolve({chamferCut(ra, top ? body.to : body.from, gear.toothChamfer, true, top)}, section(),
                                           {0.0, 0.0}, {0.0, 1.0}, 0.0, 2.0 * kPi));
        }
        whole = kernel.cutAll(whole, cones);
        pieces.push_back(whole);
    } else if (gear.toothChamfer > 0.0) {
        // One tooth with its tips chamfered (the cone a lathe turns before the teeth are cut),
        // copied round: the cone meets one tooth's flanks instead of all of them.
        Shape tooth = teethSolid(gr::toothSector(teeth, rimIn, kFlankPoints));
        if (tooth.isNull()) return failed("the kernel could not make the gear");
        std::vector<Shape> cones;
        for (const bool top : {true, false}) {
            cones.push_back(kernel.revolve({chamferCut(ra, top ? body.to : body.from, gear.toothChamfer, true, top)}, section(),
                                           {0.0, 0.0}, {0.0, 1.0}, 0.0, 2.0 * kPi));
        }
        for (const Shape& c : cones) {
            if (c.isNull()) return failed("the kernel could not chamfer the teeth");
        }
        tooth = kernel.cutAll(tooth, cones);
        if (tooth.isNull()) return failed("the kernel could not chamfer the teeth");
        for (int k = 0; k < gear.teeth; ++k) {
            pieces.push_back(k == 0 ? tooth : kernel.transformed(tooth, core::Transform::rotation(0.0, 0.0, 1.0, 2.0 * kPi * k / gear.teeth)));
        }
    } else {
        core::Profile rim = toothed;
        rim.holes.push_back(circleLoop(rimIn));
        pieces.push_back(teethSolid(rim));
    }
    for (const Shape& p : pieces) {
        if (p.isNull()) return failed("the kernel could not make the gear");
    }

    // The core's half section (radius, height), counter-clockwise, revolved.
    const double holeIn = hasHole ? nearestOf(hole) : 0.0;  // the hole's innermost circle: where a bore chamfer starts
    const double inner = roundHole ? holeIn : hasHole ? std::max(0.0, holeIn - 0.5) : 0.0;
    const double cb = hasHole ? gear.boreChamfer : 0.0, ch = gear.hubChamfer;
    const double recess = gear.web ? (width - body.webThickness) / 2.0 : 0.0;
    std::vector<core::Point2> half;
    const auto put = [&](double r, double z) {
        if (half.empty() || std::hypot(half.back().x - r, half.back().y - z) > 1e-9) half.push_back({r, z});
    };
    if (cb > 0.0) {
        put(inner, low + cb + (holeIn - inner));
        put(holeIn + cb, low);
    } else {
        put(inner, low);
    }
    if (body.backHub > 0.0) {
        put(rh - ch, low);
        put(rh, low + ch);
        put(rh, body.from);
    }
    if (gear.web) {
        put(body.webInner / 2.0, body.from);
        put(body.webInner / 2.0, body.from + recess);
        put(rimIn, body.from + recess);
        put(rimIn, body.to - recess);
        put(body.webInner / 2.0, body.to - recess);
        put(body.webInner / 2.0, body.to);
    } else {
        put(rimIn, body.from);
        put(rimIn, body.to);
    }
    if (body.frontHub > 0.0) {
        put(rh, body.to);
        put(rh, high - ch);
        put(rh - ch, high);
    }
    if (cb > 0.0) {
        put(holeIn + cb, high);
        put(inner, high - cb - (holeIn - inner));
    } else {
        put(inner, high);
    }
    core::Profile half2d;
    half2d.outer.points = half;
    half2d.outer.edges.assign(half.size(), core::LoopEdge{});
    if (core::area(half2d.outer) < 0.0) std::reverse(half2d.outer.points.begin(), half2d.outer.points.end());
    Shape core = kernel.revolve({half2d}, section(), {0.0, 0.0}, {0.0, 1.0}, 0.0, 2.0 * kPi);
    if (core.isNull()) return failed("the kernel could not turn the gear's core");
    std::vector<Shape> cuts;
    if (hasHole && !roundHole) {
        core::Profile p;
        p.outer = hole;
        cuts.push_back(kernel.extrude({p}, at(low), -1.0, high - low + 1.0));
    }
    for (int i = 0; i < body.webHoles; ++i) {
        const double a = kPi / 2.0 + 2.0 * kPi * (i + 0.5) / body.webHoles;
        const double r = body.webHoleCircle / 2.0;
        cuts.push_back(kernel.extrude({disc(body.webHoleDiameter / 2.0, r * std::cos(a), r * std::sin(a))}, at(body.from),
                                      -1.0, width + 1.0));
    }
    if (body.tapDrill > 0.0) cuts.push_back(setScrewHole(kernel, gear, body, std::max(rh, rimIn) + 0.5));
    for (const Shape& t : cuts) {
        if (t.isNull()) return failed("the kernel could not make the gear's holes");
    }
    if (!cuts.empty()) core = kernel.cutAll(core, cuts);
    if (core.isNull()) return failed("the kernel could not make the gear's holes");
    shape = kernel.fuseTouching(core, pieces);
    if (shape.isNull()) return failed("the kernel could not join the gear's pieces");
    if (error != nullptr) error->clear();
    return shape;
}

}  // namespace ctrl3d::geom
