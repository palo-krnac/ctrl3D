#pragma once

#include <optional>
#include "ctrl3d/core/SheetMetal.h"
#include <array>
#include <functional>
#include <cmath>
#include <cstdint>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "ctrl3d/core/Assembly.h"
#include "ctrl3d/core/Sketch.h"

namespace ctrl3d::geom {

// Triangle mesh for display. positions holds x, y, z triples.
struct Mesh {
    std::vector<float> positions;
    std::vector<std::uint32_t> indices;
    // Face id of every triangle (indices.size() / 3 entries).
    std::vector<std::uint32_t> triangleFace;
    // Colour per face id as 0xFFRRGGBB, or 0 for the default look. May be
    // shorter than the number of faces. Filled from imported STEP colours.
    std::vector<std::uint32_t> faceColor;
    // What each face is made of, for the photorealistic render: 1 + its place in
    // core::materialLibrary(), 0 not said. May be shorter than the number of faces.
    std::vector<std::uint8_t> faceMaterial;
    // One polyline (x, y, z triples) per edge of the shape; the index is the
    // edge id used by fillet and chamfer. A polyline may be empty.
    std::vector<std::vector<float>> edges;

    bool empty() const { return indices.empty(); }
    std::size_t triangleCount() const { return indices.size() / 3; }
};

// How finely curved faces are split into triangles for display.
struct MeshQuality {
    // Allowed distance between the mesh and the true surface, as a fraction
    // of the size of the shape. Smaller is smoother and slower.
    double relativeDeflection = 0.001;
    // Largest angle between neighbouring facets, in radians.
    double angle = 0.35;
};

// Opaque handle to an exact (B-rep) shape owned by the kernel.
class Shape {
public:
    Shape() = default;
    explicit Shape(std::shared_ptr<void> impl) : m_impl(std::move(impl)) {}

    bool isNull() const { return m_impl == nullptr; }
    const std::shared_ptr<void>& impl() const { return m_impl; }

private:
    std::shared_ptr<void> m_impl;
};

// Measures of a solid, used to tell whether two shapes are the same body.
struct ShapeProperties {
    double volume = 0.0;        // mm3
    double area = 0.0;          // mm2
    double center[3] = {0, 0, 0};  // centre of mass
};

// A body of sheet metal rolled out flat: its outline, holes and bend lines in
// 'frame', which lies on the face of the body the unfolding started from. The
// sheet is 'thickness' thick, below that face.
struct SheetUnfold {
    core::FlatDrawing drawing;
    core::SketchFrame frame;
    double thickness = 0.0;
    // How the piece of the sheet under the point asked about was moved to lie in the flat sheet.
    std::optional<core::Transform> marked;
};

// One edge of a body as a drawing view shows it, on the view's plane: model mm, x along the
// view's right and y along its up, with the hidden ones found. A straight edge is two points; a
// circle or an arc also has its middle, radius and angles (radians, counter-clockwise from x, 'to'
// past 'from'), with its points along it; anything else is points along it.
struct ProjectedEdge {
    enum class Kind { Visible, Smooth, Hidden, HiddenSmooth };
    Kind kind = Kind::Visible;
    std::vector<std::array<double, 2>> points;
    bool round = false;
    std::array<double, 2> centre{};
    double radius = 0.0, from = 0.0, to = 0.0;
    bool thin = false;  // a broken-out section's boundary: drawn thin
};

struct ProjectedView {
    std::vector<ProjectedEdge> edges;
    // The box round everything seen (hidden edges too): x0, y0, x1, y1.
    std::array<double, 4> box{0.0, 0.0, 0.0, 0.0};
    // Worked out from the body's mesh rather than its exact faces (big bodies).
    bool fromMesh = false;
    // Of a very large assembly the bodies too small to be seen at its scale are left out.
    bool smallLeftOut = false;
    // The axes of round faces (holes, shafts, bosses: at least half a turn of a cylinder or a
    // cone) that lie square to the eye, where they are seen from the side: from end to end on
    // the view's plane, with the largest radius along it. Coaxial faces make one axis.
    struct Axis {
        std::array<double, 2> a{}, b{};
        double radius = 0.0;
        // Whether its outline is among the edges, without and with the hidden ones (-1: not looked yet).
        mutable std::array<signed char, 2> outlined{-1, -1};
    };
    std::vector<Axis> axes;
    // What DrawingBuilder found among the edges, kept for the next time it draws the view.
    mutable std::shared_ptr<const void> looked;
};

// The single interface to the geometry kernel. Nothing outside this layer
// includes kernel headers, so the kernel can be replaced here alone.
// What goes into a STEP file of an assembly.
struct StepTree {
    struct Part {
        std::string name;
        Shape shape;
        std::uint32_t colour = 0;              // 0xFFRRGGBB; 0: none
        std::map<int, std::uint32_t> faces{};  // with a colour of their own, by tessellate()'s numbers
    };
    struct Piece {                             // one part or sub-assembly in its place
        std::string name;
        core::Transform placement;
        int part = -1, assembly = -1;          // one of them
        std::uint32_t colour = 0;              // its own here
    };
    struct Assembly {
        std::string name;
        std::vector<Piece> pieces;
    };
    std::vector<Part> parts;
    std::vector<Assembly> assemblies;          // the first is the whole

    // The assemblies in an order in which each comes after all that it is made of.
    std::vector<std::size_t> innermostFirst() const;
};

class Kernel {
public:
    virtual ~Kernel() = default;

    virtual std::string name() const = 0;
    virtual bool isExact() const = 0;

    virtual Shape makeBox(double dx, double dy, double dz) = 0;

    // Sweeps sketch profiles along the normal of the sketch plane. The solid
    // spans from 'from' to 'to' (mm, measured along the normal from the
    // sketch plane, from < to). Several profiles become one shape. Null
    // shape on failure.
    virtual Shape extrude(const std::vector<core::Profile>& profiles, const core::SketchFrame& frame,
                          double from, double to) = 0;
    // The same from 0 to 'height', the profiles turning about the plane's normal through its origin
    // as they rise, 'twist' radians in all (counter-clockwise seen from above): a helical gear.
    // Without an exact kernel only the straight case is made.
    virtual Shape twistedExtrude(const std::vector<core::Profile>& profiles, const core::SketchFrame& frame,
                                 double height, double twist) {
        return std::fabs(twist) < 1e-12 ? extrude(profiles, frame, 0.0, height) : Shape();
    }
    // Turns sketch profiles about an axis that lies in the sketch plane, from
    // angle 'from' to angle 'to' (radians, from < to, at most a full turn
    // apart). The axis passes through axisPoint along axisDirection, both in
    // sketch coordinates. Null shape on failure, for example when a profile
    // crosses the axis.
    virtual Shape revolve(const std::vector<core::Profile>& profiles,
                          const core::SketchFrame& frame, const core::Point2& axisPoint,
                          const core::Point2& axisDirection, double from, double to) = 0;
    // Sweeps sketch profiles along a path drawn in another sketch. The path
    // should start on the plane of the profiles. Null shape on failure.
    virtual Shape sweep(const std::vector<core::Profile>& profiles, const core::SketchFrame& frame,
                        const core::Path& path, const core::SketchFrame& pathFrame) = 0;
    // A solid through closed sections, each on its own plane, in order. With
    // 'ruled' the sections are joined by straight faces, else smoothly. Null
    // shape on failure or with fewer than two sections.
    virtual Shape loft(const std::vector<core::Loop>& sections,
                       const std::vector<core::SketchFrame>& frames, bool ruled) = 0;
    // A copy of the shape moved, turned or mirrored: the rows of 'placement'
    // are a rotation or a reflection, and a translation. Null on failure.
    virtual Shape transformed(const Shape& shape, const core::Transform& placement) = 0;
    // Several shapes kept side by side as one, for export. Null shapes are
    // left out; a null result when nothing is left.
    virtual Shape compound(const std::vector<Shape>& shapes) = 0;
    // Boolean union and difference (a minus b). Null shape on failure.
    virtual Shape fuse(const Shape& a, const Shape& b) = 0;
    virtual Shape cut(const Shape& a, const Shape& b) = 0;
    // What the two have in common. Null shape on failure.
    virtual Shape common(const Shape& a, const Shape& b) {
        const Shape outside = cut(a, b);
        return outside.isNull() ? Shape() : cut(a, outside);
    }
    // The same with many tools at once: 'body' minus all of them, or united
    // with all of them. One operation instead of one per tool, which is what
    // makes a pattern of a hundred holes quick. Null shape on failure.
    virtual Shape cutAll(const Shape& body, const std::vector<Shape>& tools) {
        Shape result = body;
        for (const Shape& tool : tools) {
            result = result.isNull() ? Shape{} : cut(result, tool);
        }
        return result;
    }
    // 'count' copies of a slice of something round (a gear's tooth down to the axis) turned about
    // the Z axis by 2 pi / count each, joined into one solid by sewing their faces together without
    // the slice's two side faces: those lying where the angle about Z is 'side' or 'side' + 2 pi /
    // count, turned by 'twist' radians per millimetre above 'z0' (a helical gear's slice). Quicker
    // than a union where the slice carries curved sides; null where the kernel cannot.
    // With 'turnAt' the sides turn by turnAt(r, z) radians at radius r and height z instead of
    // twist (z - z0): a spiral bevel gear's sides, lofted between turned points, lie only near
    // them, and each is told by the other side, its copy one step on.
    virtual Shape ringOfCopies(const Shape& /*slice*/, int /*count*/, double /*side*/, double /*twist*/, double /*z0*/,
                               const std::function<double(double, double)>& /*turnAt*/ = {}) {
        return {};
    }
    // A union of shapes that only touch the body (along faces lying in each other): quicker than
    // fuseAll where the kernel can glue them.
    virtual Shape fuseTouching(const Shape& body, const std::vector<Shape>& tools) { return fuseAll(body, tools); }
    virtual Shape fuseAll(const Shape& body, const std::vector<Shape>& tools) {
        Shape result = body;
        for (const Shape& tool : tools) {
            result = result.isNull() ? Shape{} : fuse(result, tool);
        }
        return result;
    }
    // Rounds or bevels edges, given by edge id (see Mesh::edges). An empty
    // list means every edge. Null shape on failure.
    virtual Shape fillet(const Shape& shape, const std::vector<int>& edges, double radius) = 0;
    virtual Shape chamfer(const Shape& shape, const std::vector<int>& edges, double distance) = 0;
    // Hollows a solid, leaving walls 'thickness' mm thick, and opens it at the
    // faces given by face id (see Mesh::triangleFace); at least one is
    // needed. The walls grow inwards from the present surface, or outwards
    // from it when 'outward'. Null shape on failure.
    virtual Shape shell(const Shape& shape, const std::vector<int>& faces, double thickness,
                        bool outward) = 0;
    // Tilts faces for moulding. 'neutral' is the id of a flat face: where it
    // meets a tilted face nothing moves, and the faces lean inwards by
    // 'angle' radians as they rise from it through the body (outwards when
    // negative). 'faces' are the ids to tilt; when empty, every flat face
    // that stands square on the neutral one. Null shape on failure.
    // A piece of flat sheet rolled round a bend, as one solid: the sheet lies between 'radius'
    // and 'radius' + 'thickness' from the line through 'centre' along 'axis'. Its outline is
    // given rolled out: each point by how far round the axis it lies from the direction 'start'
    // (radians) and how far along the axis. The first loop is the outline, counter-clockwise;
    // the others are openings in it, clockwise. Straight sides become helicoids. Null when it
    // cannot be made.
    // 'arcs', when given, says for each side of each loop (from its corner to the next) whether
    // it is round: the middle of its ellipse (how far round, how far along), its two half
    // widths (round, along) and its sense (+1 counter-clockwise, -1 clockwise, 0 a straight side).
    // A circle of the flat sheet is such an ellipse once the sheet is rolled. A sense of 2 or more
    // marks instead a run of sides (all that follow one another with the same number) that are
    // short pieces of one smooth line: they are made one side, drawn through their corners.
    // 'on', when given, says the sheet is not a piece of a tube but of what a bend or a leaning
    // wall is when it runs round an axis (a wall on a round edge):
    // - a ring (torus): the bend. 'centre' is the middle of the ring, 'major' how far from the axis
    //   the bend's own middle runs, 'radius' the bend's inner radius; a loop says how far round
    //   the axis and how far round the bend (radians from straight out of the axis, towards 'axis').
    // - a cone: a wall that leans. 'radius' is how far from the axis its first face is at 'centre',
    //   'angle' how far it leans out (radians from the axis), 'thickness' how far its other face
    //   lies from the first, square to it (positive: outwards and down); a loop says how far
    //   round the axis and how far up the slope.
    struct RolledOn {
        enum class Kind { Tube, Ring, Cone } kind = Kind::Tube;
        double major = 0.0;
        double angle = 0.0;
    };
    virtual Shape rolledSheet(const std::array<double, 3>& /*centre*/, const std::array<double, 3>& /*axis*/,
                              const std::array<double, 3>& /*start*/, double /*radius*/, double /*thickness*/,
                              const std::vector<std::vector<std::array<double, 2>>>& /*loops*/,
                              const std::vector<std::vector<std::array<double, 5>>>* /*arcs*/ = nullptr,
                              const RolledOn* /*on*/ = nullptr) {
        return {};
    }

    // Cuts a body off at a helicoid: the surface a straight edge of a flat sheet becomes when the
    // sheet is rolled round a bend it crosses at a slant. The helicoid turns about the line
    // through 'centre' along 'axis', from the direction 'start' (square to the axis) by 'turn'
    // radians, rising along the axis from 'z0' to 'z1' as it turns, and lies between 'within' and
    // 'reach' from the axis: the body must lie between those too. What lies below it along the axis
    // is taken away when 'keepAbove', else what lies above. Null when it cannot be done.
    virtual Shape cutAtHelicoid(const Shape& /*body*/, const std::array<double, 3>& /*centre*/,
                                const std::array<double, 3>& /*axis*/, const std::array<double, 3>& /*start*/,
                                double /*within*/, double /*reach*/, double /*turn*/, double /*z0*/, double /*z1*/,
                                bool /*keepAbove*/) {
        return {};
    }

    // A solid made into a cup: its flat faces lying in the plane through 'point' with the normal
    // 'normal' are opened, and a wall of 'thickness' is put outside all the others. Null when
    // it cannot be done.
    virtual Shape cupOf(const Shape& /*solid*/, const std::array<double, 3>& /*point*/,
                        const std::array<double, 3>& /*normal*/, double /*thickness*/) {
        return {};
    }

    virtual Shape draft(const Shape& shape, const std::vector<int>& faces, int neutral,
                        double angle) = 0;
    // Of a shape made of several separate solids, the one that the point
    // lies in or on. Null when there is none.
    virtual Shape pieceAt(const Shape& /*shape*/, const std::array<double, 3>& /*point*/) {
        return {};
    }
    // A shape made of several separate solids parted in two: 'with' gets the solids that one
    // of 'points' lies in or on, 'rest' the others (either may come back null). False when the
    // kernel cannot tell.
    virtual bool partAt(const Shape& /*shape*/, const std::vector<std::array<double, 3>>& /*points*/, Shape& /*with*/,
                        Shape& /*rest*/) {
        return false;
    }
    // The round faces of a hole along a line (a point on it and its unit direction): each
    // cylinder or cone round the line, from where to where along it (in mm from the point, along
    // the direction) with its radius at both ends; and whether there is no material just past
    // each end of them all (an open end: where a hole goes in or comes out).
    struct HoleStep {
        double from = 0.0, to = 0.0;
        double radiusFrom = 0.0, radiusTo = 0.0;
        bool cone = false;
    };
    struct HoleProbe {
        std::vector<HoleStep> steps;  // in order along the line
        bool openStart = false, openEnd = false;
    };
    virtual HoleProbe holeAlong(const Shape& /*shape*/, const std::array<double, 3>& /*point*/,
                                const std::array<double, 3>& /*direction*/) {
        return {};
    }
    // How many separate solids a shape is made of; 0 when the kernel cannot tell.
    virtual int solids(const Shape& /*shape*/) { return 0; }
    // The diagonal of the box around a shape, mm; 0 for a null shape.
    virtual double extent(const Shape& /*shape*/) { return 0.0; }

    // The solid a closed outline sweeps as it winds round an axis like a
    // screw thread: once round for every 'pitch' along the axis, to the
    // right. The outline is given in the half plane through the axis, as
    // (distance from the axis along 'side', height along 'axis'), where it
    // stands when the sweep starts at height 'from'; it ends at height 'to'.
    // Null when the kernel cannot do it.
    virtual Shape helix(const std::vector<core::Point2>& /*outline*/, const std::array<double, 3>& /*origin*/,
                        const std::array<double, 3>& /*axis*/, const std::array<double, 3>& /*side*/,
                        double /*pitch*/, double /*from*/, double /*to*/) {
        return {};
    }
    // Where two solids lie on each other: the edges round the places their faces share, each as
    // points with, at every one, the normal of the shared face and the way out of the shared
    // place along it (square to the edge). Edges round an opening in such a place count too.
    struct ContactEdge {
        std::vector<std::array<double, 3>> points, normals, outs;
        double length = 0.0;
    };
    virtual std::vector<ContactEdge> contactEdges(const Shape& /*a*/, const Shape& /*b*/) { return {}; }
    // Volume in cubic millimetres; 0 for a null shape.
    // Unfolds a body that is one sheet of even thickness, bent along straight
    // lines with a radius (an imported part, say): finds its largest flat
    // face, follows the bends from it and lays every flat face beside it.
    // 'kFactor' places the neutral layer. Nothing, with 'reason', when the
    // body is not such a sheet. With 'flatToo' a plate without any bend is
    // taken as it lies (its largest face, with everything cut through it).
    // 'markAt' (a point of a flat face of the sheet and the normal out of it there) asks how
    // that piece of the sheet was moved: 'marked' of the answer says.
    virtual std::optional<SheetUnfold> unfoldSheet(const Shape& /*shape*/, double /*kFactor*/, std::string& reason,
                                                   bool /*flatToo*/ = false,
                                                   const std::array<std::array<double, 3>, 2>* /*markAt*/ = nullptr) {
        reason = "unfolding a body needs the exact geometry kernel";
        return std::nullopt;
    }

    // The edges of a body seen from 'eye' (towards the viewer) with 'right' to the right, with
    // the hidden ones found: hidden and smooth edges only when asked for. 'tolerance' is how far
    // a curve drawn as points may stray from it (model mm). Bodies of more than 'meshAbove'
    // faces are worked out from their mesh, which is quicker.
    virtual ProjectedView projectEdges(const Shape& /*shape*/, const std::array<double, 3>& /*eye*/,
                                       const std::array<double, 3>& /*right*/, bool /*hidden*/, bool /*smooth*/,
                                       double /*tolerance*/, int /*meshAbove*/ = 4000) {
        return {};
    }

    // A body cut by a plane through 'point' square to 'eye' (which points towards the viewer):
    // what lies behind the plane, and the faces the cut makes, as closed polylines in the plane
    // seen with 'right' to the right (x = p·right, y = p·up), for each solid of the body apart.
    struct SectionCut {
        Shape rest;
        std::vector<std::vector<std::vector<std::array<double, 2>>>> faces;  // per solid: its loops
        // Edges the cut made where it split the body (an aligned section's two halves), flat as
        // the section sees them: not drawn.
        std::vector<std::vector<std::array<double, 2>>> seams;
        // A broken-out cut's: how far along the eye its bottom lies.
        double level = 0.0;
    };
    virtual std::optional<SectionCut> sectionCut(const Shape& /*shape*/, const std::array<double, 3>& /*point*/,
                                                 const std::array<double, 3>& /*eye*/,
                                                 const std::array<double, 3>& /*right*/, double /*tolerance*/) {
        return std::nullopt;
    }

    // The faces a plane makes through a body, in the coordinates of 'frame': lines and arcs as
    // they are, other curves by short lines. Empty when the plane misses the body.
    virtual std::vector<core::Profile> crossSection(const Shape& /*shape*/, const core::SketchFrame& /*frame*/) { return {}; }

    // A broken-out section: what lies inside 'outline' (a closed polygon in the view's plane,
    // x along 'right', y along eye × right) from the shape's front down to 'depth' behind it is
    // taken away; the faces cut at that depth (per solid) and the rest.
    virtual std::optional<SectionCut> brokenOutCut(const Shape& /*shape*/, const std::vector<std::array<double, 2>>& /*outline*/,
                                                   double /*depth*/, const std::array<double, 3>& /*eye*/,
                                                   const std::array<double, 3>& /*right*/, double /*tolerance*/) {
        return std::nullopt;
    }

    // The same along a stepped line: 'path' its corners on a plane square to 'depth' (the parent
    // view's eye), the stretches running the way the first one does cut, the ones across them step;
    // what lies on the viewer's side ('eye') of the whole line comes off. Two points: sectionCut.
    virtual std::optional<SectionCut> sectionCutPath(const Shape& shape, const std::vector<std::array<double, 3>>& path,
                                                     const std::array<double, 3>& /*depth*/,
                                                     const std::array<double, 3>& eye,
                                                     const std::array<double, 3>& right, double tolerance) {
        if (path.empty()) {
            return std::nullopt;
        }
        return sectionCut(shape, path.front(), eye, right, tolerance);
    }
    // An aligned section (ISO 128-40): the line runs from 'first' to the axis at 'centre' and on
    // to 'second' at an angle. What lies beyond each leg (on the side 'eye' looks away from, for
    // the first leg; the second's turned with it) is kept, the part of the second leg turned about
    // the axis (along 'depth', the parent's eye) into line with the first.
    virtual std::optional<SectionCut> sectionCutAligned(const Shape& shape, const std::array<double, 3>& first,
                                                        const std::array<double, 3>& /*centre*/,
                                                        const std::array<double, 3>& /*second*/,
                                                        const std::array<double, 3>& /*depth*/,
                                                        const std::array<double, 3>& eye,
                                                        const std::array<double, 3>& right, double tolerance) {
        return sectionCut(shape, first, eye, right, tolerance);
    }

    virtual double volume(const Shape& shape) = 0;
    // The box round a shape: x0, y0, z0, x1, y1, z1; nothing for an empty one or without a kernel.
    virtual std::optional<std::array<double, 6>> boundingBox(const Shape& /*shape*/) { return std::nullopt; }
    virtual ShapeProperties properties(const Shape& shape) = 0;
    // The deflection follows the size of the shape, which keeps large
    // imported assemblies light.
    virtual Mesh tessellate(const Shape& shape, const MeshQuality& quality = {}) = 0;
    virtual bool exportStep(const Shape& shape, const std::string& path) = 0;
    // The same with colours (0xFFRRGGBB): 'body' for the whole part (0: none), and faces with a
    // colour of their own, by the number tessellate() gives them. A kernel that cannot write
    // colours writes the shape without them.
    virtual bool exportStep(const Shape& shape, const std::string& path, std::uint32_t /*body*/,
                            const std::map<int, std::uint32_t>& /*faces*/) {
        return exportStep(shape, path);
    }
    // An assembly with its structure: every part once, placed wherever it stands, sub-assemblies as
    // such, all with their names and colours. False when it cannot be written so.
    virtual bool exportStep(const StepTree& /*tree*/, const std::string& /*path*/) { return false; }
    // Reads a STEP file (UTF-8 path). Null shape when it cannot be read.
    virtual Shape importStep(const std::string& path) = 0;
    // The same with its structure: parts, sub-assemblies, names, places and colours. A file of one part is an assembly of that one. False
    // when it cannot be read so.
    virtual bool importStep(const std::string& /*path*/, StepTree& /*tree*/) { return false; }
    // Reads a B-rep file (.brep, .brp), the kernel's own exchange format;
    // FreeCAD stores its shapes this way. A null shape on failure.
    virtual Shape importBrep(const std::string& path) = 0;
    virtual bool exportBrep(const Shape& shape, const std::string& path) = 0;
};

std::unique_ptr<Kernel> createKernel();

}  // namespace ctrl3d::geom
