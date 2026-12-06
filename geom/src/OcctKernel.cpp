// Open CASCADE implementation of the geometry interface.
// This is the only file in the project that includes OCCT headers.

#include "ctrl3d/geom/Kernel.h"

#include <BRepAdaptor_Curve.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepBndLib.hxx>
#include <BRepClass3d_SolidClassifier.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <gp_Trsf.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepOffsetAPI_DraftAngle.hxx>
#include <BRepOffsetAPI_ThruSections.hxx>
#include <BRepOffsetAPI_MakePipe.hxx>
#include <BRepOffsetAPI_MakePipeShell.hxx>
#include <BRepLib.hxx>
#include <Geom_CylindricalSurface.hxx>
#include <Geom2d_Line.hxx>
#include <gp_Pnt2d.hxx>
#include <gp_Dir2d.hxx>
#include <TopTools_ListOfShape.hxx>
#include <BRepOffsetAPI_MakeThickSolid.hxx>
#include <gp_Ax1.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepPrimAPI_MakeRevol.hxx>
#include <BRepTools.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepFilletAPI_MakeChamfer.hxx>
#include <BRepFilletAPI_MakeFillet.hxx>
#include <BRepGProp.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <GCPnts_TangentialDeflection.hxx>
#include <GC_MakeArcOfCircle.hxx>
#include <Geom_TrimmedCurve.hxx>
#include <GProp_GProps.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <Bnd_Box.hxx>
#include <IFSelect_ReturnStatus.hxx>
#include <NCollection_DataMap.hxx>
#include <Poly_Triangulation.hxx>
#include <STEPControl_Reader.hxx>
#include <STEPControl_Writer.hxx>
#include <Standard_Failure.hxx>
#include <Standard_Version.hxx>
#include <TopAbs_Orientation.hxx>
#include <TopAbs_ShapeEnum.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopLoc_Location.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopTools_ShapeMapHasher.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Shape.hxx>
#include <TopoDS_Vertex.hxx>
#include <TopoDS_Wire.hxx>
#include <gp_Ax2.hxx>
#include <gp_Ax3.hxx>
#include <gp_Circ.hxx>
#include <gp_Dir.hxx>
#include <gp_Pln.hxx>
#include <gp_Vec.hxx>
#include <gp_Pnt.hxx>

#ifdef CTRL3D_HAVE_XCAF
#include <Quantity_Color.hxx>
#include <STEPCAFControl_Reader.hxx>
#include <TDF_Label.hxx>
#include <TDF_LabelSequence.hxx>
#include <TDocStd_Document.hxx>
#include <XCAFApp_Application.hxx>
#include <XCAFDoc_ColorTool.hxx>
#include <XCAFDoc_ColorType.hxx>
#include <XCAFDoc_DocumentTool.hxx>
#include <XCAFDoc_ShapeTool.hxx>
#endif

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>
#include <map>
#include <memory>
#include <utility>

namespace ctrl3d::geom {
namespace {

// Colours of faces, keyed by the face (with its location).
using ColorMap = NCollection_DataMap<TopoDS_Shape, std::uint32_t, TopTools_ShapeMapHasher>;

// What a geom::Shape holds: the B-rep and, for imported models, face colours.
struct OcctShape {
    TopoDS_Shape shape;
    std::shared_ptr<const ColorMap> colors;
};

const TopoDS_Shape& unwrap(const Shape& shape) {
    return std::static_pointer_cast<OcctShape>(shape.impl())->shape;
}

std::shared_ptr<const ColorMap> colorsOf(const Shape& shape) {
    return shape.isNull() ? nullptr : std::static_pointer_cast<OcctShape>(shape.impl())->colors;
}

// Faces that a modelling operation leaves untouched keep their colour, so
// the result carries the colour map of the shape it was made from.
Shape wrap(const TopoDS_Shape& shape, std::shared_ptr<const ColorMap> colors = nullptr) {
    auto holder = std::make_shared<OcctShape>();
    holder->shape = shape;
    holder->colors = std::move(colors);
    return Shape(holder);
}

// Axes of a sketch plane in model space; see core::SketchPlane.
struct Frame {
    gp_Dir x;
    gp_Dir y;
    gp_Dir normal;
    gp_Pnt origin;
    double offset = 0.0;  // height of the working plane above the sketch plane

    gp_Pnt point(const core::Point2& p) const {
        return gp_Pnt(origin.X() + p.x * x.X() + p.y * y.X() + offset * normal.X(),
                      origin.Y() + p.x * x.Y() + p.y * y.Y() + offset * normal.Y(),
                      origin.Z() + p.x * x.Z() + p.y * y.Z() + offset * normal.Z());
    }
};

Frame frameOf(const core::SketchFrame& frame) {
    return {gp_Dir(frame.x[0], frame.x[1], frame.x[2]), gp_Dir(frame.y[0], frame.y[1], frame.y[2]),
            gp_Dir(frame.normal[0], frame.normal[1], frame.normal[2]),
            gp_Pnt(frame.origin[0], frame.origin[1], frame.origin[2]), 0.0};
}

// Wire of a loop. Polygons keep the order of their points; a circle runs
// counter-clockwise about the plane normal.
TopoDS_Wire wireOf(const core::Loop& loop, const Frame& frame) {
    if (loop.isCircle) {
        const gp_Ax2 axis(frame.point(loop.center), frame.normal, frame.x);
        const TopoDS_Edge edge = BRepBuilderAPI_MakeEdge(gp_Circ(axis, loop.radius));
        return BRepBuilderAPI_MakeWire(edge);
    }
    if (loop.edges.empty()) {
        BRepBuilderAPI_MakePolygon polygon;
        for (const core::Point2& p : loop.points) {
            polygon.Add(frame.point(p));
        }
        polygon.Close();
        return polygon.Wire();
    }
    // Lines and arcs, edge by edge in the order of the points. Neighbouring
    // edges share a vertex, and an arc is laid through its two end points and
    // a middle point, so the wire closes even when solved coordinates are off
    // the ideal circle by a rounding error.
    const std::size_t count = loop.points.size();
    std::vector<TopoDS_Vertex> vertices;
    vertices.reserve(count);
    for (const core::Point2& p : loop.points) {
        vertices.push_back(BRepBuilderAPI_MakeVertex(frame.point(p)).Vertex());
    }
    BRepBuilderAPI_MakeWire wire;
    for (std::size_t i = 0; i < count; ++i) {
        const std::size_t next = (i + 1) % count;
        const core::Point2& p = loop.points[i];
        const core::Point2& q = loop.points[next];
        const core::LoopEdge& edge = loop.edges[i];
        if (!edge.isArc) {
            BRepBuilderAPI_MakeEdge line(vertices[i], vertices[next]);
            if (!line.IsDone()) {
                return TopoDS_Wire();
            }
            wire.Add(line.Edge());
            continue;
        }
        const double pi = 3.14159265358979323846;
        const double radius = (std::hypot(p.x - edge.center.x, p.y - edge.center.y) +
                               std::hypot(q.x - edge.center.x, q.y - edge.center.y)) / 2.0;
        const double start = std::atan2(p.y - edge.center.y, p.x - edge.center.x);
        double sweep = std::atan2(q.y - edge.center.y, q.x - edge.center.x) - start;
        if (edge.counterClockwise) {
            while (sweep <= 0.0) sweep += 2.0 * pi;
        } else {
            while (sweep >= 0.0) sweep -= 2.0 * pi;
        }
        const core::Point2 middle{edge.center.x + radius * std::cos(start + sweep / 2.0),
                                  edge.center.y + radius * std::sin(start + sweep / 2.0)};
        GC_MakeArcOfCircle arc(frame.point(p), frame.point(middle), frame.point(q));
        if (!arc.IsDone()) {
            return TopoDS_Wire();
        }
        BRepBuilderAPI_MakeEdge piece(arc.Value(), vertices[i], vertices[next]);
        if (!piece.IsDone()) {
            return TopoDS_Wire();
        }
        wire.Add(piece.Edge());
    }
    return wire.IsDone() ? wire.Wire() : TopoDS_Wire();
}

#ifdef CTRL3D_HAVE_XCAF

// 0xFFRRGGBB from an OCCT colour, which stores linear RGB.
std::uint32_t toArgb(const Quantity_Color& color) {
    const auto channel = [](double linear) {
        const double srgb = std::pow(std::clamp(linear, 0.0, 1.0), 1.0 / 2.2);
        return static_cast<std::uint32_t>(std::lround(srgb * 255.0));
    };
    return 0xFF000000u | (channel(color.Red()) << 16) | (channel(color.Green()) << 8) |
           channel(color.Blue());
}

bool colorOf(const Handle(XCAFDoc_ColorTool)& tool, const TDF_Label& label, Quantity_Color& color) {
    return tool->GetColor(label, XCAFDoc_ColorSurf, color) ||
           tool->GetColor(label, XCAFDoc_ColorGen, color);
}

void paintFaces(const TopoDS_Shape& shape, std::uint32_t color, bool replace, ColorMap& colors) {
    for (TopExp_Explorer it(shape, TopAbs_FACE); it.More(); it.Next()) {
        if (replace || !colors.IsBound(it.Current())) {
            colors.Bind(it.Current(), color);
        }
    }
}

// Walks the assembly tree and records the colour of every face. A colour set
// on an instance or an assembly applies to everything below that has none of
// its own; colours set on single faces win.
void collectColors(const Handle(XCAFDoc_ShapeTool)& shapes, const Handle(XCAFDoc_ColorTool)& tool,
                   const TDF_Label& label, const TopLoc_Location& location, bool inherited,
                   std::uint32_t inheritedColor, ColorMap& colors) {
    (void)shapes;  // the tree is walked through the tool's static functions
    Quantity_Color own;
    if (colorOf(tool, label, own)) {
        inherited = true;
        inheritedColor = toArgb(own);
    }

    if (XCAFDoc_ShapeTool::IsReference(label)) {
        TDF_Label referred;
        if (XCAFDoc_ShapeTool::GetReferredShape(label, referred)) {
            collectColors(shapes, tool, referred, location * XCAFDoc_ShapeTool::GetLocation(label),
                          inherited, inheritedColor, colors);
        }
        return;
    }
    if (XCAFDoc_ShapeTool::IsAssembly(label)) {
        TDF_LabelSequence components;
        XCAFDoc_ShapeTool::GetComponents(label, components);
        for (int i = 1; i <= components.Length(); ++i) {
            collectColors(shapes, tool, components.Value(i), location, inherited, inheritedColor,
                          colors);
        }
        return;
    }

    // A part: colours of its faces and sub-shapes first, then its own.
    TDF_LabelSequence parts;
    XCAFDoc_ShapeTool::GetSubShapes(label, parts);
    for (int i = 1; i <= parts.Length(); ++i) {
        Quantity_Color partColor;
        if (colorOf(tool, parts.Value(i), partColor)) {
            const TopoDS_Shape part = XCAFDoc_ShapeTool::GetShape(parts.Value(i)).Moved(location);
            paintFaces(part, toArgb(partColor), true, colors);
        }
    }
    if (inherited) {
        paintFaces(XCAFDoc_ShapeTool::GetShape(label).Moved(location), inheritedColor, false, colors);
    }
}

// Reads a STEP file with its colours through the XDE document layer.
Shape readStep(const std::string& path) {
    Handle(TDocStd_Document) document;
    XCAFApp_Application::GetApplication()->NewDocument("MDTV-XCAF", document);

    STEPCAFControl_Reader reader;
    reader.SetColorMode(Standard_True);
    reader.SetNameMode(Standard_False);
    if (reader.ReadFile(path.c_str()) != IFSelect_RetDone || !reader.Transfer(document)) {
        return {};
    }

    const Handle(XCAFDoc_ShapeTool) shapes = XCAFDoc_DocumentTool::ShapeTool(document->Main());
    const Handle(XCAFDoc_ColorTool) tool = XCAFDoc_DocumentTool::ColorTool(document->Main());
    TDF_LabelSequence roots;
    shapes->GetFreeShapes(roots);
    if (roots.IsEmpty()) {
        return {};
    }

    TopoDS_Shape result;
    if (roots.Length() == 1) {
        result = XCAFDoc_ShapeTool::GetShape(roots.Value(1));
    } else {
        BRep_Builder builder;
        TopoDS_Compound compound;
        builder.MakeCompound(compound);
        for (int i = 1; i <= roots.Length(); ++i) {
            builder.Add(compound, XCAFDoc_ShapeTool::GetShape(roots.Value(i)));
        }
        result = compound;
    }
    if (result.IsNull()) {
        return {};
    }

    auto colors = std::make_shared<ColorMap>();
    for (int i = 1; i <= roots.Length(); ++i) {
        collectColors(shapes, tool, roots.Value(i), TopLoc_Location(), false, 0, *colors);
    }
    return wrap(result, colors->IsEmpty() ? nullptr : colors);
}

#else

// Built without the XDE libraries: geometry only, no colours.
Shape readStep(const std::string& path) {
    STEPControl_Reader reader;
    if (reader.ReadFile(path.c_str()) != IFSelect_RetDone) {
        return {};
    }
    reader.TransferRoots();
    const TopoDS_Shape result = reader.OneShape();
    return result.IsNull() ? Shape() : wrap(result);
}

#endif

// The flat faces of sketch profiles on the plane of 'frame', holes cut out.
bool facesOf(const std::vector<core::Profile>& profiles, const Frame& frame,
             std::vector<TopoDS_Face>& faces) {
    const gp_Pln surface(gp_Ax3(frame.point({0.0, 0.0}), frame.normal, frame.x));
    for (const core::Profile& profile : profiles) {
        const TopoDS_Wire outer = wireOf(profile.outer, frame);
        if (outer.IsNull()) {
            return false;
        }
        BRepBuilderAPI_MakeFace face(surface, outer, Standard_True);
        for (const core::Loop& hole : profile.holes) {
            TopoDS_Wire wire = wireOf(hole, frame);
            if (wire.IsNull()) {
                return false;
            }
            if (hole.isCircle) {
                wire.Reverse();  // holes run clockwise
            }
            face.Add(wire);
        }
        if (!face.IsDone()) {
            return false;
        }
        faces.push_back(face.Face());
    }
    return true;
}

// Adds 'piece' to 'whole' by a boolean union; the first piece is taken as is.
bool unite(TopoDS_Shape& whole, const TopoDS_Shape& piece) {
    if (whole.IsNull()) {
        whole = piece;
        return true;
    }
    BRepAlgoAPI_Fuse fuser(whole, piece);
    if (!fuser.IsDone()) {
        return false;
    }
    whole = fuser.Shape();
    return true;
}

class OcctKernel final : public Kernel {
    // Shared body of fillet and chamfer.
    template <typename Maker>
    static bool addEdges(Maker& maker, const TopoDS_Shape& occ, const std::vector<int>& ids,
                         double size) {
        TopTools_IndexedMapOfShape edges;
        TopExp::MapShapes(occ, TopAbs_EDGE, edges);
        int added = 0;
        const auto add = [&](int index) {
            if (index < 1 || index > edges.Extent()) {
                return;
            }
            const TopoDS_Edge& edge = TopoDS::Edge(edges(index));
            if (!BRep_Tool::Degenerated(edge)) {
                maker.Add(size, edge);
                ++added;
            }
        };
        if (ids.empty()) {
            for (int index = 1; index <= edges.Extent(); ++index) {
                add(index);
            }
        } else {
            for (const int id : ids) {
                add(id + 1);
            }
        }
        return added > 0;
    }

    static Shape blend(const Shape& shape, const std::vector<int>& ids, double size, bool bevel) {
        if (shape.isNull() || size <= 0.0) {
            return {};
        }
        try {
            const TopoDS_Shape& occ = unwrap(shape);
            if (bevel) {
                BRepFilletAPI_MakeChamfer maker(occ);
                if (!addEdges(maker, occ, ids, size)) {
                    return {};
                }
                maker.Build();
                return maker.IsDone() ? wrap(maker.Shape(), colorsOf(shape)) : Shape();
            }
            BRepFilletAPI_MakeFillet maker(occ);
            if (!addEdges(maker, occ, ids, size)) {
                return {};
            }
            maker.Build();
            return maker.IsDone() ? wrap(maker.Shape(), colorsOf(shape)) : Shape();
        } catch (const Standard_Failure&) {
            return {};
        }
    }

public:
    std::string name() const override {
        return std::string("Open CASCADE ") + OCC_VERSION_COMPLETE;
    }
    bool isExact() const override { return true; }

    Shape makeBox(double dx, double dy, double dz) override {
        if (dx <= 0.0 || dy <= 0.0 || dz <= 0.0) {
            return {};
        }
        try {
            BRepPrimAPI_MakeBox maker(dx, dy, dz);
            return wrap(maker.Shape());
        } catch (const Standard_Failure&) {
            return {};
        }
    }

    Shape extrude(const std::vector<core::Profile>& profiles, const core::SketchFrame& plane,
                  double from, double to) override {
        const double depth = to - from;
        if (profiles.empty() || depth <= 0.0) {
            return {};
        }
        try {
            Frame frame = frameOf(plane);
            frame.offset = from;
            const gp_Vec direction(frame.normal.X() * depth, frame.normal.Y() * depth,
                                   frame.normal.Z() * depth);
            std::vector<TopoDS_Face> faces;
            if (!facesOf(profiles, frame, faces)) {
                return {};
            }
            TopoDS_Shape result;
            for (const TopoDS_Face& face : faces) {
                if (!unite(result, BRepPrimAPI_MakePrism(face, direction).Shape())) {
                    return {};
                }
            }
            return wrap(result);
        } catch (const Standard_Failure&) {
            return {};
        }
    }

    Shape revolve(const std::vector<core::Profile>& profiles, const core::SketchFrame& plane,
                  const core::Point2& axisPoint, const core::Point2& axisDirection, double from,
                  double to) override {
        const double sweep = to - from;
        const double fullTurn = 2.0 * 3.14159265358979323846;
        if (profiles.empty() || sweep <= 0.0 || sweep > fullTurn + 1e-9 ||
            std::hypot(axisDirection.x, axisDirection.y) < 1e-12) {
            return {};
        }
        try {
            const Frame frame = frameOf(plane);
            const gp_Pnt origin = frame.point(axisPoint);
            const gp_Pnt along = frame.point({axisPoint.x + axisDirection.x, axisPoint.y + axisDirection.y});
            const gp_Ax1 axis(origin, gp_Dir(gp_Vec(origin, along)));
            std::vector<TopoDS_Face> faces;
            if (!facesOf(profiles, frame, faces)) {
                return {};
            }
            TopoDS_Shape result;
            for (const TopoDS_Face& face : faces) {
                TopoDS_Shape start = face;
                if (std::abs(from) > 1e-12) {
                    gp_Trsf turn;
                    turn.SetRotation(axis, from);
                    start = BRepBuilderAPI_Transform(face, turn, Standard_True).Shape();
                }
                BRepPrimAPI_MakeRevol turned = sweep >= fullTurn - 1e-9
                                                   ? BRepPrimAPI_MakeRevol(start, axis)
                                                   : BRepPrimAPI_MakeRevol(start, axis, sweep);
                if (!turned.IsDone() || !unite(result, turned.Shape())) {
                    return {};
                }
            }
            return wrap(result);
        } catch (const Standard_Failure&) {
            return {};
        }
    }

    Shape helix(const std::vector<core::Point2>& outline, const std::array<double, 3>& origin,
                const std::array<double, 3>& axis, const std::array<double, 3>& side, double pitch,
                double from, double to) override {
        if (outline.size() < 3 || pitch <= 0.0 || to <= from) {
            return {};
        }
        try {
            const gp_Dir up(axis[0], axis[1], axis[2]);
            const gp_Dir out(side[0], side[1], side[2]);
            const gp_Pnt start(origin[0] + axis[0] * from, origin[1] + axis[1] * from,
                               origin[2] + axis[2] * from);
            // The spine: a straight line on the unrolled wall of a cylinder is
            // a helix on the cylinder.
            double reach = 0.0;
            for (const core::Point2& p : outline) {
                reach += p.x / static_cast<double>(outline.size());
            }
            if (reach <= 0.0) {
                return {};
            }
            const double pi = 3.14159265358979323846;
            const Handle(Geom_CylindricalSurface) wall = new Geom_CylindricalSurface(gp_Ax3(start, up, out), reach);
            const Handle(Geom2d_Line) line = new Geom2d_Line(gp_Pnt2d(0.0, 0.0), gp_Dir2d(2.0 * pi, pitch));
            const double turns = (to - from) / pitch;
            // One edge for every half turn: a long helix in one piece is too
            // roughly approximated for the cuts that follow.
            const double perTurn = std::hypot(2.0 * pi, pitch);
            const int pieces = std::max(1, static_cast<int>(std::ceil(turns * 2.0 - 1e-9)));
            BRepBuilderAPI_MakeWire wire;
            for (int i = 0; i < pieces; ++i) {
                const double a = turns * perTurn * i / pieces;
                const double b = turns * perTurn * (i + 1) / pieces;
                BRepBuilderAPI_MakeEdge edge(line, wall, a, b);
                if (!edge.IsDone()) {
                    return {};
                }
                TopoDS_Edge helixEdge = edge.Edge();
                BRepLib::BuildCurves3d(helixEdge);
                wire.Add(helixEdge);
            }
            if (!wire.IsDone()) {
                return {};
            }
            const TopoDS_Wire spine = wire.Wire();

            BRepBuilderAPI_MakePolygon polygon;
            for (const core::Point2& p : outline) {
                polygon.Add(gp_Pnt(start.X() + side[0] * p.x + axis[0] * p.y, start.Y() + side[1] * p.x + axis[1] * p.y,
                                   start.Z() + side[2] * p.x + axis[2] * p.y));
            }
            polygon.Close();
            if (!polygon.IsDone()) {
                return {};
            }
            // The outline keeps its lean to the axis all the way round.
            BRepOffsetAPI_MakePipeShell pipe(spine);
            pipe.SetMode(up);
            pipe.Add(polygon.Wire());
            pipe.Build();
            if (!pipe.IsDone() || !pipe.MakeSolid()) {
                return {};
            }
            // Whichever way round the outline was given, the solid must
            // have its material inside.
            TopoDS_Shape made = pipe.Shape();
            GProp_GProps measure;
            BRepGProp::VolumeProperties(made, measure);
            if (measure.Mass() < 0.0) {
                made.Reverse();
            }
            return wrap(made);
        } catch (const Standard_Failure&) {
            return {};
        }
    }

    Shape sweep(const std::vector<core::Profile>& profiles, const core::SketchFrame& plane,
                const core::Path& path, const core::SketchFrame& pathPlane) override {
        if (profiles.empty() || path.points.size() < 2 || path.edges.size() + 1 != path.points.size()) {
            return {};
        }
        try {
            // The spine: the edges of the path, sharing their vertices.
            const Frame pathFrame = frameOf(pathPlane);
            std::vector<TopoDS_Vertex> vertices;
            const std::size_t count = path.closed ? path.points.size() - 1 : path.points.size();
            for (std::size_t i = 0; i < count; ++i) {
                vertices.push_back(BRepBuilderAPI_MakeVertex(pathFrame.point(path.points[i])).Vertex());
            }
            BRepBuilderAPI_MakeWire spine;
            for (std::size_t i = 0; i < path.edges.size(); ++i) {
                const std::size_t next = path.closed && i + 1 == path.edges.size() ? 0 : i + 1;
                const core::Point2& p = path.points[i];
                const core::Point2& q = path.points[i + 1];
                const core::LoopEdge& edge = path.edges[i];
                if (!edge.isArc) {
                    BRepBuilderAPI_MakeEdge line(vertices[i], vertices[next]);
                    if (!line.IsDone()) {
                        return {};
                    }
                    spine.Add(line.Edge());
                    continue;
                }
                const double pi = 3.14159265358979323846;
                const double radius = (std::hypot(p.x - edge.center.x, p.y - edge.center.y) +
                                       std::hypot(q.x - edge.center.x, q.y - edge.center.y)) / 2.0;
                const double start = std::atan2(p.y - edge.center.y, p.x - edge.center.x);
                double turn = std::atan2(q.y - edge.center.y, q.x - edge.center.x) - start;
                if (edge.counterClockwise) {
                    while (turn <= 0.0) turn += 2.0 * pi;
                } else {
                    while (turn >= 0.0) turn -= 2.0 * pi;
                }
                const core::Point2 middle{edge.center.x + radius * std::cos(start + turn / 2.0),
                                          edge.center.y + radius * std::sin(start + turn / 2.0)};
                GC_MakeArcOfCircle arc(pathFrame.point(p), pathFrame.point(middle), pathFrame.point(q));
                if (!arc.IsDone()) {
                    return {};
                }
                BRepBuilderAPI_MakeEdge piece(arc.Value(), vertices[i], vertices[next]);
                if (!piece.IsDone()) {
                    return {};
                }
                spine.Add(piece.Edge());
            }
            if (!spine.IsDone()) {
                return {};
            }
            std::vector<TopoDS_Face> faces;
            if (!facesOf(profiles, frameOf(plane), faces)) {
                return {};
            }
            TopoDS_Shape result;
            for (const TopoDS_Face& face : faces) {
                BRepOffsetAPI_MakePipe pipe(spine.Wire(), face);
                pipe.Build();
                if (!pipe.IsDone() || !unite(result, pipe.Shape())) {
                    return {};
                }
            }
            return wrap(result);
        } catch (const Standard_Failure&) {
            return {};
        }
    }

    Shape loft(const std::vector<core::Loop>& sections, const std::vector<core::SketchFrame>& frames,
               bool ruled) override {
        if (sections.size() < 2 || sections.size() != frames.size()) {
            return {};
        }
        try {
            BRepOffsetAPI_ThruSections maker(Standard_True, ruled ? Standard_True : Standard_False);
            for (std::size_t i = 0; i < sections.size(); ++i) {
                const TopoDS_Wire wire = wireOf(sections[i], frameOf(frames[i]));
                if (wire.IsNull()) {
                    return {};
                }
                maker.AddWire(wire);
            }
            maker.Build();
            if (!maker.IsDone() || maker.Shape().IsNull()) {
                return {};
            }
            return wrap(maker.Shape());
        } catch (const Standard_Failure&) {
            return {};
        }
    }

    Shape transformed(const Shape& shape, const core::Transform& placement) override {
        if (shape.isNull()) {
            return {};
        }
        try {
            const std::array<double, 12>& m = placement.m;
            gp_Trsf trsf;
            // A reflection comes out as a turn with scale -1, which the
            // transform below handles like any mirror.
            trsf.SetValues(m[0], m[1], m[2], m[3], m[4], m[5], m[6], m[7], m[8], m[9], m[10], m[11]);
            BRepBuilderAPI_Transform mover(unwrap(shape), trsf, Standard_True);
            if (!mover.IsDone()) {
                return {};
            }
            return wrap(mover.Shape(), colorsOf(shape));
        } catch (const Standard_Failure&) {
            return {};
        }
    }

    Shape compound(const std::vector<Shape>& shapes) override {
        try {
            BRep_Builder builder;
            TopoDS_Compound result;
            builder.MakeCompound(result);
            bool any = false;
            for (const Shape& shape : shapes) {
                if (!shape.isNull()) {
                    builder.Add(result, unwrap(shape));
                    any = true;
                }
            }
            return any ? wrap(result) : Shape();
        } catch (const Standard_Failure&) {
            return {};
        }
    }

    Shape fuse(const Shape& a, const Shape& b) override {
        if (a.isNull() || b.isNull()) {
            return {};
        }
        try {
            BRepAlgoAPI_Fuse fuser(unwrap(a), unwrap(b));
            if (!fuser.IsDone()) {
                return {};
            }
            return wrap(fuser.Shape(), colorsOf(a) ? colorsOf(a) : colorsOf(b));
        } catch (const Standard_Failure&) {
            return {};
        }
    }

    Shape cut(const Shape& a, const Shape& b) override {
        if (a.isNull() || b.isNull()) {
            return {};
        }
        try {
            BRepAlgoAPI_Cut cutter(unwrap(a), unwrap(b));
            if (!cutter.IsDone()) {
                return {};
            }
            return wrap(cutter.Shape(), colorsOf(a));
        } catch (const Standard_Failure&) {
            return {};
        }
    }

    Shape fillet(const Shape& shape, const std::vector<int>& edges, double radius) override {
        return blend(shape, edges, radius, false);
    }

    Shape chamfer(const Shape& shape, const std::vector<int>& edges, double distance) override {
        return blend(shape, edges, distance, true);
    }

    Shape shell(const Shape& shape, const std::vector<int>& faces, double thickness,
                bool outward) override {
        if (shape.isNull() || faces.empty() || thickness <= 0.0) {
            return {};
        }
        try {
            const TopoDS_Shape& occ = unwrap(shape);
            TopTools_IndexedMapOfShape all;
            TopExp::MapShapes(occ, TopAbs_FACE, all);
            TopTools_ListOfShape open;
            for (const int face : faces) {
                if (face < 0 || face >= all.Extent()) {
                    return {};
                }
                open.Append(all(face + 1));
            }
            BRepOffsetAPI_MakeThickSolid maker;
            // A negative offset puts the wall inside the present surface.
            maker.MakeThickSolidByJoin(occ, open, outward ? thickness : -thickness, 1e-6,
                                       BRepOffset_Skin, Standard_False, Standard_False,
                                       GeomAbs_Intersection);
            maker.Build();
            if (!maker.IsDone() || maker.Shape().IsNull()) {
                return {};
            }
            return wrap(maker.Shape(), colorsOf(shape));
        } catch (const Standard_Failure&) {
            return {};
        }
    }

    Shape draft(const Shape& shape, const std::vector<int>& faces, int neutral,
                double angle) override {
        if (shape.isNull() || std::abs(angle) < 1e-9 || std::abs(angle) > 1.5) {
            return {};
        }
        try {
            const TopoDS_Shape& occ = unwrap(shape);
            TopTools_IndexedMapOfShape all;
            TopExp::MapShapes(occ, TopAbs_FACE, all);
            if (neutral < 0 || neutral >= all.Extent()) {
                return {};
            }
            // The plane of a flat face, with its normal pointing out of the body.
            const auto planeOf = [](const TopoDS_Face& face, gp_Pln& plane) {
                BRepAdaptor_Surface surface(face);
                if (surface.GetType() != GeomAbs_Plane) {
                    return false;
                }
                plane = surface.Plane();
                if (face.Orientation() == TopAbs_REVERSED) {
                    plane = gp_Pln(plane.Location(), plane.Axis().Direction().Reversed());
                }
                return true;
            };
            gp_Pln neutralPlane;
            if (!planeOf(TopoDS::Face(all(neutral + 1)), neutralPlane)) {
                return {};
            }
            // The faces rise from the neutral plane into the body.
            const gp_Dir up = neutralPlane.Axis().Direction().Reversed();
            BRepOffsetAPI_DraftAngle maker(occ);
            int added = 0;
            const auto add = [&](int index) {
                const TopoDS_Face face = TopoDS::Face(all(index + 1));
                maker.Add(face, up, angle, neutralPlane);
                if (!maker.AddDone()) {
                    maker.Remove(face);
                    return false;
                }
                ++added;
                return true;
            };
            if (faces.empty()) {
                for (int index = 0; index < all.Extent(); ++index) {
                    gp_Pln plane;
                    if (index != neutral && planeOf(TopoDS::Face(all(index + 1)), plane) &&
                        std::abs(plane.Axis().Direction().Dot(up)) < 1e-6) {
                        add(index);
                    }
                }
            } else {
                for (const int index : faces) {
                    if (index < 0 || index >= all.Extent() || !add(index)) {
                        return {};
                    }
                }
            }
            if (added == 0) {
                return {};
            }
            maker.Build();
            if (!maker.IsDone() || maker.Shape().IsNull()) {
                return {};
            }
            return wrap(maker.Shape(), colorsOf(shape));
        } catch (const Standard_Failure&) {
            return {};
        }
    }

    ShapeProperties properties(const Shape& shape) override {
        ShapeProperties result;
        if (shape.isNull()) {
            return result;
        }
        try {
            GProp_GProps solid;
            BRepGProp::VolumeProperties(unwrap(shape), solid);
            result.volume = solid.Mass();
            const gp_Pnt center = solid.CentreOfMass();
            result.center[0] = center.X();
            result.center[1] = center.Y();
            result.center[2] = center.Z();
            GProp_GProps skin;
            BRepGProp::SurfaceProperties(unwrap(shape), skin);
            result.area = skin.Mass();
        } catch (const Standard_Failure&) {
        }
        return result;
    }

    Shape pieceAt(const Shape& shape, const std::array<double, 3>& point) override {
        if (shape.isNull()) {
            return {};
        }
        try {
            const gp_Pnt where(point[0], point[1], point[2]);
            for (TopExp_Explorer solids(unwrap(shape), TopAbs_SOLID); solids.More(); solids.Next()) {
                BRepClass3d_SolidClassifier classifier(solids.Current(), where, 1e-6);
                if (classifier.State() == TopAbs_IN || classifier.State() == TopAbs_ON) {
                    return wrap(solids.Current(), colorsOf(shape));
                }
            }
        } catch (const Standard_Failure&) {
        }
        return {};
    }

    double extent(const Shape& shape) override {
        if (shape.isNull()) {
            return 0.0;
        }
        try {
            Bnd_Box box;
            BRepBndLib::Add(unwrap(shape), box);
            if (box.IsVoid()) {
                return 0.0;
            }
            return box.CornerMin().Distance(box.CornerMax());
        } catch (const Standard_Failure&) {
            return 0.0;
        }
    }

    double volume(const Shape& shape) override {
        if (shape.isNull()) {
            return 0.0;
        }
        try {
            GProp_GProps properties;
            BRepGProp::VolumeProperties(unwrap(shape), properties);
            return properties.Mass();
        } catch (const Standard_Failure&) {
            return 0.0;
        }
    }

    Mesh tessellate(const Shape& shape, const MeshQuality& quality) override {
        Mesh mesh;
        if (shape.isNull()) {
            return mesh;
        }
        const TopoDS_Shape& occ = unwrap(shape);
        try {
            Bnd_Box box;
            BRepBndLib::Add(occ, box);
            const double diagonal = box.IsVoid() ? 100.0 : std::sqrt(box.SquareExtent());
            const double linearDeflection =
                std::clamp(diagonal * quality.relativeDeflection, 0.002, 5.0);
            // Faces are meshed in parallel.
            BRepMesh_IncrementalMesh mesher(occ, linearDeflection, Standard_False, quality.angle,
                                            Standard_True);
            (void)mesher;

            TopTools_IndexedMapOfShape faces;
            TopExp::MapShapes(occ, TopAbs_FACE, faces);
            const std::shared_ptr<const ColorMap> colors = colorsOf(shape);
            if (colors != nullptr) {
                mesh.faceColor.assign(static_cast<std::size_t>(faces.Extent()), 0);
            }
            for (int faceIndex = 1; faceIndex <= faces.Extent(); ++faceIndex) {
                const TopoDS_Face& face = TopoDS::Face(faces(faceIndex));
                if (colors != nullptr) {
                    const std::uint32_t* color = colors->Seek(face);
                    mesh.faceColor[static_cast<std::size_t>(faceIndex - 1)] =
                        color != nullptr ? *color : 0;
                }
                TopLoc_Location location;
                const Handle(Poly_Triangulation) tri = BRep_Tool::Triangulation(face, location);
                if (tri.IsNull()) {
                    continue;
                }
                const auto base = static_cast<std::uint32_t>(mesh.positions.size() / 3);
                const gp_Trsf transform = location.Transformation();
                for (int i = 1; i <= tri->NbNodes(); ++i) {
                    const gp_Pnt p = tri->Node(i).Transformed(transform);
                    mesh.positions.push_back(static_cast<float>(p.X()));
                    mesh.positions.push_back(static_cast<float>(p.Y()));
                    mesh.positions.push_back(static_cast<float>(p.Z()));
                }
                const bool reversed = face.Orientation() == TopAbs_REVERSED;
                for (int i = 1; i <= tri->NbTriangles(); ++i) {
                    int a = 0, b = 0, c = 0;
                    tri->Triangle(i).Get(a, b, c);
                    if (reversed) {
                        std::swap(b, c);
                    }
                    mesh.indices.push_back(base + static_cast<std::uint32_t>(a - 1));
                    mesh.indices.push_back(base + static_cast<std::uint32_t>(b - 1));
                    mesh.indices.push_back(base + static_cast<std::uint32_t>(c - 1));
                    mesh.triangleFace.push_back(static_cast<std::uint32_t>(faceIndex - 1));
                }
            }

            // Edge polylines for display and picking. The order is the one
            // fillet() and chamfer() use, so the index is the edge id.
            TopTools_IndexedMapOfShape edges;
            TopExp::MapShapes(occ, TopAbs_EDGE, edges);
            mesh.edges.resize(static_cast<std::size_t>(edges.Extent()));
            for (int edgeIndex = 1; edgeIndex <= edges.Extent(); ++edgeIndex) {
                const TopoDS_Edge& edge = TopoDS::Edge(edges(edgeIndex));
                if (BRep_Tool::Degenerated(edge)) {
                    continue;
                }
                const BRepAdaptor_Curve curve(edge);
                const GCPnts_TangentialDeflection points(curve, quality.angle * 0.6, linearDeflection);
                std::vector<float>& line = mesh.edges[static_cast<std::size_t>(edgeIndex - 1)];
                for (int i = 1; i <= points.NbPoints(); ++i) {
                    const gp_Pnt p = points.Value(i);
                    line.push_back(static_cast<float>(p.X()));
                    line.push_back(static_cast<float>(p.Y()));
                    line.push_back(static_cast<float>(p.Z()));
                }
            }
        } catch (const Standard_Failure&) {
            return {};
        }
        return mesh;
    }

    Shape importStep(const std::string& path) override {
        // Reading a large file takes long and the model is rebuilt after
        // every edit, so each file is read once per session.
        const auto cached = m_imports.find(path);
        if (cached != m_imports.end()) {
            return cached->second;
        }
        try {
            const Shape shape = readStep(path);
            if (shape.isNull()) {
                return {};
            }
            m_imports.emplace(path, shape);
            return shape;
        } catch (const Standard_Failure&) {
            return {};
        }
    }

    Shape importBrep(const std::string& path) override {
        const auto cached = m_imports.find(path);
        if (cached != m_imports.end()) {
            return cached->second;
        }
        try {
            TopoDS_Shape read;
            BRep_Builder builder;
            if (!BRepTools::Read(read, path.c_str(), builder) || read.IsNull()) {
                return {};
            }
            const Shape shape = wrap(read);
            m_imports.emplace(path, shape);
            return shape;
        } catch (const Standard_Failure&) {
            return {};
        }
    }

    bool exportBrep(const Shape& shape, const std::string& path) override {
        if (shape.isNull()) {
            return false;
        }
        try {
            return BRepTools::Write(unwrap(shape), path.c_str()) == Standard_True;
        } catch (const Standard_Failure&) {
            return false;
        }
    }

    bool exportStep(const Shape& shape, const std::string& path) override {
        if (shape.isNull()) {
            return false;
        }
        try {
            STEPControl_Writer writer;
            if (writer.Transfer(unwrap(shape), STEPControl_AsIs) != IFSelect_RetDone) {
                return false;
            }
            return writer.Write(path.c_str()) == IFSelect_RetDone;
        } catch (const Standard_Failure&) {
            return false;
        }
    }

private:
    std::map<std::string, Shape> m_imports;
};

}  // namespace

std::unique_ptr<Kernel> createKernel() {
    return std::make_unique<OcctKernel>();
}

}  // namespace ctrl3d::geom
