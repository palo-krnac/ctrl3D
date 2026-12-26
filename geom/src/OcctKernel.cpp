// Open CASCADE implementation of the geometry interface.
// This is the only file in the project that includes OCCT headers.

#include "ctrl3d/geom/Kernel.h"

#include <BRepAdaptor_Curve.hxx>
#include <BRepPrimAPI_MakeHalfSpace.hxx>
#include <HLRAlgo_Projector.hxx>
#include <HLRBRep_Algo.hxx>
#include <HLRBRep_HLRToShape.hxx>
#include <HLRBRep_PolyAlgo.hxx>
#include <HLRBRep_PolyHLRToShape.hxx>
#include <Message.hxx>
#include <Message_Messenger.hxx>
#include <BRepTools_WireExplorer.hxx>
#include <ShapeUpgrade_UnifySameDomain.hxx>
#include <TopTools_IndexedDataMapOfShapeListOfShape.hxx>
#include <gp_Cone.hxx>
#include <gp_Cylinder.hxx>
#include <gp_Lin.hxx>
#include <BOPAlgo_GlueEnum.hxx>
#include <BRepAlgoAPI_Common.hxx>
#include <GCPnts_QuasiUniformDeflection.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <gp.hxx>
#include <GeomAbs_CurveType.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepBndLib.hxx>
#include <BRepClass3d_SolidClassifier.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <gp_Trsf.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepOffsetAPI_DraftAngle.hxx>
#include <BRepOffsetAPI_ThruSections.hxx>
#include <BRepOffsetAPI_MakePipe.hxx>
#include <BRepOffsetAPI_MakePipeShell.hxx>
#include <BRepLib.hxx>
#include <BRepFill.hxx>
#include <Geom_Circle.hxx>
#include <Geom_Line.hxx>
#include <optional>
#include <TopoDS_Shell.hxx>
#include <BRepBuilderAPI_MakeSolid.hxx>
#include <BRepBuilderAPI_Sewing.hxx>
#include <GCE2d_MakeSegment.hxx>
#include <Geom2d_TrimmedCurve.hxx>
#include <Geom_CylindricalSurface.hxx>
#include <Geom_ConicalSurface.hxx>
#include <Geom_ToroidalSurface.hxx>
#include <ElCLib.hxx>
#include <Geom2d_BSplineCurve.hxx>
#include <Geom2dAPI_Interpolate.hxx>
#include <GeomAPI_Interpolate.hxx>
#include <TColgp_HArray1OfPnt.hxx>
#include <Geom_BSplineCurve.hxx>
#include <TopoDS.hxx>
#include <TColgp_HArray1OfPnt2d.hxx>
#include <TColStd_HArray1OfReal.hxx>
#include <Geom2d_BSplineCurve.hxx>
#include <Geom2d_Ellipse.hxx>
#include <gp_Ax22d.hxx>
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
#include <GCPnts_AbscissaPoint.hxx>
#include <GCPnts_TangentialDeflection.hxx>
#include <GC_MakeArcOfCircle.hxx>
#include <Geom_TrimmedCurve.hxx>
#include <GProp_GProps.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepClass_FaceClassifier.hxx>
#include <BRepTopAdaptor_FClass2d.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <Geom2d_Curve.hxx>
#include <gp_Pnt2d.hxx>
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
#include <STEPCAFControl_Writer.hxx>
#include <TDF_Label.hxx>
#include <TDF_Tool.hxx>
#include <TDataStd_Name.hxx>
#include <TDF_LabelSequence.hxx>
#include <TDocStd_Document.hxx>
#include <XCAFApp_Application.hxx>
#include <XCAFDoc_ColorTool.hxx>
#include <XCAFDoc_ColorType.hxx>
#include <XCAFDoc_DocumentTool.hxx>
#include <XCAFDoc_ShapeTool.hxx>
#endif

#include <algorithm>
#include <iterator>
#include <fstream>
#include <filesystem>
#include <cstdio>
#include <cstdlib>
#include <cmath>
#include <cstdint>
#include <vector>
#include <map>
#include <mutex>
#include <memory>
#include <utility>

namespace ctrl3d::geom {
namespace {

// A boolean that leaves its inputs as they are (their tolerances too), so the same model can be
// cut in several threads at once.
template <typename Operation>
TopoDS_Shape keepingInputs(const TopoDS_Shape& a, const TopoDS_Shape& b, bool& done) {
    Operation operation;
    TopTools_ListOfShape arguments, tools;
    arguments.Append(a);
    tools.Append(b);
    operation.SetArguments(arguments);
    operation.SetTools(tools);
    operation.SetNonDestructive(Standard_True);
    operation.Build();
    done = operation.IsDone();
    return done ? operation.Shape() : TopoDS_Shape();
}


// Colours of faces, keyed by the face (with its location).
using ColorMap = NCollection_DataMap<TopoDS_Shape, std::uint32_t, TopTools_ShapeMapHasher>;

// What a geom::Shape holds: the B-rep and, for imported models, face colours.
struct OcctShape {
    TopoDS_Shape shape;
    std::shared_ptr<const ColorMap> colors;
};

// The kernel's own progress notes go to standard output, where a program
// speaking a protocol over it (the MCP server) cannot have them.
void quiet() {
    static const bool done = [] {
        Message::DefaultMessenger()->ChangePrinters().Clear();
        return true;
    }();
    (void)done;
}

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
    // Edges marked smooth with the same number make one curve through their points. A run may not
    // wrap round the end of the loop: start where one begins.
    std::size_t first = 0;
    const auto runOf = [&](std::size_t i) { return loop.edges[i].isArc ? 0 : loop.edges[i].smooth; };
    if (runOf(0) != 0 && runOf(count - 1) == runOf(0)) {
        first = count;
        for (std::size_t i = 1; i < count; ++i) {
            if (runOf(i) != runOf(i - 1)) {
                first = i;
                break;
            }
        }
        if (first == count) {
            first = 0;  // the whole loop one run: drawn as straight pieces below
        }
    }
    for (std::size_t step = 0; step < count; ++step) {
        const std::size_t i = (first + step) % count;
        const std::size_t next = (i + 1) % count;
        const core::Point2& p = loop.points[i];
        const core::Point2& q = loop.points[next];
        const core::LoopEdge& edge = loop.edges[i];
        const int run = runOf(i);
        if (run != 0) {
            // The run's points: this edge's start and the end of every edge of the run.
            std::vector<std::size_t> through{i};
            std::size_t last = step;
            while (true) {
                through.push_back((first + last + 1) % count);
                if (last + 1 >= count || runOf((first + last + 1) % count) != run) break;
                ++last;
            }
            step = last;
            if (through.size() == 2) {
                BRepBuilderAPI_MakeEdge line(vertices[through[0]], vertices[through[1]]);
                if (!line.IsDone()) {
                    return TopoDS_Wire();
                }
                wire.Add(line.Edge());
                continue;
            }
            Handle(TColgp_HArray1OfPnt) points = new TColgp_HArray1OfPnt(1, static_cast<int>(through.size()));
            for (std::size_t k = 0; k < through.size(); ++k) {
                points->SetValue(static_cast<int>(k) + 1, frame.point(loop.points[through[k]]));
            }
            GeomAPI_Interpolate fit(points, Standard_False, 1e-9);
            fit.Perform();
            if (!fit.IsDone()) {
                return TopoDS_Wire();
            }
            BRepBuilderAPI_MakeEdge piece(fit.Curve(), vertices[through.front()], vertices[through.back()]);
            if (!piece.IsDone()) {
                return TopoDS_Wire();
            }
            wire.Add(piece.Edge());
            continue;
        }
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
    double red = 0.0, green = 0.0, blue = 0.0;
    color.Values(red, green, blue, Quantity_TOC_sRGB);
    const auto channel = [](double value) {
        return static_cast<std::uint32_t>(std::lround(std::clamp(value, 0.0, 1.0) * 255.0));
    };
    return 0xFF000000u | (channel(red) << 16) | (channel(green) << 8) | channel(blue);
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

std::string nameOf(const TDF_Label& label) {
    Handle(TDataStd_Name) name;
    if (!label.FindAttribute(TDataStd_Name::GetID(), name)) {
        return {};
    }
    const TCollection_ExtendedString& text = name->Get();
    std::string out(static_cast<std::size_t>(text.LengthOfCString()) + 1, '\0');
    char* to = out.data();
    out.resize(static_cast<std::size_t>(text.ToUTF8CString(to)));
    const std::size_t first = out.find_first_not_of(" \t\r\n"), last = out.find_last_not_of(" \t\r\n");
    return first == std::string::npos ? std::string() : out.substr(first, last - first + 1);
}

core::Transform placementOf(const TopLoc_Location& location) {
    const gp_Trsf trsf = location.Transformation();
    core::Transform out;
    for (int row = 1; row <= 3; ++row) {
        for (int column = 1; column <= 4; ++column) {
            out.m[static_cast<std::size_t>((row - 1) * 4 + column - 1)] = trsf.Value(row, column);
        }
    }
    return out;
}

// The structure under XDE labels, each part and each sub-assembly once.
struct StepWalk {
    const Handle(XCAFDoc_ColorTool)& tool;
    StepTree& tree;
    std::map<std::string, int> parts{}, wholes{};   // by the label's entry

    static std::string keyOf(const TDF_Label& label) {
        TCollection_AsciiString entry;
        TDF_Tool::Entry(label, entry);
        return entry.ToCString();
    }
    std::uint32_t colourOf(const TDF_Label& label) const {
        Quantity_Color own;
        return colorOf(tool, label, own) ? toArgb(own) : 0;
    }

    int part(const TDF_Label& label) {
        const auto [at, fresh] = parts.try_emplace(keyOf(label), -1);
        if (!fresh) {
            return at->second;
        }
        const TopoDS_Shape shape = XCAFDoc_ShapeTool::GetShape(label);
        TopTools_IndexedMapOfShape faces;
        if (!shape.IsNull()) {
            TopExp::MapShapes(shape, TopAbs_FACE, faces);
        }
        if (faces.IsEmpty()) {
            return -1;                       // curves and points are no part
        }
        StepTree::Part made;
        made.name = nameOf(label);
        made.shape = wrap(shape);
        made.colour = colourOf(label);
        ColorMap painted;
        TDF_LabelSequence inside;
        XCAFDoc_ShapeTool::GetSubShapes(label, inside);
        // The solids first, so that a face of its own colour wins.
        for (const bool single : {false, true}) {
            for (int i = 1; i <= inside.Length(); ++i) {
                const std::uint32_t colour = colourOf(inside.Value(i));
                const TopoDS_Shape piece = XCAFDoc_ShapeTool::GetShape(inside.Value(i));
                if (colour != 0 && !piece.IsNull() && (piece.ShapeType() == TopAbs_FACE) == single) {
                    paintFaces(piece, colour, true, painted);
                }
            }
        }
        std::map<std::uint32_t, int> often;
        for (int face = 1; face <= faces.Extent(); ++face) {
            if (painted.IsBound(faces.FindKey(face))) {
                const std::uint32_t colour = painted.Find(faces.FindKey(face));
                made.faces[face - 1] = colour;
                ++often[colour];
            }
        }
        // What most of a part without a colour of its own has is the part's.
        for (const auto& [colour, count] : often) {
            if (made.colour == 0 && count * 2 > faces.Extent()) {
                made.colour = colour;
            }
        }
        for (auto it = made.faces.begin(); it != made.faces.end();) {
            it = it->second == made.colour ? made.faces.erase(it) : std::next(it);
        }
        at->second = static_cast<int>(tree.parts.size());
        tree.parts.push_back(std::move(made));
        return at->second;
    }

    void place(const TDF_Label& component, std::vector<StepTree::Piece>& pieces) {
        TDF_Label what = component;
        TopLoc_Location location = XCAFDoc_ShapeTool::GetLocation(component);
        if (XCAFDoc_ShapeTool::IsReference(component) && !XCAFDoc_ShapeTool::GetReferredShape(component, what)) {
            return;
        }
        StepTree::Piece piece;
        piece.name = what == component ? std::string() : nameOf(component);
        piece.colour = what == component ? 0 : colourOf(component);
        piece.placement = placementOf(location);
        if (XCAFDoc_ShapeTool::IsAssembly(what)) {
            piece.assembly = whole(what);
        } else {
            piece.part = part(what);
        }
        if (piece.assembly >= 0 || piece.part >= 0) {
            pieces.push_back(std::move(piece));
        }
    }

    int whole(const TDF_Label& label) {
        const auto [at, fresh] = wholes.try_emplace(keyOf(label), static_cast<int>(tree.assemblies.size()));
        const int own = at->second;
        if (!fresh) {
            return own;
        }
        tree.assemblies.push_back({nameOf(label), {}});
        TDF_LabelSequence components;
        XCAFDoc_ShapeTool::GetComponents(label, components);
        std::vector<StepTree::Piece> pieces;
        for (int i = 1; i <= components.Length(); ++i) {
            place(components.Value(i), pieces);
        }
        tree.assemblies[static_cast<std::size_t>(own)].pieces = std::move(pieces);
        return own;
    }
};

bool readStepTree(const std::string& path, StepTree& tree) {
    Handle(TDocStd_Document) document;
    XCAFApp_Application::GetApplication()->NewDocument("MDTV-XCAF", document);
    STEPCAFControl_Reader reader;
    reader.SetColorMode(Standard_True);
    reader.SetNameMode(Standard_True);
    if (reader.ReadFile(path.c_str()) != IFSelect_RetDone || !reader.Transfer(document)) {
        return false;
    }
    const Handle(XCAFDoc_ShapeTool) shapes = XCAFDoc_DocumentTool::ShapeTool(document->Main());
    const Handle(XCAFDoc_ColorTool) tool = XCAFDoc_DocumentTool::ColorTool(document->Main());
    TDF_LabelSequence roots;
    shapes->GetFreeShapes(roots);
    StepWalk walk{tool, tree};
    if (roots.Length() == 1 && XCAFDoc_ShapeTool::IsAssembly(roots.Value(1))) {
        walk.whole(roots.Value(1));
    } else {
        tree.assemblies.push_back({});
        std::vector<StepTree::Piece> pieces;
        for (int i = 1; i <= roots.Length(); ++i) {
            walk.place(roots.Value(i), pieces);
        }
        tree.assemblies.front().pieces = std::move(pieces);
    }
    return !tree.assemblies.front().pieces.empty();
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

    Shape twistedExtrude(const std::vector<core::Profile>& profiles, const core::SketchFrame& plane,
                         double height, double twist) override {
        if (std::fabs(twist) < 1e-12) {
            return extrude(profiles, plane, 0.0, height);
        }
        if (profiles.empty() || height <= 0.0) {
            return {};
        }
        try {
            const Frame frame = frameOf(plane);
            // A smooth loft through the section turned step by step, no more than 4 degrees apart: within
            // a few micrometres of the true helicoid, and the same on every version of the kernel (a
            // sweep along a helix was slow and off on some).
            const int steps = std::max(3, static_cast<int>(std::ceil(std::fabs(twist) / (4.0 * 3.14159265358979323846 / 180.0))));
            const auto lofted = [&](const core::Loop& loop) -> TopoDS_Shape {
                BRepOffsetAPI_ThruSections maker(Standard_True, Standard_False);
                for (int i = 0; i <= steps; ++i) {
                    const double t = static_cast<double>(i) / steps;
                    const double a = twist * t, c = std::cos(a), sn = std::sin(a);
                    Frame turned = frame;
                    turned.x = gp_Dir(frame.x.XYZ() * c + frame.y.XYZ() * sn);
                    turned.y = gp_Dir(frame.y.XYZ() * c - frame.x.XYZ() * sn);
                    turned.offset = height * t;
                    const TopoDS_Wire wire = wireOf(loop, turned);
                    if (wire.IsNull()) {
                        return {};
                    }
                    maker.AddWire(wire);
                }
                maker.CheckCompatibility(Standard_False);
                maker.Build();
                if (!maker.IsDone()) {
                    return {};
                }
                for (TopExp_Explorer it(maker.Shape(), TopAbs_SOLID); it.More(); it.Next()) {
                    TopoDS_Solid solid = TopoDS::Solid(it.Current());
                    BRepLib::OrientClosedSolid(solid);
                    return solid;
                }
                return {};
            };
            const auto solidOf = [&](const core::Loop& loop, const TopoDS_Wire&) { return lofted(loop); };
            // A profile whose holes are all circles about the axis: the turned outline's sides, flat
            // ends with the holes in them and true cylinders inside, sewn into one solid - no boolean,
            // and a cylinder another piece can lie against.
            const auto onAxis = [](const core::Loop& loop) {
                return loop.isCircle && std::hypot(loop.center.x, loop.center.y) < 1e-9;
            };
            const auto withRoundHoles = [&](const core::Profile& profile) -> TopoDS_Shape {
                BRepOffsetAPI_ThruSections sides(Standard_False, Standard_False);
                std::vector<TopoDS_Wire> wires;
                for (int i = 0; i <= steps; ++i) {
                    const double t = static_cast<double>(i) / steps;
                    const double a = twist * t, c = std::cos(a), sn = std::sin(a);
                    Frame turned = frame;
                    turned.x = gp_Dir(frame.x.XYZ() * c + frame.y.XYZ() * sn);
                    turned.y = gp_Dir(frame.y.XYZ() * c - frame.x.XYZ() * sn);
                    turned.offset = height * t;
                    const TopoDS_Wire wire = wireOf(profile.outer, turned);
                    if (wire.IsNull()) {
                        return {};
                    }
                    wires.push_back(wire);
                    sides.AddWire(wire);
                }
                sides.CheckCompatibility(Standard_False);
                sides.Build();
                if (!sides.IsDone()) {
                    return {};
                }
                BRepBuilderAPI_Sewing sewing(1e-6);
                for (TopExp_Explorer it(sides.Shape(), TopAbs_FACE); it.More(); it.Next()) {
                    sewing.Add(it.Current());
                }
                for (const bool top : {false, true}) {
                    Frame end = frame;
                    end.offset = top ? height : 0.0;
                    BRepBuilderAPI_MakeFace cap(top ? wires.back() : wires.front());
                    for (const core::Loop& hole : profile.holes) {
                        TopoDS_Wire ring = wireOf(hole, end);
                        ring.Reverse();
                        cap.Add(ring);
                    }
                    if (!cap.IsDone()) {
                        return {};
                    }
                    sewing.Add(cap.Face());
                }
                for (const core::Loop& hole : profile.holes) {
                    const gp_Ax2 axis(frame.point({0.0, 0.0}), frame.normal, frame.x);
                    BRepPrimAPI_MakeCylinder cylinder(axis, hole.radius, height);
                    for (TopExp_Explorer it(cylinder.Shape(), TopAbs_FACE); it.More(); it.Next()) {
                        if (BRepAdaptor_Surface(TopoDS::Face(it.Current())).GetType() == GeomAbs_Cylinder) {
                            sewing.Add(it.Current());
                        }
                    }
                }
                sewing.Perform();
                const TopoDS_Shape sewn = sewing.SewedShape();
                for (TopExp_Explorer it(sewn, TopAbs_SHELL); it.More(); it.Next()) {
                    BRepBuilderAPI_MakeSolid maker(TopoDS::Shell(it.Current()));
                    if (!maker.IsDone()) {
                        return {};
                    }
                    TopoDS_Solid solid = maker.Solid();
                    BRepLib::OrientClosedSolid(solid);
                    BRepCheck_Analyzer check(solid);
                    return check.IsValid() ? TopoDS_Shape(solid) : TopoDS_Shape();
                }
                return {};
            };
            TopoDS_Shape result;
            for (const core::Profile& profile : profiles) {
                const TopoDS_Wire outer = wireOf(profile.outer, frame);
                if (outer.IsNull()) {
                    return {};
                }
                if (!profile.holes.empty() &&
                    std::all_of(profile.holes.begin(), profile.holes.end(), onAxis)) {
                    const TopoDS_Shape sewn = withRoundHoles(profile);
                    if (!sewn.IsNull()) {
                        if (!unite(result, sewn)) {
                            return {};
                        }
                        continue;
                    }
                }
                TopoDS_Shape body = solidOf(profile.outer, outer);
                if (body.IsNull()) {
                    return {};
                }
                for (const core::Loop& hole : profile.holes) {
                    const TopoDS_Wire wire = wireOf(hole, frame);
                    const TopoDS_Shape tool = wire.IsNull() ? TopoDS_Shape() : solidOf(hole, wire);
                    if (tool.IsNull()) {
                        return {};
                    }
                    BRepAlgoAPI_Cut cutter(body, tool);
                    if (!cutter.IsDone()) {
                        return {};
                    }
                    body = cutter.Shape();
                }
                if (!unite(result, body)) {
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

    std::vector<ContactEdge> contactEdges(const Shape& a, const Shape& b) override {
        std::vector<ContactEdge> out;
        if (a.isNull() || b.isNull()) {
            return out;
        }
        try {
            Bnd_Box whole[2];
            BRepBndLib::Add(unwrap(a), whole[0]);
            BRepBndLib::Add(unwrap(b), whole[1]);
            if (whole[0].IsOut(whole[1])) {
                return out;
            }
            struct Side {
                TopoDS_Face face;
                Bnd_Box box;
                BRepAdaptor_Surface surface;
            };
            std::vector<Side> sides[2];
            for (int k = 0; k < 2; ++k) {
                for (TopExp_Explorer at(unwrap(k == 0 ? a : b), TopAbs_FACE); at.More(); at.Next()) {
                    Side side{TopoDS::Face(at.Current()), {}, BRepAdaptor_Surface(TopoDS::Face(at.Current()))};
                    BRepBndLib::Add(side.face, side.box);
                    if (!side.box.IsOut(whole[1 - k])) {
                        sides[k].push_back(side);
                    }
                }
            }
            // Only faces of one surface can lie on each other: planes and cylinders here.
            const auto sameSurface = [](const BRepAdaptor_Surface& p, const BRepAdaptor_Surface& q) {
                if (p.GetType() != q.GetType()) return false;
                if (p.GetType() == GeomAbs_Plane) {
                    return p.Plane().Axis().IsParallel(q.Plane().Axis(), 1e-5) && p.Plane().Distance(q.Plane().Location()) < 1e-3;
                }
                if (p.GetType() == GeomAbs_Cylinder) {
                    return std::abs(p.Cylinder().Radius() - q.Cylinder().Radius()) < 1e-3 &&
                           p.Cylinder().Axis().IsParallel(q.Cylinder().Axis(), 1e-5) &&
                           gp_Lin(p.Cylinder().Axis()).Distance(q.Cylinder().Location()) < 1e-3;
                }
                return false;
            };
            BRep_Builder builder;
            TopoDS_Compound shared;
            builder.MakeCompound(shared);
            bool any = false;
            for (const Side& p : sides[0]) {
                for (const Side& q : sides[1]) {
                    if (p.box.IsOut(q.box) || !sameSurface(p.surface, q.surface)) {
                        continue;
                    }
                    bool done = false;
                    const TopoDS_Shape both = keepingInputs<BRepAlgoAPI_Common>(p.face, q.face, done);
                    if (!done || both.IsNull()) {
                        continue;
                    }
                    for (TopExp_Explorer at(both, TopAbs_FACE); at.More(); at.Next()) {
                        builder.Add(shared, at.Current());
                        any = true;
                    }
                }
            }
            if (!any) {
                return out;
            }
            ShapeUpgrade_UnifySameDomain same(shared, true, true, false);
            same.Build();
            const TopoDS_Shape places = same.Shape().IsNull() ? TopoDS_Shape(shared) : same.Shape();
            for (TopExp_Explorer faces(places, TopAbs_FACE); faces.More(); faces.Next()) {
                const TopoDS_Face face = TopoDS::Face(faces.Current().Oriented(TopAbs_FORWARD));
                BRepAdaptor_Surface surface(face);
                for (TopExp_Explorer edges(face, TopAbs_EDGE); edges.More(); edges.Next()) {
                    const TopoDS_Edge edge = TopoDS::Edge(edges.Current());
                    // A seam of a round face is no edge of the place.
                    if (BRep_Tool::Degenerated(edge) || BRep_Tool::IsClosed(edge, face)) {
                        continue;
                    }
                    BRepAdaptor_Curve curve(edge);
                    double first = 0.0, last = 0.0;
                    const Handle(Geom2d_Curve) flat = BRep_Tool::CurveOnSurface(edge, face, first, last);
                    if (flat.IsNull()) {
                        continue;
                    }
                    ContactEdge one;
                    one.length = GCPnts_AbscissaPoint::Length(curve);
                    const int steps = curve.GetType() == GeomAbs_Line ? 1 : 16;
                    const double turn = edge.Orientation() == TopAbs_REVERSED ? -1.0 : 1.0;
                    for (int i = 0; i <= steps; ++i) {
                        const double t = first + (last - first) * i / steps;
                        gp_Pnt p;
                        gp_Vec along;
                        curve.D1(t, p, along);
                        const gp_Pnt2d uv = flat->Value(t);
                        gp_Pnt on;
                        gp_Vec du, dv;
                        surface.D1(uv.X(), uv.Y(), on, du, dv);
                        gp_Vec normal = du.Crossed(dv);
                        if (normal.Magnitude() < 1e-12 || along.Magnitude() < 1e-12) {
                            continue;
                        }
                        normal.Normalize();
                        // The face lies on the left of its edges, seen against its normal.
                        const gp_Vec away = along.Normalized().Crossed(normal) * turn;
                        one.points.push_back({p.X(), p.Y(), p.Z()});
                        one.normals.push_back({normal.X(), normal.Y(), normal.Z()});
                        one.outs.push_back({away.X(), away.Y(), away.Z()});
                    }
                    if (one.points.size() >= 2 && one.length > 1e-6) {
                        out.push_back(std::move(one));
                    }
                }
            }
        } catch (const Standard_Failure&) {
            out.clear();
        }
        return out;
    }

    Shape common(const Shape& a, const Shape& b) override {
        if (a.isNull() || b.isNull()) {
            return {};
        }
        try {
            BRepAlgoAPI_Common maker(unwrap(a), unwrap(b));
            if (!maker.IsDone()) {
                return {};
            }
            return wrap(maker.Shape(), colorsOf(a));
        } catch (const Standard_Failure&) {
            return {};
        }
    }

    Shape cutAll(const Shape& body, const std::vector<Shape>& tools) override {
        return together(body, tools, true);
    }

    Shape ringOfCopies(const Shape& slice, int count, double side, double twist, double z0,
                       const std::function<double(double, double)>& turnAt) override {
        if (slice.isNull() || count < 2) {
            return {};
        }
        try {
            const TopoDS_Shape& one = unwrap(slice);
            const double step = 2.0 * M_PI / count;
            // Does a point lie on a side: its angle about Z, less the twist at its height, one of the two?
            const auto onSide = [&](const gp_Pnt& p, double tolerance) {
                const double r = std::hypot(p.X(), p.Y());
                if (r < 1e-7) {
                    return true;  // the axis lies on both sides
                }
                const double a = std::atan2(p.Y(), p.X()) - (turnAt ? turnAt(r, p.Z()) : twist * (p.Z() - z0));
                for (const double s : {side, side + step}) {
                    if (std::fabs(std::remainder(a - s, 2.0 * M_PI)) * r < tolerance) {
                        return true;
                    }
                }
                return false;
            };
            std::vector<TopoDS_Face> kept;
            int dropped = 0;
            if (turnAt) {
                // A turned slice's sides are lofts through turned points, only near the turned sides
                // between them: a side is told by its partner instead, the other side, which is its
                // copy one step on (and both near the turned sides, so that nothing else pairs).
                std::vector<TopoDS_Face> faces;
                std::vector<std::vector<gp_Pnt>> corners;
                for (TopExp_Explorer it(one, TopAbs_FACE); it.More(); it.Next()) {
                    faces.push_back(TopoDS::Face(it.Current()));
                    std::vector<gp_Pnt> points;
                    for (TopExp_Explorer v(faces.back(), TopAbs_VERTEX); v.More(); v.Next()) {
                        points.push_back(BRep_Tool::Pnt(TopoDS::Vertex(v.Current())));
                    }
                    corners.push_back(std::move(points));
                }
                gp_Trsf turn;
                turn.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), gp::DZ()), step);
                const auto near = [&](const std::vector<gp_Pnt>& points) {
                    for (const gp_Pnt& p : points) {
                        if (!onSide(p, 0.5)) return false;
                    }
                    return true;
                };
                std::vector<bool> side(faces.size(), false);
                for (std::size_t a = 0; a < faces.size(); ++a) {
                    if (side[a] || corners[a].empty() || !near(corners[a])) continue;
                    for (std::size_t b = 0; b < faces.size(); ++b) {
                        if (b == a || side[b] || corners[b].size() != corners[a].size()) continue;
                        bool same = true;
                        for (const gp_Pnt& p : corners[a]) {
                            const gp_Pnt q = p.Transformed(turn);
                            bool found = false;
                            for (const gp_Pnt& o : corners[b]) {
                                if (q.Distance(o) < 1e-5) {
                                    found = true;
                                    break;
                                }
                            }
                            if (!found) {
                                same = false;
                                break;
                            }
                        }
                        if (same) {
                            side[a] = side[b] = true;
                            break;
                        }
                    }
                }
                for (std::size_t f = 0; f < faces.size(); ++f) {
                    if (side[f]) {
                        ++dropped;
                    } else {
                        kept.push_back(faces[f]);
                    }
                }
            }
            for (TopExp_Explorer it(one, TopAbs_FACE); it.More() && !turnAt; it.Next()) {
                const TopoDS_Face& face = TopoDS::Face(it.Current());
                bool all = true;
                for (TopExp_Explorer v(face, TopAbs_VERTEX); v.More() && all; v.Next()) {
                    all = onSide(BRep_Tool::Pnt(TopoDS::Vertex(v.Current())), 1e-6);
                }
                // Its middle too (else a wedge of an end face between the sides would go).
                if (all) {
                    BRepAdaptor_Surface surface(face);
                    const double u = (surface.FirstUParameter() + surface.LastUParameter()) / 2.0;
                    const double w = (surface.FirstVParameter() + surface.LastVParameter()) / 2.0;
                    all = onSide(surface.Value(u, w), 1e-6);
                }
                if (all) {
                    ++dropped;
                } else {
                    kept.push_back(face);
                }
            }
            if (dropped < 2) {
                return {};
            }
            BRepBuilderAPI_Sewing sewing(1e-4);
            for (int k = 0; k < count; ++k) {
                gp_Trsf turn;
                turn.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), gp::DZ()), step * k);
                for (const TopoDS_Face& face : kept) {
                    sewing.Add(k == 0 ? TopoDS_Shape(face) : BRepBuilderAPI_Transform(face, turn, Standard_True).Shape());
                }
            }
            sewing.Perform();
            const TopoDS_Shape sewn = sewing.SewedShape();
            TopoDS_Shape solid;
            for (TopExp_Explorer it(sewn, TopAbs_SHELL); it.More(); it.Next()) {
                if (!solid.IsNull()) {
                    return {};  // more than one shell: the copies did not close up
                }
                BRepBuilderAPI_MakeSolid maker(TopoDS::Shell(it.Current()));
                if (!maker.IsDone()) {
                    return {};
                }
                TopoDS_Solid made = maker.Solid();
                BRepLib::OrientClosedSolid(made);
                solid = made;
            }
            if (solid.IsNull()) {
                return {};
            }
            // The copies' faces that lie in one surface (the ends, the root) merged; where the
            // kernel cannot, the solid as sewn.
            TopoDS_Shape merged = solid;
            try {
                ShapeUpgrade_UnifySameDomain unify(solid, Standard_True, Standard_True, Standard_False);
                unify.Build();
                if (!unify.Shape().IsNull() && BRepCheck_Analyzer(unify.Shape()).IsValid()) {
                    merged = unify.Shape();
                }
            } catch (const Standard_Failure&) {
                // (A turned ring's lofts defeat the merging: its ends stay in pieces, their seams
                // not drawn.)
            }
            BRepCheck_Analyzer check(merged);
            if (!check.IsValid()) {
                return {};
            }
            return wrap(merged, colorsOf(slice));
        } catch (const Standard_Failure&) {
            return {};
        }
    }

    Shape fuseTouching(const Shape& body, const std::vector<Shape>& tools) override {
        return together(body, tools, false, true);
    }

    Shape fuseAll(const Shape& body, const std::vector<Shape>& tools) override {
        return together(body, tools, false);
    }

    Shape together(const Shape& body, const std::vector<Shape>& tools, bool removes, bool glue = false) {
        if (body.isNull()) {
            return {};
        }
        if (tools.empty()) {
            return body;
        }
        try {
            TopTools_ListOfShape arguments, others;
            arguments.Append(unwrap(body));
            for (const Shape& tool : tools) {
                if (tool.isNull()) {
                    return {};
                }
                others.Append(unwrap(tool));
            }
            TopoDS_Shape made;
            if (removes) {
                BRepAlgoAPI_Cut cutter;
                cutter.SetArguments(arguments);
                cutter.SetTools(others);
                cutter.SetRunParallel(true);
                cutter.Build();
                if (!cutter.IsDone() || cutter.HasErrors()) {
                    return {};
                }
                made = cutter.Shape();
            } else {
                BRepAlgoAPI_Fuse fuser;
                fuser.SetArguments(arguments);
                fuser.SetTools(others);
                fuser.SetRunParallel(true);
                if (glue) {
                    fuser.SetGlue(BOPAlgo_GlueShift);
                }
                fuser.Build();
                if (!fuser.IsDone() || fuser.HasErrors()) {
                    return {};
                }
                made = fuser.Shape();
                if (glue && !made.IsNull()) {
                    // Pieces laid side by side leave their seams on the faces they share: merge them.
                    try {
                        ShapeUpgrade_UnifySameDomain unify(made, Standard_True, Standard_True, Standard_False);
                        unify.Build();
                        if (!unify.Shape().IsNull()) {
                            made = unify.Shape();
                        }
                    } catch (const Standard_Failure&) {
                        // (Lofted pieces the merging cannot take: the fused shape as it is.)
                    }
                }
            }
            if (made.IsNull()) {
                return {};
            }
            return wrap(made, colorsOf(body));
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

    Shape rolledSheet(const std::array<double, 3>& centre, const std::array<double, 3>& axis,
                      const std::array<double, 3>& start, double radius, double thickness,
                      const std::vector<std::vector<std::array<double, 2>>>& loops,
                      const std::vector<std::vector<std::array<double, 5>>>* arcs, const RolledOn* on) override {
        const RolledOn::Kind kind = on != nullptr ? on->kind : RolledOn::Kind::Tube;
        if (loops.empty() || radius <= 1e-9 || std::abs(thickness) <= 1e-9 ||
            (kind != RolledOn::Kind::Cone && thickness <= 0.0)) {
            return {};
        }
        try {
            const gp_Ax3 system(gp_Pnt(centre[0], centre[1], centre[2]), gp_Dir(axis[0], axis[1], axis[2]),
                                gp_Dir(start[0], start[1], start[2]));
            Handle(Geom_Surface) inner, outer;
            if (kind == RolledOn::Kind::Ring) {
                if (on->major <= 1e-9) {
                    return {};
                }
                inner = new Geom_ToroidalSurface(system, on->major, radius);
                outer = new Geom_ToroidalSurface(system, on->major, radius + thickness);
            } else if (kind == RolledOn::Kind::Cone) {
                const double lean = on->angle;
                const double otherRadius = radius + thickness * std::cos(lean);
                if (otherRadius <= 1e-9) {
                    return {};
                }
                gp_Ax3 first = system;
                gp_Ax3 other = system;
                other.Translate(gp_Vec(system.Direction()) * (-thickness * std::sin(lean)));
                // A wall that runs back down (one curled past half a turn) is a cone about the
                // same line seen from the other end: the way round stays, the way along turns.
                const bool down = std::cos(lean) < 0.0;
                double slope = lean;
                if (down) {
                    first.ZReverse();
                    other.ZReverse();
                    slope = std::remainder(M_PI - lean, 2.0 * M_PI);
                }
                if (std::abs(std::sin(lean)) < 1e-6) {
                    // Straight along the axis: a tube.
                    inner = new Geom_CylindricalSurface(first, radius);
                    outer = new Geom_CylindricalSurface(other, otherRadius);
                } else {
                    if (std::abs(slope) < 1e-6 || std::abs(slope) > M_PI / 2.0 - 1e-3) {
                        return {};
                    }
                    inner = new Geom_ConicalSurface(first, slope, radius);
                    outer = new Geom_ConicalSurface(other, slope, otherRadius);
                }
            } else {
                inner = new Geom_CylindricalSurface(system, radius);
                outer = new Geom_CylindricalSurface(system, radius + thickness);
            }
            // How far a point lies from the axis.
            const auto fromAxis = [&](const gp_Pnt& point) { return gp_Lin(system.Axis()).Distance(point); };
            BRepBuilderAPI_Sewing sewing(1e-6);
            std::vector<std::vector<TopoDS_Edge>> rims[2];
            // What each side of each loop is made as (as 'arcs' asks, less the smooth runs that could not be).
            std::vector<std::vector<double>> marks(loops.size());
            for (int side = 0; side < 2; ++side) {
                const Handle(Geom_Surface)& cylinder = side == 0 ? inner : outer;
                std::optional<BRepBuilderAPI_MakeFace> face;
                for (std::size_t l = 0; l < loops.size(); ++l) {
                    const auto& loop = loops[l];
                    if (loop.size() < 2 || (loop.size() < 3 && arcs == nullptr)) {
                        return {};
                    }
                    BRepBuilderAPI_MakeWire wire;
                    std::vector<TopoDS_Edge> edges;
                    for (std::size_t i = 0; i < loop.size(); ++i) {
                        const auto& p = loop[i];
                        const auto& q = loop[(i + 1) % loop.size()];
                        if (std::hypot(q[0] - p[0], q[1] - p[1]) < 1e-9) {
                            return {};
                        }
                        if (marks[l].empty()) {
                            marks[l].assign(loop.size(), 0.0);
                            for (std::size_t k = 0; arcs != nullptr && l < arcs->size() && k < loop.size() && k < (*arcs)[l].size(); ++k) {
                                marks[l][k] = (*arcs)[l][k][4];
                            }
                        }
                        const double mark = marks[l][i];
                        if (mark >= 2.0) {
                            // A run of short sides that follow one smooth line: one side, drawn through their corners.
                            std::size_t last = i;
                            while (last + 1 < loop.size() && marks[l][last + 1] == mark) {
                                ++last;
                            }
                            // (Spaced by how far apart the corners lie on the sheet, not by the
                            // numbers of the map: an angle round the axis counts for its radius.)
                            const double roundStep = kind == RolledOn::Kind::Ring ? on->major : radius;
                            const double alongStep = kind == RolledOn::Kind::Ring ? radius + std::abs(thickness) / 2.0 : 1.0;
                            const auto apart = [&](const std::array<double, 2>& a, const std::array<double, 2>& b) {
                                return std::hypot((b[0] - a[0]) * roundStep, (b[1] - a[1]) * alongStep);
                            };
                            // Corners that all but lie on each other would make the line swing: of
                            // such, one. And the line must stay by the short sides it stands for;
                            // where it does not (it swings out between two corners), they stay.
                            std::vector<std::array<double, 2>> corners;
                            for (std::size_t k = i; k <= last + 1; ++k) {
                                const auto& at = loop[k % loop.size()];
                                if (k == i || k == last + 1 || apart(corners.back(), at) > 0.03) {
                                    if (k == last + 1 && corners.size() > 1 && apart(corners.back(), at) < 0.03) {
                                        corners.pop_back();
                                    }
                                    corners.push_back(at);
                                }
                            }
                            const int count = static_cast<int>(corners.size());
                            Handle(Geom2d_BSplineCurve) fitted;
                            if (count >= 3) {
                                Handle(TColgp_HArray1OfPnt2d) through = new TColgp_HArray1OfPnt2d(1, count);
                                Handle(TColStd_HArray1OfReal) spaced = new TColStd_HArray1OfReal(1, count);
                                double gone = 0.0;
                                for (int k = 0; k < count; ++k) {
                                    gone += k > 0 ? apart(corners[static_cast<std::size_t>(k) - 1], corners[static_cast<std::size_t>(k)]) : 0.0;
                                    through->SetValue(k + 1, gp_Pnt2d(corners[static_cast<std::size_t>(k)][0], corners[static_cast<std::size_t>(k)][1]));
                                    spaced->SetValue(k + 1, gone);
                                }
                                Geom2dAPI_Interpolate fit(through, spaced, Standard_False, 1e-9);
                                fit.Perform();
                                if (fit.IsDone()) {
                                    fitted = fit.Curve();
                                    for (int k = 1; k < count && !fitted.IsNull(); ++k) {
                                        const auto& a = corners[static_cast<std::size_t>(k) - 1];
                                        const auto& b = corners[static_cast<std::size_t>(k)];
                                        for (const double part : {0.25, 0.5, 0.75}) {
                                            if (fitted.IsNull()) {
                                                break;  // already found too far from its corners
                                            }
                                            const gp_Pnt2d on2 = fitted->Value(spaced->Value(k) + (spaced->Value(k + 1) - spaced->Value(k)) * part);
                                            const std::array<double, 2> straight = {a[0] + (b[0] - a[0]) * part, a[1] + (b[1] - a[1]) * part};
                                            if (!fitted.IsNull() && apart(straight, {on2.X(), on2.Y()}) > 0.012) {
                                                fitted.Nullify();
                                            }
                                        }
                                    }
                                }
                            }
                            if (fitted.IsNull()) {
                                // As they are, then: each short side by itself.
                                for (std::size_t k = i; k <= last; ++k) {
                                    marks[l][k] = 0.0;
                                }
                                --i;
                                continue;
                            }
                            const Handle(Geom2d_Curve) line(fitted);
                            BRepBuilderAPI_MakeEdge made(line, cylinder);
                            if (!made.IsDone()) {
                                return {};
                            }
                            TopoDS_Edge edge = made.Edge();
                            BRepLib::BuildCurves3d(edge);
                            edges.push_back(edge);
                            wire.Add(edge);
                            for (; i < last; ++i) {
                                edges.push_back(TopoDS_Edge());  // its place in the list: part of the side before
                            }
                            continue;
                        }
                        const std::array<double, 5>* arc =
                            mark != 0.0 && mark < 2.0 && (*arcs)[l][i][2] > 1e-9 && (*arcs)[l][i][3] > 1e-9 ? &(*arcs)[l][i] : nullptr;
                        if (arc != nullptr) {
                            // A round side: a piece of an ellipse on the cylinder's own map.
                            const bool wide = (*arc)[2] >= (*arc)[3];
                            const gp_Ax22d axes(gp_Pnt2d((*arc)[0], (*arc)[1]), wide ? gp_Dir2d(1.0, 0.0) : gp_Dir2d(0.0, 1.0),
                                                (*arc)[4] > 0.0);
                            const Handle(Geom2d_Ellipse) whole =
                                new Geom2d_Ellipse(axes, std::max((*arc)[2], (*arc)[3]), std::min((*arc)[2], (*arc)[3]));
                            const double first = ElCLib::Parameter(whole->Elips2d(), gp_Pnt2d(p[0], p[1]));
                            double last = ElCLib::Parameter(whole->Elips2d(), gp_Pnt2d(q[0], q[1]));
                            if (last <= first + 1e-12) {
                                last += 2.0 * M_PI;
                            }
                            const Handle(Geom2d_TrimmedCurve) piece = new Geom2d_TrimmedCurve(whole, first, last);
                            BRepBuilderAPI_MakeEdge made(piece, cylinder);
                            if (!made.IsDone()) {
                                return {};
                            }
                            TopoDS_Edge edge = made.Edge();
                            BRepLib::BuildCurves3d(edge);
                            edges.push_back(edge);
                            wire.Add(edge);
                            continue;
                        }
                        if (loop.size() < 3 && arcs == nullptr) {
                            return {};
                        }
                        const Handle(Geom2d_TrimmedCurve) line =
                            GCE2d_MakeSegment(gp_Pnt2d(p[0], p[1]), gp_Pnt2d(q[0], q[1])).Value();
                        TopoDS_Edge edge = BRepBuilderAPI_MakeEdge(line, cylinder).Edge();
                        // Straight along the axis it is a line, straight round it an arc of a circle:
                        // given as such, so that whatever reads the body later knows them. (Round a
                        // bend that runs round the axis, a side at one place round the axis is an
                        // arc of the bend's own circle.)
                        const gp_Pnt from = cylinder->Value(p[0], p[1]);
                        const gp_Pnt to = cylinder->Value(q[0], q[1]);
                        if (std::abs(p[0] - q[0]) < 1e-12 && kind != RolledOn::Kind::Ring) {
                            const Handle(Geom_Line) straight = new Geom_Line(from, gp_Dir(gp_Vec(from, to)));
                            BRep_Builder().UpdateEdge(edge, straight, 1e-7);
                        } else if (std::abs(p[0] - q[0]) < 1e-12) {
                            const gp_Vec out = gp_Vec(system.XDirection()) * std::cos(p[0]) + gp_Vec(system.YDirection()) * std::sin(p[0]);
                            const gp_Pnt middle = system.Location().Translated(out * on->major);
                            const gp_Vec turn = gp_Vec(middle, from).Crossed(gp_Vec(middle, to));
                            if (turn.Magnitude() > 1e-9 * (1.0 + from.Distance(to))) {
                                const Handle(Geom_Circle) circle =
                                    new Geom_Circle(gp_Ax2(middle, gp_Dir(turn), gp_Dir(gp_Vec(middle, from))), middle.Distance(from));
                                BRep_Builder().UpdateEdge(edge, circle, 1e-7);
                            } else {
                                BRepLib::BuildCurves3d(edge);
                            }
                        } else if (std::abs(p[1] - q[1]) < 1e-12 && fromAxis(from) > 1e-9) {
                            const gp_Pnt middle = system.Location().Translated(
                                gp_Vec(system.Direction()) * gp_Vec(system.Location(), from).Dot(gp_Vec(system.Direction())));
                            const gp_Dir round = q[0] > p[0] ? system.Direction() : system.Direction().Reversed();
                            const Handle(Geom_Circle) circle =
                                new Geom_Circle(gp_Ax2(middle, round, gp_Dir(gp_Vec(middle, from))), fromAxis(from));
                            BRep_Builder().UpdateEdge(edge, circle, 1e-7);
                        } else {
                            BRepLib::BuildCurves3d(edge);
                        }
                        edges.push_back(edge);
                        wire.Add(edge);
                    }
                    if (!wire.IsDone()) {
                        return {};
                    }
                    if (!face) {
                        face.emplace(cylinder, wire.Wire(), Standard_True);
                    } else {
                        face->Add(wire.Wire());
                    }
                    rims[side].push_back(std::move(edges));
                }
                if (!face || !face->IsDone()) {
                    return {};
                }
                sewing.Add(face->Face());
            }
            for (std::size_t l = 0; l < rims[0].size(); ++l) {
                for (std::size_t i = 0; i < rims[0][l].size(); ++i) {
                    // A side that runs straight along the axis or straight round it is flat.
                    if (rims[0][l][i].IsNull()) {
                        continue;  // part of a smooth side that began before
                    }
                    const auto& p = loops[l][i];
                    const auto& q = loops[l][(i + 1) % loops[l].size()];
                    const double mark = l < marks.size() && i < marks[l].size() ? marks[l][i] : 0.0;
                    const bool round = mark >= 2.0 || (mark != 0.0 && (*arcs)[l][i][2] > 1e-9 && (*arcs)[l][i][3] > 1e-9);
                    TopoDS_Face side;
                    // (Of a tube; of a ring or a cone only a side at one place round the axis.)
                    if (!round && (std::abs(p[0] - q[0]) < 1e-12 ||
                                   (std::abs(p[1] - q[1]) < 1e-12 && kind == RolledOn::Kind::Tube))) {
                        const auto ends = [](const TopoDS_Edge& edge) {
                            return std::pair<gp_Pnt, gp_Pnt>{BRep_Tool::Pnt(TopExp::FirstVertex(edge, Standard_True)),
                                                             BRep_Tool::Pnt(TopExp::LastVertex(edge, Standard_True))};
                        };
                        const auto in = ends(rims[0][l][i]);
                        const auto out = ends(rims[1][l][i]);
                        BRepBuilderAPI_MakeWire round;
                        round.Add(rims[0][l][i]);
                        round.Add(BRepBuilderAPI_MakeEdge(in.second, out.second).Edge());
                        round.Add(rims[1][l][i]);
                        round.Add(BRepBuilderAPI_MakeEdge(out.first, in.first).Edge());
                        if (round.IsDone()) {
                            BRepBuilderAPI_MakeFace flat(round.Wire(), Standard_True);
                            if (flat.IsDone()) {
                                side = flat.Face();
                            }
                        }
                    }
                    if (side.IsNull() && !round && std::abs(p[1] - q[1]) < 1e-12 && kind != RolledOn::Kind::Tube) {
                        // A side at one height of a ring or a cone: the straight line across the
                        // sheet there, turned about the axis - a piece of a tube, a cone or a flat
                        // ring, and known as such to what meets it (the plate's own edge, the
                        // next piece of the wall).
                        const gp_Pnt in = inner->Value(p[0], p[1]), out = outer->Value(p[0], p[1]);
                        if (in.Distance(out) > 1e-9) {
                            const gp_Ax1 about(system.Location(),
                                               q[0] > p[0] ? system.Direction() : system.Direction().Reversed());
                            BRepPrimAPI_MakeRevol turned(BRepBuilderAPI_MakeEdge(in, out).Edge(), about, std::abs(q[0] - p[0]));
                            if (turned.IsDone()) {
                                for (TopExp_Explorer faces(turned.Shape(), TopAbs_FACE); faces.More(); faces.Next()) {
                                    side = TopoDS::Face(faces.Current());
                                    break;
                                }
                            }
                        }
                    }
                    if (side.IsNull()) {
                        side = BRepFill::Face(rims[0][l][i], rims[1][l][i]);
                    }
                    if (side.IsNull()) {
                        return {};
                    }
                    sewing.Add(side);
                }
            }
            sewing.Perform();
            const TopoDS_Shape sewn = sewing.SewedShape();
            if (sewn.IsNull()) {
                return {};
            }
            BRep_Builder builder;
            TopoDS_Compound all;
            builder.MakeCompound(all);
            int solids = 0;
            TopoDS_Shape last;
            for (TopExp_Explorer it(sewn, TopAbs_SHELL); it.More(); it.Next()) {
                BRepBuilderAPI_MakeSolid maker(TopoDS::Shell(it.Current()));
                if (!maker.IsDone()) {
                    return {};
                }
                TopoDS_Shape solid = maker.Solid();
                GProp_GProps mass;
                BRepGProp::VolumeProperties(solid, mass);
                if (mass.Mass() < 0.0) {
                    solid.Reverse();
                }
                builder.Add(all, solid);
                last = solid;
                ++solids;
            }
            if (solids == 0) {
                return {};
            }
            return wrap(solids == 1 ? last : TopoDS_Shape(all));
        } catch (const Standard_Failure&) {
            return {};
        }
    }

    Shape cutAtHelicoid(const Shape& body, const std::array<double, 3>& centre, const std::array<double, 3>& axis,
                        const std::array<double, 3>& start, double within, double reach, double turn, double z0,
                        double z1, bool keepAbove) override {
        if (body.isNull() || within <= 0.0 || reach <= within || turn <= 1e-9 || std::abs(z1 - z0) < 1e-9) {
            return {};
        }
        try {
            // A little more of it than the bend turns, so that it cuts right through.
            const double more = std::min(0.3, (2.0 * M_PI - 0.2 - turn) / 2.0);
            if (more <= 0.0) {
                return {};
            }
            const double slope = (z1 - z0) / turn;
            const double low = z0 - slope * more, high = z1 + slope * more;
            const gp_Pnt origin(centre[0], centre[1], centre[2]);
            const gp_Dir along(axis[0], axis[1], axis[2]);
            gp_Vec first(start[0], start[1], start[2]);
            first.Rotate(gp_Ax1(origin, along), -more);
            const gp_Ax3 system(origin, along, gp_Dir(first));
            // Between two helices that rise alike. (Not from the axis itself: pulled along the
            // axis, that edge would make no face.)
            const Handle(Geom2d_TrimmedCurve) rising =
                GCE2d_MakeSegment(gp_Pnt2d(0.0, low), gp_Pnt2d(turn + 2.0 * more, high)).Value();
            const auto helixAt = [&](double radius) {
                const Handle(Geom_CylindricalSurface) cylinder = new Geom_CylindricalSurface(system, radius);
                TopoDS_Edge edge = BRepBuilderAPI_MakeEdge(rising, cylinder).Edge();
                BRepLib::BuildCurves3d(edge);
                return edge;
            };
            const TopoDS_Face helicoid = BRepFill::Face(helixAt(within), helixAt(reach));
            if (helicoid.IsNull()) {
                return {};
            }
            const double far = 2.0e3 + std::abs(low) + std::abs(high);
            BRepPrimAPI_MakePrism away(helicoid, gp_Vec(along) * (keepAbove ? -far : far));
            if (!away.IsDone()) {
                return {};
            }
            // Pulled against the way the face looks, the solid comes out inside out.
            TopoDS_Shape tool = away.Shape();
            GProp_GProps mass;
            BRepGProp::VolumeProperties(tool, mass);
            if (mass.Mass() < 0.0) {
                tool.Reverse();
            }
            BRepAlgoAPI_Cut cut(unwrap(body), tool);
            if (!cut.IsDone() || cut.Shape().IsNull()) {
                return {};
            }
            return wrap(cut.Shape());
        } catch (const Standard_Failure&) {
            return {};
        }
    }

    Shape cupOf(const Shape& solid, const std::array<double, 3>& point, const std::array<double, 3>& normal,
                double thickness) override {
        if (solid.isNull() || thickness <= 0.0) {
            return {};
        }
        try {
            const TopoDS_Shape& occ = unwrap(solid);
            const gp_Pnt through(point[0], point[1], point[2]);
            const gp_Dir square(normal[0], normal[1], normal[2]);
            TopTools_ListOfShape open;
            for (TopExp_Explorer it(occ, TopAbs_FACE); it.More(); it.Next()) {
                const BRepAdaptor_Surface surface(TopoDS::Face(it.Current()));
                if (surface.GetType() == GeomAbs_Plane && surface.Plane().Distance(through) < 1e-6 &&
                    surface.Plane().Axis().Direction().IsParallel(square, 1e-9)) {
                    open.Append(it.Current());
                }
            }
            if (open.IsEmpty()) {
                return {};
            }
            for (const GeomAbs_JoinType join : {GeomAbs_Intersection, GeomAbs_Arc}) {
                try {
                    BRepOffsetAPI_MakeThickSolid maker;
                    maker.MakeThickSolidByJoin(occ, open, thickness, 1e-6, BRepOffset_Skin, Standard_False,
                                               Standard_False, join);
                    maker.Build();
                    if (maker.IsDone() && !maker.Shape().IsNull()) {
                        GProp_GProps mass;
                        BRepGProp::VolumeProperties(maker.Shape(), mass);
                        if (mass.Mass() > 1e-9) {
                            return wrap(maker.Shape());
                        }
                    }
                } catch (const Standard_Failure&) {
                }
            }
            return {};
        } catch (const Standard_Failure&) {
            return {};
        }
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

    int solids(const Shape& shape) override {
        if (shape.isNull()) {
            return 0;
        }
        int count = 0;
        try {
            for (TopExp_Explorer each(unwrap(shape), TopAbs_SOLID); each.More(); each.Next()) {
                ++count;
            }
        } catch (const Standard_Failure&) {
        }
        return count;
    }

    bool partAt(const Shape& shape, const std::vector<std::array<double, 3>>& points, Shape& with, Shape& rest) override {
        with = {};
        rest = {};
        if (shape.isNull()) {
            return false;
        }
        try {
            BRep_Builder builder;
            TopoDS_Compound held, others;
            builder.MakeCompound(held);
            builder.MakeCompound(others);
            int heldCount = 0, otherCount = 0;
            TopoDS_Shape oneHeld, oneOther;
            for (TopExp_Explorer solids(unwrap(shape), TopAbs_SOLID); solids.More(); solids.Next()) {
                bool holds = false;
                for (const auto& point : points) {
                    BRepClass3d_SolidClassifier classifier(solids.Current(), gp_Pnt(point[0], point[1], point[2]), 1e-6);
                    if (classifier.State() == TopAbs_IN || classifier.State() == TopAbs_ON) {
                        holds = true;
                        break;
                    }
                }
                if (holds) {
                    builder.Add(held, solids.Current());
                    oneHeld = solids.Current();
                    ++heldCount;
                } else {
                    builder.Add(others, solids.Current());
                    oneOther = solids.Current();
                    ++otherCount;
                }
            }
            if (heldCount + otherCount == 0) {
                return false;
            }
            if (heldCount > 0) {
                with = wrap(heldCount == 1 ? oneHeld : TopoDS_Shape(held), colorsOf(shape));
            }
            if (otherCount > 0) {
                rest = wrap(otherCount == 1 ? oneOther : TopoDS_Shape(others), colorsOf(shape));
            }
            return true;
        } catch (const Standard_Failure&) {
            return false;
        }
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

    // The outlines of where 'cutter' (a face) goes through 'solid', flattened by 'flat'.
    template <typename Flat>
    static void cutLoops(const TopoDS_Shape& solid, const TopoDS_Shape& cutter, const Flat& flat, double step,
                         std::vector<std::vector<std::array<double, 2>>>& loops) {
        bool done = false;
        const TopoDS_Shape common = keepingInputs<BRepAlgoAPI_Common>(solid, cutter, done);
        if (!done) {
            return;
        }
        for (TopExp_Explorer faces(common, TopAbs_FACE); faces.More(); faces.Next()) {
            const TopoDS_Face& face = TopoDS::Face(faces.Current());
            for (TopExp_Explorer wires(face, TopAbs_WIRE); wires.More(); wires.Next()) {
                std::vector<std::array<double, 2>> loop;
                for (BRepTools_WireExplorer walk(TopoDS::Wire(wires.Current()), face); walk.More(); walk.Next()) {
                    const TopoDS_Edge& edge = walk.Current();
                    if (BRep_Tool::Degenerated(edge)) {
                        continue;
                    }
                    BRepAdaptor_Curve curve(edge);
                    const bool reversed = edge.Orientation() == TopAbs_REVERSED;
                    std::vector<gp_Pnt> points;
                    if (curve.GetType() == GeomAbs_Line) {
                        points = {curve.Value(curve.FirstParameter()), curve.Value(curve.LastParameter())};
                    } else {
                        GCPnts_TangentialDeflection sample(curve, 0.1, step);
                        for (int i = 1; i <= sample.NbPoints(); ++i) {
                            points.push_back(sample.Value(i));
                        }
                    }
                    if (reversed) {
                        std::reverse(points.begin(), points.end());
                    }
                    for (std::size_t i = 0; i + 1 < points.size(); ++i) {
                        loop.push_back(flat(points[i]));
                    }
                }
                if (loop.size() >= 3) {
                    loops.push_back(std::move(loop));
                }
            }
        }
    }

    std::optional<SectionCut> sectionCutPath(const Shape& shape, const std::vector<std::array<double, 3>>& path,
                                             const std::array<double, 3>& depth, const std::array<double, 3>& eye,
                                             const std::array<double, 3>& right, double tolerance) override {
        if (shape.isNull() || path.size() < 2) {
            return std::nullopt;
        }
        if (path.size() == 2) {
            return sectionCut(shape, path[0], eye, right, tolerance);
        }
        try {
            const TopoDS_Shape occ = unwrap(shape);
            const gp_Dir normal(eye[0], eye[1], eye[2]);
            const gp_Dir across(right[0], right[1], right[2]);
            const gp_Dir up = normal.Crossed(across);
            const gp_Vec deep(gp_Dir(depth[0], depth[1], depth[2]));
            Bnd_Box box;
            BRepBndLib::Add(occ, box);
            if (box.IsVoid()) {
                return std::nullopt;
            }
            std::vector<gp_Pnt> points;
            double reach = 0.0;
            for (const auto& p : path) {
                const gp_Pnt at(p[0], p[1], p[2]);
                if (points.empty() || points.back().Distance(at) > 1e-7) {
                    points.push_back(at);
                    reach = std::max(reach, gp_Vec(gp_Pnt(0, 0, 0), at).Magnitude());
                }
            }
            if (points.size() < 2) {
                return std::nullopt;
            }
            const gp_Pnt low = box.CornerMin(), high = box.CornerMax();
            reach = std::max({reach, gp_Vec(gp_Pnt(0, 0, 0), low).Magnitude(), gp_Vec(gp_Pnt(0, 0, 0), high).Magnitude()});
            const double size = (low.Distance(high) + reach) * 2.0 + 10.0;
            const gp_Vec first = gp_Vec(points[0], points[1]).Normalized();
            const gp_Vec last = gp_Vec(points[points.size() - 2], points.back()).Normalized();
            // What comes off: everything on the viewer's side of the stepped line, through and through.
            const gp_Vec towards(normal);
            std::vector<gp_Pnt> outline;
            const auto push = [&](const gp_Pnt& p) {
                if (outline.empty() || outline.back().Distance(p) > 1e-7) {
                    outline.push_back(p);
                }
            };
            const gp_Pnt startFar = points.front().Translated(first * -size);
            const gp_Pnt endFar = points.back().Translated(last * size);
            push(startFar);
            for (const gp_Pnt& p : points) {
                push(p);
            }
            push(endFar);
            push(endFar.Translated(towards * size));
            push(startFar.Translated(towards * size));
            BRepBuilderAPI_MakePolygon polygon;
            for (const gp_Pnt& p : outline) {
                polygon.Add(p.Translated(deep * -size));
            }
            polygon.Close();
            if (!polygon.IsDone()) {
                return std::nullopt;
            }
            BRepBuilderAPI_MakeFace base(polygon.Wire(), true);
            if (!base.IsDone()) {
                return std::nullopt;
            }
            const TopoDS_Shape block = BRepPrimAPI_MakePrism(base.Face(), deep * (2.0 * size)).Shape();
            SectionCut out;
            bool done = false;
            const TopoDS_Shape rest = keepingInputs<BRepAlgoAPI_Cut>(occ, block, done);
            if (!done) {
                return std::nullopt;
            }
            out.rest = wrap(rest);
            const auto flat = [&](const gp_Pnt& p) {
                const gp_Vec v(gp_Pnt(0, 0, 0), p);
                return std::array<double, 2>{v.Dot(gp_Vec(across)), v.Dot(gp_Vec(up))};
            };
            // The stretches that cut: the ones running the way the first does.
            std::vector<TopoDS_Shape> cutters;
            for (std::size_t i = 0; i + 1 < points.size(); ++i) {
                const gp_Vec along(points[i], points[i + 1]);
                const double length = along.Magnitude();
                if (length < 1e-9 || along.Normalized().Crossed(first).Magnitude() > 1e-6) {
                    continue;
                }
                const gp_Dir x(along);
                const gp_Pln plane(gp_Ax3(points[i], normal, x));
                const double from = i == 0 ? -size : 0.0;
                const double to = i + 2 == points.size() ? length + size : length;
                cutters.push_back(BRepBuilderAPI_MakeFace(plane, from, to, -size, size).Face());
            }
            const double step = std::max(tolerance, 1e-3);
            for (TopExp_Explorer solids(occ, TopAbs_SOLID); solids.More(); solids.Next()) {
                std::vector<std::vector<std::array<double, 2>>> loops;
                for (const TopoDS_Shape& cutter : cutters) {
                    cutLoops(solids.Current(), cutter, flat, step, loops);
                }
                out.faces.push_back(std::move(loops));
            }
            return out;
        } catch (const Standard_Failure&) {
            return std::nullopt;
        }
    }

    std::optional<SectionCut> sectionCutAligned(const Shape& shape, const std::array<double, 3>& firstEnd,
                                                const std::array<double, 3>& centre, const std::array<double, 3>& secondEnd,
                                                const std::array<double, 3>& depth, const std::array<double, 3>& eye,
                                                const std::array<double, 3>& right, double tolerance) override {
        if (shape.isNull()) {
            return std::nullopt;
        }
        try {
            const TopoDS_Shape occ = unwrap(shape);
            const gp_Pnt c(centre[0], centre[1], centre[2]);
            const gp_Vec toFirst(c, gp_Pnt(firstEnd[0], firstEnd[1], firstEnd[2]));
            const gp_Vec toSecond(c, gp_Pnt(secondEnd[0], secondEnd[1], secondEnd[2]));
            if (toFirst.Magnitude() < 1e-9 || toSecond.Magnitude() < 1e-9) {
                return std::nullopt;
            }
            const gp_Vec a = toFirst.Normalized(), b = toSecond.Normalized();
            if (a.Dot(b) < -1.0 + 1e-9 || a.Dot(b) > 1.0 - 1e-9) {
                // In one line: a plain section.
                return sectionCut(shape, centre, eye, right, tolerance);
            }
            const gp_Dir deepDir(depth[0], depth[1], depth[2]);
            const gp_Vec deep(deepDir);
            const gp_Dir normal(eye[0], eye[1], eye[2]);
            const gp_Dir across(right[0], right[1], right[2]);
            const gp_Dir up = normal.Crossed(across);
            const gp_Vec look1 = gp_Vec(normal) * -1.0;
            // The turn taking the second leg into line with the first (b onto -a) about the axis.
            const gp_Vec minusA = a * -1.0;
            const double turn = std::atan2(minusA.Crossed(b).Dot(deep), minusA.Dot(b));
            gp_Trsf back;
            back.SetRotation(gp_Ax1(c, deepDir), -turn);
            gp_Trsf forth;
            forth.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), deepDir), turn);
            const gp_Vec look2 = look1.Transformed(forth);
            Bnd_Box box;
            BRepBndLib::Add(occ, box);
            if (box.IsVoid()) {
                return std::nullopt;
            }
            const gp_Pnt low = box.CornerMin(), high = box.CornerMax();
            const double reach = std::max({gp_Vec(gp_Pnt(0, 0, 0), c).Magnitude(), gp_Vec(gp_Pnt(0, 0, 0), low).Magnitude(),
                                           gp_Vec(gp_Pnt(0, 0, 0), high).Magnitude()});
            const double size = (low.Distance(high) + reach) * 2.0 + 10.0;
            // Each leg keeps what lies beyond it on its side of the line halving the angle.
            const gp_Vec middle = (a + b).Normalized();
            const auto piece = [&](const gp_Vec& leg, const gp_Vec& look) -> TopoDS_Shape {
                const gp_Vec ray = middle.Dot(look) >= 0.0 ? middle : middle * -1.0;
                BRepBuilderAPI_MakePolygon polygon;
                for (const gp_Vec& corner : {gp_Vec(0, 0, 0), leg * size, (leg + ray) * size, ray * size}) {
                    polygon.Add(c.Translated(corner + deep * -size));
                }
                polygon.Close();
                const TopoDS_Shape block =
                    BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(polygon.Wire(), true).Face(), deep * (2.0 * size)).Shape();
                bool done = false;
                return keepingInputs<BRepAlgoAPI_Common>(occ, block, done);
            };
            const TopoDS_Shape one = piece(a, look1);
            const TopoDS_Shape twoInPlace = piece(b, look2);
            const TopoDS_Shape two = BRepBuilderAPI_Transform(twoInPlace, back, true).Shape();
            BRep_Builder builder;
            TopoDS_Compound both;
            builder.MakeCompound(both);
            for (const TopoDS_Shape& part : {one, two}) {
                if (!part.IsNull()) {
                    builder.Add(both, part);
                }
            }
            SectionCut out;
            out.rest = wrap(both);
            const auto flat = [&](const gp_Pnt& p) {
                const gp_Vec v(gp_Pnt(0, 0, 0), p);
                return std::array<double, 2>{v.Dot(gp_Vec(across)), v.Dot(gp_Vec(up))};
            };
            const auto flatTurned = [&](const gp_Pnt& p) { return flat(p.Transformed(back)); };
            // The edges where the halves were split off along the line halving the angle.
            const gp_Vec split = middle.Crossed(deep).Normalized();
            const double near = std::max(tolerance, 1e-4) * 2.0;
            const auto seamsOf = [&](const TopoDS_Shape& part, const auto& flatten) {
                if (part.IsNull()) {
                    return;
                }
                for (TopExp_Explorer edges(part, TopAbs_EDGE); edges.More(); edges.Next()) {
                    const TopoDS_Edge& edge = TopoDS::Edge(edges.Current());
                    if (BRep_Tool::Degenerated(edge)) {
                        continue;
                    }
                    BRepAdaptor_Curve curve(edge);
                    std::vector<std::array<double, 2>> line;
                    bool on = true;
                    for (int i = 0; i <= 8 && on; ++i) {
                        const double t = curve.FirstParameter() + (curve.LastParameter() - curve.FirstParameter()) * i / 8.0;
                        const gp_Pnt p = curve.Value(t);
                        on = std::abs(gp_Vec(c, p).Dot(split)) < near;
                        line.push_back(flatten(p));
                    }
                    if (on) {
                        out.seams.push_back(std::move(line));
                    }
                }
            };
            const TopoDS_Face cutter1 = BRepBuilderAPI_MakeFace(gp_Pln(gp_Ax3(c, gp_Dir(look1 * -1.0), gp_Dir(a))), 0.0, size, -size, size).Face();
            const TopoDS_Face cutter2 = BRepBuilderAPI_MakeFace(gp_Pln(gp_Ax3(c, gp_Dir(look2 * -1.0), gp_Dir(b))), 0.0, size, -size, size).Face();
            seamsOf(one, flat);
            seamsOf(twoInPlace, flatTurned);
            const double step = std::max(tolerance, 1e-3);
            for (TopExp_Explorer solids(occ, TopAbs_SOLID); solids.More(); solids.Next()) {
                std::vector<std::vector<std::array<double, 2>>> loops;
                cutLoops(solids.Current(), cutter1, flat, step, loops);
                cutLoops(solids.Current(), cutter2, flatTurned, step, loops);
                out.faces.push_back(std::move(loops));
            }
            return out;
        } catch (const Standard_Failure&) {
            return std::nullopt;
        }
    }

    std::vector<core::Profile> crossSection(const Shape& shape, const core::SketchFrame& frame) override {
        std::vector<core::Profile> out;
        if (shape.isNull()) {
            return out;
        }
        try {
            const TopoDS_Shape& occ = unwrap(shape);
            const gp_Pnt origin(frame.origin[0], frame.origin[1], frame.origin[2]);
            const gp_Vec x(frame.x[0], frame.x[1], frame.x[2]), y(frame.y[0], frame.y[1], frame.y[2]);
            Bnd_Box box;
            BRepBndLib::Add(occ, box);
            if (box.IsVoid()) {
                return out;
            }
            const double size = std::sqrt(box.SquareExtent()) * 2.0 + 10.0 + 2.0 * std::max(origin.Distance(box.CornerMin()), origin.Distance(box.CornerMax()));
            const TopoDS_Face plane = BRepBuilderAPI_MakeFace(gp_Pln(gp_Ax3(origin, gp_Dir(x.Crossed(y)), gp_Dir(x))), -size, size, -size, size).Face();
            bool done = false;
            TopoDS_Shape cut = keepingInputs<BRepAlgoAPI_Common>(plane, occ, done);
            if (!done || cut.IsNull()) {
                return out;
            }
            ShapeUpgrade_UnifySameDomain same(cut, true, true, false);
            same.Build();
            if (!same.Shape().IsNull()) {
                cut = same.Shape();
            }
            const auto flat = [&](const gp_Pnt& p) {
                const gp_Vec from(origin, p);
                return core::Point2{from.Dot(x), from.Dot(y)};
            };
            for (TopExp_Explorer at(cut, TopAbs_FACE); at.More(); at.Next()) {
                const TopoDS_Face face = TopoDS::Face(at.Current());
                const TopoDS_Wire outer = BRepTools::OuterWire(face);
                core::Profile profile;
                for (TopExp_Explorer wires(face, TopAbs_WIRE); wires.More(); wires.Next()) {
                    const TopoDS_Wire wire = TopoDS::Wire(wires.Current());
                    core::Loop loop;
                    for (BRepTools_WireExplorer edges(wire, face); edges.More(); edges.Next()) {
                        const TopoDS_Edge edge = edges.Current();
                        BRepAdaptor_Curve curve(edge);
                        const bool back = edge.Orientation() == TopAbs_REVERSED;
                        const double from = back ? curve.LastParameter() : curve.FirstParameter(), to = back ? curve.FirstParameter() : curve.LastParameter();
                        const core::Point2 a = flat(curve.Value(from)), b = flat(curve.Value(to));
                        core::LoopEdge made;
                        if (curve.GetType() == GeomAbs_Circle) {
                            const core::Point2 centre = flat(curve.Circle().Location());
                            if (std::hypot(b.x - a.x, b.y - a.y) < 1e-6) {
                                loop.isCircle = true;
                                loop.center = centre;
                                loop.radius = curve.Circle().Radius();
                                break;
                            }
                            const core::Point2 middle = flat(curve.Value((from + to) / 2.0));
                            made.isArc = true;
                            made.center = centre;
                            // The way round it goes: from a over the middle.
                            const double turn = std::remainder(std::atan2(middle.y - centre.y, middle.x - centre.x) - std::atan2(a.y - centre.y, a.x - centre.x), 2.0 * M_PI);
                            made.counterClockwise = turn > 0.0;
                        } else if (curve.GetType() != GeomAbs_Line) {
                            GCPnts_QuasiUniformDeflection points(curve, 0.05);
                            if (points.IsDone()) {
                                for (int i = 1; i < points.NbPoints(); ++i) {
                                    const double u = points.Parameter(back ? points.NbPoints() + 1 - i : i);
                                    loop.points.push_back(flat(curve.Value(u)));
                                    loop.edges.push_back({});
                                }
                                continue;
                            }
                        }
                        loop.points.push_back(a);
                        loop.edges.push_back(made);
                    }
                    if (!loop.isCircle && loop.points.size() < 2) {
                        continue;
                    }
                    if (wire.IsSame(outer)) {
                        profile.outer = std::move(loop);
                    } else {
                        profile.holes.push_back(std::move(loop));
                    }
                }
                if (profile.outer.isCircle || !profile.outer.points.empty()) {
                    out.push_back(std::move(profile));
                }
            }
        } catch (const Standard_Failure&) {
            out.clear();
        }
        return out;
    }

    std::optional<SectionCut> sectionCut(const Shape& shape, const std::array<double, 3>& point,
                                         const std::array<double, 3>& eye, const std::array<double, 3>& right,
                                         double tolerance) override {
        if (shape.isNull()) {
            return std::nullopt;
        }
        try {
            const TopoDS_Shape occ = unwrap(shape);
            const gp_Dir normal(eye[0], eye[1], eye[2]);
            const gp_Dir across(right[0], right[1], right[2]);
            const gp_Dir up = normal.Crossed(across);
            const gp_Pnt origin(point[0], point[1], point[2]);
            const gp_Pln plane(origin, normal);
            Bnd_Box box;
            BRepBndLib::Add(occ, box);
            if (box.IsVoid()) {
                return std::nullopt;
            }
            // Wide enough to reach past the shape wherever it lies from the point.
            const gp_Pnt low = box.CornerMin(), high = box.CornerMax();
            const double size = std::sqrt(box.SquareExtent()) * 2.0 + 10.0 +
                                2.0 * std::max(origin.Distance(low), origin.Distance(high));
            const TopoDS_Face cutter = BRepBuilderAPI_MakeFace(plane, -size, size, -size, size).Face();
            // Behind the plane: the side away from the viewer.
            const gp_Pnt behind = origin.Translated(gp_Vec(normal) * -1.0);
            const TopoDS_Solid half = BRepPrimAPI_MakeHalfSpace(cutter, behind).Solid();
            SectionCut out;
            bool done = false;
            const TopoDS_Shape rest = keepingInputs<BRepAlgoAPI_Common>(occ, half, done);
            if (!done) {
                return std::nullopt;
            }
            out.rest = wrap(rest);
            const auto flat = [&](const gp_Pnt& p) {
                const gp_Vec v(origin, p);
                return std::array<double, 2>{v.Dot(gp_Vec(across)) + gp_Vec(gp_Pnt(0, 0, 0), origin).Dot(gp_Vec(across)),
                                             v.Dot(gp_Vec(up)) + gp_Vec(gp_Pnt(0, 0, 0), origin).Dot(gp_Vec(up))};
            };
            const double step = std::max(tolerance, 1e-3);
            for (TopExp_Explorer solids(occ, TopAbs_SOLID); solids.More(); solids.Next()) {
                std::vector<std::vector<std::array<double, 2>>> loops;
                cutLoops(solids.Current(), cutter, flat, step, loops);
                out.faces.push_back(std::move(loops));
            }
            return out;
        } catch (const Standard_Failure&) {
            return std::nullopt;
        }
    }

    std::optional<SectionCut> brokenOutCut(const Shape& shape, const std::vector<std::array<double, 2>>& outline, double depth,
                                           const std::array<double, 3>& eye, const std::array<double, 3>& right,
                                           double tolerance) override {
        if (shape.isNull() || outline.size() < 3) {
            return std::nullopt;
        }
        try {
            const TopoDS_Shape occ = unwrap(shape);
            const gp_Dir normal(eye[0], eye[1], eye[2]);
            const gp_Dir across(right[0], right[1], right[2]);
            const gp_Dir up = normal.Crossed(across);
            Bnd_Box box;
            BRepBndLib::Add(occ, box);
            if (box.IsVoid()) {
                return std::nullopt;
            }
            // The front: the nearest corner of the box along the eye.
            double front = -1e300, back = 1e300;
            double x0, y0, z0, x1, y1, z1;
            box.Get(x0, y0, z0, x1, y1, z1);
            for (int i = 0; i < 8; ++i) {
                const gp_Pnt c(i & 1 ? x1 : x0, i & 2 ? y1 : y0, i & 4 ? z1 : z0);
                const double along = gp_Vec(c.XYZ()).Dot(gp_Vec(normal));
                front = std::max(front, along);
                back = std::min(back, along);
            }
            const double at = front - std::max(depth, 1e-3);
            const auto point = [&](const std::array<double, 2>& p, double level) {
                return gp_Pnt(gp_XYZ(across.XYZ() * p[0] + up.XYZ() * p[1] + normal.XYZ() * level));
            };
            BRepBuilderAPI_MakePolygon polygon;
            for (const auto& p : outline) {
                polygon.Add(point(p, at));
            }
            polygon.Close();
            if (!polygon.IsDone()) {
                return std::nullopt;
            }
            BRepBuilderAPI_MakeFace bottom(polygon.Wire(), true);
            if (!bottom.IsDone()) {
                return std::nullopt;
            }
            const double reach = front - at + 10.0 + (front - back);
            const TopoDS_Shape prism = BRepPrimAPI_MakePrism(bottom.Face(), gp_Vec(normal) * reach).Shape();
            bool done = false;
            const TopoDS_Shape rest = keepingInputs<BRepAlgoAPI_Cut>(occ, prism, done);
            if (!done) {
                return std::nullopt;
            }
            SectionCut out;
            out.rest = wrap(rest);
            out.level = at;
            const auto flat = [&](const gp_Pnt& p) {
                return std::array<double, 2>{gp_Vec(p.XYZ()).Dot(gp_Vec(across)), gp_Vec(p.XYZ()).Dot(gp_Vec(up))};
            };
            const double step = std::max(tolerance, 1e-3);
            for (TopExp_Explorer solids(occ, TopAbs_SOLID); solids.More(); solids.Next()) {
                std::vector<std::vector<std::array<double, 2>>> loops;
                cutLoops(solids.Current(), bottom.Face(), flat, step, loops);
                out.faces.push_back(std::move(loops));
            }
            return out;
        } catch (const Standard_Failure&) {
            return std::nullopt;
        }
    }

    std::optional<std::array<double, 6>> boundingBox(const Shape& shape) override {
        if (shape.isNull()) {
            return std::nullopt;
        }
        Bnd_Box box;
        BRepBndLib::Add(unwrap(shape), box);
        if (box.IsVoid()) {
            return std::nullopt;
        }
        std::array<double, 6> out{};
        box.Get(out[0], out[1], out[2], out[3], out[4], out[5]);
        return out;
    }

    HoleProbe holeAlong(const Shape& shape, const std::array<double, 3>& point,
                        const std::array<double, 3>& direction) override {
        HoleProbe probe;
        const TopoDS_Shape occ = unwrap(shape);
        if (occ.IsNull()) {
            return probe;
        }
        const gp_Pnt o(point[0], point[1], point[2]);
        const gp_Dir d(direction[0], direction[1], direction[2]);
        const auto offLine = [&](const gp_Pnt& p) {
            const gp_Vec v(o, p);
            return (v - gp_Vec(d) * v.Dot(gp_Vec(d))).Magnitude();
        };
        for (TopExp_Explorer at(occ, TopAbs_FACE); at.More(); at.Next()) {
            const TopoDS_Face& face = TopoDS::Face(at.Current());
            BRepAdaptor_Surface surface(face, true);
            const GeomAbs_SurfaceType type = surface.GetType();
            if (type != GeomAbs_Cylinder && type != GeomAbs_Cone) {
                continue;
            }
            double u0 = 0.0, u1 = 0.0, v0 = 0.0, v1 = 0.0;
            BRepTools::UVBounds(face, u0, u1, v0, v1);
            if (u1 - u0 < M_PI - 1e-3 || std::isinf(v0) || std::isinf(v1)) {
                continue;
            }
            gp_Ax1 axis;
            double r0 = 0.0, r1 = 0.0, a0 = v0, a1 = v1;
            if (type == GeomAbs_Cylinder) {
                const gp_Cylinder cylinder = surface.Cylinder();
                axis = cylinder.Axis();
                r0 = r1 = cylinder.Radius();
            } else {
                const gp_Cone cone = surface.Cone();
                axis = cone.Axis();
                const double k = std::sin(cone.SemiAngle());
                r0 = std::abs(cone.RefRadius() + v0 * k);
                r1 = std::abs(cone.RefRadius() + v1 * k);
                a0 = v0 * std::cos(cone.SemiAngle());
                a1 = v1 * std::cos(cone.SemiAngle());
            }
            if (!axis.Direction().IsParallel(d, 1e-6) || offLine(axis.Location()) > 1e-4) {
                continue;
            }
            {
                // A hole's wall faces its axis (a shaft's or a tube's outside faces away).
                gp_Pnt at;
                gp_Vec du, dv;
                surface.D1((u0 + u1) / 2.0, (v0 + v1) / 2.0, at, du, dv);
                gp_Vec normal = du.Crossed(dv);
                if (face.Orientation() == TopAbs_REVERSED) {
                    normal.Reverse();
                }
                const gp_Vec out(o, at);
                const gp_Vec radial = out - gp_Vec(d) * out.Dot(gp_Vec(d));
                if (normal.Magnitude() < 1e-12 || radial.Magnitude() < 1e-9 || normal.Dot(radial) > 0.0) {
                    continue;
                }
            }
            const double base = gp_Vec(o, axis.Location()).Dot(gp_Vec(d));
            const double sign = axis.Direction().Dot(d) > 0.0 ? 1.0 : -1.0;
            HoleStep step;
            step.from = base + sign * a0;
            step.to = base + sign * a1;
            step.radiusFrom = r0;
            step.radiusTo = r1;
            step.cone = type == GeomAbs_Cone;
            if (step.from > step.to) {
                std::swap(step.from, step.to);
                std::swap(step.radiusFrom, step.radiusTo);
            }
            // Halves of one face (a seam) count once.
            const bool known = std::any_of(probe.steps.begin(), probe.steps.end(), [&](const HoleStep& s) {
                return std::abs(s.from - step.from) < 1e-6 && std::abs(s.to - step.to) < 1e-6 &&
                       std::abs(s.radiusFrom - step.radiusFrom) < 1e-6 && s.cone == step.cone;
            });
            if (!known) {
                probe.steps.push_back(step);
            }
        }
        if (probe.steps.empty()) {
            return probe;
        }
        std::sort(probe.steps.begin(), probe.steps.end(), [](const HoleStep& a, const HoleStep& b) {
            return a.from != b.from ? a.from < b.from : a.to < b.to;
        });
        double first = probe.steps.front().from, last = probe.steps.front().to;
        for (const HoleStep& s : probe.steps) {
            first = std::min(first, s.from);
            last = std::max(last, s.to);
        }
        const auto material = [&](double t) {
            const gp_Pnt p = o.Translated(gp_Vec(d) * t);
            for (TopExp_Explorer solids(occ, TopAbs_SOLID); solids.More(); solids.Next()) {
                BRepClass3d_SolidClassifier classifier(solids.Current(), p, 1e-6);
                if (classifier.State() == TopAbs_IN) {
                    return true;
                }
            }
            return false;
        };
        probe.openStart = !material(first - 0.05);
        probe.openEnd = !material(last + 0.05);
        return probe;
    }

    // Whether a round face meets a face next to it smoothly along one of its straight edges, as
    // a fillet does (a hole or a shaft cut by a section meets the cut at an edge).
    static bool smoothlyJoined(const TopoDS_Face& face, const TopTools_IndexedDataMapOfShapeListOfShape& facesOfEdge) {
        const auto normalAt = [](const TopoDS_Face& on, const TopoDS_Edge& edge, double t, gp_Dir& normal) {
            double first = 0.0, last = 0.0;
            const Handle(Geom2d_Curve) uv = BRep_Tool::CurveOnSurface(edge, on, first, last);
            if (uv.IsNull()) {
                return false;
            }
            const gp_Pnt2d p = uv->Value(first + (last - first) * t);
            BRepAdaptor_Surface surface(on, true);
            gp_Pnt point;
            gp_Vec du, dv;
            surface.D1(p.X(), p.Y(), point, du, dv);
            const gp_Vec n = du.Crossed(dv);
            if (n.Magnitude() < 1e-12) {
                return false;
            }
            normal = gp_Dir(n);
            return true;
        };
        for (TopExp_Explorer at(face, TopAbs_EDGE); at.More(); at.Next()) {
            const TopoDS_Edge& edge = TopoDS::Edge(at.Current());
            if (BRep_Tool::Degenerated(edge) || BRepAdaptor_Curve(edge).GetType() != GeomAbs_Line ||
                !facesOfEdge.Contains(edge)) {
                continue;
            }
            for (TopTools_ListIteratorOfListOfShape other(facesOfEdge.FindFromKey(edge)); other.More(); other.Next()) {
                const TopoDS_Face& next = TopoDS::Face(other.Value());
                if (next.IsSame(face)) {
                    continue;
                }
                gp_Dir a, b;
                if (normalAt(face, edge, 0.5, a) && normalAt(next, edge, 0.5, b) && std::abs(a.Dot(b)) > std::cos(M_PI / 180.0)) {
                    return true;
                }
            }
        }
        return false;
    }

    // The axes of round faces seen from their side (see ProjectedView::axes).
    static std::vector<ProjectedView::Axis> sideAxes(const TopoDS_Shape& occ, const std::array<double, 3>& eye,
                                                     const std::array<double, 3>& right) {
        const gp_Dir e(eye[0], eye[1], eye[2]), r(right[0], right[1], right[2]);
        const gp_Dir up = e.Crossed(r);
        struct Run {
            gp_Pnt origin;
            gp_Dir axis;
            double from, to, radius;
        };
        std::vector<Run> runs;
        TopTools_IndexedDataMapOfShapeListOfShape facesOfEdge;
        TopExp::MapShapesAndAncestors(occ, TopAbs_EDGE, TopAbs_FACE, facesOfEdge);
        for (TopExp_Explorer at(occ, TopAbs_FACE); at.More(); at.Next()) {
            const TopoDS_Face& face = TopoDS::Face(at.Current());
            BRepAdaptor_Surface surface(face, true);
            const GeomAbs_SurfaceType type = surface.GetType();
            if (type != GeomAbs_Cylinder && type != GeomAbs_Cone) {
                continue;
            }
            double u0 = 0.0, u1 = 0.0, v0 = 0.0, v1 = 0.0;
            BRepTools::UVBounds(face, u0, u1, v0, v1);
            if (u1 - u0 < 0.05) {
                continue;
            }
            if (u1 - u0 < M_PI - 1e-3 && smoothlyJoined(face, facesOfEdge)) {
                continue;  // a fillet or a round, not a piece of a hole or a shaft cut by a section
            }
            gp_Ax1 axis;
            double radius = 0.0, along = 1.0;
            if (type == GeomAbs_Cylinder) {
                const gp_Cylinder cylinder = surface.Cylinder();
                axis = cylinder.Axis();
                radius = cylinder.Radius();
            } else {
                const gp_Cone cone = surface.Cone();
                axis = cone.Axis();
                along = std::cos(cone.SemiAngle());
                radius = std::max(std::abs(cone.RefRadius() + v0 * std::sin(cone.SemiAngle())),
                                  std::abs(cone.RefRadius() + v1 * std::sin(cone.SemiAngle())));
            }
            if (std::abs(axis.Direction().Dot(e)) > 1e-6 || !(v1 > v0) || std::isinf(v0) || std::isinf(v1)) {
                continue;
            }
            runs.push_back({axis.Location(), axis.Direction(), v0 * along, v1 * along, radius});
        }
        // Coaxial runs joined where they meet or nearly do.
        std::vector<ProjectedView::Axis> out;
        std::vector<bool> used(runs.size(), false);
        for (std::size_t i = 0; i < runs.size(); ++i) {
            if (used[i]) {
                continue;
            }
            const Run& base = runs[i];
            std::vector<std::array<double, 3>> pieces{{base.from, base.to, base.radius}};
            for (std::size_t j = i + 1; j < runs.size(); ++j) {
                const Run& other = runs[j];
                if (used[j] || !other.axis.IsParallel(base.axis, 1e-6)) {
                    continue;
                }
                const gp_Vec off(base.origin, other.origin);
                const double shift = off.Dot(gp_Vec(base.axis));
                if ((off - gp_Vec(base.axis) * shift).Magnitude() > 1e-5) {
                    continue;
                }
                const double sign = other.axis.Dot(base.axis) > 0.0 ? 1.0 : -1.0;
                double a = shift + sign * other.from, b = shift + sign * other.to;
                if (a > b) {
                    std::swap(a, b);
                }
                pieces.push_back({a, b, other.radius});
                used[j] = true;
            }
            std::sort(pieces.begin(), pieces.end());
            std::vector<std::array<double, 3>> joined;
            for (const auto& piece : pieces) {
                if (!joined.empty() && piece[0] <= joined.back()[1] + 1e-6) {
                    joined.back()[1] = std::max(joined.back()[1], piece[1]);
                    joined.back()[2] = std::max(joined.back()[2], piece[2]);
                } else {
                    joined.push_back(piece);
                }
            }
            for (const auto& piece : joined) {
                const gp_Pnt a = base.origin.Translated(gp_Vec(base.axis) * piece[0]);
                const gp_Pnt b = base.origin.Translated(gp_Vec(base.axis) * piece[1]);
                ProjectedView::Axis axis;
                axis.a = {gp_Vec(a.XYZ()).Dot(gp_Vec(r)), gp_Vec(a.XYZ()).Dot(gp_Vec(up))};
                axis.b = {gp_Vec(b.XYZ()).Dot(gp_Vec(r)), gp_Vec(b.XYZ()).Dot(gp_Vec(up))};
                axis.radius = piece[2];
                out.push_back(axis);
            }
        }
        return out;
    }

    // The outlines of long round bars (rails, tubes, shafts) in a view worked out from the mesh. There
    // the two lines along a bar lie just on the rim of its own facets, so rounding hides one now and
    // then. Both are worked out here from the cylinder itself, and what the view lacks is added.
    static void addRoundOutlines(const TopoDS_Shape& occ, const std::array<double, 3>& eye, const std::array<double, 3>& right,
                                 ProjectedView& view) {
        const gp_Vec e(gp_Dir(eye[0], eye[1], eye[2])), r(gp_Dir(right[0], right[1], right[2])), up = e.Crossed(r);
        const auto seen = [&](const gp_Pnt& p) {
            const gp_Vec v(p.XYZ());
            return std::array<double, 3>{v.Dot(r), v.Dot(up), v.Dot(e)};
        };
        struct Line {
            std::array<double, 3> from, to;  // on the paper, and how near to the eye
            std::array<double, 2> out;       // away from the bar's middle, on the paper
            double radius;
        };
        std::vector<Line> lines;
        for (TopExp_Explorer at(occ, TopAbs_FACE); at.More(); at.Next()) {
            const TopoDS_Face& face = TopoDS::Face(at.Current());
            const BRepAdaptor_Surface surface(face);
            if (surface.GetType() != GeomAbs_Cylinder) {
                continue;
            }
            const gp_Cylinder round = surface.Cylinder();
            const double radius = round.Radius(), low = surface.FirstVParameter(), high = surface.LastVParameter();
            // A bore turns its face inwards: its outline is never seen from the side.
            const bool bore = (face.Orientation() == TopAbs_REVERSED) == round.Position().Direct();
            if (bore || high - low < 8.0 * radius) {
                continue;
            }
            const double x = gp_Vec(round.Position().XDirection()).Dot(e), y = gp_Vec(round.Position().YDirection()).Dot(e);
            if (std::hypot(x, y) < 0.05) {
                continue;  // seen along its axis
            }
            const BRepTopAdaptor_FClass2d inside(face, 1e-7);
            for (int side = 0; side < 2; ++side) {
                double u = std::atan2(-x, y) + side * M_PI;
                while (u < surface.FirstUParameter() - 1e-6) {
                    u += 2.0 * M_PI;
                }
                while (u > surface.LastUParameter() + 1e-6) {
                    u -= 2.0 * M_PI;
                }
                if (u < surface.FirstUParameter() - 1e-6) {
                    continue;
                }
                // Where along the bar the face is there: its ends may be cut askew.
                const auto there = [&](double v) { return inside.Perform(gp_Pnt2d(u, v)) != TopAbs_OUT; };
                const double middle = 0.5 * (low + high);
                if (!there(middle)) {
                    continue;
                }
                const auto end = [&](double far) {
                    if (there(far)) {
                        return far;
                    }
                    double in = middle, out = far;
                    for (int i = 0; i < 30; ++i) {
                        const double half = 0.5 * (in + out);
                        (there(half) ? in : out) = half;
                    }
                    return in;
                };
                gp_Pnt p;
                gp_Vec du, dv;
                surface.D1(u, middle, p, du, dv);
                const gp_Vec outward(round.Axis().Location(), p);
                const gp_Vec away = outward - gp_Vec(round.Axis().Direction()) * outward.Dot(gp_Vec(round.Axis().Direction()));
                Line line{seen(surface.Value(u, end(low))), seen(surface.Value(u, end(high))), {away.Dot(r), away.Dot(up)}, radius};
                const double size = std::hypot(line.out[0], line.out[1]);
                if (size < 1e-9 || std::hypot(line.to[0] - line.from[0], line.to[1] - line.from[1]) < 4.0 * radius) {
                    continue;
                }
                line.out = {line.out[0] / size, line.out[1] / size};
                lines.push_back(line);
            }
        }
        if (lines.empty() || lines.size() > 4000) {
            return;
        }
        std::vector<std::array<std::array<double, 3>, 3>> facets;
        for (TopExp_Explorer at(occ, TopAbs_FACE); at.More(); at.Next()) {
            TopLoc_Location where;
            const Handle(Poly_Triangulation) mesh = BRep_Tool::Triangulation(TopoDS::Face(at.Current()), where);
            if (mesh.IsNull()) {
                continue;
            }
            std::vector<std::array<double, 3>> nodes(static_cast<std::size_t>(mesh->NbNodes()));
            for (int i = 1; i <= mesh->NbNodes(); ++i) {
                nodes[static_cast<std::size_t>(i - 1)] = seen(mesh->Node(i).Transformed(where.Transformation()));
            }
            for (int i = 1; i <= mesh->NbTriangles(); ++i) {
                int a = 0, b = 0, c = 0;
                mesh->Triangle(i).Get(a, b, c);
                facets.push_back({nodes[static_cast<std::size_t>(a - 1)], nodes[static_cast<std::size_t>(b - 1)], nodes[static_cast<std::size_t>(c - 1)]});
            }
        }
        for (const Line& line : lines) {
            const double length = std::hypot(line.to[0] - line.from[0], line.to[1] - line.from[1]);
            const double dx = (line.to[0] - line.from[0]) / length, dy = (line.to[1] - line.from[1]) / length;
            const double rise = (line.to[2] - line.from[2]) / length, clear = 0.02 * line.radius;
            const auto alongOf = [&](double x, double y) { return (x - line.from[0]) * dx + (y - line.from[1]) * dy; };
            const auto offOf = [&](double x, double y) { return (x - line.from[0]) * line.out[0] + (y - line.from[1]) * line.out[1]; };
            // The stretches that need no line: behind something, or drawn already. The bar's own facets
            // lie inside it, so a line a little way out of it meets only what is another body's.
            std::vector<std::array<double, 2>> taken;
            for (const auto& facet : facets) {
                std::array<double, 3> off{};
                for (std::size_t i = 0; i < 3; ++i) {
                    off[i] = offOf(facet[i][0], facet[i][1]) - clear;
                }
                if ((off[0] > 0) == (off[1] > 0) && (off[1] > 0) == (off[2] > 0)) {
                    continue;
                }
                std::array<std::array<double, 2>, 2> met{};  // along the line, and how far in front of it
                std::size_t count = 0;
                for (std::size_t i = 0; i < 3 && count < 2; ++i) {
                    const std::size_t j = (i + 1) % 3;
                    if ((off[i] > 0) == (off[j] > 0)) {
                        continue;
                    }
                    const double t = off[i] / (off[i] - off[j]);
                    const double along = alongOf(facet[i][0] + t * (facet[j][0] - facet[i][0]), facet[i][1] + t * (facet[j][1] - facet[i][1]));
                    met[count++] = {along, facet[i][2] + t * (facet[j][2] - facet[i][2]) - (line.from[2] + along * rise) - clear};
                }
                if (count < 2 || (met[0][1] <= 0 && met[1][1] <= 0)) {
                    continue;
                }
                if ((met[0][1] > 0) != (met[1][1] > 0)) {
                    const double t = met[0][1] / (met[0][1] - met[1][1]);
                    const double turn = met[0][0] + t * (met[1][0] - met[0][0]);
                    met[met[0][1] > 0 ? 1 : 0][0] = turn;
                }
                taken.push_back({std::min(met[0][0], met[1][0]), std::max(met[0][0], met[1][0])});
            }
            for (const ProjectedEdge& edge : view.edges) {
                if (edge.kind != ProjectedEdge::Kind::Visible || edge.points.size() != 2) {
                    continue;
                }
                const auto& a = edge.points[0];
                const auto& b = edge.points[1];
                if (std::abs(offOf(a[0], a[1])) < 0.05 * line.radius && std::abs(offOf(b[0], b[1])) < 0.05 * line.radius) {
                    const double from = alongOf(a[0], a[1]), to = alongOf(b[0], b[1]);
                    taken.push_back({std::min(from, to), std::max(from, to)});
                }
            }
            std::sort(taken.begin(), taken.end());
            taken.push_back({length, length});
            double free = 0.0;
            for (const auto& [from, to] : taken) {
                const double stop = std::min(from, length);
                if (stop - free > 0.3 * line.radius) {
                    ProjectedEdge edge;
                    edge.points = {{line.from[0] + dx * free, line.from[1] + dy * free}, {line.from[0] + dx * stop, line.from[1] + dy * stop}};
                    view.edges.push_back(std::move(edge));
                }
                free = std::max(free, to);
            }
        }
    }

    ProjectedView projectEdges(const Shape& shape, const std::array<double, 3>& eye, const std::array<double, 3>& right,
                               bool hidden, bool smooth, double tolerance, int meshAbove) override {
        ProjectedView view;
        if (shape.isNull()) {
            return view;
        }
        try {
            TopoDS_Shape occ = unwrap(shape);
            int faces = 0;
            for (TopExp_Explorer at(occ, TopAbs_FACE); at.More(); at.Next()) {
                ++faces;
            }
            if (faces > 15000) {
                // A whole hall: its bolts are dots on the paper and take nearly all of the time.
                const auto across = [](const TopoDS_Shape& each) {
                    Bnd_Box box;
                    BRepBndLib::AddClose(each, box);
                    return box.IsVoid() ? 0.0 : std::sqrt(box.SquareExtent());
                };
                const double least = across(occ) / 250.0;
                TopoDS_Compound kept;
                BRep_Builder builder;
                builder.MakeCompound(kept);
                // The same body stands in many places: measured once.
                std::map<const TopoDS_TShape*, bool> known;
                int left = 0, stay = 0;
                for (TopExp_Explorer at(occ, TopAbs_SOLID); at.More(); at.Next()) {
                    const auto [entry, fresh] = known.try_emplace(at.Current().TShape().get(), false);
                    if (fresh) {
                        entry->second = across(at.Current().Located(TopLoc_Location())) >= least;
                    }
                    if (entry->second) {
                        builder.Add(kept, at.Current());
                        ++stay;
                    } else {
                        ++left;
                    }
                }
                if (left > 0 && stay > 0) {
                    occ = kept;
                    view.smallLeftOut = true;
                    faces = 0;
                    for (TopExp_Explorer at(occ, TopAbs_FACE); at.More(); at.Next()) {
                        ++faces;
                    }
                }
            }
            // Many bodies take the exact way far longer than one with as many faces: each hides all others.
            if (faces > 2000 && faces <= meshAbove) {
                int bodies = 0;
                for (TopExp_Explorer at(occ, TopAbs_SOLID); at.More(); at.Next()) {
                    ++bodies;
                }
                if (bodies > 25) {
                    meshAbove = 2000;
                }
            }
            // Bent rods one behind the other (the bars of a block, the hoops of a strip): few faces, but the
            // curves of each bend are met with those of all the others.
            if (faces > 200 && faces <= meshAbove) {
                int bodies = 0, bends = 0;
                for (TopExp_Explorer at(occ, TopAbs_SOLID); at.More(); at.Next()) {
                    ++bodies;
                }
                for (TopExp_Explorer at(occ, TopAbs_FACE); bodies > 25 && at.More(); at.Next()) {
                    const GeomAbs_SurfaceType kind = BRepAdaptor_Surface(TopoDS::Face(at.Current()), false).GetType();
                    if (kind != GeomAbs_Plane && kind != GeomAbs_Cylinder && kind != GeomAbs_Cone) {
                        ++bends;
                    }
                }
                if (bends > 40) {
                    meshAbove = 200;
                }
            }
            const gp_Ax2 axes(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(eye[0], eye[1], eye[2]), gp_Dir(right[0], right[1], right[2]));
            const HLRAlgo_Projector projector(axes);
            // The kinds of edge the projection gives, as the drawing shows them.
            std::vector<std::pair<TopoDS_Shape, ProjectedEdge::Kind>> parts;
            const auto keep = [&](const TopoDS_Shape& part, ProjectedEdge::Kind kind) {
                if (!part.IsNull()) {
                    parts.emplace_back(part, kind);
                }
            };
            if (faces > meshAbove) {
                view.fromMesh = true;
                {
                    // Views worked out side by side may mesh the same body: one at a time.
                    static std::mutex meshing;
                    const std::lock_guard<std::mutex> lock(meshing);
                    BRepMesh_IncrementalMesh mesh(occ, std::max(tolerance, 0.01), false, 0.2, true);
                }
                Handle(HLRBRep_PolyAlgo) algo = new HLRBRep_PolyAlgo();
                algo->Load(occ);
                algo->Projector(projector);
                algo->Update();
                HLRBRep_PolyHLRToShape out;
                out.Update(algo);
                keep(out.VCompound(), ProjectedEdge::Kind::Visible);
                keep(out.OutLineVCompound(), ProjectedEdge::Kind::Visible);
                if (smooth) {
                    keep(out.Rg1LineVCompound(), ProjectedEdge::Kind::Smooth);
                }
                if (hidden) {
                    keep(out.HCompound(), ProjectedEdge::Kind::Hidden);
                    keep(out.OutLineHCompound(), ProjectedEdge::Kind::Hidden);
                    if (smooth) {
                        keep(out.Rg1LineHCompound(), ProjectedEdge::Kind::HiddenSmooth);
                    }
                }
            } else {
                Handle(HLRBRep_Algo) algo = new HLRBRep_Algo();
                algo->Add(occ);
                algo->Projector(projector);
                algo->Update();
                algo->Hide();
                HLRBRep_HLRToShape out(algo);
                keep(out.VCompound(), ProjectedEdge::Kind::Visible);
                keep(out.OutLineVCompound(), ProjectedEdge::Kind::Visible);
                if (smooth) {
                    keep(out.Rg1LineVCompound(), ProjectedEdge::Kind::Smooth);
                }
                if (hidden) {
                    keep(out.HCompound(), ProjectedEdge::Kind::Hidden);
                    keep(out.OutLineHCompound(), ProjectedEdge::Kind::Hidden);
                    if (smooth) {
                        keep(out.Rg1LineHCompound(), ProjectedEdge::Kind::HiddenSmooth);
                    }
                }
            }
            double x0 = 1e300, y0 = 1e300, x1 = -1e300, y1 = -1e300;
            const auto grow = [&](double x, double y) {
                x0 = std::min(x0, x);
                y0 = std::min(y0, y);
                x1 = std::max(x1, x);
                y1 = std::max(y1, y);
            };
            const double step = std::max(tolerance, 1e-4);
            for (const auto& [part, kind] : parts) {
                for (TopExp_Explorer at(part, TopAbs_EDGE); at.More(); at.Next()) {
                    const TopoDS_Edge& edge = TopoDS::Edge(at.Current());
                    if (BRep_Tool::Degenerated(edge)) {
                        continue;
                    }
                    BRepAdaptor_Curve curve(edge);
                    const double first = curve.FirstParameter(), last = curve.LastParameter();
                    if (!(last > first)) {
                        continue;
                    }
                    ProjectedEdge out;
                    out.kind = kind;
                    if (curve.GetType() == GeomAbs_Line) {
                        const gp_Pnt a = curve.Value(first), b = curve.Value(last);
                        if (a.Distance(b) < 1e-9) {
                            continue;
                        }
                        out.points = {{a.X(), a.Y()}, {b.X(), b.Y()}};
                    } else {
                        if (curve.GetType() == GeomAbs_Circle) {
                            const gp_Circ circle = curve.Circle();
                            out.round = true;
                            out.radius = circle.Radius();
                            out.centre = {circle.Location().X(), circle.Location().Y()};
                            // The way round it runs, seen on the paper.
                            const bool counter = circle.Axis().Direction().Z() > 0.0;
                            const gp_Pnt a = curve.Value(first), b = curve.Value(last);
                            double from = std::atan2(a.Y() - out.centre[1], a.X() - out.centre[0]);
                            double to = std::atan2(b.Y() - out.centre[1], b.X() - out.centre[0]);
                            if (!counter) {
                                std::swap(from, to);
                            }
                            const double whole = 2.0 * M_PI;
                            if (last - first > whole - 1e-9) {
                                to = from + whole;
                            } else {
                                while (to <= from + 1e-12) {
                                    to += whole;
                                }
                            }
                            out.from = from;
                            out.to = to;
                        }
                        GCPnts_TangentialDeflection points(curve, 0.2, step, 2, 1e-9, 0.0);
                        for (int i = 1; i <= points.NbPoints(); ++i) {
                            const gp_Pnt p = points.Value(i);
                            out.points.push_back({p.X(), p.Y()});
                        }
                        if (out.points.size() < 2) {
                            continue;
                        }
                    }
                    for (const auto& p : out.points) {
                        grow(p[0], p[1]);
                    }
                    view.edges.push_back(std::move(out));
                }
            }
            if (x1 >= x0) {
                view.box = {x0, y0, x1, y1};
            }
            if (view.fromMesh) {
                addRoundOutlines(occ, eye, right, view);
            }
            view.axes = sideAxes(occ, eye, right);
            // A hidden edge that lies on a visible straight one (a hole's rim seen edge-on along the
            // body's outline) would only draw dashes over the line: left out.
            std::vector<const ProjectedEdge*> straight;
            for (const ProjectedEdge& edge : view.edges) {
                if (edge.kind == ProjectedEdge::Kind::Visible && !edge.round && edge.points.size() == 2) {
                    straight.push_back(&edge);
                }
            }
            if (!straight.empty() && straight.size() * view.edges.size() < 50'000'000) {
                const double near = std::max(tolerance, 1e-6) * 2.0;
                const auto onLine = [&](const std::array<double, 2>& p, const ProjectedEdge& line) {
                    const auto& a = line.points[0];
                    const auto& b = line.points[1];
                    const double dx = b[0] - a[0], dy = b[1] - a[1];
                    const double length = std::hypot(dx, dy);
                    const double along = ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / length;
                    const double off = std::abs((p[0] - a[0]) * dy - (p[1] - a[1]) * dx) / length;
                    return off < near && along > -near && along < length + near;
                };
                std::erase_if(view.edges, [&](const ProjectedEdge& edge) {
                    if (edge.kind != ProjectedEdge::Kind::Hidden && edge.kind != ProjectedEdge::Kind::HiddenSmooth) {
                        return false;
                    }
                    return std::any_of(straight.begin(), straight.end(), [&](const ProjectedEdge* line) {
                        return std::all_of(edge.points.begin(), edge.points.end(),
                                           [&](const std::array<double, 2>& p) { return onLine(p, *line); });
                    });
                });
            }
        } catch (const Standard_Failure&) {
            view.edges.clear();
        }
        return view;
    }

    std::optional<SheetUnfold> unfoldSheet(const Shape& shape, double kFactor, std::string& reason, bool flatToo,
                                           const std::array<std::array<double, 3>, 2>* markAt) override {
        const auto refuse = [&](const char* why) -> std::optional<SheetUnfold> {
            reason = why;
            return std::nullopt;
        };
        if (shape.isNull()) {
            return refuse("there is no body to unfold");
        }
        try {
            // Faces that lie in one plane but were made by separate features (a tab added to the
            // plate, say) are one face of the sheet.
            TopoDS_Shape occ = unwrap(shape);
            try {
                ShapeUpgrade_UnifySameDomain same(occ, true, true, false);
                same.Build();
                if (!same.Shape().IsNull()) {
                    occ = same.Shape();
                }
            } catch (const Standard_Failure&) {
            }
            TopTools_IndexedMapOfShape faces;
            TopExp::MapShapes(occ, TopAbs_FACE, faces);
            TopTools_IndexedDataMapOfShapeListOfShape facesOfEdge;
            TopExp::MapShapesAndAncestors(occ, TopAbs_EDGE, TopAbs_FACE, facesOfEdge);
            // What each face is: flat, with the normal that points out of the
            // body, or part of a cylinder.
            struct Info {
                TopoDS_Face face;
                bool flat = false, round = false;
                gp_Dir normal;
                gp_Pnt point;
                double area = 0.0;
                gp_Ax1 axis;
                double radius = 0.0;
                double turn = 0.0;     // how far round the cylinder it goes
                bool convex = false;   // the body is inside the cylinder
                bool conical = false;  // part of a cone: its apex, and the sine of its half angle
                gp_Pnt apex;
                double slope = 0.0;
            };
            std::vector<Info> infos(static_cast<std::size_t>(faces.Extent()) + 1);
            int base = 0;
            for (int i = 1; i <= faces.Extent(); ++i) {
                Info& info = infos[static_cast<std::size_t>(i)];
                info.face = TopoDS::Face(faces(i));
                BRepAdaptor_Surface surface(info.face);
                const double u = (surface.FirstUParameter() + surface.LastUParameter()) / 2.0;
                const double v = (surface.FirstVParameter() + surface.LastVParameter()) / 2.0;
                gp_Pnt at;
                gp_Vec du, dv;
                surface.D1(u, v, at, du, dv);
                gp_Vec out = du.Crossed(dv);
                if (out.Magnitude() < 1e-12) {
                    continue;
                }
                if (info.face.Orientation() == TopAbs_REVERSED) {
                    out.Reverse();
                }
                info.point = at;
                GProp_GProps measured;
                BRepGProp::SurfaceProperties(info.face, measured);
                info.area = measured.Mass();
                if (surface.GetType() == GeomAbs_Plane) {
                    info.flat = true;
                    info.normal = gp_Dir(out);
                    // The largest; of the two faces of the same sheet, the one seen from the usual view.
                    // (Two faces as large to a millionth are as large: the area of a face with round
                    // or slanted openings is measured no finer, and which of the two it is must not
                    // hang on that, or the same body read from a file would be laid on its other face.)
                    // A sheet that stands at 45 degrees is seen as well from either side: then the
                    // face that looks up, to the right, to the front, in that order.
                    const auto seenBetter = [](const gp_Dir& n, const gp_Dir& than) {
                        for (const double more : {(n.X() + n.Y() + n.Z()) - (than.X() + than.Y() + than.Z()),
                                                  n.Y() - than.Y(), n.X() - than.X(), n.Z() - than.Z()}) {
                            if (std::abs(more) > 1e-9) {
                                return more > 0.0;
                            }
                        }
                        return false;
                    };
                    const double most = base == 0 ? -1.0 : infos[static_cast<std::size_t>(base)].area;
                    if (base == 0 || info.area > most * (1.0 + 1e-6) ||
                        (info.area > most * (1.0 - 1e-6) &&
                         seenBetter(info.normal, infos[static_cast<std::size_t>(base)].normal))) {
                        base = i;
                    }
                } else if (surface.GetType() == GeomAbs_Cylinder) {
                    const gp_Cylinder cylinder = surface.Cylinder();
                    info.round = true;
                    info.axis = cylinder.Axis();
                    info.radius = cylinder.Radius();
                    info.turn = surface.LastUParameter() - surface.FirstUParameter();
                    const gp_Lin line(info.axis);
                    const gp_Pnt foot = line.Location().Translated(
                        gp_Vec(line.Direction()) * gp_Vec(line.Location(), at).Dot(gp_Vec(line.Direction())));
                    info.convex = gp_Vec(foot, at).Dot(out) > 0.0;
                    // How far round it goes, from its two straight edges rather than from its
                    // parameters: those of a face that came through a file are only near enough,
                    // and a wall carried round by a turn that is a hair off no longer lies flat
                    // with the rest.
                    {
                        std::vector<gp_Dir> spokes;
                        for (TopExp_Explorer edges(info.face, TopAbs_EDGE); edges.More(); edges.Next()) {
                            BRepAdaptor_Curve curve(TopoDS::Edge(edges.Current()));
                            if (curve.GetType() != GeomAbs_Line ||
                                std::abs(curve.Line().Direction().Dot(info.axis.Direction())) < 1.0 - 1e-9) {
                                continue;
                            }
                            const gp_Pnt on = curve.Value(curve.FirstParameter());
                            const gp_Pnt axisFoot = line.Location().Translated(
                                gp_Vec(line.Direction()) * gp_Vec(line.Location(), on).Dot(gp_Vec(line.Direction())));
                            if (axisFoot.Distance(on) < 1e-9) {
                                continue;
                            }
                            const gp_Dir spoke(gp_Vec(axisFoot, on));
                            bool known = false;
                            for (const gp_Dir& other : spokes) {
                                known = known || other.Angle(spoke) < 1e-7;
                            }
                            if (!known) {
                                spokes.push_back(spoke);
                            }
                        }
                        if (spokes.size() == 2) {
                            const double between = spokes[0].Angle(spokes[1]);
                            for (const double exact : {between, 2.0 * M_PI - between}) {
                                if (std::abs(exact - info.turn) < 1e-3) {
                                    info.turn = exact;
                                }
                            }
                        }
                    }                } else if (surface.GetType() == GeomAbs_Cone) {
                    const gp_Cone cone = surface.Cone();
                    info.conical = true;
                    info.axis = cone.Axis();
                    info.apex = cone.Apex();
                    info.slope = std::abs(std::sin(cone.SemiAngle()));
                    info.turn = surface.LastUParameter() - surface.FirstUParameter();
                    const gp_Lin line(info.axis);
                    const gp_Pnt foot = line.Location().Translated(
                        gp_Vec(line.Direction()) * gp_Vec(line.Location(), at).Dot(gp_Vec(line.Direction())));
                    info.convex = gp_Vec(foot, at).Dot(out) > 0.0;
                }
            }
            // Where the unfolding starts: a point and the normal of the flat sheet there.
            gp_Dir startNormal(0.0, 0.0, 1.0);
            gp_Pnt startPoint;
            TopoDS_Face startFace;
            gp_Dir startAlong(1.0, 0.0, 0.0);
            // The thickness: the nearest flat face behind the starting one that looks the other way.
            double thickness = 0.0;
            if (base != 0) {
                const Info& start = infos[static_cast<std::size_t>(base)];
                startNormal = start.normal;
                startPoint = start.point;
                startFace = start.face;
                for (std::size_t i = 1; i < infos.size(); ++i) {
                    const Info& other = infos[i];
                    if (!other.flat || other.normal.Dot(start.normal) > -1.0 + 1e-9) {
                        continue;
                    }
                    const double behind = gp_Vec(other.point, start.point).Dot(gp_Vec(start.normal));
                    if (behind > 1e-6 && (thickness == 0.0 || behind < thickness)) {
                        thickness = behind;
                    }
                }
            }
            // A straight edge, as a line, or nothing.
            const auto lineOf = [](const TopoDS_Edge& edge, gp_Pnt& from, gp_Pnt& to) {
                BRepAdaptor_Curve curve(edge);
                if (curve.GetType() != GeomAbs_Line) {
                    return false;
                }
                from = curve.Value(curve.FirstParameter());
                to = curve.Value(curve.LastParameter());
                return from.Distance(to) > 1e-9;
            };
            const auto footOn = [](const gp_Ax1& axis, const gp_Pnt& p) {
                return axis.Location().Translated(gp_Vec(axis.Direction()) *
                                                  gp_Vec(axis.Location(), p).Dot(gp_Vec(axis.Direction())));
            };
            // A point inside a face: its middle, or the middle of its largest triangle.
            const auto insideOf = [](const TopoDS_Face& face, gp_Pnt& inside) {
                GProp_GProps measured;
                BRepGProp::SurfaceProperties(face, measured);
                inside = measured.CentreOfMass();
                BRepClass_FaceClassifier where(face, inside, 1e-7);
                if (where.State() == TopAbs_IN) {
                    return true;
                }
                BRepMesh_IncrementalMesh mesher(face, 0.05);
                TopLoc_Location location;
                const Handle(Poly_Triangulation) mesh = BRep_Tool::Triangulation(face, location);
                if (mesh.IsNull()) {
                    return false;
                }
                double largest = 0.0;
                for (int t = 1; t <= mesh->NbTriangles(); ++t) {
                    int i = 0, j = 0, k = 0;
                    mesh->Triangle(t).Get(i, j, k);
                    const gp_Pnt a = mesh->Node(i).Transformed(location.Transformation());
                    const gp_Pnt b = mesh->Node(j).Transformed(location.Transformation());
                    const gp_Pnt c = mesh->Node(k).Transformed(location.Transformation());
                    const double size = gp_Vec(a, b).Crossed(gp_Vec(a, c)).Magnitude();
                    if (size > largest) {
                        largest = size;
                        inside = gp_Pnt((a.XYZ() + b.XYZ() + c.XYZ()) / 3.0);
                    }
                }
                return largest > 0.0;
            };
            // Whether the body is at a point.
            const auto bodyAt = [&](const gp_Pnt& point) {
                for (TopExp_Explorer solids(occ, TopAbs_SOLID); solids.More(); solids.Next()) {
                    BRepClass3d_SolidClassifier classifier(solids.Current(), point, 1e-7);
                    if (classifier.State() == TopAbs_IN) {
                        return true;
                    }
                }
                return false;
            };
            // What of one flat shape another does not cover, in pieces wide enough to be more than
            // the trace of two outlines that differ in their last digits.
            const auto leftOf = [](const TopoDS_Shape& of, const TopoDS_Shape& by) {
                std::vector<TopoDS_Face> left;
                BRepAlgoAPI_Cut cut(of, by);
                if (!cut.IsDone()) {
                    return left;
                }
                for (TopExp_Explorer parts(cut.Shape(), TopAbs_FACE); parts.More(); parts.Next()) {
                    GProp_GProps size, round;
                    BRepGProp::SurfaceProperties(parts.Current(), size);
                    BRepGProp::LinearProperties(parts.Current(), round);
                    if (size.Mass() > 1e-6 && round.Mass() > 1e-9 && 2.0 * size.Mass() / round.Mass() > 0.01) {
                        left.push_back(TopoDS::Face(parts.Current()));
                    }
                }
                return left;
            };
            // Each flat face of the skin with the movement that lays it in
            // the plane of the first one; found by going over the bends.
            std::vector<bool> seen(infos.size(), false);
            std::vector<gp_Trsf> placed(infos.size());
            std::vector<int> order;
            if (base != 0) {
                order.push_back(base);
                seen[static_cast<std::size_t>(base)] = true;
            }
            std::vector<TopoDS_Shape> pieces;
            // Places, as they lie in the flat sheet, where only one face of the sheet has sheet
            // because the sheet's side goes through it at a slant there.
            std::vector<TopoDS_Face> slants;
            // Whether the side of the sheet crosses it at a slant between two points, one on each
            // face of the sheet: one face of the body, not a skin, is met between them and reaches
            // from one face of the sheet to the other. Not the cone of a countersink (round about
            // the way through the sheet): there the sheet is cut square and the cone made after.
            const auto slantBetween = [&](const gp_Pnt& one, const gp_Pnt& other) {
                const double across = one.Distance(other);
                if (across < 1e-9) {
                    return false;
                }
                const gp_Dir through(gp_Vec(one, other));
                const TopoDS_Edge way = BRepBuilderAPI_MakeEdge(one, other).Edge();
                for (std::size_t i = 1; i < infos.size(); ++i) {
                    const TopoDS_Face& side = infos[i].face;
                    BRepAdaptor_Surface surface(side);
                    gp_Dir axis;
                    bool turned = true;
                    switch (surface.GetType()) {
                        case GeomAbs_Cone: axis = surface.Cone().Axis().Direction(); break;
                        case GeomAbs_Cylinder: axis = surface.Cylinder().Axis().Direction(); break;
                        case GeomAbs_Sphere: axis = through; break;
                        case GeomAbs_Torus: axis = surface.Torus().Axis().Direction(); break;
                        case GeomAbs_SurfaceOfRevolution: axis = surface.AxeOfRevolution().Direction(); break;
                        default: turned = false; break;
                    }
                    if (turned && std::abs(axis.Dot(through)) > 1.0 - 1e-6) {
                        continue;
                    }
                    BRepExtrema_DistShapeShape meets(way, side);
                    if (!meets.IsDone() || meets.NbSolution() < 1 || meets.Value() > 1e-7) {
                        continue;
                    }
                    const gp_Pnt at = meets.PointOnShape1(1);
                    if (at.Distance(one) < 1e-3 * across || at.Distance(other) < 1e-3 * across) {
                        continue;  // a skin, met at the end
                    }
                    // From one face of the sheet to the other: by its corners, and by its edges' middles.
                    double least = across, most = 0.0;
                    const auto reach = [&](const gp_Pnt& point) {
                        const double deep = gp_Vec(one, point).Dot(gp_Vec(through));
                        least = std::min(least, deep);
                        most = std::max(most, deep);
                    };
                    for (TopExp_Explorer edges(side, TopAbs_EDGE); edges.More(); edges.Next()) {
                        BRepAdaptor_Curve curve(TopoDS::Edge(edges.Current()));
                        for (int step = 0; step <= 4; ++step) {
                            reach(curve.Value(curve.FirstParameter() +
                                              (curve.LastParameter() - curve.FirstParameter()) * step / 4.0));
                        }
                    }
                    if (least < 0.05 * across && most > 0.95 * across) {
                        return true;
                    }
                }
                return false;
            };
            std::vector<bool> backed(infos.size(), false);  // the other face of a piece, already laid with it
            std::vector<bool> seenFirst;  // what the first walk reached
            // A second walk goes over the other skin of the sheet, for what the first cannot reach:
            // a wall whose face on this side lies against another piece and is no face of the body.
            bool second = false;
            std::size_t walkFrom = 0;
            int baseBack = 0;  // the other face of the piece the unfolding starts from
            double backArea = 0.0;  // of the other faces laid: the same sheet a second time
            SheetUnfold unfolded;
            struct BendLine {
                gp_Pnt a, b;
            };
            std::vector<BendLine> bendLines;
            // Walls reached over a sharp bend: from which face, which way and how far they were laid.
            std::vector<int> sharpFrom(infos.size(), 0);
            std::vector<gp_Vec> sharpOut(infos.size());
            std::vector<double> sharpShift(infos.size(), 0.0);
            // Sharp corners are gone over only when the bends with a radius do not reach the whole
            // sheet: two walls that merely touch in a corner of a box meet in a sharp edge too,
            // and that is no bend.
            bool sharpToo = false;
            bool sharpWaiting = false;
            // Over a bend: lays the bend out beside the straight edge it leaves a flat face by
            // (from - to, where that face's normal is 'faceNormal' and 'here' lays it flat),
            // and places the flat face beyond it.
            const auto cross = [&](int bendIndex, const TopoDS_Edge& edge, const gp_Pnt& from, const gp_Pnt& to,
                                   const gp_Dir& faceNormal, const gp_Trsf& here) {
                const Info& bend = infos[static_cast<std::size_t>(bendIndex)];
                const gp_Pnt middle((from.XYZ() + to.XYZ()) / 2.0);
                if (!bend.round || bend.turn > 2.0 * M_PI - 1e-3) {
                    return;
                }
                // The bend leaves the flat face smoothly along this edge.
                const gp_Dir along(gp_Vec(from, to));
                const gp_Vec spoke(footOn(bend.axis, middle), middle);
                if (std::abs(along.Dot(bend.axis.Direction())) < 1.0 - 1e-6 || spoke.Magnitude() < 1e-9 ||
                    std::abs(gp_Dir(spoke).Dot(faceNormal)) < 1.0 - 1e-6) {
                    return;
                }
                const double inner = bend.convex ? bend.radius - thickness : bend.radius;
                if (inner < -1e-6) {
                    return;
                }
                seen[static_cast<std::size_t>(bendIndex)] = true;
                // Round the axis, turning the far edge of the bend onto this one.
                const double length = bend.turn * (std::max(inner, 0.0) + kFactor * thickness);
                // How long the bend is along its axis.
                double low = 0.0, high = 0.0;
                bool any = false;
                for (TopExp_Explorer corners(bend.face, TopAbs_VERTEX); corners.More(); corners.Next()) {
                    const gp_Pnt corner = BRep_Tool::Pnt(TopoDS::Vertex(corners.Current()));
                    const double at = gp_Vec(from, corner).Dot(gp_Vec(along));
                    low = any ? std::min(low, at) : at;
                    high = any ? std::max(high, at) : at;
                    any = true;
                }
                // The far straight edge of the bend and the flat face beyond it.
                int beyond = 0;
                gp_Pnt farMiddle;
                for (TopExp_Explorer others(bend.face, TopAbs_EDGE); others.More() && beyond == 0; others.Next()) {
                    const TopoDS_Edge other = TopoDS::Edge(others.Current());
                    gp_Pnt a, b;
                    if (other.IsSame(edge) || !lineOf(other, a, b) || !facesOfEdge.Contains(other)) {
                        continue;
                    }
                    if (std::abs(gp_Dir(gp_Vec(a, b)).Dot(bend.axis.Direction())) < 1.0 - 1e-6) {
                        continue;
                    }
                    const gp_Pnt mid((a.XYZ() + b.XYZ()) / 2.0);
                    if (gp_Lin(from, along).Distance(mid) < 1e-6) {
                        continue;  // a further piece of the same edge
                    }
                    for (const TopoDS_Shape& far : facesOfEdge.FindFromKey(other)) {
                        const int farIndex = faces.FindIndex(far);
                        if (farIndex == 0 || farIndex == bendIndex) {
                            continue;
                        }
                        const Info& wall = infos[static_cast<std::size_t>(farIndex)];
                        const gp_Vec farSpoke(footOn(bend.axis, mid), mid);
                        if (wall.flat && farSpoke.Magnitude() > 1e-9 &&
                            std::abs(gp_Dir(farSpoke).Dot(wall.normal)) > 1.0 - 1e-6) {
                            beyond = farIndex;
                            farMiddle = mid;
                        }
                    }
                }
                // Which way round: the turn that brings the far edge onto this one;
                // without a far face, the way the bend's own middle lies.
                const gp_Pnt probe = beyond != 0 ? farMiddle : bend.point;
                const double probeTurn = beyond != 0 ? bend.turn : bend.turn / 2.0;
                double sign = 1.0;
                {
                    gp_Trsf one, other;
                    one.SetRotation(bend.axis, probeTurn);
                    other.SetRotation(bend.axis, -probeTurn);
                    const gp_Lin onto(from, along);
                    const double oneWay = onto.Distance(probe.Transformed(one));
                    const double otherWay = onto.Distance(probe.Transformed(other));
                    sign = oneWay <= otherWay ? 1.0 : -1.0;
                    if (std::abs(oneWay - otherWay) < 1e-6 * (1.0 + bend.radius)) {
                        // A hem: half a turn either way brings the far edge to the same place. The
                        // bend's own middle tells the two ways apart.
                        one.SetRotation(bend.axis, bend.turn / 2.0);
                        other.SetRotation(bend.axis, -bend.turn / 2.0);
                        sign = onto.Distance(bend.point.Transformed(one)) <= onto.Distance(bend.point.Transformed(other))
                                   ? 1.0 : -1.0;
                    }
                }
                gp_Vec out = gp_Vec(bend.axis.Direction()).Crossed(spoke) * -sign;
                out.Normalize();
                // The bend itself, rolled out: a strip beside the edge.
                const gp_Pnt p0 = from.Translated(gp_Vec(along) * low), p1 = from.Translated(gp_Vec(along) * high);
                // Every point of it goes as far along the axis as it was and as far
                // out as its share of the turn, so what is cut out of the bend
                // (a slot across it, a shortened end) is cut out of the strip.
                const auto unrolled = [&](const gp_Pnt& x) {
                    const double at = gp_Vec(from, x).Dot(gp_Vec(along));
                    const gp_Vec arm(footOn(bend.axis, x), x);
                    double angle = 0.0;
                    if (arm.Magnitude() > 1e-12) {
                        angle = -sign * std::atan2(spoke.Crossed(arm).Dot(gp_Vec(bend.axis.Direction())),
                                                   spoke.Dot(arm));
                    }
                    if (angle < 0.0) {
                        angle = angle < -1e-6 ? angle + 2.0 * M_PI : 0.0;
                    }
                    angle = std::min(angle, bend.turn);
                    return from.Translated(gp_Vec(along) * at + out * (length * angle / bend.turn))
                        .Transformed(here);
                };
                const auto stripOf = [&](const TopoDS_Wire& wire, const TopoDS_Face& onFace) -> TopoDS_Shape {
                    std::vector<gp_Pnt> corners;
                    const auto add = [&](const gp_Pnt& p) {
                        if (corners.empty() || corners.back().Distance(p) > 1e-7) {
                            corners.push_back(p);
                        }
                    };
                    for (BRepTools_WireExplorer walk(wire, onFace); walk.More(); walk.Next()) {
                        const TopoDS_Edge piece = walk.Current();
                        BRepAdaptor_Curve curve(piece);
                        const bool back = piece.Orientation() == TopAbs_REVERSED;
                        const double first = back ? curve.LastParameter() : curve.FirstParameter();
                        const double last = back ? curve.FirstParameter() : curve.LastParameter();
                        // Straight when rolled out: lines along the axis and arcs round it.
                        const bool straight =
                            curve.GetType() == GeomAbs_Line ||
                            (curve.GetType() == GeomAbs_Circle &&
                             std::abs(curve.Circle().Axis().Direction().Dot(bend.axis.Direction())) > 1.0 - 1e-9);
                        // Anything else in pieces a quarter of a millimetre long at most.
                        const int steps =
                            straight ? 1
                                     : std::clamp(static_cast<int>(GCPnts_AbscissaPoint::Length(curve) / 0.25) + 1, 32, 720);
                        for (int step = 0; step < steps; ++step) {
                            add(unrolled(curve.Value(first + (last - first) * step / steps)));
                        }
                    }
                    if (corners.size() > 1 && corners.front().Distance(corners.back()) <= 1e-7) {
                        corners.pop_back();
                    }
                    if (corners.size() < 3) {
                        return {};
                    }
                    BRepBuilderAPI_MakePolygon polygon;
                    for (const gp_Pnt& corner : corners) {
                        polygon.Add(corner);
                    }
                    polygon.Close();
                    BRepBuilderAPI_MakeFace made(polygon.Wire(), true);
                    return made.IsDone() ? TopoDS_Shape(made.Shape()) : TopoDS_Shape();
                };
                // A round face of the bend rolled out: its rim, less the openings in it.
                const auto rolledOut = [&](const TopoDS_Face& round) {
                    const TopoDS_Wire rim = BRepTools::OuterWire(round);
                    TopoDS_Shape strip = stripOf(rim, round);
                    for (TopExp_Explorer wires(round, TopAbs_WIRE); wires.More() && !strip.IsNull(); wires.Next()) {
                        if (wires.Current().IsSame(rim)) {
                            continue;
                        }
                        const TopoDS_Shape hole = stripOf(TopoDS::Wire(wires.Current()), round);
                        if (hole.IsNull()) {
                            continue;
                        }
                        BRepAlgoAPI_Cut cutter(strip, hole);
                        if (cutter.IsDone()) {
                            for (TopExp_Explorer left(cutter.Shape(), TopAbs_FACE); left.More(); left.Next()) {
                                strip = left.Current();
                                break;
                            }
                        }
                    }
                    return strip;
                };
                const std::size_t piecesBefore = pieces.size();
                if (length > 1e-9 && high - low > 1e-9) {
                    TopoDS_Shape strip = rolledOut(bend.face);
                    // The other face of the bend, where something is cut out of it: an opening
                    // that goes through the bend at a slant reaches elsewhere on that face. Where
                    // the two differ is noted, as on the flat faces.
                    int sides = 0, rims = 0;
                    for (TopExp_Explorer edges(bend.face, TopAbs_EDGE); edges.More(); edges.Next()) {
                        ++sides;
                    }
                    for (TopExp_Explorer wires(bend.face, TopAbs_WIRE); wires.More(); wires.Next()) {
                        ++rims;
                    }
                    // (Only where a side of the sheet at this bend does not stand square to it: the
                    // sides of an opening cut square, and of the sheet's own edges, do, and then the
                    // two faces of the bend are alike.)
                    bool leaning = false;
                    for (TopExp_Explorer edges(bend.face, TopAbs_EDGE);
                         edges.More() && !leaning && (sides != 4 || rims != 1); edges.Next()) {
                        const TopoDS_Edge rimEdge = TopoDS::Edge(edges.Current());
                        if (!facesOfEdge.Contains(rimEdge)) {
                            continue;
                        }
                        for (const TopoDS_Shape& beside : facesOfEdge.FindFromKey(rimEdge)) {
                            if (beside.IsSame(bend.face) || leaning) {
                                continue;
                            }
                            const TopoDS_Face sideFace = TopoDS::Face(beside);
                            double first = 0.0, last = 0.0;
                            const Handle(Geom2d_Curve) onSide = BRep_Tool::CurveOnSurface(rimEdge, sideFace, first, last);
                            if (onSide.IsNull()) {
                                leaning = true;  // not to be told: looked at
                                continue;
                            }
                            BRepAdaptor_Surface surface(sideFace);
                            for (const double part : {0.25, 0.5, 0.75}) {
                                const gp_Pnt2d uv = onSide->Value(first + (last - first) * part);
                                gp_Pnt at;
                                gp_Vec du, dv;
                                surface.D1(uv.X(), uv.Y(), at, du, dv);
                                const gp_Vec normal = du.Crossed(dv);
                                const gp_Vec arm(footOn(bend.axis, at), at);
                                if (normal.Magnitude() < 1e-12 || arm.Magnitude() < 1e-12) {
                                    continue;
                                }
                                const double lean = std::abs(normal.Normalized().Dot(arm.Normalized()));
                                // Square to the sheet (0) or the sheet's own face going on (1): neither leans.
                                leaning = leaning || (lean > 1e-6 && lean < 1.0 - 1e-6);
                            }
                        }
                    }
                    if (!strip.IsNull() && !second && !sharpToo && thickness > 1e-9 && leaning) {
                        const double otherRadius = bend.convex ? bend.radius - thickness : bend.radius + thickness;
                        BRep_Builder builder;
                        TopoDS_Compound otherSide, ownSide;
                        builder.MakeCompound(otherSide);
                        builder.MakeCompound(ownSide);
                        builder.Add(ownSide, strip);
                        std::vector<TopoDS_Shape> otherStrips;
                        bool any = false;
                        for (std::size_t k = 1; k < infos.size() && otherRadius > 1e-9; ++k) {
                            const Info& other = infos[k];
                            if (!other.round || static_cast<int>(k) == bendIndex ||
                                std::abs(other.axis.Direction().Dot(bend.axis.Direction())) < 1.0 - 1e-9 ||
                                gp_Lin(bend.axis).Distance(other.axis.Location()) > 1e-6) {
                                continue;
                            }
                            const bool otherFace = other.convex != bend.convex &&
                                                   std::abs(other.radius - otherRadius) < 1e-6 * (1.0 + otherRadius);
                            const bool ownFace = other.convex == bend.convex &&
                                                 std::abs(other.radius - bend.radius) < 1e-6 * (1.0 + bend.radius);
                            if (!otherFace && !ownFace) {
                                continue;
                            }
                            const TopoDS_Shape rolled = rolledOut(other.face);
                            if (rolled.IsNull()) {
                                continue;
                            }
                            if (ownFace) {
                                builder.Add(ownSide, rolled);
                            } else {
                                builder.Add(otherSide, rolled);
                                otherStrips.push_back(rolled);
                                any = true;
                            }
                        }
                        const double beside = std::min(0.01, thickness / 10.0);
                        // Back onto the bend from where a point lies in the strip: at a radius.
                        const auto onBend = [&](const gp_Pnt& laid, double radius) {
                            const gp_Pnt lies = laid.Transformed(here.Inverted());
                            const double at = gp_Vec(from, lies).Dot(gp_Vec(along));
                            const double round = gp_Vec(from, lies).Dot(out) / length * bend.turn;
                            const gp_Vec arm =
                                spoke.Normalized().Rotated(gp_Ax1(gp_Pnt(0.0, 0.0, 0.0), bend.axis.Direction()), -sign * round);
                            return footOn(bend.axis, from.Translated(gp_Vec(along) * at)).Translated(arm * radius);
                        };
                        for (const TopoDS_Face& part : any ? leftOf(strip, otherSide) : std::vector<TopoDS_Face>{}) {
                            gp_Pnt inside;
                            if (insideOf(part, inside) &&
                                !bodyAt(onBend(inside, otherRadius + (bend.convex ? -beside : beside))) &&
                                slantBetween(onBend(inside, bend.radius), onBend(inside, otherRadius))) {
                                slants.push_back(part);
                            }
                        }
                        for (const TopoDS_Shape& other : otherStrips) {
                            for (const TopoDS_Face& part : leftOf(other, ownSide)) {
                                gp_Pnt inside;
                                if (insideOf(part, inside) &&
                                    !bodyAt(onBend(inside, bend.radius + (bend.convex ? beside : -beside))) &&
                                    slantBetween(onBend(inside, bend.radius), onBend(inside, otherRadius))) {
                                    slants.push_back(part);
                                }
                            }
                        }
                    }
                    for (TopExp_Explorer parts(strip, TopAbs_FACE); !strip.IsNull() && parts.More(); parts.Next()) {
                        pieces.push_back(parts.Current());
                    }
                }
                // The bend line runs down the middle of the strip, as far as the strip reaches there:
                // where the sheet's sides cross the bend at a slant that is not as far as the bend
                // face reaches along its axis.
                gp_Pnt l0 = p0, l1 = p1;
                {
                    const auto placeOf = [&](const gp_Pnt& x) {
                        const double at = gp_Vec(from, x).Dot(gp_Vec(along));
                        const gp_Vec arm(footOn(bend.axis, x), x);
                        double angle = 0.0;
                        if (arm.Magnitude() > 1e-12) {
                            angle = -sign * std::atan2(spoke.Crossed(arm).Dot(gp_Vec(bend.axis.Direction())), spoke.Dot(arm));
                        }
                        if (angle < 0.0) {
                            angle = angle < -1e-6 ? angle + 2.0 * M_PI : 0.0;
                        }
                        return std::pair<double, double>{at, std::min(angle, bend.turn) / bend.turn};
                    };
                    double least = high, most = low;
                    bool crossed = false;
                    for (TopExp_Explorer edges(BRepTools::OuterWire(bend.face), TopAbs_EDGE); edges.More(); edges.Next()) {
                        BRepAdaptor_Curve curve(TopoDS::Edge(edges.Current()));
                        const double first = curve.FirstParameter(), last = curve.LastParameter();
                        std::pair<double, double> before = placeOf(curve.Value(first));
                        for (int step = 1; step <= 32; ++step) {
                            const std::pair<double, double> now = placeOf(curve.Value(first + (last - first) * step / 32));
                            if ((before.second - 0.5) * (now.second - 0.5) <= 0.0 && std::abs(now.second - before.second) > 1e-12) {
                                const double part = (0.5 - before.second) / (now.second - before.second);
                                const double at = before.first + (now.first - before.first) * part;
                                least = std::min(least, at);
                                most = std::max(most, at);
                                crossed = true;
                            }
                            before = now;
                        }
                    }
                    if (crossed && most - least > 1e-9) {
                        l0 = from.Translated(gp_Vec(along) * least);
                        l1 = from.Translated(gp_Vec(along) * most);
                    }
                }
                // One bend cut in two by a slot is still one bend: its pieces share a line.
                const BendLine line{l0.Translated(out * (length / 2.0)).Transformed(here),
                                    l1.Translated(out * (length / 2.0)).Transformed(here)};
                const core::FlatDrawing::Bend note{std::round(bend.turn * 180.0 / M_PI * 1e6) / 1e6,
                                                   std::round(std::max(inner, 0.0) * 1e9) / 1e9, !bend.convex};
                core::FlatDrawing::Bend listed = note;
                for (std::size_t i = 0; i < bendLines.size() && !listed.part; ++i) {
                    const BendLine& other = bendLines[i];
                    const core::FlatDrawing::Bend& same = unfolded.drawing.bends[i];
                    if (other.a.Distance(other.b) < 1e-9 || std::abs(same.angle - note.angle) > 1e-6 ||
                        std::abs(same.radius - note.radius) > 1e-6 || same.up != note.up) {
                        continue;
                    }
                    const gp_Lin through(other.a, gp_Dir(gp_Vec(other.a, other.b)));
                    listed.part = through.Distance(line.a) < 1e-6 && through.Distance(line.b) < 1e-6;
                }
                // On the second walk a bend the first one went over is the same bend: its strip is laid.
                bool again = false;
                for (std::size_t i = 0; second && i < bendLines.size() && !again; ++i) {
                    const BendLine& other = bendLines[i];
                    if (other.a.Distance(other.b) < 1e-9 || line.a.Distance(line.b) < 1e-9) {
                        continue;
                    }
                    const gp_Lin through(other.a, gp_Dir(gp_Vec(other.a, other.b)));
                    const gp_Pnt middleOfIt((line.a.XYZ() + line.b.XYZ()) / 2.0);
                    const double along = gp_Vec(other.a, middleOfIt).Dot(gp_Vec(through.Direction()));
                    again = through.Distance(line.a) < 1e-4 && through.Distance(line.b) < 1e-4 && along > -1e-6 &&
                            along < other.a.Distance(other.b) + 1e-6;
                }
                if (again) {
                    pieces.resize(piecesBefore);
                } else {
                    bendLines.push_back(line);
                    unfolded.drawing.bends.push_back(listed);
                }
                if (beyond != 0 && !seen[static_cast<std::size_t>(beyond)]) {
                    gp_Trsf turned, shifted;
                    turned.SetRotation(bend.axis, sign * bend.turn);
                    shifted.SetTranslation(out * length);
                    placed[static_cast<std::size_t>(beyond)] = here.Multiplied(shifted.Multiplied(turned));
                    seen[static_cast<std::size_t>(beyond)] = true;
                    order.push_back(beyond);
                }
            };
            const auto walk = [&] {
            for (std::size_t next = walkFrom; next < order.size(); ++next) {
                const int index = order[next];
                const Info& flat = infos[static_cast<std::size_t>(index)];
                const gp_Trsf here = placed[static_cast<std::size_t>(index)];
                const bool ownLaid = !second || !backed[static_cast<std::size_t>(index)];
                if (ownLaid) {
                    pieces.push_back(BRepBuilderAPI_Transform(flat.face, here, true).Shape());
                }
                // The other face of the same piece of sheet, one thickness behind this one. Where
                // something only rests against this face (the end of a hem against a wall, a wall
                // against the plate) the body shows the face with that place taken out of it, and
                // the other face whole: the sheet is there. Where the two differ, both are laid.
                if (thickness > 1e-9 && !second && !sharpToo) {
                    // Whether two faces lie over each other, one moved onto the other's plane: a point
                    // in the middle of one lies inside the other (two that only meet along a side do not).
                    const auto middleOf = [](const TopoDS_Face& face, gp_Pnt& middle) {
                        GProp_GProps measured;
                        BRepGProp::SurfaceProperties(face, measured);
                        middle = measured.CentreOfMass();
                        BRepClass_FaceClassifier where(face, middle, 1e-6);
                        return where.State() == TopAbs_IN;
                    };
                    const auto cornersOn = [&](const TopoDS_Face& of, const TopoDS_Face& on, const gp_Vec& moved) {
                        gp_Pnt middle;
                        if (middleOf(of, middle)) {
                            BRepClass_FaceClassifier where(on, middle.Translated(moved), 1e-6);
                            return where.State() == TopAbs_IN;
                        }
                        // A face whose middle lies in an opening or a bay of it: by what the two share.
                        gp_Trsf shift;
                        shift.SetTranslation(moved);
                        BRepAlgoAPI_Common both(BRepBuilderAPI_Transform(of, shift, true).Shape(), on);
                        if (!both.IsDone()) {
                            return false;
                        }
                        GProp_GProps shared;
                        BRepGProp::SurfaceProperties(both.Shape(), shared);
                        return shared.Mass() > 1e-6;
                    };
                    const gp_Vec back = gp_Vec(flat.normal) * (-thickness);
                    gp_Trsf forward;
                    forward.SetTranslation(-back);
                    GProp_GProps ownSize;
                    BRepGProp::SurfaceProperties(flat.face, ownSize);
                    std::vector<TopoDS_Shape> others;  // the other faces that differ, moved onto this one's plane
                    for (std::size_t j = 1; j < infos.size(); ++j) {
                        const Info& other = infos[j];
                        if (!other.flat || backed[j] || seen[j] || other.normal.Dot(flat.normal) > -1.0 + 1e-9) {
                            continue;
                        }
                        const double behind = gp_Vec(other.point, flat.point).Dot(gp_Vec(flat.normal));
                        if (std::abs(behind - thickness) > 1e-6 * (1.0 + thickness)) {
                            continue;
                        }
                        if (!cornersOn(flat.face, other.face, back) && !cornersOn(other.face, flat.face, -back)) {
                            continue;
                        }
                        backed[j] = true;
                        if (index == base && baseBack == 0) {
                            baseBack = static_cast<int>(j);
                        }
                        if (std::abs(other.area - flat.area) < 1e-9 * (1.0 + flat.area)) {
                            // As large: the same on both sides, as nearly always - unless it is the
                            // same shape a little aside (an opening cut through the sheet at a slant).
                            GProp_GProps otherSize;
                            BRepGProp::SurfaceProperties(other.face, otherSize);
                            if (otherSize.CentreOfMass().Translated(-back).Distance(ownSize.CentreOfMass()) < 1e-6) {
                                continue;
                            }
                        }
                        others.push_back(BRepBuilderAPI_Transform(other.face, forward, true).Shape());
                    }
                    // Where the two faces differ, either something rests against one of them there
                    // (the sheet is whole) or the sheet's side goes through it at a slant. Just
                    // outside the face that has no sheet there, the first has the body and the
                    // second has air; and the slanted side crosses the sheet there from face to
                    // face. Those places are noted: they are no sheet in the drawing.
                    if (!others.empty() && ownLaid) {
                        BRep_Builder builder;
                        TopoDS_Compound ownSide, otherSide;
                        builder.MakeCompound(ownSide);
                        builder.MakeCompound(otherSide);
                        for (std::size_t j = 1; j < infos.size(); ++j) {
                            const Info& one = infos[j];
                            if (!one.flat) {
                                continue;
                            }
                            const double behind = gp_Vec(one.point, flat.point).Dot(gp_Vec(flat.normal));
                            if (one.normal.Dot(flat.normal) > 1.0 - 1e-9 && std::abs(behind) < 1e-6 * (1.0 + thickness)) {
                                builder.Add(ownSide, one.face);
                            } else if (one.normal.Dot(flat.normal) < -1.0 + 1e-9 &&
                                       std::abs(behind - thickness) < 1e-6 * (1.0 + thickness)) {
                                builder.Add(otherSide, BRepBuilderAPI_Transform(one.face, forward, true).Shape());
                            }
                        }
                        const double beside = std::min(0.01, thickness / 10.0);
                        for (const TopoDS_Face& part : leftOf(flat.face, otherSide)) {
                            gp_Pnt inside;
                            if (insideOf(part, inside) &&
                                !bodyAt(inside.Translated(gp_Vec(flat.normal) * -(thickness + beside))) &&
                                slantBetween(inside, inside.Translated(gp_Vec(flat.normal) * -thickness))) {
                                slants.push_back(TopoDS::Face(BRepBuilderAPI_Transform(part, here, true).Shape()));
                            }
                        }
                        for (const TopoDS_Shape& other : others) {
                            for (const TopoDS_Face& part : leftOf(other, ownSide)) {
                                gp_Pnt inside;
                                if (insideOf(part, inside) && !bodyAt(inside.Translated(gp_Vec(flat.normal) * beside)) &&
                                    slantBetween(inside, inside.Translated(gp_Vec(flat.normal) * -thickness))) {
                                    slants.push_back(TopoDS::Face(BRepBuilderAPI_Transform(part, here, true).Shape()));
                                }
                            }
                        }
                    }
                    for (const TopoDS_Shape& other : others) {
                        pieces.push_back(BRepBuilderAPI_Transform(other, here, true).Shape());
                        GProp_GProps size;
                        BRepGProp::SurfaceProperties(other, size);
                        backArea += size.Mass();
                    }
                }
                for (TopExp_Explorer edges(flat.face, TopAbs_EDGE); edges.More(); edges.Next()) {
                    const TopoDS_Edge edge = TopoDS::Edge(edges.Current());
                    gp_Pnt from, to;
                    if (!lineOf(edge, from, to) || !facesOfEdge.Contains(edge)) {
                        continue;
                    }
                    const gp_Pnt middle((from.XYZ() + to.XYZ()) / 2.0);
                    for (const TopoDS_Shape& beside : facesOfEdge.FindFromKey(edge)) {
                        const int bendIndex = faces.FindIndex(beside);
                        if (bendIndex == 0 || bendIndex == index) {
                            continue;
                        }
                        const Info& bend = infos[static_cast<std::size_t>(bendIndex)];
                        if (bend.flat) {
                            // A sharp bend: two flat faces of the skin meet in a corner, without a radius.
                            if (!sharpToo) {
                                sharpWaiting = true;
                                continue;
                            }
                            const std::size_t wallAt = static_cast<std::size_t>(bendIndex);
                            const gp_Vec edgeWay(from, to);
                            const auto stripBeside = [&](const gp_Vec& out, double shift) {
                                if (shift <= 1e-9) {
                                    return;
                                }
                                BRepBuilderAPI_MakePolygon strip;
                                strip.Add(from.Transformed(here));
                                strip.Add(to.Transformed(here));
                                strip.Add(to.Translated(out * shift).Transformed(here));
                                strip.Add(from.Translated(out * shift).Transformed(here));
                                strip.Close();
                                BRepBuilderAPI_MakeFace sheet(strip.Wire(), true);
                                if (sheet.IsDone()) {
                                    pieces.push_back(sheet.Shape());
                                }
                            };
                            if (seen[wallAt]) {
                                // A further piece of the edge the wall was reached over: its part of the bend.
                                if (sharpFrom[wallAt] == index) {
                                    stripBeside(sharpOut[wallAt], sharpShift[wallAt]);
                                }
                                continue;
                            }
                            const double cosine = bend.normal.Dot(flat.normal);
                            if (std::abs(cosine) > 1.0 - 1e-9) {
                                continue;
                            }
                            // Not the narrow face of the sheet's own edge: the wall reaches further than the thickness.
                            double reach = 0.0;
                            for (TopExp_Explorer corners(bend.face, TopAbs_VERTEX); corners.More(); corners.Next()) {
                                const gp_Pnt corner = BRep_Tool::Pnt(TopoDS::Vertex(corners.Current()));
                                reach = std::max(reach, std::abs(gp_Vec(middle, corner).Dot(gp_Vec(flat.normal))));
                            }
                            if (reach <= thickness * (1.0 + 1e-6) + 1e-6) {
                                continue;
                            }
                            // And it is sheet itself, not the side of a cut: its other face lies one thickness behind it.
                            bool backed = false;
                            for (std::size_t i = 1; i < infos.size() && !backed; ++i) {
                                const Info& other = infos[i];
                                backed = other.flat && other.normal.Dot(bend.normal) < -1.0 + 1e-9 &&
                                         std::abs(gp_Vec(other.point, bend.point).Dot(gp_Vec(bend.normal)) - thickness) <
                                             1e-6 * (1.0 + thickness);
                            }
                            if (!backed) {
                                continue;
                            }
                            const double turn = std::acos(std::clamp(cosine, -1.0, 1.0));
                            // On the outside of the corner the wall goes behind this face.
                            const bool outside = gp_Vec(middle, bend.point).Dot(gp_Vec(flat.normal)) < 0.0;
                            const gp_Ax1 hinge(middle, gp_Dir(edgeWay));
                            gp_Trsf turned;
                            {
                                gp_Trsf one, other;
                                one.SetRotation(hinge, turn);
                                other.SetRotation(hinge, -turn);
                                const gp_Vec want(flat.normal);
                                turned = gp_Vec(bend.normal).Transformed(one).Dot(want) >=
                                                 gp_Vec(bend.normal).Transformed(other).Dot(want)
                                             ? one
                                             : other;
                            }
                            gp_Vec out(middle, bend.point.Transformed(turned));
                            out -= gp_Vec(hinge.Direction()) * out.Dot(gp_Vec(hinge.Direction()));
                            out -= gp_Vec(flat.normal) * out.Dot(gp_Vec(flat.normal));
                            if (out.Magnitude() < 1e-9) {
                                continue;
                            }
                            out.Normalize();
                            // The neutral layer through the corner; measured on the outside the two
                            // faces also share what the corner itself takes.
                            const double shift =
                                turn * kFactor * thickness - (outside ? 2.0 * thickness * std::tan(turn / 2.0) : 0.0);
                            stripBeside(out, shift);
                            bendLines.push_back({from.Translated(out * (shift / 2.0)).Transformed(here),
                                                 to.Translated(out * (shift / 2.0)).Transformed(here)});
                            unfolded.drawing.bends.push_back(
                                {std::round(turn * 180.0 / M_PI * 1e6) / 1e6, 0.0, !outside});
                            gp_Trsf shifted;
                            shifted.SetTranslation(out * shift);
                            placed[wallAt] = here.Multiplied(shifted.Multiplied(turned));
                            seen[wallAt] = true;
                            sharpFrom[wallAt] = index;
                            sharpOut[wallAt] = out;
                            sharpShift[wallAt] = shift;
                            order.push_back(bendIndex);
                            continue;
                        }
                        if (seen[static_cast<std::size_t>(bendIndex)]) {
                            continue;
                        }
                        cross(bendIndex, edge, from, to, flat.normal, here);
                    }
                }
            }
            };
            if (base != 0 && thickness > 0.0) {
                walk();
                if (sharpWaiting) {
                    double laid = 0.0;
                    for (const TopoDS_Shape& piece : pieces) {
                        GProp_GProps measure;
                        BRepGProp::SurfaceProperties(piece, measure);
                        laid += measure.Mass();
                    }
                    GProp_GProps whole;
                    BRepGProp::VolumeProperties(occ, whole);
                    if ((laid - backArea) * thickness < 0.97 * whole.Mass()) {
                        // A good part of the sheet was not reached: it has sharp bends. Again, over them too.
                        sharpToo = true;
                        seen.assign(infos.size(), false);
                        seen[static_cast<std::size_t>(base)] = true;
                        order.assign(1, base);
                        pieces.clear();
                slants.clear();
                        bendLines.clear();
                        unfolded.drawing.bends.clear();
                        backed.assign(infos.size(), false);
                        baseBack = 0;
                        backArea = 0.0;
                        slants.clear();
                        walk();
                    }
                }
                if (!sharpToo && baseBack != 0 && !seen[static_cast<std::size_t>(baseBack)]) {
                    // Is there a flat face the first walk has not accounted for at all?
                    bool left = false;
                    for (std::size_t i = 1; i < infos.size() && !left; ++i) {
                        if (!infos[i].flat || seen[i] || backed[i] || infos[i].area < thickness * thickness * 4.0) {
                            continue;
                        }
                        // Not an edge of the sheet (a strip one thickness wide): wider than that.
                        GProp_GProps round;
                        BRepGProp::LinearProperties(infos[i].face, round);
                        left = round.Mass() > 1e-9 && 2.0 * infos[i].area / round.Mass() > 1.5 * thickness;
                    }
                    seenFirst = seen;
                    if (left) {
                        second = true;
                        gp_Trsf lift;
                        lift.SetTranslation(gp_Vec(startNormal) * thickness);
                        placed[static_cast<std::size_t>(baseBack)] = lift;
                        seen[static_cast<std::size_t>(baseBack)] = true;
                        walkFrom = order.size();
                        order.push_back(baseBack);
                        walk();
                        second = false;
                        walkFrom = 0;
                    }
                }
            }
            if (markAt != nullptr && base != 0 && thickness > 0.0) {
                // The piece under the point asked about: its face there, or the other face of the
                // same piece, whichever the unfolding went over, and how that was moved. (What the
                // second walk laid was lifted into the plane besides.)
                const gp_Vec outward((*markAt)[1][0], (*markAt)[1][1], (*markAt)[1][2]);
                if (seenFirst.empty()) {
                    seenFirst = seen;
                }
                for (int side = 0; side < 2 && outward.Magnitude() > 1e-9 && !unfolded.marked; ++side) {
                    const gp_Vec looks = outward.Normalized() * (side == 0 ? 1.0 : -1.0);
                    const gp_Pnt wanted =
                        gp_Pnt((*markAt)[0][0], (*markAt)[0][1], (*markAt)[0][2])
                            .Translated(outward.Normalized() * (side == 0 ? 0.0 : -thickness));
                    std::size_t named = 0;
                    double nearest = 0.0;
                    for (std::size_t i = 1; i < infos.size(); ++i) {
                        const Info& info = infos[i];
                        if (!info.flat || !seen[i] || gp_Vec(info.normal).Dot(looks) < 1.0 - 1e-7 ||
                            std::abs(gp_Vec(info.point, wanted).Dot(gp_Vec(info.normal))) > 1e-4) {
                            continue;
                        }
                        BRepExtrema_DistShapeShape apart(BRepBuilderAPI_MakeVertex(wanted).Vertex(), info.face);
                        if (apart.IsDone() && (named == 0 || apart.Value() < nearest)) {
                            named = i;
                            nearest = apart.Value();
                        }
                    }
                    if (named == 0) {
                        continue;
                    }
                    gp_Trsf moved = placed[named];
                    if (!seenFirst[named]) {
                        gp_Trsf drop;
                        drop.SetTranslation(gp_Vec(startNormal) * -thickness);
                        moved = drop * moved;
                    }
                    core::Transform how;
                    for (int row = 0; row < 3; ++row) {
                        for (int column = 0; column < 4; ++column) {
                            how.m[static_cast<std::size_t>(row * 4 + column)] = moved.Value(row + 1, column + 1);
                        }
                    }
                    unfolded.marked = how;
                }
            }
            if (bendLines.empty() && !(flatToo && base != 0 && thickness > 0.0)) {
                // No flat face to start from, or no bends from it: a rolled sheet. Start from its
                // largest round face, laid out from one of its straight edges.
                int roll = 0;
                for (std::size_t i = 1; i < infos.size(); ++i) {
                    if (infos[i].round && infos[i].turn < 2.0 * M_PI - 1e-3 &&
                        (roll == 0 || infos[i].area > infos[static_cast<std::size_t>(roll)].area)) {
                        roll = static_cast<int>(i);
                    }
                }
                if (roll == 0) {
                    // A rolled cone (a funnel, a transition): its largest conical face, developed from its apex.
                    int funnel = 0;
                    for (std::size_t i = 1; i < infos.size(); ++i) {
                        if (infos[i].conical && infos[i].turn < 2.0 * M_PI - 1e-3 && infos[i].slope > 1e-6 &&
                            (funnel == 0 || infos[i].area > infos[static_cast<std::size_t>(funnel)].area)) {
                            funnel = static_cast<int>(i);
                        }
                    }
                    if (funnel != 0) {
                        const Info& cone = infos[static_cast<std::size_t>(funnel)];
                        const gp_Vec axis(cone.axis.Direction());
                        // Its other face: a cone of the same angle about the same axis; the sheet between
                        // them is as thick as their apexes are apart, seen across the slope.
                        double sheet = 0.0;
                        for (std::size_t i = 1; i < infos.size(); ++i) {
                            const Info& other = infos[i];
                            if (!other.conical || static_cast<int>(i) == funnel || std::abs(other.slope - cone.slope) > 1e-6 ||
                                gp_Lin(cone.axis).Distance(other.apex) > 1e-6) {
                                continue;
                            }
                            const double apart = cone.apex.Distance(other.apex) * cone.slope;
                            if (apart > 1e-6 && (sheet == 0.0 || apart < sheet)) {
                                sheet = apart;
                            }
                        }
                        if (sheet <= 0.0) {
                            return refuse("the body is not a sheet: its conical face has no parallel face behind it");
                        }
                        BRepAdaptor_Surface surface(cone.face);
                        const double u0 = surface.FirstUParameter();
                        const double vMid = (surface.FirstVParameter() + surface.LastVParameter()) / 2.0;
                        const auto radial = [&](const gp_Pnt& x) {
                            const gp_Vec to(cone.apex, x);
                            return to - axis * to.Dot(axis);
                        };
                        const gp_Pnt first = surface.Value(u0, vMid);
                        const gp_Vec spoke0 = radial(first);
                        const gp_Vec spoke1 = radial(surface.Value(u0 + std::min(cone.turn, 0.1), vMid));
                        if (spoke0.Magnitude() < 1e-9) {
                            return refuse("the conical face could not be developed");
                        }
                        const double way = spoke0.Crossed(spoke1).Dot(axis) >= 0.0 ? 1.0 : -1.0;
                        // Into the sheet from this face, and so to its neutral layer.
                        const double inwards = (cone.convex ? -1.0 : 1.0) * kFactor * sheet;
                        const auto developed = [&](const gp_Pnt& x) {
                            const gp_Vec to(cone.apex, x);
                            const gp_Vec spoke = radial(x);
                            const double slant = to.Magnitude();
                            const double reach = spoke.Magnitude();
                            if (reach < 1e-12 || slant < 1e-12) {
                                return core::Point2{0.0, 0.0};
                            }
                            // The neutral layer is a cone of the same angle: across the slope its radius
                            // differs by the offset over the cosine, and distances along it scale with the radius.
                            const double cosine = std::sqrt(std::max(0.0, 1.0 - cone.slope * cone.slope));
                            const double neutral = reach + inwards * cosine;
                            double angle = way * std::atan2(spoke0.Crossed(spoke).Dot(axis), spoke0.Dot(spoke));
                            if (angle < 0.0) {
                                angle = angle < -1e-6 ? angle + 2.0 * M_PI : 0.0;
                            }
                            angle = std::min(angle, cone.turn);
                            const double along = neutral / cone.slope;
                            const double turned = angle * cone.slope;
                            return core::Point2{along * std::cos(turned), along * std::sin(turned)};
                        };
                        const auto loopOfWire = [&](const TopoDS_Wire& wire) {
                            core::Loop loop;
                            for (BRepTools_WireExplorer walkWire(wire, cone.face); walkWire.More(); walkWire.Next()) {
                                const TopoDS_Edge piece = walkWire.Current();
                                BRepAdaptor_Curve curve(piece);
                                const bool back = piece.Orientation() == TopAbs_REVERSED;
                                const double from = back ? curve.LastParameter() : curve.FirstParameter();
                                const double to = back ? curve.FirstParameter() : curve.LastParameter();
                                const int steps = curve.GetType() == GeomAbs_Line ? 1 : 48;
                                for (int step = 0; step < steps; ++step) {
                                    const core::Point2 at = developed(curve.Value(from + (to - from) * step / steps));
                                    if (loop.points.empty() ||
                                        std::hypot(at.x - loop.points.back().x, at.y - loop.points.back().y) > 1e-7) {
                                        loop.points.push_back(at);
                                    }
                                }
                            }
                            return loop;
                        };
                        const auto wound = [](core::Loop loop, bool counterClockwise) {
                            double twice = 0.0;
                            for (std::size_t i = 0; i < loop.points.size(); ++i) {
                                const core::Point2& a = loop.points[i];
                                const core::Point2& b = loop.points[(i + 1) % loop.points.size()];
                                twice += a.x * b.y - a.y * b.x;
                            }
                            if ((twice > 0.0) != counterClockwise) {
                                std::reverse(loop.points.begin(), loop.points.end());
                            }
                            return loop;
                        };
                        const TopoDS_Wire rim = BRepTools::OuterWire(cone.face);
                        SheetUnfold flatCone;
                        flatCone.thickness = sheet;
                        flatCone.drawing.outlines.push_back(wound(loopOfWire(rim), true));
                        for (TopExp_Explorer wires(cone.face, TopAbs_WIRE); wires.More(); wires.Next()) {
                            if (!wires.Current().IsSame(rim)) {
                                flatCone.drawing.outlines.push_back(wound(loopOfWire(TopoDS::Wire(wires.Current())), false));
                            }
                        }
                        if (flatCone.drawing.outlines.front().points.size() < 3) {
                            return refuse("the conical face could not be developed");
                        }
                        // Laid in the plane that touches the cone along its first straight line, apex in place.
                        gp_Vec along0(cone.apex, first);
                        along0.Normalize();
                        gp_Vec round0 = axis.Crossed(spoke0) * way;
                        round0.Normalize();
                        gp_Vec up = along0.Crossed(round0);
                        const gp_Vec outward = cone.convex ? spoke0 : -spoke0;
                        if (up.Dot(outward) < 0.0) {
                            // Seen from the face's own side: the drawing is mirrored to match.
                            up.Reverse();
                            for (core::Loop& loop : flatCone.drawing.outlines) {
                                for (core::Point2& point : loop.points) {
                                    point.y = -point.y;
                                }
                                std::reverse(loop.points.begin(), loop.points.end());
                            }
                            round0.Reverse();
                        }
                        flatCone.frame.origin = {cone.apex.X(), cone.apex.Y(), cone.apex.Z()};
                        flatCone.frame.x = {along0.X(), along0.Y(), along0.Z()};
                        flatCone.frame.y = {round0.X(), round0.Y(), round0.Z()};
                        flatCone.frame.normal = {up.X(), up.Y(), up.Z()};
                        return flatCone;
                    }
                    return refuse(base == 0 ? "the body has no flat face and no open rolled face to start unfolding from"
                                            : "the body is not a bent sheet: no bends were found from its largest flat face");
                }
                const Info& rolled = infos[static_cast<std::size_t>(roll)];
                // Its other face: round the same axis, the nearest in radius.
                thickness = 0.0;
                for (std::size_t i = 1; i < infos.size(); ++i) {
                    const Info& other = infos[i];
                    if (!other.round || static_cast<int>(i) == roll ||
                        std::abs(other.axis.Direction().Dot(rolled.axis.Direction())) < 1.0 - 1e-9 ||
                        gp_Lin(rolled.axis).Distance(other.axis.Location()) > 1e-6) {
                        continue;
                    }
                    const double apart = rolled.convex ? rolled.radius - other.radius : other.radius - rolled.radius;
                    if (apart > 1e-6 && (thickness == 0.0 || apart < thickness)) {
                        thickness = apart;
                    }
                }
                if (thickness <= 0.0) {
                    return refuse("the body is not a sheet: its largest round face has no parallel face behind it");
                }
                std::fill(seen.begin(), seen.end(), false);
                order.clear();
                pieces.clear();
                slants.clear();
                bool begun = false;
                for (TopExp_Explorer edges(rolled.face, TopAbs_EDGE); edges.More() && !begun; edges.Next()) {
                    const TopoDS_Edge edge = TopoDS::Edge(edges.Current());
                    gp_Pnt from, to;
                    if (!lineOf(edge, from, to) ||
                        std::abs(gp_Dir(gp_Vec(from, to)).Dot(rolled.axis.Direction())) < 1.0 - 1e-6) {
                        continue;
                    }
                    const gp_Pnt middle((from.XYZ() + to.XYZ()) / 2.0);
                    gp_Vec spoke(footOn(rolled.axis, middle), middle);
                    if (spoke.Magnitude() < 1e-9) {
                        continue;
                    }
                    startNormal = gp_Dir(rolled.convex ? spoke : -spoke);
                    startPoint = middle;
                    startFace = TopoDS_Face();
                    startAlong = gp_Dir(gp_Vec(from, to));
                    cross(roll, edge, from, to, startNormal, gp_Trsf());
                    begun = seen[static_cast<std::size_t>(roll)];
                }
                walk();
                if (bendLines.empty()) {
                    return refuse("the rolled face could not be laid out: it needs a straight edge along its axis");
                }
            }
            if (thickness <= 0.0) {
                return refuse("the body is not a sheet: its largest flat face has no parallel face behind it");
            }
            unfolded.thickness = thickness;
            // All the pieces as one flat face.
            // Every piece facing the way the first one does, so that they join into one face.
            for (TopoDS_Shape& piece : pieces) {
                const TopoDS_Face face = TopoDS::Face(piece);
                BRepAdaptor_Surface surface(face);
                gp_Pnt at;
                gp_Vec du, dv;
                surface.D1((surface.FirstUParameter() + surface.LastUParameter()) / 2.0,
                           (surface.FirstVParameter() + surface.LastVParameter()) / 2.0, at, du, dv);
                gp_Vec out = du.Crossed(dv);
                if (face.Orientation() == TopAbs_REVERSED) {
                    out.Reverse();
                }
                if (out.Dot(gp_Vec(startNormal)) < 0.0) {
                    piece.Reverse();
                }
            }
            TopoDS_Shape whole = pieces.front();
            for (std::size_t i = 1; i < pieces.size(); ++i) {
                BRepAlgoAPI_Fuse fuser;
                TopTools_ListOfShape one, other;
                one.Append(whole);
                other.Append(pieces[i]);
                fuser.SetArguments(one);
                fuser.SetTools(other);
                fuser.SetFuzzyValue(1e-5);
                fuser.Build();
                if (!fuser.IsDone()) {
                    return refuse("the unfolded faces could not be joined into one sheet");
                }
                whole = fuser.Shape();
            }
            ShapeUpgrade_UnifySameDomain unify(whole, true, true, true);
            unify.SetLinearTolerance(1e-5);
            // The faces of a body that came through a file are flat to a hair only: carried round
            // their bends they lie in one plane within the same hair.
            unify.SetAngularTolerance(1e-5);
            unify.Build();
            whole = unify.Shape();
            if (!slants.empty()) {
                // Where the sheet's side goes through it at a slant, the opening is drawn as far as
                // it reaches on both faces of the sheet: a beam square to the sheet clears it.
                BRep_Builder builder;
                TopoDS_Compound all;
                builder.MakeCompound(all);
                double left = 0.0;
                for (const TopoDS_Face& part : slants) {
                    GProp_GProps size;
                    BRepGProp::SurfaceProperties(part, size);
                    builder.Add(all, part);
                    left += size.Mass();
                }
                if (left > 0.0) {
                    BRepAlgoAPI_Cut cut;
                    TopTools_ListOfShape one, other;
                    one.Append(whole);
                    other.Append(all);
                    cut.SetArguments(one);
                    cut.SetTools(other);
                    cut.SetFuzzyValue(1e-5);
                    cut.Build();
                    if (cut.IsDone()) {
                        ShapeUpgrade_UnifySameDomain again(cut.Shape(), true, true, true);
                        again.SetLinearTolerance(1e-5);
                        again.SetAngularTolerance(1e-5);
                        again.Build();
                        whole = again.Shape();
                        unfolded.drawing.slanted = left;
                    }
                }
            }
            TopTools_IndexedMapOfShape sheets;
            TopExp::MapShapes(whole, TopAbs_FACE, sheets);
            if (sheets.Extent() != 1) {
                unfolded.drawing.overlapping = true;
            }
            int largest = 1;
            double most = -1.0;
            for (int i = 1; i <= sheets.Extent(); ++i) {
                GProp_GProps measured;
                BRepGProp::SurfaceProperties(sheets(i), measured);
                if (measured.Mass() > most) {
                    most = measured.Mass();
                    largest = i;
                }
            }
            const TopoDS_Face sheet = TopoDS::Face(sheets(largest));
            // The drawing's plane: on the starting face, x along its first straight edge.
            gp_Dir x = startFace.IsNull()
                           ? startAlong
                           : gp_Dir(gp_Vec(startNormal).Crossed(std::abs(startNormal.Z()) < 0.9 ? gp_Vec(0, 0, 1) : gp_Vec(1, 0, 0)));
            for (TopExp_Explorer edges(startFace, TopAbs_EDGE); !startFace.IsNull() && edges.More(); edges.Next()) {
                gp_Pnt a, b;
                if (lineOf(TopoDS::Edge(edges.Current()), a, b)) {
                    x = gp_Dir(gp_Vec(a, b));
                    break;
                }
            }
            const gp_Dir y = startNormal.Crossed(x);
            const gp_Pnt origin = startPoint;
            unfolded.frame.origin = {origin.X(), origin.Y(), origin.Z()};
            unfolded.frame.x = {x.X(), x.Y(), x.Z()};
            unfolded.frame.y = {y.X(), y.Y(), y.Z()};
            unfolded.frame.normal = {startNormal.X(), startNormal.Y(), startNormal.Z()};
            const auto flatOf = [&](const gp_Pnt& p) {
                const gp_Vec to(origin, p);
                return core::Point2{to.Dot(gp_Vec(x)), to.Dot(gp_Vec(y))};
            };
            const auto loopOf = [&](const TopoDS_Wire& wire) {
                core::Loop loop;
                int count = 0;
                for (BRepTools_WireExplorer walk(wire, sheet); walk.More(); walk.Next()) {
                    ++count;
                }
                for (BRepTools_WireExplorer walk(wire, sheet); walk.More(); walk.Next()) {
                    const TopoDS_Edge edge = walk.Current();
                    BRepAdaptor_Curve curve(edge);
                    const bool back = edge.Orientation() == TopAbs_REVERSED;
                    const double first = back ? curve.LastParameter() : curve.FirstParameter();
                    const double last = back ? curve.FirstParameter() : curve.LastParameter();
                    if (curve.GetType() == GeomAbs_Line) {
                        loop.points.push_back(flatOf(curve.Value(first)));
                        loop.edges.push_back({});
                    } else if (curve.GetType() == GeomAbs_Circle) {
                        const gp_Circ circle = curve.Circle();
                        if (count == 1 && std::abs(std::abs(last - first) - 2.0 * M_PI) < 1e-6) {
                            loop.isCircle = true;
                            loop.center = flatOf(circle.Location());
                            loop.radius = circle.Radius();
                            return loop;
                        }
                        core::LoopEdge arc;
                        arc.isArc = true;
                        arc.center = flatOf(circle.Location());
                        arc.counterClockwise = (circle.Axis().Direction().Dot(startNormal) > 0.0) != back;
                        // An arc of more than half a turn is drawn as two.
                        const int parts = std::abs(last - first) > M_PI - 1e-6 ? 2 : 1;
                        for (int part = 0; part < parts; ++part) {
                            loop.points.push_back(flatOf(curve.Value(first + (last - first) * part / parts)));
                            loop.edges.push_back(arc);
                        }
                    } else {
                        const int steps = 24;
                        for (int step = 0; step < steps; ++step) {
                            loop.points.push_back(flatOf(curve.Value(first + (last - first) * step / steps)));
                            loop.edges.push_back({});
                        }
                    }
                }
                return loop;
            };
            // Counter-clockwise for the outline, clockwise for the holes.
            const auto turned = [](core::Loop loop, bool counterClockwise) {
                if (loop.isCircle || loop.points.size() < 3) {
                    return loop;
                }
                double twice = 0.0;
                const std::vector<core::Point2> shape = core::outline(loop);
                for (std::size_t i = 0; i < shape.size(); ++i) {
                    const core::Point2& a = shape[i];
                    const core::Point2& b = shape[(i + 1) % shape.size()];
                    twice += a.x * b.y - a.y * b.x;
                }
                if ((twice > 0.0) == counterClockwise) {
                    return loop;
                }
                core::Loop other;
                const std::size_t count = loop.points.size();
                for (std::size_t i = 0; i < count; ++i) {
                    other.points.push_back(loop.points[(count - i) % count]);
                    core::LoopEdge edge = loop.edges[count - 1 - i];
                    edge.counterClockwise = !edge.counterClockwise;
                    other.edges.push_back(edge);
                }
                return other;
            };
            const TopoDS_Wire outer = BRepTools::OuterWire(sheet);
            unfolded.drawing.outlines.push_back(turned(loopOf(outer), true));
            for (TopExp_Explorer wires(sheet, TopAbs_WIRE); wires.More(); wires.Next()) {
                if (!wires.Current().IsSame(outer)) {
                    // An edge left inside the face where two pieces were joined (between two
                    // openings on a bend, say) is a wire too, but it is no opening: it encloses
                    // nothing, and drawn it would be a slit to cut.
                    const core::Loop loop = turned(loopOf(TopoDS::Wire(wires.Current())), false);
                    if (!loop.isCircle && std::abs(core::area(loop)) < 1e-6) {
                        continue;
                    }
                    unfolded.drawing.outlines.push_back(loop);
                }
            }
            // A straight piece a few micrometres long (left where two laid pieces were joined a
            // hair apart) is no side of the sheet: its ends are one point.
            for (core::Loop& loop : unfolded.drawing.outlines) {
                for (std::size_t i = 0; !loop.isCircle && loop.points.size() > 3 && i < loop.points.size();) {
                    const std::size_t count = loop.points.size();
                    const std::size_t next = (i + 1) % count;
                    const bool straight = loop.edges.size() != count || !loop.edges[i].isArc;
                    if (!straight || std::hypot(loop.points[next].x - loop.points[i].x,
                                                loop.points[next].y - loop.points[i].y) >= 5e-3) {
                        ++i;
                        continue;
                    }
                    // The straight side that follows takes its place; an arc keeps both its ends,
                    // so beside an arc it is the other end of the piece that goes. Between two
                    // arcs only a piece too short to matter goes.
                    const bool edged = loop.edges.size() == count;
                    const bool arcAfter = edged && loop.edges[next].isArc;
                    const bool arcBefore = edged && loop.edges[(i + count - 1) % count].isArc;
                    if (arcAfter && arcBefore && std::hypot(loop.points[next].x - loop.points[i].x,
                                                            loop.points[next].y - loop.points[i].y) >= 1e-3) {
                        ++i;
                        continue;
                    }
                    if (edged) {
                        loop.edges.erase(loop.edges.begin() + static_cast<std::ptrdiff_t>(i));
                    }
                    if (arcAfter && !arcBefore) {
                        loop.points.erase(loop.points.begin() + static_cast<std::ptrdiff_t>(i));
                    } else {
                        loop.points.erase(loop.points.begin() + static_cast<std::ptrdiff_t>(next == 0 ? i : next));
                    }
                }
            }
            if (unfolded.drawing.outlines.front().points.size() < 3) {
                return refuse("the unfolded sheet has no outline");
            }
            for (const BendLine& line : bendLines) {
                unfolded.drawing.bendLines.push_back({flatOf(line.a), flatOf(line.b)});
            }
            return unfolded;
        } catch (const Standard_Failure&) {
            return refuse("the kernel could not unfold the body");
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
            TopTools_IndexedDataMapOfShapeListOfShape owners;
            TopExp::MapShapesAndAncestors(occ, TopAbs_EDGE, TopAbs_FACE, owners);
            // A seam between two pieces of one surface (copies laid round that the kernel could not
            // merge: a plane, a cone, a cylinder) is no edge of the part: not drawn.
            const auto seam = [&](const TopoDS_Edge& edge) {
                const int at = owners.FindIndex(edge);
                if (at == 0) return false;
                const TopTools_ListOfShape& faces = owners.FindFromIndex(at);
                if (faces.Extent() != 2 || faces.First().IsSame(faces.Last())) return false;  // not a closed face's own seam
                const BRepAdaptor_Surface a(TopoDS::Face(faces.First())), b(TopoDS::Face(faces.Last()));
                if (a.GetType() != b.GetType()) return false;
                constexpr double close = 1e-6, square = 1e-9;
                switch (a.GetType()) {
                    case GeomAbs_Plane: {
                        const gp_Pln p = a.Plane(), q = b.Plane();
                        return p.Axis().IsParallel(q.Axis(), square) && p.Distance(q.Location()) < close;
                    }
                    case GeomAbs_Cylinder: {
                        const gp_Cylinder p = a.Cylinder(), q = b.Cylinder();
                        return p.Axis().IsCoaxial(q.Axis(), square, close) && std::fabs(p.Radius() - q.Radius()) < close;
                    }
                    case GeomAbs_Cone: {
                        const gp_Cone p = a.Cone(), q = b.Cone();
                        return p.Axis().IsCoaxial(q.Axis(), square, close) && p.Apex().Distance(q.Apex()) < close &&
                               std::fabs(p.SemiAngle() - q.SemiAngle()) < square;
                    }
                    case GeomAbs_BSplineSurface:
                    case GeomAbs_BezierSurface: {
                        // Strips of one loft (a spiral gear's flank): no crease between them.
                        const TopoDS_Face& fa = TopoDS::Face(faces.First());
                        const TopoDS_Face& fb = TopoDS::Face(faces.Last());
                        double f0 = 0.0, f1 = 0.0, g0 = 0.0, g1 = 0.0;
                        const Handle(Geom2d_Curve) ca = BRep_Tool::CurveOnSurface(edge, fa, f0, f1);
                        const Handle(Geom2d_Curve) cb = BRep_Tool::CurveOnSurface(edge, fb, g0, g1);
                        if (ca.IsNull() || cb.IsNull()) return false;
                        for (const double t : {0.25, 0.5, 0.75}) {
                            const gp_Pnt2d ua = ca->Value(f0 + (f1 - f0) * t), ub = cb->Value(g0 + (g1 - g0) * t);
                            gp_Pnt pa, pb;
                            gp_Vec da, ea, db, eb;
                            a.D1(ua.X(), ua.Y(), pa, da, ea);
                            b.D1(ub.X(), ub.Y(), pb, db, eb);
                            const gp_Vec na = da.Crossed(ea), nb = db.Crossed(eb);
                            if (na.Magnitude() < 1e-12 || nb.Magnitude() < 1e-12) return false;
                            if (na.Angle(nb) > 0.05 && na.Angle(nb) < M_PI - 0.05) return false;  // ~3°
                        }
                        return true;
                    }
                    default:
                        return false;
                }
            };
            for (int edgeIndex = 1; edgeIndex <= edges.Extent(); ++edgeIndex) {
                const TopoDS_Edge& edge = TopoDS::Edge(edges(edgeIndex));
                if (BRep_Tool::Degenerated(edge) || seam(edge)) {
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

    bool importStep(const std::string& path, StepTree& tree) override {
        tree = {};
#ifdef CTRL3D_HAVE_XCAF
        try {
            quiet();
            return readStepTree(path, tree);
        } catch (const Standard_Failure&) {
            return false;
        }
#else
        // One part, without names.
        StepTree::Part part;
        part.shape = importStep(path);
        if (part.shape.isNull()) {
            return false;
        }
        tree.parts.push_back(std::move(part));
        StepTree::Piece piece;
        piece.part = 0;
        tree.assemblies.push_back({{}, {piece}});
        return true;
#endif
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
            m_imports.erase(path);  // what was read from there before is no more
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
            quiet();
            STEPControl_Writer writer;
            if (writer.Transfer(unwrap(shape), STEPControl_AsIs) != IFSelect_RetDone) {
                return false;
            }
            return writer.Write(path.c_str()) == IFSelect_RetDone;
        } catch (const Standard_Failure&) {
            return false;
        }
    }

    bool exportStep(const Shape& shape, const std::string& path, std::uint32_t body,
                    const std::map<int, std::uint32_t>& colours) override {
#ifdef CTRL3D_HAVE_XCAF
        if (shape.isNull()) {
            return false;
        }
        if (body == 0 && colours.empty()) {
            return exportStep(shape, path);
        }
        try {
            quiet();
            const TopoDS_Shape occ = unwrap(shape);
            Handle(TDocStd_Document) document;
            XCAFApp_Application::GetApplication()->NewDocument("MDTV-XCAF", document);
            const Handle(XCAFDoc_ShapeTool) shapes = XCAFDoc_DocumentTool::ShapeTool(document->Main());
            const Handle(XCAFDoc_ColorTool) tool = XCAFDoc_DocumentTool::ColorTool(document->Main());
            const TDF_Label label = shapes->AddShape(occ, false);
            const auto colourOf = [](std::uint32_t argb) {
                return Quantity_Color(((argb >> 16) & 0xFF) / 255.0, ((argb >> 8) & 0xFF) / 255.0, (argb & 0xFF) / 255.0,
                                      Quantity_TOC_sRGB);
            };
            if (body != 0) {
                tool->SetColor(label, colourOf(body), XCAFDoc_ColorSurf);
            }
            // Faces are numbered as the mesh numbers them: in the order they are met in the shape.
            TopTools_IndexedMapOfShape faces;
            TopExp::MapShapes(occ, TopAbs_FACE, faces);
            for (const auto& [face, colour] : colours) {
                if (face < 0 || face >= faces.Extent()) {
                    continue;
                }
                TDF_Label part;
                if (shapes->AddSubShape(label, faces.FindKey(face + 1), part) && !part.IsNull()) {
                    tool->SetColor(part, colourOf(colour), XCAFDoc_ColorSurf);
                }
            }
            STEPCAFControl_Writer writer;
            if (!writer.Transfer(document, STEPControl_AsIs)) {
                return exportStep(shape, path);
            }
            return writer.Write(path.c_str()) == IFSelect_RetDone;
        } catch (const Standard_Failure&) {
            return exportStep(shape, path);
        }
#else
        (void)body;
        (void)colours;
        return exportStep(shape, path);
#endif
    }

    bool exportStep(const StepTree& tree, const std::string& path) override {
#ifdef CTRL3D_HAVE_XCAF
        if (tree.assemblies.empty() || tree.assemblies.front().pieces.empty()) {
            return false;
        }
        try {
            quiet();
            Handle(TDocStd_Document) document;
            XCAFApp_Application::GetApplication()->NewDocument("MDTV-XCAF", document);
            const Handle(XCAFDoc_ShapeTool) shapes = XCAFDoc_DocumentTool::ShapeTool(document->Main());
            const Handle(XCAFDoc_ColorTool) tool = XCAFDoc_DocumentTool::ColorTool(document->Main());
            const auto colourOf = [](std::uint32_t argb) {
                return Quantity_Color(((argb >> 16) & 0xFF) / 255.0, ((argb >> 8) & 0xFF) / 255.0, (argb & 0xFF) / 255.0, Quantity_TOC_sRGB);
            };
            const auto call = [](const TDF_Label& label, const std::string& name) {
                TDataStd_Name::Set(label, TCollection_ExtendedString(name.c_str(), Standard_True));
            };
            std::vector<TDF_Label> parts, wholes;
            const auto put = [&](const StepTree::Part& part, const TopoDS_Shape& shape) {
                const TDF_Label label = shapes->AddShape(shape, Standard_False);
                call(label, part.name);
                if (part.colour != 0) {
                    tool->SetColor(label, colourOf(part.colour), XCAFDoc_ColorSurf);
                }
                TopTools_IndexedMapOfShape faces;
                if (!part.faces.empty()) {
                    TopExp::MapShapes(shape, TopAbs_FACE, faces);
                }
                for (const auto& [face, colour] : part.faces) {
                    TDF_Label one;
                    if (face >= 0 && face < faces.Extent() && shapes->AddSubShape(label, faces.FindKey(face + 1), one) && !one.IsNull()) {
                        tool->SetColor(one, colourOf(colour), XCAFDoc_ColorSurf);
                    }
                }
                return label;
            };
            for (const StepTree::Part& part : tree.parts) {
                parts.push_back(put(part, unwrap(part.shape)));
            }
            for (const StepTree::Assembly& each : tree.assemblies) {
                wholes.push_back(shapes->NewShape());
                call(wholes.back(), each.name);
            }
            // The innermost first, so that each is whole when it is placed.
            for (const std::size_t i : tree.innermostFirst()) {
                for (const StepTree::Piece& piece : tree.assemblies[i].pieces) {
                    const std::array<double, 12>& m = piece.placement.m;
                    gp_Trsf trsf;
                    trsf.SetValues(m[0], m[1], m[2], m[3], m[4], m[5], m[6], m[7], m[8], m[9], m[10], m[11]);
                    TDF_Label what = piece.part >= 0 ? parts[static_cast<std::size_t>(piece.part)] : wholes[static_cast<std::size_t>(piece.assembly)];
                    TDF_Label placed;
                    if (trsf.ScaleFactor() < 0.0) {
                        // A mirrored one cannot be placed: it is a part of its own.
                        if (piece.part < 0) {
                            return false;
                        }
                        const StepTree::Part& part = tree.parts[static_cast<std::size_t>(piece.part)];
                        BRepBuilderAPI_Transform mover(unwrap(part.shape), trsf, Standard_True);
                        placed = shapes->AddComponent(wholes[i], put(part, mover.Shape()), TopLoc_Location());
                    } else {
                        trsf.SetScaleFactor(1.0);  // a hair off it by the rounding in the file
                        placed = shapes->AddComponent(wholes[i], what, TopLoc_Location(trsf));
                    }
                    if (placed.IsNull()) {
                        return false;
                    }
                    call(placed, piece.name);
                    if (piece.colour != 0) {
                        tool->SetColor(placed, colourOf(piece.colour), XCAFDoc_ColorSurf);
                    }
                }
            }
            shapes->UpdateAssemblies();
            STEPCAFControl_Writer writer;
            writer.SetNameMode(Standard_True);
            writer.SetColorMode(Standard_True);
            if (!writer.Transfer(document, STEPControl_AsIs) || writer.Write(path.c_str()) != IFSelect_RetDone) {
                return false;
            }
            return plainStep(path);
        } catch (const Standard_Failure&) {
            return false;
        }
#else
        (void)tree;
        (void)path;
        return false;
#endif
    }

private:
#ifdef CTRL3D_HAVE_XCAF
    // The names beyond ASCII as ISO 10303-21 writes them (\X2\....\X0\); the writer leaves them as they are.
    static bool plainStep(const std::string& path) {
        const std::filesystem::path file(std::u8string(path.begin(), path.end()));
        std::ifstream in(file, std::ios::binary);
        const std::string text((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
        in.close();
        if (std::none_of(text.begin(), text.end(), [](char c) { return static_cast<unsigned char>(c) > 126; })) {
            return !text.empty();
        }
        std::string plain;
        plain.reserve(text.size() + text.size() / 16);
        bool wide = false;
        for (std::size_t i = 0; i < text.size();) {
            const auto c = static_cast<unsigned char>(text[i]);
            const std::size_t more = c < 0x80 ? 0 : c < 0xE0 ? 1 : c < 0xF0 ? 2 : 3;
            if (more == 0) {
                if (wide) {
                    plain += "\\X0\\";
                    wide = false;
                }
                plain += text[i++];
                continue;
            }
            std::uint32_t code = c & (0x3Fu >> more);
            for (std::size_t k = 1; k <= more && i + k < text.size(); ++k) {
                code = (code << 6) | (static_cast<unsigned char>(text[i + k]) & 0x3Fu);
            }
            i += more + 1;
            if (!wide) {
                plain += "\\X2\\";
                wide = true;
            }
            char hex[16];
            if (code > 0xFFFF) {
                std::snprintf(hex, sizeof(hex), "%04X%04X", 0xD800u + ((code - 0x10000u) >> 10), 0xDC00u + (code & 0x3FFu));
            } else {
                std::snprintf(hex, sizeof(hex), "%04X", static_cast<unsigned>(code));
            }
            plain += hex;
        }
        std::ofstream out(file, std::ios::binary | std::ios::trunc);
        out << plain;
        return static_cast<bool>(out);
    }
#endif
    std::map<std::string, Shape> m_imports;
};

}  // namespace

std::unique_ptr<Kernel> createKernel() {
    return std::make_unique<OcctKernel>();
}

}  // namespace ctrl3d::geom
