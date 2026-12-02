// Open CASCADE implementation of the geometry interface.
// This is the only file in the project that includes OCCT headers.

#include "ctrl3d/geom/Kernel.h"

#include <BRepAdaptor_Curve.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepFilletAPI_MakeChamfer.hxx>
#include <BRepFilletAPI_MakeFillet.hxx>
#include <BRepGProp.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <GCPnts_TangentialDeflection.hxx>
#include <GProp_GProps.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRep_Tool.hxx>
#include <Bnd_Box.hxx>
#include <IFSelect_ReturnStatus.hxx>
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
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Shape.hxx>
#include <TopoDS_Wire.hxx>
#include <gp_Ax2.hxx>
#include <gp_Ax3.hxx>
#include <gp_Circ.hxx>
#include <gp_Dir.hxx>
#include <gp_Pln.hxx>
#include <gp_Vec.hxx>
#include <gp_Pnt.hxx>

#include <algorithm>
#include <cmath>
#include <map>
#include <utility>

namespace ctrl3d::geom {
namespace {

const TopoDS_Shape& unwrap(const Shape& shape) {
    return *std::static_pointer_cast<TopoDS_Shape>(shape.impl());
}

// Axes of a sketch plane in model space; see core::SketchPlane.
struct Frame {
    gp_Dir x;
    gp_Dir y;
    gp_Dir normal;
    double offset = 0.0;  // distance of the working plane along the normal

    gp_Pnt point(const core::Point2& p) const {
        return gp_Pnt(p.x * x.X() + p.y * y.X() + offset * normal.X(),
                      p.x * x.Y() + p.y * y.Y() + offset * normal.Y(),
                      p.x * x.Z() + p.y * y.Z() + offset * normal.Z());
    }
};

Frame frameOf(core::SketchPlane plane) {
    switch (plane) {
        case core::SketchPlane::Top:   return {gp_Dir(1, 0, 0), gp_Dir(0, 0, -1), gp_Dir(0, 1, 0)};
        case core::SketchPlane::Right: return {gp_Dir(0, 0, -1), gp_Dir(0, 1, 0), gp_Dir(1, 0, 0)};
        case core::SketchPlane::Front: break;
    }
    return {gp_Dir(1, 0, 0), gp_Dir(0, 1, 0), gp_Dir(0, 0, 1)};
}

// Wire of a loop. Polygons keep the order of their points; a circle runs
// counter-clockwise about the plane normal.
TopoDS_Wire wireOf(const core::Loop& loop, const Frame& frame) {
    if (loop.isCircle) {
        const gp_Ax2 axis(frame.point(loop.center), frame.normal, frame.x);
        const TopoDS_Edge edge = BRepBuilderAPI_MakeEdge(gp_Circ(axis, loop.radius));
        return BRepBuilderAPI_MakeWire(edge);
    }
    BRepBuilderAPI_MakePolygon polygon;
    for (const core::Point2& p : loop.points) {
        polygon.Add(frame.point(p));
    }
    polygon.Close();
    return polygon.Wire();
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
                return maker.IsDone() ? Shape(std::make_shared<TopoDS_Shape>(maker.Shape())) : Shape();
            }
            BRepFilletAPI_MakeFillet maker(occ);
            if (!addEdges(maker, occ, ids, size)) {
                return {};
            }
            maker.Build();
            return maker.IsDone() ? Shape(std::make_shared<TopoDS_Shape>(maker.Shape())) : Shape();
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
            return Shape(std::make_shared<TopoDS_Shape>(maker.Shape()));
        } catch (const Standard_Failure&) {
            return {};
        }
    }

    Shape extrude(const std::vector<core::Profile>& profiles, core::SketchPlane plane,
                  double from, double to) override {
        const double depth = to - from;
        if (profiles.empty() || depth <= 0.0) {
            return {};
        }
        try {
            Frame frame = frameOf(plane);
            frame.offset = from;
            const gp_Pln surface(gp_Ax3(frame.point({0.0, 0.0}), frame.normal, frame.x));
            const gp_Vec direction(frame.normal.X() * depth, frame.normal.Y() * depth,
                                   frame.normal.Z() * depth);
            TopoDS_Shape result;
            for (const core::Profile& profile : profiles) {
                BRepBuilderAPI_MakeFace face(surface, wireOf(profile.outer, frame), Standard_True);
                for (const core::Loop& hole : profile.holes) {
                    TopoDS_Wire wire = wireOf(hole, frame);
                    if (hole.isCircle) {
                        wire.Reverse();  // holes run clockwise
                    }
                    face.Add(wire);
                }
                if (!face.IsDone()) {
                    return {};
                }
                const TopoDS_Shape prism = BRepPrimAPI_MakePrism(face.Face(), direction).Shape();
                if (result.IsNull()) {
                    result = prism;
                } else {
                    BRepAlgoAPI_Fuse fuser(result, prism);
                    if (!fuser.IsDone()) {
                        return {};
                    }
                    result = fuser.Shape();
                }
            }
            return Shape(std::make_shared<TopoDS_Shape>(result));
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
            return Shape(std::make_shared<TopoDS_Shape>(fuser.Shape()));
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
            return Shape(std::make_shared<TopoDS_Shape>(cutter.Shape()));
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

    Mesh tessellate(const Shape& shape, double linearDeflection) override {
        Mesh mesh;
        if (shape.isNull()) {
            return mesh;
        }
        const TopoDS_Shape& occ = unwrap(shape);
        try {
            if (linearDeflection <= 0.0) {
                Bnd_Box box;
                BRepBndLib::Add(occ, box);
                const double diagonal = box.IsVoid() ? 100.0 : std::sqrt(box.SquareExtent());
                linearDeflection = std::clamp(diagonal * 0.001, 0.02, 2.0);
            }
            // Angular deflection 0.35 rad; faces are meshed in parallel.
            BRepMesh_IncrementalMesh mesher(occ, linearDeflection, Standard_False, 0.35,
                                            Standard_True);
            (void)mesher;

            TopTools_IndexedMapOfShape faces;
            TopExp::MapShapes(occ, TopAbs_FACE, faces);
            for (int faceIndex = 1; faceIndex <= faces.Extent(); ++faceIndex) {
                const TopoDS_Face& face = TopoDS::Face(faces(faceIndex));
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
                const GCPnts_TangentialDeflection points(curve, 0.2, linearDeflection);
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
            STEPControl_Reader reader;
            if (reader.ReadFile(path.c_str()) != IFSelect_RetDone) {
                return {};
            }
            reader.TransferRoots();
            const TopoDS_Shape result = reader.OneShape();
            if (result.IsNull()) {
                return {};
            }
            const Shape shape(std::make_shared<TopoDS_Shape>(result));
            m_imports.emplace(path, shape);
            return shape;
        } catch (const Standard_Failure&) {
            return {};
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
