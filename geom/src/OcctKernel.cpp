// Open CASCADE implementation of the geometry interface.
// This is the only file in the project that includes OCCT headers.

#include "ctrl3d/geom/Kernel.h"

#include <BRepMesh_IncrementalMesh.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRep_Tool.hxx>
#include <IFSelect_ReturnStatus.hxx>
#include <Poly_Triangulation.hxx>
#include <STEPControl_Writer.hxx>
#include <Standard_Failure.hxx>
#include <Standard_Version.hxx>
#include <TopAbs_Orientation.hxx>
#include <TopAbs_ShapeEnum.hxx>
#include <TopExp_Explorer.hxx>
#include <TopLoc_Location.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Shape.hxx>
#include <gp_Pnt.hxx>

#include <utility>

namespace ctrl3d::geom {
namespace {

const TopoDS_Shape& unwrap(const Shape& shape) {
    return *std::static_pointer_cast<TopoDS_Shape>(shape.impl());
}

class OcctKernel final : public Kernel {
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

    Mesh tessellate(const Shape& shape, double linearDeflection) override {
        Mesh mesh;
        if (shape.isNull()) {
            return mesh;
        }
        const TopoDS_Shape& occ = unwrap(shape);
        try {
            BRepMesh_IncrementalMesh mesher(occ, linearDeflection);
            (void)mesher;

            for (TopExp_Explorer it(occ, TopAbs_FACE); it.More(); it.Next()) {
                const TopoDS_Face& face = TopoDS::Face(it.Current());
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
                }
            }
        } catch (const Standard_Failure&) {
            return {};
        }
        return mesh;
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
};

}  // namespace

std::unique_ptr<Kernel> createKernel() {
    return std::make_unique<OcctKernel>();
}

}  // namespace ctrl3d::geom
