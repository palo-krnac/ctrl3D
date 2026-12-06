// Stub kernel used when the project is built without Open CASCADE.
// It only knows a box as a mesh, so the core and the UI can be developed
// and tested without the heavy dependency.

#include "ctrl3d/geom/Kernel.h"

namespace ctrl3d::geom {
namespace {

class NullKernel final : public Kernel {
public:
    std::string name() const override { return "stub"; }
    bool isExact() const override { return false; }

    Shape makeBox(double dx, double dy, double dz) override {
        if (dx <= 0.0 || dy <= 0.0 || dz <= 0.0) {
            return {};
        }
        auto mesh = std::make_shared<Mesh>();
        const auto x = static_cast<float>(dx);
        const auto y = static_cast<float>(dy);
        const auto z = static_cast<float>(dz);
        mesh->positions = {
            0, 0, 0,  x, 0, 0,  x, y, 0,  0, y, 0,
            0, 0, z,  x, 0, z,  x, y, z,  0, y, z,
        };
        mesh->indices = {
            0, 2, 1,  0, 3, 2,   // bottom (z = 0)
            4, 5, 6,  4, 6, 7,   // top (z = dz)
            0, 1, 5,  0, 5, 4,   // y = 0
            3, 6, 2,  3, 7, 6,   // y = dy
            0, 7, 3,  0, 4, 7,   // x = 0
            1, 2, 6,  1, 6, 5,   // x = dx
        };
        mesh->triangleFace = {0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 5};
        const int corners[12][2] = {{0, 1}, {1, 2}, {2, 3}, {3, 0}, {4, 5}, {5, 6},
                                    {6, 7}, {7, 4}, {0, 4}, {1, 5}, {2, 6}, {3, 7}};
        for (const auto& edge : corners) {
            std::vector<float> line;
            for (const int corner : edge) {
                for (int k = 0; k < 3; ++k) {
                    line.push_back(mesh->positions[static_cast<std::size_t>(corner) * 3 + k]);
                }
            }
            mesh->edges.push_back(std::move(line));
        }
        return Shape(mesh);
    }

    Mesh tessellate(const Shape& shape, const MeshQuality&) override {
        if (shape.isNull()) {
            return {};
        }
        return *std::static_pointer_cast<Mesh>(shape.impl());
    }

    // The stub has no solid modelling: features cannot build geometry.
    Shape extrude(const std::vector<core::Profile>&, const core::SketchFrame&, double, double) override {
        return {};
    }
    Shape revolve(const std::vector<core::Profile>&, const core::SketchFrame&, const core::Point2&,
                  const core::Point2&, double, double) override {
        return {};
    }
    Shape sweep(const std::vector<core::Profile>&, const core::SketchFrame&, const core::Path&,
                const core::SketchFrame&) override {
        return {};
    }
    Shape loft(const std::vector<core::Loop>&, const std::vector<core::SketchFrame>&, bool) override {
        return {};
    }
    Shape transformed(const Shape&, const core::Transform&) override { return {}; }
    Shape compound(const std::vector<Shape>&) override { return {}; }
    Shape fuse(const Shape&, const Shape&) override { return {}; }
    Shape cut(const Shape&, const Shape&) override { return {}; }
    Shape fillet(const Shape&, const std::vector<int>&, double) override { return {}; }
    Shape chamfer(const Shape&, const std::vector<int>&, double) override { return {}; }
    Shape shell(const Shape&, const std::vector<int>&, double, bool) override { return {}; }
    Shape draft(const Shape&, const std::vector<int>&, int, double) override { return {}; }
    Shape pieceAt(const Shape&, const std::array<double, 3>&) override { return {}; }
    double extent(const Shape&) override { return 0.0; }
    double volume(const Shape&) override { return 0.0; }
    ShapeProperties properties(const Shape&) override { return {}; }

    bool exportStep(const Shape&, const std::string&) override { return false; }
    Shape importStep(const std::string&) override { return {}; }
    Shape importBrep(const std::string&) override { return {}; }
    bool exportBrep(const Shape&, const std::string&) override { return false; }
};

}  // namespace

std::unique_ptr<Kernel> createKernel() {
    return std::make_unique<NullKernel>();
}

}  // namespace ctrl3d::geom
