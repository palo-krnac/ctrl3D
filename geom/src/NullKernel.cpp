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
        return Shape(mesh);
    }

    Mesh tessellate(const Shape& shape, double) override {
        if (shape.isNull()) {
            return {};
        }
        return *std::static_pointer_cast<Mesh>(shape.impl());
    }

    bool exportStep(const Shape&, const std::string&) override { return false; }
};

}  // namespace

std::unique_ptr<Kernel> createKernel() {
    return std::make_unique<NullKernel>();
}

}  // namespace ctrl3d::geom
