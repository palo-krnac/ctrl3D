#include <catch2/catch_test_macros.hpp>

#include "ctrl3d/geom/Kernel.h"

using namespace ctrl3d::geom;

TEST_CASE("the kernel makes and tessellates a box") {
    const auto kernel = createKernel();
    REQUIRE(kernel != nullptr);
    CHECK_FALSE(kernel->name().empty());

    const Shape box = kernel->makeBox(100.0, 60.0, 40.0);
    REQUIRE_FALSE(box.isNull());

    const Mesh mesh = kernel->tessellate(box);
    CHECK(mesh.indices.size() % 3 == 0);
    CHECK(mesh.triangleCount() >= 12);
    CHECK(mesh.positions.size() % 3 == 0);

    for (const std::uint32_t index : mesh.indices) {
        REQUIRE(index < mesh.positions.size() / 3);
    }
}

TEST_CASE("a box with a zero side is rejected") {
    const auto kernel = createKernel();
    CHECK(kernel->makeBox(0.0, 10.0, 10.0).isNull());
    CHECK(kernel->tessellate(Shape{}).empty());
}
