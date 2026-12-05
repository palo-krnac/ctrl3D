#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <filesystem>
#include <string>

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

TEST_CASE("a shape survives a trip through a B-rep file") {
    const auto kernel = ctrl3d::geom::createKernel();
    if (!kernel->isExact()) {
        return;  // the stub kernel has no B-rep
    }
    const ctrl3d::geom::Shape box = kernel->makeBox(30, 20, 10);
    const std::string path =
        (std::filesystem::temp_directory_path() / "ctrl3d_box_test.brep").generic_string();
    REQUIRE(kernel->exportBrep(box, path));
    const ctrl3d::geom::Shape read = kernel->importBrep(path);
    REQUIRE_FALSE(read.isNull());
    CHECK(kernel->volume(read) == Catch::Approx(6000.0));
    CHECK_FALSE(kernel->tessellate(read).indices.empty());
    CHECK(kernel->importBrep(path + ".missing").isNull());
    std::error_code ignored;
    std::filesystem::remove(path, ignored);
}
