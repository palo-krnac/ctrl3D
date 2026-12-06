#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <filesystem>
#include <fstream>

#include "ctrl3d/geom/Kernel.h"
#include "ctrl3d/view/PathTracer.h"

using namespace ctrl3d;
using Catch::Approx;

namespace {
int red(std::uint32_t pixel) { return static_cast<int>((pixel >> 16) & 0xFF); }
int green(std::uint32_t pixel) { return static_cast<int>((pixel >> 8) & 0xFF); }
int blue(std::uint32_t pixel) { return static_cast<int>(pixel & 0xFF); }
}  // namespace

TEST_CASE("The path tracer finds the model with its rays", "[render]") {
    const auto kernel = geom::createKernel();
    const geom::Mesh mesh = kernel->tessellate(kernel->makeBox(100.0, 60.0, 40.0));
    view::RenderOptions options;
    options.width = 48;
    options.height = 36;
    options.threads = 2;
    view::PathTracer tracer(mesh, {}, view::isometricCamera(mesh, 48, 36), options);

    float distance = 0.0f;
    REQUIRE(tracer.hit({50.0f, 30.0f, 200.0f}, {0.0f, 0.0f, -1.0f}, distance));
    CHECK(distance == Approx(160.0f));
    CHECK_FALSE(tracer.hit({50.0f, 30.0f, 200.0f}, {0.0f, 0.0f, 1.0f}, distance));
    CHECK_FALSE(tracer.hit({500.0f, 30.0f, 200.0f}, {0.0f, 0.0f, -1.0f}, distance));
}

TEST_CASE("A rendered box stands on a floor, lit and shadowed", "[render]") {
    const auto kernel = geom::createKernel();
    const geom::Mesh mesh = kernel->tessellate(kernel->makeBox(100.0, 60.0, 40.0));
    view::RenderOptions options;
    options.width = 64;
    options.height = 48;
    options.threads = 2;
    view::Surface paint;
    paint.r = 0.9f;
    paint.g = 0.1f;
    paint.b = 0.1f;
    const view::Camera camera = view::isometricCamera(mesh, 64, 48);
    view::PathTracer tracer(mesh, paint, camera, options);
    CHECK(tracer.passes() == 0);
    for (int i = 0; i < 24; ++i) {
        tracer.renderPass();
    }
    CHECK(tracer.passes() == 24);
    const std::vector<std::uint32_t> picture = tracer.image();
    REQUIRE(picture.size() == 64u * 48u);

    // The middle of the picture is the box, painted red.
    const std::uint32_t middle = picture[24 * 64 + 32];
    CHECK(red(middle) > green(middle) + 40);
    CHECK(red(middle) > blue(middle) + 40);
    // The top corner is the bright backdrop, the bottom edge the grey floor.
    const std::uint32_t backdrop = picture[1 * 64 + 2];
    CHECK(red(backdrop) > 200);
    CHECK(std::abs(red(backdrop) - blue(backdrop)) < 12);
    const std::uint32_t floor = picture[46 * 64 + 2];
    CHECK(red(floor) > 60);
    CHECK(std::abs(red(floor) - green(floor)) < 25);

    // The same seed gives the same picture.
    view::PathTracer again(mesh, paint, camera, options);
    for (int i = 0; i < 24; ++i) {
        again.renderPass();
    }
    CHECK(again.image() == picture);

    // Without a floor and a lens the picture is still made.
    options.floor = false;
    options.perspective = false;
    view::PathTracer plain(mesh, paint, camera, options);
    plain.renderPass();
    CHECK(red(plain.image()[46 * 64 + 2]) > 200);  // the backdrop where the floor was

    const std::string path = (std::filesystem::temp_directory_path() / "ctrl3d_render_test.png").string();
    REQUIRE(view::writePng(picture, 64, 48, path));
    std::string bytes;
    {
        std::ifstream file(path, std::ios::binary);
        bytes.assign(std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>());
    }
    std::filesystem::remove(path);
    CHECK(bytes.substr(1, 3) == "PNG");
    CHECK(bytes.size() > 64u * 48u * 3u);
    CHECK_FALSE(view::writePng(picture, 640, 480, path));
}

TEST_CASE("Materials look like what they are", "[render]") {
    core::Appearance steel;
    steel.material = "stainless";
    const view::Surface metal = view::surfaceOf(steel);
    CHECK(metal.metallic == 1.0f);
    core::Appearance printed;
    printed.material = "pla";
    printed.color = 0xFF2060C0;
    const view::Surface plastic = view::surfaceOf(printed);
    CHECK(plastic.metallic == 0.0f);
    CHECK(plastic.b > plastic.r);
    CHECK(view::surfaceOf({}).roughness == Approx(0.4f));
}
