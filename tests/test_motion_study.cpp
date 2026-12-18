#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <filesystem>

#include "ctrl3d/core/MotionStudy.h"
#include "ctrl3d/view/Video.h"

using namespace ctrl3d::core;
using Catch::Approx;

namespace {

motion::Model screwAxis() {
    motion::Model m;
    m.name = "X drive";
    motion::Element motor, screw, load;
    motor.tag = "-M1", motor.type = motion::ElementType::Motor, motor.kind = "servo";
    motor.params = {{"n", 3000}, {"P", 0.4}, {"nN", 3000}, {"J", 0.00004}};
    screw.tag = "-W1", screw.type = motion::ElementType::Screw, screw.from = "-M1", screw.kind = "ball screw", screw.params = {{"lead", 5}, {"eta", 1}};
    load.tag = "-R1", load.type = motion::ElementType::LinearLoad, load.from = "-W1", load.kind = "carriage", load.params = {{"m", 30}, {"mu", 0}};
    m.elements = {motor, screw, load};
    return m;
}

std::vector<Joint> joints() {
    Component base, table, screw;
    base.id = 1, table.id = 2, screw.id = 3;
    Joint slide = makeJoint(Joint::Type::Prismatic, base, table, {0, 0, 0}, {1, 0, 0});
    slide.id = 1, slide.low = 0, slide.high = 400;
    Joint turn = makeJoint(Joint::Type::Revolute, base, screw, {0, 0, 0}, {1, 0, 0});
    turn.id = 2, turn.low = -1e9, turn.high = 1e9, turn.driver = 1, turn.ratio = 360.0 / 5.0;
    return {slide, turn};
}

}  // namespace

TEST_CASE("a study driven by a drive train: its frames, the joints they set") {
    study::Study s;
    s.name = "Axis X";
    s.drive = "X drive";
    s.profile.element = "-R1";
    s.profile.distance = 400;
    s.profile.speed = 0.25;
    s.profile.accel = 2;
    s.profile.dwell = 0.3;
    s.fps = 25;
    s.bindings = {{1, "-R1", "position", 1.0, 0.0}, {9, "-M1", "angle", 1.0, 0.0}};
    const auto line = study::timeline(s, screwAxis());
    REQUIRE(line.problems.empty());
    CHECK(line.element == "-R1");
    CHECK(line.duration == Approx(2.0 * (0.125 + 368.75 / 250.0 + 0.125) + 0.6).margin(0.01));  // two moves, two dwells
    CHECK(line.frames.size() == static_cast<std::size_t>(std::floor(line.duration * 25 + 1e-9)) + 1);
    // Halfway along, at speed.
    const auto& mid = line.frames[study::frameAt(line, 1.0)];
    CHECK(mid.t == Approx(1.0));
    CHECK(mid.values[0].second == Approx(mid.position));
    CHECK(mid.speed == Approx(0.25));
    CHECK(mid.motorSpeed == Approx(3000.0));
    // The motor's angle: 72 degrees per millimetre of a 5 mm lead.
    CHECK(mid.values[1].second == Approx(mid.position / 5.0 * 360.0).epsilon(1e-3));
    // The joints: the table where the frame says, the screw following it.
    const auto set = study::jointsAt(joints(), mid);
    CHECK(set[0].value == Approx(mid.position));
    CHECK(set[1].value == Approx(mid.position * 72.0));
    // Within its limits at the far end.
    study::Frame far;
    far.values = {{1, 900.0}};
    CHECK(study::jointsAt(joints(), far)[0].value == 400.0);
    // Its text.
    const auto back = study::studyFromText(study::studyText(s));
    REQUIRE(back);
    CHECK(back->drive == "X drive");
    CHECK(back->profile.distance == 400);
    CHECK(back->profile.back);
    CHECK(back->bindings.size() == 2);
    CHECK(back->bindings[1].quantity == "angle");
    CHECK(back->fps == 25);
    CHECK_FALSE(study::studyFromText("nothing"));
}

TEST_CASE("a study through the poses") {
    auto j = joints();
    std::vector<Pose> poses(2);
    poses[0].id = 1, poses[0].values = {{1, 0.0}};
    poses[1].id = 2, poses[1].seconds = 2.0, poses[1].values = {{1, 300.0}};
    const auto line = study::posesTimeline(j, poses, 10);
    REQUIRE(line.problems.empty());
    CHECK(line.duration == Approx(2.0));
    CHECK(line.frames.size() == 21);
    CHECK(study::jointsAt(j, line.frames.back())[0].value == Approx(300.0));
    CHECK_FALSE(study::posesTimeline(j, {}, 10).problems.empty());
}

TEST_CASE("pictures of a moved assembly and a sequence of them") {
    using namespace ctrl3d;
    geom::AssemblyResult built;
    // One triangle for each of two components.
    built.mesh.positions = {0, 0, 0, 10, 0, 0, 0, 10, 0, 100, 0, 0, 110, 0, 0, 100, 10, 0};
    built.mesh.indices = {0, 1, 2, 3, 4, 5};
    built.mesh.triangleFace = {0, 1};
    built.parts = {{1, 0, 3, 0, 1, 0, 0}, {2, 3, 3, 1, 1, 0, 0}};
    std::vector<Component> shown(2), now(2);
    shown[0].id = now[0].id = 1;
    shown[1].id = now[1].id = 2;
    now[1].placement = Transform::translation(0, 50, 0);
    const auto moved = view::posedMesh(built, shown, now);
    CHECK(moved.positions[0] == 0.0f);
    CHECK(moved.positions[10] == 50.0f);
    const auto cam = view::fitCamera(moved, 320, 180, view::isometricRotation());
    CHECK(cam.scale > 0.0f);
    auto picture = view::renderPicture(moved, cam, 320, 180, view::Style{});
    REQUIRE(picture.size() == 320u * 180u);
    std::size_t drawn = 0;
    for (const auto p : picture) drawn += p != 0xFFFFFFFFu;
    CHECK(drawn > 50);
    const auto before = picture;
    view::drawText(picture, 320, 180, 4, 4, {"T 1.50 S", "-R1 12.5 MM"}, 1);
    CHECK(picture != before);
    const auto folder = std::filesystem::temp_directory_path() / "ctrl3d_frames";
    std::filesystem::remove_all(folder);
    auto sink = view::pngSequence(folder.string());
    CHECK(sink->add(picture, 320, 180));
    CHECK(sink->add(picture, 320, 180));
    CHECK(sink->finish());
    CHECK(std::filesystem::exists(folder / "frame_00002.png"));
    std::error_code cleanup;
    std::filesystem::remove_all(folder, cleanup);  // a file still held open on Windows: left for the temp folder
}
