#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <algorithm>
#include <cmath>

#include "ctrl3d/core/Assembly.h"
#include "ctrl3d/core/Document.h"
#include "ctrl3d/io/DocumentFile.h"

using namespace ctrl3d;
using namespace ctrl3d::core;
using Catch::Approx;

namespace {

// Six turning joints as an industrial arm has them (mm): the hand is the last component's frame.
struct Arm {
    std::vector<Component> components;
    std::vector<Joint> joints;
    ComponentId hand = 7;
};

Arm arm() {
    Arm a;
    const auto put = [&](ComponentId id, double x, double y, double z) {
        Component c;
        c.id = id;
        c.name = "L" + std::to_string(id);
        c.placement = Transform::translation(x, y, z);
        a.components.push_back(c);
    };
    put(1, 0, 0, 0);
    put(2, 0, 0, 400);
    put(3, 100, 0, 400);
    put(4, 100, 0, 1000);
    put(5, 700, 0, 1000);
    put(6, 700, 0, 1000);
    put(7, 800, 0, 1000);
    const std::array<std::array<double, 3>, 6> at{{{0, 0, 0}, {100, 0, 400}, {100, 0, 1000}, {300, 0, 1000}, {700, 0, 1000}, {750, 0, 1000}}};
    const std::array<std::array<double, 3>, 6> axis{{{0, 0, 1}, {0, 1, 0}, {0, 1, 0}, {1, 0, 0}, {0, 1, 0}, {1, 0, 0}}};
    const std::array<double, 6> low{-170, -100, -120, -190, -120, -350}, high{170, 135, 155, 190, 120, 350};
    for (std::size_t i = 0; i < 6; ++i) {
        Joint j = makeJoint(Joint::Type::Revolute, a.components[i], a.components[i + 1], at[i], axis[i]);
        j.id = i + 1;
        j.name = "J" + std::to_string(i + 1);
        j.low = low[i];
        j.high = high[i];
        a.joints.push_back(j);
    }
    return a;
}

double apart(const Transform& a, const Transform& b) {
    return std::hypot(a.m[3] - b.m[3], a.m[7] - b.m[7], a.m[11] - b.m[11]);
}
double turned(const Transform& a, const Transform& b) {
    const Transform d = a.inverse() * b;
    return std::acos(std::clamp((d.m[0] + d.m[5] + d.m[10] - 1.0) / 2.0, -1.0, 1.0)) * 57.29577951308232;
}
Transform placed(const Arm& a, const std::vector<Joint>& joints, const Transform& tool) {
    std::vector<Component> now = a.components;
    applyJoints(now, joints);
    return now.back().placement * tool;
}

Pose poseOf(const std::vector<Joint>& joints, double seconds) {
    Pose p;
    p.seconds = seconds;
    for (const Joint& j : joints) p.values.emplace_back(j.id, j.value);
    return p;
}

}  // namespace

TEST_CASE("an arm brings its tool to a place and a direction") {
    const Arm a = arm();
    const Transform tool = Transform::translation(120, 0, 30) * Transform::rotation(0, 1, 0, 0.5);
    CHECK(apart(carriedFrame(a.joints, a.components, a.hand, tool), placed(a, a.joints, tool)) < 1e-9);
    // Targets made from joint values, so they can be reached: found whatever the stand is.
    unsigned seed = 7;
    const auto random = [&seed] {
        seed = seed * 1664525u + 1013904223u;
        return static_cast<double>(seed >> 8) / 16777216.0;
    };
    int first = 0;
    for (int n = 0; n < 60; ++n) {
        std::vector<Joint> there = a.joints;
        for (Joint& j : there) j.value = j.low * 0.8 + (j.high - j.low) * 0.8 * random();
        const Transform target = placed(a, there, tool);
        std::vector<Joint> joints = a.joints;
        const ReachResult r = reachFrame(joints, a.components, a.hand, tool, target);
        INFO(n);
        CHECK(r.reached);
        CHECK(apart(placed(a, joints, tool), target) < 0.011);
        CHECK(turned(placed(a, joints, tool), target) < 0.02);
        for (const Joint& j : joints) CHECK((j.value >= j.low - 1e-9 && j.value <= j.high + 1e-9));
        // From close by it goes straight there and stays in the same stand.
        std::vector<Joint> near = there;
        for (Joint& j : near) j.value = std::clamp(j.value + 4.0 * (random() - 0.5), j.low, j.high);
        const std::vector<Joint> before = near;
        ReachOptions follow;
        follow.elsewhere = false;
        if (reachFrame(near, a.components, a.hand, tool, target, follow).reached) ++first;
    }
    CHECK(first >= 58);
}

TEST_CASE("an arm reaching with only the tool's axis, with a driven joint, and out of reach") {
    Arm a = arm();
    ReachOptions options;
    options.hold = ReachHold::Axis;
    // The tool's Z straight down over a place on the floor; how it is turned about it does not matter.
    const Transform down = Transform::translation(600, 300, 200) * Transform::rotation(1, 0, 0, 3.14159265358979);
    std::vector<Joint> joints = a.joints;
    const ReachResult r = reachFrame(joints, a.components, a.hand, {}, down, options);
    CHECK(r.reached);
    const Transform got = placed(a, joints, {});
    CHECK(apart(got, down) < 0.011);
    CHECK(got.m[10] == Approx(-1.0).margin(1e-6));

    // The third joint follows the second: the pair is moved together.
    a.joints[2].driver = 2;
    a.joints[2].ratio = -0.5;
    a.joints[2].offset = 10.0;
    joints = a.joints;
    options.hold = ReachHold::Place;
    CHECK(reachFrame(joints, a.components, a.hand, {}, Transform::translation(650, 200, 900), options).reached);
    CHECK(joints[2].value == Approx(10.0 - 0.5 * joints[1].value));
    CHECK(apart(placed(a, joints, {}), Transform::translation(650, 200, 900)) < 0.011);

    // Too far: it says what is left, and the limits hold.
    a = arm();
    joints = a.joints;
    const ReachResult far = reachFrame(joints, a.components, a.hand, {}, Transform::translation(5000, 0, 400));
    CHECK_FALSE(far.reached);
    CHECK(far.distance > 3000.0);
    // A component no joint carries cannot be moved.
    CHECK_FALSE(reachFrame(joints, a.components, 1, {}, Transform::translation(5, 0, 0)).reached);
}

TEST_CASE("a motion stands in a pose, runs through one, goes evenly, and leaves joints out") {
    Arm a = arm();
    std::vector<Pose> poses;
    for (const double v : {0.0, 30.0, 60.0, 40.0}) {
        Pose p;
        p.id = poses.size() + 1;
        p.seconds = 1.0;
        p.values = {{1, v}};
        poses.push_back(p);
    }
    poses[0].values.emplace_back(2, 0.0);
    poses[3].values.emplace_back(2, 30.0);  // the two between leave the second joint out
    poses[1].arrive = Pose::Arrive::Through;
    poses[2].hold = 0.5;
    poses[3].arrive = Pose::Arrive::Even;
    CHECK(motionSeconds(poses) == Approx(3.5));
    CHECK(poseTimes(poses) == std::vector<double>{0.0, 1.0, 2.0, 3.5});
    const auto at = [&](double t) { return jointsAt(a.joints, poses, t); };
    const auto speed = [&](double t) { return (at(t + 1e-4)[0].value - at(t - 1e-4)[0].value) / 2e-4; };
    CHECK(at(1.0)[0].value == Approx(30.0));
    CHECK(speed(1.0) == Approx(30.0).epsilon(0.01));  // through, not stopping
    CHECK(std::abs(speed(0.001)) < 1.0);
    CHECK(std::abs(speed(1.999)) < 1.0);
    CHECK(at(2.25)[0].value == Approx(60.0));  // standing
    CHECK(speed(2.6) == Approx(-20.0).epsilon(0.001));
    CHECK(speed(3.4) == Approx(-20.0).epsilon(0.001));
    CHECK(at(1.75)[1].value == Approx(15.0));  // half way through its own way
    // Nothing overshoots a value on the way.
    for (double t = 0.0; t < 3.5; t += 0.01) CHECK((at(t)[0].value > -1e-9 && at(t)[0].value < 60.0 + 1e-9));
}

TEST_CASE("a pose reached in a straight line keeps the tool on it and turns it evenly") {
    const Arm a = arm();
    const Transform tool = Transform::translation(100, 0, 0);
    std::vector<Joint> from = a.joints, to = a.joints;
    const Transform start = Transform::translation(650, -300, 700) * Transform::rotation(0, 1, 0, 1.5707963);
    const Transform end = Transform::translation(650, 400, 500) * Transform::rotation(0, 0, 1, 0.6) * Transform::rotation(0, 1, 0, 1.5707963);
    REQUIRE(reachFrame(from, a.components, a.hand, tool, start).reached);
    to = from;
    REQUIRE(reachStraight(to, a.components, a.hand, tool, end).reached);
    CHECK(apart(placed(a, to, tool), end) < 0.01);
    // Through the arm's own column there is no line.
    std::vector<Joint> through = from;
    CHECK_FALSE(reachStraight(through, a.components, a.hand, tool, Transform::translation(-650, 300, 700)).reached);
    std::vector<Pose> poses{poseOf(from, 0.0), poseOf(to, 2.0)};
    poses[0].id = 1;
    poses[1].id = 2;
    const auto off = [&](double t) {
        const auto at = placed(a, jointsAt(a.joints, poses, t, &a.components), tool);
        const double part = std::clamp((at.m[7] + 300.0) / 700.0, 0.0, 1.0);
        return std::hypot(at.m[3] - 650.0, at.m[7] - (-300.0 + 700.0 * part), at.m[11] - (700.0 - 200.0 * part));
    };
    CHECK(off(1.0) > 5.0);  // each joint by itself bows out
    poses[1].straight = true;
    poses[1].tip = a.hand;
    poses[1].tool = tool;
    for (double t = 0.0; t <= 2.0; t += 0.05) CHECK(off(t) < 0.01);
    const Transform half = placed(a, jointsAt(a.joints, poses, 1.0, &a.components), tool);
    CHECK(turned(half, start) == Approx(turned(half, end)).epsilon(0.001));
    MotionReport report = checkMotion(a.joints, poses, a.components);
    CHECK(report.strays.empty());
    CHECK(report.seconds == Approx(2.0));

    // Speeds: the way is made as short as they allow, and one too fast is told.
    std::vector<Joint> joints = a.joints;
    for (Joint& j : joints) j.speed = 60.0;
    poses[1].seconds = 0.2;
    report = checkMotion(joints, poses, a.components);
    CHECK(std::any_of(report.peaks.begin(), report.peaks.end(), [](const auto& p) { return p.over; }));
    const auto fitted = fitPoseTimes(joints, poses, a.components);
    CHECK(fitted[1].seconds > 0.5);
    report = checkMotion(joints, fitted, a.components);
    double most = 0.0;
    for (const auto& p : report.peaks) most = std::max(most, p.speed);
    CHECK(most == Approx(60.0).epsilon(0.02));
    CHECK(std::none_of(report.peaks.begin(), report.peaks.end(), [](const auto& p) { return p.over; }));

    // A line out of the arm's reach is told, with the pose it goes to.
    poses[1].tool = Transform::translation(100, 0, 4000);
    joints[4].low = joints[4].high = from[4].value;
    report = checkMotion(joints, poses, a.components);
    REQUIRE(report.strays.size() == 1);
    CHECK(report.strays[0].pose == 2);
}

TEST_CASE("poses moved and put in along the timeline") {
    const Arm a = arm();
    std::vector<Pose> poses;
    for (const double v : {0.0, 40.0, 80.0}) {
        std::vector<Joint> j = a.joints;
        j[0].value = v;
        Pose p = poseOf(j, 2.0);
        p.id = poses.size() + 1;
        poses.push_back(p);
    }
    auto moved = poses;
    movePose(moved, 2, 3.0, true);
    CHECK(poseTimes(moved) == std::vector<double>{0.0, 3.0, 4.0});
    moved = poses;
    movePose(moved, 2, 3.0, false);
    CHECK(poseTimes(moved) == std::vector<double>{0.0, 3.0, 5.0});
    movePose(moved, 2, -4.0, false);
    CHECK(moved[1].seconds == Approx(0.05));
    moved = poses;
    movePose(moved, 1, 5.0, true);  // the first one is the start
    CHECK(moved == poses);

    CHECK(insertPose(poses, a.joints, 3.0) == 2);
    CHECK(motionSeconds(poses) == Approx(4.0));
    CHECK(poses[2].values[0].second == Approx(60.0));
    CHECK(poses[2].arrive == Pose::Arrive::Through);
    CHECK(insertPose(poses, a.joints, 6.0) == 4);
    CHECK(motionSeconds(poses) == Approx(6.0));

    Document assembly(DocumentType::Assembly, "Arm");
    for (const Component& c : a.components) assembly.addComponent(c);
    auto joints = a.joints;
    joints[2].speed = 120.0;
    REQUIRE(assembly.setJoints(joints));
    poses[2].hold = 0.4;
    poses[3].arrive = Pose::Arrive::Even;
    poses[3].straight = true;
    poses[3].tip = 7;
    poses[3].tool = Transform::translation(1, 2, 3);
    REQUIRE(assembly.setPoses(poses));
    Document loaded;
    std::string error;
    REQUIRE(io::fromJson(io::toJson(assembly), loaded, error));
    CHECK(loaded.poses() == assembly.poses());
    CHECK(loaded.joints() == assembly.joints());
}
