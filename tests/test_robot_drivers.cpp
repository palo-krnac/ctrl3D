// The controllers' motion interfaces against simulated controllers.

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>

#include "ctrl3d/core/RobotDrivers.h"

using namespace ctrl3d::core::robot;
using Catch::Approx;

TEST_CASE("KUKA RSI: the robot's message read, corrections answered; a simulated robot reaches the target") {
    const std::string rob =
        "<Rob Type=\"KUKA\"><RIst X=\"445.0\" Y=\"0.0\" Z=\"810.0\" A=\"180.0\" B=\"0.0\" C=\"180.0\"/>"
        "<AIPos A1=\"0.0\" A2=\"-90.0\" A3=\"90.0\" A4=\"0.0\" A5=\"90.0\" A6=\"0.0\"/><Delay D=\"0\"/><IPOC>4208163</IPOC></Rob>";
    const auto s = rsiParse(rob);
    REQUIRE(s);
    CHECK(s->ipoc == 4208163);
    REQUIRE(s->axes.size() == 6);
    CHECK(s->axes[1] == Approx(-90));
    REQUIRE(s->cartesian.size() == 6);
    CHECK(s->cartesian[2] == Approx(810));
    const std::string sen = rsiReply(4208163, {0.1, -0.2, 0, 0, 0, 0});
    CHECK(sen.find("<IPOC>4208163</IPOC>") != std::string::npos);
    CHECK(sen.find("A2=\"-0.2000\"") != std::string::npos);
    CHECK_FALSE(rsiParse("<Sen></Sen>"));
    // A robot taking each correction: there in steps of at most 0.05 degrees.
    std::vector<double> axes{0, -90, 90, 0, 90, 0}, target{10, -80, 85, 5, 70, 30};
    long long ipoc = 1;
    int cycles = 0;
    for (; cycles < 2000; ++cycles) {
        std::string msg = "<Rob><AIPos";
        for (int k = 0; k < 6; ++k) msg += " A" + std::to_string(k + 1) + "=\"" + std::to_string(axes[static_cast<std::size_t>(k)]) + "\"";
        msg += "/><IPOC>" + std::to_string(ipoc) + "</IPOC></Rob>";
        const auto got = rsiParse(msg);
        const auto c = rsiCorrection(got->axes, target, 0.05);
        const std::string reply = rsiReply(got->ipoc, c);
        // The robot reads the reply back.
        for (int k = 0; k < 6; ++k) {
            const auto at = reply.find(" A" + std::to_string(k + 1) + "=\"");
            axes[static_cast<std::size_t>(k)] += std::atof(reply.c_str() + at + 5);
        }
        ipoc += 4;
        bool there = true;
        for (int k = 0; k < 6; ++k) there = there && std::fabs(axes[static_cast<std::size_t>(k)] - target[static_cast<std::size_t>(k)]) < 1e-3;
        if (there) break;
    }
    CHECK(cycles == Approx(600).margin(2));  // 30 degrees of A6 at 0.05 a cycle
}

TEST_CASE("ABB EGM: EgmRobot feedback read, EgmSensor planned joints written (protobuf)") {
    const std::vector<double> q{1.5, -20, 30, 0, 45.25, -90};
    const auto robot = egmParseRobot(egmRobot(7, 1234, q));
    REQUIRE(robot);
    CHECK(robot->seqno == 7);
    CHECK(robot->tm == 1234);
    REQUIRE(robot->joints.size() == 6);
    CHECK(robot->joints[4] == 45.25);
    const std::string sensor = egmSensor(8, 1238, {2, 3, 4, 5, 6, 7});
    const auto back = egmParseSensor(sensor);
    REQUIRE(back);
    CHECK(back->seqno == 8);
    REQUIRE(back->joints.size() == 6);
    CHECK(back->joints[5] == 7.0);
    // The bytes as egm.proto lays them out: header (1, length-delimited) first.
    CHECK(static_cast<unsigned char>(sensor[0]) == 0x0A);
    CHECK_FALSE(egmParseRobot(std::string("\xFF\xFF\xFF", 3)));
}

TEST_CASE("FANUC Stream Motion: start, commands answered to status packets, stop") {
    const std::string start = streamStart();
    REQUIRE(start.size() == 8);
    CHECK(start[3] == 0);
    CHECK(start[7] == 1);
    const std::string cmd = streamCommand(42, {1, 2, 3, 4, 5, 6}, true);
    CHECK(cmd.size() == 64);
    const auto c = streamParse(cmd);
    REQUIRE(c);
    CHECK(c->type == 1);
    CHECK(c->sequence == 42);
    CHECK(c->last);
    CHECK(c->joints[3] == Approx(4));
    const auto st = streamParseStatus(streamStatus(9, 0b0101, {10, 20, 30, 40, 50, 60}));
    REQUIRE(st);
    CHECK(st->sequence == 9);
    CHECK(st->status == 5);
    CHECK(st->joints[5] == Approx(60));
    CHECK(streamParse(streamStop())->type == 2);
    CHECK_FALSE(streamParseStatus(cmd));
}

TEST_CASE("Universal Robots: a servoj script through the points, joints from the real-time packet") {
    const std::string script = urServoScript({{0, -90, 90, 0, 90, 0}, {10, -90, 90, 0, 90, 0}}, 0.008);
    CHECK(script.find("def ctrl3d_move():") == 0);
    CHECK(script.find("servoj(path[i], t=0.0080") != std::string::npos);
    CHECK(script.find("-1.570796") != std::string::npos);  // radians
    CHECK(script.find("while i < 2:") != std::string::npos);
    const auto q = urRealtimeJoints(urRealtimePacket({1, -2, 3, -4, 5, -6}));
    REQUIRE(q);
    CHECK((*q)[0] == Approx(1));
    CHECK((*q)[5] == Approx(-6));
    CHECK_FALSE(urRealtimeJoints("short"));
}
