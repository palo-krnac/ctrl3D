// The OPC UA server of virtual commissioning: an encrypted client (as a PLC or SCADA) brings up a
// virtual drive and moves it, reads its status; what a client may not do it cannot.

#include <catch2/catch_test_macros.hpp>

#include <atomic>
#include <chrono>
#include <mutex>
#include <thread>

#include "ctrl3d/geom/Commissioning.h"
#include "ctrl3d/net/OpcUa.h"

using namespace ctrl3d;

namespace {

core::bus::Bus driveBus() {
    core::bus::Bus bus;
    const auto add = [&](const std::string& name, const std::string& type, const std::string& direction) {
        core::bus::Signal s;
        s.name = name;
        s.type = type;
        s.direction = direction;
        s.source = "-M1";
        bus.list.push_back(s);
    };
    add("M1_ControlWord", "WORD", "output");
    add("M1_StatusWord", "WORD", "input");
    add("M1_TargetPosition", "DINT", "output");
    add("M1_ActualPosition", "DINT", "input");
    add("M1_ModesOfOperation", "SINT", "output");
    add("Lamp", "BOOL", "output");
    add("Speed", "REAL", "output");
    return bus;
}

// The server and the machine in their own thread, as the app's loop.
struct Running {
    geom::Commissioning& machine;
    net::OpcUaServer& server;
    std::atomic<bool> done{false};
    std::thread loop;
    Running(geom::Commissioning& m, net::OpcUaServer& s) : machine(m), server(s) {
        loop = std::thread([this] {
            while (!done) {
                server.iterate();
                machine.cycle(0.001);
                std::this_thread::sleep_for(std::chrono::microseconds(500));
            }
        });
    }
    ~Running() {
        done = true;
        loop.join();
    }
};

}  // namespace

TEST_CASE("OPC UA: an encrypted client logs in, brings the drive up and moves it; inputs are read-only", "[opcua]") {
    geom::AssemblyResult built;
    core::Joint x;
    x.id = 1;
    x.type = core::Joint::Type::Prismatic;
    x.name = "X";
    x.low = -1000;
    x.high = 1000;
    geom::DriveLink link;
    link.prefix = "M1";
    link.joint = 1;
    link.setup.maxSpeed = 500;
    link.setup.accel = 5000;
    link.setup.low = -1000;
    link.setup.high = 1000;
    geom::Commissioning machine(built, {}, {x}, driveBus(), {}, {}, {link});
    net::OpcUaSetup setup;
    setup.port = 48411;
    setup.anonymous = false;
    setup.users = {{"plc", "secret"}};
    net::OpcUaServer server(machine, setup);
    std::string error;
    REQUIRE(server.start(&error));
    {
        Running running(machine, server);
        net::OpcUaClient client;
        REQUIRE(client.connect(server.endpointUrl(), "SignAndEncrypt", "Basic256Sha256", "plc", "secret", {}, &error));
        INFO(error);
        CHECK(client.security() == "SignAndEncrypt Basic256Sha256");
        CHECK(client.write("M1_ModesOfOperation", 1));
        for (const int cw : {6, 7, 15}) {
            CHECK(client.write("M1_ControlWord", cw));
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
        double status = 0;
        REQUIRE(client.read("M1_StatusWord", status));
        CHECK((static_cast<int>(status) & 0x6F) == 0x27);  // operation enabled
        CHECK(client.write("M1_TargetPosition", 50000));
        CHECK(client.write("M1_ControlWord", 31));
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
        CHECK(client.write("M1_ControlWord", 15));
        double at = 0;
        for (int k = 0; k < 300 && at != 50000; ++k) {
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
            client.read("M1_ActualPosition", at);
        }
        CHECK(at == 50000);
        client.read("M1_StatusWord", status);
        CHECK(static_cast<int>(status) & 0x0400);  // target reached
        // Other types; an input of the PLC is not written by it.
        CHECK(client.write("Lamp", 1));
        CHECK(client.write("Speed", 12.5));
        CHECK_FALSE(client.write("M1_StatusWord", 0, &error));
        CHECK(error.find("BadNotWritable") != std::string::npos);
        double lamp = 0, speed = 0;
        client.read("Lamp", lamp);
        client.read("Speed", speed);
        CHECK(lamp == 1);
        CHECK(speed == 12.5);
        CHECK(server.sessions() == 1);
        REQUIRE(server.sessionInfo().size() == 1);
        CHECK(server.sessionInfo()[0] == "SignAndEncrypt Basic256Sha256, plc");
        client.disconnect();
        for (int k = 0; k < 100 && server.sessions() != 0; ++k) std::this_thread::sleep_for(std::chrono::milliseconds(5));
        CHECK(server.sessions() == 0);
        // A wrong password, and no anonymous login allowed.
        net::OpcUaClient other;
        CHECK_FALSE(other.connect(server.endpointUrl(), "SignAndEncrypt", "Aes256_Sha256_RsaPss", "plc", "wrong"));
        CHECK_FALSE(other.connect(server.endpointUrl(), "None"));
        // The other policies and Sign alone.
        CHECK(other.connect(server.endpointUrl(), "Sign", "Aes128_Sha256_RsaOaep", "plc", "secret", {}, &error));
        other.disconnect();
        CHECK(other.connect(server.endpointUrl(), "SignAndEncrypt", "Aes256_Sha256_RsaPss", "plc", "secret", {}, &error));
        other.disconnect();
    }
    CHECK(machine.value("M1_ActualPosition") == 50000);
    CHECK(machine.joints()[0].value == 50.0);
    CHECK(server.writes() >= 8);
    // Stopped and started again at once on its port (its clients' connections just closed).
    server.stop();
    CHECK(server.start(&error));
}

TEST_CASE("OPC UA: no endpoint without security when not allowed; anonymous over None when it is", "[opcua]") {
    geom::AssemblyResult built;
    geom::Commissioning machine(built, {}, {}, driveBus(), {}, {}, {});
    net::OpcUaSetup setup;
    setup.port = 48412;
    setup.own = net::makeCertificate(setup.applicationUri, "localhost");
    REQUIRE(setup.own.certificate.size() > 500);
    {
        net::OpcUaServer server(machine, setup);
        REQUIRE(server.start());
        Running running(machine, server);
        net::OpcUaClient client;
        CHECK(client.connect(server.endpointUrl(), "None"));
        CHECK(client.write("Lamp", 1));
    }
    setup.allowNone = false;
    net::OpcUaServer server(machine, setup);
    REQUIRE(server.start());
    Running running(machine, server);
    net::OpcUaClient client;
    CHECK_FALSE(client.connect(server.endpointUrl(), "None"));
    CHECK(client.connect(server.endpointUrl(), "SignAndEncrypt", "Basic256Sha256"));
    // A second server on the same port cannot listen.
    net::OpcUaServer twin(machine, setup);
    std::string error;
    CHECK_FALSE(twin.start(&error));
    CHECK_FALSE(error.empty());
}
