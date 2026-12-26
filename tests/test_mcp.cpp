#include <array>
#include <functional>
#include <cmath>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <filesystem>
#include <map>
#include <tuple>
#include <fstream>
#include <iterator>
#include <sstream>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include <nlohmann/json.hpp>

#include "ctrl3d/geom/DrawingModel.h"
#include "ctrl3d/geom/Kernel.h"
#include "ctrl3d/io/DocumentFile.h"
#include "ctrl3d/mcp/Server.h"

using json = nlohmann::json;
using ctrl3d::mcp::Server;

namespace {

json rpc(Server& server, const std::string& method, json params = json::object(), int id = 1) {
    const json request = {{"jsonrpc", "2.0"}, {"id", id}, {"method", method}, {"params", params}};
    return json::parse(server.handleMessage(request.dump()));
}

// Calls a tool and returns its structured result; fails the test on any error.
json call(Server& server, const std::string& tool, json args = json::object()) {
    const json response = rpc(server, "tools/call", {{"name", tool}, {"arguments", args}});
    REQUIRE(response.contains("result"));
    INFO(response["result"].dump());
    REQUIRE_FALSE(response["result"]["isError"].get<bool>());
    return response["result"]["structuredContent"];
}

json callExpectingToolError(Server& server, const std::string& tool, json args = json::object()) {
    const json response = rpc(server, "tools/call", {{"name", tool}, {"arguments", args}});
    REQUIRE(response.contains("result"));
    REQUIRE(response["result"]["isError"].get<bool>());
    return response["result"];
}

}  // namespace

TEST_CASE("initialize negotiates the protocol version") {
    Server server;

    json response = rpc(server, "initialize", {{"protocolVersion", "2025-03-26"}});
    CHECK(response["result"]["protocolVersion"] == "2025-03-26");
    CHECK(response["result"]["serverInfo"]["name"] == "ctrl3d");
    CHECK(response["result"]["capabilities"].contains("tools"));

    response = rpc(server, "initialize", {{"protocolVersion", "1999-01-01"}});
    CHECK(response["result"]["protocolVersion"] == "2025-06-18");
}

TEST_CASE("notifications get no response") {
    Server server;
    const json notification = {{"jsonrpc", "2.0"}, {"method", "notifications/initialized"}};
    CHECK(server.handleMessage(notification.dump()).empty());
}

TEST_CASE("malformed and unknown requests return JSON-RPC errors") {
    Server server;
    CHECK(json::parse(server.handleMessage("{not json"))["error"]["code"] == -32700);
    CHECK(json::parse(server.handleMessage(R"({"id":1})"))["error"]["code"] == -32600);
    CHECK(rpc(server, "no/such/method")["error"]["code"] == -32601);
    CHECK(rpc(server, "tools/call", {{"name", "no_such_tool"}})["error"]["code"] == -32602);
    CHECK(rpc(server, "tools/call", {{"name", "add_feature"}, {"arguments", json::object()}})
              ["error"]["code"] == -32602);
}

TEST_CASE("tools/list describes every tool with a schema") {
    Server server;
    const json tools = rpc(server, "tools/list")["result"]["tools"];
    REQUIRE(tools.size() >= 10);
    for (const json& tool : tools) {
        CHECK(tool["name"].is_string());
        CHECK_FALSE(tool["description"].get<std::string>().empty());
        CHECK(tool["inputSchema"]["type"] == "object");
    }
}

TEST_CASE("an agent can build, edit and undo the feature tree") {
    Server server;

    json doc = call(server, "get_document");
    REQUIRE(doc["features"].size() == 4);
    CHECK(doc["units"] == "mm");
    CHECK_FALSE(doc["canUndo"].get<bool>());

    const json sketch = call(server, "add_feature", {{"type", "Sketch"}});
    CHECK(sketch["name"] == "Sketch1");
    const json extrude =
        call(server, "add_feature", {{"type", "Extrude"}, {"params", {{"depth", 25.0}}}});
    CHECK(extrude["params"]["depth"] == 25.0);
    CHECK(extrude["active"].get<bool>());

    const json renamed =
        call(server, "rename_feature", {{"id", extrude["id"]}, {"name", "Base plate"}});
    CHECK(renamed["name"] == "Base plate");

    const json suppressed =
        call(server, "set_suppressed", {{"id", sketch["id"]}, {"suppressed", true}});
    CHECK_FALSE(suppressed["active"].get<bool>());

    doc = call(server, "undo");  // unsuppress
    doc = call(server, "undo");  // rename back
    CHECK(doc["features"][5]["name"] == "Extrude1");
    CHECK(doc["canRedo"].get<bool>());

    doc = call(server, "remove_feature", {{"id", sketch["id"]}});
    CHECK(doc["features"].size() == 5);
    CHECK_FALSE(doc["canRedo"].get<bool>());

    doc = call(server, "undo");
    CHECK(doc["features"].size() == 6);
    CHECK(doc["features"][4]["id"] == sketch["id"]);
}

TEST_CASE("tool failures are reported as tool errors, not protocol errors") {
    Server server;
    const json doc = call(server, "get_document");

    callExpectingToolError(server, "undo");
    callExpectingToolError(server, "remove_feature", {{"id", doc["features"][0]["id"]}});
    callExpectingToolError(server, "remove_feature", {{"id", 9999}});
    callExpectingToolError(server, "export_step", {{"path", "nowhere.step"}});
    callExpectingToolError(server, "export_stl", {{"path", "nowhere.stl"}});
    callExpectingToolError(server, "export_flat_pattern", {{"path", "nowhere.dxf"}});
    callExpectingToolError(server, "render", {{"path", "nowhere.png"}});
    callExpectingToolError(server, "flat_pattern");
}

TEST_CASE("the kernel tools make a box") {
    Server server;
    const json info = call(server, "kernel_info");
    CHECK(info["name"].is_string());

    const json box = call(server, "make_box", {{"dx", 100}, {"dy", 60}, {"dz", 40}});
    CHECK(box["triangles"].get<int>() >= 12);

    const json response = rpc(server, "tools/call",
                              {{"name", "make_box"}, {"arguments", {{"dx", -1}, {"dy", 1}, {"dz", 1}}}});
    CHECK(response["error"]["code"] == -32602);
}

TEST_CASE("an agent can model a drilled plate") {
    Server server;
    const json sketch = call(server, "add_sketch",
                             {{"plane", "Front"},
                              {"lines",
                               {{0, 0, 100, 0}, {100, 0, 100, 60}, {100, 60, 0, 60}, {0, 60, 0, 0}}},
                              {"circles", {{50, 30, 10}}}});
    CHECK(sketch["sketch"]["closedProfiles"] == 1);
    CHECK(sketch["sketch"]["lines"].size() == 4);

    const json extruded = call(server, "extrude", {{"sketch", sketch["id"]}, {"depth", 40}});
    CHECK(extruded["feature"]["type"] == "Extrude");
    const json model = extruded["model"];

    if (!model["exactKernel"].get<bool>()) {
        // Built without Open CASCADE: the tree is recorded, the body is not built.
        CHECK_FALSE(model["hasBody"].get<bool>());
        CHECK(model["errors"].size() == 1);
        return;
    }

    const double pi = 3.14159265358979323846;
    REQUIRE(model["hasBody"].get<bool>());
    CHECK(model["errors"].empty());
    CHECK(model["volume"].get<double>() == Catch::Approx((6000.0 - pi * 100.0) * 40.0));

    // Deeper plate through a parameter edit, then back with undo.
    const json deeper = call(server, "set_param",
                             {{"id", extruded["feature"]["id"]}, {"key", "depth"}, {"value", 80}});
    CHECK(deeper["model"]["volume"].get<double>() ==
          Catch::Approx((6000.0 - pi * 100.0) * 80.0));
    call(server, "undo");
    CHECK(call(server, "get_model")["volume"].get<double>() ==
          Catch::Approx((6000.0 - pi * 100.0) * 40.0));

    const json chamfered = call(server, "chamfer", {{"distance", 2}, {"edges", {0}}});
    CHECK(chamfered["model"]["errors"].empty());
    CHECK(chamfered["model"]["volume"].get<double>() < (6000.0 - pi * 100.0) * 40.0);
}

TEST_CASE("a document can be saved and opened again") {
    Server server;
    const json sketch = call(server, "add_sketch",
                             {{"plane", "Right"}, {"circles", {{10, 10, 4}}}});
    call(server, "extrude", {{"sketch", sketch["id"]}, {"depth", 12}});

    const std::string path =
        (std::filesystem::temp_directory_path() / "ctrl3d_mcp_test.ctrl3d").string();
    CHECK(call(server, "save_document", {{"path", path}})["path"] == path);

    call(server, "new_document");
    CHECK(call(server, "get_document")["features"].size() == 4);

    const json reopened = call(server, "open_document", {{"path", path}});
    REQUIRE(reopened["features"].size() == 6);
    CHECK(reopened["features"][4]["sketch"]["plane"] == "Right");
    CHECK(reopened["features"][5]["params"]["depth"] == 12.0);
    CHECK_FALSE(reopened["canUndo"].get<bool>());
    std::filesystem::remove(path);

    callExpectingToolError(server, "open_document", {{"path", path}});
}

TEST_CASE("sketch tools validate their input") {
    Server server;
    CHECK(rpc(server, "tools/call", {{"name", "add_sketch"}, {"arguments", {{"plane", "Side"}}}})
              ["error"]["code"] == -32602);
    CHECK(rpc(server, "tools/call",
              {{"name", "add_sketch"},
               {"arguments", {{"plane", "Front"}, {"lines", {{0, 0, 1}}}}}})["error"]["code"] ==
          -32602);

    const json open = call(server, "add_sketch", {{"plane", "Top"}, {"lines", {{0, 0, 10, 0}}}});
    CHECK(open["sketch"]["closedProfiles"] == 0);
    callExpectingToolError(server, "extrude", {{"sketch", open["id"]}, {"depth", 5}});
    callExpectingToolError(server, "extrude", {{"sketch", 1}, {"depth", 5}});  // a plane
}

TEST_CASE("the stdio transport answers line by line") {
    Server server;
    std::istringstream in(
        R"({"jsonrpc":"2.0","id":1,"method":"ping"})" "\n"
        R"({"jsonrpc":"2.0","method":"notifications/initialized"})" "\r\n"
        "\n"
        R"({"jsonrpc":"2.0","id":2,"method":"tools/list"})" "\n");
    std::ostringstream out;
    server.run(in, out);

    std::istringstream lines(out.str());
    std::string line;
    REQUIRE(std::getline(lines, line));
    CHECK(json::parse(line)["id"] == 1);
    REQUIRE(std::getline(lines, line));
    CHECK(json::parse(line)["id"] == 2);
    CHECK_FALSE(std::getline(lines, line));
}

TEST_CASE("an agent can put an assembly together") {
    Server server;
    callExpectingToolError(server, "add_component", {{"path", "/p/a.ctrl3d"}});  // a part is open

    json doc = call(server, "new_assembly", {{"name", "Machine"}});
    CHECK(doc["type"] == "Assembly");
    CHECK(doc["components"].empty());

    const json first =
        call(server, "add_component", {{"path", "/p/plate.ctrl3d"}, {"position", {10, 20, 30}}});
    CHECK(first["name"] == "plate<1>");
    CHECK(first["placement"][3] == 10.0);
    CHECK(first["placement"][11] == 30.0);
    const json second = call(server, "add_component", {{"path", "/p/plate.ctrl3d"}});
    CHECK(second["name"] == "plate<2>");
    callExpectingToolError(server, "add_component", {{"path", "/p/readme.txt"}});

    const json moved = call(server, "set_component",
                            {{"id", second["id"]}, {"position", {0, 0, 99}}, {"hidden", true}});
    CHECK(moved["placement"][11] == 99.0);
    CHECK(moved["hidden"].get<bool>());

    doc = call(server, "remove_component", {{"id", first["id"]}});
    REQUIRE(doc["components"].size() == 1);
    doc = call(server, "undo");
    CHECK(doc["components"].size() == 2);
    CHECK(call(server, "get_model")["components"] == 2);
}

TEST_CASE("an arm's tool goes to a place and a direction, its poses are set, checked and fitted to speeds") {
    using Catch::Approx;
    Server server;
    call(server, "new_assembly", {{"name", "Arm"}});
    const auto part = [&](double x) { return call(server, "add_component", {{"path", "/p/link.ctrl3d"}, {"position", {x, 0, 0}}})["id"]; };
    const json foot = part(0), upper = part(0), lower = part(100), hand = part(200);
    std::vector<json> joints;
    const auto turn = [&](const json& base, const json& moving, double x) {
        joints.push_back(call(server, "add_joint", {{"type", "Revolute"}, {"base", base}, {"moving", moving}, {"point", {x, 0, 0}}, {"direction", {0, 0, 1}}})["joint"]["id"]);
    };
    turn(foot, upper, 0);
    turn(upper, lower, 100);
    turn(lower, hand, 200);
    // A plane arm of three links: the hand's end at a place, looking along Y.
    json r = call(server, "reach", {{"component", hand}, {"tool", {50, 0, 0}}, {"target", {120, 90, 0}}, {"orientation", {90, 0, 0}}, {"remember", true}});
    CHECK(r["reached"].get<bool>());
    CHECK(r["pose"][0].get<double>() == Approx(120.0).margin(0.01));
    CHECK(r["pose"][3].get<double>() == Approx(90.0).margin(0.01));
    CHECK(r["document"]["components"][3]["placement"][3].get<double>() == Approx(120.0).margin(0.01));  // its origin 50 below the end
    CHECK(r["document"]["components"][3]["placement"][7].get<double>() == Approx(40.0).margin(0.01));
    json pose = call(server, "save_pose", {{"name", "A"}, {"hold", 0.5}})["pose"];
    CHECK(pose["hold"] == 0.5);
    // Without a component it is the tool point kept; straight there with its direction as it is.
    r = call(server, "reach", {{"target", {60, 130, 0}}, {"orientation", "keep"}, {"straight", true}});
    CHECK(r["reached"].get<bool>());
    pose = call(server, "save_pose", {{"name", "B"}, {"seconds", 2}, {"straight", true}, {"arrive", "even"}})["pose"];
    CHECK(pose["component"] == hand);
    call(server, "go_to_pose", {{"time", 1.5}});  // half way along the line
    r = call(server, "reach", {{"target", {90, 110, 0}}, {"orientation", "keep"}});
    CHECK(r["reached"].get<bool>());
    CHECK(r["pose"][3].get<double>() == Approx(90.0).margin(0.01));
    callExpectingToolError(server, "reach", {{"target", {90, 110, 0}}, {"orientation", {90, 0}}});
    callExpectingToolError(server, "reach", {{"target", {90, 110, 0}}, {"axis", {0, 0, 0}}});
    callExpectingToolError(server, "save_pose", {{"arrive", "somehow"}});

    json report = call(server, "check_motion");
    CHECK(report["seconds"].get<double>() == Approx(2.5));
    CHECK(report["strays"].empty());
    CHECK(report["poses"][1]["time"].get<double>() == Approx(2.5));
    callExpectingToolError(server, "check_motion", {{"fit", true}});  // no joint has a speed
    json values = json::array();
    for (const json& id : joints) values.push_back({{"id", id}, {"speed", 90}});
    call(server, "set_joints", {{"values", values}});
    report = call(server, "check_motion", {{"fit", true}});
    double most = 0.0;
    for (const json& j : report["joints"]) most = std::max(most, j["peak"].get<double>());
    CHECK(most == Approx(90.0).epsilon(0.03));
    CHECK(report["seconds"].get<double>() < 2.4);

    // Poses changed: one put in between, a joint taken out, the row turned round.
    pose = call(server, "save_pose", {{"time", 0.8}, {"name", "Between"}})["pose"];
    json doc = call(server, "set_pose", {{"id", pose["id"]}, {"values", {{{"joint", joints[0]}, {"value", 12}}, {{"joint", joints[1]}, {"value", nullptr}}}}})["document"];
    REQUIRE(doc["poses"].size() == 3);
    CHECK(doc["poses"][1]["name"] == "Between");
    CHECK(doc["poses"][1]["values"].size() == 2);
    doc = call(server, "set_pose", {{"id", pose["id"]}, {"place", 0}})["document"];
    CHECK(doc["poses"][0]["name"] == "Between");
    callExpectingToolError(server, "set_pose", {{"id", 99}});
}

TEST_CASE("an agent can build an arm from joints and pose it") {
    Server server;
    call(server, "new_assembly", {{"name", "Arm"}});
    const json foot = call(server, "add_component", {{"path", "/p/foot.ctrl3d"}});
    const json upper = call(server, "add_component", {{"path", "/p/link.ctrl3d"}});
    const json lower = call(server, "add_component", {{"path", "/p/link.ctrl3d"}, {"position", {100, 0, 0}}});

    const json shoulder = call(server, "add_joint",
                               {{"type", "Revolute"}, {"base", foot["id"]}, {"moving", upper["id"]},
                                {"point", {0, 0, 0}}, {"direction", {0, 0, 1}}, {"low", -90}, {"high", 90}});
    CHECK(shoulder["joint"]["name"] == "Revolute1");
    CHECK(shoulder["joint"]["unit"] == "deg");
    const json elbow = call(server, "add_joint",
                            {{"type", "Revolute"}, {"base", upper["id"]}, {"moving", lower["id"]},
                             {"point", {100, 0, 0}}, {"direction", {0, 0, 1}}});
    // A second joint on the same component, or one that closes a circle, is refused.
    callExpectingToolError(server, "add_joint",
                           {{"type", "Prismatic"}, {"base", foot["id"]}, {"moving", lower["id"]},
                            {"point", {0, 0, 0}}, {"direction", {1, 0, 0}}});
    callExpectingToolError(server, "add_joint",
                           {{"type", "Revolute"}, {"base", lower["id"]}, {"moving", foot["id"]},
                            {"point", {0, 0, 0}}, {"direction", {0, 0, 1}}});

    json doc = call(server, "set_joints",
                    {{"values", {{{"id", shoulder["joint"]["id"]}, {"value", 500}},
                                 {{"id", elbow["joint"]["id"]}, {"value", 90}}}}});
    REQUIRE(doc["joints"].size() == 2);
    CHECK(doc["joints"][0]["value"] == 90.0);  // stopped at its limit
    // Shoulder at 90: the elbow sits at (0, 100); elbow at 90: the forearm looks along -x.
    const json placed = doc["components"][2]["placement"];
    CHECK(placed[3].get<double>() == Catch::Approx(0.0).margin(1e-9));
    CHECK(placed[7].get<double>() == Catch::Approx(100.0).margin(1e-9));
    CHECK(placed[0].get<double>() == Catch::Approx(-1.0).margin(1e-9));

    // The hand, the far end of the forearm, is sent to a point; the joints follow.
    json reached = call(server, "reach", {{"component", lower["id"]}, {"point", {100, 0, 0}}, {"target", {100, 100, 0}}});
    CHECK(reached["reached"].get<bool>());
    reached = call(server, "reach", {{"component", lower["id"]}, {"point", {100, 0, 0}}, {"target", {0, 500, 0}}});
    CHECK_FALSE(reached["reached"].get<bool>());
    CHECK(reached["distance"].get<double>() == Catch::Approx(300.0).margin(1.0));
    callExpectingToolError(server, "reach", {{"component", foot["id"]}, {"target", {0, 0, 0}}});
    call(server, "set_joints", {{"values", {{{"id", shoulder["joint"]["id"]}, {"value", 90}},
                                            {{"id", elbow["joint"]["id"]}, {"value", 90}}}}});

    // The elbow coupled to the shoulder: it bends twice as far, from where both stand.
    doc = call(server, "set_joints", {{"values", {{{"id", shoulder["joint"]["id"]}, {"value", 0}},
                                                  {{"id", elbow["joint"]["id"]}, {"value", 0}}}}});
    doc = call(server, "set_joints", {{"values", {{{"id", elbow["joint"]["id"]}, {"driver", shoulder["joint"]["id"]}, {"ratio", 2}}}}});
    CHECK(doc["joints"][1]["driver"] == shoulder["joint"]["id"]);
    doc = call(server, "set_joints", {{"values", {{{"id", shoulder["joint"]["id"]}, {"value", 30}}}}});
    CHECK(doc["joints"][1]["value"] == 60.0);
    doc = call(server, "set_joints", {{"values", {{{"id", elbow["joint"]["id"]}, {"value", 90}}}}});
    CHECK(doc["joints"][0]["value"] == 45.0);
    callExpectingToolError(server, "set_joints",
                           {{"values", {{{"id", shoulder["joint"]["id"]}, {"driver", elbow["joint"]["id"]}}}}});
    doc = call(server, "set_joints", {{"values", {{{"id", elbow["joint"]["id"]}, {"driver", 0}}}}});
    CHECK(doc["joints"][1]["driver"] == 0);
    call(server, "set_joints", {{"values", {{{"id", shoulder["joint"]["id"]}, {"value", 90}},
                                            {{"id", elbow["joint"]["id"]}, {"value", 90}}}}});

    // The files of these components do not exist, so nothing can collide; the answer still has its shape.
    CHECK(call(server, "collisions")["pairs"].empty());

    // Two poses are a motion; half-way through it the joints are half-way.
    const json folded = call(server, "save_pose", {{"name", "folded"}});
    CHECK(folded["pose"]["name"] == "folded");
    call(server, "set_joints", {{"values", {{{"id", shoulder["joint"]["id"]}, {"value", 0}},
                                            {{"id", elbow["joint"]["id"]}, {"value", 0}}}}});
    doc = call(server, "save_pose", {{"seconds", 2}})["document"];
    CHECK(doc["poses"].size() == 2);
    CHECK(doc["motionSeconds"] == 2.0);
    doc = call(server, "go_to_pose", {{"time", 1.0}});
    CHECK(doc["joints"][0]["value"].get<double>() == Catch::Approx(45.0));
    doc = call(server, "go_to_pose", {{"id", folded["pose"]["id"]}});
    CHECK(doc["joints"][0]["value"] == 90.0);
    doc = call(server, "remove_pose", {{"id", folded["pose"]["id"]}});
    CHECK(doc["poses"].size() == 1);
    callExpectingToolError(server, "go_to_pose", {{"id", 99}});

    doc = call(server, "set_joints", {{"values", {{{"id", elbow["joint"]["id"]}, {"value", 0}}}}});
    CHECK(doc["joints"][1]["value"] == 0.0);
    doc = call(server, "remove_joint", {{"id", elbow["joint"]["id"]}});
    CHECK(doc["joints"].size() == 1);
    doc = call(server, "remove_component", {{"id", upper["id"]}});
    CHECK(doc["joints"].empty());
    doc = call(server, "undo");
    CHECK(doc["joints"].size() == 1);
}

TEST_CASE("an agent can mate two components") {
    Server server;
    call(server, "new_assembly");
    const json base = call(server, "add_component", {{"path", "/p/base.ctrl3d"}});
    const json lid =
        call(server, "add_component", {{"path", "/p/lid.ctrl3d"}, {"position", {5, 5, 80}}});
    call(server, "set_component", {{"id", base["id"]}, {"fixed", true}});

    json doc = call(server, "add_mate",
                    {{"type", "Distance"},
                     {"distance", 2.0},
                     {"a", {{"component", base["id"]}, {"point", {0, 0, 10}}, {"direction", {0, 0, 1}}}},
                     {"b", {{"component", lid["id"]}, {"point", {0, 0, 0}}, {"direction", {0, 0, -1}}}}});
    REQUIRE(doc["mates"].size() == 1);
    CHECK(doc["mates"][0]["name"] == "Distance1");
    CHECK(doc["components"][1]["placement"][11].get<double>() == Catch::Approx(12.0).margin(1e-6));

    // A second mate that contradicts the first is refused and changes nothing.
    callExpectingToolError(
        server, "add_mate",
        {{"type", "Coincident"},
         {"a", {{"component", base["id"]}, {"point", {0, 0, 10}}, {"direction", {0, 0, 1}}}},
         {"b", {{"component", lid["id"]}, {"point", {0, 0, 0}}, {"direction", {0, 0, -1}}}}});
    CHECK(call(server, "get_document")["mates"].size() == 1);

    doc = call(server, "remove_mate", {{"id", doc["mates"][0]["id"]}});
    CHECK(doc["mates"].empty());
    doc = call(server, "undo");
    CHECK(doc["mates"].size() == 1);
}

TEST_CASE("an agent can revolve a sketch") {
    Server server;
    const json sketch = call(server, "add_sketch",
                             {{"plane", "Front"},
                              {"lines", {{10, 0, 20, 0}, {20, 0, 20, 30}, {20, 30, 10, 30}, {10, 30, 10, 0}}}});
    const json turned = call(server, "revolve", {{"sketch", sketch["id"]}});
    CHECK(turned["feature"]["type"] == "Revolve");
    CHECK(turned["feature"]["params"].count("angle") == 0);  // a full turn by default

    const json partial = call(server, "revolve",
                              {{"sketch", sketch["id"]}, {"angle", 90}, {"axis", "x"},
                               {"axis_point", {0, -5}}, {"symmetric", true}});
    const json& params = partial["feature"]["params"];
    CHECK(params["angle"] == 90.0);
    CHECK(params["axisDirX"] == 1.0);
    CHECK(params["axisY"] == -5.0);
    CHECK(params["symmetric"] == 1.0);

    callExpectingToolError(server, "revolve", {{"sketch", 9999}});
    const json request = {{"jsonrpc", "2.0"}, {"id", 1}, {"method", "tools/call"},
                          {"params", {{"name", "revolve"},
                                      {"arguments", {{"sketch", sketch["id"]}, {"angle", 400}}}}}};
    const json error = json::parse(server.handleMessage(request.dump()));
    CHECK(error.contains("error"));
}

TEST_CASE("an agent can repeat and mirror features") {
    Server server;
    const json plate = call(server, "add_sketch",
                            {{"plane", "Front"},
                             {"lines", {{0, 0, 100, 0}, {100, 0, 100, 60}, {100, 60, 0, 60}, {0, 60, 0, 0}}}});
    const json body = call(server, "extrude", {{"sketch", plate["id"]}, {"depth", 10}});
    const json id = body["feature"]["id"];

    const json grid = call(server, "linear_pattern",
                           {{"features", {id}}, {"count", 3}, {"spacing", 20},
                            {"direction2", {0, 1, 0}}, {"count2", 2}, {"spacing2", 40}});
    CHECK(grid["feature"]["type"] == "LinearPattern");
    CHECK(grid["feature"]["features"] == json::array({id}));
    CHECK(grid["feature"]["params"]["dir2Y"] == 1.0);

    const json ring = call(server, "circular_pattern",
                           {{"features", {id, grid["feature"]["id"]}}, {"count", 6},
                            {"axis_point", {50, 30, 0}}});
    CHECK(ring["feature"]["params"]["pointX"] == 50.0);
    const json half = call(server, "mirror", {{"plane_point", {100, 0, 0}}});
    CHECK(half["feature"]["type"] == "Mirror");
    CHECK_FALSE(half["feature"].contains("features"));

    // A sketch is not something to repeat, and a pattern of one is none.
    callExpectingToolError(server, "linear_pattern",
                           {{"features", {plate["id"]}}, {"count", 2}, {"spacing", 5}});
    callExpectingToolError(server, "linear_pattern", {{"features", {id}}, {"count", 1}, {"spacing", 5}});
    callExpectingToolError(server, "mirror", {{"plane_normal", {0, 0, 0}}});

    // The sources survive saving and opening.
    const std::filesystem::path file = std::filesystem::temp_directory_path() / "ctrl3d_pattern.ctrl3d";
    call(server, "save_document", {{"path", file.generic_string()}});
    call(server, "new_document");
    const json opened = call(server, "open_document", {{"path", file.generic_string()}});
    bool found = false;
    for (const json& feature : opened["features"]) {
        if (feature["type"] == "CircularPattern") {
            found = feature["features"].size() == 2;
        }
    }
    CHECK(found);
    std::error_code ignored;
    std::filesystem::remove(file, ignored);
}

TEST_CASE("an agent can sketch on an inclined plane") {
    Server server;
    const json plane = call(server, "add_plane", {{"base", "Top"}, {"offset", 25}});
    CHECK(plane["type"] == "Plane");
    CHECK(plane["frame"]["origin"][1] == 25.0);
    CHECK(plane["frame"]["normal"][1] == 1.0);

    const json slope = call(server, "add_plane",
                            {{"frame", {{"origin", {0, 0, 10}}, {"x", {0, 2, 0}}, {"y", {-1, 0, 1}}}}});
    const json sketch = call(server, "add_sketch",
                             {{"frame", {{"origin", slope["frame"]["origin"]},
                                         {"x", slope["frame"]["x"]},
                                         {"y", slope["frame"]["y"]}}},
                              {"circles", {{0, 0, 5}}}});
    CHECK(sketch["sketch"]["plane"] == "Inclined");
    CHECK(sketch["sketch"]["frame"]["x"][1] == 1.0);  // made unit length
    CHECK(sketch["sketch"]["frame"]["normal"][0].get<double>() == Catch::Approx(std::sqrt(0.5)));

    // Neither a plane nor a frame.
    CHECK(rpc(server, "tools/call",
              {{"name", "add_sketch"}, {"arguments", {{"circles", {{0, 0, 5}}}}}})
              .contains("error"));

    // The frame survives saving and opening.
    const std::filesystem::path file = std::filesystem::temp_directory_path() / "ctrl3d_slope.ctrl3d";
    call(server, "save_document", {{"path", file.generic_string()}});
    call(server, "new_document");
    const json opened = call(server, "open_document", {{"path", file.generic_string()}});
    const json& last = opened["features"][opened["features"].size() - 1];
    CHECK(last["sketch"]["plane"] == "Inclined");
    CHECK(last["sketch"]["frame"]["origin"][2] == 10.0);
    std::error_code ignored;
    std::filesystem::remove(file, ignored);
}

TEST_CASE("an agent can drill holes") {
    Server server;
    const json spots = call(server, "add_sketch",
                            {{"plane", "Front"}, {"offset", 10}, {"circles", {{20, 30, 1}, {70, 30, 1}}}});
    const json hole = call(server, "hole",
                           {{"sketch", spots["id"]}, {"diameter", 6.6}, {"through", true},
                            {"kind", "counterbore"}, {"head_diameter", 11}, {"head_depth", 6.8}});
    CHECK(hole["feature"]["type"] == "Hole");
    CHECK(hole["feature"]["params"]["holeType"] == 1.0);
    CHECK(hole["feature"]["params"]["headDepth"] == 6.8);
    CHECK(hole["feature"]["params"]["through"] == 1.0);

    // A head narrower than the bore, and a sketch with nothing to drill at.
    callExpectingToolError(server, "hole",
                           {{"sketch", spots["id"]}, {"diameter", 6.6}, {"depth", 5},
                            {"kind", "countersink"}, {"head_diameter", 5}});
    const json lines = call(server, "add_sketch", {{"plane", "Front"}, {"lines", {{0, 0, 10, 0}}}});
    callExpectingToolError(server, "hole", {{"sketch", lines["id"]}, {"diameter", 5}, {"depth", 5}});
}

TEST_CASE("an agent can sweep and loft") {
    Server server;
    const json disc = call(server, "add_sketch", {{"plane", "Front"}, {"circles", {{0, 0, 2}}}});
    const json route = call(server, "add_sketch",
                            {{"plane", "Right"}, {"lines", {{0, 0, -30, 0}, {-30, 0, -30, 20}}}});
    const json swept = call(server, "sweep", {{"profile", disc["id"]}, {"path", route["id"]}});
    CHECK(swept["feature"]["type"] == "Sweep");
    // A path that branches is refused, and so is a profile that is not closed.
    const json fork = call(server, "add_sketch",
                           {{"plane", "Right"},
                            {"lines", {{0, 0, -30, 0}, {-30, 0, -30, 20}, {-30, 0, -30, -20}}}});
    callExpectingToolError(server, "sweep", {{"profile", disc["id"]}, {"path", fork["id"]}});
    callExpectingToolError(server, "sweep", {{"profile", route["id"]}, {"path", route["id"]}});

    const json top = call(server, "add_sketch", {{"plane", "Front"}, {"offset", 30}, {"circles", {{0, 0, 5}}}});
    const json lofted = call(server, "loft", {{"sketches", {disc["id"], top["id"]}}, {"ruled", true}});
    CHECK(lofted["feature"]["type"] == "Loft");
    CHECK(lofted["feature"]["params"]["ruled"] == 1.0);
    callExpectingToolError(server, "loft", {{"sketches", {disc["id"], route["id"]}}});
}

TEST_CASE("sheet metal through the server: flange, flat pattern, DXF") {
    Server server;
    const json sketch = call(server, "add_sketch",
                             {{"plane", "Front"}, {"lines", {{0, 0, 50, 0}, {50, 0, 50, 30}}}});
    const json made = call(server, "base_flange",
                           {{"sketch", sketch["id"]}, {"thickness", 2.0}, {"radius", 3.0},
                            {"depth", 80.0}, {"k_factor", 0.5}});
    CHECK(made["feature"]["type"] == "BaseFlange");

    const json flat = call(server, "flat_pattern");
    CHECK(flat["feature"]["type"] == "FlatPattern");
    CHECK(flat["feature"]["active"].get<bool>());
    const json bent = call(server, "flat_pattern", {{"flat", false}});
    CHECK_FALSE(bent["feature"]["active"].get<bool>());
    CHECK(bent["feature"]["id"] == flat["feature"]["id"]);

    const std::string path =
        (std::filesystem::temp_directory_path() / "ctrl3d_flat_test.dxf").string();
    const json written = call(server, "export_flat_pattern", {{"path", path}});
    CHECK(written["bends"] == 1);
    std::string text;
    {
        std::ifstream file(path);
        text.assign(std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>());
    }  // closed before the file is removed: Windows refuses otherwise
    CHECK(text.find("BEND") != std::string::npos);
    std::filesystem::remove(path);
}

TEST_CASE("a welded frame through the server: members and the cut list") {
    Server server;
    callExpectingToolError(server, "structural_member", {{"sketch", 1}, {"width", 40}});
    const json sketch = call(server, "add_sketch",
                             {{"plane", "Front"},
                              {"lines", {{0, 0, 600, 0}, {600, 0, 600, 400}, {600, 400, 0, 400}, {0, 400, 0, 0}}}});
    const json made = call(server, "structural_member",
                           {{"sketch", sketch["id"]}, {"profile", "rect_tube"}, {"width", 40},
                            {"height", 40}, {"wall", 3}});
    CHECK(made["feature"]["type"] == "StructuralMember");
    const json list = call(server, "cut_list");
    REQUIRE(list["rows"].size() == 2);
    CHECK(list["rows"][0]["length"].get<double>() == Catch::Approx(640.0));
    CHECK(list["rows"][0]["count"] == 2);
    CHECK(list["totalLength"].get<double>() == Catch::Approx(2160.0));
    callExpectingToolError(server, "structural_member",
                           {{"sketch", sketch["id"]}, {"width", 40}, {"height", 40}, {"wall", 30}});
}

TEST_CASE("the pieces of a welded frame through the server") {
    Server server;
    const json sketch = call(server, "add_sketch", {{"plane", "Front"}, {"lines", {{0, 0, 600, 0}, {600, 0, 600, 400}, {600, 400, 0, 400}, {0, 400, 0, 0}}}});
    callExpectingToolError(server, "gusset", {{"faces", {0, 1}}, {"thickness", 5}, {"leg1", 50}});
    const json made = call(server, "structural_member", {{"sketch", sketch["id"]}, {"standard", {{"type", "ipe"}, {"size", "IPE 100"}}}, {"corner", "first_through"}});
    CHECK(made["feature"]["params"]["flange"].get<double>() == Catch::Approx(5.7));
    if (!made["model"]["exactKernel"].get<bool>()) return;
    const json list = call(server, "cut_list", {{"stock", {6000, 12000}}});
    CHECK(list["rows"][0]["profile"] == "i_beam");
    CHECK(list["mass"].get<double>() > 14.0);
    CHECK(list["cutting"][0]["bars"].size() == 1);
    CHECK_FALSE(list["welds"].empty());
    const auto folder = std::filesystem::temp_directory_path() / "ctrl3d_weldment";
    std::filesystem::create_directories(folder);
    const json saved = call(server, "weldment_assembly", {{"path", (folder / "frame.ctrl3dasm").string()}});
    CHECK(saved["placed"].get<int>() == 5);
    const json opened = call(server, "open_document", {{"path", (folder / "frame.ctrl3dasm").string()}});
    CHECK(opened["components"].size() == 5);
    std::filesystem::remove_all(folder);
}

TEST_CASE("the toolbox through the server: list, part, standard") {
    Server server;
    const json list = call(server, "toolbox_list");
    REQUIRE(list["kinds"].size() == 45);
    CHECK(list["kinds"][0]["kind"] == "hex_bolt");
    const json washer = call(server, "toolbox_part", {{"kind", "washer"}, {"size", "M8"}, {"standard", "din"}});
    CHECK(washer["document"]["name"] == "DIN 125 - M8");
    callExpectingToolError(server, "toolbox_part", {{"kind", "hex_bolt"}, {"size", "M8"}, {"length", 33}});
    const json pin = call(server, "toolbox_part", {{"kind", "parallel_pin"}, {"size", "6"}, {"length", 30}});
    CHECK(pin["document"]["name"] == "ISO 2338 - 6 x 30");
    if (pin["model"]["exactKernel"].get<bool>()) {
        CHECK(pin["model"]["volume"].get<double>() == Catch::Approx(3.14159265358979 * 9.0 * 30.0));
    }
    // The table values of a profile, and of a structural member's.
    const json ipe = call(server, "section_properties", {{"kind", "i_beam"}, {"size", "200"}});
    CHECK(ipe["Iy"].get<double>() / 1e4 == Catch::Approx(1943.0).epsilon(0.005));
    CHECK(ipe["mass"].get<double>() == Catch::Approx(22.4).epsilon(0.005));
    const json flat = call(server, "section_properties", {{"member", {{"profile", 3}, {"width", 60}, {"height", 10}}}});
    CHECK(flat["area"].get<double>() == Catch::Approx(600.0).epsilon(1e-6));
    CHECK(flat["Iy"].get<double>() == Catch::Approx(60.0 * 1000.0 / 12.0).epsilon(1e-4));  // the height (10) up
    CHECK(flat["Wpl_y"].get<double>() == Catch::Approx(60.0 * 100.0 / 4.0).epsilon(1e-4));
    callExpectingToolError(server, "section_properties", {{"kind", "hex_bolt"}, {"size", "M8"}});
    const json checked = call(server, "steel_check", {{"kind", "i_beam"}, {"size", "200"}, {"grade", "S235"},
                                                      {"N", 150}, {"lcr_y", 3000}, {"lcr_z", 3000}});
    CHECK(checked["class"] == 1);
    CHECK(checked["curve_z"] == "b");
    CHECK(checked["Nb_Rd_z"].get<double>() == Catch::Approx(248.0).epsilon(0.01));
    CHECK(checked["carries"].get<bool>());
    const json beam = call(server, "steel_check", {{"kind", "i_beam"}, {"size", "200"}, {"grade", "S235"},
                                                   {"My", 30}, {"lcr_lt", 3000}});
    CHECK(beam["Mb_Rd"].get<double>() == Catch::Approx(36.7).epsilon(0.015));
    const json bolts = call(server, "bolt_check", {{"size", "M16"}, {"class", "8.8"}, {"shear", 100}});
    CHECK(bolts["group_shear"].get<double>() == Catch::Approx(120.58).epsilon(0.002));
    CHECK(bolts["carries"].get<bool>());
    const json welds = call(server, "weld_check", {{"a", 4}, {"length", 100}, {"force", 120}});
    CHECK(welds["Fw_Rd"].get<double>() == Catch::Approx(152.97).epsilon(0.002));
    CHECK(rpc(server, "tools/call", {{"name", "bolt_check"}, {"arguments", {{"size", "M99"}}}})["error"]["code"] == -32602);
    const json plate = call(server, "end_plate_check", {{"kind", "i_beam"}, {"size", "300"}, {"inner_rows", 2}, {"moment", 100}});
    CHECK(plate["Mj_Rd"].get<double>() == Catch::Approx(111.1).epsilon(0.001));
    CHECK(plate["rows"].size() == 3);
    CHECK(plate["carries"].get<bool>());
    const json onColumn = call(server, "end_plate_check", {{"inner_rows", 2}, {"column", true}, {"column_kind", "wide_beam_b"}, {"column_size", "200"}});
    CHECK(onColumn["Vwp_Rd"].get<double>() == Catch::Approx(303.22).epsilon(0.0005));
    CHECK(onColumn["Mj_Rd"].get<double>() == Catch::Approx(83.22).epsilon(0.001));
    const json classified = call(server, "end_plate_check", {{"inner_rows", 2}, {"column", true}, {"column_size", "200"},
                                                             {"beam_length", 6000}, {"moment", 70}});
    CHECK(classified["Sj_ini"].get<double>() == Catch::Approx(26142.4).epsilon(0.0005));
    CHECK(classified["stiffness_class"] == "semi-rigid");
    CHECK(classified["welds"]["flange"]["Fw_Rd"].get<double>() == Catch::Approx(468.46).epsilon(0.0005));
    const json splice = call(server, "beam_splice_check", {{"moment", 100}, {"shear", 150}});
    CHECK(splice["F_flange"].get<double>() == Catch::Approx(292.74).epsilon(0.0005));
    CHECK_FALSE(splice["carries"].get<bool>());
    const json base = call(server, "column_base_check", {{"axial", 200}, {"moment", 40}, {"shear", 30}});
    CHECK(base["Mj_Rd"].get<double>() == Catch::Approx(61.277).epsilon(0.0005));
    CHECK(base["state"] == "one side in tension");
    CHECK(base["carries"].get<bool>());
    CHECK(base["anchorage"]["governs"] == "concrete cone");
    const json biaxial = call(server, "column_base_check", {{"axial", 200}, {"moment", 40}, {"moment_z", 10}, {"wa", 240}, {"bp", 340}});
    CHECK(biaxial["weak_axis"]["Mj_Rd"].get<double>() == Catch::Approx(69.173).epsilon(0.0005));
    const json fin = call(server, "fin_plate_check", {{"shear", 120}});
    CHECK(fin["V_Rd"].get<double>() == Catch::Approx(142.28).epsilon(0.001));
    CHECK(fin["governs"] == "bearing on the web");
    const json angles = call(server, "web_angle_check", {{"angle", "100 x 10"}, {"z", 60}, {"g", 55}, {"shear", 160}});
    CHECK(angles["V_Rd"].get<double>() == Catch::Approx(146.19).epsilon(0.001));
    CHECK(angles["governs"] == "bearing on the web");
    CHECK_FALSE(angles["carries"].get<bool>());
    CHECK(call(server, "web_angle_check", {{"angle", "150 x 100 x 10"}, {"z", 80}})["length"].get<double>() == 220.0);
    CHECK(rpc(server, "tools/call", {{"name", "web_angle_check"}, {"arguments", {{"angle", "7 x 7"}}}})["error"]["code"] == -32602);
    const json brace = call(server, "brace_check", {{"force", 100}});
    CHECK(brace["governs_tension"] == "block tearing of the angle");
    CHECK(brace["N_t_Rd"].get<double>() == Catch::Approx(141.62).epsilon(1e-4));
    CHECK(brace["carries"] == true);
    const json tube = call(server, "brace_check", {{"brace_kind", "square_tube"}, {"brace", "80 x 80 x 5"}, {"rows", 2}, {"columns", 2}});
    CHECK(tube["tongue"]["width"].get<double>() == 130.0);
    CHECK_FALSE(tube.contains("member"));
    const json strut = call(server, "brace_check", {{"length", 3000}, {"force", -50}});
    CHECK(strut["member"]["Nb_Rd"].get<double>() == Catch::Approx(73.88).epsilon(1e-3));
    CHECK(strut["governs_compression"] == "the brace in buckling");
    const json crossed = call(server, "brace_check", {{"cross", true}, {"bay", 6000}, {"storey", 4000}, {"force", -50}, {"other_force", 50}});
    CHECK(crossed["cross"]["length_out"].get<double>() == Catch::Approx(3605.55).epsilon(1e-5));
    CHECK(crossed["member"]["Nb_Rd"].get<double>() == Catch::Approx(56.69).epsilon(1e-3));
    const json held = call(server, "brace_check", {{"beam_joint", {{"type", "fin_plate"}, {"shear", 90}}}});
    CHECK(held["beam_joint"]["V_Rd"] == call(server, "fin_plate_check", json::object())["V_Rd"]);
    CHECK(rpc(server, "tools/call", {{"name", "brace_check"}, {"arguments", {{"beam_joint", {{"type", "glue"}}}}}})["error"]["code"] == -32602);
    const json pulled = call(server, "fin_plate_check", {{"shear", 80}, {"axial", 60}, {"column", true}, {"column_size", "200"}});
    CHECK(pulled["along_beam"]["parts"].size() == 9);
    CHECK(pulled["along_beam"]["with_shear"].size() == 7);
    CHECK(pulled["use"].get<double>() > 80.0 / pulled["V_Rd"].get<double>());
    CHECK(call(server, "web_angle_check", {{"axial", -40}})["along_beam"]["governs_push"] == "bearing on the web");
    const json onGirder = call(server, "fin_plate_check", {{"shear", 80}, {"girder", {{"size", "400"}, {"drop", 10}}}});
    CHECK(onGirder["girder"]["fits"] == true);
    CHECK(onGirder["girder"]["notch_top"] == 30.0);
    CHECK_FALSE(onGirder["girder"].contains("both"));
    const json twoBeams = call(server, "web_angle_check", {{"shear", 80}, {"girder", {{"opposite", {{"shear", 60}, {"axial", 10}}}}}});
    CHECK(twoBeams["girder"]["both"]["shear_on_web"] == 140.0);
    CHECK(twoBeams["girder"]["both"]["across_web"] == 10.0);
    const json onWeb = call(server, "web_angle_check", {{"shear", 80}, {"axial", 40}, {"column_web", json::object()}});
    CHECK(onWeb["column_web"]["fits"] == true);
    CHECK(onWeb["column_web"]["trim_length"] == 0.0);
    CHECK_FALSE(onWeb.contains("girder"));
    CHECK(rpc(server, "tools/call", {{"name", "web_angle_check"}, {"arguments", {{"girder", json::object()}, {"column_web", json::object()}}}})["error"]["code"] == -32602);
    const json column = call(server, "column_check", {{"above", 300}, {"beams", {{"flange_a", {{"shear", 80}}}, {"web_a", {{"shear", 60}, {"off", 120}}}}}, {"over", 3500}});
    CHECK(column["below"]["N"] == 440.0);
    CHECK(column["Mz"].get<double>() == Catch::Approx(60 * 0.1245));
    CHECK(column.contains("over"));
    CHECK(column["carries"] == true);
    CHECK(rpc(server, "tools/call", {{"name", "column_check"}, {"arguments", {{"beams", {{"left", 5}}}}}})["error"]["code"] == -32602);
    const json stacked = call(server, "column_splice_check", {{"upper_size", "200"}, {"lower_size", "260"}, {"contact", false}, {"web_rows", 2}, {"flange_rows", 4}, {"axial", 400}});
    CHECK(stacked["pack_flange"] == 30.0);
    const json corner = call(server, "end_plate_check", {{"size", "330"}, {"column", true}, {"column_size", "240"}, {"inner_rows", 2}, {"haunch_depth", 300}, {"haunch_length", 800}, {"slope", 5}, {"moment", 100}, {"axial", 30}});
    CHECK(corner["clash"] == "");
    CHECK(corner["haunch"]["depth"].get<double>() > 630.0);
    CHECK(corner["use"].contains("haunch_end"));
    CHECK_FALSE(corner.contains("turned"));
    const json ridge = call(server, "end_plate_check", {{"ridge", true}, {"size", "360"}, {"slope", 6}, {"moment", 60}, {"moment_up", 30}, {"axial_up", -20}});
    CHECK(ridge["turned"]["Mj_Rd"].get<double>() > 30.0);
    CHECK(ridge["worst"].get<double>() >= ridge["turned"]["worst"].get<double>());
    CHECK_FALSE(stacked.contains("buckling"));
    CHECK(call(server, "column_splice_check", {{"axial", 800}, {"length", 4000}, {"above", 1000}})["buckling"]["moment_z"].get<double>() > 1.0);
    CHECK(stacked["clash"] == "");
    CHECK(stacked["checks"].size() >= 7);
    CHECK(call(server, "column_splice_check", {{"end_plates", true}, {"axial", 300}, {"moment_y", 40}})["FT_Rd"].get<double>() > 200.0);
    CHECK(rpc(server, "tools/call", {{"name", "column_splice_check"}, {"arguments", {{"upper_size", "205"}}}})["error"]["code"] == -32602);
    const json header = call(server, "header_plate_check", {{"shear", 80}, {"axial", 60}});
    CHECK(header["governs"] == "the web in shear");
    CHECK(header["along_beam"]["governs_pull"] == "the plate pulled off the support");
    CHECK(call(server, "header_plate_check", {{"girder", {{"size", "300"}}}})["girder"]["notch_bottom"] == 30.0);
    CHECK(rpc(server, "tools/call", {{"name", "header_plate_check"}, {"arguments", {{"w", 500}}}})["error"]["code"] == -32602);
    const json heldByPlate = call(server, "brace_check", {{"beam_joint", {{"type", "header_plate"}, {"shear", 80}, {"axial", 60}}}});
    CHECK(heldByPlate["beam_joint"]["use"] == header["use"]);
    CHECK(rpc(server, "tools/call", {{"name", "web_angle_check"}, {"arguments", {{"girder", "IPE 400"}}}})["error"]["code"] == -32602);
    const json along = call(server, "brace_check", {{"beam_joint", {{"type", "fin_plate"}, {"shear", 80}, {"axial", 60}}}});
    CHECK(along["beam_joint"]["use"] == pulled["use"]);
    CHECK(along["beam_joint"]["N_Rd"] == pulled["along_beam"]["N_t_Rd"]);
    CHECK(rpc(server, "tools/call", {{"name", "brace_check"}, {"arguments", {{"angle", 5}}}})["error"]["code"] == -32602);
    CHECK(rpc(server, "tools/call", {{"name", "brace_check"}, {"arguments", {{"support", "wall"}}}})["error"]["code"] == -32602);
    CHECK(rpc(server, "tools/call", {{"name", "end_plate_check"}, {"arguments", {{"kind", "channel"}}}})["error"]["code"] == -32602);
}

// --- Sheet metal, the cases a wide sweep of generated parts turned up (tools/checks/sheet_sweep.py) ---

namespace {
const json kPlate = {{0, 0, 100, 0}, {100, 0, 100, 60}, {100, 60, 0, 60}, {0, 60, 0, 0}};

// A 100 x 60 plate on the Top plane; returns the answer of base_flange.
json plateOf(Server& server, double thickness, json more = json::object()) {
    const json sketch = call(server, "add_sketch", {{"plane", "Top"}, {"lines", kPlate}});
    json args = {{"sketch", sketch["id"]}, {"thickness", thickness}};
    args.update(more);
    return call(server, "base_flange", args);
}

// The volume of the part with its sheet laid out flat.
double flatVolume(Server& server) {
    call(server, "flat_pattern", {{"flat", true}});
    const json model = call(server, "get_model");
    call(server, "flat_pattern", {{"flat", false}});
    CHECK(model["errors"].empty());
    return model["volume"].get<double>();
}

json rectangle(double x, double y, double w, double h) {
    return {{x, y, x + w, y}, {x + w, y, x + w, y + h}, {x + w, y + h, x, y + h}, {x, y + h, x, y}};
}

std::string tempFile(const char* name) {
    return (std::filesystem::temp_directory_path() / name).string();
}
}  // namespace

TEST_CASE("sheet metal through the server: one wall has the textbook flat length") {
    const double pi = 3.14159265358979323846;
    for (const auto& [t, r] : std::vector<std::pair<double, double>>{{0.5, 0.2}, {1.0, 1.0}, {2.0, 4.0}, {3.0, 1.5}, {6.0, 8.0}}) {
        for (const char* position : {"bend_outside", "material_inside", "material_outside"}) {
            for (const bool down : {false, true}) {
                Server server;
                const json plate = plateOf(server, t);
                if (!plate["model"]["exactKernel"].get<bool>()) {
                    return;
                }
                const double height = 2.0 * (r + t) + 12.0;
                const json wall = call(server, "edge_flange",
                                       {{"a", {0, 0}}, {"b", {100, 0}}, {"height", height}, {"radius", r},
                                        {"position", position}, {"down", down}});
                REQUIRE(wall["model"]["errors"].empty());
                // The plate is cut back for a wall set flush; then the bend at the neutral
                // line, then what of the wall is straight.
                const std::string where = position;
                const double back = where == "material_inside" ? r + t : where == "material_outside" ? r : 0.0;
                const double length = 60.0 - back + pi / 2.0 * (r + 0.44 * t) + height - r - t;
                CAPTURE(t, r, where, down);
                CHECK(flatVolume(server) == Catch::Approx(100.0 * length * t).epsilon(1e-6));
                // And the bent part has what the flat one has, but for the bend: its middle
                // line is longer than its neutral line.
                const double bent = call(server, "get_model")["volume"].get<double>();
                CHECK(bent - 100.0 * length * t == Catch::Approx(pi / 2.0 * 100.0 * t * t * 0.06).margin(1e-3 + 1e-6 * bent));
            }
        }
    }
}

TEST_CASE("sheet metal through the server: K-factor and bend deduction set the flat length") {
    const double pi = 3.14159265358979323846;
    for (const double k : {0.3, 0.4, 0.5}) {
        Server server;
        if (!plateOf(server, 2.0, {{"k_factor", k}})["model"]["exactKernel"].get<bool>()) {
            return;
        }
        call(server, "edge_flange", {{"a", {0, 0}}, {"b", {100, 0}}, {"height", 20.0}, {"radius", 2.0}});
        CHECK(flatVolume(server) == Catch::Approx(100.0 * (60.0 + pi / 2.0 * (2.0 + k * 2.0) + 16.0) * 2.0).epsilon(1e-6));
    }
    for (const double deduction : {3.0, 3.4, 3.8}) {
        Server server;
        plateOf(server, 2.0, {{"bend_deduction", deduction}, {"radius", 2.0}});
        call(server, "edge_flange", {{"a", {0, 0}}, {"b", {100, 0}}, {"height", 20.0}, {"radius", 2.0}});
        // Outside to outside the part is 64 by 20: the flat sheet is their sum less the deduction.
        CHECK(flatVolume(server) == Catch::Approx(100.0 * (64.0 + 20.0 - deduction) * 2.0).epsilon(1e-6));
    }
}

TEST_CASE("sheet metal through the server: a pattern of holes is laid out without the kernel's unfolding") {
    // A wall set flush with a gap leaves a slit: there the body cannot be unfolded, and the
    // holes of the pattern must come from the sheet's own lay-out.
    Server server;
    plateOf(server, 2.0);
    call(server, "edge_flange", {{"a", {100, 0}}, {"b", {100, 60}}, {"height", 20.0}, {"radius", 2.0},
                                 {"position", "material_inside"}, {"start", 15.0}});
    const json hole = call(server, "add_sketch", {{"plane", "Top"}, {"circles", {{20, 30, 4}}}});
    const json cut = call(server, "cut", {{"sketch", hole["id"]}, {"depth", 3.0}, {"through", true}});
    call(server, "linear_pattern", {{"features", {cut["feature"]["id"]}}, {"direction", {1, 0, 0}}, {"count", 4}, {"spacing", 15.0}});
    const std::string path = tempFile("ctrl3d_pattern_test.dxf");
    const json written = call(server, "export_flat_pattern", {{"path", path}});
    std::filesystem::remove(path);
    CHECK(written["missedCuts"] == 0);
    CHECK(written["outlines"] == 5);
    CHECK(written["slits"] == 1);
    CHECK_FALSE(written["fromBody"].get<bool>());
    if (cut["model"]["exactKernel"].get<bool>()) {
        const double bent = call(server, "get_model")["volume"].get<double>();
        CHECK(bent - flatVolume(server) == Catch::Approx(3.14159265358979 / 2.0 * 45.0 * 4.0 * 0.06).margin(0.05));
    }
}

TEST_CASE("sheet metal through the server: a hole through both legs of a U is in the flat sheet twice") {
    Server server;
    const json sketch = call(server, "add_sketch", {{"plane", "Top"}, {"lines", rectangle(0, 0, 160, 60)}});
    call(server, "base_flange", {{"sketch", sketch["id"]}, {"thickness", 2.0}});
    for (const double x : {50.0, 110.0}) {
        const json line = call(server, "add_sketch", {{"plane", "Top"}, {"lines", {{x, 0, x, 60}}}});
        call(server, "sketched_bend", {{"sketch", line["id"]}, {"angle", 90.0}, {"radius", 2.0}});
    }
    const json hole = call(server, "add_sketch", {{"plane", "Right"}, {"circles", {{30, -25, 5}}}});
    const json cut = call(server, "cut", {{"sketch", hole["id"]}, {"depth", 10.0}, {"through", true}});
    if (!cut["model"]["exactKernel"].get<bool>()) {
        return;
    }
    REQUIRE(cut["model"]["errors"].empty());
    const std::string path = tempFile("ctrl3d_u_test.dxf");
    const json written = call(server, "export_flat_pattern", {{"path", path}});
    std::filesystem::remove(path);
    CHECK(written["outlines"] == 3);
    CHECK(written["missedCuts"] == 0);
    CHECK(flatVolume(server) == Catch::Approx((160.0 * 60.0 - 2.0 * 3.14159265358979 * 25.0) * 2.0).epsilon(1e-4));
}

TEST_CASE("sheet metal through the server: a cut through the plate and a wall leaning over it") {
    Server server;
    const json sketch = call(server, "add_sketch", {{"plane", "Top"}, {"lines", rectangle(0, 0, 120, 80)}});
    call(server, "base_flange", {{"sketch", sketch["id"]}, {"thickness", 1.0}});
    call(server, "edge_flange", {{"a", {120, 0}}, {"b", {120, 80}}, {"height", 32.0}, {"radius", 1.0}, {"angle", 120.0}});
    const json slot = call(server, "add_sketch", {{"plane", "Top"}, {"lines", rectangle(97, 30, 12, 10)}});
    const json cut = call(server, "cut", {{"sketch", slot["id"]}, {"depth", 2.0}, {"through", true}});
    if (!cut["model"]["exactKernel"].get<bool>()) {
        return;
    }
    // The slot in the plate is 120 square; what the same cut takes out of the leaning wall is
    // there too: the flat sheet has less than a plate with one slot.
    const std::string path = tempFile("ctrl3d_lean_test.dxf");
    const json written = call(server, "export_flat_pattern", {{"path", path}});
    std::filesystem::remove(path);
    CHECK(written["outlines"] == 2);
    CHECK_FALSE(written["partial"].get<bool>());
    const double wall = 3.14159265358979 * 2.0 / 3.0 * 1.44 + 32.0 - 2.0 / std::tan(3.14159265358979 / 6.0);
    CHECK(flatVolume(server) < (120.0 * 80.0 + 80.0 * wall - 120.0) - 20.0);
    const double bent = call(server, "get_model")["volume"].get<double>();
    CHECK(std::abs(bent - flatVolume(server)) < 0.01 * bent);
}

TEST_CASE("sheet metal through the server: cuts that touch are one opening") {
    Server server;
    plateOf(server, 2.0);
    call(server, "edge_flange", {{"a", {0, 0}}, {"b", {100, 0}}, {"height", 20.0}, {"radius", 2.0}});
    json last;
    for (const double x : {30.0, 40.0}) {
        const json slot = call(server, "add_sketch", {{"plane", "Top"}, {"lines", rectangle(x, 20, 10, 8)}});
        last = call(server, "cut", {{"sketch", slot["id"]}, {"depth", 3.0}, {"through", true}});
    }
    if (!last["model"]["exactKernel"].get<bool>()) {
        return;
    }
    const std::string path = tempFile("ctrl3d_joined_test.dxf");
    const json written = call(server, "export_flat_pattern", {{"path", path}});
    std::filesystem::remove(path);
    CHECK(written["outlines"] == 2);  // the sheet and one 20 x 8 opening
    CHECK(written["missedCuts"] == 0);
}

TEST_CASE("sheet metal through the server: a jog at its smallest offset is refused for the offset") {
    Server server;
    const json sketch = call(server, "add_sketch", {{"plane", "Top"}, {"lines", rectangle(0, 0, 120, 80)}});
    const json plate = call(server, "base_flange", {{"sketch", sketch["id"]}, {"thickness", 1.0}});
    const json line = call(server, "add_sketch", {{"plane", "Top"}, {"lines", {{60, 0, 60, 80}}}});
    const json answer = rpc(server, "tools/call",
                            {{"name", "sketched_bend"},
                             {"arguments", {{"sketch", line["id"]}, {"angle", 90.0}, {"radius", 1.0}, {"jog", 3.0}}}});
    if (plate["model"]["exactKernel"].get<bool>()) {
        CHECK(answer.dump().find("the offset is too small") != std::string::npos);
    }
}

TEST_CASE("sheet metal through the server: a bent part comes back from a STEP file and unfolds the same") {
    // A jog (two bends) and a hem (half a turn): both went wrong for a body read from a file.
    for (const bool hem : {false, true}) {
        Server server;
        const json sketch = call(server, "add_sketch", {{"plane", "Top"}, {"lines", rectangle(0, 0, 120, 80)}});
        const json plate = call(server, "base_flange", {{"sketch", sketch["id"]}, {"thickness", 1.0}});
        if (!plate["model"]["exactKernel"].get<bool>()) {
            return;
        }
        if (hem) {
            call(server, "edge_flange", {{"a", {0, 0}}, {"b", {120, 0}}, {"height", 12.0}, {"radius", 0.5}, {"angle", 180.0}});
        } else {
            const json line = call(server, "add_sketch", {{"plane", "Top"}, {"lines", {{60, 0, 60, 80}}}});
            call(server, "sketched_bend", {{"sketch", line["id"]}, {"angle", 60.0}, {"radius", 1.0}, {"jog", 3.0}});
        }
        const double own = flatVolume(server);
        const std::string step = tempFile(hem ? "ctrl3d_hem_test.step" : "ctrl3d_jog_test.step");
        const std::string path = tempFile("ctrl3d_step_test.dxf");
        call(server, "export_step", {{"path", step}});
        call(server, "new_document");
        call(server, "import_step", {{"path", step}});
        const json written = call(server, "export_flat_pattern", {{"path", path}});
        CAPTURE(hem);
        CHECK(written["fromBody"].get<bool>());
        CHECK_FALSE(written["partial"].get<bool>());
        CHECK_FALSE(written["overlapping"].get<bool>());
        CHECK(written["bends"] == (hem ? 1 : 2));
        CHECK(flatVolume(server) == Catch::Approx(own).epsilon(1e-5));
        std::filesystem::remove(step);
        std::filesystem::remove(path);
    }
}

TEST_CASE("sheet metal through the server: a plate made by extrude becomes a sheet and takes walls") {
    Server server;
    const json sketch = call(server, "add_sketch", {{"plane", "Top"}, {"lines", kPlate}, {"circles", {{50, 30, 6}}}});
    const json body = call(server, "extrude", {{"sketch", sketch["id"]}, {"depth", 1.5}});
    if (!body["model"]["exactKernel"].get<bool>()) {
        return;
    }
    const double before = body["model"]["volume"].get<double>();
    const json sheet = call(server, "sheet_from_body");
    CHECK(sheet.dump().find("BaseFlange") != std::string::npos);
    CHECK(call(server, "get_model")["volume"].get<double>() == Catch::Approx(before).epsilon(1e-9));
    // The outline is drawn on the plate's face, about the middle of it.
    const json wall = call(server, "edge_flange", {{"a", {-50, -30}}, {"b", {50, -30}}, {"height", 15.0}, {"radius", 1.5}});
    CHECK(wall["model"]["errors"].empty());
    CHECK(wall["model"]["volume"].get<double>() > before + 100.0 * 10.0 * 1.5);
    const std::string path = tempFile("ctrl3d_body_test.dxf");
    const json written = call(server, "export_flat_pattern", {{"path", path}});
    std::filesystem::remove(path);
    CHECK(written["bends"] == 1);
    CHECK(written["outlines"] == 2);
    // A second time there is a base flange already.
    callExpectingToolError(server, "sheet_from_body");
    // Undone, the wall first and then the sheet, the extruded plate is back as it was.
    call(server, "undo");
    call(server, "undo");
    const json back = call(server, "get_model");
    CHECK(back["errors"].empty());
    CHECK(back["volume"].get<double>() == Catch::Approx(before).epsilon(1e-9));
}

TEST_CASE("sheet metal through the server: what is not sheet is named when the part is laid flat") {
    // A tab extruded under the plate hangs on it by an edge: no sheet could be bent like that.
    Server server;
    const json plate = plateOf(server, 2.0);
    call(server, "edge_flange", {{"a", {100, 0}}, {"b", {100, 60}}, {"height", 25.0}, {"radius", 2.0}});
    const json tab = call(server, "add_sketch", {{"plane", "Top"}, {"lines", rectangle(40, -15, 20, 15)}});
    call(server, "extrude", {{"sketch", tab["id"]}, {"depth", 2.0}, {"flip", true}});
    if (!plate["model"]["exactKernel"].get<bool>()) {
        return;
    }
    call(server, "flat_pattern", {{"flat", true}});
    const json flat = call(server, "get_model");
    REQUIRE(flat["errors"].size() == 1);
    CHECK(flat["errors"][0].get<std::string>().find("not in the flat pattern") != std::string::npos);
}

TEST_CASE("sheet metal through the server: suppressing a wall others stand on, and bringing it back") {
    Server server;
    const json plate = plateOf(server, 2.0);
    const json wall = call(server, "edge_flange", {{"a", {100, 0}}, {"b", {100, 60}}, {"height", 25.0}, {"radius", 2.0}});
    const json lip = call(server, "edge_flange", {{"parent", wall["feature"]["id"]}, {"height", 12.0}, {"radius", 2.0}});
    const json hole = call(server, "add_sketch", {{"plane", "Top"}, {"circles", {{30, 30, 5}}}});
    call(server, "cut", {{"sketch", hole["id"]}, {"depth", 3.0}, {"through", true}});
    const json whole = call(server, "get_model");
    call(server, "set_suppressed", {{"id", wall["feature"]["id"]}, {"suppressed", true}});
    const json without = call(server, "get_model");
    if (plate["model"]["exactKernel"].get<bool>()) {
        // The lip has nothing to stand on and says so; the plate with its hole is still there.
        CHECK(without["errors"].size() == 1);
        CHECK(without["volume"].get<double>() == Catch::Approx((6000.0 - 3.14159265358979 * 25.0) * 2.0).epsilon(1e-6));
    }
    call(server, "set_suppressed", {{"id", wall["feature"]["id"]}, {"suppressed", false}});
    const json again = call(server, "get_model");
    if (plate["model"]["exactKernel"].get<bool>()) {
        CHECK(again["errors"].empty());
        CHECK(again["volume"].get<double>() == Catch::Approx(whole["volume"].get<double>()));
    }
    (void)lip;
}

TEST_CASE("sheet metal through the server: tabs too long for their window are reported as overlapping") {
    for (const double height : {12.0, 19.0}) {
        Server server;
        json lines = rectangle(0, 0, 100, 100);
        for (const json& side : rectangle(30, 30, 40, 40)) {
            lines.push_back(side);
        }
        const json sketch = call(server, "add_sketch", {{"plane", "Top"}, {"lines", lines}});
        call(server, "base_flange", {{"sketch", sketch["id"]}, {"thickness", 2.0}});
        call(server, "edge_flange", {{"a", {70, 30}}, {"b", {70, 70}}, {"height", height}, {"radius", 4.0}});
        call(server, "edge_flange", {{"a", {30, 70}}, {"b", {30, 30}}, {"height", height}, {"radius", 4.0}});
        const std::string path = tempFile("ctrl3d_window_test.dxf");
        const json written = call(server, "export_flat_pattern", {{"path", path}});
        std::filesystem::remove(path);
        // Laid flat each tab is its bend and its straight part long: 7.7 + 6 fits half of a
        // window 40 wide, 7.7 + 13 does not.
        CAPTURE(height);
        CHECK(written["overlapping"].get<bool>() == (height > 15.0));
    }
}

TEST_CASE("sheet metal through the server: touching corners and mitred hems survive a STEP file") {
    // Walls that meet in a corner touch along a sharp edge, which is no bend; hems mitred into a
    // corner stand a hair apart so that they stay two pieces.
    for (const bool hems : {false, true}) {
        Server server;
        const json plate = plateOf(server, hems ? 1.0 : 3.0);
        if (!plate["model"]["exactKernel"].get<bool>()) {
            return;
        }
        const std::vector<std::pair<json, json>> sides = {
            {{0, 0}, {100, 0}}, {{100, 0}, {100, 60}}, {{100, 60}, {0, 60}}, {{0, 60}, {0, 0}}};
        for (std::size_t i = 0; i < (hems ? 4u : 3u); ++i) {
            json wall = {{"a", sides[i].first}, {"b", sides[i].second}};
            if (hems) {
                wall.update({{"height", 10.0}, {"radius", 0.5}, {"angle", 180.0}});
            } else {
                wall.update({{"height", 24.0}, {"radius", 3.0}, {"position", "material_outside"}});
            }
            REQUIRE(call(server, "edge_flange", wall)["model"]["errors"].empty());
        }
        const double own = flatVolume(server);
        const std::string step = tempFile(hems ? "ctrl3d_hems_test.step" : "ctrl3d_box_test.step");
        const std::string path = tempFile("ctrl3d_step2_test.dxf");
        call(server, "export_step", {{"path", step}});
        call(server, "new_document");
        call(server, "import_step", {{"path", step}});
        const json written = call(server, "export_flat_pattern", {{"path", path}});
        CAPTURE(hems);
        CHECK_FALSE(written["partial"].get<bool>());
        CHECK_FALSE(written["overlapping"].get<bool>());
        CHECK(written["bends"] == (hems ? 4 : 3));
        CHECK(flatVolume(server) == Catch::Approx(own).epsilon(1e-4));
        std::filesystem::remove(step);
        std::filesystem::remove(path);
    }
}

TEST_CASE("sheet metal through the server: flat cuts on round walls that a wide sweep turned up") {
    // A window with an island over a collar round a hole: one of its smooth sides lay too far from
    // its corners, and the program fell over the side it had just given up.
    {
        Server server;
        const json sketch = call(server, "add_sketch",
                                 {{"plane", "Top"}, {"lines", {{0, 0, 160, 0}, {160, 0, 160, 100}, {160, 100, 0, 100}, {0, 100, 0, 0}}},
                                  {"circles", {{80.0, 50.0, 15}}}});
        const json plate = call(server, "base_flange", {{"sketch", sketch["id"]}, {"thickness", 1}});
        if (!plate["model"]["exactKernel"].get<bool>()) {
            return;
        }
        REQUIRE(call(server, "edge_flange", {{"a", {95.0, 50.0}}, {"b", {95.0, 50.0}}, {"height", 6.5}, {"radius", 0.5}})["model"]["errors"].empty());
        call(server, "flat_pattern", {{"flat", true}});
        const double x0 = 80.3207332953005, x1 = 92.72279671986928, y0 = 29.58982949297703, y1 = 44.699688512315106;
        const json window = call(server, "add_sketch",
                                 {{"plane", "Top"}, {"lines", {{x0, y0, x1, y0}, {x1, y0, x1, y1}, {x1, y1, x0, y1}, {x0, y1, x0, y0}}},
                                  {"circles", {{86.52176500758489, 37.14475900264607, 2.4804126849137544}}}});
        call(server, "cut", {{"sketch", window["id"]}, {"depth", 5.0}, {"through", true}});
        const json bent = call(server, "flat_pattern", {{"flat", false}})["model"];
        CHECK(bent["hasBody"].get<bool>());
        CHECK(bent["volume"].get<double>() > 1000.0);
    }
    // A window from a dish's plate over its bend onto its wall, one corner a few hundredths past
    // the end of the bend: the kernel took the whole body with that piece. It is made all the same.
    {
        Server server;
        const json sketch = call(server, "add_sketch", {{"plane", "Top"}, {"circles", {{0, 0, 50}}}});
        call(server, "base_flange", {{"sketch", sketch["id"]}, {"thickness", 1}});
        const json dish = call(server, "edge_flange", {{"a", {50, 0}}, {"b", {50, 0}}, {"height", 9}, {"radius", 2}});
        REQUIRE(dish["model"]["errors"].empty());
        call(server, "flat_pattern", {{"flat", true}});
        const double x0 = 15.848099914141944, x1 = 25.594318485114822, y0 = 40.250227343032535, y1 = 51.514361644703115;
        const json window = call(server, "add_sketch",
                                 {{"plane", "Top"}, {"lines", {{x0, y0, x1, y0}, {x1, y0, x1, y1}, {x1, y1, x0, y1}, {x0, y1, x0, y0}}}});
        call(server, "cut", {{"sketch", window["id"]}, {"depth", 5.0}, {"through", true}});
        const json bent = call(server, "flat_pattern", {{"flat", false}})["model"];
        CHECK(bent["errors"].empty());
        CHECK(bent["solids"] == 1);
        // The window is 9.746 wide and 11.264 high on the flat sheet, 1 thick.
        CHECK(dish["model"]["volume"].get<double>() - bent["volume"].get<double>() == Catch::Approx(9.746 * 11.264).epsilon(0.01));
    }
}

TEST_CASE("sheet metal through the server: lips mitred to meet in a corner unfold the same from a STEP file") {
    // Two lips of one height on neighbouring walls, mitred at 45 degrees, met all along the mitre
    // and were one ring of sheet in the body: read back from a STEP file it was laid flat with
    // one lip torn off its wall and hung on the other lip.
    Server server;
    const json plate = plateOf(server, 2.0);
    if (!plate["model"]["exactKernel"].get<bool>()) {
        return;
    }
    std::vector<int> walls;
    for (const auto& side : std::vector<std::pair<json, json>>{{{100, 60}, {0, 60}}, {{100, 0}, {100, 60}}}) {
        const json wall = call(server, "edge_flange", {{"a", side.first}, {"b", side.second}, {"height", 30.0}, {"radius", 3.0}});
        REQUIRE(wall["model"]["errors"].empty());
        walls.push_back(wall["feature"]["id"].get<int>());
    }
    for (const int wall : walls) {
        REQUIRE(call(server, "edge_flange",
                     {{"parent", wall}, {"height", 11.0}, {"radius", 3.0}, {"mitre_start", 45}, {"mitre_end", 45}})["model"]["errors"]
                    .empty());
    }
    // How wide the drawing in a DXF file is.
    const auto width = [](const std::string& path) {
        std::ifstream in(path);
        std::string code, value;
        double low = 1e300, high = -1e300;
        while (std::getline(in, code) && std::getline(in, value)) {
            const auto trimmed = code.find_first_not_of(" \t\r");
            const std::string key = trimmed == std::string::npos ? "" : code.substr(trimmed, code.find_last_not_of(" \t\r") - trimmed + 1);
            if (key == "10" || key == "11") {
                low = std::min(low, std::stod(value));
                high = std::max(high, std::stod(value));
            }
        }
        return high - low;
    };
    const std::string own = tempFile("ctrl3d_lips_own.dxf");
    const std::string back = tempFile("ctrl3d_lips_step.dxf");
    const std::string step = tempFile("ctrl3d_lips_test.step");
    call(server, "export_flat_pattern", {{"path", own}});
    call(server, "export_step", {{"path", step}});
    call(server, "new_document");
    call(server, "import_step", {{"path", step}});
    const json written = call(server, "export_flat_pattern", {{"path", back}});
    CHECK_FALSE(written["partial"].get<bool>());
    CHECK_FALSE(written["overlapping"].get<bool>());
    CHECK(written["bends"] == 4);
    CHECK(width(own) > 100.0);
    CHECK(width(back) == Catch::Approx(width(own)).margin(0.5));
    std::filesystem::remove(own);
    std::filesystem::remove(back);
    std::filesystem::remove(step);
}

TEST_CASE("sheet metal through the server: rolled edges and teardrop hems") {
    const double pi = 3.14159265358979323846;
    // What a curl of the sheet holds: a part of a ring 100 long.
    const auto curl = [&](double radius, double angle) {
        return 100.0 * pi * ((radius + 1.5) * (radius + 1.5) - radius * radius) * angle / 360.0;
    };
    struct Case {
        double angle, radius, height;
        const char* position;
        double volume;
    };
    const std::vector<Case> cases = {
        {270.0, 3.0, 0.1, "bend_outside", 9000.0 + curl(3.0, 270.0)},                        // a rolled edge: no straight part
        {300.0, 3.0, 4.5, "bend_outside", 9000.0 + curl(3.0, 300.0)},
        {210.0, 2.0, 6.0, "bend_outside", 9000.0 + curl(2.0, 210.0) + 2.5 * 1.5 * 100.0},    // a teardrop hem
        {270.0, 3.0, 0.1, "material_inside", 9000.0 - 4.5 * 1.5 * 100.0 + curl(3.0, 270.0)}, // set back into the sheet
    };
    for (const Case& one : cases) {
        Server server;
        const json plate = plateOf(server, 1.5);
        if (!plate["model"]["exactKernel"].get<bool>()) {
            return;
        }
        CAPTURE(one.angle, one.radius, one.position);
        const json wall = call(server, "edge_flange",
                               {{"a", {0, 0}}, {"b", {100, 0}}, {"height", one.height}, {"angle", one.angle},
                                {"radius", one.radius}, {"position", one.position}});
        REQUIRE(wall["model"]["errors"].empty());
        CHECK(wall["model"]["solids"] == 1);
        CHECK(wall["model"]["volume"].get<double>() == Catch::Approx(one.volume).epsilon(2e-3));
        // Laid flat it is as much sheet as bent (the K-factor only moves where the neutral line lies).
        const std::string path = tempFile("ctrl3d_curl_test.dxf");
        const json written = call(server, "export_flat_pattern", {{"path", path}});
        CHECK_FALSE(written["partial"].get<bool>());
        CHECK_FALSE(written["overlapping"].get<bool>());
        CHECK(written["bends"] == 1);
        CHECK(written["bendList"][0]["angle"].get<double>() == Catch::Approx(one.angle));
        const json fromBody = call(server, "export_flat_pattern", {{"path", path}, {"from_body", true}});
        CHECK_FALSE(fromBody["partial"].get<bool>());
        CHECK(fromBody["bends"] == 1);
        std::filesystem::remove(path);
    }
    // What cannot be: more than 330 degrees, a curl without a radius, a curl that comes back into the sheet,
    // and a curl round a disc too small for it.
    {
        Server server;
        const json plate = plateOf(server, 1.5);
        if (!plate["model"]["exactKernel"].get<bool>()) {
            return;
        }
        for (const json& more : {json{{"angle", 331.0}, {"radius", 3.0}, {"height", 0.1}},
                                 json{{"angle", 200.0}, {"radius", 0.0}, {"height", 5.0}},
                                 json{{"angle", 225.0}, {"radius", 3.0}, {"height", 20.0}}}) {
            json args = {{"a", {0, 0}}, {"b", {100, 0}}};
            args.update(more);
            CAPTURE(more.dump());
            CHECK_FALSE(call(server, "edge_flange", args)["model"]["errors"].empty());
            call(server, "undo");
        }
    }
    {
        Server server;
        const json sketch = call(server, "add_sketch", {{"plane", "Top"}, {"circles", {{0, 0, 4}}}});
        const json disc = call(server, "base_flange", {{"sketch", sketch["id"]}, {"thickness", 1.5}});
        const json wall = call(server, "edge_flange",
                               {{"a", {4, 0}}, {"b", {4, 0}}, {"height", 0.1}, {"angle", 270.0}, {"radius", 3.0}});
        REQUIRE_FALSE(wall["model"]["errors"].empty());
        CHECK(wall["model"]["errors"][0].get<std::string>().find("round edge") != std::string::npos);
    }
}

TEST_CASE("sheet metal through the server: a teardrop finds its length, a hem holds a hem, curls go round a disc") {
    const double pi = 3.14159265358979323846;
    // A teardrop hem whose straight end comes back to the sheet by itself: a tenth short of touching.
    {
        Server server;
        const json plate = plateOf(server, 1.5);
        if (!plate["model"]["exactKernel"].get<bool>()) {
            return;
        }
        for (const double angle : {190.0, 210.0, 225.0, 260.0}) {
            const double radius = 2.0, alpha = (angle - 180.0) * pi / 180.0;
            const double end = (radius * (1.0 + std::cos(alpha)) - 0.1) / std::sin(alpha);
            CAPTURE(angle);
            const json hem = call(server, "edge_flange",
                                  {{"a", {0, 0}}, {"b", {100, 0}}, {"angle", angle}, {"radius", radius}, {"to_sheet", true}});
            REQUIRE(hem["model"]["errors"].empty());
            const double curl = 100.0 * pi * (3.5 * 3.5 - 2.0 * 2.0) * angle / 360.0;
            CHECK(hem["model"]["volume"].get<double>() == Catch::Approx(9000.0 + curl + end * 1.5 * 100.0).epsilon(1e-3));
            call(server, "undo");
        }
    }
    // A hem on the end of a hem. Folded in, it lies between that hem and the sheet, and that hem's
    // gap is opened for it; folded the other way it lies on top and nothing changes.
    for (const bool down : {false, true}) {
        Server server;
        const json plate = plateOf(server, 1.5);
        if (!plate["model"]["exactKernel"].get<bool>()) {
            return;
        }
        CAPTURE(down);
        const json first = call(server, "edge_flange",
                                {{"a", {100, 0}}, {"b", {100, 60}}, {"height", 10.0}, {"angle", 180.0}, {"radius", 0.3}});
        REQUIRE(first["model"]["errors"].empty());
        const int firstId = first["feature"]["id"].get<int>();
        const json second = call(server, "edge_flange",
                                 {{"parent", firstId}, {"height", 5.0}, {"angle", 180.0}, {"radius", 0.3}, {"down", down}});
        REQUIRE(second["model"]["errors"].empty());
        CHECK(second["model"]["solids"] == 1);
        CHECK(second.contains("mitredWith") == !down);
        double gapOfFirst = 0.0;
        const json tree = call(server, "get_document");
        for (const json& feature : tree["features"]) {
            if (feature["id"] == firstId) {
                gapOfFirst = feature["params"]["radius"].get<double>();
            }
        }
        CHECK(gapOfFirst == Catch::Approx(down ? 0.3 : 0.3 + 0.75 + 0.05));
        const std::string path = tempFile("ctrl3d_double_hem_test.dxf");
        const json written = call(server, "export_flat_pattern", {{"path", path}});
        CHECK_FALSE(written["partial"].get<bool>());
        CHECK_FALSE(written["overlapping"].get<bool>());
        CHECK(written["bends"] == 2);
        std::filesystem::remove(path);
    }
    // Round a disc: a rolled rim, and a teardrop with a window drawn on the flat sheet from the
    // plate over the curl onto its straight end, which runs back down.
    {
        Server server;
        const json sketch = call(server, "add_sketch", {{"plane", "Top"}, {"circles", {{0, 0, 40}}}});
        const json disc = call(server, "base_flange", {{"sketch", sketch["id"]}, {"thickness", 1.5}});
        if (!disc["model"]["exactKernel"].get<bool>()) {
            return;
        }
        const json rim = call(server, "edge_flange", {{"a", {40, 0}}, {"b", {40, 0}}, {"height", 0.1}, {"angle", 270.0}, {"radius", 3.0}});
        REQUIRE(rim["model"]["errors"].empty());
        // The bend's section turned about the disc's middle.
        const double theta = 1.5 * pi;
        const double turned = 2.0 * pi * (40.0 * theta * (4.5 * 4.5 - 3.0 * 3.0) / 2.0 +
                                          (4.5 * 4.5 * 4.5 - 3.0 * 3.0 * 3.0) / 3.0 * (1.0 - std::cos(theta)));
        CHECK(rim["model"]["volume"].get<double>() == Catch::Approx(pi * 1600.0 * 1.5 + turned).epsilon(1e-3));
        call(server, "flat_pattern", {{"flat", true}});
        const json hole = call(server, "add_sketch", {{"plane", "Top"}, {"circles", {{50.0, 0.0, 2.0}}}});
        call(server, "cut", {{"sketch", hole["id"]}, {"depth", 5.0}, {"through", true}});
        const json bent = call(server, "flat_pattern", {{"flat", false}})["model"];
        CHECK(bent["errors"].empty());
        const double lost = rim["model"]["volume"].get<double>() - bent["volume"].get<double>();
        CHECK(lost > 10.0);
        CHECK(lost < 30.0);
    }
    {
        Server server;
        const json sketch = call(server, "add_sketch", {{"plane", "Top"}, {"circles", {{0, 0, 40}}}});
        const json disc = call(server, "base_flange", {{"sketch", sketch["id"]}, {"thickness", 1.5}});
        if (!disc["model"]["exactKernel"].get<bool>()) {
            return;
        }
        const json rim = call(server, "edge_flange", {{"a", {40, 0}}, {"b", {40, 0}}, {"height", 8.0}, {"angle", 210.0}, {"radius", 2.0}});
        REQUIRE(rim["model"]["errors"].empty());
        call(server, "flat_pattern", {{"flat", true}});
        const json window = call(server, "add_sketch",
                                 {{"plane", "Top"}, {"lines", {{33, -3, 51, -3}, {51, -3, 51, 3}, {51, 3, 33, 3}, {33, 3, 33, -3}}}});
        call(server, "cut", {{"sketch", window["id"]}, {"depth", 5.0}, {"through", true}});
        const json bent = call(server, "flat_pattern", {{"flat", false}})["model"];
        CHECK(bent["errors"].empty());
        CHECK(bent["solids"] == 1);
        const double lost = rim["model"]["volume"].get<double>() - bent["volume"].get<double>();
        CHECK(lost > 120.0);
        CHECK(lost < 18.0 * 6.0 * 1.5 + 1.0);
    }
}

TEST_CASE("sheet metal through the server: flat cuts in a rolled edge and just over the start of a round bend") {
    // A rolled edge is all bend: a hole drawn on it in the flat sheet was not made in the bent part,
    // and nothing said so.
    {
        Server server;
        const json plate = plateOf(server, 2.0);
        if (!plate["model"]["exactKernel"].get<bool>()) {
            return;
        }
        const json rolled = call(server, "edge_flange",
                                 {{"a", {0, 0}}, {"b", {100, 0}}, {"height", 0.1}, {"angle", 270.0}, {"radius", 2.0}});
        REQUIRE(rolled["model"]["errors"].empty());
        call(server, "flat_pattern", {{"flat", true}});
        const double bend = 1.5 * 3.14159265358979323846 * (2.0 + 0.44 * 2.0);
        const json hole = call(server, "add_sketch", {{"plane", "Top"}, {"circles", {{50.0, -bend / 2.0, 1.5}}}});
        call(server, "cut", {{"sketch", hole["id"]}, {"depth", 5.0}, {"through", true}});
        const json bent = call(server, "flat_pattern", {{"flat", false}})["model"];
        CHECK(bent["errors"].empty());
        // (More than on the flat sheet: the sheet's outer side is stretched round the bend.)
        const double lost = rolled["model"]["volume"].get<double>() - bent["volume"].get<double>();
        CHECK(lost > 14.0);
        CHECK(lost < 15.5);
    }
    // A circle on the plate of a dish that reaches a quarter of a millimetre into the bend of its
    // wall: with the wall at 90 degrees it was made, at any other angle its shallow round cap in
    // the bend took nothing and the cut stayed in the flat pattern.
    for (const double angle : {90.0, 120.0, 180.0, 270.0}) {
        Server server;
        const json sketch = call(server, "add_sketch", {{"plane", "Top"}, {"circles", {{0, 0, 60}}}});
        const json disc = call(server, "base_flange", {{"sketch", sketch["id"]}, {"thickness", 1}});
        if (!disc["model"]["exactKernel"].get<bool>()) {
            return;
        }
        CAPTURE(angle);
        const json wall = call(server, "edge_flange",
                               {{"a", {60, 0}}, {"b", {60, 0}}, {"height", angle > 180.0 ? 0.1 : 8.0}, {"angle", angle}, {"radius", 2.0}});
        REQUIRE(wall["model"]["errors"].empty());
        call(server, "flat_pattern", {{"flat", true}});
        const json hole = call(server, "add_sketch",
                               {{"plane", "Top"}, {"circles", {{-3.0475689628292812, 53.116011491370884, 7.041854759698124}}}});
        call(server, "cut", {{"sketch", hole["id"]}, {"depth", 5.0}, {"through", true}});
        const json bent = call(server, "flat_pattern", {{"flat", false}})["model"];
        CHECK(bent["errors"].empty());
        CHECK(wall["model"]["volume"].get<double>() - bent["volume"].get<double>() == Catch::Approx(155.8).epsilon(0.01));
    }
}

TEST_CASE("sheet metal through the server: walls on the sides of a sheet drawn from its edge") {
    // A U channel 60 wide, 30 high and 50 deep, of 2 mm sheet with 2 mm bends: its web is 52 long
    // between its bends, its legs 26.
    const auto channel = [](Server& server) {
        const json sketch = call(server, "add_sketch", {{"plane", "Front"}, {"lines", {{0, 30, 0, 0}, {0, 0, 60, 0}, {60, 0, 60, 30}}}});
        return call(server, "base_flange", {{"sketch", sketch["id"]}, {"thickness", 2.0}, {"radius", 2.0}, {"depth", 50.0}});
    };
    const double pi = 3.14159265358979323846;
    // What a wall 15 high holds for each millimetre of its edge: its bend and its straight part.
    const double perLength = pi / 4.0 * (4.0 * 4.0 - 2.0 * 2.0) + (15.0 - 4.0) * 2.0;
    for (const int side : {1, 2}) {
        for (const bool down : {false, true}) {
            Server server;
            const json sheet = channel(server);
            if (!sheet["model"]["exactKernel"].get<bool>()) {
                return;
            }
            CAPTURE(side, down);
            // On the web, and on a leg the other way so that the two do not meet.
            const json onWeb = call(server, "edge_flange",
                                    {{"sheet_piece", 2}, {"sheet_side", side}, {"height", 15.0}, {"radius", 2.0}, {"down", down}});
            REQUIRE(onWeb["model"]["errors"].empty());
            CHECK(onWeb["model"]["volume"].get<double>() - sheet["model"]["volume"].get<double>() ==
                  Catch::Approx(52.0 * perLength).epsilon(1e-3));
            const json onLeg = call(server, "edge_flange",
                                    {{"sheet_piece", 1}, {"sheet_side", side}, {"height", 15.0}, {"radius", 2.0}, {"down", true},
                                     {"start", 4.0}, {"end", 3.0}});
            REQUIRE(onLeg["model"]["errors"].empty());
            CHECK(onLeg["model"]["solids"] == 1);
            CHECK(onLeg["model"]["volume"].get<double>() - onWeb["model"]["volume"].get<double>() ==
                  Catch::Approx((26.0 - 7.0) * perLength).epsilon(1e-3));
            const std::string path = tempFile("ctrl3d_channel_side_test.dxf");
            const json written = call(server, "export_flat_pattern", {{"path", path}});
            CHECK_FALSE(written["partial"].get<bool>());
            CHECK_FALSE(written["overlapping"].get<bool>());
            CHECK(written["bends"] == 4);
            const json fromBody = call(server, "export_flat_pattern", {{"path", path}, {"from_body", true}});
            CHECK_FALSE(fromBody["partial"].get<bool>());
            // (Two walls bent the same way on one side of the flat sheet share a bend line there.)
            CHECK(fromBody["bends"].get<int>() >= 3);
            // Laid flat it holds what it holds bent, give or take what the K-factor moves.
            CHECK(flatVolume(server) == Catch::Approx(onLeg["model"]["volume"].get<double>()).epsilon(0.01));
            std::filesystem::remove(path);
        }
    }
    // A hem on a side, a piece that is not there, and a side that is neither.
    {
        Server server;
        const json sheet = channel(server);
        if (!sheet["model"]["exactKernel"].get<bool>()) {
            return;
        }
        CHECK(call(server, "edge_flange", {{"sheet_piece", 3}, {"sheet_side", 2}, {"height", 8.0}, {"radius", 0.5}, {"angle", 180.0}})["model"]["errors"].empty());
        CHECK_FALSE(call(server, "edge_flange", {{"sheet_piece", 4}, {"sheet_side", 1}, {"height", 15.0}})["model"]["errors"].empty());
        call(server, "undo");
        CHECK(rpc(server, "tools/call",
                  {{"name", "edge_flange"}, {"arguments", {{"sheet_piece", 2}, {"sheet_side", 3}, {"height", 15.0}}}})
                  .contains("error"));
    }
}

TEST_CASE("sheet metal through the server: walls on the sides of a rolled part, and copies of walls on a profile") {
    const double pi = 3.14159265358979323846;
    // 40 straight, a quarter turn rolled to 30 about (40, 30), 30 straight up; 2 mm, 50 deep.
    const auto rolled = [](Server& server) {
        const json sketch = call(server, "add_sketch", {{"plane", "Front"}, {"lines", {{0, 0, 40, 0}, {70, 30, 70, 60}}},
                                                        {"arcs", {{40, 30, 40, 0, 70, 30}}}});
        return call(server, "base_flange", {{"sketch", sketch["id"]}, {"thickness", 2.0}, {"radius", 2.0}, {"depth", 50.0}});
    };
    // The section of a wall 15 high bent square on 2 mm: its area and its first moment about the
    // face it rises from, the way it rises.
    const double area = pi / 4.0 * (16.0 - 4.0) + 11.0 * 2.0;
    const double moment = pi / 4.0 * (16.0 - 4.0) * (2.0 - 4.0 * 56.0 / (3.0 * pi * 12.0)) + 22.0 * 7.5;
    for (const bool down : {false, true}) {
        for (const int side : {1, 2}) {
            Server server;
            const json sheet = rolled(server);
            if (!sheet["model"]["exactKernel"].get<bool>()) {
                return;
            }
            CAPTURE(down, side);
            const json wall = call(server, "edge_flange",
                                   {{"sheet_arc", 1}, {"sheet_side", side}, {"height", 15.0}, {"radius", 2.0}, {"down", down}});
            REQUIRE(wall["model"]["errors"].empty());
            CHECK(wall["model"]["solids"] == 1);
            // Turned about the roll's axis a quarter turn: towards it from the inner face (28),
            // or away from it from the outer one (30).
            const double expected = down ? pi / 2.0 * (area * 30.0 + moment) : pi / 2.0 * (area * 28.0 - moment);
            CHECK(wall["model"]["volume"].get<double>() - sheet["model"]["volume"].get<double>() ==
                  Catch::Approx(expected).epsilon(1e-3));
            const std::string path = tempFile("ctrl3d_arc_side_test.dxf");
            const json written = call(server, "export_flat_pattern", {{"path", path}});
            CHECK_FALSE(written["partial"].get<bool>());
            CHECK_FALSE(written["overlapping"].get<bool>());
            CHECK(written["bends"] == 1);
            std::filesystem::remove(path);
        }
    }
    {
        Server server;
        const json sheet = rolled(server);
        if (!sheet["model"]["exactKernel"].get<bool>()) {
            return;
        }
        // Gaps take off their length along the face the wall rises from.
        const json wall = call(server, "edge_flange",
                               {{"sheet_arc", 1}, {"sheet_side", 1}, {"height", 15.0}, {"radius", 2.0}, {"start", 5.0}, {"end", 8.0}});
        REQUIRE(wall["model"]["errors"].empty());
        const double turned = pi / 2.0 - 13.0 / 28.0;
        CHECK(wall["model"]["volume"].get<double>() - sheet["model"]["volume"].get<double>() ==
              Catch::Approx(turned * (area * 28.0 - moment)).epsilon(1e-3));
        // Mirrored across the middle of its depth it stands on the other side, its gaps swapped.
        const json mirrored = call(server, "mirror", {{"features", {wall["feature"]["id"]}}, {"plane_point", {0, 0, 25}},
                                                      {"plane_normal", {0, 0, 1}}});
        CHECK(mirrored["model"]["errors"].empty());
        CHECK(mirrored["model"]["volume"].get<double>() - wall["model"]["volume"].get<double>() ==
              Catch::Approx(wall["model"]["volume"].get<double>() - sheet["model"]["volume"].get<double>()).epsilon(1e-6));
        // What cannot be: a mitre, an arc that is not there, a wall that would reach the roll's middle.
        for (const json& more : {json{{"sheet_arc", 1}, {"sheet_side", 2}, {"mitre_start", 45.0}},
                                 json{{"sheet_arc", 2}, {"sheet_side", 2}},
                                 json{{"sheet_arc", 1}, {"sheet_side", 2}, {"height", 40.0}}}) {
            json args = {{"height", 15.0}, {"radius", 2.0}};
            args.update(more);
            CAPTURE(more.dump());
            CHECK_FALSE(call(server, "edge_flange", args)["model"]["errors"].empty());
            call(server, "undo");
        }
        // A hole drawn on the wall in the flat sheet cannot follow it into the bent part: it is
        // made in the flat pattern only, and said so.
        call(server, "flat_pattern", {{"flat", true}});
        const json hole = call(server, "add_sketch", {{"plane", "Top"}, {"circles", {{60.0, 8.0, 2.0}}}});
        call(server, "cut", {{"sketch", hole["id"]}, {"depth", 5.0}, {"through", true}});
        const json bent = call(server, "flat_pattern", {{"flat", false}})["model"];
        REQUIRE_FALSE(bent["errors"].empty());
        CHECK(bent["errors"][0].get<std::string>().find("flat pattern only") != std::string::npos);
    }
    // Walls on the sides of a U channel's web and leg, mirrored across its middle: on the same
    // side further along, and on the other leg.
    {
        Server server;
        const json sketch = call(server, "add_sketch", {{"plane", "Front"}, {"lines", {{0, 30, 0, 0}, {0, 0, 60, 0}, {60, 0, 60, 30}}}});
        const json sheet = call(server, "base_flange", {{"sketch", sketch["id"]}, {"thickness", 2.0}, {"radius", 2.0}, {"depth", 50.0}});
        if (!sheet["model"]["exactKernel"].get<bool>()) {
            return;
        }
        const json tab = call(server, "edge_flange", {{"sheet_piece", 2}, {"sheet_side", 1}, {"start", 5.0}, {"end", 35.0},
                                                       {"down", true}, {"height", 12.0}, {"radius", 2.0}});
        REQUIRE(tab["model"]["errors"].empty());
        const double one = tab["model"]["volume"].get<double>() - sheet["model"]["volume"].get<double>();
        const json both = call(server, "mirror", {{"features", {tab["feature"]["id"]}}, {"plane_point", {30, 0, 0}},
                                                  {"plane_normal", {1, 0, 0}}});
        CHECK(both["model"]["errors"].empty());
        CHECK(both["model"]["volume"].get<double>() - tab["model"]["volume"].get<double>() == Catch::Approx(one).epsilon(1e-6));
        const json leg = call(server, "edge_flange", {{"sheet_piece", 1}, {"sheet_side", 1}, {"start", 4.0}, {"end", 3.0},
                                                       {"height", 12.0}, {"radius", 2.0}});
        REQUIRE(leg["model"]["errors"].empty());
        const double onLeg = leg["model"]["volume"].get<double>() - both["model"]["volume"].get<double>();
        const json legs = call(server, "mirror", {{"features", {leg["feature"]["id"]}}, {"plane_point", {30, 0, 0}},
                                                  {"plane_normal", {1, 0, 0}}});
        CHECK(legs["model"]["errors"].empty());
        CHECK(legs["model"]["volume"].get<double>() - leg["model"]["volume"].get<double>() == Catch::Approx(onLeg).epsilon(1e-6));
        // Moved along its depth by less than the sheet is deep it lands on no side: said so.
        const json missed = call(server, "linear_pattern", {{"features", {leg["feature"]["id"]}}, {"direction", {0, 0, 1}},
                                                            {"count", 2}, {"spacing", 12}});
        REQUIRE_FALSE(missed["model"]["errors"].empty());
        CHECK(missed["model"]["errors"][0].get<std::string>().find("side of the sheet") != std::string::npos);
    }
}

TEST_CASE("a mirror whose only wall is suppressed builds without repeating itself for ever") {
    // It crashed: the pattern was found not written out on every build, and the build began again.
    Server server;
    const json plate = plateOf(server, 2.0);
    if (!plate["model"]["exactKernel"].get<bool>()) {
        return;
    }
    const json wall = call(server, "edge_flange", {{"a", {0, 0}}, {"b", {100, 0}}, {"height", 10.0}, {"start", 5.0}, {"end", 60.0}});
    REQUIRE(wall["model"]["errors"].empty());
    call(server, "mirror", {{"features", {wall["feature"]["id"]}}, {"plane_point", {50, 0, 0}}, {"plane_normal", {1, 0, 0}}});
    call(server, "set_suppressed", {{"id", wall["feature"]["id"]}, {"suppressed", true}});
    const json model = call(server, "get_model");
    CHECK(model["volume"].get<double>() == Catch::Approx(plate["model"]["volume"].get<double>()).epsilon(1e-9));
}

TEST_CASE("sheet metal through the server: hems and rolled edges give way to each other in corners") {
    const std::vector<std::pair<json, json>> sides = {
        {{0, 0}, {100, 0}}, {{100, 0}, {100, 60}}, {{100, 60}, {0, 60}}, {{0, 60}, {0, 0}}};
    // All round a plate: hems set flush with its sides, rolled edges, rolled edges set flush.
    const std::vector<json> edges = {
        {{"height", 8.0}, {"angle", 180.0}, {"radius", 0.3}, {"position", "material_inside"}},
        {{"height", 8.0}, {"angle", 180.0}, {"radius", 0.3}, {"position", "material_inside"}, {"down", true}},
        {{"height", 0.1}, {"angle", 270.0}, {"radius", 3.0}},
        {{"height", 0.1}, {"angle", 270.0}, {"radius", 3.0}, {"position", "material_inside"}},
        {{"height", 6.0}, {"angle", 210.0}, {"radius", 2.0}},
    };
    for (const json& edge : edges) {
        Server server;
        const json plate = plateOf(server, 1.5);
        if (!plate["model"]["exactKernel"].get<bool>()) {
            return;
        }
        CAPTURE(edge.dump());
        json last;
        for (const auto& side : sides) {
            json args = {{"a", side.first}, {"b", side.second}};
            args.update(edge);
            last = call(server, "edge_flange", args);
            REQUIRE(last["model"]["errors"].empty());
        }
        CHECK(last["model"]["solids"] == 1);
        const std::string path = tempFile("ctrl3d_hems_round_test.dxf");
        const json written = call(server, "export_flat_pattern", {{"path", path}});
        CHECK_FALSE(written["partial"].get<bool>());
        CHECK_FALSE(written["overlapping"].get<bool>());
        CHECK(written["bends"] == 4);
        std::filesystem::remove(path);
    }
    // A box whose walls carry a fold turned in from their tops: the folds stop short of each other,
    // whichever way the walls stand on the sides and in whichever order they are made.
    for (const char* position : {"bend_outside", "material_inside", "material_outside"}) {
        for (const bool wallsFirst : {false, true}) {
            for (const bool rolled : {false, true}) {
                Server server;
                const json plate = plateOf(server, 1.5);
                if (!plate["model"]["exactKernel"].get<bool>()) {
                    return;
                }
                CAPTURE(position, wallsFirst, rolled);
                const json fold = rolled ? json{{"height", 0.1}, {"angle", 270.0}, {"radius", 2.0}}
                                         : json{{"height", 5.0}, {"angle", 180.0}, {"radius", 0.3}};
                std::vector<int> walls;
                json last;
                const auto foldOn = [&](int wall) {
                    json args = fold;
                    args["parent"] = wall;
                    last = call(server, "edge_flange", args);
                    REQUIRE(last["model"]["errors"].empty());
                };
                for (const auto& side : sides) {
                    last = call(server, "edge_flange",
                                {{"a", side.first}, {"b", side.second}, {"height", 15.0}, {"position", position}});
                    REQUIRE(last["model"]["errors"].empty());
                    walls.push_back(last["feature"]["id"].get<int>());
                    if (!wallsFirst) {
                        foldOn(walls.back());
                    }
                }
                if (wallsFirst) {
                    for (const int wall : walls) {
                        foldOn(wall);
                    }
                }
                CHECK(last["model"]["solids"] == 1);
                const std::string path = tempFile("ctrl3d_box_folds_test.dxf");
                const json written = call(server, "export_flat_pattern", {{"path", path}});
                CHECK_FALSE(written["partial"].get<bool>());
                CHECK_FALSE(written["overlapping"].get<bool>());
                CHECK(written["bends"] == 8);
                std::filesystem::remove(path);
            }
        }
    }
}

TEST_CASE("sheet metal through the server: a flush wall beside one that stands outside is made") {
    Server server;
    const json plate = plateOf(server, 2.0);
    call(server, "edge_flange", {{"a", {0, 0}}, {"b", {100, 0}}, {"height", 20.0}, {"radius", 2.0}});
    const json flush = call(server, "edge_flange", {{"a", {100, 0}}, {"b", {100, 60}}, {"height", 20.0}, {"radius", 2.0},
                                                    {"position", "material_inside"}});
    if (!plate["model"]["exactKernel"].get<bool>()) {
        return;
    }
    REQUIRE(flush["model"]["errors"].empty());
    // It starts a sheet's thickness from the corner: its bend is 58 long, the other's 100.
    const double bent = flush["model"]["volume"].get<double>();
    CHECK(bent - flatVolume(server) == Catch::Approx(3.14159265358979 / 2.0 * 158.0 * 4.0 * 0.06).margin(0.05));
}

TEST_CASE("sheet metal through the server: a bridge is a strip raised between two cuts") {
    Server server;
    const json plate = plateOf(server, 2.0);
    const json outline = call(server, "add_sketch", {{"plane", "Top"}, {"lines", rectangle(30, 25, 30, 8)}});
    const json bridge = call(server, "form", {{"sketch", outline["id"]}, {"depth", 4.0}, {"shape", "bridge"}});
    CHECK(bridge["feature"]["name"] == "Bridge1");
    if (!plate["model"]["exactKernel"].get<bool>()) {
        return;
    }
    REQUIRE(bridge["model"]["errors"].empty());
    // The strip only moves: the part holds what the plate held, and the flat sheet is whole.
    CHECK(bridge["model"]["volume"].get<double>() == Catch::Approx(12000.0).epsilon(1e-6));
    CHECK(flatVolume(server) == Catch::Approx(12000.0).epsilon(1e-6));
    // Too short for its height: the ends climb as far as it is raised.
    const json small = call(server, "add_sketch", {{"plane", "Top"}, {"lines", rectangle(70, 40, 10, 4)}});
    const json refused = rpc(server, "tools/call",
                             {{"name", "form"}, {"arguments", {{"sketch", small["id"]}, {"depth", 4.0}, {"shape", "bridge"}}}});
    CHECK(refused.dump().find("too short for its height") != std::string::npos);
}

TEST_CASE("sheet metal through the server: cuts drawn on the flat sheet stay when it is bent again") {
    Server server;
    const json plate = plateOf(server, 2.0);
    call(server, "edge_flange", {{"a", {0, 0}}, {"b", {100, 0}}, {"height", 30.0}, {"radius", 2.0}});
    call(server, "edge_flange", {{"a", {100, 0}}, {"b", {100, 60}}, {"height", 30.0}, {"radius", 2.0}, {"down", true}});
    if (!plate["model"]["exactKernel"].get<bool>()) {
        return;
    }
    const double bent = call(server, "get_model")["volume"].get<double>();
    call(server, "flat_pattern", {{"flat", true}});
    const double flat = call(server, "get_model")["volume"].get<double>();
    // One hole in the plate, one in each wall where it lies unfolded, and a row of them along the first wall.
    const json holes = call(server, "add_sketch", {{"plane", "Top"}, {"circles", {{30, 30, 5}, {30, -15, 4}, {115, 30, 4}}}});
    const json cut = call(server, "cut", {{"sketch", holes["id"]}, {"depth", 5.0}, {"through", true}});
    REQUIRE(cut["model"]["errors"].empty());
    const json one = call(server, "add_sketch", {{"plane", "Top"}, {"circles", {{50, -20, 2}}}});
    const json small = call(server, "cut", {{"sketch", one["id"]}, {"depth", 5.0}, {"through", true}});
    call(server, "linear_pattern", {{"features", {small["feature"]["id"]}}, {"direction", {1, 0, 0}}, {"count", 3}, {"spacing", 10.0}});
    const double pi = 3.14159265358979323846;
    const double taken = (pi * 25.0 + 2.0 * pi * 16.0 + 3.0 * pi * 4.0) * 2.0;
    CHECK(call(server, "get_model")["volume"].get<double>() == Catch::Approx(flat - taken).epsilon(1e-5));
    // Bent again, every one of them is still there.
    call(server, "flat_pattern", {{"flat", false}});
    const json again = call(server, "get_model");
    CHECK(again["errors"].empty());
    CHECK(again["volume"].get<double>() == Catch::Approx(bent - taken).epsilon(1e-5));
    const std::string path = tempFile("ctrl3d_flatcut_test.dxf");
    const json written = call(server, "export_flat_pattern", {{"path", path}});
    std::filesystem::remove(path);
    CHECK(written["outlines"] == 7);
    // One drawn across a bend is cut in the plate, round the bend and in the wall.
    call(server, "flat_pattern", {{"flat", true}});
    const double flatBefore = call(server, "get_model")["volume"].get<double>();
    const json across = call(server, "add_sketch", {{"plane", "Top"}, {"lines", rectangle(64, -12, 12, 20)}});
    call(server, "cut", {{"sketch", across["id"]}, {"depth", 5.0}, {"through", true}});
    const double flatTaken = flatBefore - call(server, "get_model")["volume"].get<double>();
    CHECK(flatTaken == Catch::Approx(12.0 * 20.0 * 2.0).epsilon(1e-6));
    call(server, "flat_pattern", {{"flat", false}});
    const json carried = call(server, "get_model");
    CHECK(carried["errors"].empty());
    // The bent part loses what the flat one does, and a little more where the cut lies in the
    // bend: its middle line is longer than its neutral line by a factor of 3 / 2.88.
    const double inBend = 12.0 * (pi / 2.0 * 2.88) * 2.0;
    CHECK((bent - taken) - carried["volume"].get<double>() == Catch::Approx(flatTaken + inBend * (3.0 / 2.88 - 1.0)).epsilon(2e-3));
    // One drawn half beside the sheet takes what of it lies on the sheet, bent as flat.
    call(server, "flat_pattern", {{"flat", true}});
    const double wholeFlat = call(server, "get_model")["volume"].get<double>();
    const json beside = call(server, "add_sketch", {{"plane", "Top"}, {"circles", {{50, -32.6, 3}}}});
    call(server, "cut", {{"sketch", beside["id"]}, {"depth", 5.0}, {"through", true}});
    const double notched = wholeFlat - call(server, "get_model")["volume"].get<double>();
    CHECK(notched > 1.0);
    CHECK(notched < 3.14159 * 9.0);
    call(server, "flat_pattern", {{"flat", false}});
    const json told = call(server, "get_model");
    CHECK(told["errors"].empty());
    CHECK(carried["volume"].get<double>() - told["volume"].get<double>() == Catch::Approx(notched).epsilon(1e-5));
}

namespace {
// A cut drawn on the flat sheet of the part as it stands: what the flat sheet loses by it, and
// what the bent part does.
std::array<double, 2> cutOnFlat(Server& server, const json& sketch) {
    const double bent = call(server, "get_model")["volume"].get<double>();
    call(server, "flat_pattern", {{"flat", true}});
    const double flat = call(server, "get_model")["volume"].get<double>();
    const json drawn = call(server, "add_sketch", sketch);
    call(server, "cut", {{"sketch", drawn["id"]}, {"depth", 5.0}, {"through", true}});
    const double flatAfter = call(server, "get_model")["volume"].get<double>();
    call(server, "flat_pattern", {{"flat", false}});
    return {flat - flatAfter, bent - call(server, "get_model")["volume"].get<double>()};
}

json both(const json& a, const json& b) {
    json all = a;
    all.insert(all.end(), b.begin(), b.end());
    return all;
}
}  // namespace

TEST_CASE("sheet metal through the server: a cut into the bend of a wall set into the plate is taken from the body") {
    // A wall with its outer face flush with the side: the last radius + thickness of the plate
    // are its bend. A cut that stays clear of that strip is a hole in the flat plate as drawn;
    // one that reaches into it is longer in the flat sheet, which only the body unfolded shows.
    const std::string path = (std::filesystem::temp_directory_path() / "ctrl3d_setin_test.dxf").string();
    for (const bool reaches : {false, true}) {
        Server server;
        const double t = 2.0, r = 2.0;
        const json plate = plateOf(server, t);
        if (!plate["model"]["exactKernel"].get<bool>()) {
            return;
        }
        REQUIRE(call(server, "edge_flange",
                     {{"a", {100, 0}}, {"b", {100, 60}}, {"height", 20.0}, {"radius", r}, {"position", "material_inside"}})["model"]["errors"]
                    .empty());
        const json hole = call(server, "add_sketch", {{"plane", "Top"}, {"lines", rectangle(reaches ? 88 : 84, 20, 10, 10)}});
        REQUIRE(call(server, "cut", {{"sketch", hole["id"]}, {"depth", 5.0}, {"through", true}})["model"]["errors"].empty());
        const double bent = call(server, "get_model")["volume"].get<double>();
        const json written = call(server, "export_flat_pattern", {{"path", path}});
        CHECK(written["fromBody"].get<bool>() == reaches);
        CHECK(written["missedCuts"] == 0);
        // The flat sheet has the volume of the bent part, less what a bend's middle is longer by.
        const double flat = flatVolume(server);
        CHECK(flat == Catch::Approx(bent).epsilon(0.01));
        CHECK(call(server, "get_model")["errors"].empty());
    }
    std::filesystem::remove(path);
}

TEST_CASE("sheet metal through the server: an opening cut at a slant is drawn as far as it reaches on both faces") {
    // A plate bent up by 45 degrees along x = 50; the side x < 50 is the one that turns. A window
    // cut straight down through the turned side goes through the sheet at 45 degrees: on each face
    // of the sheet it is 10 / cos(45) long, and the two outlines lie a thickness apart. The flat
    // pattern has it as long as both together, so that a beam square to the sheet clears it.
    const std::string path = (std::filesystem::temp_directory_path() / "ctrl3d_slant_test.dxf").string();
    const double t = 3.0;
    const double pi = std::acos(-1.0);
    {
        Server server;
        const json plate = plateOf(server, t);
        if (!plate["model"]["exactKernel"].get<bool>()) {
            return;
        }
        const json line = call(server, "add_sketch", {{"plane", "Top"}, {"lines", {{50.0, 0, 50.0, 60}}}});
        REQUIRE(call(server, "sketched_bend", {{"sketch", line["id"]}, {"angle", 45.0}, {"radius", 3.0}})["model"]["errors"].empty());
        const json window = call(server, "add_sketch", {{"plane", "Top"}, {"lines", rectangle(20, 20, 10, 20)}});
        REQUIRE(call(server, "cut", {{"sketch", window["id"]}, {"depth", 4.0}, {"through", true}})["model"]["errors"].empty());
        const json written = call(server, "export_flat_pattern", {{"path", path}});
        CHECK(written["fromBody"] == true);
        CHECK(written["partial"] == false);
        // Beside the window, on either face, a strip a thickness wide (tan 45 = 1) and 20 long.
        CHECK(written["slantedArea"].get<double>() == Catch::Approx(2.0 * t * 20.0).epsilon(1e-6));
        const double length = 10.0 / std::cos(pi / 4.0) + t;
        CHECK(flatVolume(server) == Catch::Approx((100.0 * 60.0 - 20.0 * length) * t).epsilon(1e-6));
        CHECK(call(server, "get_model")["errors"].empty());
    }
    {
        // A countersink is no such opening: the sheet is cut with the hole, the cone is made after.
        Server server;
        plateOf(server, 2.0);
        const json at = call(server, "add_sketch", {{"plane", "Top"}, {"circles", {{30.0, 30.0, 1.0}}}});
        REQUIRE(call(server, "hole",
                     {{"sketch", at["id"]}, {"diameter", 4.0}, {"through", true}, {"kind", "countersink"}, {"head_diameter", 8.0}})["model"]["errors"]
                    .empty());
        REQUIRE(call(server, "edge_flange", {{"a", {100, 0}}, {"b", {100, 60}}, {"height", 20.0}, {"radius", 2.0}})["model"]["errors"].empty());
        const json written = call(server, "export_flat_pattern", {{"path", path}});
        CHECK(written["slantedArea"].get<double>() == Catch::Approx(0.0).margin(1e-9));
        CHECK(written["partial"] == false);
    }
    std::filesystem::remove(path);
}

TEST_CASE("sheet metal through the server: the flat sheet unfolded from the body lies where the plate was drawn") {
    // A plate bent along a slanted line, the side with the origin turned up; then a cut made
    // straight down through the turned-up side, which the sheet's own lay-out cannot follow: the
    // flat sheet is the body unfolded. It lies where the plate was drawn all the same, so a cut
    // drawn on it takes out what was drawn, flat and bent.
    Server server;
    const double t = 3.0;
    const json sketch = call(server, "add_sketch", {{"plane", "Top"}, {"lines", rectangle(0, 0, 80, 80)}});
    const json plate = call(server, "base_flange", {{"sketch", sketch["id"]}, {"thickness", t}});
    if (!plate["model"]["exactKernel"].get<bool>()) {
        return;
    }
    const json line = call(server, "add_sketch", {{"plane", "Top"}, {"lines", {{43.0, 0, 53.0, 80}}}});
    REQUIRE(call(server, "sketched_bend",
                 {{"sketch", line["id"]}, {"angle", 45.0}, {"radius", 4.5}, {"flip", true}, {"reverse", true}})["model"]["errors"]
                .empty());
    const json slanted = call(server, "add_sketch", {{"plane", "Top"}, {"lines", rectangle(34, 30, 6, 4)}});
    REQUIRE(call(server, "cut", {{"sketch", slanted["id"]}, {"depth", 4.0}, {"through", true}})["model"]["errors"].empty());
    for (const auto& at : {std::array<double, 2>{60.0, 60.0}, std::array<double, 2>{10.0, 12.0}}) {
        const auto lost = cutOnFlat(server, {{"plane", "Top"}, {"lines", rectangle(at[0], at[1], 3, 3)}});
        CHECK(lost[0] == Catch::Approx(t * 9.0).epsilon(1e-6));
        CHECK(lost[1] == Catch::Approx(t * 9.0).epsilon(1e-6));
    }
    CHECK(call(server, "get_model")["errors"].empty());
}

TEST_CASE("sheet metal through the server: a cut drawn flat is made across bends, islands and edges alike") {
    const double pi = 3.14159265358979323846;
    const double t = 2.0, r = 2.0;
    const double allowance = pi / 2.0 * (r + 0.44 * t);
    // The middle of the sheet is longer in a bend than the layer that keeps its length.
    const double more = (r + t / 2.0) / (r + 0.44 * t) - 1.0;
    {
        // A ring (an outline with an island left standing) across the bend of a wall.
        Server server;
        const json plate = plateOf(server, t);
        if (!plate["model"]["exactKernel"].get<bool>()) {
            return;
        }
        call(server, "edge_flange", {{"a", {0, 0}}, {"b", {100, 0}}, {"height", 30.0}, {"radius", r}});
        const double height = allowance + 12.0;
        const auto lost = cutOnFlat(server, {{"plane", "Top"},
                                             {"lines", both(rectangle(40, -allowance - 6.0, 20, height),
                                                            rectangle(46, -allowance - 3.0, 8, height - 6.0))}});
        const double area = 20.0 * height - 8.0 * (height - 6.0);
        CHECK(lost[0] == Catch::Approx(t * area).epsilon(1e-6));
        CHECK(lost[1] == Catch::Approx(t * (area + 12.0 * allowance * more)).epsilon(1e-5));
        // A ring on the wall alone, seen there from the other side.
        const auto onWall = cutOnFlat(server, {{"plane", "Top"}, {"lines", both(rectangle(70, -24, 20, 10), rectangle(74, -22, 12, 6))}});
        CHECK(onWall[0] == Catch::Approx(t * (200.0 - 72.0)).epsilon(1e-6));
        CHECK(onWall[1] == Catch::Approx(onWall[0]).epsilon(1e-6));
        // A notch over the edge of the plate where no wall stands.
        const auto notch = cutOnFlat(server, {{"plane", "Top"}, {"lines", rectangle(40, 55, 10, 10)}});
        CHECK(notch[0] == Catch::Approx(t * 50.0).epsilon(1e-6));
        CHECK(notch[1] == Catch::Approx(notch[0]).epsilon(1e-6));
        CHECK(call(server, "get_model")["errors"].empty());
    }
    {
        // Across a bend made along a line, and across two of them.
        Server server;
        const json sketch = call(server, "add_sketch", {{"plane", "Top"}, {"lines", rectangle(0, 0, 120, 80)}});
        call(server, "base_flange", {{"sketch", sketch["id"]}, {"thickness", t}});
        for (const double at : {40.0, 80.0}) {
            const json line = call(server, "add_sketch", {{"plane", "Top"}, {"lines", {{at, 0, at, 80}}}});
            REQUIRE(call(server, "sketched_bend", {{"sketch", line["id"]}, {"angle", 90.0}, {"radius", r}})["model"]["errors"].empty());
        }
        const auto lost = cutOnFlat(server, {{"plane", "Top"}, {"lines", rectangle(20, 20, 80, 20)}});
        CHECK(lost[0] == Catch::Approx(t * 1600.0).epsilon(1e-6));
        CHECK(lost[1] == Catch::Approx(t * (1600.0 + 2.0 * 20.0 * allowance * more)).epsilon(1e-5));
        CHECK(call(server, "get_model")["errors"].empty());
    }
    {
        // On a sheet drawn from its edge: the flat strip stands along its first piece. Drawn as
        // an L, the strip starts at the top of the upright (30 high, 26 of it straight).
        Server server;
        const json sketch = call(server, "add_sketch", {{"plane", "Front"}, {"lines", {{-40, 0, 0, 0}, {0, 0, 0, 30}}}});
        REQUIRE(call(server, "base_flange", {{"sketch", sketch["id"]}, {"thickness", t}, {"radius", r}, {"depth", 50.0}})["model"]["errors"]
                    .empty());
        const auto down = [](double along) { return 30.0 - along; };
        const auto hole = cutOnFlat(server, {{"plane", "Right"}, {"circles", {{-25, down(13.0), 4}}}});
        CHECK(hole[0] == Catch::Approx(t * pi * 16.0).epsilon(1e-6));
        CHECK(hole[1] == Catch::Approx(hole[0]).epsilon(1e-6));
        const auto across = cutOnFlat(server, {{"plane", "Right"}, {"lines", rectangle(-45, down(26.0 + allowance + 5.0), 10, allowance + 10.0)}});
        CHECK(across[0] == Catch::Approx(t * 10.0 * (allowance + 10.0)).epsilon(1e-6));
        CHECK(across[1] == Catch::Approx(t * 10.0 * (allowance + 10.0 + allowance * more)).epsilon(1e-5));
        CHECK(call(server, "get_model")["errors"].empty());
    }
    {
        // A wall set into the plate takes its bend out of it: what is drawn there lies in the bend.
        Server server;
        plateOf(server, t);
        call(server, "edge_flange",
             {{"a", {0, 0}}, {"b", {100, 0}}, {"height", 25.0}, {"radius", 8.0}, {"position", "material_inside"}, {"down", true}});
        const auto lost = cutOnFlat(server, {{"plane", "Top"}, {"lines", rectangle(40, 0, 10, 3)}});
        CHECK(lost[0] == Catch::Approx(t * 30.0).epsilon(1e-6));
        CHECK(lost[1] == Catch::Approx(t * 30.0 * (8.0 + t / 2.0) / (8.0 + 0.44 * t)).epsilon(1e-5));
    }
    {
        // A wall drawn up from a round edge is a piece of a tube: what is drawn on its straight part
        // in the flat sheet is cut where it lies round the edge and up the wall. The flat ring is
        // wider than the tube out there, so the bent part loses less than the flat sheet does:
        // the tube's middle is 'tube' from the axis, the ring 'far' from its middle.
        const auto onTube = [&](double tube, const std::function<bool(double, double)>& in, double x0, double x1, double y0, double y1) {
            double sum = 0.0;
            const int n = 600;
            for (int i = 0; i < n; ++i) {
                for (int j = 0; j < n; ++j) {
                    const double x = x0 + (x1 - x0) * (i + 0.5) / n, y = y0 + (y1 - y0) * (j + 0.5) / n;
                    sum += in(x, y) ? 1.0 / std::hypot(x, y) : 0.0;
                }
            }
            return t * tube * sum * (x1 - x0) * (y1 - y0) / n / n;
        };
        Server server;
        const json sketch = call(server, "add_sketch", {{"plane", "Top"}, {"circles", {{0, 0, 50}}}});
        call(server, "base_flange", {{"sketch", sketch["id"]}, {"thickness", t}});
        REQUIRE(call(server, "edge_flange", {{"a", {50, 0}}, {"b", {50, 0}}, {"height", 20.0}, {"radius", r}})["model"]["errors"].empty());
        const auto inside = cutOnFlat(server, {{"plane", "Top"}, {"circles", {{10, 10, 5}}}});
        CHECK(inside[1] == Catch::Approx(inside[0]).epsilon(1e-6));
        const auto window = cutOnFlat(server, {{"plane", "Top"}, {"lines", rectangle(40, 40, 3, 3)}});
        CHECK(window[0] == Catch::Approx(t * 9.0).epsilon(1e-6));
        CHECK(window[1] == Catch::Approx(onTube(50.0 + r + t / 2.0, [](double, double) { return true; }, 40, 43, 40, 43)).epsilon(2e-3));
        const auto hole = cutOnFlat(server, {{"plane", "Top"}, {"circles", {{-44, 44, 3}}}});
        CHECK(hole[1] == Catch::Approx(onTube(50.0 + r + t / 2.0,
                                              [](double x, double y) { return (x + 44) * (x + 44) + (y - 44) * (y - 44) <= 9.0; }, -47, -41,
                                              41, 47))
                             .epsilon(3e-3));
        // A notch from the rim of the wall down: what lies past the rim is no sheet.
        const double rim = 50.0 + allowance + 20.0 - (r + t);
        const auto notch = cutOnFlat(server, {{"plane", "Top"}, {"lines", rectangle(-62, -3, -20, 6)}});
        CHECK(notch[1] == Catch::Approx(onTube(50.0 + r + t / 2.0, [&](double x, double y) { return std::hypot(x, y) <= rim; }, -82, -62, -3, 3))
                              .epsilon(3e-3));
        const json sound = call(server, "get_model");
        CHECK(sound["errors"].empty());
        CHECK(sound["solids"] == 1);
    }
    // What the bent part loses for an outline of the flat sheet that lies on a plate with a wall on
    // its round edge (the edge 'edge' from the middle, the wall leaning 'lean' radians from the
    // plate, straight for 'straight' past its bend): on the plate the sheet itself; in the bend
    // and on the wall, the sheet where it lies round the edge, which is nearer to or farther from
    // the middle than in the flat ring.
    const auto onDish = [&](double edge, double lean, double straight, const std::function<bool(double, double)>& in, double x0,
                            double x1, double y0, double y1) {
        const double neutral = r + 0.44 * t, bend = lean * neutral;
        double sum = 0.0;
        const int n = 500, across = 8;
        for (int i = 0; i < n; ++i) {
            for (int j = 0; j < n; ++j) {
                const double x = x0 + (x1 - x0) * (i + 0.5) / n, y = y0 + (y1 - y0) * (j + 0.5) / n;
                const double far = std::hypot(x, y), out = far - edge;
                if (!in(x, y) || out > bend + straight) {
                    continue;
                }
                if (out <= 0.0) {
                    sum += t;
                    continue;
                }
                double through = 0.0;
                for (int k = 0; k < across; ++k) {
                    const double u = (k + 0.5) * t / across;
                    through += out < bend ? ((r + u) * std::sin(out / neutral) + edge) * (r + u) / neutral
                                          : (r + u) * std::sin(lean) + (out - bend) * std::cos(lean) + edge;
                }
                sum += through * t / across / far;
            }
        }
        return sum * (x1 - x0) * (y1 - y0) / n / n;
    };
    {
        // Into the wall's bend too: there the sheet runs round the edge and round the bend at once,
        // a piece of a ring. An outline that lies on the plate, in the bend and on the wall is cut in all three.
        Server server;
        const json sketch = call(server, "add_sketch", {{"plane", "Top"}, {"circles", {{0, 0, 50}}}});
        call(server, "base_flange", {{"sketch", sketch["id"]}, {"thickness", t}});
        REQUIRE(call(server, "edge_flange", {{"a", {50, 0}}, {"b", {50, 0}}, {"height", 20.0}, {"radius", r}})["model"]["errors"].empty());
        const auto across = cutOnFlat(server, {{"plane", "Top"}, {"circles", {{52, 0, 6}}}});
        CHECK(across[0] == Catch::Approx(t * pi * 36.0).epsilon(1e-6));
        CHECK(across[1] == Catch::Approx(onDish(50.0, pi / 2.0, 20.0 - (r + t),
                                                [](double x, double y) { return (x - 52) * (x - 52) + y * y <= 36.0; }, 46, 58, -6, 6))
                               .epsilon(3e-3)
                               .margin(1.0));
        const json sound = call(server, "get_model");
        CHECK(sound["errors"].empty());
        CHECK(sound["solids"] == 1);
    }
    {
        // A ring drawn on the wall, round an island: the island is cut loose all round and the wall
        // keeps its one opening. And a circle across a straight bend has one smooth side there, not
        // hundreds of flat ones.
        Server server;
        const json sketch = call(server, "add_sketch", {{"plane", "Top"}, {"circles", {{0, 0, 50}}}});
        call(server, "base_flange", {{"sketch", sketch["id"]}, {"thickness", t}});
        REQUIRE(call(server, "edge_flange", {{"a", {50, 0}}, {"b", {50, 0}}, {"height", 20.0}, {"radius", r}})["model"]["errors"].empty());
        const auto ring = cutOnFlat(server, {{"plane", "Top"}, {"circles", {{60, 0, 8}, {60, 0, 3}}}});
        CHECK(ring[0] == Catch::Approx(t * pi * (64.0 - 9.0)).epsilon(1e-6));
        CHECK(ring[1] == Catch::Approx(onDish(50.0, pi / 2.0, 20.0 - (r + t),
                                              [](double x, double y) {
                                                  const double far = (x - 60) * (x - 60) + y * y;
                                                  return far <= 64.0 && far >= 9.0;
                                              },
                                              52, 68, -8, 8))
                             .epsilon(3e-3)
                             .margin(1.0));
        const json loose = call(server, "get_model");
        CHECK(loose["errors"].empty());
        CHECK(loose["solids"] == 2);
    }
    {
        Server server;
        plateOf(server, t);
        const json line = call(server, "add_sketch", {{"plane", "Top"}, {"lines", {{50.0, 0, 50.0, 60}}}});
        REQUIRE(call(server, "sketched_bend", {{"sketch", line["id"]}, {"angle", 90.0}, {"radius", r}})["model"]["errors"].empty());
        const int before = static_cast<int>(call(server, "get_model")["faces"].get<int>());
        const auto round = cutOnFlat(server, {{"plane", "Top"}, {"circles", {{50, 30, 12}}}});
        CHECK(round[0] == Catch::Approx(t * pi * 144.0).epsilon(1e-6));
        const json sound = call(server, "get_model");
        CHECK(sound["errors"].empty());
        CHECK(sound["solids"] == 1);
        // The opening's side: round on each flat face, and in the bend a few smooth pieces.
        CHECK(sound["faces"].get<int>() < before + 24);
    }
    {
        // A wall that leans is a piece of a cone: the same there, at 60 degrees and at 135. Folded
        // right back over the plate (180) it lies flat again, a bend and a thickness above it.
        for (const double degrees : {60.0, 135.0, 180.0}) {
            Server server;
            const double lean = degrees * pi / 180.0, height = 14.0;
            const json sketch = call(server, "add_sketch", {{"plane", "Top"}, {"circles", {{0, 0, 50}}}});
            call(server, "base_flange", {{"sketch", sketch["id"]}, {"thickness", t}});
            REQUIRE(call(server, "edge_flange", {{"a", {50, 0}}, {"b", {50, 0}}, {"height", height}, {"radius", r}, {"angle", degrees}})["model"]["errors"]
                        .empty());
            const auto window = cutOnFlat(server, {{"plane", "Top"}, {"lines", rectangle(45, -5, 12, 10)}});
            CHECK(window[0] == Catch::Approx(t * 120.0).epsilon(1e-6));
            CHECK(window[1] == Catch::Approx(onDish(50.0, lean, degrees > 179.0 ? height - (r + t) : height - (r + t) * std::tan(lean / 2.0),
                                                    [](double, double) { return true; }, 45, 57, -5, 5))
                                   .epsilon(3e-3)
                                   .margin(1.0));
            const json sound = call(server, "get_model");
            CHECK(sound["errors"].empty());
            CHECK(sound["solids"] == 1);
        }
    }
    {
        // The same on a collar round an opening, where the tube is narrower than the ring: more is lost bent than flat.
        Server server;
        const json sketch = call(server, "add_sketch", {{"plane", "Top"}, {"lines", rectangle(-60, -60, 120, 120)}, {"circles", {{0, 0, 30}}}});
        call(server, "base_flange", {{"sketch", sketch["id"]}, {"thickness", t}});
        REQUIRE(call(server, "edge_flange", {{"a", {30, 0}}, {"b", {30, 0}}, {"height", 10.0}, {"radius", r}})["model"]["errors"].empty());
        const auto hole = cutOnFlat(server, {{"plane", "Top"}, {"circles", {{-16, 16, 2}}}});
        double sum = 0.0;
        const int n = 600;
        for (int i = 0; i < n; ++i) {
            for (int j = 0; j < n; ++j) {
                const double x = -18.0 + 4.0 * (i + 0.5) / n, y = 14.0 + 4.0 * (j + 0.5) / n;
                sum += (x + 16) * (x + 16) + (y - 16) * (y - 16) <= 4.0 ? 1.0 / std::hypot(x, y) : 0.0;
            }
        }
        CHECK(hole[1] > hole[0]);
        CHECK(hole[1] == Catch::Approx(t * (30.0 - r - t / 2.0) * sum * 16.0 / n / n).epsilon(3e-3));
        // All the way round: the top of the collar comes off in one cut.
        const auto top = cutOnFlat(server, {{"plane", "Top"}, {"circles", {{0, 0, 22}}}});
        const double lip = 30.0 - allowance - (10.0 - (r + t));  // where the collar ends in the flat sheet
        // (less what of the hole just made lay in it)
        const double ring = t * (30.0 - r - t / 2.0) * 2.0 * pi * (22.0 - lip);
        CHECK(top[1] < ring * 1.002);
        CHECK(top[1] > (ring - hole[1]) * 0.998);
        const json sound = call(server, "get_model");
        CHECK(sound["errors"].empty());
        CHECK(sound["solids"] == 1);
    }
}

TEST_CASE("the tree can be reordered: a feature moves with its sketch, and not before what it needs") {
    Server server;
    const json plate = plateOf(server, 2.0);
    const json first = call(server, "add_sketch", {{"plane", "Top"}, {"circles", {{20, 30, 4}}}});
    const json one = call(server, "cut", {{"sketch", first["id"]}, {"depth", 3.0}, {"through", true}});
    const json second = call(server, "add_sketch", {{"plane", "Top"}, {"circles", {{60, 30, 6}}}});
    const json two = call(server, "cut", {{"sketch", second["id"]}, {"depth", 3.0}, {"through", true}});
    const json row = call(server, "linear_pattern", {{"features", {one["feature"]["id"]}}, {"direction", {1, 0, 0}}, {"count", 2}, {"spacing", 12.0}});
    const bool exact = plate["model"]["exactKernel"].get<bool>();
    const double volume = exact ? call(server, "get_model")["volume"].get<double>() : 0.0;
    const auto ids = [&] {
        std::vector<long long> order;
        const json document = call(server, "get_document");
        for (const json& feature : document["features"]) {
            order.push_back(feature["id"].get<long long>());
        }
        return order;
    };
    const std::vector<long long> was = ids();
    // The second cut before the first: its sketch goes with it.
    call(server, "move_feature", {{"id", two["feature"]["id"]}, {"before", one["feature"]["id"]}});
    const std::vector<long long> now = ids();
    const auto at = [&](const json& id) {
        return std::find(now.begin(), now.end(), id.get<long long>()) - now.begin();
    };
    CHECK(at(second["id"]) + 1 == at(two["feature"]["id"]));
    CHECK(at(two["feature"]["id"]) < at(first["id"]));
    CHECK(at(first["id"]) + 1 == at(one["feature"]["id"]));
    const json after = call(server, "get_model");
    if (exact) {
        CHECK(after["errors"].empty());
        CHECK(after["volume"].get<double>() == Catch::Approx(volume));
    }
    // The pattern cannot come before the cut it repeats, nor a cut before the plate it cuts.
    callExpectingToolError(server, "move_feature", {{"id", row["feature"]["id"]}, {"before", one["feature"]["id"]}});
    callExpectingToolError(server, "move_feature", {{"id", one["feature"]["id"]}, {"before", plate["feature"]["id"]}});
    // Undone, the tree is as it was.
    call(server, "undo");
    CHECK(ids() == was);
}

TEST_CASE("faces can be given a colour of their own, and it is kept in the file") {
    Server server;
    plateOf(server, 2.0);
    const json coloured = call(server, "set_face_color", {{"faces", {0, 3}}, {"color", "#2F80ED"}});
    REQUIRE(coloured["faceColors"].size() == 2);
    CHECK(coloured["faceColors"][0]["face"] == 0);
    CHECK(coloured["faceColors"][1]["color"] == "#2F80ED");
    // Another colour for one of them; the other keeps its own.
    call(server, "set_face_color", {{"faces", {3}}, {"color", "#ff0000"}});
    const std::string path = tempFile("ctrl3d_face_colour_test.ctrl3d");
    call(server, "save_document", {{"path", path}});
    call(server, "new_document");
    CHECK(call(server, "get_document")["faceColors"].empty());
    call(server, "open_document", {{"path", path}});
    std::filesystem::remove(path);
    const json opened = call(server, "get_document");
    REQUIRE(opened["faceColors"].size() == 2);
    CHECK(opened["faceColors"][0]["color"] == "#2F80ED");
    CHECK(opened["faceColors"][1]["color"] == "#FF0000");
    // In a STEP file the coloured faces carry their colours.
    if (call(server, "get_model")["exactKernel"].get<bool>()) {
        const std::string step = tempFile("ctrl3d_face_colour_test.step");
        call(server, "export_step", {{"path", step}});
        std::ifstream written(step);
        const std::string text((std::istreambuf_iterator<char>(written)), std::istreambuf_iterator<char>());
        written.close();
        std::filesystem::remove(step);
        CHECK(text.find("COLOUR_RGB") != std::string::npos);
        CHECK(text.find("0.18") != std::string::npos);  // the red of #2F80ED: 47 / 255
    }
    // Taken away again, and undone.
    CHECK(call(server, "set_face_color", {{"faces", {0, 3}}})["faceColors"].empty());
    call(server, "undo");
    CHECK(call(server, "get_document")["faceColors"].size() == 2);
}

TEST_CASE("sheet metal through the server: a form that runs over the edge of the sheet is refused with a reason") {
    Server server;
    const json plate = plateOf(server, 2.0);
    if (!plate["model"]["exactKernel"].get<bool>()) {
        return;
    }
    const json over = call(server, "add_sketch",
                           {{"plane", "Top"}, {"lines", {{90, 20, 110, 20}, {110, 20, 110, 40}, {110, 40, 90, 40}, {90, 40, 90, 20}}}});
    const json refused = call(server, "form", {{"sketch", over["id"]}, {"depth", 3.0}});
    REQUIRE(refused["model"]["errors"].size() == 1);
    CHECK(refused["model"]["errors"][0].get<std::string>().find("over the edge of the sheet") != std::string::npos);
    CHECK(refused["model"]["volume"].get<double>() == Catch::Approx(12000.0).epsilon(1e-6));
    call(server, "undo");
    call(server, "undo");
    // Up to the edge is fine.
    const json upTo = call(server, "add_sketch",
                           {{"plane", "Top"}, {"lines", {{80, 20, 100, 20}, {100, 20, 100, 40}, {100, 40, 80, 40}, {80, 40, 80, 20}}}});
    CHECK(call(server, "form", {{"sketch", upTo["id"]}, {"depth", 3.0}})["model"]["errors"].empty());
}

TEST_CASE("sheet metal through the server: a louver and a bridge bring their cuts into the flat pattern") {
    Server server;
    const json plate = plateOf(server, 2.0);
    if (!plate["model"]["exactKernel"].get<bool>()) {
        return;
    }
    const json first = call(server, "add_sketch", {{"plane", "Top"}, {"lines", rectangle(20, 20, 30, 8)}});
    REQUIRE(call(server, "form", {{"sketch", first["id"]}, {"depth", 4.0}, {"shape", "bridge"}})["model"]["errors"].empty());
    const json second = call(server, "add_sketch", {{"plane", "Top"}, {"lines", rectangle(60, 35, 30, 8)}});
    const json louver = call(server, "form", {{"sketch", second["id"]}, {"depth", 4.0}, {"shape", "louver"}});
    REQUIRE(louver["model"]["errors"].empty());
    call(server, "linear_pattern",
         {{"features", {louver["feature"]["id"]}}, {"direction", {0, 0, -1}}, {"count", 2}, {"spacing", 12.0}});
    const std::string path = tempFile("form_cuts.dxf");
    const json flat = call(server, "export_flat_pattern", {{"path", path}});
    // Two for the bridge, one for each louver.
    CHECK(flat["formCuts"] == 4);
    CHECK(flat["forms"] == 3);
    std::ifstream file(path);
    const std::string text((std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>());
    // The outline has four lines, and the four cuts are lines of the cutting layer too.
    std::size_t cuts = 0;
    for (std::size_t at = text.find("\nCUT\n"); at != std::string::npos; at = text.find("\nCUT\n", at + 1)) {
        ++cuts;
    }
    CHECK(cuts == 8);
}

TEST_CASE("sheet metal through the server: a jog steeper than upright keeps the sheet in one piece") {
    // The first bend folds the sheet back under the plate, across where the second is made: the
    // second must take what hangs on its side, not slice through it.
    Server server;
    const json sketch = call(server, "add_sketch", {{"plane", "Top"}, {"lines", rectangle(0, 0, 240, 60)}});
    const json plate = call(server, "base_flange", {{"sketch", sketch["id"]}, {"thickness", 1.0}});
    if (!plate["model"]["exactKernel"].get<bool>()) {
        return;
    }
    const json line = call(server, "add_sketch", {{"plane", "Top"}, {"lines", {{69.57, 0, 69.57, 60}}}});
    const json jog = call(server, "sketched_bend", {{"sketch", line["id"]}, {"radius", 2.0}, {"angle", 120.0}, {"jog", 13.0}});
    REQUIRE(jog["model"]["errors"].empty());
    CHECK(jog["model"]["solids"] == 1);
    // A cut far out on the side that stays finds the sheet where it was drawn.
    const auto lost = cutOnFlat(server, {{"plane", "Top"}, {"lines", rectangle(150, 20, 2, 10)}});
    CHECK(lost[0] == Catch::Approx(20.0).epsilon(1e-6));
    CHECK(lost[1] == Catch::Approx(20.0).epsilon(1e-6));
}

TEST_CASE("sheet metal through the server: a copy of a louver that lands off the sheet is told") {
    Server server;
    const json sketch = call(server, "add_sketch", {{"plane", "Top"}, {"lines", rectangle(0, 0, 120, 80)}});
    const json plate = call(server, "base_flange", {{"sketch", sketch["id"]}, {"thickness", 0.8}});
    if (!plate["model"]["exactKernel"].get<bool>()) {
        return;
    }
    const json outline = call(server, "add_sketch", {{"plane", "Top"}, {"lines", rectangle(56, 54, 26, 5)}});
    const json louver = call(server, "form", {{"sketch", outline["id"]}, {"depth", 3.0}, {"shape", "louver"}});
    REQUIRE(louver["model"]["errors"].empty());
    // Two fit on the sheet; the third of three would hang beside it.
    const json two = call(server, "linear_pattern",
                          {{"features", {louver["feature"]["id"]}}, {"direction", {0, 0, -1}}, {"count", 2}, {"spacing", 16.0}});
    CHECK(two["model"]["errors"].empty());
    CHECK(two["model"]["solids"] == 1);
    call(server, "undo");
    const json three = call(server, "linear_pattern",
                            {{"features", {louver["feature"]["id"]}}, {"direction", {0, 0, -1}}, {"count", 3}, {"spacing", 16.0}});
    REQUIRE(three["model"]["errors"].size() == 1);
    CHECK(three["model"]["errors"][0].get<std::string>().find("does not lie wholly on the sheet") != std::string::npos);
}

TEST_CASE("sheet metal through the server: walls in an inner corner keep the right gap when the thickness changes") {
    // An L-shaped plate with a wall on each side of its inner corner.
    const json outline = {{0, 0, 100, 0}, {100, 0, 100, 40}, {100, 40, 40, 40}, {40, 40, 40, 100}, {40, 100, 0, 100}, {0, 100, 0, 0}};
    const auto build = [&](Server& server, double thickness) {
        const json sketch = call(server, "add_sketch", {{"plane", "Top"}, {"lines", outline}});
        const json plate = call(server, "base_flange", {{"sketch", sketch["id"]}, {"thickness", thickness}});
        call(server, "edge_flange", {{"a", {100, 40}}, {"b", {40, 40}}, {"height", 15.0}, {"radius", 2.0}});
        call(server, "edge_flange", {{"a", {40, 40}}, {"b", {40, 100}}, {"height", 15.0}, {"radius", 2.0}});
        return plate;
    };
    Server edited;
    const json plate = build(edited, 2.0);
    if (!plate["model"]["exactKernel"].get<bool>()) {
        return;
    }
    REQUIRE(call(edited, "get_model")["errors"].empty());
    for (const double thickness : {3.0, 1.0}) {
        call(edited, "set_param", {{"id", plate["feature"]["id"]}, {"key", "thickness"}, {"value", thickness}});
        Server fresh;
        build(fresh, thickness);
        const json now = call(edited, "get_model"), made = call(fresh, "get_model");
        CHECK(now["errors"].empty());
        CHECK(made["errors"].empty());
        CHECK(now["volume"].get<double>() == Catch::Approx(made["volume"].get<double>()).epsilon(1e-9));
    }
}

TEST_CASE("sheet metal through the server: sheet that another piece only rests against is unfolded whole from the body") {
    // The end of the hem lies against the inner face of the wall beside it.
    Server server;
    const json sketch = call(server, "add_sketch", {{"plane", "Top"}, {"lines", rectangle(0, 0, 240, 60)}});
    const json plate = call(server, "base_flange", {{"sketch", sketch["id"]}, {"thickness", 2.0}});
    if (!plate["model"]["exactKernel"].get<bool>()) {
        return;
    }
    call(server, "edge_flange", {{"a", {240, 0}}, {"b", {240, 60}}, {"height", 10.0}, {"radius", 1.0}, {"angle", 180.0}});
    call(server, "edge_flange", {{"a", {0, 0}}, {"b", {240, 0}}, {"height", 36.0}, {"radius", 1.0}, {"position", "material_outside"}});
    REQUIRE(call(server, "get_model")["errors"].empty());
    const auto perimeter = [](const std::string& path) {
        // The lines of the cutting layer, added up.
        std::ifstream file(path);
        std::vector<std::string> lines;
        for (std::string line; std::getline(file, line);) {
            while (!line.empty() && (line.back() == '\r' || line.back() == ' ')) {
                line.pop_back();
            }
            lines.push_back(line.substr(line.find_first_not_of(' ') == std::string::npos ? 0 : line.find_first_not_of(' ')));
        }
        double total = 0.0;
        for (std::size_t i = 0; i + 1 < lines.size(); ++i) {
            if (lines[i] != "LINE") {
                continue;
            }
            double x0 = 0, y0 = 0, x1 = 0, y1 = 0;
            bool cut = false;
            for (std::size_t j = i + 1; j + 1 < lines.size() && lines[j] != "0"; j += 2) {
                const std::string& value = lines[j + 1];
                if (lines[j] == "8") cut = value == "CUT";
                if (lines[j] == "10") x0 = std::stod(value);
                if (lines[j] == "20") y0 = std::stod(value);
                if (lines[j] == "11") x1 = std::stod(value);
                if (lines[j] == "21") y1 = std::stod(value);
            }
            total += cut ? std::hypot(x1 - x0, y1 - y0) : 0.0;
        }
        return total;
    };
    const std::string own = tempFile("rest_own.dxf"), body = tempFile("rest_body.dxf");
    const json drawn = call(server, "export_flat_pattern", {{"path", own}});
    const json unfolded = call(server, "export_flat_pattern", {{"path", body}, {"from_body", true}});
    REQUIRE(unfolded["fromBody"] == true);
    CHECK(unfolded["partial"] == false);
    // The same outline both ways: no bay where the hem ends against the wall.
    CHECK(perimeter(own) > 600.0);
    CHECK(perimeter(body) == Catch::Approx(perimeter(own)).margin(1e-3));
    std::filesystem::remove(own);
    std::filesystem::remove(body);
}

TEST_CASE("through the server the colour of a face goes with the face when a cut renumbers the faces") {
    Server server;
    const json sketch = call(server, "add_sketch", {{"plane", "Top"}, {"lines", rectangle(0, 0, 100, 60)}});
    const json box = call(server, "extrude", {{"sketch", sketch["id"]}, {"depth", 20.0}});
    if (!box["model"]["exactKernel"].get<bool>()) {
        return;
    }
    call(server, "set_face_color", {{"faces", {0, 1}}, {"color", "#D03030"}});
    call(server, "set_face_color", {{"faces", {2, 3}}, {"color", "#3060D0"}});
    const json before = call(server, "set_face_color", {{"faces", {4, 5}}, {"color", "#30B050"}})["faceColors"];
    const json hole = call(server, "add_sketch", {{"plane", "Top"}, {"circles", {{50, 30, 10}}}});
    call(server, "cut", {{"sketch", hole["id"]}, {"depth", 30.0}, {"through", true}});
    const json after = call(server, "get_document")["faceColors"];
    // Six faces still, two of each colour; the body now has a seventh, the wall of the hole, with none.
    REQUIRE(after.size() == 6);
    std::map<std::string, int> count;
    for (const json& one : after) {
        ++count[one["color"].get<std::string>()];
    }
    CHECK(count["#D03030"] == 2);
    CHECK(count["#3060D0"] == 2);
    CHECK(count["#30B050"] == 2);
    // The cut taken back, each colour is on the face it was given to.
    call(server, "undo");
    call(server, "undo");
    CHECK(call(server, "get_document")["faceColors"] == before);
}

TEST_CASE("drawings through the server: standard views of a part, written as PDF, DXF and SVG") {
    Server server;
    // A block 100 wide (x), 40 high (y) and 60 deep (z) with a hole down through it.
    const json sketch = call(server, "add_sketch", {{"plane", "Top"}, {"lines", {{0, 0, 100, 0}, {100, 0, 100, 60}, {100, 60, 0, 60}, {0, 60, 0, 0}}},
                                                    {"circles", {{50, 30, 10}}}});
    const json block = call(server, "extrude", {{"sketch", sketch["id"]}, {"depth", 40.0}});
    if (!block["model"]["exactKernel"].get<bool>()) {
        return;
    }
    call(server, "set_appearance", {{"material", "steel"}});
    const std::string part = tempFile("ctrl3d_drawing_part.ctrl3d");
    call(server, "save_document", {{"path", part}});
    const json drawing = call(server, "new_drawing", {{"model", part}, {"title_block", {{"title", "Blok"}, {"number", "D-1"}}}});
    REQUIRE(drawing["sheets"].size() == 1);
    const json& sheet = drawing["sheets"][0];
    CHECK(sheet["warnings"].empty());
    CHECK(sheet["scale"] == "1:1");
    REQUIRE(sheet["views"].size() == 4);
    // Front 100 x 40, from above (below it, first angle) 100 x 60, from the left (right of it) 60 x 40.
    const auto size = [&](int i) {
        const json& box = sheet["views"][i]["box"];
        return std::array<double, 2>{box[2].get<double>() - box[0].get<double>(), box[3].get<double>() - box[1].get<double>()};
    };
    CHECK(sheet["views"][0]["orientation"] == "front");
    CHECK(size(0)[0] == Catch::Approx(100.0).margin(0.01));
    CHECK(size(0)[1] == Catch::Approx(40.0).margin(0.01));
    CHECK(sheet["views"][1]["orientation"] == "top");
    CHECK(sheet["views"][1]["side"] == "below");
    CHECK(size(1)[0] == Catch::Approx(100.0).margin(0.01));
    CHECK(size(1)[1] == Catch::Approx(60.0).margin(0.01));
    CHECK(sheet["views"][2]["orientation"] == "left");
    CHECK(size(2)[0] == Catch::Approx(60.0).margin(0.01));
    CHECK(size(2)[1] == Catch::Approx(40.0).margin(0.01));
    CHECK(sheet["views"][3]["orientation"] == "isometric");
    // In line, apart, and inside the frame clear of the title block.
    const auto box = [&](int i) { return sheet["views"][i]["box"].get<std::vector<double>>(); };
    CHECK(box(1)[0] == Catch::Approx(box(0)[0]));
    CHECK(box(2)[1] == Catch::Approx(box(0)[1]));
    CHECK(box(1)[3] < box(0)[1]);
    CHECK(box(2)[0] > box(0)[2]);
    for (int i = 0; i < 4; ++i) {
        CHECK(box(i)[0] > 20.0);
        CHECK(box(i)[2] < 410.0);
        CHECK(box(i)[3] < 287.0);
        CHECK(box(i)[1] > 10.0 + 36.0);
        for (int j = 0; j < i; ++j) {
            const bool apart = box(i)[2] < box(j)[0] || box(j)[2] < box(i)[0] || box(i)[3] < box(j)[1] || box(j)[3] < box(i)[1];
            CHECK(apart);
        }
    }
    CHECK(sheet["titleBlock"]["title"] == "Blok");
    // Hidden lines: the hole shows in the front view as two dashed lines, and its axis with them.
    const std::size_t lines = sheet["lines"].get<std::size_t>();
    const json withHidden = call(server, "set_drawing_view", {{"id", sheet["views"][0]["id"]}, {"hidden_lines", true}});
    CHECK(withHidden["sheets"][0]["lines"].get<std::size_t>() == lines + 3);
    // Third angle: the view from above moves above the front view, still from above.
    const json third = call(server, "set_sheet", {{"projection", "third_angle"}});
    CHECK(third["sheets"][0]["views"][1]["side"] == "above");
    CHECK(third["sheets"][0]["views"][1]["orientation"] == "top");
    CHECK(third["sheets"][0]["views"][2]["side"] == "left");
    CHECK(third["sheets"][0]["views"][2]["orientation"] == "left");
    CHECK(call(server, "undo")["sheets"][0]["projection"] == "first_angle");
    // A welding symbol on the front view's corner, and one without a weld refused.
    {
        const json& box = sheet["views"][0]["box"];
        const json welded = call(server, "add_symbol",
                                 {{"view", sheet["views"][0]["id"]}, {"kind", "weld"}, {"paper", true},
                                  {"at", {box[2], box[3]}}, {"place", {box[2].get<double>() + 15, box[3].get<double>() + 20}},
                                  {"arrow_side", {{"kind", "fillet"}, {"size", "a4"}}}, {"other_side", {{"kind", "v"}}},
                                  {"all_around", true}, {"text", "135"}});
        bool found = false;
        for (const json& a : welded["sheets"][0]["annotations"]) {
            if (a["id"] == welded["added"]) {
                found = true;
                CHECK(a["kind"] == "weld");
                CHECK(a["text"] == "a4 fillet / v (all round) | 135");
            }
        }
        CHECK(found);
        CHECK(rpc(server, "tools/call", {{"name", "add_symbol"},
                                         {"arguments", {{"view", sheet["views"][0]["id"]}, {"kind", "weld"}, {"place", {0, 0}}}}})
                  .contains("error"));
        CHECK(rpc(server, "tools/call", {{"name", "add_symbol"},
                                         {"arguments", {{"view", sheet["views"][0]["id"]}, {"kind", "weld"}, {"place", {0, 0}},
                                                        {"arrow_side", {{"kind", "rivet"}}}}}})
                  .contains("error"));
        call(server, "undo");
    }
    // Revisions: letters by themselves, changed, taken off; a mark with the last letter.
    {
        CHECK(call(server, "add_revision", {{"description", "Released"}, {"date", "2026-12-13"}})["added"] == "A");
        const json second = call(server, "add_revision", {{"description", "Hole moved"}, {"by", "PK"}});
        CHECK(second["added"] == "B");
        CHECK(second["sheets"][0]["revisions"].size() == 2);
        CHECK(rpc(server, "tools/call", {{"name", "add_revision"}, {"arguments", {{"description", "x"}, {"letter", "A"}}}})
                  .contains("error"));
        const json changed = call(server, "set_revision", {{"letter", "B"}, {"description", "Hole ⌀20 moved"}});
        CHECK(changed["sheets"][0]["revisions"][1]["description"] == "Hole ⌀20 moved");
        const json marked = call(server, "add_symbol", {{"view", sheet["views"][0]["id"]}, {"kind", "revision_mark"}, {"paper", true},
                                                        {"place", {50, 250}}});
        bool found = false;
        for (const json& a : marked["sheets"][0]["annotations"]) {
            if (a["id"] == marked["added"]) {
                found = true;
                CHECK(a["kind"] == "revision_mark");
                CHECK(a["text"] == "B");
            }
        }
        CHECK(found);
        CHECK(call(server, "remove_revision", {{"letter", "A"}})["sheets"][0]["revisions"].size() == 1);
        call(server, "undo");
        call(server, "undo");
        call(server, "undo");
        call(server, "undo");
        CHECK(call(server, "undo")["sheets"][0]["revisions"].empty());
    }
    // The title block's layout: the standard's, a preset, one's own.
    CHECK(sheet["titleLayout"] == "ISO 7200");
    CHECK(call(server, "set_sheet", {{"title_layout", "ASME Y14.1"}})["sheets"][0]["titleLayout"] == "ASME Y14.1");
    const json own = call(server, "set_sheet",
                          {{"title_layout", {{"name", "Mine"},
                                             {"size", {100, 20}},
                                             {"cells", {{{"box", {0, 0, 100, 20}}, {"field", "title"}, {"centred", true}}}}}}});
    CHECK(own["sheets"][0]["titleLayout"] == "Mine");
    CHECK(rpc(server, "tools/call", {{"name", "set_sheet"}, {"arguments", {{"title_layout", "DIN 9"}}}}).contains("error"));
    CHECK(call(server, "set_sheet", {{"title_layout", "standard"}})["sheets"][0]["titleLayout"] == "ISO 7200");
    // Dimensions: the view from above shows the hole as a circle of radius 10 at (50, -30) in its plane.
    const int topView = sheet["views"][1]["id"].get<int>();
    const json geometry = call(server, "get_view_geometry", {{"view", topView}});
    REQUIRE(geometry["circles"].size() == 1);
    CHECK(geometry["circles"][0]["radius"].get<double>() == Catch::Approx(10.0));
    CHECK(geometry["circles"][0]["whole"].get<bool>());
    CHECK(geometry["vertices"].size() >= 4);
    const json automatic = call(server, "auto_dimension", {{"view", topView}});
    REQUIRE(automatic["added"].size() == 3);
    const json& made = automatic["sheets"][0]["annotations"];
    REQUIRE(made.size() == 3);
    CHECK(made[0]["text"] == "100");
    CHECK(made[1]["text"] == "60");
    CHECK(made[2]["text"] == "\xE2\x8C\x80" "20");
    // Again: nothing more, they are there.
    CHECK(call(server, "auto_dimension", {{"view", topView}})["added"].empty());
    const auto centre = geometry["circles"][0]["centre"];
    const json radius = call(server, "add_dimension", {{"view", topView}, {"kind", "radius"}, {"centre", centre}, {"radius", 10.0},
                                                       {"place", {0.0, 0.0}}, {"tolerance", "symmetric"}, {"upper", 0.05}});
    const int radiusId = radius["added"].get<int>();
    CHECK(radius["sheets"][0]["annotations"][3]["text"] == "R10 \xC2\xB1" "0,05");
    const json changed = call(server, "set_annotation", {{"id", radiusId}, {"kind", "diameter"}, {"tolerance", "fit"}, {"fit", "H7"}});
    CHECK(changed["sheets"][0]["annotations"][3]["text"] == "\xE2\x8C\x80" "20 H7");
    CHECK(changed["sheets"][0]["annotations"][3].contains("box"));
    const json note = call(server, "add_note", {{"view", topView}, {"text", "Break edges"}, {"at", centre}, {"place", {80.0, 10.0}}});
    CHECK(note["sheets"][0]["annotations"].size() == 5);
    // A datum and a geometric tolerance against it; form tolerances take no datums.
    const json datum = call(server, "add_symbol", {{"view", topView}, {"kind", "datum"}, {"at", {50.0, -60.0}}, {"place", {50.0, -75.0}}});
    CHECK(datum["sheets"][0]["annotations"].back()["text"] == "A");
    const json geometric = call(server, "add_symbol", {{"view", topView}, {"kind", "geometric"}, {"characteristic", "parallelism"},
                                                       {"value", 0.05}, {"datums", {"A"}}, {"at", {50.0, 0.0}}, {"place", {60.0, 15.0}}});
    CHECK(geometric["sheets"][0]["annotations"].back()["text"] == "\u2225 | 0,05 | A");
    const json formWithDatum = rpc(server, "tools/call",
                                   {{"name", "add_symbol"},
                                    {"arguments", {{"view", topView}, {"kind", "geometric"}, {"characteristic", "flatness"}, {"value", 0.02},
                                                   {"datums", {"A"}}, {"place", {0.0, 0.0}}}}});
    CHECK(formWithDatum.dump().find("form tolerance") != std::string::npos);
    const json noValue = rpc(server, "tools/call",
                             {{"name", "add_symbol"},
                              {"arguments", {{"view", topView}, {"kind", "geometric"}, {"characteristic", "position"}, {"place", {0.0, 0.0}}}}});
    CHECK(noValue.dump().find("value") != std::string::npos);
    call(server, "undo");
    call(server, "undo");
    // Ordinates for the whole view: the hole's middle and the far edges from the lower left corner.
    const json ordinates = call(server, "auto_ordinate", {{"view", topView}});
    REQUIRE(ordinates["added"].size() == 2);
    const auto& written = ordinates["sheets"][0]["annotations"];
    CHECK(written[written.size() - 2]["text"] == "0  50  100");
    CHECK(written[written.size() - 1]["text"] == "0  30  60");
    CHECK(rpc(server, "tools/call", {{"name", "auto_ordinate"}, {"arguments", {{"view", topView}}}}).dump().find("already") !=
          std::string::npos);
    call(server, "undo");
    // Ordinates along the bottom edge, and a chain and a baseline at once.
    const json ordinate = call(server, "add_dimension", {{"view", topView}, {"kind", "ordinate_horizontal"},
                                                         {"points", {{0.0, -60.0}, {50.0, -30.0}, {100.0, -60.0}}},
                                                         {"place", {50.0, -75.0}}});
    CHECK(ordinate["sheets"][0]["annotations"].back()["kind"] == "ordinate_horizontal");
    CHECK(ordinate["sheets"][0]["annotations"].back()["text"] == "0  50  100");
    const json chain = call(server, "add_dimension_set", {{"view", topView}, {"kind", "chain"},
                                                          {"points", {{0.0, 0.0}, {50.0, -30.0}, {100.0, 0.0}}},
                                                          {"place", {50.0, 10.0}}});
    CHECK(chain["added"].size() == 2);
    const json baseline = call(server, "add_dimension_set", {{"view", topView}, {"kind", "baseline"}, {"direction", "vertical"},
                                                             {"points", {{100.0, -60.0}, {50.0, -30.0}, {100.0, 0.0}}},
                                                             {"place", {115.0, -30.0}}});
    CHECK(baseline["added"].size() == 2);
    const json lonely = rpc(server, "tools/call",
                            {{"name", "add_dimension"},
                             {"arguments", {{"view", topView}, {"kind", "ordinate_vertical"}, {"points", {{0.0, 0.0}}}, {"place", {0.0, 0.0}}}}});
    CHECK(lonely.dump().find("origin") != std::string::npos);
    call(server, "undo");
    call(server, "undo");
    call(server, "undo");
    const json oneEnd = rpc(server, "tools/call",
                            {{"name", "add_dimension"},
                             {"arguments", {{"view", topView}, {"kind", "horizontal"}, {"points", {{0.0, 0.0}}}, {"place", {0.0, 0.0}}}}});
    CHECK(oneEnd.dump().find("two") != std::string::npos);
    CHECK(call(server, "remove_annotation", {{"id", note["added"]}})["sheets"][0]["annotations"].size() == 4);
    // A surface symbol, balloons numbered by themselves, and the parts list of the part: one line.
    const json surface = call(server, "add_symbol", {{"view", topView}, {"kind", "surface"}, {"text", "Ra 3,2"},
                                                     {"process", "keep"}, {"place", {0.0, 0.0}}});
    CHECK(surface["sheets"][0]["annotations"].back()["kind"] == "surface");
    CHECK(surface["sheets"][0]["annotations"].back()["text"] == "Ra 3,2");
    const json first = call(server, "add_symbol", {{"view", topView}, {"kind", "balloon"}, {"at", centre}, {"place", {120.0, 0.0}}});
    CHECK(first["sheets"][0]["annotations"].back()["text"] == "1");
    const json second = call(server, "add_symbol", {{"view", topView}, {"kind", "balloon"}, {"at", centre}, {"place", {120.0, 20.0}}});
    CHECK(second["sheets"][0]["annotations"].back()["text"] == "2");
    const json listed = call(server, "set_sheet", {{"parts_list", true}});
    REQUIRE(listed["sheets"][0]["partsList"].size() == 1);
    CHECK(listed["sheets"][0]["partsList"][0]["quantity"] == 1);
    CHECK(listed["sheets"][0]["partsList"][0]["name"] == "ctrl3d_drawing_part");
    CHECK(listed["sheets"][0]["partsList"][0]["material"].get<std::string>().size() > 0);
    // A section through the hole along the front view: what lies behind, the cut hatched.
    const int frontView = sheet["views"][0]["id"].get<int>();
    const json section = call(server, "add_section_view", {{"parent", frontView}, {"cut", {{-10.0, 20.0}, {110.0, 20.0}}},
                                                           {"position", {300.0, 230.0}}});
    const json& sectionView = section["sheets"][0]["views"].back();
    CHECK(sectionView["kind"] == "section");
    CHECK(sectionView["letter"] == "A");
    CHECK(sectionView["parent"] == frontView);
    // Looking down on the block cut halfway up: 100 wide, 60 deep, as the view from above.
    const auto sectionBox = sectionView["box"].get<std::vector<double>>();
    CHECK(sectionBox[2] - sectionBox[0] == Catch::Approx(100.0).margin(0.1));
    CHECK(sectionBox[3] - sectionBox[1] == Catch::Approx(60.0).margin(0.1));
    CHECK(section["sheets"][0]["warnings"].empty());
    // An offset section stepping through the hole, and a half section: both cut the block, the
    // half one's line turns at its axis towards the viewer.
    const json offset = call(server, "add_section_view", {{"parent", frontView},
                                                          {"cut", {{-10.0, 10.0}, {50.0, 10.0}, {50.0, 30.0}, {110.0, 30.0}}},
                                                          {"position", {300.0, 330.0}}});
    CHECK(offset["sheets"][0]["views"].back()["cut"].size() == 4);
    const auto offsetBox = offset["sheets"][0]["views"].back()["box"].get<std::vector<double>>();
    CHECK(offsetBox[2] - offsetBox[0] == Catch::Approx(100.0).margin(0.1));
    const json half = call(server, "add_section_view", {{"parent", frontView}, {"cut", {{-10.0, 20.0}, {50.0, 20.0}}},
                                                        {"half", true}, {"position", {300.0, 30.0}}});
    CHECK(half["sheets"][0]["views"].back()["half"] == true);
    CHECK(half["sheets"][0]["views"].back()["cut"].size() == 3);
    CHECK(half["sheets"][0]["warnings"].empty());
    const json aligned = call(server, "add_section_view", {{"parent", frontView},
                                                           {"cut", {{110.0, 15.0}, {50.0, 15.0}, {20.0, 40.0}}},
                                                           {"aligned", true}, {"position", {300.0, 60.0}}});
    CHECK(aligned["sheets"][0]["views"].back()["aligned"] == true);
    CHECK(aligned["sheets"][0]["warnings"].empty());
    // A part has no parts to put balloons on.
    CHECK(rpc(server, "tools/call", {{"name", "auto_balloons"}, {"arguments", {{"view", frontView}}}}).dump().find("balloon") !=
          std::string::npos);
    // Laid out anew: every view on the paper, none over another, then back as it was.
    const json arranged = call(server, "arrange_views", json::object());
    const auto& laid = arranged["sheets"][0]["views"];
    const auto paperSize = arranged["sheets"][0]["size"].get<std::vector<double>>();
    for (std::size_t i = 0; i < laid.size(); ++i) {
        const auto a = laid[i]["box"].get<std::vector<double>>();
        CHECK(a[0] >= 0.0);
        CHECK(a[1] >= 0.0);
        CHECK(a[2] <= paperSize[0]);
        CHECK(a[3] <= paperSize[1]);
        for (std::size_t j = i + 1; j < laid.size(); ++j) {
            const auto b = laid[j]["box"].get<std::vector<double>>();
            CHECK_FALSE((a[0] < b[2] && a[2] > b[0] && a[1] < b[3] && a[3] > b[1]));
        }
    }
    call(server, "undo");
    const json alignedWrong = rpc(server, "tools/call",
                                  {{"name", "add_section_view"},
                                   {"arguments", {{"parent", frontView}, {"cut", {{0.0, 0.0}, {1.0, 0.0}}}, {"aligned", true}}}});
    CHECK(alignedWrong.dump().find("three points") != std::string::npos);
    call(server, "undo");
    const json halfWrong = rpc(server, "tools/call",
                               {{"name", "add_section_view"},
                                {"arguments", {{"parent", frontView}, {"cut", {{0.0, 0.0}, {1.0, 0.0}, {1.0, 1.0}}}, {"half", true}}}});
    CHECK(halfWrong.dump().find("half") != std::string::npos);
    call(server, "undo");
    call(server, "undo");
    const json detail = call(server, "add_detail_view", {{"parent", topView}, {"centre", centre}, {"radius", 15.0},
                                                         {"scale", "5:1"}, {"position", {320.0, 100.0}}});
    const json& detailView = detail["sheets"][0]["views"].back();
    CHECK(detailView["kind"] == "detail");
    CHECK(detailView["letter"] == "B");
    const auto detailBox = detailView["box"].get<std::vector<double>>();
    CHECK(detailBox[2] - detailBox[0] == Catch::Approx(150.0).margin(0.1));
    // The view from above broken: 40 of its 100 left out, 8 mm of gap.
    const json broken = call(server, "set_drawing_view", {{"id", topView}, {"breaks", {{{"along", "x"}, {"from", 30.0}, {"to", 70.0}}}}});
    const auto brokenBox = broken["sheets"][0]["views"][1]["box"].get<std::vector<double>>();
    CHECK(brokenBox[2] - brokenBox[0] == Catch::Approx(100.0 - 40.0 + 8.0).margin(0.01));
    // A hole table of it from its lower left corner.
    const json table = call(server, "add_symbol", {{"view", topView}, {"kind", "hole_table"}, {"at", {0.0, -60.0}},
                                                   {"place", {0.0, -80.0}}});
    CHECK(table["sheets"][0]["annotations"].back()["kind"] == "hole_table");
    CHECK(table["sheets"][0]["annotations"].back().contains("box"));
    call(server, "set_drawing_view", {{"id", topView}, {"breaks", json::array()}});
    const json aux = call(server, "add_auxiliary_view", {{"parent", frontView}, {"edge", {{0.0, 0.0}, {100.0, 40.0}}},
                                                         {"position", {100.0, 250.0}}});
    CHECK(aux["sheets"][0]["views"].back()["kind"] == "auxiliary");
    CHECK(aux["sheets"][0]["views"].back()["letter"] == "C");
    // Removing the front view takes the views projected from it and their dimensions.
    const json removed = call(server, "remove_drawing_view", {{"id", sheet["views"][0]["id"]}});
    CHECK(removed["sheets"][0]["annotations"].empty());
    // ... and the section and the detail made of them.
    for (const json& view : removed["sheets"][0]["views"]) {
        CHECK(view["kind"] == "model");
    }
    call(server, "undo");
    // Written out.
    for (const char* extension : {"pdf", "dxf", "svg"}) {
        const std::string path = tempFile((std::string("ctrl3d_drawing_test.") + extension).c_str());
        const json written = call(server, "export_drawing", {{"path", path}});
        CHECK(written["warnings"].empty());
        CHECK(std::filesystem::file_size(path) > 2000);
        std::filesystem::remove(path);
    }
    // Saved and opened again.
    const std::string saved = tempFile("ctrl3d_drawing_test.ctrl3ddrw");
    call(server, "save_document", {{"path", saved}});
    call(server, "new_document");
    call(server, "open_document", {{"path", saved}});
    const json again = call(server, "get_drawing");
    // The four views, the section, the detail and the auxiliary view.
    CHECK(again["sheets"][0]["views"].size() == 7);
    CHECK(again["sheets"][0]["views"][4]["kind"] == "section");
    CHECK(again["sheets"][0]["warnings"].empty());
    // A view projected further, then removed with the one it came from.
    const json more = call(server, "add_projected_view", {{"parent", sheet["views"][2]["id"]}, {"side", "right"}});
    REQUIRE(more["sheets"][0]["views"].size() == 8);
    CHECK(more["sheets"][0]["views"][7]["orientation"] == "back");
    const json fewer = call(server, "remove_drawing_view", {{"id", sheet["views"][2]["id"]}});
    CHECK(fewer["sheets"][0]["views"].size() == 6);
    // A model that is not there is said, not drawn.
    const json missing = rpc(server, "tools/call", {{"name", "add_drawing_view"}, {"arguments", {{"model", tempFile("ctrl3d_no_such_part.ctrl3d")}}}});
    CHECK(missing["result"]["isError"].get<bool>());
    std::filesystem::remove(part);
    std::filesystem::remove(saved);
}

TEST_CASE("sheet-metal parts are nested on stock sheets and written for the machine") {
    Server server;
    const json outline = call(server, "add_sketch", {{"plane", "Top"}, {"lines", {{0, 0, 200, 0}, {200, 0, 200, 100}, {200, 100, 0, 100}, {0, 100, 0, 0}}},
                                                     {"circles", {{50, 50, 10}, {150, 50, 10}}}});
    call(server, "base_flange", {{"sketch", outline["id"]}, {"thickness", 3.0}});
    const std::string part = tempFile("ctrl3d_nest_plate.ctrl3d");
    call(server, "save_document", {{"path", part}});
    const std::string output = tempFile("ctrl3d_nest_test");
    const std::string report = tempFile("ctrl3d_nest_test.pdf");
    const json nested = call(server, "nest_parts", {{"parts", {{{"path", part}, {"quantity", 30}}}},
                                                     {"sheets", {{{"width", 1000.0}, {"height", 500.0}, {"count", 2}}}},
                                                     {"gap", 5.0}, {"margin", 10.0}, {"seconds", 0.2},
                                                     {"output", output}, {"report", report}});
    // 200 x 100 plates, 30 of them: 4 rows of 4 on 1000 x 500 with the gap and margin... at most 4 x 4 = 16 a sheet.
    REQUIRE(nested["sheets"].size() == 2);
    CHECK(nested["unplaced"].empty());
    CHECK(nested["thickness"].get<double>() == Catch::Approx(3.0));
    CHECK(nested["pierces"] == 90);
    int placed = 0;
    for (const json& sheet : nested["sheets"]) {
        placed += sheet["parts"].get<int>();
        const std::string file = sheet["file"].get<std::string>();
        REQUIRE(std::filesystem::exists(file));
        std::ifstream in(file);
        const std::string dxf((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
        CHECK(dxf.find("SHEET") != std::string::npos);
        CHECK(dxf.find("CUT") != std::string::npos);
        CHECK(dxf.find("ctrl3d_nest_plate") != std::string::npos);
        in.close();
        std::filesystem::remove(file);
    }
    CHECK(placed == 30);
    CHECK(nested["sheets"][0]["utilisation"].get<double>() > 0.5);
    CHECK(std::filesystem::file_size(report) > 1000);
    std::filesystem::remove(report);
    // The flat sheet on a drawing: 200 x 100 at 1:1.
    call(server, "new_drawing");
    const json flat = call(server, "add_flat_view", {{"model", part}, {"position", {150.0, 150.0}}});
    const json& flatView = flat["sheets"][0]["views"].back();
    CHECK(flatView["kind"] == "flat");
    const auto flatBox = flatView["box"].get<std::vector<double>>();
    CHECK(flatBox[2] - flatBox[0] == Catch::Approx(200.0).margin(0.1));
    CHECK(flatBox[3] - flatBox[1] == Catch::Approx(100.0).margin(0.1));
    // Not a sheet: said so.
    call(server, "new_document");
    const json block = call(server, "add_sketch", {{"plane", "Top"}, {"lines", {{0, 0, 10, 0}, {10, 0, 10, 10}, {10, 10, 0, 10}, {0, 10, 0, 0}}}});
    call(server, "extrude", {{"sketch", block["id"]}, {"depth", 30.0}});
    const std::string cube = tempFile("ctrl3d_nest_block.ctrl3d");
    call(server, "save_document", {{"path", cube}});
    if (block.contains("id")) {
        const json refused = rpc(server, "tools/call", {{"name", "nest_parts"}, {"arguments", {{"parts", {{{"path", cube}}}}}}});
        CHECK(refused["result"]["isError"].get<bool>());
    }
    std::filesystem::remove(part);
    std::filesystem::remove(cube);
}

TEST_CASE("balloons go on every part of an assembly's view at once") {
    Server server;
    const json sketch = call(server, "add_sketch", {{"plane", "Top"}, {"lines", {{0, 0, 60, 0}, {60, 0, 60, 40}, {60, 40, 0, 40}, {0, 40, 0, 0}}}});
    const json block = call(server, "extrude", {{"sketch", sketch["id"]}, {"depth", 20.0}});
    if (!block["model"]["exactKernel"].get<bool>()) {
        return;
    }
    const std::string plate = tempFile("ctrl3d_balloon_plate.ctrl3d");
    call(server, "save_document", {{"path", plate}});
    call(server, "toolbox_part", {{"kind", "hex_bolt"}, {"size", "M8"}, {"length", 40.0}});
    const std::string bolt = tempFile("ctrl3d_balloon_bolt.ctrl3d");
    call(server, "save_document", {{"path", bolt}});
    call(server, "new_assembly", {{"name", "Pair"}});
    call(server, "add_component", {{"path", plate}});
    call(server, "add_component", {{"path", bolt}, {"position", {30.0, 60.0, 20.0}}});
    call(server, "add_component", {{"path", bolt}, {"position", {50.0, 60.0, 20.0}}});
    const std::string assembly = tempFile("ctrl3d_balloon_pair.ctrl3dasm");
    call(server, "save_document", {{"path", assembly}});
    call(server, "new_drawing", {{"model", assembly}});
    // One balloon a parts list line (the two bolts are one line), each on its part.
    const json first = call(server, "auto_balloons", {{"view", 1}});
    REQUIRE(first["added"].size() == 2);
    std::set<std::string> numbers;
    for (const json& annotation : first["sheets"][0]["annotations"]) {
        CHECK(annotation["kind"] == "balloon");
        numbers.insert(annotation["text"].get<std::string>());
    }
    CHECK(numbers == std::set<std::string>{"1", "2"});
    // Every part has one now.
    CHECK(rpc(server, "tools/call", {{"name", "auto_balloons"}, {"arguments", {{"view", 1}}}}).dump().find("no part") !=
          std::string::npos);
}

TEST_CASE("the views' projections are worked out side by side and kept on disk while the models stay") {
    const std::string folder = tempFile("ctrl3d_projection_cache");
    std::filesystem::remove_all(folder);
    std::filesystem::create_directories(folder);
    const std::string cache = (std::filesystem::path(folder) / "cache").string();
    const std::string part = (std::filesystem::path(folder) / "plate.ctrl3d").string();
    const std::string drawingFile = (std::filesystem::path(folder) / "plate.ctrl3ddrw").string();
    const auto makePlate = [&](double width) {
        Server server;
        const json sketch = call(server, "add_sketch",
                                 {{"plane", "Front"},
                                  {"lines", json::array({json::array({0.0, 0.0, width, 0.0}), json::array({width, 0.0, width, 30.0}),
                                                         json::array({width, 30.0, 0.0, 30.0}), json::array({0.0, 30.0, 0.0, 0.0})})},
                                  {"circles", json::array({json::array({10.0, 10.0, 3.0})})}});
        call(server, "extrude", {{"sketch", sketch["id"]}, {"depth", 8.0}});
        call(server, "save_document", {{"path", part}});
        return call(server, "get_model", {})["exactKernel"].get<bool>();
    };
    if (!makePlate(40.0)) {
        std::filesystem::remove_all(folder);
        return;
    }
    {
        Server server;
        const json made = call(server, "new_drawing", {{"model", part}});
        // A section too: cuts are kept like projections.
        const int front = made["sheets"][0]["views"][0]["id"].get<int>();
        call(server, "add_section_view", {{"parent", front}, {"cut", {{-10.0, 10.0}, {50.0, 10.0}}}, {"position", {300.0, 230.0}}});
        call(server, "save_document", {{"path", drawingFile}});
    }
    ctrl3d::core::Document opened;
    std::string error;
    REQUIRE(ctrl3d::io::load(drawingFile, opened, error));
    const auto loader = [](const std::string& path, ctrl3d::core::Document& out, std::string& why) {
        return ctrl3d::io::load(path, out, why);
    };
    auto kernel = ctrl3d::geom::createKernel();
    const auto draw = [&](std::size_t& fromCache) {
        ctrl3d::geom::DrawingBuilder builder(*kernel, loader);
        builder.setProjectionCache(cache);
        const ctrl3d::geom::SheetPicture picture = builder.draw(opened.drawing(), 0);
        fromCache = builder.projectionsFromCache();
        return picture.items.size();
    };
    std::size_t first = 0, second = 0, third = 0;
    const std::size_t items = draw(first);
    CHECK(first == 0);
    CHECK(draw(second) == items);  // the same picture, from what was kept
    CHECK(second >= 5);            // the views' projections and the section's cut
    // The part changed: worked out anew.
    makePlate(60.0);
    const std::size_t changed = draw(third);
    CHECK(third == 0);
    // Without a cache, alike.
    ctrl3d::geom::DrawingBuilder plain(*kernel, loader);
    CHECK(plain.draw(opened.drawing(), 0).items.size() == changed);
    std::error_code cleanup;
    std::filesystem::remove_all(folder, cleanup);  // a file still held open on Windows: left for the temp folder
}

TEST_CASE("an assembly's other position is drawn over its view in double chain lines") {
    const std::string folder = tempFile("ctrl3d_alternate_position");
    std::filesystem::create_directories(folder);
    const auto box = [&](const std::string& name, double w, double h) {
        Server server;
        const json sketch = call(server, "add_sketch",
                                 {{"plane", "Front"},
                                  {"lines", json::array({json::array({0.0, 0.0, w, 0.0}), json::array({w, 0.0, w, h}),
                                                         json::array({w, h, 0.0, h}), json::array({0.0, h, 0.0, 0.0})})}});
        call(server, "extrude", {{"sketch", sketch["id"]}, {"depth", 10.0}});
        const std::string path = (std::filesystem::path(folder) / name).string();
        call(server, "save_document", {{"path", path}});
        return std::make_pair(path, call(server, "get_model", {})["exactKernel"].get<bool>());
    };
    const auto [base, exact] = box("base.ctrl3d", 200.0, 20.0);
    if (!exact) {
        std::filesystem::remove_all(folder);
        return;
    }
    const auto lever = box("lever.ctrl3d", 120.0, 10.0).first;
    const std::string assemblyFile = (std::filesystem::path(folder) / "arm.ctrl3dasm").string();
    {
        Server server;
        call(server, "new_assembly", {});
        call(server, "add_component", {{"path", base}});
        call(server, "add_component", {{"path", lever}, {"position", {10.0, 20.0, 0.0}}});
        const json joint = call(server, "add_joint",
                                {{"type", "Revolute"}, {"base", 1}, {"moving", 2}, {"point", {15.0, 25.0, 0.0}}, {"direction", {0.0, 0.0, 1.0}}});
        (void)joint;
        call(server, "save_pose", {{"name", "Closed"}});
        call(server, "set_joints", {{"values", json::array({{{"id", 1}, {"value", 60.0}}})}});
        call(server, "save_pose", {{"name", "Open"}});
        call(server, "set_joints", {{"values", json::array({{{"id", 1}, {"value", 0.0}}})}});
        call(server, "save_document", {{"path", assemblyFile}});
    }
    Server server;
    const json drawing = call(server, "new_drawing", {{"model", assemblyFile}, {"scale", "1:2"}});
    const int view = drawing["sheets"][0]["views"][0]["id"].get<int>();
    const auto alternateLines = [&] {
        const std::string dxf = (std::filesystem::path(folder) / "arm.dxf").string();
        call(server, "export_drawing", {{"path", dxf}});
        std::ifstream in(dxf);
        std::string line, previous;
        int count = 0;
        while (std::getline(in, line)) {
            if (!line.empty() && line.back() == '\r') line.pop_back();
            if (previous == "8" && line == "ALTERNATE") ++count;
            previous = line;
        }
        return count;
    };
    CHECK(alternateLines() == 0);
    const json set = call(server, "alternate_position", {{"view", view}, {"add", "Open"}});
    CHECK(set["poses"] == json::array({"Closed", "Open"}));
    const int shown = alternateLines();
    CHECK(shown >= 4);  // the lever's outline where Open puts it, on the view and its projected ones
    CHECK(rpc(server, "tools/call", {{"name", "alternate_position"}, {"arguments", {{"view", view}, {"add", "Nowhere"}}}}).contains("error"));
    // The view in the open pose, the closed one over it.
    call(server, "alternate_position", {{"view", view}, {"pose", "Open"}, {"alternates", json::array({"Closed"})}});
    CHECK(alternateLines() >= 4);
    const std::string file = (std::filesystem::path(folder) / "arm.ctrl3ddrw").string();
    call(server, "save_document", {{"path", file}});
    call(server, "open_document", {{"path", file}});
    const json again = call(server, "get_drawing", {});
    CHECK(again["sheets"][0]["views"][0]["pose"] == "Open");
    CHECK(again["sheets"][0]["views"][0]["alternates"] == json::array({"Closed"}));
    call(server, "alternate_position", {{"view", view}, {"pose", ""}, {"remove", "Closed"}});
    CHECK(alternateLines() == 0);
    std::error_code cleanup;
    std::filesystem::remove_all(folder, cleanup);  // a file still held open on Windows: left for the temp folder
}

TEST_CASE("dimensions lost when the model changes are found and put back") {
    const std::string folder = tempFile("ctrl3d_check_drawing");
    std::filesystem::create_directories(folder);
    const std::string part = (std::filesystem::path(folder) / "bar.ctrl3d").string();
    const std::string drawingFile = (std::filesystem::path(folder) / "bar.ctrl3ddrw").string();
    const auto makeBar = [&](double length, double hole, double radius) {
        Server server;
        const json sketch = call(server, "add_sketch",
                                 {{"plane", "Front"},
                                  {"lines", json::array({json::array({0.0, 0.0, length, 0.0}), json::array({length, 0.0, length, 20.0}),
                                                         json::array({length, 20.0, 0.0, 20.0}), json::array({0.0, 20.0, 0.0, 0.0})})},
                                  {"circles", json::array({json::array({hole, 10.0, radius})})}});
        call(server, "extrude", {{"sketch", sketch["id"]}, {"depth", 10.0}});
        call(server, "save_document", {{"path", part}});
        return call(server, "get_model", {})["exactKernel"].get<bool>();
    };
    if (!makeBar(200.0, 40.0, 5.0)) {
        std::filesystem::remove_all(folder);
        return;
    }
    {
        Server server;
        const json drawing = call(server, "new_drawing", {{"model", part}, {"scale", "1:1"}});
        const int view = drawing["sheets"][0]["views"][0]["id"].get<int>();
        call(server, "auto_dimension", {{"view", view}});
        CHECK(call(server, "check_drawing", {})["lost"].empty());
        call(server, "save_document", {{"path", drawingFile}});
    }
    makeBar(220.0, 50.0, 6.0);
    Server server;
    call(server, "open_document", {{"path", drawingFile}});
    const json lost = call(server, "check_drawing", {})["lost"];
    REQUIRE(lost.size() == 3);
    for (const json& each : lost) {
        CHECK(each["reattachable"] == true);
    }
    CHECK(lost[0]["text"] == "200");
    CHECK(lost[0]["textAfter"] == "220");
    CHECK(lost[2]["textAfter"] == "⌀12");
    const json put = call(server, "reattach_annotations", {});
    CHECK(put["reattached"].size() == 3);
    CHECK(call(server, "check_drawing", {})["lost"].empty());
    // Saved with what each point lies on; nothing left to put back.
    CHECK(rpc(server, "tools/call", {{"name", "reattach_annotations"}, {"arguments", json::object()}})["result"]["isError"] == true);
    std::error_code cleanup;
    std::filesystem::remove_all(folder, cleanup);  // a file still held open on Windows: left for the temp folder
}

TEST_CASE("a DXF laid on a sheet stands in for the title block, is moved and reloaded") {
    Server server;
    call(server, "new_drawing", {});
    // A DXF of the sheet itself, to lay on a new drawing.
    const std::string folder = tempFile("ctrl3d_underlay_mcp");
    std::filesystem::create_directories(folder);
    const std::string dxf = (std::filesystem::path(folder) / "block.dxf").string();
    call(server, "add_drawing_shape", {{"shape", "rectangle"}, {"points", {{100.0, 100.0}, {200.0, 150.0}}}});
    call(server, "export_drawing", {{"path", dxf}});
    call(server, "new_drawing", {});
    const json added = call(server, "add_underlay", {{"path", dxf}, {"title_block", true}});
    const int id = added["added"].get<int>();
    CHECK(added["paths"].get<int>() > 10);
    json drawing = call(server, "get_drawing", {});
    json laid;
    for (const json& a : drawing["sheets"][0]["annotations"]) {
        if (a["id"] == id) laid = a;
    }
    REQUIRE(laid["kind"] == "underlay");
    CHECK(laid["titleBlock"] == true);
    CHECK(laid["scale"].get<double>() < 1.0);  // made to fit the frame
    CHECK(laid["text"] == "block.dxf");
    // Moved, scaled, turned.
    call(server, "add_underlay", {{"id", id}, {"place", {10.0, 10.0}}, {"scale", 0.5}, {"rotation", 90.0}, {"colour", "#000000"}});
    drawing = call(server, "get_drawing", {});
    for (const json& a : drawing["sheets"][0]["annotations"]) {
        if (a["id"] == id) laid = a;
    }
    CHECK(laid["scale"].get<double>() == Catch::Approx(0.5));
    CHECK(laid["rotation"].get<double>() == Catch::Approx(90.0));
    CHECK(laid["size"][0].get<double>() == Catch::Approx(210.0).margin(1.0));
    // Its texts and lines are in what is exported; the sheet's own title block is not.
    const std::string svg = (std::filesystem::path(folder) / "laid.svg").string();
    call(server, "export_drawing", {{"path", svg}});
    std::string text;
    {
        std::ifstream in(svg);
        text.assign((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    }
    CHECK(text.find("Drawn by") != std::string::npos);  // from the DXF's title block
    // Saved and opened again with it.
    const std::string file = (std::filesystem::path(folder) / "laid.ctrl3ddrw").string();
    call(server, "save_document", {{"path", file}});
    call(server, "open_document", {{"path", file}});
    CHECK(call(server, "get_drawing", {})["sheets"][0]["annotations"][0]["paths"] == added["paths"]);
    call(server, "add_underlay", {{"id", id}, {"reload", true}});
    // A DWG without a converter, or a file that is not there, says why.
    const json missing = rpc(server, "tools/call", {{"name", "add_underlay"}, {"arguments", {{"path", folder + "/none.dxf"}}}});
    CHECK(missing["result"]["isError"] == true);
    CHECK(rpc(server, "tools/call", {{"name", "add_underlay"}, {"arguments", json::object()}}).contains("error"));
    std::error_code cleanup;
    std::filesystem::remove_all(folder, cleanup);  // a file still held open on Windows: left for the temp folder
}

TEST_CASE("layers colour, widen, hide and keep from print what is on them") {
    Server server;
    call(server, "new_drawing", {});
    call(server, "add_drawing_shape", {{"shape", "line"}, {"points", {{30.0, 30.0}, {120.0, 30.0}}}});
    call(server, "add_drawing_shape", {{"shape", "circle"}, {"centre", {200.0, 50.0}}, {"radius", 10.0}, {"layer", "AUX"}});
    call(server, "add_drawing_shape", {{"shape", "line"}, {"points", {{30.0, 60.0}, {120.0, 60.0}}}, {"colour", "#00aa00"}, {"line_width", 1.0}});
    call(server, "set_layer", {{"name", "SKETCH"}, {"colour", "#cc0000"}, {"width", 0.5}});
    const json layered = call(server, "set_layer", {{"name", "AUX"}, {"printed", false}});
    REQUIRE(layered["layers"].size() == 2);
    CHECK(layered["layers"][0]["colour"] == "#cc0000");
    CHECK(rpc(server, "tools/call", {{"name", "set_layer"}, {"arguments", {{"name", "X"}, {"colour", "red"}}}}).contains("error"));
    const std::string svg = tempFile("ctrl3d_layers.svg");
    call(server, "export_drawing", {{"path", svg}});
    std::string text;
    {
        std::ifstream in(svg);
        text.assign((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    }
    CHECK(text.find("stroke=\"#cc0000\"") != std::string::npos);    // the layer's colour
    CHECK(text.find("stroke-width=\"0.5\"") != std::string::npos);   // and width
    CHECK(text.find("stroke=\"#00aa00\"") != std::string::npos);    // its own over the layer's
    CHECK(text.find("stroke-width=\"1\"") != std::string::npos);
    CHECK(text.find("<circle cx=\"200\"") == std::string::npos);     // not printed
    // Hidden: gone from the sheet too.
    const std::size_t before = layered["sheets"][0]["lines"].get<std::size_t>();
    (void)before;
    call(server, "set_layer", {{"name", "SKETCH"}, {"shown", false}});
    call(server, "export_drawing", {{"path", svg}});
    {
        std::ifstream in(svg);
        text.assign((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    }
    CHECK(text.find("#cc0000") == std::string::npos);
    const std::string drawing = tempFile("ctrl3d_layers.ctrl3ddrw");
    call(server, "save_document", {{"path", drawing}});
    call(server, "open_document", {{"path", drawing}});
    const json again = call(server, "get_drawing", {});
    CHECK(again["layers"].size() == 2);
    bool own = false;
    for (const json& a : again["sheets"][0]["annotations"]) {
        own = own || (a.contains("colour") && a["colour"] == "#00aa00" && a["lineWidth"].get<double>() == Catch::Approx(1.0));
    }
    CHECK(own);
    std::filesystem::remove(svg);
    std::filesystem::remove(drawing);
}

TEST_CASE("drawing templates are saved from a drawing and new drawings start from them") {
    Server server;
    call(server, "new_drawing", {{"format", "A2"}, {"title_block", {{"company", "inovaea"}, {"title", "Old"}}}});
    call(server, "add_drawing_shape", {{"shape", "text"}, {"place", {30.0, 30.0}}, {"text", "Edges broken 0.5"}});
    const std::string templ = tempFile("ctrl3d_firm.ctrl3ddrt");
    const json saved = call(server, "save_template", {{"path", templ}});
    CHECK(saved["onSheets"] == 1);
    const json made = call(server, "new_drawing", {{"template", templ}});
    const json sheet = made["sheets"][0];
    CHECK(sheet["format"] == "A2");
    CHECK(sheet["annotations"].size() == 1);
    CHECK(sheet["titleBlock"]["company"] == "inovaea");
    CHECK_FALSE(sheet["titleBlock"].contains("title"));
    CHECK(rpc(server, "tools/call", {{"name", "new_drawing"}, {"arguments", {{"template", tempFile("ctrl3d_no_such.ctrl3ddrt")}}}})["result"]["isError"].get<bool>());
    std::filesystem::remove(templ);
}

TEST_CASE("a part's own dimensions are brought into the views that show them") {
    using namespace ctrl3d::core;
    Document part(DocumentType::Part, "Plate");
    Feature plate;
    plate.type = FeatureType::Sketch;
    plate.sketch = Sketch{};
    plate.sketch->plane = SketchPlane::Front;
    plate.sketch->lines = {{{0, 0}, {100, 0}}, {{100, 0}, {100, 60}}, {{100, 60}, {0, 60}}, {{0, 60}, {0, 0}}};
    plate.sketch->circles.push_back({{30, 30}, 10});
    SketchConstraint width;
    width.type = ConstraintType::Length;
    width.entity = 0;
    width.value = 100.0;
    width.label = {50.0, -12.0};
    plate.sketch->constraints.push_back(width);
    SketchConstraint height = width;
    height.entity = 1;
    height.value = 60.0;
    height.label = {115.0, 30.0};
    plate.sketch->constraints.push_back(height);
    SketchConstraint bore;
    bore.type = ConstraintType::Diameter;
    bore.entity = 0;
    bore.value = 20.0;
    bore.label = {50.0, 50.0};
    plate.sketch->constraints.push_back(bore);
    SketchConstraint across;
    across.type = ConstraintType::DistanceX;
    across.a = {PointKind::Origin, -1};
    across.b = {PointKind::CircleCenter, 0};
    across.value = 30.0;
    across.label = {15.0, 70.0};
    plate.sketch->constraints.push_back(across);
    SketchConstraint driven = across;
    driven.type = ConstraintType::DistanceY;
    driven.driven = true;  // shows, holds nothing: left out
    plate.sketch->constraints.push_back(driven);
    const FeatureId sketchId = part.addFeature(plate);
    Feature extrude;
    extrude.type = FeatureType::Extrude;
    extrude.sketches = {sketchId};
    extrude.params = {{"depth", 15.0}};
    part.addFeature(extrude);
    const std::string path = tempFile("ctrl3d_model_dims.ctrl3d");
    std::string error;
    REQUIRE(ctrl3d::io::save(part, path, error));

    Server server;
    call(server, "open_document", {{"path", path}});
    if (!call(server, "get_model", {})["exactKernel"].get<bool>()) {
        std::filesystem::remove(path);
        return;
    }
    const json drawing = call(server, "new_drawing", {{"model", path}, {"scale", "1:1"}});
    int front = 0, top = 0;
    for (const json& view : drawing["sheets"][0]["views"]) {
        if (view["orientation"] == "front") front = view["id"].get<int>();
        if (view["orientation"] == "top") top = view["id"].get<int>();
    }
    const json brought = call(server, "model_dimensions", {{"view", front}});
    std::map<std::string, int> kinds;
    std::set<long> values;
    for (const json& a : brought["sheets"][0]["annotations"]) {
        ++kinds[a["kind"].get<std::string>()];
        if (a.contains("value")) values.insert(std::lround(a["value"].get<double>()));
    }
    CHECK(brought["added"].size() == 4);
    CHECK(kinds["horizontal"] == 2);
    CHECK(kinds["vertical"] == 1);
    CHECK(kinds["diameter"] == 1);
    CHECK(values == std::set<long>{100, 60, 20, 30});
    // Again: all there already.
    CHECK(rpc(server, "tools/call", {{"name", "model_dimensions"}, {"arguments", {{"view", front}}}})["result"]["isError"].get<bool>());
    // From the side: the extrusion's depth.
    const json side = call(server, "model_dimensions", {{"view", top}});
    REQUIRE(side["added"].size() == 1);
    CHECK(side["sheets"][0]["annotations"].back()["value"].get<double>() == Catch::Approx(15.0));
    std::filesystem::remove(path);
}

TEST_CASE("balloons stack on one leader and parts lists open sub-assemblies up") {
    Server server;
    const json sketch = call(server, "add_sketch", {{"plane", "Top"}, {"lines", {{0, 0, 60, 0}, {60, 0, 60, 40}, {60, 40, 0, 40}, {0, 40, 0, 0}}}});
    const json block = call(server, "extrude", {{"sketch", sketch["id"]}, {"depth", 20.0}});
    if (!block["model"]["exactKernel"].get<bool>()) {
        return;
    }
    const std::string plate = tempFile("ctrl3d_stack_plate.ctrl3d");
    call(server, "save_document", {{"path", plate}});
    call(server, "toolbox_part", {{"kind", "hex_bolt"}, {"size", "M8"}, {"length", 40.0}});
    const std::string bolt = tempFile("ctrl3d_stack_bolt.ctrl3d");
    call(server, "save_document", {{"path", bolt}});
    call(server, "toolbox_part", {{"kind", "hex_nut"}, {"size", "M8"}});
    const std::string nut = tempFile("ctrl3d_stack_nut.ctrl3d");
    call(server, "save_document", {{"path", nut}});
    call(server, "new_assembly", {{"name", "Fastener"}});
    call(server, "add_component", {{"path", bolt}});
    call(server, "add_component", {{"path", nut}, {"position", {0.0, 0.0, 30.0}}});
    const std::string fastener = tempFile("ctrl3d_stack_fastener.ctrl3dasm");
    call(server, "save_document", {{"path", fastener}});
    call(server, "new_assembly", {{"name", "Clamp"}});
    call(server, "add_component", {{"path", plate}});
    call(server, "add_component", {{"path", fastener}, {"position", {15.0, 20.0, 0.0}}});
    call(server, "add_component", {{"path", fastener}, {"position", {45.0, 20.0, 0.0}}});
    const std::string clamp = tempFile("ctrl3d_stack_clamp.ctrl3dasm");
    call(server, "save_document", {{"path", clamp}});
    call(server, "new_drawing", {{"model", clamp}});
    // The top level: the plate and the fastener twice.
    json list = call(server, "set_parts_list", {{"level", "top_level"}})["sheets"][0]["partsList"];
    REQUIRE(list.size() == 2);
    CHECK(list[1]["quantity"] == 2);
    // Its parts instead: the bolt and the nut twice each, numbered anew.
    list = call(server, "set_parts_list", {{"level", "parts_only"}})["sheets"][0]["partsList"];
    REQUIRE(list.size() == 3);
    CHECK(list[1]["name"] == "ctrl3d_stack_bolt");
    CHECK(list[1]["quantity"] == 2);
    CHECK(list[2]["item"] == 3);
    CHECK(list[2]["quantity"] == 2);
    // Indented: the fastener's line, then its parts as 2.1 and 2.2, one each.
    list = call(server, "set_parts_list", {{"level", "indented"}})["sheets"][0]["partsList"];
    REQUIRE(list.size() == 4);
    CHECK(list[2]["item"] == "2.1");
    CHECK(list[3]["item"] == "2.2");
    CHECK(list[3]["quantity"] == 1);
    // A balloon with the others stacked under it.
    const json stacked = call(server, "add_symbol", {{"view", 1}, {"kind", "balloon"}, {"text", "2"}, {"stack", {"3", "4"}}, {"stack_side", "down"},
                                                     {"at", {15.0, 20.0}}, {"place", {80.0, 60.0}}});
    const json balloon = stacked["sheets"][0]["annotations"].back();
    REQUIRE(balloon["stack"].size() == 2);
    CHECK(balloon["stack"][1] == "4");
    CHECK(call(server, "add_symbol", {{"view", 1}, {"kind", "balloon"}, {"at", {45.0, 20.0}}, {"place", {100.0, 60.0}}})["sheets"][0]["annotations"]
              .back()["text"] == "5");  // past the stacked ones
    // Three circles one over the other: well over three times a balloon's height.
    const json box = balloon["box"];
    CHECK(box[3].get<double>() - box[1].get<double>() > 30.0);
    CHECK(rpc(server, "tools/call", {{"name", "set_annotation"}, {"arguments", {{"id", balloon["id"]}, {"stack_side", "sideways"}}}}).contains("error"));
    const std::string drawing = tempFile("ctrl3d_stack.ctrl3ddrw");
    call(server, "save_document", {{"path", drawing}});
    call(server, "open_document", {{"path", drawing}});
    const json again = call(server, "get_drawing", {});
    CHECK(again["sheets"][0]["partsList"].size() == 4);
    bool kept = false;
    for (const json& a : again["sheets"][0]["annotations"]) {
        kept = kept || (a.contains("stack") && a["stack"].size() == 2);
    }
    CHECK(kept);
    for (const std::string& file : {plate, bolt, nut, fastener, clamp, drawing}) {
        std::filesystem::remove(file);
    }
}

TEST_CASE("removed sections show the cut face alone and revolved ones turn it onto the parent") {
    Server server;
    const json sketch = call(server, "add_sketch", {{"plane", "Front"}, {"lines", {{0, 0, 200, 0}, {200, 0, 200, 20}, {200, 20, 0, 20}, {0, 20, 0, 0}}},
                                                    {"circles", {{40, 10, 5}}}});
    const json body = call(server, "extrude", {{"sketch", sketch["id"]}, {"depth", 10.0}});
    if (!body["model"]["exactKernel"].get<bool>()) {
        return;
    }
    const std::string part = tempFile("ctrl3d_removed_section.ctrl3d");
    call(server, "save_document", {{"path", part}});
    call(server, "new_drawing", {{"model", part}, {"scale", "1:1"}});
    const json whole = call(server, "add_section_view", {{"parent", 1}, {"cut", {{120.0, -5.0}, {120.0, 25.0}}}, {"position", {60.0, 60.0}}});
    const json removed = call(server, "add_section_view", {{"parent", 1}, {"cut", {{40.0, -5.0}, {40.0, 25.0}}}, {"profile_only", true},
                                                           {"position", {200.0, 60.0}}});
    const auto viewOf = [](const json& drawing, int id) {
        for (const json& v : drawing["sheets"][0]["views"]) {
            if (v["id"] == id) return v;
        }
        return json();
    };
    const json removedView = viewOf(removed, removed["added"].get<int>());
    CHECK(removedView["profileOnly"].get<bool>());
    const json box = removedView["box"];
    // Cut through the hole: two pieces 10 by 5, 20 high in all.
    CHECK(box[3].get<double>() - box[1].get<double>() == Catch::Approx(20.0).margin(0.01));
    CHECK(box[2].get<double>() - box[0].get<double>() == Catch::Approx(10.0).margin(0.01));
    CHECK(viewOf(removed, whole["added"].get<int>())["box"].is_array());
    // Revolved: no view of its own, the face hatched on the parent.
    const std::size_t before = removed["sheets"][0]["lines"].get<std::size_t>();
    const json revolved = call(server, "add_section_view", {{"parent", 1}, {"cut", {{160.0, -5.0}, {160.0, 25.0}}}, {"revolved", true}});
    const json shown = viewOf(revolved, revolved["added"].get<int>());
    CHECK(shown["revolved"].get<bool>());
    CHECK_FALSE(shown.contains("letter"));
    CHECK(revolved["sheets"][0]["lines"].get<std::size_t>() > before + 4);  // its outline and hatching
    CHECK(rpc(server, "tools/call", {{"name", "add_section_view"}, {"arguments", {{"parent", 1}, {"cut", {{10.0, -5.0}, {20.0, 5.0}, {10.0, 25.0}}}, {"revolved", true}}}})
              .contains("error"));
    const std::string drawing = tempFile("ctrl3d_removed_section.ctrl3ddrw");
    call(server, "save_document", {{"path", drawing}});
    call(server, "open_document", {{"path", drawing}});
    const json again = call(server, "get_drawing", {});
    CHECK(viewOf(again, revolved["added"].get<int>())["revolved"].get<bool>());
    CHECK(viewOf(again, removed["added"].get<int>())["profileOnly"].get<bool>());
    std::filesystem::remove(part);
    std::filesystem::remove(drawing);
}

TEST_CASE("shapes are drawn by hand on the sheet and on views") {
    Server server;
    const json block = call(server, "add_sketch", {{"plane", "Top"}, {"lines", {{0, 0, 100, 0}, {100, 0, 100, 10}, {100, 10, 0, 10}, {0, 10, 0, 0}}}});
    const json body = call(server, "extrude", {{"sketch", block["id"]}, {"depth", 60.0}});
    if (!body["model"]["exactKernel"].get<bool>()) {
        return;
    }
    const std::string part = tempFile("ctrl3d_sheet_sketch.ctrl3d");
    call(server, "save_document", {{"path", part}});
    call(server, "new_drawing", {{"model", part}, {"scale", "1:1"}});
    const json line = call(server, "add_drawing_shape", {{"shape", "line"}, {"points", {{30.0, 30.0}, {120.0, 30.0}}}});
    call(server, "add_drawing_shape", {{"shape", "polyline"}, {"points", {{30.0, 40.0}, {60.0, 60.0}, {90.0, 40.0}}}, {"closed", true}, {"line", "phantom"}});
    call(server, "add_drawing_shape", {{"shape", "rectangle"}, {"points", {{130.0, 25.0}, {180.0, 60.0}}}, {"line", "thin"}});
    call(server, "add_drawing_shape", {{"shape", "circle"}, {"centre", {210.0, 45.0}}, {"radius", 15.0}, {"line", "hidden"}});
    call(server, "add_drawing_shape", {{"shape", "arc"}, {"centre", {260.0, 45.0}}, {"radius", 15.0}, {"start", 0.0}, {"end", 180.0}, {"line", "centre"}});
    call(server, "add_drawing_shape", {{"shape", "text"}, {"place", {30.0, 80.0}}, {"text", "NOTE:\nBreak edges $PRP:\"Name\""}, {"framed", true}});
    const json onView = call(server, "add_drawing_shape", {{"view", 1}, {"shape", "line"}, {"points", {{0.0, 0.0}, {100.0, 60.0}}}});
    CHECK(onView["sheets"][0]["annotations"].back()["view"] == 1);
    CHECK(line["sheets"][0]["annotations"].back()["view"] == 0);
    // Wrong shapes.
    CHECK(rpc(server, "tools/call", {{"name", "add_drawing_shape"}, {"arguments", {{"shape", "circle"}, {"centre", {1.0, 1.0}}}}}).contains("error"));
    CHECK(rpc(server, "tools/call", {{"name", "add_drawing_shape"}, {"arguments", {{"shape", "blob"}}}}).contains("error"));
    // Changed by its id.
    const json changed = call(server, "add_drawing_shape", {{"id", line["added"]}, {"line", "centre"}});
    bool found = false;
    for (const json& a : changed["sheets"][0]["annotations"]) {
        if (a["id"] == line["added"]) {
            CHECK(a["line"] == "centre");
            found = true;
        }
    }
    CHECK(found);
    const std::string dxf = tempFile("ctrl3d_sheet_sketch.dxf");
    call(server, "export_drawing", {{"path", dxf}});
    std::ifstream in(dxf);
    std::string row, previous;
    int onSketch = 0, phantom = 0;
    bool named = false;
    while (std::getline(in, row)) {
        if (!row.empty() && row.back() == '\r') row.pop_back();
        if (row == "SKETCH" && previous == "8") ++onSketch;
        if (row == "PHANTOM" && previous == "6") ++phantom;
        if (row.find("Break edges ctrl3d_sheet_sketch") != std::string::npos) named = true;
        previous = row;
    }
    in.close();
    CHECK(onSketch >= 9);
    CHECK(phantom >= 1);
    CHECK(named);
    // Saved and read back, the sheet's own shapes too.
    const std::string drawing = tempFile("ctrl3d_sheet_sketch.ctrl3ddrw");
    call(server, "save_document", {{"path", drawing}});
    call(server, "open_document", {{"path", drawing}});
    CHECK(call(server, "get_drawing", {})["sheets"][0]["annotations"].size() == 7);
    std::filesystem::remove(part);
    std::filesystem::remove(dxf);
    std::filesystem::remove(drawing);
}

TEST_CASE("weld beads are drawn along a path, and welds seen cut filled") {
    Server server;
    const json block = call(server, "add_sketch", {{"plane", "Top"}, {"lines", {{0, 0, 100, 0}, {100, 0, 100, 10}, {100, 10, 0, 10}, {0, 10, 0, 0}}}});
    const json body = call(server, "extrude", {{"sketch", block["id"]}, {"depth", 60.0}});
    if (!body["model"]["exactKernel"].get<bool>()) {
        return;
    }
    const std::string part = tempFile("ctrl3d_weld_bead.ctrl3d");
    call(server, "save_document", {{"path", part}});
    call(server, "new_drawing", {{"model", part}, {"scale", "1:1"}});
    const json bead = call(server, "add_weld_bead", {{"view", 1}, {"points", {{0.0, 60.0}, {100.0, 60.0}}}, {"width", 5.0}});
    const json cut = call(server, "add_weld_bead", {{"view", 1}, {"points", {{100.0, 0.0}, {106.0, 0.0}, {100.0, 6.0}}}, {"section", true}});
    CHECK(cut["added"].get<int>() > bead["added"].get<int>());
    CHECK(cut["sheets"][0]["annotations"].back()["kind"] == "weld_bead");
    CHECK(rpc(server, "tools/call", {{"name", "add_weld_bead"}, {"arguments", {{"view", 1}, {"points", {{0.0, 0.0}, {1.0, 1.0}}}, {"section", true}}}})
              .contains("error"));
    CHECK(rpc(server, "tools/call", {{"name", "add_weld_bead"}, {"arguments", {{"view", 1}, {"points", {{0.0, 0.0}}}}}}).contains("error"));
    const std::string dxf = tempFile("ctrl3d_weld_bead.dxf");
    call(server, "export_drawing", {{"path", dxf}});
    std::ifstream in(dxf);
    std::string line, previous;
    int arcs = 0, onWelds = 0;
    while (std::getline(in, line)) {
        if (!line.empty() && line.back() == '\r') line.pop_back();
        if (line == "WELDS" && previous == "8") ++onWelds;
        if (line == "ARC" && previous == "0") ++arcs;
        previous = line;
    }
    in.close();  // Windows keeps an open file
    // A 100 mm bead 5 mm wide: a ripple every 2.25 mm, a toe line, and the filled outline.
    CHECK(onWelds >= 45);
    CHECK(arcs >= 44);
    // Saved and read back.
    const std::string drawing = tempFile("ctrl3d_weld_bead.ctrl3ddrw");
    call(server, "save_document", {{"path", drawing}});
    call(server, "open_document", {{"path", drawing}});
    const json again = call(server, "get_drawing", {});
    CHECK(again["sheets"][0]["annotations"].size() == 2);
    std::filesystem::remove(part);
    std::filesystem::remove(dxf);
    std::filesystem::remove(drawing);
}

TEST_CASE("parts lists take columns, order, edits and lines of their own, and sheets tables of their own") {
    Server server;
    const json sketch = call(server, "add_sketch", {{"plane", "Top"}, {"lines", {{0, 0, 60, 0}, {60, 0, 60, 40}, {60, 40, 0, 40}, {0, 40, 0, 0}}}});
    const json block = call(server, "extrude", {{"sketch", sketch["id"]}, {"depth", 20.0}});
    if (!block["model"]["exactKernel"].get<bool>()) {
        return;
    }
    call(server, "set_properties", {{"properties", {{"Part number", "P-100"}}}});
    const std::string plate = tempFile("ctrl3d_bom_plate.ctrl3d");
    call(server, "save_document", {{"path", plate}});
    call(server, "toolbox_part", {{"kind", "hex_bolt"}, {"size", "M8"}, {"length", 40.0}});
    const std::string bolt = tempFile("ctrl3d_bom_bolt.ctrl3d");
    call(server, "save_document", {{"path", bolt}});
    call(server, "new_assembly", {{"name", "Pair"}});
    call(server, "add_component", {{"path", plate}});
    call(server, "add_component", {{"path", bolt}, {"position", {30.0, 60.0, 20.0}}});
    const std::string assembly = tempFile("ctrl3d_bom_pair.ctrl3dasm");
    call(server, "save_document", {{"path", assembly}});
    call(server, "new_drawing", {{"model", assembly}});
    const json balloons = call(server, "auto_balloons", {{"view", 1}});
    std::map<int, std::string> before;  // balloon id -> number
    for (const json& a : balloons["sheets"][0]["annotations"]) {
        before[a["id"].get<int>()] = a["text"].get<std::string>();
    }
    // The plate first by the assembly; sorted by name falling and numbered anew, the bolt comes first.
    const json shaped = call(server, "set_parts_list", {{"columns", {"item", "quantity", "name", {{"key", "prop:Part number"}, {"caption", "Part No."}}, "note"}},
                                                         {"sort", "name"}, {"descending", true}, {"renumber", true},
                                                         {"edits", {{{"file", "ctrl3d_bom_bolt.ctrl3d"}, {"cells", {{"note", "DIN 933"}}}}}},
                                                         {"extra", {{{"name", "Loctite 243"}, {"quantity", "1"}}}}});
    const json rows = shaped["sheets"][0]["partsList"];
    REQUIRE(rows.size() == 3);
    CHECK(rows[0]["item"] == 1);
    CHECK(rows[0]["name"] == "Loctite 243");  // falling, by letters whatever their case
    CHECK(rows[1]["name"] == "ctrl3d_bom_plate");
    CHECK(rows[1]["prop:Part number"] == "P-100");
    CHECK(rows[2]["name"] == "ctrl3d_bom_bolt");
    CHECK(rows[2]["note"] == "DIN 933");
    CHECK(rows[2]["item"] == 3);
    // The balloons show the new numbers.
    for (const json& a : shaped["sheets"][0]["annotations"]) {
        const std::string was = before[a["id"].get<int>()];
        const std::string file = was == "1" ? "plate" : "bolt";
        CHECK(a["text"] == (file == "plate" ? "2" : "3"));
    }
    const json hidden = call(server, "set_parts_list", {{"edits", {{{"file", "ctrl3d_bom_bolt.ctrl3d"}, {"hidden", true}}}}});
    CHECK(hidden["sheets"][0]["partsList"].size() == 2);
    const json usual = call(server, "set_parts_list", {{"reset", true}});
    CHECK(usual["sheets"][0]["partsList"].size() == 2);
    CHECK(usual["sheets"][0]["partsList"][0].contains("material"));
    // A table of one's own.
    const json table = call(server, "add_table", {{"at", {30.0, 30.0}}, {"cells", json::array({json::array({"Pos", "Operation"}), json::array({"1", "$PRP:\"Name\""})})}, {"widths", {15.0, 40.0}}});
    const int id = table["added"].get<int>();
    REQUIRE(table["sheets"][0]["tables"].size() == 1);
    const json box = table["sheets"][0]["tables"][0]["box"];
    CHECK(box[2].get<double>() - box[0].get<double>() == Catch::Approx(55.0));
    CHECK(box[3].get<double>() - box[1].get<double>() == Catch::Approx(14.0));
    const json changed = call(server, "set_table", {{"id", id}, {"row", 2}, {"column", 1}, {"text", "Paint"}});
    CHECK(changed["sheets"][0]["tables"][0]["cells"].size() == 3);
    const std::string dxf = tempFile("ctrl3d_bom.dxf");
    call(server, "export_drawing", {{"path", dxf}});
    std::ifstream in(dxf);
    const std::string text((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    CHECK(text.find("ctrl3d_bom_pair") != std::string::npos);  // the property linked in
    CHECK(text.find("Paint") != std::string::npos);
    in.close();  // Windows keeps an open file
    const json gone = call(server, "remove_table", {{"id", id}});
    CHECK(gone["sheets"][0]["tables"].empty());
    CHECK(rpc(server, "tools/call", {{"name", "remove_table"}, {"arguments", {{"id", id}}}}).contains("error"));
    std::filesystem::remove(plate);
    std::filesystem::remove(bolt);
    std::filesystem::remove(assembly);
    std::filesystem::remove(dxf);
}

TEST_CASE("a part's properties go into drawing notes and the title block") {
    Server server;
    const json block = call(server, "add_sketch", {{"plane", "Top"}, {"lines", {{0, 0, 100, 0}, {100, 0, 100, 60}, {100, 60, 0, 60}, {0, 60, 0, 0}}}});
    const json body = call(server, "extrude", {{"sketch", block["id"]}, {"depth", 20.0}});
    const json set = call(server, "set_properties", {{"properties", {{"Description", "Base plate"}, {"Part number", "INO-1001"}, {"Finish", "Zinc"}}}});
    CHECK(set["properties"].size() == 3);
    const json removed = call(server, "set_properties", {{"properties", {{"Finish", ""}}}});
    CHECK(removed["properties"].size() == 2);
    call(server, "set_properties", {{"properties", {{"Finish", "Zinc plated"}}}});
    CHECK(call(server, "get_properties", {})["properties"]["Finish"] == "Zinc plated");
    if (!body["model"]["exactKernel"].get<bool>()) {
        return;
    }
    const std::string part = tempFile("ctrl3d_props.ctrl3d");
    call(server, "save_document", {{"path", part}});
    call(server, "new_drawing", {{"model", part}});
    CHECK(rpc(server, "tools/call", {{"name", "set_properties"}, {"arguments", {{"properties", {{"A", "b"}}}}}})["result"]["isError"].get<bool>());
    const json linked = call(server, "get_properties", {});
    CHECK(linked["views"][0]["properties"]["Size"] == "100 \xC3\x97 60 \xC3\x97 20");
    CHECK(linked["views"][0]["properties"]["Name"] == "ctrl3d_props");
    call(server, "add_note", {{"view", 1}, {"text", "FINISH: $PRP:\"finish\""}, {"place", {60.0, 60.0}}, {"paper", true}});
    const std::string dxf = tempFile("ctrl3d_props.dxf");
    call(server, "export_drawing", {{"path", dxf}});
    std::ifstream in(dxf);
    const std::string text((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    CHECK(text.find("FINISH: Zinc plated") != std::string::npos);
    CHECK(text.find("$PRP") == std::string::npos);
    CHECK(text.find("Base plate") != std::string::npos);  // the title, from Description
    CHECK(text.find("INO-1001") != std::string::npos);    // the drawing number, from Part number
    in.close();  // Windows keeps an open file
    std::filesystem::remove(part);
    std::filesystem::remove(dxf);
}

TEST_CASE("fit tolerances with ISO 286 deviations and the fit table through the server") {
    Server server;
    const json block = call(server, "add_sketch", {{"plane", "Top"}, {"lines", {{0, 0, 100, 0}, {100, 0, 100, 60}, {100, 60, 0, 60}, {0, 60, 0, 0}}},
                                                   {"circles", {{30, 30, 10}}}});
    const json body = call(server, "extrude", {{"sketch", block["id"]}, {"depth", 20.0}});
    if (!body["model"]["exactKernel"].get<bool>()) {
        return;
    }
    const std::string part = tempFile("ctrl3d_fit.ctrl3d");
    call(server, "save_document", {{"path", part}});
    const json drawing = call(server, "new_drawing", {{"model", part}, {"scale", "1:1"}});
    int top = 0;
    for (const json& view : drawing["sheets"][0]["views"]) {
        if (view["orientation"] == "top") {
            top = view["id"].get<int>();
        }
    }
    const json geometry = call(server, "get_view_geometry", {{"view", top}});
    REQUIRE_FALSE(geometry["circles"].empty());
    const json circle = geometry["circles"][0];
    const json hole = call(server, "add_dimension", {{"view", top}, {"kind", "diameter"}, {"centre", circle["centre"]},
                                                     {"radius", circle["radius"]}, {"place", {60.0, 80.0}}, {"tolerance", "fit"},
                                                     {"fit", "H7"}, {"fit_display", "code_and_deviations"}});
    const json written = hole["sheets"][0]["annotations"].back();
    CHECK(written["fitDisplay"] == "code_and_deviations");
    REQUIRE(written.contains("deviations"));
    CHECK(written["deviations"][0].get<double>() == Catch::Approx(0.021));  // ⌀20 H7
    CHECK(written["deviations"][1].get<double>() == Catch::Approx(0.0));
    CHECK(rpc(server, "tools/call", {{"name", "add_dimension"}, {"arguments", {{"view", top}, {"kind", "horizontal"},
                                                                               {"points", {{0, 0}, {100, 0}}}, {"place", {50, -10}},
                                                                               {"tolerance", "fit"}, {"fit", "X9q"}}}})
              .contains("error"));
    const std::size_t lines = hole["sheets"][0]["lines"].get<std::size_t>();
    const json table = call(server, "set_sheet", {{"fit_table", true}});
    CHECK(table["sheets"][0]["fitTable"].get<bool>());
    CHECK(table["sheets"][0]["lines"].get<std::size_t>() == lines);  // the table is not part of a view
    const std::string dxf = tempFile("ctrl3d_fit.dxf");
    call(server, "export_drawing", {{"path", dxf}});
    std::ifstream in(dxf);
    const std::string text((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    CHECK(text.find("Upper dev.") != std::string::npos);
    CHECK(text.find("+0,021") != std::string::npos);
    in.close();  // Windows keeps an open file
    std::filesystem::remove(part);
    std::filesystem::remove(dxf);
}

TEST_CASE("an assembly's view is exploded in the drawing only, with trails and balloons on the moved parts") {
    Server server;
    const json sketch = call(server, "add_sketch", {{"plane", "Top"}, {"lines", {{0, 0, 60, 0}, {60, 0, 60, 40}, {60, 40, 0, 40}, {0, 40, 0, 0}}}});
    const json block = call(server, "extrude", {{"sketch", sketch["id"]}, {"depth", 20.0}});
    if (!block["model"]["exactKernel"].get<bool>()) {
        return;
    }
    const std::string plate = tempFile("ctrl3d_explode_plate.ctrl3d");
    call(server, "save_document", {{"path", plate}});
    call(server, "toolbox_part", {{"kind", "hex_bolt"}, {"size", "M8"}, {"length", 40.0}});
    const std::string bolt = tempFile("ctrl3d_explode_bolt.ctrl3d");
    call(server, "save_document", {{"path", bolt}});
    call(server, "new_assembly", {{"name", "Pair"}});
    call(server, "add_component", {{"path", plate}});
    call(server, "add_component", {{"path", bolt}, {"position", {30.0, 20.0, -20.0}}});  // through the plate's middle
    const std::string assembly = tempFile("ctrl3d_explode_pair.ctrl3dasm");
    call(server, "save_document", {{"path", assembly}});
    const json drawing = call(server, "new_drawing", {{"model", assembly}, {"scale", "1:1"}});
    const json before = drawing["sheets"][0]["views"][0];
    const auto height = [](const json& view) { return view["box"][3].get<double>() - view["box"][1].get<double>(); };
    // Spread apart: the bolt leaves the plate, the view grows, a trail is drawn.
    const json spread = call(server, "explode_view", {{"view", before["id"]}, {"auto", true}});
    const json after = spread["sheets"][0]["views"][0];
    CHECK(after["exploded"].get<std::size_t>() == 1);
    CHECK(height(after) > height(before) + 10.0);
    const std::size_t withTrail = spread["sheets"][0]["lines"].get<std::size_t>();
    const json plain = call(server, "explode_view", {{"view", before["id"]}, {"lines", false}});
    CHECK(plain["sheets"][0]["lines"].get<std::size_t>() < withTrail);
    // The balloons follow the parts where they are drawn.
    const json balloons = call(server, "auto_balloons", {{"view", before["id"]}});
    CHECK(balloons["added"].size() == 2);
    // A move of a part by hand, then all back.
    const json moved = call(server, "explode_view", {{"view", before["id"]}, {"steps", {{{"component", 2}, {"offset", {0.0, 100.0, 0.0}}}}}});
    CHECK(height(moved["sheets"][0]["views"][0]) > height(after));
    const json collapsed = call(server, "explode_view", {{"view", before["id"]}, {"collapse", true}});
    CHECK(collapsed["sheets"][0]["views"][0]["exploded"].get<std::size_t>() == 0);
    CHECK(height(collapsed["sheets"][0]["views"][0]) == Catch::Approx(height(before)));
    std::filesystem::remove(plate);
    std::filesystem::remove(bolt);
    std::filesystem::remove(assembly);
}

TEST_CASE("drawings get centre lines on the axes of holes and shafts seen from the side, not on fillets") {
    const auto lengthOf = [](const json& line) {
        return std::hypot(line[2].get<double>() - line[0].get<double>(), line[3].get<double>() - line[1].get<double>());
    };
    {
        // A stepped shaft standing up: one axis from end to end in the front view, none from above.
        Server server;
        const json sketch = call(server, "add_sketch", {{"plane", "Front"},
                                                        {"lines", {{0, 0, 20, 0}, {20, 0, 20, 30}, {20, 30, 10, 30},
                                                                   {10, 30, 10, 60}, {10, 60, 0, 60}, {0, 60, 0, 0}}}});
        const json shaft = call(server, "revolve", {{"sketch", sketch["id"]}});
        if (!shaft["model"]["exactKernel"].get<bool>()) {
            return;
        }
        const std::string part = tempFile("ctrl3d_centre_shaft.ctrl3d");
        call(server, "save_document", {{"path", part}});
        const json drawing = call(server, "new_drawing", {{"model", part}, {"scale", "1:1"}});
        const json& views = drawing["sheets"][0]["views"];
        REQUIRE(views[0]["orientation"] == "front");
        REQUIRE(views[0]["centreLines"].size() == 1);
        const json& axis = views[0]["centreLines"][0];
        CHECK(axis[0].get<double>() == Catch::Approx(axis[2].get<double>()).margin(1e-6));  // upright
        CHECK(lengthOf(axis) == Catch::Approx(60.0 + 2 * 2.5).margin(1e-6));
        CHECK(views[1]["centreLines"].empty());
        const json off = call(server, "set_drawing_view", {{"id", views[0]["id"]}, {"centre_lines", false}});
        CHECK(off["sheets"][0]["views"][0]["centreLines"].empty());
    }
    {
        // A hole down through a block shows its axis only where it is drawn: with hidden lines.
        Server server;
        const json sketch = call(server, "add_sketch", {{"plane", "Top"},
                                                        {"lines", {{0, 0, 100, 0}, {100, 0, 100, 60}, {100, 60, 0, 60}, {0, 60, 0, 0}}},
                                                        {"circles", {{50, 30, 10}}}});
        call(server, "extrude", {{"sketch", sketch["id"]}, {"depth", 40.0}});
        const std::string part = tempFile("ctrl3d_centre_block.ctrl3d");
        call(server, "save_document", {{"path", part}});
        const json drawing = call(server, "new_drawing", {{"model", part}, {"scale", "1:1"}});
        const json& front = drawing["sheets"][0]["views"][0];
        CHECK(front["centreLines"].empty());
        const json hidden = call(server, "set_drawing_view", {{"id", front["id"]}, {"hidden_lines", true}});
        REQUIRE(hidden["sheets"][0]["views"][0]["centreLines"].size() == 1);
        CHECK(lengthOf(hidden["sheets"][0]["views"][0]["centreLines"][0]) == Catch::Approx(40.0 + 2 * 2.5).margin(1e-6));
    }
    {
        // Rounded edges are no holes.
        Server server;
        const json sketch = call(server, "add_sketch", {{"plane", "Top"},
                                                        {"lines", {{0, 0, 80, 0}, {80, 0, 80, 50}, {80, 50, 0, 50}, {0, 50, 0, 0}}}});
        call(server, "extrude", {{"sketch", sketch["id"]}, {"depth", 30.0}});
        call(server, "fillet", {{"radius", 5.0}});
        const std::string part = tempFile("ctrl3d_centre_fillet.ctrl3d");
        call(server, "save_document", {{"path", part}});
        const json drawing = call(server, "new_drawing", {{"model", part}});
        for (const json& view : drawing["sheets"][0]["views"]) {
            CHECK(view["centreLines"].empty());
        }
    }
}

TEST_CASE("hole callouts through the server: tapped, counterbored, countersunk, blind and through holes") {
    Server server;
    const json block = call(server, "add_sketch", {{"plane", "Top"}, {"lines", {{0, 0, 160, 0}, {160, 0, 160, 80}, {160, 80, 0, 80}, {0, 80, 0, 0}}}});
    const json body = call(server, "extrude", {{"sketch", block["id"]}, {"depth", 30.0}});
    if (!body["model"]["exactKernel"].get<bool>()) {
        return;
    }
    const auto holes = [&](const json& circles, json options) {
        const json sketch = call(server, "add_sketch", {{"plane", "Top"}, {"offset", 30.0}, {"circles", circles}});
        options["sketch"] = sketch["id"];
        call(server, "hole", options);
    };
    holes({{20, 20, 1}, {20, 60, 1}}, {{"diameter", 10.0}, {"pitch", 1.5}, {"depth", 20.0}});
    holes({{85, 20, 1}, {85, 60, 1}}, {{"diameter", 9.0}, {"through", true}, {"kind", "counterbore"}, {"head_diameter", 15.0}, {"head_depth", 9.0}});
    holes({{120, 40, 1}}, {{"diameter", 6.6}, {"through", true}, {"kind", "countersink"}, {"head_diameter", 13.0}});
    holes({{145, 40, 1}}, {{"diameter", 8.0}, {"depth", 12.0}});
    const std::string part = tempFile("ctrl3d_callouts.ctrl3d");
    call(server, "save_document", {{"path", part}});
    const json drawing = call(server, "new_drawing", {{"model", part}, {"scale", "1:1"}});
    int top = 0;
    for (const json& view : drawing["sheets"][0]["views"]) {
        if (view["orientation"] == "top") top = view["id"].get<int>();
    }
    REQUIRE(top != 0);
    const auto callout = [&](double x, double y) {
        return call(server, "add_hole_callout", {{"view", top}, {"at", {x + 1.0, y}}, {"place", {x + 20.0, y + 50.0}}})["text"].get<std::string>();
    };
    const std::string tapped = callout(20, 20);
    CHECK(tapped.rfind("2\xC3\x97 M10 \xE2\x86\xA7", 0) == 0);
    CHECK(tapped.find("\n\xE2\x8C\x80") != std::string::npos);
    CHECK(callout(85, 60) == "2\xC3\x97 \xE2\x8C\x80" "9\n\xE2\x8C\xB4\xE2\x8C\x80" "15 \xE2\x86\xA7" "9");
    CHECK(callout(120, 40) == "\xE2\x8C\x80" "6,6\n\xE2\x8C\xB5\xE2\x8C\x80" "13 \xC3\x97 90\xC2\xB0");
    CHECK(callout(145, 40) == "\xE2\x8C\x80" "8 \xE2\x86\xA7" "12");
    CHECK(rpc(server, "tools/call", {{"name", "add_hole_callout"}, {"arguments", {{"view", top}, {"at", {70, 40}}, {"place", {0, 0}}}}})
              ["result"]["isError"].get<bool>());
}

TEST_CASE("chamfer dimensions through the server") {
    Server server;
    const json sketch = call(server, "add_sketch", {{"plane", "Front"},
                                                    {"lines", {{0, 0, 20, 0}, {20, 0, 20, 58}, {20, 58, 18, 60}, {18, 60, 0, 60}, {0, 60, 0, 0}}}});
    const json shaft = call(server, "revolve", {{"sketch", sketch["id"]}});
    if (!shaft["model"]["exactKernel"].get<bool>()) {
        return;
    }
    const std::string part = tempFile("ctrl3d_chamfer.ctrl3d");
    call(server, "save_document", {{"path", part}});
    const json drawing = call(server, "new_drawing", {{"model", part}});
    const int front = drawing["sheets"][0]["views"][0]["id"].get<int>();
    const json added = call(server, "add_dimension", {{"view", front}, {"kind", "chamfer"},
                                                      {"points", {{20, 58}, {18, 60}, {20, 0}, {20, 58}}}, {"place", {40, 75}}});
    bool found = false;
    for (const json& a : added["sheets"][0]["annotations"]) {
        if (a["id"] == added["added"]) {
            found = true;
            CHECK(a["kind"] == "chamfer");
            CHECK(a["text"] == "2 \xC3\x97 45\xC2\xB0");
        }
    }
    CHECK(found);
    CHECK(rpc(server, "tools/call", {{"name", "add_dimension"},
                                     {"arguments", {{"view", front}, {"kind", "chamfer"}, {"points", {{20, 0}, {20, 58}, {20, 0}, {20, 30}}},
                                                    {"place", {40, 75}}}}})
              .contains("error"));
}

TEST_CASE("broken-out sections through the server") {
    Server server;
    const json block = call(server, "add_sketch", {{"plane", "Top"}, {"lines", {{0, 0, 100, 0}, {100, 0, 100, 60}, {100, 60, 0, 60}, {0, 60, 0, 0}}},
                                                   {"circles", {{50, 30, 8}}}});
    const json body = call(server, "extrude", {{"sketch", block["id"]}, {"depth", 20.0}});
    if (!body["model"]["exactKernel"].get<bool>()) {
        return;
    }
    const std::string part = tempFile("ctrl3d_broken_out.ctrl3d");
    call(server, "save_document", {{"path", part}});
    const json drawing = call(server, "new_drawing", {{"model", part}, {"scale", "1:1"}});
    const json& front = drawing["sheets"][0]["views"][0];
    REQUIRE(front["orientation"] == "front");
    const std::size_t lines = drawing["sheets"][0]["lines"].get<std::size_t>();
    // Cut open round the hole down past its middle: its walls show, the cut is hatched.
    const json cut = call(server, "add_broken_out", {{"view", front["id"]}, {"outline", {{20, -5}, {80, -5}, {80, 25}, {20, 25}}},
                                                     {"depth", 35.0}});
    CHECK(cut["added"] == 1);
    CHECK(cut["sheets"][0]["views"][0]["brokenOuts"] == 1);
    CHECK(cut["sheets"][0]["lines"].get<std::size_t>() > lines + 10);
    CHECK(cut["sheets"][0]["warnings"].empty());
    CHECK(rpc(server, "tools/call", {{"name", "add_broken_out"}, {"arguments", {{"view", front["id"]}, {"outline", {{0, 0}, {1, 1}}}, {"depth", 5.0}}}})
              .contains("error"));
    const json removed = call(server, "remove_broken_out", {{"view", front["id"]}});
    CHECK(removed["sheets"][0]["views"][0]["brokenOuts"] == 0);
    CHECK(removed["sheets"][0]["lines"].get<std::size_t>() == lines);
}

TEST_CASE("threads are drawn where broken-out and aligned sections open them") {
    const auto threadLines = [](Server& server, const char* name) {
        const std::string path = tempFile(name);
        call(server, "export_drawing", {{"path", path}});
        std::ifstream in(path);
        std::string line;
        std::size_t count = 0;
        while (std::getline(in, line)) {
            if (!line.empty() && line.back() == '\r') line.pop_back();
            count += line == "THREAD" ? 1 : 0;
        }
        return count;
    };
    {
        Server server;
        const json block = call(server, "add_sketch", {{"plane", "Top"}, {"lines", {{0, 0, 100, 0}, {100, 0, 100, 60}, {100, 60, 0, 60}, {0, 60, 0, 0}}}});
        const json body = call(server, "extrude", {{"sketch", block["id"]}, {"depth", 30.0}});
        if (!body["model"]["exactKernel"].get<bool>()) {
            return;
        }
        const json holes = call(server, "add_sketch", {{"plane", "Top"}, {"offset", 30.0}, {"circles", {{50, 30, 1}}}});
        call(server, "hole", {{"sketch", holes["id"]}, {"diameter", 10.0}, {"pitch", 1.5}, {"depth", 20.0}});
        const std::string part = tempFile("ctrl3d_thread_open.ctrl3d");
        call(server, "save_document", {{"path", part}});
        const json drawing = call(server, "new_drawing", {{"model", part}, {"scale", "1:1"}});
        const json& front = drawing["sheets"][0]["views"][0];
        const std::size_t before = threadLines(server, "ctrl3d_thread_before.dxf");
        // Down past the hole's axis (30 from the front): its thread lines and its end show.
        call(server, "add_broken_out", {{"view", front["id"]}, {"outline", {{30, -5}, {70, -5}, {70, 35}, {30, 35}}}, {"depth", 32.0}});
        CHECK(threadLines(server, "ctrl3d_thread_after.dxf") == before + 3);
        // Not as deep as the hole: nothing opened.
        call(server, "undo");
        call(server, "add_broken_out", {{"view", front["id"]}, {"outline", {{30, -5}, {70, -5}, {70, 35}, {30, 35}}}, {"depth", 10.0}});
        CHECK(threadLines(server, "ctrl3d_thread_shallow.dxf") == before);
    }
    {
        // A flange with three tapped holes, cut through two of them by an aligned section.
        Server server;
        const json disc = call(server, "add_sketch", {{"plane", "Top"}, {"circles", {{0, 0, 60}}}});
        call(server, "extrude", {{"sketch", disc["id"]}, {"depth", 15.0}});
        const json holes = call(server, "add_sketch", {{"plane", "Top"}, {"offset", 15.0},
                                                       {"circles", {{45, 0, 1}, {-22.5, 38.971, 1}, {-22.5, -38.971, 1}}}});
        call(server, "hole", {{"sketch", holes["id"]}, {"diameter", 8.0}, {"pitch", 1.25}, {"depth", 12.0}});
        const std::string part = tempFile("ctrl3d_thread_aligned.ctrl3d");
        call(server, "save_document", {{"path", part}});
        const json drawing = call(server, "new_drawing", {{"model", part}, {"scale", "1:1"}});
        int top = 0;
        for (const json& view : drawing["sheets"][0]["views"]) {
            if (view["orientation"] == "top") top = view["id"].get<int>();
        }
        const std::size_t before = threadLines(server, "ctrl3d_aligned_before.dxf");
        call(server, "add_section_view", {{"parent", top}, {"cut", {{60, 0}, {0, 0}, {-30, 51.96}}}, {"aligned", true}});
        CHECK(threadLines(server, "ctrl3d_aligned_after.dxf") == before + 6);
    }
}

TEST_CASE("section hatching by material and a view's own, through the server") {
    const auto hatchLines = [](Server& server, const char* name) {
        const std::string path = tempFile(name);
        call(server, "export_drawing", {{"path", path}});
        std::ifstream in(path);
        std::string line, previous;
        std::size_t count = 0;
        while (std::getline(in, line)) {
            if (!line.empty() && line.back() == '\r') line.pop_back();
            count += line == "HATCH" && previous == "8" ? 1 : 0;
            previous = line;
        }
        return count;
    };
    Server server;
    const json block = call(server, "add_sketch", {{"plane", "Top"}, {"lines", {{0, 0, 100, 0}, {100, 0, 100, 60}, {100, 60, 0, 60}, {0, 60, 0, 0}}}});
    const json body = call(server, "extrude", {{"sketch", block["id"]}, {"depth", 20.0}});
    if (!body["model"]["exactKernel"].get<bool>()) {
        return;
    }
    call(server, "set_appearance", {{"material", "pom"}});
    const std::string part = tempFile("ctrl3d_hatch.ctrl3d");
    call(server, "save_document", {{"path", part}});
    const json drawing = call(server, "new_drawing", {{"model", part}, {"scale", "1:1"}});
    int top = 0;
    for (const json& view : drawing["sheets"][0]["views"]) {
        if (view["orientation"] == "top") top = view["id"].get<int>();
    }
    const json section = call(server, "add_section_view", {{"parent", top}, {"cut", {{-10, 30}, {110, 30}}}});
    const int id = section["added"].get<int>();
    const std::size_t general = hatchLines(server, "ctrl3d_hatch_general.dxf");
    CHECK(general > 10);
    // Plastic: crossed, wider apart: more lines all the same.
    CHECK(call(server, "set_sheet", {{"hatch_by_material", true}})["sheets"][0]["hatchByMaterial"].get<bool>());
    const std::size_t plastic = hatchLines(server, "ctrl3d_hatch_plastic.dxf");
    CHECK(plastic > general);
    // The view's own: general, twice as far apart.
    call(server, "set_hatch", {{"view", id}, {"pattern", "general"}, {"spacing", 5.0}});
    const std::size_t sparse = hatchLines(server, "ctrl3d_hatch_sparse.dxf");
    CHECK(sparse < general);
    CHECK(sparse > 0);
    CHECK(rpc(server, "tools/call", {{"name", "set_hatch"}, {"arguments", {{"view", id}, {"pattern", "brick"}}}}).contains("error"));
    call(server, "set_hatch", {{"view", id}, {"reset", true}});
    CHECK(hatchLines(server, "ctrl3d_hatch_reset.dxf") == plastic);
}

TEST_CASE("centre lines by hand, centre marks taken away and brought back, through the server") {
    const auto centreItems = [](Server& server, const char* name) {
        const std::string path = tempFile(name);
        call(server, "export_drawing", {{"path", path}});
        std::ifstream in(path);
        std::string line, previous;
        std::size_t count = 0;
        while (std::getline(in, line)) {
            if (!line.empty() && line.back() == '\r') line.pop_back();
            count += line == "CENTER" && previous == "8" ? 1 : 0;
            previous = line;
        }
        return count;
    };
    Server server;
    const json block = call(server, "add_sketch", {{"plane", "Top"}, {"lines", {{0, 0, 100, 0}, {100, 0, 100, 60}, {100, 60, 0, 60}, {0, 60, 0, 0}}},
                                                   {"circles", {{25, 30, 5}, {75, 30, 5}}}});
    const json body = call(server, "extrude", {{"sketch", block["id"]}, {"depth", 20.0}});
    if (!body["model"]["exactKernel"].get<bool>()) {
        return;
    }
    const std::string part = tempFile("ctrl3d_centres.ctrl3d");
    call(server, "save_document", {{"path", part}});
    const json drawing = call(server, "new_drawing", {{"model", part}, {"scale", "1:1"}});
    int top = 0;
    for (const json& view : drawing["sheets"][0]["views"]) {
        if (view["orientation"] == "top") top = view["id"].get<int>();
    }
    REQUIRE(top != 0);
    const std::size_t before = centreItems(server, "ctrl3d_centres_0.dxf");
    // Between the two holes: one more line.
    const json added = call(server, "add_centre_line", {{"view", top}, {"points", {{25, 30}, {75, 30}}}});
    CHECK(added["added"].get<int>() > 0);
    CHECK(centreItems(server, "ctrl3d_centres_1.dxf") == before + 1);
    CHECK(rpc(server, "tools/call", {{"name", "add_centre_line"}, {"arguments", {{"view", top}, {"points", {{0, 0}, {1, 1}, {2, 2}}}}}})
              .contains("error"));
    // The mark of the first hole away (its two lines), then back.
    const json hidden = call(server, "hide_centre", {{"view", top}, {"at", {26, 31}}});
    int hiddenCount = 0;
    for (const json& view : hidden["sheets"][0]["views"]) {
        if (view["id"] == top) hiddenCount = view["hiddenCentres"].get<int>();
    }
    CHECK(hiddenCount == 1);
    CHECK(centreItems(server, "ctrl3d_centres_2.dxf") == before + 1 - 2);
    call(server, "show_centres", {{"view", top}});
    CHECK(centreItems(server, "ctrl3d_centres_3.dxf") == before + 1);
}

TEST_CASE("cropped views through the server") {
    Server server;
    const json block = call(server, "add_sketch", {{"plane", "Top"}, {"lines", {{0, 0, 100, 0}, {100, 0, 100, 60}, {100, 60, 0, 60}, {0, 60, 0, 0}}},
                                                   {"circles", {{25, 30, 5}, {75, 30, 5}}}});
    const json body = call(server, "extrude", {{"sketch", block["id"]}, {"depth", 20.0}});
    if (!body["model"]["exactKernel"].get<bool>()) {
        return;
    }
    const std::string part = tempFile("ctrl3d_crop.ctrl3d");
    call(server, "save_document", {{"path", part}});
    const json drawing = call(server, "new_drawing", {{"model", part}, {"scale", "1:1"}});
    int top = 0;
    std::size_t index = 0;
    for (std::size_t i = 0; i < drawing["sheets"][0]["views"].size(); ++i) {
        if (drawing["sheets"][0]["views"][i]["orientation"] == "top") {
            top = drawing["sheets"][0]["views"][i]["id"].get<int>();
            index = i;
        }
    }
    const json whole = drawing["sheets"][0]["views"][index]["box"];
    const std::size_t lines = drawing["sheets"][0]["lines"].get<std::size_t>();
    // The left half: the right hole and its mark go, the view stays where it was.
    const json cropped = call(server, "crop_view", {{"view", top}, {"outline", {{-5, -5}, {50, -5}, {50, 65}, {-5, 65}}}});
    CHECK(cropped["sheets"][0]["views"][index]["cropped"].get<bool>());
    CHECK(cropped["sheets"][0]["lines"].get<std::size_t>() < lines);
    CHECK(cropped["sheets"][0]["views"][index]["box"] == whole);
    CHECK(rpc(server, "tools/call", {{"name", "crop_view"}, {"arguments", {{"view", top}, {"outline", {{0, 0}, {1, 1}}}}}}).contains("error"));
    const json back = call(server, "crop_view", {{"view", top}, {"remove", true}});
    CHECK_FALSE(back["sheets"][0]["views"][index]["cropped"].get<bool>());
    CHECK(back["sheets"][0]["lines"].get<std::size_t>() == lines);
}

TEST_CASE("piping parts are listed field by field and made as bodies") {
    Server server;
    const json kinds = call(server, "piping_list", {});
    CHECK(kinds["kinds"][0]["kind"] == "pipe");
    const json fields = call(server, "piping_list", {{"kind", "pipe"}, {"choice", {{"standard", "asme-b36.10"}, {"size", "NPS 4"}}}});
    CHECK(fields["designation"] == "Pipe ASME B36.10M - NPS 4 Sch 40 - 1000");
    CHECK(fields["fields"][2]["options"].size() == 6);  // Sch 30 to XXS
    CHECK(rpc(server, "tools/call", {{"name", "piping_part"}, {"arguments", {{"kind", "pump"}}}}).contains("error"));
    const json made = call(server, "piping_part",
                           {{"kind", "pipe"}, {"choice", {{"standard", "en10220"}, {"size", "DN100"}, {"end1", "plain"}, {"end2", "plain"}, {"length", 500}}}});
    CHECK(made["document"]["name"] == "Pipe EN 10220 - 114.3 x 3.6 - 500");
    if (!made["model"]["exactKernel"].get<bool>()) {
        return;
    }
    const double volume = 3.14159265358979 / 4.0 * (114.3 * 114.3 - 107.1 * 107.1) * 500.0;
    CHECK(made["model"]["volume"].get<double>() == Catch::Approx(volume).epsilon(1e-3));
    // Bevelled ends take a little off; a threaded pipe is threaded at both ends.
    const json bevelled = call(server, "piping_part",
                               {{"kind", "pipe"}, {"choice", {{"standard", "en10220"}, {"size", "DN100"}, {"length", 500}}}});
    CHECK(bevelled["model"]["volume"].get<double>() < volume);
    const json threaded = call(server, "piping_part",
                               {{"kind", "pipe"}, {"choice", {{"standard", "en10255"}, {"size", "DN25"}, {"end1", "threaded"}, {"end2", "threaded"}}}});
    CHECK(threaded["model"]["errors"].empty());
    int threads = 0;
    for (const json& feature : threaded["document"]["features"]) {
        threads += feature["type"] == "Thread" ? 1 : 0;
    }
    CHECK(threads == 2);
    // Fittings are bodies of the right size: a 90 degree elbow is a quarter of a torus.
    const json elbow = call(server, "piping_part", {{"kind", "elbow"}, {"choice", {{"size", "DN100"}, {"ends", "plain"}}}});
    const double ring = 3.14159265358979 / 4.0 * (114.3 * 114.3 - 107.1 * 107.1);
    CHECK(elbow["model"]["volume"].get<double>() == Catch::Approx(ring * 152.4 * 3.14159265358979 / 2.0).epsilon(1e-3));
    for (const char* kind : {"tee", "reducer", "cap", "stub_end"}) {
        const json made = call(server, "piping_part", {{"kind", kind}, {"choice", {{"size", "DN100"}}}});
        CHECK(made["model"]["errors"].empty());
        CHECK(made["model"]["volume"].get<double>() > 1000.0);
    }
    const json eccentric = call(server, "piping_part", {{"kind", "reducer"}, {"choice", {{"size", "DN100"}, {"small", "DN50"}, {"type", "eccentric"}}}});
    CHECK(eccentric["model"]["errors"].empty());
    const json listed = call(server, "piping_list", {{"kind", "tee"}, {"choice", {{"size", "DN150"}, {"branch", "DN100"}}}});
    CHECK(listed["ports"].size() == 3);
}

TEST_CASE("flanges, gaskets and stud bolts are made as bodies") {
    Server server;
    const json list = call(server, "piping_list", {{"kind", "flange"}, {"choice", {{"standard", "asme-b16.5"}}}});
    CHECK(list["designation"] == "Flange ASME B16.5 WN RF NPS 2 Class 150 Sch 40");
    // A plate flange with a flat face: a ring with its holes.
    const json plate = call(server, "piping_part", {{"kind", "flange"}, {"choice", {{"type", "01"}, {"facing", "A"}}}});
    CHECK(plate["document"]["name"] == "Flange EN 1092-1/01/A/DN50/PN16");
    if (!plate["model"]["exactKernel"].get<bool>()) {
        return;
    }
    const double pi = 3.14159265358979;
    const double ring = pi / 4.0 * (165.0 * 165.0 - 61.5 * 61.5) * 20.0 - 4.0 * pi / 4.0 * 18.0 * 18.0 * 20.0;
    CHECK(plate["model"]["volume"].get<double>() == Catch::Approx(ring).epsilon(1e-3));
    // The raised face: the plate thinner by f1 with a ring of d1 on it.
    const json raised = call(server, "piping_part", {{"kind", "flange"}, {"choice", {{"type", "01"}}}});
    const double withFace = pi / 4.0 * (165.0 * 165.0 - 61.5 * 61.5) * 17.0 - 4.0 * pi / 4.0 * 18.0 * 18.0 * 17.0 +
                            pi / 4.0 * (102.0 * 102.0 - 61.5 * 61.5) * 3.0;
    CHECK(raised["model"]["volume"].get<double>() == Catch::Approx(withFace).epsilon(1e-3));
    // Every type, the ring joint groove and the generator make one body.
    for (const json& choice : {json{{"type", "11"}}, json{{"type", "02"}}, json{{"type", "05"}}, json{{"type", "12"}},
                               json{{"type", "13"}}, json{{"standard", "asme-b16.5"}, {"type", "sw"}, {"size", "NPS 1"}},
                               json{{"standard", "asme-b16.5"}, {"type", "lj"}},
                               json{{"standard", "asme-b16.5"}, {"rating", "Class 600"}, {"facing", "rtj"}},
                               json{{"standard", "custom"}, {"type", "so"}}}) {
        const json made = call(server, "piping_part", {{"kind", "flange"}, {"choice", choice}});
        CHECK(made["model"]["errors"].empty());
        CHECK(made["model"]["volume"].get<double>() > 0.0);
    }
    const json rf = call(server, "piping_part", {{"kind", "flange"}, {"choice", {{"standard", "asme-b16.5"}, {"rating", "Class 600"}}}});
    const json rtj = call(server, "piping_part", {{"kind", "flange"}, {"choice", {{"standard", "asme-b16.5"}, {"rating", "Class 600"}, {"facing", "rtj"}}}});
    CHECK(std::fabs(rtj["model"]["volume"].get<double>() - rf["model"]["volume"].get<double>()) > 100.0);  // another face, a groove
    const json gasket = call(server, "piping_part", {{"kind", "gasket"}});
    CHECK(gasket["model"]["volume"].get<double>() == Catch::Approx(pi / 4.0 * (107.0 * 107.0 - 61.0 * 61.0) * 2.0).epsilon(1e-3));
    const json studs = call(server, "piping_part", {{"kind", "studs"}});
    CHECK(studs["model"]["errors"].empty());
    // A tongue adds its ring, a groove takes one out.
    const json b1 = call(server, "piping_part", {{"kind", "flange"}, {"choice", {{"size", "DN100"}, {"rating", "PN40"}}}});
    const json tongue = call(server, "piping_part", {{"kind", "flange"}, {"choice", {{"size", "DN100"}, {"rating", "PN40"}, {"facing", "C"}}}});
    const json groove = call(server, "piping_part", {{"kind", "flange"}, {"choice", {{"size", "DN100"}, {"rating", "PN40"}, {"facing", "D"}}}});
    CHECK(tongue["model"]["volume"].get<double>() - b1["model"]["volume"].get<double>() ==
          Catch::Approx(pi / 4.0 * (149.0 * 149.0 - 129.0 * 129.0) * 5.0).epsilon(1e-3));
    CHECK(b1["model"]["volume"].get<double>() - groove["model"]["volume"].get<double>() ==
          Catch::Approx(pi / 4.0 * (150.0 * 150.0 - 128.0 * 128.0) * 4.5).epsilon(1e-3));
    // A spiral wound gasket: the winding and its centering ring.
    const json spiral = call(server, "piping_part", {{"kind", "gasket"}, {"choice", {{"standard", "asme-b16.20-sw"}}}});
    CHECK(spiral["model"]["volume"].get<double>() ==
          Catch::Approx(pi / 4.0 * ((85.9 * 85.9 - 69.9 * 69.9) * 4.45 + (104.9 * 104.9 - 85.9 * 85.9) * 3.0)).epsilon(1e-3));
}

TEST_CASE("a pipe route is laid in an assembly, kept, listed and taken out") {
    Server server;
    const std::filesystem::path folder = std::filesystem::temp_directory_path() / "ctrl3d_route_test";
    std::filesystem::remove_all(folder);
    call(server, "new_assembly", {{"name", "Plant"}});
    const json fields = call(server, "route_fields", {{"choice", {{"size", "NPS 4"}, {"standard", "asme-b16.9"}}}});
    CHECK(fields["fields"].size() >= 8);
    const json runs = json::array({{{"points", {{0, 0, 0}, {1500, 0, 0}, {1500, 0, 1200}}}, {"start", "flange"}, {"end", "cap"}}});
    const json planned = call(server, "pipe_route", {{"runs", runs}, {"plan_only", true}});
    CHECK(planned["problems"].empty());
    CHECK(call(server, "get_model", {})["components"] == 0);
    const json laid = call(server, "pipe_route", {{"name", "Steam"}, {"runs", runs}, {"folder", folder.string()}});
    CHECK(laid["pieces"].size() == 5);  // flange, pipe, elbow, pipe, cap
    CHECK(laid["weldCount"] == 4);
    CHECK(laid["partsSaved"] == 5);
    const json routes = call(server, "pipe_routes", {});
    REQUIRE(routes["routes"].size() == 1);
    CHECK(routes["routes"][0]["name"] == "Steam");
    CHECK(routes["routes"][0]["runs"][0]["end"] == "cap");
    // Laid again it replaces itself.
    call(server, "pipe_route", {{"name", "Steam"}, {"runs", runs}, {"folder", folder.string()}, {"spec", {{"size", "DN80"}}}});
    CHECK(call(server, "get_document", {})["components"].size() == 5);
    call(server, "remove_route", {{"name", "Steam"}});
    CHECK(call(server, "get_document", {})["components"].empty());
    CHECK(call(server, "pipe_routes", {})["routes"].empty());
    call(server, "undo", {});
    CHECK(call(server, "get_document", {})["components"].size() == 5);
    // Its isometric, from the route kept in the assembly.
    const std::string drawing = (folder / "steam.ctrl3ddrw").string();
    const json iso = call(server, "route_isometric", {{"name", "Steam"}, {"path", drawing}, {"open", true}});
    CHECK(iso["welds"] == 4);
    CHECK(std::filesystem::exists(drawing));
    CHECK(call(server, "get_document", {})["type"] == "Drawing");
    std::error_code cleanup;
    std::filesystem::remove_all(folder, cleanup);  // a file still held open on Windows: left for the temp folder
}

TEST_CASE("a pipe rack under routes carries their shoes, and they come off it with it") {
    Server server;
    const std::filesystem::path folder = std::filesystem::temp_directory_path() / "ctrl3d_rack_test";
    std::filesystem::remove_all(folder);
    call(server, "new_assembly", {{"name", "Plant"}});
    for (const auto& [name, z, size] : {std::tuple{"L-1", 0.0, "DN150"}, std::tuple{"L-2", 600.0, "DN80"}}) {
        const json runs = json::array({{{"points", {{0, 4000, z}, {12000, 4000, z}}}, {"start", "flange"}, {"end", "flange"}}});
        call(server, "pipe_route", {{"name", name}, {"runs", runs}, {"folder", folder.string()}, {"spec", {{"size", size}, {"supports", "shoe"}}}});
    }
    const json rack = call(server, "pipe_rack", {{"name", "PR-1"}, {"under_routes", true}, {"folder", folder.string()}});
    CHECK(rack["relaid"].size() == 2);
    CHECK(rack["spec"]["bay"] == "3700");  // the DN80's span
    // Its top 100 mm under the DN150; the DN80's shoes fill the higher gap.
    CHECK(rack["spec"]["height"] == "3816");
    const auto shoes = [&](const std::string& start) {
        int n = 0;
        const json document = call(server, "get_document", {});  // kept: a temporary's member would dangle
        for (const auto& c : document["components"]) {
            if (c["name"].get<std::string>().rfind(start, 0) == 0) ++n;
        }
        return n;
    };
    // 13 m in 4 bays: frames at -500, 2750, 6000, 9250, 12500; the pipes cross the middle three.
    CHECK(shoes("L-1: Pipe shoe 168.3 - H100") == 3);
    CHECK(shoes("L-2: Pipe shoe 88.9 - H140") == 3);
    CHECK(call(server, "route_check", {{"name", "L-2"}})["warnings"].empty());
    CHECK(call(server, "pipe_racks", {})["racks"].size() == 1);
    // Taken out, the routes stand on their own supports again.
    const json removed = call(server, "remove_rack", {{"name", "PR-1"}});
    CHECK(removed["relaid"].size() == 2);
    CHECK(shoes("L-2: Pipe shoe 88.9 - H140") == 0);
    CHECK(shoes("L-2: Pipe shoe 88.9 - H100") > 0);
    CHECK(shoes("PR-1:") == 0);
    call(server, "undo", {});
    CHECK(shoes("PR-1:") > 0);
}

TEST_CASE("the P&ID finds the pump and the tank the line runs between") {
    Server server;
    const std::filesystem::path folder = std::filesystem::temp_directory_path() / "ctrl3d_pid_equipment";
    std::filesystem::remove_all(folder);
    std::filesystem::create_directories(folder);
    const auto block = [&](const std::string& name, const std::string& file, double w, double h, double d) {
        call(server, "new_document", {{"name", name}});
        const json sketch = call(server, "add_sketch", {{"plane", "Top"}, {"lines", {{0, 0, w, 0}, {w, 0, w, d}, {w, d, 0, d}, {0, d, 0, 0}}}});
        call(server, "extrude", {{"sketch", sketch["id"]}, {"depth", h}});
        call(server, "save_document", {{"path", (folder / file).string()}});
    };
    block("Pump P-1", "pump.ctrl3d", 400, 300, 300);
    block("Tank T-1", "tank.ctrl3d", 1000, 2000, 1000);
    call(server, "new_assembly", {{"name", "Plant"}});
    call(server, "add_component", {{"path", (folder / "pump.ctrl3d").string()}, {"name", "Pump P-1"}, {"position", {-400, -150, 150}}});
    call(server, "add_component", {{"path", (folder / "tank.ctrl3d").string()}, {"name", "Tank T-1"}, {"position", {5000, -1000, 500}}});
    const json runs = json::array({{{"points", {{0, 0, 0}, {5000, 0, 0}}}, {"start", "flange"}, {"end", "flange"}}});
    call(server, "pipe_route", {{"name", "L-101"}, {"runs", runs}, {"folder", folder.string()}});
    const json pid = call(server, "route_pid", {{"path", (folder / "pid.ctrl3ddrw").string()}});
    if (!call(server, "get_model", {})["exactKernel"].get<bool>()) return;  // no meshes to find them by
    REQUIRE(pid["equipment"].size() == 2);
    for (const auto& e : pid["equipment"]) {
        if (e["atStart"].get<bool>()) {
            CHECK(e["name"] == "Pump P-1");
            CHECK(e["kind"] == "pump");
        } else {
            CHECK(e["name"] == "Tank T-1");
            CHECK(e["kind"] == "vessel");
        }
    }
}

TEST_CASE("a route starts and ends on the equipment's nozzles: its face, its axis, its size") {
    Server server;
    const std::filesystem::path folder = std::filesystem::temp_directory_path() / "ctrl3d_nozzles";
    std::filesystem::remove_all(folder);
    std::filesystem::create_directories(folder);
    call(server, "piping_part", {{"kind", "equipment"}, {"choice", {{"type", "pump"}, {"size", "80-200"}}}});
    call(server, "save_document", {{"path", (folder / "pump.ctrl3d").string()}});
    call(server, "piping_part", {{"kind", "equipment"}, {"choice", {{"type", "vessel"}, {"inlet", "DN80"}}}});
    call(server, "save_document", {{"path", (folder / "vessel.ctrl3d").string()}});
    call(server, "new_assembly", {{"name", "Plant"}});
    call(server, "add_component", {{"path", (folder / "pump.ctrl3d").string()}, {"name", "P-101"}, {"position", {0, 300, 0}}});
    call(server, "add_component", {{"path", (folder / "vessel.ctrl3d").string()}, {"name", "V-101"}, {"position", {3000, 0, 0}}});
    const json nozzles = call(server, "nozzles", {});
    REQUIRE(nozzles["nozzles"].size() == 4);  // the pump's suction and discharge, the vessel's inlet and outlet
    const json discharge = nozzles["nozzles"][1];
    CHECK(discharge["ref"] == "P-101/N2 discharge");
    CHECK(discharge["size"] == "DN80");  // EN 733 80-200: DN100 suction, DN80 discharge
    CHECK(discharge["point"][1].get<double>() == Catch::Approx(300 + 250));  // h2 over the shaft
    CHECK(discharge["direction"][1].get<double>() == Catch::Approx(1.0));
    const json runs = json::array({{{"start_nozzle", "P-101/N2"}, {"end_nozzle", "V-101/N1"}, {"points", {{0, 3700, 0}}}}});
    const json laid = call(server, "pipe_route", {{"name", "L-1"}, {"runs", runs}, {"folder", folder.string()}});
    CHECK(laid["problems"].empty());
    const json kept = call(server, "pipe_routes", {})["routes"][0]["runs"][0];
    CHECK(kept["start"] == "nozzle");
    CHECK(kept["end"] == "nozzle");
    CHECK(kept["points"].size() == 4);  // the discharge's face, up, over, down onto the inlet's face
    int flanges = 0, gaskets = 0, studs = 0;
    for (const auto& b : laid["bill"]) {
        const std::string name = b["name"];
        if (name.rfind("Flange EN 1092-1/11/B1/DN80", 0) == 0) flanges += b["count"].get<int>();
        if (name.rfind("Gasket", 0) == 0) gaskets += b["count"].get<int>();
        if (name.rfind("Stud bolt M16", 0) == 0) studs += b["count"].get<int>();
    }
    CHECK(flanges == 2);
    CHECK(gaskets == 2);
    CHECK(studs == 16);  // DN80 PN16: 8 holes on each nozzle
    // A run of another size cannot end on it.
    const json wrong = json::array({{{"start_nozzle", "P-101/N1"}, {"size", "DN80"}, {"points", {{-1000, 300, 0}}}}});
    const json refused = rpc(server, "tools/call", {{"name", "pipe_route"}, {"arguments", {{"name", "L-2"}, {"runs", wrong}, {"folder", folder.string()}}}});
    CHECK(refused.dump().find("is DN100, the run DN80") != std::string::npos);
    std::error_code cleanup;
    std::filesystem::remove_all(folder, cleanup);  // a file still held open on Windows: left for the temp folder
}

TEST_CASE("a run between two nozzles finds its own way over a wall") {
    Server server;
    const std::filesystem::path folder = std::filesystem::temp_directory_path() / "ctrl3d_auto_route";
    std::filesystem::remove_all(folder);
    std::filesystem::create_directories(folder);
    call(server, "piping_part", {{"kind", "equipment"}, {"choice", {{"type", "pump"}, {"size", "80-200"}}}});
    call(server, "save_document", {{"path", (folder / "pump.ctrl3d").string()}});
    call(server, "piping_part", {{"kind", "equipment"}, {"choice", {{"type", "vessel"}, {"inlet", "DN80"}}}});
    call(server, "save_document", {{"path", (folder / "vessel.ctrl3d").string()}});
    call(server, "new_document", {{"name", "Wall"}});
    const json sketch = call(server, "add_sketch", {{"plane", "Top"}, {"lines", {{0, -4500, 300, -4500}, {300, -4500, 300, 4500}, {300, 4500, 0, 4500}, {0, 4500, 0, -4500}}}});
    call(server, "extrude", {{"sketch", sketch["id"]}, {"depth", 5000}});
    call(server, "save_document", {{"path", (folder / "wall.ctrl3d").string()}});
    call(server, "new_assembly", {{"name", "Plant"}});
    call(server, "add_component", {{"path", (folder / "pump.ctrl3d").string()}, {"name", "P-101"}, {"position", {0, 300, 0}}});
    call(server, "add_component", {{"path", (folder / "vessel.ctrl3d").string()}, {"name", "V-101"}, {"position", {6000, 0, 0}}});
    call(server, "add_component", {{"path", (folder / "wall.ctrl3d").string()}, {"name", "Wall"}, {"position", {3000, 0, 0}}});
    const json found = call(server, "auto_route", {{"from_nozzle", "P-101/N2"}, {"to_nozzle", "V-101/N1"}});
    const json points = found["points"];
    REQUIRE(points.size() >= 4);
    CHECK(points[0][1].get<double>() == Catch::Approx(550.0));    // the discharge's face
    CHECK(points.back()[0].get<double>() == Catch::Approx(6000.0));  // the vessel's inlet
    for (std::size_t i = 1; i < points.size(); ++i) {
        int moved = 0;
        for (int k = 0; k < 3; ++k) moved += std::fabs(points[i][k].get<double>() - points[i - 1][k].get<double>()) > 1e-6;
        CHECK(moved == 1);
    }
    if (call(server, "get_model", {})["exactKernel"].get<bool>()) {
        double top = 0.0;
        for (const auto& p : points) top = std::max(top, p[1].get<double>());
        CHECK(top > 5000.0);  // over the wall, not through it
    }
    const json runs = json::array({{{"start_nozzle", "P-101/N2"}, {"end_nozzle", "V-101/N1"}, {"auto", true}}});
    const json laid = call(server, "pipe_route", {{"name", "L-1"}, {"runs", runs}, {"folder", folder.string()}});
    CHECK(laid["problems"].empty());
    const json kept = call(server, "pipe_routes", {})["routes"][0]["runs"][0];
    CHECK(kept["start"] == "nozzle");
    CHECK(kept["end"] == "nozzle");
    CHECK(kept["points"].size() == points.size());
    std::error_code cleanup;
    std::filesystem::remove_all(folder, cleanup);  // a file still held open on Windows: left for the temp folder
}

TEST_CASE("the P&ID's additions are kept in the assembly and undone") {
    Server server;
    const std::filesystem::path folder = std::filesystem::temp_directory_path() / "ctrl3d_pid_edits";
    std::filesystem::remove_all(folder);
    std::filesystem::create_directories(folder);
    call(server, "new_assembly", {{"name", "Plant"}});
    const json runs = json::array({{{"points", {{0, 0, 0}, {5000, 0, 0}}}, {"start", "flange"}, {"end", "flange"}}});
    call(server, "pipe_route", {{"name", "L-101"}, {"runs", runs}, {"folder", folder.string()}});
    const json edits = {{"instruments", {{{"tag", "FT-101"}, {"route", "L-101"}, {"at", 0.3}},
                                         {{"tag", "FIC-101"}, {"route", "L-101"}, {"at", 0.5}, {"location", "dcs"}, {"online", false}}}},
                        {"control_valves", {{{"tag", "FV-101"}, {"route", "L-101"}, {"at", 0.7}}}},
                        {"signals", {{{"from", "FT-101"}, {"to", "FIC-101"}}, {{"from", "FIC-101"}, {"to", "FV-101"}, {"kind", "pneumatic"}}}}};
    const json made = call(server, "route_pid", {{"path", (folder / "pid.ctrl3ddrw").string()}, {"edits", edits}});
    CHECK(made["edits"]["instruments"].size() == 2);
    const json kept = call(server, "pid_edits", {});
    CHECK(kept["instruments"][1]["function"] == "Flow indicating controller");
    CHECK(kept["control_valves"][0]["fail"] == "FC");
    CHECK(kept["signals"].size() == 2);
    // Made again without edits, they are still there; undone, gone.
    CHECK(call(server, "route_pid", {{"path", (folder / "pid.ctrl3ddrw").string()}})["edits"]["signals"].size() == 2);
    call(server, "undo", {});
    CHECK(call(server, "pid_edits", {})["instruments"].empty());
    const json wrong = rpc(server, "tools/call", {{"name", "route_pid"}, {"arguments", {{"path", (folder / "x.ctrl3ddrw").string()},
                                                                                        {"edits", {{"control_valves", {{{"tag", "FV-1"}, {"route", "L-9"}}}}}}}}});
    CHECK(wrong.dump().find("no route 'L-9'") != std::string::npos);
    // The whole plant on one sheet: an instrument on a piece of equipment, an on/off valve.
    const json plant = {{"instruments", {{{"tag", "LT-101"}, {"equipment", "T-101 Tank"}}}},
                        {"control_valves", {{{"tag", "XV-101"}, {"route", "L-101"}, {"at", 0.2}, {"onoff", true}}}},
                        {"equipment", {{{"name", "T-101 Tank"}, {"bottom", "cone"}, {"insulated", true}, {"agitators", 3}}}}};
    const json drawn = call(server, "route_pid", {{"path", (folder / "plant.ctrl3ddrw").string()}, {"layout", "plant"}, {"edits", plant}});
    CHECK(drawn["sheets"] == 2);
    CHECK(drawn["edits"]["instruments"][0]["equipment"] == "T-101 Tank");
    CHECK(drawn["edits"]["control_valves"][0]["onoff"] == true);
    CHECK(drawn["edits"]["equipment"][0]["bottom"] == "cone");
    CHECK(drawn["edits"]["equipment"][0]["insulated"] == true);
    CHECK(drawn["edits"]["equipment"][0]["agitators"] == 3);
    const json badHead = rpc(server, "tools/call", {{"name", "route_pid"}, {"arguments", {{"path", (folder / "x.ctrl3ddrw").string()},
                                                    {"edits", {{"equipment", {{{"name", "T"}, {"top", "round"}}}}}}}}});
    CHECK(badHead.dump().find("dished, cone or flat") != std::string::npos);
    const json badLayout = rpc(server, "tools/call", {{"name", "route_pid"}, {"arguments", {{"path", (folder / "x.ctrl3ddrw").string()}, {"layout", "tree"}}}});
    CHECK(badLayout.dump().find("lines or plant") != std::string::npos);
    std::error_code cleanup;
    std::filesystem::remove_all(folder, cleanup);  // a file still held open on Windows: left for the temp folder
}

TEST_CASE("route_check gives the support loads and the basic stress check") {
    Server server;
    const std::filesystem::path folder = std::filesystem::temp_directory_path() / "ctrl3d_stress";
    std::filesystem::remove_all(folder);
    call(server, "new_assembly", {{"name", "Plant"}});
    const json runs = json::array({{{"points", {{0, 0, 0}, {0, 8000, 0}, {10000, 8000, 0}}}, {"start", "flange"}, {"end", "flange"}}});
    call(server, "pipe_route", {{"name", "S-1"}, {"runs", runs}, {"folder", folder.string()},
                                {"spec", {{"size", "DN150"}, {"supports", "clamp"}, {"temperature", "200"}}}});
    const json check = call(server, "route_check", {{"name", "S-1"}});
    REQUIRE_FALSE(check["supports"].empty());
    CHECK(check["supports"][0]["mark"] == "start");
    bool spring = false;
    for (const auto& s : check["supports"]) spring = spring || s.contains("spring");
    CHECK(spring);  // near the top of the 8 m riser over the fixed start it rises over 5 mm
    REQUIRE_FALSE(check["stress"].empty());
    bool sustained = false, expansion = false;
    for (const auto& s : check["stress"]) {
        sustained = sustained || s["kind"] == "sustained";
        expansion = expansion || s["kind"] == "expansion";
        CHECK(s["allowed"].get<double>() > 0.0);
    }
    CHECK(sustained);
    CHECK(expansion);
    std::error_code cleanup;
    std::filesystem::remove_all(folder, cleanup);  // a file still held open on Windows: left for the temp folder
}

TEST_CASE("nozzle_loads checks the pump's nozzles against API 610") {
    Server server;
    const std::filesystem::path folder = std::filesystem::temp_directory_path() / "ctrl3d_nozzle_loads";
    std::filesystem::remove_all(folder);
    std::filesystem::create_directories(folder);
    call(server, "piping_part", {{"kind", "equipment"}, {"choice", {{"type", "pump"}, {"size", "80-200"}}}});
    call(server, "save_document", {{"path", (folder / "pump.ctrl3d").string()}});
    call(server, "piping_part", {{"kind", "equipment"}, {"choice", {{"type", "vessel"}, {"inlet", "DN80"}}}});
    call(server, "save_document", {{"path", (folder / "vessel.ctrl3d").string()}});
    call(server, "new_assembly", {{"name", "Plant"}});
    call(server, "add_component", {{"path", (folder / "pump.ctrl3d").string()}, {"name", "P-101"}, {"position", {0, 300, 0}}});
    call(server, "add_component", {{"path", (folder / "vessel.ctrl3d").string()}, {"name", "V-101"}, {"position", {6000, 0, 0}}});
    const json runs = json::array({{{"start_nozzle", "P-101/N2"}, {"end_nozzle", "V-101/N1"}, {"points", {{0, 3700, 0}}}}});
    call(server, "pipe_route", {{"name", "L-1"}, {"runs", runs}, {"folder", folder.string()}, {"spec", {{"temperature", "150"}}}});
    const json loads = call(server, "nozzle_loads", {});
    REQUIRE(loads["nozzles"].size() == 2);
    const json pump = loads["nozzles"][0];
    CHECK(pump["ref"] == "P-101/N2 discharge");
    REQUIRE(pump.contains("api610"));
    CHECK(pump["api610"]["position"] == "top");
    CHECK(pump["local_force"][2].get<double>() < 0.0);  // the weight, down its Z
    CHECK(pump["api610"]["ratio"].get<double>() > 0.0);
    CHECK_FALSE(loads["nozzles"][1].contains("api610"));  // a vessel's: for its maker
    const double ratio = pump["api610"]["ratio"].get<double>();
    CHECK(call(server, "nozzle_loads", {{"factor", 2.0}})["nozzles"][0]["api610"]["ratio"].get<double>() == Catch::Approx(ratio / 2.0).margin(0.002));
    std::error_code cleanup;
    std::filesystem::remove_all(folder, cleanup);  // a file still held open on Windows: left for the temp folder
}

TEST_CASE("route_test gives the route's hydrostatic test") {
    Server server;
    const std::filesystem::path folder = std::filesystem::temp_directory_path() / "ctrl3d_route_test";
    std::filesystem::remove_all(folder);
    call(server, "new_assembly", {{"name", "Plant"}});
    const json runs = json::array({{{"points", {{0, 2000, 0}, {0, 0, 0}, {4000, 0, 0}, {4000, 2000, 0}}}, {"start", "flange"}, {"end", "flange"}}});
    call(server, "pipe_route", {{"name", "T-1"}, {"runs", runs}, {"folder", folder.string()},
                                {"spec", {{"size", "DN50"}, {"designPressure", "16"}, {"ventsDrains", "valve"}, {"medium", "gas"}}}});
    const json test = call(server, "route_test", {{"name", "T-1"}});
    CHECK(test["test"].get<double>() == Catch::Approx(22.9));  // 1.43 x 16
    CHECK(test["drains"] == 1);
    CHECK(test["volume"].get<double>() > 0.0);
    bool blinds = false;
    for (const auto& line : test["lines"]) blinds = blinds || line.get<std::string>().find("blind off") != std::string::npos;
    CHECK(blinds);
    CHECK(rpc(server, "tools/call", {{"name", "route_test"}, {"arguments", {{"name", "X"}}}}).dump().find("No route 'X'") != std::string::npos);
    std::error_code cleanup;
    std::filesystem::remove_all(folder, cleanup);  // a file still held open on Windows: left for the temp folder
}

TEST_CASE("route_weld_log and route_mto write the fabrication lists") {
    Server server;
    const std::filesystem::path folder = std::filesystem::temp_directory_path() / "ctrl3d_mto";
    std::filesystem::remove_all(folder);
    std::filesystem::create_directories(folder);
    call(server, "new_assembly", {{"name", "Plant"}});
    const json runs = json::array({{{"points", {{0, 0, 0}, {3000, 0, 0}, {3000, 0, 2000}}}, {"start", "flange"}, {"end", "flange"}}});
    call(server, "pipe_route", {{"name", "M-1"}, {"runs", runs}, {"folder", folder.string()}, {"spec", {{"size", "DN50"}}}});
    const json log = call(server, "route_weld_log", {{"name", "M-1"}, {"path", (folder / "welds.xlsx").string()}});
    CHECK_FALSE(log["welds"].empty());
    CHECK(log["welds"][0]["weld"] == "W1");
    CHECK(std::filesystem::exists(folder / "welds.xlsx"));
    const json mto = call(server, "route_mto", {{"path", (folder / "mto.xlsx").string()}});
    REQUIRE_FALSE(mto["items"].empty());
    bool pipe = false;
    for (const auto& i : mto["items"]) {
        if (i["item"].get<std::string>().rfind("Pipe ", 0) == 0) {
            pipe = true;
            CHECK(i["length"].get<double>() > 4000.0);
            if (call(server, "get_model", {})["exactKernel"].get<bool>()) {
                CHECK(i["mass"].get<double>() == Catch::Approx(4.11 * i["length"].get<double>() / 1000.0).epsilon(0.05));  // 60.3 x 2.9: 4.11 kg/m
            }
        }
    }
    CHECK(pipe);
    CHECK(std::filesystem::file_size(folder / "mto.xlsx") > 1000);
    std::error_code cleanup;
    std::filesystem::remove_all(folder, cleanup);  // a file still held open on Windows: left for the temp folder
}

TEST_CASE("auto_route_many finds and lays lines from nozzle to nozzle") {
    Server server;
    const std::filesystem::path folder = std::filesystem::temp_directory_path() / "ctrl3d_route_many";
    std::filesystem::remove_all(folder);
    std::filesystem::create_directories(folder);
    call(server, "piping_part", {{"kind", "equipment"}, {"choice", {{"type", "pump"}, {"size", "80-200"}}}});
    call(server, "save_document", {{"path", (folder / "pump.ctrl3d").string()}});
    call(server, "piping_part", {{"kind", "equipment"}, {"choice", {{"type", "vessel"}, {"inlet", "DN80"}}}});
    call(server, "save_document", {{"path", (folder / "vessel.ctrl3d").string()}});
    call(server, "new_assembly", {{"name", "Plant"}});
    call(server, "add_component", {{"path", (folder / "pump.ctrl3d").string()}, {"name", "P-101"}, {"position", {0, 300, -1500}}});
    call(server, "add_component", {{"path", (folder / "pump.ctrl3d").string()}, {"name", "P-102"}, {"position", {0, 300, 1500}}});
    call(server, "add_component", {{"path", (folder / "vessel.ctrl3d").string()}, {"name", "V-101"}, {"position", {9000, 0, -1500}}});
    call(server, "add_component", {{"path", (folder / "vessel.ctrl3d").string()}, {"name", "V-102"}, {"position", {9000, 0, 1500}}});
    const json lines = json::array({{{"name", "L-1"}, {"from_nozzle", "P-101/N2"}, {"to_nozzle", "V-102/N1"}},
                                    {{"name", "L-2"}, {"from_nozzle", "P-102/N2"}, {"to_nozzle", "V-101/N1"}}});
    const json made = call(server, "auto_route_many", {{"lines", lines}, {"folder", folder.string()}});
    REQUIRE(made["routes"].size() == 2);
    for (const auto& r : made["routes"]) {
        CHECK_FALSE(r.contains("problem"));
        INFO(r.dump());
        CHECK(r["problems"].empty());
        CHECK(r["size"] == "DN80");
    }
    CHECK(call(server, "pipe_routes", {})["routes"].size() == 2);
    const json kept = call(server, "pipe_routes", {})["routes"][0]["runs"][0];
    CHECK(kept["start"] == "nozzle");
    CHECK(kept["end"] == "nozzle");
    std::error_code cleanup;
    std::filesystem::remove_all(folder, cleanup);  // a file still held open on Windows: left for the temp folder
}

TEST_CASE("pipe_route lays a cable tray with its fill and load") {
    Server server;
    call(server, "new_assembly", {{"name", "Hall"}});
    const json runs = json::array({{{"points", {{0, 3000, 0}, {6000, 3000, 0}, {6000, 3000, 4000}}}}});
    const json spec = {{"system", "tray"}, {"width", "200"}, {"height", "60"}, {"supports", "wall"},
                       {"cables", "10x14.5"}};
    const json planned = call(server, "pipe_route", {{"runs", runs}, {"spec", spec}, {"plan_only", true}});
    INFO(planned.dump());
    CHECK(planned["problems"].empty());
    bool bend = false, bracket = false;
    for (const auto& line : planned["bill"]) {
        const std::string name = line["name"];
        bend = bend || name.rfind("Tray flat bend 90", 0) == 0;
        bracket = bracket || name.find("Tray wall bracket") != std::string::npos;
    }
    CHECK(bend);
    CHECK(bracket);
}

TEST_CASE("piping_part makes steel access in one piece with its EN ISO 14122 checks") {
    Server server;
    for (const char* kind : {"access_platform", "access_stair", "access_ladder", "access_rail"}) {
        const json made = call(server, "piping_part", {{"kind", kind}});
        INFO(kind);
        CHECK(made["checks"].is_array());
        if (made["model"]["exactKernel"].get<bool>()) {
            CHECK(made["model"]["solids"] == 1);
            CHECK(made["model"]["massGrams"].get<double>() > 20000.0);
        }
    }
    const json ladder = call(server, "piping_part", {{"kind", "access_ladder"}, {"choice", {{"height", "4000"}, {"cage", "no"}}}});
    CHECK(ladder["checks"][0].get<std::string>().find("safety cage") != std::string::npos);
}

TEST_CASE("route_fem analyses a laid route") {
    Server server;
    const std::filesystem::path folder = std::filesystem::temp_directory_path() / "ctrl3d_route_fem";
    std::filesystem::remove_all(folder);
    std::filesystem::create_directories(folder);
    call(server, "new_assembly", {{"name", "Plant"}});
    const json runs = json::array({{{"points", {{0, 1000, 0}, {8000, 1000, 0}, {8000, 1000, 6000}}}, {"start", "nozzle"}, {"end", "nozzle"}}});
    call(server, "pipe_route", {{"name", "L1"}, {"runs", runs}, {"folder", folder.string()},
                                {"spec", {{"size", "DN100"}, {"supports", "shoe"}, {"temperature", "200"}, {"designPressure", "16"}}}});
    const json fem = call(server, "route_fem", {{"name", "L1"}});
    INFO(fem.dump());
    CHECK(fem["ok"].get<bool>());
    CHECK(fem["elements"].get<int>() > 10);
    CHECK(fem["restraints"].size() >= 3);
    CHECK(fem["expansion_ratio"].get<double>() > 0.0);
    CHECK(fem["nodes"].size() > 10);
    CHECK(call(server, "route_fem", {{"name", "L1"}, {"nodes", false}}).contains("nodes") == false);
    std::error_code cleanup;
    std::filesystem::remove_all(folder, cleanup);  // a file still held open on Windows: left for the temp folder
}

TEST_CASE("pipe_route lays an HVAC duct with its air check") {
    Server server;
    call(server, "new_assembly", {{"name", "Office"}});
    const json runs = json::array({{{"points", {{0, 3000, 0}, {6000, 3000, 0}, {6000, 3000, 4000}}}},
                                   {{"points", {{3000, 3000, 0}, {3000, 3000, 2500}}}, {"size", "160"}}});
    const json spec = {{"system", "duct"}, {"diameter", "250"}, {"airflow", "800"}};
    const json planned = call(server, "pipe_route", {{"runs", runs}, {"spec", spec}, {"plan_only", true}});
    INFO(planned.dump());
    CHECK(planned["problems"].empty());
    bool tee = false, diffuser = false;
    for (const auto& line : planned["bill"]) {
        const std::string name = line["name"];
        tee = tee || name.rfind("Duct tee Ø250 / Ø160", 0) == 0;
        diffuser = diffuser || name.rfind("Square ceiling diffuser", 0) == 0;
    }
    CHECK(tee);
    CHECK(diffuser);
    const json made = call(server, "piping_part", {{"kind", "duct_fitting"}, {"choice", {{"fitting", "tee"}, {"branch", "160"}}}});
    if (made["model"]["exactKernel"].get<bool>()) CHECK(made["model"]["solids"] == 1);
}

TEST_CASE("cable_schedule keeps the cables in the assembly and lays them over its trays") {
    Server server;
    const std::filesystem::path folder = std::filesystem::temp_directory_path() / "ctrl3d_cables";
    std::filesystem::remove_all(folder);
    std::filesystem::create_directories(folder);
    call(server, "new_assembly", {{"name", "Plant"}});
    call(server, "pipe_route", {{"name", "KT-1"}, {"folder", folder.string()}, {"spec", {{"system", "tray"}, {"width", "200"}}},
                                {"runs", json::array({{{"points", {{0, 3000, 0}, {6000, 3000, 0}}}}})}});
    const json made = call(server, "cable_schedule", {{"cables", json::array({{{"tag", "W-1"}, {"from", "0 0 0"}, {"to", "6000 0 0"}, {"diameter", 20}}})},
                                                      {"path", (folder / "cables.xlsx").string()}});
    INFO(made.dump());
    CHECK(made["ok"].get<bool>());
    CHECK(made["cables"][0]["length"].get<double>() == Catch::Approx(std::ceil((6.0 + 6.0 + 2.0) * 1.05)));
    CHECK(std::filesystem::exists(folder / "cables.xlsx"));
    // Kept: asked again without cables, the same one.
    CHECK(call(server, "cable_schedule", {})["cables"].size() == 1);
    std::error_code cleanup;
    std::filesystem::remove_all(folder, cleanup);  // a file still held open on Windows: left for the temp folder
}

TEST_CASE("a stair whose going leaves the treads' last bars close is still one piece") {
    // 23 risers of 196 mm, going 239: the bars must stay clear of the tread's back bar.
    Server server;
    const json made = call(server, "piping_part", {{"kind", "access_stair"}, {"choice", {{"height", "4500"}, {"landing", "none"}}}});
    if (made["model"]["exactKernel"].get<bool>()) CHECK(made["model"]["solids"] == 1);
}

TEST_CASE("panel_layout lays out an electrical panel, keeps it and writes it for plan32") {
    Server server;
    const std::filesystem::path folder = std::filesystem::temp_directory_path() / "ctrl3d_panel";
    std::filesystem::remove_all(folder);
    std::filesystem::create_directories(folder);
    call(server, "new_assembly", {{"name", "Plant"}});
    const json devices = json::array({{{"tag", "-Q1"}, {"device", "switch_3p"}},
                                      {{"tag", "-F1"}, {"device", "mcb_1p"}, {"count", 4}},
                                      {{"tag", "-A1"}, {"device", "inovaea"}, {"product", "inoCORE"}, {"modules", 4}},
                                      {{"tag", "-X1"}, {"device", "terminal"}, {"count", 10}}});
    const json plan = call(server, "panel_layout", {{"devices", devices}, {"plan_only", true}});
    CHECK(plan["problems"].empty());
    CHECK(plan["places"].size() == 16);
    const json made = call(server, "panel_layout", {{"name", "RM1"}, {"devices", devices}, {"folder", (folder / "parts").string()},
                                                    {"enclosure", {{"width", "500"}, {"height", "600"}}},
                                                    {"plan32", (folder / "RM1.json").string()}});
    INFO(made.dump());
    CHECK(made["places"][1]["tag"] == "-F1");
    CHECK(made["places"][4]["tag"] == "-F4");
    CHECK(std::filesystem::exists(folder / "RM1.json"));
    const json panels = call(server, "panels");
    REQUIRE(panels["panels"].size() == 1);
    CHECK(panels["panels"][0]["enclosure"]["width"] == "500");
    // Wired, and drawn.
    const json wired = call(server, "panel_layout", {{"name", "RM1"}, {"devices", devices}, {"folder", (folder / "parts").string()},
                                                     {"enclosure", {{"width", "500"}, {"height", "600"}}},
                                                     {"wires", json::array({{{"from", "-F1:2"}, {"to", "-X1:3"}}, {{"from", "-Q1:2"}, {"to", "-F1:1"}, {"section", 2.5}}})}});
    REQUIRE(wired["wires"].size() == 2);
    CHECK(wired["wires"][1]["section"] == "2.5");
    CHECK(wired["ducts"].size() > 2);
    const json drawn = call(server, "panel_drawing", {{"path", (folder / "RM1.ctrl3ddrw").string()}});
    INFO(drawn.dump());
    CHECK(drawn["wires"] == 2);
    CHECK(drawn["sheets"].size() == 3);
    CHECK(std::filesystem::exists(folder / "RM1.ctrl3ddrw"));
    // Laid again: in place of the first, not beside it.
    const std::size_t before = call(server, "remove_panel", {{"name", "RM1"}})["components"].get<std::size_t>();
    CHECK(before == 0);
    const json bad = rpc(server, "tools/call", {{"name", "panel_layout"}, {"arguments", {{"devices", json::array({{{"device", "toaster"}}})}, {"plan_only", true}}}});
    CHECK(bad.dump().find("no panel device 'toaster'") != std::string::npos);
    std::error_code cleanup;
    std::filesystem::remove_all(folder, cleanup);  // a file still held open on Windows: left for the temp folder
}

TEST_CASE("clashes finds routes running into each other and those closer than the clearance") {
    Server server;
    const std::filesystem::path folder = std::filesystem::temp_directory_path() / "ctrl3d_clashes";
    std::filesystem::remove_all(folder);
    std::filesystem::create_directories(folder);
    call(server, "new_assembly", {{"name", "Plant"}});
    const auto route = [&](const std::string& name, json points) {
        return call(server, "pipe_route", {{"name", name}, {"folder", folder.string()}, {"spec", {{"size", "DN50"}, {"supports", "none"}}},
                                           {"runs", json::array({{{"points", points}}})}});
    };
    if (!route("A", {{0, 1000, 0}, {3000, 1000, 0}})["model"]["exactKernel"].get<bool>()) return;  // no meshes without the exact kernel
    route("B", {{1000, 1000, -1000}, {1000, 1000, 1000}});  // across A, through it
    route("C", {{2000, 1000, 100}, {3000, 1000, 100}});     // beside A, 100 apart: 40 mm between them
    const json found = call(server, "clashes", {{"clearance", 50}});
    INFO(found.dump());
    CHECK(found["clashes"].get<int>() >= 1);
    CHECK(found["tooClose"].get<int>() >= 1);
    bool ab = false, ac = false;
    for (const auto& g : found["groups"]) {
        if (g["a"] == "A" && g["b"] == "B") ab = g["gap"].get<double>() < 0.0;
        if (g["a"] == "A" && g["b"] == "C") ac = g["gap"].get<double>() > 30.0 && g["gap"].get<double>() < 45.0;
    }
    CHECK(ab);
    CHECK(ac);
    // Closer than 30 mm: only the clash.
    CHECK(call(server, "clashes", {{"clearance", 30}})["tooClose"].get<int>() == 0);
    CHECK(call(server, "clashes", {{"groups", {"C"}}})["clashes"].get<int>() == 0);
    std::error_code cleanup;
    std::filesystem::remove_all(folder, cleanup);  // a file still held open on Windows: left for the temp folder
}

TEST_CASE("layout_drawing draws the assembly's plan and elevation") {
    Server server;
    const std::filesystem::path folder = std::filesystem::temp_directory_path() / "ctrl3d_layout";
    std::filesystem::remove_all(folder);
    std::filesystem::create_directories(folder);
    call(server, "new_assembly", {{"name", "Plant"}});
    call(server, "pipe_route", {{"name", "A"}, {"folder", folder.string()}, {"spec", {{"size", "DN50"}, {"supports", "none"}}},
                                {"runs", json::array({{{"points", {{0, 1000, 0}, {3000, 1000, 0}}}}})}});
    const json made = call(server, "layout_drawing", {{"path", (folder / "layout.ctrl3ddrw").string()}, {"grid", 2000}});
    INFO(made.dump());
    CHECK(made["sheets"].size() == 2);
    CHECK(made["routes"] == 1);
    CHECK(std::filesystem::exists(folder / "layout.ctrl3ddrw"));
    std::error_code cleanup;
    std::filesystem::remove_all(folder, cleanup);  // a file still held open on Windows: left for the temp folder
}

TEST_CASE("hydraulic_schematic draws a power unit's circuit, its consumers where its tube routes end") {
    Server server;
    const std::filesystem::path folder = std::filesystem::temp_directory_path() / "ctrl3d_hydraulics";
    std::filesystem::remove_all(folder);
    std::filesystem::create_directories(folder);
    // The unit as a part, placed in an assembly.
    call(server, "piping_part", {{"kind", "power_unit"}, {"choice", {{"stations", "2"}, {"tank", "63"}}}});
    call(server, "save_document", {{"path", (folder / "hpu.ctrl3d").string()}});
    call(server, "new_assembly", {{"name", "Press"}});
    call(server, "add_component", {{"path", (folder / "hpu.ctrl3d").string()}, {"name", "HPU-1"}});
    const auto ports = ctrl3d::core::piping::pipingPorts(ctrl3d::core::piping::PipingKind::PowerUnit, {{"stations", "2"}, {"tank", "63"}});
    REQUIRE(ports.size() == 6);
    CHECK(ports[2].name == "A1");
    // A tube route out of A1.
    const auto a1 = ports[2].point;
    call(server, "pipe_route", {{"name", "H1A"}, {"folder", folder.string()}, {"spec", {{"system", "hyd-l"}, {"size", "12"}, {"supports", "none"}}},
                                {"runs", json::array({json{{"points", json::array({json::array({a1[0], a1[1], a1[2]}),
                                                                                    json::array({a1[0], a1[1], a1[2] + 800.0})})}}})}});
    const json made = call(server, "hydraulic_schematic", {{"path", (folder / "hyd.ctrl3ddrw").string()}});
    INFO(made.dump());
    REQUIRE(made["units"].size() == 1);
    CHECK(made["units"][0]["unit"] == "HPU-1");
    CHECK(made["units"][0]["consumers"].size() == 2);
    CHECK(made["units"][0]["consumers"][0]["lineA"] == "H1A");
    CHECK(made["units"][0]["consumers"][1]["lineA"] == "");
    CHECK(std::filesystem::exists(folder / "hyd.ctrl3ddrw"));
    // Or of a unit given, its consumers named.
    const json given = call(server, "hydraulic_schematic", {{"path", (folder / "given.ctrl3ddrw").string()},
                                                            {"unit", {{"stations", "1"}, {"centre", "float"}}},
                                                            {"consumers", json::array({{{"name", "Winch"}, {"type", "motor"}}})}});
    CHECK(given["units"][0]["consumers"][0]["name"] == "Winch");
}

TEST_CASE("linear_axis lays out a linear axis and checks it; linear_check checks without laying") {
    Server server;
    const std::filesystem::path folder = std::filesystem::temp_directory_path() / "ctrl3d_linear";
    std::filesystem::remove_all(folder);
    std::filesystem::create_directories(folder);
    const json plan = call(server, "linear_axis", {{"size", 25}, {"stroke", 400}, {"load", 1500}, {"plan_only", true}});
    INFO(plan.dump());
    CHECK(plan["problems"].empty());
    CHECK(plan["guide"]["loads"].size() == 4);
    call(server, "new_assembly", {{"name", "Portal"}});
    const json made = call(server, "linear_axis", {{"name", "X"}, {"size", 20}, {"stroke", 300}, {"folder", folder.string()}});
    CHECK(made["partsSaved"].get<int>() >= 7);
    CHECK(made["model"]["components"].get<int>() >= 12);
    const json check = call(server, "linear_check", {{"size", 15}, {"rails", 1}, {"carriages", 2}, {"load", 500}, {"at_across", 40},
                                                     {"screw", 12}, {"lead", 4}, {"span", 400}, {"axial_load", 300}});
    CHECK(check["guide"]["rollMoment"].get<double>() == Catch::Approx(20.0));
    CHECK(check["screw"]["rpm"].get<double>() > 0.0);
    std::error_code cleanup;
    std::filesystem::remove_all(folder, cleanup);  // a file still held open on Windows: left for the temp folder
}

TEST_CASE("a linear axis gets its joints; motion_study drives them; motion_video films it") {
    Server server;
    const std::filesystem::path folder = std::filesystem::temp_directory_path() / "ctrl3d_study";
    std::filesystem::remove_all(folder);
    call(server, "new_assembly", {{"name", "Axis"}});
    const json made = call(server, "linear_axis", {{"name", "X"}, {"size", 15}, {"stroke", 200}, {"folder", (folder / "parts").string()}});
    CHECK(made["joints"].get<int>() >= 6);  // the table, four carriages, nut, bracket... and the screw
    const json elements = {{{"tag", "-M1"}, {"type", "motor"}, {"kind", "servo"}, {"params", {{"n", 3000}, {"P", 0.2}, {"nN", 3000}, {"J", 0.00002}}}},
                           {{"tag", "-W1"}, {"type", "screw"}, {"from", "-M1"}, {"params", {{"lead", 5}}}},
                           {{"tag", "-R1"}, {"type", "linear load"}, {"from", "-W1"}, {"params", {{"m", 10}}}}};
    call(server, "motion", {{"name", "X drive"}, {"elements", elements}, {"keep", true}});
    const json s = call(server, "motion_study", {{"name", "Axis X"},
                                                 {"drive", "X drive"},
                                                 {"profile", {{"element", "-R1"}, {"distance", 200}, {"speed", 0.2}, {"accel", 2}, {"dwell", 0.1}}},
                                                 {"bindings", {{{"joint", "X"}, {"element", "-R1"}}}},
                                                 {"fps", 10},
                                                 {"keep", true},
                                                 {"at", 0.6},
                                                 {"collisions", true}});
    INFO(s.dump());
    CHECK(s["kept"].get<bool>());
    CHECK(s["frames"].get<int>() > 20);
    CHECK(s["at"]["joints"][0]["value"].get<double>() == Catch::Approx(s["at"]["position"].get<double>()));
    CHECK(s["collisions"].empty());
    // The kept one, by its name alone.
    CHECK(call(server, "motion_study", {{"name", "Axis X"}})["frames"] == s["frames"]);
    const json v = call(server, "motion_video", {{"name", "Axis X"}, {"path", (folder / "frames").string()}, {"width", 160}, {"height", 90}, {"every", 10}});
    CHECK(v["frames"].get<int>() >= 3);
    CHECK(std::filesystem::exists(folder / "frames" / "frame_00001.png"));
    CHECK(callExpectingToolError(server, "motion_study", {{"name", "Other"}, {"drive", "None"}})["content"][0]["text"].get<std::string>().find("No drive train") !=
          std::string::npos);
    std::error_code cleanup;
    std::filesystem::remove_all(folder, cleanup);  // a file still held open on Windows: left for the temp folder
}

TEST_CASE("robots lists the library; place_robot puts one in; robot_move moves it by axes or to a pose") {
    Server server;
    const std::filesystem::path folder = std::filesystem::temp_directory_path() / "ctrl3d_mcp_robot";
    std::filesystem::remove_all(folder);
    CHECK(call(server, "robots", {})["count"].get<int>() >= 30);
    CHECK(call(server, "robots", {{"maker", "KUKA"}})["count"].get<int>() >= 8);
    call(server, "new_assembly", {{"name", "Cell"}});
    const json placed = call(server, "place_robot", {{"id", "kuka_kr6_r900_sixx"}, {"folder", folder.string()}});
    CHECK(placed["name"] == "R1");
    CHECK(placed["joints"].size() == 6);
    CHECK(placed["joints"][0]["name"] == "R1 A1");
    const json home = call(server, "robot_move", {{"name", "R1"}, {"axes", {0, -90, 90, 0, 0, 0}}});
    CHECK(home["pose"][0].get<double>() == Catch::Approx(525.0).margin(0.01));
    CHECK(home["world"][1].get<double>() == Catch::Approx(890.0).margin(0.01));
    const json moved = call(server, "robot_move", {{"name", "R1"}, {"pose", {500, 100, 400, 0, 180, 0}}});
    INFO(moved.dump());
    CHECK(moved["reached"].get<bool>());
    CHECK(moved["pose"][0].get<double>() == Catch::Approx(500.0).margin(0.02));
    CHECK(moved["pose"][2].get<double>() == Catch::Approx(400.0).margin(0.02));
    CHECK_FALSE(call(server, "robot_move", {{"name", "R1"}, {"pose", {3000, 0, 0, 0, 0, 0}}})["reached"].get<bool>());
    CHECK(callExpectingToolError(server, "robot_move", {{"name", "R9"}})["content"][0]["text"].get<std::string>().find("No robot") != std::string::npos);
    std::error_code cleanup;
    std::filesystem::remove_all(folder, cleanup);  // a file still held open on Windows: left for the temp folder
}

TEST_CASE("import_urdf places a ROS robot; export_ros writes the assembly as a ROS 2 package") {
    Server server;
    const std::filesystem::path folder = std::filesystem::temp_directory_path() / "ctrl3d_mcp_ros";
    std::filesystem::remove_all(folder);
    std::filesystem::create_directories(folder / "two_axis");
    std::ofstream(folder / "two_axis" / "two_axis.urdf") << R"X(<robot name="two_axis">
  <link name="base_link"><visual><geometry><box size="0.2 0.2 0.1"/></geometry></visual></link>
  <link name="upper"><visual><origin xyz="0.15 0 0"/><geometry><box size="0.3 0.05 0.05"/></geometry></visual></link>
  <link name="lower"><visual><origin xyz="0.1 0 0"/><geometry><cylinder radius="0.02" length="0.2"/></geometry></visual></link>
  <joint name="shoulder" type="revolute"><parent link="base_link"/><child link="upper"/><origin xyz="0 0 0.1"/><axis xyz="0 0 1"/>
    <limit lower="-3" upper="3" velocity="2" effort="1"/></joint>
  <joint name="elbow" type="revolute"><parent link="upper"/><child link="lower"/><origin xyz="0.3 0 0"/><axis xyz="0 0 1"/>
    <limit lower="-2" upper="2" velocity="2" effort="1"/></joint>
</robot>)X";
    call(server, "new_assembly", {{"name", "Cell"}});
    const json placed = call(server, "import_urdf", {{"path", (folder / "two_axis" / "two_axis.urdf").string()}, {"folder", (folder / "robots").string()}});
    CHECK(placed["name"] == "R1");
    REQUIRE(placed["joints"].size() == 2);
    CHECK(placed["joints"][0]["name"] == "R1 shoulder");
    const json home = call(server, "robot_move", {{"name", "R1"}, {"axes", {0, 0}}});
    CHECK(home["pose"][0].get<double>() == Catch::Approx(300.0).margin(0.01));  // the end of the chain: 'lower'
    call(server, "place_robot", {{"id", "kuka_kr6_r900_sixx"}, {"folder", (folder / "robots").string()}, {"position", {1000, 0, 0}}});
    const json exported = call(server, "export_ros", {{"folder", (folder / "pkg").string()}, {"name", "my cell"}});
    INFO(exported.dump());
    CHECK(exported["package"] == "my_cell");
    CHECK(exported["joints"].get<int>() == 8);
    const auto names = exported["jointNames"].get<std::vector<std::string>>();
    CHECK(std::find(names.begin(), names.end(), "R1_shoulder") != names.end());
    CHECK(std::find(names.begin(), names.end(), "R2_joint_a1") != names.end());
    CHECK(std::filesystem::exists(folder / "pkg" / "urdf" / "my_cell.urdf"));
    CHECK(callExpectingToolError(server, "import_urdf", {{"path", (folder / "none.urdf").string()}})["content"][0]["text"].get<std::string>().find("none.urdf") !=
          std::string::npos);
    std::error_code cleanup;
    std::filesystem::remove_all(folder, cleanup);  // a file still held open on Windows: left for the temp folder
}

TEST_CASE("robot_program teaches, runs and exports a program; motion_study plays it") {
    Server server;
    const std::filesystem::path folder = std::filesystem::temp_directory_path() / "ctrl3d_mcp_program";
    std::filesystem::remove_all(folder);
    call(server, "new_assembly", {{"name", "Cell"}});
    call(server, "place_robot", {{"id", "kuka_kr6_r900_sixx"}, {"folder", (folder / "robots").string()}});
    call(server, "robot_move", {{"name", "R1"}, {"axes", {0, -90, 90, 0, 0, 0}}});
    call(server, "robot_program", {{"teach", {"HOME"}}});
    REQUIRE(call(server, "robot_move", {{"name", "R1"}, {"pose", {600, 100, 400, 0, 180, 0}}})["reached"].get<bool>());
    call(server, "robot_program", {{"teach", {"P1"}}});
    REQUIRE(call(server, "robot_move", {{"name", "R1"}, {"pose", {600, -100, 400, 0, 180, 0}}})["reached"].get<bool>());
    const json taught = call(server, "robot_program", {{"teach", {"P2"}}});
    CHECK(taught["points"].size() == 3);
    call(server, "robot_move", {{"name", "R1"}, {"axes", {0, -90, 90, 0, 0, 0}}});
    const json run = call(server, "robot_program", {{"steps", {{{"type", "PTP"}, {"point", "P1"}, {"blend", 10}},
                                                               {{"type", "LIN"}, {"point", "P2"}, {"speed", 200}},
                                                               {{"type", "WAIT"}, {"seconds", 0.25}},
                                                               {{"type", "PTP"}, {"point", "HOME"}}}}});
    INFO(run.dump());
    CHECK(run["ok"].get<bool>());
    CHECK(run["steps"].size() == 4);
    CHECK(run["duration"].get<double>() > 1.25);  // the LIN alone: 200 mm at 200 mm/s
    const json study = call(server, "motion_study", {{"program", "Main"}});
    CHECK(study["duration"].get<double>() == Catch::Approx(run["duration"].get<double>()).margin(0.05));
    const json krl = call(server, "robot_program_export", {{"folder", (folder / "out").string()}});
    CHECK(krl["format"] == "krl");
    CHECK(std::filesystem::exists(folder / "out" / "Main.src"));
    CHECK(call(server, "robot_program_export", {{"folder", (folder / "out").string()}, {"format", "tp"}})["files"].size() == 1);
    CHECK(call(server, "robot_reach", {{"name", "R1"}})["reach"].get<double>() > 900.0);
    CHECK(callExpectingToolError(server, "robot_program", {{"steps", {{{"type", "LIN"}, {"point", "NOPE"}}}}})["content"][0]["text"].get<std::string>().find("NOPE") !=
          std::string::npos);
    std::error_code cleanup;
    std::filesystem::remove_all(folder, cleanup);  // a file still held open on Windows: left for the temp folder
}

TEST_CASE("robot_target and robot_curve put points and paths on the model into a robot program") {
    Server server;
    const std::filesystem::path folder = std::filesystem::temp_directory_path() / "ctrl3d_mcp_curve";
    std::filesystem::remove_all(folder);
    std::filesystem::create_directories(folder);
    // A block in front of the robot: an STL box 200 x 100 x 200 mm.
    {
        std::ofstream stl(folder / "block.stl");
        stl << "solid b\n";
        const double lo[3] = {0, 0, 0}, hi[3] = {200, 100, 200};
        const int faces[12][3] = {{0, 2, 1}, {1, 2, 3}, {4, 5, 6}, {5, 7, 6}, {0, 1, 4}, {1, 5, 4}, {2, 6, 3}, {3, 6, 7}, {0, 4, 2}, {2, 4, 6}, {1, 3, 5}, {3, 7, 5}};
        for (const auto& f : faces) {
            stl << "facet normal 0 0 0\nouter loop\n";
            for (int k : f) stl << "vertex " << (k & 1 ? hi[0] : lo[0]) << " " << (k & 2 ? hi[1] : lo[1]) << " " << (k & 4 ? hi[2] : lo[2]) << "\n";
            stl << "endloop\nendfacet\n";
        }
        stl << "endsolid b\n";
    }
    call(server, "new_assembly", {{"name", "Cell"}});
    call(server, "place_robot", {{"id", "kuka_kr6_r900_sixx"}, {"folder", (folder / "robots").string()}});
    call(server, "add_component", {{"path", (folder / "block.stl").string()}, {"position", {450, 0, -100}}});
    call(server, "robot_move", {{"name", "R1"}, {"axes", {0, -90, 90, 0, 0, 0}}});
    const json target = call(server, "robot_target", {{"point", "T"}, {"position", {550, 100, 0}}, {"approach", 40}});
    INFO(target.dump());
    CHECK(target["normal"][1].get<double>() == Catch::Approx(1.0).margin(0.02));
    CHECK(target["axes"].contains("T_UP"));
    const json path = call(server, "robot_curve", {{"points", {{460, 100, -90}, {640, 100, -90}}}, {"spacing", 20}, {"speed", 50}});
    INFO(path.dump().substr(0, 500));
    CHECK(path["ok"].get<bool>());
    CHECK(path["length"].get<double>() == Catch::Approx(180.0).margin(0.5));
    CHECK(path["prefix"] == "C1_");
    CHECK(path["points"].get<int>() == 12);  // 10 + approach + retract
    std::error_code cleanup;
    std::filesystem::remove_all(folder, cleanup);  // a file still held open on Windows: left for the temp folder
}

TEST_CASE("robot_plan takes a move round a wall; robot_calibrate finds the TCP and a work frame") {
    Server server;
    const std::filesystem::path folder = std::filesystem::temp_directory_path() / "ctrl3d_mcp_plan";
    std::filesystem::remove_all(folder);
    std::filesystem::create_directories(folder);
    const auto box = [&](const std::string& name, const double lo[3], const double hi[3]) {
        std::ofstream stl(folder / name);
        stl << "solid b\n";
        const int faces[12][3] = {{0, 2, 1}, {1, 2, 3}, {4, 5, 6}, {5, 7, 6}, {0, 1, 4}, {1, 5, 4}, {2, 6, 3}, {3, 6, 7}, {0, 4, 2}, {2, 4, 6}, {1, 3, 5}, {3, 7, 5}};
        for (const auto& f : faces) {
            stl << "facet normal 0 0 0\nouter loop\n";
            for (int k : f) stl << "vertex " << (k & 1 ? hi[0] : lo[0]) << " " << (k & 2 ? hi[1] : lo[1]) << " " << (k & 4 ? hi[2] : lo[2]) << "\n";
            stl << "endloop\nendfacet\n";
        }
        stl << "endsolid b\n";
    };
    const double wallLo[3] = {480, 0, -100}, wallHi[3] = {900, 620, 100};
    box("wall.stl", wallLo, wallHi);
    call(server, "new_assembly", {{"name", "Cell"}});
    call(server, "place_robot", {{"id", "kuka_kr6_r900_sixx"}, {"folder", (folder / "robots").string()}});
    call(server, "add_component", {{"path", (folder / "wall.stl").string()}});
    call(server, "robot_program", {{"name", "Plan"}, {"tool", {0, 0, 150, 0, 0, 0}}, {"points", {{{"name", "HOME"}, {"axes", {0, -90, 90, 0, 90, 0}}}}},
                                   {"steps", {{{"type", "PTP"}, {"point", "HOME"}}}}});
    call(server, "robot_target", {{"name", "Plan"}, {"point", "A"}, {"position", {550, 340, -450}}, {"normal", {0, 1, 0}}});
    call(server, "robot_target", {{"name", "Plan"}, {"point", "B"}, {"position", {550, 340, 450}}, {"normal", {0, 1, 0}}});
    call(server, "robot_program", {{"name", "Plan"}, {"steps", {{{"type", "PTP"}, {"point", "A"}}, {{"type", "PTP"}, {"point", "B"}}}}});
    const json plan = call(server, "robot_plan", {{"name", "Plan"}, {"step", 2}});
    INFO(plan.dump().substr(0, 600));
    CHECK(plan["ok"].get<bool>());
    REQUIRE_FALSE(plan["names"].empty());
    CHECK(plan["names"][0] == "B_V1");
    // The program now goes A, the way's points, B - and touches nothing.
    const json study = call(server, "motion_study", {{"program", "Plan"}, {"collisions", true}});
    CHECK(study["collisions"].empty());
    // Planning again replaces the way, not adds to it.
    const json again = call(server, "robot_plan", {{"name", "Plan"}, {"step", 2 + static_cast<int>(plan["names"].size())}});
    CHECK(again["ok"].get<bool>());

    // Tool: five poses touching one point with a 150 mm tool give the tool back.
    int k = 0;
    for (const auto& t : std::vector<std::array<double, 3>>{{0, 0, 0}, {25, 0, 0}, {0, 25, 90}, {-20, 15, 180}, {10, -25, -90}}) {
        call(server, "robot_target", {{"name", "Plan"}, {"point", "C" + std::to_string(++k)}, {"position", {550, 180, 450}}, {"normal", {0, 1, 0}},
                                      {"lead", t[0]}, {"work", t[1]}, {"spin", t[2]}});
    }
    const json tool = call(server, "robot_calibrate", {{"name", "Plan"}, {"kind", "tool"}, {"points", {"C1", "C2", "C3", "C4", "C5"}}, {"apply", false}});
    INFO(tool.dump());
    CHECK(tool["ok"].get<bool>());
    CHECK(tool["tcp"][2].get<double>() == Catch::Approx(150.0).margin(0.01));
    CHECK(tool["maxError"].get<double>() < 0.01);
    call(server, "robot_target", {{"name", "Plan"}, {"point", "FO"}, {"position", {400, 180, 300}}, {"normal", {0, 1, 0}}});
    call(server, "robot_target", {{"name", "Plan"}, {"point", "FX"}, {"position", {700, 180, 300}}, {"normal", {0, 1, 0}}});
    call(server, "robot_target", {{"name", "Plan"}, {"point", "FY"}, {"position", {400, 180, 0}}, {"normal", {0, 1, 0}}});
    const json frame = call(server, "robot_calibrate", {{"name", "Plan"}, {"kind", "frame"}, {"points", {"FO", "FX", "FY"}}});
    INFO(frame.dump());
    // The world's x is the robot's X, the world's -z its Y, the world's y its Z.
    CHECK(frame["origin"][0].get<double>() == Catch::Approx(400.0).margin(0.05));
    CHECK(frame["origin"][1].get<double>() == Catch::Approx(-300.0).margin(0.05));
    CHECK(frame["x"][0].get<double>() == Catch::Approx(1.0).margin(1e-4));
    CHECK(frame["z"][2].get<double>() == Catch::Approx(1.0).margin(1e-4));
    std::error_code cleanup;
    std::filesystem::remove_all(folder, cleanup);  // a file still held open on Windows: left for the temp folder
}

TEST_CASE("robot_program calls another program, waits for inputs and pauses; the export writes both programs") {
    Server server;
    const std::filesystem::path folder = std::filesystem::temp_directory_path() / "ctrl3d_mcp_calls";
    std::filesystem::remove_all(folder);
    call(server, "new_assembly", {{"name", "Cell"}});
    call(server, "place_robot", {{"id", "kuka_kr6_r900_sixx"}, {"folder", (folder / "robots").string()}});
    call(server, "robot_program", {{"name", "Pick"}, {"points", {{{"name", "P"}, {"axes", {30, -80, 90, 0, 60, 0}}}}}, {"steps", {{{"type", "PTP"}, {"point", "P"}}}}});
    const json main = call(server, "robot_program",
                           {{"name", "Main"},
                            {"points", {{{"name", "HOME"}, {"axes", {0, -90, 90, 0, 90, 0}}}}},
                            {"steps", {{{"type", "PTP"}, {"point", "HOME"}},
                                       {{"type", "MESSAGE"}, {"text", "Starting"}},
                                       {{"type", "WAITIN"}, {"input", 2}, {"seconds", 0.4}},
                                       {{"type", "CALL"}, {"program", "Pick"}},
                                       {{"type", "PAUSE"}, {"text", "Check the part"}, {"seconds", 1}},
                                       {{"type", "PTP"}, {"point", "HOME"}}}}});
    INFO(main.dump().substr(0, 800));
    CHECK(main["ok"].get<bool>());
    CHECK(main["steps"][3]["program"] == "Pick");
    CHECK(main["steps"][2]["input"] == 2);
    CHECK(main["steps"][3]["end"].get<double>() > main["steps"][3]["start"].get<double>() + 0.2);
    callExpectingToolError(server, "robot_program", {{"name", "Main"}, {"steps", {{{"type", "CALL"}}}}});
    const json out = call(server, "robot_program_export", {{"name", "Main"}, {"format", "krl"}, {"folder", (folder / "out").string()}});
    CHECK(out["files"].size() == 4);
    CHECK(std::filesystem::exists(folder / "out" / "Pick.src"));
    std::ifstream src(folder / "out" / "Main.src");
    const std::string text((std::istreambuf_iterator<char>(src)), std::istreambuf_iterator<char>());
    CHECK(text.find("Pick( )") != std::string::npos);
    CHECK(text.find("WAIT FOR $IN[2]") != std::string::npos);
    const json video = call(server, "motion_study", {{"program", "Main"}});
    CHECK(video["duration"].get<double>() == Catch::Approx(main["duration"].get<double>()).margin(0.05));
    std::error_code cleanup;
    std::filesystem::remove_all(folder, cleanup);  // a file still held open on Windows: left for the temp folder
}

TEST_CASE("conveyor carries parts to a sensor the robot waits for; SHOW feeds a part in; frames hide it until then") {
    Server server;
    const std::filesystem::path folder = std::filesystem::temp_directory_path() / "ctrl3d_mcp_conveyor";
    std::filesystem::remove_all(folder);
    std::filesystem::create_directories(folder);
    {
        std::ofstream stl(folder / "part.stl");
        stl << "solid b\n";
        const int faces[12][3] = {{0, 2, 1}, {1, 2, 3}, {4, 5, 6}, {5, 7, 6}, {0, 1, 4}, {1, 5, 4}, {2, 6, 3}, {3, 6, 7}, {0, 4, 2}, {2, 4, 6}, {1, 3, 5}, {3, 7, 5}};
        for (const auto& f : faces) {
            stl << "facet normal 0 0 0\nouter loop\n";
            for (int k : f) stl << "vertex " << (k & 1 ? 40 : -40) << " " << (k & 2 ? 80 : 0) << " " << (k & 4 ? 40 : -40) << "\n";
            stl << "endloop\nendfacet\n";
        }
        stl << "endsolid b\n";
    }
    call(server, "new_assembly", {{"name", "Cell"}});
    call(server, "place_robot", {{"id", "kuka_kr6_r900_sixx"}, {"folder", (folder / "robots").string()}});
    const json a = call(server, "add_component", {{"path", (folder / "part.stl").string()}, {"position", {550, 300, -500}}});
    const json b = call(server, "add_component", {{"path", (folder / "part.stl").string()}, {"position", {550, 300, -900}}});
    const auto idOf = [](const json& r) { return r.contains("id") ? r["id"].get<std::uint64_t>() : r["components"].back()["id"].get<std::uint64_t>(); };
    call(server, "set_component", {{"id", idOf(a)}, {"name", "PartA"}});
    call(server, "set_component", {{"id", idOf(b)}, {"name", "PartB"}});
    callExpectingToolError(server, "conveyor", {{"name", "Belt"}, {"parts", {"Nothing"}}});
    const json belts = call(server, "conveyor", {{"name", "Belt"}, {"parts", {"PartA", "PartB"}}, {"direction", {0, 0, 1}}, {"speed", 250},
                                                  {"travel", 400}, {"output", 1}, {"sensor", 1}});
    CHECK(belts["conveyors"].size() == 1);
    const json program = call(server, "robot_program",
                              {{"name", "Main"},
                               {"points", {{{"name", "HOME"}, {"axes", {0, -90, 90, 0, 90, 0}}}}},
                               {"steps", {{{"type", "PTP"}, {"point", "HOME"}},
                                          {{"type", "OUT"}, {"output", 1}},
                                          {{"type", "SHOW"}, {"part", "PartB"}},
                                          {{"type", "WAITIN"}, {"input", 1}}}}});
    INFO(program.dump().substr(0, 600));
    CHECK(program["ok"].get<bool>());
    const double waited = program["steps"][3]["end"].get<double>() - program["steps"][3]["start"].get<double>();
    CHECK(waited == Catch::Approx(1.6).margin(0.03));  // 400 mm at 250 mm/s
    const json study = call(server, "motion_study", {{"program", "Main"}, {"collisions", true}});
    CHECK(study["collisions"].empty());
    call(server, "conveyor", {{"name", "Belt"}, {"remove", true}});
    CHECK(call(server, "conveyor", json::object())["conveyors"].empty());
    std::error_code cleanup;
    std::filesystem::remove_all(folder, cleanup);  // a file still held open on Windows: left for the temp folder
}

TEST_CASE("a delta robot from the library: placed, moved, its rods following, programs and their exports") {
    Server server;
    const std::filesystem::path folder = std::filesystem::temp_directory_path() / "ctrl3d_mcp_delta";
    std::filesystem::remove_all(folder);
    call(server, "new_assembly", {{"name", "Cell"}});
    const json robots = call(server, "robots", json::object());
    bool listed = false;
    for (const auto& r : robots["robots"]) listed = listed || r["id"] == "abb_irb360_8_1130";
    CHECK(listed);
    call(server, "place_robot", {{"id", "abb_irb360_8_1130"}, {"folder", (folder / "robots").string()}});
    const json moved = call(server, "robot_move", {{"name", "R1"}, {"axes", {20, 60, 45, 30}}});
    CHECK(moved["reached"].get<bool>());
    // Every rod stays its length between its upper arm's elbow and the platform.
    const json doc = call(server, "get_document");
    std::map<std::string, std::array<double, 12>> at;
    for (const auto& c : doc["components"]) at[c["name"].get<std::string>()] = c["placement"].get<std::array<double, 12>>();
    const auto find = [&](const std::string& end) {
        for (const auto& [n, m] : at) {
            if (n.size() >= end.size() && n.compare(n.size() - end.size(), end.size(), end) == 0) return m;
        }
        FAIL("no " << end);
        return std::array<double, 12>{};
    };
    const auto platform = find("platform");
    const auto rod = find("rod_1a");
    // The rod's frame: its Z down the rod (the world's Y is up: the robot's Z), 850 mm to its foot by the platform.
    const double foot[3] = {rod[3] + rod[2] * 850, rod[7] + rod[6] * 850, rod[11] + rod[10] * 850};
    const double gap = std::hypot(std::hypot(foot[0] - (platform[3] + 60), foot[1] - platform[7]), foot[2] - platform[11]);
    CHECK(gap == Catch::Approx(35.0).margin(0.05));  // half the rod gap across the platform's cross bar
    const json target = call(server, "robot_target", {{"name", "Main"}, {"point", "P"}, {"position", {150, 450, -100}}, {"normal", {0, 1, 0}}, {"spin", 45}});
    INFO(target.dump());
    CHECK(target["axes"]["P"].size() == 4);
    const json program = call(server, "robot_program", {{"name", "Main"}, {"points", {{{"name", "H"}, {"axes", {30, 30, 30, 0}}}}},
                                                         {"steps", {{{"type", "PTP"}, {"point", "H"}}, {{"type", "LIN"}, {"point", "P"}, {"speed", 1000}},
                                                                    {{"type", "PTP"}, {"point", "H"}}}}});
    CHECK(program["ok"].get<bool>());
    CHECK(call(server, "motion_study", {{"program", "Main"}, {"collisions", true}})["collisions"].empty());
    const json files = call(server, "robot_program_export", {{"name", "Main"}, {"folder", (folder / "out").string()}});
    CHECK(files["format"] == "rapid");  // by its maker
    std::error_code cleanup;
    std::filesystem::remove_all(folder, cleanup);  // a file still held open on Windows: left for the temp folder
}

TEST_CASE("camera and camera_image: a vision system's picture, depth, point cloud and the parts it finds") {
    Server server;
    const std::filesystem::path folder = std::filesystem::temp_directory_path() / "ctrl3d_mcp_camera";
    std::filesystem::remove_all(folder);
    std::filesystem::create_directories(folder);
    {
        std::ofstream stl(folder / "block.stl");
        stl << "solid b\n";
        const int faces[12][3] = {{0, 2, 1}, {1, 2, 3}, {4, 5, 6}, {5, 7, 6}, {0, 1, 4}, {1, 5, 4}, {2, 6, 3}, {3, 6, 7}, {0, 4, 2}, {2, 4, 6}, {1, 3, 5}, {3, 7, 5}};
        for (const auto& f : faces) {
            stl << "facet normal 0 0 0\nouter loop\n";
            for (int k : f) stl << "vertex " << (k & 1 ? 40 : -40) << " " << (k & 2 ? 80 : 0) << " " << (k & 4 ? 40 : -40) << "\n";
            stl << "endloop\nendfacet\n";
        }
        stl << "endsolid b\n";
    }
    call(server, "new_assembly", {{"name", "Cell"}});
    const json added = call(server, "add_component", {{"path", (folder / "block.stl").string()}, {"position", {200, 0, -100}}});
    const auto id = added.contains("id") ? added["id"].get<std::uint64_t>() : added["components"].back()["id"].get<std::uint64_t>();
    call(server, "set_component", {{"id", id}, {"name", "Block"}, {"color", "#2060C0"}});
    callExpectingToolError(server, "set_component", {{"id", id}, {"color", "blue"}});
    callExpectingToolError(server, "camera", {{"name", "C"}, {"mount", "Nothing"}});
    const json cams = call(server, "camera", {{"name", "Top"}, {"position", {200, 1000, -100}}, {"target", {200, 0, -100}}, {"depth", true}, {"width", 320},
                                              {"height", 240}});
    CHECK(cams["cameras"].size() == 1);
    const json shot = call(server, "camera_image", {{"name", "Top"}, {"path", (folder / "top.png").string()}, {"depth", (folder / "depth.png").string()},
                                                     {"points", (folder / "cloud.ply").string()}});
    INFO(shot.dump());
    REQUIRE(shot["seen"].size() == 1);
    CHECK(shot["seen"][0]["name"] == "Block");
    CHECK(shot["seen"][0]["centre"][0].get<double>() == Catch::Approx(200).margin(1));
    CHECK(shot["seen"][0]["centre"][2].get<double>() == Catch::Approx(-100).margin(1));
    CHECK(shot["seen"][0]["high"][1].get<double>() == Catch::Approx(80).margin(0.5));
    CHECK(std::filesystem::file_size(folder / "top.png") > 1000);
    CHECK(std::filesystem::file_size(folder / "depth.png") > 1000);
    CHECK(std::filesystem::file_size(folder / "cloud.ply") > 1000);
    callExpectingToolError(server, "camera_image", {{"name", "Nobody"}});
    call(server, "camera", {{"name", "Top"}, {"remove", true}});
    CHECK(call(server, "camera", json::object())["cameras"].empty());
    std::error_code cleanup;
    std::filesystem::remove_all(folder, cleanup);  // a file still held open on Windows: left for the temp folder
}

TEST_CASE("a feeder of copies, an outfeed the robot puts parts on, PLACE and HOME through MCP") {
    Server server;
    const std::filesystem::path folder = std::filesystem::temp_directory_path() / "ctrl3d_mcp_feeder";
    std::filesystem::remove_all(folder);
    std::filesystem::create_directories(folder);
    {
        std::ofstream stl(folder / "part.stl");
        stl << "solid b\n";
        const int faces[12][3] = {{0, 2, 1}, {1, 2, 3}, {4, 5, 6}, {5, 7, 6}, {0, 1, 4}, {1, 5, 4}, {2, 6, 3}, {3, 6, 7}, {0, 4, 2}, {2, 4, 6}, {1, 3, 5}, {3, 7, 5}};
        for (const auto& f : faces) {
            stl << "facet normal 0 0 0\nouter loop\n";
            for (int k : f) stl << "vertex " << (k & 1 ? 40 : -40) << " " << (k & 2 ? 80 : 0) << " " << (k & 4 ? 40 : -40) << "\n";
            stl << "endloop\nendfacet\n";
        }
        stl << "endsolid b\n";
    }
    call(server, "new_assembly", {{"name", "Cell"}});
    call(server, "place_robot", {{"id", "kuka_kr6_r900_sixx"}, {"folder", (folder / "robots").string()}});
    const json a = call(server, "add_component", {{"path", (folder / "part.stl").string()}, {"position", {550, 300, -1000}}});
    const auto id = a.contains("id") ? a["id"].get<std::uint64_t>() : a["components"].back()["id"].get<std::uint64_t>();
    call(server, "set_component", {{"id", id}, {"name", "Part"}});
    const json belts = call(server, "conveyor", {{"name", "In"}, {"parts", {"Part"}}, {"copies", 2}, {"feed", 1.0}, {"direction", {0, 0, 1}},
                                                  {"speed", 400}, {"travel", 955}, {"output", 1}, {"sensor", 1}});
    CHECK(belts["conveyors"][0]["parts"].size() == 3);
    CHECK(belts["conveyors"][0]["feed"] == 1.0);
    call(server, "conveyor", {{"name", "Out"}, {"direction", {-1, 0, 0}}, {"speed", 300}, {"travel", 800}, {"output", 1}, {"start", {0, 250, 450}}});
    call(server, "robot_program", {{"name", "Main"}, {"tool", {0, 0, 150, 0, 0, 0}}, {"points", {{{"name", "HOME"}, {"axes", {0, -90, 90, 0, 90, 0}}}}},
                                   {"steps", {{{"type", "PTP"}, {"point", "HOME"}}}}});
    call(server, "robot_target", {{"name", "Main"}, {"point", "PU"}, {"position", {550, 520, -45}}, {"normal", {0, 1, 0}}});
    call(server, "robot_target", {{"name", "Main"}, {"point", "PK"}, {"position", {550, 380, -45}}, {"normal", {0, 1, 0}}});
    call(server, "robot_target", {{"name", "Main"}, {"point", "OU"}, {"position", {0, 470, 450}}, {"normal", {0, 1, 0}}});
    call(server, "robot_target", {{"name", "Main"}, {"point", "OK"}, {"position", {0, 335, 450}}, {"normal", {0, 1, 0}}});
    json steps = {{{"type", "HOME"}}, {{"type", "OUT"}, {"output", 1}}};
    for (const char* part : {"Part", "Part.1"}) {
        steps.push_back({{"type", "WAITIN"}, {"input", 1}});
        steps.push_back({{"type", "PTP"}, {"point", "PU"}});
        steps.push_back({{"type", "LIN"}, {"point", "PK"}});
        steps.push_back({{"type", "GRIP"}, {"part", part}});
        steps.push_back({{"type", "LIN"}, {"point", "PU"}});
        steps.push_back({{"type", "PTP"}, {"point", "OU"}});
        steps.push_back({{"type", "LIN"}, {"point", "OK"}});
        steps.push_back({{"type", "RELEASE"}});
        steps.push_back({{"type", "LIN"}, {"point", "OU"}});
    }
    steps.push_back({{"type", "PLACE"}, {"part", "Part.2"}, {"pose", {-300, 0, -500, 0, 0, 0}}});
    steps.push_back({{"type", "HOME"}});
    callExpectingToolError(server, "robot_program", {{"name", "Main"}, {"steps", {{{"type", "PLACE"}, {"part", "Part"}}}}});
    const json run = call(server, "robot_program", {{"name", "Main"}, {"steps", steps}});
    INFO(run.dump().substr(0, 600));
    CHECK(run["ok"].get<bool>());
    CHECK(call(server, "motion_study", {{"program", "Main"}, {"collisions", true}})["collisions"].empty());
    // Where the parts end: the two on the outfeed carried to its end, the third put at its pose.
    call(server, "camera", {{"name", "Top"}, {"position", {0, 3500, 0}}, {"target", {0, 0, 0}}, {"fov", 70}, {"width", 400}, {"height", 400}});
    const json shot = call(server, "camera_image", {{"name", "Top"}, {"program", "Main"}, {"t", run["duration"].get<double>()}});
    std::map<std::string, std::vector<double>> at;
    for (const auto& s : shot["seen"]) at[s["name"].get<std::string>()] = s["centre"].get<std::vector<double>>();
    REQUIRE(at.count("Part.2"));
    CHECK(at["Part.2"][0] == Catch::Approx(-300).margin(10));
    CHECK(at["Part.2"][2] == Catch::Approx(-500).margin(10));
    REQUIRE(at.count("Part"));
    CHECK(at["Part"][0] < -300.0);  // carried along the outfeed (-X) from where it was let go at 0
    CHECK(at["Part"][2] == Catch::Approx(450).margin(15));
    std::error_code cleanup;
    std::filesystem::remove_all(folder, cleanup);  // a file still held open on Windows: left for the temp folder
}

TEST_CASE("gravity in a robot program: a part let go in the air falls onto the table under it") {
    Server server;
    const std::filesystem::path folder = std::filesystem::temp_directory_path() / "ctrl3d_mcp_gravity";
    std::filesystem::remove_all(folder);
    std::filesystem::create_directories(folder);
    const auto box = [&](const std::string& name, const double lo[3], const double hi[3]) {
        std::ofstream stl(folder / name);
        stl << "solid b\n";
        const int faces[12][3] = {{0, 2, 1}, {1, 2, 3}, {4, 5, 6}, {5, 7, 6}, {0, 1, 4}, {1, 5, 4}, {2, 6, 3}, {3, 6, 7}, {0, 4, 2}, {2, 4, 6}, {1, 3, 5}, {3, 7, 5}};
        for (const auto& f : faces) {
            stl << "facet normal 0 0 0\nouter loop\n";
            for (int k : f) stl << "vertex " << (k & 1 ? hi[0] : lo[0]) << " " << (k & 2 ? hi[1] : lo[1]) << " " << (k & 4 ? hi[2] : lo[2]) << "\n";
            stl << "endloop\nendfacet\n";
        }
        stl << "endsolid b\n";
    };
    const double tl[3] = {350, 0, 200}, th[3] = {750, 180, 600}, pl[3] = {-40, 0, -40}, ph[3] = {40, 80, 40};
    box("table.stl", tl, th);
    box("part.stl", pl, ph);
    call(server, "new_assembly", {{"name", "Cell"}});
    call(server, "place_robot", {{"id", "kuka_kr6_r900_sixx"}, {"folder", (folder / "robots").string()}});
    call(server, "add_component", {{"path", (folder / "table.stl").string()}});
    const json a = call(server, "add_component", {{"path", (folder / "part.stl").string()}, {"position", {550, 180, -300}}});
    const auto id = a.contains("id") ? a["id"].get<std::uint64_t>() : a["components"].back()["id"].get<std::uint64_t>();
    call(server, "set_component", {{"id", id}, {"name", "Part"}});
    call(server, "robot_program", {{"name", "Main"}, {"tool", {0, 0, 100, 0, 0, 0}}});
    call(server, "robot_target", {{"name", "Main"}, {"point", "PICK"}, {"position", {550, 260, -300}}, {"normal", {0, 1, 0}}});
    call(server, "robot_target", {{"name", "Main"}, {"point", "HIGH"}, {"position", {550, 460, 400}}, {"normal", {0, 1, 0}}});  // 200 mm over the table
    const json run = call(server, "robot_program", {{"name", "Main"},
                                                     {"steps", {{{"type", "PTP"}, {"point", "PICK"}}, {{"type", "GRIP"}, {"part", "Part"}},
                                                                {{"type", "PTP"}, {"point", "HIGH"}}, {{"type", "RELEASE"}}, {{"type", "WAIT"}, {"seconds", 0.5}}}}});
    CHECK(run["ok"].get<bool>());
    call(server, "camera", {{"name", "Side"}, {"position", {550, 300, 2000}}, {"target", {550, 300, 400}}, {"up", {0, 1, 0}}, {"fov", 40}});
    const json shot = call(server, "camera_image", {{"name", "Side"}, {"program", "Main"}, {"t", run["duration"].get<double>()}});
    double top = -1;
    for (const auto& seen : shot["seen"]) {
        if (seen["name"] == "Part") top = seen["high"][1].get<double>();
    }
    CHECK(top == Catch::Approx(260).margin(1));  // on the table (180) and 80 high, not 200 over it
    std::error_code cleanup;
    std::filesystem::remove_all(folder, cleanup);  // a file still held open on Windows: left for the temp folder
}

TEST_CASE("motion_sizing sizes a drive train over a move") {
    Server server;
    const json elements = {{{"tag", "-M1"}, {"type", "motor"}, {"kind", "servo"}, {"params", {{"n", 3000}, {"P", 0.75}, {"nN", 3000}, {"J", 0.0002}}}},
                           {{"tag", "-W1"}, {"type", "screw"}, {"from", "-M1"}, {"params", {{"lead", 10}, {"eta", 1}}}},
                           {{"tag", "-R1"}, {"type", "linear load"}, {"from", "-W1"}, {"params", {{"m", 100}, {"mu", 0}}}}};
    const std::string csv = (std::filesystem::temp_directory_path() / "ctrl3d_sizing.csv").string();
    const json s = call(server, "motion_sizing", {{"elements", elements}, {"distance", 100}, {"speed", 0.5}, {"accel", 5}, {"back", false},
                                                  {"dwell", 0}, {"samples", 20}, {"csv", csv}});
    INFO(s.dump());
    CHECK(s["element"] == "-R1");
    CHECK(s["motor"]["peakTorque"].get<double>() == Catch::Approx(1.424).margin(0.002));
    CHECK(s["motor"]["peakSpeed"].get<double>() == Catch::Approx(3000.0));
    CHECK(s["elements"].size() == 3);
    CHECK(s["samples"].size() >= 20);
    CHECK(std::filesystem::exists(csv));
    std::filesystem::remove(csv);
    CHECK(callExpectingToolError(server, "motion_sizing", {{"name", "None"}})["content"][0]["text"].get<std::string>().find("No motion model") != std::string::npos);
}

TEST_CASE("a linear axis with sensors; sensors reads them from the geometry; sensor_axis checks an axis") {
    Server server;
    const std::filesystem::path folder = std::filesystem::temp_directory_path() / "ctrl3d_sensors";
    std::filesystem::remove_all(folder);
    std::filesystem::create_directories(folder);
    CHECK(call(server, "sensors", {{"types", true}})["types"].size() == 8);
    call(server, "new_assembly", {{"name", "Axis"}});
    const json made = call(server, "linear_axis", {{"name", "X"}, {"size", 20}, {"stroke", 300}, {"sensors", true}, {"folder", folder.string()}});
    INFO(made["sensors"].dump());
    CHECK(made["sensors"]["sensors"].size() == 3);
    CHECK(made["sensors"]["warnings"].empty());
    const json read = call(server, "sensors", {{"signals", true}});
    INFO(read.dump());
    REQUIRE(read["count"].get<int>() == 3);
    CHECK(read["sensors"][0]["tag"] == "-B1");
    CHECK(read["sensors"][0]["role"] == "limit-");
    CHECK(read["sensors"][0]["signals"][0]["name"] == "B1_limit_minus");
    if (made["model"]["exactKernel"].get<bool>()) {
        // At the start of its stroke the flag is over the home sensor only.
        CHECK_FALSE(read["sensors"][0]["on"].get<bool>());
        CHECK(read["sensors"][1]["on"].get<bool>());
        CHECK(read["sensors"][1]["material"] == "steel");
        CHECK(read["sensors"][1]["distance"].get<double>() == Catch::Approx(1.0).margin(0.05));
        CHECK_FALSE(read["sensors"][2]["on"].get<bool>());
    }
    const json axis = call(server, "sensor_axis", {{"axis", "X"}, {"position", -10.0}, {"from", 100.0}, {"to", -15.0}});
    CHECK(axis["on"]["-B1"].get<bool>());
    CHECK(axis["edges"].size() == 2);
    const json mine = call(server, "sensor_axis", {{"name", "Z"},
                                                   {"soft", {0, 200}},
                                                   {"hard", {-10, 210}},
                                                   {"speed", 0.5},
                                                   {"sensors", {{{"role", "limit+"}, {"at", 230}, {"gap", 2}, {"type", "limit"}}}},
                                                   {"keep", true}});
    CHECK(mine["kept"].get<bool>());
    CHECK(mine["sensors"][0]["type"] == "limit");
    // Through a motion: the carriage leaves home - its sensor goes off on the way, from the geometry.
    call(server, "set_joints", {{"values", {{{"id", 1}, {"value", 0}}}}});
    call(server, "save_pose", {{"seconds", 1}});
    call(server, "set_joints", {{"values", {{{"id", 1}, {"value", 200}}}}});
    call(server, "save_pose", {{"seconds", 2}});
    const json study = call(server, "motion_study", {{"poses", true}, {"sensors", true}});
    INFO(study.dump().substr(0, 800));
    REQUIRE(study["sensors"].size() == 3);
    if (made["model"]["exactKernel"].get<bool>()) {
        const json& home = study["sensors"][1];
        CHECK(home["tag"] == "-B2");
        CHECK(home["start"].get<bool>());
        CHECK_FALSE(home["end"].get<bool>());
        REQUIRE(home["edges"].size() == 2);
        CHECK_FALSE(home["edges"][1]["on"].get<bool>());
        CHECK(home["edges"][1]["t"].get<double>() > 0.0);  // on the way: 17 mm of the 200
        CHECK(home["edges"][1]["t"].get<double>() < 1.0);
    }
    std::error_code cleanup;
    std::filesystem::remove_all(folder, cleanup);  // a file still held open on Windows: left for the temp folder
}

TEST_CASE("motion solves a drive train, keeps it in the assembly, draws its schematic") {
    Server server;
    const std::filesystem::path folder = std::filesystem::temp_directory_path() / "ctrl3d_motion";
    std::filesystem::remove_all(folder);
    std::filesystem::create_directories(folder);
    CHECK(call(server, "motion", {{"types", true}})["types"].size() == 11);
    call(server, "piping_part", {{"kind", "drive_gearbox"}, {"choice", {{"size", "80"}, {"ratio", "5"}}}});
    call(server, "save_document", {{"path", (folder / "gearbox.ctrl3d").string()}});
    call(server, "new_assembly", {{"name", "Line"}});
    call(server, "add_component", {{"path", (folder / "gearbox.ctrl3d").string()}, {"name", "Gearbox"}});
    const json solved = call(server, "motion", {{"name", "Drive"},
                                                {"elements", json::array({json{{"type", "motor"}, {"params", {{"P", 1.5}, {"n", 1450}}}},
                                                                          json{{"component", "Gearbox"}, {"from", "-M1"}},
                                                                          json{{"type", "rotary load"}, {"from", "-G1"}, {"params", {{"M", 40}}}}})}});
    INFO(solved.dump());
    REQUIRE(solved["problems"].empty());
    CHECK(solved["elements"][1]["tag"] == "-G1");
    CHECK(solved["elements"][1]["kind"] == "planetary");
    CHECK(solved["elements"][1]["out"]["speed"].get<double>() == Catch::Approx(290.0));
    CHECK(solved["kept"] == true);
    // Solved again from what is kept, then drawn.
    CHECK(call(server, "motion", {{"name", "Drive"}})["elements"].size() == 3);
    const json drawn = call(server, "motion_schematic", {{"path", (folder / "drive.ctrl3ddrw").string()}});
    CHECK(drawn["model"] == "Drive");
    CHECK(std::filesystem::exists(folder / "drive.ctrl3ddrw"));
    std::error_code cleanup;
    std::filesystem::remove_all(folder, cleanup);  // a file still held open on Windows: left for the temp folder
}

TEST_CASE("a sheet's own lines, lettering and dimension settings over its standard, kept in its file") {
    ctrl3d::core::Sheet sheet;
    sheet.standard = ctrl3d::core::DrawingStandard::ISO;
    const auto standard = sheet.style();
    sheet.frameWidth = 1.0;
    sheet.captionHeight = 5.0;
    sheet.arrowLength = 4.5;
    sheet.extensionGap = 2.0;
    sheet.textPlacement = 2;
    const auto own = sheet.style();
    CHECK(own.frame == Catch::Approx(1.0));
    CHECK(own.captionHeight == Catch::Approx(5.0));
    CHECK(own.arrowLength == Catch::Approx(4.5));
    CHECK(own.arrowHalfWidth == Catch::Approx(standard.arrowHalfWidth * 4.5 / standard.arrowLength));
    CHECK(own.extensionGap == Catch::Approx(2.0));
    CHECK_FALSE(own.textAlongLine);
    ctrl3d::core::Drawing drawing;
    drawing.sheets = {sheet};
    ctrl3d::core::Document document(ctrl3d::core::DocumentType::Drawing, "Styled");
    document.setDrawing(drawing);
    const auto path = (std::filesystem::temp_directory_path() / "ctrl3d_styled.ctrl3ddrw").string();
    std::string error;
    REQUIRE(ctrl3d::io::save(document, path, error));
    ctrl3d::core::Document loaded(ctrl3d::core::DocumentType::Drawing, "");
    REQUIRE(ctrl3d::io::load(path, loaded, error));
    const auto& back = loaded.drawing().sheets.front();
    CHECK(back.frameWidth == Catch::Approx(1.0));
    CHECK(back.arrowLength == Catch::Approx(4.5));
    CHECK(back.textPlacement == 2);
    std::filesystem::remove(path);
}

TEST_CASE("robot_target: an arm configuration asked for, every one that reaches listed; KUKA S and T, ABB cfx, FANUC config") {
    Server server;
    const std::filesystem::path folder = std::filesystem::temp_directory_path() / "ctrl3d_mcp_config";
    std::filesystem::remove_all(folder);
    call(server, "new_assembly", {{"name", "Cell"}});
    call(server, "place_robot", {{"id", "kuka_kr6_r900_sixx"}, {"folder", (folder / "robots").string()}});
    call(server, "robot_program", {{"name", "Main"}, {"tool", {0, 0, 100, 0, 0, 0}}});
    const json a = call(server, "robot_target", {{"name", "Main"}, {"point", "P1"}, {"position", {500, 300, 100}}, {"normal", {0, 1, 0}}, {"config", "front, elbow up, no flip"}});
    CHECK(a["config"] == "front, elbow up, no flip");
    REQUIRE(a["configs"].size() >= 2);
    const json b = call(server, "robot_target", {{"name", "Main"}, {"point", "P2"}, {"position", {500, 300, 100}}, {"normal", {0, 1, 0}}, {"config", "flip"}});
    CHECK(b["config"] == "front, elbow up, flip");
    CHECK(b["axes"]["P2"][4].get<double>() < 0);
    const json run = call(server, "robot_program", {{"name", "Main"}, {"steps", {{{"type", "PTP"}, {"point", "P1"}}, {{"type", "LIN"}, {"point", "P2"}}}}});
    CHECK(run["ok"].get<bool>());
    const auto read = [](const std::string& path) {
        std::ifstream in(path);
        return std::string((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    };
    std::string dat, mod, ls;
    const json krl = call(server, "robot_program_export", {{"name", "Main"}, {"format", "krl"}, {"folder", (folder / "krl").string()}});
    const json rapid = call(server, "robot_program_export", {{"name", "Main"}, {"format", "rapid"}, {"folder", (folder / "rapid").string()}});
    const json tp = call(server, "robot_program_export", {{"name", "Main"}, {"format", "tp"}, {"folder", (folder / "tp").string()}});
    for (const auto& f : krl["files"]) {
        if (f.get<std::string>().ends_with(".dat")) dat = read(f.get<std::string>());
    }
    for (const auto& f : rapid["files"]) mod += read(f.get<std::string>());
    for (const auto& f : tp["files"]) ls += read(f.get<std::string>());
    INFO(dat + mod + ls);
    CHECK(dat.find(",S 6,T ") != std::string::npos);  // elbow up, axis 5 negative
    CHECK(mod.find(",1],[") != std::string::npos);    // cfx 1: axis 5 negative
    CHECK(ls.find("'F U T") != std::string::npos);
    std::error_code cleanup;
    std::filesystem::remove_all(folder, cleanup);  // a file still held open on Windows: left for the temp folder
}

TEST_CASE("robot_target: Cartesian targets in a work frame follow it when it moves") {
    Server server;
    const std::filesystem::path folder = std::filesystem::temp_directory_path() / "ctrl3d_mcp_frames";
    std::filesystem::remove_all(folder);
    call(server, "new_assembly", {{"name", "Cell"}});
    call(server, "place_robot", {{"id", "kuka_kr6_r900_sixx"}, {"folder", (folder / "robots").string()}});
    call(server, "robot_program", {{"name", "Main"}, {"tool", {0, 0, 100, 0, 0, 0}}, {"bases", {{{"name", "Fixture"}, {"frame", {450, -100, 200, 0, 0, 0}}}}}});
    // The tool pointing down, 20 mm over the fixture's corner and 50 mm along its X.
    call(server, "robot_target", {{"name", "Main"}, {"point", "A"}, {"frame", "Fixture"}, {"pose", {0, 0, 20, 0, 180, 0}}});
    call(server, "robot_target", {{"name", "Main"}, {"point", "B"}, {"frame", "Fixture"}, {"pose", {50, 0, 20, 0, 180, 0}}});
    json run = call(server, "robot_program", {{"name", "Main"}, {"steps", {{{"type", "PTP"}, {"point", "A"}}, {{"type", "LIN"}, {"point", "B"}, {"base", "Fixture"}}}}});
    REQUIRE(run["ok"].get<bool>());
    REQUIRE(run["points"].size() == 2);
    CHECK(run["points"][0]["frame"] == "Fixture");
    CHECK(run["points"][0]["pose"][0].get<double>() == Catch::Approx(450).margin(0.05));
    CHECK(run["points"][0]["pose"][2].get<double>() == Catch::Approx(220).margin(0.05));
    // The fixture measured again: 30 mm further out, turned 90 degrees about Z.
    run = call(server, "robot_program", {{"name", "Main"}, {"bases", {{{"name", "Fixture"}, {"frame", {480, -100, 200, 90, 0, 0}}}}}});
    REQUIRE(run["ok"].get<bool>());
    CHECK(run["points"][0]["pose"][0].get<double>() == Catch::Approx(480).margin(0.05));
    CHECK(run["points"][1]["pose"][0].get<double>() == Catch::Approx(480).margin(0.05));   // its X along the robot's Y now
    CHECK(run["points"][1]["pose"][1].get<double>() == Catch::Approx(-50).margin(0.05));
    CHECK(run["points"][1]["pose"][2].get<double>() == Catch::Approx(220).margin(0.05));
    // Out of reach: the points keep their axes, a warning says so.
    run = call(server, "robot_program", {{"name", "Main"}, {"bases", {{{"name", "Fixture"}, {"frame", {3000, 0, 0, 0, 0, 0}}}}}});
    CHECK_FALSE(run["ok"].get<bool>());
    CHECK(run["warnings"].dump().find("out of reach where its work frame is now") != std::string::npos);
    std::error_code cleanup;
    std::filesystem::remove_all(folder, cleanup);  // a file still held open on Windows: left for the temp folder
}

TEST_CASE("robot_curve: a whole edge in one click, smooth edges joined; a path from a CSV file in a work frame") {
    Server server;
    const std::filesystem::path folder = std::filesystem::temp_directory_path() / "ctrl3d_mcp_edgecsv";
    std::filesystem::remove_all(folder);
    std::filesystem::create_directories(folder);
    {
        // A round boss: a cylinder r 60, 80 high, 72 sides, standing on Y.
        std::ofstream stl(folder / "boss.stl");
        stl << "solid c\n";
        const int n = 72;
        const double r = 60, h = 80, pi = 3.14159265358979323846;
        const auto v = [&](double a, double y) { return "vertex " + std::to_string(r * std::cos(a)) + " " + std::to_string(y) + " " + std::to_string(r * std::sin(a)) + "\n"; };
        for (int i = 0; i < n; ++i) {
            const double a = 2 * pi * i / n, b = 2 * pi * (i + 1) / n;
            stl << "facet normal 0 0 0\nouter loop\n" << v(a, 0) << v(b, h) << v(b, 0) << "endloop\nendfacet\n";
            stl << "facet normal 0 0 0\nouter loop\n" << v(a, 0) << v(a, h) << v(b, h) << "endloop\nendfacet\n";
            stl << "facet normal 0 0 0\nouter loop\nvertex 0 " << h << " 0\n" << v(b, h) << v(a, h) << "endloop\nendfacet\n";
            stl << "facet normal 0 0 0\nouter loop\nvertex 0 0 0\n" << v(a, 0) << v(b, 0) << "endloop\nendfacet\n";
        }
        stl << "endsolid c\n";
    }
    call(server, "new_assembly", {{"name", "Cell"}});
    call(server, "place_robot", {{"id", "kuka_kr6_r900_sixx"}, {"folder", (folder / "robots").string()}});
    call(server, "add_component", {{"path", (folder / "boss.stl").string()}, {"position", {550, 0, 0}}});
    call(server, "robot_program", {{"name", "Main"}, {"tool", {0, 0, 100, 0, 0, 0}}});
    // One click on the top edge: the whole circle round.
    const json ring = call(server, "robot_curve", {{"edge", {610, 80, 0}}, {"spacing", 10}, {"approach", 30}});
    INFO(ring.dump().substr(0, 400));
    CHECK(ring["ok"].get<bool>());
    CHECK(ring["length"].get<double>() == Catch::Approx(2 * 3.14159265358979323846 * 60).epsilon(0.01));
    // This mesh's circle is one edge already: the same with 'tangent' false.
    const json piece = call(server, "robot_curve", {{"edge", {610, 80, 0}}, {"tangent", false}, {"approach", 30}});
    CHECK(piece["length"].get<double>() == Catch::Approx(ring["length"].get<double>()).margin(0.01));
    // A CSV in a work frame over the boss: a line 100 mm along its X, the tool down its Z.
    call(server, "robot_program", {{"name", "Main"}, {"bases", {{{"name", "Top"}, {"frame", {500, 0, 80, 0, 0, 0}}}}}});
    {
        std::ofstream csv(folder / "line.csv");
        csv << "x;y;z\n0;0;0\n50;0;0\n100;0;0\n";
    }
    const json line = call(server, "robot_curve", {{"csv", (folder / "line.csv").string()}, {"frame", "Top"}, {"spacing", 25}, {"approach", 30}});
    INFO(line.dump().substr(0, 600));
    CHECK(line["ok"].get<bool>());
    CHECK(line["length"].get<double>() == Catch::Approx(100).margin(0.01));
    CHECK(line["points"].get<int>() == 7);  // 4 + approach + retract... 5 along the line
    REQUIRE(line["path"].size() == 5);
    // The frame's (500, 0, 80) in the robot's base is (500, 80, 0) in the assembly (its Y up).
    CHECK(line["path"][0]["position"][0].get<double>() == Catch::Approx(500).margin(0.01));
    CHECK(line["path"][0]["position"][1].get<double>() == Catch::Approx(80).margin(0.01));
    CHECK(line["path"][0]["normal"][1].get<double>() == Catch::Approx(1).margin(0.01));
    // With normals: used as they are, no resampling.
    {
        std::ofstream csv(folder / "normals.csv");
        csv << "# x y z i j k\n0 0 0 0 0 1\n100 0 0 0 0 1\n";
    }
    const json withNormals = call(server, "robot_curve", {{"csv", (folder / "normals.csv").string()}, {"frame", "Top"}, {"approach", 30}});
    CHECK(withNormals["path"].size() == 2);
    const json bad = rpc(server, "tools/call", {{"name", "robot_curve"}, {"arguments", {{"csv", (folder / "nothing.csv").string()}}}});
    CHECK(bad["result"]["isError"].get<bool>());
    std::error_code cleanup;
    std::filesystem::remove_all(folder, cleanup);  // a file still held open on Windows: left for the temp folder
}

TEST_CASE("robot_points: drilling at points - over each, in, dwell with the spindle on, out; nearest next") {
    Server server;
    const std::filesystem::path folder = std::filesystem::temp_directory_path() / "ctrl3d_mcp_points";
    std::filesystem::remove_all(folder);
    call(server, "new_assembly", {{"name", "Cell"}});
    call(server, "place_robot", {{"id", "kuka_kr6_r900_sixx"}, {"folder", (folder / "robots").string()}});
    call(server, "robot_program", {{"name", "Main"}, {"tool", {0, 0, 150, 0, 0, 0}}});
    const json drill = call(server, "robot_points", {{"points", {{450, 200, -50}, {600, 200, -50}, {460, 200, 50}}},
                                                     {"normal", {0, 1, 0}}, {"depth", 12}, {"approach", 25}, {"dwell", 0.5}, {"output", 3}});
    INFO(drill.dump().substr(0, 600));
    CHECK(drill["ok"].get<bool>());
    CHECK(drill["prefix"] == "H1_");
    CHECK(drill["points"].get<int>() == 6);
    CHECK(drill["steps"].get<int>() == 3 * 6);  // over, in, on, wait, off, out
    const json prog = call(server, "robot_program", {{"name", "Main"}});
    // Nearest next: the third point (460, 50) before the far one (600).
    std::vector<std::string> overs;
    for (const auto& st : prog["steps"]) {
        if (st["point"].get<std::string>().ends_with("_UP") && st["type"] != "PTP" ? true : st["type"] == "PTP") overs.push_back(st["point"]);
    }
    const auto pose = [&](const std::string& name) {
        for (const auto& p : prog["points"]) {
            if (p["name"] == name) return p["pose"];
        }
        return json();
    };
    // H1_2 is the one near the first: (460, 200, 50) in the assembly - in the base x 460, y -50, z 200 - 12 mm in.
    CHECK(pose("H1_2")[0].get<double>() == Catch::Approx(460).margin(0.05));
    CHECK(pose("H1_2")[2].get<double>() == Catch::Approx(188).margin(0.05));
    CHECK(pose("H1_2_UP")[2].get<double>() == Catch::Approx(225).margin(0.05));
    CHECK(pose("H1_3")[0].get<double>() == Catch::Approx(600).margin(0.05));
    // Riveting again from a CSV in the base, order kept.
    {
        std::ofstream csv(folder / "rivets.csv");
        csv << "500 0 150\n520 0 150\n";
    }
    const json rivets = call(server, "robot_points", {{"csv", (folder / "rivets.csv").string()}, {"frame", "base"}, {"order", "given"}});
    CHECK(rivets["prefix"] == "H2_");
    CHECK(rivets["ok"].get<bool>());
    const json none = rpc(server, "tools/call", {{"name", "robot_points"}, {"arguments", {{"holes", {{"min", 5}, {"max", 10}}}}}});
    CHECK(none["result"]["isError"].get<bool>());
    std::error_code cleanup;
    std::filesystem::remove_all(folder, cleanup);  // a file still held open on Windows: left for the temp folder
}

TEST_CASE("robot_program_export: arcs as lines and a long program in parts") {
    Server server;
    const std::filesystem::path folder = std::filesystem::temp_directory_path() / "ctrl3d_mcp_split";
    std::filesystem::remove_all(folder);
    call(server, "new_assembly", {{"name", "Cell"}});
    call(server, "place_robot", {{"id", "kuka_kr6_r900_sixx"}, {"folder", (folder / "robots").string()}});
    call(server, "robot_program", {{"name", "Main"}, {"tool", {0, 0, 100, 0, 0, 0}}});
    call(server, "robot_target", {{"point", "A"}, {"pose", {600, 0, 400, 0, 180, 0}}});
    call(server, "robot_target", {{"point", "B"}, {"pose", {500, 100, 400, 0, 180, 0}}});
    call(server, "robot_target", {{"point", "C"}, {"pose", {400, 0, 400, 0, 180, 0}}});
    json steps = json::array();
    steps.push_back({{"type", "PTP"}, {"point", "A"}});
    steps.push_back({{"type", "CIRC"}, {"via", "B"}, {"point", "C"}, {"speed", 100}});
    for (int k = 0; k < 6; ++k) steps.push_back({{"type", "PTP"}, {"point", k % 2 ? "A" : "C"}});
    REQUIRE(call(server, "robot_program", {{"name", "Main"}, {"steps", steps}})["ok"].get<bool>());
    const json out = call(server, "robot_program_export", {{"name", "Main"}, {"format", "rapid"}, {"folder", (folder / "rapid").string()}, {"arc_tolerance", 0.2}, {"max_steps", 20}});
    INFO(out.dump());
    std::string all;
    for (const auto& f : out["files"]) {
        std::ifstream in(f.get<std::string>());
        all += std::string((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    }
    CHECK(all.find("MoveC") == std::string::npos);
    CHECK(all.find("C_ARC1") != std::string::npos);
    CHECK(all.find("Main_2") != std::string::npos);  // called
    CHECK(out["notes"].dump().find("cut into") != std::string::npos);
    std::error_code cleanup;
    std::filesystem::remove_all(folder, cleanup);  // a file still held open on Windows: left for the temp folder
}

TEST_CASE("robot_cycle reports each step's time and share; collision_map leaves pairs out of the checks") {
    Server server;
    const std::filesystem::path folder = std::filesystem::temp_directory_path() / "ctrl3d_mcp_cycle";
    std::filesystem::remove_all(folder);
    std::filesystem::create_directories(folder);
    {
        std::ofstream stl(folder / "post.stl");
        stl << "solid b\n";
        const double lo[3] = {380, 0, -40}, hi[3] = {460, 700, 40};
        const int faces[12][3] = {{0, 2, 1}, {1, 2, 3}, {4, 5, 6}, {5, 7, 6}, {0, 1, 4}, {1, 5, 4}, {2, 6, 3}, {3, 6, 7}, {0, 4, 2}, {2, 4, 6}, {1, 3, 5}, {3, 7, 5}};
        for (const auto& f : faces) {
            stl << "facet normal 0 0 0\nouter loop\n";
            for (int k : f) stl << "vertex " << (k & 1 ? hi[0] : lo[0]) << " " << (k & 2 ? hi[1] : lo[1]) << " " << (k & 4 ? hi[2] : lo[2]) << "\n";
            stl << "endloop\nendfacet\n";
        }
        stl << "endsolid b\n";
    }
    call(server, "new_assembly", {{"name", "Cell"}});
    call(server, "place_robot", {{"id", "kuka_kr6_r900_sixx"}, {"folder", (folder / "robots").string()}});
    call(server, "robot_program", {{"name", "Main"}, {"tool", {0, 0, 100, 0, 0, 0}}});
    call(server, "robot_target", {{"point", "A"}, {"pose", {500, -300, 400, 0, 180, 0}}});
    call(server, "robot_target", {{"point", "B"}, {"pose", {500, 300, 400, 0, 180, 0}}});
    const json run = call(server, "robot_program", {{"name", "Main"}, {"steps", {{{"type", "PTP"}, {"point", "A"}}, {{"type", "LIN"}, {"point", "B"}, {"speed", 200}},
                                                                                   {{"type", "WAIT"}, {"seconds", 1.5}}, {{"type", "OUT"}, {"output", 2}}}}});
    REQUIRE(run["ok"].get<bool>());
    const json cycle = call(server, "robot_cycle", {{"name", "Main"}, {"csv", (folder / "cycle.csv").string()}});
    INFO(cycle.dump());
    REQUIRE(cycle["steps"].size() == 4);
    CHECK(cycle["steps"][1]["distance"].get<double>() == Catch::Approx(600).margin(2));
    CHECK(cycle["steps"][1]["seconds"].get<double>() > 3.0);   // 600 mm at 200 mm/s
    CHECK(cycle["steps"][2]["kind"] == "wait");
    CHECK(cycle["waiting"].get<double>() == Catch::Approx(1.5).margin(0.02));
    CHECK(cycle["slowest"][0].get<int>() == 2);
    double shares = 0;
    for (const auto& s : cycle["steps"]) shares += s["share"].get<double>();
    CHECK(shares == Catch::Approx(1.0).margin(0.02));
    CHECK(std::filesystem::exists(folder / "cycle.csv"));
    // A post in the way of the LIN: a collision - until the map leaves it out.
    const json post = call(server, "add_component", {{"path", (folder / "post.stl").string()}});
    call(server, "set_component", {{"id", post.contains("id") ? post["id"] : post["components"].back()["id"]}, {"name", "Post"}});
    const auto hits = [&] {
        const json res = call(server, "motion_study", {{"name", "S"}, {"program", "Main"}, {"collisions", true}});
        return res.value("collisions", json::array()).size();
    };
    CHECK(hits() > 0);
    const json map = call(server, "collision_map", {{"add", json::array({json::array({"R1", "Post"})})}});
    CHECK(map["off"].size() == 1);
    CHECK(map["pairs"].get<int>() == 7);
    CHECK(hits() == 0);
    call(server, "collision_map", {{"remove", json::array({json::array({"Post", "R1"})})}});
    CHECK(hits() > 0);
    const json bad = rpc(server, "tools/call", {{"name", "collision_map"}, {"arguments", {{"add", json::array({json::array({"R1", "Nothing"})})}}}});
    CHECK(bad["result"]["isError"].get<bool>());
    std::error_code cleanup;
    std::filesystem::remove_all(folder, cleanup);  // a file still held open on Windows: left for the temp folder
}

TEST_CASE("robot_gcode: a pocket's G-code in a work frame, the spindle output round the cutting") {
    Server server;
    const std::filesystem::path folder = std::filesystem::temp_directory_path() / "ctrl3d_mcp_gcode";
    std::filesystem::remove_all(folder);
    call(server, "new_assembly", {{"name", "Cell"}});
    call(server, "place_robot", {{"id", "kuka_kr6_r900_sixx"}, {"folder", (folder / "robots").string()}});
    call(server, "robot_program", {{"name", "Main"}, {"tool", {0, 0, 120, 0, 0, 0}}, {"bases", {{{"name", "Stock"}, {"frame", {450, -50, 200, 0, 0, 0}}}}}});
    const std::string gcode = "G90 G21\nG0 X0 Y0 Z10\nM3\nG1 Z-2 F300\nG1 X100 F1200\nG1 Y100\nG2 X0 Y100 I-50 J0\nG1 Y0\nM5\nG0 Z10\n";
    const json g = call(server, "robot_gcode", {{"text", gcode}, {"frame", "Stock"}, {"output", 4}});
    INFO(g.dump().substr(0, 500));
    CHECK(g["ok"].get<bool>());
    CHECK(g["prefix"] == "G1_");
    const json prog = call(server, "robot_program", {{"name", "Main"}});
    int on = 0, off = 0;
    for (const auto& st : prog["steps"]) {
        if (st["type"] == "OUT") (st.value("value", true) ? on : off)++;
    }
    CHECK(on + off == 2);
    // The second point: the plunge, 2 mm under the stock's top at its corner, the tool pointing down.
    json p2;
    for (const auto& p : prog["points"]) {
        if (p["name"] == "G1_2") p2 = p;
    }
    REQUIRE(p2.is_object());
    CHECK(p2["pose"][0].get<double>() == Catch::Approx(450).margin(0.05));
    CHECK(p2["pose"][1].get<double>() == Catch::Approx(-50).margin(0.05));
    CHECK(p2["pose"][2].get<double>() == Catch::Approx(198).margin(0.05));
    const json bad = rpc(server, "tools/call", {{"name", "robot_gcode"}, {"arguments", {{"text", "G1 X0\n"}, {"frame", "Nope"}}}});
    CHECK(bad["result"]["isError"].get<bool>());
    std::error_code cleanup;
    std::filesystem::remove_all(folder, cleanup);  // a file still held open on Windows: left for the temp folder
}

TEST_CASE("robot_curve with a weave: more points, swung across the seam") {
    Server server;
    const std::filesystem::path folder = std::filesystem::temp_directory_path() / "ctrl3d_mcp_weave";
    std::filesystem::remove_all(folder);
    call(server, "new_assembly", {{"name", "Cell"}});
    call(server, "place_robot", {{"id", "kuka_kr6_r900_sixx"}, {"folder", (folder / "robots").string()}});
    call(server, "robot_program", {{"name", "Main"}, {"tool", {0, 0, 100, 0, 0, 0}}});
    const json plain = call(server, "robot_curve", {{"points", {{450, 200, 0}, {550, 200, 0}}}, {"normal", {0, 1, 0}}, {"spacing", 10}, {"approach", 20}});
    const json woven = call(server, "robot_curve", {{"points", {{450, 200, 0}, {550, 200, 0}}}, {"normal", {0, 1, 0}}, {"spacing", 10}, {"approach", 20},
                                                    {"weave", {{"pattern", "zigzag"}, {"amplitude", 4}, {"wavelength", 10}}}});
    INFO(woven.dump().substr(0, 300));
    CHECK(woven["ok"].get<bool>());
    CHECK(woven["points"].get<int>() == 31 + 2);
    CHECK(plain["points"].get<int>() == 11 + 2);
    const json prog = call(server, "robot_program", {{"name", "Main"}});
    double lo = 1e9, hi = -1e9;
    for (const auto& p : prog["points"]) {
        if (p["name"].get<std::string>().rfind("C2_", 0) != 0 || p["name"] == "C2_UP" || p["name"] == "C2_OUT") continue;
        lo = std::min(lo, p["pose"][1].get<double>()), hi = std::max(hi, p["pose"][1].get<double>());
    }
    CHECK(hi - lo == Catch::Approx(8).margin(0.05));  // the base's Y is across the seam (the assembly's Z)
    const json bad = rpc(server, "tools/call", {{"name", "robot_curve"}, {"arguments", {{"points", {{450, 200, 0}, {550, 200, 0}}}, {"weave", {{"pattern", "x"}}}}}});
    CHECK(bad["result"]["isError"].get<bool>());
    std::error_code cleanup;
    std::filesystem::remove_all(folder, cleanup);  // a file still held open on Windows: left for the temp folder
}

TEST_CASE("robot_paint: a raster of passes over a panel, the film's numbers and its picture") {
    Server server;
    const std::filesystem::path folder = std::filesystem::temp_directory_path() / "ctrl3d_mcp_paint";
    std::filesystem::remove_all(folder);
    std::filesystem::create_directories(folder);
    {
        std::ofstream stl(folder / "panel.stl");
        stl << "solid b\n";
        const double lo[3] = {330, 150, -120}, hi[3] = {650, 156, 120};
        const int faces[12][3] = {{0, 2, 1}, {1, 2, 3}, {4, 5, 6}, {5, 7, 6}, {0, 1, 4}, {1, 5, 4}, {2, 6, 3}, {3, 6, 7}, {0, 4, 2}, {2, 4, 6}, {1, 3, 5}, {3, 7, 5}};
        for (const auto& f : faces) {
            stl << "facet normal 0 0 0\nouter loop\n";
            for (int k : f) stl << "vertex " << (k & 1 ? hi[0] : lo[0]) << " " << (k & 2 ? hi[1] : lo[1]) << " " << (k & 4 ? hi[2] : lo[2]) << "\n";
            stl << "endloop\nendfacet\n";
        }
        stl << "endsolid b\n";
    }
    call(server, "new_assembly", {{"name", "Cell"}});
    call(server, "place_robot", {{"id", "kuka_kr6_r900_sixx"}, {"folder", (folder / "robots").string()}});
    const json a = call(server, "add_component", {{"path", (folder / "panel.stl").string()}});
    call(server, "set_component", {{"id", a.contains("id") ? a["id"] : a["components"].back()["id"]}, {"name", "Panel"}});
    call(server, "robot_program", {{"name", "Main"}, {"tool", {0, 0, 150, 0, 0, 0}}, {"bases", {{{"name", "P"}, {"frame", {330, -120, 156, 0, 0, 0}}}}}});
    std::string g = "G90\n";
    for (int k = 0; k < 5; ++k) {
        const double y = 0 + 60 * k;
        g += "G0 X-60 Y" + std::to_string(y) + " Z180\nM3\nG1 X380 F18000\nM5\n";
    }
    REQUIRE(call(server, "robot_gcode", {{"text", g}, {"frame", "P"}, {"output", 1}})["ok"].get<bool>());
    const json paint = call(server, "robot_paint", {{"parts", {"Panel"}}, {"output", 1}, {"rate", 40}, {"wanted", 8}, {"facing", {0, 1, 0}},
                                                    {"image", (folder / "paint.png").string()}});
    INFO(paint.dump());
    CHECK(paint["area"].get<double>() == Catch::Approx(320 * 240).epsilon(1e-6));
    CHECK(paint["mean"].get<double>() > 8.0);
    CHECK(paint["covered"].get<double>() > 0.8);
    CHECK(paint["spraying"].get<double>() > 5.0);
    CHECK(std::filesystem::file_size(folder / "paint.png") > 1000);
    // The gun never on: nothing.
    const json dry = call(server, "robot_paint", {{"parts", {"Panel"}}, {"output", 9}});
    CHECK(dry["maximum"].get<double>() == 0.0);
    std::error_code cleanup;
    std::filesystem::remove_all(folder, cleanup);  // a file still held open on Windows: left for the temp folder
}

TEST_CASE("tool_mechanism: a gripper's fingers close on GRIP and open on RELEASE in the program's timeline") {
    Server server;
    const std::filesystem::path folder = std::filesystem::temp_directory_path() / "ctrl3d_mcp_gripper";
    std::filesystem::remove_all(folder);
    std::filesystem::create_directories(folder);
    const auto box = [&](const std::string& name, double x0, double y0, double z0, double x1, double y1, double z1) {
        std::ofstream stl(folder / name);
        stl << "solid b\n";
        const double lo[3] = {x0, y0, z0}, hi[3] = {x1, y1, z1};
        const int faces[12][3] = {{0, 2, 1}, {1, 2, 3}, {4, 5, 6}, {5, 7, 6}, {0, 1, 4}, {1, 5, 4}, {2, 6, 3}, {3, 6, 7}, {0, 4, 2}, {2, 4, 6}, {1, 3, 5}, {3, 7, 5}};
        for (const auto& f : faces) {
            stl << "facet normal 0 0 0\nouter loop\n";
            for (int k : f) stl << "vertex " << (k & 1 ? hi[0] : lo[0]) << " " << (k & 2 ? hi[1] : lo[1]) << " " << (k & 4 ? hi[2] : lo[2]) << "\n";
            stl << "endloop\nendfacet\n";
        }
        stl << "endsolid b\n";
    };
    box("body.stl", -30, 0, -30, 30, 40, 30);
    box("finger.stl", -5, -40, -10, 5, 0, 10);
    call(server, "new_assembly", {{"name", "Cell"}});
    const json robot = call(server, "place_robot", {{"id", "kuka_kr6_r900_sixx"}, {"folder", (folder / "robots").string()}});
    const json& lastLink = robot["components"].back();
    const auto flangeLink = lastLink.is_object() ? lastLink["id"].get<std::uint64_t>() : lastLink.get<std::uint64_t>();
    const auto idOf = [](const json& a) { return a.contains("id") ? a["id"].get<std::uint64_t>() : a["components"].back()["id"].get<std::uint64_t>(); };
    const auto body = idOf(call(server, "add_component", {{"path", (folder / "body.stl").string()}, {"position", {500, 500, 0}}}));
    const auto left = idOf(call(server, "add_component", {{"path", (folder / "finger.stl").string()}, {"position", {480, 500, 0}}}));
    const auto right = idOf(call(server, "add_component", {{"path", (folder / "finger.stl").string()}, {"position", {520, 500, 0}}}));
    call(server, "add_joint", {{"type", "Revolute"}, {"base", flangeLink}, {"moving", body}, {"point", {500, 500, 0}}, {"direction", {0, 1, 0}}, {"low", 0}, {"high", 0}, {"name", "Mount"}});
    call(server, "add_joint", {{"type", "Prismatic"}, {"base", body}, {"moving", left}, {"point", {480, 500, 0}}, {"direction", {1, 0, 0}}, {"low", 0}, {"high", 15}, {"name", "Finger L"}});
    call(server, "add_joint", {{"type", "Prismatic"}, {"base", body}, {"moving", right}, {"point", {520, 500, 0}}, {"direction", {1, 0, 0}}, {"low", -15}, {"high", 0}, {"name", "Finger R"}});
    const json m = call(server, "tool_mechanism", {{"name", "Gripper"}, {"output", 1}, {"seconds", 0.4},
                                                   {"joints", json::array({{{"joint", "Finger L"}, {"open", 0}, {"closed", 12}}, {{"joint", "Finger R"}, {"open", 0}, {"closed", -12}}})}});
    CHECK(m["mechanisms"].size() == 1);
    call(server, "robot_program", {{"name", "Main"}, {"tool", {0, 0, 100, 0, 0, 0}}});
    call(server, "robot_target", {{"point", "A"}, {"pose", {500, 0, 500, 0, 180, 0}}});
    const json run = call(server, "robot_program", {{"name", "Main"}, {"steps", {{{"type", "PTP"}, {"point", "A"}}, {{"type", "WAIT"}, {"seconds", 1}},
                                                                                   {{"type", "GRIP"}, {"part", ""}}, {{"type", "WAIT"}, {"seconds", 1}},
                                                                                   {{"type", "RELEASE"}}, {{"type", "WAIT"}, {"seconds", 1}}}}});
    REQUIRE(run["ok"].get<bool>());
    const auto finger = [&](double t, const std::string& name) {
        const json s = call(server, "motion_study", {{"program", "Main"}, {"at", t}});
        for (const auto& j : s["at"]["joints"]) {
            if (j["name"] == name) return j["value"].get<double>();
        }
        return -999.0;
    };
    const double gripAt = run["steps"][2]["start"].get<double>();
    const double releaseAt = run["steps"][4]["start"].get<double>();
    CHECK(finger(gripAt - 0.2, "Finger L") == Catch::Approx(0).margin(0.01));
    CHECK(finger(gripAt + 0.8, "Finger L") == Catch::Approx(12).margin(0.01));
    CHECK(finger(gripAt + 0.8, "Finger R") == Catch::Approx(-12).margin(0.01));
    CHECK(finger(releaseAt + 0.9, "Finger L") == Catch::Approx(0).margin(0.01));
    CHECK(call(server, "tool_mechanism", {{"name", "Gripper"}, {"remove", true}})["mechanisms"].empty());
    const json bad = rpc(server, "tools/call", {{"name", "tool_mechanism"}, {"arguments", {{"name", "X"}, {"joints", json::array({{{"joint", "Nope"}}})}}}});
    CHECK(bad["result"]["isError"].get<bool>());
    std::error_code cleanup;
    std::filesystem::remove_all(folder, cleanup);  // a file still held open on Windows: left for the temp folder
}

TEST_CASE("signal_bus: generated from an axis with sensors and its drive, addressed, written and read back") {
    Server server;
    const std::filesystem::path folder = std::filesystem::temp_directory_path() / "ctrl3d_mcp_bus";
    std::filesystem::remove_all(folder);
    std::filesystem::create_directories(folder);
    call(server, "new_assembly", {{"name", "Axis"}});
    call(server, "linear_axis", {{"name", "X"}, {"size", 20}, {"stroke", 300}, {"sensors", true}, {"folder", folder.string()}});
    call(server, "motion", {{"name", "X drive"},
                            {"elements", json::array({{{"tag", "-M1"}, {"type", "motor"}, {"kind", "servo"}, {"params", {{"n", 3000}, {"P", 0.4}, {"nN", 3000}, {"J", 0.00004}}}},
                                                      {{"tag", "-W1"}, {"type", "screw"}, {"from", "-M1"}, {"params", {{"lead", 5}, {"eta", 0.9}}}},
                                                      {{"tag", "-R1"}, {"type", "linear load"}, {"from", "-W1"}, {"params", {{"m", 20}, {"mu", 0.05}}}}})}});
    const json gen = call(server, "signal_bus", {{"generate", true}, {"assign", {"s7", "codesys", "modbus"}}});
    INFO(gen.dump().substr(0, 600));
    CHECK(gen["count"].get<int>() == 3 + 7);
    CHECK(gen["problems"].empty());
    std::map<std::string, json> by;
    for (const auto& s : gen["signals"]) by[s["name"].get<std::string>()] = s;
    REQUIRE(by.count("B2_home"));
    CHECK(by["B2_home"]["address"]["s7"] == "%I0.1");
    CHECK(by["M1_ControlWord"]["direction"] == "output");
    CHECK(by["M1_ControlWord"]["address"]["s7"] == "%QW0");
    // A comment by hand survives the next generation.
    call(server, "signal_bus", {{"set", json::array({{{"name", "B2_home"}, {"comment", "Reference X"}}})}});
    const json again = call(server, "signal_bus", {{"generate", true}});
    for (const auto& s : again["signals"]) {
        if (s["name"] == "B2_home") CHECK(s["comment"] == "Reference X");
    }
    for (const char* f : {"tia.xlsx", "io.xml", "io.csv"}) {
        call(server, "signal_bus", {{"export", {{"path", (folder / f).string()}}}});
        CHECK(std::filesystem::file_size(folder / f) > 100);
    }
    call(server, "signal_bus", {{"export", {{"path", (folder / "io.json").string()}, {"format", "ctrl32"}}}});
    call(server, "signal_bus", {{"export", {{"path", (folder / "plc.yaml").string()}, {"host", "10.0.0.5"}, {"port", 1503}}}});
    {
        std::ifstream f(folder / "plc.yaml");
        const std::string y((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
        CHECK(y.find("ip: 10.0.0.5, port: 1503") != std::string::npos);
        CHECK(y.find("M1_ControlWord := 31;") != std::string::npos);
    }
    // Read back into a new assembly: the TIA table's addresses come in.
    call(server, "new_assembly", {{"name", "Other"}});
    const json in = call(server, "signal_bus", {{"import", (folder / "tia.xlsx").string()}});
    CHECK(in["count"].get<int>() == 10);
    bool found = false;
    for (const auto& s : in["signals"]) {
        if (s["name"] == "M1_ControlWord") found = s["address"]["s7"] == "%QW0" && s["type"] == "WORD";
    }
    CHECK(found);
    const json xml = call(server, "signal_bus", {{"import", (folder / "io.xml").string()}});
    CHECK(xml["count"].get<int>() == 10);
    std::error_code cleanup;
    std::filesystem::remove_all(folder, cleanup);
}

TEST_CASE("virtual_drive: a CiA 402 drive brought up and moved by control words, the axis's joint going with it") {
    Server server;
    const std::filesystem::path folder = std::filesystem::temp_directory_path() / "ctrl3d_mcp_vdrive";
    std::filesystem::remove_all(folder);
    std::filesystem::create_directories(folder);
    call(server, "new_assembly", {{"name", "Axis"}});
    call(server, "linear_axis", {{"name", "X"}, {"size", 20}, {"stroke", 300}, {"folder", folder.string()}});
    const json steps = json::array({{{"cw", 6}, {"seconds", 0.01}},
                                    {{"cw", 7}, {"seconds", 0.01}},
                                    {{"cw", 15}, {"mode", 6}, {"seconds", 0.01}},
                                    {{"cw", 31}, {"mode", 6}, {"seconds", 0.01}},  // homing where it stands
                                    {{"cw", 15}, {"mode", 1}, {"seconds", 0.01}},
                                    {{"cw", 31}, {"mode", 1}, {"target", 150000}, {"seconds", 0.01}},
                                    {{"cw", 15}, {"mode", 1}, {"target", 150000}, {"seconds", 1.5}}});
    const json run = call(server, "virtual_drive", {{"setup", {{"max_speed", 200}, {"accel", 1000}, {"low", 0}, {"high", 300}}}, {"steps", steps},
                                                    {"joint", "X"}, {"poses", true}});
    INFO(run.dump());
    REQUIRE(run["steps"].size() == 7);
    CHECK(run["steps"][0]["state"] == "Ready to switch on");
    CHECK(run["steps"][2]["state"] == "Operation enabled");
    CHECK(run["steps"][3]["homed"].get<bool>());
    CHECK(run["steps"][5]["status"].get<int>() & 0x1000);  // set-point acknowledged
    CHECK(run["steps"][6]["actual_position"].get<int>() == 150000);
    CHECK(run["steps"][6]["status"].get<int>() & 0x0400);  // target reached
    CHECK(run["poses"].get<int>() > 20);
    const json at = call(server, "motion_study", {{"poses", true}, {"at", 1.6}});
    double x = -1;
    for (const auto& j : at["at"]["joints"]) {
        if (j["name"] == "X") x = j["value"].get<double>();
    }
    CHECK(x == Catch::Approx(150).margin(0.5));
    // PROFIdrive: STW1 and NSOLL.
    const json pd = call(server, "virtual_drive", {{"profidrive", true}, {"setup", {{"reference_speed", 1000}, {"max_speed", 1000}, {"accel", 5000}}},
                                                   {"steps", json::array({{{"cw", 0x47E}, {"seconds", 0.01}}, {{"cw", 0x47F}, {"velocity", 0x2000}, {"seconds", 0.5}}})}});
    CHECK(pd["steps"][1]["actual_velocity"].get<int>() == 0x2000);
    std::error_code cleanup;
    std::filesystem::remove_all(folder, cleanup);
}

TEST_CASE("commissioning: the PLC's Modbus writes bring up the drive and move the axis; its sensors and status read back") {
    Server server;
    const std::filesystem::path folder = std::filesystem::temp_directory_path() / "ctrl3d_mcp_commission";
    std::filesystem::remove_all(folder);
    std::filesystem::create_directories(folder);
    call(server, "new_assembly", {{"name", "Axis"}});
    const json made = call(server, "linear_axis", {{"name", "X"}, {"size", 20}, {"stroke", 300}, {"sensors", true}, {"folder", folder.string()}});
    call(server, "motion", {{"name", "X drive"},
                            {"elements", json::array({{{"tag", "-M1"}, {"type", "motor"}, {"kind", "servo"}, {"params", {{"n", 3000}, {"P", 0.4}, {"nN", 3000}, {"J", 0.00004}}}},
                                                      {{"tag", "-W1"}, {"type", "screw"}, {"from", "-M1"}, {"params", {{"lead", 5}, {"eta", 0.9}}}},
                                                      {{"tag", "-R1"}, {"type", "linear load"}, {"from", "-W1"}, {"params", {{"m", 20}, {"mu", 0.05}}}}})}});
    call(server, "signal_bus", {{"generate", true}, {"assign", {"modbus"}}});
    json sensors = json::array();
    const json bus = call(server, "signal_bus", json::object());
    for (const auto& s : bus["signals"]) {
        if (s["type"] == "BOOL" && s["direction"] == "input") sensors.push_back(s["name"]);
    }
    REQUIRE(sensors.size() == 3);
    json readList = sensors;
    readList.push_back("M1_StatusWord");
    readList.push_back("M1_ActualPosition");
    const json script = json::array({{{"read", readList}},
                                     {{"write", {{"M1_ControlWord", 6}}}, {"run", 0.01}},
                                     {{"write", {{"M1_ControlWord", 7}}}, {"run", 0.01}},
                                     {{"write", {{"M1_ControlWord", 15}, {"M1_ModesOfOperation", 1}}}, {"run", 0.01}},
                                     {{"read", readList}},
                                     {{"write", {{"M1_TargetPosition", 290000}, {"M1_ControlWord", 31}}}, {"run", 0.01}},
                                     {{"write", {{"M1_ControlWord", 15}}}, {"run", 3.0}},
                                     {{"read", readList}}});
    const json run = call(server, "commissioning", {{"drives", json::array({{{"prefix", "M1"}, {"joint", "X"}, {"max_speed", 200}, {"accel", 1000}}})},
                                                    {"script", script}, {"keep", true}});
    INFO(run.dump());
    CHECK(run["problems"].empty());
    REQUIRE(run["reads"].size() == 3);
    CHECK((run["reads"][1]["values"]["M1_StatusWord"].get<int>() & 0x6F) == 0x27);  // operation enabled
    CHECK(run["reads"][2]["values"]["M1_ActualPosition"].get<int>() == 290000);
    CHECK(run["reads"][2]["values"]["M1_StatusWord"].get<int>() & 0x0400);
    if (made["model"]["exactKernel"].get<bool>()) {
        // The home sensor saw the carriage go: on at the start, off at the end.
        CHECK(run["reads"][0]["values"]["B2_home"].get<bool>());
        CHECK_FALSE(run["reads"][2]["values"]["B2_home"].get<bool>());
    }
    CHECK(run["drives"][0]["state"] == "Operation enabled");
    // An input of the PLC cannot be written by it.
    const json bad = rpc(server, "tools/call", {{"name", "commissioning"}, {"arguments", {{"script", json::array({{{"write", {{"M1_StatusWord", 1}}}}})}}}});
    CHECK(bad["result"]["isError"].get<bool>());
    std::error_code cleanup;
    std::filesystem::remove_all(folder, cleanup);
}

TEST_CASE("gcode: a program moves an axis's joint, line by line; travel beyond the joint said; a study and a video run it") {
    Server server;
    const std::filesystem::path folder = std::filesystem::temp_directory_path() / "ctrl3d_mcp_gcode";
    std::filesystem::remove_all(folder);
    std::filesystem::create_directories(folder);
    call(server, "new_assembly", {{"name", "Axis"}});
    call(server, "linear_axis", {{"name", "X"}, {"size", 20}, {"stroke", 300}, {"folder", folder.string()}});
    const json r = call(server, "gcode", {{"text", "G21 G90\nG0 X10\nG1 X200 F6000\nG4 P0.5\nG1 X350\nM30\n"},
                                          {"axes", json::array({{{"axis", "X"}, {"joint", "X"}, {"speed", 200}, {"accel", 2000}, {"mass", 10}}})},
                                          {"line", 3}});
    INFO(r.dump());
    CHECK(r["problems"].empty());
    CHECK(r["moves"].get<int>() == 4);
    CHECK(r["dwell_time"].get<double>() == Catch::Approx(0.5));
    REQUIRE(r["overtravel"].size() == 1);
    CHECK(r["overtravel"][0].get<std::string>().find("line 5: X") == 0);
    CHECK(r["axes"][0]["travel"][1].get<double>() == 300.0);
    CHECK(r["axes"][0]["force"].get<double>() == Catch::Approx(20.0).margin(0.5));
    CHECK(r["at_line"]["axes"]["X"].get<double>() == Catch::Approx(200.0).margin(1e-6));
    CHECK(r["at_line"]["joints"][0]["value"].get<double>() == Catch::Approx(200.0).margin(1e-6));
    CHECK(r["kept"].get<bool>());
    // The kept job reads back and runs as a study: the joint at the end, the line in each frame.
    const json again = call(server, "gcode", {{"keep", false}});
    CHECK(again["duration"].get<double>() == Catch::Approx(r["duration"].get<double>()));
    const json study = call(server, "motion_study", {{"gcode", "G-code"}, {"at", 100.0}, {"collisions", true}});
    INFO(study.dump().substr(0, 600));
    CHECK(study["duration"].get<double>() == Catch::Approx(r["duration"].get<double>()));
    CHECK(study["at"]["line"].get<int>() == 5);
    double x = -1;
    for (const auto& j : study["at"]["joints"]) {
        if (j["name"] == "X") x = j["value"].get<double>();
    }
    CHECK(x == Catch::Approx(300.0));  // the joint holds at its limit
    CHECK(study["collisions"].empty());
    const json bad = rpc(server, "tools/call", {{"name", "gcode"}, {"arguments", {{"text", "G1 X10"}, {"dialect", "heidenhain"}}}});
    CHECK(bad["result"]["isError"].get<bool>());
    std::error_code cleanup;
    std::filesystem::remove_all(folder, cleanup);
}

TEST_CASE("gear: a pair designed and rated, its shifts fitted to a centre distance, files and a feature made") {
    Server server;
    const std::filesystem::path folder = std::filesystem::temp_directory_path() / "ctrl3d_mcp_gear";
    std::filesystem::remove_all(folder);
    std::filesystem::create_directories(folder);
    const json r = call(server, "gear", {{"gear", {{"module", 2}, {"teeth", 19}, {"width", 25}, {"thinning", 0.05}}},
                                         {"mate", {{"module", 2}, {"teeth", 43}, {"width", 25}, {"thinning", 0.05}}},
                                         {"centre_distance", 63}, {"fit", true}, {"torque", 60}, {"speed", 1400},
                                         {"dxf", (folder / "pinion.dxf").string()},
                                         {"assembly", (folder / "pair.ctrl3dasm").string()}});
    INFO(r.dump());
    CHECK(r["rating"]["problems"].empty());
    CHECK(r["rating"]["centre_distance"].get<double>() == Catch::Approx(63.0));
    CHECK(r["shift_sum"].get<double>() > 0.4);
    CHECK(r["gear"]["undercut"] == false);
    CHECK(r["rating"]["load"]["contact_safety"][0].get<double>() > 1.0);
    CHECK(r["files"].size() == 4);  // the two gears, the frame, the assembly
    CHECK(r["train"]["joints"][1]["driver"] == "Pinion");
    CHECK(r["train"]["joints"][1]["ratio"].get<double>() == Catch::Approx(-19.0 / 43.0));
    {
        // The assembly turns: the wheel follows the pinion.
        call(server, "open_document", {{"path", (folder / "pair.ctrl3dasm").string()}});
        const json moved = call(server, "set_joints", {{"values", {{{"id", 1}, {"value", 86.0}}}}});
        INFO(moved.dump());
        REQUIRE(moved["joints"].size() == 2);
        CHECK(moved["joints"][1]["value"].get<double>() == Catch::Approx(-38.0));
    }
    CHECK(std::filesystem::file_size(folder / "pinion.dxf") > 10000);
    CHECK(r["table"][0][0] == "Normal module mn");
    const json set = call(server, "gear", {{"planetary", {{"sun", 20}, {"planet", 16}, {"ring", 52}, {"planets", 3}, {"module", 1}}}});
    CHECK(set["planetary"]["ratio"].get<double>() == Catch::Approx(3.6));
    CHECK(set["planetary"]["problems"].empty());
    const json turning = call(server, "gear", {{"planetary", {{"sun", 20}, {"planet", 16}, {"ring", 52}, {"planets", 3}, {"module", 1}, {"held", "carrier"}}},
                                               {"assembly", (folder / "planetary.ctrl3dasm").string()}});
    CHECK(turning["train"]["ratio"].get<double>() == Catch::Approx(-52.0 / 20.0));
    CHECK(turning["train"]["joints"].size() == 5);
    CHECK(turning["files"].size() == 6);  // sun, ring, planet, frame, carrier, the assembly
    const json badHeld = rpc(server, "tools/call", {{"name", "gear"}, {"arguments", {{"planetary", {{"held", "planet"}}}}}});
    CHECK(badHeld["result"]["isError"].get<bool>());
    // Added to the open part as a feature.
    call(server, "new_document", json::object());
    const json added = call(server, "gear", {{"gear", {{"teeth", 31}, {"helix_angle", 15}}}, {"add", true}});
    CHECK(added["feature"]["type"] == "Gear");
    // The body: a keyway by DIN 6885, hubs on both sides, a recessed web with holes, a set screw.
    const json body = call(server, "gear", {{"gear", {{"module", 2}, {"teeth", 48}, {"width", 24}, {"bore", 25},
                                                      {"shaft", "keyway"}, {"hub", "both"}, {"web", true},
                                                      {"web_holes", 6}, {"set_screw", 6}, {"bore_chamfer", 1}}}});
    CHECK(body["gear"]["body"]["shaft"].get<std::string>().find("DIN 6885 8 x 7") != std::string::npos);
    CHECK(body["gear"]["problem"].get<std::string>().empty());
    const json spline = call(server, "gear", {{"gear", {{"module", 2}, {"teeth", 56}, {"bore", 32}, {"shaft", "spline-iso14"}}}});
    CHECK(spline["gear"]["body"]["shaft"].get<std::string>().find("ISO 14 - 8 x 32 x 36") != std::string::npos);
    // A straight bevel pair: the mate takes the kind, each the other's teeth.
    const json bevelPair = call(server, "gear", {{"gear", {{"kind", "bevel"}, {"module", 3}, {"teeth", 20}, {"width", 18}}},
                                                 {"mate", {{"teeth", 40}, {"width", 18}}}, {"torque", 50}, {"speed", 1000}});
    CHECK(bevelPair["rating"]["problems"].empty());
    CHECK(bevelPair["rating"]["ratio"].get<double>() == Catch::Approx(2.0));
    CHECK(bevelPair["gear"]["tip"].get<double>() == Catch::Approx(65.3666).margin(1e-3));
    CHECK(bevelPair["table"][5][1] == "26.5651°");
    // A spiral one: the mate takes the other hand; the overlap carries the contact.
    const json spiralPair = call(server, "gear", {{"gear", {{"kind", "bevel"}, {"module", 3}, {"teeth", 20}, {"width", 18},
                                                             {"helix_angle", 35}}},
                                                  {"mate", {{"teeth", 40}, {"width", 18}}}, {"torque", 50}, {"speed", 1000}});
    CHECK(spiralPair["rating"]["problems"].empty());
    CHECK(spiralPair["rating"]["overlap_ratio"].get<double>() > 1.0);
    // A worm and its wheel: the mate takes the kind, the starts, q; the pair rates efficiency.
    const json wormPair = call(server, "gear", {{"gear", {{"kind", "worm"}, {"module", 2}, {"teeth", 2}, {"width", 60}}},
                                                {"mate", {{"teeth", 40}, {"width", 14}}}, {"torque", 3}, {"speed", 1450}});
    CHECK(wormPair["rating"]["problems"].empty());
    CHECK(wormPair["rating"]["worm"]["wear_safety"].get<double>() > 1.0);  // a bronze wheel unless told
    CHECK(wormPair["rating"]["worm"]["power_loss"].get<double>() > 0.0);
    CHECK(wormPair["rating"]["centre_distance"].get<double>() == Catch::Approx(50.0));
    CHECK(wormPair["rating"]["worm"]["efficiency"].get<double>() > 0.7);
    CHECK_FALSE(wormPair["rating"]["worm"]["self_locking"].get<bool>());
    const json badShaft = rpc(server, "tools/call", {{"name", "gear"}, {"arguments", {{"gear", {{"shaft", "oval"}}}}}});
    CHECK(badShaft["result"]["isError"].get<bool>());
    // The gear table on a drawing of the pinion of the pair, its values linked to the part's properties.
    std::string pinion;
    for (const json& f : r["files"]) {
        const std::string name = f.is_string() ? f.get<std::string>() : f.value("path", std::string());
        if (name.size() > 7 && name.substr(name.size() - 7) == ".ctrl3d") {
            pinion = name;
            break;
        }
    }
    REQUIRE_FALSE(pinion.empty());
    if (added.value("model", json::object()).value("exactKernel", false)) {  // a drawing shows bodies only with the exact kernel
    call(server, "new_drawing", {{"model", pinion}});
    const json gt = call(server, "gear_table", json::object());
    REQUIRE(gt["sheets"][0]["tables"].size() == 1);
    const json gearTable = gt["sheets"][0]["tables"][0];
    CHECK(gearTable["cells"].size() > 10);
    CHECK(gearTable["box"][0].get<double>() > 200.0);  // the upper right corner of an A3
    const std::string gearDxf = (folder / "pinion_drawing.dxf").string();
    call(server, "export_drawing", {{"path", gearDxf}});
    {
        std::ifstream in(gearDxf);
        const std::string text((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
        CHECK(text.find("Gear data") != std::string::npos);
        CHECK(text.find("Normal module mn") != std::string::npos);
    }
    }
    call(server, "new_document", json::object());
    const json bad = rpc(server, "tools/call", {{"name", "gear"}, {"arguments", {{"gear", {{"kind", "hypoid"}}}}}});
    CHECK(bad["result"]["isError"].get<bool>());
    std::error_code cleanup;
    std::filesystem::remove_all(folder, cleanup);
}

TEST_CASE("an agent can design a steel hall, its parts and their NC files", "[hall]") {
    Server server;
    for (const char* tool : {"purlin", "wall_rail", "hall_bracing", "tube_joint", "tube_truss", "crane_runway", "beam_on_wall", "steel_stairs", "steel_platform", "portal_frame", "steel_hall"}) {
        INFO(tool);
        const json found = call(server, tool);
        // What the fields start with carries, so a first look is a good one.
        CHECK(found["carries"] == true);
        CHECK(found["worst"].get<double>() <= 1.0);
        CHECK(found["checks"].size() >= 3);
        CHECK(rpc(server, "tools/call", {{"name", tool}, {"arguments", {{"no_such_field", 1}}}}).contains("error"));
    }
    // More snow, more use.
    CHECK(call(server, "portal_frame", {{"snow", 2.5}})["worst"].get<double>() > call(server, "portal_frame")["worst"].get<double>());

    // Round braces on a round chord, their sizes as people write them.
    const json round = call(server, "tube_joint", {{"chord", "CHS 114.3 x 6.3"}, {"brace1", "chs 60.3x4"}, {"brace2", "48.3 x 4"}});
    CHECK(round["fields"]["brace2"] == "48.3 x 4");
    CHECK(call(server, "tube_joint", {{"chord", "CHS 114.3 x 6.3"}, {"brace1", "CHS 60.3 x 4"}})["fields"]["brace2"] == "60.3 x 4");

    // The panel's diagonal stiffeners take part of its shear, thin ones none.
    json corner = {{"size", "330"}, {"column", true}, {"column_size", "240"}, {"inner_rows", 2}, {"haunch_depth", 300}, {"haunch_length", 800}, {"slope", 5}, {"moment", 100}, {"stiffeners", true}, {"ts", 10}, {"as", 5}};
    const json plain = call(server, "end_plate_check", corner);
    corner["diagonal"] = 10;
    const json diagonal = call(server, "end_plate_check", corner);
    CHECK(diagonal["Vwp_Rd"].get<double>() > plain["Vwp_Rd"].get<double>() + 80.0);
    CHECK(diagonal["Mj_Rd"].get<double>() > plain["Mj_Rd"].get<double>());
    corner["diagonal"] = 4;
    CHECK(call(server, "end_plate_check", corner)["Vwp_Rd"].get<double>() == Catch::Approx(plain["Vwp_Rd"].get<double>()));

    if (!call(server, "get_model").value("exactKernel", false)) return;  // the files need the solids
    const auto folder = std::filesystem::temp_directory_path() / "ctrl3d_nc_test";
    std::filesystem::remove_all(folder);
    std::filesystem::create_directories(folder);
    const json made = call(server, "purlin", {{"model_folder", folder.string()}, {"nc", true}});
    REQUIRE(made.contains("model"));
    REQUIRE(made.contains("nc"));
    CHECK(made["nc"]["pieces"].size() == 2);  // the purlin and its cleat
    call(server, "open_document", {{"path", made["model"]}});
    const json files = call(server, "export_nc", {{"folder", (folder / "again").string()}});
    CHECK(files["pieces"].size() >= 2);
    CHECK(std::filesystem::exists(folder / "again" / "pieces.csv"));
    call(server, "new_document", json::object());
    callExpectingToolError(server, "export_nc", {{"folder", (folder / "none").string()}});
    std::error_code cleanup;
    std::filesystem::remove_all(folder, cleanup);
}
