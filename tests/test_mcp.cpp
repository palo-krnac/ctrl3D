#include <cmath>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <filesystem>
#include <fstream>
#include <iterator>
#include <sstream>
#include <string>

#include <nlohmann/json.hpp>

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

TEST_CASE("the toolbox through the server: list, part, standard") {
    Server server;
    const json list = call(server, "toolbox_list");
    REQUIRE(list["kinds"].size() == 38);
    CHECK(list["kinds"][0]["kind"] == "hex_bolt");
    const json washer = call(server, "toolbox_part", {{"kind", "washer"}, {"size", "M8"}, {"standard", "din"}});
    CHECK(washer["document"]["name"] == "DIN 125 - M8");
    callExpectingToolError(server, "toolbox_part", {{"kind", "hex_bolt"}, {"size", "M8"}, {"length", 33}});
    const json pin = call(server, "toolbox_part", {{"kind", "parallel_pin"}, {"size", "6"}, {"length", 30}});
    CHECK(pin["document"]["name"] == "ISO 2338 - 6 x 30");
    if (pin["model"]["exactKernel"].get<bool>()) {
        CHECK(pin["model"]["volume"].get<double>() == Catch::Approx(3.14159265358979 * 9.0 * 30.0));
    }
}
