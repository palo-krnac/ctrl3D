// Robots on disk and placed in an assembly.

#include "ctrl3d/io/RobotFiles.h"

#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <sstream>

#include <nlohmann/json.hpp>

namespace ctrl3d::io {

namespace {

using json = nlohmann::json;
namespace fs = std::filesystem;
constexpr double kPi = 3.14159265358979323846;

fs::path pathOf(const std::string& utf8) { return fs::path(std::u8string(utf8.begin(), utf8.end())); }
std::string utf8Of(const fs::path& path) {
    const std::u8string text = path.u8string();
    return std::string(text.begin(), text.end());
}

std::optional<json> readJson(const fs::path& path) {
    std::ifstream in(path);
    if (!in) return std::nullopt;
    try {
        return json::parse(in);
    } catch (...) {
        return std::nullopt;
    }
}

std::array<double, 3> triple(const json& j, std::array<double, 3> fallback) {
    if (!j.is_array() || j.size() < 3) return fallback;
    return {j[0].get<double>(), j[1].get<double>(), j[2].get<double>()};
}

std::string numbers(const core::Transform& t) {
    std::string out;
    char buffer[32];
    for (std::size_t i = 0; i < 12; ++i) {
        std::snprintf(buffer, sizeof buffer, "%.12g", t.m[i]);
        out += (i ? " " : "") + std::string(buffer);
    }
    return out;
}

core::Transform transformFrom(const std::string& text) {
    core::Transform t;
    std::istringstream in(text);
    for (std::size_t i = 0; i < 12; ++i) in >> t.m[i];
    return t;
}

}  // namespace

std::vector<RobotEntry> robotLibrary(const std::string& folder) {
    std::vector<RobotEntry> out;
    const auto entry = [&](const json& j) {
        RobotEntry e;
        e.id = j.value("id", std::string());
        e.maker = j.value("maker", std::string());
        e.name = j.value("name", std::string());
        e.licence = j.value("licence", std::string());
        e.payload = j.value("payload", 0.0);
        e.reach = j.value("reach", 0.0);
        if (!e.id.empty()) out.push_back(e);
    };
    if (const auto index = readJson(pathOf(folder) / "index.json"); index && index->is_array()) {
        for (const json& j : *index) entry(j);
        return out;
    }
    std::error_code ec;
    for (const auto& dir : fs::directory_iterator(pathOf(folder), ec)) {
        if (const auto j = readJson(dir.path() / "robot.json")) entry(*j);
    }
    return out;
}

std::optional<core::robot::RobotModel> loadRobot(const std::string& folder, std::string* error) {
    const auto j = readJson(pathOf(folder) / "robot.json");
    if (!j) {
        if (error) *error = folder + ": no robot.json to read";
        return std::nullopt;
    }
    core::robot::RobotModel r;
    try {
        r.id = j->value("id", std::string());
        r.maker = j->value("maker", std::string());
        r.name = j->value("name", std::string());
        r.licence = j->value("licence", std::string());
        r.source = j->value("source", std::string());
        r.notice = j->value("notice", std::string());
        r.payload = j->value("payload", 0.0);
        r.reach = j->value("reach", 0.0);
        for (const json& l : j->at("links")) {
            r.links.push_back(l.value("name", std::string()));
            r.meshes.push_back(l.value("mesh", std::string()));
        }
        for (const json& x : j->at("joints")) {
            core::robot::RobotJoint k;
            k.name = x.value("name", std::string());
            k.urdf = x.value("urdf", k.name);
            k.revolute = x.value("type", std::string("revolute")) != "prismatic";
            k.parent = x.value("parent", 0);
            k.child = x.value("child", 1);
            k.xyz = triple(x.value("xyz", json()), {0, 0, 0});
            k.rpy = triple(x.value("rpy", json()), {0, 0, 0});
            k.axis = triple(x.value("axis", json()), {0, 0, 1});
            k.low = x.value("low", -180.0);
            k.high = x.value("high", 180.0);
            k.speed = x.value("speed", 0.0);
            if (x.contains("mimic")) {
                k.mimic = x["mimic"].value("joint", -1);
                k.mimicRatio = x["mimic"].value("ratio", 1.0);
                k.mimicOffset = x["mimic"].value("offset", 0.0);
            }
            r.joints.push_back(k);
        }
        if (j->contains("flange") && !(*j)["flange"].is_null()) {
            const json& f = (*j)["flange"];
            r.flangeLink = f.value("link", static_cast<int>(r.links.size()) - 1);
            const auto xyz = triple(f.value("xyz", json()), {0, 0, 0});
            const auto rpy = triple(f.value("rpy", json()), {0, 0, 0});
            r.flange = core::robot::fromRpy(xyz[0], xyz[1], xyz[2], rpy[0], rpy[1], rpy[2]);
        } else {
            r.flangeLink = static_cast<int>(r.links.size()) - 1;
        }
    } catch (const std::exception& e) {
        if (error) *error = folder + ": " + e.what();
        return std::nullopt;
    }
    if (r.links.empty() || r.joints.empty()) {
        if (error) *error = folder + ": the robot has no links or joints";
        return std::nullopt;
    }
    return r;
}

bool saveRobot(const core::robot::RobotModel& r, const std::string& folder, std::string* error) {
    json j;
    j["id"] = r.id;
    j["maker"] = r.maker;
    j["name"] = r.name;
    j["licence"] = r.licence;
    j["source"] = r.source;
    j["notice"] = r.notice;
    j["payload"] = r.payload;
    j["reach"] = r.reach;
    j["up"] = "z";
    json links = json::array();
    for (std::size_t i = 0; i < r.links.size(); ++i) links.push_back({{"name", r.links[i]}, {"mesh", i < r.meshes.size() ? r.meshes[i] : std::string()}});
    j["links"] = links;
    json joints = json::array();
    for (const auto& k : r.joints) {
        json x{{"name", k.name},
               {"urdf", k.urdf},
               {"type", k.revolute ? "revolute" : "prismatic"},
               {"parent", k.parent},
               {"child", k.child},
               {"xyz", {k.xyz[0], k.xyz[1], k.xyz[2]}},
               {"rpy", {k.rpy[0], k.rpy[1], k.rpy[2]}},
               {"axis", {k.axis[0], k.axis[1], k.axis[2]}},
               {"low", k.low},
               {"high", k.high},
               {"speed", k.speed}};
        if (k.mimic >= 0) x["mimic"] = {{"joint", k.mimic}, {"ratio", k.mimicRatio}, {"offset", k.mimicOffset}};
        joints.push_back(x);
    }
    j["joints"] = joints;
    if (r.flangeLink >= 0) {
        const auto rpy = core::robot::toRpy(r.flange);
        j["flange"] = {{"link", r.flangeLink}, {"xyz", {r.flange.m[3], r.flange.m[7], r.flange.m[11]}}, {"rpy", {rpy[0], rpy[1], rpy[2]}}};
    }
    std::error_code ec;
    fs::create_directories(pathOf(folder), ec);
    std::ofstream out(pathOf(folder) / "robot.json");
    out << j.dump(1);
    if (!out) {
        if (error) *error = folder + ": cannot write robot.json";
        return false;
    }
    return true;
}

RosNames rosNamesOf(const core::Document& assembly) {
    RosNames out;
    const auto robots = robotsOf(assembly);
    for (const PlacedRobot& r : robots) {
        const auto model = loadRobot(r.folder);
        if (!model) continue;
        const std::string prefix = robots.size() > 1 ? r.name + "_" : std::string();
        for (std::size_t i = 0; i < r.joints.size() && i < model->joints.size(); ++i) out.joints[r.joints[i]] = prefix + model->joints[i].urdf;
        for (std::size_t i = 0; i < r.links.size() && i < model->links.size(); ++i) out.links[r.links[i]] = prefix + model->links[i];
    }
    return out;
}

core::Transform robotBase(const std::array<double, 3>& position, double turnDegrees) {
    // Turned about the vertical, then Z up to Y up (a turn of -90 degrees about X).
    return core::Transform::translation(position[0], position[1], position[2]) * core::Transform::rotation(0, 1, 0, turnDegrees * kPi / 180.0) *
           core::Transform::rotation(1, 0, 0, -kPi / 2.0);
}

std::string placedRobotText(const PlacedRobot& r) {
    std::ostringstream out;
    out << "robot|" << r.name << "|" << r.id << "\nfolder|" << r.folder << "\nbase|" << numbers(r.base) << "\ntool|" << numbers(r.tool) << "\nlinks|";
    for (std::size_t i = 0; i < r.links.size(); ++i) out << (i ? " " : "") << r.links[i];
    out << "\njoints|";
    for (std::size_t i = 0; i < r.joints.size(); ++i) out << (i ? " " : "") << r.joints[i];
    out << "\n";
    return out.str();
}

std::optional<PlacedRobot> placedRobotFromText(const std::string& text) {
    PlacedRobot r;
    bool named = false;
    std::istringstream in(text);
    for (std::string line; std::getline(in, line);) {
        const auto bar = line.find('|');
        if (bar == std::string::npos) continue;
        const std::string key = line.substr(0, bar), rest = line.substr(bar + 1);
        if (key == "robot") {
            const auto b2 = rest.find('|');
            r.name = rest.substr(0, b2);
            r.id = b2 == std::string::npos ? std::string() : rest.substr(b2 + 1);
            named = true;
        } else if (key == "folder") {
            r.folder = rest;
        } else if (key == "base") {
            r.base = transformFrom(rest);
        } else if (key == "tool") {
            r.tool = transformFrom(rest);
        } else if (key == "links" || key == "joints") {
            std::istringstream ids(rest);
            for (unsigned long long id; ids >> id;) (key == "links" ? r.links : r.joints).push_back(id);
        }
    }
    if (!named) return std::nullopt;
    return r;
}

std::vector<PlacedRobot> robotsOf(const core::Document& assembly) {
    std::vector<PlacedRobot> out;
    for (const auto& [key, value] : assembly.properties()) {
        if (key.rfind(kRobotProperty, 0) != 0) continue;
        if (auto r = placedRobotFromText(value)) out.push_back(*r);
    }
    return out;
}

std::optional<RobotPlacement> placeRobot(const core::Document& assembly, const std::string& folder, const std::string& meshFolder,
                                         const std::string& name, const std::array<double, 3>& position, double turnDegrees, std::string* error) {
    const auto model = loadRobot(folder, error);
    if (!model) return std::nullopt;
    // Its meshes beside the assembly, so that it opens elsewhere.
    std::error_code ec;
    const fs::path target = pathOf(meshFolder) / model->id;
    fs::create_directories(target, ec);
    for (const std::string& mesh : model->meshes) {
        fs::copy_file(pathOf(folder) / mesh, target / mesh, fs::copy_options::overwrite_existing, ec);
        if (ec) {
            if (error) *error = "cannot copy " + mesh + ": " + ec.message();
            return std::nullopt;
        }
    }
    fs::copy_file(pathOf(folder) / "robot.json", target / "robot.json", fs::copy_options::overwrite_existing, ec);
    RobotPlacement out;
    PlacedRobot& placed = out.placed;
    placed.name = name;
    placed.id = model->id;
    placed.folder = utf8Of(target);
    placed.base = robotBase(position, turnDegrees);
    core::ComponentId nextComponent = 1;
    for (const auto& c : assembly.components()) nextComponent = std::max(nextComponent, c.id + 1);
    core::JointId nextJoint = 1;
    for (const auto& j : assembly.joints()) nextJoint = std::max(nextJoint, j.id + 1);
    const auto poses = core::robot::linkPoses(*model, std::vector<double>(model->axes().size(), 0.0));
    for (std::size_t i = 0; i < model->links.size(); ++i) {
        core::Component c;
        c.id = nextComponent++;
        c.name = name + ": " + model->name + " " + model->links[i];
        c.path = utf8Of(target / model->meshes[i]);
        c.placement = placed.base * poses[i];
        c.fixed = i == 0;
        out.components.push_back(c);
        placed.links.push_back(c.id);
    }
    // Its joints, at its zero: each child's origin and axis in the world.
    std::vector<core::JointId> ids;
    for (std::size_t i = 0; i < model->joints.size(); ++i) ids.push_back(nextJoint++);
    for (std::size_t i = 0; i < model->joints.size(); ++i) {
        const auto& rj = model->joints[i];
        const core::Component& base = out.components[static_cast<std::size_t>(rj.parent)];
        const core::Component& moving = out.components[static_cast<std::size_t>(rj.child)];
        const core::Transform frame = moving.placement;
        const auto o = frame.apply({0, 0, 0});
        const auto a = frame.apply({rj.axis[0], rj.axis[1], rj.axis[2]});
        core::Joint j = core::makeJoint(rj.revolute ? core::Joint::Type::Revolute : core::Joint::Type::Prismatic, base, moving, o,
                                        {a[0] - o[0], a[1] - o[1], a[2] - o[2]});
        j.id = ids[i];
        j.name = name + " " + rj.name;
        j.low = rj.low;
        j.high = rj.high;
        if (rj.mimic >= 0 && rj.mimic < static_cast<int>(ids.size())) {
            j.driver = ids[static_cast<std::size_t>(rj.mimic)];
            j.ratio = rj.mimicRatio;
            j.low = -1e9;
            j.high = 1e9;
        }
        out.joints.push_back(j);
        placed.joints.push_back(j.id);
    }
    out.property = std::string(kRobotProperty) + name;
    out.propertyValue = placedRobotText(placed);
    return out;
}

}  // namespace ctrl3d::io
