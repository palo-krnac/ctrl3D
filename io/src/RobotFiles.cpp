// Robots on disk and placed in an assembly.

#include "ctrl3d/io/RobotFiles.h"

#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <set>
#include <sstream>
#include <algorithm>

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
        if (j->contains("delta") && (*j)["delta"].is_object()) {
            const json& d = (*j)["delta"];
            core::robot::DeltaGeometry g;
            g.baseRadius = d.value("baseRadius", g.baseRadius);
            g.platformRadius = d.value("platformRadius", g.platformRadius);
            g.upperArm = d.value("upperArm", g.upperArm);
            g.lowerArm = d.value("lowerArm", g.lowerArm);
            g.rodGap = d.value("rodGap", g.rodGap);
            g.height = d.value("height", g.height);
            g.flangeDrop = d.value("flangeDrop", g.flangeDrop);
            g.fourth = d.value("fourth", g.fourth);
            r.delta = g;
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
    if (r.delta) {
        const auto& d = *r.delta;
        j["delta"] = {{"baseRadius", d.baseRadius}, {"platformRadius", d.platformRadius}, {"upperArm", d.upperArm}, {"lowerArm", d.lowerArm},
                      {"rodGap", d.rodGap},         {"height", d.height},                 {"flangeDrop", d.flangeDrop}, {"fourth", d.fourth}};
    }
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

std::vector<std::pair<core::ComponentId, core::Transform>> robotFreeLinks(const PlacedRobot& robot, const core::robot::RobotModel& model,
                                                                          const std::vector<double>& axes) {
    std::vector<std::pair<core::ComponentId, core::Transform>> out;
    if (!model.delta) return out;
    const auto poses = core::robot::linkPoses(model, axes);
    for (std::size_t i = 4; i < poses.size() && i < robot.links.size(); ++i) out.push_back({robot.links[i], robot.base * poses[i]});
    return out;
}

std::vector<core::robot::CellCamera> camerasOf(const core::Document& assembly) {
    std::vector<core::robot::CellCamera> out;
    for (const auto& [key, value] : assembly.properties()) {
        if (key.rfind(core::robot::kCameraProperty, 0) != 0) continue;
        if (auto c = core::robot::cameraFromText(value)) out.push_back(*c);
    }
    return out;
}

core::robot::CellCamera cameraNow(const core::robot::CellCamera& camera, const std::vector<core::Component>& original,
                                  const std::vector<core::Component>& now) {
    if (camera.mount.empty()) return camera;
    const core::Transform* was = nullptr;
    const core::Transform* is = nullptr;
    for (const auto& c : original) {
        if (c.name == camera.mount) was = &c.placement;
    }
    for (const auto& c : now) {
        if (c.name == camera.mount) is = &c.placement;
    }
    if (!was || !is) return camera;
    const core::Transform move = *is * was->inverse();
    core::robot::CellCamera out = camera;
    out.position = move.apply(camera.position);
    out.target = move.apply(camera.target);
    const auto o = move.apply({0, 0, 0});
    const auto u = move.apply(camera.up);
    out.up = {u[0] - o[0], u[1] - o[1], u[2] - o[2]};
    return out;
}

std::vector<core::robot::Conveyor> conveyorsOf(const core::Document& assembly) {
    std::vector<core::robot::Conveyor> out;
    for (const auto& [key, value] : assembly.properties()) {
        if (key.rfind(core::robot::kConveyorProperty, 0) != 0) continue;
        if (auto c = core::robot::conveyorFromText(value)) out.push_back(*c);
    }
    return out;
}

namespace {

// Where a conveyor's parts go: along its direction to its end stop, through where its first part stands.
struct BeltLine {
    std::array<double, 3> direction{1, 0, 0}, through{0, 0, 0};
    double end = 0.0;  // the end stop, along the direction
};
std::vector<BeltLine> beltLinesOf(const core::Document& assembly) {
    std::vector<BeltLine> out;
    for (const auto& c : conveyorsOf(assembly)) {
        BeltLine line;
        line.direction = c.direction;
        double lead = -1e300;
        bool any = false;
        for (const auto& name : c.parts) {
            for (const auto& comp : assembly.components()) {
                if (comp.name != name) continue;
                const auto& m = comp.placement.m;
                lead = std::max(lead, m[3] * c.direction[0] + m[7] * c.direction[1] + m[11] * c.direction[2]);
                if (!any) line.through = {m[3], m[7], m[11]};
                any = true;
            }
        }
        line.end = any ? lead + c.travel : 0.0;
        if (!any && c.hasStart) {
            line.through = c.start;
            line.end = c.start[0] * c.direction[0] + c.start[1] * c.direction[1] + c.start[2] * c.direction[2] + c.travel;
        }
        out.push_back(line);
    }
    return out;
}

}  // namespace

core::robot::DropOnto dropOntoBelts(const core::Document& assembly, const PlacedRobot& placed, const core::robot::RobotModel& model, const core::Transform& tool) {
    const std::vector<BeltLine> lines = beltLinesOf(assembly);
    if (lines.empty()) return {};
    const std::size_t n = model.axes().size();
    return [lines, placed, model, tool, n](const std::string&, const std::vector<double>& axes) -> std::optional<std::pair<std::size_t, double>> {
        const std::vector<double> arm(axes.begin(), axes.begin() + static_cast<std::ptrdiff_t>(std::min(axes.size(), n)));
        const core::Transform tcp = placed.base * core::robot::flangePose(model, arm) * tool;
        const std::array<double, 3> p{tcp.m[3], tcp.m[7], tcp.m[11]};
        for (std::size_t i = 0; i < lines.size(); ++i) {
            const auto& l = lines[i];
            const std::array<double, 3> d{p[0] - l.through[0], p[1] - l.through[1], p[2] - l.through[2]};
            const double along = d[0] * l.direction[0] + d[1] * l.direction[1] + d[2] * l.direction[2];
            const std::array<double, 3> across{d[0] - along * l.direction[0], d[1] - along * l.direction[1], d[2] - along * l.direction[2]};
            // Above the line its parts go along (the world's Y is up), within a hand's breadth across it, short of the end.
            const double sideways = std::hypot(across[0], across[2]);
            const double s = (p[0] * l.direction[0] + p[1] * l.direction[1] + p[2] * l.direction[2]) - l.end;
            if (across[1] > -20.0 && across[1] < 400.0 && sideways < 120.0 && s < 0.0) return std::pair{i, s};
        }
        return std::nullopt;
    };
}

std::vector<core::robot::ConveyorSetup> conveyorSetups(const core::Document& assembly, std::vector<std::string>* problems) {
    std::vector<core::robot::ConveyorSetup> out;
    for (const auto& c : conveyorsOf(assembly)) {
        core::robot::ConveyorSetup setup;
        setup.name = c.name;
        setup.direction = c.direction;
        setup.speed = c.speed;
        setup.pitch = c.pitch;
        setup.output = c.output;
        setup.sensor = c.sensor;
        // Along the direction: the part farthest on is 'travel' short of the end.
        std::vector<std::pair<std::string, double>> along;
        for (const auto& name : c.parts) {
            const core::Component* found = nullptr;
            for (const auto& comp : assembly.components()) {
                if (comp.name == name) found = &comp;
            }
            if (!found) {
                if (problems) problems->push_back("conveyor " + c.name + ": no part " + name);
                continue;
            }
            const auto& m = found->placement.m;
            along.push_back({name, m[3] * c.direction[0] + m[7] * c.direction[1] + m[11] * c.direction[2]});
        }
        double lead = -1e300;
        for (const auto& [n, a] : along) lead = std::max(lead, a);
        for (const auto& [n, a] : along) setup.parts.push_back({n, a - lead - c.travel});
        setup.feed = c.feed;
        out.push_back(std::move(setup));
    }
    return out;
}

std::vector<core::robot::Program> programsOf(const core::Document& assembly) {
    std::vector<core::robot::Program> out;
    for (const auto& [key, value] : assembly.properties()) {
        if (key.rfind(core::robot::kProgramProperty, 0) != 0) continue;
        if (auto p = core::robot::programFromText(value)) out.push_back(*p);
    }
    return out;
}

std::vector<double> robotAxes(const core::Document& assembly, const PlacedRobot& robot, const core::robot::RobotModel& model) {
    std::vector<double> out;
    for (int k : model.axes()) {
        double v = 0.0;
        if (static_cast<std::size_t>(k) < robot.joints.size()) {
            if (const core::Joint* j = assembly.findJoint(robot.joints[static_cast<std::size_t>(k)])) v = j->value;
        }
        out.push_back(v);
    }
    return out;
}

core::Transform robotBaseNow(const core::Document& assembly, const PlacedRobot& robot) {
    if (!robot.links.empty()) {
        if (const core::Component* c = assembly.findComponent(robot.links.front())) return c->placement;
    }
    return robot.base;
}

namespace {

// A joint's axis in the assembly: a point and a direction (its base component as it stands).
bool worldAxis(const core::Document& assembly, const core::Joint& j, std::array<double, 3>& point, std::array<double, 3>& direction) {
    const core::Component* base = assembly.findComponent(j.base);
    if (!base) return false;
    point = base->placement.apply(j.point);
    const auto o = base->placement.apply({0, 0, 0});
    const auto d = base->placement.apply(j.direction);
    direction = {d[0] - o[0], d[1] - o[1], d[2] - o[2]};
    return true;
}

core::Transform worldMotion(const std::array<double, 3>& p, const std::array<double, 3>& d, bool revolute, double value) {
    const double l = std::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
    if (l < 1e-12) return {};
    if (!revolute) return core::Transform::translation(d[0] / l * value, d[1] / l * value, d[2] / l * value);
    return core::Transform::translation(p[0], p[1], p[2]) * core::Transform::rotation(d[0], d[1], d[2], value * kPi / 180.0) *
           core::Transform::translation(-p[0], -p[1], -p[2]);
}

const core::Joint* jointNamed(const core::Document& assembly, const std::string& name) {
    for (const auto& j : assembly.joints()) {
        if (j.name == name) return &j;
    }
    return nullptr;
}

}  // namespace

std::vector<core::robot::ExternalAxis> externalAxesOf(const core::Document& assembly, const core::robot::Program& program, const PlacedRobot& robot,
                                                      std::string* error) {
    std::vector<core::robot::ExternalAxis> out;
    // The robot's base with every rail at 0.
    core::Transform rails;
    struct World {
        std::array<double, 3> p, d;
        const core::Joint* joint;
        bool rail;
    };
    std::vector<World> world;
    for (const auto& ref : program.externals) {
        const core::Joint* j = jointNamed(assembly, ref.joint);
        World w{{}, {}, j, ref.rail};
        if (!j || !worldAxis(assembly, *j, w.p, w.d)) {
            if (error) *error = "no joint " + ref.joint + " in the assembly";
            return {};
        }
        world.push_back(w);
        if (ref.rail) rails = rails * worldMotion(w.p, w.d, j->type == core::Joint::Type::Revolute, j->value);
    }
    const core::Transform base0 = rails.inverse() * robotBaseNow(assembly, robot);
    const core::Transform toBase = base0.inverse();
    for (const auto& w : world) {
        core::robot::ExternalAxis e;
        e.name = w.joint->name;
        e.revolute = w.joint->type == core::Joint::Type::Revolute;
        e.carriesRobot = w.rail;
        e.point = toBase.apply(w.p);
        const auto o = toBase.apply({0, 0, 0});
        const auto d = toBase.apply(w.d);
        e.direction = {d[0] - o[0], d[1] - o[1], d[2] - o[2]};
        e.low = w.joint->low;
        e.high = w.joint->high;
        out.push_back(e);
    }
    return out;
}

std::vector<double> programAxes(const core::Document& assembly, const core::robot::Program& program, const PlacedRobot& robot,
                                const core::robot::RobotModel& model) {
    auto out = robotAxes(assembly, robot, model);
    for (const auto& ref : program.externals) {
        const core::Joint* j = jointNamed(assembly, ref.joint);
        out.push_back(j ? j->value : 0.0);
    }
    return out;
}

std::optional<core::study::Timeline> programTimeline(const core::Document& assembly, const core::robot::Program& program, double fps,
                                                     core::robot::ProgramRun* runOut, std::string* error, const FallDistance& fall) {
    std::optional<PlacedRobot> placed;
    for (const auto& r : robotsOf(assembly)) {
        if (r.name == program.robot) placed = r;
    }
    if (!placed) {
        if (error) *error = "no robot " + program.robot + " in the assembly";
        return std::nullopt;
    }
    const auto model = loadRobot(placed->folder, error);
    if (!model) return std::nullopt;
    fps = std::clamp(fps, 1.0, 240.0);
    const auto main = model->axes();
    const auto externals = externalAxesOf(assembly, program, *placed, error);
    if (externals.size() != program.externals.size()) return std::nullopt;
    std::vector<std::string> beltProblems;
    const auto belts = conveyorSetups(assembly, &beltProblems);
    const core::robot::DropOnto drop = dropOntoBelts(assembly, *placed, *model, program.tool);
    auto run = core::robot::runProgram(*model, program, programsOf(assembly), programAxes(assembly, program, *placed, *model), std::min(0.01, 1.0 / fps),
                                       externals, belts, drop);
    run.warnings.insert(run.warnings.end(), beltProblems.begin(), beltProblems.end());
    if (runOut) *runOut = run;
    core::study::Timeline line;
    line.duration = run.duration;
    line.problems = run.problems;
    line.warnings = run.warnings;
    line.element = program.name;
    const core::ComponentId holder =
        model->flangeLink >= 0 && static_cast<std::size_t>(model->flangeLink) < placed->links.size() ? placed->links[static_cast<std::size_t>(model->flangeLink)]
                                                                                                    : (placed->links.empty() ? 0 : placed->links.back());
    // Which part is where: carried (on the flange) or put down, from each grip and release on.
    struct Held {
        core::ComponentId part = 0;
        bool held = false;
        core::Transform offset;
    };
    std::vector<Held> parts;
    std::size_t nextEvent = 0;
    // The conveyors' parts where the belts took them; shown and hidden parts.
    const auto componentNamed = [&](const std::string& name) -> const core::Component* {
        for (const auto& c : assembly.components()) {
            if (c.name == name) return &c;
        }
        return nullptr;
    };
    // A part whose first show or hide is a show starts hidden.
    std::vector<std::pair<std::string, std::vector<std::pair<double, bool>>>> shows;
    for (const auto& e : run.events) {
        if (e.type != core::robot::StepType::Show && e.type != core::robot::StepType::Hide) continue;
        auto it = std::find_if(shows.begin(), shows.end(), [&](const auto& x) { return x.first == e.part; });
        if (it == shows.end()) {
            shows.push_back({e.part, {}});
            it = shows.end() - 1;
        }
        it->second.push_back({e.t, e.type == core::robot::StepType::Show});
    }
    // The tool's mechanisms: their joints and the values between open and closed.
    std::vector<std::pair<core::robot::ToolMechanism, std::vector<std::pair<core::JointId, std::pair<double, double>>>>> mechanisms;
    for (const auto& m : toolMechanismsOf(assembly)) {
        std::vector<std::pair<core::JointId, std::pair<double, double>>> js;
        for (const auto& mj : m.joints) {
            if (const core::Joint* j = jointNamed(assembly, mj.joint)) js.push_back({j->id, {mj.open, mj.closed}});
            else run.warnings.push_back("tool mechanism " + m.name + ": no joint " + mj.joint);
        }
        mechanisms.push_back({m, js});
    }
    line.warnings = run.warnings;
    const auto frameValues = [&](double t) {
        core::study::Frame f;
        f.t = t;
        for (const auto& [m, js] : mechanisms) {
            const double c = core::robot::mechanismClosed(m, run.events, t);
            for (const auto& [id, range] : js) f.values.push_back({id, range.first + (range.second - range.first) * c});
        }
        for (const auto& track : run.conveyed) {
            const core::Component* c = componentNamed(track.part);
            if (!c) continue;
            // A feeder's part: there only once fed in (and not after it is hidden again).
            if (!track.shown.empty()) {
                bool there = true;
                for (const auto& [when, on] : track.shown) {
                    if (when <= t + 1e-9) there = on;
                }
                if (!there) f.hidden.push_back(c->id);
            }
            if (track.dropT >= 0.0 && t >= track.dropT - 1e-9) continue;  // put down by the robot: moved from where it was let go
            const double d = (track.dropT >= 0.0 ? std::min(track.at(t), track.at(track.dropT - 1e-6)) : track.at(t)) - track.s0;
            if (std::abs(d) < 1e-9) continue;
            f.carried.push_back({c->id, 0, core::Transform::translation(track.direction[0] * d, track.direction[1] * d, track.direction[2] * d) * c->placement});
        }
        for (const auto& [name, changes] : shows) {
            bool shown = !changes.front().second;
            for (const auto& [when, show] : changes) {
                if (when <= t + 1e-9) shown = show;
            }
            if (const core::Component* c = componentNamed(name); c && !shown) f.hidden.push_back(c->id);
        }
        const auto axes = run.axesAt(t);
        for (std::size_t k = 0; k < main.size() && k < axes.size(); ++k) {
            const auto index = static_cast<std::size_t>(main[k]);
            if (index < placed->joints.size()) f.values.push_back({placed->joints[index], axes[k]});
        }
        for (std::size_t k = 0; k < program.externals.size() && main.size() + k < axes.size(); ++k) {
            if (const core::Joint* j = jointNamed(assembly, program.externals[k].joint)) f.values.push_back({j->id, axes[main.size() + k]});
        }
        // A delta's rods, platform and flange: where its axes put them.
        if (model->delta) {
            const std::vector<double> arm(axes.begin(), axes.begin() + static_cast<std::ptrdiff_t>(std::min(axes.size(), main.size())));
            for (const auto& [id, placement] : robotFreeLinks(*placed, *model, arm)) f.carried.push_back({id, 0, placement});
        }
        return f;
    };
    const auto findPart = [&](const std::string& name) -> const core::Component* {
        for (const auto& c : assembly.components()) {
            if (c.name == name) return &c;
        }
        for (const auto& c : assembly.components()) {
            if (!name.empty() && c.name.find(name) != std::string::npos) return &c;
        }
        return nullptr;
    };
    const int count = static_cast<int>(std::floor(run.duration * fps + 1e-9)) + 1;
    for (int k = 0; k <= count; ++k) {
        const double t = std::min(run.duration, k / fps);
        core::study::Frame f = frameValues(t);
        while (nextEvent < run.events.size() && run.events[nextEvent].t <= t + 1e-9) {
            const auto& e = run.events[nextEvent++];
            if (e.type == core::robot::StepType::Place) {
                // Put somewhere: where it is now moved by the pose, or at the pose.
                const core::Component* part = findPart(e.part);
                if (!part) {
                    line.warnings.push_back("place: no component " + e.part + " in the assembly");
                    continue;
                }
                std::istringstream v(e.text);
                double x = 0, y = 0, z = 0, a = 0, b = 0, c = 0;
                v >> x >> y >> z >> a >> b >> c;
                const core::Transform pose = core::robot::fromRpy(x, y, z, a, b, c);
                core::study::Frame at = frameValues(e.t);
                for (const Held& h : parts) at.carried.push_back({h.part, h.held ? holder : 0, h.offset});
                const auto now = core::study::componentsAt(assembly.components(), assembly.joints(), at);
                core::Transform was = part->placement;
                for (const auto& comp : now) {
                    if (comp.id == part->id) was = comp.placement;
                }
                // Moved: by the pose's shift and its turn about the part's own origin.
                core::Transform turned = pose;
                turned.m[3] = turned.m[7] = turned.m[11] = 0.0;
                const core::Transform placed = e.value ? core::Transform::translation(x, y, z) * core::Transform::translation(was.m[3], was.m[7], was.m[11]) * turned *
                                                             core::Transform::translation(-was.m[3], -was.m[7], -was.m[11]) * was
                                                       : pose;
                auto it = std::find_if(parts.begin(), parts.end(), [&](const Held& h) { return h.part == part->id; });
                if (it == parts.end()) parts.push_back({part->id, false, placed});
                else it->held = false, it->offset = placed;
                continue;
            }
            if (e.type != core::robot::StepType::Grip && e.type != core::robot::StepType::Release) continue;
            // Where everything stands at the event.
            core::study::Frame at = frameValues(e.t);
            for (const Held& h : parts) at.carried.push_back({h.part, h.held ? holder : 0, h.offset});
            const auto now = core::study::componentsAt(assembly.components(), assembly.joints(), at);
            const auto placementOf = [&](core::ComponentId id) {
                for (const auto& c : now) {
                    if (c.id == id) return c.placement;
                }
                return core::Transform{};
            };
            if (e.type == core::robot::StepType::Grip) {
                const core::Component* part = findPart(e.part);
                if (!part) {
                    line.warnings.push_back("grip: no component " + e.part + " in the assembly");
                    continue;
                }
                const core::Transform offset = placementOf(holder).inverse() * placementOf(part->id);
                auto it = std::find_if(parts.begin(), parts.end(), [&](const Held& h) { return h.part == part->id; });
                if (it == parts.end()) {
                    parts.push_back({part->id, true, offset});
                } else {
                    it->held = true;
                    it->offset = offset;
                }
            } else {
                for (Held& h : parts) {
                    if (h.held && (e.part.empty() || findPart(e.part) == nullptr || findPart(e.part)->id == h.part)) {
                        h.offset = placementOf(h.part);
                        h.held = false;
                        if (fall) {
                            // Let go in the air: it falls onto what is under it.
                            const double d = fall(h.part, now);
                            if (d > 0.01) h.offset = core::Transform::translation(0, -d, 0) * h.offset;
                        }
                    }
                }
            }
        }
        for (const Held& h : parts) {
            core::Transform offset = h.offset;
            if (!h.held) {
                // Let go on a belt: it goes on with it.
                const core::Component* c = assembly.findComponent(h.part);
                for (const auto& track : run.conveyed) {
                    if (!c || track.part != c->name || track.dropT < 0.0 || t < track.dropT - 1e-9) continue;
                    const double d = track.at(t) - track.dropS;
                    offset = core::Transform::translation(track.direction[0] * d, track.direction[1] * d, track.direction[2] * d) * h.offset;
                }
            }
            f.carried.push_back({h.part, h.held ? holder : 0, offset});
        }
        line.frames.push_back(std::move(f));
        if (t >= run.duration) break;
    }
    return line;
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
        j.speed = rj.speed;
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

std::vector<std::pair<std::string, std::string>> collisionMapOf(const core::Document& assembly) {
    std::vector<std::pair<std::string, std::string>> out;
    const auto found = assembly.properties().find(kCollisionMapProperty);
    if (found == assembly.properties().end()) return out;
    std::istringstream in(found->second);
    for (std::string line; std::getline(in, line);) {
        const auto a = line.find('|');
        const auto b = a == std::string::npos ? std::string::npos : line.find('|', a + 1);
        if (b == std::string::npos || line.substr(0, a) != "off") continue;
        out.push_back({line.substr(a + 1, b - a - 1), line.substr(b + 1)});
    }
    return out;
}

std::string collisionMapText(const std::vector<std::pair<std::string, std::string>>& off) {
    std::string out;
    for (const auto& [a, b] : off) out += "off|" + a + "|" + b + "\n";
    return out;
}

std::vector<CollisionGroup> collisionGroups(const core::Document& assembly) {
    std::vector<CollisionGroup> out;
    std::set<core::ComponentId> inRobot;
    for (const auto& r : robotsOf(assembly)) {
        CollisionGroup g;
        g.name = r.name;
        g.robot = true;
        g.components = r.links;
        inRobot.insert(r.links.begin(), r.links.end());
        out.push_back(g);
    }
    for (const auto& c : assembly.components()) {
        if (inRobot.count(c.id)) continue;
        out.push_back({c.name, {c.id}, false});
    }
    return out;
}

std::vector<std::pair<core::ComponentId, core::ComponentId>> skippedPairs(const core::Document& assembly) {
    std::set<std::pair<core::ComponentId, core::ComponentId>> out;
    // A gripper's fingers hold the parts the programs grip: touching them is how it works.
    std::vector<core::ComponentId> fingers, gripped;
    for (const auto& m : toolMechanismsOf(assembly)) {
        for (const auto& mj : m.joints) {
            if (const core::Joint* j = jointNamed(assembly, mj.joint)) fingers.push_back(j->moving);
        }
    }
    if (!fingers.empty()) {
        for (const auto& p : programsOf(assembly)) {
            for (const auto& st : p.steps) {
                if (st.type != core::robot::StepType::Grip) continue;
                for (const auto& c : assembly.components()) {
                    if (c.name == st.part) gripped.push_back(c.id);
                }
            }
        }
        for (const auto f : fingers) {
            for (const auto g : gripped) {
                if (f != g) out.insert(std::minmax(f, g));
            }
        }
    }
    const auto map = collisionMapOf(assembly);
    if (map.empty()) return {out.begin(), out.end()};
    const auto groups = collisionGroups(assembly);
    std::vector<core::ComponentId> all;
    for (const auto& c : assembly.components()) all.push_back(c.id);
    const auto ids = [&](const std::string& name) {
        if (name == "*") return all;
        for (const auto& g : groups) {
            if (g.name == name) return g.components;
        }
        std::vector<core::ComponentId> one;
        for (const auto& c : assembly.components()) {
            if (c.name == name) one.push_back(c.id);
        }
        return one;
    };
    for (const auto& [a, b] : map) {
        for (const auto x : ids(a)) {
            for (const auto y : ids(b)) {
                if (x != y) out.insert(std::minmax(x, y));
            }
        }
    }
    return {out.begin(), out.end()};
}

std::vector<core::robot::ToolMechanism> toolMechanismsOf(const core::Document& assembly) {
    std::vector<core::robot::ToolMechanism> out;
    for (const auto& [key, value] : assembly.properties()) {
        if (key.rfind(core::robot::kToolMechanismProperty, 0) != 0) continue;
        if (auto m = core::robot::mechanismFromText(value)) out.push_back(*m);
    }
    return out;
}

}  // namespace ctrl3d::io
