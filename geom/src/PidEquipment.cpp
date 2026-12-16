// The equipment the routes' lines end at, for the P&ID: the component (not a route's or a rack's)
// whose box holds a run's open end.
#include <algorithm>
#include <filesystem>
#include <cmath>
#include <limits>
#include <map>
#include <set>

#include "ctrl3d/core/Piping.h"
#include "ctrl3d/geom/AssemblyModel.h"
#include "ctrl3d/geom/Collision.h"

namespace ctrl3d::geom {

namespace piping = core::piping;

namespace {

using Vec3 = std::array<double, 3>;

double distanceToSegment(const Vec3& p, const Vec3& a, const Vec3& b) {
    const Vec3 d{b[0] - a[0], b[1] - a[1], b[2] - a[2]};
    const double l2 = d[0] * d[0] + d[1] * d[1] + d[2] * d[2];
    double t = 0.0;
    if (l2 > 1e-12) t = std::clamp(((p[0] - a[0]) * d[0] + (p[1] - a[1]) * d[1] + (p[2] - a[2]) * d[2]) / l2, 0.0, 1.0);
    const Vec3 f{a[0] + d[0] * t - p[0], a[1] + d[1] * t - p[1], a[2] + d[2] * t - p[2]};
    return std::sqrt(f[0] * f[0] + f[1] * f[1] + f[2] * f[2]);
}

}  // namespace

std::vector<piping::PidEquipment> pidEquipment(const core::Document& assembly, const AssemblyResult& built,
                                               const std::vector<piping::PipeRoute>& routes) {
    // The names of what the routes and racks laid: not equipment.
    std::vector<std::string> laid;
    for (const auto& route : routes) laid.push_back(route.name + ": ");
    for (const auto& [key, value] : assembly.properties()) {
        if (key.rfind(piping::kRouteProperty, 0) == 0) laid.push_back(key.substr(std::string(piping::kRouteProperty).size()) + ": ");
        if (key.rfind(piping::kRackProperty, 0) == 0) laid.push_back(key.substr(std::string(piping::kRackProperty).size()) + ": ");
    }
    struct Box {
        std::string name, file;  // the component's name, its file's (a Toolbox part's tells what it is)
        Vec3 low, high;
        double volume;
    };
    std::vector<Box> boxes;
    for (const AssemblyPart& part : built.parts) {
        const core::Component* c = assembly.findComponent(part.component);
        if (c == nullptr || part.vertices == 0) continue;
        if (std::any_of(laid.begin(), laid.end(), [&](const std::string& mark) { return c->name.rfind(mark, 0) == 0; })) continue;
        Box box{c->name, std::filesystem::path(c->path).stem().string(), {1e300, 1e300, 1e300}, {-1e300, -1e300, -1e300}, 0.0};
        for (std::size_t v = part.firstVertex; v < part.firstVertex + part.vertices && 3 * v + 2 < built.mesh.positions.size(); ++v) {
            for (int k = 0; k < 3; ++k) {
                box.low[k] = std::min(box.low[k], static_cast<double>(built.mesh.positions[3 * v + k]));
                box.high[k] = std::max(box.high[k], static_cast<double>(built.mesh.positions[3 * v + k]));
            }
        }
        if (box.low[0] > box.high[0]) continue;
        box.volume = (box.high[0] - box.low[0]) * (box.high[1] - box.low[1]) * (box.high[2] - box.low[2]);
        // Its name without a file's extension (not "Pump 5.5 kW" cut at its decimal point).
        for (const char* ext : {".ctrl3dasm", ".ctrl3d", ".step", ".stp", ".brep", ".brp"}) {
            const std::string e = ext;
            if (box.name.size() > e.size() && box.name.compare(box.name.size() - e.size(), e.size(), e) == 0) {
                box.name.erase(box.name.size() - e.size());
                break;
            }
        }
        boxes.push_back(std::move(box));
    }
    std::vector<piping::PidEquipment> out;
    for (const auto& route : routes) {
        for (std::size_t r = 0; r < route.runs.size(); ++r) {
            const auto& points = route.runs[r].points;
            if (points.size() < 2) continue;
            for (const bool start : {true, false}) {
                const Vec3 end = start ? points.front() : points.back();
                // A branch's start sits on another run: that is its tee, not an end.
                bool onRun = false;
                for (std::size_t o = 0; o < route.runs.size() && start; ++o) {
                    if (o == r) continue;
                    const auto& q = route.runs[o].points;
                    for (std::size_t i = 0; i + 1 < q.size(); ++i) onRun = onRun || distanceToSegment(end, q[i], q[i + 1]) < 1.0;
                }
                if (onRun) continue;
                const Box* best = nullptr;
                for (const Box& box : boxes) {
                    bool inside = true;
                    for (int k = 0; k < 3; ++k) inside = inside && end[k] >= box.low[k] - 25.0 && end[k] <= box.high[k] + 25.0;
                    if (inside && (best == nullptr || box.volume < best->volume)) best = &box;
                }
                if (best == nullptr) continue;
                out.push_back({best->name, piping::equipmentKind(piping::equipmentKind(best->name) != "equipment" ? best->name : best->file), route.name,
                               static_cast<int>(r), start, best->low, best->high});
            }
        }
    }
    return out;
}

std::vector<piping::RouteBox> routeObstacles(const core::Document& assembly, const AssemblyResult& built, const std::string& except) {
    return routeObstacles(assembly, built, except.empty() ? std::vector<std::string>{} : std::vector<std::string>{except});
}

std::vector<piping::RouteBox> routeObstacles(const core::Document& assembly, const AssemblyResult& built,
                                             const std::vector<std::string>& except) {
    std::vector<std::string> racks;
    for (const auto& [key, value] : assembly.properties()) {
        if (key.rfind(piping::kRackProperty, 0) == 0) racks.push_back(key.substr(std::string(piping::kRackProperty).size()) + ": ");
    }
    std::vector<std::string> mine;
    for (const std::string& name : except) mine.push_back(name + ": ");
    std::vector<piping::RouteBox> out;
    for (const AssemblyPart& part : built.parts) {
        const core::Component* c = assembly.findComponent(part.component);
        if (c == nullptr || c->hidden || part.vertices == 0) continue;
        if (std::any_of(mine.begin(), mine.end(), [&](const std::string& m) { return c->name.rfind(m, 0) == 0; })) continue;
        piping::RouteBox box;
        box.low = {1e300, 1e300, 1e300};
        box.high = {-1e300, -1e300, -1e300};
        for (std::size_t v = part.firstVertex; v < part.firstVertex + part.vertices && 3 * v + 2 < built.mesh.positions.size(); ++v) {
            for (int k = 0; k < 3; ++k) {
                box.low[k] = std::min(box.low[k], static_cast<double>(built.mesh.positions[3 * v + k]));
                box.high[k] = std::max(box.high[k], static_cast<double>(built.mesh.positions[3 * v + k]));
            }
        }
        if (box.low[0] > box.high[0]) continue;
        box.rack = std::any_of(racks.begin(), racks.end(), [&](const std::string& mark) { return c->name.rfind(mark, 0) == 0; });
        out.push_back(box);
    }
    return out;
}

std::vector<MtoLine> materialTakeOff(const core::Document& assembly, const AssemblyResult& built,
                                     const std::vector<piping::PipeRoute>& routes) {
    std::vector<MtoLine> out;
    for (const piping::PipeRoute& route : routes) {
        const std::string prefix = route.name + ": ";
        std::vector<MtoLine> lines;
        for (const piping::RouteBillLine& b : piping::routeBill(piping::planRoute(route))) {
            lines.push_back({route.name, b.name, b.count, b.length, b.area, 0.0});
        }
        for (const core::Component& c : assembly.components()) {
            if (c.name.rfind(prefix, 0) != 0) continue;
            const auto grams = built.componentGrams.find(c.id);
            if (grams == built.componentGrams.end()) continue;
            const std::string name = c.name.substr(prefix.size());
            // The bill's item it is: the same name, or a pipe's with its length after it.
            MtoLine* best = nullptr;
            for (MtoLine& line : lines) {
                if (name == line.item || (name.rfind(line.item + " - ", 0) == 0 && (best == nullptr || line.item.size() > best->item.size()))) {
                    best = &line;
                    if (name == line.item) break;
                }
            }
            if (best == nullptr && name.rfind("Stud bolts", 0) == 0) {
                // A joint's set: its studs' line (their thread and length), the nuts in it.
                std::string flat = name;
                for (std::size_t at = flat.find("×"); at != std::string::npos; at = flat.find("×")) flat.replace(at, std::string("×").size(), "x");
                const auto m = flat.find(" M");
                const std::string thread = m == std::string::npos ? std::string() : flat.substr(m + 1, flat.find(" with") - m - 1);
                for (MtoLine& line : lines) {
                    if (line.item.rfind("Stud bolt ", 0) == 0 && !thread.empty() && line.item.find(thread) != std::string::npos) best = &line;
                }
            }
            if (best != nullptr) best->mass += grams->second / 1000.0;
        }
        out.insert(out.end(), lines.begin(), lines.end());
    }
    return out;
}

}  // namespace ctrl3d::geom

namespace ctrl3d::geom {

std::vector<Clash> findClashes(const core::Document& assembly, const AssemblyResult& built, double clearance, const std::vector<std::string>& only) {
    struct Item {
        const core::Component* c;
        std::string group;
        std::array<double, 3> low, high;
    };
    std::vector<std::string> laid;  // what routes, racks and panels laid: "<name>: "
    for (const auto& [key, value] : assembly.properties()) {
        for (const char* prefix : {core::piping::kRouteProperty, core::piping::kRackProperty, core::piping::kPanelProperty}) {
            if (key.rfind(prefix, 0) == 0) laid.push_back(key.substr(std::string(prefix).size()));
        }
    }
    const auto groupOf = [&](const std::string& name) {
        for (const std::string& g : laid) {
            if (name.rfind(g + ": ", 0) == 0) return g;
        }
        return name;
    };
    std::vector<Item> items;
    std::map<core::ComponentId, std::size_t> index;
    for (const AssemblyPart& part : built.parts) {
        const core::Component* c = assembly.findComponent(part.component);
        if (c == nullptr || c->hidden || part.vertices == 0) continue;
        Item item{c, groupOf(c->name), {1e300, 1e300, 1e300}, {-1e300, -1e300, -1e300}};
        for (std::size_t v = part.firstVertex; v < part.firstVertex + part.vertices && 3 * v + 2 < built.mesh.positions.size(); ++v) {
            for (int k = 0; k < 3; ++k) {
                item.low[k] = std::min(item.low[k], static_cast<double>(built.mesh.positions[3 * v + k]));
                item.high[k] = std::max(item.high[k], static_cast<double>(built.mesh.positions[3 * v + k]));
            }
        }
        if (item.low[0] > item.high[0]) continue;
        index[c->id] = items.size();
        items.push_back(item);
    }
    const auto wanted = [&](const Item& a, const Item& b) {
        if (a.group == b.group) return false;
        if (only.empty()) return true;
        return std::find(only.begin(), only.end(), a.group) != only.end() || std::find(only.begin(), only.end(), b.group) != only.end();
    };
    const auto boxGap = [](const Item& a, const Item& b, std::array<double, 3>& at) {
        double gap2 = 0.0, overlap = 1e300;
        for (int k = 0; k < 3; ++k) {
            const double d = std::max(a.low[k] - b.high[k], b.low[k] - a.high[k]);
            if (d > 0.0) gap2 += d * d;
            else overlap = std::min(overlap, -d);
            const double lo = std::max(a.low[k], b.low[k]), hi = std::min(a.high[k], b.high[k]);
            at[k] = lo <= hi ? (lo + hi) / 2.0 : (a.high[k] < b.low[k] ? (a.high[k] + b.low[k]) / 2.0 : (b.high[k] + a.low[k]) / 2.0);
        }
        return gap2 > 0.0 ? std::sqrt(gap2) : -overlap;
    };
    std::vector<Clash> out;
    // Running into each other: from the meshes.
    std::vector<core::Component> placed;
    for (const Item& item : items) placed.push_back(*item.c);
    CollisionChecker checker;
    std::set<std::pair<core::ComponentId, core::ComponentId>> hard;
    for (const CollisionPair& pair : checker.check(built.mesh, built.parts, assembly.components(), assembly.components(), {}, {})) {
        const auto ia = index.find(pair.a), ib = index.find(pair.b);
        if (ia == index.end() || ib == index.end()) continue;
        const Item& a = items[ia->second];
        const Item& b = items[ib->second];
        if (!wanted(a, b)) continue;
        Clash clash{a.c->id, b.c->id, a.group, b.group, a.c->name, b.c->name, 0.0, {}};
        clash.gap = std::min(-0.1, boxGap(a, b, clash.at));
        out.push_back(clash);
        hard.insert({std::min(pair.a, pair.b), std::max(pair.a, pair.b)});
    }
    // Too close: between their boxes; touching ones (connected, resting) left out.
    if (clearance > 0.0) {
        std::vector<std::size_t> order(items.size());
        for (std::size_t i = 0; i < order.size(); ++i) order[i] = i;
        std::sort(order.begin(), order.end(), [&](std::size_t x, std::size_t y) { return items[x].low[0] < items[y].low[0]; });
        for (std::size_t i = 0; i < order.size(); ++i) {
            const Item& a = items[order[i]];
            for (std::size_t j = i + 1; j < order.size(); ++j) {
                const Item& b = items[order[j]];
                if (b.low[0] - a.high[0] > clearance) break;
                if (!wanted(a, b)) continue;
                if (hard.count({std::min(a.c->id, b.c->id), std::max(a.c->id, b.c->id)}) != 0) continue;
                std::array<double, 3> at{};
                const double gap = boxGap(a, b, at);
                if (gap < 0.5 || gap >= clearance) continue;
                out.push_back({a.c->id, b.c->id, a.group, b.group, a.c->name, b.c->name, gap, at});
            }
        }
    }
    std::sort(out.begin(), out.end(), [](const Clash& x, const Clash& y) { return x.gap < y.gap; });
    return out;
}

}  // namespace ctrl3d::geom

namespace ctrl3d::geom {

std::vector<core::piping::LayoutItem> layoutItems(const core::Document& assembly, const AssemblyResult& built) {
    std::vector<std::pair<std::string, std::string>> laid;  // "<name>: " and its kind ("" a route: left out)
    for (const auto& [key, value] : assembly.properties()) {
        if (key.rfind(core::piping::kRouteProperty, 0) == 0) laid.push_back({key.substr(std::string(core::piping::kRouteProperty).size()), ""});
        if (key.rfind(core::piping::kRackProperty, 0) == 0) laid.push_back({key.substr(std::string(core::piping::kRackProperty).size()), "rack"});
        if (key.rfind(core::piping::kPanelProperty, 0) == 0) laid.push_back({key.substr(std::string(core::piping::kPanelProperty).size()), "panel"});
    }
    std::vector<core::piping::LayoutItem> out;
    std::map<std::string, std::size_t> groups;
    for (const AssemblyPart& part : built.parts) {
        const core::Component* c = assembly.findComponent(part.component);
        if (c == nullptr || c->hidden || part.vertices == 0) continue;
        std::string name = c->name, kind;
        bool route = false;
        for (const auto& [g, k] : laid) {
            if (c->name.rfind(g + ": ", 0) != 0) continue;
            name = g;
            kind = k;
            route = k.empty();
        }
        if (route) continue;
        if (kind.empty()) kind = core::piping::equipmentKind(name);
        auto found = groups.find(name);
        if (found == groups.end()) {
            core::piping::LayoutItem item;
            item.name = name;
            item.kind = kind;
            item.low = {1e300, 1e300, 1e300};
            item.high = {-1e300, -1e300, -1e300};
            found = groups.emplace(name, out.size()).first;
            out.push_back(item);
        }
        core::piping::LayoutItem& item = out[found->second];
        for (std::size_t v = part.firstVertex; v < part.firstVertex + part.vertices && 3 * v + 2 < built.mesh.positions.size(); ++v) {
            for (int k = 0; k < 3; ++k) {
                item.low[k] = std::min(item.low[k], static_cast<double>(built.mesh.positions[3 * v + k]));
                item.high[k] = std::max(item.high[k], static_cast<double>(built.mesh.positions[3 * v + k]));
            }
        }
    }
    out.erase(std::remove_if(out.begin(), out.end(), [](const core::piping::LayoutItem& i) { return i.low[0] > i.high[0]; }), out.end());
    return out;
}

}  // namespace ctrl3d::geom
