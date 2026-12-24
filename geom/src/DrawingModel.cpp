#include "ctrl3d/geom/DrawingModel.h"

#include <algorithm>
#include <optional>
#include <unordered_map>
#include <chrono>
#include <fstream>
#include <cstring>
#include <thread>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <functional>
#include <limits>
#include <list>
#include <memory>
#include <set>
#include <sstream>

#include "ctrl3d/core/Material.h"
#include "ctrl3d/geom/Model.h"

namespace ctrl3d::geom {
namespace {

// The pieces of a segment inside a closed polygon (even-odd).
std::vector<std::array<std::array<double, 2>, 2>> clipToPolygon(const std::array<double, 2>& a, const std::array<double, 2>& b,
                                                                 const std::vector<core::Point2>& polygon) {
    std::vector<double> ts{0.0, 1.0};
    const double dx = b[0] - a[0], dy = b[1] - a[1];
    for (std::size_t i = 0; i < polygon.size(); ++i) {
        const core::Point2& p = polygon[i];
        const core::Point2& q = polygon[(i + 1) % polygon.size()];
        const double ex = q.x - p.x, ey = q.y - p.y;
        const double den = dx * ey - dy * ex;
        if (std::abs(den) < 1e-15) {
            continue;
        }
        const double t = ((p.x - a[0]) * ey - (p.y - a[1]) * ex) / den;
        const double s = ((p.x - a[0]) * dy - (p.y - a[1]) * dx) / den;
        if (t > 0.0 && t < 1.0 && s >= 0.0 && s <= 1.0) {
            ts.push_back(t);
        }
    }
    std::sort(ts.begin(), ts.end());
    const auto inside = [&](double x, double y) {
        bool in = false;
        for (std::size_t i = 0, j = polygon.size() - 1; i < polygon.size(); j = i++) {
            const core::Point2& p = polygon[i];
            const core::Point2& q = polygon[j];
            if ((p.y > y) != (q.y > y) && x < (q.x - p.x) * (y - p.y) / (q.y - p.y) + p.x) {
                in = !in;
            }
        }
        return in;
    };
    std::vector<std::array<std::array<double, 2>, 2>> pieces;
    for (std::size_t i = 0; i + 1 < ts.size(); ++i) {
        if (ts[i + 1] - ts[i] < 1e-12) {
            continue;
        }
        const double m = (ts[i] + ts[i + 1]) / 2.0;
        if (inside(a[0] + dx * m, a[1] + dy * m)) {
            pieces.push_back({{{a[0] + dx * ts[i], a[1] + dy * ts[i]}, {a[0] + dx * ts[i + 1], a[1] + dy * ts[i + 1]}}});
        }
    }
    return pieces;
}


using Item = DrawingItem;
using Pen = DrawingItem::Pen;
constexpr double kPi = 3.14159265358979323846;

std::string lower(std::string text) {
    for (char& c : text) {
        c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    }
    return text;
}

std::string extensionOf(const std::string& path) {
    const auto dot = path.find_last_of('.');
    return dot == std::string::npos ? std::string() : lower(path.substr(dot + 1));
}

long long stampOf(const std::string& path) {
    std::error_code failed;
    const auto u8 = std::u8string(path.begin(), path.end());
    const auto time = std::filesystem::last_write_time(std::filesystem::path(u8), failed);
    if (failed) {
        return -2;
    }
    return static_cast<long long>(time.time_since_epoch().count());
}

std::string keyOf(const std::string& source, const core::ViewOrientation& orientation) {
    std::ostringstream key;
    key.precision(9);
    key << source << '|' << orientation.eye[0] << ',' << orientation.eye[1] << ',' << orientation.eye[2] << '|'
        << orientation.right[0] << ',' << orientation.right[1] << ',' << orientation.right[2];
    return key.str();
}

Item line_(double x0, double y0, double x1, double y1) {
    Item item;
    item.kind = Item::Kind::Line;
    item.pen = Pen::Thin;
    item.points = {{x0, y0}, {x1, y1}};
    item.layer = "PARTS";
    return item;
}

Item line(double x0, double y0, double x1, double y1, Pen pen, core::ViewId view = 0) {
    Item item;
    item.kind = Item::Kind::Line;
    item.pen = pen;
    item.points = {{x0, y0}, {x1, y1}};
    item.view = view;
    return item;
}

Item text(double x, double y, std::string words, double height, int align = 0, int valign = 0, double angle = 0.0) {
    Item item;
    item.kind = Item::Kind::Text;
    item.pen = Pen::Text;
    item.points = {{x, y}};
    item.text = std::move(words);
    item.height = height;
    item.align = align;
    item.valign = valign;
    item.angle = angle;
    item.layer = "TEXT";
    return item;
}

// The parts of a polyline outside the stretch from 'from' to 'to' along 'axis'.
std::vector<std::vector<std::array<double, 2>>> clipOut(const std::vector<std::array<double, 2>>& points, int axis,
                                                        double from, double to) {
    std::vector<std::vector<std::array<double, 2>>> pieces;
    std::vector<std::array<double, 2>> current;
    const auto out = [&](const std::array<double, 2>& p) { return p[axis] <= from || p[axis] >= to; };
    const auto at = [&](const std::array<double, 2>& a, const std::array<double, 2>& b, double v) {
        const double t = (v - a[axis]) / (b[axis] - a[axis]);
        return std::array<double, 2>{a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])};
    };
    for (std::size_t i = 0; i < points.size(); ++i) {
        const auto& p = points[i];
        if (i == 0) {
            if (out(p)) {
                current.push_back(p);
            }
            continue;
        }
        const auto& a = points[i - 1];
        // Where the segment a-p crosses the stretch's ends, in order along it.
        std::vector<double> marks;
        for (const double v : {from, to}) {
            if ((a[axis] - v) * (p[axis] - v) < 0.0) {
                marks.push_back((v - a[axis]) / (p[axis] - a[axis]));
            }
        }
        std::sort(marks.begin(), marks.end());
        for (const double t : marks) {
            const std::array<double, 2> q{a[0] + t * (p[0] - a[0]), a[1] + t * (p[1] - a[1])};
            if (!current.empty()) {
                current.push_back(q);
                if (current.size() >= 2) {
                    pieces.push_back(std::move(current));
                }
                current.clear();
            } else {
                current.push_back(q);
            }
        }
        if (out(p)) {
            current.push_back(p);
        } else if (!current.empty() && marks.empty()) {
            if (current.size() >= 2) {
                pieces.push_back(std::move(current));
            }
            current.clear();
        }
        (void)at;
    }
    if (current.size() >= 2) {
        pieces.push_back(std::move(current));
    }
    return pieces;
}

// Parallel lines at 'angle' every 'spacing' clipped to the inside of the loops (even-odd).
std::vector<std::array<std::array<double, 2>, 2>> hatch(const std::vector<std::vector<std::array<double, 2>>>& loops,
                                                        double angle, double spacing, double phase = 0.5) {
    std::vector<std::array<std::array<double, 2>, 2>> out;
    const double c = std::cos(angle), s = std::sin(angle);
    // In turned coordinates: u along the lines, v across them.
    double v0 = 1e300, v1 = -1e300;
    for (const auto& loop : loops) {
        for (const auto& p : loop) {
            const double v = -p[0] * s + p[1] * c;
            v0 = std::min(v0, v);
            v1 = std::max(v1, v);
        }
    }
    if (!(v1 > v0) || !(spacing > 0.0) || (v1 - v0) / spacing > 20000.0) {
        return out;
    }
    std::vector<double> hits;
    for (double v = std::floor(v0 / spacing) * spacing + spacing * phase; v < v1; v += spacing) {
        hits.clear();
        for (const auto& loop : loops) {
            for (std::size_t i = 0; i < loop.size(); ++i) {
                const auto& a = loop[i];
                const auto& b = loop[(i + 1) % loop.size()];
                const double va = -a[0] * s + a[1] * c, vb = -b[0] * s + b[1] * c;
                if ((va <= v) != (vb <= v)) {
                    const double t = (v - va) / (vb - va);
                    const double ua = a[0] * c + a[1] * s, ub = b[0] * c + b[1] * s;
                    hits.push_back(ua + t * (ub - ua));
                }
            }
        }
        std::sort(hits.begin(), hits.end());
        for (std::size_t k = 0; k + 1 < hits.size(); k += 2) {
            const auto at = [&](double u) { return std::array<double, 2>{u * c - v * s, u * s + v * c}; };
            out.push_back({at(hits[k]), at(hits[k + 1])});
        }
    }
    return out;
}

void rectangle(std::vector<Item>& items, double x0, double y0, double x1, double y1, Pen pen, const std::string& layer) {
    Item item;
    item.kind = Item::Kind::Polyline;
    item.pen = pen;
    item.points = {{x0, y0}, {x1, y0}, {x1, y1}, {x0, y1}, {x0, y0}};
    item.layer = layer;
    items.push_back(std::move(item));
}

std::string massText(double kg) {
    char text[32];
    if (kg >= 100.0) {
        std::snprintf(text, sizeof text, "%.1f kg", kg);
    } else if (kg >= 1.0) {
        std::snprintf(text, sizeof text, "%.2f kg", kg);
    } else {
        std::snprintf(text, sizeof text, "%.3f kg", kg);
    }
    return text;
}

// The letters of the zones down the frame: no I and no O, which look like 1 and 0.
std::string zoneLetter(int index) {
    static const char* letters = "ABCDEFGHJKLMNPQRSTUVWXYZ";
    std::string out;
    if (index >= 24) {
        out += letters[index / 24 - 1];
    }
    out += letters[index % 24];
    return out;
}

}  // namespace

const std::map<std::string, std::string>& titleBlockCaptions() {
    static const std::map<std::string, std::string> captions = {
        {"title", "Title"},          {"number", "Drawing number"}, {"material", "Material"},
        {"mass", "Mass"},            {"scale", "Scale"},           {"format", "Format"},
        {"drawnBy", "Drawn by"},     {"checkedBy", "Checked by"},  {"approvedBy", "Approved by"},
        {"date", "Date"},            {"company", "Company"},       {"revision", "Rev."},
        {"sheet", "Sheet"},          {"projection", "Projection"}, {"tolerance", "General tolerances"},
        {"surface", "Surface"},
        // The parts list.
        {"item", "Item"},            {"quantity", "Qty"},          {"partName", "Name"},
        {"file", "Drawing number / file"},
        {"bendNumber", "No."},       {"bendDirection", "Direction"}, {"bendAngle", "Angle"},
        {"bendRadius", "Radius"},    {"bendUp", "UP"},             {"bendDown", "DOWN"},
        {"holeTag", "Hole"},         {"holeX", "X"},               {"holeY", "Y"},
        {"holeSize", "Size"},
        // The revision table.
        {"revLetter", "Rev."},       {"revDescription", "Description"}, {"revDate", "Date"},
        {"revBy", "Approved"},
        // The fit table.
        {"fitSize", "Size"},         {"fitClass", "Fit"},          {"fitUpper", "Upper dev."},
        {"fitLower", "Lower dev."},
    };
    return captions;
}

DrawingBuilder::DrawingBuilder(Kernel& kernel, DocumentLoader loader) : m_kernel(kernel), m_loader(std::move(loader)) {}

void DrawingBuilder::clear() {
    m_models.clear();
    m_projections.clear();
    m_cuts.clear();
    m_details.clear();
    m_flats.clear();
}

namespace {

// A projection as bytes and back, for the cache on disk.
void putBytes(std::string& out, const void* data, std::size_t size) { out.append(static_cast<const char*>(data), size); }
template <typename T>
void put(std::string& out, const T& value) {
    putBytes(out, &value, sizeof value);
}
template <typename T>
bool take(const std::string& in, std::size_t& at, T& value) {
    if (at + sizeof value > in.size()) {
        return false;
    }
    std::memcpy(&value, in.data() + at, sizeof value);
    at += sizeof value;
    return true;
}
constexpr std::uint32_t kProjectionMagic = 0x50443343;  // "C3DP"
constexpr std::uint32_t kProjectionVersion = 3;

std::string projectionBytes(const ProjectedView& view) {
    std::string out;
    put(out, kProjectionMagic);
    put(out, kProjectionVersion);
    put(out, static_cast<std::uint64_t>(view.edges.size()));
    for (const ProjectedEdge& edge : view.edges) {
        put(out, static_cast<std::int32_t>(edge.kind));
        put(out, static_cast<std::uint8_t>((edge.round ? 1 : 0) | (edge.thin ? 2 : 0)));
        put(out, edge.centre);
        put(out, edge.radius);
        put(out, edge.from);
        put(out, edge.to);
        put(out, static_cast<std::uint64_t>(edge.points.size()));
        if (!edge.points.empty()) {
            putBytes(out, edge.points.data(), edge.points.size() * sizeof(edge.points[0]));
        }
    }
    put(out, view.box);
    put(out, static_cast<std::uint8_t>((view.fromMesh ? 1 : 0) | (view.smallLeftOut ? 2 : 0)));
    put(out, static_cast<std::uint64_t>(view.axes.size()));
    for (const ProjectedView::Axis& axis : view.axes) {
        put(out, axis.a);
        put(out, axis.b);
        put(out, axis.radius);
    }
    return out;
}

std::optional<ProjectedView> projectionFrom(const std::string& in) {
    std::size_t at = 0;
    std::uint32_t magic = 0, version = 0;
    std::uint64_t count = 0;
    if (!take(in, at, magic) || !take(in, at, version) || magic != kProjectionMagic || version != kProjectionVersion ||
        !take(in, at, count) || count > in.size()) {
        return std::nullopt;
    }
    ProjectedView view;
    view.edges.resize(static_cast<std::size_t>(count));
    for (ProjectedEdge& edge : view.edges) {
        std::int32_t kind = 0;
        std::uint8_t flags = 0;
        std::uint64_t points = 0;
        if (!take(in, at, kind) || !take(in, at, flags) || !take(in, at, edge.centre) || !take(in, at, edge.radius) ||
            !take(in, at, edge.from) || !take(in, at, edge.to) || !take(in, at, points) ||
            points * sizeof(edge.points[0]) > in.size() - at || kind < 0 || kind > 3) {
            return std::nullopt;
        }
        edge.kind = static_cast<ProjectedEdge::Kind>(kind);
        edge.round = (flags & 1) != 0;
        edge.thin = (flags & 2) != 0;
        edge.points.resize(static_cast<std::size_t>(points));
        if (points > 0) {
            std::memcpy(edge.points.data(), in.data() + at, points * sizeof(edge.points[0]));
            at += points * sizeof(edge.points[0]);
        }
    }
    std::uint8_t mesh = 0;
    std::uint64_t axes = 0;
    if (!take(in, at, view.box) || !take(in, at, mesh) || !take(in, at, axes) || axes > in.size()) {
        return std::nullopt;
    }
    view.fromMesh = (mesh & 1) != 0;
    view.smallLeftOut = (mesh & 2) != 0;
    view.axes.resize(static_cast<std::size_t>(axes));
    for (ProjectedView::Axis& axis : view.axes) {
        if (!take(in, at, axis.a) || !take(in, at, axis.b) || !take(in, at, axis.radius)) {
            return std::nullopt;
        }
    }
    return view;
}

// 64-bit FNV-1a: the name of a cached projection.
std::uint64_t hashOf(const std::string& text) {
    std::uint64_t hash = 1469598103934665603ull;
    for (const unsigned char c : text) {
        hash = (hash ^ c) * 1099511628211ull;
    }
    return hash;
}

// The file of a model key: what comes before its '#explode:' or '#pose:' mark.
std::string fileOfKey(const std::string& source) {
    return source.substr(0, std::min(source.find("#explode:"), source.find("#pose:")));
}
}  // namespace

const DrawingBuilder::Model& DrawingBuilder::model(const std::string& source) {
    const long long stamp = stampOf(fileOfKey(source));
    auto found = m_models.find(source);
    if (found != m_models.end() && found->second.stamp == stamp) {
        return found->second;
    }
    // Read again: its projections are stale too.
    for (auto at = m_projections.begin(); at != m_projections.end();) {
        at = at->first.rfind(source + "|", 0) == 0 ? m_projections.erase(at) : std::next(at);
    }
    for (auto at = m_cuts.begin(); at != m_cuts.end();) {
        at = at->first.rfind(source + "|", 0) == 0 ? m_cuts.erase(at) : std::next(at);
    }
    for (auto at = m_details.begin(); at != m_details.end();) {
        at = at->first.rfind(source + "|", 0) == 0 ? m_details.erase(at) : std::next(at);
    }
    m_flats.erase(source);
    Model made;
    made.stamp = stamp;
    // An exploded view's: the file, and the moves of its parts.
    const std::string path = fileOfKey(source);
    std::map<core::ComponentId, core::Vec3d> moves;
    // A pose of its joints, and for another position the pose it is told apart from.
    std::optional<std::string> pose, against;
    if (const std::size_t at = source.find("#pose:"); at != std::string::npos) {
        std::string rest = source.substr(at + 6);
        if (const std::size_t other = rest.find("#against:"); other != std::string::npos) {
            against = rest.substr(other + 9);
            rest.erase(other);
        }
        pose = rest;
    }
    if (source.compare(path.size(), 9, "#explode:") == 0) {
        const std::size_t end = source.find("#pose:");
        std::istringstream list(source.substr(path.size() + 9, end == std::string::npos ? std::string::npos : end - path.size() - 9));
        std::string step;
        while (std::getline(list, step, ';')) {
            unsigned long long id = 0;
            double x = 0.0, y = 0.0, z = 0.0;
            if (std::sscanf(step.c_str(), "%llu=%lf,%lf,%lf", &id, &x, &y, &z) == 4) {
                moves[id] = {x, y, z};
            }
        }
    }
    if (source.empty()) {
        made.error = "the view shows no model";
    } else if (stamp == -2) {
        made.error = "the model file is not there: " + path;
    } else {
        const std::string extension = extensionOf(path);
        if (extension == "step" || extension == "stp") {
            made.shape = m_kernel.importStep(path);
        } else if (extension == "brep" || extension == "brp") {
            made.shape = m_kernel.importBrep(path);
        } else {
            core::Document document;
            std::string error;
            if (!m_loader || !m_loader(path, document, error)) {
                made.error = error.empty() ? "the model file could not be read" : error;
            } else if (document.type() == core::DocumentType::Assembly) {
                std::vector<std::string> errors;
                // In a pose: its joints set to the pose's values, the parts they carry moved.
                const auto posed = [&](core::Document& assembly, const std::string& name) {
                    if (name.empty()) {
                        return true;
                    }
                    for (const core::Pose& each : assembly.poses()) {
                        if (each.name == name) {
                            assembly.setJoints(core::jointsInPose(assembly.joints(), each));
                            return true;
                        }
                    }
                    return false;
                };
                std::set<core::ComponentId> moving;
                if (pose) {
                    core::Document before = document;
                    if (!posed(document, *pose)) {
                        made.error = "the assembly has no pose " + *pose;
                    }
                    if (against) {
                        posed(before, *against);
                        for (const core::Component& component : document.components()) {
                            const core::Component* was = before.findComponent(component.id);
                            if (was == nullptr || !(was->placement == component.placement)) {
                                moving.insert(component.id);
                            }
                        }
                    }
                }
                // Exploded: each part moved, a trail from where it was.
                for (const auto& [id, offset] : moves) {
                    if (const core::Component* moved = document.findComponent(id)) {
                        core::Component placed = *moved;
                        placed.placement = core::Transform::translation(offset[0], offset[1], offset[2]) * placed.placement;
                        document.setComponent(id, placed);
                    }
                }
                AssemblyBuilder assembly(m_kernel, m_loader);
                AssemblyBuilder::DrawingSolids solids = assembly.drawingSolids(document, errors);
                if (against) {
                    // Another position: only the parts that move.
                    std::vector<Shape> moved;
                    for (const core::ComponentId id : moving) {
                        const auto shape = solids.components.find(id);
                        if (shape != solids.components.end() && !shape->second.isNull()) {
                            moved.push_back(shape->second);
                        }
                    }
                    made.shape = moved.empty() ? Shape{} : m_kernel.compound(moved);
                    auto [stored, ignored] = m_models.insert_or_assign(source, std::move(made));
                    return stored->second;
                }
                std::vector<Shape> all{solids.cut};
                all.insert(all.end(), solids.whole.begin(), solids.whole.end());
                std::erase_if(all, [](const Shape& each) { return each.isNull(); });
                made.shape = all.empty() ? Shape{} : m_kernel.compound(all);
                made.cutShape = solids.cut;
                made.cutMaterials = solids.cutMaterials;
                for (const auto& [id, offset] : moves) {
                    const auto shape = solids.components.find(id);
                    const auto box = shape == solids.components.end() ? std::nullopt : m_kernel.boundingBox(shape->second);
                    if (box) {
                        const core::Vec3d to{((*box)[0] + (*box)[3]) / 2.0, ((*box)[1] + (*box)[4]) / 2.0, ((*box)[2] + (*box)[5]) / 2.0};
                        const core::Vec3d from{to[0] - offset[0], to[1] - offset[1], to[2] - offset[2]};
                        made.trails.push_back(std::array<core::Vec3d, 2>{from, to});
                    }
                }
                made.whole = std::move(solids.whole);
                made.threads = std::move(solids.threads);
                made.components = solids.components;
                made.properties = document.properties();
                for (const core::Component& component : document.components()) {
                    const auto shape = solids.components.find(component.id);
                    if (shape != solids.components.end() && made.rowShapes.find(component.path) == made.rowShapes.end()) {
                        made.rowShapes[component.path] = shape->second;
                    }
                }
                // Its parts list: one line for each file, counted.
                for (const core::Component& component : document.components()) {
                    auto row = std::find_if(made.parts.begin(), made.parts.end(),
                                            [&](const PartsRow& each) { return each.file == component.path; });
                    if (row != made.parts.end()) {
                        ++row->quantity;
                        continue;
                    }
                    PartsRow added;
                    added.item = static_cast<int>(made.parts.size()) + 1;
                    added.file = component.path;
                    added.quantity = 1;
                    const std::filesystem::path path(std::u8string(component.path.begin(), component.path.end()));
                    const std::u8string stem = path.stem().u8string();
                    added.name = std::string(stem.begin(), stem.end());
                    const std::string kind = extensionOf(component.path);
                    if (kind == "ctrl3d" || kind == "ctrl3dasm") {
                        core::Document part;
                        std::string ignored;
                        if (m_loader(component.path, part, ignored)) {
                            if (const core::Material* material = core::findMaterial(part.appearance().material)) {
                                added.material = material->name;
                            }
                            added.properties = part.properties();
                        }
                    }
                    made.parts.push_back(std::move(added));
                }
            } else if (document.type() == core::DocumentType::Part) {
                BuildOptions options;
                options.cosmeticThreads = true;
                BuildResult built = buildModel(m_kernel, document, 0, nullptr, options);
                made.shape = built.shape;
                made.threads = measuredThreads(m_kernel, made.shape, built.threads);
                made.part = std::make_shared<core::Document>(document);
                made.cutMaterials.assign(static_cast<std::size_t>(std::max(1, m_kernel.solids(made.shape))),
                                         document.appearance().material);
                if (const core::Material* material = core::findMaterial(document.appearance().material)) {
                    made.material = material->name;
                }
                PartsRow self;
                self.item = 1;
                self.file = path;
                self.quantity = 1;
                const std::filesystem::path path(std::u8string(source.begin(), source.end()));
                const std::u8string stem = path.stem().u8string();
                self.name = std::string(stem.begin(), stem.end());
                self.material = made.material;
                self.properties = document.properties();
                made.parts.push_back(self);
                made.properties = document.properties();
                const double density = core::densityOf(document.appearance());
                if (density > 0.0 && !made.shape.isNull()) {
                    made.massKg = m_kernel.volume(made.shape) * density * 1e-9;
                }
            } else {
                made.error = "a drawing cannot show a drawing";
            }
        }
        if (made.error.empty() && made.shape.isNull()) {
            made.error = "the model has no body to show";
        }
    }
    // What it was made from, for the cache on disk: the file and, for an assembly, every file
    // under it (as deep as sub-assemblies go), each with when it was written.
    if (made.error.empty() && !m_cacheFolder.empty()) {
        std::ostringstream print;
        std::set<std::string> seen;
        std::function<void(const std::string&, int)> add = [&](const std::string& file, int depth) {
            if (!seen.insert(file).second) {
                return;
            }
            std::error_code noSize;
            print << file << '=' << stampOf(file) << ','
                  << std::filesystem::file_size(std::filesystem::path(std::u8string(file.begin(), file.end())), noSize) << ';';
            const std::string kind = extensionOf(file);
            if (depth > 8 || kind != "ctrl3dasm" || !m_loader) {
                return;
            }
            core::Document assembly;
            std::string ignored;
            if (m_loader(file, assembly, ignored)) {
                for (const core::Component& component : assembly.components()) {
                    add(component.path, depth + 1);
                }
            }
        };
        add(path, 0);
        made.fingerprint = print.str();
    }
    return m_models[source] = std::move(made);
}

void DrawingBuilder::setProjectionCache(std::string folder) {
    m_cacheFolder = std::move(folder);
    if (m_cacheFolder.empty()) {
        return;
    }
    std::error_code failed;
    std::filesystem::create_directories(std::filesystem::path(std::u8string(m_cacheFolder.begin(), m_cacheFolder.end())), failed);
    // Projections not used for two months belong to models long gone or changed.
    const auto old = std::filesystem::file_time_type::clock::now() - std::chrono::hours(24 * 60);
    for (std::filesystem::directory_iterator it(std::filesystem::path(std::u8string(m_cacheFolder.begin(), m_cacheFolder.end())), failed), end;
         !failed && it != end; it.increment(failed)) {
        std::error_code ignored;
        if (it->path().extension() == ".proj" && std::filesystem::last_write_time(it->path(), ignored) < old) {
            std::filesystem::remove(it->path(), ignored);
        }
    }
}

std::string DrawingBuilder::cacheFile(const Model& model, const std::string& key, double tolerance) const {
    if (m_cacheFolder.empty() || model.fingerprint.empty()) {
        return {};
    }
    std::ostringstream name;
    name.precision(9);
    name << m_kernel.name() << '|' << key << '|' << tolerance << '|' << model.fingerprint;
    char file[32];
    std::snprintf(file, sizeof file, "%016llx.proj", static_cast<unsigned long long>(hashOf(name.str())));
    const std::u8string full = (std::filesystem::path(std::u8string(m_cacheFolder.begin(), m_cacheFolder.end())) / file).u8string();
    return std::string(full.begin(), full.end());
}

namespace {
std::optional<ProjectedView> readCached(const std::string& file) {
    if (file.empty()) {
        return std::nullopt;
    }
    std::ifstream in(std::filesystem::path(std::u8string(file.begin(), file.end())), std::ios::binary);
    if (!in) {
        return std::nullopt;
    }
    std::ostringstream all;
    all << in.rdbuf();
    in.close();
    auto view = projectionFrom(all.str());
    if (view) {
        // Used now: kept another two months.
        std::error_code ignored;
        std::filesystem::last_write_time(std::filesystem::path(std::u8string(file.begin(), file.end())),
                                         std::filesystem::file_time_type::clock::now(), ignored);
    }
    return view;
}
void writeCached(const std::string& file, const ProjectedView& view) {
    if (file.empty()) {
        return;
    }
    // Written beside and renamed, so a half-written file is never read.
    const std::filesystem::path target(std::u8string(file.begin(), file.end()));
    std::filesystem::path part = target;
    part += ".part";
    {
        std::ofstream out(part, std::ios::binary | std::ios::trunc);
        const std::string bytes = projectionBytes(view);
        out.write(bytes.data(), static_cast<std::streamsize>(bytes.size()));
        if (!out) {
            return;
        }
    }
    std::error_code ignored;
    std::filesystem::rename(part, target, ignored);
}

// A section or broken-out cut as bytes and back: its projection, the faces the cut makes, where
// its line steps, how deep each cut went and the cut faces alone.
constexpr std::uint32_t kCutMagic = 0x53443343;  // "C3DS"
constexpr std::uint32_t kCutVersion = 1;

void putText(std::string& out, const std::string& text) {
    put(out, static_cast<std::uint64_t>(text.size()));
    out += text;
}
bool takeText(const std::string& in, std::size_t& at, std::string& text) {
    std::uint64_t size = 0;
    if (!take(in, at, size) || size > in.size() - at) {
        return false;
    }
    text.assign(in, at, static_cast<std::size_t>(size));
    at += static_cast<std::size_t>(size);
    return true;
}
void putNumbers(std::string& out, const std::vector<double>& numbers) {
    put(out, static_cast<std::uint64_t>(numbers.size()));
    if (!numbers.empty()) {
        putBytes(out, numbers.data(), numbers.size() * sizeof(double));
    }
}
bool takeNumbers(const std::string& in, std::size_t& at, std::vector<double>& numbers) {
    std::uint64_t size = 0;
    if (!take(in, at, size) || size * sizeof(double) > in.size() - at) {
        return false;
    }
    numbers.resize(static_cast<std::size_t>(size));
    if (size > 0) {
        std::memcpy(numbers.data(), in.data() + at, static_cast<std::size_t>(size) * sizeof(double));
        at += static_cast<std::size_t>(size) * sizeof(double);
    }
    return true;
}

template <typename CutT>
std::string cutBytes(const CutT& cut) {
    std::string out;
    put(out, kCutMagic);
    put(out, kCutVersion);
    putText(out, projectionBytes(cut.view));
    putText(out, projectionBytes(cut.profile));
    put(out, static_cast<std::uint64_t>(cut.faces.size()));
    for (const auto& face : cut.faces) {
        put(out, static_cast<std::uint64_t>(face.size()));
        for (const auto& loop : face) {
            put(out, static_cast<std::uint64_t>(loop.size()));
            if (!loop.empty()) {
                putBytes(out, loop.data(), loop.size() * sizeof(loop[0]));
            }
        }
    }
    putNumbers(out, cut.steps);
    putNumbers(out, cut.levels);
    return out;
}

template <typename CutT>
std::optional<CutT> cutFrom(const std::string& in) {
    std::size_t at = 0;
    std::uint32_t magic = 0, version = 0;
    std::string view, profile;
    if (!take(in, at, magic) || !take(in, at, version) || magic != kCutMagic || version != kCutVersion ||
        !takeText(in, at, view) || !takeText(in, at, profile)) {
        return std::nullopt;
    }
    CutT cut;
    auto seen = projectionFrom(view);
    auto alone = projectionFrom(profile);
    if (!seen || !alone) {
        return std::nullopt;
    }
    cut.view = std::move(*seen);
    cut.profile = std::move(*alone);
    std::uint64_t faces = 0;
    if (!take(in, at, faces) || faces > in.size()) {
        return std::nullopt;
    }
    cut.faces.resize(static_cast<std::size_t>(faces));
    for (auto& face : cut.faces) {
        std::uint64_t loops = 0;
        if (!take(in, at, loops) || loops > in.size()) {
            return std::nullopt;
        }
        face.resize(static_cast<std::size_t>(loops));
        for (auto& loop : face) {
            std::uint64_t points = 0;
            if (!take(in, at, points) || points * sizeof(std::array<double, 2>) > in.size() - at) {
                return std::nullopt;
            }
            loop.resize(static_cast<std::size_t>(points));
            if (points > 0) {
                std::memcpy(loop.data(), in.data() + at, loop.size() * sizeof(loop[0]));
                at += loop.size() * sizeof(loop[0]);
            }
        }
    }
    if (!takeNumbers(in, at, cut.steps) || !takeNumbers(in, at, cut.levels)) {
        return std::nullopt;
    }
    return cut;
}

std::optional<std::string> readBytes(const std::string& file) {
    if (file.empty()) {
        return std::nullopt;
    }
    const std::filesystem::path path(std::u8string(file.begin(), file.end()));
    std::ifstream in(path, std::ios::binary);
    if (!in) {
        return std::nullopt;
    }
    std::ostringstream all;
    all << in.rdbuf();
    in.close();
    std::error_code ignored;
    std::filesystem::last_write_time(path, std::filesystem::file_time_type::clock::now(), ignored);
    return all.str();
}
void writeBytes(const std::string& file, const std::string& bytes) {
    if (file.empty()) {
        return;
    }
    const std::filesystem::path target(std::u8string(file.begin(), file.end()));
    std::filesystem::path part = target;
    part += ".part";
    {
        std::ofstream out(part, std::ios::binary | std::ios::trunc);
        out.write(bytes.data(), static_cast<std::streamsize>(bytes.size()));
        if (!out) {
            return;
        }
    }
    std::error_code ignored;
    std::filesystem::rename(part, target, ignored);
}
}  // namespace

void DrawingBuilder::prefetchProjections(const core::Drawing& drawing, std::size_t sheetIndex) {
    if (sheetIndex >= drawing.sheets.size()) {
        return;
    }
    // What each view projects: its model as it is seen, and its other positions.
    std::vector<std::pair<std::string, core::ViewOrientation>> wanted;
    for (const core::DrawingView& view : drawing.sheets[sheetIndex].views) {
        if (view.kind == core::ViewKind::Flat || view.kind == core::ViewKind::Section || view.kind == core::ViewKind::Detail ||
            !view.brokenOuts.empty()) {
            continue;
        }
        const core::ViewOrientation looks = drawing.viewOrientation(view);
        wanted.emplace_back(drawing.modelKey(view), looks);
        const core::DrawingView* positioned = &view;
        while (positioned != nullptr && positioned->alternates.empty() && positioned->projected()) {
            positioned = drawing.findView(positioned->parent);
        }
        if (positioned != nullptr) {
            for (const std::string& name : positioned->alternates) {
                core::DrawingView posed = view;
                posed.pose = positioned->pose;
                wanted.emplace_back(drawing.alternateKey(posed, name), looks);
            }
        }
    }
    struct Job {
        std::string key;
        Shape shape;
        core::ViewOrientation looks;
        double tolerance = 0.01;
        ProjectedView out;
        std::string file;
    };
    std::vector<Job> jobs;
    for (const auto& [source, looks] : wanted) {
        const std::string key = keyOf(source, looks);
        if (m_projections.count(key) != 0 ||
            std::any_of(jobs.begin(), jobs.end(), [&](const Job& job) { return job.key == key; })) {
            continue;
        }
        const Model& found = model(source);  // files are read here, one after another
        if (found.shape.isNull()) {
            continue;
        }
        const double extent = std::max(m_kernel.extent(found.shape), 1.0);
        const double tolerance = std::clamp(extent * 2e-4, 0.002, 0.05);
        const std::string file = cacheFile(found, key, tolerance);
        if (auto kept = readCached(file)) {
            ++m_fromCache;
            m_projections.emplace(key, std::move(*kept));
            continue;
        }
        jobs.push_back({key, found.shape, looks, tolerance, {}, file});
    }
    // Sections, whose cuts take as long as projections: worked out alongside them.
    struct SectionJob {
        std::string key;
        const Model* found = nullptr;
        core::ViewOrientation looks, above;
        std::vector<core::Vec3d> path;
        bool aligned = false;
        Cut out;
        std::string file;
    };
    std::vector<SectionJob> sections;
    for (const core::DrawingView& view : drawing.sheets[sheetIndex].views) {
        if (view.kind != core::ViewKind::Section) {
            continue;
        }
        const core::DrawingView* parent = drawing.findView(view.parent);
        if (parent == nullptr) {
            continue;
        }
        const core::ViewOrientation above = drawing.viewOrientation(*parent);
        const std::vector<core::Vec3d> path = core::sectionPath3d(above, view);
        const std::string source = drawing.modelKey(view);
        const core::ViewOrientation looks = drawing.viewOrientation(view);
        const std::string key = sectionKey(source, looks, above, path, view.aligned);
        if (path.size() < 2 || m_cuts.count(key) != 0 ||
            std::any_of(sections.begin(), sections.end(), [&](const SectionJob& job) { return job.key == key; })) {
            continue;
        }
        const Model& found = model(source);
        if (found.shape.isNull()) {
            continue;
        }
        const std::string file = cacheFile(found, "cut|" + key, 0.0);
        if (const auto bytes = readBytes(file)) {
            if (auto kept = cutFrom<Cut>(*bytes)) {
                ++m_fromCache;
                m_cuts.emplace(key, std::move(*kept));
                continue;
            }
        }
        sections.push_back({key, &found, looks, above, path, view.aligned, {}, file});
    }
    const std::size_t total = jobs.size() + sections.size();
    if (total < 2) {
        return;  // one is worked out where it is wanted
    }
    const std::size_t threads = std::min<std::size_t>(total, std::max(1u, std::thread::hardware_concurrency()));
    std::atomic<std::size_t> next{0};
    const auto work = [&] {
        // Sections first: they take longest.
        for (std::size_t i = next++; i < total; i = next++) {
            if (i < sections.size()) {
                SectionJob& job = sections[i];
                job.out = computeSection(*job.found, job.looks, job.above, job.path, job.aligned);
            } else {
                Job& job = jobs[i - sections.size()];
                job.out = m_kernel.projectEdges(job.shape, job.looks.eye, job.looks.right, true, true, job.tolerance);
            }
        }
    };
    std::vector<std::thread> running;
    for (std::size_t t = 1; t < threads; ++t) {
        running.emplace_back(work);
    }
    work();
    for (std::thread& each : running) {
        each.join();
    }
    for (Job& job : jobs) {
        writeCached(job.file, job.out);
        m_projections.emplace(job.key, std::move(job.out));
    }
    for (SectionJob& job : sections) {
        writeBytes(job.file, cutBytes(job.out));
        m_cuts.emplace(job.key, std::move(job.out));
    }
}

const ProjectedView* DrawingBuilder::projection(const std::string& source, const core::ViewOrientation& orientation) {
    const Model& found = model(source);
    if (found.shape.isNull()) {
        return nullptr;
    }
    const std::string key = keyOf(source, orientation);
    auto at = m_projections.find(key);
    if (at == m_projections.end()) {
        // Curves to within a hundredth of a millimetre of the model, whatever the scale: a
        // drawing at 5:1 still shows them smooth.
        const double extent = std::max(m_kernel.extent(found.shape), 1.0);
        const double tolerance = std::clamp(extent * 2e-4, 0.002, 0.05);
        const std::string file = cacheFile(found, key, tolerance);
        if (auto kept = readCached(file)) {
            ++m_fromCache;
            at = m_projections.emplace(key, std::move(*kept)).first;
        } else {
            at = m_projections.emplace(key, m_kernel.projectEdges(found.shape, orientation.eye, orientation.right, true, true,
                                                                  tolerance))
                     .first;
            writeCached(file, at->second);
        }
    }
    return &at->second;
}

std::string DrawingBuilder::modelError(const std::string& source) { return model(source).error; }

std::vector<PartsRow> DrawingBuilder::partsList(const std::string& source) { return model(source).parts; }

DrawingBuilder::PartsTable DrawingBuilder::partsTable(const core::Drawing& drawing, const core::Sheet& sheet) {
    PartsTable table;
    if (!sheet.partsList || sheet.views.empty()) {
        return table;
    }
    table.columns = sheet.partsColumns.empty() ? core::defaultPartsColumns() : sheet.partsColumns;
    const core::DrawingView* listed = drawing.findView(sheet.listView);
    const auto baseName = [](const std::string& file) {
        const auto slash = file.find_last_of("/\\");
        return slash == std::string::npos ? file : file.substr(slash + 1);
    };
    struct Line {
        std::map<std::string, std::string> cells;
        std::string file;
        int item = 0;  // as the assembly numbers it; 0 for a line of its own
        std::string label;  // an indented line's own item
    };
    std::vector<Line> lines;
    // Sub-assemblies opened up as the sheet asks: their parts counted with them.
    std::vector<PartsRow> rows;
    std::vector<std::string> labels;  // an indented line's item ("2.1"), else empty
    const std::function<void(const std::string&, int, std::vector<PartsRow>&, int)> inside =
        [&](const std::string& file, int times, std::vector<PartsRow>& into, int depth) {
            core::Document assembly;
            std::string ignored;
            if (depth > 8 || !m_loader || !m_loader(file, assembly, ignored) || assembly.type() != core::DocumentType::Assembly) {
                return;
            }
            for (const core::Component& component : assembly.components()) {
                if (extensionOf(component.path) == "ctrl3dasm") {
                    inside(component.path, times, into, depth + 1);
                    continue;
                }
                auto known = std::find_if(into.begin(), into.end(), [&](const PartsRow& r) { return r.file == component.path; });
                if (known != into.end()) {
                    known->quantity += times;
                    continue;
                }
                PartsRow added;
                added.file = component.path;
                added.quantity = times;
                const std::filesystem::path path(std::u8string(component.path.begin(), component.path.end()));
                const std::u8string stem = path.stem().u8string();
                added.name = std::string(stem.begin(), stem.end());
                core::Document part;
                if (m_loader(component.path, part, ignored)) {
                    if (const core::Material* material = core::findMaterial(part.appearance().material)) {
                        added.material = material->name;
                    }
                    added.properties = part.properties();
                }
                into.push_back(std::move(added));
            }
        };
    for (const PartsRow& part : partsList(drawing.viewSource(listed != nullptr ? *listed : sheet.views.front()))) {
        const bool sub = extensionOf(part.file) == "ctrl3dasm";
        if (!sub || sheet.partsLevel == core::PartsLevel::TopLevel) {
            rows.push_back(part);
            labels.emplace_back();
            continue;
        }
        std::vector<PartsRow> within;
        inside(part.file, sheet.partsLevel == core::PartsLevel::Indented ? 1 : part.quantity, within, 0);
        if (sheet.partsLevel == core::PartsLevel::Indented) {
            rows.push_back(part);
            labels.emplace_back();
            for (std::size_t k = 0; k < within.size(); ++k) {
                within[k].item = 0;
                rows.push_back(within[k]);
                labels.push_back(std::to_string(part.item) + "." + std::to_string(k + 1));
            }
            continue;
        }
        for (PartsRow& each : within) {
            auto known = std::find_if(rows.begin(), rows.end(), [&](const PartsRow& r) { return r.file == each.file; });
            if (known != rows.end()) {
                known->quantity += each.quantity;
            } else {
                each.item = 0;
                rows.push_back(each);
                labels.emplace_back();
            }
        }
    }
    // Opened up, the parts are numbered anew in order; the balloons follow.
    const bool numberAnew = sheet.partsLevel == core::PartsLevel::PartsOnly;
    for (std::size_t r = 0; r < rows.size(); ++r) {
        const PartsRow& part = rows[r];
        Line line;
        line.file = part.file;
        line.item = part.item;
        line.label = labels[r];
        line.cells = {{"item", labels[r].empty() ? std::to_string(part.item) : labels[r]}, {"quantity", std::to_string(part.quantity)},
                      {"name", part.name},                 {"file", baseName(part.file)},
                      {"material", part.material}};
        for (const auto& [key, value] : part.properties) {
            line.cells["prop:" + key] = value;
        }
        bool hidden = false;
        for (const core::PartsEdit& edit : sheet.partsEdits) {
            if (edit.file == part.file || (!edit.file.empty() && edit.file == baseName(part.file))) {
                hidden = hidden || edit.hidden;
                for (const auto& [key, value] : edit.cells) {
                    line.cells[key] = value;
                }
            }
        }
        if (!hidden) {
            lines.push_back(std::move(line));
        }
    }
    for (const auto& extra : sheet.partsExtra) {
        Line line;
        line.cells = extra;
        lines.push_back(std::move(line));
    }
    if (!sheet.partsSort.empty()) {
        const std::string key = sheet.partsSort;
        const auto number = [](const std::string& text, double& out) {
            try {
                std::size_t used = 0;
                out = std::stod(text, &used);
                return used == text.size();
            } catch (...) {
                return false;
            }
        };
        const auto lower = [](std::string word) {
            std::transform(word.begin(), word.end(), word.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
            return word;
        };
        std::stable_sort(lines.begin(), lines.end(), [&](const Line& a, const Line& b) {
            const auto fa = a.cells.find(key), fb = b.cells.find(key);
            const std::string ta = fa == a.cells.end() ? std::string() : fa->second;
            const std::string tb = fb == b.cells.end() ? std::string() : fb->second;
            double na = 0.0, nb = 0.0;
            const bool before = number(ta, na) && number(tb, nb) ? na < nb : lower(ta) < lower(tb);
            const bool after = number(ta, na) && number(tb, nb) ? nb < na : lower(tb) < lower(ta);
            return sheet.partsDescending ? after : before;
        });
    }
    int next = 0;
    for (const Line& line : lines) {
        if (line.item > 0) {
            next = std::max(next, line.item);
        }
    }
    int counted = 0;
    for (std::size_t i = 0; i < lines.size(); ++i) {
        Line& line = lines[i];
        if (!line.label.empty()) {
            // An indented part keeps its "2.1".
        } else if (sheet.partsRenumber || numberAnew) {
            const int shown = ++counted;
            if (line.item > 0) {
                table.renumbered[line.item] = shown;
            }
            line.cells["item"] = std::to_string(shown);
        } else if (line.cells["item"].empty()) {
            line.cells["item"] = std::to_string(++next);
        }
        std::vector<std::string> cells;
        for (const core::PartsColumn& column : table.columns) {
            const auto found = line.cells.find(column.key);
            cells.push_back(found == line.cells.end() ? std::string() : found->second);
        }
        table.rows.push_back(std::move(cells));
        table.files.push_back(line.file);
    }
    return table;
}

std::optional<HoleCallout> holeCalloutOf(const Kernel::HoleProbe& given) {
    if (given.steps.empty() || (!given.openStart && !given.openEnd)) {
        return std::nullopt;
    }
    // From the entry: the open end; of two, the one with the wider step (a counterbore's).
    Kernel::HoleProbe probe = given;
    const auto widest = [](const Kernel::HoleStep& s) { return std::max(s.radiusFrom, s.radiusTo); };
    bool fromEnd = given.openEnd && !given.openStart;
    if (given.openEnd && given.openStart) {
        fromEnd = widest(given.steps.back()) > widest(given.steps.front()) + 1e-6;
    }
    if (fromEnd) {
        for (Kernel::HoleStep& s : probe.steps) {
            s = {-s.to, -s.from, s.radiusTo, s.radiusFrom, s.cone};
        }
        std::sort(probe.steps.begin(), probe.steps.end(),
                  [](const Kernel::HoleStep& a, const Kernel::HoleStep& b) { return a.from < b.from; });
    }
    const double entry = probe.steps.front().from;
    HoleCallout hole;
    const Kernel::HoleStep* bore = nullptr;
    for (const Kernel::HoleStep& s : probe.steps) {
        if (!s.cone && (bore == nullptr || s.radiusFrom < bore->radiusFrom - 1e-6)) {
            bore = &s;
        }
    }
    if (bore == nullptr) {
        return std::nullopt;
    }
    hole.diameter = 2.0 * bore->radiusFrom;
    const bool through = given.openStart && given.openEnd;
    if (!through) {
        // The bore's own depth, not its drill point's.
        double bottom = bore->to;
        for (const Kernel::HoleStep& s : probe.steps) {
            if (!s.cone && std::abs(s.radiusFrom - bore->radiusFrom) < 1e-6) {
                bottom = std::max(bottom, s.to);
            }
        }
        hole.depth = bottom - entry;
    }
    const Kernel::HoleStep& first = probe.steps.front();
    if (std::abs(first.from - entry) < 1e-6 && &first != bore) {
        if (first.cone && first.radiusFrom > first.radiusTo + 1e-6 && first.to > first.from) {
            hole.countersink = 2.0 * first.radiusFrom;
            hole.countersinkAngle =
                std::round(2.0 * std::atan((first.radiusFrom - first.radiusTo) / (first.to - first.from)) * 180.0 / 3.14159265358979323846);
        } else if (!first.cone && first.radiusFrom > bore->radiusFrom + 1e-6) {
            hole.counterbore = 2.0 * first.radiusFrom;
            hole.counterboreDepth = first.to - entry;
        }
    }
    return hole;
}

std::string holeCalloutText(const HoleCallout& hole, core::DrawingStandard standard, std::optional<core::DrawingStandard> numbers) {
    const bool asme = standard == core::DrawingStandard::ASME;
    const core::DrawingStandard decimals = numbers.value_or(standard);
    const std::string diameter = "\xE2\x8C\x80", depth = "\xE2\x86\xA7", counterbore = "\xE2\x8C\xB4", countersink = "\xE2\x8C\xB5";
    const auto n = [&](double value) { return core::formatValue(value, -1, decimals); };
    std::vector<std::string> lines;
    const std::string many = hole.count > 1 ? std::to_string(hole.count) + (asme ? "X " : "\xC3\x97 ") : std::string();
    if (hole.thread > 0.0) {
        std::string line = "M" + n(hole.thread);
        if (hole.threadDepth > 0.0) {
            line += " " + depth + n(hole.threadDepth);
        } else if (asme) {
            line += " THRU";
        }
        lines.push_back(line);
        if (hole.depth > 0.0) {
            lines.push_back(diameter + n(hole.diameter) + " " + depth + n(hole.depth));
        }
    } else {
        std::string line = diameter + n(hole.diameter);
        if (hole.depth > 0.0) {
            line += " " + depth + n(hole.depth);
        } else if (asme) {
            line += " THRU";
        }
        lines.push_back(line);
    }
    if (hole.counterbore > 0.0) {
        lines.push_back(counterbore + diameter + n(hole.counterbore) + " " + depth + n(hole.counterboreDepth));
    }
    if (hole.countersink > 0.0) {
        lines.push_back(countersink + diameter + n(hole.countersink) + " \xC3\x97 " + n(hole.countersinkAngle) + "\xC2\xB0");
    }
    std::string text = many;
    for (std::size_t i = 0; i < lines.size(); ++i) {
        text += (i ? "\n" : "") + lines[i];
    }
    return text;
}

std::vector<core::Explode> DrawingBuilder::autoExplode(const core::Drawing& drawing, core::ViewId viewId, double factor, double least) {
    std::vector<core::Explode> steps;
    const core::DrawingView* view = drawing.findView(viewId);
    if (view == nullptr) {
        return steps;
    }
    const Model& found = model(drawing.viewSource(*view));
    struct Part {
        core::ComponentId id;
        core::Vec3d middle, half;
    };
    std::vector<Part> parts;
    for (const auto& [id, shape] : found.components) {
        if (const auto box = m_kernel.boundingBox(shape)) {
            const auto& b = *box;
            parts.push_back({id, {(b[0] + b[3]) / 2.0, (b[1] + b[4]) / 2.0, (b[2] + b[5]) / 2.0},
                             {(b[3] - b[0]) / 2.0, (b[4] - b[1]) / 2.0, (b[5] - b[2]) / 2.0}});
        }
    }
    if (parts.size() < 2) {
        return steps;
    }
    // The biggest part stays; each other moves straight away from it along the axis it lies
    // furthest out on, clear of it and then 'factor' times its own size (at least 'least') more.
    const auto bulk = [](const Part& p) { return p.half[0] * p.half[1] * p.half[2]; };
    const Part anchor = *std::max_element(parts.begin(), parts.end(), [&](const Part& a, const Part& b) { return bulk(a) < bulk(b); });
    const core::Vec3d up = drawing.viewOrientation(*view).up();
    for (const Part& part : parts) {
        if (part.id == anchor.id) {
            continue;
        }
        core::Vec3d away{part.middle[0] - anchor.middle[0], part.middle[1] - anchor.middle[1], part.middle[2] - anchor.middle[2]};
        // How far out it lies on each axis, beside the anchor's own size.
        int axis = 0;
        double best = -1e300;
        for (int k = 0; k < 3; ++k) {
            const double out = std::abs(away[k]) / std::max(anchor.half[k] + part.half[k], 1e-9);
            if (out > best + 1e-9) {
                best = out;
                axis = k;
            }
        }
        double sign = away[axis] >= 0.0 ? 1.0 : -1.0;
        if (std::abs(away[axis]) < 1e-6) {
            // In the middle: along the view's up, on its biggest axis.
            axis = 0;
            for (int k = 1; k < 3; ++k) {
                if (std::abs(up[k]) > std::abs(up[axis])) {
                    axis = k;
                }
            }
            sign = up[axis] >= 0.0 ? 1.0 : -1.0;
        }
        const double clear = std::max(0.0, anchor.half[axis] + part.half[axis] - std::abs(away[axis]));
        core::Explode step{part.id, {0.0, 0.0, 0.0}};
        step.offset[axis] = sign * (clear + factor * std::max(least, 2.0 * part.half[axis]));
        steps.push_back(step);
    }
    return steps;
}

std::optional<std::string> DrawingBuilder::holeCallout(const core::Drawing& drawing, core::ViewId viewId,
                                                       const std::array<double, 2>& centre) {
    const core::DrawingView* view = drawing.findView(viewId);
    if (view == nullptr) {
        return std::nullopt;
    }
    const Model& found = model(drawing.modelKey(*view));
    const ProjectedView* seen = viewProjection(drawing, *view);
    if (found.shape.isNull() || seen == nullptr) {
        return std::nullopt;
    }
    const core::ViewOrientation looks = drawing.viewOrientation(*view);
    const core::Vec3d up = looks.up();
    const auto calloutAt = [&](const std::array<double, 2>& c) -> std::optional<HoleCallout> {
        const std::array<double, 3> point{c[0] * looks.right[0] + c[1] * up[0], c[0] * looks.right[1] + c[1] * up[1],
                                          c[0] * looks.right[2] + c[1] * up[2]};
        const std::array<double, 3> into{-looks.eye[0], -looks.eye[1], -looks.eye[2]};
        const Kernel::HoleProbe probe = m_kernel.holeAlong(found.shape, point, into);
        auto hole = holeCalloutOf(probe);
        if (!hole) {
            return hole;
        }
        // Its thread: a cosmetic one on the same axis.
        for (const BuildResult::ThreadMark& thread : found.threads) {
            if (!thread.internal) {
                continue;
            }
            const double along = thread.axis[0] * into[0] + thread.axis[1] * into[1] + thread.axis[2] * into[2];
            if (std::abs(std::abs(along) - 1.0) > 1e-6) {
                continue;
            }
            const std::array<double, 3> off{thread.origin[0] - point[0], thread.origin[1] - point[1], thread.origin[2] - point[2]};
            const double t = off[0] * into[0] + off[1] * into[1] + off[2] * into[2];
            const double side = std::hypot(off[0] - t * into[0], off[1] - t * into[1], off[2] - t * into[2]);
            if (side > 1e-3) {
                continue;
            }
            hole->thread = thread.major;
            hole->threadDepth = thread.through ? 0.0 : thread.length;
            if (hole->depth > 0.0 && hole->threadDepth > 0.0 && hole->threadDepth >= hole->depth - 1e-6) {
                hole->threadDepth = hole->depth;  // threaded to the bottom
            }
        }
        return hole;
    };
    auto hole = calloutAt(centre);
    if (!hole) {
        return std::nullopt;
    }
    const core::Sheet* sheet = nullptr;
    if (const auto index = drawing.sheetOf(viewId)) {
        sheet = &drawing.sheets[*index];
    }
    const core::DrawingStandard numbers = sheet ? sheet->numbers() : core::DrawingStandard::ISO;
    const core::DrawingStandard standard = sheet ? sheet->standard : core::DrawingStandard::ISO;
    // Holes alike: the other middles of whole circles the view shows with the same callout.
    const std::string mine = holeCalloutText(*hole, standard, numbers);
    std::vector<std::array<double, 2>> centres;
    for (const ProjectedEdge& edge : seen->edges) {
        if (!edge.round || edge.to - edge.from < 2.0 * 3.14159265358979323846 - 1e-6 || edge.kind != ProjectedEdge::Kind::Visible) {
            continue;
        }
        if (std::none_of(centres.begin(), centres.end(),
                         [&](const auto& c) { return std::hypot(c[0] - edge.centre[0], c[1] - edge.centre[1]) < 1e-6; })) {
            centres.push_back(edge.centre);
        }
    }
    int count = 0;
    for (const auto& c : centres) {
        if (std::hypot(c[0] - centre[0], c[1] - centre[1]) < 1e-6) {
            ++count;
            continue;
        }
        const auto other = calloutAt(c);
        if (other && holeCalloutText(*other, standard, numbers) == mine) {
            ++count;
        }
    }
    hole->count = std::max(1, count);
    return holeCalloutText(*hole, standard, numbers);
}

std::optional<core::Annotation> DrawingBuilder::holeCalloutNote(const core::Drawing& drawing, core::ViewId viewId,
                                                                 const std::array<double, 2>& near, const core::Point2& place) {
    const core::DrawingView* view = drawing.findView(viewId);
    const ProjectedView* seen = view ? viewProjection(drawing, *view) : nullptr;
    if (seen == nullptr) {
        return std::nullopt;
    }
    // The middle of the circle the point lies in (the smallest round it), or on.
    std::array<double, 2> centre = near;
    double best = 1e300;
    for (const ProjectedEdge& edge : seen->edges) {
        if (!edge.round || edge.to - edge.from < 2.0 * 3.14159265358979323846 - 1e-6 || edge.kind != ProjectedEdge::Kind::Visible) {
            continue;
        }
        const double off = std::hypot(edge.centre[0] - near[0], edge.centre[1] - near[1]);
        if (off <= edge.radius * 1.05 && off < best) {
            best = off;
            centre = edge.centre;
        }
    }
    const auto text = holeCallout(drawing, viewId, centre);
    if (!text) {
        return std::nullopt;
    }
    double radius = 0.0;
    for (const ProjectedEdge& edge : seen->edges) {
        if (edge.round && edge.kind == ProjectedEdge::Kind::Visible &&
            std::hypot(edge.centre[0] - centre[0], edge.centre[1] - centre[1]) < 1e-6) {
            radius = std::max(radius, edge.radius);
        }
    }
    core::Annotation note;
    note.view = viewId;
    note.kind = core::AnnotationKind::Note;
    note.text = *text;
    note.place = place;
    double dx = place.x - centre[0], dy = place.y - centre[1];
    const double far = std::hypot(dx, dy);
    if (far < 1e-9) {
        dx = 1.0;
        dy = 1.0;
    }
    const double k = radius / std::hypot(dx, dy);
    note.points = {{centre[0] + dx * k, centre[1] + dy * k}};
    return note;
}

std::vector<core::Annotation> DrawingBuilder::modelDimensions(const core::Drawing& drawing, core::ViewId viewId) {
    std::vector<core::Annotation> made;
    const core::DrawingView* view = drawing.findView(viewId);
    const auto sheetIndex = drawing.sheetOf(viewId);
    if (view == nullptr || !sheetIndex || view->kind == core::ViewKind::Flat || view->kind == core::ViewKind::Detail) {
        return made;
    }
    const Model& found = model(drawing.modelKey(*view));
    if (!found.part) {
        return made;
    }
    const core::Document& part = *found.part;
    const core::ViewOrientation looks = drawing.viewOrientation(*view);
    const core::Vec3d up = looks.up();
    const auto dot3 = [](const std::array<double, 3>& a, const std::array<double, 3>& b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; };
    const auto flat = [&](const std::array<double, 3>& p) { return core::Point2{dot3(p, looks.right), dot3(p, up)}; };
    const core::Sheet& sheet = drawing.sheets[*sheetIndex];
    // Already there: a dimension of the same kind between the same points.
    const auto known = [&](const core::Annotation& a) {
        const auto same = [](const core::Point2& p, const core::Point2& q) { return std::hypot(p.x - q.x, p.y - q.y) < 1e-4; };
        const auto alike = [&](const core::Annotation& b) {
            if (b.view != a.view || b.kind != a.kind) {
                return false;
            }
            if (a.kind == core::AnnotationKind::Radius || a.kind == core::AnnotationKind::Diameter) {
                return same(a.centre, b.centre) && std::abs(a.radius - b.radius) < 1e-4;
            }
            if (a.points.size() != b.points.size() || a.points.size() < 2) {
                return false;
            }
            return (same(a.points[0], b.points[0]) && same(a.points[1], b.points[1])) ||
                   (a.points.size() == 2 && same(a.points[0], b.points[1]) && same(a.points[1], b.points[0]));
        };
        return std::any_of(sheet.annotations.begin(), sheet.annotations.end(), alike) || std::any_of(made.begin(), made.end(), alike);
    };
    const auto add = [&](core::Annotation a) {
        a.view = viewId;
        if (!known(a)) {
            made.push_back(std::move(a));
        }
    };
    // A linear dimension between two view points: level or plumb when the sketch's own axis is.
    const auto linear = [&](core::Point2 p, core::Point2 q, core::Point2 place, std::optional<core::Vec3d> along) {
        core::Annotation a;
        a.points = {p, q};
        a.place = place;
        a.kind = core::AnnotationKind::Aligned;
        const double dx = q.x - p.x, dy = q.y - p.y;
        if (along) {
            const double ax = dot3(*along, looks.right), ay = dot3(*along, up);
            if (std::abs(ay) < 1e-6) a.kind = core::AnnotationKind::Horizontal;
            else if (std::abs(ax) < 1e-6) a.kind = core::AnnotationKind::Vertical;
        } else if (std::abs(dy) < 1e-6) {
            a.kind = core::AnnotationKind::Horizontal;
        } else if (std::abs(dx) < 1e-6) {
            a.kind = core::AnnotationKind::Vertical;
        }
        if (std::hypot(dx, dy) < 1e-6 && a.kind == core::AnnotationKind::Aligned) {
            return;
        }
        if ((a.kind == core::AnnotationKind::Horizontal && std::abs(dx) < 1e-6) || (a.kind == core::AnnotationKind::Vertical && std::abs(dy) < 1e-6)) {
            return;  // nothing to see along that way
        }
        add(a);
    };
    for (const core::Feature& feature : part.features()) {
        if (feature.suppressed || !feature.sketch || !part.isActive(feature.id)) {
            continue;
        }
        const core::Sketch& sketch = *feature.sketch;
        const core::SketchFrame frame = core::frameOf(sketch);
        if (std::abs(dot3(frame.normal, looks.eye)) < 1.0 - 1e-6) {
            continue;  // not seen square on
        }
        const auto at = [&](const core::Point2& p) { return flat(frame.point(p)); };
        const auto point = [&](const core::PointRef& ref) -> std::optional<core::Point2> {
            const auto index = static_cast<std::size_t>(ref.index);
            switch (ref.kind) {
                case core::PointKind::Origin: return core::Point2{0.0, 0.0};
                case core::PointKind::Fixed: return ref.at;
                case core::PointKind::LineStart: if (index < sketch.lines.size()) return sketch.lines[index].a; break;
                case core::PointKind::LineEnd: if (index < sketch.lines.size()) return sketch.lines[index].b; break;
                case core::PointKind::CircleCenter: if (index < sketch.circles.size()) return sketch.circles[index].center; break;
                case core::PointKind::ArcStart: if (index < sketch.arcs.size()) return sketch.arcs[index].a; break;
                case core::PointKind::ArcEnd: if (index < sketch.arcs.size()) return sketch.arcs[index].b; break;
                case core::PointKind::ArcCenter: if (index < sketch.arcs.size()) return sketch.arcs[index].center; break;
            }
            return std::nullopt;
        };
        const core::Vec3d alongX = frame.x, alongY = frame.y;
        for (const core::SketchConstraint& c : sketch.constraints) {
            if (!c.isDimension() || c.driven) {
                continue;
            }
            const core::Point2 place = at(c.label);
            const auto e = static_cast<std::size_t>(c.entity);
            switch (c.type) {
                case core::ConstraintType::Length:
                    if (e < sketch.lines.size() && !sketch.lines[e].construction) {
                        linear(at(sketch.lines[e].a), at(sketch.lines[e].b), place, std::nullopt);
                    }
                    break;
                case core::ConstraintType::DistanceX:
                case core::ConstraintType::DistanceY:
                case core::ConstraintType::Distance: {
                    const auto a = point(c.a), b = point(c.b);
                    if (a && b) {
                        linear(at(*a), at(*b), place,
                               c.type == core::ConstraintType::DistanceX   ? std::optional<core::Vec3d>(alongX)
                               : c.type == core::ConstraintType::DistanceY ? std::optional<core::Vec3d>(alongY)
                                                                            : std::nullopt);
                    }
                    break;
                }
                case core::ConstraintType::LineDistance:
                case core::ConstraintType::EdgeDistance: {
                    const auto a = point(c.a);
                    core::Point2 from, way;
                    if (c.type == core::ConstraintType::LineDistance) {
                        if (e >= sketch.lines.size()) break;
                        from = sketch.lines[e].a;
                        way = {sketch.lines[e].b.x - from.x, sketch.lines[e].b.y - from.y};
                    } else {
                        const auto b = point(c.b);
                        if (!b) break;
                        from = *b;
                        way = c.axis;
                    }
                    const double ll = way.x * way.x + way.y * way.y;
                    if (!a || ll < 1e-18) break;
                    const double t = ((a->x - from.x) * way.x + (a->y - from.y) * way.y) / ll;
                    const core::Point2 foot{from.x + way.x * t, from.y + way.y * t};
                    linear(at(*a), at(foot), place, std::nullopt);
                    break;
                }
                case core::ConstraintType::Diameter:
                case core::ConstraintType::Radius: {
                    core::Annotation a;
                    if (c.type == core::ConstraintType::Diameter && e < sketch.circles.size()) {
                        a.kind = core::AnnotationKind::Diameter;
                        a.centre = at(sketch.circles[e].center);
                        a.radius = sketch.circles[e].radius;
                    } else if (c.type == core::ConstraintType::Radius && e < sketch.arcs.size()) {
                        const core::SketchArc& arc = sketch.arcs[e];
                        a.kind = core::AnnotationKind::Radius;
                        a.centre = at(arc.center);
                        a.radius = std::hypot(arc.a.x - arc.center.x, arc.a.y - arc.center.y);
                    } else {
                        break;
                    }
                    a.place = place;
                    if (std::hypot(place.x - a.centre.x, place.y - a.centre.y) < 1e-6) {
                        a.place = {a.centre.x + a.radius * 1.5, a.centre.y + a.radius * 1.5};
                    }
                    add(a);
                    break;
                }
                case core::ConstraintType::Angle: {
                    const auto e2 = static_cast<std::size_t>(c.entity2);
                    if (e >= sketch.lines.size() || e2 >= sketch.lines.size()) break;
                    core::SketchLine first = sketch.lines[e], second = sketch.lines[e2];
                    if (c.sector & 1) std::swap(first.a, first.b);
                    if (c.sector & 2) std::swap(second.a, second.b);
                    core::Annotation a;
                    a.kind = core::AnnotationKind::Angle;
                    a.points = {at(first.a), at(first.b), at(second.a), at(second.b)};
                    a.place = place;
                    if (core::measuredValue(a)) {
                        add(a);
                    }
                    break;
                }
                default:
                    break;
            }
        }
    }
    // The depths of extrusions and cuts, seen from the side: from the sketch's plane to the far
    // one, beside the profile.
    for (const core::Feature& feature : part.features()) {
        if (feature.suppressed || !part.isActive(feature.id) ||
            (feature.type != core::FeatureType::Extrude && feature.type != core::FeatureType::Cut)) {
            continue;
        }
        const auto param = [&](const char* name, double fallback) {
            const auto it = feature.params.find(name);
            return it == feature.params.end() ? fallback : it->second;
        };
        const double depth = param(kParamDepth, 0.0);
        if (!(depth > 0.0) || param(kParamThrough, 0.0) != 0.0) {
            continue;
        }
        std::vector<core::FeatureId> sketches = feature.sketches;
        if (sketches.empty()) {
            sketches.push_back(static_cast<core::FeatureId>(param(kParamSketch, 0.0)));
        }
        const core::Feature* sketchFeature = sketches.empty() ? nullptr : part.find(sketches.front());
        if (sketchFeature == nullptr || !sketchFeature->sketch) {
            continue;
        }
        const core::SketchFrame frame = core::frameOf(*sketchFeature->sketch);
        if (std::abs(dot3(frame.normal, looks.eye)) > 1e-6) {
            continue;  // not seen from the side
        }
        // How the profile spreads across the view, square to the depth.
        double sign = param(kParamFlip, 0.0) != 0.0 ? -1.0 : 1.0;
        if (sketchFeature->sketch->flipped) {
            sign = -sign;
        }
        if (feature.type == core::FeatureType::Cut) {
            sign = -sign;
        }
        const bool symmetric = param(kParamSymmetric, 0.0) != 0.0;
        const double start = symmetric ? -depth / 2.0 : 0.0, end = symmetric ? depth / 2.0 : depth * sign;
        std::vector<core::Point2> profile;
        for (const auto& line : sketchFeature->sketch->lines) {
            if (!line.construction) {
                profile.push_back(line.a);
                profile.push_back(line.b);
            }
        }
        for (const auto& circle : sketchFeature->sketch->circles) {
            profile.push_back({circle.center.x - circle.radius, circle.center.y - circle.radius});
            profile.push_back({circle.center.x + circle.radius, circle.center.y + circle.radius});
        }
        if (profile.empty()) {
            continue;
        }
        // The point of the profile furthest out across the view, on the 'side' of positive across.
        const auto at = [&](const core::Point2& p) { return flat(frame.point(p)); };
        const core::Vec3d n = frame.normal;
        const core::Point2 nv{dot3(n, looks.right), dot3(n, up)};
        const core::Point2 across{-nv.y, nv.x};
        core::Point2 best = at(profile.front());
        double far = -1e300;
        for (const core::Point2& p : profile) {
            const core::Point2 v = at(p);
            const double out = v.x * across.x + v.y * across.y;
            if (out > far) {
                far = out;
                best = v;
            }
        }
        const core::Point2 a{best.x + nv.x * start, best.y + nv.y * start}, b{best.x + nv.x * end, best.y + nv.y * end};
        const double off = 10.0 / std::max(drawing.viewScale(*view), 1e-6);
        const core::Point2 place{(a.x + b.x) / 2.0 + across.x * off, (a.y + b.y) / 2.0 + across.y * off};
        linear(a, b, place, n);
    }
    return made;
}

namespace {

// The edges of a view in a grid, to find quickly whether a point lies on one.
class EdgeGrid {
public:
    explicit EdgeGrid(const ProjectedView& seen, bool visibleOnly = false) : m_seen(seen) {
        m_x0 = seen.box[0];
        m_y0 = seen.box[1];
        const double w = std::max(seen.box[2] - seen.box[0], 1e-6), h = std::max(seen.box[3] - seen.box[1], 1e-6);
        m_cell = std::max(w, h) / 64.0;
        m_nx = static_cast<int>(w / m_cell) + 1;
        m_ny = static_cast<int>(h / m_cell) + 1;
        m_cells.resize(static_cast<std::size_t>(m_nx * m_ny));
        for (std::size_t e = 0; e < seen.edges.size(); ++e) {
            const ProjectedEdge& edge = seen.edges[e];
            if (visibleOnly && edge.kind != ProjectedEdge::Kind::Visible) {
                continue;
            }
            if (edge.round) {
                add(e, edge.centre[0] - edge.radius, edge.centre[1] - edge.radius, edge.centre[0] + edge.radius,
                    edge.centre[1] + edge.radius);
                continue;
            }
            for (std::size_t i = 0; i + 1 < edge.points.size(); ++i) {
                const auto& a = edge.points[i];
                const auto& b = edge.points[i + 1];
                add(e, std::min(a[0], b[0]), std::min(a[1], b[1]), std::max(a[0], b[0]), std::max(a[1], b[1]));
            }
        }
    }

    // Whether the point lies on an edge, within 'tol'.
    bool onEdge(const core::Point2& p, double tol) const {
        const int cx = cellX(p.x), cy = cellY(p.y);
        for (int y = cy - 1; y <= cy + 1; ++y) {
            for (int x = cx - 1; x <= cx + 1; ++x) {
                if (x < 0 || y < 0 || x >= m_nx || y >= m_ny) {
                    continue;
                }
                for (const std::size_t e : m_cells[static_cast<std::size_t>(y * m_nx + x)]) {
                    if (distance(m_seen.edges[e], p) <= tol) {
                        return true;
                    }
                }
            }
        }
        return false;
    }

private:
    static double distance(const ProjectedEdge& edge, const core::Point2& p) {
        if (edge.round) {
            const double dx = p.x - edge.centre[0], dy = p.y - edge.centre[1];
            const double off = std::fabs(std::hypot(dx, dy) - edge.radius);
            if (edge.to - edge.from >= 2.0 * kPi - 1e-6) {
                return off;
            }
            double a = std::atan2(dy, dx);
            while (a < edge.from - 1e-9) a += 2.0 * kPi;
            while (a > edge.from + 2.0 * kPi) a -= 2.0 * kPi;
            if (a <= edge.to + 1e-6) {
                return off;
            }
            double best = std::numeric_limits<double>::max();
            for (const auto& end : {edge.points.front(), edge.points.back()}) {
                best = std::min(best, std::hypot(p.x - end[0], p.y - end[1]));
            }
            return edge.points.empty() ? off : best;
        }
        double best = std::numeric_limits<double>::max();
        for (std::size_t i = 0; i + 1 < edge.points.size(); ++i) {
            const auto& a = edge.points[i];
            const auto& b = edge.points[i + 1];
            const double vx = b[0] - a[0], vy = b[1] - a[1], len2 = vx * vx + vy * vy;
            double t = len2 > 0.0 ? ((p.x - a[0]) * vx + (p.y - a[1]) * vy) / len2 : 0.0;
            t = std::clamp(t, 0.0, 1.0);
            best = std::min(best, std::hypot(p.x - (a[0] + t * vx), p.y - (a[1] + t * vy)));
        }
        if (edge.points.size() == 1) {
            best = std::hypot(p.x - edge.points[0][0], p.y - edge.points[0][1]);
        }
        return best;
    }
    int cellX(double x) const { return static_cast<int>(std::floor((x - m_x0) / m_cell)); }
    int cellY(double y) const { return static_cast<int>(std::floor((y - m_y0) / m_cell)); }
    void add(std::size_t edge, double x0, double y0, double x1, double y1) {
        const int ax = std::clamp(cellX(x0), 0, m_nx - 1), bx = std::clamp(cellX(x1), 0, m_nx - 1);
        const int ay = std::clamp(cellY(y0), 0, m_ny - 1), by = std::clamp(cellY(y1), 0, m_ny - 1);
        for (int y = ay; y <= by; ++y) {
            for (int x = ax; x <= bx; ++x) {
                auto& cell = m_cells[static_cast<std::size_t>(y * m_nx + x)];
                if (cell.empty() || cell.back() != edge) {
                    cell.push_back(edge);
                }
            }
        }
    }

    const ProjectedView& m_seen;
    double m_x0 = 0.0, m_y0 = 0.0, m_cell = 1.0;
    int m_nx = 1, m_ny = 1;
    std::vector<std::vector<std::size_t>> m_cells;
};

}  // namespace

std::vector<core::Annotation> DrawingBuilder::autoBalloons(const core::Drawing& drawing, core::ViewId viewId,
                                                           const std::function<bool(const PartsRow&)>& wanted) {
    std::vector<core::Annotation> made;
    const core::DrawingView* view = drawing.findView(viewId);
    const auto sheetIndex = drawing.sheetOf(viewId);
    if (view == nullptr || !sheetIndex) {
        return made;
    }
    const Model& found = model(drawing.modelKey(*view));
    if (found.rowShapes.empty()) {
        return made;
    }
    const SheetPicture picture = draw(drawing, *sheetIndex);
    const auto frame = picture.frames.find(viewId);
    const auto box = picture.views.find(viewId);
    const ProjectedView* seen = viewProjection(drawing, *view);
    if (frame == picture.frames.end() || box == picture.views.end() || seen == nullptr) {
        return made;
    }
    const core::Sheet& sheet = drawing.sheets[*sheetIndex];
    const core::ViewOrientation looks = drawing.viewOrientation(*view);
    const double scale = frame->second.scale;
    const double extent = std::max(m_kernel.extent(found.shape), 1.0);
    const double tolerance = std::clamp(extent * 2e-4, 0.002, 0.05);
    const double near = 0.3 / scale;  // in the view's plane
    // The visible edges of the whole view: a point of a part on one of them is seen.
    const EdgeGrid grid(*seen, true);
    const auto onView = [&](const std::array<double, 2>& p) { return grid.onEdge({p[0], p[1]}, near); };
    const core::DrawingStyle style = sheet.style();
    struct Pending {
        std::string item;
        std::array<double, 2> tip;  // on the paper
    };
    std::vector<Pending> pending;
    for (const PartsRow& row : found.parts) {
        const std::string item = std::to_string(row.item);
        const bool has = std::any_of(sheet.annotations.begin(), sheet.annotations.end(), [&](const core::Annotation& a) {
            return a.kind == core::AnnotationKind::Balloon && a.view == viewId &&
                   (a.text == item || std::find(a.stack.begin(), a.stack.end(), item) != a.stack.end());
        });
        const auto shape = found.rowShapes.find(row.file);
        if ((wanted && !wanted(row)) || has || shape == found.rowShapes.end() || shape->second.isNull()) {
            continue;
        }
        char way[160];
        std::snprintf(way, sizeof way, " %.9g %.9g %.9g %.9g %.9g %.9g", looks.eye[0], looks.eye[1], looks.eye[2], looks.right[0], looks.right[1], looks.right[2]);
        const auto [known, fresh] = found.alone.try_emplace(row.file + way);
        if (fresh) known->second = m_kernel.projectEdges(shape->second, looks.eye, looks.right, false, false, tolerance, 400);
        const ProjectedView& alone = known->second;
        std::vector<std::array<double, 2>> candidates;
        std::vector<std::array<double, 2>> along;   // to a neighbour on the same edge, a little away
        std::vector<char> sure;                      // its edge ends in a corner that is seen too
        // Where two of its edges are seen to meet: one that only happens to lie on another part's line has none.
        std::map<std::array<long long, 2>, std::vector<std::array<double, 2>>> meeting;
        const auto spot = [&](const std::array<double, 2>& p) { return std::array<long long, 2>{std::llround(p[0] * scale / 0.05), std::llround(p[1] * scale / 0.05)}; };
        const auto ends = [&](const ProjectedEdge& edge, auto&& use) {
            const std::size_t n = edge.points.size();
            for (const auto& [at, next] : {std::pair{edge.points[0], edge.points[1]}, std::pair{edge.points[n - 1], edge.points[n - 2]}}) use(at, next);
        };
        for (const ProjectedEdge& edge : alone.edges) {
            if (edge.kind != ProjectedEdge::Kind::Visible || edge.points.size() < 2) continue;
            ends(edge, [&](const std::array<double, 2>& at, const std::array<double, 2>& next) {
                const double dx = next[0] - at[0], dy = next[1] - at[1], gap = std::hypot(dx, dy);
                if (gap < 1e-9) return;
                const double step = std::min(1.5 / scale / gap, 0.4);
                if (onView(at) && onView({at[0] + dx * step, at[1] + dy * step})) meeting[spot(at)].push_back({dx / gap, dy / gap});
            });
        }
        const auto corner = [&](const std::array<double, 2>& p) {
            const auto found1 = meeting.find(spot(p));
            if (found1 == meeting.end()) return false;
            for (const auto& a : found1->second)
                if (std::fabs(a[0] * found1->second.front()[1] - a[1] * found1->second.front()[0]) > 0.05) return true;
            return false;
        };
        for (const ProjectedEdge& edge : alone.edges) {
            if (edge.kind != ProjectedEdge::Kind::Visible) {
                continue;
            }
            bool seenEnd = false;
            if (edge.points.size() > 1) ends(edge, [&](const std::array<double, 2>& at, const std::array<double, 2>&) { seenEnd = seenEnd || corner(at); });
            for (std::size_t i = 0; i < edge.points.size(); ++i) {
                const auto& at = edge.points[i];
                const auto& next = i + 1 < edge.points.size() ? edge.points[i + 1] : edge.points[i > 0 ? i - 1 : i];
                const double dx = next[0] - at[0], dy = next[1] - at[1], gap = std::hypot(dx, dy);
                const double step = gap > 1e-9 ? std::min(1.5 / scale / gap, 0.4) : 0.0;
                candidates.push_back(at);
                sure.insert(sure.end(), i + 1 < edge.points.size() ? 2 : 1, seenEnd);
                along.push_back({dx * step, dy * step});
                if (i + 1 < edge.points.size()) {
                    candidates.push_back({(at[0] + next[0]) / 2.0, (at[1] + next[1]) / 2.0});
                    along.push_back({dx * step, dy * step});
                }
            }
        }
        if (candidates.empty()) {
            continue;
        }
        std::array<double, 2> middle{0.0, 0.0};
        for (const auto& c : candidates) {
            middle[0] += c[0] / static_cast<double>(candidates.size());
            middle[1] += c[1] / static_cast<double>(candidates.size());
        }
        // The seen point nearest the middle of the part.
        double best = 1e300;
        std::optional<std::array<double, 2>> tip;
        const auto look = [&](bool only) {
            for (std::size_t i = 0; i < candidates.size(); ++i) {
                if (only && !sure[i]) continue;
                const auto& c = candidates[i];
                const double d = std::hypot(c[0] - middle[0], c[1] - middle[1]);
                // Its edge runs there, not only another one across a part that is behind.
                if (d < best && onView(c) && onView({c[0] + along[i][0], c[1] + along[i][1]})) {
                    best = d;
                    tip = c;
                }
            }
        };
        look(true);
        if (!tip) {
            // No corner of it is seen: only when a good part of its lines is, the rest lies behind others.
            std::size_t lies = 0;
            for (std::size_t i = 0; i < candidates.size(); ++i)
                if (onView(candidates[i]) && onView({candidates[i][0] + along[i][0], candidates[i][1] + along[i][1]})) ++lies;
            if (lies * 10 >= candidates.size() * 3) look(false);
        }
        if (tip) {
            pending.push_back({item, frame->second.toPaper({(*tip)[0], (*tip)[1]})});
        }
    }
    if (pending.empty()) {
        return made;
    }
    // Round the view, a balloon's width and a little away, on the side its leader comes from;
    // along a side in the order of the leaders, at least a balloon and a gap apart.
    const double r = std::max(2.0 * style.textHeight, 4.0);
    const double away = r + 8.0, spacing = 2.0 * r + 2.0;
    const double x0 = box->second[0] - away, y0 = box->second[1] - away, x1 = box->second[2] + away, y1 = box->second[3] + away;
    const double cx = (x0 + x1) / 2.0, cy = (y0 + y1) / 2.0;
    std::array<std::vector<std::size_t>, 4> sides;  // left, right, below, above
    // With many of them the rows above and below keep clear of the columns' ends.
    const double corner = pending.size() > 20 ? 2.0 * spacing : 0.0;
    for (std::size_t i = 0; i < pending.size(); ++i) {
        const double dx = (pending[i].tip[0] - cx) / std::max(1e-9, x1 - cx), dy = (pending[i].tip[1] - cy) / std::max(1e-9, y1 - cy);
        const int side = std::abs(dx) >= std::abs(dy) ? (dx < 0.0 ? 0 : 1) : (dy < 0.0 ? 2 : 3);
        sides[side].push_back(i);
    }
    // More than a side has room for: those nearest its ends go round the corner.
    for (int round = 0; round < 3; ++round) {
        for (int side = 0; side < 4; ++side) {
            auto& list = sides[side];
            const bool upright = side < 2;
            const std::size_t room = static_cast<std::size_t>(std::max(1.0, std::floor((upright ? y1 - y0 : x1 - x0 - corner) / spacing)));
            const auto along = [&](std::size_t i) { return upright ? pending[i].tip[1] : pending[i].tip[0]; };
            std::sort(list.begin(), list.end(), [&](std::size_t a, std::size_t b) { return along(a) < along(b); });
            while (list.size() > room) {
                const int low = upright ? 2 : 0, high = upright ? 3 : 1;   // the sides at this one's ends
                const bool toLow = sides[low].size() < sides[high].size();
                if (std::min(sides[low].size(), sides[high].size()) + 1 >= list.size()) break;
                sides[toLow ? low : high].push_back(toLow ? list.front() : list.back());
                list.erase(toLow ? list.begin() : std::prev(list.end()));
            }
        }
    }
    std::vector<std::array<double, 2>> places(pending.size());
    for (int side = 0; side < 4; ++side) {
        auto& list = sides[side];
        const bool upright = side < 2;  // balloons in a column
        std::sort(list.begin(), list.end(), [&](std::size_t a, std::size_t b) {
            return upright ? pending[a].tip[1] < pending[b].tip[1] : pending[a].tip[0] < pending[b].tip[0];
        });
        std::vector<double> along;
        for (const std::size_t i : list) {
            along.push_back(upright ? pending[i].tip[1] : pending[i].tip[0]);
        }
        for (std::size_t k = 1; k < along.size(); ++k) {
            along[k] = std::max(along[k], along[k - 1] + spacing);
        }
        // Pushed past the side's end: back the whole run up.
        const double end = upright ? y1 : x1 - corner / 2.0;
        if (!along.empty() && along.back() > end) {
            const double back = along.back() - end;
            for (double& a : along) {
                a -= back;
            }
        }
        for (std::size_t k = 0; k < list.size(); ++k) {
            places[list[k]] = upright ? std::array<double, 2>{side == 0 ? x0 : x1, along[k]}
                                      : std::array<double, 2>{along[k], side == 2 ? y0 : y1};
        }
    }
    // Inside the frame.
    const double inLeft = style.leftMargin + r + 2.0, inRight = picture.width - style.margin - r - 2.0;
    const double inBottom = style.margin + r + 2.0, inTop = picture.height - style.margin - r - 2.0;
    for (auto& place : places) {
        place[0] = std::clamp(place[0], inLeft, std::max(inLeft, inRight));
        place[1] = std::clamp(place[1], inBottom, std::max(inBottom, inTop));
    }
    for (std::size_t i = 0; i < pending.size(); ++i) {
        core::Annotation balloon;
        balloon.kind = core::AnnotationKind::Balloon;
        balloon.view = viewId;
        balloon.text = pending[i].item;
        balloon.points = {frame->second.fromPaper(pending[i].tip[0], pending[i].tip[1])};
        balloon.place = frame->second.fromPaper(places[i][0], places[i][1]);
        made.push_back(balloon);
    }
    return made;
}

std::pair<std::string, double> DrawingBuilder::modelMaterial(const std::string& source) {
    const Model& found = model(source);
    return {found.material, found.massKg};
}

std::map<std::string, std::string> DrawingBuilder::modelProperties(const std::string& source) {
    const Model& found = model(source);
    std::map<std::string, std::string> all;
    const std::string path = fileOfKey(source);
    const std::filesystem::path file(std::u8string(path.begin(), path.end()));
    const std::u8string stem = file.stem().u8string(), name = file.filename().u8string();
    all["Name"] = std::string(stem.begin(), stem.end());
    all["File"] = std::string(name.begin(), name.end());
    if (!found.material.empty()) {
        all["Material"] = found.material;
    }
    if (found.massKg > 0.0) {
        all["Mass"] = massText(found.massKg);
    }
    // Every drawing of the sheet asks: worked out once.
    if (found.box.first != found.shape.impl()) {
        found.box = {found.shape.impl(), found.shape.isNull() ? std::nullopt : m_kernel.boundingBox(found.shape)};
    }
    if (const auto& box = found.box.second) {
        std::array<double, 3> sides{(*box)[3] - (*box)[0], (*box)[4] - (*box)[1], (*box)[5] - (*box)[2]};
        std::sort(sides.begin(), sides.end(), std::greater<>());
        std::string size;
        for (const double side : sides) {
            size += (size.empty() ? "" : " \xC3\x97 ") + core::formatValue(side, -1, core::DrawingStandard::ISO);
        }
        all["Size"] = size;
    }
    for (const auto& [key, value] : found.properties) {
        all[key] = value;
    }
    return all;
}

std::optional<std::array<double, 2>> DrawingBuilder::modelSize(const std::string& source,
                                                              const core::ViewOrientation& orientation) {
    const ProjectedView* seen = projection(source, orientation);
    if (seen == nullptr || seen->edges.empty()) {
        return std::nullopt;
    }
    return std::array<double, 2>{seen->box[2] - seen->box[0], seen->box[3] - seen->box[1]};
}

std::optional<std::array<double, 2>> DrawingBuilder::viewHalfSize(const core::Drawing& drawing,
                                                                 const core::DrawingView& view) {
    const ProjectedView* seen = seenOf(drawing, view);
    if (seen == nullptr || seen->edges.empty()) {
        return std::nullopt;
    }
    const double scale = drawing.viewScale(view);
    return std::array<double, 2>{(seen->box[2] - seen->box[0]) * scale / 2.0, (seen->box[3] - seen->box[1]) * scale / 2.0};
}

SheetPicture DrawingBuilder::draw(const core::Drawing& drawing, std::size_t sheetIndex) {
    SheetPicture picture;
    if (sheetIndex >= drawing.sheets.size()) {
        return picture;
    }
    prefetchProjections(drawing, sheetIndex);
    const core::Sheet& sheet = drawing.sheets[sheetIndex];
    const core::DrawingStyle style = sheet.style();
    picture.style = style;
    const auto size = sheet.size();
    picture.width = size[0];
    picture.height = size[1];
    std::vector<Item>& items = picture.items;
    const double W = size[0], H = size[1];
    const double fx0 = style.leftMargin, fy0 = style.margin, fx1 = W - style.margin, fy1 = H - style.margin;

    // The frame, its centring marks and the grid reference zones (ISO 5457, ASME Y14.1).
    rectangle(items, fx0, fy0, fx1, fy1, Pen::Frame, "FRAME");
    for (const auto& [a, b] : std::vector<std::array<std::array<double, 2>, 2>>{
             {{{W / 2.0, 0.0}, {W / 2.0, fy0 + 5.0}}},
             {{{W / 2.0, H}, {W / 2.0, fy1 - 5.0}}},
             {{{0.0, H / 2.0}, {fx0 + 5.0, H / 2.0}}},
             {{{W, H / 2.0}, {fx1 - 5.0, H / 2.0}}}}) {
        Item mark = line(a[0], a[1], b[0], b[1], Pen::Frame);
        mark.layer = "FRAME";
        items.push_back(mark);
    }
    {
        const int across = std::max(2, static_cast<int>(std::lround((fx1 - fx0) / style.zone / 2.0)) * 2);
        const int down = std::max(2, static_cast<int>(std::lround((fy1 - fy0) / style.zone / 2.0)) * 2);
        const double stepX = (fx1 - fx0) / across, stepY = (fy1 - fy0) / down;
        const double outer = std::min(style.margin, 5.0);
        for (int i = 0; i <= across; ++i) {
            const double x = fx0 + i * stepX;
            if (i > 0 && i < across) {
                for (const auto& [from, to] : {std::array<double, 2>{fy0, fy0 - outer}, std::array<double, 2>{fy1, fy1 + outer}}) {
                    Item tick = line(x, from, x, to, Pen::Thin);
                    tick.layer = "FRAME";
                    items.push_back(tick);
                }
            }
            if (i < across) {
                const std::string label = std::to_string(i + 1);
                Item low = text(x + stepX / 2.0, fy0 - outer / 2.0, label, std::min(3.5, outer * 0.7), 1, 1);
                Item high = text(x + stepX / 2.0, fy1 + outer / 2.0, label, std::min(3.5, outer * 0.7), 1, 1);
                low.layer = high.layer = "FRAME";
                items.push_back(low);
                items.push_back(high);
            }
        }
        for (int j = 0; j <= down; ++j) {
            const double y = fy1 - j * stepY;
            if (j > 0 && j < down) {
                for (const auto& [from, to] : {std::array<double, 2>{fx0, fx0 - outer}, std::array<double, 2>{fx1, fx1 + outer}}) {
                    Item tick = line(from, y, to, y, Pen::Thin);
                    tick.layer = "FRAME";
                    items.push_back(tick);
                }
            }
            if (j < down) {
                const std::string label = zoneLetter(j);
                Item left = text(fx0 - outer / 2.0, y - stepY / 2.0, label, std::min(3.5, outer * 0.7), 1, 1);
                Item right = text(fx1 + outer / 2.0, y - stepY / 2.0, label, std::min(3.5, outer * 0.7), 1, 1);
                left.layer = right.layer = "FRAME";
                items.push_back(left);
                items.push_back(right);
            }
        }
    }

    const auto caption = [&](const std::string& key) {
        const auto own = sheet.titleBlock.captions.find(key);
        if (own != sheet.titleBlock.captions.end() && !own->second.empty()) {
            return own->second;
        }
        // A field of one's own is captioned by its key.
        const auto& standard = titleBlockCaptions();
        const auto found = standard.find(key);
        return found != standard.end() ? found->second : key;
    };
    // The views.
    std::map<core::ViewId, const ProjectedView*> projections;
    std::list<ProjectedView> broken;  // views with stretches left out, as drawn
    for (const core::DrawingView& view : sheet.views) {
        if (view.kind == core::ViewKind::Section && view.revolved) {
            continue;  // drawn on its parent, below
        }
        const std::string source = drawing.modelKey(view);
        const ProjectedView* seen = seenOf(drawing, view);
        const core::Point2 middle = drawing.viewPosition(view);
        const double scale = drawing.viewScale(view);
        if (seen == nullptr || seen->edges.empty()) {
            const std::string why = modelError(source);
            picture.warnings.push_back((view.name.empty() ? "a view" : view.name) + ": " +
                                       (why.empty() ? "nothing of the model is seen" : why));
            // A box where it would be, so that it can still be found and moved.
            rectangle(items, middle.x - 15.0, middle.y - 10.0, middle.x + 15.0, middle.y + 10.0, Pen::Thin, "VIEWS");
            items.back().view = view.id;
            picture.views[view.id] = {middle.x - 15.0, middle.y - 10.0, middle.x + 15.0, middle.y + 10.0};
            continue;
        }
        if (view.crop.size() >= 3) {
            // A crop: the edges and axes inside its outline, the frame as the whole view's.
            ProjectedView shown;
            shown.box = seen->box;
            shown.fromMesh = seen->fromMesh;
            const auto inside = [&](const std::array<double, 2>& p) {
                bool in = false;
                const auto& o = view.crop;
                for (std::size_t i = 0, j = o.size() - 1; i < o.size(); j = i++) {
                    if ((o[i].y > p[1]) != (o[j].y > p[1]) && p[0] < (o[j].x - o[i].x) * (p[1] - o[i].y) / (o[j].y - o[i].y) + o[i].x) {
                        in = !in;
                    }
                }
                return in;
            };
            for (const ProjectedEdge& edge : seen->edges) {
                bool all = !edge.points.empty();
                for (const auto& p : edge.points) {
                    all = all && inside(p);
                }
                if (all) {
                    shown.edges.push_back(edge);
                    continue;
                }
                ProjectedEdge piece;
                piece.kind = edge.kind;
                piece.thin = edge.thin;
                const auto flush = [&] {
                    if (piece.points.size() >= 2) {
                        shown.edges.push_back(piece);
                    }
                    piece.points.clear();
                };
                for (std::size_t i = 0; i + 1 < edge.points.size(); ++i) {
                    for (const auto& part : clipToPolygon(edge.points[i], edge.points[i + 1], view.crop)) {
                        if (!piece.points.empty() && std::hypot(piece.points.back()[0] - part[0][0], piece.points.back()[1] - part[0][1]) > 1e-9) {
                            flush();
                        }
                        if (piece.points.empty()) {
                            piece.points.push_back(part[0]);
                        }
                        piece.points.push_back(part[1]);
                    }
                }
                flush();
            }
            for (const ProjectedView::Axis& axis : seen->axes) {
                const auto parts = clipToPolygon(axis.a, axis.b, view.crop);
                if (!parts.empty()) {
                    ProjectedView::Axis kept = axis;
                    kept.a = parts.front()[0];
                    kept.b = parts.back()[1];
                    kept.outlined = {-1, -1};
                    shown.axes.push_back(kept);
                }
            }
            broken.push_back(std::move(shown));
            seen = &broken.back();
        }
        ViewFrame frame{(seen->box[0] + seen->box[2]) / 2.0, (seen->box[1] + seen->box[3]) / 2.0, scale, middle};
        if (!view.breaks.empty()) {
            // The stretches left out: in order, inside the view, not over each other.
            for (const auto& cut : view.breaks) {
                const int axis = cut.alongY ? 1 : 0;
                const double from = std::max(cut.from, seen->box[axis]), to = std::min(cut.to, seen->box[axis + 2]);
                if (to - from > frame.gap / scale * 1.5) {
                    frame.breaks.push_back({axis, from, to});
                }
            }
            std::sort(frame.breaks.begin(), frame.breaks.end(),
                      [](const ViewFrame::Break& a, const ViewFrame::Break& b) { return a.from < b.from; });
            for (std::size_t i = 1; i < frame.breaks.size(); ++i) {
                for (std::size_t j = 0; j < i; ++j) {
                    if (frame.breaks[j].axis == frame.breaks[i].axis && frame.breaks[i].from < frame.breaks[j].to) {
                        frame.breaks[i].from = frame.breaks[j].to;
                    }
                }
            }
            std::erase_if(frame.breaks, [&](const ViewFrame::Break& cut) { return cut.to - cut.from <= frame.gap / scale * 1.5; });
            if (!frame.breaks.empty()) {
                ProjectedView shown = *seen;
                shown.edges.clear();
                for (const ProjectedEdge& edge : seen->edges) {
                    std::vector<std::vector<std::array<double, 2>>> pieces{edge.points};
                    bool whole = true;
                    for (const auto& cut : frame.breaks) {
                        std::vector<std::vector<std::array<double, 2>>> kept;
                        for (const auto& piece : pieces) {
                            for (auto& part : clipOut(piece, cut.axis, cut.from, cut.to)) {
                                kept.push_back(std::move(part));
                            }
                        }
                        whole = whole && kept.size() == 1 && kept.front().size() == pieces.front().size();
                        pieces = std::move(kept);
                    }
                    if (whole && pieces.size() == 1) {
                        shown.edges.push_back(edge);
                        continue;
                    }
                    for (auto& piece : pieces) {
                        ProjectedEdge cut;
                        cut.kind = edge.kind;
                        cut.thin = edge.thin;
                        cut.points = std::move(piece);
                        shown.edges.push_back(std::move(cut));
                    }
                }
                broken.push_back(std::move(shown));
                seen = &broken.back();
                frame.cx = (seen->box[0] + seen->box[2] - frame.removed(0, seen->box[2])) / 2.0;
                frame.cy = (seen->box[1] + seen->box[3] - frame.removed(1, seen->box[3])) / 2.0;
            }
        }
        const double cx = frame.cx, cy = frame.cy;
        (void)cx;
        (void)cy;
        picture.frames[view.id] = frame;
        projections[view.id] = seen;
        const auto place = [frame](const std::array<double, 2>& p) { return frame.toPaper({p[0], p[1]}); };
        for (const ProjectedEdge& edge : seen->edges) {
            const bool hidden = edge.kind == ProjectedEdge::Kind::Hidden || edge.kind == ProjectedEdge::Kind::HiddenSmooth;
            const bool smooth = edge.kind == ProjectedEdge::Kind::Smooth || edge.kind == ProjectedEdge::Kind::HiddenSmooth;
            if ((hidden && !view.hiddenLines) || (smooth && !view.tangentLines) ||
                edge.kind == ProjectedEdge::Kind::HiddenSmooth) {
                continue;
            }
            Item item;
            item.pen = hidden ? Pen::Hidden : smooth || edge.thin ? Pen::Thin : Pen::Visible;
            item.layer = hidden ? "HIDDEN" : smooth ? "TANGENT" : edge.thin ? "HATCH" : "VISIBLE";
            item.view = view.id;
            if (edge.round) {
                const bool whole = edge.to - edge.from > 2.0 * kPi - 1e-9;
                item.kind = whole ? Item::Kind::Circle : Item::Kind::Arc;
                item.centre = place(edge.centre);
                item.radius = edge.radius * scale;
                item.from = edge.from;
                item.to = edge.to;
                for (const auto& p : edge.points) {
                    item.points.push_back(place(p));
                }
            } else {
                item.kind = edge.points.size() == 2 ? Item::Kind::Line : Item::Kind::Polyline;
                for (const auto& p : edge.points) {
                    item.points.push_back(place(p));
                }
            }
            items.push_back(std::move(item));
        }
        const double hw = (seen->box[2] - seen->box[0] - frame.removed(0, seen->box[2])) * scale / 2.0;
        const double hh = (seen->box[3] - seen->box[1] - frame.removed(1, seen->box[3])) * scale / 2.0;
        picture.views[view.id] = {middle.x - hw, middle.y - hh, middle.x + hw, middle.y + hh};
        // Break lines (ISO 128-20): thin, across the view, with a zigzag in the middle.
        for (const auto& cut : frame.breaks) {
            for (const double at : {cut.from, cut.to}) {
                const auto mark = frame.toPaper(cut.axis == 0 ? core::Point2{at, 0.0} : core::Point2{0.0, at});
                const double along = cut.axis == 0 ? mark[0] : mark[1];
                const double low = (cut.axis == 0 ? middle.y - hh : middle.x - hw) - 3.0;
                const double high = (cut.axis == 0 ? middle.y + hh : middle.x + hw) + 3.0;
                const double mid = (low + high) / 2.0, z = 2.5;
                const std::vector<std::array<double, 2>> zig{{along, low}, {along, mid - z}, {along + z * 0.8, mid - z * 0.4},
                                                             {along - z * 0.8, mid + z * 0.4}, {along, mid + z}, {along, high}};
                Item line;
                line.kind = Item::Kind::Polyline;
                line.pen = Pen::Thin;
                line.layer = "VIEWS";
                line.view = view.id;
                for (const auto& p : zig) {
                    line.points.push_back(cut.axis == 0 ? p : std::array<double, 2>{p[1], p[0]});
                }
                items.push_back(std::move(line));
            }
        }
        const auto add = [&](Item item, const std::string& layer) {
            item.view = view.id;
            item.layer = layer;
            items.push_back(std::move(item));
        };
        const bool asme = sheet.standard == core::DrawingStandard::ASME;
        double below = hh;  // how far under the middle the view's own things reach
        // The cut face of the k-th part hatched (ISO 128-50): thin lines at 45 degrees, the next
        // part the other way and wider apart; by its material when the sheet says so; as the view
        // says for that part when it does.
        const std::vector<std::string>& materials = model(source).cutMaterials;
        const auto hatchFace = [&](std::size_t k, const std::vector<std::vector<std::array<double, 2>>>& loops) {
            double angle = k % 2 == 0 ? 45.0 : 135.0;
            double spacing = k % 4 < 2 ? 2.5 : 3.5;
            std::string pattern = sheet.hatchByMaterial ? core::hatchPatternOf(k < materials.size() ? materials[k] : std::string())
                                                        : std::string("general");
            for (const core::HatchStyle& own : view.hatches) {
                if (own.solid >= 0 && static_cast<std::size_t>(own.solid) != k) {
                    continue;
                }
                if (!std::isnan(own.angle)) angle = own.angle;
                if (own.spacing > 0.0) spacing = own.spacing;
                if (!own.pattern.empty()) pattern = own.pattern;
            }
            const double a = angle * kPi / 180.0, d = spacing / scale;
            const auto lines = [&](double turn, double every, double phase, Pen pen) {
                for (const auto& segment : hatch(loops, turn, every, phase)) {
                    add(line(place(segment[0])[0], place(segment[0])[1], place(segment[1])[0], place(segment[1])[1], pen), "HATCH");
                }
            };
            if (pattern == "steel") {
                lines(a, d * 1.5, 0.5, Pen::Thin);
                lines(a, d * 1.5, 0.75, Pen::Thin);
            } else if (pattern == "non-ferrous") {
                lines(a, d * 1.5, 0.5, Pen::Thin);
                lines(a, d * 1.5, 1.0, Pen::Hidden);
            } else if (pattern == "light-metal") {
                lines(a, d * 2.0, 0.5, Pen::Thin);
                lines(a, d * 2.0, 0.65, Pen::Thin);
                lines(a, d * 2.0, 1.0, Pen::Hidden);
            } else if (pattern == "plastic") {
                lines(a, d * 1.4, 0.5, Pen::Thin);
                lines(a + kPi / 2.0, d * 1.4, 0.5, Pen::Thin);
            } else if (pattern == "rubber") {
                lines(a, d * 0.8, 0.5, Pen::Thin);
                lines(a + kPi / 2.0, d * 0.8, 0.5, Pen::Thin);
            } else if (pattern == "wood") {
                // Grain with short ticks across it.
                const double every = d * 1.2;
                for (const auto& segment : hatch(loops, a, every, 0.5)) {
                    const auto p = place(segment[0]), q = place(segment[1]);
                    add(line(p[0], p[1], q[0], q[1], Pen::Thin), "HATCH");
                    const double length = std::hypot(q[0] - p[0], q[1] - p[1]);
                    const double ux = (q[0] - p[0]) / std::max(length, 1e-9), uy = (q[1] - p[1]) / std::max(length, 1e-9);
                    const double tick = spacing * 0.35;
                    for (double t = spacing * 1.5; t < length - spacing; t += spacing * 3.0) {
                        const double x = p[0] + ux * t, y = p[1] + uy * t;
                        add(line(x - uy * tick, y + ux * tick, x + uy * tick, y - ux * tick, Pen::Thin), "HATCH");
                    }
                }
            } else {
                lines(a, d, 0.5, Pen::Thin);
            }
        };
        if (!view.brokenOuts.empty() && (view.kind == core::ViewKind::Model || view.kind == core::ViewKind::Auxiliary)) {
            // The faces a broken-out section cut, hatched as a section's.
            if (const Cut* cut = brokenOutOf(source, drawing.viewOrientation(view), view.brokenOuts)) {
                for (std::size_t k = 0; k < cut->faces.size(); ++k) {
                    hatchFace(k, cut->faces[k]);
                }
            }
        }
        if (view.kind == core::ViewKind::Section) {
            // The cut faces hatched (ISO 128-50): thin lines at 45 degrees, the next part of an
            // assembly the other way and wider apart.
            const core::DrawingView* parent = drawing.findView(view.parent);
            const core::ViewOrientation above = parent == nullptr ? core::ViewOrientation{} : drawing.viewOrientation(*parent);
            const Cut* cut = parent == nullptr ? nullptr
                                               : sectionOf(source, drawing.viewOrientation(view), above, core::sectionPath3d(above, view), view.aligned);
            if (cut != nullptr) {
                for (std::size_t k = 0; k < cut->faces.size(); ++k) {
                    hatchFace(k, cut->faces[k]);
                    // The cut's outline, visible, but not where the line steps.
                    const double near = 1e-3 + 1e-4 * std::max(hw, hh) / scale;
                    const auto onStep = [&](const std::array<double, 2>& p, const std::array<double, 2>& q) {
                        for (const double x : cut->steps) {
                            if (std::abs(p[0] - x) < near && std::abs(q[0] - x) < near) {
                                return true;
                            }
                        }
                        return false;
                    };
                    for (const auto& loop : view.profileOnly ? decltype(cut->faces[k]){} : cut->faces[k]) {
                        Item outline;
                        outline.kind = Item::Kind::Polyline;
                        outline.pen = Pen::Visible;
                        for (std::size_t i = 0; i <= loop.size(); ++i) {
                            const auto& p = loop[i % loop.size()];
                            if (i > 0 && onStep(loop[i - 1], p)) {
                                if (outline.points.size() >= 2) {
                                    add(outline, "VISIBLE");
                                }
                                outline.points.clear();
                            }
                            outline.points.push_back(place(p));
                        }
                        if (outline.points.size() >= 2) {
                            add(std::move(outline), "VISIBLE");
                        }
                    }
                }
                // A half section: a centre line between the cut half and the whole one.
                if (view.half && !cut->steps.empty()) {
                    double low = 1e300, high = -1e300;
                    for (const auto& edge : cut->view.edges) {
                        for (const auto& p : edge.points) {
                            low = std::min(low, p[1]);
                            high = std::max(high, p[1]);
                        }
                    }
                    if (low < high) {
                        const auto a = place({cut->steps.front(), low}), b = place({cut->steps.front(), high});
                        add(line(a[0], a[1] - 3.0, b[0], b[1] + 3.0, Pen::Centre), "CENTER");
                    }
                }
            }
        } else if (view.kind == core::ViewKind::Detail) {
            Item ring;
            ring.kind = Item::Kind::Circle;
            ring.pen = Pen::Thin;
            ring.centre = place({view.detailCentre.x, view.detailCentre.y});
            ring.radius = view.detailRadius * scale;
            ring.from = 0.0;
            ring.to = 2.0 * kPi;
            add(std::move(ring), "VIEWS");
        } else if (view.kind == core::ViewKind::Flat) {
            const Flat* flat = flatOf(source);
            if (flat != nullptr) {
                const auto& bends = flat->drawing.bends;
                std::vector<std::array<std::string, 4>> rows;
                int number = 0;
                for (std::size_t i = 0; i < flat->drawing.bendLines.size(); ++i) {
                    const auto& bend = flat->drawing.bendLines[i];
                    const auto a = place({bend[0].x, bend[0].y}), b = place({bend[1].x, bend[1].y});
                    add(line(a[0], a[1], b[0], b[1], Pen::Centre), "BEND");
                    const bool piece = i < bends.size() && bends[i].part;
                    if (!piece) {
                        ++number;
                    }
                    if (view.bendTable) {
                        // Its number beside the line's end.
                        add(text(b[0] + 1.5, b[1] + 1.5, std::to_string(number), style.textHeight * 0.85, 0, 0), "BEND");
                        if (!piece && i < bends.size()) {
                            rows.push_back({std::to_string(number), caption(bends[i].up ? "bendUp" : "bendDown"),
                                            core::formatValue(bends[i].angle, -1, sheet.numbers()) + "\xC2\xB0",
                                            "R" + core::formatValue(bends[i].radius, -1, sheet.numbers())});
                        }
                    }
                }
                if (view.bendTable && !rows.empty()) {
                    // The bend table under the view: number, direction, angle, inside radius.
                    const double rowHeight = 6.0;
                    const std::array<double, 5> columns{0.0, 12.0, 34.0, 54.0, 74.0};
                    const double x0 = middle.x - hw, top = middle.y - hh - 8.0;
                    std::vector<std::array<std::string, 4>> all{{caption("bendNumber"), caption("bendDirection"),
                                                                 caption("bendAngle"), caption("bendRadius")}};
                    all.insert(all.end(), rows.begin(), rows.end());
                    for (std::size_t r = 0; r < all.size(); ++r) {
                        const double y1 = top - r * rowHeight, y0 = y1 - rowHeight;
                        Item box;
                        box.kind = Item::Kind::Polyline;
                        box.pen = r == 0 ? Pen::Visible : Pen::Thin;
                        box.points = {{x0, y0}, {x0 + columns[4], y0}, {x0 + columns[4], y1}, {x0, y1}, {x0, y0}};
                        add(std::move(box), "BEND");
                        for (int c = 0; c < 4; ++c) {
                            if (c > 0) {
                                add(line(x0 + columns[c], y0, x0 + columns[c], y1, Pen::Thin), "BEND");
                            }
                            add(text(x0 + (columns[c] + columns[c + 1]) / 2.0, (y0 + y1) / 2.0, all[r][c],
                                     r == 0 ? style.captionHeight * 1.3 : std::min(style.textHeight, 3.0), 1, 1),
                                "BEND");
                        }
                    }
                    below = hh + 8.0 + all.size() * rowHeight;
                }
            }
        }
        // An exploded view's trails: thin chain lines from where each part sat to where it is drawn.
        const core::DrawingView* exploded = &view;  // a projected view's from its parent
        while (exploded != nullptr && exploded->explode.empty() && exploded->projected()) {
            exploded = drawing.findView(exploded->parent);
        }
        if (view.kind == core::ViewKind::Model && exploded != nullptr && exploded->explodeLines && !exploded->explode.empty()) {
            const Model& shown = model(source);
            const core::ViewOrientation looks = drawing.viewOrientation(view);
            const core::Vec3d upward = looks.up();
            const auto flat = [&](const core::Vec3d& p) {
                return std::array<double, 2>{p[0] * looks.right[0] + p[1] * looks.right[1] + p[2] * looks.right[2],
                                             p[0] * upward[0] + p[1] * upward[1] + p[2] * upward[2]};
            };
            for (const auto& trail : shown.trails) {
                const auto a = place(flat(trail[0])), b = place(flat(trail[1]));
                if (std::hypot(b[0] - a[0], b[1] - a[1]) > 0.5) {
                    add(line(a[0], a[1], b[0], b[1], Pen::Centre), "CENTER");
                }
            }
        }
        // Other positions of an assembly (ISO 128-2): the parts that move, in double chain lines
        // where each pose puts them. A projected view shows its parent's.
        const core::DrawingView* positioned = &view;
        while (positioned != nullptr && positioned->alternates.empty() && positioned->projected()) {
            positioned = drawing.findView(positioned->parent);
        }
        if ((view.kind == core::ViewKind::Model || view.projected()) && positioned != nullptr && !positioned->alternates.empty()) {
            const core::ViewOrientation looks = drawing.viewOrientation(view);
            for (const std::string& name : positioned->alternates) {
                core::DrawingView posed = view;
                posed.pose = positioned->pose;
                const ProjectedView* other = projection(drawing.alternateKey(posed, name), looks);
                if (other == nullptr) {
                    continue;
                }
                for (const ProjectedEdge& edge : other->edges) {
                    if (edge.kind != ProjectedEdge::Kind::Visible || edge.points.size() < 2) {
                        continue;
                    }
                    Item item;
                    item.kind = Item::Kind::Polyline;
                    item.pen = Pen::Phantom;
                    item.layer = "ALTERNATE";
                    item.view = view.id;
                    for (const auto& p : edge.points) {
                        item.points.push_back(place(p));
                    }
                    items.push_back(std::move(item));
                }
            }
        }
        // Threads (ISO 6410): seen from the side, thin lines at the roots (a bolt's) or the crests
        // (a nut's, only where a section opens it) and a thick line where the thread ends; seen
        // end on, three quarters of a thin circle.
        const core::DrawingView* basis = &view;  // a detail draws its parent's threads
        if (view.kind == core::ViewKind::Detail) {
            basis = drawing.findView(view.parent);
        }
        if (view.kind != core::ViewKind::Flat && basis != nullptr) {
            const Model& shown = model(source);
            if (!shown.threads.empty()) {
                const core::ViewOrientation looks = drawing.viewOrientation(view);
                const core::Vec3d upward = looks.up();
                const auto dot = [](const std::array<double, 3>& a, const std::array<double, 3>& b) {
                    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
                };
                std::vector<BuildResult::ThreadMark> marks = shown.threads;
                // An aligned section's second leg is turned into line with the first: so are its threads.
                if (basis->kind == core::ViewKind::Section && basis->aligned) {
                    if (const core::DrawingView* parent = drawing.findView(basis->parent)) {
                        const core::ViewOrientation above = drawing.viewOrientation(*parent);
                        const auto path = core::sectionPath3d(above, *basis);
                        if (path.size() == 3) {
                            const std::array<double, 3> k{above.eye[0], above.eye[1], above.eye[2]};
                            const auto flat = [&](std::array<double, 3> v) {
                                const double along = dot(v, k);
                                v = {v[0] - k[0] * along, v[1] - k[1] * along, v[2] - k[2] * along};
                                const double l = std::sqrt(dot(v, v));
                                return l < 1e-12 ? v : std::array<double, 3>{v[0] / l, v[1] / l, v[2] / l};
                            };
                            const std::array<double, 3> c{path[1][0], path[1][1], path[1][2]};
                            const auto d1 = flat({path[0][0] - c[0], path[0][1] - c[1], path[0][2] - c[2]});
                            const auto d2 = flat({path[2][0] - c[0], path[2][1] - c[1], path[2][2] - c[2]});
                            const std::array<double, 3> to{-d1[0], -d1[1], -d1[2]};
                            const std::array<double, 3> cr{d2[1] * to[2] - d2[2] * to[1], d2[2] * to[0] - d2[0] * to[2],
                                                           d2[0] * to[1] - d2[1] * to[0]};
                            const double angle = std::atan2(dot(cr, k), dot(d2, to));
                            const auto turn = [&](const std::array<double, 3>& v) {
                                // Rodrigues about k.
                                const double cs = std::cos(angle), sn = std::sin(angle), kv = dot(k, v);
                                const std::array<double, 3> kx{k[1] * v[2] - k[2] * v[1], k[2] * v[0] - k[0] * v[2], k[0] * v[1] - k[1] * v[0]};
                                return std::array<double, 3>{v[0] * cs + kx[0] * sn + k[0] * kv * (1 - cs),
                                                             v[1] * cs + kx[1] * sn + k[1] * kv * (1 - cs),
                                                             v[2] * cs + kx[2] * sn + k[2] * kv * (1 - cs)};
                            };
                            for (auto& mark : marks) {
                                const std::array<double, 3> rel{mark.origin[0] - c[0], mark.origin[1] - c[1], mark.origin[2] - c[2]};
                                const auto dir = flat(rel);
                                if (dot(dir, d2) > dot(dir, d1)) {
                                    const auto moved = turn(rel);
                                    mark.origin = {c[0] + moved[0], c[1] + moved[1], c[2] + moved[2]};
                                    mark.axis = turn(mark.axis);
                                }
                            }
                        }
                    }
                }
                // A model view's broken-out cuts: each opens what its outline holds, down to its level.
                const Cut* opened = nullptr;
                if (!view.brokenOuts.empty() && (view.kind == core::ViewKind::Model || view.kind == core::ViewKind::Auxiliary)) {
                    opened = brokenOutOf(source, looks, view.brokenOuts);
                }
                // The depths of the planes a section cuts in.
                std::vector<double> planes;
                if (basis->kind == core::ViewKind::Section) {
                    if (const core::DrawingView* parent = drawing.findView(basis->parent)) {
                        const auto path = core::sectionPath3d(drawing.viewOrientation(*parent), *basis);
                        const std::array<double, 3> first{path[1][0] - path[0][0], path[1][1] - path[0][1], path[1][2] - path[0][2]};
                        for (std::size_t i = 0; i + 1 < path.size(); ++i) {
                            const std::array<double, 3> leg{path[i + 1][0] - path[i][0], path[i + 1][1] - path[i][1],
                                                            path[i + 1][2] - path[i][2]};
                            const double ll = std::sqrt(dot(leg, leg)), fl = std::sqrt(dot(first, first));
                            if (ll > 1e-9 && std::abs(dot(leg, first)) > ll * fl * (1.0 - 1e-6)) {
                                planes.push_back(dot(path[i], looks.eye));
                            }
                        }
                    }
                }
                // A detail shows only what is in its circle.
                const bool detail = view.kind == core::ViewKind::Detail;
                const std::array<double, 2> ring{view.detailCentre.x, view.detailCentre.y};
                const double reach = view.detailRadius;
                const auto thin = [&](std::array<double, 2> a, std::array<double, 2> b, Pen pen) {
                    if (view.crop.size() >= 3) {
                        for (const auto& piece : clipToPolygon(a, b, view.crop)) {
                            const auto pa = place(piece[0]), pb = place(piece[1]);
                            add(line(pa[0], pa[1], pb[0], pb[1], pen), "THREAD");
                        }
                        return;
                    }
                    if (detail) {
                        // Clipped to the circle.
                        const double dx = b[0] - a[0], dy = b[1] - a[1];
                        const double fx = a[0] - ring[0], fy = a[1] - ring[1];
                        const double qa = dx * dx + dy * dy, qb = 2.0 * (fx * dx + fy * dy), qc = fx * fx + fy * fy - reach * reach;
                        const double disc = qb * qb - 4.0 * qa * qc;
                        if (qa < 1e-18 || disc <= 0.0) {
                            return;
                        }
                        const double t0 = std::max(0.0, (-qb - std::sqrt(disc)) / (2.0 * qa));
                        const double t1 = std::min(1.0, (-qb + std::sqrt(disc)) / (2.0 * qa));
                        if (t1 <= t0) {
                            return;
                        }
                        const std::array<double, 2> from{a[0] + dx * t0, a[1] + dy * t0}, to{a[0] + dx * t1, a[1] + dy * t1};
                        a = from;
                        b = to;
                    }
                    const auto pa = place(a), pb = place(b);
                    add(line(pa[0], pa[1], pb[0], pb[1], pen), "THREAD");
                };
                for (const auto& mark : marks) {
                    const double ax = dot(mark.axis, looks.right), ay = dot(mark.axis, upward), ad = dot(mark.axis, looks.eye);
                    const std::array<double, 2> at{dot(mark.origin, looks.right), dot(mark.origin, upward)};
                    const double depth = dot(mark.origin, looks.eye);
                    const double crest = mark.major / 2.0, root = mark.minor / 2.0;
                    const double across = std::hypot(ax, ay);
                    if (across < 0.05) {
                        // End on: seen where the thread starts on the viewer's side.
                        if (ad > 0.0 && !mark.through) {
                            continue;
                        }
                        if (!planes.empty() && depth - crest > *std::min_element(planes.begin(), planes.end())) {
                            continue;  // cut away
                        }
                        if (detail && std::hypot(at[0] - ring[0], at[1] - ring[1]) + (mark.internal ? crest : root) > reach) {
                            continue;
                        }
                        if (view.crop.size() >= 3 && clipToPolygon(at, {at[0] + 1e-6, at[1]}, view.crop).empty()) {
                            continue;
                        }
                        Item arc;
                        arc.kind = Item::Kind::Arc;
                        arc.pen = Pen::Thin;
                        arc.centre = place(at);
                        arc.radius = (mark.internal ? crest : root) * scale;
                        arc.from = 0.5 * kPi + 0.15;
                        arc.to = 2.0 * kPi - 0.15;
                        for (int i = 0; i <= 36; ++i) {
                            const double t = arc.from + (arc.to - arc.from) * i / 36.0;
                            arc.points.push_back({arc.centre[0] + arc.radius * std::cos(t), arc.centre[1] + arc.radius * std::sin(t)});
                        }
                        add(std::move(arc), "THREAD");
                        continue;
                    }
                    if (across < 0.95) {
                        continue;  // slanting: not drawn
                    }
                    if (mark.internal && opened != nullptr) {
                        // Opened by a broken-out cut whose bottom lies in the hole: inside its outline.
                        const std::array<double, 2> u{ax / across, ay / across}, n{-u[1], u[0]};
                        const std::array<double, 2> end{at[0] + u[0] * mark.length, at[1] + u[1] * mark.length};
                        for (std::size_t b = 0; b < view.brokenOuts.size() && b < opened->levels.size(); ++b) {
                            const double level = opened->levels[b];
                            if (std::isnan(level) || level >= depth + root || level <= depth - crest) {
                                continue;
                            }
                            const auto& outline = view.brokenOuts[b].outline;
                            const auto within = [&](std::array<double, 2> a, std::array<double, 2> c, Pen pen) {
                                for (const auto& piece : clipToPolygon(a, c, outline)) {
                                    thin(piece[0], piece[1], pen);
                                }
                            };
                            for (const double k : {-1.0, 1.0}) {
                                within({at[0] + n[0] * crest * k, at[1] + n[1] * crest * k},
                                       {end[0] + n[0] * crest * k, end[1] + n[1] * crest * k}, Pen::Thin);
                            }
                            within({end[0] - n[0] * crest, end[1] - n[1] * crest}, {end[0] + n[0] * crest, end[1] + n[1] * crest},
                                   Pen::Visible);
                        }
                        continue;
                    }
                    if (mark.internal) {
                        // Inside the material: seen only where a section runs along the axis.
                        const bool opened = std::any_of(planes.begin(), planes.end(),
                                                        [&](double plane) { return std::abs(depth - plane) < root; });
                        if (!opened) {
                            continue;
                        }
                    } else if (!planes.empty() && depth - crest > *std::max_element(planes.begin(), planes.end())) {
                        continue;  // cut away
                    }
                    const std::array<double, 2> u{ax / across, ay / across}, n{-u[1], u[0]};
                    const double side = mark.internal ? crest : root;
                    const std::array<double, 2> end{at[0] + u[0] * mark.length, at[1] + u[1] * mark.length};
                    for (const double k : {-1.0, 1.0}) {
                        thin({at[0] + n[0] * side * k, at[1] + n[1] * side * k}, {end[0] + n[0] * side * k, end[1] + n[1] * side * k},
                             Pen::Thin);
                    }
                    thin({end[0] - n[0] * crest, end[1] - n[1] * crest}, {end[0] + n[0] * crest, end[1] + n[1] * crest}, Pen::Visible);
                }
            }
        }
        // A label under the view, with its scale when it has one of its own.
        std::string label = view.label;
        if (label.empty() && !view.letter.empty() && view.kind == core::ViewKind::Section) {
            label = asme ? "SECTION " + view.letter + "-" + view.letter : view.letter + "\xE2\x80\x93" + view.letter;
        } else if (label.empty() && !view.letter.empty() && view.kind == core::ViewKind::Detail) {
            label = asme ? "DETAIL " + view.letter : view.letter;
        } else if (label.empty() && !view.letter.empty() && view.kind == core::ViewKind::Auxiliary) {
            label = asme ? "VIEW " + view.letter : view.letter;
        }
        const double own = drawing.viewScale(view);
        if ((view.scale > 0.0 || view.kind == core::ViewKind::Detail) && std::abs(own - sheet.scale()) > 1e-12) {
            const double n = own >= 1.0 ? own : 1.0, d = own >= 1.0 ? 1.0 : 1.0 / own;
            label += (label.empty() ? "" : " ") + (asme ? "SCALE " + core::scaleText(n, d)
                                                        : std::string("(") + core::scaleText(n, d) + ")");
        }
        if (!label.empty()) {
            // ISO puts the letters of a section or a detail over it, ASME under it.
            const bool over = !asme && (view.kind == core::ViewKind::Section || view.kind == core::ViewKind::Detail ||
                                        view.kind == core::ViewKind::Auxiliary);
            Item words = over ? text(middle.x, middle.y + hh + 4.0, label, style.textHeight * 1.4, 1, 0)
                              : text(middle.x, middle.y - below - 4.0, label, style.textHeight, 1, 2);
            words.view = view.id;
            items.push_back(words);
        }
    }

    // On the parents: the cutting lines of the sections and the circles of the details.
    for (const core::DrawingView& view : sheet.views) {
        if (view.kind != core::ViewKind::Section && view.kind != core::ViewKind::Detail &&
            view.kind != core::ViewKind::Auxiliary) {
            continue;
        }
        const auto frame = picture.frames.find(view.parent);
        if (frame == picture.frames.end()) {
            continue;
        }
        const auto add = [&](Item item) {
            item.view = view.parent;
            item.layer = "VIEWS";
            items.push_back(std::move(item));
        };
        if (view.kind == core::ViewKind::Detail) {
            Item ring;
            ring.kind = Item::Kind::Circle;
            ring.pen = Pen::Thin;
            ring.centre = frame->second.toPaper(view.detailCentre);
            ring.radius = view.detailRadius * frame->second.scale;
            ring.from = 0.0;
            ring.to = 2.0 * kPi;
            add(std::move(ring));
            if (!view.letter.empty()) {
                const double a = kPi / 4.0, r = ring.radius + 2.0;
                add(text(ring.centre[0] + r * std::cos(a), ring.centre[1] + r * std::sin(a), view.letter, style.textHeight * 1.4, 0, 0));
            }
            continue;
        }
        if (view.kind == core::ViewKind::Auxiliary) {
            // An arrow square to the edge, pointing at it the way one looks, with the view's letter.
            const auto a = frame->second.toPaper(view.cut[0]), b = frame->second.toPaper(view.cut[1]);
            double dx = b[0] - a[0], dy = b[1] - a[1];
            const double l = std::hypot(dx, dy);
            if (l < 1e-9) {
                continue;
            }
            dx /= l;
            dy /= l;
            const double side = view.flip ? -1.0 : 1.0;
            const std::array<double, 2> look{-dy * side, dx * side};
            const std::array<double, 2> mid{(a[0] + b[0]) / 2.0, (a[1] + b[1]) / 2.0};
            const std::array<double, 2> tip{mid[0] - look[0] * 4.0, mid[1] - look[1] * 4.0};
            const std::array<double, 2> tail{mid[0] - look[0] * 20.0, mid[1] - look[1] * 20.0};
            add(line(tail[0], tail[1], tip[0], tip[1], Pen::Thin));
            Item head;
            head.kind = Item::Kind::Polyline;
            head.pen = Pen::Thin;
            head.filled = true;
            const double hl = style.arrowLength, hw = style.arrowHalfWidth;
            head.points = {tip,
                           {tip[0] - look[0] * hl + dx * hw, tip[1] - look[1] * hl + dy * hw},
                           {tip[0] - look[0] * hl - dx * hw, tip[1] - look[1] * hl - dy * hw},
                           tip};
            add(std::move(head));
            if (!view.letter.empty()) {
                add(text(tail[0] - look[0] * 3.0, tail[1] - look[1] * 3.0, view.letter, style.textHeight * 1.4, 1, 1));
            }
            continue;
        }
        if (view.revolved) {
            // A revolved section (ISO 128-44): the cut face turned about the cutting line into the
            // parent's plane, drawn there in narrow lines and hatched.
            const core::DrawingView* parent = drawing.findView(view.parent);
            if (parent == nullptr) {
                continue;
            }
            const core::ViewOrientation above = drawing.viewOrientation(*parent);
            const core::ViewOrientation looks = drawing.viewOrientation(view);
            const Cut* cut = sectionOf(drawing.modelKey(*parent), looks, above, core::sectionPath3d(above, view), false);
            if (cut == nullptr || cut->faces.empty()) {
                picture.warnings.push_back((view.name.empty() ? "a revolved section" : view.name) + ": its line cuts nothing");
                continue;
            }
            const auto dot3 = [](const core::Vec3d& a, const core::Vec3d& b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; };
            const core::Vec3d pUp = above.up(), sUp = looks.up();
            double dx = view.cut[1].x - view.cut[0].x, dy = view.cut[1].y - view.cut[0].y;
            const double dl = std::hypot(dx, dy);
            if (dl < 1e-9) {
                continue;
            }
            dx /= dl;
            dy /= dl;
            const core::Vec3d d3{above.right[0] * dx + pUp[0] * dy, above.right[1] * dx + pUp[1] * dy, above.right[2] * dx + pUp[2] * dy};
            const core::Point2 mid{(view.cut[0].x + view.cut[1].x) / 2.0, (view.cut[0].y + view.cut[1].y) / 2.0};
            const double midAlong = mid.x * dx + mid.y * dy;  // the line's middle along it, in the parent's plane
            // Along the line and along the parent's eye, from the section's own plane.
            const double ax = dot3(looks.right, d3), ay = dot3(sUp, d3);
            const double bx = dot3(looks.right, above.eye), by = dot3(sUp, above.eye);
            double low = 1e300, high = -1e300;
            for (const auto& face : cut->faces) {
                for (const auto& loop : face) {
                    for (const auto& p : loop) {
                        const double b = p[0] * bx + p[1] * by;
                        low = std::min(low, b);
                        high = std::max(high, b);
                    }
                }
            }
            const double centre = (low + high) / 2.0, side = view.flip ? -1.0 : 1.0;
            const auto turned = [&](const std::array<double, 2>& p) {
                const double a = p[0] * ax + p[1] * ay - midAlong, b = (p[0] * bx + p[1] * by - centre) * side;
                return frame->second.toPaper({mid.x + a * dx - b * dy, mid.y + a * dy + b * dx});
            };
            std::vector<std::vector<std::array<double, 2>>> all;
            for (const auto& face : cut->faces) {
                for (const auto& loop : face) {
                    std::vector<std::array<double, 2>> paper;
                    for (const auto& p : loop) {
                        paper.push_back(turned(p));
                    }
                    if (paper.size() >= 2) {
                        Item outline;
                        outline.kind = Item::Kind::Polyline;
                        outline.pen = Pen::Thin;
                        outline.points = paper;
                        outline.points.push_back(paper.front());
                        add(std::move(outline));
                    }
                    all.push_back(std::move(paper));
                }
            }
            for (const auto& segment : hatch(all, kPi / 4.0, 2.5, 0.5)) {
                Item stroke = line(segment[0][0], segment[0][1], segment[1][0], segment[1][1], Pen::Thin);
                stroke.view = view.parent;
                stroke.layer = "HATCH";
                items.push_back(std::move(stroke));
            }
            continue;
        }
        // A section's line (ISO 128-40): a thin chain with thick ends and corners, arrows the way
        // one looks.
        std::vector<std::array<double, 2>> path;
        for (const auto& p : core::sectionPath(view)) {
            path.push_back(frame->second.toPaper(p));
        }
        // A half section's turn at the axis reaches just past the view.
        if (const auto box = picture.views.find(view.parent); view.half && path.size() >= 3 && box != picture.views.end()) {
            const auto& from = path[path.size() - 2];
            const double lx = path.back()[0] - from[0], ly = path.back()[1] - from[1], ll = std::hypot(lx, ly);
            if (ll > 1e-9) {
                const double ux = lx / ll, uy = ly / ll;
                double reach = ll;
                if (std::abs(ux) > 1e-9) {
                    reach = std::min(reach, ((ux > 0.0 ? box->second[2] + 6.0 : box->second[0] - 6.0) - from[0]) / ux);
                }
                if (std::abs(uy) > 1e-9) {
                    reach = std::min(reach, ((uy > 0.0 ? box->second[3] + 6.0 : box->second[1] - 6.0) - from[1]) / uy);
                }
                reach = std::max(reach, 6.0);
                path.back() = {from[0] + ux * reach, from[1] + uy * reach};
            }
        }
        if (std::hypot(path[1][0] - path[0][0], path[1][1] - path[0][1]) < 1e-9) {
            continue;
        }
        const double side = view.flip ? -1.0 : 1.0;
        Item chain;
        chain.kind = Item::Kind::Polyline;
        chain.pen = Pen::Centre;
        chain.points = path;
        add(chain);
        const auto unit = [](const std::array<double, 2>& from, const std::array<double, 2>& to) {
            const double ux = to[0] - from[0], uy = to[1] - from[1], ul = std::max(1e-12, std::hypot(ux, uy));
            return std::array<double, 2>{ux / ul, uy / ul};
        };
        for (std::size_t i = 1; i + 1 < path.size(); ++i) {
            const auto back = unit(path[i], path[i - 1]), on = unit(path[i], path[i + 1]);
            Item corner;
            corner.kind = Item::Kind::Polyline;
            corner.pen = Pen::Visible;
            corner.points = {{path[i][0] + back[0] * 3.0, path[i][1] + back[1] * 3.0},
                             path[i],
                             {path[i][0] + on[0] * 3.0, path[i][1] + on[1] * 3.0}};
            add(std::move(corner));
        }
        const double thick = 6.0;
        for (int end = 0; end < 2; ++end) {
            const auto p = end == 0 ? path.front() : path.back();
            const auto in = end == 0 ? unit(path[0], path[1]) : unit(path.back(), path[path.size() - 2]);
            add(line(p[0], p[1], p[0] + in[0] * thick, p[1] + in[1] * thick, Pen::Visible));
            // A half section turns at its axis towards the viewer: one arrow, at its start.
            if (end == 1 && view.half) {
                continue;
            }
            const double s = end == 0 ? 1.0 : -1.0;
            // The arrow from the thick end the way one looks across its own leg (an aligned
            // section's second leg looks its own way).
            const auto way = end == 0 ? unit(path[0], path[1]) : unit(path[path.size() - 2], path.back());
            const double ex = way[0], ey = way[1];
            const std::array<double, 2> sees{-ey * side, ex * side};
            const std::array<double, 2> tip{p[0] + sees[0] * 8.0, p[1] + sees[1] * 8.0};
            add(line(p[0] + sees[0] * 1.0, p[1] + sees[1] * 1.0, tip[0], tip[1], Pen::Thin));
            Item head;
            head.kind = Item::Kind::Polyline;
            head.pen = Pen::Thin;
            head.filled = true;
            const double hl = style.arrowLength, hw = style.arrowHalfWidth;
            head.points = {tip,
                           {tip[0] - sees[0] * hl + ex * hw, tip[1] - sees[1] * hl + ey * hw},
                           {tip[0] - sees[0] * hl - ex * hw, tip[1] - sees[1] * hl - ey * hw},
                           tip};
            add(std::move(head));
            if (!view.letter.empty()) {
                add(text(tip[0] + sees[0] * 2.5 - s * ex * 2.5, tip[1] + sees[1] * 2.5 - s * ey * 2.5, view.letter,
                         style.textHeight * 1.4, 1, 1));
            }
        }
    }

    // Notes linking properties in: those of the model of their view (the first view's for a
    // note on the sheet), then the title block's.
    std::map<std::string, std::string> sheetFields = sheet.titleBlock.fields;
    // The sheet's scale, unless its title block says otherwise (a P&ID is "-": not to scale).
    if (sheetFields["scale"].empty()) sheetFields["scale"] = core::scaleText(sheet.scaleNumerator, sheet.scaleDenominator);
    sheetFields["sheet"] = std::to_string(sheetIndex + 1) + "/" + std::to_string(drawing.sheets.size());
    sheetFields["format"] = sheet.format == core::SheetFormat::Custom ? std::string("-") : core::toString(sheet.format);
    const auto linked = [&](core::ViewId viewId) {
        std::map<std::string, std::string> all = sheetFields;
        const core::DrawingView* view = drawing.findView(viewId);
        if (view == nullptr && !sheet.views.empty()) {
            view = &sheet.views.front();
        }
        if (view != nullptr) {
            for (const auto& [key, value] : modelProperties(drawing.viewSource(*view))) {
                all[key] = value;
            }
        }
        return all;
    };
    // Balloons follow a parts list numbered anew.
    const std::map<int, int> renumbered =
        sheet.partsList && (sheet.partsRenumber || sheet.partsLevel != core::PartsLevel::TopLevel) ? partsTable(drawing, sheet).renumbered
                                                                                                    : std::map<int, int>{};
    const auto shownNumber = [&](const std::string& text) -> std::optional<std::string> {
        try {
            std::size_t used = 0;
            const int number = std::stoi(text, &used);
            const auto found = renumbered.find(number);
            if (used == text.size() && found != renumbered.end()) {
                return std::to_string(found->second);
            }
        } catch (...) {
        }
        return std::nullopt;
    };
    const auto balloonNumber = [&](const core::Annotation& a) -> std::optional<std::string> {
        if (a.kind != core::AnnotationKind::Balloon || renumbered.empty()) {
            return std::nullopt;
        }
        bool changed = static_cast<bool>(shownNumber(a.text));
        for (const std::string& each : a.stack) {
            changed = changed || static_cast<bool>(shownNumber(each));
        }
        return changed ? std::optional<std::string>(shownNumber(a.text).value_or(a.text)) : std::nullopt;
    };
    if (std::any_of(sheet.annotations.begin(), sheet.annotations.end(),
                    [&](const core::Annotation& a) { return core::linksProperties(a.text) || balloonNumber(a); })) {
        core::Sheet written = sheet;
        for (core::Annotation& annotation : written.annotations) {
            if (const auto number = balloonNumber(annotation)) {
                annotation.text = *number;
                for (std::string& each : annotation.stack) {
                    each = shownNumber(each).value_or(each);
                }
            } else if (core::linksProperties(annotation.text)) {
                annotation.text = core::expandProperties(annotation.text, linked(annotation.view));
            }
        }
        drawAnnotations(picture, written, projections);
    } else {
        drawAnnotations(picture, sheet, projections);
    }

    // The title block (ISO 7200): 180 mm wide in the lower right corner of the frame - unless a
    // DXF laid on the sheet stands in for it (a company's own).
    const bool titleReplaced = std::any_of(sheet.annotations.begin(), sheet.annotations.end(), [](const core::Annotation& a) {
        return a.kind == core::AnnotationKind::Underlay && a.framed;
    });
    if (!titleReplaced) {
        const auto& defaults = titleBlockCaptions();

        std::map<std::string, std::string> fields = sheet.titleBlock.fields;
        // Material and mass from the model of the first view, when not given; the title and the
        // number from its properties (Title or Description, Number or Part number); properties
        // linked in by $PRP:"Key".
        if (!sheet.views.empty()) {
            const auto [material, kg] = modelMaterial(drawing.viewSource(sheet.views.front()));
            if (fields["material"].empty() && !material.empty()) {
                fields["material"] = material;
            }
            if (fields["mass"].empty() && kg > 0.0) {
                fields["mass"] = massText(kg);
            }
            const auto own = linked(sheet.views.front().id);
            const auto first = [&](std::initializer_list<const char*> keys) {
                for (const char* key : keys) {
                    const std::string value = core::expandProperties(std::string("$PRP:\"") + key + "\"", own);
                    if (!value.empty()) {
                        return value;
                    }
                }
                return std::string();
            };
            if (fields["title"].empty()) {
                fields["title"] = first({"Title", "Description"});
            }
            if (fields["number"].empty()) {
                fields["number"] = first({"Number", "Part number", "PartNumber", "Drawing number"});
            }
            for (auto& [key, value] : fields) {
                if (core::linksProperties(value)) {
                    value = core::expandProperties(value, own);
                }
            }
        }
        if (fields["scale"].empty()) fields["scale"] = core::scaleText(sheet.scaleNumerator, sheet.scaleDenominator);
        fields["format"] = sheet.format == core::SheetFormat::Custom ? std::string("-") : core::toString(sheet.format);
        if (fields["sheet"].empty()) {
            fields["sheet"] = std::to_string(sheetIndex + 1) + "/" + std::to_string(drawing.sheets.size());
        }
        // The revision: the last of the revision table unless written.
        if (fields["revision"].empty() && !sheet.revisions.empty()) {
            fields["revision"] = sheet.revisions.back().letter;
        }
        // The layout: the sheet's own or its standard's (ISO 7200, ASME Y14.1).
        const core::TitleLayout layout =
            sheet.titleBlock.layout.cells.empty() ? core::defaultTitleLayout(sheet.standard) : sheet.titleBlock.layout;
        const double row = 9.0, bw = layout.width, bh = layout.height;
        const double x0 = fx1 - bw, y0 = fy0;
        const double cap = style.captionHeight, val = style.textHeight;
        const auto add = [&](Item item) {
            item.layer = "TITLE";
            items.push_back(std::move(item));
        };
        rectangle(items, x0, y0, fx1, y0 + bh, Pen::Frame, "TITLE");
        const auto cell = [&](double cx0, double cy0, double cx1, double cy1, const std::string& key, double height = 0.0,
                              bool centred = false, const std::string& own = {}) {
            rectangle(items, cx0, cy0, cx1, cy1, Pen::Thin, "TITLE");
            const std::string written = own == "-" ? std::string() : !own.empty() ? own : key.empty() ? std::string() : caption(key);
            if (!written.empty()) {
                add(text(cx0 + 1.0, cy1 - 1.0, written, cap, 0, 2));
            }
            const auto found = fields.find(key);
            const std::string value = found == fields.end() ? std::string() : found->second;
            if (!value.empty()) {
                const double room = written.empty() ? 0.0 : cap + 1.0;
                // Never over the caption: low boxes get smaller lettering.
                const double fits = std::max(1.8, (cy1 - cy0) - room - (centred ? 1.0 : 1.8));
                // Nor past its sides: about 0.72 of the height a letter.
                std::size_t letters = 0;
                for (const unsigned char c : value) {
                    letters += (c & 0xC0) != 0x80 ? 1 : 0;
                }
                const double across = ((cx1 - cx0) - 3.0) / (0.72 * static_cast<double>(std::max<std::size_t>(letters, 1)));
                const double h = std::max(1.0, std::min({height > 0.0 ? height : val, fits, across}));
                add(centred ? text((cx0 + cx1) / 2.0, cy0 + (cy1 - cy0 - room) / 2.0, value, h, 1, 1)
                            : text(cx0 + 1.5, cy0 + 1.5, value, h, 0, 0));
            }
        };
        // The projection symbol (ISO 5456-2): a truncated cone seen from its side and its end.
        // First angle: its narrow end points away from the circles; third angle: towards them.
        const auto projectionSymbol = [&](double cx0, double cy0, double cw, double ch, bool captioned) {
            const double h = std::max(1.0, std::min(ch - (captioned ? cap + 2.8 : 1.6), (cw - 3.0) / 3.0));
            const double sx = cx0 + 1.5, sy = cy0 + 0.8;
            const double big = h / 2.0, small = big * 0.5, mid = sy + big;
            const bool third = sheet.projection == core::Projection::ThirdAngle;
            const double t0 = sx, t1 = sx + h * 1.2;  // the side view, left
            const double nearEnd = third ? t1 : t0, farEnd = third ? t0 : t1;
            add(line(farEnd, mid - big, farEnd, mid + big, Pen::Thin));
            add(line(nearEnd, mid - small, nearEnd, mid + small, Pen::Thin));
            add(line(farEnd, mid - big, nearEnd, mid - small, Pen::Thin));
            add(line(farEnd, mid + big, nearEnd, mid + small, Pen::Thin));
            add(line(t0 - 1.0, mid, t1 + h * 1.6 + 1.0, mid, Pen::Centre));
            for (const double r : {big, small}) {
                Item circle;
                circle.kind = Item::Kind::Circle;
                circle.pen = Pen::Thin;
                circle.centre = {t1 + h * 0.4 + big, mid};
                circle.radius = r;
                circle.from = 0.0;
                circle.to = 2.0 * kPi;
                add(circle);
            }
        };
        for (const core::TitleCell& box : layout.cells) {
            const double cx0 = x0 + box.x, cy0 = y0 + box.y, cx1 = cx0 + box.width, cy1 = cy0 + box.height;
            if (box.field == "logo") {
                rectangle(items, cx0, cy0, cx1, cy1, Pen::Thin, "TITLE");
                if (!layout.logoPng.empty() && layout.logoWidth > 0 && layout.logoHeight > 0) {
                    // As big as fits, in the middle, its own proportions.
                    const double fit = std::min((box.width - 2.0) / layout.logoWidth, (box.height - 2.0) / layout.logoHeight);
                    const double w = layout.logoWidth * fit, h = layout.logoHeight * fit;
                    Item picture;
                    picture.kind = Item::Kind::Image;
                    picture.pen = Pen::Thin;
                    picture.points = {{(cx0 + cx1 - w) / 2.0, (cy0 + cy1 - h) / 2.0}, {(cx0 + cx1 + w) / 2.0, (cy0 + cy1 + h) / 2.0}};
                    picture.text = layout.logoPng;
                    picture.image = layout.logoRgb;
                    picture.pixels = {layout.logoWidth, layout.logoHeight};
                    add(picture);
                }
                continue;
            }
            cell(cx0, cy0, cx1, cy1, box.field == "projection" ? std::string("projection") : box.field, box.textHeight, box.centred,
                 box.caption);
            if (box.field == "projection") {
                projectionSymbol(cx0, cy0, box.width, box.height, box.caption != "-");
            }
        }
        // General tolerances and surface over the title block, when given.
        // (Those the layout has boxes for are in them.)
        bool boxedTolerance = false, boxedSurface = false;
        for (const core::TitleCell& box : layout.cells) {
            boxedTolerance = boxedTolerance || box.field == "tolerance";
            boxedSurface = boxedSurface || box.field == "surface";
        }
        const bool overTolerance = !boxedTolerance && !fields["tolerance"].empty();
        const bool overSurface = !boxedSurface && !fields["surface"].empty();
        if (overTolerance || overSurface) {
            const bool both = !boxedTolerance && !boxedSurface;
            if (!boxedTolerance) {
                cell(x0, y0 + bh, both ? x0 + bw / 2.0 : fx1, y0 + bh + row, "tolerance");
            }
            if (!boxedSurface) {
                cell(both ? x0 + bw / 2.0 : x0, y0 + bh, fx1, y0 + bh + row, "surface");
            }
        }
        // The parts list (ISO 7573) on top of all that: its captions next to the title block,
        // the items above them from 1 up.
        if (sheet.partsList && !sheet.views.empty()) {
            const PartsTable parts = partsTable(drawing, sheet);
            const double bottom = y0 + bh + (overTolerance || overSurface ? row : 0.0);
            const double line = 7.0;
            const double k = bw / 180.0;
            // Each column its width; those without one share what is left.
            const std::size_t n = parts.columns.size();
            std::vector<double> widths(n, 0.0);
            double fixed = 0.0;
            std::size_t open = 0;
            for (std::size_t c = 0; c < n; ++c) {
                const std::string& key = parts.columns[c].key;
                const double own = parts.columns[c].width > 0.0 ? parts.columns[c].width : key == "item" || key == "quantity" ? 14.0 : 0.0;
                widths[c] = own * k;
                fixed += widths[c];
                open += own > 0.0 ? 0 : 1;
            }
            const double share = open > 0 ? std::max(10.0, (bw - fixed) / static_cast<double>(open)) : 0.0;
            std::vector<double> columns{x0};
            for (std::size_t c = 0; c < n; ++c) {
                columns.push_back(columns.back() + (widths[c] > 0.0 ? widths[c] : share));
            }
            const double right = columns.back();
            const auto fit = [&](const std::string& words, double width, double height) {
                const double wide = textWidthOf(words, height);
                return wide <= width - 2.0 || wide <= 0.0 ? height : std::max(1.2, height * (width - 2.0) / wide);
            };
            const auto headerOf = [&](const core::PartsColumn& column) {
                if (!column.caption.empty()) {
                    return column.caption;
                }
                if (column.key == "name") {
                    return caption("partName");
                }
                if (column.key == "item" || column.key == "quantity" || column.key == "file" || column.key == "material") {
                    return caption(column.key);
                }
                return column.key.rfind("prop:", 0) == 0 ? column.key.substr(5) : column.key;
            };
            const auto writeRow = [&](double y, const std::vector<std::string>& words, double height, Pen pen) {
                rectangle(items, columns.front(), y, columns.back(), y + line, pen, "PARTS");
                for (std::size_t c = 1; c < n; ++c) {
                    Item divide = line_(columns[c], y, columns[c], y + line);
                    divide.layer = "PARTS";
                    items.push_back(divide);
                }
                for (std::size_t c = 0; c < n && c < words.size(); ++c) {
                    if (words[c].empty()) {
                        continue;
                    }
                    const bool centred = parts.columns[c].key == "item" || parts.columns[c].key == "quantity";
                    const double width = columns[c + 1] - columns[c];
                    Item word = text(centred ? (columns[c] + columns[c + 1]) / 2.0 : columns[c] + 1.5, y + line / 2.0, words[c],
                                     fit(words[c], width, height), centred ? 1 : 0, 1);
                    word.layer = "PARTS";
                    items.push_back(word);
                }
            };
            std::vector<std::string> captions;
            for (const core::PartsColumn& column : parts.columns) {
                captions.push_back(headerOf(column));
            }
            writeRow(bottom, captions, style.captionHeight * 1.2, Pen::Frame);
            double y = bottom + line, highest = y, lowest = bottom, leftmost = x0;
            const double shift = right - x0 + 3.0, ceiling = picture.height - (y0 > 0.0 ? y0 : style.margin);
            for (const auto& cells : parts.rows) {
                // Up to the frame; what is left goes on beside it, over captions of its own.
                if (y + line > ceiling + 0.01 && leftmost - shift > y0) {
                    for (double& c : columns) c -= shift;
                    leftmost -= shift;
                    lowest = y0;
                    writeRow(y0, captions, style.captionHeight * 1.2, Pen::Frame);
                    y = y0 + line;
                }
                writeRow(y, cells, std::min(style.textHeight, 3.0), Pen::Thin);
                y += line;
                highest = std::max(highest, y);
            }
            picture.partsList = std::array<double, 4>{leftmost, lowest, right, highest};
        }
        // The fit table (ISO 286): each class the sheet's dimensions carry with its limit
        // deviations, over the parts list or the title block, half as wide, on the right.
        if (sheet.fitTable) {
            struct FitRow {
                std::string size, name, upper, lower;
            };
            std::vector<FitRow> rows;
            const core::DrawingStandard numbers = sheet.numbers();
            for (const core::Annotation& annotation : sheet.annotations) {
                if (annotation.tolerance != core::ToleranceKind::Fit || annotation.fit.empty()) {
                    continue;
                }
                const auto value = core::measuredValue(annotation);
                if (!value || annotation.kind == core::AnnotationKind::Angle) {
                    continue;
                }
                const double size = std::abs(*value);
                const std::string written = (annotation.kind == core::AnnotationKind::Diameter ? "\xE2\x8C\x80"
                                             : annotation.kind == core::AnnotationKind::Radius ? "R" : "") +
                                            core::formatValue(size, annotation.decimals, numbers);
                const auto slash = annotation.fit.find('/');
                for (const std::string& name : slash == std::string::npos
                                                   ? std::vector<std::string>{annotation.fit}
                                                   : std::vector<std::string>{annotation.fit.substr(0, slash), annotation.fit.substr(slash + 1)}) {
                    const auto deviations = core::isoDeviations(size, name);
                    if (!deviations || std::any_of(rows.begin(), rows.end(), [&](const FitRow& r) { return r.size == written && r.name == name; })) {
                        continue;
                    }
                    rows.push_back({written, name, core::formatDeviation((*deviations)[0], numbers),
                                    core::formatDeviation((*deviations)[1], numbers)});
                }
            }
            if (!rows.empty()) {
                const double line = 6.0;
                const double left = fx1 - bw / 2.0;
                const double w = fx1 - left;
                const std::array<double, 5> columns{left, left + w * 0.3, left + w * 0.52, left + w * 0.76, fx1};
                double y = picture.partsList ? (*picture.partsList)[3] : y0 + bh + (overTolerance || overSurface ? row : 0.0);
                const double base = y;
                const auto writeRow = [&](const std::array<std::string, 4>& words, double height, Pen pen) {
                    rectangle(items, left, y, fx1, y + line, pen, "PARTS");
                    for (int c = 1; c < 4; ++c) {
                        Item divide = line_(columns[c], y, columns[c], y + line);
                        divide.layer = "PARTS";
                        items.push_back(divide);
                    }
                    for (int c = 0; c < 4; ++c) {
                        Item word = text((columns[c] + columns[c + 1]) / 2.0, y + line / 2.0, words[c], height, 1, 1);
                        word.layer = "PARTS";
                        items.push_back(word);
                    }
                    y += line;
                };
                // Read from the bottom up like the parts list: captions at its foot.
                writeRow({caption("fitSize"), caption("fitClass"), caption("fitUpper"), caption("fitLower")}, style.captionHeight * 1.2,
                         Pen::Frame);
                for (const FitRow& r : rows) {
                    writeRow({r.size, r.name, r.upper, r.lower}, std::min(style.textHeight, 2.5), Pen::Thin);
                }
                picture.fitTable = std::array<double, 4>{left, base, fx1, y};
            }
        }
        // Tables of one's own: from their lower left corner up, the header row framed thick.
        for (const core::DrawingTable& table : sheet.tables) {
            if (table.cells.empty()) {
                continue;
            }
            std::size_t n = 0;
            for (const auto& cells : table.cells) {
                n = std::max(n, cells.size());
            }
            std::vector<double> columns{table.at.x};
            for (std::size_t c = 0; c < n; ++c) {
                columns.push_back(columns.back() + (c < table.widths.size() && table.widths[c] > 1.0 ? table.widths[c] : 25.0));
            }
            const double line = table.rowHeight > 2.0 ? table.rowHeight : 7.0;
            const double top = table.at.y + line * static_cast<double>(table.cells.size());
            const auto own = linked(sheet.views.empty() ? 0 : sheet.views.front().id);
            for (std::size_t r = 0; r < table.cells.size(); ++r) {
                const double y1 = top - line * static_cast<double>(r), y = y1 - line;
                const bool head = table.header && r == 0;
                for (std::size_t c = 0; c < n; ++c) {
                    rectangle(items, columns[c], y, columns[c + 1], y1, Pen::Thin, "TABLES");
                    const std::string words = c < table.cells[r].size() ? core::expandProperties(table.cells[r][c], own) : std::string();
                    if (words.empty()) {
                        continue;
                    }
                    const double height = head ? style.captionHeight * 1.3 : std::min(style.textHeight, 3.0);
                    const double width = columns[c + 1] - columns[c];
                    const double wide = textWidthOf(words, height);
                    Item word = text(head ? (columns[c] + columns[c + 1]) / 2.0 : columns[c] + 1.5, y + line / 2.0, words,
                                     wide <= width - 2.0 ? height : std::max(1.2, height * (width - 2.0) / wide), head ? 1 : 0, 1);
                    word.layer = "TABLES";
                    items.push_back(word);
                }
            }
            rectangle(items, columns.front(), table.at.y, columns.back(), top, Pen::Frame, "TABLES");
            if (table.header && table.cells.size() > 1) {
                Item under = line_(columns.front(), top - line, columns.back(), top - line);
                under.pen = Pen::Frame;
                under.layer = "TABLES";
                items.push_back(under);
            }
            picture.tables[table.id] = {columns.front(), table.at.y, columns.back(), top};
        }
        // The revision table in the upper right corner of the frame, as wide as the title block:
        // its captions under the frame's edge, the revisions under them, oldest first.
        if (!sheet.revisions.empty()) {
            const double line = 7.0, k = bw / 180.0;
            const std::array<double, 5> columns{x0, x0 + 15.0 * k, x0 + 110.0 * k, x0 + 145.0 * k, fx1};
            const auto fit = [&](const std::string& words, double width, double height) {
                std::size_t letters = 0;
                for (const unsigned char c : words) {
                    letters += (c & 0xC0) != 0x80 ? 1 : 0;
                }
                return std::max(1.2, std::min(height, (width - 3.0) / (0.72 * static_cast<double>(std::max<std::size_t>(letters, 1)))));
            };
            const auto writeRow = [&](double y, const std::array<std::string, 4>& words, double height, Pen pen) {
                rectangle(items, x0, y, fx1, y + line, pen, "REVISIONS");
                for (int c = 1; c < 4; ++c) {
                    Item divide = line_(columns[c], y, columns[c], y + line);
                    divide.layer = "REVISIONS";
                    items.push_back(divide);
                }
                for (int c = 0; c < 4; ++c) {
                    if (words[c].empty()) {
                        continue;
                    }
                    const bool centred = c == 0;
                    const double width = columns[c + 1] - columns[c];
                    Item word = text(centred ? (columns[c] + columns[c + 1]) / 2.0 : columns[c] + 1.5, y + line / 2.0, words[c],
                                     fit(words[c], width, height), centred ? 1 : 0, 1);
                    word.layer = "REVISIONS";
                    items.push_back(word);
                }
            };
            double y = fy1 - line;
            writeRow(y, {caption("revLetter"), caption("revDescription"), caption("revDate"), caption("revBy")},
                     style.captionHeight * 1.2, Pen::Frame);
            for (const core::Revision& revision : sheet.revisions) {
                y -= line;
                writeRow(y, {revision.letter, revision.description, revision.date, revision.by}, std::min(style.textHeight, 3.0),
                         Pen::Thin);
            }
            picture.revisionTable = std::array<double, 4>{x0, y, fx1, fy1};
        }
    }
    // Dimensions that lost their edges.
    for (const LostAnnotation& lost : lostAnnotations(drawing, sheetIndex)) {
        picture.lost.push_back(lost.id);
    }
    if (!picture.lost.empty()) {
        for (Item& item : picture.items) {
            if (item.annotation != 0 && std::find(picture.lost.begin(), picture.lost.end(), item.annotation) != picture.lost.end()) {
                item.lost = true;
            }
        }
    }
    // The drawing's layers: their colours and widths for what has none of its own, those not
    // shown taken out, those not printed marked.
    if (!drawing.layers.empty()) {
        std::erase_if(picture.items, [&](const Item& item) {
            const core::DrawingLayer* layer = drawing.findLayer(item.layer);
            return layer != nullptr && !layer->shown;
        });
        for (Item& item : picture.items) {
            if (const core::DrawingLayer* layer = drawing.findLayer(item.layer)) {
                if (item.colour < 0) item.colour = layer->colour;
                if (item.width <= 0.0 && item.pen != Pen::Text) item.width = layer->width;
                item.printed = layer->printed;
            }
        }
    }
    return picture;
}

std::vector<core::ViewId> layoutStandardViews(DrawingBuilder& builder, core::Drawing& drawing, std::size_t sheetIndex,
                                              const std::string& source, bool isometric, const std::string& front) {
    if (sheetIndex >= drawing.sheets.size()) {
        return {};
    }
    core::Sheet& sheet = drawing.sheets[sheetIndex];
    const auto frontOrientation = core::namedOrientation(front);
    if (!frontOrientation) {
        return {};
    }
    // Above and to the right in third angle; below and to the right in first angle (the view
    // from the left then): the drawing reads from its front view down and across.
    const bool third = sheet.projection == core::Projection::ThirdAngle;
    const core::ViewSide vertical = third ? core::ViewSide::Above : core::ViewSide::Below;
    const core::ViewSide horizontal = core::ViewSide::Right;
    const core::ViewOrientation topOrientation = core::projectedOrientation(*frontOrientation, vertical, sheet.projection);
    const core::ViewOrientation sideOrientation = core::projectedOrientation(*frontOrientation, horizontal, sheet.projection);
    const auto f = builder.modelSize(source, *frontOrientation);
    const auto t = builder.modelSize(source, topOrientation);
    const auto s = builder.modelSize(source, sideOrientation);
    if (!f || !t || !s) {
        return {};
    }
    std::optional<std::array<double, 2>> iso;
    core::ViewOrientation isoOrientation;
    if (isometric) {
        isoOrientation = *core::namedOrientation("isometric");
        iso = builder.modelSize(source, isoOrientation);
    }
    const core::DrawingStyle style = core::styleOf(sheet.standard);
    const auto size = sheet.size();
    // The room inside the frame, the title block's height kept free along the bottom.
    const double gap = 15.0;
    const double roomWidth = size[0] - style.leftMargin - style.margin - 2.0 * gap;
    const double roomHeight = size[1] - 2.0 * style.margin - 36.0 - 3.0 * gap;
    // Model mm across: front and side views side by side; up: front and top one above the other.
    const double across = (*f)[0] + (*s)[0];
    const double up = (*f)[1] + (*t)[1];
    const auto scale = core::fittingScale(across * 1.15, up * 1.15, roomWidth - gap, roomHeight - gap);
    sheet.scaleNumerator = scale[0];
    sheet.scaleDenominator = scale[1];
    const double k = scale[0] / scale[1];
    // Spread evenly: the gaps between views and to the frame alike.
    const double spaceX = std::max(gap, (roomWidth - across * k) / 3.0);
    const double spaceY = std::max(gap, (roomHeight - up * k) / 3.0);
    const double left = style.leftMargin + gap;
    const double bottom = style.margin + 36.0 + gap;
    core::DrawingView frontView;
    frontView.id = drawing.nextViewId++;
    frontView.name = "Front";
    frontView.source = source;
    frontView.orientation = *frontOrientation;
    frontView.position.x = left + spaceX + (*f)[0] * k / 2.0;
    // The front view in the upper half in first angle (its top view below it), lower in third.
    const double frontY = third ? bottom + spaceY + (*f)[1] * k / 2.0
                                : bottom + spaceY * 2.0 + (*t)[1] * k + (*f)[1] * k / 2.0;
    frontView.position.y = frontY;
    core::DrawingView topView;
    topView.id = drawing.nextViewId++;
    topView.name = third ? "Top" : "Top";
    topView.parent = frontView.id;
    topView.side = vertical;
    topView.offset = ((*f)[1] + (*t)[1]) * k / 2.0 + spaceY;
    core::DrawingView sideView;
    sideView.id = drawing.nextViewId++;
    sideView.name = third ? "Right" : "Left";
    sideView.parent = frontView.id;
    sideView.side = horizontal;
    sideView.offset = ((*f)[0] + (*s)[0]) * k / 2.0 + spaceX;
    std::vector<core::ViewId> made = {frontView.id, topView.id, sideView.id};
    sheet.views.push_back(frontView);
    sheet.views.push_back(topView);
    sheet.views.push_back(sideView);
    if (iso) {
        // In the free corner: beside the top view, above the title block or at the top right.
        core::DrawingView isoView;
        isoView.id = drawing.nextViewId++;
        isoView.name = "Isometric";
        isoView.source = source;
        isoView.orientation = isoOrientation;
        isoView.tangentLines = true;
        const double sideX = frontView.position.x + sideView.offset;
        const double topY = third ? frontY + topView.offset : frontY - topView.offset;
        isoView.position = {sideX, topY};
        // The room round that point: to the front view's column and the frame across, to the
        // front view's row and the frame (or the title block) up and down.
        const double frontRight = frontView.position.x + (*f)[0] * k / 2.0;
        const double cellWidth = 2.0 * std::min(sideX - frontRight - gap / 2.0, size[0] - style.margin - gap / 2.0 - sideX);
        const double towardsFront = std::abs(topY - frontY) - (*f)[1] * k / 2.0 - gap / 2.0;
        const double towardsEdge = third ? size[1] - style.margin - gap / 2.0 - topY : topY - (style.margin + 36.0 + gap / 2.0);
        const double cellHeight = 2.0 * std::min(towardsFront, towardsEdge);
        const auto fits = core::fittingScale((*iso)[0], (*iso)[1], std::max(cellWidth, 1.0), std::max(cellHeight, 1.0));
        const double isoScale = fits[0] / fits[1];
        if (isoScale < k - 1e-12) {
            isoView.scale = isoScale;
        }
        made.push_back(isoView.id);
        sheet.views.push_back(isoView);
    }
    return made;
}

bool arrangeViews(DrawingBuilder& builder, core::Drawing& drawing, std::size_t sheetIndex) {
    if (sheetIndex >= drawing.sheets.size() || drawing.sheets[sheetIndex].views.empty()) {
        return false;
    }
    const SheetPicture picture = builder.draw(drawing, sheetIndex);
    core::Sheet& sheet = drawing.sheets[sheetIndex];
    // The groups: a view and every view projected from it, its box round all of theirs.
    struct Group {
        core::ViewId root = 0;
        std::array<double, 4> box{1e300, 1e300, -1e300, -1e300};
        core::Point2 middle;  // the root's middle now
        bool fixed = false;   // a scale of its own: it keeps its size
        std::vector<std::array<double, 4>> parts;  // each view's own box with its dimensions
        std::vector<core::ViewId> partViews;
    };
    std::vector<Group> groups;
    const auto rootOf = [&](const core::DrawingView& view) {
        const core::DrawingView* at = &view;
        for (int guard = 0; guard < 64 && at->projected(); ++guard) {
            const core::DrawingView* up = drawing.findView(at->parent);
            if (up == nullptr || up == at) {
                break;
            }
            at = up;
        }
        return at->id;
    };
    const double label = 10.0;  // room for a view's letters over it or its name under it
    for (const core::DrawingView& view : sheet.views) {
        const auto box = picture.views.find(view.id);
        if (box == picture.views.end()) {
            continue;
        }
        const core::ViewId root = rootOf(view);
        auto group = std::find_if(groups.begin(), groups.end(), [&](const Group& g) { return g.root == root; });
        if (group == groups.end()) {
            groups.push_back({});
            group = std::prev(groups.end());
            group->root = root;
            if (const core::DrawingView* rootView = drawing.findView(root)) {
                group->middle = drawing.viewPosition(*rootView);
                group->fixed = rootView->scale > 0.0;
            }
        }
        // Round each view: a little, more over one with letters above it (a section, a detail)
        // and round one a section's line runs across (its ends, arrows and letters).
        const bool lettered = view.kind == core::ViewKind::Section || view.kind == core::ViewKind::Detail ||
                              view.kind == core::ViewKind::Auxiliary;
        const bool cutAcross = std::any_of(sheet.views.begin(), sheet.views.end(), [&](const core::DrawingView& other) {
            return other.parent == view.id && (other.kind == core::ViewKind::Section || other.kind == core::ViewKind::Auxiliary);
        });
        const double side = cutAcross ? label : 4.0;
        group->parts.push_back({box->second[0] - side, box->second[1] - side, box->second[2] + side,
                                box->second[3] + std::max(side, lettered ? label : 4.0)});
        group->partViews.push_back(view.id);
        const auto& part = group->parts.back();
        group->box[0] = std::min(group->box[0], part[0]);
        group->box[1] = std::min(group->box[1], part[1]);
        group->box[2] = std::max(group->box[2], part[2]);
        group->box[3] = std::max(group->box[3], part[3]);
    }
    // A view's dimensions and notes go with it.
    for (const core::Annotation& annotation : sheet.annotations) {
        const auto box = picture.annotations.find(annotation.id);
        const core::DrawingView* view = drawing.findView(annotation.view);
        if (box == picture.annotations.end() || view == nullptr) {
            continue;
        }
        const core::ViewId root = rootOf(*view);
        const auto group = std::find_if(groups.begin(), groups.end(), [&](const Group& g) { return g.root == root; });
        if (group != groups.end()) {
            for (std::size_t k = 0; k < group->parts.size(); ++k) {
                if (group->partViews[k] == annotation.view) {
                    auto& part = group->parts[k];
                    part[0] = std::min(part[0], box->second[0] - 2.0);
                    part[1] = std::min(part[1], box->second[1] - 2.0);
                    part[2] = std::max(part[2], box->second[2] + 2.0);
                    part[3] = std::max(part[3], box->second[3] + 2.0);
                }
            }
            group->box[0] = std::min(group->box[0], box->second[0] - 2.0);
            group->box[1] = std::min(group->box[1], box->second[1] - 2.0);
            group->box[2] = std::max(group->box[2], box->second[2] + 2.0);
            group->box[3] = std::max(group->box[3], box->second[3] + 2.0);
        }
    }
    if (groups.empty()) {
        return false;
    }
    // The biggest first, in rows from the top left, each row as high as its tallest.
    std::stable_sort(groups.begin(), groups.end(), [](const Group& a, const Group& b) {
        return (a.box[2] - a.box[0]) * (a.box[3] - a.box[1]) > (b.box[2] - b.box[0]) * (b.box[3] - b.box[1]);
    });
    const core::DrawingStyle style = core::styleOf(sheet.standard);
    const auto size = sheet.size();
    const double gap = 10.0;
    const double left = style.leftMargin + gap, right = size[0] - style.margin - gap;
    const double top = size[1] - style.margin - gap, bottom = style.margin + gap;
    // The title block (180 mm wide in the lower right corner) is in the way, the rest of the
    // bottom is free.
    // Its height from what is drawn of it and of the parts list over it.
    double blockTop = style.margin + 36.0, blockLeft = size[0] - style.margin - 180.0;
    for (const DrawingItem& item : picture.items) {
        if (item.view == 0 && (item.layer == "TITLE" || item.layer == "PARTS")) {
            for (const auto& p : item.points) {
                blockTop = std::max(blockTop, p[1]);
                blockLeft = std::min(blockLeft, p[0]);
            }
        }
    }
    const std::array<double, 4> titleBlock{blockLeft - gap, 0.0, size[0], blockTop + gap};
    // And the revision table in the upper right corner.
    std::vector<std::array<double, 4>> obstacles{titleBlock};
    {
        double x0 = 1e300, y0 = 1e300;
        for (const DrawingItem& item : picture.items) {
            if (item.view == 0 && item.layer == "REVISIONS") {
                for (const auto& p : item.points) {
                    x0 = std::min(x0, p[0]);
                    y0 = std::min(y0, p[1]);
                }
            }
        }
        if (x0 < 1e299) {
            obstacles.push_back({x0 - gap, y0 - gap, size[0], size[1]});
        }
    }
    const double now = sheet.scale();
    struct Spot {
        double x, y;  // the lower left corner of a group's box
    };
    // Lays the groups out at 'factor' times their size now: where each goes, or nothing. Each in
    // turn at the highest, then leftmost, free corner (beside or under one placed) it fits at.
    const auto pack = [&](double factor) -> std::optional<std::vector<Spot>> {
        std::vector<Spot> spots;
        std::vector<std::array<double, 4>> placed = obstacles;  // x0, y0, x1, y1 with the gap round them
        std::vector<std::array<double, 2>> corners{{left, top}};  // top left corners to try
        for (std::size_t i = 1; i < obstacles.size(); ++i) {
            corners.push_back({std::max(left, obstacles[i][0]), obstacles[i][1]});  // under the revision table
            corners.push_back({left, obstacles[i][1]});
        }
        for (const Group& group : groups) {
            const double f = group.fixed ? 1.0 : factor;
            const double w = (group.box[2] - group.box[0]) * f, h = (group.box[3] - group.box[1]) * f;
            // Its views' boxes with its top left corner at 'corner'.
            const auto shifted = [&](const std::array<double, 2>& corner) {
                std::vector<std::array<double, 4>> out;
                for (const auto& part : group.parts) {
                    out.push_back({corner[0] + (part[0] - group.box[0]) * f, corner[1] - h + (part[1] - group.box[1]) * f,
                                   corner[0] + (part[2] - group.box[0]) * f, corner[1] - h + (part[3] - group.box[1]) * f});
                }
                return out;
            };
            bool found = false;
            std::array<double, 2> best{};
            for (const auto& corner : corners) {
                if (corner[0] + w > right + 1e-9 || corner[1] - h < bottom - 1e-9 || corner[0] < left - 1e-9 ||
                    corner[1] > top + 1e-9) {
                    continue;
                }
                const auto mine = shifted(corner);
                const bool clear = std::none_of(mine.begin(), mine.end(), [&](const std::array<double, 4>& m) {
                    return std::any_of(placed.begin(), placed.end(), [&](const std::array<double, 4>& r) {
                        return m[0] < r[2] - 1e-9 && m[2] > r[0] + 1e-9 && m[1] < r[3] - 1e-9 && m[3] > r[1] + 1e-9;
                    });
                });
                if (clear && (!found || corner[1] > best[1] + 1e-6 || (std::abs(corner[1] - best[1]) <= 1e-6 && corner[0] < best[0]))) {
                    best = corner;
                    found = true;
                }
            }
            if (!found) {
                return std::nullopt;
            }
            spots.push_back({best[0], best[1] - h});
            for (const auto& m : shifted(best)) {
                placed.push_back({m[0], m[1] - gap, m[2] + gap, m[3]});
                corners.push_back({m[2] + gap, m[3]});        // beside it
                corners.push_back({m[0], m[1] - gap});        // under it
                corners.push_back({left, m[1] - gap});        // a new row under it
                // Beside it with the group's top level with its top.
                corners.push_back({m[2] + gap, top});
            }
        }
        return spots;
    };
    std::array<double, 2> chosen = core::standardScales().front();
    std::optional<std::vector<Spot>> spots;
    for (const auto& scale : core::standardScales()) {
        if (auto fits = pack(scale[0] / scale[1] / now)) {
            chosen = scale;
            spots = std::move(fits);
        }
    }
    if (!spots) {
        spots = pack(chosen[0] / chosen[1] / now);
        if (!spots) {
            return false;
        }
    }
    const double g = chosen[0] / chosen[1] / now;
    // The whole layout in the middle of the room.
    {
        double x0 = 1e300, y0 = 1e300, x1 = -1e300, y1 = -1e300;
        for (std::size_t i = 0; i < groups.size(); ++i) {
            const double f = groups[i].fixed ? 1.0 : g;
            x0 = std::min(x0, (*spots)[i].x);
            y0 = std::min(y0, (*spots)[i].y);
            x1 = std::max(x1, (*spots)[i].x + (groups[i].box[2] - groups[i].box[0]) * f);
            y1 = std::max(y1, (*spots)[i].y + (groups[i].box[3] - groups[i].box[1]) * f);
        }
        const double dx = (left + right) / 2.0 - (x0 + x1) / 2.0, dy = (bottom + top) / 2.0 - (y0 + y1) / 2.0;
        // As far towards the middle as keeps clear of the title block.
        const auto clear = [&](double sx, double sy) {
            for (std::size_t i = 0; i < groups.size(); ++i) {
                const double f = groups[i].fixed ? 1.0 : g;
                const double a0 = (*spots)[i].x + sx, b0 = (*spots)[i].y + sy;
                const double a1 = a0 + (groups[i].box[2] - groups[i].box[0]) * f, b1 = b0 + (groups[i].box[3] - groups[i].box[1]) * f;
                for (const auto& r : obstacles) {
                    if (a0 < r[2] && a1 > r[0] && b0 < r[3] && b1 > r[1]) {
                        return false;
                    }
                }
            }
            return true;
        };
        for (const auto& [sx, sy] : std::vector<std::pair<double, double>>{{dx, dy}, {dx, 0.0}, {0.0, dy}, {dx / 2.0, dy / 2.0}}) {
            if (clear(sx, sy)) {
                for (Spot& spot : *spots) {
                    spot.x += sx;
                    spot.y += sy;
                }
                break;
            }
        }
    }
    sheet.scaleNumerator = chosen[0];
    sheet.scaleDenominator = chosen[1];
    for (core::DrawingView& view : sheet.views) {
        const core::ViewId root = rootOf(view);
        const bool fixed = std::any_of(groups.begin(), groups.end(), [&](const Group& each) { return each.root == root && each.fixed; });
        if (view.projected() && !fixed) {
            view.offset *= g;
        }
    }
    for (std::size_t i = 0; i < groups.size(); ++i) {
        const Group& group = groups[i];
        core::DrawingView* root = nullptr;
        for (core::DrawingView& view : sheet.views) {
            if (view.id == group.root) {
                root = &view;
            }
        }
        if (root == nullptr) {
            continue;
        }
        const double f = group.fixed ? 1.0 : g;
        root->position = {(*spots)[i].x + (group.middle.x - group.box[0]) * f,
                          (*spots)[i].y + (group.middle.y - group.box[1]) * f};
    }
    return true;
}

const ProjectedView* DrawingBuilder::viewProjection(const core::Drawing& drawing, const core::DrawingView& view) {
    const ProjectedView* seen = seenOf(drawing, view);
    return seen != nullptr && !seen->edges.empty() ? seen : nullptr;
}

namespace {

}  // namespace

namespace {

// What a view shows, to check dimensions against: its edges in a grid, its corners and circles,
// how near counts as on them and how far a lost point may be put back.
struct SeenGeometry {
    const ProjectedView* seen = nullptr;
    std::unique_ptr<EdgeGrid> grid;
    ViewGeometry geometry;
    double tol = 1e-3, reach = 5.0;
    const ProjectedEdge* first = nullptr;
    std::size_t count = 0;

    explicit SeenGeometry(const ProjectedView* view) : seen(view) {
        if (seen == nullptr) {
            return;
        }
        first = seen->edges.data();
        count = seen->edges.size();
        grid = std::make_unique<EdgeGrid>(*seen);
        geometry = viewGeometry(*seen, true);
        const double size = std::max(seen->box[2] - seen->box[0], seen->box[3] - seen->box[1]);
        tol = std::max(1e-3, size * 1e-5) * 2.0;
        reach = std::max(2.0, size * 0.15);
    }
    bool atVertex(const core::Point2& p) const {
        return std::any_of(geometry.vertices.begin(), geometry.vertices.end(),
                           [&](const core::Point2& q) { return std::hypot(q.x - p.x, q.y - p.y) <= tol; });
    }
    bool atCentre(const core::Point2& p) const {
        return std::any_of(geometry.circles.begin(), geometry.circles.end(),
                           [&](const ViewGeometry::Circle& c) { return std::hypot(c.centre.x - p.x, c.centre.y - p.y) <= tol; });
    }
    // What a point lies on: 1 a corner, 3 a circle's centre, 2 an edge, 0 nothing.
    std::uint8_t anchorOf(const core::Point2& p) const {
        return atVertex(p) ? 1 : atCentre(p) ? 3 : grid->onEdge(p, tol) ? 2 : 0;
    }
};

// A view's edges sorted for looking things up; the ones made before while the view is the same.
std::shared_ptr<const SeenGeometry> lookedAt(const ProjectedView* view) {
    if (view == nullptr) return std::make_shared<const SeenGeometry>(nullptr);
    auto known = std::static_pointer_cast<const SeenGeometry>(view->looked);
    // A copy of a view brings along what was made for the other one.
    if (!known || known->seen != view || known->count != view->edges.size() || known->first != view->edges.data()) {
        known = std::make_shared<const SeenGeometry>(view);
        view->looked = known;
    }
    return known;
}

// The dimensions whose points are checked against the edges, and those that sit on a circle.
bool checkedPoints(const core::Annotation& a) {
    using K = core::AnnotationKind;
    return a.view != 0 && (a.kind == K::Horizontal || a.kind == K::Vertical || a.kind == K::Aligned || a.kind == K::Angle ||
                           a.kind == K::OrdinateHorizontal || a.kind == K::OrdinateVertical || a.kind == K::Chamfer ||
                           a.kind == K::CentreLine);
}
bool checkedCircle(const core::Annotation& a) {
    return a.view != 0 && (a.kind == core::AnnotationKind::Radius || a.kind == core::AnnotationKind::Diameter);
}

}  // namespace

void DrawingBuilder::anchorAnnotations(core::Drawing& drawing) {
    std::map<core::ViewId, std::shared_ptr<const SeenGeometry>> views;
    for (core::Sheet& sheet : drawing.sheets) {
        for (core::Annotation& a : sheet.annotations) {
            if (!checkedPoints(a) || a.anchorsHold()) {
                continue;
            }
            auto& seen = views[a.view];
            if (!seen) {
                const core::DrawingView* view = drawing.findView(a.view);
                seen = lookedAt(view != nullptr ? viewProjection(drawing, *view) : nullptr);
            }
            if (seen->seen == nullptr) {
                continue;
            }
            a.anchors.clear();
            for (const core::Point2& p : a.points) {
                a.anchors.push_back(seen->anchorOf(p));
            }
            a.anchored = a.points;
        }
    }
}

namespace {
double awayFromSegment(const core::Point2& p, const core::Point2& a, const core::Point2& b) {
    const double dx = b.x - a.x, dy = b.y - a.y, long2 = dx * dx + dy * dy;
    const double t = long2 > 0.0 ? std::clamp(((p.x - a.x) * dx + (p.y - a.y) * dy) / long2, 0.0, 1.0) : 0.0;
    return std::hypot(p.x - a.x - t * dx, p.y - a.y - t * dy);
}
}  // namespace

std::vector<LostAnnotation> DrawingBuilder::lostAnnotations(const core::Drawing& drawing, std::size_t sheetIndex) {
    std::vector<LostAnnotation> out;
    if (sheetIndex >= drawing.sheets.size()) {
        return out;
    }
    const core::Sheet& sheet = drawing.sheets[sheetIndex];
    std::map<core::ViewId, std::shared_ptr<const SeenGeometry>> views;
    // On a centre line drawn by hand: axes have no edge by them, and are measured to.
    const auto onAxis = [&](core::ViewId view, const core::Point2& p, double tol) {
        return std::any_of(sheet.annotations.begin(), sheet.annotations.end(), [&](const core::Annotation& each) {
            // An outline drawn there of what the model leaves out.
            if (each.kind == core::AnnotationKind::Sketch && each.view == view && each.points.size() > 1) {
                for (std::size_t i = 0; i + 1 < each.points.size() + (each.closed ? 1 : 0); ++i)
                    if (awayFromSegment(p, each.points[i], each.points[(i + 1) % each.points.size()]) < tol) return true;
                return false;
            }
            return each.kind == core::AnnotationKind::CentreLine && each.view == view &&
                   (each.points.size() == 2 ? awayFromSegment(p, each.points[0], each.points[1]) < tol
                                            : std::any_of(each.points.begin(), each.points.end(), [&](const core::Point2& q) { return std::hypot(q.x - p.x, q.y - p.y) < tol; }));
        });
    };
    for (const core::Annotation& a : sheet.annotations) {
        const bool round = checkedCircle(a);
        if (!checkedPoints(a) && !round) {
            continue;
        }
        auto& slot = views[a.view];
        if (!slot) {
            const core::DrawingView* view = drawing.findView(a.view);
            slot = lookedAt(view != nullptr ? viewProjection(drawing, *view) : nullptr);
        }
        const SeenGeometry* seen = slot.get();
        if (seen->seen == nullptr) {
            continue;
        }
        const auto nearestCircle = [&](const core::Point2& centre, double radius) -> std::pair<const ViewGeometry::Circle*, double> {
            const ViewGeometry::Circle* best = nullptr;
            double score = std::numeric_limits<double>::max();
            for (const auto& c : seen->geometry.circles) {
                const double d = std::hypot(c.centre.x - centre.x, c.centre.y - centre.y) + (radius > 0.0 ? std::fabs(c.radius - radius) : 0.0);
                if (d < score) {
                    score = d;
                    best = &c;
                }
            }
            return {best, score};
        };
        LostAnnotation lost;
        lost.id = a.id;
        lost.view = a.view;
        if (round) {
            // Still on a circle's centre: it follows that circle's size by itself.
            if (seen->atCentre(a.centre)) {
                continue;
            }
            const auto [circle, score] = nearestCircle(a.centre, a.radius);
            lost.points.push_back(-1);
            if (circle != nullptr && score <= seen->reach) {
                core::Annotation fixed = a;
                const double dx = circle->centre.x - a.centre.x, dy = circle->centre.y - a.centre.y;
                fixed.centre = circle->centre;
                fixed.radius = circle->radius;
                fixed.place = {a.place.x + dx, a.place.y + dy};
                for (core::Point2& p : fixed.points) {
                    p = {p.x + dx, p.y + dy};
                }
                lost.moved = score;
                lost.reattached = fixed;
            }
            out.push_back(std::move(lost));
            continue;
        }
        // Each point where it was put: on a corner, a circle's centre or an edge (not known for
        // dimensions from before: on any of them).
        for (std::size_t i = 0; i < a.points.size(); ++i) {
            const core::Point2& p = a.points[i];
            const std::uint8_t was = a.anchorsHold() ? a.anchors[i] : 0;
            const bool ok = was == 1   ? seen->atVertex(p)
                            : was == 3 ? seen->atCentre(p)
                            : was == 2 ? seen->grid->onEdge(p, seen->tol)
                                       : a.kind == core::AnnotationKind::CentreLine || seen->anchorOf(p) != 0 || onAxis(a.view, p, seen->tol);
            if (!ok) {
                lost.points.push_back(static_cast<int>(i));
            }
        }
        if (lost.points.empty()) {
            continue;
        }
        // Put back: each lost point onto the nearest corner or centre (a centre where it was on
        // one) not taken by another of its points; the dimension line moves with them.
        core::Annotation fixed = a;
        if (!a.anchorsHold()) {
            fixed.anchors.assign(a.points.size(), 0);
        }
        bool fixable = true;
        double moved = 0.0, sx = 0.0, sy = 0.0;
        for (const int i : lost.points) {
            const std::size_t at = static_cast<std::size_t>(i);
            const core::Point2 p = a.points[at];
            const std::uint8_t was = a.anchorsHold() ? a.anchors[at] : 0;
            std::vector<std::pair<core::Point2, std::uint8_t>> candidates;
            if (was != 3) {
                for (const auto& v : seen->geometry.vertices) candidates.push_back({v, 1});
            }
            if (was == 3 || was == 0) {
                for (const auto& c : seen->geometry.circles) candidates.push_back({c.centre, 3});
            }
            const std::pair<core::Point2, std::uint8_t>* best = nullptr;
            double nearest = seen->reach;
            for (const auto& candidate : candidates) {
                const core::Point2& q = candidate.first;
                const double d = std::hypot(q.x - p.x, q.y - p.y);
                bool taken = false;
                for (std::size_t k = 0; k < fixed.points.size(); ++k) {
                    if (k != at && std::hypot(fixed.points[k].x - q.x, fixed.points[k].y - q.y) < seen->tol) {
                        taken = true;
                    }
                }
                if (d < nearest && !taken) {
                    nearest = d;
                    best = &candidate;
                }
            }
            if (best == nullptr) {
                fixable = false;
                break;
            }
            sx += best->first.x - p.x;
            sy += best->first.y - p.y;
            moved = std::max(moved, nearest);
            fixed.points[at] = best->first;
            fixed.anchors[at] = best->second;
        }
        if (fixable) {
            const double n = static_cast<double>(lost.points.size());
            fixed.place = {a.place.x + sx / n, a.place.y + sy / n};
            fixed.anchored = fixed.points;
            lost.reattached = fixed;
            lost.moved = moved;
        }
        out.push_back(std::move(lost));
    }
    return out;
}

namespace {

// Points met before, found by the square they lie in: a large assembly's view has tens of thousands.
class PointsMet {
public:
    // Whether one was there already (within 1e-6 mm, of the same radius); if not, it is from now on.
    bool met(const core::Point2& p, double radius = 0.0) {
        const long long x = std::llround(p.x / kCell), y = std::llround(p.y / kCell);
        for (long long i = x - 1; i <= x + 1; ++i) {
            for (long long k = y - 1; k <= y + 1; ++k) {
                const auto range = m_cells.equal_range(key(i, k));
                for (auto each = range.first; each != range.second; ++each) {
                    const auto& [q, r] = each->second;
                    if (std::abs(r - radius) < 1e-6 && std::hypot(p.x - q.x, p.y - q.y) < 1e-6) return true;
                }
            }
        }
        m_cells.emplace(key(x, y), std::pair{p, radius});
        return false;
    }

private:
    static constexpr double kCell = 1e-3;
    static std::uint64_t key(long long x, long long y) {
        return static_cast<std::uint64_t>(x) * 0x9E3779B97F4A7C15ull ^ static_cast<std::uint64_t>(y);
    }
    std::unordered_multimap<std::uint64_t, std::pair<core::Point2, double>> m_cells;
};

}  // namespace

ViewGeometry viewGeometry(const ProjectedView& seen, bool hidden) {
    ViewGeometry geometry;
    PointsMet corners, middles;
    for (const ProjectedEdge& edge : seen.edges) {
        const bool isHidden = edge.kind == ProjectedEdge::Kind::Hidden || edge.kind == ProjectedEdge::Kind::HiddenSmooth;
        if ((isHidden && !hidden) || edge.kind == ProjectedEdge::Kind::HiddenSmooth) {
            continue;
        }
        if (edge.round) {
            ViewGeometry::Circle circle;
            circle.centre = {edge.centre[0], edge.centre[1]};
            circle.radius = edge.radius;
            circle.whole = edge.to - edge.from > 2.0 * kPi - 1e-6;
            circle.hidden = isHidden;
            if (!middles.met(circle.centre, circle.radius)) {
                geometry.circles.push_back(circle);
            }
            if (!circle.whole && !edge.points.empty()) {
                for (const auto& end : {edge.points.front(), edge.points.back()}) {
                    if (!corners.met({end[0], end[1]})) {
                        geometry.vertices.push_back({end[0], end[1]});
                    }
                }
            }
            continue;
        }
        if (edge.points.size() < 2) {
            continue;
        }
        const core::Point2 a{edge.points.front()[0], edge.points.front()[1]};
        const core::Point2 b{edge.points.back()[0], edge.points.back()[1]};
        if (edge.points.size() == 2) {
            geometry.lines.push_back({a, b});
        }
        for (const core::Point2& p : {a, b}) {
            if (!corners.met(p)) {
                geometry.vertices.push_back(p);
            }
        }
    }
    return geometry;
}

std::vector<core::Annotation> autoOrdinates(const ProjectedView& seen, const ViewFrame& frame, core::ViewId view,
                                            const std::vector<core::Annotation>& existing, bool corners) {
    std::vector<core::Annotation> made;
    if (std::any_of(existing.begin(), existing.end(), [view](const core::Annotation& a) {
            return a.view == view && core::isOrdinate(a.kind);
        })) {
        return made;
    }
    std::array<double, 2> low{1e18, 1e18}, high{-1e18, -1e18};
    std::vector<std::array<double, 3>> circles;  // x, y, r of whole circles seen
    for (const ProjectedEdge& edge : seen.edges) {
        if (edge.kind != ProjectedEdge::Kind::Visible && edge.kind != ProjectedEdge::Kind::Smooth) {
            continue;
        }
        for (const auto& p : edge.points) {
            low = {std::min(low[0], p[0]), std::min(low[1], p[1])};
            high = {std::max(high[0], p[0]), std::max(high[1], p[1])};
        }
        if (edge.round) {
            low = {std::min(low[0], edge.centre[0] - (edge.to - edge.from > 2.0 * kPi - 1e-3 ? edge.radius : 0.0)),
                   std::min(low[1], edge.centre[1] - (edge.to - edge.from > 2.0 * kPi - 1e-3 ? edge.radius : 0.0))};
            high = {std::max(high[0], edge.centre[0] + (edge.to - edge.from > 2.0 * kPi - 1e-3 ? edge.radius : 0.0)),
                    std::max(high[1], edge.centre[1] + (edge.to - edge.from > 2.0 * kPi - 1e-3 ? edge.radius : 0.0))};
            if (edge.to - edge.from > 2.0 * kPi - 1e-3) {
                circles.push_back({edge.centre[0], edge.centre[1], edge.radius});
            }
        }
    }
    if (high[0] - low[0] < 1e-6 || high[1] - low[1] < 1e-6) {
        return made;
    }
    const double near = std::max(high[0] - low[0], high[1] - low[1]) * 1e-4;
    // The holes: whole circles not reaching the outline (the outline of a round part is none).
    std::vector<core::Point2> holes;
    std::optional<core::Point2> round;  // a round part's middle: the origin then
    for (const auto& c : circles) {
        const bool outline = c[0] - c[2] <= low[0] + near && c[0] + c[2] >= high[0] - near;
        if (outline && c[1] - c[2] <= low[1] + near && c[1] + c[2] >= high[1] - near) {
            round = core::Point2{c[0], c[1]};
        }
        const bool known = std::any_of(holes.begin(), holes.end(), [&](const core::Point2& h) {
            return std::hypot(h.x - c[0], h.y - c[1]) < near * 10.0;
        });
        if (!outline && !known) {
            holes.push_back({c[0], c[1]});
        }
    }
    if (corners) {
        for (const ProjectedEdge& edge : seen.edges) {
            if (edge.kind != ProjectedEdge::Kind::Visible || edge.round || edge.points.size() < 2) continue;
            for (const auto& p : {edge.points.front(), edge.points.back()}) holes.push_back({p[0], p[1]});
        }
    }
    const core::Point2 origin = round ? *round : core::Point2{low[0], low[1]};
    // From a round part's middle every hole is measured either way; its middle itself goes.
    if (round) {
        std::erase_if(holes, [&](const core::Point2& h) { return std::hypot(h.x - round->x, h.y - round->y) < near * 10.0; });
    }
    const double gap = 10.0 / frame.scale;
    for (int axis = 0; axis < 2; ++axis) {
        core::Annotation ordinate;
        ordinate.view = view;
        ordinate.kind = axis == 0 ? core::AnnotationKind::OrdinateHorizontal : core::AnnotationKind::OrdinateVertical;
        std::vector<core::Point2> points = holes;
        std::sort(points.begin(), points.end(), [axis](const core::Point2& a, const core::Point2& b) {
            return axis == 0 ? a.x < b.x : a.y < b.y;
        });
        // A slanting outline may have no corner at its box's: from the first along each way then.
        // At the outline's furthest value: the corner standing there nearest 'wanted', which itself may
        // lie on nothing (a slanted or a shaped end).
        const auto standing = [&](const core::Point2& wanted) {
            core::Point2 best = wanted;
            double nearest = 1e300;
            for (const ProjectedEdge& edge : seen.edges) {
                if (edge.kind != ProjectedEdge::Kind::Visible || edge.points.empty()) continue;
                for (const auto& p : {edge.points.front(), edge.points.back()}) {
                    if (std::abs(p[axis] - (axis == 0 ? wanted.x : wanted.y)) > near * 0.1) continue;
                    const double d = std::abs(p[1 - axis] - (axis == 0 ? wanted.y : wanted.x));
                    if (d < nearest) nearest = d, best = {p[0], p[1]};
                }
            }
            return best;
        };
        ordinate.points = {corners && !points.empty() && !round ? points.front() : round ? origin : standing(origin)};
        const auto valueOf = [axis](const core::Point2& p) { return axis == 0 ? p.x : p.y; };
        const auto taken = [&](double v) {
            return std::any_of(ordinate.points.begin(), ordinate.points.end(),
                               [&](const core::Point2& q) { return std::abs(valueOf(q) - v) <= near * 10.0; });
        };
        for (const core::Point2& p : points) {
            if (!taken(valueOf(p))) {
                ordinate.points.push_back(p);
            }
        }
        if (!round) {
            const core::Point2 far = standing(axis == 0 ? core::Point2{high[0], low[1]} : core::Point2{low[0], high[1]});
            if (!taken(valueOf(far))) {
                ordinate.points.push_back(far);
            }
        }
        ordinate.place = axis == 0 ? core::Point2{(low[0] + high[0]) / 2.0, low[1] - gap}
                                   : core::Point2{low[0] - gap, (low[1] + high[1]) / 2.0};
        if (ordinate.points.size() >= 2) {
            made.push_back(ordinate);
        }
    }
    return made;
}

std::vector<core::Annotation> autoDimensions(const ProjectedView& seen, const ViewFrame& frame, core::ViewId view,
                                             const std::vector<core::Annotation>& existing) {
    std::vector<core::Annotation> made;
    // The points furthest out each way, among everything seen.
    std::array<double, 2> low{1e18, 1e18}, high{-1e18, -1e18};
    core::Point2 left{}, right{}, bottom{}, top{};
    const auto take = [&](double x, double y) {
        if (x < low[0]) { low[0] = x; left = {x, y}; }
        if (x > high[0]) { high[0] = x; right = {x, y}; }
        if (y < low[1]) { low[1] = y; bottom = {x, y}; }
        if (y > high[1]) { high[1] = y; top = {x, y}; }
    };
    for (const ProjectedEdge& edge : seen.edges) {
        if (edge.kind == ProjectedEdge::Kind::Hidden || edge.kind == ProjectedEdge::Kind::HiddenSmooth) {
            continue;
        }
        for (const auto& p : edge.points) {
            take(p[0], p[1]);
        }
        if (edge.round) {
            // The points of a circle where it reaches furthest each way, when its arc gets there.
            for (int k = 0; k < 4; ++k) {
                double a = k * kPi / 2.0;
                while (a < edge.from) a += 2.0 * kPi;
                if (a <= edge.to + 1e-9) {
                    take(edge.centre[0] + edge.radius * std::cos(a), edge.centre[1] + edge.radius * std::sin(a));
                }
            }
        }
    }
    if (high[0] < low[0]) {
        return made;
    }
    const double gap = 10.0 / frame.scale;  // 10 mm on the paper
    if (high[0] - low[0] > 1e-6) {
        core::Annotation width;
        width.view = view;
        width.kind = core::AnnotationKind::Horizontal;
        width.points = {left, right};
        width.place = {(low[0] + high[0]) / 2.0, low[1] - gap};
        made.push_back(width);
    }
    if (high[1] - low[1] > 1e-6) {
        core::Annotation height;
        height.view = view;
        height.kind = core::AnnotationKind::Vertical;
        height.points = {bottom, top};
        height.place = {high[0] + gap, (low[1] + high[1]) / 2.0};
        made.push_back(height);
    }
    // Holes: whole circles seen, alike ones together.
    const ViewGeometry geometry = viewGeometry(seen, false);
    std::vector<std::pair<ViewGeometry::Circle, int>> kinds;
    for (const ViewGeometry::Circle& circle : geometry.circles) {
        if (!circle.whole) {
            continue;
        }
        // Not the outline of a round part: a circle as wide as the view is its outside.
        if (circle.radius * 2.0 >= 0.99 * std::min(high[0] - low[0], high[1] - low[1])) {
            continue;
        }
        bool counted = false;
        for (auto& [kind, count] : kinds) {
            if (std::abs(kind.radius - circle.radius) < 1e-6) {
                ++count;
                counted = true;
                break;
            }
        }
        if (!counted) {
            kinds.push_back({circle, 1});
        }
    }
    for (const auto& [circle, count] : kinds) {
        core::Annotation diameter;
        diameter.view = view;
        diameter.kind = core::AnnotationKind::Diameter;
        diameter.centre = circle.centre;
        diameter.radius = circle.radius;
        const double out = circle.radius + 8.0 / frame.scale;
        diameter.place = {circle.centre.x + out * 0.7071, circle.centre.y + out * 0.7071};
        if (count > 1) {
            diameter.prefix = std::to_string(count) + "\xC3\x97 ";
        }
        made.push_back(diameter);
    }
    std::erase_if(made, [&](const core::Annotation& candidate) {
        const auto value = core::measuredValue(candidate);
        return std::any_of(existing.begin(), existing.end(), [&](const core::Annotation& other) {
            const auto there = core::measuredValue(other);
            const bool sameKind = other.kind == candidate.kind ||
                                  (candidate.kind == core::AnnotationKind::Diameter && other.kind == core::AnnotationKind::Radius);
            return other.view == view && sameKind && value && there &&
                   std::abs((other.kind == core::AnnotationKind::Radius ? 2.0 : 1.0) * *there - *value) < 1e-6;
        });
    });
    return made;
}

namespace {

std::string pointKey(const core::Vec3d& p) {
    std::ostringstream key;
    key.precision(9);
    key << p[0] << ',' << p[1] << ',' << p[2];
    return key.str();
}

void grow(std::array<double, 4>& box, double x, double y) {
    box = {std::min(box[0], x), std::min(box[1], y), std::max(box[2], x), std::max(box[3], y)};
}

// The parts of a polyline inside a circle.
std::vector<std::vector<std::array<double, 2>>> clipToCircle(const std::vector<std::array<double, 2>>& points,
                                                             const core::Point2& c, double r) {
    std::vector<std::vector<std::array<double, 2>>> pieces;
    std::vector<std::array<double, 2>> current;
    const auto inside = [&](const std::array<double, 2>& p) { return std::hypot(p[0] - c.x, p[1] - c.y) <= r; };
    for (std::size_t i = 0; i + 1 < points.size(); ++i) {
        const auto a = points[i], b = points[i + 1];
        // Where the segment a + t (b - a) meets the circle.
        const double dx = b[0] - a[0], dy = b[1] - a[1];
        const double fx = a[0] - c.x, fy = a[1] - c.y;
        const double qa = dx * dx + dy * dy, qb = 2.0 * (fx * dx + fy * dy), qc = fx * fx + fy * fy - r * r;
        double t0 = 0.0, t1 = 1.0;
        if (qa < 1e-18) {
            continue;
        }
        const double disc = qb * qb - 4.0 * qa * qc;
        if (disc <= 0.0) {
            if (!current.empty()) {
                pieces.push_back(std::move(current));
                current.clear();
            }
            continue;
        }
        const double root = std::sqrt(disc);
        t0 = std::max(0.0, (-qb - root) / (2.0 * qa));
        t1 = std::min(1.0, (-qb + root) / (2.0 * qa));
        if (t1 <= t0) {
            if (!current.empty()) {
                pieces.push_back(std::move(current));
                current.clear();
            }
            continue;
        }
        const std::array<double, 2> p{a[0] + t0 * dx, a[1] + t0 * dy}, q{a[0] + t1 * dx, a[1] + t1 * dy};
        if (current.empty() || t0 > 1e-12) {
            if (!current.empty()) {
                pieces.push_back(std::move(current));
                current.clear();
            }
            current.push_back(p);
        }
        current.push_back(q);
        if (t1 < 1.0 - 1e-12) {
            pieces.push_back(std::move(current));
            current.clear();
        }
        (void)inside;
    }
    if (current.size() >= 2) {
        pieces.push_back(std::move(current));
    }
    std::erase_if(pieces, [](const auto& piece) { return piece.size() < 2; });
    return pieces;
}

ProjectedEdge roundEdge(const core::Point2& centre, double radius, double from, double to) {
    ProjectedEdge edge;
    edge.kind = ProjectedEdge::Kind::Visible;
    edge.round = true;
    edge.centre = {centre.x, centre.y};
    edge.radius = radius;
    edge.from = from;
    edge.to = to;
    const int steps = std::max(8, static_cast<int>(std::ceil((to - from) / 0.05)));
    for (int i = 0; i <= steps; ++i) {
        const double a = from + (to - from) * i / steps;
        edge.points.push_back({centre.x + radius * std::cos(a), centre.y + radius * std::sin(a)});
    }
    return edge;
}

}  // namespace

std::string DrawingBuilder::sectionKey(const std::string& source, const core::ViewOrientation& orientation,
                                      const core::ViewOrientation& parent, const std::vector<core::Vec3d>& path,
                                      bool aligned) const {
    std::string key = keyOf(source, orientation) + "|" + pointKey(parent.eye) + (aligned ? "|aligned" : "");
    for (const auto& p : path) {
        key += "|" + pointKey(p);
    }
    return key;
}

DrawingBuilder::Cut DrawingBuilder::computeSection(const Model& found, const core::ViewOrientation& orientation,
                                                   const core::ViewOrientation& parent, const std::vector<core::Vec3d>& path,
                                                   bool aligned) const {
    Cut made;
    const double extent = std::max(m_kernel.extent(found.shape), 1.0);
    const double tolerance = std::clamp(extent * 2e-4, 0.002, 0.05);
    const auto sectionOfShape = [&](const Shape& shape) {
        return aligned && path.size() == 3
                   ? m_kernel.sectionCutAligned(shape, path[0], path[1], path[2], parent.eye, orientation.eye,
                                                orientation.right, tolerance)
                   : m_kernel.sectionCutPath(shape, path, parent.eye, orientation.eye, orientation.right, tolerance);
    };
    // An assembly's screws, pins and shafts stay whole (ISO 128-50): those not wholly cut away.
    const bool apart = !found.whole.empty();
    const Shape cutting = apart ? found.cutShape : found.shape;
    const auto cut = cutting.isNull() ? std::optional<Kernel::SectionCut>{} : sectionOfShape(cutting);
    std::vector<Shape> shown;
    if (cut) {
        made.faces = cut->faces;
        if (!cut->rest.isNull()) {
            shown.push_back(cut->rest);
        }
    }
    for (const Shape& part : found.whole) {
        const auto left = sectionOfShape(part);
        if (left && !left->rest.isNull() && m_kernel.volume(left->rest) > 1e-9) {
            shown.push_back(part);
        }
    }
    if (!shown.empty()) {
        const Shape rest = shown.size() == 1 ? shown.front() : m_kernel.compound(shown);
        made.view = m_kernel.projectEdges(rest, orientation.eye, orientation.right, true, true, tolerance);
    }
    // Where an aligned section split the body: those edges are not drawn.
    if (cut && !cut->seams.empty()) {
        const double near = std::max(tolerance * 5.0, 1e-3);
        const auto onSeam = [&](const std::array<double, 2>& p) {
            for (const auto& seam : cut->seams) {
                for (std::size_t i = 0; i + 1 < seam.size(); ++i) {
                    const double ex = seam[i + 1][0] - seam[i][0], ey = seam[i + 1][1] - seam[i][1];
                    const double ll = ex * ex + ey * ey;
                    const double t = ll < 1e-18 ? 0.0
                                                : std::clamp(((p[0] - seam[i][0]) * ex + (p[1] - seam[i][1]) * ey) / ll, 0.0, 1.0);
                    if (std::hypot(p[0] - seam[i][0] - t * ex, p[1] - seam[i][1] - t * ey) < near) {
                        return true;
                    }
                }
            }
            return false;
        };
        std::erase_if(made.view.edges, [&](const ProjectedEdge& edge) {
            return !edge.points.empty() && std::all_of(edge.points.begin(), edge.points.end(), onSeam);
        });
    }
    // Where the line steps (square to the cut, so seen edge on as an upright line in the
    // section) nothing is drawn (ISO 128-40): the edges standing there are left out.
    const auto dot = [](const core::Vec3d& a, const core::Vec3d& b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; };
    core::Vec3d first{path[1][0] - path[0][0], path[1][1] - path[0][1], path[1][2] - path[0][2]};
    for (std::size_t i = 0; i + 1 < path.size(); ++i) {
        const core::Vec3d along{path[i + 1][0] - path[i][0], path[i + 1][1] - path[i][1], path[i + 1][2] - path[i][2]};
        const double length = std::sqrt(dot(along, along));
        const double square = std::abs(dot(along, first)) / std::max(1e-12, length * std::sqrt(dot(first, first)));
        if (length < 1e-9 || square > 1.0 - 1e-6) {
            continue;
        }
        made.steps.push_back(dot(path[i], orientation.right));
    }
    if (!made.steps.empty()) {
        const double near = std::max(tolerance * 5.0, 1e-3);
        std::erase_if(made.view.edges, [&](const ProjectedEdge& edge) {
            for (const double x : made.steps) {
                bool all = !edge.points.empty();
                for (const auto& p : edge.points) {
                    all = all && std::abs(p[0] - x) < near;
                }
                if (all) {
                    return true;
                }
            }
            return false;
        });
    }
    // The cut faces' outlines alone, for a removed section.
    bool none = true;
    for (const auto& face : made.faces) {
        for (const auto& loop : face) {
            for (std::size_t i = 0; i < loop.size(); ++i) {
                const auto& p = loop[i];
                const auto& q = loop[(i + 1) % loop.size()];
                if (std::hypot(q[0] - p[0], q[1] - p[1]) < 1e-9) {
                    continue;
                }
                ProjectedEdge edge;
                edge.points = {p, q};
                made.profile.edges.push_back(std::move(edge));
                if (none) {
                    made.profile.box = {p[0], p[1], p[0], p[1]};
                    none = false;
                }
                made.profile.box = {std::min(made.profile.box[0], p[0]), std::min(made.profile.box[1], p[1]),
                                    std::max(made.profile.box[2], p[0]), std::max(made.profile.box[3], p[1])};
            }
        }
    }
    return made;
}

const DrawingBuilder::Cut* DrawingBuilder::sectionOf(const std::string& source, const core::ViewOrientation& orientation,
                                                     const core::ViewOrientation& parent, const std::vector<core::Vec3d>& path,
                                                     bool aligned) {
    const Model& found = model(source);
    if (found.shape.isNull() || path.size() < 2) {
        return nullptr;
    }
    const std::string key = sectionKey(source, orientation, parent, path, aligned);
    auto at = m_cuts.find(key);
    if (at == m_cuts.end()) {
        // Kept on disk from an earlier run while the model is as it was.
        const std::string file = cacheFile(found, "cut|" + key, 0.0);
        if (const auto bytes = readBytes(file)) {
            if (auto kept = cutFrom<Cut>(*bytes)) {
                ++m_fromCache;
                return &m_cuts.emplace(key, std::move(*kept)).first->second;
            }
        }
        Cut made = computeSection(found, orientation, parent, path, aligned);
        writeBytes(file, cutBytes(made));
        at = m_cuts.emplace(key, std::move(made)).first;
    }
    return &at->second;
}

const DrawingBuilder::Cut* DrawingBuilder::brokenOutOf(const std::string& source, const core::ViewOrientation& orientation,
                                                        const std::vector<core::BrokenOut>& cuts) {
    const Model& found = model(source);
    if (found.shape.isNull() || cuts.empty()) {
        return nullptr;
    }
    std::string key = keyOf(source, orientation) + "|broken";
    for (const core::BrokenOut& cut : cuts) {
        key += "|" + std::to_string(cut.depth);
        for (const core::Point2& p : cut.outline) {
            key += ":" + std::to_string(p.x) + "," + std::to_string(p.y);
        }
    }
    auto at = m_cuts.find(key);
    if (at == m_cuts.end()) {
        const std::string file = cacheFile(found, "cut|" + key, 0.0);
        if (const auto bytes = readBytes(file)) {
            if (auto kept = cutFrom<Cut>(*bytes)) {
                ++m_fromCache;
                return &m_cuts.emplace(key, std::move(*kept)).first->second;
            }
        }
        Cut made;
        const double extent = std::max(m_kernel.extent(found.shape), 1.0);
        const double tolerance = std::clamp(extent * 2e-4, 0.002, 0.05);
        // Screws and pins of an assembly stay whole, as in sections.
        const bool apart = !found.whole.empty();
        Shape rest = apart ? found.cutShape : found.shape;
        for (const core::BrokenOut& cut : cuts) {
            std::vector<std::array<double, 2>> outline;
            for (const core::Point2& p : cut.outline) {
                outline.push_back({p.x, p.y});
            }
            if (rest.isNull() || outline.size() < 3) {
                made.levels.push_back(std::nan(""));
                continue;
            }
            const auto done = m_kernel.brokenOutCut(rest, outline, cut.depth, orientation.eye, orientation.right, tolerance);
            made.levels.push_back(done ? done->level : std::nan(""));
            if (!done) {
                continue;
            }
            for (std::size_t k = 0; k < done->faces.size(); ++k) {
                if (made.faces.size() <= k) {
                    made.faces.resize(k + 1);
                }
                for (const auto& loop : done->faces[k]) {
                    made.faces[k].push_back(loop);
                }
            }
            rest = done->rest;
        }
        std::vector<Shape> shown;
        if (!rest.isNull()) {
            shown.push_back(rest);
        }
        for (const Shape& part : found.whole) {
            shown.push_back(part);
        }
        if (!shown.empty()) {
            made.view = m_kernel.projectEdges(shown.size() == 1 ? shown.front() : m_kernel.compound(shown), orientation.eye,
                                              orientation.right, true, true, tolerance);
        }
        // The walls of the cut-out, seen edge on along its outline, are its boundary: thin.
        const double near = std::max(tolerance * 5.0, 1e-3);
        const auto onOutline = [&](const std::array<double, 2>& p) {
            for (const core::BrokenOut& cut : cuts) {
                const auto& o = cut.outline;
                for (std::size_t i = 0; i < o.size(); ++i) {
                    const core::Point2& a = o[i];
                    const core::Point2& b = o[(i + 1) % o.size()];
                    const double ex = b.x - a.x, ey = b.y - a.y, ll = ex * ex + ey * ey;
                    const double t = ll < 1e-18 ? 0.0 : std::clamp(((p[0] - a.x) * ex + (p[1] - a.y) * ey) / ll, 0.0, 1.0);
                    if (std::hypot(p[0] - a.x - t * ex, p[1] - a.y - t * ey) < near) {
                        return true;
                    }
                }
            }
            return false;
        };
        for (ProjectedEdge& edge : made.view.edges) {
            if (!edge.points.empty() && std::all_of(edge.points.begin(), edge.points.end(), onOutline)) {
                edge.thin = true;
            }
        }
        // Hidden edges of what was cut away are gone; the boundary's hidden ones are not drawn.
        std::erase_if(made.view.edges, [](const ProjectedEdge& edge) {
            return edge.thin && edge.kind != ProjectedEdge::Kind::Visible;
        });
        writeBytes(file, cutBytes(made));
        at = m_cuts.emplace(key, std::move(made)).first;
    }
    return &at->second;
}

const DrawingBuilder::Flat* DrawingBuilder::flatOf(const std::string& source) {
    const Model& found = model(source);
    if (!found.part) {
        return nullptr;
    }
    auto at = m_flats.find(source);
    if (at == m_flats.end()) {
        Flat made;
        if (const auto sheet = flatSheetOf(m_kernel, *found.part)) {
            made.drawing = sheet->drawing;
            std::array<double, 4> box{1e300, 1e300, -1e300, -1e300};
            for (const core::Loop& loop : made.drawing.outlines) {
                if (loop.isCircle) {
                    made.view.edges.push_back(roundEdge(loop.center, loop.radius, 0.0, 2.0 * kPi));
                } else {
                    const std::size_t n = loop.points.size();
                    for (std::size_t i = 0; i < n; ++i) {
                        const core::Point2& a = loop.points[i];
                        const core::Point2& b = loop.points[(i + 1) % n];
                        if (i < loop.edges.size() && loop.edges[i].isArc) {
                            const core::LoopEdge& edge = loop.edges[i];
                            const double r = std::hypot(a.x - edge.center.x, a.y - edge.center.y);
                            double from = std::atan2(a.y - edge.center.y, a.x - edge.center.x);
                            double to = std::atan2(b.y - edge.center.y, b.x - edge.center.x);
                            if (!edge.counterClockwise) {
                                std::swap(from, to);
                            }
                            while (to <= from) to += 2.0 * kPi;
                            made.view.edges.push_back(roundEdge(edge.center, r, from, to));
                        } else {
                            ProjectedEdge line;
                            line.kind = ProjectedEdge::Kind::Visible;
                            line.points = {{a.x, a.y}, {b.x, b.y}};
                            made.view.edges.push_back(line);
                        }
                    }
                }
                for (const core::Point2& p : core::outline(loop, 0.1)) {
                    grow(box, p.x, p.y);
                }
            }
            for (const auto& cut : made.drawing.rips) {
                ProjectedEdge line;
                line.kind = ProjectedEdge::Kind::Visible;
                line.points = {{cut[0].x, cut[0].y}, {cut[1].x, cut[1].y}};
                made.view.edges.push_back(line);
            }
            made.view.box = box;
        }
        at = m_flats.emplace(source, std::move(made)).first;
    }
    return at->second.view.edges.empty() ? nullptr : &at->second;
}

const ProjectedView* DrawingBuilder::detailOf(const std::string& source, const core::ViewOrientation& orientation,
                                              const core::Point2& centre, double radius) {
    const ProjectedView* whole = projection(source, orientation);
    if (whole == nullptr || !(radius > 0.0)) {
        return nullptr;
    }
    std::ostringstream key;
    key.precision(9);
    key << keyOf(source, orientation) << "|detail|" << centre.x << ',' << centre.y << ',' << radius;
    auto at = m_details.find(key.str());
    if (at == m_details.end()) {
        ProjectedView made, near;
        if (whole->smallLeftOut) {
            // Enlarged they are seen: what stands there is worked out by itself, with them.
            const Model& found = model(source);
            const core::Vec3d &eye = orientation.eye, &right = orientation.right;
            const core::Vec3d up{eye[1] * right[2] - eye[2] * right[1], eye[2] * right[0] - eye[0] * right[2], eye[0] * right[1] - eye[1] * right[0]};
            std::vector<Shape> there;
            for (const auto& [id, shape] : found.components) {
                const auto box = m_kernel.boundingBox(shape);
                if (!box) continue;
                std::array<double, 4> flat{1e300, 1e300, -1e300, -1e300};
                for (int corner = 0; corner < 8; ++corner) {
                    const std::array<double, 3> p{(*box)[corner & 1 ? 3 : 0], (*box)[corner & 2 ? 4 : 1], (*box)[corner & 4 ? 5 : 2]};
                    const double x = p[0] * right[0] + p[1] * right[1] + p[2] * right[2], y = p[0] * up[0] + p[1] * up[1] + p[2] * up[2];
                    flat = {std::min(flat[0], x), std::min(flat[1], y), std::max(flat[2], x), std::max(flat[3], y)};
                }
                if (flat[0] < centre.x + radius && flat[2] > centre.x - radius && flat[1] < centre.y + radius && flat[3] > centre.y - radius) there.push_back(shape);
            }
            if (!there.empty()) {
                near = m_kernel.projectEdges(m_kernel.compound(there), eye, right, true, true, std::clamp(radius * 4e-4, 0.002, 0.05));
                if (!near.edges.empty()) whole = &near;
            }
        }
        for (const ProjectedEdge& edge : whole->edges) {
            // A circle or an arc wholly inside stays one.
            bool inside = !edge.points.empty();
            for (const auto& p : edge.points) {
                inside = inside && std::hypot(p[0] - centre.x, p[1] - centre.y) <= radius;
            }
            if (inside) {
                made.edges.push_back(edge);
                continue;
            }
            for (auto& piece : clipToCircle(edge.points, centre, radius)) {
                ProjectedEdge cut;
                cut.kind = edge.kind;
                cut.points = std::move(piece);
                made.edges.push_back(std::move(cut));
            }
        }
        made.box = {centre.x - radius, centre.y - radius, centre.x + radius, centre.y + radius};
        at = m_details.emplace(key.str(), std::move(made)).first;
    }
    return &at->second;
}

const ProjectedView* DrawingBuilder::seenOf(const core::Drawing& drawing, const core::DrawingView& view) {
    const std::string source = drawing.modelKey(view);
    switch (view.kind) {
        case core::ViewKind::Flat: {
            const Flat* flat = flatOf(source);
            return flat != nullptr ? &flat->view : nullptr;
        }
        case core::ViewKind::Section: {
            const core::DrawingView* parent = drawing.findView(view.parent);
            if (parent == nullptr) {
                return nullptr;
            }
            const core::ViewOrientation above = drawing.viewOrientation(*parent);
            const Cut* cut = sectionOf(source, drawing.viewOrientation(view), above, core::sectionPath3d(above, view), view.aligned);
            if (cut != nullptr && view.profileOnly) {
                return cut->profile.edges.empty() ? nullptr : &cut->profile;
            }
            return cut != nullptr && !cut->view.edges.empty() ? &cut->view : nullptr;
        }
        case core::ViewKind::Detail:
            return detailOf(source, drawing.viewOrientation(view), view.detailCentre, view.detailRadius);
        case core::ViewKind::Model:
        case core::ViewKind::Auxiliary:
            if (!view.brokenOuts.empty()) {
                const Cut* cut = brokenOutOf(source, drawing.viewOrientation(view), view.brokenOuts);
                if (cut != nullptr && !cut->view.edges.empty()) {
                    return &cut->view;
                }
            }
            break;
    }
    return projection(source, drawing.viewOrientation(view));
}

}  // namespace ctrl3d::geom
