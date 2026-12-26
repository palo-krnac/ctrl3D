#include "ctrl3d/geom/IfcExport.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <functional>
#include <map>
#include <optional>
#include <unordered_map>

#include "ctrl3d/core/BuildingKind.h"
#include "ctrl3d/core/Material.h"
#include "ctrl3d/core/NcFile.h"
#include "ctrl3d/core/Toolbox.h"
#include "ctrl3d/core/TubeJoint.h"
#include "ctrl3d/geom/Model.h"

namespace ctrl3d::geom {

namespace {

using core::BuildingKind;
using core::Transform;
using Vec = std::array<double, 3>;

// --- The file: ISO 10303-21 --------------------------------------------------------------------------

std::string number(double value) {
    if (!std::isfinite(value) || std::fabs(value) < 1e-9) value = 0.0;
    char text[40];
    std::snprintf(text, sizeof text, "%.6f", value);
    std::string out = text;
    while (out.back() == '0') out.pop_back();       // "12." is how a real ends
    return out == "-0." ? "0." : out;
}
// A text with everything beyond ASCII as \X2\....\X0\.
std::string ifcText(const std::string& utf8) {
    std::string out = "'";
    bool wide = false;
    const auto narrow = [&] { if (wide) out += "\\X0\\", wide = false; };
    for (std::size_t i = 0; i < utf8.size();) {
        const unsigned char c = static_cast<unsigned char>(utf8[i]);
        std::uint32_t code = c;
        std::size_t more = c < 0x80 ? 0 : c < 0xE0 ? 1 : c < 0xF0 ? 2 : 3;
        if (more > 0) code = c & (0x3F >> more);
        for (std::size_t k = 1; k <= more && i + k < utf8.size(); ++k) code = (code << 6) | (static_cast<unsigned char>(utf8[i + k]) & 0x3F);
        i += more + 1;
        if (code < 0x80) {
            narrow();
            if (code == '\'') out += "''";
            else if (code == '\\') out += "\\\\";
            else out += code < 0x20 ? ' ' : static_cast<char>(code);
            continue;
        }
        if (!wide) out += "\\X2\\", wide = true;
        char hex[12];
        if (code > 0xFFFF) {
            code -= 0x10000;
            std::snprintf(hex, sizeof hex, "%04X%04X", 0xD800 + (code >> 10), 0xDC00 + (code & 0x3FF));
        } else {
            std::snprintf(hex, sizeof hex, "%04X", code);
        }
        out += hex;
    }
    narrow();
    return out + "'";
}
// 128 bits of a text as IFC writes them: 22 of its 64 signs. The same thing keeps its number in the next file.
std::string globalId(const std::string& of) {
    std::uint64_t a = 14695981039346656037ull, b = 1099511628211ull * 31;
    for (const char c : of) {
        a = (a ^ static_cast<unsigned char>(c)) * 1099511628211ull;
        b = (b + static_cast<unsigned char>(c)) * 0x9E3779B97F4A7C15ull, b ^= b >> 29;
    }
    a ^= a >> 32, a *= 0xD6E8FEB86659FD93ull, a ^= a >> 32;
    static const char* const signs = "0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz_$";
    std::string out(22, '0');
    for (int i = 21; i >= 0; --i) {
        out[static_cast<std::size_t>(i)] = signs[b & 63];
        b = (b >> 6) | (a << 58), a >>= 6;
    }
    return out;
}

using Id = std::size_t;
std::string ref(Id id) { return id == 0 ? "$" : "#" + std::to_string(id); }
std::string refs(const std::vector<Id>& all) {
    std::string out = "(";
    for (const Id id : all) out += (out.size() > 1 ? "," : "") + ref(id);
    return out + ")";
}

class Writer {
public:
    explicit Writer(std::ostream& out) : m_out(out) {}
    Id add(const std::string& line) {
        m_out << '#' << ++m_last << '=' << line << ";\n";
        return m_last;
    }
    // One that may be there already.
    Id once(const std::string& line) {
        const auto [at, fresh] = m_known.try_emplace(line, 0);
        if (fresh) at->second = add(line);
        return at->second;
    }
    Id point(const Vec& p) { return once("IFCCARTESIANPOINT((" + number(p[0]) + "," + number(p[1]) + "," + number(p[2]) + "))"); }
    Id direction(const Vec& d) { return once("IFCDIRECTION((" + number(d[0]) + "," + number(d[1]) + "," + number(d[2]) + "))"); }
    Id axes(const Transform& t) {
        const auto& m = t.m;
        return once("IFCAXIS2PLACEMENT3D(" + ref(point({m[3], m[7], m[11]})) + "," + ref(direction({m[2], m[6], m[10]})) + "," + ref(direction({m[0], m[4], m[8]})) + ")");
    }

private:
    std::ostream& m_out;
    Id m_last = 0;
    std::unordered_map<std::string, Id> m_known;
};

// --- What each kind is called ------------------------------------------------------------------------
struct IfcClass {
    const char *entity, *type;           // "BEAM"; its predefined type
    bool typed = true;                   // has a type of its own that is written
};
IfcClass classOf(BuildingKind kind, bool bar) {
    using K = BuildingKind;
    switch (kind) {
        case K::Column: return {"COLUMN", "COLUMN"};
        case K::Beam: return {"BEAM", "BEAM"};
        case K::Joist: return {"BEAM", "JOIST"};
        case K::Rafter: return {"MEMBER", "RAFTER"};
        case K::Purlin: return {"MEMBER", "PURLIN"};
        case K::Brace: return {"MEMBER", "BRACE"};
        case K::Post: return {"MEMBER", "POST"};
        case K::Stringer: return {"MEMBER", "STRINGER"};
        case K::Stud: return {"MEMBER", "STUD"};
        case K::Member: return {"MEMBER", "MEMBER"};
        case K::Plate: case K::Gusset: case K::BasePlate: case K::Tread: return {"PLATE", "SHEET"};
        case K::Bolt: return {"MECHANICALFASTENER", "BOLT"};
        case K::Nut: case K::Washer: case K::Rod: return {"MECHANICALFASTENER", "USERDEFINED"};
        case K::Anchor: return {"MECHANICALFASTENER", "ANCHORBOLT"};
        case K::Bracket: return {"DISCRETEACCESSORY", "BRACKET"};
        case K::Accessory: return {"DISCRETEACCESSORY", "USERDEFINED"};
        case K::Footing: return {"FOOTING", "PAD_FOOTING"};
        case K::StripFooting: return {"FOOTING", "STRIP_FOOTING"};
        case K::Slab: return {"SLAB", "BASESLAB"};
        case K::Grout: return {"BUILDINGELEMENTPROXY", "USERDEFINED"};
        case K::Roofing: return {"COVERING", "ROOFING"};
        case K::Cladding: return {"COVERING", "CLADDING"};
        case K::Flashing: return {"COVERING", "USERDEFINED"};
        case K::Grating: return {"COVERING", "FLOORING"};
        case K::Railing: return {"RAILING", "HANDRAIL"};
        case K::Door: return {"DOOR", "DOOR", false};
        case K::Gate: return {"DOOR", "GATE", false};
        case K::Window: return {"WINDOW", "WINDOW", false};
        case K::RoofWindow: return {"WINDOW", "SKYLIGHT", false};
        case K::Gutter: return {"PIPESEGMENT", "GUTTER"};
        case K::Downpipe: return {"PIPESEGMENT", "RIGIDSEGMENT"};
        case K::Unknown: break;
    }
    return bar ? IfcClass{"MEMBER", "MEMBER"} : IfcClass{"BUILDINGELEMENTPROXY", "NOTDEFINED"};
}
bool isFastener(BuildingKind kind) { return kind == BuildingKind::Bolt || kind == BuildingKind::Nut || kind == BuildingKind::Washer; }
bool carries(BuildingKind kind) { return kind != BuildingKind::Unknown && kind <= BuildingKind::BasePlate; }
// The words for a type that the standard has none for.
const char* saidOf(BuildingKind kind) {
    switch (kind) {
        case BuildingKind::Nut: return "NUT";
        case BuildingKind::Washer: return "WASHER";
        case BuildingKind::Rod: return "THREADED ROD";
        case BuildingKind::Grout: return "GROUT";
        case BuildingKind::Flashing: return "FLASHING";
        default: return "ACCESSORY";
    }
}

// --- A bar's profile -----------------------------------------------------------------------------------
struct Bar {
    core::ToolboxKind kind{};
    std::string size;
    const core::Sketch* sketch = nullptr;
    Transform stands;                    // its own axes in the part's: Z along it, Y its height, from its start
    double length = 0.0;
    double x = 0.0, y = 0.0;             // of the section's middle in the sketch
};

std::array<double, 4> extentOf(const core::Sketch& s) {
    std::array<double, 4> box = {1e18, 1e18, -1e18, -1e18};
    const auto take = [&](double x, double y) { box = {std::min(box[0], x), std::min(box[1], y), std::max(box[2], x), std::max(box[3], y)}; };
    for (const auto& line : s.lines) take(line.a.x, line.a.y), take(line.b.x, line.b.y);
    for (const auto& c : s.circles) take(c.center.x - c.radius, c.center.y - c.radius), take(c.center.x + c.radius, c.center.y + c.radius);
    return box;
}

// The part's first body when that is a profile of the toolbox at least twice as long as it is high.
std::optional<Bar> barOf(const core::Document& part, const Mesh& mesh) {
    for (const core::Feature& each : part.features()) {
        if (each.type != core::FeatureType::Extrude || each.suppressed || !part.isActive(each.id) || each.sketches.empty()) continue;
        const core::Feature* drawn = part.find(each.sketches.front());
        if (drawn == nullptr || !drawn->sketch) return std::nullopt;
        const auto known = core::profileOfSketch(*drawn->sketch);
        if (!known || known->first == core::ToolboxKind::FlatBar) return std::nullopt;
        Bar bar;
        bar.kind = known->first, bar.size = known->second, bar.sketch = &*drawn->sketch;
        const auto box = extentOf(*bar.sketch);
        bar.x = (box[0] + box[2]) / 2.0, bar.y = (box[1] + box[3]) / 2.0;
        const core::SketchFrame f = core::frameOf(*bar.sketch);
        const double depth = each.params.count("depth") ? each.params.at("depth") : 0.0;
        // As far as its own body goes, cut to its ends: only what lies within the section and the drawn length.
        double from = 1e18, to = -1e18;
        const double reach = std::max(box[2] - box[0], box[3] - box[1]) / 2.0 + 1.0;
        for (std::size_t i = 0; i + 2 < mesh.positions.size(); i += 3) {
            const Vec d = {mesh.positions[i] - f.origin[0], mesh.positions[i + 1] - f.origin[1], mesh.positions[i + 2] - f.origin[2]};
            const auto on = [&](const Vec& a) { return d[0] * a[0] + d[1] * a[1] + d[2] * a[2]; };
            const double z = on(f.normal);
            if (std::hypot(on(f.x) - bar.x, on(f.y) - bar.y) > 1.5 * reach || z < std::min(0.0, depth) - 1.0 || (depth > 0.0 && z > depth + 1.0)) continue;
            from = std::min(from, z), to = std::max(to, z);
        }
        bar.length = to - from;
        if (bar.length < 2.0 * reach) return std::nullopt;
        const Vec o = f.point({bar.x, bar.y}, from);
        bar.stands.m = {f.x[0], f.y[0], f.normal[0], o[0], f.x[1], f.y[1], f.normal[1], o[1], f.x[2], f.y[2], f.normal[2], o[2]};
        return bar;
    }
    return std::nullopt;
}

Id profileOf(Writer& w, const Bar& bar) {
    using K = core::ToolboxKind;
    const std::string named = "(.AREA.," + ifcText(core::toolboxDesignation(core::Standard::Iso, bar.kind, bar.size, 0.0)) + ",$";
    const std::string head = "IFC", list = [&] {
        const auto d = core::rolledDimensions(bar.kind, bar.size);
        const auto cold = core::coldDimensions(bar.kind, bar.size);
        const auto t = core::tubeSize(bar.kind, bar.size);
        const auto join = [](std::initializer_list<double> all) {
            std::string out;
            for (const double each : all) out += "," + number(each);
            return out;
        };
        if (t && t->round) return "CIRCLEHOLLOWPROFILEDEF" + named + join({t->h / 2.0, t->t}) + ")";
        if (t) return "RECTANGLEHOLLOWPROFILEDEF" + named + join({t->b, t->h, t->t}) + ",$,$)";
        switch (bar.kind) {
            case K::IBeam: case K::WideBeamA: case K::WideBeamB: case K::IBeamN: return d ? "ISHAPEPROFILEDEF" + named + join({d->b, d->h, d->tw, d->tf, d->r}) + ",$,$)" : std::string();
            case K::Channel: case K::ChannelN: return d ? "USHAPEPROFILEDEF" + named + join({d->h, d->b, d->tw, d->tf, d->r}) + ",$,$)" : std::string();
            case K::EqualAngle: case K::UnequalAngle: return d ? "LSHAPEPROFILEDEF" + named + join({d->h, d->b, d->tw, d->r}) + ",$,$)" : std::string();
            case K::CPurlin: return cold ? "CSHAPEPROFILEDEF" + named + join({cold->h, cold->b, cold->t, cold->c, cold->r}) + ")" : std::string();
            default: return std::string();
        }
    }();
    if (!list.empty()) return w.once(head + list);
    // Any other: its outline, the bends as they are drawn.
    std::vector<core::Point2> all;
    for (const auto& line : bar.sketch->lines) all.push_back(line.a), all.push_back(line.b);
    std::vector<Id> points;
    // The lines come one after the other; an arc between two is cut across, a hair of the section.
    for (const core::Point2& p : all) {
        const Id one = w.once("IFCCARTESIANPOINT((" + number(p.x - bar.x) + "," + number(p.y - bar.y) + "))");
        if (points.empty() || points.back() != one) points.push_back(one);
    }
    if (points.size() < 3) return w.once("IFCPROFILEDEF(.AREA.," + ifcText(core::toolboxDesignation(core::Standard::Iso, bar.kind, bar.size, 0.0)) + ")");
    if (points.front() != points.back()) points.push_back(points.front());
    return w.once("IFCARBITRARYCLOSEDPROFILEDEF(.AREA.," + ifcText(core::toolboxDesignation(core::Standard::Iso, bar.kind, bar.size, 0.0)) + "," + ref(w.add("IFCPOLYLINE(" + refs(points) + ")")) + ")");
}

// Ours has Y up, theirs Z.
const Transform& upright() {
    static const Transform t = [] {
        Transform out;
        out.m = {1, 0, 0, 0, 0, 0, -1, 0, 0, 1, 0, 0};
        return out;
    }();
    return t;
}

std::string fileName(const std::string& path) {
    const std::size_t slash = path.find_last_of("/\\"), from = slash == std::string::npos ? 0 : slash + 1, dot = path.find_last_of('.');
    return path.substr(from, dot == std::string::npos || dot < from ? std::string::npos : dot - from);
}

}  // namespace

bool exportIfc(AssemblyBuilder& builder, const core::Document& document, const DocumentLoader& load, const std::string& path, const IfcOptions& options, IfcSummary& summary, std::string& error) {
    summary = {};
    std::ofstream out(std::filesystem::path(std::u8string(path.begin(), path.end())), std::ios::binary);
    if (!out) return error = "the file could not be written: " + path, false;
    std::string made = options.created;
    if (made.empty()) {
        const std::time_t now = std::time(nullptr);
        char text[32];
        std::strftime(text, sizeof text, "%Y-%m-%dT%H:%M:%S", std::gmtime(&now));
        made = text;
    }
    const std::string name = document.name().empty() ? fileName(path) : document.name();
    out << "ISO-10303-21;\nHEADER;\nFILE_DESCRIPTION(('ViewDefinition [ReferenceView_V1.2]'),'2;1');\nFILE_NAME(" << ifcText(fileName(path) + ".ifc") << "," << ifcText(made)
        << ",(''),(''),'ctrl3CAD','ctrl3CAD','');\nFILE_SCHEMA(('IFC4'));\nENDSEC;\nDATA;\n";
    Writer w(out);
    // --- The project, its units and its places -----------------------------------------------------------
    const Id world = w.axes({});
    const Id context = w.add("IFCGEOMETRICREPRESENTATIONCONTEXT($,'Model',3,1.E-5," + ref(world) + ",$)");
    const Id body = w.add("IFCGEOMETRICREPRESENTATIONSUBCONTEXT('Body','Model',*,*,*,*," + ref(context) + ",$,.MODEL_VIEW.,$)");
    const Id axis = w.add("IFCGEOMETRICREPRESENTATIONSUBCONTEXT('Axis','Model',*,*,*,*," + ref(context) + ",$,.GRAPH_VIEW.,$)");
    const std::vector<Id> units = {w.add("IFCSIUNIT(*,.LENGTHUNIT.,.MILLI.,.METRE.)"), w.add("IFCSIUNIT(*,.AREAUNIT.,$,.SQUARE_METRE.)"), w.add("IFCSIUNIT(*,.VOLUMEUNIT.,$,.CUBIC_METRE.)"), w.add("IFCSIUNIT(*,.MASSUNIT.,.KILO.,.GRAM.)"), w.add("IFCSIUNIT(*,.PLANEANGLEUNIT.,$,.RADIAN.)")};
    const Id assigned = w.add("IFCUNITASSIGNMENT(" + refs(units) + ")");
    const auto guid = [&](const std::string& of) { return "'" + globalId(name + "\n" + of) + "'"; };
    const Id project = w.add("IFCPROJECT(" + guid("project") + ",$," + ifcText(name) + ",$,$,$,$," + refs({context}) + "," + ref(assigned) + ")");
    const Id sitePlace = w.add("IFCLOCALPLACEMENT($," + ref(world) + ")"), housePlace = w.add("IFCLOCALPLACEMENT(" + ref(sitePlace) + "," + ref(world) + ")"), floorPlace = w.add("IFCLOCALPLACEMENT(" + ref(housePlace) + "," + ref(world) + ")");
    const Id site = w.add("IFCSITE(" + guid("site") + ",$,'Site',$,$," + ref(sitePlace) + ",$,$,.ELEMENT.,$,$,$,$,$)");
    const Id house = w.add("IFCBUILDING(" + guid("building") + ",$," + ifcText(name) + ",$,$," + ref(housePlace) + ",$,$,.ELEMENT.,$,$,$)");
    const Id storey = w.add("IFCBUILDINGSTOREY(" + guid("storey") + ",$,'0',$,$," + ref(floorPlace) + ",$,$,.ELEMENT.,0.)");
    w.add("IFCRELAGGREGATES(" + guid("in the project") + ",$,$,$," + ref(project) + "," + refs({site}) + ")");
    w.add("IFCRELAGGREGATES(" + guid("on the site") + ",$,$,$," + ref(site) + "," + refs({house}) + ")");
    w.add("IFCRELAGGREGATES(" + guid("in the building") + ",$,$,$," + ref(house) + "," + refs({storey}) + ")");

    // --- One kind of part: its shape once, its type, what is said of it ------------------------------------
    struct Kind {
        BuildingKind is = BuildingKind::Unknown;
        IfcClass of{};
        std::string name;
        Id map = 0, axisLine = 0, type = 0;
        Transform stands;                // where its own axes stand in the part's
        double length = 0.0, width = 0.0, height = 0.0;
        std::vector<Id> placed;
        Id material = 0;
        double volume = 0.0, kilograms = 0.0;
        bool bar = false;
        std::string grade;
    };
    std::map<std::string, std::optional<Kind>> kinds;
    std::vector<std::string> order;
    std::map<std::uint64_t, Id> looks;
    const auto lookOf = [&](std::uint32_t colour, int opacity) {
        if (colour == 0) colour = 0xFFB4BCC4;
        Id& look = looks[(static_cast<std::uint64_t>(opacity) << 32) | colour];
        if (look == 0) {
            const Id rgb = w.add("IFCCOLOURRGB($," + number(((colour >> 16) & 255) / 255.0) + "," + number(((colour >> 8) & 255) / 255.0) + "," + number((colour & 255) / 255.0) + ")");
            const Id shading = w.add("IFCSURFACESTYLERENDERING(" + ref(rgb) + "," + number(1.0 - std::clamp(opacity, 0, 100) / 100.0) + ",$,$,$,$,$,$,.NOTDEFINED.)");
            look = w.add("IFCSURFACESTYLE($,.BOTH.," + refs({shading}) + ")");
        }
        return look;
    };
    std::map<std::string, Id> materials;
    const auto made1 = [&](const core::Document* part, const Mesh& mesh, double volume, double grams, const std::string& called, const std::string& key) -> std::optional<Kind> {
        if (mesh.empty()) return std::nullopt;
        Kind k;
        k.name = called, k.volume = volume, k.kilograms = grams / 1000.0;
        std::optional<Bar> bar;
        core::Appearance look;
        if (part != nullptr) k.is = core::buildingKindOf(*part), look = part->appearance(), k.grade = core::markedGrade(*part);
        const bool concrete = look.material == "concrete";
        if (part != nullptr && !concrete && !isFastener(k.is)) bar = barOf(*part, mesh);
        k.of = classOf(k.is, bar.has_value()), k.bar = bar.has_value();
        if (bar) k.stands = bar->stands, k.length = bar->length;
        const Transform back = k.stands.inverse();
        // The corners once each.
        std::map<std::array<long long, 3>, std::size_t> corner;
        std::vector<std::size_t> at(mesh.positions.size() / 3);
        std::string list;
        Vec low = {1e18, 1e18, 1e18}, high = {-1e18, -1e18, -1e18};
        for (std::size_t i = 0; i < at.size(); ++i) {
            const Vec p = back.apply({mesh.positions[3 * i], mesh.positions[3 * i + 1], mesh.positions[3 * i + 2]});
            const auto [found, fresh] = corner.try_emplace({std::llround(p[0] * 1000.0), std::llround(p[1] * 1000.0), std::llround(p[2] * 1000.0)}, corner.size() + 1);
            at[i] = found->second;
            if (!fresh) continue;
            for (std::size_t a = 0; a < 3; ++a) low[a] = std::min(low[a], p[a]), high[a] = std::max(high[a], p[a]);
            char text[96];
            std::snprintf(text, sizeof text, "%s(%.3f,%.3f,%.3f)", list.empty() ? "" : ",", p[0] + 0.0, p[1] + 0.0, p[2] + 0.0);
            list += text;
        }
        std::string faces;
        // By colour: faces with one of their own go by themselves.
        std::map<std::uint32_t, std::string> byColour;
        for (std::size_t i = 0; i + 2 < mesh.indices.size(); i += 3) {
            const std::size_t a = at[mesh.indices[i]], b = at[mesh.indices[i + 1]], c = at[mesh.indices[i + 2]];
            if (a == b || b == c || a == c) continue;
            const std::uint32_t face = i / 3 < mesh.triangleFace.size() ? mesh.triangleFace[i / 3] : 0;
            std::string& to = byColour[face < mesh.faceColor.size() ? mesh.faceColor[face] : core::displayColor(look)];
            to += (to.empty() ? "(" : ",(") + std::to_string(a) + "," + std::to_string(b) + "," + std::to_string(c) + ")";
        }
        const Id points = w.add("IFCCARTESIANPOINTLIST3D((" + list + "))");
        std::vector<Id> items;
        for (const auto& [colour, all] : byColour) {
            const Id item = w.add("IFCTRIANGULATEDFACESET(" + ref(points) + ",$," + (byColour.size() == 1 ? ".T." : ".F.") + ",(" + all + "),$)");
            w.add("IFCSTYLEDITEM(" + ref(item) + "," + refs({lookOf(colour, look.opacity)}) + ",$)");
            items.push_back(item);
        }
        const Id shape = w.add("IFCSHAPEREPRESENTATION(" + ref(body) + ",'Body','Tessellation'," + refs(items) + ")");
        k.map = w.add("IFCREPRESENTATIONMAP(" + ref(world) + "," + ref(shape) + ")");
        const std::array<double, 3> size = {high[0] - low[0], high[1] - low[1], high[2] - low[2]};
        k.width = std::max(size[0], size[2]), k.height = size[1];
        // --- Its material, a bar's with the profile ---
        const std::string steel = !k.grade.empty() ? k.grade : options.grade;
        const bool ferrous = k.bar || carries(k.is) || k.is == BuildingKind::Bracket;
        const std::string of = concrete ? "Concrete" : ferrous ? steel : isFastener(k.is) || look.material == "steel" ? "Steel" : look.material;
        if (!of.empty()) {
            Id& material = materials[of];
            if (material == 0) material = w.add("IFCMATERIAL(" + ifcText(of) + ",$," + (concrete ? "'concrete'" : ferrous || of == "Steel" ? "'steel'" : "$") + ")");
            k.material = material;
        }
        if (bar) {
            k.axisLine = w.add("IFCPOLYLINE(" + refs({w.point({0, 0, 0}), w.point({0, 0, bar->length})}) + ")");
            const std::string profile = core::toolboxDesignation(core::Standard::Iso, bar->kind, bar->size, 0.0);
            const Id one = w.once("IFCMATERIALPROFILE(" + ifcText(profile) + ",$," + ref(k.material) + "," + ref(profileOf(w, *bar)) + ",$,'LoadBearing')");
            const Id set = w.once("IFCMATERIALPROFILESET(" + ifcText(profile) + ",$," + refs({one}) + ",$)");
            // The axis runs through the middle of the section's height and width.
            k.material = w.once("IFCMATERIALPROFILESETUSAGE(" + ref(set) + ",5,$)");
        }
        if (k.of.typed) {
            const std::string entity = k.of.entity;
            std::string line = "IFC" + entity + "TYPE(" + guid("type " + key) + ",$," + ifcText(k.name) + ",$,$,$," + refs({k.map}) + ",$," + (std::string(k.of.type) == "USERDEFINED" ? ifcText(saidOf(k.is)) : "$") + ",." + k.of.type + ".";
            if (entity == "MECHANICALFASTENER") line += ",$,$";
            k.type = w.add(line + ")");
        }
        ++summary.kinds;
        return k;
    };

    // --- Every component where it stands -------------------------------------------------------------------
    std::map<std::string, core::Document> known;
    const auto element = [&](Kind& k, const std::string& called, const Transform& at, Id within, const std::string& key, std::uint32_t colour) {
        const Transform stands = at * k.stands;
        const Id place = w.add("IFCLOCALPLACEMENT(" + ref(within) + "," + ref(w.axes(stands)) + ")");
        const Id same = w.once("IFCCARTESIANTRANSFORMATIONOPERATOR3D($,$," + ref(w.point({0, 0, 0})) + ",$,$)");
        const Id item = w.add("IFCMAPPEDITEM(" + ref(k.map) + "," + ref(same) + ")");
        if (colour != 0) w.add("IFCSTYLEDITEM(" + ref(item) + "," + refs({lookOf(colour, 100)}) + ",$)");
        std::vector<Id> shapes;
        if (k.axisLine != 0) shapes.push_back(w.add("IFCSHAPEREPRESENTATION(" + ref(axis) + ",'Axis','Curve3D'," + refs({k.axisLine}) + ")"));
        shapes.push_back(w.add("IFCSHAPEREPRESENTATION(" + ref(body) + ",'Body','MappedRepresentation'," + refs({item}) + ")"));
        const Id shape = w.add("IFCPRODUCTDEFINITIONSHAPE($,$," + refs(shapes) + ")");
        const std::string entity = k.of.entity;
        std::string line = "IFC" + entity + "(" + guid(key) + ",$," + ifcText(called) + ",$," + (std::string(k.of.type) == "USERDEFINED" ? ifcText(saidOf(k.is)) : ifcText(k.name)) + "," + ref(place) + "," + ref(shape) + ",$";
        if (entity == "DOOR") line += "," + number(k.height) + "," + number(k.width) + ",." + k.of.type + ".,$,$)";
        else if (entity == "WINDOW") line += "," + number(k.height) + "," + number(k.width) + ",." + k.of.type + ".,$,$)";
        else if (entity == "MECHANICALFASTENER") line += std::string(",$,$,.") + k.of.type + ".)";
        else line += std::string(",.") + k.of.type + ".)";
        const Id made2 = w.add(line);
        k.placed.push_back(made2);
        ++summary.elements;
        if (k.bar) ++summary.members;
        return made2;
    };
    const std::function<std::vector<Id>(const core::Document&, const Transform&, Id, const std::string&, int)> gather = [&](const core::Document& from, const Transform& frame, Id within, const std::string& key, int depth) {
        std::vector<Id> all;
        for (const core::Component& each : from.components()) {
            if (each.hidden || depth > 20) continue;
            const std::string own = key + "/" + std::to_string(each.id) + " " + each.name;
            const auto what = core::componentKind(each.path);
            if (what == core::ComponentKind::Part || what == core::ComponentKind::Assembly) {
                if (known.find(each.path) == known.end()) {
                    core::Document read(core::DocumentType::Part, each.name);
                    std::string why;
                    if (!load || !load(each.path, read, why)) {
                        const std::string line = each.name + ": " + (why.empty() ? "the file could not be read" : why);
                        if (std::find(summary.missing.begin(), summary.missing.end(), line) == summary.missing.end()) summary.missing.push_back(line);
                        continue;
                    }
                    known.emplace(each.path, std::move(read));
                }
            }
            if (what == core::ComponentKind::Assembly) {
                // One thing of several: its parts in coordinates of its own.
                const Id place = w.add("IFCLOCALPLACEMENT(" + ref(within) + "," + ref(w.axes(frame * each.placement)) + ")");
                const std::vector<Id> parts = gather(known.at(each.path), Transform{}, place, own, depth + 1);
                if (parts.empty()) continue;
                const Id whole = w.add("IFCELEMENTASSEMBLY(" + guid(own) + ",$," + ifcText(each.name) + ",$," + ifcText(known.at(each.path).name()) + "," + ref(place) + ",$,$,$,.NOTDEFINED.)");
                w.add("IFCRELAGGREGATES(" + guid("parts of " + own) + ",$,$,$," + ref(whole) + "," + refs(parts) + ")");
                all.push_back(whole);
                ++summary.elements;
                continue;
            }
            const auto known1 = known.find(each.path);
            const core::Document* part = known1 == known.end() ? nullptr : &known1->second;
            if (!options.fasteners && part != nullptr && isFastener(core::buildingKindOf(*part))) continue;
            auto at = kinds.find(each.path);
            if (at == kinds.end()) {
                const AssemblyBuilder::Piece piece = builder.piece(each.path);
                const std::string called = part != nullptr && !part->name().empty() ? part->name() : fileName(each.path);
                at = kinds.emplace(each.path, made1(part, *piece.mesh, piece.volume, piece.grams, called, fileName(each.path))).first;
                order.push_back(each.path);
                if (!at->second) summary.missing.push_back(each.name + ": " + (piece.error.empty() ? "it has no body" : piece.error));
            }
            if (at->second) all.push_back(element(*at->second, each.name, frame * each.placement, within, own, each.color));
        }
        return all;
    };
    std::vector<Id> top;
    if (document.type() == core::DocumentType::Assembly) {
        top = gather(document, upright(), floorPlace, "", 0);
    } else if (document.type() == core::DocumentType::Part) {
        Kernel& kernel = builder.kernel();
        const BuildResult built = buildModel(kernel, document);
        if (!built.shape.isNull()) {
            const double volume = kernel.volume(built.shape);
            Mesh mesh = kernel.tessellate(built.shape);
            if (!document.faceColors().empty()) {
                std::uint32_t most = 0;
                for (const std::uint32_t face : mesh.triangleFace) most = std::max(most, face);
                mesh.faceColor.assign(most + 1, core::displayColor(document.appearance()));
                for (const auto& [face, colour] : document.faceColors())
                    if (face >= 0 && static_cast<std::size_t>(face) < mesh.faceColor.size()) mesh.faceColor[static_cast<std::size_t>(face)] = colour;
            }
            auto one = made1(&document, mesh, volume, core::massGrams(document.appearance(), volume), name, name);
            if (one) top.push_back(element(*one, name, upright(), floorPlace, "part", 0)), kinds.emplace("", std::move(one)), order.push_back("");
        }
    }
    if (top.empty()) {
        out.close();
        std::error_code code;
        std::filesystem::remove(std::filesystem::path(std::u8string(path.begin(), path.end())), code);
        return error = "there is no body to export", false;
    }
    w.add("IFCRELCONTAINEDINSPATIALSTRUCTURE(" + guid("on the floor") + ",$,$,$," + refs(top) + "," + ref(storey) + ")");

    // --- What is said of each kind, once for all of them ------------------------------------------------------
    std::map<Id, std::vector<Id>> ofMaterial;
    for (const std::string& each : order) {
        auto& found = kinds.at(each);
        if (!found) continue;
        const Kind& k = *found;
        const std::string key = fileName(each);
        if (k.type != 0) w.add("IFCRELDEFINESBYTYPE(" + guid("typed " + key) + ",$,$,$," + refs(k.placed) + "," + ref(k.type) + ")");
        if (k.material != 0) ofMaterial[k.material].insert(ofMaterial[k.material].end(), k.placed.begin(), k.placed.end());
        const std::string entity = k.of.entity;
        static const std::map<std::string, std::string> words = {{"BEAM", "Beam"}, {"COLUMN", "Column"}, {"MEMBER", "Member"}, {"PLATE", "Plate"}, {"SLAB", "Slab"}, {"FOOTING", "Footing"}, {"COVERING", "Covering"}, {"RAILING", "Railing"}, {"DOOR", "Door"}, {"WINDOW", "Window"}, {"BUILDINGELEMENTPROXY", "BuildingElementProxy"}};
        if (const auto word = words.find(entity); word != words.end()) {
            std::vector<Id> said = {w.once("IFCPROPERTYSINGLEVALUE('Reference',$,IFCIDENTIFIER(" + ifcText(k.name) + "),$)")};
            if (entity == "BEAM" || entity == "COLUMN" || entity == "MEMBER" || entity == "PLATE" || entity == "SLAB") said.push_back(w.once(std::string("IFCPROPERTYSINGLEVALUE('LoadBearing',$,IFCBOOLEAN(") + (carries(k.is) || k.is == BuildingKind::Slab ? ".T." : ".F.") + "),$)"));
            const Id set = w.add("IFCPROPERTYSET(" + guid("said of " + key) + ",$,'Pset_" + word->second + "Common',$," + refs(said) + ")");
            w.add("IFCRELDEFINESBYPROPERTIES(" + guid("saying of " + key) + ",$,$,$," + refs(k.placed) + "," + ref(set) + ")");
        }
        std::vector<Id> measured;
        if (k.bar) measured.push_back(w.once("IFCQUANTITYLENGTH('Length',$,$," + number(k.length) + ",$)"));
        if (k.volume > 0.0) measured.push_back(w.once("IFCQUANTITYVOLUME('NetVolume',$,$," + number(k.volume / 1e9) + ",$)"));
        if (k.kilograms > 0.0) measured.push_back(w.once("IFCQUANTITYWEIGHT('NetWeight',$,$," + number(k.kilograms) + ",$)"));
        if (!measured.empty()) {
            const auto word = words.find(entity);
            const Id set = w.add("IFCELEMENTQUANTITY(" + guid("measures of " + key) + ",$," + (word == words.end() ? "'BaseQuantities'" : "'Qto_" + word->second + "BaseQuantities'") + ",$,$," + refs(measured) + ")");
            w.add("IFCRELDEFINESBYPROPERTIES(" + guid("measuring " + key) + ",$,$,$," + refs(k.placed) + "," + ref(set) + ")");
        }
    }
    for (const auto& [material, all] : ofMaterial) w.add("IFCRELASSOCIATESMATERIAL(" + guid("material " + std::to_string(all.front())) + ",$,$,$," + refs(all) + "," + ref(material) + ")");
    out << "ENDSEC;\nEND-ISO-10303-21;\n";
    out.close();
    if (!out) return error = "the file could not be written: " + path, false;
    return true;
}

}  // namespace ctrl3d::geom
